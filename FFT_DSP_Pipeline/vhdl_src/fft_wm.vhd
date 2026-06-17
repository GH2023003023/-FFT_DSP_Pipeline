--------------------------------------------------------------------------------
-- fft_wm.vhd
--
-- Complex twiddle multiplier  z = x * w  for the radix-2^2 SDF FFT.
-- Direct, bit-exact conversion of fft_wm.v.
--
-- Uses the Karatsuba identity to do the complex multiply with 3 real
-- multiplies instead of 4 (saves one DSP slice per stage):
--
--    R + iI = (a + ib)(c + id)
--    e = a - b
--    f = c*e
--    R = b(c - d) + f
--    I = a(c + d) - f
--
-- where x = a + ib  (a = x_re, b = x_im) and w = c + id (c = w_re, d = w_im).
-- The multiplies are spread across pipeline stages, with x and w fed through
-- short delay lines so operands meet at the right cycle. Total LATENCY = 4
-- (3 multiply/accumulate cycles + 1 output register).
--
-- Output scaling: the IW = WIDTH+TWIDDLE_WIDTH product is reduced back to WIDTH
-- bits by (1) dropping the redundant MSB -- safe because |w| < 2^(TWIDDLE_WIDTH-1)
-- -- then (2) convergent ("round half to even"-style) rounding, then (3)
-- truncation of the fractional twiddle bits.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_wm is
   generic (
      WIDTH         : positive := 24;
      TWIDDLE_WIDTH : positive := 18;
      N             : positive := 1024
   );
   port (
      clk       : in  std_logic;
      srst_n    : in  std_logic;
      carry_in  : in  std_logic;
      carry_out : out std_logic;
      ctr_i     : in  std_logic_vector(clog2(N)-1 downto 0);
      ctr_o     : out std_logic_vector(clog2(N)-1 downto 0);
      x_re_i    : in  signed(WIDTH-1 downto 0);
      x_im_i    : in  signed(WIDTH-1 downto 0);
      w_re_i    : in  signed(TWIDDLE_WIDTH-1 downto 0);
      w_im_i    : in  signed(TWIDDLE_WIDTH-1 downto 0);
      z_re_o    : out signed(WIDTH-1 downto 0);
      z_im_o    : out signed(WIDTH-1 downto 0)
   );
end entity fft_wm;

architecture rtl of fft_wm is

   constant IW  : integer := WIDTH + TWIDDLE_WIDTH;   -- INTERNAL_WIDTH (42 default)
   constant LAT : integer := 4;                        -- LATENCY

   -- x delay lines (2 deep), w delay lines (1 deep)
   type x_sr_t is array (0 to 1) of signed(WIDTH-1 downto 0);
   signal x_re_sr : x_sr_t := (others => (others => '0'));
   signal x_im_sr : x_sr_t := (others => (others => '0'));
   signal w_re_sr : signed(TWIDDLE_WIDTH-1 downto 0) := (others => '0');
   signal w_im_sr : signed(TWIDDLE_WIDTH-1 downto 0) := (others => '0');

   -- Karatsuba partial products
   signal kar_f : signed(IW-1 downto 0) := (others => '0');
   signal kar_r : signed(IW-1 downto 0) := (others => '0');
   signal kar_i : signed(IW-1 downto 0) := (others => '0');

   -- control delay pipelines, aligned to data latency
   type ctr_sr_t is array (0 to LAT-1) of unsigned(clog2(N)-1 downto 0);
   signal ctr_sr : ctr_sr_t := (others => (others => '0'));
   type car_sr_t is array (0 to LAT-1) of std_logic;
   signal carry_sr : car_sr_t := (others => '0');

   -- Drop redundant MSB, convergent-round, then truncate IW-bit value to WIDTH.
   -- Mirrors drop_msb_bits / round_convergent / trunc_to_out from the Verilog.
   function round_trunc (kar : signed(IW-1 downto 0)) return signed is
      constant MSB     : integer := IW - 1;            -- INTERNAL_MIN_MSB
      constant SH      : integer := MSB - WIDTH;        -- fractional bits dropped
      variable dropped : signed(MSB-1 downto 0);        -- expr[MSB-1:0]
      variable rc      : signed(MSB-1 downto 0);
      variable rnd     : signed(MSB-1 downto 0);
      variable b       : std_logic;
   begin
      dropped := kar(MSB-1 downto 0);
      b       := dropped(SH);
      -- rounding constant = { 0...0, b, {SH-1 copies of ~b} }
      rc            := (others => '0');
      rc(SH-1)      := b;
      for i in 0 to SH-2 loop
         rc(i) := not b;
      end loop;
      rnd := dropped + rc;                              -- MSB-bit add, wraps
      return rnd(MSB-1 downto SH);                       -- keep WIDTH msbs
   end function round_trunc;

begin

   process (clk)
      variable diff_x : signed(WIDTH downto 0);                 -- WIDTH+1
      variable diff_w : signed(TWIDDLE_WIDTH downto 0);          -- TWIDDLE_WIDTH+1
      variable sum_w  : signed(TWIDDLE_WIDTH downto 0);
      variable p_f    : signed(IW downto 0);                     -- IW+1 product
      variable p_r    : signed(IW downto 0);
      variable p_i    : signed(IW downto 0);
      variable acc_r  : signed(IW downto 0);
      variable acc_i  : signed(IW downto 0);
   begin
      if rising_edge(clk) then
         -- input delay lines
         x_re_sr(1) <= x_re_sr(0);
         x_re_sr(0) <= x_re_i;
         x_im_sr(1) <= x_im_sr(0);
         x_im_sr(0) <= x_im_i;
         w_re_sr    <= w_re_i;
         w_im_sr    <= w_im_i;

         -- Karatsuba multiplies (read pre-edge values, like Verilog nonblocking)
         diff_x := resize(x_re_sr(0), WIDTH+1) - resize(x_im_sr(0), WIDTH+1);
         p_f    := w_re_i * diff_x;
         kar_f  <= p_f(IW-1 downto 0);

         diff_w := resize(w_re_sr, TWIDDLE_WIDTH+1) - resize(w_im_sr, TWIDDLE_WIDTH+1);
         p_r    := x_im_sr(1) * diff_w;
         acc_r  := p_r + resize(kar_f, acc_r'length);
         kar_r  <= acc_r(IW-1 downto 0);

         sum_w  := resize(w_re_sr, TWIDDLE_WIDTH+1) + resize(w_im_sr, TWIDDLE_WIDTH+1);
         p_i    := x_re_sr(1) * sum_w;
         acc_i  := p_i - resize(kar_f, acc_i'length);
         kar_i  <= acc_i(IW-1 downto 0);

         -- output rounding + truncation
         z_re_o <= round_trunc(kar_r);
         z_im_o <= round_trunc(kar_i);

         -- ctr delay pipeline
         ctr_sr(0) <= unsigned(ctr_i);
         for k in 0 to LAT-2 loop
            ctr_sr(k+1) <= ctr_sr(k);
         end loop;

         -- carry delay pipeline (synchronous active-low reset)
         if srst_n = '0' then
            carry_sr <= (others => '0');
         else
            carry_sr(0) <= carry_in;
            for k in 0 to LAT-2 loop
               carry_sr(k+1) <= carry_sr(k);
            end loop;
         end if;
      end if;
   end process;

   ctr_o     <= std_logic_vector(ctr_sr(LAT-1));
   carry_out <= carry_sr(LAT-1);

end architecture rtl;
