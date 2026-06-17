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
use ieee.std_logic_1164.all;       -- std_logic wire types
use ieee.numeric_std.all;          -- signed arithmetic, resize, to_integer

library work;
use work.fft_pkg.all;              -- project package: clog2() for the counter width

entity fft_wm is
   generic (
      WIDTH         : positive := 24;   -- bit width of the complex data sample (x and z)
      TWIDDLE_WIDTH : positive := 18;   -- bit width of the twiddle factor w (Q-format fraction)
      N             : positive := 1024  -- FFT size; sets the counter width clog2(N)
   );
   port (
      clk       : in  std_logic;                            -- system clock
      srst_n    : in  std_logic;                            -- synchronous active-low reset (only resets carry)
      carry_in  : in  std_logic;                            -- control/flag bit fed in with the data...
      carry_out : out std_logic;                            -- ...re-emitted after LAT cycles, kept aligned
      ctr_i     : in  std_logic_vector(clog2(N)-1 downto 0); -- sample index in, travels with the data
      ctr_o     : out std_logic_vector(clog2(N)-1 downto 0); -- same index out, delayed by LAT to stay aligned
      x_re_i    : in  signed(WIDTH-1 downto 0);             -- data real part  (a)
      x_im_i    : in  signed(WIDTH-1 downto 0);             -- data imag part  (b)
      w_re_i    : in  signed(TWIDDLE_WIDTH-1 downto 0);     -- twiddle real part (c)
      w_im_i    : in  signed(TWIDDLE_WIDTH-1 downto 0);     -- twiddle imag part (d)
      z_re_o    : out signed(WIDTH-1 downto 0);             -- result real part R = Re(x*w)
      z_im_o    : out signed(WIDTH-1 downto 0)              -- result imag part I = Im(x*w)
   );
end entity fft_wm;

architecture rtl of fft_wm is

   constant IW  : integer := WIDTH + TWIDDLE_WIDTH;   -- INTERNAL_WIDTH: full product width (42 default)
   constant LAT : integer := 4;                        -- LATENCY: cycles from input to output

   -- Operand delay lines so each Karatsuba multiply meets its operand on the right cycle:
   -- x is delayed up to 2 cycles (index 0 = 1-cycle delayed, index 1 = 2-cycle delayed),
   -- w is delayed 1 cycle.
   type x_sr_t is array (0 to 1) of signed(WIDTH-1 downto 0);
   signal x_re_sr : x_sr_t := (others => (others => '0'));   -- delayed copies of x_re
   signal x_im_sr : x_sr_t := (others => (others => '0'));   -- delayed copies of x_im
   signal w_re_sr : signed(TWIDDLE_WIDTH-1 downto 0) := (others => '0'); -- 1-cycle delayed w_re
   signal w_im_sr : signed(TWIDDLE_WIDTH-1 downto 0) := (others => '0'); -- 1-cycle delayed w_im

   -- Karatsuba partial products (registered between pipeline stages)
   signal kar_f : signed(IW-1 downto 0) := (others => '0');  -- f = c*(a-b), shared term
   signal kar_r : signed(IW-1 downto 0) := (others => '0');  -- R accumulator: b(c-d)+f
   signal kar_i : signed(IW-1 downto 0) := (others => '0');  -- I accumulator: a(c+d)-f

   -- Control signals (index counter and carry flag) are pushed through shift registers
   -- LAT deep so they come out exactly when the matching data result does.
   type ctr_sr_t is array (0 to LAT-1) of unsigned(clog2(N)-1 downto 0);
   signal ctr_sr : ctr_sr_t := (others => (others => '0'));  -- LAT-deep delay of ctr_i
   type car_sr_t is array (0 to LAT-1) of std_logic;
   signal carry_sr : car_sr_t := (others => '0');            -- LAT-deep delay of carry_in

   -- Drop redundant MSB, convergent-round, then truncate IW-bit value to WIDTH.
   -- Mirrors drop_msb_bits / round_convergent / trunc_to_out from the Verilog.
   function round_trunc (kar : signed(IW-1 downto 0)) return signed is
      constant MSB     : integer := IW - 1;            -- drop the redundant top bit (safe: |w|<1)
      constant SH      : integer := MSB - WIDTH;        -- number of fractional twiddle bits to discard
      variable dropped : signed(MSB-1 downto 0);        -- value with that top bit removed
      variable rc      : signed(MSB-1 downto 0);        -- rounding constant added before truncation
      variable rnd     : signed(MSB-1 downto 0);        -- rounded value
      variable b       : std_logic;
   begin
      dropped := kar(MSB-1 downto 0);                   -- (1) drop redundant MSB
      b       := dropped(SH);                            -- the LSB we are about to keep (the round bit)
      -- (2) convergent ("round half to even") constant = { 0...0, b, {SH-1 copies of ~b} }:
      -- this biases exact-half cases toward even, avoiding the upward bias of plain round-half-up.
      rc            := (others => '0');
      rc(SH-1)      := b;
      for i in 0 to SH-2 loop
         rc(i) := not b;
      end loop;
      rnd := dropped + rc;                              -- add rounding constant (MSB-bit add, may wrap)
      return rnd(MSB-1 downto SH);                       -- (3) truncate fractional bits, keep WIDTH MSBs
   end function round_trunc;

begin

   process (clk)
      -- Variables are sized one bit wider than their inputs to hold add/subtract carry without overflow.
      variable diff_x : signed(WIDTH downto 0);                 -- a - b  (WIDTH+1 bits)
      variable diff_w : signed(TWIDDLE_WIDTH downto 0);          -- c - d  (TWIDDLE_WIDTH+1 bits)
      variable sum_w  : signed(TWIDDLE_WIDTH downto 0);          -- c + d
      variable p_f    : signed(IW downto 0);                     -- product c*(a-b)  (IW+1 bits)
      variable p_r    : signed(IW downto 0);                     -- product b*(c-d)
      variable p_i    : signed(IW downto 0);                     -- product a*(c+d)
      variable acc_r  : signed(IW downto 0);                     -- R = b(c-d) + f
      variable acc_i  : signed(IW downto 0);                     -- I = a(c+d) - f
   begin
      if rising_edge(clk) then
         -- Input delay lines: shift each operand one stage deeper every clock.
         x_re_sr(1) <= x_re_sr(0);
         x_re_sr(0) <= x_re_i;
         x_im_sr(1) <= x_im_sr(0);
         x_im_sr(0) <= x_im_i;
         w_re_sr    <= w_re_i;
         w_im_sr    <= w_im_i;

         -- Stage A: the shared Karatsuba product f = c*(a-b).
         -- (RHS reads the current register values, i.e. the pre-edge state, matching Verilog nonblocking.)
         diff_x := resize(x_re_sr(0), WIDTH+1) - resize(x_im_sr(0), WIDTH+1);  -- a - b
         p_f    := w_re_i * diff_x;                                            -- c*(a-b)
         kar_f  <= p_f(IW-1 downto 0);

         -- Stage B: real result R = b*(c-d) + f  (uses 2-cycle-delayed x_im and 1-cycle-delayed w).
         diff_w := resize(w_re_sr, TWIDDLE_WIDTH+1) - resize(w_im_sr, TWIDDLE_WIDTH+1);  -- c - d
         p_r    := x_im_sr(1) * diff_w;                                                   -- b*(c-d)
         acc_r  := p_r + resize(kar_f, acc_r'length);                                     -- + f
         kar_r  <= acc_r(IW-1 downto 0);

         -- Stage B: imag result I = a*(c+d) - f  (uses 2-cycle-delayed x_re and 1-cycle-delayed w).
         sum_w  := resize(w_re_sr, TWIDDLE_WIDTH+1) + resize(w_im_sr, TWIDDLE_WIDTH+1);  -- c + d
         p_i    := x_re_sr(1) * sum_w;                                                    -- a*(c+d)
         acc_i  := p_i - resize(kar_f, acc_i'length);                                     -- - f
         kar_i  <= acc_i(IW-1 downto 0);

         -- Stage C (final register): scale each accumulator back down to WIDTH bits.
         z_re_o <= round_trunc(kar_r);
         z_im_o <= round_trunc(kar_i);

         -- Counter delay pipeline: insert ctr_i at stage 0 and shift it down LAT stages.
         ctr_sr(0) <= unsigned(ctr_i);
         for k in 0 to LAT-2 loop
            ctr_sr(k+1) <= ctr_sr(k);
         end loop;

         -- Carry delay pipeline (same LAT-deep shift), with synchronous active-low reset.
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

   -- Drive the delayed control outputs (aligned with z_re_o/z_im_o after LAT cycles).

   ctr_o     <= std_logic_vector(ctr_sr(LAT-1));
   carry_out <= carry_sr(LAT-1);

end architecture rtl;
