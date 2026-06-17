--------------------------------------------------------------------------------
-- fft_bfi.vhd
--
-- Type-I butterfly cell for the radix-2^2 SDF FFT. Direct conversion of
-- fft_bfi.v.
--
-- A single-path delay-feedback butterfly: incoming samples are either passed
-- straight through (sel = 0, filling the feedback line) or combined with the
-- delayed sample (sel = 1, performing the add/subtract butterfly). The
-- feedback line is SHIFT_REG_LEN deep:
--   * LEN > 1 : a BRAM-backed shift_reg (one for real, one for imag)
--   * LEN = 1 : a single flip-flop pair
-- A carry (valid) bit is delayed by the same LEN so control stays aligned.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_bfi is
   generic (
      WIDTH         : positive := 24;    -- data path width (re and im each WIDTH bits)
      SHIFT_REG_LEN : positive := 512    -- depth of the feedback delay line for this stage
   );
   port (
      clk       : in  std_logic;                    -- system clock
      srst_n    : in  std_logic;                    -- synchronous, active-low reset (resets only the carry chain)
      carry_in  : in  std_logic;                    -- incoming "valid" flag
      carry_out : out std_logic;                    -- "valid" flag delayed by SHIFT_REG_LEN to track the data
      sel_i     : in  std_logic;                    -- 0 = fill delay line (pass-through), 1 = do the add/subtract butterfly
      x_re_i    : in  signed(WIDTH-1 downto 0);     -- input sample, real part
      x_im_i    : in  signed(WIDTH-1 downto 0);     -- input sample, imag part
      z_re_o    : out signed(WIDTH-1 downto 0);     -- output sample, real part
      z_im_o    : out signed(WIDTH-1 downto 0)      -- output sample, imag part
   );
end entity fft_bfi;

architecture rtl of fft_bfi is

   -- sr_*  : current output of the feedback delay line (the "delayed" sample)
   signal sr_re  : signed(WIDTH-1 downto 0) := (others => '0');
   signal sr_im  : signed(WIDTH-1 downto 0) := (others => '0');
   -- xsr_* : delay-line output exposed to the butterfly (the term we add/subtract)
   signal xsr_re : signed(WIDTH-1 downto 0);
   signal xsr_im : signed(WIDTH-1 downto 0);
   -- zsr_* : value fed back INTO the delay line this cycle
   signal zsr_re : signed(WIDTH-1 downto 0);
   signal zsr_im : signed(WIDTH-1 downto 0);

   -- Shift register that delays the "valid" flag by exactly SHIFT_REG_LEN cycles,
   -- so the carry stays time-aligned with the data flowing through the delay line.
   type carry_arr_t is array (0 to SHIFT_REG_LEN-1) of std_logic;
   signal carry : carry_arr_t := (others => '0');

begin

   xsr_re <= sr_re;   -- expose the delayed (fed-back) sample to the butterfly
   xsr_im <= sr_im;

   -- Combinational butterfly.
   -- The radix-2 butterfly is: sum = a + b (sent out now), diff = a - b (sent
   -- back into the delay line to come out later). Here 'a' is the delayed sample
   -- (xsr) and 'b' is the new input (x).
   process (all)
   begin
      if sel_i = '1' then
         -- Combine phase: emit the sum, recirculate the difference.
         z_re_o <= x_re_i + xsr_re;     -- output = new + delayed
         z_im_o <= x_im_i + xsr_im;
         zsr_re <= xsr_re - x_re_i;      -- feed back = delayed - new
         zsr_im <= xsr_im - x_im_i;
      else
         -- Fill phase: push the new sample into the line and emit the oldest one.
         z_re_o <= xsr_re;               -- output = delayed sample (straight through)
         z_im_o <= xsr_im;
         zsr_re <= x_re_i;               -- feed back = the new sample
         zsr_im <= x_im_i;
      end if;
   end process;

   -- Feedback delay line.
   -- LEN > 1: use a BRAM-backed shift register (one per real/imag) so a long
   -- delay does not burn flip-flops. zsr_* goes in, sr_* (LEN cycles old) comes out.
   gen_sr_ram : if SHIFT_REG_LEN > 1 generate
      signal sr_re_slv : std_logic_vector(WIDTH-1 downto 0);
      signal sr_im_slv : std_logic_vector(WIDTH-1 downto 0);
   begin
      u_sr_re : entity work.shift_reg
         generic map (WIDTH => WIDTH, LEN => SHIFT_REG_LEN)
         port map (clk => clk, di => std_logic_vector(zsr_re), data_o => sr_re_slv);
      u_sr_im : entity work.shift_reg
         generic map (WIDTH => WIDTH, LEN => SHIFT_REG_LEN)
         port map (clk => clk, di => std_logic_vector(zsr_im), data_o => sr_im_slv);
      sr_re <= signed(sr_re_slv);   -- cast RAM std_logic_vector back to signed
      sr_im <= signed(sr_im_slv);
   end generate gen_sr_ram;

   -- LEN = 1: the delay is just one cycle, so a single flip-flop pair suffices
   -- (this is the last stage, where the delay line has collapsed to one element).
   gen_sr_ff : if SHIFT_REG_LEN = 1 generate
      process (clk)
      begin
         if rising_edge(clk) then
            sr_re <= zsr_re;
            sr_im <= zsr_im;
         end if;
      end process;
   end generate gen_sr_ff;

   -- Carry (valid) delay chain, LEN deep, synchronous active-low reset.
   -- carry(0) takes the new valid each cycle, every stage shifts toward the end,
   -- and carry_out (LEN-1) appears exactly when the matching data leaves the line.
   process (clk)
   begin
      if rising_edge(clk) then
         if srst_n = '0' then
            carry <= (others => '0');
         else
            carry(0) <= carry_in;
            for i in 1 to SHIFT_REG_LEN-1 loop
               carry(i) <= carry(i-1);
            end loop;
         end if;
      end if;
   end process;

   carry_out <= carry(SHIFT_REG_LEN-1);   -- valid flag, delayed to match the data latency

end architecture rtl;
