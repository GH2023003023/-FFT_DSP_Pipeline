--------------------------------------------------------------------------------
-- fft_bfii.vhd
--
-- Type-II butterfly cell for the radix-2^2 SDF FFT. Direct conversion of
-- fft_bfii.v.
--
-- Identical structure to fft_bfi (combinational butterfly + feedback delay line
-- + matching carry-delay chain), but this cell folds in the trivial radix-2^2
-- twiddle multiply by -j. The behaviour is selected by {sel_i, tsel_i}:
--   "10" : multiply the fed-back term by -j before add/subtract
--   "11" : ordinary add/subtract butterfly
--   else : pass-through (fill the feedback line)
-- No DSP is needed because -j only swaps re/im and negates.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_bfii is
   generic (
      WIDTH         : positive := 24;    -- data path width (re and im each WIDTH bits)
      SHIFT_REG_LEN : positive := 256    -- feedback delay depth (half of the bfi depth in the same stage)
   );
   port (
      clk       : in  std_logic;                    -- system clock
      srst_n    : in  std_logic;                    -- synchronous, active-low reset (carry chain only)
      carry_in  : in  std_logic;                    -- incoming "valid" flag
      carry_out : out std_logic;                    -- "valid" flag delayed by SHIFT_REG_LEN
      sel_i     : in  std_logic;                    -- butterfly select (0 = fill/pass-through, 1 = combine)
      tsel_i    : in  std_logic;                    -- twiddle select: with sel_i="10" apply the -j multiply
      x_re_i    : in  signed(WIDTH-1 downto 0);     -- input sample, real part
      x_im_i    : in  signed(WIDTH-1 downto 0);     -- input sample, imag part
      z_re_o    : out signed(WIDTH-1 downto 0);     -- output sample, real part
      z_im_o    : out signed(WIDTH-1 downto 0)      -- output sample, imag part
   );
end entity fft_bfii;

architecture rtl of fft_bfii is

   -- sr_*  : current output of the feedback delay line (delayed sample)
   signal sr_re  : signed(WIDTH-1 downto 0) := (others => '0');
   signal sr_im  : signed(WIDTH-1 downto 0) := (others => '0');
   -- xsr_* : delay-line output fed to the butterfly
   signal xsr_re : signed(WIDTH-1 downto 0);
   signal xsr_im : signed(WIDTH-1 downto 0);
   -- zsr_* : value pushed back into the delay line this cycle
   signal zsr_re : signed(WIDTH-1 downto 0);
   signal zsr_im : signed(WIDTH-1 downto 0);

   -- "valid" delay chain, same depth as the data line to keep control aligned.
   type carry_arr_t is array (0 to SHIFT_REG_LEN-1) of std_logic;
   signal carry : carry_arr_t := (others => '0');

begin

   xsr_re <= sr_re;   -- expose the delayed (fed-back) sample to the butterfly
   xsr_im <= sr_im;

   -- Combinational butterfly with the trivial radix-2^2 -j twiddle folded in.
   -- selv = sel_i & tsel_i picks the behaviour:
   --   "10" -> multiply the NEW input by -j, then butterfly. Recall -j*(a+jb) =
   --           b - ja, i.e. real<-+im, imag<--re. That is why re/im are swapped
   --           and one term is negated below (no multiplier/DSP required).
   --   "11" -> ordinary add/subtract butterfly (sum out, difference recirculated).
   --   else -> pass-through: emit the delayed sample, load the new one into the line.
   process (all)
      variable selv : std_logic_vector(1 downto 0);
   begin
      selv := sel_i & tsel_i;
      case selv is
         when "10" =>
            -- butterfly on (delayed) and (-j * new input)
            z_re_o <= xsr_re + x_im_i;     -- delayed_re + new_im
            z_im_o <= xsr_im - x_re_i;     -- delayed_im - new_re
            zsr_re <= xsr_re - x_im_i;      -- recirculate: delayed_re - new_im
            zsr_im <= xsr_im + x_re_i;      --              delayed_im + new_re
         when "11" =>
            -- plain butterfly: sum out, difference back into the line
            z_re_o <= xsr_re + x_re_i;
            z_im_o <= xsr_im + x_im_i;
            zsr_re <= xsr_re - x_re_i;
            zsr_im <= xsr_im - x_im_i;
         when others =>
            -- fill phase: straight through, load new sample into the delay line
            z_re_o <= xsr_re;
            z_im_o <= xsr_im;
            zsr_re <= x_re_i;
            zsr_im <= x_im_i;
      end case;
   end process;

   -- Feedback delay line.
   -- LEN > 1: BRAM-backed shift register per real/imag (zsr_* in, sr_* out LEN cycles later).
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
      sr_re <= signed(sr_re_slv);   -- cast RAM output back to signed
      sr_im <= signed(sr_im_slv);
   end generate gen_sr_ram;

   -- LEN = 1: a single flip-flop pair (final stage, delay line collapsed to one).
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
   -- Mirrors the data latency so carry_out lines up with the data leaving the cell.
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
