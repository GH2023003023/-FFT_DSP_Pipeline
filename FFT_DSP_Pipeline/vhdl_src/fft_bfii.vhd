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
      WIDTH         : positive := 24;
      SHIFT_REG_LEN : positive := 256
   );
   port (
      clk       : in  std_logic;
      srst_n    : in  std_logic;
      carry_in  : in  std_logic;
      carry_out : out std_logic;
      sel_i     : in  std_logic;
      tsel_i    : in  std_logic;
      x_re_i    : in  signed(WIDTH-1 downto 0);
      x_im_i    : in  signed(WIDTH-1 downto 0);
      z_re_o    : out signed(WIDTH-1 downto 0);
      z_im_o    : out signed(WIDTH-1 downto 0)
   );
end entity fft_bfii;

architecture rtl of fft_bfii is

   signal sr_re  : signed(WIDTH-1 downto 0) := (others => '0');
   signal sr_im  : signed(WIDTH-1 downto 0) := (others => '0');
   signal xsr_re : signed(WIDTH-1 downto 0);
   signal xsr_im : signed(WIDTH-1 downto 0);
   signal zsr_re : signed(WIDTH-1 downto 0);
   signal zsr_im : signed(WIDTH-1 downto 0);

   type carry_arr_t is array (0 to SHIFT_REG_LEN-1) of std_logic;
   signal carry : carry_arr_t := (others => '0');

begin

   xsr_re <= sr_re;
   xsr_im <= sr_im;

   -- Combinational butterfly with -j twiddle select
   process (all)
      variable selv : std_logic_vector(1 downto 0);
   begin
      selv := sel_i & tsel_i;
      case selv is
         when "10" =>
            z_re_o <= xsr_re + x_im_i;
            z_im_o <= xsr_im - x_re_i;
            zsr_re <= xsr_re - x_im_i;
            zsr_im <= xsr_im + x_re_i;
         when "11" =>
            z_re_o <= xsr_re + x_re_i;
            z_im_o <= xsr_im + x_im_i;
            zsr_re <= xsr_re - x_re_i;
            zsr_im <= xsr_im - x_im_i;
         when others =>
            z_re_o <= xsr_re;
            z_im_o <= xsr_im;
            zsr_re <= x_re_i;
            zsr_im <= x_im_i;
      end case;
   end process;

   -- Feedback delay line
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
      sr_re <= signed(sr_re_slv);
      sr_im <= signed(sr_im_slv);
   end generate gen_sr_ram;

   gen_sr_ff : if SHIFT_REG_LEN = 1 generate
      process (clk)
      begin
         if rising_edge(clk) then
            sr_re <= zsr_re;
            sr_im <= zsr_im;
         end if;
      end process;
   end generate gen_sr_ff;

   -- Carry (valid) delay chain, LEN deep, synchronous active-low reset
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

   carry_out <= carry(SHIFT_REG_LEN-1);

end architecture rtl;
