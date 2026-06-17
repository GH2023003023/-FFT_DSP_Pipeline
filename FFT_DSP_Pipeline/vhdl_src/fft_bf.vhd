--------------------------------------------------------------------------------
-- fft_bf.vhd
--
-- One full radix-2^2 butterfly stage = a type-I cell (fft_bfi) feeding a
-- type-II cell (fft_bfii). Direct conversion of fft_bf.v.
--
-- The two cells' feedback delay lines are sized per FFT stage:
--    bfi  : 2^(2*(STAGES-STAGE)-1)
--    bfii : 2^(2*(STAGES-STAGE)-2)
-- so the lines halve (the pair quarters) each stage, and the final stage
-- collapses bfii to LEN = 1 (the flip-flop path).
--
-- Two select bits drive the cells, derived from descending bits of the stage
-- input counter (sel1) and an internally regenerated counter (sel2 / ctrii):
--    sel1 = ctr_i[clog2(N)-1 - 2*STAGE]
--    sel2 = ctrii[clog2(N)-2 - 2*STAGE]
-- sel1 is also fed to bfii as its twiddle-select (tsel).
-- (The reference Verilog had an unused 'en' port here; dropped in VHDL.)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_bf is
   generic (
      WIDTH : positive := 24;
      N     : positive := 1024;
      STAGE : natural  := 0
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
      z_re_o    : out signed(WIDTH-1 downto 0);
      z_im_o    : out signed(WIDTH-1 downto 0)
   );
end entity fft_bf;

architecture rtl of fft_bf is

   constant NB     : natural := clog2(N);
   constant STAGES : natural := clog2(N) / 2;

   signal sel1      : std_logic;
   signal sel2      : std_logic;
   signal ctrii     : unsigned(NB-1 downto 0) := (others => '0');
   signal ctr_o_int : unsigned(NB-1 downto 0) := (others => '0');

   signal z_re      : signed(WIDTH-1 downto 0);
   signal z_im      : signed(WIDTH-1 downto 0);
   signal carry_int : std_logic;

begin

   sel1 <= ctr_i(NB-1 - 2*STAGE);
   sel2 <= ctrii(NB-2 - 2*STAGE);

   bfi : entity work.fft_bfi
      generic map (
         WIDTH         => WIDTH,
         SHIFT_REG_LEN => 2**(2*(STAGES-STAGE)-1)
      )
      port map (
         clk       => clk,
         srst_n    => srst_n,
         carry_in  => carry_in,
         carry_out => carry_int,
         sel_i     => sel1,
         x_re_i    => x_re_i,
         x_im_i    => x_im_i,
         z_re_o    => z_re,
         z_im_o    => z_im
      );

   bfii : entity work.fft_bfii
      generic map (
         WIDTH         => WIDTH,
         SHIFT_REG_LEN => 2**(2*(STAGES-STAGE)-2)
      )
      port map (
         clk       => clk,
         srst_n    => srst_n,
         carry_in  => carry_int,
         carry_out => carry_out,
         sel_i     => sel2,
         tsel_i    => sel1,
         x_re_i    => z_re,
         x_im_i    => z_im,
         z_re_o    => z_re_o,
         z_im_o    => z_im_o
      );

   process (clk)
   begin
      if rising_edge(clk) then
         if ctrii = 0 then
            if sel1 = '1' then
               ctrii <= to_unsigned(1, NB);
            end if;
         else
            ctrii <= ctrii + 1;
         end if;

         if ctr_o_int = 0 then
            if sel2 = '1' then
               ctr_o_int <= to_unsigned(1, NB);
            end if;
         else
            ctr_o_int <= ctr_o_int + 1;
         end if;
      end if;
   end process;

   ctr_o <= std_logic_vector(ctr_o_int);

end architecture rtl;
