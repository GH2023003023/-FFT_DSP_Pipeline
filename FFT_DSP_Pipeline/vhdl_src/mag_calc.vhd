--------------------------------------------------------------------------------
-- mag_calc.vhd
--
-- Magnitude-squared block: Mag^2 = Re^2 + Im^2, from the FFT core's signed
-- Re/Im outputs. New block (re-sized version of the reference magnitude_calc,
-- which was built for a 16-bit AXI datapath; this one matches our 24-bit core).
--
-- With IN_WIDTH = 24, each square is up to 2^46 and the sum is up to 2^47, so a
-- 2*IN_WIDTH = 48-bit unsigned result never overflows (matches the spec's
-- 48-bit magnitude-squared). Two DSP multiplies, 2-cycle pipeline; the bin
-- index and valid flag are delayed identically so all outputs stay aligned.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity mag_calc is
   generic (
      IN_WIDTH  : positive := 24;
      BIN_WIDTH : positive := 10
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;
      valid_i : in  std_logic;
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0);
      re_i    : in  signed(IN_WIDTH-1 downto 0);
      im_i    : in  signed(IN_WIDTH-1 downto 0);
      valid_o : out std_logic;
      bin_o   : out std_logic_vector(BIN_WIDTH-1 downto 0);
      mag_o   : out unsigned(2*IN_WIDTH-1 downto 0)
   );
end entity mag_calc;

architecture rtl of mag_calc is

   constant MAG_WIDTH : natural := 2*IN_WIDTH;

   -- stage 1
   signal re_sq    : unsigned(MAG_WIDTH-1 downto 0) := (others => '0');
   signal im_sq    : unsigned(MAG_WIDTH-1 downto 0) := (others => '0');
   signal valid_p1 : std_logic := '0';
   signal bin_p1   : std_logic_vector(BIN_WIDTH-1 downto 0) := (others => '0');

begin

   process (clk)
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            re_sq    <= (others => '0');
            im_sq    <= (others => '0');
            valid_p1 <= '0';
            bin_p1   <= (others => '0');
            valid_o  <= '0';
            bin_o    <= (others => '0');
            mag_o    <= (others => '0');
         else
            -- stage 1: square both components (each non-negative)
            re_sq    <= unsigned(re_i * re_i);
            im_sq    <= unsigned(im_i * im_i);
            valid_p1 <= valid_i;
            bin_p1   <= bin_i;

            -- stage 2: Re^2 + Im^2, outputs aligned
            mag_o   <= re_sq + im_sq;
            valid_o <= valid_p1;
            bin_o   <= bin_p1;
         end if;
      end if;
   end process;

end architecture rtl;
