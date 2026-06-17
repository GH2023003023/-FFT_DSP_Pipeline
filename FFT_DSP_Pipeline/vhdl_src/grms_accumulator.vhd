--------------------------------------------------------------------------------
-- grms_accumulator.vhd
--
-- First stage of the GRMS/P5 chain. New block (not in the reference Verilog).
--
-- Sums the magnitude-squared values over bins BIN_MIN..BIN_MAX (default 0..256,
-- i.e. 257 bins) of each FFT frame:  sum = Σ mag^2[k].
-- The 16-bit "bin tag" carried alongside is an identifier only and is NOT part
-- of the math (it just selects which bins are in range).
--
-- Each mag^2 is up to 2^47 and there are 257 of them, so the running sum can
-- reach ~257*2^47 < 2^56. ACC_WIDTH = 72 bits is used (spec preference) -- huge
-- headroom, never overflows.
--
-- Framing is taken from the bin index (every bin 0..N-1 appears once per frame):
--   bin = 0    -> start: accumulator base is cleared (fused with this cycle's add)
--   bin = N-1  -> last beat: completed sum is registered to sum_o + done pulse
-- All in-range bins (0..256) are seen before the last beat, so the published
-- sum is always complete.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity grms_accumulator is
   generic (
      MAG_WIDTH : positive := 48;
      BIN_WIDTH : positive := 10;
      ACC_WIDTH : positive := 72;
      N         : positive := 1024;
      BIN_MIN   : natural  := 0;
      BIN_MAX   : natural  := 256
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;
      valid_i : in  std_logic;
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0);
      mag_i   : in  unsigned(MAG_WIDTH-1 downto 0);
      sum_o   : out std_logic_vector(ACC_WIDTH-1 downto 0);
      done_o  : out std_logic
   );
end entity grms_accumulator;

architecture rtl of grms_accumulator is

   signal acc : unsigned(ACC_WIDTH-1 downto 0) := (others => '0');

begin

   process (clk)
      variable bin_u    : unsigned(BIN_WIDTH-1 downto 0);
      variable is_start : boolean;
      variable is_last  : boolean;
      variable in_rng   : boolean;
      variable base     : unsigned(ACC_WIDTH-1 downto 0);
      variable new_acc  : unsigned(ACC_WIDTH-1 downto 0);
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            acc    <= (others => '0');
            sum_o  <= (others => '0');
            done_o <= '0';
         else
            done_o <= '0';

            bin_u    := unsigned(bin_i);
            is_start := (valid_i = '1') and (bin_u = 0);
            is_last  := (valid_i = '1') and (to_integer(bin_u) = N-1);
            in_rng   := (to_integer(bin_u) >= BIN_MIN) and (to_integer(bin_u) <= BIN_MAX);

            if is_start then
               base := (others => '0');
            else
               base := acc;
            end if;

            if (valid_i = '1') and in_rng then
               new_acc := base + resize(mag_i, ACC_WIDTH);
            else
               new_acc := base;
            end if;

            acc <= new_acc;

            if is_last then
               sum_o  <= std_logic_vector(new_acc);
               done_o <= '1';
            end if;
         end if;
      end if;
   end process;

end architecture rtl;
