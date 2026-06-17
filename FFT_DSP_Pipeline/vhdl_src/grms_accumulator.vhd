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
      MAG_WIDTH : positive := 48;   -- bits per mag^2 sample (each < 2^47)
      BIN_WIDTH : positive := 10;   -- bits in the bin index
      ACC_WIDTH : positive := 72;   -- running-sum width (oversized for safety)
      N         : positive := 1024; -- FFT size; last bin index is N-1
      BIN_MIN   : natural  := 0;    -- lowest bin counted toward the sum
      BIN_MAX   : natural  := 256   -- highest bin counted toward the sum
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;                              -- active-low sync reset
      valid_i : in  std_logic;                              -- a real (bin,mag) beat this cycle
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0); -- index of the current bin
      mag_i   : in  unsigned(MAG_WIDTH-1 downto 0);         -- mag^2 of the current bin
      sum_o   : out std_logic_vector(ACC_WIDTH-1 downto 0); -- finished band sum (held until next frame)
      done_o  : out std_logic                               -- 1-cycle pulse when sum_o is valid
   );
end entity grms_accumulator;

architecture rtl of grms_accumulator is

   -- Running accumulator: the partial Σ mag^2 built up across the current frame.
   signal acc : unsigned(ACC_WIDTH-1 downto 0) := (others => '0');

begin

   process (clk)
      variable bin_u    : unsigned(BIN_WIDTH-1 downto 0); -- bin index as a number
      variable is_start : boolean;                        -- true on the frame's first bin (bin 0)
      variable is_last  : boolean;                        -- true on the frame's last bin (bin N-1)
      variable in_rng   : boolean;                        -- true if this bin is inside the band
      variable base     : unsigned(ACC_WIDTH-1 downto 0); -- value to add this bin onto
      variable new_acc  : unsigned(ACC_WIDTH-1 downto 0); -- accumulator value after this bin
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            -- Reset: clear the running sum and the published outputs.
            acc    <= (others => '0');
            sum_o  <= (others => '0');
            done_o <= '0';
         else
            done_o <= '0';   -- done is a pulse: default low, raised only on the last bin

            -- Decode this beat from the bin index (the frame's timing is derived
            -- purely from which bin is presented, not from a separate start signal).
            bin_u    := unsigned(bin_i);
            is_start := (valid_i = '1') and (bin_u = 0);                -- bin 0 begins a new frame
            is_last  := (valid_i = '1') and (to_integer(bin_u) = N-1);  -- bin N-1 ends the frame
            in_rng   := (to_integer(bin_u) >= BIN_MIN) and (to_integer(bin_u) <= BIN_MAX); -- band test

            -- On the first bin, restart from zero (clear is "fused" into this add,
            -- so bin 0's own mag^2 is included). Otherwise keep accumulating.
            if is_start then
               base := (others => '0');
            else
               base := acc;
            end if;

            -- Add this bin's mag^2 only if it is a valid in-band beat; resize widens
            -- the MAG_WIDTH sample up to the ACC_WIDTH accumulator before adding.
            if (valid_i = '1') and in_rng then
               new_acc := base + resize(mag_i, ACC_WIDTH);
            else
               new_acc := base;
            end if;

            acc <= new_acc;   -- register the updated running sum for the next cycle

            -- On the last bin of the frame, all in-band bins have already been
            -- added, so publish the completed sum and pulse done for one cycle.
            if is_last then
               sum_o  <= std_logic_vector(new_acc);
               done_o <= '1';
            end if;
         end if;
      end if;
   end process;

end architecture rtl;
