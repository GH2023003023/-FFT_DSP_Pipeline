--------------------------------------------------------------------------------
-- top10_sorter.vhd
--
-- Streaming Top-K (K=10) detector. New block (not in the reference Verilog).
--
-- Watches the {valid, bin, mag} stream from mag_calc and maintains a K-deep
-- register array sorted descending by magnitude. Each valid in-range beat does
-- one parallel compare-and-shift (an insertion sort step) -- no full re-sort,
-- so cost is K magnitude comparators + a shift register. This matches the
-- spec's preference for an insertion architecture over array sorting.
--
-- Frame boundaries are derived from the bin index (the FFT emits every bin
-- 0..N-1 exactly once per frame):
--   bin = 0     -> start of frame: working list is cleared (base = zeros)
--   bin = N-1   -> last beat: results are latched to the outputs + done pulse
-- The clear is fused with the same-cycle insert (insertion runs on the cleared
-- base), so a frame that starts immediately after the previous one still works.
--
-- Only bins in [BIN_MIN, BIN_MAX] are considered (default 0..511, the useful
-- half of a real FFT). NOTE: the provided MATLAB excludes DC -> set BIN_MIN = 1
-- to match it exactly.
--
-- Outputs are flattened vectors, rank 0 (largest) in the lowest slice:
--   bins_o[(r+1)*BIN_WIDTH-1 : r*BIN_WIDTH]  = bin of rank r
--   mags_o[(r+1)*MAG_WIDTH-1 : r*MAG_WIDTH]  = magnitude of rank r
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity top10_sorter is
   generic (
      MAG_WIDTH : positive := 48;
      BIN_WIDTH : positive := 10;
      K         : positive := 10;
      N         : positive := 1024;   -- FFT length (frame = bins 0..N-1)
      BIN_MIN   : natural  := 0;       -- lowest bin considered (set 1 to drop DC)
      BIN_MAX   : natural  := 511      -- highest bin considered
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;
      valid_i : in  std_logic;
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0);
      mag_i   : in  unsigned(MAG_WIDTH-1 downto 0);
      done_o  : out std_logic;
      bins_o  : out std_logic_vector(K*BIN_WIDTH-1 downto 0);
      mags_o  : out std_logic_vector(K*MAG_WIDTH-1 downto 0)
   );
end entity top10_sorter;

architecture rtl of top10_sorter is

   type mag_arr_t is array (0 to K-1) of unsigned(MAG_WIDTH-1 downto 0);
   type bin_arr_t is array (0 to K-1) of std_logic_vector(BIN_WIDTH-1 downto 0);

   signal wmag : mag_arr_t := (others => (others => '0'));
   signal wbin : bin_arr_t := (others => (others => '0'));
   signal pub  : std_logic := '0';

begin

   process (clk)
      variable bmag    : mag_arr_t;
      variable bbin    : bin_arr_t;
      variable gt      : std_logic_vector(0 to K-1);
      variable bin_u   : unsigned(BIN_WIDTH-1 downto 0);
      variable is_start: boolean;
      variable is_last : boolean;
      variable in_rng  : boolean;
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            wmag    <= (others => (others => '0'));
            wbin    <= (others => (others => '0'));
            pub     <= '0';
            done_o  <= '0';
            bins_o  <= (others => '0');
            mags_o  <= (others => '0');
         else
            done_o <= '0';
            pub    <= '0';

            bin_u    := unsigned(bin_i);
            is_start := (valid_i = '1') and (bin_u = 0);
            is_last  := (valid_i = '1') and (to_integer(bin_u) = N-1);
            in_rng   := (to_integer(bin_u) >= BIN_MIN) and (to_integer(bin_u) <= BIN_MAX);

            -- base list: cleared at start of frame, otherwise the running list
            if is_start then
               bmag := (others => (others => '0'));
               bbin := (others => (others => '0'));
            else
               bmag := wmag;
               bbin := wbin;
            end if;

            if valid_i = '1' and in_rng then
               -- monotonic "greater-than" mask over the sorted base
               for i in 0 to K-1 loop
                  if mag_i > bmag(i) then
                     gt(i) := '1';
                  else
                     gt(i) := '0';
                  end if;
               end loop;
               -- insertion: place mag_i at the first cell it beats, shift the rest down
               for i in 0 to K-1 loop
                  if gt(i) = '1' then
                     if i = 0 then
                        wmag(i) <= mag_i;     wbin(i) <= bin_i;
                     elsif gt(i-1) = '0' then
                        wmag(i) <= mag_i;     wbin(i) <= bin_i;
                     else
                        wmag(i) <= bmag(i-1); wbin(i) <= bbin(i-1);
                     end if;
                  else
                     wmag(i) <= bmag(i);      wbin(i) <= bbin(i);
                  end if;
               end loop;
            else
               -- no insert (out of range / idle): just carry the base forward
               wmag <= bmag;
               wbin <= bbin;
            end if;

            -- publish one cycle after the last beat (so the final insert is in)
            if is_last then
               pub <= '1';
            end if;
            if pub = '1' then
               done_o <= '1';
               for i in 0 to K-1 loop
                  bins_o((i+1)*BIN_WIDTH-1 downto i*BIN_WIDTH) <= wbin(i);
                  mags_o((i+1)*MAG_WIDTH-1 downto i*MAG_WIDTH) <= std_logic_vector(wmag(i));
               end loop;
            end if;
         end if;
      end if;
   end process;

end architecture rtl;
