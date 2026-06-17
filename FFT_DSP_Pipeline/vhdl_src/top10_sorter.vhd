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
      MAG_WIDTH : positive := 48;      -- bit width of each magnitude value (from mag_calc)
      BIN_WIDTH : positive := 10;      -- bit width of a bin index (10 -> 0..1023)
      K         : positive := 10;      -- how many "top" peaks to keep (Top-10)
      N         : positive := 1024;    -- FFT length (one frame = bins 0..N-1)
      BIN_MIN   : natural  := 0;       -- lowest bin considered (set 1 to drop DC)
      BIN_MAX   : natural  := 511      -- highest bin considered
   );
   port (
      clk     : in  std_logic;                              -- system clock
      rst_n   : in  std_logic;                              -- active-LOW synchronous reset
      -- Input stream from mag_calc: a magnitude with its bin tag and valid flag.
      valid_i : in  std_logic;                              -- '1' when bin_i/mag_i are valid
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0); -- bin index of this magnitude
      mag_i   : in  unsigned(MAG_WIDTH-1 downto 0);         -- magnitude-squared for this bin
      -- Results, produced once per frame:
      done_o  : out std_logic;                                 -- one-cycle pulse: results valid this cycle
      bins_o  : out std_logic_vector(K*BIN_WIDTH-1 downto 0);  -- K bin indices, packed (rank 0 in lowest slice)
      mags_o  : out std_logic_vector(K*MAG_WIDTH-1 downto 0)   -- K magnitudes, packed (same order as bins_o)
   );
end entity top10_sorter;

architecture rtl of top10_sorter is

   -- The "working list" is K cells held as two parallel arrays (one for the
   -- magnitude, one for the matching bin), kept sorted largest-first.
   type mag_arr_t is array (0 to K-1) of unsigned(MAG_WIDTH-1 downto 0);
   type bin_arr_t is array (0 to K-1) of std_logic_vector(BIN_WIDTH-1 downto 0);

   signal wmag : mag_arr_t := (others => (others => '0')); -- working magnitudes, index 0 = largest
   signal wbin : bin_arr_t := (others => (others => '0')); -- working bins, aligned with wmag
   -- pub : "publish next cycle" flag. Set on the last beat of a frame so the
   -- outputs are latched one cycle later, after that beat's insert has settled.
   signal pub  : std_logic := '0';

begin

   -- Single clocked process. Per valid in-range beat it performs one insertion
   -- step into the sorted working list; at frame end it publishes the results.
   process (clk)
      -- Local "base" copies the running list into variables so that the compare
      -- and the parallel shift below all see one consistent snapshot this cycle.
      variable bmag    : mag_arr_t;                        -- base magnitudes for this cycle's insert
      variable bbin    : bin_arr_t;                        -- base bins for this cycle's insert
      variable gt      : std_logic_vector(0 to K-1);       -- gt(i)='1' if new mag beats base cell i
      variable bin_u   : unsigned(BIN_WIDTH-1 downto 0);   -- bin_i as a number, for comparisons
      variable is_start: boolean;                          -- true on bin 0 (frame start)
      variable is_last : boolean;                          -- true on bin N-1 (frame end)
      variable in_rng  : boolean;                          -- true if bin is within [BIN_MIN, BIN_MAX]
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            -- Synchronous reset: empty the working list and clear all outputs.
            wmag    <= (others => (others => '0'));
            wbin    <= (others => (others => '0'));
            pub     <= '0';
            done_o  <= '0';
            bins_o  <= (others => '0');
            mags_o  <= (others => '0');
         else
            -- Default the pulse outputs LOW; they go HIGH only on the right cycle.
            done_o <= '0';
            pub    <= '0';

            -- Decode this beat's bin index. The block self-frames from the bin
            -- tag: the FFT emits each bin 0..N-1 exactly once per frame, so bin 0
            -- marks a new frame and bin N-1 marks the last beat of the frame.
            bin_u    := unsigned(bin_i);
            is_start := (valid_i = '1') and (bin_u = 0);
            is_last  := (valid_i = '1') and (to_integer(bin_u) = N-1);
            in_rng   := (to_integer(bin_u) >= BIN_MIN) and (to_integer(bin_u) <= BIN_MAX);

            -- Choose the base list for this cycle's insert. At frame start we use
            -- a cleared (all-zero) base so the new frame starts fresh; otherwise
            -- we carry the running list forward. Note the clear is FUSED with the
            -- insert: bin 0's own magnitude is inserted into the cleared base in
            -- the same cycle, so back-to-back frames lose no data.
            if is_start then
               bmag := (others => (others => '0'));
               bbin := (others => (others => '0'));
            else
               bmag := wmag;
               bbin := wbin;
            end if;

            if valid_i = '1' and in_rng then
               -- Step 1 - compare. Build a mask gt(i)='1' wherever the new value
               -- is larger than base cell i. Because the base is sorted largest-
               -- first, this mask is monotonic: once it turns '1' it stays '1'.
               -- The first '1' marks the insertion position.
               for i in 0 to K-1 loop
                  if mag_i > bmag(i) then
                     gt(i) := '1';
                  else
                     gt(i) := '0';
                  end if;
               end loop;
               -- Step 2 - insert and shift, all cells in parallel (one insertion-
               -- sort step). For each cell i:
               --   * gt(i)='0'              -> keep the base value (above insert point).
               --   * gt(i)='1' and it is the FIRST such cell (i=0, or gt(i-1)='0')
               --                            -> this is the insertion slot: write the new value.
               --   * gt(i)='1' but not first -> shift the base value down from cell i-1.
               -- The cell that would have been pushed past index K-1 is simply
               -- dropped, so the list always keeps the K largest values.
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
               -- No insert this cycle (invalid beat, or bin outside the range):
               -- just carry the base list forward unchanged.
               wmag <= bmag;
               wbin <= bbin;
            end if;

            -- Frame end handling. On the last beat (bin N-1) we set pub, which
            -- defers publishing by one cycle so that this beat's insert has been
            -- committed into wmag/wbin (those updates only take effect next clock).
            if is_last then
               pub <= '1';
            end if;
            -- One cycle later: emit the done pulse and flatten the sorted working
            -- list into the packed output buses. Rank r occupies bits
            -- [(r+1)*WIDTH-1 : r*WIDTH], so rank 0 (the largest) sits in the
            -- lowest slice of each bus.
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
