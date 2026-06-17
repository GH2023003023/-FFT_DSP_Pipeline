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
      -- IN_WIDTH : bit width of each FFT output component (Re and Im are this wide).
      IN_WIDTH  : positive := 24;
      -- BIN_WIDTH : bit width of the bin index tag (10 bits -> bins 0..1023).
      BIN_WIDTH : positive := 10
   );
   port (
      clk     : in  std_logic;                              -- system clock
      rst_n   : in  std_logic;                              -- active-LOW synchronous reset
      -- Input side: one beat of the FFT stream. Every data sample (re_i/im_i)
      -- travels together with its bin tag (bin_i) and a valid flag (valid_i).
      valid_i : in  std_logic;                              -- '1' when re_i/im_i/bin_i carry real data
      bin_i   : in  std_logic_vector(BIN_WIDTH-1 downto 0); -- which FFT bin this sample belongs to
      re_i    : in  signed(IN_WIDTH-1 downto 0);            -- real part (signed)
      im_i    : in  signed(IN_WIDTH-1 downto 0);            -- imaginary part (signed)
      -- Output side: same companions, delayed to stay aligned with the result.
      valid_o : out std_logic;                              -- '1' when mag_o/bin_o are valid
      bin_o   : out std_logic_vector(BIN_WIDTH-1 downto 0); -- bin tag, delayed to match mag_o
      -- mag_o : magnitude-squared = Re^2 + Im^2. Squaring doubles the bit width,
      -- so the result is 2*IN_WIDTH bits wide and is always non-negative (unsigned).
      mag_o   : out unsigned(2*IN_WIDTH-1 downto 0)
   );
end entity mag_calc;

architecture rtl of mag_calc is

   -- MAG_WIDTH : width of the squared result. A product of two N-bit numbers
   -- needs up to 2N bits, so the magnitude-squared is 2*IN_WIDTH bits wide.
   constant MAG_WIDTH : natural := 2*IN_WIDTH;

   -- Stage-1 pipeline registers. The block is a 2-cycle pipeline:
   --   stage 1 squares Re and Im; stage 2 adds them.
   -- The bin tag and valid flag are delayed through the SAME number of stages so
   -- that, at the output, mag_o / bin_o / valid_o all describe the same sample.
   signal re_sq    : unsigned(MAG_WIDTH-1 downto 0) := (others => '0'); -- Re^2 (stage-1 result)
   signal im_sq    : unsigned(MAG_WIDTH-1 downto 0) := (others => '0'); -- Im^2 (stage-1 result)
   signal valid_p1 : std_logic := '0';                                 -- valid_i delayed by 1 cycle
   signal bin_p1   : std_logic_vector(BIN_WIDTH-1 downto 0) := (others => '0'); -- bin_i delayed by 1 cycle

begin

   -- Single clocked process implementing both pipeline stages. Everything here
   -- is synchronous to the rising clock edge.
   process (clk)
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            -- Synchronous reset: clear every register (and both output pipeline
            -- stages) so the block starts from a known, all-zero state.
            re_sq    <= (others => '0');
            im_sq    <= (others => '0');
            valid_p1 <= '0';
            bin_p1   <= (others => '0');
            valid_o  <= '0';
            bin_o    <= (others => '0');
            mag_o    <= (others => '0');
         else
            -- Stage 1: square both components. re_i*re_i is a signed*signed
            -- product, but a square is always >= 0, so we reinterpret the result
            -- as unsigned. This maps onto a DSP hardware multiplier (one per
            -- component). In parallel, delay the valid/bin companions by 1 cycle
            -- so they stay lined up with re_sq/im_sq.
            re_sq    <= unsigned(re_i * re_i);
            im_sq    <= unsigned(im_i * im_i);
            valid_p1 <= valid_i;
            bin_p1   <= bin_i;

            -- Stage 2: add the two squares to form Re^2 + Im^2, and advance the
            -- once-delayed valid/bin to the outputs. After these two stages,
            -- mag_o, valid_o and bin_o all correspond to the same input beat.
            mag_o   <= re_sq + im_sq;
            valid_o <= valid_p1;
            bin_o   <= bin_p1;
         end if;
      end if;
   end process;

end architecture rtl;
