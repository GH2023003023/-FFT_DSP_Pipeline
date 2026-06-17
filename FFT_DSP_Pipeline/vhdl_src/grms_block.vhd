--------------------------------------------------------------------------------
-- grms_block.vhd
--
-- Top of the GRMS/P5 chain. New block (not in the reference Verilog).
-- Wires grms_accumulator -> grms_scale -> grms_sqrt and exposes every
-- intermediate so verification can proceed in stages (sum, then scaling/radicand,
-- then sqrt, then the final P5), as the spec requires.
--
--   stream {valid,bin,mag}  --> [accumulator] --sum--> [scale] --rad--> [sqrt] --> P5
--
-- Outputs:
--   sum_o   : Σ mag^2 over bins BIN_MIN..BIN_MAX (Q0, ACC_WIDTH bits)
--   rad_o   : radicand sum*CQ2 (debug / scaling check, RAD_WIDTH bits)
--   p5_o    : P5 in Q(FRAC_BITS)  (P5 = p5_o / 2^FRAC_BITS)
--   sum_valid / p5_valid : 1-cycle done pulses for the respective stages
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity grms_block is
   -- Generics are just passed straight down to the three sub-blocks; collecting
   -- them here lets the whole chain be re-parameterised from one place.
   generic (
      MAG_WIDTH : positive := 48;          -- bits in each incoming mag^2 sample
      BIN_WIDTH : positive := 10;          -- bits in the bin index (1024 bins -> 10 bits)
      ACC_WIDTH : positive := 72;          -- accumulator / band-sum width (big for headroom)
      N         : positive := 1024;        -- FFT size; bins run 0..N-1 per frame
      BIN_MIN   : natural  := 0;           -- first bin included in the GRMS band
      BIN_MAX   : natural  := 256;         -- last  bin included in the GRMS band
      CQ2       : positive := 139000517;   -- physical constant C scaled by 2^(2*FRAC_BITS)
      CQ2_BITS  : positive := 28;          -- bit width of CQ2
      FRAC_BITS : natural  := 24;          -- fractional bits of the final P5 (Q24)
      RAD_WIDTH : positive := 100;         -- radicand width = ACC_WIDTH + CQ2_BITS
      RES_WIDTH : positive := 50;          -- sqrt result width = RAD_WIDTH/2
      REM_WIDTH : positive := 54           -- sqrt remainder scratch width
   );
   port (
      clk       : in  std_logic;
      rst_n     : in  std_logic;                            -- active-low synchronous reset
      -- Input stream: one (bin, mag^2) beat per cycle when valid_i is high.
      valid_i   : in  std_logic;                            -- this beat carries a real sample
      bin_i     : in  std_logic_vector(BIN_WIDTH-1 downto 0);  -- which FFT bin this sample is
      mag_i     : in  unsigned(MAG_WIDTH-1 downto 0);          -- the bin's magnitude^2
      -- Stage 1 output (band sum) -- exposed so the sum can be checked on its own.
      sum_o     : out std_logic_vector(ACC_WIDTH-1 downto 0);  -- Σ mag^2 over the band
      sum_valid : out std_logic;                              -- 1-cycle pulse: sum_o is ready
      -- Stage 2 output (radicand) -- debug tap on the scaling step.
      rad_o     : out std_logic_vector(RAD_WIDTH-1 downto 0);  -- sum * CQ2
      -- Stage 3 output (final P5) -- the actual GRMS-style result.
      p5_o      : out std_logic_vector(RES_WIDTH-1 downto 0);  -- P5 in Q(FRAC_BITS): value = p5_o/2^24
      p5_valid  : out std_logic;                              -- 1-cycle pulse: p5_o is ready
      busy_o    : out std_logic                               -- sqrt iteration in progress
   );
end entity grms_block;

architecture rtl of grms_block is

   -- Internal wires that connect one stage's output to the next stage's input.
   -- They carry the same data that is also published on the ports above.
   signal sum         : std_logic_vector(ACC_WIDTH-1 downto 0);  -- accumulator -> scale
   signal acc_done    : std_logic;                               -- accumulator done -> scale start
   signal rad         : std_logic_vector(RAD_WIDTH-1 downto 0);  -- scale -> sqrt
   signal scale_valid : std_logic;                               -- scale done -> sqrt start

begin

   -- Stage 1: accumulate Σ mag^2 over the bin band for each frame.
   u_acc : entity work.grms_accumulator
      generic map (
         MAG_WIDTH => MAG_WIDTH, BIN_WIDTH => BIN_WIDTH, ACC_WIDTH => ACC_WIDTH,
         N => N, BIN_MIN => BIN_MIN, BIN_MAX => BIN_MAX
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => valid_i,
         bin_i => bin_i, mag_i => mag_i, sum_o => sum, done_o => acc_done
      );

   -- Stage 2: multiply the band sum by the scaled constant CQ2 to form the radicand.
   -- It starts (valid_i) the cycle the accumulator reports done (acc_done).
   u_scale : entity work.grms_scale
      generic map (
         ACC_WIDTH => ACC_WIDTH, CQ2 => CQ2, CQ2_BITS => CQ2_BITS,
         FRAC_BITS => FRAC_BITS, RAD_WIDTH => RAD_WIDTH
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => acc_done, sum_i => sum,
         valid_o => scale_valid, rad_o => rad
      );

   -- Stage 3: integer square root of the radicand -> final P5 (Q24).
   -- It starts when the scale stage flags its product valid (scale_valid).
   u_sqrt : entity work.grms_sqrt
      generic map (
         RAD_WIDTH => RAD_WIDTH, RES_WIDTH => RES_WIDTH, REM_WIDTH => REM_WIDTH,
         FRAC_BITS => FRAC_BITS
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => scale_valid, rad_i => rad,
         busy_o => busy_o, valid_o => p5_valid, p5_o => p5_o
      );

   -- Mirror the internal stage-1/stage-2 signals out to the debug ports.
   sum_o     <= sum;        -- band sum
   sum_valid <= acc_done;   -- band-sum-ready pulse
   rad_o     <= rad;        -- radicand (p5_o/p5_valid come straight from u_sqrt)

end architecture rtl;
