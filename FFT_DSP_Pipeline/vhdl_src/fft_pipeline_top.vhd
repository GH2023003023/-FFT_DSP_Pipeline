--------------------------------------------------------------------------------
-- fft_pipeline_top.vhd
--
-- This is the MAIN FILE that connects all sub-blocks together.
-- Think of it like a circuit board that plugs smaller chips into each other.
--
-- Data flows like this:
--   Raw Signal --> Smooth Edges --> FFT --> Get Magnitude --+--> Find Top 10 Peaks
--                                                           |
--                                                           +--> Calculate GRMS Value
--
-- The input is a REAL signal only (no imaginary/complex part needed).
-- The FFT outputs frequencies in scrambled order but labels each one correctly,
-- so the blocks below always know which frequency they are working on.
--
-- IMPORTANT NOTE:
--   Frequency bin 0 = DC (zero frequency, no vibration).
--   MATLAB ignores bin 0, so we also ignore it (start from bin 1) by default.
--   Change TOP10_BIN_MIN to 0 if you want to include it.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;   -- Gives us std_logic (0s and 1s for wires)
use ieee.numeric_std.all;      -- Gives us math operations (add, multiply, etc.)

library work;
use work.fft_pkg.all;          -- Our own helper functions (like clog2 = log base 2)


-- ============================================================
-- ENTITY = The "outside view" of the chip
--          Lists all inputs (what goes in) and outputs (what comes out)
-- ============================================================
entity fft_pipeline_top is

   -- --------------------------------------------------------
   -- GENERICS = Settings/parameters you can change before use
   --            Like adjusting knobs before starting a machine
   -- --------------------------------------------------------
   generic (
      N             : positive := 1024;   -- Number of samples per FFT frame (frame size)
      INPUT_WIDTH   : positive := 16;     -- Each input sample = 16 bits wide (-32768 to +32767)
      TWIDDLE_WIDTH : positive := 18;     -- Sine/Cosine lookup values stored as 18-bit numbers
      OUTPUT_WIDTH  : positive := 27;     -- FFT output size: 16 (input) + 10 (log2 of 1024) + 1 = 27 bits
      MAG_WIDTH     : positive := 54;     -- Magnitude = Re^2 + Im^2, squaring 27-bit = 54-bit result
      K             : positive := 10;     -- How many top peaks to find (Top 10)
      ACC_WIDTH     : positive := 72;     -- Accumulator size for GRMS sum (big to avoid overflow)

      -- GRMS calibration constant.
      -- This number was pre-calculated to make our hardware match MATLAB's formula exactly.
      -- Formula: P5 = sqrt( sum * C ), where C = a tiny correction factor
      -- CQ2 = C × 2^68 = 67871346 (stored as an integer to avoid floating point)
      CQ2           : positive := 67871346;
      CQ2_BITS      : positive := 27;     -- CQ2 constant fits in 27 bits

      FRAC_BITS     : natural  := 34;     -- GRMS result has 34 fractional bits (like decimal places in binary)
      RAD_WIDTH     : positive := 100;    -- The number inside sqrt() is huge, needs 100 bits
      RES_WIDTH     : positive := 50;     -- Final GRMS output (P5) is 50 bits
      REM_WIDTH     : positive := 54;     -- Remainder during square root calculation = 54 bits

      -- Top-10 search range (which frequency bins to look in)
      TOP10_BIN_MIN : natural  := 1;      -- Start from bin 1 (skip DC bin 0, to match MATLAB)
      TOP10_BIN_MAX : natural  := 511;    -- End at bin 511 (positive half of spectrum only)

      -- GRMS calculation range (which bins to include in energy sum)
      GRMS_BIN_MIN  : natural  := 0;      -- Start from bin 0 (include DC for total energy)
      GRMS_BIN_MAX  : natural  := 256;    -- End at bin 256

      -- File paths where coefficient tables are stored on disk
      TWIDDLE_DIR   : string   := "C:/FFT/FFT_DSP_Pipeline/twiddle/";         -- Sine/Cosine tables for FFT
      COEFF_FILE    : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/hann_coeffs.mem" -- Hann window shape values
   );

   -- --------------------------------------------------------
   -- PORTS = The actual pins/wires connecting to the outside world
   -- --------------------------------------------------------
   port (
      -- Clock and Reset
      clk         : in  std_logic;   -- Heartbeat signal: 100 MHz = ticks 100 million times/second
      rst_n       : in  std_logic;   -- Reset (active-LOW): 0 = reset everything, 1 = run normally

      -- Input Data Stream
      valid_i     : in  std_logic;                        -- "Is this sample ready to use?" 1=yes, 0=ignore
      sample_i    : in  signed(INPUT_WIDTH-1 downto 0);  -- The actual 16-bit input sample value

      -- Top-10 Output Results
      top10_done  : out std_logic;                                     -- Pulses HIGH when Top-10 results are ready
      top10_bins  : out std_logic_vector(K*clog2(N)-1 downto 0);      -- 10 bin numbers packed: 10 × 10 bits = 100 bits total
      top10_mags  : out std_logic_vector(K*MAG_WIDTH-1 downto 0);     -- 10 magnitudes packed: 10 × 54 bits = 540 bits total

      -- GRMS Output Results
      grms_sum    : out std_logic_vector(ACC_WIDTH-1 downto 0);       -- Raw energy sum before square root (72 bits)
      grms_sum_v  : out std_logic;                                     -- "Sum is ready" flag
      grms_rad    : out std_logic_vector(RAD_WIDTH-1 downto 0);       -- Value inside sqrt(), before taking root (100 bits)
      grms_p5     : out std_logic_vector(RES_WIDTH-1 downto 0);       -- Final GRMS result P5 in fixed-point (50 bits)
      grms_p5_v   : out std_logic                                      -- "GRMS result is ready" flag
   );

end entity fft_pipeline_top;


-- ============================================================
-- ARCHITECTURE = The "inside view" of the chip
--                Describes all internal wires and how blocks connect
-- ============================================================
architecture rtl of fft_pipeline_top is

   -- How many bits needed to label a bin number (0 to 1023)
   -- clog2(1024) = 10 bits (because 2^10 = 1024)
   constant BIN_WIDTH : natural := clog2(N);

   -- --------------------------------------------------------
   -- INTERNAL SIGNALS = Wires connecting sub-blocks inside the chip
   --                    Not visible from outside
   -- --------------------------------------------------------

   -- Wire from Hann Window → FFT
   -- Carries the smoothed/windowed sample to the FFT input
   signal hw_valid  : std_logic;                        -- "Windowed sample is ready"
   signal hw_sample : signed(INPUT_WIDTH-1 downto 0);  -- The actual windowed 16-bit sample

   -- Wire from FFT → Magnitude Calculator
   -- Carries complex FFT output (real + imaginary parts)
   signal fft_valid : std_logic;                              -- "FFT result is ready"
   signal fft_bin   : std_logic_vector(BIN_WIDTH-1 downto 0); -- Which frequency bin (0 to 1023)
   signal fft_re    : signed(OUTPUT_WIDTH-1 downto 0);        -- Real part of FFT output (27 bits)
   signal fft_im    : signed(OUTPUT_WIDTH-1 downto 0);        -- Imaginary part of FFT output (27 bits)

   -- Wire from Magnitude Calc → BOTH Top10 Sorter AND GRMS Block
   -- This wire is shared - both blocks receive the same magnitude data
   signal mag_valid : std_logic;                              -- "Magnitude is ready"
   signal mag_bin   : std_logic_vector(BIN_WIDTH-1 downto 0); -- Which bin this magnitude belongs to
   signal mag       : unsigned(MAG_WIDTH-1 downto 0);         -- Magnitude value = Re^2 + Im^2 (54 bits)


begin  -- Start connecting all the sub-blocks

   -- ============================================================
   -- BLOCK 1: HANN WINDOW
   -- Purpose: Smoothly fade the edges of the input data to zero
   --          This prevents "spectral leakage" (fake frequencies appearing in FFT)
   --          Think of it like gently pressing the edges of a photo into darkness
   -- ============================================================
   u_hann : entity work.hann_window
      generic map (
         SAMPLE_WIDTH => INPUT_WIDTH,    -- Input samples are 16 bits
         COEFF_WIDTH  => 16,             -- Window shape coefficients are 16 bits
         N            => N,              -- Process 1024 samples per frame
         SHIFT        => 15,             -- Shift right 15 bits after multiply (prevent overflow)
         COEFF_FILE   => COEFF_FILE      -- Load window shape from this file
      )
      port map (
         clk      => clk,               -- Connect clock
         rst_n    => rst_n,             -- Connect reset
         valid_i  => valid_i,           -- Receive "input ready" flag
         sample_i => sample_i,          -- Receive raw input samples
         valid_o  => hw_valid,          -- Send "windowed sample ready" flag to FFT
         sample_o => hw_sample          -- Send windowed sample to FFT
      );


   -- ============================================================
   -- BLOCK 2: FFT CORE
   -- Purpose: Break the signal into individual frequencies
   --          Like splitting white light into rainbow colors through a prism
   --          Takes 1024 time-domain samples → outputs 1024 frequency bins
   -- ============================================================
   u_fft : entity work.fft
      generic map (
         N            => N,              -- 1024-point FFT
         INPUT_WIDTH  => INPUT_WIDTH,    -- 16-bit input
         TWIDDLE_WIDTH=> TWIDDLE_WIDTH,  -- 18-bit sine/cosine precision
         OUTPUT_WIDTH => OUTPUT_WIDTH,   -- 27-bit output
         TWIDDLE_DIR  => TWIDDLE_DIR     -- Load sine/cosine tables from this folder
      )
      port map (
         clk        => clk,             -- Connect clock
         arst_n     => rst_n,           -- Connect reset (async reset)
         en         => hw_valid,        -- Only run when Hann window says data is valid
         valid      => fft_valid,       -- Signal to say "FFT result is ready"
         data_ctr_o => fft_bin,         -- Output: which bin number this result is for
         data_re_i  => hw_sample,       -- Input: windowed real sample
         data_im_i  => (others => '0'), -- Input: imaginary part = ZERO (real signal only)
         data_re_o  => fft_re,          -- Output: real part of FFT result
         data_im_o  => fft_im           -- Output: imaginary part of FFT result
      );


   -- ============================================================
   -- BLOCK 3: MAGNITUDE CALCULATOR
   -- Purpose: Convert complex FFT output (Re, Im) into a single strength value
   --          Formula: Magnitude = Re^2 + Im^2
   --          (We skip the square root here to save hardware resources)
   -- ============================================================
   u_mag : entity work.mag_calc
      generic map (
         IN_WIDTH  => OUTPUT_WIDTH,     -- FFT output is 27 bits wide
         BIN_WIDTH => BIN_WIDTH         -- Bin labels are 10 bits wide
      )
      port map (
         clk     => clk,               -- Connect clock
         rst_n   => rst_n,             -- Connect reset
         valid_i => fft_valid,         -- Receive "FFT result ready" flag
         bin_i   => fft_bin,           -- Receive bin number from FFT
         re_i    => fft_re,            -- Receive real part from FFT
         im_i    => fft_im,            -- Receive imaginary part from FFT
         valid_o => mag_valid,         -- Send "magnitude ready" to both Top10 and GRMS
         bin_o   => mag_bin,           -- Pass bin number forward (same bin, just forwarded)
         mag_o   => mag                -- Send computed magnitude (Re^2+Im^2) forward
      );


   -- ============================================================
   -- BLOCK 4: TOP-10 SORTER
   -- Purpose: Watch all 1024 magnitude values come in, keep only the 10 largest
   --          Like a scoreboard that only shows the top 10 high scores
   --          Only looks at bins 1-511 (ignores DC and mirror frequencies)
   -- ============================================================
   u_top10 : entity work.top10_sorter
      generic map (
         MAG_WIDTH => MAG_WIDTH,        -- Magnitudes are 54 bits
         BIN_WIDTH => BIN_WIDTH,        -- Bin labels are 10 bits
         K         => K,                -- Keep top 10 results
         N         => N,                -- Total 1024 bins to process
         BIN_MIN   => TOP10_BIN_MIN,    -- Start from bin 1 (skip DC)
         BIN_MAX   => TOP10_BIN_MAX     -- Stop at bin 511
      )
      port map (
         clk     => clk,               -- Connect clock
         rst_n   => rst_n,             -- Connect reset
         valid_i => mag_valid,         -- Receive "magnitude ready" from mag_calc
         bin_i   => mag_bin,           -- Receive bin number
         mag_i   => mag,               -- Receive magnitude value
         done_o  => top10_done,        -- Pulse HIGH when all 1024 bins are sorted
         bins_o  => top10_bins,        -- Output: top 10 bin numbers (100 bits total)
         mags_o  => top10_mags         -- Output: top 10 magnitudes (540 bits total)
      );


   -- ============================================================
   -- BLOCK 5: GRMS BLOCK
   -- Purpose: Calculate the overall vibration energy of the signal
   --          Steps: Sum all magnitudes in bins 0-256
   --                 Multiply by calibration constant (CQ2)
   --                 Take square root → gives GRMS (P5) value
   --          This tells you the total "power" or "intensity" of the vibration
   -- ============================================================
   u_grms : entity work.grms_block
      generic map (
         MAG_WIDTH => MAG_WIDTH,        -- Magnitudes are 54 bits
         BIN_WIDTH => BIN_WIDTH,        -- Bin labels are 10 bits
         ACC_WIDTH => ACC_WIDTH,        -- Accumulator is 72 bits (prevents overflow during sum)
         N         => N,                -- 1024 total bins
         BIN_MIN   => GRMS_BIN_MIN,     -- Include bin 0 (DC) in energy sum
         BIN_MAX   => GRMS_BIN_MAX,     -- Sum up to bin 256
         CQ2       => CQ2,              -- Calibration constant to match MATLAB output
         CQ2_BITS  => CQ2_BITS,         -- Constant is 27 bits
         FRAC_BITS => FRAC_BITS,        -- Result has 34 fractional bits (fixed-point precision)
         RAD_WIDTH => RAD_WIDTH,        -- Intermediate sqrt input is 100 bits
         RES_WIDTH => RES_WIDTH,        -- Final result is 50 bits
         REM_WIDTH => REM_WIDTH         -- Square root remainder is 54 bits
      )
      port map (
         clk       => clk,             -- Connect clock
         rst_n     => rst_n,           -- Connect reset
         valid_i   => mag_valid,       -- Receive "magnitude ready" (same stream as Top10)
         bin_i     => mag_bin,         -- Receive bin number
         mag_i     => mag,             -- Receive magnitude value
         sum_o     => grms_sum,        -- Output: raw energy sum (before sqrt)
         sum_valid => grms_sum_v,      -- Output: "sum is ready" flag
         rad_o     => grms_rad,        -- Output: value inside sqrt (before taking root)
         p5_o      => grms_p5,         -- Output: final GRMS result P5
         p5_valid  => grms_p5_v,       -- Output: "GRMS result is ready" flag
         busy_o    => open             -- "I am busy" signal - not used, left unconnected
      );

end architecture rtl;  -- End of chip design