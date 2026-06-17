--------------------------------------------------------------------------------
-- tb_fft_pipeline.vhd   (SIMULATION source, not for synthesis)
--
-- Drives one 1024-sample frame of data_5.csv (pre-quantized by the MATLAB
-- golden script to x16_input.txt) through fft_pipeline_top, then prints the
-- hardware's Top-10 (bin + Mag^2 in hex) and GRMS results (sum, P5q in hex) so
-- they can be compared against golden_results.txt.
--
-- Input is read from x16_input.txt (1024 signed integers = round(csv*4096),
-- 16-bit). The hann_window inside the DUT applies the Hann window in hardware;
-- the testbench only supplies the raw quantized samples, exactly as MATLAB did.
--
-- Compare against MATLAB golden (bins 1..511 / GRMS 0..256):
--   rank0 bin=469 magsq=0x578059344A ... ;  GRMS_SUM=0xCABC0D4BF56 ; P5Q=0xA3EF6806F
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;   -- for round() (quantizing the raw CSV)
use std.textio.all;
use std.env.all;

entity tb_fft_pipeline is
end entity tb_fft_pipeline;

architecture sim of tb_fft_pipeline is

   -- must match fft_pipeline_top defaults
   constant N      : integer := 1024;
   constant IN_W   : integer := 16;
   constant BIN_W  : integer := 10;     -- clog2(N)
   constant MAG_W  : integer := 54;
   constant ACC_W  : integer := 72;
   constant RAD_W  : integer := 100;
   constant RES_W  : integer := 50;
   constant K      : integer := 10;

   -- RAW input data file: one real sample per line. Quantized to 16-bit (x4096)
   -- inside this testbench, so you can feed ANY CSV directly (no MATLAB needed).
   -- To test a new file: overwrite this file with your 1024 values, re-run.
   constant STIM_FILE : string := "C:/FFT/FFT_DSP_Pipeline/input.csv";

   -- results are auto-saved here after every run (Top-10 + GRMS + P5)
   constant RESULT_FILE : string := "C:/FFT/FFT_DSP_Pipeline/sim_results.txt";

   -- DUT interface signals driven/observed by this testbench
   signal clk        : std_logic := '0';                  -- 100 MHz simulation clock
   signal rst_n      : std_logic := '0';                  -- active-LOW reset to the DUT
   signal valid_i    : std_logic := '0';                  -- "sample valid" strobe into the DUT
   signal sample_i   : signed(IN_W-1 downto 0) := (others => '0');  -- quantized 16-bit sample

   signal top10_done : std_logic;
   signal top10_bins : std_logic_vector(K*BIN_W-1 downto 0);
   signal top10_mags : std_logic_vector(K*MAG_W-1 downto 0);
   signal grms_sum   : std_logic_vector(ACC_W-1 downto 0);
   signal grms_sum_v : std_logic;
   signal grms_rad   : std_logic_vector(RAD_W-1 downto 0);
   signal grms_p5    : std_logic_vector(RES_W-1 downto 0);
   signal grms_p5_v  : std_logic;

   -- separated Top-10 for easy waveform viewing (each rank on its own row)
   type bin_arr_t is array (0 to K-1) of std_logic_vector(BIN_W-1 downto 0);
   type mag_arr_t is array (0 to K-1) of std_logic_vector(MAG_W-1 downto 0);
   signal top_bin : bin_arr_t;
   signal top_mag : mag_arr_t;

   -- self-contained hex formatter (avoids to_hstring overload issues in xsim)
   -- Converts any std_logic_vector into an uppercase hex string, MSB first, so
   -- the printed results are easy to diff against the MATLAB golden values.
   function to_hex (slv : std_logic_vector) return string is
      constant ndig     : integer := (slv'length + 3) / 4;
      constant hexchars : string(1 to 16) := "0123456789ABCDEF";
      variable v        : unsigned(ndig*4-1 downto 0);
      variable s        : string(1 to ndig);
      variable nib      : integer;
   begin
      v := resize(unsigned(slv), ndig*4);
      for i in 0 to ndig-1 loop
         nib := to_integer(v((i+1)*4-1 downto i*4));
         s(ndig - i) := hexchars(nib + 1);
      end loop;
      return s;
   end function to_hex;

   -- format an integer 0..9999 as a 4-digit zero-padded decimal string
   function dec4 (n : integer) return string is
      variable s : string(1 to 4);
   begin
      s(1) := character'val(48 + (n/1000) mod 10);
      s(2) := character'val(48 + (n/100)  mod 10);
      s(3) := character'val(48 + (n/10)   mod 10);
      s(4) := character'val(48 + (n)      mod 10);
      return s;
   end function dec4;

begin

   ----------------------------------------------------------------------------
   dut : entity work.fft_pipeline_top
      port map (
         clk        => clk,
         rst_n      => rst_n,
         valid_i    => valid_i,
         sample_i   => sample_i,
         top10_done => top10_done,
         top10_bins => top10_bins,
         top10_mags => top10_mags,
         grms_sum   => grms_sum,
         grms_sum_v => grms_sum_v,
         grms_rad   => grms_rad,
         grms_p5    => grms_p5,
         grms_p5_v  => grms_p5_v
      );

   -- 100 MHz clock: toggle every 5 ns -> 10 ns period -> 100 MHz
   clk <= not clk after 5 ns;

   -- unpack the flattened result buses into per-rank rows for the waveform
   -- (purely for convenience when viewing signals; does not affect the DUT)
   gen_unpack : for r in 0 to K-1 generate
      top_bin(r) <= top10_bins((r+1)*BIN_W-1 downto r*BIN_W);
      top_mag(r) <= top10_mags((r+1)*MAG_W-1 downto r*MAG_W);
   end generate;

   ----------------------------------------------------------------------------
   -- Stimulus: reset, then stream the 1024-sample frame back-to-back, forever.
   -- The FIRST output frame of an SDF FFT is a transient (built partly from
   -- uninitialized feedback state -> 'X' in sim, 0 in real HW). So we feed the
   -- same frame continuously and the monitor captures a SETTLED frame.
   ----------------------------------------------------------------------------
   stim : process
      type data_arr_t is array (0 to N-1) of integer;
      variable data : data_arr_t;            -- the 1024 quantized samples held in memory
      file     f  : text;                    -- handle for the input stimulus file
      variable l  : line;                    -- one text line read from the file
      variable rv : real;                    -- raw real value parsed from that line
      variable qi : integer;                 -- quantized integer version of rv
      variable st : file_open_status;        -- result of file_open (open_ok if found)
   begin
      -- load the RAW samples and quantize to 16-bit (x4096), like the MATLAB model
      file_open(st, f, STIM_FILE, read_mode);
      assert st = open_ok report "cannot open " & STIM_FILE severity failure;
      for k in 0 to N-1 loop
         readline(f, l);                            -- read one line of the file
         read(l, rv);                               -- parse it as a real number
         qi := integer(round(rv * 4096.0));        -- round to nearest, like MATLAB
         if    qi >  32767 then qi :=  32767;       -- saturate to 16-bit signed
         elsif qi < -32768 then qi := -32768;
         end if;
         data(k) := qi;                             -- store the prepared sample
      end loop;
      file_close(f);

      -- Reset sequence: hold reset low and inputs idle, wait past a few clock
      -- edges, then release reset synchronously so the DUT starts cleanly.
      rst_n    <= '0';
      valid_i  <= '0';
      sample_i <= (others => '0');
      wait for 53 ns;                              -- keep reset asserted for several clocks
      wait until rising_edge(clk);
      rst_n <= '1';                                -- deassert reset on a clock edge
      wait until rising_edge(clk);

      -- feed the frame repeatedly, gap-free, until the sim ends.
      -- The SDF FFT has internal feedback memory that starts empty, so the first
      -- few output frames are transient garbage. Replaying the same 1024-sample
      -- frame back-to-back lets the pipeline fill up; the monitor then captures a
      -- later, settled frame for comparison.
      loop
         for k in 0 to N-1 loop
            sample_i <= to_signed(data(k), IN_W);  -- present one sample...
            valid_i  <= '1';                       -- ...with valid asserted every cycle
            wait until rising_edge(clk);           -- one sample per clock, no gaps
         end loop;
      end loop;
   end process;

   ----------------------------------------------------------------------------
   -- Monitor: capture + print Top-10 (on top10_done) and GRMS (on grms_p5_v)
   ----------------------------------------------------------------------------
   mon : process
      constant CAPTURE_FRAME : integer := 4;   -- capture the 4th output frame (settled)
      variable fcnt : integer := 0;            -- counts top10_done pulses seen so far
      variable bin  : integer;                 -- decoded bin index for printing
      variable mslv : std_logic_vector(MAG_W-1 downto 0);  -- one peak's Mag^2 slice
      variable p5q  : unsigned(RES_W-1 downto 0);          -- P5 result as Q34 fixed-point
      variable prod : unsigned(47 downto 0);               -- scratch for fraction->decimal
      variable half : unsigned(47 downto 0) := (33 => '1', others => '0'); -- 2^33
      variable p5int, p5fr : integer;          -- integer and 4-digit fractional parts of P5
      file     fo   : text;                       -- auto-saved results file
      variable fst  : file_open_status;
      variable l    : line;
   begin
      -- skip the transient output frames, capture a settled one:
      -- wait for each top10_done pulse and stop once we reach CAPTURE_FRAME
      loop
         wait until rising_edge(clk) and top10_done = '1';
         fcnt := fcnt + 1;
         exit when fcnt >= CAPTURE_FRAME;
      end loop;

      -- open the results file (overwritten every run) and write a header. Each
      -- result is both report-ed to the console and written to this text file.
      file_open(fst, fo, RESULT_FILE, write_mode);
      assert fst = open_ok report "cannot open " & RESULT_FILE severity warning;
      write(l, string'("===== FFT PIPELINE SIMULATION RESULTS ====="));   writeline(fo, l);
      write(l, string'("input file : ") & STIM_FILE);                     writeline(fo, l);
      write(l, string'(""));                                              writeline(fo, l);
      write(l, string'("--- TOP-10 PEAKS  (rank | bin | magsq hex) ---")); writeline(fo, l);

      -- print the Top-10 peaks of the captured frame, one rank per line
      report "===== HARDWARE TOP-10 (settled output frame " & integer'image(fcnt-1)
           & ") (rank : bin : magsq hex) =====";
      for r in 0 to K-1 loop
         bin  := to_integer(unsigned(top10_bins((r+1)*BIN_W-1 downto r*BIN_W)));  -- unpack rank r's bin
         mslv := top10_mags((r+1)*MAG_W-1 downto r*MAG_W);                        -- unpack rank r's Mag^2
         report "  rank " & integer'image(r) & "  bin=" & integer'image(bin)
              & "  magsq=0x" & to_hex(mslv);
         write(l, string'("rank ") & integer'image(r) & string'("   bin=")
              & integer'image(bin) & string'("   magsq=0x") & to_hex(mslv));
         writeline(fo, l);
      end loop;

      -- GRMS / P5: wait for the GRMS result strobe, then print the raw values.
      -- P5 is delivered as a Q34 fixed-point number (value = P5Q / 2^34); the
      -- code below splits it into an integer part and 4 decimal digits for a
      -- human-readable "x.xxxx grms" printout (with rounding/carry handling).
      wait until rising_edge(clk) and grms_p5_v = '1';
      report "===== HARDWARE GRMS / P5 =====";
      report "  GRMS_SUM (bins 0..256) = 0x" & to_hex(grms_sum);
      report "  P5Q (Q34)             = 0x" & to_hex(grms_p5);
      p5q   := unsigned(grms_p5);
      p5int := to_integer(p5q(RES_W-1 downto 34));        -- integer part (bits above the binary point)
      prod  := p5q(33 downto 0) * to_unsigned(10000, 14); -- frac * 10000
      prod  := prod + half;                               -- round to nearest
      p5fr  := to_integer(prod(47 downto 34));            -- 4 decimal digits
      if p5fr >= 10000 then p5fr := p5fr - 10000; p5int := p5int + 1; end if;  -- carry if rounding overflowed
      report "  P5 = sqrt(GRMS_SUM * C) = P5Q/2^34 = " & integer'image(p5int)
           & "." & dec4(p5fr) & " grms";

      write(l, string'(""));                                          writeline(fo, l);
      write(l, string'("--- GRMS / P5  (bins 0..256) ---"));          writeline(fo, l);
      write(l, string'("GRMS_SUM  = 0x") & to_hex(grms_sum));         writeline(fo, l);
      write(l, string'("P5Q (Q34) = 0x") & to_hex(grms_p5));          writeline(fo, l);
      write(l, string'("P5        = ") & integer'image(p5int) & string'(".")
              & dec4(p5fr) & string'(" grms"));                       writeline(fo, l);
      write(l, string'("==========================================")); writeline(fo, l);
      file_close(fo);

      report "===== RESULTS SAVED TO " & RESULT_FILE & " =====";
      report "===== SIM DONE =====";
      finish;       -- terminate simulation (prevents the monitor re-triggering)
      wait;         -- (never reached; keeps the process well-formed)
   end process;

   -- watchdog: a safety net. If the expected results never appear (e.g. the DUT
   -- hangs), this fires after 200 us and aborts the run instead of simulating
   -- forever. A normal run calls finish() well before this timeout.
   wd : process
   begin
      wait for 200 us;
      report "TIMEOUT: results never asserted" severity failure;
   end process;

end architecture sim;
