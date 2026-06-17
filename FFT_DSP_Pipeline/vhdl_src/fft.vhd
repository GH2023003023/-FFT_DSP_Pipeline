--------------------------------------------------------------------------------
-- fft.vhd  (the FFT core -- "fft_core" in the project module list)
--
-- Radix-2^2 single-path delay-feedback (SDF) 1024-point FFT. Direct conversion
-- of fft.v. N must be a power of 4 (<= 1024 here): 5 butterfly stages with 4
-- twiddle multipliers between them.
--
--   bf0 -> wm0 -> bf1 -> wm1 -> bf2 -> wm2 -> bf3 -> wm3 -> bf4
--
-- Twiddle coefficients are preloaded into BRAM ROMs from hex files
-- (s0_re/s0_im ... s3_re/s3_im), 18-bit signed Q1.17. Their location is set by
-- the TWIDDLE_DIR generic (absolute path so both simulation and synthesis find
-- them regardless of working directory). ROM sizes: s0=N, s1=N/4, s2=N/16,
-- s3=N/64. The s4 file pair is intentionally unused.
--
-- Output 'data_re_o/data_im_o' emerges in bit-reversed bin order; 'data_ctr_o'
-- gives the natural (de-bit-reversed) bin index, and 'valid' flags valid beats.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft is
   generic (
      N             : positive := 1024;  -- FFT length (power of 4)
      INPUT_WIDTH   : positive := 13;    -- bit width of incoming re/im samples
      TWIDDLE_WIDTH : positive := 18;    -- bit width of stored twiddle coeffs (Q1.17)
      OUTPUT_WIDTH  : positive := 24;    -- clog2(N) + INPUT_WIDTH + 1 (headroom for bit growth through the pipeline)
      TWIDDLE_DIR   : string   := "C:/FFT/FFT_DSP_Pipeline/twiddle/"  -- absolute path to the twiddle .mem files
   );
   port (
      clk        : in  std_logic;                              -- system clock
      arst_n     : in  std_logic;                              -- asynchronous active-low reset (synchronized inside)
      en         : in  std_logic;                              -- input-enable / start streaming samples
      valid      : out std_logic;                              -- high when data_re_o/data_im_o carry a valid bin
      data_ctr_o : out std_logic_vector(clog2(N)-1 downto 0);  -- true (natural-order) bin index for the current output
      data_re_i  : in  signed(INPUT_WIDTH-1 downto 0);         -- input sample, real
      data_im_i  : in  signed(INPUT_WIDTH-1 downto 0);         -- input sample, imag
      data_re_o  : out signed(OUTPUT_WIDTH-1 downto 0);        -- FFT output, real (emitted in bit-reversed bin order)
      data_im_o  : out signed(OUTPUT_WIDTH-1 downto 0)         -- FFT output, imag
   );
end entity fft;

architecture rtl of fft is

   constant NB : natural := clog2(N);   -- number of bin-index bits = log2(N)

   -- reset synchronizer output (async arst_n re-timed onto clk)
   signal srst_n : std_logic;

   -- counters
   -- stage0_ctr: free-running input sample index that feeds the first butterfly stage.
   signal stage0_ctr        : unsigned(NB-1 downto 0) := (others => '0');
   -- data_ctr_bit_nrml: natural-order output counter; reversed bit-by-bit to form data_ctr_o.
   signal data_ctr_bit_nrml : unsigned(NB-1 downto 0) := (others => '0');

   -- Each stage's index counter, regenerated and re-timed as it flows down the
   -- pipe. The "_wm" copy addresses that stage's twiddle ROM and feeds the wm;
   -- the plain copy (out of the wm) feeds the next butterfly stage.
   signal stage1_ctr_wm, stage1_ctr : std_logic_vector(NB-1 downto 0);
   signal stage2_ctr_wm, stage2_ctr : std_logic_vector(NB-1 downto 0);
   signal stage3_ctr_wm, stage3_ctr : std_logic_vector(NB-1 downto 0);
   signal stage4_ctr_wm, stage4_ctr : std_logic_vector(NB-1 downto 0);

   -- twiddle ROM outputs (std_logic_vector from RAM, cast to signed for the wm)
   signal w_s0_re, w_s0_im : std_logic_vector(TWIDDLE_WIDTH-1 downto 0);
   signal w_s1_re, w_s1_im : std_logic_vector(TWIDDLE_WIDTH-1 downto 0);
   signal w_s2_re, w_s2_im : std_logic_vector(TWIDDLE_WIDTH-1 downto 0);
   signal w_s3_re, w_s3_im : std_logic_vector(TWIDDLE_WIDTH-1 downto 0);

   -- inter-stage data: bfN_* = butterfly stage output, wN_* = twiddle-multiplied output
   signal bf0_re, bf0_im : signed(OUTPUT_WIDTH-1 downto 0);
   signal w0_re,  w0_im  : signed(OUTPUT_WIDTH-1 downto 0);
   signal bf1_re, bf1_im : signed(OUTPUT_WIDTH-1 downto 0);
   signal w1_re,  w1_im  : signed(OUTPUT_WIDTH-1 downto 0);
   signal bf2_re, bf2_im : signed(OUTPUT_WIDTH-1 downto 0);
   signal w2_re,  w2_im  : signed(OUTPUT_WIDTH-1 downto 0);
   signal bf3_re, bf3_im : signed(OUTPUT_WIDTH-1 downto 0);
   signal w3_re,  w3_im  : signed(OUTPUT_WIDTH-1 downto 0);
   signal bf4_re, bf4_im : signed(OUTPUT_WIDTH-1 downto 0);

   -- carry (valid) chain threaded through every block; it accumulates the same
   -- latency as the data so the final carry marks valid output beats.
   signal carry_0  : std_logic;
   signal carry_11, carry_12 : std_logic;
   signal carry_21, carry_22 : std_logic;
   signal carry_31, carry_32 : std_logic;
   signal carry_41, carry_42 : std_logic;

   signal valid_int  : std_logic := '0';  -- registered output valid
   signal valid_next : std_logic;         -- valid coming out of the last stage

begin

   -- Reset synchronizer (arst_n -> srst_n)
   rst_sync : entity work.ff_sync
      generic map (WIDTH => 1, STAGES => 2)
      port map (
         dest_clk => clk,
         d(0)     => arst_n,
         q(0)     => srst_n
      );

   ---------------------------------------------------------------------------
   -- Twiddle-factor ROMs (read-only: wren tied low so block RAM is inferred).
   -- Each ROM is preloaded from a .mem hex file and addressed by that stage's
   -- "_wm" counter. Later stages need fewer distinct twiddles, so the ROMs
   -- shrink (N, N/4, N/16, N/64) and only the low address bits are used.
   ---------------------------------------------------------------------------
   rom_s0_re : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s0_re.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N)
      port map (rdclk => clk, rden => '1', rdaddr => stage1_ctr_wm, rddata => w_s0_re,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));
   rom_s0_im : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s0_im.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N)
      port map (rdclk => clk, rden => '1', rdaddr => stage1_ctr_wm, rddata => w_s0_im,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));

   rom_s1_re : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s1_re.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/4)
      port map (rdclk => clk, rden => '1', rdaddr => stage2_ctr_wm(NB-3 downto 0), rddata => w_s1_re,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));
   rom_s1_im : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s1_im.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/4)
      port map (rdclk => clk, rden => '1', rdaddr => stage2_ctr_wm(NB-3 downto 0), rddata => w_s1_im,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));

   rom_s2_re : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s2_re.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/16)
      port map (rdclk => clk, rden => '1', rdaddr => stage3_ctr_wm(NB-5 downto 0), rddata => w_s2_re,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));
   rom_s2_im : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s2_im.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/16)
      port map (rdclk => clk, rden => '1', rdaddr => stage3_ctr_wm(NB-5 downto 0), rddata => w_s2_im,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));

   rom_s3_re : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s3_re.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/64)
      port map (rdclk => clk, rden => '1', rdaddr => stage4_ctr_wm(NB-7 downto 0), rddata => w_s3_re,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));
   rom_s3_im : entity work.ram
      generic map (INITFILE => TWIDDLE_DIR & "s3_im.mem", WIDTH => TWIDDLE_WIDTH, SIZE => N/64)
      port map (rdclk => clk, rden => '1', rdaddr => stage4_ctr_wm(NB-7 downto 0), rddata => w_s3_im,
                wrclk => clk, wren => '0', wraddr => (others => '0'), wrdata => (others => '0'));

   ---------------------------------------------------------------------------
   -- Bit-reversed output bin counter.
   -- An SDF FFT emits bins in bit-reversed order. data_ctr_bit_nrml counts
   -- 0,1,2,... in step with the outputs; reversing its bits gives the TRUE bin
   -- index that the current data_re_o/data_im_o belongs to.
   ---------------------------------------------------------------------------
   gen_rev : for k in 0 to NB-1 generate
      data_ctr_o(k) <= data_ctr_bit_nrml(NB-1-k);   -- wire bit k to its mirror bit
   end generate gen_rev;

   ---------------------------------------------------------------------------
   -- Stage 0
   -- 'en' is injected as the first carry/valid token. Inputs are sign-extended
   -- (resize) from INPUT_WIDTH to OUTPUT_WIDTH so all stages share one width and
   -- have headroom for the magnitude growth the butterflies cause.
   ---------------------------------------------------------------------------
   stage0_bf : entity work.fft_bf
      generic map (WIDTH => OUTPUT_WIDTH, N => N, STAGE => 0)
      port map (clk => clk, srst_n => srst_n, carry_in => en, carry_out => carry_0,
                ctr_i => std_logic_vector(stage0_ctr), ctr_o => stage1_ctr_wm,
                x_re_i => resize(data_re_i, OUTPUT_WIDTH), x_im_i => resize(data_im_i, OUTPUT_WIDTH),
                z_re_o => bf0_re, z_im_o => bf0_im);

   -- Twiddle multiplier between stage 0 and stage 1: complex-multiplies the
   -- butterfly output by the ROM twiddle (w_s0) addressed by stage1_ctr_wm.
   stage0_wm : entity work.fft_wm
      generic map (WIDTH => OUTPUT_WIDTH, TWIDDLE_WIDTH => TWIDDLE_WIDTH, N => N)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_0, carry_out => carry_11,
                ctr_i => stage1_ctr_wm, ctr_o => stage1_ctr,
                x_re_i => bf0_re, x_im_i => bf0_im,
                w_re_i => signed(w_s0_re), w_im_i => signed(w_s0_im),
                z_re_o => w0_re, z_im_o => w0_im);

   ---------------------------------------------------------------------------
   -- Stage 1
   ---------------------------------------------------------------------------
   stage1_bf : entity work.fft_bf
      generic map (WIDTH => OUTPUT_WIDTH, N => N, STAGE => 1)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_11, carry_out => carry_12,
                ctr_i => stage1_ctr, ctr_o => stage2_ctr_wm,
                x_re_i => w0_re, x_im_i => w0_im, z_re_o => bf1_re, z_im_o => bf1_im);

   stage1_wm : entity work.fft_wm
      generic map (WIDTH => OUTPUT_WIDTH, TWIDDLE_WIDTH => TWIDDLE_WIDTH, N => N)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_12, carry_out => carry_21,
                ctr_i => stage2_ctr_wm, ctr_o => stage2_ctr,
                x_re_i => bf1_re, x_im_i => bf1_im,
                w_re_i => signed(w_s1_re), w_im_i => signed(w_s1_im),
                z_re_o => w1_re, z_im_o => w1_im);

   ---------------------------------------------------------------------------
   -- Stage 2
   ---------------------------------------------------------------------------
   stage2_bf : entity work.fft_bf
      generic map (WIDTH => OUTPUT_WIDTH, N => N, STAGE => 2)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_21, carry_out => carry_22,
                ctr_i => stage2_ctr, ctr_o => stage3_ctr_wm,
                x_re_i => w1_re, x_im_i => w1_im, z_re_o => bf2_re, z_im_o => bf2_im);

   stage2_wm : entity work.fft_wm
      generic map (WIDTH => OUTPUT_WIDTH, TWIDDLE_WIDTH => TWIDDLE_WIDTH, N => N)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_22, carry_out => carry_31,
                ctr_i => stage3_ctr_wm, ctr_o => stage3_ctr,
                x_re_i => bf2_re, x_im_i => bf2_im,
                w_re_i => signed(w_s2_re), w_im_i => signed(w_s2_im),
                z_re_o => w2_re, z_im_o => w2_im);

   ---------------------------------------------------------------------------
   -- Stage 3
   ---------------------------------------------------------------------------
   stage3_bf : entity work.fft_bf
      generic map (WIDTH => OUTPUT_WIDTH, N => N, STAGE => 3)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_31, carry_out => carry_32,
                ctr_i => stage3_ctr, ctr_o => stage4_ctr_wm,
                x_re_i => w2_re, x_im_i => w2_im, z_re_o => bf3_re, z_im_o => bf3_im);

   stage3_wm : entity work.fft_wm
      generic map (WIDTH => OUTPUT_WIDTH, TWIDDLE_WIDTH => TWIDDLE_WIDTH, N => N)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_32, carry_out => carry_41,
                ctr_i => stage4_ctr_wm, ctr_o => stage4_ctr,
                x_re_i => bf3_re, x_im_i => bf3_im,
                w_re_i => signed(w_s3_re), w_im_i => signed(w_s3_im),
                z_re_o => w3_re, z_im_o => w3_im);

   ---------------------------------------------------------------------------
   -- Stage 4 (final butterfly, no twiddle multiplier; ctr_o unused)
   ---------------------------------------------------------------------------
   stage4_bf : entity work.fft_bf
      generic map (WIDTH => OUTPUT_WIDTH, N => N, STAGE => 4)
      port map (clk => clk, srst_n => srst_n, carry_in => carry_41, carry_out => carry_42,
                ctr_i => stage4_ctr, ctr_o => open,
                x_re_i => w3_re, x_im_i => w3_im, z_re_o => bf4_re, z_im_o => bf4_im);

   valid_next <= carry_42;   -- the carry token after passing through all five stages

   ---------------------------------------------------------------------------
   -- Output registers + control counters
   ---------------------------------------------------------------------------
   process (clk)
   begin
      if rising_edge(clk) then
         -- register the final butterfly result and its valid flag
         data_re_o <= bf4_re;
         data_im_o <= bf4_im;
         valid_int <= valid_next;

         -- input sample index: counts while en is asserted, else held at 0
         if en = '1' then
            stage0_ctr <= stage0_ctr + 1;
         else
            stage0_ctr <= (others => '0');
         end if;

         -- output bin counter: advances only on valid beats (this is the value
         -- bit-reversed by gen_rev to produce data_ctr_o); reset when idle
         if valid_int = '1' then
            data_ctr_bit_nrml <= data_ctr_bit_nrml + 1;
         else
            data_ctr_bit_nrml <= (others => '0');
         end if;
      end if;
   end process;

   valid <= valid_int;

end architecture rtl;
