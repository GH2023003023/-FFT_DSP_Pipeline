--------------------------------------------------------------------------------
-- hann_window.vhd
--
-- Applies the Hann window to a stream of real input samples before the FFT.
-- New block (not in the reference Verilog).
--
-- For each incoming sample x[n] (n = frame position 0..N-1) it computes
--    windowed[n] = round( x[n] * w_q15[n] / 2^SHIFT )   (saturated to SAMPLE_WIDTH)
-- where w_q15 are the Q15 Hann coefficients held in hann_rom (instantiated
-- inside this block). Since 0 <= w <= 1, windowing only attenuates, so the
-- result fits back into SAMPLE_WIDTH bits and feeds the FFT real input.
--
-- Pipeline (3-cycle latency, valid_o stays aligned with sample_o):
--   t   : drive ROM addr = cnt, latch sample
--   t+1 : ROM coeff[n] ready, aligned with delayed sample  -> multiply
--   t+2 : product registered (DSP)
--   t+3 : round + arithmetic shift + saturate -> sample_o
--
-- A gap (valid_i = 0) freezes the counter and is propagated as valid_o = 0.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;       -- std_logic wire types
use ieee.numeric_std.all;          -- signed/unsigned math, shift_right, to_signed, resize

library work;
use work.fft_pkg.all;              -- project package: clog2() for the counter width

entity hann_window is
   generic (
      SAMPLE_WIDTH : positive := 13;   -- bit width of each input/output sample
      COEFF_WIDTH  : positive := 16;   -- bit width of each Q15 Hann coefficient (from the ROM)
      N            : positive := 1024; -- samples per frame (= ROM depth, one coeff per position)
      SHIFT        : natural  := 15;   -- Q15 rescale: divide the product by 2^15 to undo the coeff scaling
      COEFF_FILE   : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/hann_coeffs.mem"
                                       -- hex file of pre-computed Hann coefficients loaded into the ROM
   );
   port (
      clk      : in  std_logic;                          -- system clock
      rst_n    : in  std_logic;                          -- synchronous active-low reset (0 = reset)
      valid_i  : in  std_logic;                          -- 1 = sample_i is valid this cycle
      sample_i : in  signed(SAMPLE_WIDTH-1 downto 0);    -- incoming raw sample x[n]
      valid_o  : out std_logic;                          -- 1 = sample_o is valid (delayed copy of valid_i)
      sample_o : out signed(SAMPLE_WIDTH-1 downto 0)     -- windowed sample, aligned with valid_o
   );
end entity hann_window;

architecture rtl of hann_window is

   -- Full-precision product width: a SAMPLE_WIDTH x COEFF_WIDTH signed multiply needs this many bits.
   constant PROD_WIDTH : natural := SAMPLE_WIDTH + COEFF_WIDTH;

   signal cnt       : unsigned(clog2(N)-1 downto 0) := (others => '0'); -- frame position 0..N-1 = ROM address
   signal coeff     : signed(COEFF_WIDTH-1 downto 0);                   -- coefficient read back from the ROM
   signal sample_d1 : signed(SAMPLE_WIDTH-1 downto 0) := (others => '0'); -- sample delayed 1 cycle to meet coeff
   signal prod      : signed(PROD_WIDTH-1 downto 0)   := (others => '0'); -- registered sample*coeff product
   signal v1, v2    : std_logic := '0';                                -- valid flag delayed alongside the data

   -- Saturate a wide signed value to w bits (clamp to the symmetric two's-complement range)
   -- so an out-of-range result wraps to the nearest limit instead of overflowing/wrapping around.
   function sat (v : signed; w : natural) return signed is
      variable maxv : signed(w-1 downto 0);
      variable minv : signed(w-1 downto 0);
   begin
      maxv := (w-1 => '0', others => '1');   -- largest positive: 0 11..1 = +2^(w-1)-1
      minv := (w-1 => '1', others => '0');   -- most negative:    1 00..0 = -2^(w-1)
      if v > resize(maxv, v'length) then     -- above max -> clamp high
         return maxv;
      elsif v < resize(minv, v'length) then  -- below min -> clamp low
         return minv;
      else
         return resize(v, w);                -- in range -> just narrow to w bits
      end if;
   end function sat;

begin

   -- Coefficient ROM: addressed by cnt, returns coeff[cnt] one cycle later (registered, 1-cycle latency).
   u_rom : entity work.hann_rom
      generic map (
         COEFF_WIDTH => COEFF_WIDTH,
         DEPTH       => N,
         INITFILE    => COEFF_FILE
      )
      port map (
         clk  => clk,
         en   => valid_i,                  -- only advance the ROM when input is valid
         addr => std_logic_vector(cnt),    -- read the coefficient for the current frame position
         dout => coeff
      );

   process (clk)
      variable rnd : signed(PROD_WIDTH-1 downto 0);   -- product after adding the rounding offset
      variable sh  : signed(PROD_WIDTH-1 downto 0);   -- rnd shifted right by SHIFT (rescaled value)
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            -- synchronous reset: clear the counter, pipeline registers and outputs
            cnt       <= (others => '0');
            sample_d1 <= (others => '0');
            prod      <= (others => '0');
            v1        <= '0';
            v2        <= '0';
            valid_o   <= '0';
            sample_o  <= (others => '0');
         else
            -- frame-position counter: counts 0..N-1 then wraps; freezes during gaps (valid_i=0)
            -- so cnt always points at the coefficient matching the current sample.
            if valid_i = '1' then
               if cnt = N-1 then
                  cnt <= (others => '0');
               else
                  cnt <= cnt + 1;
               end if;
            end if;

            -- stage 1: delay the sample by one cycle so it lines up with the ROM coeff (1-cycle read).
            sample_d1 <= sample_i;
            v1        <= valid_i;          -- valid travels with the data

            -- stage 2: full-precision signed multiply sample_d1 * coeff (maps to a DSP slice).
            prod <= sample_d1 * coeff;
            v2   <= v1;                    -- keep valid aligned through the multiply register

            -- stage 3: rescale Q15 product back to sample scale, with rounding and saturation.
            --   + 2^(SHIFT-1) adds half an LSB so the following shift rounds to nearest (not floor),
            --   shift_right is arithmetic (sign-preserving) divide by 2^SHIFT,
            --   sat() clamps the result into SAMPLE_WIDTH bits.
            rnd      := prod + to_signed(2**(SHIFT-1), PROD_WIDTH);
            sh       := shift_right(rnd, SHIFT);
            sample_o <= sat(sh, SAMPLE_WIDTH);
            valid_o  <= v2;               -- output valid, now aligned with sample_o (3-cycle total)
         end if;
      end if;
   end process;

end architecture rtl;
