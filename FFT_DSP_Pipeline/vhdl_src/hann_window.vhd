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
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity hann_window is
   generic (
      SAMPLE_WIDTH : positive := 13;
      COEFF_WIDTH  : positive := 16;
      N            : positive := 1024;
      SHIFT        : natural  := 15;   -- Q15 rescale
      COEFF_FILE   : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/hann_coeffs.mem"
   );
   port (
      clk      : in  std_logic;
      rst_n    : in  std_logic;
      valid_i  : in  std_logic;
      sample_i : in  signed(SAMPLE_WIDTH-1 downto 0);
      valid_o  : out std_logic;
      sample_o : out signed(SAMPLE_WIDTH-1 downto 0)
   );
end entity hann_window;

architecture rtl of hann_window is

   constant PROD_WIDTH : natural := SAMPLE_WIDTH + COEFF_WIDTH;

   signal cnt       : unsigned(clog2(N)-1 downto 0) := (others => '0');
   signal coeff     : signed(COEFF_WIDTH-1 downto 0);
   signal sample_d1 : signed(SAMPLE_WIDTH-1 downto 0) := (others => '0');
   signal prod      : signed(PROD_WIDTH-1 downto 0)   := (others => '0');
   signal v1, v2    : std_logic := '0';

   -- Saturate a wide signed value to w bits (symmetric two's-complement range).
   function sat (v : signed; w : natural) return signed is
      variable maxv : signed(w-1 downto 0);
      variable minv : signed(w-1 downto 0);
   begin
      maxv := (w-1 => '0', others => '1');   -- 0 11..1 = 2^(w-1)-1
      minv := (w-1 => '1', others => '0');   -- 1 00..0 = -2^(w-1)
      if v > resize(maxv, v'length) then
         return maxv;
      elsif v < resize(minv, v'length) then
         return minv;
      else
         return resize(v, w);
      end if;
   end function sat;

begin

   -- Coefficient ROM: read coeff[cnt], registered (1-cycle latency)
   u_rom : entity work.hann_rom
      generic map (
         COEFF_WIDTH => COEFF_WIDTH,
         DEPTH       => N,
         INITFILE    => COEFF_FILE
      )
      port map (
         clk  => clk,
         en   => valid_i,
         addr => std_logic_vector(cnt),
         dout => coeff
      );

   process (clk)
      variable rnd : signed(PROD_WIDTH-1 downto 0);
      variable sh  : signed(PROD_WIDTH-1 downto 0);
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            cnt       <= (others => '0');
            sample_d1 <= (others => '0');
            prod      <= (others => '0');
            v1        <= '0';
            v2        <= '0';
            valid_o   <= '0';
            sample_o  <= (others => '0');
         else
            -- frame-position counter (advances only on valid input)
            if valid_i = '1' then
               if cnt = N-1 then
                  cnt <= (others => '0');
               else
                  cnt <= cnt + 1;
               end if;
            end if;

            -- stage 1: delay sample to meet ROM coeff
            sample_d1 <= sample_i;
            v1        <= valid_i;

            -- stage 2: multiply (DSP) -- sample_d1 aligns with coeff
            prod <= sample_d1 * coeff;
            v2   <= v1;

            -- stage 3: round, arithmetic shift back to sample scale, saturate
            rnd      := prod + to_signed(2**(SHIFT-1), PROD_WIDTH);
            sh       := shift_right(rnd, SHIFT);
            sample_o <= sat(sh, SAMPLE_WIDTH);
            valid_o  <= v2;
         end if;
      end if;
   end process;

end architecture rtl;
