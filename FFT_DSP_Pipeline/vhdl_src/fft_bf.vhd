--------------------------------------------------------------------------------
-- fft_bf.vhd
--
-- One full radix-2^2 butterfly stage = a type-I cell (fft_bfi) feeding a
-- type-II cell (fft_bfii). Direct conversion of fft_bf.v.
--
-- The two cells' feedback delay lines are sized per FFT stage:
--    bfi  : 2^(2*(STAGES-STAGE)-1)
--    bfii : 2^(2*(STAGES-STAGE)-2)
-- so the lines halve (the pair quarters) each stage, and the final stage
-- collapses bfii to LEN = 1 (the flip-flop path).
--
-- Two select bits drive the cells, derived from descending bits of the stage
-- input counter (sel1) and an internally regenerated counter (sel2 / ctrii):
--    sel1 = ctr_i[clog2(N)-1 - 2*STAGE]
--    sel2 = ctrii[clog2(N)-2 - 2*STAGE]
-- sel1 is also fed to bfii as its twiddle-select (tsel).
-- (The reference Verilog had an unused 'en' port here; dropped in VHDL.)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_bf is
   generic (
      WIDTH : positive := 24;    -- data path width
      N     : positive := 1024;  -- FFT size (power of 4)
      STAGE : natural  := 0      -- which stage this is (0 = first/widest delays)
   );
   port (
      clk       : in  std_logic;                              -- system clock
      srst_n    : in  std_logic;                              -- synchronous active-low reset
      carry_in  : in  std_logic;                              -- incoming "valid"
      carry_out : out std_logic;                              -- "valid" out, delayed through both cells
      ctr_i     : in  std_logic_vector(clog2(N)-1 downto 0);  -- input sample counter (drives the selects)
      ctr_o     : out std_logic_vector(clog2(N)-1 downto 0);  -- regenerated counter for the next stage / twiddle ROM
      x_re_i    : in  signed(WIDTH-1 downto 0);               -- stage input, real
      x_im_i    : in  signed(WIDTH-1 downto 0);               -- stage input, imag
      z_re_o    : out signed(WIDTH-1 downto 0);               -- stage output, real
      z_im_o    : out signed(WIDTH-1 downto 0)                -- stage output, imag
   );
end entity fft_bf;

architecture rtl of fft_bf is

   constant NB     : natural := clog2(N);      -- number of index bits = log2(N)
   constant STAGES : natural := clog2(N) / 2;  -- number of radix-2^2 stages (each consumes 2 index bits)

   signal sel1      : std_logic;  -- select for the bfi cell (and twiddle-select for bfii)
   signal sel2      : std_logic;  -- select for the bfii cell
   -- ctrii is a locally regenerated counter, delayed relative to ctr_i so that
   -- sel2 lines up with the data once it reaches the second (bfii) cell.
   signal ctrii     : unsigned(NB-1 downto 0) := (others => '0');
   -- ctr_o_int is regenerated again, delayed once more, to hand a correctly timed
   -- index counter to the following stage / its twiddle ROM.
   signal ctr_o_int : unsigned(NB-1 downto 0) := (others => '0');

   signal z_re      : signed(WIDTH-1 downto 0);  -- bfi -> bfii data, real
   signal z_im      : signed(WIDTH-1 downto 0);  -- bfi -> bfii data, imag
   signal carry_int : std_logic;                 -- bfi -> bfii "valid"

begin

   -- The select bits are taken from progressively lower index bits as STAGE grows:
   -- each radix-2^2 stage handles the next pair of bits of the sample index.
   sel1 <= ctr_i(NB-1 - 2*STAGE);   -- top remaining bit drives bfi (and bfii's twiddle)
   sel2 <= ctrii(NB-2 - 2*STAGE);   -- next bit (from the delayed counter) drives bfii

   -- Type-I cell: delay line is 2^(2*(STAGES-STAGE)-1) deep -- the larger half
   -- of this stage's delay. It halves every stage as STAGE increases.
   bfi : entity work.fft_bfi
      generic map (
         WIDTH         => WIDTH,
         SHIFT_REG_LEN => 2**(2*(STAGES-STAGE)-1)
      )
      port map (
         clk       => clk,
         srst_n    => srst_n,
         carry_in  => carry_in,
         carry_out => carry_int,
         sel_i     => sel1,
         x_re_i    => x_re_i,
         x_im_i    => x_im_i,
         z_re_o    => z_re,
         z_im_o    => z_im
      );

   -- Type-II cell: delay line 2^(2*(STAGES-STAGE)-2) deep -- half of the bfi
   -- depth. It receives bfi's output, and sel1 doubles as its -j twiddle select.
   bfii : entity work.fft_bfii
      generic map (
         WIDTH         => WIDTH,
         SHIFT_REG_LEN => 2**(2*(STAGES-STAGE)-2)
      )
      port map (
         clk       => clk,
         srst_n    => srst_n,
         carry_in  => carry_int,     -- valid chained from bfi
         carry_out => carry_out,
         sel_i     => sel2,
         tsel_i    => sel1,          -- bfi's select also chooses the -j multiply here
         x_re_i    => z_re,          -- data chained from bfi
         x_im_i    => z_im,
         z_re_o    => z_re_o,
         z_im_o    => z_im_o
      );

   -- Counter regeneration. Each counter starts at 0 and only begins counting once
   -- its trigger select first goes high; thereafter it free-runs (wrapping mod N).
   -- This recreates the sample index, delayed to match where the data now is, so
   -- downstream selects/twiddle addresses stay aligned with the pipeline.
   process (clk)
   begin
      if rising_edge(clk) then
         -- ctrii: starts when sel1 first sees a '1', feeds sel2 for the bfii cell
         if ctrii = 0 then
            if sel1 = '1' then
               ctrii <= to_unsigned(1, NB);
            end if;
         else
            ctrii <= ctrii + 1;
         end if;

         -- ctr_o_int: starts one step later (on sel2), becomes this stage's ctr_o
         if ctr_o_int = 0 then
            if sel2 = '1' then
               ctr_o_int <= to_unsigned(1, NB);
            end if;
         else
            ctr_o_int <= ctr_o_int + 1;
         end if;
      end if;
   end process;

   ctr_o <= std_logic_vector(ctr_o_int);   -- aligned index counter for the next stage / twiddle ROM

end architecture rtl;
