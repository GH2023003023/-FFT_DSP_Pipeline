--------------------------------------------------------------------------------
-- input_rom.vhd
--
-- On-chip ROM holding the 1024 input samples (data_5.csv quantized to 16-bit,
-- = round(csv*4096)). Loaded from a hex init file; inferred as block RAM
-- (registered read, 1-cycle latency). Lets the design run self-contained on the
-- board: a sequencer streams these samples gap-free into the FFT pipeline.
--
-- Synthesizable fixed-width hex load (4 digits for 16-bit), same pattern as ram.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

library work;
use work.fft_pkg.all;

entity input_rom is
   generic (
      WIDTH    : positive := 16;
      DEPTH    : positive := 1024;
      INITFILE : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/input_hex.mem"
   );
   port (
      clk  : in  std_logic;                                 -- clock
      en   : in  std_logic;                                 -- read enable
      addr : in  std_logic_vector(clog2(DEPTH)-1 downto 0); -- sample address (0..DEPTH-1)
      dout : out signed(WIDTH-1 downto 0)                   -- sample out (1-cycle registered read)
   );
end entity input_rom;

architecture rtl of input_rom is

   type rom_t is array (0 to DEPTH-1) of std_logic_vector(WIDTH-1 downto 0);
   constant PADW : natural := ((WIDTH + 3) / 4) * 4;

   impure function init_rom (filename : string) return rom_t is
      file     f      : text;
      variable l      : line;
      variable tmp    : std_logic_vector(PADW-1 downto 0);
      variable status : file_open_status;
      variable m      : rom_t := (others => (others => '0'));
   begin
      if filename = "" then
         return m;
      end if;
      file_open(status, f, filename, read_mode);
      if status /= open_ok then
         return m;
      end if;
      for i in 0 to DEPTH-1 loop
         exit when endfile(f);
         readline(f, l);
         hread(l, tmp);
         m(i) := tmp(WIDTH-1 downto 0);
      end loop;
      file_close(f);
      return m;
   end function init_rom;

   signal rom  : rom_t := init_rom(INITFILE);
   signal dreg : std_logic_vector(WIDTH-1 downto 0) := (others => '0');

begin

   process (clk)
   begin
      if rising_edge(clk) then
         if en = '1' then
            dreg <= rom(to_integer(unsigned(addr)));
         end if;
      end if;
   end process;

   dout <= signed(dreg);

end architecture rtl;
