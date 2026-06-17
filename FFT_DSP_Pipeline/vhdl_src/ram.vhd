--------------------------------------------------------------------------------
-- ram.vhd
--
-- General-purpose simple dual-port RAM with one read port and one write port,
-- and independent read/write clocks. Designed to infer block RAM. Direct
-- conversion of ram.v.
--
-- Read/write collision handling: reads are prioritized. If a read and a write
-- target the same address in the same cycle, the write is suppressed (matches
-- the Verilog 'conflict' logic). Only assert rden / wren when needed.
--
-- INITFILE: optional path to a hex memory-init file (one hex value per line,
-- like Verilog $readmemh). Leave "" for a zero-initialized RAM. Used to preload
-- the twiddle-factor ROMs (s0_re.mem, s0_im.mem, ...).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

library work;
use work.fft_pkg.all;

entity ram is
   generic (
      INITFILE : string   := "";
      WIDTH    : positive := 64;
      SIZE     : positive := 512
   );
   port (
      rdclk  : in  std_logic;
      rden   : in  std_logic;
      rdaddr : in  std_logic_vector(clog2(SIZE)-1 downto 0);
      rddata : out std_logic_vector(WIDTH-1 downto 0);
      wrclk  : in  std_logic;
      wren   : in  std_logic;
      wraddr : in  std_logic_vector(clog2(SIZE)-1 downto 0);
      wrdata : in  std_logic_vector(WIDTH-1 downto 0)
   );
end entity ram;

architecture rtl of ram is

   type mem_t is array (0 to SIZE-1) of std_logic_vector(WIDTH-1 downto 0);

   -- Width rounded up to a multiple of 4 so hread() always has whole hex digits.
   constant PADW : natural := ((WIDTH + 3) / 4) * 4;

   -- Load the memory from a hex file (or zeros if INITFILE = "").
   -- Synthesizable: uses hread on FIXED-WIDTH hex (the .mem files are padded to
   -- PADW/4 digits) so each line fills the vector exactly. Both Vivado synthesis
   -- and xsim support this pattern.
   impure function init_mem (filename : string) return mem_t is
      file     f      : text;
      variable l      : line;
      variable tmp    : std_logic_vector(PADW-1 downto 0);
      variable status : file_open_status;
      variable m      : mem_t := (others => (others => '0'));
   begin
      if filename = "" then
         return m;
      end if;
      file_open(status, f, filename, read_mode);
      if status /= open_ok then
         return m;   -- file not found: leave zeros
      end if;
      for i in 0 to SIZE-1 loop
         exit when endfile(f);
         readline(f, l);
         hread(l, tmp);
         m(i) := tmp(WIDTH-1 downto 0);
      end loop;
      file_close(f);
      return m;
   end function init_mem;

   signal mem    : mem_t := init_mem(INITFILE);
   signal rd_reg : std_logic_vector(WIDTH-1 downto 0) := (others => '0');

   signal conflict : std_logic;

begin

   conflict <= '1' when (rden = '1' and wren = '1' and rdaddr = wraddr) else '0';

   -- Read port
   process (rdclk)
   begin
      if rising_edge(rdclk) then
         if rden = '1' then
            rd_reg <= mem(to_integer(unsigned(rdaddr)));
         end if;
      end if;
   end process;

   -- Write port (suppressed on read/write collision)
   process (wrclk)
   begin
      if rising_edge(wrclk) then
         if wren = '1' and conflict = '0' then
            mem(to_integer(unsigned(wraddr))) <= wrdata;
         end if;
      end if;
   end process;

   rddata <= rd_reg;

end architecture rtl;
