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
use ieee.std_logic_1164.all;          -- std_logic / std_logic_vector types
use ieee.numeric_std.all;             -- unsigned + to_integer for address math
use std.textio.all;                   -- text file reading (readline) for INITFILE
use ieee.std_logic_textio.all;        -- hread: read a hex line into a std_logic_vector

library work;
use work.fft_pkg.all;                 -- brings in clog2() used to size the address ports

entity ram is
   generic (
      INITFILE : string   := "";      -- hex file to preload (empty => start all zeros)
      WIDTH    : positive := 64;      -- bits per memory word
      SIZE     : positive := 512      -- number of words in the memory
   );
   port (
      -- Read port (its own clock so reader and writer can be in different domains)
      rdclk  : in  std_logic;                                    -- read clock
      rden   : in  std_logic;                                    -- read enable (1 = do a read this cycle)
      rdaddr : in  std_logic_vector(clog2(SIZE)-1 downto 0);     -- read address, just wide enough for SIZE words
      rddata : out std_logic_vector(WIDTH-1 downto 0);           -- data read out (registered: appears one cycle later)
      -- Write port
      wrclk  : in  std_logic;                                    -- write clock
      wren   : in  std_logic;                                    -- write enable (1 = store wrdata this cycle)
      wraddr : in  std_logic_vector(clog2(SIZE)-1 downto 0);     -- write address
      wrdata : in  std_logic_vector(WIDTH-1 downto 0)            -- data to store
   );
end entity ram;

architecture rtl of ram is

   -- The memory itself: an array of SIZE words, each WIDTH bits wide.
   type mem_t is array (0 to SIZE-1) of std_logic_vector(WIDTH-1 downto 0);

   -- Width rounded up to a multiple of 4 so hread() always has whole hex digits.
   -- One hex digit = 4 bits, so a vector read by hread must be a multiple of 4 bits.
   constant PADW : natural := ((WIDTH + 3) / 4) * 4;

   -- Load the memory from a hex file (or zeros if INITFILE = "").
   -- Synthesizable: uses hread on FIXED-WIDTH hex (the .mem files are padded to
   -- PADW/4 digits) so each line fills the vector exactly. Both Vivado synthesis
   -- and xsim support this pattern.
   -- "impure" because it reads an external file, so its result can depend on
   -- more than just its arguments. It returns the fully populated memory image.
   impure function init_mem (filename : string) return mem_t is
      file     f      : text;                                  -- the open text file handle
      variable l      : line;                                  -- one line of text from the file
      variable tmp    : std_logic_vector(PADW-1 downto 0);     -- holds the padded hex value just read
      variable status : file_open_status;                      -- did the file open succeed?
      variable m      : mem_t := (others => (others => '0'));  -- result, starts all zeros
   begin
      -- No file requested: return the zero-filled memory as-is.
      if filename = "" then
         return m;
      end if;
      file_open(status, f, filename, read_mode);
      -- If the file is missing, don't error out; just keep the zeros.
      if status /= open_ok then
         return m;   -- file not found: leave zeros
      end if;
      -- Read one hex value per line into successive words, stopping at end of
      -- file or once the memory is full (whichever comes first).
      for i in 0 to SIZE-1 loop
         exit when endfile(f);
         readline(f, l);                  -- pull the next text line
         hread(l, tmp);                   -- parse it as hex into the PADW-wide temp
         m(i) := tmp(WIDTH-1 downto 0);   -- keep only the real WIDTH bits (drop padding)
      end loop;
      file_close(f);
      return m;
   end function init_mem;

   signal mem    : mem_t := init_mem(INITFILE);                       -- the RAM array, optionally preloaded at startup
   signal rd_reg : std_logic_vector(WIDTH-1 downto 0) := (others => '0');  -- registers the read data (gives BRAM 1-cycle read latency)

   signal conflict : std_logic;   -- high when a read and write hit the same address at once

begin

   -- Detect a same-address read+write in the same cycle. Reads win, so we use
   -- this flag to cancel the conflicting write (avoids reading half-updated data).
   conflict <= '1' when (rden = '1' and wren = '1' and rdaddr = wraddr) else '0';

   -- Read port: on each read clock, if enabled, latch the addressed word into
   -- rd_reg. The registered output is what makes this infer block RAM.
   process (rdclk)
   begin
      if rising_edge(rdclk) then
         if rden = '1' then
            rd_reg <= mem(to_integer(unsigned(rdaddr)));   -- convert address bits to an index, then read
         end if;
      end if;
   end process;

   -- Write port (suppressed on read/write collision)
   process (wrclk)
   begin
      if rising_edge(wrclk) then
         if wren = '1' and conflict = '0' then              -- write only when enabled AND not colliding with a read
            mem(to_integer(unsigned(wraddr))) <= wrdata;
         end if;
      end if;
   end process;

   rddata <= rd_reg;   -- drive the output port from the read register

end architecture rtl;
