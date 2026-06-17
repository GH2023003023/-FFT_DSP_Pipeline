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
use ieee.std_logic_1164.all;       -- Standard wire types (std_logic / std_logic_vector)
use ieee.numeric_std.all;          -- Numeric types and conversions (signed, unsigned, to_integer)
use std.textio.all;                -- File I/O: open the .mem file and read it line by line
use ieee.std_logic_textio.all;     -- Adds hread() so we can parse hex text into bit vectors

library work;
use work.fft_pkg.all;              -- Project package: provides clog2() (clog2(1024)=10 address bits)

-- ENTITY: the external pins of this ROM block.
entity input_rom is
   generic (
      WIDTH    : positive := 16;    -- Bits per stored sample (samples = round(csv * 4096), 16-bit)
      DEPTH    : positive := 1024;  -- Number of samples stored (one full FFT frame)
      INITFILE : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/input_hex.mem"
                                    -- Path to the hex file that pre-loads the sample values
   );
   port (
      clk  : in  std_logic;                                 -- clock
      en   : in  std_logic;                                 -- read enable
      addr : in  std_logic_vector(clog2(DEPTH)-1 downto 0); -- sample address (0..DEPTH-1)
      dout : out signed(WIDTH-1 downto 0)                   -- sample out (1-cycle registered read)
   );
end entity input_rom;

architecture rtl of input_rom is

   -- Array type for the memory: DEPTH slots, each WIDTH bits wide (becomes block RAM on FPGA).
   type rom_t is array (0 to DEPTH-1) of std_logic_vector(WIDTH-1 downto 0);
   -- PADW = WIDTH rounded up to a multiple of 4, because each hex digit read by hread() is 4 bits.
   constant PADW : natural := ((WIDTH + 3) / 4) * 4;

   -- Runs ONCE at elaboration to fill the ROM array from the hex file.
   -- 'impure' because it reads external state (the file), not just its arguments.
   impure function init_rom (filename : string) return rom_t is
      file     f      : text;                                 -- handle to the open file
      variable l      : line;                                 -- one text line read from the file
      variable tmp    : std_logic_vector(PADW-1 downto 0);    -- holds the parsed hex value
      variable status : file_open_status;                     -- whether the file opened OK
      variable m      : rom_t := (others => (others => '0'));  -- the array we build, starts all-zero
   begin
      if filename = "" then            -- no file given -> return an all-zero ROM
         return m;
      end if;
      file_open(status, f, filename, read_mode);
      if status /= open_ok then         -- file missing / unreadable -> return all-zero ROM (flags a bad path)
         return m;
      end if;
      for i in 0 to DEPTH-1 loop        -- read up to DEPTH samples, one per line
         exit when endfile(f);          -- stop early if the file has fewer lines than DEPTH
         readline(f, l);                -- pull the next text line (e.g. "0F3A") into buffer l
         hread(l, tmp);                 -- parse those hex digits into the bit vector tmp
         m(i) := tmp(WIDTH-1 downto 0); -- keep the low WIDTH bits (drops any pad bits) into slot i
      end loop;
      file_close(f);                    -- release the file
      return m;                         -- hand back the fully populated ROM contents
   end function init_rom;

   -- The memory itself, pre-loaded at elaboration; Vivado infers this as block RAM.
   signal rom  : rom_t := init_rom(INITFILE);
   -- Output register: gives the 1-cycle registered-read latency that lets it map to block RAM.
   signal dreg : std_logic_vector(WIDTH-1 downto 0) := (others => '0');

begin

   -- Synchronous read: on each rising edge, if enabled, latch rom[addr] into the output register.
   -- The data therefore appears on dout one clock AFTER addr is applied (must be accounted for upstream).
   process (clk)
   begin
      if rising_edge(clk) then
         if en = '1' then                            -- en=0 holds the last value (no read)
            dreg <= rom(to_integer(unsigned(addr))); -- addr bits -> integer index -> fetch sample
         end if;
      end if;
   end process;

   -- Re-type the registered bits as signed so downstream signed math uses them directly.
   dout <= signed(dreg);

end architecture rtl;
