--------------------------------------------------------------------------------
-- hann_rom.vhd
--
-- A READ-ONLY MEMORY (ROM) that stores 1024 pre-calculated Hann window values.
-- These values are loaded from a hex file when the simulation/synthesis starts.
--
-- WHY DO WE NEED THIS?
--   The FFT needs its input data "smoothed at the edges" to avoid fake frequencies.
--   The Hann window does this. We pre-calculate 1024 smooth curve values in MATLAB,
--   save them to a file, and this ROM stores them so the hardware can use them.
--
-- Q15 FORMAT:
--   Hann values are normally 0.0 to 1.0 (fractions). Hardware can't store fractions,
--   so we multiply by 32767 and round: 1.0 → 32767, 0.5 → 16383, 0.0 → 0
--   This is called Q15 (15 fractional bits).
--
-- HOW READING WORKS:
--   Give it an address (0 to 1023) → 1 clock cycle later → output has the coefficient
--   The 1-cycle delay is because the output goes through a register (flip-flop)
--   which is what allows this to be inferred as fast Block-RAM on the FPGA.
--
-- OUTPUT TYPE:
--   Values are always positive (0 to 32767), but output is typed 'signed'
--   so it plugs directly into the signed multiplier in hann_window without conversion.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;       -- Standard wire types (std_logic)
use ieee.numeric_std.all;          -- Math and type conversions (unsigned, signed, to_integer)
use std.textio.all;                -- File I/O: needed to open and read the .mem file
use ieee.std_logic_textio.all;     -- Hex reading: extends textio with hread() for hex values

library work;
use work.fft_pkg.all;              -- Our custom package: provides clog2() function
                                   -- clog2(1024) = 10 → tells us we need 10 address bits


-- ============================================================
-- ENTITY: External pins of this chip (what connects to outside)
-- ============================================================
entity hann_rom is
   generic (
      COEFF_WIDTH : positive := 16;    -- Each stored value is 16 bits (holds 0 to 32767 for Q15)
      DEPTH       : positive := 1024;  -- Total number of stored values (one per FFT sample)
      INITFILE    : string   := "C:/FFT/FFT_DSP_Pipeline/coeffs/hann_coeffs.mem"
                                       -- Path to the .mem file containing 1024 hex coefficients
   );
   port (
      clk  : in  std_logic;                                  -- Clock: ROM reads happen on rising edge
      en   : in  std_logic;                                  -- Read Enable: 1 = read, 0 = hold last value
      addr : in  std_logic_vector(clog2(DEPTH)-1 downto 0); -- Address: which coefficient to read (0 to 1023, needs 10 bits)
      dout : out signed(COEFF_WIDTH-1 downto 0)             -- Output: the 16-bit Hann coefficient (arrives 1 cycle after addr)
   );
end entity hann_rom;


-- ============================================================
-- ARCHITECTURE: Internal structure and logic
-- ============================================================
architecture rtl of hann_rom is

   -- Define a new array type: 1024 slots, each 16 bits wide
   -- This will become the actual Block-RAM on the FPGA
   type rom_t is array (0 to DEPTH-1) of std_logic_vector(COEFF_WIDTH-1 downto 0);

   -- PADW = Padded Width: rounds COEFF_WIDTH up to nearest multiple of 4
   -- Needed because hread() reads hex digits (1 hex digit = 4 bits exactly)
   -- Example: COEFF_WIDTH=16 → PADW=16 (no change); COEFF_WIDTH=14 → PADW=16 (padded up)
   constant PADW : natural := ((COEFF_WIDTH + 3) / 4) * 4;

   -- --------------------------------------------------------
   -- FILE-LOADING FUNCTION
   -- This function runs ONCE at startup to fill the ROM array from the .mem file.
   -- It is 'impure' because it reads from an external file (outside the function itself).
   -- --------------------------------------------------------
   impure function init_rom (filename : string) return rom_t is
      file     f      : text;                                      -- File handle (pointer to open file)
      variable l      : line;                                      -- Temporary line buffer (holds one text line)
      variable tmp    : std_logic_vector(PADW-1 downto 0);        -- Temporary bit storage for one hex value
      variable status : file_open_status;                          -- Records if file opened OK or failed
      variable m      : rom_t := (others => (others => '0'));      -- The ROM array, starts as all zeros
   begin

      -- Safety Check 1: No filename given → return empty ROM immediately
      if filename = "" then
         return m;
      end if;

      -- Try to open the .mem file for reading
      file_open(status, f, filename, read_mode);

      -- Safety Check 2: File not found or can't be opened → return all-zeros ROM
      -- In simulation: ROM will be empty, output will be wrong (tells you path is bad)
      -- In synthesis: MUST fix the path - chip will have no coefficients!
      if status /= open_ok then
         return m;
      end if;

      -- Read all 1024 coefficients one by one
      for i in 0 to DEPTH-1 loop

         -- Safety Check 3: Stop if file ends early (incomplete .mem file)
         exit when endfile(f);

         readline(f, l);          -- Read one line of text from file into buffer 'l'
                                  -- Each line looks like: "7FFF" (one 4-digit hex value)

         hread(l, tmp);           -- Parse the hex digits from line 'l' into bits in 'tmp'
                                  -- "7FFF" → 0111 1111 1111 1111 in binary

         m(i) := tmp(COEFF_WIDTH-1 downto 0);  -- Store lower 16 bits into ROM slot i
                                               -- (Discards any padding bits if PADW > COEFF_WIDTH)
      end loop;

      file_close(f);    -- Close the file cleanly after reading all values
      return m;         -- Return the fully loaded 1024-entry ROM array
   end function init_rom;

   -- --------------------------------------------------------
   -- SIGNALS (Internal wires/registers)
   -- --------------------------------------------------------

   -- The actual ROM storage: 1024 × 16-bit array
   -- Initialized by calling init_rom() ONCE at elaboration (before simulation starts)
   -- Vivado recognizes this pattern and maps it to FPGA Block-RAM
   signal rom  : rom_t := init_rom(INITFILE);

   -- Output register (flip-flop): creates the 1-cycle read latency
   -- Data path: ROM array → dreg (register) → dout (output pin)
   -- The register is what makes Vivado infer this as Block-RAM (not slower distributed RAM)
   signal dreg : std_logic_vector(COEFF_WIDTH-1 downto 0) := (others => '0');  -- Starts at zero

begin

   -- ============================================================
   -- CLOCKED READ PROCESS
   -- On every rising edge of the clock:
   --   If enabled → fetch coefficient from ROM at given address → store in output register
   --   If not enabled → output register holds its last value (no change)
   -- ============================================================
   process (clk)
   begin
      if rising_edge(clk) then          -- Only act on the rising edge (0→1 transition)
         if en = '1' then               -- Only read if read-enable is HIGH

            -- THE CORE READ OPERATION:
            -- 1. addr is raw bits  → unsigned(addr) makes it a number
            -- 2. to_integer(...)   → converts to plain integer (e.g., 0 to 1023)
            -- 3. rom(integer)      → fetches the 16-bit coefficient at that slot
            -- 4. dreg <=           → stores it in output register (appears on dout next cycle)
            dreg <= rom(to_integer(unsigned(addr)));

         end if;
      end if;
   end process;

   -- ============================================================
   -- OUTPUT ASSIGNMENT
   -- Continuously drive the output pin with whatever is in the register.
   -- signed() cast: converts raw bits to signed type so hann_window can
   -- directly use it in signed multiplication without extra conversion.
   -- ============================================================
   dout <= signed(dreg);

end architecture rtl;