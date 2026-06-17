--------------------------------------------------------------------------------
-- shift_reg.vhd
--
-- RAM-backed delay line of LEN entries. Reads only from the end of the line
-- (as required by the dual-port BRAM implementation). Direct conversion of
-- shift_reg.v.
--
-- A free-running write pointer (addr) and read pointer (rdaddr, one ahead) walk
-- the RAM circularly. Because the two pointers are never equal, read and write
-- enables can both stay asserted permanently. Only valid for LEN > 1 (the FFT
-- butterflies instantiate flip-flop delays directly when LEN = 1).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;          -- unsigned counters for the address pointers

library work;
use work.fft_pkg.all;              -- clog2() to size the pointers from LEN

entity shift_reg is
   generic (
      WIDTH : positive := 24;      -- bits per sample carried through the delay
      LEN   : positive := 512      -- delay length: output = input from LEN cycles ago
   );
   port (
      clk    : in  std_logic;                            -- clock
      di     : in  std_logic_vector(WIDTH-1 downto 0);   -- data in (written every cycle)
      data_o : out std_logic_vector(WIDTH-1 downto 0)    -- data out, delayed by LEN cycles
   );
end entity shift_reg;

architecture rtl of shift_reg is

   constant AW      : natural                   := clog2(LEN);          -- address width needed for LEN words
   constant LEN_MAX : unsigned(AW-1 downto 0)    := to_unsigned(LEN-1, AW);  -- highest valid address (wrap point)

   -- Two free-running circular pointers into the RAM. The read pointer starts
   -- one location ahead of the write pointer, so it always points at the word
   -- written LEN cycles earlier -- that is what creates the LEN-cycle delay.
   signal addr   : unsigned(AW-1 downto 0) := (others => '0');   -- write pointer (starts at 0)
   signal rdaddr : unsigned(AW-1 downto 0) := to_unsigned(1, AW);-- read pointer (starts one ahead)

begin

   -- Advance both pointers every clock, wrapping back to 0 after LEN_MAX so they
   -- cycle through the RAM forever. They stay one apart, so they are never equal
   -- (no read/write address collision -> both enables can stay high in the RAM).
   process (clk)
   begin
      if rising_edge(clk) then
         if addr = LEN_MAX then          -- write pointer wrap-around
            addr <= (others => '0');
         else
            addr <= addr + 1;
         end if;

         if rdaddr = LEN_MAX then        -- read pointer wrap-around
            rdaddr <= (others => '0');
         else
            rdaddr <= rdaddr + 1;
         end if;
      end if;
   end process;

   -- Back the delay line with the dual-port RAM: write the new sample at 'addr'
   -- while reading the oldest sample at 'rdaddr'. Both clocks are the same 'clk'
   -- here, and both enables are tied high since the pointers never collide.
   u_ram : entity work.ram
      generic map (
         WIDTH => WIDTH,
         SIZE  => LEN
      )
      port map (
         rdclk  => clk,
         rden   => '1',
         rdaddr => std_logic_vector(rdaddr),
         rddata => data_o,
         wrclk  => clk,
         wren   => '1',
         wraddr => std_logic_vector(addr),
         wrdata => di
      );

end architecture rtl;
