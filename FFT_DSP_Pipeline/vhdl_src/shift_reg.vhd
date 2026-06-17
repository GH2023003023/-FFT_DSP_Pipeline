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
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity shift_reg is
   generic (
      WIDTH : positive := 24;
      LEN   : positive := 512
   );
   port (
      clk    : in  std_logic;                            -- clock
      di     : in  std_logic_vector(WIDTH-1 downto 0);   -- data in (written every cycle)
      data_o : out std_logic_vector(WIDTH-1 downto 0)    -- data out, delayed by LEN cycles
   );
end entity shift_reg;

architecture rtl of shift_reg is

   constant AW      : natural                   := clog2(LEN);
   constant LEN_MAX : unsigned(AW-1 downto 0)    := to_unsigned(LEN-1, AW);

   signal addr   : unsigned(AW-1 downto 0) := (others => '0');
   signal rdaddr : unsigned(AW-1 downto 0) := to_unsigned(1, AW);

begin

   process (clk)
   begin
      if rising_edge(clk) then
         if addr = LEN_MAX then
            addr <= (others => '0');
         else
            addr <= addr + 1;
         end if;

         if rdaddr = LEN_MAX then
            rdaddr <= (others => '0');
         else
            rdaddr <= rdaddr + 1;
         end if;
      end if;
   end process;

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
