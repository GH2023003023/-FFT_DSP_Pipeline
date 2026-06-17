--------------------------------------------------------------------------------
-- ff_sync.vhd
--
-- Multi-stage flip-flop synchronizer for clock-domain crossing of a slow /
-- quasi-static signal (e.g. an asynchronous reset). Direct conversion of
-- ff_sync.v.
--
-- The ASYNC_REG attribute tells Vivado these registers may capture metastable
-- values; it keeps them packed together and excludes them from timing-driven
-- optimizations, exactly like the (* ASYNC_REG = "TRUE" *) pragma in Verilog.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

entity ff_sync is
   generic (
      WIDTH  : positive := 1;   -- number of bits to synchronize
      STAGES : positive := 2    -- number of FF stages (>=2 to resolve metastability)
   );
   port (
      dest_clk : in  std_logic;                          -- destination-domain clock
      d        : in  std_logic_vector(WIDTH-1 downto 0); -- async input (may be metastable)
      q        : out std_logic_vector(WIDTH-1 downto 0)  -- synchronized output (STAGES cycles later)
   );
end entity ff_sync;

architecture rtl of ff_sync is

   type sync_array_t is array (0 to STAGES-1) of std_logic_vector(WIDTH-1 downto 0);
   signal sync : sync_array_t := (others => (others => '0'));

   attribute ASYNC_REG : string;
   attribute ASYNC_REG of sync : signal is "TRUE";

begin

   process (dest_clk)
   begin
      if rising_edge(dest_clk) then
         sync(0) <= d;
         for i in 0 to STAGES-2 loop   -- null range when STAGES = 1
            sync(i+1) <= sync(i);
         end loop;
      end if;
   end process;

   q <= sync(STAGES-1);

end architecture rtl;
