--------------------------------------------------------------------------------
-- fft_pkg.vhd
--
-- Small utility package shared across the FFT pipeline.
-- Provides clog2(), the VHDL equivalent of Verilog's $clog2 system function,
-- so that RAM/shift-register address widths are computed identically to the
-- reference Verilog design.
--
--   clog2(1)    = 0
--   clog2(2)    = 1
--   clog2(512)  = 9
--   clog2(1024) = 10
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

-- The package "declaration" is the public interface: it only lists what the
-- rest of the design is allowed to call. The actual code lives in the body below.
package fft_pkg is

   -- Number of bits needed to address n locations (ceil(log2(n))).
   -- Example: 1024 locations need 10 address bits (2^10 = 1024).
   function clog2 (n : positive) return natural;

end package fft_pkg;

-- The package "body" holds the real implementation of everything declared above.
package body fft_pkg is

   -- Compute ceil(log2(n)) using only integer arithmetic (no real/float math),
   -- which keeps the result identical across simulation and synthesis tools.
   function clog2 (n : positive) return natural is
      variable result : natural  := 0;   -- counts how many times we doubled = the bit count
      variable value  : positive := 1;   -- running power of two: 1, 2, 4, 8, ...
   begin
      -- Keep doubling 'value' until it reaches or passes 'n'. The number of
      -- doublings needed is exactly ceil(log2(n)). (n = 1 needs 0 doublings.)
      while value < n loop
         value  := value * 2;            -- next power of two
         result := result + 1;           -- one more address bit required
      end loop;
      return result;
   end function clog2;

end package body fft_pkg;
