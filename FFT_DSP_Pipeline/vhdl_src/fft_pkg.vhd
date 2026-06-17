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

package fft_pkg is

   -- Number of bits needed to address n locations (ceil(log2(n))).
   function clog2 (n : positive) return natural;

end package fft_pkg;

package body fft_pkg is

   function clog2 (n : positive) return natural is
      variable result : natural  := 0;
      variable value  : positive := 1;
   begin
      while value < n loop
         value  := value * 2;
         result := result + 1;
      end loop;
      return result;
   end function clog2;

end package body fft_pkg;
