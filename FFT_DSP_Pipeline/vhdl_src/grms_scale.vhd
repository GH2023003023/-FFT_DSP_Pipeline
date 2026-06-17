--------------------------------------------------------------------------------
-- grms_scale.vhd
--
-- Second stage of the GRMS/P5 chain. New block (not in the reference Verilog).
--
-- Applies the scaling constant C and prepares the radicand for the square root.
--   P5 = sqrt(sum * C)
-- We want P5 in fixed point with FRAC_BITS fractional bits:
--   P5_q = round(P5 * 2^FRAC_BITS) = floor( sqrt( sum * C * 2^(2*FRAC_BITS) ) )
-- so this block forms the integer radicand
--   rad = sum * CQ2 ,   CQ2 = round(C * 2^(2*FRAC_BITS))
-- and grms_sqrt then returns isqrt(rad) = P5 in Q(FRAC_BITS).
--
-- With FRAC_BITS = 24:  CQ2 = round(C * 2^48) = 139000517 (rel. error 2.3e-9 vs
-- the exact C = 4.938290369649807e-07). CQ2 is a constant coefficient, so the
-- multiply infers an efficient constant multiplier rather than a full 28-bit one.
--
-- Widths: sum is ACC_WIDTH (72) bits, CQ2 is 28 bits, so rad is up to 100 bits.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity grms_scale is
   generic (
      ACC_WIDTH : positive := 72;
      CQ2       : positive := 139000517;   -- round(C * 2^(2*FRAC_BITS)), FRAC_BITS=24
      CQ2_BITS  : positive := 28;           -- bit width of CQ2
      FRAC_BITS : natural  := 24;           -- P5 fractional bits (used by grms_sqrt)
      RAD_WIDTH : positive := 100           -- = ACC_WIDTH + CQ2_BITS
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;                              -- active-low sync reset
      valid_i : in  std_logic;                              -- sum_i is valid this cycle (start)
      sum_i   : in  std_logic_vector(ACC_WIDTH-1 downto 0); -- band sum from the accumulator
      valid_o : out std_logic;                              -- rad_o valid (valid_i delayed 1 cycle)
      rad_o   : out std_logic_vector(RAD_WIDTH-1 downto 0)  -- radicand = sum_i * CQ2
   );
end entity grms_scale;

architecture rtl of grms_scale is
begin

   process (clk)
      -- Full-width product: a (ACC_WIDTH x CQ2_BITS) multiply needs ACC_WIDTH+CQ2_BITS bits.
      variable prod : unsigned(ACC_WIDTH+CQ2_BITS-1 downto 0);
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            valid_o <= '0';
            rad_o   <= (others => '0');
         else
            -- One registered multiply: scale the band sum by the integer constant CQ2.
            -- CQ2 = round(C * 2^(2*FRAC_BITS)), so rad already carries the 2^48 factor
            -- that makes the later square root come out in Q(FRAC_BITS).
            prod    := unsigned(sum_i) * to_unsigned(CQ2, CQ2_BITS);
            -- resize to RAD_WIDTH (= ACC_WIDTH+CQ2_BITS here, so no bits are lost).
            rad_o   <= std_logic_vector(resize(prod, RAD_WIDTH));
            valid_o <= valid_i;   -- pass valid through with the same 1-cycle latency as the data
         end if;
      end if;
   end process;

end architecture rtl;
