--------------------------------------------------------------------------------
-- grms_block.vhd
--
-- Top of the GRMS/P5 chain. New block (not in the reference Verilog).
-- Wires grms_accumulator -> grms_scale -> grms_sqrt and exposes every
-- intermediate so verification can proceed in stages (sum, then scaling/radicand,
-- then sqrt, then the final P5), as the spec requires.
--
--   stream {valid,bin,mag}  --> [accumulator] --sum--> [scale] --rad--> [sqrt] --> P5
--
-- Outputs:
--   sum_o   : Σ mag^2 over bins BIN_MIN..BIN_MAX (Q0, ACC_WIDTH bits)
--   rad_o   : radicand sum*CQ2 (debug / scaling check, RAD_WIDTH bits)
--   p5_o    : P5 in Q(FRAC_BITS)  (P5 = p5_o / 2^FRAC_BITS)
--   sum_valid / p5_valid : 1-cycle done pulses for the respective stages
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity grms_block is
   generic (
      MAG_WIDTH : positive := 48;
      BIN_WIDTH : positive := 10;
      ACC_WIDTH : positive := 72;
      N         : positive := 1024;
      BIN_MIN   : natural  := 0;
      BIN_MAX   : natural  := 256;
      CQ2       : positive := 139000517;
      CQ2_BITS  : positive := 28;
      FRAC_BITS : natural  := 24;
      RAD_WIDTH : positive := 100;
      RES_WIDTH : positive := 50;
      REM_WIDTH : positive := 54
   );
   port (
      clk       : in  std_logic;
      rst_n     : in  std_logic;
      valid_i   : in  std_logic;
      bin_i     : in  std_logic_vector(BIN_WIDTH-1 downto 0);
      mag_i     : in  unsigned(MAG_WIDTH-1 downto 0);
      sum_o     : out std_logic_vector(ACC_WIDTH-1 downto 0);
      sum_valid : out std_logic;
      rad_o     : out std_logic_vector(RAD_WIDTH-1 downto 0);
      p5_o      : out std_logic_vector(RES_WIDTH-1 downto 0);
      p5_valid  : out std_logic;
      busy_o    : out std_logic
   );
end entity grms_block;

architecture rtl of grms_block is

   signal sum         : std_logic_vector(ACC_WIDTH-1 downto 0);
   signal acc_done    : std_logic;
   signal rad         : std_logic_vector(RAD_WIDTH-1 downto 0);
   signal scale_valid : std_logic;

begin

   u_acc : entity work.grms_accumulator
      generic map (
         MAG_WIDTH => MAG_WIDTH, BIN_WIDTH => BIN_WIDTH, ACC_WIDTH => ACC_WIDTH,
         N => N, BIN_MIN => BIN_MIN, BIN_MAX => BIN_MAX
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => valid_i,
         bin_i => bin_i, mag_i => mag_i, sum_o => sum, done_o => acc_done
      );

   u_scale : entity work.grms_scale
      generic map (
         ACC_WIDTH => ACC_WIDTH, CQ2 => CQ2, CQ2_BITS => CQ2_BITS,
         FRAC_BITS => FRAC_BITS, RAD_WIDTH => RAD_WIDTH
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => acc_done, sum_i => sum,
         valid_o => scale_valid, rad_o => rad
      );

   u_sqrt : entity work.grms_sqrt
      generic map (
         RAD_WIDTH => RAD_WIDTH, RES_WIDTH => RES_WIDTH, REM_WIDTH => REM_WIDTH,
         FRAC_BITS => FRAC_BITS
      )
      port map (
         clk => clk, rst_n => rst_n, valid_i => scale_valid, rad_i => rad,
         busy_o => busy_o, valid_o => p5_valid, p5_o => p5_o
      );

   sum_o     <= sum;
   sum_valid <= acc_done;
   rad_o     <= rad;

end architecture rtl;
