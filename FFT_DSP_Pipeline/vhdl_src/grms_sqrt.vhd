--------------------------------------------------------------------------------
-- grms_sqrt.vhd
--
-- Third stage of the GRMS/P5 chain. New block (not in the reference Verilog).
--
-- Computes floor(sqrt(rad)) of the RAD_WIDTH-bit radicand using the classic
-- restoring bit-pair square-root algorithm: process two radicand bits (MSB
-- first) per cycle, RES_WIDTH = RAD_WIDTH/2 cycles total. Tiny area (a shifter,
-- an adder/subtractor and a comparator) -- appropriate because GRMS runs once
-- per frame, so the ~50-cycle latency is irrelevant.
--
-- Because the radicand was built as rad = sum * round(C*2^48) (Q48 under the
-- root), the returned root IS P5 in Q24:  P5 = p5_o / 2^FRAC_BITS,  FRAC_BITS=24.
--
-- Per iteration (root r, remainder rem, next bit-pair b):
--   rem  = (rem << 2) | b
--   r    = r << 1
--   t    = 2*r + 1
--   if rem >= t :  rem -= t ;  r |= 1
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity grms_sqrt is
   generic (
      RAD_WIDTH : positive := 100;   -- radicand width (must be even)
      RES_WIDTH : positive := 50;    -- = RAD_WIDTH/2, result width
      REM_WIDTH : positive := 54;    -- remainder scratch width (>= RES_WIDTH+2)
      FRAC_BITS : natural  := 24      -- P5 fractional bits (informational)
   );
   port (
      clk     : in  std_logic;
      rst_n   : in  std_logic;
      valid_i : in  std_logic;                            -- radicand valid (start)
      rad_i   : in  std_logic_vector(RAD_WIDTH-1 downto 0);
      busy_o  : out std_logic;
      valid_o : out std_logic;                            -- result valid (1-cycle pulse)
      p5_o    : out std_logic_vector(RES_WIDTH-1 downto 0)
   );
end entity grms_sqrt;

architecture rtl of grms_sqrt is

   type state_t is (IDLE, BUSY);
   signal state  : state_t := IDLE;

   signal nshift : unsigned(RAD_WIDTH-1 downto 0) := (others => '0');
   signal root   : unsigned(RES_WIDTH-1 downto 0) := (others => '0');
   signal rem_r  : unsigned(REM_WIDTH-1 downto 0) := (others => '0');
   signal cnt    : integer range 0 to RES_WIDTH    := 0;

begin

   busy_o <= '1' when state = BUSY else '0';

   process (clk)
      variable bits     : unsigned(1 downto 0);
      variable rem_t    : unsigned(REM_WIDTH-1 downto 0);
      variable root_t   : unsigned(RES_WIDTH-1 downto 0);
      variable test     : unsigned(REM_WIDTH-1 downto 0);
      variable new_rem  : unsigned(REM_WIDTH-1 downto 0);
      variable new_root : unsigned(RES_WIDTH-1 downto 0);
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            state   <= IDLE;
            valid_o <= '0';
            p5_o    <= (others => '0');
            nshift  <= (others => '0');
            root    <= (others => '0');
            rem_r   <= (others => '0');
            cnt     <= 0;
         else
            valid_o <= '0';

            case state is
               when IDLE =>
                  if valid_i = '1' then
                     nshift <= unsigned(rad_i);
                     root   <= (others => '0');
                     rem_r  <= (others => '0');
                     cnt    <= RES_WIDTH;
                     state  <= BUSY;
                  end if;

               when BUSY =>
                  -- one bit-pair iteration (MSB pair first)
                  bits     := nshift(RAD_WIDTH-1 downto RAD_WIDTH-2);
                  rem_t    := (shift_left(rem_r, 2)) or resize(bits, REM_WIDTH);
                  root_t   := shift_left(root, 1);
                  test     := shift_left(resize(root_t, REM_WIDTH), 1) or to_unsigned(1, REM_WIDTH);
                  if rem_t >= test then
                     new_rem  := rem_t - test;
                     new_root := root_t or to_unsigned(1, RES_WIDTH);
                  else
                     new_rem  := rem_t;
                     new_root := root_t;
                  end if;

                  rem_r  <= new_rem;
                  root   <= new_root;
                  nshift <= shift_left(nshift, 2);

                  if cnt = 1 then
                     p5_o    <= std_logic_vector(new_root);
                     valid_o <= '1';
                     state   <= IDLE;
                  else
                     cnt <= cnt - 1;
                  end if;
            end case;
         end if;
      end if;
   end process;

end architecture rtl;
