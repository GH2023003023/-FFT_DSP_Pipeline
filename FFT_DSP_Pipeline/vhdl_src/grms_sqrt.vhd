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
--
-- WHY THIS WORKS (digit-by-digit square root, base 4):
--   Just like long division, we build the answer one digit at a time, most-
--   significant first. In base 4 each "digit" of the radicand is a pair of bits,
--   and each step adds one new bit to the root. Suppose r is the root found so
--   far and we are about to append the next root bit x (x is 0 or 1). After
--   appending, the new root is (2*r + x), and we need
--        (2*r + x)^2  <=  (radicand seen so far)
--   Expanding: (2*r + x)^2 = 4*r^2 + (4*r + x)*x. The 4*r^2 part is already
--   accounted for by the remainder we carry, so the only new amount to subtract
--   when x = 1 is (4*r + 1) = 2*(2*r) + 1, which is exactly the "test" value t
--   below (t = 2*root_t + 1, where root_t = 2*r). So:
--      - bring down the next 2 radicand bits:  rem = (rem << 2) | b
--      - shift the root left to make room:     root_t = r << 1   (= 2*r)
--      - form the trial subtractor:            t = (root_t << 1) | 1   (= 4*r + 1)
--      - if rem >= t the new bit is 1: subtract t and set the bit; else it's 0.
--   "Restoring" simply means: if the trial subtract would go negative we don't
--   do it (here that is the else branch that leaves rem unchanged).
--   After RES_WIDTH such steps every radicand bit has been consumed and root
--   holds floor(sqrt(radicand)).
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

   -- Two-state machine: wait for a radicand (IDLE), then iterate (BUSY).
   type state_t is (IDLE, BUSY);
   signal state  : state_t := IDLE;

   signal nshift : unsigned(RAD_WIDTH-1 downto 0) := (others => '0'); -- radicand, shifted left 2 bits/step (top pair is "next")
   signal root   : unsigned(RES_WIDTH-1 downto 0) := (others => '0'); -- root built so far
   signal rem_r  : unsigned(REM_WIDTH-1 downto 0) := (others => '0'); -- running remainder
   signal cnt    : integer range 0 to RES_WIDTH    := 0;              -- iterations left (counts down)

begin

   -- busy_o is high while the iteration runs (also gates the upstream pipeline).
   busy_o <= '1' when state = BUSY else '0';

   process (clk)
      variable bits     : unsigned(1 downto 0);            -- the next radicand bit-pair (b)
      variable rem_t    : unsigned(REM_WIDTH-1 downto 0);  -- remainder after bringing down that pair
      variable root_t   : unsigned(RES_WIDTH-1 downto 0);  -- root shifted left (= 2*r)
      variable test     : unsigned(REM_WIDTH-1 downto 0);  -- trial subtractor t = 4*r + 1
      variable new_rem  : unsigned(REM_WIDTH-1 downto 0);  -- remainder for next cycle
      variable new_root : unsigned(RES_WIDTH-1 downto 0);  -- root with this step's bit appended
   begin
      if rising_edge(clk) then
         if rst_n = '0' then
            -- Reset everything to the idle, all-zero state.
            state   <= IDLE;
            valid_o <= '0';
            p5_o    <= (others => '0');
            nshift  <= (others => '0');
            root    <= (others => '0');
            rem_r   <= (others => '0');
            cnt     <= 0;
         else
            valid_o <= '0';   -- result valid is a 1-cycle pulse: default low

            case state is
               when IDLE =>
                  -- Latch a new radicand and prime the iteration state.
                  if valid_i = '1' then
                     nshift <= unsigned(rad_i);   -- whole radicand; top 2 bits are processed first
                     root   <= (others => '0');   -- root starts empty
                     rem_r  <= (others => '0');   -- remainder starts at 0
                     cnt    <= RES_WIDTH;         -- one iteration per output bit
                     state  <= BUSY;
                  end if;

               when BUSY =>
                  -- One bit-pair iteration, most-significant pair first.
                  -- 1) Bring down the next two radicand bits into the remainder.
                  bits     := nshift(RAD_WIDTH-1 downto RAD_WIDTH-2);     -- b = top pair of nshift
                  rem_t    := (shift_left(rem_r, 2)) or resize(bits, REM_WIDTH); -- rem = (rem<<2) | b
                  -- 2) Make room in the root for the new bit (root_t = 2*r).
                  root_t   := shift_left(root, 1);
                  -- 3) Trial subtractor t = (2*root_t) | 1 = 4*r + 1  (see header derivation).
                  test     := shift_left(resize(root_t, REM_WIDTH), 1) or to_unsigned(1, REM_WIDTH);
                  -- 4) If the remainder can cover t, the new root bit is 1: subtract and
                  --    set the bit. Otherwise it is 0 and the remainder is left intact
                  --    (this "leave it alone" branch is the restoring step).
                  if rem_t >= test then
                     new_rem  := rem_t - test;
                     new_root := root_t or to_unsigned(1, RES_WIDTH);
                  else
                     new_rem  := rem_t;
                     new_root := root_t;
                  end if;

                  -- Register the iteration results and expose the next radicand pair
                  -- at the top of nshift for the following cycle.
                  rem_r  <= new_rem;
                  root   <= new_root;
                  nshift <= shift_left(nshift, 2);

                  -- After RES_WIDTH iterations the root is complete: publish P5 and
                  -- pulse valid; otherwise keep counting down.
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
