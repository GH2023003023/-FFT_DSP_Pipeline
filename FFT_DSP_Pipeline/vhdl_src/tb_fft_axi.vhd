--------------------------------------------------------------------------------
-- tb_fft_axi.vhd   (SIMULATION) -- verifies the AXI4-Lite read interface.
--
-- Resets the DUT, lets the free-running pipeline settle, then issues real
-- AXI4-Lite read transactions for the result registers and prints them. The
-- values must match the golden / direct-pipeline results.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_fft_axi is
end entity tb_fft_axi;

architecture sim of tb_fft_axi is

   constant AW : integer := 8;     -- AXI address width (matches the DUT's 8 bits)
   constant K  : integer := 10;    -- number of Top-10 peaks to read back

   -- These signals model the AXI4-Lite MASTER (the role the Zynq PS plays). The
   -- testbench drives the master-side outputs (*valid, addr, data) and observes
   -- the slave-side outputs (*ready, rdata, ...).
   signal clk     : std_logic := '0';                     -- 100 MHz bus clock
   signal aresetn : std_logic := '0';                     -- active-LOW reset
   signal awaddr  : std_logic_vector(AW-1 downto 0) := (others => '0');  -- write address
   signal awvalid : std_logic := '0';                     -- write address valid (master)
   signal awready : std_logic;                            -- write address ready (slave)
   signal wdata   : std_logic_vector(31 downto 0) := (others => '0');    -- write data
   signal wstrb   : std_logic_vector(3 downto 0) := "1111";             -- byte strobes (all bytes)
   signal wvalid  : std_logic := '0';                     -- write data valid (master)
   signal wready  : std_logic;                            -- write data ready (slave)
   signal bresp   : std_logic_vector(1 downto 0);         -- write response code (slave)
   signal bvalid  : std_logic;                            -- write response valid (slave)
   signal bready  : std_logic := '0';                     -- write response ready (master)
   signal araddr  : std_logic_vector(AW-1 downto 0) := (others => '0');  -- read address
   signal arvalid : std_logic := '0';                     -- read address valid (master)
   signal arready : std_logic;                            -- read address ready (slave)
   signal rdata   : std_logic_vector(31 downto 0);        -- read data (slave)
   signal rresp   : std_logic_vector(1 downto 0);         -- read response code (slave)
   signal rvalid  : std_logic;                            -- read data valid (slave)
   signal rready  : std_logic := '0';                     -- read data ready (master)

   -- format a std_logic_vector as an uppercase hex string (MSB first) for printing
   function to_hex (slv : std_logic_vector) return string is
      constant ndig     : integer := (slv'length + 3) / 4;
      constant hexchars : string(1 to 16) := "0123456789ABCDEF";
      variable v        : unsigned(ndig*4-1 downto 0);
      variable s        : string(1 to ndig);
   begin
      v := resize(unsigned(slv), ndig*4);
      for i in 0 to ndig-1 loop
         s(ndig - i) := hexchars(to_integer(v((i+1)*4-1 downto i*4)) + 1);
      end loop;
      return s;
   end function;

   -- one AXI4-Lite read of word index `idx`, result in `data`.
   -- Implements the master side of the read handshake step by step:
   --   1) put the byte address (idx*4) on the read-address channel, assert ARVALID
   --   2) wait for the slave to assert ARREADY (address accepted), then drop ARVALID
   --   3) assert RREADY and wait for RVALID (data available), then capture RDATA
   procedure axi_read (constant idx     : in  integer;
                       signal   clk     : in  std_logic;
                       signal   araddr  : out std_logic_vector(AW-1 downto 0);
                       signal   arvalid : out std_logic;
                       signal   arready : in  std_logic;
                       signal   rdata   : in  std_logic_vector(31 downto 0);
                       signal   rvalid  : in  std_logic;
                       signal   rready  : out std_logic;
                       variable data    : out std_logic_vector(31 downto 0)) is
   begin
      araddr  <= std_logic_vector(to_unsigned(idx*4, AW));  -- word index -> byte address
      arvalid <= '1';                                       -- present the read address
      rready  <= '0';
      wait until rising_edge(clk) and arready = '1';        -- wait until slave accepts the address
      arvalid <= '0';
      rready  <= '1';                                       -- ready to take the data
      wait until rising_edge(clk) and rvalid = '1';         -- wait until data is valid
      data    := rdata;                                     -- capture the returned word
      rready  <= '0';
   end procedure;

begin

   -- 100 MHz clock: toggle every 5 ns -> 10 ns period
   clk <= not clk after 5 ns;

   dut : entity work.fft_axi_lite
      port map (
         s_axi_aclk => clk, s_axi_aresetn => aresetn,
         s_axi_awaddr => awaddr, s_axi_awprot => "000", s_axi_awvalid => awvalid, s_axi_awready => awready,
         s_axi_wdata => wdata, s_axi_wstrb => wstrb, s_axi_wvalid => wvalid, s_axi_wready => wready,
         s_axi_bresp => bresp, s_axi_bvalid => bvalid, s_axi_bready => bready,
         s_axi_araddr => araddr, s_axi_arprot => "000", s_axi_arvalid => arvalid, s_axi_arready => arready,
         s_axi_rdata => rdata, s_axi_rresp => rresp, s_axi_rvalid => rvalid, s_axi_rready => rready
      );

   stim : process
      variable d, dlo, dhi : std_logic_vector(31 downto 0);  -- words returned by axi_read
   begin
      -- Reset sequence: hold reset low, then release it on a clock edge.
      aresetn <= '0';
      wait for 103 ns;
      wait until rising_edge(clk);
      aresetn <= '1';

      -- let the free-running pipeline produce several settled frames before we
      -- read; by now the result registers hold a stable, valid frame
      wait for 70 us;

      -- read STATUS (reg 0): frame count in [15:0], results-valid flag in [16]
      axi_read(0, clk, araddr, arvalid, arready, rdata, rvalid, rready, d);
      report "AXI STATUS = 0x" & to_hex(d) & "  (frame_cnt=" & integer'image(to_integer(unsigned(d(15 downto 0))))
           & " valid=" & std_logic'image(d(16)) & ")";

      -- read the Top-10: each peak needs 3 reads (bin, Mag^2 low, Mag^2 high);
      -- the two halves are concatenated back into the full 54-bit Mag^2 for print
      report "===== AXI-READ TOP-10 =====";
      for r in 0 to K-1 loop
         axi_read(1 + r,  clk, araddr, arvalid, arready, rdata, rvalid, rready, d);    -- bin
         axi_read(11 + r, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);  -- mag lo
         axi_read(21 + r, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);  -- mag hi
         report "  rank " & integer'image(r) & "  bin=" & integer'image(to_integer(unsigned(d(9 downto 0))))
              & "  magsq=0x" & to_hex(dhi(21 downto 0)) & to_hex(dlo);   -- hi[21:0] : lo[31:0] = 54 bits
      end loop;

      -- read GRMS_SUM (72 bits across regs 31/32/33) and P5 (Q34 across regs 34/35)
      report "===== AXI-READ GRMS =====";
      axi_read(31, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);  -- GRMS_SUM [31:0]
      axi_read(32, clk, araddr, arvalid, arready, rdata, rvalid, rready, d);    -- GRMS_SUM [63:32]
      axi_read(33, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);  -- GRMS_SUM [71:64]
      report "  GRMS_SUM = 0x" & to_hex(dhi(7 downto 0)) & to_hex(d) & to_hex(dlo);
      axi_read(34, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);  -- P5Q [31:0]
      axi_read(35, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);  -- P5Q [49:32]
      report "  P5Q      = 0x" & to_hex(dhi(17 downto 0)) & to_hex(dlo) & "   (P5 = P5Q / 2^34)";
      report "===== AXI TEST DONE =====";
      finish;   -- end the simulation cleanly
   end process;

   -- watchdog: aborts the run if it ever takes longer than 300 us (e.g. the
   -- handshake never completes), instead of hanging forever
   wd : process
   begin
      wait for 300 us;
      report "TIMEOUT" severity failure;
   end process;

end architecture sim;
