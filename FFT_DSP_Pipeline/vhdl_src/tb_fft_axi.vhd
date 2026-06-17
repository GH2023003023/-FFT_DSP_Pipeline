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

   constant AW : integer := 8;
   constant K  : integer := 10;

   signal clk     : std_logic := '0';
   signal aresetn : std_logic := '0';
   signal awaddr  : std_logic_vector(AW-1 downto 0) := (others => '0');
   signal awvalid : std_logic := '0';
   signal awready : std_logic;
   signal wdata   : std_logic_vector(31 downto 0) := (others => '0');
   signal wstrb   : std_logic_vector(3 downto 0) := "1111";
   signal wvalid  : std_logic := '0';
   signal wready  : std_logic;
   signal bresp   : std_logic_vector(1 downto 0);
   signal bvalid  : std_logic;
   signal bready  : std_logic := '0';
   signal araddr  : std_logic_vector(AW-1 downto 0) := (others => '0');
   signal arvalid : std_logic := '0';
   signal arready : std_logic;
   signal rdata   : std_logic_vector(31 downto 0);
   signal rresp   : std_logic_vector(1 downto 0);
   signal rvalid  : std_logic;
   signal rready  : std_logic := '0';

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

   -- one AXI4-Lite read of word index `idx`, result in `data`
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
      araddr  <= std_logic_vector(to_unsigned(idx*4, AW));
      arvalid <= '1';
      rready  <= '0';
      wait until rising_edge(clk) and arready = '1';
      arvalid <= '0';
      rready  <= '1';
      wait until rising_edge(clk) and rvalid = '1';
      data    := rdata;
      rready  <= '0';
   end procedure;

begin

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
      variable d, dlo, dhi : std_logic_vector(31 downto 0);
   begin
      aresetn <= '0';
      wait for 103 ns;
      wait until rising_edge(clk);
      aresetn <= '1';

      -- let the free-running pipeline produce several settled frames
      wait for 70 us;

      axi_read(0, clk, araddr, arvalid, arready, rdata, rvalid, rready, d);
      report "AXI STATUS = 0x" & to_hex(d) & "  (frame_cnt=" & integer'image(to_integer(unsigned(d(15 downto 0))))
           & " valid=" & std_logic'image(d(16)) & ")";

      report "===== AXI-READ TOP-10 =====";
      for r in 0 to K-1 loop
         axi_read(1 + r,  clk, araddr, arvalid, arready, rdata, rvalid, rready, d);    -- bin
         axi_read(11 + r, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);  -- mag lo
         axi_read(21 + r, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);  -- mag hi
         report "  rank " & integer'image(r) & "  bin=" & integer'image(to_integer(unsigned(d(9 downto 0))))
              & "  magsq=0x" & to_hex(dhi(21 downto 0)) & to_hex(dlo);
      end loop;

      report "===== AXI-READ GRMS =====";
      axi_read(31, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);
      axi_read(32, clk, araddr, arvalid, arready, rdata, rvalid, rready, d);
      axi_read(33, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);
      report "  GRMS_SUM = 0x" & to_hex(dhi(7 downto 0)) & to_hex(d) & to_hex(dlo);
      axi_read(34, clk, araddr, arvalid, arready, rdata, rvalid, rready, dlo);
      axi_read(35, clk, araddr, arvalid, arready, rdata, rvalid, rready, dhi);
      report "  P5Q      = 0x" & to_hex(dhi(17 downto 0)) & to_hex(dlo) & "   (P5 = P5Q / 2^34)";
      report "===== AXI TEST DONE =====";
      finish;
   end process;

   wd : process
   begin
      wait for 300 us;
      report "TIMEOUT" severity failure;
   end process;

end architecture sim;
