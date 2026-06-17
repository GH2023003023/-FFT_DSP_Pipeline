--------------------------------------------------------------------------------
-- fft_axi_lite.vhd
--
-- AXI4-Lite slave wrapper that makes the FFT DSP pipeline usable on the Zynq
-- ZedBoard: the PL runs the pipeline self-contained (input samples come from an
-- on-chip ROM = data_5.csv quantized), and the ARM PS reads the results
-- (top-10 bins + magnitudes, GRMS sum, P5) over AXI4-Lite registers.
--
-- This replaces exposing ~800 result bits as device pins (which is impossible).
--
-- Structure:
--   input_rom --(free-running sequencer, gap-free)--> fft_pipeline_top
--   results latched on done strobes --> register file --> AXI4-Lite read mux
--
-- The pipeline runs continuously on the fixed input, so the registers always
-- hold the latest (stable) frame's results; the PS can read them at any time.
--
-- Register map (32-bit words, byte address = index*4):
--   0x00  STATUS    : [15:0]=frame_count, [16]=results_valid
--   0x04..0x28  (idx 1..10)  TOP10_BIN[0..9]      : bin number in [9:0]
--   0x2C..0x50  (idx 11..20) TOP10_MAG_LO[0..9]   : Mag^2 bits [31:0]
--   0x54..0x78  (idx 21..30) TOP10_MAG_HI[0..9]   : Mag^2 bits [53:32]
--   0x7C..0x84  (idx 31..33) GRMS_SUM             : [31:0],[63:32],[71:64]
--   0x88..0x8C  (idx 34..35) P5 (Q34)             : [31:0],[49:32]  (P5 = val/2^34)
--   write to 0x00 -> CONTROL (acknowledged; not required for operation)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.fft_pkg.all;

entity fft_axi_lite is
   generic (
      C_S_AXI_DATA_WIDTH : integer := 32;
      C_S_AXI_ADDR_WIDTH : integer := 8
   );
   port (
      s_axi_aclk    : in  std_logic;
      s_axi_aresetn : in  std_logic;
      -- write address channel
      s_axi_awaddr  : in  std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
      s_axi_awprot  : in  std_logic_vector(2 downto 0);
      s_axi_awvalid : in  std_logic;
      s_axi_awready : out std_logic;
      -- write data channel
      s_axi_wdata   : in  std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
      s_axi_wstrb   : in  std_logic_vector((C_S_AXI_DATA_WIDTH/8)-1 downto 0);
      s_axi_wvalid  : in  std_logic;
      s_axi_wready  : out std_logic;
      -- write response channel
      s_axi_bresp   : out std_logic_vector(1 downto 0);
      s_axi_bvalid  : out std_logic;
      s_axi_bready  : in  std_logic;
      -- read address channel
      s_axi_araddr  : in  std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
      s_axi_arprot  : in  std_logic_vector(2 downto 0);
      s_axi_arvalid : in  std_logic;
      s_axi_arready : out std_logic;
      -- read data channel
      s_axi_rdata   : out std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
      s_axi_rresp   : out std_logic_vector(1 downto 0);
      s_axi_rvalid  : out std_logic;
      s_axi_rready  : in  std_logic
   );
end entity fft_axi_lite;

architecture rtl of fft_axi_lite is

   constant N     : integer := 1024;
   constant IN_W  : integer := 16;
   constant BIN_W : integer := 10;
   constant MAG_W : integer := 54;
   constant ACC_W : integer := 72;
   constant RES_W : integer := 50;
   constant K     : integer := 10;
   constant ADDR_LSB : integer := 2;                       -- 32-bit word addressing

   -- pipeline / sequencer
   signal acnt       : unsigned(clog2(N)-1 downto 0) := (others => '0');
   signal seq_valid  : std_logic := '0';
   signal seq_sample : signed(IN_W-1 downto 0);
   signal top10_done : std_logic;
   signal top10_bins : std_logic_vector(K*BIN_W-1 downto 0);
   signal top10_mags : std_logic_vector(K*MAG_W-1 downto 0);
   signal grms_sum   : std_logic_vector(ACC_W-1 downto 0);
   signal grms_p5    : std_logic_vector(RES_W-1 downto 0);
   signal grms_p5_v  : std_logic;

   -- result register file (read-only over AXI)
   type regfile_t is array (0 to 63) of std_logic_vector(31 downto 0);
   signal regfile       : regfile_t := (others => (others => '0'));
   signal frame_cnt     : unsigned(15 downto 0) := (others => '0');
   signal results_valid : std_logic := '0';

   -- AXI4-Lite internal
   signal axi_awready : std_logic := '0';
   signal axi_wready  : std_logic := '0';
   signal axi_awaddr  : std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0) := (others => '0');
   signal axi_bvalid  : std_logic := '0';
   signal axi_bresp   : std_logic_vector(1 downto 0) := "00";
   signal axi_arready : std_logic := '0';
   signal axi_araddr  : std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0) := (others => '0');
   signal axi_rvalid  : std_logic := '0';
   signal axi_rresp   : std_logic_vector(1 downto 0) := "00";
   signal axi_rdata   : std_logic_vector(31 downto 0) := (others => '0');
   signal aw_en       : std_logic := '1';
   signal ctrl_reg    : std_logic_vector(31 downto 0) := (others => '0');

begin

   ---------------------------------------------------------------------------
   -- Input ROM + gap-free sequencer (free-running)
   ---------------------------------------------------------------------------
   u_inrom : entity work.input_rom
      generic map (WIDTH => IN_W, DEPTH => N)
      port map (clk => s_axi_aclk, en => '1', addr => std_logic_vector(acnt), dout => seq_sample);

   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then
            acnt      <= (others => '0');
            seq_valid <= '0';
         else
            if acnt = N-1 then
               acnt <= (others => '0');
            else
               acnt <= acnt + 1;
            end if;
            seq_valid <= '1';     -- valid from the first ROM output onward
         end if;
      end if;
   end process;

   ---------------------------------------------------------------------------
   -- The pipeline
   ---------------------------------------------------------------------------
   u_pipe : entity work.fft_pipeline_top
      port map (
         clk        => s_axi_aclk,
         rst_n      => s_axi_aresetn,
         valid_i    => seq_valid,
         sample_i   => seq_sample,
         top10_done => top10_done,
         top10_bins => top10_bins,
         top10_mags => top10_mags,
         grms_sum   => grms_sum,
         grms_sum_v => open,
         grms_rad   => open,
         grms_p5    => grms_p5,
         grms_p5_v  => grms_p5_v
      );

   ---------------------------------------------------------------------------
   -- Capture results into the register file
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
      variable m54 : std_logic_vector(MAG_W-1 downto 0);
      variable bb  : std_logic_vector(BIN_W-1 downto 0);
      variable st  : std_logic_vector(31 downto 0);
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then
            regfile       <= (others => (others => '0'));
            frame_cnt     <= (others => '0');
            results_valid <= '0';
         else
            if top10_done = '1' then
               for r in 0 to K-1 loop
                  bb  := top10_bins((r+1)*BIN_W-1 downto r*BIN_W);
                  m54 := top10_mags((r+1)*MAG_W-1 downto r*MAG_W);
                  regfile(1 + r)  <= std_logic_vector(resize(unsigned(bb), 32));
                  regfile(11 + r) <= m54(31 downto 0);
                  regfile(21 + r) <= std_logic_vector(resize(unsigned(m54(MAG_W-1 downto 32)), 32));
               end loop;
               frame_cnt     <= frame_cnt + 1;
               results_valid <= '1';
            end if;
            if grms_p5_v = '1' then
               regfile(31) <= grms_sum(31 downto 0);
               regfile(32) <= grms_sum(63 downto 32);
               regfile(33) <= std_logic_vector(resize(unsigned(grms_sum(ACC_W-1 downto 64)), 32));
               regfile(34) <= grms_p5(31 downto 0);
               regfile(35) <= std_logic_vector(resize(unsigned(grms_p5(RES_W-1 downto 32)), 32));
            end if;
            st            := (others => '0');
            st(15 downto 0) := std_logic_vector(frame_cnt);
            st(16)          := results_valid;
            regfile(0)    <= st;
         end if;
      end if;
   end process;

   ---------------------------------------------------------------------------
   -- AXI4-Lite write channel (control reg only; always acknowledges)
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then
            axi_awready <= '0';
            aw_en       <= '1';
            axi_awaddr  <= (others => '0');
            axi_wready  <= '0';
            axi_bvalid  <= '0';
            axi_bresp   <= "00";
            ctrl_reg    <= (others => '0');
         else
            -- awready
            if axi_awready = '0' and s_axi_awvalid = '1' and s_axi_wvalid = '1' and aw_en = '1' then
               axi_awready <= '1';
               aw_en       <= '0';
               axi_awaddr  <= s_axi_awaddr;
            elsif s_axi_bready = '1' and axi_bvalid = '1' then
               aw_en       <= '1';
               axi_awready <= '0';
            else
               axi_awready <= '0';
            end if;
            -- wready
            if axi_wready = '0' and s_axi_wvalid = '1' and s_axi_awvalid = '1' and aw_en = '1' then
               axi_wready <= '1';
            else
               axi_wready <= '0';
            end if;
            -- write to control register
            if axi_wready = '1' and s_axi_wvalid = '1' and axi_awready = '1' and s_axi_awvalid = '1' then
               if to_integer(unsigned(axi_awaddr(C_S_AXI_ADDR_WIDTH-1 downto ADDR_LSB))) = 0 then
                  ctrl_reg <= s_axi_wdata;
               end if;
            end if;
            -- write response
            if axi_awready = '1' and s_axi_awvalid = '1' and axi_wready = '1' and s_axi_wvalid = '1' and axi_bvalid = '0' then
               axi_bvalid <= '1';
               axi_bresp  <= "00";
            elsif s_axi_bready = '1' and axi_bvalid = '1' then
               axi_bvalid <= '0';
            end if;
         end if;
      end if;
   end process;

   ---------------------------------------------------------------------------
   -- AXI4-Lite read channel
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then
            axi_arready <= '0';
            axi_araddr  <= (others => '0');
            axi_rvalid  <= '0';
            axi_rresp   <= "00";
            axi_rdata   <= (others => '0');
         else
            -- arready / latch address
            if axi_arready = '0' and s_axi_arvalid = '1' then
               axi_arready <= '1';
               axi_araddr  <= s_axi_araddr;
            else
               axi_arready <= '0';
            end if;
            -- read data + rvalid
            if axi_arready = '1' and s_axi_arvalid = '1' and axi_rvalid = '0' then
               axi_rvalid <= '1';
               axi_rresp  <= "00";
               axi_rdata  <= regfile(to_integer(unsigned(axi_araddr(C_S_AXI_ADDR_WIDTH-1 downto ADDR_LSB))));
            elsif axi_rvalid = '1' and s_axi_rready = '1' then
               axi_rvalid <= '0';
            end if;
         end if;
      end if;
   end process;

   -- drive outputs
   s_axi_awready <= axi_awready;
   s_axi_wready  <= axi_wready;
   s_axi_bvalid  <= axi_bvalid;
   s_axi_bresp   <= axi_bresp;
   s_axi_arready <= axi_arready;
   s_axi_rvalid  <= axi_rvalid;
   s_axi_rresp   <= axi_rresp;
   s_axi_rdata   <= axi_rdata;

end architecture rtl;
