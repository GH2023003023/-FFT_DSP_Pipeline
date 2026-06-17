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

-- AXI4-Lite background for newcomers:
--   AXI4-Lite is a simple memory-mapped bus with 5 independent channels (write
--   address, write data, write response, read address, read data). Every
--   channel uses the same VALID/READY handshake: the source asserts VALID when
--   it has data, the destination asserts READY when it can accept it, and the
--   transfer happens on the one clock edge where BOTH are high. Signals named
--   s_axi_* are driven by the PS (master); the *ready outputs are driven by this
--   slave. All channels are synchronous to s_axi_aclk and reset by the
--   active-LOW s_axi_aresetn.
entity fft_axi_lite is
   generic (
      C_S_AXI_DATA_WIDTH : integer := 32;   -- AXI data bus width (one 32-bit word per access)
      C_S_AXI_ADDR_WIDTH : integer := 8     -- 8 address bits -> 256 bytes -> 64 word registers
   );
   port (
      s_axi_aclk    : in  std_logic;        -- bus clock (same clock that runs the pipeline)
      s_axi_aresetn : in  std_logic;        -- active-LOW synchronous reset
      -- write address channel: master presents the target address to write
      s_axi_awaddr  : in  std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
      s_axi_awprot  : in  std_logic_vector(2 downto 0);   -- protection/privilege flags (ignored here)
      s_axi_awvalid : in  std_logic;        -- master: write address is valid
      s_axi_awready : out std_logic;        -- slave : ready to accept the write address
      -- write data channel: master presents the data word to write
      s_axi_wdata   : in  std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
      s_axi_wstrb   : in  std_logic_vector((C_S_AXI_DATA_WIDTH/8)-1 downto 0); -- per-byte write enables (ignored here)
      s_axi_wvalid  : in  std_logic;        -- master: write data is valid
      s_axi_wready  : out std_logic;        -- slave : ready to accept the write data
      -- write response channel: slave reports the outcome of the write
      s_axi_bresp   : out std_logic_vector(1 downto 0);   -- response code ("00" = OKAY)
      s_axi_bvalid  : out std_logic;        -- slave : response is valid
      s_axi_bready  : in  std_logic;        -- master: ready to accept the response
      -- read address channel: master presents the address to read
      s_axi_araddr  : in  std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
      s_axi_arprot  : in  std_logic_vector(2 downto 0);   -- protection/privilege flags (ignored here)
      s_axi_arvalid : in  std_logic;        -- master: read address is valid
      s_axi_arready : out std_logic;        -- slave : ready to accept the read address
      -- read data channel: slave returns the data word
      s_axi_rdata   : out std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
      s_axi_rresp   : out std_logic_vector(1 downto 0);   -- response code ("00" = OKAY)
      s_axi_rvalid  : out std_logic;        -- slave : read data is valid
      s_axi_rready  : in  std_logic         -- master: ready to accept the read data
   );
end entity fft_axi_lite;

architecture rtl of fft_axi_lite is

   -- Pipeline data-width parameters (must match fft_pipeline_top)
   constant N     : integer := 1024;   -- FFT length (samples per frame)
   constant IN_W  : integer := 16;     -- input sample width (bits)
   constant BIN_W : integer := 10;     -- bin-index width (clog2(1024))
   constant MAG_W : integer := 54;     -- magnitude-squared width per peak
   constant ACC_W : integer := 72;     -- GRMS accumulator width
   constant RES_W : integer := 50;     -- P5 result width (Q34 fixed-point)
   constant K     : integer := 10;     -- number of peaks tracked (Top-10)
   constant ADDR_LSB : integer := 2;                       -- 32-bit word addressing
                                                           -- (byte address >> 2 = word index)

   -- pipeline / sequencer
   signal acnt       : unsigned(clog2(N)-1 downto 0) := (others => '0');  -- ROM read address 0..N-1
   signal seq_valid  : std_logic := '0';                  -- "sample valid" strobe into the pipeline
   signal seq_sample : signed(IN_W-1 downto 0);           -- current sample from the input ROM
   signal top10_done : std_logic;                         -- pulses high when a fresh Top-10 is ready
   signal top10_bins : std_logic_vector(K*BIN_W-1 downto 0);  -- 10 bin indices, packed
   signal top10_mags : std_logic_vector(K*MAG_W-1 downto 0);  -- 10 Mag^2 values, packed
   signal grms_sum   : std_logic_vector(ACC_W-1 downto 0);    -- GRMS spectral-power sum
   signal grms_p5    : std_logic_vector(RES_W-1 downto 0);    -- P5 = sqrt(...) result (Q34)
   signal grms_p5_v  : std_logic;                         -- pulses high when GRMS/P5 are ready

   -- result register file (read-only over AXI). The capture process writes the
   -- latest pipeline results here; the AXI read channel returns words from it.
   type regfile_t is array (0 to 63) of std_logic_vector(31 downto 0);
   signal regfile       : regfile_t := (others => (others => '0'));
   signal frame_cnt     : unsigned(15 downto 0) := (others => '0');  -- counts completed frames
   signal results_valid : std_logic := '0';               -- set once the first frame has been captured

   -- AXI4-Lite internal (registered handshake state; *_ready/*_valid/etc.)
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
   --   On real hardware there is no testbench to feed samples, so the input
   --   data lives in an on-chip ROM (the quantized data_5.csv). A counter walks
   --   the ROM 0..N-1 and wraps, replaying the same frame forever with no gaps,
   --   exactly like the testbench streams it. This keeps the pipeline busy so
   --   the result registers always hold a recent, settled frame.
   ---------------------------------------------------------------------------
   u_inrom : entity work.input_rom
      generic map (WIDTH => IN_W, DEPTH => N)
      port map (clk => s_axi_aclk, en => '1', addr => std_logic_vector(acnt), dout => seq_sample);

   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then       -- reset: rewind to start, no valid data yet
            acnt      <= (others => '0');
            seq_valid <= '0';
         else
            if acnt = N-1 then              -- wrap the address back to 0 after the last sample
               acnt <= (others => '0');
            else
               acnt <= acnt + 1;            -- otherwise advance one sample per clock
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
   --   The pipeline's results are wide (a 54-bit Mag^2, a 72-bit GRMS sum, ...)
   --   but AXI reads return only 32 bits at a time. So when a result-ready
   --   strobe pulses, this process slices each wide value into 32-bit words and
   --   stores them in regfile() at the indices defined by the register map. The
   --   PS later reads those words back and reassembles the full values.
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
      variable m54 : std_logic_vector(MAG_W-1 downto 0);   -- one peak's 54-bit Mag^2
      variable bb  : std_logic_vector(BIN_W-1 downto 0);   -- one peak's 10-bit bin index
      variable st  : std_logic_vector(31 downto 0);        -- assembled STATUS word
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then        -- reset clears all stored results
            regfile       <= (others => (others => '0'));
            frame_cnt     <= (others => '0');
            results_valid <= '0';
         else
            if top10_done = '1' then         -- a new Top-10 is ready this cycle: latch it
               for r in 0 to K-1 loop
                  -- unpack rank r from the packed buses...
                  bb  := top10_bins((r+1)*BIN_W-1 downto r*BIN_W);
                  m54 := top10_mags((r+1)*MAG_W-1 downto r*MAG_W);
                  regfile(1 + r)  <= std_logic_vector(resize(unsigned(bb), 32)); -- bin index (idx 1..10)
                  regfile(11 + r) <= m54(31 downto 0);                           -- Mag^2 low 32 bits (idx 11..20)
                  regfile(21 + r) <= std_logic_vector(resize(unsigned(m54(MAG_W-1 downto 32)), 32)); -- Mag^2 high bits (idx 21..30)
               end loop;
               frame_cnt     <= frame_cnt + 1;   -- count this completed frame
               results_valid <= '1';             -- mark results as available
            end if;
            if grms_p5_v = '1' then          -- GRMS/P5 ready this cycle: latch them too
               regfile(31) <= grms_sum(31 downto 0);                              -- GRMS_SUM bits [31:0]
               regfile(32) <= grms_sum(63 downto 32);                            -- GRMS_SUM bits [63:32]
               regfile(33) <= std_logic_vector(resize(unsigned(grms_sum(ACC_W-1 downto 64)), 32)); -- GRMS_SUM bits [71:64]
               regfile(34) <= grms_p5(31 downto 0);                              -- P5 (Q34) bits [31:0]
               regfile(35) <= std_logic_vector(resize(unsigned(grms_p5(RES_W-1 downto 32)), 32));  -- P5 (Q34) bits [49:32]
            end if;
            -- rebuild the STATUS word (reg 0) every cycle from current counters
            st            := (others => '0');
            st(15 downto 0) := std_logic_vector(frame_cnt);  -- [15:0]  frame count
            st(16)          := results_valid;                -- [16]    results-valid flag
            regfile(0)    <= st;
         end if;
      end if;
   end process;

   ---------------------------------------------------------------------------
   -- AXI4-Lite write channel (control reg only; always acknowledges)
   --   The pipeline runs by itself, so writes are not actually needed. This
   --   block still implements a fully compliant write path so the PS never
   --   stalls: it accepts an address+data, optionally updates ctrl_reg (only
   --   word 0 is writable), and returns an OKAY response. aw_en is a one-shot
   --   flag that keeps one transaction in flight at a time.
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then         -- reset: deassert all handshake/response signals
            axi_awready <= '0';
            aw_en       <= '1';
            axi_awaddr  <= (others => '0');
            axi_wready  <= '0';
            axi_bvalid  <= '0';
            axi_bresp   <= "00";
            ctrl_reg    <= (others => '0');
         else
            -- awready: pulse READY for one cycle to latch the write address once
            --          both address and data are valid and no write is in flight
            if axi_awready = '0' and s_axi_awvalid = '1' and s_axi_wvalid = '1' and aw_en = '1' then
               axi_awready <= '1';
               aw_en       <= '0';            -- block new transactions until this one finishes
               axi_awaddr  <= s_axi_awaddr;   -- capture the address for the data phase
            elsif s_axi_bready = '1' and axi_bvalid = '1' then
               aw_en       <= '1';            -- response accepted -> re-arm for the next write
               axi_awready <= '0';
            else
               axi_awready <= '0';
            end if;
            -- wready: pulse READY for one cycle to accept the write data word
            if axi_wready = '0' and s_axi_wvalid = '1' and s_axi_awvalid = '1' and aw_en = '1' then
               axi_wready <= '1';
            else
               axi_wready <= '0';
            end if;
            -- write to control register (only word index 0 is writable; others ignored)
            if axi_wready = '1' and s_axi_wvalid = '1' and axi_awready = '1' and s_axi_awvalid = '1' then
               if to_integer(unsigned(axi_awaddr(C_S_AXI_ADDR_WIDTH-1 downto ADDR_LSB))) = 0 then
                  ctrl_reg <= s_axi_wdata;
               end if;
            end if;
            -- write response: once both address and data are accepted, raise BVALID
            -- with an OKAY code; clear it when the master accepts it (BREADY high)
            if axi_awready = '1' and s_axi_awvalid = '1' and axi_wready = '1' and s_axi_wvalid = '1' and axi_bvalid = '0' then
               axi_bvalid <= '1';
               axi_bresp  <= "00";            -- "00" = OKAY
            elsif s_axi_bready = '1' and axi_bvalid = '1' then
               axi_bvalid <= '0';
            end if;
         end if;
      end if;
   end process;

   ---------------------------------------------------------------------------
   -- AXI4-Lite read channel
   --   This is the path the PS actually uses to fetch results. Step 1: accept a
   --   read address and convert it to a word index (byte address >> 2). Step 2:
   --   present the matching regfile word on RDATA with RVALID; hold it until the
   --   master accepts it (RREADY high), then drop RVALID.
   ---------------------------------------------------------------------------
   process (s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then
         if s_axi_aresetn = '0' then         -- reset: deassert read handshake/data
            axi_arready <= '0';
            axi_araddr  <= (others => '0');
            axi_rvalid  <= '0';
            axi_rresp   <= "00";
            axi_rdata   <= (others => '0');
         else
            -- arready / latch address: pulse READY one cycle and capture the address
            if axi_arready = '0' and s_axi_arvalid = '1' then
               axi_arready <= '1';
               axi_araddr  <= s_axi_araddr;
            else
               axi_arready <= '0';
            end if;
            -- read data + rvalid: look up the addressed word and present it; the
            -- address bits above ADDR_LSB select which regfile entry to return
            if axi_arready = '1' and s_axi_arvalid = '1' and axi_rvalid = '0' then
               axi_rvalid <= '1';
               axi_rresp  <= "00";           -- "00" = OKAY
               axi_rdata  <= regfile(to_integer(unsigned(axi_araddr(C_S_AXI_ADDR_WIDTH-1 downto ADDR_LSB))));
            elsif axi_rvalid = '1' and s_axi_rready = '1' then
               axi_rvalid <= '0';            -- master took the data -> end the transfer
            end if;
         end if;
      end if;
   end process;

   -- drive outputs: connect the internal registered handshake state to the ports
   s_axi_awready <= axi_awready;
   s_axi_wready  <= axi_wready;
   s_axi_bvalid  <= axi_bvalid;
   s_axi_bresp   <= axi_bresp;
   s_axi_arready <= axi_arready;
   s_axi_rvalid  <= axi_rvalid;
   s_axi_rresp   <= axi_rresp;
   s_axi_rdata   <= axi_rdata;

end architecture rtl;
