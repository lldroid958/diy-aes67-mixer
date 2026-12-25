// -----------------------------------------------------------------------------
// pcie_xdma_shim — GAP-11 XDMA AXI4-Lite BAR0 v1.0 + AXI-Stream C2H/H2C shim.
//                  Bridges Xilinx XDMA IP to fpga/rtl/pcie_insert_wrapper.sv.
//
// Spec     : eco/ECO-004-pcie-bar0-register-map.md (frozen BAR0 v1.0, 0x00..0x38,
//            FRAME_MAGIC = 16'hA601), docs/14 §4.4, params/fpga_and_latency.yaml.
//
// Design rules:
//   - Pure synthesizable SystemVerilog-2012, synchronous active-high reset.
//   - No vendor primitives, no latches, no initial blocks.
//   - Audio-domain backpressure safety: dma_tx_ready == ~rst unconditionally so
//     neither CTRL.ENABLE == 0 nor C2H stalls can backpressure pcie_insert_wrapper.
//   - AXI4-Lite: supports AW and W arriving together or in either order; returns
//     SLVERR (2'b10) on RO/unmapped/misaligned writes and unmapped/misaligned reads.
//   - AXI-Stream C2H: Word 0 = {16'hA601, blk_seq[15:0]} (tlast=0); Words 1..NW =
//     channel-major (ch*B + smp) 24-in-32 words; tlast=1 strictly on word NW.
//   - AXI-Stream H2C: validates header magic 16'hA601 and packet length (NW);
//     flushes bad/oversized packets cleanly and increments saturating h2c_err_cnt.
//   - Synthesis resource/timing: PENDING (AGENTS.md §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module pcie_xdma_shim #(
    parameter int unsigned N_CH        = 32,
    parameter int unsigned B           = 8,
    parameter int unsigned L           = 20,
    parameter int unsigned RING_SLOTS  = 16,
    parameter int unsigned RX_SEQ_BITS = 16,
    parameter int unsigned AXIL_ADDR_W = 8
) (
    input  wire  logic                           clk,
    input  wire  logic                           rst,

    // AXI4-Lite slave (BAR0 MMIO v1.0, 256-byte aperture 0x00..0xFF)
    input  wire  logic [AXIL_ADDR_W-1:0]         s_axil_awaddr,
    input  wire  logic                           s_axil_awvalid,
    output wire  logic                           s_axil_awready,
    input  wire  logic [31:0]                    s_axil_wdata,
    input  wire  logic [3:0]                     s_axil_wstrb,
    input  wire  logic                           s_axil_wvalid,
    output wire  logic                           s_axil_wready,
    output logic [1:0]                           s_axil_bresp,
    output logic                                 s_axil_bvalid,
    input  wire  logic                           s_axil_bready,
    input  wire  logic [AXIL_ADDR_W-1:0]         s_axil_araddr,
    input  wire  logic                           s_axil_arvalid,
    output wire  logic                           s_axil_arready,
    output logic [31:0]                          s_axil_rdata,
    output logic [1:0]                           s_axil_rresp,
    output logic                                 s_axil_rvalid,
    input  wire  logic                           s_axil_rready,

    // XDMA C2H AXI-Stream master (FPGA -> Host)
    output logic [31:0]                          m_axis_c2h_tdata,
    output logic                                 m_axis_c2h_tvalid,
    input  wire  logic                           m_axis_c2h_tready,
    output logic                                 m_axis_c2h_tlast,

    // XDMA H2C AXI-Stream slave (Host -> FPGA)
    input  wire  logic [31:0]                    s_axis_h2c_tdata,
    input  wire  logic                           s_axis_h2c_tvalid,
    output wire  logic                           s_axis_h2c_tready,
    input  wire  logic                           s_axis_h2c_tlast,

    // pcie_insert_wrapper DMA TX interface (fabric -> shim)
    input  wire  logic [N_CH*32-1:0]             dma_tx_data,
    input  wire  logic [((B>1)?$clog2(B):1)-1:0] dma_tx_smp,
    input  wire  logic [RX_SEQ_BITS-1:0]         dma_tx_blk,
    input  wire  logic                           dma_tx_last,
    input  wire  logic                           dma_tx_valid,
    output wire  logic                           dma_tx_ready,

    // pcie_insert_wrapper DMA RX interface (shim -> fabric)
    output logic [31:0]                          dma_rx_data,
    output logic                                 dma_rx_sat,
    output logic [RX_SEQ_BITS-1:0]               dma_rx_seq,
    output logic                                 dma_rx_last,
    output logic                                 dma_rx_valid,
    input  wire  logic                           dma_rx_ready,

    // pcie_insert_wrapper watchdog & discard telemetry
    input  wire  logic [1:0]                     wd_state,
    input  wire  logic [31:0]                    wd_a_q,
    input  wire  logic                           miss_pulse,
    input  wire  logic                           recov_pulse,
    input  wire  logic                           dma_rx_discard,

    // Host / XDMA control outputs
    output logic                                 ctrl_enable,
    output logic [63:0]                          tx_ring_base,
    output logic [63:0]                          rx_ring_base,
    output logic                                 doorbell_pulse,
    output logic [15:0]                          doorbell_seq
);

  // ---- frozen ECO-004 constants ---------------------------------------------
  localparam logic [31:0] ABI_VERSION = 32'h4136_0100;
  localparam logic [15:0] FRAME_MAGIC = 16'hA601;
  localparam logic [31:0] GEOMETRY_VAL = {8'(L), 8'(RING_SLOTS), 8'(B), 8'(N_CH)};

  localparam logic [1:0] AXIL_OKAY   = 2'b00;
  localparam logic [1:0] AXIL_SLVERR = 2'b10;

  localparam logic [7:0] ADDR_CTRL            = 8'h00;
  localparam logic [7:0] ADDR_TX_RING_BASE_LO = 8'h04;
  localparam logic [7:0] ADDR_TX_RING_BASE_HI = 8'h08;
  localparam logic [7:0] ADDR_RX_RING_BASE_LO = 8'h0C;
  localparam logic [7:0] ADDR_RX_RING_BASE_HI = 8'h10;
  localparam logic [7:0] ADDR_DOORBELL        = 8'h14;
  localparam logic [7:0] ADDR_WD_STATUS       = 8'h18;
  localparam logic [7:0] ADDR_MISS_CNT        = 8'h1C;
  localparam logic [7:0] ADDR_RECOV_CNT       = 8'h20;
  localparam logic [7:0] ADDR_DISCARD_CNT     = 8'h24;
  localparam logic [7:0] ADDR_WD_FADE_Q       = 8'h28;
  localparam logic [7:0] ADDR_TX_SEQ_LAST     = 8'h2C;
  localparam logic [7:0] ADDR_GEOMETRY        = 8'h30;
  localparam logic [7:0] ADDR_ABI_VERSION     = 8'h34;
  localparam logic [7:0] ADDR_SHIM_ERR_CNT    = 8'h38;

  localparam int unsigned NW  = N_CH * B;
  localparam int unsigned RXW = (NW > 1) ? $clog2(NW) : 1;
  localparam logic [RXW-1:0] NW_LAST = RXW'(NW - 1);

  localparam logic [1:0] RX_HDR   = 2'd0;
  localparam logic [1:0] RX_PAY   = 2'd1;
  localparam logic [1:0] RX_FLUSH = 2'd2;

  // ---- elaboration guards ---------------------------------------------------
  if (N_CH < 1 || N_CH > 255 || B < 2 || B > 255 || L < B || L > 255
      || RING_SLOTS < 4 || RING_SLOTS > 255 || RX_SEQ_BITS != 16 || AXIL_ADDR_W < 8)
  begin : g_param_violation
    pcie_xdma_shim_invalid_parameters u_bad();
  end

  // ---- byte-enable helper ---------------------------------------------------
  function automatic logic [31:0] apply_wstrb(
      input logic [31:0] old_val,
      input logic [31:0] new_val,
      input logic [3:0]  strb
  );
    logic [31:0] res;
    begin
      res = old_val;
      if (strb[0]) res[7:0]   = new_val[7:0];
      if (strb[1]) res[15:8]  = new_val[15:8];
      if (strb[2]) res[23:16] = new_val[23:16];
      if (strb[3]) res[31:24] = new_val[31:24];
      apply_wstrb = res;
    end
  endfunction

  // ---- AXI4-Lite write & read capture state ---------------------------------
  logic                   aw_captured;
  logic [AXIL_ADDR_W-1:0] awaddr_lat;
  logic                   w_captured;
  logic [31:0]            wdata_lat;
  logic [3:0]             wstrb_lat;

  logic [31:0] doorbell_reg;
  logic [31:0] miss_cnt;
  logic [31:0] recov_cnt;
  logic [31:0] discard_cnt;
  logic [15:0] c2h_drop_cnt;
  logic [15:0] h2c_err_cnt;
  logic [15:0] tx_seq_last;
  logic        tx_seen;

  logic aw_fire, w_fire, ar_fire, axil_wr_exec;
  assign s_axil_awready = (~rst) & (~aw_captured) & (~s_axil_bvalid);
  assign s_axil_wready  = (~rst) & (~w_captured)  & (~s_axil_bvalid);
  assign s_axil_arready = (~rst) & (~s_axil_rvalid);

  assign aw_fire      = s_axil_awvalid & s_axil_awready;
  assign w_fire       = s_axil_wvalid  & s_axil_wready;
  assign ar_fire      = s_axil_arvalid & s_axil_arready;
  assign axil_wr_exec = (~rst) & (~s_axil_bvalid) & (aw_captured | aw_fire) & (w_captured | w_fire);

  logic [AXIL_ADDR_W-1:0] wr_addr_eff;
  logic [31:0]            wr_data_eff;
  logic [3:0]             wr_strb_eff;
  assign wr_addr_eff = aw_captured ? awaddr_lat : s_axil_awaddr;
  assign wr_data_eff = w_captured  ? wdata_lat  : s_axil_wdata;
  assign wr_strb_eff = w_captured  ? wstrb_lat  : s_axil_wstrb;

  logic [31:0] wr_addr32, rd_addr32;
  assign wr_addr32 = {{(32-AXIL_ADDR_W){1'b0}}, wr_addr_eff};
  assign rd_addr32 = {{(32-AXIL_ADDR_W){1'b0}}, s_axil_araddr};

  logic wr_aligned, wr_is_rw, wr_in_range;
  assign wr_aligned  = (wr_addr_eff[1:0] == 2'b00);
  assign wr_in_range = (wr_addr32 <= {24'd0, ADDR_SHIM_ERR_CNT});
  assign wr_is_rw    = wr_aligned && (wr_addr32 <= {24'd0, ADDR_DOORBELL});

  logic clr_counters_hit;
  assign clr_counters_hit = axil_wr_exec && wr_aligned
                         && (wr_addr32 == {24'd0, ADDR_CTRL})
                         && wr_strb_eff[0] && wr_data_eff[1];

  // ---- AXI4-Lite read mux ---------------------------------------------------
  logic [31:0] rd_data_mux;
  logic [1:0]  rd_resp_mux;
  always_comb begin
    rd_data_mux = 32'd0;
    rd_resp_mux = AXIL_OKAY;
    if (s_axil_araddr[1:0] != 2'b00 || rd_addr32 > {24'd0, ADDR_SHIM_ERR_CNT}) begin
      rd_data_mux = 32'd0;
      rd_resp_mux = AXIL_SLVERR;
    end else begin
      case (rd_addr32[7:0])
        ADDR_CTRL:            rd_data_mux = {31'd0, ctrl_enable};
        ADDR_TX_RING_BASE_LO: rd_data_mux = tx_ring_base[31:0];
        ADDR_TX_RING_BASE_HI: rd_data_mux = tx_ring_base[63:32];
        ADDR_RX_RING_BASE_LO: rd_data_mux = rx_ring_base[31:0];
        ADDR_RX_RING_BASE_HI: rd_data_mux = rx_ring_base[63:32];
        ADDR_DOORBELL:        rd_data_mux = doorbell_reg;
        ADDR_WD_STATUS:       rd_data_mux = {30'd0, wd_state};
        ADDR_MISS_CNT:        rd_data_mux = miss_cnt;
        ADDR_RECOV_CNT:       rd_data_mux = recov_cnt;
        ADDR_DISCARD_CNT:     rd_data_mux = discard_cnt;
        ADDR_WD_FADE_Q:       rd_data_mux = wd_a_q;
        ADDR_TX_SEQ_LAST:     rd_data_mux = {tx_seen, 15'd0, tx_seq_last};
        ADDR_GEOMETRY:        rd_data_mux = GEOMETRY_VAL;
        ADDR_ABI_VERSION:     rd_data_mux = ABI_VERSION;
        ADDR_SHIM_ERR_CNT:    rd_data_mux = {c2h_drop_cnt, h2c_err_cnt};
        default: begin
          rd_data_mux = 32'd0;
          rd_resp_mux = AXIL_SLVERR;
        end
      endcase
    end
  end

  // ---- C2H TX ping-pong transpose buffer & AXI-Stream master ----------------
  assign dma_tx_ready = ~rst;

  logic [31:0]      tx_mem [0:1][0:NW-1];
  logic             wr_bank;
  logic             rd_bank;
  logic             tx_active;
  logic [15:0]      tx_blk_latched;
  logic [RXW-1:0]   tx_word_idx;

  logic tx_in_fire, c2h_fire;
  assign tx_in_fire = dma_tx_valid & dma_tx_ready;
  assign c2h_fire   = m_axis_c2h_tvalid & m_axis_c2h_tready;

  logic c2h_drop_evt;
  assign c2h_drop_evt = tx_in_fire && ctrl_enable && dma_tx_last && tx_active;

  // ---- H2C RX deframer FSM --------------------------------------------------
  logic [1:0]     rx_st;
  logic [RXW-1:0] rx_wc;
  logic [15:0]    rx_seq_lat;

  logic h2c_fire, rx_out_fire;
  assign s_axis_h2c_tready = (~rst) & ((~ctrl_enable) | (rx_st != RX_PAY) | (~dma_rx_valid) | dma_rx_ready);
  assign h2c_fire          = s_axis_h2c_tvalid & s_axis_h2c_tready;
  assign rx_out_fire       = dma_rx_valid & dma_rx_ready;

  logic h2c_err_evt;
  always_comb begin
    h2c_err_evt = 1'b0;
    if (h2c_fire && ctrl_enable) begin
      case (rx_st)
        RX_HDR: begin
          if ((s_axis_h2c_tdata[31:16] != FRAME_MAGIC) || s_axis_h2c_tlast)
            h2c_err_evt = 1'b1;
        end
        RX_PAY: begin
          if ((rx_wc == NW_LAST) && (!s_axis_h2c_tlast))
            h2c_err_evt = 1'b1;
          else if ((rx_wc != NW_LAST) && s_axis_h2c_tlast)
            h2c_err_evt = 1'b1;
        end
        default: h2c_err_evt = 1'b0;
      endcase
    end
  end

  // ---- Sequential logic: AXI4-Lite registers + saturating counters ----------
  logic [31:0] doorbell_next;
  assign doorbell_next = apply_wstrb(doorbell_reg, wr_data_eff, wr_strb_eff);

  always_ff @(posedge clk) begin
    if (rst) begin
      aw_captured    <= 1'b0;
      awaddr_lat     <= '0;
      w_captured     <= 1'b0;
      wdata_lat      <= '0;
      wstrb_lat      <= '0;
      s_axil_bvalid  <= 1'b0;
      s_axil_bresp   <= AXIL_OKAY;
      s_axil_rvalid  <= 1'b0;
      s_axil_rdata   <= '0;
      s_axil_rresp   <= AXIL_OKAY;
      ctrl_enable    <= 1'b0;
      tx_ring_base   <= '0;
      rx_ring_base   <= '0;
      doorbell_reg   <= '0;
      doorbell_pulse <= 1'b0;
      doorbell_seq   <= '0;
      miss_cnt       <= '0;
      recov_cnt      <= '0;
      discard_cnt    <= '0;
      c2h_drop_cnt   <= '0;
      h2c_err_cnt    <= '0;
    end else begin
      doorbell_pulse <= 1'b0;

      // Capture AW / W if arriving in separate cycles
      if (aw_fire && !axil_wr_exec) begin
        aw_captured <= 1'b1;
        awaddr_lat  <= s_axil_awaddr;
      end
      if (w_fire && !axil_wr_exec) begin
        w_captured <= 1'b1;
        wdata_lat  <= s_axil_wdata;
        wstrb_lat  <= s_axil_wstrb;
      end

      // Clear write response on handshake
      if (s_axil_bvalid && s_axil_bready) begin
        s_axil_bvalid <= 1'b0;
        s_axil_bresp  <= AXIL_OKAY;
      end

      // Execute write transaction
      if (axil_wr_exec) begin
        aw_captured   <= 1'b0;
        w_captured    <= 1'b0;
        s_axil_bvalid <= 1'b1;
        if (wr_is_rw && wr_in_range) begin
          s_axil_bresp <= AXIL_OKAY;
          case (wr_addr32[7:0])
            ADDR_CTRL: begin
              if (wr_strb_eff[0]) ctrl_enable <= wr_data_eff[0];
            end
            ADDR_TX_RING_BASE_LO: tx_ring_base[31:0]  <= apply_wstrb(tx_ring_base[31:0],  wr_data_eff, wr_strb_eff);
            ADDR_TX_RING_BASE_HI: tx_ring_base[63:32] <= apply_wstrb(tx_ring_base[63:32], wr_data_eff, wr_strb_eff);
            ADDR_RX_RING_BASE_LO: rx_ring_base[31:0]  <= apply_wstrb(rx_ring_base[31:0],  wr_data_eff, wr_strb_eff);
            ADDR_RX_RING_BASE_HI: rx_ring_base[63:32] <= apply_wstrb(rx_ring_base[63:32], wr_data_eff, wr_strb_eff);
            ADDR_DOORBELL: begin
              doorbell_reg <= doorbell_next;
              if (wr_strb_eff != 4'b0000) begin
                doorbell_pulse <= 1'b1;
                doorbell_seq   <= doorbell_next[15:0];
              end
            end
            default: ;
          endcase
        end else begin
          s_axil_bresp <= AXIL_SLVERR;
        end
      end

      // Read channel
      if (s_axil_rvalid && s_axil_rready) begin
        s_axil_rvalid <= 1'b0;
      end
      if (ar_fire) begin
        s_axil_rvalid <= 1'b1;
        s_axil_rdata  <= rd_data_mux;
        s_axil_rresp  <= rd_resp_mux;
      end

      // Saturating telemetry & shim error counters (CLR_COUNTERS has priority)
      if (clr_counters_hit) begin
        miss_cnt     <= '0;
        recov_cnt    <= '0;
        discard_cnt  <= '0;
        c2h_drop_cnt <= '0;
        h2c_err_cnt  <= '0;
      end else begin
        if (miss_pulse && (miss_cnt != 32'hFFFF_FFFF))
          miss_cnt <= miss_cnt + 32'd1;
        if (recov_pulse && (recov_cnt != 32'hFFFF_FFFF))
          recov_cnt <= recov_cnt + 32'd1;
        if (dma_rx_discard && (discard_cnt != 32'hFFFF_FFFF))
          discard_cnt <= discard_cnt + 32'd1;
        if (c2h_drop_evt && (c2h_drop_cnt != 16'hFFFF))
          c2h_drop_cnt <= c2h_drop_cnt + 16'd1;
        if (h2c_err_evt && (h2c_err_cnt != 16'hFFFF))
          h2c_err_cnt <= h2c_err_cnt + 16'd1;
      end
    end
  end

  // ---- Sequential logic: C2H TX transpose buffer & AXI-Stream master --------
  always_ff @(posedge clk) begin
    if (rst) begin
      wr_bank           <= 1'b0;
      rd_bank           <= 1'b0;
      tx_active         <= 1'b0;
      tx_blk_latched    <= '0;
      tx_word_idx       <= '0;
      tx_seq_last       <= '0;
      tx_seen           <= 1'b0;
      m_axis_c2h_tdata  <= '0;
      m_axis_c2h_tvalid <= 1'b0;
      m_axis_c2h_tlast  <= 1'b0;
      for (int bk = 0; bk < 2; bk++)
        for (int idx = 0; idx < NW; idx++)
          tx_mem[bk][idx] <= '0;
    end else begin
      if (clr_counters_hit) begin
        tx_seq_last <= '0;
        tx_seen     <= 1'b0;
      end

      // Write incoming audio sample beat into current write bank (channel-major)
      if (tx_in_fire && ctrl_enable) begin
        for (int ch = 0; ch < N_CH; ch++) begin
          tx_mem[wr_bank][ch * B + 32'(dma_tx_smp)] <= dma_tx_data[ch * 32 +: 32];
        end
        if (dma_tx_last && !tx_active) begin
          tx_active         <= 1'b1;
          rd_bank           <= wr_bank;
          wr_bank           <= ~wr_bank;
          tx_blk_latched    <= dma_tx_blk;
          tx_word_idx       <= '0;
          m_axis_c2h_tdata  <= {FRAME_MAGIC, dma_tx_blk};
          m_axis_c2h_tvalid <= 1'b1;
          m_axis_c2h_tlast  <= 1'b0;
        end
      end

      // Advance C2H AXI-Stream output (stays stable even if ctrl_enable drops)
      if (c2h_fire) begin
        if (m_axis_c2h_tlast) begin
          m_axis_c2h_tvalid <= 1'b0;
          m_axis_c2h_tlast  <= 1'b0;
          tx_active         <= 1'b0;
          if (!clr_counters_hit) begin
            tx_seq_last <= tx_blk_latched;
            tx_seen     <= 1'b1;
          end
        end else begin
          m_axis_c2h_tdata <= tx_mem[rd_bank][tx_word_idx];
          m_axis_c2h_tlast <= (tx_word_idx == NW_LAST);
          if (tx_word_idx != NW_LAST)
            tx_word_idx <= tx_word_idx + 1'b1;
        end
      end
    end
  end

  // ---- Sequential logic: H2C RX deframer ------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      rx_st        <= RX_HDR;
      rx_wc        <= '0;
      rx_seq_lat   <= '0;
      dma_rx_data  <= '0;
      dma_rx_sat   <= 1'b0;
      dma_rx_seq   <= '0;
      dma_rx_last  <= 1'b0;
      dma_rx_valid <= 1'b0;
    end else begin
      if (rx_out_fire) begin
        dma_rx_valid <= 1'b0;
        dma_rx_last  <= 1'b0;
      end

      if (!ctrl_enable) begin
        rx_st <= RX_HDR;
        rx_wc <= '0;
      end else if (h2c_fire) begin
        case (rx_st)
          RX_HDR: begin
            if ((s_axis_h2c_tdata[31:16] == FRAME_MAGIC) && (!s_axis_h2c_tlast)) begin
              rx_seq_lat <= s_axis_h2c_tdata[15:0];
              rx_wc      <= '0;
              rx_st      <= RX_PAY;
            end else if (!s_axis_h2c_tlast) begin
              rx_st <= RX_FLUSH;
            end
          end

          RX_PAY: begin
            dma_rx_valid <= 1'b1;
            dma_rx_data  <= {s_axis_h2c_tdata[31:8], 8'd0};
            dma_rx_sat   <= s_axis_h2c_tdata[0];
            dma_rx_seq   <= rx_seq_lat;
            dma_rx_last  <= (rx_wc == NW_LAST);
            if (rx_wc == NW_LAST) begin
              rx_wc <= '0;
              rx_st <= s_axis_h2c_tlast ? RX_HDR : RX_FLUSH;
            end else if (s_axis_h2c_tlast) begin
              rx_wc <= '0;
              rx_st <= RX_HDR;
            end else begin
              rx_wc <= rx_wc + 1'b1;
            end
          end

          RX_FLUSH: begin
            if (s_axis_h2c_tlast)
              rx_st <= RX_HDR;
          end

          default: rx_st <= RX_HDR;
        endcase
      end
    end
  end

`ifdef PCIE_XDMA_SHIM_PROPERTIES
  pcie_xdma_shim_props #(
    .N_CH(N_CH),
    .B(B),
    .L(L),
    .RING_SLOTS(RING_SLOTS),
    .RX_SEQ_BITS(RX_SEQ_BITS),
    .AXIL_ADDR_W(AXIL_ADDR_W),
    .NW(NW),
    .RXW(RXW)
  ) u_props (
    .clk(clk), .rst(rst),
    .s_axil_awaddr(s_axil_awaddr), .s_axil_awvalid(s_axil_awvalid), .s_axil_awready(s_axil_awready),
    .s_axil_wdata(s_axil_wdata), .s_axil_wstrb(s_axil_wstrb), .s_axil_wvalid(s_axil_wvalid), .s_axil_wready(s_axil_wready),
    .s_axil_bresp(s_axil_bresp), .s_axil_bvalid(s_axil_bvalid), .s_axil_bready(s_axil_bready),
    .s_axil_araddr(s_axil_araddr), .s_axil_arvalid(s_axil_arvalid), .s_axil_arready(s_axil_arready),
    .s_axil_rdata(s_axil_rdata), .s_axil_rresp(s_axil_rresp), .s_axil_rvalid(s_axil_rvalid), .s_axil_rready(s_axil_rready),
    .m_axis_c2h_tdata(m_axis_c2h_tdata), .m_axis_c2h_tvalid(m_axis_c2h_tvalid),
    .m_axis_c2h_tready(m_axis_c2h_tready), .m_axis_c2h_tlast(m_axis_c2h_tlast),
    .s_axis_h2c_tdata(s_axis_h2c_tdata), .s_axis_h2c_tvalid(s_axis_h2c_tvalid),
    .s_axis_h2c_tready(s_axis_h2c_tready), .s_axis_h2c_tlast(s_axis_h2c_tlast),
    .dma_tx_ready(dma_tx_ready), .dma_tx_valid(dma_tx_valid), .dma_tx_last(dma_tx_last), .dma_tx_blk(dma_tx_blk),
    .dma_rx_data(dma_rx_data), .dma_rx_sat(dma_rx_sat), .dma_rx_seq(dma_rx_seq),
    .dma_rx_last(dma_rx_last), .dma_rx_valid(dma_rx_valid), .dma_rx_ready(dma_rx_ready),
    .ctrl_enable(ctrl_enable), .tx_ring_base(tx_ring_base), .rx_ring_base(rx_ring_base),
    .doorbell_pulse(doorbell_pulse), .doorbell_seq(doorbell_seq),
    .tx_active(tx_active), .tx_word_idx(tx_word_idx), .tx_seen(tx_seen), .tx_seq_last(tx_seq_last),
    .rx_st(rx_st), .rx_wc(rx_wc),
    .miss_cnt(miss_cnt), .recov_cnt(recov_cnt), .discard_cnt(discard_cnt),
    .c2h_drop_cnt(c2h_drop_cnt), .h2c_err_cnt(h2c_err_cnt),
    .clr_counters_hit(clr_counters_hit),
    .axil_wr_exec(axil_wr_exec), .wr_is_rw(wr_is_rw), .wr_in_range(wr_in_range),
    .c2h_drop_evt(c2h_drop_evt), .h2c_err_evt(h2c_err_evt)
  );
`endif
endmodule

`default_nettype wire
