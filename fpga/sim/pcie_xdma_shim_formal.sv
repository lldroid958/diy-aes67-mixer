// -----------------------------------------------------------------------------
// pcie_xdma_shim_formal — Formal wrapper + property checker for pcie_xdma_shim
//                         (GAP-11 / ECO-004).
// -----------------------------------------------------------------------------
`default_nettype none

module pcie_xdma_shim_formal (
    input  wire  logic        clk,
    input  wire  logic        rst,
    input  wire  logic [7:0]  s_axil_awaddr,
    input  wire  logic        s_axil_awvalid,
    input  wire  logic [31:0] s_axil_wdata,
    input  wire  logic [3:0]  s_axil_wstrb,
    input  wire  logic        s_axil_wvalid,
    input  wire  logic        s_axil_bready,
    input  wire  logic [7:0]  s_axil_araddr,
    input  wire  logic        s_axil_arvalid,
    input  wire  logic        s_axil_rready,
    input  wire  logic        m_axis_c2h_tready,
    input  wire  logic [31:0] s_axis_h2c_tdata,
    input  wire  logic        s_axis_h2c_tvalid,
    input  wire  logic        s_axis_h2c_tlast,
    input  wire  logic [63:0] dma_tx_data,
    input  wire  logic [0:0]  dma_tx_smp,
    input  wire  logic [15:0] dma_tx_blk,
    input  wire  logic        dma_tx_last,
    input  wire  logic        dma_tx_valid,
    input  wire  logic        dma_rx_ready,
    input  wire  logic [1:0]  wd_state,
    input  wire  logic [31:0] wd_a_q,
    input  wire  logic        miss_pulse,
    input  wire  logic        recov_pulse,
    input  wire  logic        dma_rx_discard
);
  localparam int unsigned N_CH = 2;
  localparam int unsigned B    = 2;
  localparam int unsigned L    = 4;
  localparam int unsigned RS   = 16;

  wire        s_axil_awready, s_axil_wready, s_axil_bvalid;
  wire [1:0]  s_axil_bresp;
  wire        s_axil_arready, s_axil_rvalid;
  wire [31:0] s_axil_rdata;
  wire [1:0]  s_axil_rresp;
  wire [31:0] m_axis_c2h_tdata;
  wire        m_axis_c2h_tvalid, m_axis_c2h_tlast;
  wire        s_axis_h2c_tready, dma_tx_ready;
  wire [31:0] dma_rx_data;
  wire        dma_rx_sat, dma_rx_last, dma_rx_valid;
  wire [15:0] dma_rx_seq;
  wire        ctrl_enable, doorbell_pulse;
  wire [63:0] tx_ring_base, rx_ring_base;
  wire [15:0] doorbell_seq;

  // Start in synchronous reset on cycle 0.
  logic f_init = 1'b0;
  always_ff @(posedge clk) f_init <= 1'b1;
  always_comb begin
    if (!f_init) assume (rst);
  end

  pcie_xdma_shim #(
    .N_CH(N_CH), .B(B), .L(L), .RING_SLOTS(RS), .RX_SEQ_BITS(16), .AXIL_ADDR_W(8)
  ) u_dut (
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
    .dma_tx_data(dma_tx_data), .dma_tx_smp(dma_tx_smp), .dma_tx_blk(dma_tx_blk),
    .dma_tx_last(dma_tx_last), .dma_tx_valid(dma_tx_valid), .dma_tx_ready(dma_tx_ready),
    .dma_rx_data(dma_rx_data), .dma_rx_sat(dma_rx_sat), .dma_rx_seq(dma_rx_seq),
    .dma_rx_last(dma_rx_last), .dma_rx_valid(dma_rx_valid), .dma_rx_ready(dma_rx_ready),
    .wd_state(wd_state), .wd_a_q(wd_a_q),
    .miss_pulse(miss_pulse), .recov_pulse(recov_pulse), .dma_rx_discard(dma_rx_discard),
    .ctrl_enable(ctrl_enable), .tx_ring_base(tx_ring_base), .rx_ring_base(rx_ring_base),
    .doorbell_pulse(doorbell_pulse), .doorbell_seq(doorbell_seq)
  );
endmodule

module pcie_xdma_shim_props #(
    parameter int unsigned N_CH        = 2,
    parameter int unsigned B           = 2,
    parameter int unsigned L           = 4,
    parameter int unsigned RING_SLOTS  = 16,
    parameter int unsigned RX_SEQ_BITS = 16,
    parameter int unsigned AXIL_ADDR_W = 8,
    parameter int unsigned NW          = 4,
    parameter int unsigned RXW         = 2
) (
    input wire logic                   clk,
    input wire logic                   rst,
    input wire logic [AXIL_ADDR_W-1:0] s_axil_awaddr,
    input wire logic                   s_axil_awvalid,
    input wire logic                   s_axil_awready,
    input wire logic [31:0]            s_axil_wdata,
    input wire logic [3:0]             s_axil_wstrb,
    input wire logic                   s_axil_wvalid,
    input wire logic                   s_axil_wready,
    input wire logic [1:0]             s_axil_bresp,
    input wire logic                   s_axil_bvalid,
    input wire logic                   s_axil_bready,
    input wire logic [AXIL_ADDR_W-1:0] s_axil_araddr,
    input wire logic                   s_axil_arvalid,
    input wire logic                   s_axil_arready,
    input wire logic [31:0]            s_axil_rdata,
    input wire logic [1:0]             s_axil_rresp,
    input wire logic                   s_axil_rvalid,
    input wire logic                   s_axil_rready,
    input wire logic [31:0]            m_axis_c2h_tdata,
    input wire logic                   m_axis_c2h_tvalid,
    input wire logic                   m_axis_c2h_tready,
    input wire logic                   m_axis_c2h_tlast,
    input wire logic [31:0]            s_axis_h2c_tdata,
    input wire logic                   s_axis_h2c_tvalid,
    input wire logic                   s_axis_h2c_tready,
    input wire logic                   s_axis_h2c_tlast,
    input wire logic                   dma_tx_ready,
    input wire logic                   dma_tx_valid,
    input wire logic                   dma_tx_last,
    input wire logic [RX_SEQ_BITS-1:0] dma_tx_blk,
    input wire logic [31:0]            dma_rx_data,
    input wire logic                   dma_rx_sat,
    input wire logic [RX_SEQ_BITS-1:0] dma_rx_seq,
    input wire logic                   dma_rx_last,
    input wire logic                   dma_rx_valid,
    input wire logic                   dma_rx_ready,
    input wire logic                   ctrl_enable,
    input wire logic [63:0]            tx_ring_base,
    input wire logic [63:0]            rx_ring_base,
    input wire logic                   doorbell_pulse,
    input wire logic [15:0]            doorbell_seq,
    input wire logic                   tx_active,
    input wire logic [RXW-1:0]         tx_word_idx,
    input wire logic                   tx_seen,
    input wire logic [15:0]            tx_seq_last,
    input wire logic [1:0]             rx_st,
    input wire logic [RXW-1:0]         rx_wc,
    input wire logic [31:0]            miss_cnt,
    input wire logic [31:0]            recov_cnt,
    input wire logic [31:0]            discard_cnt,
    input wire logic [15:0]            c2h_drop_cnt,
    input wire logic [15:0]            h2c_err_cnt,
    input wire logic                   clr_counters_hit,
    input wire logic                   axil_wr_exec,
    input wire logic                   wr_is_rw,
    input wire logic                   wr_in_range,
    input wire logic                   c2h_drop_evt,
    input wire logic                   h2c_err_evt
);
  localparam logic [31:0] ABI_VERSION  = 32'h4136_0100;
  localparam logic [31:0] GEOMETRY_VAL = {8'(L), 8'(RING_SLOTS), 8'(B), 8'(N_CH)};
  localparam logic [15:0] FRAME_MAGIC  = 16'hA601;
  localparam logic [1:0]  AXIL_SLVERR  = 2'b10;
  localparam logic [1:0]  RX_HDR = 2'd0, RX_PAY = 2'd1, RX_FLUSH = 2'd2;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  // Audio-domain safety: dma_tx_ready is ALWAYS ~rst.
  always_comb begin
    assert (dma_tx_ready == (~rst));
  end

  always_ff @(posedge clk) begin
    if (f_past_valid && $past(rst)) begin
      assert (s_axil_bvalid == 1'b0);
      assert (s_axil_rvalid == 1'b0);
      assert (m_axis_c2h_tvalid == 1'b0);
      assert (dma_rx_valid == 1'b0);
      assert (ctrl_enable == 1'b0);
      assert (tx_ring_base == 64'd0);
      assert (rx_ring_base == 64'd0);
      assert (doorbell_pulse == 1'b0);
      assert (tx_active == 1'b0);
      assert (tx_seen == 1'b0);
      assert (rx_st == RX_HDR);
      assert (rx_wc == '0);
      assert (miss_cnt == 32'd0);
      assert (recov_cnt == 32'd0);
      assert (discard_cnt == 32'd0);
      assert (c2h_drop_cnt == 16'd0);
      assert (h2c_err_cnt == 16'd0);
    end

    if (f_past_valid && !rst && !$past(rst)) begin
      // AXI4-Lite B-channel stability
      if ($past(s_axil_bvalid) && !$past(s_axil_bready)) begin
        assert (s_axil_bvalid);
        assert (s_axil_bresp == $past(s_axil_bresp));
      end

      // AXI4-Lite R-channel stability
      if ($past(s_axil_rvalid) && !$past(s_axil_rready)) begin
        assert (s_axil_rvalid);
        assert (s_axil_rdata == $past(s_axil_rdata));
        assert (s_axil_rresp == $past(s_axil_rresp));
      end

      // AXI4-Lite SLVERR on RO/unmapped/misaligned writes
      if ($past(axil_wr_exec) && !($past(wr_is_rw) && $past(wr_in_range))) begin
        assert (s_axil_bvalid);
        assert (s_axil_bresp == AXIL_SLVERR);
      end

      // Immutable ABI_VERSION & GEOMETRY on read
      if ($past(s_axil_arvalid && s_axil_arready) && $past(s_axil_araddr) == 8'h34) begin
        assert (s_axil_rvalid && s_axil_rresp == 2'b00 && s_axil_rdata == ABI_VERSION);
      end
      if ($past(s_axil_arvalid && s_axil_arready) && $past(s_axil_araddr) == 8'h30) begin
        assert (s_axil_rvalid && s_axil_rresp == 2'b00 && s_axil_rdata == GEOMETRY_VAL);
      end

      // C2H AXI-Stream stability
      if ($past(m_axis_c2h_tvalid) && !$past(m_axis_c2h_tready)) begin
        assert (m_axis_c2h_tvalid);
        assert (m_axis_c2h_tdata == $past(m_axis_c2h_tdata));
        assert (m_axis_c2h_tlast == $past(m_axis_c2h_tlast));
      end

      // C2H launch emits magic header with tlast == 0
      if (!$past(tx_active) && $past(dma_tx_valid && dma_tx_ready && ctrl_enable && dma_tx_last)) begin
        assert (m_axis_c2h_tvalid);
        assert (m_axis_c2h_tdata[31:16] == FRAME_MAGIC);
        assert (m_axis_c2h_tdata[15:0] == $past(dma_tx_blk));
        assert (m_axis_c2h_tlast == 1'b0);
      end

      // H2C dma_rx_valid stability & lower 7 reserved bits zero
      if ($past(dma_rx_valid) && !$past(dma_rx_ready)) begin
        assert (dma_rx_valid);
        assert (dma_rx_data == $past(dma_rx_data));
        assert (dma_rx_sat == $past(dma_rx_sat));
        assert (dma_rx_seq == $past(dma_rx_seq));
        assert (dma_rx_last == $past(dma_rx_last));
      end
      if (dma_rx_valid) begin
        assert (dma_rx_data[7:0] == 8'd0);
      end

      // Saturating counters never wrap from max to 0 without CLR_COUNTERS
      if (!$past(clr_counters_hit)) begin
        if ($past(miss_cnt) == 32'hFFFF_FFFF) assert (miss_cnt == 32'hFFFF_FFFF);
        if ($past(recov_cnt) == 32'hFFFF_FFFF) assert (recov_cnt == 32'hFFFF_FFFF);
        if ($past(discard_cnt) == 32'hFFFF_FFFF) assert (discard_cnt == 32'hFFFF_FFFF);
        if ($past(c2h_drop_cnt) == 16'hFFFF) assert (c2h_drop_cnt == 16'hFFFF);
        if ($past(h2c_err_cnt) == 16'hFFFF) assert (h2c_err_cnt == 16'hFFFF);
      end else begin
        assert (miss_cnt == 32'd0);
        assert (recov_cnt == 32'd0);
        assert (discard_cnt == 32'd0);
        assert (c2h_drop_cnt == 16'd0);
        assert (h2c_err_cnt == 16'd0);
        assert (tx_seen == 1'b0);
      end
    end

    // Invariants
    if (!rst) begin
      assert (m_axis_c2h_tvalid == tx_active);
      assert (rx_st != 2'd3);
      assert (rx_wc < NW);

      // Reachable covers
      cover (doorbell_pulse);
      cover (s_axil_bvalid && s_axil_bresp == AXIL_SLVERR);
      cover (m_axis_c2h_tvalid && m_axis_c2h_tready && m_axis_c2h_tlast);
      cover (dma_rx_valid && dma_rx_ready && dma_rx_last);
      cover (rx_st == RX_FLUSH);
      cover (clr_counters_hit);
      cover (c2h_drop_evt);
      cover (h2c_err_evt);
    end
  end
endmodule

`default_nettype wire
