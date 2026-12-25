// -----------------------------------------------------------------------------
// tb_pcie_xdma_shim_reset — 4-state Icarus Verilog reset/X-prop, standalone
//   functional, and closed-loop pcie_insert_wrapper integration testbench for
//   pcie_xdma_shim (GAP-11 / ECO-004).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_pcie_xdma_shim_reset;
  localparam int unsigned NC = 4;
  localparam int unsigned B  = 8;
  localparam int unsigned L  = 20;
  localparam int unsigned RS = 16;
  localparam int unsigned NW = NC * B; // 32 payload words per block

  localparam logic [15:0] MAGIC = 16'hA601;
  localparam logic [31:0] ABI   = 32'h4136_0100;
  localparam logic [31:0] GEOM  = {8'(L), 8'(RS), 8'(B), 8'(NC)};

  localparam logic [7:0] A_CTRL    = 8'h00;
  localparam logic [7:0] A_TX_LO   = 8'h04;
  localparam logic [7:0] A_TX_HI   = 8'h08;
  localparam logic [7:0] A_RX_LO   = 8'h0C;
  localparam logic [7:0] A_RX_HI   = 8'h10;
  localparam logic [7:0] A_DB      = 8'h14;
  localparam logic [7:0] A_WD      = 8'h18;
  localparam logic [7:0] A_MISS    = 8'h1C;
  localparam logic [7:0] A_RECOV   = 8'h20;
  localparam logic [7:0] A_DISC    = 8'h24;
  localparam logic [7:0] A_FADE    = 8'h28;
  localparam logic [7:0] A_TXLAST  = 8'h2C;
  localparam logic [7:0] A_GEOM    = 8'h30;
  localparam logic [7:0] A_ABI     = 8'h34;
  localparam logic [7:0] A_SHIMERR = 8'h38;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  integer errors = 0;

  task automatic check_eq(input [31:0] got, input [31:0] exp, input [255:0] tag);
    begin
      if (got !== exp) begin
        $display("FAIL %0s: got=%h exp=%h", tag, got, exp);
        errors = errors + 1;
      end
    end
  endtask

  task automatic check_no_x1(input logic v, input [255:0] tag);
    begin
      if (v === 1'bx || v === 1'bz) begin
        $display("FAIL X on %0s: %b", tag, v);
        errors = errors + 1;
      end
    end
  endtask

  // ===========================================================================
  // Instance 1: Standalone pcie_xdma_shim (reset/X-prop, BAR0, C2H, H2C errors)
  // ===========================================================================
  logic        s_rst = 1'b1;
  logic [7:0]  s_awaddr  = 8'hxx;
  logic        s_awvalid = 1'bx;
  wire         s_awready;
  logic [31:0] s_wdata   = 32'hxxxxxxxx;
  logic [3:0]  s_wstrb   = 4'hx;
  logic        s_wvalid  = 1'bx;
  wire         s_wready;
  wire  [1:0]  s_bresp;
  wire         s_bvalid;
  logic        s_bready  = 1'b0;
  logic [7:0]  s_araddr  = 8'hxx;
  logic        s_arvalid = 1'bx;
  wire         s_arready;
  wire  [31:0] s_rdata;
  wire  [1:0]  s_rresp;
  wire         s_rvalid;
  logic        s_rready  = 1'b0;

  wire  [31:0] s_c2h_tdata;
  wire         s_c2h_tvalid;
  logic        s_c2h_tready = 1'b1;
  wire         s_c2h_tlast;

  logic [31:0] s_h2c_tdata  = 32'hxxxxxxxx;
  logic        s_h2c_tvalid = 1'bx;
  wire         s_h2c_tready;
  logic        s_h2c_tlast  = 1'bx;

  logic [NC*32-1:0] s_tx_data = {NC*32{1'bx}};
  logic [2:0]       s_tx_smp  = 3'bxxx;
  logic [15:0]      s_tx_blk  = 16'hxxxx;
  logic             s_tx_last = 1'bx;
  logic             s_tx_valid = 1'bx;
  wire              s_tx_ready;

  wire  [31:0] s_rx_data;
  wire         s_rx_sat;
  wire  [15:0] s_rx_seq;
  wire         s_rx_last;
  wire         s_rx_valid;
  logic        s_rx_ready = 1'b1;

  logic [1:0]  s_wd_state = 2'd0;
  logic [31:0] s_wd_a_q   = 32'd0;
  logic        s_miss     = 1'b0;
  logic        s_recov    = 1'b0;
  logic        s_discard  = 1'b0;

  wire         s_ctrl_en;
  wire  [63:0] s_tx_base, s_rx_base;
  wire         s_db_pulse;
  wire  [15:0] s_db_seq;

  pcie_xdma_shim #(.N_CH(NC), .B(B), .L(L), .RING_SLOTS(RS)) dut_shim (
    .clk(clk), .rst(s_rst),
    .s_axil_awaddr(s_awaddr), .s_axil_awvalid(s_awvalid), .s_axil_awready(s_awready),
    .s_axil_wdata(s_wdata), .s_axil_wstrb(s_wstrb), .s_axil_wvalid(s_wvalid), .s_axil_wready(s_wready),
    .s_axil_bresp(s_bresp), .s_axil_bvalid(s_bvalid), .s_axil_bready(s_bready),
    .s_axil_araddr(s_araddr), .s_axil_arvalid(s_arvalid), .s_axil_arready(s_arready),
    .s_axil_rdata(s_rdata), .s_axil_rresp(s_rresp), .s_axil_rvalid(s_rvalid), .s_axil_rready(s_rready),
    .m_axis_c2h_tdata(s_c2h_tdata), .m_axis_c2h_tvalid(s_c2h_tvalid),
    .m_axis_c2h_tready(s_c2h_tready), .m_axis_c2h_tlast(s_c2h_tlast),
    .s_axis_h2c_tdata(s_h2c_tdata), .s_axis_h2c_tvalid(s_h2c_tvalid),
    .s_axis_h2c_tready(s_h2c_tready), .s_axis_h2c_tlast(s_h2c_tlast),
    .dma_tx_data(s_tx_data), .dma_tx_smp(s_tx_smp), .dma_tx_blk(s_tx_blk),
    .dma_tx_last(s_tx_last), .dma_tx_valid(s_tx_valid), .dma_tx_ready(s_tx_ready),
    .dma_rx_data(s_rx_data), .dma_rx_sat(s_rx_sat), .dma_rx_seq(s_rx_seq),
    .dma_rx_last(s_rx_last), .dma_rx_valid(s_rx_valid), .dma_rx_ready(s_rx_ready),
    .wd_state(s_wd_state), .wd_a_q(s_wd_a_q),
    .miss_pulse(s_miss), .recov_pulse(s_recov), .dma_rx_discard(s_discard),
    .ctrl_enable(s_ctrl_en), .tx_ring_base(s_tx_base), .rx_ring_base(s_rx_base),
    .doorbell_pulse(s_db_pulse), .doorbell_seq(s_db_seq)
  );

  task automatic s_axil_wr(input [7:0] addr, input [31:0] data, input [3:0] strb, input [1:0] exp_resp, input int mode);
    // mode: 0 = together, 1 = AW first, 2 = W first
    begin
      @(negedge clk);
      s_bready = 1'b1;
      if (mode == 0) begin
        s_awaddr = addr; s_awvalid = 1'b1;
        s_wdata  = data; s_wstrb = strb; s_wvalid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        s_awvalid = 1'b0; s_wvalid = 1'b0;
      end else if (mode == 1) begin
        s_awaddr = addr; s_awvalid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        s_awvalid = 1'b0;
        s_wdata = data; s_wstrb = strb; s_wvalid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        s_wvalid = 1'b0;
      end else begin
        s_wdata = data; s_wstrb = strb; s_wvalid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        s_wvalid = 1'b0;
        s_awaddr = addr; s_awvalid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        s_awvalid = 1'b0;
      end
      while (!s_bvalid) @(posedge clk);
      check_eq({30'd0, s_bresp}, {30'd0, exp_resp}, "s_bresp");
      @(negedge clk);
      s_bready = 1'b0;
    end
  endtask

  task automatic s_axil_rd(input [7:0] addr, output [31:0] data, input [1:0] exp_resp);
    begin
      @(negedge clk);
      s_araddr = addr; s_arvalid = 1'b1; s_rready = 1'b1;
      @(posedge clk);
      @(negedge clk);
      s_arvalid = 1'b0;
      while (!s_rvalid) @(posedge clk);
      data = s_rdata;
      check_eq({30'd0, s_rresp}, {30'd0, exp_resp}, "s_rresp");
      @(negedge clk);
      s_rready = 1'b0;
    end
  endtask

  // ===========================================================================
  // Instance 2: Closed-loop pcie_insert_wrapper <-> pcie_xdma_shim
  // ===========================================================================
  logic             i_rst = 1'b1;
  logic [NC*24-1:0] i_x_in = '0;
  logic             i_x_valid = 1'b0;
  wire              i_x_ready;
  wire  [NC*24-1:0] i_y_out;
  wire  [NC-1:0]    i_sat_flag;
  wire              i_y_valid;
  logic             i_y_ready = 1'b1;

  wire  [NC*32-1:0] i_tx_data;
  wire  [2:0]       i_tx_smp;
  wire  [15:0]      i_tx_blk;
  wire              i_tx_last, i_tx_valid, i_tx_ready;

  wire  [31:0]      i_rx_data;
  wire              i_rx_sat;
  wire  [15:0]      i_rx_seq;
  wire              i_rx_last, i_rx_valid, i_rx_ready;

  wire  [1:0]       i_wd_state;
  wire  [31:0]      i_wd_a_q;
  wire              i_miss_p, i_recov_p, i_disc_p;

  logic [7:0]  i_awaddr = 8'd0;
  logic        i_awvalid = 1'b0;
  wire         i_awready;
  logic [31:0] i_wdata = 32'd0;
  logic [3:0]  i_wstrb = 4'd0;
  logic        i_wvalid = 1'b0;
  wire         i_wready;
  wire  [1:0]  i_bresp;
  wire         i_bvalid;
  logic        i_bready = 1'b0;
  logic [7:0]  i_araddr = 8'd0;
  logic        i_arvalid = 1'b0;
  wire         i_arready;
  wire  [31:0] i_rdata;
  wire  [1:0]  i_rresp;
  wire         i_rvalid;
  logic        i_rready = 1'b0;

  wire  [31:0] i_c2h_tdata;
  wire         i_c2h_tvalid;
  logic        i_c2h_tready = 1'b1;
  wire         i_c2h_tlast;

  logic [31:0] i_h2c_tdata = 32'd0;
  logic        i_h2c_tvalid = 1'b0;
  wire         i_h2c_tready;
  logic        i_h2c_tlast = 1'b0;

  wire         i_ctrl_en;
  wire  [63:0] i_tx_base, i_rx_base;
  wire         i_db_pulse;
  wire  [15:0] i_db_seq;

  pcie_insert_wrapper #(.N_CH(NC), .B(B), .L(L), .DRY_L(L)) dut_int_wrap (
    .clk(clk), .rst(i_rst),
    .x_in(i_x_in), .x_valid(i_x_valid), .x_ready(i_x_ready),
    .y_out(i_y_out), .sat_flag(i_sat_flag), .y_valid(i_y_valid), .y_ready(i_y_ready),
    .dma_tx_data(i_tx_data), .dma_tx_smp(i_tx_smp), .dma_tx_blk(i_tx_blk),
    .dma_tx_last(i_tx_last), .dma_tx_valid(i_tx_valid), .dma_tx_ready(i_tx_ready),
    .dma_rx_data(i_rx_data), .dma_rx_sat(i_rx_sat), .dma_rx_seq(i_rx_seq),
    .dma_rx_last(i_rx_last), .dma_rx_valid(i_rx_valid), .dma_rx_ready(i_rx_ready),
    .wd_state(i_wd_state), .wd_a_q(i_wd_a_q),
    .miss_pulse(i_miss_p), .recov_pulse(i_recov_p), .dma_rx_discard(i_disc_p)
  );

  pcie_xdma_shim #(.N_CH(NC), .B(B), .L(L), .RING_SLOTS(RS)) dut_int_shim (
    .clk(clk), .rst(i_rst),
    .s_axil_awaddr(i_awaddr), .s_axil_awvalid(i_awvalid), .s_axil_awready(i_awready),
    .s_axil_wdata(i_wdata), .s_axil_wstrb(i_wstrb), .s_axil_wvalid(i_wvalid), .s_axil_wready(i_wready),
    .s_axil_bresp(i_bresp), .s_axil_bvalid(i_bvalid), .s_axil_bready(i_bready),
    .s_axil_araddr(i_araddr), .s_axil_arvalid(i_arvalid), .s_axil_arready(i_arready),
    .s_axil_rdata(i_rdata), .s_axil_rresp(i_rresp), .s_axil_rvalid(i_rvalid), .s_axil_rready(i_rready),
    .m_axis_c2h_tdata(i_c2h_tdata), .m_axis_c2h_tvalid(i_c2h_tvalid),
    .m_axis_c2h_tready(i_c2h_tready), .m_axis_c2h_tlast(i_c2h_tlast),
    .s_axis_h2c_tdata(i_h2c_tdata), .s_axis_h2c_tvalid(i_h2c_tvalid),
    .s_axis_h2c_tready(i_h2c_tready), .s_axis_h2c_tlast(i_h2c_tlast),
    .dma_tx_data(i_tx_data), .dma_tx_smp(i_tx_smp), .dma_tx_blk(i_tx_blk),
    .dma_tx_last(i_tx_last), .dma_tx_valid(i_tx_valid), .dma_tx_ready(i_tx_ready),
    .dma_rx_data(i_rx_data), .dma_rx_sat(i_rx_sat), .dma_rx_seq(i_rx_seq),
    .dma_rx_last(i_rx_last), .dma_rx_valid(i_rx_valid), .dma_rx_ready(i_rx_ready),
    .wd_state(i_wd_state), .wd_a_q(i_wd_a_q),
    .miss_pulse(i_miss_p), .recov_pulse(i_recov_p), .dma_rx_discard(i_disc_p),
    .ctrl_enable(i_ctrl_en), .tx_ring_base(i_tx_base), .rx_ring_base(i_rx_base),
    .doorbell_pulse(i_db_pulse), .doorbell_seq(i_db_seq)
  );

  task automatic i_axil_wr(input [7:0] addr, input [31:0] data, input [3:0] strb);
    begin
      @(negedge clk);
      i_awaddr = addr; i_awvalid = 1'b1;
      i_wdata  = data; i_wstrb = strb; i_wvalid = 1'b1;
      i_bready = 1'b1;
      @(posedge clk);
      @(negedge clk);
      i_awvalid = 1'b0; i_wvalid = 1'b0;
      while (!i_bvalid) @(posedge clk);
      check_eq({30'd0, i_bresp}, 32'd0, "i_bresp");
      @(negedge clk);
      i_bready = 1'b0;
    end
  endtask

  task automatic i_axil_rd(input [7:0] addr, output [31:0] data);
    begin
      @(negedge clk);
      i_araddr = addr; i_arvalid = 1'b1; i_rready = 1'b1;
      @(posedge clk);
      @(negedge clk);
      i_arvalid = 1'b0;
      while (!i_rvalid) @(posedge clk);
      data = i_rdata;
      check_eq({30'd0, i_rresp}, 32'd0, "i_rresp");
      @(negedge clk);
      i_rready = 1'b0;
    end
  endtask

  // Capture output beats from wrapper
  logic [NC*24-1:0] cap_y [0:127];
  int cap_n = 0;
  always @(posedge clk) begin
    if (!i_rst && i_y_valid && i_y_ready) begin
      cap_y[cap_n] <= i_y_out;
      cap_n <= cap_n + 1;
    end
  end

  logic [31:0] rdval;
  logic [31:0] pkt [0:NW];
  logic [NC*24-1:0] sent_x [0:127];
  int k, c, smp, blk, rx_cnt;

  function automatic logic [23:0] mk_samp(input int blk_i, input int smp_i, input int ch_i);
    int v;
    begin
      v = ((blk_i * 1000) + (smp_i * 37) + (ch_i * 251) + 17) * 64;
      mk_samp = v[23:0];
    end
  endfunction

  initial begin
    // ---- Standalone reset with X inputs ----
    repeat (4) @(posedge clk);
    check_no_x1(s_bvalid, "s_bvalid_rst");
    check_no_x1(s_rvalid, "s_rvalid_rst");
    check_no_x1(s_c2h_tvalid, "s_c2h_tvalid_rst");
    check_no_x1(s_rx_valid, "s_rx_valid_rst");
    check_eq({31'd0, s_tx_ready}, 32'd0, "s_tx_ready_rst");
    check_eq({31'd0, s_ctrl_en}, 32'd0, "s_ctrl_en_rst");

    @(negedge clk);
    s_awaddr = 8'd0; s_awvalid = 1'b0;
    s_wdata = 32'd0; s_wstrb = 4'd0; s_wvalid = 1'b0;
    s_araddr = 8'd0; s_arvalid = 1'b0;
    s_h2c_tdata = 32'd0; s_h2c_tvalid = 1'b0; s_h2c_tlast = 1'b0;
    s_tx_data = '0; s_tx_smp = 3'd0; s_tx_blk = 16'd0; s_tx_last = 1'b0; s_tx_valid = 1'b0;
    s_rst = 1'b0;
    @(posedge clk);
    @(negedge clk);
    check_eq({31'd0, s_tx_ready}, 32'd1, "s_tx_ready_run");

    // ---- BAR0 ABI, RW, out-of-order AW/W, RO/unmapped SLVERR ----
    s_axil_rd(A_ABI,  rdval, 2'b00); check_eq(rdval, ABI,  "abi");
    s_axil_rd(A_GEOM, rdval, 2'b00); check_eq(rdval, GEOM, "geom");
    s_axil_wr(A_TX_LO, 32'h1122_3344, 4'b1111, 2'b00, 0);
    s_axil_wr(A_TX_HI, 32'h5566_7788, 4'b1111, 2'b00, 1); // AW first
    s_axil_wr(A_RX_LO, 32'hAABB_CCDD, 4'b1111, 2'b00, 2); // W first
    s_axil_wr(A_RX_HI, 32'h0102_0304, 4'b0011, 2'b00, 0); // partial wstrb
    s_axil_rd(A_TX_LO, rdval, 2'b00); check_eq(rdval, 32'h1122_3344, "tx_lo");
    s_axil_rd(A_TX_HI, rdval, 2'b00); check_eq(rdval, 32'h5566_7788, "tx_hi");
    s_axil_rd(A_RX_LO, rdval, 2'b00); check_eq(rdval, 32'hAABB_CCDD, "rx_lo");
    s_axil_rd(A_RX_HI, rdval, 2'b00); check_eq(rdval, 32'h0000_0304, "rx_hi_be");

    // Doorbell pulse check
    s_axil_wr(A_DB, 32'h0000_005A, 4'b1111, 2'b00, 0);
    s_axil_rd(A_DB, rdval, 2'b00); check_eq(rdval, 32'h0000_005A, "db_rd");

    // RO / unmapped / misaligned SLVERR
    s_axil_wr(A_ABI,    32'hDEAD_BEEF, 4'b1111, 2'b10, 0);
    s_axil_wr(A_MISS,   32'h0000_0000, 4'b1111, 2'b10, 0);
    s_axil_wr(8'h3C,    32'h0000_0000, 4'b1111, 2'b10, 0);
    s_axil_wr(8'h02,    32'h0000_0000, 4'b1111, 2'b10, 0);
    s_axil_rd(8'h40,    rdval, 2'b10); check_eq(rdval, 32'd0, "unmap_rd");
    s_axil_rd(8'h01,    rdval, 2'b10); check_eq(rdval, 32'd0, "misalign_rd");
    s_axil_rd(A_ABI,    rdval, 2'b00); check_eq(rdval, ABI,   "abi_immut");

    // Enable streaming & test H2C bad magic + short + oversized error counting
    s_axil_wr(A_CTRL, 32'h0000_0001, 4'b1111, 2'b00, 0);
    s_axil_rd(A_CTRL, rdval, 2'b00); check_eq(rdval, 32'h0000_0001, "ctrl_en");

    // Bad magic packet (2 beats)
    @(negedge clk); s_h2c_tdata = 32'hDEAD_0001; s_h2c_tvalid = 1'b1; s_h2c_tlast = 1'b0;
    @(posedge clk);
    @(negedge clk); s_h2c_tdata = 32'h1234_5600; s_h2c_tlast = 1'b1;
    @(posedge clk);
    @(negedge clk); s_h2c_tvalid = 1'b0; s_h2c_tlast = 1'b0;

    // Short packet (hdr + 1 payload beat with tlast=1)
    @(negedge clk); s_h2c_tdata = {MAGIC, 16'h0002}; s_h2c_tvalid = 1'b1; s_h2c_tlast = 1'b0;
    @(posedge clk);
    @(negedge clk); s_h2c_tdata = 32'h1122_3301; s_h2c_tlast = 1'b1;
    @(posedge clk);
    @(negedge clk); s_h2c_tvalid = 1'b0; s_h2c_tlast = 1'b0;

    // Oversized packet (hdr + NW payload with tlast=0 + extra flush beat tlast=1)
    @(negedge clk); s_h2c_tdata = {MAGIC, 16'h0003}; s_h2c_tvalid = 1'b1; s_h2c_tlast = 1'b0;
    @(posedge clk);
    for (k = 0; k < NW; k = k + 1) begin
      @(negedge clk); s_h2c_tdata = {24'(k), 8'd0}; s_h2c_tlast = 1'b0;
      @(posedge clk);
    end
    @(negedge clk); s_h2c_tdata = 32'hFFFF_FF00; s_h2c_tlast = 1'b1;
    @(posedge clk);
    @(negedge clk); s_h2c_tvalid = 1'b0; s_h2c_tlast = 1'b0;

    @(posedge clk);
    s_axil_rd(A_SHIMERR, rdval, 2'b00); check_eq(rdval, 32'h0000_0003, "h2c_err_3");

    // CLR_COUNTERS (W1P self-clearing)
    s_axil_wr(A_CTRL, 32'h0000_0003, 4'b1111, 2'b00, 0);
    s_axil_rd(A_CTRL, rdval, 2'b00); check_eq(rdval, 32'h0000_0001, "ctrl_w1p");
    s_axil_rd(A_SHIMERR, rdval, 2'b00); check_eq(rdval, 32'd0, "err_cleared");

    // Check C2H drop counter when m_axis_c2h_tready is stalled
    @(negedge clk); s_c2h_tready = 1'b0;
    for (blk = 0; blk < 2; blk = blk + 1) begin
      for (smp = 0; smp < B; smp = smp + 1) begin
        @(negedge clk);
        s_tx_valid = 1'b1; s_tx_smp = smp[2:0]; s_tx_blk = blk[15:0];
        s_tx_last = (smp == B - 1);
        for (c = 0; c < NC; c = c + 1) s_tx_data[c*32 +: 32] = {24'(blk*100+c*8+smp), 8'd0};
        @(posedge clk);
      end
    end
    @(negedge clk); s_tx_valid = 1'b0; s_tx_last = 1'b0; s_c2h_tready = 1'b1;
    s_axil_rd(A_SHIMERR, rdval, 2'b00); check_eq(rdval, 32'h0001_0000, "c2h_drop_1");

    // =========================================================================
    // Closed-loop integration: pcie_insert_wrapper <-> pcie_xdma_shim
    // =========================================================================
    @(negedge clk);
    i_rst = 1'b1;
    repeat (4) @(posedge clk);
    @(negedge clk);
    i_rst = 1'b0;
    @(posedge clk);

    i_axil_wr(A_CTRL, 32'h0000_0001, 4'b1111); // enable shim
    i_axil_rd(A_GEOM, rdval); check_eq(rdval, GEOM, "int_geom");

    for (blk = 0; blk < 10; blk = blk + 1) begin
      // Send 8 audio frames into pcie_insert_wrapper
      for (smp = 0; smp < B; smp = smp + 1) begin
        @(negedge clk);
        for (c = 0; c < NC; c = c + 1) begin
          i_x_in[c*24 +: 24] = mk_samp(blk, smp, c);
        end
        sent_x[blk * B + smp] = i_x_in;
        i_x_valid = 1'b1;
        @(posedge clk);
        while (!i_x_ready) @(posedge clk);
      end
      @(negedge clk); i_x_valid = 1'b0;

      // Capture full C2H frame (1 header + NW payload words)
      rx_cnt = 0;
      while (rx_cnt <= NW) begin
        @(posedge clk);
        if (i_c2h_tvalid && i_c2h_tready) begin
          pkt[rx_cnt] = i_c2h_tdata;
          if (rx_cnt == NW) check_eq({31'd0, i_c2h_tlast}, 32'd1, "c2h_tlast_hi");
          else              check_eq({31'd0, i_c2h_tlast}, 32'd0, "c2h_tlast_lo");
          rx_cnt = rx_cnt + 1;
        end
      end
      check_eq(pkt[0], {MAGIC, blk[15:0]}, "c2h_hdr");

      // Loop back as H2C EXCEPT block 5 (injected miss -> watchdog TO_DRY/DRY)
      if (blk != 5) begin
        for (k = 0; k <= NW; k = k + 1) begin
          @(negedge clk);
          i_h2c_tdata  = pkt[k];
          i_h2c_tvalid = 1'b1;
          i_h2c_tlast  = (k == NW);
          @(posedge clk);
          while (!i_h2c_tready) @(posedge clk);
        end
        @(negedge clk); i_h2c_tvalid = 1'b0; i_h2c_tlast = 1'b0;
        // Let final staged word commit into pcie_insert_wrapper
        repeat (4) @(posedge clk);
      end
    end

    // Verify exact latency & unity passthrough for n < 20 (zero) and n = 20..59 (healthy blocks 0..4)
    for (k = 0; k < 20; k = k + 1) begin
      check_eq(cap_y[k][23:0], 24'd0, "int_rst_zero");
    end
    for (k = 20; k < 60; k = k + 1) begin
      if (cap_y[k] !== sent_x[k - 20]) begin
        $display("FAIL int_unity n=%0d: got=%h exp=%h", k, cap_y[k], sent_x[k - 20]);
        errors = errors + 1;
      end
    end

    // Verify watchdog miss (block 5) and recovery (block 6) surfaced in BAR0!
    i_axil_rd(A_MISS,    rdval); check_eq(rdval, 32'd1, "int_miss_1");
    i_axil_rd(A_RECOV,   rdval); check_eq(rdval, 32'd1, "int_recov_1");
    i_axil_rd(A_WD,      rdval); check_eq(rdval, 32'd0, "int_wd_wet");
    i_axil_rd(A_TXLAST,  rdval); check_eq(rdval, 32'h8000_0009, "int_tx_last");
    i_axil_rd(A_SHIMERR, rdval); check_eq(rdval, 32'd0, "int_shim_err_0");

    if (errors != 0) begin
      $display("TB_PCIE_XDMA_SHIM_RESET: FAIL (%0d errors)", errors);
      $fatal(1);
    end
    $display("TB_PCIE_XDMA_SHIM_RESET: PASS");
    $finish;
  end
endmodule
