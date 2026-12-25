// -----------------------------------------------------------------------------
// tb_aes67_rtp_l24_reset -- 4-state Icarus reset & X-propagation testbench for
// aes67_rtp_l24_engine. Verifies all outputs are X-free after synchronous reset
// deassert, during idle, and across basic TX packetization + RX loopback +
// soft flush. Prints "TB_AES67_RTP_L24_RESET: PASS".
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_aes67_rtp_l24_reset;

  localparam int unsigned N_CH     = 4;
  localparam int unsigned SPP      = 4;
  localparam int unsigned JB_SLOTS = 4;
  localparam int unsigned CNT_W    = 16;
  localparam int unsigned FRAME_W  = N_CH * 24;
  localparam int unsigned FILL_W   = $clog2(JB_SLOTS + 1);
  localparam int unsigned PKT_BYTES = 12 + SPP * N_CH * 3;

  logic clk = 1'b0;
  logic rst = 1'b1;

  logic [6:0]        cfg_payload_type = 7'dx;
  logic [31:0]       cfg_tx_ssrc      = 32'dx;
  logic [15:0]       cfg_tx_init_seq  = 16'dx;
  logic [31:0]       cfg_tx_init_ts   = 32'dx;
  logic              cfg_tx_en        = 1'bx;
  logic              cfg_tx_marker    = 1'bx;
  logic              cfg_rx_en        = 1'bx;
  logic              cfg_rx_flush     = 1'bx;
  logic [FILL_W-1:0] cfg_jb_depth_pkts = {FILL_W{1'bx}};

  logic               tx_audio_valid = 1'bx;
  wire                tx_audio_ready;
  logic [FRAME_W-1:0] tx_audio_data  = {FRAME_W{1'bx}};

  wire  [7:0] tx_axis_tdata;
  wire        tx_axis_tvalid;
  logic       tx_axis_tready = 1'bx;
  wire        tx_axis_tlast;

  logic [7:0] rx_axis_tdata  = 8'dx;
  logic       rx_axis_tvalid = 1'bx;
  wire        rx_axis_tready;
  logic       rx_axis_tlast  = 1'bx;
  logic       rx_axis_tuser  = 1'bx;

  logic               rx_playout_tick = 1'bx;
  wire                rx_audio_valid;
  wire  [FRAME_W-1:0] rx_audio_data;
  wire                rx_audio_underrun;

  wire              rx_ssrc_locked;
  wire [31:0]       rx_locked_ssrc;
  wire              rx_primed;
  wire [31:0]       rx_playout_ts;
  wire [FILL_W-1:0] rx_fill_pkts;
  wire [CNT_W-1:0]  tx_pkt_cnt, rx_pkt_cnt, rx_malformed_cnt, rx_late_cnt;
  wire [CNT_W-1:0]  rx_overrun_cnt, rx_dup_cnt, rx_underrun_cnt, rx_seq_gap_cnt;

  logic loopback_en = 1'b0;
  wire [7:0] rx_in_tdata  = loopback_en ? tx_axis_tdata  : rx_axis_tdata;
  wire       rx_in_tvalid = loopback_en ? tx_axis_tvalid : rx_axis_tvalid;
  wire       rx_in_tlast  = loopback_en ? tx_axis_tlast  : rx_axis_tlast;
  wire       rx_in_tuser  = loopback_en ? 1'b0           : rx_axis_tuser;
  wire       tx_in_tready = loopback_en ? rx_axis_tready : tx_axis_tready;

  integer errors = 0;
  integer i, s, c;
  logic [FRAME_W-1:0] sample_vec;

  aes67_rtp_l24_engine #(
    .N_CH(N_CH),
    .SPP(SPP),
    .JB_SLOTS(JB_SLOTS),
    .CNT_W(CNT_W)
  ) dut (
    .clk(clk),
    .rst(rst),
    .cfg_payload_type(cfg_payload_type),
    .cfg_tx_ssrc(cfg_tx_ssrc),
    .cfg_tx_init_seq(cfg_tx_init_seq),
    .cfg_tx_init_ts(cfg_tx_init_ts),
    .cfg_tx_en(cfg_tx_en),
    .cfg_tx_marker(cfg_tx_marker),
    .cfg_rx_en(cfg_rx_en),
    .cfg_rx_flush(cfg_rx_flush),
    .cfg_jb_depth_pkts(cfg_jb_depth_pkts),
    .tx_audio_valid(tx_audio_valid),
    .tx_audio_ready(tx_audio_ready),
    .tx_audio_data(tx_audio_data),
    .tx_axis_tdata(tx_axis_tdata),
    .tx_axis_tvalid(tx_axis_tvalid),
    .tx_axis_tready(tx_in_tready),
    .tx_axis_tlast(tx_axis_tlast),
    .rx_axis_tdata(rx_in_tdata),
    .rx_axis_tvalid(rx_in_tvalid),
    .rx_axis_tready(rx_axis_tready),
    .rx_axis_tlast(rx_in_tlast),
    .rx_axis_tuser(rx_in_tuser),
    .rx_playout_tick(rx_playout_tick),
    .rx_audio_valid(rx_audio_valid),
    .rx_audio_data(rx_audio_data),
    .rx_audio_underrun(rx_audio_underrun),
    .rx_ssrc_locked(rx_ssrc_locked),
    .rx_locked_ssrc(rx_locked_ssrc),
    .rx_primed(rx_primed),
    .rx_playout_ts(rx_playout_ts),
    .rx_fill_pkts(rx_fill_pkts),
    .tx_pkt_cnt(tx_pkt_cnt),
    .rx_pkt_cnt(rx_pkt_cnt),
    .rx_malformed_cnt(rx_malformed_cnt),
    .rx_late_cnt(rx_late_cnt),
    .rx_overrun_cnt(rx_overrun_cnt),
    .rx_dup_cnt(rx_dup_cnt),
    .rx_underrun_cnt(rx_underrun_cnt),
    .rx_seq_gap_cnt(rx_seq_gap_cnt)
  );

  always #5 clk = ~clk;

  task automatic chk_known(input string tag);
    begin
      if ((^{tx_audio_ready, tx_axis_tdata, tx_axis_tvalid, tx_axis_tlast,
             rx_axis_tready, rx_audio_valid, rx_audio_data, rx_audio_underrun,
             rx_ssrc_locked, rx_locked_ssrc, rx_primed, rx_playout_ts,
             rx_fill_pkts, tx_pkt_cnt, rx_pkt_cnt, rx_malformed_cnt,
             rx_late_cnt, rx_overrun_cnt, rx_dup_cnt, rx_underrun_cnt,
             rx_seq_gap_cnt}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs (%s) @%0t", tag, $time);
      end
    end
  endtask

  task automatic chk_cleared(input string tag);
    begin
      if (tx_axis_tvalid !== 1'b0)         begin errors = errors + 1; $display("FAIL: tx_axis_tvalid!=0 (%s)", tag); end
      if (tx_axis_tlast !== 1'b0)          begin errors = errors + 1; $display("FAIL: tx_axis_tlast!=0 (%s)", tag); end
      if (rx_audio_valid !== 1'b0)         begin errors = errors + 1; $display("FAIL: rx_audio_valid!=0 (%s)", tag); end
      if (rx_audio_data !== {FRAME_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_audio_data!=0 (%s)", tag); end
      if (rx_audio_underrun !== 1'b0)      begin errors = errors + 1; $display("FAIL: rx_audio_underrun!=0 (%s)", tag); end
      if (rx_ssrc_locked !== 1'b0)         begin errors = errors + 1; $display("FAIL: rx_ssrc_locked!=0 (%s)", tag); end
      if (rx_locked_ssrc !== 32'd0)        begin errors = errors + 1; $display("FAIL: rx_locked_ssrc!=0 (%s)", tag); end
      if (rx_primed !== 1'b0)              begin errors = errors + 1; $display("FAIL: rx_primed!=0 (%s)", tag); end
      if (rx_playout_ts !== 32'd0)         begin errors = errors + 1; $display("FAIL: rx_playout_ts!=0 (%s)", tag); end
      if (rx_fill_pkts !== {FILL_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_fill_pkts!=0 (%s)", tag); end
      if (tx_pkt_cnt !== {CNT_W{1'b0}})    begin errors = errors + 1; $display("FAIL: tx_pkt_cnt!=0 (%s)", tag); end
      if (rx_pkt_cnt !== {CNT_W{1'b0}})    begin errors = errors + 1; $display("FAIL: rx_pkt_cnt!=0 (%s)", tag); end
      if (rx_malformed_cnt !== {CNT_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_malformed_cnt!=0 (%s)", tag); end
      if (rx_late_cnt !== {CNT_W{1'b0}})   begin errors = errors + 1; $display("FAIL: rx_late_cnt!=0 (%s)", tag); end
      if (rx_overrun_cnt !== {CNT_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_overrun_cnt!=0 (%s)", tag); end
      if (rx_dup_cnt !== {CNT_W{1'b0}})    begin errors = errors + 1; $display("FAIL: rx_dup_cnt!=0 (%s)", tag); end
      if (rx_underrun_cnt !== {CNT_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_underrun_cnt!=0 (%s)", tag); end
      if (rx_seq_gap_cnt !== {CNT_W{1'b0}}) begin errors = errors + 1; $display("FAIL: rx_seq_gap_cnt!=0 (%s)", tag); end
    end
  endtask

  initial begin
    // Drive reset with X on all control/data inputs to catch missing reset guards
    repeat (4) @(posedge clk);
    #1;
    chk_cleared("during_rst_x_inputs");

    // Deassert reset cleanly
    @(negedge clk);
    cfg_payload_type  = 7'd96;
    cfg_tx_ssrc       = 32'h1234_5678;
    cfg_tx_init_seq   = 16'h0100;
    cfg_tx_init_ts    = 32'h0000_2000;
    cfg_tx_en         = 1'b0;
    cfg_tx_marker     = 1'b0;
    cfg_rx_en         = 1'b0;
    cfg_rx_flush      = 1'b0;
    cfg_jb_depth_pkts = FILL_W'(1);
    tx_audio_valid    = 1'b0;
    tx_audio_data     = '0;
    tx_axis_tready    = 1'b1;
    rx_axis_tdata     = 8'd0;
    rx_axis_tvalid    = 1'b0;
    rx_axis_tlast     = 1'b0;
    rx_axis_tuser     = 1'b0;
    rx_playout_tick   = 1'b0;
    rst               = 1'b0;
    @(posedge clk);
    #1;
    chk_known("post_rst");
    chk_cleared("post_rst");

    // Enable loopback and send 1 full packet (SPP samples)
    @(negedge clk);
    loopback_en = 1'b1;
    cfg_tx_en   = 1'b1;
    cfg_rx_en   = 1'b1;
    for (s = 0; s < int'(SPP); s = s + 1) begin
      sample_vec = '0;
      for (c = 0; c < int'(N_CH); c = c + 1) begin
        if (s == 0 && c == 0) begin
          sample_vec[c*24 +: 24] = 24'h800000; // verify TX clamp -> 24'h800001
        end else begin
          sample_vec[c*24 +: 24] = 24'(24'h010203 + (s << 8) + c);
        end
      end
      tx_audio_valid = 1'b1;
      tx_audio_data  = sample_vec;
      @(posedge clk);
      #1;
      chk_known("tx_feed");
      @(negedge clk);
    end
    tx_audio_valid = 1'b0;

    // Wait for loopback packet to arrive at RX
    for (i = 0; i < PKT_BYTES + 20; i = i + 1) begin
      @(posedge clk);
      #1;
      chk_known("loopback_wait");
    end

    if (tx_pkt_cnt !== CNT_W'(1)) begin errors = errors + 1; $display("FAIL: tx_pkt_cnt=%0d != 1", tx_pkt_cnt); end
    if (rx_pkt_cnt !== CNT_W'(1)) begin errors = errors + 1; $display("FAIL: rx_pkt_cnt=%0d != 1", rx_pkt_cnt); end
    if (rx_ssrc_locked !== 1'b1)  begin errors = errors + 1; $display("FAIL: rx_ssrc_locked!=1"); end
    if (rx_locked_ssrc !== 32'h1234_5678) begin errors = errors + 1; $display("FAIL: rx_locked_ssrc=%h", rx_locked_ssrc); end
    if (rx_primed !== 1'b1)       begin errors = errors + 1; $display("FAIL: rx_primed!=1"); end
    if (rx_fill_pkts !== FILL_W'(1)) begin errors = errors + 1; $display("FAIL: rx_fill_pkts=%0d != 1", rx_fill_pkts); end

    // Playout sample 0 and verify PR #36 clamp survived loopback (0x800000 -> 0x800001)
    @(negedge clk);
    rx_playout_tick = 1'b1;
    @(posedge clk);
    #1;
    chk_known("playout_0");
    if (rx_audio_valid !== 1'b1) begin errors = errors + 1; $display("FAIL: rx_audio_valid!=1"); end
    if (rx_audio_underrun !== 1'b0) begin errors = errors + 1; $display("FAIL: rx_audio_underrun!=0"); end
    if (rx_audio_data[23:0] !== 24'h800001) begin
      errors = errors + 1;
      $display("FAIL: ch0 sample0=%h != 800001 (PR #36 clamp)", rx_audio_data[23:0]);
    end
    @(negedge clk);
    rx_playout_tick = 1'b0;

    // Exercise soft flush
    @(negedge clk);
    cfg_rx_flush = 1'b1;
    @(posedge clk);
    #1;
    chk_known("after_flush");
    if (rx_ssrc_locked !== 1'b0 || rx_primed !== 1'b0 || rx_fill_pkts !== '0) begin
      errors = errors + 1;
      $display("FAIL: cfg_rx_flush did not clear RX lock/primed/fill");
    end
    @(negedge clk);
    cfg_rx_flush = 1'b0;

    // Re-assert synchronous reset mid-flight
    @(negedge clk);
    loopback_en = 1'b0;
    rst         = 1'b1;
    @(posedge clk);
    #1;
    chk_cleared("re_reset");

    if (errors == 0) begin
      $display("TB_AES67_RTP_L24_RESET: PASS");
      $finish;
    end else begin
      $display("TB_AES67_RTP_L24_RESET: FAIL (%0d errors)", errors);
      $fatal(1, "reset test failed");
    end
  end

endmodule
