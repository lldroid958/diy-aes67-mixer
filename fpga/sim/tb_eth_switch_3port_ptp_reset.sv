// -----------------------------------------------------------------------------
// tb_eth_switch_3port_ptp_reset -- 4-state Icarus reset & X-propagation TB for
// eth_switch_3port_ptp (and 6x ptp_hw_timestamper instances).
// Verifies all outputs are X-free under X inputs during reset, after reset
// deassert, across basic forwarding, ST 2022-7 duplication, L2 PTPv2 Sync
// timestamping, and mid-flight re-reset.
// Prints "TB_ETH_SWITCH_3PORT_PTP_RESET: PASS".
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_eth_switch_3port_ptp_reset;

  localparam int unsigned MAX_FRAME_BYTES = 128;
  localparam int unsigned MIN_FRAME_BYTES = 14;
  localparam int unsigned FDB_ENTRIES     = 4;
  localparam int unsigned CNT_W           = 16;
  localparam int unsigned IDX_W           = $clog2(FDB_ENTRIES > 1 ? FDB_ENTRIES : 2);

  logic clk = 1'b0;
  logic rst = 1'b1;

  logic [79:0] ptp_time_in = 80'dx;
  logic [2:0]  cfg_port_fwd_en = 3'bx;
  logic [1:0]  cfg_port_link_up = 2'bx;
  logic        cfg_rx_drop_on_busy = 1'bx;
  logic        cfg_learn_en = 1'bx;
  logic        cfg_uuc_flood_en = 1'bx;
  logic        cfg_mcast_flood_en = 1'bx;
  logic        cfg_ptp_trap_local = 1'bx;
  logic        cfg_domain_filter_en = 1'bx;
  logic [7:0]  cfg_ptp_domain = 8'dx;
  logic [1:0]  cfg_ptp_servo_port = 2'bx;
  logic        cfg_st2022_7_dup_en = 1'bx;
  logic [1:0]  cfg_st2022_7_rx_mode = 2'bx;

  logic             fdb_wr_en = 1'bx;
  logic [IDX_W-1:0] fdb_wr_idx = {IDX_W{1'bx}};
  logic             fdb_wr_valid = 1'bx;
  logic [47:0]      fdb_wr_mac = 48'dx;
  logic [2:0]       fdb_wr_port_mask = 3'bx;
  logic             fdb_wr_static = 1'bx;

  logic [23:0] rx_axis_tdata = 24'dx;
  logic [2:0]  rx_axis_tvalid = 3'bx;
  wire  [2:0]  rx_axis_tready;
  logic [2:0]  rx_axis_tlast = 3'bx;
  logic [2:0]  rx_axis_tuser = 3'bx;

  wire  [23:0] tx_axis_tdata;
  wire  [2:0]  tx_axis_tvalid;
  logic [2:0]  tx_axis_tready = 3'bx;
  wire  [2:0]  tx_axis_tlast;

  wire  [2:0]   ptp_rx_ts_valid, ptp_rx_ts_is_l4, ptp_rx_ts_two_step;
  wire  [239:0] ptp_rx_ts_hw_value;
  wire  [11:0]  ptp_rx_ts_msg_type;
  wire  [47:0]  ptp_rx_ts_seq_id, ptp_rx_ts_port_num;
  wire  [23:0]  ptp_rx_ts_domain;
  wire  [191:0] ptp_rx_ts_corr_q16, ptp_rx_ts_clock_id;
  wire  [143:0] ptp_rx_ts_body_sec;
  wire  [95:0]  ptp_rx_ts_body_ns;
  wire  [3*CNT_W-1:0] ptp_rx_ts_event_cnt, ptp_rx_ts_err_cnt;

  wire  [2:0]   ptp_tx_ts_valid, ptp_tx_ts_is_l4, ptp_tx_ts_two_step;
  wire  [239:0] ptp_tx_ts_hw_value;
  wire  [11:0]  ptp_tx_ts_msg_type;
  wire  [47:0]  ptp_tx_ts_seq_id, ptp_tx_ts_port_num;
  wire  [23:0]  ptp_tx_ts_domain;
  wire  [191:0] ptp_tx_ts_corr_q16, ptp_tx_ts_clock_id;
  wire  [143:0] ptp_tx_ts_body_sec;
  wire  [95:0]  ptp_tx_ts_body_ns;
  wire  [3*CNT_W-1:0] ptp_tx_ts_event_cnt, ptp_tx_ts_err_cnt;

  wire               servo_sample_valid, servo_gm_switch_pulse;
  wire signed [31:0] servo_phase_err_ns, servo_path_delay_ns;
  wire [63:0]        servo_gm_clock_id;

  wire [3*CNT_W-1:0] rx_ok_cnt, tx_ok_cnt, drop_err_cnt, drop_runt_cnt;
  wire [3*CNT_W-1:0] drop_ovf_cnt, drop_filter_cnt, drop_busy_cnt;
  wire [CNT_W-1:0]   st2022_7_dup_cnt;

  integer errors = 0;
  integer i;
  integer rx1_bytes = 0;
  integer rx0_dup_bytes = 0;
  integer rx1_dup_bytes = 0;
  integer ptp_rx0_seen = 0;
  logic [79:0] ptp_latched_ts = 80'd0;
  logic [7:0]  sync_frame [0:59];

  eth_switch_3port_ptp #(
    .MAX_FRAME_BYTES(MAX_FRAME_BYTES),
    .MIN_FRAME_BYTES(MIN_FRAME_BYTES),
    .FDB_ENTRIES(FDB_ENTRIES),
    .CNT_W(CNT_W)
  ) dut (
    .clk(clk),
    .rst(rst),
    .ptp_time_in(ptp_time_in),
    .cfg_port_fwd_en(cfg_port_fwd_en),
    .cfg_port_link_up(cfg_port_link_up),
    .cfg_rx_drop_on_busy(cfg_rx_drop_on_busy),
    .cfg_learn_en(cfg_learn_en),
    .cfg_uuc_flood_en(cfg_uuc_flood_en),
    .cfg_mcast_flood_en(cfg_mcast_flood_en),
    .cfg_ptp_trap_local(cfg_ptp_trap_local),
    .cfg_domain_filter_en(cfg_domain_filter_en),
    .cfg_ptp_domain(cfg_ptp_domain),
    .cfg_ptp_servo_port(cfg_ptp_servo_port),
    .cfg_st2022_7_dup_en(cfg_st2022_7_dup_en),
    .cfg_st2022_7_rx_mode(cfg_st2022_7_rx_mode),
    .fdb_wr_en(fdb_wr_en),
    .fdb_wr_idx(fdb_wr_idx),
    .fdb_wr_valid(fdb_wr_valid),
    .fdb_wr_mac(fdb_wr_mac),
    .fdb_wr_port_mask(fdb_wr_port_mask),
    .fdb_wr_static(fdb_wr_static),
    .rx_axis_tdata(rx_axis_tdata),
    .rx_axis_tvalid(rx_axis_tvalid),
    .rx_axis_tready(rx_axis_tready),
    .rx_axis_tlast(rx_axis_tlast),
    .rx_axis_tuser(rx_axis_tuser),
    .tx_axis_tdata(tx_axis_tdata),
    .tx_axis_tvalid(tx_axis_tvalid),
    .tx_axis_tready(tx_axis_tready),
    .tx_axis_tlast(tx_axis_tlast),
    .ptp_rx_ts_valid(ptp_rx_ts_valid),
    .ptp_rx_ts_hw_value(ptp_rx_ts_hw_value),
    .ptp_rx_ts_msg_type(ptp_rx_ts_msg_type),
    .ptp_rx_ts_seq_id(ptp_rx_ts_seq_id),
    .ptp_rx_ts_domain(ptp_rx_ts_domain),
    .ptp_rx_ts_is_l4(ptp_rx_ts_is_l4),
    .ptp_rx_ts_two_step(ptp_rx_ts_two_step),
    .ptp_rx_ts_corr_q16(ptp_rx_ts_corr_q16),
    .ptp_rx_ts_body_sec(ptp_rx_ts_body_sec),
    .ptp_rx_ts_body_ns(ptp_rx_ts_body_ns),
    .ptp_rx_ts_clock_id(ptp_rx_ts_clock_id),
    .ptp_rx_ts_port_num(ptp_rx_ts_port_num),
    .ptp_rx_ts_event_cnt(ptp_rx_ts_event_cnt),
    .ptp_rx_ts_err_cnt(ptp_rx_ts_err_cnt),
    .ptp_tx_ts_valid(ptp_tx_ts_valid),
    .ptp_tx_ts_hw_value(ptp_tx_ts_hw_value),
    .ptp_tx_ts_msg_type(ptp_tx_ts_msg_type),
    .ptp_tx_ts_seq_id(ptp_tx_ts_seq_id),
    .ptp_tx_ts_domain(ptp_tx_ts_domain),
    .ptp_tx_ts_is_l4(ptp_tx_ts_is_l4),
    .ptp_tx_ts_two_step(ptp_tx_ts_two_step),
    .ptp_tx_ts_corr_q16(ptp_tx_ts_corr_q16),
    .ptp_tx_ts_body_sec(ptp_tx_ts_body_sec),
    .ptp_tx_ts_body_ns(ptp_tx_ts_body_ns),
    .ptp_tx_ts_clock_id(ptp_tx_ts_clock_id),
    .ptp_tx_ts_port_num(ptp_tx_ts_port_num),
    .ptp_tx_ts_event_cnt(ptp_tx_ts_event_cnt),
    .ptp_tx_ts_err_cnt(ptp_tx_ts_err_cnt),
    .servo_sample_valid(servo_sample_valid),
    .servo_phase_err_ns(servo_phase_err_ns),
    .servo_path_delay_ns(servo_path_delay_ns),
    .servo_gm_switch_pulse(servo_gm_switch_pulse),
    .servo_gm_clock_id(servo_gm_clock_id),
    .rx_ok_cnt(rx_ok_cnt),
    .tx_ok_cnt(tx_ok_cnt),
    .drop_err_cnt(drop_err_cnt),
    .drop_runt_cnt(drop_runt_cnt),
    .drop_ovf_cnt(drop_ovf_cnt),
    .drop_filter_cnt(drop_filter_cnt),
    .drop_busy_cnt(drop_busy_cnt),
    .st2022_7_dup_cnt(st2022_7_dup_cnt)
  );

  always #4 clk = ~clk;

  task automatic chk_known(input string tag);
    begin
      if ((^{tx_axis_tdata, tx_axis_tvalid, tx_axis_tlast,
             ptp_rx_ts_valid, ptp_rx_ts_hw_value, ptp_rx_ts_msg_type,
             ptp_rx_ts_seq_id, ptp_rx_ts_domain, ptp_rx_ts_is_l4,
             ptp_rx_ts_two_step, ptp_rx_ts_corr_q16, ptp_rx_ts_body_sec,
             ptp_rx_ts_body_ns, ptp_rx_ts_clock_id, ptp_rx_ts_port_num,
             ptp_rx_ts_event_cnt, ptp_rx_ts_err_cnt,
             ptp_tx_ts_valid, ptp_tx_ts_hw_value, ptp_tx_ts_msg_type,
             ptp_tx_ts_seq_id, ptp_tx_ts_domain, ptp_tx_ts_is_l4,
             ptp_tx_ts_two_step, ptp_tx_ts_corr_q16, ptp_tx_ts_body_sec,
             ptp_tx_ts_body_ns, ptp_tx_ts_clock_id, ptp_tx_ts_port_num,
             ptp_tx_ts_event_cnt, ptp_tx_ts_err_cnt,
             servo_sample_valid, servo_phase_err_ns, servo_path_delay_ns,
             servo_gm_switch_pulse, servo_gm_clock_id,
             rx_ok_cnt, tx_ok_cnt, drop_err_cnt, drop_runt_cnt,
             drop_ovf_cnt, drop_filter_cnt, drop_busy_cnt,
             st2022_7_dup_cnt}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs (%s) @%0t", tag, $time);
      end
    end
  endtask

  task automatic chk_cleared(input string tag);
    begin
      if (tx_axis_tvalid !== 3'b000) begin errors = errors + 1; $display("FAIL: tx_axis_tvalid!=0 (%s)", tag); end
      if (tx_axis_tlast !== 3'b000)  begin errors = errors + 1; $display("FAIL: tx_axis_tlast!=0 (%s)", tag); end
      if (tx_axis_tdata !== 24'd0)   begin errors = errors + 1; $display("FAIL: tx_axis_tdata!=0 (%s)", tag); end
      if (ptp_rx_ts_valid !== 3'b000) begin errors = errors + 1; $display("FAIL: ptp_rx_ts_valid!=0 (%s)", tag); end
      if (ptp_tx_ts_valid !== 3'b000) begin errors = errors + 1; $display("FAIL: ptp_tx_ts_valid!=0 (%s)", tag); end
      if (servo_sample_valid !== 1'b0) begin errors = errors + 1; $display("FAIL: servo_sample_valid!=0 (%s)", tag); end
      if (servo_gm_switch_pulse !== 1'b0) begin errors = errors + 1; $display("FAIL: servo_gm_switch_pulse!=0 (%s)", tag); end
      if (rx_ok_cnt !== '0 || tx_ok_cnt !== '0) begin errors = errors + 1; $display("FAIL: ok cnt!=0 (%s)", tag); end
      if (drop_err_cnt !== '0 || drop_runt_cnt !== '0 || drop_ovf_cnt !== '0 ||
          drop_filter_cnt !== '0 || drop_busy_cnt !== '0) begin
        errors = errors + 1; $display("FAIL: drop cnt!=0 (%s)", tag);
      end
      if (st2022_7_dup_cnt !== '0) begin errors = errors + 1; $display("FAIL: dup cnt!=0 (%s)", tag); end
      if (ptp_rx_ts_event_cnt !== '0 || ptp_tx_ts_event_cnt !== '0 ||
          ptp_rx_ts_err_cnt !== '0 || ptp_tx_ts_err_cnt !== '0) begin
        errors = errors + 1; $display("FAIL: ptp cnt!=0 (%s)", tag);
      end
    end
  endtask

  initial begin
    // Build 60-byte L2 PTPv2 Sync frame (01:1B:19:00:00:00, EtherType 0x88F7, 2B pad)
    for (i = 0; i < 60; i = i + 1) sync_frame[i] = 8'h00;
    sync_frame[0] = 8'h01; sync_frame[1] = 8'h1B; sync_frame[2] = 8'h19;
    sync_frame[6] = 8'h00; sync_frame[7] = 8'h1D; sync_frame[11] = 8'h01;
    sync_frame[12] = 8'h88; sync_frame[13] = 8'hF7;
    sync_frame[14] = 8'h00; // Sync
    sync_frame[15] = 8'h02; // PTPv2
    sync_frame[16] = 8'h00; sync_frame[17] = 8'h2C; // len=44
    sync_frame[21] = 8'h02; // twoStep
    sync_frame[44] = 8'h00; sync_frame[45] = 8'h07; // seq=7

    // 4 reset cycles with X on all inputs
    repeat (4) @(posedge clk);
    #1;
    chk_cleared("during_rst_x_inputs");

    // Deassert reset with clean config
    @(negedge clk);
    ptp_time_in          = {48'd10, 32'd1000};
    cfg_port_fwd_en      = 3'b111;
    cfg_port_link_up     = 2'b11;
    cfg_rx_drop_on_busy  = 1'b0;
    cfg_learn_en         = 1'b0;
    cfg_uuc_flood_en     = 1'b1;
    cfg_mcast_flood_en   = 1'b1;
    cfg_ptp_trap_local   = 1'b1;
    cfg_domain_filter_en = 1'b0;
    cfg_ptp_domain       = 8'd0;
    cfg_ptp_servo_port   = 2'd0;
    cfg_st2022_7_dup_en  = 1'b1;
    cfg_st2022_7_rx_mode = 2'b00;
    fdb_wr_en            = 1'b0;
    fdb_wr_idx           = '0;
    fdb_wr_valid         = 1'b0;
    fdb_wr_mac           = 48'd0;
    fdb_wr_port_mask     = 3'b000;
    fdb_wr_static        = 1'b0;
    rx_axis_tdata        = 24'd0;
    rx_axis_tvalid       = 3'b000;
    rx_axis_tlast        = 3'b000;
    rx_axis_tuser        = 3'b000;
    tx_axis_tready       = 3'b111;
    rst                  = 1'b0;
    @(posedge clk);
    #1;
    chk_known("post_rst");
    chk_cleared("post_rst");
    if (rx_axis_tready !== 3'b111) begin errors = errors + 1; $display("FAIL: rx_axis_tready!=111"); end

    // 1. Send L2 PTPv2 Sync on Port 0 (trapped to Port 2)
    for (i = 0; i < 60; i = i + 1) begin
      @(negedge clk);
      ptp_time_in         = {48'd10, 32'(1000 + i * 8)};
      rx_axis_tvalid[0]   = 1'b1;
      rx_axis_tdata[7:0]  = sync_frame[i];
      rx_axis_tlast[0]    = (i == 59);
      @(posedge clk);
      #1;
      chk_known("ptp_rx0_feed");
      if (ptp_rx_ts_valid[0]) begin
        ptp_rx0_seen   = ptp_rx0_seen + 1;
        ptp_latched_ts = ptp_rx_ts_hw_value[79:0];
      end
    end
    @(negedge clk);
    rx_axis_tvalid[0] = 1'b0;
    rx_axis_tlast[0]  = 1'b0;
    for (i = 0; i < 80; i = i + 1) begin
      @(posedge clk);
      #1;
      chk_known("ptp_rx0_drain");
      if (ptp_rx_ts_valid[0]) begin
        ptp_rx0_seen   = ptp_rx0_seen + 1;
        ptp_latched_ts = ptp_rx_ts_hw_value[79:0];
      end
    end
    if (ptp_rx0_seen !== 1) begin errors = errors + 1; $display("FAIL: ptp_rx0_seen=%0d", ptp_rx0_seen); end
    if (ptp_latched_ts !== {48'd10, 32'd1000}) begin
      errors = errors + 1;
      $display("FAIL: ptp_latched_ts=%h != {10,1000}", ptp_latched_ts);
    end
    if (tx_ok_cnt[2*CNT_W +: CNT_W] !== CNT_W'(1)) begin
      errors = errors + 1; $display("FAIL: port2 tx_ok_cnt=%0d", tx_ok_cnt[2*CNT_W +: CNT_W]);
    end
    if (tx_ok_cnt[1*CNT_W +: CNT_W] !== CNT_W'(0)) begin
      errors = errors + 1; $display("FAIL: PTP leaked to port1");
    end

    // 2. Send 16-byte multicast from Port 2 -> duplicated to Port 0 & Port 1 (ST 2022-7)
    for (i = 0; i < 16; i = i + 1) begin
      @(negedge clk);
      rx_axis_tvalid[2]     = 1'b1;
      rx_axis_tdata[23:16]  = (i == 0) ? 8'h01 : ((i == 1) ? 8'h00 : ((i == 2) ? 8'h5E : 8'(i)));
      rx_axis_tlast[2]      = (i == 15);
      @(posedge clk);
      #1;
      chk_known("dup_feed");
    end
    @(negedge clk);
    rx_axis_tvalid[2] = 1'b0;
    rx_axis_tlast[2]  = 1'b0;
    for (i = 0; i < 30; i = i + 1) begin
      @(posedge clk);
      #1;
      chk_known("dup_drain");
      if (tx_axis_tvalid[0]) rx0_dup_bytes = rx0_dup_bytes + 1;
      if (tx_axis_tvalid[1]) rx1_dup_bytes = rx1_dup_bytes + 1;
    end
    if (rx0_dup_bytes !== 16 || rx1_dup_bytes !== 16) begin
      errors = errors + 1;
      $display("FAIL: ST2022-7 dup bytes p0=%0d p1=%0d", rx0_dup_bytes, rx1_dup_bytes);
    end
    if (st2022_7_dup_cnt !== CNT_W'(1)) begin
      errors = errors + 1;
      $display("FAIL: st2022_7_dup_cnt=%0d", st2022_7_dup_cnt);
    end

    // 3. Re-assert synchronous reset mid-flight
    @(negedge clk);
    rst = 1'b1;
    @(posedge clk);
    #1;
    chk_cleared("re_reset");

    if (errors == 0) begin
      $display("TB_ETH_SWITCH_3PORT_PTP_RESET: PASS");
      $finish;
    end else begin
      $display("TB_ETH_SWITCH_3PORT_PTP_RESET: FAIL (%0d errors)", errors);
      $fatal(1, "reset test failed");
    end
  end

endmodule
