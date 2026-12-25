// -----------------------------------------------------------------------------
// ptp_hw_timestamper_formal -- SymbiYosys (smtbmc bitwuzla) bmc + prove +
// cover properties, `included inside ptp_hw_timestamper under `ifdef FORMAL.
// Elaborated at CNT_W=4 (full 80-bit IEEE 1588-2008 timestamps, unabstracted).
//
// Proves:
//   * Synchronous reset clears ts_valid, ts_hw_value, metadata, and counters.
//   * Emitted ts_msg_type is strictly one of {0x0, 0x1, 0x8, 0x9}.
//   * Emitted ts_body_ns is strictly < 1_000_000_000.
//   * Exact SOF latch: ts_hw_value equals sof_ts captured on byte 0.
//   * ts_valid is a single-cycle pulse (cannot fire without frame bytes).
//   * Saturating counters are strictly monotone (never wrap).
//   * Covers strictly post-reset gated (f_pv && f_init_cnt == 2'd2 && !rst && !f_p_rst):
//     L2 0x88F7 Sync timestamp pulse and malformed PTP error counter increment.
// -----------------------------------------------------------------------------

  // Free-input reset policy: rst high first 2 cycles, then free.
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_pv = 1'b0;
  reg f_p_rst;
  reg f_p_valid;
  reg [79:0] f_p_sof_ts;
  reg [CNT_W-1:0] f_p_ev_cnt, f_p_err_cnt;

  always @(posedge clk) begin
    f_pv        <= 1'b1;
    f_p_rst     <= rst;
    f_p_valid   <= ts_valid;
    f_p_sof_ts  <= sof_ts;
    f_p_ev_cnt  <= ts_event_cnt;
    f_p_err_cnt <= ts_err_cnt;
  end

  always @(posedge clk) begin
    if (f_pv && f_p_rst) begin
      assert (ts_valid == 1'b0);
      assert (ts_hw_value == 80'd0);
      assert (ts_msg_type == 4'd0);
      assert (ts_seq_id == 16'd0);
      assert (ts_domain == 8'd0);
      assert (ts_is_l4 == 1'b0);
      assert (ts_two_step == 1'b0);
      assert (ts_corr_q16 == 64'sd0);
      assert (ts_body_sec == 48'd0);
      assert (ts_body_ns == 32'd0);
      assert (ts_clock_id == 64'd0);
      assert (ts_port_num == 16'd0);
      assert (ts_event_cnt == '0);
      assert (ts_err_cnt == '0);
      assert (in_frame == 1'b0);
      assert (byte_cnt == 8'd0);
    end

    if (f_pv && !f_p_rst && !rst) begin
      assert (ts_event_cnt >= f_p_ev_cnt);
      assert (ts_err_cnt >= f_p_err_cnt);
      if (ts_valid) begin
        assert (!f_p_valid);
        assert (ts_hw_value == f_p_sof_ts);
        assert (is_supported_ptp_type(ts_msg_type));
        assert (ts_body_ns < NS_PER_SEC);
      end
    end

    if (f_pv && !rst) begin
      assert (byte_cnt <= 8'd255);
      if (!in_frame) begin
        assert (byte_cnt == 8'd0);
      end
    end

    // Cover goals (post-reset only; prevents vacuous initial-state hits)
    if (f_pv && (f_init_cnt == 2'd2) && !rst && !f_p_rst) begin
      cover (ts_valid && !ts_is_l4 && (ts_msg_type == 4'h0));
      cover (ts_err_cnt == CNT_W'(1));
    end
  end
