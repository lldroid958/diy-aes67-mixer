// -----------------------------------------------------------------------------
// eth_switch_3port_ptp_formal -- SymbiYosys (smtbmc bitwuzla) bmc + prove +
// cover properties, `included inside eth_switch_3port_ptp under `ifdef FORMAL.
// Elaborated at MAX_FRAME_BYTES=64, MIN_FRAME_BYTES=14, FDB_ENTRIES=2, CNT_W=4.
//
// Proves:
//   * Synchronous reset clears TX valid/last/data, buffers, PTP/servo pulses,
//     and all telemetry counters.
//   * AXI-Stream TX stability under backpressure on all 3 ports.
//   * Split-horizon loop prevention: never forwards a frame back to its own
//     ingress port (ing_pending_mask[s][s]==0 and tx_src_port[e]!=e).
//   * Buffer ownership mutual exclusion: ing_full[s] and ing_in_frame[s] are
//     never simultaneously asserted (no overwrite while draining).
//   * Frame length & read/write pointer bounds across all 3 ports.
//   * Saturating counters are strictly monotone (never wrap).
//   * Covers are strictly gated post-reset (f_pv && f_init_cnt == 2'd2 && !rst && !f_p_rst).
// -----------------------------------------------------------------------------

  // Free-input reset policy: rst high first 2 cycles, then free.
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_pv = 1'b0;
  reg f_p_rst;
  reg [2:0]  f_p_tx_tvalid, f_p_tx_tready, f_p_tx_tlast;
  reg [23:0] f_p_tx_tdata;
  reg [3*CNT_W-1:0] f_p_rx_ok, f_p_tx_ok, f_p_drop_err, f_p_drop_runt;
  reg [3*CNT_W-1:0] f_p_drop_ovf, f_p_drop_filt, f_p_drop_busy;
  reg [CNT_W-1:0]   f_p_dup;

  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_tx_tvalid <= tx_axis_tvalid;
    f_p_tx_tready <= tx_axis_tready;
    f_p_tx_tlast  <= tx_axis_tlast;
    f_p_tx_tdata  <= tx_axis_tdata;
    f_p_rx_ok     <= rx_ok_cnt;
    f_p_tx_ok     <= tx_ok_cnt;
    f_p_drop_err  <= drop_err_cnt;
    f_p_drop_runt <= drop_runt_cnt;
    f_p_drop_ovf  <= drop_ovf_cnt;
    f_p_drop_filt <= drop_filter_cnt;
    f_p_drop_busy <= drop_busy_cnt;
    f_p_dup       <= st2022_7_dup_cnt;
  end

  integer f_p;
  always @(posedge clk) begin
    if (f_pv && f_p_rst) begin
      assert (tx_axis_tvalid == 3'b000);
      assert (tx_axis_tlast == 3'b000);
      assert (tx_axis_tdata == 24'd0);
      assert (ing_full == 3'b000);
      assert (ing_in_frame == 3'b000);
      assert (tx_active == 3'b000);
      assert (ptp_rx_ts_valid == 3'b000);
      assert (ptp_tx_ts_valid == 3'b000);
      assert (servo_sample_valid == 1'b0);
      assert (servo_gm_switch_pulse == 1'b0);
      assert (rx_ok_cnt == '0);
      assert (tx_ok_cnt == '0);
      assert (drop_err_cnt == '0);
      assert (drop_runt_cnt == '0);
      assert (drop_ovf_cnt == '0);
      assert (drop_filter_cnt == '0);
      assert (drop_busy_cnt == '0);
      assert (st2022_7_dup_cnt == '0);
    end

    if (f_pv && !f_p_rst && !rst) begin
      // AXI-Stream TX stability under backpressure on all 3 ports
      for (f_p = 0; f_p < 3; f_p = f_p + 1) begin
        if (f_p_tx_tvalid[f_p] && !f_p_tx_tready[f_p]) begin
          assert (tx_axis_tvalid[f_p] == 1'b1);
          assert (tx_axis_tdata[f_p*8 +: 8] == f_p_tx_tdata[f_p*8 +: 8]);
          assert (tx_axis_tlast[f_p] == f_p_tx_tlast[f_p]);
        end

        // Saturating counters are strictly monotone (never wrap)
        assert (rx_ok_cnt[f_p*CNT_W +: CNT_W] >= f_p_rx_ok[f_p*CNT_W +: CNT_W]);
        assert (tx_ok_cnt[f_p*CNT_W +: CNT_W] >= f_p_tx_ok[f_p*CNT_W +: CNT_W]);
        assert (drop_err_cnt[f_p*CNT_W +: CNT_W] >= f_p_drop_err[f_p*CNT_W +: CNT_W]);
        assert (drop_runt_cnt[f_p*CNT_W +: CNT_W] >= f_p_drop_runt[f_p*CNT_W +: CNT_W]);
        assert (drop_ovf_cnt[f_p*CNT_W +: CNT_W] >= f_p_drop_ovf[f_p*CNT_W +: CNT_W]);
        assert (drop_filter_cnt[f_p*CNT_W +: CNT_W] >= f_p_drop_filt[f_p*CNT_W +: CNT_W]);
        assert (drop_busy_cnt[f_p*CNT_W +: CNT_W] >= f_p_drop_busy[f_p*CNT_W +: CNT_W]);
      end
      assert (st2022_7_dup_cnt >= f_p_dup);
    end

    // Structural invariants (induction helpers)
    if (f_pv && !rst) begin
      for (f_p = 0; f_p < 3; f_p = f_p + 1) begin
        // Buffer ownership mutex: never write and drain the same port buffer
        assert (!(ing_full[f_p] && ing_in_frame[f_p]));
        assert (!(ing_full[f_p] && (ing_pending_mask[f_p] == 3'b000)));
        // Split-horizon: source port never forwards back to itself
        assert (!ing_full[f_p] || !ing_pending_mask[f_p][f_p]);
        // Frame length and write index bounds
        assert (ing_wr_len[f_p] <= MAX_LEN);
        if (ing_full[f_p]) begin
          assert (ing_frame_len[f_p] >= MIN_LEN);
          assert (ing_frame_len[f_p] <= MAX_LEN);
        end
        // Active egress invariants
        if (tx_active[f_p]) begin
          assert (tx_src_port[f_p] < 2'd3);
          assert (tx_src_port[f_p] != 2'(f_p));
          assert (ing_full[tx_src_port[f_p]]);
          assert (ing_pending_mask[tx_src_port[f_p]][f_p]);
          assert (tx_rd_idx[f_p] < ing_frame_len[tx_src_port[f_p]]);
        end
      end
      // At most one egress port drains from itself -> never
      assert (tx_src_port[0] != 2'd0 || !tx_active[0]);
      assert (tx_src_port[1] != 2'd1 || !tx_active[1]);
      assert (tx_src_port[2] != 2'd2 || !tx_active[2]);
    end

    // Cover goals (post-reset only; prevents vacuous initial-state hits)
    if (f_pv && (f_init_cnt == 2'd2) && !rst && !f_p_rst) begin
      cover (tx_ok_cnt[1*CNT_W +: CNT_W] == CNT_W'(1));
      cover (st2022_7_dup_cnt == CNT_W'(1));
      cover (tx_active[0] && tx_active[1]);
      cover (drop_err_cnt[0 +: CNT_W] == CNT_W'(1));
      cover (drop_runt_cnt[0 +: CNT_W] == CNT_W'(1));
      cover (drop_filter_cnt[0 +: CNT_W] == CNT_W'(1));
      cover (drop_busy_cnt[0 +: CNT_W] == CNT_W'(1));
    end
  end
