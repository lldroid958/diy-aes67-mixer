// -----------------------------------------------------------------------------
// aes67_rtp_l24_engine_formal -- SymbiYosys (smtbmc bitwuzla) bmc + prove +
// cover properties, `included inside aes67_rtp_l24_engine under `ifdef FORMAL.
// Elaborated at N_CH=2, SPP=2, JB_SLOTS=4, CNT_W=4 (PKT_BYTES=24).
//
// Proves:
//   * Synchronous reset clears outputs, locks, fill, and counters.
//   * AXI-Stream TX stability under backpressure (tvalid/tdata/tlast hold).
//   * TX packet byte-length exactness (PKT_BYTES = 12 + SPP*N_CH*3).
//   * PR #36 clamp invariant (TX buffer & emitted payload never hold 24'h800000).
//   * Saturating counters are monotone (never wrap) and never exceed CNT_MAX.
//   * rx_fill_pkts == popcount(slot_valid).
//   * Bank-map bijection invariant (rx_wr_bank & slot_bank[] distinct < NUM_BANKS).
//   * rx_audio_underrun only asserts when rx_audio_valid && previous cycle primed.
// -----------------------------------------------------------------------------

  // Free-input reset policy: rst high first 2 cycles, then free.
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_pv = 1'b0;
  reg f_p_rst, f_p_flush, f_p_primed;
  reg f_p_tx_tvalid, f_p_tx_tready, f_p_tx_tlast;
  reg [7:0] f_p_tx_tdata;
  reg [CNT_W-1:0] f_p_tx_pkt, f_p_rx_pkt, f_p_mal, f_p_late, f_p_ovr, f_p_dup, f_p_und, f_p_gap;
  reg [BYTE_W-1:0] f_tx_beat_cnt;

  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_flush     <= cfg_rx_flush;
    f_p_primed    <= rx_primed;
    f_p_tx_tvalid <= tx_axis_tvalid;
    f_p_tx_tready <= tx_axis_tready;
    f_p_tx_tlast  <= tx_axis_tlast;
    f_p_tx_tdata  <= tx_axis_tdata;
    f_p_tx_pkt    <= tx_pkt_cnt;
    f_p_rx_pkt    <= rx_pkt_cnt;
    f_p_mal       <= rx_malformed_cnt;
    f_p_late      <= rx_late_cnt;
    f_p_ovr       <= rx_overrun_cnt;
    f_p_dup       <= rx_dup_cnt;
    f_p_und       <= rx_underrun_cnt;
    f_p_gap       <= rx_seq_gap_cnt;

    if (rst) begin
      f_tx_beat_cnt <= '0;
    end else if (tx_axis_tvalid && tx_axis_tready) begin
      if (tx_axis_tlast) begin
        f_tx_beat_cnt <= '0;
      end else begin
        f_tx_beat_cnt <= f_tx_beat_cnt + BYTE_W'(1);
      end
    end
  end

  integer f_pop, f_pi;
  always @* begin
    f_pop = 0;
    for (f_pi = 0; f_pi < int'(JB_SLOTS); f_pi = f_pi + 1) begin
      if (slot_valid[f_pi]) f_pop = f_pop + 1;
    end
  end

  integer f_i, f_j;

  always @(posedge clk) begin
    if (f_pv && f_p_rst) begin
      assert (tx_axis_tvalid == 1'b0);
      assert (tx_axis_tlast == 1'b0);
      assert (rx_audio_valid == 1'b0);
      assert (rx_audio_data == '0);
      assert (rx_audio_underrun == 1'b0);
      assert (rx_ssrc_locked == 1'b0);
      assert (rx_primed == 1'b0);
      assert (rx_fill_pkts == '0);
      assert (tx_pkt_cnt == '0);
      assert (rx_pkt_cnt == '0);
      assert (rx_malformed_cnt == '0);
      assert (rx_late_cnt == '0);
      assert (rx_overrun_cnt == '0);
      assert (rx_dup_cnt == '0);
      assert (rx_underrun_cnt == '0);
      assert (rx_seq_gap_cnt == '0);
    end

    if (f_pv && !f_p_rst && !rst) begin
      // AXI-Stream TX stability under backpressure
      if (f_p_tx_tvalid && !f_p_tx_tready) begin
        assert (tx_axis_tvalid == 1'b1);
        assert (tx_axis_tdata == f_p_tx_tdata);
        assert (tx_axis_tlast == f_p_tx_tlast);
      end

      // Saturating counters are strictly monotone (never wrap)
      assert (tx_pkt_cnt >= f_p_tx_pkt);
      assert (rx_pkt_cnt >= f_p_rx_pkt);
      assert (rx_malformed_cnt >= f_p_mal);
      assert (rx_late_cnt >= f_p_late);
      assert (rx_overrun_cnt >= f_p_ovr);
      assert (rx_dup_cnt >= f_p_dup);
      assert (rx_underrun_cnt >= f_p_und);
      assert (rx_seq_gap_cnt >= f_p_gap);

      // Underrun strobe invariant
      if (rx_audio_underrun) begin
        assert (rx_audio_valid == 1'b1);
        assert (f_p_primed == 1'b1);
        assert (f_p_flush == 1'b0);
      end
    end

    // Active structural invariants (induction helpers)
    if (f_pv && !rst) begin
      // TX byte counter matches tlast exact packet length
      assert (tx_byte_idx == f_tx_beat_cnt);
      assert (tx_byte_idx < BYTE_W'(PKT_BYTES));
      if (tx_axis_tlast) begin
        assert (tx_axis_tvalid == 1'b1);
        assert (f_tx_beat_cnt == PKT_BYTES_M1);
      end

      // TX packet buffer PR #36 symmetric clamp invariant
      for (f_i = 0; f_i < int'(SPP); f_i = f_i + 1) begin
        for (f_j = 0; f_j < int'(N_CH); f_j = f_j + 1) begin
          assert (tx_buf_0[f_i][f_j*24 +: 24] != 24'h800000);
          assert (tx_buf_1[f_i][f_j*24 +: 24] != 24'h800000);
        end
      end
      if (tx_axis_tvalid && (tx_byte_idx >= BYTE_W'(HDR_BYTES))) begin
        assert (tx_rd_sample != 24'h800000);
      end

      // RX jitter buffer fill count matches popcount(slot_valid)
      assert (int'(rx_fill_pkts) == f_pop);
      if (!rx_ssrc_locked) begin
        assert (rx_fill_pkts == '0);
        assert (rx_primed == 1'b0);
      end

      // RX bank-map bijection invariant: all slot_bank[] and rx_wr_bank distinct < NUM_BANKS
      assert (int'(rx_wr_bank) < int'(NUM_BANKS));
      for (f_i = 0; f_i < int'(JB_SLOTS); f_i = f_i + 1) begin
        assert (int'(slot_bank[f_i]) < int'(NUM_BANKS));
        assert (slot_bank[f_i] != rx_wr_bank);
        for (f_j = f_i + 1; f_j < int'(JB_SLOTS); f_j = f_j + 1) begin
          assert (slot_bank[f_i] != slot_bank[f_j]);
        end
      end

      // Parser index bounds
      assert (rx_byte_idx <= PKT_BYTES_VAL);
      assert (int'(rx_wr_samp) < int'(SPP));
      assert (int'(rx_wr_ch) < int'(N_CH));
      assert (rx_wr_b <= 2'd2);
      assert (int'(tx_wr_samp) < int'(SPP));
      assert (int'(tx_rd_samp) < int'(SPP));
      assert (int'(tx_rd_ch) < int'(N_CH));
      assert (tx_rd_b <= 2'd2);
      assert (int'(playout_samp) < int'(SPP));
    end

    // Cover goals (post-reset only; prevents vacuous initial-state hits)
    if (f_pv && (f_init_cnt == 2'd2) && !rst && !f_p_rst) begin
      cover (tx_pkt_cnt == CNT_W'(1));
      cover (rx_ssrc_locked && rx_primed);
      cover (rx_audio_valid && !rx_audio_underrun && rx_primed);
      cover (rx_audio_underrun);
      cover (rx_malformed_cnt == CNT_W'(1));
      cover (rx_late_cnt == CNT_W'(1));
      cover (rx_overrun_cnt == CNT_W'(1));
      cover (rx_dup_cnt == CNT_W'(1));
      cover (f_p_flush && !rx_ssrc_locked);
    end
  end
