// -----------------------------------------------------------------------------
// tdm8_i2s_framer_formal -- SymbiYosys (yosys / smtbmc / z3) property block,
//   `included INSIDE tdm8_i2s_framer under `ifdef FORMAL (repo convention:
//   svf_tpt_band / compressor_core / halfband_fir / tdm_crossbar_router /
//   ptp_vcxo_pi_servo). No module wrapper, no dut.* hierarchical references
//   (yosys#647): bclk_fall_en / tx_eff_active / tx_eff_bit are directly in scope.
//
// Elaboration parameters are pinned by tdm8_i2s_framer.sby via chparam:
// MODE=1, N_SLOTS=2, SLOT_BITS=8, AUDIO_BITS=6, FSYNC_DELAY_BCLK=0,
// CLK_PER_BCLK=2, CNT_W=32 (FRAME_BCLK=16).
// -----------------------------------------------------------------------------

  logic f_past_valid = 1'b0;
  int   fsync_gap_bclk;
  logic fsync_seen;

  always_ff @(posedge clk) begin
    f_past_valid <= 1'b1;
    if (!f_past_valid)
      assume(!rst_n);

    if (!rst_n) begin
      fsync_gap_bclk <= 0;
      fsync_seen     <= 1'b0;
    end else if (bclk_fall_en) begin
      if (fsync_out) begin
        if (fsync_seen)
          assert(fsync_gap_bclk == FRAME_BCLK);
        fsync_seen     <= 1'b1;
        fsync_gap_bclk <= 1;
      end else if (fsync_seen) begin
        fsync_gap_bclk <= fsync_gap_bclk + 1;
      end
    end

    if (f_past_valid && rst_n && $past(rst_n)) begin
      if (tx_eff_active && (tx_eff_bit >= AUDIO_BITS)) begin
        assert(sd_out == 1'b0);
      end

      if ($past(rx_valid) && !$past(rx_ready)) begin
        assert(rx_valid);
      end
      if ($past(tx_valid) && !$past(tx_ready)) begin
        assume(tx_data == $past(tx_data));
      end

      assert(^bclk_out !== 1'bx);
      assert(^fsync_out !== 1'bx);
      assert(^sd_out !== 1'bx);
      assert(^tx_ready !== 1'bx);
      assert(^rx_valid !== 1'bx);
    end

    if (f_past_valid && rst_n) begin
      cover(rx_valid && rx_ready);
      cover(tx_underrun_cnt > 0);
      cover(rx_overrun_cnt > 0);
      cover(frame_tick);
    end
  end
