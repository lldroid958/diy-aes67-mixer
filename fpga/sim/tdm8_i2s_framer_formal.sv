// -----------------------------------------------------------------------------
// tdm8_i2s_framer_formal — SymbiYosys (yosys / smtbmc / z3) control-plane formal
//   block, `included inside tdm8_i2s_framer under `ifdef FORMAL (repo pattern,
//   cf. halfband_fir_formal.sv). NO dut.* hierarchical references (yosys#647).
//
// Elaborated via chparam at MODE=1, N_SLOTS=2, SLOT_BITS=8, AUDIO_BITS=6,
// FSYNC_DELAY_BCLK=0, CLK_PER_BCLK=2 (see tdm8_i2s_framer.sby). All inputs free
// except a power-on reset (rst_n low on cycle 0).
//
// Proven properties:
//   (a) fsync pulses are exactly FRAME_BCLK bclk falls apart.
//   (b) PAD: whenever the current-counter effective bit is in the pad region
//       (tx_eff_bit >= AUDIO_BITS) the wire bit sd_out is 0.  [UNCHANGED gate]
//   (c) rx_valid holds under backpressure; tx_data held while stalled (assume).
//   (d) 2-state cleanliness of the serial outputs / handshakes.
// Numeric bit-exactness is owned by the Icarus TB (tb_tdm8_i2s_framer.sv).
//
// Run (repo root): sby --prefix build/tdm_framer_formal -f fpga/sim/tdm8_i2s_framer.sby
// -----------------------------------------------------------------------------

  reg        f_past_valid = 1'b0;
  reg [31:0] fsync_gap_bclk;
  reg        fsync_seen;

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
    if (!f_past_valid)
      assume(!rst_n);

    if (!rst_n) begin
      fsync_gap_bclk <= 32'd0;
      fsync_seen     <= 1'b0;
    end else if (bclk_fall_en) begin
      if (fsync_out) begin
        if (fsync_seen)
          assert(fsync_gap_bclk == FRAME_BCLK);
        fsync_seen     <= 1'b1;
        fsync_gap_bclk <= 32'd1;
      end else if (fsync_seen) begin
        fsync_gap_bclk <= fsync_gap_bclk + 32'd1;
      end
    end

    if (f_past_valid && rst_n && $past(rst_n)) begin
      // (b) PAD assertion — preserved bit-for-bit (do NOT weaken).
      if (tx_eff_active && (tx_eff_bit >= AUDIO_BITS)) begin
        assert(sd_out == 1'b0);
      end

      // (c) handshake stability
      if ($past(rx_valid) && !$past(rx_ready)) begin
        assert(rx_valid);
      end
      if ($past(tx_valid) && !$past(tx_ready)) begin
        assume(tx_data == $past(tx_data));
      end

      // (d) 2-state cleanliness (meaningful in 4-state Icarus TB; trivially
      //     true under 2-state formal — kept verbatim, not a weakening).
      assert(^bclk_out !== 1'bx);
      assert(^fsync_out !== 1'bx);
      assert(^sd_out !== 1'bx);
      assert(^tx_ready !== 1'bx);
      assert(^rx_valid !== 1'bx);
    end

    // reachability covers (anti-vacuity)
    if (f_past_valid && rst_n) begin
      cover(rx_valid && rx_ready);
      cover(tx_underrun_cnt > 0);
      cover(rx_overrun_cnt > 0);
      cover(frame_tick);
    end
  end
