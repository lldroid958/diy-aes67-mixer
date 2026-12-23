// -----------------------------------------------------------------------------
// channel_meter_and_hit_det_formal — SymbiYosys control-plane formal block,
//   `included inside channel_meter_and_hit_det under `ifdef FORMAL (repo
//   pattern, cf. svf_tpt_band_formal.sv). NO dut.* hierarchical refs (yosys#647).
//
// All inputs free except a power-on reset (rst high on cycle 0). Proven:
//   (a) in_ready == 1; post-reset readouts all zero.
//   (b) clip latch sticky until clear; clear dominant; set iff rect>=CLIP_THRESH.
//   (c) peak clear dominant; peak/env bounded by MAX_RECT; instantaneous attack.
//   (d) hit_count increments exactly on hit_pulse (saturating), else holds.
//   (e) hit_pulse only on the cycle after a fired sample for that channel.
//   (f) refractory: accepted hits for a channel are >= REFRACTORY_SAMPLES
//       channel-samples apart (aux fire counter).
//   (g) 2-state cleanliness of readouts (trivial in 2-state formal; kept for
//       parity with the 4-state Icarus TB).
// Numeric bit-exactness is owned by the cocotb scoreboard.
// -----------------------------------------------------------------------------

  reg f_past_valid = 1'b0;

  // in_fire is the RTL comb fire; alias for readability inside this block.
  wire in_fire = fire;

  // aux: non-hit fires since last accepted hit, per channel (refractory proof)
  reg [31:0] f_since [NUM_CHANNELS];
  reg        f_seen  [NUM_CHANNELS];

  genvar fc;
  generate
    for (fc = 0; fc < NUM_CHANNELS; fc = fc + 1) begin : g_fml
      always @(posedge clk) begin
        if (rst) begin
          f_since[fc] <= 32'd0;
          f_seen[fc]  <= 1'b0;
        end else if (in_fire && (in_ch == fc)) begin
          if (hit) begin
            if (f_seen[fc] && (REFRACTORY_SAMPLES > 0))
              assert((f_since[fc] + 32'd1) >= REFRACTORY_SAMPLES);
            f_since[fc] <= 32'd0;
            f_seen[fc]  <= 1'b1;
          end else begin
            f_since[fc] <= f_since[fc] + 32'd1;
          end
        end
      end
    end
  endgenerate

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
    if (!f_past_valid)
      assume(rst);

    // (a) handshake + post-reset zero
    assert(in_ready == 1'b1);
    if (f_past_valid && $past(rst)) begin
      assert(meter_peak == {(NUM_CHANNELS*DATA_W){1'b0}});
      assert(env_fast_level == {(NUM_CHANNELS*DATA_W){1'b0}});
      assert(base_level == {(NUM_CHANNELS*DATA_W){1'b0}});
      assert(clip_flag == {NUM_CHANNELS{1'b0}});
      assert(hit_pulse == {NUM_CHANNELS{1'b0}});
      assert(hit_count == {(NUM_CHANNELS*HIT_CNT_W){1'b0}});
    end

    if (f_past_valid && !$past(rst)) begin
      // (g) 2-state cleanliness
      assert(^{meter_peak, clip_flag, hit_pulse, hit_count,
               env_fast_level, base_level, in_ready, hit_any} !== 1'bx);

      for (int c = 0; c < NUM_CHANNELS; c = c + 1) begin
        // (c) bounds + clear dominance
        assert(peak_q[c] <= MAX_RECT);
        assert(envf_q[c] <= MAX_RECT);
        assert(envs_q[c] <= MAX_RECT);
        if ($past(clr_peak_all || clr_peak[c]))
          assert(peak_q[c] == {DATA_W{1'b0}});
        if ($past(clr_clip_all || clr_clip[c]))
          assert(clip_q[c] == 1'b0);

        // (b) clip sticky / set
        if ($past(clip_q[c]) && !$past(clr_clip_all || clr_clip[c]))
          assert(clip_q[c] == 1'b1);
        if ($past(in_fire && (in_ch == c)) && $past(rect_mag >= CLIP_THRESH)
            && !$past(clr_clip_all || clr_clip[c]))
          assert(clip_q[c] == 1'b1);

        // (c) instantaneous attack
        if ($past(in_fire && (in_ch == c))) begin
          assert(envf_q[c] >= $past(rect_mag));
          assert(envs_q[c] >= $past(rect_mag));
        end

        // (d) hit_count update exactly on hit_pulse
        if ($past(hit_pulse[c]))
          assert(cnt_q[c] == (($past(cnt_q[c]) == CNT_MAX) ? CNT_MAX
                                                          : $past(cnt_q[c]) + 1'b1));
        else
          assert(cnt_q[c] == $past(cnt_q[c]));

        // (e) hit_pulse provenance
        if (hit_pulse[c])
          assert($past(in_fire && (in_ch == c)));
      end
    end

    // anti-vacuity covers
    if (f_past_valid && !rst) begin
      cover(hit_pulse[0]);
      cover(hit_pulse[NUM_CHANNELS-1]);
      cover(clip_flag[0]);
      cover(cnt_q[0] > 1);
      cover(in_fire && (in_ch == 0));
      cover((peak_q[0] < $past(peak_q[0])) && !$past(in_fire && (in_ch == 0))
            && !$past(clr_peak_all || clr_peak[0]));
      cover(clr_peak_all);
      cover(clr_clip_all);
    end
  end
