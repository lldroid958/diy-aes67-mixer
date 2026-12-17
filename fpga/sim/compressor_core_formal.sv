// -----------------------------------------------------------------------------
// compressor_core_formal — SymbiYosys formal property block (`included inside
//                          compressor_core under `ifdef FORMAL).
//
// Contract : fpga/golden/contracts/compressor.yaml (frozen_gate_a1_passed)
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md — §5 independent
//            (zero-tolerance) structural assertions: handshakes, reset state,
//            bypass freeze/clamp, and double-buffer atomicity.
//
// Proven scope (control plane only — NOT numeric datapath equivalence):
//   (a) synchronous reset clears gr_env, r_gr, p_rms, r_p, y_out, gr_meter,
//       sat_flag, y_valid, pend, act_det, sh_det, and act[0..7]/sh[0..7]
//   (b) AXI-Stream: x_ready == (~y_valid)|y_ready; 1-deep output holds under
//       stall; no output appears without a prior in_fire
//   (c) bypass: recursive state + residues frozen, gr_meter==0, sat_flag==0,
//       y_out == symmetric-clamped x_in (-8388608 -> -8388607)
//   (d) atomic double buffer: param_we writes shadow only (never act); commit
//       sets pend; all 8 words + detector transfer at once on in_fire && pend;
//       act never tears (changes only on the atomic consume)
//   (e) covers: in_fire, bypass, commit during active stream, stall/release
//
// Run (repo root; artifacts under build/, AGENTS.md §2.3):
//   python3 fpga/sim/gen_comp_luts.py
//   sby --prefix build/comp_formal -f fpga/sim/compressor_core.sby prove cover
// -----------------------------------------------------------------------------

  // $past is undefined in the first formal cycle; guard every sampled check with
  // f_past_valid (and !$initstate). No initial-reset assumption is required: all
  // properties below hold from ANY state (they are 1-step RTL consequences).
  reg f_past_valid = 1'b0;
  always @(posedge clk)
    f_past_valid <= 1'b1;

  // ---------------------------------------------------------------------------
  // Scalar properties
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    // (b) combinational ready invariant — holds every cycle, even during reset
    a_ready: assert (x_ready == ((~y_valid) | y_ready));

    if (f_past_valid && !$initstate) begin
      // (a) synchronous reset clears every state / stream / buffer register
      if ($past(rst)) begin
        a_rst_gr_env:   assert (gr_env   == 25'sd0);
        a_rst_r_gr:     assert (r_gr     == 32'sd0);
        a_rst_p_rms:    assert (p_rms    == 48'sd0);
        a_rst_r_p:      assert (r_p      == 32'sd0);
        a_rst_y_out:    assert (y_out    == 24'sd0);
        a_rst_gr_meter: assert (gr_meter == 25'sd0);
        a_rst_sat_flag: assert (sat_flag == 1'b0);
        a_rst_y_valid:  assert (y_valid  == 1'b0);
        a_rst_pend:     assert (pend     == 1'b0);
        a_rst_act_det:  assert (act_det  == 1'b0);
        a_rst_sh_det:   assert (sh_det   == 1'b0);
      end

      // (b) backpressure: a stalled, valid output holds steady on the next cycle
      if ($past(y_valid && !y_ready && !rst)) begin
        a_stall_valid: assert (y_valid);
        a_stall_y_out: assert ($stable(y_out));
        a_stall_gr:    assert ($stable(gr_meter));
        a_stall_sat:   assert ($stable(sat_flag));
      end

      // (b) no output is emitted without a prior in_fire
      if ($rose(y_valid))
        a_no_spurious: assert ($past(in_fire && !rst));

      // (c) delay-matched bypass: state + residues frozen, meter/flag zero,
      //     y_out equals the symmetric-clamped input from the fire cycle
      if ($past(in_fire && bypass && !rst)) begin
        a_byp_gr_env: assert ($stable(gr_env));
        a_byp_r_gr:   assert ($stable(r_gr));
        a_byp_p_rms:  assert ($stable(p_rms));
        a_byp_r_p:    assert ($stable(r_p));
        a_byp_meter:  assert (gr_meter == 25'sd0);
        a_byp_sat:    assert (sat_flag == 1'b0);
        a_byp_data:   assert (y_out == (($past(x_in) == -24'sd8388608)
                                        ? -24'sd8388607 : $past(x_in)));
      end

      // (d) pend: set by commit (priority), cleared only by atomic consume,
      //     otherwise held
      if ($past(param_commit && !rst))
        a_commit_pend:  assert (pend);
      if ($past(!param_commit && in_fire && pend && !rst))
        a_consume_pend: assert (!pend);
      if ($past(!param_commit && !(in_fire && pend) && !rst))
        a_pend_hold:    assert ($stable(pend));

      // (d) detector flag transfers atomically with the words
      if ($past(!(in_fire && pend) && !rst))
        a_act_det_hold: assert ($stable(act_det));
      if ($past(in_fire && pend && !rst))
        a_act_det_snap: assert (act_det == $past(sh_det));

      // (d) shadow detector written with each we, else held
      if ($past(param_we && !rst))
        a_sh_det_wr:   assert (sh_det == $past(param_det));
      if ($past(!param_we && !rst))
        a_sh_det_idle: assert ($stable(sh_det));
    end
  end

  // ---------------------------------------------------------------------------
  // Per-word double-buffer properties (act[0..7] / sh[0..7])
  // ---------------------------------------------------------------------------
  genvar g;
  generate
    for (g = 0; g < 8; g = g + 1) begin : g_word
      localparam logic [2:0] GIDX = g;
      always @(posedge clk) begin
        if (f_past_valid && !$initstate) begin
          // (a) reset clears both parameter buffers
          if ($past(rst)) begin
            a_rst_act: assert (act[g] == 32'sd0);
            a_rst_sh:  assert (sh[g]  == 32'sd0);
          end

          // (d) param_we never writes act directly: act holds unless atomic consume
          if ($past(!(in_fire && pend) && !rst))
            a_act_hold: assert ($stable(act[g]));

          // (d) atomic snapshot: on in_fire && pend every word takes shadow value
          if ($past(in_fire && pend && !rst))
            a_act_snap: assert (act[g] == $past(sh[g]));

          // (d) a shadow write updates only the addressed word; others hold
          if ($past(param_we && !rst)) begin
            if ($past(param_addr) == GIDX)
              a_sh_wr:   assert (sh[g] == $past(param_wdata));
            else
              a_sh_hold: assert ($stable(sh[g]));
          end

          // (d) shadow holds when not written
          if ($past(!param_we && !rst))
            a_sh_idle: assert ($stable(sh[g]));
        end
      end
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // (e) Cover points
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst) begin
      c_in_fire:       cover (in_fire);
      c_bypass:        cover (in_fire && bypass);
      c_commit_stream: cover (param_commit && in_fire);
      c_commit_active: cover (param_commit && y_valid);
      c_consume:       cover (in_fire && pend);
      c_stall:         cover (y_valid && !y_ready);
    end
    if (f_past_valid && !$initstate) begin
      c_stall_hold:    cover ($past(y_valid && !y_ready && !rst)
                              && y_valid && !y_ready);
      c_stall_release: cover ($past(y_valid && !y_ready && !rst)
                              && y_valid && y_ready);
      c_bypass_active: cover ($past(in_fire && !bypass && !rst)
                              && in_fire && bypass);
    end
  end
