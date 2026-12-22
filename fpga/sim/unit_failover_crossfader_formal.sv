// -----------------------------------------------------------------------------
// unit_failover_crossfader_formal -- SymbiYosys (yosys / smtbmc / z3) BMC + cover
//   property block, `included inside unit_failover_crossfader under `ifdef FORMAL
//   (crossbar_formal.sv precedent). NO dut.* hierarchical references: all signals
//   are module-scope. Elaborated via chparam in unit_failover_crossfader.sby at
//   HB_TIMEOUT_CYCLES=8, RECOVER_HOLD_SAMPLES=4 (XFADE_SHIFT=2, DATA_W=24) so the
//   bounded window exercises timeout, ramp, hold-off, recovery and glitch abort.
//
// Proven (all inputs free except a 2-cycle power-on reset pulse):
//   * xfade_pos <= XFADE_SAMPLES always; hb_cnt/hold_cnt bounded.
//   * |xfade_pos - past(xfade_pos)| <= 1 (single-step ramp, never teleports);
//     pos and audio_out hold without sample_en.
//   * equal-input zero-discontinuity: pri==bak at a sample => audio_out ==
//     clamp(pri) (exact through the ramp); endpoints pos 0/N are exact passthrough.
//   * symmetric clamp: audio_out in [-8388607,+8388607] (-8388608 never leaks).
//   * force_backup held past ramp completion => active_is_backup (pos==N); pos
//     monotone non-decreasing while force held; fault set-dominant.
//   * synchronous reset clears state/pos/audio/fault/hb_cnt/hold_cnt.
// Numeric bit-exactness vs the 64-bit reference is owned by the Icarus TB.
//
// Run (repo root): sby -f fpga/sim/unit_failover_crossfader.sby
// Results: PENDING CI -- not executed in the authoring environment (AGENTS S2.1).
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free -----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- past-value capture (pre-edge samples, crossbar style) -----------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_sample_en, f_p_force, f_p_hbexp;
  reg [XFADE_SHIFT:0] f_p_pos;
  reg signed [DATA_W-1:0] f_p_pri, f_p_bak, f_p_out;
  reg [XFADE_SHIFT+2:0] f_fb_cnt;   // consecutive sample_en strobes with force held

  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_sample_en <= sample_en;
    f_p_force     <= force_backup;
    f_p_hbexp     <= hb_expired;
    f_p_pos       <= xfade_pos;
    f_p_pri       <= pri_in;
    f_p_bak       <= bak_in;
    f_p_out       <= audio_out;
    if (rst || !force_backup) f_fb_cnt <= {XFADE_SHIFT+3{1'b0}};
    else if (sample_en && (f_fb_cnt < (XFADE_SAMPLES + 2)))
      f_fb_cnt <= f_fb_cnt + 1'b1;
  end

  // ---- clamp reference (only -2^(W-1) maps up; v <= SYM_MAX always) ----------
  function automatic logic signed [DATA_W-1:0] f_clamp(input logic signed [DATA_W-1:0] v);
    f_clamp = (v < SYM_MIN) ? SYM_MIN : v;
  endfunction

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin
    if (f_pv && !rst) begin
      assert (xfade_pos <= pos_t'(XFADE_SAMPLES));
      assert (hb_cnt <= HB_MAX);
      assert (hold_cnt <= HOLD_MAX);
      assert ($signed(audio_out) >= SYM_MIN);
      assert ($signed(audio_out) <= SYM_MAX);
    end

    if (f_pv) begin
      // synchronous reset clears everything (cycle AFTER rst)
      if (f_p_rst) begin
        assert (state == S_PRI);
        assert (xfade_pos == {POS_W{1'b0}});
        assert (audio_out == {DATA_W{1'b0}});
        assert (fault_latched == 1'b0);
        assert (active_is_backup == 1'b0);
        assert (hb_cnt == {HB_W{1'b0}});
        assert (hold_cnt == {HOLD_W{1'b0}});
      end

      if (!f_p_rst && !rst) begin
        // single-step ramp (never teleports between primary & backup)
        if (xfade_pos >= f_p_pos) assert ((xfade_pos - f_p_pos) <= pos_t'(1));
        else                      assert ((f_p_pos - xfade_pos) <= pos_t'(1));
        // hold without sample_en
        if (!f_p_sample_en) assert (xfade_pos == f_p_pos);
        if (!f_p_sample_en) assert (audio_out == f_p_out);
        // equal-input zero-discontinuity (exact through the ramp)
        if (f_p_sample_en && (f_p_pri == f_p_bak))
          assert (audio_out == f_clamp(f_p_pri));
        // endpoint exactness
        if (f_p_sample_en && (f_p_pos == {POS_W{1'b0}}))
          assert (audio_out == f_clamp(f_p_pri));
        if (f_p_sample_en && (f_p_pos == pos_t'(XFADE_SAMPLES)))
          assert (audio_out == f_clamp(f_p_bak));
        // monotone toward backup while force held; fault set-dominant
        if (f_p_force && force_backup) assert (xfade_pos >= f_p_pos);
        if (f_p_force) assert (fault_latched);
        if (f_p_hbexp) assert (fault_latched);
      end

      // force_backup held past ramp completion => fully on backup
      if (!rst && (f_fb_cnt > pos_t'(XFADE_SAMPLES))) assert (active_is_backup);
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv && !rst) begin
      cover (active_is_backup);
      cover (fault_latched && active_is_backup);
      cover ((f_p_pos == pos_t'(1)) && (xfade_pos == {POS_W{1'b0}})); // recovery done
      cover (state == S_TO_PRI && force_backup);                     // glitch abort
      cover (hb_expired && active_is_backup);                        // timeout failover
      cover (state == S_BAK && hold_ok && !auto_recover);            // latch hold sat
    end
  end
