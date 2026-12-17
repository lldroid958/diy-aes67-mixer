// -----------------------------------------------------------------------------
// svf_tpt_band_formal — SymbiYosys (yosys / smtbmc / z3) control-plane formal
//                       block (`included inside svf_tpt_band under `ifdef FORMAL).
//
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (formal on control
//            logic: reset, handshakes, double-buffer atomicity — docs/11 §3).
// Contract : fpga/golden/contracts/biquad_cascade.yaml (frozen_gate_a1_passed).
//
// Proven properties (all inputs free except a 2-cycle power-on reset pulse):
//   (a) synchronous reset clears s1, s2, y_out, sat_flag, y_valid, BOTH coeff
//       banks (sh/act + ftypes) and pend; x_ready returns to 1.
//   (b) AXI-Stream: x_ready == (~y_valid)|y_ready; y_valid/y_out/sat_flag hold
//       under backpressure; every accepted sample produces exactly one output
//       (occupancy invariant cnt_in - cnt_out == y_valid => no drop / no dup).
//   (c) bypass freezes s1/s2, outputs the (clamped) x_in delayed by exactly one
//       accepted sample, and forces sat_flag = 0.
//   (d) atomic commit: act changes ONLY on in_fire&&pend and then equals the
//       ENTIRE shadow packet (8 words + ftype) at once (no mid-sample tearing);
//       a sample accepted in the commit cycle itself still uses the OLD act;
//       the new packet applies only to handshakes strictly after the commit
//       edge; shadow writes touch only the addressed word.
//
// Scope: Formal covers the control plane only (reset / AXI-Stream / bypass /
// commit atomicity) over an abstracted datapath, proven for all arithmetic
// outputs. Arithmetic bit-exactness, sat_flag fidelity, and the width/no-wrap
// claim are owned by Gate A2/B1 (test_tier1_svf.py) and the sandbox width audit.
//
// Run (repo root):  sby -f fpga/sim/svf_tpt_band.sby
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst forced high for the first 2 cycles, then
  //      fully free (so mid-stream resets are exercised in BMC *and* induction).
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg        f_pv = 1'b0;
  reg        f_p_rst, f_p_in_fire, f_p_out_fire, f_p_bypass, f_p_commit, f_p_we, f_p_pend;
  reg        f_p_yv, f_p_yr, f_p_sat;
  reg signed [DW-1:0] f_p_x, f_p_y;
  reg signed [SW-1:0] f_p_s1, f_p_s2;
  reg [2:0]  f_p_addr, f_p_ft, f_p_act_ft, f_p_sh_ft;
  reg signed [CW-1:0] f_p_wdata;
  reg signed [CW-1:0] f_p_act [0:7];
  reg signed [CW-1:0] f_p_sh  [0:7];
  reg [7:0]  f_cnt_in = 8'd0, f_cnt_out = 8'd0;

  always @(posedge clk) begin
    f_pv         <= 1'b1;
    f_p_rst      <= rst;
    f_p_in_fire  <= in_fire;
    f_p_out_fire <= out_fire;
    f_p_bypass   <= bypass;
    f_p_commit   <= coef_commit;
    f_p_we       <= coef_we;
    f_p_pend     <= pend;
    f_p_yv       <= y_valid;
    f_p_yr       <= y_ready;
    f_p_sat      <= sat_flag;
    f_p_x        <= xw_c[DW-1:0];
    f_p_y        <= y_out;
    f_p_s1       <= s1;
    f_p_s2       <= s2;
    f_p_addr     <= coef_addr;
    f_p_ft       <= coef_ftype;
    f_p_wdata    <= coef_wdata;
    f_p_act_ft   <= act_ft;
    f_p_sh_ft    <= sh_ft;
    for (int i = 0; i < 8; i++) begin
      f_p_act[i] <= act[i];
      f_p_sh[i]  <= sh[i];
    end
    // sample counters mirror reset-abort (reset legally drops a pending sample)
    if (rst) begin
      f_cnt_in  <= 8'd0;
      f_cnt_out <= 8'd0;
    end else begin
      f_cnt_in  <= f_cnt_in  + (in_fire  ? 8'd1 : 8'd0);
      f_cnt_out <= f_cnt_out + (out_fire ? 8'd1 : 8'd0);
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin

    // (b) combinational ready equation — holds in every cycle (pure assign).
    assert (x_ready == ((~y_valid) | y_ready));

    // (b) no-drop / no-dup occupancy invariant (post-reset).
    if (f_pv && !rst)
      assert ((f_cnt_in - f_cnt_out) == (y_valid ? 8'd1 : 8'd0));

    if (f_pv) begin
      // (a) synchronous reset clears everything (checked the cycle AFTER rst).
      if (f_p_rst) begin
        assert (s1 == {SW{1'b0}});
        assert (s2 == {SW{1'b0}});
        assert (y_out == {DW{1'b0}});
        assert (sat_flag == 1'b0);
        assert (y_valid  == 1'b0);
        assert (x_ready  == 1'b1);
        assert (pend == 1'b0);
        assert (sh_ft  == 3'd0);
        assert (act_ft == 3'd0);
        for (int i = 0; i < 8; i++) begin
          assert (sh[i]  == {CW{1'b0}});
          assert (act[i] == {CW{1'b0}});
        end
      end

      // transition properties (only when the t->t+1 edge was NOT a reset)
      if (!f_p_rst) begin
        // (b) hold under backpressure: valid + payload stable until ready.
        if (f_p_yv && !f_p_yr) begin
          assert (y_valid  == 1'b1);
          assert (y_out    == f_p_y);
          assert (sat_flag == f_p_sat);
        end
        // (b) every accepted sample registers an output next cycle.
        if (f_p_in_fire) assert (y_valid == 1'b1);
        // (b) draining without a new input clears valid (no duplicate).
        if (f_p_out_fire && !f_p_in_fire) assert (y_valid == 1'b0);
        // (b) idle/stall cycles never corrupt payload or state.
        if (!f_p_in_fire && !f_p_out_fire) begin
          assert (y_valid  == f_p_yv);
          assert (y_out    == f_p_y);
          assert (sat_flag == f_p_sat);
        end
        if (!f_p_in_fire) begin
          assert (s1 == f_p_s1);
          assert (s2 == f_p_s2);
        end

        // (c) bypass: state frozen, clamped x delayed 1 accepted sample, flag 0.
        if (f_p_in_fire && f_p_bypass) begin
          assert (s1       == f_p_s1);
          assert (s2       == f_p_s2);
          assert (y_out    == f_p_x);
          assert (sat_flag == 1'b0);
          assert (y_valid  == 1'b1);
        end

        // (d) active bank changes ONLY atomically on in_fire && pend.
        if (f_p_in_fire && f_p_pend) begin
          for (int i = 0; i < 8; i++) assert (act[i] == f_p_sh[i]);
          assert (act_ft == f_p_sh_ft);
        end else begin
          for (int i = 0; i < 8; i++) assert (act[i] == f_p_act[i]);
          assert (act_ft == f_p_act_ft);
        end

        // (d) pend FSM: commit sets; consuming handshake clears; commit wins.
        if (f_p_commit)                     assert (pend == 1'b1);
        else if (f_p_in_fire && f_p_pend)   assert (pend == 1'b0);
        else                                assert (pend == f_p_pend);

        // (d) a sample accepted in the commit cycle (no prior pend) keeps OLD
        //     act this edge; the new packet is armed for the NEXT handshake.
        if (f_p_in_fire && f_p_commit && !f_p_pend) begin
          for (int i = 0; i < 8; i++) assert (act[i] == f_p_act[i]);
          assert (pend == 1'b1);
        end

        // (d) shadow writes touch only the addressed word (+ ftype).
        if (f_p_we) begin
          assert (sh_ft == f_p_ft);
          for (int i = 0; i < 8; i++) begin
            if (i == f_p_addr) assert (sh[i] == f_p_wdata);
            else               assert (sh[i] == f_p_sh[i]);
          end
        end else begin
          assert (sh_ft == f_p_sh_ft);
          for (int i = 0; i < 8; i++) assert (sh[i] == f_p_sh[i]);
        end
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv) begin
      cover (f_p_in_fire && f_p_commit && !f_p_pend);   // commit coincident with accept
      cover (f_p_in_fire && f_p_pend);                  // consume a pending commit
      cover (f_p_yv && !f_p_yr);                        // backpressure hold
      cover (f_p_in_fire && f_p_bypass);                // bypassed acceptance
      cover (f_p_rst && f_p_yv);                        // reset aborts pending output
      cover (f_p_we && f_p_in_fire);                    // shadow write during traffic
      cover (pend && f_p_in_fire && f_p_commit);        // re-commit while consuming
    end
  end
