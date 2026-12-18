// -----------------------------------------------------------------------------
// crossbar_formal — SymbiYosys (yosys / smtbmc / z3) control-plane formal block
//                   (`included inside tdm_crossbar_router under `ifdef FORMAL).
//
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (formal on control
//            logic: reset, handshakes, atomic double-buffer commit, ramp/counter
//            bounds). Contract: fpga/golden/contracts/tdm_crossbar_router.yaml.
//
// Proven properties (all inputs free except a 2-cycle power-on reset pulse and
// legal route addressing; elaborated at N_SRC=2, N_DST=2, RAMP_SAMPLES=4, SEQ=1
// via chparam in tdm_crossbar_router.sby):
//   (a) synchronous reset clears active + prev + shadow tables, x_frame, ramp
//       counter, loaded/pend, sequencer, accumulator, stream regs; x_ready -> 1.
//   (b) AXI-Stream: x_ready == (state==IDLE)&((~y_valid)|y_ready); y_valid/y_out/
//       sat_flag hold under backpressure; occupancy f_owed == presented +
//       sequencer-owed (<=1) proves NO drop / NO dup (1 output per accepted frame).
//   (c) atomic double-buffer commit: swap ONLY at a frame-acceptance edge with
//       pend; ALL act words <- shadow, ALL prev words <- old act (or shadow on
//       the no-ramp reset load) in ONE cycle; loaded set; k restarts at 1 (or 0);
//       pend priority == route_commit; otherwise act/prev/loaded stable.
//       Shadow writable ANY cycle (single-word write, all others stable).
//   (d) ramp/counter bounds: k <= RAMP-1, d < N_DST, s < N_SRC, ccnt <= SEQ-1;
//       k advances ONLY at frame completion (exact settle to 0 => endpoint
//       exact); effective gain word within [min,max] of (prev,target), == target
//       when settled, CONSTANT for untouched words; all table words >= 0.
//       Output frame registered in ONE cycle (frame-atomic), hard_mute zeroes it.
//
// Scope: control plane + REAL ramp gain-word interpolation over an abstracted
// MAC datapath (anyseq), proven for ALL arithmetic outputs. Bit-exactness /
// sat_flag fidelity / the |acc| < 2^47 no-wrap claim are owned by Gate A2/B1
// (test_tier1_crossbar.py) + the contract L1 proof. Per-sample crossfade step
// bound / monototonicity under legal commit spacing (>= RAMP) are Tier-1/Tier-2
// (the model asserts spacing); the properties here hold for ANY commit timing.
//
// Run (repo root): sby --prefix build/crossbar_formal -f fpga/sim/tdm_crossbar_router.sby
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- legality assumptions (address range only; commit timing is FREE) -----
  always @(posedge clk) begin
    assume (route_dst < N_DST);
    assume (route_src < N_SRC);
  end

  // ---- ramp advance reference (no `return`: Yosys read -formal compatible) --
  function automatic logic [KW-1:0] f_k_adv(input logic [KW-1:0] kk);
    f_k_adv = (!RAMP_EN || kk == {KW{1'b0}}) ? {KW{1'b0}} :
              (kk >= K_LAST)                 ? {KW{1'b0}} : kk + 1'b1;
  endfunction

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_inf, f_p_outf, f_p_pend, f_p_loaded, f_p_state;
  reg f_p_yv, f_p_yr, f_p_rwe, f_p_rc, f_p_hm, f_p_seqd;
  reg [DSTW-1:0] f_p_d, f_p_rd;
  reg [SRCW-1:0] f_p_s, f_p_rs;
  reg [CCW-1:0]  f_p_cc;
  reg [KW-1:0]   f_p_k;
  reg [31:0]     f_p_rw;
  reg [N_DST*DW-1:0] f_p_yo;
  reg [N_DST-1:0]    f_p_sf;
  reg signed [DW-1:0] f_p_ys;
  reg                 f_p_ss;
  reg signed [DW-1:0] f_p_yw  [0:N_DST-1];
  reg                 f_p_sw  [0:N_DST-1];
  reg signed [DW-1:0] f_p_xf  [0:N_SRC-1];
  reg signed [DW-1:0] f_p_xcl [0:N_SRC-1];
  reg [31:0] f_p_act  [0:N_DST-1][0:N_SRC-1];
  reg [31:0] f_p_prev [0:N_DST-1][0:N_SRC-1];
  reg [31:0] f_p_sh   [0:N_DST-1][0:N_SRC-1];
  reg [7:0] f_cnt_in = 8'd0, f_cnt_out = 8'd0, f_owed = 8'd0, f_swaps = 8'd0;

  always @(posedge clk) begin
    f_pv      <= 1'b1;
    f_p_rst   <= rst;
    f_p_inf   <= in_fire;
    f_p_outf  <= out_fire;
    f_p_pend  <= pend;
    f_p_loaded<= loaded;
    f_p_state <= state;
    f_p_yv    <= y_valid;
    f_p_yr    <= y_ready;
    f_p_rwe   <= route_we;
    f_p_rc    <= route_commit;
    f_p_hm    <= hard_mute;
    f_p_seqd  <= seq_done;
    f_p_d     <= d;
    f_p_s     <= s;
    f_p_cc    <= ccnt;
    f_p_k     <= k;
    f_p_rd    <= route_dst;
    f_p_rs    <= route_src;
    f_p_rw    <= route_wdata[31] ? 32'd0 : route_wdata;
    f_p_yo    <= y_out;
    f_p_sf    <= sat_flag;
    f_p_ys    <= y_final;
    f_p_ss    <= sat_final;
    for (int dd = 0; dd < N_DST; dd++) begin
      f_p_yw[dd] <= y_work[dd];
      f_p_sw[dd] <= sat_work[dd];
      for (int ss = 0; ss < N_SRC; ss++) begin
        f_p_act[dd][ss]  <= g_act[dd][ss];
        f_p_prev[dd][ss] <= g_prev[dd][ss];
        f_p_sh[dd][ss]   <= g_sh[dd][ss];
      end
    end
    for (int ss = 0; ss < N_SRC; ss++) begin
      f_p_xf[ss]  <= x_frame[ss];
      f_p_xcl[ss] <= x_clamped[ss];
    end
    if (rst) begin
      f_cnt_in  <= 8'd0;
      f_cnt_out <= 8'd0;
      f_owed    <= 8'd0;
      f_swaps   <= 8'd0;
    end else begin
      f_cnt_in  <= f_cnt_in  + (in_fire  ? 8'd1 : 8'd0);
      f_cnt_out <= f_cnt_out + (out_fire ? 8'd1 : 8'd0);
      f_owed    <= f_owed + (in_fire ? 8'd1 : 8'd0) - (out_fire ? 8'd1 : 8'd0);
      if (in_fire && pend && f_swaps < 8'd3) f_swaps <= f_swaps + 8'd1;
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin

    // (b) combinational ready equation — holds every cycle (pure assign).
    assert (x_ready == ((state == S_IDLE) & ((~y_valid) | y_ready)));
    assert (f_pv || f_init_cnt == 2'd0);

    // (d) counter / index / word bounds + (b) occupancy invariant (post-reset).
    if (f_pv && !rst) begin
      assert (d < N_DST);
      assert (s < N_SRC);
      assert (ccnt <= CC_LAST);
      assert (k <= K_LAST);
      assert (!(state == S_RUN && y_valid));
      assert (f_owed <= 8'd1);
      assert (f_owed == ((y_valid ? 8'd1 : 8'd0) + ((state == S_RUN) ? 8'd1 : 8'd0)));
      assert (f_cnt_in == f_cnt_out + f_owed);
      for (int dd = 0; dd < N_DST; dd++)
        for (int ss = 0; ss < N_SRC; ss++) begin
          assert (!g_act[dd][ss][31]);
          assert (!g_prev[dd][ss][31]);
          assert (!g_sh[dd][ss][31]);
        end
      // (d) REAL ramp gain-word interpolation bounds at the live crosspoint.
      if (state == S_RUN) begin
        assert (!g_eff[31]);
        if (k == {KW{1'b0}}) begin
          assert (g_eff == g_act[d][s]);                 // settled => EXACT target
        end else if (g_act[d][s] >= g_prev[d][s]) begin
          assert (g_eff >= g_prev[d][s] && g_eff <= g_act[d][s]);
        end else begin
          assert (g_eff <= g_prev[d][s] && g_eff >= g_act[d][s]);
        end
        if (g_prev[d][s] == g_act[d][s])
          assert (g_eff == g_act[d][s]);                 // untouched => CONSTANT
      end
    end

    if (f_pv) begin
      // (a) synchronous reset clears everything (cycle AFTER rst).
      if (f_p_rst) begin
        assert (state == S_IDLE);
        assert (loaded == 1'b0);
        assert (pend == 1'b0);
        assert (d == {DSTW{1'b0}});
        assert (s == {SRCW{1'b0}});
        assert (ccnt == {CCW{1'b0}});
        assert (k == {KW{1'b0}});
        assert (acc == 48'sd0);
        assert (y_out == {N_DST*DW{1'b0}});
        assert (sat_flag == {N_DST{1'b0}});
        assert (y_valid == 1'b0);
        for (int dd = 0; dd < N_DST; dd++) begin
          assert (y_work[dd] == 24'sd0);
          assert (sat_work[dd] == 1'b0);
          for (int ss = 0; ss < N_SRC; ss++) begin
            assert (g_act[dd][ss] == 32'd0);
            assert (g_prev[dd][ss] == 32'd0);
            assert (g_sh[dd][ss] == 32'd0);
          end
        end
        for (int ss = 0; ss < N_SRC; ss++) assert (x_frame[ss] == 24'sd0);
      end

      if (!f_p_rst) begin
        // (b) hold under backpressure.
        if (f_p_yv && !f_p_yr) begin
          assert (y_valid == 1'b1);
          assert (y_out == f_p_yo);
          assert (sat_flag == f_p_sf);
        end

        // (c) ATOMIC double-buffer commit at the frame-acceptance edge.
        if (f_p_inf && f_p_pend) begin
          for (int dd = 0; dd < N_DST; dd++)
            for (int ss = 0; ss < N_SRC; ss++) begin
              assert (g_act[dd][ss] == f_p_sh[dd][ss]);
              assert (g_prev[dd][ss] == (f_p_loaded ? f_p_act[dd][ss] : f_p_sh[dd][ss]));
            end
          assert (loaded == 1'b1);
          assert (k == ((f_p_loaded && RAMP_EN) ? K_ONE : {KW{1'b0}}));
          assert (pend == f_p_rc);                       // commit priority over clear
          assert (state == S_RUN);
        end else begin
          for (int dd = 0; dd < N_DST; dd++)
            for (int ss = 0; ss < N_SRC; ss++) begin
              assert (g_act[dd][ss] == f_p_act[dd][ss]);
              assert (g_prev[dd][ss] == f_p_prev[dd][ss]);
            end
          assert (loaded == f_p_loaded);
          assert (k == (f_p_seqd ? f_k_adv(f_p_k) : f_p_k));
        end

        // (c) shadow writable ANY cycle: single-word write, all others stable.
        if (f_p_rwe) begin
          for (int dd = 0; dd < N_DST; dd++)
            for (int ss = 0; ss < N_SRC; ss++) begin
              if (dd == int'(f_p_rd) && ss == int'(f_p_rs))
                assert (g_sh[dd][ss] == f_p_rw);
              else
                assert (g_sh[dd][ss] == f_p_sh[dd][ss]);
            end
        end else begin
          for (int dd = 0; dd < N_DST; dd++)
            for (int ss = 0; ss < N_SRC; ss++) assert (g_sh[dd][ss] == f_p_sh[dd][ss]);
        end

        // (c)+(d) output frame registered in ONE cycle; stable otherwise.
        if (!f_p_seqd) begin
          assert (y_out == f_p_yo);
          assert (sat_flag == f_p_sf);
        end else begin
          assert (y_valid == 1'b1);
          assert (state == S_IDLE);
          if (f_p_hm) begin
            assert (y_out == {N_DST*DW{1'b0}});
            assert (sat_flag == {N_DST{1'b0}});
          end else begin
            for (int dd = 0; dd < N_DST; dd++) begin
              assert (y_out[dd*DW +: DW] == ((dd == N_DST-1) ? f_p_ys : f_p_yw[dd]));
              assert (sat_flag[dd] == ((dd == N_DST-1) ? f_p_ss : f_p_sw[dd]));
            end
          end
        end
        assert (y_valid == (f_p_seqd ? 1'b1
                            : ((f_p_state == S_IDLE && f_p_outf) ? 1'b0 : f_p_yv)));

        // (d) input frame latch on acceptance, hold otherwise.
        if (f_p_inf) begin
          for (int ss = 0; ss < N_SRC; ss++) assert (x_frame[ss] == f_p_xcl[ss]);
          assert (state == S_RUN);
          assert (d == {DSTW{1'b0}});
          assert (s == {SRCW{1'b0}});
          assert (ccnt == {CCW{1'b0}});
        end else begin
          for (int ss = 0; ss < N_SRC; ss++) assert (x_frame[ss] == f_p_xf[ss]);
        end

        // (d) sequencer dwell / advance (dst-major crosspoint scan).
        if (f_p_state == S_RUN && !f_p_seqd) begin
          assert (state == S_RUN);
          assert (y_valid == 1'b0);
          if (f_p_cc == CC_LAST) begin
            if (f_p_s == SRC_LAST) begin
              assert (d == f_p_d + 1'b1);
              assert (s == {SRCW{1'b0}});
              assert (ccnt == {CCW{1'b0}});
            end else begin
              assert (s == f_p_s + 1'b1);
              assert (d == f_p_d);
              assert (ccnt == {CCW{1'b0}});
            end
          end else begin
            assert (ccnt == f_p_cc + 1'b1);
            assert (d == f_p_d);
            assert (s == f_p_s);
          end
        end
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv) begin
      cover (f_p_inf && f_p_pend && !f_p_loaded);        // no-ramp reset load
      cover (f_p_inf && f_p_pend && f_p_loaded);         // ramp commit swap
      cover (f_p_state == S_RUN && f_p_k == K_LAST && RAMP_EN); // ramp endpoint approach
      cover (f_p_seqd);                                  // frame completion
      cover (f_p_yv && !f_p_yr);                         // backpressure hold
      cover (f_p_rst && f_p_yv);                         // reset aborts pending
      cover (f_p_rwe && f_p_state == S_RUN);             // shadow write while busy
      cover (f_p_rc && f_p_state == S_RUN);              // commit pulse while busy
      cover (f_p_seqd && f_p_hm);                        // hard-mute frame
      cover (f_swaps >= 8'd2);                           // two commits in window
    end
  end
