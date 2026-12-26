// -----------------------------------------------------------------------------
// insert_tap_router_formal — SymbiYosys (yosys / smtbmc / z3) formal properties
//                            for insert_tap_router (`included under `ifdef FORMAL).
//
// Elaborated at N_CH=4, DW=8, ID_W=3, ALLOW_EXT_SELF_ID=0 via chparam in
// insert_tap_router.sby (all 4-channel cycles of length 1..4 are checked
// exhaustively; DW is control-independent and shrunk purely for SMT speed).
//
// Proven properties:
//   (a) Synchronous reset clears active patch tables, stream registers, send
//       taps, guard FSM state, fault flags, and reject_count; ready outputs = 1.
//   (b) Guard soundness — NO direct self-loop in active table (all channels,
//       all non-reset cycles, regardless of bypass/ext_rt).
//   (c) Guard soundness — NO zero-delay cycle of length 1, 2, 3, or 4 in the
//       active table (including combinations of insert dst->src edges and
//       bus_zd edges), proven inductively via exact BFS frontier invariants.
//   (d) Reject / fault latch semantics: fault_reject_pulse implies fault_latched,
//       fault_code != FAULT_NONE, no active-table mutation, and reject_count
//       increment (saturating). Reject wins over fault_clear.
//   (e) Active-table stability: active entries mutate ONLY on rst or
//       commit_ok_pulse (and only for cand_chan).
//   (f) Delay-matched bypass & AXI-Stream invariants:
//       - pre_ready / post_ready independent of bypass and tap_post
//       - dsp_out / dsp_valid and y_out / y_valid hold under backpressure
//       - bypass / disabled / opposite-tap passes dry input verbatim
//       - active matching tap with insert_ret_valid==1 passes insert_ret_data
//       - active matching tap with insert_ret_valid==0 fails safe to dry input
//   (g) Reachability covers for valid pre/post commits, self-loop reject,
//       2-hop cycle reject, 3-hop cycle reject, 4-hop cycle reject, external
//       round-trip acceptance, live bypass under backpressure, fault clear.
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- past-value capture ----------------------------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_busy, f_p_self_err, f_p_cfg_fire, f_p_cfg_ok;
  reg f_p_fclear, f_p_flat, f_p_pre_fire, f_p_dsp_fire, f_p_post_fire, f_p_y_fire;
  reg f_p_dsp_v, f_p_dsp_r, f_p_y_v, f_p_y_r;
  reg [STEPW-1:0] f_p_step;
  reg [CHW-1:0]   f_p_cand_ch;
  reg [15:0]      f_p_rcnt;
  reg [N_CH-1:0]  f_p_reach;
  reg [N_CH*DW-1:0] f_p_dsp_out, f_p_y_out, f_p_dsp_next, f_p_y_next;
  reg [N_CH*DW-1:0] f_p_pre_in, f_p_post_in, f_p_ret_data;
  reg [N_CH-1:0]    f_p_byp, f_p_ret_v;
  reg             f_p_act_en   [0:N_CH-1];
  reg             f_p_act_tp   [0:N_CH-1];
  reg             f_p_act_ext  [0:N_CH-1];
  reg [ID_W-1:0]  f_p_act_dst  [0:N_CH-1];
  reg [ID_W-1:0]  f_p_act_src  [0:N_CH-1];
  reg [N_CH-1:0]  f_p_act_bzd  [0:N_CH-1];
  reg             f_p_cand_en, f_p_cand_tp, f_p_cand_ext;
  reg [ID_W-1:0]  f_p_cand_dst, f_p_cand_src;
  reg [N_CH-1:0]  f_p_cand_bzd;

  // ---- active and candidate zero-delay edge matrices (combinational) ---------
  logic [N_CH-1:0] f_e_act  [0:N_CH-1];
  logic [N_CH-1:0] f_e_cand [0:N_CH-1];
  logic            f_u_en, f_u_ext, f_v_en, f_v_ext;
  logic [ID_W-1:0] f_u_dst, f_v_src;
  logic [N_CH-1:0] f_u_bzd;
  always_comb begin
    f_u_en  = 1'b0; f_u_ext = 1'b0; f_v_en = 1'b0; f_v_ext = 1'b0;
    f_u_dst = '0;   f_v_src = '0;   f_u_bzd = '0;
    for (int u = 0; u < N_CH; u = u + 1) begin
      f_e_act[u]  = '0;
      f_e_cand[u] = '0;
      for (int v = 0; v < N_CH; v = v + 1) begin
        f_e_act[u][v] = act_bus_zd[u][v]
                      | (act_en[u] & (~act_ext_rt[u]) & act_en[v] & (~act_ext_rt[v])
                         & (act_dst_id[u] == act_src_id[v]));
        f_u_en  = (u == int'(cand_chan)) ? cand_en     : act_en[u];
        f_u_ext = (u == int'(cand_chan)) ? cand_ext_rt : act_ext_rt[u];
        f_u_dst = (u == int'(cand_chan)) ? cand_dst_id : act_dst_id[u];
        f_u_bzd = (u == int'(cand_chan)) ? cand_bus_zd : act_bus_zd[u];
        f_v_en  = (v == int'(cand_chan)) ? cand_en     : act_en[v];
        f_v_ext = (v == int'(cand_chan)) ? cand_ext_rt : act_ext_rt[v];
        f_v_src = (v == int'(cand_chan)) ? cand_src_id : act_src_id[v];
        f_e_cand[u][v] = f_u_bzd[v]
                       | (f_u_en & (~f_u_ext) & f_v_en & (~f_v_ext) & (f_u_dst == f_v_src));
      end
    end
  end

  // ---- exact BFS reachability reference for inductive proof (up to N_CH hops)
  logic [N_CH-1:0] f_ref_r [0:N_CH-1];
  always_comb begin
    for (int k = 0; k < N_CH; k = k + 1) f_ref_r[k] = '0;
    for (int u = 0; u < N_CH; u = u + 1) begin
      if (u == int'(cand_chan)) f_ref_r[0] = f_e_cand[u];
    end
    for (int k = 1; k < N_CH; k = k + 1) begin
      f_ref_r[k] = f_ref_r[k-1];
      for (int u = 0; u < N_CH; u = u + 1) begin
        if (f_ref_r[k-1][u]) f_ref_r[k] = f_ref_r[k] | f_e_cand[u];
      end
    end
  end

  // ---- active-graph cycle detectors (1..4 hops, exact for N_CH <= 4) ---------
  logic f_act_cyc1, f_act_cyc2, f_act_cyc3, f_act_cyc4;
  always_comb begin
    f_act_cyc1 = 1'b0;
    f_act_cyc2 = 1'b0;
    f_act_cyc3 = 1'b0;
    f_act_cyc4 = 1'b0;
    for (int i = 0; i < N_CH; i = i + 1) begin
      if (f_e_act[i][i]) f_act_cyc1 = 1'b1;
      for (int j = 0; j < N_CH; j = j + 1) begin
        if (f_e_act[i][j] && f_e_act[j][i]) f_act_cyc2 = 1'b1;
        for (int k = 0; k < N_CH; k = k + 1) begin
          if (f_e_act[i][j] && f_e_act[j][k] && f_e_act[k][i]) f_act_cyc3 = 1'b1;
          for (int l = 0; l < N_CH; l = l + 1) begin
            if (f_e_act[i][j] && f_e_act[j][k] && f_e_act[k][l] && f_e_act[l][i])
              f_act_cyc4 = 1'b1;
          end
        end
      end
    end
  end

  // ---- edge-length ghost trackers purely for cover witness -------------------
  reg f_cov_2hop, f_cov_3hop, f_cov_4hop, f_cov_ext_rt, f_cov_byp_stall;
  always @(posedge clk) begin
    if (rst) begin
      f_cov_2hop      <= 1'b0;
      f_cov_3hop      <= 1'b0;
      f_cov_4hop      <= 1'b0;
      f_cov_ext_rt    <= 1'b0;
      f_cov_byp_stall <= 1'b0;
    end else begin
      f_cov_2hop      <= (chk_busy && !chk_self_err && reach[cand_chan] && chk_step == STEPW'(1));
      f_cov_3hop      <= (chk_busy && !chk_self_err && reach[cand_chan] && chk_step == STEPW'(2));
      f_cov_4hop      <= (chk_busy && !chk_self_err && reach[cand_chan] && chk_step == STEPW'(3));
      f_cov_ext_rt    <= (chk_busy && !chk_self_err && !reach[cand_chan] && chk_step == STEP_LAST && cand_en && cand_ext_rt);
      f_cov_byp_stall <= (y_valid && !y_ready && (bypass != '0));
    end
  end

  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_busy      <= chk_busy;
    f_p_self_err  <= chk_self_err;
    f_p_cfg_fire  <= cfg_fire;
    f_p_cfg_ok    <= cfg_chan_ok;
    f_p_fclear    <= fault_clear;
    f_p_flat      <= fault_latched;
    f_p_pre_fire  <= pre_fire;
    f_p_dsp_fire  <= dsp_fire;
    f_p_post_fire <= post_fire;
    f_p_y_fire    <= y_fire;
    f_p_dsp_v     <= dsp_valid;
    f_p_dsp_r     <= dsp_ready;
    f_p_y_v       <= y_valid;
    f_p_y_r       <= y_ready;
    f_p_step      <= chk_step;
    f_p_cand_ch   <= cand_chan;
    f_p_rcnt      <= reject_count;
    f_p_reach     <= reach;
    f_p_dsp_out   <= dsp_out;
    f_p_y_out     <= y_out;
    f_p_dsp_next  <= dsp_next;
    f_p_y_next    <= y_next;
    f_p_pre_in    <= pre_in;
    f_p_post_in   <= post_in;
    f_p_ret_data  <= insert_ret_data;
    f_p_byp       <= bypass;
    f_p_ret_v     <= insert_ret_valid;
    f_p_cand_en   <= cand_en;
    f_p_cand_tp   <= cand_tap_post;
    f_p_cand_ext  <= cand_ext_rt;
    f_p_cand_dst  <= cand_dst_id;
    f_p_cand_src  <= cand_src_id;
    f_p_cand_bzd  <= cand_bus_zd;
    for (int c = 0; c < N_CH; c = c + 1) begin
      f_p_act_en[c]  <= act_en[c];
      f_p_act_tp[c]  <= act_tap_post[c];
      f_p_act_ext[c] <= act_ext_rt[c];
      f_p_act_dst[c] <= act_dst_id[c];
      f_p_act_src[c] <= act_src_id[c];
      f_p_act_bzd[c] <= act_bus_zd[c];
    end
  end

  // ---- properties ------------------------------------------------------------
  always @(posedge clk) begin
    // (f) Delay-matched ready equations (always true, independent of bypass/tap)
    a_pre_ready:  assert (pre_ready  == ((~dsp_valid) | dsp_ready));
    a_post_ready: assert (post_ready == ((~y_valid)   | y_ready));
    a_cfg_ready:  assert (cfg_ready  == (~chk_busy));

    if (f_pv && !rst) begin
      // (b) NO direct self-loop in active table (ALL channels, ALL cycles)
      for (int c = 0; c < N_CH; c = c + 1) begin
        a_no_self_loop: assert (!(act_en[c] && (act_dst_id[c] == act_src_id[c])
                                  && ((ALLOW_EXT_SELF_ID == 1'b0) || !act_ext_rt[c])));
      end

      // (c) NO zero-delay cycle of length 1..4 in active table (ALL cycles)
      if (N_CH <= 4) begin
        a_no_cyc1: assert (!f_act_cyc1);
        a_no_cyc2: assert (!f_act_cyc2);
        a_no_cyc3: assert (!f_act_cyc3);
        a_no_cyc4: assert (!f_act_cyc4);
      end

      // (c) Inductive BFS frontier invariant
      if (chk_busy) begin
        a_step_rng:   assert (chk_step <= STEP_LAST);
        a_cand_rng:   assert (int'(cand_chan) < N_CH);
        a_reach_eq:   assert (reach == f_ref_r[chk_step]);
        a_self_exact: assert (chk_self_err == (cand_en && (cand_dst_id == cand_src_id)
                                                && ((ALLOW_EXT_SELF_ID == 1'b0) || !cand_ext_rt)));
      end
    end

    if (f_pv) begin
      // (a) Synchronous reset clears everything
      if (f_p_rst) begin
        a_rst_busy:  assert (!chk_busy);
        a_rst_dspv:  assert (!dsp_valid);
        a_rst_yv:    assert (!y_valid);
        a_rst_dspo:  assert (dsp_out == {N_CH*DW{1'b0}});
        a_rst_yo:    assert (y_out   == {N_CH*DW{1'b0}});
        a_rst_sv:    assert (insert_send_valid == {N_CH{1'b0}});
        a_rst_flat:  assert (!fault_latched);
        a_rst_fpl:   assert (!fault_reject_pulse);
        a_rst_fc:    assert (fault_code == FAULT_NONE);
        a_rst_rcnt:  assert (reject_count == 16'd0);
        a_rst_okp:   assert (!commit_ok_pulse);
        for (int c = 0; c < N_CH; c = c + 1) begin
          assert (!act_en[c]);
          assert (!act_tap_post[c]);
          assert (!act_ext_rt[c]);
          assert (act_dst_id[c] == {ID_W{1'b0}});
          assert (act_src_id[c] == {ID_W{1'b0}});
          assert (act_bus_zd[c] == {N_CH{1'b0}});
        end
      end

      if (!f_p_rst) begin
        // (d) Reject pulse & fault latch soundness (reject wins over fault_clear)
        if (fault_reject_pulse) begin
          a_rej_latch: assert (fault_latched);
          a_rej_code:  assert (fault_code == FAULT_SELF_LOOP || fault_code == FAULT_BUS_CYCLE);
          a_rej_notok: assert (!commit_ok_pulse);
          a_rej_cnt:   assert ((f_p_rcnt == 16'hFFFF) ? (reject_count == 16'hFFFF)
                                                      : (reject_count == f_p_rcnt + 16'd1));
          // Active table untouched on reject
          for (int c = 0; c < N_CH; c = c + 1) begin
            assert (act_en[c]       == f_p_act_en[c]);
            assert (act_tap_post[c] == f_p_act_tp[c]);
            assert (act_ext_rt[c]   == f_p_act_ext[c]);
            assert (act_dst_id[c]   == f_p_act_dst[c]);
            assert (act_src_id[c]   == f_p_act_src[c]);
            assert (act_bus_zd[c]   == f_p_act_bzd[c]);
          end
        end else begin
          a_norej_cnt: assert (reject_count == f_p_rcnt);
          if (f_p_fclear) begin
            a_fclr: assert (!fault_latched && fault_code == FAULT_NONE);
          end else begin
            a_fhold: assert (fault_latched == f_p_flat);
          end
        end

        // (e) Active table mutates ONLY on commit_ok_pulse, and only cand_chan
        if (commit_ok_pulse) begin
          a_ok_src: assert (f_p_busy && !f_p_self_err && !f_p_reach[f_p_cand_ch]
                            && f_p_step == STEP_LAST);
          for (int c = 0; c < N_CH; c = c + 1) begin
            if (c == int'(f_p_cand_ch)) begin
              assert (act_en[c]       == f_p_cand_en);
              assert (act_tap_post[c] == f_p_cand_tp);
              assert (act_ext_rt[c]   == f_p_cand_ext);
              assert (act_dst_id[c]   == f_p_cand_dst);
              assert (act_src_id[c]   == f_p_cand_src);
              assert (act_bus_zd[c]   == f_p_cand_bzd);
            end else begin
              assert (act_en[c]       == f_p_act_en[c]);
              assert (act_tap_post[c] == f_p_act_tp[c]);
              assert (act_ext_rt[c]   == f_p_act_ext[c]);
              assert (act_dst_id[c]   == f_p_act_dst[c]);
              assert (act_src_id[c]   == f_p_act_src[c]);
              assert (act_bus_zd[c]   == f_p_act_bzd[c]);
            end
          end
        end else if (!fault_reject_pulse) begin
          for (int c = 0; c < N_CH; c = c + 1) begin
            assert (act_en[c]       == f_p_act_en[c]);
            assert (act_tap_post[c] == f_p_act_tp[c]);
            assert (act_ext_rt[c]   == f_p_act_ext[c]);
            assert (act_dst_id[c]   == f_p_act_dst[c]);
            assert (act_src_id[c]   == f_p_act_src[c]);
            assert (act_bus_zd[c]   == f_p_act_bzd[c]);
          end
        end

        // (f) AXI-Stream hold under backpressure
        if (f_p_dsp_v && !f_p_dsp_r) begin
          a_dsp_hold_v: assert (dsp_valid);
          a_dsp_hold_d: assert (dsp_out == f_p_dsp_out);
        end
        if (f_p_y_v && !f_p_y_r) begin
          a_y_hold_v: assert (y_valid);
          a_y_hold_d: assert (y_out == f_p_y_out);
        end

        // (f) Bypass / Direct-Thru / active return mux correctness
        if (f_p_pre_fire) begin
          a_pre_v: assert (dsp_valid);
          for (int c = 0; c < N_CH; c = c + 1) begin
            if (f_p_act_en[c] && !f_p_byp[c] && !f_p_act_tp[c] && f_p_ret_v[c])
              assert (dsp_out[c*DW +: DW] == f_p_ret_data[c*DW +: DW]);
            else
              assert (dsp_out[c*DW +: DW] == f_p_pre_in[c*DW +: DW]);
          end
        end
        if (f_p_post_fire) begin
          a_post_v: assert (y_valid);
          for (int c = 0; c < N_CH; c = c + 1) begin
            if (f_p_act_en[c] && !f_p_byp[c] && f_p_act_tp[c] && f_p_ret_v[c])
              assert (y_out[c*DW +: DW] == f_p_ret_data[c*DW +: DW]);
            else
              assert (y_out[c*DW +: DW] == f_p_post_in[c*DW +: DW]);
          end
        end
      end
    end

    // (g) Reachability covers
    if (f_pv && !rst) begin
      c_ok_pre:     cover (commit_ok_pulse && !f_p_cand_tp && f_p_cand_en);
      c_ok_post:    cover (commit_ok_pulse &&  f_p_cand_tp && f_p_cand_en);
      c_rej_self:   cover (fault_reject_pulse && fault_code == FAULT_SELF_LOOP);
      c_rej_cyc2:   cover (f_cov_2hop);
      c_rej_cyc3:   cover (f_cov_3hop);
      c_rej_cyc4:   cover (f_cov_4hop);
      c_ok_ext_rt:  cover (f_cov_ext_rt);
      c_byp_stall:  cover (f_cov_byp_stall);
      c_fault_clr:  cover (f_p_flat && f_p_fclear && !fault_reject_pulse && !fault_latched);
    end
  end
