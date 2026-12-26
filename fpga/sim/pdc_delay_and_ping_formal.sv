// -----------------------------------------------------------------------------
// pdc_delay_and_ping_formal -- SymbiYosys (yosys / smtbmc / bitwuzla+z3) BMC +
//   cover property block, `included inside pdc_delay_and_ping under `ifdef FORMAL.
//   NO dut.* hierarchical refs (yosys#647); NO 4-state X comparisons (2-state SMT).
//   4-state zero X-propagation is proven in tb_pdc_delay_and_ping.sv; numeric
//   bit-exactness vs the frozen Python model is proven in test_tier1_pdc_delay_ping.py.
//
// Elaborated via chparam in pdc_delay_and_ping.sby at N_CH=2, MAX_DELAY=8,
//   XFADE_SHIFT=2, PING_TIMEOUT_SAMPLES=6 so all bounds, fades, clamps, PDC
//   capping, ping send/wait/latch/timeout/abort reach cleanly within depth 32.
// -----------------------------------------------------------------------------

  // Free inputs except a 2-cycle synchronous power-on reset pulse
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_pv = 1'b0;
  reg f_p_rst, f_p_sample_en, f_p_s1_valid;
  reg [DELAY_W-1:0] f_p_fill_cnt;
  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_sample_en <= sample_en;
    f_p_s1_valid  <= s1_valid;
    f_p_fill_cnt  <= fill_cnt;
  end

  // Reset & global counter invariants
  always @(posedge clk) begin
    if (f_pv && !rst) begin
      assert (fill_cnt <= MAX_DELAY_D);
      assert (group_l_max <= {LAT_W{1'b1}});
    end
    if (f_pv && f_p_rst) begin
      assert (wr_ptr == {ADDR_W{1'b0}});
      assert (fill_cnt == {DELAY_W{1'b0}});
      assert (s1_valid == 1'b0);
      assert (out_valid == 1'b0);
      assert (audio_out == {(N_CH*DATA_W){1'b0}});
      assert (insert_send_out == {(N_CH*DATA_W){1'b0}});
      assert (in_sat_flag == {N_CH{1'b0}});
      assert (sat_flag == {N_CH{1'b0}});
      assert (xfade_active == {N_CH{1'b0}});
      assert (ping_busy == {N_CH{1'b0}});
      assert (ping_mute == {N_CH{1'b0}});
      assert (ping_done == {N_CH{1'b0}});
      assert (ping_timeout == {N_CH{1'b0}});
      assert (ping_valid == {N_CH{1'b0}});
      assert (ping_latency == {(N_CH*DELAY_W){1'b0}});
    end
    if (f_pv && !f_p_rst && !rst) begin
      assert (out_valid == f_p_s1_valid);
      assert (s1_valid == f_p_sample_en);
    end
  end

  // Per-channel invariants & covers
  genvar fc;
  generate
    for (fc = 0; fc < N_CH; fc = fc + 1) begin : g_fch
      reg [DELAY_W-1:0] f_p_d_a, f_p_d_b, f_p_ping_lat;
      reg [1:0] f_p_ping_st;
      reg f_p_ping_abort, f_p_ping_valid, f_p_s1_mute;
      reg [1:0] f_p_s1_mode_a, f_p_s1_mode_b;

      always @(posedge clk) begin
        f_p_d_a        <= g_ch[fc].d_a;
        f_p_d_b        <= g_ch[fc].d_b;
        f_p_ping_st    <= ping_state_q[fc];
        f_p_ping_abort <= ping_abort[fc];
        f_p_ping_lat   <= ping_lat_ch[fc];
        f_p_ping_valid <= ping_valid[fc];
        f_p_s1_mute    <= g_ch[fc].s1_ping_mute_q;
        f_p_s1_mode_a  <= g_ch[fc].s1_tap_a_mode_q;
        f_p_s1_mode_b  <= g_ch[fc].s1_tap_b_mode_q;
      end

      always @(posedge clk) begin
        if (f_pv && !rst) begin
          // Delay & crossfade bounds
          assert (cur_delay_q[fc] <= MAX_DELAY_D);
          assert (tgt_delay_q[fc] <= MAX_DELAY_D);
          assert (tgt_d_comb[fc] <= MAX_DELAY_D);
          assert (xfade_pos_q[fc] < POS_N);
          if (!xfade_active[fc]) assert (xfade_pos_q[fc] == {POS_W{1'b0}});

          // PDC opt-in bypass, cap, and lossless arithmetic (zero overflow)
          assert (l_tot_ch[fc] >= {1'b0, l_int_ch[fc]});
          assert (l_tot_ch[fc] >= {1'b0, l_ins_ch[fc]});
          assert (sum_d_ch[fc] >= {1'b0, auto_d_ch[fc]});
          assert (auto_d_ch[fc] <= eff_cap);
          assert (auto_d_ch[fc] <= MAX_DELAY_D);
          if (!pdc_bus_en || !pdc_ch_en[fc]) begin
            assert (auto_d_ch[fc] == {DELAY_W{1'b0}});
            assert (tgt_d_comb[fc] == ((d_man_ch[fc] > MAX_DELAY_D) ? MAX_DELAY_D : d_man_ch[fc]));
          end
          if (pdc_ch_en[fc]) assert (group_l_max >= l_tot_ch[fc]);

          // Symmetric Q1.(W-1) output bounds (no overflow, -2^(W-1) never leaks)
          assert ($signed(audio_out[fc*DATA_W +: DATA_W]) >= SYM_MIN);
          assert ($signed(audio_out[fc*DATA_W +: DATA_W]) <= SYM_MAX);
          assert ($signed(insert_send_out[fc*DATA_W +: DATA_W]) >= SYM_MIN);
          assert ($signed(insert_send_out[fc*DATA_W +: DATA_W]) <= SYM_MAX);
          assert (sat_flag[fc] == 1'b0);

          // Ping bounds & mute consistency
          assert (ping_cnt_q[fc] <= TIMEOUT_D);
          assert (ping_lat_ch[fc] <= TIMEOUT_D);
          assert (ping_mute[fc] == (ping_state_q[fc] != P_IDLE));
          assert (ping_busy[fc] == (ping_state_q[fc] != P_IDLE));
        end

        if (f_pv && !f_p_rst && !rst) begin
          // Unwritten BRAM tap gating (prevents uninitialized memory reads)
          if (f_p_sample_en && (f_p_d_a > f_p_fill_cnt))
            assert (g_ch[fc].s1_tap_a_mode_q == TAP_ZERO);
          if (f_p_sample_en && (f_p_d_b > f_p_fill_cnt))
            assert (g_ch[fc].s1_tap_b_mode_q == TAP_ZERO);
          if (f_p_s1_valid && !f_p_s1_mute &&
              (f_p_s1_mode_a == TAP_ZERO) && (f_p_s1_mode_b == TAP_ZERO))
            assert (audio_out[fc*DATA_W +: DATA_W] == {DATA_W{1'b0}});

          // Downstream mute enforced to exact zero during ping
          if (f_p_s1_valid && f_p_s1_mute)
            assert (audio_out[fc*DATA_W +: DATA_W] == {DATA_W{1'b0}});

          // Ping impulse width & silence in WAIT
          if (f_p_sample_en && !f_p_ping_abort && (f_p_ping_st == P_SEND))
            assert ($signed(insert_send_out[fc*DATA_W +: DATA_W]) == PING_IMPULSE_AMP);
          if (f_p_sample_en && !f_p_ping_abort && (f_p_ping_st == P_WAIT))
            assert ($signed(insert_send_out[fc*DATA_W +: DATA_W]) == {DATA_W{1'b0}});

          // Abort dominance & preservation of prior valid ping latency
          if (f_p_ping_abort) begin
            assert (ping_state_q[fc] == P_IDLE);
            assert (!ping_mute[fc]);
            assert (!ping_timeout[fc]);
            assert (ping_lat_ch[fc] == f_p_ping_lat);
            assert (ping_valid[fc] == f_p_ping_valid);
          end
        end

      end
    end
  endgenerate

  // Non-vacuous reachability covers (channel 0 only)
  reg f0_p_xf_act, f0_p_ping_abort;
  reg [DELAY_W-1:0] f0_p_tgt_d;
  reg [1:0] f0_p_ping_st;
  always @(posedge clk) begin
    f0_p_xf_act     <= xfade_active[0];
    f0_p_tgt_d      <= tgt_delay_q[0];
    f0_p_ping_st    <= ping_state_q[0];
    f0_p_ping_abort <= ping_abort[0];
    if (f_pv && !rst) begin
      cover (xfade_active[0]);
      cover (f0_p_xf_act && !xfade_active[0] && (cur_delay_q[0] == f0_p_tgt_d));
      cover (pdc_bus_en && pdc_clamped[0]);
      cover (ping_state_q[0] == P_SEND);
      cover ((ping_state_q[0] == P_WAIT) && ping_mute[0]);
      cover (ping_done[0] && ping_valid[0] && (ping_lat_ch[0] > {DELAY_W{1'b0}}));
      cover (ping_timeout[0]);
      cover ((f0_p_ping_st == P_WAIT) && f0_p_ping_abort && (ping_state_q[0] == P_IDLE));
      cover (out_valid && (audio_out[DATA_W-1:0] != {DATA_W{1'b0}}));
      cover (in_sat_flag[0]);
    end
  end
