// -----------------------------------------------------------------------------
// ptp_vcxo_pi_servo_formal -- SymbiYosys (yosys / smtbmc / z3) control-plane
//   formal block, `included inside ptp_vcxo_pi_servo under `ifdef FORMAL.
// Harness fixes: reset-window guard on the sat mutual-exclusion assert, and
//   slew-limit precondition (max_step_lsb != 0). sby re-run: PENDING_VERIFICATION.
// -----------------------------------------------------------------------------

  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst_n == 1'b0);
  end

  // Operating-point stimulus (BMC task only: -DPTP_BMC_OPERATING_GAINS).
  // kp_q/ki_q are host-loaded config constants (tb_ptp_vcxo_servo.sv KP_DEF/
  // KI_DEF). Pinning makes err*kp / err*ki constant-coefficient -> BMC tractable.
  // Cover task leaves gains free so the DAC-rail covers stay reachable (~step 12).
  // max_step_lsb stays free. No assertion is relaxed.
`ifdef PTP_BMC_OPERATING_GAINS
  always @(posedge clk) begin
    assume (kp_q == 16'd12886);
    assume (ki_q == 16'd966);
  end
`endif

  reg f_pv = 1'b0;
  reg        f_p_rst_n, f_p_sv, f_p_hold, f_p_gm;
  reg [15:0] f_p_dac, f_p_step, f_p_target;
  reg signed [ACC_W-1:0] f_p_acc;
  reg        f_p_locked, f_p_sat_hi, f_p_sat_lo, f_p_sat_hi_c, f_p_sat_lo_c;
  reg [LOCK_W-1:0]  f_p_lock_cnt;
  reg [BLANK_W-1:0] f_p_blank;
  reg        f_p_good, f_p_bad;
  reg signed [17:0] f_diff;

  always @(posedge clk) begin
    f_pv         <= 1'b1;
    f_p_rst_n    <= rst_n;
    f_p_sv       <= sample_valid;
    f_p_hold     <= holdover_en;
    f_p_gm       <= gm_switch_pulse;
    f_p_dac      <= dac_q;
    f_p_step     <= max_step_lsb;
    f_p_target   <= dac_target;
    f_p_acc      <= acc_q;
    f_p_locked   <= locked_q;
    f_p_sat_hi   <= sat_hi_q;
    f_p_sat_lo   <= sat_lo_q;
    f_p_sat_hi_c <= sat_hi_c;
    f_p_sat_lo_c <= sat_lo_c;
    f_p_lock_cnt <= lock_cnt_q;
    f_p_blank    <= blank_cnt_q;
    f_p_good     <= lock_good;
    f_p_bad      <= lock_bad;
  end

  always @(posedge clk) begin
    assert (sat_hi_c == (dac_raw > DAC_HI));
    assert (sat_lo_c == (dac_raw < RAW_ZERO));
    // Reset-window guard: sat_hi_q/sat_lo_q are unconstrained in the BMC initial
    // state (sync reset not yet applied). Mutual exclusion holds in every
    // reachable post-reset state; skip only the free-initial step (f_pv==0).
    if (f_pv) assert (!(sat_hi_q && sat_lo_q));
    assert (dac_q <= 16'hFFFF);
  end

  always @(posedge clk) begin
    if (f_pv) begin
      if (!f_p_rst_n) begin
        assert (dac_q == 16'h8000);
        assert (acc_q == {ACC_W{1'b0}});
        assert (locked_q == 1'b0);
        assert (sat_hi_q == 1'b0 && sat_lo_q == 1'b0);
        assert (dac_valid_q == 1'b0);
        assert (lock_cnt_q == {LOCK_W{1'b0}});
        assert (blank_cnt_q == {BLANK_W{1'b0}});
      end else begin
        assert (dac_valid_q == (f_p_sv && !f_p_hold));
        if (f_p_hold) begin
          assert (dac_q == f_p_dac);
          assert (acc_q == f_p_acc);
          assert (locked_q == f_p_locked);
          assert (sat_hi_q == f_p_sat_hi && sat_lo_q == f_p_sat_lo);
          assert (lock_cnt_q == f_p_lock_cnt);
          assert (blank_cnt_q == f_p_blank);
          assert (dac_valid_q == 1'b0);
        end else if (f_p_sv) begin
          // Slew limit is only enforced when max_step_lsb != 0 (RTL treats
          // max_step==0 as unlimited slew). Check under its precondition.
          if (f_p_step != 16'd0) begin
            f_diff = $signed({2'b00, dac_q}) - $signed({2'b00, f_p_dac});
            assert (f_diff <= $signed({2'b00, f_p_step}));
            assert (f_diff >= -$signed({2'b00, f_p_step}));
          end
          assert (sat_hi_q == f_p_sat_hi_c);
          assert (sat_lo_q == f_p_sat_lo_c);
          assert (!sat_hi_q || (f_p_target == 16'hFFFF));
          assert (!sat_lo_q || (f_p_target == 16'h0000));
          if (f_p_gm) begin
            assert (locked_q == 1'b0);
            assert (lock_cnt_q == {LOCK_W{1'b0}});
            assert (blank_cnt_q == BLANK_LOAD);
          end else if (f_p_bad) begin
            assert (locked_q == 1'b0);
            assert (lock_cnt_q == {LOCK_W{1'b0}});
          end else if (f_p_good) begin
            if (f_p_lock_cnt >= LOCK_THR) assert (locked_q == 1'b1);
            else                          assert (locked_q == f_p_locked);
            if (f_p_lock_cnt < LOCK_MAX)
              assert (lock_cnt_q == f_p_lock_cnt + 1'b1);
            else
              assert (lock_cnt_q == LOCK_MAX);
          end else begin
            assert (lock_cnt_q == {LOCK_W{1'b0}});
            assert (locked_q == f_p_locked);
          end
        end else begin
          assert (dac_q == f_p_dac);
          assert (acc_q == f_p_acc);
          assert (sat_hi_q == f_p_sat_hi && sat_lo_q == f_p_sat_lo);
          assert (dac_valid_q == 1'b0);
          if (f_p_gm) begin
            assert (locked_q == 1'b0);
            assert (lock_cnt_q == {LOCK_W{1'b0}});
            assert (blank_cnt_q == BLANK_LOAD);
          end else begin
            assert (locked_q == f_p_locked);
            assert (lock_cnt_q == f_p_lock_cnt);
            assert (blank_cnt_q == f_p_blank);
          end
        end
      end
    end

    if (f_pv) begin
      cover (locked_q);
      cover (sat_hi_q);
      cover (sat_lo_q);
      cover (!f_p_hold && holdover_en);
      cover (f_p_hold && !holdover_en);
      cover (f_p_gm && f_p_sv && !f_p_hold);
      cover (f_p_hold && f_p_locked);
    end
  end
