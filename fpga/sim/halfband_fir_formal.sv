// -----------------------------------------------------------------------------
// halfband_fir_formal — SymbiYosys (yosys / smtbmc / z3) control-plane formal
//                       block (`included inside halfband_fir under `ifdef FORMAL).
//
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (formal on control
//            logic: reset, handshakes, mode switching, delay-line/counter bounds).
// Contract : fpga/golden/contracts/halfband_fir.yaml (frozen_gate_a1_passed).
//
// Proven properties (all inputs free except a 2-cycle power-on reset pulse;
// elaborated at NUM_CHANNELS=1, SEQ_CYCLES_PER_PAIR default):
//   (a) synchronous reset clears delay line, phase/fill, acc, sequencer, stream
//       regs, mode_act and the coefficient bank; x_ready returns to 1.
//   (b) AXI-Stream: x_ready == (state==IDLE)&((~y_valid)|y_ready)&(mode==mode_act);
//       y_valid/y_out/sat_flag/y_chan hold under backpressure; the occupancy
//       invariant f_owed == presented + sequencer-owed proves NO drop / NO dup
//       (interp owes 2 outputs/accepted input, decim owes 1/triggering input).
//   (c) mode switching: mode_act changes ONLY at an idle boundary and then
//       flushes the delay line + phase/fill; stable while busy or y_valid.
//   (d) delay-line/counter bounds: p<=11, ccnt<=SEQ-1, fill<=24, tap indices in
//       [0,46]; exact shift-register push on acceptance, hold otherwise; phase
//       toggles and fill saturates; sequencer dwell/advance; interp odd phase
//       is the EXACT delay-line tap d[11] with sat_flag=0; coeff writes only
//       while idle, bank stable during RUN/ODD.
//
// Scope: control plane only over an abstracted MAC datapath (anyseq), proven
// for ALL arithmetic outputs. Bit-exactness / sat_flag fidelity / the |acc|<2^47
// no-wrap claim are owned by Gate A2/B1 (test_tier1_hb.py) + the contract proof.
//
// Run (repo root):  sby --prefix build/hb_formal -f fpga/sim/halfband_fir.sby
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- legality assumptions (NUM_CHANNELS=1 elaboration) --------------------
  always @(posedge clk) begin
    assume (x_chan == {CHW{1'b0}});
    assume (coef_addr < 4'd12);
  end

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_in_fire, f_p_out_fire, f_p_emit, f_p_seq_done;
  reg [1:0] f_p_state;
  reg f_p_mode, f_p_mode_act, f_p_yv, f_p_yr, f_p_sat, f_p_ph0;
  reg f_p_coef_we;
  reg [3:0] f_p_p, f_p_coef_addr;
  reg [CCW-1:0] f_p_ccnt;
  reg [4:0] f_p_fill0;
  reg signed [DW-1:0] f_p_y, f_p_x, f_p_coef_wdata;
  reg [CHW-1:0] f_p_ychan;
  reg signed [DW-1:0] f_p_dl    [0:NTAPS-1];
  reg signed [DW-1:0] f_p_coeff [0:NUM_PAIRS-1];
  reg [7:0] f_cnt_in = 8'd0, f_cnt_out = 8'd0, f_owed = 8'd0;

  always @(posedge clk) begin
    f_pv          <= 1'b1;
    f_p_rst       <= rst;
    f_p_in_fire   <= in_fire;
    f_p_out_fire  <= out_fire;
    f_p_emit      <= emit_trig;
    f_p_seq_done  <= seq_done;
    f_p_state     <= state;
    f_p_mode      <= mode;
    f_p_mode_act  <= mode_act;
    f_p_yv        <= y_valid;
    f_p_yr        <= y_ready;
    f_p_sat       <= sat_flag;
    f_p_y         <= y_out;
    f_p_ychan     <= y_chan;
    f_p_x         <= x_clamped;
    f_p_p         <= p;
    f_p_ccnt      <= ccnt;
    f_p_ph0       <= ph_arr[0];
    f_p_fill0     <= fill_arr[0];
    f_p_coef_we   <= coef_we;
    f_p_coef_addr <= coef_addr;
    f_p_coef_wdata<= coef_wdata;
    for (int k = 0; k < NTAPS; k++)     f_p_dl[k]    <= dl[0][k];
    for (int w = 0; w < NUM_PAIRS; w++) f_p_coeff[w] <= coeff[w];
    if (rst) begin
      f_cnt_in  <= 8'd0;
      f_cnt_out <= 8'd0;
      f_owed    <= 8'd0;
    end else begin
      f_cnt_in  <= f_cnt_in  + (in_fire  ? 8'd1 : 8'd0);
      f_cnt_out <= f_cnt_out + (out_fire ? 8'd1 : 8'd0);
      if (in_fire && emit_trig)
        f_owed <= f_owed + ((mode_act == MODE_INTERP) ? 8'd2 : 8'd1)
                         - (out_fire ? 8'd1 : 8'd0);
      else
        f_owed <= f_owed - (out_fire ? 8'd1 : 8'd0);
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin

    // (b) combinational ready equation — holds every cycle (pure assign).
    assert (x_ready == ((state == S_IDLE) & ((~y_valid) | y_ready) & (mode == mode_act)));
    assert (f_pv || f_init_cnt == 2'd0);

    // (d) counter / index bounds + (b) occupancy invariant (post-reset).
    if (f_pv && !rst) begin
      assert (chan_work == {CHW{1'b0}});
      assert (state != 2'd3);
      assert (!(state == S_RUN && y_valid));
      assert (!(state == S_ODD && (!y_valid || mode_act != MODE_INTERP)));
      assert (p <= 4'd11);
      assert (ccnt <= CC_LAST);
      assert (fill_arr[0] <= 5'd24);
      assert (ia >= 0 && ia < NTAPS);
      assert (ib >= 0 && ib < NTAPS);
      assert (f_owed <= 8'd2);
      assert (f_owed == ((y_valid ? 8'd1 : 8'd0)
              + ((state == S_RUN) ? ((mode_act == MODE_INTERP) ? 8'd2 : 8'd1) : 8'd0)
              + ((state == S_ODD) ? 8'd1 : 8'd0)));
    end

    if (f_pv) begin
      // (a) synchronous reset clears everything (cycle AFTER rst).
      if (f_p_rst) begin
        assert (state == S_IDLE);
        assert (mode_act == MODE_INTERP);
        assert (p == 4'd0);
        assert (ccnt == {CCW{1'b0}});
        assert (acc == 48'sd0);
        assert (y_out == 24'sd0);
        assert (y_valid == 1'b0);
        assert (sat_flag == 1'b0);
        assert (y_chan == {CHW{1'b0}});
        assert (ph_arr[0] == 1'b0);
        assert (fill_arr[0] == 5'd0);
        for (int k = 0; k < NTAPS; k++)     assert (dl[0][k] == 24'sd0);
        for (int w = 0; w < NUM_PAIRS; w++) assert (coeff[w] == 24'sd0);
      end

      if (!f_p_rst) begin
        // (b) hold under backpressure.
        if (f_p_yv && !f_p_yr) begin
          assert (y_valid == 1'b1);
          assert (y_out == f_p_y);
          assert (sat_flag == f_p_sat);
          assert (y_chan == f_p_ychan);
        end

        // (c) mode commit / flush vs (d) delay-line + phase/fill behavior.
        if (f_p_state == S_IDLE && !f_p_yv && f_p_mode != f_p_mode_act) begin
          assert (mode_act == f_p_mode);
          for (int k = 0; k < NTAPS; k++) assert (dl[0][k] == 24'sd0);
          assert (ph_arr[0] == 1'b0);
          assert (fill_arr[0] == 5'd0);
        end else begin
          assert (mode_act == f_p_mode_act);
          if (f_p_in_fire) begin
            assert (dl[0][0] == f_p_x);
            for (int k = 1; k < NTAPS; k++) assert (dl[0][k] == f_p_dl[k-1]);
            assert (ph_arr[0] == ~f_p_ph0);
            assert (fill_arr[0] == ((f_p_fill0 < 5'd24) ? (f_p_fill0 + 5'd1) : f_p_fill0));
          end else begin
            for (int k = 0; k < NTAPS; k++) assert (dl[0][k] == f_p_dl[k]);
            assert (ph_arr[0] == f_p_ph0);
            assert (fill_arr[0] == f_p_fill0);
          end
        end

        // (d) sequencer dwell / advance.
        if (f_p_state == S_RUN && !f_p_seq_done) begin
          assert (state == S_RUN);
          assert (y_valid == 1'b0);
          if (f_p_ccnt == CC_LAST) begin
            assert (p == f_p_p + 4'd1);
            assert (ccnt == {CCW{1'b0}});
          end else begin
            assert (p == f_p_p);
            assert (ccnt == f_p_ccnt + 1'b1);
          end
        end
        if (f_p_seq_done) begin
          assert (y_valid == 1'b1);
          assert (state == ((f_p_mode_act == MODE_INTERP) ? S_ODD : S_IDLE));
        end

        // (d) interp odd phase: emitted value is the EXACT delay-line tap.
        if (f_p_state == S_ODD && f_p_out_fire) begin
          assert (y_out == f_p_dl[ODD_DELAY]);
          assert (sat_flag == 1'b0);
          assert (state == S_IDLE);
        end

        // (d) coefficient bank: idle-only writes, otherwise stable.
        if (f_p_state == S_IDLE && !f_p_yv && f_p_coef_we) begin
          for (int w = 0; w < NUM_PAIRS; w++) begin
            if (w == int'(f_p_coef_addr)) assert (coeff[w] == f_p_coef_wdata);
            else                          assert (coeff[w] == f_p_coeff[w]);
          end
        end else begin
          for (int w = 0; w < NUM_PAIRS; w++) assert (coeff[w] == f_p_coeff[w]);
        end
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv) begin
      cover (f_p_in_fire && f_p_emit && f_p_mode_act == MODE_INTERP);
      cover (f_p_in_fire && f_p_emit && f_p_mode_act == MODE_DECIM);
      cover (f_p_seq_done);
      cover (f_p_state == S_ODD && f_p_out_fire);          // back-to-back even/odd
      cover (f_p_yv && !f_p_yr);                           // backpressure hold
      cover (f_p_rst && f_p_yv);                           // reset aborts pending
      cover (f_p_state == S_IDLE && !f_p_yv && f_p_mode != f_p_mode_act); // mode switch
      cover (f_p_coef_we && f_p_state == S_IDLE);          // coeff load while idle
    end
  end
