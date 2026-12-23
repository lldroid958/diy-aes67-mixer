// -----------------------------------------------------------------------------
// biquad_cascade_5band_formal — SymbiYosys (yosys / smtbmc / z3) control-plane
//   formal block, `included INSIDE biquad_cascade_5band under `ifdef FORMAL.
//   Direct proof of the REAL fpga/rtl/biquad_cascade_5band.sv (no stand-in):
//   the sequencer, AXI-Stream handshake, per-(channel,band) atomic double buffer,
//   bypass freeze and sticky status are the actual RTL; only the 89-bit SVF
//   arithmetic is abstracted to $anyseq (svf_tpt_band.sv precedent) so the proofs
//   hold for ALL datapath outputs.  Arithmetic bit-exactness / sat fidelity / the
//   width no-wrap claim are owned by Gate A2/B1 (test_tier1_cascade.py,
//   test_tier1_m3a.py), per docs/13-fpga-dsp-rtl-acceptance-standards.md Sec.5.
//
// Proven (all inputs free except a 2-cycle power-on reset pulse):
//   (a) sync reset clears sequencer, stream reg, sticky, BOTH coeff banks, pend,
//       and every per-channel/per-band state word; x_ready returns to 1.
//   (b) x_ready == (~busy)&((~y_valid)|y_ready); busy and y_valid never coexist;
//       no-drop/no-dup occupancy cnt_in-cnt_out == y_valid+busy; payload holds
//       under backpressure; each accepted sample yields exactly one output.
//   (c) sequencer: accept loads chan/y/byp; busy runs exactly NUM_BANDS*SEQ
//       cycles (latency proof via f_age); bidx<5, ccnt<SEQ; chan_work stable.
//   (d) per-band bypass freezes that band's state, passes y_work, flag 0.
//   (e) per-(chan,band) commit atomicity: act swaps ONLY on in_fire&&pend and then
//       equals the ENTIRE shadow packet (8 words + ftype); a sample accepted in the
//       commit cycle keeps OLD act; commit wins over the consuming clear; shadow
//       writes touch only the addressed word (+ftype).
//   (f) sat_sticky: clear wins over set; otherwise latches seq_done&&f_final.
//
// Run (repo root):  sby -f fpga/sim/biquad_cascade_5band.sby bmc cover
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high for the first 2 cycles, then free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_pv = 1'b0;

  // ---- port-contract assumptions (upstream slot allocator / host protocol) ----
  always @(posedge clk) begin
    if (x_valid)                 assume (int'(x_chan) < NUM_CHANNELS);
    if (coef_we || coef_commit) begin
      assume (int'(coef_chan) < NUM_CHANNELS);
      assume (int'(coef_band) < NUM_BANDS);
    end
  end

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg        f_p_rst, f_p_in_fire, f_p_out_fire, f_p_band_done, f_p_seq_done;
  reg        f_p_bypass, f_p_commit, f_p_we, f_p_yv, f_p_yr, f_p_sat_clear;
  reg        f_p_busy, f_p_f_acc, f_p_f_final, f_p_sticky;
  reg [2:0]  f_p_bidx, f_p_addr, f_p_ft, f_p_coef_band;
  reg [CCW-1:0] f_p_ccnt;
  reg [CHW-1:0] f_p_chan_work, f_p_x_chan, f_p_coef_chan, f_p_ychan;
  reg [4:0]  f_p_band_bypass, f_p_byp_work;
  reg signed [DW-1:0] f_p_x, f_p_y, f_p_y_work;
  reg        f_p_satflag;
  reg signed [CW-1:0] f_p_wdata;
  reg signed [CW-1:0] f_p_sh  [0:NUM_CHANNELS-1][0:NUM_BANDS-1][0:7];
  reg signed [CW-1:0] f_p_act [0:NUM_CHANNELS-1][0:NUM_BANDS-1][0:7];
  reg [2:0]  f_p_sh_ft  [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  reg [2:0]  f_p_act_ft [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  reg        f_p_pend   [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  reg signed [SW-1:0] f_p_s1 [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  reg signed [SW-1:0] f_p_s2 [0:NUM_CHANNELS-1][0:NUM_BANDS-1];

  // ---- no-drop/no-dup counters + exact-latency busy age ---------------------
  reg [7:0] f_cnt_in = 8'd0, f_cnt_out = 8'd0, f_age = 8'd0;

  always @(posedge clk) begin
    f_pv         <= 1'b1;
    f_p_rst      <= rst;
    f_p_in_fire  <= in_fire;
    f_p_out_fire <= out_fire;
    f_p_band_done<= band_done;
    f_p_seq_done <= seq_done;
    f_p_bypass   <= bypass;
    f_p_band_bypass <= band_bypass;
    f_p_commit   <= coef_commit;
    f_p_we       <= coef_we;
    f_p_yv       <= y_valid;
    f_p_yr       <= y_ready;
    f_p_sat_clear<= sat_clear;
    f_p_busy     <= busy;
    f_p_f_acc    <= f_acc;
    f_p_f_final  <= f_final;
    f_p_sticky   <= sat_sticky;
    f_p_bidx     <= bidx;
    f_p_ccnt     <= ccnt;
    f_p_chan_work<= chan_work;
    f_p_x_chan   <= x_chan;
    f_p_coef_chan<= coef_chan;
    f_p_coef_band<= coef_band;
    f_p_addr     <= coef_addr;
    f_p_ft       <= coef_ftype;
    f_p_wdata    <= coef_wdata;
    f_p_byp_work <= byp_work;
    f_p_x        <= x_clamped;
    f_p_y        <= y_out;
    f_p_y_work   <= y_work;
    f_p_ychan    <= y_chan;
    f_p_satflag  <= sat_flag;
    for (int c = 0; c < NUM_CHANNELS; c++)
      for (int b = 0; b < NUM_BANDS; b++) begin
        f_p_sh_ft[c][b]  <= sh_ft[c][b];
        f_p_act_ft[c][b] <= act_ft[c][b];
        f_p_pend[c][b]   <= pend[c][b];
        f_p_s1[c][b]     <= s1_mem[c][b];
        f_p_s2[c][b]     <= s2_mem[c][b];
        for (int w = 0; w < 8; w++) begin
          f_p_sh[c][b][w]  <= sh[c][b][w];
          f_p_act[c][b][w] <= act[c][b][w];
        end
      end
    if (rst) begin
      f_cnt_in  <= 8'd0;
      f_cnt_out <= 8'd0;
      f_age     <= 8'd0;
    end else begin
      f_cnt_in  <= f_cnt_in  + (in_fire  ? 8'd1 : 8'd0);
      f_cnt_out <= f_cnt_out + (out_fire ? 8'd1 : 8'd0);
      if (in_fire)   f_age <= 8'd0;
      else if (busy) f_age <= f_age + 8'd1;
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin
    // (b) combinational ready equation (every cycle) + busy/valid exclusivity (post-reset).
    assert (x_ready == ((~busy) & ((~y_valid) | y_ready)));
    if (f_pv) assert (!(busy && y_valid));

    // (b) no-drop / no-dup occupancy (post-reset).
    if (f_pv && !rst)
      assert ((f_cnt_in - f_cnt_out) == ((y_valid ? 8'd1 : 8'd0) + (busy ? 8'd1 : 8'd0)));

    // (c) sequencer legality + exact processing latency.
    if (!rst && busy) begin
      assert (bidx < 3'(NUM_BANDS));
      assert (int'(ccnt) < SEQ_CYCLES_PER_BAND);
      if (seq_done) assert (f_age == 8'(NUM_BANDS * SEQ_CYCLES_PER_BAND - 1));
    end

    if (f_pv) begin
      // (a) synchronous reset clears everything (checked the cycle AFTER rst).
      if (f_p_rst) begin
        assert (busy == 1'b0);
        assert (bidx == 3'd0);
        assert (ccnt == {CCW{1'b0}});
        assert (y_work == {DW{1'b0}});
        assert (chan_work == {CHW{1'b0}});
        assert (byp_work == 5'd0);
        assert (f_acc == 1'b0);
        assert (y_out == {DW{1'b0}});
        assert (y_chan == {CHW{1'b0}});
        assert (y_valid == 1'b0);
        assert (sat_flag == 1'b0);
        assert (sat_sticky == 1'b0);
        assert (x_ready == 1'b1);
        for (int c = 0; c < NUM_CHANNELS; c++)
          for (int b = 0; b < NUM_BANDS; b++) begin
            assert (s1_mem[c][b] == {SW{1'b0}});
            assert (s2_mem[c][b] == {SW{1'b0}});
            assert (sh_ft[c][b] == FT_BELL);
            assert (act_ft[c][b] == FT_BELL);
            assert (pend[c][b] == 1'b0);
            for (int w = 0; w < 8; w++) begin
              assert (sh[c][b][w] == {CW{1'b0}});
              assert (act[c][b][w] == {CW{1'b0}});
            end
          end
      end

      // transition properties (only when the t->t+1 edge was NOT a reset)
      if (!f_p_rst) begin
        // (b) hold under backpressure.
        if (f_p_yv && !f_p_yr) begin
          assert (y_valid == 1'b1);
          assert (y_out == f_p_y);
          assert (y_chan == f_p_ychan);
          assert (sat_flag == f_p_satflag);
        end
        // (b) seq_done registers exactly one output tagged with the working chan.
        if (f_p_seq_done) begin
          assert (y_valid == 1'b1);
          assert (y_chan == f_p_chan_work);
        end
        // (b) draining without a new completion clears valid (no duplicate).
        if (f_p_out_fire && !f_p_seq_done) assert (y_valid == 1'b0);
        // (b) idle cycles never corrupt the stream register.
        if (!f_p_seq_done && !f_p_out_fire) begin
          assert (y_valid == f_p_yv);
          assert (y_out == f_p_y);
          assert (y_chan == f_p_ychan);
          assert (sat_flag == f_p_satflag);
        end

        // (c) acceptance loads the sequencer working regs.
        if (f_p_in_fire) begin
          assert (busy == 1'b1);
          assert (bidx == 3'd0);
          assert (ccnt == {CCW{1'b0}});
          assert (chan_work == f_p_x_chan);
          assert (y_work == f_p_x);
          assert (byp_work == (f_p_band_bypass | {5{f_p_bypass}}));
          assert (f_acc == 1'b0);
        end else if (f_p_busy) begin
          // chan_work and byp_work are stable throughout a sample run.
          assert (chan_work == f_p_chan_work);
          assert (byp_work == f_p_byp_work);
          if (f_p_band_done) begin
            if (f_p_seq_done) assert (busy == 1'b0);
            else begin
              assert (busy == 1'b1);
              assert (bidx == (f_p_bidx + 3'd1));
              assert (ccnt == {CCW{1'b0}});
            end
            // (d) bypassed band: state frozen, y_work passed through, f_acc unchanged.
            if (f_p_byp_work[f_p_bidx]) begin
              assert (s1_mem[f_p_chan_work][f_p_bidx] == f_p_s1[f_p_chan_work][f_p_bidx]);
              assert (s2_mem[f_p_chan_work][f_p_bidx] == f_p_s2[f_p_chan_work][f_p_bidx]);
              assert (y_work == f_p_y_work);
              assert (f_acc == f_p_f_acc);
            end
          end else begin
            assert (busy == 1'b1);
            assert (bidx == f_p_bidx);
            assert (ccnt == (f_p_ccnt + 1'b1));
            assert (y_work == f_p_y_work);
          end
        end

        // (d) state words change ONLY for the active, non-bypassed band at band_done.
        for (int c = 0; c < NUM_CHANNELS; c++)
          for (int b = 0; b < NUM_BANDS; b++)
            if (!(f_p_band_done && (int'(f_p_chan_work) == c) && (int'(f_p_bidx) == b)
                  && !f_p_byp_work[b])) begin
              assert (s1_mem[c][b] == f_p_s1[c][b]);
              assert (s2_mem[c][b] == f_p_s2[c][b]);
            end

        // (e) per-(channel,band) coeff double buffer + pend FSM.
        for (int c = 0; c < NUM_CHANNELS; c++)
          for (int b = 0; b < NUM_BANDS; b++) begin
            // active bank swaps atomically ONLY on in_fire && pend for this slot.
            if (f_p_in_fire && (int'(f_p_x_chan) == c) && f_p_pend[c][b]) begin
              for (int w = 0; w < 8; w++) assert (act[c][b][w] == f_p_sh[c][b][w]);
              assert (act_ft[c][b] == f_p_sh_ft[c][b]);
            end else begin
              for (int w = 0; w < 8; w++) assert (act[c][b][w] == f_p_act[c][b][w]);
              assert (act_ft[c][b] == f_p_act_ft[c][b]);
            end
            // pend: commit sets; consuming handshake clears; commit wins.
            if (f_p_commit && (int'(f_p_coef_chan) == c) && (int'(f_p_coef_band) == b))
              assert (pend[c][b] == 1'b1);
            else if (f_p_in_fire && (int'(f_p_x_chan) == c) && f_p_pend[c][b])
              assert (pend[c][b] == 1'b0);
            else
              assert (pend[c][b] == f_p_pend[c][b]);
            // a sample accepted in the commit cycle (no prior pend) keeps OLD act.
            if (f_p_in_fire && f_p_commit && (int'(f_p_x_chan) == c)
                && (int'(f_p_coef_chan) == c) && (int'(f_p_coef_band) == b)
                && !f_p_pend[c][b]) begin
              for (int w = 0; w < 8; w++) assert (act[c][b][w] == f_p_act[c][b][w]);
              assert (pend[c][b] == 1'b1);
            end
            // shadow writes touch only the addressed word (+ftype) of this slot.
            if (f_p_we && (int'(f_p_coef_chan) == c) && (int'(f_p_coef_band) == b)) begin
              assert (sh_ft[c][b] == f_p_ft);
              for (int w = 0; w < 8; w++) begin
                if (w == int'(f_p_addr)) assert (sh[c][b][w] == f_p_wdata);
                else                     assert (sh[c][b][w] == f_p_sh[c][b][w]);
              end
            end else begin
              assert (sh_ft[c][b] == f_p_sh_ft[c][b]);
              for (int w = 0; w < 8; w++) assert (sh[c][b][w] == f_p_sh[c][b][w]);
            end
          end

        // (f) sticky status: clear wins over set.
        if (f_p_sat_clear)                 assert (sat_sticky == 1'b0);
        else if (f_p_seq_done && f_p_f_final) assert (sat_sticky == 1'b1);
        else                               assert (sat_sticky == f_p_sticky);
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv && !rst) begin
      cover (in_fire);
      cover (out_fire);
      cover (y_valid && !y_ready);                       // backpressure hold
      cover (seq_done);                                  // full 5-band traversal
      cover (band_done && (bidx == 3'd4));               // last band
      cover (in_fire && bypass);                         // whole-strip bypass accept
      cover (in_fire && (band_bypass == 5'h1F));         // all-band bypass accept
      cover (in_fire && coef_commit);                    // SAME-EDGE commit + accept
      cover (in_fire && coef_commit && (coef_chan == x_chan)
             && pend[coef_chan][coef_band]);             // re-commit while consuming
      cover (in_fire && pend[x_chan][0]);                // consume a pending packet
      cover (coef_we && busy);                           // shadow write during a run
      cover (sat_sticky && sat_clear);                   // sticky clear
      cover (f_p_seq_done && y_valid);                   // output registered
    end
    if (f_pv) begin
      cover (f_p_rst && f_p_busy);                       // reset aborts a run
      cover (f_p_in_fire && (int'(f_p_x_chan) != int'(f_p_chan_work))); // channel switch
    end
  end
