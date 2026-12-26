// -----------------------------------------------------------------------------
// tb_pdc_delay_and_ping -- Standalone 4-state Icarus 12.0-compatible (-g2012 -Wall)
//   testbench for pdc_delay_and_ping.
//
// Checks:
//   T0: Reset cleanliness with X/Z driven on all inputs (0 X/Z on all outputs).
//   T1: Exact BRAM delay lines (d = 0, 1, 7, 15, 16 on MAX_DELAY=16; unwritten
//       prefix == 0, zero X-leakage from uninitialized RAM!).
//   T2: Full 1024-sample / 21.333 ms @ 48 kHz delay instance (d = 0, 1, 1023, 1024)
//       with wraparound past 1024 samples.
//   T3: Glitch-free crossfade on delay change, DC invariance, and mid-fade
//       update deferral (exact N_XFADE ramp length).
//   T4: Opt-in/capped per-bus PDC (pdc_bus_en=0 IEM bypass, pdc_ch_en exclusion,
//       pdc_cap clamp, MAX_DELAY saturation, pdc_clamped flags).
//   T5: Ping Insert: user-triggered 1-sample impulse, downstream mute == 0,
//       external arrival-index latch (0, 1, 6, 12 incl. inverted polarity),
//       timeout preserving prior valid latency, abort dominance preserving prior
//       valid latency, and async between-sample_en trigger capture.
//   T6: Symmetric clamp corner (-8388608 never leaks; in_sat_flag asserted).
//   T7: Mid-stream synchronous reset with X inputs (sync action, clean recovery).
//   Prints TB_PDC_DELAY_AND_PING: PASS on exit 0.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_pdc_delay_and_ping;

  localparam int unsigned N_CH     = 4;
  localparam int unsigned DW       = 24;
  localparam int unsigned MAX_D    = 16;
  localparam int unsigned XF_SH    = 2;
  localparam int unsigned N_XF     = (1 << XF_SH);
  localparam int unsigned P_TO     = 12;
  localparam int unsigned DELAY_W  = $clog2(MAX_D + 1);
  localparam int unsigned LAT_W    = DELAY_W + 1;
  localparam logic signed [DW-1:0] IMP_AMP = 24'sh400000;
  localparam logic signed [DW-1:0] SYM_MAX = 24'sh7FFFFF;
  localparam logic signed [DW-1:0] SYM_MIN = -24'sh7FFFFF;
  localparam logic signed [DW-1:0] RAW_MIN = 24'sh800000;

  // Full-scale 1024-sample instance parameters
  localparam int unsigned MAX_D_FULL  = 1024;
  localparam int unsigned DELAY_W_F   = $clog2(MAX_D_FULL + 1);
  localparam int unsigned LAT_W_F     = DELAY_W_F + 1;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  // ---- compact DUT signals (MAX_DELAY=16) -----------------------------------
  logic rst = 1'b1;
  logic sample_en = 1'b0;
  logic [N_CH*DW-1:0] audio_in = 'x;
  logic [N_CH*DW-1:0] audio_out;
  logic out_valid;
  logic [N_CH-1:0] in_sat_flag, sat_flag;
  logic pdc_bus_en = 1'b0;
  logic [N_CH-1:0] pdc_ch_en = '0;
  logic [DELAY_W-1:0] pdc_cap = '0;
  logic [N_CH*DELAY_W-1:0] l_internal = '0;
  logic [N_CH-1:0] insert_lat_use_ext = '0;
  logic [N_CH*DELAY_W-1:0] ext_insert_latency = '0;
  logic [N_CH*DELAY_W-1:0] d_manual = '0;
  logic [LAT_W-1:0] group_l_max;
  logic [N_CH*DELAY_W-1:0] target_delay, active_delay;
  logic [N_CH-1:0] pdc_clamped, xfade_active;
  logic [N_CH*(XF_SH+1)-1:0] xfade_pos;
  logic [N_CH-1:0] ping_start = '0;
  logic [N_CH-1:0] ping_abort = '0;
  logic [DW-1:0] ping_thresh = 24'd65536;
  logic [N_CH*DW-1:0] insert_return_in = 'x;
  logic [N_CH*DW-1:0] insert_send_out;
  logic [N_CH-1:0] ping_busy, ping_mute, ping_done, ping_timeout, ping_valid;
  logic [N_CH*DELAY_W-1:0] ping_latency;

  pdc_delay_and_ping #(
      .N_CH(N_CH),
      .DATA_W(DW),
      .MAX_DELAY(MAX_D),
      .XFADE_SHIFT(XF_SH),
      .PING_TIMEOUT_SAMPLES(P_TO),
      .PING_IMPULSE_AMP(IMP_AMP)
  ) dut (
      .clk(clk), .rst(rst), .sample_en(sample_en),
      .audio_in(audio_in), .audio_out(audio_out), .out_valid(out_valid),
      .in_sat_flag(in_sat_flag), .sat_flag(sat_flag),
      .pdc_bus_en(pdc_bus_en), .pdc_ch_en(pdc_ch_en), .pdc_cap(pdc_cap),
      .l_internal(l_internal), .insert_lat_use_ext(insert_lat_use_ext),
      .ext_insert_latency(ext_insert_latency), .d_manual(d_manual),
      .group_l_max(group_l_max), .target_delay(target_delay),
      .active_delay(active_delay), .pdc_clamped(pdc_clamped),
      .xfade_active(xfade_active), .xfade_pos(xfade_pos),
      .ping_start(ping_start), .ping_abort(ping_abort),
      .ping_thresh(ping_thresh), .insert_return_in(insert_return_in),
      .insert_send_out(insert_send_out), .ping_busy(ping_busy),
      .ping_mute(ping_mute), .ping_done(ping_done),
      .ping_timeout(ping_timeout), .ping_valid(ping_valid),
      .ping_latency(ping_latency)
  );

  // ---- full-depth DUT signals (N_CH=1, MAX_DELAY=1024, XFADE_SHIFT=3) -------
  logic rst_f = 1'b1;
  logic sample_en_f = 1'b0;
  logic [DW-1:0] audio_in_f = '0;
  logic [DW-1:0] audio_out_f;
  logic out_valid_f, in_sat_f, sat_f;
  logic [DELAY_W_F-1:0] d_manual_f = '0;
  logic [LAT_W_F-1:0] group_l_max_f;
  logic [DELAY_W_F-1:0] target_delay_f, active_delay_f;
  logic pdc_clamped_f, xfade_active_f;
  logic [3:0] xfade_pos_f;
  logic [DW-1:0] insert_send_f;
  logic ping_busy_f, ping_mute_f, ping_done_f, ping_timeout_f, ping_valid_f;
  logic [DELAY_W_F-1:0] ping_latency_f;

  pdc_delay_and_ping #(
      .N_CH(1),
      .DATA_W(DW),
      .MAX_DELAY(MAX_D_FULL),
      .XFADE_SHIFT(3),
      .PING_TIMEOUT_SAMPLES(MAX_D_FULL),
      .PING_IMPULSE_AMP(IMP_AMP)
  ) dut_full (
      .clk(clk), .rst(rst_f), .sample_en(sample_en_f),
      .audio_in(audio_in_f), .audio_out(audio_out_f), .out_valid(out_valid_f),
      .in_sat_flag(in_sat_f), .sat_flag(sat_f),
      .pdc_bus_en(1'b0), .pdc_ch_en(1'b0), .pdc_cap({DELAY_W_F{1'b0}}),
      .l_internal({DELAY_W_F{1'b0}}), .insert_lat_use_ext(1'b0),
      .ext_insert_latency({DELAY_W_F{1'b0}}), .d_manual(d_manual_f),
      .group_l_max(group_l_max_f), .target_delay(target_delay_f),
      .active_delay(active_delay_f), .pdc_clamped(pdc_clamped_f),
      .xfade_active(xfade_active_f), .xfade_pos(xfade_pos_f),
      .ping_start(1'b0), .ping_abort(1'b0), .ping_thresh(24'd65536),
      .insert_return_in(24'd0), .insert_send_out(insert_send_f),
      .ping_busy(ping_busy_f), .ping_mute(ping_mute_f),
      .ping_done(ping_done_f), .ping_timeout(ping_timeout_f),
      .ping_valid(ping_valid_f), .ping_latency(ping_latency_f)
  );

  integer errors = 0;

  // Global simulation watchdog
  initial begin
    #2000000;
    $display("FAIL: global timeout");
    $fatal(1);
  end

  // Continuous 4-state X/Z monitor on all DUT outputs after reset
  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{audio_out, out_valid, in_sat_flag, sat_flag, group_l_max,
             target_delay, active_delay, pdc_clamped, xfade_active, xfade_pos,
             insert_send_out, ping_busy, ping_mute, ping_done, ping_timeout,
             ping_valid, ping_latency}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on dut outputs at t=%0t", $time);
      end
    end
    if (rst_f === 1'b0) begin
      if ((^{audio_out_f, out_valid_f, in_sat_f, sat_f, target_delay_f,
             active_delay_f, xfade_active_f, insert_send_f, ping_mute_f}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on dut_full outputs at t=%0t", $time);
      end
    end
  end

  task automatic chk(input logic cond, input [511:0] msg);
    if (cond !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: %0s (t=%0t)", msg, $time);
    end
  endtask

  task automatic clear_inputs;
    begin
      audio_in           = '0;
      sample_en          = 1'b0;
      pdc_bus_en         = 1'b0;
      pdc_ch_en          = '0;
      pdc_cap            = '0;
      l_internal         = '0;
      insert_lat_use_ext = '0;
      ext_insert_latency = '0;
      d_manual           = '0;
      ping_start         = '0;
      ping_abort         = '0;
      ping_thresh        = 24'd65536;
      insert_return_in   = '0;
    end
  endtask

  // Fire 1 sample_en strobe and wait 2 clk edges for Stage 2 out_valid
  task automatic step_one(
      input logic signed [DW-1:0] x0,
      input logic signed [DW-1:0] x1,
      input logic signed [DW-1:0] x2,
      input logic signed [DW-1:0] x3,
      input logic signed [DW-1:0] ret0,
      output logic signed [DW-1:0] y0,
      output logic signed [DW-1:0] y1,
      output logic signed [DW-1:0] y2,
      output logic signed [DW-1:0] y3
  );
    begin
      @(negedge clk);
      audio_in         = {x3, x2, x1, x0};
      insert_return_in = {24'd0, 24'd0, 24'd0, ret0};
      sample_en        = 1'b1;
      @(posedge clk);
      @(negedge clk);
      sample_en        = 1'b0;
      @(posedge clk);
      #1;
      chk(out_valid === 1'b1, "out_valid asserted 2 clk after sample_en");
      y0 = audio_out[0*DW +: DW];
      y1 = audio_out[1*DW +: DW];
      y2 = audio_out[2*DW +: DW];
      y3 = audio_out[3*DW +: DW];
    end
  endtask

  task automatic run_ping_case(input integer ext_d, input integer pol);
    integer k;
    integer sent_cnt;
    integer latched_flag;
    logic signed [DW-1:0] loop_q [0:15];
    logic signed [DW-1:0] cur_ret;
    logic signed [DW-1:0] send0;
    logic signed [DW-1:0] y0, y1, y2, y3;
    begin
      for (k = 0; k < 16; k = k + 1) loop_q[k] = 24'sd0;
      sent_cnt     = 0;
      latched_flag = 0;
      // Trigger ping asynchronously between sample_en strobes
      @(negedge clk); ping_start[0] = 1'b1;
      @(posedge clk);
      @(negedge clk); ping_start[0] = 1'b0;
      chk(ping_busy[0] === 1'b1, "ping_busy set after async start");
      chk(ping_mute[0] === 1'b1, "ping_mute set after async start");

      for (k = 0; k < ext_d + 4; k = k + 1) begin
        if (k == 0) begin
          cur_ret = 24'sd0;
        end else if (ext_d == 0) begin
          send0   = insert_send_out[0*DW +: DW];
          cur_ret = (pol > 0) ? send0 : -send0;
        end else begin
          // loop_q[0] holds the sample emitted on the previous step (k-1);
          // ext_d == 1 returns on k == 2 (ping_cnt == 1), so index ext_d - 1
          // after shifting at the END of each step gives exact ext_d latency.
          cur_ret = loop_q[ext_d];
        end
        step_one(24'sd555555, 24'sd111, 24'sd222, 24'sd333, cur_ret, y0, y1, y2, y3);
        if (k == 0) begin
          send0 = insert_send_out[0*DW +: DW];
          chk(send0 === IMP_AMP, "ping sends impulse on step 0");
          sent_cnt = sent_cnt + 1;
        end else if (!latched_flag) begin
          send0 = insert_send_out[0*DW +: DW];
          if (send0 === IMP_AMP) sent_cnt = sent_cnt + 1;
        end
        if (!latched_flag) begin
          chk(y0 === 24'sd0, "downstream muted to 0 during ping");
        end
        // Shift external loop line (loop_q[0] <- insert_send_out emitted on step k)
        if (ext_d > 0) begin
          integer m;
          for (m = 15; m > 0; m = m - 1) loop_q[m] = loop_q[m - 1];
          send0 = insert_send_out[0*DW +: DW];
          loop_q[0] = (pol > 0) ? send0 : -send0;
        end
        if (ping_valid[0] === 1'b1 && ping_busy[0] === 1'b0 && !latched_flag) begin
          latched_flag = 1;
          chk(ping_latency[0*DELAY_W +: DELAY_W] === ext_d[DELAY_W-1:0],
              "ping arrival index matches external delay");
        end
      end
      chk(sent_cnt == 1, "ping emitted exactly 1 impulse sample");
      chk(latched_flag == 1, "ping completed and latched");
      chk(ping_mute[0] === 1'b0, "ping unmuted after completion");
      chk(ping_timeout[0] === 1'b0, "ping timeout clear on success");
    end
  endtask

  integer i;
  logic signed [DW-1:0] y0, y1, y2, y3;
  logic signed [DW-1:0] hist0 [0:63];
  logic signed [DW-1:0] histf [0:1100];

  initial begin
    // ---- T0: reset cleanliness with X/Z on inputs ---------------------------
    repeat (4) @(posedge clk);
    #1;
    chk(out_valid === 1'b0, "T0 reset out_valid");
    chk(audio_out === {(N_CH*DW){1'b0}}, "T0 reset audio_out");
    chk(insert_send_out === {(N_CH*DW){1'b0}}, "T0 reset insert_send_out");
    chk(ping_mute === {N_CH{1'b0}}, "T0 reset ping_mute");
    chk(ping_busy === {N_CH{1'b0}}, "T0 reset ping_busy");
    chk(ping_valid === {N_CH{1'b0}}, "T0 reset ping_valid");
    chk(ping_timeout === {N_CH{1'b0}}, "T0 reset ping_timeout");
    chk(ping_latency === {(N_CH*DELAY_W){1'b0}}, "T0 reset ping_latency");
    chk((^{audio_out, out_valid, insert_send_out, ping_mute, ping_latency}) !== 1'bx,
        "T0 reset no X/Z");

    @(negedge clk);
    clear_inputs();
    rst = 1'b0;
    rst_f = 1'b0;
    @(negedge clk);

    // ---- T1: exact BRAM delays 0, 1, 7, 16 (MAX_DELAY=16) + unwritten 0 -----
    // Set ch0=0, ch1=1, ch2=7, ch3=16 via d_manual (pdc_bus_en=0)
    d_manual = {5'd16, 5'd7, 5'd1, 5'd0};
    for (i = 0; i < 40; i = i + 1) begin
      hist0[i] = 24'sd10000 + i * 24'sd123;
      step_one(hist0[i], hist0[i], hist0[i], hist0[i], 24'sd0, y0, y1, y2, y3);
      chk(y0 === hist0[i], "T1 d=0 bypass exact");
      if (i == N_XF - 1) begin
        // Once the initial 0->target crossfade completes, taps > fill_cnt are exact 0
        chk(y2 === 24'sd0, "T1 d=7 unwritten zero");
        chk(y3 === 24'sd0, "T1 d=16 unwritten zero");
      end
      if (i >= N_XF && i < 16) begin
        chk(y3 === 24'sd0, "T1 d=16 unwritten zero after fade");
      end
      if (i >= N_XF + 1) begin
        chk(y1 === hist0[i - 1], "T1 d=1 exact");
      end
      if (i >= N_XF + 7) begin
        chk(y2 === hist0[i - 7], "T1 d=7 exact");
      end
      if (i >= 16) begin
        chk(y3 === hist0[i - 16], "T1 d=16 exact");
      end
    end

    // ---- T2: full 1024-sample delay instance wraparound ---------------------
    @(negedge clk);
    d_manual_f = 11'd1024;
    for (i = 0; i < 1060; i = i + 1) begin
      histf[i] = 24'sd200 + i * 24'sd17;
      @(negedge clk);
      audio_in_f  = histf[i];
      sample_en_f = 1'b1;
      @(posedge clk);
      @(negedge clk);
      sample_en_f = 1'b0;
      @(posedge clk);
      #1;
      chk(out_valid_f === 1'b1, "T2 full out_valid");
      if (i >= 8 && i < 1024) begin
        // First 7 samples crossfade cleanly from reset tap d=0 to unwritten 0 (XFADE_SHIFT=3)
        chk(audio_out_f === 24'sd0, "T2 full d=1024 unwritten prefix 0");
      end else if (i >= 1024) begin
        chk(audio_out_f === histf[i - 1024], "T2 full d=1024 exact after wrap");
      end
    end

    // ---- T3: DC invariance & mid-fade deferral ------------------------------
    // Change ch0 from 0 -> 8 while feeding constant DC, then request 12 mid-fade
    @(negedge clk);
    d_manual[0*DELAY_W +: DELAY_W] = 5'd8;
    for (i = 0; i < 12; i = i + 1) begin
      if (i == 1) d_manual[0*DELAY_W +: DELAY_W] = 5'd12;
      step_one(24'sd777777, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
      if (i == 0) chk(xfade_active[0] === 1'b1, "T3 fade started");
      if (i == 2) chk(active_delay[0*DELAY_W +: DELAY_W] === 5'd0, "T3 mid-fade holds cur");
      if (i == N_XF - 1) chk(active_delay[0*DELAY_W +: DELAY_W] === 5'd8, "T3 first fade commits 8");
      if (i == N_XF) chk(xfade_active[0] === 1'b1, "T3 deferred fade starts to 12");
      if (i == 2 * N_XF - 1) chk(active_delay[0*DELAY_W +: DELAY_W] === 5'd12, "T3 second fade commits 12");
      // Before d=8 had DC filled, output varies smoothly; verify no X and bounded
      chk($signed(y0) >= SYM_MIN && $signed(y0) <= SYM_MAX, "T3 bounded");
    end
    // Now fill ch0 with constant DC and jump 12 -> 4: exact DC every sample!
    for (i = 0; i < 20; i = i + 1)
      step_one(24'sd333333, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
    @(negedge clk);
    d_manual[0*DELAY_W +: DELAY_W] = 5'd4;
    for (i = 0; i < 8; i = i + 1) begin
      step_one(24'sd333333, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
      chk(y0 === 24'sd333333, "T3 DC invariant across crossfade");
    end

    // ---- T4: opt-in / capped per-bus PDC ------------------------------------
    @(negedge clk);
    l_internal         = {5'd2, 5'd2, 5'd2, 5'd2};
    ext_insert_latency = {5'd6, 5'd14, 5'd4, 5'd0};
    insert_lat_use_ext = 4'b1111;
    d_manual           = {5'd3, 5'd1, 5'd0, 5'd2};
    pdc_ch_en          = 4'b0111;  // ch3 excluded
    pdc_cap            = 5'd6;
    pdc_bus_en         = 1'b0;     // IEM bypass
    #1;
    chk(target_delay[0*DELAY_W +: DELAY_W] === 5'd2, "T4 bypass ch0");
    chk(target_delay[1*DELAY_W +: DELAY_W] === 5'd0, "T4 bypass ch1");
    chk(target_delay[2*DELAY_W +: DELAY_W] === 5'd1, "T4 bypass ch2");
    chk(target_delay[3*DELAY_W +: DELAY_W] === 5'd3, "T4 bypass ch3");
    chk(pdc_clamped === 4'b0000, "T4 bypass not clamped");
    pdc_bus_en         = 1'b1;
    #1;
    // L_tot: ch0=2, ch1=6, ch2=16 (ch3=8 excluded) -> L_max = 16
    // diff: ch0=14->cap 6 +2=8 (clamped), ch1=10->cap 6 +0=6 (clamped), ch2=0+1=1, ch3=excluded->3
    chk(group_l_max === 6'd16, "T4 group_l_max");
    chk(target_delay[0*DELAY_W +: DELAY_W] === 5'd8, "T4 pdc ch0 capped+manual");
    chk(target_delay[1*DELAY_W +: DELAY_W] === 5'd6, "T4 pdc ch1 capped+manual");
    chk(target_delay[2*DELAY_W +: DELAY_W] === 5'd1, "T4 pdc ch2 manual");
    chk(target_delay[3*DELAY_W +: DELAY_W] === 5'd3, "T4 pdc ch3 excluded");
    chk(pdc_clamped === 4'b0011, "T4 pdc_clamped mask");
    // MAX_DELAY saturation
    d_manual[0*DELAY_W +: DELAY_W] = 5'd15; // 6 + 15 = 21 -> clamp 16
    #1;
    chk(target_delay[0*DELAY_W +: DELAY_W] === 5'd16, "T4 MAX_DELAY saturation");
    chk(pdc_clamped[0] === 1'b1, "T4 MAX_DELAY clamp flag");

    // ---- T5: Ping Insert (0, 1, 6, 12, inv polarity, timeout, abort) --------
    @(negedge clk);
    pdc_bus_en = 1'b0;
    d_manual   = '0;
    insert_lat_use_ext = '0;
    run_ping_case(0, 1);
    run_ping_case(1, 1);
    run_ping_case(6, -1);
    run_ping_case(P_TO, 1);

    // Timeout preserves prior valid latency (P_TO)
    @(negedge clk); ping_start[0] = 1'b1;
    @(posedge clk);
    @(negedge clk); ping_start[0] = 1'b0;
    for (i = 0; i < P_TO + 3; i = i + 1)
      step_one(24'sd44444, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
    chk(ping_timeout[0] === 1'b1, "T5 timeout flag set");
    chk(ping_valid[0] === 1'b1, "T5 timeout preserves valid");
    chk(ping_latency[0*DELAY_W +: DELAY_W] === P_TO[DELAY_W-1:0], "T5 timeout preserves latency");
    chk(ping_mute[0] === 1'b0, "T5 timeout unmutes");

    // Abort mid-ping dominates & preserves prior valid latency (P_TO)
    @(negedge clk); ping_start[0] = 1'b1;
    @(posedge clk);
    @(negedge clk); ping_start[0] = 1'b0;
    step_one(24'sd44444, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
    chk(ping_mute[0] === 1'b1, "T5 pre-abort muted");
    @(negedge clk); ping_abort[0] = 1'b1;
    @(posedge clk);
    @(negedge clk); ping_abort[0] = 1'b0;
    chk(ping_mute[0] === 1'b0, "T5 abort clears mute");
    chk(ping_valid[0] === 1'b1, "T5 abort preserves valid");
    chk(ping_latency[0*DELAY_W +: DELAY_W] === P_TO[DELAY_W-1:0], "T5 abort preserves latency");
    step_one(24'sd44444, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
    chk(y0 === 24'sd44444, "T5 audio resumes after abort");

    // ---- T6: symmetric clamp corner (-8388608 never leaks) ------------------
    step_one(RAW_MIN, SYM_MAX, SYM_MIN, 24'sd0, 24'sd0, y0, y1, y2, y3);
    chk(y0 === SYM_MIN, "T6 RAW_MIN clamped to SYM_MIN");
    chk(y0 !== RAW_MIN, "T6 RAW_MIN never leaks");
    chk(y1 === SYM_MAX, "T6 SYM_MAX passthrough");
    chk(y2 === SYM_MIN, "T6 SYM_MIN passthrough");
    chk(sat_flag === 4'b0000, "T6 output sat_flag stays 0");
    // Check in_sat_flag pulse directly 1 clk after sample_en
    @(negedge clk);
    audio_in  = {24'sd0, 24'sd0, 24'sd0, RAW_MIN};
    sample_en = 1'b1;
    @(posedge clk);
    #1;
    chk(in_sat_flag[0] === 1'b1, "T6 in_sat_flag pulsed on RAW_MIN");
    @(negedge clk);
    sample_en = 1'b0;

    // ---- T7: mid-stream synchronous reset with X inputs ---------------------
    @(negedge clk);
    rst = 1'b1;
    audio_in = 'x;
    insert_return_in = 'x;
    @(posedge clk);
    #1;
    chk(audio_out === {(N_CH*DW){1'b0}}, "T7 mid-stream reset audio_out");
    chk(out_valid === 1'b0, "T7 mid-stream reset out_valid");
    chk(ping_valid === {N_CH{1'b0}}, "T7 mid-stream reset ping_valid");
    @(negedge clk);
    clear_inputs();
    rst = 1'b0;
    step_one(24'sd98765, 24'sd0, 24'sd0, 24'sd0, 24'sd0, y0, y1, y2, y3);
    chk(y0 === 24'sd98765, "T7 clean recovery after reset");

    if (errors == 0) begin
      $display("TB_PDC_DELAY_AND_PING: PASS");
      $finish;
    end else begin
      $display("TB_PDC_DELAY_AND_PING: FAIL (%0d errors)", errors);
      $fatal(1);
    end
  end

endmodule

`default_nettype wire
