// -----------------------------------------------------------------------------
// tb_unit_failover_crossfader -- 4-state Icarus (-g2012) directed testbench for
//   GAP-12 unit_failover_crossfader. Checks: reset cleanliness (0 X/Z), steady
//   primary passthrough, heartbeat-timeout failover with an EXACT N-sample ramp
//   (pri==bak==const => 0-LSB step error across the whole ramp), latch mode holds
//   on backup until clear_fault, auto-recover waits the full RECOVER_HOLD_SAMPLES
//   and a brief glitch resets the recovery counter, and the symmetric clamp
//   corner (-8388608 never leaks; round-nearest ties+inf bit-exact vs a 64-bit
//   reference). Prints TB_UNIT_FAILOVER_CROSSFADER: PASS on exit 0.
//
// HB_TIMEOUT_CYCLES overridden to 64 (from 1024) only to keep sim short; the
// watchdog logic is identical. RECOVER_HOLD_SAMPLES=16, XFADE_SHIFT=2 (defaults).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_unit_failover_crossfader;

  localparam int DW    = 24;
  localparam int SHIFT = 2;
  localparam int N     = (1 << SHIFT);   // 4
  localparam int HALF  = (1 << (SHIFT-1));// 2
  localparam logic [SHIFT:0] POS_N = N;
  localparam int HB_TO = 64;
  localparam int HOLD  = 16;

  logic clk, rst, sample_en;
  logic signed [DW-1:0] pri_in, bak_in;
  logic pri_hb, force_backup, auto_recover, clear_fault;
  logic signed [DW-1:0] audio_out;
  logic active_is_backup, fault_latched;
  logic [SHIFT:0] xfade_pos;

  integer errors = 0;
  integer pos_ref = 0;
  integer i;
  reg signed [DW-1:0] K;
  reg hb_enable = 1'b0;
  integer hb_div = 0;

  unit_failover_crossfader #(
      .DATA_W(DW), .XFADE_SHIFT(SHIFT),
      .HB_TIMEOUT_CYCLES(HB_TO), .RECOVER_HOLD_SAMPLES(HOLD)
  ) dut (
      .clk(clk), .rst(rst), .sample_en(sample_en),
      .pri_in(pri_in), .bak_in(bak_in), .pri_hb(pri_hb),
      .force_backup(force_backup), .auto_recover(auto_recover),
      .clear_fault(clear_fault), .audio_out(audio_out),
      .active_is_backup(active_is_backup), .fault_latched(fault_latched),
      .xfade_pos(xfade_pos)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  // heartbeat generator: 1-clk pulse every 32 clk while hb_enable (timeout 64)
  always @(negedge clk) begin
    if (rst) begin
      pri_hb <= 1'b0; hb_div <= 0;
    end else begin
      pri_hb <= hb_enable && (hb_div == 0);
      if (hb_div == 31) hb_div <= 0; else hb_div <= hb_div + 1;
    end
  end

  // continuous X/Z monitor on all outputs (out of reset)
  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{audio_out, active_is_backup, fault_latched, xfade_pos}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs t=%0t", $time);
      end
    end
  end

  // global watchdog (sim time)
  initial begin
    #5000000;
    $display("FAIL: global timeout");
    $fatal(1);
  end

  // 64-bit reference: exact sum, round-nearest ties+inf, symmetric clamp
  function automatic logic signed [DW-1:0] ref_mix(
      input logic signed [DW-1:0] p, input logic signed [DW-1:0] b, input integer pos);
    longint pp, bb, acc, sh;
    begin
      pp = p; bb = b;
      acc = pp * (N - pos) + bb * pos;
      sh  = (acc + HALF) >>> SHIFT;
      if (sh >  8388607) sh =  8388607;
      if (sh < -8388607) sh = -8388607;
      ref_mix = sh[DW-1:0];
    end
  endfunction

  task automatic chk(input cond, input [255:0] msg);
    if (!cond) begin errors = errors + 1; $display("FAIL: %0s", msg); end
  endtask

  task automatic wait_clks(input integer n);
    integer j; begin for (j = 0; j < n; j = j + 1) @(negedge clk); end
  endtask

  task automatic wait_fault;
    integer j; reg done;
    begin
      done = 1'b0;
      for (j = 0; (j < 300) && !done; j = j + 1) begin
        if (fault_latched === 1'b1) done = 1'b1; else @(negedge clk);
      end
      if (!done) begin errors = errors + 1; $display("FAIL: fault never latched"); end
    end
  endtask

  // one sample strobe; checks audio (vs CURRENT pos_ref) and pos (vs exp_pos_after)
  task automatic do_sample(input logic signed [DW-1:0] p,
                           input logic signed [DW-1:0] b,
                           input integer exp_pos_after);
    logic signed [DW-1:0] exp;
    begin
      exp = ref_mix(p, b, pos_ref);
      @(negedge clk); pri_in = p; bak_in = b; sample_en = 1'b1;
      @(posedge clk);
      @(negedge clk); sample_en = 1'b0;
      if (audio_out !== exp) begin
        errors = errors + 1;
        $display("FAIL audio pos=%0d exp=%0d got=%0d t=%0t", pos_ref, exp, audio_out, $time);
      end
      if (xfade_pos !== exp_pos_after[SHIFT:0]) begin
        errors = errors + 1;
        $display("FAIL pos exp=%0d got=%0d t=%0t", exp_pos_after, xfade_pos, $time);
      end
      pos_ref = exp_pos_after;
    end
  endtask

  task automatic ramp_up(input logic signed [DW-1:0] p, input logic signed [DW-1:0] b);
    integer j; begin for (j = 0; j < N; j = j + 1) do_sample(p, b, pos_ref + 1); end
  endtask

  task automatic ramp_down(input logic signed [DW-1:0] p, input logic signed [DW-1:0] b);
    integer j; begin for (j = 0; j < N; j = j + 1) do_sample(p, b, pos_ref - 1); end
  endtask

  task automatic hold_at(input logic signed [DW-1:0] p, input logic signed [DW-1:0] b,
                         input integer n);
    integer j; begin for (j = 0; j < n; j = j + 1) do_sample(p, b, pos_ref); end
  endtask

  task automatic pulse_clear;
    begin
      @(negedge clk); clear_fault = 1'b1;
      @(negedge clk); clear_fault = 1'b0;
    end
  endtask

  initial begin
    rst = 1'b1; sample_en = 1'b0; pri_in = '0; bak_in = '0;
    force_backup = 1'b0; auto_recover = 1'b0; clear_fault = 1'b0;
    hb_enable = 1'b0; pos_ref = 0; errors = 0;
    repeat (4) @(negedge clk);

    // ---- Test 0: reset cleanliness ------------------------------------------
    chk(audio_out === 24'sd0,        "reset audio zero");
    chk(xfade_pos === 3'd0,          "reset pos zero");
    chk(active_is_backup === 1'b0,   "reset active low");
    chk(fault_latched === 1'b0,      "reset fault low");
    chk((^{audio_out, active_is_backup, fault_latched, xfade_pos}) !== 1'bx, "reset no X");
    @(negedge clk); rst = 1'b0;

    // ---- Test 1: steady primary passthrough (hb alive) ----------------------
    hb_enable <= 1'b1;
    wait_clks(40);
    for (i = 0; i < 8; i = i + 1)
      do_sample(24'sd100000 + i * 24'sd11111, -24'sd200000, 0);
    chk(active_is_backup === 1'b0, "steady active low");
    chk(fault_latched === 1'b0,    "steady fault low");

    // ---- Test 2: hb timeout -> EXACT N-sample ramp, pri==bak==const (0 LSB) --
    K = 24'sd1234567;
    hb_enable <= 1'b0;
    wait_fault();
    ramp_up(K, K);                       // pos 0->1->2->3->4, audio==K every step
    chk(active_is_backup === 1'b1, "failover active");
    chk(fault_latched === 1'b1,    "failover fault");
    chk(xfade_pos === POS_N,       "failover pos==N");

    // ---- Test 3: latch mode holds until clear_fault, then ramps back --------
    auto_recover <= 1'b0;
    hb_enable <= 1'b1;
    wait_clks(40);
    hold_at(K, K, 40);                   // > HOLD samples, must stay on backup
    chk(active_is_backup === 1'b1, "latch hold active");
    chk(fault_latched === 1'b1,    "latch hold fault");
    chk(xfade_pos === POS_N,       "latch hold pos==N");
    pulse_clear();
    chk(fault_latched === 1'b0,    "clear_fault clears latch");
    ramp_down(24'sd1000000, -24'sd1000000);   // weighted mix verified bit-exact
    chk(active_is_backup === 1'b0, "latch recover active low");
    chk(fault_latched === 1'b0,    "latch recover fault low");

    // ---- Test 4: auto-recover full hold-off + glitch resets counter ---------
    auto_recover <= 1'b1;
    hb_enable <= 1'b0;
    wait_fault();
    ramp_up(24'sd1000000, -24'sd1000000);
    chk(active_is_backup === 1'b1, "auto failover active");
    hb_enable <= 1'b1;
    wait_clks(40);
    hold_at(24'sd1000000, -24'sd1000000, 15);  // 15 healthy (< HOLD), stay backup
    chk(xfade_pos === POS_N, "pre-glitch pos==N");
    hb_enable <= 1'b0;                       // brief glitch: hb re-expires
    wait_clks(120);                          // > HB_TO, hold counter resets
    hb_enable <= 1'b1;
    wait_clks(40);                           // hb pulse resumes
    hold_at(24'sd1000000, -24'sd1000000, 16); // FULL HOLD healthy, still backup
    chk(xfade_pos === POS_N, "post-glitch full hold pos==N");
    ramp_down(24'sd1000000, -24'sd1000000);   // now ramp back
    chk(active_is_backup === 1'b0, "auto recover active low");
    chk(fault_latched === 1'b0,    "auto recover fault low");

    // ---- Test 5: symmetric clamp corner (-8388608 never leaks) --------------
    force_backup <= 1'b1;
    ramp_up(24'sh800000, 24'sh800000);        // every step clamps to -8388607
    chk(audio_out !== 24'sh800000, "corner -8388608 no leak");
    force_backup <= 1'b0;
    hold_at(24'sh800000, 24'sh800000, 16);
    ramp_down(24'sh800000, 24'sh800000);
    chk(active_is_backup === 1'b0, "corner recover");
    do_sample(24'sh7FFFFF, 24'sh7FFFFF, 0);   // +8388607 passthrough unchanged
    chk(audio_out === 24'sh7FFFFF, "max passthrough");
    force_backup <= 1'b1;                     // asymmetric corners: floor rounding
    ramp_up(24'sh800000, 24'sh7FFFFF);
    force_backup <= 1'b0;
    hold_at(24'sh800000, 24'sh7FFFFF, 16);
    ramp_down(24'sh800000, 24'sh7FFFFF);
    chk(active_is_backup === 1'b0, "asym recover");

    // ---- result -------------------------------------------------------------
    if (errors == 0) begin
      $display("TB_UNIT_FAILOVER_CROSSFADER: PASS");
      $finish;
    end else begin
      $display("TB_UNIT_FAILOVER_CROSSFADER: FAIL (%0d errors)", errors);
      $fatal(1);
    end
  end

endmodule

`default_nettype wire
