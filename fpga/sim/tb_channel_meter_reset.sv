// -----------------------------------------------------------------------------
// tb_channel_meter_reset — 4-state Icarus (-g2012) reset / X-propagation test.
//   * inputs driven X during reset; all readouts + internal state must be
//     X-free and zero after the synchronous reset edge.
//   * reset is synchronous (state does NOT clear before the posedge).
//   * mid-stream reset + randomized stimulus with continuous X checks.
// Bit-exact arithmetic is owned by the cocotb scoreboard
// (test_channel_meter_and_hit_det.py); this TB guards 4-state cleanliness.
//
// Build/run (repo root):
//   iverilog -g2012 -o build/tb_channel_meter_reset.vvp \
//       fpga/rtl/channel_meter_and_hit_det.sv fpga/sim/tb_channel_meter_reset.sv
//   vvp build/tb_channel_meter_reset.vvp     # prints TB_CHANNEL_METER_RESET: PASS
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_channel_meter_reset;

  localparam int N   = 4;
  localparam int DW  = 24;
  localparam int HCW = 16;
  localparam int CW  = 2;          // $clog2(4)

  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst = 1'b1;
  logic in_valid = 1'bx;
  logic [CW-1:0] in_ch = {CW{1'bx}};
  logic signed [DW-1:0] in_sample = {DW{1'bx}};
  logic [15:0] peak_decay = {16{1'bx}};
  logic [N-1:0] clr_clip = {N{1'bx}};
  logic clr_clip_all = 1'bx;
  logic [N-1:0] clr_peak = {N{1'bx}};
  logic clr_peak_all = 1'bx;

  wire in_ready;
  wire [N*DW-1:0] meter_peak, env_fast_level, base_level;
  wire [N-1:0] clip_flag, hit_pulse;
  wire hit_any;
  wire [N*HCW-1:0] hit_count;

  channel_meter_and_hit_det #(.NUM_CHANNELS(N), .DATA_W(DW), .HIT_CNT_W(HCW)) dut (.*);

  integer errors = 0;
  integer i;
  reg [DW-1:0] peak_cap;

  task automatic chk_known;
    begin
      if ((^{meter_peak, env_fast_level, base_level, clip_flag, hit_pulse,
             hit_any, hit_count, in_ready,
             dut.peak_q[0], dut.peak_q[1], dut.peak_q[2], dut.peak_q[3],
             dut.envf_q[0], dut.envf_q[1], dut.envf_q[2], dut.envf_q[3],
             dut.envs_q[0], dut.envs_q[1], dut.envs_q[2], dut.envs_q[3],
             dut.clip_q[0], dut.clip_q[1], dut.clip_q[2], dut.clip_q[3],
             dut.refr_q[0], dut.refr_q[1], dut.refr_q[2], dut.refr_q[3],
             dut.cnt_q[0], dut.cnt_q[1], dut.cnt_q[2], dut.cnt_q[3]}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    begin
      if (meter_peak !== {(N*DW){1'b0}})     begin errors=errors+1; $display("FAIL: meter_peak not cleared @%0t", $time); end
      if (env_fast_level !== {(N*DW){1'b0}}) begin errors=errors+1; $display("FAIL: env_fast not cleared @%0t", $time); end
      if (base_level !== {(N*DW){1'b0}})     begin errors=errors+1; $display("FAIL: base not cleared @%0t", $time); end
      if (clip_flag !== {N{1'b0}})           begin errors=errors+1; $display("FAIL: clip not cleared @%0t", $time); end
      if (hit_pulse !== {N{1'b0}})           begin errors=errors+1; $display("FAIL: hit_pulse not cleared @%0t", $time); end
      if (hit_count !== {(N*HCW){1'b0}})     begin errors=errors+1; $display("FAIL: hit_count not cleared @%0t", $time); end
      if (hit_any !== 1'b0)                  begin errors=errors+1; $display("FAIL: hit_any not cleared @%0t", $time); end
      if (in_ready !== 1'b1)                 begin errors=errors+1; $display("FAIL: in_ready not 1 @%0t", $time); end
    end
  endtask

  task automatic drive(input logic v, input logic [CW-1:0] c,
                       input logic signed [DW-1:0] s);
    begin
      @(negedge clk); in_valid = v; in_ch = c; in_sample = s;
      @(negedge clk); in_valid = 1'b0;
      chk_known;
    end
  endtask

  initial begin
    // X inputs held through reset; outputs must settle X-free + zero.
    repeat (3) @(posedge clk);
    #1;
    chk_known;
    chk_reset_cleared;

    @(negedge clk);
    rst = 1'b0; in_valid = 1'b0; in_ch = 2'd0; in_sample = 24'sd0;
    peak_decay = 16'hFFFF; clr_clip = {N{1'b0}}; clr_clip_all = 1'b0;
    clr_peak = {N{1'b0}}; clr_peak_all = 1'b0;
    repeat (4) begin @(negedge clk); chk_known;
      if (hit_pulse !== {N{1'b0}}) begin errors=errors+1; $display("FAIL: spurious hit @%0t", $time); end
    end

    // attack + hold + hit on ch0
    drive(1'b1, 2'd0, 24'sh400000);
    if (dut.peak_q[0] !== 24'h400000) begin errors=errors+1; $display("FAIL: peak attack @%0t", $time); end
    if (dut.cnt_q[0] === {HCW{1'b0}}) begin errors=errors+1; $display("FAIL: expected a hit @%0t", $time); end
    // negative full-scale -> clip on ch1
    drive(1'b1, 2'd1, -24'sh800000);
    if (dut.clip_q[1] !== 1'b1) begin errors=errors+1; $display("FAIL: clip not set @%0t", $time); end
    // per-channel clip clear
    @(negedge clk); clr_clip = 4'b0010;
    @(negedge clk); clr_clip = 4'b0000;
    if (dut.clip_q[1] !== 1'b0) begin errors=errors+1; $display("FAIL: clip not cleared @%0t", $time); end
    // global peak clear
    @(negedge clk); clr_peak_all = 1'b1;
    @(negedge clk); clr_peak_all = 1'b0;
    if (meter_peak !== {(N*DW){1'b0}}) begin errors=errors+1; $display("FAIL: global peak clear @%0t", $time); end

    // build state, then verify reset is SYNCHRONOUS
    drive(1'b1, 2'd2, 24'sh7FFFFF);
    drive(1'b1, 2'd3, -24'sh700000);
    @(negedge clk);
    peak_cap = dut.peak_q[2];
    if (peak_cap === {DW{1'b0}}) begin errors=errors+1; $display("FAIL: no state before reset @%0t", $time); end
    rst = 1'b1;
    #1;
    if (dut.peak_q[2] !== peak_cap) begin errors=errors+1; $display("FAIL: reset acted asynchronously @%0t", $time); end
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0;
    @(negedge clk); chk_known;

    // randomized stimulus, continuous X checks (inputs known, valid toggling)
    @(negedge clk);
    for (i = 0; i < 400; i = i + 1) begin
      in_valid = ($random % 3) != 0;
      in_ch    = $random % N;
      in_sample = $random;
      peak_decay = ($random % 2) ? 16'hFFFF : 16'd60000;
      clr_clip = (($random % 23) == 0) ? ($random & 4'hF) : 4'h0;
      clr_peak = (($random % 29) == 0) ? ($random & 4'hF) : 4'h0;
      clr_clip_all = (($random % 41) == 0);
      clr_peak_all = (($random % 43) == 0);
      @(negedge clk);
      chk_known;
    end
    in_valid = 1'b0; clr_clip = 0; clr_peak = 0; clr_clip_all = 0; clr_peak_all = 0;
    @(negedge clk); chk_known;

    if (errors == 0) $display("TB_CHANNEL_METER_RESET: PASS (0 errors)");
    else             $display("TB_CHANNEL_METER_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #2000000;
    $display("TB_CHANNEL_METER_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
