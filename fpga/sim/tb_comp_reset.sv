// -----------------------------------------------------------------------------
// tb_comp_reset — 4-state Icarus Verilog reset/X-propagation test for
//                 compressor_core. Golden vectors below were computed by
//                 EXECUTING the frozen oracle comp_bit_accurate (Python), not
//                 by RTL simulation. RTL sim status: pending CI.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   python3 fpga/sim/gen_comp_luts.py
//   iverilog -g2012 -I fpga/rtl -o build/tb_comp_reset.vvp \
//       fpga/rtl/compressor_core.sv fpga/sim/tb_comp_reset.sv
//   vvp build/tb_comp_reset.vvp     # prints "TB_COMP_RESET: PASS (0 errors)"
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_comp_reset;

  localparam int CW = 32;   // Q0.31 coefficient / residue word
  localparam int EW = 25;   // Q9.15 envelope word

  logic clk = 1'b0;
  logic rst = 1'b1;
  logic signed [23:0] x_in = {24{1'bx}};
  logic x_valid = 1'bx;
  wire  x_ready;
  wire  signed [23:0] y_out;
  wire  y_valid;
  logic y_ready = 1'b0;
  wire  sat_flag;
  wire  signed [EW-1:0] gr_meter;
  logic bypass = 1'bx;
  logic param_we = 1'b1;
  logic [2:0] param_addr = {3{1'bx}};
  logic signed [CW-1:0] param_wdata = {CW{1'bx}};
  logic param_det = 1'bx;
  logic param_commit = 1'bx;

  integer errors = 0;
  integer i;
  reg signed [EW-1:0] gr_cap;
  reg signed [CW-1:0] rgr_cap;
  reg signed [47:0]   p_cap;
  reg signed [CW-1:0] rp_cap;

  compressor_core #(.FS_HZ(48000)) dut (.*);

  always #5 clk = ~clk;

  // Golden packets (Q0.31 coeffs; Q9.15 words sign-extended) + oracle vectors.
  // PEAK: T=-20 R=4 W=6 ta=1ms tr=10ms mk=0 rms=10ms, FS impulse -> silence.
  reg signed [CW-1:0] pkt_peak [0:7];
  reg signed [23:0]   pk_y  [0:15];
  reg signed [EW-1:0] pk_gr [0:15];
  // RMS: same words, det=1, FS DC step.
  reg signed [23:0]   rms_y  [0:7];
  reg signed [EW-1:0] rms_gr [0:7];
  // MK: T=0 R=1 W=0 mk=+24dB (pure gain 15.85) -> symmetric saturation.
  reg signed [CW-1:0] pkt_mk [0:7];
  reg signed [23:0]   mk_x [0:3];
  reg signed [23:0]   mk_y [0:3];

  initial begin
    pkt_peak[0] = -32'sd655360;    // T_q   (-20 dB, Q9.15)
    pkt_peak[1] =  32'sd196608;    // W_q   (6 dB)
    pkt_peak[2] =  32'sd1610612736;// slope_q (1-1/4)
    pkt_peak[3] =  32'sd134217728; // knee_q  (slope/(2*6))
    pkt_peak[4] =  32'sd44276428;  // beta_attack (1 ms)
    pkt_peak[5] =  32'sd4469267;   // beta_release (10 ms)
    pkt_peak[6] =  32'sd4469267;   // beta_rms (10 ms)
    pkt_peak[7] =  32'sd0;         // makeup_q
    pk_y[0]=24'sd8095316;
    for (i = 1; i < 16; i = i + 1) pk_y[i] = 24'sd0;
    pk_gr[0]=25'sd10134; pk_gr[1]=25'sd10113; pk_gr[2]=25'sd10092;
    pk_gr[3]=25'sd10071; pk_gr[4]=25'sd10050; pk_gr[5]=25'sd10029;
    pk_gr[6]=25'sd10008; pk_gr[7]=25'sd9987;  pk_gr[8]=25'sd9967;
    pk_gr[9]=25'sd9946;  pk_gr[10]=25'sd9925; pk_gr[11]=25'sd9904;
    pk_gr[12]=25'sd9884; pk_gr[13]=25'sd9863; pk_gr[14]=25'sd9843;
    pk_gr[15]=25'sd9822;
    rms_y[0]=24'sd8388607; rms_y[1]=24'sd8388607; rms_y[2]=24'sd8387548;
    rms_y[3]=24'sd8381548; rms_y[4]=24'sd8369370; rms_y[5]=24'sd8350662;
    rms_y[6]=24'sd8325071; rms_y[7]=24'sd8293182;
    rms_gr[0]=25'sd0;   rms_gr[1]=25'sd0;   rms_gr[2]=25'sd38;
    rms_gr[3]=25'sd239; rms_gr[4]=25'sd655; rms_gr[5]=25'sd1297;
    rms_gr[6]=25'sd2167; rms_gr[7]=25'sd3256;
    pkt_mk[0] = 32'sd0;          // T=0
    pkt_mk[1] = 32'sd0;          // W=0 (hard)
    pkt_mk[2] = 32'sd0;          // slope=0 (R=1)
    pkt_mk[3] = 32'sd0;          // knee=0
    pkt_mk[4] = 32'sd44276428;
    pkt_mk[5] = 32'sd4469267;
    pkt_mk[6] = 32'sd4469267;
    pkt_mk[7] = 32'sd786432;     // makeup=+24 dB
    mk_x[0]=24'sd8388607; mk_x[1]=-24'sd8388607;
    mk_x[2]=24'sd4194304; mk_x[3]=-24'sd4194304;
    mk_y[0]=24'sd8388607; mk_y[1]=-24'sd8388607;
    mk_y[2]=24'sd8388607; mk_y[3]=-24'sd8388607;
  end

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_comp_reset.vcd");
    $dumpvars(0, tb_comp_reset);
  end
`endif

  task automatic chk_known;
    begin
      if ((^{y_out, gr_meter, sat_flag, y_valid, x_ready, dut.gr_env, dut.r_gr,
             dut.p_rms, dut.r_p, dut.pend, dut.act_det, dut.act[0], dut.sh[0]}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    begin
      if (dut.gr_env !== 25'sd0)  begin errors=errors+1; $display("FAIL: gr_env not cleared @%0t", $time); end
      if (dut.r_gr   !== 32'sd0)  begin errors=errors+1; $display("FAIL: r_gr not cleared @%0t", $time); end
      if (dut.p_rms  !== 48'sd0)  begin errors=errors+1; $display("FAIL: p_rms not cleared @%0t", $time); end
      if (dut.r_p    !== 32'sd0)  begin errors=errors+1; $display("FAIL: r_p not cleared @%0t", $time); end
      if (y_out      !== 24'sd0)  begin errors=errors+1; $display("FAIL: y_out not cleared @%0t", $time); end
      if (gr_meter   !== 25'sd0)  begin errors=errors+1; $display("FAIL: gr_meter not cleared @%0t", $time); end
      if (sat_flag   !== 1'b0)    begin errors=errors+1; $display("FAIL: sat_flag not cleared @%0t", $time); end
      if (y_valid    !== 1'b0)    begin errors=errors+1; $display("FAIL: y_valid not cleared @%0t", $time); end
      if (x_ready    !== 1'b1)    begin errors=errors+1; $display("FAIL: x_ready not 1 after reset @%0t", $time); end
      if (dut.pend   !== 1'b0)    begin errors=errors+1; $display("FAIL: pend not cleared @%0t", $time); end
      if (dut.act[0] !== 32'sd0)  begin errors=errors+1; $display("FAIL: act not cleared @%0t", $time); end
      if (dut.sh[0]  !== 32'sd0)  begin errors=errors+1; $display("FAIL: sh not cleared @%0t", $time); end
      if (dut.act_det !== 1'b0)   begin errors=errors+1; $display("FAIL: act_det not cleared @%0t", $time); end
      if (dut.sh_det  !== 1'b0)   begin errors=errors+1; $display("FAIL: sh_det not cleared @%0t", $time); end
    end
  endtask

  task automatic drive_check(input logic signed [23:0] v,
                             input logic signed [23:0] ey,
                             input logic signed [EW-1:0] egr, input logic ef);
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; bypass = 1'b0;
      @(negedge clk); x_valid = 1'b0;
      if (y_valid !== 1'b1) begin errors=errors+1; $display("FAIL: y_valid/=1 (x=%0d) @%0t", v, $time); end
      if (y_out !== ey)     begin errors=errors+1; $display("FAIL: y_out=%0d exp=%0d (x=%0d) @%0t", y_out, ey, v, $time); end
      if (gr_meter !== egr) begin errors=errors+1; $display("FAIL: gr=%0d exp=%0d (x=%0d) @%0t", gr_meter, egr, v, $time); end
      if (sat_flag !== ef)  begin errors=errors+1; $display("FAIL: sat_flag=%b exp=%b @%0t", sat_flag, ef, $time); end
      chk_known;
    end
  endtask

  task automatic load_pkt(input int which, input logic det);
    integer w;
    begin
      for (w = 0; w < 8; w = w + 1) begin
        @(negedge clk);
        param_we = 1'b1; param_addr = w[2:0];
        param_wdata = (which == 0) ? pkt_peak[w] : pkt_mk[w];
        param_det = det; param_commit = 1'b0;
      end
      @(negedge clk); param_we = 1'b0; param_commit = 1'b1;
      @(negedge clk); param_commit = 1'b0;
      if (dut.pend !== 1'b1) begin errors=errors+1; $display("FAIL: commit not pending @%0t", $time); end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk); rst = 1'b1;
      @(posedge clk); #1;
      chk_reset_cleared;
      @(negedge clk); rst = 1'b0;
      @(negedge clk); chk_known;
    end
  endtask

  initial begin
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = 24'sd0; bypass = 1'b0; y_ready = 1'b1;
    param_we = 1'b0; param_addr = 3'd0; param_wdata = {CW{1'b0}};
    param_det = 1'b0; param_commit = 1'b0;
    repeat (4) begin
      @(negedge clk);
      chk_known;
      if (y_valid !== 1'b0) begin errors=errors+1; $display("FAIL: spurious y_valid @%0t", $time); end
    end

    // All-zero packet is bit-exact unity (slope=0 -> GR=0 -> gain word 2^27).
    drive_check(24'sd1000,     24'sd1000,     25'sd0, 1'b0);
    drive_check(-24'sd123456,  -24'sd123456,  25'sd0, 1'b0);
    drive_check(24'sd8388607,  24'sd8388607,  25'sd0, 1'b0);
    drive_check(-24'sd8388607, -24'sd8388607, 25'sd0, 1'b0);
    drive_check(-24'sd8388608, -24'sd8388607, 25'sd0, 1'b0);  // input symmetric clamp
    drive_check(24'sd0,        24'sd0,        25'sd0, 1'b0);

    // PEAK packet: FS impulse -> silence, GR release trajectory (oracle vectors).
    load_pkt(0, 1'b0);
    drive_check(24'sd8388607, pk_y[0], pk_gr[0], 1'b0);
    if (dut.pend !== 1'b0)         begin errors=errors+1; $display("FAIL: pend not consumed @%0t", $time); end
    if (dut.act[0] !== pkt_peak[0])begin errors=errors+1; $display("FAIL: atomic commit wrong @%0t", $time); end
    if (dut.act_det !== 1'b0)      begin errors=errors+1; $display("FAIL: act_det not peak @%0t", $time); end
    for (i = 1; i < 16; i = i + 1)
      drive_check(24'sd0, pk_y[i], pk_gr[i], 1'b0);

    // Random stress: X-free outputs under arbitrary data / backpressure / bypass.
    @(negedge clk); x_valid = 1'b1;
    for (i = 0; i < 200; i = i + 1) begin
      x_in = $random;
      y_ready = (($random % 3) != 0);
      bypass = ((i % 37) == 0);
      @(negedge clk);
      chk_known;
    end
    x_valid = 1'b0; y_ready = 1'b1; bypass = 1'b0;
    @(negedge clk);

    // Mid-stream synchronous reset: state must NOT change before the clock edge.
    @(negedge clk);
    gr_cap = dut.gr_env; rgr_cap = dut.r_gr; p_cap = dut.p_rms; rp_cap = dut.r_p;
    rst = 1'b1;
    #1;
    if (dut.gr_env !== gr_cap || dut.r_gr !== rgr_cap ||
        dut.p_rms !== p_cap || dut.r_p !== rp_cap) begin
      errors = errors + 1;
      $display("FAIL: reset acted asynchronously @%0t", $time);
    end
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0;
    @(negedge clk); chk_known;
    drive_check(24'sd555,    24'sd555,    25'sd0, 1'b0);
    drive_check(-24'sd77777, -24'sd77777, 25'sd0, 1'b0);

    // RMS packet: FS DC step exercises log2(P) with e>23 (right-shift mantissa).
    do_reset;
    load_pkt(0, 1'b1);
    for (i = 0; i < 8; i = i + 1)
      drive_check(24'sd8388607, rms_y[i], rms_gr[i], 1'b0);
    if (dut.act_det !== 1'b1) begin errors=errors+1; $display("FAIL: act_det not rms @%0t", $time); end

    // Makeup saturation packet: symmetric clip + sat_flag (oracle vectors).
    do_reset;
    load_pkt(1, 1'b0);
    for (i = 0; i < 4; i = i + 1)
      drive_check(mk_x[i], mk_y[i], 25'sd0, 1'b1);

    // Backpressure: pending output must hold and deassert x_ready; reset clears it.
    @(negedge clk); x_valid = 1'b1; x_in = 24'sd1000; y_ready = 1'b1;
    @(negedge clk); x_valid = 1'b0; y_ready = 1'b0; #1;
    if (y_valid !== 1'b1) begin errors=errors+1; $display("FAIL: expected pending output @%0t", $time); end
    if (x_ready !== 1'b0) begin errors=errors+1; $display("FAIL: backpressure missing @%0t", $time); end
    rst = 1'b1;
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    @(negedge clk); chk_known;
    drive_check(24'sd42, 24'sd42, 25'sd0, 1'b0);

    if (errors == 0) $display("TB_COMP_RESET: PASS (0 errors)");
    else             $display("TB_COMP_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #1000000;
    $display("TB_COMP_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
