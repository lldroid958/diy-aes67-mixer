// -----------------------------------------------------------------------------
// tb_svf_reset — 4-state Icarus Verilog reset/X-propagation test for svf_tpt_band.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_svf_reset.vvp \
//       fpga/rtl/svf_tpt_band.sv fpga/sim/tb_svf_reset.sv
//   vvp build/tb_svf_reset.vvp        # prints "TB_SVF_RESET: PASS" on success
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_svf_reset;

  localparam int COEFF_FRAC = 33;
  localparam int CW = COEFF_FRAC + 2;   // 35

  logic clk = 1'b0;
  logic rst = 1'b1;
  logic signed [23:0] x_in = {24{1'bx}};
  logic x_valid = 1'bx;
  wire  x_ready;
  wire  signed [23:0] y_out;
  wire  y_valid;
  logic y_ready = 1'b0;
  wire  sat_flag;
  logic bypass = 1'bx;
  logic coef_we = 1'b1;
  logic [2:0] coef_addr = {3{1'bx}};
  logic signed [CW-1:0] coef_wdata = {CW{1'bx}};
  logic [2:0] coef_ftype = {3{1'bx}};
  logic coef_commit = 1'bx;

  integer errors = 0;
  integer i;
  reg signed [47:0] s1_cap, s2_cap;

  svf_tpt_band #(.FS_HZ(48000), .COEFF_FRAC(COEFF_FRAC)) dut (.*);

  always #5 clk = ~clk;

  // Golden LPF 1 kHz / Q0.7071 / 0 dB packet (Q2.33) and impulse response.
  reg signed [CW-1:0] pkt [0:7];
  reg signed [23:0]   exp_y [0:15];
  initial begin
    pkt[0] = 35'sd7830463508;  // a1
    pkt[1] = 35'sd513235694;   // a2
    pkt[2] = 35'sd140753515;   // g/4
    pkt[3] = 35'sd759257406;   // k/16
    pkt[4] = 35'sd0;           // dhp/16
    pkt[5] = 35'sd0;           // dbp/16
    pkt[6] = 35'sd0;           // dlp/16
    pkt[7] = 35'sd536870912;   // G/16 (G=1)
    exp_y[0]=24'sd32851;   exp_y[1]=24'sd125337;  exp_y[2]=24'sd233081;
    exp_y[3]=24'sd318965;  exp_y[4]=24'sd385339;  exp_y[5]=24'sd434460;
    exp_y[6]=24'sd468474;  exp_y[7]=24'sd489402;  exp_y[8]=24'sd499126;
    exp_y[9]=24'sd499389;  exp_y[10]=24'sd491784; exp_y[11]=24'sd477762;
    exp_y[12]=24'sd458625; exp_y[13]=24'sd435537; exp_y[14]=24'sd409530;
    exp_y[15]=24'sd381502;
  end

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_svf_reset.vcd");
    $dumpvars(0, tb_svf_reset);
  end
`endif

  task automatic chk_known;
    begin
      if ((^{y_out, sat_flag, y_valid, x_ready, dut.s1, dut.s2,
             dut.pend, dut.act_ft, dut.act[0], dut.sh[0]}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    begin
      if (dut.s1 !== 48'sd0)      begin errors=errors+1; $display("FAIL: s1 not cleared @%0t", $time); end
      if (dut.s2 !== 48'sd0)      begin errors=errors+1; $display("FAIL: s2 not cleared @%0t", $time); end
      if (y_out !== 24'sd0)       begin errors=errors+1; $display("FAIL: y_out not cleared @%0t", $time); end
      if (sat_flag !== 1'b0)      begin errors=errors+1; $display("FAIL: sat_flag not cleared @%0t", $time); end
      if (y_valid !== 1'b0)       begin errors=errors+1; $display("FAIL: y_valid not cleared @%0t", $time); end
      if (x_ready !== 1'b1)       begin errors=errors+1; $display("FAIL: x_ready not 1 after reset @%0t", $time); end
      if (dut.pend !== 1'b0)      begin errors=errors+1; $display("FAIL: pend not cleared @%0t", $time); end
      if (dut.act[0] !== 35'sd0)  begin errors=errors+1; $display("FAIL: act not cleared @%0t", $time); end
      if (dut.sh[0] !== 35'sd0)   begin errors=errors+1; $display("FAIL: sh not cleared @%0t", $time); end
    end
  endtask

  task automatic drive_check(input logic signed [23:0] v,
                             input logic signed [23:0] ey, input logic ef);
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; bypass = 1'b0;
      @(negedge clk); x_valid = 1'b0;
      if (y_valid !== 1'b1) begin errors=errors+1; $display("FAIL: y_valid/=1 (x=%0d) @%0t", v, $time); end
      if (y_out !== ey)     begin errors=errors+1; $display("FAIL: y_out=%0d exp=%0d (x=%0d) @%0t", y_out, ey, v, $time); end
      if (sat_flag !== ef)  begin errors=errors+1; $display("FAIL: sat_flag=%b exp=%b @%0t", sat_flag, ef, $time); end
      chk_known;
    end
  endtask

  task automatic drive_raw(input logic signed [23:0] v);
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; bypass = 1'b0;
      @(negedge clk); x_valid = 1'b0;
      chk_known;
    end
  endtask

  task automatic load_pkt;
    integer w;
    begin
      for (w = 0; w < 8; w = w + 1) begin
        @(negedge clk);
        coef_we = 1'b1; coef_addr = w[2:0]; coef_wdata = pkt[w];
        coef_ftype = 3'd4; coef_commit = 1'b0;
      end
      @(negedge clk); coef_we = 1'b0; coef_commit = 1'b1;
      @(negedge clk); coef_commit = 1'b0;
      if (dut.pend !== 1'b1) begin errors=errors+1; $display("FAIL: commit not pending @%0t", $time); end
    end
  endtask

  initial begin
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = 24'sd0; bypass = 1'b0; y_ready = 1'b1;
    coef_we = 1'b0; coef_addr = 3'd0; coef_wdata = {CW{1'b0}};
    coef_ftype = 3'd0; coef_commit = 1'b0;
    repeat (4) begin
      @(negedge clk);
      chk_known;
      if (y_valid !== 1'b0) begin errors=errors+1; $display("FAIL: spurious y_valid @%0t", $time); end
    end

    drive_check(24'sd1000,    24'sd1000,    1'b0);
    drive_check(-24'sd123456, -24'sd123456, 1'b0);
    drive_check(24'sd8388607, 24'sd8388607, 1'b0);
    drive_check(-24'sd8388607,-24'sd8388607,1'b0);
    drive_check(-24'sd8388608,-24'sd8388607,1'b0);
    drive_check(24'sd0,       24'sd0,       1'b0);

    load_pkt;
    drive_check(24'sd8388607, exp_y[0], 1'b0);
    if (dut.pend !== 1'b0)        begin errors=errors+1; $display("FAIL: pend not consumed @%0t", $time); end
    if (dut.act[0] !== pkt[0])    begin errors=errors+1; $display("FAIL: atomic commit wrong @%0t", $time); end
    for (i = 1; i < 16; i = i + 1)
      drive_check(24'sd0, exp_y[i], 1'b0);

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

    if (dut.s1 === 48'sd0 && dut.s2 === 48'sd0) begin
      drive_raw(24'sd8388607);
      drive_raw(24'sd0);
    end
    if (dut.s1 === 48'sd0 && dut.s2 === 48'sd0) begin
      errors = errors + 1;
      $display("FAIL: state unexpectedly zero before mid-stream reset @%0t", $time);
    end
    @(negedge clk);
    s1_cap = dut.s1; s2_cap = dut.s2;
    rst = 1'b1;
    #1;
    if (dut.s1 !== s1_cap || dut.s2 !== s2_cap) begin
      errors = errors + 1;
      $display("FAIL: reset acted asynchronously @%0t", $time);
    end
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0;
    @(negedge clk); chk_known;
    drive_check(24'sd555,    24'sd555,    1'b0);
    drive_check(-24'sd77777, -24'sd77777, 1'b0);

    @(negedge clk); x_valid = 1'b1; x_in = 24'sd1000; y_ready = 1'b1;
    @(negedge clk); x_valid = 1'b0; y_ready = 1'b0; #1;
    if (y_valid !== 1'b1) begin errors=errors+1; $display("FAIL: expected pending output @%0t", $time); end
    if (x_ready !== 1'b0) begin errors=errors+1; $display("FAIL: backpressure missing @%0t", $time); end
    rst = 1'b1;
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    @(negedge clk); chk_known;
    drive_check(24'sd42, 24'sd42, 1'b0);

    if (errors == 0) $display("TB_SVF_RESET: PASS (0 errors)");
    else             $display("TB_SVF_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #1000000;
    $display("TB_SVF_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
