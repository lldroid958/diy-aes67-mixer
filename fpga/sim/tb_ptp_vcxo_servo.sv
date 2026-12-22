// -----------------------------------------------------------------------------
// tb_ptp_vcxo_servo -- 4-state Icarus closed-loop test for ptp_vcxo_pi_servo.
// Build/run:
//   iverilog -g2012 -o build/tb_ptp_vcxo_servo.vvp \
//       fpga/rtl/ptp_vcxo_pi_servo.sv fpga/sim/tb_ptp_vcxo_servo.sv
//   vvp build/tb_ptp_vcxo_servo.vvp   # prints "TB_PTP_VCXO_SERVO: PASS"
// Results: PENDING CI (no iverilog on this Windows host).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_ptp_vcxo_servo;

  localparam integer RS        = 4;
  localparam integer ACC_W_TB  = 38;
  localparam integer ACC_FR_TB = 20;
  localparam [15:0]  KP_DEF    = 16'd12886;
  localparam [15:0]  KI_DEF    = 16'd966;
  localparam [15:0]  STEP_DEF  = 16'd256;
  localparam real    KVCO      = 100.0 / 65536.0;
  localparam real    T_S       = 1.0 / 16.0;
  localparam real    CRYSTAL   = 15.0;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  logic sample_valid = 1'bx;
  logic signed [31:0] phase_err_ns = {32{1'bx}};
  logic holdover_en = 1'bx;
  logic gm_switch_pulse = 1'bx;
  logic [15:0] kp_q = {16{1'bx}};
  logic [15:0] ki_q = {16{1'bx}};
  logic [15:0] max_step_lsb = {16{1'bx}};
  wire [15:0] dac_code;
  wire dac_valid, locked, sat_hi, sat_lo;

  ptp_vcxo_pi_servo #(
      .RATE_SHIFT(RS), .PHASE_CLAMP_NS(1000000),
      .LOCK_THRESH_NS(500), .UNLOCK_THRESH_NS(1000),
      .LOCK_COUNT(64), .P_BLANK_UPDATES(8)
  ) dut (.*);

  always #5 clk = ~clk;

  integer errors = 0;
  integer i, step_int, delta, exp_code, got_lock, acq_samples;
  reg [15:0] prev_dac, hold_code, dac_cap;
  reg have_prev;
  reg signed [ACC_W_TB-1:0] acc_cap;
  logic signed [31:0] junk;
  real phase_ns = 0.0, gm_off_ns = 0.0, t_sim = 0.0, freq_ppm, peak, a;
  reg [31:0] lcg_state = 32'd12345;

  function automatic integer jitter150(input integer dummy);
    integer k, acc;
    begin
      acc = 0;
      for (k = 0; k < 3; k = k + 1) begin
        lcg_state = lcg_state * 32'd1103515245 + 32'd12345;
        acc = acc + (lcg_state % 32'd301) - 150;
      end
      jitter150 = acc;
    end
  endfunction

  task automatic chk_known;
    begin
      if ((^{dac_code, dac_valid, locked, sat_hi, sat_lo}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_values;
    begin
      if (dac_code !== 16'h8000) begin errors=errors+1; $display("FAIL: reset dac @%0t", $time); end
      if (locked !== 1'b0)       begin errors=errors+1; $display("FAIL: reset locked @%0t", $time); end
      if (dac_valid !== 1'b0)    begin errors=errors+1; $display("FAIL: reset dac_valid @%0t", $time); end
      if (sat_hi !== 1'b0 || sat_lo !== 1'b0) begin errors=errors+1; $display("FAIL: reset sats @%0t", $time); end
      chk_known;
    end
  endtask

  task automatic do_sample(input logic signed [31:0] e);
    begin
      @(negedge clk); phase_err_ns = e; sample_valid = 1'b1;
      @(negedge clk); sample_valid = 1'b0;
      chk_known;
      if (!holdover_en && dac_valid !== 1'b1) begin
        errors=errors+1; $display("FAIL: missing dac_valid @%0t", $time);
      end
      if (holdover_en && dac_valid !== 1'b0) begin
        errors=errors+1; $display("FAIL: dac_valid during holdover @%0t", $time);
      end
    end
  endtask

  task automatic cl_sample;
    integer e;
    begin
      e = $rtoi(phase_ns + gm_off_ns) + jitter150(0);
      do_sample(e);
      t_sim = t_sim + T_S;
      freq_ppm = CRYSTAL + ($itor(dac_code) - 32768.0) * KVCO;
      phase_ns = phase_ns + freq_ppm * 1000.0 * T_S;
    end
  endtask

  always @(posedge clk) begin
    if (!rst_n) begin
      prev_dac <= 16'h8000;
      have_prev <= 1'b1;
    end else begin
      if ((^{dac_code, dac_valid, locked, sat_hi, sat_lo}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation @%0t", $time);
      end
      if (dac_valid) begin
        if (have_prev) begin
          delta = dac_code - prev_dac;
          if (delta > step_int || delta < -step_int) begin
            errors = errors + 1;
            $display("FAIL: slew %0d > %0d @%0t", delta, step_int, $time);
          end
        end
        prev_dac <= dac_code;
        have_prev <= 1'b1;
      end
    end
  end

  initial begin
    repeat (3) @(posedge clk);
    #1;
    chk_reset_values;
    @(negedge clk);
    sample_valid = 1'b0; phase_err_ns = 32'sd0; holdover_en = 1'b0;
    gm_switch_pulse = 1'b0; kp_q = KP_DEF; ki_q = KI_DEF;
    max_step_lsb = STEP_DEF; step_int = 256; rst_n = 1'b1;
    repeat (4) begin
      @(negedge clk);
      chk_known;
      if (dac_valid !== 1'b0) begin errors=errors+1; $display("FAIL: spurious strobe @%0t", $time); end
      if (dac_code !== 16'h8000) begin errors=errors+1; $display("FAIL: idle dac moved @%0t", $time); end
    end

    got_lock = 0; acq_samples = 0;
    for (i = 0; i < 3840; i = i + 1) begin
      cl_sample;
      acq_samples = i + 1;
      if (locked === 1'b1 && (phase_ns + gm_off_ns) < 1000.0
                          && (phase_ns + gm_off_ns) > -1000.0) begin
        got_lock = 1; i = 3840;
      end
    end
    if (!got_lock) begin errors=errors+1; $display("FAIL: acquisition timeout"); end
    $display("INFO: acquired in %0d samples (%0.1f s)", acq_samples, acq_samples / 16.0);

    peak = 0.0;
    for (i = 0; i < 1600; i = i + 1) begin
      cl_sample;
      a = phase_ns + gm_off_ns; if (a < 0.0) a = -a;
      if (a > peak) peak = a;
    end
    if (peak >= 1000.0) begin errors=errors+1; $display("FAIL: steady peak %0.1f ns", peak); end
    if (locked !== 1'b1) begin errors=errors+1; $display("FAIL: lost lock in steady state"); end
    $display("INFO: steady peak %0.1f ns", peak);

    @(negedge clk); holdover_en = 1'b1;
    hold_code = dac_code;
    for (i = 0; i < 100; i = i + 1) begin
      case (i % 4)
        0: junk = 32'sh7FFFFFFF;
        1: junk = 32'sh80000000;
        2: junk = {32{1'bx}};
        default: junk = 32'd123456789;
      endcase
      if (i == 50) begin
        @(negedge clk); gm_switch_pulse = 1'b1;
        @(negedge clk); gm_switch_pulse = 1'b0;
      end
      do_sample(junk);
      if (dac_code !== hold_code) begin errors=errors+1; $display("FAIL: holdover glitch @%0t", $time); end
    end
    @(negedge clk); holdover_en = 1'b0;

    acc_cap = dut.acc_q; dac_cap = dac_code;
    @(negedge clk); gm_switch_pulse = 1'b1;
    @(negedge clk); gm_switch_pulse = 1'b0;
    if (locked !== 1'b0) begin errors=errors+1; $display("FAIL: GM did not clear lock"); end
    if (dac_code !== dac_cap) begin errors=errors+1; $display("FAIL: GM pulse moved DAC"); end
    if (dut.acc_q !== acc_cap) begin errors=errors+1; $display("FAIL: GM lost frequency estimate"); end
    gm_off_ns = gm_off_ns - 3000.0;
    got_lock = 0;
    for (i = 0; i < 1920; i = i + 1) begin
      cl_sample;
      if (locked === 1'b1 && (phase_ns + gm_off_ns) < 1000.0
                          && (phase_ns + gm_off_ns) > -1000.0) begin
        got_lock = 1; i = 1920;
      end
    end
    if (!got_lock) begin errors=errors+1; $display("FAIL: GM relock timeout"); end

    acc_cap = dut.acc_q;
    for (i = 0; i < 400; i = i + 1) do_sample(32'sd50000000);
    if (dac_code !== 16'h0000) begin errors=errors+1; $display("FAIL: low rail not reached"); end
    if (sat_lo !== 1'b1) begin errors=errors+1; $display("FAIL: sat_lo not set"); end
    if (dut.acc_q !== acc_cap) begin errors=errors+1; $display("FAIL: windup at low rail"); end
    do_sample(-32'sd50000000);
    if (dac_code !== 16'd256) begin errors=errors+1; $display("FAIL: stuck at low rail after reversal"); end
    if (sat_hi !== 1'b1) begin errors=errors+1; $display("FAIL: sat_hi not set on reversal"); end
    for (i = 0; i < 399; i = i + 1) do_sample(-32'sd50000000);
    if (dac_code !== 16'hFFFF) begin errors=errors+1; $display("FAIL: high rail not reached"); end
    if (dut.acc_q !== acc_cap) begin errors=errors+1; $display("FAIL: windup at high rail"); end
    for (i = 0; i < 300; i = i + 1) do_sample(32'sd0);
    exp_code = 32768 + (acc_cap >>> ACC_FR_TB);
    if (dac_code !== exp_code[15:0]) begin errors=errors+1; $display("FAIL: learned estimate not restored"); end
    if (sat_hi !== 1'b0 || sat_lo !== 1'b0) begin errors=errors+1; $display("FAIL: sats stuck after recovery"); end

    @(negedge clk);
    dac_cap = dac_code; acc_cap = dut.acc_q;
    rst_n = 1'b0;
    #1;
    if (dac_code !== dac_cap || dut.acc_q !== acc_cap) begin
      errors=errors+1; $display("FAIL: reset acted asynchronously @%0t", $time);
    end
    @(posedge clk); #1;
    chk_reset_values;
    if (dut.acc_q !== {ACC_W_TB{1'b0}}) begin errors=errors+1; $display("FAIL: acc not cleared"); end
    @(negedge clk); rst_n = 1'b1;
    got_lock = 0;
    for (i = 0; i < 1920; i = i + 1) begin
      cl_sample;
      if (locked === 1'b1 && (phase_ns + gm_off_ns) < 1000.0
                          && (phase_ns + gm_off_ns) > -1000.0) begin
        got_lock = 1; i = 1920;
      end
    end
    if (!got_lock) begin errors=errors+1; $display("FAIL: post-reset relock timeout"); end

    chk_known;
    if (errors == 0) $display("TB_PTP_VCXO_SERVO: PASS (0 errors)");
    else             $display("TB_PTP_VCXO_SERVO: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #50000000;
    $display("TB_PTP_VCXO_SERVO: FAIL (timeout)");
    $finish;
  end

endmodule
