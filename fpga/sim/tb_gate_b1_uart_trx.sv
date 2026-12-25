// -----------------------------------------------------------------------------
// tb_gate_b1_uart_trx — deterministic 4-state Icarus (-g2012) standalone test
// of gate_b1_uart_trx (Gate B1 UART transport).
//
// Coverage:
//   T1  clean synchronous reset (idle levels, no X on outputs)
//   T2  TX -> RX loopback of edge bytes 00 FF 55 AA 81 01 80
//   T3  back-to-back loopback stream of 16 deterministic bytes
//   T4  3-sample majority vote rejects a single-sample mid-bit glitch
//   T5  false-start rejection (low glitch shorter than half a bit)
//   T6  framing error on forced-low stop bit + clean recovery
//   T7  reset aborts an in-flight TX byte, loopback recovers afterwards
//
// RX timing with DIV=16 (OS_CLKS=1): rx_pin is sampled at the 9th/10th/11th
// posedge of each 16-clock bit window (2-FF sync + oversample ticks 7/8/9).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_gate_b1_uart_trx;

  // ASSUMPTION: sim-speed override (RTL default is 100 MHz / 115200 = 868
  // clks/bit); 16 keeps 16x oversampling with OS_CLKS=1 for fast Icarus runs.
  localparam int unsigned DIV = 16;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst = 1'b1;
  logic rx_drv = 1'b1;
  logic loopback = 1'b0;

  wire        tx_pin;
  wire        rx_pin = loopback ? tx_pin : rx_drv;
  wire        rx_valid;
  wire [7:0]  rx_data;
  wire        rx_ferr;
  logic       tx_valid = 1'b0;
  logic [7:0] tx_data = 8'd0;
  wire        tx_ready;

  gate_b1_uart_trx #(
      .CLK_HZ(100_000_000), .BAUD(115_200), .CLK_DIV_OVERRIDE(DIV)
  ) dut (
      .clk(clk), .rst(rst), .rx_pin(rx_pin), .tx_pin(tx_pin),
      .rx_valid(rx_valid), .rx_data(rx_data), .rx_ferr(rx_ferr),
      .tx_valid(tx_valid), .tx_data(tx_data), .tx_ready(tx_ready)
  );

  integer checks = 0;
  integer n_reset = 0, n_loopback = 0, n_stream = 0;
  integer n_vote = 0, n_false_start = 0, n_ferr = 0, n_recovery = 0;
  logic checks_en = 1'b0;

  task automatic check(input logic cond, input string msg);
    begin
      checks = checks + 1;
      if (cond !== 1'b1)
        $fatal(1, "TB_GATE_B1_UART_TRX: FAIL: %s @%0t", msg, $time);
    end
  endtask

  // 4-state guard: any X/Z on a DUT output is an immediate failure.
  always @(posedge clk) begin
    if (checks_en && ((^{tx_pin, tx_ready, rx_valid, rx_data, rx_ferr}) === 1'bx))
      $fatal(1, "TB_GATE_B1_UART_TRX: FAIL: X/Z on DUT outputs @%0t", $time);
  end

  task automatic wait_ready;
    integer k;
    begin
      k = 0;
      while (tx_ready !== 1'b1) begin
        @(posedge clk); #1;
        k = k + 1;
        if (k > 4 * DIV)
          $fatal(1, "TB_GATE_B1_UART_TRX: FAIL: tx_ready timeout @%0t", $time);
      end
    end
  endtask

  task automatic send_and_check(input [7:0] b);
    integer k;
    begin
      wait_ready;
      @(negedge clk); tx_data = b; tx_valid = 1'b1;
      @(negedge clk); tx_valid = 1'b0;
      k = 0;
      while (rx_valid !== 1'b1) begin
        @(posedge clk); #1;
        k = k + 1;
        if (k > 20 * DIV)
          $fatal(1, "TB_GATE_B1_UART_TRX: FAIL: rx_valid timeout (byte %02x) @%0t", b, $time);
      end
      check(rx_ferr === 1'b0, "loopback rx_ferr asserted");
      check(rx_data === b, "loopback rx_data mismatch");
      @(posedge clk); #1;
      check(rx_valid === 1'b0, "rx_valid not a single-cycle pulse");
    end
  endtask

  // Drive one RX byte manually; glitch_sel: 0 = none, 1 = single-sample low
  // glitch on the middle sample of data bit 3, 4 = same but high, 2 = 4-clock
  // low false-start glitch (shorter than half a bit), 3 = force stop bit low.
  task automatic rx_drive_byte(input [7:0] b, input integer glitch_sel);
    integer k;
    begin
      @(negedge clk); rx_drv = 1'b0;                 // start bit (next posedge = P1)
      if (glitch_sel == 2) begin
        repeat (3) @(posedge clk);                   // low at P1..P3 only
        @(negedge clk); rx_drv = 1'b1;
        repeat (40 * DIV) @(negedge clk);            // let any false start die out
      end else begin
        repeat (DIV) @(negedge clk);
        for (k = 0; k < 8; k = k + 1) begin
          rx_drv = b[k];
          if ((glitch_sel == 1 || glitch_sel == 4) && k == 3) begin
            // Data bit 3 (rx_bit=4) is sampled at P73, P74, P75.
            // Corrupt P74 only: 1 of 3 samples -> majority keeps b[3].
            repeat (9) @(negedge clk);               // negedge before P74
            rx_drv = (glitch_sel == 1) ? 1'b0 : 1'b1;
            @(negedge clk);                          // negedge after P74
            rx_drv = b[k];
            repeat (6) @(negedge clk);
          end else begin
            repeat (DIV) @(negedge clk);
          end
        end
        if (glitch_sel == 3) rx_drv = 1'b0;          // bad stop bit
        else                 rx_drv = 1'b1;
        repeat (DIV) @(negedge clk);
        rx_drv = 1'b1;
        repeat (4 * DIV) @(negedge clk);             // guard time, line idle high
      end
    end
  endtask

  task automatic expect_rx(input [7:0] b, input logic want_ferr);
    integer k;
    begin
      k = 0;
      while ((rx_valid !== 1'b1) && (rx_ferr !== 1'b1)) begin
        @(negedge clk);
        k = k + 1;
        if (k > 40 * DIV)
          $fatal(1, "TB_GATE_B1_UART_TRX: FAIL: rx event timeout (byte %02x) @%0t", b, $time);
      end
      if (want_ferr) begin
        check(rx_ferr === 1'b1, "expected framing error");
        check(rx_valid === 1'b0, "rx_valid must not assert on bad stop bit");
      end else begin
        check(rx_valid === 1'b1, "expected rx_valid");
        check(rx_ferr === 1'b0, "unexpected rx_ferr");
        check(rx_data === b, "rx_data mismatch");
      end
      repeat (4) @(negedge clk);
      check(rx_valid === 1'b0, "rx_valid stuck high");
      check(rx_ferr === 1'b0, "rx_ferr stuck high");
    end
  endtask

  task automatic expect_idle(input integer clks);
    integer k;
    begin
      for (k = 0; k < clks; k = k + 1) begin
        @(posedge clk); #1;
        check(rx_valid === 1'b0, "spurious rx_valid while idle");
        check(rx_ferr === 1'b0, "spurious rx_ferr while idle");
      end
    end
  endtask

  // Drive a manual RX byte while concurrently watching for the rx_valid /
  // rx_ferr pulse (the pulse lands mid-frame, so drive and check must overlap).
  task automatic manual_check(input [7:0] b, input integer sel, input logic want_ferr);
    begin
      fork
        rx_drive_byte(b, sel);
        expect_rx(b, want_ferr);
      join
    end
  endtask

  localparam int unsigned N_EDGE = 7;
  logic [7:0] edge_bytes [0:N_EDGE-1];
  logic [7:0] stream_bytes [0:15];
  integer i;

  initial begin
    edge_bytes[0] = 8'h00; edge_bytes[1] = 8'hFF; edge_bytes[2] = 8'h55;
    edge_bytes[3] = 8'hAA; edge_bytes[4] = 8'h81; edge_bytes[5] = 8'h01;
    edge_bytes[6] = 8'h80;
    // ASSUMPTION: deterministic stream pattern (i*37+11)&0xFF, no repo spec.
    for (i = 0; i < 16; i = i + 1) stream_bytes[i] = (i * 37 + 11) & 8'hFF;

    // ---- T1: clean synchronous reset -------------------------------------
    repeat (8) @(negedge clk);
    check(tx_pin === 1'b1, "reset: tx_pin not idle high");
    check(tx_ready === 1'b1, "reset: tx_ready not high");
    check(rx_valid === 1'b0, "reset: rx_valid not low");
    check(rx_ferr === 1'b0, "reset: rx_ferr not low");
    check(rx_data === 8'd0, "reset: rx_data not zero");
    check((^{tx_pin, tx_ready, rx_valid, rx_data, rx_ferr}) !== 1'bx,
          "reset: X/Z on DUT outputs");
    n_reset = n_reset + 6;
    @(negedge clk); rst = 1'b0;
    checks_en = 1'b1;
    repeat (4) @(negedge clk);
    check(tx_pin === 1'b1, "post-reset: tx_pin not idle high");
    check(tx_ready === 1'b1, "post-reset: tx_ready not high");
    n_reset = n_reset + 2;

    // ---- T2: TX -> RX loopback, edge bytes --------------------------------
    loopback = 1'b1;
    for (i = 0; i < N_EDGE; i = i + 1) begin
      send_and_check(edge_bytes[i]);
      n_loopback = n_loopback + 1;
    end

    // ---- T3: back-to-back stream of 16 bytes ------------------------------
    for (i = 0; i < 16; i = i + 1) begin
      send_and_check(stream_bytes[i]);
      n_stream = n_stream + 1;
    end
    loopback = 1'b0;
    expect_idle(2 * DIV);

    // ---- T4: majority vote rejects a single-sample glitch -----------------
    // ASSUMPTION: glitch on data bit 3 middle sample; any single corrupted
    // sample of three must be outvoted. Low glitch on a 1-bit (5A, b[3]=1):
    manual_check(8'h5A, 1, 1'b0);
    n_vote = n_vote + 1;
    // High glitch on a 0-bit (A5, b[3]=0):
    manual_check(8'hA5, 4, 1'b0);
    n_vote = n_vote + 1;

    // ---- T5: false-start rejection ----------------------------------------
    fork
      rx_drive_byte(8'h00, 2);
      expect_idle(8 * DIV);
    join
    n_false_start = n_false_start + 1;
    // A valid byte immediately afterwards must still be received cleanly.
    manual_check(8'h3C, 0, 1'b0);
    n_false_start = n_false_start + 1;

    // ---- T6: framing error + clean recovery -------------------------------
    manual_check(8'hC3, 3, 1'b1);
    n_ferr = n_ferr + 1;
    manual_check(8'h96, 0, 1'b0);
    n_recovery = n_recovery + 1;

    // ---- T7: reset aborts an in-flight TX byte ----------------------------
    loopback = 1'b1;
    wait_ready;
    @(negedge clk); tx_data = 8'hFF; tx_valid = 1'b1;
    @(negedge clk); tx_valid = 1'b0;
    repeat (3 * DIV) @(negedge clk);                 // mid-frame
    rst = 1'b1;
    repeat (4) @(negedge clk);
    check(tx_pin === 1'b1, "mid-frame reset: tx_pin not idle high");
    check(tx_ready === 1'b1, "mid-frame reset: tx_ready not high");
    check(rx_valid === 1'b0, "mid-frame reset: rx_valid not low");
    check(rx_ferr === 1'b0, "mid-frame reset: rx_ferr not low");
    n_reset = n_reset + 4;
    @(negedge clk); rst = 1'b0;
    repeat (4 * DIV) @(negedge clk);
    send_and_check(8'h69);
    n_recovery = n_recovery + 1;
    loopback = 1'b0;

    $display("TB_GATE_B1_UART_TRX: PASS (%0d checks: reset=%0d loopback=%0d stream=%0d vote=%0d false_start=%0d ferr=%0d recovery=%0d)",
             checks, n_reset, n_loopback, n_stream, n_vote, n_false_start, n_ferr, n_recovery);
    $finish;
  end

  initial begin
    // ASSUMPTION: generous global timeout; nominal run is ~15k clocks.
    #2_000_000;
    $fatal(1, "TB_GATE_B1_UART_TRX: FAIL (global timeout)");
  end

endmodule

`default_nettype wire
