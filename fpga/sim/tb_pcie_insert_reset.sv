// -----------------------------------------------------------------------------
// tb_pcie_insert_reset — 4-state Icarus Verilog reset/X-propagation test for
//                        pcie_insert_wrapper (GAP-11 Phase 1).
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_pcie_insert_reset.vvp \
//       fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv
//   vvp build/tb_pcie_insert_reset.vvp   # prints "TB_PCIE_INSERT_RESET: PASS"
// Results: PENDING CI — not executed on this Windows host (no iverilog).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_pcie_insert_reset #(parameter integer NC1 = 32);

  localparam integer NC0 = 4,  NW0 = NC0*8;
  localparam integer NW1 = NC1*8;
  localparam integer L = 20, B = 8, R = 4;
  localparam integer U = 1073741824;

  logic clk = 1'b0;
  logic rst = 1'b1;
  always #5 clk = ~clk;

  logic [NC0*24-1:0] x_in = {NC0*24{1'bx}};
  logic x_valid = 1'bx;
  wire  x_ready;
  wire  [NC0*24-1:0] y_out;
  wire  [NC0-1:0] sat_flag;
  wire  y_valid;
  logic y_ready = 1'b0;
  wire  [NC0*32-1:0] tx_data;
  wire  [2:0] tx_smp;
  wire  [15:0] tx_blk;
  wire  tx_last, tx_valid;
  logic tx_ready = 1'b1;
  logic [31:0] rx_data = 32'd0;
  logic rx_sat = 1'b0;
  logic [15:0] rx_seq = 16'd0;
  logic rx_last = 1'b0;
  logic rx_valid = 1'b0;
  wire  rx_ready;
  wire  [1:0] wd_state;
  wire  [31:0] wd_a_q;
  wire  miss_pulse, recov_pulse, rx_discard;

  pcie_insert_wrapper #(.N_CH(NC0)) dut (
    .clk(clk), .rst(rst),
    .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
    .y_out(y_out), .sat_flag(sat_flag), .y_valid(y_valid), .y_ready(y_ready),
    .dma_tx_data(tx_data), .dma_tx_smp(tx_smp), .dma_tx_blk(tx_blk),
    .dma_tx_last(tx_last), .dma_tx_valid(tx_valid), .dma_tx_ready(tx_ready),
    .dma_rx_data(rx_data), .dma_rx_sat(rx_sat), .dma_rx_seq(rx_seq),
    .dma_rx_last(rx_last), .dma_rx_valid(rx_valid), .dma_rx_ready(rx_ready),
    .wd_state(wd_state), .wd_a_q(wd_a_q),
    .miss_pulse(miss_pulse), .recov_pulse(recov_pulse), .dma_rx_discard(rx_discard));

  logic [NC1*24-1:0] x1_in = {NC1*24{1'bx}};
  logic x1_valid = 1'b0;
  wire  x1_ready;
  wire  [NC1*24-1:0] y1_out;
  wire  [NC1-1:0] sat1_flag;
  wire  y1_valid;
  logic y1_ready = 1'b1;
  wire  [NC1*32-1:0] tx1_data;
  wire  [2:0] tx1_smp;
  wire  [15:0] tx1_blk;
  wire  tx1_last, tx1_valid;
  logic tx1_ready = 1'b1;
  logic [31:0] rx1_data = 32'd0;
  logic rx1_sat = 1'b0;
  logic [15:0] rx1_seq = 16'd0;
  logic rx1_last = 1'b0;
  logic rx1_valid = 1'b0;
  wire  rx1_ready;
  wire  [1:0] wd1_state;
  wire  [31:0] wd1_a_q;
  wire  miss1_pulse, recov1_pulse, rx1_discard;

  pcie_insert_wrapper #(.N_CH(NC1)) dut1 (
    .clk(clk), .rst(rst),
    .x_in(x1_in), .x_valid(x1_valid), .x_ready(x1_ready),
    .y_out(y1_out), .sat_flag(sat1_flag), .y_valid(y1_valid), .y_ready(y1_ready),
    .dma_tx_data(tx1_data), .dma_tx_smp(tx1_smp), .dma_tx_blk(tx1_blk),
    .dma_tx_last(tx1_last), .dma_tx_valid(tx1_valid), .dma_tx_ready(tx1_ready),
    .dma_rx_data(rx1_data), .dma_rx_sat(rx1_sat), .dma_rx_seq(rx1_seq),
    .dma_rx_last(rx1_last), .dma_rx_valid(rx1_valid), .dma_rx_ready(rx1_ready),
    .wd_state(wd1_state), .wd_a_q(wd1_a_q),
    .miss_pulse(miss1_pulse), .recov_pulse(recov1_pulse), .dma_rx_discard(rx1_discard));

  integer errors = 0;
  integer oc = 0, oc1 = 0, disc = 0, disc1 = 0;
  integer nsent = 0, nsent1 = 0;
  integer i, j, b;
  integer mode0, imp0;

  reg signed [23:0] yq  [0:2047];
  reg [NC0-1:0]     fq  [0:255];
  reg [31:0]        aq  [0:255];
  reg [1:0]         stq [0:255];
  reg               mq  [0:255];
  reg               rq  [0:255];
  reg signed [23:0] y1q [0:8191];
  reg [NC1-1:0]     f1q [0:255];

  function automatic reg signed [23:0] x0_word(input integer f, input integer c);
    integer base;
    integer r;
    begin
      if (mode0 == 1) begin
        case (c)
          0: base = 4194304;
          1: base = -4194304;
          2: base = 0;
          default: base = 1;
        endcase
        r = base;
      end else if (imp0 == 1 && f == 0) begin
        r = (c == 0) ? 8388607 : 0;
      end else begin
        r = ((c*7919 + f*104729 + 12345) % 16777215) - 8388607;
      end
      x0_word = r[23:0];
    end
  endfunction

  function automatic reg signed [23:0] x1_word(input integer f, input integer c);
    integer r;
    begin
      r = ((c*100003 + f*7919) % 2000001) - 1000000;
      x1_word = r[23:0];
    end
  endfunction

  always @(posedge clk) begin
    if (!rst) begin
      if (y_valid && y_ready) begin
        for (j = 0; j < NC0; j = j + 1) yq[oc*NC0+j] = y_out[j*24 +: 24];
        fq[oc] = sat_flag; aq[oc] = wd_a_q; stq[oc] = wd_state;
        mq[oc] = miss_pulse; rq[oc] = recov_pulse; oc = oc + 1;
      end
      if (y1_valid && y1_ready) begin
        for (j = 0; j < NC1; j = j + 1) y1q[oc1*NC1+j] = y1_out[j*24 +: 24];
        f1q[oc1] = sat1_flag; oc1 = oc1 + 1;
      end
      if (rx_discard)  disc  = disc + 1;
      if (rx1_discard) disc1 = disc1 + 1;
      if (tx_valid && tx_ready) begin
        for (j = 0; j < NC0; j = j + 1) begin
          if (tx_data[j*32 +: 8] !== 8'h00) begin
            errors = errors + 1; $display("FAIL: TX low byte != 0 ch%0d @%0t", j, $time);
          end
          if (tx_data[j*32+8 +: 24] !== x0_word(tx_blk*8+tx_smp, j)) begin
            errors = errors + 1; $display("FAIL: TX content blk%0d smp%0d ch%0d @%0t",
                                          tx_blk, tx_smp, j, $time);
          end
        end
        if (tx_last !== (tx_smp == 3'd7)) begin
          errors = errors + 1; $display("FAIL: TX last framing @%0t", $time);
        end
      end
      if (tx1_valid && tx1_ready) begin
        for (j = 0; j < NC1; j = j + 1)
          if (tx1_data[j*32 +: 8] !== 8'h00) begin
            errors = errors + 1; $display("FAIL: DUT1 TX low byte ch%0d @%0t", j, $time);
          end
      end
    end
  end

  task automatic chk_known;
    begin
      if ((^{y_out, sat_flag, y_valid, x_ready, wd_state, wd_a_q, miss_pulse,
             recov_pulse, rx_discard, tx_valid, tx_data, tx_smp, tx_blk, tx_last,
             dut.st, dut.a_cur, dut.smp_cnt, dut.started, dut.j_cnt, dut.play_blk,
             dut.tx_j, dut.tx_blk, dut.wr_ptr, dut.stg_wc, dut.hold_q[0],
             dut.dry_mem[0][0], dut.dry_mem[19][3], dut.slot_valid[0]}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT0 X/Z propagation @%0t", $time);
      end
      if ((^{y1_out, sat1_flag, y1_valid, x1_ready, wd1_state, wd1_a_q, miss1_pulse,
             recov1_pulse, rx1_discard, tx1_valid, tx1_data,
             dut1.st, dut1.a_cur, dut1.smp_cnt, dut1.started, dut1.j_cnt, dut1.play_blk,
             dut1.tx_j, dut1.tx_blk, dut1.wr_ptr, dut1.stg_wc, dut1.hold_q[0],
             dut1.dry_mem[0][0], dut1.dry_mem[19][NC1-1], dut1.slot_valid[0]}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT1 X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    integer dd, cc;
    begin
      if (dut.st !== 2'd0 || dut.a_cur !== 32'd0 || dut.smp_cnt !== 32'd0
          || dut.started !== 1'b0 || dut.j_cnt !== 3'd0 || dut.play_blk !== 32'd0
          || dut.tx_j !== 3'd0 || dut.tx_blk !== 16'd0 || dut.wr_ptr !== 5'd0
          || dut.stg_wc !== 5'd0 || dut.a_start !== 32'd0 || dut.k !== 2'd0
          || y_out !== {NC0*24{1'b0}} || sat_flag !== {NC0{1'b0}} || y_valid !== 1'b0
          || x_ready !== 1'b1 || rx_ready !== 1'b0 || tx_valid !== 1'b0
          || wd_state !== 2'd0 || wd_a_q !== 32'd0 || miss_pulse !== 1'b0
          || recov_pulse !== 1'b0 || rx_discard !== 1'b0) begin
        errors = errors + 1; $display("FAIL: DUT0 reset state @%0t", $time);
      end
      for (dd = 0; dd < 20; dd = dd + 1)
        for (cc = 0; cc < NC0; cc = cc + 1)
          if (dut.dry_mem[dd][cc] !== 24'sd0) begin
            errors = errors + 1; $display("FAIL: DUT0 dry_mem reset @%0t", $time);
          end
      for (cc = 0; cc < NC0; cc = cc + 1)
        if (dut.hold_q[cc] !== 24'sd0) begin
          errors = errors + 1; $display("FAIL: DUT0 hold reset @%0t", $time);
        end
      for (dd = 0; dd < 4; dd = dd + 1)
        if (dut.slot_valid[dd] !== 1'b0 || dut.slot_arr[dd] !== 32'd0) begin
          errors = errors + 1; $display("FAIL: DUT0 slot reset @%0t", $time);
        end
      if (dut1.st !== 2'd0 || dut1.a_cur !== 32'd0 || dut1.smp_cnt !== 32'd0
          || dut1.started !== 1'b0 || dut1.stg_wc !== 8'd0
          || y1_out !== {NC1*24{1'b0}} || sat1_flag !== {NC1{1'b0}} || y1_valid !== 1'b0
          || x1_ready !== 1'b1 || rx1_ready !== 1'b0 || tx1_valid !== 1'b0) begin
        errors = errors + 1; $display("FAIL: DUT1 reset state @%0t", $time);
      end
      for (dd = 0; dd < 20; dd = dd + 1)
        for (cc = 0; cc < NC1; cc = cc + 1)
          if (dut1.dry_mem[dd][cc] !== 24'sd0) begin
            errors = errors + 1; $display("FAIL: DUT1 dry_mem reset @%0t", $time);
          end
    end
  endtask

  task automatic send0(input integer f);
    integer c, g;
    reg [NC0*24-1:0] wv;
    begin
      wv = 0;
      for (c = 0; c < NC0; c = c + 1) wv[c*24 +: 24] = x0_word(f, c);
      @(negedge clk); x_valid = 1'b1; x_in = wv;
      #1;
      g = 0;
      while (x_ready !== 1'b1 && g < 100000) begin @(negedge clk); #1; g = g + 1; end
      if (x_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: send0 ready timeout @%0t", $time); $finish;
      end
      @(posedge clk);
      @(negedge clk); x_valid = 1'b0;
      nsent = nsent + 1;
    end
  endtask

  task automatic rxw0(input integer val, input integer seq, input integer sat, input integer last);
    begin
      @(negedge clk);
      rx_valid = 1'b1; rx_data = {val[23:0], 8'h00};
      rx_seq = seq[15:0]; rx_sat = sat[0]; rx_last = last[0];
      @(posedge clk);
      @(negedge clk); rx_valid = 1'b0; rx_last = 1'b0;
    end
  endtask

  task automatic rxblock0(input integer blk, input integer arr, input integer invert);
    integer ww, c, s, v;
    begin
      for (ww = 0; ww < NW0-1; ww = ww + 1) begin
        c = ww / B; s = ww % B;
        v = x0_word(blk*B + s, c); if (invert) v = -v;
        rxw0(v, blk, 0, 0);
      end
      while (nsent < arr) send0(nsent);
      c = (NW0-1) / B; s = (NW0-1) % B;
      v = x0_word(blk*B + s, c); if (invert) v = -v;
      rxw0(v, blk, 0, 1);
    end
  endtask

  task automatic wait_out0(input integer n);
    integer g;
    begin
      g = 0;
      while (oc < n && g < 2000000) begin @(posedge clk); g = g + 1; end
      if (oc < n) begin errors = errors + 1; $display("FAIL: out0 timeout oc=%0d exp=%0d @%0t", oc, n, $time); end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk); rst = 1'b1;
      @(posedge clk); #1; chk_reset_cleared;
      @(negedge clk); rst = 1'b0;
      x_valid = 1'b0; x_in = {NC0*24{1'b0}}; y_ready = 1'b1; tx_ready = 1'b1;
      rx_valid = 1'b0; rx_data = 32'd0; rx_seq = 16'd0; rx_sat = 1'b0; rx_last = 1'b0;
      x1_valid = 1'b0; x1_in = {NC1*24{1'b0}}; y1_ready = 1'b1; tx1_ready = 1'b1;
      rx1_valid = 1'b0;
      #1; chk_known;
      oc = 0; oc1 = 0; disc = 0; disc1 = 0; nsent = 0; nsent1 = 0;
    end
  endtask

  task automatic send1(input integer f);
    integer c, g;
    reg [NC1*24-1:0] wv;
    begin
      wv = 0;
      for (c = 0; c < NC1; c = c + 1) wv[c*24 +: 24] = x1_word(f, c);
      @(negedge clk); x1_valid = 1'b1; x1_in = wv;
      #1;
      g = 0;
      while (x1_ready !== 1'b1 && g < 100000) begin @(negedge clk); #1; g = g + 1; end
      if (x1_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: send1 ready timeout @%0t", $time); $finish;
      end
      @(posedge clk);
      @(negedge clk); x1_valid = 1'b0;
      nsent1 = nsent1 + 1;
    end
  endtask

  task automatic rxw1(input integer val, input integer seq, input integer last);
    begin
      @(negedge clk);
      rx1_valid = 1'b1; rx1_data = {val[23:0], 8'h00}; rx1_seq = seq[15:0]; rx1_last = last[0];
      @(posedge clk);
      @(negedge clk); rx1_valid = 1'b0; rx1_last = 1'b0;
    end
  endtask

  task automatic rxblock1(input integer blk, input integer arr);
    integer ww, c, s, v;
    begin
      for (ww = 0; ww < NW1-1; ww = ww + 1) begin
        c = ww / B; s = ww % B; v = x1_word(blk*B + s, c);
        rxw1(v, blk, 0);
      end
      while (nsent1 < arr) send1(nsent1);
      c = (NW1-1) / B; s = (NW1-1) % B; v = x1_word(blk*B + s, c);
      rxw1(v, blk, 1);
    end
  endtask

  task automatic wait_out1(input integer n);
    integer g;
    begin
      g = 0;
      while (oc1 < n && g < 4000000) begin @(posedge clk); g = g + 1; end
      if (oc1 < n) begin errors = errors + 1; $display("FAIL: out1 timeout oc1=%0d exp=%0d @%0t", oc1, n, $time); end
    end
  endtask

  task automatic restart1(input integer beat, input integer eligible);
    integer n, replacement;
    begin
      do_reset;
      for (n = 0; n < B; n = n + 1) send1(n);
      // At sample B only sequence zero may commit. Both replacements map to slot zero.
      replacement = eligible ? 0 : 4;
      repeat (beat-1) rxw1(-123, 16'h8000, 0);
      rxw1(100, replacement, 0);
      if (rx1_discard !== 1'b1 || dut1.stg_wc !== 1 ||
          dut1.stg_seq !== replacement[15:0] || dut1.stg_word[0] !== 24'd100 ||
          dut1.slot_valid[0] !== 1'b0) begin
        errors = errors + 1;
        $display("FAIL: restart beat=%0d eligible=%0d discard=%b", beat, eligible, rx1_discard);
      end
      @(negedge clk);
      if (rx1_discard !== 1'b0 || disc1 !== 1) begin
        errors = errors + 1; $display("FAIL: restart pulse count=%0d", disc1);
      end
      for (n = 1; n < NW1; n = n + 1) rxw1(100+n, replacement, n == NW1-1);
      if (rx1_discard !== !eligible || dut1.slot_valid[0] !== eligible[0] ||
          dut1.stg_wc !== 0) begin
        errors = errors + 1; $display("FAIL: replacement completion eligible=%0d", eligible);
      end
      @(negedge clk);
      if (disc1 !== 2-eligible || rx1_discard !== 1'b0) begin
        errors = errors + 1; $display("FAIL: total discard count=%0d", disc1);
      end
      if (eligible) for (n = 0; n < NW1; n = n + 1)
        if (dut1.rx_word[0][n] !== 100+n) begin
          errors = errors + 1; $display("FAIL: replacement data word=%0d", n);
        end
    end
  endtask

  initial begin
    mode0 = 0; imp0 = 0;
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;
    chk_known;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = {NC0*24{1'b0}}; y_ready = 1'b1; tx_ready = 1'b1;
    rx_valid = 1'b0; rx_data = 32'd0; rx_seq = 16'd0; rx_sat = 1'b0; rx_last = 1'b0;
    x1_valid = 1'b0; x1_in = {NC1*24{1'b0}}; y1_ready = 1'b1; tx1_ready = 1'b1; rx1_valid = 1'b0;
    #1;
    if (x_ready !== 1'b1 || rx_ready !== 1'b1) begin
      errors = errors + 1; $display("FAIL: ready not 1 after reset @%0t", $time);
    end
    repeat (4) begin
      @(negedge clk); chk_known;
      if (y_valid !== 1'b0 || y1_valid !== 1'b0) begin
        errors = errors + 1; $display("FAIL: spurious y_valid @%0t", $time);
      end
    end

    imp0 = 1; mode0 = 0;
    for (b = 0; b < 8; b = b + 1) begin
      while (nsent <= b*8+7) send0(nsent);
      rxblock0(b, b*8+18, 0);
    end
    while (nsent < 64) send0(nsent);
    wait_out0(64);
    for (i = 0; i < 20; i = i + 1)
      for (j = 0; j < NC0; j = j + 1)
        if (yq[i*NC0+j] !== 24'sd0) begin
          errors = errors + 1; $display("FAIL: A prefix n=%0d ch%0d not zero @%0t", i, j, $time);
        end
    if (yq[20*NC0+0] !== 24'sd8388607) begin
      errors = errors + 1; $display("FAIL: impulse latency != 20 @%0t", $time);
    end
    for (i = 20; i < 64; i = i + 1)
      for (j = 0; j < NC0; j = j + 1)
        if (yq[i*NC0+j] !== x0_word(i-20, j)) begin
          errors = errors + 1; $display("FAIL: A unity n=%0d ch%0d @%0t", i, j, $time);
        end
    for (i = 0; i < 64; i = i + 1) begin
      if (fq[i] !== {NC0{1'b0}}) begin errors = errors + 1; $display("FAIL: A sat[%0d] @%0t", i, $time); end
      if (aq[i] !== 32'd0 || stq[i] !== 2'd0 || mq[i] !== 1'b0 || rq[i] !== 1'b0) begin
        errors = errors + 1; $display("FAIL: A watchdog[%0d] @%0t", i, $time); end
    end
    chk_known;

    do_reset;
    mode0 = 1; imp0 = 0;
    for (b = 0; b < 10; b = b + 1) begin
      while (nsent <= b*8+7) send0(nsent);
      if (b != 5) rxblock0(b, b*8+18, 1);
    end
    while (nsent < 80) send0(nsent);
    wait_out0(80);
    for (i = 0; i < 80; i = i + 1) begin
      if (i < 20)                       j = 0;
      else if (i < 60)                  j = -4194304;
      else if (i == 60)                 j = -2097152;
      else if (i == 61)                 j = 0;
      else if (i == 62)                 j = 2097152;
      else if (i < 68)                  j = 4194304;
      else if (i == 68)                 j = 2097152;
      else if (i == 69)                 j = 0;
      else if (i == 70)                 j = -2097152;
      else                              j = -4194304;
      if (yq[i*NC0+0] !== j[23:0]) begin
        errors = errors + 1; $display("FAIL: B ch0 n=%0d got=%0d exp=%0d @%0t", i, yq[i*NC0+0], j, $time);
      end
      if (i < 20)                       j = 0;
      else if (i < 60)                  j = -1;
      else if (i == 60 || i == 61)      j = 0;
      else if (i == 62 || i == 63)      j = 1;
      else if (i < 68)                  j = 1;
      else if (i == 68)                 j = 1;
      else if (i == 69 || i == 70)      j = 0;
      else                              j = -1;
      if (yq[i*NC0+3] !== j[23:0]) begin
        errors = errors + 1; $display("FAIL: B ch3 n=%0d got=%0d exp=%0d @%0t", i, yq[i*NC0+3], j, $time);
      end
      if (fq[i] !== {NC0{1'b0}}) begin errors = errors + 1; $display("FAIL: B sat[%0d] @%0t", i, $time); end
    end
    if (aq[60] !== U/4 || aq[61] !== U/2 || aq[62] !== 3*U/4 || aq[63] !== U) begin
      errors = errors + 1; $display("FAIL: B TO_DRY a_q endpoint @%0t", $time);
    end
    if (aq[68] !== 3*U/4 || aq[69] !== U/2 || aq[70] !== U/4 || aq[71] !== 32'd0) begin
      errors = errors + 1; $display("FAIL: B TO_WET a_q endpoint @%0t", $time);
    end
    if (stq[62] !== 2'd1 || stq[63] !== 2'd2 || stq[67] !== 2'd2
        || stq[70] !== 2'd3 || stq[71] !== 2'd0) begin
      errors = errors + 1; $display("FAIL: B state trajectory @%0t", $time);
    end
    if (mq[60] !== 1'b1 || rq[68] !== 1'b1) begin
      errors = errors + 1; $display("FAIL: B miss/recovery pulses @%0t", $time);
    end
    for (i = 0; i < 80; i = i + 1)
      if ((i != 60 && mq[i] !== 1'b0) || (i != 68 && rq[i] !== 1'b0)) begin
        errors = errors + 1; $display("FAIL: B spurious event[%0d] @%0t", i, $time);
      end
    chk_known;

    do_reset;
    mode0 = 1; imp0 = 0;
    for (b = 0; b < 8; b = b + 1) begin
      while (nsent <= b*8+7) send0(nsent);
      if (b == 3) rxblock0(b, 3*8+20+3, 1);
      else        rxblock0(b, b*8+18, 1);
    end
    while (nsent < 64) send0(nsent);
    wait_out0(64);
    if (disc !== 1) begin errors = errors + 1; $display("FAIL: C discard count=%0d exp=1 @%0t", disc, $time); end
    if (mq[44] !== 1'b1 || rq[52] !== 1'b1) begin
      errors = errors + 1; $display("FAIL: C miss@44/recovery@52 @%0t", $time);
    end
    for (i = 48; i < 52; i = i + 1)
      if (yq[i*NC0+0] !== 24'sd4194304) begin
        errors = errors + 1; $display("FAIL: C late block played n=%0d @%0t", i, $time);
      end
    chk_known;

    do_reset;
    mode0 = 0; imp0 = 0;
    oc = 0; nsent = 0;
    fork
      begin
        for (b = 0; b < 5; b = b + 1) begin
          while (nsent <= b*8+7) send0(nsent);
          rxblock0(b, b*8+18, 0);
        end
        while (nsent < 40) send0(nsent);
      end
      begin
        repeat (4000) begin
          @(negedge clk);
          y_ready  = (($random % 3) != 0);
          tx_ready = (($random % 4) != 0);
          #1; chk_known;
        end
        @(negedge clk); y_ready = 1'b1; tx_ready = 1'b1; #1;
      end
    join
    y_ready = 1'b1; tx_ready = 1'b1;
    wait_out0(50);
    if (oc !== 50) begin errors = errors + 1; $display("FAIL: D drop/dup oc=%0d exp=50 @%0t", oc, $time); end
    for (i = 20; i < 50; i = i + 1)
      for (j = 0; j < NC0; j = j + 1)
        if (yq[i*NC0+j] !== x0_word(i-20, j)) begin
          errors = errors + 1; $display("FAIL: D stall unity n=%0d ch%0d @%0t", i, j, $time);
        end
    chk_known;

    oc = 0; mode0 = 0; imp0 = 0;
    for (i = 0; i < 4; i = i + 1) send0(nsent);
    @(negedge clk);
    begin : mid_reset
      reg [31:0] cap;
      cap = dut.smp_cnt;
      rst = 1'b1;
      #1;
      if (dut.smp_cnt !== cap) begin
        errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time);
      end
      @(posedge clk); #1; chk_reset_cleared;
      @(negedge clk); rst = 1'b0; y_ready = 1'b1; tx_ready = 1'b1;
    end
    oc = 0; nsent = 0;
    for (b = 0; b < 3; b = b + 1) begin
      while (nsent <= b*8+7) send0(nsent);
      rxblock0(b, b*8+18, 0);
    end
    while (nsent < 24) send0(nsent);
    wait_out0(24);
    for (i = 0; i < 20; i = i + 1)
      for (j = 0; j < NC0; j = j + 1)
        if (yq[i*NC0+j] !== 24'sd0) begin
          errors = errors + 1; $display("FAIL: post-reset prefix n=%0d @%0t", i, $time);
        end
    chk_known;

    do_reset;
    for (b = 0; b < 5; b = b + 1) begin
      while (nsent1 <= b*8+7) send1(nsent1);
      rxblock1(b, b*8+18);
    end
    while (nsent1 < 40) send1(nsent1);
    wait_out1(40);
    for (i = 0; i < 20; i = i + 1)
      for (j = 0; j < NC1; j = j + 1)
        if (y1q[i*NC1+j] !== 24'sd0) begin
          errors = errors + 1; $display("FAIL: DUT1 prefix n=%0d ch%0d @%0t", i, j, $time);
        end
    for (i = 20; i < 40; i = i + 1) begin
      if (f1q[i] !== {NC1{1'b0}}) begin errors = errors + 1; $display("FAIL: DUT1 sat[%0d] @%0t", i, $time); end
      for (j = 0; j < NC1; j = j + 1)
        if (y1q[i*NC1+j] !== x1_word(i-20, j)) begin
          errors = errors + 1; $display("FAIL: DUT1 unity n=%0d ch%0d @%0t", i, j, $time);
        end
    end
    chk_known;

    // a_disc_det counterexample scaled to the production block width.
    // No samples have been sent, so the incoming sequence cannot commit.
    do_reset;
    rx1_valid = 1'b1;
    rx1_seq = 16'h8000;
    repeat (NW1-1) @(negedge clk);
    rx1_seq = 16'd0;
    @(negedge clk);
    if (rx1_discard !== 1'b1 || dut1.stg_wc !== 1) begin
      errors = errors + 1;
      $display("FAIL: abandoned partial block must pulse discard and restart staging");
    end
    rx1_valid = 1'b0;
    @(negedge clk);
    if (rx1_discard !== 1'b0) begin
      errors = errors + 1;
      $display("FAIL: discard must clear after one cycle");
    end

    // Early, eighth and production final beat, both window outcomes.
    for (i = 0; i < 2; i = i + 1) begin
      restart1(4, i);
      restart1(8, i);
      if (NW1 != 8) restart1(NW1, i);
    end

    if (errors == 0) $display("TB_PCIE_INSERT_RESET: PASS (0 errors)");
    else             $display("TB_PCIE_INSERT_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #100000000;
    $display("TB_PCIE_INSERT_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
