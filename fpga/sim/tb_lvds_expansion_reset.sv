// -----------------------------------------------------------------------------
// tb_lvds_expansion_reset — 4-state Icarus reset/X-propagation test for
// lvds_expansion_link (GAP-19). Checks: X-free reset, tx_oe==0 while prsnt_n==1,
// synchronous (not async) reset, clean re-lock + audio recovery after reset,
// hot-unplug/replug gating, superframe marker cadence.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_lvds_expansion_reset.vvp \
//       fpga/rtl/lvds_expansion_link.sv fpga/sim/tb_lvds_expansion_reset.sv
//   vvp build/tb_lvds_expansion_reset.vvp   # prints "TB_LVDS_EXPANSION_RESET: PASS"
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_lvds_expansion_reset;

  localparam int N_CH          = 8;
  localparam int SYM_DIV       = 4;
  localparam int FRAME_SYMS    = 512;
  localparam int FRAMES_PER_SF = 24;
  localparam int LOCK_THRESH   = 3;
  localparam int CRC_ERR_LIMIT = 3;
  localparam int RX_TIMEOUT_CYC = 2*FRAME_SYMS*SYM_DIV;
  localparam int CNT_W         = 16;
  localparam int PAY_BITS      = N_CH*24;
  localparam int FRAME_CLKS    = FRAME_SYMS*SYM_DIV;

  logic clk = 1'b0;
  logic rst = 1'b1;
  logic prsnt_n = 1'b1;
  logic [2:0] tx_cap_flags = {3{1'bx}};
  logic [PAY_BITS-1:0] tx_data = {PAY_BITS{1'bx}};
  logic tx_valid = 1'bx;
  wire  tx_ready;
  wire  [PAY_BITS-1:0] rx_data;
  wire  rx_valid;
  logic rx_ready = 1'bx;
  wire  [3:0] tx_lane_data;
  wire  tx_sym_tick, tx_oe;
  logic [3:0] rx_drv = {4{1'bx}};
  logic rx_sym_drv = 1'bx;
  logic lb_en = 1'b0;
  // zero-delay wire loopback models an autonomously transmitting far-end module
  wire [3:0] rx_lane_data = lb_en ? tx_lane_data : rx_drv;
  wire       rx_sym_valid = lb_en ? tx_sym_tick  : rx_sym_drv;
  wire tx_frame_tick, tx_superframe_sync, superframe_sync, link_up, proto_compat;
  wire [31:0] rx_hdr;
  wire [CNT_W-1:0] crc_err_cnt, sync_loss_cnt, tx_underrun_cnt, rx_overrun_cnt;

  integer errors = 0;
  integer i, k, n;
  integer sf_gap_tx, sf_gap_rx, sf_seen_tx, sf_seen_rx, sf_checks;
  logic [PAY_BITS-1:0] pat;
  logic link_cap;
  logic [3:0] lane_cap;

  lvds_expansion_link #(
    .N_CH(N_CH), .SYM_DIV(SYM_DIV), .FRAME_SYMS(FRAME_SYMS),
    .FRAMES_PER_SF(FRAMES_PER_SF), .LOCK_THRESH(LOCK_THRESH),
    .CRC_ERR_LIMIT(CRC_ERR_LIMIT), .RX_TIMEOUT_CYC(RX_TIMEOUT_CYC), .CNT_W(CNT_W)
  ) dut (
    .clk(clk), .rst(rst), .prsnt_n(prsnt_n), .tx_cap_flags(tx_cap_flags),
    .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready),
    .rx_data(rx_data), .rx_valid(rx_valid), .rx_ready(rx_ready),
    .tx_lane_data(tx_lane_data), .tx_sym_tick(tx_sym_tick), .tx_oe(tx_oe),
    .rx_lane_data(rx_lane_data), .rx_sym_valid(rx_sym_valid),
    .tx_frame_tick(tx_frame_tick), .tx_superframe_sync(tx_superframe_sync),
    .superframe_sync(superframe_sync), .link_up(link_up), .proto_compat(proto_compat),
    .rx_hdr(rx_hdr), .crc_err_cnt(crc_err_cnt), .sync_loss_cnt(sync_loss_cnt),
    .tx_underrun_cnt(tx_underrun_cnt), .rx_overrun_cnt(rx_overrun_cnt)
  );

  always #5 clk = ~clk;

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_lvds_expansion_reset.vcd");
    $dumpvars(0, tb_lvds_expansion_reset);
  end
`endif

  task automatic chk_known;
    begin
      if ((^{tx_lane_data, tx_sym_tick, tx_oe, tx_ready, link_up, proto_compat,
             rx_valid, rx_data, rx_hdr, superframe_sync, tx_frame_tick,
             tx_superframe_sync, crc_err_cnt, sync_loss_cnt, tx_underrun_cnt,
             rx_overrun_cnt}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation on outputs @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    begin
      if (tx_lane_data !== 4'h0)            begin errors=errors+1; $display("FAIL: lanes not cleared @%0t", $time); end
      if (tx_sym_tick !== 1'b0)             begin errors=errors+1; $display("FAIL: sym_tick not cleared @%0t", $time); end
      if (tx_oe !== 1'b0)                   begin errors=errors+1; $display("FAIL: tx_oe not cleared @%0t", $time); end
      if (link_up !== 1'b0)                 begin errors=errors+1; $display("FAIL: link_up not cleared @%0t", $time); end
      if (proto_compat !== 1'b0)            begin errors=errors+1; $display("FAIL: proto_compat not cleared @%0t", $time); end
      if (rx_valid !== 1'b0)                begin errors=errors+1; $display("FAIL: rx_valid not cleared @%0t", $time); end
      if (rx_data !== {PAY_BITS{1'b0}})     begin errors=errors+1; $display("FAIL: rx_data not cleared @%0t", $time); end
      if (rx_hdr !== 32'h0)                 begin errors=errors+1; $display("FAIL: rx_hdr not cleared @%0t", $time); end
      if (superframe_sync !== 1'b0)         begin errors=errors+1; $display("FAIL: sf_sync not cleared @%0t", $time); end
      if (tx_frame_tick !== 1'b0)           begin errors=errors+1; $display("FAIL: frame_tick not cleared @%0t", $time); end
      if (tx_superframe_sync !== 1'b0)      begin errors=errors+1; $display("FAIL: tx_sf_sync not cleared @%0t", $time); end
      if (crc_err_cnt !== {CNT_W{1'b0}})    begin errors=errors+1; $display("FAIL: crc_err_cnt not cleared @%0t", $time); end
      if (sync_loss_cnt !== {CNT_W{1'b0}})  begin errors=errors+1; $display("FAIL: sync_loss_cnt not cleared @%0t", $time); end
      if (tx_underrun_cnt !== {CNT_W{1'b0}}) begin errors=errors+1; $display("FAIL: underrun_cnt not cleared @%0t", $time); end
      if (rx_overrun_cnt !== {CNT_W{1'b0}}) begin errors=errors+1; $display("FAIL: overrun_cnt not cleared @%0t", $time); end
      if (dut.tx_hold_valid !== 1'b0)       begin errors=errors+1; $display("FAIL: tx_hold_valid not cleared @%0t", $time); end
      if (dut.rx_state !== 2'd0)            begin errors=errors+1; $display("FAIL: rx_state not HUNT @%0t", $time); end
    end
  endtask

  task automatic wait_lock(input integer max_cycles);
    integer m;
    begin
      m = 0;
      while ((link_up !== 1'b1) && (m < max_cycles)) begin
        @(negedge clk); m = m + 1;
        chk_known;
      end
      if (link_up !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: link did not lock within %0d cycles @%0t", max_cycles, $time);
      end
    end
  endtask

  task automatic send_frame(input logic [PAY_BITS-1:0] v);
    integer m;
    begin
      m = 0;
      while ((tx_ready !== 1'b1) && (m < 4*FRAME_CLKS)) begin
        @(negedge clk); m = m + 1;
      end
      if (tx_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: tx_ready timeout @%0t", $time);
      end
      tx_data = v; tx_valid = 1'b1;   // consumed at the next posedge
      @(negedge clk);
      tx_valid = 1'b0;
    end
  endtask

  // wait for the next delivered AUDIO frame (skip av=0 mute/underrun frames)
  task automatic expect_frame(input logic [PAY_BITS-1:0] v, input integer max_cycles);
    integer m;
    integer found;
    begin
      m = 0; found = 0;
      while ((found == 0) && (m < max_cycles)) begin
        @(negedge clk); m = m + 1;
        chk_known;
        if ((rx_valid === 1'b1) && (rx_hdr[9] === 1'b0) &&
            (rx_data !== {PAY_BITS{1'b0}})) begin
          errors = errors + 1; $display("FAIL: mute frame not zero @%0t", $time);
        end
        if ((rx_valid === 1'b1) && (rx_hdr[9] === 1'b1)) found = 1;
      end
      if (found == 0) begin
        errors = errors + 1; $display("FAIL: rx audio frame timeout @%0t", $time);
      end else begin
        if (rx_data !== v)        begin errors=errors+1; $display("FAIL: rx_data mismatch @%0t", $time); end
        if (rx_hdr[31:28] !== 4'd1) begin errors=errors+1; $display("FAIL: rx major @%0t", $time); end
        if (rx_hdr[27:24] !== 4'd0) begin errors=errors+1; $display("FAIL: rx minor @%0t", $time); end
        if (rx_hdr[23:16] !== 8'hF0) begin errors=errors+1; $display("FAIL: rx device_id @%0t", $time); end
      end
    end
  endtask

  initial begin
    // ---- Phase 0: reset with X inputs -------------------------------------
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;
    chk_known;

    @(negedge clk);
    rst = 1'b0; prsnt_n = 1'b1;
    tx_valid = 1'b0; tx_data = {PAY_BITS{1'b0}}; rx_ready = 1'b1;
    tx_cap_flags = 3'b101; rx_drv = 4'h0; rx_sym_drv = 1'b0; lb_en = 1'b0;
    repeat (4) begin
      @(negedge clk);
      chk_known;
      if (tx_oe !== 1'b0)   begin errors=errors+1; $display("FAIL: tx_oe after reset @%0t", $time); end
      if (link_up !== 1'b0) begin errors=errors+1; $display("FAIL: link_up after reset @%0t", $time); end
    end

    // ---- Phase 1: tx_oe/link_up must stay 0 while prsnt_n==1 --------------
    for (i = 0; i < 2000; i = i + 1) begin
      @(negedge clk);
      rx_drv = $random;
      rx_sym_drv = (($random % 3) != 0);
      chk_known;
      if (tx_oe !== 1'b0)   begin errors=errors+1; $display("FAIL: tx_oe while absent @%0t", $time); end
      if (link_up !== 1'b0) begin errors=errors+1; $display("FAIL: link_up while absent @%0t", $time); end
    end
    rx_sym_drv = 1'b0; rx_drv = 4'h0;

    // ---- Phase 2: plug in, loopback, lock ---------------------------------
    @(negedge clk); prsnt_n = 1'b0; lb_en = 1'b1;
    wait_lock(40000);
    @(negedge clk);
    if (tx_oe !== 1'b1)        begin errors=errors+1; $display("FAIL: tx_oe not set after lock @%0t", $time); end
    if (proto_compat !== 1'b1) begin errors=errors+1; $display("FAIL: proto_compat not set @%0t", $time); end
    if (crc_err_cnt !== {CNT_W{1'b0}}) begin errors=errors+1; $display("FAIL: spurious crc errors @%0t", $time); end

    // ---- Phase 3: bit-exact audio round-trip ------------------------------
    send_frame({PAY_BITS{1'b0}});
    expect_frame({PAY_BITS{1'b0}}, 4*FRAME_CLKS);
    pat = {N_CH{24'h7FFFFF}};
    send_frame(pat); expect_frame(pat, 4*FRAME_CLKS);
    pat = {N_CH{24'h800000}};
    send_frame(pat); expect_frame(pat, 4*FRAME_CLKS);
    for (k = 0; k < 8; k = k + 1) begin
      for (i = 0; i < N_CH; i = i + 1) pat[24*i +: 24] = $random;
      send_frame(pat); expect_frame(pat, 4*FRAME_CLKS);
    end

    // ---- Phase 4: superframe marker spacing (3 superframes) ---------------
    sf_gap_tx = 0; sf_gap_rx = 0; sf_seen_tx = 0; sf_seen_rx = 0; sf_checks = 0;
    for (i = 0; i < 3*FRAMES_PER_SF*FRAME_CLKS; i = i + 1) begin
      @(negedge clk);
      chk_known;
      if (tx_frame_tick === 1'b1) sf_gap_tx = sf_gap_tx + 1;
      if (tx_superframe_sync === 1'b1) begin
        if ((sf_seen_tx != 0) && (sf_gap_tx != FRAMES_PER_SF)) begin
          errors = errors + 1; $display("FAIL: TX superframe spacing %0d @%0t", sf_gap_tx, $time);
        end
        sf_seen_tx = 1; sf_gap_tx = 0; sf_checks = sf_checks + 1;
      end
      if ((rx_valid === 1'b1) && (rx_ready === 1'b1)) sf_gap_rx = sf_gap_rx + 1;
      if ((superframe_sync === 1'b1) && (rx_valid === 1'b1)) begin
        if ((sf_seen_rx != 0) && (sf_gap_rx != FRAMES_PER_SF)) begin
          errors = errors + 1; $display("FAIL: RX superframe spacing %0d @%0t", sf_gap_rx, $time);
        end
        sf_seen_rx = 1; sf_gap_rx = 0; sf_checks = sf_checks + 1;
      end
    end
    if (sf_checks < 4) begin
      errors = errors + 1; $display("FAIL: superframe markers not observed @%0t", $time);
    end

    // ---- Phase 5: mid-stream synchronous reset + recovery -----------------
    for (i = 0; i < N_CH; i = i + 1) pat[24*i +: 24] = $random;
    send_frame(pat);
    @(negedge clk);
    link_cap = link_up;
    lane_cap = tx_lane_data;
    if (link_cap !== 1'b1) begin errors=errors+1; $display("FAIL: expected locked before reset @%0t", $time); end
    rst = 1'b1;
    #1;
    if ((link_up !== link_cap) || (tx_lane_data !== lane_cap)) begin
      errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time);
    end
    @(posedge clk); #1;
    chk_reset_cleared;
    chk_known;
    @(negedge clk); rst = 1'b0;
    wait_lock(40000);
    for (i = 0; i < N_CH; i = i + 1) pat[24*i +: 24] = $random;
    send_frame(pat); expect_frame(pat, 4*FRAME_CLKS);
    if (crc_err_cnt !== {CNT_W{1'b0}})   begin errors=errors+1; $display("FAIL: crc_cnt not reset @%0t", $time); end
    if (sync_loss_cnt !== {CNT_W{1'b0}}) begin errors=errors+1; $display("FAIL: loss_cnt not reset @%0t", $time); end

    // ---- Phase 6: hot-unplug / replug -------------------------------------
    @(negedge clk); prsnt_n = 1'b1;
    #1;
    if (tx_oe !== 1'b0) begin errors=errors+1; $display("FAIL: tx_oe not gated on unplug @%0t", $time); end
    @(posedge clk); #1;
    if (link_up !== 1'b0) begin errors=errors+1; $display("FAIL: link_up not dropped on unplug @%0t", $time); end
    if (sync_loss_cnt !== {{(CNT_W-1){1'b0}},1'b1}) begin
      errors=errors+1; $display("FAIL: sync_loss_cnt != 1 after unplug @%0t", $time);
    end
    repeat (100) @(negedge clk);
    @(negedge clk); prsnt_n = 1'b0;
    wait_lock(40000);
    if (tx_oe !== 1'b1) begin errors=errors+1; $display("FAIL: tx_oe not re-enabled @%0t", $time); end
    for (i = 0; i < N_CH; i = i + 1) pat[24*i +: 24] = $random;
    send_frame(pat); expect_frame(pat, 4*FRAME_CLKS);

    // ---- Phase 7: random stress with backpressure -------------------------
    for (i = 0; i < 6000; i = i + 1) begin
      @(negedge clk);
      rx_ready = (($random % 4) != 0);
      if ((tx_ready === 1'b1) && ((i % 7) == 0)) begin
        for (k = 0; k < N_CH; k = k + 1) tx_data[24*k +: 24] = $random;
        tx_valid = 1'b1;
      end else begin
        tx_valid = 1'b0;
      end
      chk_known;
      if (link_up !== 1'b1) begin errors=errors+1; $display("FAIL: link dropped during stress @%0t", $time); end
    end
    rx_ready = 1'b1; tx_valid = 1'b0;
    @(negedge clk);
    if (crc_err_cnt !== {CNT_W{1'b0}}) begin errors=errors+1; $display("FAIL: crc errors in clean stress @%0t", $time); end

    if (errors == 0) $display("TB_LVDS_EXPANSION_RESET: PASS (0 errors)");
    else             $display("TB_LVDS_EXPANSION_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #20000000;
    $display("TB_LVDS_EXPANSION_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
