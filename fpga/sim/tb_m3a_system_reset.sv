// -----------------------------------------------------------------------------
// tb_m3a_system_reset -- 4-state Icarus Verilog (-g2012) reset / X-propagation
//   test for m3a_system_top (TDM8 full chain). Proves:
//     * synchronous active-high reset clears every wrapper/framer/regbank/pilot/
//       crossfader state bit to a known value even with X stimulus during rst;
//     * no X/Z on any output out of reset (continuous monitor + directed checks);
//     * a short serial TDM8 unity-bypass loopback (RX -> pilot -> crossfader ->
//       TX) is bit-exact once the failover ramp has settled to local Unit A;
//     * a mid-stream re-reset recovers cleanly.
//   Prints TB_M3A_SYSTEM_RESET: PASS on exit 0.
//
// Build/run (repo root; artifacts in build/, AGENTS Sec.2.3):
//   python3 fpga/sim/gen_comp_luts.py
//   iverilog -g2012 -I fpga/rtl -o build/tb_m3a_system_reset.vvp \
//       fpga/rtl/svf_tpt_band.sv fpga/rtl/biquad_cascade_5band.sv \
//       fpga/rtl/compressor_core.sv fpga/rtl/halfband_fir.sv \
//       fpga/rtl/tdm_crossbar_router.sv fpga/rtl/m3a_pilot_top.sv \
//       fpga/rtl/tdm8_i2s_framer.sv fpga/rtl/atomic_ctrl_regbank.sv \
//       fpga/rtl/unit_failover_crossfader.sv fpga/rtl/m3a_system_top.sv \
//       fpga/sim/tb_m3a_system_reset.sv
//   vvp build/tb_m3a_system_reset.vvp
// Results: PENDING CI -- not executed in the authoring environment (AGENTS Sec.2.1).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_m3a_system_reset;

  localparam int NC = 8;
  localparam int SLOT_BITS = 32;
  localparam int AUDIO_BITS = 24;
  localparam int FRAME_BITS = NC*SLOT_BITS;       // 256
  localparam int CPB = 2;                          // CLK_PER_BCLK (even >= 2)
  localparam int NFRAMES = 28;
  localparam int U = 1073741824;                   // 2^30 unity Q2.30
  localparam int DESC_BASE = 4;                    // BBR=2 => DESC_BASE=4
  localparam int FRAME_CLK = FRAME_BITS*CPB;       // 512

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst = 1'b1;

  // DUT I/O
  wire rx_bclk, rx_fsync, tx_bclk, tx_fsync, tx_sd;
  logic rx_sd = 1'bx;
  wire frame_tick;
  logic [NC*24-1:0] unit_b_in = {NC*24{1'bx}};
  logic unit_b_ok = 1'bx;
  wire active_is_backup, fault_latched;
  wire [2:0] xfade_pos;
  logic reg_we = 1'bx;
  logic [5:0] reg_addr = 6'bx;
  logic [31:0] reg_wdata = 32'bx;
  logic [3:0] reg_be = 4'bx;
  logic reg_commit = 1'bx;
  logic [15:0] reg_epoch = 16'bx;
  logic reg_scene_recall = 1'bx;
  logic [5:0] reg_rd_addr = 6'd0;
  logic reg_rd_sel_shadow = 1'b0;
  wire [31:0] reg_rdata;
  wire commit_pending, commit_applied, shadow_dirty;
  wire [15:0] active_epoch, drop_conflict_cnt;
  logic hard_mute = 1'bx, sat_clear = 1'bx;
  wire sat_sticky, sat_any;
  wire [NC-1:0] sat_flag, sat_strip;
  wire [NC*25-1:0] gr_meter;
  wire [31:0] rx_overrun_cnt, tx_underrun_cnt;

  m3a_system_top #(
      .NUM_CHANNELS(NC), .RAMP_SAMPLES(8), .XFADE_SHIFT(2),
      .HB_TIMEOUT_CYCLES(64), .RECOVER_HOLD_SAMPLES(16),
      .CLK_PER_BCLK(CPB), .SLOT_BITS(SLOT_BITS), .AUDIO_BITS(AUDIO_BITS),
      .NUM_REGS(64)
  ) dut (
      .clk(clk), .rst(rst),
      .rx_bclk_out(rx_bclk), .rx_fsync_out(rx_fsync), .rx_sd_in(rx_sd),
      .tx_bclk_out(tx_bclk), .tx_fsync_out(tx_fsync), .tx_sd_out(tx_sd),
      .frame_tick(frame_tick),
      .unit_b_in(unit_b_in), .unit_b_ok(unit_b_ok),
      .active_is_backup(active_is_backup), .fault_latched(fault_latched),
      .xfade_pos(xfade_pos),
      .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_be(reg_be),
      .reg_commit(reg_commit), .reg_epoch(reg_epoch), .reg_scene_recall(reg_scene_recall),
      .reg_rd_addr(reg_rd_addr), .reg_rd_sel_shadow(reg_rd_sel_shadow), .reg_rdata(reg_rdata),
      .commit_pending(commit_pending), .commit_applied(commit_applied),
      .active_epoch(active_epoch), .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .hard_mute(hard_mute), .sat_clear(sat_clear), .sat_sticky(sat_sticky),
      .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any), .gr_meter(gr_meter),
      .rx_overrun_cnt(rx_overrun_cnt), .tx_underrun_cnt(tx_underrun_cnt)
  );

  integer errors = 0;

  // stimulus frames (in symmetric range, no -8388608 clamp corner)
  reg [NC*24-1:0] rx_vec [0:NFRAMES-1];
  reg [NC*24-1:0] tx_cap [0:63];
  integer tx_count = 0;
  integer f, s;

  initial begin
    for (f = 0; f < NFRAMES; f = f + 1)
      for (s = 0; s < NC; s = s + 1)
        rx_vec[f][s*24 +: 24] = ((s*7919 + f*104729 + 12345) % 16777215) - 8388607;
  end

  // ---- continuous X/Z monitor on all outputs out of reset --------------------
  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{rx_bclk, rx_fsync, tx_bclk, tx_fsync, tx_sd, frame_tick,
             active_is_backup, fault_latched, xfade_pos, reg_rdata,
             commit_pending, commit_applied, active_epoch, shadow_dirty,
             drop_conflict_cnt, sat_sticky, sat_flag, sat_strip, sat_any,
             gr_meter, rx_overrun_cnt, tx_underrun_cnt}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs t=%0t", $time);
      end
    end
  end

  // ---- RX serial driver (bit-bang, MSB-first, 24 audio + 8 zero pad) ---------
  integer rx_b = 0, rx_f = 0;
  reg [NC*24-1:0] rx_w = 0;
  always @(negedge rx_bclk) begin
    #1;
    if (rst) begin
      rx_b = 0; rx_f = 0; rx_w = 0; rx_sd = 1'b0;
    end else begin
      if (rx_fsync) begin
        rx_b = 0;
        rx_w = (rx_f < NFRAMES) ? rx_vec[rx_f] : {NC*24{1'b0}};
        rx_f = rx_f + 1;
      end
      if ((rx_b % SLOT_BITS) < AUDIO_BITS)
        rx_sd = rx_w[(rx_b/SLOT_BITS)*AUDIO_BITS + (AUDIO_BITS-1-(rx_b%SLOT_BITS))];
      else
        rx_sd = 1'b0;
      rx_b = rx_b + 1;
    end
  end

  // ---- TX serial capture (sample at posedge BCLK) ----------------------------
  integer tx_b = 0;
  reg [NC*24-1:0] tx_w = 0;
  always @(posedge tx_bclk) begin
    if (rst) begin
      tx_b = 0; tx_w = 0;
    end else begin
      if (tx_fsync) begin
        if (tx_b == FRAME_BITS) begin
          tx_cap[tx_count] = tx_w;
          tx_count = tx_count + 1;
        end
        tx_b = 0; tx_w = 0;
      end
      if ((tx_b % SLOT_BITS) < AUDIO_BITS)
        tx_w[(tx_b/SLOT_BITS)*AUDIO_BITS + (AUDIO_BITS-1-(tx_b%SLOT_BITS))] = tx_sd;
      else if (tx_sd !== 1'b0) begin
        errors = errors + 1;
        $display("FAIL: TX non-zero pad bit t=%0t", $time);
      end
      tx_b = tx_b + 1;
    end
  end

  // ---- reset / known checks --------------------------------------------------
  task automatic chk_reset_outputs;
    begin
      if ({rx_bclk, rx_fsync, tx_bclk, tx_fsync, tx_sd} !== 5'b0) begin
        errors = errors + 1; $display("FAIL: serial pins not 0 in reset t=%0t", $time);
      end
      if ({active_is_backup, fault_latched, xfade_pos, commit_pending, commit_applied,
           shadow_dirty, sat_sticky, sat_any} !== 10'b0
          || sat_flag !== {NC{1'b0}} || sat_strip !== {NC{1'b0}}
          || gr_meter !== {NC*25{1'b0}} || active_epoch !== 16'd0
          || drop_conflict_cnt !== 16'd0 || reg_rdata !== 32'd0
          || rx_overrun_cnt !== 32'd0 || tx_underrun_cnt !== 32'd0) begin
        errors = errors + 1; $display("FAIL: status not cleared in reset t=%0t", $time);
      end
    end
  endtask

  task automatic chk_known_internal;
    begin
      if ((^{dut.out_valid, dut.rp_state, dut.replay_idx, dut.active_regs,
             dut.u_regbank.sh, dut.u_regbank.snap, dut.u_regbank.commit_pending,
             dut.u_pilot.hold_valid, dut.u_pilot.in_count, dut.u_pilot.xb_count,
             dut.u_pilot.u_xb.state, dut.u_pilot.u_xb.g_act[0][0],
             dut.g_xfade[0].u_xf.state, dut.g_xfade[0].u_xf.xfade_pos,
             dut.g_xfade[7].u_xf.audio_out}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: internal X/Z t=%0t", $time);
      end
    end
  endtask

  // ---- register bus helpers --------------------------------------------------
  task automatic reg_wr(input integer a, input logic [31:0] d);
    begin
      @(negedge clk);
      reg_we = 1'b1; reg_addr = a[5:0]; reg_wdata = d; reg_be = 4'hF;
      reg_commit = 1'b0; reg_scene_recall = 1'b0;
      @(negedge clk); reg_we = 1'b0;
    end
  endtask

  task automatic reg_commit_pulse;
    integer guard;
    begin
      @(negedge clk); reg_commit = 1'b1; reg_epoch = 16'h0001;
      @(negedge clk); reg_commit = 1'b0;
      guard = 0;
      while (commit_applied !== 1'b1 && guard < 4*FRAME_CLK) begin
        @(posedge clk); guard = guard + 1;
      end
      if (commit_applied !== 1'b1) begin
        errors = errors + 1; $display("FAIL: commit_applied timeout t=%0t", $time);
      end
      @(negedge clk);
    end
  endtask

  // descriptor HI word builder (no `return`; assigns the function name)
  function automatic logic [31:0] desc_hi(input logic valid, input logic [2:0] op,
      input integer chan, input integer band, input integer src, input integer addr,
      input logic [2:0] ft, input logic det, input logic [2:0] whi);
    logic [31:0] h;
    begin
      h = 32'd0;
      h[2:0] = whi; h[5:3] = op; h[9:6] = chan[3:0]; h[12:10] = band[2:0];
      h[16:13] = src[3:0]; h[19:17] = addr[2:0]; h[22:20] = ft; h[23] = det;
      h[31] = valid;
      desc_hi = h;
    end
  endfunction

  task automatic boot_load;
    integer d;
    begin
      // LIVE_CTRL: force_backup=1 (failover to local Unit A), auto_recover=0
      reg_wr(0, 32'h0000_0001);
      // identity route: 8 ROUTE_WE descriptors (opcode 3) + ROUTE_COMMIT (opcode 6)
      for (d = 0; d < NC; d = d + 1) begin
        reg_wr(DESC_BASE + 2*d,     U);                                  // LO = unity
        reg_wr(DESC_BASE + 2*d + 1, desc_hi(1'b1, 3'd3, d, 0, d, 0, 3'd0, 1'b0, 3'd0));
      end
      reg_wr(DESC_BASE + 2*NC,     32'd0);
      reg_wr(DESC_BASE + 2*NC + 1, desc_hi(1'b1, 3'd6, 0, 0, 0, 0, 3'd0, 1'b0, 3'd0));
      reg_commit_pulse;
    end
  endtask

  task automatic wait_tx(input integer n);
    integer guard;
    begin
      guard = 0;
      while (tx_count < n && guard < 60*FRAME_CLK) begin
        @(posedge clk); guard = guard + 1;
      end
      if (tx_count < n) begin
        errors = errors + 1;
        $display("FAIL: TX capture timeout got=%0d exp=%0d t=%0t", tx_count, n, $time);
      end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk); rst = 1'b1;
      rx_sd = 1'bx; unit_b_in = {NC*24{1'bx}}; unit_b_ok = 1'bx;
      reg_we = 1'bx; reg_addr = 6'bx; reg_wdata = 32'bx; reg_be = 4'bx;
      reg_commit = 1'bx; reg_epoch = 16'bx; reg_scene_recall = 1'bx;
      hard_mute = 1'bx; sat_clear = 1'bx;
      repeat (6) @(posedge clk);
      #1; chk_reset_outputs;
      @(negedge clk); rst = 1'b0;
      rx_sd = 1'b0; unit_b_in = {NC*24{1'b0}}; unit_b_ok = 1'b1;
      reg_we = 1'b0; reg_addr = 6'd0; reg_wdata = 32'd0; reg_be = 4'hF;
      reg_commit = 1'b0; reg_epoch = 16'd0; reg_scene_recall = 1'b0;
      hard_mute = 1'b0; sat_clear = 1'b0;
      #1; chk_known_internal;
      tx_count = 0; tx_b = 0; tx_w = 0; rx_b = 0; rx_f = 0; rx_w = 0;
    end
  endtask

  // ---- global watchdog -------------------------------------------------------
  initial begin
    #20000000;
    $display("FAIL: global timeout");
    $fatal(1);
  end

  integer j;
  initial begin
    do_reset;
    boot_load;
    wait_tx(NFRAMES + 2);

    // unity loopback: TX frame j == RX frame j-2 once crossfade settled (pos==N)
    if (active_is_backup !== 1'b1) begin
      errors = errors + 1; $display("FAIL: not on backup after force t=%0t", $time);
    end
    if (xfade_pos !== 3'd4) begin
      errors = errors + 1; $display("FAIL: xfade_pos != 4 t=%0t", $time);
    end
    if (tx_cap[0] !== {NC*24{1'b0}} || tx_cap[1] !== {NC*24{1'b0}}) begin
      errors = errors + 1; $display("FAIL: TX frame0/1 not zero (boot underruns) t=%0t", $time);
    end
    for (j = NFRAMES - 8; j < NFRAMES; j = j + 1) begin
      if (tx_cap[j] !== rx_vec[j-2]) begin
        errors = errors + 1;
        $display("FAIL: unity loopback frame %0d exp=%h got=%h t=%0t",
                 j, rx_vec[j-2], tx_cap[j], $time);
      end
    end
    if (tx_underrun_cnt !== 32'd2) begin
      errors = errors + 1; $display("FAIL: tx_underrun_cnt=%0d exp 2", tx_underrun_cnt);
    end
    if (rx_overrun_cnt !== 32'd0) begin
      errors = errors + 1; $display("FAIL: rx_overrun_cnt=%0d exp 0", rx_overrun_cnt);
    end
    if (sat_sticky !== 1'b0) begin
      errors = errors + 1; $display("FAIL: sat_sticky set under unity headroom");
    end

    // mid-stream re-reset and recovery
    do_reset;
    boot_load;
    wait_tx(NFRAMES + 2);
    for (j = NFRAMES - 8; j < NFRAMES; j = j + 1)
      if (tx_cap[j] !== rx_vec[j-2]) begin
        errors = errors + 1;
        $display("FAIL: post-re-reset loopback frame %0d exp=%h got=%h t=%0t",
                 j, rx_vec[j-2], tx_cap[j], $time);
      end
    chk_known_internal;

    if (errors == 0) $display("TB_M3A_SYSTEM_RESET: PASS");
    else             $display("TB_M3A_SYSTEM_RESET: FAIL (errors=%0d)", errors);
    $finish;
  end

endmodule

`default_nettype wire
