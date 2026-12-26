// -----------------------------------------------------------------------------
// tb_insert_tap_router — Standalone Icarus 12.0-compatible 4-state testbench
//                        for fpga/rtl/insert_tap_router.sv.
//
// Verifies:
//   1. Reset recovery with 1'bx stimulus on all inputs + mid-stream sync reset
//      (confirming synchronous, non-async reset behavior).
//   2. Continuous zero-X monitor on all outputs whenever rst === 1'b0.
//   3. Delay-matched Direct-Thru default (exact 1+1 beat latency, bit-exact).
//   4. Pre-DSP Insert active + Send tap + Return mux + live bypass toggle
//      (no latency jump) + fail-safe return fallback when insert_ret_valid=0.
//   5. Post-DSP Insert active + Send tap + Return mux + live bypass toggle.
//   6. Hardware feedback-loop guard:
//        * direct self-loop dst_id == src_id (normal, bypassed, and ext_rt=1)
//        * fault_clear vs reject priority (reject wins)
//        * 2-hop zero-delay cycle via dst_id -> src_id
//        * 3-hop zero-delay cycle via dst_id -> src_id
//        * 4-hop zero-delay cycle combining insert edges + bus_zd_mask
//        * valid external round-trip breaking an apparent cycle (ext_rt=1)
//        * valid non-cyclic 4-channel chain
//   7. Randomized AXI-Stream backpressure (fork/join) with zero drop/dup.
//
// Build/run (repo root):
//   iverilog -g2012 -Wall -o build/tb_insert_tap_router.vvp \
//       fpga/rtl/insert_tap_router.sv fpga/sim/tb_insert_tap_router.sv
//   vvp build/tb_insert_tap_router.vvp
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_insert_tap_router;

  localparam int unsigned N_CH = 4;
  localparam int unsigned DW   = 24;
  localparam int unsigned ID_W = 8;
  localparam int unsigned CHW  = 2;

  localparam logic [1:0] FAULT_NONE      = 2'd0;
  localparam logic [1:0] FAULT_SELF_LOOP = 2'd1;
  localparam logic [1:0] FAULT_BUS_CYCLE = 2'd2;

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst = 1'b1;

  logic [N_CH*DW-1:0] pre_in           = {(N_CH*DW){1'bx}};
  logic               pre_valid        = 1'bx;
  wire                pre_ready;
  logic               dsp_ready_drv    = 1'b0;
  logic               bp_loopback_en   = 1'b0;
  logic [N_CH*DW-1:0] post_in_drv      = {(N_CH*DW){1'bx}};
  logic               post_valid_drv   = 1'bx;

  wire  [N_CH*DW-1:0] dsp_out;
  wire                dsp_valid;
  wire                post_ready;
  wire                dsp_ready = bp_loopback_en ? post_ready : dsp_ready_drv;

  wire  [N_CH*DW-1:0] post_in    = bp_loopback_en ? dsp_out   : post_in_drv;
  wire                post_valid = bp_loopback_en ? dsp_valid : post_valid_drv;
  wire  [N_CH*DW-1:0] y_out;
  wire                y_valid;
  logic               y_ready          = 1'b0;

  wire  [N_CH*DW-1:0] insert_send_data;
  wire  [N_CH-1:0]    insert_send_valid;
  logic [N_CH*DW-1:0] insert_ret_data  = {(N_CH*DW){1'bx}};
  logic [N_CH-1:0]    insert_ret_valid = {N_CH{1'bx}};
  logic [N_CH-1:0]    bypass           = {N_CH{1'bx}};

  logic               cfg_commit       = 1'bx;
  wire                cfg_ready;
  logic [CHW-1:0]     cfg_chan         = {CHW{1'bx}};
  logic               cfg_insert_en    = 1'bx;
  logic               cfg_tap_post     = 1'bx;
  logic               cfg_ext_rt       = 1'bx;
  logic [ID_W-1:0]    cfg_dst_id       = {ID_W{1'bx}};
  logic [ID_W-1:0]    cfg_src_id       = {ID_W{1'bx}};
  logic [N_CH-1:0]    cfg_bus_zd_mask  = {N_CH{1'bx}};

  logic               fault_clear      = 1'bx;
  wire                fault_latched;
  wire                fault_reject_pulse;
  wire  [1:0]         fault_code;
  wire  [CHW-1:0]     fault_chan;
  wire  [15:0]        reject_count;
  wire                commit_ok_pulse;

  wire  [N_CH-1:0]      act_en_o;
  wire  [N_CH-1:0]      act_tap_post_o;
  wire  [N_CH-1:0]      act_ext_rt_o;
  wire  [N_CH*ID_W-1:0] act_dst_id_o;
  wire  [N_CH*ID_W-1:0] act_src_id_o;

  insert_tap_router #(
      .N_CH(N_CH),
      .DW(DW),
      .ID_W(ID_W),
      .ALLOW_EXT_SELF_ID(1'b0)
  ) dut (
      .clk(clk), .rst(rst),
      .pre_in(pre_in), .pre_valid(pre_valid), .pre_ready(pre_ready),
      .dsp_out(dsp_out), .dsp_valid(dsp_valid), .dsp_ready(dsp_ready),
      .post_in(post_in), .post_valid(post_valid), .post_ready(post_ready),
      .y_out(y_out), .y_valid(y_valid), .y_ready(y_ready),
      .insert_send_data(insert_send_data), .insert_send_valid(insert_send_valid),
      .insert_ret_data(insert_ret_data), .insert_ret_valid(insert_ret_valid),
      .bypass(bypass),
      .cfg_commit(cfg_commit), .cfg_ready(cfg_ready),
      .cfg_chan(cfg_chan), .cfg_insert_en(cfg_insert_en),
      .cfg_tap_post(cfg_tap_post), .cfg_ext_rt(cfg_ext_rt),
      .cfg_dst_id(cfg_dst_id), .cfg_src_id(cfg_src_id),
      .cfg_bus_zd_mask(cfg_bus_zd_mask),
      .fault_clear(fault_clear),
      .fault_latched(fault_latched),
      .fault_reject_pulse(fault_reject_pulse),
      .fault_code(fault_code),
      .fault_chan(fault_chan),
      .reject_count(reject_count),
      .commit_ok_pulse(commit_ok_pulse),
      .act_en_o(act_en_o),
      .act_tap_post_o(act_tap_post_o),
      .act_ext_rt_o(act_ext_rt_o),
      .act_dst_id_o(act_dst_id_o),
      .act_src_id_o(act_src_id_o)
  );

  integer errors = 0;

  // Continuous zero-X monitor whenever out of reset
  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{pre_ready, dsp_valid, dsp_out, post_ready, y_valid, y_out,
             insert_send_valid, cfg_ready, fault_latched, fault_reject_pulse,
             fault_code, fault_chan, reject_count, commit_ok_pulse,
             act_en_o, act_tap_post_o, act_ext_rt_o,
             act_dst_id_o, act_src_id_o}) === 1'bx) begin
        errors = errors + 1;
        if (errors <= 10)
          $display("FAIL: X/Z output detected @%0t pre_r=%b dsp_v=%b dsp_o=%h post_r=%b y_v=%b y_o=%h sv=%b cfg_r=%b fl=%b fr=%b fc=%b fch=%b rc=%h ok=%b en=%b tp=%b ext=%b dst=%h src=%h",
                   $time, pre_ready, dsp_valid, dsp_out, post_ready, y_valid, y_out,
                   insert_send_valid, cfg_ready, fault_latched, fault_reject_pulse,
                   fault_code, fault_chan, reject_count, commit_ok_pulse,
                   act_en_o, act_tap_post_o, act_ext_rt_o, act_dst_id_o, act_src_id_o);
      end
    end
  end

  task automatic check_reset_state;
    begin
      if (pre_ready !== 1'b1 || post_ready !== 1'b1 || cfg_ready !== 1'b1 ||
          dsp_valid !== 1'b0 || y_valid !== 1'b0 ||
          dsp_out !== {(N_CH*DW){1'b0}} || y_out !== {(N_CH*DW){1'b0}} ||
          insert_send_valid !== {N_CH{1'b0}} ||
          fault_latched !== 1'b0 || fault_reject_pulse !== 1'b0 ||
          fault_code !== FAULT_NONE || reject_count !== 16'd0 ||
          commit_ok_pulse !== 1'b0 || act_en_o !== {N_CH{1'b0}}) begin
        errors = errors + 1;
        $display("FAIL: reset state mismatch @%0t (pre_r=%b post_r=%b cfg_r=%b fl=%b rc=%0d)",
                 $time, pre_ready, post_ready, cfg_ready, fault_latched, reject_count);
      end
    end
  endtask

  task automatic clear_inputs;
    begin
      pre_in           = {(N_CH*DW){1'b0}};
      pre_valid        = 1'b0;
      dsp_ready_drv    = 1'b1;
      post_in_drv      = {(N_CH*DW){1'b0}};
      post_valid_drv   = 1'b0;
      bp_loopback_en   = 1'b0;
      y_ready          = 1'b1;
      insert_ret_data  = {(N_CH*DW){1'b0}};
      insert_ret_valid = {N_CH{1'b0}};
      bypass           = {N_CH{1'b0}};
      cfg_commit       = 1'b0;
      cfg_chan         = {CHW{1'b0}};
      cfg_insert_en    = 1'b0;
      cfg_tap_post     = 1'b0;
      cfg_ext_rt       = 1'b0;
      cfg_dst_id       = {ID_W{1'b0}};
      cfg_src_id       = {ID_W{1'b0}};
      cfg_bus_zd_mask  = {N_CH{1'b0}};
      fault_clear      = 1'b0;
    end
  endtask

  task automatic do_commit(
      input logic [CHW-1:0]  ch,
      input logic            en,
      input logic            tap_post,
      input logic            ext_rt,
      input logic [ID_W-1:0] dst_id,
      input logic [ID_W-1:0] src_id,
      input logic [N_CH-1:0] bus_zd,
      input logic            sim_fault_clear,
      output logic           saw_ok,
      output logic           saw_rej,
      output logic [1:0]     cap_code,
      output logic [CHW-1:0] cap_chan
  );
    integer guard;
    begin
      saw_ok   = 1'b0;
      saw_rej  = 1'b0;
      cap_code = FAULT_NONE;
      cap_chan = {CHW{1'b0}};
      guard    = 0;
      while (cfg_ready !== 1'b1 && guard < 32) begin
        @(posedge clk);
        guard = guard + 1;
      end
      if (cfg_ready !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: cfg_ready timeout @%0t", $time);
      end
      @(negedge clk);
      cfg_chan        = ch;
      cfg_insert_en   = en;
      cfg_tap_post    = tap_post;
      cfg_ext_rt      = ext_rt;
      cfg_dst_id      = dst_id;
      cfg_src_id      = src_id;
      cfg_bus_zd_mask = bus_zd;
      cfg_commit      = 1'b1;
      @(posedge clk);
      @(negedge clk);
      cfg_commit = 1'b0;
      guard = 0;
      while (!saw_ok && !saw_rej && guard < 32) begin
        if (sim_fault_clear) fault_clear = 1'b1;
        @(posedge clk); #1;
        if (commit_ok_pulse) saw_ok = 1'b1;
        if (fault_reject_pulse) begin
          saw_rej  = 1'b1;
          cap_code = fault_code;
          cap_chan = fault_chan;
        end
        if (sim_fault_clear) begin
          @(negedge clk);
          fault_clear = 1'b0;
        end
        guard = guard + 1;
      end
      if (!saw_ok && !saw_rej) begin
        errors = errors + 1;
        $display("FAIL: commit result timeout ch=%0d @%0t", ch, $time);
      end
      @(negedge clk);
      fault_clear = 1'b0;
    end
  endtask

  // Pack helper
  function automatic logic [N_CH*DW-1:0] pack4(
      input logic signed [DW-1:0] c0,
      input logic signed [DW-1:0] c1,
      input logic signed [DW-1:0] c2,
      input logic signed [DW-1:0] c3
  );
    pack4 = {c3, c2, c1, c0};
  endfunction

  task automatic expect_eq24(
      input logic [DW-1:0] got,
      input logic [DW-1:0] exp,
      input integer        tag
  );
    begin
      if (got !== exp) begin
        errors = errors + 1;
        $display("FAIL: tag=%0d got=0x%06h exp=0x%06h @%0t", tag, got, exp, $time);
      end
    end
  endtask

  logic ok_f, rej_f;
  logic [1:0] fcode_c;
  logic [CHW-1:0] fchan_c;
  logic [N_CH*DW-1:0] bp_cap [0:15];
  logic [N_CH*DW-1:0] bp_exp [0:15];
  logic bp_active = 1'b0;
  integer bp_tx = 0, bp_rx = 0;
  always @(posedge clk) begin
    if (!rst && bp_active) begin
      if (pre_valid && pre_ready) bp_tx <= bp_tx + 1;
      if (y_valid && y_ready) begin
        bp_cap[bp_rx] <= y_out;
        bp_rx <= bp_rx + 1;
      end
    end
  end
  integer i;
  logic [N_CH-1:0] old_en;

  initial begin
    // ---- 1. Reset with X stimulus ------------------------------------------
    repeat (3) @(posedge clk);
    #1;
    check_reset_state;

    @(negedge clk);
    rst = 1'b0;
    clear_inputs;
    #1;
    check_reset_state;

    // ---- 2. Direct-Thru default: exact 1+1 beat latency, bit-exact ---------
    @(negedge clk);
    pre_in    = pack4(24'sh111111, 24'sh222222, -24'sh033333, 24'sh444444);
    pre_valid = 1'b1;
    @(posedge clk); #1;
    if (dsp_valid !== 1'b1) begin errors = errors + 1; $display("FAIL: dsp_valid missing"); end
    expect_eq24(dsp_out[0*DW +: DW], 24'h111111, 100);
    expect_eq24(dsp_out[1*DW +: DW], 24'h222222, 101);
    expect_eq24(dsp_out[2*DW +: DW], -24'sh033333, 102);
    expect_eq24(dsp_out[3*DW +: DW], 24'h444444, 103);
    if (insert_send_valid !== 4'b0000) begin
      errors = errors + 1; $display("FAIL: send_valid asserted while disabled");
    end

    @(negedge clk);
    pre_valid      = 1'b0;
    post_in_drv    = dsp_out;
    post_valid_drv = 1'b1;
    @(posedge clk); #1;
    if (y_valid !== 1'b1) begin errors = errors + 1; $display("FAIL: y_valid missing"); end
    expect_eq24(y_out[0*DW +: DW], 24'h111111, 104);
    expect_eq24(y_out[1*DW +: DW], 24'h222222, 105);
    expect_eq24(y_out[2*DW +: DW], -24'sh033333, 106);
    expect_eq24(y_out[3*DW +: DW], 24'h444444, 107);
    @(negedge clk);
    post_valid_drv = 1'b0;

    // ---- 3. Pre-DSP Insert on ch0 + live bypass + fail-safe ret_valid=0 ----
    do_commit(2'd0, 1'b1, 1'b0, 1'b0, 8'd10, 8'd20, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f || rej_f || act_en_o[0] !== 1'b1 || act_tap_post_o[0] !== 1'b0) begin
      errors = errors + 1; $display("FAIL: ch0 pre-DSP commit failed");
    end

    // Active return on ch0
    @(negedge clk);
    pre_in           = pack4(24'sh010203, 24'sh040506, 24'sh070809, 24'sh0A0B0C);
    pre_valid        = 1'b1;
    insert_ret_data  = pack4(24'sh7A7A7A, 24'sh555555, 24'sh666666, 24'sh777777);
    insert_ret_valid = 4'b0001;
    bypass           = 4'b0000;
    @(posedge clk); #1;
    expect_eq24(insert_send_data[0*DW +: DW], 24'h010203, 200);
    if (insert_send_valid[0] !== 1'b1) begin errors = errors + 1; $display("FAIL: ch0 pre send_valid"); end
    expect_eq24(dsp_out[0*DW +: DW], 24'h7A7A7A, 201);
    expect_eq24(dsp_out[1*DW +: DW], 24'h040506, 202);

    // Live Direct-Thru bypass toggle on ch0 (same 1-beat latency; tap still live)
    @(negedge clk);
    pre_in = pack4(24'sh123456, 24'sh040506, 24'sh070809, 24'sh0A0B0C);
    bypass = 4'b0001;
    @(posedge clk); #1;
    expect_eq24(insert_send_data[0*DW +: DW], 24'h123456, 203);
    if (insert_send_valid[0] !== 1'b1) begin errors = errors + 1; $display("FAIL: ch0 send_valid during bypass"); end
    expect_eq24(dsp_out[0*DW +: DW], 24'h123456, 204);

    // Fail-safe: ret_valid=0 with bypass=0 -> dry input, no stall
    @(negedge clk);
    bypass           = 4'b0000;
    insert_ret_valid = 4'b0000;
    pre_in           = pack4(24'sh234567, 24'sh040506, 24'sh070809, 24'sh0A0B0C);
    @(posedge clk); #1;
    expect_eq24(dsp_out[0*DW +: DW], 24'h234567, 205);
    @(negedge clk);
    pre_valid = 1'b0;

    // ---- 4. Post-DSP Insert on ch1 + live bypass ---------------------------
    do_commit(2'd1, 1'b1, 1'b1, 1'b0, 8'd11, 8'd21, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f || rej_f || act_en_o[1] !== 1'b1 || act_tap_post_o[1] !== 1'b1) begin
      errors = errors + 1; $display("FAIL: ch1 post-DSP commit failed");
    end

    @(negedge clk);
    pre_in           = pack4(24'sh000111, 24'sh000222, 24'sh000333, 24'sh000444);
    pre_valid        = 1'b1;
    post_in_drv      = pack4(24'sh100111, 24'sh100222, 24'sh100333, 24'sh100444);
    post_valid_drv   = 1'b1;
    insert_ret_data  = pack4(24'sh7A7A7A, 24'sh6B6B6B, 24'sh666666, 24'sh777777);
    insert_ret_valid = 4'b0010;
    bypass           = 4'b0000;
    @(posedge clk); #1;
    expect_eq24(dsp_out[1*DW +: DW], 24'h000222, 300);          // ch1 pre untouched
    expect_eq24(insert_send_data[1*DW +: DW], 24'h100222, 301); // ch1 post tapped
    if (insert_send_valid[1] !== 1'b1) begin errors = errors + 1; $display("FAIL: ch1 post send_valid"); end
    expect_eq24(y_out[1*DW +: DW], 24'h6B6B6B, 302);            // ch1 post insert return

    @(negedge clk);
    bypass      = 4'b0010;
    post_in_drv = pack4(24'sh100111, 24'sh100999, 24'sh100333, 24'sh100444);
    @(posedge clk); #1;
    expect_eq24(y_out[1*DW +: DW], 24'h100999, 303);            // ch1 Direct-Thru
    @(negedge clk);
    pre_valid      = 1'b0;
    post_valid_drv = 1'b0;
    bypass         = 4'b0000;

    // ---- 5. Feedback-loop guard tests --------------------------------------
    // 5a. Direct self-loop on ch0 (dst == src == 30)
    old_en = act_en_o;
    do_commit(2'd0, 1'b1, 1'b0, 1'b0, 8'd30, 8'd30, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || ok_f || fcode_c !== FAULT_SELF_LOOP || fchan_c !== 2'd0 ||
        fault_latched !== 1'b1 || reject_count !== 16'd1 || act_en_o !== old_en ||
        act_dst_id_o[0*ID_W +: ID_W] !== 8'd10) begin
      errors = errors + 1; $display("FAIL: 5a self-loop reject mismatch @%0t", $time);
    end

    // 5b. Self-loop while bypassed MUST still be rejected + reject beats fault_clear
    @(negedge clk);
    bypass = 4'b0001;
    do_commit(2'd0, 1'b1, 1'b0, 1'b0, 8'd31, 8'd31, 4'b0000, 1'b1, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || fcode_c !== FAULT_SELF_LOOP || fault_latched !== 1'b1 || reject_count !== 16'd2) begin
      errors = errors + 1; $display("FAIL: 5b bypass self-loop / clear priority mismatch @%0t", $time);
    end

    // 5c. Self-loop with ext_rt=1 blocked when ALLOW_EXT_SELF_ID==0
    do_commit(2'd2, 1'b1, 1'b0, 1'b1, 8'd32, 8'd32, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || fcode_c !== FAULT_SELF_LOOP || fchan_c !== 2'd2 || reject_count !== 16'd3) begin
      errors = errors + 1; $display("FAIL: 5c ext_rt self-loop mismatch @%0t", $time);
    end

    // Clear sticky fault (cumulative reject_count retained)
    @(negedge clk); fault_clear = 1'b1; bypass = 4'b0000;
    @(posedge clk); #1;
    if (fault_latched !== 1'b0 || fault_code !== FAULT_NONE || reject_count !== 16'd3) begin
      errors = errors + 1; $display("FAIL: fault_clear mismatch @%0t", $time);
    end
    @(negedge clk); fault_clear = 1'b0;

    // 5d. 2-hop zero-delay cycle: ch0(dst=41,src=40) ok, ch1(dst=40,src=41) REJECTED
    do_commit(2'd0, 1'b1, 1'b0, 1'b0, 8'd41, 8'd40, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: 5d ch0 setup"); end
    do_commit(2'd1, 1'b1, 1'b1, 1'b0, 8'd40, 8'd41, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || fcode_c !== FAULT_BUS_CYCLE || fchan_c !== 2'd1 ||
        act_dst_id_o[1*ID_W +: ID_W] !== 8'd11) begin
      errors = errors + 1; $display("FAIL: 5d 2-hop cycle reject mismatch @%0t", $time);
    end

    // 5e. External round-trip breaks the 2-hop cycle -> ALLOWED
    do_commit(2'd1, 1'b1, 1'b1, 1'b1, 8'd40, 8'd41, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f || rej_f || act_ext_rt_o[1] !== 1'b1) begin
      errors = errors + 1; $display("FAIL: 5e external round-trip should be accepted");
    end

    // 5f. 3-hop zero-delay cycle: ch0(51<-50), ch1(52<-51), ch2(50<-52) -> ch2 REJECTED
    do_commit(2'd0, 1'b1, 1'b0, 1'b0, 8'd51, 8'd50, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    do_commit(2'd1, 1'b1, 1'b0, 1'b0, 8'd52, 8'd51, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    do_commit(2'd2, 1'b1, 1'b0, 1'b0, 8'd50, 8'd52, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || fcode_c !== FAULT_BUS_CYCLE || fchan_c !== 2'd2) begin
      errors = errors + 1; $display("FAIL: 5f 3-hop cycle reject mismatch @%0t", $time);
    end

    // 5g. 4-hop mixed insert + bus_zd_mask zero-delay cycle:
    //     ch0 -> ch1 (bus_zd), ch1 -> ch2 (dst=62==src=62), ch2 -> ch3 (bus_zd), ch3 -> ch0 (bus_zd)
    do_commit(2'd0, 1'b0, 1'b0, 1'b0, 8'd0,  8'd0,  4'b0010, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: 5g ch0"); end
    do_commit(2'd1, 1'b1, 1'b0, 1'b0, 8'd62, 8'd61, 4'b0000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: 5g ch1"); end
    do_commit(2'd2, 1'b1, 1'b0, 1'b0, 8'd63, 8'd62, 4'b1000, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: 5g ch2"); end
    do_commit(2'd3, 1'b0, 1'b0, 1'b0, 8'd0,  8'd0,  4'b0001, 1'b0, ok_f, rej_f, fcode_c, fchan_c);
    if (!rej_f || fcode_c !== FAULT_BUS_CYCLE || fchan_c !== 2'd3) begin
      errors = errors + 1; $display("FAIL: 5g 4-hop mixed bus cycle reject mismatch @%0t", $time);
    end

    // ---- 6. Mid-stream synchronous reset check (must NOT act async) --------
    @(negedge clk);
    rst = 1'b1;
    #1;
    if (act_en_o[1] !== 1'b1) begin
      errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time);
    end
    @(posedge clk); #1;
    check_reset_state;
    @(negedge clk);
    rst = 1'b0;
    clear_inputs;
    #1;

    // ---- 7. AXI-Stream backpressure test (race-free continuous loopback) ---
    for (i = 0; i < 16; i = i + 1) bp_exp[i] = {(N_CH*DW){1'b0}};
    for (i = 0; i < 12; i = i + 1) begin
      bp_exp[i] = pack4(24'sd100 + i, 24'sd200 + i, 24'sd300 + i, 24'sd400 + i);
    end
    @(negedge clk);
    bp_tx          = 0;
    bp_rx          = 0;
    bp_active      = 1'b1;
    pre_valid      = 1'b0;
    bp_loopback_en = 1'b1;
    y_ready        = 1'b1;
    fork
      begin
        while (bp_tx < 12) begin
          @(negedge clk);
          if (bp_tx < 12) begin
            pre_in    = bp_exp[bp_tx];
            pre_valid = 1'b1;
          end else begin
            pre_valid = 1'b0;
          end
          @(posedge clk); #1;
        end
        @(negedge clk);
        pre_valid = 1'b0;
      end
      begin
        while (bp_rx < 12) begin
          @(negedge clk);
          y_ready = (($random % 3) != 0);
          @(posedge clk); #1;
        end
        @(negedge clk);
        y_ready = 1'b1;
      end
    join
    @(negedge clk);
    bp_active      = 1'b0;
    bp_loopback_en = 1'b0;
    post_valid_drv = 1'b0;
    dsp_ready_drv  = 1'b1;
    for (i = 0; i < 12; i = i + 1) begin
      if (bp_cap[i] !== bp_exp[i]) begin
        errors = errors + 1;
        $display("FAIL: backpressure beat %0d got=0x%0h exp=0x%0h", i, bp_cap[i], bp_exp[i]);
      end
    end

    if (errors == 0) $display("TB_INSERT_TAP_ROUTER: PASS (0 errors)");
    else             $display("TB_INSERT_TAP_ROUTER: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #200000;
    $display("TB_INSERT_TAP_ROUTER: FAIL (timeout)");
    $finish;
  end

endmodule

`default_nettype wire
