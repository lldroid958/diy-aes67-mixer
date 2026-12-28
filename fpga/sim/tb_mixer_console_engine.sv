// -----------------------------------------------------------------------------
// tb_mixer_console_engine — Standalone Icarus 12.0-compatible 4-state testbench
//                           for fpga/rtl/mixer_console_engine.sv.
//
// Instances:
//   DUT0 (default 8 -> 4 -> 2 -> 4, RAMP_SAMPLES=4):
//     1. Reset recovery with 1'bx stimulus + continuous zero-X monitor.
//     2. Silent out-of-reset state (crossbars muted, zero faults).
//     3. Multi-stage signal flow: Strip -> Bus -> Main LR -> Matrix (exact sums
//        bit-for-bit across all 3 crossbars + bus_tap_out/main_tap_out checks).
//     4. Per-bus Compressor active dynamics (GR meter > 0, reduced level) +
//        delay-matched bypass_bus_comp restoration (bit-exact unity, 0 shift).
//     5. Pre-DSP Insert on Strip 0 & Post-DSP Insert on Bus 1 + live Direct-Thru
//        bypass toggle + Main 0 & Matrix 2 insert tap verification.
//     6. Hardware Feedback-Loop Guard rejection: Strip self-loop + Bus 2-hop
//        zero-delay cycle (latched fault, fault_code, reject_count, state intact).
//     7. Overdrive saturation + sat_sticky/sat_clear + hard_mute + backpressure.
//     8. Mid-stream synchronous reset recovery.
//   DUT1 (production scale 32 -> 32 -> 2 -> 8, RAMP_SAMPLES=4):
//     Elaboration + reset/X + unity route commit + 2 end-to-end audio frames.
//
// Build/run (repo root):
//   iverilog -g2012 -Wall -o build/tb_mixer_console_engine.vvp \
//       fpga/rtl/biquad_cascade_5band.sv fpga/rtl/compressor_core.sv \
//       fpga/rtl/tdm_crossbar_router.sv fpga/rtl/insert_tap_router.sv \
//       fpga/rtl/mixer_console_engine.sv fpga/sim/tb_mixer_console_engine.sv
//   vvp build/tb_mixer_console_engine.vvp
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_mixer_console_engine;

  localparam int unsigned NS0 = 8, NB0 = 4, NM0 = 2, NX0 = 4;
  localparam int unsigned NS1 = 32, NB1 = 32, NM1 = 2, NX1 = 8;
  localparam int unsigned DW  = 24;
  localparam int unsigned CFGW0 = 3;
  localparam int unsigned SRCW0 = 3;
  localparam int unsigned CFGW1 = 5;
  localparam int unsigned SRCW1 = 5;
  localparam int unsigned ID_W  = 8;
  localparam int unsigned COEFF_FRAC = 33;
  localparam logic [31:0] UNITY = 32'd1073741824; // 2^30 exact unity (Q2.30)
  localparam logic [31:0] HALF  = 32'd536870912;  // 2^29 exact 0.5   (Q2.30)

  localparam logic [1:0] STG_STRIP = 2'd0, STG_BUS = 2'd1, STG_MAIN = 2'd2, STG_MATRIX = 2'd3;
  localparam logic [1:0] BLK_EQ    = 2'd0, BLK_COMP = 2'd1, BLK_ROUTE = 2'd2, BLK_INSERT = 2'd3;

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst = 1'b1;

  // ---- DUT0 (8 -> 4 -> 2 -> 4) ----------------------------------------------
  logic [NS0*DW-1:0] x_in          = {(NS0*DW){1'bx}};
  logic              x_valid       = 1'bx;
  wire               x_ready;
  wire  [NX0*DW-1:0] matrix_out;
  wire               matrix_valid;
  logic              matrix_ready  = 1'b0;

  wire  [NB0*DW-1:0] bus_tap_out;
  wire               bus_tap_valid;
  wire  [NM0*DW-1:0] main_tap_out;
  wire               main_tap_valid;

  wire  [NS0*DW-1:0] strip_ins_send_data;
  wire  [NS0-1:0]    strip_ins_send_valid;
  logic [NS0*DW-1:0] strip_ins_ret_data  = {(NS0*DW){1'b0}};
  logic [NS0-1:0]    strip_ins_ret_valid = {NS0{1'b0}};

  wire  [NB0*DW-1:0] bus_ins_send_data;
  wire  [NB0-1:0]    bus_ins_send_valid;
  logic [NB0*DW-1:0] bus_ins_ret_data    = {(NB0*DW){1'b0}};
  logic [NB0-1:0]    bus_ins_ret_valid   = {NB0{1'b0}};

  wire  [NM0*DW-1:0] main_ins_send_data;
  wire  [NM0-1:0]    main_ins_send_valid;
  logic [NM0*DW-1:0] main_ins_ret_data   = {(NM0*DW){1'b0}};
  logic [NM0-1:0]    main_ins_ret_valid  = {NM0{1'b0}};

  wire  [NX0*DW-1:0] mtx_ins_send_data;
  wire  [NX0-1:0]    mtx_ins_send_valid;
  logic [NX0*DW-1:0] mtx_ins_ret_data    = {(NX0*DW){1'b0}};
  logic [NX0-1:0]    mtx_ins_ret_valid   = {NX0{1'b0}};

  logic [NS0-1:0]    bypass_strip_eq     = {NS0{1'b0}};
  logic [NS0*5-1:0]  bypass_strip_band   = {(NS0*5){1'b0}};
  logic [NS0-1:0]    bypass_strip_comp   = {NS0{1'b0}};
  logic [NS0-1:0]    bypass_strip_ins    = {NS0{1'b0}};
  logic [NB0-1:0]    bypass_bus_eq       = {NB0{1'b0}};
  logic [NB0*5-1:0]  bypass_bus_band     = {(NB0*5){1'b0}};
  logic [NB0-1:0]    bypass_bus_comp     = {NB0{1'b0}};
  logic [NB0-1:0]    bypass_bus_ins      = {NB0{1'b0}};
  logic [NM0-1:0]    bypass_main_eq      = {NM0{1'b0}};
  logic [NM0*5-1:0]  bypass_main_band    = {(NM0*5){1'b0}};
  logic [NM0-1:0]    bypass_main_comp    = {NM0{1'b0}};
  logic [NM0-1:0]    bypass_main_ins     = {NM0{1'b0}};
  logic [NX0-1:0]    bypass_mtx_ins      = {NX0{1'b0}};
  logic              hard_mute           = 1'bx;

  logic              cfg_we              = 1'b0;
  logic              cfg_commit          = 1'b0;
  logic [1:0]        cfg_stage           = 2'd0;
  logic [1:0]        cfg_block           = 2'd0;
  logic [CFGW0-1:0]  cfg_chan            = {CFGW0{1'b0}};
  logic [2:0]        cfg_band            = 3'd0;
  logic [SRCW0-1:0]  cfg_src             = {SRCW0{1'b0}};
  logic [2:0]        cfg_addr            = 3'd0;
  logic signed [COEFF_FRAC+1:0] cfg_wdata = 35'sd0;
  logic [2:0]        cfg_ftype           = 3'd0;
  logic              cfg_det             = 1'b0;

  logic              ins_en              = 1'b0;
  logic              ins_tap_post        = 1'b0;
  logic              ins_ext_rt          = 1'b0;
  logic [ID_W-1:0]   ins_dst_id          = 8'd0;
  logic [ID_W-1:0]   ins_src_id          = 8'd0;
  logic [NS0-1:0]    ins_bus_zd_mask     = {NS0{1'b0}};
  logic [3:0]        ins_fault_clear     = 4'b0000;

  wire  [3:0]        ins_cfg_ready, ins_commit_ok, ins_fault_latched, ins_fault_reject_pulse;
  wire  [7:0]        ins_fault_code;
  wire  [4*CFGW0-1:0] ins_fault_chan;
  wire  [63:0]       ins_reject_count;
  wire               any_fault_latched, any_fault_reject_pulse;
  wire  [NB0-1:0]    xb_sb_sat;
  wire  [NM0-1:0]    xb_bm_sat;
  wire  [NX0-1:0]    xb_mm_sat;
  wire  [NS0*25-1:0] strip_gr_meter;
  wire  [NB0*25-1:0] bus_gr_meter;
  wire  [NM0*25-1:0] main_gr_meter;
  wire               sat_any, sat_sticky;
  logic              sat_clear           = 1'b0;

  mixer_console_engine #(
      .N_STRIPS(NS0), .N_BUSES(NB0), .N_MAIN(NM0), .N_MATRIX(NX0),
      .RAMP_SAMPLES(4), .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1)
  ) dut (
      .clk(clk), .rst(rst),
      .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
      .matrix_out(matrix_out), .matrix_valid(matrix_valid), .matrix_ready(matrix_ready),
      .bus_tap_out(bus_tap_out), .bus_tap_valid(bus_tap_valid),
      .main_tap_out(main_tap_out), .main_tap_valid(main_tap_valid),
      .strip_ins_send_data(strip_ins_send_data), .strip_ins_send_valid(strip_ins_send_valid),
      .strip_ins_ret_data(strip_ins_ret_data), .strip_ins_ret_valid(strip_ins_ret_valid),
      .bus_ins_send_data(bus_ins_send_data), .bus_ins_send_valid(bus_ins_send_valid),
      .bus_ins_ret_data(bus_ins_ret_data), .bus_ins_ret_valid(bus_ins_ret_valid),
      .main_ins_send_data(main_ins_send_data), .main_ins_send_valid(main_ins_send_valid),
      .main_ins_ret_data(main_ins_ret_data), .main_ins_ret_valid(main_ins_ret_valid),
      .mtx_ins_send_data(mtx_ins_send_data), .mtx_ins_send_valid(mtx_ins_send_valid),
      .mtx_ins_ret_data(mtx_ins_ret_data), .mtx_ins_ret_valid(mtx_ins_ret_valid),
      .pre_send({NS0{1'b0}}), .strip_delay({NS0{11'd0}}),
      .bypass_strip_eq(bypass_strip_eq), .bypass_strip_band(bypass_strip_band),
      .bypass_strip_comp(bypass_strip_comp), .bypass_strip_ins(bypass_strip_ins),
      .bypass_bus_eq(bypass_bus_eq), .bypass_bus_band(bypass_bus_band),
      .bypass_bus_comp(bypass_bus_comp), .bypass_bus_ins(bypass_bus_ins),
      .bypass_main_eq(bypass_main_eq), .bypass_main_band(bypass_main_band),
      .bypass_main_comp(bypass_main_comp), .bypass_main_ins(bypass_main_ins),
      .bypass_mtx_ins(bypass_mtx_ins),
      .hard_mute(hard_mute),
      .cfg_we(cfg_we), .cfg_commit(cfg_commit), .cfg_stage(cfg_stage), .cfg_block(cfg_block),
      .cfg_chan(cfg_chan), .cfg_band(cfg_band), .cfg_src(cfg_src), .cfg_addr(cfg_addr),
      .cfg_wdata(cfg_wdata), .cfg_ftype(cfg_ftype), .cfg_det(cfg_det),
      .ins_en(ins_en), .ins_tap_post(ins_tap_post), .ins_ext_rt(ins_ext_rt),
      .ins_dst_id(ins_dst_id), .ins_src_id(ins_src_id), .ins_bus_zd_mask(ins_bus_zd_mask),
      .ins_fault_clear(ins_fault_clear), .ins_cfg_ready(ins_cfg_ready),
      .ins_commit_ok(ins_commit_ok), .ins_fault_latched(ins_fault_latched),
      .ins_fault_reject_pulse(ins_fault_reject_pulse), .ins_fault_code(ins_fault_code),
      .ins_fault_chan(ins_fault_chan), .ins_reject_count(ins_reject_count),
      .any_fault_latched(any_fault_latched), .any_fault_reject_pulse(any_fault_reject_pulse),
      .strip_ins_act_en(), .strip_ins_act_tap_post(), .strip_ins_act_ext_rt(),
      .strip_ins_act_dst_id(), .strip_ins_act_src_id(),
      .bus_ins_act_en(), .bus_ins_act_tap_post(), .bus_ins_act_ext_rt(),
      .bus_ins_act_dst_id(), .bus_ins_act_src_id(),
      .main_ins_act_en(), .main_ins_act_tap_post(), .main_ins_act_ext_rt(),
      .main_ins_act_dst_id(), .main_ins_act_src_id(),
      .mtx_ins_act_en(), .mtx_ins_act_tap_post(), .mtx_ins_act_ext_rt(),
      .mtx_ins_act_dst_id(), .mtx_ins_act_src_id(),
      .xb_sb_sat(xb_sb_sat), .xb_bm_sat(xb_bm_sat), .xb_mm_sat(xb_mm_sat),
      .strip_gr_meter(strip_gr_meter), .bus_gr_meter(bus_gr_meter), .main_gr_meter(main_gr_meter),
      .sat_any(sat_any), .sat_sticky(sat_sticky), .sat_clear(sat_clear)
  );

  // ---- DUT1 (32 -> 32 -> 2 -> 8 production-scale smoke) ---------------------
  logic [NS1*DW-1:0] x1_in         = {(NS1*DW){1'b0}};
  logic              x1_valid      = 1'b0;
  wire               x1_ready;
  wire  [NX1*DW-1:0] mtx1_out;
  wire               mtx1_valid;
  logic              mtx1_ready    = 1'b1;
  logic              cfg1_we       = 1'b0;
  logic              cfg1_commit   = 1'b0;
  logic [1:0]        cfg1_stage    = 2'd0;
  logic [1:0]        cfg1_block    = 2'd0;
  logic [CFGW1-1:0]  cfg1_chan     = 5'd0;
  logic [SRCW1-1:0]  cfg1_src      = 5'd0;
  logic signed [COEFF_FRAC+1:0] cfg1_wdata = 35'sd0;
  wire  [3:0]        ins1_cfg_ready, ins1_commit_ok, ins1_fault_latched, ins1_fault_reject_pulse;
  wire  [7:0]        ins1_fault_code;
  wire  [4*CFGW1-1:0] ins1_fault_chan;
  wire  [63:0]       ins1_reject_count;
  wire               any1_fault_latched, any1_fault_reject_pulse;
  wire  [NB1-1:0]    xb1_sb_sat;
  wire  [NM1-1:0]    xb1_bm_sat;
  wire  [NX1-1:0]    xb1_mm_sat;
  wire  [NS1*25-1:0] strip1_gr_meter;
  wire  [NB1*25-1:0] bus1_gr_meter;
  wire  [NM1*25-1:0] main1_gr_meter;
  wire               sat1_any, sat1_sticky;

  mixer_console_engine #(
      .N_STRIPS(NS1), .N_BUSES(NB1), .N_MAIN(NM1), .N_MATRIX(NX1),
      .RAMP_SAMPLES(4), .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1)
  ) dut1 (
      .clk(clk), .rst(rst),
      .x_in(x1_in), .x_valid(x1_valid), .x_ready(x1_ready),
      .matrix_out(mtx1_out), .matrix_valid(mtx1_valid), .matrix_ready(mtx1_ready),
      .bus_tap_out(), .bus_tap_valid(), .main_tap_out(), .main_tap_valid(),
      .strip_ins_send_data(), .strip_ins_send_valid(),
      .strip_ins_ret_data({(NS1*DW){1'b0}}), .strip_ins_ret_valid({NS1{1'b0}}),
      .bus_ins_send_data(), .bus_ins_send_valid(),
      .bus_ins_ret_data({(NB1*DW){1'b0}}), .bus_ins_ret_valid({NB1{1'b0}}),
      .main_ins_send_data(), .main_ins_send_valid(),
      .main_ins_ret_data({(NM1*DW){1'b0}}), .main_ins_ret_valid({NM1{1'b0}}),
      .mtx_ins_send_data(), .mtx_ins_send_valid(),
      .mtx_ins_ret_data({(NX1*DW){1'b0}}), .mtx_ins_ret_valid({NX1{1'b0}}),
      .pre_send({NS1{1'b0}}), .strip_delay({NS1{11'd0}}),
      .bypass_strip_eq({NS1{1'b0}}), .bypass_strip_band({(NS1*5){1'b0}}),
      .bypass_strip_comp({NS1{1'b0}}), .bypass_strip_ins({NS1{1'b0}}),
      .bypass_bus_eq({NB1{1'b0}}), .bypass_bus_band({(NB1*5){1'b0}}),
      .bypass_bus_comp({NB1{1'b0}}), .bypass_bus_ins({NB1{1'b0}}),
      .bypass_main_eq({NM1{1'b0}}), .bypass_main_band({(NM1*5){1'b0}}),
      .bypass_main_comp({NM1{1'b0}}), .bypass_main_ins({NM1{1'b0}}),
      .bypass_mtx_ins({NX1{1'b0}}),
      .hard_mute(1'b0),
      .cfg_we(cfg1_we), .cfg_commit(cfg1_commit), .cfg_stage(cfg1_stage), .cfg_block(cfg1_block),
      .cfg_chan(cfg1_chan), .cfg_band(3'd0), .cfg_src(cfg1_src), .cfg_addr(3'd0),
      .cfg_wdata(cfg1_wdata), .cfg_ftype(3'd0), .cfg_det(1'b0),
      .ins_en(1'b0), .ins_tap_post(1'b0), .ins_ext_rt(1'b0),
      .ins_dst_id(8'd0), .ins_src_id(8'd0), .ins_bus_zd_mask({NS1{1'b0}}),
      .ins_fault_clear(4'b0000), .ins_cfg_ready(ins1_cfg_ready),
      .ins_commit_ok(ins1_commit_ok), .ins_fault_latched(ins1_fault_latched),
      .ins_fault_reject_pulse(ins1_fault_reject_pulse), .ins_fault_code(ins1_fault_code),
      .ins_fault_chan(ins1_fault_chan), .ins_reject_count(ins1_reject_count),
      .any_fault_latched(any1_fault_latched), .any_fault_reject_pulse(any1_fault_reject_pulse),
      .strip_ins_act_en(), .strip_ins_act_tap_post(), .strip_ins_act_ext_rt(),
      .strip_ins_act_dst_id(), .strip_ins_act_src_id(),
      .bus_ins_act_en(), .bus_ins_act_tap_post(), .bus_ins_act_ext_rt(),
      .bus_ins_act_dst_id(), .bus_ins_act_src_id(),
      .main_ins_act_en(), .main_ins_act_tap_post(), .main_ins_act_ext_rt(),
      .main_ins_act_dst_id(), .main_ins_act_src_id(),
      .mtx_ins_act_en(), .mtx_ins_act_tap_post(), .mtx_ins_act_ext_rt(),
      .mtx_ins_act_dst_id(), .mtx_ins_act_src_id(),
      .xb_sb_sat(xb1_sb_sat), .xb_bm_sat(xb1_bm_sat), .xb_mm_sat(xb1_mm_sat),
      .strip_gr_meter(strip1_gr_meter), .bus_gr_meter(bus1_gr_meter), .main_gr_meter(main1_gr_meter),
      .sat_any(sat1_any), .sat_sticky(sat1_sticky), .sat_clear(1'b0)
  );

  integer errors = 0;
  integer bus_cnt = 0, main_cnt = 0, mtx_cnt = 0, mtx1_cnt = 0;
  reg [NB0*DW-1:0] bus_cap  [0:63];
  reg [NM0*DW-1:0] main_cap [0:63];
  reg [NX0*DW-1:0] mtx_cap  [0:63];
  reg [NX0-1:0]    mtx_sat_cap [0:63];
  reg [NX1*DW-1:0] mtx1_cap [0:7];
  reg signed [24:0] bus0_gr_cap [0:63];
  reg [NS0*DW-1:0] strip_send_cap [0:63];
  reg [NB0*DW-1:0] bus_send_cap   [0:63];
  reg [NM0*DW-1:0] main_send_cap  [0:63];
  reg [NX0*DW-1:0] mtx_send_cap   [0:63];
  integer s_send_cnt = 0, b_send_cnt = 0, m_send_cnt = 0, x_send_cnt = 0;

  always @(posedge clk) begin
    if (rst) begin
      bus_cnt <= 0; main_cnt <= 0; mtx_cnt <= 0; mtx1_cnt <= 0;
      s_send_cnt <= 0; b_send_cnt <= 0; m_send_cnt <= 0; x_send_cnt <= 0;
    end else begin
      if (bus_tap_valid) begin
        bus_cap[bus_cnt]     <= bus_tap_out;
        bus0_gr_cap[bus_cnt] <= $signed(bus_gr_meter[24:0]);
        bus_cnt <= bus_cnt + 1;
      end
      if (main_tap_valid) begin
        main_cap[main_cnt] <= main_tap_out;
        main_cnt <= main_cnt + 1;
      end
      if (matrix_valid && matrix_ready) begin
        mtx_cap[mtx_cnt]     <= matrix_out;
        mtx_sat_cap[mtx_cnt] <= xb_mm_sat;
        mtx_cnt <= mtx_cnt + 1;
      end
      if (mtx1_valid && mtx1_ready) begin
        mtx1_cap[mtx1_cnt] <= mtx1_out;
        mtx1_cnt <= mtx1_cnt + 1;
      end
      if (strip_ins_send_valid[0]) begin
        strip_send_cap[s_send_cnt] <= strip_ins_send_data;
        s_send_cnt <= s_send_cnt + 1;
      end
      if (bus_ins_send_valid[1]) begin
        bus_send_cap[b_send_cnt] <= bus_ins_send_data;
        b_send_cnt <= b_send_cnt + 1;
      end
      if (main_ins_send_valid[0]) begin
        main_send_cap[m_send_cnt] <= main_ins_send_data;
        m_send_cnt <= m_send_cnt + 1;
      end
      if (mtx_ins_send_valid[2]) begin
        mtx_send_cap[x_send_cnt] <= mtx_ins_send_data;
        x_send_cnt <= x_send_cnt + 1;
      end

      if ((^{x_ready, matrix_valid, matrix_out, bus_tap_valid, main_tap_valid,
             ins_cfg_ready, ins_commit_ok, ins_fault_latched, ins_fault_reject_pulse,
             ins_fault_code, ins_reject_count, any_fault_latched, any_fault_reject_pulse,
             sat_any, sat_sticky, x1_ready, mtx1_valid, mtx1_out, any1_fault_latched}) === 1'bx) begin
        errors = errors + 1;
        if (errors <= 10) $display("FAIL: X/Z output detected @%0t", $time);
      end
    end
  end

  task automatic wr_route(
      input logic [1:0]       stg,
      input logic [CFGW0-1:0] dst,
      input logic [SRCW0-1:0] src,
      input logic [31:0]      gain
  );
    begin
      @(negedge clk);
      cfg_we    = 1'b1;
      cfg_stage = stg;
      cfg_block = BLK_ROUTE;
      cfg_chan  = dst;
      cfg_src   = src;
      cfg_wdata = {3'b000, gain};
      @(negedge clk);
      cfg_we    = 1'b0;
    end
  endtask

  task automatic commit_blk(
      input logic [1:0]       stg,
      input logic [1:0]       blk,
      input logic [CFGW0-1:0] ch
  );
    begin
      @(negedge clk);
      cfg_commit = 1'b1;
      cfg_stage  = stg;
      cfg_block  = blk;
      cfg_chan   = ch;
      @(negedge clk);
      cfg_commit = 1'b0;
    end
  endtask

  task automatic wr_comp_word(
      input logic [1:0]       stg,
      input logic [CFGW0-1:0] ch,
      input logic [2:0]       addr,
      input logic signed [31:0] wdata,
      input logic             det
  );
    begin
      @(negedge clk);
      cfg_we    = 1'b1;
      cfg_stage = stg;
      cfg_block = BLK_COMP;
      cfg_chan  = ch;
      cfg_addr  = addr;
      cfg_wdata = {{3{wdata[31]}}, wdata};
      cfg_det   = det;
      @(negedge clk);
      cfg_we    = 1'b0;
    end
  endtask

  task automatic wr_ins_commit(
      input logic [1:0]       stg,
      input logic [CFGW0-1:0] ch,
      input logic             en,
      input logic             tap_post,
      input logic             ext_rt,
      input logic [ID_W-1:0]  dst_id,
      input logic [ID_W-1:0]  src_id,
      input logic [NS0-1:0]   bzd,
      output logic            saw_ok,
      output logic            saw_rej,
      output logic [1:0]      fcode_out
  );
    integer guard;
    begin
      saw_ok    = 1'b0;
      saw_rej   = 1'b0;
      fcode_out = 2'd0;
      guard     = 0;
      while (ins_cfg_ready[stg] !== 1'b1 && guard < 64) begin
        @(posedge clk);
        guard = guard + 1;
      end
      @(negedge clk);
      cfg_stage       = stg;
      cfg_block       = BLK_INSERT;
      cfg_chan        = ch;
      ins_en          = en;
      ins_tap_post    = tap_post;
      ins_ext_rt      = ext_rt;
      ins_dst_id      = dst_id;
      ins_src_id      = src_id;
      ins_bus_zd_mask = bzd;
      cfg_commit      = 1'b1;
      @(posedge clk);
      @(negedge clk);
      cfg_commit = 1'b0;
      guard = 0;
      while (!saw_ok && !saw_rej && guard < 64) begin
        @(posedge clk); #1;
        if (ins_commit_ok[stg]) saw_ok = 1'b1;
        if (ins_fault_reject_pulse[stg]) begin
          saw_rej   = 1'b1;
          fcode_out = ins_fault_code[stg*2 +: 2];
        end
        guard = guard + 1;
      end
      if (!saw_ok && !saw_rej) begin
        errors = errors + 1;
        $display("FAIL: insert commit timeout stg=%0d ch=%0d @%0t", stg, ch, $time);
      end
    end
  endtask

  task automatic send_frame(input logic [NS0*DW-1:0] frm);
    integer guard;
    begin
      guard = 0;
      @(negedge clk);
      x_in    = frm;
      x_valid = 1'b1;
      #1;
      while (x_ready !== 1'b1 && guard < 500) begin
        @(negedge clk); #1;
        guard = guard + 1;
      end
      if (x_ready !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: DUT0 x_ready timeout @%0t", $time);
      end
      @(posedge clk);
      @(negedge clk);
      x_valid = 1'b0;
    end
  endtask

  task automatic wait_mtx(input integer target);
    integer guard;
    begin
      guard = 0;
      while (mtx_cnt < target && guard < 4000) begin
        @(posedge clk);
        guard = guard + 1;
      end
      if (mtx_cnt < target) begin
        errors = errors + 1;
        $display("FAIL: DUT0 matrix output timeout got=%0d exp=%0d @%0t", mtx_cnt, target, $time);
      end
    end
  endtask

  task automatic expect_s24(
      input logic signed [23:0] got,
      input logic signed [23:0] exp,
      input integer             tag
  );
    begin
      if (got !== exp) begin
        errors = errors + 1;
        $display("FAIL: tag=%0d got=%0d exp=%0d @%0t", tag, got, exp, $time);
      end
    end
  endtask

  task automatic wr_route1(
      input logic [1:0]       stg,
      input logic [CFGW1-1:0] dst,
      input logic [SRCW1-1:0] src,
      input logic [31:0]      gain
  );
    begin
      @(negedge clk);
      cfg1_we    = 1'b1;
      cfg1_stage = stg;
      cfg1_block = BLK_ROUTE;
      cfg1_chan  = dst;
      cfg1_src   = src;
      cfg1_wdata = {3'b000, gain};
      @(negedge clk);
      cfg1_we    = 1'b0;
    end
  endtask

  task automatic commit_route1(input logic [1:0] stg);
    begin
      @(negedge clk);
      cfg1_commit = 1'b1;
      cfg1_stage  = stg;
      cfg1_block  = BLK_ROUTE;
      @(negedge clk);
      cfg1_commit = 1'b0;
    end
  endtask

  reg [NS0*DW-1:0] frm_v;
  reg [NS1*DW-1:0] frm1_v;
  logic ok_f, rej_f;
  logic [1:0] fc_c;
  integer i, guard1, base_m, base_b, base_mn, pre_s_cnt, pre_b_cnt, pre_m_cnt, pre_x_cnt;
  logic signed [23:0] comp_y_active, comp_y_byp;

  initial begin
    // ---- 1. Reset with X stimulus ------------------------------------------
    repeat (3) @(posedge clk);
    #1;
    if (x_ready !== 1'b1 || matrix_valid !== 1'b0 || any_fault_latched !== 1'b0 ||
        x1_ready !== 1'b1 || mtx1_valid !== 1'b0 || any1_fault_latched !== 1'b0) begin
      errors = errors + 1;
      $display("FAIL: initial reset state mismatch @%0t", $time);
    end

    @(negedge clk);
    rst          = 1'b0;
    x_valid      = 1'b0;
    x_in         = {(NS0*DW){1'b0}};
    matrix_ready = 1'b1;
    hard_mute    = 1'b0;

    // ---- 2. Out-of-reset silent unity (crossbars muted) --------------------
    frm_v = '0;
    frm_v[0*DW +: DW] = 24'sd1000000;
    frm_v[1*DW +: DW] = 24'sd500000;
    frm_v[2*DW +: DW] = -24'sd400000;
    send_frame(frm_v);
    wait_mtx(1);
    if (mtx_cap[0] !== {(NX0*DW){1'b0}}) begin
      errors = errors + 1;
      $display("FAIL: muted reset matrix output non-zero: %0h", mtx_cap[0]);
    end

    // ---- 3. Multi-stage signal flow: Strip -> Bus -> Main LR -> Matrix -----
    // Strip->Bus: Bus0 = S0 + 0.5*S1, Bus1 = S2
    wr_route(STG_STRIP, 3'd0, 3'd0, UNITY);
    wr_route(STG_STRIP, 3'd0, 3'd1, HALF);
    wr_route(STG_STRIP, 3'd1, 3'd2, UNITY);
    commit_blk(STG_STRIP, BLK_ROUTE, 3'd0);

    // Bus->Main: MainL(0) = Bus0, MainR(1) = Bus1
    wr_route(STG_BUS, 3'd0, 3'd0, UNITY);
    wr_route(STG_BUS, 3'd1, 3'd1, UNITY);
    commit_blk(STG_BUS, BLK_ROUTE, 3'd0);

    // Main->Matrix: Mtx0=MainL, Mtx1=MainR, Mtx2=0.5*MainL+0.5*MainR, Mtx3=MainL+MainR
    wr_route(STG_MAIN, 3'd0, 3'd0, UNITY);
    wr_route(STG_MAIN, 3'd1, 3'd1, UNITY);
    wr_route(STG_MAIN, 3'd2, 3'd0, HALF);
    wr_route(STG_MAIN, 3'd2, 3'd1, HALF);
    wr_route(STG_MAIN, 3'd3, 3'd0, UNITY);
    wr_route(STG_MAIN, 3'd3, 3'd1, UNITY);
    commit_blk(STG_MAIN, BLK_ROUTE, 3'd0);

    base_b  = bus_cnt;
    base_mn = main_cnt;
    base_m  = mtx_cnt;

    frm_v = '0;
    frm_v[0*DW +: DW] = 24'sd1000000;
    frm_v[1*DW +: DW] = 24'sd400000;   // *0.5 = 200000 -> Bus0 = 1200000
    frm_v[2*DW +: DW] = -24'sd600000;  // -> Bus1 = -600000
    send_frame(frm_v);
    wait_mtx(base_m + 1);

    // Verify Bus, Main, and Matrix bit-exact sums
    expect_s24($signed(bus_cap[base_b][0*DW +: DW]),  24'sd1200000, 100);
    expect_s24($signed(bus_cap[base_b][1*DW +: DW]), -24'sd600000,  101);
    expect_s24($signed(main_cap[base_mn][0*DW +: DW]),  24'sd1200000, 102);
    expect_s24($signed(main_cap[base_mn][1*DW +: DW]), -24'sd600000,  103);
    expect_s24($signed(mtx_cap[base_m][0*DW +: DW]),  24'sd1200000, 104);
    expect_s24($signed(mtx_cap[base_m][1*DW +: DW]), -24'sd600000,  105);
    expect_s24($signed(mtx_cap[base_m][2*DW +: DW]),  24'sd300000,  106); // (1200k-600k)/2
    expect_s24($signed(mtx_cap[base_m][3*DW +: DW]),  24'sd600000,  107); // 1200k-600k

    // ---- 4. Per-Bus Compressor active dynamics + delay-matched bypass ------
    // T = -24 dB = -24 * 32768 = -786432 (Q9.15); W = 0 (hard knee)
    // slope = 0.75 (4:1) = 1610612736 (Q0.31); beta = 1-alpha_pole = 2^31-1 (instant attack/release)
    wr_comp_word(STG_BUS, 3'd0, 3'd0, -32'sd786432,    1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd1,  32'sd0,         1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd2,  32'sd1610612736, 1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd3,  32'sd0,         1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd4,  32'sd2147483647, 1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd5,  32'sd2147483647, 1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd6,  32'sd0,         1'b0);
    wr_comp_word(STG_BUS, 3'd0, 3'd7,  32'sd0,         1'b0);
    commit_blk(STG_BUS, BLK_COMP, 3'd0);

    // Drive strong signal on Strip0 -> Bus0 (~ -6 dBFS -> well above -24 dB)
    base_b = bus_cnt;
    base_m = mtx_cnt;
    frm_v = '0;
    frm_v[0*DW +: DW] = 24'sd4194304;
    send_frame(frm_v);
    wait_mtx(base_m + 1);
    comp_y_active = $signed(bus_cap[base_b][0*DW +: DW]);
    if (!(comp_y_active > 0 && comp_y_active < 24'sd4194304)) begin
      errors = errors + 1;
      $display("FAIL: Bus0 compressor did not reduce level (got=%0d)", comp_y_active);
    end
    if (!(bus0_gr_cap[base_b] > 25'sd0)) begin
      errors = errors + 1;
      $display("FAIL: Bus0 GR meter not positive (got=%0d)", bus0_gr_cap[base_b]);
    end

    // Bypass Bus0 comp live -> bit-exact unity, identical latency
    @(negedge clk);
    bypass_bus_comp[0] = 1'b1;
    base_b = bus_cnt;
    base_m = mtx_cnt;
    send_frame(frm_v);
    wait_mtx(base_m + 1);
    comp_y_byp = $signed(bus_cap[base_b][0*DW +: DW]);
    expect_s24(comp_y_byp, 24'sd4194304, 200);
    expect_s24($signed(mtx_cap[base_m][0*DW +: DW]), 24'sd4194304, 201);
    if (bus0_gr_cap[base_b] !== 25'sd0) begin
      errors = errors + 1;
      $display("FAIL: Bus0 GR meter non-zero during bypass (%0d)", bus0_gr_cap[base_b]);
    end
    @(negedge clk);
    bypass_bus_comp[0] = 1'b0;

    // ---- 5. Pre/Post-DSP Insert loops across Strip / Bus / Main / Matrix ---
    wr_ins_commit(STG_STRIP,  3'd0, 1'b1, 1'b0, 1'b0, 8'd10, 8'd20, 8'd0, ok_f, rej_f, fc_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: Strip0 pre-ins commit"); end
    wr_ins_commit(STG_BUS,    3'd1, 1'b1, 1'b1, 1'b0, 8'd11, 8'd21, 8'd0, ok_f, rej_f, fc_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: Bus1 post-ins commit"); end
    wr_ins_commit(STG_MAIN,   3'd0, 1'b1, 1'b0, 1'b0, 8'd12, 8'd22, 8'd0, ok_f, rej_f, fc_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: Main0 pre-ins commit"); end
    wr_ins_commit(STG_MATRIX, 3'd2, 1'b1, 1'b1, 1'b0, 8'd13, 8'd23, 8'd0, ok_f, rej_f, fc_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: Mtx2 post-ins commit"); end

    @(negedge clk);
    bypass_bus_comp[0]    = 1'b1; // keep Bus0 unity for exact marker checks
    strip_ins_ret_valid[0]= 1'b1;
    strip_ins_ret_data[0*DW +: DW] = 24'sd222222; // injected into Strip0 -> Bus0
    bus_ins_ret_valid[1]  = 1'b1;
    bus_ins_ret_data[1*DW +: DW]   = -24'sd333333; // injected into Bus1 -> MainR -> Mtx1
    main_ins_ret_valid[0] = 1'b1;
    main_ins_ret_data[0*DW +: DW]  = 24'sd777777; // overrides Main0 -> Mtx0 & Mtx3
    mtx_ins_ret_valid[2]  = 1'b1;
    mtx_ins_ret_data[2*DW +: DW]   = 24'sd555555; // overrides Mtx2

    pre_s_cnt = s_send_cnt;
    pre_b_cnt = b_send_cnt;
    pre_m_cnt = m_send_cnt;
    pre_x_cnt = x_send_cnt;
    base_b    = bus_cnt;
    base_mn   = main_cnt;
    base_m    = mtx_cnt;

    frm_v = '0;
    frm_v[0*DW +: DW] = 24'sd123456;  // seen on strip_ins_send_data[0]
    frm_v[2*DW +: DW] = -24'sd654321; // seen on bus_ins_send_data[1]
    send_frame(frm_v);
    wait_mtx(base_m + 1);

    expect_s24($signed(strip_send_cap[pre_s_cnt][0*DW +: DW]),  24'sd123456, 300);
    expect_s24($signed(bus_cap[base_b][0*DW +: DW]),            24'sd222222, 301);
    expect_s24($signed(bus_send_cap[pre_b_cnt][1*DW +: DW]),   -24'sd654321, 302);
    expect_s24($signed(main_send_cap[pre_m_cnt][0*DW +: DW]),   24'sd222222, 303);
    expect_s24($signed(main_cap[base_mn][0*DW +: DW]),          24'sd777777, 304);
    expect_s24($signed(main_cap[base_mn][1*DW +: DW]),         -24'sd333333, 305);
    expect_s24($signed(mtx_cap[base_m][0*DW +: DW]),            24'sd777777, 306);
    expect_s24($signed(mtx_cap[base_m][1*DW +: DW]),           -24'sd333333, 307);
    expect_s24($signed(mtx_send_cap[pre_x_cnt][2*DW +: DW]),    24'sd222222, 308); // (777777 - 333333)/2
    expect_s24($signed(mtx_cap[base_m][2*DW +: DW]),            24'sd555555, 309);

    // Live Direct-Thru bypass on Strip0 + Main0 + Mtx2 restores dry path (exact latency)
    @(negedge clk);
    bypass_strip_ins[0] = 1'b1;
    bypass_main_ins[0]  = 1'b1;
    bypass_mtx_ins[2]   = 1'b1;
    bypass_bus_ins[1]   = 1'b1;
    base_m = mtx_cnt;
    send_frame(frm_v);
    wait_mtx(base_m + 1);
    expect_s24($signed(mtx_cap[base_m][0*DW +: DW]),  24'sd123456, 310);
    expect_s24($signed(mtx_cap[base_m][1*DW +: DW]), -24'sd654321, 311);
    expect_s24($signed(mtx_cap[base_m][2*DW +: DW]), -24'sd265432, 312); // round((123456-654321)/2)

    // ---- 6. Hardware Feedback-Loop Guard rejection inside Console Engine ---
    // Strip 0 self-loop (dst=55, src=55)
    wr_ins_commit(STG_STRIP, 3'd0, 1'b1, 1'b0, 1'b0, 8'd55, 8'd55, 8'd0, ok_f, rej_f, fc_c);
    if (!rej_f || ok_f || fc_c !== 2'd1 || ins_fault_latched[0] !== 1'b1 ||
        any_fault_latched !== 1'b1 || ins_reject_count[15:0] !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: Strip0 self-loop guard mismatch @%0t", $time);
    end

    // Bus 2-hop zero-delay cycle: Bus0(61<-60) ok, Bus1(60<-61) REJECTED
    wr_ins_commit(STG_BUS, 3'd0, 1'b1, 1'b0, 1'b0, 8'd61, 8'd60, 8'd0, ok_f, rej_f, fc_c);
    if (!ok_f) begin errors = errors + 1; $display("FAIL: Bus0 setup for 2-hop cycle"); end
    wr_ins_commit(STG_BUS, 3'd1, 1'b1, 1'b1, 1'b0, 8'd60, 8'd61, 8'd0, ok_f, rej_f, fc_c);
    if (!rej_f || ok_f || fc_c !== 2'd2 || ins_fault_latched[1] !== 1'b1 ||
        ins_reject_count[31:16] !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: Bus 2-hop zero-delay cycle guard mismatch @%0t", $time);
    end

    // ---- 7. Overdrive sat_sticky, hard_mute, and backpressure --------------
    @(negedge clk);
    sat_clear = 1'b1;
    @(posedge clk); #1;
    sat_clear = 1'b0;
    base_m = mtx_cnt;
    frm_v = '0;
    frm_v[0*DW +: DW] = 24'sd6000000;
    frm_v[2*DW +: DW] = 24'sd6000000; // Mtx3 = MainL + MainR = 12M -> saturates at 8388607
    send_frame(frm_v);
    wait_mtx(base_m + 1);
    expect_s24($signed(mtx_cap[base_m][3*DW +: DW]), 24'sd8388607, 400);
    if (mtx_sat_cap[base_m][3] !== 1'b1 || sat_sticky !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: saturation flag/sticky missing (flag=%b sticky=%b)", mtx_sat_cap[base_m], sat_sticky);
    end

    // hard_mute zeroes matrix outputs
    @(negedge clk);
    hard_mute = 1'b1;
    base_m = mtx_cnt;
    send_frame(frm_v);
    wait_mtx(base_m + 1);
    if (mtx_cap[base_m] !== {(NX0*DW){1'b0}}) begin
      errors = errors + 1;
      $display("FAIL: hard_mute did not zero matrix_out (%0h)", mtx_cap[base_m]);
    end
    @(negedge clk);
    hard_mute = 1'b0;

    // Backpressure hold check
    @(negedge clk);
    matrix_ready = 1'b0;
    base_m = mtx_cnt;
    send_frame(frm_v);
    repeat (250) @(posedge clk);
    #1;
    if (matrix_valid !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: matrix_valid did not hold under backpressure");
    end
    @(negedge clk);
    matrix_ready = 1'b1;
    wait_mtx(base_m + 1);

    // ---- 8. Production-scale 32 -> 32 -> 2 -> 8 smoke test (DUT1) ----------
    // Route Strip 0 -> Bus 0, Strip 31 -> Bus 31, Bus 0 -> Main 0, Bus 31 -> Main 1,
    // Main 0 -> Matrix 0, Main 1 -> Matrix 7 (all exact unity)
    wr_route1(STG_STRIP, 5'd0,  5'd0,  UNITY);
    wr_route1(STG_STRIP, 5'd31, 5'd31, UNITY);
    commit_route1(STG_STRIP);
    wr_route1(STG_BUS, 5'd0, 5'd0,  UNITY);
    wr_route1(STG_BUS, 5'd1, 5'd31, UNITY);
    commit_route1(STG_BUS);
    wr_route1(STG_MAIN, 5'd0, 5'd0, UNITY);
    wr_route1(STG_MAIN, 5'd7, 5'd1, UNITY);
    commit_route1(STG_MAIN);

    frm1_v = '0;
    frm1_v[0*DW +: DW]  = 24'sd250000;
    frm1_v[31*DW +: DW] = -24'sd125000;
    @(negedge clk);
    x1_in    = frm1_v;
    x1_valid = 1'b1;
    @(posedge clk);
    @(negedge clk);
    x1_valid = 1'b0;

    guard1 = 0;
    while (mtx1_cnt < 1 && guard1 < 5000) begin
      @(posedge clk);
      guard1 = guard1 + 1;
    end
    if (mtx1_cnt < 1) begin
      errors = errors + 1;
      $display("FAIL: DUT1 (32->32->2->8) matrix timeout @%0t", $time);
    end else begin
      expect_s24($signed(mtx1_cap[0][0*DW +: DW]),  24'sd250000, 500);
      expect_s24($signed(mtx1_cap[0][7*DW +: DW]), -24'sd125000, 501);
      expect_s24($signed(mtx1_cap[0][3*DW +: DW]),  24'sd0,      502);
    end

    // ---- 9. Mid-stream synchronous reset recovery --------------------------
    @(negedge clk);
    rst = 1'b1;
    @(posedge clk); #1;
    if (any_fault_latched !== 1'b0 || sat_sticky !== 1'b0 || matrix_valid !== 1'b0 ||
        x_ready !== 1'b1 || mtx1_valid !== 1'b0 || x1_ready !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: mid-stream sync reset did not clear state");
    end
    @(negedge clk);
    rst = 1'b0;

    if (errors == 0) $display("TB_MIXER_CONSOLE_ENGINE: PASS (0 errors)");
    else             $display("TB_MIXER_CONSOLE_ENGINE: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #2000000;
    $display("TB_MIXER_CONSOLE_ENGINE: FAIL (timeout)");
    $finish;
  end

endmodule

`default_nettype wire
