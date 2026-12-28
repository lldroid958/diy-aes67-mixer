// -----------------------------------------------------------------------------
// mixer_console_engine — Parameterizable multi-stage FPGA mixing console engine:
//   N_STRIPS (Insert + 5-band EQ + Comp)
//     -> N_BUSES (Insert + 5-band EQ + Comp)
//     -> Main LR/Mono (Insert + 5-band EQ + Comp)
//     -> N_MATRIX (Insert tap router)
//
// Arch     : docs/01-architecture.md (32 strips, 32 buses, Main LR/Mono, 8
//            Matrix, Unified Insert Send/Return + Feedback-Loop Guard),
//            docs/11-fpga-dsp-architecture.md §1/§4.
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md.
//
// PURE STRUCTURAL INTEGRATION: instantiates the frozen modules VERBATIM
//   - biquad_cascade_5band.sv   (HPF + 4x PEQ, Q1.23, Q2.33 coeffs)
//   - compressor_core.sv        (peak/RMS log-domain comp, Q1.23, Q9.15 GR)
//   - tdm_crossbar_router.sv    (N_SRC x N_DST Q2.30 gain-word crossfade)
//   - insert_tap_router.sv      (Pre/Post-DSP Insert + Direct-Thru + loop guard)
// No edits to any frozen submodule or fpga/golden/. No rounding/saturation
// sites added outside the frozen submodules (symmetric -8388608 clamp on stage
// inputs matches m3a_pilot_top precedent).
//
// DEFAULT & PRODUCTION SIZES
//   Default (sim-friendly): N_STRIPS=8, N_BUSES=4, N_MAIN=2, N_MATRIX=4.
//   Production scale      : N_STRIPS=32, N_BUSES=32, N_MAIN=2 (or 3), N_MATRIX=8.
//
// DECLARED SAMPLE LATENCY (exact, constant across Active/Bypass & Pre/Post)
//   Strip stage  : insert_pre(1) + eq(1) + comp(1) + insert_post(1) = 4
//   Strip -> Bus : tdm_crossbar_router                              = 1
//   Bus stage    : insert_pre(1) + eq(1) + comp(1) + insert_post(1) = 4
//   Bus -> Main  : tdm_crossbar_router                              = 1
//   Main stage   : insert_pre(1) + eq(1) + comp(1) + insert_post(1) = 4
//   Main -> Mtx  : tdm_crossbar_router                              = 1
//   Matrix tap   : insert_pre(1) + insert_post(1)                   = 2
//   Total CONSOLE_LATENCY_SAMPLES = 17 accepted frames.
//   Each stage is decoupled by AXI-Stream valid/ready handshakes (full
//   backpressure from matrix_ready back to x_ready). Non-blocking monitor taps
//   expose bus_tap_out/valid and main_tap_out/valid entering the next crossbar.
//
// UNIFIED CONFIG / COMMIT BUS (cfg_stage[1:0], cfg_block[1:0])
//   cfg_stage: 0=STRIP, 1=BUS, 2=MAIN, 3=MATRIX
//   cfg_block: 0=EQ, 1=COMP, 2=ROUTE, 3=INSERT
//     EQ     (STG_STRIP/BUS/MAIN): shadow write/commit to biquad_cascade_5band
//            (cfg_chan, cfg_band 0..4, cfg_addr 0..7, cfg_wdata, cfg_ftype).
//     COMP   (STG_STRIP/BUS/MAIN): shadow write/commit to compressor_core
//            (cfg_chan, cfg_addr 0..7, cfg_wdata[31:0], cfg_det).
//     ROUTE  (STG_STRIP: S->B, STG_BUS: B->M, STG_MAIN: M->Mtx):
//            shadow write/commit to tdm_crossbar_router (cfg_chan=dst,
//            cfg_src=src, cfg_wdata[31:0]). First commit after reset = no-ramp
//            instant load; later commits ramp over RAMP_SAMPLES frames.
//     INSERT (all 4 stages): guarded commit to insert_tap_router (cfg_chan,
//            ins_en, ins_tap_post, ins_ext_rt, ins_dst_id, ins_src_id,
//            ins_bus_zd_mask). Rejected loops preserve prior active state and
//            raise ins_fault_latched[stage] / any_fault_latched.
//   Out-of-range cfg_chan/cfg_src/cfg_band are safely ignored (no aliasing).
//
// Reset: synchronous active-high, fanned to every submodule and local register.
//   Out of reset, EQ and COMP are bit-exact unity, all crossbars are muted
//   (all-zero), and all inserts are disabled (Direct-Thru, zero faults).
//   No initial blocks, no #delays, no vendor primitives, no `return` in functions.
//   Synthesis resource/timing numbers: PENDING_MEASUREMENT (AGENTS.md §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module mixer_console_engine #(
    parameter int unsigned N_STRIPS            = 8,
    parameter int unsigned N_BUSES             = 4,
    parameter int unsigned N_MAIN              = 2,
    parameter int unsigned N_MATRIX            = 4,
    parameter int unsigned FS_HZ               = 48000,
    parameter int          COEFF_FRAC          = 33,
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,
    parameter int unsigned SEQ_CYCLES_PER_MAC  = 1,
    parameter int unsigned RAMP_SAMPLES        = 96,
    parameter int unsigned INS_ID_W            = 8,
    parameter bit          ALLOW_EXT_SELF_ID   = 1'b0,
    parameter bit SEND_TAP_ENABLE = 1'b0,
    parameter bit STRIP_DELAY_ENABLE = 0,
    // Derived widths (do not override)
    parameter int unsigned MAX_SB  = (N_STRIPS > N_BUSES)  ? N_STRIPS : N_BUSES,
    parameter int unsigned MAX_SM  = (MAX_SB   > N_MAIN)   ? MAX_SB   : N_MAIN,
    parameter int unsigned MAX_CH  = (MAX_SM   > N_MATRIX) ? MAX_SM   : N_MATRIX,
    parameter int unsigned CFGW    = (MAX_CH   > 1) ? $clog2(MAX_CH) : 1,
    parameter int unsigned SRCW    = (MAX_SB   > 1) ? $clog2(MAX_SB) : 1
) (
    input  wire logic                         clk,
    input  wire logic                         rst,

    input wire [N_STRIPS-1:0] pre_send,
    input wire [11*N_STRIPS-1:0] strip_delay,
    // Console input frame stream: N_STRIPS x Q1.23 (strip 0 = LSBs)
    input  wire logic [N_STRIPS*24-1:0]       x_in,
    input  wire logic                         x_valid,
    output wire logic                         x_ready,

    // Console Matrix output frame stream: N_MATRIX x Q1.23 (latency = 17 frames)
    output wire logic [N_MATRIX*24-1:0]       matrix_out,
    output wire logic                         matrix_valid,
    input  wire logic                         matrix_ready,

    // Non-blocking monitoring taps (fire pulse into next crossbar)
    output wire logic [N_BUSES*24-1:0]        bus_tap_out,
    output wire logic                         bus_tap_valid,
    output wire logic [N_MAIN*24-1:0]         main_tap_out,
    output wire logic                         main_tap_valid,

    // Per-stage Insert Send taps & Return feeds
    output wire logic [N_STRIPS*24-1:0]       strip_ins_send_data,
    output wire logic [N_STRIPS-1:0]          strip_ins_send_valid,
    input  wire logic [N_STRIPS*24-1:0]       strip_ins_ret_data,
    input  wire logic [N_STRIPS-1:0]          strip_ins_ret_valid,

    output wire logic [N_BUSES*24-1:0]        bus_ins_send_data,
    output wire logic [N_BUSES-1:0]           bus_ins_send_valid,
    input  wire logic [N_BUSES*24-1:0]        bus_ins_ret_data,
    input  wire logic [N_BUSES-1:0]           bus_ins_ret_valid,

    output wire logic [N_MAIN*24-1:0]         main_ins_send_data,
    output wire logic [N_MAIN-1:0]            main_ins_send_valid,
    input  wire logic [N_MAIN*24-1:0]         main_ins_ret_data,
    input  wire logic [N_MAIN-1:0]            main_ins_ret_valid,

    output wire logic [N_MATRIX*24-1:0]       mtx_ins_send_data,
    output wire logic [N_MATRIX-1:0]          mtx_ins_send_valid,
    input  wire logic [N_MATRIX*24-1:0]       mtx_ins_ret_data,
    input  wire logic [N_MATRIX-1:0]          mtx_ins_ret_valid,

    // Delay-matched bypass controls (per stage / channel)
    input  wire logic [N_STRIPS-1:0]          bypass_strip_eq,
    input  wire logic [N_STRIPS*5-1:0]        bypass_strip_band,
    input  wire logic [N_STRIPS-1:0]          bypass_strip_comp,
    input  wire logic [N_STRIPS-1:0]          bypass_strip_ins,

    input  wire logic [N_BUSES-1:0]           bypass_bus_eq,
    input  wire logic [N_BUSES*5-1:0]         bypass_bus_band,
    input  wire logic [N_BUSES-1:0]           bypass_bus_comp,
    input  wire logic [N_BUSES-1:0]           bypass_bus_ins,

    input  wire logic [N_MAIN-1:0]            bypass_main_eq,
    input  wire logic [N_MAIN*5-1:0]          bypass_main_band,
    input  wire logic [N_MAIN-1:0]            bypass_main_comp,
    input  wire logic [N_MAIN-1:0]            bypass_main_ins,

    input  wire logic [N_MATRIX-1:0]          bypass_mtx_ins,

    // Emergency mute (forwarded to all three crossbars)
    input  wire logic                         hard_mute,

    // Unified config / commit bus
    input  wire logic                         cfg_we,
    input  wire logic                         cfg_commit,
    input  wire logic [1:0]                   cfg_stage,   // 0:STRIP 1:BUS 2:MAIN 3:MATRIX
    input  wire logic [1:0]                   cfg_block,   // 0:EQ 1:COMP 2:ROUTE 3:INSERT
    input  wire logic [CFGW-1:0]              cfg_chan,    // channel or crossbar dst
    input  wire logic [2:0]                   cfg_band,    // EQ band 0..4
    input  wire logic [SRCW-1:0]              cfg_src,     // crossbar src
    input  wire logic [2:0]                   cfg_addr,    // EQ/COMP word 0..7
    input  wire logic signed [COEFF_FRAC+1:0] cfg_wdata,   // Q2.COEFF_FRAC / 32b lower
    input  wire logic [2:0]                   cfg_ftype,   // EQ filter type
    input  wire logic                         cfg_det,     // COMP detector 0:peak 1:rms

    // Insert patch parameters (used when cfg_block == 2'd3 && cfg_commit == 1)
    input  wire logic                         ins_en,
    input  wire logic                         ins_tap_post,
    input  wire logic                         ins_ext_rt,
    input  wire logic [INS_ID_W-1:0]          ins_dst_id,
    input  wire logic [INS_ID_W-1:0]          ins_src_id,
    input  wire logic [MAX_CH-1:0]            ins_bus_zd_mask,

    // Insert guard status & fault control (per stage index 0..3)
    input  wire logic [3:0]                   ins_fault_clear,
    output wire logic [3:0]                   ins_cfg_ready,
    output wire logic [3:0]                   ins_commit_ok,
    output wire logic [3:0]                   ins_fault_latched,
    output wire logic [3:0]                   ins_fault_reject_pulse,
    output wire logic [7:0]                   ins_fault_code,
    output wire logic [4*CFGW-1:0]            ins_fault_chan,
    output wire logic [63:0]                  ins_reject_count,
    output wire logic                         any_fault_latched,
    output wire logic                         any_fault_reject_pulse,

    // Active Insert configuration readback (all 5 insert_tap_router act_*_o ports)
    output wire logic [N_STRIPS-1:0]          strip_ins_act_en,
    output wire logic [N_STRIPS-1:0]          strip_ins_act_tap_post,
    output wire logic [N_STRIPS-1:0]          strip_ins_act_ext_rt,
    output wire logic [N_STRIPS*INS_ID_W-1:0] strip_ins_act_dst_id,
    output wire logic [N_STRIPS*INS_ID_W-1:0] strip_ins_act_src_id,

    output wire logic [N_BUSES-1:0]           bus_ins_act_en,
    output wire logic [N_BUSES-1:0]           bus_ins_act_tap_post,
    output wire logic [N_BUSES-1:0]           bus_ins_act_ext_rt,
    output wire logic [N_BUSES*INS_ID_W-1:0]  bus_ins_act_dst_id,
    output wire logic [N_BUSES*INS_ID_W-1:0]  bus_ins_act_src_id,

    output wire logic [N_MAIN-1:0]            main_ins_act_en,
    output wire logic [N_MAIN-1:0]            main_ins_act_tap_post,
    output wire logic [N_MAIN-1:0]            main_ins_act_ext_rt,
    output wire logic [N_MAIN*INS_ID_W-1:0]   main_ins_act_dst_id,
    output wire logic [N_MAIN*INS_ID_W-1:0]   main_ins_act_src_id,

    output wire logic [N_MATRIX-1:0]          mtx_ins_act_en,
    output wire logic [N_MATRIX-1:0]          mtx_ins_act_tap_post,
    output wire logic [N_MATRIX-1:0]          mtx_ins_act_ext_rt,
    output wire logic [N_MATRIX*INS_ID_W-1:0] mtx_ins_act_dst_id,
    output wire logic [N_MATRIX*INS_ID_W-1:0] mtx_ins_act_src_id,

    // Saturation & GR diagnostics
    output wire logic [N_BUSES-1:0]           xb_sb_sat,
    output wire logic [N_MAIN-1:0]            xb_bm_sat,
    output wire logic [N_MATRIX-1:0]          xb_mm_sat,
    output wire logic [N_STRIPS*25-1:0]       strip_gr_meter,
    output wire logic [N_BUSES*25-1:0]        bus_gr_meter,
    output wire logic [N_MAIN*25-1:0]         main_gr_meter,
    output wire logic                         sat_any,
    output logic                              sat_sticky,
    input  wire logic                         sat_clear
);

  // ---- elaboration guards ----------------------------------------------------
  if (N_STRIPS < 1 || N_BUSES < 1 || N_MAIN < 1 || N_MATRIX < 1 || INS_ID_W < 1) begin : g_bad_params
    mixer_console_engine_invalid_parameters u_bad();
  end

  localparam int DW = 24;
  localparam int GW = 25;
  localparam int NB = 5;
  localparam int CONSOLE_LATENCY_SAMPLES = 17;

  localparam logic [1:0] STG_STRIP  = 2'd0;
  localparam logic [1:0] STG_BUS    = 2'd1;
  localparam logic [1:0] STG_MAIN   = 2'd2;
  localparam logic [1:0] STG_MATRIX = 2'd3;

  localparam logic [1:0] BLK_EQ     = 2'd0;
  localparam logic [1:0] BLK_COMP   = 2'd1;
  localparam logic [1:0] BLK_ROUTE  = 2'd2;
  localparam logic [1:0] BLK_INSERT = 2'd3;

  localparam int STRIPW = (N_STRIPS > 1) ? $clog2(N_STRIPS) : 1;
  localparam int BUSW   = (N_BUSES  > 1) ? $clog2(N_BUSES)  : 1;
  localparam int MAINW  = (N_MAIN   > 1) ? $clog2(N_MAIN)   : 1;
  localparam int MTXW   = (N_MATRIX > 1) ? $clog2(N_MATRIX) : 1;

  // ===========================================================================
  // STAGE 1: CHANNEL STRIPS (Insert -> EQ -> Comp -> Insert)
  // ===========================================================================
  wire logic [N_STRIPS*DW-1:0] s_dsp_in, s_out;
  wire logic                   s_dsp_valid, s_dsp_ready;
  wire logic                   s_post_valid, s_post_ready;
  wire logic                   s_out_valid, s_out_ready;
  wire logic [N_STRIPS*DW-1:0] s_post_data;
  wire logic [STRIPW-1:0]      s_ins_fchan;

  logic signed [DW-1:0] s_eq_y   [0:N_STRIPS-1];
  logic                 s_eq_yv  [0:N_STRIPS-1];
  logic                 s_eq_xr  [0:N_STRIPS-1];
  logic                 s_eq_sat [0:N_STRIPS-1];
  logic signed [DW-1:0] s_cp_y   [0:N_STRIPS-1];
  logic                 s_cp_yv  [0:N_STRIPS-1];
  logic                 s_cp_xr  [0:N_STRIPS-1];
  logic                 s_cp_sat [0:N_STRIPS-1];
  logic signed [GW-1:0] s_cp_gr  [0:N_STRIPS-1];

  logic s_all_eq_xr, s_all_cp_yv;
  always_comb begin
    s_all_eq_xr = 1'b1;
    s_all_cp_yv = 1'b1;
    for (int c = 0; c < N_STRIPS; c = c + 1) begin
      s_all_eq_xr = s_all_eq_xr & s_eq_xr[c];
      s_all_cp_yv = s_all_cp_yv & s_cp_yv[c];
    end
  end
  // Keep one pre-DSP copy until its processed frame enters the post
  // router. A second register follows that router through output stalls.
  logic pre_busy;
  logic [N_STRIPS*DW-1:0] pre_data, pre_out;
  logic [N_STRIPS-1:0] pre_mask, pre_out_mask;
  wire [N_STRIPS*DW-1:0] send_data;
  wire post_take = s_post_valid && s_post_ready;
  assign s_dsp_ready = s_all_eq_xr && (!SEND_TAP_ENABLE || !pre_busy || post_take);
  wire strip_accept;
  wire strip_sat;
  wire logic s_dsp_fire = s_dsp_valid & s_dsp_ready;

  // Pack strip comp outputs and meters
  logic [N_STRIPS*DW-1:0] s_cp_pack;
  logic [N_STRIPS-1:0]    s_sat_vec;
  logic [N_STRIPS*GW-1:0] s_gr_pack;
  logic [N_STRIPS-1:0]    s_eq_sat_d;
  always_ff @(posedge clk) begin
    if (rst) s_eq_sat_d <= '0;
    else begin
      for (int c = 0; c < N_STRIPS; c = c + 1)
        if (s_eq_yv[c] & s_cp_xr[c]) s_eq_sat_d[c] <= s_eq_sat[c];
    end
  end
  always_comb begin
    s_cp_pack = '0;
    s_sat_vec = '0;
    s_gr_pack = '0;
    for (int c = 0; c < N_STRIPS; c = c + 1) begin
      s_cp_pack[c*DW +: DW] = s_cp_y[c];
      s_sat_vec[c]          = s_eq_sat_d[c] | s_cp_sat[c];
      s_gr_pack[c*GW +: GW] = s_cp_gr[c];
    end
  end
  if (STRIP_DELAY_ENABLE) begin : g_strip_delay
    // Reserve the single output slot from acceptance through delivery.
    logic occupied, held;
    wire done;
    wire [N_STRIPS-1:0] in_clip, out_clip;
    assign strip_accept = !occupied;
    wire take = s_all_cp_yv && strip_accept;
    assign s_post_valid = done || held;
    assign strip_sat = (take && (|s_sat_vec)) || (done && (|in_clip || |out_clip));
    always_ff @(posedge clk) begin
      if (rst) begin
        occupied <= 0;
        held <= 0;
      end else begin
        if (take) occupied <= 1;
        if (done) held <= 1;
        if (s_post_valid && s_post_ready) begin
          held <= 0;
          occupied <= 0;
        end
      end
    end
    pdc_delay_and_ping #(.N_CH(N_STRIPS), .MAX_DELAY(1024)) u_align (
        .clk(clk), .rst(rst), .sample_en(take),
        .audio_in(s_cp_pack), .audio_out(s_post_data), .out_valid(done),
        .in_sat_flag(in_clip), .sat_flag(out_clip),
        .pdc_bus_en(1'b0), .pdc_ch_en({N_STRIPS{1'b0}}), .pdc_cap(11'd0),
        .l_internal({N_STRIPS{11'd0}}), .insert_lat_use_ext({N_STRIPS{1'b0}}),
        .ext_insert_latency({N_STRIPS{11'd0}}), .d_manual(strip_delay),
        .ping_start({N_STRIPS{1'b0}}), .ping_abort({N_STRIPS{1'b0}}),
        .ping_thresh(24'd0), .insert_return_in({N_STRIPS{24'd0}})
    );
  end else begin : g_no_strip_delay
    assign s_post_data = s_cp_pack;
    assign s_post_valid = s_all_cp_yv;
    assign strip_accept = s_post_ready;
    assign strip_sat = s_post_valid & (|s_sat_vec);
  end
  assign strip_gr_meter            = s_gr_pack;
  assign ins_fault_chan[0 +: CFGW] = {{(CFGW-STRIPW){1'b0}}, s_ins_fchan};

  wire logic s_ins_commit = cfg_commit & (cfg_stage == STG_STRIP)
                          & (cfg_block == BLK_INSERT) & (int'(cfg_chan) < N_STRIPS);

  always_ff @(posedge clk) begin
    if (rst) begin
      pre_busy <= 0;
      pre_mask <= '0;
      pre_out_mask <= '0;
      pre_data <= '0;
      pre_out <= '0;
    end else if (SEND_TAP_ENABLE) begin
      if (post_take) begin
        pre_out <= pre_data;
        pre_out_mask <= pre_mask;
        pre_busy <= 0;
      end
      if (s_dsp_fire) begin
        pre_busy <= 1;
        pre_mask <= pre_send;
        pre_data <= s_dsp_in;
      end
    end
  end
  for (genvar i=0; i<N_STRIPS; i++) begin : g_send
    assign send_data[i*DW +: DW] = SEND_TAP_ENABLE && pre_out_mask[i]
        ? pre_out[i*DW +: DW] : s_out[i*DW +: DW];
  end

  insert_tap_router #(
      .N_CH(N_STRIPS), .DW(DW), .ID_W(INS_ID_W),
      .ALLOW_EXT_SELF_ID(ALLOW_EXT_SELF_ID)
  ) u_strip_insert (
      .clk(clk), .rst(rst),
      .pre_in(x_in), .pre_valid(x_valid), .pre_ready(x_ready),
      .dsp_out(s_dsp_in), .dsp_valid(s_dsp_valid), .dsp_ready(s_dsp_ready),
      .post_in(s_post_data), .post_valid(s_post_valid), .post_ready(s_post_ready),
      .y_out(s_out), .y_valid(s_out_valid), .y_ready(s_out_ready),
      .insert_send_data(strip_ins_send_data), .insert_send_valid(strip_ins_send_valid),
      .insert_ret_data(strip_ins_ret_data), .insert_ret_valid(strip_ins_ret_valid),
      .bypass(bypass_strip_ins),
      .cfg_commit(s_ins_commit), .cfg_ready(ins_cfg_ready[0]),
      .cfg_chan(cfg_chan[STRIPW-1:0]),
      .cfg_insert_en(ins_en), .cfg_tap_post(ins_tap_post), .cfg_ext_rt(ins_ext_rt),
      .cfg_dst_id(ins_dst_id), .cfg_src_id(ins_src_id),
      .cfg_bus_zd_mask(ins_bus_zd_mask[N_STRIPS-1:0]),
      .fault_clear(ins_fault_clear[0]),
      .fault_latched(ins_fault_latched[0]),
      .fault_reject_pulse(ins_fault_reject_pulse[0]),
      .fault_code(ins_fault_code[1:0]),
      .fault_chan(s_ins_fchan),
      .reject_count(ins_reject_count[15:0]),
      .commit_ok_pulse(ins_commit_ok[0]),
      .act_en_o(strip_ins_act_en), .act_tap_post_o(strip_ins_act_tap_post),
      .act_ext_rt_o(strip_ins_act_ext_rt),
      .act_dst_id_o(strip_ins_act_dst_id), .act_src_id_o(strip_ins_act_src_id)
  );

  for (genvar c = 0; c < N_STRIPS; c = c + 1) begin : g_strip_dsp
    localparam logic [CFGW-1:0] CID = CFGW'(c);
    wire logic eq_we     = cfg_we     & (cfg_stage == STG_STRIP) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic eq_commit = cfg_commit & (cfg_stage == STG_STRIP) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic cp_we     = cfg_we     & (cfg_stage == STG_STRIP) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);
    wire logic cp_commit = cfg_commit & (cfg_stage == STG_STRIP) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);

    wire logic signed [DW-1:0] x_raw = $signed(s_dsp_in[c*DW +: DW]);
    wire logic signed [DW-1:0] x_cl  = (x_raw == 24'sh800000) ? 24'sh800001 : x_raw;

    biquad_cascade_5band #(
        .FS_HZ(FS_HZ), .COEFF_FRAC(COEFF_FRAC), .NUM_CHANNELS(1),
        .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND)
    ) u_eq (
        .clk(clk), .rst(rst),
        .x_in(x_cl), .x_chan(1'b0), .x_valid(s_dsp_fire), .x_ready(s_eq_xr[c]),
        .y_out(s_eq_y[c]), .y_chan(), .y_valid(s_eq_yv[c]), .y_ready(s_cp_xr[c]),
        .sat_flag(s_eq_sat[c]), .sat_sticky(), .sat_clear(1'b0),
        .bypass(bypass_strip_eq[c]), .band_bypass(bypass_strip_band[c*NB +: NB]),
        .coef_we(eq_we), .coef_chan(1'b0), .coef_band(cfg_band), .coef_addr(cfg_addr),
        .coef_wdata(cfg_wdata), .coef_ftype(cfg_ftype), .coef_commit(eq_commit)
    );

    compressor_core #(.FS_HZ(FS_HZ)) u_comp (
        .clk(clk), .rst(rst),
        .x_in(s_eq_y[c]), .x_valid(s_eq_yv[c]), .x_ready(s_cp_xr[c]),
        .y_out(s_cp_y[c]), .y_valid(s_cp_yv[c]), .y_ready(strip_accept & s_all_cp_yv),
        .sat_flag(s_cp_sat[c]), .gr_meter(s_cp_gr[c]),
        .bypass(bypass_strip_comp[c]),
        .param_we(cp_we), .param_addr(cfg_addr), .param_wdata($signed(cfg_wdata[31:0])),
        .param_det(cfg_det), .param_commit(cp_commit)
    );
  end

  // ===========================================================================
  // STAGE 2: STRIP -> BUS CROSSBAR
  // ===========================================================================
  wire logic [N_BUSES*DW-1:0] b_pre_in;
  wire logic                  b_pre_valid, b_pre_ready;

  wire logic xb_sb_we     = cfg_we     & (cfg_stage == STG_STRIP) & (cfg_block == BLK_ROUTE)
                          & (int'(cfg_chan) < N_BUSES) & (int'(cfg_src) < N_STRIPS);
  wire logic xb_sb_commit = cfg_commit & (cfg_stage == STG_STRIP) & (cfg_block == BLK_ROUTE);

  tdm_crossbar_router #(
      .N_SRC(N_STRIPS), .N_DST(N_BUSES), .RAMP_SAMPLES(RAMP_SAMPLES),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .FS_HZ(FS_HZ)
  ) u_xb_strip_to_bus (
      .clk(clk), .rst(rst),
      .x_in(send_data), .x_valid(s_out_valid), .x_ready(s_out_ready),
      .y_out(b_pre_in), .sat_flag(xb_sb_sat), .y_valid(b_pre_valid), .y_ready(b_pre_ready),
      .hard_mute(hard_mute),
      .route_we(xb_sb_we), .route_dst(cfg_chan[BUSW-1:0]),
      .route_src(cfg_src[STRIPW-1:0]), .route_wdata(cfg_wdata[31:0]),
      .route_commit(xb_sb_commit)
  );

  // ===========================================================================
  // STAGE 3: MIX BUSES (Insert -> EQ -> Comp -> Insert)
  // ===========================================================================
  wire logic [N_BUSES*DW-1:0] b_dsp_in, b_out;
  wire logic                  b_dsp_valid, b_dsp_ready;
  wire logic                  b_post_valid, b_post_ready;
  wire logic                  b_out_valid, b_out_ready;
  wire logic [N_BUSES*DW-1:0] b_post_data;
  wire logic [BUSW-1:0]       b_ins_fchan;

  logic signed [DW-1:0] b_eq_y   [0:N_BUSES-1];
  logic                 b_eq_yv  [0:N_BUSES-1];
  logic                 b_eq_xr  [0:N_BUSES-1];
  logic                 b_eq_sat [0:N_BUSES-1];
  logic signed [DW-1:0] b_cp_y   [0:N_BUSES-1];
  logic                 b_cp_yv  [0:N_BUSES-1];
  logic                 b_cp_xr  [0:N_BUSES-1];
  logic                 b_cp_sat [0:N_BUSES-1];
  logic signed [GW-1:0] b_cp_gr  [0:N_BUSES-1];

  logic b_all_eq_xr, b_all_cp_yv;
  always_comb begin
    b_all_eq_xr = 1'b1;
    b_all_cp_yv = 1'b1;
    for (int c = 0; c < N_BUSES; c = c + 1) begin
      b_all_eq_xr = b_all_eq_xr & b_eq_xr[c];
      b_all_cp_yv = b_all_cp_yv & b_cp_yv[c];
    end
  end
  assign b_dsp_ready  = b_all_eq_xr;
  assign b_post_valid = b_all_cp_yv;
  wire logic b_dsp_fire = b_dsp_valid & b_dsp_ready;

  logic [N_BUSES*DW-1:0] b_cp_pack;
  logic [N_BUSES-1:0]    b_sat_vec;
  logic [N_BUSES*GW-1:0] b_gr_pack;
  logic [N_BUSES-1:0]     b_eq_sat_d;
  always_ff @(posedge clk) begin
    if (rst) b_eq_sat_d <= '0;
    else begin
      for (int c = 0; c < N_BUSES; c = c + 1)
        if (b_eq_yv[c] & b_cp_xr[c]) b_eq_sat_d[c] <= b_eq_sat[c];
    end
  end
  always_comb begin
    b_cp_pack = '0;
    b_sat_vec = '0;
    b_gr_pack = '0;
    for (int c = 0; c < N_BUSES; c = c + 1) begin
      b_cp_pack[c*DW +: DW] = b_cp_y[c];
      b_sat_vec[c]          = b_eq_sat_d[c] | b_cp_sat[c];
      b_gr_pack[c*GW +: GW] = b_cp_gr[c];
    end
  end
  assign b_post_data                  = b_cp_pack;
  assign bus_gr_meter                 = b_gr_pack;
  assign bus_tap_out                  = b_out;
  assign bus_tap_valid                = b_out_valid & b_out_ready;
  assign ins_fault_chan[CFGW +: CFGW] = {{(CFGW-BUSW){1'b0}}, b_ins_fchan};

  wire logic b_ins_commit = cfg_commit & (cfg_stage == STG_BUS)
                          & (cfg_block == BLK_INSERT) & (int'(cfg_chan) < N_BUSES);

  insert_tap_router #(
      .N_CH(N_BUSES), .DW(DW), .ID_W(INS_ID_W),
      .ALLOW_EXT_SELF_ID(ALLOW_EXT_SELF_ID)
  ) u_bus_insert (
      .clk(clk), .rst(rst),
      .pre_in(b_pre_in), .pre_valid(b_pre_valid), .pre_ready(b_pre_ready),
      .dsp_out(b_dsp_in), .dsp_valid(b_dsp_valid), .dsp_ready(b_dsp_ready),
      .post_in(b_post_data), .post_valid(b_post_valid), .post_ready(b_post_ready),
      .y_out(b_out), .y_valid(b_out_valid), .y_ready(b_out_ready),
      .insert_send_data(bus_ins_send_data), .insert_send_valid(bus_ins_send_valid),
      .insert_ret_data(bus_ins_ret_data), .insert_ret_valid(bus_ins_ret_valid),
      .bypass(bypass_bus_ins),
      .cfg_commit(b_ins_commit), .cfg_ready(ins_cfg_ready[1]),
      .cfg_chan(cfg_chan[BUSW-1:0]),
      .cfg_insert_en(ins_en), .cfg_tap_post(ins_tap_post), .cfg_ext_rt(ins_ext_rt),
      .cfg_dst_id(ins_dst_id), .cfg_src_id(ins_src_id),
      .cfg_bus_zd_mask(ins_bus_zd_mask[N_BUSES-1:0]),
      .fault_clear(ins_fault_clear[1]),
      .fault_latched(ins_fault_latched[1]),
      .fault_reject_pulse(ins_fault_reject_pulse[1]),
      .fault_code(ins_fault_code[3:2]),
      .fault_chan(b_ins_fchan),
      .reject_count(ins_reject_count[31:16]),
      .commit_ok_pulse(ins_commit_ok[1]),
      .act_en_o(bus_ins_act_en), .act_tap_post_o(bus_ins_act_tap_post),
      .act_ext_rt_o(bus_ins_act_ext_rt),
      .act_dst_id_o(bus_ins_act_dst_id), .act_src_id_o(bus_ins_act_src_id)
  );

  for (genvar c = 0; c < N_BUSES; c = c + 1) begin : g_bus_dsp
    localparam logic [CFGW-1:0] CID = CFGW'(c);
    wire logic eq_we     = cfg_we     & (cfg_stage == STG_BUS) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic eq_commit = cfg_commit & (cfg_stage == STG_BUS) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic cp_we     = cfg_we     & (cfg_stage == STG_BUS) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);
    wire logic cp_commit = cfg_commit & (cfg_stage == STG_BUS) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);

    wire logic signed [DW-1:0] x_raw = $signed(b_dsp_in[c*DW +: DW]);
    wire logic signed [DW-1:0] x_cl  = (x_raw == 24'sh800000) ? 24'sh800001 : x_raw;

    biquad_cascade_5band #(
        .FS_HZ(FS_HZ), .COEFF_FRAC(COEFF_FRAC), .NUM_CHANNELS(1),
        .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND)
    ) u_eq (
        .clk(clk), .rst(rst),
        .x_in(x_cl), .x_chan(1'b0), .x_valid(b_dsp_fire), .x_ready(b_eq_xr[c]),
        .y_out(b_eq_y[c]), .y_chan(), .y_valid(b_eq_yv[c]), .y_ready(b_cp_xr[c]),
        .sat_flag(b_eq_sat[c]), .sat_sticky(), .sat_clear(1'b0),
        .bypass(bypass_bus_eq[c]), .band_bypass(bypass_bus_band[c*NB +: NB]),
        .coef_we(eq_we), .coef_chan(1'b0), .coef_band(cfg_band), .coef_addr(cfg_addr),
        .coef_wdata(cfg_wdata), .coef_ftype(cfg_ftype), .coef_commit(eq_commit)
    );

    compressor_core #(.FS_HZ(FS_HZ)) u_comp (
        .clk(clk), .rst(rst),
        .x_in(b_eq_y[c]), .x_valid(b_eq_yv[c]), .x_ready(b_cp_xr[c]),
        .y_out(b_cp_y[c]), .y_valid(b_cp_yv[c]), .y_ready(b_post_ready & b_all_cp_yv),
        .sat_flag(b_cp_sat[c]), .gr_meter(b_cp_gr[c]),
        .bypass(bypass_bus_comp[c]),
        .param_we(cp_we), .param_addr(cfg_addr), .param_wdata($signed(cfg_wdata[31:0])),
        .param_det(cfg_det), .param_commit(cp_commit)
    );
  end

  // ===========================================================================
  // STAGE 4: BUS -> MAIN LR/MONO CROSSBAR
  // ===========================================================================
  wire logic [N_MAIN*DW-1:0] m_pre_in;
  wire logic                 m_pre_valid, m_pre_ready;

  wire logic xb_bm_we     = cfg_we     & (cfg_stage == STG_BUS) & (cfg_block == BLK_ROUTE)
                          & (int'(cfg_chan) < N_MAIN) & (int'(cfg_src) < N_BUSES);
  wire logic xb_bm_commit = cfg_commit & (cfg_stage == STG_BUS) & (cfg_block == BLK_ROUTE);

  tdm_crossbar_router #(
      .N_SRC(N_BUSES), .N_DST(N_MAIN), .RAMP_SAMPLES(RAMP_SAMPLES),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .FS_HZ(FS_HZ)
  ) u_xb_bus_to_main (
      .clk(clk), .rst(rst),
      .x_in(b_out), .x_valid(b_out_valid), .x_ready(b_out_ready),
      .y_out(m_pre_in), .sat_flag(xb_bm_sat), .y_valid(m_pre_valid), .y_ready(m_pre_ready),
      .hard_mute(hard_mute),
      .route_we(xb_bm_we), .route_dst(cfg_chan[MAINW-1:0]),
      .route_src(cfg_src[BUSW-1:0]), .route_wdata(cfg_wdata[31:0]),
      .route_commit(xb_bm_commit)
  );

  // ===========================================================================
  // STAGE 5: MAIN LR/MONO (Insert -> EQ -> Comp -> Insert)
  // ===========================================================================
  wire logic [N_MAIN*DW-1:0] m_dsp_in, m_out;
  wire logic                 m_dsp_valid, m_dsp_ready;
  wire logic                 m_post_valid, m_post_ready;
  wire logic                 m_out_valid, m_out_ready;
  wire logic [N_MAIN*DW-1:0] m_post_data;
  wire logic [MAINW-1:0]     m_ins_fchan;

  logic signed [DW-1:0] m_eq_y   [0:N_MAIN-1];
  logic                 m_eq_yv  [0:N_MAIN-1];
  logic                 m_eq_xr  [0:N_MAIN-1];
  logic                 m_eq_sat [0:N_MAIN-1];
  logic signed [DW-1:0] m_cp_y   [0:N_MAIN-1];
  logic                 m_cp_yv  [0:N_MAIN-1];
  logic                 m_cp_xr  [0:N_MAIN-1];
  logic                 m_cp_sat [0:N_MAIN-1];
  logic signed [GW-1:0] m_cp_gr  [0:N_MAIN-1];

  logic m_all_eq_xr, m_all_cp_yv;
  always_comb begin
    m_all_eq_xr = 1'b1;
    m_all_cp_yv = 1'b1;
    for (int c = 0; c < N_MAIN; c = c + 1) begin
      m_all_eq_xr = m_all_eq_xr & m_eq_xr[c];
      m_all_cp_yv = m_all_cp_yv & m_cp_yv[c];
    end
  end
  assign m_dsp_ready  = m_all_eq_xr;
  assign m_post_valid = m_all_cp_yv;
  wire logic m_dsp_fire = m_dsp_valid & m_dsp_ready;

  logic [N_MAIN*DW-1:0] m_cp_pack;
  logic [N_MAIN-1:0]    m_sat_vec;
  logic [N_MAIN*GW-1:0] m_gr_pack;
  logic [N_MAIN-1:0]      m_eq_sat_d;
  always_ff @(posedge clk) begin
    if (rst) m_eq_sat_d <= '0;
    else begin
      for (int c = 0; c < N_MAIN; c = c + 1)
        if (m_eq_yv[c] & m_cp_xr[c]) m_eq_sat_d[c] <= m_eq_sat[c];
    end
  end
  always_comb begin
    m_cp_pack = '0;
    m_sat_vec = '0;
    m_gr_pack = '0;
    for (int c = 0; c < N_MAIN; c = c + 1) begin
      m_cp_pack[c*DW +: DW] = m_cp_y[c];
      m_sat_vec[c]          = m_eq_sat_d[c] | m_cp_sat[c];
      m_gr_pack[c*GW +: GW] = m_cp_gr[c];
    end
  end
  assign m_post_data                    = m_cp_pack;
  assign main_gr_meter                  = m_gr_pack;
  assign main_tap_out                   = m_out;
  assign main_tap_valid                 = m_out_valid & m_out_ready;
  assign ins_fault_chan[2*CFGW +: CFGW] = {{(CFGW-MAINW){1'b0}}, m_ins_fchan};

  wire logic m_ins_commit = cfg_commit & (cfg_stage == STG_MAIN)
                          & (cfg_block == BLK_INSERT) & (int'(cfg_chan) < N_MAIN);

  insert_tap_router #(
      .N_CH(N_MAIN), .DW(DW), .ID_W(INS_ID_W),
      .ALLOW_EXT_SELF_ID(ALLOW_EXT_SELF_ID)
  ) u_main_insert (
      .clk(clk), .rst(rst),
      .pre_in(m_pre_in), .pre_valid(m_pre_valid), .pre_ready(m_pre_ready),
      .dsp_out(m_dsp_in), .dsp_valid(m_dsp_valid), .dsp_ready(m_dsp_ready),
      .post_in(m_post_data), .post_valid(m_post_valid), .post_ready(m_post_ready),
      .y_out(m_out), .y_valid(m_out_valid), .y_ready(m_out_ready),
      .insert_send_data(main_ins_send_data), .insert_send_valid(main_ins_send_valid),
      .insert_ret_data(main_ins_ret_data), .insert_ret_valid(main_ins_ret_valid),
      .bypass(bypass_main_ins),
      .cfg_commit(m_ins_commit), .cfg_ready(ins_cfg_ready[2]),
      .cfg_chan(cfg_chan[MAINW-1:0]),
      .cfg_insert_en(ins_en), .cfg_tap_post(ins_tap_post), .cfg_ext_rt(ins_ext_rt),
      .cfg_dst_id(ins_dst_id), .cfg_src_id(ins_src_id),
      .cfg_bus_zd_mask(ins_bus_zd_mask[N_MAIN-1:0]),
      .fault_clear(ins_fault_clear[2]),
      .fault_latched(ins_fault_latched[2]),
      .fault_reject_pulse(ins_fault_reject_pulse[2]),
      .fault_code(ins_fault_code[5:4]),
      .fault_chan(m_ins_fchan),
      .reject_count(ins_reject_count[47:32]),
      .commit_ok_pulse(ins_commit_ok[2]),
      .act_en_o(main_ins_act_en), .act_tap_post_o(main_ins_act_tap_post),
      .act_ext_rt_o(main_ins_act_ext_rt),
      .act_dst_id_o(main_ins_act_dst_id), .act_src_id_o(main_ins_act_src_id)
  );

  for (genvar c = 0; c < N_MAIN; c = c + 1) begin : g_main_dsp
    localparam logic [CFGW-1:0] CID = CFGW'(c);
    wire logic eq_we     = cfg_we     & (cfg_stage == STG_MAIN) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic eq_commit = cfg_commit & (cfg_stage == STG_MAIN) & (cfg_block == BLK_EQ)
                         & (cfg_chan == CID) & (cfg_band < 3'(NB));
    wire logic cp_we     = cfg_we     & (cfg_stage == STG_MAIN) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);
    wire logic cp_commit = cfg_commit & (cfg_stage == STG_MAIN) & (cfg_block == BLK_COMP)
                         & (cfg_chan == CID);

    wire logic signed [DW-1:0] x_raw = $signed(m_dsp_in[c*DW +: DW]);
    wire logic signed [DW-1:0] x_cl  = (x_raw == 24'sh800000) ? 24'sh800001 : x_raw;

    biquad_cascade_5band #(
        .FS_HZ(FS_HZ), .COEFF_FRAC(COEFF_FRAC), .NUM_CHANNELS(1),
        .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND)
    ) u_eq (
        .clk(clk), .rst(rst),
        .x_in(x_cl), .x_chan(1'b0), .x_valid(m_dsp_fire), .x_ready(m_eq_xr[c]),
        .y_out(m_eq_y[c]), .y_chan(), .y_valid(m_eq_yv[c]), .y_ready(m_cp_xr[c]),
        .sat_flag(m_eq_sat[c]), .sat_sticky(), .sat_clear(1'b0),
        .bypass(bypass_main_eq[c]), .band_bypass(bypass_main_band[c*NB +: NB]),
        .coef_we(eq_we), .coef_chan(1'b0), .coef_band(cfg_band), .coef_addr(cfg_addr),
        .coef_wdata(cfg_wdata), .coef_ftype(cfg_ftype), .coef_commit(eq_commit)
    );

    compressor_core #(.FS_HZ(FS_HZ)) u_comp (
        .clk(clk), .rst(rst),
        .x_in(m_eq_y[c]), .x_valid(m_eq_yv[c]), .x_ready(m_cp_xr[c]),
        .y_out(m_cp_y[c]), .y_valid(m_cp_yv[c]), .y_ready(m_post_ready & m_all_cp_yv),
        .sat_flag(m_cp_sat[c]), .gr_meter(m_cp_gr[c]),
        .bypass(bypass_main_comp[c]),
        .param_we(cp_we), .param_addr(cfg_addr), .param_wdata($signed(cfg_wdata[31:0])),
        .param_det(cfg_det), .param_commit(cp_commit)
    );
  end

  // ===========================================================================
  // STAGE 6: MAIN -> MATRIX CROSSBAR
  // ===========================================================================
  wire logic [N_MATRIX*DW-1:0] mtx_pre_in;
  wire logic                   mtx_pre_valid, mtx_pre_ready;

  wire logic xb_mm_we     = cfg_we     & (cfg_stage == STG_MAIN) & (cfg_block == BLK_ROUTE)
                          & (int'(cfg_chan) < N_MATRIX) & (int'(cfg_src) < N_MAIN);
  wire logic xb_mm_commit = cfg_commit & (cfg_stage == STG_MAIN) & (cfg_block == BLK_ROUTE);

  tdm_crossbar_router #(
      .N_SRC(N_MAIN), .N_DST(N_MATRIX), .RAMP_SAMPLES(RAMP_SAMPLES),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .FS_HZ(FS_HZ)
  ) u_xb_to_matrix (
      .clk(clk), .rst(rst),
      .x_in(m_out), .x_valid(m_out_valid), .x_ready(m_out_ready),
      .y_out(mtx_pre_in), .sat_flag(xb_mm_sat), .y_valid(mtx_pre_valid), .y_ready(mtx_pre_ready),
      .hard_mute(hard_mute),
      .route_we(xb_mm_we), .route_dst(cfg_chan[MTXW-1:0]),
      .route_src(cfg_src[MAINW-1:0]), .route_wdata(cfg_wdata[31:0]),
      .route_commit(xb_mm_commit)
  );

  // ===========================================================================
  // STAGE 7: MATRIX INSERT TAP ROUTER (pre -> post straight-through; 2 beats)
  // ===========================================================================
  wire logic [N_MATRIX*DW-1:0] mtx_mid_data;
  wire logic                   mtx_mid_valid, mtx_mid_ready;
  wire logic [MTXW-1:0]        mtx_ins_fchan;

  wire logic mtx_ins_commit = cfg_commit & (cfg_stage == STG_MATRIX)
                            & (cfg_block == BLK_INSERT) & (int'(cfg_chan) < N_MATRIX);

  insert_tap_router #(
      .N_CH(N_MATRIX), .DW(DW), .ID_W(INS_ID_W),
      .ALLOW_EXT_SELF_ID(ALLOW_EXT_SELF_ID)
  ) u_matrix_insert (
      .clk(clk), .rst(rst),
      .pre_in(mtx_pre_in), .pre_valid(mtx_pre_valid), .pre_ready(mtx_pre_ready),
      .dsp_out(mtx_mid_data), .dsp_valid(mtx_mid_valid), .dsp_ready(mtx_mid_ready),
      .post_in(mtx_mid_data), .post_valid(mtx_mid_valid), .post_ready(mtx_mid_ready),
      .y_out(matrix_out), .y_valid(matrix_valid), .y_ready(matrix_ready),
      .insert_send_data(mtx_ins_send_data), .insert_send_valid(mtx_ins_send_valid),
      .insert_ret_data(mtx_ins_ret_data), .insert_ret_valid(mtx_ins_ret_valid),
      .bypass(bypass_mtx_ins),
      .cfg_commit(mtx_ins_commit), .cfg_ready(ins_cfg_ready[3]),
      .cfg_chan(cfg_chan[MTXW-1:0]),
      .cfg_insert_en(ins_en), .cfg_tap_post(ins_tap_post), .cfg_ext_rt(ins_ext_rt),
      .cfg_dst_id(ins_dst_id), .cfg_src_id(ins_src_id),
      .cfg_bus_zd_mask(ins_bus_zd_mask[N_MATRIX-1:0]),
      .fault_clear(ins_fault_clear[3]),
      .fault_latched(ins_fault_latched[3]),
      .fault_reject_pulse(ins_fault_reject_pulse[3]),
      .fault_code(ins_fault_code[7:6]),
      .fault_chan(mtx_ins_fchan),
      .reject_count(ins_reject_count[63:48]),
      .commit_ok_pulse(ins_commit_ok[3]),
      .act_en_o(mtx_ins_act_en), .act_tap_post_o(mtx_ins_act_tap_post),
      .act_ext_rt_o(mtx_ins_act_ext_rt),
      .act_dst_id_o(mtx_ins_act_dst_id), .act_src_id_o(mtx_ins_act_src_id)
  );

  assign ins_fault_chan[3*CFGW +: CFGW] = {{(CFGW-MTXW){1'b0}}, mtx_ins_fchan};

  // ===========================================================================
  // AGGREGATE FAULT & SATURATION TELEMETRY
  // ===========================================================================
  assign any_fault_latched      = |ins_fault_latched;
  assign any_fault_reject_pulse = |ins_fault_reject_pulse;

  assign sat_any = (b_pre_valid & (|xb_sb_sat))
                 | (m_pre_valid & (|xb_bm_sat))
                 | (mtx_pre_valid & (|xb_mm_sat))
                 | strip_sat
                 | (b_post_valid & (|b_sat_vec))
                 | (m_post_valid & (|m_sat_vec));

  always_ff @(posedge clk) begin
    if (rst)            sat_sticky <= 1'b0;
    else if (sat_clear) sat_sticky <= 1'b0;
    else if (sat_any)   sat_sticky <= 1'b1;
  end

endmodule

`default_nettype wire
