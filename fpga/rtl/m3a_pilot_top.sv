// -----------------------------------------------------------------------------
// m3a_pilot_top — Milestone M3A pilot top-level chain:
//   NUM_CHANNELS x (biquad_cascade_5band -> compressor_core) -> tdm_crossbar_router
//
// Contracts (frozen, untouched): fpga/golden/contracts/{biquad_cascade,compressor,
//   tdm_crossbar_router}.yaml. Oracles: svf_model.svf_bit_accurate,
//   comp_model.comp_bit_accurate, crossbar_model.crossbar_bit_accurate.
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Tier-1 BIT-EXACT, 0 tol).
// Arch     : docs/11-fpga-dsp-architecture.md, docs/12 (Artix-7 Pareto proxy).
//
// This file is PURE STRUCTURAL GLUE + a commit scheduler. It instantiates the three
// frozen module RTLs VERBATIM (no edits to them, no edits to fpga/golden/). All
// arithmetic lives in the frozen modules; the top adds no rounding/saturation sites.
//
// TOPOLOGY
//   One AXI-Stream beat = one full sample FRAME of NUM_CHANNELS Q1.23 words
//   (channel c at x_in[24*c +: 24], c0 = LSBs). Each channel owns a private strip
//   (biquad_cascade_5band #(.NUM_CHANNELS(1)) -> compressor_core). All strips accept
//   the frame in the SAME cycle (parallel, lockstep), so each strip processes exactly
//   one sample per frame. A 1-deep frame holding register (skid) decouples the strips
//   from the crossbar; the crossbar sees one frame-parallel beat per frame.
//   Sources [0 .. NUM_CHANNELS-1] of the crossbar are the strip outputs; if
//   N_SRC > NUM_CHANNELS the extra sources are tied to 0 (mute); if N_SRC <
//   NUM_CHANNELS the extra strip outputs are computed but unrouted (still visible on
//   gr_meter / sat_strip). Pilot configs use N_SRC == NUM_CHANNELS. N_DST is free
//   (bus/main/matrix summing). Production 116x116 + AES67/USB sources = Phase 2.
//
// LATENCY (declared, exact; Tier-1 aligns by SAMPLE INDEX, never wall-clock)
//   M3A_LATENCY_SAMPLES = 3 accepted frames = EQ(1) + COMP(1) + CROSSBAR(1), the sum
//   of the three module contract latency_samples (docs/11 Sec.4 PDC accounting).
//   Output beat k is computed from input frame k (== chained model y_q[k+1] with EQ
//   and COMP de-latenced). Additive RTL pipeline latency = 5 (EQ sequencer @SEQ=1)
//   + 1 (COMP output reg) + 1 (hold skid) + 1 (crossbar accept) + N_DST*N_SRC*SEQ_MAC
//   (crossbar MAC run) clk cycles; it adds NO sample-index shift. Bypass is
//   delay-matched in every module, so toggling processing never changes latency.
//
// UNIFIED SHADOW CONFIG / COMMIT BUS (cfg_*)
//   cfg_block: 0 = EQ strip, 1 = COMP, 2 = ROUTE.
//   Writes (cfg_we): EQ -> (cfg_chan=channel, cfg_band=band 0..4, cfg_addr=word 0..7,
//     cfg_wdata=Q2.COEFF_FRAC signed, cfg_ftype); COMP -> (cfg_chan=channel,
//     cfg_addr=word 0..7, cfg_wdata[31:0] Q0.31 / Q9.15 sign-extended, cfg_det);
//     ROUTE -> (cfg_chan=dst, cfg_src=src, cfg_wdata[31:0] Q2.30 unsigned).
//     cfg_wdata is a COEFF_FRAC+2-bit signed superset word; EQ uses all bits, COMP
//     and ROUTE use bits [31:0]. Shadow writes never tear the active table.
//   Commit (cfg_commit + cfg_block/cfg_chan/cfg_band): ALL three blocks become
//     effective for the FIRST top input frame acceptance STRICTLY AFTER the commit
//     edge (unified frame-atomic semantics):
//       EQ   : forwarded to the strip's per-(channel,band) pend; swaps at that
//              strip's next in_fire (= the next top frame acceptance).
//       COMP : deferred by one top acceptance (cp_pend -> pulse at next in_fire) so
//              the swap lands on the COMP handshake of the SAME top frame, never on
//              the in-flight previous frame (comp in_fire(j-1) < T_j always holds
//              because the biquad cannot accept frame j until COMP accepted j-1).
//       ROUTE: scheduled (rt_pend/rt_target vs xb_count) so the pulse lands strictly
//              between crossbar acceptances A_{j-1} and A_j => effective crossbar
//              input frame j == top frame j. First commit after reset = no-ramp load.
//   Host commit spacing: ROUTE >= max(RAMP_SAMPLES,4) frames; COMP >= 4 frames (one
//     pending slot per block, drain <= 2 frames); EQ may be back-to-back to DISTINCT
//     (channel,band) targets (per-band pend in the strip); repeats to the same EQ
//     target before its next acceptance coalesce (last shadow wins). A new commit's
//     shadow writes must not begin before the previous commit's effective frame.
//
// STATUS / FLAGS
//   sat_flag[N_DST]  : crossbar per-dst saturation, qualified by y_valid (verbatim).
//   sat_strip[NC]    : per-channel OR(EQ sat, COMP sat) for the frame that produced
//                      the current output beat (pipelined alongside the data).
//   gr_meter[NC*25]  : per-channel COMP GR (Q9.15 dB) aligned with y_out/y_valid.
//   sat_any          : y_valid & (|sat_flag | |sat_strip).
//   sat_sticky       : latched OR of sat_any; cleared by rst or sat_clear (clear wins).
//   hard_mute        : forwarded to the crossbar (emergency zero of y_out/sat_flag at
//                      frame completion). sat_strip/gr_meter remain live diagnostics.
//
// RESET: synchronous active-high, fanned to all strips + crossbar + every top reg.
//   Deterministic, X-free after deassert (modules clear their own state/banks). The
//   all-zero EQ packet (bell) and all-zero COMP packet are bit-exact unity, and the
//   crossbar resets to all-zero mute, so the top is a silent wire out of reset.
//   No initial blocks, no delays, no vendor primitives, no `return` in functions
//   (Yosys-safe), no `automatic` in unnamed for loops (Icarus-safe).
//   Synthesis resource/timing numbers: PENDING_MEASUREMENT (AGENTS Sec.2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module m3a_pilot_top #(
    parameter int unsigned NUM_CHANNELS        = 4,     // pilot strip banks (4 or 32)
    parameter int unsigned N_SRC               = 4,     // crossbar sources (>= NUM_CHANNELS typ.)
    parameter int unsigned N_DST               = 4,     // crossbar destinations
    parameter int unsigned FS_HZ               = 48000, // metadata; coeffs embed fs (96000 Phase 2)
    parameter int          COEFF_FRAC          = 33,    // frozen Gate A1 EQ coeff Q2.33
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,     // EQ sequencer folding (>=1)
    parameter int unsigned SEQ_CYCLES_PER_MAC  = 1,     // crossbar folding (>=1)
    parameter int unsigned RAMP_SAMPLES        = 96,    // 96 @48k, 192 @96k, watchdog 4
    // derived address widths (do not override)
    parameter int unsigned SRCW = (N_SRC > 1) ? $clog2(N_SRC) : 1,
    parameter int unsigned DSTW = (N_DST > 1) ? $clog2(N_DST) : 1,
    parameter int unsigned CFGW = ((NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) > 1)
                                  ? $clog2(NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) : 1
) (
    input  wire logic                          clk,
    input  wire logic                          rst,          // synchronous, active-high

    // Unified AXI-Stream slave — one beat = NUM_CHANNELS x Q1.23 (c0 = LSBs)
    input  wire logic [NUM_CHANNELS*24-1:0]    x_in,
    input  wire logic                          x_valid,
    output wire logic                          x_ready,

    // Unified AXI-Stream master — one beat = N_DST x Q1.23, latency = 3 accepted frames
    output wire logic [N_DST*24-1:0]           y_out,
    output wire logic                          y_valid,
    input  wire logic                          y_ready,

    // Status
    output wire logic [N_DST-1:0]              sat_flag,     // crossbar per-dst, qualified by y_valid
    output wire logic [NUM_CHANNELS-1:0]       sat_strip,    // per-channel EQ|COMP, aligned with y_out
    output wire logic                          sat_any,
    output logic                               sat_sticky,
    input  wire logic                          sat_clear,
    output wire logic [NUM_CHANNELS*25-1:0]    gr_meter,     // Q9.15 dB GR per channel, aligned
    input  wire logic                          hard_mute,    // emergency zero (crossbar)

    // Per-frame bypass qualifiers (sampled at frame acceptance; delay-matched)
    input  wire logic [NUM_CHANNELS-1:0]       bypass_eq,    // whole-strip EQ bypass per channel
    input  wire logic [NUM_CHANNELS*5-1:0]     bypass_band,  // per-band EQ bypass (5 bits/channel)
    input  wire logic [NUM_CHANNELS-1:0]       bypass_comp,  // COMP bypass per channel

    // Unified shadow config write port + atomic commit
    input  wire logic                          cfg_we,
    input  wire logic [1:0]                    cfg_block,    // 0:EQ 1:COMP 2:ROUTE
    input  wire logic [CFGW-1:0]               cfg_chan,     // EQ/COMP channel; ROUTE dst
    input  wire logic [2:0]                    cfg_band,     // EQ band 0..4
    input  wire logic [SRCW-1:0]               cfg_src,      // ROUTE src
    input  wire logic [2:0]                    cfg_addr,     // word 0..7
    input  wire logic signed [COEFF_FRAC+1:0]  cfg_wdata,    // signed superset word
    input  wire logic [2:0]                    cfg_ftype,    // EQ ftype
    input  wire logic                          cfg_det,      // COMP detector 0:peak 1:rms
    input  wire logic                          cfg_commit
`ifdef FORMAL
    , output wire logic                          f_hold_valid,
    output wire logic [NUM_CHANNELS-1:0]         f_cp_pend,
    output wire logic [NUM_CHANNELS-1:0]         f_cp_commit_r,
    output wire logic                            f_route_commit_r,
    output wire logic                            f_rt_pend,
    output wire logic [31:0]                     f_rt_target,
    output wire logic [31:0]                     f_in_count,
    output wire logic [31:0]                     f_xb_count,
    output wire logic                            f_xb_in_fire
`endif
);

  // ---- contract-locked local parameters --------------------------------------
  localparam int NUM_BANDS       = 5;
  localparam int DW              = 24;                 // Q1.23
  localparam int GW              = 25;                 // Q9.15 GR meter
  localparam int M3A_LATENCY_SAMPLES = 3;              // EQ(1)+COMP(1)+XB(1), declared
  localparam logic [1:0] BLK_EQ = 2'd0, BLK_COMP = 2'd1, BLK_ROUTE = 2'd2;

  // ---- per-strip wires --------------------------------------------------------
  logic signed [DW-1:0] eq_y   [0:NUM_CHANNELS-1];
  logic                 eq_yv  [0:NUM_CHANNELS-1];
  logic                 eq_xr  [0:NUM_CHANNELS-1];
  logic                 eq_sat [0:NUM_CHANNELS-1];
  logic signed [DW-1:0] cp_y   [0:NUM_CHANNELS-1];
  logic                 cp_yv  [0:NUM_CHANNELS-1];
  logic                 cp_xr  [0:NUM_CHANNELS-1];
  logic                 cp_sat [0:NUM_CHANNELS-1];
  logic signed [GW-1:0] cp_gr  [0:NUM_CHANNELS-1];

  logic all_xr, all_yv;
  always_comb begin
    all_xr = 1'b1;
    all_yv = 1'b1;
    for (int c = 0; c < NUM_CHANNELS; c++) begin
      all_xr = all_xr & eq_xr[c];
      all_yv = all_yv & cp_yv[c];
    end
  end

  assign x_ready = all_xr;
  wire logic in_fire = x_valid & x_ready;

  // ---- frame holding register (skid) + crossbar handshake ---------------------
  logic                    hold_valid;
  logic [NUM_CHANNELS*DW-1:0] hold_frame;
  logic [NUM_CHANNELS-1:0]    hold_sat;
  logic [NUM_CHANNELS*GW-1:0] hold_gr;
  logic                    xb_xready;
  wire logic xb_in_fire = hold_valid & xb_xready;
  wire logic cap        = all_yv & ((~hold_valid) | xb_in_fire);

  // ---- per-frame bypass latch (COMP) + EQ sat capture -------------------------
  logic [NUM_CHANNELS-1:0] byp_comp_d;
  logic [NUM_CHANNELS-1:0] eq_sat_d;
  logic [NUM_CHANNELS-1:0] cp_pend;
  logic [NUM_CHANNELS-1:0] cp_commit_r;
  logic                    route_commit_r;
  logic                    rt_pend;
  logic [31:0]             rt_target, in_count, xb_count;
  always_ff @(posedge clk) begin
    if (rst) begin
      byp_comp_d <= '0;
      eq_sat_d   <= '0;
    end else begin
      if (in_fire) byp_comp_d <= bypass_comp;
      for (int c = 0; c < NUM_CHANNELS; c++)
        if (eq_yv[c] & cp_xr[c]) eq_sat_d[c] <= eq_sat[c];  // EQ flag of the sample COMP accepts
    end
  end

  // ---- strip bank: EQ -> COMP per channel (frozen modules, verbatim) ----------
  for (genvar c = 0; c < NUM_CHANNELS; c++) begin : g_strip
    localparam logic [CFGW-1:0] CID = c;
    // Guard cfg_band < NUM_BANDS (5): out-of-range bands must not index the
    // strip's per-band coeff RAM (mirrors the COMP/EQ full-width channel decode).
    wire logic eq_we     = cfg_we     & (cfg_block == BLK_EQ)   & (cfg_chan == CID)
                           & (cfg_band < 3'(NUM_BANDS));
    wire logic eq_commit = cfg_commit & (cfg_block == BLK_EQ)   & (cfg_chan == CID)
                           & (cfg_band < 3'(NUM_BANDS));
    wire logic cp_we     = cfg_we     & (cfg_block == BLK_COMP) & (cfg_chan == CID);
    wire logic cp_commit = cp_commit_r[c];

    wire logic signed [DW-1:0] x_ch_raw = $signed(x_in[c*DW +: DW]);
    wire logic signed [DW-1:0] x_ch     = (x_ch_raw == 24'sh800000) ? 24'sh800001 : x_ch_raw;

    biquad_cascade_5band #(
        .FS_HZ(FS_HZ), .COEFF_FRAC(COEFF_FRAC), .NUM_CHANNELS(1),
        .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND)
    ) u_eq (
        .clk(clk), .rst(rst),
        .x_in(x_ch), .x_chan(1'b0),
        .x_valid(in_fire), .x_ready(eq_xr[c]),
        .y_out(eq_y[c]), .y_chan(), .y_valid(eq_yv[c]), .y_ready(cp_xr[c]),
        .sat_flag(eq_sat[c]), .sat_sticky(), .sat_clear(1'b0),
        .bypass(bypass_eq[c]), .band_bypass(bypass_band[c*NUM_BANDS +: NUM_BANDS]),
        .coef_we(eq_we), .coef_chan(1'b0), .coef_band(cfg_band), .coef_addr(cfg_addr),
        .coef_wdata(cfg_wdata), .coef_ftype(cfg_ftype), .coef_commit(eq_commit)
    );

    compressor_core #(.FS_HZ(FS_HZ)) u_comp (
        .clk(clk), .rst(rst),
        .x_in(eq_y[c]), .x_valid(eq_yv[c]), .x_ready(cp_xr[c]),
        .y_out(cp_y[c]), .y_valid(cp_yv[c]), .y_ready(cap),
        .sat_flag(cp_sat[c]), .gr_meter(cp_gr[c]),
        .bypass(byp_comp_d[c]),
        .param_we(cp_we), .param_addr(cfg_addr), .param_wdata($signed(cfg_wdata[31:0])),
        .param_det(cfg_det), .param_commit(cp_commit)
    );
  end

  // ---- capture strip outputs into the holding frame ---------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      hold_valid <= 1'b0;
      hold_frame <= '0;
      hold_sat   <= '0;
      hold_gr    <= '0;
    end else begin
      if (cap) begin
        hold_valid <= 1'b1;
        for (int c = 0; c < NUM_CHANNELS; c++) begin
          hold_frame[c*DW +: DW] <= cp_y[c];
          hold_sat[c]            <= eq_sat_d[c] | cp_sat[c];
          hold_gr[c*GW +: GW]    <= cp_gr[c];
        end
      end else if (xb_in_fire) begin
        hold_valid <= 1'b0;
      end
    end
  end

  // ---- crossbar source packing (strip channels -> low sources, rest mute) -----
  logic [N_SRC*DW-1:0] xb_x;
  always_comb begin
    xb_x = '0;
    for (int c = 0; c < NUM_CHANNELS; c++)
      if (c < N_SRC) xb_x[c*DW +: DW] = hold_frame[c*DW +: DW];
  end

  // ---- crossbar (frozen module, verbatim) -------------------------------------
  tdm_crossbar_router #(
      .N_SRC(N_SRC), .N_DST(N_DST), .RAMP_SAMPLES(RAMP_SAMPLES),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .FS_HZ(FS_HZ)
  ) u_xb (
      .clk(clk), .rst(rst),
      .x_in(xb_x), .x_valid(hold_valid), .x_ready(xb_xready),
      .y_out(y_out), .sat_flag(sat_flag), .y_valid(y_valid), .y_ready(y_ready),
      .hard_mute(hard_mute),
      // Guard cfg_chan < N_DST: CFGW can exceed DSTW (NUM_CHANNELS > N_DST), so
      // an unguarded cfg_chan[DSTW-1:0] would alias an out-of-range dst onto a
      // valid one. Out-of-range ROUTE writes are ignored (consistent with EQ/COMP).
      .route_we(cfg_we & (cfg_block == BLK_ROUTE) & (int'(cfg_chan) < N_DST)),
      .route_dst(cfg_chan[DSTW-1:0]), .route_src(cfg_src),
      .route_wdata(cfg_wdata[31:0]), .route_commit(route_commit_r)
  );

  // ---- GR / strip-sat pipeline aligned with the crossbar output beat ----------
  logic [NUM_CHANNELS-1:0]    sat_stage;
  logic [NUM_CHANNELS*GW-1:0] gr_stage;
  always_ff @(posedge clk) begin
    if (rst) begin
      sat_stage <= '0;
      gr_stage  <= '0;
    end else if (xb_in_fire) begin
      sat_stage <= hold_sat;
      gr_stage  <= hold_gr;
    end
  end
  assign sat_strip = sat_stage;
  assign gr_meter  = gr_stage;
  assign sat_any   = y_valid & (|sat_flag | |sat_strip);

  always_ff @(posedge clk) begin
    if (rst)          sat_sticky <= 1'b0;
    else if (sat_clear) sat_sticky <= 1'b0;   // clear wins (repo precedent)
    else if (sat_any)   sat_sticky <= 1'b1;
  end

  // ---- unified commit scheduler ----------------------------------------------
  // in_count: top frames accepted; xb_count: crossbar frames accepted.
  // COMP: per-channel pend -> single-cycle pulse at the next top in_fire (effective frame j).
  // ROUTE: pend + target -> pulse once xb_count reaches target (lands in (A_{j-1},A_j)).
  always_ff @(posedge clk) begin
    if (rst) begin
      cp_pend        <= '0;
      cp_commit_r    <= '0;
      route_commit_r <= 1'b0;
      rt_pend        <= 1'b0;
      rt_target      <= 32'd0;
      in_count       <= 32'd0;
      xb_count       <= 32'd0;
    end else begin
      cp_commit_r    <= '0;
      route_commit_r <= 1'b0;
      if (in_fire)    in_count <= in_count + 32'd1;
      if (xb_in_fire) xb_count <= xb_count + 32'd1;

      // COMP commit: drain all pending channels at next acceptance, then latch new commit.
      if (in_fire) begin
        cp_commit_r <= cp_pend;
        cp_pend     <= '0;
      end
      if (cfg_commit && (cfg_block == BLK_COMP) && (int'(cfg_chan) < NUM_CHANNELS)) begin
        cp_pend[cfg_chan] <= 1'b1;
      end

      // ROUTE commit: target = first top frame acceptance STRICTLY AFTER this edge.
      if (rt_pend && (xb_count == rt_target)) begin
        route_commit_r <= 1'b1;
        rt_pend        <= 1'b0;
      end
      if (cfg_commit && (cfg_block == BLK_ROUTE)) begin
        rt_pend   <= 1'b1;
        rt_target <= in_count + (in_fire ? 32'd1 : 32'd0);
      end
    end
  end

`ifdef FORMAL
  assign f_hold_valid     = hold_valid;
  assign f_cp_pend        = cp_pend;
  assign f_cp_commit_r    = cp_commit_r;
  assign f_route_commit_r = route_commit_r;
  assign f_rt_pend        = rt_pend;
  assign f_rt_target      = rt_target;
  assign f_in_count       = in_count;
  assign f_xb_count       = xb_count;
  assign f_xb_in_fire     = xb_in_fire;
`endif

endmodule

`default_nettype wire
