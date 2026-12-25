// -----------------------------------------------------------------------------
// channel_meter_and_hit_det — per-channel peak metering + drum-hit transient
//   detector (GAP-13 meter/peak-hold/clip readouts + GAP-15 onset front-end).
//
// Repo anchors (read-only):
//   params/control_metadata.yaml : meter.channel_level (bar_peak, attack
//     instantaneous, release_ms 300, display_only) + meter.sat_flag (latching
//     clip, clear user_ack).
//   tools/sim_drum_hit_detector.py : ENV_GATE=0.12, ENV_RELEASE_MS=60,
//     REFRACTORY_MS=10, detect_slope() = causal rising ENV_GATE crossing of a
//     fast-attack/slow-release leaky-max envelope + refractory from last
//     ACCEPTED hit. This module is the Q1.23 / Q0.16 fixed-point port of that
//     shared front-end (zero lookahead, L=0).
//
// Numerics (bit-exact oracle = in-test integer model in
//   fpga/sim/test_channel_meter_and_hit_det.py):
//   data    : Q1.23 signed, DATA_W=24. rect = |sample| in [0, 2^23] (unsigned
//             24-bit; -2^23 maps to 2^23).
//   decay   : Q0.16 coefficient d in [0,65535]; decayed = (v*d) >> 16 (floor).
//             Product fits DATA_W+16 bits exactly (2^23*65535 < 2^40).
//   env     : leaky-max, instantaneous attack:
//             env_next = max(rect, (env*d)>>16).
//   hit     : crossing = (env_fast_next > ENV_GATE) && (env_fast_old <= ENV_GATE);
//             refr_dec = (refr==0)?0:refr-1; hit = crossing && (refr_dec==0);
//             refr <= hit ? REFRACTORY_SAMPLES : refr_dec.   (== detect_slope)
//   peak    : peak_next = max(rect, hold_or_decay(peak, peak_decay));
//             peak_decay==0xFFFF => infinite hold (classic peak-hold).
//   clip    : sticky latch set when rect >= CLIP_THRESH; clear dominant.
//   cnt     : saturating unsigned HIT_CNT_W hit counter per channel.
//
// Dual envelope: env_fast (onset, ENV_DECAY=60 ms) and env_slow baseline
//   (BASE_DECAY=600 ms) are both kept. The frozen GAP-15 gate is the ABSOLUTE
//   ENV_GATE rising crossing on env_fast (matches detect_slope bit-for-bit).
//   env_slow is a readout for the host-side adaptive re-arm that GAP-15 item 4
//   defers to the RTL/host topology decision; it does NOT gate hit_pulse here
//   (a baseline-relative gate would miss hits the Python model accepts).
//
// Handshake: in_ready is constant 1 (one sample/cycle, no stalls). in_fire =
//   in_valid && in_ready && (in_ch < NUM_CHANNELS); out-of-range in_ch is
//   ignored (no state write, no X index). clr_* are synchronous level-sensitive
//   per-channel masks + global strobes, dominant over same-cycle set/update.
//   clr_peak/clr_clip clear ONLY meter state (peak/clip); detector state
//   (env_fast/env_slow/refr/cnt) is cleared by rst only.
//
// Reset: synchronous active-high rst; clears ALL state + readouts, X-free after
//   deassert. No initial blocks, no delays, no vendor primitives.
// Yosys/Icarus SV-2012 safe: no `return` in functions, no `automatic` in
//   unnamed for-loops. Formal properties: channel_meter_and_hit_det_formal.sv
//   (`included under `ifdef FORMAL; no dut.* hierarchical refs, yosys#647).
// -----------------------------------------------------------------------------
`default_nettype none
`timescale 1ns/1ps

module channel_meter_and_hit_det #(
  parameter int                  NUM_CHANNELS       = 32,
  parameter int                  DATA_W             = 24,
  // ASSUMPTION: clip threshold = positive full-scale (GAP-13 declares latching
  //   clip but no numeric level; contracts use symmetric_saturate_with_flag).
  parameter logic [DATA_W-1:0]   CLIP_THRESH        = 24'h7FFFFF,
  // ENV_GATE = round(0.12 * 2^23) = 1006633 (tools/sim_drum_hit_detector.py).
  parameter logic [DATA_W-1:0]   ENV_GATE           = 24'd1006633,
  // ASSUMPTION: fs = 48 kHz base rate. ENV_DECAY = round(exp(-1/(0.060*48000))
  //   * 65536) = 65513 (60 ms release, repo ENV_RELEASE_MS). @96 kHz use 65525.
  parameter logic [15:0]         ENV_DECAY          = 16'd65513,
  // ASSUMPTION: slow baseline release = 600 ms (10x onset release; not a repo
  //   constant). BASE_DECAY = round(exp(-1/(0.600*48000))*65536) = 65534.
  parameter logic [15:0]         BASE_DECAY         = 16'd65534,
  // PEAK_DECAY_DEFAULT = round(exp(-1/(0.300*48000))*65536) = 65531
  //   (GAP-13 meter.channel_level release_ms 300; ASSUMPTION: fs = 48 kHz).
  parameter logic [15:0]         PEAK_DECAY_DEFAULT = 16'd65531,
  // ASSUMPTION: fs = 48 kHz. REFRACTORY_SAMPLES = round(0.010*48000) = 480
  //   (repo REFRACTORY_MS=10). @96 kHz use 960.
  parameter int                  REFRACTORY_SAMPLES = 480,
  // ASSUMPTION: 16-bit saturating hit counter (repo specifies no counter width;
  //   16 matches control_metadata numeric_id_width_bits).
  parameter int                  HIT_CNT_W          = 16
) (
  input  logic                              clk,
  input  logic                              rst,           // sync, active-high

  // Sample stream (one channel per cycle; in_ready constant 1)
  input  logic                              in_valid,
  output logic                              in_ready,
  input  logic [$clog2(NUM_CHANNELS>1?NUM_CHANNELS:2)-1:0] in_ch,
  input  logic signed [DATA_W-1:0]          in_sample,

  // Runtime meter programming (global; Q0.16; 0xFFFF = infinite peak hold)
  input  logic [15:0]                       peak_decay,

  // Clears: per-channel masks + global strobes (synchronous, dominant)
  input  logic [NUM_CHANNELS-1:0]           clr_clip,
  input  logic                              clr_clip_all,
  input  logic [NUM_CHANNELS-1:0]           clr_peak,
  input  logic                              clr_peak_all,

  // Readouts (packed: channel c at [c*W +: W])
  output logic [NUM_CHANNELS*DATA_W-1:0]    meter_peak,
  output logic [NUM_CHANNELS-1:0]           clip_flag,
  output logic [NUM_CHANNELS*DATA_W-1:0]    env_fast_level,
  output logic [NUM_CHANNELS*DATA_W-1:0]    base_level,
  output logic [NUM_CHANNELS-1:0]           hit_pulse,     // 1-cycle strobes
  output logic                              hit_any,
  output logic [NUM_CHANNELS*HIT_CNT_W-1:0] hit_count
);

  localparam int CH_W   = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1;
  localparam int REF_W  = (REFRACTORY_SAMPLES > 1) ? $clog2(REFRACTORY_SAMPLES+1) : 1;
  localparam logic [DATA_W-1:0] MAX_RECT = {1'b1, {(DATA_W-1){1'b0}}}; // 2^(DATA_W-1)
  localparam logic [HIT_CNT_W-1:0] CNT_MAX = {HIT_CNT_W{1'b1}};

  // Per-channel state (unpacked; packed onto readouts via generate below)
  logic [DATA_W-1:0]    peak_q [NUM_CHANNELS];
  logic [DATA_W-1:0]    envf_q [NUM_CHANNELS];
  logic [DATA_W-1:0]    envs_q [NUM_CHANNELS];
  logic                 clip_q [NUM_CHANNELS];
  logic [REF_W-1:0]     refr_q [NUM_CHANNELS];
  logic [HIT_CNT_W-1:0] cnt_q  [NUM_CHANNELS];

  assign in_ready = 1'b1;
  assign hit_any  = |hit_pulse;

  // ---- combinational next-state for the fired channel ----------------------
  logic                 fire;
  logic [CH_W-1:0]      rd_ch;
  logic [DATA_W-1:0]    sample_u, rect_mag;
  logic [DATA_W-1:0]    peak_cur, envf_cur, envs_cur;
  logic [REF_W-1:0]     refr_cur;
  logic [HIT_CNT_W-1:0] cnt_cur;
  logic                 clip_cur;
  logic [DATA_W-1:0]    peak_decayed, peak_next;
  logic [DATA_W-1:0]    envf_decayed, envf_next, envs_decayed, envs_next;
  logic                 crossing, hit, clip_set, clip_next;
  logic [REF_W-1:0]     refr_dec, refr_load;
  logic [HIT_CNT_W-1:0] cnt_next;
  logic                 peak_clr, clip_clr;

  // Q0.16 floor decay: (v*d)>>16. No `return` (Yosys-safe); product is exact in
  // DATA_W+16 bits (2^23*65535 = 549747425280 < 2^40).
  function logic [DATA_W-1:0] decay16(input logic [DATA_W-1:0] v,
                                      input logic [15:0] d);
    logic [DATA_W+16-1:0] p;
    begin
      p = v * d;
      decay16 = DATA_W'(p >> 16);
    end
  endfunction

  always_comb begin
    fire   = in_valid && in_ready && (32'(in_ch) < NUM_CHANNELS);
    rd_ch  = (32'(in_ch) < NUM_CHANNELS) ? in_ch : {CH_W{1'b0}};
    sample_u = in_sample;                       // bitwise copy (unsigned view)
    rect_mag = sample_u[DATA_W-1] ? ((~sample_u) + {{(DATA_W-1){1'b0}},1'b1})
                                  : sample_u;
    peak_cur = peak_q[rd_ch];
    envf_cur = envf_q[rd_ch];
    envs_cur = envs_q[rd_ch];
    refr_cur = refr_q[rd_ch];
    cnt_cur  = cnt_q[rd_ch];
    clip_cur = clip_q[rd_ch];

    peak_decayed = (peak_decay == 16'hFFFF) ? peak_cur : decay16(peak_cur, peak_decay);
    peak_next    = (rect_mag > peak_decayed) ? rect_mag : peak_decayed;

    envf_decayed = decay16(envf_cur, ENV_DECAY);
    envf_next    = (rect_mag > envf_decayed) ? rect_mag : envf_decayed;
    envs_decayed = decay16(envs_cur, BASE_DECAY);
    envs_next    = (rect_mag > envs_decayed) ? rect_mag : envs_decayed;

    crossing = (envf_next > ENV_GATE) && (envf_cur <= ENV_GATE);
    refr_dec = (refr_cur == {REF_W{1'b0}}) ? {REF_W{1'b0}} : (refr_cur - 1'b1);
    hit      = crossing && (refr_dec == {REF_W{1'b0}});
    refr_load = hit ? REFRACTORY_SAMPLES[REF_W-1:0] : refr_dec;

    cnt_next = (cnt_cur == CNT_MAX) ? CNT_MAX : (cnt_cur + 1'b1);
    clip_set = (rect_mag >= CLIP_THRESH);
    clip_next = clip_cur || clip_set;

    peak_clr = clr_peak_all || clr_peak[rd_ch];
    clip_clr = clr_clip_all || clr_clip[rd_ch];
  end

  // ---- sequential state ----------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 0; i < NUM_CHANNELS; i = i + 1) begin
        peak_q[i] <= {DATA_W{1'b0}};
        envf_q[i] <= {DATA_W{1'b0}};
        envs_q[i] <= {DATA_W{1'b0}};
        clip_q[i] <= 1'b0;
        refr_q[i] <= {REF_W{1'b0}};
        cnt_q[i]  <= {HIT_CNT_W{1'b0}};
      end
      hit_pulse <= {NUM_CHANNELS{1'b0}};
    end else begin
      hit_pulse <= {NUM_CHANNELS{1'b0}};        // strobes default low
      // Per-channel/global meter clears (dominant; mutually exclusive with the
      // fired-channel update below for the same element).
      for (int i = 0; i < NUM_CHANNELS; i = i + 1) begin
        if (clr_peak_all || clr_peak[i]) peak_q[i] <= {DATA_W{1'b0}};
        if (clr_clip_all || clr_clip[i]) clip_q[i] <= 1'b0;
      end
      if (fire) begin
        if (!peak_clr) peak_q[in_ch] <= peak_next;
        if (!clip_clr) clip_q[in_ch] <= clip_next;
        envf_q[in_ch] <= envf_next;
        envs_q[in_ch] <= envs_next;
        refr_q[in_ch] <= refr_load;
        if (hit) begin
          cnt_q[in_ch]      <= cnt_next;
          hit_pulse[in_ch]  <= 1'b1;
        end
      end
    end
  end

  // ---- pack unpacked state onto flat readouts ------------------------------
  genvar g;
  generate
    for (g = 0; g < NUM_CHANNELS; g = g + 1) begin : g_pack
      assign meter_peak[g*DATA_W +: DATA_W]       = peak_q[g];
      assign env_fast_level[g*DATA_W +: DATA_W]   = envf_q[g];
      assign base_level[g*DATA_W +: DATA_W]       = envs_q[g];
      assign clip_flag[g]                         = clip_q[g];
      assign hit_count[g*HIT_CNT_W +: HIT_CNT_W]  = cnt_q[g];
    end
  endgenerate

`ifdef FORMAL
  `include "channel_meter_and_hit_det_formal.sv"
`endif

endmodule

`default_nettype wire
