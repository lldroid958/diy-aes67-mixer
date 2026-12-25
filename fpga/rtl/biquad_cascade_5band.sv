// -----------------------------------------------------------------------------
// biquad_cascade_5band — full 5-band channel-strip cascade (HPF + 4x PEQ).
//
// Contract : fpga/golden/contracts/biquad_cascade.yaml (frozen_gate_a1_passed)
// Oracle   : fpga/golden/svf_tpt/svf_model.py :: svf_bit_accurate (frozen)
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Tier-1 bit-exact)
// Arch     : docs/11-fpga-dsp-architecture.md (strip = HPF + 4 PEQ; folding)
//
// TOPOLOGY (contract-sanctioned "shared single-band datapath + per-band
//   state/coeff RAM"): ONE SVF/TPT datapath is TIME-MULTIPLEXED over 5 band
//   slots per accepted sample by a small sequencer.  This keeps the module's
//   declared latency at exactly 1 accepted sample (contract latency_samples:1);
//   five serial svf_tpt_band instances would instead give latency 5.  The
//   datapath below is a VERBATIM transcription of svf_tpt_band's arithmetic
//   (same Q formats, rounding, saturation, operation order) so Tier-1 matches
//   a de-latenced chain of svf_bit_accurate bit-for-bit.
//
// Numerics (identical to svf_tpt_band / svf_bit_accurate):
//   data Q1.23 (24-bit), state Q5.43 (48-bit), coeffs Q2.COEFF_FRAC (default 33).
//   Packet (8 words): a1, a2, g/4, k/16, dhp/16, dbp/16, dlp/16, G/16.
//   a3 derived: p4 = rnd((g4*p2)<<2), p2 = already-rounded a2*v3.
//   round-to-nearest ties->+inf; symmetric state/output saturation + flag.
//   hp = x43 - kv1 - v2 (structural); bell/shelf y = x + dhp*hp + dbp*v1 + dlp*v2
//   (each delta saturated, sum NOT saturated); hpf/lpf y = G*hp / G*v2.
//
// Band plan: slot 0 = HPF, slots 1..4 = PEQ (bell/low_shelf/high_shelf).  ftype
//   is a RUNTIME stream per band (constant_folding_forbidden); slots may be
//   loaded with any of the 5 types for coverage.  0 dB bell/shelf = bit-exact
//   unity; whole-strip and per-band bypass are delay-matched (state frozen).
//
// TDM / folding: NUM_CHANNELS (default 1, Phase-1 bring-up) scales per-channel
//   state/coeff storage; each input sample carries x_chan (slot id) and each
//   output carries y_chan.  Samples are processed serially in acceptance order
//   (no reordering).  SEQ_CYCLES_PER_BAND folds the sequencer (contract
//   folding_factor).  Clocks per accepted sample = NUM_BANDS*SEQ_CYCLES_PER_BAND
//   + 1 (= 6 at defaults).  Analytical budget @98.304 MHz: ~16.4 Msamples/s,
//   ample for 32 strips @48 kHz.  Synthesis resource/timing numbers: PENDING.
//   x_chan / coef_chan MUST be < NUM_CHANNELS (upstream slot allocator).
//
// Coefficient double buffer (atomic, per-channel/per-band): coef_we writes the
//   SHADOW packet only; coef_commit arms pend; the shadow becomes effective for
//   the first sample handshake of that channel STRICTLY AFTER the commit edge
//   (all 8 words + ftype at once).  act is stable between acceptances, so the
//   sequencer reads act mid-sample with NO tearing.  Commit has priority over
//   pend-clear (mirrors svf_tpt_band).
//
// sat_flag: per-output-sample OR of the 5 bands' flags (sticky across bands).
//   sat_sticky: latched status, cleared by rst or sat_clear (clear wins).
//
// Reset: synchronous active-high; clears state, BOTH coeff banks, pend, stream
//   regs, sticky, sequencer.  No initial blocks, no delays, no vendor primitives.
//   Helper functions assign the function name (no `return`) so Yosys read_verilog
//   parses this file directly; under `ifdef FORMAL the SVF datapath is abstracted
//   (control-plane proof, svf_tpt_band precedent) via biquad_cascade_5band_formal.sv.
//   Non-FORMAL builds are bit-identical to the frozen Gate A2 transcription.
// -----------------------------------------------------------------------------
`default_nettype none

module biquad_cascade_5band #(
    parameter int unsigned FS_HZ               = 48000, // metadata; coeffs embed fs
    parameter int          COEFF_FRAC          = 33,     // frozen Gate A1 (Q2.33)
    parameter int unsigned NUM_CHANNELS        = 1,      // Phase 1 = 1; TDM fan-out
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,      // folding factor (>=1)
    parameter int unsigned CHW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1 // derived
) (
    input  wire logic                     clk,
    input  wire logic                     rst,            // synchronous, active-high

    // AXI-Stream slave — Q1.23 signed, tagged by TDM channel slot
    input  wire logic signed [23:0]       x_in,
    input  wire logic [CHW-1:0]           x_chan,
    input  wire logic                     x_valid,
    output wire logic                     x_ready,

    // AXI-Stream master — latency = 1 accepted sample
    output logic signed [23:0]            y_out,
    output logic [CHW-1:0]                y_chan,
    output logic                          y_valid,
    input  wire logic                     y_ready,
    output logic                          sat_flag,       // per-sample OR of 5 bands
    output logic                          sat_sticky,     // latched until rst/sat_clear
    input  wire logic                     sat_clear,

    input  wire logic                     bypass,         // whole-strip, per-sample
    input  wire logic [4:0]               band_bypass,    // per-band, per-sample

    // Coefficient shadow write port + atomic commit (per channel/band)
    input  wire logic                     coef_we,
    input  wire logic [CHW-1:0]           coef_chan,
    input  wire logic [2:0]               coef_band,      // 0:HPF 1..4:PEQ
    input  wire logic [2:0]               coef_addr,      // 0:a1 1:a2 2:g4 3:k16 4:dhp16 5:dbp16 6:dlp16 7:g16
    input  wire logic signed [COEFF_FRAC+1:0] coef_wdata,
    input  wire logic [2:0]               coef_ftype,     // 0:bell 1:lshf 2:hshf 3:hpf 4:lpf
    input  wire logic                     coef_commit
);

  // ---- contract-locked formats ---------------------------------------------
  localparam int NUM_BANDS  = 5;                    // HPF + 4 PEQ (frozen)
  localparam int DATA_FRAC  = 23;
  localparam int STATE_FRAC = 43;
  localparam int DW = DATA_FRAC + 1;                // 24
  localparam int SW = STATE_FRAC + 5;               // 48
  localparam int CW = COEFF_FRAC + 2;               // 35 @ Q2.33
  localparam int W  = CW + SW + 6;                  // 89: exact signed compute domain
  localparam int OS = STATE_FRAC - DATA_FRAC;       // 20
  localparam int CCW = (SEQ_CYCLES_PER_BAND > 1) ? $clog2(SEQ_CYCLES_PER_BAND) : 1;
  localparam int BLOCK_LEN_SAMPLES = FS_HZ / 1000;  // 48/96 (frame metadata)

  typedef logic signed [W-1:0] wide_t;

  localparam wide_t W_ONE  = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t HALF   = W_ONE <<< (COEFF_FRAC - 1);
  localparam wide_t SMAX   = (W_ONE <<< (SW - 1)) - W_ONE;   // STATE_MAX = 2^47-1
  localparam wide_t SMIN   = -SMAX;
  localparam wide_t DMAX_W = (W_ONE <<< DATA_FRAC) - W_ONE;  // 8388607
  localparam wide_t DMIN_W = -DMAX_W;
  localparam wide_t OHALF  = W_ONE <<< (OS - 1);
  localparam logic [CCW-1:0] CC_LAST = CCW'(SEQ_CYCLES_PER_BAND - 1);

  localparam logic [2:0] FT_BELL = 3'd0, FT_LSHF = 3'd1, FT_HSHF = 3'd2,
                         FT_HPF  = 3'd3, FT_LPF  = 3'd4;

  // ---- exact signed helpers (match svf_model rounding/saturation) -----------
  // NOTE: assign the function name (NOT `return`) — Yosys read_verilog has no
  // `return` token; this matches svf_tpt_band.sv and is bit-identical (Gate A2).
  function automatic wide_t rnd(input wide_t prod);
    rnd = (prod + HALF) >>> COEFF_FRAC;           // ties->+inf, floor shift == Python >>
  endfunction
  function automatic wide_t sat_s(input wide_t v);
    if (v > SMAX)      sat_s = SMAX;
    else if (v < SMIN) sat_s = SMIN;
    else               sat_s = v;
  endfunction
  function automatic logic sat_hit(input wide_t v);
    sat_hit = (v > SMAX) || (v < SMIN);
  endfunction
  function automatic wide_t cx(input logic signed [CW-1:0] v);
    cx = {{(W-CW){v[CW-1]}}, v};
  endfunction
  function automatic wide_t sx(input logic signed [SW-1:0] v);
    sx = {{(W-SW){v[SW-1]}}, v};
  endfunction
  function automatic wide_t dx(input logic signed [DW-1:0] v);
    dx = {{(W-DW){v[DW-1]}}, v};
  endfunction

  // ---- per-channel / per-band storage --------------------------------------
  // Phase-1 (NUM_CHANNELS=1) is register-based; for TDM fan-out these arrays are
  // BRAM candidates (resource numbers PENDING, AGENTS §2.1).
  logic signed [CW-1:0] sh     [0:NUM_CHANNELS-1][0:NUM_BANDS-1][0:7];
  logic signed [CW-1:0] act    [0:NUM_CHANNELS-1][0:NUM_BANDS-1][0:7];
  logic [2:0]           sh_ft  [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  logic [2:0]           act_ft [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  logic                 pend   [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  logic signed [SW-1:0] s1_mem [0:NUM_CHANNELS-1][0:NUM_BANDS-1];
  logic signed [SW-1:0] s2_mem [0:NUM_CHANNELS-1][0:NUM_BANDS-1];

  // ---- sequencer state ------------------------------------------------------
  logic                 busy;
  logic [2:0]           bidx;
  logic [CCW-1:0]       ccnt;
  logic signed [DW-1:0] y_work;
  logic [CHW-1:0]       chan_work;
  logic [4:0]           byp_work;
  logic                 f_acc;

  // ---- handshake ------------------------------------------------------------
  assign x_ready  = (~busy) & ((~y_valid) | y_ready);
  wire logic in_fire  = x_valid & x_ready;
  wire logic out_fire = y_valid & y_ready;

  wire logic band_done = busy & (ccnt == CC_LAST);
  wire logic seq_done  = band_done & (bidx == 3'd4);
  logic                 f_band;
  wire logic f_final   = f_acc | f_band;

  // input symmetric clamp (mirrors quantize_signal clip, no flag)
  wire logic signed [DW-1:0] x_clamped =
      (x_in == 24'sh800000) ? 24'sh800001 : x_in;

  // ---- shared SVF/TPT datapath (verbatim transcription of svf_tpt_band) -----
  logic signed [SW-1:0] s1_cur, s2_cur, s1_next, s2_next;
  logic signed [DW-1:0] y_band;
  wide_t x43, v3, p1, p2, p3, p4;
  wide_t v1p, v2p, v1, v2, s1n_w, s2n_w, kv1p, kv1, hp;
  wide_t r_hp, r_bp, r_lp, r_gh, r_gl;
  wide_t pp_hp, pp_bp, pp_lp, yf, ypre, ycl;
  logic  f_v1, f_v2, f_s1, f_s2, f_kv, f_hp, f_bp, f_lp, f_mix, f_out, sat_comb;

`ifndef FORMAL
  always_comb begin
    s1_cur = s1_mem[chan_work][bidx];
    s2_cur = s2_mem[chan_work][bidx];

    x43 = dx(y_work) <<< OS;
    v3  = x43 - sx(s2_cur);

    p1 = rnd(cx(act[chan_work][bidx][0]) * sx(s1_cur));
    p2 = rnd(cx(act[chan_work][bidx][1]) * v3);
    p3 = rnd(cx(act[chan_work][bidx][1]) * sx(s1_cur));
    p4 = rnd((cx(act[chan_work][bidx][2]) * p2) <<< 2);   // a3*v3 via g*(a2*v3)

    v1p = p1 + p2;                 v1 = sat_s(v1p);  f_v1 = sat_hit(v1p);
    v2p = sx(s2_cur) + p3 + p4;    v2 = sat_s(v2p);  f_v2 = sat_hit(v2p);
    s1n_w = sat_s((v1 <<< 1) - sx(s1_cur));  f_s1 = sat_hit((v1 <<< 1) - sx(s1_cur));
    s2n_w = sat_s((v2 <<< 1) - sx(s2_cur));  f_s2 = sat_hit((v2 <<< 1) - sx(s2_cur));

    kv1p = rnd((cx(act[chan_work][bidx][3]) * v1) <<< 4);
    kv1  = sat_s(kv1p);                      f_kv = sat_hit(kv1p);
    hp   = x43 - kv1 - v2;                   // structural identity; hp NOT saturated

    r_hp = rnd((cx(act[chan_work][bidx][4]) * hp) <<< 4); pp_hp = sat_s(r_hp); f_hp = sat_hit(r_hp);
    r_bp = rnd((cx(act[chan_work][bidx][5]) * v1) <<< 4); pp_bp = sat_s(r_bp); f_bp = sat_hit(r_bp);
    r_lp = rnd((cx(act[chan_work][bidx][6]) * v2) <<< 4); pp_lp = sat_s(r_lp); f_lp = sat_hit(r_lp);
    r_gh = rnd((cx(act[chan_work][bidx][7]) * hp) <<< 4);
    r_gl = rnd((cx(act[chan_work][bidx][7]) * v2) <<< 4);

    case (act_ft[chan_work][bidx])
      FT_HPF:  begin yf = sat_s(r_gh);          f_mix = sat_hit(r_gh); end
      FT_LPF:  begin yf = sat_s(r_gl);          f_mix = sat_hit(r_gl); end
      default: begin                          // bell / shelves / reserved
        yf    = x43 + pp_hp + pp_bp + pp_lp;  // exact sum, NOT saturated
        f_mix = f_hp | f_bp | f_lp;
      end
    endcase

    ypre  = (yf + OHALF) >>> OS;              // round_nearest(yf, 20)
    ycl   = (ypre > DMAX_W) ? DMAX_W : (ypre < DMIN_W) ? DMIN_W : ypre;
    f_out = (ypre > DMAX_W) || (ypre < DMIN_W);

    sat_comb = f_v1 | f_v2 | f_s1 | f_s2 | f_kv | f_mix | f_out;
    s1_next  = s1n_w[SW-1:0];                 // saturated values fit SW bits exactly
    s2_next  = s2n_w[SW-1:0];

    // per-band bypass: delay-matched pass-through, state frozen, flag 0
    if (byp_work[bidx]) begin
      y_band = y_work;
      f_band = 1'b0;
    end else begin
      y_band = ycl[DW-1:0];
      f_band = sat_comb;
    end
  end
`else
  // Control-plane formal (SymbiYosys) abstracts the 89-bit SVF arithmetic so SMT
  // proves the sequencer / handshake / double-buffer control for ALL math outputs.
  // Arithmetic bit-exactness, sat_flag fidelity and the width/no-wrap claim are
  // owned by Gate A2/B1 (test_tier1_cascade.py / test_tier1_m3a.py), exactly as in
  // svf_tpt_band.sv.  The per-band bypass mux below stays REAL (it is control):
  // bypassed bands pass y_work through with flag 0 and freeze state.
  // NOTE: arithmetic intermediates (x43, v3, p1..p4, v1, v2, kv1, hp, r_*, pp_*,
  // yf, ypre, ycl, f_v1..f_out, sat_comb, s1_cur, s2_cur) are UNDRIVEN under
  // FORMAL — do not assert on them; state-value bounds are not provable here.
  (* anyseq *) logic signed [DW-1:0] f_ycl_sym;
  (* anyseq *) logic signed [SW-1:0] f_s1n_sym, f_s2n_sym;
  (* anyseq *) logic                 f_sat_sym;
  always_comb begin
    s1_next = f_s1n_sym;
    s2_next = f_s2n_sym;
    // per-band bypass: delay-matched pass-through, state frozen, flag 0 (REAL)
    if (byp_work[bidx]) begin
      y_band = y_work;
      f_band = 1'b0;
    end else begin
      y_band = f_ycl_sym;
      f_band = f_sat_sym;
    end
  end
`endif

  // ---- sequencer + stream register + state writeback ------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      busy      <= 1'b0;
      bidx      <= 3'd0;
      ccnt      <= '0;
      y_work    <= '0;
      chan_work <= '0;
      byp_work  <= '0;
      f_acc     <= 1'b0;
      y_out     <= '0;
      y_chan    <= '0;
      y_valid   <= 1'b0;
      sat_flag  <= 1'b0;
      sat_sticky<= 1'b0;
      for (int c = 0; c < NUM_CHANNELS; c++)
        for (int b = 0; b < NUM_BANDS; b++) begin
          s1_mem[c][b] <= '0;
          s2_mem[c][b] <= '0;
        end
    end else begin
      // output register (1-deep). Acceptance only when slot free/draining, and
      // y_valid is 0 throughout RUN, so seq_done never overwrites a live sample.
      if (seq_done) begin
        y_out    <= y_band;
        y_chan   <= chan_work;
        sat_flag <= f_final;
        y_valid  <= 1'b1;
      end else if (out_fire) begin
        y_valid  <= 1'b0;
      end

      // sticky status (clear wins over set)
      if (sat_clear)                 sat_sticky <= 1'b0;
      else if (seq_done && f_final)  sat_sticky <= 1'b1;

      // sequencer
      if (in_fire) begin
        busy      <= 1'b1;
        bidx      <= 3'd0;
        ccnt      <= '0;
        chan_work <= x_chan;
        y_work    <= x_clamped;
        byp_work  <= band_bypass | {5{bypass}};
        f_acc     <= 1'b0;
      end else if (busy) begin
        if (band_done) begin
          if (!byp_work[bidx]) begin
            s1_mem[chan_work][bidx] <= s1_next;
            s2_mem[chan_work][bidx] <= s2_next;
            y_work <= y_band;
          end
          f_acc <= f_acc | f_band;
          if (seq_done) busy <= 1'b0;
          else begin
            bidx <= bidx + 3'd1;
            ccnt <= '0;
          end
        end else begin
          ccnt <= ccnt + 1'b1;
        end
      end
    end
  end

  // ---- coefficient shadow writes + atomic per-channel/per-band commit -------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int c = 0; c < NUM_CHANNELS; c++)
        for (int b = 0; b < NUM_BANDS; b++) begin
          for (int w = 0; w < 8; w++) begin
            sh[c][b][w]  <= '0;
            act[c][b][w] <= '0;
          end
          sh_ft[c][b]  <= FT_BELL;
          act_ft[c][b] <= FT_BELL;
          pend[c][b]   <= 1'b0;
        end
    end else begin
      if (coef_we) begin
        sh[coef_chan][coef_band][coef_addr] <= coef_wdata;
        sh_ft[coef_chan][coef_band]         <= coef_ftype;
      end

      // consume pending packets for the accepted channel (all 8 words at once)
      if (in_fire) begin
        for (int b = 0; b < NUM_BANDS; b++) begin
          if (pend[x_chan][b]) begin
            for (int w = 0; w < 8; w++)
              act[x_chan][b][w] <= sh[x_chan][b][w];
            act_ft[x_chan][b] <= sh_ft[x_chan][b];
          end
        end
      end

      // commit arms pend; commit has priority over the consuming clear
      if (coef_commit) pend[coef_chan][coef_band] <= 1'b1;
      if (in_fire) begin
        for (int b = 0; b < NUM_BANDS; b++) begin
          if (pend[x_chan][b] &&
              !(coef_commit && (coef_chan == x_chan) && (coef_band == 3'(b))))
            pend[x_chan][b] <= 1'b0;
        end
      end
    end
  end

`ifdef FORMAL
`include "biquad_cascade_5band_formal.sv"
`endif

endmodule

`default_nettype wire
