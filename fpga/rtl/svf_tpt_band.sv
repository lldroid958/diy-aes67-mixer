// -----------------------------------------------------------------------------
// svf_tpt_band — Phase 1 single Simper SVF/TPT band (biquad_cascade @ 48 kHz)
//
// Contract : fpga/golden/contracts/biquad_cascade.yaml (Tier-1: bit-exact, 0 tol)
// Oracle   : fpga/golden/svf_tpt/svf_model.py :: svf_bit_accurate (frozen)
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A2/B1)
//
// Numerics (must match svf_bit_accurate bit-for-bit):
//   data  Q1.23 (24-bit signed), state Q5.43 (48-bit signed, +/-STATE_MAX)
//   coeffs Q2.COEFF_FRAC, default 33 = frozen Gate A1 value (svf_model.
//   COEFF_FRAC_DEFAULT).
//   Packet (8 words): a1, a2, g/4, k/16, dhp/16, dbp/16, dlp/16, G/16.
//   a3 is DERIVED: p4 = (((g4 * p2) << 2) + half) >> COEFF_FRAC, where p2 is
//   the ALREADY-ROUNDED a2*v3 product (reuses the multiply, per oracle).
//   Rounding: round-to-nearest, ties toward +infinity:
//     (prod + (1<<(shift-1))) >>> shift  on SIGNED operands == Python >> (floor).
//   Structural mix: hp = x43 - kv1 - v2 (kv1, v2 saturated; hp NOT saturated);
//     bell/shelf: y = x + dhp*hp + dbp*v1 + dlp*v2 (each delta term saturated
//     to STATE_MAX before the exact sum; the sum itself is NOT saturated);
//     hpf/lpf: y = G*hp / G*v2 (single saturated term).
//   Final: round_nearest(yf, 20), then symmetric clip to +/-8388607 + sat_flag.
//   Latency: exactly 1 accepted sample (bypass is delay-matched 1-sample thru,
//   sat_flag=0, recursive state frozen while bypass=1).
//
// Width proof (sandbox-audited, adversarial + 20k random packets): with
//   |coef| <= 2^(CW-1), |state| <= 2^(SW-1)-1, |x| < 2^23, every intermediate
//   (incl. (d*hp)<<4 + half) has magnitude < 2^(CW+SW+5). W = CW+SW+6 signed
//   bits therefore represent EVERY intermediate exactly: no wrap can occur
//   before an explicit saturation, matching Python big-int arithmetic.
//
// Coefficient double buffer (atomic, sample/frame boundary):
//   coef_we/coef_addr/coef_wdata/coef_ftype write the SHADOW packet only.
//   coef_commit is sampled at rising edge E; the shadow becomes effective for
//   the first sample handshake STRICTLY AFTER E (all 8 words + ftype at once).
//   Asserting commit on a frame boundary gives frame-atomic updates.
//
// Reset: synchronous active-high; clears s1, s2, y_out, sat_flag, y_valid AND
//   both coefficient buffers + pending (deterministic, X-free after deassert;
//   the all-zero packet is bit-exact unity). No initial blocks, no delays, no
//   vendor primitives. Synthesis resource/timing numbers: PENDING (AGENTS §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module svf_tpt_band #(
    parameter int unsigned FS_HZ      = 48000,  // metadata; coeffs embed fs (Phase 2: 96000)
    parameter int          COEFF_FRAC = 33      // frozen Gate A1 value (Q2.33)
) (
    input  wire  logic                     clk,
    input  wire  logic                     rst,          // synchronous, active-high

    // AXI-Stream slave — Q1.23 signed
    input  wire  logic signed [23:0]       x_in,
    input  wire  logic                     x_valid,
    output wire  logic                     x_ready,

    // AXI-Stream master — Q1.23 signed, latency = 1 accepted sample
    output logic signed [23:0]             y_out,
    output logic                           y_valid,
    input  wire  logic                     y_ready,
    output logic                           sat_flag,     // qualified by y_valid

    input  wire  logic                     bypass,       // delay-matched thru, state frozen

    // Coefficient shadow write port (8 x Q2.COEFF_FRAC) + atomic commit
    input  wire  logic                     coef_we,
    input  wire  logic [2:0]               coef_addr,    // 0:a1 1:a2 2:g4 3:k16 4:dhp16 5:dbp16 6:dlp16 7:g16
    input  wire  logic signed [COEFF_FRAC+1:0] coef_wdata,
    input  wire  logic [2:0]               coef_ftype,   // 0:bell 1:low_shelf 2:high_shelf 3:hpf 4:lpf
    input  wire  logic                     coef_commit
);

  // ---- contract-locked formats ---------------------------------------------
  localparam int DATA_FRAC  = 23;
  localparam int STATE_FRAC = 43;
  localparam int LATENCY    = 1;                    // declared exact integer latency
  localparam int DW = DATA_FRAC + 1;                // 24
  localparam int SW = STATE_FRAC + 5;               // 48
  localparam int CW = COEFF_FRAC + 2;               // 35 @ Q2.33
  localparam int W  = CW + SW + 6;                  // 89: exact signed compute domain
  localparam int OS = STATE_FRAC - DATA_FRAC;       // 20
  localparam int BLOCK_LEN_SAMPLES = FS_HZ / 1000;  // 48 @ 48 kHz, 96 @ 96 kHz (frame)

  typedef logic signed [W-1:0] wide_t;

  localparam wide_t W_ONE  = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t HALF   = W_ONE <<< (COEFF_FRAC - 1);      // 1<<(sh-1)
  localparam wide_t SMAX   = (W_ONE <<< (SW - 1)) - W_ONE;    // STATE_MAX = 2^47-1
  localparam wide_t SMIN   = -SMAX;
  localparam wide_t DMAX_W = (W_ONE <<< DATA_FRAC) - W_ONE;   // 8388607
  localparam wide_t DMIN_W = -DMAX_W;
  localparam wide_t OHALF  = W_ONE <<< (OS - 1);              // 1<<19

  localparam logic [2:0] FT_BELL = 3'd0, FT_LSHF = 3'd1, FT_HSHF = 3'd2,
                         FT_HPF  = 3'd3, FT_LPF  = 3'd4;      // 5..7 reserved -> mix

  // ---- exact signed helpers (match svf_model rounding/saturation) -----------
  function automatic wide_t rnd(input wide_t prod);
    // round-to-nearest, ties toward +inf; arithmetic (floor) shift == Python >>
    rnd = (prod + HALF) >>> COEFF_FRAC;
  endfunction

  function automatic wide_t sat_s(input wide_t v);
    if (v > SMAX)      sat_s = SMAX;
    else if (v < SMIN) sat_s = SMIN;
    else               sat_s = v;
  endfunction

  function automatic logic sat_hit(input wide_t v);
    sat_hit = (v > SMAX) || (v < SMIN);
  endfunction

  // ---- recursive state (Q5.43) ----------------------------------------------
  logic signed [SW-1:0] s1, s2;
  wide_t s1w, s2w;
  assign s1w = {{(W-SW){s1[SW-1]}}, s1};
  assign s2w = {{(W-SW){s2[SW-1]}}, s2};

  // ---- coefficient double buffer --------------------------------------------
  logic signed [CW-1:0] sh  [0:7];
  logic signed [CW-1:0] act [0:7];
  logic [2:0] sh_ft, act_ft;
  logic       pend;

  logic signed [CW-1:0] eff [0:7];
  logic [2:0] eff_ft;
  always_comb begin
    for (int i = 0; i < 8; i++) eff[i] = pend ? sh[i] : act[i];
    eff_ft = pend ? sh_ft : act_ft;
  end

  wide_t a1w, a2w, g4w, k16w, dhpw, dbpw, dlpw, g16w;
  assign a1w  = {{(W-CW){eff[0][CW-1]}}, eff[0]};
  assign a2w  = {{(W-CW){eff[1][CW-1]}}, eff[1]};
  assign g4w  = {{(W-CW){eff[2][CW-1]}}, eff[2]};
  assign k16w = {{(W-CW){eff[3][CW-1]}}, eff[3]};
  assign dhpw = {{(W-CW){eff[4][CW-1]}}, eff[4]};
  assign dbpw = {{(W-CW){eff[5][CW-1]}}, eff[5]};
  assign dlpw = {{(W-CW){eff[6][CW-1]}}, eff[6]};
  assign g16w = {{(W-CW){eff[7][CW-1]}}, eff[7]};

  // ---- input symmetric clamp (mirrors quantize_signal clip, no flag) --------
  wide_t xw, xw_c;
  assign xw = {{(W-DW){x_in[DW-1]}}, x_in};
  always_comb begin
    xw_c = xw;
    if (xw == -(W_ONE <<< DATA_FRAC)) xw_c = xw + W_ONE;  // -8388608 -> -8388607
  end

  // ---- AXI-Stream 1-deep output register ------------------------------------
  logic in_fire, out_fire;
  assign x_ready  = (~y_valid) | y_ready;
  assign in_fire  = x_valid & x_ready;
  assign out_fire = y_valid & y_ready;

  // ---- combinational datapath (bit-exact transcription of svf_bit_accurate) --
  wide_t x43, v3, p1, p2, p3, p4;
  wide_t v1p, v2p, v1, v2, s1n, s2n, kv1p, kv1, hp;
  wide_t r_hp, r_bp, r_lp, r_gh, r_gl;
  wide_t pp_hp, pp_bp, pp_lp, yf, ypre, ycl;
  logic  f_v1, f_v2, f_s1, f_s2, f_kv, f_hp, f_bp, f_lp, f_mix, f_out, sat_comb;

`ifndef FORMAL
  always_comb begin
    x43 = xw_c <<< OS;
    v3  = x43 - s2w;

    p1 = rnd(a1w * s1w);
    p2 = rnd(a2w * v3);
    p3 = rnd(a2w * s1w);
    p4 = rnd((g4w * p2) <<< 2);          // a3*v3 via g*(a2*v3), p2 already rounded

    v1p = p1 + p2;            v1 = sat_s(v1p);  f_v1 = sat_hit(v1p);
    v2p = s2w + p3 + p4;      v2 = sat_s(v2p);  f_v2 = sat_hit(v2p);
    s1n = sat_s((v1 <<< 1) - s1w);        f_s1 = sat_hit((v1 <<< 1) - s1w);
    s2n = sat_s((v2 <<< 1) - s2w);        f_s2 = sat_hit((v2 <<< 1) - s2w);

    kv1p = rnd((k16w * v1) <<< 4);
    kv1  = sat_s(kv1p);                   f_kv = sat_hit(kv1p);
    hp   = x43 - kv1 - v2;                // structural identity; hp NOT saturated

    r_hp = rnd((dhpw * hp) <<< 4);  pp_hp = sat_s(r_hp);  f_hp = sat_hit(r_hp);
    r_bp = rnd((dbpw * v1) <<< 4);  pp_bp = sat_s(r_bp);  f_bp = sat_hit(r_bp);
    r_lp = rnd((dlpw * v2) <<< 4);  pp_lp = sat_s(r_lp);  f_lp = sat_hit(r_lp);
    r_gh = rnd((g16w * hp) <<< 4);
    r_gl = rnd((g16w * v2) <<< 4);

    case (eff_ft)
      FT_HPF:  begin yf = sat_s(r_gh);            f_mix = sat_hit(r_gh); end
      FT_LPF:  begin yf = sat_s(r_gl);            f_mix = sat_hit(r_gl); end
      default: begin                            // bell / shelves / reserved
        yf    = x43 + pp_hp + pp_bp + pp_lp;    // exact sum, NOT saturated
        f_mix = f_hp | f_bp | f_lp;
      end
    endcase

    ypre  = (yf + OHALF) >>> OS;                // round_nearest(yf, 20)
    ycl   = (ypre > DMAX_W) ? DMAX_W : (ypre < DMIN_W) ? DMIN_W : ypre;
    f_out = (ypre > DMAX_W) || (ypre < DMIN_W);

    sat_comb = f_v1 | f_v2 | f_s1 | f_s2 | f_kv | f_mix | f_out;
  end
`else
  // Control-plane formal abstracts the 89-bit arithmetic datapath (owned by
  // Tier-1 bit-exact scoreboard) so SMT proves control for ALL math outputs.
  // NOTE: arithmetic intermediates (x43, v3, p1..p4, v1, v2, kv1, hp, r_*,
  // pp_*, yf, ypre, f_v1..f_out) are UNDRIVEN under FORMAL — do not assert on
  // them, and state-value invariants (e.g. |s1| <= STATE_MAX) are not provable
  // under this abstraction.
  (* anyseq *) logic signed [DW-1:0] f_ycl_sym;
  (* anyseq *) logic signed [SW-1:0] f_s1n_sym, f_s2n_sym;
  (* anyseq *) logic                 f_sat_sym;
  always_comb begin
    ycl      = {{(W-DW){f_ycl_sym[DW-1]}}, f_ycl_sym};
    s1n      = {{(W-SW){f_s1n_sym[SW-1]}}, f_s1n_sym};
    s2n      = {{(W-SW){f_s2n_sym[SW-1]}}, f_s2n_sym};
    sat_comb = f_sat_sym;
  end
`endif

  // ---- stream register + state update (latency = 1 accepted sample) ---------
  always_ff @(posedge clk) begin
    if (rst) begin
      s1       <= '0;
      s2       <= '0;
      y_out    <= '0;
      sat_flag <= 1'b0;
      y_valid  <= 1'b0;
    end else if (in_fire) begin
      y_valid <= 1'b1;
      if (bypass) begin
        y_out    <= xw_c[DW-1:0];   // delay-matched thru; state frozen
        sat_flag <= 1'b0;
      end else begin
        y_out    <= ycl[DW-1:0];
        sat_flag <= sat_comb;
        s1       <= s1n[SW-1:0];    // saturated values fit SW bits exactly
        s2       <= s2n[SW-1:0];
      end
    end else if (out_fire) begin
      y_valid <= 1'b0;
    end
  end

  // ---- coefficient shadow writes + atomic commit at sample boundary ---------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 0; i < 8; i++) begin
        sh[i]  <= '0;
        act[i] <= '0;
      end
      sh_ft  <= FT_BELL;
      act_ft <= FT_BELL;
      pend   <= 1'b0;
    end else begin
      if (coef_we) begin
        sh[coef_addr] <= coef_wdata;
        sh_ft         <= coef_ftype;
      end
      if (in_fire && pend) begin          // atomic: all 8 words + ftype at once
        for (int i = 0; i < 8; i++) act[i] <= sh[i];
        act_ft <= sh_ft;
      end
      if (coef_commit)                    // commit has priority over clear
        pend <= 1'b1;
      else if (in_fire && pend)
        pend <= 1'b0;
    end
  end

`ifdef FORMAL
`include "svf_tpt_band_formal.sv"
`endif

endmodule

`default_nettype wire
