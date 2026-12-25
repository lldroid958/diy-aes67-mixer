// -----------------------------------------------------------------------------
// compressor_core — Phase 1 single-channel feedforward log-domain compressor
//                   (compressor @ 48 kHz bring-up; dimensioned for 96 kHz)
//
// Contract : fpga/golden/contracts/compressor.yaml (frozen_gate_a1_passed;
//            Tier-1: RTL vs comp_bit_accurate, bit-exact, 0 tolerance)
// Oracle   : fpga/golden/compressor/comp_model.py :: comp_bit_accurate (frozen)
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A2, §4 dynamic
//            nonlinear, §5 fraction-saving clean-gate technique)
//
// Numerics (must match comp_bit_accurate bit-for-bit):
//   data Q1.23 (24-bit signed, symmetric +/-8388607), GR envelope / threshold /
//   knee / makeup Q9.15 dB (25-bit signed), first-order fraction-saving residue
//   Q0.31 on BOTH recursive states (GR envelope and RMS power), RMS power Q2.46
//   (48-bit signed, exact x^2 of Q1.23), coefficients Q0.31 (beta = 1-alpha,
//   NEVER alpha; slope = 1-1/R; knee_coef = slope/(2W)), gain Q5.27 (33-bit,
//   0 .. GAIN_MAX = 2^32-1). log2/exp2 are 64-segment PWL LUTs (log2 value/slope
//   Q0.15 on mantissa [1,2); exp2 value/slope Q2.30 on fraction [0,1)).
//   K_DB = 1616142483 (Q3.28, 20*log10(2)); K_EXP = 356689313 (Q0.31,
//   log2(10)/20); silence floor -160 dB (FLOOR_Q = -5242880), exact zero state.
//   Rounding: round-to-nearest, ties toward +infinity, at EVERY quantization
//   site: (prod + (1<<(sh-1))) >>> sh on SIGNED operands == Python >> (floor).
//   Topology per oracle: detector (peak |x| or RMS one-pole on x^2) -> log2 ->
//   GMR soft/hard-knee computer -> branching ballistics on GR_dB (attack beta
//   when GR rises, release beta when GR falls) with target clamp (step never
//   crosses the static target: zero overshoot) -> exp2 gain -> y = rnd(x*g, 27)
//   -> symmetric saturate to +/-8388607 with sat_flag.
//   Residue update mirrors the oracle EXACTLY: r = prod - (step<<31); r = 0
//   when the state reaches its target (P == x^2 / GR == gs). This defeats the
//   1-LSB stall: release tails decay to EXACT zero, unity is restored
//   bit-exactly, silence produces exact zero output AND zero state.
//   Latency: exactly 1 accepted sample (registered AXI-Stream output stage).
//   Bypass: delay-matched direct thru (y = x, GR meter 0, sat_flag 0), all
//   recursive state + residues FROZEN while bypass = 1.
//
// Width proof (analytic, adversarial register ranges): with |x| < 2^23,
//   T/W/mk in Q9.15 (|.| <= 2^24), coeffs in Q0.31 (|.| <= 2^31), P < 2^46,
//   residues |r| <= 2^30 (invariant: the target clamp cannot fire for
//   |beta| <= 2^31 from a bounded residue, so r stays in [-2^30, 2^30]):
//     RMS prod  = dP*beta + r        : |.| < 2^46 * 2^31 + 2^30       < 2^77
//     knee prod = t*t*knee + half    : |t| < 2^27 -> |.| < 2^84 + 2^47 < 2^85
//     GR prod   = dg*beta + r        : |dg| < 2^34 -> |.|             < 2^65
//     gain path : mant < 2^31; e >= 5 saturates (mant<<2 >= 2^32 > GAIN_MAX),
//                 (3-e) >= 32 rounds to exact 0 (mant < 2^31) — guarded
//                 shifts, no wide shift can overflow; y prod = x*g + half < 2^55
//   W = 88 signed bits therefore represent EVERY intermediate exactly (max
//   < 2^85): no wrap can occur before an explicit clamp, matching Python
//   big-int arithmetic. State registers are contract-sized; for packets inside
//   parameter_ranges (host-generated via quantize_params) GR <= 60 dB < 2^21
//   and P < 2^46, so no state truncation ever occurs.
//
// Parameter double buffer (atomic, frame boundary):
//   param_we/param_addr/param_wdata/param_det write the SHADOW packet only.
//   Words: 0:T_q 1:W_q 2:slope_q 3:knee_q 4:beta_attack_q 5:beta_release_q
//          6:beta_rms_q 7:makeup_q. Envelope words (0,1,7) are Q9.15 values
//   sign-extended into the 32-bit write word; the datapath uses bits [24:0].
//   Coefficient words (2..6) are Q0.31. param_det: 0 = peak, 1 = rms.
//   param_commit is sampled at rising edge E; the shadow becomes effective for
//   the first sample handshake STRICTLY AFTER E (all 8 words + detector at
//   once). Asserting commit on a frame boundary gives frame-atomic updates.
//   Divisions (1/R, 1/(2W)) happen at coeff-gen time on the host, never here.
//
// Reset: synchronous active-high; clears GR envelope, BOTH residues, RMS power,
//   y_out, gr_meter, sat_flag, y_valid AND both parameter buffers + pending
//   (deterministic, X-free after deassert; the all-zero packet is bit-exact
//   unity: slope=0 -> GR=0 -> gain word exactly 2^27). No initial blocks, no
//   delays, no vendor primitives. Synthesis resource/timing: PENDING (AGENTS
//   §2.1). 96 kHz bring-up: flip FS_HZ and reload host packets (Phase 2).
// -----------------------------------------------------------------------------
`default_nettype none

module compressor_core #(
    parameter int unsigned FS_HZ = 48000   // metadata; coeffs embed fs (Phase 2: 96000)
) (
    input  wire  logic               clk,
    input  wire  logic               rst,          // synchronous, active-high

    // AXI-Stream slave — Q1.23 signed
    input  wire  logic signed [23:0] x_in,
    input  wire  logic               x_valid,
    output wire  logic               x_ready,

    // AXI-Stream master — Q1.23 signed, latency = 1 accepted sample
    output logic signed [23:0]       y_out,
    output logic                     y_valid,
    input  wire  logic               y_ready,
    output logic                     sat_flag,     // qualified by y_valid
    output logic signed [24:0]       gr_meter,     // Q9.15 dB GR, aligned with y_out

    input  wire  logic               bypass,       // delay-matched thru, state frozen

    // Parameter shadow write port (8 words + detector) + atomic commit
    input  wire  logic               param_we,
    input  wire  logic [2:0]         param_addr,   // 0:T 1:W 2:slope 3:knee 4:bA 5:bR 6:bRMS 7:mk
    input  wire  logic signed [31:0] param_wdata,  // Q0.31 coeffs; Q9.15 words sign-extended
    input  wire  logic               param_det,    // 0:peak 1:rms (written with each we)
    input  wire  logic               param_commit
);

  // ---- contract-locked formats ---------------------------------------------
  localparam int DATA_FRAC  = 23;
  localparam int GR_FRAC    = 15;
  localparam int COEFF_FRAC = 31;
  localparam int RMS_FRAC   = 46;
  localparam int GAIN_FRAC  = 27;
  localparam int LOG_FRAC   = 15;
  localparam int EXP_FRAC   = 30;
  localparam int LATENCY    = 1;                    // declared exact integer latency
  localparam int DW = DATA_FRAC + 1;                // 24
  localparam int EW = GR_FRAC + 10;                 // 25 (Q9.15)
  localparam int PW = RMS_FRAC + 2;                 // 48 (Q2.46)
  localparam int CW = COEFF_FRAC + 1;               // 32 (Q0.31)
  localparam int GW = GAIN_FRAC + 6;                // 33 (Q5.27)
  localparam int W  = 88;                           // exact signed compute domain
  localparam int BLOCK_LEN_SAMPLES = FS_HZ / 1000;  // 48 @ 48 kHz, 96 @ 96 kHz (frame)

  typedef logic signed [W-1:0] wide_t;

  localparam wide_t W_ONE   = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t W_ZERO  = {W{1'b0}};
  localparam wide_t DMAX_W  = (W_ONE <<< DATA_FRAC) - W_ONE;        // 8388607
  localparam wide_t DMIN_W  = -DMAX_W;
  localparam wide_t GMAX_W  = (W_ONE <<< (GAIN_FRAC + 5)) - W_ONE;  // 2^32-1
  localparam wide_t FLOOR_W = -{{(W-23){1'b0}}, 23'd5242880};       // -160 dB Q9.15
  localparam wide_t K_DB_W  = {{(W-31){1'b0}}, 31'd1616142483};     // Q3.28
  localparam wide_t K_EXP_W = {{(W-29){1'b0}}, 29'd356689313};      // Q0.31
  localparam wide_t LOP_W   = (W_ONE * DATA_FRAC) <<< LOG_FRAC;     // 23<<15
  localparam wide_t LOR_W   = (W_ONE * RMS_FRAC)  <<< LOG_FRAC;     // 46<<15

  localparam logic DET_PEAK = 1'b0, DET_RMS = 1'b1;

  // ---- exact signed helpers (match comp_model rounding/saturation) ----------
  function automatic wide_t rnd_sh(input wide_t prod, input int sh);
    // round-to-nearest, ties toward +inf; arithmetic (floor) shift == Python >>
    rnd_sh = (prod + (W_ONE <<< (sh - 1))) >>> sh;
  endfunction

  function automatic wide_t wint(input int v);
    wint = {{(W-32){v[31]}}, v};
  endfunction

  // ---- 64-segment PWL LUT case-ROMs -----------------------------------------
  // Numeric tables are emitted VERBATIM from the frozen oracle by
  // fpga/sim/gen_comp_luts.py (single source of truth; no hand-typed constants).
  // Regenerate: python3 fpga/sim/gen_comp_luts.py   (writes comp_luts.svh)
`include "comp_luts.svh"

  // log2 of a positive integer d < 2^46, result Q?.15 (mirrors comp_model.log2_lut)
  function automatic wide_t log2_lut(input wide_t d);
    int e, idx;
    wide_t mant, u, r17, prod, val;
    begin
      e = 0;
      for (int k = 0; k <= RMS_FRAC - 1; k++)   // priority encode: MSB position
        if (d[k]) e = k;
      if (e <= DATA_FRAC)
        mant = d <<< (DATA_FRAC - e);
      else
        mant = (d + (W_ONE <<< (e - DATA_FRAC - 1))) >>> (e - DATA_FRAC);
      if (mant >= (W_ONE <<< (DATA_FRAC + 1))) begin  // rounding carry into [2,4)
        e = e + 1;
        mant = W_ONE <<< DATA_FRAC;
      end
      u    = mant - (W_ONE <<< DATA_FRAC);
      idx  = 32'(u >>> (DATA_FRAC - 6));
      r17  = u & ((W_ONE <<< (DATA_FRAC - 6)) - W_ONE);
      prod = {{(W-15){1'b0}}, log_slp_f(idx)} * r17;
      val  = {{(W-15){1'b0}}, log_val_f(idx)} + rnd_sh(prod, DATA_FRAC - 6);
      log2_lut = (wint(e) <<< LOG_FRAC) + val;
    end
  endfunction

  // 2^(z/2^15) as Q5.27 gain word (mirrors comp_model.exp2_gain_lut).
  // Guards keep every shift inside the compute domain; both guarded regions
  // are provably identical to the Python big-int result after the GAIN_MAX
  // clamp: e >= 5 -> mant<<(e-3) >= 2^32 > GAIN_MAX; (3-e) >= 32 -> exact 0.
  function automatic wide_t exp2_gain(input wide_t z);
    int e, idx;
    wide_t frac, r9, prod, mant;
    begin
      e    = 32'(z >>> GR_FRAC);                     // arithmetic floor shift
      frac = z - (wint(e) <<< GR_FRAC);         // 0 .. 2^15-1
      idx  = 32'(frac >>> (GR_FRAC - 6));
      r9   = frac & ((W_ONE <<< (GR_FRAC - 6)) - W_ONE);
      prod = {{(W-32){1'b0}}, exp_slp_f(idx)} * r9;
      mant = {{(W-32){1'b0}}, exp_val_f(idx)} + rnd_sh(prod, GR_FRAC - 6);
      if (e >= (EXP_FRAC - GAIN_FRAC)) begin
        if (e >= (EXP_FRAC - GAIN_FRAC + 2))
          exp2_gain = W_ONE <<< 40;             // certainly > GAIN_MAX (clamped)
        else
          exp2_gain = mant <<< (e - (EXP_FRAC - GAIN_FRAC));
      end else if (((EXP_FRAC - GAIN_FRAC) - e) >= 32) begin
        exp2_gain = W_ZERO;                     // mant < 2^31 rounds to exact 0
      end else begin
        exp2_gain = rnd_sh(mant, (EXP_FRAC - GAIN_FRAC) - e);
      end
    end
  endfunction

  // ---- recursive state (GR Q9.15 + Q0.31 residue; RMS Q2.46 + Q0.31 residue) -
  logic signed [EW-1:0] gr_env;
  logic signed [CW-1:0] r_gr;
  logic signed [PW-1:0] p_rms;
  logic signed [CW-1:0] r_p;
  wide_t grw, r_grw, Pw, r_pw;
  assign grw   = {{(W-EW){gr_env[EW-1]}}, gr_env};
  assign r_grw = {{(W-CW){r_gr[CW-1]}}, r_gr};
  assign Pw    = {{(W-PW){p_rms[PW-1]}}, p_rms};
  assign r_pw  = {{(W-CW){r_p[CW-1]}}, r_p};

  // ---- parameter double buffer ----------------------------------------------
  logic signed [CW-1:0] sh  [0:7];
  logic signed [CW-1:0] act [0:7];
  logic sh_det, act_det;
  logic pend;

  logic signed [CW-1:0] eff [0:7];
  logic eff_det;
  always_comb begin
    for (int i = 0; i < 8; i++) eff[i] = pend ? sh[i] : act[i];
    eff_det = pend ? sh_det : act_det;
  end

  wide_t Tw, Ww, slopew, kneew, bAw, bRw, bRMSw, mkw;
  assign Tw     = {{(W-EW){eff[0][EW-1]}}, eff[0][EW-1:0]};  // Q9.15
  assign Ww     = {{(W-EW){eff[1][EW-1]}}, eff[1][EW-1:0]};  // Q9.15
  assign slopew = {{(W-CW){eff[2][CW-1]}}, eff[2]};
  assign kneew  = {{(W-CW){eff[3][CW-1]}}, eff[3]};
  assign bAw    = {{(W-CW){eff[4][CW-1]}}, eff[4]};
  assign bRw    = {{(W-CW){eff[5][CW-1]}}, eff[5]};
  assign bRMSw  = {{(W-CW){eff[6][CW-1]}}, eff[6]};
  assign mkw    = {{(W-EW){eff[7][EW-1]}}, eff[7][EW-1:0]};  // Q9.15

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

  // ---- combinational datapath (bit-exact transcription of comp_bit_accurate) -
  wide_t d_abs, x2w, dPw, prod_p, step_p, Pn, r_pn, Lw;
  wide_t ow, two_o, tw, gs_pre, gsw;
  wide_t dgw, betaw, prod_g, step_g, grn, r_grn;
  wide_t gdbw, zw, gpre, gw, ypre, ycl;
  logic  sat_comb;

`ifndef FORMAL
  always_comb begin
    // default assignments prevent Yosys proc_dlatch inference across branches
    d_abs    = W_ZERO;
    x2w      = W_ZERO;
    dPw      = W_ZERO;
    prod_p   = W_ZERO;
    step_p   = W_ZERO;
    Lw       = FLOOR_W;
    ow       = W_ZERO;
    two_o    = W_ZERO;
    tw       = W_ZERO;
    gs_pre   = W_ZERO;
    gsw      = W_ZERO;
    dgw      = W_ZERO;
    betaw    = W_ZERO;
    prod_g   = W_ZERO;
    step_g   = W_ZERO;
    gdbw     = W_ZERO;
    zw       = W_ZERO;
    gpre     = W_ZERO;
    gw       = W_ZERO;
    ypre     = W_ZERO;
    ycl      = W_ZERO;
    sat_comb = 1'b0;

    // detector: peak |x| or RMS one-pole on x^2 (fraction-saving, target clamp)
    Pn   = Pw;
    r_pn = r_pw;
    if (eff_det == DET_PEAK) begin
      d_abs = (xw_c >= 0) ? xw_c : -xw_c;
      if (d_abs == 0)
        Lw = FLOOR_W;                                       // exact silence floor
      else
        Lw = rnd_sh((log2_lut(d_abs) - LOP_W) * K_DB_W, 28);
    end else begin
      x2w = xw_c * xw_c;                                    // exact Q2.46
      dPw = x2w - Pw;
      if (dPw != 0) begin
        prod_p = dPw * bRMSw + r_pw;
        step_p = rnd_sh(prod_p, COEFF_FRAC);
        if (dPw > 0) begin
          if (step_p > dPw) step_p = dPw;                   // target clamp
        end else begin
          if (step_p < dPw) step_p = dPw;
        end
        Pn   = Pw + step_p;
        r_pn = prod_p - (step_p <<< COEFF_FRAC);            // fraction saving
        if (Pn == x2w) r_pn = W_ZERO;
      end
      if (Pn <= 0)
        Lw = FLOOR_W;
      else
        Lw = rnd_sh((log2_lut(Pn) - LOR_W) * K_DB_W, 29);   // 10*log10: >>29
    end

    // static gain computer: GMR soft/hard knee on o = L - T
    ow    = Lw - Tw;
    two_o = ow <<< 1;
    if (Ww == 0 || two_o >= Ww) begin
      gs_pre = (ow > 0) ? rnd_sh(ow * slopew, COEFF_FRAC) : W_ZERO;
    end else if (two_o <= -Ww) begin
      gs_pre = W_ZERO;
    end else begin
      tw     = two_o + Ww;
      gs_pre = rnd_sh(tw * tw * kneew, GR_FRAC + COEFF_FRAC + 2);
    end
    gsw = (gs_pre < 0) ? W_ZERO : gs_pre;

    // branching ballistics on GR_dB (attack when rising, release when falling)
    dgw   = gsw - grw;
    grn   = grw;
    r_grn = r_grw;
    if (dgw != 0) begin
      betaw  = (dgw > 0) ? bAw : bRw;
      prod_g = dgw * betaw + r_grw;
      step_g = rnd_sh(prod_g, COEFF_FRAC);
      if (dgw > 0) begin
        if (step_g > dgw) step_g = dgw;                     // zero overshoot
      end else begin
        if (step_g < dgw) step_g = dgw;
      end
      grn   = grw + step_g;
      r_grn = prod_g - (step_g <<< COEFF_FRAC);             // fraction saving
      if (grn == gsw) r_grn = W_ZERO;
    end

    // exp2 gain (makeup - GR) -> Q5.27, clamp to GAIN_MAX; output multiply
    gdbw = mkw - grn;
    zw   = rnd_sh(gdbw * K_EXP_W, COEFF_FRAC);
    gpre = exp2_gain(zw);
    gw   = (gpre > GMAX_W) ? GMAX_W : gpre;
    ypre = rnd_sh(xw_c * gw, GAIN_FRAC);                    // Q6.50 -> Q1.23
    ycl  = (ypre > DMAX_W) ? DMAX_W : (ypre < DMIN_W) ? DMIN_W : ypre;
    sat_comb = (ypre > DMAX_W) || (ypre < DMIN_W);
  end
`else
  // Control-plane formal abstracts the 88-bit arithmetic datapath (owned by
  // Tier-1 bit-exact scoreboard) so SMT proves control for ALL math outputs.
  (* anyseq *) logic signed [DW-1:0] f_ycl_sym;
  (* anyseq *) logic signed [EW-1:0] f_grn_sym;
  (* anyseq *) logic signed [CW-1:0] f_rgrn_sym, f_rpn_sym;
  (* anyseq *) logic signed [PW-1:0] f_pn_sym;
  (* anyseq *) logic                 f_sat_sym;
  always_comb begin
    ycl      = {{(W-DW){f_ycl_sym[DW-1]}}, f_ycl_sym};
    grn      = {{(W-EW){f_grn_sym[EW-1]}}, f_grn_sym};
    r_grn    = {{(W-CW){f_rgrn_sym[CW-1]}}, f_rgrn_sym};
    Pn       = {{(W-PW){f_pn_sym[PW-1]}}, f_pn_sym};
    r_pn     = {{(W-CW){f_rpn_sym[CW-1]}}, f_rpn_sym};
    sat_comb = f_sat_sym;
  end
`endif

  // ---- stream register + state update (latency = 1 accepted sample) ---------
  always_ff @(posedge clk) begin
    if (rst) begin
      gr_env   <= '0;
      r_gr     <= '0;
      p_rms    <= '0;
      r_p      <= '0;
      y_out    <= '0;
      gr_meter <= '0;
      sat_flag <= 1'b0;
      y_valid  <= 1'b0;
    end else if (in_fire) begin
      y_valid <= 1'b1;
      if (bypass) begin
        y_out    <= xw_c[DW-1:0];   // delay-matched thru; state + residues frozen
        gr_meter <= '0;
        sat_flag <= 1'b0;
      end else begin
        y_out    <= ycl[DW-1:0];
        gr_meter <= grn[EW-1:0];
        sat_flag <= sat_comb;
        gr_env   <= grn[EW-1:0];
        r_gr     <= r_grn[CW-1:0];  // residues bounded [-2^30, 2^30] (width proof)
        p_rms    <= Pn[PW-1:0];
        r_p      <= r_pn[CW-1:0];
      end
    end else if (out_fire) begin
      y_valid <= 1'b0;
    end
  end

  // ---- parameter shadow writes + atomic commit at sample/frame boundary -----
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 0; i < 8; i++) begin
        sh[i]  <= '0;
        act[i] <= '0;
      end
      sh_det  <= DET_PEAK;
      act_det <= DET_PEAK;
      pend    <= 1'b0;
    end else begin
      if (param_we) begin
        sh[param_addr] <= param_wdata;
        sh_det         <= param_det;
      end
      if (in_fire && pend) begin          // atomic: all 8 words + detector at once
        for (int i = 0; i < 8; i++) act[i] <= sh[i];
        act_det <= sh_det;
      end
      if (param_commit)                   // commit has priority over clear
        pend <= 1'b1;
      else if (in_fire && pend)
        pend <= 1'b0;
    end
  end

`ifdef FORMAL
`ifndef M3A_TOP_FORMAL
`include "compressor_core_formal.sv"
`endif
`endif

endmodule

`default_nettype wire
