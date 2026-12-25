// -----------------------------------------------------------------------------
// halfband_fir — Phase 1 linear-phase half-band FIR, WMAS 48 <-> 96 kHz bridge
//                (single frozen 47-tap prototype, two polyphase wirings).
//
// Contract : fpga/golden/contracts/halfband_fir.yaml (frozen_gate_a1_passed;
//            Tier-1: RTL vs hb_bit_accurate, bit-exact, 0 tolerance)
// Oracle   : fpga/golden/halfband_fir/hb_model.py :: hb_bit_accurate (frozen)
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A2/B1, §4 LTI)
//
// Numerics (must match hb_bit_accurate bit-for-bit):
//   data Q1.23 (24-bit signed, symmetric +/-8388607), coeffs Q1.23 (24-bit),
//   accumulator Q1.46 (48-bit signed == DSP48E1 P width). ONE rounding site at
//   the output: round-to-nearest, ties toward +inf, (acc + (1<<(sh-1))) >>> sh
//   on SIGNED operands == Python >> (floor). Symmetric saturate to +/-8388607
//   with per-output sat_flag. No intermediate rounding/saturation: the contract
//   L1 proof (derivation (3)) gives |acc| < 2^47 for the frozen prototype, so
//   accumulation order is irrelevant.
//   47-tap Type-I half-band, center index 23: h[23]=0.5 EXACTLY (hardwired
//   center SHIFT, not a MAC), h[23 +/- 2k]=0 EXACTLY (structural zeros),
//   h[23-k]=h[23+k]. 24 off-center taps fold into 12 symmetric pre-add pairs.
//   DSP48E1 split-multiply (contract coeff_split_dsp48e1): 24-bit coeff =
//   18-bit hi + 6-bit lo; 25-bit Q2.23 pre-add on the A port; 2 DSP48E1/pair.
//   The split is coded as the EXACT identity w*s = ((w_hi*s)<<6) + w_lo*s
//   with w_hi = w>>>6 (arithmetic floor), w_lo = w - (w_hi<<6) in [0,63].
//
// Modes (runtime `mode`, ONE coefficient set, contract sample_rate_policy):
//   mode=0 interp_2x (48 -> 96 kHz): per accepted x[m], emit EVEN y[2m] then
//     ODD y[2m+1]. Even = 12 pre-add pairs (taps d[11-p], d[12+p], coeff p),
//     gain 2 folded into the output shift (>>22). Odd == x_q[m-11] BIT-EXACT
//     (center 0.5 x gain 2 = wire + delay, tap d[11], no MAC, no rounding).
//   mode=1 decim_2x (96 -> 48 kHz): y[m] = sum_k h[k]*x[2m+23-k], center-
//     aligned ODD 96 kHz phase. Computed when x[t=2m+23] is accepted: center
//     sees x[2m] (shift), pairs see x[2m +/- j] (taps d[22-2p], d[24+2p],
//     coeff p), output >>23. Startup: the first 11 odd phases (m<0) are
//     suppressed; y[0] emerges on acceptance of input t=23 — this IS the exact
//     23-sample algorithmic group delay, NOT additive latency.
//
// Latency declaration (Tier-1 must align by SAMPLE INDEX, never wall-clock):
//   Algorithmic group delay = EXACTLY 23 samples @ 96 kHz (239.583 us), both
//   modes, exact linear phase. Additive RTL pipeline latency (clock cycles,
//   parameterized): a computed output is registered NUM_PAIRS*SEQ_CYCLES_PER_PAIR
//   (= 12*SEQ) clk cycles after its triggering acceptance; the interp odd phase
//   follows +1 cycle after the even handshake. These cycles add NO sample-index
//   shift; the 23-sample group delay is preserved exactly.
//
// TDM / folding: NUM_CHANNELS (default 1) scales per-channel delay line +
//   phase/fill state; samples carry x_chan / y_chan and are processed serially
//   in acceptance order (no reordering). SEQ_CYCLES_PER_PAIR (>=1) is the
//   contract folding_factor (sequencer cycles/pair); one shared multiply unit
//   is time-multiplexed over the 12 pairs. The coefficient bank is SHARED
//   (single frozen prototype for all channels/modes). x_chan MUST be <
//   NUM_CHANNELS (upstream slot allocator).
//
// Coefficients: static_frozen_prototype, constant_folding_forbidden. The 12
//   pair words are loaded via coef_we/coef_addr/coef_wdata into registers (NOT
//   localparams, so synthesis cannot constant-fold the datapath). The bank
//   resets to 0; the host/Tier-1 loads the contract quantized_words_q1_23
//   before streaming. Writes are honored ONLY while idle (state==IDLE &&
//   !y_valid) so a live bank can never tear mid-sequence. The center tap is the
//   structural 0.5 shift (hardwired, not a loaded word).
//
// Mode switching: `mode` is a static configuration input. It is committed only
//   at an idle boundary (state==IDLE && !y_valid); committing a new mode
//   synchronously FLUSHES the delay line + phase/fill counters (fresh-stream
//   semantics == the model's zero-padded record start). x_ready is gated low
//   while mode != mode_act. Do NOT toggle mode mid-record.
//
// Reset: synchronous active-high; clears delay line, phase/fill, accumulator,
//   sequencer, stream regs, mode_act AND the coefficient bank (deterministic,
//   X-free after deassert). No initial blocks, no delays, no vendor primitives.
//   Synthesis resource/timing numbers: PENDING (AGENTS §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module halfband_fir #(
    parameter int unsigned FS_HZ               = 96000,  // metadata: filter core rate
    parameter int unsigned NUM_CHANNELS        = 1,      // Phase 1 = 1; TDM fan-out
    parameter int unsigned SEQ_CYCLES_PER_PAIR = 1,      // folding factor (>=1)
    parameter int unsigned CHW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1
) (
    input  wire  logic               clk,
    input  wire  logic               rst,          // synchronous, active-high

    // AXI-Stream slave — Q1.23 signed, tagged by TDM channel slot
    input  wire  logic signed [23:0] x_in,
    input  wire  logic [CHW-1:0]     x_chan,
    input  wire  logic               x_valid,
    output wire  logic               x_ready,

    // AXI-Stream master — Q1.23 signed (interp: even then odd per input)
    output logic signed [23:0]       y_out,
    output logic [CHW-1:0]           y_chan,
    output logic                     y_valid,
    input  wire  logic               y_ready,
    output logic                     sat_flag,     // qualified by y_valid

    input  wire  logic               mode,         // 0:interp_2x  1:decim_2x

    // Coefficient load port (12 x Q1.23 pair words; idle-only writes)
    input  wire  logic               coef_we,
    input  wire  logic [3:0]         coef_addr,    // 0..11 (PAIR_OFFSETS order)
    input  wire  logic signed [23:0] coef_wdata
);

  // ---- contract-locked formats ---------------------------------------------
  localparam int DATA_FRAC  = 23;
  localparam int ACC_FRAC   = 46;
  localparam int COEFF_FRAC = 23;
  localparam int NTAPS      = 47;
  localparam int CENTER     = 23;
  localparam int NUM_PAIRS  = 12;
  localparam int ODD_DELAY  = 11;                 // (CENTER-1)/2 @ 48 kHz
  localparam int LATENCY_96K = 23;                // exact algorithmic group delay
  localparam int DW = DATA_FRAC + 1;              // 24
  localparam int AW = ACC_FRAC + 2;               // 48 (Q1.46)
  localparam int W  = 52;                         // exact signed compute domain
  localparam int SEQ = SEQ_CYCLES_PER_PAIR;
  localparam int CCW = (SEQ > 1) ? $clog2(SEQ) : 1;
  localparam int SEQ_LATENCY = NUM_PAIRS * SEQ;   // additive cycles/computed output
  localparam int BLOCK_LEN_SAMPLES = FS_HZ / 1000;

  typedef logic signed [W-1:0] wide_t;

  localparam wide_t W_ONE  = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t DMAX_W = (W_ONE <<< DATA_FRAC) - W_ONE;   // 8388607
  localparam wide_t DMIN_W = -DMAX_W;
  localparam logic [CCW-1:0] CC_LAST = CCW'(SEQ - 1);

  localparam logic [1:0] S_IDLE = 2'd0, S_RUN = 2'd1, S_ODD = 2'd2;
  localparam logic MODE_INTERP = 1'b0, MODE_DECIM = 1'b1;

  // ---- exact signed helpers -------------------------------------------------
  function automatic wide_t cx24(input logic signed [DW-1:0] v);
    cx24 = {{(W-DW){v[DW-1]}}, v};
  endfunction
  function automatic wide_t sx48(input logic signed [AW-1:0] v);
    sx48 = {{(W-AW){v[AW-1]}}, v};
  endfunction

  // ---- per-channel delay line + phase/fill; shared coefficient bank ---------
  logic signed [DW-1:0] dl      [0:NUM_CHANNELS-1][0:NTAPS-1];
  logic                 ph_arr  [0:NUM_CHANNELS-1];
  logic [4:0]           fill_arr[0:NUM_CHANNELS-1];   // saturating 0..24
  logic signed [DW-1:0] coeff   [0:NUM_PAIRS-1];

  // ---- sequencer / stream state --------------------------------------------
  logic [1:0]           state;
  logic                 mode_act;
  logic [3:0]           p;          // pair index 0..11
  logic [CCW-1:0]       ccnt;       // folding dwell 0..SEQ-1
  logic signed [AW-1:0] acc;        // Q1.46 accumulator
  logic [CHW-1:0]       chan_work;

  // ---- handshake ------------------------------------------------------------
  logic in_fire, out_fire;
  assign x_ready  = (state == S_IDLE) & ((~y_valid) | y_ready) & (mode == mode_act);
  assign in_fire  = x_valid & x_ready;
  assign out_fire = y_valid & y_ready;

  // input symmetric clamp (mirrors quantize_signal clip, no flag)
  wire logic signed [DW-1:0] x_clamped =
      (x_in == 24'sh800000) ? 24'sh800001 : x_in;

  // decim emit trigger: odd input phase AND startup fill complete (old ph/fill)
  wire logic emit_trig = (mode_act == MODE_INTERP) ||
                         (ph_arr[x_chan] && (fill_arr[x_chan] >= 5'd23));
  wire logic seq_done  = (state == S_RUN) && (p == 4'd11) && (ccnt == CC_LAST);

  // center term uses PRE-push dl[x_chan][22] == post-push dl[23] == x[2m]
  wire wide_t center_w = cx24(dl[x_chan][22]) <<< (ACC_FRAC - 1 - DATA_FRAC); // <<22
  // interp odd phase: exact wire+delay tap (post-push d[11] == x[m-11])
  wire logic signed [DW-1:0] odd_tap = dl[chan_work][ODD_DELAY];

  // ---- tap indexing (control plane: real in BOTH synth and formal) ----------
  int ia, ib;
  always_comb begin
    if (mode_act == MODE_INTERP) begin
      ia = 11 - int'(p);          // 0..11
      ib = 12 + int'(p);          // 12..23
    end else begin
      ia = 22 - 2 * int'(p);      // 0..22
      ib = 24 + 2 * int'(p);      // 24..46
    end
  end

  // ---- shared MAC datapath (bit-exact transcription of hb_bit_accurate) -----
  wide_t preadd, cw, whi, wlo, prod, acc_tot, ypre;
  int sh;
  logic signed [DW-1:0] y_final;
  logic sat_final;

`ifndef FORMAL
  always_comb begin
    preadd  = cx24(dl[chan_work][ia]) + cx24(dl[chan_work][ib]); // Q2.23, 25-bit
    cw      = cx24(coeff[p]);
    whi     = cw >>> 6;                       // 18-bit signed (arithmetic floor)
    wlo     = cw - (whi <<< 6);               // 6-bit unsigned, 0..63 (exact)
    prod    = ((whi * preadd) <<< 6) + (wlo * preadd);  // == cw*preadd, DSP48E1 split
    acc_tot = sx48(acc) + prod;               // exact, no intermediate rounding
    sh      = (mode_act == MODE_INTERP) ? 22 : 23;    // interp gain 2 folded
    ypre    = (acc_tot + (W_ONE <<< (sh - 1))) >>> sh; // single round-to-nearest
    y_final = (ypre > DMAX_W) ? DMAX_W[DW-1:0] :
              (ypre < DMIN_W) ? DMIN_W[DW-1:0] : ypre[DW-1:0];
    sat_final = (ypre > DMAX_W) || (ypre < DMIN_W);
  end
`else
  // Control-plane formal abstracts the 52-bit MAC/round datapath (owned by the
  // Tier-1 bit-exact scoreboard) so SMT proves control for ALL arithmetic
  // outputs. Tap indices (ia/ib), the delay line, counters and FSM stay REAL.
  (* anyseq *) logic signed [DW-1:0] f_y_sym;
  (* anyseq *) logic                 f_sat_sym;
  (* anyseq *) logic signed [AW-1:0] f_acc_sym;
  always_comb begin
    y_final   = f_y_sym;
    sat_final = f_sat_sym;
    acc_tot   = {{(W-AW){f_acc_sym[AW-1]}}, f_acc_sym};
    preadd = '0; cw = '0; whi = '0; wlo = '0; prod = '0; ypre = '0; sh = 0;
  end
`endif

  // ---- sequencer + stream register + delay-line push ------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state     <= S_IDLE;
      mode_act  <= MODE_INTERP;
      p         <= 4'd0;
      ccnt      <= '0;
      acc       <= '0;
      chan_work <= '0;
      y_out     <= '0;
      y_chan    <= '0;
      y_valid   <= 1'b0;
      sat_flag  <= 1'b0;
      for (int c = 0; c < NUM_CHANNELS; c++) begin
        ph_arr[c]   <= 1'b0;
        fill_arr[c] <= 5'd0;
        for (int k = 0; k < NTAPS; k++) dl[c][k] <= '0;
      end
    end else begin
      case (state)
        S_IDLE: begin
          if (out_fire) y_valid <= 1'b0;
          if (!y_valid && (mode != mode_act)) begin
            // atomic mode commit at idle: flush delay line + phase/fill
            mode_act <= mode;
            acc      <= '0;
            p        <= 4'd0;
            ccnt     <= '0;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
              ph_arr[c]   <= 1'b0;
              fill_arr[c] <= 5'd0;
              for (int k = 0; k < NTAPS; k++) dl[c][k] <= '0;
            end
          end else if (in_fire) begin
            dl[x_chan][0] <= x_clamped;
            for (int k = 1; k < NTAPS; k++) dl[x_chan][k] <= dl[x_chan][k-1];
            chan_work <= x_chan;
            ph_arr[x_chan] <= ~ph_arr[x_chan];
            if (fill_arr[x_chan] < 5'd24) fill_arr[x_chan] <= fill_arr[x_chan] + 5'd1;
            if (emit_trig) begin
              acc <= (mode_act == MODE_DECIM) ? center_w[AW-1:0] : '0;
              p   <= 4'd0;
              ccnt <= '0;
              state <= S_RUN;
            end
          end
        end
        S_RUN: begin
          if (ccnt == CC_LAST) begin
            acc <= acc_tot[AW-1:0];
            if (p == 4'd11) begin
              y_out    <= y_final;
              sat_flag <= sat_final;
              y_chan   <= chan_work;
              y_valid  <= 1'b1;
              state    <= (mode_act == MODE_INTERP) ? S_ODD : S_IDLE;
            end else begin
              p    <= p + 4'd1;
              ccnt <= '0;
            end
          end else begin
            ccnt <= ccnt + 1'b1;
          end
        end
        S_ODD: begin
          if (out_fire) begin
            y_out    <= odd_tap;     // interp odd == x[m-11], bit-exact wire
            sat_flag <= 1'b0;
            y_chan   <= chan_work;
            y_valid  <= 1'b1;
            state    <= S_IDLE;
          end
        end
        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- coefficient bank (idle-only writes; never tears mid-sequence) --------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int w = 0; w < NUM_PAIRS; w++) coeff[w] <= '0;
    end else if (coef_we && (state == S_IDLE) && !y_valid) begin
      coeff[coef_addr] <= coef_wdata;
    end
  end

`ifdef FORMAL
  `include "halfband_fir_formal.sv"
`endif

endmodule

`default_nettype wire
