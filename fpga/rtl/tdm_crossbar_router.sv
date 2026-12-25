// -----------------------------------------------------------------------------
// tdm_crossbar_router — Phase 1 non-blocking N_SRC x N_DST crosspoint router
//                       (Pilot Module 3, AES67 Level A bring-up @ 48 kHz).
//
// Contract : fpga/golden/contracts/tdm_crossbar_router.yaml (frozen_gate_a1_passed;
//            Tier-1: RTL vs crossbar_bit_accurate, BIT-EXACT, 0 tolerance)
// Oracle   : fpga/golden/tdm_crossbar/crossbar_model.py :: crossbar_bit_accurate
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A2/B1, §4 LTI +
//            Time-Varying Control)
//
// Numerics (must match crossbar_bit_accurate bit-for-bit):
//   data Q1.23 (24-bit signed, symmetric +/-8388607), crosspoint gain Q2.30
//   (32-bit word, 0 = mute, 2^30 = unity EXACT, max 2^31-1 = +6.02 dB).
//   Product Q1.23 x Q2.30 -> Q3.53 EXACT (56-bit), round-to-nearest (ties toward
//   +inf) >>15 -> Q9.38 per-product site; accumulator Q9.38 (48-bit signed ==
//   DSP48E1 P width), EXACT integer sum, order-independent (contract L1 bound
//   K_max*g_max*FS = 232 < 512 => never overflows, no intermediate saturation).
//   SINGLE per-dst output rounding site >>15, symmetric saturate +/-8388607
//   with per-output sat_flag. Unity is STRUCTURAL: g_q == 2^30 makes every
//   shift exact => unity crosspoint = bit-exact wire, all-unity bus = exact sum.
//   DSP48E1 split (contract gain_split_dsp48e1): 32-bit gain = 18-bit hi +
//   14-bit lo, coded as the EXACT identity g*x = ((g_hi*x)<<14) + g_lo*x with
//   g_hi = g>>>14 (arithmetic floor), g_lo = g-(g_hi<<14) in [0,16383].
//   24-bit data fits the 25-bit A port; hi-18 / lo-14 fit the 18-bit B port
//   => 2x DSP48E1 per active crosspoint.
//
// Interface: frame-parallel AXI-Stream. One beat = one full sample frame:
//   x_in  [N_SRC*24-1:0] : src s Q1.23 word at bits [24*s +: 24] (src0 = LSBs)
//   y_out [N_DST*24-1:0] : dst d Q1.23 word at bits [24*d +: 24]
//   sat_flag[d] qualified by y_valid. TDM8 slot pack/unpack (24-bit left-
//   justified in 32-bit slots, low 8 bits 0) belongs to the framing WRAPPER
//   (model tdm8_pack/unpack, Tier-2 verified); the core keeps latency 1 sample.
//
// Latency declaration (Tier-1 aligns by SAMPLE INDEX, never wall-clock):
//   Algorithmic latency = EXACTLY 1 sample (frame): output beat j is computed
//   from input frame j (== model y_q[j+1]). Additive RTL pipeline latency =
//   N_DST*N_SRC*SEQ_CYCLES_PER_MAC + 2 clk cycles per frame (single shared
//   crosspoint MAC, dst-major). These cycles add NO sample-index shift.
//   Pilot 32x32 @ SEQ=1: 1026 cycles/frame <= 2048 (48k) / 1536 (96k) budget.
//   Production 116x116 needs per-dst MAC lanes (Phase 2 scaling; 116*2 DSP).
//
// Route table (contract control):
//   route_we/route_dst/route_src/route_wdata write the SHADOW table ANY cycle
//   (words clamped to [0, 2^31-1], mirroring quantize_gains' clip).
//   route_commit is sampled at rising edge E (pend<=1, commit has priority);
//   the shadow becomes effective for the FIRST frame acceptance STRICTLY AFTER
//   E — ALL dsts swap in ONE cycle (atomic double buffer). A shadow write
//   completing during frame f is therefore active for frame f+1
//   (commit_latency_frames_max = 1). A write in the same cycle as the swap
//   lands in the NEXT shadow (host completes writes before commit).
//   FIRST commit after reset = reset load, applied WITHOUT ramp (model
//   Commit(0)). Later commits crossfade in the GAIN-WORD domain (never dB,
//   never raw pointer swap): k=1 on the commit frame, k advances per frame,
//   word = g_prev + floor((2*(g_act-g_prev)*k + RAMP) / (2*RAMP))  [round-to-
//   nearest, ties +inf, == model ramp_word], settled (k=0 => exact target)
//   from frame c+RAMP-1 on. Endpoint EXACT; removed crosspoints reach exact 0;
//   untouched words (g_prev==g_act) are CONSTANT through the commit.
//   Host must coalesce updates: commit spacing >= RAMP_SAMPLES frames (the
//   model asserts this; ramp restarts from the previous TARGET by contract).
//   RAMP_SAMPLES: 96 @ 48k / 192 @ 96k (2.0 ms), watchdog mode 4 @ 96k.
//   RAMP_SAMPLES <= 1 disables the crossfade (instant, model ramp<=1 path).
//   hard_mute: explicit emergency mode ONLY — zeroes the output frame + flags
//   at frame completion (deterministic); table/ramp state keeps advancing.
//
// Reset: synchronous active-high; clears active + prev + shadow tables (all-
//   zero mute), x_frame, sequencer, ramp counter, loaded/pend, accumulator,
//   output register + flags (deterministic, X-free after deassert). No initial
//   blocks, no delays, no vendor primitives. Synthesis resource/timing: PENDING
//   (AGENTS §2.1). Route words are RUNTIME streams — constant folding forbidden.
// -----------------------------------------------------------------------------
`default_nettype none

module tdm_crossbar_router #(
    parameter int unsigned N_SRC              = 32,     // pilot 32; production 116
    parameter int unsigned N_DST              = 32,
    parameter int unsigned RAMP_SAMPLES       = 96,     // 96 @ 48k, 192 @ 96k, watchdog 4
    parameter int unsigned SEQ_CYCLES_PER_MAC = 1,      // folding dwell per crosspoint (>=1)
    parameter int unsigned FS_HZ              = 48000   // metadata (Phase 2: 96000)
) (
    input  wire  logic clk,
    input  wire  logic rst,                             // synchronous, active-high

    // AXI-Stream slave — one beat = one full Q1.23 frame (src s at [24*s +: 24])
    input  wire  logic [N_SRC*24-1:0] x_in,
    input  wire  logic                x_valid,
    output wire  logic                x_ready,

    // AXI-Stream master — one beat = one full Q1.23 frame, latency = 1 sample
    output logic [N_DST*24-1:0]       y_out,
    output logic [N_DST-1:0]          sat_flag,         // per-dst, qualified by y_valid
    output logic                      y_valid,
    input  wire  logic                y_ready,

    input  wire  logic                hard_mute,        // emergency zero (NOT default path)

    // Route shadow write port (Q2.30 words) + atomic frame-boundary commit
    input  wire  logic                route_we,
    input  wire  logic [(N_DST>1?$clog2(N_DST):1)-1:0] route_dst,
    input  wire  logic [(N_SRC>1?$clog2(N_SRC):1)-1:0] route_src,
    input  wire  logic [31:0]         route_wdata,
    input  wire  logic                route_commit
);

  // ---- contract-locked formats ---------------------------------------------
  localparam int DATA_FRAC  = 23;
  localparam int GAIN_FRAC  = 30;
  localparam int ACC_FRAC   = 38;
  localparam int PROD_SHIFT = 15;                     // 23 + 30 - 38
  localparam int OUT_SHIFT  = 15;                     // 38 - 23
  localparam int LATENCY    = 1;                      // declared exact sample latency
  localparam int DW = DATA_FRAC + 1;                  // 24
  localparam int GW = GAIN_FRAC + 2;                  // 32
  localparam int AW = ACC_FRAC + 10;                  // 48 (Q9.38)
  localparam int W  = 56;                             // exact Q3.53 product domain
  localparam int SEQ = SEQ_CYCLES_PER_MAC;
  localparam int SRCW = (N_SRC > 1) ? $clog2(N_SRC) : 1;
  localparam int DSTW = (N_DST > 1) ? $clog2(N_DST) : 1;
  localparam int CCW  = (SEQ  > 1) ? $clog2(SEQ)  : 1;
  localparam int KW   = (RAMP_SAMPLES > 2) ? $clog2(RAMP_SAMPLES) : 1;
  localparam int RW   = 34 + KW;                      // ramp numerator domain
  localparam int DEN  = 2 * RAMP_SAMPLES;             // constant divisor (>0)
  localparam logic RAMP_EN = (RAMP_SAMPLES > 1);
  localparam int BLOCK_LEN_SAMPLES = FS_HZ / 1000;    // 48 @ 48k, 96 @ 96k (metadata)

  typedef logic signed [W-1:0]  wide_t;
  typedef logic signed [RW-1:0] ramp_t;

  localparam wide_t W_ONE  = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t DMAX_W = (W_ONE <<< DATA_FRAC) - W_ONE;   // 8388607
  localparam wide_t DMIN_W = -DMAX_W;
  localparam wide_t PHALF  = W_ONE <<< (PROD_SHIFT - 1);      // 1<<14
  localparam wide_t OHALF  = W_ONE <<< (OUT_SHIFT - 1);       // 1<<14
  localparam ramp_t RAMP_W = RW'(RAMP_SAMPLES);

  localparam logic [SRCW-1:0] SRC_LAST = SRCW'(N_SRC - 1);
  localparam logic [DSTW-1:0] DST_LAST = DSTW'(N_DST - 1);
  localparam logic [CCW-1:0]  CC_LAST  = CCW'(SEQ - 1);
  localparam logic [KW-1:0]   K_ONE    = 1;
  localparam logic [KW-1:0]   K_LAST   = KW'(RAMP_EN ? (RAMP_SAMPLES - 1) : 0);

  localparam logic S_IDLE = 1'b0, S_RUN = 1'b1;

  // ---- exact floor division by the CONSTANT 2*RAMP (== Python //) -----------
  // SV '/' truncates toward zero; adjust to floor for negative numerators.
  // No `return` (Yosys read -formal compatibility): assign the function name.
  function automatic ramp_t ramp_div(input ramp_t num);
    ramp_t t, r;
    begin
      t = num / RW'(DEN);
      r = num % RW'(DEN);
      ramp_div = (num < 0 && r != 0) ? t - 1 : t;
    end
  endfunction

  // ---- state ----------------------------------------------------------------
  logic [31:0] g_act  [0:N_DST-1][0:N_SRC-1];   // active TARGET words (Q2.30)
  logic [31:0] g_prev [0:N_DST-1][0:N_SRC-1];   // ramp-start words (previous target)
  logic [31:0] g_sh   [0:N_DST-1][0:N_SRC-1];   // shadow words (writable any cycle)
  logic signed [DW-1:0] x_frame [0:N_SRC-1];    // latched input frame (clamped)
  logic signed [DW-1:0] y_work  [0:N_DST-1];    // per-dst results during RUN
  logic                 sat_work[0:N_DST-1];
  logic        state, loaded, pend;
  logic [DSTW-1:0] d;
  logic [SRCW-1:0] s;
  logic [CCW-1:0]  ccnt;
  logic [KW-1:0]   k;                           // 0 = settled, 1..RAMP-1 = ramping
  logic signed [AW-1:0] acc;                    // Q9.38 accumulator (per dst)

  // ---- handshake --------------------------------------------------------------
  logic in_fire, out_fire;
  assign x_ready  = (state == S_IDLE) & ((~y_valid) | y_ready);
  assign in_fire  = x_valid & x_ready;
  assign out_fire = y_valid & y_ready;

  wire logic seq_done = (state == S_RUN) && (ccnt == CC_LAST)
                        && (s == SRC_LAST) && (d == DST_LAST);

  // ramp counter advance (settles to 0 => EXACT target words, endpoint exact)
  wire logic [KW-1:0] k_next =
      (!RAMP_EN || k == {KW{1'b0}}) ? {KW{1'b0}} :
      (k >= K_LAST)                 ? {KW{1'b0}} : k + 1'b1;

  // ---- input symmetric clamp (mirrors quantize_signal clip, no flag) ---------
  logic signed [DW-1:0] x_clamped [0:N_SRC-1];
  always_comb begin
    for (int ss = 0; ss < N_SRC; ss++) begin
      x_clamped[ss] = x_in[ss*DW +: DW];
      if (x_in[ss*DW +: DW] == 24'sh800000) x_clamped[ss] = 24'sh800001;
    end
  end

  // ---- effective gain word for crosspoint (d,s): linear gain-word crossfade --
  logic signed [32:0] g0s, g1s, d33;
  ramp_t d_w, k_w, rnum, eff_w;
  logic [31:0] g_eff;
  always_comb begin
    g0s = {1'b0, g_prev[d][s]};
    g1s = {1'b0, g_act[d][s]};
    d33 = g1s - g0s;
    d_w = {{(RW-33){d33[32]}}, d33};
    k_w = {{(RW-KW){1'b0}}, k};
    rnum  = (d_w <<< 1) * k_w + RAMP_W;          // 2*d*k + RAMP (exact, RW bits)
    eff_w = RW'(g0s) + ramp_div(rnum);                // g0 + round_nearest(d*k, RAMP)
    if (k == {KW{1'b0}} || !RAMP_EN) g_eff = g_act[d][s];
    else                             g_eff = eff_w[31:0];
  end

  // ---- shared crosspoint MAC (bit-exact transcription of crossbar_bit_accurate)
  wide_t xw, g_hi, g_lo, prod, pr_w, acc_tot, y_pre;
  logic signed [DW-1:0] y_final;
  logic sat_final;

`ifndef FORMAL
  always_comb begin
    xw   = {{(W-DW){x_frame[s][DW-1]}}, x_frame[s]};
    g_hi = W'($signed(g_eff)) >>> 14;                 // 18-bit signed (arithmetic floor)
    g_lo = W'($signed(g_eff)) - (g_hi <<< 14);        // 14-bit unsigned 0..16383 (exact)
    prod = ((g_hi * xw) <<< 14) + (g_lo * xw);    // == g_eff*x, 2x DSP48E1 split
    pr_w = (prod + PHALF) >>> PROD_SHIFT;         // per-product round site -> Q9.38
    acc_tot = ((s == {SRCW{1'b0}}) ? wide_t'(0)
                                   : {{(W-AW){acc[AW-1]}}, acc}) + pr_w; // exact sum
    y_pre = (acc_tot + OHALF) >>> OUT_SHIFT;      // SINGLE per-dst output round site
    y_final = (y_pre > DMAX_W) ? DMAX_W[DW-1:0] :
              (y_pre < DMIN_W) ? DMIN_W[DW-1:0] : y_pre[DW-1:0];
    sat_final = (y_pre > DMAX_W) || (y_pre < DMIN_W);
  end
`else
  // Control-plane formal abstracts the 56-bit MAC/round/sat datapath (owned by
  // the Tier-1 bit-exact scoreboard) so SMT proves control for ALL arithmetic
  // outputs. The ramp gain-word math (g_eff), tables, counters, FSM stay REAL.
  (* anyseq *) logic signed [AW-1:0] f_acc_sym;
  (* anyseq *) logic signed [DW-1:0] f_y_sym;
  (* anyseq *) logic                 f_sat_sym;
  always_comb begin
    xw      = {{(W-DW){x_frame[s][DW-1]}}, x_frame[s]};
    acc_tot = {{(W-AW){f_acc_sym[AW-1]}}, f_acc_sym};
    y_final = f_y_sym;
    sat_final = f_sat_sym;
    g_hi = '0; g_lo = '0; prod = '0; pr_w = '0; y_pre = '0;
  end
`endif

  // ---- sequencer + stream register + atomic commit at frame acceptance -------
  always_ff @(posedge clk) begin
    if (rst) begin
      state    <= S_IDLE;
      loaded   <= 1'b0;
      d        <= '0;
      s        <= '0;
      ccnt     <= '0;
      k        <= '0;
      acc      <= '0;
      y_out    <= '0;
      sat_flag <= '0;
      y_valid  <= 1'b0;
      for (int dd = 0; dd < N_DST; dd++) begin
        y_work[dd]   <= '0;
        sat_work[dd] <= 1'b0;
        for (int ss = 0; ss < N_SRC; ss++) begin
          g_act[dd][ss]  <= '0;
          g_prev[dd][ss] <= '0;
        end
      end
      for (int ss = 0; ss < N_SRC; ss++) x_frame[ss] <= '0;
    end else begin
      case (state)
        S_IDLE: begin
          if (out_fire) y_valid <= 1'b0;
          if (in_fire) begin
            for (int ss = 0; ss < N_SRC; ss++) x_frame[ss] <= x_clamped[ss];
            d     <= '0;
            s     <= '0;
            ccnt  <= '0;
            state <= S_RUN;
            if (pend) begin
              // ATOMIC: ALL dsts swap table version in THIS one cycle.
              for (int dd = 0; dd < N_DST; dd++) begin
                for (int ss = 0; ss < N_SRC; ss++) begin
                  g_prev[dd][ss] <= loaded ? g_act[dd][ss] : g_sh[dd][ss];
                  g_act[dd][ss]  <= g_sh[dd][ss];
                end
              end
              loaded <= 1'b1;
              k      <= (loaded && RAMP_EN) ? K_ONE : {KW{1'b0}};  // first load: no ramp
            end
          end
        end
        S_RUN: begin
          if (ccnt == CC_LAST) begin
            acc <= acc_tot[AW-1:0];
            if (s == SRC_LAST) begin
              y_work[d]   <= y_final;
              sat_work[d] <= sat_final;
              if (d == DST_LAST) begin
                // whole output frame registered in ONE cycle (frame-atomic)
                for (int dd = 0; dd < N_DST; dd++) begin
                  y_out[dd*DW +: DW] <= hard_mute ? {DW{1'b0}}
                                        : ((dd == N_DST-1) ? y_final : y_work[dd]);
                  sat_flag[dd]       <= hard_mute ? 1'b0
                                        : ((dd == N_DST-1) ? sat_final : sat_work[dd]);
                end
                y_valid <= 1'b1;
                state   <= S_IDLE;
                k       <= k_next;
              end else begin
                d    <= d + 1'b1;
                s    <= '0;
                ccnt <= '0;
              end
            end else begin
              s    <= s + 1'b1;
              ccnt <= '0;
            end
          end else begin
            ccnt <= ccnt + 1'b1;
          end
        end
        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- shadow table: writable ANY cycle (never tears the active table) -------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int dd = 0; dd < N_DST; dd++)
        for (int ss = 0; ss < N_SRC; ss++) g_sh[dd][ss] <= '0;
    end else if (route_we) begin
      // clamp to [0, 2^31-1] == quantize_gains clip (negative gain is illegal)
      g_sh[route_dst][route_src] <= route_wdata[31] ? 32'd0 : route_wdata;
    end
  end

  // ---- commit pending flag (commit has priority over clear, SVF precedent) ---
  always_ff @(posedge clk) begin
    if (rst)               pend <= 1'b0;
    else if (route_commit) pend <= 1'b1;
    else if (in_fire && pend) pend <= 1'b0;
  end

`ifdef FORMAL
`ifndef M3A_TOP_FORMAL
  `include "crossbar_formal.sv"
`endif
`endif

endmodule

`default_nettype wire
