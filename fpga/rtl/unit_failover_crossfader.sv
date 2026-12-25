// -----------------------------------------------------------------------------
// unit_failover_crossfader -- GAP-12 (M4 redundancy) glitch-free wet/backup
//   (primary/secondary) crossfader FSM. Switches on heartbeat timeout using a
//   fixed N-sample linear ramp (N = 1<<XFADE_SHIFT, default 4 == params/
//   fpga_and_latency.yaml watchdog_crossfade_samples: 4), with configurable
//   hold-off hysteresis and manual-reset (latch) vs. auto-recover mode.
//
// Style: matches fpga/rtl/tdm_crossbar_router.sv -- synchronous active-high rst,
//   single clock, zero vendor primitives, no initial blocks / delays, functions
//   assign the function name (Yosys read -formal compatible), `default_nettype
//   none/wire guard. Numerics: Q1.23 signed, SINGLE round-to-nearest (ties toward
//   +inf) output site >>XFADE_SHIFT, symmetric saturate [-8388607,+8388607]
//   (PR #36). -8388608 never leaks out.
//
// Crossfade invariant: w_pri = N - xfade_pos, w_bak = xfade_pos, so
//   w_pri + w_bak == N at EVERY sample step. out = round((pri*w_pri + bak*w_bak)
//   / N). When pri_in == bak_in the division is EXACT (x*N/N == x) => 0-LSB step
//   discontinuity across the whole ramp; endpoints (pos 0 / N) are exact
//   passthrough of pri / bak (then clamped). xfade_pos advances by at most 1 per
//   sample_en (never teleports); audio_out holds between sample_en strobes.
//
// FSM (sample-domain; pos changes only on sample_en):
//   S_PRI    : pos 0, primary. want_backup (force | hb timeout | latched fault)
//              -> first ramp step toward backup.
//   S_TO_BAK : pos++ each sample_en until N -> S_BAK (ramp always completes).
//   S_BAK    : pos N, backup. Exit to S_TO_PRI when !force & !hb_expired &
//              (auto_recover ? hold-off satisfied : fault cleared by clear_fault).
//   S_TO_PRI : pos-- each sample_en until 0 -> S_PRI (clears fault on completion).
//              A live fault (force | hb timeout) mid-ramp reverses to S_TO_BAK
//              from the current pos (still single-step). The sticky fault_latched
//              alone does NOT reverse a recovery (it clears on completion).
//
// Watchdog: hb_cnt counts clk cycles since last pri_hb, saturates at
//   HB_TIMEOUT_CYCLES => hb_expired. Recovery hold-off: hold_cnt counts healthy
//   sample_en strobes in S_BAK (hb alive, !force); any hb re-expiry / force resets
//   it (hysteresis: a brief glitch restarts the full RECOVER_HOLD_SAMPLES wait).
//
// fault_latched: set on hb timeout or force_backup (set dominant over clear);
//   cleared by clear_fault pulse or auto-recovery completion. active_is_backup
//   asserts when fully faded to backup (pos == N). clear_fault while the primary
//   is still dead clears the latch but hb_expired immediately re-sets it (cannot
//   recover a dead primary).
//
// Latency: audio_out is the registered mix of the pos value present at the
//   sample_en strobe; the ramp takes effect starting the sample AFTER the trigger
//   (N sample_en strobes from pos 0 to N). Synthesis resource/timing: PENDING.
// -----------------------------------------------------------------------------
`default_nettype none

module unit_failover_crossfader #(
    parameter int unsigned DATA_W               = 24,
    parameter int unsigned XFADE_SHIFT          = 2,     // N = 1<<2 = 4 samples
    parameter int unsigned HB_TIMEOUT_CYCLES    = 1024,
    parameter int unsigned RECOVER_HOLD_SAMPLES = 16
) (
    input  wire  logic                     clk,
    input  wire  logic                     rst,           // synchronous, active-high
    input  wire  logic                     sample_en,     // 1-cycle strobe / audio sample
    input  wire  logic signed [DATA_W-1:0] pri_in,
    input  wire  logic signed [DATA_W-1:0] bak_in,
    input  wire  logic                     pri_hb,        // primary heartbeat pulse
    input  wire  logic                     force_backup,  // manual override (highest prio)
    input  wire  logic                     auto_recover,  // 1 = auto, 0 = latch/manual
    input  wire  logic                     clear_fault,   // manual fault acknowledge
    output logic signed [DATA_W-1:0]       audio_out,
    output logic                           active_is_backup,
    output logic                           fault_latched,
    output logic [XFADE_SHIFT:0]           xfade_pos      // 0..N
);

  localparam int XFADE_SAMPLES = (1 << XFADE_SHIFT);
  localparam int POS_W  = XFADE_SHIFT + 1;
  localparam int HB_W   = (HB_TIMEOUT_CYCLES    > 1) ? $clog2(HB_TIMEOUT_CYCLES    + 1) : 1;
  localparam int HOLD_W = (RECOVER_HOLD_SAMPLES > 1) ? $clog2(RECOVER_HOLD_SAMPLES + 1) : 1;
  localparam int MIX_W  = DATA_W + XFADE_SHIFT + 3;

  typedef logic signed [MIX_W-1:0]        mix_t;   // wide signed mix domain
  typedef logic signed [XFADE_SHIFT+1:0]  wt_t;    // weight 0..N (shift+2 bits signed)
  typedef logic        [XFADE_SHIFT:0]    pos_t;   // xfade_pos domain

  localparam logic signed [DATA_W-1:0] SYM_MAX = {1'b0, {(DATA_W-1){1'b1}}};  // +8388607
  localparam logic signed [DATA_W-1:0] SYM_MIN = -SYM_MAX;                    // -8388607
  localparam mix_t RND_HALF = (XFADE_SHIFT > 0) ? (mix_t'(1) <<< (XFADE_SHIFT - 1))
                                                : mix_t'(0);                  // N/2
  localparam logic [HB_W-1:0]   HB_MAX   = HB_W'(HB_TIMEOUT_CYCLES);
  localparam logic [HOLD_W-1:0] HOLD_MAX = HOLD_W'(RECOVER_HOLD_SAMPLES);

  typedef enum logic [1:0] {
    S_PRI    = 2'd0,
    S_TO_BAK = 2'd1,
    S_BAK    = 2'd2,
    S_TO_PRI = 2'd3
  } state_e;

  state_e state;
  logic [HB_W-1:0]   hb_cnt;
  logic [HOLD_W-1:0] hold_cnt;
  logic hb_expired, hold_ok, want_backup, bak_exit, recover_done;

  // ---- exact linear crossfade + single round site + symmetric clamp ----------
  // No `return` (Yosys read -formal compatible): assign the function name.
  function automatic logic signed [DATA_W-1:0] mix_clamp(
      input logic signed [DATA_W-1:0] p,
      input logic signed [DATA_W-1:0] b,
      input logic [XFADE_SHIFT:0]     pos
  );
    wt_t  wp, wb;
    mix_t mix, shifted;
    begin
      wp      = wt_t'(XFADE_SAMPLES) - wt_t'(pos);   // N - pos
      wb      = wt_t'(pos);                          // pos
      mix     = mix_t'(p) * wp + mix_t'(b) * wb;     // exact integer sum
      shifted = (mix + RND_HALF) >>> XFADE_SHIFT;    // round-nearest, ties +inf
      if      (shifted > mix_t'(SYM_MAX)) mix_clamp = SYM_MAX;
      else if (shifted < mix_t'(SYM_MIN)) mix_clamp = SYM_MIN;
      else                                mix_clamp = shifted[DATA_W-1:0];
    end
  endfunction

  // ---- heartbeat watchdog (clk-cycle domain, saturating) ---------------------
  always_ff @(posedge clk) begin
    if (rst)                 hb_cnt <= {HB_W{1'b0}};
    else if (pri_hb)         hb_cnt <= {HB_W{1'b0}};
    else if (hb_cnt < HB_MAX) hb_cnt <= hb_cnt + 1'b1;
  end
  assign hb_expired = (hb_cnt >= HB_MAX);

  // ---- recovery hold-off hysteresis (healthy sample counter in S_BAK) --------
  always_ff @(posedge clk) begin
    if (rst) hold_cnt <= {HOLD_W{1'b0}};
    else if ((state != S_BAK) || hb_expired || force_backup) hold_cnt <= {HOLD_W{1'b0}};
    else if (sample_en && (hold_cnt < HOLD_MAX)) hold_cnt <= hold_cnt + 1'b1;
  end
  assign hold_ok = (hold_cnt >= HOLD_MAX);

  // ---- sticky fault latch (set dominant over clear) --------------------------
  always_ff @(posedge clk) begin
    if (rst)                              fault_latched <= 1'b0;
    else if (hb_expired || force_backup)  fault_latched <= 1'b1;
    else if (clear_fault || recover_done) fault_latched <= 1'b0;
  end

  assign want_backup = force_backup | hb_expired | fault_latched;
  assign bak_exit    = ~force_backup & ~hb_expired
                       & (auto_recover ? hold_ok : ~fault_latched);
  assign recover_done = sample_en & (state == S_TO_PRI)
                        & ~force_backup & ~hb_expired & (xfade_pos <= pos_t'(1));
  assign active_is_backup = (xfade_pos == pos_t'(XFADE_SAMPLES));

  // ---- sample-domain FSM + registered crossfade output -----------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state     <= S_PRI;
      xfade_pos <= {POS_W{1'b0}};
      audio_out <= {DATA_W{1'b0}};
    end else if (sample_en) begin
      audio_out <= mix_clamp(pri_in, bak_in, xfade_pos);   // mix uses CURRENT pos
      case (state)
        S_PRI: begin
          if (want_backup) begin
            xfade_pos <= xfade_pos + 1'b1;
            state     <= S_TO_BAK;
          end
        end
        S_TO_BAK: begin
          if (xfade_pos >= pos_t'(XFADE_SAMPLES - 1)) begin
            xfade_pos <= pos_t'(XFADE_SAMPLES);
            state     <= S_BAK;
          end else begin
            xfade_pos <= xfade_pos + 1'b1;
          end
        end
        S_BAK: begin
          if (bak_exit) begin
            xfade_pos <= xfade_pos - 1'b1;
            state     <= S_TO_PRI;
          end
        end
        S_TO_PRI: begin
          if (force_backup || hb_expired) begin
            xfade_pos <= xfade_pos + 1'b1;     // live fault: reverse, single-step
            state     <= S_TO_BAK;
          end else if (xfade_pos <= pos_t'(1)) begin
            xfade_pos <= {POS_W{1'b0}};
            state     <= S_PRI;
          end else begin
            xfade_pos <= xfade_pos - 1'b1;
          end
        end
        default: begin
          state     <= S_PRI;
          xfade_pos <= {POS_W{1'b0}};
        end
      endcase
    end
  end

`ifdef FORMAL
  `include "unit_failover_crossfader_formal.sv"
`endif

endmodule

`default_nettype wire
