// -----------------------------------------------------------------------------
// atomic_ctrl_regbank — GAP-17 atomic shadow-register control bank (ECO-003).
//
// Gap      : GAP-17 (eco/ECO-003-cross-project-coexistence.md §2.4) — every
//            mixer-control parameter write (SCENE_RECALL / scene_epoch /
//            PARAM_DELTA from the CH32H417 SPI/control bridge) lands on SHADOW
//            registers and commits ATOMICALLY on a frame boundary, so late or
//            mid-frame control arrivals never tear the active parameter set.
// Metadata : eco/ECO-002-control-surface-metadata.md (GAP-13 control surface).
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md §6.4 (double-buffered
//            single-cycle atomic commit), reset/commit style mirrors
//            biquad_cascade_5band.sv / tdm_crossbar_router.sv.
//
// Architecture (three banks, all NUM_REGS*DATA_W flat packed, reg r at bit
//   [r*DATA_W +: DATA_W], reg0 = LSBs — same packing convention as the crossbar):
//     sh   : SHADOW bank, writable ANY cycle via wr_en/wr_addr/wr_data/wr_be.
//     snap : armed SNAPSHOT, captured from sh at the commit_req/scene_recall
//            edge together with pend_epoch <= commit_epoch_in.
//     act  : ACTIVE bank (active_regs/active_epoch), updated ONLY at a
//            frame_boundary edge with commit_pending, in ONE clock edge
//            (single packed copy => all regs + epoch atomic, no tearing).
//
// Deterministic precedence contract (all state updates sample PRE-edge values,
//   non-blocking; identical convention to tdm_crossbar_router route_commit):
//   R1  wr_en on the SAME cycle as commit_req/scene_recall: the write lands in
//       sh but is NOT in the armed snapshot (snap <= pre-write sh). Deferred to
//       the NEXT commit. Host completes all writes BEFORE asserting commit.
//   R2  wr_en on the SAME cycle as the applying frame_boundary: the write lands
//       in sh only; the applying commit uses snap, never live sh. Deferred.
//   R3  commit_req/scene_recall on the SAME cycle as an applying frame_boundary:
//       the OLD snapshot applies this edge; the NEW snapshot is armed for the
//       next boundary (commit has priority over the pending-clear, repo SVF/
//       crossbar precedent).
//   R4  A commit armed at edge E applies at the first frame_boundary STRICTLY
//       AFTER E (apply uses pre-edge commit_pending). commit_latency_frames_max
//       = 1, matching the crossbar contract.
//   R5  commit_epoch_in is sampled at the ARM edge (pend_epoch); later changes
//       on the pin do not leak into the armed commit.
//
// Write semantics: effective write = wr_en && (wr_be != 0) && wr_addr < NUM_REGS.
//   wr_be[b] enables byte b (bits [8b+7:8b]) of wr_data; wr_be == 0 writes
//   nothing. Out-of-range wr_addr is a deterministic NO-OP (read returns 0).
//
// Status outputs:
//   commit_pending    : a snapshot is armed and not yet applied.
//   commit_applied    : registered 1-cycle pulse, high in the FIRST cycle the
//                       new active_regs/active_epoch are visible (iff commit).
//   shadow_dirty      : 1 = sh holds writes not captured in the armed snapshot
//                       (set by effective write, cleared by arm; a same-cycle
//                       write+arm leaves dirty=1 per R1). Overwrite semantics:
//                       writes are NEVER lost, only deferred to the next commit.
//   drop_conflict_cnt : saturating 16-bit count of control-plane collisions with
//                       an armed-but-unapplied snapshot: +1 per effective write
//                       while commit_pending (deferred behind the snapshot),
//                       +1 per commit_req/scene_recall while commit_pending
//                       (previous armed snapshot overwritten, last arm wins).
//                       Both may add in one cycle (+2). Cleared only by rst.
//
// Readback: REGISTERED (latency 1), samples PRE-edge banks. rd_sel_shadow:
//   0 = active, 1 = shadow. A commit at edge E is visible on rd_data for reads
//   clocked at E+1 or later. Out-of-range rd_addr reads 0.
//
// Reset: synchronous active-high rst; clears sh, snap, act, both epochs,
//   commit_pending, commit_applied, shadow_dirty, drop_conflict_cnt, rd_data
//   (deterministic, X-free after deassert even with X inputs during rst).
//   No initial blocks, no delays, no vendor primitives, no latches.
//   Synthesis resource/timing: PENDING (AGENTS.md §2.1). At defaults the three
//   banks are 3*32*32 = 3072 FFs (register-based; BRAM not intended — the active
//   bank must be readable combinationally by the DSP fabric every cycle).
// -----------------------------------------------------------------------------
`default_nettype none

module atomic_ctrl_regbank #(
    parameter int unsigned NUM_REGS = 32,
    parameter int unsigned DATA_W   = 32,     // MUST be a multiple of 8 (wr_be)
    parameter int unsigned EPOCH_W  = 16,
    parameter int unsigned ADDR_W   = (NUM_REGS > 1) ? $clog2(NUM_REGS) : 1 // derived (set explicitly only for Yosys chparam)
) (
    input  wire  logic clk,
    input  wire  logic rst,                              // synchronous, active-high

    // Shadow write port (CH32H417 SPI/control bridge) — any cycle, never active
    input  wire  logic                  wr_en,
    input  wire  logic [ADDR_W-1:0]     wr_addr,
    input  wire  logic [DATA_W-1:0]     wr_data,
    input  wire  logic [DATA_W/8-1:0]   wr_be,           // byte enables, bit b = byte b

    // Atomic staging / commit control
    input  wire  logic                  commit_req,      // 1-cycle strobe (holding high re-arms & counts conflict each cycle)
    input  wire  logic [EPOCH_W-1:0]    commit_epoch_in, // scene_epoch, sampled at arm edge
    input  wire  logic                  scene_recall,    // 1-cycle SCENE_RECALL strobe (OR'd with commit_req)
    input  wire  logic                  frame_boundary,  // 1-cycle sample/block-start strobe

    // Active (applied) bank — flat packed for Verilog/Yosys portability
    output logic [NUM_REGS*DATA_W-1:0]  active_regs,
    output logic [EPOCH_W-1:0]          active_epoch,
    output logic                        commit_pending,
    output logic                        commit_applied,  // 1-cycle pulse per commit
    output logic [15:0]                 drop_conflict_cnt,
    output logic                        shadow_dirty,

    // Registered readback port (latency 1)
    input  wire  logic [ADDR_W-1:0]     rd_addr,
    input  wire  logic                  rd_sel_shadow,   // 0 = active, 1 = shadow
    output logic [DATA_W-1:0]           rd_data
);

  localparam int unsigned NBE     = DATA_W / 8;
  localparam int unsigned TOTAL_W = NUM_REGS * DATA_W;

  // ---- state ----------------------------------------------------------------
  logic [TOTAL_W-1:0] sh;          // shadow bank (writable any cycle)
  logic [TOTAL_W-1:0] snap;        // armed snapshot (captured at arm edge)
  logic [EPOCH_W-1:0] pend_epoch;  // epoch latched with the snapshot

  // ---- decode (pre-edge samples; all updates below are non-blocking) --------
  wire logic wr_eff = wr_en & (|wr_be) & (32'(wr_addr) < NUM_REGS);
  wire logic arm    = commit_req | scene_recall;
  wire logic apply  = frame_boundary & commit_pending;

  wire logic conflict_wr  = wr_eff & commit_pending;   // write deferred behind snapshot
  wire logic conflict_arm = arm    & commit_pending;   // re-arm overwrites snapshot
  wire logic [1:0]  conflict_inc = {1'b0, conflict_wr} + {1'b0, conflict_arm};
  wire logic [16:0] conflict_sum = {1'b0, drop_conflict_cnt} + {15'd0, conflict_inc};

  // ---- single clocked process: every state bit, one edge, no latches --------
  always_ff @(posedge clk) begin
    if (rst) begin
      sh                <= {TOTAL_W{1'b0}};
      snap              <= {TOTAL_W{1'b0}};
      active_regs       <= {TOTAL_W{1'b0}};
      pend_epoch        <= {EPOCH_W{1'b0}};
      active_epoch      <= {EPOCH_W{1'b0}};
      commit_pending    <= 1'b0;
      commit_applied    <= 1'b0;
      drop_conflict_cnt <= 16'd0;
      shadow_dirty      <= 1'b0;
      rd_data           <= {DATA_W{1'b0}};
    end else begin
      // (1) shadow byte-write: ANY cycle, touches sh only (R1/R2: never act/snap)
      if (wr_eff) begin
        for (int b = 0; b < NBE; b++)
          if (wr_be[b]) sh[wr_addr*DATA_W + b*8 +: 8] <= wr_data[b*8 +: 8];
      end

      // (2) arm: snapshot PRE-write sh + latch epoch (R1/R5)
      if (arm) begin
        snap       <= sh;
        pend_epoch <= commit_epoch_in;
        shadow_dirty <= 1'b0;
      end

      // (3) apply: ALL regs + epoch swap in THIS one edge (atomic, R3/R4)
      commit_applied <= apply;
      if (apply) begin
        active_regs  <= snap;          // pre-edge snapshot (same-cycle re-arm deferred)
        active_epoch <= pend_epoch;
      end

      // (4) pending flag: arm has priority over the consuming clear (R3)
      if (arm)          commit_pending <= 1'b1;
      else if (apply)   commit_pending <= 1'b0;

      // (5) dirty: effective write wins over arm-clear (write is post-snapshot)
      if (wr_eff) shadow_dirty <= 1'b1;

      // (6) collision counter, saturating at 16'hFFFF, sticky until rst
      if (|conflict_inc)
        drop_conflict_cnt <= conflict_sum[16] ? 16'hFFFF : conflict_sum[15:0];

      // (7) registered readback of PRE-edge banks (latency 1)
      if (32'(rd_addr) < NUM_REGS)
        rd_data <= rd_sel_shadow ? sh[rd_addr*DATA_W +: DATA_W]
                                 : active_regs[rd_addr*DATA_W +: DATA_W];
      else
        rd_data <= {DATA_W{1'b0}};
    end
  end

`ifdef FORMAL
  `include "atomic_ctrl_regbank_formal.sv"
`endif

endmodule

`default_nettype wire
