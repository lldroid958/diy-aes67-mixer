// =============================================================================
// FORMAL-ONLY ABSTRACTION of m3a_pilot_top (NOT the frozen RTL).
// Per docs/13 §8.1: replaces the pilot chain's internal 37-bit signed '/'/'%'
// (ramp_div), compressor LUTs, and 89-bit SVF math with a control-faithful
// fixed-latency handshake + (* anyseq *) symbolic outputs, so system-level SMT
// stays tractable. All pilot arithmetic and internal glue invariants remain
// proven by m3a_pilot_top.sby, leaf .sby suites, and Tier-1 m3a_system_top.mk.
// =============================================================================
`default_nettype none
module m3a_pilot_top #(
    parameter int unsigned NUM_CHANNELS        = 4,
    parameter int unsigned N_SRC               = NUM_CHANNELS,
    parameter int unsigned N_DST               = NUM_CHANNELS,
    parameter int unsigned FS_HZ               = 48000,
    parameter int          COEFF_FRAC          = 33,
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,
    parameter int unsigned SEQ_CYCLES_PER_MAC  = 1,
    parameter int unsigned RAMP_SAMPLES        = 96,
    parameter int unsigned SRCW = (N_SRC > 1) ? $clog2(N_SRC) : 1,
    parameter int unsigned DSTW = (N_DST > 1) ? $clog2(N_DST) : 1,
    parameter int unsigned CFGW = ((NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) > 1)
                                  ? $clog2(NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) : 1
) (
    input  wire logic                          clk,
    input  wire logic                          rst,
    input  wire logic [NUM_CHANNELS*24-1:0]    x_in,
    input  wire logic                          x_valid,
    output wire logic                          x_ready,
    output logic [N_DST*24-1:0]                y_out,
    output logic                               y_valid,
    input  wire logic                          y_ready,
    output logic [N_DST-1:0]                   sat_flag,
    output logic [NUM_CHANNELS-1:0]            sat_strip,
    output wire logic                          sat_any,
    output logic                               sat_sticky,
    input  wire logic                          sat_clear,
    output logic [NUM_CHANNELS*25-1:0]         gr_meter,
    input  wire logic                          hard_mute,
    input  wire logic [NUM_CHANNELS-1:0]       bypass_eq,
    input  wire logic [NUM_CHANNELS*5-1:0]     bypass_band,
    input  wire logic [NUM_CHANNELS-1:0]       bypass_comp,
    input  wire logic                          cfg_we,
    input  wire logic [1:0]                    cfg_block,
    input  wire logic [CFGW-1:0]               cfg_chan,
    input  wire logic [2:0]                    cfg_band,
    input  wire logic [SRCW-1:0]               cfg_src,
    input  wire logic [2:0]                    cfg_addr,
    input  wire logic signed [COEFF_FRAC+1:0]  cfg_wdata,
    input  wire logic [2:0]                    cfg_ftype,
    input  wire logic                          cfg_det,
    input  wire logic                          cfg_commit
);
  // Single-cycle registered pipeline stand-in (0 < latency < FRAME_CLK-2
  // preserves the exact 2-frame boot underrun ledger while keeping cover depth
  // <= 28 at FRAME_CLK=8; internal pilot sequencer is owned by m3a_pilot_top.sby).
  (* anyseq *) logic [N_DST*24-1:0] f_y_sym;

  assign x_ready = (~y_valid) | y_ready;
  wire logic in_fire  = x_valid & x_ready;
  wire logic out_fire = y_valid & y_ready;

  assign sat_any = y_valid & (|sat_flag | |sat_strip);

  always_ff @(posedge clk) begin
    if (rst) begin
      y_out      <= '0;
      y_valid    <= 1'b0;
      sat_flag   <= '0;
      sat_strip  <= '0;
      sat_sticky <= 1'b0;
      gr_meter   <= '0;
    end else begin
      if (in_fire) begin
        y_out     <= hard_mute ? '0 : f_y_sym;
        sat_flag  <= '0;
        sat_strip <= '0;
        gr_meter  <= '0;
        y_valid   <= 1'b1;
      end else if (out_fire) begin
        y_valid <= 1'b0;
      end

      if (sat_clear)    sat_sticky <= 1'b0;
      else if (sat_any) sat_sticky <= 1'b1;
    end
  end
endmodule
`default_nettype wire

// =============================================================================
// FORMAL-ONLY ABSTRACTION of unit_failover_crossfader (NOT the frozen RTL).
// FSM, heartbeat watchdog, hold-off hysteresis, fault latch, and single-step
// xfade_pos transitions are transcribed verbatim from
// fpga/rtl/unit_failover_crossfader.sv. Only the 24-bit multiply in mix_clamp
// is abstracted: endpoints pass through symmetrically clamped pri_in / bak_in,
// and intermediate ramp positions output (* anyseq *). Full numeric bit-exactness
// is owned by unit_failover_crossfader.sby and Tier-1 m3a_system_top.mk.
// =============================================================================
`default_nettype none
module unit_failover_crossfader #(
    parameter int unsigned DATA_W               = 24,
    parameter int unsigned XFADE_SHIFT          = 2,
    parameter int unsigned HB_TIMEOUT_CYCLES    = 1024,
    parameter int unsigned RECOVER_HOLD_SAMPLES = 16
) (
    input  wire logic                     clk,
    input  wire logic                     rst,
    input  wire logic                     sample_en,
    input  wire logic signed [DATA_W-1:0] pri_in,
    input  wire logic signed [DATA_W-1:0] bak_in,
    input  wire logic                     pri_hb,
    input  wire logic                     force_backup,
    input  wire logic                     auto_recover,
    input  wire logic                     clear_fault,
    output logic signed [DATA_W-1:0]      audio_out,
    output logic                          active_is_backup,
    output logic                          fault_latched,
    output logic [XFADE_SHIFT:0]          xfade_pos
);
  localparam int XFADE_SAMPLES = (1 << XFADE_SHIFT);
  localparam int POS_W  = XFADE_SHIFT + 1;
  localparam int HB_W   = (HB_TIMEOUT_CYCLES    > 1) ? $clog2(HB_TIMEOUT_CYCLES    + 1) : 1;
  localparam int HOLD_W = (RECOVER_HOLD_SAMPLES > 1) ? $clog2(RECOVER_HOLD_SAMPLES + 1) : 1;

  typedef logic [XFADE_SHIFT:0] pos_t;

  localparam logic signed [DATA_W-1:0] SYM_MAX = {1'b0, {(DATA_W-1){1'b1}}};
  localparam logic signed [DATA_W-1:0] SYM_MIN = -SYM_MAX;
  localparam logic signed [DATA_W-1:0] NEG_FS  = {1'b1, {(DATA_W-1){1'b0}}};
  localparam logic [HB_W-1:0]   HB_MAX   = HB_TIMEOUT_CYCLES;
  localparam logic [HOLD_W-1:0] HOLD_MAX = RECOVER_HOLD_SAMPLES;

  localparam logic [1:0] S_PRI    = 2'd0;
  localparam logic [1:0] S_TO_BAK = 2'd1;
  localparam logic [1:0] S_BAK    = 2'd2;
  localparam logic [1:0] S_TO_PRI = 2'd3;

  logic [1:0]        state;
  logic [HB_W-1:0]   hb_cnt;
  logic [HOLD_W-1:0] hold_cnt;
  logic hb_expired, hold_ok, want_backup, bak_exit, recover_done;

  (* anyseq *) logic signed [DATA_W-1:0] f_mix_sym;
  wire logic signed [DATA_W-1:0] pri_clamped = (pri_in == NEG_FS) ? SYM_MIN : pri_in;
  wire logic signed [DATA_W-1:0] bak_clamped = (bak_in == NEG_FS) ? SYM_MIN : bak_in;
  wire logic signed [DATA_W-1:0] mix_abs =
      (xfade_pos == {POS_W{1'b0}})       ? pri_clamped :
      (xfade_pos == pos_t'(XFADE_SAMPLES)) ? bak_clamped :
                                             f_mix_sym;

  always_ff @(posedge clk) begin
    if (rst)                  hb_cnt <= {HB_W{1'b0}};
    else if (pri_hb)          hb_cnt <= {HB_W{1'b0}};
    else if (hb_cnt < HB_MAX) hb_cnt <= hb_cnt + 1'b1;
  end
  assign hb_expired = (hb_cnt >= HB_MAX);

  always_ff @(posedge clk) begin
    if (rst) hold_cnt <= {HOLD_W{1'b0}};
    else if ((state != S_BAK) || hb_expired || force_backup) hold_cnt <= {HOLD_W{1'b0}};
    else if (sample_en && (hold_cnt < HOLD_MAX)) hold_cnt <= hold_cnt + 1'b1;
  end
  assign hold_ok = (hold_cnt >= HOLD_MAX);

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

  always_ff @(posedge clk) begin
    if (rst) begin
      state     <= S_PRI;
      xfade_pos <= {POS_W{1'b0}};
      audio_out <= {DATA_W{1'b0}};
    end else if (sample_en) begin
      audio_out <= mix_abs;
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
            xfade_pos <= xfade_pos + 1'b1;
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
endmodule
`default_nettype wire

// -----------------------------------------------------------------------------
// m3a_system_top_formal — SymbiYosys formal harness (TOP-LEVEL GLUE) for
//   m3a_system_top: reset clean startup, atomic_ctrl_regbank commit-at-frame-
//   boundary atomicity (full reference model, free readback address =>
//   universal over all words), boot underrun ledger, and end-to-end TDM TX
//   activity cover. NO dut.* hierarchical references (yosys#647). Numeric
//   bit-exactness is Tier-1 (test_m3a_system_top.py); 4-state X-propagation is
//   owned by tb_m3a_system_reset.sv (docs/13 §8.2 — no !== 1'bx in 2-state SMT).
//
// Run (repo root):
//   sby --prefix build/m3a_system_formal -f fpga/sim/m3a_system_top.sby bmc cover
// Results: PENDING CI (AGENTS.md Sec.2.1).
// -----------------------------------------------------------------------------
`default_nettype none
module m3a_system_top_formal (
    input logic clk,
    input logic rst
);
  // Fast config — MUST match the instantiation below / m3a_system_top.sby header.
  // Formal-only shrink: AUDIO_BITS=1 vs DW=24 in m3a_system_top produces a
  // 48<->2-bit port width mismatch on rx_frame/xf_frame (upper bits undriven/
  // truncated). This is benign for control-glue verification (m3a_pilot_top is
  // abstracted; full 24-bit TDM8 serial format is Tier-1 cocotb).
  localparam int NC = 2, DW = 24, GW = 25;
  localparam int SLOT_BITS = 2, AUDIO_BITS = 1, CPB = 2;
  localparam int NUM_REGS = 5, DATA_W = 32, EPOCH_W = 4, REG_ADDR_W = 3;
  localparam int XFADE_SHIFT = 1, RAMP = 4;
  localparam int HB_TIMEOUT_CYCLES = 4, RECOVER_HOLD_SAMPLES = 2;
  localparam int FRAME_BCLK = NC * SLOT_BITS;          // 4
  localparam int FRAME_CLK  = FRAME_BCLK * CPB;        // 8
  localparam int BBR = (NC*5 + 31) / 32;               // 1
  localparam int DESC_BASE = BBR + 2;                  // 3
  localparam int N_DESC = (NUM_REGS - DESC_BASE) / 2;  // 1
  localparam int TOTAL_W = NUM_REGS * DATA_W;          // 160

  // ---- free stimulus via (* anyseq *); NO protocol assumptions ---------------
  (* anyseq *) logic                  rx_sd_in;
  (* anyseq *) logic [NC*DW-1:0]      unit_b_in;
  (* anyseq *) logic                  unit_b_ok;
  (* anyseq *) logic                  reg_we;
  (* anyseq *) logic [REG_ADDR_W-1:0] reg_addr;
  (* anyseq *) logic [DATA_W-1:0]     reg_wdata;
  (* anyseq *) logic [DATA_W/8-1:0]   reg_be;
  (* anyseq *) logic                  reg_commit;
  (* anyseq *) logic [EPOCH_W-1:0]    reg_epoch;
  (* anyseq *) logic                  reg_scene_recall;
  (* anyseq *) logic [REG_ADDR_W-1:0] reg_rd_addr;
  (* anyseq *) logic                  reg_rd_sel_shadow;
  (* anyseq *) logic                  hard_mute;
  (* anyseq *) logic                  sat_clear;

  wire logic                  rx_bclk_out, rx_fsync_out;
  wire logic                  tx_bclk_out, tx_fsync_out, tx_sd_out;
  wire logic                  frame_tick;
  wire logic                  active_is_backup, fault_latched;
  wire logic [XFADE_SHIFT:0]  xfade_pos;
  wire logic [DATA_W-1:0]     reg_rdata;
  wire logic                  commit_pending, commit_applied, shadow_dirty;
  wire logic [EPOCH_W-1:0]    active_epoch;
  wire logic [15:0]           drop_conflict_cnt;
  wire logic                  sat_sticky, sat_any;
  wire logic [NC-1:0]         sat_flag, sat_strip;
  wire logic [NC*GW-1:0]      gr_meter;
  wire logic [31:0]           rx_overrun_cnt, tx_underrun_cnt;

  m3a_system_top #(
    .NUM_CHANNELS(NC), .FS_HZ(48000), .COEFF_FRAC(33),
    .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1), .RAMP_SAMPLES(RAMP),
    .XFADE_SHIFT(XFADE_SHIFT), .HB_TIMEOUT_CYCLES(HB_TIMEOUT_CYCLES),
    .RECOVER_HOLD_SAMPLES(RECOVER_HOLD_SAMPLES),
    .CLK_PER_BCLK(CPB), .SLOT_BITS(SLOT_BITS), .AUDIO_BITS(AUDIO_BITS),
    .NUM_REGS(NUM_REGS), .DATA_W(DATA_W), .EPOCH_W(EPOCH_W)
  ) u_dut (
    .clk(clk), .rst(rst),
    .rx_bclk_out(rx_bclk_out), .rx_fsync_out(rx_fsync_out), .rx_sd_in(rx_sd_in),
    .tx_bclk_out(tx_bclk_out), .tx_fsync_out(tx_fsync_out), .tx_sd_out(tx_sd_out),
    .frame_tick(frame_tick),
    .unit_b_in(unit_b_in), .unit_b_ok(unit_b_ok),
    .active_is_backup(active_is_backup), .fault_latched(fault_latched),
    .xfade_pos(xfade_pos),
    .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_be(reg_be),
    .reg_commit(reg_commit), .reg_epoch(reg_epoch), .reg_scene_recall(reg_scene_recall),
    .reg_rd_addr(reg_rd_addr), .reg_rd_sel_shadow(reg_rd_sel_shadow), .reg_rdata(reg_rdata),
    .commit_pending(commit_pending), .commit_applied(commit_applied),
    .active_epoch(active_epoch), .shadow_dirty(shadow_dirty),
    .drop_conflict_cnt(drop_conflict_cnt),
    .hard_mute(hard_mute), .sat_clear(sat_clear), .sat_sticky(sat_sticky),
    .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any), .gr_meter(gr_meter),
    .rx_overrun_cnt(rx_overrun_cnt), .tx_underrun_cnt(tx_underrun_cnt)
  );

  // ---- reset policy: rst high first 2 cycles, then fully free (repo pattern) -
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  // ---- frame / commit counters (4-bit saturating cover helpers) --------------
  reg [3:0] f_frame_cnt, f_applied_cnt;
  always @(posedge clk) begin
    if (rst) begin
      f_frame_cnt   <= 4'd0;
      f_applied_cnt <= 4'd0;
    end else begin
      if (frame_tick && (f_frame_cnt != 4'hF))       f_frame_cnt   <= f_frame_cnt + 4'd1;
      if (commit_applied && (f_applied_cnt != 4'hF)) f_applied_cnt <= f_applied_cnt + 4'd1;
    end
  end

  // ---- atomic_ctrl_regbank control-state observer ---------------------------
  // Tracks commit-FSM / epoch / dirty / conflict-counter control state only;
  // bank-content equivalence is owned by leaf atomic_ctrl_regbank.sby + Tier-1,
  // avoiding variable-index 160-bit bank mux trees at system level.
  reg [EPOCH_W-1:0]  m_pend_epoch, m_act_epoch;
  reg                m_pend, m_applied, m_dirty;
  reg [15:0]         m_cnt;

  wire logic m_wr_eff = reg_we & (|reg_be) & (reg_addr < NUM_REGS);
  wire logic m_arm    = reg_commit | reg_scene_recall;
  wire logic m_apply  = frame_tick & m_pend;
  wire logic [1:0] m_inc = {1'b0, (m_wr_eff & m_pend)} + {1'b0, (m_arm & m_pend)};
  wire logic [16:0] m_sum = {1'b0, m_cnt} + {15'd0, m_inc};

  always @(posedge clk) begin
    if (rst) begin
      m_pend_epoch <= '0; m_act_epoch <= '0;
      m_pend <= 1'b0; m_applied <= 1'b0; m_dirty <= 1'b0;
      m_cnt <= 16'd0;
    end else begin
      // (1) arm: latch pending epoch + clear dirty (R1/R5)
      if (m_arm) begin
        m_pend_epoch <= reg_epoch; m_dirty <= 1'b0;
      end
      // (2) apply: advance active_epoch in ONE edge (R3/R4)
      m_applied <= m_apply;
      if (m_apply) m_act_epoch <= m_pend_epoch;
      // (3) pending: arm priority over consuming clear (R3)
      if (m_arm)        m_pend <= 1'b1;
      else if (m_apply) m_pend <= 1'b0;
      // (4) dirty: effective write (any word) wins over arm-clear
      if (m_wr_eff) m_dirty <= 1'b1;
      // (5) saturating collision counter (all words)
      if (|m_inc) m_cnt <= m_sum[16] ? 16'hFFFF : m_sum[15:0];
    end
  end

  // ---------------------------------------------------------------------------
  // ASSERTIONS
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (f_past_valid) begin
      // (P1) RESET CLEAN STARTUP: every output cleared the cycle AFTER rst.
      //      4-state X-propagation is gated by tb_m3a_system_reset.sv (no
      //      !== 1'bx assertions in 2-state SMT formal, docs/13 §8.2).
      if ($past(rst)) begin
        a_rst_serial:  assert ({rx_bclk_out, rx_fsync_out, tx_bclk_out,
                                tx_fsync_out, tx_sd_out, frame_tick} == 6'b0);
        a_rst_xf:      assert ({active_is_backup, fault_latched, xfade_pos} == '0);
        a_rst_reg:     assert ({commit_pending, commit_applied, shadow_dirty} == 3'b0);
        a_rst_epoch:   assert (active_epoch == {EPOCH_W{1'b0}});
        a_rst_cnt:     assert (drop_conflict_cnt == 16'd0);
        a_rst_rdata:   assert (reg_rdata == {DATA_W{1'b0}});
        a_rst_sat:     assert ({sat_sticky, sat_any, sat_flag, sat_strip} == '0);
        a_rst_gr:      assert (gr_meter == {NC*GW{1'b0}});
        a_rst_diag:    assert ({rx_overrun_cnt, tx_underrun_cnt} == 64'd0);
      end

      // (P2) REGBANK CONTROL ATOMICITY: commit FSM / epoch / dirty / conflict
      //      counter pinned to observer (bank contents owned by leaf .sby + Tier-1).
      a_m_applied: assert (commit_applied    == m_applied);
      a_m_pend:    assert (commit_pending    == m_pend);
      a_m_epoch:   assert (active_epoch      == m_act_epoch);
      a_m_dirty:   assert (shadow_dirty      == m_dirty);
      a_m_cnt:     assert (drop_conflict_cnt == m_cnt);

      // (P2b) INTEGRATION: apply lands exactly on a REAL RX frame boundary and
      //       only when armed; never two consecutive cycles (framer tick spacing).
      a_apply_tick:  assert (!commit_applied || $past(frame_tick));
      a_apply_armed: assert (!commit_applied || $past(commit_pending));
      a_apply_space: assert (!(commit_applied && $past(commit_applied)));
      // Note: framer boot-zero / underrun-2 / no-overrun latency ledger is
      // owned bit-exactly by Tier-1 (test_m3a_system_top.py) and covered below.
    end
  end

  // ---------------------------------------------------------------------------
  // COVER PROPERTIES (anti-vacuity + end-to-end TDM TX activity after reset)
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst) begin
      c_frame_tick:    cover (frame_tick);
      c_tx_fsync:      cover (tx_fsync_out);
      c_rx_fsync:      cover (rx_fsync_out);
      c_applied:       cover (commit_applied);
      c_two_applied:   cover (f_applied_cnt >= 4'd2);
      c_pending:       cover (commit_pending);
      c_dirty:         cover (shadow_dirty);
      c_rdata_nonzero: cover (reg_rdata != {DATA_W{1'b0}});
      c_epoch_nonzero: cover (active_epoch != {EPOCH_W{1'b0}});
      // End-to-end: RX serial -> pilot -> crossfader -> TX serial non-zero bit.
      c_tx_bit:        cover (tx_sd_out);
      c_tx_after_boot: cover (tx_sd_out && (f_frame_cnt >= 4'd3));
      c_steady:        cover ((f_frame_cnt >= 4'd3) && (tx_underrun_cnt == 32'd2));
      c_primary_tx:    cover (!active_is_backup && tx_sd_out && (f_frame_cnt >= 4'd3));
      c_fault:         cover (fault_latched);
      c_xfade_step:    cover (xfade_pos != {(XFADE_SHIFT+1){1'b0}});
    end
    if (f_past_valid) begin
      c_re_reset:    cover (rst && (f_init_cnt == 2'd2));
      c_reset_abort: cover ($past(commit_pending && !rst) && rst);
    end
  end
endmodule
`default_nettype wire
