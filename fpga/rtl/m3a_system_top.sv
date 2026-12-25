// -----------------------------------------------------------------------------
// m3a_system_top -- M3A full-chain structural integration wrapper (TDM8 loopback).
//
// Chain (all frozen module RTL instantiated VERBATIM, no edits):
//   rx_sd_in -> tdm8_i2s_framer (RX) -> m3a_pilot_top (EQ->COMP->crossbar)
//            -> NUM_CHANNELS x unit_failover_crossfader (Unit B primary /
//               local Unit A backup) -> tdm8_i2s_framer (TX) -> tx_sd_out.
//   Control: generic register write/commit bus -> atomic_ctrl_regbank; the
//   ACTIVE bank drives live controls combinationally and a small descriptor
//   replay sequencer forwards coefficient/route packets into the pilot's
//   unified cfg_* shadow/commit port. Independent of the SPI bridge (B3-T3).
//
// Contracts / oracles (frozen, untouched): fpga/golden/contracts/*.yaml,
//   svf_model / comp_model / crossbar_model. Standards: docs/13 (Tier-1 BIT-EXACT).
//
// CLOCK / RESET
//   Single clock `clk`. Synchronous active-high `rst`; the two framers take
//   rst_n = ~rst (combinational invert, no gated/ripple clocks). X-free after
//   deassert: every module clears its own state; wrapper skid + replay FSM clear.
//   No initial blocks, no #delays, no vendor primitives, no `return` in functions
//   (Yosys-safe), no `automatic` in unnamed for loops (Icarus-safe).
//   Synthesis resource/timing numbers: PENDING_MEASUREMENT (AGENTS Sec.2.1).
//
// SERIAL FORMAT (TDM / left-justified, MODE=1, FSYNC_DELAY_BCLK=0)
//   N_SLOTS = NUM_CHANNELS (8 => TDM8), SLOT_BITS=32, AUDIO_BITS=24. Each slot
//   carries 24 audio bits MSB-first in the first 24 BCLKs, then 8 zero pad bits.
//   fsync pulses high for one BCLK at frame start. Both framers share clk and
//   rst, so their BCLK generators run in lockstep after reset.
//
// LATENCY LEDGER (declared, exact; Tier-1 aligns by SAMPLE INDEX)
//   RX framer: 1 TDM frame deserialization (FRAME_BCLK = NUM_CHANNELS*SLOT_BITS).
//   Pilot: M3A_LATENCY_SAMPLES = 3 accepted frames (EQ1+COMP1+XB1); output beat k
//          = route_k(comp(eq(x[k]))). Additive pipeline ~ EQ(NUM_BANDS*SEQ_BAND+1)
//          + COMP(1) + skid(1) + XB(N_DST*N_SRC*SEQ_MAC+2) clk << frame period.
//   Crossfader: registered mix at the beat handshake (0 sample-index shift;
//          endpoints exact passthrough, single round site >>XFADE_SHIFT).
//   Wrapper output skid: 1 clk. TX framer: 1 TDM frame serialization.
//   End-to-end: TX serial frame j (j>=2) carries crossfade(beat j-2, unit_b[j-1]);
//          TX frames 0 and 1 are zero (2 boot TX underruns: frame 0 while RX frame 0
//          deserializes, frame 1 while RX frame 0 traverses the pilot pipeline). Two
//          TDM frames loopback delay, deterministic because pilot pipeline << frame period.
//
// GENERIC REGISTER BUS (into atomic_ctrl_regbank, NUM_REGS x DATA_W=32)
//   reg_we/reg_addr/reg_wdata/reg_be write the SHADOW bank any cycle.
//   reg_commit (or reg_scene_recall) arms a snapshot; it applies atomically at
//   the first RX frame_boundary (frame_tick) STRICTLY AFTER the arm edge.
//   commit_applied pulses one cycle when the ACTIVE bank swaps. Readback via
//   reg_rd_addr/reg_rd_sel_shadow -> reg_rdata (latency 1). All atomic_ctrl_regbank
//   precedence rules R1..R5 hold verbatim.
//
// ACTIVE-BANK REGISTER MAP (reg r at active_regs[r*32 +: 32])
//   reg0 LIVE_CTRL (combinational live controls):
//        [0]=force_backup [1]=auto_recover [2]=clear_fault
//        [8 +: NUM_CHANNELS]=bypass_eq   [16 +: NUM_CHANNELS]=bypass_comp
//   reg1..BBR  BYP_BAND : bypass_band[NUM_CHANNELS*5-1:0] (BBR=ceil(NC*5/32)).
//   reg(BBR+1) reserved.
//   reg(DESC_BASE .. NUM_REGS-1) : N_DESC descriptor PAIRS (lo,hi), DESC_BASE=BBR+2.
//        LO = wdata[31:0].
//        HI = [2:0]=wdata[34:32] (EQ Q2.33 high bits)
//             [5:3]=opcode  [9:6]=chan/dst  [12:10]=band  [16:13]=src
//             [19:17]=addr  [22:20]=ftype  [23]=det  [31]=valid
//        opcode: 0=NOP 1=EQ_WE 2=COMP_WE 3=ROUTE_WE 4=EQ_COMMIT 5=COMP_COMMIT
//                6=ROUTE_COMMIT.
//   On commit_applied the replay sequencer walks the N_DESC pairs in order,
//   pulsing cfg_we/cfg_commit into the pilot. EQ wdata = {HI[2:0],LO} (35-bit
//   signed Q2.33); COMP/ROUTE use LO[31:0] sign-extended (pilot consumes [31:0]).
//
// FRAME-ATOMICITY ARGUMENT (zero mid-frame tearing)
//   (1) atomic_ctrl_regbank swaps ALL active regs + epoch in ONE edge at frame_tick.
//   (2) Replay takes N_DESC+1 clk. Frame period = FRAME_BCLK*CLK_PER_BCLK clk.
//       N_DESC+1 < FRAME_BCLK*CLK_PER_BCLK always (30+1 < 256*2), so replay finishes
//       strictly between two RX frame acceptances; a second apply cannot overlap.
//   (3) The pilot's unified scheduler makes EQ/COMP/ROUTE effective for the FIRST
//       top input frame acceptance STRICTLY AFTER each cfg_commit edge. All replay
//       commits land in the same inter-acceptance gap => one unified effective
//       frame F_eff = (#RX frames accepted at the apply edge). No partial packet
//       is ever active (regbank atomic swap + pilot per-packet pend/commit).
//   Host commit spacing (pilot contract): ROUTE >= max(RAMP_SAMPLES,4) frames,
//   COMP >= 4 frames per channel, EQ back-to-back to DISTINCT (chan,band) allowed.
//   EQ/COMP/ROUTE packets for one unified update fit in N_DESC pairs (27 <= 30).
//
// FAILOVER (GAP-12)
//   NUM_CHANNELS crossfaders share control => identical xfade trajectory (phase
//   coherent). pri_in = unit_b_in (remote/stacked Unit B), bak_in = local pilot
//   beat (Unit A). pri_hb = unit_b_ok (level heartbeat: hb_cnt resets every clk
//   while ok; on drop, hb_expired after HB_TIMEOUT_CYCLES => smooth N-sample ramp
//   to Unit A, N=1<<XFADE_SHIFT). force_backup/auto_recover/clear_fault from
//   LIVE_CTRL. active_is_backup/fault_latched/xfade_pos exported from channel 0.
//
// EMERGENCY PINS (independent of the control bus, safety path)
//   hard_mute (input) -> pilot crossbar emergency zero. sat_clear (input) -> pilot
//   sticky clear. sat_sticky / gr_meter / sat_flag / sat_strip / sat_any exported.
//   gr_meter is aligned with the INTERNAL pilot beat (TX frame j carries beat j-2).
// -----------------------------------------------------------------------------
`default_nettype none

module m3a_system_top #(
    parameter int unsigned NUM_CHANNELS        = 8,     // TDM8 loopback default
    parameter int unsigned FS_HZ               = 48000, // metadata; coeffs embed fs
    parameter int          COEFF_FRAC          = 33,    // frozen Gate A1 EQ Q2.33
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,
    parameter int unsigned SEQ_CYCLES_PER_MAC  = 1,
    parameter int unsigned RAMP_SAMPLES        = 96,    // crossbar gain-word ramp
    parameter int unsigned XFADE_SHIFT         = 2,     // failover N = 1<<2 = 4
    parameter int unsigned HB_TIMEOUT_CYCLES   = 1024,  // Unit B watchdog (clk)
    parameter int unsigned RECOVER_HOLD_SAMPLES= 16,
    parameter int unsigned CLK_PER_BCLK        = 8,     // even >= 2
    parameter int unsigned SLOT_BITS           = 32,
    parameter int unsigned AUDIO_BITS          = 24,
    parameter int unsigned NUM_REGS            = 64,
    parameter int unsigned DATA_W              = 32,    // multiple of 8
    parameter int unsigned EPOCH_W             = 16,
    // derived (do not override)
    parameter int unsigned SRCW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1,
    parameter int unsigned DSTW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1,
    parameter int unsigned CFGW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1,
    parameter int unsigned REG_ADDR_W = (NUM_REGS > 1) ? $clog2(NUM_REGS) : 1
) (
    input  wire logic                          clk,
    input  wire logic                          rst,            // sync, active-high

    // Serial RX (framer is BCLK master; RX audio in)
    output wire logic                          rx_bclk_out,
    output wire logic                          rx_fsync_out,
    input  wire logic                          rx_sd_in,

    // Serial TX (processed audio out)
    output wire logic                          tx_bclk_out,
    output wire logic                          tx_fsync_out,
    output wire logic                          tx_sd_out,

    // RX frame boundary strobe (also the regbank frame_boundary)
    output wire logic                          frame_tick,

    // Unit B (primary) parallel audio + health
    input  wire logic [NUM_CHANNELS*24-1:0]    unit_b_in,
    input  wire logic                          unit_b_ok,
    output wire logic                          active_is_backup,
    output wire logic                          fault_latched,
    output wire logic [XFADE_SHIFT:0]          xfade_pos,

    // Generic register write/commit bus -> atomic_ctrl_regbank
    input  wire logic                          reg_we,
    input  wire logic [REG_ADDR_W-1:0]         reg_addr,
    input  wire logic [DATA_W-1:0]             reg_wdata,
    input  wire logic [DATA_W/8-1:0]           reg_be,
    input  wire logic                          reg_commit,
    input  wire logic [EPOCH_W-1:0]            reg_epoch,
    input  wire logic                          reg_scene_recall,
    input  wire logic [REG_ADDR_W-1:0]         reg_rd_addr,
    input  wire logic                          reg_rd_sel_shadow,
    output wire logic [DATA_W-1:0]             reg_rdata,
    output wire logic                          commit_pending,
    output wire logic                          commit_applied,
    output wire logic [EPOCH_W-1:0]            active_epoch,
    output wire logic                          shadow_dirty,
    output wire logic [15:0]                   drop_conflict_cnt,

    // Emergency / status
    input  wire logic                          hard_mute,
    input  wire logic                          sat_clear,
    output wire logic                          sat_sticky,
    output wire logic [NUM_CHANNELS-1:0]       sat_flag,
    output wire logic [NUM_CHANNELS-1:0]       sat_strip,
    output wire logic                          sat_any,
    output wire logic [NUM_CHANNELS*25-1:0]    gr_meter,

    // Framer diagnostics
    output wire logic [31:0]                   rx_overrun_cnt,
    output wire logic [31:0]                   tx_underrun_cnt
);

  // ---- contract-locked local parameters --------------------------------------
  localparam int DW = 24;
  localparam int GW = 25;
  localparam int N_SRC = NUM_CHANNELS;
  localparam int N_DST = NUM_CHANNELS;
  localparam int FRAME_BCLK = NUM_CHANNELS * SLOT_BITS;
  localparam int BBR = (NUM_CHANNELS*5 + 31) / 32;        // bypass_band regs
  localparam int DESC_BASE = BBR + 2;                     // reg0 ctrl, band, reserved
  localparam int N_DESC = (NUM_REGS - DESC_BASE) / 2;     // descriptor pairs
  localparam int IDXW = (N_DESC > 1) ? $clog2(N_DESC) : 1;
  localparam int IDXPW = IDXW;
  localparam logic [IDXPW-1:0] N_DESC_LAST = IDXPW'(N_DESC - 1);
  localparam logic [1:0] RP_IDLE = 2'd0, RP_RUN = 2'd1;

  wire logic rst_n = ~rst;

  // ---- RX framer (frozen module, verbatim) -----------------------------------
  logic [NUM_CHANNELS*DW-1:0] rx_frame;
  logic                       rx_v, rx_r;
  tdm8_i2s_framer #(
      .MODE(1), .N_SLOTS(NUM_CHANNELS), .SLOT_BITS(SLOT_BITS),
      .AUDIO_BITS(AUDIO_BITS), .FSYNC_DELAY_BCLK(0), .CLK_PER_BCLK(CLK_PER_BCLK)
  ) u_rx_framer (
      .clk(clk), .rst_n(rst_n),
      .bclk_out(rx_bclk_out), .fsync_out(rx_fsync_out),
      .sd_out(), .sd_in(rx_sd_in), .frame_tick(frame_tick),
      .tx_data({NUM_CHANNELS*DW{1'b0}}), .tx_valid(1'b0), .tx_ready(),
      .rx_data(rx_frame), .rx_valid(rx_v), .rx_ready(rx_r),
      .tx_underrun_cnt(), .rx_overrun_cnt(rx_overrun_cnt)
  );

  // ---- live controls from the ACTIVE bank (combinational, frame-atomic) ------
  logic [DATA_W-1:0]        live_ctrl;
  logic [NUM_CHANNELS-1:0]  live_byp_eq, live_byp_comp;
  logic [NUM_CHANNELS*5-1:0] live_byp_band;
  logic                     force_backup, auto_recover, clear_fault;
  logic [NUM_REGS*DATA_W-1:0] active_regs;
  assign live_ctrl     = active_regs[0 +: DATA_W];
  assign force_backup  = live_ctrl[0];
  assign auto_recover  = live_ctrl[1];
  assign clear_fault   = live_ctrl[2];
  assign live_byp_eq   = live_ctrl[8 +: NUM_CHANNELS];
  assign live_byp_comp = live_ctrl[16 +: NUM_CHANNELS];
  assign live_byp_band = active_regs[DATA_W +: NUM_CHANNELS*5];

  // ---- atomic control register bank (frozen module, verbatim) ----------------
  atomic_ctrl_regbank #(
      .NUM_REGS(NUM_REGS), .DATA_W(DATA_W), .EPOCH_W(EPOCH_W), .ADDR_W(REG_ADDR_W)
  ) u_regbank (
      .clk(clk), .rst(rst),
      .wr_en(reg_we), .wr_addr(reg_addr), .wr_data(reg_wdata), .wr_be(reg_be),
      .commit_req(reg_commit), .commit_epoch_in(reg_epoch),
      .scene_recall(reg_scene_recall), .frame_boundary(frame_tick),
      .active_regs(active_regs), .active_epoch(active_epoch),
      .commit_pending(commit_pending), .commit_applied(commit_applied),
      .drop_conflict_cnt(drop_conflict_cnt), .shadow_dirty(shadow_dirty),
      .rd_addr(reg_rd_addr), .rd_sel_shadow(reg_rd_sel_shadow), .rd_data(reg_rdata)
  );

  // ---- descriptor replay sequencer (active bank -> pilot cfg_* port) ---------
  logic [1:0]       rp_state;
  logic [IDXPW-1:0] replay_idx;
  logic [31:0]      d_lo, d_hi;
  always_ff @(posedge clk) begin
    if (rst) begin
      rp_state   <= RP_IDLE;
      replay_idx <= {IDXPW{1'b0}};
    end else begin
      case (rp_state)
        RP_IDLE: if (commit_applied) begin
                   rp_state   <= RP_RUN;
                   replay_idx <= {IDXPW{1'b0}};
                 end
        RP_RUN:  if (replay_idx == N_DESC_LAST) rp_state <= RP_IDLE;
                 else replay_idx <= replay_idx + 1'b1;
        default: rp_state <= RP_IDLE;
      endcase
    end
  end

  // ---- pilot cfg_* decode (pure combinational glue, defaults avoid latches) --
  logic        cfg_we, cfg_commit, cfg_det;
  logic [1:0]  cfg_block;
  logic [CFGW-1:0] cfg_chan;
  logic [2:0]  cfg_band, cfg_addr, cfg_ftype;
  logic [SRCW-1:0] cfg_src;
  logic signed [COEFF_FRAC+1:0] cfg_wdata;
  always_comb begin
    cfg_we = 1'b0; cfg_commit = 1'b0; cfg_block = 2'd0;
    cfg_chan = {CFGW{1'b0}}; cfg_band = 3'd0; cfg_src = {SRCW{1'b0}};
    cfg_addr = 3'd0; cfg_ftype = 3'd0; cfg_det = 1'b0;
    cfg_wdata = {(COEFF_FRAC+2){1'b0}};
    d_lo = 32'd0; d_hi = 32'd0;
    if (rp_state == RP_RUN) begin
      d_lo = active_regs[(DESC_BASE + 2*replay_idx)*DATA_W +: DATA_W];
      d_hi = active_regs[(DESC_BASE + 2*replay_idx + 1)*DATA_W +: DATA_W];
      if (d_hi[31]) begin
        cfg_chan  = d_hi[6 +: CFGW];
        cfg_band  = d_hi[12:10];
        cfg_src   = d_hi[13 +: SRCW];
        cfg_addr  = d_hi[19:17];
        cfg_ftype = d_hi[22:20];
        cfg_det   = d_hi[23];
        case (d_hi[5:3])
          3'd1: begin cfg_we = 1'b1; cfg_block = 2'd0;
                      cfg_wdata = $signed({d_hi[2:0], d_lo}); end
          3'd2: begin cfg_we = 1'b1; cfg_block = 2'd1;
                      cfg_wdata = $signed({{(COEFF_FRAC+2-32){d_lo[31]}}, d_lo}); end
          3'd3: begin cfg_we = 1'b1; cfg_block = 2'd2;
                      cfg_wdata = $signed({{(COEFF_FRAC+2-32){d_lo[31]}}, d_lo}); end
          3'd4: begin cfg_commit = 1'b1; cfg_block = 2'd0; end
          3'd5: begin cfg_commit = 1'b1; cfg_block = 2'd1; end
          3'd6: begin cfg_commit = 1'b1; cfg_block = 2'd2; end
          default: ;
        endcase
      end
    end
  end

  // ---- pilot chain (frozen module, verbatim) ---------------------------------
  logic [N_DST*DW-1:0] pilot_y;
  logic                pilot_yv, y_ready;
  m3a_pilot_top #(
      .NUM_CHANNELS(NUM_CHANNELS), .N_SRC(N_SRC), .N_DST(N_DST), .FS_HZ(FS_HZ),
      .COEFF_FRAC(COEFF_FRAC), .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .RAMP_SAMPLES(RAMP_SAMPLES)
  ) u_pilot (
      .clk(clk), .rst(rst),
      .x_in(rx_frame), .x_valid(rx_v), .x_ready(rx_r),
      .y_out(pilot_y), .y_valid(pilot_yv), .y_ready(y_ready),
      .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any),
      .sat_sticky(sat_sticky), .sat_clear(sat_clear), .gr_meter(gr_meter),
      .hard_mute(hard_mute),
      .bypass_eq(live_byp_eq), .bypass_band(live_byp_band), .bypass_comp(live_byp_comp),
      .cfg_we(cfg_we), .cfg_block(cfg_block), .cfg_chan(cfg_chan), .cfg_band(cfg_band),
      .cfg_src(cfg_src), .cfg_addr(cfg_addr), .cfg_wdata(cfg_wdata),
      .cfg_ftype(cfg_ftype), .cfg_det(cfg_det), .cfg_commit(cfg_commit)
  );

  // ---- output skid + crossfader sample strobe --------------------------------
  logic out_valid;
  wire logic tx_ready;
  assign y_ready     = (~out_valid) | tx_ready;
  wire logic y_fire  = pilot_yv & y_ready;
  always_ff @(posedge clk) begin
    if (rst)                        out_valid <= 1'b0;
    else if (y_fire)                out_valid <= 1'b1;
    else if (out_valid && tx_ready) out_valid <= 1'b0;
  end

  // ---- failover crossfader bank (frozen module, verbatim; shared control) ----
  logic signed [DW-1:0] xf_y [0:NUM_CHANNELS-1];
  logic [NUM_CHANNELS-1:0] xf_active, xf_fault;
  logic [XFADE_SHIFT:0]    xf_pos [0:NUM_CHANNELS-1];
  for (genvar c = 0; c < NUM_CHANNELS; c++) begin : g_xfade
    unit_failover_crossfader #(
        .DATA_W(DW), .XFADE_SHIFT(XFADE_SHIFT),
        .HB_TIMEOUT_CYCLES(HB_TIMEOUT_CYCLES),
        .RECOVER_HOLD_SAMPLES(RECOVER_HOLD_SAMPLES)
    ) u_xf (
        .clk(clk), .rst(rst), .sample_en(y_fire),
        .pri_in($signed(unit_b_in[c*DW +: DW])),
        .bak_in($signed(pilot_y[c*DW +: DW])),
        .pri_hb(unit_b_ok), .force_backup(force_backup),
        .auto_recover(auto_recover), .clear_fault(clear_fault),
        .audio_out(xf_y[c]), .active_is_backup(xf_active[c]),
        .fault_latched(xf_fault[c]), .xfade_pos(xf_pos[c])
    );
  end
  assign active_is_backup = xf_active[0];
  assign fault_latched    = xf_fault[0];
  assign xfade_pos        = xf_pos[0];

  logic [NUM_CHANNELS*DW-1:0] xf_frame;
  for (genvar c = 0; c < NUM_CHANNELS; c++) begin : g_xfpack
    assign xf_frame[c*DW +: DW] = xf_y[c];
  end

  // ---- TX framer (frozen module, verbatim) -----------------------------------
  tdm8_i2s_framer #(
      .MODE(1), .N_SLOTS(NUM_CHANNELS), .SLOT_BITS(SLOT_BITS),
      .AUDIO_BITS(AUDIO_BITS), .FSYNC_DELAY_BCLK(0), .CLK_PER_BCLK(CLK_PER_BCLK)
  ) u_tx_framer (
      .clk(clk), .rst_n(rst_n),
      .bclk_out(tx_bclk_out), .fsync_out(tx_fsync_out),
      .sd_out(tx_sd_out), .sd_in(1'b0), .frame_tick(),
      .tx_data(xf_frame), .tx_valid(out_valid), .tx_ready(tx_ready),
      .rx_data(), .rx_valid(), .rx_ready(1'b1),
      .tx_underrun_cnt(tx_underrun_cnt), .rx_overrun_cnt()
  );

endmodule

`default_nettype wire
