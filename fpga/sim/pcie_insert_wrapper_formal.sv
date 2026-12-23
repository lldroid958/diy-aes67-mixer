// -----------------------------------------------------------------------------
// pcie_insert_wrapper_formal -- SymbiYosys (yosys / smtbmc / z3) bmc + cover
//   harness for pcie_insert_wrapper (GAP-11 Phase 1 PCIe insert, frozen contract
//   fpga/golden/contracts/pcie_insert_wrapper.yaml).
//
// ATTACHMENT: the frozen RTL has NO `ifdef FORMAL hook and must NOT be edited,
//   so this file is a TOP-LEVEL WRAPPER (m3a_pilot_top_formal.sv precedent) that
//   instantiates the DUT at fast-formal geometry, plus a property module
//   pcie_insert_props attached with SystemVerilog `bind`.  `bind` elaborates the
//   property instance INSIDE the DUT scope, so internal state is observed through
//   ordinary port connections -- NO dut.* hierarchical references (yosys#647).
//
// Fast-formal geometry (MUST match the wrapper instantiation below; B and L stay
//   at their frozen contract values): N_CH=1, B=8, L=20, DRY_L=20, R=4,
//   RX_SLOTS=4, RX_SEQ_BITS=16.  32x32 numeric bit-exactness is Tier-1 cocotb
//   (test_tier1_pcie_insert.py); 4-state reset/X coverage is the Icarus TB
//   (tb_pcie_insert_reset.sv).  This harness owns the control-plane proofs.
//
// Proven (all inputs free except a 2-cycle power-on reset and legal AXI-Stream
//   source stability):
//   (P1) synchronous active-high reset clears every output / state element; the
//        first L=20 accepted samples output EXACT 0 with sat_flag=0 and y_valid
//        deterministic (set on acceptance, cleared on drain, never spurious).
//   (P2) fade gain a_q in [0, 2^30] always; WET=>a_q==0, DRY=>a_q==2^30; dry-align
//        pointer wr_ptr < DRY_L and coherent with smp_cnt; wet-return j_cnt /
//        play_blk / rd_slot / tx_j / tx_blk coherent (never corrupt / OOB); live
//        wet reads only ever hit a committed, seq-matched, on-time slot.
//   (P3) missed/late RX block at a playout boundary => WET->TO_DRY, a_q ramps
//        monotonically to 2^30 with per-sample step <= 2^28 (no over/underflow),
//        exact endpoint after R samples; DRY+miss stays DRY; recovery DRY->TO_WET
//        ->WET symmetric; wet side holds last-good during TO_DRY/DRY; late blocks
//        are discarded and never committed/played.
//   (P4) cover: steady pure-wet active, watchdog timeout to pure-dry, clean
//        recovery back to wet (plus anti-vacuity covers).
//
// Run (repo root): sby -f fpga/sim/pcie_insert_wrapper.sby bmc cover
// Results: PENDING CI -- not executed in the authoring environment (AGENTS Sec.2.1).
// -----------------------------------------------------------------------------
`default_nettype none

// =============================================================================
// Property module -- bound into pcie_insert_wrapper.  Port widths are pinned to
// the fast-formal geometry above (N_CH=1 => JW=3, KW=2, SW=2, RXW=3, DPW=5).
// =============================================================================
module pcie_insert_props (
    input wire logic        clk,
    input wire logic        rst,
    // handshakes / control (DUT internals, plain nets)
    input wire logic        in_fire, out_fire, tx_fire, rx_fire,
    input wire logic [31:0] smp_cnt,
    input wire logic        started,
    input wire logic [2:0]  j_cnt,
    input wire logic [31:0] play_blk,
    input wire logic [2:0]  tx_j,
    input wire logic [15:0] tx_blk,
    input wire logic [4:0]  wr_ptr,
    input wire logic [1:0]  st,
    input wire logic [1:0]  k,
    input wire logic [31:0] a_start,
    input wire logic [31:0] a_cur,
    input wire logic        boundary, blk_ok, live,
    input wire logic [1:0]  rd_slot,
    input wire logic [2:0]  stg_wc,
    input wire logic [15:0] stg_seq,
    input wire logic        rx_commit_ok,
    input wire logic [15:0] dma_rx_seq,
    // flattened arrays (constant-index reads in the bind connection)
    input wire logic [3:0]   f_slot_valid,
    input wire logic [63:0]  f_slot_seq,
    input wire logic [127:0] f_slot_arr,
    input wire logic [479:0] f_dry_flat,
    input wire logic signed [23:0] hold0,
    input wire logic signed [23:0] wet_sel0,
    input wire logic signed [23:0] x_cl0,
    // DUT boundary ports
    input wire logic [23:0] y_out,
    input wire logic        sat_flag0,
    input wire logic        y_valid,
    input wire logic        x_ready,
    input wire logic [31:0] dma_tx_data,
    input wire logic [2:0]  dma_tx_smp,
    input wire logic [15:0] dma_tx_blk,
    input wire logic        dma_tx_last, dma_tx_valid,
    input wire logic        dma_rx_ready, dma_rx_discard,
    input wire logic [1:0]  wd_state,
    input wire logic [31:0] wd_a_q,
    input wire logic        miss_pulse, recov_pulse
);
  localparam logic [1:0] WET = 2'd0, TO_DRY = 2'd1, DRY = 2'd2, TO_WET = 2'd3;
  localparam logic [31:0] UNITY = 32'h4000_0000;   // 2^30 (pure dry)
  localparam logic [31:0] STEP  = 32'h1000_0000;   // ceil(2^30 / R=4) = 2^28
  localparam int L = 20, B = 8, DRY_L = 20, R = 4;
  localparam logic [1:0] K_END   = R - 1;          // 3
  localparam logic [2:0] J_LAST  = B - 1;          // 7
  localparam logic [2:0] RX_LAST = 8 - 1;          // N_CH*B - 1 = 7

  reg f_pv = 1'b0;
  reg f_seen_dry = 1'b0;
  always @(posedge clk) begin
    f_pv <= 1'b1;
    if (rst)            f_seen_dry <= 1'b0;
    else if (st == DRY) f_seen_dry <= 1'b1;
  end

  // ---------------------------------------------------------------------------
  // ASSERTIONS
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (f_pv) begin

      // (P1) synchronous active-high reset clears outputs AND state -----------
      if ($past(rst)) begin
        a_rst_yout:   assert (y_out == 24'd0);
        a_rst_sat:    assert (sat_flag0 == 1'b0);
        a_rst_yv:     assert (y_valid == 1'b0);
        a_rst_xr:     assert (x_ready == 1'b1);
        a_rst_txd:    assert (dma_tx_data == 32'd0);
        a_rst_txs:    assert (dma_tx_smp == 3'd0 && dma_tx_blk == 16'd0);
        a_rst_txl:    assert (dma_tx_last == 1'b0 && dma_tx_valid == 1'b0);
        a_rst_wd:     assert (wd_state == WET && wd_a_q == 32'd0);
        a_rst_pulse:  assert (miss_pulse == 1'b0 && recov_pulse == 1'b0
                              && dma_rx_discard == 1'b0);
        a_rst_cnt:    assert (smp_cnt == 32'd0 && started == 1'b0
                              && j_cnt == 3'd0 && play_blk == 32'd0);
        a_rst_txp:    assert (tx_j == 3'd0 && tx_blk == 16'd0 && wr_ptr == 5'd0);
        a_rst_fsm:    assert (st == WET && k == 2'd0 && a_start == 32'd0
                              && a_cur == 32'd0);
        a_rst_stg:    assert (stg_wc == 3'd0 && stg_seq == 16'd0);
        a_rst_slots:  assert (f_slot_valid == 4'd0 && f_slot_seq == 64'd0
                              && f_slot_arr == 128'd0);
        a_rst_dry:    assert (f_dry_flat == 480'd0 && hold0 == 24'sd0);
      end

      if (!rst) begin
        // (P2) fade-gain range + steady-state endpoints ----------------------
        a_aq_bound:    assert (a_cur <= UNITY);
        a_wdaq_bound:  assert (wd_a_q <= UNITY);
        a_wet_zero:    assert (st != WET || a_cur == 32'd0);
        a_dry_unity:   assert (st != DRY || a_cur == UNITY);
        a_todry_val:   assert (st != TO_DRY
                               || (k != 2'd0 && a_cur == {2'b0, k, 28'b0}));
        a_towet_val:   assert (st != TO_WET
                               || (k != 2'd0 && a_cur == (UNITY - {2'b0, k, 28'b0})));
        a_astart:      assert ((st != TO_DRY || a_start == 32'd0)
                               && (st != TO_WET || a_start == UNITY));

        // (P2) dry-align / wet-return pointer integrity ----------------------
        a_wrptr_bound: assert (wr_ptr < DRY_L);
        a_wrptr_coh:   assert (wr_ptr == (smp_cnt % DRY_L));
        a_txj_coh:     assert (tx_j == smp_cnt[2:0]);
        a_txblk_coh:   assert (tx_blk == smp_cnt[18:3]);
        a_started_coh: assert (started == (smp_cnt >= L));
        a_jcnt_coh:    assert (j_cnt == (started ? (smp_cnt[2:0] + 3'd4) : 3'd0));
        a_playblk_coh: assert (play_blk == (started ? ((smp_cnt - L) >> 3) : 32'd0));
        a_rdslot:      assert (rd_slot == play_blk[1:0]);
        a_stgwc_bound: assert (stg_wc <= RX_LAST);
        // R <= B => every fade completes inside one block: boundaries see only
        // steady states (contract "no mid-fade table flap").
        a_bnd_steady:  assert (!boundary || st == WET || st == DRY);

        // (P3) live wet gather only from a committed, seq-matched, on-time slot
        if (live) begin
          a_live_valid: assert (f_slot_valid[rd_slot]);
          a_live_seq:   assert (f_slot_seq[rd_slot*16 +: 16] == play_blk[15:0]);
          a_live_arr:   assert (f_slot_arr[rd_slot*32 +: 32] < smp_cnt);
        end
        // every committed RX block is strictly on-time (arr < 8*seq + 20)
        if (rx_fire && stg_wc == RX_LAST && rx_commit_ok)
          a_commit_ontime: assert (smp_cnt < ({13'd0, dma_rx_seq, 3'd0} + L));

        // structural DMA pack / ready
        a_tx_lowbyte:  assert (dma_tx_data[7:0] == 8'h00);
        a_rxready:     assert (dma_rx_ready == 1'b1);
      end

      // (P3) per-accepted-sample watchdog evolution --------------------------
      if ($past(in_fire && !rst)) begin
        case ($past(st))
          WET:    a_fsm_wet:    assert (st == WET    || st == TO_DRY);
          TO_DRY: a_fsm_todry:  assert (st == TO_DRY || st == DRY);
          DRY:    a_fsm_dry:    assert (st == DRY    || st == TO_WET);
          TO_WET: a_fsm_towet:  assert (st == TO_WET || st == WET);
          default: a_fsm_legal: assert (1'b0);
        endcase
        // monotone ramp, bounded step (no overflow / underflow)
        if ($past(st) == TO_DRY) begin
          a_todry_mono: assert (a_cur >= $past(a_cur));
          a_todry_step: assert ((a_cur - $past(a_cur)) <= STEP);
        end
        if ($past(st) == TO_WET) begin
          a_towet_mono: assert (a_cur <= $past(a_cur));
          a_towet_step: assert (($past(a_cur) - a_cur) <= STEP);
        end
        // exact endpoint after R samples
        if ($past(st) == TO_DRY && $past(k) == K_END)
          a_todry_end: assert (a_cur == UNITY && st == DRY);
        if ($past(st) == TO_WET && $past(k) == K_END)
          a_towet_end: assert (a_cur == 32'd0 && st == WET);
        // telemetry pulses exactly at the boundary decision
        a_miss_pulse:  assert (miss_pulse == $past(boundary && !blk_ok));
        a_recov_pulse: assert (recov_pulse == $past(boundary && blk_ok && st == DRY));
        // wet-hold register: track live words, hold otherwise
        if ($past(live)) a_hold_live: assert (hold0 == $past(wet_sel0));
        else             a_hold_hold: assert (hold0 == $past(hold0));
        // TX framing + 24-in-32 pack of the accepted sample
        a_tx_smp:  assert (dma_tx_smp == $past(tx_j));
        a_tx_blk:  assert (dma_tx_blk == $past(tx_blk));
        a_tx_last: assert (dma_tx_last == ($past(tx_j) == J_LAST));
        a_tx_pack: assert (dma_tx_data[31:8] == $past(x_cl0));
        // deterministic y_valid; first L accepted samples are EXACT zero
        a_yv_set:  assert (y_valid == 1'b1);
        if ($past(smp_cnt) < L) begin
          a_prefix_zero: assert (y_out == 24'd0);
          a_prefix_sat:  assert (sat_flag0 == 1'b0);
        end
      end

      // state holds without an accepted sample
      if ($past(!in_fire && !rst)) begin
        a_fsm_hold: assert (st == $past(st));
        a_aq_hold:  assert (a_cur == $past(a_cur));
      end

      // deterministic valid / discard next-state functions
      if (!$past(rst)) begin
        a_yv_det:  assert (y_valid == ($past(in_fire) ? 1'b1
                                       : ($past(out_fire) ? 1'b0 : $past(y_valid))));
        a_txv_det: assert (dma_tx_valid == ($past(in_fire) ? 1'b1
                                       : ($past(tx_fire) ? 1'b0 : $past(dma_tx_valid))));
        a_disc_det: assert (dma_rx_discard
                            == $past(rx_fire && stg_wc == RX_LAST && !rx_commit_ok));
      end

      // AXI-Stream master stability under backpressure
      if ($past(y_valid && !y_ready && !rst)) begin
        a_stall_yv:  assert (y_valid);
        a_stall_yo:  assert ($stable(y_out));
        a_stall_sat: assert ($stable(sat_flag0));
        a_stall_wd:  assert ($stable(wd_state) && $stable(wd_a_q));
      end
      if ($past(dma_tx_valid && !dma_tx_ready && !rst)) begin
        a_stall_txv: assert (dma_tx_valid);
        a_stall_txd: assert ($stable(dma_tx_data) && $stable(dma_tx_smp)
                             && $stable(dma_tx_blk) && $stable(dma_tx_last));
      end
    end
  end

  // ---------------------------------------------------------------------------
  // COVER PROPERTIES (task goal 4 + anti-vacuity)
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (f_pv && !rst) begin
      // (a) steady-state pure-wet active
      c_wet_active:  cover (started && st == WET && live && out_fire && a_cur == 32'd0);
      // (b) watchdog timeout into pure-dry fallback
      c_dry_fallback: cover (started && st == DRY && a_cur == UNITY && out_fire);
      // (c) clean recovery back to wet (after having been DRY since last reset)
      c_recovery:    cover (f_seen_dry && started && st == WET && live && out_fire
                            && a_cur == 32'd0);
      c_to_dry:      cover (st == TO_DRY && out_fire);
      c_to_wet:      cover (st == TO_WET && out_fire);
      c_miss:        cover (miss_pulse && out_fire);
      c_recov:       cover (recov_pulse && out_fire);
      c_discard:     cover (dma_rx_discard);
      c_stall:       cover (y_valid && !y_ready);
      c_prefix:      cover (out_fire && smp_cnt <= L);
    end
    if (f_pv) begin
      c_mid_reset:   cover ($past(started && !rst) && rst);
      c_recov_done:  cover ($past(st == TO_WET && !rst) && st == WET);
    end
  end
endmodule

// =============================================================================
// Bind the property module into every pcie_insert_wrapper instance.  All
// connections are plain nets, constant-index selects, or concatenations --
// elaborated in the DUT scope (no hierarchical references).
// =============================================================================
bind pcie_insert_wrapper pcie_insert_props u_props (
    .clk(clk), .rst(rst),
    .in_fire(in_fire), .out_fire(out_fire), .tx_fire(tx_fire), .rx_fire(rx_fire),
    .smp_cnt(smp_cnt), .started(started), .j_cnt(j_cnt), .play_blk(play_blk),
    .tx_j(tx_j), .tx_blk(tx_blk), .wr_ptr(wr_ptr),
    .st(st), .k(k), .a_start(a_start), .a_cur(a_cur),
    .boundary(boundary), .blk_ok(blk_ok), .live(live),
    .rd_slot(rd_slot), .stg_wc(stg_wc), .stg_seq(stg_seq),
    .rx_commit_ok(rx_commit_ok), .dma_rx_seq(dma_rx_seq),
    .f_slot_valid({slot_valid[3], slot_valid[2], slot_valid[1], slot_valid[0]}),
    .f_slot_seq({slot_seq[3], slot_seq[2], slot_seq[1], slot_seq[0]}),
    .f_slot_arr({slot_arr[3], slot_arr[2], slot_arr[1], slot_arr[0]}),
    .f_dry_flat({dry_mem[19][0], dry_mem[18][0], dry_mem[17][0], dry_mem[16][0],
                 dry_mem[15][0], dry_mem[14][0], dry_mem[13][0], dry_mem[12][0],
                 dry_mem[11][0], dry_mem[10][0], dry_mem[9][0],  dry_mem[8][0],
                 dry_mem[7][0],  dry_mem[6][0],  dry_mem[5][0],  dry_mem[4][0],
                 dry_mem[3][0],  dry_mem[2][0],  dry_mem[1][0],  dry_mem[0][0]}),
    .hold0(hold_q[0]), .wet_sel0(wet_sel[0]), .x_cl0(x_clamped[0]),
    .y_out(y_out), .sat_flag0(sat_flag[0]), .y_valid(y_valid), .x_ready(x_ready),
    .dma_tx_data(dma_tx_data), .dma_tx_smp(dma_tx_smp), .dma_tx_blk(dma_tx_blk),
    .dma_tx_last(dma_tx_last), .dma_tx_valid(dma_tx_valid),
    .dma_rx_ready(dma_rx_ready), .dma_rx_discard(dma_rx_discard),
    .wd_state(wd_state), .wd_a_q(wd_a_q),
    .miss_pulse(miss_pulse), .recov_pulse(recov_pulse)
);

// =============================================================================
// Top-level formal wrapper: free stimulus + DUT at fast-formal geometry.
// =============================================================================
module pcie_insert_wrapper_formal (
    input logic clk,
    input logic rst
);
  // Fast config -- B and L frozen; N_CH reduced for formal tractability.
  localparam int NC = 1, B = 8, L = 20, DRY_L = 20, R = 4, RX_SLOTS = 4, SEQW = 16;

  // ---- free stimulus (undriven regs => $anyseq) -----------------------------
  reg  [NC*24-1:0] x_in;
  reg              x_valid;
  wire             x_ready;
  wire [NC*24-1:0] y_out;
  wire [NC-1:0]    sat_flag;
  wire             y_valid;
  reg              y_ready;
  wire [NC*32-1:0] dma_tx_data;
  wire [2:0]       dma_tx_smp;
  wire [SEQW-1:0]  dma_tx_blk;
  wire             dma_tx_last, dma_tx_valid;
  reg              dma_tx_ready;
  reg  [31:0]      dma_rx_data;
  reg              dma_rx_sat;
  reg  [SEQW-1:0]  dma_rx_seq;
  reg              dma_rx_last, dma_rx_valid;
  wire             dma_rx_ready;
  wire [1:0]       wd_state;
  wire [31:0]      wd_a_q;
  wire             miss_pulse, recov_pulse, dma_rx_discard;

  pcie_insert_wrapper #(
      .N_CH(NC), .B(B), .L(L), .DRY_L(DRY_L), .R(R),
      .RX_SLOTS(RX_SLOTS), .RX_SEQ_BITS(SEQW)
  ) dut (
      .clk(clk), .rst(rst),
      .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
      .y_out(y_out), .sat_flag(sat_flag), .y_valid(y_valid), .y_ready(y_ready),
      .dma_tx_data(dma_tx_data), .dma_tx_smp(dma_tx_smp), .dma_tx_blk(dma_tx_blk),
      .dma_tx_last(dma_tx_last), .dma_tx_valid(dma_tx_valid), .dma_tx_ready(dma_tx_ready),
      .dma_rx_data(dma_rx_data), .dma_rx_sat(dma_rx_sat), .dma_rx_seq(dma_rx_seq),
      .dma_rx_last(dma_rx_last), .dma_rx_valid(dma_rx_valid), .dma_rx_ready(dma_rx_ready),
      .wd_state(wd_state), .wd_a_q(wd_a_q),
      .miss_pulse(miss_pulse), .recov_pulse(recov_pulse), .dma_rx_discard(dma_rx_discard)
  );

  // ---- reset policy: rst high for the first 2 cycles, then fully free --------
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- legal AXI-Stream source stability under backpressure ------------------
  reg f_pv = 1'b0;
  always @(posedge clk) f_pv <= 1'b1;
  always @(posedge clk) begin
    if (f_pv && $past(x_valid && !x_ready && !rst))
      assume (x_valid && $stable(x_in));
  end
endmodule

`default_nettype wire
