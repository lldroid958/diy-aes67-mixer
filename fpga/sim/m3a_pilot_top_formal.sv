// =============================================================================
// FORMAL-ONLY ABSTRACTION of biquad_cascade_5band (NOT the frozen RTL).
//
// WHY THIS EXISTS (real finding, see reports/AUDIT-m3a-scoreboards.md):
//   fpga/rtl/biquad_cascade_5band.sv uses the `return` statement in its six helper
//   functions (rnd/sat_s/sat_hit/cx/sx/dx).  The CI Yosys read_verilog frontend has
//   NO `return` token (frontends/verilog/verilog_lexer.l) and cannot parse it; the
//   sibling svf_tpt_band.sv deliberately assigns the function name instead.  The
//   real biquad has only ever been run through Verilator/Icarus/Vivado, never Yosys.
//   We must NOT edit frozen RTL, so this harness supplies a CONTROL-FAITHFUL,
//   DATAPATH-ABSTRACTED stand-in: the sequencer / handshake / stream-register timing
//   is transcribed verbatim (it is data-independent), while the 89-bit SVF math is
//   replaced by $anyseq.  All glue invariants depend only on this control timing,
//   so the proofs carry over to the real biquad.  The per-(channel,band) coefficient
//   double-buffer is leaf-owned (Tier-1 _EqMirror + svf_tpt_band formal) and omitted
//   here because it cannot affect top-level glue timing.
// =============================================================================
`default_nettype none
module biquad_cascade_5band #(
    parameter int unsigned FS_HZ               = 48000,
    parameter int          COEFF_FRAC          = 33,
    parameter int unsigned NUM_CHANNELS        = 1,
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,
    parameter int unsigned CHW = (NUM_CHANNELS > 1) ? $clog2(NUM_CHANNELS) : 1
) (
    input  wire logic                     clk, rst,
    input  wire logic signed [23:0]       x_in,
    input  wire logic [CHW-1:0]           x_chan,
    input  wire logic                     x_valid,
    output wire logic                     x_ready,
    output logic signed [23:0]            y_out,
    output logic [CHW-1:0]                y_chan,
    output logic                          y_valid,
    input  wire logic                     y_ready,
    output logic                          sat_flag,
    output logic                          sat_sticky,
    input  wire logic                     sat_clear,
    input  wire logic                     bypass,
    input  wire logic [4:0]               band_bypass,
    input  wire logic                     coef_we,
    input  wire logic [CHW-1:0]           coef_chan,
    input  wire logic [2:0]               coef_band,
    input  wire logic [2:0]               coef_addr,
    input  wire logic signed [COEFF_FRAC+1:0] coef_wdata,
    input  wire logic [2:0]               coef_ftype,
    input  wire logic                     coef_commit
);
  localparam int CCW = (SEQ_CYCLES_PER_BAND > 1) ? $clog2(SEQ_CYCLES_PER_BAND) : 1;
  localparam logic [CCW-1:0] CC_LAST = SEQ_CYCLES_PER_BAND - 1;

  logic busy; logic [2:0] bidx; logic [CCW-1:0] ccnt;
  logic [CHW-1:0] chan_work; logic f_acc;

  // abstracted SVF datapath (control timing below is verbatim from the real RTL)
  (* anyseq *) logic signed [23:0] f_y_band;
  (* anyseq *) logic               f_band;

  assign x_ready = (~busy) & ((~y_valid) | y_ready);
  wire logic in_fire   = x_valid & x_ready;
  wire logic out_fire  = y_valid & y_ready;
  wire logic band_done = busy & (ccnt == CC_LAST);
  wire logic seq_done  = band_done & (bidx == 3'd4);
  wire logic f_final   = f_acc | f_band;

  always_ff @(posedge clk) begin
    if (rst) begin
      busy <= 1'b0; bidx <= 3'd0; ccnt <= '0; chan_work <= '0; f_acc <= 1'b0;
      y_out <= '0; y_chan <= '0; y_valid <= 1'b0; sat_flag <= 1'b0; sat_sticky <= 1'b0;
    end else begin
      if (seq_done) begin
        y_out <= f_y_band; y_chan <= chan_work; sat_flag <= f_final; y_valid <= 1'b1;
      end else if (out_fire) y_valid <= 1'b0;
      if (sat_clear) sat_sticky <= 1'b0;
      else if (seq_done && f_final) sat_sticky <= 1'b1;
      if (in_fire) begin
        busy <= 1'b1; bidx <= 3'd0; ccnt <= '0; chan_work <= x_chan; f_acc <= 1'b0;
      end else if (busy) begin
        if (band_done) begin
          f_acc <= f_acc | f_band;
          if (seq_done) busy <= 1'b0;
          else begin bidx <= bidx + 3'd1; ccnt <= '0; end
        end else ccnt <= ccnt + 1'b1;
      end
    end
  end
endmodule
`default_nettype wire

// -----------------------------------------------------------------------------
// m3a_pilot_top_formal — SymbiYosys formal harness (TOP-LEVEL GLUE ONLY) for
//                        m3a_pilot_top: unified cfg_* commit scheduler, 1-deep
//                        frame skid, lockstep strip backpressure, crossbar commit
//                        alignment.  Engine: yosys + smtbmc + z3 (CI toolchain).
//
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md Sec.5 (zero-tolerance
//            structural assertions).  Numeric bit-exactness is Tier-1 / Gate B1
//            (test_tier1_m3a.py); EQ/COMP/crossbar arithmetic is NOT re-proven here.
//
// Run (repo root):  python3 fpga/sim/gen_comp_luts.py
//   sby --prefix build/m3a_formal -f fpga/sim/m3a_pilot_top.sby bmc cover
// Results: NOT RUN — PENDING LOCAL VERIFICATION (AGENTS.md Sec.2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module m3a_pilot_top_formal (
    input logic clk,
    input logic rst
);
  // Fast config — MUST match the chparam in m3a_pilot_top.sby.
  localparam int NC = 2, NS = 2, ND = 2, RAMP = 4;
  localparam int SRCW = 1, DSTW = 1, CFGW = 1;
  localparam int DW = 24, GW = 25, NB = 5;
  localparam int MAX_IN_FLIGHT = 4;   // EQ(1) + COMP(1) + skid(1) + XB(1)
  localparam int UPSTREAM_MAX  = 3;   // EQ(1) + COMP(1) + skid(1)
  localparam logic [1:0] BLK_EQ = 2'd0, BLK_COMP = 2'd1, BLK_ROUTE = 2'd2;

  // ---- free stimulus (independent symbolic environment inputs) ------------------------------
  (* anyseq *) reg  [NC*DW-1:0] x_in;
  (* anyseq *) reg              x_valid;
  wire             x_ready;
  wire [ND*DW-1:0] y_out;
  wire             y_valid;
  (* anyseq *) reg              y_ready;
  wire [ND-1:0]    sat_flag;
  wire [NC-1:0]    sat_strip;
  wire             sat_any;
  wire             sat_sticky;
  (* anyseq *) reg              sat_clear;
  wire [NC*GW-1:0] gr_meter;
  (* anyseq *) reg              hard_mute;
  (* anyseq *) reg  [NC-1:0]    bypass_eq;
  (* anyseq *) reg  [NC*NB-1:0] bypass_band;
  (* anyseq *) reg  [NC-1:0]    bypass_comp;
  (* anyseq *) reg              cfg_we;
  (* anyseq *) reg  [1:0]       cfg_block;
  (* anyseq *) reg  [CFGW-1:0]  cfg_chan;
  (* anyseq *) reg  [2:0]       cfg_band;
  (* anyseq *) reg  [SRCW-1:0]  cfg_src;
  (* anyseq *) reg  [2:0]       cfg_addr;
  (* anyseq *) reg  signed [34:0] cfg_wdata;   // COEFF_FRAC+2 = 35
  (* anyseq *) reg  [2:0]       cfg_ftype;
  (* anyseq *) reg              cfg_det;
  (* anyseq *) reg              cfg_commit;

  // ---- DUT internals exposed as ports by the .sby `expose` step --------------
  wire             hold_valid;
  wire [NC-1:0]    cp_pend;
  wire [NC-1:0]    cp_commit_r;
  wire             route_commit_r;
  wire             rt_pend;
  wire [31:0]      rt_target;
  wire [31:0]      in_count;
  wire [31:0]      xb_count;
  wire             xb_in_fire;

  m3a_pilot_top #(
    .NUM_CHANNELS(NC), .N_SRC(NS), .N_DST(ND), .RAMP_SAMPLES(RAMP),
    .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1)
  ) u_dut (
    .clk(clk), .rst(rst),
    .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
    .y_out(y_out), .y_valid(y_valid), .y_ready(y_ready),
    .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any),
    .sat_sticky(sat_sticky), .sat_clear(sat_clear), .gr_meter(gr_meter),
    .hard_mute(hard_mute),
    .bypass_eq(bypass_eq), .bypass_band(bypass_band), .bypass_comp(bypass_comp),
    .cfg_we(cfg_we), .cfg_block(cfg_block), .cfg_chan(cfg_chan), .cfg_band(cfg_band),
    .cfg_src(cfg_src), .cfg_addr(cfg_addr), .cfg_wdata(cfg_wdata),
    .cfg_ftype(cfg_ftype), .cfg_det(cfg_det), .cfg_commit(cfg_commit),
    .f_hold_valid(hold_valid), .f_cp_pend(cp_pend), .f_cp_commit_r(cp_commit_r),
    .f_route_commit_r(route_commit_r), .f_rt_pend(rt_pend), .f_rt_target(rt_target),
    .f_in_count(in_count), .f_xb_count(xb_count), .f_xb_in_fire(xb_in_fire)
  );

  wire top_in_fire = x_valid & x_ready;
  wire out_fire    = y_valid & y_ready;

  // ---- reset policy: rst high for the first 2 cycles, then fully free --------
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  // ---- bounded in-flight frame counter (accepted_in - accepted_out) ----------
  reg [3:0]  f_inflight;
  reg [31:0] f_out_count;
  always @(posedge clk) begin
    if (rst) begin
      f_inflight  <= 4'd0;
      f_out_count <= 32'd0;
    end else begin
      f_inflight  <= f_inflight + (top_in_fire ? 4'd1 : 4'd0)
                                - (out_fire    ? 4'd1 : 4'd0);
      f_out_count <= f_out_count + (out_fire ? 32'd1 : 32'd0);
    end
  end

  // ---- write-before-commit "shadow dirty" trackers (host protocol model) -----
  reg eq_dirty [0:NC-1][0:NB-1];
  reg cp_dirty [0:NC-1];
  reg rt_dirty;
  always @(posedge clk) begin
    if (rst) begin
      for (int ci = 0; ci < NC; ci = ci + 1) begin
        cp_dirty[ci] <= 1'b0;
        for (int bi = 0; bi < NB; bi = bi + 1) eq_dirty[ci][bi] <= 1'b0;
      end
      rt_dirty <= 1'b0;
    end else begin
      if (cfg_we) begin
        if (cfg_block == BLK_EQ && cfg_band < NB) eq_dirty[cfg_chan][cfg_band] <= 1'b1;
        if (cfg_block == BLK_COMP)                cp_dirty[cfg_chan]           <= 1'b1;
        if (cfg_block == BLK_ROUTE)               rt_dirty                     <= 1'b1;
      end
      if (cfg_commit) begin
        if (cfg_block == BLK_EQ && cfg_band < NB) eq_dirty[cfg_chan][cfg_band] <= 1'b0;
        if (cfg_block == BLK_COMP)                cp_dirty[cfg_chan]           <= 1'b0;
        if (cfg_block == BLK_ROUTE)               rt_dirty                     <= 1'b0;
      end
    end
  end

  // ---- ROUTE alignment tracker: first crossbar acceptance after the pulse ----
  reg        f_rt_wait;
  reg [31:0] f_rt_expect;
  always @(posedge clk) begin
    if (rst) begin
      f_rt_wait   <= 1'b0;
      f_rt_expect <= 32'd0;
    end else begin
      if (f_past_valid && route_commit_r) begin
        f_rt_wait   <= 1'b1;
        f_rt_expect <= $past(rt_target);
      end else if (f_rt_wait && xb_in_fire) begin
        f_rt_wait   <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // ASSUMPTIONS
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    assume (cfg_block != 2'd3);
    if (cfg_we || cfg_commit) begin
      if (cfg_block == BLK_EQ)    assume (cfg_band < NB);
      if (cfg_block == BLK_ROUTE) begin assume (cfg_chan < ND); assume (cfg_src < NS); end
      else                        assume (cfg_chan < NC);
    end
    if (cfg_commit) begin
      if (cfg_block == BLK_EQ && cfg_band < NB) assume (eq_dirty[cfg_chan][cfg_band]);
      if (cfg_block == BLK_COMP)                assume (cp_dirty[cfg_chan]);
      if (cfg_block == BLK_ROUTE)               assume (rt_dirty);
    end
  end

  // ---------------------------------------------------------------------------
  // ASSERTIONS
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (f_past_valid) begin

      // (P1) RESET INVARIANTS
      if ($past(rst)) begin
        a_rst_yv:     assert (y_valid == 1'b0);
        a_rst_yo:     assert (y_out   == {ND*DW{1'b0}});
        a_rst_sf:     assert (sat_flag == {ND{1'b0}});
        a_rst_ss:     assert (sat_strip == {NC{1'b0}});
        a_rst_gr:     assert (gr_meter == {NC*GW{1'b0}});
        a_rst_sticky: assert (sat_sticky == 1'b0);
        a_rst_xr:     assert (x_ready == 1'b1);
        a_rst_skid:   assert (hold_valid == 1'b0);
        a_rst_cpp:    assert (cp_pend == {NC{1'b0}});
        a_rst_cpc:    assert (cp_commit_r == {NC{1'b0}});
        a_rst_rc:     assert (route_commit_r == 1'b0);
        a_rst_rtp:    assert (rt_pend == 1'b0);
        a_rst_in:     assert (in_count == 32'd0);
        a_rst_xb:     assert (xb_count == 32'd0);
      end

      // (P2) AXI-STREAM MASTER STABILITY under backpressure
      if ($past(y_valid && !y_ready && !rst)) begin
        a_stall_yv: assert (y_valid);
        a_stall_yo: assert ($stable(y_out));
        a_stall_sf: assert ($stable(sat_flag));
        a_stall_ss: assert ($stable(sat_strip));
        a_stall_gr: assert ($stable(gr_meter));
        a_stall_sa: assert ($stable(sat_any));
      end

      // (P3) NO DROP / NO DUP
      if (!rst) begin
        a_xb_le_in:   assert (in_count >= xb_count);
        a_up_bound:   assert ((in_count - xb_count) <= UPSTREAM_MAX);
        a_fl_bound:   assert (f_inflight <= MAX_IN_FLIGHT);
        a_fl_xcheck:  assert ({28'd0, f_inflight} == (in_count - f_out_count));
        a_valid_fl:   assert (!(y_valid && f_inflight == 4'd0));
      end

      // (P4) COMP COMMIT SCHEDULER
      for (int c = 0; c < NC; c = c + 1) begin
        assert (!cp_commit_r[c] || $past(top_in_fire && cp_pend[c] && !rst));
        if ($past(cfg_commit && cfg_block == BLK_COMP && int'(cfg_chan) == c && !rst))
          assert (cp_pend[c]);
        if ($past(top_in_fire && cp_pend[c] && !rst)
            && !$past(cfg_commit && cfg_block == BLK_COMP && int'(cfg_chan) == c))
          assert (!cp_pend[c]);
      end
      if ($past(!top_in_fire || rst)) a_cp_nospur: assert (cp_commit_r == {NC{1'b0}});

      // (P5) ROUTE COMMIT SCHEDULER
      a_rt_pulse: assert (!route_commit_r || $past(rt_pend && (xb_count == rt_target) && !rst));
      if ($past(!rt_pend || (xb_count != rt_target) || rst))
        a_rt_nospur: assert (!route_commit_r);
      a_rt_gap: assert (!route_commit_r || !xb_in_fire);
      if ($past(cfg_commit && cfg_block == BLK_ROUTE && !rst)
          && !(cfg_commit && cfg_block == BLK_ROUTE)) begin
        a_rt_set:    assert (rt_pend);
        a_rt_target: assert (rt_target == ($past(in_count) + ($past(top_in_fire) ? 32'd1 : 32'd0)));
      end
      if ($past(rt_pend && (xb_count == rt_target) && !rst)
          && !$past(cfg_commit && cfg_block == BLK_ROUTE))
        a_rt_clr: assert (!rt_pend);
      if (f_rt_wait && xb_in_fire && !rst)
        a_rt_align: assert (xb_count == f_rt_expect);
    end
  end

  // ---------------------------------------------------------------------------
  // COVER PROPERTIES
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst) begin
      c_in_fire:        cover (top_in_fire);
      c_out_fire:       cover (out_fire);
      c_stall:          cover (y_valid && !y_ready);
      c_drain:          cover (!top_in_fire && y_valid);
      c_full:           cover (f_inflight == 4'd4);
      c_cp_pulse:       cover (cp_commit_r != {NC{1'b0}});
      c_rt_pulse:       cover (route_commit_r);
      c_simultaneous:   cover (top_in_fire && xb_in_fire);
      c_bp_fill:        cover (y_valid && !y_ready && top_in_fire);
    end
    if (f_past_valid && !rst) begin
      c_stall_release:  cover ($past(y_valid && !y_ready && !rst) && out_fire);
      c_eq_b2b:         cover ($past(cfg_commit && cfg_block == BLK_EQ && !rst)
                               && cfg_commit && cfg_block == BLK_EQ
                               && (cfg_chan != $past(cfg_chan) || cfg_band != $past(cfg_band)));
      c_eq_comp_b2b:    cover ($past(cfg_commit && cfg_block == BLK_EQ && !rst)
                               && cfg_commit && cfg_block == BLK_COMP);
      c_comp_route_b2b: cover ($past(cfg_commit && cfg_block == BLK_COMP && !rst)
                               && cfg_commit && cfg_block == BLK_ROUTE);
    end
    if (f_past_valid) begin
      c_reset_abort:    cover ($past((rt_pend || cp_pend != {NC{1'b0}}) && !rst) && rst);
    end
  end

endmodule

`default_nettype wire
