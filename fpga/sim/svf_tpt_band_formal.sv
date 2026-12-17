// -----------------------------------------------------------------------------
// svf_tpt_band_formal — SymbiYosys (yosys / smtbmc / z3) control-plane harness
//                       binding to fpga/rtl/svf_tpt_band.sv (UNMODIFIED).
//
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (formal on control
//            logic: reset, handshakes, double-buffer atomicity — docs/11 §3).
// Contract : fpga/golden/contracts/biquad_cascade.yaml (frozen_gate_a1_passed).
//
// Proven properties (all inputs free except a 2-cycle power-on reset pulse):
//   (a) synchronous reset clears s1, s2, y_out, sat_flag, y_valid, BOTH coeff
//       banks (sh/act + ftypes) and pend; x_ready returns to 1.
//   (b) AXI-Stream: x_ready == (~y_valid)|y_ready; y_valid/y_out/sat_flag hold
//       under backpressure; every accepted sample produces exactly one output
//       (occupancy invariant cnt_in - cnt_out == y_valid => no drop / no dup).
//   (c) bypass freezes s1/s2, outputs the (clamped) x_in delayed by exactly one
//       accepted sample, and forces sat_flag = 0.
//   (d) atomic commit: act changes ONLY on in_fire&&pend and then equals the
//       ENTIRE shadow packet (8 words + ftype) at once (no mid-sample tearing);
//       a sample accepted in the commit cycle itself still uses the OLD act;
//       the new packet applies only to handshakes strictly after the commit
//       edge; shadow writes touch only the addressed word.
//
// NOTE: Yosys has no SystemVerilog `bind`; this wrapper instantiates the DUT and
//       observes internal state via hierarchical references (resolved by Yosys
//       during elaboration). All hierarchical memory indices are CONSTANT
//       (unrolled loops) for robust resolution.
//
// Run (repo root):  sby -f fpga/sim/svf_tpt_band.sby
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module svf_tpt_band_formal #(
    parameter int          COEFF_FRAC = 33,   // frozen Gate A1 (Q2.33)
    parameter int unsigned FS_HZ      = 48000
) (
    input  wire logic                     clk,
    input  wire logic                     rst,
    input  wire logic signed [23:0]       x_in,
    input  wire logic                     x_valid,
    input  wire logic                     y_ready,
    input  wire logic                     bypass,
    input  wire logic                     coef_we,
    input  wire logic [2:0]               coef_addr,
    input  wire logic signed [COEFF_FRAC+1:0] coef_wdata,
    input  wire logic [2:0]               coef_ftype,
    input  wire logic                     coef_commit
);

  localparam int CW   = COEFF_FRAC + 2;   // 35
  localparam int SW   = 48;
  localparam int DW   = 24;
  localparam logic signed [DW-1:0] XMIN = 24'sh800000;  // -8388608
  localparam logic signed [DW-1:0] XCLP = 24'sh7FFFFF;  // -8388607

  wire logic                     x_ready;
  wire logic signed [DW-1:0]     y_out;
  wire logic                     y_valid;
  wire logic                     sat_flag;

  svf_tpt_band #(
    .FS_HZ      (FS_HZ),
    .COEFF_FRAC (COEFF_FRAC)
  ) dut (
    .clk         (clk),
    .rst         (rst),
    .x_in        (x_in),
    .x_valid     (x_valid),
    .x_ready     (x_ready),
    .y_out       (y_out),
    .y_valid     (y_valid),
    .y_ready     (y_ready),
    .sat_flag    (sat_flag),
    .bypass      (bypass),
    .coef_we     (coef_we),
    .coef_addr   (coef_addr),
    .coef_wdata  (coef_wdata),
    .coef_ftype  (coef_ftype),
    .coef_commit (coef_commit)
  );

  // ---- free-input reset policy: rst forced high for the first 2 cycles, then
  //      fully free (so mid-stream resets are exercised in BMC *and* induction).
  reg [1:0] init_cnt = 2'd0;
  always @(posedge clk) begin
    if (init_cnt != 2'd2) init_cnt <= init_cnt + 2'd1;
    assume (init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- mirror of the RTL input clamp (quantize_signal clip, no flag) ---------
  wire logic signed [DW-1:0] x_clamped = (x_in == XMIN) ? XCLP : x_in;

  wire logic in_fire  = x_valid & x_ready;
  wire logic out_fire = y_valid & y_ready;

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg        pv = 1'b0;
  reg        p_rst, p_in_fire, p_out_fire, p_bypass, p_commit, p_we, p_pend;
  reg        p_yv, p_yr, p_sat;
  reg signed [DW-1:0] p_x, p_y;
  reg signed [SW-1:0] p_s1, p_s2;
  reg [2:0]  p_addr, p_ft, p_act_ft, p_sh_ft;
  reg signed [CW-1:0] p_wdata;
  reg signed [CW-1:0] p_act [0:7];
  reg signed [CW-1:0] p_sh  [0:7];
  reg [7:0]  cnt_in = 8'd0, cnt_out = 8'd0;

  always @(posedge clk) begin
    pv         <= 1'b1;
    p_rst      <= rst;
    p_in_fire  <= in_fire;
    p_out_fire <= out_fire;
    p_bypass   <= bypass;
    p_commit   <= coef_commit;
    p_we       <= coef_we;
    p_pend     <= dut.pend;
    p_yv       <= y_valid;
    p_yr       <= y_ready;
    p_sat      <= sat_flag;
    p_x        <= x_clamped;
    p_y        <= y_out;
    p_s1       <= dut.s1;
    p_s2       <= dut.s2;
    p_addr     <= coef_addr;
    p_ft       <= coef_ftype;
    p_wdata    <= coef_wdata;
    p_act_ft   <= dut.act_ft;
    p_sh_ft    <= dut.sh_ft;
    for (int i = 0; i < 8; i++) begin
      p_act[i] <= dut.act[i];
      p_sh[i]  <= dut.sh[i];
    end
    // sample counters mirror reset-abort (reset legally drops a pending sample)
    if (rst) begin
      cnt_in  <= 8'd0;
      cnt_out <= 8'd0;
    end else begin
      cnt_in  <= cnt_in  + (in_fire  ? 8'd1 : 8'd0);
      cnt_out <= cnt_out + (out_fire ? 8'd1 : 8'd0);
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin

    // (b) combinational ready equation — holds in every cycle (pure assign).
    assert (x_ready == ((~y_valid) | y_ready));

    // (b) no-drop / no-dup occupancy invariant (post-reset).
    if (pv && !rst)
      assert ((cnt_in - cnt_out) == (y_valid ? 8'd1 : 8'd0));

    if (pv) begin
      // (a) synchronous reset clears everything (checked the cycle AFTER rst).
      if (p_rst) begin
        assert (dut.s1 == {SW{1'b0}});
        assert (dut.s2 == {SW{1'b0}});
        assert (y_out == {DW{1'b0}});
        assert (sat_flag == 1'b0);
        assert (y_valid  == 1'b0);
        assert (x_ready  == 1'b1);
        assert (dut.pend == 1'b0);
        assert (dut.sh_ft  == 3'd0);
        assert (dut.act_ft == 3'd0);
        for (int i = 0; i < 8; i++) begin
          assert (dut.sh[i]  == {CW{1'b0}});
          assert (dut.act[i] == {CW{1'b0}});
        end
      end

      // transition properties (only when the t->t+1 edge was NOT a reset)
      if (!p_rst) begin
        // (b) hold under backpressure: valid + payload stable until ready.
        if (p_yv && !p_yr) begin
          assert (y_valid  == 1'b1);
          assert (y_out    == p_y);
          assert (sat_flag == p_sat);
        end
        // (b) every accepted sample registers an output next cycle.
        if (p_in_fire) assert (y_valid == 1'b1);
        // (b) draining without a new input clears valid (no duplicate).
        if (p_out_fire && !p_in_fire) assert (y_valid == 1'b0);
        // (b) idle/stall cycles never corrupt payload or state.
        if (!p_in_fire && !p_out_fire) begin
          assert (y_valid  == p_yv);
          assert (y_out    == p_y);
          assert (sat_flag == p_sat);
        end
        if (!p_in_fire) begin
          assert (dut.s1 == p_s1);
          assert (dut.s2 == p_s2);
        end

        // (c) bypass: state frozen, clamped x delayed 1 accepted sample, flag 0.
        if (p_in_fire && p_bypass) begin
          assert (dut.s1   == p_s1);
          assert (dut.s2   == p_s2);
          assert (y_out    == p_x);
          assert (sat_flag == 1'b0);
          assert (y_valid  == 1'b1);
        end

        // (d) active bank changes ONLY atomically on in_fire && pend.
        if (p_in_fire && p_pend) begin
          for (int i = 0; i < 8; i++) assert (dut.act[i] == p_sh[i]);
          assert (dut.act_ft == p_sh_ft);
        end else begin
          for (int i = 0; i < 8; i++) assert (dut.act[i] == p_act[i]);
          assert (dut.act_ft == p_act_ft);
        end

        // (d) pend FSM: commit sets; consuming handshake clears; commit wins.
        if (p_commit)                       assert (dut.pend == 1'b1);
        else if (p_in_fire && p_pend)       assert (dut.pend == 1'b0);
        else                                assert (dut.pend == p_pend);

        // (d) a sample accepted in the commit cycle (no prior pend) keeps OLD
        //     act this edge; the new packet is armed for the NEXT handshake.
        if (p_in_fire && p_commit && !p_pend) begin
          for (int i = 0; i < 8; i++) assert (dut.act[i] == p_act[i]);
          assert (dut.pend == 1'b1);
        end

        // (d) shadow writes touch only the addressed word (+ ftype).
        if (p_we) begin
          assert (dut.sh_ft == p_ft);
          for (int i = 0; i < 8; i++) begin
            if (i == p_addr) assert (dut.sh[i] == p_wdata);
            else             assert (dut.sh[i] == p_sh[i]);
          end
        end else begin
          assert (dut.sh_ft == p_sh_ft);
          for (int i = 0; i < 8; i++) assert (dut.sh[i] == p_sh[i]);
        end
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (pv) begin
      cover (p_in_fire && p_commit && !p_pend);   // commit coincident with accept
      cover (p_in_fire && p_pend);                // consume a pending commit
      cover (p_yv && !p_yr);                      // backpressure hold
      cover (p_in_fire && p_bypass);              // bypassed acceptance
      cover (p_rst && p_yv);                      // reset aborts pending output
      cover (p_we && p_in_fire);                  // shadow write during traffic
      cover (dut.pend && p_in_fire && p_commit);  // re-commit while consuming
    end
  end

endmodule

`default_nettype wire
