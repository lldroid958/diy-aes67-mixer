// -----------------------------------------------------------------------------
// atomic_ctrl_regbank_formal — SymbiYosys (yosys / smtbmc / z3) control-plane
//   formal block (`included inside atomic_ctrl_regbank under `ifdef FORMAL,
//   crossbar_formal.sv precedent — NO dut.* hierarchical references, yosys#647).
//
// Gap      : GAP-17 (eco/ECO-003 §2.4) atomic shadow-register frame-boundary
//            apply. Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md
//            (formal on control logic: reset, double-buffer atomicity).
//
// Proven properties (ALL inputs free except a 2-cycle power-on reset pulse;
//   addresses, write data, byte enables, commit and frame timing are UNCONSTRAINED
//   — the RTL guards out-of-range addresses itself, so no legality assumptions):
//   (P1) active_regs / active_epoch change ONLY on the cycle immediately
//        following an edge with frame_boundary && commit_pending; otherwise
//        they are bit-stable (shadow writes can NEVER touch them).
//   (P2) commit_applied == $past(frame_boundary && commit_pending && !rst):
//        exactly one cycle per commit, iff a commit occurred (no spurious pulse).
//   (P3) after reset, active_regs == 0, active_epoch == 0 and commit_applied == 0
//        until the FIRST valid commit (shadow/snapshot may be staged non-zero).
//   (P4) all-or-nothing: on a commit edge the ENTIRE active bank equals the
//        ENTIRE pre-edge snapshot AND active_epoch equals the pre-edge armed
//        epoch in the SAME cycle (no torn epoch-vs-register state); the snapshot
//        itself equals the pre-write shadow of the arm edge (R1), and the
//        pending/epoch/dirty/conflict-counter next-state functions are pinned
//        exactly (R1–R5, commit priority over clear, saturating counter).
//   (P5) registered readback equals the pre-edge selected bank word (latency 1),
//        out-of-range reads return 0; out-of-range writes are no-ops.
//
// Elaborated at NUM_REGS=3 (non-power-of-2, exercises the address guard),
// DATA_W=32 (4 byte lanes), EPOCH_W=4 via chparam in atomic_ctrl_regbank.sby.
// Run (repo root): sby -f fpga/sim/atomic_ctrl_regbank.sby
// Results: PENDING_VERIFICATION in the authoring environment unless explicitly
//   reported otherwise (AGENTS.md §2.1 — never fabricate tool results).
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- saturating conflict-counter reference (no `return`: Yosys-compatible)
  function automatic logic [15:0] f_cnt_next(input logic [15:0] c,
                                             input logic iw, input logic ia);
    reg [16:0] s;
    begin
      s = {1'b0, c} + {16'd0, iw} + {16'd0, ia};
      f_cnt_next = s[16] ? 16'hFFFF : s[15:0];
    end
  endfunction

  // ---- past-value capture (pre-edge samples) --------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_we, f_p_arm, f_p_apply, f_p_pend, f_p_dirty;
  reg f_p_cr, f_p_sr, f_p_fb, f_p_rdsel;
  reg [ADDR_W-1:0]  f_p_waddr, f_p_raddr;
  reg [DATA_W-1:0]  f_p_wdata;
  reg [NBE-1:0]     f_p_wbe;
  reg [EPOCH_W-1:0] f_p_epoch_in, f_p_pend_epoch, f_p_act_epoch;
  reg [TOTAL_W-1:0] f_p_sh, f_p_snap, f_p_act;
  reg [15:0]        f_p_cnt;
  reg               f_seen_commit = 1'b0;   // sticky: first valid commit happened
  reg [7:0]         f_commits = 8'd0;       // commit count (cover helper)

  always @(posedge clk) begin
    f_pv           <= 1'b1;
    f_p_rst        <= rst;
    f_p_we         <= wr_eff;
    f_p_arm        <= arm;
    f_p_apply      <= apply;
    f_p_pend       <= commit_pending;
    f_p_dirty      <= shadow_dirty;
    f_p_cr         <= commit_req;
    f_p_sr         <= scene_recall;
    f_p_fb         <= frame_boundary;
    f_p_rdsel      <= rd_sel_shadow;
    f_p_waddr      <= wr_addr;
    f_p_raddr      <= rd_addr;
    f_p_wdata      <= wr_data;
    f_p_wbe        <= wr_be;
    f_p_epoch_in   <= commit_epoch_in;
    f_p_pend_epoch <= pend_epoch;
    f_p_act_epoch  <= active_epoch;
    f_p_sh         <= sh;
    f_p_snap       <= snap;
    f_p_act        <= active_regs;
    f_p_cnt        <= drop_conflict_cnt;
    if (rst) begin
      f_seen_commit <= 1'b0;
      f_commits     <= 8'd0;
    end else if (apply) begin
      f_seen_commit <= 1'b1;
      if (f_commits < 8'd3) f_commits <= f_commits + 8'd1;
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin
    if (f_pv) begin
      // (a) synchronous reset clears EVERY state bit (cycle AFTER rst).
      if (f_p_rst) begin
        assert (sh                == {TOTAL_W{1'b0}});
        assert (snap              == {TOTAL_W{1'b0}});
        assert (active_regs       == {TOTAL_W{1'b0}});
        assert (active_epoch      == {EPOCH_W{1'b0}});
        assert (pend_epoch        == {EPOCH_W{1'b0}});
        assert (commit_pending    == 1'b0);
        assert (commit_applied    == 1'b0);
        assert (drop_conflict_cnt == 16'd0);
        assert (shadow_dirty      == 1'b0);
        assert (rd_data           == {DATA_W{1'b0}});
      end

      if (!f_p_rst) begin
        // (P1)+(P4) active bank: atomic all-or-nothing on apply, else frozen.
        if (f_p_apply) begin
          assert (active_regs  == f_p_snap);        // ENTIRE bank, one cycle
          assert (active_epoch == f_p_pend_epoch);  // epoch torn-proof, same cycle
        end else begin
          assert (active_regs  == f_p_act);
          assert (active_epoch == f_p_act_epoch);
        end

        // (P2) commit_applied: exactly the cycle after a commit edge, iff.
        assert (commit_applied == f_p_apply);
        assert (f_p_apply == (f_p_fb && f_p_pend)); // apply == fb && pending

        // (P3) zero active state until the FIRST valid commit.
        if (!f_seen_commit) begin
          assert (active_regs  == {TOTAL_W{1'b0}});
          assert (active_epoch == {EPOCH_W{1'b0}});
          assert (commit_applied == 1'b0);
        end

        // shadow: byte-granular write isolation (R1/R2), illegal addr = no-op.
        if (f_p_we) begin
          for (int r = 0; r < NUM_REGS; r++)
            for (int b = 0; b < NBE; b++)
              if (r == int'(f_p_waddr) && f_p_wbe[b])
                assert (sh[r*DATA_W + b*8 +: 8] == f_p_wdata[b*8 +: 8]);
              else
                assert (sh[r*DATA_W + b*8 +: 8] == f_p_sh[r*DATA_W + b*8 +: 8]);
        end else begin
          assert (sh == f_p_sh);
        end

        // snapshot + armed epoch: captured at arm edge from PRE-write shadow.
        if (f_p_arm) begin
          assert (snap       == f_p_sh);            // R1: same-cycle write deferred
          assert (pend_epoch == f_p_epoch_in);      // R5: epoch sampled at arm
        end else begin
          assert (snap       == f_p_snap);
          assert (pend_epoch == f_p_pend_epoch);
        end

        // pending FSM: arm priority over consuming clear (R3/R4).
        if (f_p_arm)        assert (commit_pending == 1'b1);
        else if (f_p_apply) assert (commit_pending == 1'b0);
        else                assert (commit_pending == f_p_pend);

        // dirty: effective write wins over arm-clear.
        if (f_p_we)         assert (shadow_dirty == 1'b1);
        else if (f_p_arm)   assert (shadow_dirty == 1'b0);
        else                assert (shadow_dirty == f_p_dirty);

        // collision counter: exact saturating next-state.
        assert (drop_conflict_cnt ==
                f_cnt_next(f_p_cnt, f_p_we && f_p_pend, f_p_arm && f_p_pend));

        // (P5) registered readback of PRE-edge banks; illegal address reads 0.
        if (f_p_raddr < NUM_REGS)
          assert (rd_data == (f_p_rdsel ? f_p_sh[f_p_raddr*DATA_W +: DATA_W]
                                        : f_p_act[f_p_raddr*DATA_W +: DATA_W]));
        else
          assert (rd_data == {DATA_W{1'b0}});
      end
    end

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv) begin
      cover (f_p_apply);                              // a commit happens
      cover (f_p_arm && f_p_apply);                   // R3: re-arm on apply edge
      cover (f_p_we && f_p_arm);                      // R1: write on arm edge
      cover (f_p_we && f_p_apply);                    // R2: write on apply edge
      cover (f_p_we && f_p_pend);                     // conflict write counted
      cover (f_p_arm && f_p_pend);                    // conflict re-arm counted
      cover (f_p_sr && !f_p_cr && f_p_apply);         // SCENE_RECALL-only commit
      cover (f_commits >= 8'd2);                      // back-to-back commits
      cover (f_p_dirty && f_p_arm && !f_p_we);        // arm clears dirty
      cover (wr_en && (wr_addr >= NUM_REGS));         // illegal write is a no-op
      cover (f_p_raddr >= NUM_REGS);                  // illegal read returns 0
      cover (f_p_cnt == 16'd2);                       // two collisions counted
      cover (f_p_rst && f_p_pend);                    // reset aborts armed commit
    end
  end
