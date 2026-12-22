// -----------------------------------------------------------------------------
// tb_atomic_ctrl_regbank — 4-state Icarus Verilog test for the GAP-17 atomic
//   shadow-register control bank (ECO-003 §2.4).
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_atomic_ctrl_regbank.vvp \
//       fpga/rtl/atomic_ctrl_regbank.sv fpga/sim/tb_atomic_ctrl_regbank.sv
//   vvp build/tb_atomic_ctrl_regbank.vvp   # prints "TB_ATOMIC_CTRL_REGBANK: PASS"
//
// Checks (directed contract checks PLUS a per-cycle independent reference-model
//   scoreboard on every output and both internal banks):
//   S1 post-reset: zero X/Z on all outputs, active_regs/active_epoch/pending == 0
//      even with X/Z driven on every input during reset (sync reset, input-free).
//   S2 partial mid-frame writes (3 of 32 regs) with NO commit_req: active bank
//      untouched across 4 frame_boundary pulses; shadow holds the writes.
//   S3 full atomic commit: all staged regs + active_epoch switch on the SAME
//      edge; commit_applied high exactly 1 cycle; epoch latched at arm (R5).
//   S4 write on the EXACT commit/frame boundary cycle: R1 (write on arm cycle
//      deferred) and R2 (write on apply cycle deferred) — deterministic, the
//      applying commit NEVER sees the same-cycle write; conflict counted.
//   S5 back-to-back SCENE_RECALL commits, re-arm overwrite (last arm wins,
//      conflict counted), recall coincident with boundary (R4), re-arm on the
//      applying edge (R3, commit priority over clear).
//   S6 byte-enable masking (low/high byte pairs, zero-BE no-op).
//   S7 drop_conflict_cnt saturation soak (65600 collisions -> 16'hFFFF, sticky).
//   S8 mid-stream synchronous reset (no async action, X inputs during rst).
//   S9 second instance NUM_REGS=3/DATA_W=16/EPOCH_W=8: out-of-range write no-op,
//      out-of-range read 0, byte enables, atomic commit (parameterization).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_atomic_ctrl_regbank;

  localparam int NUM_REGS = 32;
  localparam int DATA_W   = 32;
  localparam int EPOCH_W  = 16;
  localparam int ADDR_W   = 5;
  localparam int NBE      = DATA_W/8;
  localparam int TOTAL_W  = NUM_REGS*DATA_W;

  logic clk = 1'b0;
  logic rst = 1'b1;
  logic                 wr_en           = 1'bx;
  logic [ADDR_W-1:0]    wr_addr         = {ADDR_W{1'bx}};
  logic [DATA_W-1:0]    wr_data         = {DATA_W{1'bx}};
  logic [NBE-1:0]       wr_be           = {NBE{1'bx}};
  logic                 commit_req      = 1'bx;
  logic [EPOCH_W-1:0]   commit_epoch_in = {EPOCH_W{1'bx}};
  logic                 scene_recall    = 1'bx;
  logic                 frame_boundary  = 1'bx;
  wire  [TOTAL_W-1:0]   active_regs;
  wire  [EPOCH_W-1:0]   active_epoch;
  wire                  commit_pending;
  wire                  commit_applied;
  wire  [15:0]          drop_conflict_cnt;
  wire                  shadow_dirty;
  logic [ADDR_W-1:0]    rd_addr         = {ADDR_W{1'bx}};
  logic                 rd_sel_shadow   = 1'bx;
  wire  [DATA_W-1:0]    rd_data;

  atomic_ctrl_regbank #(.NUM_REGS(NUM_REGS), .DATA_W(DATA_W), .EPOCH_W(EPOCH_W))
    dut (.*);

  // ---- second instance: non-power-of-2 NUM_REGS, narrow data, small epoch ---
  logic        wr_en2 = 1'b0;
  logic [1:0]  wr_addr2 = 2'd0;
  logic [15:0] wr_data2 = 16'd0;
  logic [1:0]  wr_be2 = 2'b00;
  logic        commit_req2 = 1'b0;
  logic [7:0]  commit_epoch_in2 = 8'd0;
  logic        scene_recall2 = 1'b0;
  logic        frame_boundary2 = 1'b0;
  wire  [47:0] active_regs2;
  wire  [7:0]  active_epoch2;
  wire         commit_pending2, commit_applied2, shadow_dirty2;
  wire  [15:0] drop_conflict_cnt2;
  logic [1:0]  rd_addr2 = 2'd0;
  logic        rd_sel_shadow2 = 1'b0;
  wire  [15:0] rd_data2;

  atomic_ctrl_regbank #(.NUM_REGS(3), .DATA_W(16), .EPOCH_W(8)) dut2 (
    .clk(clk), .rst(rst),
    .wr_en(wr_en2), .wr_addr(wr_addr2), .wr_data(wr_data2), .wr_be(wr_be2),
    .commit_req(commit_req2), .commit_epoch_in(commit_epoch_in2),
    .scene_recall(scene_recall2), .frame_boundary(frame_boundary2),
    .active_regs(active_regs2), .active_epoch(active_epoch2),
    .commit_pending(commit_pending2), .commit_applied(commit_applied2),
    .drop_conflict_cnt(drop_conflict_cnt2), .shadow_dirty(shadow_dirty2),
    .rd_addr(rd_addr2), .rd_sel_shadow(rd_sel_shadow2), .rd_data(rd_data2)
  );

  integer errors = 0;
  reg [TOTAL_W-1:0] exp_act;
  reg [15:0] cnt_before;
  reg [TOTAL_W-1:0] cap_act;
  reg [EPOCH_W-1:0] cap_epoch;
  reg [15:0] cap_cnt;

  always #5 clk = ~clk;

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_atomic_ctrl_regbank.vcd");
    $dumpvars(0, tb_atomic_ctrl_regbank);
  end
`endif

  // ---- independent per-cycle reference model (blocking, pre-edge inputs) ----
  reg [TOTAL_W-1:0] ref_sh = '0, ref_snap = '0, ref_act = '0;
  reg [EPOCH_W-1:0] ref_pend_epoch = '0, ref_act_epoch = '0;
  reg ref_pend = 1'b0, ref_dirty = 1'b0, ref_applied = 1'b0;
  reg [15:0] ref_cnt = 16'd0;
  reg [DATA_W-1:0] ref_rd = '0;

  task automatic model_step;
    reg [TOTAL_W-1:0] nsh, nsnap, nact;
    reg [EPOCH_W-1:0] npe, nae;
    reg npend, ndirty;
    reg weff, arm, apply;
    reg [1:0] inc;
    reg [16:0] csum;
    begin
      if (rst) begin
        ref_sh = '0; ref_snap = '0; ref_act = '0;
        ref_pend_epoch = '0; ref_act_epoch = '0;
        ref_pend = 1'b0; ref_dirty = 1'b0; ref_applied = 1'b0;
        ref_cnt = 16'd0; ref_rd = '0;
      end else begin
        weff  = wr_en && (wr_be != {NBE{1'b0}}) && (wr_addr < NUM_REGS);
        arm   = commit_req || scene_recall;
        apply = frame_boundary && ref_pend;
        nsh = ref_sh; nsnap = ref_snap; nact = ref_act;
        npe = ref_pend_epoch; nae = ref_act_epoch;
        npend = ref_pend; ndirty = ref_dirty;
        if (weff)
          for (int b = 0; b < NBE; b++)
            if (wr_be[b]) nsh[wr_addr*DATA_W + b*8 +: 8] = wr_data[b*8 +: 8];
        if (arm) begin nsnap = ref_sh; npe = commit_epoch_in; ndirty = 1'b0; end
        if (apply) begin nact = ref_snap; nae = ref_pend_epoch; end
        ref_applied = apply;
        if (arm) npend = 1'b1; else if (apply) npend = 1'b0;
        if (weff) ndirty = 1'b1;
        inc = {1'b0, (weff && ref_pend)} + {1'b0, (arm && ref_pend)};
        csum = {1'b0, ref_cnt} + inc;
        if (inc != 2'd0) ref_cnt = csum[16] ? 16'hFFFF : csum[15:0];
        if (rd_addr < NUM_REGS)
          ref_rd = rd_sel_shadow ? ref_sh[rd_addr*DATA_W +: DATA_W]
                                 : ref_act[rd_addr*DATA_W +: DATA_W];
        else ref_rd = '0;
        ref_sh = nsh; ref_snap = nsnap; ref_act = nact;
        ref_pend_epoch = npe; ref_act_epoch = nae;
        ref_pend = npend; ref_dirty = ndirty;
      end
    end
  endtask

  always @(posedge clk) model_step;

  task automatic compare_all;
    begin
      if ($isunknown({active_regs, active_epoch, commit_pending, commit_applied,
                      drop_conflict_cnt, shadow_dirty, rd_data})) begin
        errors = errors + 1;
        $display("FAIL: X/Z on outputs @%0t", $time);
      end
      if (active_regs !== ref_act) begin
        errors = errors + 1; $display("FAIL: active_regs model mismatch @%0t", $time); end
      if (active_epoch !== ref_act_epoch) begin
        errors = errors + 1; $display("FAIL: active_epoch model mismatch @%0t", $time); end
      if (commit_pending !== ref_pend) begin
        errors = errors + 1; $display("FAIL: commit_pending model mismatch @%0t", $time); end
      if (commit_applied !== ref_applied) begin
        errors = errors + 1; $display("FAIL: commit_applied model mismatch @%0t", $time); end
      if (drop_conflict_cnt !== ref_cnt) begin
        errors = errors + 1; $display("FAIL: drop_conflict_cnt=%0d exp=%0d @%0t",
                                      drop_conflict_cnt, ref_cnt, $time); end
      if (shadow_dirty !== ref_dirty) begin
        errors = errors + 1; $display("FAIL: shadow_dirty model mismatch @%0t", $time); end
      if (rd_data !== ref_rd) begin
        errors = errors + 1; $display("FAIL: rd_data model mismatch @%0t", $time); end
      if (dut.sh !== ref_sh) begin
        errors = errors + 1; $display("FAIL: shadow bank model mismatch @%0t", $time); end
      if (dut.snap !== ref_snap) begin
        errors = errors + 1; $display("FAIL: snapshot bank model mismatch @%0t", $time); end
    end
  endtask

  always @(negedge clk) compare_all;

  // ---- stimulus helpers (drive at negedge, one posedge per strobe) ----------
  task automatic t_write(input logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] d,
                         input logic [NBE-1:0] be);
    begin
      @(negedge clk); wr_en = 1'b1; wr_addr = a; wr_data = d; wr_be = be;
      @(negedge clk); wr_en = 1'b0; wr_be = {NBE{1'b0}};
    end
  endtask

  task automatic t_arm(input logic [EPOCH_W-1:0] ep);
    begin
      @(negedge clk); commit_req = 1'b1; commit_epoch_in = ep;
      @(negedge clk); commit_req = 1'b0;
    end
  endtask

  task automatic t_recall(input logic [EPOCH_W-1:0] ep);
    begin
      @(negedge clk); scene_recall = 1'b1; commit_epoch_in = ep;
      @(negedge clk); scene_recall = 1'b0;
    end
  endtask

  task automatic t_frame;
    begin
      @(negedge clk); frame_boundary = 1'b1;
      @(negedge clk); frame_boundary = 1'b0;
    end
  endtask

  task automatic t_rd_check(input logic [ADDR_W-1:0] a, input logic sel,
                            input logic [DATA_W-1:0] exp);
    begin
      @(negedge clk); rd_addr = a; rd_sel_shadow = sel;
      @(negedge clk);
      if (rd_data !== exp) begin
        errors = errors + 1;
        $display("FAIL: readback addr=%0d sel=%b got=%h exp=%h @%0t",
                 a, sel, rd_data, exp, $time);
      end
    end
  endtask

  task automatic set_exp(input int r, input logic [DATA_W-1:0] v);
    exp_act[r*DATA_W +: DATA_W] = v;
  endtask

  task automatic chk_reset_state;
    begin
      if ($isunknown({active_regs, active_epoch, commit_pending, commit_applied,
                      drop_conflict_cnt, shadow_dirty, rd_data})) begin
        errors = errors + 1; $display("FAIL: X/Z on outputs post-reset @%0t", $time); end
      if (active_regs !== {TOTAL_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: active_regs not cleared @%0t", $time); end
      if (active_epoch !== {EPOCH_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: active_epoch not cleared @%0t", $time); end
      if (commit_pending !== 1'b0) begin
        errors = errors + 1; $display("FAIL: commit_pending not cleared @%0t", $time); end
      if (commit_applied !== 1'b0) begin
        errors = errors + 1; $display("FAIL: commit_applied not cleared @%0t", $time); end
      if (drop_conflict_cnt !== 16'd0) begin
        errors = errors + 1; $display("FAIL: drop_conflict_cnt not cleared @%0t", $time); end
      if (shadow_dirty !== 1'b0) begin
        errors = errors + 1; $display("FAIL: shadow_dirty not cleared @%0t", $time); end
      if (rd_data !== {DATA_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: rd_data not cleared @%0t", $time); end
      if (dut.sh !== {TOTAL_W{1'b0}} || dut.snap !== {TOTAL_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: shadow/snapshot not cleared @%0t", $time); end
    end
  endtask

  task automatic chk_active(input logic [EPOCH_W-1:0] ep);
    begin
      if (active_regs !== exp_act) begin
        errors = errors + 1; $display("FAIL: active bank != expected @%0t", $time); end
      if (active_epoch !== ep) begin
        errors = errors + 1; $display("FAIL: active_epoch=%h exp=%h @%0t",
                                      active_epoch, ep, $time); end
    end
  endtask

  // ---- main sequence ---------------------------------------------------------
  initial begin
    exp_act = '0;
    // S1: reset with X/Z on EVERY input; outputs must be known and zero.
    repeat (3) @(posedge clk);
    #1;
    chk_reset_state;
    @(negedge clk);
    rst = 1'b0; wr_en = 1'b0; wr_addr = '0; wr_data = '0; wr_be = '0;
    commit_req = 1'b0; commit_epoch_in = '0; scene_recall = 1'b0;
    frame_boundary = 1'b0; rd_addr = '0; rd_sel_shadow = 1'b0;
    repeat (2) @(negedge clk);
    chk_reset_state;

    // S2: partial mid-frame writes (3 of 32), NO commit_req.
    t_write(5'd3,  32'hDEAD_0003, 4'hF);
    t_write(5'd17, 32'hBEEF_0011, 4'hF);
    t_write(5'd29, 32'hCAFE_001D, 4'hF);
    if (shadow_dirty !== 1'b1) begin
      errors = errors + 1; $display("FAIL: shadow_dirty not set by writes @%0t", $time); end
    t_rd_check(5'd3,  1'b1, 32'hDEAD_0003);
    t_rd_check(5'd17, 1'b1, 32'hBEEF_0011);
    t_rd_check(5'd29, 1'b1, 32'hCAFE_001D);
    t_rd_check(5'd0,  1'b1, 32'h0000_0000);
    repeat (4) begin
      t_frame;
      if (active_regs !== {TOTAL_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: active changed without commit @%0t", $time); end
      if (active_epoch !== {EPOCH_W{1'b0}}) begin
        errors = errors + 1; $display("FAIL: epoch changed without commit @%0t", $time); end
      if (commit_pending !== 1'b0 || commit_applied !== 1'b0) begin
        errors = errors + 1; $display("FAIL: spurious pending/applied @%0t", $time); end
      if (drop_conflict_cnt !== 16'd0) begin
        errors = errors + 1; $display("FAIL: spurious conflict count @%0t", $time); end
    end

    // S3: full atomic commit; epoch latched at arm (R5).
    t_arm(16'h00A5);
    if (commit_pending !== 1'b1) begin
      errors = errors + 1; $display("FAIL: commit not pending @%0t", $time); end
    if (shadow_dirty !== 1'b0) begin
      errors = errors + 1; $display("FAIL: arm must clear shadow_dirty @%0t", $time); end
    if (active_regs !== {TOTAL_W{1'b0}}) begin
      errors = errors + 1; $display("FAIL: active changed before boundary @%0t", $time); end
    @(negedge clk); commit_epoch_in = 16'hFFFF;  // R5: must NOT leak into armed commit
    exp_act = '0;
    set_exp(3,  32'hDEAD_0003);
    set_exp(17, 32'hBEEF_0011);
    set_exp(29, 32'hCAFE_001D);
    t_frame;
    chk_active(16'h00A5);
    if (commit_applied !== 1'b1) begin
      errors = errors + 1; $display("FAIL: commit_applied not asserted @%0t", $time); end
    if (commit_pending !== 1'b0) begin
      errors = errors + 1; $display("FAIL: pending not consumed @%0t", $time); end
    @(negedge clk);
    if (commit_applied !== 1'b0) begin
      errors = errors + 1; $display("FAIL: commit_applied wider than 1 cycle @%0t", $time); end
    chk_active(16'h00A5);
    t_rd_check(5'd3, 1'b0, 32'hDEAD_0003);
    t_rd_check(5'd0, 1'b0, 32'h0000_0000);

    // S4a: R2 — write on the EXACT applying boundary cycle is deferred.
    t_write(5'd5, 32'h1111_0005, 4'hF);
    t_arm(16'h00B7);
    cnt_before = drop_conflict_cnt;
    @(negedge clk);
    frame_boundary = 1'b1; wr_en = 1'b1; wr_addr = 5'd5;
    wr_data = 32'h2222_0005; wr_be = 4'hF;
    @(negedge clk); frame_boundary = 1'b0; wr_en = 1'b0; wr_be = 4'h0;
    set_exp(5, 32'h1111_0005);            // applying commit uses the SNAPSHOT
    chk_active(16'h00B7);
    if (commit_applied !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R2 commit_applied @%0t", $time); end
    if (drop_conflict_cnt !== cnt_before + 16'd1) begin
      errors = errors + 1; $display("FAIL: R2 conflict write not counted @%0t", $time); end
    if (shadow_dirty !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R2 deferred write must set dirty @%0t", $time); end
    t_rd_check(5'd5, 1'b1, 32'h2222_0005); // deferred write lives in shadow
    t_frame;                               // no commit armed -> nothing changes
    chk_active(16'h00B7);
    if (commit_applied !== 1'b0) begin
      errors = errors + 1; $display("FAIL: boundary without commit applied @%0t", $time); end
    t_arm(16'h00B8);                       // deferred write commits NEXT time
    t_frame;
    set_exp(5, 32'h2222_0005);
    chk_active(16'h00B8);

    // S4b: R1 — write on the EXACT arm cycle is NOT in the armed snapshot.
    @(negedge clk);
    wr_en = 1'b1; wr_addr = 5'd6; wr_data = 32'h3333_0006; wr_be = 4'hF;
    commit_req = 1'b1; commit_epoch_in = 16'h00C9;
    @(negedge clk); wr_en = 1'b0; wr_be = 4'h0; commit_req = 1'b0;
    if (commit_pending !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R1 not pending @%0t", $time); end
    if (shadow_dirty !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R1 write-after-snapshot must set dirty @%0t", $time); end
    if (drop_conflict_cnt !== 16'd1) begin
      errors = errors + 1; $display("FAIL: R1 spurious conflict (pending was 0) @%0t", $time); end
    t_frame;                               // reg6 NOT in snapshot -> active reg6 stays 0
    chk_active(16'h00C9);
    t_rd_check(5'd6, 1'b1, 32'h3333_0006);
    t_arm(16'h00CA);
    t_frame;
    set_exp(6, 32'h3333_0006);
    chk_active(16'h00CA);

    // S5: back-to-back SCENE_RECALL commits (full 32-reg bank).
    for (int r = 0; r < NUM_REGS; r++)
      t_write(r[ADDR_W-1:0], 32'hA5A5_0000 | r[DATA_W-1:0], 4'hF);
    t_recall(16'h0100);
    t_frame;
    for (int r = 0; r < NUM_REGS; r++) set_exp(r, 32'hA5A5_0000 | r[DATA_W-1:0]);
    chk_active(16'h0100);
    if (commit_applied !== 1'b1) begin
      errors = errors + 1; $display("FAIL: recall commit_applied @%0t", $time); end
    t_write(5'd0, 32'h5A5A_0000, 4'hF);
    t_recall(16'h0101);
    t_frame;
    set_exp(0, 32'h5A5A_0000);
    chk_active(16'h0101);
    // double recall without a boundary: last arm wins, overwrite counted
    t_recall(16'h0102);
    cnt_before = drop_conflict_cnt;
    t_recall(16'h0103);
    if (drop_conflict_cnt !== cnt_before + 16'd1) begin
      errors = errors + 1; $display("FAIL: re-arm overwrite not counted @%0t", $time); end
    if (commit_pending !== 1'b1) begin
      errors = errors + 1; $display("FAIL: re-arm lost pending @%0t", $time); end
    t_frame;
    chk_active(16'h0103);
    // R4: recall coincident with boundary arms for the NEXT boundary
    @(negedge clk);
    scene_recall = 1'b1; commit_epoch_in = 16'h0104; frame_boundary = 1'b1;
    @(negedge clk); scene_recall = 1'b0; frame_boundary = 1'b0;
    if (commit_applied !== 1'b0) begin
      errors = errors + 1; $display("FAIL: R4 arm cycle must not apply @%0t", $time); end
    chk_active(16'h0103);
    if (commit_pending !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R4 not pending @%0t", $time); end
    t_frame;
    chk_active(16'h0104);
    // R3: re-arm ON the applying edge: old snapshot applies, new stays armed
    t_recall(16'h0105);
    cnt_before = drop_conflict_cnt;
    @(negedge clk);
    frame_boundary = 1'b1; scene_recall = 1'b1; commit_epoch_in = 16'h0106;
    @(negedge clk); frame_boundary = 1'b0; scene_recall = 1'b0;
    chk_active(16'h0105);
    if (commit_applied !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R3 old snapshot must apply @%0t", $time); end
    if (commit_pending !== 1'b1) begin
      errors = errors + 1; $display("FAIL: R3 commit priority over clear @%0t", $time); end
    if (drop_conflict_cnt !== cnt_before + 16'd1) begin
      errors = errors + 1; $display("FAIL: R3 re-arm conflict not counted @%0t", $time); end
    t_frame;
    chk_active(16'h0106);
    if (commit_pending !== 1'b0) begin
      errors = errors + 1; $display("FAIL: R3 pending not consumed @%0t", $time); end

    // S6: byte-enable masking (reg8 zeroed first for clean expectations).
    t_write(5'd8, 32'h0000_0000, 4'hF);
    t_arm(16'h0200);
    t_frame;
    set_exp(8, 32'h0000_0000);
    chk_active(16'h0200);
    t_write(5'd8, 32'hAABB_CCDD, 4'b0101);   // bytes 0,2 only
    t_rd_check(5'd8, 1'b1, 32'h00BB_00DD);
    t_arm(16'h0201);
    t_frame;
    set_exp(8, 32'h00BB_00DD);
    chk_active(16'h0201);
    t_write(5'd8, 32'h1122_3344, 4'b1010);   // bytes 1,3 only
    t_rd_check(5'd8, 1'b1, 32'h11BB_33DD);
    t_write(5'd8, 32'hFFFF_FFFF, 4'b0000);   // zero-BE: no effect, no conflict
    t_rd_check(5'd8, 1'b1, 32'h11BB_33DD);
    t_arm(16'h0202);
    t_frame;
    set_exp(8, 32'h11BB_33DD);
    chk_active(16'h0202);

    // S7: conflict-counter saturation soak (sticky until reset).
    t_arm(16'h0300);
    @(negedge clk); wr_en = 1'b1; wr_be = 4'hF; wr_data = 32'h0F0F_0F0F;
    for (int k = 0; k < 65600; k++) begin
      wr_addr = (k % 2) ? 5'd1 : 5'd2;
      @(negedge clk);
    end
    wr_en = 1'b0; wr_be = 4'h0;
    if (drop_conflict_cnt !== 16'hFFFF) begin
      errors = errors + 1; $display("FAIL: conflict counter did not saturate @%0t", $time); end
    t_frame;                               // snapshot predates the soak writes
    chk_active(16'h0300);
    if (drop_conflict_cnt !== 16'hFFFF) begin
      errors = errors + 1; $display("FAIL: saturated counter must be sticky @%0t", $time); end
    t_rd_check(5'd1, 1'b1, 32'h0F0F_0F0F);
    t_arm(16'h0301);                       // now commit the soak writes
    t_frame;
    set_exp(1, 32'h0F0F_0F0F);
    set_exp(2, 32'h0F0F_0F0F);
    chk_active(16'h0301);

    // S8: mid-stream synchronous reset with X inputs.
    @(negedge clk);
    cap_act = active_regs; cap_epoch = active_epoch; cap_cnt = drop_conflict_cnt;
    rst = 1'b1;
    wr_en = 1'bx; wr_addr = {ADDR_W{1'bx}}; wr_data = {DATA_W{1'bx}};
    wr_be = {NBE{1'bx}}; commit_req = 1'bx; commit_epoch_in = {EPOCH_W{1'bx}};
    scene_recall = 1'bx; frame_boundary = 1'bx;
    rd_addr = {ADDR_W{1'bx}}; rd_sel_shadow = 1'bx;
    #1;
    if (active_regs !== cap_act || active_epoch !== cap_epoch ||
        drop_conflict_cnt !== cap_cnt) begin
      errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time); end
    @(posedge clk); #1;
    chk_reset_state;
    @(negedge clk);
    rst = 1'b0; wr_en = 1'b0; wr_addr = '0; wr_data = '0; wr_be = '0;
    commit_req = 1'b0; commit_epoch_in = '0; scene_recall = 1'b0;
    frame_boundary = 1'b0; rd_addr = '0; rd_sel_shadow = 1'b0;
    exp_act = '0;
    @(negedge clk);
    chk_reset_state;
    t_write(5'd7, 32'h7777_0007, 4'hF);    // operation resumes after reset
    t_arm(16'h0400);
    t_frame;
    set_exp(7, 32'h7777_0007);
    chk_active(16'h0400);
    if (drop_conflict_cnt !== 16'd0) begin
      errors = errors + 1; $display("FAIL: conflict counter not cleared by reset @%0t", $time); end

    // S9: second instance (NUM_REGS=3, DATA_W=16, EPOCH_W=8) guards + params.
    @(negedge clk);
    wr_en2 = 1'b1; wr_addr2 = 2'd3; wr_data2 = 16'hBEEF; wr_be2 = 2'b11; // illegal
    @(negedge clk); wr_en2 = 1'b0; wr_be2 = 2'b00;
    if (dut2.sh !== 48'd0) begin
      errors = errors + 1; $display("FAIL: out-of-range write must be a no-op @%0t", $time); end
    rd_addr2 = 2'd3; rd_sel_shadow2 = 1'b1;
    @(negedge clk); @(negedge clk);
    if (rd_data2 !== 16'd0) begin
      errors = errors + 1; $display("FAIL: out-of-range read must return 0 @%0t", $time); end
    @(negedge clk);
    wr_en2 = 1'b1; wr_addr2 = 2'd2; wr_data2 = 16'hCAFE; wr_be2 = 2'b01; // low byte
    @(negedge clk); wr_en2 = 1'b0; wr_be2 = 2'b00;
    if (shadow_dirty2 !== 1'b1) begin
      errors = errors + 1; $display("FAIL: dut2 dirty @%0t", $time); end
    rd_addr2 = 2'd2; rd_sel_shadow2 = 1'b1;
    @(negedge clk); @(negedge clk);
    if (rd_data2 !== 16'h00FE) begin
      errors = errors + 1; $display("FAIL: dut2 byte-enable low byte @%0t", $time); end
    @(negedge clk); commit_req2 = 1'b1; commit_epoch_in2 = 8'h77;
    @(negedge clk); commit_req2 = 1'b0;
    if (commit_pending2 !== 1'b1) begin
      errors = errors + 1; $display("FAIL: dut2 pending @%0t", $time); end
    @(negedge clk); frame_boundary2 = 1'b1;
    @(negedge clk); frame_boundary2 = 1'b0;
    if (active_regs2 !== 48'h00FE_0000_0000) begin
      errors = errors + 1; $display("FAIL: dut2 atomic commit data @%0t", $time); end
    if (active_epoch2 !== 8'h77) begin
      errors = errors + 1; $display("FAIL: dut2 epoch @%0t", $time); end
    if (commit_applied2 !== 1'b1) begin
      errors = errors + 1; $display("FAIL: dut2 applied @%0t", $time); end
    @(negedge clk);
    if (commit_applied2 !== 1'b0) begin
      errors = errors + 1; $display("FAIL: dut2 applied pulse width @%0t", $time); end

    if (errors == 0) $display("TB_ATOMIC_CTRL_REGBANK: PASS (0 errors)");
    else             $display("TB_ATOMIC_CTRL_REGBANK: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #2000000;
    $display("TB_ATOMIC_CTRL_REGBANK: FAIL (timeout)");
    $finish;
  end

endmodule
