// -----------------------------------------------------------------------------
// tb_spi_ctrl_bridge — 4-state Icarus Verilog test for the CH32H417 SPI2
//   control bridge + atomic_ctrl_regbank client (Qwen Handoff 3, GAP-17).
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_spi_ctrl_bridge.vvp \
//       fpga/rtl/atomic_ctrl_regbank.sv fpga/rtl/spi_ctrl_bridge.sv \
//       fpga/sim/tb_spi_ctrl_bridge.sv
//   vvp build/tb_spi_ctrl_bridge.vvp   # prints "TB_SPI_CTRL_BRIDGE: PASS"
//
// Checks ($fatal on ANY mismatch):
//   S1 reset/X-propagation: X/Z on every input during sync reset; all bridge
//      and regbank outputs X-free and zero/idle after deassert.
//   S2 single write + commit_req: golden frame (shared with C99 client),
//      exactly ONE reg_wr_en pulse AFTER CS_N rise, shadow-only until
//      audio_tick, then atomic active commit + epoch; STATUS/IRQ handshake.
//   S3 4-word burst write (no commit): 4 single-cycle pulses, active bank
//      frozen across 4 audio_ticks; COMMIT-only bridge reg then atomic apply.
//   S4 mid-frame CS_N abort: proto_err sticky, ZERO writes, banks unchanged.
//   S5 corrupted-CRC write: crc_err sticky, ZERO writes, banks unchanged,
//      irq_n asserts with IRQ_EN, deasserts on W1C.
//   S6 SPI readback: active burst, shadow-vs-active split, SCRATCH loopback,
//      ACTIVE_EPOCH, STATUS; corrupted read-header CRC -> all-0xFF marker.
//   S7 illegal LEN / reserved CMD bits: proto_err, no writes.
//   S8 mid-frame synchronous reset with X inputs (shared rst clears regbank
//      too), then normal operation resumes.
//   S9 extra clocks after a valid write CRC: frame dropped, proto_err.
//   Continuous monitors: reg_wr_en/reg_commit_req NEVER while CS_N low,
//   never 2 cycles wide, every pulse matches the expected-write scoreboard.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_spi_ctrl_bridge;

  localparam int NUM_REGS = 32;
  localparam int DATA_W   = 32;
  localparam int EPOCH_W  = 16;
  localparam int ADDR_W   = 5;
  localparam int HALF_NS  = 80;    // SCLK half period = 8 clk (>= 6 required)

  logic clk = 1'b0;
  logic rst = 1'b1;
  always #5 clk = ~clk;

  logic spi_sclk = 1'bx;
  logic spi_cs_n = 1'bx;
  logic spi_mosi = 1'bx;
  wire  spi_miso;
  wire  irq_n;

  wire                 reg_wr_en;
  wire  [ADDR_W-1:0]   reg_wr_addr;
  wire  [31:0]         reg_wr_data;
  wire  [3:0]          reg_wr_be;
  wire                 reg_commit_req;
  wire  [EPOCH_W-1:0]  reg_commit_epoch;
  wire  [ADDR_W-1:0]   reg_rd_addr;
  wire                 reg_rd_sel_shadow;
  wire  [31:0]         reg_rd_data;
  wire                 commit_pending, commit_applied, shadow_dirty;
  wire  [15:0]         drop_conflict_cnt;
  wire  [EPOCH_W-1:0]  active_epoch;
  wire  [NUM_REGS*DATA_W-1:0] active_regs;

  logic audio_tick = 1'bx;

  spi_ctrl_bridge #(.REG_NUM_REGS(NUM_REGS), .REG_ADDR_W(ADDR_W),
                    .EPOCH_W(EPOCH_W), .MAX_WORDS(16)) dut (
    .clk(clk), .rst(rst),
    .spi_sclk(spi_sclk), .spi_cs_n(spi_cs_n), .spi_mosi(spi_mosi),
    .spi_miso(spi_miso), .irq_n(irq_n),
    .reg_wr_en(reg_wr_en), .reg_wr_addr(reg_wr_addr),
    .reg_wr_data(reg_wr_data), .reg_wr_be(reg_wr_be),
    .reg_commit_req(reg_commit_req), .reg_commit_epoch(reg_commit_epoch),
    .reg_rd_addr(reg_rd_addr), .reg_rd_sel_shadow(reg_rd_sel_shadow),
    .reg_rd_data(reg_rd_data),
    .commit_pending(commit_pending), .commit_applied(commit_applied),
    .shadow_dirty(shadow_dirty), .drop_conflict_cnt(drop_conflict_cnt),
    .active_epoch(active_epoch),
    .ext_rd_addr(), .ext_rd_data(32'd0)
  );

  atomic_ctrl_regbank #(.NUM_REGS(NUM_REGS), .DATA_W(DATA_W), .EPOCH_W(EPOCH_W))
    rb (
    .clk(clk), .rst(rst),
    .wr_en(reg_wr_en), .wr_addr(reg_wr_addr), .wr_data(reg_wr_data),
    .wr_be(reg_wr_be),
    .commit_req(reg_commit_req), .commit_epoch_in(reg_commit_epoch),
    .scene_recall(1'b0), .frame_boundary(audio_tick),
    .active_regs(active_regs), .active_epoch(active_epoch),
    .commit_pending(commit_pending), .commit_applied(commit_applied),
    .drop_conflict_cnt(drop_conflict_cnt), .shadow_dirty(shadow_dirty),
    .rd_addr(reg_rd_addr), .rd_sel_shadow(reg_rd_sel_shadow),
    .rd_data(reg_rd_data)
  );

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_spi_ctrl_bridge.vcd");
    $dumpvars(0, tb_spi_ctrl_bridge);
  end
`endif

  // ---- CRC-8 (poly 0x07, init 0) — identical to RTL and C99 client ----------
  function automatic logic [7:0] crc8(input logic [7:0] seed,
                                      input logic [7:0] d);
    logic [7:0] r;
    begin
      r = seed ^ d;
      for (int i = 0; i < 8; i++)
        r = r[7] ? ({r[6:0], 1'b0} ^ 8'h07) : {r[6:0], 1'b0};
      crc8 = r;
    end
  endfunction

  // ---- SPI master (mode 0) ----------------------------------------------------
  logic [7:0] txbuf [0:68];
  logic [7:0] rxbuf [0:68];
  logic [31:0] wbuf [0:15];

  task automatic spi_byte(input logic [7:0] tx, output logic [7:0] rx);
    begin
      for (int b = 7; b >= 0; b--) begin
        spi_mosi = tx[b];
        #(HALF_NS);
        spi_sclk = 1'b1;
        #1;
        rx[b] = spi_miso;          // master samples on the rising edge
        #(HALF_NS-1);
        spi_sclk = 1'b0;           // slave re-drives MISO on the falling edge
      end
    end
  endtask

  task automatic spi_frame(input int nbytes);
    logic [7:0] rxb;
    begin
      spi_cs_n = 1'b0;
      #(HALF_NS);
      for (int i = 0; i < nbytes; i++) begin
        spi_byte(txbuf[i], rxb);
        rxbuf[i] = rxb;
      end
      #(HALF_NS);                  // CS hold >= 6 clk after last rising edge
      spi_cs_n = 1'b1;
      #(600);                      // inter-frame gap > max replay (34 clk)
    end
  endtask

  // ---- expected-write scoreboard (enqueue ONLY for regbank writes that land) -
  logic [ADDR_W-1:0] exp_addr [0:255];
  logic [31:0]       exp_data [0:255];
  int exp_head = 0, exp_tail = 0;
  int wr_pulses = 0, commit_pulses = 0, applied_pulses = 0, wr_before = 0;
  logic wr_en_d = 1'b0, commit_req_d = 1'b0;

  task automatic expect_write(input logic [ADDR_W-1:0] a, input logic [31:0] d);
    begin
      exp_addr[exp_tail] = a; exp_data[exp_tail] = d;
      exp_tail = exp_tail + 1;
    end
  endtask

  always @(posedge clk) begin
    if (!rst) begin
      if (reg_wr_en) begin
        if (!spi_cs_n)
          $fatal(1, "MON: reg_wr_en while CS_N low @%0t", $time);
        if (wr_en_d)
          $fatal(1, "MON: reg_wr_en wider than 1 cycle @%0t", $time);
        if (exp_head == exp_tail)
          $fatal(1, "MON: UNEXPECTED write (CRC/abort frame mutated?) @%0t", $time);
        if (reg_wr_addr !== exp_addr[exp_head] ||
            reg_wr_data !== exp_data[exp_head])
          $fatal(1, "MON: write addr/data mismatch got %0d/%h exp %0d/%h @%0t",
                 reg_wr_addr, reg_wr_data,
                 exp_addr[exp_head], exp_data[exp_head], $time);
        if (reg_wr_be !== 4'hF)
          $fatal(1, "MON: wr_be != 0xF @%0t", $time);
        exp_head = exp_head + 1;
        wr_pulses = wr_pulses + 1;
      end
      if (reg_commit_req) begin
        if (!spi_cs_n)
          $fatal(1, "MON: reg_commit_req while CS_N low @%0t", $time);
        if (commit_req_d)
          $fatal(1, "MON: reg_commit_req wider than 1 cycle @%0t", $time);
        commit_pulses = commit_pulses + 1;
      end
      if (commit_applied) applied_pulses = applied_pulses + 1;
    end
    wr_en_d <= reg_wr_en;
    commit_req_d <= reg_commit_req;
  end

  // ---- frame builders ---------------------------------------------------------
  task automatic build_write(input logic [7:0] addr, input int n,
                             input logic commit);
    logic [7:0] c;
    begin
      c = 8'h00;
      txbuf[0] = (n > 1 ? 8'h40 : 8'h00) | (commit ? 8'h20 : 8'h00);
      txbuf[1] = addr;
      txbuf[2] = 4*n;
      for (int i = 0; i < n; i++) begin
        txbuf[3+4*i] = wbuf[i][31:24]; txbuf[4+4*i] = wbuf[i][23:16];
        txbuf[5+4*i] = wbuf[i][15:8];  txbuf[6+4*i] = wbuf[i][7:0];
      end
      for (int i = 0; i < 3+4*n; i++) c = crc8(c, txbuf[i]);
      txbuf[3+4*n] = c;
    end
  endtask

  task automatic build_read(input logic [7:0] addr, input int n,
                            input logic shadow);
    logic [7:0] c;
    begin
      c = 8'h00;
      txbuf[0] = 8'h80 | (n > 1 ? 8'h40 : 8'h00) | (shadow ? 8'h10 : 8'h00);
      txbuf[1] = addr;
      txbuf[2] = 4*n;
      for (int i = 0; i < 3; i++) c = crc8(c, txbuf[i]);
      txbuf[3] = c;
      for (int i = 4; i < 4+4*n+1; i++) txbuf[i] = 8'h00;  // dummy clocks
    end
  endtask

  // ---- checks -----------------------------------------------------------------
  task automatic chk(input logic cond, input string msg);
    begin
      if (cond !== 1'b1) $fatal(1, "FAIL: %s @%0t", msg, $time);
    end
  endtask

  task automatic chk_xfree;
    begin
      if ((^{spi_miso, irq_n, reg_wr_en, reg_wr_addr, reg_wr_data,
             reg_wr_be, reg_commit_req, reg_commit_epoch,
             reg_rd_addr, reg_rd_sel_shadow, active_regs,
             active_epoch, commit_pending, commit_applied,
             shadow_dirty, drop_conflict_cnt, reg_rd_data}) === 1'bx) begin
        $display("XDEBUG: miso=%b irq_n=%b wr_en=%b wr_addr=%b wr_data=%h wr_be=%b creq=%b cepoch=%h raddr=%b rsel=%b act_xor=%b aepoch=%h cpend=%b cappl=%b sdirty=%b drop=%h rdata=%h",
                 spi_miso, irq_n, reg_wr_en, reg_wr_addr, reg_wr_data,
                 reg_wr_be, reg_commit_req, reg_commit_epoch,
                 reg_rd_addr, reg_rd_sel_shadow, ^active_regs, active_epoch,
                 commit_pending, commit_applied, shadow_dirty,
                 drop_conflict_cnt, reg_rd_data);
        $fatal(1, "FAIL: X/Z on outputs @%0t", $time);
      end
    end
  endtask

  task automatic tick;
    begin
      @(negedge clk); audio_tick = 1'b1;
      @(negedge clk); audio_tick = 1'b0;
      @(negedge clk);
    end
  endtask

  task automatic idle_inputs;
    begin
      spi_sclk = 1'b0; spi_cs_n = 1'b1; spi_mosi = 1'b0; audio_tick = 1'b0;
    end
  endtask

  logic [31:0] rbuf [0:15];
  logic [7:0]  rd_trailer;
  task automatic do_read(input logic [7:0] addr, input int n,
                         input logic shadow);
    logic [7:0] c;
    begin
      build_read(addr, n, shadow);
      spi_frame(4+4*n+1);
      c = 8'h00;
      for (int i = 0; i < 4*n; i++) c = crc8(c, rxbuf[4+i]);
      for (int i = 0; i < n; i++)
        rbuf[i] = {rxbuf[4+4*i], rxbuf[5+4*i], rxbuf[6+4*i], rxbuf[7+4*i]};
      rd_trailer = rxbuf[4+4*n];
      for (int i = 0; i < 4; i++)
        chk(rxbuf[i] == 8'h00, "read MISO header byte != 0x00");
      chk(rd_trailer == c, "read payload CRC mismatch");
    end
  endtask

  task automatic do_write(input logic [7:0] addr, input int n,
                          input logic commit);
    begin
      build_write(addr, n, commit);
      if (addr < 8'h80)
        for (int i = 0; i < n; i++)
          expect_write(addr[ADDR_W-1:0] + i[ADDR_W-1:0], wbuf[i]);
      spi_frame(4+4*n);
    end
  endtask

  task automatic wr_single(input logic [7:0] addr, input logic [31:0] d,
                           input logic commit);
    begin
      wbuf[0] = d;
      do_write(addr, 1, commit);
    end
  endtask

  logic [31:0] st;
  logic [7:0] rxb_tmp;
  logic [7:0] golden [0:19];
  int i;

  // ---- main sequence -----------------------------------------------------------
  initial begin
    // S1: sync reset with X/Z on EVERY input; outputs must be known/idle.
    repeat (3) @(posedge clk);
    #1;
    chk_xfree;
    chk(irq_n == 1'b1, "irq_n not idle-high after reset");
    chk(reg_wr_en == 1'b0, "reg_wr_en not 0 after reset");
    chk(reg_commit_req == 1'b0, "reg_commit_req not 0 after reset");
    chk(active_regs == '0, "active_regs not cleared");
    @(negedge clk); rst = 1'b0; idle_inputs;
    repeat (2) @(negedge clk);
    chk_xfree;

    // S2: single write reg3 + commit_req (golden frame shared with C99).
    wbuf[0] = 32'hDEAD_0003;
    build_write(8'h03, 1, 1'b1);
    golden[0]=8'h20; golden[1]=8'h03; golden[2]=8'h04; golden[3]=8'hDE;
    golden[4]=8'hAD; golden[5]=8'h00; golden[6]=8'h03; golden[7]=8'h8C;
    for (i = 0; i < 8; i++) chk(txbuf[i] == golden[i], "S2 golden frame byte");
    expect_write(5'd3, 32'hDEAD_0003);
    spi_frame(8);
    chk(wr_pulses == 1, "S2 exactly one write pulse");
    chk(rb.sh[3*32 +: 32] == 32'hDEAD_0003, "S2 shadow reg3");
    chk(commit_pending == 1'b1, "S2 commit not pending");
    chk(active_regs == '0, "S2 active changed before audio_tick");
    tick;
    chk(active_regs[3*32 +: 32] == 32'hDEAD_0003, "S2 active reg3 after tick");
    chk(active_epoch == 16'd0, "S2 active epoch 0");
    chk(commit_pending == 1'b0, "S2 pending not consumed");
    chk(applied_pulses == 1, "S2 commit_applied count");
    do_read(8'h80, 1, 1'b0);                // STATUS
    st = rbuf[0];
    chk((st & 32'h27) == 32'h20, "S2 STATUS: commit_done only");
    do_read(8'h82, 1, 1'b0);                // EPOCH (auto-incremented)
    chk(rbuf[0] == 32'd1, "S2 epoch auto-increment");

    // S3: 4-word burst regs8..11, NO commit; active frozen across ticks.
    wbuf[0]=32'h1111_1111; wbuf[1]=32'h2222_2222;
    wbuf[2]=32'h3333_3333; wbuf[3]=32'h4444_4444;
    build_write(8'h08, 4, 1'b0);
    golden[0]=8'h40; golden[1]=8'h08; golden[2]=8'h10;
    golden[3]=8'h11; golden[4]=8'h11; golden[5]=8'h11; golden[6]=8'h11;
    golden[7]=8'h22; golden[8]=8'h22; golden[9]=8'h22; golden[10]=8'h22;
    golden[11]=8'h33; golden[12]=8'h33; golden[13]=8'h33; golden[14]=8'h33;
    golden[15]=8'h44; golden[16]=8'h44; golden[17]=8'h44; golden[18]=8'h44;
    golden[19]=8'hA2;
    for (i = 0; i < 20; i++) chk(txbuf[i] == golden[i], "S3 golden burst byte");
    for (i = 0; i < 4; i++) expect_write(5'd8 + i[4:0], wbuf[i]);
    spi_frame(20);
    chk(wr_pulses == 5, "S3 four burst pulses");
    for (i = 0; i < 4; i++)
      chk(rb.sh[(8+i)*32 +: 32] == wbuf[i], "S3 shadow word");
    chk(commit_pending == 1'b0, "S3 no commit armed");
    repeat (4) begin
      tick;
      chk(active_regs[8*32 +: 32] == 32'd0, "S3 active frozen without commit");
    end
    wr_single(8'h85, 32'd0, 1'b0);          // COMMIT-only bridge register
    chk(commit_pending == 1'b1, "S3 COMMIT reg armed");
    tick;
    chk(active_regs[8*32  +: 32] == 32'h1111_1111, "S3 atomic burst apply w0");
    chk(active_regs[9*32  +: 32] == 32'h2222_2222, "S3 atomic burst apply w1");
    chk(active_regs[10*32 +: 32] == 32'h3333_3333, "S3 atomic burst apply w2");
    chk(active_regs[11*32 +: 32] == 32'h4444_4444, "S3 atomic burst apply w3");
    chk(active_epoch == 16'd1, "S3 active epoch 1");
    chk(applied_pulses == 2, "S3 applied count");

    // S4: mid-frame CS_N abort (header + 2 payload bytes only).
    wr_before = wr_pulses;
    wbuf[0] = 32'hBBBB_BBBB;
    build_write(8'h0C, 1, 1'b0);
    spi_cs_n = 1'b0; #(HALF_NS);
    for (i = 0; i < 5; i++) begin spi_byte(txbuf[i], rxb_tmp); rxbuf[i] = rxb_tmp; end
    #(HALF_NS); spi_cs_n = 1'b1; #(600);
    chk(wr_pulses == wr_before, "S4 abort must not write");
    chk(rb.sh[12*32 +: 32] == 32'd0, "S4 shadow untouched");
    chk(dut.proto_err_q == 1'b1, "S4 proto_err sticky");
    do_read(8'h80, 1, 1'b0);
    chk((rbuf[0] & 32'h2) == 32'h2, "S4 STATUS proto_err");
    wr_single(8'h80, 32'h2, 1'b0);          // W1C proto_err
    do_read(8'h80, 1, 1'b0);
    chk((rbuf[0] & 32'h2) == 32'd0, "S4 proto_err W1C cleared");

    // S5: corrupted-CRC write + IRQ handshake.
    wr_single(8'h80, 32'h20, 1'b0);         // W1C commit_done (from S3)
    wr_single(8'h81, 32'h3, 1'b0);          // IRQ_EN = err | commit_done
    chk(irq_n == 1'b1, "S5 irq idle before error");
    wr_before = wr_pulses;
    wbuf[0] = 32'hCCCC_CCCC;
    build_write(8'h0D, 1, 1'b0);
    txbuf[7] = txbuf[7] ^ 8'h01;            // corrupt CRC byte
    spi_frame(8);
    chk(wr_pulses == wr_before, "S5 CRC-fail must not write");
    chk(rb.sh[13*32 +: 32] == 32'd0, "S5 shadow untouched");
    chk(active_regs[13*32 +: 32] == 32'd0, "S5 active untouched");
    chk(dut.crc_err_q == 1'b1, "S5 crc_err sticky");
    chk(irq_n == 1'b0, "S5 irq_n asserted on crc_err");
    wr_single(8'h80, 32'h1, 1'b0);          // W1C crc_err
    chk(irq_n == 1'b1, "S5 irq_n deasserted after W1C");
    do_read(8'h80, 1, 1'b0);
    chk((rbuf[0] & 32'h3) == 32'd0, "S5 error flags cleared");

    // S6: SPI readback (active burst, shadow split, scratch, epoch, status).
    do_read(8'h08, 4, 1'b0);
    chk(rbuf[0]==32'h1111_1111 && rbuf[1]==32'h2222_2222 &&
        rbuf[2]==32'h3333_3333 && rbuf[3]==32'h4444_4444, "S6 active burst read");
    wr_single(8'h0E, 32'hDDDD_DDDD, 1'b0);  // reg14 shadow only
    do_read(8'h0E, 1, 1'b1);
    chk(rbuf[0] == 32'hDDDD_DDDD, "S6 shadow read reg14");
    do_read(8'h0E, 1, 1'b0);
    chk(rbuf[0] == 32'd0, "S6 active read reg14 uncommitted");
    wr_single(8'h83, 32'hCAFE_BABE, 1'b0);  // SCRATCH
    do_read(8'h83, 1, 1'b0);
    chk(rbuf[0] == 32'hCAFE_BABE, "S6 SCRATCH loopback");
    do_read(8'h84, 1, 1'b0);
    chk(rbuf[0] == 32'd1, "S6 ACTIVE_EPOCH");
    do_read(8'h80, 1, 1'b0);
    chk((rbuf[0] & 32'h3F) == 32'h10, "S6 STATUS: shadow_dirty only");
    build_read(8'h08, 1, 1'b0);             // corrupted read-header CRC
    txbuf[3] = txbuf[3] ^ 8'h01;
    spi_frame(9);
    for (i = 4; i < 9; i++) chk(rxbuf[i] == 8'hFF, "S6 error marker 0xFF");
    chk(dut.crc_err_q == 1'b1, "S6 read crc_err sticky");
    wr_single(8'h80, 32'h1, 1'b0);          // W1C

    // S7: illegal LEN (burst, LEN=5) and reserved CMD bits.
    wr_before = wr_pulses;
    wbuf[0] = 32'h9999_9999;
    build_write(8'h0F, 1, 1'b0);
    txbuf[0] = 8'h40; txbuf[2] = 8'h05;     // BURST with LEN=5 (illegal)
    spi_frame(8);
    chk(wr_pulses == wr_before, "S7 illegal LEN must not write");
    chk(dut.proto_err_q == 1'b1, "S7 proto_err");
    wr_single(8'h80, 32'h2, 1'b0);          // W1C
    build_write(8'h0F, 1, 1'b0);
    txbuf[0] = 8'h01;                       // reserved CMD bit
    spi_frame(8);
    chk(wr_pulses == wr_before, "S7 reserved CMD must not write");
    chk(dut.proto_err_q == 1'b1, "S7 proto_err reserved");
    wr_single(8'h80, 32'h2, 1'b0);          // W1C

    // S8: mid-frame synchronous reset with X inputs (shared rst), then resume.
    wbuf[0] = 32'hABCD_1234;
    build_write(8'h10, 1, 1'b0);
    spi_cs_n = 1'b0; #(HALF_NS);
    for (i = 0; i < 4; i++) begin spi_byte(txbuf[i], rxb_tmp); rxbuf[i] = rxb_tmp; end
    @(negedge clk);
    rst = 1'b1;
    spi_sclk = 1'bx; spi_cs_n = 1'bx; spi_mosi = 1'bx; audio_tick = 1'bx;
    repeat (2) @(posedge clk);
    #1;
    chk_xfree;
    chk(active_regs == '0, "S8 shared reset clears regbank active too");
    @(negedge clk); rst = 1'b0; idle_inputs;
    repeat (2) @(negedge clk);
    chk_xfree;
    chk(dut.bit_cnt == 0 && dut.byte_cnt == 0, "S8 counters cleared");
    wr_before = wr_pulses;
    wr_single(8'h10, 32'hEEEE_EEEE, 1'b1);  // reg16 write + commit after reset
    tick;
    chk(active_regs[16*32 +: 32] == 32'hEEEE_EEEE, "S8 post-reset commit");
    chk(wr_pulses == wr_before + 1, "S8 write count");

    // S9: extra clocks after a valid write CRC -> frame dropped.
    wr_before = wr_pulses;
    wbuf[0] = 32'h7777_7777;
    build_write(8'h11, 1, 1'b0);
    txbuf[8] = 8'h00;                       // one extra byte after CRC
    spi_cs_n = 1'b0; #(HALF_NS);
    for (i = 0; i < 9; i++) begin spi_byte(txbuf[i], rxb_tmp); rxbuf[i] = rxb_tmp; end
    #(HALF_NS); spi_cs_n = 1'b1; #(600);
    chk(wr_pulses == wr_before, "S9 extra-clock frame must be dropped");
    chk(rb.sh[17*32 +: 32] == 32'd0, "S9 shadow untouched");
    chk(dut.proto_err_q == 1'b1, "S9 proto_err");
    wr_single(8'h80, 32'h2, 1'b0);          // W1C

    chk(exp_head == exp_tail, "all expected writes consumed");
    $display("TB_SPI_CTRL_BRIDGE: PASS (0 errors, %0d write pulses, %0d commits)",
             wr_pulses, commit_pulses);
    $finish;
  end

  initial begin
    #2000000;
    $fatal(1, "TB_SPI_CTRL_BRIDGE: FAIL (timeout)");
  end

endmodule
