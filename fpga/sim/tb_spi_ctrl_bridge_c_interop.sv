// -----------------------------------------------------------------------------
// tb_spi_ctrl_bridge_c_interop — file-driven Icarus interop TB for the C99
//   SPI2 frame client (firmware/ch32h417/fpga_ctrl_spi.c) against
//   spi_ctrl_bridge.sv + atomic_ctrl_regbank.sv (GAP-17 wire parity).
//
// Driven by tools/test_spi_ctrl_bridge_interop.py: the host C harness builds
// real MOSI frames (fpga_spi_build_*), this TB replays them bit-for-bit in
// SPI mode 0 and captures full-duplex MISO bytes for fpga_spi_parse_read().
// DUT wiring/parameters match fpga/sim/tb_spi_ctrl_bridge.sv exactly.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_spi_ctrl_bridge_c_interop.vvp \
//       fpga/rtl/atomic_ctrl_regbank.sv fpga/rtl/spi_ctrl_bridge.sv \
//       fpga/sim/tb_spi_ctrl_bridge_c_interop.sv
//   vvp build/tb_spi_ctrl_bridge_c_interop.vvp \
//       +TXHEX=build/spi_interop_tx.hex +RXHEX=build/spi_interop_rx.hex
//   # prints "TB_SPI_CTRL_BRIDGE_C_INTEROP: PASS" on clean completion
//
// +TXHEX=<path> input format (one directive per line):
//   <hex bytes> : contiguous hex string, 2 chars per MOSI byte, MSB first.
//                 One CS_N-low window per line (a full SPI transaction).
//   TICK        : pulse atomic_ctrl_regbank frame_boundary for 1 clk
//                 (frame-boundary commit strobe; no RX line emitted).
//   Blank lines and lines starting with '#' are ignored.
// +RXHEX=<path> output: one contiguous hex line of captured MISO bytes per
//   SPI transaction, same byte count as the corresponding TX line.
//
// Timing contract honored (RTL header): SCLK half period = 8 clk (>= 6,
//   f_SCLK = f_clk/16 <= f_clk/12), CS_N held >= 6 clk after the last SCLK
//   rising edge, and busy (replay FSM) polled clear before the next frame.
// $fatal on timeout, malformed input files, or any X/Z on control outputs.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_spi_ctrl_bridge_c_interop;

  localparam int NUM_REGS = 32;
  localparam int DATA_W   = 32;
  localparam int EPOCH_W  = 16;
  localparam int ADDR_W   = 5;
  localparam int HALF_NS  = 80;    // SCLK half period = 8 clk (>= 6 required)
  localparam int MAX_BYTES = 69;   // 4 hdr + 4*16 payload + 1 CRC (max frame)
  // # ASSUMPTION: busy-clear poll bound; RTL replay <= 2*n+2 = 34 clk max,
  // 100 clk is a generous test-only watchdog (not a repo parameter).
  localparam int BUSY_POLL_MAX = 100;
  // # ASSUMPTION: whole-run simulation timeout (50 ms sim time); the Python
  // driver uses ~30 frames of <= 69 bytes (~11 us each), so this is a
  // test-only hang guard, not a repo latency budget.
  localparam int TIMEOUT_NS = 50_000_000;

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
    $dumpfile("build/tb_spi_ctrl_bridge_c_interop.vcd");
    $dumpvars(0, tb_spi_ctrl_bridge_c_interop);
  end
`endif

  // ---- SPI master (mode 0) — identical bit timing to tb_spi_ctrl_bridge ----
  logic [7:0] txbuf [0:MAX_BYTES-1];
  logic [7:0] rxbuf [0:MAX_BYTES-1];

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
    int poll;
    begin
      spi_cs_n = 1'b0;
      #(HALF_NS);
      for (int i = 0; i < nbytes; i++) begin
        spi_byte(txbuf[i], rxb);
        rxbuf[i] = rxb;
      end
      #(HALF_NS);                  // CS hold >= 6 clk after last rising edge
      spi_cs_n = 1'b1;
      // cs_rise reaches the replay FSM through the 3-FF sync (~3 clk), so
      // let the replay launch before polling it clear (STATUS.busy source);
      // bounded so a stuck replay fails instead of hanging.
      repeat (6) @(negedge clk);
      poll = 0;
      while (dut.state !== 3'd0) begin  // 3'd0 = R_IDLE (replay FSM idle)
        @(negedge clk);
        poll = poll + 1;
        if (poll > BUSY_POLL_MAX)
          $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (busy never cleared)");
      end
      repeat (4) @(negedge clk);   // inter-frame margin (sync + idle)
    end
  endtask

  task automatic tick;
    begin
      @(negedge clk); audio_tick = 1'b1;
      @(negedge clk); audio_tick = 1'b0;
      @(negedge clk);
    end
  endtask

  // ---- continuous monitors ----------------------------------------------------
  logic wr_en_d = 1'b0, commit_req_d = 1'b0;
  int wr_pulses = 0, commit_pulses = 0, frames = 0, ticks = 0;

  always @(posedge clk) begin
    if (!rst) begin
      if ((^{spi_miso, irq_n, reg_wr_en, reg_wr_addr, reg_wr_data,
             reg_wr_be, reg_commit_req, reg_commit_epoch,
             reg_rd_addr, reg_rd_sel_shadow, reg_rd_data,
             active_regs, active_epoch, commit_pending, commit_applied,
             shadow_dirty, drop_conflict_cnt}) === 1'bx)
        $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (X/Z on control outputs @%0t)",
               $time);
      if (reg_wr_en) begin
        if (!spi_cs_n)
          $fatal(1, "MON: reg_wr_en while CS_N low @%0t", $time);
        if (wr_en_d)
          $fatal(1, "MON: reg_wr_en wider than 1 cycle @%0t", $time);
        if (reg_wr_be !== 4'hF)
          $fatal(1, "MON: wr_be != 0xF @%0t", $time);
        wr_pulses = wr_pulses + 1;
      end
      if (reg_commit_req) begin
        if (!spi_cs_n)
          $fatal(1, "MON: reg_commit_req while CS_N low @%0t", $time);
        if (commit_req_d)
          $fatal(1, "MON: reg_commit_req wider than 1 cycle @%0t", $time);
        commit_pulses = commit_pulses + 1;
      end
    end
    wr_en_d <= reg_wr_en;
    commit_req_d <= reg_commit_req;
  end

  // ---- hex file helpers ---------------------------------------------------------
  function automatic int hex_nibble(input byte ch);
    begin
      if (ch >= "0" && ch <= "9") hex_nibble = ch - "0";
      else if (ch >= "a" && ch <= "f") hex_nibble = ch - "a" + 10;
      else if (ch >= "A" && ch <= "F") hex_nibble = ch - "A" + 10;
      else hex_nibble = -1;
    end
  endfunction

  function automatic byte nibble_hex(input int v);
    begin
      nibble_hex = (v < 10) ? byte'("0" + v) : byte'("a" + v - 10);
    end
  endfunction

  // Trim leading/trailing whitespace (incl. CR/LF) in place.
  function automatic string trim(input string s);
    int lo, hi;
    begin
      lo = 0;
      hi = s.len() - 1;
      while (lo <= hi && s.getc(lo) <= 8'h20) lo = lo + 1;
      while (hi >= lo && s.getc(hi) <= 8'h20) hi = hi - 1;
      if (hi < lo) trim = "";
      else trim = s.substr(lo, hi);
    end
  endfunction

  // ---- main sequence -------------------------------------------------------------
  string txpath, rxpath, line, outline;
  int txfd, rxfd, nbytes, code, lo, hi;

  initial begin
    if (!$value$plusargs("TXHEX=%s", txpath))
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (missing +TXHEX=<path>)");
    if (!$value$plusargs("RXHEX=%s", rxpath))
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (missing +RXHEX=<path>)");

    // Sync reset with X/Z on every input (4-state reset contract, mirrors
    // tb_spi_ctrl_bridge S1); outputs must be known/idle after deassert.
    repeat (3) @(posedge clk);
    #1;
    if ((^{spi_miso, irq_n, reg_wr_en, reg_commit_req, active_regs,
           active_epoch, commit_pending, commit_applied, shadow_dirty,
           drop_conflict_cnt, reg_rd_data}) === 1'bx)
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (X on outputs in reset)");
    if (irq_n !== 1'b1 || reg_wr_en !== 1'b0 || reg_commit_req !== 1'b0 ||
        active_regs !== '0)
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (outputs not idle in reset)");
    @(negedge clk);
    rst = 1'b0;
    spi_sclk = 1'b0; spi_cs_n = 1'b1; spi_mosi = 1'b0; audio_tick = 1'b0;
    repeat (2) @(negedge clk);

    txfd = $fopen(txpath, "r");
    if (txfd == 0)
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (cannot open TXHEX '%s')",
             txpath);
    rxfd = $fopen(rxpath, "w");
    if (rxfd == 0)
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (cannot open RXHEX '%s')",
             rxpath);

    while ($fgets(line, txfd) > 0) begin
      line = trim(line);
      if (line.len() == 0 || line.getc(0) == "#") continue;
      if (line == "TICK") begin
        tick;
        ticks = ticks + 1;
        continue;
      end
      if (line.len() % 2 != 0 || line.len() / 2 > MAX_BYTES)
        $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (bad TX line length %0d)",
               line.len());
      nbytes = line.len() / 2;
      for (int i = 0; i < nbytes; i++) begin
        lo = hex_nibble(line.getc(2*i));
        hi = hex_nibble(line.getc(2*i+1));
        if (lo < 0 || hi < 0)
          $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (non-hex TX char)");
        txbuf[i] = byte'((lo << 4) | hi);
      end
      spi_frame(nbytes);
      frames = frames + 1;
      outline = "";
      for (int i = 0; i < nbytes; i++)
        outline = $sformatf("%s%c%c", outline,
                            nibble_hex(int'(rxbuf[i]) >> 4),
                            nibble_hex(int'(rxbuf[i]) & 15));
      $fdisplay(rxfd, "%s", outline);
    end
    $fclose(txfd);
    $fclose(rxfd);

    if (frames == 0)
      $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (no SPI frames in TXHEX)");
    $display("TB_SPI_CTRL_BRIDGE_C_INTEROP: PASS (%0d frames, %0d ticks, %0d write pulses, %0d commits)",
             frames, ticks, wr_pulses, commit_pulses);
    $finish;
  end

  initial begin
    #TIMEOUT_NS;
    $fatal(1, "TB_SPI_CTRL_BRIDGE_C_INTEROP: FAIL (timeout)");
  end

endmodule
