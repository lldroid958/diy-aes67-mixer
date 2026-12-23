// SymbiYosys formal verification harness for tdm8_i2s_framer.
// NOTE: uses dut.* hierarchical references (not supported by native Yosys
// read_verilog, yosys#647) — convert to `expose` or `ifdef FORMAL before CI.
// Results: PENDING CI (no sby/yosys/z3 on this Windows host).

`timescale 1ns/1ps

module tdm8_i2s_framer_formal (
  input logic            clk,
  input logic            rst_n,
  input logic [2*6-1:0]  tx_data,
  input logic            tx_valid,
  input logic            rx_ready,
  input logic            sd_in
);

  localparam int N_SLOTS    = 2;
  localparam int SLOT_BITS  = 8;
  localparam int AUDIO_BITS = 6;
  localparam int FRAME_BCLK = N_SLOTS * SLOT_BITS;

  logic                 bclk_out;
  logic                 fsync_out;
  logic                 sd_out;
  logic                 frame_tick;
  logic                 tx_ready;
  logic [N_SLOTS*6-1:0] rx_data;
  logic                 rx_valid;
  logic [31:0]          tx_underrun_cnt;
  logic [31:0]          rx_overrun_cnt;

  tdm8_i2s_framer #(
    .MODE(1),
    .N_SLOTS(N_SLOTS),
    .SLOT_BITS(SLOT_BITS),
    .AUDIO_BITS(AUDIO_BITS),
    .FSYNC_DELAY_BCLK(0),
    .CLK_PER_BCLK(2),
    .CNT_W(32)
  ) dut (
    .clk(clk),
    .rst_n(rst_n),
    .bclk_out(bclk_out),
    .fsync_out(fsync_out),
    .sd_out(sd_out),
    .sd_in(sd_in),
    .frame_tick(frame_tick),
    .tx_data(tx_data),
    .tx_valid(tx_valid),
    .tx_ready(tx_ready),
    .rx_data(rx_data),
    .rx_valid(rx_valid),
    .rx_ready(rx_ready),
    .tx_underrun_cnt(tx_underrun_cnt),
    .rx_overrun_cnt(rx_overrun_cnt)
  );

  logic f_past_valid = 1'b0;
  int   fsync_gap_bclk;
  logic fsync_seen;

  always_ff @(posedge clk) begin
    f_past_valid <= 1'b1;
    if (!f_past_valid)
      assume(!rst_n);

    if (!rst_n) begin
      fsync_gap_bclk <= 0;
      fsync_seen     <= 1'b0;
    end else if (dut.bclk_fall_en) begin
      if (fsync_out) begin
        if (fsync_seen)
          assert(fsync_gap_bclk == FRAME_BCLK);
        fsync_seen     <= 1'b1;
        fsync_gap_bclk <= 1;
      end else if (fsync_seen) begin
        fsync_gap_bclk <= fsync_gap_bclk + 1;
      end
    end

    if (f_past_valid && rst_n && $past(rst_n)) begin
      if (dut.tx_eff_active && (dut.tx_eff_bit >= AUDIO_BITS)) begin
        assert(sd_out == 1'b0);
      end

      if ($past(rx_valid) && !$past(rx_ready)) begin
        assert(rx_valid);
      end
      if ($past(tx_valid) && !$past(tx_ready)) begin
        assume(tx_data == $past(tx_data));
      end

      assert(^bclk_out !== 1'bx);
      assert(^fsync_out !== 1'bx);
      assert(^sd_out !== 1'bx);
      assert(^tx_ready !== 1'bx);
      assert(^rx_valid !== 1'bx);
    end

    if (f_past_valid && rst_n) begin
      cover(rx_valid && rx_ready);
      cover(tx_underrun_cnt > 0);
      cover(rx_overrun_cnt > 0);
      cover(frame_tick);
    end
  end

endmodule
