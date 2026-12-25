// -----------------------------------------------------------------------------
// gate_b1_uart_trx — parameterized 8N1 UART TX + 16x-oversampled RX (Gate B1).
//   * TX: clean bit timer from CLK_HZ/BAUD (100 MHz / 115200 -> 868 clks/bit).
//   * RX: 2-FF input synchronizer, 16x oversample, 3-sample majority vote at
//         mid-bit, framing-error flag (bad stop bit) and false-start reject.
// Pure synthesizable SV-2012; no vendor primitives; Icarus/Verilator/Vivado safe.
// -----------------------------------------------------------------------------
`default_nettype none

module gate_b1_uart_trx #(
    parameter int unsigned CLK_HZ           = 100_000_000,
    parameter int unsigned BAUD             = 115_200,
    parameter int unsigned CLK_DIV_OVERRIDE = 0
) (
    input  wire logic       clk,
    input  wire logic       rst,
    input  wire logic       rx_pin,
    output wire logic       tx_pin,
    output logic            rx_valid,
    output logic [7:0]      rx_data,
    output logic            rx_ferr,
    input  wire logic       tx_valid,
    input  wire logic [7:0] tx_data,
    output logic            tx_ready
);

  localparam int unsigned BIT_CLKS =
      (CLK_DIV_OVERRIDE > 0) ? CLK_DIV_OVERRIDE : ((CLK_HZ + BAUD/2) / BAUD);
  localparam int unsigned OS_CLKS = (BIT_CLKS/16 > 0) ? (BIT_CLKS/16) : 1;

  function automatic logic maj3(input logic a, input logic b, input logic c);
    maj3 = (a & b) | (a & c) | (b & c);
  endfunction

  // ---- TX ------------------------------------------------------------------
  logic        tx_run;
  logic [3:0]  tx_bit;
  logic [15:0] tx_cnt;
  logic [7:0]  tx_shift;
  logic        tx_pin_r;
  assign tx_pin = tx_pin_r;

  always_ff @(posedge clk) begin
    if (rst) begin
      tx_run <= 1'b0; tx_bit <= 4'd0; tx_cnt <= 16'd0;
      tx_shift <= 8'd0; tx_pin_r <= 1'b1; tx_ready <= 1'b1;
    end else if (!tx_run) begin
      tx_pin_r <= 1'b1; tx_ready <= 1'b1;
      if (tx_valid) begin
        tx_shift <= tx_data; tx_bit <= 4'd0; tx_cnt <= 16'd0;
        tx_pin_r <= 1'b0;
        tx_run <= 1'b1; tx_ready <= 1'b0;
      end
    end else begin
      if (32'(tx_cnt) == BIT_CLKS-1) begin
        tx_cnt <= 16'd0;
        if (tx_bit < 4'd8) begin
          tx_pin_r <= tx_shift[tx_bit[2:0]];
          tx_bit <= tx_bit + 4'd1;
        end else if (tx_bit == 4'd8) begin
          tx_pin_r <= 1'b1;
          tx_bit <= 4'd9;
        end else begin
          tx_run <= 1'b0; tx_ready <= 1'b1; tx_pin_r <= 1'b1;
        end
      end else tx_cnt <= tx_cnt + 16'd1;
    end
  end

  // ---- RX ------------------------------------------------------------------
  logic rx_s1, rx_s2;
  always_ff @(posedge clk) begin
    if (rst) begin rx_s1 <= 1'b1; rx_s2 <= 1'b1; end
    else begin rx_s1 <= rx_pin; rx_s2 <= rx_s1; end
  end

  logic [15:0] os_cnt;
  logic        os_tick;
  always_ff @(posedge clk) begin
    if (rst) begin os_cnt <= 16'd0; os_tick <= 1'b0; end
    else if (32'(os_cnt) == OS_CLKS-1) begin os_cnt <= 16'd0; os_tick <= 1'b1; end
    else begin os_cnt <= os_cnt + 16'd1; os_tick <= 1'b0; end
  end

  logic        rx_busy;
  logic [3:0]  rx_tick;
  logic [3:0]  rx_bit;
  logic [7:0]  rx_shift;
  logic [1:0]  rx_samp;
  logic        rx_valid_r, rx_ferr_r;
  logic [7:0]  rx_data_r;
  assign rx_valid = rx_valid_r;
  assign rx_data  = rx_data_r;
  assign rx_ferr  = rx_ferr_r;

  always_ff @(posedge clk) begin
    if (rst) begin
      rx_busy <= 1'b0; rx_tick <= 4'd0; rx_bit <= 4'd0; rx_shift <= 8'd0;
      rx_samp <= 2'd0; rx_valid_r <= 1'b0; rx_ferr_r <= 1'b0; rx_data_r <= 8'd0;
    end else begin
      rx_valid_r <= 1'b0; rx_ferr_r <= 1'b0;
      if (!rx_busy) begin
        if (rx_s2 == 1'b0) begin
          rx_busy <= 1'b1; rx_tick <= 4'd0; rx_bit <= 4'd0; rx_samp <= 2'd0;
        end
      end else if (os_tick) begin
        if (rx_tick == 4'd7) rx_samp[0] <= rx_s2;
        if (rx_tick == 4'd8) rx_samp[1] <= rx_s2;
        if (rx_tick == 4'd9) begin
          case (rx_bit)
            4'd0: if (maj3(rx_samp[0], rx_samp[1], rx_s2) != 1'b0)
                    rx_busy <= 1'b0;
            4'd9: begin
                    if (maj3(rx_samp[0], rx_samp[1], rx_s2) == 1'b1) begin
                      rx_valid_r <= 1'b1; rx_data_r <= rx_shift;
                    end else rx_ferr_r <= 1'b1;
                    rx_busy <= 1'b0;
                  end
            default: rx_shift[rx_bit-1] <= maj3(rx_samp[0], rx_samp[1], rx_s2);
          endcase
        end
        if (rx_tick == 4'd15) begin
          rx_tick <= 4'd0;
          if (rx_bit < 4'd9) rx_bit <= rx_bit + 4'd1;
        end else rx_tick <= rx_tick + 4'd1;
      end
    end
  end

endmodule

`default_nettype wire
