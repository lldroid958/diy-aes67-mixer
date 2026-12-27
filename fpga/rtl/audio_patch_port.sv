// One transport in the local audio clock domain. RX consumes each frame
// once. TX never changes a stalled payload or blocks another transport.
`default_nettype none
module audio_patch_port #(
    parameter integer N = 2,
    parameter integer SOURCES = 2
) (
    input wire clk, rst,
    input wire [24*N-1:0] rx_data,
    input wire rx_valid, take,
    output wire [24*N-1:0] samples,
    input wire [24*SOURCES-1:0] mix,
    input wire [8*N-1:0] select_out,
    input wire send, tx_ready,
    output logic [24*N-1:0] tx_data,
    output logic tx_valid,
    output logic rx_overrun, tx_overrun
);
  logic [24*N-1:0] pending;
  logic full;
  assign samples = full ? pending : (rx_valid ? rx_data : '0);
  always_ff @(posedge clk) begin
    if (rst) begin
      full <= 0;
      pending <= '0;
      rx_overrun <= 0;
      tx_overrun <= 0;
      tx_data <= '0;
      tx_valid <= 0;
    end else begin
      if (take) full <= 0;
      if (rx_valid && (!take || full)) begin
        if (full && !take) rx_overrun <= 1;
        pending <= rx_data;
        full <= 1;
      end
      if (tx_ready) tx_valid <= 0;
      if (send) begin
        if (tx_valid && !tx_ready) tx_overrun <= 1;
        else begin
          tx_valid <= 1;
          for (int i = 0; i < N; i++) begin
            tx_data[i*24 +: 24] <= (select_out[i*8 +: 8] < SOURCES)
                ? mix[select_out[i*8 +: 8]*24 +: 24] : 24'd0;
          end
        end
      end
    end
  end
endmodule
`default_nettype wire
