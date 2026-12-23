// 4-state Icarus Verilog (-g2012) loopback & golden-monitor testbench.
// Results: PENDING CI (no iverilog on this Windows host).

`timescale 1ns/1ps

module tb_tdm8_i2s_framer;

  localparam int CLK_PER_BCLK = 4;
  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst_n;
  int   errors = 0;

  localparam int A_SLOTS = 2;
  logic                  a_bclk, a_fsync, a_sd_out, a_frame_tick;
  logic [A_SLOTS*24-1:0] a_tx_data, a_rx_data;
  logic                  a_tx_valid, a_tx_ready, a_rx_valid, a_rx_ready;
  logic [31:0]           a_underrun, a_overrun;

  tdm8_i2s_framer #(
    .MODE(0), .N_SLOTS(A_SLOTS), .SLOT_BITS(32), .AUDIO_BITS(24),
    .FSYNC_DELAY_BCLK(1), .CLK_PER_BCLK(CLK_PER_BCLK)
  ) dut_a (
    .clk(clk), .rst_n(rst_n),
    .bclk_out(a_bclk), .fsync_out(a_fsync),
    .sd_out(a_sd_out), .sd_in(a_sd_out),
    .frame_tick(a_frame_tick),
    .tx_data(a_tx_data), .tx_valid(a_tx_valid), .tx_ready(a_tx_ready),
    .rx_data(a_rx_data), .rx_valid(a_rx_valid), .rx_ready(a_rx_ready),
    .tx_underrun_cnt(a_underrun), .rx_overrun_cnt(a_overrun)
  );

  localparam int B_SLOTS = 8;
  logic                  b_bclk, b_fsync, b_sd_out, b_frame_tick;
  logic [B_SLOTS*24-1:0] b_tx_data, b_rx_data;
  logic                  b_tx_valid, b_tx_ready, b_rx_valid, b_rx_ready;
  logic [31:0]           b_underrun, b_overrun;

  tdm8_i2s_framer #(
    .MODE(1), .N_SLOTS(B_SLOTS), .SLOT_BITS(32), .AUDIO_BITS(24),
    .FSYNC_DELAY_BCLK(0), .CLK_PER_BCLK(CLK_PER_BCLK)
  ) dut_b (
    .clk(clk), .rst_n(rst_n),
    .bclk_out(b_bclk), .fsync_out(b_fsync),
    .sd_out(b_sd_out), .sd_in(b_sd_out),
    .frame_tick(b_frame_tick),
    .tx_data(b_tx_data), .tx_valid(b_tx_valid), .tx_ready(b_tx_ready),
    .rx_data(b_rx_data), .rx_valid(b_rx_valid), .rx_ready(b_rx_ready),
    .tx_underrun_cnt(b_underrun), .rx_overrun_cnt(b_overrun)
  );

  logic                  c_bclk, c_fsync, c_sd_out, c_frame_tick;
  logic [B_SLOTS*24-1:0] c_tx_data, c_rx_data;
  logic                  c_tx_valid, c_tx_ready, c_rx_valid, c_rx_ready;
  logic [31:0]           c_underrun, c_overrun;

  tdm8_i2s_framer #(
    .MODE(1), .N_SLOTS(B_SLOTS), .SLOT_BITS(32), .AUDIO_BITS(24),
    .FSYNC_DELAY_BCLK(1), .CLK_PER_BCLK(CLK_PER_BCLK)
  ) dut_c (
    .clk(clk), .rst_n(rst_n),
    .bclk_out(c_bclk), .fsync_out(c_fsync),
    .sd_out(c_sd_out), .sd_in(c_sd_out),
    .frame_tick(c_frame_tick),
    .tx_data(c_tx_data), .tx_valid(c_tx_valid), .tx_ready(c_tx_ready),
    .rx_data(c_rx_data), .rx_valid(c_rx_valid), .rx_ready(c_rx_ready),
    .tx_underrun_cnt(c_underrun), .rx_overrun_cnt(c_overrun)
  );

  logic [B_SLOTS*24-1:0] b_gold_sr;
  int                    b_sr_bit;

  always @(posedge b_bclk) begin
    if (!rst_n) begin
      b_sr_bit  <= 0;
      b_gold_sr <= '0;
    end else begin
      if (b_fsync) begin
        b_gold_sr[23] <= b_sd_out;
        b_sr_bit      <= 1;
      end else if (b_sr_bit > 0 && b_sr_bit < 256) begin
        if ((b_sr_bit % 32) >= 24) begin
          if (b_sd_out !== 1'b0) begin
            $display("ERROR [GOLD-PAD]: B non-zero pad bit at sr_bit=%0d val=%b", b_sr_bit, b_sd_out);
            errors = errors + 1;
          end
        end else begin
          b_gold_sr[(b_sr_bit / 32) * 24 + (23 - (b_sr_bit % 32))] <= b_sd_out;
        end
        b_sr_bit <= b_sr_bit + 1;
      end
    end
  end

  logic [A_SLOTS*24-1:0] a_vec [0:4];
  logic [B_SLOTS*24-1:0] b_vec [0:4];
  int s;

  task automatic run_lane_a();
    int kt, kr;
    begin
      fork
        begin
          for (kt = 0; kt < 5; kt = kt + 1) begin
            @(posedge clk);
            while (a_tx_ready !== 1'b1) @(posedge clk);
            a_tx_data  <= a_vec[kt];
            a_tx_valid <= 1'b1;
            @(posedge clk);
            a_tx_valid <= 1'b0;
          end
        end
        begin
          kr = 0;
          while (kr < 5) begin
            @(posedge clk);
            if (a_rx_valid === 1'b1 && a_rx_data !== '0) begin
              if (a_rx_data !== a_vec[kr]) begin
                $display("ERROR [A-I2S] k=%0d exp=%h got=%h", kr, a_vec[kr], a_rx_data);
                errors = errors + 1;
              end
              kr = kr + 1;
            end
          end
        end
      join
    end
  endtask

  task automatic run_lane_b();
    int kt, kr;
    begin
      fork
        begin
          for (kt = 0; kt < 5; kt = kt + 1) begin
            @(posedge clk);
            while (b_tx_ready !== 1'b1) @(posedge clk);
            b_tx_data  <= b_vec[kt];
            b_tx_valid <= 1'b1;
            @(posedge clk);
            b_tx_valid <= 1'b0;
          end
        end
        begin
          kr = 0;
          while (kr < 5) begin
            @(posedge clk);
            if (b_rx_valid === 1'b1 && b_rx_data !== '0) begin
              if (b_rx_data !== b_vec[kr]) begin
                $display("ERROR [B-TDM8] k=%0d exp=%h got=%h", kr, b_vec[kr], b_rx_data);
                errors = errors + 1;
              end
              kr = kr + 1;
            end
          end
        end
      join
    end
  endtask

  task automatic run_lane_c();
    int kt, kr;
    begin
      fork
        begin
          for (kt = 0; kt < 5; kt = kt + 1) begin
            @(posedge clk);
            while (c_tx_ready !== 1'b1) @(posedge clk);
            c_tx_data  <= b_vec[kt];
            c_tx_valid <= 1'b1;
            @(posedge clk);
            c_tx_valid <= 1'b0;
          end
        end
        begin
          kr = 0;
          while (kr < 5) begin
            @(posedge clk);
            if (c_rx_valid === 1'b1 && c_rx_data !== '0) begin
              if (c_rx_data !== b_vec[kr]) begin
                $display("ERROR [C-TDM8-D1] k=%0d exp=%h got=%h", kr, b_vec[kr], c_rx_data);
                errors = errors + 1;
              end
              kr = kr + 1;
            end
          end
        end
      join
    end
  endtask

  initial begin
    a_vec[0] = {24'h000001, 24'h800000};
    a_vec[1] = {24'h7FFFFF, 24'h400000};
    a_vec[2] = {24'h55AA33, 24'hAA55CC};
    a_vec[3] = {24'h123456, 24'hFEDCBA};
    a_vec[4] = {24'h000080, 24'h7F0000};

    for (s = 0; s < 8; s = s + 1) begin
      b_vec[0][s*24 +: 24] = (s == 0) ? 24'h800000 : (24'h000001 << s);
      b_vec[1][s*24 +: 24] = (s[0] == 1'b0) ? 24'h7FFFFF : 24'h800000;
      b_vec[2][s*24 +: 24] = 24'h13579B ^ (s * 24'h111111);
      b_vec[3][s*24 +: 24] = 24'hA5A5A5 + s;
      b_vec[4][s*24 +: 24] = ($urandom() & 24'h7FFFFE) | 24'h000001;
    end

    rst_n      = 1'b0;
    a_tx_valid = 1'b0; a_tx_data = '0; a_rx_ready = 1'b1;
    b_tx_valid = 1'b0; b_tx_data = '0; b_rx_ready = 1'b1;
    c_tx_valid = 1'b0; c_tx_data = '0; c_rx_ready = 1'b1;

    repeat (8) @(posedge clk);
    if (^a_bclk === 1'bx || ^a_fsync === 1'bx || ^a_sd_out === 1'bx ||
        ^b_bclk === 1'bx || ^b_fsync === 1'bx || ^b_sd_out === 1'bx ||
        ^c_bclk === 1'bx || ^c_fsync === 1'bx || ^c_sd_out === 1'bx) begin
      $display("ERROR [RESET]: X/Z detected");
      errors = errors + 1;
    end
    rst_n = 1'b1;

    repeat (B_SLOTS * 32 * CLK_PER_BCLK + 16) @(posedge clk);
    if (a_underrun == 0 || b_underrun == 0 || c_underrun == 0) begin
      $display("ERROR [UNDERRUN]: a=%0d b=%0d c=%0d", a_underrun, b_underrun, c_underrun);
      errors = errors + 1;
    end

    fork
      run_lane_a();
      run_lane_b();
      run_lane_c();
    join

    a_rx_ready = 1'b0;
    b_rx_ready = 1'b0;
    repeat (2 * B_SLOTS * 32 * CLK_PER_BCLK + 32) @(posedge clk);
    if (a_overrun == 0 || b_overrun == 0) begin
      $display("ERROR [OVERRUN]: a=%0d b=%0d", a_overrun, b_overrun);
      errors = errors + 1;
    end

    if (errors == 0)
      $display("TB_TDM8_I2S_FRAMER: PASS");
    else
      $display("TB_TDM8_I2S_FRAMER: FAIL (errors=%0d)", errors);
    $finish;
  end

  initial begin
    #50_000_000;
    $display("TB_TDM8_I2S_FRAMER: FAIL (timeout)");
    $finish;
  end

endmodule
