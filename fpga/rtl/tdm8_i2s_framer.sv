// TDM8 & I2S Serial Audio Framer (TLV320ADC5140 / PCM3168A / Pmod I2S2)
// Pure synthesizable SystemVerilog-2012, single clock domain `clk`.
// Uses synchronous bclk_rise_en / bclk_fall_en strobes (no ripple/gated clocks).
//
// TX bit-phase convention: after any bclk_fall_en, tx_*_cnt indexes the bit
// currently driven on sd_out (the wrap branch loads bit0 with cnt<-0; fsync
// already uses the post-increment count). The non-wrap branch therefore drives
// sd_out from the NEXT (post-increment) counters tx_nxt_*, NOT the pre-increment
// tx_eff_* decode. tx_eff_* remains the current-counter decode and is the formal
// pad-assertion observation point (tdm8_i2s_framer_formal.sv).
// RX samples on bclk_rise_en; rise processing is gated by started_once so the
// pre-first-fall rise is not counted (keeps RX in lockstep with TX for bit-exact
// loopback). See tb_tdm8_i2s_framer.sv (Icarus) + tdm8_i2s_framer.sby (formal).

`timescale 1ns/1ps

module tdm8_i2s_framer #(
  parameter int MODE             = 1,   // 0 = Standard I2S, 1 = TDM / LJ
  parameter int N_SLOTS          = (MODE == 0) ? 2 : 8,
  parameter int SLOT_BITS        = 32,
  parameter int AUDIO_BITS       = 24,
  parameter int FSYNC_DELAY_BCLK = (MODE == 0) ? 1 : 0, // 0 or 1 BCLK delay
  parameter int CLK_PER_BCLK     = 8,   // Even integer >= 2 (98.304M / 12.288M)
  parameter int CNT_W            = 32
) (
  input  logic                          clk,
  input  logic                          rst_n,

  // Serial audio interface
  output logic                          bclk_out,
  output logic                          fsync_out,
  output logic                          sd_out,
  input  logic                          sd_in,

  // 1-cycle frame start strobe (aligned to bclk_fall_en at frame wrap)
  output logic                          frame_tick,

  // Parallel TX interface (packed Q1.23, channel c at [24*c +: 24])
  input  logic [N_SLOTS*AUDIO_BITS-1:0] tx_data,
  input  logic                          tx_valid,
  output logic                          tx_ready,

  // Parallel RX interface (packed Q1.23, channel c at [24*c +: 24])
  output logic [N_SLOTS*AUDIO_BITS-1:0] rx_data,
  output logic                          rx_valid,
  input  logic                          rx_ready,

  // Diagnostics
  output logic [CNT_W-1:0]              tx_underrun_cnt,
  output logic [CNT_W-1:0]              rx_overrun_cnt
);

  localparam int FRAME_BCLK = N_SLOTS * SLOT_BITS;
  localparam int DIV_HALF   = CLK_PER_BCLK / 2;
  localparam int EFF_DELAY  = (MODE == 0) ? 1 : FSYNC_DELAY_BCLK;

  localparam int DIV_W  = (CLK_PER_BCLK > 1) ? $clog2(CLK_PER_BCLK) : 1;
  localparam int SLOT_W = (N_SLOTS > 1)    ? $clog2(N_SLOTS)    : 1;
  localparam int BIT_W  = (SLOT_BITS > 1)  ? $clog2(SLOT_BITS)  : 1;
  localparam int BCLK_W = (FRAME_BCLK > 1) ? $clog2(FRAME_BCLK) : 1;

  logic [DIV_W-1:0] div_cnt;
  logic             bclk_rise_en;
  logic             bclk_fall_en;

  assign bclk_rise_en = (32'(div_cnt) == DIV_HALF - 1);
  assign bclk_fall_en = (32'(div_cnt) == CLK_PER_BCLK - 1);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      div_cnt  <= '0;
      bclk_out <= 1'b0;
    end else if (32'(div_cnt) == CLK_PER_BCLK - 1) begin
      div_cnt  <= '0;
      bclk_out <= 1'b0;
    end else begin
      div_cnt <= div_cnt + 1'b1;
      if (32'(div_cnt) == DIV_HALF - 1) begin
        bclk_out <= 1'b1;
      end
    end
  end

  logic              started_once;
  logic [BCLK_W-1:0] tx_bclk_cnt;
  logic [SLOT_W-1:0] tx_slot_cnt;
  logic [BIT_W-1:0]  tx_bit_cnt;

  logic [BCLK_W-1:0] rx_bclk_cnt;
  logic [SLOT_W-1:0] rx_slot_cnt;
  logic [BIT_W-1:0]  rx_bit_cnt;

  // Current-counter effective bit/slot decode. This indexes the bit CURRENTLY
  // on sd_out (post the previous fall) and is the formal pad-assertion probe.
  logic [SLOT_W-1:0] tx_eff_slot;
  logic [BIT_W-1:0]  tx_eff_bit;
  logic              tx_eff_active;

  logic [SLOT_W-1:0] rx_eff_slot;
  logic [BIT_W-1:0]  rx_eff_bit;
  logic              rx_eff_active;

  always_comb begin
    if (EFF_DELAY == 0) begin
      tx_eff_slot   = tx_slot_cnt;
      tx_eff_bit    = tx_bit_cnt;
      tx_eff_active = 1'b1;
    end else begin
      if (tx_bclk_cnt == '0) begin
        tx_eff_slot   = '0;
        tx_eff_bit    = '0;
        tx_eff_active = 1'b0;
      end else if (tx_bit_cnt == '0) begin
        tx_eff_slot   = tx_slot_cnt - 1'b1;
        tx_eff_bit    = BIT_W'(SLOT_BITS - 1);
        tx_eff_active = 1'b1;
      end else begin
        tx_eff_slot   = tx_slot_cnt;
        tx_eff_bit    = tx_bit_cnt - 1'b1;
        tx_eff_active = 1'b1;
      end
    end

    if (EFF_DELAY == 0) begin
      rx_eff_slot   = rx_slot_cnt;
      rx_eff_bit    = rx_bit_cnt;
      rx_eff_active = 1'b1;
    end else begin
      if (rx_bclk_cnt == '0) begin
        rx_eff_slot   = '0;
        rx_eff_bit    = '0;
        rx_eff_active = 1'b0;
      end else if (rx_bit_cnt == '0) begin
        rx_eff_slot   = rx_slot_cnt - 1'b1;
        rx_eff_bit    = BIT_W'(SLOT_BITS - 1);
        rx_eff_active = 1'b1;
      end else begin
        rx_eff_slot   = rx_slot_cnt;
        rx_eff_bit    = rx_bit_cnt - 1'b1;
        rx_eff_active = 1'b1;
      end
    end
  end

  // Post-increment (NEXT) TX counters: the bit that the upcoming non-wrap fall
  // must drive so that, after the fall, tx_*_cnt indexes the wire bit (matching
  // the wrap branch and the fsync post-increment convention).
  logic [BCLK_W-1:0] tx_bclk_next;
  logic [SLOT_W-1:0] tx_slot_next;
  logic [BIT_W-1:0]  tx_bit_next;

  always_comb begin
    tx_bclk_next = tx_bclk_cnt + 1'b1;
    if (32'(tx_bit_cnt) == SLOT_BITS - 1) begin
      tx_bit_next  = '0;
      tx_slot_next = tx_slot_cnt + 1'b1;
    end else begin
      tx_bit_next  = tx_bit_cnt + 1'b1;
      tx_slot_next = tx_slot_cnt;
    end
  end

  // Effective bit/slot decode of the NEXT counters (TX drive source).
  logic [SLOT_W-1:0] tx_nxt_slot;
  logic [BIT_W-1:0]  tx_nxt_bit;
  logic              tx_nxt_active;

  always_comb begin
    if (EFF_DELAY == 0) begin
      tx_nxt_slot   = tx_slot_next;
      tx_nxt_bit    = tx_bit_next;
      tx_nxt_active = 1'b1;
    end else begin
      if (tx_bclk_next == '0) begin
        tx_nxt_slot   = '0;
        tx_nxt_bit    = '0;
        tx_nxt_active = 1'b0;
      end else if (tx_bit_next == '0) begin
        tx_nxt_slot   = tx_slot_next - 1'b1;
        tx_nxt_bit    = BIT_W'(SLOT_BITS - 1);
        tx_nxt_active = 1'b1;
      end else begin
        tx_nxt_slot   = tx_slot_next;
        tx_nxt_bit    = tx_bit_next - 1'b1;
        tx_nxt_active = 1'b1;
      end
    end
  end

  logic [N_SLOTS*AUDIO_BITS-1:0] tx_hold_buf;
  logic                          tx_hold_valid;
  logic [N_SLOTS*AUDIO_BITS-1:0] tx_shift_buf;
  logic [N_SLOTS*AUDIO_BITS-1:0] rx_frame_buf;

  logic [N_SLOTS*AUDIO_BITS-1:0] next_shift_frame;
  logic                          frame_wrap_fall;

  assign frame_wrap_fall = bclk_fall_en && (!started_once || (32'(tx_bclk_cnt) == FRAME_BCLK - 1));
  assign frame_tick      = frame_wrap_fall;
  assign tx_ready        = !tx_hold_valid;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      started_once    <= 1'b0;
      tx_bclk_cnt     <= '0;
      tx_slot_cnt     <= '0;
      tx_bit_cnt      <= '0;
      rx_bclk_cnt     <= '0;
      rx_slot_cnt     <= '0;
      rx_bit_cnt      <= '0;
      fsync_out       <= 1'b0;
      sd_out          <= 1'b0;
      tx_hold_buf     <= '0;
      tx_hold_valid   <= 1'b0;
      tx_shift_buf    <= '0;
      tx_underrun_cnt <= '0;
      rx_frame_buf    <= '0;
      rx_data         <= '0;
      rx_valid        <= 1'b0;
      rx_overrun_cnt  <= '0;
    end else begin
      if (rx_valid && rx_ready) begin
        rx_valid <= 1'b0;
      end

      if (tx_valid && tx_ready) begin
        tx_hold_buf   <= tx_data;
        tx_hold_valid <= 1'b1;
      end

      if (bclk_fall_en) begin
        started_once <= 1'b1;

        if (!started_once || (32'(tx_bclk_cnt) == FRAME_BCLK - 1)) begin
          if (tx_hold_valid) begin
            next_shift_frame = tx_hold_buf;
            tx_shift_buf    <= tx_hold_buf;
            if (!(tx_valid && tx_ready)) begin
              tx_hold_valid <= 1'b0;
            end
          end else if (tx_valid && tx_ready) begin
            next_shift_frame = tx_data;
            tx_shift_buf    <= tx_data;
            tx_hold_valid   <= 1'b0;
          end else begin
            next_shift_frame = '0;
            tx_shift_buf    <= '0;
            tx_underrun_cnt <= tx_underrun_cnt + 1'b1;
          end

          tx_bclk_cnt <= '0;
          tx_slot_cnt <= '0;
          tx_bit_cnt  <= '0;

          fsync_out <= (MODE == 0) ? 1'b0 : 1'b1;

          if (EFF_DELAY == 0) begin
            sd_out <= next_shift_frame[AUDIO_BITS - 1];
          end else begin
            sd_out <= 1'b0;
          end
        end else begin
          // FIX (TX MSB off-by-one): advance to the NEXT counters and drive the
          // bit they index, so the wrap fall's bit0 is not re-emitted here.
          tx_bit_cnt  <= tx_bit_next;
          tx_slot_cnt <= tx_slot_next;
          tx_bclk_cnt <= tx_bclk_next;

          if (MODE == 0) begin
            fsync_out <= (32'(tx_bclk_next) >= (FRAME_BCLK / 2)) ? 1'b1 : 1'b0;
          end else begin
            fsync_out <= 1'b0;
          end

          if (tx_nxt_active && (32'(tx_nxt_bit) < AUDIO_BITS)) begin
            sd_out <= tx_shift_buf[tx_nxt_slot * AUDIO_BITS + (AUDIO_BITS - 1 - 32'(tx_nxt_bit))];
          end else begin
            sd_out <= 1'b0;
          end
        end
      end

      // FIX (RX start phase): ignore the rise before the first TX fall so RX
      // counters stay in lockstep with TX (bit-exact loopback). Steady-state
      // behaviour is unchanged; no assertion is relaxed.
      if (bclk_rise_en && started_once) begin
        if (rx_eff_active && (32'(rx_eff_bit) < AUDIO_BITS)) begin
          rx_frame_buf[rx_eff_slot * AUDIO_BITS + (AUDIO_BITS - 1 - 32'(rx_eff_bit))] <= sd_in;
        end

        if (32'(rx_bclk_cnt) == FRAME_BCLK - 1) begin
          if (rx_valid && !rx_ready) begin
            rx_overrun_cnt <= rx_overrun_cnt + 1'b1;
          end else begin
            rx_data  <= rx_frame_buf;
            rx_valid <= 1'b1;
          end
          rx_bclk_cnt <= '0;
          rx_slot_cnt <= '0;
          rx_bit_cnt  <= '0;
        end else begin
          if (32'(rx_bit_cnt) == SLOT_BITS - 1) begin
            rx_bit_cnt  <= '0;
            rx_slot_cnt <= rx_slot_cnt + 1'b1;
          end else begin
            rx_bit_cnt <= rx_bit_cnt + 1'b1;
          end
          rx_bclk_cnt <= rx_bclk_cnt + 1'b1;
        end
      end
    end
  end

`ifdef FORMAL
  `include "tdm8_i2s_framer_formal.sv"
`endif

endmodule
