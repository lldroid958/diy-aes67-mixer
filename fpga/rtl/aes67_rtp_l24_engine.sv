// -----------------------------------------------------------------------------
// aes67_rtp_l24_engine -- AES67 RTP/L24 packetizer, depacketizer & jitter buffer
//
// Slice 1 of the FPGA AES67 data-plane (ECO-001, GAP-01/GAP-03).
// Pure synthesizable SystemVerilog-2012, single clock domain `clk`, synchronous
// active-high `rst`. No vendor primitives, no initial blocks, no #delays,
// no `return` in functions (Yosys-safe), no `automatic` in unnamed for loops.
//
// Wire format (RFC 3550 + RFC 3190 L24, mirror of tools/aes67_rtp_codec.py and
// firmware/ch32h417/aes67_rtp_l24.h):
//   byte 0     V=2 | P=0 | X=0 | CC=0 -> 8'h80
//   byte 1     M[7] | PT[6:0]
//   byte 2..3  sequence number u16 (big-endian)
//   byte 4..7  timestamp u32 (big-endian, sample counter)
//   byte 8..11 SSRC u32 (big-endian)
//   byte 12..  SPP * N_CH * 3 bytes: 24-bit signed two's-complement, big-endian,
//              channel-interleaved per sample frame (s=0..SPP-1, c=0..N_CH-1).
//
// L24 clamp convention (PR #36):
//   TX clamps -8388608 (24'h800000) to -8388607 (24'h800001).
//   RX decodes full 24-bit two's-complement range including 24'h800000.
//
// Jitter buffer:
//   O(1) bank-swapped timestamp-indexed ring of JB_SLOTS logical slots backed
//   by JB_SLOTS + 1 physical packet banks (zero-copy RX staging swap).
//   Zero dividers: timestamp slot match compares ts_diff against k*SPP.
//
// Note: cfg_rx_flush performs a 1-cycle soft flush of RX lock, priming,
// parser state, and jitter buffer occupancy while keeping status counters.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module aes67_rtp_l24_engine #(
  parameter int unsigned N_CH     = 8,   // 1..8 channels (default TDM8)
  parameter int unsigned SPP      = 48,  // samples per packet (48 = 1 ms @ 48 kHz)
  parameter int unsigned JB_SLOTS = 8,   // power of 2 >= 2
  parameter int unsigned CNT_W    = 16   // saturating counter width >= 4
) (
  input  wire logic                                 clk,
  input  wire logic                                 rst,

  // Configuration
  input  wire logic [6:0]                           cfg_payload_type,
  input  wire logic [31:0]                          cfg_tx_ssrc,
  input  wire logic [15:0]                          cfg_tx_init_seq,
  input  wire logic [31:0]                          cfg_tx_init_ts,
  input  wire logic                                 cfg_tx_en,
  input  wire logic                                 cfg_tx_marker,
  input  wire logic                                 cfg_rx_en,
  input  wire logic                                 cfg_rx_flush,
  input  wire logic [$clog2(JB_SLOTS+1)-1:0]        cfg_jb_depth_pkts,

  // TX Audio input (TDM/crossbar side, Q1.23, ch c at c*24 +: 24)
  input  wire logic                                 tx_audio_valid,
  output      logic                                 tx_audio_ready,
  input  wire logic [N_CH*24-1:0]                   tx_audio_data,

  // TX Network output (8-bit AXI-Stream, UDP payload boundary)
  output      logic [7:0]                           tx_axis_tdata,
  output      logic                                 tx_axis_tvalid,
  input  wire logic                                 tx_axis_tready,
  output      logic                                 tx_axis_tlast,

  // RX Network input (8-bit AXI-Stream, UDP payload boundary)
  input  wire logic [7:0]                           rx_axis_tdata,
  input  wire logic                                 rx_axis_tvalid,
  output      logic                                 rx_axis_tready,
  input  wire logic                                 rx_axis_tlast,
  input  wire logic                                 rx_axis_tuser,

  // RX Audio playout output (sample-rate strobe side)
  input  wire logic                                 rx_playout_tick,
  output      logic                                 rx_audio_valid,
  output      logic [N_CH*24-1:0]                   rx_audio_data,
  output      logic                                 rx_audio_underrun,

  // Status & telemetry
  output      logic                                 rx_ssrc_locked,
  output      logic [31:0]                          rx_locked_ssrc,
  output      logic                                 rx_primed,
  output      logic [31:0]                          rx_playout_ts,
  output      logic [$clog2(JB_SLOTS+1)-1:0]        rx_fill_pkts,
  output      logic [CNT_W-1:0]                     tx_pkt_cnt,
  output      logic [CNT_W-1:0]                     rx_pkt_cnt,
  output      logic [CNT_W-1:0]                     rx_malformed_cnt,
  output      logic [CNT_W-1:0]                     rx_late_cnt,
  output      logic [CNT_W-1:0]                     rx_overrun_cnt,
  output      logic [CNT_W-1:0]                     rx_dup_cnt,
  output      logic [CNT_W-1:0]                     rx_underrun_cnt,
  output      logic [CNT_W-1:0]                     rx_seq_gap_cnt
);

  localparam int unsigned HDR_BYTES   = 12;
  localparam int unsigned PAY_BYTES   = SPP * N_CH * 3;
  localparam int unsigned PKT_BYTES   = HDR_BYTES + PAY_BYTES;
  localparam int unsigned FRAME_BITS  = N_CH * 24;
  localparam int unsigned NUM_BANKS   = JB_SLOTS + 1;
  localparam int unsigned SAMP_W      = (SPP > 1) ? $clog2(SPP) : 1;
  localparam int unsigned CH_W        = (N_CH > 1) ? $clog2(N_CH) : 1;
  localparam int unsigned BYTE_W      = $clog2(PKT_BYTES + 1);
  localparam int unsigned SLOT_W      = (JB_SLOTS > 1) ? $clog2(JB_SLOTS) : 1;
  localparam int unsigned BANK_W      = $clog2(NUM_BANKS);
  localparam int unsigned FILL_W      = $clog2(JB_SLOTS + 1);

  localparam logic [CNT_W-1:0] CNT_MAX = {CNT_W{1'b1}};
  localparam logic [BYTE_W-1:0] PKT_BYTES_M1 = BYTE_W'(PKT_BYTES - 1);
  localparam logic [BYTE_W-1:0] PKT_BYTES_VAL = BYTE_W'(PKT_BYTES);
  localparam logic [SAMP_W-1:0] SPP_M1 = SAMP_W'(SPP - 1);
  localparam logic [CH_W-1:0]   NCH_M1 = CH_W'(N_CH - 1);
  localparam logic [FILL_W-1:0] JB_SLOTS_FILL = FILL_W'(JB_SLOTS);

  // Elaboration-time parameter guard
  generate
    if ((N_CH < 1) || (N_CH > 8) || (SPP < 1) || (JB_SLOTS < 2) ||
        ((JB_SLOTS & (JB_SLOTS - 1)) != 0) || (CNT_W < 4)) begin : g_bad_params
      aes67_rtp_l24_engine_invalid_parameters u_bad_params();
    end
  endgenerate

  // Helper: saturating increment by 1 (no `return`, Yosys-safe)
  function automatic logic [CNT_W-1:0] sat_inc(input logic [CNT_W-1:0] v);
    begin
      sat_inc = (v == CNT_MAX) ? CNT_MAX : (v + CNT_W'(1));
    end
  endfunction

  // Helper: saturating add of 16-bit unsigned delta to CNT_W-bit counter
  function automatic logic [CNT_W-1:0] sat_add_u16(
    input logic [CNT_W-1:0] v,
    input logic [15:0]      delta
  );
    logic [16:0] sum17;
    begin
      if (CNT_W >= 16) begin
        sum17 = {1'b0, 16'(v)} + {1'b0, delta};
        if (CNT_W == 16) begin
          sat_add_u16 = sum17[16] ? CNT_MAX : CNT_W'(sum17[15:0]);
        end else begin
          if ((CNT_W'(v) + CNT_W'(delta)) < v) begin
            sat_add_u16 = CNT_MAX;
          end else begin
            sat_add_u16 = v + CNT_W'(delta);
          end
        end
      end else begin
        if (delta >= 16'(CNT_MAX)) begin
          sat_add_u16 = CNT_MAX;
        end else begin
          sum17 = {1'b0, 16'(v)} + {1'b0, delta};
          if (sum17 >= 17'(CNT_MAX)) begin
            sat_add_u16 = CNT_MAX;
          end else begin
            sat_add_u16 = CNT_W'(sum17);
          end
        end
      end
    end
  endfunction

  // Helper: PR #36 symmetric L24 pack clamp (-8388608 -> -8388607)
  function automatic logic [23:0] clamp_l24(input logic [23:0] s);
    begin
      clamp_l24 = (s == 24'h800000) ? 24'h800001 : s;
    end
  endfunction

  // =========================================================================
  // TX Packetizer (2-bank ping-pong)
  // =========================================================================
  logic [FRAME_BITS-1:0] tx_buf_0 [0:SPP-1];
  logic [FRAME_BITS-1:0] tx_buf_1 [0:SPP-1];
  logic [1:0]            tx_bank_full;
  logic [1:0]            tx_bank_marker;
  logic [6:0]            tx_bank_pt [0:1];
  logic [31:0]           tx_bank_ssrc [0:1];
  logic                  tx_wr_bank;
  logic                  tx_rd_bank;
  logic [SAMP_W-1:0]     tx_wr_samp;

  logic                  tx_seq_loaded;
  logic [15:0]           tx_seq;
  logic [31:0]           tx_ts;

  logic [BYTE_W-1:0]     tx_byte_idx;
  logic [SAMP_W-1:0]     tx_rd_samp;
  logic [CH_W-1:0]       tx_rd_ch;
  logic [1:0]            tx_rd_b;

  logic [FRAME_BITS-1:0] tx_audio_clamped;
  integer                tc;
  always @* begin
    tx_audio_clamped = '0;
    for (tc = 0; tc < int'(N_CH); tc = tc + 1) begin
      tx_audio_clamped[tc*24 +: 24] = clamp_l24(tx_audio_data[tc*24 +: 24]);
    end
  end

  logic tx_in_fire;
  logic tx_axis_fire;
  logic tx_pkt_done;

  assign tx_audio_ready = cfg_tx_en && !tx_bank_full[tx_wr_bank];
  assign tx_in_fire     = tx_audio_valid && tx_audio_ready;

  assign tx_axis_tvalid = tx_bank_full[tx_rd_bank];
  assign tx_axis_tlast  = tx_axis_tvalid && (tx_byte_idx == PKT_BYTES_M1);
  assign tx_axis_fire   = tx_axis_tvalid && tx_axis_tready;
  assign tx_pkt_done    = tx_axis_fire && (tx_byte_idx == PKT_BYTES_M1);

  // Selected TX read frame & channel byte
  logic [FRAME_BITS-1:0] tx_rd_frame;
  logic [23:0]           tx_rd_sample;
  logic [7:0]            tx_pay_byte;
  logic [6:0]            tx_cur_pt;
  logic                  tx_cur_marker;
  logic [31:0]           tx_cur_ssrc;

  assign tx_cur_pt     = tx_bank_pt[tx_rd_bank];
  assign tx_cur_marker = tx_bank_marker[tx_rd_bank];
  assign tx_cur_ssrc   = tx_bank_ssrc[tx_rd_bank];
  assign tx_rd_frame   = tx_rd_bank ? tx_buf_1[tx_rd_samp] : tx_buf_0[tx_rd_samp];

  integer rc;
  always @* begin
    tx_rd_sample = 24'd0;
    for (rc = 0; rc < int'(N_CH); rc = rc + 1) begin
      if (tx_rd_ch == CH_W'(rc)) begin
        tx_rd_sample = tx_rd_frame[rc*24 +: 24];
      end
    end
    case (tx_rd_b)
      2'd0:    tx_pay_byte = tx_rd_sample[23:16];
      2'd1:    tx_pay_byte = tx_rd_sample[15:8];
      default: tx_pay_byte = tx_rd_sample[7:0];
    endcase
  end

  always @* begin
    case (tx_byte_idx)
      BYTE_W'(0):  tx_axis_tdata = 8'h80;
      BYTE_W'(1):  tx_axis_tdata = {tx_cur_marker, tx_cur_pt};
      BYTE_W'(2):  tx_axis_tdata = tx_seq[15:8];
      BYTE_W'(3):  tx_axis_tdata = tx_seq[7:0];
      BYTE_W'(4):  tx_axis_tdata = tx_ts[31:24];
      BYTE_W'(5):  tx_axis_tdata = tx_ts[23:16];
      BYTE_W'(6):  tx_axis_tdata = tx_ts[15:8];
      BYTE_W'(7):  tx_axis_tdata = tx_ts[7:0];
      BYTE_W'(8):  tx_axis_tdata = tx_cur_ssrc[31:24];
      BYTE_W'(9):  tx_axis_tdata = tx_cur_ssrc[23:16];
      BYTE_W'(10): tx_axis_tdata = tx_cur_ssrc[15:8];
      BYTE_W'(11): tx_axis_tdata = tx_cur_ssrc[7:0];
      default:     tx_axis_tdata = tx_pay_byte;
    endcase
  end

  integer ts_i;
  always @(posedge clk) begin
    if (rst) begin
      tx_bank_full    <= 2'b00;
      tx_bank_marker  <= 2'b00;
      tx_bank_pt[0]   <= 7'd0;
      tx_bank_pt[1]   <= 7'd0;
      tx_bank_ssrc[0] <= 32'd0;
      tx_bank_ssrc[1] <= 32'd0;
      tx_wr_bank      <= 1'b0;
      tx_rd_bank      <= 1'b0;
      tx_wr_samp      <= '0;
      tx_seq_loaded   <= 1'b0;
      tx_seq          <= 16'd0;
      tx_ts           <= 32'd0;
      tx_byte_idx     <= '0;
      tx_rd_samp      <= '0;
      tx_rd_ch        <= '0;
      tx_rd_b         <= 2'd0;
      tx_pkt_cnt      <= '0;
      for (ts_i = 0; ts_i < int'(SPP); ts_i = ts_i + 1) begin
        tx_buf_0[ts_i] <= '0;
        tx_buf_1[ts_i] <= '0;
      end
    end else begin
      // Keep init seq/ts loaded while idle and disabled (or before first accept)
      if (!cfg_tx_en && (tx_bank_full == 2'b00)) begin
        tx_seq_loaded <= 1'b0;
        tx_seq        <= cfg_tx_init_seq;
        tx_ts         <= cfg_tx_init_ts;
      end else if (!tx_seq_loaded && (tx_bank_full == 2'b00)) begin
        tx_seq <= cfg_tx_init_seq;
        tx_ts  <= cfg_tx_init_ts;
      end

      // TX audio write side
      if (tx_in_fire) begin
        tx_seq_loaded <= 1'b1;
        if (!tx_wr_bank) begin
          tx_buf_0[tx_wr_samp] <= tx_audio_clamped;
        end else begin
          tx_buf_1[tx_wr_samp] <= tx_audio_clamped;
        end
        if (tx_wr_samp == '0) begin
          tx_bank_marker[tx_wr_bank] <= cfg_tx_marker;
        end
        if (tx_wr_samp == SPP_M1) begin
          tx_bank_full[tx_wr_bank] <= 1'b1;
          tx_bank_pt[tx_wr_bank]   <= cfg_payload_type;
          tx_bank_ssrc[tx_wr_bank] <= cfg_tx_ssrc;
          tx_wr_bank               <= ~tx_wr_bank;
          tx_wr_samp               <= '0;
        end else begin
          tx_wr_samp <= tx_wr_samp + SAMP_W'(1);
        end
      end

      // TX AXI-Stream read side
      if (tx_axis_fire) begin
        if (tx_pkt_done) begin
          tx_bank_full[tx_rd_bank] <= 1'b0;
          tx_rd_bank               <= ~tx_rd_bank;
          tx_byte_idx              <= '0;
          tx_rd_samp               <= '0;
          tx_rd_ch                 <= '0;
          tx_rd_b                  <= 2'd0;
          tx_seq                   <= tx_seq + 16'd1;
          tx_ts                    <= tx_ts + 32'(SPP);
          tx_pkt_cnt               <= sat_inc(tx_pkt_cnt);
        end else begin
          tx_byte_idx <= tx_byte_idx + BYTE_W'(1);
          if (tx_byte_idx >= BYTE_W'(HDR_BYTES)) begin
            if (tx_rd_b == 2'd2) begin
              tx_rd_b <= 2'd0;
              if (tx_rd_ch == NCH_M1) begin
                tx_rd_ch   <= '0;
                tx_rd_samp <= tx_rd_samp + SAMP_W'(1);
              end else begin
                tx_rd_ch <= tx_rd_ch + CH_W'(1);
              end
            end else begin
              tx_rd_b <= tx_rd_b + 2'd1;
            end
          end
        end
      end
    end
  end

  // =========================================================================
  // RX Depacketizer + O(1) Bank-Swapped Timestamp-Indexed Jitter Buffer
  // =========================================================================
  logic [FRAME_BITS-1:0] jb_mem [0:NUM_BANKS-1][0:SPP-1];
  logic [BANK_W-1:0]     slot_bank [0:JB_SLOTS-1];
  logic [JB_SLOTS-1:0]   slot_valid;
  logic [BANK_W-1:0]     rx_wr_bank;

  logic [SLOT_W-1:0]     playout_slot;
  logic [SAMP_W-1:0]     playout_samp;

  logic                  rx_seq_init;
  logic [15:0]           rx_max_seq;

  // RX packet parser state
  logic [BYTE_W-1:0]     rx_byte_idx;
  logic                  rx_err_seen;
  logic [7:0]            rx_hdr_b0;
  logic [6:0]            rx_hdr_pt;
  logic [15:0]           rx_hdr_seq;
  logic [31:0]           rx_hdr_ts;
  logic [31:0]           rx_hdr_ssrc;

  logic [SAMP_W-1:0]     rx_wr_samp;
  logic [CH_W-1:0]       rx_wr_ch;
  logic [1:0]            rx_wr_b;
  logic [7:0]            rx_byte_hi;
  logic [7:0]            rx_byte_mid;
  logic [FRAME_BITS-1:0] rx_samp_buf;

  assign rx_axis_tready = cfg_rx_en;

  logic rx_fire;
  assign rx_fire = rx_axis_tvalid && rx_axis_tready;

  // Effective clamped priming depth [1, JB_SLOTS]
  logic [FILL_W-1:0] eff_depth;
  always @* begin
    if (cfg_jb_depth_pkts == '0) begin
      eff_depth = FILL_W'(1);
    end else if (cfg_jb_depth_pkts > JB_SLOTS_FILL) begin
      eff_depth = JB_SLOTS_FILL;
    end else begin
      eff_depth = cfg_jb_depth_pkts;
    end
  end

  // Combinational final-byte header/payload evaluation (uses post-current-byte values)
  logic [BYTE_W-1:0] rx_total_bytes;
  logic              rx_err_final;
  logic              rx_hdr_ok;
  logic              rx_ssrc_ok;
  logic              rx_pkt_valid;

  assign rx_total_bytes = (rx_byte_idx == PKT_BYTES_VAL) ? PKT_BYTES_VAL : (rx_byte_idx + BYTE_W'(1));
  assign rx_err_final   = rx_err_seen || rx_axis_tuser || (rx_byte_idx == PKT_BYTES_VAL);
  assign rx_hdr_ok      = (rx_total_bytes == PKT_BYTES_VAL) &&
                          (rx_hdr_b0 == 8'h80) &&
                          (rx_hdr_pt == cfg_payload_type);
  assign rx_ssrc_ok     = (!rx_ssrc_locked) || (rx_hdr_ssrc == rx_locked_ssrc);
  assign rx_pkt_valid   = rx_fire && rx_axis_tlast && !rx_err_final && rx_hdr_ok && rx_ssrc_ok;

  // Wrap-safe timestamp classification (zero dividers)
  logic [31:0]       ts_diff;
  logic              ts_is_late;
  logic              ts_is_overrun;
  logic              ts_slot_match;
  logic [SLOT_W-1:0] ts_slot_k;
  logic [SLOT_W-1:0] target_slot;

  assign ts_diff       = rx_hdr_ts - rx_playout_ts;
  assign ts_is_late    = ts_diff[31];
  assign ts_is_overrun = (!ts_diff[31]) && (ts_diff >= 32'(JB_SLOTS * SPP));

  integer mk;
  always @* begin
    ts_slot_match = 1'b0;
    ts_slot_k     = '0;
    for (mk = 0; mk < int'(JB_SLOTS); mk = mk + 1) begin
      if (ts_diff == 32'(mk * int'(SPP))) begin
        ts_slot_match = 1'b1;
        ts_slot_k     = SLOT_W'(mk);
      end
    end
  end

  assign target_slot = playout_slot + ts_slot_k;

  // Playout retire event on current cycle
  logic retire_this;
  logic retire_had_data;
  assign retire_this     = rx_primed && rx_playout_tick && (playout_samp == SPP_M1);
  assign retire_had_data = retire_this && slot_valid[playout_slot];

  // Sequence-gap calculation (wrap-safe 16-bit)
  logic [15:0] seq_diff;
  logic        seq_advances;
  logic [15:0] seq_gap_add;
  assign seq_diff     = rx_hdr_seq - rx_max_seq;
  assign seq_advances = rx_seq_init && (seq_diff != 16'd0) && (!seq_diff[15]);
  assign seq_gap_add  = seq_advances ? (seq_diff - 16'd1) : 16'd0;

  // Combinational RX packet disposition on tlast
  logic rx_eop;
  logic rx_do_malformed;
  logic rx_do_lock;
  logic rx_do_late;
  logic rx_do_overrun;
  logic rx_do_dup;
  logic rx_do_commit;

  assign rx_eop = rx_fire && rx_axis_tlast;

  always @* begin
    rx_do_malformed = 1'b0;
    rx_do_lock      = 1'b0;
    rx_do_late      = 1'b0;
    rx_do_overrun   = 1'b0;
    rx_do_dup       = 1'b0;
    rx_do_commit    = 1'b0;

    if (rx_eop) begin
      if (!rx_pkt_valid) begin
        rx_do_malformed = 1'b1;
      end else if (!rx_ssrc_locked) begin
        rx_do_lock = 1'b1;
      end else if (ts_is_late) begin
        rx_do_late = 1'b1;
      end else if (ts_is_overrun) begin
        rx_do_overrun = 1'b1;
      end else if (!ts_slot_match) begin
        rx_do_malformed = 1'b1;
      end else if (retire_this && (target_slot == playout_slot)) begin
        // Playout advances past old playout_ts on this very edge:
        // avoid aliasing into the future slot JB_SLOTS packets ahead.
        if (slot_valid[playout_slot]) begin
          rx_do_dup = 1'b1;
        end else begin
          rx_do_late = 1'b1;
        end
      end else if (slot_valid[target_slot]) begin
        rx_do_dup = 1'b1;
      end else begin
        rx_do_commit = 1'b1;
      end
    end
  end

  // Next-sample frame vector when the final byte of a sample arrives
  logic [FRAME_BITS-1:0] rx_samp_next;
  integer wc;
  always @* begin
    rx_samp_next = rx_samp_buf;
    for (wc = 0; wc < int'(N_CH); wc = wc + 1) begin
      if (rx_wr_ch == CH_W'(wc)) begin
        rx_samp_next[wc*24 +: 24] = {rx_byte_hi, rx_byte_mid, rx_axis_tdata};
      end
    end
  end

  // Fill count update (atomic across simultaneous commit and retire)
  logic [FILL_W-1:0] next_fill_locked;
  always @* begin
    next_fill_locked = rx_fill_pkts;
    if (rx_do_commit && !retire_had_data) begin
      next_fill_locked = rx_fill_pkts + FILL_W'(1);
    end else if (!rx_do_commit && retire_had_data) begin
      next_fill_locked = rx_fill_pkts - FILL_W'(1);
    end
  end

  integer ri, rj;
  always @(posedge clk) begin
    if (rst) begin
      rx_ssrc_locked    <= 1'b0;
      rx_locked_ssrc    <= 32'd0;
      rx_primed         <= 1'b0;
      rx_playout_ts     <= 32'd0;
      rx_fill_pkts      <= '0;
      slot_valid        <= '0;
      rx_wr_bank        <= BANK_W'(JB_SLOTS);
      playout_slot      <= '0;
      playout_samp      <= '0;
      rx_seq_init       <= 1'b0;
      rx_max_seq        <= 16'd0;

      rx_byte_idx       <= '0;
      rx_err_seen       <= 1'b0;
      rx_hdr_b0         <= 8'd0;
      rx_hdr_pt         <= 7'd0;
      rx_hdr_seq        <= 16'd0;
      rx_hdr_ts         <= 32'd0;
      rx_hdr_ssrc       <= 32'd0;
      rx_wr_samp        <= '0;
      rx_wr_ch          <= '0;
      rx_wr_b           <= 2'd0;
      rx_byte_hi        <= 8'd0;
      rx_byte_mid       <= 8'd0;
      rx_samp_buf       <= '0;

      rx_audio_valid    <= 1'b0;
      rx_audio_data     <= '0;
      rx_audio_underrun <= 1'b0;

      rx_pkt_cnt        <= '0;
      rx_malformed_cnt  <= '0;
      rx_late_cnt       <= '0;
      rx_overrun_cnt    <= '0;
      rx_dup_cnt        <= '0;
      rx_underrun_cnt   <= '0;
      rx_seq_gap_cnt    <= '0;

      for (ri = 0; ri < int'(JB_SLOTS); ri = ri + 1) begin
        slot_bank[ri] <= BANK_W'(ri);
      end
      for (ri = 0; ri < int'(NUM_BANKS); ri = ri + 1) begin
        for (rj = 0; rj < int'(SPP); rj = rj + 1) begin
          jb_mem[ri][rj] <= '0;
        end
      end
    end else if (cfg_rx_flush) begin
      // Soft flush: reset RX lock, priming, parser, and jitter buffer state
      rx_ssrc_locked    <= 1'b0;
      rx_locked_ssrc    <= 32'd0;
      rx_primed         <= 1'b0;
      rx_playout_ts     <= 32'd0;
      rx_fill_pkts      <= '0;
      slot_valid        <= '0;
      rx_wr_bank        <= BANK_W'(JB_SLOTS);
      playout_slot      <= '0;
      playout_samp      <= '0;
      rx_seq_init       <= 1'b0;
      rx_max_seq        <= 16'd0;

      rx_byte_idx       <= '0;
      rx_err_seen       <= 1'b0;
      rx_hdr_b0         <= 8'd0;
      rx_hdr_pt         <= 7'd0;
      rx_hdr_seq        <= 16'd0;
      rx_hdr_ts         <= 32'd0;
      rx_hdr_ssrc       <= 32'd0;
      rx_wr_samp        <= '0;
      rx_wr_ch          <= '0;
      rx_wr_b           <= 2'd0;
      rx_byte_hi        <= 8'd0;
      rx_byte_mid       <= 8'd0;
      rx_samp_buf       <= '0;

      rx_audio_valid    <= 1'b0;
      rx_audio_data     <= '0;
      rx_audio_underrun <= 1'b0;

      for (ri = 0; ri < int'(JB_SLOTS); ri = ri + 1) begin
        slot_bank[ri] <= BANK_W'(ri);
      end
    end else begin
      // Default single-cycle audio strobes
      rx_audio_valid    <= 1'b0;
      rx_audio_underrun <= 1'b0;

      // -----------------------------------------------------------------
      // RX byte stream ingestion
      // -----------------------------------------------------------------
      if (rx_fire) begin
        if (rx_axis_tuser || (rx_byte_idx == PKT_BYTES_VAL)) begin
          rx_err_seen <= 1'b1;
        end

        case (rx_byte_idx)
          BYTE_W'(0):  rx_hdr_b0          <= rx_axis_tdata;
          BYTE_W'(1):  rx_hdr_pt          <= rx_axis_tdata[6:0];
          BYTE_W'(2):  rx_hdr_seq[15:8]   <= rx_axis_tdata;
          BYTE_W'(3):  rx_hdr_seq[7:0]    <= rx_axis_tdata;
          BYTE_W'(4):  rx_hdr_ts[31:24]   <= rx_axis_tdata;
          BYTE_W'(5):  rx_hdr_ts[23:16]   <= rx_axis_tdata;
          BYTE_W'(6):  rx_hdr_ts[15:8]    <= rx_axis_tdata;
          BYTE_W'(7):  rx_hdr_ts[7:0]     <= rx_axis_tdata;
          BYTE_W'(8):  rx_hdr_ssrc[31:24] <= rx_axis_tdata;
          BYTE_W'(9):  rx_hdr_ssrc[23:16] <= rx_axis_tdata;
          BYTE_W'(10): rx_hdr_ssrc[15:8]  <= rx_axis_tdata;
          BYTE_W'(11): rx_hdr_ssrc[7:0]   <= rx_axis_tdata;
          default: begin
            if (rx_byte_idx < PKT_BYTES_VAL) begin
              if (rx_wr_b == 2'd0) begin
                rx_byte_hi <= rx_axis_tdata;
                rx_wr_b    <= 2'd1;
              end else if (rx_wr_b == 2'd1) begin
                rx_byte_mid <= rx_axis_tdata;
                rx_wr_b     <= 2'd2;
              end else begin
                rx_wr_b     <= 2'd0;
                rx_samp_buf <= rx_samp_next;
                if (rx_wr_ch == NCH_M1) begin
                  rx_wr_ch                        <= '0;
                  jb_mem[rx_wr_bank][rx_wr_samp]  <= rx_samp_next;
                  if (rx_wr_samp != SPP_M1) begin
                    rx_wr_samp <= rx_wr_samp + SAMP_W'(1);
                  end
                end else begin
                  rx_wr_ch <= rx_wr_ch + CH_W'(1);
                end
              end
            end
          end
        endcase

        if (rx_axis_tlast) begin
          rx_byte_idx <= '0;
          rx_err_seen <= 1'b0;
          rx_wr_samp  <= '0;
          rx_wr_ch    <= '0;
          rx_wr_b     <= 2'd0;
        end else if (rx_byte_idx < PKT_BYTES_VAL) begin
          rx_byte_idx <= rx_byte_idx + BYTE_W'(1);
        end
      end

      // -----------------------------------------------------------------
      // RX packet disposition (at tlast)
      // -----------------------------------------------------------------
      if (rx_do_malformed) begin
        rx_malformed_cnt <= sat_inc(rx_malformed_cnt);
      end else if (rx_do_late) begin
        rx_late_cnt <= sat_inc(rx_late_cnt);
      end else if (rx_do_overrun) begin
        rx_overrun_cnt <= sat_inc(rx_overrun_cnt);
      end else if (rx_do_dup) begin
        rx_dup_cnt <= sat_inc(rx_dup_cnt);
      end else if (rx_do_lock) begin
        rx_ssrc_locked <= 1'b1;
        rx_locked_ssrc <= rx_hdr_ssrc;
        rx_playout_ts  <= rx_hdr_ts;
        playout_slot   <= '0;
        playout_samp   <= '0;
        rx_wr_bank     <= slot_bank[0];
        slot_bank[0]   <= rx_wr_bank;
        slot_valid[0]  <= 1'b1;
        rx_fill_pkts   <= FILL_W'(1);
        rx_primed      <= (FILL_W'(1) >= eff_depth);
        rx_seq_init    <= 1'b1;
        rx_max_seq     <= rx_hdr_seq;
        rx_pkt_cnt     <= sat_inc(rx_pkt_cnt);
      end else if (rx_do_commit) begin
        rx_wr_bank             <= slot_bank[target_slot];
        slot_bank[target_slot] <= rx_wr_bank;
        slot_valid[target_slot]<= 1'b1;
        rx_pkt_cnt             <= sat_inc(rx_pkt_cnt);
        if (!rx_primed && (next_fill_locked >= eff_depth)) begin
          rx_primed <= 1'b1;
        end
        if (seq_advances) begin
          rx_max_seq     <= rx_hdr_seq;
          rx_seq_gap_cnt <= sat_add_u16(rx_seq_gap_cnt, seq_gap_add);
        end
      end

      // -----------------------------------------------------------------
      // RX playout engine (atomic with rx_do_commit)
      // -----------------------------------------------------------------
      if (rx_ssrc_locked && !rx_do_lock) begin
        rx_fill_pkts <= next_fill_locked;
      end

      if (rx_playout_tick) begin
        rx_audio_valid <= 1'b1;
        if (!rx_primed) begin
          rx_audio_data     <= '0;
          rx_audio_underrun <= 1'b0;
        end else begin
          if (slot_valid[playout_slot]) begin
            rx_audio_data     <= jb_mem[slot_bank[playout_slot]][playout_samp];
            rx_audio_underrun <= 1'b0;
          end else begin
            rx_audio_data     <= '0;
            rx_audio_underrun <= 1'b1;
            if (playout_samp == '0) begin
              rx_underrun_cnt <= sat_inc(rx_underrun_cnt);
            end
          end

          if (playout_samp == SPP_M1) begin
            playout_samp             <= '0;
            slot_valid[playout_slot] <= 1'b0;
            playout_slot             <= playout_slot + SLOT_W'(1);
            rx_playout_ts            <= rx_playout_ts + 32'(SPP);
          end else begin
            playout_samp <= playout_samp + SAMP_W'(1);
          end
        end
      end
    end
  end

`ifdef FORMAL
  `include "aes67_rtp_l24_engine_formal.sv"
`endif

endmodule

`default_nettype wire
