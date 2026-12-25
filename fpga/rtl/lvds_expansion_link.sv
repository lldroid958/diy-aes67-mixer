// -----------------------------------------------------------------------------
// lvds_expansion_link — GAP-19 open LVDS expansion wire-protocol endpoint (ADK).
// LVDS-EXP v1.0: vendor-neutral TX framer + RX deframer + link management for the
// 4x TX / 4x RX lane pairs (Bank 34 / Bank 16, docs/16). Pure synthesizable
// SystemVerilog-2012, single clock domain `clk`, synchronous active-high `rst`.
// NO vendor primitives: ISERDES/OSERDES/IBUFDS + async RX FIFO live in the PHY
// wrapper (docs/16 §7.3); this core consumes/produces 4-bit lane symbols with
// strobes (tdm8_i2s_framer precedent). RX symbols arrive via `rx_sym_valid`
// (wrapper/FIFO); TX emits one symbol per `tx_sym_tick`.
//
// Wire format (MSB-nibble-first, lane i = symbol bit i):
//   [0..3]   SYNC_WORD 16'hF65A
//   [4..11]  HDR {major[3:0], minor[3:0], device_id[7:0],
//               flags[7:0]={3'b0,cap[2:0],audio_valid,sf_start}, seq[7:0]}
//   [12..]   N_CH x 24-bit Q1.23 samples (ch0 first, 6 nibbles/ch)
//   [..]     CRC16 CCITT-FALSE (poly 0x1021, init 0xFFFF) over HDR+payload
//   [rest]   idle 4'h0 (reserved telemetry/control slot)
// Superframe: sf_start every FRAMES_PER_SF frames (24 @48k -> 2 kHz).
// Safety: tx_oe = link_up && !prsnt_n (docs/16 §4 OE gating); link requires
// LOCK_THRESH consecutive CRC+version-good frames; drops on CRC_ERR_LIMIT
// consecutive bad frames, boundary sync miss, version mismatch, RX timeout,
// or prsnt_n=1. Bad frames are dropped, never delivered. Counters saturate.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_lvds_expansion_reset.vvp \
//       fpga/rtl/lvds_expansion_link.sv fpga/sim/tb_lvds_expansion_reset.sv
//   vvp build/tb_lvds_expansion_reset.vvp   # "TB_LVDS_EXPANSION_RESET: PASS"
//   sby --prefix build/lvds_formal -f fpga/sim/lvds_expansion_link.sby
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module lvds_expansion_link #(
  parameter int N_CH           = 8,      // audio channels per frame (8 or 16)
  parameter int SYM_DIV        = 4,      // clk cycles per 4-bit lane symbol (>=2)
  parameter int FRAME_SYMS     = 512,    // symbols per frame (sample period)
  parameter int FRAMES_PER_SF  = 24,     // frames per 500 us superframe (24@48k/48@96k)
  parameter int LOCK_THRESH    = 3,      // consecutive good frames to assert link_up
  parameter int CRC_ERR_LIMIT  = 3,      // consecutive bad frames to drop lock
  parameter int RX_TIMEOUT_CYC = 2*FRAME_SYMS*SYM_DIV, // no RX symbol -> drop
  parameter int CNT_W          = 16,     // saturating status counter width
  parameter logic [3:0] PROTO_VER_MAJOR = 4'd1,
  parameter logic [3:0] PROTO_VER_MINOR = 4'd0,
  parameter logic [7:0] DEVICE_ID       = 8'hF0  // experimental range low byte
) (
  input  logic                     clk,
  input  logic                     rst,          // synchronous, active-high
  input  logic                     prsnt_n,      // active-low module presence
  input  logic [2:0]               tx_cap_flags, // {rate96, clk_master_cap, insert_cap}

  // Fabric TX (from tdm_crossbar_router): one frame per sample period
  input  logic [N_CH*24-1:0]       tx_data,      // ch c at [24*c +: 24], Q1.23
  input  logic                     tx_valid,
  output logic                     tx_ready,

  // Fabric RX (to tdm_crossbar_router): accepted frames only
  output logic [N_CH*24-1:0]       rx_data,
  output logic                     rx_valid,
  input  logic                     rx_ready,

  // Wire TX (to PHY wrapper / OSERDES + external OE-gated LVDS buffers)
  output logic [3:0]               tx_lane_data,
  output logic                     tx_sym_tick,  // symbol-rate CE for wrapper
  output logic                     tx_oe,        // buffer output enable

  // Wire RX (from PHY wrapper / ISERDES + async FIFO, aligned to clk)
  input  logic [3:0]               rx_lane_data,
  input  logic                     rx_sym_valid,

  // Framing / link status
  output logic                     tx_frame_tick,       // 1-clk frame-start strobe
  output logic                     tx_superframe_sync,  // TX-aligned 2 kHz marker
  output logic                     superframe_sync,     // RX-aligned 2 kHz marker
  output logic                     link_up,
  output logic                     proto_compat,
  output logic [31:0]              rx_hdr,       // header of last delivered frame
  output logic [CNT_W-1:0]         crc_err_cnt,  // saturating (sticky)
  output logic [CNT_W-1:0]         sync_loss_cnt,// saturating (sticky)
  output logic [CNT_W-1:0]         tx_underrun_cnt,
  output logic [CNT_W-1:0]         rx_overrun_cnt
);

  localparam int PAY_BITS  = N_CH*24;
  localparam int PAY_NIBS  = 6*N_CH;
  localparam int SREG_W    = 32 + PAY_BITS;
  localparam int ACT_NIBS  = 16 + PAY_NIBS;      // sync+hdr+payload+crc symbols
  localparam int RX_CRC_LAST = 11 + PAY_NIBS;    // post-sync index of final CRC nibble

  localparam logic [15:0] SYNC_WORD = 16'hF65A;
  localparam logic [15:0] CRC_INIT  = 16'hFFFF;

  localparam int SYM_CNT_W = (FRAME_SYMS   > 1) ? $clog2(FRAME_SYMS)   : 1;
  localparam int DIV_W     = (SYM_DIV      > 1) ? $clog2(SYM_DIV)      : 1;
  localparam int SF_W      = (FRAMES_PER_SF> 1) ? $clog2(FRAMES_PER_SF): 1;
  localparam int LOCK_W    = (LOCK_THRESH  > 1) ? $clog2(LOCK_THRESH+1): 1;
  localparam int BAD_W     = (CRC_ERR_LIMIT> 1) ? $clog2(CRC_ERR_LIMIT+1):1;
  localparam int TO_W      = $clog2(RX_TIMEOUT_CYC+1);

  localparam logic [1:0] RX_HUNT    = 2'd0;
  localparam logic [1:0] RX_COLLECT = 2'd1;
  localparam logic [1:0] RX_ARMED   = 2'd2;

  // ---- elaboration-time parameter guard (errors in Icarus/Verilator/Yosys) ----
  generate
    if ((N_CH < 1) || (SYM_DIV < 2) || (FRAME_SYMS < ACT_NIBS+4) ||
        (FRAMES_PER_SF < 1) || (LOCK_THRESH < 1) || (CRC_ERR_LIMIT < 1) ||
        (RX_TIMEOUT_CYC < 4) || (CNT_W < 1)) begin : g_bad_params
      lvds_expansion_link_invalid_parameters u_bad_params();
    end
  endgenerate

  // ---- CRC-16/CCITT-FALSE, one nibble MSB-first (no `return`, no loop automatics)
  function automatic logic [15:0] crc16_nib(input logic [15:0] crc,
                                          input logic [3:0]  d);
    logic [15:0] c;
    logic        fb;
    integer      i;
    begin
      c = crc;
      for (i = 3; i >= 0; i = i - 1) begin
        fb = c[15] ^ d[i];
        c  = {c[14:0], 1'b0};
        if (fb) c = c ^ 16'h1021;
      end
      crc16_nib = c;
    end
  endfunction

  function automatic logic [CNT_W-1:0] sat_inc(input logic [CNT_W-1:0] c);
    begin
      if (c == {CNT_W{1'b1}}) sat_inc = c;
      else                    sat_inc = c + 1'b1;
    end
  endfunction

  // ===========================================================================
  // TX framer
  // ===========================================================================
  logic [DIV_W-1:0]     div_cnt;
  logic                 sym_tick;
  logic [SYM_CNT_W-1:0] tx_sym_cnt;
  logic [SREG_W-1:0]    tx_sreg;
  logic [15:0]          tx_crc;
  logic [PAY_BITS-1:0]  tx_hold;
  logic                 tx_hold_valid;
  logic [7:0]           tx_seq;
  logic [SF_W-1:0]      tx_sf_cnt;
  logic                 sf_start;
  logic [31:0]          hdr_next;

  // RX payload register declared ahead of channel-order wiring
  logic [SREG_W-1:0]    rx_sreg;

  // Wire channel order (ch0 first, MSB of shift register) vs fabric packing
  // (ch c at [24*c +: 24], ch0 at [23:0]).
  logic [PAY_BITS-1:0]  tx_hold_wire;
  logic [PAY_BITS-1:0]  rx_sreg_fabric;
  genvar gc;
  generate
    for (gc = 0; gc < N_CH; gc = gc + 1) begin : g_ch_order
      assign tx_hold_wire[PAY_BITS - 1 - 24*gc -: 24] = tx_hold[24*gc +: 24];
      assign rx_sreg_fabric[24*gc +: 24]              = rx_sreg[PAY_BITS - 1 - 24*gc -: 24];
    end
  endgenerate

  assign sym_tick = (32'(div_cnt) == SYM_DIV-1);
  assign tx_sym_tick = sym_tick;
  assign tx_ready = !tx_hold_valid && !prsnt_n;
  assign sf_start = (tx_sf_cnt == 0);
  assign hdr_next = {PROTO_VER_MAJOR, PROTO_VER_MINOR, DEVICE_ID,
                     3'b000, tx_cap_flags, tx_hold_valid, sf_start, tx_seq};

  always_ff @(posedge clk) begin
    if (rst) begin
      div_cnt            <= '0;
      tx_sym_cnt         <= '0;
      tx_sreg            <= '0;
      tx_crc             <= '0;
      tx_hold            <= '0;
      tx_hold_valid      <= 1'b0;
      tx_seq             <= '0;
      tx_sf_cnt          <= '0;
      tx_lane_data       <= 4'h0;
      tx_frame_tick      <= 1'b0;
      tx_superframe_sync <= 1'b0;
      tx_underrun_cnt    <= '0;
    end else begin
      tx_frame_tick      <= 1'b0;
      tx_superframe_sync <= 1'b0;

      // free-running symbol divider (wrapper forwards TX_CLK from tx_sym_tick)
      if (32'(div_cnt) == SYM_DIV-1) div_cnt <= '0;
      else                      div_cnt <= div_cnt + 1'b1;

      // fabric handshake: latch one frame into the hold buffer
      if (!prsnt_n && tx_valid && !tx_hold_valid) begin
        tx_hold       <= tx_data;
        tx_hold_valid <= 1'b1;
      end

      if (prsnt_n) begin
        // absent: lanes quiet, framing restarted deterministically on replug
        tx_sym_cnt    <= '0;
        tx_lane_data  <= 4'h0;
        tx_seq        <= '0;
        tx_sf_cnt     <= '0;
        tx_hold_valid <= 1'b0;
        tx_sreg       <= '0;
        tx_crc        <= '0;
      end else if (sym_tick) begin
        if (tx_sym_cnt == '0) begin
          // frame boundary (every frame including frame 0): load next frame, emit SYNC[15:12]
          tx_sreg  <= {hdr_next, tx_hold_valid ? tx_hold_wire : {PAY_BITS{1'b0}}};
          tx_crc   <= CRC_INIT;
          tx_seq   <= tx_seq + 1'b1;
          if (32'(tx_sf_cnt) == FRAMES_PER_SF-1) tx_sf_cnt <= '0;
          else                              tx_sf_cnt <= tx_sf_cnt + 1'b1;
          tx_frame_tick <= 1'b1;
          if (tx_sf_cnt == '0) tx_superframe_sync <= 1'b1;
          if (tx_hold_valid) tx_hold_valid <= 1'b0;
          else               tx_underrun_cnt <= sat_inc(tx_underrun_cnt);
          tx_lane_data <= SYNC_WORD[15:12];
          tx_sym_cnt   <= tx_sym_cnt + 1'b1;
        end else begin
          if (32'(tx_sym_cnt) == FRAME_SYMS-1) tx_sym_cnt <= '0;
          else                            tx_sym_cnt <= tx_sym_cnt + 1'b1;
          if (tx_sym_cnt < 4) begin
            case (tx_sym_cnt[1:0])
              2'd1:    tx_lane_data <= SYNC_WORD[11:8];
              2'd2:    tx_lane_data <= SYNC_WORD[7:4];
              default: tx_lane_data <= SYNC_WORD[3:0];
            endcase
          end else if (32'(tx_sym_cnt) < 12+PAY_NIBS) begin
            tx_lane_data <= tx_sreg[SREG_W-1 -: 4];
            tx_sreg      <= {tx_sreg[SREG_W-5:0], 4'h0};
`ifndef FORMAL
            tx_crc       <= crc16_nib(tx_crc, tx_sreg[SREG_W-1 -: 4]);
`endif
          end else if (32'(tx_sym_cnt) < 16+PAY_NIBS) begin
            tx_lane_data <= tx_crc[15:12];
            tx_crc       <= {tx_crc[11:0], 4'h0};
          end else begin
            tx_lane_data <= 4'h0; // idle / reserved control slot
          end
        end
      end
    end
  end

  // ===========================================================================
  // RX deframer + link management
  // ===========================================================================
  logic [15:0]          rx_sync_shift;
  logic [SYM_CNT_W-1:0] rx_sym_cnt;   // symbols consumed after the sync word
  logic [1:0]           rx_state;
  logic [15:0]          rx_crc_calc;
  logic [15:0]          rx_crc_rx;
  logic [LOCK_W-1:0]    good_streak;
  logic [BAD_W-1:0]     bad_streak;
  logic [TO_W-1:0]      to_cnt;
  logic [15:0]          sync_next;
  logic [15:0]          crc_rx_next;
  logic                 frame_good;

  assign sync_next   = {rx_sync_shift[11:0], rx_lane_data};
  assign crc_rx_next = {rx_crc_rx[11:0], rx_lane_data};
`ifdef FORMAL
  // Control-plane formal abstracts CRC-16 match (halfband/compressor/crossbar
  // precedent; CRC bit-exactness is owned by Tier-1 cocotb + Icarus TB) while
  // keeping the real PROTO_VER_MAJOR check intact.
  (* anyseq *) logic f_crc_ok;
  assign frame_good  = f_crc_ok &&
                       (rx_sreg[SREG_W-1 -: 4] == PROTO_VER_MAJOR);
`else
  assign frame_good  = (crc_rx_next == rx_crc_calc) &&
                       (rx_sreg[SREG_W-1 -: 4] == PROTO_VER_MAJOR);
`endif
  assign tx_oe = link_up && !prsnt_n;  // fail-fast OE gate (docs/16 §4)

  always_ff @(posedge clk) begin
    if (rst) begin
      rx_sync_shift <= '0;
      rx_sym_cnt    <= '0;
      rx_state      <= RX_HUNT;
      rx_sreg       <= '0;
      rx_crc_calc   <= '0;
      rx_crc_rx     <= '0;
      good_streak   <= '0;
      bad_streak    <= '0;
      link_up       <= 1'b0;
      proto_compat  <= 1'b0;
      to_cnt        <= '0;
      rx_data       <= '0;
      rx_valid      <= 1'b0;
      rx_hdr        <= '0;
      superframe_sync <= 1'b0;
      crc_err_cnt   <= '0;
      sync_loss_cnt <= '0;
      rx_overrun_cnt <= '0;
    end else begin
      superframe_sync <= 1'b0;
      if (rx_valid && rx_ready) rx_valid <= 1'b0;

      if (prsnt_n) begin
        // hot-unplug: immediate drop (counted once, on the locked->unlocked edge)
        if (link_up) sync_loss_cnt <= sat_inc(sync_loss_cnt);
        link_up       <= 1'b0;
        proto_compat  <= 1'b0;
        rx_state      <= RX_HUNT;
        rx_sym_cnt    <= '0;
        good_streak   <= '0;
        bad_streak    <= '0;
        rx_sync_shift <= '0;
        rx_sreg       <= '0;
        rx_crc_calc   <= '0;
        rx_crc_rx     <= '0;
        to_cnt        <= '0;
      end else begin
        // RX symbol idle timeout (RX_CLK stop / cable fault without prsnt change)
        if (rx_sym_valid) begin
          to_cnt <= '0;
        end else if (32'(to_cnt) == RX_TIMEOUT_CYC-1) begin
          to_cnt <= '0;
          if (link_up) sync_loss_cnt <= sat_inc(sync_loss_cnt);
          link_up       <= 1'b0;
          proto_compat  <= 1'b0;
          rx_state      <= RX_HUNT;
          rx_sym_cnt    <= '0;
          good_streak   <= '0;
          bad_streak    <= '0;
          rx_sync_shift <= '0;
        end else begin
          to_cnt <= to_cnt + 1'b1;
        end

        if (rx_sym_valid) begin
          rx_sync_shift <= sync_next;
          case (rx_state)
            RX_HUNT: begin
              if (sync_next == SYNC_WORD) begin
                rx_state    <= RX_COLLECT;
                rx_sym_cnt  <= '0;
                rx_crc_calc <= CRC_INIT;
                rx_sreg     <= '0;
                rx_crc_rx   <= '0;
              end
            end

            RX_COLLECT: begin
              if (32'(rx_sym_cnt) < RX_CRC_LAST) begin
                if (32'(rx_sym_cnt) < 8+PAY_NIBS) begin
                  rx_sreg     <= {rx_sreg[SREG_W-5:0], rx_lane_data};
`ifndef FORMAL
                  rx_crc_calc <= crc16_nib(rx_crc_calc, rx_lane_data);
`endif
                end else begin
                  rx_crc_rx <= crc_rx_next;
                end
                rx_sym_cnt <= rx_sym_cnt + 1'b1;
              end else begin
                // final CRC nibble received: evaluate the candidate frame
                rx_crc_rx  <= crc_rx_next;
                rx_sym_cnt <= rx_sym_cnt + 1'b1;
                if (frame_good) begin
                  bad_streak   <= '0;
                  proto_compat <= 1'b1;
                  if (!rx_valid || rx_ready) begin
                    rx_data  <= rx_sreg_fabric;
                    rx_hdr   <= rx_sreg[SREG_W-1 -: 32];
                    rx_valid <= 1'b1;
                    if (rx_sreg[PAY_BITS+8]) superframe_sync <= 1'b1;
                  end else begin
                    rx_overrun_cnt <= sat_inc(rx_overrun_cnt);
                  end
                  if (!link_up) begin
                    if (32'(good_streak) == LOCK_THRESH-1) link_up <= 1'b1;
                    else good_streak <= good_streak + 1'b1;
                  end
                  rx_state <= RX_ARMED;
                end else begin
`ifdef FORMAL
                  if (!f_crc_ok)
                    crc_err_cnt <= sat_inc(crc_err_cnt);
`else
                  if (crc_rx_next != rx_crc_calc)
                    crc_err_cnt <= sat_inc(crc_err_cnt);
`endif
                  if (link_up) begin
                    if ((rx_sreg[SREG_W-1 -: 4] != PROTO_VER_MAJOR) ||
                        (32'(bad_streak) == CRC_ERR_LIMIT-1)) begin
                      link_up       <= 1'b0;
                      proto_compat  <= 1'b0;
                      sync_loss_cnt <= sat_inc(sync_loss_cnt);
                      good_streak   <= '0;
                      bad_streak    <= '0;
                      rx_state      <= RX_HUNT;
                      rx_sym_cnt    <= '0;
                    end else begin
                      bad_streak <= bad_streak + 1'b1;
                      rx_state   <= RX_ARMED;
                    end
                  end else begin
                    good_streak  <= '0;
                    proto_compat <= 1'b0;
                    rx_state     <= RX_HUNT;
                    rx_sym_cnt   <= '0;
                  end
                end
              end
            end

            RX_ARMED: begin
              // next frame's 4th sync nibble must land exactly on the boundary
              if (32'(rx_sym_cnt) == FRAME_SYMS-1) begin
                if (sync_next == SYNC_WORD) begin
                  rx_state    <= RX_COLLECT;
                  rx_sym_cnt  <= '0;
                  rx_crc_calc <= CRC_INIT;
                  rx_sreg     <= '0;
                  rx_crc_rx   <= '0;
                end else begin
                  if (link_up) sync_loss_cnt <= sat_inc(sync_loss_cnt);
                  link_up      <= 1'b0;
                  proto_compat <= 1'b0;
                  good_streak  <= '0;
                  bad_streak   <= '0;
                  rx_state     <= RX_HUNT;
                  rx_sym_cnt   <= '0;
                end
              end else begin
                rx_sym_cnt <= rx_sym_cnt + 1'b1;
              end
            end

            default: rx_state <= RX_HUNT;
          endcase
        end
      end
    end
  end

`ifdef FORMAL
  `include "lvds_expansion_link_formal.sv"
`endif

endmodule
