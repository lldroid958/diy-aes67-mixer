// -----------------------------------------------------------------------------
// eth_switch_3port_ptp -- 3-port store-and-forward Ethernet switch core with
// per-port IEEE 1588-2008 (PTPv2) hardware timestampers and ST 2022-7 support.
//
// Slice 2 of the FPGA RGMII / AES67 / 3-Port Switch critical path
// (ECO-001, GAP-01/GAP-03).
//
// Pure synthesizable SystemVerilog-2012, single clock domain `clk`, synchronous
// active-high `rst`. No vendor primitives, no initial blocks, no #delays,
// no `return` in functions, no `automatic` in unnamed for loops.
//
// Port map (packed flat vectors for strict Icarus/Verilator/Yosys/cocotb compat):
//   Port 0 : External PHY 0 (RGMII MAC0 AXI-Stream boundary, Bank 14)
//   Port 1 : External PHY 1 (RGMII MAC1 AXI-Stream boundary, Bank 15)
//   Port 2 : Internal DSP / AES67 (aes67_rtp_l24_engine) / CPU control port
//
// Features:
//   * Store-and-forward per-port frame buffers (error/runt/oversize dropped
//     before egress; BRAM-friendly unreset frame memory gated by tx_axis_tvalid).
//   * Zero-copy multicast/broadcast replication via per-source pending mask.
//   * Managed MAC forwarding table (FDB_ENTRIES) + optional dynamic SA learning
//     + split-horizon loop prevention + unknown-unicast / multicast flood ctrl.
//   * Optional IEEE 1588-2008 PTPv2 local trapping on Ports 0/1 -> Port 2
//     (EtherType 0x88F7 or multicast MAC 01:1B:19:00:00:00 / 01:80:C2:00:00:0E).
//   * ST 2022-7 dual-path redundancy: TX duplication of Port 2 frames onto both
//     active/link-up PHY ports, plus configurable RX active-port gating.
//   * Per-egress round-robin arbitration (strict alternation across the other
//     two ports, guaranteeing zero starvation under persistent load).
//   * 6x ptp_hw_timestamper (RX & TX on all 3 ports) detecting L2 0x88F7 and
//     L4 UDP 319/320 Sync / Follow_Up / Delay_Req / Delay_Resp at SOF/SFD.
//   * Built-in divider-free IEEE 1588-2008 offset calculator outputting clean
//     sample_valid / phase_err_ns / gm_switch_hint toward ptp_vcxo_pi_servo.sv.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module eth_switch_3port_ptp #(
  parameter int unsigned MAX_FRAME_BYTES = 1522,  // >= 64 (formal uses 64)
  parameter int unsigned MIN_FRAME_BYTES = 14,    // >= 14 and <= MAX_FRAME_BYTES
  parameter int unsigned FDB_ENTRIES     = 8,     // >= 1
  parameter int unsigned CNT_W           = 16,    // >= 4
  parameter int unsigned ENABLE_PTP_TS   = 1      // 1=full 6x HW timestampers (0=switch-only formal cover)
) (
  input  wire logic         clk,
  input  wire logic         rst,

  // Free-running IEEE 1588-2008 clock: {sec[47:0], ns[31:0]}
  input  wire logic [79:0]  ptp_time_in,

  // Switch configuration
  input  wire logic [2:0]   cfg_port_fwd_en,
  input  wire logic [1:0]   cfg_port_link_up,
  input  wire logic         cfg_rx_drop_on_busy,
  input  wire logic         cfg_learn_en,
  input  wire logic         cfg_uuc_flood_en,
  input  wire logic         cfg_mcast_flood_en,
  input  wire logic         cfg_ptp_trap_local,
  input  wire logic         cfg_domain_filter_en,
  input  wire logic [7:0]   cfg_ptp_domain,
  input  wire logic [1:0]   cfg_ptp_servo_port,
  input  wire logic         cfg_st2022_7_dup_en,
  input  wire logic [1:0]   cfg_st2022_7_rx_mode, // 00/11=both, 01=P0 only, 10=P1 only

  // Managed FDB write port
  input  wire logic         fdb_wr_en,
  input  wire logic [$clog2(FDB_ENTRIES > 1 ? FDB_ENTRIES : 2)-1:0] fdb_wr_idx,
  input  wire logic         fdb_wr_valid,
  input  wire logic [47:0]  fdb_wr_mac,
  input  wire logic [2:0]   fdb_wr_port_mask,
  input  wire logic         fdb_wr_static,

  // Ingress AXI-Stream (3 ports packed: port p at p*8 +: 8)
  input  wire logic [23:0]  rx_axis_tdata,
  input  wire logic [2:0]   rx_axis_tvalid,
  output      logic [2:0]   rx_axis_tready,
  input  wire logic [2:0]   rx_axis_tlast,
  input  wire logic [2:0]   rx_axis_tuser,

  // Egress AXI-Stream (3 ports packed: port p at p*8 +: 8)
  output      logic [23:0]  tx_axis_tdata,
  output      logic [2:0]   tx_axis_tvalid,
  input  wire logic [2:0]   tx_axis_tready,
  output      logic [2:0]   tx_axis_tlast,

  // Per-port RX hardware PTPv2 timestamps (packed per port p)
  output      logic [2:0]   ptp_rx_ts_valid,
  output      logic [239:0] ptp_rx_ts_hw_value,
  output      logic [11:0]  ptp_rx_ts_msg_type,
  output      logic [47:0]  ptp_rx_ts_seq_id,
  output      logic [23:0]  ptp_rx_ts_domain,
  output      logic [2:0]   ptp_rx_ts_is_l4,
  output      logic [2:0]   ptp_rx_ts_two_step,
  output      logic [191:0] ptp_rx_ts_corr_q16,
  output      logic [143:0] ptp_rx_ts_body_sec,
  output      logic [95:0]  ptp_rx_ts_body_ns,
  output      logic [191:0] ptp_rx_ts_clock_id,
  output      logic [47:0]  ptp_rx_ts_port_num,
  output      logic [3*CNT_W-1:0] ptp_rx_ts_event_cnt,
  output      logic [3*CNT_W-1:0] ptp_rx_ts_err_cnt,

  // Per-port TX hardware PTPv2 timestamps (packed per port p)
  output      logic [2:0]   ptp_tx_ts_valid,
  output      logic [239:0] ptp_tx_ts_hw_value,
  output      logic [11:0]  ptp_tx_ts_msg_type,
  output      logic [47:0]  ptp_tx_ts_seq_id,
  output      logic [23:0]  ptp_tx_ts_domain,
  output      logic [2:0]   ptp_tx_ts_is_l4,
  output      logic [2:0]   ptp_tx_ts_two_step,
  output      logic [191:0] ptp_tx_ts_corr_q16,
  output      logic [143:0] ptp_tx_ts_body_sec,
  output      logic [95:0]  ptp_tx_ts_body_ns,
  output      logic [191:0] ptp_tx_ts_clock_id,
  output      logic [47:0]  ptp_tx_ts_port_num,
  output      logic [3*CNT_W-1:0] ptp_tx_ts_event_cnt,
  output      logic [3*CNT_W-1:0] ptp_tx_ts_err_cnt,

  // Clean interface toward fpga/rtl/ptp_vcxo_pi_servo.sv
  output      logic               servo_sample_valid,
  output      logic signed [31:0] servo_phase_err_ns,
  output      logic signed [31:0] servo_path_delay_ns,
  output      logic               servo_gm_switch_pulse,
  output      logic [63:0]        servo_gm_clock_id,

  // Per-port status & saturating counters (packed: port p at p*CNT_W +: CNT_W)
  output      logic [3*CNT_W-1:0] rx_ok_cnt,
  output      logic [3*CNT_W-1:0] tx_ok_cnt,
  output      logic [3*CNT_W-1:0] drop_err_cnt,
  output      logic [3*CNT_W-1:0] drop_runt_cnt,
  output      logic [3*CNT_W-1:0] drop_ovf_cnt,
  output      logic [3*CNT_W-1:0] drop_filter_cnt,
  output      logic [3*CNT_W-1:0] drop_busy_cnt,
  output      logic [CNT_W-1:0]   st2022_7_dup_cnt
);

  localparam int unsigned LEN_W = $clog2(MAX_FRAME_BYTES + 1);
  localparam int unsigned IDX_W = (FDB_ENTRIES > 1) ? $clog2(FDB_ENTRIES) : 1;

  localparam logic [CNT_W-1:0] CNT_MAX = {CNT_W{1'b1}};
  localparam logic [LEN_W-1:0] MAX_LEN = LEN_W'(MAX_FRAME_BYTES);
  localparam logic [LEN_W-1:0] MIN_LEN = LEN_W'(MIN_FRAME_BYTES);

  localparam logic [47:0] MAC_BCAST     = 48'hFF_FF_FF_FF_FF_FF;
  localparam logic [47:0] MAC_PTP_L2    = 48'h01_1B_19_00_00_00;
  localparam logic [47:0] MAC_PTP_PDEL  = 48'h01_80_C2_00_00_0E;
  localparam logic [15:0] ETH_TYPE_PTP  = 16'h88F7;

  localparam logic signed [33:0] NS_SEC_S = 34'sd1000000000;

  generate
    if ((MAX_FRAME_BYTES < 64) || (MIN_FRAME_BYTES < 14) ||
        (MIN_FRAME_BYTES > MAX_FRAME_BYTES) || (FDB_ENTRIES < 1) ||
        (CNT_W < 4)) begin : g_bad_params
      eth_switch_3port_ptp_invalid_parameters u_bad_params();
    end
  endgenerate

  function automatic logic [CNT_W-1:0] sat_inc(input logic [CNT_W-1:0] v);
    begin
      sat_inc = (v == CNT_MAX) ? CNT_MAX : (v + CNT_W'(1));
    end
  endfunction

  // Signed nanosecond difference (a - b), clamped to [-1e9, +1e9] ns
  function automatic logic signed [33:0] ts_diff_clamped_ns(
    input logic [47:0] a_sec,
    input logic [31:0] a_ns,
    input logic [47:0] b_sec,
    input logic [31:0] b_ns
  );
    logic signed [48:0] dsec;
    logic signed [33:0] dns;
    logic signed [34:0] tmp;
    begin
      dsec = $signed({1'b0, a_sec}) - $signed({1'b0, b_sec});
      dns  = $signed({2'b00, a_ns}) - $signed({2'b00, b_ns});
      if (dsec == 49'sd0) begin
        ts_diff_clamped_ns = dns;
      end else if (dsec == 49'sd1) begin
        tmp = {dns[33], dns} + 35'sd1000000000;
        if (tmp > 35'sd1000000000) begin
          ts_diff_clamped_ns = NS_SEC_S;
        end else begin
          ts_diff_clamped_ns = tmp[33:0];
        end
      end else if (dsec == -49'sd1) begin
        tmp = {dns[33], dns} - 35'sd1000000000;
        if (tmp < -35'sd1000000000) begin
          ts_diff_clamped_ns = -NS_SEC_S;
        end else begin
          ts_diff_clamped_ns = tmp[33:0];
        end
      end else if (dsec > 49'sd0) begin
        ts_diff_clamped_ns = NS_SEC_S;
      end else begin
        ts_diff_clamped_ns = -NS_SEC_S;
      end
    end
  endfunction

  // Subtract signed 48-bit integer correction ns, clamp to [-1e9, +1e9] ns
  function automatic logic signed [31:0] sub_corr_clamped(
    input logic signed [33:0] raw_ns,
    input logic signed [47:0] corr_ns
  );
    logic signed [49:0] diff_wide;
    begin
      diff_wide = {{16{raw_ns[33]}}, raw_ns} - {{2{corr_ns[47]}}, corr_ns};
      if (diff_wide > 50'sd1000000000) begin
        sub_corr_clamped = 32'sd1000000000;
      end else if (diff_wide < -50'sd1000000000) begin
        sub_corr_clamped = -32'sd1000000000;
      end else begin
        sub_corr_clamped = diff_wide[31:0];
      end
    end
  endfunction

  // Exact floor half-difference (a - b) >> 1 and half-sum (a + b) >> 1
  // (overflow-free across full signed 32-bit range; uses all bits of a and b).
  function automatic logic signed [31:0] half_diff_s32(
    input logic signed [31:0] a,
    input logic signed [31:0] b
  );
    begin
      half_diff_s32 = (a >>> 1) - (b >>> 1) - $signed({31'd0, (~a[0] & b[0])});
    end
  endfunction

  function automatic logic signed [31:0] half_sum_s32(
    input logic signed [31:0] a,
    input logic signed [31:0] b
  );
    begin
      half_sum_s32 = (a >>> 1) + (b >>> 1) + $signed({31'd0, (a[0] & b[0])});
    end
  endfunction

  // =========================================================================
  // Forwarding Database (FDB)
  // =========================================================================
  logic [FDB_ENTRIES-1:0] fdb_valid;
  logic [FDB_ENTRIES-1:0] fdb_static;
  logic [47:0]            fdb_mac       [0:FDB_ENTRIES-1];
  logic [2:0]             fdb_port_mask [0:FDB_ENTRIES-1];
  logic [IDX_W-1:0]       fdb_rr_ptr;

  // =========================================================================
  // Per-port Ingress Buffers & Control State
  // =========================================================================
  logic [7:0]       ing_mem_0 [0:MAX_FRAME_BYTES-1];
  logic [7:0]       ing_mem_1 [0:MAX_FRAME_BYTES-1];
  logic [7:0]       ing_mem_2 [0:MAX_FRAME_BYTES-1];

  logic [2:0]       ing_full;
  logic [2:0]       ing_in_frame;
  logic [2:0]       ing_drop_busy;
  logic [2:0]       ing_err_seen;
  logic [2:0]       ing_ovf_seen;
  logic [LEN_W-1:0] ing_wr_len       [0:2];
  logic [LEN_W-1:0] ing_frame_len    [0:2];
  logic [2:0]       ing_pending_mask [0:2];
  logic [47:0]      ing_dst_mac      [0:2];
  logic [47:0]      ing_src_mac      [0:2];
  logic [15:0]      ing_eth_type     [0:2];

  // Per-port counters
  logic [CNT_W-1:0] rx_ok_r       [0:2];
  logic [CNT_W-1:0] tx_ok_r       [0:2];
  logic [CNT_W-1:0] drop_err_r    [0:2];
  logic [CNT_W-1:0] drop_runt_r   [0:2];
  logic [CNT_W-1:0] drop_ovf_r    [0:2];
  logic [CNT_W-1:0] drop_filter_r [0:2];
  logic [CNT_W-1:0] drop_busy_r   [0:2];
  logic [CNT_W-1:0] st2022_7_dup_r;

  // Per-egress arbitration & TX state
  logic [2:0]       tx_active;
  logic [1:0]       tx_src_port [0:2];
  logic [LEN_W-1:0] tx_rd_idx   [0:2];
  logic [2:0]       rr_ptr;

  // Per-port rx_axis_tready
  assign rx_axis_tready[0] = cfg_rx_drop_on_busy ? 1'b1 : !ing_full[0];
  assign rx_axis_tready[1] = cfg_rx_drop_on_busy ? 1'b1 : !ing_full[1];
  assign rx_axis_tready[2] = cfg_rx_drop_on_busy ? 1'b1 : !ing_full[2];

  // Per-port TX read data mux
  logic [7:0] tx_rd_byte [0:2];
  integer te;
  always @* begin
    for (te = 0; te < 3; te = te + 1) begin
      if (!tx_active[te]) begin
        tx_rd_byte[te] = 8'd0;
      end else begin
        case (tx_src_port[te])
          2'd0:    tx_rd_byte[te] = ing_mem_0[tx_rd_idx[te]];
          2'd1:    tx_rd_byte[te] = ing_mem_1[tx_rd_idx[te]];
          default: tx_rd_byte[te] = ing_mem_2[tx_rd_idx[te]];
        endcase
      end
    end
  end

  assign tx_axis_tvalid[0] = tx_active[0];
  assign tx_axis_tvalid[1] = tx_active[1];
  assign tx_axis_tvalid[2] = tx_active[2];

  assign tx_axis_tdata[7:0]   = tx_rd_byte[0];
  assign tx_axis_tdata[15:8]  = tx_rd_byte[1];
  assign tx_axis_tdata[23:16] = tx_rd_byte[2];

  assign tx_axis_tlast[0] = tx_active[0] && (tx_rd_idx[0] == (ing_frame_len[tx_src_port[0]] - LEN_W'(1)));
  assign tx_axis_tlast[1] = tx_active[1] && (tx_rd_idx[1] == (ing_frame_len[tx_src_port[1]] - LEN_W'(1)));
  assign tx_axis_tlast[2] = tx_active[2] && (tx_rd_idx[2] == (ing_frame_len[tx_src_port[2]] - LEN_W'(1)));

  // TX completion bitmasks: tx_done_by_src[s][e]
  logic [2:0] tx_fire;
  logic [2:0] tx_done;
  logic [2:0] tx_done_by_src [0:2];

  assign tx_fire = tx_axis_tvalid & tx_axis_tready;
  assign tx_done = tx_fire & tx_axis_tlast;

  integer ds, de;
  always @* begin
    for (ds = 0; ds < 3; ds = ds + 1) begin
      tx_done_by_src[ds] = 3'b000;
      for (de = 0; de < 3; de = de + 1) begin
        if (tx_done[de] && (tx_src_port[de] == 2'(ds))) begin
          tx_done_by_src[ds][de] = 1'b1;
        end
      end
    end
  end

  // Forwarding decision per ingress port (combinational on tlast)
  logic [2:0]  rx_fire;
  logic [2:0]  rx_byte_accept;
  logic [2:0]  rx_eop_ok;
  logic [2:0]  rx_eop_drop_err;
  logic [2:0]  rx_eop_drop_runt;
  logic [2:0]  rx_eop_drop_ovf;
  logic [2:0]  rx_eop_drop_filt;
  logic [2:0]  rx_eop_drop_busy;
  logic        rx_eop_dup_p2;
  logic [2:0]  rx_fwd_mask [0:2];
  logic [47:0] rx_eff_dst  [0:2];
  logic [47:0] rx_eff_src  [0:2];
  logic [15:0] rx_eff_eth  [0:2];

  assign rx_fire = rx_axis_tvalid & rx_axis_tready;

  integer fp, fk;
  logic        hit_dst;
  logic [2:0]  hit_mask;
  logic        is_bcast;
  logic        is_mcast;
  logic        is_ptp_l2;
  logic [LEN_W-1:0] eff_len;
  logic [2:0]  self_bit;
  logic [2:0]  raw_mask;
  logic [2:0]  phy_dup_mask;
  logic        rx_port_allowed;
  logic [7:0]  p_data;

  always @* begin
    rx_eop_dup_p2 = 1'b0;
    for (fp = 0; fp < 3; fp = fp + 1) begin
      p_data          = rx_axis_tdata[fp*8 +: 8];
      rx_byte_accept[fp] = 1'b0;
      rx_eop_ok[fp]        = 1'b0;
      rx_eop_drop_err[fp]  = 1'b0;
      rx_eop_drop_runt[fp] = 1'b0;
      rx_eop_drop_ovf[fp]  = 1'b0;
      rx_eop_drop_filt[fp] = 1'b0;
      rx_eop_drop_busy[fp] = 1'b0;
      rx_fwd_mask[fp]      = 3'b000;

      rx_eff_dst[fp] = ing_dst_mac[fp];
      rx_eff_src[fp] = ing_src_mac[fp];
      rx_eff_eth[fp] = ing_eth_type[fp];
      if (!ing_in_frame[fp]) begin
        rx_eff_dst[fp][47:40] = p_data;
      end else begin
        case (ing_wr_len[fp])
          LEN_W'(1):  rx_eff_dst[fp][39:32] = p_data;
          LEN_W'(2):  rx_eff_dst[fp][31:24] = p_data;
          LEN_W'(3):  rx_eff_dst[fp][23:16] = p_data;
          LEN_W'(4):  rx_eff_dst[fp][15:8]  = p_data;
          LEN_W'(5):  rx_eff_dst[fp][7:0]   = p_data;
          LEN_W'(6):  rx_eff_src[fp][47:40] = p_data;
          LEN_W'(7):  rx_eff_src[fp][39:32] = p_data;
          LEN_W'(8):  rx_eff_src[fp][31:24] = p_data;
          LEN_W'(9):  rx_eff_src[fp][23:16] = p_data;
          LEN_W'(10): rx_eff_src[fp][15:8]  = p_data;
          LEN_W'(11): rx_eff_src[fp][7:0]   = p_data;
          LEN_W'(12): rx_eff_eth[fp][15:8]  = p_data;
          LEN_W'(13): rx_eff_eth[fp][7:0]   = p_data;
          default: ;
        endcase
      end

      self_bit = 3'b001 << fp;
      eff_len  = ing_in_frame[fp] ? (ing_wr_len[fp] + LEN_W'(1)) : LEN_W'(1);

      if (rx_fire[fp]) begin
        if (ing_drop_busy[fp] || (!ing_in_frame[fp] && ing_full[fp])) begin
          if (rx_axis_tlast[fp]) begin
            rx_eop_drop_busy[fp] = 1'b1;
          end
        end else begin
          rx_byte_accept[fp] = 1'b1;
          if (rx_axis_tlast[fp]) begin
            if (ing_err_seen[fp] || rx_axis_tuser[fp]) begin
              rx_eop_drop_err[fp] = 1'b1;
            end else if (ing_ovf_seen[fp] || (ing_in_frame[fp] && (ing_wr_len[fp] >= MAX_LEN))) begin
              rx_eop_drop_ovf[fp] = 1'b1;
            end else if (eff_len < MIN_LEN) begin
              rx_eop_drop_runt[fp] = 1'b1;
            end else begin
              // FDB destination lookup
              hit_dst  = 1'b0;
              hit_mask = 3'b000;
              for (fk = 0; fk < int'(FDB_ENTRIES); fk = fk + 1) begin
                if (!hit_dst && fdb_valid[fk] && (fdb_mac[fk] == rx_eff_dst[fp])) begin
                  hit_dst  = 1'b1;
                  hit_mask = fdb_port_mask[fk];
                end
              end

              is_bcast  = (rx_eff_dst[fp] == MAC_BCAST);
              is_mcast  = rx_eff_dst[fp][40];
              is_ptp_l2 = (rx_eff_eth[fp] == ETH_TYPE_PTP) ||
                          (rx_eff_dst[fp] == MAC_PTP_L2) ||
                          (rx_eff_dst[fp] == MAC_PTP_PDEL);

              // Base forwarding mask
              if (cfg_ptp_trap_local && (fp != 2) && is_ptp_l2) begin
                raw_mask = 3'b100;
              end else if (is_bcast) begin
                raw_mask = 3'b111;
              end else if (hit_dst) begin
                raw_mask = hit_mask;
              end else if (is_mcast) begin
                raw_mask = cfg_mcast_flood_en ? 3'b111 : 3'b000;
              end else begin
                raw_mask = cfg_uuc_flood_en ? 3'b111 : 3'b000;
              end

              // ST 2022-7 TX duplication: Port 2 frames targeting external PHY(s)
              phy_dup_mask = {1'b0,
                              cfg_port_link_up[1] & cfg_port_fwd_en[1],
                              cfg_port_link_up[0] & cfg_port_fwd_en[0]};
              if (cfg_st2022_7_dup_en && (fp == 2) && ((raw_mask & 3'b011) != 3'b000)) begin
                if (phy_dup_mask != 3'b000) begin
                  raw_mask = (raw_mask & 3'b100) | phy_dup_mask;
                end
              end

              // Apply split-horizon loop prevention and port forwarding enables
              raw_mask = raw_mask & ~self_bit & cfg_port_fwd_en;

              // ST 2022-7 RX active-port gating toward internal Port 2
              rx_port_allowed = 1'b1;
              if (fp == 0 && (cfg_st2022_7_rx_mode == 2'b10)) begin
                rx_port_allowed = 1'b0;
              end else if (fp == 1 && (cfg_st2022_7_rx_mode == 2'b01)) begin
                rx_port_allowed = 1'b0;
              end
              if (!rx_port_allowed) begin
                raw_mask = raw_mask & ~3'b100;
              end

              if (raw_mask == 3'b000) begin
                rx_eop_drop_filt[fp] = 1'b1;
              end else begin
                rx_eop_ok[fp]   = 1'b1;
                rx_fwd_mask[fp] = raw_mask;
                if (cfg_st2022_7_dup_en && (fp == 2) && (raw_mask[1:0] == 2'b11)) begin
                  rx_eop_dup_p2 = 1'b1;
                end
              end
            end
          end
        end
      end
    end
  end

  // Egress round-robin candidate selection (strictly excludes self e)
  logic [2:0] arb_grant;
  logic [1:0] arb_src [0:2];

  integer ae;
  logic [1:0] cand0, cand1;
  always @* begin
    for (ae = 0; ae < 3; ae = ae + 1) begin
      arb_grant[ae] = 1'b0;
      arb_src[ae]   = 2'd0;
      case (ae)
        0:       begin cand0 = 2'd1; cand1 = 2'd2; end
        1:       begin cand0 = 2'd0; cand1 = 2'd2; end
        default: begin cand0 = 2'd0; cand1 = 2'd1; end
      endcase
      if (!tx_active[ae]) begin
        if (!rr_ptr[ae]) begin
          if (ing_full[cand0] && ing_pending_mask[cand0][ae]) begin
            arb_grant[ae] = 1'b1;
            arb_src[ae]   = cand0;
          end else if (ing_full[cand1] && ing_pending_mask[cand1][ae]) begin
            arb_grant[ae] = 1'b1;
            arb_src[ae]   = cand1;
          end
        end else begin
          if (ing_full[cand1] && ing_pending_mask[cand1][ae]) begin
            arb_grant[ae] = 1'b1;
            arb_src[ae]   = cand1;
          end else if (ing_full[cand0] && ing_pending_mask[cand0][ae]) begin
            arb_grant[ae] = 1'b1;
            arb_src[ae]   = cand0;
          end
        end
      end
    end
  end

  // Dynamic SA learning lookup (single-port priority: Port 0 > Port 1 > Port 2)
  logic        learn_fire;
  logic [1:0]  learn_port;
  logic [47:0] learn_mac;
  logic        learn_hit;
  logic [IDX_W-1:0] learn_hit_idx;
  logic        learn_free;
  logic [IDX_W-1:0] learn_free_idx;

  integer lk;
  always @* begin
    learn_fire = 1'b0;
    learn_port = 2'd0;
    learn_mac  = 48'd0;
    if (cfg_learn_en) begin
      if (rx_eop_ok[0] && !rx_eff_src[0][40]) begin
        learn_fire = 1'b1; learn_port = 2'd0; learn_mac = rx_eff_src[0];
      end else if (rx_eop_ok[1] && !rx_eff_src[1][40]) begin
        learn_fire = 1'b1; learn_port = 2'd1; learn_mac = rx_eff_src[1];
      end else if (rx_eop_ok[2] && !rx_eff_src[2][40]) begin
        learn_fire = 1'b1; learn_port = 2'd2; learn_mac = rx_eff_src[2];
      end
    end

    learn_hit      = 1'b0;
    learn_hit_idx  = '0;
    learn_free     = 1'b0;
    learn_free_idx = '0;
    for (lk = 0; lk < int'(FDB_ENTRIES); lk = lk + 1) begin
      if (!learn_hit && fdb_valid[lk] && (fdb_mac[lk] == learn_mac)) begin
        learn_hit     = 1'b1;
        learn_hit_idx = IDX_W'(lk);
      end
      if (!learn_free && !fdb_valid[lk]) begin
        learn_free     = 1'b1;
        learn_free_idx = IDX_W'(lk);
      end
    end
  end

  // Unreset frame buffer writes (BRAM-friendly, zero X leak because tx_axis_tdata
  // is gated to 8'd0 whenever tx_active == 0)
  always @(posedge clk) begin
    if (rx_byte_accept[0]) begin
      if (!ing_in_frame[0]) begin
        ing_mem_0[0] <= rx_axis_tdata[7:0];
      end else if (ing_wr_len[0] < MAX_LEN) begin
        ing_mem_0[ing_wr_len[0]] <= rx_axis_tdata[7:0];
      end
    end
    if (rx_byte_accept[1]) begin
      if (!ing_in_frame[1]) begin
        ing_mem_1[0] <= rx_axis_tdata[15:8];
      end else if (ing_wr_len[1] < MAX_LEN) begin
        ing_mem_1[ing_wr_len[1]] <= rx_axis_tdata[15:8];
      end
    end
    if (rx_byte_accept[2]) begin
      if (!ing_in_frame[2]) begin
        ing_mem_2[0] <= rx_axis_tdata[23:16];
      end else if (ing_wr_len[2] < MAX_LEN) begin
        ing_mem_2[ing_wr_len[2]] <= rx_axis_tdata[23:16];
      end
    end
  end

  // Combinational next pending masks after TX completions
  logic [2:0] next_pend [0:2];
  integer np_i;
  always @* begin
    for (np_i = 0; np_i < 3; np_i = np_i + 1) begin
      next_pend[np_i] = ing_pending_mask[np_i] & ~tx_done_by_src[np_i];
    end
  end

  // Main sequential switch state
  integer si;
  always @(posedge clk) begin
    if (rst) begin
      fdb_valid      <= '0;
      fdb_static     <= '0;
      fdb_rr_ptr     <= '0;
      for (si = 0; si < int'(FDB_ENTRIES); si = si + 1) begin
        fdb_mac[si]       <= 48'd0;
        fdb_port_mask[si] <= 3'b000;
      end

      ing_full      <= 3'b000;
      ing_in_frame  <= 3'b000;
      ing_drop_busy <= 3'b000;
      ing_err_seen  <= 3'b000;
      ing_ovf_seen  <= 3'b000;
      tx_active     <= 3'b000;
      rr_ptr        <= 3'b000;
      st2022_7_dup_r <= '0;

      for (si = 0; si < 3; si = si + 1) begin
        ing_wr_len[si]       <= '0;
        ing_frame_len[si]    <= '0;
        ing_pending_mask[si] <= 3'b000;
        ing_dst_mac[si]      <= 48'd0;
        ing_src_mac[si]      <= 48'd0;
        ing_eth_type[si]     <= 16'd0;
        rx_ok_r[si]          <= '0;
        tx_ok_r[si]          <= '0;
        drop_err_r[si]       <= '0;
        drop_runt_r[si]      <= '0;
        drop_ovf_r[si]       <= '0;
        drop_filter_r[si]    <= '0;
        drop_busy_r[si]      <= '0;
        tx_src_port[si]      <= 2'd0;
        tx_rd_idx[si]        <= '0;
      end
    end else begin
      // FDB update (managed write has priority over dynamic learning)
      if (fdb_wr_en) begin
        fdb_valid[fdb_wr_idx]     <= fdb_wr_valid;
        fdb_static[fdb_wr_idx]    <= fdb_wr_static;
        fdb_mac[fdb_wr_idx]       <= fdb_wr_mac;
        fdb_port_mask[fdb_wr_idx] <= fdb_wr_port_mask;
      end else if (learn_fire) begin
        if (learn_hit) begin
          if (!fdb_static[learn_hit_idx]) begin
            fdb_port_mask[learn_hit_idx] <= 3'b001 << learn_port;
          end
        end else if (learn_free) begin
          fdb_valid[learn_free_idx]     <= 1'b1;
          fdb_static[learn_free_idx]    <= 1'b0;
          fdb_mac[learn_free_idx]       <= learn_mac;
          fdb_port_mask[learn_free_idx] <= 3'b001 << learn_port;
        end else if (!fdb_static[fdb_rr_ptr]) begin
          fdb_valid[fdb_rr_ptr]     <= 1'b1;
          fdb_static[fdb_rr_ptr]    <= 1'b0;
          fdb_mac[fdb_rr_ptr]       <= learn_mac;
          fdb_port_mask[fdb_rr_ptr] <= 3'b001 << learn_port;
          if (fdb_rr_ptr == IDX_W'(FDB_ENTRIES - 1)) begin
            fdb_rr_ptr <= '0;
          end else begin
            fdb_rr_ptr <= fdb_rr_ptr + IDX_W'(1);
          end
        end else begin
          if (fdb_rr_ptr == IDX_W'(FDB_ENTRIES - 1)) begin
            fdb_rr_ptr <= '0;
          end else begin
            fdb_rr_ptr <= fdb_rr_ptr + IDX_W'(1);
          end
        end
      end

      // Per-source pending-mask release on TX completions
      for (si = 0; si < 3; si = si + 1) begin
        if (ing_full[si] && (tx_done_by_src[si] != 3'b000)) begin
          ing_pending_mask[si] <= next_pend[si];
          if (next_pend[si] == 3'b000) begin
            ing_full[si] <= 1'b0;
          end
        end
      end

      // ST 2022-7 duplication counter
      if (rx_eop_dup_p2) begin
        st2022_7_dup_r <= sat_inc(st2022_7_dup_r);
      end

      // Per-port ingress state machine
      for (si = 0; si < 3; si = si + 1) begin
        if (rx_fire[si]) begin
          if (!ing_in_frame[si] && ing_full[si]) begin
            // Busy drop (only reachable when cfg_rx_drop_on_busy == 1)
            if (rx_eop_drop_busy[si]) begin
              ing_drop_busy[si] <= 1'b0;
              drop_busy_r[si]   <= sat_inc(drop_busy_r[si]);
            end else begin
              ing_drop_busy[si] <= 1'b1;
            end
          end else if (ing_drop_busy[si]) begin
            if (rx_eop_drop_busy[si]) begin
              ing_drop_busy[si] <= 1'b0;
              drop_busy_r[si]   <= sat_inc(drop_busy_r[si]);
            end
          end else begin
            // Active frame write
            if (!ing_in_frame[si]) begin
              ing_err_seen[si] <= rx_axis_tuser[si];
              ing_ovf_seen[si] <= 1'b0;
              ing_dst_mac[si]  <= rx_eff_dst[si];
              ing_src_mac[si]  <= rx_eff_src[si];
              ing_eth_type[si] <= rx_eff_eth[si];
            end else begin
              if (rx_axis_tuser[si]) begin
                ing_err_seen[si] <= 1'b1;
              end
              if (ing_wr_len[si] >= MAX_LEN) begin
                ing_ovf_seen[si] <= 1'b1;
              end
              ing_dst_mac[si]  <= rx_eff_dst[si];
              ing_src_mac[si]  <= rx_eff_src[si];
              ing_eth_type[si] <= rx_eff_eth[si];
            end

            if (rx_axis_tlast[si]) begin
              ing_in_frame[si] <= 1'b0;
              ing_wr_len[si]   <= '0;
              ing_err_seen[si] <= 1'b0;
              ing_ovf_seen[si] <= 1'b0;

              if (rx_eop_drop_err[si]) begin
                drop_err_r[si] <= sat_inc(drop_err_r[si]);
              end else if (rx_eop_drop_ovf[si]) begin
                drop_ovf_r[si] <= sat_inc(drop_ovf_r[si]);
              end else if (rx_eop_drop_runt[si]) begin
                drop_runt_r[si] <= sat_inc(drop_runt_r[si]);
              end else if (rx_eop_drop_filt[si]) begin
                drop_filter_r[si] <= sat_inc(drop_filter_r[si]);
              end else if (rx_eop_ok[si]) begin
                ing_full[si]         <= 1'b1;
                ing_frame_len[si]    <= ing_in_frame[si] ? (ing_wr_len[si] + LEN_W'(1)) : LEN_W'(1);
                ing_pending_mask[si] <= rx_fwd_mask[si];
                rx_ok_r[si]          <= sat_inc(rx_ok_r[si]);
              end
            end else begin
              ing_in_frame[si] <= 1'b1;
              if (!ing_in_frame[si]) begin
                ing_wr_len[si] <= LEN_W'(1);
              end else if (ing_wr_len[si] < MAX_LEN) begin
                ing_wr_len[si] <= ing_wr_len[si] + LEN_W'(1);
              end
            end
          end
        end
      end

      // Per-egress arbitration & TX byte pump
      for (si = 0; si < 3; si = si + 1) begin
        if (arb_grant[si]) begin
          tx_active[si]   <= 1'b1;
          tx_src_port[si] <= arb_src[si];
          tx_rd_idx[si]   <= '0;
          rr_ptr[si]      <= ~rr_ptr[si];
        end else if (tx_fire[si]) begin
          if (tx_done[si]) begin
            tx_active[si] <= 1'b0;
            tx_rd_idx[si] <= '0;
            tx_ok_r[si]   <= sat_inc(tx_ok_r[si]);
          end else begin
            tx_rd_idx[si] <= tx_rd_idx[si] + LEN_W'(1);
          end
        end
      end
    end
  end

  // Pack counter outputs
  genvar pg;
  generate
    for (pg = 0; pg < 3; pg = pg + 1) begin : g_pack_cnts
      assign rx_ok_cnt[pg*CNT_W +: CNT_W]       = rx_ok_r[pg];
      assign tx_ok_cnt[pg*CNT_W +: CNT_W]       = tx_ok_r[pg];
      assign drop_err_cnt[pg*CNT_W +: CNT_W]    = drop_err_r[pg];
      assign drop_runt_cnt[pg*CNT_W +: CNT_W]   = drop_runt_r[pg];
      assign drop_ovf_cnt[pg*CNT_W +: CNT_W]    = drop_ovf_r[pg];
      assign drop_filter_cnt[pg*CNT_W +: CNT_W] = drop_filter_r[pg];
      assign drop_busy_cnt[pg*CNT_W +: CNT_W]   = drop_busy_r[pg];
    end
  endgenerate
  assign st2022_7_dup_cnt = st2022_7_dup_r;

  // =========================================================================
  // 6x Per-Port Hardware PTPv2 Timestampers (RX & TX on Ports 0, 1, 2)
  // =========================================================================
  genvar pt;
  generate
    if (ENABLE_PTP_TS != 0) begin : g_ptp_en
      for (pt = 0; pt < 3; pt = pt + 1) begin : g_ptp_ts
        ptp_hw_timestamper #(
          .CNT_W(CNT_W)
        ) u_rx_ts (
          .clk(clk),
          .rst(rst),
          .ptp_time_in(ptp_time_in),
          .cfg_domain_filter_en(cfg_domain_filter_en),
          .cfg_ptp_domain(cfg_ptp_domain),
          .s_axis_tdata(rx_axis_tdata[pt*8 +: 8]),
          .s_axis_tvalid(rx_axis_tvalid[pt]),
          .s_axis_tready(rx_axis_tready[pt]),
          .s_axis_tlast(rx_axis_tlast[pt]),
          .s_axis_tuser(rx_axis_tuser[pt]),
          .ts_valid(ptp_rx_ts_valid[pt]),
          .ts_hw_value(ptp_rx_ts_hw_value[pt*80 +: 80]),
          .ts_msg_type(ptp_rx_ts_msg_type[pt*4 +: 4]),
          .ts_seq_id(ptp_rx_ts_seq_id[pt*16 +: 16]),
          .ts_domain(ptp_rx_ts_domain[pt*8 +: 8]),
          .ts_is_l4(ptp_rx_ts_is_l4[pt]),
          .ts_two_step(ptp_rx_ts_two_step[pt]),
          .ts_corr_q16(ptp_rx_ts_corr_q16[pt*64 +: 64]),
          .ts_body_sec(ptp_rx_ts_body_sec[pt*48 +: 48]),
          .ts_body_ns(ptp_rx_ts_body_ns[pt*32 +: 32]),
          .ts_clock_id(ptp_rx_ts_clock_id[pt*64 +: 64]),
          .ts_port_num(ptp_rx_ts_port_num[pt*16 +: 16]),
          .ts_event_cnt(ptp_rx_ts_event_cnt[pt*CNT_W +: CNT_W]),
          .ts_err_cnt(ptp_rx_ts_err_cnt[pt*CNT_W +: CNT_W])
        );

        ptp_hw_timestamper #(
          .CNT_W(CNT_W)
        ) u_tx_ts (
          .clk(clk),
          .rst(rst),
          .ptp_time_in(ptp_time_in),
          .cfg_domain_filter_en(cfg_domain_filter_en),
          .cfg_ptp_domain(cfg_ptp_domain),
          .s_axis_tdata(tx_axis_tdata[pt*8 +: 8]),
          .s_axis_tvalid(tx_axis_tvalid[pt]),
          .s_axis_tready(tx_axis_tready[pt]),
          .s_axis_tlast(tx_axis_tlast[pt]),
          .s_axis_tuser(1'b0),
          .ts_valid(ptp_tx_ts_valid[pt]),
          .ts_hw_value(ptp_tx_ts_hw_value[pt*80 +: 80]),
          .ts_msg_type(ptp_tx_ts_msg_type[pt*4 +: 4]),
          .ts_seq_id(ptp_tx_ts_seq_id[pt*16 +: 16]),
          .ts_domain(ptp_tx_ts_domain[pt*8 +: 8]),
          .ts_is_l4(ptp_tx_ts_is_l4[pt]),
          .ts_two_step(ptp_tx_ts_two_step[pt]),
          .ts_corr_q16(ptp_tx_ts_corr_q16[pt*64 +: 64]),
          .ts_body_sec(ptp_tx_ts_body_sec[pt*48 +: 48]),
          .ts_body_ns(ptp_tx_ts_body_ns[pt*32 +: 32]),
          .ts_clock_id(ptp_tx_ts_clock_id[pt*64 +: 64]),
          .ts_port_num(ptp_tx_ts_port_num[pt*16 +: 16]),
          .ts_event_cnt(ptp_tx_ts_event_cnt[pt*CNT_W +: CNT_W]),
          .ts_err_cnt(ptp_tx_ts_err_cnt[pt*CNT_W +: CNT_W])
        );
      end
    end else begin : g_ptp_off
      assign ptp_rx_ts_valid     = 3'b000;
      assign ptp_rx_ts_hw_value  = '0;
      assign ptp_rx_ts_msg_type  = '0;
      assign ptp_rx_ts_seq_id    = '0;
      assign ptp_rx_ts_domain    = '0;
      assign ptp_rx_ts_is_l4     = 3'b000;
      assign ptp_rx_ts_two_step  = 3'b000;
      assign ptp_rx_ts_corr_q16  = '0;
      assign ptp_rx_ts_body_sec  = '0;
      assign ptp_rx_ts_body_ns   = '0;
      assign ptp_rx_ts_clock_id  = '0;
      assign ptp_rx_ts_port_num  = '0;
      assign ptp_rx_ts_event_cnt = '0;
      assign ptp_rx_ts_err_cnt   = '0;

      assign ptp_tx_ts_valid     = 3'b000;
      assign ptp_tx_ts_hw_value  = '0;
      assign ptp_tx_ts_msg_type  = '0;
      assign ptp_tx_ts_seq_id    = '0;
      assign ptp_tx_ts_domain    = '0;
      assign ptp_tx_ts_is_l4     = 3'b000;
      assign ptp_tx_ts_two_step  = 3'b000;
      assign ptp_tx_ts_corr_q16  = '0;
      assign ptp_tx_ts_body_sec  = '0;
      assign ptp_tx_ts_body_ns   = '0;
      assign ptp_tx_ts_clock_id  = '0;
      assign ptp_tx_ts_port_num  = '0;
      assign ptp_tx_ts_event_cnt = '0;
      assign ptp_tx_ts_err_cnt   = '0;
    end
  endgenerate

  // =========================================================================
  // IEEE 1588-2008 Offset Estimator -> fpga/rtl/ptp_vcxo_pi_servo.sv
  //   offset = ((t2 - t1 - corr_sync - corr_fu) - (t4 - t3 - corr_dresp)) / 2
  //   delay  = ((t2 - t1 - corr_sync - corr_fu) + (t4 - t3 - corr_dresp)) / 2
  // =========================================================================
  logic [1:0] sp;
  assign sp = (cfg_ptp_servo_port == 2'd3) ? 2'd0 : cfg_ptp_servo_port;

  logic        s_rx_valid, s_tx_valid;
  logic [79:0] s_rx_hw, s_tx_hw;
  logic [3:0]  s_rx_type, s_tx_type;
  logic [15:0] s_rx_seq, s_tx_seq;
  logic [7:0]  s_rx_dom;
  logic        s_rx_two_step;
  logic signed [63:0] s_rx_corr;
  logic [47:0] s_rx_bsec;
  logic [31:0] s_rx_bns;
  logic [63:0] s_rx_cid;

  always @* begin
    case (sp)
      2'd0: begin
        s_rx_valid    = ptp_rx_ts_valid[0];
        s_rx_hw       = ptp_rx_ts_hw_value[79:0];
        s_rx_type     = ptp_rx_ts_msg_type[3:0];
        s_rx_seq      = ptp_rx_ts_seq_id[15:0];
        s_rx_dom      = ptp_rx_ts_domain[7:0];
        s_rx_two_step = ptp_rx_ts_two_step[0];
        s_rx_corr     = $signed(ptp_rx_ts_corr_q16[63:0]);
        s_rx_bsec     = ptp_rx_ts_body_sec[47:0];
        s_rx_bns      = ptp_rx_ts_body_ns[31:0];
        s_rx_cid      = ptp_rx_ts_clock_id[63:0];
        s_tx_valid    = ptp_tx_ts_valid[0];
        s_tx_hw       = ptp_tx_ts_hw_value[79:0];
        s_tx_type     = ptp_tx_ts_msg_type[3:0];
        s_tx_seq      = ptp_tx_ts_seq_id[15:0];
      end
      2'd1: begin
        s_rx_valid    = ptp_rx_ts_valid[1];
        s_rx_hw       = ptp_rx_ts_hw_value[159:80];
        s_rx_type     = ptp_rx_ts_msg_type[7:4];
        s_rx_seq      = ptp_rx_ts_seq_id[31:16];
        s_rx_dom      = ptp_rx_ts_domain[15:8];
        s_rx_two_step = ptp_rx_ts_two_step[1];
        s_rx_corr     = $signed(ptp_rx_ts_corr_q16[127:64]);
        s_rx_bsec     = ptp_rx_ts_body_sec[95:48];
        s_rx_bns      = ptp_rx_ts_body_ns[63:32];
        s_rx_cid      = ptp_rx_ts_clock_id[127:64];
        s_tx_valid    = ptp_tx_ts_valid[1];
        s_tx_hw       = ptp_tx_ts_hw_value[159:80];
        s_tx_type     = ptp_tx_ts_msg_type[7:4];
        s_tx_seq      = ptp_tx_ts_seq_id[31:16];
      end
      default: begin
        s_rx_valid    = ptp_rx_ts_valid[2];
        s_rx_hw       = ptp_rx_ts_hw_value[239:160];
        s_rx_type     = ptp_rx_ts_msg_type[11:8];
        s_rx_seq      = ptp_rx_ts_seq_id[47:32];
        s_rx_dom      = ptp_rx_ts_domain[23:16];
        s_rx_two_step = ptp_rx_ts_two_step[2];
        s_rx_corr     = $signed(ptp_rx_ts_corr_q16[191:128]);
        s_rx_bsec     = ptp_rx_ts_body_sec[143:96];
        s_rx_bns      = ptp_rx_ts_body_ns[95:64];
        s_rx_cid      = ptp_rx_ts_clock_id[191:128];
        s_tx_valid    = ptp_tx_ts_valid[2];
        s_tx_hw       = ptp_tx_ts_hw_value[239:160];
        s_tx_type     = ptp_tx_ts_msg_type[11:8];
        s_tx_seq      = ptp_tx_ts_seq_id[47:32];
      end
    endcase
  end

  logic        sync_pending;
  logic [79:0] sync_t2;
  logic [15:0] sync_seq;
  logic [7:0]  sync_dom;
  logic [63:0] sync_cid;
  logic signed [63:0] sync_corr_q16;

  logic        m2s_valid;
  logic signed [31:0] m2s_ns;

  logic        dreq_pending;
  logic [79:0] dreq_t3;
  logic [15:0] dreq_seq;

  logic        gm_seen;

  logic signed [33:0] raw_m2s_c, raw_s2m_c;
  logic               corr_frac_carry_c;
  logic signed [47:0] tot_corr_ns_c, dresp_corr_ns_c;
  logic signed [31:0] s2m_ns_c;
  logic signed [31:0] off_half_c, dly_half_c;

  always @* begin
    corr_frac_carry_c = (sync_corr_q16[15:0] > ~s_rx_corr[15:0]);
    tot_corr_ns_c     = $signed(sync_corr_q16[63:16]) + $signed(s_rx_corr[63:16]) +
                        $signed({47'd0, corr_frac_carry_c});
    dresp_corr_ns_c   = $signed(s_rx_corr[63:16]);
    raw_m2s_c         = 34'sd0;
    raw_s2m_c         = ts_diff_clamped_ns(s_rx_bsec, s_rx_bns, dreq_t3[79:32], dreq_t3[31:0]);
    if (s_rx_type == 4'h0) begin
      raw_m2s_c = ts_diff_clamped_ns(s_rx_hw[79:32], s_rx_hw[31:0], s_rx_bsec, s_rx_bns);
    end else begin
      raw_m2s_c = ts_diff_clamped_ns(sync_t2[79:32], sync_t2[31:0], s_rx_bsec, s_rx_bns);
    end
    s2m_ns_c   = sub_corr_clamped(raw_s2m_c, dresp_corr_ns_c);
    off_half_c = half_diff_s32(m2s_ns, s2m_ns_c);
    dly_half_c = half_sum_s32(m2s_ns, s2m_ns_c);
  end

  always @(posedge clk) begin
    if (rst) begin
      sync_pending          <= 1'b0;
      sync_t2               <= 80'd0;
      sync_seq              <= 16'd0;
      sync_dom              <= 8'd0;
      sync_cid              <= 64'd0;
      sync_corr_q16         <= 64'sd0;
      m2s_valid             <= 1'b0;
      m2s_ns                <= 32'sd0;
      dreq_pending          <= 1'b0;
      dreq_t3               <= 80'd0;
      dreq_seq              <= 16'd0;
      gm_seen               <= 1'b0;
      servo_sample_valid    <= 1'b0;
      servo_phase_err_ns    <= 32'sd0;
      servo_path_delay_ns   <= 32'sd0;
      servo_gm_switch_pulse <= 1'b0;
      servo_gm_clock_id     <= 64'd0;
    end else begin
      servo_sample_valid    <= 1'b0;
      servo_gm_switch_pulse <= 1'b0;

      // Process RX Sync / Follow_Up / Delay_Resp on selected servo port
      if (s_rx_valid) begin
        case (s_rx_type)
          4'h0: begin // Sync
            if (!s_rx_two_step) begin
              // 1-step Sync: originTimestamp valid immediately
              sync_pending <= 1'b0;
              m2s_valid    <= 1'b1;
              m2s_ns       <= sub_corr_clamped(raw_m2s_c, s_rx_corr[63:16]);
              if (gm_seen && (s_rx_cid != servo_gm_clock_id)) begin
                servo_gm_switch_pulse <= 1'b1;
                dreq_pending          <= 1'b0;
              end
              gm_seen           <= 1'b1;
              servo_gm_clock_id <= s_rx_cid;
            end else begin
              // 2-step Sync: latch t2 and wait for Follow_Up
              sync_pending  <= 1'b1;
              sync_t2       <= s_rx_hw;
              sync_seq      <= s_rx_seq;
              sync_dom      <= s_rx_dom;
              sync_cid      <= s_rx_cid;
              sync_corr_q16 <= s_rx_corr;
            end
          end

          4'h8: begin // Follow_Up
            if (sync_pending &&
                (s_rx_seq == sync_seq) &&
                (s_rx_dom == sync_dom) &&
                (s_rx_cid == sync_cid)) begin
              sync_pending <= 1'b0;
              m2s_valid    <= 1'b1;
              m2s_ns       <= sub_corr_clamped(raw_m2s_c, tot_corr_ns_c);
              if (gm_seen && (s_rx_cid != servo_gm_clock_id)) begin
                servo_gm_switch_pulse <= 1'b1;
                dreq_pending          <= 1'b0;
              end
              gm_seen           <= 1'b1;
              servo_gm_clock_id <= s_rx_cid;
            end
          end

          4'h9: begin // Delay_Resp
            if (dreq_pending && m2s_valid && (s_rx_seq == dreq_seq)) begin
              dreq_pending        <= 1'b0;
              servo_sample_valid  <= 1'b1;
              servo_phase_err_ns  <= off_half_c;
              servo_path_delay_ns <= dly_half_c;
            end
          end

          default: ;
        endcase
      end

      // Latch TX Delay_Req hardware timestamp (t3) (priority over stale Delay_Resp)
      if (s_tx_valid && (s_tx_type == 4'h1)) begin
        dreq_pending <= 1'b1;
        dreq_t3      <= s_tx_hw;
        dreq_seq     <= s_tx_seq;
      end
    end
  end

`ifdef FORMAL
  `include "eth_switch_3port_ptp_formal.sv"
`endif

endmodule

`default_nettype wire
