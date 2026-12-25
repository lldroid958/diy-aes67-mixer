// -----------------------------------------------------------------------------
// ptp_hw_timestamper -- Per-port IEEE 1588-2008 (PTPv2) hardware frame parser
// and SFD/SOF timestamp latch.
//
// Slice 2 of the FPGA RGMII / AES67 / 3-Port Switch critical path
// (ECO-001, GAP-01/GAP-03).
//
// Pure synthesizable SystemVerilog-2012, single clock domain `clk`, synchronous
// active-high `rst`. No vendor primitives, no initial blocks, no #delays,
// no `return` in functions, no `automatic` in unnamed for loops.
//
// Wire formats (mirrors tools/aes67_rtp_codec.py _PTP_HDR ">BBHBBhqI8sHHBb"):
//   L2 PTPv2 : DstMAC[6] SrcMAC[6] EtherType=0x88F7 PTPv2[44|54] (optional pad)
//   L4 PTPv2 : DstMAC[6] SrcMAC[6] EtherType=0x0800 IPv4(proto=17,unfrag,ihl>=5)
//              UDP(dst=319 event / 320 general) PTPv2[44|54]
//   PTPv2 supported messageTypes:
//     0x0 Sync       (len=44, L4 port=319)
//     0x1 Delay_Req  (len=44, L4 port=319)
//     0x8 Follow_Up  (len=44, L4 port=320)
//     0x9 Delay_Resp (len=54, L4 port=320)
//
// Timestamp point:
//   `ptp_time_in` ({sec[47:0], ns[31:0]}) is latched on the SOF byte transfer
//   (first accepted byte after frame idle, corresponding to MAC SFD/SOF edge).
//   `ts_valid` pulses for 1 cycle after `tlast` once header, length, port/type,
//   versionPTP==2, optional domain filter, ns<1e9, and !tuser all pass.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module ptp_hw_timestamper #(
  parameter int unsigned CNT_W = 16  // saturating counter width >= 4
) (
  input  wire logic        clk,
  input  wire logic        rst,

  // Free-running IEEE 1588-2008 hardware clock: {sec[47:0], ns[31:0]}
  input  wire logic [79:0] ptp_time_in,

  // Domain filter control
  input  wire logic        cfg_domain_filter_en,
  input  wire logic [7:0]  cfg_ptp_domain,

  // Passive AXI-Stream byte tap (sniffs accepted bytes: tvalid && tready)
  input  wire logic [7:0]  s_axis_tdata,
  input  wire logic        s_axis_tvalid,
  input  wire logic        s_axis_tready,
  input  wire logic        s_axis_tlast,
  input  wire logic        s_axis_tuser,

  // Validated PTPv2 timestamp pulse & parsed metadata
  output      logic        ts_valid,
  output      logic [79:0] ts_hw_value,
  output      logic [3:0]  ts_msg_type,
  output      logic [15:0] ts_seq_id,
  output      logic [7:0]  ts_domain,
  output      logic        ts_is_l4,
  output      logic        ts_two_step,
  output      logic signed [63:0] ts_corr_q16,
  output      logic [47:0] ts_body_sec,
  output      logic [31:0] ts_body_ns,
  output      logic [63:0] ts_clock_id,
  output      logic [15:0] ts_port_num,

  // Saturating telemetry counters
  output      logic [CNT_W-1:0] ts_event_cnt,
  output      logic [CNT_W-1:0] ts_err_cnt
);

  localparam logic [CNT_W-1:0] CNT_MAX = {CNT_W{1'b1}};

  localparam logic [1:0] MODE_HDR    = 2'd0;
  localparam logic [1:0] MODE_IPV4   = 2'd1;
  localparam logic [1:0] MODE_PTP    = 2'd2;
  localparam logic [1:0] MODE_IGNORE = 2'd3;

  localparam logic [15:0] ETH_TYPE_PTP  = 16'h88F7;
  localparam logic [15:0] ETH_TYPE_IPV4 = 16'h0800;
  localparam logic [15:0] UDP_PORT_EVT  = 16'd319;
  localparam logic [15:0] UDP_PORT_GEN  = 16'd320;
  localparam logic [31:0] NS_PER_SEC    = 32'd1000000000;

  generate
    if (CNT_W < 4) begin : g_bad_params
      ptp_hw_timestamper_invalid_parameters u_bad_params();
    end
  endgenerate

  function automatic logic [CNT_W-1:0] sat_inc(input logic [CNT_W-1:0] v);
    begin
      sat_inc = (v == CNT_MAX) ? CNT_MAX : (v + CNT_W'(1));
    end
  endfunction

  function automatic logic is_supported_ptp_type(input logic [3:0] mtype);
    begin
      is_supported_ptp_type = (mtype == 4'h0) || (mtype == 4'h1) ||
                              (mtype == 4'h8) || (mtype == 4'h9);
    end
  endfunction

  logic        fire;
  assign fire = s_axis_tvalid && s_axis_tready;

  // Parser state registers
  logic        in_frame;
  logic [7:0]  byte_cnt;
  logic [1:0]  mode;
  logic        err_seen;
  logic        ptp_cand_seen;
  logic        is_l4;
  logic        udp_is_event;
  logic [7:0]  udp_off;
  logic [7:0]  ptp_off;
  logic [7:0]  ip_hdr_bytes;
  logic [7:0]  eth_hi;
  logic [7:0]  tmp_hi;
  logic [15:0] ip_tot_len;
  logic [15:0] udp_len;

  // Latched SOF timestamp and parsed PTP fields
  logic [79:0] sof_ts;
  logic [3:0]  msg_type;
  logic [3:0]  msg_ver;
  logic [15:0] msg_len;
  logic [7:0]  msg_domain;
  logic        msg_two_step;
  logic [63:0] msg_corr;
  logic [63:0] msg_clock_id;
  logic [15:0] msg_port_num;
  logic [15:0] msg_seq_id;
  logic [47:0] msg_body_sec;
  logic [31:0] msg_body_ns;

  // Combinational byte offset helpers for current accepted byte
  logic [7:0]  cur_idx;
  logic [7:0]  rel_udp;
  logic [7:0]  rel_ptp;
  logic [15:0] eth_type_word;
  logic [15:0] udp_dst_word;
  logic [15:0] udp_len_word;
  logic [15:0] exp_msg_len;
  logic [15:0] exp_udp_len;
  logic [15:0] exp_ip_len;
  logic [7:0]  ptp_len_at_eop;
  logic [31:0] body_ns_eff;
  logic        l4_port_ok;
  logic        domain_ok;
  logic        eop_err_any;
  logic        eop_valid;
  logic        eop_ptp_fail;

  assign cur_idx       = in_frame ? byte_cnt : 8'd0;
  assign rel_udp       = cur_idx - udp_off;
  assign rel_ptp       = cur_idx - ptp_off;
  assign eth_type_word = {eth_hi, s_axis_tdata};
  assign udp_dst_word  = {tmp_hi, s_axis_tdata};
  assign udp_len_word  = {tmp_hi, s_axis_tdata};

  assign exp_msg_len    = (msg_type == 4'h9) ? 16'd54 : 16'd44;
  assign exp_udp_len    = 16'd8 + exp_msg_len;
  assign exp_ip_len     = {8'd0, ip_hdr_bytes} + exp_udp_len;
  assign ptp_len_at_eop = (cur_idx >= ptp_off) ? (cur_idx - ptp_off + 8'd1) : 8'd0;
  assign body_ns_eff    = (mode == MODE_PTP && cur_idx >= ptp_off && rel_ptp == 8'd43) ?
                          {msg_body_ns[31:8], s_axis_tdata} : msg_body_ns;
  assign l4_port_ok     = (!is_l4) || ((!msg_type[3] && udp_is_event) ||
                                       (msg_type[3] && !udp_is_event));
  assign domain_ok      = (!cfg_domain_filter_en) || (msg_domain == cfg_ptp_domain);
  assign eop_err_any    = err_seen || s_axis_tuser;

  // Validate PTP frame at tlast (supports 2-byte L2 Ethernet min-frame pad)
  always @* begin
    eop_valid    = 1'b0;
    eop_ptp_fail = 1'b0;
    if (fire && s_axis_tlast) begin
      if (mode == MODE_PTP) begin
        if (!eop_err_any &&
            is_supported_ptp_type(msg_type) &&
            (msg_ver == 4'd2) &&
            (msg_len == exp_msg_len) &&
            (ptp_len_at_eop >= exp_msg_len[7:0]) &&
            l4_port_ok &&
            ((!is_l4) || ((udp_len == exp_udp_len) && (ip_tot_len == exp_ip_len))) &&
            (body_ns_eff < NS_PER_SEC)) begin
          if (domain_ok) begin
            eop_valid = 1'b1;
          end
        end else begin
          eop_ptp_fail = 1'b1;
        end
      end else if (ptp_cand_seen || ((cur_idx == 8'd13) && (eth_type_word == ETH_TYPE_PTP))) begin
        eop_ptp_fail = 1'b1;
      end
    end
  end

  always @(posedge clk) begin
    if (rst) begin
      in_frame      <= 1'b0;
      byte_cnt      <= 8'd0;
      mode          <= MODE_HDR;
      err_seen      <= 1'b0;
      ptp_cand_seen <= 1'b0;
      is_l4         <= 1'b0;
      udp_is_event  <= 1'b0;
      udp_off       <= 8'd34;
      ptp_off       <= 8'd14;
      ip_hdr_bytes  <= 8'd20;
      eth_hi        <= 8'd0;
      tmp_hi        <= 8'd0;
      ip_tot_len    <= 16'd0;
      udp_len       <= 16'd0;
      sof_ts        <= 80'd0;
      msg_type      <= 4'd0;
      msg_ver       <= 4'd0;
      msg_len       <= 16'd0;
      msg_domain    <= 8'd0;
      msg_two_step  <= 1'b0;
      msg_corr      <= 64'd0;
      msg_clock_id  <= 64'd0;
      msg_port_num  <= 16'd0;
      msg_seq_id    <= 16'd0;
      msg_body_sec  <= 48'd0;
      msg_body_ns   <= 32'd0;

      ts_valid      <= 1'b0;
      ts_hw_value   <= 80'd0;
      ts_msg_type   <= 4'd0;
      ts_seq_id     <= 16'd0;
      ts_domain     <= 8'd0;
      ts_is_l4      <= 1'b0;
      ts_two_step   <= 1'b0;
      ts_corr_q16   <= 64'sd0;
      ts_body_sec   <= 48'd0;
      ts_body_ns    <= 32'd0;
      ts_clock_id   <= 64'd0;
      ts_port_num   <= 16'd0;
      ts_event_cnt  <= '0;
      ts_err_cnt    <= '0;
    end else begin
      ts_valid <= 1'b0;

      if (fire) begin
        // SOF/SFD boundary latch on byte 0
        if (!in_frame) begin
          sof_ts        <= ptp_time_in;
          err_seen      <= s_axis_tuser;
          ptp_cand_seen <= 1'b0;
          is_l4         <= 1'b0;
          udp_is_event  <= 1'b0;
          mode          <= MODE_HDR;
          msg_type      <= 4'd0;
          msg_ver       <= 4'd0;
          msg_len       <= 16'd0;
          msg_domain    <= 8'd0;
          msg_two_step  <= 1'b0;
          msg_corr      <= 64'd0;
          msg_clock_id  <= 64'd0;
          msg_port_num  <= 16'd0;
          msg_seq_id    <= 16'd0;
          msg_body_sec  <= 48'd0;
          msg_body_ns   <= 32'd0;
          ip_tot_len    <= 16'd0;
          udp_len       <= 16'd0;
          udp_off       <= 8'd34;
          ptp_off       <= 8'd14;
          ip_hdr_bytes  <= 8'd20;
        end else if (s_axis_tuser) begin
          err_seen <= 1'b1;
        end

        // Header & payload parsing
        case (mode)
          MODE_HDR: begin
            if (cur_idx == 8'd12) begin
              eth_hi <= s_axis_tdata;
            end else if (cur_idx == 8'd13) begin
              if (eth_type_word == ETH_TYPE_PTP) begin
                mode          <= MODE_PTP;
                ptp_cand_seen <= 1'b1;
                is_l4         <= 1'b0;
                ptp_off       <= 8'd14;
              end else if (eth_type_word == ETH_TYPE_IPV4) begin
                mode <= MODE_IPV4;
              end else begin
                mode <= MODE_IGNORE;
              end
            end
          end

          MODE_IPV4: begin
            if (cur_idx == 8'd14) begin
              if ((s_axis_tdata[7:4] != 4'd4) || (s_axis_tdata[3:0] < 4'd5)) begin
                mode <= MODE_IGNORE;
              end else begin
                ip_hdr_bytes <= {2'b00, s_axis_tdata[3:0], 2'b00};
                udp_off      <= 8'd14 + {2'b00, s_axis_tdata[3:0], 2'b00};
              end
            end else if (cur_idx == 8'd16) begin
              ip_tot_len[15:8] <= s_axis_tdata;
            end else if (cur_idx == 8'd17) begin
              ip_tot_len[7:0] <= s_axis_tdata;
            end else if (cur_idx == 8'd20) begin
              // Reject fragmented IPv4 packets (MF=1 or frag_off[12:8]!=0)
              if (s_axis_tdata[5:0] != 6'd0) begin
                mode <= MODE_IGNORE;
              end
            end else if (cur_idx == 8'd21) begin
              if (s_axis_tdata != 8'd0) begin
                mode <= MODE_IGNORE;
              end
            end else if (cur_idx == 8'd23) begin
              if (s_axis_tdata != 8'd17) begin
                mode <= MODE_IGNORE;
              end
            end else if (cur_idx >= udp_off) begin
              case (rel_udp)
                8'd2: tmp_hi <= s_axis_tdata;
                8'd3: begin
                  if (udp_dst_word == UDP_PORT_EVT) begin
                    udp_is_event  <= 1'b1;
                    ptp_cand_seen <= 1'b1;
                  end else if (udp_dst_word == UDP_PORT_GEN) begin
                    udp_is_event  <= 1'b0;
                    ptp_cand_seen <= 1'b1;
                  end else begin
                    mode <= MODE_IGNORE;
                  end
                end
                8'd4: tmp_hi <= s_axis_tdata;
                8'd5: begin
                  udp_len <= udp_len_word;
                end
                8'd7: begin
                  mode    <= MODE_PTP;
                  is_l4   <= 1'b1;
                  ptp_off <= udp_off + 8'd8;
                end
                default: ;
              endcase
            end
          end

          MODE_PTP: begin
            case (rel_ptp)
              8'd0: begin
                msg_type <= s_axis_tdata[3:0];
                if (!is_supported_ptp_type(s_axis_tdata[3:0])) begin
                  // Non-timestamped PTPv2 message (e.g. Announce/Signaling/Mgmt)
                  ptp_cand_seen <= 1'b0;
                  mode          <= MODE_IGNORE;
                end else if (is_l4 &&
                             ((!s_axis_tdata[3] && !udp_is_event) ||
                              (s_axis_tdata[3] && udp_is_event))) begin
                  err_seen <= 1'b1;
                  mode     <= MODE_IGNORE;
                end
              end
              8'd1: begin
                msg_ver <= s_axis_tdata[3:0];
                if (s_axis_tdata[3:0] != 4'd2) begin
                  err_seen <= 1'b1;
                  mode     <= MODE_IGNORE;
                end
              end
              8'd2:  msg_len[15:8]       <= s_axis_tdata;
              8'd3:  msg_len[7:0]        <= s_axis_tdata;
              8'd4:  msg_domain          <= s_axis_tdata;
              8'd7:  msg_two_step        <= s_axis_tdata[1];
              8'd8:  msg_corr[63:56]     <= s_axis_tdata;
              8'd9:  msg_corr[55:48]     <= s_axis_tdata;
              8'd10: msg_corr[47:40]     <= s_axis_tdata;
              8'd11: msg_corr[39:32]     <= s_axis_tdata;
              8'd12: msg_corr[31:24]     <= s_axis_tdata;
              8'd13: msg_corr[23:16]     <= s_axis_tdata;
              8'd14: msg_corr[15:8]      <= s_axis_tdata;
              8'd15: msg_corr[7:0]       <= s_axis_tdata;
              8'd20: msg_clock_id[63:56] <= s_axis_tdata;
              8'd21: msg_clock_id[55:48] <= s_axis_tdata;
              8'd22: msg_clock_id[47:40] <= s_axis_tdata;
              8'd23: msg_clock_id[39:32] <= s_axis_tdata;
              8'd24: msg_clock_id[31:24] <= s_axis_tdata;
              8'd25: msg_clock_id[23:16] <= s_axis_tdata;
              8'd26: msg_clock_id[15:8]  <= s_axis_tdata;
              8'd27: msg_clock_id[7:0]   <= s_axis_tdata;
              8'd28: msg_port_num[15:8]  <= s_axis_tdata;
              8'd29: msg_port_num[7:0]   <= s_axis_tdata;
              8'd30: msg_seq_id[15:8]    <= s_axis_tdata;
              8'd31: msg_seq_id[7:0]     <= s_axis_tdata;
              8'd34: msg_body_sec[47:40] <= s_axis_tdata;
              8'd35: msg_body_sec[39:32] <= s_axis_tdata;
              8'd36: msg_body_sec[31:24] <= s_axis_tdata;
              8'd37: msg_body_sec[23:16] <= s_axis_tdata;
              8'd38: msg_body_sec[15:8]  <= s_axis_tdata;
              8'd39: msg_body_sec[7:0]   <= s_axis_tdata;
              8'd40: msg_body_ns[31:24]  <= s_axis_tdata;
              8'd41: msg_body_ns[23:16]  <= s_axis_tdata;
              8'd42: msg_body_ns[15:8]   <= s_axis_tdata;
              8'd43: msg_body_ns[7:0]    <= s_axis_tdata;
              default: ;
            endcase
          end

          default: ;
        endcase

        // Frame boundary update & timestamp emission
        if (s_axis_tlast) begin
          in_frame      <= 1'b0;
          byte_cnt      <= 8'd0;
          mode          <= MODE_HDR;
          err_seen      <= 1'b0;
          ptp_cand_seen <= 1'b0;

          if (eop_valid) begin
            ts_valid     <= 1'b1;
            ts_hw_value  <= sof_ts;
            ts_msg_type  <= msg_type;
            ts_seq_id    <= msg_seq_id;
            ts_domain    <= msg_domain;
            ts_is_l4     <= is_l4;
            ts_two_step  <= msg_two_step;
            ts_corr_q16  <= $signed(msg_corr);
            ts_body_sec  <= msg_body_sec;
            ts_body_ns   <= body_ns_eff;
            ts_clock_id  <= msg_clock_id;
            ts_port_num  <= msg_port_num;
            ts_event_cnt <= sat_inc(ts_event_cnt);
          end else if (eop_ptp_fail) begin
            ts_err_cnt <= sat_inc(ts_err_cnt);
          end
        end else begin
          in_frame <= 1'b1;
          if (!in_frame) begin
            byte_cnt <= 8'd1;
          end else if (byte_cnt != 8'd255) begin
            byte_cnt <= byte_cnt + 8'd1;
          end
        end
      end
    end
  end

`ifdef FORMAL
  `include "ptp_hw_timestamper_formal.sv"
`endif

endmodule

`default_nettype wire
