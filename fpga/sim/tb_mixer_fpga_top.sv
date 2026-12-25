// -----------------------------------------------------------------------------
// tb_mixer_fpga_top -- Standalone Icarus 12.0-compatible 4-state integration
// smoke testbench for fpga/rtl/mixer_fpga_top.sv (Slice 3).
//
// Proves end-to-end across the unified top-level:
//   1. Clean elaboration under `iverilog -g2012 -Wall`.
//   2. Reset recovery: X stimulus during active-high rst clears all control and
//      status outputs deterministically, plus mid-stream re-reset recovery.
//   3. Zero X/Z propagation on control/status outputs whenever rst === 0.
//   4. SPI Mode-0 control write & readback via spi_ctrl_bridge:
//        * 0x83 SCRATCH write + CRC8-verified readback
//        * regbank reg0 (LIVE_CTRL force_backup=1) + atomic commit ->
//          commit_applied + active_epoch == 1 + M3A active_is_backup check
//   5. PTPv2 HW timestamping + 2-step Sync/Follow_Up/Delay_Req/Delay_Resp
//      handshake through eth_switch_3port_ptp Port 0/2 -> ptp_vcxo_pi_servo
//      (verifies exact phase_err_ns, path_delay_ns, vcxo_dac_valid, dac_code).
//   6. AES67 RTP/L24 TX & RX handshakes through Port 2 Eth/IPv4/UDP encap/decap
//      and ST 2022-7 dual-port TX duplication (verifies IPv4 checksum, L24
//      payload, RX SSRC lock, priming, and exact audio recovery).
//   7. PCIe Gen2 x1 XDMA BAR0 v1.0 AXI4-Lite + C2H/H2C insert path handshake
//      (ABI_VERSION, GEOMETRY, CTRL.ENABLE, DOORBELL, C2H frame magic 0xA601,
//      H2C return, zero shim errors).
//   8. Open LVDS-EXP v1.0 loopback handshake (tx_lane_data -> rx_lane_data,
//      link_up, proto_compat, tx_oe, exact audio frame, zero CRC errors).
//
// Prints `TB_MIXER_FPGA_TOP: PASS` on exit 0.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_mixer_fpga_top;

  // Compact simulation parameters (all contract guards satisfied)
  localparam int unsigned M3A_NC      = 4;
  localparam int unsigned M3A_CPB     = 2;
  localparam int unsigned M3A_RAMP    = 4;
  localparam int unsigned M3A_HB_TO   = 64;
  localparam int unsigned M3A_REGS    = 32;
  localparam int unsigned M3A_EPOCH_W = 16;

  localparam int unsigned AES_CH      = 2;
  localparam int unsigned AES_SPP     = 2;
  localparam int unsigned AES_JB      = 4;
  localparam int unsigned AES_FILL_W  = $clog2(AES_JB + 1);
  localparam int unsigned AES_RTP_B   = 12 + AES_SPP * AES_CH * 3; // 24
  localparam int unsigned AES_ETH_B   = 42 + AES_RTP_B;            // 66

  localparam int unsigned SW_MAX_B    = 256;
  localparam int unsigned SW_MIN_B    = 60;
  localparam int unsigned SW_FDB      = 4;
  localparam int unsigned SW_IDX_W    = 2;
  localparam int unsigned CNT_W       = 16;

  localparam int unsigned PCIE_CH     = 4;
  localparam int unsigned PCIE_B      = 8;
  localparam int unsigned PCIE_L      = 20;
  localparam int unsigned PCIE_R      = 4;
  localparam int unsigned PCIE_NW     = PCIE_CH * PCIE_B; // 32

  localparam int unsigned LVDS_CH     = 4;
  localparam int unsigned LVDS_DIV    = 2;
  localparam int unsigned LVDS_FSYMS  = 64;
  localparam int unsigned LVDS_FSF    = 4;
  localparam int unsigned LVDS_LOCK   = 2;
  localparam int unsigned LVDS_CERR   = 2;

  localparam logic [47:0] AES_DST_MAC = 48'h01_00_5E_45_00_01;
  localparam logic [47:0] AES_SRC_MAC = 48'h02_AA_BB_CC_DD_01;
  localparam logic [31:0] AES_SRC_IP  = 32'hC0_A8_01_0A; // 192.168.1.10
  localparam logic [31:0] AES_DST_IP  = 32'hEF_45_00_01; // 239.69.0.1
  localparam logic [15:0] AES_SPORT   = 16'd5004;
  localparam logic [15:0] AES_DPORT   = 16'd5004;
  localparam logic [6:0]  AES_PT      = 7'd97;

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst = 1'b1;

  // ---- DUT signals ----------------------------------------------------------
  wire        m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out;
  logic       m3a_rx_sd_in = 1'bx;
  wire        m3a_frame_tick;
  logic [M3A_NC*24-1:0] unit_b_in = {(M3A_NC*24){1'bx}};
  logic       unit_b_ok = 1'bx;
  wire        active_is_backup, fault_latched;
  wire [2:0]  xfade_pos;
  logic       hard_mute = 1'bx, sat_clear = 1'bx;
  wire        sat_sticky, sat_any;
  wire [M3A_NC-1:0]    sat_flag, sat_strip;
  wire [M3A_NC*25-1:0] gr_meter;
  wire [31:0] m3a_rx_overrun_cnt, m3a_tx_underrun_cnt;

  logic       spi_sclk = 1'b0, spi_cs_n = 1'b1, spi_mosi = 1'b0;
  wire        spi_miso, spi_irq_n;
  logic       scene_recall = 1'b0;
  wire        commit_pending, commit_applied, shadow_dirty;
  wire [M3A_EPOCH_W-1:0] active_epoch;
  wire [15:0] drop_conflict_cnt;

  logic [15:0] eth_rx_axis_tdata  = 16'd0;
  logic [1:0]  eth_rx_axis_tvalid = 2'b00;
  wire  [1:0]  eth_rx_axis_tready;
  logic [1:0]  eth_rx_axis_tlast  = 2'b00;
  logic [1:0]  eth_rx_axis_tuser  = 2'b00;
  wire  [15:0] eth_tx_axis_tdata;
  wire  [1:0]  eth_tx_axis_tvalid;
  logic [1:0]  eth_tx_axis_tready = 2'b11;
  wire  [1:0]  eth_tx_axis_tlast;

  logic [7:0]  cpu_tx_axis_tdata  = 8'd0;
  logic        cpu_tx_axis_tvalid = 1'b0;
  wire         cpu_tx_axis_tready;
  logic        cpu_tx_axis_tlast  = 1'b0;
  logic        cpu_tx_axis_tuser  = 1'b0;
  wire  [7:0]  cpu_rx_axis_tdata;
  wire         cpu_rx_axis_tvalid;
  logic        cpu_rx_axis_tready = 1'b1;
  wire         cpu_rx_axis_tlast;

  logic [2:0]  cfg_sw_port_fwd_en      = 3'b111;
  logic [1:0]  cfg_sw_port_link_up     = 2'b11;
  logic        cfg_sw_rx_drop_on_busy  = 1'b0;
  logic        cfg_sw_learn_en         = 1'b1;
  logic        cfg_sw_uuc_flood_en     = 1'b1;
  logic        cfg_sw_mcast_flood_en   = 1'b1;
  logic        cfg_sw_ptp_trap_local   = 1'b1;
  logic        cfg_sw_domain_filter_en = 1'b0;
  logic [7:0]  cfg_sw_ptp_domain       = 8'd0;
  logic [1:0]  cfg_sw_ptp_servo_port   = 2'd0;
  logic        cfg_sw_st2022_7_dup_en  = 1'b1;
  logic [1:0]  cfg_sw_st2022_7_rx_mode = 2'b00;
  logic        fdb_wr_en               = 1'b0;
  logic [SW_IDX_W-1:0] fdb_wr_idx      = '0;
  logic        fdb_wr_valid            = 1'b0;
  logic [47:0] fdb_wr_mac              = 48'd0;
  logic [2:0]  fdb_wr_port_mask        = 3'b000;
  logic        fdb_wr_static           = 1'b0;
  wire [3*CNT_W-1:0] sw_rx_ok_cnt, sw_tx_ok_cnt, sw_drop_err_cnt, sw_drop_runt_cnt;
  wire [3*CNT_W-1:0] sw_drop_ovf_cnt, sw_drop_filter_cnt, sw_drop_busy_cnt;
  wire [CNT_W-1:0]   sw_st2022_7_dup_cnt;

  logic [79:0] ptp_time_in           = 80'd0;
  logic        cfg_ptp_holdover_en   = 1'b0;
  logic [15:0] cfg_ptp_kp_q          = 16'd1024;
  logic [15:0] cfg_ptp_ki_q          = 16'd256;
  logic [15:0] cfg_ptp_max_step_lsb  = 16'd0;
  wire [2:0]   ptp_rx_ts_valid, ptp_tx_ts_valid;
  wire [3*CNT_W-1:0] ptp_rx_ts_event_cnt, ptp_tx_ts_event_cnt;
  wire         servo_sample_valid, servo_gm_switch_pulse;
  wire signed [31:0] servo_phase_err_ns, servo_path_delay_ns;
  wire [63:0]  servo_gm_clock_id;
  wire [15:0]  vcxo_dac_code;
  wire         vcxo_dac_valid, vcxo_locked, vcxo_sat_hi, vcxo_sat_lo;

  logic        cfg_aes67_tx_en        = 1'b0;
  logic        cfg_aes67_tx_marker    = 1'b0;
  logic        cfg_aes67_rx_en        = 1'b0;
  logic        cfg_aes67_rx_flush     = 1'b0;
  logic [AES_FILL_W-1:0] cfg_aes67_jb_depth_pkts = 3'd1;
  logic        aes67_tx_audio_valid   = 1'b0;
  wire         aes67_tx_audio_ready;
  logic [AES_CH*24-1:0] aes67_tx_audio_data = '0;
  logic        aes67_rx_playout_tick  = 1'b0;
  wire         aes67_rx_audio_valid, aes67_rx_audio_underrun;
  wire [AES_CH*24-1:0] aes67_rx_audio_data;
  wire         aes67_rx_ssrc_locked, aes67_rx_primed;
  wire [31:0]  aes67_rx_locked_ssrc, aes67_rx_playout_ts;
  wire [AES_FILL_W-1:0] aes67_rx_fill_pkts;
  wire [CNT_W-1:0] aes67_tx_pkt_cnt, aes67_rx_pkt_cnt, aes67_rx_malformed_cnt;
  wire [CNT_W-1:0] aes67_rx_late_cnt, aes67_rx_overrun_cnt, aes67_rx_dup_cnt;
  wire [CNT_W-1:0] aes67_rx_underrun_cnt, aes67_rx_seq_gap_cnt;

  logic [PCIE_CH*24-1:0] pcie_x_in    = '0;
  logic        pcie_x_valid           = 1'b0;
  wire         pcie_x_ready;
  wire [PCIE_CH*24-1:0] pcie_y_out;
  wire [PCIE_CH-1:0]    pcie_sat_flag;
  wire         pcie_y_valid;
  logic        pcie_y_ready           = 1'b1;
  logic [7:0]  s_axil_awaddr          = 8'd0;
  logic        s_axil_awvalid         = 1'b0;
  wire         s_axil_awready;
  logic [31:0] s_axil_wdata           = 32'd0;
  logic [3:0]  s_axil_wstrb           = 4'h0;
  logic        s_axil_wvalid          = 1'b0;
  wire         s_axil_wready;
  wire [1:0]   s_axil_bresp;
  wire         s_axil_bvalid;
  logic        s_axil_bready          = 1'b1;
  logic [7:0]  s_axil_araddr          = 8'd0;
  logic        s_axil_arvalid         = 1'b0;
  wire         s_axil_arready;
  wire [31:0]  s_axil_rdata;
  wire [1:0]   s_axil_rresp;
  wire         s_axil_rvalid;
  logic        s_axil_rready          = 1'b1;
  wire [31:0]  m_axis_c2h_tdata;
  wire         m_axis_c2h_tvalid, m_axis_c2h_tlast;
  logic        m_axis_c2h_tready      = 1'b1;
  logic [31:0] s_axis_h2c_tdata       = 32'd0;
  logic        s_axis_h2c_tvalid      = 1'b0;
  wire         s_axis_h2c_tready;
  logic        s_axis_h2c_tlast       = 1'b0;
  wire         pcie_ctrl_enable, pcie_doorbell_pulse, pcie_miss_pulse, pcie_recov_pulse, pcie_dma_rx_discard;
  wire [63:0]  pcie_tx_ring_base, pcie_rx_ring_base;
  wire [15:0]  pcie_doorbell_seq;
  wire [1:0]   pcie_wd_state;
  wire [31:0]  pcie_wd_a_q;

  logic        lvds_prsnt_n           = 1'b1;
  logic [2:0]  lvds_tx_cap_flags      = 3'b011;
  logic [LVDS_CH*24-1:0] lvds_tx_data = '0;
  logic        lvds_tx_valid          = 1'b0;
  wire         lvds_tx_ready;
  wire [LVDS_CH*24-1:0] lvds_rx_data;
  wire         lvds_rx_valid;
  logic        lvds_rx_ready          = 1'b1;
  wire [3:0]   lvds_tx_lane_data;
  wire         lvds_tx_sym_tick, lvds_tx_oe;
  wire         lvds_tx_frame_tick, lvds_tx_superframe_sync, lvds_superframe_sync;
  wire         lvds_link_up, lvds_proto_compat;
  wire [31:0]  lvds_rx_hdr;
  wire [CNT_W-1:0] lvds_crc_err_cnt, lvds_sync_loss_cnt, lvds_tx_underrun_cnt, lvds_rx_overrun_cnt;

  // Wire LVDS loopback (external buffer/ISERDES bypassed in smoke test)
  logic        lvds_loop_en = 1'b0;
  wire [3:0]   lvds_rx_lane_data = lvds_loop_en ? lvds_tx_lane_data : 4'h0;
  wire         lvds_rx_sym_valid = lvds_loop_en ? lvds_tx_sym_tick  : 1'b0;

  mixer_fpga_top #(
      .M3A_NUM_CHANNELS(M3A_NC),
      .FS_HZ(48000),
      .M3A_RAMP_SAMPLES(M3A_RAMP),
      .M3A_XFADE_SHIFT(2),
      .M3A_HB_TIMEOUT_CYCLES(M3A_HB_TO),
      .M3A_RECOVER_HOLD_SAMPLES(8),
      .M3A_CLK_PER_BCLK(M3A_CPB),
      .M3A_NUM_REGS(M3A_REGS),
      .M3A_EPOCH_W(M3A_EPOCH_W),
      .SPI_MAX_WORDS(16),
      .AES67_N_CH(AES_CH),
      .AES67_SPP(AES_SPP),
      .AES67_JB_SLOTS(AES_JB),
      .SW_MAX_FRAME_BYTES(SW_MAX_B),
      .SW_MIN_FRAME_BYTES(SW_MIN_B),
      .SW_FDB_ENTRIES(SW_FDB),
      .SW_ENABLE_PTP_TS(1),
      .CNT_W(CNT_W),
      .PTP_RATE_SHIFT(4),
      .PTP_PHASE_CLAMP_NS(1000000),
      .PTP_LOCK_THRESH_NS(500),
      .PTP_UNLOCK_THRESH_NS(1000),
      .PTP_LOCK_COUNT(4),
      .PTP_P_BLANK_UPDATES(2),
      .PCIE_N_CH(PCIE_CH),
      .PCIE_B(PCIE_B),
      .PCIE_L(PCIE_L),
      .PCIE_R(PCIE_R),
      .PCIE_RX_SLOTS(4),
      .PCIE_RING_SLOTS(16),
      .PCIE_AXIL_ADDR_W(8),
      .LVDS_N_CH(LVDS_CH),
      .LVDS_SYM_DIV(LVDS_DIV),
      .LVDS_FRAME_SYMS(LVDS_FSYMS),
      .LVDS_FRAMES_PER_SF(LVDS_FSF),
      .LVDS_LOCK_THRESH(LVDS_LOCK),
      .LVDS_CRC_ERR_LIMIT(LVDS_CERR),
      .LVDS_RX_TIMEOUT_CYC(2 * LVDS_FSYMS * LVDS_DIV)
  ) dut (
      .clk(clk),
      .rst(rst),
      .m3a_rx_bclk_out(m3a_rx_bclk_out),
      .m3a_rx_fsync_out(m3a_rx_fsync_out),
      .m3a_rx_sd_in(m3a_rx_sd_in),
      .m3a_tx_bclk_out(m3a_tx_bclk_out),
      .m3a_tx_fsync_out(m3a_tx_fsync_out),
      .m3a_tx_sd_out(m3a_tx_sd_out),
      .m3a_frame_tick(m3a_frame_tick),
      .unit_b_in(unit_b_in),
      .unit_b_ok(unit_b_ok),
      .active_is_backup(active_is_backup),
      .fault_latched(fault_latched),
      .xfade_pos(xfade_pos),
      .hard_mute(hard_mute),
      .sat_clear(sat_clear),
      .sat_sticky(sat_sticky),
      .sat_flag(sat_flag),
      .sat_strip(sat_strip),
      .sat_any(sat_any),
      .gr_meter(gr_meter),
      .m3a_rx_overrun_cnt(m3a_rx_overrun_cnt),
      .m3a_tx_underrun_cnt(m3a_tx_underrun_cnt),
      .spi_sclk(spi_sclk),
      .spi_cs_n(spi_cs_n),
      .spi_mosi(spi_mosi),
      .spi_miso(spi_miso),
      .spi_irq_n(spi_irq_n),
      .scene_recall(scene_recall),
      .commit_pending(commit_pending),
      .commit_applied(commit_applied),
      .active_epoch(active_epoch),
      .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .eth_rx_axis_tdata(eth_rx_axis_tdata),
      .eth_rx_axis_tvalid(eth_rx_axis_tvalid),
      .eth_rx_axis_tready(eth_rx_axis_tready),
      .eth_rx_axis_tlast(eth_rx_axis_tlast),
      .eth_rx_axis_tuser(eth_rx_axis_tuser),
      .eth_tx_axis_tdata(eth_tx_axis_tdata),
      .eth_tx_axis_tvalid(eth_tx_axis_tvalid),
      .eth_tx_axis_tready(eth_tx_axis_tready),
      .eth_tx_axis_tlast(eth_tx_axis_tlast),
      .cpu_tx_axis_tdata(cpu_tx_axis_tdata),
      .cpu_tx_axis_tvalid(cpu_tx_axis_tvalid),
      .cpu_tx_axis_tready(cpu_tx_axis_tready),
      .cpu_tx_axis_tlast(cpu_tx_axis_tlast),
      .cpu_tx_axis_tuser(cpu_tx_axis_tuser),
      .cpu_rx_axis_tdata(cpu_rx_axis_tdata),
      .cpu_rx_axis_tvalid(cpu_rx_axis_tvalid),
      .cpu_rx_axis_tready(cpu_rx_axis_tready),
      .cpu_rx_axis_tlast(cpu_rx_axis_tlast),
      .cfg_sw_port_fwd_en(cfg_sw_port_fwd_en),
      .cfg_sw_port_link_up(cfg_sw_port_link_up),
      .cfg_sw_rx_drop_on_busy(cfg_sw_rx_drop_on_busy),
      .cfg_sw_learn_en(cfg_sw_learn_en),
      .cfg_sw_uuc_flood_en(cfg_sw_uuc_flood_en),
      .cfg_sw_mcast_flood_en(cfg_sw_mcast_flood_en),
      .cfg_sw_ptp_trap_local(cfg_sw_ptp_trap_local),
      .cfg_sw_domain_filter_en(cfg_sw_domain_filter_en),
      .cfg_sw_ptp_domain(cfg_sw_ptp_domain),
      .cfg_sw_ptp_servo_port(cfg_sw_ptp_servo_port),
      .cfg_sw_st2022_7_dup_en(cfg_sw_st2022_7_dup_en),
      .cfg_sw_st2022_7_rx_mode(cfg_sw_st2022_7_rx_mode),
      .fdb_wr_en(fdb_wr_en),
      .fdb_wr_idx(fdb_wr_idx),
      .fdb_wr_valid(fdb_wr_valid),
      .fdb_wr_mac(fdb_wr_mac),
      .fdb_wr_port_mask(fdb_wr_port_mask),
      .fdb_wr_static(fdb_wr_static),
      .sw_rx_ok_cnt(sw_rx_ok_cnt),
      .sw_tx_ok_cnt(sw_tx_ok_cnt),
      .sw_drop_err_cnt(sw_drop_err_cnt),
      .sw_drop_runt_cnt(sw_drop_runt_cnt),
      .sw_drop_ovf_cnt(sw_drop_ovf_cnt),
      .sw_drop_filter_cnt(sw_drop_filter_cnt),
      .sw_drop_busy_cnt(sw_drop_busy_cnt),
      .sw_st2022_7_dup_cnt(sw_st2022_7_dup_cnt),
      .ptp_time_in(ptp_time_in),
      .cfg_ptp_holdover_en(cfg_ptp_holdover_en),
      .cfg_ptp_kp_q(cfg_ptp_kp_q),
      .cfg_ptp_ki_q(cfg_ptp_ki_q),
      .cfg_ptp_max_step_lsb(cfg_ptp_max_step_lsb),
      .ptp_rx_ts_valid(ptp_rx_ts_valid),
      .ptp_tx_ts_valid(ptp_tx_ts_valid),
      .ptp_rx_ts_event_cnt(ptp_rx_ts_event_cnt),
      .ptp_tx_ts_event_cnt(ptp_tx_ts_event_cnt),
      .servo_sample_valid(servo_sample_valid),
      .servo_phase_err_ns(servo_phase_err_ns),
      .servo_path_delay_ns(servo_path_delay_ns),
      .servo_gm_switch_pulse(servo_gm_switch_pulse),
      .servo_gm_clock_id(servo_gm_clock_id),
      .vcxo_dac_code(vcxo_dac_code),
      .vcxo_dac_valid(vcxo_dac_valid),
      .vcxo_locked(vcxo_locked),
      .vcxo_sat_hi(vcxo_sat_hi),
      .vcxo_sat_lo(vcxo_sat_lo),
      .cfg_aes67_dst_mac(AES_DST_MAC),
      .cfg_aes67_src_mac(AES_SRC_MAC),
      .cfg_aes67_src_ip(AES_SRC_IP),
      .cfg_aes67_dst_ip(AES_DST_IP),
      .cfg_aes67_udp_src_port(AES_SPORT),
      .cfg_aes67_udp_dst_port(AES_DPORT),
      .cfg_aes67_payload_type(AES_PT),
      .cfg_aes67_tx_ssrc(32'h1234_5678),
      .cfg_aes67_tx_init_seq(16'h0010),
      .cfg_aes67_tx_init_ts(32'h0000_1000),
      .cfg_aes67_tx_en(cfg_aes67_tx_en),
      .cfg_aes67_tx_marker(cfg_aes67_tx_marker),
      .cfg_aes67_rx_en(cfg_aes67_rx_en),
      .cfg_aes67_rx_flush(cfg_aes67_rx_flush),
      .cfg_aes67_jb_depth_pkts(cfg_aes67_jb_depth_pkts),
      .aes67_tx_audio_valid(aes67_tx_audio_valid),
      .aes67_tx_audio_ready(aes67_tx_audio_ready),
      .aes67_tx_audio_data(aes67_tx_audio_data),
      .aes67_rx_playout_tick(aes67_rx_playout_tick),
      .aes67_rx_audio_valid(aes67_rx_audio_valid),
      .aes67_rx_audio_data(aes67_rx_audio_data),
      .aes67_rx_audio_underrun(aes67_rx_audio_underrun),
      .aes67_rx_ssrc_locked(aes67_rx_ssrc_locked),
      .aes67_rx_locked_ssrc(aes67_rx_locked_ssrc),
      .aes67_rx_primed(aes67_rx_primed),
      .aes67_rx_playout_ts(aes67_rx_playout_ts),
      .aes67_rx_fill_pkts(aes67_rx_fill_pkts),
      .aes67_tx_pkt_cnt(aes67_tx_pkt_cnt),
      .aes67_rx_pkt_cnt(aes67_rx_pkt_cnt),
      .aes67_rx_malformed_cnt(aes67_rx_malformed_cnt),
      .aes67_rx_late_cnt(aes67_rx_late_cnt),
      .aes67_rx_overrun_cnt(aes67_rx_overrun_cnt),
      .aes67_rx_dup_cnt(aes67_rx_dup_cnt),
      .aes67_rx_underrun_cnt(aes67_rx_underrun_cnt),
      .aes67_rx_seq_gap_cnt(aes67_rx_seq_gap_cnt),
      .pcie_x_in(pcie_x_in),
      .pcie_x_valid(pcie_x_valid),
      .pcie_x_ready(pcie_x_ready),
      .pcie_y_out(pcie_y_out),
      .pcie_sat_flag(pcie_sat_flag),
      .pcie_y_valid(pcie_y_valid),
      .pcie_y_ready(pcie_y_ready),
      .s_axil_awaddr(s_axil_awaddr),
      .s_axil_awvalid(s_axil_awvalid),
      .s_axil_awready(s_axil_awready),
      .s_axil_wdata(s_axil_wdata),
      .s_axil_wstrb(s_axil_wstrb),
      .s_axil_wvalid(s_axil_wvalid),
      .s_axil_wready(s_axil_wready),
      .s_axil_bresp(s_axil_bresp),
      .s_axil_bvalid(s_axil_bvalid),
      .s_axil_bready(s_axil_bready),
      .s_axil_araddr(s_axil_araddr),
      .s_axil_arvalid(s_axil_arvalid),
      .s_axil_arready(s_axil_arready),
      .s_axil_rdata(s_axil_rdata),
      .s_axil_rresp(s_axil_rresp),
      .s_axil_rvalid(s_axil_rvalid),
      .s_axil_rready(s_axil_rready),
      .m_axis_c2h_tdata(m_axis_c2h_tdata),
      .m_axis_c2h_tvalid(m_axis_c2h_tvalid),
      .m_axis_c2h_tready(m_axis_c2h_tready),
      .m_axis_c2h_tlast(m_axis_c2h_tlast),
      .s_axis_h2c_tdata(s_axis_h2c_tdata),
      .s_axis_h2c_tvalid(s_axis_h2c_tvalid),
      .s_axis_h2c_tready(s_axis_h2c_tready),
      .s_axis_h2c_tlast(s_axis_h2c_tlast),
      .pcie_ctrl_enable(pcie_ctrl_enable),
      .pcie_tx_ring_base(pcie_tx_ring_base),
      .pcie_rx_ring_base(pcie_rx_ring_base),
      .pcie_doorbell_pulse(pcie_doorbell_pulse),
      .pcie_doorbell_seq(pcie_doorbell_seq),
      .pcie_wd_state(pcie_wd_state),
      .pcie_wd_a_q(pcie_wd_a_q),
      .pcie_miss_pulse(pcie_miss_pulse),
      .pcie_recov_pulse(pcie_recov_pulse),
      .pcie_dma_rx_discard(pcie_dma_rx_discard),
      .lvds_prsnt_n(lvds_prsnt_n),
      .lvds_tx_cap_flags(lvds_tx_cap_flags),
      .lvds_tx_data(lvds_tx_data),
      .lvds_tx_valid(lvds_tx_valid),
      .lvds_tx_ready(lvds_tx_ready),
      .lvds_rx_data(lvds_rx_data),
      .lvds_rx_valid(lvds_rx_valid),
      .lvds_rx_ready(lvds_rx_ready),
      .lvds_tx_lane_data(lvds_tx_lane_data),
      .lvds_tx_sym_tick(lvds_tx_sym_tick),
      .lvds_tx_oe(lvds_tx_oe),
      .lvds_rx_lane_data(lvds_rx_lane_data),
      .lvds_rx_sym_valid(lvds_rx_sym_valid),
      .lvds_tx_frame_tick(lvds_tx_frame_tick),
      .lvds_tx_superframe_sync(lvds_tx_superframe_sync),
      .lvds_superframe_sync(lvds_superframe_sync),
      .lvds_link_up(lvds_link_up),
      .lvds_proto_compat(lvds_proto_compat),
      .lvds_rx_hdr(lvds_rx_hdr),
      .lvds_crc_err_cnt(lvds_crc_err_cnt),
      .lvds_sync_loss_cnt(lvds_sync_loss_cnt),
      .lvds_tx_underrun_cnt(lvds_tx_underrun_cnt),
      .lvds_rx_overrun_cnt(lvds_rx_overrun_cnt)
  );

  // ---- bookkeeping & continuous zero-X monitor on control/status outputs ----
  integer errors = 0;

  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out,
             m3a_tx_sd_out, m3a_frame_tick, active_is_backup, fault_latched,
             xfade_pos, sat_sticky, sat_flag, sat_strip, sat_any,
             spi_miso, spi_irq_n, commit_pending, commit_applied, active_epoch,
             shadow_dirty, drop_conflict_cnt,
             eth_rx_axis_tready, eth_tx_axis_tvalid, eth_tx_axis_tlast,
             cpu_tx_axis_tready, cpu_rx_axis_tvalid, cpu_rx_axis_tlast,
             ptp_rx_ts_valid, ptp_tx_ts_valid,
             servo_sample_valid, servo_phase_err_ns, servo_path_delay_ns,
             servo_gm_switch_pulse, servo_gm_clock_id,
             vcxo_dac_code, vcxo_dac_valid, vcxo_locked, vcxo_sat_hi, vcxo_sat_lo,
             aes67_tx_audio_ready, aes67_rx_audio_valid, aes67_rx_audio_underrun,
             aes67_rx_ssrc_locked, aes67_rx_primed,
             pcie_x_ready, pcie_y_valid, s_axil_awready, s_axil_wready,
             s_axil_bvalid, s_axil_bresp, s_axil_arready, s_axil_rvalid, s_axil_rresp,
             m_axis_c2h_tvalid, m_axis_c2h_tlast, s_axis_h2c_tready,
             pcie_ctrl_enable, pcie_doorbell_pulse, pcie_doorbell_seq,
             pcie_wd_state, pcie_wd_a_q, pcie_miss_pulse, pcie_recov_pulse, pcie_dma_rx_discard,
             lvds_tx_ready, lvds_rx_valid, lvds_tx_lane_data, lvds_tx_sym_tick,
             lvds_tx_oe, lvds_tx_frame_tick, lvds_tx_superframe_sync,
             lvds_superframe_sync, lvds_link_up, lvds_proto_compat}) === 1'bx) begin
        errors = errors + 1;
        if (errors <= 10) begin
          $display("FAIL: X/Z at t=%0t m3a={%b%b%b%b%b%b,%b%b,%b,%b%b%b%b} spi={%b%b,%b%b,%b,%b,%b} eth={%b%b%b} cpu={%b%b%b} ptp={%b%b,%b} vcxo={%b%b%b%b%b} aes={%b%b%b%b%b} pcie={%b%b,%b%b%b%b,%b%b%b,%b%b%b,%b%b%b,%b%b%b%b%b} lvds={%b%b%b%b%b%b%b%b%b%b}",
                   $time,
                   m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out, m3a_frame_tick,
                   active_is_backup, fault_latched, xfade_pos, sat_sticky, sat_flag, sat_strip, sat_any,
                   spi_miso, spi_irq_n, commit_pending, commit_applied, active_epoch, shadow_dirty, drop_conflict_cnt,
                   eth_rx_axis_tready, eth_tx_axis_tvalid, eth_tx_axis_tlast,
                   cpu_tx_axis_tready, cpu_rx_axis_tvalid, cpu_rx_axis_tlast,
                   ptp_rx_ts_valid, ptp_tx_ts_valid, servo_sample_valid,
                   vcxo_dac_code, vcxo_dac_valid, vcxo_locked, vcxo_sat_hi, vcxo_sat_lo,
                   aes67_tx_audio_ready, aes67_rx_audio_valid, aes67_rx_audio_underrun, aes67_rx_ssrc_locked, aes67_rx_primed,
                   pcie_x_ready, pcie_y_valid, s_axil_awready, s_axil_wready, s_axil_bvalid, s_axil_bresp,
                   s_axil_arready, s_axil_rvalid, s_axil_rresp, m_axis_c2h_tvalid, m_axis_c2h_tlast, s_axis_h2c_tready,
                   pcie_ctrl_enable, pcie_doorbell_pulse, pcie_doorbell_seq, pcie_wd_state, pcie_wd_a_q,
                   pcie_miss_pulse, pcie_recov_pulse, pcie_dma_rx_discard,
                   lvds_tx_ready, lvds_rx_valid, lvds_tx_lane_data, lvds_tx_sym_tick, lvds_tx_oe,
                   lvds_tx_frame_tick, lvds_tx_superframe_sync, lvds_superframe_sync, lvds_link_up, lvds_proto_compat);
        end
      end
    end
  end

  // ---- helper: CRC-8 (poly 0x07, init 0x00) matching spi_ctrl_bridge.sv -----
  function automatic logic [7:0] crc8_byte(input logic [7:0] c, input logic [7:0] d);
    logic [7:0] r;
    integer i;
    begin
      r = c ^ d;
      for (i = 0; i < 8; i = i + 1) begin
        r = r[7] ? ({r[6:0], 1'b0} ^ 8'h07) : {r[6:0], 1'b0};
      end
      crc8_byte = r;
    end
  endfunction

  // ---- helper: SPI Mode-0 byte transfer (half-period = 8 clk >= 6 clk) ------
  task automatic spi_xfer_byte(input logic [7:0] tx_b, output logic [7:0] rx_b);
    integer b;
    begin
      rx_b = 8'd0;
      for (b = 7; b >= 0; b = b - 1) begin
        spi_mosi = tx_b[b];
        repeat (8) @(posedge clk);
        spi_sclk = 1'b1;
        rx_b[b]  = spi_miso;
        repeat (8) @(posedge clk);
        spi_sclk = 1'b0;
      end
    end
  endtask

  task automatic spi_write_word(input logic [7:0] cmd, input logic [7:0] addr, input logic [31:0] data);
    logic [7:0] crc, dummy;
    begin
      crc = 8'h00;
      crc = crc8_byte(crc, cmd);
      crc = crc8_byte(crc, addr);
      crc = crc8_byte(crc, 8'd4);
      crc = crc8_byte(crc, data[31:24]);
      crc = crc8_byte(crc, data[23:16]);
      crc = crc8_byte(crc, data[15:8]);
      crc = crc8_byte(crc, data[7:0]);
      spi_cs_n = 1'b0;
      repeat (8) @(posedge clk);
      spi_xfer_byte(cmd, dummy);
      spi_xfer_byte(addr, dummy);
      spi_xfer_byte(8'd4, dummy);
      spi_xfer_byte(data[31:24], dummy);
      spi_xfer_byte(data[23:16], dummy);
      spi_xfer_byte(data[15:8], dummy);
      spi_xfer_byte(data[7:0], dummy);
      spi_xfer_byte(crc, dummy);
      repeat (10) @(posedge clk);
      spi_cs_n = 1'b1;
      spi_mosi = 1'b0;
      repeat (24) @(posedge clk); // allow post-frame replay FSM to complete
    end
  endtask

  task automatic spi_read_word(input logic [7:0] cmd, input logic [7:0] addr, output logic [31:0] data, output logic crc_ok);
    logic [7:0] hcrc, b0, b1, b2, b3, rx_crc, exp_crc, dummy;
    begin
      hcrc = 8'h00;
      hcrc = crc8_byte(hcrc, cmd);
      hcrc = crc8_byte(hcrc, addr);
      hcrc = crc8_byte(hcrc, 8'd4);
      spi_cs_n = 1'b0;
      repeat (8) @(posedge clk);
      spi_xfer_byte(cmd, dummy);
      spi_xfer_byte(addr, dummy);
      spi_xfer_byte(8'd4, dummy);
      spi_xfer_byte(hcrc, dummy);
      spi_xfer_byte(8'h00, b0);
      spi_xfer_byte(8'h00, b1);
      spi_xfer_byte(8'h00, b2);
      spi_xfer_byte(8'h00, b3);
      spi_xfer_byte(8'h00, rx_crc);
      repeat (10) @(posedge clk);
      spi_cs_n = 1'b1;
      spi_mosi = 1'b0;
      repeat (16) @(posedge clk);
      data = {b0, b1, b2, b3};
      exp_crc = 8'h00;
      exp_crc = crc8_byte(exp_crc, b0);
      exp_crc = crc8_byte(exp_crc, b1);
      exp_crc = crc8_byte(exp_crc, b2);
      exp_crc = crc8_byte(exp_crc, b3);
      crc_ok  = (rx_crc === exp_crc);
    end
  endtask

  // ---- helper: AXI4-Lite write/read -----------------------------------------
  task automatic axil_write(input logic [7:0] addr, input logic [31:0] data, output logic [1:0] resp);
    integer guard;
    begin
      @(negedge clk);
      s_axil_awaddr  = addr;
      s_axil_awvalid = 1'b1;
      s_axil_wdata   = data;
      s_axil_wstrb   = 4'hF;
      s_axil_wvalid  = 1'b1;
      @(posedge clk);
      guard = 0;
      while ((!(s_axil_awready && s_axil_wready)) && guard < 16) begin
        @(posedge clk);
        guard = guard + 1;
      end
      @(negedge clk);
      s_axil_awvalid = 1'b0;
      s_axil_wvalid  = 1'b0;
      guard = 0;
      while (!s_axil_bvalid && guard < 16) begin
        @(posedge clk);
        guard = guard + 1;
      end
      resp = s_axil_bresp;
      @(negedge clk);
    end
  endtask

  task automatic axil_read(input logic [7:0] addr, output logic [31:0] data, output logic [1:0] resp);
    integer guard;
    begin
      @(negedge clk);
      s_axil_araddr  = addr;
      s_axil_arvalid = 1'b1;
      guard = 0;
      @(posedge clk);
      while (!s_axil_arready && guard < 16) begin
        @(posedge clk);
        guard = guard + 1;
      end
      @(negedge clk);
      s_axil_arvalid = 1'b0;
      guard = 0;
      while (!s_axil_rvalid && guard < 16) begin
        @(posedge clk);
        guard = guard + 1;
      end
      data = s_axil_rdata;
      resp = s_axil_rresp;
      @(negedge clk);
    end
  endtask

  // ---- frame buffers & Ethernet TX capture monitors -------------------------
  reg [7:0] eth_p0_cap [0:255];
  reg [7:0] eth_p1_cap [0:255];
  reg [7:0] cpu_rx_cap [0:255];
  integer   eth_p0_len = 0, eth_p0_frames = 0;
  integer   eth_p1_len = 0, eth_p1_frames = 0;
  integer   cpu_rx_len = 0, cpu_rx_frames = 0;
  reg       eth_p0_rec = 1'b0, eth_p1_rec = 1'b0, cpu_rx_rec = 1'b0;

  always @(posedge clk) begin
    if (rst) begin
      eth_p0_len <= 0; eth_p0_frames <= 0; eth_p0_rec <= 1'b0;
      eth_p1_len <= 0; eth_p1_frames <= 0; eth_p1_rec <= 1'b0;
      cpu_rx_len <= 0; cpu_rx_frames <= 0; cpu_rx_rec <= 1'b0;
    end else begin
      if (eth_p0_rec && eth_tx_axis_tvalid[0] && eth_tx_axis_tready[0]) begin
        eth_p0_cap[eth_p0_len] <= eth_tx_axis_tdata[7:0];
        if (eth_tx_axis_tlast[0]) begin
          eth_p0_len    <= eth_p0_len + 1;
          eth_p0_frames <= eth_p0_frames + 1;
          eth_p0_rec    <= 1'b0;
        end else begin
          eth_p0_len <= eth_p0_len + 1;
        end
      end
      if (eth_p1_rec && eth_tx_axis_tvalid[1] && eth_tx_axis_tready[1]) begin
        eth_p1_cap[eth_p1_len] <= eth_tx_axis_tdata[15:8];
        if (eth_tx_axis_tlast[1]) begin
          eth_p1_len    <= eth_p1_len + 1;
          eth_p1_frames <= eth_p1_frames + 1;
          eth_p1_rec    <= 1'b0;
        end else begin
          eth_p1_len <= eth_p1_len + 1;
        end
      end
      if (cpu_rx_rec && cpu_rx_axis_tvalid && cpu_rx_axis_tready) begin
        cpu_rx_cap[cpu_rx_len] <= cpu_rx_axis_tdata;
        if (cpu_rx_axis_tlast) begin
          cpu_rx_len    <= cpu_rx_len + 1;
          cpu_rx_frames <= cpu_rx_frames + 1;
          cpu_rx_rec    <= 1'b0;
        end else begin
          cpu_rx_len <= cpu_rx_len + 1;
        end
      end
    end
  end

  // ---- PTPv2 L2 frame builder & injector ------------------------------------
  reg [7:0] pkt_buf [0:255];

  task automatic build_ptp_l2(
      input logic [3:0]  mtype,
      input logic [15:0] ptp_len,
      input logic [7:0]  flags_lo,
      input logic [63:0] corr,
      input logic [63:0] cid,
      input logic [15:0] seq_id,
      input logic [47:0] body_sec,
      input logic [31:0] body_ns,
      output integer     total_len
  );
    integer k;
    begin
      for (k = 0; k < 64; k = k + 1) pkt_buf[k] = 8'd0;
      // DstMAC 01:1B:19:00:00:00
      pkt_buf[0] = 8'h01; pkt_buf[1] = 8'h1B; pkt_buf[2] = 8'h19;
      pkt_buf[3] = 8'h00; pkt_buf[4] = 8'h00; pkt_buf[5] = 8'h00;
      // SrcMAC 02:11:22:33:44:55
      pkt_buf[6] = 8'h02; pkt_buf[7] = 8'h11; pkt_buf[8] = 8'h22;
      pkt_buf[9] = 8'h33; pkt_buf[10]= 8'h44; pkt_buf[11]= 8'h55;
      // EtherType 0x88F7
      pkt_buf[12] = 8'h88; pkt_buf[13] = 8'hF7;
      // PTPv2 header at offset 14
      pkt_buf[14] = {4'd0, mtype};
      pkt_buf[15] = 8'h02; // versionPTP=2
      pkt_buf[16] = ptp_len[15:8];
      pkt_buf[17] = ptp_len[7:0];
      pkt_buf[18] = 8'd0;  // domain 0
      pkt_buf[21] = flags_lo;
      pkt_buf[22] = corr[63:56]; pkt_buf[23] = corr[55:48];
      pkt_buf[24] = corr[47:40]; pkt_buf[25] = corr[39:32];
      pkt_buf[26] = corr[31:24]; pkt_buf[27] = corr[23:16];
      pkt_buf[28] = corr[15:8];  pkt_buf[29] = corr[7:0];
      pkt_buf[34] = cid[63:56];  pkt_buf[35] = cid[55:48];
      pkt_buf[36] = cid[47:40];  pkt_buf[37] = cid[39:32];
      pkt_buf[38] = cid[31:24];  pkt_buf[39] = cid[23:16];
      pkt_buf[40] = cid[15:8];   pkt_buf[41] = cid[7:0];
      pkt_buf[42] = 8'h00; pkt_buf[43] = 8'h01; // portNumber 1
      pkt_buf[44] = seq_id[15:8]; pkt_buf[45] = seq_id[7:0];
      pkt_buf[48] = body_sec[47:40]; pkt_buf[49] = body_sec[39:32];
      pkt_buf[50] = body_sec[31:24]; pkt_buf[51] = body_sec[23:16];
      pkt_buf[52] = body_sec[15:8];  pkt_buf[53] = body_sec[7:0];
      pkt_buf[54] = body_ns[31:24];  pkt_buf[55] = body_ns[23:16];
      pkt_buf[56] = body_ns[15:8];   pkt_buf[57] = body_ns[7:0];
      total_len = (14 + int'(ptp_len) < 60) ? 60 : (14 + int'(ptp_len));
    end
  endtask

  task automatic send_eth_p0(input integer len);
    integer i, guard;
    begin
      for (i = 0; i < len; i = i + 1) begin
        @(negedge clk);
        eth_rx_axis_tdata[7:0] = pkt_buf[i];
        eth_rx_axis_tvalid[0]  = 1'b1;
        eth_rx_axis_tlast[0]   = (i == len - 1);
        eth_rx_axis_tuser[0]   = 1'b0;
        @(posedge clk);
        guard = 0;
        while (!eth_rx_axis_tready[0] && guard < 200) begin
          @(posedge clk);
          guard = guard + 1;
        end
      end
      @(negedge clk);
      eth_rx_axis_tvalid[0] = 1'b0;
      eth_rx_axis_tlast[0]  = 1'b0;
    end
  endtask

  task automatic send_cpu_tx(input integer len);
    integer i, guard;
    begin
      for (i = 0; i < len; i = i + 1) begin
        @(negedge clk);
        cpu_tx_axis_tdata  = pkt_buf[i];
        cpu_tx_axis_tvalid = 1'b1;
        cpu_tx_axis_tlast  = (i == len - 1);
        cpu_tx_axis_tuser  = 1'b0;
        @(posedge clk);
        guard = 0;
        while (!cpu_tx_axis_tready && guard < 200) begin
          @(posedge clk);
          guard = guard + 1;
        end
      end
      @(negedge clk);
      cpu_tx_axis_tvalid = 1'b0;
      cpu_tx_axis_tlast  = 1'b0;
    end
  endtask

  // ---- reset helper with X stimulus during rst ------------------------------
  task automatic apply_reset;
    begin
      @(negedge clk);
      rst          = 1'b1;
      m3a_rx_sd_in = 1'bx;
      unit_b_in    = {(M3A_NC*24){1'bx}};
      unit_b_ok    = 1'bx;
      hard_mute    = 1'bx;
      sat_clear    = 1'bx;
      lvds_loop_en = 1'b0;
      lvds_prsnt_n = 1'b1;
      cfg_aes67_tx_en = 1'b0;
      cfg_aes67_rx_en = 1'b0;
      cfg_aes67_jb_depth_pkts = 3'bxxx;
      repeat (6) @(posedge clk);
      #1;
      if ({m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out,
           active_is_backup, fault_latched, commit_pending, commit_applied, shadow_dirty,
           servo_sample_valid, vcxo_dac_valid, vcxo_locked, pcie_ctrl_enable,
           lvds_link_up, lvds_tx_oe, lvds_rx_valid} !== 17'd0) begin
        errors = errors + 1;
        $display("FAIL: control outputs not zero during reset");
      end
      if (vcxo_dac_code !== 16'h8000 || spi_irq_n !== 1'b1 || active_epoch !== 16'd0) begin
        errors = errors + 1;
        $display("FAIL: reset defaults wrong dac=%h irq_n=%b epoch=%h",
                 vcxo_dac_code, spi_irq_n, active_epoch);
      end
      @(negedge clk);
      rst          = 1'b0;
      m3a_rx_sd_in = 1'b0;
      unit_b_in    = {(M3A_NC*24){1'b0}};
      unit_b_ok    = 1'b1;
      hard_mute    = 1'b0;
      sat_clear    = 1'b0;
      cfg_aes67_jb_depth_pkts = 3'd1;
      repeat (2) @(posedge clk);
    end
  endtask

  // ---- global watchdog ------------------------------------------------------
  initial begin
    #25000000;
    $display("FAIL: global watchdog timeout");
    $fatal(1);
  end

  // ---- main test sequence ---------------------------------------------------
  logic [31:0] rd32;
  logic [1:0]  resp;
  logic        spi_ok;
  integer      i, guard, plen;
  logic [15:0] csum_acc;
  logic [19:0] csum_sum;
  logic [31:0] c2h_cap [0:PCIE_NW];
  integer      c2h_cnt;
  logic [LVDS_CH*24-1:0] lvds_pat;
  logic [AES_CH*24-1:0]  aes_pat0, aes_pat1;
  logic        saw_servo, saw_dac;
  logic signed [31:0] lat_off, lat_dly;
  logic [15:0] lat_dac;
  logic [15:0] dup_before;
  logic        got_p0_aes, got_p1_aes;

  initial begin
    // =========================================================================
    // Test 1: Reset recovery (with X stimulus during rst)
    // =========================================================================
    apply_reset;
    $display("INFO: Test 1 (reset recovery) done, errors=%0d", errors);

    // =========================================================================
    // Test 2: SPI Mode-0 control write & atomic regbank commit into m3a_system
    // =========================================================================
    // Write bridge SCRATCH (0x83) and read back with CRC8 check
    spi_write_word(8'h00, 8'h83, 32'hCAFE_BABE);
    spi_read_word(8'h80, 8'h83, rd32, spi_ok);
    if (!spi_ok || rd32 !== 32'hCAFE_BABE) begin
      errors = errors + 1;
      $display("FAIL: SPI SCRATCH mismatch ok=%b got=%h", spi_ok, rd32);
    end

    // Program bridge EPOCH (0x82) to 1, then write reg0 (LIVE_CTRL: force_backup=1)
    // with COMMIT_REQ (CMD=0x20) to arm atomic frame-boundary commit (contract R5).
    spi_write_word(8'h00, 8'h82, 32'h0000_0001);
    spi_write_word(8'h20, 8'h00, 32'h0000_0001);
    guard = 0;
    while (active_epoch !== 16'd1 && guard < 1200) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (active_epoch !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: atomic commit did not advance active_epoch (got=%0d)", active_epoch);
    end
    // Confirm active bank readback over SPI (CMD=0x80 READ, shadow=0)
    spi_read_word(8'h80, 8'h00, rd32, spi_ok);
    if (spi_ok !== 1'b1 || rd32 !== 32'h0000_0001) begin
      errors = errors + 1;
      $display("FAIL: SPI reg0 active readback mismatch ok=%b got=%h", spi_ok, rd32);
    end
    // Wait for M3A crossfader to ramp to backup on force_backup=1
    guard = 0;
    while (active_is_backup !== 1'b1 && guard < 5000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (active_is_backup !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: m3a_system_top did not switch to backup after SPI LIVE_CTRL commit");
    end
    $display("INFO: Test 2 (SPI control write + M3A commit) done, errors=%0d", errors);

    // =========================================================================
    // Test 3: PTPv2 HW timestamper + 2-step exchange -> ptp_vcxo_pi_servo
    //   Expected: t1=1000, t2=1500, t3=2000, t4=2300 (corr=0)
    //     m2s = 500 ns, s2m = 300 ns -> offset = +100 ns, path_delay = 400 ns
    // =========================================================================
    saw_servo = 1'b0;
    saw_dac   = 1'b0;
    lat_off   = 32'sd0;
    lat_dly   = 32'sd0;
    lat_dac   = 16'd0;

    // 3a: 2-step Sync on Port 0 RX at t2 = 1500 ns (verify trapped to cpu_rx)
    cpu_rx_len = 0; cpu_rx_frames = 0; cpu_rx_rec = 1'b1;
    ptp_time_in = {48'd1, 32'd1500};
    build_ptp_l2(4'h0, 16'd44, 8'h02, 64'd0, 64'hAA00_0000_0000_0001, 16'd1, 48'd0, 32'd0, plen);
    send_eth_p0(plen);
    guard = 0;
    while (cpu_rx_frames < 1 && guard < 400) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (cpu_rx_frames !== 1 || cpu_rx_cap[12] !== 8'h88 || cpu_rx_cap[13] !== 8'hF7) begin
      errors = errors + 1;
      $display("FAIL: PTP Sync not trapped to cpu_rx frames=%0d eth=%h%h",
               cpu_rx_frames, cpu_rx_cap[12], cpu_rx_cap[13]);
    end

    // 3b: Follow_Up on Port 0 RX carrying t1 = 1000 ns
    build_ptp_l2(4'h8, 16'd44, 8'h00, 64'd0, 64'hAA00_0000_0000_0001, 16'd1, 48'd1, 32'd1000, plen);
    send_eth_p0(plen);
    repeat (8) @(posedge clk);

    // 3c: Transmit Delay_Req from CPU (Port 2 TX) -> egress Port 0 TX at t3 = 2000 ns
    eth_p0_len = 0; eth_p0_frames = 0; eth_p0_rec = 1'b1;
    ptp_time_in = {48'd1, 32'd2000};
    build_ptp_l2(4'h1, 16'd44, 8'h00, 64'd0, 64'hBB00_0000_0000_0002, 16'd7, 48'd0, 32'd0, plen);
    send_cpu_tx(plen);
    guard = 0;
    while (eth_p0_frames < 1 && guard < 400) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (eth_p0_frames !== 1) begin
      errors = errors + 1;
      $display("FAIL: PTP Delay_Req did not egress Port 0");
    end

    // 3d: Inject Delay_Resp on Port 0 RX carrying t4 = 2300 ns
    build_ptp_l2(4'h9, 16'd54, 8'h00, 64'd0, 64'hAA00_0000_0000_0001, 16'd7, 48'd1, 32'd2300, plen);
    fork
      send_eth_p0(plen);
      begin
        for (i = 0; i < 400; i = i + 1) begin
          @(posedge clk);
          if (servo_sample_valid) begin
            saw_servo = 1'b1;
            lat_off   = servo_phase_err_ns;
            lat_dly   = servo_path_delay_ns;
          end
          if (vcxo_dac_valid) begin
            saw_dac = 1'b1;
            lat_dac = vcxo_dac_code;
          end
        end
      end
    join
    if (saw_servo !== 1'b1 || lat_off !== 32'sd100 || lat_dly !== 32'sd400) begin
      errors = errors + 1;
      $display("FAIL: PTP servo estimator saw=%b off=%0d(exp 100) dly=%0d(exp 400)",
               saw_servo, lat_off, lat_dly);
    end
    if (saw_dac !== 1'b1 || lat_dac >= 16'h8000) begin
      errors = errors + 1;
      $display("FAIL: VCXO PI servo did not pull down on +100ns error saw=%b dac=%h",
               saw_dac, lat_dac);
    end
    $display("INFO: Test 3 (PTP HW TS + VCXO PI servo) done, errors=%0d dac=%h", errors, lat_dac);

    // =========================================================================
    // Test 4: AES67 RTP/L24 TX encap (ST 2022-7 dup to P0 & P1) and RX decap
    // =========================================================================
    aes_pat0 = {24'h112233, 24'h445566};
    aes_pat1 = {24'h7A8B9C, 24'h0D1E2F};
    dup_before      = sw_st2022_7_dup_cnt;
    cfg_aes67_tx_en = 1'b1;
    cfg_aes67_rx_en = 1'b1;
    eth_p0_len = 0; eth_p0_frames = 0; eth_p0_rec = 1'b1;
    eth_p1_len = 0; eth_p1_frames = 0; eth_p1_rec = 1'b1;

    @(negedge clk);
    aes67_tx_audio_data  = aes_pat0;
    aes67_tx_audio_valid = 1'b1;
    @(posedge clk);
    while (!aes67_tx_audio_ready) @(posedge clk);
    @(negedge clk);
    aes67_tx_audio_data  = aes_pat1;
    aes67_tx_audio_valid = 1'b1;
    @(posedge clk);
    while (!aes67_tx_audio_ready) @(posedge clk);
    @(negedge clk);
    aes67_tx_audio_valid = 1'b0;

    guard = 0;
    while ((eth_p0_frames < 1 || eth_p1_frames < 1) && guard < 1000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    got_p0_aes = (eth_p0_frames == 1) && (eth_p0_len == AES_ETH_B);
    got_p1_aes = (eth_p1_frames == 1) && (eth_p1_len == AES_ETH_B);
    if (!got_p0_aes || !got_p1_aes) begin
      errors = errors + 1;
      $display("FAIL: AES67 ST2022-7 dup P0(f=%0d,l=%0d) P1(f=%0d,l=%0d) exp=%0d",
               eth_p0_frames, eth_p0_len, eth_p1_frames, eth_p1_len, AES_ETH_B);
    end else begin
      // Verify RFC 1071 IPv4 header checksum == 0xFFFF over 10 words
      csum_sum = 20'd0;
      for (i = 14; i < 34; i = i + 2) begin
        csum_sum = csum_sum + {4'd0, eth_p0_cap[i], eth_p0_cap[i+1]};
      end
      csum_acc = csum_sum[15:0] + {12'd0, csum_sum[19:16]};
      if (csum_acc !== 16'hFFFF) begin
        errors = errors + 1;
        $display("FAIL: AES67 IPv4 header checksum invalid: %h", csum_acc);
      end
      if (eth_p0_cap[42] !== 8'h80 || eth_p0_cap[43] !== {1'b0, AES_PT} ||
          eth_p0_cap[12] !== 8'h08 || eth_p0_cap[13] !== 8'h00 ||
          eth_p0_cap[23] !== 8'd17 ||
          {eth_p0_cap[36], eth_p0_cap[37]} !== AES_DPORT) begin
        errors = errors + 1;
        $display("FAIL: AES67 L2/IPv4/UDP/RTP header mismatch");
      end
      if (sw_st2022_7_dup_cnt !== (dup_before + 16'd1)) begin
        errors = errors + 1;
        $display("FAIL: sw_st2022_7_dup_cnt=%0d exp %0d", sw_st2022_7_dup_cnt, dup_before + 16'd1);
      end
    end

    // Loop captured encapsulated AES67 Ethernet frame back into Port 0 RX
    for (i = 0; i < AES_ETH_B; i = i + 1) pkt_buf[i] = eth_p0_cap[i];
    send_eth_p0(AES_ETH_B);
    guard = 0;
    while (aes67_rx_primed !== 1'b1 && guard < 600) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (aes67_rx_ssrc_locked !== 1'b1 || aes67_rx_primed !== 1'b1 || aes67_rx_locked_ssrc !== 32'h1234_5678) begin
      errors = errors + 1;
      $display("FAIL: AES67 RX decap did not lock/prime locked=%b primed=%b ssrc=%h cfg_jb=%b eff=%b fill_w=%0d",
               aes67_rx_ssrc_locked, aes67_rx_primed, aes67_rx_locked_ssrc,
               dut.u_aes67.cfg_jb_depth_pkts, dut.u_aes67.eff_depth, dut.u_aes67.FILL_W);
    end
    // Playout first sample and check bit-exact audio recovery
    @(negedge clk); aes67_rx_playout_tick = 1'b1;
    @(negedge clk); aes67_rx_playout_tick = 1'b0;
    if (aes67_rx_audio_valid !== 1'b1 || aes67_rx_audio_data !== aes_pat0) begin
      errors = errors + 1;
      $display("FAIL: AES67 RX audio0 mismatch valid=%b got=%h exp=%h",
               aes67_rx_audio_valid, aes67_rx_audio_data, aes_pat0);
    end
    if (aes67_rx_malformed_cnt !== 16'd0 || aes67_rx_pkt_cnt !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: AES67 RX counters pkt=%0d mal=%0d", aes67_rx_pkt_cnt, aes67_rx_malformed_cnt);
    end
    $display("INFO: Test 4 (AES67 TX encap/dup + RX decap) done, errors=%0d", errors);

    // =========================================================================
    // Test 5: PCIe XDMA BAR0 v1.0 AXI4-Lite + C2H/H2C insert path handshake
    // =========================================================================
    axil_read(8'h34, rd32, resp); // ABI_VERSION
    if (resp !== 2'b00 || rd32 !== 32'h4136_0100) begin
      errors = errors + 1;
      $display("FAIL: PCIe ABI_VERSION resp=%b got=%h", resp, rd32);
    end
    axil_read(8'h30, rd32, resp); // GEOMETRY = {L, RING_SLOTS, B, N_CH}
    if (resp !== 2'b00 || rd32 !== {8'(PCIE_L), 8'd16, 8'(PCIE_B), 8'(PCIE_CH)}) begin
      errors = errors + 1;
      $display("FAIL: PCIe GEOMETRY resp=%b got=%h", resp, rd32);
    end
    axil_write(8'h04, 32'hDEAD_0000, resp); // TX_RING_BASE_LO
    axil_write(8'h00, 32'h0000_0001, resp); // CTRL.ENABLE = 1
    axil_write(8'h14, 32'h0000_0042, resp); // DOORBELL
    if (pcie_ctrl_enable !== 1'b1 || pcie_tx_ring_base[31:0] !== 32'hDEAD_0000 ||
        pcie_doorbell_seq !== 16'h0042) begin
      errors = errors + 1;
      $display("FAIL: PCIe BAR0 write failed en=%b base=%h db=%h",
               pcie_ctrl_enable, pcie_tx_ring_base[31:0], pcie_doorbell_seq);
    end

    // Drive PCIE_B audio beats -> expect C2H packet of 1 header + PCIE_NW words
    c2h_cnt = 0;
    for (i = 0; i < PCIE_B; i = i + 1) begin
      @(negedge clk);
      pcie_x_in    = {24'(24'h040000 + i), 24'(24'h030000 + i), 24'(24'h020000 + i), 24'(24'h010000 + i)};
      pcie_x_valid = 1'b1;
      @(posedge clk);
      while (!pcie_x_ready) @(posedge clk);
    end
    @(negedge clk);
    pcie_x_valid = 1'b0;
    guard = 0;
    while (c2h_cnt < (PCIE_NW + 1) && guard < 300) begin
      @(posedge clk);
      if (m_axis_c2h_tvalid && m_axis_c2h_tready) begin
        c2h_cap[c2h_cnt] = m_axis_c2h_tdata;
        if (m_axis_c2h_tlast !== (c2h_cnt == PCIE_NW)) begin
          errors = errors + 1;
          $display("FAIL: C2H tlast mismatch at word %0d", c2h_cnt);
        end
        c2h_cnt = c2h_cnt + 1;
      end
      guard = guard + 1;
    end
    if (c2h_cnt !== (PCIE_NW + 1) || c2h_cap[0] !== 32'hA601_0000) begin
      errors = errors + 1;
      $display("FAIL: C2H packet cnt=%0d hdr=%h", c2h_cnt, c2h_cap[0]);
    end

    // Echo C2H packet back into H2C stream and verify zero shim error counts
    for (i = 0; i < (PCIE_NW + 1); i = i + 1) begin
      @(negedge clk);
      s_axis_h2c_tdata  = c2h_cap[i];
      s_axis_h2c_tvalid = 1'b1;
      s_axis_h2c_tlast  = (i == PCIE_NW);
      @(posedge clk);
      guard = 0;
      while (!s_axis_h2c_tready && guard < 50) begin
        @(posedge clk);
        guard = guard + 1;
      end
    end
    @(negedge clk);
    s_axis_h2c_tvalid = 1'b0;
    s_axis_h2c_tlast  = 1'b0;
    repeat (10) @(posedge clk);
    axil_read(8'h38, rd32, resp); // SHIM_ERR_CNT
    if (resp !== 2'b00 || rd32 !== 32'd0) begin
      errors = errors + 1;
      $display("FAIL: PCIe SHIM_ERR_CNT non-zero: %h", rd32);
    end
    $display("INFO: Test 5 (PCIe XDMA BAR0 + C2H/H2C) done, errors=%0d", errors);

    // =========================================================================
    // Test 6: Open LVDS-EXP v1.0 loopback handshake
    // =========================================================================
    lvds_pat     = {24'h13579B, 24'h2468AC, 24'h314159, 24'h271828};
    lvds_prsnt_n = 1'b0;
    lvds_loop_en = 1'b1;
    lvds_tx_data = lvds_pat;
    lvds_tx_valid = 1'b1;

    guard = 0;
    while (!lvds_link_up && guard < 4000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (lvds_link_up !== 1'b1 || lvds_proto_compat !== 1'b1 || lvds_tx_oe !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: LVDS link failed up=%b compat=%b oe=%b",
               lvds_link_up, lvds_proto_compat, lvds_tx_oe);
    end
    // Wait for a delivered frame carrying lvds_pat
    guard = 0;
    while (!(lvds_rx_valid === 1'b1 && lvds_rx_data === lvds_pat) && guard < 1000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (lvds_rx_data !== lvds_pat || lvds_crc_err_cnt !== 16'd0) begin
      errors = errors + 1;
      $display("FAIL: LVDS payload/CRC mismatch got=%h exp=%h crc_err=%0d",
               lvds_rx_data, lvds_pat, lvds_crc_err_cnt);
    end
    lvds_tx_valid = 1'b0;
    $display("INFO: Test 6 (LVDS-EXP loopback) done, errors=%0d", errors);

    // =========================================================================
    // Test 7: Mid-stream re-reset recovery
    // =========================================================================
    apply_reset;
    spi_read_word(8'h80, 8'h83, rd32, spi_ok);
    if (spi_ok !== 1'b1 || rd32 !== 32'd0) begin
      errors = errors + 1;
      $display("FAIL: SPI SCRATCH not cleared after re-reset ok=%b got=%h", spi_ok, rd32);
    end

    if (errors == 0) begin
      $display("TB_MIXER_FPGA_TOP: PASS");
    end else begin
      $display("TB_MIXER_FPGA_TOP: FAIL (errors=%0d)", errors);
      $fatal(1);
    end
    $finish;
  end

endmodule

`default_nettype wire
