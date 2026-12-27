// -----------------------------------------------------------------------------
// tb_mixer_fpga_top -- Standalone Icarus 12.0-compatible 4-state integration
// testbench for fpga/rtl/mixer_fpga_top.sv (Slice 4).
//
// Proves end-to-end across the unified top-level:
//   1. Clean elaboration under `iverilog -g2012 -Wall`.
//   2. Reset recovery: X stimulus during active-high rst clears all control and
//      status outputs deterministically, plus mid-stream re-reset recovery.
//   3. Zero X/Z propagation on control/status outputs whenever rst === 0.
//   4. SPI Mode-0 control write & readback via spi_ctrl_bridge ->
//      atomic_ctrl_regbank:
//        * 0x83 SCRATCH write + CRC8-verified readback
//        * regbank reg0 (LIVE_CTRL force_backup=1) + atomic commit ->
//          commit_applied + active_epoch == 1 + active_is_backup == 1
//   5. Multi-stage Strip -> Bus -> Main -> Matrix audio path via real serial
//      TDM8 RX -> mixer_console_engine -> pdc_delay_and_ping ->
//      unit_failover_crossfader -> real serial TDM8 TX (exact Q1.23 summing +
//      bus_tap_out / main_tap_out / pdc_audio_out verification).
//   6. Insert loop + feedback-loop guard reject:
//        * Pre-DSP Insert on Strip 0 & Post-DSP Insert on Bus 1 + Matrix 2 tap
//        * Direct-Thru bypass toggle on Strip 0 (zero latency jump)
//        * Direct self-loop reject on Strip 1 (FAULT_SELF_LOOP)
//        * 2-hop zero-delay cycle reject on Bus 0 (FAULT_BUS_CYCLE)
//        * Fault clear & prior safe active insert preserved
//   7. BRAM alignment delay, opt-in/capped per-bus PDC, & Ping Insert:
//        * pdc_bus_en=1, pdc_ch_en exclusion, pdc_cap clamp + pdc_clamped
//        * pdc_bus_en=0 IEM bypass
//        * Manual alignment delay d_manual[0]=2 verified on serial TDM8 TX
//        * Ping Insert trigger, ping_mute zeroing downstream audio, exact
//          PING_IMPULSE_AMP emit, inverted-polarity return arrival-index latch
//   8. PTPv2 HW timestamping + 2-step Sync/Follow_Up/Delay_Req/Delay_Resp
//      handshake -> ptp_vcxo_pi_servo.
//   9. AES67 RTP/L24 TX & RX handshakes through Port 2 Eth/IPv4/UDP encap/decap
//      and ST 2022-7 dual-port TX duplication.
//  10. PCIe Gen2 x1 XDMA BAR0 v1.0 AXI4-Lite + C2H/H2C insert path handshake.
//  11. Open LVDS-EXP v1.0 loopback handshake.
//
// Prints `TB_MIXER_FPGA_TOP: PASS` on exit 0.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_mixer_fpga_top #(parameter integer PATCH_TEST = 0);

  // Compact simulation parameters (all contract guards satisfied)
  localparam int unsigned M3A_NC      = 4;
  localparam int unsigned M3A_CPB     = 2;
  localparam int unsigned M3A_RAMP    = 4;
  localparam int unsigned M3A_HB_TO   = 64;
  localparam int unsigned M3A_REGS    = 32;
  localparam int unsigned M3A_EPOCH_W = 16;

  localparam int unsigned CON_NS      = 4;
  localparam int unsigned CON_NB      = 2;
  localparam int unsigned CON_NM      = 2;
  localparam int unsigned CON_NX      = 4;
  localparam int unsigned CON_CFGW    = 2;
  localparam int unsigned CON_SRCW    = 2;
  localparam int unsigned INS_ID_W    = 8;

  localparam int unsigned PDC_MAX_D   = 16;
  localparam int unsigned PDC_XF_SH   = 2;
  localparam int unsigned PDC_P_TO    = 12;
  localparam int unsigned PDC_DELAY_W = $clog2(PDC_MAX_D + 1);
  localparam int unsigned PDC_LAT_W   = PDC_DELAY_W + 1;
  localparam logic signed [23:0] PDC_IMP_AMP = 24'sh400000;

  localparam logic [31:0] UNITY       = 32'd1073741824; // Q2.30 exact 1.0
  localparam logic [31:0] HALF        = 32'd536870912;  // Q2.30 exact 0.5
  localparam logic [1:0]  STG_STRIP   = 2'd0;
  localparam logic [1:0]  STG_BUS     = 2'd1;
  localparam logic [1:0]  STG_MAIN    = 2'd2;
  localparam logic [1:0]  STG_MATRIX  = 2'd3;
  localparam logic [1:0]  BLK_ROUTE   = 2'd2;
  localparam logic [1:0]  BLK_INSERT  = 2'd3;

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

  // ---- DUT signals -----------------------------------------------------------
  wire        m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out;
  logic       m3a_rx_sd_in = 1'b0;
  wire        m3a_frame_tick;
  logic [M3A_NC*24-1:0] unit_b_in = {(M3A_NC*24){1'bx}};
  logic       unit_b_ok = 1'bx;
  wire        active_is_backup, fault_latched;
  wire [2:0]  xfade_pos;
  logic       hard_mute = 1'bx, sat_clear = 1'bx;
  wire        sat_sticky, sat_any;
  wire [CON_NB-1:0]    xb_sb_sat;
  wire [CON_NM-1:0]    xb_bm_sat;
  wire [CON_NX-1:0]    xb_mm_sat;
  wire [CON_NS*25-1:0] strip_gr_meter;
  wire [CON_NB*25-1:0] bus_gr_meter;
  wire [CON_NM*25-1:0] main_gr_meter;
  wire [31:0] m3a_rx_overrun_cnt, m3a_tx_underrun_cnt;

  // Console taps, bypasses & unified config bus
  wire [CON_NB*24-1:0] bus_tap_out;
  wire                 bus_tap_valid;
  wire [CON_NM*24-1:0] main_tap_out;
  wire                 main_tap_valid;
  wire                 con_replay_busy;

  logic [CON_NS-1:0]   bypass_strip_eq   = '0;
  logic [CON_NS*5-1:0] bypass_strip_band = '0;
  logic [CON_NS-1:0]   bypass_strip_comp = '0;
  logic [CON_NS-1:0]   bypass_strip_ins  = '0;
  logic [CON_NB-1:0]   bypass_bus_eq     = '0;
  logic [CON_NB*5-1:0] bypass_bus_band   = '0;
  logic [CON_NB-1:0]   bypass_bus_comp   = '0;
  logic [CON_NB-1:0]   bypass_bus_ins    = '0;
  logic [CON_NM-1:0]   bypass_main_eq    = '0;
  logic [CON_NM*5-1:0] bypass_main_band  = '0;
  logic [CON_NM-1:0]   bypass_main_comp  = '0;
  logic [CON_NM-1:0]   bypass_main_ins   = '0;
  logic [CON_NX-1:0]   bypass_mtx_ins    = '0;

  logic                con_cfg_we        = 1'b0;
  logic                con_cfg_commit    = 1'b0;
  logic [1:0]          con_cfg_stage     = 2'd0;
  logic [1:0]          con_cfg_block     = 2'd0;
  logic [CON_CFGW-1:0] con_cfg_chan      = '0;
  logic [2:0]          con_cfg_band      = 3'd0;
  logic [CON_SRCW-1:0] con_cfg_src       = '0;
  logic [2:0]          con_cfg_addr      = 3'd0;
  logic signed [34:0]  con_cfg_wdata     = 35'sd0;
  logic [2:0]          con_cfg_ftype     = 3'd0;
  logic                con_cfg_det       = 1'b0;

  // Insert Send/Return & guard telemetry
  wire  [CON_NS*24-1:0] strip_ins_send_data;
  wire  [CON_NS-1:0]    strip_ins_send_valid;
  logic [CON_NS*24-1:0] strip_ins_ret_data  = '0;
  logic [CON_NS-1:0]    strip_ins_ret_valid = '0;
  wire  [CON_NB*24-1:0] bus_ins_send_data;
  wire  [CON_NB-1:0]    bus_ins_send_valid;
  logic [CON_NB*24-1:0] bus_ins_ret_data    = '0;
  logic [CON_NB-1:0]    bus_ins_ret_valid   = '0;
  wire  [CON_NM*24-1:0] main_ins_send_data;
  wire  [CON_NM-1:0]    main_ins_send_valid;
  logic [CON_NM*24-1:0] main_ins_ret_data   = '0;
  logic [CON_NM-1:0]    main_ins_ret_valid  = '0;
  wire  [CON_NX*24-1:0] mtx_ins_send_data;
  wire  [CON_NX-1:0]    mtx_ins_send_valid;
  logic [CON_NX*24-1:0] mtx_ins_ret_data    = '0;
  logic [CON_NX-1:0]    mtx_ins_ret_valid   = '0;

  logic                 ins_en          = 1'b0;
  logic                 ins_tap_post    = 1'b0;
  logic                 ins_ext_rt      = 1'b0;
  logic [INS_ID_W-1:0]  ins_dst_id      = 8'd0;
  logic [INS_ID_W-1:0]  ins_src_id      = 8'd0;
  logic [CON_NS-1:0]    ins_bus_zd_mask = '0;
  logic [3:0]           ins_fault_clear = 4'b0000;
  wire  [3:0]           ins_cfg_ready, ins_commit_ok, ins_fault_latched, ins_fault_reject_pulse;
  wire  [7:0]           ins_fault_code;
  wire  [4*CON_CFGW-1:0] ins_fault_chan;
  wire  [63:0]          ins_reject_count;
  wire                  any_fault_latched, any_fault_reject_pulse;

  // PDC & Ping Insert signals
  wire                        pdc_sample_tick, pdc_out_valid;
  wire  [CON_NX*24-1:0]       pdc_audio_out;
  wire  [CON_NX-1:0]          pdc_in_sat_flag, pdc_sat_flag;
  logic                       pdc_bus_en             = 1'b0;
  logic [CON_NX-1:0]          pdc_ch_en              = '0;
  logic [PDC_DELAY_W-1:0]     pdc_cap                = '0;
  logic [CON_NX*PDC_DELAY_W-1:0] pdc_l_internal      = '0;
  logic [CON_NX-1:0]          pdc_insert_lat_use_ext = '0;
  logic [CON_NX*PDC_DELAY_W-1:0] pdc_ext_insert_latency = '0;
  logic [CON_NX*PDC_DELAY_W-1:0] pdc_d_manual        = '0;
  wire  [PDC_LAT_W-1:0]       pdc_group_l_max;
  wire  [CON_NX*PDC_DELAY_W-1:0] pdc_target_delay, pdc_active_delay;
  wire  [CON_NX-1:0]          pdc_clamped, pdc_xfade_active;
  wire  [CON_NX*(PDC_XF_SH+1)-1:0] pdc_xfade_pos;
  logic [CON_NX-1:0]          pdc_ping_start         = '0;
  logic [CON_NX-1:0]          pdc_ping_abort         = '0;
  logic [23:0]                pdc_ping_thresh        = 24'd65536;
  logic [CON_NX*24-1:0]       pdc_insert_return_in   = '0;
  wire  [CON_NX*24-1:0]       pdc_insert_send_out;
  wire  [CON_NX-1:0]          pdc_ping_busy, pdc_ping_mute, pdc_ping_done;
  wire  [CON_NX-1:0]          pdc_ping_timeout, pdc_ping_valid;
  wire  [CON_NX*PDC_DELAY_W-1:0] pdc_ping_latency;

  // SPI, Switch, PTP, AES67, PCIe, LVDS signals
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

  logic        lvds_loop_en = 1'b0;
  wire [3:0]   lvds_rx_lane_data = lvds_loop_en ? lvds_tx_lane_data : 4'h0;
  wire         lvds_rx_sym_valid = lvds_loop_en ? lvds_tx_sym_tick  : 1'b0;

  mixer_fpga_top #(
      .PATCH_ENABLE(PATCH_TEST), .M3A_NUM_CHANNELS(M3A_NC),
      .FS_HZ(48000),
      .M3A_RAMP_SAMPLES(M3A_RAMP),
      .M3A_XFADE_SHIFT(2),
      .M3A_HB_TIMEOUT_CYCLES(M3A_HB_TO),
      .M3A_RECOVER_HOLD_SAMPLES(8),
      .M3A_CLK_PER_BCLK(M3A_CPB),
      .M3A_NUM_REGS(M3A_REGS),
      .M3A_EPOCH_W(M3A_EPOCH_W),
      .SPI_MAX_WORDS(16),
      .CONSOLE_N_STRIPS(CON_NS),
      .CONSOLE_N_BUSES(CON_NB),
      .CONSOLE_N_MAIN(CON_NM),
      .CONSOLE_N_MATRIX(CON_NX),
      .CONSOLE_COEFF_FRAC(33),
      .CONSOLE_SEQ_BAND(1),
      .CONSOLE_SEQ_MAC(1),
      .INS_ID_W(INS_ID_W),
      .INS_ALLOW_EXT_SELF_ID(1'b0),
      .PDC_MAX_DELAY(PDC_MAX_D),
      .PDC_XFADE_SHIFT(PDC_XF_SH),
      .PDC_PING_TIMEOUT_SAMPLES(PDC_P_TO),
      .PDC_PING_IMPULSE_AMP(PDC_IMP_AMP),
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
      .patch_local({M3A_NC{8'd0}}),
      .patch_strip({8'd10,8'd6,8'd4,8'd0}), .patch_aes({8'd0,8'd1}),
      .patch_pcie({8'hff,8'd2,8'd0,8'd0}), .patch_lvds({8'd0,8'd1,8'd2,8'd3}),
      .patch_rx_overrun(), .patch_tx_overrun(),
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
      .sat_any(sat_any),
      .xb_sb_sat(xb_sb_sat),
      .xb_bm_sat(xb_bm_sat),
      .xb_mm_sat(xb_mm_sat),
      .strip_gr_meter(strip_gr_meter),
      .bus_gr_meter(bus_gr_meter),
      .main_gr_meter(main_gr_meter),
      .m3a_rx_overrun_cnt(m3a_rx_overrun_cnt),
      .m3a_tx_underrun_cnt(m3a_tx_underrun_cnt),
      .bus_tap_out(bus_tap_out),
      .bus_tap_valid(bus_tap_valid),
      .main_tap_out(main_tap_out),
      .main_tap_valid(main_tap_valid),
      .con_replay_busy(con_replay_busy),
      .bypass_strip_eq(bypass_strip_eq),
      .bypass_strip_band(bypass_strip_band),
      .bypass_strip_comp(bypass_strip_comp),
      .bypass_strip_ins(bypass_strip_ins),
      .bypass_bus_eq(bypass_bus_eq),
      .bypass_bus_band(bypass_bus_band),
      .bypass_bus_comp(bypass_bus_comp),
      .bypass_bus_ins(bypass_bus_ins),
      .bypass_main_eq(bypass_main_eq),
      .bypass_main_band(bypass_main_band),
      .bypass_main_comp(bypass_main_comp),
      .bypass_main_ins(bypass_main_ins),
      .bypass_mtx_ins(bypass_mtx_ins),
      .con_cfg_we(con_cfg_we),
      .con_cfg_commit(con_cfg_commit),
      .con_cfg_stage(con_cfg_stage),
      .con_cfg_block(con_cfg_block),
      .con_cfg_chan(con_cfg_chan),
      .con_cfg_band(con_cfg_band),
      .con_cfg_src(con_cfg_src),
      .con_cfg_addr(con_cfg_addr),
      .con_cfg_wdata(con_cfg_wdata),
      .con_cfg_ftype(con_cfg_ftype),
      .con_cfg_det(con_cfg_det),
      .strip_ins_send_data(strip_ins_send_data),
      .strip_ins_send_valid(strip_ins_send_valid),
      .strip_ins_ret_data(strip_ins_ret_data),
      .strip_ins_ret_valid(strip_ins_ret_valid),
      .bus_ins_send_data(bus_ins_send_data),
      .bus_ins_send_valid(bus_ins_send_valid),
      .bus_ins_ret_data(bus_ins_ret_data),
      .bus_ins_ret_valid(bus_ins_ret_valid),
      .main_ins_send_data(main_ins_send_data),
      .main_ins_send_valid(main_ins_send_valid),
      .main_ins_ret_data(main_ins_ret_data),
      .main_ins_ret_valid(main_ins_ret_valid),
      .mtx_ins_send_data(mtx_ins_send_data),
      .mtx_ins_send_valid(mtx_ins_send_valid),
      .mtx_ins_ret_data(mtx_ins_ret_data),
      .mtx_ins_ret_valid(mtx_ins_ret_valid),
      .ins_en(ins_en),
      .ins_tap_post(ins_tap_post),
      .ins_ext_rt(ins_ext_rt),
      .ins_dst_id(ins_dst_id),
      .ins_src_id(ins_src_id),
      .ins_bus_zd_mask(ins_bus_zd_mask),
      .ins_fault_clear(ins_fault_clear),
      .ins_cfg_ready(ins_cfg_ready),
      .ins_commit_ok(ins_commit_ok),
      .ins_fault_latched(ins_fault_latched),
      .ins_fault_reject_pulse(ins_fault_reject_pulse),
      .ins_fault_code(ins_fault_code),
      .ins_fault_chan(ins_fault_chan),
      .ins_reject_count(ins_reject_count),
      .any_fault_latched(any_fault_latched),
      .any_fault_reject_pulse(any_fault_reject_pulse),
      .pdc_sample_tick(pdc_sample_tick),
      .pdc_out_valid(pdc_out_valid),
      .pdc_audio_out(pdc_audio_out),
      .pdc_in_sat_flag(pdc_in_sat_flag),
      .pdc_sat_flag(pdc_sat_flag),
      .pdc_bus_en(pdc_bus_en),
      .pdc_ch_en(pdc_ch_en),
      .pdc_cap(pdc_cap),
      .pdc_l_internal(pdc_l_internal),
      .pdc_insert_lat_use_ext(pdc_insert_lat_use_ext),
      .pdc_ext_insert_latency(pdc_ext_insert_latency),
      .pdc_d_manual(pdc_d_manual),
      .pdc_group_l_max(pdc_group_l_max),
      .pdc_target_delay(pdc_target_delay),
      .pdc_active_delay(pdc_active_delay),
      .pdc_clamped(pdc_clamped),
      .pdc_xfade_active(pdc_xfade_active),
      .pdc_xfade_pos(pdc_xfade_pos),
      .pdc_ping_start(pdc_ping_start),
      .pdc_ping_abort(pdc_ping_abort),
      .pdc_ping_thresh(pdc_ping_thresh),
      .pdc_insert_return_in(pdc_insert_return_in),
      .pdc_insert_send_out(pdc_insert_send_out),
      .pdc_ping_busy(pdc_ping_busy),
      .pdc_ping_mute(pdc_ping_mute),
      .pdc_ping_done(pdc_ping_done),
      .pdc_ping_timeout(pdc_ping_timeout),
      .pdc_ping_valid(pdc_ping_valid),
      .pdc_ping_latency(pdc_ping_latency),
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

  // ---- bookkeeping & continuous zero-X monitor on control/status outputs -----
  integer errors = 0;

  always @(posedge clk) begin
    if (rst === 1'b0) begin
      if ((^{m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out,
             m3a_tx_sd_out, m3a_frame_tick, active_is_backup, fault_latched,
             xfade_pos, sat_sticky, sat_any, xb_sb_sat, xb_bm_sat, xb_mm_sat,
             bus_tap_valid, main_tap_valid, con_replay_busy,
             strip_ins_send_valid, bus_ins_send_valid, main_ins_send_valid, mtx_ins_send_valid,
             ins_cfg_ready, ins_commit_ok, ins_fault_latched, ins_fault_reject_pulse,
             ins_fault_code, ins_fault_chan, ins_reject_count,
             any_fault_latched, any_fault_reject_pulse,
             pdc_sample_tick, pdc_out_valid, pdc_in_sat_flag, pdc_sat_flag,
             pdc_group_l_max, pdc_target_delay, pdc_active_delay, pdc_clamped,
             pdc_xfade_active, pdc_xfade_pos,
             pdc_ping_busy, pdc_ping_mute, pdc_ping_done, pdc_ping_timeout,
             pdc_ping_valid, pdc_ping_latency,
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
          $display("FAIL: X/Z on control/status output at t=%0t", $time);
        end
      end
    end
  end

  // ---- Serial TDM8 RX feeder & TX capture (MODE=1, 4x32b, 24b MSB-first) ----
  logic [M3A_NC*24-1:0] rx_drv_next = '0;
  logic [M3A_NC*24-1:0] rx_drv_cur  = '0;
  integer rx_drv_bit = 0;

  always @(negedge m3a_rx_bclk_out) begin
    #1;
    if (rst) begin
      m3a_rx_sd_in = 1'b0;
      rx_drv_bit   = 0;
    end else begin
      if (m3a_rx_fsync_out === 1'b1) begin
        rx_drv_cur = rx_drv_next;
        rx_drv_bit = 0;
      end else begin
        rx_drv_bit = rx_drv_bit + 1;
      end
      if (rx_drv_bit < M3A_NC * 32) begin
        if ((rx_drv_bit % 32) < 24) begin
          m3a_rx_sd_in = rx_drv_cur[(rx_drv_bit / 32) * 24 + (23 - (rx_drv_bit % 32))];
        end else begin
          m3a_rx_sd_in = 1'b0;
        end
      end else begin
        m3a_rx_sd_in = 1'b0;
      end
    end
  end

  reg [M3A_NC*24-1:0] tdm_tx_cap [0:127];
  reg [M3A_NC*24-1:0] tdm_tx_cur = '0;
  integer tdm_tx_bit = -1;
  integer tdm_tx_cnt = 0;

  always @(posedge m3a_tx_bclk_out) begin
    if (rst) begin
      tdm_tx_bit <= -1;
      tdm_tx_cnt <= 0;
      tdm_tx_cur <= '0;
    end else begin
      if (m3a_tx_fsync_out === 1'b1) begin
        tdm_tx_bit = 0;
        tdm_tx_cur = '0;
      end else if (tdm_tx_bit >= 0) begin
        tdm_tx_bit = tdm_tx_bit + 1;
      end
      if (tdm_tx_bit >= 0 && tdm_tx_bit < M3A_NC * 32) begin
        if ((tdm_tx_bit % 32) < 24) begin
          tdm_tx_cur[(tdm_tx_bit / 32) * 24 + (23 - (tdm_tx_bit % 32))] = m3a_tx_sd_out;
        end
        if (tdm_tx_bit == M3A_NC * 32 - 1) begin
          tdm_tx_cap[tdm_tx_cnt % 128] = tdm_tx_cur;
          tdm_tx_cnt = tdm_tx_cnt + 1;
        end
      end
    end
  end

  // ---- Console / PDC / Insert tap capture monitors ---------------------------
  reg [CON_NB*24-1:0] bus_cap [0:127];
  reg [CON_NM*24-1:0] main_cap [0:127];
  reg [CON_NX*24-1:0] pdc_cap_buf [0:127];
  reg [CON_NS*24-1:0] s_send_cap [0:127];
  reg [CON_NB*24-1:0] b_send_cap [0:127];
  reg [CON_NX*24-1:0] x_send_cap [0:127];
  integer bus_cnt = 0, main_cnt = 0, pdc_cnt = 0;
  integer s_send_cnt = 0, b_send_cnt = 0, x_send_cnt = 0;
  logic [23:0] ping_send_seen = 24'd0;
  integer      ping_imp_cnt   = 0;

  always @(posedge clk) begin
    if (rst) begin
      bus_cnt <= 0; main_cnt <= 0; pdc_cnt <= 0;
      s_send_cnt <= 0; b_send_cnt <= 0; x_send_cnt <= 0;
      ping_send_seen <= 24'd0; ping_imp_cnt <= 0;
    end else begin
      if (bus_tap_valid) begin
        bus_cap[bus_cnt % 128] <= bus_tap_out;
        bus_cnt <= bus_cnt + 1;
      end
      if (main_tap_valid) begin
        main_cap[main_cnt % 128] <= main_tap_out;
        main_cnt <= main_cnt + 1;
      end
      if (pdc_out_valid) begin
        pdc_cap_buf[pdc_cnt % 128] <= pdc_audio_out;
        pdc_cnt <= pdc_cnt + 1;
      end
      if (strip_ins_send_valid[0]) begin
        s_send_cap[s_send_cnt % 128] <= strip_ins_send_data;
        s_send_cnt <= s_send_cnt + 1;
      end
      if (bus_ins_send_valid[1]) begin
        b_send_cap[b_send_cnt % 128] <= bus_ins_send_data;
        b_send_cnt <= b_send_cnt + 1;
      end
      if (mtx_ins_send_valid[2]) begin
        x_send_cap[x_send_cnt % 128] <= mtx_ins_send_data;
        x_send_cnt <= x_send_cnt + 1;
      end
      if (pdc_sample_tick && pdc_insert_send_out[23:0] === PDC_IMP_AMP) begin
        ping_send_seen <= PDC_IMP_AMP;
        ping_imp_cnt   <= ping_imp_cnt + 1;
      end
    end
  end

  // ---- Console config helpers ------------------------------------------------
  task automatic wr_route(
      input logic [1:0]          stg,
      input logic [CON_CFGW-1:0] dst,
      input logic [CON_SRCW-1:0] src,
      input logic [31:0]         gain
  );
    begin
      @(negedge clk);
      con_cfg_we    = 1'b1;
      con_cfg_stage = stg;
      con_cfg_block = BLK_ROUTE;
      con_cfg_chan  = dst;
      con_cfg_src   = src;
      con_cfg_wdata = {3'b000, gain};
      @(negedge clk);
      con_cfg_we    = 1'b0;
    end
  endtask

  task automatic commit_route(input logic [1:0] stg);
    begin
      @(negedge clk);
      con_cfg_commit = 1'b1;
      con_cfg_stage  = stg;
      con_cfg_block  = BLK_ROUTE;
      @(negedge clk);
      con_cfg_commit = 1'b0;
    end
  endtask

  task automatic commit_insert(
      input logic [1:0]          stg,
      input logic [CON_CFGW-1:0] ch,
      input logic                en,
      input logic                tap_post,
      input logic                ext_rt,
      input logic [INS_ID_W-1:0] dst_id,
      input logic [INS_ID_W-1:0] src_id,
      input logic [CON_NS-1:0]   zd_mask,
      output logic               saw_ok,
      output logic               saw_rej,
      output logic [1:0]         fcode_out
  );
    integer g;
    begin
      saw_ok    = 1'b0;
      saw_rej   = 1'b0;
      fcode_out = 2'd0;
      g         = 0;
      while (ins_cfg_ready[stg] !== 1'b1 && g < 64) begin
        @(posedge clk);
        g = g + 1;
      end
      @(negedge clk);
      con_cfg_commit  = 1'b1;
      con_cfg_stage   = stg;
      con_cfg_block   = BLK_INSERT;
      con_cfg_chan    = ch;
      ins_en          = en;
      ins_tap_post    = tap_post;
      ins_ext_rt      = ext_rt;
      ins_dst_id      = dst_id;
      ins_src_id      = src_id;
      ins_bus_zd_mask = zd_mask;
      @(negedge clk);
      con_cfg_commit  = 1'b0;
      g = 0;
      while (!saw_ok && !saw_rej && g < 64) begin
        @(posedge clk); #1;
        if (ins_commit_ok[stg]) saw_ok = 1'b1;
        if (ins_fault_reject_pulse[stg]) begin
          saw_rej   = 1'b1;
          fcode_out = ins_fault_code[stg*2 +: 2];
        end
        g = g + 1;
      end
      if (!saw_ok && !saw_rej) begin
        errors = errors + 1;
        $display("FAIL: insert commit timeout stg=%0d ch=%0d", stg, ch);
      end
    end
  endtask

  task automatic send_tdm_frame(input logic [M3A_NC*24-1:0] frm);
    begin
      @(posedge m3a_frame_tick);
      rx_drv_next = frm;
    end
  endtask

  task automatic wait_pdc_beats(input integer n);
    integer target, g;
    begin
      target = pdc_cnt + n;
      g = 0;
      while (pdc_cnt < target && g < 6000) begin
        @(posedge clk);
        g = g + 1;
      end
      if (pdc_cnt < target) begin
        errors = errors + 1;
        $display("FAIL: pdc_cnt timeout got=%0d target=%0d", pdc_cnt, target);
      end
    end
  endtask

  // ---- helper: CRC-8 (poly 0x07, init 0x00) matching spi_ctrl_bridge.sv -----
  function automatic logic [7:0] crc8_byte(input logic [7:0] c, input logic [7:0] d);
    logic [7:0] r;
    integer k;
    begin
      r = c ^ d;
      for (k = 0; k < 8; k = k + 1) begin
        r = r[7] ? ({r[6:0], 1'b0} ^ 8'h07) : {r[6:0], 1'b0};
      end
      crc8_byte = r;
    end
  endfunction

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
      repeat (24) @(posedge clk);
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

  // ---- helper: AXI4-Lite write/read ------------------------------------------
  task automatic axil_write(input logic [7:0] addr, input logic [31:0] data, output logic [1:0] resp);
    integer g;
    begin
      @(negedge clk);
      s_axil_awaddr  = addr;
      s_axil_awvalid = 1'b1;
      s_axil_wdata   = data;
      s_axil_wstrb   = 4'hF;
      s_axil_wvalid  = 1'b1;
      @(posedge clk);
      g = 0;
      while ((!(s_axil_awready && s_axil_wready)) && g < 16) begin
        @(posedge clk);
        g = g + 1;
      end
      @(negedge clk);
      s_axil_awvalid = 1'b0;
      s_axil_wvalid  = 1'b0;
      g = 0;
      while (!s_axil_bvalid && g < 16) begin
        @(posedge clk);
        g = g + 1;
      end
      resp = s_axil_bresp;
      @(negedge clk);
    end
  endtask

  task automatic axil_read(input logic [7:0] addr, output logic [31:0] data, output logic [1:0] resp);
    integer g;
    begin
      @(negedge clk);
      s_axil_araddr  = addr;
      s_axil_arvalid = 1'b1;
      g = 0;
      @(posedge clk);
      while (!s_axil_arready && g < 16) begin
        @(posedge clk);
        g = g + 1;
      end
      @(negedge clk);
      s_axil_arvalid = 1'b0;
      g = 0;
      while (!s_axil_rvalid && g < 16) begin
        @(posedge clk);
        g = g + 1;
      end
      data = s_axil_rdata;
      resp = s_axil_rresp;
      @(negedge clk);
    end
  endtask

  // ---- frame buffers & Ethernet TX capture monitors --------------------------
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

  // ---- PTPv2 L2 frame builder & injector -------------------------------------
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
      pkt_buf[0] = 8'h01; pkt_buf[1] = 8'h1B; pkt_buf[2] = 8'h19;
      pkt_buf[3] = 8'h00; pkt_buf[4] = 8'h00; pkt_buf[5] = 8'h00;
      pkt_buf[6] = 8'h02; pkt_buf[7] = 8'h11; pkt_buf[8] = 8'h22;
      pkt_buf[9] = 8'h33; pkt_buf[10]= 8'h44; pkt_buf[11]= 8'h55;
      pkt_buf[12] = 8'h88; pkt_buf[13] = 8'hF7;
      pkt_buf[14] = {4'd0, mtype};
      pkt_buf[15] = 8'h02;
      pkt_buf[16] = ptp_len[15:8];
      pkt_buf[17] = ptp_len[7:0];
      pkt_buf[18] = 8'd0;
      pkt_buf[21] = flags_lo;
      pkt_buf[22] = corr[63:56]; pkt_buf[23] = corr[55:48];
      pkt_buf[24] = corr[47:40]; pkt_buf[25] = corr[39:32];
      pkt_buf[26] = corr[31:24]; pkt_buf[27] = corr[23:16];
      pkt_buf[28] = corr[15:8];  pkt_buf[29] = corr[7:0];
      pkt_buf[34] = cid[63:56];  pkt_buf[35] = cid[55:48];
      pkt_buf[36] = cid[47:40];  pkt_buf[37] = cid[39:32];
      pkt_buf[38] = cid[31:24];  pkt_buf[39] = cid[23:16];
      pkt_buf[40] = cid[15:8];   pkt_buf[41] = cid[7:0];
      pkt_buf[42] = 8'h00; pkt_buf[43] = 8'h01;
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
    integer i, g;
    begin
      for (i = 0; i < len; i = i + 1) begin
        @(negedge clk);
        eth_rx_axis_tdata[7:0] = pkt_buf[i];
        eth_rx_axis_tvalid[0]  = 1'b1;
        eth_rx_axis_tlast[0]   = (i == len - 1);
        eth_rx_axis_tuser[0]   = 1'b0;
        @(posedge clk);
        g = 0;
        while (!eth_rx_axis_tready[0] && g < 200) begin
          @(posedge clk);
          g = g + 1;
        end
      end
      @(negedge clk);
      eth_rx_axis_tvalid[0] = 1'b0;
      eth_rx_axis_tlast[0]  = 1'b0;
    end
  endtask

  task automatic send_cpu_tx(input integer len);
    integer i, g;
    begin
      for (i = 0; i < len; i = i + 1) begin
        @(negedge clk);
        cpu_tx_axis_tdata  = pkt_buf[i];
        cpu_tx_axis_tvalid = 1'b1;
        cpu_tx_axis_tlast  = (i == len - 1);
        cpu_tx_axis_tuser  = 1'b0;
        @(posedge clk);
        g = 0;
        while (!cpu_tx_axis_tready && g < 200) begin
          @(posedge clk);
          g = g + 1;
        end
      end
      @(negedge clk);
      cpu_tx_axis_tvalid = 1'b0;
      cpu_tx_axis_tlast  = 1'b0;
    end
  endtask

  // ---- reset helper with X stimulus during rst -------------------------------
  task automatic apply_reset;
    begin
      @(negedge clk);
      rst          = 1'b1;
      rx_drv_next  = '0;
      unit_b_in    = {(M3A_NC*24){1'bx}};
      unit_b_ok    = 1'bx;
      hard_mute    = 1'bx;
      sat_clear    = 1'bx;
      lvds_loop_en = 1'b0;
      lvds_prsnt_n = 1'b1;
      cfg_aes67_tx_en = 1'b0;
      cfg_aes67_rx_en = 1'b0;
      cfg_aes67_jb_depth_pkts = 3'bxxx;
      pdc_bus_en   = 1'b0;
      pdc_ch_en    = '0;
      pdc_d_manual = '0;
      pdc_ping_start = '0;
      pdc_ping_abort = '0;
      pdc_insert_return_in = '0;
      bypass_strip_ins = '0;
      strip_ins_ret_valid = '0;
      bus_ins_ret_valid   = '0;
      main_ins_ret_valid  = '0;
      mtx_ins_ret_valid   = '0;
      ins_fault_clear     = 4'b0000;
      repeat (6) @(posedge clk);
      #1;
      if ({m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out,
           active_is_backup, fault_latched, commit_pending, commit_applied, shadow_dirty,
           con_replay_busy, any_fault_latched, pdc_out_valid, pdc_ping_busy, pdc_ping_mute,
           servo_sample_valid, vcxo_dac_valid, vcxo_locked, pcie_ctrl_enable,
           lvds_link_up, lvds_tx_oe, lvds_rx_valid} !== 28'd0) begin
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
      unit_b_in    = {(M3A_NC*24){1'b0}};
      unit_b_ok    = 1'b1;
      hard_mute    = 1'b0;
      sat_clear    = 1'b0;
      cfg_aes67_jb_depth_pkts = 3'd1;
      repeat (2) @(posedge clk);
    end
  endtask

  // ---- global watchdog -------------------------------------------------------
  initial begin
    #40000000;
    $display("FAIL: global watchdog timeout");
    $fatal(1);
  end

  // Inject decoded frames at the transport boundaries. The normal test
  // continues to exercise the serial and packet engines independently.
  task automatic check_patch;
    begin
      @(negedge clk);
      force dut.pdc_audio_out = 24'h456789;
      #1;
      if (dut.xf_bak_frame !== {M3A_NC{24'h456789}}) $fatal(1, "matrix fanout");
      force dut.rx_frame = 96'h123456;
      force dut.rx_v = 1;
      force dut.console_ready = 0;
      force dut.aes67_rx_audio_data = 48'h800001;
      force dut.pcie_y_out = 96'h7fffff;
      force dut.lvds_rx_data = 96'hffffff;
      force dut.aes67_rx_audio_valid = 1;
      force dut.pcie_y_valid = 1;
      force dut.lvds_rx_valid = 1;
      @(negedge clk);
      if (!dut.console_valid || dut.con_x_in !== 96'hffffff_7fffff_800001_123456)
        $fatal(1, "mixed input %h", dut.con_x_in);
      force dut.rx_frame = 0;
      force dut.aes67_rx_audio_valid = 0;
      force dut.pcie_y_valid = 0;
      force dut.lvds_rx_valid = 0;
      @(negedge clk);
      if (dut.rx_r || dut.con_x_in !== 96'hffffff_7fffff_800001_123456)
        $fatal(1, "input hold");
      force dut.console_ready = 1;
      @(negedge clk);
      if (dut.con_x_in !== 0) $fatal(1, "stale input replay");
      force dut.rx_v = 0;
      force dut.xf_frame = 96'h000004_000003_000002_000001;
      force dut.out_valid = 1;
      force dut.tx_ready = 1;
      force dut.aes_ready = 0;
      force dut.pcie_ready = 1;
      force dut.lvds_ready = 1;
      @(negedge clk);
      if ({dut.aes_valid,dut.pcie_valid,dut.lvds_valid} !== 3'b111 ||
          dut.aes_send !== 48'h000001_000002 ||
          dut.pcie_send !== 96'h000000_000003_000001_000001 ||
          dut.lvds_send !== 96'h000001_000002_000003_000004)
        $fatal(1, "output patch");
      force dut.xf_frame = 0;
      @(negedge clk);
      if (dut.aes_send !== 48'h000001_000002 || dut.patch_tx_overrun !== 3'b001 ||
          dut.pcie_send !== 0 || dut.lvds_send !== 0) $fatal(1, "isolation");
      force dut.out_valid = 0;
      force dut.aes_ready = 1;
      @(negedge clk);
      if ({dut.aes_valid,dut.pcie_valid,dut.lvds_valid} !== 0 || errors != 0)
        $fatal(1, "patch drain or reset error");
      $display("TB_MIXER_FPGA_TOP: PASS (frame patch)");
      $finish;
    end
  endtask

  // ---- main test sequence ----------------------------------------------------
  logic [31:0] rd32;
  logic [1:0]  resp, fc_out;
  logic        spi_ok, ok_f, rej_f;
  integer      i, guard, plen, c2h_cnt;
  integer      found_idx, ch0_idx, ch1_idx, tx_found, base_s_cnt, base_b_cnt, base_x_cnt, base_pdc, base_tdm;
  logic [15:0] csum_acc, dup_before;
  logic [19:0] csum_sum;
  logic [31:0] c2h_cap [0:PCIE_NW];
  logic [LVDS_CH*24-1:0] lvds_pat;
  logic [AES_CH*24-1:0]  aes_pat0, aes_pat1;
  logic [M3A_NC*24-1:0]  tdm_frm;
  logic        saw_servo, saw_dac, got_p0_aes, got_p1_aes, saw_mute_zero;
  logic signed [31:0] lat_off, lat_dly;
  logic [15:0] lat_dac;

  initial begin
    // =========================================================================
    // Test 1: Reset recovery (with X stimulus during rst)
    // =========================================================================
    apply_reset;
    if (PATCH_TEST) check_patch;
    $display("INFO: Test 1 (reset recovery) done, errors=%0d", errors);

    // =========================================================================
    // Test 2: SPI Mode-0 control write & atomic regbank commit
    // =========================================================================
    spi_write_word(8'h00, 8'h83, 32'hCAFE_BABE);
    spi_read_word(8'h80, 8'h83, rd32, spi_ok);
    if (!spi_ok || rd32 !== 32'hCAFE_BABE) begin
      errors = errors + 1;
      $display("FAIL: SPI SCRATCH mismatch ok=%b got=%h", spi_ok, rd32);
    end

    spi_write_word(8'h00, 8'h82, 32'h0000_0001);
    spi_write_word(8'h20, 8'h00, 32'h0000_0001); // LIVE_CTRL force_backup=1
    guard = 0;
    while (active_epoch !== 16'd1 && guard < 1200) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (active_epoch !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: atomic commit did not advance active_epoch (got=%0d)", active_epoch);
    end
    spi_read_word(8'h80, 8'h00, rd32, spi_ok);
    if (spi_ok !== 1'b1 || rd32 !== 32'h0000_0001) begin
      errors = errors + 1;
      $display("FAIL: SPI reg0 active readback mismatch ok=%b got=%h", spi_ok, rd32);
    end
    guard = 0;
    while (active_is_backup !== 1'b1 && guard < 5000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (active_is_backup !== 1'b1 || con_replay_busy !== 1'b0) begin
      errors = errors + 1;
      $display("FAIL: failover did not switch to backup active=%b replay=%b",
               active_is_backup, con_replay_busy);
    end
    $display("INFO: Test 2 (SPI control write + atomic commit + failover) done, errors=%0d", errors);

    // =========================================================================
    // Test 3: Multi-stage Strip -> Bus -> Main -> Matrix audio path (TDM8)
    //   Bus0 = S0 + 0.5*S1 = 1200000, Bus1 = S2 = -600000
    //   Main0 = Bus0 = 1200000, Main1 = Bus1 = -600000
    //   Mtx0 = 1200000, Mtx1 = -600000, Mtx2 = 300000, Mtx3 = 600000
    // =========================================================================
    wr_route(STG_STRIP, 2'd0, 2'd0, UNITY);
    wr_route(STG_STRIP, 2'd0, 2'd1, HALF);
    wr_route(STG_STRIP, 2'd1, 2'd2, UNITY);
    commit_route(STG_STRIP);

    wr_route(STG_BUS, 2'd0, 2'd0, UNITY);
    wr_route(STG_BUS, 2'd1, 2'd1, UNITY);
    commit_route(STG_BUS);

    wr_route(STG_MAIN, 2'd0, 2'd0, UNITY);
    wr_route(STG_MAIN, 2'd1, 2'd1, UNITY);
    wr_route(STG_MAIN, 2'd2, 2'd0, HALF);
    wr_route(STG_MAIN, 2'd2, 2'd1, HALF);
    wr_route(STG_MAIN, 2'd3, 2'd0, UNITY);
    wr_route(STG_MAIN, 2'd3, 2'd1, UNITY);
    commit_route(STG_MAIN);

    // Wait a couple frames so first-commit routes are active in all crossbars
    wait_pdc_beats(2);
    base_pdc = pdc_cnt;
    base_tdm = tdm_tx_cnt;

    tdm_frm = '0;
    tdm_frm[0*24 +: 24] = 24'sd1000000;
    tdm_frm[1*24 +: 24] = 24'sd400000;
    tdm_frm[2*24 +: 24] = -24'sd600000;
    send_tdm_frame(tdm_frm);
    send_tdm_frame('0);

    found_idx = -1;
    guard = 0;
    while (found_idx < 0 && guard < 4000) begin
      @(posedge clk);
      for (i = base_pdc; i < pdc_cnt; i = i + 1) begin
        if ($signed(pdc_cap_buf[i % 128][23:0]) === 24'sd1200000) found_idx = i;
      end
      guard = guard + 1;
    end
    if (found_idx < 0) begin
      errors = errors + 1;
      $display("FAIL: multi-stage console frame never reached pdc_audio_out");
    end else begin
      if ($signed(pdc_cap_buf[found_idx % 128][1*24 +: 24]) !== -24'sd600000 ||
          $signed(pdc_cap_buf[found_idx % 128][2*24 +: 24]) !== 24'sd300000  ||
          $signed(pdc_cap_buf[found_idx % 128][3*24 +: 24]) !== 24'sd600000) begin
        errors = errors + 1;
        $display("FAIL: matrix sums mismatch m0=%0d m1=%0d m2=%0d m3=%0d",
                 $signed(pdc_cap_buf[found_idx % 128][0*24 +: 24]),
                 $signed(pdc_cap_buf[found_idx % 128][1*24 +: 24]),
                 $signed(pdc_cap_buf[found_idx % 128][2*24 +: 24]),
                 $signed(pdc_cap_buf[found_idx % 128][3*24 +: 24]));
      end
    end

    // Also verify exact frame arrived on serial m3a_tx_sd_out
    tx_found = -1;
    guard = 0;
    while (tx_found < 0 && guard < 3000) begin
      @(posedge clk);
      for (i = base_tdm; i < tdm_tx_cnt; i = i + 1) begin
        if ($signed(tdm_tx_cap[i % 128][23:0]) === 24'sd1200000) tx_found = i;
      end
      guard = guard + 1;
    end
    if (tx_found < 0 ||
        $signed(tdm_tx_cap[tx_found % 128][1*24 +: 24]) !== -24'sd600000 ||
        $signed(tdm_tx_cap[tx_found % 128][2*24 +: 24]) !== 24'sd300000  ||
        $signed(tdm_tx_cap[tx_found % 128][3*24 +: 24]) !== 24'sd600000) begin
      errors = errors + 1;
      $display("FAIL: serial TDM8 TX mismatch tx_found=%0d", tx_found);
    end
    // Confirm monitor taps captured the matching Bus/Main values
    ok_f = 1'b0;
    for (i = 0; i < bus_cnt; i = i + 1) begin
      if ($signed(bus_cap[i % 128][23:0]) === 24'sd1200000 &&
          $signed(bus_cap[i % 128][47:24]) === -24'sd600000) ok_f = 1'b1;
    end
    if (!ok_f) begin
      errors = errors + 1;
      $display("FAIL: bus_tap_out did not capture expected Bus0/Bus1 sum");
    end
    ok_f = 1'b0;
    for (i = 0; i < main_cnt; i = i + 1) begin
      if ($signed(main_cap[i % 128][23:0]) === 24'sd1200000 &&
          $signed(main_cap[i % 128][47:24]) === -24'sd600000) ok_f = 1'b1;
    end
    if (!ok_f) begin
      errors = errors + 1;
      $display("FAIL: main_tap_out did not capture expected Main0/Main1 sum");
    end
    $display("INFO: Test 3 (multi-stage Strip->Bus->Main->Matrix + TDM8 TX) done, errors=%0d", errors);

    // =========================================================================
    // Test 4: Insert Loops (Pre/Post-DSP, Direct-Thru bypass) + Loop Guard Reject
    // =========================================================================
    // Strip 0 Pre-DSP Insert (dst=10, src=11)
    commit_insert(STG_STRIP, 2'd0, 1'b1, 1'b0, 1'b0, 8'd10, 8'd11, 4'd0, ok_f, rej_f, fc_out);
    if (!ok_f || rej_f) begin
      errors = errors + 1;
      $display("FAIL: valid Strip 0 insert rejected");
    end
    // Bus 1 Post-DSP Insert (dst=20, src=21)
    commit_insert(STG_BUS, 2'd1, 1'b1, 1'b1, 1'b0, 8'd20, 8'd21, 4'd0, ok_f, rej_f, fc_out);
    if (!ok_f || rej_f) begin
      errors = errors + 1;
      $display("FAIL: valid Bus 1 insert rejected");
    end
    // Matrix 2 Post-DSP Insert (dst=30, src=31)
    commit_insert(STG_MATRIX, 2'd2, 1'b1, 1'b1, 1'b0, 8'd30, 8'd31, 4'd0, ok_f, rej_f, fc_out);
    if (!ok_f || rej_f) begin
      errors = errors + 1;
      $display("FAIL: valid Matrix 2 insert rejected");
    end

    // Reject 1: Direct self-loop on Strip 1 (dst=55, src=55)
    commit_insert(STG_STRIP, 2'd1, 1'b1, 1'b0, 1'b0, 8'd55, 8'd55, 4'd0, ok_f, rej_f, fc_out);
    if (ok_f || !rej_f || fc_out !== 2'd1 || ins_fault_latched[0] !== 1'b1 ||
        ins_reject_count[15:0] !== 16'd1 || any_fault_latched !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: self-loop guard failed ok=%b rej=%b fc=%0d cnt=%0d",
               ok_f, rej_f, fc_out, ins_reject_count[15:0]);
    end

    // Reject 2: 2-hop zero-delay cycle on Bus 0 (dst=21, src=20 with Bus 1 dst=20, src=21)
    commit_insert(STG_BUS, 2'd0, 1'b1, 1'b0, 1'b0, 8'd21, 8'd20, 4'd0, ok_f, rej_f, fc_out);
    if (ok_f || !rej_f || fc_out !== 2'd2 || ins_fault_latched[1] !== 1'b1 ||
        ins_reject_count[31:16] !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: 2-hop cycle guard failed ok=%b rej=%b fc=%0d cnt=%0d",
               ok_f, rej_f, fc_out, ins_reject_count[31:16]);
    end

    // Clear latched faults and confirm active inserts continue working
    @(negedge clk); ins_fault_clear = 4'b0011;
    @(negedge clk); ins_fault_clear = 4'b0000;
    @(posedge clk); #1;
    if (any_fault_latched !== 1'b0) begin
      errors = errors + 1;
      $display("FAIL: ins_fault_clear did not clear any_fault_latched");
    end

    base_s_cnt = s_send_cnt;
    base_b_cnt = b_send_cnt;
    base_x_cnt = x_send_cnt;
    base_pdc   = pdc_cnt;
    strip_ins_ret_data  = '0;
    strip_ins_ret_data[23:0] = 24'sd250000;
    strip_ins_ret_valid = 4'b0001;
    bus_ins_ret_data    = '0;
    bus_ins_ret_data[1*24 +: 24] = 24'sd333333;
    bus_ins_ret_valid   = 2'b10;
    mtx_ins_ret_data    = '0;
    mtx_ins_ret_data[2*24 +: 24] = 24'sd444444;
    mtx_ins_ret_valid   = 4'b0100;

    tdm_frm = '0;
    tdm_frm[0*24 +: 24] = 24'sd100000;
    tdm_frm[2*24 +: 24] = -24'sd200000;
    send_tdm_frame(tdm_frm);
    send_tdm_frame('0);
    wait_pdc_beats(4);

    found_idx = -1;
    for (i = base_pdc; i < pdc_cnt; i = i + 1) begin
      if ($signed(pdc_cap_buf[i % 128][0*24 +: 24]) === 24'sd250000 &&
          $signed(pdc_cap_buf[i % 128][1*24 +: 24]) === 24'sd333333 &&
          $signed(pdc_cap_buf[i % 128][2*24 +: 24]) === 24'sd444444) found_idx = i;
    end
    if (found_idx < 0) begin
      errors = errors + 1;
      $display("FAIL: insert loop substitution failed found=%0d", found_idx);
    end
    if (s_send_cnt <= base_s_cnt || b_send_cnt <= base_b_cnt || x_send_cnt <= base_x_cnt) begin
      errors = errors + 1;
      $display("FAIL: insert send taps missing s=%0d b=%0d x=%0d",
               s_send_cnt - base_s_cnt, b_send_cnt - base_b_cnt, x_send_cnt - base_x_cnt);
    end else begin
      ok_f = 1'b0;
      for (i = base_s_cnt; i < s_send_cnt; i = i + 1)
        if ($signed(s_send_cap[i % 128][23:0]) === 24'sd100000) ok_f = 1'b1;
      if (!ok_f) begin
        errors = errors + 1;
        $display("FAIL: Strip 0 send tap did not capture dry 100000");
      end
      ok_f = 1'b0;
      for (i = base_b_cnt; i < b_send_cnt; i = i + 1)
        if ($signed(b_send_cap[i % 128][1*24 +: 24]) === -24'sd200000) ok_f = 1'b1;
      if (!ok_f) begin
        errors = errors + 1;
        $display("FAIL: Bus 1 post-DSP send tap did not capture -200000");
      end
    end

    // Direct-Thru bypass on Strip 0 overrides insert return with dry 100000
    bypass_strip_ins = 4'b0001;
    base_pdc = pdc_cnt;
    send_tdm_frame(tdm_frm);
    send_tdm_frame('0);
    found_idx = -1;
    guard = 0;
    while (found_idx < 0 && guard < 4000) begin
      @(posedge clk);
      for (i = base_pdc; i < pdc_cnt; i = i + 1) begin
        if ($signed(pdc_cap_buf[i % 128][0*24 +: 24]) === 24'sd100000) found_idx = i;
      end
      guard = guard + 1;
    end
    if (found_idx < 0) begin
      errors = errors + 1;
      $display("FAIL: Strip 0 Direct-Thru bypass did not restore dry 100000");
    end

    // Disable test inserts before PDC/Ping checks
    bypass_strip_ins    = 4'b0000;
    strip_ins_ret_valid = '0;
    bus_ins_ret_valid   = '0;
    mtx_ins_ret_valid   = '0;
    commit_insert(STG_STRIP,  2'd0, 1'b0, 1'b0, 1'b0, 8'd0, 8'd0, 4'd0, ok_f, rej_f, fc_out);
    commit_insert(STG_BUS,    2'd1, 1'b0, 1'b0, 1'b0, 8'd0, 8'd0, 4'd0, ok_f, rej_f, fc_out);
    commit_insert(STG_MATRIX, 2'd2, 1'b0, 1'b0, 1'b0, 8'd0, 8'd0, 4'd0, ok_f, rej_f, fc_out);
    $display("INFO: Test 4 (Insert loops + Direct-Thru + loop guard) done, errors=%0d", errors);

    // =========================================================================
    // Test 5: BRAM alignment delay, opt-in/capped per-bus PDC, & Ping Insert
    // =========================================================================
    // 5a: Opt-in PDC cap check: ch0 L=10, ch1 L=2 (opted in), ch2 L=14 (excluded)
    @(negedge clk);
    pdc_bus_en     = 1'b1;
    pdc_ch_en      = 4'b0011;
    pdc_cap        = 5'd4;
    pdc_l_internal = {5'd0, 5'd14, 5'd2, 5'd10};
    #1;
    if (pdc_group_l_max !== 6'd10 ||
        pdc_target_delay[0*PDC_DELAY_W +: PDC_DELAY_W] !== 5'd0 ||
        pdc_target_delay[1*PDC_DELAY_W +: PDC_DELAY_W] !== 5'd4 ||
        pdc_target_delay[2*PDC_DELAY_W +: PDC_DELAY_W] !== 5'd0 ||
        pdc_clamped !== 4'b0010) begin
      errors = errors + 1;
      $display("FAIL: PDC opt-in/cap mismatch lmax=%0d tgt=%h clamp=%b",
               pdc_group_l_max, pdc_target_delay, pdc_clamped);
    end
    // Opt-out IEM monitor bypass
    pdc_bus_en = 1'b0;
    #1;
    if (pdc_target_delay !== '0 || pdc_clamped !== 4'b0000) begin
      errors = errors + 1;
      $display("FAIL: PDC bus_en=0 bypass failed tgt=%h clamp=%b", pdc_target_delay, pdc_clamped);
    end

    // 5b: Manual BRAM alignment delay d_manual[0] = 2 vs d_manual[1] = 0
    pdc_d_manual = {5'd0, 5'd0, 5'd0, 5'd2};
    wait_pdc_beats(PDC_XF_SH * 2 + 4); // settle 4-sample crossfade
    if (pdc_active_delay[0*PDC_DELAY_W +: PDC_DELAY_W] !== 5'd2) begin
      errors = errors + 1;
      $display("FAIL: PDC active_delay[0]=%0d exp 2", pdc_active_delay[0*PDC_DELAY_W +: PDC_DELAY_W]);
    end
    base_pdc = pdc_cnt;
    tdm_frm = '0;
    tdm_frm[0*24 +: 24] = 24'sd800000;  // -> Mtx0 (delayed 2 frames)
    tdm_frm[2*24 +: 24] = 24'sd500000;  // -> Mtx1 (delayed 0 frames)
    send_tdm_frame(tdm_frm);
    send_tdm_frame('0);
    send_tdm_frame('0);
    send_tdm_frame('0);
    wait_pdc_beats(6);
    ch0_idx = -1;
    ch1_idx = -1;
    for (i = base_pdc; i < pdc_cnt; i = i + 1) begin
      if ($signed(pdc_cap_buf[i % 128][0*24 +: 24]) === 24'sd800000) ch0_idx = i;
      if ($signed(pdc_cap_buf[i % 128][1*24 +: 24]) === 24'sd500000) ch1_idx = i;
    end
    if (ch0_idx < 0 || ch1_idx < 0 || (ch0_idx - ch1_idx) !== 2) begin
      errors = errors + 1;
      $display("FAIL: BRAM alignment delay offset ch0=%0d ch1=%0d (exp diff 2)", ch0_idx, ch1_idx);
    end
    // Return d_manual to 0 and settle before Ping check
    pdc_d_manual = '0;
    wait_pdc_beats(6);

    // 5c: Ping Insert trigger, downstream mute, impulse emit, inverted return latch (D=3)
    saw_mute_zero = 1'b1;
    ping_imp_cnt  = 0;
    rx_drv_next   = {24'd0, 24'd0, 24'd0, 24'sd700000};
    @(negedge clk);
    pdc_ping_start = 4'b0001;
    @(negedge clk);
    pdc_ping_start = 4'b0000;
    @(posedge clk); #1;
    if (pdc_ping_busy[0] !== 1'b1 || pdc_ping_mute[0] !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: Ping Insert did not assert busy/mute busy=%b mute=%b",
               pdc_ping_busy[0], pdc_ping_mute[0]);
    end
    // Wait for impulse emit on pdc_insert_send_out[23:0]
    guard = 0;
    while (ping_imp_cnt == 0 && guard < 2000) begin
      @(posedge clk);
      if (pdc_out_valid && pdc_ping_mute[0] && pdc_audio_out[23:0] !== 24'd0) saw_mute_zero = 1'b0;
      guard = guard + 1;
    end
    if (ping_imp_cnt !== 1 || ping_send_seen !== PDC_IMP_AMP) begin
      errors = errors + 1;
      $display("FAIL: Ping impulse not emitted cnt=%0d val=%h", ping_imp_cnt, ping_send_seen);
    end
    // ping_imp_cnt increments on the first P_WAIT sample_tick (ping_cnt_q: 0->1),
    // so wait 2 more sample_ticks (ping_cnt_q: 1->2->3) before returning -IMP_AMP.
    i = 0;
    while (i < 2) begin
      @(posedge clk);
      if (pdc_out_valid && pdc_ping_mute[0] && pdc_audio_out[23:0] !== 24'd0) saw_mute_zero = 1'b0;
      if (pdc_sample_tick) i = i + 1;
    end
    @(negedge clk);
    pdc_insert_return_in[23:0] = -PDC_IMP_AMP;
    guard = 0;
    while (pdc_ping_done[0] !== 1'b1 && guard < 2000) begin
      @(posedge clk);
      if (pdc_out_valid && pdc_ping_mute[0] && pdc_audio_out[23:0] !== 24'd0) saw_mute_zero = 1'b0;
      guard = guard + 1;
    end
    @(negedge clk);
    pdc_insert_return_in = '0;
    rx_drv_next          = '0;
    if (pdc_ping_valid[0] !== 1'b1 || pdc_ping_busy[0] !== 1'b0 || pdc_ping_mute[0] !== 1'b0 ||
        pdc_ping_latency[PDC_DELAY_W-1:0] !== 5'd3 || !saw_mute_zero) begin
      errors = errors + 1;
      $display("FAIL: Ping latch valid=%b busy=%b mute=%b lat=%0d(exp 3) mute_zero=%b",
               pdc_ping_valid[0], pdc_ping_busy[0], pdc_ping_mute[0],
               pdc_ping_latency[PDC_DELAY_W-1:0], saw_mute_zero);
    end
    $display("INFO: Test 5 (PDC + BRAM alignment + Ping Insert) done, errors=%0d", errors);

    // =========================================================================
    // Test 6: PTPv2 HW timestamper + 2-step exchange -> ptp_vcxo_pi_servo
    // =========================================================================
    saw_servo = 1'b0;
    saw_dac   = 1'b0;
    lat_off   = 32'sd0;
    lat_dly   = 32'sd0;
    lat_dac   = 16'd0;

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
      $display("FAIL: PTP Sync not trapped to cpu_rx frames=%0d", cpu_rx_frames);
    end

    build_ptp_l2(4'h8, 16'd44, 8'h00, 64'd0, 64'hAA00_0000_0000_0001, 16'd1, 48'd1, 32'd1000, plen);
    send_eth_p0(plen);
    repeat (8) @(posedge clk);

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
    if (saw_servo !== 1'b1 || lat_off !== 32'sd100 || lat_dly !== 32'sd400 ||
        saw_dac !== 1'b1 || lat_dac >= 16'h8000) begin
      errors = errors + 1;
      $display("FAIL: PTP servo saw=%b off=%0d dly=%0d dac=%h", saw_servo, lat_off, lat_dly, lat_dac);
    end
    $display("INFO: Test 6 (PTP HW TS + VCXO PI servo) done, errors=%0d dac=%h", errors, lat_dac);

    // =========================================================================
    // Test 7: AES67 RTP/L24 TX encap (ST 2022-7 dup) and RX decap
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
      $display("FAIL: AES67 ST2022-7 dup P0(f=%0d,l=%0d) P1(f=%0d,l=%0d)",
               eth_p0_frames, eth_p0_len, eth_p1_frames, eth_p1_len);
    end else begin
      csum_sum = 20'd0;
      for (i = 14; i < 34; i = i + 2) begin
        csum_sum = csum_sum + {4'd0, eth_p0_cap[i], eth_p0_cap[i+1]};
      end
      csum_acc = csum_sum[15:0] + {12'd0, csum_sum[19:16]};
      if (csum_acc !== 16'hFFFF || sw_st2022_7_dup_cnt !== (dup_before + 16'd1)) begin
        errors = errors + 1;
        $display("FAIL: AES67 checksum=%h dup=%0d", csum_acc, sw_st2022_7_dup_cnt);
      end
    end

    for (i = 0; i < AES_ETH_B; i = i + 1) pkt_buf[i] = eth_p0_cap[i];
    send_eth_p0(AES_ETH_B);
    guard = 0;
    while (aes67_rx_primed !== 1'b1 && guard < 600) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (aes67_rx_ssrc_locked !== 1'b1 || aes67_rx_primed !== 1'b1) begin
      errors = errors + 1;
      $display("FAIL: AES67 RX decap did not lock/prime");
    end
    @(negedge clk); aes67_rx_playout_tick = 1'b1;
    @(negedge clk); aes67_rx_playout_tick = 1'b0;
    if (aes67_rx_audio_valid !== 1'b1 || aes67_rx_audio_data !== aes_pat0 ||
        aes67_rx_malformed_cnt !== 16'd0 || aes67_rx_pkt_cnt !== 16'd1) begin
      errors = errors + 1;
      $display("FAIL: AES67 RX audio0 mismatch valid=%b got=%h", aes67_rx_audio_valid, aes67_rx_audio_data);
    end
    $display("INFO: Test 7 (AES67 TX encap/dup + RX decap) done, errors=%0d", errors);

    // =========================================================================
    // Test 8: PCIe XDMA BAR0 v1.0 AXI4-Lite + C2H/H2C insert path handshake
    // =========================================================================
    axil_read(8'h34, rd32, resp);
    if (resp !== 2'b00 || rd32 !== 32'h4136_0100) begin
      errors = errors + 1;
      $display("FAIL: PCIe ABI_VERSION got=%h", rd32);
    end
    axil_read(8'h30, rd32, resp);
    if (resp !== 2'b00 || rd32 !== {8'(PCIE_L), 8'd16, 8'(PCIE_B), 8'(PCIE_CH)}) begin
      errors = errors + 1;
      $display("FAIL: PCIe GEOMETRY got=%h", rd32);
    end
    axil_write(8'h04, 32'hDEAD_0000, resp);
    axil_write(8'h00, 32'h0000_0001, resp);
    axil_write(8'h14, 32'h0000_0042, resp);
    if (pcie_ctrl_enable !== 1'b1 || pcie_tx_ring_base[31:0] !== 32'hDEAD_0000 ||
        pcie_doorbell_seq !== 16'h0042) begin
      errors = errors + 1;
      $display("FAIL: PCIe BAR0 write failed");
    end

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
        c2h_cnt = c2h_cnt + 1;
      end
      guard = guard + 1;
    end
    if (c2h_cnt !== (PCIE_NW + 1) || c2h_cap[0] !== 32'hA601_0000) begin
      errors = errors + 1;
      $display("FAIL: C2H packet cnt=%0d hdr=%h", c2h_cnt, c2h_cap[0]);
    end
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
    axil_read(8'h38, rd32, resp);
    if (resp !== 2'b00 || rd32 !== 32'd0) begin
      errors = errors + 1;
      $display("FAIL: PCIe SHIM_ERR_CNT non-zero: %h", rd32);
    end
    $display("INFO: Test 8 (PCIe XDMA BAR0 + C2H/H2C) done, errors=%0d", errors);

    // =========================================================================
    // Test 9: Open LVDS-EXP v1.0 loopback handshake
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
    guard = 0;
    while (!(lvds_rx_valid === 1'b1 && lvds_rx_data === lvds_pat) && guard < 1000) begin
      @(posedge clk);
      guard = guard + 1;
    end
    if (lvds_rx_data !== lvds_pat || lvds_crc_err_cnt !== 16'd0) begin
      errors = errors + 1;
      $display("FAIL: LVDS payload/CRC mismatch crc_err=%0d", lvds_crc_err_cnt);
    end
    lvds_tx_valid = 1'b0;
    $display("INFO: Test 9 (LVDS-EXP loopback) done, errors=%0d", errors);

    // =========================================================================
    // Test 10: Mid-stream re-reset recovery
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
