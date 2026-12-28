// -----------------------------------------------------------------------------
// tb_mixer_fpga_top_lower_interop -- File-driven Icarus 12.0 interop testbench
//   verifying C99 dsp_fpga_lower.c + fpga_ctrl_spi.c SPI2 frames verbatim
//   against fpga/rtl/mixer_fpga_top.sv (M3A_NUM_REGS=64, ECO-006).
//
// Driven by tools/test_dsp_fpga_lower_interop.py.
// All insert/PDC/console control is driven EXCLUSIVELY over SPI2 (top-level
// con_cfg_*, ins_*, bypass_*_ins, pdc_* inputs stay tied to 0).
//
// +TXHEX directives:
//   <hex bytes>                         : SPI Mode-0 frame; emits hex MISO line
//   WAITFRAMES <N>                      : wait N m3a_frame_tick edges
//   RESET_MON                           : clear one-shot & insert-commit monitors
//   ASSERT_NO_ONESHOT                   : fatal if any one-shot pulse fired
//   ASSERT_NO_INS_COMMIT                : fatal if any replay insert commit fired
//   PING_DRIVE <ch> <wait_ticks> <hex>  : wait for PING_IMPULSE_AMP, return <hex>
//   SEND_TDM <s0> <s1> <s2> <s3>        : queue 24-bit hex TDM8 frame
//
// Prints "TB_MIXER_FPGA_TOP_LOWER_INTEROP: PASS" on clean completion.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module tb_mixer_fpga_top_lower_interop #(parameter integer WIDE = 0);

  localparam int unsigned M3A_NC      = WIDE ? 32 : 8;  // 8-ch => M3A_BBR=2, M3A_DESC_BASE=4 (matches dsp_fpga_lower.h)
  localparam int unsigned M3A_CPB     = 2;
  localparam int unsigned M3A_RAMP    = 4;
  localparam int unsigned M3A_HB_TO   = 64;
  localparam int unsigned M3A_REGS    = 64;
  localparam int unsigned M3A_EPOCH_W = 16;

  localparam int unsigned CON_NS      = WIDE ? 32 : 8;
  localparam int unsigned CON_NB      = WIDE ? 32 : 2;
  localparam int unsigned CON_NM      = 2;
  localparam int unsigned CON_NX      = 4;
  localparam int unsigned CON_CFGW    = WIDE ? 5 : 3;
  localparam int unsigned CON_SRCW    = WIDE ? 5 : 3;
  localparam int unsigned INS_ID_W    = 8;

  localparam int unsigned PDC_MAX_D   = 16;
  localparam int unsigned PDC_XF_SH   = 2;
  localparam int unsigned PDC_P_TO    = 12;
  localparam int unsigned PDC_DELAY_W = $clog2(PDC_MAX_D + 1);
  localparam int unsigned PDC_LAT_W   = PDC_DELAY_W + 1;
  localparam logic signed [23:0] PDC_IMP_AMP = 24'sh400000;

  localparam int unsigned AES_CH      = 2;
  localparam int unsigned AES_SPP     = 2;
  localparam int unsigned AES_JB      = 4;
  localparam int unsigned AES_FILL_W  = $clog2(AES_JB + 1);
  localparam int unsigned SW_MAX_B    = 256;
  localparam int unsigned SW_MIN_B    = 60;
  localparam int unsigned SW_FDB      = 4;
  localparam int unsigned SW_IDX_W    = 2;
  localparam int unsigned CNT_W       = 16;
  localparam int unsigned PCIE_CH     = 4;
  localparam int unsigned PCIE_B      = 8;
  localparam int unsigned LVDS_CH     = 4;
  localparam int unsigned LVDS_DIV    = 2;
  localparam int unsigned LVDS_FSYMS  = 64;
  localparam int unsigned LVDS_FSF    = 4;

  localparam int HALF_NS   = 80;  // 8 clk @ 100 MHz
  localparam int MAX_BYTES = 69;

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst = 1'b1;

  wire        m3a_rx_bclk_out, m3a_rx_fsync_out, m3a_tx_bclk_out, m3a_tx_fsync_out, m3a_tx_sd_out;
  logic       m3a_rx_sd_in = 1'b0;
  wire        m3a_frame_tick;
  wire        active_is_backup, fault_latched;
  wire [2:0]  xfade_pos;
  wire        sat_sticky, sat_any;
  wire [CON_NB-1:0]    xb_sb_sat;
  wire [CON_NM-1:0]    xb_bm_sat;
  wire [CON_NX-1:0]    xb_mm_sat;
  wire [CON_NS*25-1:0] strip_gr_meter;
  wire [CON_NB*25-1:0] bus_gr_meter;
  wire [CON_NM*25-1:0] main_gr_meter;
  wire [31:0] m3a_rx_overrun_cnt, m3a_tx_underrun_cnt;

  wire [CON_NB*24-1:0] bus_tap_out;
  wire                 bus_tap_valid;
  wire [CON_NM*24-1:0] main_tap_out;
  wire                 main_tap_valid;
  wire                 con_replay_busy;

  wire [CON_NS*24-1:0] strip_ins_send_data;
  wire [CON_NS-1:0]    strip_ins_send_valid;
  wire [CON_NX*24-1:0] mtx_ins_send_data;
  wire [CON_NX-1:0]    mtx_ins_send_valid;
  wire [CON_NB*24-1:0] bus_ins_send_data;
  wire [CON_NB-1:0]    bus_ins_send_valid;
  wire [CON_NM*24-1:0] main_ins_send_data;
  wire [CON_NM-1:0]    main_ins_send_valid;

  wire [3:0]           ins_cfg_ready, ins_commit_ok, ins_fault_latched, ins_fault_reject_pulse;
  wire [7:0]           ins_fault_code;
  wire [4*CON_CFGW-1:0] ins_fault_chan;
  wire [63:0]          ins_reject_count;
  wire                 any_fault_latched, any_fault_reject_pulse;

  wire                 pdc_sample_tick, pdc_out_valid;
  wire [CON_NX*24-1:0] pdc_audio_out;
  wire [CON_NX-1:0]    pdc_in_sat_flag, pdc_sat_flag;
  wire [PDC_LAT_W-1:0] pdc_group_l_max;
  wire [CON_NX*PDC_DELAY_W-1:0] pdc_target_delay, pdc_active_delay, pdc_ping_latency;
  wire [CON_NX-1:0]    pdc_clamped, pdc_xfade_active;
  wire [CON_NX*(PDC_XF_SH+1)-1:0] pdc_xfade_pos;
  logic [CON_NX*24-1:0] pdc_insert_return_in = '0;
  wire [CON_NX*24-1:0] pdc_insert_send_out;
  wire [CON_NX-1:0]    pdc_ping_busy, pdc_ping_mute, pdc_ping_done, pdc_ping_timeout, pdc_ping_valid;

  logic       spi_sclk = 1'b0, spi_cs_n = 1'b1, spi_mosi = 1'b0;
  wire        spi_miso, spi_irq_n;
  wire        commit_pending, commit_applied, shadow_dirty;
  wire [M3A_EPOCH_W-1:0] active_epoch;
  wire [15:0] drop_conflict_cnt;

  mixer_fpga_top #(
      .PATCH_ENABLE(WIDE), .STRIP_DELAY_ENABLE(WIDE), .M3A_NUM_CHANNELS(M3A_NC), .FS_HZ(48000), .M3A_RAMP_SAMPLES(M3A_RAMP),
      .M3A_XFADE_SHIFT(2), .M3A_HB_TIMEOUT_CYCLES(M3A_HB_TO),
      .M3A_RECOVER_HOLD_SAMPLES(8), .M3A_CLK_PER_BCLK(M3A_CPB),
      .M3A_NUM_REGS(M3A_REGS), .M3A_EPOCH_W(M3A_EPOCH_W), .SPI_MAX_WORDS(16),
      .CONSOLE_N_STRIPS(CON_NS), .CONSOLE_N_BUSES(CON_NB),
      .CONSOLE_N_MAIN(CON_NM), .CONSOLE_N_MATRIX(CON_NX),
      .CONSOLE_COEFF_FRAC(33), .CONSOLE_SEQ_BAND(1), .CONSOLE_SEQ_MAC(1),
      .INS_ID_W(INS_ID_W), .INS_ALLOW_EXT_SELF_ID(1'b0),
      .PDC_MAX_DELAY(PDC_MAX_D), .PDC_XFADE_SHIFT(PDC_XF_SH),
      .PDC_PING_TIMEOUT_SAMPLES(PDC_P_TO), .PDC_PING_IMPULSE_AMP(PDC_IMP_AMP),
      .AES67_N_CH(AES_CH), .AES67_SPP(AES_SPP), .AES67_JB_SLOTS(AES_JB),
      .SW_MAX_FRAME_BYTES(SW_MAX_B), .SW_MIN_FRAME_BYTES(SW_MIN_B),
      .SW_FDB_ENTRIES(SW_FDB), .SW_ENABLE_PTP_TS(1), .CNT_W(CNT_W),
      .PTP_RATE_SHIFT(4), .PTP_PHASE_CLAMP_NS(1000000),
      .PTP_LOCK_THRESH_NS(500), .PTP_UNLOCK_THRESH_NS(1000),
      .PTP_LOCK_COUNT(4), .PTP_P_BLANK_UPDATES(2),
      .PCIE_N_CH(PCIE_CH), .PCIE_B(PCIE_B), .PCIE_L(20), .PCIE_R(4),
      .PCIE_RX_SLOTS(4), .PCIE_RING_SLOTS(16), .PCIE_AXIL_ADDR_W(8),
      .LVDS_N_CH(LVDS_CH), .LVDS_SYM_DIV(LVDS_DIV), .LVDS_FRAME_SYMS(LVDS_FSYMS),
      .LVDS_FRAMES_PER_SF(LVDS_FSF), .LVDS_LOCK_THRESH(2), .LVDS_CRC_ERR_LIMIT(2),
      .LVDS_RX_TIMEOUT_CYC(2 * LVDS_FSYMS * LVDS_DIV)
  ) dut (
      .patch_local({M3A_NC{8'd0}}),
      .patch_strip({CON_NS{8'hff}}), .patch_aes({AES_CH{8'hff}}),
      .patch_pcie({PCIE_CH{8'hff}}), .patch_lvds({LVDS_CH{8'hff}}),
      .patch_rx_overrun(), .patch_tx_overrun(),
      .clk(clk), .rst(rst),
      .m3a_rx_bclk_out(m3a_rx_bclk_out), .m3a_rx_fsync_out(m3a_rx_fsync_out),
      .m3a_rx_sd_in(m3a_rx_sd_in),
      .m3a_tx_bclk_out(m3a_tx_bclk_out), .m3a_tx_fsync_out(m3a_tx_fsync_out),
      .m3a_tx_sd_out(m3a_tx_sd_out), .m3a_frame_tick(m3a_frame_tick),
      .unit_b_in('0), .unit_b_ok(1'b1),
      .active_is_backup(active_is_backup), .fault_latched(fault_latched),
      .xfade_pos(xfade_pos), .hard_mute(1'b0), .sat_clear(1'b0),
      .sat_sticky(sat_sticky), .sat_any(sat_any),
      .xb_sb_sat(xb_sb_sat), .xb_bm_sat(xb_bm_sat), .xb_mm_sat(xb_mm_sat),
      .strip_gr_meter(strip_gr_meter), .bus_gr_meter(bus_gr_meter), .main_gr_meter(main_gr_meter),
      .m3a_rx_overrun_cnt(m3a_rx_overrun_cnt), .m3a_tx_underrun_cnt(m3a_tx_underrun_cnt),
      .bus_tap_out(bus_tap_out), .bus_tap_valid(bus_tap_valid),
      .main_tap_out(main_tap_out), .main_tap_valid(main_tap_valid),
      .con_replay_busy(con_replay_busy),
      .bypass_strip_eq('0), .bypass_strip_band('0), .bypass_strip_comp('0), .bypass_strip_ins('0),
      .bypass_bus_eq('0), .bypass_bus_band('0), .bypass_bus_comp('0), .bypass_bus_ins('0),
      .bypass_main_eq('0), .bypass_main_band('0), .bypass_main_comp('0), .bypass_main_ins('0),
      .bypass_mtx_ins('0),
      .con_cfg_we(1'b0), .con_cfg_commit(1'b0), .con_cfg_stage(2'd0), .con_cfg_block(2'd0),
      .con_cfg_chan('0), .con_cfg_band(3'd0), .con_cfg_src('0), .con_cfg_addr(3'd0),
      .con_cfg_wdata(35'sd0), .con_cfg_ftype(3'd0), .con_cfg_det(1'b0),
      .strip_ins_send_data(strip_ins_send_data), .strip_ins_send_valid(strip_ins_send_valid),
      .strip_ins_ret_data('0), .strip_ins_ret_valid('0),
      .bus_ins_send_data(bus_ins_send_data), .bus_ins_send_valid(bus_ins_send_valid),
      .bus_ins_ret_data('0), .bus_ins_ret_valid('0),
      .main_ins_send_data(main_ins_send_data), .main_ins_send_valid(main_ins_send_valid),
      .main_ins_ret_data('0), .main_ins_ret_valid('0),
      .mtx_ins_send_data(mtx_ins_send_data), .mtx_ins_send_valid(mtx_ins_send_valid),
      .mtx_ins_ret_data('0), .mtx_ins_ret_valid('0),
      .ins_en(1'b0), .ins_tap_post(1'b0), .ins_ext_rt(1'b0),
      .ins_dst_id(8'd0), .ins_src_id(8'd0), .ins_bus_zd_mask('0),
      .ins_fault_clear(4'd0),
      .ins_cfg_ready(ins_cfg_ready), .ins_commit_ok(ins_commit_ok),
      .ins_fault_latched(ins_fault_latched), .ins_fault_reject_pulse(ins_fault_reject_pulse),
      .ins_fault_code(ins_fault_code), .ins_fault_chan(ins_fault_chan),
      .ins_reject_count(ins_reject_count),
      .any_fault_latched(any_fault_latched), .any_fault_reject_pulse(any_fault_reject_pulse),
      .pdc_sample_tick(pdc_sample_tick), .pdc_out_valid(pdc_out_valid),
      .pdc_audio_out(pdc_audio_out), .pdc_in_sat_flag(pdc_in_sat_flag), .pdc_sat_flag(pdc_sat_flag),
      .pdc_bus_en(1'b0), .pdc_ch_en('0), .pdc_cap('0), .pdc_l_internal('0),
      .pdc_insert_lat_use_ext('0), .pdc_ext_insert_latency('0), .pdc_d_manual('0),
      .pdc_group_l_max(pdc_group_l_max), .pdc_target_delay(pdc_target_delay),
      .pdc_active_delay(pdc_active_delay), .pdc_clamped(pdc_clamped),
      .pdc_xfade_active(pdc_xfade_active), .pdc_xfade_pos(pdc_xfade_pos),
      .pdc_ping_start('0), .pdc_ping_abort('0), .pdc_ping_thresh(24'd0),
      .pdc_insert_return_in(pdc_insert_return_in), .pdc_insert_send_out(pdc_insert_send_out),
      .pdc_ping_busy(pdc_ping_busy), .pdc_ping_mute(pdc_ping_mute),
      .pdc_ping_done(pdc_ping_done), .pdc_ping_timeout(pdc_ping_timeout),
      .pdc_ping_valid(pdc_ping_valid), .pdc_ping_latency(pdc_ping_latency),
      .spi_sclk(spi_sclk), .spi_cs_n(spi_cs_n), .spi_mosi(spi_mosi),
      .spi_miso(spi_miso), .spi_irq_n(spi_irq_n), .scene_recall(1'b0),
      .commit_pending(commit_pending), .commit_applied(commit_applied),
      .active_epoch(active_epoch), .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .eth_rx_axis_tdata('0), .eth_rx_axis_tvalid('0), .eth_rx_axis_tready(),
      .eth_rx_axis_tlast('0), .eth_rx_axis_tuser('0),
      .eth_tx_axis_tdata(), .eth_tx_axis_tvalid(), .eth_tx_axis_tready(2'b11),
      .eth_tx_axis_tlast(),
      .cpu_tx_axis_tdata('0), .cpu_tx_axis_tvalid(1'b0), .cpu_tx_axis_tready(),
      .cpu_tx_axis_tlast(1'b0), .cpu_tx_axis_tuser(1'b0),
      .cpu_rx_axis_tdata(), .cpu_rx_axis_tvalid(), .cpu_rx_axis_tready(1'b1),
      .cpu_rx_axis_tlast(),
      .cfg_sw_port_fwd_en(3'b111), .cfg_sw_port_link_up(2'b11),
      .cfg_sw_rx_drop_on_busy(1'b0), .cfg_sw_learn_en(1'b1),
      .cfg_sw_uuc_flood_en(1'b1), .cfg_sw_mcast_flood_en(1'b1),
      .cfg_sw_ptp_trap_local(1'b1), .cfg_sw_domain_filter_en(1'b0),
      .cfg_sw_ptp_domain(8'd0), .cfg_sw_ptp_servo_port(2'd0),
      .cfg_sw_st2022_7_dup_en(1'b1), .cfg_sw_st2022_7_rx_mode(2'b00),
      .fdb_wr_en(1'b0), .fdb_wr_idx('0), .fdb_wr_valid(1'b0), .fdb_wr_mac('0),
      .fdb_wr_port_mask('0), .fdb_wr_static(1'b0),
      .sw_rx_ok_cnt(), .sw_tx_ok_cnt(), .sw_drop_err_cnt(), .sw_drop_runt_cnt(),
      .sw_drop_ovf_cnt(), .sw_drop_filter_cnt(), .sw_drop_busy_cnt(), .sw_st2022_7_dup_cnt(),
      .ptp_time_in('0), .cfg_ptp_holdover_en(1'b0), .cfg_ptp_kp_q(16'd0),
      .cfg_ptp_ki_q(16'd0), .cfg_ptp_max_step_lsb(16'd0),
      .ptp_rx_ts_valid(), .ptp_tx_ts_valid(), .ptp_rx_ts_event_cnt(), .ptp_tx_ts_event_cnt(),
      .servo_sample_valid(), .servo_phase_err_ns(), .servo_path_delay_ns(),
      .servo_gm_switch_pulse(), .servo_gm_clock_id(),
      .vcxo_dac_code(), .vcxo_dac_valid(), .vcxo_locked(), .vcxo_sat_hi(), .vcxo_sat_lo(),
      .cfg_aes67_dst_mac('0), .cfg_aes67_src_mac('0), .cfg_aes67_src_ip('0),
      .cfg_aes67_dst_ip('0), .cfg_aes67_udp_src_port('0), .cfg_aes67_udp_dst_port('0),
      .cfg_aes67_payload_type('0), .cfg_aes67_tx_ssrc('0), .cfg_aes67_tx_init_seq('0),
      .cfg_aes67_tx_init_ts('0), .cfg_aes67_tx_en(1'b0), .cfg_aes67_tx_marker(1'b0),
      .cfg_aes67_rx_en(1'b0), .cfg_aes67_rx_flush(1'b0),
      .cfg_aes67_jb_depth_pkts(AES_FILL_W'(1)),
      .aes67_tx_audio_valid(1'b0), .aes67_tx_audio_ready(), .aes67_tx_audio_data('0),
      .aes67_rx_playout_tick(1'b0), .aes67_rx_audio_valid(), .aes67_rx_audio_data(),
      .aes67_rx_audio_underrun(), .aes67_rx_ssrc_locked(), .aes67_rx_locked_ssrc(),
      .aes67_rx_primed(), .aes67_rx_playout_ts(), .aes67_rx_fill_pkts(),
      .aes67_tx_pkt_cnt(), .aes67_rx_pkt_cnt(), .aes67_rx_malformed_cnt(),
      .aes67_rx_late_cnt(), .aes67_rx_overrun_cnt(), .aes67_rx_dup_cnt(),
      .aes67_rx_underrun_cnt(), .aes67_rx_seq_gap_cnt(),
      .pcie_x_in('0), .pcie_x_valid(1'b0), .pcie_x_ready(), .pcie_y_out(),
      .pcie_sat_flag(), .pcie_y_valid(), .pcie_y_ready(1'b1),
      .s_axil_awaddr('0), .s_axil_awvalid(1'b0), .s_axil_awready(),
      .s_axil_wdata('0), .s_axil_wstrb('0), .s_axil_wvalid(1'b0), .s_axil_wready(),
      .s_axil_bresp(), .s_axil_bvalid(), .s_axil_bready(1'b1),
      .s_axil_araddr('0), .s_axil_arvalid(1'b0), .s_axil_arready(),
      .s_axil_rdata(), .s_axil_rresp(), .s_axil_rvalid(), .s_axil_rready(1'b1),
      .m_axis_c2h_tdata(), .m_axis_c2h_tvalid(), .m_axis_c2h_tready(1'b1), .m_axis_c2h_tlast(),
      .s_axis_h2c_tdata('0), .s_axis_h2c_tvalid(1'b0), .s_axis_h2c_tready(), .s_axis_h2c_tlast(1'b0),
      .pcie_ctrl_enable(), .pcie_tx_ring_base(), .pcie_rx_ring_base(),
      .pcie_doorbell_pulse(), .pcie_doorbell_seq(), .pcie_wd_state(), .pcie_wd_a_q(),
      .pcie_miss_pulse(), .pcie_recov_pulse(), .pcie_dma_rx_discard(),
      .lvds_prsnt_n(1'b1), .lvds_tx_cap_flags('0), .lvds_tx_data('0),
      .lvds_tx_valid(1'b0), .lvds_tx_ready(), .lvds_rx_data(), .lvds_rx_valid(),
      .lvds_rx_ready(1'b1), .lvds_tx_lane_data(), .lvds_tx_sym_tick(), .lvds_tx_oe(),
      .lvds_rx_lane_data('0), .lvds_rx_sym_valid(1'b0),
      .lvds_tx_frame_tick(), .lvds_tx_superframe_sync(), .lvds_superframe_sync(),
      .lvds_link_up(), .lvds_proto_compat(), .lvds_rx_hdr(),
      .lvds_crc_err_cnt(), .lvds_sync_loss_cnt(), .lvds_tx_underrun_cnt(), .lvds_rx_overrun_cnt()
  );

  if (WIDE) begin : g_check_wide
    initial begin
      wait (rst == 0);
      wait (dut.u_console.g_strip_delay.u_align.cur_delay_q[31] === 11'd3);
      if (dut.u_console.g_strip_delay.u_align.cur_delay_q[0] !== 0)
        $fatal(1, "strip delay alias");
      // Inject a single sample immediately after compression. Count accepted
      // frames, including a stall at the post-insert boundary.
      for (integer n = 0; n < 4; n++) begin
        @(negedge clk);
        if (n == 0) force dut.u_console.s_cp_pack = {24'h345678, 744'd0};
        else force dut.u_console.s_cp_pack = 768'd0;
        do @(posedge clk); while (!dut.u_console.g_strip_delay.take);
        @(negedge clk);
        release dut.u_console.s_cp_pack;
        if (n == 3) force dut.u_console.s_post_ready = 0;
        wait (dut.u_console.s_post_valid === 1'b1);
        @(negedge clk);
        if (dut.u_console.s_post_data[31*24 +: 24] !== (n == 3 ? 24'h345678 : 24'd0))
          $fatal(1, "wrong strip delay at accepted frame %0d", n);
        if (n == 3) begin
          repeat (3) begin
            @(negedge clk);
            if (!dut.u_console.s_post_valid || dut.u_console.strip_accept ||
                dut.u_console.s_post_data[31*24 +: 24] !== 24'h345678)
              $fatal(1, "strip delay changed under backpressure");
          end
          release dut.u_console.s_post_ready;
        end
      end
      $display("WIDE_DELAY_ACTIVE");
    end
    initial begin
      wait (rst == 0);
      wait (dut.u_console.u_xb_strip_to_bus.g_act[17][31] === 32'h40000000);
      @(negedge clk);
      if (dut.u_console.u_xb_strip_to_bus.g_act[1][15] !== 32'd0)
        $fatal(1, "upper index aliased a lower route");
      $display("WIDE_ROUTE_ACTIVE");
    end
  end

  // ---- Monitors for one-shot deduplication & stale replay checks ------------
  logic seen_oneshot = 1'b0;
  logic seen_ins_commit = 1'b0;
  always @(posedge clk) begin
    if (!rst) begin
      if (dut.spi_ins_fault_clear !== 4'd0 ||
          dut.spi_pdc_ping_start  !== '0   ||
          dut.spi_pdc_ping_abort  !== '0) begin
        seen_oneshot <= 1'b1;
      end
      if (dut.con_replay_busy && dut.rp_cfg_commit && dut.rp_cfg_block == 2'd3) begin
        seen_ins_commit <= 1'b1;
      end
    end
  end

  // ---- SPI Mode-0 master -----------------------------------------------------
  logic [7:0] txbuf [0:MAX_BYTES-1];
  logic [7:0] rxbuf [0:MAX_BYTES-1];

  task automatic spi_byte(input logic [7:0] tx, output logic [7:0] rx);
    begin
      for (int b = 7; b >= 0; b--) begin
        spi_mosi = tx[b];
        #(HALF_NS);
        spi_sclk = 1'b1;
        #1;
        rx[b] = spi_miso;
        #(HALF_NS - 1);
        spi_sclk = 1'b0;
      end
    end
  endtask

  task automatic spi_frame(input int nbytes);
    logic [7:0] rxb;
    int poll;
    begin
      spi_cs_n = 1'b0;
      #(HALF_NS);
      for (int i = 0; i < nbytes; i++) begin
        spi_byte(txbuf[i], rxb);
        rxbuf[i] = rxb;
      end
      #(HALF_NS);
      spi_cs_n = 1'b1;
      repeat (6) @(negedge clk);
      poll = 0;
      while ((dut.u_spi_bridge.state !== 3'd0 || con_replay_busy !== 1'b0) && poll < 300) begin
        @(negedge clk);
        poll = poll + 1;
      end
      if (poll >= 300)
        $fatal(1, "TB_MIXER_FPGA_TOP_LOWER_INTEROP: FAIL (bridge/replay busy timeout)");
      repeat (4) @(negedge clk);
    end
  endtask

  function automatic int hex_nibble(input byte ch);
    begin
      if (ch >= "0" && ch <= "9") hex_nibble = ch - "0";
      else if (ch >= "a" && ch <= "f") hex_nibble = ch - "a" + 10;
      else if (ch >= "A" && ch <= "F") hex_nibble = ch - "A" + 10;
      else hex_nibble = -1;
    end
  endfunction

  function automatic byte nibble_hex(input int v);
    begin
      nibble_hex = (v < 10) ? byte'("0" + v) : byte'("a" + v - 10);
    end
  endfunction

  function automatic string trim(input string s);
    int lo, hi;
    begin
      lo = 0;
      hi = s.len() - 1;
      while (lo <= hi && s.getc(lo) <= 8'h20) lo = lo + 1;
      while (hi >= lo && s.getc(hi) <= 8'h20) hi = hi - 1;
      if (hi < lo) trim = "";
      else trim = s.substr(lo, hi);
    end
  endfunction

  string txpath, rxpath, line, outline, cmd;
  int txfd, rxfd, nbytes, lo, hi, frames, arg0, arg1, arg2, guard;
  logic [23:0] ret_val;

  initial begin
    if (!$value$plusargs("TXHEX=%s", txpath))
      $fatal(1, "FAIL: missing +TXHEX");
    if (!$value$plusargs("RXHEX=%s", rxpath))
      $fatal(1, "FAIL: missing +RXHEX");

    repeat (6) @(posedge clk);
    @(negedge clk);
    rst = 1'b0;
    repeat (4) @(negedge clk);

    txfd = $fopen(txpath, "r");
    if (txfd == 0) $fatal(1, "FAIL: cannot open TXHEX");
    rxfd = $fopen(rxpath, "w");
    if (rxfd == 0) $fatal(1, "FAIL: cannot open RXHEX");

    frames = 0;
    while ($fgets(line, txfd) > 0) begin
      line = trim(line);
      if (line.len() == 0 || line.getc(0) == "#") continue;
      if (line.len() >= 10 && line.substr(0, 9) == "WAITFRAMES") begin
        void'($sscanf(line, "%s %d", cmd, arg0));
        repeat (arg0) @(posedge m3a_frame_tick);
        // Wait for any triggered replay to finish completely
        guard = 0;
        repeat (4) @(negedge clk);
        while (con_replay_busy !== 1'b0 && guard < 400) begin
          @(negedge clk);
          guard = guard + 1;
        end
        if (guard >= 400) $fatal(1, "FAIL: replay timeout after WAITFRAMES");
      end else if (line == "ASSERT_SURF_UNITY" || line == "ASSERT_SURF_MUTE") begin
        // Active target after a frame swap, not the SPI shadow or replay bus.
        if (dut.u_console.u_xb_strip_to_bus.g_act[1][2] !==
            ((line == "ASSERT_SURF_UNITY") ? 32'h40000000 : 32'h00000000))
          $fatal(1, "%s: unexpected active gain %h", line,
                 dut.u_console.u_xb_strip_to_bus.g_act[1][2]);
      end else if (line == "ASSERT_SURF_HPF" || line == "ASSERT_SURF_BELL") begin
        if (dut.u_console.g_strip_dsp[0].u_eq.act_ft[0][0] !==
            ((line == "ASSERT_SURF_HPF") ? 3'd3 : 3'd0))
          $fatal(1, "%s: active EQ type mismatch", line);
      end else if (line == "ASSERT_SURF_RMS") begin
        if (dut.u_console.g_bus_dsp[0].u_comp.act_det !== 1'b1)
          $fatal(1, "active bus compressor detector mismatch");
      end else if (line == "ASSERT_DOWNSTREAM_ON" || line == "ASSERT_DOWNSTREAM_OFF") begin
        if (dut.u_console.u_xb_bus_to_main.g_act[0][1] !==
            ((line == "ASSERT_DOWNSTREAM_ON") ? 32'h40000000 : 32'd0) ||
            dut.u_console.u_xb_to_matrix.g_act[2][0] !==
            ((line == "ASSERT_DOWNSTREAM_ON") ? 32'h40000000 : 32'd0))
          $fatal(1, "%s: downstream gains mismatch", line);
      end else if (line == "ASSERT_DELAY_ON" || line == "ASSERT_DELAY_OFF") begin
        if (dut.spi_strip_delay[11*(CON_NS-1) +: 11] !==
            (line == "ASSERT_DELAY_ON" ? 11'd3 : 11'd0))
          $fatal(1, "chain did not restore or disable strip delay");
      end else if (line == "ASSERT_STEREO_MAIN") begin
        if ($signed(dut.u_console.g_main_dsp[0].u_comp.act[0]) !== -524288 ||
            $signed(dut.u_console.g_main_dsp[1].u_comp.act[0]) !== -524288)
          $fatal(1, "stereo threshold mismatch at -16 dB Q9.15");
      end else if (line == "ASSERT_STEREO_THRU") begin
        if (dut.u_console.bypass_main_comp !== 2'b11)
          $fatal(1, "partial main bypass");
      end else if (line == "ASSERT_PATCH") begin
        if (dut.active_strip[8*(CON_NS-1) +: 8] !== 41 || dut.active_local[8*(WIDE ? 15 : 0) +: 8] !== 3 ||
            dut.active_aes[8 +: 8] !== 15 || dut.active_pcie[24 +: 8] !== 15 ||
            dut.active_lvds[24 +: 8] !== 15 || dut.pre_send !== 32'h80000000)
          $fatal(1, "patch selector mismatch %h %h %h %h %h %h", dut.active_strip,
                 dut.active_local, dut.active_aes, dut.active_pcie, dut.active_lvds, dut.pre_send);
        // Tag a real frame at the LVDS adapter and stall the accepted send.
        force dut.lvds_rx_data = 96'h123456_000000_000000_000000;
        force dut.lvds_rx_valid = 1;
        guard = 0;
        while (guard < 20000 && !(dut.u_console.s_out_valid === 1'b1 &&
               dut.u_console.send_data[24*(CON_NS-1) +: 24] === 24'h123456)) begin
          @(negedge clk);
          guard++;
        end
        release dut.lvds_rx_data;
        release dut.lvds_rx_valid;
        if (guard == 20000 || dut.u_console.s_out[24*(CON_NS-1) +: 24] === 24'h123456)
          $fatal(1, "missing pre-DSP sample or post-DSP alias");
        force dut.u_console.s_out_ready = 0;
        repeat (3) begin
          @(negedge clk);
          if (dut.u_console.s_out_valid !== 1'b1 ||
              dut.u_console.send_data[24*(CON_NS-1) +: 24] !== 24'h123456)
            $fatal(1, "pre-DSP sample lost under stall");
        end
        release dut.u_console.s_out_ready;
      end else if (line == "ASSERT_RELEASE") begin
        if (dut.patch_active !== {192{9'h100}} || dut.pre_send !== 0)
          $fatal(1, "scene failed to release board selectors");
      end else if (line == "ASSERT_SURF_PING") begin
        if (dut.last_ping_seq !== 4'd1 || !seen_oneshot ||
            pdc_ping_mute[0] !== 1'b1 || pdc_ping_busy[0] !== 1'b1)
          $fatal(1, "soundcheck ping dispatch failed");
      end else if (line == "ASSERT_WIDE_BYPASS") begin
        if (dut.eff_bypass_strip_eq !== 32'h80000000)
          $fatal(1, "strip 32 EQ bypass failed");
      end else if (line == "RESET_MON") begin
        seen_oneshot    = 1'b0;
        seen_ins_commit = 1'b0;
      end else if (line == "ASSERT_NO_ONESHOT") begin
        if (seen_oneshot !== 1'b0)
          $fatal(1, "TB_MIXER_FPGA_TOP_LOWER_INTEROP: FAIL (unexpected one-shot retrigger)");
      end else if (line == "ASSERT_NO_INS_COMMIT") begin
        if (seen_ins_commit !== 1'b0)
          $fatal(1, "TB_MIXER_FPGA_TOP_LOWER_INTEROP: FAIL (stale insert descriptor replayed)");
      end else if (line.len() >= 10 && line.substr(0, 9) == "PING_DRIVE") begin
        void'($sscanf(line, "%s %d %d %h", cmd, arg0, arg1, ret_val));
        guard = 0;
        while (!(pdc_sample_tick && pdc_insert_send_out[arg0*24 +: 24] === PDC_IMP_AMP) && guard < 8000) begin
          @(posedge clk);
          if (pdc_out_valid && pdc_ping_mute[arg0] && pdc_audio_out[arg0*24 +: 24] !== 24'd0)
            $fatal(1, "FAIL: ping_mute did not zero audio_out ch=%0d", arg0);
          guard = guard + 1;
        end
        if (guard >= 8000)
          $fatal(1, "FAIL: PING_DRIVE impulse timeout ch=%0d last_ping_seq=%0d busy=%b mute=%b valid=%b send=%h replay=%b cpend=%b",
                 arg0, dut.last_ping_seq, pdc_ping_busy, pdc_ping_mute, pdc_ping_valid,
                 pdc_insert_send_out[23:0], con_replay_busy, commit_pending);
        arg2 = 0;
        while (arg2 < arg1) begin
          @(posedge clk);
          if (pdc_sample_tick) arg2 = arg2 + 1;
        end
        @(negedge clk);
        pdc_insert_return_in[arg0*24 +: 24] = ret_val;
        guard = 0;
        while (pdc_ping_done[arg0] !== 1'b1 && guard < 4000) begin
          @(posedge clk);
          guard = guard + 1;
        end
        if (guard >= 4000) $fatal(1, "FAIL: PING_DRIVE done timeout ch=%0d", arg0);
        @(negedge clk);
        pdc_insert_return_in[arg0*24 +: 24] = 24'd0;
      end else begin
        if (line.len() % 2 != 0 || line.len() / 2 > MAX_BYTES)
          $fatal(1, "FAIL: bad hex line len=%0d", line.len());
        nbytes = line.len() / 2;
        for (int i = 0; i < nbytes; i++) begin
          lo = hex_nibble(line.getc(2*i));
          hi = hex_nibble(line.getc(2*i+1));
          if (lo < 0 || hi < 0) $fatal(1, "FAIL: non-hex char");
          txbuf[i] = byte'((lo << 4) | hi);
        end
        spi_frame(nbytes);
        frames = frames + 1;
        outline = "";
        for (int i = 0; i < nbytes; i++)
          outline = $sformatf("%s%c%c", outline,
                              nibble_hex(int'(rxbuf[i]) >> 4),
                              nibble_hex(int'(rxbuf[i]) & 15));
        $fdisplay(rxfd, "%s", outline);
      end
    end

    $fclose(txfd);
    $fclose(rxfd);
    if (frames == 0) $fatal(1, "FAIL: zero SPI frames");
    $display("TB_MIXER_FPGA_TOP_LOWER_INTEROP: PASS (%0d frames)", frames);
    $finish;
  end

  initial begin
    #80000000;
    $fatal(1, "TB_MIXER_FPGA_TOP_LOWER_INTEROP: FAIL (timeout)");
  end

endmodule

`default_nettype wire
