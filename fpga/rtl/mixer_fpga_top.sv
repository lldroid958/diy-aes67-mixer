// -----------------------------------------------------------------------------
// mixer_fpga_top -- FPGA Slice 3 Unified Artix-7 Top-Level Integration.
//
// Integrates the complete digital mixer, networking, clocking, PCIe insert,
// LVDS expansion, and SPI control-plane datapath (all frozen module RTL
// instantiated VERBATIM, zero edits to submodules or fpga/golden/):
//   * m3a_system_top          : TDM8 RX/TX framers, atomic_ctrl_regbank,
//                               descriptor replay, m3a_pilot_top (5-band EQ ->
//                               compressor -> crossbar), unit_failover_crossfader
//   * spi_ctrl_bridge         : CH32H417 SPI2 Mode-0 slave -> m3a_system_top's
//                               internal atomic_ctrl_regbank shadow-write port
//   * aes67_rtp_l24_engine    : RFC 3550 / RFC 3190 L24 RTP packetizer/jitter
//                               buffer, bridged to switch Port 2 via lightweight
//                               L2 + IPv4 + UDP encap/decap and CPU/PTP mux
//   * eth_switch_3port_ptp    : 3-port store-and-forward Ethernet switch with
//                               ST 2022-7 dup, 6x ptp_hw_timestamper, and
//                               IEEE 1588-2008 offset/delay estimator
//   * ptp_vcxo_pi_servo       : 24.576 MHz VCXO 16-bit DAC PI servo (rst_n=~rst)
//   * pcie_insert_wrapper     : GAP-11 32x32 VST3 dry-align + watchdog crossfade
//   * pcie_xdma_shim          : ECO-004 BAR0 v1.0 AXI4-Lite + C2H/H2C shim
//   * lvds_expansion_link     : GAP-19 open LVDS-EXP v1.0 framing/CRC/OE link
//
// Clock / Reset:
//   Single synchronous clock domain `clk` (98.304 MHz @ 48 kHz; 147.456 MHz @
//   96 kHz nominal). Synchronous active-high `rst`; ptp_vcxo_pi_servo receives
//   `rst_n = ~rst`. Vendor primitives (MMCM, ODDR, IDELAYE2, ISERDES/OSERDES,
//   GTP/XDMA hard IP) stay isolated outside this core (docs/12, docs/16).
//   Synthesis resource/timing numbers: PENDING_MEASUREMENT (AGENTS.md Sec.2.1).
//
// Port 2 Boundary (Slice 1 <-> Slice 2):
//   eth_switch_3port_ptp switches Ethernet L2 frames, while aes67_rtp_l24_engine
//   produces/consumes raw RTP/L24 UDP payloads. A minimal, vendor-neutral
//   encap/decap + 2:1 CPU/PTP mux bridges Port 2:
//     * TX (into switch Port 2): round-robin between raw cpu_tx_axis_* (e.g.,
//       PTPv2 Delay_Req / control frames) and 42-byte Eth+IPv4(DSCP=EF)+UDP
//       encapsulated AES67 RTP/L24 frames (exact RFC 1071 IPv4 header checksum,
//       UDP checksum 0x0000 legal for IPv4 per RFC 768).
//     * RX (from switch Port 2): captures bytes 0..41; frames >= 43 bytes with
//       IPv4/unfragmented/UDP matching cfg_aes67_udp_dst_port (excluding 319/320)
//       have the 42-byte header stripped into aes67_rtp_l24_engine; all other
//       frames (including trapped PTPv2 0x88F7 / UDP 319/320) replay intact to
//       cpu_rx_axis_*.
//
// Coding standards:
//   Pure synthesizable SystemVerilog-2012; Icarus 12.0, Verilator, Yosys, and
//   Vivado safe (no initial blocks, no #delays, no `return` in functions, no
//   `automatic` in unnamed loops, flat packed vectors on module boundaries).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module mixer_fpga_top #(
    // Audio / M3A system parameters
    parameter int unsigned M3A_NUM_CHANNELS         = 8,
    parameter int unsigned FS_HZ                    = 48000,
    parameter int unsigned M3A_RAMP_SAMPLES         = 96,
    parameter int unsigned M3A_XFADE_SHIFT          = 2,
    parameter int unsigned M3A_HB_TIMEOUT_CYCLES    = 1024,
    parameter int unsigned M3A_RECOVER_HOLD_SAMPLES = 16,
    parameter int unsigned M3A_CLK_PER_BCLK         = 8,
    parameter int unsigned M3A_NUM_REGS             = 64,
    parameter int unsigned M3A_EPOCH_W              = 16,
    parameter int unsigned SPI_MAX_WORDS            = 16,
    // AES67 RTP/L24 parameters
    parameter int unsigned AES67_N_CH               = 8,
    parameter int unsigned AES67_SPP                = 48,
    parameter int unsigned AES67_JB_SLOTS           = 8,
    // 3-port Ethernet switch & PTP HW timestamper parameters
    parameter int unsigned SW_MAX_FRAME_BYTES       = 1522,
    parameter int unsigned SW_MIN_FRAME_BYTES       = 60,
    parameter int unsigned SW_FDB_ENTRIES           = 8,
    parameter int unsigned SW_ENABLE_PTP_TS         = 1,
    parameter int unsigned CNT_W                    = 16,
    // PTP VCXO PI servo parameters
    parameter int unsigned PTP_RATE_SHIFT           = 4,
    parameter int unsigned PTP_PHASE_CLAMP_NS       = 1000000,
    parameter int unsigned PTP_LOCK_THRESH_NS       = 500,
    parameter int unsigned PTP_UNLOCK_THRESH_NS     = 1000,
    parameter int unsigned PTP_LOCK_COUNT           = 64,
    parameter int unsigned PTP_P_BLANK_UPDATES      = 8,
    // PCIe Gen2 x1 VST3 insert & XDMA BAR0 shim parameters (GAP-11 / ECO-004)
    parameter int unsigned PCIE_N_CH                = 32,
    parameter int unsigned PCIE_B                   = 8,
    parameter int unsigned PCIE_L                   = 20,
    parameter int unsigned PCIE_R                   = 4,
    parameter int unsigned PCIE_RX_SLOTS            = 4,
    parameter int unsigned PCIE_RING_SLOTS          = 16,
    parameter int unsigned PCIE_AXIL_ADDR_W         = 8,
    // LVDS expansion link parameters (GAP-19 / ECO-003)
    parameter int unsigned LVDS_N_CH                = 8,
    parameter int unsigned LVDS_SYM_DIV             = 4,
    parameter int unsigned LVDS_FRAME_SYMS          = 512,
    parameter int unsigned LVDS_FRAMES_PER_SF       = 24,
    parameter int unsigned LVDS_LOCK_THRESH         = 3,
    parameter int unsigned LVDS_CRC_ERR_LIMIT       = 3,
    parameter int unsigned LVDS_RX_TIMEOUT_CYC      = 2 * LVDS_FRAME_SYMS * LVDS_SYM_DIV,
    // Derived boundary widths (do not override)
    parameter int unsigned AES67_FILL_W             = $clog2(AES67_JB_SLOTS + 1),
    parameter int unsigned SW_FDB_IDX_W             = $clog2((SW_FDB_ENTRIES > 1) ? SW_FDB_ENTRIES : 2)
) (
    input  wire logic                            clk,
    input  wire logic                            rst,          // sync, active-high

    // ---- M3A TDM8 serial audio & Unit B failover interface ------------------
    output wire logic                            m3a_rx_bclk_out,
    output wire logic                            m3a_rx_fsync_out,
    input  wire logic                            m3a_rx_sd_in,
    output wire logic                            m3a_tx_bclk_out,
    output wire logic                            m3a_tx_fsync_out,
    output wire logic                            m3a_tx_sd_out,
    output wire logic                            m3a_frame_tick,
    input  wire logic [M3A_NUM_CHANNELS*24-1:0]  unit_b_in,
    input  wire logic                            unit_b_ok,
    output wire logic                            active_is_backup,
    output wire logic                            fault_latched,
    output wire logic [M3A_XFADE_SHIFT:0]        xfade_pos,
    input  wire logic                            hard_mute,
    input  wire logic                            sat_clear,
    output wire logic                            sat_sticky,
    output wire logic [M3A_NUM_CHANNELS-1:0]     sat_flag,
    output wire logic [M3A_NUM_CHANNELS-1:0]     sat_strip,
    output wire logic                            sat_any,
    output wire logic [M3A_NUM_CHANNELS*25-1:0]  gr_meter,
    output wire logic [31:0]                     m3a_rx_overrun_cnt,
    output wire logic [31:0]                     m3a_tx_underrun_cnt,

    // ---- CH32H417 SPI2 control bridge -> atomic_ctrl_regbank (Bank 35) ------
    input  wire logic                            spi_sclk,
    input  wire logic                            spi_cs_n,
    input  wire logic                            spi_mosi,
    output wire logic                            spi_miso,
    output wire logic                            spi_irq_n,
    input  wire logic                            scene_recall,
    output wire logic                            commit_pending,
    output wire logic                            commit_applied,
    output wire logic [M3A_EPOCH_W-1:0]          active_epoch,
    output wire logic                            shadow_dirty,
    output wire logic [15:0]                     drop_conflict_cnt,

    // ---- External dual RGMII MAC Ports 0 & 1 (Banks 14 & 15) ----------------
    input  wire logic [15:0]                     eth_rx_axis_tdata,
    input  wire logic [1:0]                      eth_rx_axis_tvalid,
    output wire logic [1:0]                      eth_rx_axis_tready,
    input  wire logic [1:0]                      eth_rx_axis_tlast,
    input  wire logic [1:0]                      eth_rx_axis_tuser,
    output wire logic [15:0]                     eth_tx_axis_tdata,
    output wire logic [1:0]                      eth_tx_axis_tvalid,
    input  wire logic [1:0]                      eth_tx_axis_tready,
    output wire logic [1:0]                      eth_tx_axis_tlast,

    // ---- Internal CPU / PTPv2 raw L2 Ethernet port (shared on Switch Port 2) -
    input  wire logic [7:0]                      cpu_tx_axis_tdata,
    input  wire logic                            cpu_tx_axis_tvalid,
    output wire logic                            cpu_tx_axis_tready,
    input  wire logic                            cpu_tx_axis_tlast,
    input  wire logic                            cpu_tx_axis_tuser,
    output wire logic [7:0]                      cpu_rx_axis_tdata,
    output wire logic                            cpu_rx_axis_tvalid,
    input  wire logic                            cpu_rx_axis_tready,
    output wire logic                            cpu_rx_axis_tlast,

    // ---- Switch configuration, managed FDB, and telemetry -------------------
    input  wire logic [2:0]                      cfg_sw_port_fwd_en,
    input  wire logic [1:0]                      cfg_sw_port_link_up,
    input  wire logic                            cfg_sw_rx_drop_on_busy,
    input  wire logic                            cfg_sw_learn_en,
    input  wire logic                            cfg_sw_uuc_flood_en,
    input  wire logic                            cfg_sw_mcast_flood_en,
    input  wire logic                            cfg_sw_ptp_trap_local,
    input  wire logic                            cfg_sw_domain_filter_en,
    input  wire logic [7:0]                      cfg_sw_ptp_domain,
    input  wire logic [1:0]                      cfg_sw_ptp_servo_port,
    input  wire logic                            cfg_sw_st2022_7_dup_en,
    input  wire logic [1:0]                      cfg_sw_st2022_7_rx_mode,
    input  wire logic                            fdb_wr_en,
    input  wire logic [SW_FDB_IDX_W-1:0]         fdb_wr_idx,
    input  wire logic                            fdb_wr_valid,
    input  wire logic [47:0]                     fdb_wr_mac,
    input  wire logic [2:0]                      fdb_wr_port_mask,
    input  wire logic                            fdb_wr_static,
    output wire logic [3*CNT_W-1:0]              sw_rx_ok_cnt,
    output wire logic [3*CNT_W-1:0]              sw_tx_ok_cnt,
    output wire logic [3*CNT_W-1:0]              sw_drop_err_cnt,
    output wire logic [3*CNT_W-1:0]              sw_drop_runt_cnt,
    output wire logic [3*CNT_W-1:0]              sw_drop_ovf_cnt,
    output wire logic [3*CNT_W-1:0]              sw_drop_filter_cnt,
    output wire logic [3*CNT_W-1:0]              sw_drop_busy_cnt,
    output wire logic [CNT_W-1:0]                sw_st2022_7_dup_cnt,

    // ---- IEEE 1588-2008 clock, HW timestamps & VCXO PI servo DAC ------------
    input  wire logic [79:0]                     ptp_time_in,
    input  wire logic                            cfg_ptp_holdover_en,
    input  wire logic [15:0]                     cfg_ptp_kp_q,
    input  wire logic [15:0]                     cfg_ptp_ki_q,
    input  wire logic [15:0]                     cfg_ptp_max_step_lsb,
    output wire logic [2:0]                      ptp_rx_ts_valid,
    output wire logic [2:0]                      ptp_tx_ts_valid,
    output wire logic [3*CNT_W-1:0]              ptp_rx_ts_event_cnt,
    output wire logic [3*CNT_W-1:0]              ptp_tx_ts_event_cnt,
    output wire logic                            servo_sample_valid,
    output wire logic signed [31:0]              servo_phase_err_ns,
    output wire logic signed [31:0]              servo_path_delay_ns,
    output wire logic                            servo_gm_switch_pulse,
    output wire logic [63:0]                     servo_gm_clock_id,
    output wire logic [15:0]                     vcxo_dac_code,
    output wire logic                            vcxo_dac_valid,
    output wire logic                            vcxo_locked,
    output wire logic                            vcxo_sat_hi,
    output wire logic                            vcxo_sat_lo,

    // ---- AES67 RTP/L24 audio & L2/IPv4/UDP encap config ---------------------
    input  wire logic [47:0]                     cfg_aes67_dst_mac,
    input  wire logic [47:0]                     cfg_aes67_src_mac,
    input  wire logic [31:0]                     cfg_aes67_src_ip,
    input  wire logic [31:0]                     cfg_aes67_dst_ip,
    input  wire logic [15:0]                     cfg_aes67_udp_src_port,
    input  wire logic [15:0]                     cfg_aes67_udp_dst_port,
    input  wire logic [6:0]                      cfg_aes67_payload_type,
    input  wire logic [31:0]                     cfg_aes67_tx_ssrc,
    input  wire logic [15:0]                     cfg_aes67_tx_init_seq,
    input  wire logic [31:0]                     cfg_aes67_tx_init_ts,
    input  wire logic                            cfg_aes67_tx_en,
    input  wire logic                            cfg_aes67_tx_marker,
    input  wire logic                            cfg_aes67_rx_en,
    input  wire logic                            cfg_aes67_rx_flush,
    input  wire logic [AES67_FILL_W-1:0]         cfg_aes67_jb_depth_pkts,
    input  wire logic                            aes67_tx_audio_valid,
    output wire logic                            aes67_tx_audio_ready,
    input  wire logic [AES67_N_CH*24-1:0]        aes67_tx_audio_data,
    input  wire logic                            aes67_rx_playout_tick,
    output wire logic                            aes67_rx_audio_valid,
    output wire logic [AES67_N_CH*24-1:0]        aes67_rx_audio_data,
    output wire logic                            aes67_rx_audio_underrun,
    output wire logic                            aes67_rx_ssrc_locked,
    output wire logic [31:0]                     aes67_rx_locked_ssrc,
    output wire logic                            aes67_rx_primed,
    output wire logic [31:0]                     aes67_rx_playout_ts,
    output wire logic [AES67_FILL_W-1:0]         aes67_rx_fill_pkts,
    output wire logic [CNT_W-1:0]                aes67_tx_pkt_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_pkt_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_malformed_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_late_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_overrun_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_dup_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_underrun_cnt,
    output wire logic [CNT_W-1:0]                aes67_rx_seq_gap_cnt,

    // ---- PCIe Gen2 x1 VST3 insert & XDMA BAR0 v1.0 shim (Bank 216) ----------
    input  wire logic [PCIE_N_CH*24-1:0]         pcie_x_in,
    input  wire logic                            pcie_x_valid,
    output wire logic                            pcie_x_ready,
    output wire logic [PCIE_N_CH*24-1:0]         pcie_y_out,
    output wire logic [PCIE_N_CH-1:0]            pcie_sat_flag,
    output wire logic                            pcie_y_valid,
    input  wire logic                            pcie_y_ready,
    input  wire logic [PCIE_AXIL_ADDR_W-1:0]     s_axil_awaddr,
    input  wire logic                            s_axil_awvalid,
    output wire logic                            s_axil_awready,
    input  wire logic [31:0]                     s_axil_wdata,
    input  wire logic [3:0]                      s_axil_wstrb,
    input  wire logic                            s_axil_wvalid,
    output wire logic                            s_axil_wready,
    output wire logic [1:0]                      s_axil_bresp,
    output wire logic                            s_axil_bvalid,
    input  wire logic                            s_axil_bready,
    input  wire logic [PCIE_AXIL_ADDR_W-1:0]     s_axil_araddr,
    input  wire logic                            s_axil_arvalid,
    output wire logic                            s_axil_arready,
    output wire logic [31:0]                     s_axil_rdata,
    output wire logic [1:0]                      s_axil_rresp,
    output wire logic                            s_axil_rvalid,
    input  wire logic                            s_axil_rready,
    output wire logic [31:0]                     m_axis_c2h_tdata,
    output wire logic                            m_axis_c2h_tvalid,
    input  wire logic                            m_axis_c2h_tready,
    output wire logic                            m_axis_c2h_tlast,
    input  wire logic [31:0]                     s_axis_h2c_tdata,
    input  wire logic                            s_axis_h2c_tvalid,
    output wire logic                            s_axis_h2c_tready,
    input  wire logic                            s_axis_h2c_tlast,
    output wire logic                            pcie_ctrl_enable,
    output wire logic [63:0]                     pcie_tx_ring_base,
    output wire logic [63:0]                     pcie_rx_ring_base,
    output wire logic                            pcie_doorbell_pulse,
    output wire logic [15:0]                     pcie_doorbell_seq,
    output wire logic [1:0]                      pcie_wd_state,
    output wire logic [31:0]                     pcie_wd_a_q,
    output wire logic                            pcie_miss_pulse,
    output wire logic                            pcie_recov_pulse,
    output wire logic                            pcie_dma_rx_discard,

    // ---- Open LVDS-EXP v1.0 expansion link (Banks 34 / 16) ------------------
    input  wire logic                            lvds_prsnt_n,
    input  wire logic [2:0]                      lvds_tx_cap_flags,
    input  wire logic [LVDS_N_CH*24-1:0]         lvds_tx_data,
    input  wire logic                            lvds_tx_valid,
    output wire logic                            lvds_tx_ready,
    output wire logic [LVDS_N_CH*24-1:0]         lvds_rx_data,
    output wire logic                            lvds_rx_valid,
    input  wire logic                            lvds_rx_ready,
    output wire logic [3:0]                      lvds_tx_lane_data,
    output wire logic                            lvds_tx_sym_tick,
    output wire logic                            lvds_tx_oe,
    input  wire logic [3:0]                      lvds_rx_lane_data,
    input  wire logic                            lvds_rx_sym_valid,
    output wire logic                            lvds_tx_frame_tick,
    output wire logic                            lvds_tx_superframe_sync,
    output wire logic                            lvds_superframe_sync,
    output wire logic                            lvds_link_up,
    output wire logic                            lvds_proto_compat,
    output wire logic [31:0]                     lvds_rx_hdr,
    output wire logic [CNT_W-1:0]                lvds_crc_err_cnt,
    output wire logic [CNT_W-1:0]                lvds_sync_loss_cnt,
    output wire logic [CNT_W-1:0]                lvds_tx_underrun_cnt,
    output wire logic [CNT_W-1:0]                lvds_rx_overrun_cnt
);

  // ---- local constants & parameter guards -----------------------------------
  localparam int unsigned M3A_REG_ADDR_W   = (M3A_NUM_REGS > 1) ? $clog2(M3A_NUM_REGS) : 1;
  localparam int unsigned PCIE_SMP_W       = (PCIE_B > 1) ? $clog2(PCIE_B) : 1;
  localparam int unsigned AES67_ETH_HDR_B  = 42;
  localparam int unsigned AES67_RTP_BYTES  = 12 + AES67_SPP * AES67_N_CH * 3;
  localparam int unsigned AES67_UDP_BYTES  = 8 + AES67_RTP_BYTES;
  localparam int unsigned AES67_IPV4_BYTES = 20 + AES67_UDP_BYTES;
  localparam int unsigned AES67_ETH_BYTES  = AES67_ETH_HDR_B + AES67_RTP_BYTES;
  localparam logic [15:0] AES67_UDP_LEN16  = 16'(AES67_UDP_BYTES);
  localparam logic [15:0] AES67_IPV4_LEN16 = 16'(AES67_IPV4_BYTES);

  localparam logic [1:0] P2TX_IDLE = 2'd0;
  localparam logic [1:0] P2TX_CPU  = 2'd1;
  localparam logic [1:0] P2TX_HDR  = 2'd2;
  localparam logic [1:0] P2TX_PAY  = 2'd3;

  localparam logic [1:0] P2RX_HDR     = 2'd0;
  localparam logic [1:0] P2RX_AES_PAY = 2'd1;
  localparam logic [1:0] P2RX_CPU_HDR = 2'd2;
  localparam logic [1:0] P2RX_CPU_PAY = 2'd3;

  generate
    if ((M3A_NUM_REGS < 8) || (M3A_NUM_REGS > 128) ||
        (AES67_ETH_BYTES < SW_MIN_FRAME_BYTES) ||
        (AES67_ETH_BYTES > SW_MAX_FRAME_BYTES)) begin : g_bad_top_params
      mixer_fpga_top_invalid_parameters u_bad_params();
    end
  endgenerate

  wire logic rst_n = ~rst;

  // ===========================================================================
  // 1. Control Plane: spi_ctrl_bridge <-> m3a_system_top (atomic_ctrl_regbank)
  // ===========================================================================
  wire logic                      spi_reg_wr_en;
  wire logic [M3A_REG_ADDR_W-1:0] spi_reg_wr_addr;
  wire logic [31:0]               spi_reg_wr_data;
  wire logic [3:0]                spi_reg_wr_be;
  wire logic                      spi_reg_commit_req;
  wire logic [M3A_EPOCH_W-1:0]    spi_reg_commit_epoch;
  wire logic [M3A_REG_ADDR_W-1:0] spi_reg_rd_addr;
  wire logic                      spi_reg_rd_sel_shadow;
  wire logic [31:0]               m3a_reg_rdata;

  spi_ctrl_bridge #(
      .REG_NUM_REGS(M3A_NUM_REGS),
      .REG_ADDR_W(M3A_REG_ADDR_W),
      .EPOCH_W(M3A_EPOCH_W),
      .MAX_WORDS(SPI_MAX_WORDS)
  ) u_spi_bridge (
      .clk(clk),
      .rst(rst),
      .spi_sclk(spi_sclk),
      .spi_cs_n(spi_cs_n),
      .spi_mosi(spi_mosi),
      .spi_miso(spi_miso),
      .irq_n(spi_irq_n),
      .reg_wr_en(spi_reg_wr_en),
      .reg_wr_addr(spi_reg_wr_addr),
      .reg_wr_data(spi_reg_wr_data),
      .reg_wr_be(spi_reg_wr_be),
      .reg_commit_req(spi_reg_commit_req),
      .reg_commit_epoch(spi_reg_commit_epoch),
      .reg_rd_addr(spi_reg_rd_addr),
      .reg_rd_sel_shadow(spi_reg_rd_sel_shadow),
      .reg_rd_data(m3a_reg_rdata),
      .commit_pending(commit_pending),
      .commit_applied(commit_applied),
      .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .active_epoch(active_epoch)
  );

  m3a_system_top #(
      .NUM_CHANNELS(M3A_NUM_CHANNELS),
      .FS_HZ(FS_HZ),
      .RAMP_SAMPLES(M3A_RAMP_SAMPLES),
      .XFADE_SHIFT(M3A_XFADE_SHIFT),
      .HB_TIMEOUT_CYCLES(M3A_HB_TIMEOUT_CYCLES),
      .RECOVER_HOLD_SAMPLES(M3A_RECOVER_HOLD_SAMPLES),
      .CLK_PER_BCLK(M3A_CLK_PER_BCLK),
      .NUM_REGS(M3A_NUM_REGS),
      .EPOCH_W(M3A_EPOCH_W)
  ) u_m3a_sys (
      .clk(clk),
      .rst(rst),
      .rx_bclk_out(m3a_rx_bclk_out),
      .rx_fsync_out(m3a_rx_fsync_out),
      .rx_sd_in(m3a_rx_sd_in),
      .tx_bclk_out(m3a_tx_bclk_out),
      .tx_fsync_out(m3a_tx_fsync_out),
      .tx_sd_out(m3a_tx_sd_out),
      .frame_tick(m3a_frame_tick),
      .unit_b_in(unit_b_in),
      .unit_b_ok(unit_b_ok),
      .active_is_backup(active_is_backup),
      .fault_latched(fault_latched),
      .xfade_pos(xfade_pos),
      .reg_we(spi_reg_wr_en),
      .reg_addr(spi_reg_wr_addr),
      .reg_wdata(spi_reg_wr_data),
      .reg_be(spi_reg_wr_be),
      .reg_commit(spi_reg_commit_req),
      .reg_epoch(spi_reg_commit_epoch),
      .reg_scene_recall(scene_recall),
      .reg_rd_addr(spi_reg_rd_addr),
      .reg_rd_sel_shadow(spi_reg_rd_sel_shadow),
      .reg_rdata(m3a_reg_rdata),
      .commit_pending(commit_pending),
      .commit_applied(commit_applied),
      .active_epoch(active_epoch),
      .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .hard_mute(hard_mute),
      .sat_clear(sat_clear),
      .sat_sticky(sat_sticky),
      .sat_flag(sat_flag),
      .sat_strip(sat_strip),
      .sat_any(sat_any),
      .gr_meter(gr_meter),
      .rx_overrun_cnt(m3a_rx_overrun_cnt),
      .tx_underrun_cnt(m3a_tx_underrun_cnt)
  );

  // ===========================================================================
  // 2. AES67 RTP/L24 Engine + Switch Port 2 Encap/Decap & CPU/PTP Mux
  // ===========================================================================
  wire logic [7:0] aes_tx_tdata;
  wire logic       aes_tx_tvalid;
  logic            aes_tx_tready;
  wire logic       aes_tx_tlast;

  logic [7:0]      aes_rx_tdata;
  logic            aes_rx_tvalid;
  wire logic       aes_rx_tready;
  logic            aes_rx_tlast;

  aes67_rtp_l24_engine #(
      .N_CH(AES67_N_CH),
      .SPP(AES67_SPP),
      .JB_SLOTS(AES67_JB_SLOTS),
      .CNT_W(CNT_W)
  ) u_aes67 (
      .clk(clk),
      .rst(rst),
      .cfg_payload_type(cfg_aes67_payload_type),
      .cfg_tx_ssrc(cfg_aes67_tx_ssrc),
      .cfg_tx_init_seq(cfg_aes67_tx_init_seq),
      .cfg_tx_init_ts(cfg_aes67_tx_init_ts),
      .cfg_tx_en(cfg_aes67_tx_en),
      .cfg_tx_marker(cfg_aes67_tx_marker),
      .cfg_rx_en(cfg_aes67_rx_en),
      .cfg_rx_flush(cfg_aes67_rx_flush),
      .cfg_jb_depth_pkts(cfg_aes67_jb_depth_pkts),
      .tx_audio_valid(aes67_tx_audio_valid),
      .tx_audio_ready(aes67_tx_audio_ready),
      .tx_audio_data(aes67_tx_audio_data),
      .tx_axis_tdata(aes_tx_tdata),
      .tx_axis_tvalid(aes_tx_tvalid),
      .tx_axis_tready(aes_tx_tready),
      .tx_axis_tlast(aes_tx_tlast),
      .rx_axis_tdata(aes_rx_tdata),
      .rx_axis_tvalid(aes_rx_tvalid),
      .rx_axis_tready(aes_rx_tready),
      .rx_axis_tlast(aes_rx_tlast),
      .rx_axis_tuser(1'b0),
      .rx_playout_tick(aes67_rx_playout_tick),
      .rx_audio_valid(aes67_rx_audio_valid),
      .rx_audio_data(aes67_rx_audio_data),
      .rx_audio_underrun(aes67_rx_audio_underrun),
      .rx_ssrc_locked(aes67_rx_ssrc_locked),
      .rx_locked_ssrc(aes67_rx_locked_ssrc),
      .rx_primed(aes67_rx_primed),
      .rx_playout_ts(aes67_rx_playout_ts),
      .rx_fill_pkts(aes67_rx_fill_pkts),
      .tx_pkt_cnt(aes67_tx_pkt_cnt),
      .rx_pkt_cnt(aes67_rx_pkt_cnt),
      .rx_malformed_cnt(aes67_rx_malformed_cnt),
      .rx_late_cnt(aes67_rx_late_cnt),
      .rx_overrun_cnt(aes67_rx_overrun_cnt),
      .rx_dup_cnt(aes67_rx_dup_cnt),
      .rx_underrun_cnt(aes67_rx_underrun_cnt),
      .rx_seq_gap_cnt(aes67_rx_seq_gap_cnt)
  );

  // ---- Port 2 TX arbiter + 42B Eth/IPv4(DSCP=46)/UDP header encap -----------
  wire logic [2:0]  sw_rx_axis_tready;
  wire logic [23:0] sw_tx_axis_tdata;
  wire logic [2:0]  sw_tx_axis_tvalid;
  wire logic [2:0]  sw_tx_axis_tlast;

  logic [1:0]  p2tx_st;
  logic        p2tx_rr;
  logic [5:0]  p2tx_hdr_idx;
  logic [47:0] p2tx_dst_mac, p2tx_src_mac;
  logic [31:0] p2tx_src_ip, p2tx_dst_ip;
  logic [15:0] p2tx_udp_src_port, p2tx_udp_dst_port;

  logic [20:0] ip_sum0;
  logic [16:0] ip_sum1;
  logic [15:0] ip_sum2;
  logic [15:0] ip_hdr_csum;
  always @* begin
    ip_sum0 = 21'd0
            + {5'd0, 16'h45B8}
            + {5'd0, AES67_IPV4_LEN16}
            + {5'd0, 16'h4000}
            + {5'd0, 16'h4011}
            + {5'd0, p2tx_src_ip[31:16]}
            + {5'd0, p2tx_src_ip[15:0]}
            + {5'd0, p2tx_dst_ip[31:16]}
            + {5'd0, p2tx_dst_ip[15:0]};
    ip_sum1     = {1'b0, ip_sum0[15:0]} + {12'd0, ip_sum0[20:16]};
    ip_sum2     = ip_sum1[15:0] + {15'd0, ip_sum1[16]};
    ip_hdr_csum = ~ip_sum2;
  end

  logic [7:0] p2tx_hdr_byte;
  always @* begin
    case (p2tx_hdr_idx)
      6'd0:    p2tx_hdr_byte = p2tx_dst_mac[47:40];
      6'd1:    p2tx_hdr_byte = p2tx_dst_mac[39:32];
      6'd2:    p2tx_hdr_byte = p2tx_dst_mac[31:24];
      6'd3:    p2tx_hdr_byte = p2tx_dst_mac[23:16];
      6'd4:    p2tx_hdr_byte = p2tx_dst_mac[15:8];
      6'd5:    p2tx_hdr_byte = p2tx_dst_mac[7:0];
      6'd6:    p2tx_hdr_byte = p2tx_src_mac[47:40];
      6'd7:    p2tx_hdr_byte = p2tx_src_mac[39:32];
      6'd8:    p2tx_hdr_byte = p2tx_src_mac[31:24];
      6'd9:    p2tx_hdr_byte = p2tx_src_mac[23:16];
      6'd10:   p2tx_hdr_byte = p2tx_src_mac[15:8];
      6'd11:   p2tx_hdr_byte = p2tx_src_mac[7:0];
      6'd12:   p2tx_hdr_byte = 8'h08;
      6'd13:   p2tx_hdr_byte = 8'h00;
      6'd14:   p2tx_hdr_byte = 8'h45;
      6'd15:   p2tx_hdr_byte = 8'hB8;
      6'd16:   p2tx_hdr_byte = AES67_IPV4_LEN16[15:8];
      6'd17:   p2tx_hdr_byte = AES67_IPV4_LEN16[7:0];
      6'd18:   p2tx_hdr_byte = 8'h00;
      6'd19:   p2tx_hdr_byte = 8'h00;
      6'd20:   p2tx_hdr_byte = 8'h40;
      6'd21:   p2tx_hdr_byte = 8'h00;
      6'd22:   p2tx_hdr_byte = 8'h40;
      6'd23:   p2tx_hdr_byte = 8'h11;
      6'd24:   p2tx_hdr_byte = ip_hdr_csum[15:8];
      6'd25:   p2tx_hdr_byte = ip_hdr_csum[7:0];
      6'd26:   p2tx_hdr_byte = p2tx_src_ip[31:24];
      6'd27:   p2tx_hdr_byte = p2tx_src_ip[23:16];
      6'd28:   p2tx_hdr_byte = p2tx_src_ip[15:8];
      6'd29:   p2tx_hdr_byte = p2tx_src_ip[7:0];
      6'd30:   p2tx_hdr_byte = p2tx_dst_ip[31:24];
      6'd31:   p2tx_hdr_byte = p2tx_dst_ip[23:16];
      6'd32:   p2tx_hdr_byte = p2tx_dst_ip[15:8];
      6'd33:   p2tx_hdr_byte = p2tx_dst_ip[7:0];
      6'd34:   p2tx_hdr_byte = p2tx_udp_src_port[15:8];
      6'd35:   p2tx_hdr_byte = p2tx_udp_src_port[7:0];
      6'd36:   p2tx_hdr_byte = p2tx_udp_dst_port[15:8];
      6'd37:   p2tx_hdr_byte = p2tx_udp_dst_port[7:0];
      6'd38:   p2tx_hdr_byte = AES67_UDP_LEN16[15:8];
      6'd39:   p2tx_hdr_byte = AES67_UDP_LEN16[7:0];
      6'd40:   p2tx_hdr_byte = 8'h00;
      6'd41:   p2tx_hdr_byte = 8'h00;
      default: p2tx_hdr_byte = 8'h00;
    endcase
  end

  logic [7:0] p2_sw_rx_tdata;
  logic       p2_sw_rx_tvalid;
  logic       p2_sw_rx_tlast;
  logic       p2_sw_rx_tuser;

  always @* begin
    p2_sw_rx_tdata  = 8'h00;
    p2_sw_rx_tvalid = 1'b0;
    p2_sw_rx_tlast  = 1'b0;
    p2_sw_rx_tuser  = 1'b0;
    aes_tx_tready   = 1'b0;
    case (p2tx_st)
      P2TX_CPU: begin
        p2_sw_rx_tdata  = cpu_tx_axis_tdata;
        p2_sw_rx_tvalid = cpu_tx_axis_tvalid;
        p2_sw_rx_tlast  = cpu_tx_axis_tlast;
        p2_sw_rx_tuser  = cpu_tx_axis_tuser;
      end
      P2TX_HDR: begin
        p2_sw_rx_tdata  = p2tx_hdr_byte;
        p2_sw_rx_tvalid = 1'b1;
        p2_sw_rx_tlast  = 1'b0;
        p2_sw_rx_tuser  = 1'b0;
      end
      P2TX_PAY: begin
        p2_sw_rx_tdata  = aes_tx_tdata;
        p2_sw_rx_tvalid = aes_tx_tvalid;
        p2_sw_rx_tlast  = aes_tx_tlast;
        p2_sw_rx_tuser  = 1'b0;
        aes_tx_tready   = sw_rx_axis_tready[2];
      end
      default: ;
    endcase
  end

  assign cpu_tx_axis_tready = (p2tx_st == P2TX_CPU) ? sw_rx_axis_tready[2] : 1'b0;

  always @(posedge clk) begin
    if (rst) begin
      p2tx_st           <= P2TX_IDLE;
      p2tx_rr           <= 1'b0;
      p2tx_hdr_idx      <= 6'd0;
      p2tx_dst_mac      <= 48'd0;
      p2tx_src_mac      <= 48'd0;
      p2tx_src_ip       <= 32'd0;
      p2tx_dst_ip       <= 32'd0;
      p2tx_udp_src_port <= 16'd0;
      p2tx_udp_dst_port <= 16'd0;
    end else begin
      case (p2tx_st)
        P2TX_IDLE: begin
          if (p2tx_rr == 1'b0) begin
            if (cpu_tx_axis_tvalid) begin
              p2tx_st <= P2TX_CPU;
              p2tx_rr <= 1'b1;
            end else if (aes_tx_tvalid) begin
              p2tx_st           <= P2TX_HDR;
              p2tx_hdr_idx      <= 6'd0;
              p2tx_dst_mac      <= cfg_aes67_dst_mac;
              p2tx_src_mac      <= cfg_aes67_src_mac;
              p2tx_src_ip       <= cfg_aes67_src_ip;
              p2tx_dst_ip       <= cfg_aes67_dst_ip;
              p2tx_udp_src_port <= cfg_aes67_udp_src_port;
              p2tx_udp_dst_port <= cfg_aes67_udp_dst_port;
              p2tx_rr           <= 1'b0;
            end
          end else begin
            if (aes_tx_tvalid) begin
              p2tx_st           <= P2TX_HDR;
              p2tx_hdr_idx      <= 6'd0;
              p2tx_dst_mac      <= cfg_aes67_dst_mac;
              p2tx_src_mac      <= cfg_aes67_src_mac;
              p2tx_src_ip       <= cfg_aes67_src_ip;
              p2tx_dst_ip       <= cfg_aes67_dst_ip;
              p2tx_udp_src_port <= cfg_aes67_udp_src_port;
              p2tx_udp_dst_port <= cfg_aes67_udp_dst_port;
              p2tx_rr           <= 1'b0;
            end else if (cpu_tx_axis_tvalid) begin
              p2tx_st <= P2TX_CPU;
              p2tx_rr <= 1'b1;
            end
          end
        end

        P2TX_CPU: begin
          if (cpu_tx_axis_tvalid && sw_rx_axis_tready[2] && cpu_tx_axis_tlast) begin
            p2tx_st <= P2TX_IDLE;
          end
        end

        P2TX_HDR: begin
          if (sw_rx_axis_tready[2]) begin
            if (p2tx_hdr_idx == 6'd41) begin
              p2tx_st      <= P2TX_PAY;
              p2tx_hdr_idx <= 6'd0;
            end else begin
              p2tx_hdr_idx <= p2tx_hdr_idx + 6'd1;
            end
          end
        end

        P2TX_PAY: begin
          if (aes_tx_tvalid && sw_rx_axis_tready[2] && aes_tx_tlast) begin
            p2tx_st <= P2TX_IDLE;
          end
        end

        default: p2tx_st <= P2TX_IDLE;
      endcase
    end
  end

  // ---- Port 2 RX demux + 42B Eth/IPv4/UDP decap -----------------------------
  logic [1:0]      p2rx_st;
  logic [5:0]      p2rx_idx;
  logic [5:0]      p2rx_rd_idx;
  logic [5:0]      p2rx_len;
  logic            p2rx_eop_in_hdr;
  logic [42*8-1:0] p2rx_hdr;

  wire logic p2rx_is_aes67 =
      cfg_aes67_rx_en &&
      (p2rx_hdr[12*8 +: 8] == 8'h08) && (p2rx_hdr[13*8 +: 8] == 8'h00) &&
      (p2rx_hdr[14*8 +: 8] == 8'h45) &&
      (p2rx_hdr[20*8 +: 6] == 6'd0)  && (p2rx_hdr[21*8 +: 8] == 8'd0) &&
      (p2rx_hdr[23*8 +: 8] == 8'd17) &&
      ({p2rx_hdr[36*8 +: 8], p2rx_hdr[37*8 +: 8]} == cfg_aes67_udp_dst_port) &&
      ({p2rx_hdr[36*8 +: 8], p2rx_hdr[37*8 +: 8]} != 16'd319) &&
      ({p2rx_hdr[36*8 +: 8], p2rx_hdr[37*8 +: 8]} != 16'd320);

  logic p2_sw_tx_tready;
  logic [7:0] p2_cpu_rx_tdata;
  logic       p2_cpu_rx_tvalid;
  logic       p2_cpu_rx_tlast;

  always @* begin
    p2_sw_tx_tready  = 1'b0;
    aes_rx_tdata     = 8'h00;
    aes_rx_tvalid    = 1'b0;
    aes_rx_tlast     = 1'b0;
    p2_cpu_rx_tdata  = 8'h00;
    p2_cpu_rx_tvalid = 1'b0;
    p2_cpu_rx_tlast  = 1'b0;
    case (p2rx_st)
      P2RX_HDR: begin
        p2_sw_tx_tready = 1'b1;
      end
      P2RX_AES_PAY: begin
        aes_rx_tdata    = sw_tx_axis_tdata[23:16];
        aes_rx_tvalid   = cfg_aes67_rx_en ? sw_tx_axis_tvalid[2] : 1'b0;
        aes_rx_tlast    = sw_tx_axis_tlast[2];
        p2_sw_tx_tready = cfg_aes67_rx_en ? aes_rx_tready : 1'b1;
      end
      P2RX_CPU_HDR: begin
        p2_cpu_rx_tdata  = p2rx_hdr[p2rx_rd_idx*8 +: 8];
        p2_cpu_rx_tvalid = 1'b1;
        p2_cpu_rx_tlast  = p2rx_eop_in_hdr && (p2rx_rd_idx == (p2rx_len - 6'd1));
        p2_sw_tx_tready  = 1'b0;
      end
      P2RX_CPU_PAY: begin
        p2_cpu_rx_tdata  = sw_tx_axis_tdata[23:16];
        p2_cpu_rx_tvalid = sw_tx_axis_tvalid[2];
        p2_cpu_rx_tlast  = sw_tx_axis_tlast[2];
        p2_sw_tx_tready  = cpu_rx_axis_tready;
      end
      default: ;
    endcase
  end

  assign cpu_rx_axis_tdata  = p2_cpu_rx_tdata;
  assign cpu_rx_axis_tvalid = p2_cpu_rx_tvalid;
  assign cpu_rx_axis_tlast  = p2_cpu_rx_tlast;

  always @(posedge clk) begin
    if (rst) begin
      p2rx_st         <= P2RX_HDR;
      p2rx_idx        <= 6'd0;
      p2rx_rd_idx     <= 6'd0;
      p2rx_len        <= 6'd0;
      p2rx_eop_in_hdr <= 1'b0;
      p2rx_hdr        <= {(42*8){1'b0}};
    end else begin
      case (p2rx_st)
        P2RX_HDR: begin
          if (sw_tx_axis_tvalid[2]) begin
            p2rx_hdr[p2rx_idx*8 +: 8] <= sw_tx_axis_tdata[23:16];
            if (sw_tx_axis_tlast[2]) begin
              p2rx_len        <= p2rx_idx + 6'd1;
              p2rx_rd_idx     <= 6'd0;
              p2rx_eop_in_hdr <= 1'b1;
              p2rx_idx        <= 6'd0;
              p2rx_st         <= P2RX_CPU_HDR;
            end else if (p2rx_idx == 6'd41) begin
              p2rx_idx <= 6'd0;
              if (p2rx_is_aes67) begin
                p2rx_st <= P2RX_AES_PAY;
              end else begin
                p2rx_len        <= 6'd42;
                p2rx_rd_idx     <= 6'd0;
                p2rx_eop_in_hdr <= 1'b0;
                p2rx_st         <= P2RX_CPU_HDR;
              end
            end else begin
              p2rx_idx <= p2rx_idx + 6'd1;
            end
          end
        end

        P2RX_AES_PAY: begin
          if (sw_tx_axis_tvalid[2] && p2_sw_tx_tready && sw_tx_axis_tlast[2]) begin
            p2rx_st  <= P2RX_HDR;
            p2rx_idx <= 6'd0;
          end
        end

        P2RX_CPU_HDR: begin
          if (cpu_rx_axis_tready) begin
            if (p2rx_rd_idx == (p2rx_len - 6'd1)) begin
              p2rx_rd_idx <= 6'd0;
              p2rx_st     <= p2rx_eop_in_hdr ? P2RX_HDR : P2RX_CPU_PAY;
            end else begin
              p2rx_rd_idx <= p2rx_rd_idx + 6'd1;
            end
          end
        end

        P2RX_CPU_PAY: begin
          if (sw_tx_axis_tvalid[2] && cpu_rx_axis_tready && sw_tx_axis_tlast[2]) begin
            p2rx_st  <= P2RX_HDR;
            p2rx_idx <= 6'd0;
          end
        end

        default: p2rx_st <= P2RX_HDR;
      endcase
    end
  end

  // ===========================================================================
  // 3. Slice 2: 3-Port Ethernet Switch + 6x PTPv2 HW Timestampers + Offset Est.
  // ===========================================================================
  wire logic [23:0] sw_rx_axis_tdata  = {p2_sw_rx_tdata,  eth_rx_axis_tdata};
  wire logic [2:0]  sw_rx_axis_tvalid = {p2_sw_rx_tvalid, eth_rx_axis_tvalid};
  wire logic [2:0]  sw_rx_axis_tlast  = {p2_sw_rx_tlast,  eth_rx_axis_tlast};
  wire logic [2:0]  sw_rx_axis_tuser  = {p2_sw_rx_tuser,  eth_rx_axis_tuser};
  wire logic [2:0]  sw_tx_axis_tready = {p2_sw_tx_tready, eth_tx_axis_tready};

  assign eth_rx_axis_tready = sw_rx_axis_tready[1:0];
  assign eth_tx_axis_tdata  = sw_tx_axis_tdata[15:0];
  assign eth_tx_axis_tvalid = sw_tx_axis_tvalid[1:0];
  assign eth_tx_axis_tlast  = sw_tx_axis_tlast[1:0];

  eth_switch_3port_ptp #(
      .MAX_FRAME_BYTES(SW_MAX_FRAME_BYTES),
      .MIN_FRAME_BYTES(SW_MIN_FRAME_BYTES),
      .FDB_ENTRIES(SW_FDB_ENTRIES),
      .CNT_W(CNT_W),
      .ENABLE_PTP_TS(SW_ENABLE_PTP_TS)
  ) u_eth_switch (
      .clk(clk),
      .rst(rst),
      .ptp_time_in(ptp_time_in),
      .cfg_port_fwd_en(cfg_sw_port_fwd_en),
      .cfg_port_link_up(cfg_sw_port_link_up),
      .cfg_rx_drop_on_busy(cfg_sw_rx_drop_on_busy),
      .cfg_learn_en(cfg_sw_learn_en),
      .cfg_uuc_flood_en(cfg_sw_uuc_flood_en),
      .cfg_mcast_flood_en(cfg_sw_mcast_flood_en),
      .cfg_ptp_trap_local(cfg_sw_ptp_trap_local),
      .cfg_domain_filter_en(cfg_sw_domain_filter_en),
      .cfg_ptp_domain(cfg_sw_ptp_domain),
      .cfg_ptp_servo_port(cfg_sw_ptp_servo_port),
      .cfg_st2022_7_dup_en(cfg_sw_st2022_7_dup_en),
      .cfg_st2022_7_rx_mode(cfg_sw_st2022_7_rx_mode),
      .fdb_wr_en(fdb_wr_en),
      .fdb_wr_idx(fdb_wr_idx),
      .fdb_wr_valid(fdb_wr_valid),
      .fdb_wr_mac(fdb_wr_mac),
      .fdb_wr_port_mask(fdb_wr_port_mask),
      .fdb_wr_static(fdb_wr_static),
      .rx_axis_tdata(sw_rx_axis_tdata),
      .rx_axis_tvalid(sw_rx_axis_tvalid),
      .rx_axis_tready(sw_rx_axis_tready),
      .rx_axis_tlast(sw_rx_axis_tlast),
      .rx_axis_tuser(sw_rx_axis_tuser),
      .tx_axis_tdata(sw_tx_axis_tdata),
      .tx_axis_tvalid(sw_tx_axis_tvalid),
      .tx_axis_tready(sw_tx_axis_tready),
      .tx_axis_tlast(sw_tx_axis_tlast),
      .ptp_rx_ts_valid(ptp_rx_ts_valid),
      .ptp_rx_ts_hw_value(),
      .ptp_rx_ts_msg_type(),
      .ptp_rx_ts_seq_id(),
      .ptp_rx_ts_domain(),
      .ptp_rx_ts_is_l4(),
      .ptp_rx_ts_two_step(),
      .ptp_rx_ts_corr_q16(),
      .ptp_rx_ts_body_sec(),
      .ptp_rx_ts_body_ns(),
      .ptp_rx_ts_clock_id(),
      .ptp_rx_ts_port_num(),
      .ptp_rx_ts_event_cnt(ptp_rx_ts_event_cnt),
      .ptp_rx_ts_err_cnt(),
      .ptp_tx_ts_valid(ptp_tx_ts_valid),
      .ptp_tx_ts_hw_value(),
      .ptp_tx_ts_msg_type(),
      .ptp_tx_ts_seq_id(),
      .ptp_tx_ts_domain(),
      .ptp_tx_ts_is_l4(),
      .ptp_tx_ts_two_step(),
      .ptp_tx_ts_corr_q16(),
      .ptp_tx_ts_body_sec(),
      .ptp_tx_ts_body_ns(),
      .ptp_tx_ts_clock_id(),
      .ptp_tx_ts_port_num(),
      .ptp_tx_ts_event_cnt(ptp_tx_ts_event_cnt),
      .ptp_tx_ts_err_cnt(),
      .servo_sample_valid(servo_sample_valid),
      .servo_phase_err_ns(servo_phase_err_ns),
      .servo_path_delay_ns(servo_path_delay_ns),
      .servo_gm_switch_pulse(servo_gm_switch_pulse),
      .servo_gm_clock_id(servo_gm_clock_id),
      .rx_ok_cnt(sw_rx_ok_cnt),
      .tx_ok_cnt(sw_tx_ok_cnt),
      .drop_err_cnt(sw_drop_err_cnt),
      .drop_runt_cnt(sw_drop_runt_cnt),
      .drop_ovf_cnt(sw_drop_ovf_cnt),
      .drop_filter_cnt(sw_drop_filter_cnt),
      .drop_busy_cnt(sw_drop_busy_cnt),
      .st2022_7_dup_cnt(sw_st2022_7_dup_cnt)
  );

  // ===========================================================================
  // 4. PTPv2 -> 24.576 MHz VCXO 16-bit DAC PI Servo (active-low rst_n)
  // ===========================================================================
  ptp_vcxo_pi_servo #(
      .RATE_SHIFT(PTP_RATE_SHIFT),
      .PHASE_CLAMP_NS(PTP_PHASE_CLAMP_NS),
      .LOCK_THRESH_NS(PTP_LOCK_THRESH_NS),
      .UNLOCK_THRESH_NS(PTP_UNLOCK_THRESH_NS),
      .LOCK_COUNT(PTP_LOCK_COUNT),
      .P_BLANK_UPDATES(PTP_P_BLANK_UPDATES)
  ) u_ptp_servo (
      .clk(clk),
      .rst_n(rst_n),
      .sample_valid(servo_sample_valid),
      .phase_err_ns(servo_phase_err_ns),
      .holdover_en(cfg_ptp_holdover_en),
      .gm_switch_pulse(servo_gm_switch_pulse),
      .kp_q(cfg_ptp_kp_q),
      .ki_q(cfg_ptp_ki_q),
      .max_step_lsb(cfg_ptp_max_step_lsb),
      .dac_code(vcxo_dac_code),
      .dac_valid(vcxo_dac_valid),
      .locked(vcxo_locked),
      .sat_hi(vcxo_sat_hi),
      .sat_lo(vcxo_sat_lo)
  );

  // ===========================================================================
  // 5. PCIe Gen2 x1 VST3 Insert Wrapper <-> XDMA BAR0 v1.0 Shim (GAP-11)
  // ===========================================================================
  wire logic [PCIE_N_CH*32-1:0] dma_tx_data;
  wire logic [PCIE_SMP_W-1:0]   dma_tx_smp;
  wire logic [15:0]             dma_tx_blk;
  wire logic                    dma_tx_last;
  wire logic                    dma_tx_valid;
  wire logic                    dma_tx_ready;

  wire logic [31:0]             dma_rx_data;
  wire logic                    dma_rx_sat;
  wire logic [15:0]             dma_rx_seq;
  wire logic                    dma_rx_last;
  wire logic                    dma_rx_valid;
  wire logic                    dma_rx_ready;

  pcie_insert_wrapper #(
      .N_CH(PCIE_N_CH),
      .B(PCIE_B),
      .L(PCIE_L),
      .DRY_L(PCIE_L),
      .R(PCIE_R),
      .RX_SLOTS(PCIE_RX_SLOTS),
      .RX_SEQ_BITS(16),
      .FS_HZ(FS_HZ)
  ) u_pcie_insert (
      .clk(clk),
      .rst(rst),
      .x_in(pcie_x_in),
      .x_valid(pcie_x_valid),
      .x_ready(pcie_x_ready),
      .y_out(pcie_y_out),
      .sat_flag(pcie_sat_flag),
      .y_valid(pcie_y_valid),
      .y_ready(pcie_y_ready),
      .dma_tx_data(dma_tx_data),
      .dma_tx_smp(dma_tx_smp),
      .dma_tx_blk(dma_tx_blk),
      .dma_tx_last(dma_tx_last),
      .dma_tx_valid(dma_tx_valid),
      .dma_tx_ready(dma_tx_ready),
      .dma_rx_data(dma_rx_data),
      .dma_rx_sat(dma_rx_sat),
      .dma_rx_seq(dma_rx_seq),
      .dma_rx_last(dma_rx_last),
      .dma_rx_valid(dma_rx_valid),
      .dma_rx_ready(dma_rx_ready),
      .wd_state(pcie_wd_state),
      .wd_a_q(pcie_wd_a_q),
      .miss_pulse(pcie_miss_pulse),
      .recov_pulse(pcie_recov_pulse),
      .dma_rx_discard(pcie_dma_rx_discard)
  );

  pcie_xdma_shim #(
      .N_CH(PCIE_N_CH),
      .B(PCIE_B),
      .L(PCIE_L),
      .RING_SLOTS(PCIE_RING_SLOTS),
      .RX_SEQ_BITS(16),
      .AXIL_ADDR_W(PCIE_AXIL_ADDR_W)
  ) u_pcie_xdma_shim (
      .clk(clk),
      .rst(rst),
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
      .dma_tx_data(dma_tx_data),
      .dma_tx_smp(dma_tx_smp),
      .dma_tx_blk(dma_tx_blk),
      .dma_tx_last(dma_tx_last),
      .dma_tx_valid(dma_tx_valid),
      .dma_tx_ready(dma_tx_ready),
      .dma_rx_data(dma_rx_data),
      .dma_rx_sat(dma_rx_sat),
      .dma_rx_seq(dma_rx_seq),
      .dma_rx_last(dma_rx_last),
      .dma_rx_valid(dma_rx_valid),
      .dma_rx_ready(dma_rx_ready),
      .wd_state(pcie_wd_state),
      .wd_a_q(pcie_wd_a_q),
      .miss_pulse(pcie_miss_pulse),
      .recov_pulse(pcie_recov_pulse),
      .dma_rx_discard(pcie_dma_rx_discard),
      .ctrl_enable(pcie_ctrl_enable),
      .tx_ring_base(pcie_tx_ring_base),
      .rx_ring_base(pcie_rx_ring_base),
      .doorbell_pulse(pcie_doorbell_pulse),
      .doorbell_seq(pcie_doorbell_seq)
  );

  // ===========================================================================
  // 6. Open LVDS-EXP v1.0 Expansion Link (GAP-19, Banks 34 / 16)
  // ===========================================================================
  lvds_expansion_link #(
      .N_CH(LVDS_N_CH),
      .SYM_DIV(LVDS_SYM_DIV),
      .FRAME_SYMS(LVDS_FRAME_SYMS),
      .FRAMES_PER_SF(LVDS_FRAMES_PER_SF),
      .LOCK_THRESH(LVDS_LOCK_THRESH),
      .CRC_ERR_LIMIT(LVDS_CRC_ERR_LIMIT),
      .RX_TIMEOUT_CYC(LVDS_RX_TIMEOUT_CYC),
      .CNT_W(CNT_W)
  ) u_lvds_exp (
      .clk(clk),
      .rst(rst),
      .prsnt_n(lvds_prsnt_n),
      .tx_cap_flags(lvds_tx_cap_flags),
      .tx_data(lvds_tx_data),
      .tx_valid(lvds_tx_valid),
      .tx_ready(lvds_tx_ready),
      .rx_data(lvds_rx_data),
      .rx_valid(lvds_rx_valid),
      .rx_ready(lvds_rx_ready),
      .tx_lane_data(lvds_tx_lane_data),
      .tx_sym_tick(lvds_tx_sym_tick),
      .tx_oe(lvds_tx_oe),
      .rx_lane_data(lvds_rx_lane_data),
      .rx_sym_valid(lvds_rx_sym_valid),
      .tx_frame_tick(lvds_tx_frame_tick),
      .tx_superframe_sync(lvds_tx_superframe_sync),
      .superframe_sync(lvds_superframe_sync),
      .link_up(lvds_link_up),
      .proto_compat(lvds_proto_compat),
      .rx_hdr(lvds_rx_hdr),
      .crc_err_cnt(lvds_crc_err_cnt),
      .sync_loss_cnt(lvds_sync_loss_cnt),
      .tx_underrun_cnt(lvds_tx_underrun_cnt),
      .rx_overrun_cnt(lvds_rx_overrun_cnt)
  );

endmodule

`default_nettype wire
