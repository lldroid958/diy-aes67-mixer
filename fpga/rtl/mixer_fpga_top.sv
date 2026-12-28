// -----------------------------------------------------------------------------
// mixer_fpga_top -- FPGA Slice 4 Unified Artix-7 Top-Level Integration.
//
// Integrates the complete multi-stage digital mixing console, BRAM alignment
// delay / PDC / Ping Insert, networking, clocking, PCIe insert, LVDS expansion,
// and SPI control-plane datapath (all frozen module RTL instantiated VERBATIM,
// zero edits to submodules or fpga/golden/):
//   * tdm8_i2s_framer (RX/TX) : TDM8 serial audio framers (replacing the
//                               single-stage m3a_system_top pilot wrapper)
//   * mixer_console_engine    : Multi-stage Strip -> Bus -> Main -> Matrix
//                               console (biquad_cascade_5band, compressor_core,
//                               tdm_crossbar_router x3, insert_tap_router x4
//                               with Pre/Post-DSP loops & feedback-loop guard)
//   * pdc_delay_and_ping      : Per-channel BRAM alignment delay, opt-in/capped
//                               per-bus PDC, and user-triggered Ping Insert
//   * unit_failover_crossfader: Unit B primary / local console+PDC backup
//   * atomic_ctrl_regbank     : Frame-boundary atomic shadow/active regbank
//                               (LIVE_CTRL + backward-compatible EQ/COMP/ROUTE
//                               descriptor replay extended with d_hi[25:24]
//                               cfg_stage targeting)
//   * spi_ctrl_bridge         : CH32H417 SPI2 Mode-0 slave -> regbank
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
//   96 kHz nominal). Synchronous active-high `rst`; tdm8_i2s_framer and
//   ptp_vcxo_pi_servo receive `rst_n = ~rst`. Vendor primitives (MMCM, ODDR,
//   IDELAYE2, ISERDES/OSERDES, GTP/XDMA hard IP) stay isolated outside this core
//   (docs/12, docs/16). Synthesis resource/timing numbers: PENDING_MEASUREMENT
//   (AGENTS.md Sec.2.1).
//
// Console -> PDC/Ping -> Failover Handshake:
//   pdc_delay_and_ping is a fixed 2-clk pipeline without a backpressure ready
//   port. `pdc_busy` tracks the single in-flight beat from `pdc_sample_en`
//   (matrix_valid & matrix_ready) to `pdc_out_valid`, guaranteeing zero drops,
//   zero overwrites, and clean backpressure into mixer_console_engine:
//     matrix_ready = (~pdc_busy) & ((~out_valid) | tx_ready)
//   On `pdc_out_valid`, unit_failover_crossfader registers the new crossfaded
//   frame and `out_valid` presents it to the TX TDM8 framer.
//
// Control Plane (SPI regbank + Direct Console Config):
//   `spi_ctrl_bridge` -> `atomic_ctrl_regbank` drives `LIVE_CTRL`
//   (force_backup, auto_recover, clear_fault, strip EQ/COMP/band bypass OR'd
//   with top-level bypass_strip_* pins) and triggers the frame-atomic descriptor
//   replay FSM (`con_replay_busy`). While `con_replay_busy == 1`, the replay
//   FSM drives `u_console`'s unified `cfg_*` bus; otherwise `con_cfg_*` drives
//   it directly (including all 4 insert_tap_router stages via `ins_*`).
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
    // Audio / TDM8 / Failover / Control Regbank parameters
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
    // Multi-stage Console Engine & Insert Tap Router parameters (Slice 4)
    parameter int unsigned CONSOLE_N_STRIPS         = M3A_NUM_CHANNELS,
    parameter int unsigned CONSOLE_N_BUSES          = 4,
    parameter int unsigned CONSOLE_N_MAIN           = 2,
    parameter int unsigned CONSOLE_N_MATRIX         = 4,
    parameter int          CONSOLE_COEFF_FRAC       = 33,
    parameter int unsigned CONSOLE_SEQ_BAND         = 1,
    parameter int unsigned CONSOLE_SEQ_MAC          = 1,
    parameter int unsigned INS_ID_W                 = 8,
    parameter bit          INS_ALLOW_EXT_SELF_ID    = 1'b0,
    // BRAM Alignment Delay, Opt-In/Capped PDC & Ping Insert parameters (Slice 4)
    parameter int unsigned PDC_MAX_DELAY            = 1024,
    parameter int unsigned PDC_XFADE_SHIFT          = 3,
    parameter int unsigned PDC_PING_TIMEOUT_SAMPLES = PDC_MAX_DELAY,
    parameter logic signed [23:0] PDC_PING_IMPULSE_AMP = 24'sh400000,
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
    parameter int unsigned STRIP_DELAY_ENABLE = 0,
    parameter int unsigned PATCH_ENABLE = 0,
    // Derived boundary widths (do not override)
    parameter int unsigned CON_MAX_SB               = (CONSOLE_N_STRIPS > CONSOLE_N_BUSES) ? CONSOLE_N_STRIPS : CONSOLE_N_BUSES,
    parameter int unsigned CON_MAX_SM               = (CON_MAX_SB > CONSOLE_N_MAIN) ? CON_MAX_SB : CONSOLE_N_MAIN,
    parameter int unsigned CON_MAX_CH               = (CON_MAX_SM > CONSOLE_N_MATRIX) ? CON_MAX_SM : CONSOLE_N_MATRIX,
    parameter int unsigned CON_CFGW                 = (CON_MAX_CH > 1) ? $clog2(CON_MAX_CH) : 1,
    parameter int unsigned CON_SRCW                 = (CON_MAX_SB > 1) ? $clog2(CON_MAX_SB) : 1,
    parameter int unsigned PDC_DELAY_W              = $clog2(PDC_MAX_DELAY + 1),
    parameter int unsigned PDC_LAT_W                = PDC_DELAY_W + 1,
    parameter int unsigned AES67_FILL_W             = $clog2(AES67_JB_SLOTS + 1),
    parameter int unsigned SW_FDB_IDX_W             = $clog2((SW_FDB_ENTRIES > 1) ? SW_FDB_ENTRIES : 2)
) (
    input  wire logic                                 clk,
    input  wire logic                                 rst,          // sync, active-high

    // ---- TDM8 serial audio & Unit B failover interface -----------------------
    output wire logic                                 m3a_rx_bclk_out,
    output wire logic                                 m3a_rx_fsync_out,
    input  wire logic                                 m3a_rx_sd_in,
    output wire logic                                 m3a_tx_bclk_out,
    output wire logic                                 m3a_tx_fsync_out,
    output wire logic                                 m3a_tx_sd_out,
    output wire logic                                 m3a_frame_tick,
    input  wire logic [M3A_NUM_CHANNELS*24-1:0]       unit_b_in,
    input  wire logic                                 unit_b_ok,
    output wire logic                                 active_is_backup,
    output wire logic                                 fault_latched,
    output wire logic [M3A_XFADE_SHIFT:0]             xfade_pos,
    input  wire logic                                 hard_mute,
    input  wire logic                                 sat_clear,
    output logic                                      sat_sticky,
    output wire logic                                 sat_any,
    output wire logic [CONSOLE_N_BUSES-1:0]           xb_sb_sat,
    output wire logic [CONSOLE_N_MAIN-1:0]            xb_bm_sat,
    output wire logic [CONSOLE_N_MATRIX-1:0]          xb_mm_sat,
    output wire logic [CONSOLE_N_STRIPS*25-1:0]       strip_gr_meter,
    output wire logic [CONSOLE_N_BUSES*25-1:0]        bus_gr_meter,
    output wire logic [CONSOLE_N_MAIN*25-1:0]         main_gr_meter,
    output wire logic [31:0]                          m3a_rx_overrun_cnt,
    output wire logic [31:0]                          m3a_tx_underrun_cnt,

    // ---- Multi-stage Console monitor taps, bypasses & unified config bus -----
    output wire logic [CONSOLE_N_BUSES*24-1:0]        bus_tap_out,
    output wire logic                                 bus_tap_valid,
    output wire logic [CONSOLE_N_MAIN*24-1:0]         main_tap_out,
    output wire logic                                 main_tap_valid,
    output wire logic                                 con_replay_busy,

    input  wire logic [CONSOLE_N_STRIPS-1:0]          bypass_strip_eq,
    input  wire logic [CONSOLE_N_STRIPS*5-1:0]        bypass_strip_band,
    input  wire logic [CONSOLE_N_STRIPS-1:0]          bypass_strip_comp,
    input  wire logic [CONSOLE_N_STRIPS-1:0]          bypass_strip_ins,
    input  wire logic [CONSOLE_N_BUSES-1:0]           bypass_bus_eq,
    input  wire logic [CONSOLE_N_BUSES*5-1:0]         bypass_bus_band,
    input  wire logic [CONSOLE_N_BUSES-1:0]           bypass_bus_comp,
    input  wire logic [CONSOLE_N_BUSES-1:0]           bypass_bus_ins,
    input  wire logic [CONSOLE_N_MAIN-1:0]            bypass_main_eq,
    input  wire logic [CONSOLE_N_MAIN*5-1:0]          bypass_main_band,
    input  wire logic [CONSOLE_N_MAIN-1:0]            bypass_main_comp,
    input  wire logic [CONSOLE_N_MAIN-1:0]            bypass_main_ins,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          bypass_mtx_ins,

    input  wire logic                                 con_cfg_we,
    input  wire logic                                 con_cfg_commit,
    input  wire logic [1:0]                           con_cfg_stage,
    input  wire logic [1:0]                           con_cfg_block,
    input  wire logic [CON_CFGW-1:0]                  con_cfg_chan,
    input  wire logic [2:0]                           con_cfg_band,
    input  wire logic [CON_SRCW-1:0]                  con_cfg_src,
    input  wire logic [2:0]                           con_cfg_addr,
    input  wire logic signed [CONSOLE_COEFF_FRAC+1:0] con_cfg_wdata,
    input  wire logic [2:0]                           con_cfg_ftype,
    input  wire logic                                 con_cfg_det,

    // ---- Pre/Post-DSP Insert Send/Return & Feedback-Loop Guard ---------------
    output wire logic [CONSOLE_N_STRIPS*24-1:0]       strip_ins_send_data,
    output wire logic [CONSOLE_N_STRIPS-1:0]          strip_ins_send_valid,
    input  wire logic [CONSOLE_N_STRIPS*24-1:0]       strip_ins_ret_data,
    input  wire logic [CONSOLE_N_STRIPS-1:0]          strip_ins_ret_valid,
    output wire logic [CONSOLE_N_BUSES*24-1:0]        bus_ins_send_data,
    output wire logic [CONSOLE_N_BUSES-1:0]           bus_ins_send_valid,
    input  wire logic [CONSOLE_N_BUSES*24-1:0]        bus_ins_ret_data,
    input  wire logic [CONSOLE_N_BUSES-1:0]           bus_ins_ret_valid,
    output wire logic [CONSOLE_N_MAIN*24-1:0]         main_ins_send_data,
    output wire logic [CONSOLE_N_MAIN-1:0]            main_ins_send_valid,
    input  wire logic [CONSOLE_N_MAIN*24-1:0]         main_ins_ret_data,
    input  wire logic [CONSOLE_N_MAIN-1:0]            main_ins_ret_valid,
    output wire logic [CONSOLE_N_MATRIX*24-1:0]       mtx_ins_send_data,
    output wire logic [CONSOLE_N_MATRIX-1:0]          mtx_ins_send_valid,
    input  wire logic [CONSOLE_N_MATRIX*24-1:0]       mtx_ins_ret_data,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          mtx_ins_ret_valid,

    input  wire logic                                 ins_en,
    input  wire logic                                 ins_tap_post,
    input  wire logic                                 ins_ext_rt,
    input  wire logic [INS_ID_W-1:0]                  ins_dst_id,
    input  wire logic [INS_ID_W-1:0]                  ins_src_id,
    input  wire logic [CON_MAX_CH-1:0]                ins_bus_zd_mask,
    input  wire logic [3:0]                           ins_fault_clear,
    output wire logic [3:0]                           ins_cfg_ready,
    output wire logic [3:0]                           ins_commit_ok,
    output wire logic [3:0]                           ins_fault_latched,
    output wire logic [3:0]                           ins_fault_reject_pulse,
    output wire logic [7:0]                           ins_fault_code,
    output wire logic [4*CON_CFGW-1:0]                ins_fault_chan,
    output wire logic [63:0]                          ins_reject_count,
    output wire logic                                 any_fault_latched,
    output wire logic                                 any_fault_reject_pulse,

    // ---- BRAM Alignment Delay, Opt-In/Capped Per-Bus PDC & Ping Insert -------
    output wire logic                                 pdc_sample_tick,
    output wire logic                                 pdc_out_valid,
    output wire logic [CONSOLE_N_MATRIX*24-1:0]       pdc_audio_out,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_in_sat_flag,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_sat_flag,
    input  wire logic                                 pdc_bus_en,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ch_en,
    input  wire logic [PDC_DELAY_W-1:0]               pdc_cap,
    input  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_l_internal,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          pdc_insert_lat_use_ext,
    input  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_ext_insert_latency,
    input  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_d_manual,
    output wire logic [PDC_LAT_W-1:0]                 pdc_group_l_max,
    output wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_target_delay,
    output wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_active_delay,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_clamped,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_xfade_active,
    output wire logic [CONSOLE_N_MATRIX*(PDC_XFADE_SHIFT+1)-1:0] pdc_xfade_pos,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_start,
    input  wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_abort,
    input  wire logic [23:0]                          pdc_ping_thresh,
    input  wire logic [CONSOLE_N_MATRIX*24-1:0]       pdc_insert_return_in,
    output wire logic [CONSOLE_N_MATRIX*24-1:0]       pdc_insert_send_out,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_busy,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_mute,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_done,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_timeout,
    output wire logic [CONSOLE_N_MATRIX-1:0]          pdc_ping_valid,
    output wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] pdc_ping_latency,

    // ---- CH32H417 SPI2 control bridge -> atomic_ctrl_regbank (Bank 35) -------
    input  wire logic                                 spi_sclk,
    input  wire logic                                 spi_cs_n,
    input  wire logic                                 spi_mosi,
    output wire logic                                 spi_miso,
    output wire logic                                 spi_irq_n,
    input  wire logic                                 scene_recall,
    output wire logic                                 commit_pending,
    output wire logic                                 commit_applied,
    output wire logic [M3A_EPOCH_W-1:0]               active_epoch,
    output wire logic                                 shadow_dirty,
    output wire logic [15:0]                          drop_conflict_cnt,

    // ---- External dual RGMII MAC Ports 0 & 1 (Banks 14 & 15) -----------------
    input  wire logic [15:0]                          eth_rx_axis_tdata,
    input  wire logic [1:0]                           eth_rx_axis_tvalid,
    output wire logic [1:0]                           eth_rx_axis_tready,
    input  wire logic [1:0]                           eth_rx_axis_tlast,
    input  wire logic [1:0]                           eth_rx_axis_tuser,
    output wire logic [15:0]                          eth_tx_axis_tdata,
    output wire logic [1:0]                           eth_tx_axis_tvalid,
    input  wire logic [1:0]                           eth_tx_axis_tready,
    output wire logic [1:0]                           eth_tx_axis_tlast,

    // ---- Internal CPU / PTPv2 raw L2 Ethernet port (shared on Switch Port 2) -
    input  wire logic [7:0]                           cpu_tx_axis_tdata,
    input  wire logic                                 cpu_tx_axis_tvalid,
    output wire logic                                 cpu_tx_axis_tready,
    input  wire logic                                 cpu_tx_axis_tlast,
    input  wire logic                                 cpu_tx_axis_tuser,
    output wire logic [7:0]                           cpu_rx_axis_tdata,
    output wire logic                                 cpu_rx_axis_tvalid,
    input  wire logic                                 cpu_rx_axis_tready,
    output wire logic                                 cpu_rx_axis_tlast,

    // ---- Switch configuration, managed FDB, and telemetry --------------------
    input  wire logic [2:0]                           cfg_sw_port_fwd_en,
    input  wire logic [1:0]                           cfg_sw_port_link_up,
    input  wire logic                                 cfg_sw_rx_drop_on_busy,
    input  wire logic                                 cfg_sw_learn_en,
    input  wire logic                                 cfg_sw_uuc_flood_en,
    input  wire logic                                 cfg_sw_mcast_flood_en,
    input  wire logic                                 cfg_sw_ptp_trap_local,
    input  wire logic                                 cfg_sw_domain_filter_en,
    input  wire logic [7:0]                           cfg_sw_ptp_domain,
    input  wire logic [1:0]                           cfg_sw_ptp_servo_port,
    input  wire logic                                 cfg_sw_st2022_7_dup_en,
    input  wire logic [1:0]                           cfg_sw_st2022_7_rx_mode,
    input  wire logic                                 fdb_wr_en,
    input  wire logic [SW_FDB_IDX_W-1:0]              fdb_wr_idx,
    input  wire logic                                 fdb_wr_valid,
    input  wire logic [47:0]                          fdb_wr_mac,
    input  wire logic [2:0]                           fdb_wr_port_mask,
    input  wire logic                                 fdb_wr_static,
    output wire logic [3*CNT_W-1:0]                   sw_rx_ok_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_tx_ok_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_drop_err_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_drop_runt_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_drop_ovf_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_drop_filter_cnt,
    output wire logic [3*CNT_W-1:0]                   sw_drop_busy_cnt,
    output wire logic [CNT_W-1:0]                     sw_st2022_7_dup_cnt,

    // ---- IEEE 1588-2008 clock, HW timestamps & VCXO PI servo DAC -------------
    input  wire logic [79:0]                          ptp_time_in,
    input  wire logic                                 cfg_ptp_holdover_en,
    input  wire logic [15:0]                          cfg_ptp_kp_q,
    input  wire logic [15:0]                          cfg_ptp_ki_q,
    input  wire logic [15:0]                          cfg_ptp_max_step_lsb,
    output wire logic [2:0]                           ptp_rx_ts_valid,
    output wire logic [2:0]                           ptp_tx_ts_valid,
    output wire logic [3*CNT_W-1:0]                   ptp_rx_ts_event_cnt,
    output wire logic [3*CNT_W-1:0]                   ptp_tx_ts_event_cnt,
    output wire logic                                 servo_sample_valid,
    output wire logic signed [31:0]                   servo_phase_err_ns,
    output wire logic signed [31:0]                   servo_path_delay_ns,
    output wire logic                                 servo_gm_switch_pulse,
    output wire logic [63:0]                          servo_gm_clock_id,
    output wire logic [15:0]                          vcxo_dac_code,
    output wire logic                                 vcxo_dac_valid,
    output wire logic                                 vcxo_locked,
    output wire logic                                 vcxo_sat_hi,
    output wire logic                                 vcxo_sat_lo,

    // ---- AES67 RTP/L24 audio & L2/IPv4/UDP encap config ----------------------
    input  wire logic [47:0]                          cfg_aes67_dst_mac,
    input  wire logic [47:0]                          cfg_aes67_src_mac,
    input  wire logic [31:0]                          cfg_aes67_src_ip,
    input  wire logic [31:0]                          cfg_aes67_dst_ip,
    input  wire logic [15:0]                          cfg_aes67_udp_src_port,
    input  wire logic [15:0]                          cfg_aes67_udp_dst_port,
    input  wire logic [6:0]                           cfg_aes67_payload_type,
    input  wire logic [31:0]                          cfg_aes67_tx_ssrc,
    input  wire logic [15:0]                          cfg_aes67_tx_init_seq,
    input  wire logic [31:0]                          cfg_aes67_tx_init_ts,
    input  wire logic                                 cfg_aes67_tx_en,
    input  wire logic                                 cfg_aes67_tx_marker,
    input  wire logic                                 cfg_aes67_rx_en,
    input  wire logic                                 cfg_aes67_rx_flush,
    input  wire logic [AES67_FILL_W-1:0]              cfg_aes67_jb_depth_pkts,
    input  wire logic                                 aes67_tx_audio_valid,
    output wire logic                                 aes67_tx_audio_ready,
    input  wire logic [AES67_N_CH*24-1:0]             aes67_tx_audio_data,
    input  wire logic                                 aes67_rx_playout_tick,
    output wire logic                                 aes67_rx_audio_valid,
    output wire logic [AES67_N_CH*24-1:0]             aes67_rx_audio_data,
    output wire logic                                 aes67_rx_audio_underrun,
    output wire logic                                 aes67_rx_ssrc_locked,
    output wire logic [31:0]                          aes67_rx_locked_ssrc,
    output wire logic                                 aes67_rx_primed,
    output wire logic [31:0]                          aes67_rx_playout_ts,
    output wire logic [AES67_FILL_W-1:0]              aes67_rx_fill_pkts,
    output wire logic [CNT_W-1:0]                     aes67_tx_pkt_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_pkt_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_malformed_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_late_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_overrun_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_dup_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_underrun_cnt,
    output wire logic [CNT_W-1:0]                     aes67_rx_seq_gap_cnt,

    // ---- PCIe Gen2 x1 VST3 insert & XDMA BAR0 v1.0 shim (Bank 216) -----------
    input  wire logic [PCIE_N_CH*24-1:0]              pcie_x_in,
    input  wire logic                                 pcie_x_valid,
    output wire logic                                 pcie_x_ready,
    output wire logic [PCIE_N_CH*24-1:0]              pcie_y_out,
    output wire logic [PCIE_N_CH-1:0]                 pcie_sat_flag,
    output wire logic                                 pcie_y_valid,
    input  wire logic                                 pcie_y_ready,
    input  wire logic [PCIE_AXIL_ADDR_W-1:0]          s_axil_awaddr,
    input  wire logic                                 s_axil_awvalid,
    output wire logic                                 s_axil_awready,
    input  wire logic [31:0]                          s_axil_wdata,
    input  wire logic [3:0]                           s_axil_wstrb,
    input  wire logic                                 s_axil_wvalid,
    output wire logic                                 s_axil_wready,
    output wire logic [1:0]                           s_axil_bresp,
    output wire logic                                 s_axil_bvalid,
    input  wire logic                                 s_axil_bready,
    input  wire logic [PCIE_AXIL_ADDR_W-1:0]          s_axil_araddr,
    input  wire logic                                 s_axil_arvalid,
    output wire logic                                 s_axil_arready,
    output wire logic [31:0]                          s_axil_rdata,
    output wire logic [1:0]                           s_axil_rresp,
    output wire logic                                 s_axil_rvalid,
    input  wire logic                                 s_axil_rready,
    output wire logic [31:0]                          m_axis_c2h_tdata,
    output wire logic                                 m_axis_c2h_tvalid,
    input  wire logic                                 m_axis_c2h_tready,
    output wire logic                                 m_axis_c2h_tlast,
    input  wire logic [31:0]                          s_axis_h2c_tdata,
    input  wire logic                                 s_axis_h2c_tvalid,
    output wire logic                                 s_axis_h2c_tready,
    input  wire logic                                 s_axis_h2c_tlast,
    output wire logic                                 pcie_ctrl_enable,
    output wire logic [63:0]                          pcie_tx_ring_base,
    output wire logic [63:0]                          pcie_rx_ring_base,
    output wire logic                                 pcie_doorbell_pulse,
    output wire logic [15:0]                          pcie_doorbell_seq,
    output wire logic [1:0]                           pcie_wd_state,
    output wire logic [31:0]                          pcie_wd_a_q,
    output wire logic                                 pcie_miss_pulse,
    output wire logic                                 pcie_recov_pulse,
    output wire logic                                 pcie_dma_rx_discard,

    // ---- Open LVDS-EXP v1.0 expansion link (Banks 34 / 16) -------------------
    input  wire logic                                 lvds_prsnt_n,
    input  wire logic [2:0]                           lvds_tx_cap_flags,
    input  wire logic [LVDS_N_CH*24-1:0]              lvds_tx_data,
    input  wire logic                                 lvds_tx_valid,
    output wire logic                                 lvds_tx_ready,
    output wire logic [LVDS_N_CH*24-1:0]              lvds_rx_data,
    output wire logic                                 lvds_rx_valid,
    input  wire logic                                 lvds_rx_ready,
    output wire logic [3:0]                           lvds_tx_lane_data,
    output wire logic                                 lvds_tx_sym_tick,
    output wire logic                                 lvds_tx_oe,
    input  wire logic [3:0]                           lvds_rx_lane_data,
    input  wire logic                                 lvds_rx_sym_valid,
    output wire logic                                 lvds_tx_frame_tick,
    output wire logic                                 lvds_tx_superframe_sync,
    output wire logic                                 lvds_superframe_sync,
    output wire logic                                 lvds_link_up,
    output wire logic                                 lvds_proto_compat,
    output wire logic [31:0]                          lvds_rx_hdr,
    output wire logic [CNT_W-1:0]                     lvds_crc_err_cnt,
    output wire logic [CNT_W-1:0]                     lvds_sync_loss_cnt,
    output wire logic [CNT_W-1:0]                     lvds_tx_underrun_cnt,
    output wire logic [CNT_W-1:0]                     lvds_rx_overrun_cnt,
    input wire [8*CONSOLE_N_STRIPS-1:0] patch_strip,
    input wire [8*M3A_NUM_CHANNELS-1:0] patch_local,
    input wire [8*AES67_N_CH-1:0] patch_aes,
    input wire [8*PCIE_N_CH-1:0] patch_pcie,
    input wire [8*LVDS_N_CH-1:0] patch_lvds,
    output wire [2:0] patch_rx_overrun, patch_tx_overrun
);

  // ---- local constants & parameter guards ------------------------------------
  localparam int unsigned M3A_REG_ADDR_W   = (M3A_NUM_REGS > 1) ? $clog2(M3A_NUM_REGS) : 1;
  localparam int unsigned M3A_BBR          = (M3A_NUM_CHANNELS * 5 + 31) / 32;
  localparam int unsigned M3A_DESC_BASE    = M3A_BBR + 2;
  localparam int unsigned M3A_N_DESC       = (M3A_NUM_REGS - M3A_DESC_BASE) / 2;
  localparam int unsigned M3A_IDXPW        = (M3A_N_DESC > 1) ? $clog2(M3A_N_DESC) : 1;
  localparam logic [M3A_IDXPW-1:0] M3A_DESC_LAST = M3A_IDXPW'(M3A_N_DESC - 1);
  localparam logic [1:0]  RP_IDLE          = 2'd0;
  localparam logic [1:0]  RP_RUN           = 2'd1;

  localparam int unsigned PCIE_SMP_W       = (PCIE_B > 1) ? $clog2(PCIE_B) : 1;
  localparam int unsigned AES67_ETH_HDR_B  = 42;
  localparam int unsigned AES67_RTP_BYTES  = 12 + AES67_SPP * AES67_N_CH * 3;
  localparam int unsigned AES67_UDP_BYTES  = 8 + AES67_RTP_BYTES;
  localparam int unsigned AES67_IPV4_BYTES = 20 + AES67_UDP_BYTES;
  localparam int unsigned AES67_ETH_BYTES  = AES67_ETH_HDR_B + AES67_RTP_BYTES;
  localparam logic [15:0] AES67_UDP_LEN16  = 16'(AES67_UDP_BYTES);
  localparam logic [15:0] AES67_IPV4_LEN16 = 16'(AES67_IPV4_BYTES);

  localparam logic [1:0] P2TX_IDLE    = 2'd0;
  localparam logic [1:0] P2TX_CPU     = 2'd1;
  localparam logic [1:0] P2TX_HDR     = 2'd2;
  localparam logic [1:0] P2TX_PAY     = 2'd3;

  localparam logic [1:0] P2RX_HDR     = 2'd0;
  localparam logic [1:0] P2RX_AES_PAY = 2'd1;
  localparam logic [1:0] P2RX_CPU_HDR = 2'd2;
  localparam logic [1:0] P2RX_CPU_PAY = 2'd3;

  generate
    if ((PATCH_ENABLE > 1) ||
        (PATCH_ENABLE && ((M3A_NUM_CHANNELS + AES67_N_CH + PCIE_N_CH + LVDS_N_CH > 255) ||
                          (CONSOLE_N_MATRIX > 255))) ||
        (M3A_NUM_REGS < 8) || (M3A_NUM_REGS > 128) ||
        (M3A_NUM_REGS < (M3A_DESC_BASE + 2)) ||
        (CONSOLE_COEFF_FRAC != 33) ||
        (PDC_DELAY_W > 11) ||
        (INS_ID_W > 8) ||
        (AES67_ETH_BYTES < SW_MIN_FRAME_BYTES) ||
        (AES67_ETH_BYTES > SW_MAX_FRAME_BYTES)) begin : g_bad_top_params
      mixer_fpga_top_invalid_parameters u_bad_params();
    end
  endgenerate

  wire logic rst_n = ~rst;

  // ===========================================================================
  // 1. Control Plane: spi_ctrl_bridge <-> atomic_ctrl_regbank + replay FSM
  // ===========================================================================
  wire logic                      spi_reg_wr_en;
  wire logic [M3A_REG_ADDR_W-1:0] spi_reg_wr_addr;
  wire logic [31:0]               spi_reg_wr_data;
  wire logic [3:0]                spi_reg_wr_be;
  wire logic                      spi_reg_commit_req;
  wire logic [M3A_EPOCH_W-1:0]    spi_reg_commit_epoch;
  wire logic [M3A_REG_ADDR_W-1:0] spi_reg_rd_addr;
  wire logic                      spi_reg_rd_sel_shadow;
  wire logic [31:0]               regbank_rdata;
  wire logic [M3A_NUM_REGS*32-1:0] active_regs;
  wire logic [7:0]                spi_ext_rd_addr;
  logic [31:0]                    spi_ext_rd_data;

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
      .reg_rd_data(regbank_rdata),
      .commit_pending(commit_pending),
      .commit_applied(commit_applied),
      .shadow_dirty(shadow_dirty),
      .drop_conflict_cnt(drop_conflict_cnt),
      .active_epoch(active_epoch),
      .ext_rd_addr(spi_ext_rd_addr),
      .ext_rd_data(spi_ext_rd_data)
  );

  atomic_ctrl_regbank #(
      .NUM_REGS(M3A_NUM_REGS),
      .DATA_W(32),
      .EPOCH_W(M3A_EPOCH_W),
      .ADDR_W(M3A_REG_ADDR_W)
  ) u_regbank (
      .clk(clk),
      .rst(rst),
      .wr_en(spi_reg_wr_en),
      .wr_addr(spi_reg_wr_addr),
      .wr_data(spi_reg_wr_data),
      .wr_be(spi_reg_wr_be),
      .commit_req(spi_reg_commit_req),
      .commit_epoch_in(spi_reg_commit_epoch),
      .scene_recall(scene_recall),
      .frame_boundary(m3a_frame_tick),
      .active_regs(active_regs),
      .active_epoch(active_epoch),
      .commit_pending(commit_pending),
      .commit_applied(commit_applied),
      .drop_conflict_cnt(drop_conflict_cnt),
      .shadow_dirty(shadow_dirty),
      .rd_addr(spi_reg_rd_addr),
      .rd_sel_shadow(spi_reg_rd_sel_shadow),
      .rd_data(regbank_rdata)
  );

  // Live controls from ACTIVE bank reg0 (frame-atomic)
  wire logic [31:0] live_ctrl    = active_regs[31:0];
  wire logic        force_backup = live_ctrl[0];
  wire logic        auto_recover = live_ctrl[1];
  wire logic        clear_fault  = live_ctrl[2];

  // Descriptor replay FSM (backward-compatible with m3a_system_top;
  // d_hi[25:24] = stage; d_hi[5:3] == 3'd7 = ECO-006 extended opcodes)
  logic [1:0]           rp_state;
  logic [M3A_IDXPW-1:0] replay_idx;

  // Persistent SPI control overrides & one-shot command deduplication (ECO-006)
  logic [CONSOLE_N_STRIPS*11-1:0] spi_strip_delay;
  logic [31:0] spi_eq_mask [0:3];
  logic [31:0] spi_comp_mask [0:3];
  logic [CONSOLE_N_STRIPS-1:0]    spi_bypass_strip_ins;
  logic [CONSOLE_N_BUSES-1:0]     spi_bypass_bus_ins;
  logic [CONSOLE_N_MAIN-1:0]      spi_bypass_main_ins;
  logic [CONSOLE_N_MATRIX-1:0]    spi_bypass_mtx_ins;
  logic [3:0]                     spi_ins_fault_clear;
  logic [3:0]                     last_fclr_seq;

  logic                           spi_pdc_global_valid;
  logic                           spi_pdc_bus_en;
  logic [10:0]                    spi_pdc_cap;
  logic [CONSOLE_N_MATRIX-1:0]    spi_pdc_ch_en;
  logic [CONSOLE_N_MATRIX-1:0]    spi_pdc_ch_valid;
  logic [CONSOLE_N_MATRIX*11-1:0] spi_pdc_d_manual;
  logic [CONSOLE_N_MATRIX*11-1:0] spi_pdc_l_internal;
  logic [CONSOLE_N_MATRIX*11-1:0] spi_pdc_ext_ins_lat;
  logic [CONSOLE_N_MATRIX-1:0]    spi_pdc_use_ext;
  logic                           spi_pdc_thresh_valid;
  logic [23:0]                    spi_pdc_ping_thresh;
  logic [CONSOLE_N_MATRIX-1:0]    spi_pdc_ping_start;
  logic [CONSOLE_N_MATRIX-1:0]    spi_pdc_ping_abort;
  logic [3:0]                     last_ping_seq;

  logic [31:0] d_lo, d_hi;
  logic        rp_cfg_we, rp_cfg_commit, rp_cfg_det;
  logic [1:0]  rp_cfg_stage, rp_cfg_block;
  logic [2:0]  rp_cfg_band, rp_cfg_addr, rp_cfg_ftype;
  logic [4:0]  rp_chan_raw, rp_src_raw;
  logic signed [CONSOLE_COEFF_FRAC+1:0] rp_cfg_wdata;
  logic                   rp_ins_en, rp_ins_tap_post, rp_ins_ext_rt;
  logic [INS_ID_W-1:0]    rp_ins_dst_id, rp_ins_src_id;
  logic [CON_MAX_CH-1:0]  rp_ins_bus_zd_mask;
  wire logic              rp_stall;

  // Bit 8 selects the board map. Replay into a persistent image and publish
  // it together on the first audio boundary following the last descriptor.
  logic [6*32*9-1:0] patch_shadow, patch_active;
  logic patch_pending;
  always_ff @(posedge clk) begin
    if (rst) begin
      patch_shadow <= {192{9'h100}};
      patch_active <= {192{9'h100}};
      patch_pending <= 1'b0;
    end else if (PATCH_ENABLE) begin
      if (rp_state == RP_RUN) begin
        if (d_hi[31] && d_hi[7:0] == 8'hff && d_hi[13] && d_hi[16:14] < 6)
          patch_shadow[9*{d_hi[16:14],d_hi[12:8]} +: 9] <= d_lo[8:0];
        if (!rp_stall && replay_idx == M3A_DESC_LAST) patch_pending <= 1'b1;
      end else if (patch_pending && m3a_frame_tick) begin
        patch_active <= patch_shadow;
        patch_pending <= 1'b0;
      end
    end
  end
  wire [CONSOLE_N_STRIPS-1:0] pre_send;
  for (genvar i=0; i<CONSOLE_N_STRIPS; i++) begin : g_tap
    assign pre_send[i] = PATCH_ENABLE && !patch_active[9*(160+i)+8] && patch_active[9*(160+i)];
  end
  wire [8*CONSOLE_N_STRIPS-1:0] active_strip;
  for (genvar i=0; i<CONSOLE_N_STRIPS; i++) begin : g_sel_strip
    if (i < 32) begin
      wire [8:0] entry = patch_active[9*(0+i) +: 9];
      assign active_strip[8*i +: 8] = entry[8] ? patch_strip[8*i +: 8] : entry[7:0];
    end else assign active_strip[8*i +: 8] = patch_strip[8*i +: 8];
  end
  wire [8*M3A_NUM_CHANNELS-1:0] active_local;
  for (genvar i=0; i<M3A_NUM_CHANNELS; i++) begin : g_sel_local
    if (i < 32) begin
      wire [8:0] entry = patch_active[9*(32+i) +: 9];
      assign active_local[8*i +: 8] = entry[8] ? patch_local[8*i +: 8] : entry[7:0];
    end else assign active_local[8*i +: 8] = patch_local[8*i +: 8];
  end
  wire [8*AES67_N_CH-1:0] active_aes;
  for (genvar i=0; i<AES67_N_CH; i++) begin : g_sel_aes
    if (i < 32) begin
      wire [8:0] entry = patch_active[9*(64+i) +: 9];
      assign active_aes[8*i +: 8] = entry[8] ? patch_aes[8*i +: 8] : entry[7:0];
    end else assign active_aes[8*i +: 8] = patch_aes[8*i +: 8];
  end
  wire [8*PCIE_N_CH-1:0] active_pcie;
  for (genvar i=0; i<PCIE_N_CH; i++) begin : g_sel_pcie
    if (i < 32) begin
      wire [8:0] entry = patch_active[9*(96+i) +: 9];
      assign active_pcie[8*i +: 8] = entry[8] ? patch_pcie[8*i +: 8] : entry[7:0];
    end else assign active_pcie[8*i +: 8] = patch_pcie[8*i +: 8];
  end
  wire [8*LVDS_N_CH-1:0] active_lvds;
  for (genvar i=0; i<LVDS_N_CH; i++) begin : g_sel_lvds
    if (i < 32) begin
      wire [8:0] entry = patch_active[9*(128+i) +: 9];
      assign active_lvds[8*i +: 8] = entry[8] ? patch_lvds[8*i +: 8] : entry[7:0];
    end else assign active_lvds[8*i +: 8] = patch_lvds[8*i +: 8];
  end
  assign rp_stall = (rp_state == RP_RUN) && d_hi[31] &&
                    (d_hi[5:3] == 3'd7) && (d_hi[2:0] == 3'd0) &&
                    (!ins_cfg_ready[d_hi[25:24]]);

  always_ff @(posedge clk) begin
    if (rst) begin
      rp_state             <= RP_IDLE;
      replay_idx           <= {M3A_IDXPW{1'b0}};
      for (int j = 0; j < 4; j++) begin
        spi_eq_mask[j] <= 0;
        spi_comp_mask[j] <= 0;
      end
      spi_strip_delay <= '0;
      spi_bypass_strip_ins <= {CONSOLE_N_STRIPS{1'b0}};
      spi_bypass_bus_ins   <= {CONSOLE_N_BUSES{1'b0}};
      spi_bypass_main_ins  <= {CONSOLE_N_MAIN{1'b0}};
      spi_bypass_mtx_ins   <= {CONSOLE_N_MATRIX{1'b0}};
      spi_ins_fault_clear  <= 4'd0;
      last_fclr_seq        <= 4'd0;
      spi_pdc_global_valid <= 1'b0;
      spi_pdc_bus_en       <= 1'b0;
      spi_pdc_cap          <= 11'd0;
      spi_pdc_ch_en        <= {CONSOLE_N_MATRIX{1'b0}};
      spi_pdc_ch_valid     <= {CONSOLE_N_MATRIX{1'b0}};
      spi_pdc_d_manual     <= {(CONSOLE_N_MATRIX*11){1'b0}};
      spi_pdc_l_internal   <= {(CONSOLE_N_MATRIX*11){1'b0}};
      spi_pdc_ext_ins_lat  <= {(CONSOLE_N_MATRIX*11){1'b0}};
      spi_pdc_use_ext      <= {CONSOLE_N_MATRIX{1'b0}};
      spi_pdc_thresh_valid <= 1'b0;
      spi_pdc_ping_thresh  <= 24'd0;
      spi_pdc_ping_start   <= {CONSOLE_N_MATRIX{1'b0}};
      spi_pdc_ping_abort   <= {CONSOLE_N_MATRIX{1'b0}};
      last_ping_seq        <= 4'd0;
    end else begin
      // One-shot command pulses default to 0 every cycle
      spi_ins_fault_clear <= 4'd0;
      spi_pdc_ping_start  <= {CONSOLE_N_MATRIX{1'b0}};
      spi_pdc_ping_abort  <= {CONSOLE_N_MATRIX{1'b0}};

      case (rp_state)
        RP_IDLE: begin
          if (commit_applied) begin
            rp_state   <= RP_RUN;
            replay_idx <= {M3A_IDXPW{1'b0}};
          end
        end
        RP_RUN: begin
          if (d_hi[31] && (d_hi[5:3] == 3'd7)) begin
            case (d_hi[2:0])
              3'd7: begin // stage bypass masks, advertised by DESC_CAPS[1]
                case (d_hi[7:6])
                  2'd0: spi_eq_mask[d_hi[25:24]] <= d_lo;
                  2'd1: spi_comp_mask[d_hi[25:24]] <= d_lo;
                  2'd3: if (!d_hi[13] && STRIP_DELAY_ENABLE && d_hi[25:24] == 0 &&
                               int'(d_hi[12:8]) < CONSOLE_N_STRIPS && d_lo <= 1024)
                    spi_strip_delay[11*d_hi[12:8] +: 11] <= d_lo[10:0];
                  2'd2: case (d_hi[25:24])
                    2'd0: spi_bypass_strip_ins <= CONSOLE_N_STRIPS'(d_lo);
                    2'd1: spi_bypass_bus_ins <= CONSOLE_N_BUSES'(d_lo);
                    2'd2: spi_bypass_main_ins <= CONSOLE_N_MAIN'(d_lo);
                    2'd3: spi_bypass_mtx_ins <= CONSOLE_N_MATRIX'(d_lo);
                  endcase
                  default: ;
                endcase
              end
              3'd1: begin // DFL_EXT_INS_BYPASS
                case (d_hi[25:24])
                  2'd0: for (int k = 0; k < CONSOLE_N_STRIPS; k = k + 1)
                          if (k < 16) spi_bypass_strip_ins[k] <= d_lo[k];
                  2'd1: for (int k = 0; k < CONSOLE_N_BUSES; k = k + 1)
                          if (k < 16) spi_bypass_bus_ins[k] <= d_lo[k];
                  2'd2: for (int k = 0; k < CONSOLE_N_MAIN; k = k + 1)
                          if (k < 16) spi_bypass_main_ins[k] <= d_lo[k];
                  2'd3: for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1)
                          if (k < 16) spi_bypass_mtx_ins[k] <= d_lo[k];
                  default: ;
                endcase
              end
              3'd2: begin // DFL_EXT_INS_FAULT_CLR (one-shot, seq-gated)
                if ((d_hi[29:26] != 4'd0) && (d_hi[29:26] != last_fclr_seq)) begin
                  spi_ins_fault_clear <= d_lo[3:0];
                  last_fclr_seq       <= d_hi[29:26];
                end
              end
              3'd3: begin // DFL_EXT_PDC_GLOBAL
                spi_pdc_global_valid <= 1'b1;
                spi_pdc_bus_en       <= d_lo[0];
                spi_pdc_cap          <= d_lo[11:1];
                for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1)
                  if (k < 16) spi_pdc_ch_en[k] <= d_lo[16 + k];
              end
              3'd4: begin // DFL_EXT_PDC_CHAN
                for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
                  if ((k < 16) && (d_hi[9:6] == 4'(k))) begin
                    spi_pdc_ch_valid[k]            <= 1'b1;
                    spi_pdc_d_manual[k*11 +: 11]   <= d_lo[10:0];
                    spi_pdc_l_internal[k*11 +: 11] <= d_lo[21:11];
                    spi_pdc_ext_ins_lat[k*11 +: 11] <= {d_hi[10], d_lo[31:22]};
                    spi_pdc_use_ext[k]             <= d_hi[11];
                  end
                end
              end
              3'd5: begin // DFL_EXT_PDC_PING_THRESH
                spi_pdc_thresh_valid <= 1'b1;
                spi_pdc_ping_thresh  <= d_lo[23:0];
              end
              3'd6: begin // DFL_EXT_PDC_PING_CMD (one-shot, seq-gated)
                if ((d_hi[29:26] != 4'd0) && (d_hi[29:26] != last_ping_seq)) begin
                  for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
                    if (k < 16) begin
                      spi_pdc_ping_start[k] <= d_lo[k];
                      spi_pdc_ping_abort[k] <= d_lo[16 + k];
                    end
                  end
                  last_ping_seq <= d_hi[29:26];
                end
              end
              default: ; // subop 0 handled combinational with rp_stall
            endcase
          end
          if (!rp_stall) begin
            if (replay_idx == M3A_DESC_LAST) rp_state <= RP_IDLE;
            else replay_idx <= replay_idx + {{(M3A_IDXPW-1){1'b0}}, 1'b1};
          end
        end
        default: rp_state <= RP_IDLE;
      endcase
    end
  end

  assign con_replay_busy = (rp_state == RP_RUN);

  always_comb begin
    d_lo               = 32'd0;
    d_hi               = 32'd0;
    rp_cfg_we          = 1'b0;
    rp_cfg_commit      = 1'b0;
    rp_cfg_stage       = 2'd0;
    rp_cfg_block       = 2'd0;
    rp_cfg_band        = 3'd0;
    rp_cfg_addr        = 3'd0;
    rp_cfg_ftype       = 3'd0;
    rp_cfg_det         = 1'b0;
    rp_chan_raw        = 5'd0;
    rp_src_raw         = 5'd0;
    rp_cfg_wdata       = {(CONSOLE_COEFF_FRAC+2){1'b0}};
    rp_ins_en          = 1'b0;
    rp_ins_tap_post    = 1'b0;
    rp_ins_ext_rt      = 1'b0;
    rp_ins_dst_id      = {INS_ID_W{1'b0}};
    rp_ins_src_id      = {INS_ID_W{1'b0}};
    rp_ins_bus_zd_mask = {CON_MAX_CH{1'b0}};
    if (rp_state == RP_RUN) begin
      d_lo = active_regs[(M3A_DESC_BASE + 2*int'(replay_idx))*32 +: 32];
      d_hi = active_regs[(M3A_DESC_BASE + 2*int'(replay_idx) + 1)*32 +: 32];
      if (d_hi[31]) begin
        // EXT uses these bits for one-shot sequence numbers.
        rp_chan_raw  = {(d_hi[5:3] != 3'd7) && d_hi[26], d_hi[9:6]};
        rp_cfg_band  = d_hi[12:10];
        rp_src_raw   = {(d_hi[5:3] == 3'd3) && d_hi[27], d_hi[16:13]};
        rp_cfg_addr  = d_hi[19:17];
        rp_cfg_ftype = d_hi[22:20];
        rp_cfg_det   = d_hi[23];
        rp_cfg_stage = d_hi[25:24];
        case (d_hi[5:3])
          3'd1: begin
            rp_cfg_we    = 1'b1;
            rp_cfg_block = 2'd0;
            rp_cfg_wdata = $signed({d_hi[2:0], d_lo});
          end
          3'd2: begin
            rp_cfg_we    = 1'b1;
            rp_cfg_block = 2'd1;
            rp_cfg_wdata = $signed({{3{d_lo[31]}}, d_lo});
          end
          3'd3: begin
            rp_cfg_we    = 1'b1;
            rp_cfg_block = 2'd2;
            rp_cfg_wdata = $signed({{3{d_lo[31]}}, d_lo});
          end
          3'd4: begin
            rp_cfg_commit = 1'b1;
            rp_cfg_block  = 2'd0;
          end
          3'd5: begin
            rp_cfg_commit = 1'b1;
            rp_cfg_block  = 2'd1;
          end
          3'd6: begin
            rp_cfg_commit = 1'b1;
            rp_cfg_block  = 2'd2;
          end
          3'd7: begin
            if (d_hi[2:0] == 3'd0) begin // DFL_EXT_INS_COMMIT
              rp_cfg_block    = 2'd3;
              rp_cfg_commit   = ins_cfg_ready[d_hi[25:24]];
              rp_ins_en       = d_hi[10];
              rp_ins_tap_post = d_hi[11];
              rp_ins_ext_rt   = d_hi[12];
              rp_ins_dst_id   = d_lo[INS_ID_W-1:0];
              rp_ins_src_id   = d_lo[8 +: INS_ID_W];
              for (int k = 0; k < CON_MAX_CH; k = k + 1)
                if (k < 16) rp_ins_bus_zd_mask[k] = d_lo[16 + k];
            end
          end
          default: ;
        endcase
        // Reject non-representable addresses before slicing to the physical
        // port widths. The console validates non-power-of-two lane counts.
        if ((int'(rp_chan_raw) >= (1 << CON_CFGW)) ||
            (int'(rp_src_raw) >= (1 << CON_SRCW) && d_hi[5:3] == 3'd3)) begin
          rp_cfg_we = 1'b0;
          rp_cfg_commit = 1'b0;
        end
      end
    end
  end

  wire logic [CON_CFGW-1:0] rp_cfg_chan;
  wire logic [CON_SRCW-1:0] rp_cfg_src;
  generate
    for (genvar i = 0; i < CON_CFGW; i = i + 1) begin : g_rp_chan
      if (i < 5) begin : g_lo
        assign rp_cfg_chan[i] = rp_chan_raw[i];
      end else begin : g_hi
        assign rp_cfg_chan[i] = 1'b0;
      end
    end
    for (genvar i = 0; i < CON_SRCW; i = i + 1) begin : g_rp_src
      if (i < 5) begin : g_lo
        assign rp_cfg_src[i] = rp_src_raw[i];
      end else begin : g_hi
        assign rp_cfg_src[i] = 1'b0;
      end
    end
  endgenerate

  wire logic                                 eff_cfg_we     = con_replay_busy ? rp_cfg_we     : con_cfg_we;
  wire logic                                 eff_cfg_commit = con_replay_busy ? rp_cfg_commit : con_cfg_commit;
  wire logic [1:0]                           eff_cfg_stage  = con_replay_busy ? rp_cfg_stage  : con_cfg_stage;
  wire logic [1:0]                           eff_cfg_block  = con_replay_busy ? rp_cfg_block  : con_cfg_block;
  wire logic [CON_CFGW-1:0]                  eff_cfg_chan   = con_replay_busy ? rp_cfg_chan   : con_cfg_chan;
  wire logic [2:0]                           eff_cfg_band   = con_replay_busy ? rp_cfg_band   : con_cfg_band;
  wire logic [CON_SRCW-1:0]                  eff_cfg_src    = con_replay_busy ? rp_cfg_src    : con_cfg_src;
  wire logic [2:0]                           eff_cfg_addr   = con_replay_busy ? rp_cfg_addr   : con_cfg_addr;
  wire logic signed [CONSOLE_COEFF_FRAC+1:0] eff_cfg_wdata  = con_replay_busy ? rp_cfg_wdata  : con_cfg_wdata;
  wire logic [2:0]                           eff_cfg_ftype  = con_replay_busy ? rp_cfg_ftype  : con_cfg_ftype;
  wire logic                                 eff_cfg_det    = con_replay_busy ? rp_cfg_det    : con_cfg_det;

  wire logic                                 eff_ins_en          = con_replay_busy ? rp_ins_en          : ins_en;
  wire logic                                 eff_ins_tap_post    = con_replay_busy ? rp_ins_tap_post    : ins_tap_post;
  wire logic                                 eff_ins_ext_rt      = con_replay_busy ? rp_ins_ext_rt      : ins_ext_rt;
  wire logic [INS_ID_W-1:0]                  eff_ins_dst_id      = con_replay_busy ? rp_ins_dst_id      : ins_dst_id;
  wire logic [INS_ID_W-1:0]                  eff_ins_src_id      = con_replay_busy ? rp_ins_src_id      : ins_src_id;
  wire logic [CON_MAX_CH-1:0]                eff_ins_bus_zd_mask = con_replay_busy ? rp_ins_bus_zd_mask : ins_bus_zd_mask;
  wire logic [3:0]                           eff_ins_fault_clear = ins_fault_clear | spi_ins_fault_clear;
  wire logic [CONSOLE_N_STRIPS-1:0]          eff_bypass_strip_ins = bypass_strip_ins | spi_bypass_strip_ins;
  wire logic [CONSOLE_N_BUSES-1:0]           eff_bypass_bus_ins   = bypass_bus_ins   | spi_bypass_bus_ins;
  wire logic [CONSOLE_N_MAIN-1:0]            eff_bypass_main_ins  = bypass_main_ins  | spi_bypass_main_ins;
  wire logic [CONSOLE_N_MATRIX-1:0]          eff_bypass_mtx_ins   = bypass_mtx_ins   | spi_bypass_mtx_ins;

  // Active insert config readback wires (exposed from mixer_console_engine, ECO-006)
  wire logic [CONSOLE_N_STRIPS-1:0]          strip_ins_act_en;
  wire logic [CONSOLE_N_STRIPS-1:0]          strip_ins_act_tap_post;
  wire logic [CONSOLE_N_STRIPS-1:0]          strip_ins_act_ext_rt;
  wire logic [CONSOLE_N_STRIPS*INS_ID_W-1:0] strip_ins_act_dst_id;
  wire logic [CONSOLE_N_STRIPS*INS_ID_W-1:0] strip_ins_act_src_id;
  wire logic [CONSOLE_N_BUSES-1:0]           bus_ins_act_en;
  wire logic [CONSOLE_N_BUSES-1:0]           bus_ins_act_tap_post;
  wire logic [CONSOLE_N_BUSES-1:0]           bus_ins_act_ext_rt;
  wire logic [CONSOLE_N_BUSES*INS_ID_W-1:0]  bus_ins_act_dst_id;
  wire logic [CONSOLE_N_BUSES*INS_ID_W-1:0]  bus_ins_act_src_id;
  wire logic [CONSOLE_N_MAIN-1:0]            main_ins_act_en;
  wire logic [CONSOLE_N_MAIN-1:0]            main_ins_act_tap_post;
  wire logic [CONSOLE_N_MAIN-1:0]            main_ins_act_ext_rt;
  wire logic [CONSOLE_N_MAIN*INS_ID_W-1:0]   main_ins_act_dst_id;
  wire logic [CONSOLE_N_MAIN*INS_ID_W-1:0]   main_ins_act_src_id;
  wire logic [CONSOLE_N_MATRIX-1:0]          mtx_ins_act_en;
  wire logic [CONSOLE_N_MATRIX-1:0]          mtx_ins_act_tap_post;
  wire logic [CONSOLE_N_MATRIX-1:0]          mtx_ins_act_ext_rt;
  wire logic [CONSOLE_N_MATRIX*INS_ID_W-1:0] mtx_ins_act_dst_id;
  wire logic [CONSOLE_N_MATRIX*INS_ID_W-1:0] mtx_ins_act_src_id;

  // ===========================================================================
  // 2. TDM8 RX -> mixer_console_engine -> pdc_delay_and_ping -> Failover -> TX
  // ===========================================================================
  wire logic [M3A_NUM_CHANNELS*24-1:0] rx_frame;
  wire logic                           rx_v;
  wire logic                           rx_r;

  tdm8_i2s_framer #(
      .MODE(1),
      .N_SLOTS(M3A_NUM_CHANNELS),
      .SLOT_BITS(32),
      .AUDIO_BITS(24),
      .FSYNC_DELAY_BCLK(0),
      .CLK_PER_BCLK(M3A_CLK_PER_BCLK)
  ) u_rx_framer (
      .clk(clk),
      .rst_n(rst_n),
      .bclk_out(m3a_rx_bclk_out),
      .fsync_out(m3a_rx_fsync_out),
      .sd_out(),
      .sd_in(m3a_rx_sd_in),
      .frame_tick(m3a_frame_tick),
      .tx_data({(M3A_NUM_CHANNELS*24){1'b0}}),
      .tx_valid(1'b0),
      .tx_ready(),
      .rx_data(rx_frame),
      .rx_valid(rx_v),
      .rx_ready(rx_r),
      .tx_underrun_cnt(),
      .rx_overrun_cnt(m3a_rx_overrun_cnt)
  );

  // Bounds-safe RX-to-console packing & LIVE_CTRL bypass OR
  wire logic [CONSOLE_N_STRIPS*24-1:0] con_x_in, local_in;
  wire logic console_valid, console_ready;
  wire logic [CONSOLE_N_STRIPS-1:0]    eff_bypass_strip_eq;
  wire logic [CONSOLE_N_STRIPS-1:0]    eff_bypass_strip_comp;
  wire logic [CONSOLE_N_STRIPS*5-1:0]  eff_bypass_strip_band;

  generate
    for (genvar c = 0; c < CONSOLE_N_STRIPS; c = c + 1) begin : g_con_in
      if (c < M3A_NUM_CHANNELS) begin : g_rx_map
        assign local_in[c*24 +: 24] = rx_frame[c*24 +: 24];
      end else begin : g_rx_zero
        assign local_in[c*24 +: 24] = 24'd0;
      end

      if ((c < M3A_NUM_CHANNELS) && (c < 8)) begin : g_byp_map
        assign eff_bypass_strip_eq[c]   = spi_eq_mask[0][c] | bypass_strip_eq[c]   | live_ctrl[8 + c];
        assign eff_bypass_strip_comp[c] = spi_comp_mask[0][c] | bypass_strip_comp[c] | live_ctrl[16 + c];
      end else begin : g_byp_ext
        assign eff_bypass_strip_eq[c]   = spi_eq_mask[0][c] | bypass_strip_eq[c];
        assign eff_bypass_strip_comp[c] = spi_comp_mask[0][c] | bypass_strip_comp[c];
      end

      if (c < M3A_NUM_CHANNELS) begin : g_band_map
        assign eff_bypass_strip_band[c*5 +: 5] = bypass_strip_band[c*5 +: 5]
                                               | active_regs[32 + c*5 +: 5];
      end else begin : g_band_ext
        assign eff_bypass_strip_band[c*5 +: 5] = bypass_strip_band[c*5 +: 5];
      end
    end
  endgenerate

  wire logic [CONSOLE_N_MATRIX*24-1:0] mtx_out;
  wire logic                           mtx_valid;
  wire logic                           mtx_ready;
  wire logic                           con_sat_any;

  mixer_console_engine #(
      .N_STRIPS(CONSOLE_N_STRIPS),
      .N_BUSES(CONSOLE_N_BUSES),
      .N_MAIN(CONSOLE_N_MAIN),
      .N_MATRIX(CONSOLE_N_MATRIX),
      .FS_HZ(FS_HZ),
      .COEFF_FRAC(CONSOLE_COEFF_FRAC),
      .SEQ_CYCLES_PER_BAND(CONSOLE_SEQ_BAND),
      .SEQ_CYCLES_PER_MAC(CONSOLE_SEQ_MAC),
      .RAMP_SAMPLES(M3A_RAMP_SAMPLES),
      .INS_ID_W(INS_ID_W),
      .SEND_TAP_ENABLE(PATCH_ENABLE != 0), .STRIP_DELAY_ENABLE(STRIP_DELAY_ENABLE != 0),
      .ALLOW_EXT_SELF_ID(INS_ALLOW_EXT_SELF_ID)
  ) u_console (
      .pre_send(pre_send), .strip_delay(spi_strip_delay),
      .clk(clk),
      .rst(rst),
      .x_in(con_x_in),
      .x_valid(console_valid),
      .x_ready(console_ready),
      .matrix_out(mtx_out),
      .matrix_valid(mtx_valid),
      .matrix_ready(mtx_ready),
      .bus_tap_out(bus_tap_out),
      .bus_tap_valid(bus_tap_valid),
      .main_tap_out(main_tap_out),
      .main_tap_valid(main_tap_valid),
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
      .bypass_strip_eq(eff_bypass_strip_eq),
      .bypass_strip_band(eff_bypass_strip_band),
      .bypass_strip_comp(eff_bypass_strip_comp),
      .bypass_strip_ins(eff_bypass_strip_ins),
      .bypass_bus_eq(bypass_bus_eq | CONSOLE_N_BUSES'(spi_eq_mask[1])),
      .bypass_bus_band(bypass_bus_band),
      .bypass_bus_comp(bypass_bus_comp | CONSOLE_N_BUSES'(spi_comp_mask[1])),
      .bypass_bus_ins(eff_bypass_bus_ins),
      .bypass_main_eq(bypass_main_eq | CONSOLE_N_MAIN'(spi_eq_mask[2])),
      .bypass_main_band(bypass_main_band),
      .bypass_main_comp(bypass_main_comp | CONSOLE_N_MAIN'(spi_comp_mask[2])),
      .bypass_main_ins(eff_bypass_main_ins),
      .bypass_mtx_ins(eff_bypass_mtx_ins),
      .hard_mute(hard_mute),
      .cfg_we(eff_cfg_we),
      .cfg_commit(eff_cfg_commit),
      .cfg_stage(eff_cfg_stage),
      .cfg_block(eff_cfg_block),
      .cfg_chan(eff_cfg_chan),
      .cfg_band(eff_cfg_band),
      .cfg_src(eff_cfg_src),
      .cfg_addr(eff_cfg_addr),
      .cfg_wdata(eff_cfg_wdata),
      .cfg_ftype(eff_cfg_ftype),
      .cfg_det(eff_cfg_det),
      .ins_en(eff_ins_en),
      .ins_tap_post(eff_ins_tap_post),
      .ins_ext_rt(eff_ins_ext_rt),
      .ins_dst_id(eff_ins_dst_id),
      .ins_src_id(eff_ins_src_id),
      .ins_bus_zd_mask(eff_ins_bus_zd_mask),
      .ins_fault_clear(eff_ins_fault_clear),
      .ins_cfg_ready(ins_cfg_ready),
      .ins_commit_ok(ins_commit_ok),
      .ins_fault_latched(ins_fault_latched),
      .ins_fault_reject_pulse(ins_fault_reject_pulse),
      .ins_fault_code(ins_fault_code),
      .ins_fault_chan(ins_fault_chan),
      .ins_reject_count(ins_reject_count),
      .any_fault_latched(any_fault_latched),
      .any_fault_reject_pulse(any_fault_reject_pulse),
      .strip_ins_act_en(strip_ins_act_en),
      .strip_ins_act_tap_post(strip_ins_act_tap_post),
      .strip_ins_act_ext_rt(strip_ins_act_ext_rt),
      .strip_ins_act_dst_id(strip_ins_act_dst_id),
      .strip_ins_act_src_id(strip_ins_act_src_id),
      .bus_ins_act_en(bus_ins_act_en),
      .bus_ins_act_tap_post(bus_ins_act_tap_post),
      .bus_ins_act_ext_rt(bus_ins_act_ext_rt),
      .bus_ins_act_dst_id(bus_ins_act_dst_id),
      .bus_ins_act_src_id(bus_ins_act_src_id),
      .main_ins_act_en(main_ins_act_en),
      .main_ins_act_tap_post(main_ins_act_tap_post),
      .main_ins_act_ext_rt(main_ins_act_ext_rt),
      .main_ins_act_dst_id(main_ins_act_dst_id),
      .main_ins_act_src_id(main_ins_act_src_id),
      .mtx_ins_act_en(mtx_ins_act_en),
      .mtx_ins_act_tap_post(mtx_ins_act_tap_post),
      .mtx_ins_act_ext_rt(mtx_ins_act_ext_rt),
      .mtx_ins_act_dst_id(mtx_ins_act_dst_id),
      .mtx_ins_act_src_id(mtx_ins_act_src_id),
      .xb_sb_sat(xb_sb_sat),
      .xb_bm_sat(xb_bm_sat),
      .xb_mm_sat(xb_mm_sat),
      .strip_gr_meter(strip_gr_meter),
      .bus_gr_meter(bus_gr_meter),
      .main_gr_meter(main_gr_meter),
      .sat_any(con_sat_any),
      .sat_sticky(),
      .sat_clear(1'b0)
  );

  // Handshake bridge around fixed 2-clk pdc_delay_and_ping pipeline
  logic pdc_busy;
  logic out_valid;
  wire logic tx_ready;
  assign mtx_ready = (~pdc_busy) & ((~out_valid) | tx_ready);
  wire logic pdc_sample_en = mtx_valid & mtx_ready;
  assign pdc_sample_tick = pdc_sample_en;

  always_ff @(posedge clk) begin
    if (rst) begin
      pdc_busy  <= 1'b0;
      out_valid <= 1'b0;
    end else begin
      if (pdc_sample_en)      pdc_busy <= 1'b1;
      else if (pdc_out_valid) pdc_busy <= 1'b0;

      if (pdc_out_valid)              out_valid <= 1'b1;
      else if (out_valid && tx_ready) out_valid <= 1'b0;
    end
  end

  // Effective PDC/Ping controls: SPI overrides apply only after written (ECO-006)
  wire logic                                 eff_pdc_bus_en      = spi_pdc_global_valid ? spi_pdc_bus_en : pdc_bus_en;
  wire logic [CONSOLE_N_MATRIX-1:0]          eff_pdc_ch_en       = spi_pdc_global_valid ? spi_pdc_ch_en  : pdc_ch_en;
  wire logic [PDC_DELAY_W-1:0]               eff_pdc_cap         = spi_pdc_global_valid ? spi_pdc_cap[PDC_DELAY_W-1:0] : pdc_cap;
  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] eff_pdc_l_internal;
  wire logic [CONSOLE_N_MATRIX-1:0]          eff_pdc_use_ext;
  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] eff_pdc_ext_ins_lat;
  wire logic [CONSOLE_N_MATRIX*PDC_DELAY_W-1:0] eff_pdc_d_manual;
  wire logic [23:0]                          eff_pdc_ping_thresh = spi_pdc_thresh_valid ? spi_pdc_ping_thresh : pdc_ping_thresh;
  wire logic [CONSOLE_N_MATRIX-1:0]          eff_pdc_ping_start  = pdc_ping_start | spi_pdc_ping_start;
  wire logic [CONSOLE_N_MATRIX-1:0]          eff_pdc_ping_abort  = pdc_ping_abort | spi_pdc_ping_abort;

  generate
    for (genvar pc = 0; pc < CONSOLE_N_MATRIX; pc = pc + 1) begin : g_pdc_mux
      assign eff_pdc_l_internal[pc*PDC_DELAY_W +: PDC_DELAY_W]  = spi_pdc_ch_valid[pc] ? spi_pdc_l_internal[pc*11 +: PDC_DELAY_W]  : pdc_l_internal[pc*PDC_DELAY_W +: PDC_DELAY_W];
      assign eff_pdc_ext_ins_lat[pc*PDC_DELAY_W +: PDC_DELAY_W] = spi_pdc_ch_valid[pc] ? spi_pdc_ext_ins_lat[pc*11 +: PDC_DELAY_W] : pdc_ext_insert_latency[pc*PDC_DELAY_W +: PDC_DELAY_W];
      assign eff_pdc_d_manual[pc*PDC_DELAY_W +: PDC_DELAY_W]    = spi_pdc_ch_valid[pc] ? spi_pdc_d_manual[pc*11 +: PDC_DELAY_W]    : pdc_d_manual[pc*PDC_DELAY_W +: PDC_DELAY_W];
      assign eff_pdc_use_ext[pc]                                = spi_pdc_ch_valid[pc] ? spi_pdc_use_ext[pc]                         : pdc_insert_lat_use_ext[pc];
    end
  endgenerate

  pdc_delay_and_ping #(
      .N_CH(CONSOLE_N_MATRIX),
      .DATA_W(24),
      .MAX_DELAY(PDC_MAX_DELAY),
      .XFADE_SHIFT(PDC_XFADE_SHIFT),
      .PING_TIMEOUT_SAMPLES(PDC_PING_TIMEOUT_SAMPLES),
      .PING_IMPULSE_AMP(PDC_PING_IMPULSE_AMP)
  ) u_pdc_ping (
      .clk(clk),
      .rst(rst),
      .sample_en(pdc_sample_en),
      .audio_in(mtx_out),
      .audio_out(pdc_audio_out),
      .out_valid(pdc_out_valid),
      .in_sat_flag(pdc_in_sat_flag),
      .sat_flag(pdc_sat_flag),
      .pdc_bus_en(eff_pdc_bus_en),
      .pdc_ch_en(eff_pdc_ch_en),
      .pdc_cap(eff_pdc_cap),
      .l_internal(eff_pdc_l_internal),
      .insert_lat_use_ext(eff_pdc_use_ext),
      .ext_insert_latency(eff_pdc_ext_ins_lat),
      .d_manual(eff_pdc_d_manual),
      .group_l_max(pdc_group_l_max),
      .target_delay(pdc_target_delay),
      .active_delay(pdc_active_delay),
      .pdc_clamped(pdc_clamped),
      .xfade_active(pdc_xfade_active),
      .xfade_pos(pdc_xfade_pos),
      .ping_start(eff_pdc_ping_start),
      .ping_abort(eff_pdc_ping_abort),
      .ping_thresh(eff_pdc_ping_thresh),
      .insert_return_in(pdc_insert_return_in),
      .insert_send_out(pdc_insert_send_out),
      .ping_busy(pdc_ping_busy),
      .ping_mute(pdc_ping_mute),
      .ping_done(pdc_ping_done),
      .ping_timeout(pdc_ping_timeout),
      .ping_valid(pdc_ping_valid),
      .ping_latency(pdc_ping_latency)
  );

  // ===========================================================================
  // ECO-006 RO SPI2 Telemetry Mux (bridge space 0x86..0xFF)
  // ===========================================================================
  wire logic [7:0] ins_rd_off = spi_ext_rd_addr - 8'h90;

  always_comb begin
    spi_ext_rd_data = 32'd0;
    if (spi_ext_rd_addr == 8'h86) begin
      spi_ext_rd_data = {8'(CONSOLE_N_MATRIX), 8'(CONSOLE_N_MAIN),
                         8'(CONSOLE_N_BUSES),  8'(CONSOLE_N_STRIPS)};
    end else if (spi_ext_rd_addr == 8'h8E) begin
      spi_ext_rd_data = {16'd0, 8'(M3A_DESC_BASE), 4'd0, PATCH_ENABLE != 0, STRIP_DELAY_ENABLE != 0, 2'b11};
    end else if (spi_ext_rd_addr == 8'h8F && PATCH_ENABLE) begin
      spi_ext_rd_data = {8'(LVDS_N_CH), 8'(PCIE_N_CH), 8'(AES67_N_CH), 8'(M3A_NUM_CHANNELS)};
    end else if (spi_ext_rd_addr == 8'h87) begin
      spi_ext_rd_data = {8'h01, 8'(M3A_NUM_REGS), 16'(PDC_MAX_DELAY)};
    end else if (spi_ext_rd_addr == 8'h88) begin
      spi_ext_rd_data = {4'd0, last_ping_seq, last_fclr_seq, ins_fault_code,
                         sat_any, sat_sticky, con_replay_busy, any_fault_latched,
                         ins_fault_latched, ins_cfg_ready};
    end else if (spi_ext_rd_addr == 8'h89) begin
      spi_ext_rd_data[0  +: CON_CFGW] = ins_fault_chan[0*CON_CFGW +: CON_CFGW];
      spi_ext_rd_data[8  +: CON_CFGW] = ins_fault_chan[1*CON_CFGW +: CON_CFGW];
      spi_ext_rd_data[16 +: CON_CFGW] = ins_fault_chan[2*CON_CFGW +: CON_CFGW];
      spi_ext_rd_data[24 +: CON_CFGW] = ins_fault_chan[3*CON_CFGW +: CON_CFGW];
    end else if (spi_ext_rd_addr == 8'h8A) begin
      spi_ext_rd_data = ins_reject_count[31:0];
    end else if (spi_ext_rd_addr == 8'h8B) begin
      spi_ext_rd_data = ins_reject_count[63:32];
    end else if (spi_ext_rd_addr == 8'h8C) begin
      for (int k = 0; k < CONSOLE_N_STRIPS; k = k + 1)
        if (k < 16) spi_ext_rd_data[k] = eff_bypass_strip_ins[k];
      for (int k = 0; k < CONSOLE_N_BUSES; k = k + 1)
        if (k < 16) spi_ext_rd_data[16 + k] = eff_bypass_bus_ins[k];
    end else if (spi_ext_rd_addr == 8'h8D) begin
      for (int k = 0; k < CONSOLE_N_MAIN; k = k + 1)
        if (k < 16) spi_ext_rd_data[k] = eff_bypass_main_ins[k];
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1)
        if (k < 16) spi_ext_rd_data[16 + k] = eff_bypass_mtx_ins[k];
    end else if ((spi_ext_rd_addr >= 8'h90) && (spi_ext_rd_addr <= 8'hCF)) begin
      // 0x90 + (stage << 4) + chan: INS_ACT_CFG
      case (ins_rd_off[5:4])
        2'd0: for (int k = 0; k < CONSOLE_N_STRIPS; k = k + 1) begin
                if ((k < 16) && (ins_rd_off[3:0] == 4'(k))) begin
                  spi_ext_rd_data[0  +: INS_ID_W] = strip_ins_act_dst_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[8  +: INS_ID_W] = strip_ins_act_src_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[16]             = strip_ins_act_en[k];
                  spi_ext_rd_data[17]             = strip_ins_act_tap_post[k];
                  spi_ext_rd_data[18]             = strip_ins_act_ext_rt[k];
                  spi_ext_rd_data[19]             = eff_bypass_strip_ins[k];
                end
              end
        2'd1: for (int k = 0; k < CONSOLE_N_BUSES; k = k + 1) begin
                if ((k < 16) && (ins_rd_off[3:0] == 4'(k))) begin
                  spi_ext_rd_data[0  +: INS_ID_W] = bus_ins_act_dst_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[8  +: INS_ID_W] = bus_ins_act_src_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[16]             = bus_ins_act_en[k];
                  spi_ext_rd_data[17]             = bus_ins_act_tap_post[k];
                  spi_ext_rd_data[18]             = bus_ins_act_ext_rt[k];
                  spi_ext_rd_data[19]             = eff_bypass_bus_ins[k];
                end
              end
        2'd2: for (int k = 0; k < CONSOLE_N_MAIN; k = k + 1) begin
                if ((k < 16) && (ins_rd_off[3:0] == 4'(k))) begin
                  spi_ext_rd_data[0  +: INS_ID_W] = main_ins_act_dst_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[8  +: INS_ID_W] = main_ins_act_src_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[16]             = main_ins_act_en[k];
                  spi_ext_rd_data[17]             = main_ins_act_tap_post[k];
                  spi_ext_rd_data[18]             = main_ins_act_ext_rt[k];
                  spi_ext_rd_data[19]             = eff_bypass_main_ins[k];
                end
              end
        2'd3: for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
                if ((k < 16) && (ins_rd_off[3:0] == 4'(k))) begin
                  spi_ext_rd_data[0  +: INS_ID_W] = mtx_ins_act_dst_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[8  +: INS_ID_W] = mtx_ins_act_src_id[k*INS_ID_W +: INS_ID_W];
                  spi_ext_rd_data[16]             = mtx_ins_act_en[k];
                  spi_ext_rd_data[17]             = mtx_ins_act_tap_post[k];
                  spi_ext_rd_data[18]             = mtx_ins_act_ext_rt[k];
                  spi_ext_rd_data[19]             = eff_bypass_mtx_ins[k];
                end
              end
        default: ;
      endcase
    end else if (spi_ext_rd_addr == 8'hD0) begin
      spi_ext_rd_data[0  +: PDC_LAT_W]   = pdc_group_l_max;
      spi_ext_rd_data[12]                = eff_pdc_bus_en;
      spi_ext_rd_data[16 +: PDC_DELAY_W] = eff_pdc_cap;
    end else if (spi_ext_rd_addr == 8'hD1) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if (k < 16) begin
          spi_ext_rd_data[k]      = pdc_clamped[k];
          spi_ext_rd_data[16 + k] = pdc_xfade_active[k];
        end
      end
    end else if (spi_ext_rd_addr == 8'hD2) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if (k < 16) begin
          spi_ext_rd_data[k]      = pdc_ping_busy[k];
          spi_ext_rd_data[16 + k] = pdc_ping_mute[k];
        end
      end
    end else if (spi_ext_rd_addr == 8'hD3) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if (k < 16) begin
          spi_ext_rd_data[k]      = pdc_ping_valid[k];
          spi_ext_rd_data[16 + k] = pdc_ping_timeout[k];
        end
      end
    end else if (spi_ext_rd_addr == 8'hD4) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if (k < 16) begin
          spi_ext_rd_data[k]      = eff_pdc_ch_en[k];
          spi_ext_rd_data[16 + k] = eff_pdc_use_ext[k];
        end
      end
    end else if (spi_ext_rd_addr == 8'hD5) begin
      spi_ext_rd_data[23:0] = eff_pdc_ping_thresh;
    end else if ((spi_ext_rd_addr >= 8'hE0) && (spi_ext_rd_addr <= 8'hEF)) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if ((k < 16) && (spi_ext_rd_addr[3:0] == 4'(k))) begin
          spi_ext_rd_data[0  +: PDC_DELAY_W]       = pdc_target_delay[k*PDC_DELAY_W +: PDC_DELAY_W];
          spi_ext_rd_data[11 +: PDC_DELAY_W]       = pdc_active_delay[k*PDC_DELAY_W +: PDC_DELAY_W];
          spi_ext_rd_data[22 +: (PDC_XFADE_SHIFT+1)] = pdc_xfade_pos[k*(PDC_XFADE_SHIFT+1) +: (PDC_XFADE_SHIFT+1)];
          spi_ext_rd_data[28]                      = pdc_clamped[k];
          spi_ext_rd_data[29]                      = pdc_xfade_active[k];
          spi_ext_rd_data[30]                      = pdc_in_sat_flag[k];
          spi_ext_rd_data[31]                      = pdc_sat_flag[k];
        end
      end
    end else if ((spi_ext_rd_addr >= 8'hF0) && (spi_ext_rd_addr <= 8'hFF)) begin
      for (int k = 0; k < CONSOLE_N_MATRIX; k = k + 1) begin
        if ((k < 16) && (spi_ext_rd_addr[3:0] == 4'(k))) begin
          spi_ext_rd_data[0  +: PDC_DELAY_W] = pdc_ping_latency[k*PDC_DELAY_W +: PDC_DELAY_W];
          spi_ext_rd_data[11]                = pdc_ping_valid[k];
          spi_ext_rd_data[12]                = pdc_ping_busy[k];
          spi_ext_rd_data[13]                = pdc_ping_mute[k];
          spi_ext_rd_data[14]                = pdc_ping_timeout[k];
          spi_ext_rd_data[15]                = eff_pdc_use_ext[k];
          spi_ext_rd_data[16 +: PDC_DELAY_W] = eff_pdc_d_manual[k*PDC_DELAY_W +: PDC_DELAY_W];
        end
      end
    end
  end

  // Combined console + PDC saturation telemetry
  assign sat_any = con_sat_any | (pdc_out_valid & (|pdc_sat_flag)) | (|pdc_in_sat_flag);
  always_ff @(posedge clk) begin
    if (rst)            sat_sticky <= 1'b0;
    else if (sat_clear) sat_sticky <= 1'b0;
    else if (sat_any)   sat_sticky <= 1'b1;
  end

  // Unit B primary / local console+PDC backup failover crossfader bank
  wire logic [M3A_NUM_CHANNELS*24-1:0] xf_bak_frame;
  wire logic [M3A_NUM_CHANNELS*24-1:0] xf_frame;
  // Capture the whole selected frame together. An occupied input register
  // holds samples and selectors stable through downstream backpressure.
  localparam int PATCH_SOURCES = M3A_NUM_CHANNELS + AES67_N_CH + PCIE_N_CH + LVDS_N_CH;
  logic [24*CONSOLE_N_STRIPS-1:0] selected_frame;
  logic selected_valid;
  assign rx_r = PATCH_ENABLE ? (!selected_valid || console_ready) : console_ready;
  assign con_x_in = PATCH_ENABLE ? selected_frame : local_in;
  assign console_valid = PATCH_ENABLE ? selected_valid : rx_v;
  wire patch_take = PATCH_ENABLE && rx_v && rx_r;
  wire patch_send = PATCH_ENABLE && out_valid && tx_ready;
  wire [24*AES67_N_CH-1:0] aes_samples, aes_send;
  wire aes_valid, aes_ready;
  assign aes67_tx_audio_ready = PATCH_ENABLE ? 1'b0 : aes_ready;
  audio_patch_port #(.N(AES67_N_CH), .SOURCES(M3A_NUM_CHANNELS)) u_patch_aes (
      .clk(clk), .rst(rst), .take(patch_take), .rx_valid(PATCH_ENABLE && aes67_rx_audio_valid),
      .rx_data(aes67_rx_audio_data), .samples(aes_samples), .mix(xf_frame),
      .select_out(active_aes), .send(patch_send), .tx_ready(aes_ready),
      .tx_valid(aes_valid), .tx_data(aes_send),
      .rx_overrun(patch_rx_overrun[0]), .tx_overrun(patch_tx_overrun[0])
  );
  wire [24*PCIE_N_CH-1:0] pcie_samples, pcie_send;
  wire pcie_valid, pcie_ready;
  assign pcie_x_ready = PATCH_ENABLE ? 1'b0 : pcie_ready;
  audio_patch_port #(.N(PCIE_N_CH), .SOURCES(M3A_NUM_CHANNELS)) u_patch_pcie (
      .clk(clk), .rst(rst), .take(patch_take), .rx_valid(PATCH_ENABLE && pcie_y_valid),
      .rx_data(pcie_y_out), .samples(pcie_samples), .mix(xf_frame),
      .select_out(active_pcie), .send(patch_send), .tx_ready(pcie_ready),
      .tx_valid(pcie_valid), .tx_data(pcie_send),
      .rx_overrun(patch_rx_overrun[1]), .tx_overrun(patch_tx_overrun[1])
  );
  wire [24*LVDS_N_CH-1:0] lvds_samples, lvds_send;
  wire lvds_valid, lvds_ready;
  assign lvds_tx_ready = PATCH_ENABLE ? 1'b0 : lvds_ready;
  audio_patch_port #(.N(LVDS_N_CH), .SOURCES(M3A_NUM_CHANNELS)) u_patch_lvds (
      .clk(clk), .rst(rst), .take(patch_take), .rx_valid(PATCH_ENABLE && lvds_rx_valid),
      .rx_data(lvds_rx_data), .samples(lvds_samples), .mix(xf_frame),
      .select_out(active_lvds), .send(patch_send), .tx_ready(lvds_ready),
      .tx_valid(lvds_valid), .tx_data(lvds_send),
      .rx_overrun(patch_rx_overrun[2]), .tx_overrun(patch_tx_overrun[2])
  );

  wire [24*PATCH_SOURCES-1:0] patch_sources = {lvds_samples, pcie_samples, aes_samples, rx_frame};
  always_ff @(posedge clk) begin
    if (rst) begin
      selected_valid <= 0;
      selected_frame <= '0;
    end else if (PATCH_ENABLE && rx_r) begin
      selected_valid <= rx_v;
      if (rx_v) begin
        for (int i = 0; i < CONSOLE_N_STRIPS; i++) begin
          selected_frame[24*i +: 24] <= (active_strip[8*i +: 8] < PATCH_SOURCES)
              ? patch_sources[24*active_strip[8*i +: 8] +: 24] : 24'd0;
        end
      end
    end
  end
  wire logic [M3A_NUM_CHANNELS-1:0]    xf_active;
  wire logic [M3A_NUM_CHANNELS-1:0]    xf_fault;
  wire logic [M3A_XFADE_SHIFT:0]       xf_pos_bus [0:M3A_NUM_CHANNELS-1];

  generate
    for (genvar c = 0; c < M3A_NUM_CHANNELS; c = c + 1) begin : g_xfade
      if (PATCH_ENABLE) begin : g_patch_local
        wire [7:0] sel = active_local[8*c +: 8];
        assign xf_bak_frame[c*24 +: 24] = (sel < CONSOLE_N_MATRIX)
            ? pdc_audio_out[sel*24 +: 24] : 24'd0;
      end else if (c < CONSOLE_N_MATRIX) begin : g_bak_map
        assign xf_bak_frame[c*24 +: 24] = pdc_audio_out[c*24 +: 24];
      end else begin : g_bak_zero
        assign xf_bak_frame[c*24 +: 24] = 24'd0;
      end

      logic signed [23:0] xf_y_c;
      unit_failover_crossfader #(
          .DATA_W(24),
          .XFADE_SHIFT(M3A_XFADE_SHIFT),
          .HB_TIMEOUT_CYCLES(M3A_HB_TIMEOUT_CYCLES),
          .RECOVER_HOLD_SAMPLES(M3A_RECOVER_HOLD_SAMPLES)
      ) u_xf (
          .clk(clk),
          .rst(rst),
          .sample_en(pdc_out_valid),
          .pri_in($signed(unit_b_in[c*24 +: 24])),
          .bak_in($signed(xf_bak_frame[c*24 +: 24])),
          .pri_hb(unit_b_ok),
          .force_backup(force_backup),
          .auto_recover(auto_recover),
          .clear_fault(clear_fault),
          .audio_out(xf_y_c),
          .active_is_backup(xf_active[c]),
          .fault_latched(xf_fault[c]),
          .xfade_pos(xf_pos_bus[c])
      );
      assign xf_frame[c*24 +: 24] = xf_y_c;
    end
  endgenerate

  assign active_is_backup = xf_active[0];
  assign fault_latched    = xf_fault[0];
  assign xfade_pos        = xf_pos_bus[0];

  tdm8_i2s_framer #(
      .MODE(1),
      .N_SLOTS(M3A_NUM_CHANNELS),
      .SLOT_BITS(32),
      .AUDIO_BITS(24),
      .FSYNC_DELAY_BCLK(0),
      .CLK_PER_BCLK(M3A_CLK_PER_BCLK)
  ) u_tx_framer (
      .clk(clk),
      .rst_n(rst_n),
      .bclk_out(m3a_tx_bclk_out),
      .fsync_out(m3a_tx_fsync_out),
      .sd_out(m3a_tx_sd_out),
      .sd_in(1'b0),
      .frame_tick(),
      .tx_data(xf_frame),
      .tx_valid(out_valid),
      .tx_ready(tx_ready),
      .rx_data(),
      .rx_valid(),
      .rx_ready(1'b1),
      .tx_underrun_cnt(m3a_tx_underrun_cnt),
      .rx_overrun_cnt()
  );

  // ===========================================================================
  // 3. AES67 RTP/L24 Engine + Switch Port 2 Encap/Decap & CPU/PTP Mux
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
      .tx_audio_valid(PATCH_ENABLE ? aes_valid : aes67_tx_audio_valid),
      .tx_audio_ready(aes_ready),
      .tx_audio_data(PATCH_ENABLE ? aes_send : aes67_tx_audio_data),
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

  logic       p2_sw_tx_tready;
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
  // 4. 3-Port Ethernet Switch + 6x PTPv2 HW Timestampers + Offset Estimator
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
  // 5. PTPv2 -> 24.576 MHz VCXO 16-bit DAC PI Servo (active-low rst_n)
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
  // 6. PCIe Gen2 x1 VST3 Insert Wrapper <-> XDMA BAR0 v1.0 Shim (GAP-11)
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
      .x_in(PATCH_ENABLE ? pcie_send : pcie_x_in),
      .x_valid(PATCH_ENABLE ? pcie_valid : pcie_x_valid),
      .x_ready(pcie_ready),
      .y_out(pcie_y_out),
      .sat_flag(pcie_sat_flag),
      .y_valid(pcie_y_valid),
      .y_ready(PATCH_ENABLE ? 1'b1 : pcie_y_ready),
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
  // 7. Open LVDS-EXP v1.0 Expansion Link (GAP-19, Banks 34 / 16)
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
      .tx_data(PATCH_ENABLE ? lvds_send : lvds_tx_data),
      .tx_valid(PATCH_ENABLE ? lvds_valid : lvds_tx_valid),
      .tx_ready(lvds_ready),
      .rx_data(lvds_rx_data),
      .rx_valid(lvds_rx_valid),
      .rx_ready(PATCH_ENABLE ? 1'b1 : lvds_rx_ready),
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
