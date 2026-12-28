/*
 * mixer_surface_bridge.h - ECO-005 / GAP-20 External Control Surface <->
 *                          dsp_ctrl_graph <-> mixer_ctrl_app (SPI2/UDP) Bridge.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 *
 * Composes:
 *   - dsp_ctrl_graph  : canonical strip chains, crossbar DAG + cycle rejection,
 *                       PDC, stereo linking, scene snapshots, SURF v1 framing
 *   - dsp_fpga_lower  : bit-exact m3a_system_top.sv LO/HI descriptor lowering
 *   - mixer_ctrl_app  : SPI2 shadow staging + CRC-8 retry/commit FSM, UDP 0xDFAC,
 *                       AES67 SAP/SDP, and AFE safety interlocks
 */
#ifndef MIXER_SURFACE_BRIDGE_H
#define MIXER_SURFACE_BRIDGE_H

#include "dsp_ctrl_graph.h"
#include "dsp_fpga_lower.h"
#include "mixer_ctrl_app.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ASSUMPTION: SURF v1 control surface UDP port 57261 (adjacent to 0xDFAC=57260). */
#define MSB_DEFAULT_SURF_UDP_PORT  57261u
#define MSB_MAX_SCENES             4u


/* Console node IDs extend the original 0..63 strip/bus namespace. */
#define MSB_MAIN_BASE DCG_MAX_NODES
#define MSB_MATRIX_BASE (MSB_MAIN_BASE + 2u)

/* Metadata exposes one main processing instance. */
typedef struct {
    int32_t eq[5][4]; /* type, frequency, gain, Q */
    int32_t comp[8];  /* 0x0301..0x0308 */
} msb_channel_t;

typedef struct {
    msb_channel_t strip[DCG_MAX_STRIPS], bus[DCG_MAX_BUSES], main;
    uint16_t patch[6][32]; /* 255 mute, 256 use board map */
    uint32_t bypass[4][3];
    uint32_t bus_main[DCG_MAX_BUSES][2], main_matrix[2][8];
} msb_dsp_t;

typedef struct {
    mixer_ctrl_app_t *app;
    dcg_ctx_t         graph;
    dcg_ctx_t         candidate; /* Keep scene validation off the ISR stack. */
    uint32_t          queued_routes[DCG_MAX_STRIPS][DCG_MAX_BUSES];
    uint8_t           ports[4]; /* local, AES67, PCIe, LVDS */
    uint8_t           mains, matrices, desc_base, mask_features;
    dfl_target_t      target;
    uint8_t           previous_pairs;
    uint8_t           ping_armed; /* one explicit soundcheck action, never saved */
    uint32_t          fs_hz;
    msb_dsp_t         dsp, scene_dsp[MSB_MAX_SCENES];
    dcg_scene_t       scenes[MSB_MAX_SCENES];
    uint8_t           scene_valid[MSB_MAX_SCENES];
    uint16_t          surf_udp_port;
    uint32_t          stat_surf_rx_ok;
    uint32_t          stat_surf_rx_err;
    uint32_t          stat_spi_lower_flushes;
} mixer_surface_bridge_t;

dcg_status_t msb_init(mixer_surface_bridge_t *msb,
                      mixer_ctrl_app_t *app,
                      const dcg_caps_t *caps,
                      uint16_t surf_udp_port);

/* Local soundcheck control. A successful start consumes the arm. */
void msb_arm_ping(mixer_surface_bridge_t *msb, uint8_t enabled);

/* Probe the connected console before accepting control traffic. */
dcg_status_t msb_probe_console(mixer_surface_bridge_t *msb, mixer_ctrl_app_t *app,
                               uint16_t port, uint32_t fs_hz);

/* Select console coefficient lowering at initialization, before storing scenes. */
dcg_status_t msb_init_console(mixer_surface_bridge_t *msb, mixer_ctrl_app_t *app,
                              const dcg_caps_t *caps, uint16_t port, uint32_t fs_hz,
                              uint8_t mains, uint8_t matrices);

/* Save current graph state into scene slot (0..MSB_MAX_SCENES-1). */
dcg_status_t msb_scene_store(mixer_surface_bridge_t *msb, uint16_t slot);

/* Lower active graph routes into m3a_system_top descriptors and stage them
 * into mixer_ctrl_app's SPI2 shadow bank + request an atomic commit. */
dcg_status_t msb_flush_routes_to_spi(mixer_surface_bridge_t *msb);

/* Unified UDP RX entry point:
 *   - dst_port == surf_udp_port -> handles SURF v1 frames (HELLO, STRIP_CHAIN_SET,
 *     ROUTE_SET, SCENE_RECALL), lowers route updates to SPI2, and replies over UDP.
 *     A route/recall ACK confirms queue admission only. A busy or full bank
 *     returns a BOUNDS NACK with the previous epoch. Reply transport failure
 *     returns ERR_PROTO locally and cannot undo a queued transaction.
 *   - other ports -> forwards to mixer_ctrl_rx_udp() (0xDFAC, SAP/SDP). */
dcg_status_t msb_rx_udp(mixer_surface_bridge_t *msb,
                        uint32_t src_ip,
                        uint16_t dst_port,
                        const uint8_t *data,
                        size_t len);

/* Helper to encode a SURF v1 SCENE_RECALL frame (payload: slot u16, flags u16). */
dcg_status_t msb_surf_encode_scene_recall(uint32_t seq, uint16_t epoch,
                                          uint16_t scene_slot, uint16_t flags,
                                          uint8_t *out, size_t out_cap,
                                          size_t *out_len);

#ifdef __cplusplus
}
#endif
#endif /* MIXER_SURFACE_BRIDGE_H */
