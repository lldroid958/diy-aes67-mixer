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


typedef struct {
    mixer_ctrl_app_t *app;
    dcg_ctx_t         graph;
    dcg_ctx_t         candidate; /* Keep scene validation off the ISR stack. */
    uint32_t          active_routes[DCG_MAX_STRIPS];
    uint8_t           previous_pairs;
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
