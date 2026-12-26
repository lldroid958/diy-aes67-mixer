/*
 * mixer_surface_bridge.c - ECO-005 / GAP-20 External Control Surface <->
 *                          dsp_ctrl_graph <-> mixer_ctrl_app (SPI2/UDP) Bridge.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 */
#include "mixer_surface_bridge.h"

#include <string.h>

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFu);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFu);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

dcg_status_t msb_init(mixer_surface_bridge_t *msb,
                      mixer_ctrl_app_t *app,
                      const dcg_caps_t *caps,
                      uint16_t surf_udp_port)
{
    dcg_status_t st;
    if (msb == NULL || app == NULL || caps == NULL) {
        return DCG_ERR_NULL;
    }
    memset(msb, 0, sizeof(*msb));
    msb->app = app;
    msb->surf_udp_port = (surf_udp_port != 0u) ? surf_udp_port : MSB_DEFAULT_SURF_UDP_PORT;
    st = dcg_init(&msb->graph, caps);
    return st;
}

dcg_status_t msb_scene_store(mixer_surface_bridge_t *msb, uint16_t slot)
{
    dcg_status_t st;
    if (msb == NULL) {
        return DCG_ERR_NULL;
    }
    if (slot >= MSB_MAX_SCENES) {
        return DCG_ERR_ARG;
    }
    st = dcg_scene_save(&msb->graph, &msb->scenes[slot]);
    if (st == DCG_OK) {
        msb->scene_valid[slot] = 1u;
    }
    return st;
}

dcg_status_t msb_flush_routes_to_spi(mixer_surface_bridge_t *msb)
{
    dfl_batch_t batch;
    dfl_status_t dst;
    uint8_t max_ch, i;
    uint32_t pair[2];

    if (msb == NULL || msb->app == NULL) {
        return DCG_ERR_NULL;
    }
    max_ch = msb->graph.caps.strip_count;
    if (max_ch > msb->graph.caps.bus_count) {
        max_ch = msb->graph.caps.bus_count;
    }
    if (max_ch > MSB_PILOT_MAX_CH) {
        max_ch = MSB_PILOT_MAX_CH;
    }

    dfl_batch_reset(&batch);
    dst = dfl_lower_graph_routes(&msb->graph, &batch, max_ch);
    if (dst != DFL_OK) {
        return DCG_ERR_BOUNDS;
    }
    if (batch.count == 0u) {
        return DCG_OK;
    }
    /* Stage each 64-bit descriptor pair into app's SPI2 shadow bank. */
    for (i = 0u; i < batch.count; i++) {
        uint8_t even_addr = (uint8_t)(DFL_M3A_DESC_BASE + 2u * i);
        if ((uint32_t)even_addr + 2u > FPGA_SPI_REG_NUM_REGS) {
            return DCG_ERR_BOUNDS;
        }
        pair[0] = batch.desc[i].lo;
        pair[1] = batch.desc[i].hi;
        if (mixer_ctrl_spi_stage_pair(msb->app, even_addr, pair) != MCA_OK) {
            return DCG_ERR_BOUNDS;
        }
    }
    if (mixer_ctrl_spi_set_epoch(msb->app, msb->graph.scene_epoch) != MCA_OK) {
        return DCG_ERR_BOUNDS;
    }
    if (mixer_ctrl_spi_request_commit(msb->app) != MCA_OK) {
        return DCG_ERR_BOUNDS;
    }
    msb->stat_spi_lower_flushes++;
    return DCG_OK;
}

dcg_status_t msb_surf_encode_scene_recall(uint32_t seq, uint16_t epoch,
                                          uint16_t scene_slot, uint16_t flags,
                                          uint8_t *out, size_t out_cap,
                                          size_t *out_len)
{
    uint16_t crc;
    size_t total = DCG_SURF_HDR_BYTES + 4u + DCG_SURF_CRC_BYTES;
    if (out == NULL || out_len == NULL) {
        return DCG_ERR_NULL;
    }
    if (out_cap < total) {
        return DCG_ERR_BOUNDS;
    }
    put_be16(&out[0], DCG_SURF_MAGIC);
    out[2] = DCG_SURF_VERSION;
    out[3] = (uint8_t)DCG_SURF_SCENE_RECALL;
    put_be32(&out[4], seq);
    put_be16(&out[8], epoch);
    put_be16(&out[10], 4u);
    put_be16(&out[12], scene_slot);
    put_be16(&out[14], flags);
    crc = dcg_crc16_ccitt(out, DCG_SURF_HDR_BYTES + 4u);
    put_be16(&out[16], crc);
    *out_len = total;
    return DCG_OK;
}

dcg_status_t msb_rx_udp(mixer_surface_bridge_t *msb,
                        uint32_t src_ip,
                        uint16_t dst_port,
                        const uint8_t *data,
                        size_t len)
{
    dcg_surf_hdr_t hdr;
    dcg_status_t st;
    uint8_t reply[DCG_SURF_MAX_FRAME];
    size_t reply_len = 0u;

    if (msb == NULL || msb->app == NULL || data == NULL) {
        return DCG_ERR_NULL;
    }
    if (dst_port != msb->surf_udp_port) {
        (void)mixer_ctrl_rx_udp(msb->app, src_ip, dst_port, data, len);
        return DCG_OK;
    }

    st = dcg_surf_decode_header(data, len, &hdr);
    if (st != DCG_OK) {
        msb->stat_surf_rx_err++;
        return st;
    }

    if (hdr.msg_type == DCG_SURF_SCENE_RECALL) {
        dcg_status_t rst;
        if (hdr.payload_len != 4u) {
            rst = DCG_ERR_PROTO;
        } else {
            uint16_t slot = get_be16(&data[DCG_SURF_HDR_BYTES]);
            if (slot >= MSB_MAX_SCENES || !msb->scene_valid[slot]) {
                rst = DCG_ERR_ARG;
            } else {
                rst = dcg_scene_recall(&msb->graph, &msb->scenes[slot]);
                if (rst == DCG_OK) {
                    (void)msb_flush_routes_to_spi(msb);
                }
            }
        }
        st = dcg_surf_encode_ack(hdr.seq, hdr.seq, rst,
                                 msb->graph.scene_epoch,
                                 reply, sizeof(reply), &reply_len);
    } else {
        uint16_t epoch_before = msb->graph.scene_epoch;
        st = dcg_surf_handle_frame(&msb->graph, data, len,
                                   reply, sizeof(reply), &reply_len);
        if (st == DCG_OK &&
            hdr.msg_type == DCG_SURF_ROUTE_SET &&
            msb->graph.scene_epoch != epoch_before) {
            (void)msb_flush_routes_to_spi(msb);
        }
    }

    if (st != DCG_OK) {
        msb->stat_surf_rx_err++;
        return st;
    }
    msb->stat_surf_rx_ok++;

    if (reply_len > 0u && msb->app->transport.udp_send != NULL) {
        (void)msb->app->transport.udp_send(msb->app->transport.user,
                                           src_ip, dst_port,
                                           0u, reply, reply_len);
    }
    return DCG_OK;
}
