/*
 * test_mixer_ctrl_app.c - Host C99 integration test suite for mixer_ctrl_app.
 *
 * Build & run:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/ctrl_surface_map.c \
 *     firmware/ch32h417/stack_dfac.c firmware/ch32h417/ctrl_dfac_bridge.c \
 *     firmware/ch32h417/aes67_sdp_sap.c firmware/ch32h417/mixer_ctrl_app.c \
 *     firmware/ch32h417/test_mixer_ctrl_app.c \
 *     -o build/test_mixer_ctrl_app -lm
 *   ./build/test_mixer_ctrl_app
 */
#include "mixer_ctrl_app.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_MIXER_CTRL_APP: FAIL %s:%d: %s\n", __FILE__,        \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

/* ------------------------------------------------------------------ */
/* Deterministic fake SPI2 slave + UDP bus + HAL + monotonic clock     */
/* ------------------------------------------------------------------ */
#define MAX_UDP_LOG 64u
#define MAX_SPI_LOG 64u
#define MAX_HAL_LOG 64u

typedef struct {
    uint32_t dst_ip;
    uint16_t dst_port;
    uint8_t  dst_unit;
    uint8_t  data[AES67_SAP_MAX_PACKET];
    size_t   len;
} udp_pkt_t;

typedef struct {
    uint8_t cmd;
    uint8_t addr;
    uint8_t nwords;
    uint8_t commit;
    uint32_t words[FPGA_SPI_MAX_WORDS];
    size_t  len;
} spi_write_log_t;

typedef struct {
    uint8_t  kind;  /* 0=relay, 1=gain, 2=mute */
    uint8_t  ch;
    uint8_t  k_line;
    uint8_t  k_48v;
    uint8_t  k_xfmr_sel;
    uint8_t  muted;
    int16_t  gain_db_x10;
    uint32_t t_ms;
} hal_op_t;

typedef struct {
    uint32_t now_ms;
    uint32_t now_calls;

    /* SPI2 slave model */
    uint32_t spi_calls;
    uint32_t regbank[FPGA_SPI_REG_NUM_REGS_64];
    uint32_t reg_epoch;
    uint32_t reg_status;
    unsigned busy_reads_left;
    unsigned corrupt_read_crc_left;
    unsigned slave_err_marker_left;
    unsigned reject_next_write_crc;
    unsigned force_write_xfer_fail;
    unsigned reject_all_write_crc;
    unsigned commit_strobes;
    spi_write_log_t spi_writes[MAX_SPI_LOG];
    unsigned spi_write_count;

    /* UDP bus model */
    uint32_t udp_calls;
    int      fail_next_udp;
    udp_pkt_t udp_log[MAX_UDP_LOG];
    unsigned udp_count;

    /* Local HAL model */
    uint32_t relay_calls;
    uint32_t gain_calls;
    uint32_t mute_calls;
    int      fail_next_relay;
    uint8_t  hw_k_line[MCA_LOCAL_CH_COUNT];
    uint8_t  hw_k_48v[MCA_LOCAL_CH_COUNT];
    uint8_t  hw_k_xfmr[MCA_LOCAL_CH_COUNT];
    uint8_t  hw_muted[MCA_LOCAL_CH_COUNT];
    int16_t  hw_gain_x10[MCA_LOCAL_CH_COUNT];
    hal_op_t hal_log[MAX_HAL_LOG];
    unsigned hal_count;

    /* App event counters */
    uint32_t evt_calls;
    unsigned evt_spi_commit;
    unsigned evt_spi_retry;
    unsigned evt_spi_fault;
    unsigned evt_afe_state;
    unsigned evt_afe_error_safe;
    unsigned evt_dfac;
    unsigned evt_sap_added;
    unsigned evt_sap_refreshed;
    unsigned evt_sap_deleted;
    unsigned evt_sap_expired;
    unsigned evt_sap_tx_err;
    unsigned dfac_param_evts;
    uint16_t last_param_id;
    uint32_t last_param_val;
    unsigned dfac_scene_applied;
} fake_node_t;

static uint32_t get_u32_be(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void put_u32_be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static struct {
    uint32_t spi_xfer;
    uint32_t udp_send;
    uint32_t now_ms;
    uint32_t relay_write;
    uint32_t gain_write;
    uint32_t mute;
    uint32_t on_event;
} g_cb;

static uint32_t fake_now(void *user)
{
    fake_node_t *n = (fake_node_t *)user;
    n->now_calls++;
    g_cb.now_ms++;
    return n->now_ms;
}

static int fake_udp_send(void *user, uint32_t dst_ip, uint16_t dst_port,
                         uint8_t dst_unit, const uint8_t *data, size_t len)
{
    fake_node_t *n = (fake_node_t *)user;
    n->udp_calls++;
    g_cb.udp_send++;
    if (n->fail_next_udp) {
        n->fail_next_udp = 0;
        return -1;
    }
    if (n->udp_count < MAX_UDP_LOG && len <= AES67_SAP_MAX_PACKET) {
        udp_pkt_t *p = &n->udp_log[n->udp_count++];
        p->dst_ip = dst_ip;
        p->dst_port = dst_port;
        p->dst_unit = dst_unit;
        memcpy(p->data, data, len);
        p->len = len;
    }
    return 0;
}

static int fake_spi_xfer(void *user, const uint8_t *tx, uint8_t *rx, size_t len)
{
    fake_node_t *n = (fake_node_t *)user;
    uint8_t cmd, addr, byte_len, nwords, calc_crc;

    n->spi_calls++;
    g_cb.spi_xfer++;
    CHECK(tx != NULL && len >= 4u);
    cmd = tx[0];
    addr = tx[1];
    byte_len = tx[2];
    nwords = (uint8_t)(byte_len / 4u);

    if ((cmd & FPGA_SPI_CMD_READ) != 0u) {
        uint32_t val = 0u;
        CHECK(rx != NULL);
        CHECK(len == fpga_spi_read_total(nwords));
        CHECK(fpga_spi_crc8(tx, 3u) == tx[3]);
        memset(rx, 0, len);

        if (n->slave_err_marker_left > 0u) {
            n->slave_err_marker_left--;
            memset(rx + 4u, 0xFF, len - 4u);
            return 0;
        }
        if (addr == FPGA_SPI_REG_STATUS && nwords == 1u) {
            val = n->reg_status;
            if (n->busy_reads_left > 0u) {
                n->busy_reads_left--;
                val |= FPGA_SPI_ST_BUSY;
            }
        } else if (addr == FPGA_SPI_REG_EPOCH && nwords == 1u) {
            val = n->reg_epoch;
        } else if (addr < FPGA_SPI_REG_NUM_REGS_64 && nwords == 1u) {
            val = n->regbank[addr];
        }
        put_u32_be(rx + 4u, val);
        rx[len - 1u] = fpga_spi_crc8(rx + 4u, 4u);
        if (n->corrupt_read_crc_left > 0u) {
            n->corrupt_read_crc_left--;
            rx[len - 1u] ^= 0x5Au;
        }
        return 0;
    }

    /* WRITE frame */
    if (n->force_write_xfer_fail) {
        n->force_write_xfer_fail = 0;
        return -1;
    }
    CHECK(len == (size_t)(4u + byte_len));
    calc_crc = fpga_spi_crc8(tx, len - 1u);
    CHECK(calc_crc == tx[len - 1u]);

    if (n->spi_write_count < MAX_SPI_LOG) {
        spi_write_log_t *w = &n->spi_writes[n->spi_write_count++];
        unsigned i;
        w->cmd = cmd;
        w->addr = addr;
        w->nwords = nwords;
        w->commit = (uint8_t)(((cmd & FPGA_SPI_CMD_COMMIT) != 0u) ? 1u : 0u);
        w->len = len;
        for (i = 0u; i < nwords && i < FPGA_SPI_MAX_WORDS; i++) {
            w->words[i] = get_u32_be(tx + 3u + 4u * i);
        }
    }

    if (addr == FPGA_SPI_REG_STATUS && nwords == 1u) {
        uint32_t w1c = get_u32_be(tx + 3u);
        n->reg_status &= ~w1c;
        return 0;
    }
    if (n->reject_all_write_crc || n->reject_next_write_crc > 0u) {
        if (n->reject_next_write_crc > 0u) {
            n->reject_next_write_crc--;
        }
        n->reg_status |= FPGA_SPI_ST_CRC_ERR;
        return 0;
    }
    if (addr == FPGA_SPI_REG_EPOCH && nwords == 1u) {
        n->reg_epoch = get_u32_be(tx + 3u);
    } else if (addr == FPGA_SPI_REG_COMMIT && nwords == 1u) {
        n->commit_strobes++;
        n->reg_status |= FPGA_SPI_ST_COMMIT_DONE;
    } else if (addr < FPGA_SPI_REG_NUM_REGS_64 &&
               (unsigned)addr + (unsigned)nwords <= FPGA_SPI_REG_NUM_REGS_64) {
        unsigned i;
        for (i = 0u; i < nwords; i++) {
            n->regbank[addr + i] = get_u32_be(tx + 3u + 4u * i);
        }
        if ((cmd & FPGA_SPI_CMD_COMMIT) != 0u) {
            n->commit_strobes++;
            n->reg_status |= FPGA_SPI_ST_COMMIT_DONE;
        }
    }
    return 0;
}

static int fake_relay_write(void *user, uint8_t ch, uint8_t k_line,
                            uint8_t k_48v, uint8_t k_xfmr_sel)
{
    fake_node_t *n = (fake_node_t *)user;
    n->relay_calls++;
    g_cb.relay_write++;
    /* Independent hardware interlock backstop check. */
    CHECK(!(k_line != 0u && k_48v != 0u));
    if (n->fail_next_relay) {
        n->fail_next_relay = 0;
        return -1;
    }
    if (ch < MCA_LOCAL_CH_COUNT) {
        n->hw_k_line[ch] = k_line;
        n->hw_k_48v[ch] = k_48v;
        n->hw_k_xfmr[ch] = k_xfmr_sel;
    }
    if (n->hal_count < MAX_HAL_LOG) {
        hal_op_t *op = &n->hal_log[n->hal_count++];
        op->kind = 0u;
        op->ch = ch;
        op->k_line = k_line;
        op->k_48v = k_48v;
        op->k_xfmr_sel = k_xfmr_sel;
        op->t_ms = n->now_ms;
    }
    return 0;
}

static int fake_gain_write(void *user, uint8_t ch, int16_t gain_db_x10)
{
    fake_node_t *n = (fake_node_t *)user;
    n->gain_calls++;
    g_cb.gain_write++;
    if (ch < MCA_LOCAL_CH_COUNT) {
        n->hw_gain_x10[ch] = gain_db_x10;
    }
    if (n->hal_count < MAX_HAL_LOG) {
        hal_op_t *op = &n->hal_log[n->hal_count++];
        op->kind = 1u;
        op->ch = ch;
        op->gain_db_x10 = gain_db_x10;
        op->t_ms = n->now_ms;
    }
    return 0;
}

static int fake_mute(void *user, uint8_t ch, uint8_t muted)
{
    fake_node_t *n = (fake_node_t *)user;
    n->mute_calls++;
    g_cb.mute++;
    if (ch < MCA_LOCAL_CH_COUNT) {
        n->hw_muted[ch] = muted;
    }
    if (n->hal_count < MAX_HAL_LOG) {
        hal_op_t *op = &n->hal_log[n->hal_count++];
        op->kind = 2u;
        op->ch = ch;
        op->muted = muted;
        op->t_ms = n->now_ms;
    }
    return 0;
}

static void fake_on_event(void *user, const mixer_ctrl_event_t *evt)
{
    fake_node_t *n = (fake_node_t *)user;
    n->evt_calls++;
    g_cb.on_event++;
    switch (evt->type) {
    case MCA_EVT_SPI_COMMIT:     n->evt_spi_commit++; break;
    case MCA_EVT_SPI_RETRY:      n->evt_spi_retry++; break;
    case MCA_EVT_SPI_FAULT:      n->evt_spi_fault++; break;
    case MCA_EVT_AFE_STATE:      n->evt_afe_state++; break;
    case MCA_EVT_AFE_ERROR_SAFE: n->evt_afe_error_safe++; break;
    case MCA_EVT_DFAC_EVENT:
        n->evt_dfac++;
        if (evt->value == (uint32_t)DFAC_EVT_SCENE_APPLIED) {
            n->dfac_scene_applied++;
        }
        break;
    case MCA_EVT_SAP_ADDED:      n->evt_sap_added++; break;
    case MCA_EVT_SAP_REFRESHED:  n->evt_sap_refreshed++; break;
    case MCA_EVT_SAP_DELETED:    n->evt_sap_deleted++; break;
    case MCA_EVT_SAP_EXPIRED:    n->evt_sap_expired++; break;
    case MCA_EVT_SAP_TX_ERR:     n->evt_sap_tx_err++; break;
    default: break;
    }
}

static void init_node(mixer_ctrl_app_t *app, fake_node_t *node, uint8_t unit_id,
                      uint16_t spi_coalesce_ms, uint8_t spi_max_retries)
{
    mixer_ctrl_config_t cfg;
    mixer_ctrl_transport_t tr;

    memset(node, 0, sizeof(*node));
    mixer_ctrl_config_default(&cfg, unit_id);
    cfg.boot_id = 100u + (uint32_t)unit_id;
    cfg.ptp_locked = 1u;
    cfg.peer_ip[0] = 0xC0A8010Au; /* 192.168.1.10 */
    cfg.peer_ip[1] = 0xC0A8010Bu; /* 192.168.1.11 */
    cfg.spi_coalesce_ms = spi_coalesce_ms;
    cfg.spi_max_retries = spi_max_retries;
    cfg.local_hal.user = node;
    cfg.local_hal.relay_write = fake_relay_write;
    cfg.local_hal.gain_write = fake_gain_write;
    cfg.local_hal.mute = fake_mute;

    tr.user = node;
    tr.spi_xfer = fake_spi_xfer;
    tr.udp_send = fake_udp_send;
    tr.now_ms = fake_now;

    CHECK(mixer_ctrl_init(app, &cfg, &tr, fake_on_event, node) == MCA_OK);
}

/* Deliver every pending UDP packet from `src` to `dst` on matching port.
 * Optionally drop packets matching `drop_type` (0..6, or -1 for none). */
static unsigned pump_udp(mixer_ctrl_app_t *dst, fake_node_t *src_node,
                         int drop_dfac_type)
{
    unsigned i;
    unsigned delivered = 0u;
    unsigned n = src_node->udp_count;

    src_node->udp_count = 0u;
    for (i = 0u; i < n; i++) {
        const udp_pkt_t *p = &src_node->udp_log[i];
        if (drop_dfac_type >= 0 && p->dst_port == (uint16_t)DFAC_UDP_PORT) {
            dfac_header_t hdr;
            const uint8_t *pl = NULL;
            if (dfac_decode(p->data, p->len, &hdr, &pl) == DFAC_OK &&
                (int)hdr.type == drop_dfac_type) {
                continue;
            }
        }
        CHECK(mixer_ctrl_rx_udp(dst, 0xC0A8010Au, p->dst_port, p->data,
                                p->len) == MCA_OK);
        delivered++;
    }
    return delivered;
}

static void bring_link_up(mixer_ctrl_app_t *ua, fake_node_t *na,
                          mixer_ctrl_app_t *ub, fake_node_t *nb)
{
    CHECK(mixer_ctrl_send_heartbeat(ua) == MCA_OK);
    CHECK(pump_udp(ub, na, -1) == 1u);
    CHECK(dfac_link_state(&ub->dfac) == DFAC_LINK_UP);

    CHECK(mixer_ctrl_send_heartbeat(ub) == MCA_OK);
    CHECK(pump_udp(ua, nb, -1) == 1u);
    CHECK(dfac_link_state(&ua->dfac) == DFAC_LINK_UP);
}

static void flush_spi_clean(mixer_ctrl_app_t *app, fake_node_t *node,
                            unsigned max_ticks)
{
    unsigned t;
    for (t = 0u; t < max_ticks; t++) {
        node->now_ms += 1u;
        mixer_ctrl_tick(app);
        if (app->spi.state == MCA_SPI_IDLE && app->spi.dirty_mask == 0u &&
            app->spi.epoch_dirty == 0u &&
            app->spi.explicit_commit_pending == 0u) {
            return;
        }
    }
    CHECK(0 && "SPI did not drain to IDLE within max_ticks");
}

static aes67_sdp_t sample_sdp(uint32_t origin_ip, const char *name, uint32_t mcast)
{
    aes67_sdp_t s;
    uint8_t gm[8] = {0x00, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55};
    memset(&s, 0, sizeof(s));
    s.sess_id = 123456u;
    s.sess_version = 1u;
    s.origin_ip = origin_ip;
    s.mcast_ip = mcast;
    s.ttl = 32u;
    s.port = AES67_RTP_PORT;
    s.payload_type = AES67_RTP_PAYLOAD_TYPE;
    s.sample_rate_hz = AES67_SAMPLE_RATE_HZ;
    s.ptime_us = 1000u;
    s.channels = AES67_CHANNELS_PER_STREAM;
    s.ptp_domain = 0u;
    memcpy(s.gm_id, gm, 8u);
    s.mediaclk_offset = 0u;
    s.direction = (uint8_t)AES67_SDP_SENDONLY;
    strcpy(s.name, name);
    return s;
}

/* ------------------------------------------------------------------ */
/* Tests                                                               */
/* ------------------------------------------------------------------ */
static void test_init_and_guards(void)
{
    mixer_ctrl_app_t app;
    mixer_ctrl_config_t cfg;
    mixer_ctrl_transport_t tr;
    fake_node_t n;
    mixer_ctrl_slot_info_t info;

    memset(&n, 0, sizeof(n));
    tr.user = &n;
    tr.spi_xfer = fake_spi_xfer;
    tr.udp_send = fake_udp_send;
    tr.now_ms = fake_now;

    CHECK(mixer_ctrl_init(NULL, NULL, &tr, NULL, NULL) == MCA_ERR_NULL);
    CHECK(mixer_ctrl_init(&app, NULL, NULL, NULL, NULL) == MCA_ERR_NULL);
    tr.now_ms = NULL;
    CHECK(mixer_ctrl_init(&app, NULL, &tr, NULL, NULL) == MCA_ERR_NULL);
    tr.now_ms = fake_now;
    tr.spi_xfer = NULL;
    CHECK(mixer_ctrl_init(&app, NULL, &tr, NULL, NULL) == MCA_ERR_NULL);
    tr.spi_xfer = fake_spi_xfer;
    tr.udp_send = NULL;
    CHECK(mixer_ctrl_init(&app, NULL, &tr, NULL, NULL) == MCA_ERR_NULL);

    mixer_ctrl_config_default(&cfg, 0u);
    cfg.remote_unit_id = 0u;
    tr.udp_send = fake_udp_send;
    CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_ERR_ARG);
    cfg.remote_unit_id = 1u;
    cfg.local_channel_count = 17u;
    CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_ERR_ARG);

    init_node(&app, &n, 0u, 0u, 3u);
    CHECK(mixer_ctrl_set_page(&app, MCA_PAGE_COUNT) == MCA_ERR_ARG);
    CHECK(mixer_ctrl_set_strip_bank(&app, MCA_STRIP_BANKS) == MCA_ERR_ARG);
    CHECK(mixer_ctrl_describe_encoder(&app, MCA_ENCODERS_TOTAL, &info) == MCA_ERR_ARG);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&app, 0u), "INVALID") == 0);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&app, 33u), "INVALID") == 0);
    CHECK(mixer_ctrl_is_error_safe(&app, 1u) == 0);
    CHECK(mixer_ctrl_any_error_safe(&app) == 0);
    printf("  init validation and bounds guards (sizeof=%lu B): ok\n",
           (unsigned long)sizeof(mixer_ctrl_app_t));
}

static void test_paging_and_surface_dispatch(void)
{
    mixer_ctrl_app_t ua, ub;
    fake_node_t na, nb;
    mixer_ctrl_slot_info_t info;
    double applied = 0.0;
    dfac_header_t hdr;
    const uint8_t *pl = NULL;
    uint32_t num_id;
    uint32_t val_w;

    init_node(&ua, &na, 0u, 0u, 3u);
    init_node(&ub, &nb, 1u, 0u, 3u);
    bring_link_up(&ua, &na, &ub, &nb);

    /* INPUT page, bank 0: strip 1 has in.input_select, strip 5 falls back. */
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_INPUT) == MCA_OK);
    CHECK(mixer_ctrl_set_strip_bank(&ua, 0u) == MCA_OK);
    CHECK(mixer_ctrl_describe_encoder(&ua, 3u, &info) == MCA_OK);
    CHECK(info.strip_1based == 1u && info.is_remote == 0u);
    CHECK(strcmp(info.param_id, "in.input_select") == 0);
    CHECK(mixer_ctrl_describe_encoder(&ua, 4u * 4u + 3u, &info) == MCA_OK);
    CHECK(info.strip_1based == 5u && info.is_uncontracted == 1u);
    CHECK(strcmp(info.param_id, "in.digital_trim_db") == 0);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 4u * 4u + 3u, 3.0, &applied) ==
          MCA_ERR_UNCONTRACTED);

    /* Bank 2 (strips 17..24 = remote Unit B ch 0..7): strip 17 has input_select,
     * strip 21 falls back to in.digital_trim_db. */
    CHECK(mixer_ctrl_set_strip_bank(&ua, 2u) == MCA_OK);
    CHECK(mixer_ctrl_describe_encoder(&ua, 3u, &info) == MCA_OK);
    CHECK(info.strip_1based == 17u && info.is_remote == 1u);
    CHECK(strcmp(info.param_id, "in.input_select") == 0);
    CHECK(mixer_ctrl_describe_encoder(&ua, 4u * 4u + 3u, &info) == MCA_OK);
    CHECK(info.strip_1based == 21u && info.is_remote == 1u);
    CHECK(info.is_uncontracted == 1u);

    /* EQ page on bank 0: select band 3 and set f0 = 1234.5 Hz on strip 1. */
    CHECK(mixer_ctrl_set_strip_bank(&ua, 0u) == MCA_OK);
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_EQ) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 0u, 3.0, &applied) == MCA_OK);
    CHECK(applied == 3.0);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 0u, 9.0, &applied) == MCA_OK);
    CHECK(applied == 5.0); /* clamped to channel_strip eq_band_count=5 */
    CHECK(mixer_ctrl_encoder_set_number(&ua, 0u, 3.0, &applied) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 1u, 1234.5, &applied) == MCA_OK);
    CHECK(applied == 1234.5);
    CHECK(ua.spi.shadow[0] == 0x02021058u);
    CHECK(ua.spi.shadow[1] == 0x00BC5EA8u);

    /* COMP_MAIN on bank 0 strip 1 + remote bank 2 strip 18 (Unit B ch 2). */
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_COMP_MAIN) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 0u, -12.3, &applied) == MCA_OK);
    CHECK(applied == -12.5);
    CHECK(mixer_ctrl_encoder_set_bool(&ua, 0u, 1) == MCA_ERR_CSM);

    CHECK(mixer_ctrl_set_strip_bank(&ua, 2u) == MCA_OK);
    na.udp_count = 0u;
    CHECK(mixer_ctrl_encoder_set_number(&ua, 4u, -12.3, &applied) == MCA_OK);
    CHECK(applied == -12.5);
    CHECK(na.udp_count == 1u);
    CHECK(dfac_decode(na.udp_log[0].data, na.udp_log[0].len, &hdr, &pl) == DFAC_OK);
    CHECK(hdr.type == (uint8_t)DFAC_MSG_PARAM_SET);
    num_id = ((uint32_t)pl[0] << 8) | (uint32_t)pl[1];
    val_w = get_u32_be(pl + 4u);
    CHECK(num_id == 0x0301u && pl[2] == 2u && val_w == 0xFFFE17B8u);
    CHECK(pump_udp(&ub, &na, -1) == 1u);
    CHECK(nb.evt_dfac >= 1u);

    /* COMP_BALLISTICS enum on local strip 1 + remote strip 17. */
    CHECK(mixer_ctrl_set_strip_bank(&ua, 0u) == MCA_OK);
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_COMP_BALLISTICS) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 3u, "rms") == MCA_OK);
    CHECK(mixer_ctrl_set_strip_bank(&ua, 2u) == MCA_OK);
    na.udp_count = 0u;
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 3u, "rms") == MCA_OK);
    CHECK(na.udp_count == 1u);
    CHECK(dfac_decode(na.udp_log[0].data, na.udp_log[0].len, &hdr, &pl) == DFAC_OK);
    CHECK(hdr.type == (uint8_t)DFAC_MSG_PARAM_SET && pl[7] == 1u);

    /* DELAY_INSERT unmapped slots return MCA_ERR_UNSUPPORTED. */
    CHECK(mixer_ctrl_set_strip_bank(&ua, 0u) == MCA_OK);
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_DELAY_INSERT) == MCA_OK);
    CHECK(mixer_ctrl_describe_encoder(&ua, 1u, &info) == MCA_OK);
    CHECK(info.is_unmapped == 1u);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 1u, 1.0, &applied) == MCA_ERR_UNSUPPORTED);
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 2u, "go") == MCA_ERR_UNSUPPORTED);
    CHECK(mixer_ctrl_encoder_set_bool(&ua, 3u, 1) == MCA_ERR_UNSUPPORTED);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 0u, 128.4, &applied) == MCA_OK);
    CHECK(applied == 128.0);

    /* ROUTING page: send select clamp + mute sentinel + send_tap enum. */
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_ROUTING) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 1u, 40.0, &applied) == MCA_OK);
    CHECK(applied == 32.0);
    CHECK(mixer_ctrl_encoder_set_number(&ua, 2u, -INFINITY, &applied) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 3u, "pre_dsp") == MCA_OK);

    flush_spi_clean(&ua, &na, 32u);
    CHECK(na.commit_strobes >= 1u);
    printf("  32-encoder paging (6 pages x 4 banks), local SPI2 & remote DFAC: ok\n");
}

static void test_spi_coalescing_and_atomic_commit(void)
{
    mixer_ctrl_app_t app;
    fake_node_t node;
    double applied = 0.0;
    uint32_t words_a[2] = {0x030121C0u, 0xFFFE17B8u};
    uint32_t words_b[2] = {0x02021058u, 0x00BC5EA8u};
    unsigned i;

    init_node(&app, &node, 0u, 10u, 3u);
    CHECK(mixer_ctrl_set_page(&app, MCA_PAGE_COMP_MAIN) == MCA_OK);

    /* Three rapid edits to the same parameter coalesce inside 10 ms window. */
    node.now_ms = 0u;
    CHECK(mixer_ctrl_encoder_set_number(&app, 0u, -6.0, &applied) == MCA_OK);
    node.now_ms = 3u;
    CHECK(mixer_ctrl_encoder_set_number(&app, 0u, -9.0, &applied) == MCA_OK);
    node.now_ms = 6u;
    CHECK(mixer_ctrl_encoder_set_number(&app, 0u, -12.3, &applied) == MCA_OK);
    CHECK(app.stat_spi_coalesced_writes == 4u); /* 2 words x 2 overwrites */
    node.now_ms = 9u;
    mixer_ctrl_tick(&app);
    CHECK(node.spi_calls == 0u);

    node.now_ms = 10u;
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.spi_write_count == 1u);
    CHECK(node.spi_writes[0].addr == 0u && node.spi_writes[0].nwords == 2u);
    CHECK(node.spi_writes[0].commit == 1u);
    CHECK(node.spi_writes[0].words[1] == 0xFFFE17B8u);
    CHECK(app.stat_spi_commits == 1u);
    CHECK(node.evt_spi_commit == 1u);

    /* Epoch + two disjoint pairs: EPOCH first, then addr=0 (commit=0), addr=4 (commit=1). */
    node.spi_write_count = 0u;
    node.commit_strobes = 0u;
    CHECK(mixer_ctrl_spi_set_epoch(&app, 0x1234u) == MCA_OK);
    CHECK(mixer_ctrl_spi_stage_pair(&app, 0u, words_a) == MCA_OK);
    CHECK(mixer_ctrl_spi_stage_pair(&app, 4u, words_b) == MCA_OK);
    node.now_ms += 20u;
    flush_spi_clean(&app, &node, 20u);
    CHECK(node.spi_write_count == 3u);
    CHECK(node.spi_writes[0].addr == FPGA_SPI_REG_EPOCH &&
          node.spi_writes[0].words[0] == 0x1234u);
    CHECK(node.spi_writes[1].addr == 0u && node.spi_writes[1].nwords == 2u &&
          node.spi_writes[1].commit == 0u);
    CHECK(node.spi_writes[2].addr == 4u && node.spi_writes[2].nwords == 2u &&
          node.spi_writes[2].commit == 1u);
    CHECK(node.reg_epoch == 0x1234u);
    CHECK(app.spi.committed_epoch == 0x1234u);
    CHECK(node.commit_strobes == 1u);

    /* Concurrent mutation while VERIFY_STATUS is in flight must stay dirty. */
    app.cfg.spi_coalesce_ms = 0u;
    node.spi_write_count = 0u;
    CHECK(mixer_ctrl_spi_stage_pair(&app, 0u, words_a) == MCA_OK);
    node.now_ms += 1u;
    mixer_ctrl_tick(&app); /* poll + send addr=0..1, enter VERIFY_STATUS */
    CHECK(app.spi.state == MCA_SPI_VERIFY_STATUS);
    CHECK(mixer_ctrl_spi_stage_pair(&app, 0u, words_b) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.regbank[0] == words_b[0] && node.regbank[1] == words_b[1]);

    /* A newer epoch and commit can arrive during either status check. */
    node.spi_write_count = 0u;
    CHECK(mixer_ctrl_spi_set_epoch(&app, 11u) == MCA_OK);
    CHECK(mixer_ctrl_spi_request_commit(&app) == MCA_OK);
    node.now_ms++;
    mixer_ctrl_tick(&app);
    CHECK(app.spi.inflight_op == MCA_SPI_OP_EPOCH);
    CHECK(mixer_ctrl_spi_set_epoch(&app, 12u) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.reg_epoch == 12u && app.spi.committed_epoch == 12u);
    CHECK(node.spi_write_count == 3u);

    node.spi_write_count = 0u;
    CHECK(mixer_ctrl_spi_request_commit(&app) == MCA_OK);
    node.now_ms++;
    mixer_ctrl_tick(&app);
    CHECK(app.spi.inflight_op == MCA_SPI_OP_COMMIT);
    CHECK(mixer_ctrl_spi_set_epoch(&app, 13u) == MCA_OK);
    CHECK(mixer_ctrl_spi_request_commit(&app) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.spi_write_count == 3u);
    CHECK(app.spi.committed_epoch == 13u);

    /* Standalone explicit commit strobe (0x85). */
    node.spi_write_count = 0u;
    CHECK(mixer_ctrl_spi_request_commit(&app) == MCA_OK);
    flush_spi_clean(&app, &node, 8u);
    CHECK(node.spi_write_count == 1u &&
          node.spi_writes[0].addr == FPGA_SPI_REG_COMMIT);

    /* Fill all 16 dirty slots -> 17th distinct param returns MCA_ERR_NO_SPACE. */
    CHECK(mixer_ctrl_set_page(&app, MCA_PAGE_EQ) == MCA_OK);
    for (i = 0u; i < MCA_SPI_SLOTS; i++) {
        uint32_t w[2] = {0x90000000u + (i << 8), i};
        CHECK(mixer_ctrl_spi_stage_pair(&app, (uint8_t)(i * 2u), w) == MCA_OK);
    }
    CHECK(mixer_ctrl_encoder_set_number(&app, 1u, 500.0, &applied) ==
          MCA_ERR_NO_SPACE);
    flush_spi_clean(&app, &node, 16u);
    /* After flush, LRU clean eviction lets the 17th param stage cleanly. */
    CHECK(mixer_ctrl_encoder_set_number(&app, 1u, 500.0, &applied) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    printf("  SPI2 coalescing, epoch+atomic commit, gen-safe mutation & LRU: ok\n");
}

static void test_spi_console_bank(void)
{
    fake_node_t node;
    mixer_ctrl_app_t app;
    mixer_ctrl_config_t cfg;
    mixer_ctrl_transport_t tr;
    uint32_t pair[2] = {0u, 0u};
    unsigned i;
    init_node(&app, &node, 0u, 0u, 3u);
    cfg = app.cfg;
    tr = app.transport;
    CHECK(mixer_ctrl_spi_stage_pair(&app, 32u, pair) == MCA_ERR_ARG);
    cfg.spi_bank_words = 48u;
    CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_ERR_ARG);
    cfg.spi_bank_words = FPGA_SPI_REG_NUM_REGS_64;
    CHECK(mixer_ctrl_init(&app, &cfg, &tr, NULL, NULL) == MCA_OK);
    CHECK(mixer_ctrl_spi_stage_pair(&app, 64u, pair) == MCA_ERR_ARG);
    for (i = 0; i < cfg.spi_bank_words; i += 2u) {
        pair[0] = i + 1u;
        pair[1] = i + 2u;
        CHECK(mixer_ctrl_spi_stage_pair(&app, (uint8_t)i, pair) == MCA_OK);
    }
    CHECK(app.spi.dirty_mask == UINT64_MAX);
    flush_spi_clean(&app, &node, 32u);
    CHECK(node.spi_write_count == 4u && node.commit_strobes == 1u);
    for (i = 0; i < 4u; ++i) {
        CHECK(node.spi_writes[i].addr == 16u * i);
        CHECK(node.spi_writes[i].nwords == 16u);
        CHECK(node.spi_writes[i].commit == (i == 3u));
    }
    for (i = 0; i < cfg.spi_bank_words; ++i) CHECK(node.regbank[i] == i + 1u);

    /* A second upper-bank write during verification must survive retirement. */
    CHECK(mixer_ctrl_spi_stage_pair(&app, 62u, pair) == MCA_OK);
    node.now_ms++;
    mixer_ctrl_tick(&app);
    CHECK(app.spi.inflight_mask == (UINT64_C(3) << 62));
    pair[1] = 0xabcdef01u;
    CHECK(mixer_ctrl_spi_stage_pair(&app, 62u, pair) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.regbank[63] == pair[1] && !app.spi.dirty_mask);
}

static void test_spi_busy_and_crc_retry(void)
{
    mixer_ctrl_app_t app;
    fake_node_t node;
    uint32_t words[2] = {0x030121C0u, 0xFFFE17B8u};

    init_node(&app, &node, 0u, 0u, 3u);
    CHECK(mixer_ctrl_spi_stage_pair(&app, 4u, words) == MCA_OK);

    /* Fault A: STATUS.busy held for 3 reads -> zero writes while busy. */
    node.busy_reads_left = 3u;
    node.now_ms += 1u; mixer_ctrl_tick(&app);
    node.now_ms += 1u; mixer_ctrl_tick(&app);
    node.now_ms += 1u; mixer_ctrl_tick(&app);
    CHECK(app.stat_spi_busy_waits == 3u);
    CHECK(node.spi_write_count == 0u);

    /* Fault B: bad CRC8 on STATUS read, then 0xFF slave error marker. */
    node.corrupt_read_crc_left = 1u;
    node.slave_err_marker_left = 1u;
    node.now_ms += 1u; mixer_ctrl_tick(&app);
    node.now_ms += 1u; mixer_ctrl_tick(&app);
    CHECK(app.stat_spi_crc_retries == 2u);
    CHECK(node.spi_write_count == 0u);

    /* Fault C: next WRITE rejected by slave CRC_ERR -> W1C + retry succeeds. */
    node.reject_next_write_crc = 1u;
    flush_spi_clean(&app, &node, 16u);
    CHECK(app.stat_spi_slave_crc_err == 1u);
    CHECK(app.stat_spi_write_retries == 1u);
    CHECK(app.stat_spi_commits == 1u);
    CHECK(node.spi_write_count == 3u); /* bad write, W1C 0x80, clean retry */
    CHECK(node.spi_writes[1].addr == FPGA_SPI_REG_STATUS &&
          node.spi_writes[1].words[0] == FPGA_SPI_ST_CRC_ERR);
    CHECK(node.spi_writes[2].addr == 4u && node.spi_writes[2].commit == 1u);
    CHECK(node.regbank[4] == words[0] && node.regbank[5] == words[1]);

    /* Fault D: persistent CRC_ERR exhausts retries -> MCA_SPI_FAULT -> recover. */
    words[1] = 0x12345678u;
    CHECK(mixer_ctrl_spi_stage_pair(&app, 4u, words) == MCA_OK);
    node.reject_all_write_crc = 1u;
    {
        unsigned t;
        for (t = 0u; t < 24u; t++) {
            node.now_ms += 1u;
            mixer_ctrl_tick(&app);
            if (app.spi.state == MCA_SPI_FAULT) {
                break;
            }
        }
    }
    CHECK(app.spi.state == MCA_SPI_FAULT);
    CHECK(app.stat_spi_faults == 1u);
    CHECK(node.evt_spi_fault == 1u);
    CHECK((app.spi.dirty_mask & 0x30u) == 0x30u); /* dirty bits preserved */

    /* Recover after bus clears. */
    node.reject_all_write_crc = 0u;
    node.reg_status = 0u;
    CHECK(mixer_ctrl_spi_clear_fault(&app) == MCA_OK);
    flush_spi_clean(&app, &node, 16u);
    CHECK(node.regbank[5] == 0x12345678u);
    printf("  SPI2 busy wait, read CRC/0xFF retry, W1C write retry & fault recovery: ok\n");
}

static void test_afe_interlock_and_discharge_rejection(void)
{
    mixer_ctrl_app_t ua, ub;
    fake_node_t na, nb;
    uint32_t seq = 0u;
    unsigned i;

    init_node(&ua, &na, 0u, 0u, 3u);
    init_node(&ub, &nb, 1u, 0u, 3u);
    bring_link_up(&ua, &na, &ub, &nb);

    /* --- Local strip 1 (Unit A ch 0) --- */
    /* Enable +48 V first. */
    CHECK(mixer_ctrl_set_afe(&ua, 1u, 0u, 1u, 0u, 10.0, 1u, &seq) == MCA_OK);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 1u), "FADING") == 0);
    na.now_ms += 15u; mixer_ctrl_tick(&ua);
    CHECK(na.hw_k_48v[0] == 1u && na.hw_k_line[0] == 0u);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 1u), "SETTLING") == 0);
    na.now_ms += 12u; mixer_ctrl_tick(&ua);
    CHECK(na.hw_gain_x10[0] == 100);
    na.now_ms += 15u; mixer_ctrl_tick(&ua);
    CHECK(na.hw_muted[0] == 0u);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 1u), "LOCAL_OK") == 0);

    /* Interlock rejected immediately with zero new HAL calls. */
    {
        unsigned before = na.relay_calls;
        CHECK(mixer_ctrl_set_afe(&ua, 1u, 1u, 1u, 0u, 10.0, 2u, &seq) ==
              MCA_ERR_INTERLOCK);
        CHECK(na.relay_calls == before);
        CHECK(ua.stat_interlock_rejects == 1u);
    }

    /* Turn +48 V off + engage pad + XFMR: enters PHANTOM_DISCHARGE. */
    CHECK(mixer_ctrl_set_afe(&ua, 1u, 1u, 0u, 1u, 4.0, 3u, &seq) == MCA_OK);
    na.now_ms += 15u; mixer_ctrl_tick(&ua);
    CHECK(ua.local_afe[0].phase == DFAC_SCENE_PHANTOM_DISCHARGE);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 1u), "DISCHARGING") == 0);
    CHECK(na.hw_k_48v[0] == 0u && na.hw_k_line[0] == 0u && na.hw_k_xfmr[0] == 0u);

    /* Reject every attempt to re-enable +48 V or switch relays mid-discharge. */
    na.now_ms += 100u; mixer_ctrl_tick(&ua);
    CHECK(mixer_ctrl_set_afe(&ua, 1u, 0u, 1u, 0u, 4.0, 4u, &seq) ==
          MCA_ERR_DISCHARGE_BUSY);
    CHECK(mixer_ctrl_set_page(&ua, MCA_PAGE_INPUT) == MCA_OK);
    CHECK(mixer_ctrl_set_strip_bank(&ua, 0u) == MCA_OK);
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 2u, "on") == MCA_ERR_DISCHARGE_BUSY);
    CHECK(mixer_ctrl_encoder_set_enum(&ua, 1u, "pad_in") == MCA_ERR_DISCHARGE_BUSY);
    CHECK(mixer_ctrl_set_afe(&ua, 1u, 1u, 1u, 0u, 4.0, 5u, &seq) ==
          MCA_ERR_INTERLOCK);
    CHECK(ua.stat_discharge_rejects == 3u);
    CHECK(na.hw_k_48v[0] == 0u && na.hw_k_line[0] == 0u && na.hw_k_xfmr[0] == 0u);

    /* After full 300 ms discharge, pad + XFMR engage safely. */
    na.now_ms += 200u; mixer_ctrl_tick(&ua);
    CHECK(na.hw_k_48v[0] == 0u && na.hw_k_line[0] == 1u && na.hw_k_xfmr[0] == 1u);
    na.now_ms += 27u; mixer_ctrl_tick(&ua);
    CHECK(na.hw_muted[0] == 0u && na.hw_gain_x10[0] == 40);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 1u), "LOCAL_OK") == 0);

    /* Local HAL fault during relay write -> ERROR_SAFE. */
    na.fail_next_relay = 1;
    CHECK(mixer_ctrl_set_afe(&ua, 2u, 0u, 1u, 0u, 10.0, 6u, &seq) == MCA_OK);
    na.now_ms += 15u; mixer_ctrl_tick(&ua);
    CHECK(mixer_ctrl_is_error_safe(&ua, 2u) == 1);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 2u), "ERROR_SAFE") == 0);
    CHECK(na.evt_afe_error_safe == 1u);

    /* --- Remote strip 17 (Unit B ch 0) --- */
    CHECK(na.relay_calls > 0u && na.gain_calls > 0u && na.mute_calls > 0u);
    na.udp_count = 0u; nb.udp_count = 0u;
    nb.now_ms = na.now_ms;
    bring_link_up(&ua, &na, &ub, &nb);
    CHECK(mixer_ctrl_set_afe(&ua, 17u, 0u, 1u, 0u, 10.0, 10u, &seq) == MCA_OK);
    CHECK(pump_udp(&ub, &na, -1) == 1u); /* SCENE_RELAY -> Unit B */
    CHECK(pump_udp(&ua, &nb, -1) == 1u); /* ACK -> Unit A */
    CHECK(ua.bridge.ch[0].confirm_state == CDFAC_CONFIRMED);
    for (i = 0u; i < 60u; i++) {
        na.now_ms += 1u; nb.now_ms += 1u;
        mixer_ctrl_tick(&ua); mixer_ctrl_tick(&ub);
    }
    CHECK(nb.hw_k_48v[0] == 1u);

    /* Switch Unit B ch 0 off +48 V -> pad_in. */
    na.udp_count = 0u; nb.udp_count = 0u;
    CHECK(mixer_ctrl_set_afe(&ua, 17u, 1u, 0u, 0u, 1.0, 11u, &seq) == MCA_OK);
    CHECK(pump_udp(&ub, &na, -1) == 1u);
    CHECK(pump_udp(&ua, &nb, -1) == 1u);
    na.now_ms += 100u; nb.now_ms += 100u;
    mixer_ctrl_tick(&ua); mixer_ctrl_tick(&ub);
    CHECK(ub.dfac.scene.phase == DFAC_SCENE_PHANTOM_DISCHARGE);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 17u), "DISCHARGING") == 0);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ub, 1u), "DISCHARGING") == 0);

    /* Both Unit A (remote guard) and Unit B (local guard) reject mid-discharge. */
    na.udp_count = 0u;
    CHECK(mixer_ctrl_set_afe(&ua, 17u, 0u, 1u, 0u, 1.0, 12u, &seq) ==
          MCA_ERR_DISCHARGE_BUSY);
    CHECK(na.udp_count == 0u);
    CHECK(mixer_ctrl_set_afe(&ub, 1u, 0u, 1u, 0u, 1.0, 12u, &seq) ==
          MCA_ERR_DISCHARGE_BUSY);

    /* Finish discharge and settle. */
    na.now_ms += 300u; nb.now_ms += 300u;
    mixer_ctrl_tick(&ua); mixer_ctrl_tick(&ub);
    CHECK(nb.hw_k_48v[0] == 0u && nb.hw_k_line[0] == 1u);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 17u), "CONFIRMED") == 0);
    printf("  +48V interlock, local & remote discharge rejection, HAL ERROR_SAFE: ok\n");
}

static void test_dfac_dropped_acks_and_error_safe(void)
{
    mixer_ctrl_app_t ua, ub;
    fake_node_t na, nb;
    uint32_t seq1 = 0u, seq2 = 0u;
    unsigned i;
    unsigned scene_tx_count = 0u;
    unsigned retry_flag_count = 0u;
    unsigned relay_before;
    unsigned saw_safe_hb = 0u;

    init_node(&ua, &na, 0u, 0u, 3u);
    init_node(&ub, &nb, 1u, 0u, 3u);
    bring_link_up(&ua, &na, &ub, &nb);

    /* Scenario 1: drop first ACK -> Unit A retries -> Unit B dedup re-ACKs once. */
    na.udp_count = 0u; nb.udp_count = 0u;
    CHECK(mixer_ctrl_set_afe(&ua, 17u, 0u, 1u, 0u, 10.0, 10u, &seq1) == MCA_OK);
    CHECK(pump_udp(&ub, &na, -1) == 1u);
    /* Drop Unit B's ACK. */
    (void)pump_udp(&ua, &nb, (int)DFAC_MSG_ACK);
    CHECK(ua.bridge.ch[0].confirm_state == CDFAC_PENDING_ACK);
    relay_before = nb.relay_calls;

    na.now_ms += 50u; nb.now_ms += 50u;
    mixer_ctrl_tick(&ua);
    CHECK(pump_udp(&ub, &na, -1) >= 1u);
    CHECK(nb.relay_calls == relay_before); /* idempotent: no double actuation */
    CHECK(pump_udp(&ua, &nb, -1) >= 1u);
    CHECK(ua.bridge.ch[0].confirm_state == CDFAC_CONFIRMED);
    CHECK(ub.dfac.stat_dup == 1u);

    /* Wait for Unit B scene completion. */
    na.now_ms += 100u; nb.now_ms += 100u;
    mixer_ctrl_tick(&ua); mixer_ctrl_tick(&ub);

    /* Scenario 2: drop ALL ACKs on strip 18 (Unit B ch 1) -> ERROR_SAFE. */
    na.udp_count = 0u; nb.udp_count = 0u;
    CHECK(mixer_ctrl_set_afe(&ua, 18u, 0u, 1u, 0u, 10.0, 11u, &seq2) == MCA_OK);
    for (i = 0u; i < 1200u; i++) {
        unsigned k;
        for (k = 0u; k < na.udp_count; k++) {
            dfac_header_t hdr;
            const uint8_t *pl = NULL;
            if (na.udp_log[k].dst_port == (uint16_t)DFAC_UDP_PORT &&
                dfac_decode(na.udp_log[k].data, na.udp_log[k].len, &hdr, &pl) == DFAC_OK) {
                if (hdr.type == (uint8_t)DFAC_MSG_SCENE_RELAY) {
                    scene_tx_count++;
                    if ((hdr.flags & DFAC_FLAG_IS_RETRY) != 0u) {
                        retry_flag_count++;
                    }
                } else if (hdr.type == (uint8_t)DFAC_MSG_HEARTBEAT &&
                           (hdr.flags & DFAC_FLAG_SAFE_FALLBACK) != 0u) {
                    saw_safe_hb = 1u;
                }
            }
        }
        (void)pump_udp(&ub, &na, -1);
        (void)pump_udp(&ua, &nb, (int)DFAC_MSG_ACK); /* drop every ACK */
        na.now_ms += 10u;
        nb.now_ms += 10u;
        mixer_ctrl_tick(&ua);
        mixer_ctrl_tick(&ub);
    }
    CHECK(scene_tx_count == 5u); /* 1 initial + 4 retries */
    CHECK(retry_flag_count == 4u);
    CHECK(ua.bridge.ch[1].confirm_state == CDFAC_ERROR_SAFE);
    CHECK(mixer_ctrl_is_error_safe(&ua, 18u) == 1);
    CHECK(mixer_ctrl_any_error_safe(&ua) == 1);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 18u), "ERROR_SAFE") == 0);
    CHECK(ua.dfac.scene.phase == DFAC_SCENE_ERROR_SAFE);
    CHECK(ua.dfac.chan[1].muted == 1u);
    CHECK(ua.stat_error_safe_entries >= 1u);
    CHECK(na.evt_afe_error_safe >= 1u);
    CHECK(saw_safe_hb == 1u);

    /* Scenario 3: silence heartbeats > 1000 ms -> LINK_LOST demotes CONFIRMED
     * strip 17 to UNCONFIRMED while preserving ERROR_SAFE on strip 18. */
    na.now_ms += 1001u;
    mixer_ctrl_tick(&ua);
    CHECK(dfac_link_state(&ua.dfac) == DFAC_LINK_LOST);
    CHECK(ua.bridge.ch[0].confirm_state == CDFAC_UNCONFIRMED);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 17u), "UNCONFIRMED") == 0);
    CHECK(ua.bridge.ch[1].confirm_state == CDFAC_ERROR_SAFE);
    CHECK(strcmp(mixer_ctrl_ui_afe_label(&ua, 18u), "ERROR_SAFE") == 0);
    printf("  dropped ACK idempotency, exhaustion -> ERROR_SAFE & link-loss demotion: ok\n");
}

static void test_sap_cadence_and_peer_discovery(void)
{
    mixer_ctrl_app_t ua, ub;
    fake_node_t na, nb;
    aes67_sdp_t sdp = sample_sdp(0xC0A8010Au, "UnitA-Out1", 0xEF450001u);
    const aes67_stream_t *peer;
    uint8_t bad_zlib[32];

    init_node(&ua, &na, 0u, 0u, 3u);
    init_node(&ub, &nb, 1u, 0u, 3u);

    CHECK(mixer_ctrl_sap_configure(&ua, &sdp, 0u) == MCA_OK);
    CHECK(ua.sap_interval_ms == SAP_ANNOUNCE_INTERVAL_MS);

    /* Immediate first announce at t=0. */
    na.now_ms = 0u;
    mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 1u);
    CHECK(na.udp_log[na.udp_count - 1u].dst_ip == MCA_SAP_MCAST_IP);
    CHECK(na.udp_log[na.udp_count - 1u].dst_port == (uint16_t)SAP_UDP_PORT);

    /* Discover on Unit B. */
    CHECK(pump_udp(&ub, &na, -1) >= 1u);
    CHECK(mixer_ctrl_sap_peer_count(&ub) == 1);
    CHECK(nb.evt_sap_added == 1u);
    peer = mixer_ctrl_sap_find_peer(&ub, 0xC0A8010Au, ua.sap_msg_id_hash);
    CHECK(peer != NULL);
    CHECK(strcmp(peer->sdp.name, "UnitA-Out1") == 0);
    CHECK(peer->sdp.sample_rate_hz == 48000u && peer->sdp.channels == 8u);
    CHECK(peer->sdp.mcast_ip == 0xEF450001u);

    /* Strict 2000 ms cadence. */
    na.now_ms = 1999u; mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 1u);
    na.now_ms = 2000u; mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 2u);
    na.now_ms = 3999u; mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 2u);
    /* Transient UDP failure does not advance cadence timer; next tick retries. */
    na.fail_next_udp = 1;
    na.now_ms = 4000u; mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_err == 1u && ua.stat_sap_tx_ok == 2u);
    na.now_ms = 4001u; mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 3u);

    /* Refresh on Unit B. */
    nb.now_ms = 4001u;
    CHECK(pump_udp(&ub, &na, -1) >= 1u);
    CHECK(nb.evt_sap_refreshed >= 1u);
    CHECK(mixer_ctrl_sap_peer_count(&ub) == 1);

    /* Expire after timeout_ms (20000 ms). */
    nb.now_ms = 24002u;
    mixer_ctrl_tick(&ub);
    CHECK(mixer_ctrl_sap_peer_count(&ub) == 0);
    CHECK(ub.stat_sap_expired == 1u && nb.evt_sap_expired == 1u);

    /* Wraparound cadence check across UINT32_MAX -> 0. */
    na.now_ms = 0xFFFFF800u;
    CHECK(mixer_ctrl_sap_configure(&ua, &sdp, 2000u) == MCA_OK);
    mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 4u);
    na.now_ms = 0xFFFFFFCFu; /* +1999 ms from 0xFFFFF800 */
    mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 4u);
    na.now_ms = 0x00000030u; /* +2096 ms across 32-bit wrap */
    mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 5u);

    /* Rediscover on Unit B then withdraw cleanly via SAP DELETE. */
    CHECK(pump_udp(&ub, &na, -1) >= 1u);
    CHECK(mixer_ctrl_sap_peer_count(&ub) == 1);
    na.udp_count = 0u;
    CHECK(mixer_ctrl_sap_withdraw(&ua) == MCA_OK);
    CHECK(ua.sap_announce_enabled == 0u);
    CHECK(pump_udp(&ub, &na, -1) == 1u);
    CHECK(mixer_ctrl_sap_peer_count(&ub) == 0);
    CHECK(nb.evt_sap_deleted == 1u);
    na.now_ms += 5000u;
    mixer_ctrl_tick(&ua);
    CHECK(ua.stat_sap_tx_ok == 5u); /* stopped after withdraw */

    /* Malformed zlib SAP packet and unknown UDP port rejected cleanly. */
    memset(bad_zlib, 0, sizeof(bad_zlib));
    bad_zlib[0] = (uint8_t)((AES67_SAP_VERSION << 5) | 0x01u);
    CHECK(mixer_ctrl_rx_udp(&ub, 0xC0A8010Au, (uint16_t)SAP_UDP_PORT,
                            bad_zlib, sizeof(bad_zlib)) == MCA_ERR_SAP);
    CHECK(mixer_ctrl_rx_udp(&ub, 0xC0A8010Au, 12345u,
                            bad_zlib, sizeof(bad_zlib)) == MCA_ERR_ARG);
    CHECK(ub.stat_udp_unknown_port == 1u);

    /* Confirm callbacks used in this test were exercised. */
    CHECK(na.udp_calls > 0u && na.now_calls > 0u && nb.evt_calls > 0u);
    printf("  SAP 2000 ms cadence, wraparound, discovery, expiry & delete: ok\n");
}

int main(void)
{
    printf("test_mixer_ctrl_app:\n");
    test_init_and_guards();
    test_paging_and_surface_dispatch();
    test_spi_coalescing_and_atomic_commit();
    test_spi_console_bank();
    test_spi_busy_and_crc_retry();
    test_afe_interlock_and_discharge_rejection();
    test_dfac_dropped_acks_and_error_safe();
    test_sap_cadence_and_peer_discovery();
    /* Zero unexercised hardware mocks across the suite. */
    CHECK(g_cb.spi_xfer > 0u && g_cb.udp_send > 0u && g_cb.now_ms > 0u);
    CHECK(g_cb.relay_write > 0u && g_cb.gain_write > 0u && g_cb.mute > 0u);
    CHECK(g_cb.on_event > 0u);
    printf("  callbacks exercised: spi=%lu udp=%lu now=%lu relay=%lu gain=%lu mute=%lu evt=%lu\n",
           (unsigned long)g_cb.spi_xfer, (unsigned long)g_cb.udp_send,
           (unsigned long)g_cb.now_ms, (unsigned long)g_cb.relay_write,
           (unsigned long)g_cb.gain_write, (unsigned long)g_cb.mute,
           (unsigned long)g_cb.on_event);
    printf("TEST_MIXER_CTRL_APP: PASS\n");
    return 0;
}
