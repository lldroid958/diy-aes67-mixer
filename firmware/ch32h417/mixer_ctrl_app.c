/*
 * mixer_ctrl_app.c - CH32H417 Unified Control-Plane Runtime.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 * See mixer_ctrl_app.h for architecture and callback contracts.
 */
#include "mixer_ctrl_app.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Small helpers                                                       */
/* ------------------------------------------------------------------ */
static int time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static uint32_t read_now_ms(const mixer_ctrl_app_t *app)
{
    return app->transport.now_ms(app->transport.user);
}

static void emit_app(mixer_ctrl_app_t *app, mca_evt_type_t type,
                     uint8_t channel, uint8_t status, uint32_t seq,
                     int slot, uint32_t value)
{
    if (app->on_event != NULL) {
        mixer_ctrl_event_t evt;
        evt.type = type;
        evt.channel = channel;
        evt.status = status;
        evt.seq = seq;
        evt.slot = slot;
        evt.value = value;
        app->on_event(app->event_user, &evt);
    }
}

static int strip_is_remote(const mixer_ctrl_app_t *app, uint8_t strip_1based,
                           uint8_t *ch_idx_out)
{
    uint8_t idx = (uint8_t)(strip_1based - 1u);
    if (idx < app->cfg.local_channel_count) {
        if (ch_idx_out != NULL) {
            *ch_idx_out = idx;
        }
        return 0;
    }
    if (ch_idx_out != NULL) {
        *ch_idx_out = (uint8_t)(idx - app->cfg.local_channel_count);
    }
    return 1;
}

static int local_scene_active(dfac_scene_phase_t phase)
{
    return (phase >= DFAC_SCENE_FADE_DOWN && phase <= DFAC_SCENE_FADE_UP);
}

/* ------------------------------------------------------------------ */
/* Adapter callbacks into stack_dfac                                   */
/* ------------------------------------------------------------------ */
static int dfac_send_adapter(void *user, const uint8_t *frame, size_t frame_len,
                             uint8_t dst_unit)
{
    mixer_ctrl_app_t *app = (mixer_ctrl_app_t *)user;
    uint32_t dst_ip = 0u;

    if (dst_unit < DFAC_MAX_UNITS) {
        dst_ip = app->cfg.peer_ip[dst_unit];
    } else if (dst_unit == DFAC_UNIT_BROADCAST) {
        dst_ip = 0xFFFFFFFFu;
    }
    return app->transport.udp_send(app->transport.user, dst_ip,
                                     (uint16_t)DFAC_UDP_PORT, dst_unit,
                                     frame, frame_len);
}

static void dfac_event_adapter(void *user, const dfac_event_t *evt)
{
    mixer_ctrl_app_t *app = (mixer_ctrl_app_t *)user;
    unsigned i;

    cdfac_on_dfac_event(&app->bridge, evt);

    if (evt->type == DFAC_EVT_TX_NACKED) {
        for (i = 0u; i < MCA_REMOTE_CH_COUNT; i++) {
            if (app->bridge.ch[i].confirm_state == CDFAC_ERROR_SAFE &&
                app->bridge.ch[i].pending_seq == evt->seq) {
                app->remote_guard[i].discharge_active = 0u;
                app->remote_guard[i].busy_active = 0u;
                app->remote_guard[i].has_pending_desired = 0u;
                app->stat_error_safe_entries++;
                emit_app(app, MCA_EVT_AFE_ERROR_SAFE, (uint8_t)i, evt->status,
                         evt->seq, -1, (uint32_t)evt->type);
            }
        }
    } else if (evt->type == DFAC_EVT_TX_EXHAUSTED) {
        for (i = 0u; i < MCA_REMOTE_CH_COUNT; i++) {
            if (app->bridge.ch[i].confirm_state == CDFAC_ERROR_SAFE &&
                app->bridge.ch[i].pending_seq == evt->seq) {
                app->remote_guard[i].discharge_active = 0u;
                app->remote_guard[i].busy_active = 0u;
                app->remote_guard[i].has_pending_desired = 0u;
                app->stat_error_safe_entries++;
                emit_app(app, MCA_EVT_AFE_ERROR_SAFE, (uint8_t)i, evt->status,
                         evt->seq, -1, (uint32_t)evt->type);
            }
        }
    } else if (evt->type == DFAC_EVT_TX_ACKED) {
        for (i = 0u; i < MCA_REMOTE_CH_COUNT; i++) {
            if (app->bridge.ch[i].pending_seq == evt->seq) {
                app->remote_guard[i].has_pending_desired = 0u;
            }
        }
    } else if (evt->type == DFAC_EVT_LINK_LOST) {
        for (i = 0u; i < MCA_REMOTE_CH_COUNT; i++) {
            app->remote_guard[i].discharge_active = 0u;
            app->remote_guard[i].busy_active = 0u;
            app->remote_guard[i].has_pending_desired = 0u;
        }
    } else if (evt->type == DFAC_EVT_SCENE_ABORTED) {
        app->stat_error_safe_entries++;
        emit_app(app, MCA_EVT_AFE_ERROR_SAFE, evt->channel, evt->status,
                 evt->seq, -1, (uint32_t)evt->type);
    }

    emit_app(app, MCA_EVT_DFAC_EVENT, evt->channel, evt->status, evt->seq,
             -1, (uint32_t)evt->type);
}

/* ------------------------------------------------------------------ */
/* Lifecycle                                                           */
/* ------------------------------------------------------------------ */
void mixer_ctrl_config_default(mixer_ctrl_config_t *cfg, uint8_t unit_id)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->unit_id = unit_id;
    cfg->remote_unit_id = (unit_id == 0u) ? 1u : 0u;
    cfg->boot_id = 1u;
    cfg->local_channel_count = MCA_LOCAL_CH_COUNT;
    cfg->dfac_hb_interval_ms = MCA_DEFAULT_HB_INTERVAL_MS;
    cfg->spi_bank_words = FPGA_SPI_REG_NUM_REGS;
    cfg->spi_coalesce_ms = 0u;
    cfg->spi_max_retries = MCA_DEFAULT_SPI_MAX_RETRIES;
    cfg->sap_timeout_ms = AES67_DIR_DEFAULT_TIMEOUT_MS;
    dfac_config_default(&cfg->dfac_cfg);
}

mca_status_t mixer_ctrl_init(mixer_ctrl_app_t *app,
                             const mixer_ctrl_config_t *cfg,
                             const mixer_ctrl_transport_t *transport,
                             mixer_ctrl_event_fn on_event,
                             void *event_user)
{
    mixer_ctrl_config_t eff;
    dfac_status_t dst;
    cdfac_status_t cst;
    unsigned i;

    if (app == NULL || transport == NULL) {
        return MCA_ERR_NULL;
    }
    if (transport->spi_xfer == NULL || transport->udp_send == NULL ||
        transport->now_ms == NULL) {
        return MCA_ERR_NULL;
    }
    if (cfg != NULL) {
        eff = *cfg;
    } else {
        mixer_ctrl_config_default(&eff, 0u);
    }
    if (eff.unit_id >= DFAC_MAX_UNITS || eff.remote_unit_id >= DFAC_MAX_UNITS ||
        eff.remote_unit_id == eff.unit_id) {
        return MCA_ERR_ARG;
    }
    if (eff.spi_bank_words != FPGA_SPI_REG_NUM_REGS &&
        eff.spi_bank_words != FPGA_SPI_REG_NUM_REGS_64) {
        return MCA_ERR_ARG;
    }
    if (eff.local_channel_count > MCA_LOCAL_CH_COUNT) {
        return MCA_ERR_ARG;
    }
    if (eff.dfac_hb_interval_ms == 0u) {
        eff.dfac_hb_interval_ms = MCA_DEFAULT_HB_INTERVAL_MS;
    }
    if (eff.spi_max_retries > MCA_MAX_SPI_RETRIES) {
        eff.spi_max_retries = MCA_MAX_SPI_RETRIES;
    }

    memset(app, 0, sizeof(*app));
    app->cfg = eff;
    app->transport = *transport;
    app->on_event = on_event;
    app->event_user = event_user;

    for (i = 0u; i < MCA_STRIPS_TOTAL; i++) {
        app->eq_band[i] = 1u;
        app->send_sel[i] = 1u;
    }

    dst = dfac_init(&app->dfac, eff.unit_id, &eff.dfac_cfg, &eff.local_hal,
                    dfac_send_adapter, app, dfac_event_adapter, app);
    if (dst != DFAC_OK) {
        return MCA_ERR_DFAC;
    }
    /* Sync clamped timings back so local AFE sequencer matches docs/08 floors. */
    app->cfg.dfac_cfg = app->dfac.cfg;

    cst = cdfac_init(&app->bridge, &app->dfac, eff.remote_unit_id);
    if (cst != CDFAC_OK) {
        return MCA_ERR_DFAC;
    }

    aes67_dir_init(&app->sap_dir, eff.sap_timeout_ms);
    app->sap_interval_ms = SAP_ANNOUNCE_INTERVAL_MS;
    return MCA_OK;
}

/* ------------------------------------------------------------------ */
/* SPI2 shadow register staging & state machine                        */
/* ------------------------------------------------------------------ */
static void spi_mark_reg_dirty(mixer_ctrl_app_t *app, uint8_t reg, uint32_t val,
                               uint32_t now_ms)
{
    uint64_t bit = UINT64_C(1) << reg;
    if ((app->spi.dirty_mask & bit) != 0u) {
        app->stat_spi_coalesced_writes++;
    }
    app->spi.shadow[reg] = val;
    app->spi.shadow_gen[reg]++;
    app->spi.valid_mask |= bit;
    app->spi.dirty_mask |= bit;
    if (app->spi.coalesce_armed == 0u) {
        app->spi.coalesce_armed = 1u;
        app->spi.last_dirty_ms = now_ms;
    }
}

mca_status_t mixer_ctrl_spi_stage_pair(mixer_ctrl_app_t *app, uint8_t even_addr,
                                       const uint32_t words[2])
{
    uint32_t now_ms;
    uint8_t slot;

    if (app == NULL || words == NULL) {
        return MCA_ERR_NULL;
    }
    if (app->spi.console_owned) return MCA_ERR_BUSY;
    if ((even_addr & 1u) != 0u ||
        (unsigned)even_addr + CSM_DESC_WORDS > app->cfg.spi_bank_words) {
        return MCA_ERR_ARG;
    }
    now_ms = read_now_ms(app);
    slot = (uint8_t)(even_addr / CSM_DESC_WORDS);
    app->spi.slot_lru[slot] = ++app->spi.lru_clock;
    spi_mark_reg_dirty(app, even_addr, words[0], now_ms);
    spi_mark_reg_dirty(app, (uint8_t)(even_addr + 1u), words[1], now_ms);
    return MCA_OK;
}

/* Coalesce a descriptor+value pair by descriptor word0 inside the 16-slot
 * shadow register bank; allocate a free or LRU clean slot on miss. */
static mca_status_t spi_stage_param_words(mixer_ctrl_app_t *app,
                                          const uint32_t words[2])
{
    uint8_t slot;
    int free_slot = -1;
    int lru_clean_slot = -1;
    uint16_t best_lru = 0xFFFFu;

    if (app->spi.console_owned) return MCA_ERR_BUSY;
    for (slot = 0u; slot < MCA_SPI_SLOTS; slot++) {
        uint8_t addr = (uint8_t)(slot * CSM_DESC_WORDS);
        uint32_t pair_bits = 3u << addr;
        if ((app->spi.valid_mask & pair_bits) == pair_bits &&
            app->spi.shadow[addr] == words[0]) {
            return mixer_ctrl_spi_stage_pair(app, addr, words);
        }
        if ((app->spi.valid_mask & pair_bits) == 0u && free_slot < 0) {
            free_slot = (int)slot;
        }
        if ((app->spi.dirty_mask & pair_bits) == 0u &&
            (app->spi.inflight_mask & pair_bits) == 0u) {
            if (app->spi.slot_lru[slot] <= best_lru) {
                best_lru = app->spi.slot_lru[slot];
                lru_clean_slot = (int)slot;
            }
        }
    }
    if (free_slot >= 0) {
        return mixer_ctrl_spi_stage_pair(
            app, (uint8_t)((unsigned)free_slot * CSM_DESC_WORDS), words);
    }
    if (lru_clean_slot >= 0) {
        return mixer_ctrl_spi_stage_pair(
            app, (uint8_t)((unsigned)lru_clean_slot * CSM_DESC_WORDS), words);
    }
    return MCA_ERR_NO_SPACE;
}

mca_status_t mixer_ctrl_spi_set_epoch(mixer_ctrl_app_t *app, uint16_t epoch)
{
    uint32_t now_ms;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    now_ms = read_now_ms(app);
    if (app->spi.console_owned) return MCA_ERR_BUSY;
    app->spi.pending_epoch = epoch;
    app->spi.epoch_dirty = 1u;
    if (app->spi.coalesce_armed == 0u) {
        app->spi.coalesce_armed = 1u;
        app->spi.last_dirty_ms = now_ms;
    }
    return MCA_OK;
}

mca_status_t mixer_ctrl_spi_request_commit(mixer_ctrl_app_t *app)
{
    uint32_t now_ms;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    now_ms = read_now_ms(app);
    if (app->spi.console_owned) return MCA_ERR_BUSY;
    app->spi.commit_gen++;
    app->spi.explicit_commit_pending = 1u;
    if (app->spi.coalesce_armed == 0u) {
        app->spi.coalesce_armed = 1u;
        app->spi.last_dirty_ms = now_ms;
    }
    return MCA_OK;
}

mca_status_t mixer_ctrl_spi_console_image(mixer_ctrl_app_t *app, uint8_t base,
                                           const uint32_t *words, uint8_t count,
                                           uint16_t epoch)
{
    uint32_t now;
    uint8_t i;
    if (!app || !words) return MCA_ERR_NULL;
    if (!app->spi.console_owned || (count & 1u) ||
        (unsigned)base + count > app->cfg.spi_bank_words) return MCA_ERR_ARG;
    if (app->spi.state != MCA_SPI_IDLE || app->spi.dirty_mask ||
        app->spi.epoch_dirty || app->spi.explicit_commit_pending) return MCA_ERR_BUSY;
    now = read_now_ms(app);
    for (i = 0; i < count; ++i)
        spi_mark_reg_dirty(app, base + i, words[i], now);
    app->spi.pending_epoch = epoch;
    app->spi.epoch_dirty = 1u;
    app->spi.commit_gen++;
    app->spi.explicit_commit_pending = 1u;
    app->spi.coalesce_armed = 1u;
    app->spi.last_dirty_ms = now;
    return MCA_OK;
}

mca_status_t mixer_ctrl_spi_clear_fault(mixer_ctrl_app_t *app)
{
    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    if (app->spi.state == MCA_SPI_FAULT) {
        app->spi.state = MCA_SPI_IDLE;
        app->spi.retry_count = 0u;
        app->spi.inflight_op = MCA_SPI_OP_NONE;
        app->spi.inflight_mask = 0u;
        app->spi.inflight_commit = 0u;
        app->spi.coalesce_armed = (app->spi.dirty_mask != 0u ||
                                   app->spi.epoch_dirty != 0u ||
                                   app->spi.explicit_commit_pending != 0u)
                                      ? 1u
                                      : 0u;
    }
    return MCA_OK;
}

static int spi_has_pending_work(const mixer_ctrl_app_t *app)
{
    return (app->spi.dirty_mask != 0u || app->spi.epoch_dirty != 0u ||
            app->spi.explicit_commit_pending != 0u);
}

static void spi_handle_retry_or_fault(mixer_ctrl_app_t *app,
                                      fpga_spi_status_t err,
                                      int is_write_retry)
{
    app->spi.last_err = err;
    if (is_write_retry) {
        app->stat_spi_write_retries++;
    } else {
        app->stat_spi_crc_retries++;
    }
    if (app->spi.retry_count >= app->cfg.spi_max_retries) {
        app->spi.state = MCA_SPI_FAULT;
        app->spi.inflight_op = MCA_SPI_OP_NONE;
        app->spi.inflight_mask = 0u;
        app->spi.inflight_commit = 0u;
        app->stat_spi_faults++;
        emit_app(app, MCA_EVT_SPI_FAULT, 0u, (uint8_t)err,
                 app->spi.pending_epoch, -1, app->spi.last_status_word);
        return;
    }
    app->spi.retry_count++;
    emit_app(app, MCA_EVT_SPI_RETRY, 0u, (uint8_t)err,
             app->spi.pending_epoch, -1, app->spi.retry_count);
}

static fpga_spi_status_t spi_read_status(mixer_ctrl_app_t *app,
                                         uint32_t *status_out)
{
    uint8_t tx[4u + 4u + 1u];
    uint8_t rx[4u + 4u + 1u];
    fpga_spi_status_t st;

    memset(tx, 0, sizeof(tx));
    memset(rx, 0, sizeof(rx));
    st = fpga_spi_build_read(FPGA_SPI_REG_STATUS, 1u, 0u, tx);
    if (st != FPGA_SPI_OK) {
        return st;
    }
    if (app->transport.spi_xfer(app->transport.user, tx, rx, sizeof(tx)) != 0) {
        return FPGA_SPI_ERR_PROTO;
    }
    st = fpga_spi_parse_read(rx, sizeof(rx), status_out, 1u);
    if (st == FPGA_SPI_OK) {
        app->spi.last_status_word = *status_out;
    }
    return st;
}

static void spi_send_next_write(mixer_ctrl_app_t *app)
{
    uint8_t frame[FPGA_SPI_MAX_FRAME];
    size_t frame_len = 0u;
    fpga_spi_status_t st;

    app->spi.inflight_commit_gen = app->spi.commit_gen;
    if (app->spi.epoch_dirty != 0u) {
        app->spi.inflight_epoch = app->spi.pending_epoch;
        st = csm_build_epoch_set(app->spi.inflight_epoch, frame, sizeof(frame),
                                 &frame_len) == CSM_OK
                 ? FPGA_SPI_OK
                 : FPGA_SPI_ERR_ARG;
        if (st != FPGA_SPI_OK ||
            app->transport.spi_xfer(app->transport.user, frame, NULL,
                                    frame_len) != 0) {
            spi_handle_retry_or_fault(app, FPGA_SPI_ERR_PROTO, 1);
            return;
        }
        app->spi.inflight_op = MCA_SPI_OP_EPOCH;
        app->spi.inflight_mask = 0u;
        app->spi.inflight_commit = 0u;
        app->spi.state = MCA_SPI_VERIFY_STATUS;
        return;
    }

    if (app->spi.dirty_mask != 0u) {
        uint8_t start = 0u;
        uint8_t nwords = 0u;
        uint64_t run_mask = 0u;
        uint32_t words[FPGA_SPI_MAX_WORDS];
        uint8_t commit;

        while (start < app->cfg.spi_bank_words &&
               ((app->spi.dirty_mask >> start) & 1u) == 0u) {
            start++;
        }
        while ((unsigned)start + (unsigned)nwords < app->cfg.spi_bank_words &&
               nwords < FPGA_SPI_MAX_WORDS &&
               ((app->spi.dirty_mask >> (start + nwords)) & 1u) != 0u) {
            uint8_t reg = (uint8_t)(start + nwords);
            words[nwords] = app->spi.shadow[reg];
            app->spi.inflight_gen[reg] = app->spi.shadow_gen[reg];
            run_mask |= (UINT64_C(1) << reg);
            nwords++;
        }
        commit = ((app->spi.dirty_mask & ~run_mask) == 0u) ? 1u : 0u;

        st = fpga_spi_build_write_ex(start, words, nwords, commit,
                                   app->cfg.spi_bank_words, frame,
                                  sizeof(frame), &frame_len);
        if (st != FPGA_SPI_OK ||
            app->transport.spi_xfer(app->transport.user, frame, NULL,
                                    frame_len) != 0) {
            spi_handle_retry_or_fault(app,
                                      (st == FPGA_SPI_OK) ? FPGA_SPI_ERR_PROTO
                                                          : st,
                                      1);
            return;
        }
        app->spi.inflight_op = MCA_SPI_OP_SHADOW;
        app->spi.inflight_mask = run_mask;
        app->spi.inflight_commit = commit;
        app->spi.state = MCA_SPI_VERIFY_STATUS;
        return;
    }

    if (app->spi.explicit_commit_pending != 0u) {
        if (csm_build_commit(frame, sizeof(frame), &frame_len) != CSM_OK ||
            app->transport.spi_xfer(app->transport.user, frame, NULL,
                                    frame_len) != 0) {
            spi_handle_retry_or_fault(app, FPGA_SPI_ERR_PROTO, 1);
            return;
        }
        app->spi.inflight_op = MCA_SPI_OP_COMMIT;
        app->spi.inflight_mask = 0u;
        app->spi.inflight_commit = 1u;
        app->spi.state = MCA_SPI_VERIFY_STATUS;
        return;
    }

    app->spi.state = MCA_SPI_IDLE;
}

static void spi_step(mixer_ctrl_app_t *app, uint32_t now_ms)
{
    uint32_t status = 0u;
    fpga_spi_status_t st;

    if (app->spi.state == MCA_SPI_FAULT) {
        return;
    }
    if (app->spi.state == MCA_SPI_IDLE) {
        if (!spi_has_pending_work(app)) {
            app->spi.coalesce_armed = 0u;
            return;
        }
        if (app->cfg.spi_coalesce_ms != 0u &&
            (uint32_t)(now_ms - app->spi.last_dirty_ms) <
                (uint32_t)app->cfg.spi_coalesce_ms) {
            return;
        }
        app->spi.state = MCA_SPI_POLL_STATUS;
    }

    switch (app->spi.state) {
    case MCA_SPI_POLL_STATUS:
        st = spi_read_status(app, &status);
        if (st != FPGA_SPI_OK) {
            spi_handle_retry_or_fault(app, st, 0);
            return;
        }
        if ((status & (FPGA_SPI_ST_BUSY | FPGA_SPI_ST_COMMIT_PENDING)) != 0u) {
            app->stat_spi_busy_waits++;
            return;
        }
        if ((status & (FPGA_SPI_ST_CRC_ERR | FPGA_SPI_ST_PROTO_ERR)) != 0u) {
            if ((status & FPGA_SPI_ST_CRC_ERR) != 0u) {
                app->stat_spi_slave_crc_err++;
            }
            if ((status & FPGA_SPI_ST_PROTO_ERR) != 0u) {
                app->stat_spi_slave_proto_err++;
            }
            app->spi.pending_w1c_bits =
                status & (FPGA_SPI_ST_CRC_ERR | FPGA_SPI_ST_PROTO_ERR);
            app->spi.state = MCA_SPI_CLEAR_ERR;
            return;
        }
        spi_send_next_write(app);
        return;

    case MCA_SPI_CLEAR_ERR: {
        uint8_t frame[FPGA_SPI_MAX_FRAME];
        size_t frame_len = 0u;
        uint32_t w1c = app->spi.pending_w1c_bits;

        st = fpga_spi_build_write(FPGA_SPI_REG_STATUS, &w1c, 1u, 0u, frame,
                                  sizeof(frame), &frame_len);
        if (st != FPGA_SPI_OK ||
            app->transport.spi_xfer(app->transport.user, frame, NULL,
                                    frame_len) != 0) {
            spi_handle_retry_or_fault(app,
                                      (st == FPGA_SPI_OK) ? FPGA_SPI_ERR_PROTO
                                                          : st,
                                      1);
            return;
        }
        app->spi.pending_w1c_bits = 0u;
        app->spi.state = MCA_SPI_POLL_STATUS;
        return;
    }

    case MCA_SPI_VERIFY_STATUS:
        st = spi_read_status(app, &status);
        if (st != FPGA_SPI_OK) {
            spi_handle_retry_or_fault(app, st, 0);
            return;
        }
        if ((status & (FPGA_SPI_ST_BUSY | FPGA_SPI_ST_COMMIT_PENDING)) != 0u) {
            app->stat_spi_busy_waits++;
            return;
        }
        if ((status & (FPGA_SPI_ST_CRC_ERR | FPGA_SPI_ST_PROTO_ERR)) != 0u) {
            if ((status & FPGA_SPI_ST_CRC_ERR) != 0u) {
                app->stat_spi_slave_crc_err++;
            }
            if ((status & FPGA_SPI_ST_PROTO_ERR) != 0u) {
                app->stat_spi_slave_proto_err++;
            }
            app->spi.pending_w1c_bits =
                status & (FPGA_SPI_ST_CRC_ERR | FPGA_SPI_ST_PROTO_ERR);
            app->spi.inflight_op = MCA_SPI_OP_NONE;
            app->spi.inflight_mask = 0u;
            app->spi.inflight_commit = 0u;
            spi_handle_retry_or_fault(app, FPGA_SPI_ERR_CRC, 1);
            if (app->spi.state != MCA_SPI_FAULT) {
                app->spi.state = MCA_SPI_CLEAR_ERR;
            }
            return;
        }

        if (app->spi.console_owned && app->spi.inflight_commit) {
            uint8_t tx[9] = {0}, rx[9] = {0};
            uint32_t active;
            if (fpga_spi_build_read(FPGA_SPI_REG_ACTIVE_EPOCH, 1u, 0u, tx) != FPGA_SPI_OK ||
                app->transport.spi_xfer(app->transport.user, tx, rx, sizeof(tx)) != 0 ||
                fpga_spi_parse_read(rx, sizeof(rx), &active, 1u) != FPGA_SPI_OK ||
                active != app->spi.staged_epoch) {
                spi_handle_retry_or_fault(app, FPGA_SPI_ERR_PROTO, 0);
                return;
            }
        }

        /* Confirmed clean completion: retire only unmodified generations. */
        if (app->spi.inflight_op == MCA_SPI_OP_EPOCH) {
            app->spi.staged_epoch = app->spi.inflight_epoch;
            app->spi.epoch_dirty = app->spi.pending_epoch != app->spi.staged_epoch;
        } else if (app->spi.inflight_op == MCA_SPI_OP_SHADOW) {
            uint8_t reg;
            for (reg = 0u; reg < app->cfg.spi_bank_words; reg++) {
                uint64_t bit = UINT64_C(1) << reg;
                if ((app->spi.inflight_mask & bit) != 0u &&
                    app->spi.shadow_gen[reg] == app->spi.inflight_gen[reg]) {
                    app->spi.dirty_mask &= ~bit;
                }
            }
        }
        if (app->spi.inflight_commit != 0u) {
            if (app->spi.commit_gen == app->spi.inflight_commit_gen) {
                app->spi.explicit_commit_pending = 0u;
            }
            app->spi.committed_epoch = app->spi.staged_epoch;
            app->stat_spi_commits++;
            emit_app(app, MCA_EVT_SPI_COMMIT, 0u, (uint8_t)MCA_OK,
                     app->spi.committed_epoch, -1, status);
        }

        app->spi.inflight_op = MCA_SPI_OP_NONE;
        app->spi.inflight_mask = 0u;
        app->spi.inflight_commit = 0u;
        app->spi.retry_count = 0u;
        app->spi.last_err = FPGA_SPI_OK;
        if (spi_has_pending_work(app)) {
            app->spi.state = MCA_SPI_POLL_STATUS;
        } else {
            app->spi.coalesce_armed = 0u;
            app->spi.state = MCA_SPI_IDLE;
        }
        return;

    default:
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Local AFE safe sequencer & remote discharge guard stepping          */
/* ------------------------------------------------------------------ */
static int local_commit_relays(mixer_ctrl_app_t *app, uint8_t ch,
                               uint8_t k_line, uint8_t k_48v,
                               uint8_t k_xfmr_sel)
{
    if (k_line != 0u && k_48v != 0u) {
        return -1;
    }
    if (app->cfg.local_hal.relay_write != NULL) {
        if (app->cfg.local_hal.relay_write(app->cfg.local_hal.user, ch,
                                           k_line, k_48v, k_xfmr_sel) != 0) {
            return -1;
        }
    }
    app->local_afe[ch].k_line = k_line;
    app->local_afe[ch].k_48v = k_48v;
    app->local_afe[ch].k_xfmr_sel = k_xfmr_sel;
    return 0;
}

static void local_afe_abort(mixer_ctrl_app_t *app, uint8_t ch, uint8_t status)
{
    app->local_afe[ch].phase = DFAC_SCENE_ERROR_SAFE;
    app->stat_error_safe_entries++;
    emit_app(app, MCA_EVT_AFE_ERROR_SAFE, ch, status,
             app->local_afe[ch].target.epoch_id, -1,
             (uint32_t)DFAC_SCENE_ERROR_SAFE);
}

static void local_afe_step_one(mixer_ctrl_app_t *app, uint8_t ch,
                               uint32_t now_ms)
{
    mca_local_afe_t *a = &app->local_afe[ch];

    while (local_scene_active(a->phase) && time_reached(now_ms, a->deadline_ms)) {
        uint32_t t = a->deadline_ms;

        switch (a->phase) {
        case DFAC_SCENE_FADE_DOWN:
            if (a->k_48v != 0u && a->target.k_48v == 0u) {
                /* S3: open K_48V first, keep K_LINE/K_XFMR frozen during discharge. */
                if (local_commit_relays(app, ch, a->k_line, 0u,
                                        a->k_xfmr_sel) != 0) {
                    local_afe_abort(app, ch, (uint8_t)DFAC_ERR_HW);
                    return;
                }
                a->phase = DFAC_SCENE_PHANTOM_DISCHARGE;
                a->deadline_ms = t + app->cfg.dfac_cfg.discharge_ms;
                emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK,
                         a->target.epoch_id, -1, (uint32_t)a->phase);
            } else {
                if (local_commit_relays(app, ch, a->target.k_line,
                                        a->target.k_48v,
                                        a->target.k_xfmr_sel) != 0) {
                    local_afe_abort(app, ch, (uint8_t)DFAC_ERR_HW);
                    return;
                }
                a->phase = DFAC_SCENE_RELAY_SETTLE;
                a->deadline_ms = t + app->cfg.dfac_cfg.relay_settle_ms;
                emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK,
                         a->target.epoch_id, -1, (uint32_t)a->phase);
            }
            break;

        case DFAC_SCENE_PHANTOM_DISCHARGE:
            if (local_commit_relays(app, ch, a->target.k_line, 0u,
                                    a->target.k_xfmr_sel) != 0) {
                local_afe_abort(app, ch, (uint8_t)DFAC_ERR_HW);
                return;
            }
            a->phase = DFAC_SCENE_RELAY_SETTLE;
            a->deadline_ms = t + app->cfg.dfac_cfg.relay_settle_ms;
            emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK,
                     a->target.epoch_id, -1, (uint32_t)a->phase);
            break;

        case DFAC_SCENE_RELAY_SETTLE:
            if (app->cfg.local_hal.gain_write != NULL) {
                if (app->cfg.local_hal.gain_write(app->cfg.local_hal.user, ch,
                                                  a->target.preamp_gain_db_x10) != 0) {
                    local_afe_abort(app, ch, (uint8_t)DFAC_ERR_HW);
                    return;
                }
            }
            a->gain_db_x10 = a->target.preamp_gain_db_x10;
            a->phase = DFAC_SCENE_APPLY_GAIN;
            a->deadline_ms = t;
            break;

        case DFAC_SCENE_APPLY_GAIN:
            if (app->cfg.local_hal.mute != NULL) {
                (void)app->cfg.local_hal.mute(app->cfg.local_hal.user, ch, 0u);
            }
            a->muted = 0u;
            a->phase = DFAC_SCENE_FADE_UP;
            a->deadline_ms = t + app->cfg.dfac_cfg.fade_up_ms;
            emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK,
                     a->target.epoch_id, -1, (uint32_t)a->phase);
            break;

        case DFAC_SCENE_FADE_UP:
            a->phase = DFAC_SCENE_IDLE;
            emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK,
                     a->target.epoch_id, -1, (uint32_t)a->phase);
            break;

        default:
            return;
        }
    }
}

static void afe_step_all(mixer_ctrl_app_t *app, uint32_t now_ms)
{
    uint8_t ch;

    for (ch = 0u; ch < app->cfg.local_channel_count; ch++) {
        local_afe_step_one(app, ch, now_ms);
    }
    for (ch = 0u; ch < MCA_REMOTE_CH_COUNT; ch++) {
        mca_remote_guard_t *g = &app->remote_guard[ch];
        if (g->discharge_active != 0u &&
            time_reached(now_ms, g->discharge_deadline_ms)) {
            g->discharge_active = 0u;
        }
        if (g->busy_active != 0u &&
            time_reached(now_ms, g->busy_deadline_ms)) {
            g->busy_active = 0u;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Periodic heartbeat & SAP/SDP announcers                             */
/* ------------------------------------------------------------------ */
mca_status_t mixer_ctrl_send_heartbeat(mixer_ctrl_app_t *app)
{
    uint32_t now_ms;
    uint8_t role;
    uint8_t state_bits;
    dfac_status_t st;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    now_ms = read_now_ms(app);
    role = (app->cfg.unit_id == 0u) ? (uint8_t)DFAC_ROLE_MASTER
                                    : (uint8_t)DFAC_ROLE_WORKER;
    state_bits = 0u;
    if (app->cfg.ptp_locked != 0u) {
        state_bits |= DFAC_HB_PTP_LOCK;
    }
    if (mixer_ctrl_any_error_safe(app)) {
        state_bits |= DFAC_HB_SAFE_FALLBACK;
    }
    st = dfac_send_heartbeat(&app->dfac, app->cfg.remote_unit_id, role,
                             state_bits, app->cfg.boot_id,
                             app->dfac.current_epoch, now_ms);
    if (st != DFAC_OK) {
        return MCA_ERR_DFAC;
    }
    app->hb_sent_once = 1u;
    app->last_hb_tx_ms = now_ms;
    app->stat_dfac_hb_tx++;
    return MCA_OK;
}

static void sap_step(mixer_ctrl_app_t *app, uint32_t now_ms)
{
    uint8_t evicted;

    evicted = aes67_dir_tick(&app->sap_dir, now_ms);
    if (evicted != 0u) {
        app->stat_sap_expired += (uint32_t)evicted;
        emit_app(app, MCA_EVT_SAP_EXPIRED, 0u, (uint8_t)MCA_OK, 0u, -1,
                 (uint32_t)evicted);
    }

    if (app->sap_announce_enabled == 0u) {
        return;
    }
    if (app->sap_announced_once != 0u &&
        (uint32_t)(now_ms - app->last_sap_tx_ms) < app->sap_interval_ms) {
        return;
    }
    if (app->transport.udp_send(app->transport.user, MCA_SAP_MCAST_IP,
                                (uint16_t)SAP_UDP_PORT,
                                (uint8_t)DFAC_UNIT_BROADCAST,
                                app->sap_tx_frame, app->sap_tx_len) == 0) {
        app->sap_announced_once = 1u;
        app->last_sap_tx_ms = now_ms;
        app->stat_sap_tx_ok++;
    } else {
        app->stat_sap_tx_err++;
        emit_app(app, MCA_EVT_SAP_TX_ERR, 0u, (uint8_t)MCA_ERR_SAP,
                 app->sap_msg_id_hash, -1, app->stat_sap_tx_err);
    }
}

/* ------------------------------------------------------------------ */
/* Main tick & UDP demux                                               */
/* ------------------------------------------------------------------ */
void mixer_ctrl_tick(mixer_ctrl_app_t *app)
{
    uint32_t now_ms;

    if (app == NULL) {
        return;
    }
    now_ms = read_now_ms(app);
    app->stat_ticks++;

    afe_step_all(app, now_ms);
    dfac_tick(&app->dfac, now_ms);

    if (app->hb_sent_once == 0u ||
        (uint32_t)(now_ms - app->last_hb_tx_ms) >=
            (uint32_t)app->cfg.dfac_hb_interval_ms) {
        (void)mixer_ctrl_send_heartbeat(app);
    }

    spi_step(app, now_ms);
    sap_step(app, now_ms);
}

mca_status_t mixer_ctrl_rx_udp(mixer_ctrl_app_t *app, uint32_t src_ip,
                               uint16_t dst_port, const uint8_t *data,
                               size_t len)
{
    uint32_t now_ms;

    (void)src_ip;
    if (app == NULL || data == NULL) {
        return MCA_ERR_NULL;
    }
    now_ms = read_now_ms(app);

    if (dst_port == (uint16_t)DFAC_UDP_PORT) {
        dfac_rx_result_t res;
        dfac_status_t st = dfac_rx(&app->dfac, data, len, now_ms, &res);
        if (st == DFAC_OK || st == DFAC_ST_DUPLICATE || st == DFAC_ST_STALE ||
            st == DFAC_ST_RESUMED || st == DFAC_ST_NOOP ||
            st == DFAC_ST_INTERLOCK || st == DFAC_ST_IGNORED) {
            return MCA_OK;
        }
        return MCA_ERR_DFAC;
    }

    if (dst_port == (uint16_t)SAP_UDP_PORT) {
        aes67_dir_evt_t evt;
        aes67_status_t st = aes67_dir_rx(&app->sap_dir, data, len, now_ms, &evt);
        if (st != AES67_OK && st != AES67_ST_NOT_FOUND) {
            return MCA_ERR_SAP;
        }
        if (evt.type == AES67_DIR_EVT_ADDED) {
            emit_app(app, MCA_EVT_SAP_ADDED, 0u, (uint8_t)MCA_OK, 0u,
                     evt.slot, 0u);
        } else if (evt.type == AES67_DIR_EVT_REFRESHED) {
            emit_app(app, MCA_EVT_SAP_REFRESHED, 0u, (uint8_t)MCA_OK, 0u,
                     evt.slot, 0u);
        } else if (evt.type == AES67_DIR_EVT_DELETED) {
            emit_app(app, MCA_EVT_SAP_DELETED, 0u, (uint8_t)MCA_OK, 0u,
                     evt.slot, 0u);
        }
        return MCA_OK;
    }

    app->stat_udp_unknown_port++;
    return MCA_ERR_ARG;
}

/* ------------------------------------------------------------------ */
/* Control-surface paging & parameter dispatch                         */
/* ------------------------------------------------------------------ */
mca_status_t mixer_ctrl_set_page(mixer_ctrl_app_t *app, mca_page_t page)
{
    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    if ((unsigned)page >= (unsigned)MCA_PAGE_COUNT) {
        return MCA_ERR_ARG;
    }
    app->active_page = page;
    return MCA_OK;
}

mca_status_t mixer_ctrl_set_strip_bank(mixer_ctrl_app_t *app, uint8_t bank)
{
    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    if (bank >= MCA_STRIP_BANKS) {
        return MCA_ERR_ARG;
    }
    app->strip_bank = bank;
    return MCA_OK;
}

static const char *page_slot_id(mca_page_t page, uint8_t slot_idx,
                                uint8_t local_or_remote_ch_0based)
{
    switch (page) {
    case MCA_PAGE_INPUT:
        if (slot_idx == 0u) return "in.preamp_gain_db";
        if (slot_idx == 1u) return "in.pad";
        if (slot_idx == 2u) return "in.phantom_48v";
        return (local_or_remote_ch_0based < 4u) ? "in.input_select"
                                               : "in.digital_trim_db";
    case MCA_PAGE_EQ:
        if (slot_idx == 0u) return "ui.eq_band_select";
        if (slot_idx == 1u) return "eq.band{band}.f0_hz";
        if (slot_idx == 2u) return "eq.band{band}.gain_db";
        return "eq.band{band}.q";
    case MCA_PAGE_COMP_MAIN:
        if (slot_idx == 0u) return "comp.threshold_db";
        if (slot_idx == 1u) return "comp.ratio";
        if (slot_idx == 2u) return "comp.knee_db";
        return "comp.makeup_db";
    case MCA_PAGE_COMP_BALLISTICS:
        if (slot_idx == 0u) return "comp.attack_ms";
        if (slot_idx == 1u) return "comp.release_ms";
        if (slot_idx == 2u) return "comp.rms_ms";
        return "comp.detector_mode";
    case MCA_PAGE_DELAY_INSERT:
        if (slot_idx == 0u) return "delay.manual_samples";
        if (slot_idx == 1u) return "insert.bypass";
        if (slot_idx == 2u) return "insert.ping";
        return "readout.ping_insert_latency";
    case MCA_PAGE_ROUTING:
        if (slot_idx == 0u) return "route.src_id";
        if (slot_idx == 1u) return "ui.send_select";
        if (slot_idx == 2u) return "route.crosspoint_gain_db";
        return "route.send_tap";
    default:
        return NULL;
    }
}

mca_status_t mixer_ctrl_describe_encoder(const mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         mixer_ctrl_slot_info_t *info)
{
    uint8_t strip_off;
    uint8_t slot_idx;
    uint8_t strip_1based;
    uint8_t ch_idx = 0u;
    int is_remote;
    const char *id;
    const csm_param_t *p;

    if (app == NULL || info == NULL) {
        return MCA_ERR_NULL;
    }
    if (encoder_idx >= MCA_ENCODERS_TOTAL) {
        return MCA_ERR_ARG;
    }
    memset(info, 0, sizeof(*info));

    strip_off = (uint8_t)(encoder_idx / MCA_ENCODERS_PER_STRIP);
    slot_idx = (uint8_t)(encoder_idx % MCA_ENCODERS_PER_STRIP);
    strip_1based = (uint8_t)(app->strip_bank * MCA_STRIPS_VISIBLE +
                             strip_off + 1u);
    is_remote = strip_is_remote(app, strip_1based, &ch_idx);

    id = page_slot_id(app->active_page, slot_idx, ch_idx);
    p = csm_find_id(id);

    info->encoder_idx = encoder_idx;
    info->strip_1based = strip_1based;
    info->slot_idx = slot_idx;
    info->is_remote = (uint8_t)(is_remote ? 1u : 0u);
    info->param_id = id;
    info->param = p;
    if (id != NULL &&
        (strcmp(id, "ui.eq_band_select") == 0 ||
         strcmp(id, "ui.send_select") == 0)) {
        info->is_ui_selector = 1u;
    } else if (p == NULL) {
        info->is_unmapped = 1u;
    } else if ((p->flags & CSM_F_UNCONTRACTED) != 0u) {
        info->is_uncontracted = 1u;
    }
    if (app->active_page == MCA_PAGE_INPUT) {
        info->ui_label = mixer_ctrl_ui_afe_label(app, strip_1based);
    }
    return MCA_OK;
}

/* ------------------------------------------------------------------ */
/* AFE interlock / discharge guard / UI labels                         */
/* ------------------------------------------------------------------ */
static void get_current_afe_state(const mixer_ctrl_app_t *app, int is_remote,
                                  uint8_t ch, unsigned *pad_ord,
                                  unsigned *phantom_ord, unsigned *sel_ord,
                                  double *gain_db)
{
    if (!is_remote) {
        const mca_local_afe_t *a = &app->local_afe[ch];
        *pad_ord = (unsigned)a->k_line;
        *phantom_ord = (unsigned)a->k_48v;
        *sel_ord = (unsigned)a->k_xfmr_sel;
        *gain_db = (double)a->gain_db_x10 / 10.0;
        return;
    }
    if (app->remote_guard[ch].has_pending_desired != 0u) {
        *pad_ord = (unsigned)app->remote_guard[ch].pending_k_line;
        *phantom_ord = (unsigned)app->remote_guard[ch].pending_k_48v;
        *sel_ord = (unsigned)app->remote_guard[ch].pending_k_xfmr_sel;
        *gain_db = (double)app->remote_guard[ch].pending_gain_db_x10 / 10.0;
    } else {
        const dfac_scene_t *c = &app->bridge.ch[ch].committed;
        *pad_ord = (unsigned)c->k_line;
        *phantom_ord = (unsigned)c->k_48v;
        *sel_ord = (unsigned)c->k_xfmr_sel;
        *gain_db = (double)c->preamp_gain_db_x10 / 10.0;
    }
}

mca_status_t mixer_ctrl_set_afe(mixer_ctrl_app_t *app, uint8_t strip_1based,
                                unsigned pad_ord, unsigned phantom_ord,
                                unsigned input_sel_ord, double gain_db,
                                uint32_t epoch_id, uint32_t *seq_out)
{
    uint8_t ch = 0u;
    int is_remote;
    uint32_t now_ms;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    if (strip_1based < 1u || strip_1based > MCA_STRIPS_TOTAL ||
        input_sel_ord > 2u) {
        return MCA_ERR_ARG;
    }
    /* Always enforce K_LINE=1 / K_48V=1 hardware interlock first. */
    if (!csm_afe_interlock_ok(pad_ord, phantom_ord)) {
        app->stat_interlock_rejects++;
        return MCA_ERR_INTERLOCK;
    }

    is_remote = strip_is_remote(app, strip_1based, &ch);
    if (input_sel_ord != 0u) {
        const csm_param_t *p_sel = csm_find_id("in.input_select");
        if (p_sel == NULL ||
            csm_instance_ok(p_sel, CSM_SCOPE_CHANNEL_STRIP,
                            (unsigned)ch + 1u, 0u) != CSM_OK) {
            return MCA_ERR_CSM;
        }
    }

    now_ms = read_now_ms(app);

    if (!is_remote) {
        const csm_param_t *p_gain = csm_find_id("in.preamp_gain_db");
        double q_gain = 0.0;
        long long gx10;
        mca_local_afe_t *a = &app->local_afe[ch];

        /* Reject changes during an active local or DFAC-driven transition. */
        if (a->phase == DFAC_SCENE_PHANTOM_DISCHARGE ||
            (app->dfac.scene.phase == DFAC_SCENE_PHANTOM_DISCHARGE &&
             app->dfac.scene.channel == ch)) {
            app->stat_discharge_rejects++;
            return MCA_ERR_DISCHARGE_BUSY;
        }
        if (local_scene_active(a->phase) ||
            (local_scene_active(app->dfac.scene.phase) &&
             app->dfac.scene.channel == ch)) {
            return MCA_ERR_BUSY;
        }
        if (p_gain == NULL || csm_quantize(p_gain, gain_db, &q_gain) != CSM_OK) {
            return MCA_ERR_CSM;
        }
        gx10 = (long long)floor(q_gain * 10.0 + 0.5);
        if (gx10 < (long long)DFAC_GAIN_MIN_X10) {
            gx10 = (long long)DFAC_GAIN_MIN_X10;
        }
        if (gx10 > (long long)DFAC_GAIN_MAX_X10) {
            gx10 = (long long)DFAC_GAIN_MAX_X10;
        }

        memset(&a->target, 0, sizeof(a->target));
        a->target.channel = ch;
        a->target.k_line = (pad_ord == 1u) ? 1u : 0u;
        a->target.k_48v = (phantom_ord == 1u) ? 1u : 0u;
        a->target.k_xfmr_sel = (uint8_t)input_sel_ord;
        a->target.preamp_gain_db_x10 = (int16_t)gx10;
        a->target.epoch_id = epoch_id;
        a->phase = DFAC_SCENE_FADE_DOWN;
        a->deadline_ms = now_ms + app->cfg.dfac_cfg.fade_down_ms;
        if (app->cfg.local_hal.mute != NULL) {
            (void)app->cfg.local_hal.mute(app->cfg.local_hal.user, ch, 1u);
        }
        a->muted = 1u;
        emit_app(app, MCA_EVT_AFE_STATE, ch, (uint8_t)MCA_OK, epoch_id, -1,
                 (uint32_t)a->phase);
        if (seq_out != NULL) {
            *seq_out = epoch_id;
        }
        return MCA_OK;
    }

    /* Remote Unit B strip via ctrl_dfac_bridge / UDP 0xDFAC. */
    {
        mca_remote_guard_t *g = &app->remote_guard[ch];
        unsigned cur_pad = 0u, cur_48v = 0u, cur_sel = 0u;
        double cur_gain = 0.0;
        cdfac_status_t bst;
        uint32_t seq = 0u;

        if (g->discharge_active != 0u) {
            app->stat_discharge_rejects++;
            return MCA_ERR_DISCHARGE_BUSY;
        }
        if (g->busy_active != 0u || app->bridge.ch[ch].has_pending != 0u) {
            return MCA_ERR_BUSY;
        }

        get_current_afe_state(app, 1, ch, &cur_pad, &cur_48v, &cur_sel,
                              &cur_gain);

        bst = cdfac_request_remote_afe(&app->bridge, ch, pad_ord, phantom_ord,
                                       input_sel_ord, gain_db, epoch_id,
                                       now_ms, &seq);
        if (bst != CDFAC_OK) {
            if (bst == CDFAC_ERR_INTERLOCK) {
                app->stat_interlock_rejects++;
                return MCA_ERR_INTERLOCK;
            }
            if (bst == CDFAC_ERR_BUSY) {
                return MCA_ERR_BUSY;
            }
            if (bst == CDFAC_ERR_CSM) {
                return MCA_ERR_CSM;
            }
            return MCA_ERR_DFAC;
        }

        g->has_pending_desired = 1u;
        g->pending_k_line = app->bridge.ch[ch].pending_scene.k_line;
        g->pending_k_48v = app->bridge.ch[ch].pending_scene.k_48v;
        g->pending_k_xfmr_sel = app->bridge.ch[ch].pending_scene.k_xfmr_sel;
        g->pending_gain_db_x10 =
            app->bridge.ch[ch].pending_scene.preamp_gain_db_x10;
        if (cur_48v != 0u && phantom_ord == 0u) {
            g->discharge_active = 1u;
            g->discharge_deadline_ms = now_ms +
                                       app->cfg.dfac_cfg.fade_down_ms +
                                       app->cfg.dfac_cfg.discharge_ms;
            g->busy_active = 1u;
            g->busy_deadline_ms = g->discharge_deadline_ms +
                                  app->cfg.dfac_cfg.relay_settle_ms +
                                  app->cfg.dfac_cfg.fade_up_ms;
        } else {
            g->busy_active = 1u;
            g->busy_deadline_ms = now_ms +
                                  app->cfg.dfac_cfg.fade_down_ms +
                                  app->cfg.dfac_cfg.relay_settle_ms +
                                  app->cfg.dfac_cfg.fade_up_ms;
        }
        if (seq_out != NULL) {
            *seq_out = seq;
        }
        return MCA_OK;
    }
}

const char *mixer_ctrl_ui_afe_label(const mixer_ctrl_app_t *app,
                                    uint8_t strip_1based)
{
    uint8_t ch = 0u;

    if (app == NULL || strip_1based < 1u || strip_1based > MCA_STRIPS_TOTAL) {
        return "INVALID";
    }
    if (!strip_is_remote(app, strip_1based, &ch)) {
        dfac_scene_phase_t ph = app->local_afe[ch].phase;
        unsigned ord = 0u;

        if (ph == DFAC_SCENE_ERROR_SAFE ||
            (app->dfac.scene.phase == DFAC_SCENE_ERROR_SAFE &&
             app->dfac.scene.channel == ch)) {
            return "ERROR_SAFE";
        }
        if (!local_scene_active(ph) && local_scene_active(app->dfac.scene.phase) &&
            app->dfac.scene.channel == ch) {
            ph = app->dfac.scene.phase;
        }
        if (cdfac_phase_to_csm_afe_ord(ph, &ord) == CDFAC_OK &&
            ord < (unsigned)csm_afe_sequence.count &&
            csm_afe_sequence.labels[ord] != NULL) {
            return csm_afe_sequence.labels[ord];
        }
        return "LOCAL_OK";
    }
    {
        dfac_scene_phase_t rph = DFAC_SCENE_IDLE;
        if (app->remote_guard[ch].discharge_active != 0u) {
            rph = DFAC_SCENE_PHANTOM_DISCHARGE;
        } else if (app->remote_guard[ch].busy_active != 0u) {
            rph = DFAC_SCENE_RELAY_SETTLE;
        }
        return cdfac_ui_state_label(&app->bridge, ch, rph);
    }
}

int mixer_ctrl_is_error_safe(const mixer_ctrl_app_t *app, uint8_t strip_1based)
{
    uint8_t ch = 0u;

    if (app == NULL || strip_1based < 1u || strip_1based > MCA_STRIPS_TOTAL) {
        return 0;
    }
    if (!strip_is_remote(app, strip_1based, &ch)) {
        return (app->local_afe[ch].phase == DFAC_SCENE_ERROR_SAFE ||
                (app->dfac.scene.phase == DFAC_SCENE_ERROR_SAFE &&
                 app->dfac.scene.channel == ch));
    }
    return (app->bridge.ch[ch].confirm_state == CDFAC_ERROR_SAFE);
}

int mixer_ctrl_any_error_safe(const mixer_ctrl_app_t *app)
{
    uint8_t ch;

    if (app == NULL) {
        return 0;
    }
    if (app->dfac.scene.phase == DFAC_SCENE_ERROR_SAFE) {
        return 1;
    }
    for (ch = 0u; ch < app->cfg.local_channel_count; ch++) {
        if (app->local_afe[ch].phase == DFAC_SCENE_ERROR_SAFE) {
            return 1;
        }
    }
    for (ch = 0u; ch < MCA_REMOTE_CH_COUNT; ch++) {
        if (app->bridge.ch[ch].confirm_state == CDFAC_ERROR_SAFE) {
            return 1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Encoder dispatchers                                                 */
/* ------------------------------------------------------------------ */
static mca_status_t map_csm_status(csm_status_t st)
{
    if (st == CSM_OK) {
        return MCA_OK;
    }
    if (st == CSM_ERR_UNCONTRACTED) {
        return MCA_ERR_UNCONTRACTED;
    }
    if (st == CSM_ERR_NULL) {
        return MCA_ERR_NULL;
    }
    return MCA_ERR_CSM;
}

mca_status_t mixer_ctrl_encoder_set_number(mixer_ctrl_app_t *app,
                                           uint8_t encoder_idx,
                                           double value,
                                           double *applied_out)
{
    mixer_ctrl_slot_info_t info;
    mca_status_t st;
    uint8_t strip0;
    unsigned band = 0u;
    uint32_t words[2];
    double applied = 0.0;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    st = mixer_ctrl_describe_encoder(app, encoder_idx, &info);
    if (st != MCA_OK) {
        return st;
    }
    strip0 = (uint8_t)(info.strip_1based - 1u);

    if (info.is_ui_selector != 0u) {
        if (isnan(value) || isinf(value)) {
            return MCA_ERR_ARG;
        }
        if (strcmp(info.param_id, "ui.eq_band_select") == 0) {
            long b = (long)floor(value + 0.5);
            if (b < 1L) b = 1L;
            if (b > (long)csm_eq_band_count(CSM_SCOPE_CHANNEL_STRIP)) {
                b = (long)csm_eq_band_count(CSM_SCOPE_CHANNEL_STRIP);
            }
            app->eq_band[strip0] = (uint8_t)b;
            if (applied_out != NULL) *applied_out = (double)b;
            return MCA_OK;
        }
        if (strcmp(info.param_id, "ui.send_select") == 0) {
            long s = (long)floor(value + 0.5);
            if (s < 1L) s = 1L;
            if (s > (long)csm_scope_count(CSM_SCOPE_MIX_BUS)) {
                s = (long)csm_scope_count(CSM_SCOPE_MIX_BUS);
            }
            app->send_sel[strip0] = (uint8_t)s;
            if (applied_out != NULL) *applied_out = (double)s;
            return MCA_OK;
        }
    }
    if (info.is_unmapped != 0u) {
        return MCA_ERR_UNSUPPORTED;
    }
    if (info.is_uncontracted != 0u) {
        return MCA_ERR_UNCONTRACTED;
    }
    if (info.param == NULL) {
        return MCA_ERR_CSM;
    }

    if (strcmp(info.param_id, "in.preamp_gain_db") == 0) {
        uint8_t ch = 0u;
        int is_remote = strip_is_remote(app, info.strip_1based, &ch);
        unsigned pad = 0u, ph = 0u, sel = 0u;
        double cur_gain = 0.0;
        uint32_t next_ep = app->dfac.current_epoch + 1u;

        get_current_afe_state(app, is_remote, ch, &pad, &ph, &sel, &cur_gain);
        st = mixer_ctrl_set_afe(app, info.strip_1based, pad, ph, sel, value,
                                next_ep, NULL);
        if (st == MCA_OK && applied_out != NULL) {
            (void)csm_quantize(info.param, value, applied_out);
        }
        return st;
    }

    if (strstr(info.param_id, "{band}") != NULL) {
        band = (unsigned)app->eq_band[strip0];
    }

    if (info.is_remote != 0u) {
        uint8_t rch = 0u;
        cdfac_status_t bst;
        (void)strip_is_remote(app, info.strip_1based, &rch);
        bst = cdfac_send_remote_param(&app->bridge, info.param_id,
                                      CSM_SCOPE_CHANNEL_STRIP,
                                      (unsigned)rch + 1u, band, value,
                                      read_now_ms(app), NULL, &applied);
        if (bst != CDFAC_OK) {
            return (bst == CDFAC_ERR_CSM) ? MCA_ERR_CSM : MCA_ERR_DFAC;
        }
        if (applied_out != NULL) {
            *applied_out = applied;
        }
        return MCA_OK;
    }

    {
        csm_status_t cst = csm_encode_number(info.param,
                                             CSM_SCOPE_CHANNEL_STRIP,
                                             (unsigned)info.strip_1based, band,
                                             value, words, &applied);
        if (cst != CSM_OK) {
            return map_csm_status(cst);
        }
        st = spi_stage_param_words(app, words);
        if (st == MCA_OK && applied_out != NULL) {
            *applied_out = applied;
        }
        return st;
    }
}

mca_status_t mixer_ctrl_encoder_set_enum(mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         const char *value)
{
    mixer_ctrl_slot_info_t info;
    mca_status_t st;
    unsigned ord = 0u;
    uint32_t words[2];

    if (app == NULL || value == NULL) {
        return MCA_ERR_NULL;
    }
    st = mixer_ctrl_describe_encoder(app, encoder_idx, &info);
    if (st != MCA_OK) {
        return st;
    }
    if (info.is_unmapped != 0u) {
        return MCA_ERR_UNSUPPORTED;
    }
    if (info.param == NULL) {
        return MCA_ERR_CSM;
    }
    if (csm_enum_ordinal(info.param, value, &ord) != CSM_OK) {
        return MCA_ERR_CSM;
    }

    if (strcmp(info.param_id, "in.pad") == 0 ||
        strcmp(info.param_id, "in.phantom_48v") == 0 ||
        strcmp(info.param_id, "in.input_select") == 0) {
        uint8_t ch = 0u;
        int is_remote = strip_is_remote(app, info.strip_1based, &ch);
        unsigned pad = 0u, ph = 0u, sel = 0u;
        double gain_db = 0.0;
        uint32_t next_ep = app->dfac.current_epoch + 1u;

        get_current_afe_state(app, is_remote, ch, &pad, &ph, &sel, &gain_db);
        if (strcmp(info.param_id, "in.pad") == 0) {
            pad = ord;
        } else if (strcmp(info.param_id, "in.phantom_48v") == 0) {
            ph = ord;
        } else {
            sel = ord;
        }
        return mixer_ctrl_set_afe(app, info.strip_1based, pad, ph, sel,
                                  gain_db, next_ep, NULL);
    }

    if (info.is_remote != 0u) {
        /* Non-AFE enum remote forwarding uses DFAC_MSG_PARAM_SET. */
        uint8_t rch = 0u;
        uint8_t pl[DFAC_PARAM_BYTES];
        dfac_status_t dst;

        (void)strip_is_remote(app, info.strip_1based, &rch);
        pl[0] = (uint8_t)(info.param->num_id >> 8);
        pl[1] = (uint8_t)(info.param->num_id & 0xFFu);
        pl[2] = (uint8_t)(rch + 1u);
        pl[3] = (uint8_t)(CSM_SCOPE_CHANNEL_STRIP << 4);
        pl[4] = 0u;
        pl[5] = 0u;
        pl[6] = 0u;
        pl[7] = (uint8_t)ord;
        dst = dfac_tx_enqueue(&app->dfac, (uint8_t)DFAC_MSG_PARAM_SET,
                              DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16,
                              app->cfg.remote_unit_id, pl, DFAC_PARAM_BYTES,
                              read_now_ms(app), NULL);
        return (dst == DFAC_OK) ? MCA_OK : MCA_ERR_DFAC;
    }

    {
        csm_status_t cst = csm_encode_enum(info.param, CSM_SCOPE_CHANNEL_STRIP,
                                           (unsigned)info.strip_1based, 0u,
                                           value, words);
        if (cst != CSM_OK) {
            return map_csm_status(cst);
        }
        return spi_stage_param_words(app, words);
    }
}

mca_status_t mixer_ctrl_encoder_set_bool(mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         int value)
{
    mixer_ctrl_slot_info_t info;
    mca_status_t st;
    uint32_t words[2];
    csm_status_t cst;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    st = mixer_ctrl_describe_encoder(app, encoder_idx, &info);
    if (st != MCA_OK) {
        return st;
    }
    if (info.is_unmapped != 0u) {
        return MCA_ERR_UNSUPPORTED;
    }
    if (info.param == NULL) {
        return MCA_ERR_CSM;
    }
    cst = csm_encode_bool(info.param, CSM_SCOPE_CHANNEL_STRIP,
                          (unsigned)info.strip_1based, 0u, value, words);
    if (cst != CSM_OK) {
        return map_csm_status(cst);
    }
    return spi_stage_param_words(app, words);
}

/* ------------------------------------------------------------------ */
/* AES67 SAP/SDP announcement & peer discovery                         */
/* ------------------------------------------------------------------ */
mca_status_t mixer_ctrl_sap_configure(mixer_ctrl_app_t *app,
                                      const aes67_sdp_t *sdp,
                                      uint32_t announce_interval_ms)
{
    char sdp_text[AES67_SDP_MAX_TEXT];
    size_t sdp_len = 0u;
    uint16_t hash;
    size_t pkt_len = 0u;
    aes67_status_t st;

    if (app == NULL || sdp == NULL) {
        return MCA_ERR_NULL;
    }
    st = aes67_sdp_encode(sdp, sdp_text, sizeof(sdp_text), &sdp_len);
    if (st != AES67_OK) {
        return MCA_ERR_SAP;
    }
    hash = aes67_sap_hash(sdp_text, sdp_len);
    st = aes67_sap_encode((uint8_t)AES67_SAP_ANNOUNCE, hash, sdp->origin_ip,
                          sdp_text, sdp_len, app->sap_tx_frame,
                          sizeof(app->sap_tx_frame), &pkt_len);
    if (st != AES67_OK) {
        return MCA_ERR_SAP;
    }
    app->local_sdp = *sdp;
    app->sap_msg_id_hash = hash;
    app->sap_tx_len = pkt_len;
    app->sap_interval_ms = (announce_interval_ms == 0u)
                               ? (uint32_t)SAP_ANNOUNCE_INTERVAL_MS
                               : announce_interval_ms;
    app->sap_announce_enabled = 1u;
    app->sap_announced_once = 0u;
    return MCA_OK;
}

mca_status_t mixer_ctrl_sap_withdraw(mixer_ctrl_app_t *app)
{
    char sdp_text[AES67_SDP_MAX_TEXT];
    size_t sdp_len = 0u;
    uint8_t del_pkt[AES67_SAP_MAX_PACKET];
    size_t del_len = 0u;
    aes67_status_t st;

    if (app == NULL) {
        return MCA_ERR_NULL;
    }
    if (app->sap_tx_len == 0u) {
        return MCA_ERR_ARG;
    }
    st = aes67_sdp_encode(&app->local_sdp, sdp_text, sizeof(sdp_text),
                          &sdp_len);
    if (st != AES67_OK) {
        return MCA_ERR_SAP;
    }
    st = aes67_sap_encode((uint8_t)AES67_SAP_DELETE, app->sap_msg_id_hash,
                          app->local_sdp.origin_ip, sdp_text, sdp_len,
                          del_pkt, sizeof(del_pkt), &del_len);
    if (st != AES67_OK) {
        return MCA_ERR_SAP;
    }
    app->sap_announce_enabled = 0u;
    if (app->transport.udp_send(app->transport.user, MCA_SAP_MCAST_IP,
                                (uint16_t)SAP_UDP_PORT,
                                (uint8_t)DFAC_UNIT_BROADCAST,
                                del_pkt, del_len) != 0) {
        app->stat_sap_tx_err++;
        return MCA_ERR_SAP;
    }
    return MCA_OK;
}

int mixer_ctrl_sap_peer_count(const mixer_ctrl_app_t *app)
{
    if (app == NULL) {
        return 0;
    }
    return aes67_dir_count(&app->sap_dir);
}

const aes67_stream_t *mixer_ctrl_sap_find_peer(const mixer_ctrl_app_t *app,
                                               uint32_t origin_ip,
                                               uint16_t msg_id_hash)
{
    if (app == NULL) {
        return NULL;
    }
    return aes67_dir_find(&app->sap_dir, origin_ip, msg_id_hash);
}
