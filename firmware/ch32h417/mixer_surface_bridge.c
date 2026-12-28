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
    msb->desc_base = DFL_M3A_DESC_BASE;
    msb->target = DFL_TARGET_M3A_SYSTEM_TOP;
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
        msb->scene_dsp[slot] = msb->dsp;
        msb->scene_valid[slot] = 1u;
    }
    return st;
}

static int telemetry(mixer_ctrl_app_t *app, uint8_t addr, uint32_t *word)
{
    uint8_t tx[9] = {0}, rx[9] = {0};
    return dfl_build_telem_read(addr, app->cfg.spi_bank_words, tx) == DFL_OK &&
           app->transport.spi_xfer(app->transport.user, tx, rx, sizeof(tx)) == 0 &&
           fpga_spi_parse_read(rx, sizeof(rx), word, 1u) == FPGA_SPI_OK;
}

dcg_status_t msb_probe_console(mixer_surface_bridge_t *msb, mixer_ctrl_app_t *app,
                               uint16_t port, uint32_t fs_hz)
{
    dcg_caps_t caps = dcg_caps_v1_pilot();
    dfl_top_caps_t top;
    dfl_pdc_caps_t pdc;
    uint32_t w, desc, ports = 0;
    dcg_status_t st;
    if (!msb || !app || !app->transport.spi_xfer) return DCG_ERR_NULL;
    if (app->spi.state != MCA_SPI_IDLE || app->spi.valid_mask ||
        app->spi.epoch_dirty || app->spi.explicit_commit_pending) return DCG_ERR_BOUNDS;
    if (!telemetry(app, DFL_SPI_REG_TOP_CAPS, &w) ||
        dfl_decode_top_caps(w, &top) != DFL_OK ||
        !telemetry(app, DFL_SPI_REG_TOP_PDC_CAPS, &w) ||
        dfl_decode_pdc_caps(w, &pdc) != DFL_OK ||
        !telemetry(app, DFL_SPI_REG_DESC_CAPS, &desc)) return DCG_ERR_PROTO;
    if (pdc.abi_version != DFL_TOP_ABI_VERSION || pdc.num_regs != app->cfg.spi_bank_words ||
        (desc & 0xffff00f1u) != 1u || (desc >> 8) < 3u ||
        (desc >> 8) + 2u > pdc.num_regs) return DCG_ERR_ARG;
    if (desc & 8u) {
        if (!telemetry(app, DFL_SPI_REG_PATCH_CAPS, &ports)) return DCG_ERR_PROTO;
        for (unsigned i = 0; i < 4; ++i) {
            uint8_t count = (uint8_t)(ports >> (8u*i));
            if (!count || count > 32u) return DCG_ERR_ARG;
        }
    }
    caps.strip_count = top.n_strips;
    caps.bus_count = top.n_buses;
    caps.pdc_max_samples = pdc.pdc_max_delay;
    st = msb_init_console(msb, app, &caps, port, fs_hz, top.n_main, top.n_matrix);
    if (st != DCG_OK) return st;
    msb->desc_base = (uint8_t)(desc >> 8);
    msb->previous_pairs = (pdc.num_regs - msb->desc_base) / 2u;
    msb->mask_features = (uint8_t)(desc & 14u);
    for (unsigned i = 0; i < 4; ++i) msb->ports[i] = (uint8_t)(ports >> (8u*i));
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned j = 0; j < 32; ++j) msb->dsp.patch[i][j] = 256u;
    msb->target = DFL_TARGET_CONSOLE_WIDE;
    return DCG_OK;
}

dcg_status_t msb_init_console(mixer_surface_bridge_t *msb, mixer_ctrl_app_t *app,
                              const dcg_caps_t *caps, uint16_t port, uint32_t fs_hz,
                              uint8_t mains, uint8_t matrices)
{
    msb_channel_t initial;
    uint32_t word;
    unsigned i, b;
    dcg_status_t st;
    if (!msb || !app || !caps) return DCG_ERR_NULL;
    if (app->spi.state != MCA_SPI_IDLE || app->spi.valid_mask ||
        app->spi.epoch_dirty || app->spi.explicit_commit_pending) return DCG_ERR_BOUNDS;
    if (!mains || mains > 2u || !matrices || matrices > 8u) return DCG_ERR_ARG;
    if (fs_hz != 48000u && fs_hz != 96000u) return DCG_ERR_ARG;
    st = msb_init(msb, app, caps, port);
    if (st != DCG_OK) return st;
    for (i = 0; i < 4; ++i) {
        if (csm_default_word(csm_find_num(0x0201u + i), &word) != CSM_OK)
            return DCG_ERR_ARG;
        for (b = 0; b < 5; ++b) initial.eq[b][i] = (int32_t)word;
    }
    for (i = 0; i < 8; ++i) {
        if (csm_default_word(csm_find_num(0x0301u + i), &word) != CSM_OK)
            return DCG_ERR_ARG;
        initial.comp[i] = (int32_t)word;
    }
    for (i = 0; i < DCG_MAX_STRIPS; ++i) msb->dsp.strip[i] = msb->dsp.bus[i] = initial;
    msb->dsp.main = initial;
    /* Clear even the unused pairs on the first bank transaction. */
    msb->previous_pairs = (app->cfg.spi_bank_words - msb->desc_base) / 2u;
    app->spi.console_owned = 1u;
    msb->target = DFL_TARGET_MIXER_FPGA_TOP;
    msb->mains = mains;
    msb->matrices = matrices;
    msb->fs_hz = fs_hz;
    return DCG_OK;
}

/* ACK confirms admission, not application. Serialize complete descriptor images. */
static dcg_status_t enqueue(mixer_surface_bridge_t *msb, const dfl_batch_t *batch,
                            uint16_t epoch)
{
    mixer_ctrl_app_t *app = msb->app;
    uint32_t words[DFL_M3A_MAX_DESC * 2u] = {0};
    uint8_t pairs = batch->count > msb->previous_pairs ? batch->count : msb->previous_pairs;
    uint8_t i;
    if ((unsigned)msb->desc_base + 2u * pairs > app->cfg.spi_bank_words)
        return DCG_ERR_BOUNDS;
    for (i = 0; i < batch->count; ++i) {
        words[2u*i] = batch->desc[i].lo;
        words[2u*i+1u] = batch->desc[i].hi;
    }
    if (app->spi.console_owned) {
        if (mixer_ctrl_spi_console_image(app, msb->desc_base, words, 2u*pairs, epoch)
            != MCA_OK) return DCG_ERR_BOUNDS;
    } else {
        if (app->spi.state != MCA_SPI_IDLE || app->spi.dirty_mask ||
            app->spi.epoch_dirty || app->spi.explicit_commit_pending) return DCG_ERR_BOUNDS;
        for (i = 0; i < pairs; ++i)
            if (mixer_ctrl_spi_stage_pair(app, msb->desc_base + 2u*i, words + 2u*i)
                != MCA_OK) return DCG_ERR_BOUNDS;
        if (mixer_ctrl_spi_set_epoch(app, epoch) != MCA_OK ||
            mixer_ctrl_spi_request_commit(app) != MCA_OK) return DCG_ERR_BOUNDS;
    }
    msb->previous_pairs = batch->count;
    msb->stat_spi_lower_flushes++;
    return DCG_OK;
}

static dfl_status_t lower_lane(dfl_batch_t *batch, const mixer_surface_bridge_t *msb, dfl_stage_t stage,
                                  uint8_t chan, const msb_channel_t *old,
                                  const msb_channel_t *next)
{
    uint8_t b;
    dfl_status_t st;
    for (b = 0; b < 5; ++b) {
        const int32_t *v = next->eq[b];
        if (memcmp(old->eq[b], v, sizeof(next->eq[b])) != 0) {
            dfl_eq_params_t p = {msb->fs_hz, (dfl_eq_ftype_t)v[0], v[1]/10000.0,
                                 v[3]/10000.0, v[2]/10000.0};
            st = dfl_batch_push_eq_band_stage(batch, msb->target,
                                              stage, chan, b, &p);
            if (st != DFL_OK) return st;
        }
    }
    if (memcmp(old->comp, next->comp, sizeof(next->comp)) != 0) {
        const int32_t *v = next->comp;
        dfl_comp_params_t p = {msb->fs_hz, v[0]/10000.0, v[1]/10000.0, v[2]/10000.0,
                               v[3]/10000.0, v[4]/10000.0, v[5]/10000.0,
                               (dfl_comp_det_t)v[7], v[6]/10000.0};
        return dfl_batch_push_comp_stage(batch, msb->target,
                                         stage, chan, &p);
    }
    return DFL_OK;
}

static dfl_status_t lower_channel(dfl_batch_t *batch, const mixer_surface_bridge_t *msb,
                                  dfl_stage_t stage, uint8_t chan,
                                  const msb_channel_t *old, const msb_channel_t *next)
{
    /* Metadata has one main instance. A stereo main owns both physical lanes.
     * The caller discards the whole tentative batch on either lane's failure. */
    if (stage != DFL_STAGE_MAIN) return lower_lane(batch, msb, stage, chan, old, next);
    for (uint8_t i = 0; i < msb->mains; ++i) {
        dfl_status_t st = lower_lane(batch, msb, stage, i, old, next);
        if (st != DFL_OK) return st;
    }
    return DFL_OK;
}

static dcg_status_t apply_bypass(mixer_surface_bridge_t *msb, uint16_t id,
                                 uint8_t scope, uint8_t index, uint32_t value)
{
    uint8_t stage = scope - 1u;
    uint8_t kind = id == 0x0205u ? 0u : id == 0x0309u ? 1u : 2u;
    const uint8_t limits[] = {msb->graph.caps.strip_count, msb->graph.caps.bus_count,
                              1u, msb->matrices};
    uint32_t bit, mask;
    dcg_status_t st;
    dfl_batch_t batch;
    if (!(msb->mask_features & 2u) || stage > DFL_STAGE_MATRIX || index < 1u ||
        index > limits[stage] || value > 1u) return DCG_ERR_ARG;
    bit = stage == DFL_STAGE_MAIN ? (UINT32_C(1) << msb->mains) - 1u :
                                    UINT32_C(1) << (index - 1u);
    mask = (msb->dsp.bypass[stage][kind] & ~bit) | (value ? bit : 0u);
    dfl_batch_reset(&batch);
    if (dfl_batch_push_bypass_mask(&batch, (dfl_stage_t)stage, kind, mask) != DFL_OK)
        return DCG_ERR_ARG;
    msb->candidate = msb->graph;
    st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
    if (st == DCG_OK) {
        msb->dsp.bypass[stage][kind] = mask;
        msb->graph.scene_epoch = msb->candidate.scene_epoch;
    }
    return st;
}

static dcg_status_t lower_delays(mixer_surface_bridge_t *msb, const dcg_ctx_t *graph,
                                 dfl_batch_t *batch)
{
    uint8_t i;
    for (i = 0; i < graph->caps.strip_count; ++i) {
        /* ECO-005 fixed order permits EQ + COMP with the delay omitted.
         * Preserve the manual setting so re-inserting delay restores it. */
        uint16_t delay = graph->strips[i].chain_len == 3u ?
                         graph->strips[i].manual_delay_samples : 0u;
        uint16_t previous = msb->graph.strips[i].chain_len == 3u ?
                            msb->graph.strips[i].manual_delay_samples : 0u;
        if (previous == delay) continue;
        if (!(msb->mask_features & 4u) ||
            dfl_batch_push_strip_delay(batch, i, delay) != DFL_OK) return DCG_ERR_BOUNDS;
    }
    return DCG_OK;
}

void msb_arm_ping(mixer_surface_bridge_t *msb, uint8_t enabled)
{
    if (msb) msb->ping_armed = enabled != 0u;
}

static dcg_status_t apply_ping(mixer_surface_bridge_t *msb, const uint8_t *p, uint16_t epoch)
{
    uint32_t status, flags;
    dfl_batch_t batch;
    uint16_t bit;
    dcg_status_t st;
    /* Only the post-matrix engine has a physical send/return pair. */
    if (!msb->fs_hz || p[2] != CSM_SCOPE_MATRIX || !p[3] || p[3] > msb->matrices ||
        p[4] || p[5] || p[6] || p[7] || p[8] || p[9] > 1u ||
        (p[9] && !msb->ping_armed) || epoch != msb->graph.scene_epoch)
        return DCG_ERR_ARG;
    if (msb->app->spi.state != MCA_SPI_IDLE || msb->app->spi.epoch_dirty ||
        msb->app->spi.dirty_mask || msb->app->spi.explicit_commit_pending)
        return DCG_ERR_BOUNDS;
    bit = (uint16_t)(1u << (p[3] - 1u));
    if (!telemetry(msb->app, DFL_SPI_REG_INS_STATUS, &status) ||
        !telemetry(msb->app, DFL_SPI_REG_PDC_PING_FL0, &flags)) return DCG_ERR_PROTO;
    if ((status & (1u << 9)) || (p[9] && (flags & bit))) return DCG_ERR_BOUNDS;
    dfl_batch_reset(&batch);
    if (dfl_batch_push_pdc_ping_cmd(&batch, p[9] ? bit : 0, p[9] ? 0 : bit,
            dfl_next_oneshot_seq((uint8_t)(status >> 24))) != DFL_OK)
        return DCG_ERR_ARG;
    msb->candidate = msb->graph;
    st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
    if (st == DCG_OK) {
        msb->graph.scene_epoch = msb->candidate.scene_epoch;
        msb->ping_armed = 0u;
    }
    return st;
}

static dcg_status_t apply_patch(mixer_surface_bridge_t *msb, uint16_t id,
                                uint8_t scope, uint8_t index, uint8_t flags, uint32_t raw)
{
    uint8_t port = (uint8_t)(raw >> 8), channel = (uint8_t)raw;
    uint8_t map, slot;
    uint16_t value;
    dfl_batch_t batch;
    dcg_status_t st;
    if (!(msb->mask_features & 8u) || !index || raw > 0xffffu || port >= 4u ||
        channel > msb->ports[port]) return DCG_ERR_ARG;
    if (id == 0x0502u) {
        /* Destination addressed. Unpatch is explicit so a fanout can lose one leg. */
        if (flags > 1u || !channel ||
            (port == 0 ? (scope != CSM_SCOPE_MATRIX || index > msb->matrices) :
                         (scope != CSM_SCOPE_OUTPUT || index > msb->ports[0])))
            return DCG_ERR_ARG;
        map = port + 1u;
        slot = channel - 1u;
        value = flags ? 255u : index - 1u;
    } else {
        if (flags || scope != CSM_SCOPE_CHANNEL_STRIP || index > msb->graph.caps.strip_count)
            return DCG_ERR_ARG;
        slot = index - 1u;
        if (id == 0x0504u) {
            if (raw > 1u) return DCG_ERR_ARG;
            map = 5u;
            value = 1u - raw;
        } else {
            if (!channel && port) return DCG_ERR_ARG;
            map = 0u;
            value = channel ? channel - 1u : 255u;
            for (unsigned i = 0; i < port; ++i) value += msb->ports[i];
        }
    }
    dfl_batch_reset(&batch);
    if (dfl_batch_push_patch(&batch, map, slot, value) != DFL_OK) return DCG_ERR_ARG;
    msb->candidate = msb->graph;
    st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
    if (st == DCG_OK) {
        msb->dsp.patch[map][slot] = value;
        msb->graph.scene_epoch = msb->candidate.scene_epoch;
    }
    return st;
}

static dcg_status_t apply_param(mixer_surface_bridge_t *msb, const uint8_t *p)
{
    uint16_t id = get_be16(p);
    const csm_param_t *meta = csm_find_num(id);
    uint8_t scope = p[2], index = p[3], band = p[4];
    uint32_t raw = ((uint32_t)get_be16(p + 6) << 16) | get_be16(p + 8);
    int32_t value = (int32_t)raw;
    msb_channel_t *old, next;
    dfl_batch_t batch;
    dcg_status_t st;

    if (!band && (id == 0x0501u || id == 0x0502u || id == 0x0504u))
        return apply_patch(msb, id, scope, index, p[5], raw);
    if (id == 0x0401u) {
        if (!(msb->mask_features & 4u) || p[5] || raw % 10000u ||
            raw / 10000u > DCG_MAX_DELAY_SAMPLES ||
            csm_instance_ok(meta, scope, index, band) != CSM_OK) return DCG_ERR_ARG;
        msb->candidate = msb->graph;
        st = dcg_set_manual_delay(&msb->candidate, index - 1u, raw / 10000u);
        if (st != DCG_OK) return st;
        dfl_batch_reset(&batch);
        st = lower_delays(msb, &msb->candidate, &batch);
        if (st != DCG_OK) return st;
        st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
        if (st == DCG_OK) msb->graph = msb->candidate;
        return st;
    }
    if (!p[5] && !band && (id == 0x0205u || id == 0x0309u || id == 0x0402u))
        return apply_bypass(msb, id, scope, index, raw);
    if (!msb->fs_hz || p[5] || index > DCG_MAX_STRIPS ||
        csm_instance_ok(meta, scope, index, band) != CSM_OK ||
        !((id >= 0x0201u && id <= 0x0204u) || (id >= 0x0301u && id <= 0x0308u)))
        return DCG_ERR_ARG;
    if (scope == CSM_SCOPE_CHANNEL_STRIP && index <= msb->graph.caps.strip_count)
        old = &msb->dsp.strip[index - 1u];
    else if (scope == CSM_SCOPE_MIX_BUS && index <= msb->graph.caps.bus_count)
        old = &msb->dsp.bus[index - 1u];
    else if (scope == CSM_SCOPE_MAIN && index == 1u) old = &msb->dsp.main;
    else return DCG_ERR_ARG;
    if (meta->type == CSM_T_ENUM) {
        if (!csm_enum_label(meta, raw)) return DCG_ERR_ARG;
    } else {
        double q;
        uint32_t encoded;
        if (csm_quantize(meta, value / 10000.0, &q) != CSM_OK ||
            csm_value_word(meta, q, &encoded) != CSM_OK || encoded != raw)
            return DCG_ERR_ARG;
    }
    next = *old;
    if (band) next.eq[band - 1u][id - 0x0201u] = value;
    else next.comp[id - 0x0301u] = value;
    dfl_batch_reset(&batch);
    if (lower_channel(&batch, msb, (dfl_stage_t)(scope - 1u),
                      index - 1u, old, &next) != DFL_OK) return DCG_ERR_ARG;
    if (!batch.count) {
        /* A no-op must not turn a pending or faulted update into an ACK. */
        if (msb->app->spi.state != MCA_SPI_IDLE || msb->app->spi.dirty_mask ||
            msb->app->spi.epoch_dirty || msb->app->spi.explicit_commit_pending)
            return DCG_ERR_BOUNDS;
        return DCG_OK;
    }
    msb->candidate = msb->graph;
    st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
    if (st == DCG_OK) {
        *old = next;
        msb->graph.scene_epoch = msb->candidate.scene_epoch;
    }
    return st;
}

static dcg_status_t lower_routes(dfl_batch_t *batch, const mixer_surface_bridge_t *msb, dfl_stage_t stage,
                                  unsigned rows, unsigned cols,
                                  const uint32_t old[rows][cols], const uint32_t next[rows][cols])
{
    uint8_t start = batch->count;
    unsigned i;
    for (i = 0; i < rows * cols; ++i) {
        unsigned r = i / cols, c = i % cols;
        if (old[r][c] == next[r][c]) continue;
        if (dfl_batch_push_route_stage(batch, msb->target, stage,
                r, c, next[r][c]) != DFL_OK) return DCG_ERR_BOUNDS;
    }
    if (batch->count != start &&
        dfl_batch_push_route_commit_stage(batch, msb->target, stage)
            != DFL_OK) return DCG_ERR_BOUNDS;
    return DCG_OK;
}

static dcg_status_t console_route(mixer_surface_bridge_t *msb, const uint8_t *p)
{
    uint8_t src = p[0], dst = p[1];
    uint32_t gain = ((uint32_t)get_be16(p + 4) << 16) | get_be16(p + 6);
    uint32_t *target;
    dfl_stage_t stage;
    dfl_batch_t batch;
    dcg_status_t st;
    if (!msb->fs_hz || gain > DCG_Q230_MAX) return DCG_ERR_ARG;
    if (src >= DCG_MAX_STRIPS && src < DCG_MAX_STRIPS + msb->graph.caps.bus_count &&
        dst >= MSB_MAIN_BASE && dst < MSB_MAIN_BASE + msb->mains) {
        src -= DCG_MAX_STRIPS;
        dst -= MSB_MAIN_BASE;
        target = &msb->dsp.bus_main[src][dst];
        stage = DFL_STAGE_BUS;
    } else if (src >= MSB_MAIN_BASE && src < MSB_MAIN_BASE + msb->mains &&
               dst >= MSB_MATRIX_BASE && dst < MSB_MATRIX_BASE + msb->matrices) {
        src -= MSB_MAIN_BASE;
        dst -= MSB_MATRIX_BASE;
        target = &msb->dsp.main_matrix[src][dst];
        stage = DFL_STAGE_MAIN;
    } else return DCG_ERR_ARG;
    dfl_batch_reset(&batch);
    if (dfl_batch_push_route_stage(&batch, msb->target,
            stage, src, dst, gain) != DFL_OK ||
        dfl_batch_push_route_commit_stage(&batch, msb->target,
            stage) != DFL_OK) return DCG_ERR_BOUNDS;
    msb->candidate = msb->graph;
    st = enqueue(msb, &batch, dcg_commit(&msb->candidate));
    if (st == DCG_OK) {
        *target = gain;
        msb->graph.scene_epoch = msb->candidate.scene_epoch;
    }
    return st;
}

static dcg_status_t stage_routes(mixer_surface_bridge_t *msb, const dcg_ctx_t *graph,
                                 const msb_dsp_t *scene)
{
    dfl_batch_t batch;

    uint8_t src, dst;
    dcg_status_t st;
    dfl_batch_reset(&batch);
    if (lower_delays(msb, graph, &batch) != DCG_OK) return DCG_ERR_BOUNDS;
    if (scene && msb->fs_hz) {
        for (src = 0; src < 6; ++src)
            for (dst = 0; dst < 32; ++dst)
                if (scene->patch[src][dst] != msb->dsp.patch[src][dst] &&
                    dfl_batch_push_patch(&batch, src, dst, scene->patch[src][dst]) != DFL_OK)
                    return DCG_ERR_BOUNDS;
        for (src = 0; src < 4; ++src) {
            for (dst = 0; dst < 3; ++dst) {
                uint32_t mask = scene->bypass[src][dst];
                if (mask != msb->dsp.bypass[src][dst] &&
                    dfl_batch_push_bypass_mask(&batch, (dfl_stage_t)src, dst, mask) != DFL_OK)
                    return DCG_ERR_BOUNDS;
            }
        }
        for (src = 0; src < DCG_MAX_STRIPS; ++src) {
            if (lower_channel(&batch, msb, DFL_STAGE_STRIP, src,
                              &msb->dsp.strip[src], &scene->strip[src]) != DFL_OK ||
                lower_channel(&batch, msb, DFL_STAGE_BUS, src,
                              &msb->dsp.bus[src], &scene->bus[src]) != DFL_OK)
                return DCG_ERR_BOUNDS;
        }
        if (lower_channel(&batch, msb, DFL_STAGE_MAIN, 0,
                          &msb->dsp.main, &scene->main) != DFL_OK) return DCG_ERR_BOUNDS;
    }
    if (scene && (lower_routes(&batch, msb, DFL_STAGE_BUS, DCG_MAX_BUSES, 2, msb->dsp.bus_main,
                                scene->bus_main) != DCG_OK ||
                  lower_routes(&batch, msb, DFL_STAGE_MAIN, 2, 8, msb->dsp.main_matrix,
                                scene->main_matrix) != DCG_OK))
        return DCG_ERR_BOUNDS;
    uint8_t route_start = batch.count;
    for (src = 0; src < DCG_MAX_NODES; ++src) {
        for (dst = 0; dst < DCG_MAX_NODES; ++dst) {
            uint32_t gain = graph->routes[src][dst];
            uint8_t bus;

            if (src >= graph->caps.strip_count || dst < DCG_MAX_STRIPS ||
                dst >= DCG_MAX_STRIPS + graph->caps.bus_count) {
                if (gain != DCG_Q230_MUTE) return DCG_ERR_ARG;
                continue;
            }
            bus = (uint8_t)(dst - DCG_MAX_STRIPS);
            if (msb->queued_routes[src][bus] == gain) continue;
            if (dfl_batch_push_route_stage(&batch, msb->target, DFL_STAGE_STRIP, src, bus, gain) != DFL_OK)
                return DCG_ERR_BOUNDS;
        }
    }
    if (batch.count != route_start && dfl_batch_push_route_commit(&batch) != DFL_OK)
        return DCG_ERR_BOUNDS;
    st = enqueue(msb, &batch, graph->scene_epoch);
    if (st != DCG_OK) return st;
    if (scene) msb->dsp = *scene;
    for (src = 0; src < DCG_MAX_STRIPS; ++src)
        memcpy(msb->queued_routes[src], &graph->routes[src][DCG_MAX_STRIPS],
               sizeof(msb->queued_routes[src]));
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

dcg_status_t msb_flush_routes_to_spi(mixer_surface_bridge_t *msb)
{
    if (!msb || !msb->app) return DCG_ERR_NULL;
    return stage_routes(msb, &msb->graph, NULL);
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

    if (msb->app->transport.udp_send == NULL) {
        msb->stat_surf_rx_err++;
        return DCG_ERR_NULL;
    }
    st = dcg_surf_decode_header(data, len, &hdr);
    if (st != DCG_OK) {
        msb->stat_surf_rx_err++;
        return st;
    }

    const uint8_t *payload = data + DCG_SURF_HDR_BYTES;
    if (hdr.msg_type == DCG_SURF_ROUTE_SET && hdr.payload_len == 8u &&
        (payload[2] || payload[3] || payload[0] >= DCG_MAX_NODES ||
         payload[1] >= DCG_MAX_NODES)) {
        dcg_status_t result = (payload[2] || payload[3]) ? DCG_ERR_PROTO :
                              console_route(msb, payload);
        st = dcg_surf_encode_ack(hdr.seq, hdr.seq, result, msb->graph.scene_epoch,
                                 reply, sizeof(reply), &reply_len);
    } else if (hdr.msg_type == DCG_SURF_PARAM_SET) {
        dcg_status_t result = DCG_ERR_PROTO;
        if (hdr.payload_len == 10u)
            result = get_be16(payload) == 0x0403u ?
                     apply_ping(msb, payload, hdr.scene_epoch) : apply_param(msb, payload);
        st = dcg_surf_encode_ack(hdr.seq, hdr.seq, result, msb->graph.scene_epoch,
                                 reply, sizeof(reply), &reply_len);
    } else if (hdr.msg_type == DCG_SURF_SCENE_RECALL) {
        dcg_status_t rst;
        if (hdr.payload_len != 4u || get_be16(payload + 2) != 0u) {
            rst = DCG_ERR_PROTO;
        } else {
            uint16_t slot = get_be16(&data[DCG_SURF_HDR_BYTES]);
            if (slot >= MSB_MAX_SCENES || !msb->scene_valid[slot]) {
                rst = DCG_ERR_ARG;
            } else {
                msb->candidate = msb->graph;
                rst = dcg_scene_recall(&msb->candidate, &msb->scenes[slot]);
                if (rst == DCG_OK) {
                    rst = stage_routes(msb, &msb->candidate, &msb->scene_dsp[slot]);
                    if (rst == DCG_OK) msb->graph = msb->candidate;
                }
            }
        }
        st = dcg_surf_encode_ack(hdr.seq, hdr.seq, rst,
                                 msb->graph.scene_epoch,
                                 reply, sizeof(reply), &reply_len);
    } else {
        uint16_t epoch_before = msb->graph.scene_epoch;
        dcg_ctx_t *target = &msb->graph;
        if (hdr.msg_type == DCG_SURF_ROUTE_SET ||
            (hdr.msg_type == DCG_SURF_STRIP_CHAIN_SET && msb->fs_hz)) {
            msb->candidate = msb->graph;
            target = &msb->candidate;
        }
        st = dcg_surf_handle_frame(target, data, len,
                                   reply, sizeof(reply), &reply_len);
        if (st == DCG_OK &&
            target == &msb->candidate &&
            target->scene_epoch != epoch_before) {
            dcg_status_t admitted = stage_routes(msb, target, NULL);
            if (admitted == DCG_OK) msb->graph = *target;
            else st = dcg_surf_encode_ack(hdr.seq, hdr.seq, admitted, epoch_before,
                                          reply, sizeof(reply), &reply_len);
        }
    }

    if (st != DCG_OK) {
        msb->stat_surf_rx_err++;
        return st;
    }
    if (reply_len && msb->app->transport.udp_send(msb->app->transport.user,
            src_ip, dst_port, 0u, reply, reply_len) != 0) {
        /* A failed reply cannot revoke an update already admitted. */
        msb->stat_surf_rx_err++;
        return DCG_ERR_PROTO;
    }
    msb->stat_surf_rx_ok++;
    return DCG_OK;
}
