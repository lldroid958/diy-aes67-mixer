/*
 * dsp_ctrl_graph.c - ECO-005 / GAP-20 Canonical DSP Control Graph,
 *                    Scene Snapshot & External Control Surface Protocol v1.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 */
#include "dsp_ctrl_graph.h"

#include <math.h>
#include <string.h>

#ifndef DCG_PI
#define DCG_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Big-endian helpers                                                  */
/* ------------------------------------------------------------------ */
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

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* ------------------------------------------------------------------ */
/* Internal helpers                                                    */
/* ------------------------------------------------------------------ */
static int valid_node(const dcg_ctx_t *ctx, uint8_t node)
{
    if (node < ctx->caps.strip_count) {
        return 1;
    }
    if (node >= DCG_MAX_STRIPS &&
        (uint32_t)(node - DCG_MAX_STRIPS) < ctx->caps.bus_count) {
        return 1;
    }
    return 0;
}

static int strip_is_linked(const dcg_ctx_t *ctx, uint8_t strip_idx)
{
    uint8_t pair = (uint8_t)(strip_idx >> 1);
    if (pair >= 16u) {
        return 0;
    }
    return ((ctx->stereo_link_mask >> pair) & 1u) != 0u;
}

static uint32_t lin_to_q230(double gain_lin)
{
    double scaled;
    if (gain_lin <= 0.0) {
        return DCG_Q230_MUTE;
    }
    scaled = gain_lin * (double)DCG_Q230_UNITY;
    if (scaled >= (double)DCG_Q230_MAX) {
        return DCG_Q230_MAX;
    }
    return (uint32_t)llround(scaled);
}

static int insert_slot_used_elsewhere(const dcg_ctx_t *ctx, uint8_t slot_id,
                                      uint8_t ignore_a, uint8_t ignore_b)
{
    uint8_t s, i;
    for (s = 0u; s < ctx->caps.strip_count; s++) {
        if (s == ignore_a || s == ignore_b) {
            continue;
        }
        for (i = 0u; i < ctx->strips[s].chain_len; i++) {
            if (ctx->strips[s].chain[i].type == DCG_BLK_INSERT &&
                ctx->strips[s].chain[i].slot_id == slot_id) {
                return 1;
            }
        }
    }
    return 0;
}

static dcg_status_t validate_chain_order_v1(const dcg_block_t *chain,
                                            uint8_t chain_len)
{
    /* v1 pilot order: EQ -> COMP (len 2) or EQ -> COMP -> DELAY (len 3). */
    if (chain_len == 2u) {
        if (chain[0].type == DCG_BLK_EQ && chain[1].type == DCG_BLK_COMP) {
            return DCG_OK;
        }
        return DCG_ERR_FIXED_ORDER;
    }
    if (chain_len == 3u) {
        if (chain[0].type == DCG_BLK_EQ &&
            chain[1].type == DCG_BLK_COMP &&
            chain[2].type == DCG_BLK_DELAY) {
            return DCG_OK;
        }
        return DCG_ERR_FIXED_ORDER;
    }
    return DCG_ERR_FIXED_ORDER;
}

static dcg_status_t validate_single_chain(const dcg_ctx_t *ctx,
                                          const dcg_block_t *chain,
                                          uint8_t chain_len,
                                          uint8_t ignore_a,
                                          uint8_t ignore_b)
{
    uint8_t i;
    uint8_t seen_eq = 0u, seen_comp = 0u, seen_delay = 0u;
    uint32_t seen_ins_mask = 0u;

    if (chain == NULL || chain_len == 0u || chain_len > DCG_MAX_CHAIN) {
        return DCG_ERR_ARG;
    }
    for (i = 0u; i < chain_len; i++) {
        switch (chain[i].type) {
        case DCG_BLK_EQ:
            if (seen_eq) return DCG_ERR_DUP_BLOCK;
            seen_eq = 1u;
            break;
        case DCG_BLK_COMP:
            if (seen_comp) return DCG_ERR_DUP_BLOCK;
            seen_comp = 1u;
            break;
        case DCG_BLK_DELAY:
            if (seen_delay) return DCG_ERR_DUP_BLOCK;
            seen_delay = 1u;
            break;
        case DCG_BLK_INSERT:
            if (chain[i].slot_id >= ctx->caps.insert_slots) {
                return DCG_ERR_ARG;
            }
            if ((seen_ins_mask & (1u << chain[i].slot_id)) != 0u) {
                return DCG_ERR_INSERT_IN_USE;
            }
            if (insert_slot_used_elsewhere(ctx, chain[i].slot_id,
                                           ignore_a, ignore_b)) {
                return DCG_ERR_INSERT_IN_USE;
            }
            seen_ins_mask |= (1u << chain[i].slot_id);
            break;
        default:
            return DCG_ERR_ARG;
        }
    }
    if (ctx->caps.fixed_strip_order != 0u) {
        return validate_chain_order_v1(chain, chain_len);
    }
    return DCG_OK;
}

/* Iterative DFS: returns 1 if target is reachable from start via active routes. */
static int path_exists(const dcg_ctx_t *ctx, uint8_t start, uint8_t target)
{
    uint8_t visited[DCG_MAX_NODES];
    uint8_t stack[DCG_MAX_NODES];
    uint8_t sp = 0u;

    memset(visited, 0, sizeof(visited));
    stack[sp++] = start;
    visited[start] = 1u;

    while (sp > 0u) {
        uint8_t u = stack[--sp];
        uint8_t v;
        if (u == target) {
            return 1;
        }
        for (v = 0u; v < DCG_MAX_NODES; v++) {
            if (ctx->routes[u][v] != DCG_Q230_MUTE && !visited[v]) {
                visited[v] = 1u;
                stack[sp++] = v;
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Public core graph API                                               */
/* ------------------------------------------------------------------ */
dcg_caps_t dcg_caps_v1_pilot(void)
{
    dcg_caps_t c;
    c.fixed_strip_order   = 1u;
    c.stereo_comp_link    = 0u;
    c.strip_count         = 8u;
    c.bus_count           = 8u;
    c.insert_slots        = 0u;
    c.metadata_schema_ver = 1u;
    c.pdc_max_samples     = DCG_MAX_DELAY_SAMPLES;
    return c;
}

dcg_caps_t dcg_caps_phase2_default(void)
{
    dcg_caps_t c;
    c.fixed_strip_order   = 0u;
    c.stereo_comp_link    = 1u;
    c.strip_count         = DCG_MAX_STRIPS;
    c.bus_count           = DCG_MAX_BUSES;
    c.insert_slots        = DCG_MAX_INSERTS;
    c.metadata_schema_ver = 1u;
    c.pdc_max_samples     = DCG_MAX_DELAY_SAMPLES;
    return c;
}

dcg_status_t dcg_init(dcg_ctx_t *ctx, const dcg_caps_t *caps)
{
    uint8_t s;
    if (ctx == NULL || caps == NULL) {
        return DCG_ERR_NULL;
    }
    if (caps->strip_count == 0u || caps->strip_count > DCG_MAX_STRIPS ||
        caps->bus_count == 0u || caps->bus_count > DCG_MAX_BUSES ||
        caps->insert_slots > DCG_MAX_INSERTS ||
        caps->pdc_max_samples > DCG_MAX_DELAY_SAMPLES) {
        return DCG_ERR_ARG;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->caps = *caps;
    ctx->scene_epoch = 1u;

    for (s = 0u; s < caps->strip_count; s++) {
        ctx->strips[s].chain[0].type = DCG_BLK_EQ;
        ctx->strips[s].chain[1].type = DCG_BLK_COMP;
        ctx->strips[s].chain[2].type = DCG_BLK_DELAY;
        ctx->strips[s].chain_len = 3u;
    }
    dcg_recompute_pdc(ctx);
    return DCG_OK;
}

dcg_status_t dcg_set_insert_latency(dcg_ctx_t *ctx, uint8_t slot_id,
                                    uint16_t latency_samples)
{
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    if (slot_id >= ctx->caps.insert_slots ||
        latency_samples > DCG_MAX_DELAY_SAMPLES) {
        return DCG_ERR_ARG;
    }
    ctx->insert_latency[slot_id] = latency_samples;
    dcg_recompute_pdc(ctx);
    return DCG_OK;
}

dcg_status_t dcg_set_manual_delay(dcg_ctx_t *ctx, uint8_t strip_idx,
                                  uint16_t delay_samples)
{
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    if (strip_idx >= ctx->caps.strip_count ||
        delay_samples > DCG_MAX_DELAY_SAMPLES) {
        return DCG_ERR_ARG;
    }
    ctx->strips[strip_idx].manual_delay_samples = delay_samples;
    ctx->strips[strip_idx].dirty = 1u;
    if (strip_is_linked(ctx, strip_idx)) {
        uint8_t partner = (uint8_t)(strip_idx ^ 1u);
        if (partner < ctx->caps.strip_count) {
            ctx->strips[partner].manual_delay_samples = delay_samples;
            ctx->strips[partner].dirty = 1u;
        }
    }
    return DCG_OK;
}

dcg_status_t dcg_set_bus_pdc_bypass(dcg_ctx_t *ctx, uint8_t bus_idx,
                                    uint8_t bypass)
{
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    if (bus_idx >= ctx->caps.bus_count) {
        return DCG_ERR_ARG;
    }
    if (bypass != 0u) {
        ctx->bus_pdc_bypass_mask |= (1u << bus_idx);
    } else {
        ctx->bus_pdc_bypass_mask &= ~(1u << bus_idx);
    }
    dcg_recompute_pdc(ctx);
    return DCG_OK;
}

dcg_status_t dcg_set_strip_chain(dcg_ctx_t *ctx, uint8_t strip_idx,
                                 const dcg_block_t *chain, uint8_t chain_len)
{
    dcg_status_t st;
    uint8_t partner = 0xFFu;
    dcg_block_t partner_chain[DCG_MAX_CHAIN];
    uint8_t i;

    if (ctx == NULL || chain == NULL) {
        return DCG_ERR_NULL;
    }
    if (strip_idx >= ctx->caps.strip_count) {
        return DCG_ERR_ARG;
    }

    if (strip_is_linked(ctx, strip_idx)) {
        uint8_t left = (uint8_t)(strip_idx & ~1u);
        uint8_t right = (uint8_t)(left + 1u);
        if (right >= ctx->caps.strip_count) {
            return DCG_ERR_ARG;
        }
        strip_idx = left;
        partner = right;
    }

    st = validate_single_chain(ctx, chain, chain_len, strip_idx, partner);
    if (st != DCG_OK) {
        return st;
    }

    if (partner != 0xFFu) {
        for (i = 0u; i < chain_len; i++) {
            partner_chain[i] = chain[i];
            if (chain[i].type == DCG_BLK_INSERT) {
                /* Stereo inserts require an even/odd slot pair (slot, slot+1). */
                if ((chain[i].slot_id & 1u) != 0u ||
                    (uint8_t)(chain[i].slot_id + 1u) >= ctx->caps.insert_slots) {
                    return DCG_ERR_ARG;
                }
                partner_chain[i].slot_id = (uint8_t)(chain[i].slot_id + 1u);
            }
        }
        st = validate_single_chain(ctx, partner_chain, chain_len,
                                   strip_idx, partner);
        if (st != DCG_OK) {
            return st;
        }
        memcpy(ctx->strips[partner].chain, partner_chain,
               chain_len * sizeof(dcg_block_t));
        ctx->strips[partner].chain_len = chain_len;
        ctx->strips[partner].dirty = 1u;
    }

    memcpy(ctx->strips[strip_idx].chain, chain, chain_len * sizeof(dcg_block_t));
    ctx->strips[strip_idx].chain_len = chain_len;
    ctx->strips[strip_idx].dirty = 1u;
    dcg_recompute_pdc(ctx);
    return DCG_OK;
}

dcg_status_t dcg_set_stereo_link(dcg_ctx_t *ctx, uint8_t pair_idx,
                                 uint8_t enable)
{
    uint8_t left, right;
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    left = (uint8_t)(pair_idx * 2u);
    right = (uint8_t)(left + 1u);
    if (pair_idx >= 16u || right >= ctx->caps.strip_count) {
        return DCG_ERR_ARG;
    }

    if (enable != 0u) {
        uint16_t prev_mask = ctx->stereo_link_mask;
        dcg_status_t st;
        ctx->stereo_link_mask |= (uint16_t)(1u << pair_idx);
        st = dcg_set_strip_chain(ctx, left, ctx->strips[left].chain,
                                 ctx->strips[left].chain_len);
        if (st != DCG_OK) {
            ctx->stereo_link_mask = prev_mask;
            return st;
        }
        ctx->strips[right].manual_delay_samples = ctx->strips[left].manual_delay_samples;
        ctx->strips[right].dirty = 1u;
    } else {
        ctx->stereo_link_mask &= (uint16_t)~(1u << pair_idx);
    }
    return DCG_OK;
}

dcg_status_t dcg_set_route(dcg_ctx_t *ctx, uint8_t src_node, uint8_t dst_node,
                           uint32_t gain_q230)
{
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    if (!valid_node(ctx, src_node) || !valid_node(ctx, dst_node) ||
        gain_q230 > DCG_Q230_MAX) {
        return DCG_ERR_ARG;
    }
    if (gain_q230 != DCG_Q230_MUTE) {
        if (src_node == dst_node || path_exists(ctx, dst_node, src_node)) {
            return DCG_ERR_CYCLE;
        }
    }
    ctx->routes[src_node][dst_node] = gain_q230;
    ctx->routes_dirty = 1u;
    dcg_recompute_pdc(ctx);
    return DCG_OK;
}

dcg_status_t dcg_set_mono_pan_route(dcg_ctx_t *ctx, uint8_t src_strip,
                                    uint8_t dst_l, uint8_t dst_r,
                                    double fader_lin, double pan)
{
    double theta, g_l, g_r;
    uint32_t prev_l;
    dcg_status_t st;

    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    if (src_strip >= ctx->caps.strip_count || dst_l == dst_r ||
        fader_lin < 0.0 || pan < -1.0 || pan > 1.0) {
        return DCG_ERR_ARG;
    }

    theta = 0.25 * DCG_PI * (pan + 1.0);
    g_l = fader_lin * cos(theta);
    g_r = fader_lin * sin(theta);

    prev_l = ctx->routes[src_strip][dst_l];
    st = dcg_set_route(ctx, src_strip, dst_l, lin_to_q230(g_l));
    if (st != DCG_OK) {
        return st;
    }
    st = dcg_set_route(ctx, src_strip, dst_r, lin_to_q230(g_r));
    if (st != DCG_OK) {
        ctx->routes[src_strip][dst_l] = prev_l;
        dcg_recompute_pdc(ctx);
        return st;
    }
    return DCG_OK;
}

dcg_status_t dcg_set_stereo_balance_route(dcg_ctx_t *ctx, uint8_t pair_idx,
                                          uint8_t dst_l, uint8_t dst_r,
                                          double fader_lin, double balance)
{
    uint8_t src_l, src_r;
    double g_l, g_r;
    uint32_t prev_l;
    dcg_status_t st;

    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    src_l = (uint8_t)(pair_idx * 2u);
    src_r = (uint8_t)(src_l + 1u);
    if (pair_idx >= 16u || src_r >= ctx->caps.strip_count || dst_l == dst_r ||
        fader_lin < 0.0 || balance < -1.0 || balance > 1.0) {
        return DCG_ERR_ARG;
    }

    g_l = (balance > 0.0) ? (fader_lin * (1.0 - balance)) : fader_lin;
    g_r = (balance < 0.0) ? (fader_lin * (1.0 + balance)) : fader_lin;

    prev_l = ctx->routes[src_l][dst_l];
    st = dcg_set_route(ctx, src_l, dst_l, lin_to_q230(g_l));
    if (st != DCG_OK) {
        return st;
    }
    st = dcg_set_route(ctx, src_r, dst_r, lin_to_q230(g_r));
    if (st != DCG_OK) {
        ctx->routes[src_l][dst_l] = prev_l;
        dcg_recompute_pdc(ctx);
        return st;
    }
    return DCG_OK;
}

void dcg_recompute_pdc(dcg_ctx_t *ctx)
{
    uint8_t s, b, i;
    uint16_t max_lat = 0u;
    uint8_t strip_aligned[DCG_MAX_STRIPS];

    if (ctx == NULL) {
        return;
    }
    memset(strip_aligned, 0, sizeof(strip_aligned));

    for (s = 0u; s < ctx->caps.strip_count; s++) {
        uint16_t lat = 0u;
        for (i = 0u; i < ctx->strips[s].chain_len; i++) {
            switch (ctx->strips[s].chain[i].type) {
            case DCG_BLK_EQ:     lat = (uint16_t)(lat + DCG_LAT_EQ_SAMPLES); break;
            case DCG_BLK_COMP:   lat = (uint16_t)(lat + DCG_LAT_COMP_SAMPLES); break;
            case DCG_BLK_DELAY:  lat = (uint16_t)(lat + DCG_LAT_DELAY_BASE); break;
            case DCG_BLK_INSERT:
                lat = (uint16_t)(lat + ctx->insert_latency[ctx->strips[s].chain[i].slot_id]);
                break;
            default: break;
            }
        }
        ctx->strips[s].total_latency_samples = lat;
    }

    for (b = 0u; b < ctx->caps.bus_count; b++) {
        uint8_t bus_node = (uint8_t)(DCG_MAX_STRIPS + b);
        if ((ctx->bus_pdc_bypass_mask & (1u << b)) != 0u) {
            continue;
        }
        for (s = 0u; s < ctx->caps.strip_count; s++) {
            if (ctx->routes[s][bus_node] != DCG_Q230_MUTE) {
                strip_aligned[s] = 1u;
                if (ctx->strips[s].total_latency_samples > max_lat) {
                    max_lat = ctx->strips[s].total_latency_samples;
                }
            }
        }
    }

    for (s = 0u; s < ctx->caps.strip_count; s++) {
        if (strip_aligned[s] && max_lat > ctx->strips[s].total_latency_samples) {
            uint16_t diff = (uint16_t)(max_lat - ctx->strips[s].total_latency_samples);
            ctx->strips[s].pdc_delay_samples =
                (diff > ctx->caps.pdc_max_samples) ? ctx->caps.pdc_max_samples : diff;
        } else {
            ctx->strips[s].pdc_delay_samples = 0u;
        }
    }
}

uint16_t dcg_commit(dcg_ctx_t *ctx)
{
    uint8_t s;
    if (ctx == NULL) {
        return 0u;
    }
    for (s = 0u; s < ctx->caps.strip_count; s++) {
        ctx->strips[s].dirty = 0u;
    }
    ctx->routes_dirty = 0u;
    ctx->scene_epoch++;
    if (ctx->scene_epoch == 0u) {
        ctx->scene_epoch = 1u;
    }
    return ctx->scene_epoch;
}

dcg_status_t dcg_scene_save(const dcg_ctx_t *ctx, dcg_scene_t *snap)
{
    uint8_t s;
    if (ctx == NULL || snap == NULL) {
        return DCG_ERR_NULL;
    }
    memset(snap, 0, sizeof(*snap));
    snap->schema_version = ctx->caps.metadata_schema_ver;
    snap->stereo_link_mask = ctx->stereo_link_mask;
    snap->bus_pdc_bypass_mask = ctx->bus_pdc_bypass_mask;
    for (s = 0u; s < ctx->caps.strip_count; s++) {
        snap->chain_len[s] = ctx->strips[s].chain_len;
        memcpy(snap->chains[s], ctx->strips[s].chain, sizeof(snap->chains[s]));
        snap->manual_delay[s] = ctx->strips[s].manual_delay_samples;
    }
    memcpy(snap->routes, ctx->routes, sizeof(snap->routes));
    return DCG_OK;
}

dcg_status_t dcg_scene_recall(dcg_ctx_t *ctx, const dcg_scene_t *snap)
{
    dcg_ctx_t staged;
    uint8_t s, u, v;
    dcg_status_t st;

    if (ctx == NULL || snap == NULL) {
        return DCG_ERR_NULL;
    }
    if (snap->schema_version != ctx->caps.metadata_schema_ver) {
        return DCG_ERR_ARG;
    }

    st = dcg_init(&staged, &ctx->caps);
    if (st != DCG_OK) {
        return st;
    }
    memcpy(staged.insert_latency, ctx->insert_latency, sizeof(staged.insert_latency));
    staged.scene_epoch = ctx->scene_epoch;
    staged.bus_pdc_bypass_mask = snap->bus_pdc_bypass_mask;

    /* Apply strip chains first (unlinked so exact per-strip chains validate). */
    for (s = 0u; s < staged.caps.strip_count; s++) {
        st = dcg_set_strip_chain(&staged, s, snap->chains[s], snap->chain_len[s]);
        if (st != DCG_OK) {
            return st;
        }
        st = dcg_set_manual_delay(&staged, s, snap->manual_delay[s]);
        if (st != DCG_OK) {
            return st;
        }
    }
    staged.stereo_link_mask = snap->stereo_link_mask;

    /* Apply routes with cycle validation. */
    for (u = 0u; u < DCG_MAX_NODES; u++) {
        for (v = 0u; v < DCG_MAX_NODES; v++) {
            if (snap->routes[u][v] != DCG_Q230_MUTE) {
                st = dcg_set_route(&staged, u, v, snap->routes[u][v]);
                if (st != DCG_OK) {
                    return st;
                }
            }
        }
    }

    dcg_recompute_pdc(&staged);
    dcg_commit(&staged);
    *ctx = staged;
    return DCG_OK;
}

/* ------------------------------------------------------------------ */
/* SURF v1 wire protocol codec & handler                               */
/* ------------------------------------------------------------------ */
uint16_t dcg_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int bit;
    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static dcg_status_t pack_frame(uint8_t msg_type, uint32_t seq, uint16_t epoch,
                               const uint8_t *payload, uint16_t payload_len,
                               uint8_t *out, size_t out_cap, size_t *out_len)
{
    size_t total;
    uint16_t crc;
    if (out == NULL || out_len == NULL) {
        return DCG_ERR_NULL;
    }
    if (payload_len > DCG_SURF_MAX_PAYLOAD ||
        (payload_len > 0u && payload == NULL)) {
        return DCG_ERR_ARG;
    }
    total = DCG_SURF_HDR_BYTES + (size_t)payload_len + DCG_SURF_CRC_BYTES;
    if (out_cap < total) {
        return DCG_ERR_BOUNDS;
    }

    put_be16(&out[0], DCG_SURF_MAGIC);
    out[2] = DCG_SURF_VERSION;
    out[3] = msg_type;
    put_be32(&out[4], seq);
    put_be16(&out[8], epoch);
    put_be16(&out[10], payload_len);
    if (payload_len > 0u) {
        memcpy(&out[DCG_SURF_HDR_BYTES], payload, payload_len);
    }
    crc = dcg_crc16_ccitt(out, DCG_SURF_HDR_BYTES + (size_t)payload_len);
    put_be16(&out[DCG_SURF_HDR_BYTES + payload_len], crc);
    *out_len = total;
    return DCG_OK;
}

dcg_status_t dcg_surf_decode_header(const uint8_t *frame, size_t frame_len,
                                    dcg_surf_hdr_t *hdr_out)
{
    uint16_t magic, plen, got_crc, calc_crc;
    if (frame == NULL || hdr_out == NULL) {
        return DCG_ERR_NULL;
    }
    if (frame_len < (DCG_SURF_HDR_BYTES + DCG_SURF_CRC_BYTES)) {
        return DCG_ERR_PROTO;
    }
    magic = get_be16(&frame[0]);
    if (magic != DCG_SURF_MAGIC || frame[2] != DCG_SURF_VERSION) {
        return DCG_ERR_PROTO;
    }
    plen = get_be16(&frame[10]);
    if (plen > DCG_SURF_MAX_PAYLOAD ||
        frame_len != (DCG_SURF_HDR_BYTES + (size_t)plen + DCG_SURF_CRC_BYTES)) {
        return DCG_ERR_PROTO;
    }
    calc_crc = dcg_crc16_ccitt(frame, DCG_SURF_HDR_BYTES + (size_t)plen);
    got_crc = get_be16(&frame[DCG_SURF_HDR_BYTES + plen]);
    if (calc_crc != got_crc) {
        return DCG_ERR_CRC;
    }

    hdr_out->magic       = magic;
    hdr_out->version     = frame[2];
    hdr_out->msg_type    = frame[3];
    hdr_out->seq         = get_be32(&frame[4]);
    hdr_out->scene_epoch = get_be16(&frame[8]);
    hdr_out->payload_len = plen;
    return DCG_OK;
}

dcg_status_t dcg_surf_encode_hello(uint32_t seq, uint16_t subscribe_mask,
                                   uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint8_t p[4];
    p[0] = DCG_SURF_VERSION;
    p[1] = 0u;
    put_be16(&p[2], subscribe_mask);
    return pack_frame(DCG_SURF_HELLO, seq, 0u, p, 4u, out, out_cap, out_len);
}

dcg_status_t dcg_surf_encode_caps(const dcg_ctx_t *ctx, uint32_t seq,
                                  uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint8_t p[8];
    if (ctx == NULL) {
        return DCG_ERR_NULL;
    }
    p[0] = ctx->caps.fixed_strip_order;
    p[1] = ctx->caps.stereo_comp_link;
    p[2] = ctx->caps.strip_count;
    p[3] = ctx->caps.bus_count;
    p[4] = ctx->caps.insert_slots;
    p[5] = ctx->caps.metadata_schema_ver;
    put_be16(&p[6], ctx->caps.pdc_max_samples);
    return pack_frame(DCG_SURF_CAPS, seq, ctx->scene_epoch,
                      p, 8u, out, out_cap, out_len);
}

dcg_status_t dcg_surf_encode_strip_chain(uint32_t seq, uint16_t epoch,
                                         uint8_t strip_idx,
                                         const dcg_block_t *chain, uint8_t chain_len,
                                         uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint8_t p[2u + 2u * DCG_MAX_CHAIN];
    uint8_t i;
    if (chain == NULL || chain_len == 0u || chain_len > DCG_MAX_CHAIN) {
        return DCG_ERR_ARG;
    }
    p[0] = strip_idx;
    p[1] = chain_len;
    for (i = 0u; i < chain_len; i++) {
        p[2u + 2u * i] = chain[i].type;
        p[3u + 2u * i] = chain[i].slot_id;
    }
    return pack_frame(DCG_SURF_STRIP_CHAIN_SET, seq, epoch,
                      p, (uint16_t)(2u + 2u * chain_len), out, out_cap, out_len);
}

dcg_status_t dcg_surf_encode_param(uint32_t seq, uint16_t epoch, uint16_t id,
                                   uint8_t scope, uint8_t index, uint8_t band,
                                   int32_t value, uint8_t *out, size_t cap, size_t *len)
{
    uint8_t p[10];
    put_be16(p, id);
    p[2] = scope;
    p[3] = index;
    p[4] = band;
    p[5] = 0u;
    put_be32(p + 6, (uint32_t)value);
    return pack_frame(DCG_SURF_PARAM_SET, seq, epoch, p, sizeof(p), out, cap, len);
}

dcg_status_t dcg_surf_encode_route(uint32_t seq, uint16_t epoch,
                                   uint8_t src_node, uint8_t dst_node,
                                   uint32_t gain_q230,
                                   uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint8_t p[8];
    p[0] = src_node;
    p[1] = dst_node;
    p[2] = 0u;
    p[3] = 0u;
    put_be32(&p[4], gain_q230);
    return pack_frame(DCG_SURF_ROUTE_SET, seq, epoch, p, 8u, out, out_cap, out_len);
}

dcg_status_t dcg_surf_encode_ack(uint32_t seq, uint32_t acked_seq,
                                 dcg_status_t status, uint16_t applied_epoch,
                                 uint8_t *out, size_t out_cap, size_t *out_len)
{
    uint8_t p[8];
    put_be32(&p[0], acked_seq);
    p[4] = (uint8_t)status;
    p[5] = 0u;
    put_be16(&p[6], applied_epoch);
    return pack_frame(DCG_SURF_ACK_NACK, seq, applied_epoch,
                      p, 8u, out, out_cap, out_len);
}

dcg_status_t dcg_surf_handle_frame(dcg_ctx_t *ctx,
                                   const uint8_t *rx, size_t rx_len,
                                   uint8_t *tx_out, size_t tx_cap, size_t *tx_len)
{
    dcg_surf_hdr_t hdr;
    dcg_status_t st;
    const uint8_t *pl;

    if (ctx == NULL || rx == NULL || tx_out == NULL || tx_len == NULL) {
        return DCG_ERR_NULL;
    }
    st = dcg_surf_decode_header(rx, rx_len, &hdr);
    if (st != DCG_OK) {
        return st;
    }
    pl = &rx[DCG_SURF_HDR_BYTES];

    switch (hdr.msg_type) {
    case DCG_SURF_HELLO:
        if (hdr.payload_len != 4u) {
            return dcg_surf_encode_ack(hdr.seq, hdr.seq, DCG_ERR_PROTO,
                                       ctx->scene_epoch, tx_out, tx_cap, tx_len);
        }
        return dcg_surf_encode_caps(ctx, hdr.seq, tx_out, tx_cap, tx_len);

    case DCG_SURF_STRIP_CHAIN_SET: {
        dcg_block_t chain[DCG_MAX_CHAIN];
        uint8_t strip_idx, chain_len, i;
        if (hdr.payload_len < 4u) {
            st = DCG_ERR_PROTO;
        } else {
            strip_idx = pl[0];
            chain_len = pl[1];
            if (chain_len == 0u || chain_len > DCG_MAX_CHAIN ||
                hdr.payload_len != (uint16_t)(2u + 2u * chain_len)) {
                st = DCG_ERR_PROTO;
            } else {
                for (i = 0u; i < chain_len; i++) {
                    chain[i].type = pl[2u + 2u * i];
                    chain[i].slot_id = pl[3u + 2u * i];
                }
                st = dcg_set_strip_chain(ctx, strip_idx, chain, chain_len);
                if (st == DCG_OK) {
                    (void)dcg_commit(ctx);
                }
            }
        }
        return dcg_surf_encode_ack(hdr.seq, hdr.seq, st,
                                   ctx->scene_epoch, tx_out, tx_cap, tx_len);
    }

    case DCG_SURF_ROUTE_SET: {
        if (hdr.payload_len != 8u) {
            st = DCG_ERR_PROTO;
        } else {
            uint8_t src = pl[0];
            uint8_t dst = pl[1];
            uint32_t gain = get_be32(&pl[4]);
            st = dcg_set_route(ctx, src, dst, gain);
            if (st == DCG_OK) {
                (void)dcg_commit(ctx);
            }
        }
        return dcg_surf_encode_ack(hdr.seq, hdr.seq, st,
                                   ctx->scene_epoch, tx_out, tx_cap, tx_len);
    }

    default:
        return dcg_surf_encode_ack(hdr.seq, hdr.seq, DCG_ERR_PROTO,
                                   ctx->scene_epoch, tx_out, tx_cap, tx_len);
    }
}
