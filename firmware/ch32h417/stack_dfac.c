/*
 * stack_dfac.c - UDP 0xDFAC stacking protocol core (GAP-05)
 *
 * Pure portable C99, no heap, no OS/RTOS/lwIP dependencies.
 * See stack_dfac.h for the wire contract and docs/05 + docs/08 for the
 * normative protocol / analog safety rules implemented here.
 *
 * Safety invariants enforced in this file:
 *  S1  K_LINE=1 && K_48V=1 is never written to the HAL. Illegal requests
 *      are coerced to K_48V=0 and ACKed with DFAC_ST_INTERLOCK.
 *  S2  Any relay change is preceded by mute + fade-down wait (>=10 ms).
 *  S3  K_48V 1->0 (including entering K_LINE=1) latches K_48V=0 FIRST,
 *      then waits the discharge delay (200..500 ms) BEFORE any K_LINE /
 *      K_XFMR change.
 *  S4  Relay writes are followed by settle (10..15 ms) BEFORE gain apply.
 *  S5  Gain is applied before fade-up; fade-up completes the sequence.
 *  S6  Retried (duplicate) seqs are ACKed but never re-execute side effects.
 *  S7  Heartbeat timeout freezes relays exactly as committed, keeps the
 *      channel muted, enters ERROR_SAFE and reports DFAC_LINK_LOST.
 *      A later retry of the interrupted seq resumes toward the same
 *      latched target without repeating an already-completed discharge.
 */
#include "stack_dfac.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* Byte helpers (explicit big-endian; no packed-struct overlays)       */
/* ------------------------------------------------------------------ */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFu);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static uint32_t get_u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* Wrap-safe "a after b" for u32 serial arithmetic (seq numbers). */
static int seq_after(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b) > 0;
}

/* Wrap-safe "now at/after deadline" for u32 ms timestamps. */
static int time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/* ------------------------------------------------------------------ */
/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no refl, xorout 0)     */
/* Check value: crc16("123456789") = 0x29B1.                            */
/* ------------------------------------------------------------------ */
uint16_t dfac_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int b;

    if (data == NULL) {
        return 0xFFFFu;
    }
    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0; b < 8; b++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ------------------------------------------------------------------ */
/* Encode / decode                                                     */
/* ------------------------------------------------------------------ */
dfac_status_t dfac_encode(uint8_t type, uint8_t flags, uint32_t seq,
                          uint8_t src, uint8_t dst,
                          const uint8_t *payload, uint16_t payload_len,
                          uint8_t *out, size_t out_cap, size_t *out_len)
{
    size_t need;

    if (out == NULL || out_len == NULL) {
        return DFAC_ERR_NULL;
    }
    if (payload_len != 0u && payload == NULL) {
        return DFAC_ERR_NULL;
    }
    if (type > (uint8_t)DFAC_MSG_NACK) {
        return DFAC_ERR_TYPE;
    }
    if ((flags & DFAC_FLAG_RESERVED_MASK) != 0u) {
        return DFAC_ERR_FLAGS;
    }
    if (payload_len > DFAC_MAX_PAYLOAD) {
        return DFAC_ERR_LENGTH;
    }
    need = DFAC_HEADER_BYTES + (size_t)payload_len +
           (((flags & DFAC_FLAG_CRC16) != 0u) ? DFAC_CRC_BYTES : 0u);
    if (out_cap < need) {
        return DFAC_ERR_BOUNDS;
    }

    put_u16(out + DFAC_OFF_MAGIC, DFAC_MAGIC);
    out[DFAC_OFF_VERTYPE] = (uint8_t)((DFAC_VERSION << 4) | (type & 0x0Fu));
    out[DFAC_OFF_FLAGS] = flags;
    put_u32(out + DFAC_OFF_SEQ, seq);
    out[DFAC_OFF_SRC] = src;
    out[DFAC_OFF_DST] = dst;
    put_u16(out + DFAC_OFF_PLEN, payload_len);
    if (payload_len != 0u) {
        memcpy(out + DFAC_OFF_PAYLOAD, payload, payload_len);
    }
    if ((flags & DFAC_FLAG_CRC16) != 0u) {
        uint16_t crc = dfac_crc16(out, DFAC_HEADER_BYTES + (size_t)payload_len);
        put_u16(out + DFAC_OFF_PAYLOAD + payload_len, crc);
    }
    *out_len = need;
    return DFAC_OK;
}

dfac_status_t dfac_decode(const uint8_t *buf, size_t len,
                          dfac_header_t *hdr, const uint8_t **payload_out)
{
    uint16_t magic, plen;
    uint8_t ver, type, flags;
    size_t need;
    int crc_present;

    if (buf == NULL || hdr == NULL) {
        return DFAC_ERR_NULL;
    }
    if (len < DFAC_HEADER_BYTES) {
        return DFAC_ERR_BOUNDS;
    }
    magic = get_u16(buf + DFAC_OFF_MAGIC);
    if (magic != DFAC_MAGIC) {
        return DFAC_ERR_MAGIC;
    }
    ver = (uint8_t)(buf[DFAC_OFF_VERTYPE] >> 4);
    if (ver != DFAC_VERSION) {
        return DFAC_ERR_VERSION;
    }
    type = (uint8_t)(buf[DFAC_OFF_VERTYPE] & 0x0Fu);
    if (type > (uint8_t)DFAC_MSG_NACK) {
        return DFAC_ERR_TYPE;
    }
    flags = buf[DFAC_OFF_FLAGS];
    if ((flags & DFAC_FLAG_RESERVED_MASK) != 0u) {
        return DFAC_ERR_FLAGS;
    }
    plen = get_u16(buf + DFAC_OFF_PLEN);
    if (plen > DFAC_MAX_PAYLOAD) {
        return DFAC_ERR_LENGTH;
    }
    crc_present = ((flags & DFAC_FLAG_CRC16) != 0u);
    need = DFAC_HEADER_BYTES + (size_t)plen +
           (crc_present ? DFAC_CRC_BYTES : 0u);
    if (len != need) {
        /* Truncated datagram or trailing garbage: both rejected. */
        return DFAC_ERR_LENGTH;
    }

    hdr->magic = magic;
    hdr->ver = ver;
    hdr->type = type;
    hdr->flags = flags;
    hdr->seq = get_u32(buf + DFAC_OFF_SEQ);
    hdr->src_unit = buf[DFAC_OFF_SRC];
    hdr->dst_unit = buf[DFAC_OFF_DST];
    hdr->payload_len = plen;
    hdr->crc_present = (uint8_t)(crc_present ? 1 : 0);
    hdr->crc = 0u;
    if (crc_present) {
        uint16_t rx_crc = get_u16(buf + DFAC_OFF_PAYLOAD + plen);
        uint16_t calc = dfac_crc16(buf, DFAC_HEADER_BYTES + (size_t)plen);
        hdr->crc = rx_crc;
        if (rx_crc != calc) {
            return DFAC_ERR_CRC;
        }
    }
    if (payload_out != NULL) {
        *payload_out = (plen != 0u) ? (buf + DFAC_OFF_PAYLOAD) : NULL;
    }
    return DFAC_OK;
}

/* ------------------------------------------------------------------ */
/* SCENE_RELAY payload pack/unpack                                     */
/* ------------------------------------------------------------------ */
dfac_status_t dfac_scene_pack(const dfac_scene_t *s, uint8_t *out10)
{
    if (s == NULL || out10 == NULL) {
        return DFAC_ERR_NULL;
    }
    out10[0] = s->channel;
    out10[1] = s->k_line;
    out10[2] = s->k_48v;
    out10[3] = s->k_xfmr_sel;
    put_u16(out10 + 4, (uint16_t)s->preamp_gain_db_x10);
    put_u32(out10 + 6, s->epoch_id);
    return DFAC_OK;
}

dfac_status_t dfac_scene_unpack(const uint8_t *buf, uint16_t len,
                                dfac_scene_t *s)
{
    if (buf == NULL || s == NULL) {
        return DFAC_ERR_NULL;
    }
    if (len != DFAC_SCENE_BYTES) {
        return DFAC_ERR_LENGTH;
    }
    s->channel = buf[0];
    s->k_line = buf[1];
    s->k_48v = buf[2];
    s->k_xfmr_sel = buf[3];
    s->preamp_gain_db_x10 = (int16_t)get_u16(buf + 4);
    s->epoch_id = get_u32(buf + 6);
    return DFAC_OK;
}

/* ------------------------------------------------------------------ */
/* Config / init                                                       */
/* ------------------------------------------------------------------ */
static uint16_t clamp16(uint16_t v, uint16_t lo, uint16_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void dfac_config_default(dfac_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->fade_down_ms = 15u;
    cfg->fade_up_ms = 15u;
    cfg->discharge_ms = 300u;
    cfg->relay_settle_ms = 12u;
    cfg->retry_timeout_ms = 50u;
    cfg->retry_cap_ms = 400u;
    cfg->max_retries = 4u;
    cfg->heartbeat_timeout_ms = 1000u;
}

dfac_status_t dfac_init(dfac_ctx_t *ctx, uint8_t unit_id,
                        const dfac_config_t *cfg, const dfac_hal_t *hal,
                        dfac_send_fn send, void *send_user,
                        dfac_event_fn on_event, void *event_user)
{
    if (ctx == NULL || unit_id >= DFAC_MAX_UNITS) {
        return DFAC_ERR_PARAM;
    }
    memset(ctx, 0, sizeof(*ctx));
    if (cfg != NULL) {
        ctx->cfg = *cfg;
    } else {
        dfac_config_default(&ctx->cfg);
    }
    /* Hard safety floors from docs/08; never allow shorter waits. */
    ctx->cfg.fade_down_ms = clamp16(ctx->cfg.fade_down_ms, 10u, 20u);
    ctx->cfg.fade_up_ms = clamp16(ctx->cfg.fade_up_ms, 10u, 20u);
    ctx->cfg.discharge_ms = clamp16(ctx->cfg.discharge_ms, 200u, 500u);
    ctx->cfg.relay_settle_ms = clamp16(ctx->cfg.relay_settle_ms, 10u, 15u);
    ctx->cfg.retry_timeout_ms = clamp16(ctx->cfg.retry_timeout_ms, 1u, 10000u);
    if (ctx->cfg.retry_cap_ms < ctx->cfg.retry_timeout_ms) {
        ctx->cfg.retry_cap_ms = ctx->cfg.retry_timeout_ms;
    }
    if (ctx->cfg.max_retries > 15u) {
        ctx->cfg.max_retries = 15u;
    }
    ctx->cfg.heartbeat_timeout_ms =
        clamp16(ctx->cfg.heartbeat_timeout_ms, 100u, 60000u);

    ctx->unit_id = unit_id;
    if (hal != NULL) {
        ctx->hal = *hal;
    }
    ctx->send = send;
    ctx->send_user = send_user;
    ctx->on_event = on_event;
    ctx->event_user = event_user;
    ctx->next_seq = 1u;
    ctx->scene.phase = DFAC_SCENE_IDLE;
    ctx->link_up = 0u;             /* DFAC_LINK_LOST until first heartbeat */
    ctx->last_heartbeat_ms = 0u;
    ctx->current_epoch = 0u;
    return DFAC_OK;
}

dfac_link_state_t dfac_link_state(const dfac_ctx_t *ctx)
{
    if (ctx == NULL) {
        return DFAC_LINK_LOST;
    }
    return (ctx->link_up != 0u) ? DFAC_LINK_UP : DFAC_LINK_LOST;
}

/* ------------------------------------------------------------------ */
/* Events / replies                                                    */
/* ------------------------------------------------------------------ */
static void emit(dfac_ctx_t *ctx, dfac_event_type_t type, uint8_t unit,
                 uint8_t channel, uint8_t status, uint32_t seq,
                 uint32_t epoch, const uint8_t *payload, uint16_t payload_len)
{
    if (ctx->on_event != NULL) {
        dfac_event_t evt;
        evt.type = type;
        evt.unit = unit;
        evt.channel = channel;
        evt.status = status;
        evt.seq = seq;
        evt.epoch = epoch;
        evt.payload = payload;
        evt.payload_len = payload_len;
        ctx->on_event(ctx->event_user, &evt);
    }
}

static void reply(dfac_ctx_t *ctx, const dfac_header_t *req,
                  uint8_t reply_type, uint8_t status)
{
    uint8_t pl[DFAC_ACK_BYTES];
    uint8_t frame[DFAC_MAX_FRAME];
    uint8_t flags;
    size_t n = 0u;

    put_u32(pl, req->seq);
    pl[4] = status;
    pl[5] = req->type;
    flags = (uint8_t)(req->flags & DFAC_FLAG_CRC16); /* mirror CRC usage */
    if (dfac_encode(reply_type, flags, ctx->next_seq++, ctx->unit_id,
                    req->src_unit, pl, DFAC_ACK_BYTES, frame, sizeof(frame),
                    &n) == DFAC_OK && ctx->send != NULL) {
        (void)ctx->send(ctx->send_user, frame, n, req->src_unit);
    }
}

/* ------------------------------------------------------------------ */
/* Idempotent RX dedup (sliding window per src_unit)                   */
/* ------------------------------------------------------------------ */
typedef enum {
    DEDUP_NEW = 0,
    DEDUP_DUP,
    DEDUP_STALE
} dedup_class_t;

static dedup_class_t dedup_classify(const dfac_dedup_t *d, uint32_t seq)
{
    uint32_t back;

    if (d->valid == 0u) {
        return DEDUP_NEW;
    }
    if (seq == d->top_seq) {
        return DEDUP_DUP;
    }
    if (seq_after(seq, d->top_seq)) {
        return DEDUP_NEW;
    }
    back = d->top_seq - seq;       /* unsigned: wrap-safe, no INT32_MIN UB */
    if (back < DFAC_DEDUP_WINDOW && ((d->window >> back) & 1u) != 0u) {
        return DEDUP_DUP;          /* seen inside window */
    }
    return DEDUP_STALE;            /* older than window: ACK, never execute */
}

/* Commit ONLY on accepted-for-execution (never on NACK/BUSY, so a retry
 * of a rejected command can still run exactly once later). */
static void dedup_commit(dfac_dedup_t *d, uint32_t seq)
{
    uint32_t shift;

    if (d->valid == 0u) {
        d->valid = 1u;
        d->top_seq = seq;
        d->window = 1u;
        return;
    }
    if (seq_after(seq, d->top_seq)) {
        shift = seq - d->top_seq;
        d->window = (shift >= DFAC_DEDUP_WINDOW) ? 0u : (d->window << shift);
        d->window |= 1u;
        d->top_seq = seq;
    } else {
        uint32_t back = d->top_seq - seq;
        if (back < DFAC_DEDUP_WINDOW) {
            d->window |= (1u << back);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Safe-state scene sequencer                                          */
/* ------------------------------------------------------------------ */
static int scene_active(const dfac_ctx_t *ctx)
{
    return (ctx->scene.phase >= DFAC_SCENE_FADE_DOWN &&
            ctx->scene.phase <= DFAC_SCENE_FADE_UP);
}

/* Single relay commit point: software interlock backstop (S1). */
static dfac_status_t commit_relays(dfac_ctx_t *ctx, uint8_t ch,
                                   uint8_t k_line, uint8_t k_48v,
                                   uint8_t k_xfmr_sel)
{
    if (k_line != 0u && k_48v != 0u) {
        return DFAC_ERR_HW;        /* unreachable if coercion works */
    }
    if (ctx->hal.relay_write != NULL) {
        if (ctx->hal.relay_write(ctx->hal.user, ch, k_line, k_48v,
                                 k_xfmr_sel) != 0) {
            return DFAC_ERR_HW;
        }
    }
    ctx->chan[ch].k_line = k_line;
    ctx->chan[ch].k_48v = k_48v;
    ctx->chan[ch].k_xfmr_sel = k_xfmr_sel;
    return DFAC_OK;
}

static void scene_abort(dfac_ctx_t *ctx, dfac_status_t reason)
{
    /* Freeze: relays stay exactly as committed; channel stays muted. */
    ctx->scene.phase = DFAC_SCENE_ERROR_SAFE;
    emit(ctx, DFAC_EVT_SCENE_ABORTED, ctx->scene.src_unit, ctx->scene.channel,
         (uint8_t)reason, ctx->scene.seq, ctx->scene.target.epoch_id, NULL, 0u);
}

/* Conservative local safe-state on unconfirmed remote actuation (S7).
 * ASSUMPTION: docs/05 sec.5/6 defer the exact safe-state policy (GAP-05),
 * so on SCENE_RELAY TX exhaustion we freeze local relay writes, mute the
 * affected channel index, and latch ERROR_SAFE. */
static void enter_safe(dfac_ctx_t *ctx, dfac_status_t reason, uint8_t ch,
                       uint32_t seq, uint32_t epoch)
{
    ctx->scene.phase = DFAC_SCENE_ERROR_SAFE;
    ctx->scene.channel = ch;
    ctx->scene.seq = seq;
    ctx->scene.target.epoch_id = epoch;
    if (ch < DFAC_MAX_CHANNELS) {
        if (ctx->hal.mute != NULL) {
            (void)ctx->hal.mute(ctx->hal.user, ch, 1u);
        }
        ctx->chan[ch].muted = 1u;
    }
    emit(ctx, DFAC_EVT_SCENE_ABORTED, ctx->unit_id, ch, (uint8_t)reason,
         seq, epoch, NULL, 0u);
}

static void scene_start(dfac_ctx_t *ctx, uint8_t src_unit, uint32_t seq,
                        const dfac_scene_t *target, uint32_t now_ms)
{
    dfac_scene_sm_t *sm = &ctx->scene;

    sm->phase = DFAC_SCENE_FADE_DOWN;
    sm->channel = target->channel;
    sm->src_unit = src_unit;
    sm->seq = seq;
    sm->target = *target;
    sm->stage_start_ms = now_ms;
    sm->deadline_ms = now_ms + ctx->cfg.fade_down_ms;
    if (ctx->hal.mute != NULL) {
        (void)ctx->hal.mute(ctx->hal.user, target->channel, 1u);
    }
    ctx->chan[target->channel].muted = 1u;
}

/* Advance across scheduled deadlines. Stage boundaries are computed from
 * the previous deadline (not from now_ms), so minimum waits hold even if
 * ticks are coarse or delayed. */
static void scene_step(dfac_ctx_t *ctx, uint32_t now_ms)
{
    dfac_scene_sm_t *sm = &ctx->scene;
    uint8_t ch;

    while (scene_active(ctx) && time_reached(now_ms, sm->deadline_ms)) {
        uint32_t t = sm->deadline_ms;
        dfac_status_t st;

        ch = sm->channel;
        switch (sm->phase) {
        case DFAC_SCENE_FADE_DOWN:
            if (ctx->chan[ch].k_48v != 0u && sm->target.k_48v == 0u) {
                /* S3: latch K_48V=0 first, K_LINE/K_XFMR untouched. */
                st = commit_relays(ctx, ch, ctx->chan[ch].k_line, 0u,
                                   ctx->chan[ch].k_xfmr_sel);
                if (st != DFAC_OK) {
                    scene_abort(ctx, st);
                    return;
                }
                sm->phase = DFAC_SCENE_PHANTOM_DISCHARGE;
                sm->stage_start_ms = t;
                sm->deadline_ms = t + ctx->cfg.discharge_ms;
            } else {
                st = commit_relays(ctx, ch, sm->target.k_line,
                                   sm->target.k_48v, sm->target.k_xfmr_sel);
                if (st != DFAC_OK) {
                    scene_abort(ctx, st);
                    return;
                }
                sm->phase = DFAC_SCENE_RELAY_SETTLE;
                sm->stage_start_ms = t;
                sm->deadline_ms = t + ctx->cfg.relay_settle_ms;
            }
            break;
        case DFAC_SCENE_PHANTOM_DISCHARGE:
            /* Discharge elapsed: now safe to move K_LINE / K_XFMR. */
            st = commit_relays(ctx, ch, sm->target.k_line, 0u,
                               sm->target.k_xfmr_sel);
            if (st != DFAC_OK) {
                scene_abort(ctx, st);
                return;
            }
            sm->phase = DFAC_SCENE_RELAY_SETTLE;
            sm->stage_start_ms = t;
            sm->deadline_ms = t + ctx->cfg.relay_settle_ms;
            break;
        case DFAC_SCENE_RELAY_SETTLE:
            if (ctx->hal.gain_write != NULL) {
                if (ctx->hal.gain_write(ctx->hal.user, ch,
                                        sm->target.preamp_gain_db_x10) != 0) {
                    scene_abort(ctx, DFAC_ERR_HW);
                    return;
                }
            }
            ctx->chan[ch].gain_db_x10 = sm->target.preamp_gain_db_x10;
            sm->phase = DFAC_SCENE_APPLY_GAIN;
            sm->stage_start_ms = t;
            sm->deadline_ms = t;   /* zero-dwell observability state */
            break;
        case DFAC_SCENE_APPLY_GAIN:
            if (ctx->hal.mute != NULL) {
                (void)ctx->hal.mute(ctx->hal.user, ch, 0u);
            }
            ctx->chan[ch].muted = 0u;
            sm->phase = DFAC_SCENE_FADE_UP;
            sm->stage_start_ms = t;
            sm->deadline_ms = t + ctx->cfg.fade_up_ms;
            break;
        case DFAC_SCENE_FADE_UP:
            sm->phase = DFAC_SCENE_IDLE;
            emit(ctx, DFAC_EVT_SCENE_APPLIED, sm->src_unit, ch, (uint8_t)DFAC_OK,
                 sm->seq, sm->target.epoch_id, NULL, 0u);
            break;
        default:
            return;
        }
    }
}

/* ------------------------------------------------------------------ */
/* TX ACK/retry queue                                                  */
/* ------------------------------------------------------------------ */
static dfac_status_t tx_send(dfac_ctx_t *ctx, const dfac_tx_entry_t *e,
                             uint8_t flags)
{
    uint8_t frame[DFAC_MAX_FRAME];
    size_t n = 0u;
    dfac_status_t st = dfac_encode(e->type, flags, e->seq, ctx->unit_id,
                                   e->dst, e->payload, e->payload_len,
                                   frame, sizeof(frame), &n);
    if (st != DFAC_OK) {
        return st;
    }
    if (ctx->send != NULL) {
        if (ctx->send(ctx->send_user, frame, n, e->dst) != 0) {
            return DFAC_ERR_HW;    /* treated as lost; retry path handles */
        }
    }
    return DFAC_OK;
}

dfac_status_t dfac_tx_enqueue(dfac_ctx_t *ctx, uint8_t type, uint8_t flags,
                              uint8_t dst, const uint8_t *payload,
                              uint16_t payload_len, uint32_t now_ms,
                              uint32_t *seq_out)
{
    dfac_tx_entry_t *e = NULL;
    unsigned i;

    if (ctx == NULL || (payload_len != 0u && payload == NULL)) {
        return DFAC_ERR_NULL;
    }
    if (type > (uint8_t)DFAC_MSG_NACK) {
        return DFAC_ERR_TYPE;
    }
    if ((flags & DFAC_FLAG_RESERVED_MASK) != 0u) {
        return DFAC_ERR_FLAGS;
    }
    if (payload_len > DFAC_MAX_PAYLOAD) {
        return DFAC_ERR_LENGTH;
    }
    for (i = 0; i < DFAC_TX_QUEUE_DEPTH; i++) {
        if (ctx->tx[i].in_use == 0u) {
            e = &ctx->tx[i];
            break;
        }
    }
    if (e == NULL) {
        return DFAC_ERR_NO_SPACE;
    }
    e->in_use = 1u;
    e->type = type;
    e->flags = (uint8_t)((flags & (uint8_t)~DFAC_FLAG_IS_RETRY) |
                         DFAC_FLAG_REQ_ACK);
    e->dst = dst;
    e->seq = ctx->next_seq++;
    e->payload_len = payload_len;
    if (payload_len != 0u) {
        memcpy(e->payload, payload, payload_len);
    }
    e->retries_done = 0u;
    e->next_retry_ms = now_ms + ctx->cfg.retry_timeout_ms;
    (void)tx_send(ctx, e, e->flags);
    if (seq_out != NULL) {
        *seq_out = e->seq;
    }
    return DFAC_OK;
}

dfac_status_t dfac_send_scene(dfac_ctx_t *ctx, uint8_t dst,
                              const dfac_scene_t *scene, uint32_t now_ms,
                              uint32_t *seq_out)
{
    uint8_t pl[DFAC_SCENE_BYTES];
    dfac_status_t st;

    if (ctx == NULL || scene == NULL) {
        return DFAC_ERR_NULL;
    }
    st = dfac_scene_pack(scene, pl);
    if (st != DFAC_OK) {
        return st;
    }
    return dfac_tx_enqueue(ctx, (uint8_t)DFAC_MSG_SCENE_RELAY,
                           DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16, dst, pl,
                           DFAC_SCENE_BYTES, now_ms, seq_out);
}

dfac_status_t dfac_send_heartbeat(dfac_ctx_t *ctx, uint8_t dst, uint8_t role,
                                  uint8_t state_bits, uint32_t boot_id,
                                  uint32_t epoch, uint32_t now_ms)
{
    uint8_t pl[DFAC_HEARTBEAT_BYTES];
    uint8_t frame[DFAC_MAX_FRAME];
    uint8_t flags = DFAC_FLAG_CRC16;
    size_t n = 0u;
    dfac_status_t st;

    (void)now_ms;                  /* heartbeats are fire-and-forget */
    if (ctx == NULL) {
        return DFAC_ERR_NULL;
    }
    pl[0] = role;
    pl[1] = state_bits;
    put_u32(pl + 2, boot_id);
    put_u32(pl + 6, epoch);
    if (ctx->link_up == 0u || ctx->scene.phase == DFAC_SCENE_ERROR_SAFE) {
        flags |= DFAC_FLAG_SAFE_FALLBACK;
    }
    st = dfac_encode((uint8_t)DFAC_MSG_HEARTBEAT, flags, ctx->next_seq++,
                     ctx->unit_id, dst, pl, DFAC_HEARTBEAT_BYTES, frame,
                     sizeof(frame), &n);
    if (st != DFAC_OK) {
        return st;
    }
    if (ctx->send != NULL) {
        (void)ctx->send(ctx->send_user, frame, n, dst);
    }
    return DFAC_OK;
}

/* ------------------------------------------------------------------ */
/* RX dispatch                                                         */
/* ------------------------------------------------------------------ */
static dfac_status_t rx_scene(dfac_ctx_t *ctx, const dfac_header_t *h,
                              const uint8_t *pl, uint32_t now_ms,
                              dfac_rx_result_t *res)
{
    dfac_scene_t s;
    dfac_dedup_t *d = &ctx->dedup[h->src_unit];
    dedup_class_t cls;
    dfac_chan_state_t *cs;
    uint8_t ack_status;
    int coerced;

    if ((h->flags & DFAC_FLAG_REQ_ACK) == 0u) {
        /* Relay actuation without ACK/retry is unsafe: refuse (S6/S7). */
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ST_PROTO);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ST_PROTO;
        res->status = DFAC_ST_PROTO;
        return res->status;
    }
    if (dfac_scene_unpack(pl, h->payload_len, &s) != DFAC_OK) {
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_LENGTH);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ERR_LENGTH;
        res->status = DFAC_ERR_LENGTH;
        return res->status;
    }
    if (s.channel >= DFAC_MAX_CHANNELS || s.k_line > 1u || s.k_48v > 1u ||
        s.k_xfmr_sel > 2u ||
        s.preamp_gain_db_x10 < DFAC_GAIN_MIN_X10 ||
        s.preamp_gain_db_x10 > DFAC_GAIN_MAX_X10) {
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_PARAM);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ERR_PARAM;
        res->status = DFAC_ERR_PARAM;
        return res->status;
    }

    /* Dedup BEFORE the link gate: an idempotent retry is always re-ACKed
     * (never re-executed) even while the link watchdog is expired. */
    cls = dedup_classify(d, h->seq);
    if (cls != DEDUP_NEW) {
        ctx->stat_dup++;
        if (cls == DEDUP_DUP &&
            ctx->scene.phase == DFAC_SCENE_ERROR_SAFE &&
            ctx->scene.seq == h->seq &&
            ctx->scene.channel == s.channel &&
            ctx->link_up != 0u) {
            /* Retry of the exact command that was aborted by link loss or
             * a HAL fault: resume toward the latched (coerced) target.
             * Discharge need is recomputed from committed state, so an
             * already-completed K_48V=0 step is never repeated. */
            scene_start(ctx, h->src_unit, h->seq, &ctx->scene.target, now_ms);
            reply(ctx, h, (uint8_t)DFAC_MSG_ACK, (uint8_t)DFAC_ST_RESUMED);
            res->replied = 1u;
            res->reply_status = (uint8_t)DFAC_ST_RESUMED;
            res->status = DFAC_ST_RESUMED;
            return res->status;
        }
        ack_status = (cls == DEDUP_DUP) ? (uint8_t)DFAC_ST_DUPLICATE
                                        : (uint8_t)DFAC_ST_STALE;
        reply(ctx, h, (uint8_t)DFAC_MSG_ACK, ack_status);
        res->replied = 1u;
        res->reply_status = ack_status;
        res->status = (cls == DEDUP_DUP) ? DFAC_ST_DUPLICATE : DFAC_ST_STALE;
        return res->status;
    }

    if (ctx->link_up == 0u) {
        /* S7: no NEW relay actuation while the heartbeat watchdog is
         * expired. Not committed to dedup: a later retry can execute. */
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ST_LINK_LOST);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ST_LINK_LOST;
        res->status = DFAC_ST_LINK_LOST;
        return res->status;
    }
    if (scene_active(ctx)) {
        /* One atomic transition at a time; NOT committed to dedup, so the
         * controller's retry of this seq executes exactly once later. */
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_BUSY);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ERR_BUSY;
        res->status = DFAC_ERR_BUSY;
        return res->status;
    }
    if (s.epoch_id < ctx->current_epoch) {
        reply(ctx, h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ST_STALE_EPOCH);
        res->replied = 1u;
        res->reply_status = (uint8_t)DFAC_ST_STALE_EPOCH;
        res->status = DFAC_ST_STALE_EPOCH;
        return res->status;
    }

    /* S1: software interlock coercion, explicit status back to master. */
    coerced = (s.k_line != 0u && s.k_48v != 0u);
    if (coerced) {
        s.k_48v = 0u;
    }
    ack_status = coerced ? (uint8_t)DFAC_ST_INTERLOCK : (uint8_t)DFAC_OK;

    dedup_commit(d, h->seq);
    ctx->current_epoch = s.epoch_id;

    cs = &ctx->chan[s.channel];
    if (cs->k_line == s.k_line && cs->k_48v == s.k_48v &&
        cs->k_xfmr_sel == s.k_xfmr_sel &&
        cs->gain_db_x10 == s.preamp_gain_db_x10 && cs->muted == 0u) {
        /* Already at target: idempotent no-op, no audio interruption. */
        reply(ctx, h, (uint8_t)DFAC_MSG_ACK, ack_status);
        res->replied = 1u;
        res->reply_status = ack_status;
        res->status = coerced ? DFAC_ST_INTERLOCK : DFAC_ST_NOOP;
        return res->status;
    }

    scene_start(ctx, h->src_unit, h->seq, &s, now_ms);
    /* ACK = accepted for deterministic local execution. Completion is
     * reported via DFAC_EVT_SCENE_APPLIED. If this ACK is lost, the retry
     * hits dedup and is re-ACKed without re-execution (S6). */
    reply(ctx, h, (uint8_t)DFAC_MSG_ACK, ack_status);
    res->replied = 1u;
    res->reply_status = ack_status;
    res->status = coerced ? DFAC_ST_INTERLOCK : DFAC_OK;
    return res->status;
}

dfac_status_t dfac_rx(dfac_ctx_t *ctx, const uint8_t *buf, size_t len,
                      uint32_t now_ms, dfac_rx_result_t *res)
{
    dfac_header_t h;
    const uint8_t *pl = NULL;
    dfac_status_t st;
    dfac_rx_result_t local;
    dfac_rx_result_t *r = (res != NULL) ? res : &local;
    unsigned i;

    memset(r, 0, sizeof(*r));
    if (ctx == NULL) {
        r->status = DFAC_ERR_NULL;
        return r->status;
    }
    st = dfac_decode(buf, len, &h, &pl);
    if (st != DFAC_OK) {
        ctx->stat_rx_err++;
        r->status = st;            /* untrusted header: never reply */
        return st;
    }
    r->hdr = h;
    if ((h.dst_unit != ctx->unit_id && h.dst_unit != DFAC_UNIT_BROADCAST) ||
        h.src_unit == ctx->unit_id || h.src_unit >= DFAC_MAX_UNITS) {
        r->status = DFAC_ST_IGNORED;
        return r->status;
    }
    ctx->stat_rx_ok++;

    switch (h.type) {
    case (uint8_t)DFAC_MSG_HEARTBEAT: {
        uint32_t boot_id, epoch;
        dfac_dedup_t *d = &ctx->dedup[h.src_unit];

        if (h.payload_len != DFAC_HEARTBEAT_BYTES) {
            if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
                reply(ctx, &h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_LENGTH);
                r->replied = 1u;
                r->reply_status = (uint8_t)DFAC_ERR_LENGTH;
            }
            r->status = DFAC_ERR_LENGTH;
            break;
        }
        boot_id = get_u32(pl + 2);
        epoch = get_u32(pl + 6);
        if (d->boot_valid == 0u || d->boot_id != boot_id) {
            /* Peer rebooted: its sequence space restarted. */
            d->boot_valid = 1u;
            d->boot_id = boot_id;
            d->valid = 0u;
            d->window = 0u;
        }
        ctx->last_heartbeat_ms = now_ms;
        if (ctx->link_up == 0u) {
            ctx->link_up = 1u;
            emit(ctx, DFAC_EVT_LINK_RECOVERED, h.src_unit, 0u,
                 (uint8_t)DFAC_OK, h.seq, epoch, NULL, 0u);
        }
        if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
            reply(ctx, &h, (uint8_t)DFAC_MSG_ACK, (uint8_t)DFAC_OK);
            r->replied = 1u;
            r->reply_status = (uint8_t)DFAC_OK;
        }
        r->status = DFAC_OK;
        break;
    }
    case (uint8_t)DFAC_MSG_ACK:
    case (uint8_t)DFAC_MSG_NACK: {
        uint32_t ack_seq;
        int matched = 0;

        if (h.payload_len != DFAC_ACK_BYTES) {
            r->status = DFAC_ERR_LENGTH;
            break;
        }
        ack_seq = get_u32(pl);
        for (i = 0; i < DFAC_TX_QUEUE_DEPTH; i++) {
            dfac_tx_entry_t *e = &ctx->tx[i];
            if (e->in_use != 0u && e->seq == ack_seq &&
                e->dst == h.src_unit) {
                e->in_use = 0u;
                matched = 1;
                emit(ctx, (h.type == (uint8_t)DFAC_MSG_ACK)
                              ? DFAC_EVT_TX_ACKED : DFAC_EVT_TX_NACKED,
                     h.src_unit, 0u, pl[4], ack_seq, 0u, NULL, 0u);
                break;
            }
        }
        r->status = matched ? DFAC_OK : DFAC_ST_IGNORED;
        break;
    }
    case (uint8_t)DFAC_MSG_PARAM_SET:
    case (uint8_t)DFAC_MSG_PARAM_SYNC: {
        dfac_dedup_t *d = &ctx->dedup[h.src_unit];
        dedup_class_t cls;

        if (h.payload_len != DFAC_PARAM_BYTES) {
            reply(ctx, &h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_LENGTH);
            r->replied = 1u;
            r->reply_status = (uint8_t)DFAC_ERR_LENGTH;
            r->status = DFAC_ERR_LENGTH;
            break;
        }
        if (ctx->link_up == 0u) {
            reply(ctx, &h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ST_LINK_LOST);
            r->replied = 1u;
            r->reply_status = (uint8_t)DFAC_ST_LINK_LOST;
            r->status = DFAC_ST_LINK_LOST;
            break;
        }
        cls = dedup_classify(d, h.seq);
        if (cls != DEDUP_NEW) {
            uint8_t ack_status = (cls == DEDUP_DUP)
                                     ? (uint8_t)DFAC_ST_DUPLICATE
                                     : (uint8_t)DFAC_ST_STALE;
            ctx->stat_dup++;
            if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
                reply(ctx, &h, (uint8_t)DFAC_MSG_ACK, ack_status);
                r->replied = 1u;
                r->reply_status = ack_status;
            }
            r->status = (cls == DEDUP_DUP) ? DFAC_ST_DUPLICATE : DFAC_ST_STALE;
            break;
        }
        dedup_commit(d, h.seq);
        emit(ctx, DFAC_EVT_PARAM, h.src_unit, pl[2], (uint8_t)DFAC_OK, h.seq,
             0u, pl, h.payload_len);
        if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
            reply(ctx, &h, (uint8_t)DFAC_MSG_ACK, (uint8_t)DFAC_OK);
            r->replied = 1u;
            r->reply_status = (uint8_t)DFAC_OK;
        }
        r->status = DFAC_OK;
        break;
    }
    case (uint8_t)DFAC_MSG_SCENE_RELAY:
        (void)rx_scene(ctx, &h, pl, now_ms, r);
        break;
    case (uint8_t)DFAC_MSG_METER_TELEM:
        if (h.payload_len != DFAC_METER_BYTES) {
            if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
                reply(ctx, &h, (uint8_t)DFAC_MSG_NACK, (uint8_t)DFAC_ERR_LENGTH);
                r->replied = 1u;
                r->reply_status = (uint8_t)DFAC_ERR_LENGTH;
            }
            r->status = DFAC_ERR_LENGTH;
            break;
        }
        emit(ctx, DFAC_EVT_METER, h.src_unit, pl[0], (uint8_t)DFAC_OK, h.seq,
             0u, pl, h.payload_len);
        if ((h.flags & DFAC_FLAG_REQ_ACK) != 0u) {
            reply(ctx, &h, (uint8_t)DFAC_MSG_ACK, (uint8_t)DFAC_OK);
            r->replied = 1u;
            r->reply_status = (uint8_t)DFAC_OK;
        }
        r->status = DFAC_OK;
        break;
    default:
        r->status = DFAC_ERR_TYPE;
        break;
    }
    return r->status;
}

/* ------------------------------------------------------------------ */
/* Tick: scene timing + heartbeat watchdog + TX retries                */
/* ------------------------------------------------------------------ */
void dfac_tick(dfac_ctx_t *ctx, uint32_t now_ms)
{
    unsigned i;

    if (ctx == NULL) {
        return;
    }
    scene_step(ctx, now_ms);

    /* S7: heartbeat watchdog. Unsigned difference is wrap-safe. */
    if (ctx->link_up != 0u &&
        (uint32_t)(now_ms - ctx->last_heartbeat_ms) >
            (uint32_t)ctx->cfg.heartbeat_timeout_ms) {
        ctx->link_up = 0u;
        if (scene_active(ctx)) {
            scene_abort(ctx, DFAC_ST_LINK_LOST);
        }
        emit(ctx, DFAC_EVT_LINK_LOST, 0u, 0u, (uint8_t)DFAC_ST_LINK_LOST,
             0u, ctx->current_epoch, NULL, 0u);
    }

    for (i = 0; i < DFAC_TX_QUEUE_DEPTH; i++) {
        dfac_tx_entry_t *e = &ctx->tx[i];
        uint32_t to;

        if (e->in_use == 0u || !time_reached(now_ms, e->next_retry_ms)) {
            continue;
        }
        if (e->retries_done >= ctx->cfg.max_retries) {
            uint8_t etype = e->type;
            uint8_t edst = e->dst;
            uint32_t eseq = e->seq;
            uint8_t epl[DFAC_MAX_PAYLOAD];
            uint16_t eplen = e->payload_len;

            memcpy(epl, e->payload, eplen);
            e->in_use = 0u;
            ctx->stat_exhausted++;
            emit(ctx, DFAC_EVT_TX_EXHAUSTED, edst, 0u,
                 (uint8_t)DFAC_ST_LINK_LOST, eseq, 0u, NULL, 0u);
            if (etype == (uint8_t)DFAC_MSG_SCENE_RELAY) {
                /* S7: unacknowledged SCENE_RELAY -> local safe-state. */
                dfac_scene_t sc;
                if (dfac_scene_unpack(epl, eplen, &sc) == DFAC_OK) {
                    enter_safe(ctx, DFAC_ST_LINK_LOST, sc.channel, eseq,
                               sc.epoch_id);
                } else {
                    enter_safe(ctx, DFAC_ST_LINK_LOST, 0u, eseq, 0u);
                }
            }
            continue;
        }
        (void)tx_send(ctx, e, (uint8_t)(e->flags | DFAC_FLAG_IS_RETRY));
        e->retries_done++;
        ctx->stat_retry_tx++;
        /* Exponential backoff: base * 2^retries_done, capped. */
        to = (uint32_t)ctx->cfg.retry_timeout_ms << e->retries_done;
        if (to > ctx->cfg.retry_cap_ms) {
            to = ctx->cfg.retry_cap_ms;
        }
        e->next_retry_ms = now_ms + to;
    }
}
