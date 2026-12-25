/*
 * ctrl_dfac_bridge.c - GAP-13 / GAP-05 control-surface <-> UDP 0xDFAC bridge.
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror); zero dynamic allocation.
 */
#include "ctrl_dfac_bridge.h"

#include <math.h>
#include <string.h>

static void put_u16_be(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void put_u32_be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

cdfac_status_t cdfac_init(cdfac_ctx_t *ctx, dfac_ctx_t *dfac,
                          uint8_t remote_unit)
{
    if (ctx == NULL || dfac == NULL) {
        return CDFAC_ERR_NULL;
    }
    if (remote_unit >= DFAC_MAX_UNITS || remote_unit == dfac->unit_id) {
        return CDFAC_ERR_ARG;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->dfac = dfac;
    ctx->remote_unit = remote_unit;
    return CDFAC_OK;
}

cdfac_status_t cdfac_phase_to_csm_afe_ord(dfac_scene_phase_t phase,
                                          unsigned *ord_out)
{
    if (ord_out == NULL) {
        return CDFAC_ERR_NULL;
    }
    switch (phase) {
    case DFAC_SCENE_FADE_DOWN:
        *ord_out = 0u; /* mute_fade */
        return CDFAC_OK;
    case DFAC_SCENE_PHANTOM_DISCHARGE:
        *ord_out = 2u; /* discharge_wait */
        return CDFAC_OK;
    case DFAC_SCENE_RELAY_SETTLE:
        *ord_out = 4u; /* relay_settle */
        return CDFAC_OK;
    case DFAC_SCENE_APPLY_GAIN:
        *ord_out = 5u; /* gain_apply */
        return CDFAC_OK;
    case DFAC_SCENE_FADE_UP:
        *ord_out = 6u; /* fade_up */
        return CDFAC_OK;
    default:
        return CDFAC_ERR_ARG;
    }
}

const char *cdfac_ui_state_label(const cdfac_ctx_t *ctx, uint8_t ch,
                                 dfac_scene_phase_t active_phase)
{
    unsigned ord = 0u;
    const char *lbl;

    if (ctx == NULL || ch >= DFAC_MAX_CHANNELS) {
        return "INVALID";
    }
    if (ctx->ch[ch].confirm_state == CDFAC_ERROR_SAFE) {
        return "ERROR_SAFE";
    }
    if (ctx->ch[ch].confirm_state == CDFAC_UNCONFIRMED) {
        return "UNCONFIRMED";
    }
    if (cdfac_phase_to_csm_afe_ord(active_phase, &ord) == CDFAC_OK) {
        if (ord < (unsigned)csm_afe_sequence.count) {
            lbl = csm_afe_sequence.labels[ord];
            if (lbl != NULL) {
                return lbl;
            }
        }
    }
    if (ctx->ch[ch].confirm_state == CDFAC_PENDING_ACK) {
        return "PENDING";
    }
    return "CONFIRMED";
}

cdfac_status_t cdfac_request_remote_afe(cdfac_ctx_t *ctx, uint8_t ch,
                                        unsigned pad_ord,
                                        unsigned phantom_ord,
                                        unsigned input_sel_ord,
                                        double gain_db,
                                        uint32_t epoch_id,
                                        uint32_t now_ms,
                                        uint32_t *seq_out)
{
    const csm_param_t *p_gain;
    const csm_param_t *p_sel;
    double q_gain = 0.0;
    long long gx10;
    dfac_scene_t scene;
    uint32_t seq = 0u;
    csm_status_t cst;
    dfac_status_t dst;

    if (ctx == NULL || ctx->dfac == NULL) {
        return CDFAC_ERR_NULL;
    }
    if (ch >= DFAC_MAX_CHANNELS || input_sel_ord > 2u) {
        return CDFAC_ERR_ARG;
    }
    if (!csm_afe_interlock_ok(pad_ord, phantom_ord)) {
        return CDFAC_ERR_INTERLOCK;
    }
    if (input_sel_ord != 0u) {
        p_sel = csm_find_id("in.input_select");
        if (p_sel == NULL) {
            return CDFAC_ERR_CSM;
        }
        cst = csm_instance_ok(p_sel, CSM_SCOPE_CHANNEL_STRIP,
                              (unsigned)ch + 1u, 0u);
        if (cst != CSM_OK) {
            return CDFAC_ERR_CSM;
        }
    }
    if (ctx->ch[ch].has_pending != 0u) {
        return CDFAC_ERR_BUSY;
    }

    p_gain = csm_find_id("in.preamp_gain_db");
    if (p_gain == NULL) {
        return CDFAC_ERR_CSM;
    }
    cst = csm_quantize(p_gain, gain_db, &q_gain);
    if (cst != CSM_OK) {
        return CDFAC_ERR_CSM;
    }
    gx10 = (long long)floor(q_gain * 10.0 + 0.5);
    if (gx10 < (long long)DFAC_GAIN_MIN_X10) {
        gx10 = (long long)DFAC_GAIN_MIN_X10;
    }
    if (gx10 > (long long)DFAC_GAIN_MAX_X10) {
        gx10 = (long long)DFAC_GAIN_MAX_X10;
    }

    memset(&scene, 0, sizeof(scene));
    scene.channel = ch;
    scene.k_line = (pad_ord == 1u) ? 1u : 0u;
    scene.k_48v = (phantom_ord == 1u) ? 1u : 0u;
    scene.k_xfmr_sel = (uint8_t)input_sel_ord;
    scene.preamp_gain_db_x10 = (int16_t)gx10;
    scene.epoch_id = epoch_id;

    dst = dfac_send_scene(ctx->dfac, ctx->remote_unit, &scene, now_ms, &seq);
    if (dst != DFAC_OK) {
        ctx->ch[ch].last_status = dst;
        return CDFAC_ERR_DFAC;
    }

    ctx->ch[ch].confirm_state = CDFAC_PENDING_ACK;
    ctx->ch[ch].pending_seq = seq;
    ctx->ch[ch].has_pending = 1u;
    ctx->ch[ch].pending_scene = scene;
    ctx->ch[ch].last_status = DFAC_OK;
    if (seq_out != NULL) {
        *seq_out = seq;
    }
    return CDFAC_OK;
}

cdfac_status_t cdfac_on_ack_or_nack(cdfac_ctx_t *ctx, uint8_t reply_msg_type,
                                    uint32_t ack_seq, dfac_status_t status)
{
    unsigned i;
    int matched = 0;

    if (ctx == NULL) {
        return CDFAC_ERR_NULL;
    }
    if (reply_msg_type != (uint8_t)DFAC_MSG_ACK &&
        reply_msg_type != (uint8_t)DFAC_MSG_NACK) {
        return CDFAC_ERR_ARG;
    }

    for (i = 0u; i < DFAC_MAX_CHANNELS; i++) {
        cdfac_ch_state_t *c = &ctx->ch[i];
        if (c->has_pending == 0u || c->pending_seq != ack_seq) {
            continue;
        }
        matched = 1;
        c->has_pending = 0u;
        c->last_status = status;
        if (reply_msg_type == (uint8_t)DFAC_MSG_ACK &&
            (status == DFAC_OK || status == DFAC_ST_NOOP ||
             status == DFAC_ST_DUPLICATE || status == DFAC_ST_RESUMED)) {
            c->confirm_state = CDFAC_CONFIRMED;
            c->committed = c->pending_scene;
        } else {
            c->confirm_state = CDFAC_ERROR_SAFE;
        }
    }
    return matched ? CDFAC_OK : CDFAC_ERR_ARG;
}

void cdfac_on_tx_exhausted(cdfac_ctx_t *ctx, uint32_t seq)
{
    unsigned i;

    if (ctx == NULL) {
        return;
    }
    for (i = 0u; i < DFAC_MAX_CHANNELS; i++) {
        if (ctx->ch[i].has_pending != 0u && ctx->ch[i].pending_seq == seq) {
            ctx->ch[i].has_pending = 0u;
            ctx->ch[i].confirm_state = CDFAC_ERROR_SAFE;
            ctx->ch[i].last_status = DFAC_ST_LINK_LOST;
        }
    }
}

void cdfac_on_link_lost(cdfac_ctx_t *ctx)
{
    unsigned i;

    if (ctx == NULL) {
        return;
    }
    for (i = 0u; i < DFAC_MAX_CHANNELS; i++) {
        cdfac_ch_state_t *c = &ctx->ch[i];
        if (c->confirm_state != CDFAC_ERROR_SAFE) {
            c->confirm_state = CDFAC_UNCONFIRMED;
            c->has_pending = 0u;
            c->last_status = DFAC_ST_LINK_LOST;
        }
    }
}

void cdfac_on_dfac_event(cdfac_ctx_t *ctx, const dfac_event_t *evt)
{
    if (ctx == NULL || evt == NULL) {
        return;
    }
    switch (evt->type) {
    case DFAC_EVT_TX_ACKED:
        (void)cdfac_on_ack_or_nack(ctx, (uint8_t)DFAC_MSG_ACK, evt->seq,
                                   (dfac_status_t)evt->status);
        break;
    case DFAC_EVT_TX_NACKED:
        (void)cdfac_on_ack_or_nack(ctx, (uint8_t)DFAC_MSG_NACK, evt->seq,
                                   (dfac_status_t)evt->status);
        break;
    case DFAC_EVT_TX_EXHAUSTED:
        cdfac_on_tx_exhausted(ctx, evt->seq);
        break;
    case DFAC_EVT_LINK_LOST:
        cdfac_on_link_lost(ctx);
        break;
    default:
        break;
    }
}

cdfac_status_t cdfac_send_remote_param(cdfac_ctx_t *ctx, const char *param_id,
                                       unsigned scope, unsigned index,
                                       unsigned band, double value,
                                       uint32_t now_ms, uint32_t *seq_out,
                                       double *applied_out)
{
    const csm_param_t *p;
    uint32_t words[2];
    uint8_t pl[DFAC_PARAM_BYTES];
    csm_status_t cst;
    dfac_status_t dst;
    double applied = 0.0;

    if (ctx == NULL || ctx->dfac == NULL || param_id == NULL) {
        return CDFAC_ERR_NULL;
    }
    p = csm_find_id(param_id);
    if (p == NULL) {
        return CDFAC_ERR_CSM;
    }
    cst = csm_encode_number(p, scope, index, band, value, words, &applied);
    if (cst != CSM_OK) {
        return CDFAC_ERR_CSM;
    }

    /* DFAC_PARAM_BYTES: param_id u16, src_id u8, rsvd u8, val i32 (BE). */
    put_u16_be(&pl[0], p->num_id);
    pl[2] = (uint8_t)(index & 0xFFu);
    pl[3] = (uint8_t)(((scope & 0x0Fu) << 4) | (band & 0x0Fu));
    put_u32_be(&pl[4], words[1]);

    dst = dfac_tx_enqueue(ctx->dfac, (uint8_t)DFAC_MSG_PARAM_SET,
                          DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16,
                          ctx->remote_unit, pl, DFAC_PARAM_BYTES,
                          now_ms, seq_out);
    if (dst != DFAC_OK) {
        return CDFAC_ERR_DFAC;
    }
    if (applied_out != NULL) {
        *applied_out = applied;
    }
    return CDFAC_OK;
}
