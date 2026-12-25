/*
 * ctrl_dfac_bridge.h - GAP-13 / GAP-05 control-surface <-> UDP 0xDFAC bridge.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 * Bridges ctrl_surface_map.{h,c} (ECO-002 / GAP-13 parameter validation,
 * interlocks, and UI labels) to stack_dfac.{h,c} (UDP 0xDFAC reliable transport,
 * GAP-05 ACK/retry/safe-state).
 *
 * Remote B: preamp / +48 V / pad / XFMR states stay CDFAC_UNCONFIRMED until a
 * matching DFAC_MSG_ACK confirms execution; NACK or TX exhaustion transitions
 * the channel to CDFAC_ERROR_SAFE; link loss demotes confirmed/pending channels
 * to CDFAC_UNCONFIRMED while preserving CDFAC_ERROR_SAFE (ECO-002 §4, GAP-05).
 */
#ifndef CTRL_DFAC_BRIDGE_H
#define CTRL_DFAC_BRIDGE_H

#include "ctrl_surface_map.h"
#include "stack_dfac.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CDFAC_UNCONFIRMED = 0,
    CDFAC_PENDING_ACK = 1,
    CDFAC_CONFIRMED   = 2,
    CDFAC_ERROR_SAFE  = 3
} cdfac_confirm_state_t;

typedef enum {
    CDFAC_OK            = 0,
    CDFAC_ERR_NULL      = 1,
    CDFAC_ERR_ARG       = 2,
    CDFAC_ERR_INTERLOCK = 3,
    CDFAC_ERR_BUSY      = 4,
    CDFAC_ERR_CSM       = 5,
    CDFAC_ERR_DFAC      = 6
} cdfac_status_t;

typedef struct {
    cdfac_confirm_state_t confirm_state;
    uint32_t              pending_seq;
    uint8_t               has_pending;
    dfac_scene_t          pending_scene;
    dfac_scene_t          committed;
    dfac_status_t         last_status;
} cdfac_ch_state_t;

typedef struct {
    dfac_ctx_t       *dfac;
    uint8_t           remote_unit;
    cdfac_ch_state_t  ch[DFAC_MAX_CHANNELS];
} cdfac_ctx_t;

/* Initialize bridge bound to an initialized dfac_ctx_t and target remote unit. */
cdfac_status_t cdfac_init(cdfac_ctx_t *ctx, dfac_ctx_t *dfac,
                          uint8_t remote_unit);

/* Map a stack_dfac safe-sequence phase to a csm_afe_sequence ordinal (0..6).
 * Returns CDFAC_ERR_ARG for DFAC_SCENE_IDLE and DFAC_SCENE_ERROR_SAFE. */
cdfac_status_t cdfac_phase_to_csm_afe_ord(dfac_scene_phase_t phase,
                                          unsigned *ord_out);

/* Return UI state label for remote channel `ch`:
 *   "ERROR_SAFE" > "UNCONFIRMED" > active csm_afe_sequence label >
 *   "PENDING" > "CONFIRMED". */
const char *cdfac_ui_state_label(const cdfac_ctx_t *ctx, uint8_t ch,
                                 dfac_scene_phase_t active_phase);

/* Validate interlock, Ch1-4 XFMR scope, and preamp gain grid, then transmit a
 * SCENE_RELAY command via dfac_send_scene() (enforces REQ_ACK + CRC16).
 * `input_sel_ord`: 0 = front XLR, 1 = K_XFMR_A, 2 = K_XFMR_B. */
cdfac_status_t cdfac_request_remote_afe(cdfac_ctx_t *ctx, uint8_t ch,
                                        unsigned pad_ord,
                                        unsigned phantom_ord,
                                        unsigned input_sel_ord,
                                        double gain_db,
                                        uint32_t epoch_id,
                                        uint32_t now_ms,
                                        uint32_t *seq_out);

/* Update per-channel confirmation state from a raw ACK/NACK status tuple. */
cdfac_status_t cdfac_on_ack_or_nack(cdfac_ctx_t *ctx, uint8_t reply_msg_type,
                                    uint32_t ack_seq, dfac_status_t status);

/* Handle stack_dfac event callbacks (TX_ACKED, TX_NACKED, TX_EXHAUSTED,
 * LINK_LOST) directly. */
void cdfac_on_dfac_event(cdfac_ctx_t *ctx, const dfac_event_t *evt);

/* Mark any pending channel with matching sequence as CDFAC_ERROR_SAFE. */
void cdfac_on_tx_exhausted(cdfac_ctx_t *ctx, uint32_t seq);

/* Demote CONFIRMED/PENDING_ACK channels to UNCONFIRMED; keep ERROR_SAFE. */
void cdfac_on_link_lost(cdfac_ctx_t *ctx);

/* Validate & encode a numeric parameter via ctrl_surface_map and transmit a
 * reliable DFAC_MSG_PARAM_SET packet (REQ_ACK + CRC16) via dfac_tx_enqueue.
 * Payload matches DFAC_PARAM_BYTES: param_id u16, src_id u8, rsvd u8, val i32. */
cdfac_status_t cdfac_send_remote_param(cdfac_ctx_t *ctx, const char *param_id,
                                       unsigned scope, unsigned index,
                                       unsigned band, double value,
                                       uint32_t now_ms, uint32_t *seq_out,
                                       double *applied_out);

#ifdef __cplusplus
}
#endif
#endif /* CTRL_DFAC_BRIDGE_H */
