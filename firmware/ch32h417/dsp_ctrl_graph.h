/*
 * dsp_ctrl_graph.h - ECO-005 / GAP-20 Canonical DSP Control Graph,
 *                    Scene Snapshot & External Control Surface Protocol v1.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 *
 * Implements:
 *   - Hardware capability descriptor (fixed_strip_order for v1 pilot bring-up,
 *     unlockable to full per-strip programmable order mux in Phase 2).
 *   - Per-strip ordered processing chain (EQ, COMP, DELAY, INSERT at any pos).
 *   - Directed crossbar routing DAG with DFS cycle prevention & Q2.30 gains.
 *   - Automatic Delay Compensation (PDC) with per-bus IEM bypass.
 *   - Stereo odd/even pair linking with constant-power pan & balance lowering.
 *   - Atomic scene snapshot save/recall with monotonic scene_epoch.
 *   - External control surface wire protocol v1 (SURF v1) frame codec/handler.
 */
#ifndef DSP_CTRL_GRAPH_H
#define DSP_CTRL_GRAPH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Geometry & numeric constants                                        */
/* ------------------------------------------------------------------ */
#define DCG_MAX_STRIPS          32u
#define DCG_MAX_BUSES           32u
#define DCG_MAX_NODES           (DCG_MAX_STRIPS + DCG_MAX_BUSES) /* 0..31 strips, 32..63 buses */
#define DCG_MAX_INSERTS         32u
#define DCG_MAX_CHAIN           6u
#define DCG_MAX_DELAY_SAMPLES   1024u  /* docs/11 §4 BRAM alignment line */

#define DCG_LAT_EQ_SAMPLES      1u     /* fpga/golden/contracts/biquad_cascade.yaml */
#define DCG_LAT_COMP_SAMPLES    1u     /* fpga/golden/contracts/compressor.yaml */
#define DCG_LAT_DELAY_BASE      0u

/* Q2.30 crosspoint gain words (tdm_crossbar_router.yaml) */
#define DCG_Q230_MUTE           0x00000000u
#define DCG_Q230_UNITY          0x40000000u  /* 2^30 exact */
#define DCG_Q230_MAX            0x7FFFFFFFu  /* 2^31 - 1 (+6.02 dB) */

/* SURF v1 wire protocol constants (docs/19 §4) */
#define DCG_SURF_MAGIC          0x5352u      /* "SR" */
#define DCG_SURF_VERSION        0x01u
#define DCG_SURF_HDR_BYTES      12u
#define DCG_SURF_CRC_BYTES      2u
#define DCG_SURF_MAX_PAYLOAD    64u
#define DCG_SURF_MAX_FRAME      (DCG_SURF_HDR_BYTES + DCG_SURF_MAX_PAYLOAD + DCG_SURF_CRC_BYTES)

/* ------------------------------------------------------------------ */
/* Status & enums                                                      */
/* ------------------------------------------------------------------ */
typedef enum {
    DCG_OK                = 0,
    DCG_ERR_NULL          = 1,
    DCG_ERR_ARG           = 2,
    DCG_ERR_FIXED_ORDER   = 3,   /* rejected by v1 caps.fixed_strip_order */
    DCG_ERR_DUP_BLOCK     = 4,   /* duplicate EQ/COMP/DELAY in one strip  */
    DCG_ERR_INSERT_IN_USE = 5,   /* insert slot already owned elsewhere   */
    DCG_ERR_CYCLE         = 6,   /* routing edge would create a feedback loop */
    DCG_ERR_BOUNDS        = 7,   /* buffer too small                      */
    DCG_ERR_PROTO         = 8,   /* bad magic/version/length/msg_type     */
    DCG_ERR_CRC           = 9    /* CRC-16 mismatch                       */
} dcg_status_t;

typedef enum {
    DCG_BLK_NONE   = 0,
    DCG_BLK_EQ     = 1,
    DCG_BLK_COMP   = 2,
    DCG_BLK_DELAY  = 3,
    DCG_BLK_INSERT = 4
} dcg_block_type_t;

typedef enum {
    DCG_SURF_HELLO           = 0x01,
    DCG_SURF_CAPS            = 0x02,
    DCG_SURF_PARAM_SET       = 0x03,
    DCG_SURF_STRIP_CHAIN_SET = 0x04,
    DCG_SURF_ROUTE_SET       = 0x05,
    DCG_SURF_SCENE_RECALL    = 0x06,
    DCG_SURF_ACK_NACK        = 0x07,
    DCG_SURF_METER_TELEM     = 0x08
} dcg_surf_msg_t;

/* ------------------------------------------------------------------ */
/* Data structures                                                     */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t  fixed_strip_order;    /* 1 = v1 pilot fixed EQ->COMP[->DELAY]; 0 = Phase 2 mux */
    uint8_t  stereo_comp_link;     /* 0 = v1 unlinked; 1 = Phase 2 shared sidechain */
    uint8_t  strip_count;          /* 1..DCG_MAX_STRIPS */
    uint8_t  bus_count;            /* 1..DCG_MAX_BUSES  */
    uint8_t  insert_slots;         /* 0..DCG_MAX_INSERTS */
    uint8_t  metadata_schema_ver;  /* params/control_metadata.yaml schema_version (=1) */
    uint16_t pdc_max_samples;      /* <= DCG_MAX_DELAY_SAMPLES */
} dcg_caps_t;

typedef struct {
    uint8_t type;     /* dcg_block_type_t */
    uint8_t slot_id;  /* insert slot index when type == DCG_BLK_INSERT, else 0 */
} dcg_block_t;

typedef struct {
    dcg_block_t chain[DCG_MAX_CHAIN];
    uint8_t     chain_len;
    uint16_t    manual_delay_samples;
    uint16_t    pdc_delay_samples;
    uint16_t    total_latency_samples;
    uint8_t     dirty;
} dcg_strip_t;

typedef struct {
    uint8_t     schema_version;
    uint16_t    stereo_link_mask;
    uint32_t    bus_pdc_bypass_mask;
    uint8_t     chain_len[DCG_MAX_STRIPS];
    dcg_block_t chains[DCG_MAX_STRIPS][DCG_MAX_CHAIN];
    uint16_t    manual_delay[DCG_MAX_STRIPS];
    uint32_t    routes[DCG_MAX_NODES][DCG_MAX_NODES];
} dcg_scene_t;

typedef struct {
    dcg_caps_t  caps;
    dcg_strip_t strips[DCG_MAX_STRIPS];
    uint16_t    insert_latency[DCG_MAX_INSERTS];
    uint16_t    stereo_link_mask;       /* bit k => strips (2k, 2k+1) linked */
    uint32_t    bus_pdc_bypass_mask;    /* bit b => bus b excluded from PDC  */
    uint32_t    routes[DCG_MAX_NODES][DCG_MAX_NODES];
    uint16_t    scene_epoch;
    uint8_t     routes_dirty;
} dcg_ctx_t;

typedef struct {
    uint16_t magic;
    uint8_t  version;
    uint8_t  msg_type;
    uint32_t seq;
    uint16_t scene_epoch;
    uint16_t payload_len;
} dcg_surf_hdr_t;

/* ------------------------------------------------------------------ */
/* Core graph API                                                      */
/* ------------------------------------------------------------------ */
dcg_caps_t dcg_caps_v1_pilot(void);
dcg_caps_t dcg_caps_phase2_default(void);

dcg_status_t dcg_init(dcg_ctx_t *ctx, const dcg_caps_t *caps);
dcg_status_t dcg_set_insert_latency(dcg_ctx_t *ctx, uint8_t slot_id,
                                    uint16_t latency_samples);
dcg_status_t dcg_set_manual_delay(dcg_ctx_t *ctx, uint8_t strip_idx,
                                  uint16_t delay_samples);
dcg_status_t dcg_set_bus_pdc_bypass(dcg_ctx_t *ctx, uint8_t bus_idx,
                                    uint8_t bypass);

/* Validate & apply an ordered processing chain to a strip (and its stereo
 * partner if linked; linked inserts use even slot on L and slot+1 on R). */
dcg_status_t dcg_set_strip_chain(dcg_ctx_t *ctx, uint8_t strip_idx,
                                 const dcg_block_t *chain, uint8_t chain_len);

/* Link/unlink adjacent odd/even pair (2*pair_idx, 2*pair_idx+1). */
dcg_status_t dcg_set_stereo_link(dcg_ctx_t *ctx, uint8_t pair_idx,
                                 uint8_t enable);

/* Directed crossbar routing with DFS cycle rejection.
 * Node indices: 0..strip_count-1 = strips; DCG_MAX_STRIPS..DCG_MAX_STRIPS+bus_count-1 = buses. */
dcg_status_t dcg_set_route(dcg_ctx_t *ctx, uint8_t src_node, uint8_t dst_node,
                           uint32_t gain_q230);

/* Constant-power (-3 dB) mono pan -> stereo destination pair (dst_l, dst_r).
 * fader_lin in [0.0, 2.0), pan in [-1.0 (L), +1.0 (R)]. */
dcg_status_t dcg_set_mono_pan_route(dcg_ctx_t *ctx, uint8_t src_strip,
                                    uint8_t dst_l, uint8_t dst_r,
                                    double fader_lin, double pan);

/* Stereo balance -> stereo destination pair (dst_l, dst_r).
 * pair_idx links strips (2*pair_idx, 2*pair_idx+1); balance in [-1.0, +1.0]. */
dcg_status_t dcg_set_stereo_balance_route(dcg_ctx_t *ctx, uint8_t pair_idx,
                                          uint8_t dst_l, uint8_t dst_r,
                                          double fader_lin, double balance);

/* Recompute per-strip latency and PDC alignment delays across active routes. */
void dcg_recompute_pdc(dcg_ctx_t *ctx);

/* Commit staged changes (bumps scene_epoch and clears dirty flags). */
uint16_t dcg_commit(dcg_ctx_t *ctx);

/* Scene snapshot save & validated atomic recall. */
dcg_status_t dcg_scene_save(const dcg_ctx_t *ctx, dcg_scene_t *snap);
dcg_status_t dcg_scene_recall(dcg_ctx_t *ctx, const dcg_scene_t *snap);

/* ------------------------------------------------------------------ */
/* External Control Surface Wire Protocol v1 (SURF v1)                 */
/* ------------------------------------------------------------------ */
uint16_t dcg_crc16_ccitt(const uint8_t *data, size_t len);

dcg_status_t dcg_surf_decode_header(const uint8_t *frame, size_t frame_len,
                                    dcg_surf_hdr_t *hdr_out);

dcg_status_t dcg_surf_encode_hello(uint32_t seq, uint16_t subscribe_mask,
                                   uint8_t *out, size_t out_cap, size_t *out_len);

dcg_status_t dcg_surf_encode_caps(const dcg_ctx_t *ctx, uint32_t seq,
                                  uint8_t *out, size_t out_cap, size_t *out_len);

dcg_status_t dcg_surf_encode_strip_chain(uint32_t seq, uint16_t epoch,
                                         uint8_t strip_idx,
                                         const dcg_block_t *chain, uint8_t chain_len,
                                         uint8_t *out, size_t out_cap, size_t *out_len);

dcg_status_t dcg_surf_encode_param(uint32_t seq, uint16_t epoch, uint16_t id,
                                   uint8_t scope, uint8_t index, uint8_t band,
                                   int32_t value, uint8_t *out, size_t cap, size_t *len);
dcg_status_t dcg_surf_encode_route(uint32_t seq, uint16_t epoch,
                                   uint8_t src_node, uint8_t dst_node,
                                   uint32_t gain_q230,
                                   uint8_t *out, size_t out_cap, size_t *out_len);

dcg_status_t dcg_surf_encode_ack(uint32_t seq, uint32_t acked_seq,
                                 dcg_status_t status, uint16_t applied_epoch,
                                 uint8_t *out, size_t out_cap, size_t *out_len);

/* Process an incoming SURF v1 frame against ctx and produce a reply frame. */
dcg_status_t dcg_surf_handle_frame(dcg_ctx_t *ctx,
                                   const uint8_t *rx, size_t rx_len,
                                   uint8_t *tx_out, size_t tx_cap, size_t *tx_len);

#ifdef __cplusplus
}
#endif
#endif /* DSP_CTRL_GRAPH_H */
