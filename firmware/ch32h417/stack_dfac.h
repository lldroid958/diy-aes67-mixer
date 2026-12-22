/*
 * stack_dfac.h - UDP 0xDFAC stacking protocol core (GAP-05)
 *
 * Repo   : diy-aes67-mixer  (docs/05-stacking-protocol.md,
 *                            docs/08-analog-headroom-and-clock-servo.md)
 * Target : CH32H417 stacking firmware + host unit tests.
 *
 * Pure portable C99. No RTOS, no lwIP, no sockets, no dynamic allocation.
 * All state lives in the caller-provided fixed-size dfac_ctx_t.
 *
 * Wire header (docs/05 section 5), 12 bytes, network byte order:
 *   off 0..1   Magic          u16 = 0xDFAC
 *   off 2      Ver[7:4] | Type[3:0]  (4-bit version, 4-bit type)
 *   off 3      Flags          u8
 *   off 4..7   Sequence       u32
 *   off 8      Src Unit       u8
 *   off 9      Dst Unit       u8
 *   off 10..11 Payload Len    u16 (payload bytes only, CRC trailer excluded)
 *
 * Optional CRC-16/CCITT-FALSE trailer (2 bytes, big-endian) is present iff
 * FLAG_CRC16 is set. It covers header+payload (the flags byte including the
 * CRC bit itself). Payload Length never counts the trailer, so a v1 reader
 * that ignores the flag still parses the payload safely ("header-length
 * safe" trailer).
 */
#ifndef STACK_DFAC_H
#define STACK_DFAC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Wire constants                                                      */
/* ------------------------------------------------------------------ */
#define DFAC_MAGIC            0xDFACu
#define DFAC_VERSION          1u      /* 4-bit field */
#define DFAC_UDP_PORT         57260U  /* must equal STACK_UDP_PORT (aes67_config.h) */
#ifdef STACK_UDP_PORT
#if (STACK_UDP_PORT + 0) != 57260
#error "STACK_UDP_PORT / DFAC_UDP_PORT mismatch (docs/05 section 5)"
#endif
#endif

#define DFAC_HEADER_BYTES     12u
#define DFAC_CRC_BYTES        2u
#define DFAC_MAX_PAYLOAD      64u     /* v1 profile cap; all v1 messages <= 64 B */
#define DFAC_MAX_FRAME        (DFAC_HEADER_BYTES + DFAC_MAX_PAYLOAD + DFAC_CRC_BYTES)

#define DFAC_OFF_MAGIC        0u
#define DFAC_OFF_VERTYPE      2u
#define DFAC_OFF_FLAGS        3u
#define DFAC_OFF_SEQ          4u
#define DFAC_OFF_SRC          8u
#define DFAC_OFF_DST          9u
#define DFAC_OFF_PLEN         10u
#define DFAC_OFF_PAYLOAD      12u

/* Message types (4-bit). HEARTBEAT carries ROLE (docs/05). */
typedef enum {
    DFAC_MSG_HEARTBEAT   = 0x0,
    DFAC_MSG_PARAM_SET   = 0x1,
    DFAC_MSG_PARAM_SYNC  = 0x2,
    DFAC_MSG_SCENE_RELAY = 0x3,
    DFAC_MSG_METER_TELEM = 0x4,
    DFAC_MSG_ACK         = 0x5,
    DFAC_MSG_NACK        = 0x6
    /* 0x7..0xF reserved, rejected by dfac_decode() */
} dfac_msg_type_t;

/* Flags (byte 3). Bits 4..7 reserved: TX must send 0, RX rejects non-zero. */
#define DFAC_FLAG_REQ_ACK       0x01u
#define DFAC_FLAG_IS_RETRY      0x02u
#define DFAC_FLAG_SAFE_FALLBACK 0x04u  /* sender is in local safe/fallback state */
#define DFAC_FLAG_CRC16         0x08u  /* CRC-16/CCITT-FALSE trailer present     */
#define DFAC_FLAG_RESERVED_MASK 0xF0u

/* Fixed payload sizes (v1 structs, big-endian, no implicit padding). */
#define DFAC_HEARTBEAT_BYTES  10u  /* role u8, state u8, boot_id u32, epoch u32   */
#define DFAC_PARAM_BYTES      8u   /* param_id u16, src_id u8, rsvd u8, val i32   */
#define DFAC_SCENE_BYTES      10u  /* see dfac_scene_t                            */
#define DFAC_METER_BYTES      8u   /* ch u8, flags u8, rms i16, peak i16, clips u16 */
#define DFAC_ACK_BYTES        6u   /* ack_seq u32, status u8, orig_type u8        */

/* HEARTBEAT role / state bits */
#define DFAC_ROLE_MASTER        0u
#define DFAC_ROLE_WORKER        1u
#define DFAC_HB_PTP_LOCK        0x01u
#define DFAC_HB_SAFE_FALLBACK   0x02u

/* Sizing (fixed, no heap) */
#define DFAC_MAX_UNITS        8u   /* valid unit ids 0..7; 0xFF = broadcast dst */
#define DFAC_MAX_CHANNELS     16u  /* B:In 1-16 -> channel index 0..15          */
#define DFAC_TX_QUEUE_DEPTH   8u
#define DFAC_DEDUP_WINDOW     32u  /* sliding window, bits of last 32 seq/src   */
#define DFAC_UNIT_BROADCAST   0xFFu

/* Preamp gain limits, 0.1 dB units. Covers THAT6263 (-8..+34 dB) and
 * THAT1580/PGA2500 (0..+65 dB) pending GAP-06. */
#define DFAC_GAIN_MIN_X10     (-80)
#define DFAC_GAIN_MAX_X10     650

/* ------------------------------------------------------------------ */
/* Status codes (also carried in ACK/NACK payload status byte)         */
/* ------------------------------------------------------------------ */
typedef enum {
    DFAC_OK = 0,
    DFAC_ERR_NULL       = 1,   /* NULL argument                              */
    DFAC_ERR_BOUNDS     = 2,   /* buffer < 12 B or out_cap too small         */
    DFAC_ERR_MAGIC      = 3,
    DFAC_ERR_VERSION    = 4,
    DFAC_ERR_TYPE       = 5,
    DFAC_ERR_FLAGS      = 6,   /* reserved flag bits set                     */
    DFAC_ERR_LENGTH     = 7,   /* truncation / trailing bytes / plen > cap   */
    DFAC_ERR_CRC        = 8,
    DFAC_ERR_PARAM      = 9,   /* payload field out of range                 */
    DFAC_ERR_BUSY       = 10,  /* scene sequencer mid-transition             */
    DFAC_ERR_NO_SPACE   = 11,  /* TX queue full                              */
    DFAC_ERR_HW         = 12,  /* HAL callback failed / interlock violation  */
    DFAC_ST_DUPLICATE   = 13,  /* retry of an already-executed seq (ACKed)   */
    DFAC_ST_STALE       = 14,  /* seq older than dedup window (ACKed, no-op) */
    DFAC_ST_INTERLOCK   = 15,  /* k_line=1 & k_48v=1 coerced to k_48v=0      */
    DFAC_ST_LINK_LOST   = 16,  /* heartbeat timeout; relays frozen           */
    DFAC_ST_STALE_EPOCH = 17,  /* epoch_id older than last accepted epoch    */
    DFAC_ST_IGNORED     = 18,  /* not for this unit / own loopback           */
    DFAC_ST_RESUMED     = 19,  /* retry resumed an aborted (ERROR_SAFE) scene */
    DFAC_ST_PROTO       = 20,  /* e.g. SCENE_RELAY without FLAG_REQ_ACK      */
    DFAC_ST_NOOP        = 21   /* target already committed, no transition    */
} dfac_status_t;

/* Safe-state sequencer phases (docs/08 section 1.B / docs/05 section 4). */
typedef enum {
    DFAC_SCENE_IDLE = 0,
    DFAC_SCENE_FADE_DOWN,
    DFAC_SCENE_PHANTOM_DISCHARGE,
    DFAC_SCENE_RELAY_SETTLE,
    DFAC_SCENE_APPLY_GAIN,
    DFAC_SCENE_FADE_UP,
    DFAC_SCENE_ERROR_SAFE        /* frozen: relays untouched, channel muted  */
} dfac_scene_phase_t;

typedef enum { DFAC_LINK_LOST = 0, DFAC_LINK_UP = 1 } dfac_link_state_t;

/* ------------------------------------------------------------------ */
/* Wire structs                                                        */
/* ------------------------------------------------------------------ */
typedef struct {
    uint16_t magic;
    uint8_t  ver;
    uint8_t  type;
    uint8_t  flags;
    uint32_t seq;
    uint8_t  src_unit;
    uint8_t  dst_unit;
    uint16_t payload_len;
    uint8_t  crc_present;
    uint16_t crc;                /* received trailer value (0 if absent)     */
} dfac_header_t;

/* SCENE_RELAY payload: ch u8, k_line u8, k_48v u8, k_xfmr_sel u8,
 * preamp_gain_db_x10 i16, epoch_id u32. k_xfmr_sel: 0=front XLR,
 * 1=K_XFMR_A, 2=K_XFMR_B (4x2 vocal transformer matrix). */
typedef struct {
    uint8_t  channel;            /* 0..15 */
    uint8_t  k_line;             /* 0=PAD_OUT, 1=PAD_IN (-20 dB) */
    uint8_t  k_48v;              /* 0=OFF, 1=ON; k_line=1 forces 0 */
    uint8_t  k_xfmr_sel;         /* 0..2 */
    int16_t  preamp_gain_db_x10; /* 0.1 dB steps */
    uint32_t epoch_id;           /* monotonic scene generation */
} dfac_scene_t;

/* ------------------------------------------------------------------ */
/* Platform glue (all optional; NULL callbacks are safe no-ops)        */
/* ------------------------------------------------------------------ */
/* Emit one UDP datagram to dst_unit on port DFAC_UDP_PORT. Return 0 on OK.
 * Implemented by the platform (lwIP raw UDP / FPGA SPI2 bridge / test). */
typedef int (*dfac_send_fn)(void *user, const uint8_t *frame, size_t frame_len,
                            uint8_t dst_unit);

typedef enum {
    DFAC_EVT_LINK_LOST = 0,      /* heartbeat timeout; relays frozen         */
    DFAC_EVT_LINK_RECOVERED,     /* first/renewed heartbeat after loss       */
    DFAC_EVT_SCENE_APPLIED,      /* full safe sequence completed             */
    DFAC_EVT_SCENE_ABORTED,      /* ERROR_SAFE entered (link loss / HW fault) */
    DFAC_EVT_TX_ACKED,
    DFAC_EVT_TX_NACKED,
    DFAC_EVT_TX_EXHAUSTED,       /* max_retries exceeded, entry dropped      */
    DFAC_EVT_PARAM,              /* PARAM_SET/PARAM_SYNC accepted (payload)  */
    DFAC_EVT_METER               /* METER_TELEM received (payload)           */
} dfac_event_type_t;

typedef struct {
    dfac_event_type_t type;
    uint8_t  unit;               /* peer unit id                             */
    uint8_t  channel;
    uint8_t  status;             /* dfac_status_t for abort/nack events      */
    uint32_t seq;
    uint32_t epoch;
    const uint8_t *payload;      /* PARAM/METER only, valid during callback  */
    uint16_t payload_len;
} dfac_event_t;

typedef void (*dfac_event_fn)(void *user, const dfac_event_t *evt);

/* Local relay/latch HAL. relay_write must drive the 74HC595 chain with the
 * hardware interlock (K_LINE=1 blocks K_48V=1) as an independent backstop.
 * mute(1) starts the audio-path fade-down ramp; the core waits the
 * configured fade time before touching any relay. Return 0 on success. */
typedef struct {
    void *user;
    int (*relay_write)(void *user, uint8_t ch, uint8_t k_line, uint8_t k_48v,
                       uint8_t k_xfmr_sel);
    int (*gain_write)(void *user, uint8_t ch, int16_t gain_db_x10);
    int (*mute)(void *user, uint8_t ch, uint8_t muted);
} dfac_hal_t;

/* ------------------------------------------------------------------ */
/* Configuration (clamped to docs/08 ranges at init)                   */
/* ------------------------------------------------------------------ */
typedef struct {
    uint16_t fade_down_ms;         /* 10..20, default 15 */
    uint16_t fade_up_ms;           /* 10..20, default 15 */
    uint16_t discharge_ms;         /* 200..500, default 300 */
    uint16_t relay_settle_ms;      /* 10..15, default 12 */
    uint16_t retry_timeout_ms;     /* base retry timeout, default 50 */
    uint16_t retry_cap_ms;         /* exponential backoff cap, default 400 */
    uint8_t  max_retries;          /* 0..15, default 4 (5 total sends) */
    uint16_t heartbeat_timeout_ms; /* default 1000 (link lost when exceeded) */
} dfac_config_t;

/* ------------------------------------------------------------------ */
/* Fixed-size core state (no heap anywhere)                            */
/* ------------------------------------------------------------------ */
/* Per-source sliding-window dedup: bit i of window => (top_seq - i) was
 * accepted-and-executed. u32 serial arithmetic handles wraparound. */
typedef struct {
    uint8_t  valid;
    uint8_t  boot_valid;
    uint32_t top_seq;
    uint32_t window;
    uint32_t boot_id;              /* heartbeat boot change resets window */
} dfac_dedup_t;

typedef struct {
    uint8_t  in_use;
    uint8_t  type;
    uint8_t  flags;                /* original flags (IS_RETRY added on wire) */
    uint8_t  dst;
    uint32_t seq;
    uint16_t payload_len;
    uint8_t  payload[DFAC_MAX_PAYLOAD];
    uint8_t  retries_done;
    uint32_t next_retry_ms;
} dfac_tx_entry_t;

/* Last committed local hardware state per channel (relay ownership is
 * strictly local, docs/05 section 4). */
typedef struct {
    uint8_t k_line;
    uint8_t k_48v;
    uint8_t k_xfmr_sel;
    uint8_t muted;
    int16_t gain_db_x10;
} dfac_chan_state_t;

typedef struct {
    dfac_scene_phase_t phase;
    uint8_t  channel;
    uint8_t  src_unit;
    uint32_t seq;                  /* seq of the accepted command */
    dfac_scene_t target;           /* interlock-coerced target */
    uint32_t stage_start_ms;
    uint32_t deadline_ms;          /* scheduled boundary, tick-rate independent */
} dfac_scene_sm_t;

typedef struct {
    dfac_config_t   cfg;
    uint8_t         unit_id;
    dfac_hal_t      hal;
    dfac_send_fn    send;
    void           *send_user;
    dfac_event_fn   on_event;
    void           *event_user;
    uint32_t        next_seq;
    dfac_dedup_t    dedup[DFAC_MAX_UNITS];
    dfac_tx_entry_t tx[DFAC_TX_QUEUE_DEPTH];
    dfac_scene_sm_t scene;
    dfac_chan_state_t chan[DFAC_MAX_CHANNELS];
    uint8_t         link_up;       /* 0 until first heartbeat */
    uint32_t        last_heartbeat_ms;
    uint32_t        current_epoch;
    uint32_t        stat_rx_ok;
    uint32_t        stat_rx_err;
    uint32_t        stat_dup;
    uint32_t        stat_retry_tx;
    uint32_t        stat_exhausted;
} dfac_ctx_t;

typedef struct {
    dfac_status_t status;          /* outcome for this datagram */
    dfac_header_t hdr;             /* valid unless wire error (status 1..8) */
    uint8_t       replied;         /* ACK/NACK emitted */
    uint8_t       reply_status;    /* status byte placed in ACK/NACK */
} dfac_rx_result_t;

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */
/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, xorout 0. */
uint16_t dfac_crc16(const uint8_t *data, size_t len);

dfac_status_t dfac_encode(uint8_t type, uint8_t flags, uint32_t seq,
                          uint8_t src, uint8_t dst,
                          const uint8_t *payload, uint16_t payload_len,
                          uint8_t *out, size_t out_cap, size_t *out_len);

/* Strict: len must equal 12 + payload_len (+2 if CRC flag). payload_out
 * points into buf (NULL when payload_len == 0). */
dfac_status_t dfac_decode(const uint8_t *buf, size_t len,
                          dfac_header_t *hdr, const uint8_t **payload_out);

dfac_status_t dfac_scene_pack(const dfac_scene_t *s, uint8_t *out10);
dfac_status_t dfac_scene_unpack(const uint8_t *buf, uint16_t len,
                                dfac_scene_t *s);

void dfac_config_default(dfac_config_t *cfg);

/* cfg NULL -> defaults. hal/send/on_event NULL -> no-op. Clamps timing to
 * docs/08 ranges. Initial state: relays de-energized, gain 0, unmuted,
 * link LOST (commands rejected until first heartbeat). */
dfac_status_t dfac_init(dfac_ctx_t *ctx, uint8_t unit_id,
                        const dfac_config_t *cfg, const dfac_hal_t *hal,
                        dfac_send_fn send, void *send_user,
                        dfac_event_fn on_event, void *event_user);

/* Feed one received UDP datagram. Decodes, dedups, interlock-checks,
 * starts the safe sequencer, auto-ACK/NACKs, updates the link watchdog. */
dfac_status_t dfac_rx(dfac_ctx_t *ctx, const uint8_t *buf, size_t len,
                      uint32_t now_ms, dfac_rx_result_t *res);

/* Drive scene timing, heartbeat watchdog and TX retries. Call >= 1 kHz.
 * u32 ms timestamps: unsigned-difference comparisons are wrap-safe for
 * intervals < 2^31 ms (~24.8 days). */
void dfac_tick(dfac_ctx_t *ctx, uint32_t now_ms);

/* Reliable TX: forces FLAG_REQ_ACK, assigns seq, sends immediately,
 * queues for exponential-backoff retry until ACKed or exhausted. */
dfac_status_t dfac_tx_enqueue(dfac_ctx_t *ctx, uint8_t type, uint8_t flags,
                              uint8_t dst, const uint8_t *payload,
                              uint16_t payload_len, uint32_t now_ms,
                              uint32_t *seq_out);

/* Controller helpers. */
dfac_status_t dfac_send_scene(dfac_ctx_t *ctx, uint8_t dst,
                              const dfac_scene_t *scene, uint32_t now_ms,
                              uint32_t *seq_out);
dfac_status_t dfac_send_heartbeat(dfac_ctx_t *ctx, uint8_t dst, uint8_t role,
                                  uint8_t state_bits, uint32_t boot_id,
                                  uint32_t epoch, uint32_t now_ms);

dfac_link_state_t dfac_link_state(const dfac_ctx_t *ctx);

#ifdef __cplusplus
}
#endif
#endif /* STACK_DFAC_H */
