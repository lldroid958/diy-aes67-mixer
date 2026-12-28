/*
 * mixer_ctrl_app.h - CH32H417 Unified Control-Plane Runtime.
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 * Wires together the existing firmware/ch32h417/ modules under injected
 * transport callbacks (SPI2 full-duplex transfer, UDP TX, monotonic ms tick):
 *   - ctrl_surface_map  : parameter bounds/steps/enums, 32-encoder paging,
 *                         +48 V / pad interlocks and UI sequence labels
 *   - fpga_ctrl_spi     : SPI2 shadow register cache, dirty-flag coalescing,
 *                         atomic bank-commit framing, BUSY polling & CRC retry
 *   - ctrl_dfac_bridge  : Unit A/B UDP 0xDFAC SCENE_RELAY ACK/retry, dedup,
 *     + stack_dfac        and ERROR_SAFE failover
 *   - aes67_sdp_sap     : periodic SAP/SDP stream announcement & peer discovery
 *
 * All timestamps are uint32_t monotonic milliseconds; interval checks use
 * wrap-safe unsigned/signed modular arithmetic (< 2^31 ms).
 */
#ifndef MIXER_CTRL_APP_H
#define MIXER_CTRL_APP_H

#include "aes67_config.h"
#include "aes67_sdp_sap.h"
#include "ctrl_dfac_bridge.h"
#include "ctrl_surface_map.h"
#include "fpga_ctrl_spi.h"
#include "stack_dfac.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Geometry and defaults (params/control_metadata.yaml, aes67_config.h)*/
/* ------------------------------------------------------------------ */
#define MCA_STRIPS_TOTAL            32u
#define MCA_STRIPS_VISIBLE          8u
#define MCA_ENCODERS_PER_STRIP      4u
#define MCA_ENCODERS_TOTAL          (MCA_STRIPS_VISIBLE * MCA_ENCODERS_PER_STRIP)
#define MCA_STRIP_BANKS             (MCA_STRIPS_TOTAL / MCA_STRIPS_VISIBLE)

#define MCA_LOCAL_CH_COUNT          16u  /* A:In 1-16 on Unit A */
#define MCA_REMOTE_CH_COUNT         16u  /* B:In 1-16 on Unit B (0xDFAC 0..15) */
#define MCA_SPI_SLOTS               (FPGA_SPI_REG_NUM_REGS / CSM_DESC_WORDS)

/* ASSUMPTION: 250 ms heartbeat gives 4x margin under the 1000 ms
 * stack_dfac default heartbeat watchdog timeout. */
#define MCA_DEFAULT_HB_INTERVAL_MS  250u
#define MCA_DEFAULT_SPI_MAX_RETRIES 3u
#define MCA_MAX_SPI_RETRIES         15u
#define MCA_SAP_MCAST_IP            0xEFFFFFFFu  /* 239.255.255.255 */

/* ------------------------------------------------------------------ */
/* Status, paging, SPI state, and event enums                          */
/* ------------------------------------------------------------------ */
typedef enum {
    MCA_OK                 = 0,
    MCA_ERR_NULL           = 1,
    MCA_ERR_ARG            = 2,
    MCA_ERR_CSM            = 3,
    MCA_ERR_UNCONTRACTED   = 4,   /* GAP-06 null-range param (e.g. trim) */
    MCA_ERR_UNSUPPORTED    = 5,   /* surface-local/unmapped page slot    */
    MCA_ERR_INTERLOCK      = 6,   /* K_LINE=1 (pad_in) + K_48V=1 (on)    */
    MCA_ERR_BUSY           = 7,   /* channel transition / remote pending */
    MCA_ERR_DISCHARGE_BUSY = 8,   /* +48 V discharge window active       */
    MCA_ERR_NO_SPACE       = 9,   /* SPI shadow slots or DFAC TX full    */
    MCA_ERR_SPI            = 10,
    MCA_ERR_DFAC           = 11,
    MCA_ERR_SAP            = 12
} mca_status_t;

/* Matches params/control_metadata.yaml encoder_surface.page_order. */
typedef enum {
    MCA_PAGE_INPUT           = 0,
    MCA_PAGE_EQ              = 1,
    MCA_PAGE_COMP_MAIN       = 2,
    MCA_PAGE_COMP_BALLISTICS = 3,
    MCA_PAGE_DELAY_INSERT    = 4,
    MCA_PAGE_ROUTING         = 5,
    MCA_PAGE_COUNT           = 6
} mca_page_t;

typedef enum {
    MCA_SPI_IDLE          = 0,
    MCA_SPI_POLL_STATUS   = 1,
    MCA_SPI_VERIFY_STATUS = 2,
    MCA_SPI_CLEAR_ERR     = 3,
    MCA_SPI_FAULT         = 4
} mca_spi_state_t;

typedef enum {
    MCA_SPI_OP_NONE   = 0,
    MCA_SPI_OP_EPOCH  = 1,
    MCA_SPI_OP_SHADOW = 2,
    MCA_SPI_OP_COMMIT = 3
} mca_spi_inflight_t;

typedef enum {
    MCA_EVT_SPI_COMMIT    = 0,
    MCA_EVT_SPI_RETRY     = 1,
    MCA_EVT_SPI_FAULT     = 2,
    MCA_EVT_AFE_STATE     = 3,
    MCA_EVT_AFE_ERROR_SAFE = 4,
    MCA_EVT_DFAC_EVENT    = 5,
    MCA_EVT_SAP_ADDED     = 6,
    MCA_EVT_SAP_REFRESHED = 7,
    MCA_EVT_SAP_DELETED   = 8,
    MCA_EVT_SAP_EXPIRED   = 9,
    MCA_EVT_SAP_TX_ERR    = 10
} mca_evt_type_t;

typedef struct {
    mca_evt_type_t type;
    uint8_t        channel;   /* strip/channel index (context-dependent) */
    uint8_t        status;    /* module status code / error detail       */
    uint32_t       seq;       /* DFAC seq or SPI epoch                   */
    int            slot;      /* SAP directory slot or SPI reg addr      */
    uint32_t       value;     /* STATUS word, count, or event subtype    */
} mixer_ctrl_event_t;

typedef void (*mixer_ctrl_event_fn)(void *user, const mixer_ctrl_event_t *evt);

/* ------------------------------------------------------------------ */
/* Dependency-injected platform transport callbacks                    */
/* ------------------------------------------------------------------ */
typedef struct {
    void *user;
    /* Full-duplex SPI2 transaction with CS_N asserted for all `len` bytes.
     * `rx` is NULL for write-only frames. Return 0 on success. */
    int (*spi_xfer)(void *user, const uint8_t *tx, uint8_t *rx, size_t len);
    /* Send one UDP datagram. `dst_ip` is host-order IPv4 (MCA_SAP_MCAST_IP
     * for SAP, or cfg.peer_ip[dst_unit] for DFAC). Return 0 on success. */
    int (*udp_send)(void *user, uint32_t dst_ip, uint16_t dst_port,
                    uint8_t dst_unit, const uint8_t *data, size_t len);
    /* Monotonic millisecond timestamp. Required (must be non-NULL). */
    uint32_t (*now_ms)(void *user);
} mixer_ctrl_transport_t;

/* ------------------------------------------------------------------ */
/* Runtime configuration                                               */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t       unit_id;
    uint8_t       remote_unit_id;
    uint32_t      peer_ip[DFAC_MAX_UNITS];
    uint32_t      boot_id;
    uint8_t       ptp_locked;
    uint8_t       local_channel_count;  /* 0..16, default 16 */
    uint16_t      dfac_hb_interval_ms;  /* 0 -> MCA_DEFAULT_HB_INTERVAL_MS */
    uint8_t       spi_bank_words;       /* legacy 32 or ECO-006 console 64 */
    uint16_t      spi_coalesce_ms;      /* 0 -> flush on next tick */
    uint8_t       spi_max_retries;      /* 0..15, default 3 */
    uint32_t      sap_timeout_ms;       /* 0 -> AES67_DIR_DEFAULT_TIMEOUT_MS */
    dfac_config_t dfac_cfg;
    dfac_hal_t    local_hal;            /* optional local relay/gain/mute */
} mixer_ctrl_config_t;

/* Encoder slot binding description for surface rendering / tests. */
typedef struct {
    uint8_t            encoder_idx;     /* 0..31 */
    uint8_t            strip_1based;    /* 1..32 */
    uint8_t            slot_idx;        /* 0..3  */
    uint8_t            is_remote;
    uint8_t            is_ui_selector;
    uint8_t            is_unmapped;
    uint8_t            is_uncontracted;
    const char        *param_id;
    const csm_param_t *param;
    const char        *ui_label;
} mixer_ctrl_slot_info_t;

/* ------------------------------------------------------------------ */
/* Internal fixed-size state structures (no heap anywhere)             */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t            k_line;
    uint8_t            k_48v;
    uint8_t            k_xfmr_sel;
    uint8_t            muted;
    int16_t            gain_db_x10;
    dfac_scene_phase_t phase;
    dfac_scene_t       target;
    uint32_t           deadline_ms;
} mca_local_afe_t;

typedef struct {
    uint8_t  discharge_active;
    uint32_t discharge_deadline_ms;
    uint8_t  busy_active;
    uint32_t busy_deadline_ms;
    uint8_t  pending_k_line;
    uint8_t  pending_k_48v;
    uint8_t  pending_k_xfmr_sel;
    int16_t  pending_gain_db_x10;
    uint8_t  has_pending_desired;
} mca_remote_guard_t;

typedef struct {
    uint32_t           shadow[FPGA_SPI_REG_NUM_REGS_64];
    uint16_t           shadow_gen[FPGA_SPI_REG_NUM_REGS_64];
    uint16_t           inflight_gen[FPGA_SPI_REG_NUM_REGS_64];
    uint64_t           valid_mask;      /* regs holding staged descriptors */
    uint64_t           dirty_mask;      /* regs needing SPI write          */
    uint64_t           inflight_mask;
    uint16_t           slot_lru[FPGA_SPI_REG_NUM_REGS_64 / CSM_DESC_WORDS];
    uint16_t           lru_clock;
    uint16_t           pending_epoch;
    uint16_t           inflight_epoch;
    uint16_t           staged_epoch;
    uint16_t           committed_epoch;
    uint32_t           commit_gen;
    uint32_t           inflight_commit_gen;
    uint8_t            epoch_dirty;
    uint8_t            console_owned;
    uint8_t            explicit_commit_pending;
    uint8_t            inflight_commit;
    mca_spi_inflight_t inflight_op;
    mca_spi_state_t    state;
    uint8_t            retry_count;
    uint32_t           pending_w1c_bits;
    uint32_t           last_dirty_ms;
    uint8_t            coalesce_armed;
    uint32_t           last_status_word;
    fpga_spi_status_t  last_err;
} mca_spi_ctx_t;

typedef struct {
    mixer_ctrl_config_t    cfg;
    mixer_ctrl_transport_t transport;
    mixer_ctrl_event_fn    on_event;
    void                  *event_user;

    /* Control surface paging state (8 strips x 4 encoders = 32). */
    mca_page_t             active_page;
    uint8_t                strip_bank;
    uint8_t                eq_band[MCA_STRIPS_TOTAL];
    uint8_t                send_sel[MCA_STRIPS_TOTAL];

    /* Local & remote AFE safe-state trackers. */
    mca_local_afe_t        local_afe[MCA_LOCAL_CH_COUNT];
    mca_remote_guard_t     remote_guard[MCA_REMOTE_CH_COUNT];

    /* SPI2 shadow bank & retry state machine. */
    mca_spi_ctx_t          spi;

    /* UDP 0xDFAC stacking core & control-surface bridge. */
    dfac_ctx_t             dfac;
    cdfac_ctx_t            bridge;
    uint8_t                hb_sent_once;
    uint32_t               last_hb_tx_ms;

    /* AES67 SAP/SDP announcer & peer directory. */
    aes67_dir_t            sap_dir;
    aes67_sdp_t            local_sdp;
    uint8_t                sap_tx_frame[AES67_SAP_MAX_PACKET];
    size_t                 sap_tx_len;
    uint16_t               sap_msg_id_hash;
    uint32_t               sap_interval_ms;
    uint8_t                sap_announce_enabled;
    uint8_t                sap_announced_once;
    uint32_t               last_sap_tx_ms;

    /* Observability counters. */
    uint32_t               stat_ticks;
    uint32_t               stat_spi_commits;
    uint32_t               stat_spi_busy_waits;
    uint32_t               stat_spi_crc_retries;
    uint32_t               stat_spi_write_retries;
    uint32_t               stat_spi_faults;
    uint32_t               stat_spi_slave_crc_err;
    uint32_t               stat_spi_slave_proto_err;
    uint32_t               stat_spi_coalesced_writes;
    uint32_t               stat_dfac_hb_tx;
    uint32_t               stat_error_safe_entries;
    uint32_t               stat_interlock_rejects;
    uint32_t               stat_discharge_rejects;
    uint32_t               stat_sap_tx_ok;
    uint32_t               stat_sap_tx_err;
    uint32_t               stat_sap_expired;
    uint32_t               stat_udp_unknown_port;
} mixer_ctrl_app_t;

/* ------------------------------------------------------------------ */
/* Lifecycle and periodic execution                                    */
/* ------------------------------------------------------------------ */
void mixer_ctrl_config_default(mixer_ctrl_config_t *cfg, uint8_t unit_id);

mca_status_t mixer_ctrl_init(mixer_ctrl_app_t *app,
                             const mixer_ctrl_config_t *cfg,
                             const mixer_ctrl_transport_t *transport,
                             mixer_ctrl_event_fn on_event,
                             void *event_user);

/* Drive local AFE sequencer, remote discharge guards, SPI2 shadow flush,
 * DFAC heartbeat + retry/watchdog, and SAP announce + peer expiry. */
void mixer_ctrl_tick(mixer_ctrl_app_t *app);

/* Demultiplex one received UDP datagram by destination port. */
mca_status_t mixer_ctrl_rx_udp(mixer_ctrl_app_t *app, uint32_t src_ip,
                               uint16_t dst_port, const uint8_t *data,
                               size_t len);

mca_status_t mixer_ctrl_send_heartbeat(mixer_ctrl_app_t *app);

/* ------------------------------------------------------------------ */
/* Control-surface paging & parameter dispatch (ctrl_surface_map)      */
/* ------------------------------------------------------------------ */
mca_status_t mixer_ctrl_set_page(mixer_ctrl_app_t *app, mca_page_t page);
mca_status_t mixer_ctrl_set_strip_bank(mixer_ctrl_app_t *app, uint8_t bank);

mca_status_t mixer_ctrl_describe_encoder(const mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         mixer_ctrl_slot_info_t *info);

mca_status_t mixer_ctrl_encoder_set_number(mixer_ctrl_app_t *app,
                                           uint8_t encoder_idx,
                                           double value,
                                           double *applied_out);

mca_status_t mixer_ctrl_encoder_set_enum(mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         const char *value);

mca_status_t mixer_ctrl_encoder_set_bool(mixer_ctrl_app_t *app,
                                         uint8_t encoder_idx,
                                         int value);

/* Explicit AFE transition request (local strips via safe sequencer, remote
 * strips via cdfac_request_remote_afe). `input_sel_ord`: 0=XLR, 1=XFMR_A,
 * 2=XFMR_B. Rejects pad_in+48V_on (MCA_ERR_INTERLOCK) and changes during
 * an active +48 V discharge window (MCA_ERR_DISCHARGE_BUSY). */
mca_status_t mixer_ctrl_set_afe(mixer_ctrl_app_t *app, uint8_t strip_1based,
                                unsigned pad_ord, unsigned phantom_ord,
                                unsigned input_sel_ord, double gain_db,
                                uint32_t epoch_id, uint32_t *seq_out);

const char *mixer_ctrl_ui_afe_label(const mixer_ctrl_app_t *app,
                                    uint8_t strip_1based);
int mixer_ctrl_is_error_safe(const mixer_ctrl_app_t *app, uint8_t strip_1based);
int mixer_ctrl_any_error_safe(const mixer_ctrl_app_t *app);

/* ------------------------------------------------------------------ */
/* SPI2 shadow register staging & atomic bank-commit control           */
/* ------------------------------------------------------------------ */
/* Dedicated console image, including odd descriptor bases. */
mca_status_t mixer_ctrl_spi_console_image(mixer_ctrl_app_t *app, uint8_t base,
                                           const uint32_t *words, uint8_t count,
                                           uint16_t epoch);

mca_status_t mixer_ctrl_spi_stage_pair(mixer_ctrl_app_t *app, uint8_t even_addr,
                                       const uint32_t words[2]);
mca_status_t mixer_ctrl_spi_set_epoch(mixer_ctrl_app_t *app, uint16_t epoch);
mca_status_t mixer_ctrl_spi_request_commit(mixer_ctrl_app_t *app);
mca_status_t mixer_ctrl_spi_clear_fault(mixer_ctrl_app_t *app);

/* ------------------------------------------------------------------ */
/* AES67 SAP/SDP announcement & peer discovery                         */
/* ------------------------------------------------------------------ */
mca_status_t mixer_ctrl_sap_configure(mixer_ctrl_app_t *app,
                                      const aes67_sdp_t *sdp,
                                      uint32_t announce_interval_ms);
mca_status_t mixer_ctrl_sap_withdraw(mixer_ctrl_app_t *app);
int mixer_ctrl_sap_peer_count(const mixer_ctrl_app_t *app);
const aes67_stream_t *mixer_ctrl_sap_find_peer(const mixer_ctrl_app_t *app,
                                               uint32_t origin_ip,
                                               uint16_t msg_id_hash);

#ifdef __cplusplus
}
#endif
#endif /* MIXER_CTRL_APP_H */
