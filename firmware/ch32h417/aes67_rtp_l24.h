/*
 * aes67_rtp_l24.h - AES67 RTP/L24 packetizer + RX jitter buffer (M1)
 *
 * Repo   : diy-aes67-mixer (docs/06-gigabit-aes67-bringup.md Stage 3,
 *                           docs/09-verification-plan.md M1)
 * Target : CH32H417 SAI TDM8 <-> RGMII datapath + host/FPGA test harness.
 *
 * Pure portable C99. No RTOS, no lwIP, no sockets, no dynamic allocation.
 * All state lives in caller-provided fixed-size structs (same conventions
 * as firmware/ch32h417/aes67_sdp_sap.h). Wire bytes are packed/unpacked
 * explicitly big-endian; no unaligned pointer casts, no packed overlays.
 *
 * RTP wire format (RFC 3550 + RFC 3190 L24), byte-exact mirror of
 * tools/aes67_rtp_codec.py (rtp_encode / rtp_decode):
 *   off 0     V=2[7:6] | P=0[5] | X=0[4] | CC=0[3:0]  -> 0x80
 *   off 1     M[7] | PT[6:0]
 *   off 2..3  sequence number u16
 *   off 4..7  timestamp u32 (48 kHz sample counter)
 *   off 8..11 SSRC u32
 *   off 12..  L24 payload: 24-bit signed two's-complement, big-endian
 *             3 bytes/sample, channel-interleaved per frame.
 *
 * L24 clamp convention (PR #36, mirrored by aes67_rtp_codec.clamp24):
 *   pack clamps to the SYMMETRIC range [-8388607, +8388607]; -8388608 is
 *   clamped to -8388607 (wire 0x800001, this codec never emits 0x800000).
 *   unpack decodes the FULL two's-complement range [-8388608, +8388607],
 *   so foreign wire 0x800000 decodes to -8388608.
 *
 * Profile (aes67_config.h / params/fpga_and_latency.yaml): 48 kHz,
 * 1..8 channels (TDM8), ptime_samples 48 (1 ms) or 12 (0.25 ms), dynamic
 * PT 96..127. 8 ch * 48 samples * 3 B = 1152 B payload -> 1164 B RTP
 * packet <= 1472 B UDP budget (1500 MTU - 20 IPv4 - 8 UDP).
 *
 * Deliberate profile narrowing vs the Python reference (documented, not a
 * wire incompatibility): the low-level codec accepts 1..8 channels here
 * (Python allows 1..32 syntactically). The strict unpack / jitter buffer
 * additionally enforce the configured PT and the exact packet length
 * 12 + ptime_samples * channels * 3 (Python rtp_decode is liberal: any
 * whole-frame multiple, no PT check). Error-code suffixes mirror
 * Aes67Error.code in tools/aes67_rtp_codec.py (ERR_BOUNDS <->
 * AES67_RTP_ERR_BOUNDS, ...); ERR_PT and ST_* are C-only strict outcomes.
 *
 * Jitter buffer model (deterministic, single producer / single consumer):
 *   - Ring of AES67_RTP_JB_SLOTS packet slots indexed by RTP timestamp:
 *     slot = (playout_idx + (ts - playout_ts)/ptime_samples) % SLOTS.
 *     All comparisons use wrap-safe unsigned differences (int32 window
 *     < 2^31 samples ~ 12.4 h @ 48 kHz, same rule as aes67_sdp_sap.c A6).
 *   - First accepted packet locks SSRC and sets playout_ts = its ts.
 *     The caller primes depth_pkts packets (2..4 ms per AES67_RX_JITTER_MS)
 *     before starting playout; aes67_rtp_jb_primed() reports fill.
 *   - rx accepts ts in [playout_ts, playout_ts + SLOTS*ptime_samples):
 *     older -> ST_LATE, farther ahead -> ST_OVERRUN, same ts -> ST_DUPLICATE.
 *     Out-of-order packets inside the window are stored at their own slot.
 *   - read outputs one packet (channels*ptime_samples int32 samples) at
 *     playout_ts and advances; a missing slot outputs zero-filled L24
 *     silence, increments underruns and still advances (never stalls or
 *     corrupts pointers).
 *   - seq_gaps accumulates (new_max_seq - old_max_seq - 1) whenever the
 *     16-bit sequence maximum advances (wrap-safe); late gap fills do not
 *     decrement it. rx_packets counts packets STORED into the ring;
 *     malformed/duplicate/late/overrun are counted separately, so
 *     offered = rx_packets + rx_dropped_malformed + duplicate_packets
 *             + late_packets + overruns.
 */
#ifndef AES67_RTP_L24_H
#define AES67_RTP_L24_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Wire / profile constants                                            */
/* ------------------------------------------------------------------ */
#define AES67_RTP_L24_HDR_BYTES        12u   /* RFC 3550 fixed header      */
#define AES67_RTP_L24_BYTES_PER_SAMPLE 3u    /* L24 big-endian             */
#define AES67_RTP_L24_CH_MAX           8u    /* TDM8 profile cap           */
#define AES67_RTP_L24_SPP_1MS          48u   /* 48 samples @ 48 kHz, 1 ms  */
#define AES67_RTP_L24_SPP_0P25MS       12u   /* 12 samples @ 48 kHz, .25ms */
#define AES67_RTP_L24_SPP_MAX          48u
#define AES67_RTP_L24_SAMPLE_MAX       (AES67_RTP_L24_CH_MAX * AES67_RTP_L24_SPP_MAX) /* 384 */
#define AES67_RTP_L24_PAYLOAD_MAX      (AES67_RTP_L24_SAMPLE_MAX * AES67_RTP_L24_BYTES_PER_SAMPLE) /* 1152 */
#define AES67_RTP_L24_PACKET_MAX       (AES67_RTP_L24_HDR_BYTES + AES67_RTP_L24_PAYLOAD_MAX)       /* 1164 */
#define AES67_RTP_L24_UDP_MAX_BYTES    1472u /* 1500 - 20 IPv4 - 8 UDP     */
#define AES67_RTP_L24_PAYLOAD_MTU      (AES67_RTP_L24_UDP_MAX_BYTES - AES67_RTP_L24_HDR_BYTES)     /* 1460 */

#define AES67_RTP_L24_MIN              (-8388607) /* symmetric pack clamp */
#define AES67_RTP_L24_MAX              8388607
#define AES67_RTP_L24_WIRE_MIN         (-8388608) /* full decode range    */

#ifdef AES67_RTP_HEADER_BYTES
#if (AES67_RTP_HEADER_BYTES + 0) != 12
#error "AES67_RTP_HEADER_BYTES mismatch (aes67_config.h)"
#endif
#endif
#ifdef AES67_BYTES_PER_SAMPLE
#if (AES67_BYTES_PER_SAMPLE + 0) != 3
#error "AES67_BYTES_PER_SAMPLE mismatch (aes67_config.h)"
#endif
#endif
#ifdef AES67_SAMPLES_PER_PKT
#if (AES67_SAMPLES_PER_PKT + 0) != 48
#error "AES67_SAMPLES_PER_PKT mismatch (aes67_config.h)"
#endif
#endif
#ifdef AES67_CHANNELS_PER_STREAM
#if (AES67_CHANNELS_PER_STREAM + 0) > 8
#error "AES67_CHANNELS_PER_STREAM exceeds TDM8 profile (aes67_config.h)"
#endif
#endif
#ifdef AES67_RTP_PAYLOAD_TYPE
#if (AES67_RTP_PAYLOAD_TYPE + 0) < 96 || (AES67_RTP_PAYLOAD_TYPE + 0) > 127
#error "AES67_RTP_PAYLOAD_TYPE outside dynamic range 96..127 (aes67_config.h)"
#endif
#endif

/* ------------------------------------------------------------------ */
/* Status codes (suffixes mirror Aes67Error.code in the Python codec)  */
/* ------------------------------------------------------------------ */
typedef enum {
    AES67_RTP_OK = 0,
    AES67_RTP_ERR_NULL    = 1,  /* NULL argument                            */
    AES67_RTP_ERR_BOUNDS  = 2,  /* packet < 12 B / out_cap / samples_cap    */
    AES67_RTP_ERR_VERSION = 3,  /* RTP V != 2                               */
    AES67_RTP_ERR_PARAM   = 4,  /* P/X/CC != 0, ch/PT/marker/SSRC/grid      */
    AES67_RTP_ERR_LENGTH  = 5,  /* empty payload / not whole frames / size  */
    AES67_RTP_ERR_MTU     = 6,  /* L24 payload > 1460 B                     */
    AES67_RTP_ERR_PT      = 7,  /* PT != configured (strict layer only)     */
    AES67_RTP_ST_DUPLICATE = 8, /* rx: slot already holds this timestamp    */
    AES67_RTP_ST_LATE      = 9, /* rx: older than playout pointer           */
    AES67_RTP_ST_OVERRUN   = 10,/* rx: ahead of the ring window, dropped    */
    AES67_RTP_ST_UNDERRUN  = 11 /* read: missing slot, silence emitted      */
} aes67_rtp_status_t;

/* Decoded RFC 3550 fixed header (host byte order). */
typedef struct {
    uint8_t  marker;            /* M bit                                  */
    uint8_t  payload_type;      /* PT 0..127                              */
    uint16_t seq;
    uint32_t timestamp;
    uint32_t ssrc;
} aes67_rtp_hdr_t;

/* ------------------------------------------------------------------ */
/* Low-level codec (byte-exact with tools/aes67_rtp_codec.py)          */
/* ------------------------------------------------------------------ */
/* Symmetric clamp, mirrors clamp24(): -8388608 -> -8388607. */
int32_t aes67_rtp_l24_clamp(int32_t v);

/* rtp_encode mirror. n_samples must be a nonzero multiple of channels;
 * payload n_samples*3 must fit the 1460 B L24 MTU. marker 0/1, PT 0..127,
 * channels 1..8. Writes 12 + n_samples*3 bytes, *out_len counts them. */
aes67_rtp_status_t aes67_rtp_l24_encode(uint16_t seq, uint32_t timestamp,
                                       uint32_t ssrc, uint8_t channels,
                                       uint8_t payload_type, uint8_t marker,
                                       const int32_t *samples, size_t n_samples,
                                       uint8_t *out, size_t out_cap,
                                       size_t *out_len);

/* rtp_decode mirror (liberal: any whole-frame payload multiple, no PT
 * check). samples must hold (len-12)/3 int32 values; hdr / n_samples may
 * be NULL. Full two's-complement decode incl. -8388608. */
aes67_rtp_status_t aes67_rtp_l24_decode(const uint8_t *pkt, size_t len,
                                       uint8_t channels, aes67_rtp_hdr_t *hdr,
                                       int32_t *samples, size_t samples_cap,
                                       size_t *n_samples);

/* Strict profile unpack: PT must equal payload_type (96..127), length
 * must equal exactly 12 + ptime_samples*channels*3 (ptime_samples 12|48,
 * channels 1..8). samples must hold channels*ptime_samples int32 values;
 * hdr may be NULL. */
aes67_rtp_status_t aes67_rtp_l24_unpack(const uint8_t *pkt, size_t len,
                                       uint8_t channels, uint16_t ptime_samples,
                                       uint8_t payload_type,
                                       aes67_rtp_hdr_t *hdr, int32_t *samples);

/* ------------------------------------------------------------------ */
/* TX packetizer state (continuous AES67 stream, M=0)                  */
/* ------------------------------------------------------------------ */
typedef struct {
    uint32_t ssrc;
    uint32_t timestamp;         /* next RTP timestamp (wraps mod 2^32)    */
    uint16_t seq;               /* next sequence number (wraps mod 2^16)  */
    uint8_t  channels;          /* 1..8                                   */
    uint8_t  payload_type;      /* 96..127                                */
    uint16_t ptime_samples;     /* 12 | 48                                */
} aes67_rtp_tx_t;

aes67_rtp_status_t aes67_rtp_tx_init(aes67_rtp_tx_t *tx, uint32_t ssrc,
                                    uint16_t seq0, uint32_t ts0,
                                    uint8_t channels, uint8_t payload_type,
                                    uint16_t ptime_samples);

/* Encodes one packet of channels*ptime_samples interleaved samples with
 * M=0, then advances seq (u16 wrap) and timestamp (u32 wrap). On error
 * the state is unchanged. */
aes67_rtp_status_t aes67_rtp_tx_packetize(aes67_rtp_tx_t *tx,
                                         const int32_t *samples,
                                         uint8_t *out, size_t out_cap,
                                         size_t *out_len);

/* ------------------------------------------------------------------ */
/* RX jitter buffer (fixed static ring, zero heap)                     */
/* ------------------------------------------------------------------ */
#define AES67_RTP_JB_SLOTS      8u  /* 8 ms capacity @ 1 ms ptime         */
#define AES67_RTP_JB_DEPTH_MAX  (AES67_RTP_JB_SLOTS - 1u)

typedef struct {
    uint8_t  channels;          /* 1..8                                   */
    uint8_t  payload_type;      /* 96..127                                */
    uint16_t ptime_samples;     /* 12 | 48                                */
    uint16_t depth_pkts;        /* priming target 1..7 (2..4 @ 1 ms)      */
} aes67_rtp_jb_cfg_t;

typedef struct {
    uint32_t ts;                /* full RTP timestamp of stored packet    */
    uint8_t  valid;
    int32_t  sample[AES67_RTP_L24_SAMPLE_MAX];
} aes67_rtp_jb_slot_t;

/* ~12.4 KB: place in DTCM (256 KB zero-wait-state) on CH32H417. */
typedef struct {
    aes67_rtp_jb_cfg_t cfg;
    uint8_t  started;           /* first packet seen / SSRC locked        */
    uint8_t  playout_idx;       /* ring index of playout_ts               */
    uint32_t ssrc;              /* locked source                          */
    uint32_t playout_ts;        /* next RTP timestamp to play out         */
    uint32_t seq_max_ext;       /* extended (cycle-counted) max seq       */
    aes67_rtp_jb_slot_t slot[AES67_RTP_JB_SLOTS];
    uint32_t rx_packets;            /* packets stored into the ring       */
    uint32_t rx_dropped_malformed;  /* wire/profile rejects               */
    uint32_t seq_gaps;              /* cumulative seq discontinuities     */
    uint32_t late_packets;          /* older than playout, dropped        */
    uint32_t duplicate_packets;     /* same timestamp re-received         */
    uint32_t underruns;             /* silence packets emitted            */
    uint32_t overruns;              /* ahead of window, dropped           */
} aes67_rtp_jb_t;

/* Validates cfg (channels 1..8, PT 96..127, ptime_samples 12|48,
 * depth_pkts 1..AES67_RTP_JB_DEPTH_MAX) and zeroes all state/counters. */
aes67_rtp_status_t aes67_rtp_jb_init(aes67_rtp_jb_t *jb,
                                    const aes67_rtp_jb_cfg_t *cfg);

/* Feed one received RTP packet. Returns AES67_RTP_OK (stored),
 * ST_DUPLICATE / ST_LATE / ST_OVERRUN (dropped, own counter), or an
 * ERR_* code (rx_dropped_malformed++). NULL arguments return ERR_NULL
 * without touching counters. */
aes67_rtp_status_t aes67_rtp_jb_rx(aes67_rtp_jb_t *jb, const uint8_t *pkt,
                                  size_t len);

/* Play out one packet: writes cfg.channels*cfg.ptime_samples interleaved
 * int32 samples (zero-filled L24 silence on underrun). Returns
 * AES67_RTP_OK or ST_UNDERRUN; always advances when started. */
aes67_rtp_status_t aes67_rtp_jb_read(aes67_rtp_jb_t *jb, int32_t *samples);

/* Number of valid slots currently buffered (0..SLOTS). */
uint16_t aes67_rtp_jb_level(const aes67_rtp_jb_t *jb);

/* 1 when started and level >= depth_pkts (gate SAI DMA start on this). */
int aes67_rtp_jb_primed(const aes67_rtp_jb_t *jb);

#ifdef __cplusplus
}
#endif
#endif /* AES67_RTP_L24_H */
