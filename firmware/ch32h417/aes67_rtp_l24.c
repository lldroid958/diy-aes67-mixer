/*
 * aes67_rtp_l24.c - AES67 RTP/L24 packetizer + RX jitter buffer (M1)
 *
 * Pure portable C99, no heap, no OS/RTOS/lwIP dependencies.
 * See aes67_rtp_l24.h for the wire contract, docs/06 Stage 3 for the
 * zero-copy SAI <-> RTP pipeline and docs/09 (M1) for the acceptance gate.
 *
 * Invariants enforced in this file:
 *  A1  Every writer/reader is bounds-checked; no output byte is written
 *      past out_cap / samples_cap and no input byte is read past len.
 *  A2  Wire bytes are explicit big-endian (put_/get_ helpers); no
 *      unaligned pointer casts, no packed-struct overlays, no UB.
 *  A3  Encode is byte-exact with tools/aes67_rtp_codec.py rtp_encode:
 *      0x80 first byte, symmetric L24 clamp [-8388607, +8388607]
 *      (PR #36), 1460 B L24 MTU gate. Decode mirrors rtp_decode and
 *      sign-extends the full 24-bit two's-complement range.
 *  A4  Jitter buffer: timestamp-indexed static ring, wrap-safe unsigned
 *      differences (window < 2^31 samples, same rule as aes67_sdp_sap.c
 *      A6); underrun emits zero-filled silence and advances cleanly.
 *  A5  Counters are deterministic: rx_packets counts stored packets;
 *      offered = rx_packets + rx_dropped_malformed + duplicate_packets
 *              + late_packets + overruns.
 */
#include "aes67_rtp_l24.h"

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

/* Wrap-safe signed difference a-b, fully defined C99 (no implementation-
 * defined unsigned->signed conversion): valid for |a-b| < 2^31. */
static int32_t wrap_diff_u32(uint32_t a, uint32_t b)
{
    uint32_t d = a - b;

    if (d <= 0x7FFFFFFFu) {
        return (int32_t)d;
    }
    return -(int32_t)(0xFFFFFFFFu - d) - 1;
}

static int32_t wrap_diff_u16(uint16_t a, uint16_t b)
{
    uint16_t d = (uint16_t)(a - b);

    if (d <= 0x7FFFu) {
        return (int32_t)d;
    }
    return -(int32_t)(0xFFFFu - d) - 1;
}

/* ------------------------------------------------------------------ */
/* L24 sample helpers                                                  */
/* ------------------------------------------------------------------ */
int32_t aes67_rtp_l24_clamp(int32_t v)
{
    if (v < AES67_RTP_L24_MIN) {
        return AES67_RTP_L24_MIN;
    }
    if (v > AES67_RTP_L24_MAX) {
        return AES67_RTP_L24_MAX;
    }
    return v;
}

/* Pack one clamped sample as 3 big-endian bytes (two's complement). */
static void put_l24(uint8_t *p, int32_t v)
{
    int32_t c = aes67_rtp_l24_clamp(v);
    uint32_t u = (c < 0) ? (uint32_t)(c + 0x1000000) : (uint32_t)c;

    p[0] = (uint8_t)(u >> 16);
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u & 0xFFu);
}

/* Unpack one 24-bit big-endian sample, full two's-complement range.
 * u <= 0xFFFFFF so the int32 cast is always defined; subtracting 2^24
 * sign-extends without implementation-defined conversions. */
static int32_t get_l24(const uint8_t *p)
{
    uint32_t u = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) |
                 (uint32_t)p[2];
    int32_t v = (int32_t)u;

    if (u & 0x800000u) {
        v -= 0x1000000;
    }
    return v;
}

/* ------------------------------------------------------------------ */
/* Header parse / payload decode shared by all layers                  */
/* ------------------------------------------------------------------ */
static aes67_rtp_status_t hdr_parse(const uint8_t *pkt, size_t len,
                                    aes67_rtp_hdr_t *h)
{
    if (len < AES67_RTP_L24_HDR_BYTES) {
        return AES67_RTP_ERR_BOUNDS;
    }
    if ((pkt[0] >> 6) != 2u) {
        return AES67_RTP_ERR_VERSION;
    }
    if (pkt[0] != 0x80u) {
        return AES67_RTP_ERR_PARAM;   /* P/X/CC must be 0 on this profile */
    }
    h->marker = (uint8_t)(pkt[1] >> 7);
    h->payload_type = (uint8_t)(pkt[1] & 0x7Fu);
    h->seq = get_u16(pkt + 2);
    h->timestamp = get_u32(pkt + 4);
    h->ssrc = get_u32(pkt + 8);
    return AES67_RTP_OK;
}

/* Decode plen payload bytes into out (plen/3 samples). Checks channels
 * and whole-frame length exactly like aes67_rtp_codec.l24_unpack. */
static aes67_rtp_status_t l24_decode_payload(const uint8_t *p, size_t plen,
                                             uint8_t channels, int32_t *out)
{
    size_t i, n;

    if (channels == 0u || channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    if (plen == 0u ||
        (plen % ((size_t)channels * AES67_RTP_L24_BYTES_PER_SAMPLE)) != 0u) {
        return AES67_RTP_ERR_LENGTH;
    }
    n = plen / AES67_RTP_L24_BYTES_PER_SAMPLE;
    for (i = 0; i < n; i++) {
        out[i] = get_l24(p + i * AES67_RTP_L24_BYTES_PER_SAMPLE);
    }
    return AES67_RTP_OK;
}

/* ------------------------------------------------------------------ */
/* Low-level codec (Python rtp_encode / rtp_decode mirror)             */
/* ------------------------------------------------------------------ */
aes67_rtp_status_t aes67_rtp_l24_encode(uint16_t seq, uint32_t timestamp,
                                       uint32_t ssrc, uint8_t channels,
                                       uint8_t payload_type, uint8_t marker,
                                       const int32_t *samples, size_t n_samples,
                                       uint8_t *out, size_t out_cap,
                                       size_t *out_len)
{
    size_t payload, need, i;

    if (samples == NULL || out == NULL || out_len == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    if (channels == 0u || channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    if (payload_type > 127u) {
        return AES67_RTP_ERR_PARAM;
    }
    if (marker > 1u) {
        return AES67_RTP_ERR_PARAM;
    }
    if (n_samples == 0u || (n_samples % (size_t)channels) != 0u) {
        return AES67_RTP_ERR_LENGTH;
    }
    payload = n_samples * AES67_RTP_L24_BYTES_PER_SAMPLE;
    if (payload > AES67_RTP_L24_PAYLOAD_MTU) {
        return AES67_RTP_ERR_MTU;
    }
    need = AES67_RTP_L24_HDR_BYTES + payload;
    if (out_cap < need) {
        return AES67_RTP_ERR_BOUNDS;
    }
    out[0] = 0x80u;
    out[1] = (uint8_t)((marker << 7) | payload_type);
    put_u16(out + 2, seq);
    put_u32(out + 4, timestamp);
    put_u32(out + 8, ssrc);
    for (i = 0; i < n_samples; i++) {
        put_l24(out + AES67_RTP_L24_HDR_BYTES +
                i * AES67_RTP_L24_BYTES_PER_SAMPLE, samples[i]);
    }
    *out_len = need;
    return AES67_RTP_OK;
}

aes67_rtp_status_t aes67_rtp_l24_decode(const uint8_t *pkt, size_t len,
                                       uint8_t channels, aes67_rtp_hdr_t *hdr,
                                       int32_t *samples, size_t samples_cap,
                                       size_t *n_samples)
{
    aes67_rtp_hdr_t h;
    aes67_rtp_status_t st;
    size_t plen, n;

    if (pkt == NULL || samples == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    st = hdr_parse(pkt, len, &h);
    if (st != AES67_RTP_OK) {
        return st;
    }
    if (channels == 0u || channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    plen = len - AES67_RTP_L24_HDR_BYTES;
    if (plen == 0u ||
        (plen % ((size_t)channels * AES67_RTP_L24_BYTES_PER_SAMPLE)) != 0u) {
        return AES67_RTP_ERR_LENGTH;
    }
    n = plen / AES67_RTP_L24_BYTES_PER_SAMPLE;
    if (samples_cap < n) {
        return AES67_RTP_ERR_BOUNDS;
    }
    st = l24_decode_payload(pkt + AES67_RTP_L24_HDR_BYTES, plen, channels,
                            samples);
    if (st != AES67_RTP_OK) {
        return st;
    }
    if (hdr != NULL) {
        *hdr = h;
    }
    if (n_samples != NULL) {
        *n_samples = n;
    }
    return AES67_RTP_OK;
}

aes67_rtp_status_t aes67_rtp_l24_unpack(const uint8_t *pkt, size_t len,
                                       uint8_t channels, uint16_t ptime_samples,
                                       uint8_t payload_type,
                                       aes67_rtp_hdr_t *hdr, int32_t *samples)
{
    aes67_rtp_hdr_t h;
    aes67_rtp_status_t st;
    size_t need;

    if (pkt == NULL || samples == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    if (channels == 0u || channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    if (payload_type < 96u || payload_type > 127u) {
        return AES67_RTP_ERR_PARAM;
    }
    if (ptime_samples != AES67_RTP_L24_SPP_0P25MS &&
        ptime_samples != AES67_RTP_L24_SPP_1MS) {
        return AES67_RTP_ERR_PARAM;
    }
    st = hdr_parse(pkt, len, &h);
    if (st != AES67_RTP_OK) {
        return st;
    }
    if (h.payload_type != payload_type) {
        return AES67_RTP_ERR_PT;
    }
    need = AES67_RTP_L24_HDR_BYTES + (size_t)ptime_samples *
           (size_t)channels * AES67_RTP_L24_BYTES_PER_SAMPLE;
    if (len != need) {
        return AES67_RTP_ERR_LENGTH;
    }
    st = l24_decode_payload(pkt + AES67_RTP_L24_HDR_BYTES,
                            len - AES67_RTP_L24_HDR_BYTES, channels, samples);
    if (st != AES67_RTP_OK) {
        return st;
    }
    if (hdr != NULL) {
        *hdr = h;
    }
    return AES67_RTP_OK;
}

/* ------------------------------------------------------------------ */
/* TX packetizer state                                                 */
/* ------------------------------------------------------------------ */
aes67_rtp_status_t aes67_rtp_tx_init(aes67_rtp_tx_t *tx, uint32_t ssrc,
                                    uint16_t seq0, uint32_t ts0,
                                    uint8_t channels, uint8_t payload_type,
                                    uint16_t ptime_samples)
{
    if (tx == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    if (channels == 0u || channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    if (payload_type < 96u || payload_type > 127u) {
        return AES67_RTP_ERR_PARAM;
    }
    if (ptime_samples != AES67_RTP_L24_SPP_0P25MS &&
        ptime_samples != AES67_RTP_L24_SPP_1MS) {
        return AES67_RTP_ERR_PARAM;
    }
    tx->ssrc = ssrc;
    tx->seq = seq0;
    tx->timestamp = ts0;
    tx->channels = channels;
    tx->payload_type = payload_type;
    tx->ptime_samples = ptime_samples;
    return AES67_RTP_OK;
}

aes67_rtp_status_t aes67_rtp_tx_packetize(aes67_rtp_tx_t *tx,
                                         const int32_t *samples,
                                         uint8_t *out, size_t out_cap,
                                         size_t *out_len)
{
    aes67_rtp_status_t st;
    size_t n;

    if (tx == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    n = (size_t)tx->channels * (size_t)tx->ptime_samples;
    st = aes67_rtp_l24_encode(tx->seq, tx->timestamp, tx->ssrc, tx->channels,
                              tx->payload_type, 0u, samples, n, out, out_cap,
                              out_len);
    if (st != AES67_RTP_OK) {
        return st;   /* state unchanged on error */
    }
    tx->seq = (uint16_t)(tx->seq + 1u);          /* wraps 0xFFFF -> 0 */
    tx->timestamp += (uint32_t)tx->ptime_samples; /* wraps mod 2^32 */
    return AES67_RTP_OK;
}

/* ------------------------------------------------------------------ */
/* RX jitter buffer                                                    */
/* ------------------------------------------------------------------ */
aes67_rtp_status_t aes67_rtp_jb_init(aes67_rtp_jb_t *jb,
                                    const aes67_rtp_jb_cfg_t *cfg)
{
    if (jb == NULL || cfg == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    if (cfg->channels == 0u || cfg->channels > AES67_RTP_L24_CH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    if (cfg->payload_type < 96u || cfg->payload_type > 127u) {
        return AES67_RTP_ERR_PARAM;
    }
    if (cfg->ptime_samples != AES67_RTP_L24_SPP_0P25MS &&
        cfg->ptime_samples != AES67_RTP_L24_SPP_1MS) {
        return AES67_RTP_ERR_PARAM;
    }
    if (cfg->depth_pkts == 0u || cfg->depth_pkts > AES67_RTP_JB_DEPTH_MAX) {
        return AES67_RTP_ERR_PARAM;
    }
    memset(jb, 0, sizeof(*jb));
    jb->cfg = *cfg;
    return AES67_RTP_OK;
}

aes67_rtp_status_t aes67_rtp_jb_rx(aes67_rtp_jb_t *jb, const uint8_t *pkt,
                                  size_t len)
{
    aes67_rtp_hdr_t h;
    aes67_rtp_status_t st;
    aes67_rtp_jb_slot_t *s;
    size_t need;
    int32_t diff, rel;
    uint8_t idx;

    if (jb == NULL || pkt == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    st = hdr_parse(pkt, len, &h);
    if (st != AES67_RTP_OK) {
        jb->rx_dropped_malformed++;
        return st;
    }
    if (h.payload_type != jb->cfg.payload_type) {
        jb->rx_dropped_malformed++;
        return AES67_RTP_ERR_PT;
    }
    need = AES67_RTP_L24_HDR_BYTES + (size_t)jb->cfg.ptime_samples *
           (size_t)jb->cfg.channels * AES67_RTP_L24_BYTES_PER_SAMPLE;
    if (len != need) {
        jb->rx_dropped_malformed++;
        return AES67_RTP_ERR_LENGTH;
    }

    if (!jb->started) {
        /* First packet locks SSRC and the playout grid. */
        jb->started = 1;
        jb->ssrc = h.ssrc;
        jb->playout_ts = h.timestamp;
        jb->playout_idx = 0;
        jb->seq_max_ext = h.seq;
        s = &jb->slot[0];
        st = l24_decode_payload(pkt + AES67_RTP_L24_HDR_BYTES,
                                len - AES67_RTP_L24_HDR_BYTES,
                                jb->cfg.channels, s->sample);
        if (st != AES67_RTP_OK) {
            jb->rx_dropped_malformed++;
            return st;
        }
        s->ts = h.timestamp;
        s->valid = 1;
        jb->rx_packets++;
        return AES67_RTP_OK;
    }

    if (h.ssrc != jb->ssrc) {
        jb->rx_dropped_malformed++;
        return AES67_RTP_ERR_PARAM;
    }
    diff = wrap_diff_u32(h.timestamp, jb->playout_ts);
    if ((diff % (int32_t)jb->cfg.ptime_samples) != 0) {
        jb->rx_dropped_malformed++;   /* off the packet timestamp grid */
        return AES67_RTP_ERR_PARAM;
    }
    rel = diff / (int32_t)jb->cfg.ptime_samples;
    if (rel < 0) {
        jb->late_packets++;
        return AES67_RTP_ST_LATE;
    }
    if (rel >= (int32_t)AES67_RTP_JB_SLOTS) {
        jb->overruns++;
        return AES67_RTP_ST_OVERRUN;
    }
    idx = (uint8_t)(((uint32_t)jb->playout_idx + (uint32_t)rel) %
                    AES67_RTP_JB_SLOTS);
    s = &jb->slot[idx];
    if (s->valid) {
        if (s->ts == h.timestamp) {
            jb->duplicate_packets++;
            return AES67_RTP_ST_DUPLICATE;
        }
        /* Unreachable: in-window timestamps map to unique slots. */
        jb->overruns++;
        return AES67_RTP_ST_OVERRUN;
    }
    st = l24_decode_payload(pkt + AES67_RTP_L24_HDR_BYTES,
                            len - AES67_RTP_L24_HDR_BYTES,
                            jb->cfg.channels, s->sample);
    if (st != AES67_RTP_OK) {
        jb->rx_dropped_malformed++;
        return st;
    }
    s->ts = h.timestamp;
    s->valid = 1;

    /* Sequence accounting: count discontinuities at new-max arrival. */
    {
        int32_t dseq = wrap_diff_u16(h.seq, (uint16_t)jb->seq_max_ext);
        if (dseq > 0) {
            jb->seq_gaps += (uint32_t)(dseq - 1);
            jb->seq_max_ext += (uint32_t)dseq;
        }
    }
    jb->rx_packets++;
    return AES67_RTP_OK;
}

aes67_rtp_status_t aes67_rtp_jb_read(aes67_rtp_jb_t *jb, int32_t *samples)
{
    aes67_rtp_jb_slot_t *s;
    aes67_rtp_status_t st = AES67_RTP_OK;
    size_t n;

    if (jb == NULL || samples == NULL) {
        return AES67_RTP_ERR_NULL;
    }
    n = (size_t)jb->cfg.channels * (size_t)jb->cfg.ptime_samples;
    if (!jb->started) {
        memset(samples, 0, n * sizeof(int32_t));
        jb->underruns++;
        return AES67_RTP_ST_UNDERRUN;
    }
    s = &jb->slot[jb->playout_idx];
    if (s->valid && s->ts == jb->playout_ts) {
        memcpy(samples, s->sample, n * sizeof(int32_t));
    } else {
        memset(samples, 0, n * sizeof(int32_t));   /* L24 silence */
        jb->underruns++;
        st = AES67_RTP_ST_UNDERRUN;
    }
    s->valid = 0;
    jb->playout_ts += (uint32_t)jb->cfg.ptime_samples;
    jb->playout_idx = (uint8_t)((jb->playout_idx + 1u) % AES67_RTP_JB_SLOTS);
    return st;
}

uint16_t aes67_rtp_jb_level(const aes67_rtp_jb_t *jb)
{
    uint16_t n = 0;
    uint32_t i;

    if (jb == NULL) {
        return 0;
    }
    for (i = 0; i < AES67_RTP_JB_SLOTS; i++) {
        if (jb->slot[i].valid) {
            n++;
        }
    }
    return n;
}

int aes67_rtp_jb_primed(const aes67_rtp_jb_t *jb)
{
    if (jb == NULL || !jb->started) {
        return 0;
    }
    return (aes67_rtp_jb_level(jb) >= jb->cfg.depth_pkts) ? 1 : 0;
}
