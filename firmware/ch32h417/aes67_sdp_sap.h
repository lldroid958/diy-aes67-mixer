/*
 * aes67_sdp_sap.h - AES67 SAP/SDP announcement & stream discovery core (M1)
 *
 * Repo   : diy-aes67-mixer (docs/06-gigabit-aes67-bringup.md,
 *                           spec/sections/e-verification-and-standards.md M1)
 * Target : CH32H417 control plane + host unit tests.
 *
 * Pure portable C99. No RTOS, no lwIP, no sockets, no dynamic allocation.
 * All state lives in caller-provided fixed-size structs (same conventions
 * as firmware/ch32h417/stack_dfac.h, PR #44).
 *
 * SAP wire header (RFC 2974), IPv4 profile, 8 bytes, network byte order:
 *   off 0     V=1[7:5] | A[4] | R[3] | T[2] | E[1] | C[0]
 *             A=0 IPv4 (IPv6 rejected), T=0 announce / 1 delete,
 *             R/E/C must be 0 (no encryption, no zlib compression).
 *   off 1     auth len in 32-bit words (must be 0; no authentication)
 *   off 2..3  msg id hash u16
 *   off 4..7  originating source IPv4
 *   off 8..23 MIME payload type "application/sdp\0" (16 bytes)
 *   off 24..  SDP text (RFC 4566, CRLF-terminated lines)
 *
 * Session identity is (originating source, msg id hash) per RFC 2974; the
 * directory keys on exactly that tuple, so a delete payload is never SDP-
 * parsed (it may legally be just the o= line). The hash algorithm is not
 * fixed by RFC 2974; this core uses CRC-16/CCITT-FALSE over the announce
 * SDP text (aes67_sap_hash), mirrored by tools/aes67_rtp_codec.py. Deletes
 * MUST reuse the announce hash.
 *
 * SDP profile (AES67-2018 subset, canonical byte-exact encode order):
 *   v=0 / o=- <id> <ver> IN IP4 <unicast> / s=<name> /
 *   c=IN IP4 <mcast>/<ttl> / t=0 0 / a=clock-domain:PTPv2 <dom> /
 *   m=audio <port> RTP/AVP <pt> / a=rtpmap:<pt> L24/<rate>/<ch> /
 *   a=ptime:<1|0.5> / a=ts-refclk:ptp=IEEE1588-2008:<gm-id>:<dom> /
 *   a=mediaclk:direct=<offset> / a=<sendonly|recvonly|sendrecv>
 * The parser accepts LF or CRLF, any line order after v=0, and ignores
 * unknown a= attributes (e.g. a=source-filter); everything else is strict.
 *
 * Supported combos (params/fpga_and_latency.yaml): 48000 Hz @ ptime 1 ms
 * and 96000 Hz @ ptime 0.5 ms -> always 48 samples/packet. L24 budget:
 *   1500 MTU - 20 IPv4 - 8 UDP = 1472 UDP bytes
 *   1472 - 12 RTP = 1460 L24 payload bytes
 *   48 samples * 3 B = 144 B/channel -> max 10 channels (8-ch: 1152 B).
 * Channel counts 1..32 are syntactically allowed, but the exact MTU check
 * rejects anything above 10 at 48 samples/packet (32-ch would need
 * <= 15 samples/pkt = 0.3125 ms, outside this profile).
 */
#ifndef AES67_SDP_SAP_H
#define AES67_SDP_SAP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Wire constants                                                      */
/* ------------------------------------------------------------------ */
#define AES67_SAP_UDP_PORT        9875U  /* must equal SAP_UDP_PORT (aes67_config.h) */
#ifdef SAP_UDP_PORT
#if (SAP_UDP_PORT + 0) != 9875
#error "SAP_UDP_PORT / AES67_SAP_UDP_PORT mismatch (aes67_config.h)"
#endif
#endif

#define AES67_SAP_VERSION         1u     /* 3-bit field */
#define AES67_SAP_HEADER_BYTES    8u     /* IPv4 origin, auth_len = 0 */
#define AES67_SAP_MIME_BYTES      16u    /* "application/sdp" + NUL */
#define AES67_SAP_ANNOUNCE        0u
#define AES67_SAP_DELETE          1u

#define AES67_SDP_MAX_TEXT        512u   /* canonical SDP worst case < 340 B */
#define AES67_SDP_NAME_MAX        32u    /* s= text incl NUL */
#define AES67_SAP_MAX_PACKET      (AES67_SAP_HEADER_BYTES + AES67_SAP_MIME_BYTES + AES67_SDP_MAX_TEXT)

/* Exact MTU budget (no IPv4 options, no VLAN, no RTP CSRC/extension). */
#define AES67_SDP_ETH_MTU         1500u
#define AES67_SDP_IPV4_BYTES      20u
#define AES67_SDP_UDP_HDR_BYTES   8u
#define AES67_SDP_RTP_HDR_BYTES   12u
#define AES67_SDP_UDP_MAX_BYTES   (AES67_SDP_ETH_MTU - AES67_SDP_IPV4_BYTES - AES67_SDP_UDP_HDR_BYTES) /* 1472 */
#define AES67_SDP_L24_MAX_BYTES   (AES67_SDP_UDP_MAX_BYTES - AES67_SDP_RTP_HDR_BYTES)                /* 1460 */
#define AES67_SDP_SAMPLES_PER_PKT 48u    /* 48k@1ms and 96k@0.5ms */
#define AES67_SDP_BYTES_PER_SAMPLE 3u    /* L24 big-endian */
#define AES67_SDP_CH_MAX          32u    /* syntactic cap; MTU check is tighter */
#define AES67_SDP_CH_MTU_MAX      (AES67_SDP_L24_MAX_BYTES / (AES67_SDP_SAMPLES_PER_PKT * AES67_SDP_BYTES_PER_SAMPLE)) /* 10 */

#ifdef AES67_RTP_HEADER_BYTES
#if (AES67_RTP_HEADER_BYTES + 0) != 12
#error "AES67_RTP_HEADER_BYTES / AES67_SDP_RTP_HDR_BYTES mismatch"
#endif
#endif
#ifdef AES67_SAMPLES_PER_PKT
#if (AES67_SAMPLES_PER_PKT + 0) != 48
#error "AES67_SAMPLES_PER_PKT / AES67_SDP_SAMPLES_PER_PKT mismatch"
#endif
#endif

/* ------------------------------------------------------------------ */
/* Status codes                                                        */
/* ------------------------------------------------------------------ */
typedef enum {
    AES67_OK = 0,
    AES67_ERR_NULL       = 1,   /* NULL argument                             */
    AES67_ERR_BOUNDS     = 2,   /* out_cap too small / packet < 8 B          */
    AES67_ERR_VERSION    = 3,   /* SAP V != 1 or SDP v != 0                  */
    AES67_ERR_ADDR_TYPE  = 4,   /* SAP A=1 (IPv6 origin) unsupported         */
    AES67_ERR_FLAGS      = 5,   /* SAP reserved R bit set                    */
    AES67_ERR_ENCRYPTED  = 6,   /* SAP E=1 unsupported                       */
    AES67_ERR_COMPRESSED = 7,   /* SAP C=1 (zlib) rejected gracefully        */
    AES67_ERR_AUTH       = 8,   /* SAP auth_len != 0 unsupported             */
    AES67_ERR_MIME       = 9,   /* payload type != "application/sdp\0"       */
    AES67_ERR_LENGTH     = 10,  /* truncation / empty payload / oversize     */
    AES67_ERR_FORMAT     = 11,  /* malformed SDP line / syntax               */
    AES67_ERR_MISSING    = 12,  /* required SDP line absent (e.g. ts-refclk) */
    AES67_ERR_PARAM      = 13,  /* field out of profile range                */
    AES67_ERR_MTU        = 14,  /* L24 payload exceeds 1460 B / 1500 frame   */
    AES67_ERR_NO_SPACE   = 15,  /* stream directory full                     */
    AES67_ST_NOT_FOUND   = 16   /* delete for an unknown session (no-op)     */
} aes67_status_t;

/* SDP direction attribute (a=sendonly / recvonly / sendrecv). */
typedef enum {
    AES67_SDP_SENDONLY = 0,
    AES67_SDP_RECVONLY = 1,
    AES67_SDP_SENDRECV = 2
} aes67_direction_t;

/* ------------------------------------------------------------------ */
/* Fixed-size structs (no heap anywhere)                               */
/* ------------------------------------------------------------------ */
typedef struct {
    uint64_t sess_id;               /* o= session id                       */
    uint64_t sess_version;          /* o= session version                  */
    uint32_t origin_ip;             /* o= unicast IPv4 (host order)        */
    uint32_t mcast_ip;              /* c= group IPv4 (host order)          */
    uint8_t  ttl;                   /* c= TTL 1..255                       */
    uint16_t port;                  /* m= UDP port, nonzero                */
    uint8_t  payload_type;          /* m=/rtpmap PT 96..127                */
    uint32_t sample_rate_hz;        /* 48000 | 96000                       */
    uint16_t ptime_us;              /* 1000 (48k) | 500 (96k)              */
    uint8_t  channels;              /* 1..32, MTU-limited to 10            */
    uint8_t  ptp_domain;            /* clock-domain == ts-refclk domain    */
    uint8_t  gm_id[8];              /* PTP grandmaster EUI-64              */
    uint32_t mediaclk_offset;       /* a=mediaclk:direct=<offset>          */
    uint8_t  direction;             /* aes67_direction_t                   */
    char     name[AES67_SDP_NAME_MAX]; /* s= printable, NUL-terminated     */
} aes67_sdp_t;

typedef struct {
    uint8_t  msg_type;              /* AES67_SAP_ANNOUNCE / AES67_SAP_DELETE */
    uint16_t msg_id_hash;
    uint32_t origin_ip;             /* originating source IPv4, host order  */
} aes67_sap_hdr_t;

/* ------------------------------------------------------------------ */
/* Stream directory (fixed capacity, RFC 2974 identity + timeout)      */
/* ------------------------------------------------------------------ */
#define AES67_MAX_STREAMS            8u
#define AES67_DIR_DEFAULT_TIMEOUT_MS 20000u  /* 10 x SAP_ANNOUNCE_INTERVAL_MS */
#define AES67_DIR_TIMEOUT_MIN_MS     100u
#define AES67_DIR_TIMEOUT_MAX_MS     3600000u

typedef struct {
    uint8_t     in_use;
    uint32_t    origin_ip;          /* SAP originating source               */
    uint16_t    msg_id_hash;        /* SAP msg id hash                      */
    uint32_t    last_seen_ms;       /* last announce/refresh timestamp      */
    aes67_sdp_t sdp;                /* last parsed announcement             */
} aes67_stream_t;

typedef enum {
    AES67_DIR_EVT_NONE = 0,
    AES67_DIR_EVT_ADDED,
    AES67_DIR_EVT_REFRESHED,
    AES67_DIR_EVT_DELETED
} aes67_dir_evt_type_t;

typedef struct {
    aes67_dir_evt_type_t type;
    int slot;                       /* -1 when type == NONE                 */
} aes67_dir_evt_t;

typedef struct {
    aes67_stream_t stream[AES67_MAX_STREAMS];
    uint32_t timeout_ms;
    uint32_t stat_added;
    uint32_t stat_refreshed;
    uint32_t stat_deleted;
    uint32_t stat_expired;
    uint32_t stat_rejected;         /* wire / SDP errors                    */
    uint32_t stat_full;             /* announces dropped: no free slot      */
} aes67_dir_t;

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */
/* CRC-16/CCITT-FALSE over the SDP text: poly 0x1021, init 0xFFFF, no
 * reflect, xorout 0 (check value crc16("123456789") = 0x29B1). */
uint16_t aes67_sap_hash(const char *sdp, size_t sdp_len);

/* L24 audio payload bytes for one packet. Only meaningful for the two
 * profile combos (always 48 samples/pkt); run aes67_mtu_check first. */
uint32_t aes67_l24_payload_bytes(uint32_t sample_rate_hz, uint16_t ptime_us,
                                 uint8_t channels);

/* Exact MTU gate: ERR_PARAM for unsupported rate/ptime/ch, ERR_MTU when
 * 48 * ch * 3 > 1460 (i.e. UDP > 1472 or IPv4 > 1500). */
aes67_status_t aes67_mtu_check(uint32_t sample_rate_hz, uint16_t ptime_us,
                               uint8_t channels);

aes67_status_t aes67_sdp_validate(const aes67_sdp_t *s);

/* Canonical CRLF text, no NUL terminator; *out_len counts text bytes. */
aes67_status_t aes67_sdp_encode(const aes67_sdp_t *s, char *out, size_t out_cap,
                                size_t *out_len);

/* Strict AES67 subset parser. On error *s is unspecified. */
aes67_status_t aes67_sdp_parse(const char *text, size_t len, aes67_sdp_t *s);

aes67_status_t aes67_sap_encode(uint8_t msg_type, uint16_t msg_id_hash,
                                uint32_t origin_ip, const char *sdp,
                                size_t sdp_len, uint8_t *out, size_t out_cap,
                                size_t *out_len);

/* sdp_out points into buf; sdp_len_out excludes header + MIME. */
aes67_status_t aes67_sap_decode(const uint8_t *buf, size_t len,
                                aes67_sap_hdr_t *hdr, const char **sdp_out,
                                size_t *sdp_len_out);

/* timeout_ms 0 -> default; clamped to [100, 3600000] ms. */
void aes67_dir_init(aes67_dir_t *dir, uint32_t timeout_ms);

/* Feed one received SAP datagram (announce / refresh / delete). */
aes67_status_t aes67_dir_rx(aes67_dir_t *dir, const uint8_t *buf, size_t len,
                            uint32_t now_ms, aes67_dir_evt_t *evt);

/* Expire entries idle > timeout_ms. Wrap-safe for intervals < 2^31 ms.
 * Returns the number of entries evicted. */
uint8_t aes67_dir_tick(aes67_dir_t *dir, uint32_t now_ms);

int aes67_dir_count(const aes67_dir_t *dir);
const aes67_stream_t *aes67_dir_find(const aes67_dir_t *dir, uint32_t origin_ip,
                                     uint16_t msg_id_hash);

#ifdef __cplusplus
}
#endif
#endif /* AES67_SDP_SAP_H */
