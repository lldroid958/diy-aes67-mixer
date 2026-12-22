/*
 * aes67_sdp_sap.c - AES67 SAP/SDP announcement & stream discovery core (M1)
 *
 * Pure portable C99, no heap, no OS/RTOS/lwIP dependencies.
 * See aes67_sdp_sap.h for the wire contract, docs/06 for the bring-up
 * pipeline and spec/sections/e (M1) for the acceptance milestone.
 *
 * Invariants enforced in this file:
 *  A1  Every writer/reader is bounds-checked; no output byte is written
 *      past out_cap and no input byte is read past len.
 *  A2  SAP V=1 / IPv4 / no auth / no encryption / no zlib is the only
 *      accepted profile; everything else is rejected with a distinct
 *      status (zlib C=1 -> AES67_ERR_COMPRESSED, never silently ignored).
 *  A3  SDP encode is canonical (fixed line order, CRLF, uppercase GM id)
 *      so tools/aes67_rtp_codec.py reproduces it byte-for-byte.
 *  A4  48 samples/packet always: 48k@1ms or 96k@0.5ms; the exact MTU gate
 *      is 48*ch*3 <= 1460 (UDP <= 1472, IPv4 <= 1500).
 *  A5  Directory identity is (SAP origin source, msg id hash); deletes
 *      are matched on that tuple only and never SDP-parsed.
 *  A6  u32 ms timestamps: unsigned-difference comparisons are wrap-safe
 *      for intervals < 2^31 ms (~24.8 days), same rule as stack_dfac.c.
 */
#include "aes67_sdp_sap.h"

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

/* ------------------------------------------------------------------ */
/* Bounded text writer (sticky overflow, no snprintf/stdio dependency) */
/* ------------------------------------------------------------------ */
typedef struct {
    char  *buf;
    size_t cap;
    size_t len;
    int    ovf;
} wr_t;

static void wr_ch(wr_t *w, char c)
{
    if (w->len < w->cap) {
        w->buf[w->len] = c;
        w->len++;
    } else {
        w->ovf = 1;
    }
}

static void wr_str(wr_t *w, const char *s)
{
    while (*s != '\0') {
        wr_ch(w, *s);
        s++;
    }
}

static void wr_u64(wr_t *w, uint64_t v)
{
    char tmp[20];
    int k = 0;

    do {
        tmp[k] = (char)('0' + (unsigned)(v % 10u));
        k++;
        v /= 10u;
    } while (v != 0u);
    while (k > 0) {
        k--;
        wr_ch(w, tmp[k]);
    }
}

static void wr_ip4(wr_t *w, uint32_t ip)
{
    wr_u64(w, (ip >> 24) & 0xFFu);
    wr_ch(w, '.');
    wr_u64(w, (ip >> 16) & 0xFFu);
    wr_ch(w, '.');
    wr_u64(w, (ip >> 8) & 0xFFu);
    wr_ch(w, '.');
    wr_u64(w, ip & 0xFFu);
}

static void wr_hex2(wr_t *w, uint8_t b)
{
    static const char hx[] = "0123456789ABCDEF";

    wr_ch(w, hx[b >> 4]);
    wr_ch(w, hx[b & 0x0Fu]);
}

/* ------------------------------------------------------------------ */
/* Strict text reader cursor (digits only, overflow-checked)           */
/* ------------------------------------------------------------------ */
typedef struct {
    const char *p;
    size_t n;
    size_t i;
    int ok;
} rd_t;

static void rd_init(rd_t *r, const char *p, size_t n)
{
    r->p = p;
    r->n = n;
    r->i = 0;
    r->ok = 1;
}

static void rd_lit(rd_t *r, const char *lit)
{
    size_t k;

    if (!r->ok) {
        return;
    }
    for (k = 0; lit[k] != '\0'; k++) {
        if (r->i >= r->n || r->p[r->i] != lit[k]) {
            r->ok = 0;
            return;
        }
        r->i++;
    }
}

static void rd_u64(rd_t *r, uint64_t *v)
{
    uint64_t acc = 0;
    size_t start;

    if (!r->ok) {
        return;
    }
    start = r->i;
    while (r->i < r->n && r->p[r->i] >= '0' && r->p[r->i] <= '9') {
        unsigned d = (unsigned)(r->p[r->i] - '0');
        if (acc > (UINT64_MAX - d) / 10u) {
            r->ok = 0;
            return;
        }
        acc = acc * 10u + d;
        r->i++;
    }
    if (r->i == start) {
        r->ok = 0;
        return;
    }
    *v = acc;
}

/* Dotted quad: 4 parts, 1..3 digits, <= 255, no leading zeros. */
static void rd_ip4(rd_t *r, uint32_t *v)
{
    uint32_t acc = 0;
    int part;

    if (!r->ok) {
        return;
    }
    for (part = 0; part < 4; part++) {
        uint64_t oct = 0;
        size_t start = r->i;
        rd_u64(r, &oct);
        if (!r->ok || oct > 255u || (r->i - start) > 3u ||
            ((r->i - start) > 1u && r->p[start] == '0')) {
            r->ok = 0;
            return;
        }
        acc = (acc << 8) | (uint32_t)oct;
        if (part < 3) {
            rd_lit(r, ".");
        }
        if (!r->ok) {
            return;
        }
    }
    *v = acc;
}

static int hex_nib(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

/* EUI-64 "XX-XX-XX-XX-XX-XX-XX-XX" (upper or lower hex accepted). */
static void rd_gmid(rd_t *r, uint8_t id[8])
{
    int k;

    if (!r->ok) {
        return;
    }
    for (k = 0; k < 8; k++) {
        int hi, lo;
        if (r->n - r->i < 2u) {
            r->ok = 0;
            return;
        }
        hi = hex_nib(r->p[r->i]);
        lo = hex_nib(r->p[r->i + 1u]);
        if (hi < 0 || lo < 0) {
            r->ok = 0;
            return;
        }
        id[k] = (uint8_t)((hi << 4) | lo);
        r->i += 2u;
        if (k < 7) {
            rd_lit(r, "-");
        }
        if (!r->ok) {
            return;
        }
    }
}

static void rd_end(rd_t *r)
{
    if (r->ok && r->i != r->n) {
        r->ok = 0;
    }
}

static int starts(const char *p, size_t n, const char *pre)
{
    size_t k;

    for (k = 0; pre[k] != '\0'; k++) {
        if (k >= n || p[k] != pre[k]) {
            return 0;
        }
    }
    return 1;
}

static int line_is(const char *p, size_t n, const char *lit)
{
    size_t k;

    for (k = 0; lit[k] != '\0'; k++) {
        if (k >= n || p[k] != lit[k]) {
            return 0;
        }
    }
    return k == n;
}

/* ------------------------------------------------------------------ */
/* Hash / MTU / validation                                             */
/* ------------------------------------------------------------------ */
uint16_t aes67_sap_hash(const char *sdp, size_t sdp_len)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int b;

    if (sdp == NULL) {
        return 0xFFFFu;
    }
    for (i = 0; i < sdp_len; i++) {
        crc ^= (uint16_t)((uint16_t)(uint8_t)sdp[i] << 8);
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

uint32_t aes67_l24_payload_bytes(uint32_t sample_rate_hz, uint16_t ptime_us,
                                 uint8_t channels)
{
    uint64_t samples = ((uint64_t)sample_rate_hz * (uint64_t)ptime_us) /
                       1000000u;

    return (uint32_t)(samples * (uint64_t)channels *
                      (uint64_t)AES67_SDP_BYTES_PER_SAMPLE);
}

aes67_status_t aes67_mtu_check(uint32_t sample_rate_hz, uint16_t ptime_us,
                               uint8_t channels)
{
    if (!((sample_rate_hz == 48000u && ptime_us == 1000u) ||
          (sample_rate_hz == 96000u && ptime_us == 500u))) {
        return AES67_ERR_PARAM;
    }
    if (channels == 0u || channels > AES67_SDP_CH_MAX) {
        return AES67_ERR_PARAM;
    }
    if (aes67_l24_payload_bytes(sample_rate_hz, ptime_us, channels) >
        AES67_SDP_L24_MAX_BYTES) {
        return AES67_ERR_MTU;
    }
    return AES67_OK;
}

aes67_status_t aes67_sdp_validate(const aes67_sdp_t *s)
{
    size_t k;
    int found = 0;
    aes67_status_t st;

    if (s == NULL) {
        return AES67_ERR_NULL;
    }
    for (k = 0; k < AES67_SDP_NAME_MAX; k++) {
        if (s->name[k] == '\0') {
            found = 1;
            break;
        }
    }
    if (!found || k == 0u) {
        return AES67_ERR_PARAM;
    }
    {
        size_t j;
        for (j = 0; j < k; j++) {
            unsigned char c = (unsigned char)s->name[j];
            if (c < 0x20u || c > 0x7Eu) {
                return AES67_ERR_PARAM;
            }
        }
    }
    if (s->port == 0u) {
        return AES67_ERR_PARAM;
    }
    if (s->payload_type < 96u || s->payload_type > 127u) {
        return AES67_ERR_PARAM;
    }
    if (s->ttl == 0u) {
        return AES67_ERR_PARAM;
    }
    if ((s->mcast_ip >> 28) != 0xEu) {   /* 224.0.0.0 .. 239.255.255.255 */
        return AES67_ERR_PARAM;
    }
    if (s->direction > (uint8_t)AES67_SDP_SENDRECV) {
        return AES67_ERR_PARAM;
    }
    st = aes67_mtu_check(s->sample_rate_hz, s->ptime_us, s->channels);
    if (st != AES67_OK) {
        return st;
    }
    return AES67_OK;
}

/* ------------------------------------------------------------------ */
/* SDP encode (canonical, byte-exact with tools/aes67_rtp_codec.py)    */
/* ------------------------------------------------------------------ */
aes67_status_t aes67_sdp_encode(const aes67_sdp_t *s, char *out, size_t out_cap,
                                size_t *out_len)
{
    aes67_status_t st;
    wr_t w;
    int k;

    st = aes67_sdp_validate(s);
    if (st != AES67_OK) {
        return st;
    }
    if (out == NULL || out_len == NULL) {
        return AES67_ERR_NULL;
    }
    w.buf = out;
    w.cap = out_cap;
    w.len = 0;
    w.ovf = 0;

    wr_str(&w, "v=0\r\no=- ");
    wr_u64(&w, s->sess_id);
    wr_ch(&w, ' ');
    wr_u64(&w, s->sess_version);
    wr_str(&w, " IN IP4 ");
    wr_ip4(&w, s->origin_ip);
    wr_str(&w, "\r\ns=");
    wr_str(&w, s->name);
    wr_str(&w, "\r\nc=IN IP4 ");
    wr_ip4(&w, s->mcast_ip);
    wr_ch(&w, '/');
    wr_u64(&w, s->ttl);
    wr_str(&w, "\r\nt=0 0\r\na=clock-domain:PTPv2 ");
    wr_u64(&w, s->ptp_domain);
    wr_str(&w, "\r\nm=audio ");
    wr_u64(&w, s->port);
    wr_str(&w, " RTP/AVP ");
    wr_u64(&w, s->payload_type);
    wr_str(&w, "\r\na=rtpmap:");
    wr_u64(&w, s->payload_type);
    wr_str(&w, " L24/");
    wr_u64(&w, s->sample_rate_hz);
    wr_ch(&w, '/');
    wr_u64(&w, s->channels);
    wr_str(&w, (s->ptime_us == 1000u) ? "\r\na=ptime:1\r\n"
                                      : "\r\na=ptime:0.5\r\n");
    wr_str(&w, "a=ts-refclk:ptp=IEEE1588-2008:");
    for (k = 0; k < 8; k++) {
        wr_hex2(&w, s->gm_id[k]);
        if (k < 7) {
            wr_ch(&w, '-');
        }
    }
    wr_ch(&w, ':');
    wr_u64(&w, s->ptp_domain);
    wr_str(&w, "\r\na=mediaclk:direct=");
    wr_u64(&w, s->mediaclk_offset);
    if (s->direction == (uint8_t)AES67_SDP_SENDONLY) {
        wr_str(&w, "\r\na=sendonly\r\n");
    } else if (s->direction == (uint8_t)AES67_SDP_RECVONLY) {
        wr_str(&w, "\r\na=recvonly\r\n");
    } else {
        wr_str(&w, "\r\na=sendrecv\r\n");
    }

    if (w.ovf) {
        return AES67_ERR_BOUNDS;
    }
    *out_len = w.len;
    return AES67_OK;
}

/* ------------------------------------------------------------------ */
/* SDP parse (strict AES67-2018 subset)                                */
/* ------------------------------------------------------------------ */
#define SEEN_V    0x001u
#define SEEN_O    0x002u
#define SEEN_S    0x004u
#define SEEN_C    0x008u
#define SEEN_T    0x010u
#define SEEN_CLK  0x020u
#define SEEN_M    0x040u
#define SEEN_MAP  0x080u
#define SEEN_PT   0x100u
#define SEEN_TS   0x200u
#define SEEN_MC   0x400u
#define SEEN_DIR  0x800u
#define SEEN_ALL  0xFFFu

#define MARK(bit)                                                            \
    do {                                                                     \
        if (seen & (bit)) {                                                  \
            return AES67_ERR_FORMAT;   /* duplicate line */                  \
        }                                                                    \
        seen |= (bit);                                                       \
    } while (0)

aes67_status_t aes67_sdp_parse(const char *text, size_t len, aes67_sdp_t *s)
{
    uint16_t seen = 0;
    uint64_t a, b, c;
    uint8_t m_pt = 0, map_pt = 0, clk_dom = 0, ts_dom = 0;
    size_t pos = 0;
    int first = 1;

    if (text == NULL || s == NULL) {
        return AES67_ERR_NULL;
    }
    if (len == 0u) {
        return AES67_ERR_LENGTH;
    }
    memset(s, 0, sizeof(*s));

    while (pos < len) {
        const char *ln;
        size_t n, e, k;
        rd_t r;

        e = pos;
        while (e < len && text[e] != '\n') {
            e++;
        }
        n = e - pos;
        if (n > 0u && text[pos + n - 1u] == '\r') {
            n--;
        }
        ln = text + pos;
        pos = (e < len) ? e + 1u : len;

        if (n == 0u) {
            return AES67_ERR_FORMAT;   /* blank line */
        }
        for (k = 0; k < n; k++) {
            unsigned char ch = (unsigned char)ln[k];
            if (ch < 0x20u || ch > 0x7Eu) {
                return AES67_ERR_FORMAT;
            }
        }

        if (first) {
            first = 0;
            if (line_is(ln, n, "v=0")) {
                seen |= SEEN_V;
                continue;
            }
            if (starts(ln, n, "v=")) {
                return AES67_ERR_VERSION;
            }
            return AES67_ERR_FORMAT;
        }

        if (starts(ln, n, "v=")) {
            return AES67_ERR_FORMAT;   /* v= only legal as first line */
        } else if (starts(ln, n, "o=")) {
            size_t start;
            MARK(SEEN_O);
            rd_init(&r, ln, n);
            rd_lit(&r, "o=");
            start = r.i;               /* username: 1..16 chars, no space */
            while (r.ok && r.i < r.n && r.p[r.i] != ' ') {
                r.i++;
            }
            if (!r.ok || (r.i - start) == 0u || (r.i - start) > 16u) {
                return AES67_ERR_FORMAT;
            }
            rd_lit(&r, " ");
            rd_u64(&r, &s->sess_id);
            rd_lit(&r, " ");
            rd_u64(&r, &s->sess_version);
            rd_lit(&r, " IN IP4 ");
            rd_ip4(&r, &s->origin_ip);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
        } else if (starts(ln, n, "s=")) {
            MARK(SEEN_S);
            if (n < 3u || (n - 2u) > (AES67_SDP_NAME_MAX - 1u)) {
                return AES67_ERR_PARAM;
            }
            memcpy(s->name, ln + 2, n - 2u);
            s->name[n - 2u] = '\0';
        } else if (starts(ln, n, "c=")) {
            MARK(SEEN_C);
            rd_init(&r, ln, n);
            rd_lit(&r, "c=IN IP4 ");
            rd_ip4(&r, &s->mcast_ip);
            rd_lit(&r, "/");
            rd_u64(&r, &a);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a == 0u || a > 255u) {
                return AES67_ERR_PARAM;
            }
            s->ttl = (uint8_t)a;
            if ((s->mcast_ip >> 28) != 0xEu) {
                return AES67_ERR_PARAM;
            }
        } else if (starts(ln, n, "t=")) {
            MARK(SEEN_T);
            if (!line_is(ln, n, "t=0 0")) {
                return AES67_ERR_PARAM;
            }
        } else if (starts(ln, n, "a=clock-domain:")) {
            MARK(SEEN_CLK);
            rd_init(&r, ln, n);
            rd_lit(&r, "a=clock-domain:PTPv2 ");
            rd_u64(&r, &a);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a > 255u) {
                return AES67_ERR_PARAM;
            }
            clk_dom = (uint8_t)a;
        } else if (starts(ln, n, "m=")) {
            MARK(SEEN_M);
            rd_init(&r, ln, n);
            rd_lit(&r, "m=audio ");
            rd_u64(&r, &a);
            rd_lit(&r, " RTP/AVP ");
            rd_u64(&r, &b);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a == 0u || a > 65535u || b < 96u || b > 127u) {
                return AES67_ERR_PARAM;
            }
            s->port = (uint16_t)a;
            m_pt = (uint8_t)b;
        } else if (starts(ln, n, "a=rtpmap:")) {
            MARK(SEEN_MAP);
            rd_init(&r, ln, n);
            rd_lit(&r, "a=rtpmap:");
            rd_u64(&r, &a);
            rd_lit(&r, " L24/");
            rd_u64(&r, &b);
            rd_lit(&r, "/");
            rd_u64(&r, &c);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a > 255u || (b != 48000u && b != 96000u) ||
                c == 0u || c > AES67_SDP_CH_MAX) {
                return AES67_ERR_PARAM;
            }
            map_pt = (uint8_t)a;
            s->sample_rate_hz = (uint32_t)b;
            s->channels = (uint8_t)c;
        } else if (starts(ln, n, "a=ptime:")) {
            MARK(SEEN_PT);
            if (line_is(ln, n, "a=ptime:1")) {
                s->ptime_us = 1000;
            } else if (line_is(ln, n, "a=ptime:0.5")) {
                s->ptime_us = 500;
            } else {
                return AES67_ERR_PARAM;
            }
        } else if (starts(ln, n, "a=ts-refclk:")) {
            MARK(SEEN_TS);
            rd_init(&r, ln, n);
            rd_lit(&r, "a=ts-refclk:ptp=IEEE1588-2008:");
            rd_gmid(&r, s->gm_id);
            rd_lit(&r, ":");
            rd_u64(&r, &a);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a > 255u) {
                return AES67_ERR_PARAM;
            }
            ts_dom = (uint8_t)a;
        } else if (starts(ln, n, "a=mediaclk:")) {
            MARK(SEEN_MC);
            rd_init(&r, ln, n);
            rd_lit(&r, "a=mediaclk:direct=");
            rd_u64(&r, &a);
            rd_end(&r);
            if (!r.ok) {
                return AES67_ERR_FORMAT;
            }
            if (a > UINT32_MAX) {
                return AES67_ERR_PARAM;
            }
            s->mediaclk_offset = (uint32_t)a;
        } else if (line_is(ln, n, "a=sendonly")) {
            MARK(SEEN_DIR);
            s->direction = (uint8_t)AES67_SDP_SENDONLY;
        } else if (line_is(ln, n, "a=recvonly")) {
            MARK(SEEN_DIR);
            s->direction = (uint8_t)AES67_SDP_RECVONLY;
        } else if (line_is(ln, n, "a=sendrecv")) {
            MARK(SEEN_DIR);
            s->direction = (uint8_t)AES67_SDP_SENDRECV;
        } else if (starts(ln, n, "a=")) {
            /* Unknown attribute (e.g. a=source-filter): ignored. */
        } else {
            return AES67_ERR_FORMAT;
        }
    }

    if ((seen & SEEN_ALL) != SEEN_ALL) {
        return AES67_ERR_MISSING;
    }
    if (map_pt != m_pt || ts_dom != clk_dom) {
        return AES67_ERR_PARAM;
    }
    s->payload_type = m_pt;
    s->ptp_domain = clk_dom;
    return aes67_sdp_validate(s);
}

/* ------------------------------------------------------------------ */
/* SAP encode / decode (RFC 2974, IPv4 profile)                        */
/* ------------------------------------------------------------------ */
aes67_status_t aes67_sap_encode(uint8_t msg_type, uint16_t msg_id_hash,
                                uint32_t origin_ip, const char *sdp,
                                size_t sdp_len, uint8_t *out, size_t out_cap,
                                size_t *out_len)
{
    static const char mime[AES67_SAP_MIME_BYTES] = "application/sdp";
    size_t need;

    if (out == NULL || out_len == NULL) {
        return AES67_ERR_NULL;
    }
    if (sdp == NULL) {
        return AES67_ERR_NULL;
    }
    if (msg_type > (uint8_t)AES67_SAP_DELETE) {
        return AES67_ERR_PARAM;
    }
    if (sdp_len == 0u || sdp_len > AES67_SDP_MAX_TEXT) {
        return AES67_ERR_LENGTH;
    }
    need = AES67_SAP_HEADER_BYTES + AES67_SAP_MIME_BYTES + sdp_len;
    if (need > AES67_SDP_UDP_MAX_BYTES) {
        return AES67_ERR_LENGTH;   /* never fragment SAP on this profile */
    }
    if (out_cap < need) {
        return AES67_ERR_BOUNDS;
    }
    out[0] = (uint8_t)((AES67_SAP_VERSION << 5) | (msg_type << 2));
    out[1] = 0;                    /* auth_len = 0 */
    put_u16(out + 2, msg_id_hash);
    put_u32(out + 4, origin_ip);
    memcpy(out + 8, mime, AES67_SAP_MIME_BYTES); /* includes NUL */
    memcpy(out + AES67_SAP_HEADER_BYTES + AES67_SAP_MIME_BYTES, sdp, sdp_len);
    *out_len = need;
    return AES67_OK;
}

aes67_status_t aes67_sap_decode(const uint8_t *buf, size_t len,
                                aes67_sap_hdr_t *hdr, const char **sdp_out,
                                size_t *sdp_len_out)
{
    static const char mime[AES67_SAP_MIME_BYTES] = "application/sdp";
    uint8_t b0;

    if (buf == NULL || hdr == NULL) {
        return AES67_ERR_NULL;
    }
    if (len < AES67_SAP_HEADER_BYTES) {
        return AES67_ERR_BOUNDS;
    }
    b0 = buf[0];
    if ((b0 >> 5) != (uint8_t)AES67_SAP_VERSION) {
        return AES67_ERR_VERSION;
    }
    if (b0 & 0x10u) {
        return AES67_ERR_ADDR_TYPE; /* IPv6 origin not supported */
    }
    if (b0 & 0x08u) {
        return AES67_ERR_FLAGS;     /* reserved R bit */
    }
    if (b0 & 0x02u) {
        return AES67_ERR_ENCRYPTED;
    }
    if (b0 & 0x01u) {
        return AES67_ERR_COMPRESSED; /* zlib rejected gracefully */
    }
    if (buf[1] != 0u) {
        return AES67_ERR_AUTH;
    }
    if (len < AES67_SAP_HEADER_BYTES + AES67_SAP_MIME_BYTES) {
        return AES67_ERR_LENGTH;
    }
    if (memcmp(buf + AES67_SAP_HEADER_BYTES, mime, AES67_SAP_MIME_BYTES) != 0) {
        return AES67_ERR_MIME;
    }
    if (len == AES67_SAP_HEADER_BYTES + AES67_SAP_MIME_BYTES) {
        return AES67_ERR_LENGTH;    /* empty SDP payload */
    }
    hdr->msg_type = (uint8_t)((b0 >> 2) & 0x01u);
    hdr->msg_id_hash = get_u16(buf + 2);
    hdr->origin_ip = get_u32(buf + 4);
    if (sdp_out != NULL) {
        *sdp_out = (const char *)(buf + AES67_SAP_HEADER_BYTES +
                                  AES67_SAP_MIME_BYTES);
    }
    if (sdp_len_out != NULL) {
        *sdp_len_out = len - AES67_SAP_HEADER_BYTES - AES67_SAP_MIME_BYTES;
    }
    return AES67_OK;
}

/* ------------------------------------------------------------------ */
/* Stream directory                                                    */
/* ------------------------------------------------------------------ */
static int dir_find_idx(const aes67_dir_t *dir, uint32_t origin_ip,
                        uint16_t msg_id_hash)
{
    int i;

    for (i = 0; i < (int)AES67_MAX_STREAMS; i++) {
        if (dir->stream[i].in_use && dir->stream[i].origin_ip == origin_ip &&
            dir->stream[i].msg_id_hash == msg_id_hash) {
            return i;
        }
    }
    return -1;
}

void aes67_dir_init(aes67_dir_t *dir, uint32_t timeout_ms)
{
    if (dir == NULL) {
        return;
    }
    memset(dir, 0, sizeof(*dir));
    if (timeout_ms == 0u) {
        timeout_ms = AES67_DIR_DEFAULT_TIMEOUT_MS;
    }
    if (timeout_ms < AES67_DIR_TIMEOUT_MIN_MS) {
        timeout_ms = AES67_DIR_TIMEOUT_MIN_MS;
    }
    if (timeout_ms > AES67_DIR_TIMEOUT_MAX_MS) {
        timeout_ms = AES67_DIR_TIMEOUT_MAX_MS;
    }
    dir->timeout_ms = timeout_ms;
}

aes67_status_t aes67_dir_rx(aes67_dir_t *dir, const uint8_t *buf, size_t len,
                            uint32_t now_ms, aes67_dir_evt_t *evt)
{
    aes67_sap_hdr_t h;
    const char *sdp;
    size_t sdp_len;
    aes67_status_t st;
    aes67_sdp_t parsed;
    int i, free_slot;

    if (evt != NULL) {
        evt->type = AES67_DIR_EVT_NONE;
        evt->slot = -1;
    }
    if (dir == NULL) {
        return AES67_ERR_NULL;
    }
    st = aes67_sap_decode(buf, len, &h, &sdp, &sdp_len);
    if (st != AES67_OK) {
        dir->stat_rejected++;
        return st;
    }

    if (h.msg_type == (uint8_t)AES67_SAP_DELETE) {
        /* RFC 2974 identity: (origin source, msg id hash). The delete
         * payload may be the full SDP or just the o= line; never parsed. */
        i = dir_find_idx(dir, h.origin_ip, h.msg_id_hash);
        if (i < 0) {
            return AES67_ST_NOT_FOUND;
        }
        memset(&dir->stream[i], 0, sizeof(dir->stream[i]));
        dir->stat_deleted++;
        if (evt != NULL) {
            evt->type = AES67_DIR_EVT_DELETED;
            evt->slot = i;
        }
        return AES67_OK;
    }

    st = aes67_sdp_parse(sdp, sdp_len, &parsed);
    if (st != AES67_OK) {
        dir->stat_rejected++;
        return st;
    }

    i = dir_find_idx(dir, h.origin_ip, h.msg_id_hash);
    if (i >= 0) {
        dir->stream[i].sdp = parsed;
        dir->stream[i].last_seen_ms = now_ms;
        dir->stat_refreshed++;
        if (evt != NULL) {
            evt->type = AES67_DIR_EVT_REFRESHED;
            evt->slot = i;
        }
        return AES67_OK;
    }

    free_slot = -1;
    for (i = 0; i < (int)AES67_MAX_STREAMS; i++) {
        if (!dir->stream[i].in_use) {
            free_slot = i;
            break;
        }
    }
    if (free_slot < 0) {
        dir->stat_full++;
        return AES67_ERR_NO_SPACE;
    }
    dir->stream[free_slot].in_use = 1;
    dir->stream[free_slot].origin_ip = h.origin_ip;
    dir->stream[free_slot].msg_id_hash = h.msg_id_hash;
    dir->stream[free_slot].last_seen_ms = now_ms;
    dir->stream[free_slot].sdp = parsed;
    dir->stat_added++;
    if (evt != NULL) {
        evt->type = AES67_DIR_EVT_ADDED;
        evt->slot = free_slot;
    }
    return AES67_OK;
}

uint8_t aes67_dir_tick(aes67_dir_t *dir, uint32_t now_ms)
{
    uint8_t n = 0;
    int i;

    if (dir == NULL) {
        return 0;
    }
    for (i = 0; i < (int)AES67_MAX_STREAMS; i++) {
        if (dir->stream[i].in_use &&
            (int32_t)(now_ms - dir->stream[i].last_seen_ms) >
            (int32_t)dir->timeout_ms) {
            memset(&dir->stream[i], 0, sizeof(dir->stream[i]));
            dir->stat_expired++;
            n++;
        }
    }
    return n;
}

int aes67_dir_count(const aes67_dir_t *dir)
{
    int i, n = 0;

    if (dir == NULL) {
        return 0;
    }
    for (i = 0; i < (int)AES67_MAX_STREAMS; i++) {
        if (dir->stream[i].in_use) {
            n++;
        }
    }
    return n;
}

const aes67_stream_t *aes67_dir_find(const aes67_dir_t *dir, uint32_t origin_ip,
                                     uint16_t msg_id_hash)
{
    int i;

    if (dir == NULL) {
        return NULL;
    }
    i = dir_find_idx(dir, origin_ip, msg_id_hash);
    return (i >= 0) ? &dir->stream[i] : NULL;
}
