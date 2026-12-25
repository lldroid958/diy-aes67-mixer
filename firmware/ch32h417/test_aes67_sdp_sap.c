/*
 * test_aes67_sdp_sap.c - host unit tests for the AES67 SAP/SDP core (M1)
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/aes67_sdp_sap.c firmware/ch32h417/test_aes67_sdp_sap.c \
 *     -o build/test_aes67_sdp_sap
 *
 * Prints "TEST_AES67_SDP_SAP: PASS" only if every assertion passes.
 * Golden wire vectors are shared byte-for-byte with tools/aes67_rtp_codec.py
 * (--self-test), proving C99 <-> Python3 codec equivalence.
 * tools/test_aes67_sdp_sap_c_interop.py additionally drives this binary in
 * two cross-check modes (no-arg self-test output is unchanged):
 *   --emit-sap-hex    : print named C-encoded SAP vectors as "name hex" lines
 *   --decode-sap-hex  : read hex SAP packets on stdin (one per line), print
 *                       "OK_ANN <fields> <re-encoded SDP hex>",
 *                       "OK_DEL <hash> <origin_ip>", or "ERR <code>"
 */
#include "aes67_sdp_sap.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_AES67_SDP_SAP: FAIL %s:%d: %s\n", __FILE__,         \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

#define IP4(a, b, c, d)                                                      \
    (((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) |                         \
     ((uint32_t)(c) << 8) | (uint32_t)(d))

/* Golden vectors (byte-exact mirror in tools/aes67_rtp_codec.py). */
static const char GOLDEN_SDP_48K[] =
    "v=0\r\no=- 12345 1 IN IP4 192.168.1.10\r\ns=DIY-Mixer A\r\n"
    "c=IN IP4 239.69.0.1/32\r\nt=0 0\r\na=clock-domain:PTPv2 0\r\n"
    "m=audio 5004 RTP/AVP 96\r\na=rtpmap:96 L24/48000/8\r\na=ptime:1\r\n"
    "a=ts-refclk:ptp=IEEE1588-2008:00-1D-C1-FF-FE-12-34-56:0\r\n"
    "a=mediaclk:direct=0\r\na=sendonly\r\n";
static const char GOLDEN_SDP_96K[] =
    "v=0\r\no=- 18446744073709551615 2 IN IP4 192.168.1.11\r\n"
    "s=DIY-Mixer B 96k\r\nc=IN IP4 239.69.0.2/16\r\nt=0 0\r\n"
    "a=clock-domain:PTPv2 4\r\nm=audio 5006 RTP/AVP 97\r\n"
    "a=rtpmap:97 L24/96000/4\r\na=ptime:0.5\r\n"
    "a=ts-refclk:ptp=IEEE1588-2008:00-1D-C1-FF-FE-AB-CD-EF:4\r\n"
    "a=mediaclk:direct=96000\r\na=recvonly\r\n";
static const uint8_t GOLDEN_SAP_48K[] = {
    0x20, 0x00, 0xBD, 0x76, 0xC0, 0xA8, 0x01, 0x0A, 0x61, 0x70, 0x70, 0x6C,
    0x69, 0x63, 0x61, 0x74, 0x69, 0x6F, 0x6E, 0x2F, 0x73, 0x64, 0x70, 0x00,
    0x76, 0x3D, 0x30, 0x0D, 0x0A, 0x6F, 0x3D, 0x2D, 0x20, 0x31, 0x32, 0x33,
    0x34, 0x35, 0x20, 0x31, 0x20, 0x49, 0x4E, 0x20, 0x49, 0x50, 0x34, 0x20,
    0x31, 0x39, 0x32, 0x2E, 0x31, 0x36, 0x38, 0x2E, 0x31, 0x2E, 0x31, 0x30,
    0x0D, 0x0A, 0x73, 0x3D, 0x44, 0x49, 0x59, 0x2D, 0x4D, 0x69, 0x78, 0x65,
    0x72, 0x20, 0x41, 0x0D, 0x0A, 0x63, 0x3D, 0x49, 0x4E, 0x20, 0x49, 0x50,
    0x34, 0x20, 0x32, 0x33, 0x39, 0x2E, 0x36, 0x39, 0x2E, 0x30, 0x2E, 0x31,
    0x2F, 0x33, 0x32, 0x0D, 0x0A, 0x74, 0x3D, 0x30, 0x20, 0x30, 0x0D, 0x0A,
    0x61, 0x3D, 0x63, 0x6C, 0x6F, 0x63, 0x6B, 0x2D, 0x64, 0x6F, 0x6D, 0x61,
    0x69, 0x6E, 0x3A, 0x50, 0x54, 0x50, 0x76, 0x32, 0x20, 0x30, 0x0D, 0x0A,
    0x6D, 0x3D, 0x61, 0x75, 0x64, 0x69, 0x6F, 0x20, 0x35, 0x30, 0x30, 0x34,
    0x20, 0x52, 0x54, 0x50, 0x2F, 0x41, 0x56, 0x50, 0x20, 0x39, 0x36, 0x0D,
    0x0A, 0x61, 0x3D, 0x72, 0x74, 0x70, 0x6D, 0x61, 0x70, 0x3A, 0x39, 0x36,
    0x20, 0x4C, 0x32, 0x34, 0x2F, 0x34, 0x38, 0x30, 0x30, 0x30, 0x2F, 0x38,
    0x0D, 0x0A, 0x61, 0x3D, 0x70, 0x74, 0x69, 0x6D, 0x65, 0x3A, 0x31, 0x0D,
    0x0A, 0x61, 0x3D, 0x74, 0x73, 0x2D, 0x72, 0x65, 0x66, 0x63, 0x6C, 0x6B,
    0x3A, 0x70, 0x74, 0x70, 0x3D, 0x49, 0x45, 0x45, 0x45, 0x31, 0x35, 0x38,
    0x38, 0x2D, 0x32, 0x30, 0x30, 0x38, 0x3A, 0x30, 0x30, 0x2D, 0x31, 0x44,
    0x2D, 0x43, 0x31, 0x2D, 0x46, 0x46, 0x2D, 0x46, 0x45, 0x2D, 0x31, 0x32,
    0x2D, 0x33, 0x34, 0x2D, 0x35, 0x36, 0x3A, 0x30, 0x0D, 0x0A, 0x61, 0x3D,
    0x6D, 0x65, 0x64, 0x69, 0x61, 0x63, 0x6C, 0x6B, 0x3A, 0x64, 0x69, 0x72,
    0x65, 0x63, 0x74, 0x3D, 0x30, 0x0D, 0x0A, 0x61, 0x3D, 0x73, 0x65, 0x6E,
    0x64, 0x6F, 0x6E, 0x6C, 0x79, 0x0D, 0x0A
};
static const uint8_t GOLDEN_SAP_96K[] = {
    0x20, 0x00, 0x7E, 0xA6, 0xC0, 0xA8, 0x01, 0x0B, 0x61, 0x70, 0x70, 0x6C,
    0x69, 0x63, 0x61, 0x74, 0x69, 0x6F, 0x6E, 0x2F, 0x73, 0x64, 0x70, 0x00,
    0x76, 0x3D, 0x30, 0x0D, 0x0A, 0x6F, 0x3D, 0x2D, 0x20, 0x31, 0x38, 0x34,
    0x34, 0x36, 0x37, 0x34, 0x34, 0x30, 0x37, 0x33, 0x37, 0x30, 0x39, 0x35,
    0x35, 0x31, 0x36, 0x31, 0x35, 0x20, 0x32, 0x20, 0x49, 0x4E, 0x20, 0x49,
    0x50, 0x34, 0x20, 0x31, 0x39, 0x32, 0x2E, 0x31, 0x36, 0x38, 0x2E, 0x31,
    0x2E, 0x31, 0x31, 0x0D, 0x0A, 0x73, 0x3D, 0x44, 0x49, 0x59, 0x2D, 0x4D,
    0x69, 0x78, 0x65, 0x72, 0x20, 0x42, 0x20, 0x39, 0x36, 0x6B, 0x0D, 0x0A,
    0x63, 0x3D, 0x49, 0x4E, 0x20, 0x49, 0x50, 0x34, 0x20, 0x32, 0x33, 0x39,
    0x2E, 0x36, 0x39, 0x2E, 0x30, 0x2E, 0x32, 0x2F, 0x31, 0x36, 0x0D, 0x0A,
    0x74, 0x3D, 0x30, 0x20, 0x30, 0x0D, 0x0A, 0x61, 0x3D, 0x63, 0x6C, 0x6F,
    0x63, 0x6B, 0x2D, 0x64, 0x6F, 0x6D, 0x61, 0x69, 0x6E, 0x3A, 0x50, 0x54,
    0x50, 0x76, 0x32, 0x20, 0x34, 0x0D, 0x0A, 0x6D, 0x3D, 0x61, 0x75, 0x64,
    0x69, 0x6F, 0x20, 0x35, 0x30, 0x30, 0x36, 0x20, 0x52, 0x54, 0x50, 0x2F,
    0x41, 0x56, 0x50, 0x20, 0x39, 0x37, 0x0D, 0x0A, 0x61, 0x3D, 0x72, 0x74,
    0x70, 0x6D, 0x61, 0x70, 0x3A, 0x39, 0x37, 0x20, 0x4C, 0x32, 0x34, 0x2F,
    0x39, 0x36, 0x30, 0x30, 0x30, 0x2F, 0x34, 0x0D, 0x0A, 0x61, 0x3D, 0x70,
    0x74, 0x69, 0x6D, 0x65, 0x3A, 0x30, 0x2E, 0x35, 0x0D, 0x0A, 0x61, 0x3D,
    0x74, 0x73, 0x2D, 0x72, 0x65, 0x66, 0x63, 0x6C, 0x6B, 0x3A, 0x70, 0x74,
    0x70, 0x3D, 0x49, 0x45, 0x45, 0x45, 0x31, 0x35, 0x38, 0x38, 0x2D, 0x32,
    0x30, 0x30, 0x38, 0x3A, 0x30, 0x30, 0x2D, 0x31, 0x44, 0x2D, 0x43, 0x31,
    0x2D, 0x46, 0x46, 0x2D, 0x46, 0x45, 0x2D, 0x41, 0x42, 0x2D, 0x43, 0x44,
    0x2D, 0x45, 0x46, 0x3A, 0x34, 0x0D, 0x0A, 0x61, 0x3D, 0x6D, 0x65, 0x64,
    0x69, 0x61, 0x63, 0x6C, 0x6B, 0x3A, 0x64, 0x69, 0x72, 0x65, 0x63, 0x74,
    0x3D, 0x39, 0x36, 0x30, 0x30, 0x30, 0x0D, 0x0A, 0x61, 0x3D, 0x72, 0x65,
    0x63, 0x76, 0x6F, 0x6E, 0x6C, 0x79, 0x0D, 0x0A
};
static const uint8_t GOLDEN_SAP_48K_DEL[] = {
    0x24, 0x00, 0xBD, 0x76, 0xC0, 0xA8, 0x01, 0x0A, 0x61, 0x70, 0x70, 0x6C,
    0x69, 0x63, 0x61, 0x74, 0x69, 0x6F, 0x6E, 0x2F, 0x73, 0x64, 0x70, 0x00,
    0x76, 0x3D, 0x30, 0x0D, 0x0A, 0x6F, 0x3D, 0x2D, 0x20, 0x31, 0x32, 0x33,
    0x34, 0x35, 0x20, 0x31, 0x20, 0x49, 0x4E, 0x20, 0x49, 0x50, 0x34, 0x20,
    0x31, 0x39, 0x32, 0x2E, 0x31, 0x36, 0x38, 0x2E, 0x31, 0x2E, 0x31, 0x30,
    0x0D, 0x0A, 0x73, 0x3D, 0x44, 0x49, 0x59, 0x2D, 0x4D, 0x69, 0x78, 0x65,
    0x72, 0x20, 0x41, 0x0D, 0x0A, 0x63, 0x3D, 0x49, 0x4E, 0x20, 0x49, 0x50,
    0x34, 0x20, 0x32, 0x33, 0x39, 0x2E, 0x36, 0x39, 0x2E, 0x30, 0x2E, 0x31,
    0x2F, 0x33, 0x32, 0x0D, 0x0A, 0x74, 0x3D, 0x30, 0x20, 0x30, 0x0D, 0x0A,
    0x61, 0x3D, 0x63, 0x6C, 0x6F, 0x63, 0x6B, 0x2D, 0x64, 0x6F, 0x6D, 0x61,
    0x69, 0x6E, 0x3A, 0x50, 0x54, 0x50, 0x76, 0x32, 0x20, 0x30, 0x0D, 0x0A,
    0x6D, 0x3D, 0x61, 0x75, 0x64, 0x69, 0x6F, 0x20, 0x35, 0x30, 0x30, 0x34,
    0x20, 0x52, 0x54, 0x50, 0x2F, 0x41, 0x56, 0x50, 0x20, 0x39, 0x36, 0x0D,
    0x0A, 0x61, 0x3D, 0x72, 0x74, 0x70, 0x6D, 0x61, 0x70, 0x3A, 0x39, 0x36,
    0x20, 0x4C, 0x32, 0x34, 0x2F, 0x34, 0x38, 0x30, 0x30, 0x30, 0x2F, 0x38,
    0x0D, 0x0A, 0x61, 0x3D, 0x70, 0x74, 0x69, 0x6D, 0x65, 0x3A, 0x31, 0x0D,
    0x0A, 0x61, 0x3D, 0x74, 0x73, 0x2D, 0x72, 0x65, 0x66, 0x63, 0x6C, 0x6B,
    0x3A, 0x70, 0x74, 0x70, 0x3D, 0x49, 0x45, 0x45, 0x45, 0x31, 0x35, 0x38,
    0x38, 0x2D, 0x32, 0x30, 0x30, 0x38, 0x3A, 0x30, 0x30, 0x2D, 0x31, 0x44,
    0x2D, 0x43, 0x31, 0x2D, 0x46, 0x46, 0x2D, 0x46, 0x45, 0x2D, 0x31, 0x32,
    0x2D, 0x33, 0x34, 0x2D, 0x35, 0x36, 0x3A, 0x30, 0x0D, 0x0A, 0x61, 0x3D,
    0x6D, 0x65, 0x64, 0x69, 0x61, 0x63, 0x6C, 0x6B, 0x3A, 0x64, 0x69, 0x72,
    0x65, 0x63, 0x74, 0x3D, 0x30, 0x0D, 0x0A, 0x61, 0x3D, 0x73, 0x65, 0x6E,
    0x64, 0x6F, 0x6E, 0x6C, 0x79, 0x0D, 0x0A
};
#define GOLDEN_HASH_48K 0xBD76u
#define GOLDEN_HASH_96K 0x7EA6u

/* Mutant builder: name, c-field, domain, port, codec, channels, ptime,
 * gm-id, ts-refclk domain. */
#define SDP_TPL                                                              \
    "v=0\r\no=- 12345 1 IN IP4 192.168.1.10\r\ns=%s\r\nc=IN IP4 %s\r\n"      \
    "t=0 0\r\na=clock-domain:PTPv2 %u\r\nm=audio %u RTP/AVP 96\r\n"          \
    "a=rtpmap:96 %s/48000/%u\r\na=ptime:%s\r\n"                              \
    "a=ts-refclk:ptp=IEEE1588-2008:%s:%u\r\n"                                \
    "a=mediaclk:direct=0\r\na=sendonly\r\n"
#define SDP_BASE_ARGS "T", "239.69.0.1/32", 0, 5004, "L24", 8, "1", \
    "00-1D-C1-FF-FE-12-34-56", 0

static void fill_48k(aes67_sdp_t *s)
{
    static const uint8_t gm[8] = { 0x00, 0x1D, 0xC1, 0xFF,
                                   0xFE, 0x12, 0x34, 0x56 };

    memset(s, 0, sizeof(*s));
    s->sess_id = 12345;
    s->sess_version = 1;
    s->origin_ip = IP4(192, 168, 1, 10);
    memcpy(s->name, "DIY-Mixer A", 12);
    s->mcast_ip = IP4(239, 69, 0, 1);
    s->ttl = 32;
    s->port = 5004;
    s->payload_type = 96;
    s->sample_rate_hz = 48000;
    s->ptime_us = 1000;
    s->channels = 8;
    s->ptp_domain = 0;
    memcpy(s->gm_id, gm, 8);
    s->mediaclk_offset = 0;
    s->direction = (uint8_t)AES67_SDP_SENDONLY;
}

static void fill_96k(aes67_sdp_t *s)
{
    static const uint8_t gm[8] = { 0x00, 0x1D, 0xC1, 0xFF,
                                   0xFE, 0xAB, 0xCD, 0xEF };

    memset(s, 0, sizeof(*s));
    s->sess_id = UINT64_MAX;
    s->sess_version = 2;
    s->origin_ip = IP4(192, 168, 1, 11);
    memcpy(s->name, "DIY-Mixer B 96k", 16);
    s->mcast_ip = IP4(239, 69, 0, 2);
    s->ttl = 16;
    s->port = 5006;
    s->payload_type = 97;
    s->sample_rate_hz = 96000;
    s->ptime_us = 500;
    s->channels = 4;
    s->ptp_domain = 4;
    memcpy(s->gm_id, gm, 8);
    s->mediaclk_offset = 96000;
    s->direction = (uint8_t)AES67_SDP_RECVONLY;
}

static void strip_line(char *buf, const char *prefix)
{
    char *p = strstr(buf, prefix);
    char *e;

    CHECK(p != NULL);
    e = strchr(p, '\n');
    CHECK(e != NULL);
    memmove(p, e + 1, strlen(e + 1) + 1);
}

static void test_hash_oracle(void)
{
    CHECK(aes67_sap_hash("123456789", 9) == 0x29B1u);
    CHECK(aes67_sap_hash(GOLDEN_SDP_48K, strlen(GOLDEN_SDP_48K)) ==
          GOLDEN_HASH_48K);
    CHECK(aes67_sap_hash(GOLDEN_SDP_96K, strlen(GOLDEN_SDP_96K)) ==
          GOLDEN_HASH_96K);
    printf("  CRC-16/CCITT-FALSE hash oracle + golden hashes: ok\n");
}

static void test_sdp_roundtrip_48k(void)
{
    aes67_sdp_t a, b;
    char text[AES67_SDP_MAX_TEXT];
    size_t n = 0;

    fill_48k(&a);
    CHECK(aes67_sdp_encode(&a, text, sizeof(text), &n) == AES67_OK);
    CHECK(n == strlen(GOLDEN_SDP_48K));
    CHECK(memcmp(text, GOLDEN_SDP_48K, n) == 0);
    CHECK(aes67_sdp_parse(text, n, &b) == AES67_OK);
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    /* LF-only input is accepted (be liberal in what you receive). */
    {
        char lf[AES67_SDP_MAX_TEXT];
        size_t i, k = 0;
        for (i = 0; i < n; i++) {
            if (text[i] != '\r') {
                lf[k++] = text[i];
            }
        }
        CHECK(aes67_sdp_parse(lf, k, &b) == AES67_OK);
        CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    }
    printf("  SDP 48 kHz 8-ch L24 1 ms encode/parse byte-exact: ok\n");
}

static void test_sdp_roundtrip_96k(void)
{
    aes67_sdp_t a, b;
    char text[AES67_SDP_MAX_TEXT];
    size_t n = 0;

    fill_96k(&a);
    CHECK(aes67_sdp_encode(&a, text, sizeof(text), &n) == AES67_OK);
    CHECK(n == strlen(GOLDEN_SDP_96K));
    CHECK(memcmp(text, GOLDEN_SDP_96K, n) == 0);
    CHECK(aes67_sdp_parse(text, n, &b) == AES67_OK);
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    /* lowercase GM id parses to the same struct. */
    {
        char mut[AES67_SDP_MAX_TEXT + 64];
        snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
                 "L24", 8, "1", "00-1d-c1-ff-fe-12-34-56", 0);
        CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_OK);
        CHECK(b.gm_id[1] == 0x1D && b.gm_id[7] == 0x56);
    }
    printf("  SDP 96 kHz 4-ch L24 0.5 ms + u64 session id round-trip: ok\n");
}

static void test_sap_roundtrip(void)
{
    uint8_t pkt[AES67_SAP_MAX_PACKET];
    size_t n = 0;
    aes67_sap_hdr_t h;
    const char *sdp;
    size_t sdp_len = 0;

    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, GOLDEN_HASH_48K,
                           IP4(192, 168, 1, 10), GOLDEN_SDP_48K,
                           strlen(GOLDEN_SDP_48K), pkt, sizeof(pkt), &n)
          == AES67_OK);
    CHECK(n == sizeof(GOLDEN_SAP_48K));
    CHECK(memcmp(pkt, GOLDEN_SAP_48K, n) == 0);
    CHECK(aes67_sap_decode(pkt, n, &h, &sdp, &sdp_len) == AES67_OK);
    CHECK(h.msg_type == AES67_SAP_ANNOUNCE);
    CHECK(h.msg_id_hash == GOLDEN_HASH_48K);
    CHECK(h.origin_ip == IP4(192, 168, 1, 10));
    CHECK(sdp_len == strlen(GOLDEN_SDP_48K));
    CHECK(memcmp(sdp, GOLDEN_SDP_48K, sdp_len) == 0);

    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, GOLDEN_HASH_96K,
                           IP4(192, 168, 1, 11), GOLDEN_SDP_96K,
                           strlen(GOLDEN_SDP_96K), pkt, sizeof(pkt), &n)
          == AES67_OK);
    CHECK(n == sizeof(GOLDEN_SAP_96K));
    CHECK(memcmp(pkt, GOLDEN_SAP_96K, n) == 0);

    CHECK(aes67_sap_encode(AES67_SAP_DELETE, GOLDEN_HASH_48K,
                           IP4(192, 168, 1, 10), GOLDEN_SDP_48K,
                           strlen(GOLDEN_SDP_48K), pkt, sizeof(pkt), &n)
          == AES67_OK);
    CHECK(n == sizeof(GOLDEN_SAP_48K_DEL));
    CHECK(memcmp(pkt, GOLDEN_SAP_48K_DEL, n) == 0);
    CHECK(aes67_sap_decode(pkt, n, &h, &sdp, &sdp_len) == AES67_OK);
    CHECK(h.msg_type == AES67_SAP_DELETE);
    printf("  SAP announce/delete golden vectors + decode: ok\n");
}

static void test_mtu_limits(void)
{
    aes67_sdp_t s;
    char text[AES67_SDP_MAX_TEXT];
    char mut[AES67_SDP_MAX_TEXT + 64];
    size_t n = 0;

    CHECK(AES67_SDP_UDP_MAX_BYTES == 1472u);
    CHECK(AES67_SDP_L24_MAX_BYTES == 1460u);
    CHECK(AES67_SDP_CH_MTU_MAX == 10u);
    CHECK(aes67_l24_payload_bytes(48000, 1000, 8) == 1152u);
    CHECK(aes67_l24_payload_bytes(96000, 500, 4) == 576u);
    CHECK(aes67_l24_payload_bytes(48000, 1000, 10) == 1440u);
    CHECK(aes67_l24_payload_bytes(48000, 1000, 11) == 1584u);
    CHECK(aes67_mtu_check(48000, 1000, 10) == AES67_OK);
    CHECK(aes67_mtu_check(96000, 500, 10) == AES67_OK);
    CHECK(aes67_mtu_check(48000, 1000, 11) == AES67_ERR_MTU);
    CHECK(aes67_mtu_check(96000, 500, 32) == AES67_ERR_MTU);
    CHECK(aes67_mtu_check(48000, 1000, 0) == AES67_ERR_PARAM);
    CHECK(aes67_mtu_check(48000, 1000, 33) == AES67_ERR_PARAM);
    CHECK(aes67_mtu_check(96000, 1000, 4) == AES67_ERR_PARAM);
    CHECK(aes67_mtu_check(44100, 1000, 2) == AES67_ERR_PARAM);

    fill_48k(&s);
    s.channels = 11;
    CHECK(aes67_sdp_encode(&s, text, sizeof(text), &n) == AES67_ERR_MTU);
    s.channels = 32;
    CHECK(aes67_sdp_encode(&s, text, sizeof(text), &n) == AES67_ERR_MTU);

    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 11, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    {
        aes67_sdp_t b;
        CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_MTU);
    }
    printf("  exact MTU gate 1460/1472/1500 (10-ch max @48 samples): ok\n");
}

static void test_sap_malformed(void)
{
    uint8_t pkt[AES67_SAP_MAX_PACKET];
    aes67_sap_hdr_t h;
    const char *sdp;
    size_t sdp_len;

    memcpy(pkt, GOLDEN_SAP_48K, sizeof(GOLDEN_SAP_48K));
    CHECK(aes67_sap_decode(pkt, 0, &h, &sdp, &sdp_len) == AES67_ERR_BOUNDS);
    CHECK(aes67_sap_decode(pkt, 7, &h, &sdp, &sdp_len) == AES67_ERR_BOUNDS);
    CHECK(aes67_sap_decode(pkt, 8, &h, &sdp, &sdp_len) == AES67_ERR_LENGTH);
    CHECK(aes67_sap_decode(pkt, 23, &h, &sdp, &sdp_len) == AES67_ERR_LENGTH);
    CHECK(aes67_sap_decode(pkt, 24, &h, &sdp, &sdp_len) == AES67_ERR_LENGTH);
    pkt[0] = 0x40;   /* V=2 */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_VERSION);
    pkt[0] = 0x30;   /* A=1 IPv6 */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_ADDR_TYPE);
    pkt[0] = 0x28;   /* R=1 */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_FLAGS);
    pkt[0] = 0x22;   /* E=1 */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_ENCRYPTED);
    pkt[0] = 0x21;   /* C=1 zlib */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_COMPRESSED);
    pkt[0] = 0x20;
    pkt[1] = 1;      /* auth_len != 0 */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_AUTH);
    pkt[1] = 0;
    pkt[8] = 'x';    /* MIME corruption */
    CHECK(aes67_sap_decode(pkt, sizeof(GOLDEN_SAP_48K), &h, &sdp, &sdp_len)
          == AES67_ERR_MIME);
    printf("  SAP truncation/version/IPv6/R/E/C(zlib)/auth/MIME gates: ok\n");
}

static void test_sdp_malformed(void)
{
    char mut[AES67_SDP_MAX_TEXT + 128];
    aes67_sdp_t b;

    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_OK);

    /* missing required attributes */
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    strip_line(mut, "a=ts-refclk:");
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_MISSING);
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    strip_line(mut, "a=mediaclk:");
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_MISSING);
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    strip_line(mut, "a=clock-domain:");
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_MISSING);

    /* version / framing */
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    mut[2] = '1';    /* v=1 */
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_VERSION);
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    strip_line(mut, "v=0");
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    CHECK(aes67_sdp_parse(mut, 0, &b) == AES67_ERR_LENGTH);

    /* malformed IPv4 / TTL / multicast range */
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.999/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.01/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "192.168.1.5/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/0", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);

    /* port / channel / codec / ptime / domain */
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 0,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 70000,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 0, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 33, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L16", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 8, "2", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 8, "0.5", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 1);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_PARAM);
    snprintf(mut, sizeof(mut), SDP_TPL, "T", "239.69.0.1/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);

    /* duplicate line / control char / mid-line truncation */
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    strcat(mut, "m=audio 5006 RTP/AVP 96\r\n");
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    snprintf(mut, sizeof(mut), SDP_TPL, "Bad\tName", "239.69.0.1/32", 0, 5004,
             "L24", 8, "1", "00-1D-C1-FF-FE-12-34-56", 0);
    CHECK(aes67_sdp_parse(mut, strlen(mut), &b) == AES67_ERR_FORMAT);
    snprintf(mut, sizeof(mut), SDP_TPL, SDP_BASE_ARGS);
    {
        char *p = strstr(mut, "c=");
        CHECK(p != NULL);
        CHECK(aes67_sdp_parse(mut, (size_t)(p - mut) + 12, &b)
              == AES67_ERR_FORMAT);   /* cut inside the IPv4 address */
    }
    printf("  SDP missing/malformed/version/range/duplicate/truncation: ok\n");
}

static void test_bounds_null(void)
{
    aes67_sdp_t s;
    char text[AES67_SDP_MAX_TEXT];
    uint8_t pkt[AES67_SAP_MAX_PACKET];
    size_t n = 0;
    aes67_sap_hdr_t h;

    fill_48k(&s);
    CHECK(aes67_sdp_encode(&s, text, strlen(GOLDEN_SDP_48K) - 1, &n)
          == AES67_ERR_BOUNDS);
    CHECK(aes67_sdp_encode(&s, text, strlen(GOLDEN_SDP_48K), &n) == AES67_OK);
    CHECK(aes67_sdp_encode(NULL, text, sizeof(text), &n) == AES67_ERR_NULL);
    CHECK(aes67_sdp_encode(&s, NULL, sizeof(text), &n) == AES67_ERR_NULL);
    CHECK(aes67_sdp_encode(&s, text, sizeof(text), NULL) == AES67_ERR_NULL);
    CHECK(aes67_sdp_parse(NULL, 10, &s) == AES67_ERR_NULL);
    CHECK(aes67_sdp_parse("v=0\r\n", 5, NULL) == AES67_ERR_NULL);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, 1, 0, GOLDEN_SDP_48K,
                           strlen(GOLDEN_SDP_48K), pkt,
                           sizeof(GOLDEN_SAP_48K) - 1, &n) == AES67_ERR_BOUNDS);
    CHECK(aes67_sap_encode(2, 1, 0, GOLDEN_SDP_48K, 10, pkt, sizeof(pkt), &n)
          == AES67_ERR_PARAM);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, 1, 0, GOLDEN_SDP_48K, 0, pkt,
                           sizeof(pkt), &n) == AES67_ERR_LENGTH);
    CHECK(aes67_sap_decode(NULL, 10, &h, NULL, NULL) == AES67_ERR_NULL);
    CHECK(aes67_sap_decode(pkt, 10, NULL, NULL, NULL) == AES67_ERR_NULL);
    aes67_dir_init(NULL, 0);
    CHECK(aes67_dir_tick(NULL, 0) == 0);
    CHECK(aes67_dir_count(NULL) == 0);
    CHECK(aes67_dir_find(NULL, 0, 0) == NULL);
    printf("  bounds / NULL argument gates: ok\n");
}

static void test_directory(void)
{
    aes67_dir_t dir;
    aes67_dir_evt_t evt;
    aes67_sdp_t a, b;
    char ta[AES67_SDP_MAX_TEXT], tb[AES67_SDP_MAX_TEXT];
    uint8_t pa[AES67_SAP_MAX_PACKET], pb[AES67_SAP_MAX_PACKET];
    uint8_t da[AES67_SAP_MAX_PACKET];
    size_t na = 0, nb = 0, nd = 0, la = 0, lb = 0;
    uint16_t ha, hb;
    int i;

    fill_48k(&a);
    fill_96k(&b);
    CHECK(aes67_sdp_encode(&a, ta, sizeof(ta), &la) == AES67_OK);
    CHECK(aes67_sdp_encode(&b, tb, sizeof(tb), &lb) == AES67_OK);
    ha = aes67_sap_hash(ta, la);
    hb = aes67_sap_hash(tb, lb);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, ha, a.origin_ip, ta, la, pa,
                           sizeof(pa), &na) == AES67_OK);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, hb, b.origin_ip, tb, lb, pb,
                           sizeof(pb), &nb) == AES67_OK);
    CHECK(aes67_sap_encode(AES67_SAP_DELETE, ha, a.origin_ip, ta, la, da,
                           sizeof(da), &nd) == AES67_OK);

    aes67_dir_init(&dir, 2000);
    CHECK(dir.timeout_ms == 2000u);
    CHECK(aes67_dir_rx(&dir, pa, na, 0, &evt) == AES67_OK);
    CHECK(evt.type == AES67_DIR_EVT_ADDED && evt.slot >= 0);
    CHECK(aes67_dir_count(&dir) == 1);
    CHECK(aes67_dir_rx(&dir, pa, na, 1000, &evt) == AES67_OK);
    CHECK(evt.type == AES67_DIR_EVT_REFRESHED);
    CHECK(aes67_dir_count(&dir) == 1);
    CHECK(dir.stream[evt.slot].last_seen_ms == 1000u);
    CHECK(aes67_dir_find(&dir, a.origin_ip, ha) != NULL);
    CHECK(aes67_dir_find(&dir, a.origin_ip, ha)->sdp.channels == 8u);
    CHECK(aes67_dir_rx(&dir, pb, nb, 1500, &evt) == AES67_OK);
    CHECK(evt.type == AES67_DIR_EVT_ADDED);
    CHECK(aes67_dir_count(&dir) == 2);
    CHECK(aes67_dir_rx(&dir, da, nd, 1600, &evt) == AES67_OK);
    CHECK(evt.type == AES67_DIR_EVT_DELETED);
    CHECK(aes67_dir_count(&dir) == 1);
    CHECK(aes67_dir_rx(&dir, da, nd, 1700, &evt) == AES67_ST_NOT_FOUND);
    CHECK(evt.type == AES67_DIR_EVT_NONE);
    CHECK(aes67_dir_tick(&dir, 3000) == 0);   /* B refreshed at 1500 */
    CHECK(aes67_dir_tick(&dir, 3501) == 1);   /* 2001 ms > 2000 ms */
    CHECK(aes67_dir_count(&dir) == 0);
    CHECK(dir.stat_added == 2 && dir.stat_refreshed == 1 &&
          dir.stat_deleted == 1 && dir.stat_expired == 1);

    /* delete payload may be just the o= line (RFC 2974 identity match) */
    aes67_dir_init(&dir, 2000);
    CHECK(aes67_dir_rx(&dir, pa, na, 0, &evt) == AES67_OK);
    {
        static const char oline[] = "o=- 12345 1 IN IP4 192.168.1.10\r\n";
        uint8_t d2[AES67_SAP_MAX_PACKET];
        size_t n2 = 0;
        CHECK(aes67_sap_encode(AES67_SAP_DELETE, ha, a.origin_ip, oline,
                               strlen(oline), d2, sizeof(d2), &n2)
              == AES67_OK);
        CHECK(aes67_dir_rx(&dir, d2, n2, 10, &evt) == AES67_OK);
        CHECK(evt.type == AES67_DIR_EVT_DELETED);
    }

    /* refresh prevents eviction; expiry strictly after timeout */
    aes67_dir_init(&dir, 2000);
    CHECK(aes67_dir_rx(&dir, pa, na, 0, NULL) == AES67_OK);
    CHECK(aes67_dir_rx(&dir, pa, na, 1500, NULL) == AES67_OK);
    CHECK(aes67_dir_tick(&dir, 3000) == 0);
    CHECK(aes67_dir_tick(&dir, 3501) == 1);

    /* capacity: 8 slots, 9th announce rejected */
    aes67_dir_init(&dir, 2000);
    for (i = 0; i < (int)AES67_MAX_STREAMS; i++) {
        CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, (uint16_t)(ha + i),
                               a.origin_ip, ta, la, pa, sizeof(pa), &na)
              == AES67_OK);
        CHECK(aes67_dir_rx(&dir, pa, na, 0, &evt) == AES67_OK);
        CHECK(evt.type == AES67_DIR_EVT_ADDED);
    }
    CHECK(aes67_dir_count(&dir) == (int)AES67_MAX_STREAMS);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, (uint16_t)(ha + 100),
                           a.origin_ip, ta, la, pa, sizeof(pa), &na)
          == AES67_OK);
    CHECK(aes67_dir_rx(&dir, pa, na, 0, &evt) == AES67_ERR_NO_SPACE);
    CHECK(dir.stat_full == 1);

    /* corrupt SDP inside a well-formed SAP: rejected, table untouched */
    aes67_dir_init(&dir, 2000);
    memcpy(pa, GOLDEN_SAP_48K, sizeof(GOLDEN_SAP_48K));
    pa[30] = 'x';   /* corrupt "v=0" */
    CHECK(aes67_dir_rx(&dir, pa, sizeof(GOLDEN_SAP_48K), 0, &evt) != AES67_OK);
    CHECK(aes67_dir_count(&dir) == 0);
    CHECK(dir.stat_rejected == 1);
    printf("  directory add/refresh/delete/o=-only/full/reject/expire: ok\n");
}

static void test_dir_wrap(void)
{
    aes67_dir_t dir;
    aes67_sdp_t a;
    char ta[AES67_SDP_MAX_TEXT];
    uint8_t pa[AES67_SAP_MAX_PACKET];
    size_t la = 0, na = 0;
    uint16_t ha;

    fill_48k(&a);
    CHECK(aes67_sdp_encode(&a, ta, sizeof(ta), &la) == AES67_OK);
    ha = aes67_sap_hash(ta, la);
    CHECK(aes67_sap_encode(AES67_SAP_ANNOUNCE, ha, a.origin_ip, ta, la, pa,
                           sizeof(pa), &na) == AES67_OK);

    aes67_dir_init(&dir, 2000);
    CHECK(aes67_dir_rx(&dir, pa, na, 0xFFFFF000u, NULL) == AES67_OK);
    CHECK(aes67_dir_tick(&dir, 0xFFFFF800u) == 1);   /* +2048 ms across wrap */

    aes67_dir_init(&dir, 2000);
    CHECK(aes67_dir_rx(&dir, pa, na, 0xFFFFFF00u, NULL) == AES67_OK);
    CHECK(aes67_dir_tick(&dir, 0x00000100u) == 0);   /* +512 ms across wrap */
    CHECK(aes67_dir_tick(&dir, 0x00000800u) == 1);   /* +2304 ms */
    printf("  u32 ms timestamp wraparound expiry: ok\n");
}

/* ------------------------------------------------------------------ */
/* Python interop modes (tools/test_aes67_sdp_sap_c_interop.py)        */
/* ------------------------------------------------------------------ */
typedef struct {
    const char *name;
    uint8_t     msg_type;
    uint64_t    sess_id;
    uint64_t    sess_version;
    uint32_t    origin_ip;
    const char *sdp_name;
    uint32_t    mcast_ip;
    uint8_t     ttl;
    uint16_t    port;
    uint8_t     payload_type;
    uint32_t    sample_rate_hz;
    uint16_t    ptime_us;
    uint8_t     channels;
    uint8_t     ptp_domain;
    const char *gm_id;          /* "XX-XX-XX-XX-XX-XX-XX-XX" */
    uint32_t    mediaclk_offset;
    uint8_t     direction;
} sap_vec_t;

/* Shared with VECTORS in tools/test_aes67_sdp_sap_c_interop.py. The delete
 * entry repeats the 48k announce SDP, so its CRC-16/CCITT-FALSE hash is the
 * announce hash (RFC 2974: deletes MUST reuse it). */
static const sap_vec_t SAP_VEC[] = {
    { "sap_announce_48k", AES67_SAP_ANNOUNCE, 12345, 1,
      IP4(192, 168, 1, 10), "DIY-Mixer A", IP4(239, 69, 0, 1), 32,
      5004, 96, 48000, 1000, 8, 0, "00-1D-C1-FF-FE-12-34-56", 0,
      (uint8_t)AES67_SDP_SENDONLY },
    { "sap_announce_96k", AES67_SAP_ANNOUNCE, UINT64_MAX, 2,
      IP4(192, 168, 1, 11), "DIY-Mixer B 96k", IP4(239, 69, 0, 2), 16,
      5006, 97, 96000, 500, 4, 4, "00-1D-C1-FF-FE-AB-CD-EF", 96000,
      (uint8_t)AES67_SDP_RECVONLY },
    { "sap_announce_10ch", AES67_SAP_ANNOUNCE, 777, 3,
      IP4(192, 168, 1, 12), "DIY-Mixer 10ch", IP4(239, 69, 0, 3), 32,
      5008, 98, 48000, 1000, 10, 0, "00-1D-C1-FF-FE-12-34-56", 0,
      (uint8_t)AES67_SDP_SENDONLY },
    { "sap_announce_10ch_96k", AES67_SAP_ANNOUNCE, 778, 1,
      IP4(192, 168, 1, 15), "DIY-Mixer 10ch 96k", IP4(239, 69, 0, 6), 32,
      5014, 101, 96000, 500, 10, 4, "00-1D-C1-FF-FE-AB-CD-EF", 48000,
      (uint8_t)AES67_SDP_SENDONLY },
    { "sap_announce_1ch", AES67_SAP_ANNOUNCE, 42, 7,
      IP4(192, 168, 1, 13), "DIY-Mixer 1ch", IP4(239, 69, 0, 4), 16,
      5010, 99, 96000, 500, 1, 4, "00-1D-C1-FF-FE-AB-CD-EF", 96000,
      (uint8_t)AES67_SDP_RECVONLY },
    { "sap_announce_sendrecv", AES67_SAP_ANNOUNCE, 99, 1,
      IP4(192, 168, 1, 14), "DIY-Mixer SR", IP4(239, 69, 0, 5), 8,
      5012, 100, 48000, 1000, 2, 127, "00-1D-C1-FF-FE-12-34-56",
      0xFFFFFFFFu, (uint8_t)AES67_SDP_SENDRECV },
    { "sap_delete_48k", AES67_SAP_DELETE, 12345, 1,
      IP4(192, 168, 1, 10), "DIY-Mixer A", IP4(239, 69, 0, 1), 32,
      5004, 96, 48000, 1000, 8, 0, "00-1D-C1-FF-FE-12-34-56", 0,
      (uint8_t)AES67_SDP_SENDONLY }
};
#define SAP_VEC_N ((int)(sizeof(SAP_VEC) / sizeof(SAP_VEC[0])))

static const char *status_suffix(aes67_status_t st)
{
    switch (st) {
    case AES67_OK:             return "OK";
    case AES67_ERR_NULL:       return "NULL";
    case AES67_ERR_BOUNDS:     return "BOUNDS";
    case AES67_ERR_VERSION:    return "VERSION";
    case AES67_ERR_ADDR_TYPE:  return "ADDR_TYPE";
    case AES67_ERR_FLAGS:      return "FLAGS";
    case AES67_ERR_ENCRYPTED:  return "ENCRYPTED";
    case AES67_ERR_COMPRESSED: return "COMPRESSED";
    case AES67_ERR_AUTH:       return "AUTH";
    case AES67_ERR_MIME:       return "MIME";
    case AES67_ERR_LENGTH:     return "LENGTH";
    case AES67_ERR_FORMAT:     return "FORMAT";
    case AES67_ERR_MISSING:    return "MISSING";
    case AES67_ERR_PARAM:      return "PARAM";
    case AES67_ERR_MTU:        return "MTU";
    case AES67_ERR_NO_SPACE:   return "NO_SPACE";
    case AES67_ST_NOT_FOUND:   return "NOT_FOUND";
    default:                   return "UNKNOWN";
    }
}

static int hex_nib(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static void print_hex(const uint8_t *p, size_t n)
{
    size_t i;

    for (i = 0; i < n; i++) {
        printf("%02x", p[i]);
    }
}

static void fill_vec(aes67_sdp_t *s, const sap_vec_t *v)
{
    int k;

    memset(s, 0, sizeof(*s));
    s->sess_id = v->sess_id;
    s->sess_version = v->sess_version;
    s->origin_ip = v->origin_ip;
    snprintf(s->name, sizeof(s->name), "%s", v->sdp_name);
    s->mcast_ip = v->mcast_ip;
    s->ttl = v->ttl;
    s->port = v->port;
    s->payload_type = v->payload_type;
    s->sample_rate_hz = v->sample_rate_hz;
    s->ptime_us = v->ptime_us;
    s->channels = v->channels;
    s->ptp_domain = v->ptp_domain;
    for (k = 0; k < 8; k++) {
        int hi = hex_nib(v->gm_id[3 * k]);
        int lo = hex_nib(v->gm_id[3 * k + 1]);
        if (hi < 0 || lo < 0) {
            fprintf(stderr, "bad gm_id in vector %s\n", v->name);
            exit(2);
        }
        s->gm_id[k] = (uint8_t)((hi << 4) | lo);
    }
    s->mediaclk_offset = v->mediaclk_offset;
    s->direction = v->direction;
}

static int emit_vectors(void)
{
    aes67_sdp_t s;
    char text[AES67_SDP_MAX_TEXT];
    uint8_t pkt[AES67_SAP_MAX_PACKET];
    size_t len = 0, n = 0;
    int v;

    for (v = 0; v < SAP_VEC_N; v++) {
        const sap_vec_t *e = &SAP_VEC[v];
        uint16_t hash;

        fill_vec(&s, e);
        if (aes67_sdp_encode(&s, text, sizeof(text), &len) != AES67_OK) {
            fprintf(stderr, "emit sdp encode failed: %s\n", e->name);
            return 2;
        }
        hash = aes67_sap_hash(text, len);
        if (aes67_sap_encode(e->msg_type, hash, e->origin_ip, text, len,
                             pkt, sizeof(pkt), &n) != AES67_OK) {
            fprintf(stderr, "emit sap encode failed: %s\n", e->name);
            return 2;
        }
        printf("%s ", e->name);
        print_hex(pkt, n);
        printf("\n");
    }
    return 0;
}

static void print_ip4(uint32_t ip)
{
    printf("%u.%u.%u.%u", (unsigned)(ip >> 24), (unsigned)((ip >> 16) & 0xFFu),
           (unsigned)((ip >> 8) & 0xFFu), (unsigned)(ip & 0xFFu));
}

static int decode_mode(void)
{
    char line[4200];
    uint8_t pkt[2048];
    char re[AES67_SDP_MAX_TEXT];
    aes67_sap_hdr_t h;
    aes67_sdp_t s;
    const char *sdp;
    size_t sdp_len, n, rn, k;
    aes67_status_t st;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        char *p = line;

        n = 0;
        while (p[0] != '\0' && p[0] != '\n' && p[0] != '\r') {
            int hi = hex_nib(p[0]);
            int lo = hex_nib(p[1]);
            if (hi < 0 || lo < 0 || n >= sizeof(pkt)) {
                fprintf(stderr, "bad hex input\n");
                return 2;
            }
            pkt[n++] = (uint8_t)((hi << 4) | lo);
            p += 2;
        }
        st = aes67_sap_decode(pkt, n, &h, &sdp, &sdp_len);
        if (st != AES67_OK) {
            printf("ERR %s\n", status_suffix(st));
            continue;
        }
        if (h.msg_type == (uint8_t)AES67_SAP_DELETE) {
            /* RFC 2974 identity only: the payload is never SDP-parsed. */
            printf("OK_DEL %u ", (unsigned)h.msg_id_hash);
            print_ip4(h.origin_ip);
            printf("\n");
            continue;
        }
        st = aes67_sdp_parse(sdp, sdp_len, &s);
        if (st != AES67_OK) {
            printf("ERR %s\n", status_suffix(st));
            continue;
        }
        printf("OK_ANN %u ", (unsigned)h.msg_id_hash);
        print_ip4(h.origin_ip);
        printf(" %llu %llu ", (unsigned long long)s.sess_id,
               (unsigned long long)s.sess_version);
        print_ip4(s.origin_ip);
        printf(" ");
        print_ip4(s.mcast_ip);
        printf(" %u %u %u %lu %u %u %u ", (unsigned)s.ttl, (unsigned)s.port,
               (unsigned)s.payload_type, (unsigned long)s.sample_rate_hz,
               (unsigned)s.ptime_us, (unsigned)s.channels,
               (unsigned)s.ptp_domain);
        for (k = 0; k < 8; k++) {
            printf("%02X%s", (unsigned)s.gm_id[k], (k < 7) ? "-" : "");
        }
        printf(" %lu %s ", (unsigned long)s.mediaclk_offset,
               (s.direction == (uint8_t)AES67_SDP_SENDONLY) ? "sendonly" :
               (s.direction == (uint8_t)AES67_SDP_RECVONLY) ? "recvonly" :
               "sendrecv");
        print_hex((const uint8_t *)s.name, strlen(s.name));
        rn = 0;
        st = aes67_sdp_encode(&s, re, sizeof(re), &rn);
        if (st != AES67_OK) {
            printf(" ERR_%s\n", status_suffix(st));
            continue;
        }
        printf(" ");
        print_hex((const uint8_t *)re, rn);
        printf("\n");
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--emit-sap-hex") == 0) {
        return emit_vectors();
    }
    if (argc == 2 && strcmp(argv[1], "--decode-sap-hex") == 0) {
        return decode_mode();
    }
    if (argc != 1) {
        fprintf(stderr, "usage: %s [--emit-sap-hex | --decode-sap-hex]\n",
                argv[0]);
        return 2;
    }
    printf("TEST_AES67_SDP_SAP: host unit tests (M1)\n");
    test_hash_oracle();
    test_sdp_roundtrip_48k();
    test_sdp_roundtrip_96k();
    test_sap_roundtrip();
    test_mtu_limits();
    test_sap_malformed();
    test_sdp_malformed();
    test_bounds_null();
    test_directory();
    test_dir_wrap();
    printf("TEST_AES67_SDP_SAP: PASS\n");
    return 0;
}
