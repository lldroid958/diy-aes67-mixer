/*
 * test_aes67_rtp_l24.c - host unit tests for the AES67 RTP/L24 core (M1)
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/aes67_rtp_l24.c firmware/ch32h417/test_aes67_rtp_l24.c \
 *     -o build/test_aes67_rtp_l24
 *
 * Prints "AES67_RTP_L24_TEST: PASS" only if every assertion passes.
 * Golden wire vectors are shared byte-for-byte with tools/aes67_rtp_codec.py
 * (--self-test); tools/test_aes67_rtp_c_interop.py additionally drives this
 * binary in two cross-check modes:
 *   --emit-rtp-hex    : print named C-encoded vectors as "name hex" lines
 *                       (also usable as cocotb/Icarus packet stimulus)
 *   --decode-rtp-hex  : read "channels hex" lines on stdin, print decoded
 *                       fields + samples + re-encoded hex, or "ERR <code>"
 */
#include "aes67_rtp_l24.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("AES67_RTP_L24_TEST: FAIL %s:%d: %s\n", __FILE__,         \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

/* Golden vector (byte-exact mirror in tools/aes67_rtp_codec.py self_test):
 * rtp_encode(0x1234, 0x0001E240, 0xDEADBEEF, [1,-2,8388607,-8388607], 2) */
static const uint8_t GOLDEN_RTP_2CH[] = {
    0x80, 0x60, 0x12, 0x34, 0x00, 0x01, 0xE2, 0x40,
    0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0x01, 0xFF,
    0xFF, 0xFE, 0x7F, 0xFF, 0xFF, 0x80, 0x00, 0x01
};
/* l24_pack([1,-2,8388607,-8388607,-8388608,8388608]) (PR #36 clamp) */
static const uint8_t GOLDEN_L24_CLAMP[] = {
    0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFE, 0x7F, 0xFF, 0xFF,
    0x80, 0x00, 0x01, 0x80, 0x00, 0x01, 0x7F, 0xFF, 0xFF
};

static void fill_ramp(int32_t *s, size_t n)
{
    size_t i;

    for (i = 0; i < n; i++) {
        s[i] = (int32_t)((i * 37u) % 2001u) - 1000;
    }
}

/* Packet-identifiable content: value = k*100000 + i - 500 (fits L24). */
static void fill_ident(int32_t *s, size_t n, int32_t k)
{
    size_t i;

    for (i = 0; i < n; i++) {
        s[i] = k * 100000 + (int32_t)i - 500;
    }
}

static void check_ident(const int32_t *s, size_t n, int32_t k)
{
    size_t i;

    for (i = 0; i < n; i++) {
        CHECK(s[i] == k * 100000 + (int32_t)i - 500);
    }
}

static size_t mk_pkt(uint8_t *out, size_t cap, uint16_t seq, uint32_t ts,
                     uint32_t ssrc, uint8_t ch, uint8_t pt, uint8_t marker,
                     const int32_t *samples, size_t n)
{
    size_t len = 0;

    CHECK(aes67_rtp_l24_encode(seq, ts, ssrc, ch, pt, marker, samples, n,
                               out, cap, &len) == AES67_RTP_OK);
    return len;
}

static void jb_cfg_8ch(aes67_rtp_jb_cfg_t *c, uint16_t depth)
{
    c->channels = 8;
    c->payload_type = 96;
    c->ptime_samples = 48;
    c->depth_pkts = depth;
}

/* ------------------------------------------------------------------ */
/* Codec tests                                                         */
/* ------------------------------------------------------------------ */
static void test_l24_clamp_golden(void)
{
    static const int32_t g4[4] = { 1, -2, 8388607, -8388607 };
    static const int32_t c6[6] = { 1, -2, 8388607, -8388607, -8388608, 8388608 };
    /* Foreign wire 0x800000 must decode to the full-range -8388608. */
    static const uint8_t raw[24] = {
        0x80, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x7F,
        0xFF, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF
    };
    uint8_t pkt[64];
    int32_t out[8];
    aes67_rtp_hdr_t h;
    size_t n = 0, nout = 0;

    CHECK(aes67_rtp_l24_clamp(-8388608) == -8388607);
    CHECK(aes67_rtp_l24_clamp(8388608) == 8388607);
    CHECK(aes67_rtp_l24_clamp(-8388607) == -8388607);
    CHECK(aes67_rtp_l24_clamp(8388607) == 8388607);
    CHECK(aes67_rtp_l24_clamp(0) == 0);
    CHECK(aes67_rtp_l24_clamp(-9000000) == -8388607);
    CHECK(aes67_rtp_l24_clamp(9000000) == 8388607);

    n = mk_pkt(pkt, sizeof(pkt), 0x1234, 0x0001E240u, 0xDEADBEEFu, 2, 96, 0,
               g4, 4);
    CHECK(n == sizeof(GOLDEN_RTP_2CH));
    CHECK(memcmp(pkt, GOLDEN_RTP_2CH, n) == 0);
    CHECK(aes67_rtp_l24_decode(pkt, n, 2, &h, out, 8, &nout) == AES67_RTP_OK);
    CHECK(nout == 4 && memcmp(out, g4, sizeof(g4)) == 0);
    CHECK(h.seq == 0x1234 && h.timestamp == 0x0001E240u &&
          h.ssrc == 0xDEADBEEFu && h.payload_type == 96 && h.marker == 0);

    n = mk_pkt(pkt, sizeof(pkt), 0, 0, 0, 2, 96, 0, c6, 6);
    CHECK(n == 12u + sizeof(GOLDEN_L24_CLAMP));
    CHECK(memcmp(pkt + 12, GOLDEN_L24_CLAMP, sizeof(GOLDEN_L24_CLAMP)) == 0);

    CHECK(aes67_rtp_l24_decode(raw, sizeof(raw), 2, &h, out, 8, &nout)
          == AES67_RTP_OK);
    CHECK(nout == 4);
    CHECK(out[0] == -8388608 && out[1] == 8388607 && out[2] == 0 &&
          out[3] == -1);
    printf("  L24 symmetric clamp + golden RTP/L24 vectors: ok\n");
}

static void test_roundtrip_8ch_48(void)
{
    int32_t tx[384], rx[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    aes67_rtp_hdr_t h;
    size_t n = 0, nout = 0, i;

    fill_ramp(tx, 384);
    n = mk_pkt(pkt, sizeof(pkt), 0x1234, 0x0001E240u, 0xDEADBEEFu, 8, 96, 0,
               tx, 384);
    CHECK(n == 1164u);   /* 12 + 48*8*3 */
    CHECK(pkt[0] == 0x80 && pkt[1] == 0x60);
    CHECK(pkt[2] == 0x12 && pkt[3] == 0x34);
    CHECK(pkt[4] == 0x00 && pkt[5] == 0x01 && pkt[6] == 0xE2 && pkt[7] == 0x40);
    CHECK(pkt[8] == 0xDE && pkt[9] == 0xAD && pkt[10] == 0xBE && pkt[11] == 0xEF);
    CHECK(pkt[12] == 0xFF && pkt[13] == 0xFC && pkt[14] == 0x18); /* -1000 */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, rx, 384, &nout) == AES67_RTP_OK);
    CHECK(nout == 384 && memcmp(rx, tx, sizeof(tx)) == 0);
    CHECK(h.seq == 0x1234 && h.timestamp == 0x0001E240u && h.ssrc == 0xDEADBEEFu);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 48, 96, &h, rx) == AES67_RTP_OK);
    CHECK(memcmp(rx, tx, sizeof(tx)) == 0);

    /* Extremes incl. 0 / +8388607 / -8388608 (clamped on pack). */
    for (i = 0; i < 384; i++) {
        static const int32_t pat[8] = { 0, 8388607, -8388607, -8388608,
                                        8388608, -8388609, 1, -2 };
        tx[i] = pat[i % 8u];
    }
    n = mk_pkt(pkt, sizeof(pkt), 1, 48, 2, 8, 96, 0, tx, 384);
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, rx, 384, &nout) == AES67_RTP_OK);
    for (i = 0; i < 384; i++) {
        CHECK(rx[i] == aes67_rtp_l24_clamp(tx[i]));
    }
    CHECK(pkt[12 + 3 * 3] == 0x80 && pkt[12 + 3 * 3 + 1] == 0x00 &&
          pkt[12 + 3 * 3 + 2] == 0x01);   /* -8388608 -> 0x800001 */

    /* Zero-filled silence packs to all-zero L24 bytes. */
    memset(tx, 0, sizeof(tx));
    n = mk_pkt(pkt, sizeof(pkt), 2, 96, 2, 8, 96, 0, tx, 384);
    for (i = 12; i < n; i++) {
        CHECK(pkt[i] == 0x00);
    }
    printf("  8-ch 48-sample 1164-byte round-trip + extremes + silence: ok\n");
}

static void test_12spp(void)
{
    aes67_rtp_tx_t tx;
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    aes67_rtp_hdr_t h;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    size_t n = 0, nout = 0;
    int32_t k;

    CHECK(aes67_rtp_tx_init(&tx, 0xA5A5A5A5u, 0x1000, 0x00030000u, 8, 96, 12)
          == AES67_RTP_OK);
    fill_ramp(s, 96);
    CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, sizeof(pkt), &n) == AES67_RTP_OK);
    CHECK(n == 300u);   /* 12 + 12*8*3 */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 384, &nout) == AES67_RTP_OK);
    CHECK(nout == 96 && memcmp(out, s, 96 * sizeof(int32_t)) == 0);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 12, 96, &h, out) == AES67_RTP_OK);

    cfg.channels = 8; cfg.payload_type = 96; cfg.ptime_samples = 12;
    cfg.depth_pkts = 4;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    CHECK(aes67_rtp_tx_init(&tx, 0xA5A5A5A5u, 0x1000, 0x00030000u, 8, 96, 12)
          == AES67_RTP_OK);
    for (k = 0; k < 4; k++) {
        fill_ident(s, 96, k);
        CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, sizeof(pkt), &n)
              == AES67_RTP_OK);
        CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    }
    CHECK(aes67_rtp_jb_primed(&jb) == 1);
    for (k = 0; k < 4; k++) {
        CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
        check_ident(out, 96, k);
    }
    CHECK(jb.rx_packets == 4 && jb.underruns == 0 && jb.seq_gaps == 0);

    /* 1-channel 48-sample profile. */
    CHECK(aes67_rtp_tx_init(&tx, 0x0BADC0DEu, 0xFFFE, 0xFFFFFF00u, 1, 127, 48)
          == AES67_RTP_OK);
    fill_ramp(s, 48);
    CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, sizeof(pkt), &n) == AES67_RTP_OK);
    CHECK(n == 156u);   /* 12 + 48*1*3 */
    cfg.channels = 1; cfg.payload_type = 127; cfg.ptime_samples = 48;
    cfg.depth_pkts = 2;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    fill_ident(s, 48, 1);
    CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, sizeof(pkt), &n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    {
        size_t i;
        for (i = 0; i < 48; i++) {
            CHECK(out[i] == (int32_t)((i * 37u) % 2001u) - 1000);
        }
    }
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 48, 1);
    printf("  12-sample ptime (300 B) + 1-ch/127 PT profiles: ok\n");
}

static void test_seq_ts_wrap(void)
{
    aes67_rtp_tx_t tx;
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    aes67_rtp_hdr_t h;
    int32_t s[384], out[384];
    uint8_t pkt[4][AES67_RTP_L24_PACKET_MAX];
    size_t n[4], nout = 0;
    int32_t k;
    static const uint16_t eseq[4] = { 0xFFFE, 0xFFFF, 0x0000, 0x0001 };
    static const uint32_t ets[4] = { 0xFFFFFFD0u, 0x00000000u,
                                     0x00000030u, 0x00000060u };

    CHECK(aes67_rtp_tx_init(&tx, 0x1234u, 0xFFFE, 0xFFFFFFD0u, 8, 96, 48)
          == AES67_RTP_OK);
    for (k = 0; k < 4; k++) {
        fill_ident(s, 384, k);
        CHECK(aes67_rtp_tx_packetize(&tx, s, pkt[k], sizeof(pkt[k]), &n[k])
              == AES67_RTP_OK);
        CHECK(aes67_rtp_l24_decode(pkt[k], n[k], 8, &h, out, 384, &nout)
              == AES67_RTP_OK);
        CHECK(h.seq == eseq[k] && h.timestamp == ets[k] && h.marker == 0);
    }
    CHECK(tx.seq == 0x0002 && tx.timestamp == 0x00000090u);

    jb_cfg_8ch(&cfg, 2);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_rx(&jb, pkt[0], n[0]) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_rx(&jb, pkt[1], n[1]) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_primed(&jb) == 1);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    CHECK(aes67_rtp_jb_rx(&jb, pkt[2], n[2]) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 1);
    CHECK(aes67_rtp_jb_rx(&jb, pkt[3], n[3]) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 2);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 3);
    CHECK(jb.playout_ts == 0x00000090u);
    CHECK(jb.rx_packets == 4 && jb.seq_gaps == 0 && jb.late_packets == 0 &&
          jb.duplicate_packets == 0 && jb.underruns == 0 && jb.overruns == 0 &&
          jb.rx_dropped_malformed == 0);
    CHECK(aes67_rtp_jb_level(&jb) == 0);
    printf("  seq 0xFFFF->0x0000 + timestamp 0xFFFFFFFF->0 wraparound: ok\n");
}

static void test_malformed_codec(void)
{
    int32_t s[512], out[512];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX + 8];
    aes67_rtp_hdr_t h;
    size_t n = 0, nout = 0;

    fill_ramp(s, 384);
    n = mk_pkt(pkt, sizeof(pkt), 0x1234, 0x0001E240u, 0xDEADBEEFu, 8, 96, 0,
               s, 384);

    CHECK(aes67_rtp_l24_decode(pkt, 11, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_BOUNDS);
    CHECK(aes67_rtp_l24_decode(pkt, 0, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_BOUNDS);
    pkt[0] = 0x40;
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_VERSION);
    pkt[0] = 0xC0;
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_VERSION);
    pkt[0] = 0x81;   /* CC=1 */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_PARAM);
    pkt[0] = 0xA0;   /* X=1 */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_PARAM);
    pkt[0] = 0x90;   /* P=1 */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_PARAM);
    pkt[0] = 0x80;
    CHECK(aes67_rtp_l24_decode(pkt, 12, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_LENGTH);          /* empty payload */
    pkt[n] = 0x00;
    CHECK(aes67_rtp_l24_decode(pkt, n + 1, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_LENGTH);          /* 1153 % 24 != 0 */
    CHECK(aes67_rtp_l24_decode(pkt, n - 1, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_LENGTH);          /* truncated sample */
    CHECK(aes67_rtp_l24_decode(pkt, n, 0, &h, out, 512, &nout)
          == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_decode(pkt, n, 9, &h, out, 512, &nout)
          == AES67_RTP_ERR_PARAM);           /* TDM8 profile cap */
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, out, 383, &nout)
          == AES67_RTP_ERR_BOUNDS);
    CHECK(aes67_rtp_l24_decode(NULL, n, 8, &h, out, 512, &nout)
          == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_l24_decode(pkt, n, 8, &h, NULL, 512, &nout)
          == AES67_RTP_ERR_NULL);

    /* Encode gates (Python rtp_encode parity). */
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 0, s, 0, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_LENGTH);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 0, s, 385, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_LENGTH);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 0, s, 488, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_MTU);             /* 1464 > 1460 */
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 0, s, 384, pkt, 1163, &nout)
          == AES67_RTP_ERR_BOUNDS);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 0, 96, 0, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 9, 96, 0, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 128, 0, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 2, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 96, 0, NULL, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 127, 1, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_OK && nout == 1164u);
    CHECK(aes67_rtp_l24_encode(1, 1, 1, 8, 0, 0, s, 384, pkt, sizeof(pkt), &nout)
          == AES67_RTP_OK);                  /* PT 0 legal at low level */

    /* Strict unpack gates. */
    n = mk_pkt(pkt, sizeof(pkt), 0x1234, 0x0001E240u, 0xDEADBEEFu, 8, 96, 0,
               s, 384);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 48, 96, &h, out) == AES67_RTP_OK);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 48, 97, &h, out) == AES67_RTP_ERR_PT);
    CHECK(aes67_rtp_l24_unpack(pkt, n - 1, 8, 48, 96, &h, out)
          == AES67_RTP_ERR_LENGTH);
    pkt[n] = 0;
    CHECK(aes67_rtp_l24_unpack(pkt, n + 1, 8, 48, 96, &h, out)
          == AES67_RTP_ERR_LENGTH);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 24, 96, &h, out) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 8, 48, 95, &h, out) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_l24_unpack(pkt, n, 0, 48, 96, &h, out) == AES67_RTP_ERR_PARAM);

    /* Liberal low-level decode: two packets' worth of frames is legal. */
    fill_ramp(s, 96);
    n = mk_pkt(pkt, sizeof(pkt), 9, 480, 2, 2, 96, 0, s, 96);
    CHECK(aes67_rtp_l24_decode(pkt, n, 2, &h, out, 512, &nout) == AES67_RTP_OK);
    CHECK(nout == 96 && memcmp(out, s, 96 * sizeof(int32_t)) == 0);
    printf("  malformed/truncated/wrong-PT/MTU/bounds codec gates: ok\n");
}

/* ------------------------------------------------------------------ */
/* Jitter buffer tests                                                 */
/* ------------------------------------------------------------------ */
static void test_jb_dup_late_reorder(void)
{
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    size_t n;
    const uint32_t t0 = 0x0001E240u;   /* 123456, on the 48-sample grid */
    const uint32_t ssrc = 0xDEADBEEFu;

    jb_cfg_8ch(&cfg, 3);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);

    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 100, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ST_DUPLICATE);
    CHECK(jb.duplicate_packets == 1 && jb.rx_packets == 1);

    fill_ident(s, 384, 2);
    n = mk_pkt(pkt, sizeof(pkt), 102, t0 + 96u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);   /* gap: 101 missing */
    CHECK(jb.seq_gaps == 1);
    fill_ident(s, 384, 1);
    n = mk_pkt(pkt, sizeof(pkt), 101, t0 + 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);   /* out-of-order fill */
    CHECK(jb.seq_gaps == 1);                               /* no double count */
    /* Same timestamp with a different seq is still a duplicate. */
    n = mk_pkt(pkt, sizeof(pkt), 104, t0 + 96u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ST_DUPLICATE);
    CHECK(jb.duplicate_packets == 2);

    CHECK(aes67_rtp_jb_level(&jb) == 3 && aes67_rtp_jb_primed(&jb) == 1);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 1);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 2);
    CHECK(jb.underruns == 0);

    /* Re-send of an already-played timestamp is late, not duplicate. */
    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 100, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ST_LATE);
    CHECK(jb.late_packets == 1);

    /* Just-in-time packet at the playout pointer, M=1 tolerated. */
    fill_ident(s, 384, 3);
    n = mk_pkt(pkt, sizeof(pkt), 103, t0 + 144u, ssrc, 8, 96, 1, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 3);

    CHECK(jb.rx_packets == 4 && jb.duplicate_packets == 2 &&
          jb.late_packets == 1 && jb.seq_gaps == 1 && jb.underruns == 0 &&
          jb.overruns == 0 && jb.rx_dropped_malformed == 0);
    printf("  duplicate / late / out-of-order / just-in-time handling: ok\n");
}

static void test_jb_gap_underrun(void)
{
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    size_t n, i;
    const uint32_t t0 = 0x10000000u;
    const uint32_t ssrc = 0xCAFEBABEu;

    jb_cfg_8ch(&cfg, 2);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);

    /* Underrun before any packet: silence, no pointer corruption. */
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_ST_UNDERRUN);
    for (i = 0; i < 384; i++) {
        CHECK(out[i] == 0);
    }
    CHECK(jb.underruns == 1 && jb.started == 0);

    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFF0, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    /* P1 lost in transit: silence, playout advances. */
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_ST_UNDERRUN);
    for (i = 0; i < 384; i++) {
        CHECK(out[i] == 0);
    }
    CHECK(jb.underruns == 2);
    /* The lost packet arrives after its playout slot: late. */
    fill_ident(s, 384, 1);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFF1, t0 + 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ST_LATE);
    /* P3 jumps the sequence maximum by 3: two gaps counted. */
    fill_ident(s, 384, 3);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFF3, t0 + 144u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.seq_gaps == 2);
    /* P2 fills the current playout slot (rel 0), no new gap. */
    fill_ident(s, 384, 2);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFF2, t0 + 96u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.seq_gaps == 2);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 2);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 3);
    fill_ident(s, 384, 4);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFF4, t0 + 192u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 4);
    CHECK(jb.rx_packets == 4 && jb.underruns == 2 && jb.late_packets == 1 &&
          jb.seq_gaps == 2 && jb.duplicate_packets == 0 && jb.overruns == 0 &&
          jb.rx_dropped_malformed == 0);

    /* Sequence gap across the 16-bit wrap, filled out of order. */
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 0xFFFF, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    fill_ident(s, 384, 2);
    n = mk_pkt(pkt, sizeof(pkt), 0x0001, t0 + 96u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.seq_gaps == 1);           /* 0x0000 skipped across the wrap */
    fill_ident(s, 384, 1);
    n = mk_pkt(pkt, sizeof(pkt), 0x0000, t0 + 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.seq_gaps == 1);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 1);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 2);
    CHECK(jb.rx_packets == 3 && jb.underruns == 0);
    printf("  seq gaps (incl. wrap) / underrun silence / late recovery: ok\n");
}

static void test_jb_overrun(void)
{
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    size_t n;
    int32_t k;
    const uint32_t t0 = 0x20000000u;
    const uint32_t ssrc = 0x0BADF00Du;

    jb_cfg_8ch(&cfg, 2);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 0x0100, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    /* 8 packets ahead of playout: outside the 8-slot window. */
    fill_ident(s, 384, 8);
    n = mk_pkt(pkt, sizeof(pkt), 0x0108, t0 + 8u * 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ST_OVERRUN);
    CHECK(jb.overruns == 1 && jb.rx_packets == 1);
    /* Last in-window slot is still accepted. */
    fill_ident(s, 384, 7);
    n = mk_pkt(pkt, sizeof(pkt), 0x0107, t0 + 7u * 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.seq_gaps == 6);           /* 0x0101..0x0106 skipped */
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    /* After playout advances, the previously-overrun packet fits. */
    fill_ident(s, 384, 8);
    n = mk_pkt(pkt, sizeof(pkt), 0x0108, t0 + 8u * 48u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);
    CHECK(jb.overruns == 1);
    CHECK(aes67_rtp_jb_level(&jb) == 2);
    for (k = 0; k < 6; k++) {          /* missing 1..6: silence, advance */
        CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_ST_UNDERRUN);
    }
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 7);
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 8);
    CHECK(jb.rx_packets == 3 && jb.overruns == 1 && jb.underruns == 6 &&
          jb.seq_gaps == 6 && jb.late_packets == 0 &&
          jb.duplicate_packets == 0 && jb.rx_dropped_malformed == 0);
    CHECK(aes67_rtp_jb_level(&jb) == 0);
    printf("  overrun drop + window recovery + underrun advance: ok\n");
}

static void test_jb_malformed_counters(void)
{
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX + 8];
    size_t n;
    const uint32_t t0 = 0x30000000u;
    const uint32_t ssrc = 0x11223344u;

    jb_cfg_8ch(&cfg, 3);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    fill_ident(s, 384, 0);
    n = mk_pkt(pkt, sizeof(pkt), 200, t0, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_OK);

    CHECK(aes67_rtp_jb_rx(&jb, pkt, 11) == AES67_RTP_ERR_BOUNDS);
    pkt[0] = 0x40;
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ERR_VERSION);
    pkt[0] = 0x90;
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ERR_PARAM);
    pkt[0] = 0x80;
    pkt[1] = 0x61;   /* PT 97 != configured 96 */
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ERR_PT);
    pkt[1] = 0x60;
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n - 1) == AES67_RTP_ERR_LENGTH);
    pkt[n] = 0;
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n + 1) == AES67_RTP_ERR_LENGTH);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, 12) == AES67_RTP_ERR_LENGTH);
    n = mk_pkt(pkt, sizeof(pkt), 201, t0 + 48u, ssrc + 1u, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ERR_PARAM); /* SSRC */
    n = mk_pkt(pkt, sizeof(pkt), 201, t0 + 49u, ssrc, 8, 96, 0, s, 384);
    CHECK(aes67_rtp_jb_rx(&jb, pkt, n) == AES67_RTP_ERR_PARAM); /* grid */
    CHECK(aes67_rtp_jb_rx(&jb, NULL, n) == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_jb_rx(NULL, pkt, n) == AES67_RTP_ERR_NULL);

    CHECK(jb.rx_dropped_malformed == 9);
    CHECK(jb.rx_packets == 1 && aes67_rtp_jb_level(&jb) == 1);
    CHECK(jb.seq_gaps == 0 && jb.late_packets == 0 &&
          jb.duplicate_packets == 0 && jb.underruns == 0 && jb.overruns == 0);
    /* Ring content survived the malformed storm. */
    CHECK(aes67_rtp_jb_read(&jb, out) == AES67_RTP_OK);
    check_ident(out, 384, 0);
    printf("  malformed RX counters + ring integrity under fault storm: ok\n");
}

static void test_cfg_bounds(void)
{
    aes67_rtp_jb_t jb;
    aes67_rtp_jb_cfg_t cfg;
    aes67_rtp_tx_t tx;
    int32_t s[384], out[384];
    uint8_t pkt[AES67_RTP_L24_PACKET_MAX];
    size_t n = 0;

    jb_cfg_8ch(&cfg, 3);
    CHECK(aes67_rtp_jb_init(NULL, &cfg) == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_jb_init(&jb, NULL) == AES67_RTP_ERR_NULL);
    cfg.channels = 0;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    cfg.channels = 9;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    jb_cfg_8ch(&cfg, 3); cfg.payload_type = 95;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    cfg.payload_type = 128;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    jb_cfg_8ch(&cfg, 3); cfg.ptime_samples = 24;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    cfg.ptime_samples = 0;
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    jb_cfg_8ch(&cfg, 0);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    jb_cfg_8ch(&cfg, 8);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_ERR_PARAM);
    jb_cfg_8ch(&cfg, 7);
    CHECK(aes67_rtp_jb_init(&jb, &cfg) == AES67_RTP_OK);
    CHECK(aes67_rtp_jb_level(&jb) == 0 && aes67_rtp_jb_primed(&jb) == 0);
    CHECK(aes67_rtp_jb_level(NULL) == 0 && aes67_rtp_jb_primed(NULL) == 0);
    CHECK(aes67_rtp_jb_read(NULL, out) == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_jb_read(&jb, NULL) == AES67_RTP_ERR_NULL);

    CHECK(aes67_rtp_tx_init(NULL, 1, 0, 0, 8, 96, 48) == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_tx_init(&tx, 1, 0, 0, 0, 96, 48) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_tx_init(&tx, 1, 0, 0, 9, 96, 48) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_tx_init(&tx, 1, 0, 0, 8, 95, 48) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_tx_init(&tx, 1, 0, 0, 8, 128, 48) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_tx_init(&tx, 1, 0, 0, 8, 96, 24) == AES67_RTP_ERR_PARAM);
    CHECK(aes67_rtp_tx_init(&tx, 7, 0xFFFF, 0xFFFFFFFFu, 2, 96, 48)
          == AES67_RTP_OK);
    fill_ramp(s, 96);
    CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, sizeof(pkt), &n) == AES67_RTP_OK);
    CHECK(n == 300u);   /* 12 + 48*2*3 */
    CHECK(tx.seq == 0x0000 && tx.timestamp == 0x0000002Fu);
    CHECK(aes67_rtp_tx_packetize(&tx, s, pkt, 10, &n) == AES67_RTP_ERR_BOUNDS);
    CHECK(tx.seq == 0x0000 && tx.timestamp == 0x0000002Fu); /* unchanged */
    CHECK(aes67_rtp_tx_packetize(NULL, s, pkt, sizeof(pkt), &n)
          == AES67_RTP_ERR_NULL);
    CHECK(aes67_rtp_tx_packetize(&tx, NULL, pkt, sizeof(pkt), &n)
          == AES67_RTP_ERR_NULL);
    printf("  config validation / NULL gates / TX state advance & wrap: ok\n");
}

/* ------------------------------------------------------------------ */
/* Python interop modes (tools/test_aes67_rtp_c_interop.py)            */
/* ------------------------------------------------------------------ */
typedef struct {
    const char *name;
    uint16_t seq;
    uint32_t ts;
    uint32_t ssrc;
    uint8_t  ch;
    uint8_t  pt;
    uint8_t  marker;
    uint8_t  kind;      /* 0 ramp(ch*frames), 1 golden4, 2 clamp-edges8 */
    uint16_t frames;
} interop_vec_t;

/* Shared with VECTORS in tools/test_aes67_rtp_c_interop.py. */
static const interop_vec_t VEC[] = {
    { "rtp_48k_8ch_1ms",   0x1234, 0x0001E240u, 0xDEADBEEFu, 8,  96, 0, 0, 48 },
    { "rtp_96k_4ch_0p5ms", 0x0007, 0x00020000u, 0xC0FFEE01u, 4,  97, 0, 0, 48 },
    { "rtp_golden_2ch",    0x1234, 0x0001E240u, 0xDEADBEEFu, 2,  96, 0, 1,  2 },
    { "rtp_wrap_max",      0xFFFF, 0xFFFFFFFFu, 0x00000001u, 8,  96, 1, 0, 48 },
    { "rtp_clamp_edges",   0x0000, 0x00000000u, 0x12345678u, 2,  96, 0, 2,  4 },
    { "rtp_12spp_8ch",     0x1000, 0x00030000u, 0xA5A5A5A5u, 8,  96, 0, 0, 12 },
    { "rtp_1ch_48",        0xFFFE, 0xFFFFFF00u, 0x0BADC0DEu, 1, 127, 0, 0, 48 },
    { "rtp_3ch_12",        0x0005, 0x00123456u, 0x76543210u, 3, 100, 1, 0, 12 },
    { "rtp_5ch_48",        0x7FFF, 0x80000000u, 0xFFFFFFFFu, 5, 110, 0, 0, 48 },
    { "rtp_2pkt_2ch",      0x0009, 0x000001E0u, 0x00000002u, 2,  96, 0, 0, 48 }
};
#define VEC_N ((int)(sizeof(VEC) / sizeof(VEC[0])))

static const char *status_suffix(aes67_rtp_status_t st)
{
    switch (st) {
    case AES67_RTP_OK:            return "OK";
    case AES67_RTP_ERR_NULL:      return "NULL";
    case AES67_RTP_ERR_BOUNDS:    return "BOUNDS";
    case AES67_RTP_ERR_VERSION:   return "VERSION";
    case AES67_RTP_ERR_PARAM:     return "PARAM";
    case AES67_RTP_ERR_LENGTH:    return "LENGTH";
    case AES67_RTP_ERR_MTU:       return "MTU";
    case AES67_RTP_ERR_PT:        return "PT";
    case AES67_RTP_ST_DUPLICATE:  return "DUPLICATE";
    case AES67_RTP_ST_LATE:       return "LATE";
    case AES67_RTP_ST_OVERRUN:    return "OVERRUN";
    case AES67_RTP_ST_UNDERRUN:   return "UNDERRUN";
    default:                      return "UNKNOWN";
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

static int emit_vectors(void)
{
    static const int32_t g4[4] = { 1, -2, 8388607, -8388607 };
    static const int32_t e8[8] = { 0, 8388607, -8388607, -8388608,
                                   8388608, -8388609, 1, -2 };
    int32_t s[AES67_RTP_L24_SAMPLE_MAX];
    uint8_t pkt[AES67_RTP_L24_UDP_MAX_BYTES];
    size_t n = 0, len = 0;
    int v;

    for (v = 0; v < VEC_N; v++) {
        const interop_vec_t *e = &VEC[v];
        if (e->kind == 1) {
            n = 4;
            memcpy(s, g4, sizeof(g4));
        } else if (e->kind == 2) {
            n = 8;
            memcpy(s, e8, sizeof(e8));
        } else {
            n = (size_t)e->ch * (size_t)e->frames;
            fill_ramp(s, n);
        }
        if (aes67_rtp_l24_encode(e->seq, e->ts, e->ssrc, e->ch, e->pt,
                                 e->marker, s, n, pkt, sizeof(pkt), &len)
            != AES67_RTP_OK) {
            fprintf(stderr, "emit encode failed: %s\n", e->name);
            return 2;
        }
        printf("%s ", e->name);
        print_hex(pkt, len);
        printf("\n");
    }
    return 0;
}

static int decode_mode(void)
{
    char line[4096];
    uint8_t pkt[AES67_RTP_L24_UDP_MAX_BYTES];
    uint8_t re[AES67_RTP_L24_UDP_MAX_BYTES];
    int32_t s[AES67_RTP_L24_SAMPLE_MAX];
    aes67_rtp_hdr_t h;
    aes67_rtp_status_t st;
    size_t n, ns, rn, i;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        char *p = line;
        char *end;
        unsigned long ch = strtoul(p, &end, 10);

        if (end == p) {
            fprintf(stderr, "bad input line\n");
            return 2;
        }
        p = end;
        while (*p == ' ' || *p == '\t') {
            p++;
        }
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
        ns = 0;
        st = aes67_rtp_l24_decode(pkt, n, (uint8_t)ch, &h, s,
                                  AES67_RTP_L24_SAMPLE_MAX, &ns);
        if (st != AES67_RTP_OK) {
            printf("ERR %s\n", status_suffix(st));
            continue;
        }
        printf("OK %lu %lu %lu %u %u %lu %lu",
               (unsigned long)h.seq, (unsigned long)h.timestamp,
               (unsigned long)h.ssrc, (unsigned)h.payload_type,
               (unsigned)h.marker, (unsigned long)(ns / ch),
               (unsigned long)ns);
        for (i = 0; i < ns; i++) {
            printf(" %ld", (long)s[i]);
        }
        rn = 0;
        st = aes67_rtp_l24_encode(h.seq, h.timestamp, h.ssrc, (uint8_t)ch,
                                  h.payload_type, h.marker, s, ns, re,
                                  sizeof(re), &rn);
        if (st != AES67_RTP_OK) {
            printf(" ERR_%s\n", status_suffix(st));
            continue;
        }
        printf(" ");
        print_hex(re, rn);
        printf("\n");
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--emit-rtp-hex") == 0) {
        return emit_vectors();
    }
    if (argc == 2 && strcmp(argv[1], "--decode-rtp-hex") == 0) {
        return decode_mode();
    }
    if (argc != 1) {
        fprintf(stderr, "usage: %s [--emit-rtp-hex | --decode-rtp-hex]\n",
                argv[0]);
        return 2;
    }
    printf("AES67_RTP_L24_TEST: host unit tests (M1)\n");
    test_l24_clamp_golden();
    test_roundtrip_8ch_48();
    test_12spp();
    test_seq_ts_wrap();
    test_malformed_codec();
    test_jb_dup_late_reorder();
    test_jb_gap_underrun();
    test_jb_overrun();
    test_jb_malformed_counters();
    test_cfg_bounds();
    printf("AES67_RTP_L24_TEST: PASS\n");
    return 0;
}
