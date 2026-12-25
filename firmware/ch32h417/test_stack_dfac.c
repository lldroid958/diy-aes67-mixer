/*
 * test_stack_dfac.c - host unit tests for the UDP 0xDFAC core (GAP-05)
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/stack_dfac.c firmware/ch32h417/test_stack_dfac.c \
 *     -o build/test_stack_dfac
 *
 * Prints "TEST_STACK_DFAC: PASS" only if every assertion passes.
 * Golden wire vectors are shared byte-for-byte with tools/dfac_codec.py
 * (--self-test), proving C99 <-> Python3 codec equivalence.
 *
 * Opt-in interop modes (tools/test_stack_dfac_c_interop.py):
 *   --emit-hex    : print named C-encoded vectors as "name hex" lines
 *   --decode-hex  : read one hex frame per line on stdin, print
 *                   "OK type flags seq src dst plen crc_present payload_hex
 *                    reencode_hex" or "ERR <status_name>" (payload_hex is
 *                   "-" when plen == 0)
 */
#include "stack_dfac.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_STACK_DFAC: FAIL %s:%d: %s\n", __FILE__, __LINE__,  \
                   #cond);                                                   \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

/* ---------------- deterministic harness ---------------- */
static uint32_t g_now;

typedef struct {
    uint32_t t;
    int kind;                    /* 1=relay_write 2=gain_write 3=mute */
    uint8_t ch, kl, k48, kx;
    int gain, muted;
} hal_rec_t;
static hal_rec_t g_hal[256];
static int g_hal_n;
static int g_hal_fail;

typedef struct {
    uint32_t t;
    uint8_t src, dst, type;
    uint32_t seq;
    uint8_t frame[DFAC_MAX_FRAME];
    size_t len;
} tx_rec_t;
static tx_rec_t g_tx[256];
static int g_tx_n;
static int g_drop_ack;           /* simulate lost ACKs from the worker */

typedef struct {
    uint32_t t;
    dfac_event_type_t type;
    uint8_t unit, ch, status;
    uint32_t seq;
} evt_rec_t;
static evt_rec_t g_evt[256];
static int g_evt_n;

static dfac_ctx_t ctrl;          /* Unit A (master, id 1) */
static dfac_ctx_t work;          /* Unit B (worker, id 2) */
static dfac_rx_result_t g_res;   /* last worker RX result */

static uint32_t rd32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static int hal_relay(void *user, uint8_t ch, uint8_t kl, uint8_t k48,
                     uint8_t kx)
{
    (void)user;
    if (g_hal_fail) {
        return -1;
    }
    CHECK(g_hal_n < 256);
    g_hal[g_hal_n].t = g_now;
    g_hal[g_hal_n].kind = 1;
    g_hal[g_hal_n].ch = ch;
    g_hal[g_hal_n].kl = kl;
    g_hal[g_hal_n].k48 = k48;
    g_hal[g_hal_n].kx = kx;
    g_hal_n++;
    return 0;
}

static int hal_gain(void *user, uint8_t ch, int16_t gain)
{
    (void)user;
    CHECK(g_hal_n < 256);
    g_hal[g_hal_n].t = g_now;
    g_hal[g_hal_n].kind = 2;
    g_hal[g_hal_n].ch = ch;
    g_hal[g_hal_n].gain = gain;
    g_hal_n++;
    return 0;
}

static int hal_mute(void *user, uint8_t ch, uint8_t muted)
{
    (void)user;
    CHECK(g_hal_n < 256);
    g_hal[g_hal_n].t = g_now;
    g_hal[g_hal_n].kind = 3;
    g_hal[g_hal_n].ch = ch;
    g_hal[g_hal_n].muted = muted;
    g_hal_n++;
    return 0;
}

static int fake_send(void *user, const uint8_t *frame, size_t len,
                     uint8_t dst)
{
    uint8_t type = (uint8_t)(frame[DFAC_OFF_VERTYPE] & 0x0Fu);
    (void)user;
    (void)dst;
    if (g_drop_ack && type == (uint8_t)DFAC_MSG_ACK) {
        return 0;                /* dropped on the wire */
    }
    CHECK(g_tx_n < 256);
    CHECK(len <= DFAC_MAX_FRAME);
    g_tx[g_tx_n].t = g_now;
    g_tx[g_tx_n].src = frame[DFAC_OFF_SRC];
    g_tx[g_tx_n].dst = frame[DFAC_OFF_DST];
    g_tx[g_tx_n].type = type;
    g_tx[g_tx_n].seq = rd32(frame + DFAC_OFF_SEQ);
    memcpy(g_tx[g_tx_n].frame, frame, len);
    g_tx[g_tx_n].len = len;
    g_tx_n++;
    return 0;
}

static void fake_event(void *user, const dfac_event_t *e)
{
    (void)user;
    CHECK(g_evt_n < 256);
    g_evt[g_evt_n].t = g_now;
    g_evt[g_evt_n].type = e->type;
    g_evt[g_evt_n].unit = e->unit;
    g_evt[g_evt_n].ch = e->channel;
    g_evt[g_evt_n].status = e->status;
    g_evt[g_evt_n].seq = e->seq;
    g_evt_n++;
}

static void reset_all(void)
{
    dfac_hal_t hal;
    g_now = 0;
    g_hal_n = 0;
    g_tx_n = 0;
    g_evt_n = 0;
    g_hal_fail = 0;
    g_drop_ack = 0;
    memset(&hal, 0, sizeof(hal));
    hal.relay_write = hal_relay;
    hal.gain_write = hal_gain;
    hal.mute = hal_mute;
    CHECK(dfac_init(&ctrl, 1, NULL, NULL, fake_send, NULL, fake_event,
                    NULL) == DFAC_OK);
    CHECK(dfac_init(&work, 2, NULL, &hal, fake_send, NULL, fake_event,
                    NULL) == DFAC_OK);
}

static void deliver_work(int idx)
{
    CHECK(idx >= 0 && idx < g_tx_n);
    (void)dfac_rx(&work, g_tx[idx].frame, g_tx[idx].len, g_now, &g_res);
}

static void deliver_ctrl(int idx)
{
    dfac_rx_result_t r;
    CHECK(idx >= 0 && idx < g_tx_n);
    (void)dfac_rx(&ctrl, g_tx[idx].frame, g_tx[idx].len, g_now, &r);
}

static int find_reply(uint32_t ack_seq, uint8_t reply_type)
{
    int i;
    for (i = g_tx_n - 1; i >= 0; i--) {
        if (g_tx[i].src == 2 && g_tx[i].type == reply_type &&
            rd32(g_tx[i].frame + DFAC_OFF_PAYLOAD) == ack_seq) {
            return i;
        }
    }
    return -1;
}

static int find_scene_tx(uint32_t seq)
{
    int i;
    for (i = 0; i < g_tx_n; i++) {
        if (g_tx[i].src == 1 && g_tx[i].type == (uint8_t)DFAC_MSG_SCENE_RELAY &&
            g_tx[i].seq == seq) {
            return i;
        }
    }
    return -1;
}

static int count_scene_tx(void)
{
    int i, n = 0;
    for (i = 0; i < g_tx_n; i++) {
        if (g_tx[i].src == 1 && g_tx[i].type == (uint8_t)DFAC_MSG_SCENE_RELAY) {
            n++;
        }
    }
    return n;
}

static int find_evt(dfac_event_type_t t, uint32_t seq)
{
    int i;
    for (i = 0; i < g_evt_n; i++) {
        if (g_evt[i].type == t && (seq == 0xFFFFFFFFu || g_evt[i].seq == seq)) {
            return i;
        }
    }
    return -1;
}

static void hb(uint32_t t)
{
    g_now = t;
    CHECK(dfac_send_heartbeat(&ctrl, 2, DFAC_ROLE_MASTER, DFAC_HB_PTP_LOCK,
                              1u, 0u, t) == DFAC_OK);
    deliver_work(g_tx_n - 1);
    CHECK(g_res.status == DFAC_OK);
}

static uint32_t scene_cmd(int ch, int kl, int k48, int kx, int gain,
                          uint32_t epoch, uint32_t t, int ack_back)
{
    dfac_scene_t s;
    uint32_t seq = 0;
    int idx, rep;

    s.channel = (uint8_t)ch;
    s.k_line = (uint8_t)kl;
    s.k_48v = (uint8_t)k48;
    s.k_xfmr_sel = (uint8_t)kx;
    s.preamp_gain_db_x10 = (int16_t)gain;
    s.epoch_id = epoch;
    g_now = t;
    CHECK(dfac_send_scene(&ctrl, 2, &s, t, &seq) == DFAC_OK);
    idx = g_tx_n - 1;
    deliver_work(idx);
    if (ack_back) {
        rep = find_reply(seq, (uint8_t)DFAC_MSG_ACK);
        CHECK(rep >= 0);
        deliver_ctrl(rep);
    }
    return seq;
}

static void tick_to(uint32_t t)
{
    while (g_now < t) {
        g_now++;
        dfac_tick(&work, g_now);
        dfac_tick(&ctrl, g_now);
    }
}

static void ctrl_tick(uint32_t t)
{
    g_now = t;
    dfac_tick(&ctrl, t);
}

/* re-encode a logged scene frame as an explicit retry (same seq/payload) */
static size_t retry_frame(int idx, uint8_t *out)
{
    size_t n = 0;
    uint8_t flags = (uint8_t)(g_tx[idx].frame[DFAC_OFF_FLAGS] |
                              DFAC_FLAG_IS_RETRY);
    CHECK(dfac_encode(g_tx[idx].type, flags, g_tx[idx].seq, g_tx[idx].src,
                      g_tx[idx].dst, g_tx[idx].frame + DFAC_OFF_PAYLOAD,
                      (uint16_t)(g_tx[idx].len - DFAC_HEADER_BYTES -
                                 DFAC_CRC_BYTES),
                      out, DFAC_MAX_FRAME, &n) == DFAC_OK);
    return n;
}

static void check_no_interlock_violation(void)
{
    int i;
    for (i = 0; i < g_hal_n; i++) {
        if (g_hal[i].kind == 1) {
            CHECK(!(g_hal[i].kl != 0 && g_hal[i].k48 != 0));
        }
    }
}

/* ---------------- codec tests ---------------- */
static void test_codec_roundtrip(void)
{
    static const uint16_t sizes[7] = {
        DFAC_HEARTBEAT_BYTES, DFAC_PARAM_BYTES, DFAC_PARAM_BYTES,
        DFAC_SCENE_BYTES, DFAC_METER_BYTES, DFAC_ACK_BYTES, DFAC_ACK_BYTES
    };
    uint8_t pl[DFAC_MAX_PAYLOAD], frame[DFAC_MAX_FRAME], small[8];
    uint8_t i, pass;
    size_t n = 0;
    dfac_header_t h;
    const uint8_t *out_pl = NULL;

    CHECK(dfac_crc16((const uint8_t *)"123456789", 9) == 0x29B1u);
    for (i = 0; i < DFAC_MAX_PAYLOAD; i++) {
        pl[i] = (uint8_t)(i * 7u + 3u);
    }
    for (pass = 0; pass < 2; pass++) {
        uint8_t flags = pass ? (DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16)
                             : DFAC_FLAG_REQ_ACK;
        uint8_t t;
        for (t = 0; t <= 6; t++) {
            CHECK(dfac_encode(t, flags, 0x12345678u, 1, 2, pl, sizes[t],
                              frame, sizeof(frame), &n) == DFAC_OK);
            CHECK(n == DFAC_HEADER_BYTES + sizes[t] + (pass ? 2u : 0u));
            CHECK(dfac_decode(frame, n, &h, &out_pl) == DFAC_OK);
            CHECK(h.magic == DFAC_MAGIC && h.ver == DFAC_VERSION);
            CHECK(h.type == t && h.flags == flags);
            CHECK(h.seq == 0x12345678u && h.src_unit == 1 && h.dst_unit == 2);
            CHECK(h.payload_len == sizes[t]);
            CHECK(h.crc_present == pass);
            CHECK(memcmp(out_pl, pl, sizes[t]) == 0);
        }
    }
    /* encode argument validation */
    CHECK(dfac_encode(7, 0, 1, 1, 2, pl, 4, frame, sizeof(frame), &n)
          == DFAC_ERR_TYPE);
    CHECK(dfac_encode(3, 0x10, 1, 1, 2, pl, 4, frame, sizeof(frame), &n)
          == DFAC_ERR_FLAGS);
    CHECK(dfac_encode(3, 0, 1, 1, 2, pl, 65, frame, sizeof(frame), &n)
          == DFAC_ERR_LENGTH);
    CHECK(dfac_encode(3, 0, 1, 1, 2, pl, 10, small, sizeof(small), &n)
          == DFAC_ERR_BOUNDS);
    CHECK(dfac_encode(3, 0, 1, 1, 2, NULL, 10, frame, sizeof(frame), &n)
          == DFAC_ERR_NULL);
    CHECK(dfac_encode(3, 0, 1, 1, 2, pl, 10, NULL, 64, &n) == DFAC_ERR_NULL);
    printf("  codec roundtrip (7 types, CRC on/off): ok\n");
}

static void test_golden_vectors(void)
{
    /* Shared byte-for-byte with tools/dfac_codec.py --self-test */
    static const uint8_t golden_scene[24] = {
        0xDF,0xAC,0x13,0x09,0x00,0x00,0x00,0x65,0x01,0x02,0x00,0x0A,
        0x03,0x01,0x00,0x00,0x00,0x0A,0x00,0x00,0x00,0x07,0xF7,0xE6
    };
    static const uint8_t golden_hb[24] = {
        0xDF,0xAC,0x10,0x08,0x00,0x00,0x00,0x01,0x01,0x02,0x00,0x0A,
        0x00,0x01,0x00,0x00,0x00,0x2A,0x00,0x00,0x00,0x07,0xE2,0xF8
    };
    static const uint8_t golden_ack[20] = {
        0xDF,0xAC,0x15,0x08,0x00,0x00,0x00,0x05,0x02,0x01,0x00,0x06,
        0x00,0x00,0x00,0x65,0x00,0x03,0xD3,0x3F
    };
    uint8_t frame[DFAC_MAX_FRAME], pl[16];
    size_t n = 0;
    dfac_header_t h;
    const uint8_t *out_pl = NULL;
    dfac_scene_t s;

    s.channel = 3; s.k_line = 1; s.k_48v = 0; s.k_xfmr_sel = 0;
    s.preamp_gain_db_x10 = 10; s.epoch_id = 7;
    CHECK(dfac_scene_pack(&s, pl) == DFAC_OK);
    CHECK(dfac_encode(3, 0x09, 101, 1, 2, pl, 10, frame, sizeof(frame), &n)
          == DFAC_OK);
    CHECK(n == sizeof(golden_scene));
    CHECK(memcmp(frame, golden_scene, n) == 0);
    CHECK(dfac_decode(golden_scene, sizeof(golden_scene), &h, &out_pl)
          == DFAC_OK);
    CHECK(dfac_scene_unpack(out_pl, h.payload_len, &s) == DFAC_OK);
    CHECK(s.channel == 3 && s.k_line == 1 && s.k_48v == 0 &&
          s.preamp_gain_db_x10 == 10 && s.epoch_id == 7);

    pl[0] = 0; pl[1] = 1;
    pl[2] = 0; pl[3] = 0; pl[4] = 0; pl[5] = 0x2A;
    pl[6] = 0; pl[7] = 0; pl[8] = 0; pl[9] = 7;
    CHECK(dfac_encode(0, 0x08, 1, 1, 2, pl, 10, frame, sizeof(frame), &n)
          == DFAC_OK);
    CHECK(n == sizeof(golden_hb) && memcmp(frame, golden_hb, n) == 0);

    pl[0] = 0; pl[1] = 0; pl[2] = 0; pl[3] = 0x65; pl[4] = 0; pl[5] = 3;
    CHECK(dfac_encode(5, 0x08, 5, 2, 1, pl, 6, frame, sizeof(frame), &n)
          == DFAC_OK);
    CHECK(n == sizeof(golden_ack) && memcmp(frame, golden_ack, n) == 0);
    printf("  golden wire vectors (SCENE/HB/ACK + CRC): ok\n");
}

static void test_malformed(void)
{
    uint8_t f[DFAC_MAX_FRAME], b[DFAC_MAX_FRAME];
    size_t n = 0;
    dfac_header_t h;
    const uint8_t *pl = NULL;
    dfac_scene_t s;

    s.channel = 3; s.k_line = 1; s.k_48v = 0; s.k_xfmr_sel = 0;
    s.preamp_gain_db_x10 = 10; s.epoch_id = 7;
    CHECK(dfac_scene_pack(&s, b) == DFAC_OK);
    CHECK(dfac_encode(3, 0x09, 101, 1, 2, b, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(n == 24);

    memcpy(b, f, n); b[0] ^= 0xFF;
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_MAGIC);
    memcpy(b, f, n); b[2] = 0x23;                 /* version 2 */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_VERSION);
    memcpy(b, f, n); b[2] = 0x1F;                 /* type 15 reserved */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_TYPE);
    memcpy(b, f, n); b[3] |= 0x80;                /* reserved flag */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_FLAGS);
    CHECK(dfac_decode(f, 11, &h, &pl) == DFAC_ERR_BOUNDS);
    CHECK(dfac_decode(f, 23, &h, &pl) == DFAC_ERR_LENGTH); /* truncated CRC */
    memcpy(b, f, n); b[24] = 0;
    CHECK(dfac_decode(b, 25, &h, &pl) == DFAC_ERR_LENGTH); /* trailing */
    memcpy(b, f, n); b[10] = 0; b[11] = 11;       /* plen mismatch */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_LENGTH);
    memcpy(b, f, n); b[10] = 0xFF; b[11] = 0xFF;  /* plen > cap */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_LENGTH);
    memcpy(b, f, n); b[23] ^= 0x01;               /* CRC corrupt */
    CHECK(dfac_decode(b, n, &h, &pl) == DFAC_ERR_CRC);
    /* no-CRC frame truncation */
    CHECK(dfac_encode(3, 0x01, 101, 1, 2, b, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(n == 22);
    CHECK(dfac_decode(f, 21, &h, &pl) == DFAC_ERR_LENGTH);
    CHECK(dfac_decode(NULL, 24, &h, &pl) == DFAC_ERR_NULL);
    printf("  malformed packet rejection (10 cases): ok\n");
}

/* ---------------- protocol behavior tests ---------------- */
static void test_interlock(void)
{
    uint32_t seq;
    int rep;

    reset_all();
    hb(0);
    seq = scene_cmd(5, 1, 1, 1, 200, 3, 10, 1);   /* illegal k_line=k_48v=1 */
    CHECK(g_res.status == DFAC_ST_INTERLOCK);
    rep = find_reply(seq, (uint8_t)DFAC_MSG_ACK);
    CHECK(rep >= 0);
    CHECK(g_tx[rep].frame[DFAC_OFF_PAYLOAD + 4] == (uint8_t)DFAC_ST_INTERLOCK);
    tick_to(100);
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    CHECK(work.chan[5].k_line == 1 && work.chan[5].k_48v == 0);
    CHECK(work.chan[5].k_xfmr_sel == 1 && work.chan[5].gain_db_x10 == 200);
    CHECK(g_hal_n == 4);                          /* mute, relay, gain, mute */
    CHECK(g_hal[0].kind == 3 && g_hal[0].muted == 1 && g_hal[0].t == 10);
    CHECK(g_hal[1].kind == 1 && g_hal[1].kl == 1 && g_hal[1].k48 == 0);
    CHECK(g_hal[2].kind == 2 && g_hal[2].gain == 200);
    CHECK(g_hal[3].kind == 3 && g_hal[3].muted == 0);
    check_no_interlock_violation();
    printf("  interlock coercion (k_line=1 forces k_48v=0): ok\n");
}

static void test_timing_full(void)
{
    reset_all();
    hb(0);
    (void)scene_cmd(3, 0, 1, 0, 400, 5, 100, 1);  /* Mic + 48 V, +40.0 dB */
    CHECK(g_res.status == DFAC_OK);
    tick_to(200);
    CHECK(g_hal_n == 4);
    CHECK(g_hal[0].kind == 3 && g_hal[0].muted == 1 && g_hal[0].t == 100);
    CHECK(g_hal[1].kind == 1 && g_hal[1].kl == 0 && g_hal[1].k48 == 1 &&
          g_hal[1].t == 115);                     /* fade 15 ms */
    CHECK(g_hal[2].kind == 2 && g_hal[2].gain == 400 && g_hal[2].t == 127);
    CHECK(g_hal[3].kind == 3 && g_hal[3].muted == 0 && g_hal[3].t == 127);
    CHECK(find_evt(DFAC_EVT_SCENE_APPLIED, 0xFFFFFFFFu) >= 0);

    hb(900);
    (void)scene_cmd(3, 1, 0, 0, 10, 6, 1000, 1);  /* Line +24 dBu, +1.0 dB */
    CHECK(g_res.status == DFAC_OK);
    tick_to(1300);
    hb(1300);
    tick_to(1400);
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    CHECK(g_hal_n == 9);
    /* exact ordering: FADE_DOWN -> PHANTOM_DISCHARGE -> K_LINE toggle ->
     * RELAY_SETTLE -> APPLY_GAIN -> FADE_UP */
    CHECK(g_hal[4].kind == 3 && g_hal[4].muted == 1 && g_hal[4].t == 1000);
    CHECK(g_hal[5].kind == 1 && g_hal[5].kl == 0 && g_hal[5].k48 == 0 &&
          g_hal[5].t == 1015);                    /* K_48V latched off first */
    CHECK(g_hal[6].kind == 1 && g_hal[6].kl == 1 && g_hal[6].k48 == 0 &&
          g_hal[6].t == 1315);                    /* K_LINE only after 300 ms */
    CHECK(g_hal[7].kind == 2 && g_hal[7].gain == 10 && g_hal[7].t == 1327);
    CHECK(g_hal[8].kind == 3 && g_hal[8].muted == 0 && g_hal[8].t == 1327);
    CHECK(g_hal[5].t - g_hal[4].t >= 10);         /* fade-down >= 10 ms */
    CHECK(g_hal[6].t - g_hal[5].t >= 200);        /* discharge >= 200 ms */
    CHECK(g_hal[7].t - g_hal[6].t >= 10);         /* settle >= 10 ms */
    CHECK(work.chan[3].k_line == 1 && work.chan[3].k_48v == 0 &&
          work.chan[3].gain_db_x10 == 10 && work.chan[3].muted == 0);
    check_no_interlock_violation();
    printf("  Mic+48V -> Line timing (15/300/12/15 ms, exact order): ok\n");
}

static void test_coarse_tick(void)
{
    int i, relay_kl_idx = -1, gain_idx = -1;

    reset_all();
    hb(0);
    (void)scene_cmd(0, 0, 1, 0, 400, 1, 0, 1);
    tick_to(100);
    hb(500);
    (void)scene_cmd(0, 1, 0, 0, 10, 2, 600, 1);
    g_now = 1350;
    dfac_tick(&work, 1350);      /* one coarse tick catches up all stages */
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    for (i = 0; i < g_hal_n; i++) {
        if (g_hal[i].kind == 1 && g_hal[i].kl == 1) {
            relay_kl_idx = i;
        }
        if (g_hal[i].kind == 2 && g_hal[i].gain == 10) {
            gain_idx = i;
        }
    }
    CHECK(relay_kl_idx >= 0 && gain_idx == relay_kl_idx + 1);
    check_no_interlock_violation();
    printf("  coarse-tick catch-up preserves stage ordering: ok\n");
}

static void test_idempotent_retry(void)
{
    uint32_t seq;
    int idx, n0, rep;
    uint8_t rf[DFAC_MAX_FRAME];
    size_t rn;

    reset_all();
    hb(0);
    seq = scene_cmd(3, 0, 1, 0, 400, 5, 100, 1);
    tick_to(200);
    n0 = g_hal_n;
    idx = find_scene_tx(seq);
    CHECK(idx >= 0);

    g_now = 250;
    deliver_work(idx);                            /* same bytes again */
    CHECK(g_res.status == DFAC_ST_DUPLICATE);
    CHECK(g_hal_n == n0);                         /* no re-execution */
    rep = find_reply(seq, (uint8_t)DFAC_MSG_ACK);
    CHECK(rep >= 0);
    CHECK(g_tx[rep].frame[DFAC_OFF_PAYLOAD + 4] == (uint8_t)DFAC_ST_DUPLICATE);

    rn = retry_frame(idx, rf);                    /* explicit IS_RETRY */
    CHECK(dfac_rx(&work, rf, rn, g_now, &g_res) == DFAC_ST_DUPLICATE);
    CHECK(g_hal_n == n0);

    /* unseen but older-than-top seq: stale ACK, still no execution */
    CHECK(dfac_encode(3, 0x09, seq - 1u, 1, 2,
                      g_tx[idx].frame + DFAC_OFF_PAYLOAD, 10, rf,
                      sizeof(rf), &rn) == DFAC_OK);
    CHECK(dfac_rx(&work, rf, rn, g_now, &g_res) == DFAC_ST_STALE);
    CHECK(g_hal_n == n0);
    CHECK(work.stat_dup == 3);
    printf("  duplicate/stale seq idempotency (ACK, zero side effects): ok\n");
}

static void test_retry_backoff(void)
{
    uint32_t seq;
    int idx, i;
    uint32_t times[8];
    int ntimes = 0;
    dfac_header_t h;
    const uint8_t *pl = NULL;

    reset_all();
    g_drop_ack = 1;                               /* worker ACKs lost */
    hb(0);
    seq = scene_cmd(3, 0, 1, 0, 400, 5, 0, 0);
    g_now = 60;
    dfac_tick(&work, 60);                         /* worker finishes at 42 */
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    CHECK(count_scene_tx() == 1);

    ctrl_tick(49);  CHECK(count_scene_tx() == 1);
    ctrl_tick(50);  CHECK(count_scene_tx() == 2);
    idx = g_tx_n - 1;
    CHECK(g_tx[idx].frame[DFAC_OFF_FLAGS] & DFAC_FLAG_IS_RETRY);
    CHECK(dfac_decode(g_tx[idx].frame, g_tx[idx].len, &h, &pl) == DFAC_OK);
    CHECK(h.seq == seq);                          /* CRC recomputed OK */
    deliver_work(idx); CHECK(g_res.status == DFAC_ST_DUPLICATE);
    ctrl_tick(150); CHECK(count_scene_tx() == 3);
    deliver_work(g_tx_n - 1); CHECK(g_res.status == DFAC_ST_DUPLICATE);
    ctrl_tick(350); CHECK(count_scene_tx() == 4);
    deliver_work(g_tx_n - 1); CHECK(g_res.status == DFAC_ST_DUPLICATE);
    ctrl_tick(750); CHECK(count_scene_tx() == 5);
    deliver_work(g_tx_n - 1); CHECK(g_res.status == DFAC_ST_DUPLICATE);
    ctrl_tick(1149); CHECK(count_scene_tx() == 5);
    ctrl_tick(1150);                              /* exhaustion */
    CHECK(count_scene_tx() == 5);
    CHECK(find_evt(DFAC_EVT_TX_EXHAUSTED, seq) >= 0);
    CHECK(ctrl.stat_exhausted == 1);
    CHECK(ctrl.scene.phase == DFAC_SCENE_ERROR_SAFE);
    CHECK(ctrl.chan[3].muted == 1);
    CHECK(find_evt(DFAC_EVT_SCENE_ABORTED, seq) >= 0);
    CHECK(dfac_send_heartbeat(&ctrl, 2, DFAC_ROLE_MASTER, DFAC_HB_PTP_LOCK,
                              1u, 0u, 1150u) == DFAC_OK);
    CHECK((g_tx[g_tx_n - 1].frame[DFAC_OFF_FLAGS] & DFAC_FLAG_SAFE_FALLBACK) !=
          0);
    for (i = 0; i < (int)DFAC_TX_QUEUE_DEPTH; i++) {
        CHECK(ctrl.tx[i].in_use == 0);
    }
    for (i = 0; i < g_tx_n; i++) {
        if (g_tx[i].src == 1 && g_tx[i].type == (uint8_t)DFAC_MSG_SCENE_RELAY) {
            CHECK(ntimes < 8);
            times[ntimes++] = g_tx[i].t;
        }
    }
    CHECK(ntimes == 5);
    CHECK(times[0] == 0 && times[1] == 50 && times[2] == 150 &&
          times[3] == 350 && times[4] == 750);    /* 50/100/200/400 backoff */
    CHECK(work.stat_dup == 4);                    /* retries never re-execute */
    for (i = 0; i < g_hal_n; i++) {
        if (g_hal[i].kind == 1) {
            CHECK(g_hal[i].k48 == 1);             /* exactly one relay write */
        }
    }
    printf("  retry backoff 50/100/200/400 ms + exhaustion at 1150 ms: ok\n");
}

static void test_ack_stops_retry(void)
{
    reset_all();
    hb(0);
    (void)scene_cmd(3, 0, 1, 0, 400, 5, 0, 1);    /* ACK delivered back */
    CHECK(find_evt(DFAC_EVT_TX_ACKED, 0xFFFFFFFFu) >= 0);
    ctrl_tick(2000);
    CHECK(count_scene_tx() == 1);                 /* no retries after ACK */
    CHECK(ctrl.stat_exhausted == 0);
    printf("  ACK cancels retry timer: ok\n");
}

static void test_link_loss_freeze_resume(void)
{
    uint32_t seq2, seqN;
    int idx2, idxN, n_at_loss, i, kl_writes = 0;
    uint8_t rf[DFAC_MAX_FRAME];
    size_t rn;

    reset_all();
    hb(0);
    (void)scene_cmd(2, 0, 1, 0, 300, 1, 10, 1);
    tick_to(100);                                 /* Mic+48V committed */
    seq2 = scene_cmd(2, 1, 0, 0, 10, 2, 900, 1);  /* -> Line */
    idx2 = find_scene_tx(seq2);
    tick_to(1001);                                /* watchdog: 1001-0 > 1000 */
    CHECK(find_evt(DFAC_EVT_LINK_LOST, 0xFFFFFFFFu) >= 0);
    CHECK(dfac_link_state(&work) == DFAC_LINK_LOST);
    CHECK(work.scene.phase == DFAC_SCENE_ERROR_SAFE);
    CHECK(work.chan[2].k_line == 0);              /* K_LINE never toggled */
    CHECK(work.chan[2].k_48v == 0);               /* K_48V=0 was committed */
    CHECK(work.chan[2].muted == 1);               /* stays muted */
    n_at_loss = g_hal_n;
    tick_to(1500);
    CHECK(g_hal_n == n_at_loss);                  /* relays frozen */

    seqN = scene_cmd(2, 1, 0, 0, 20, 3, 1500, 0); /* new cmd while lost */
    idxN = find_scene_tx(seqN);
    CHECK(g_res.status == DFAC_ST_LINK_LOST);     /* NACK, not executed */
    CHECK(g_hal_n == n_at_loss);

    hb(2000);                                     /* heartbeat resumes */
    CHECK(find_evt(DFAC_EVT_LINK_RECOVERED, 0xFFFFFFFFu) >= 0);
    CHECK(dfac_link_state(&work) == DFAC_LINK_UP);

    rn = retry_frame(idx2, rf);                   /* retry interrupted seq */
    g_now = 2010;
    CHECK(dfac_rx(&work, rf, rn, g_now, &g_res) == DFAC_ST_RESUMED);
    tick_to(2100);
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    CHECK(work.chan[2].k_line == 1 && work.chan[2].gain_db_x10 == 10 &&
          work.chan[2].muted == 0);
    for (i = 0; i < g_hal_n; i++) {
        if (g_hal[i].kind == 1 && g_hal[i].kl == 1) {
            kl_writes++;
        }
    }
    CHECK(kl_writes == 1);                        /* no double toggle */
    /* resume skipped the already-done discharge: fade 15 ms then relay */
    CHECK(g_hal[n_at_loss].kind == 3 && g_hal[n_at_loss].t == 2010);
    CHECK(g_hal[n_at_loss + 1].kind == 1 && g_hal[n_at_loss + 1].kl == 1 &&
          g_hal[n_at_loss + 1].t == 2025);
    CHECK(g_hal[n_at_loss + 1].t - g_hal[n_at_loss].t == 15);

    /* the NACKed command was never dedup-committed: retry now executes */
    g_now = 2100;
    deliver_work(idxN);
    CHECK(g_res.status == DFAC_OK);
    tick_to(2200);
    CHECK(work.chan[2].gain_db_x10 == 20);
    check_no_interlock_violation();
    printf("  link-loss freeze + heartbeat recovery + idempotent resume: ok\n");
}

static void test_epoch_busy(void)
{
    uint32_t seqB;
    int idxB;

    reset_all();
    hb(0);
    (void)scene_cmd(1, 0, 1, 0, 400, 10, 10, 1);
    seqB = scene_cmd(1, 0, 1, 0, 500, 11, 12, 0); /* sequencer busy */
    idxB = find_scene_tx(seqB);
    CHECK(g_res.status == DFAC_ERR_BUSY);
    CHECK(find_reply(seqB, (uint8_t)DFAC_MSG_NACK) >= 0);
    tick_to(200);
    (void)scene_cmd(1, 0, 0, 0, 0, 9, 205, 0);    /* stale epoch */
    CHECK(g_res.status == DFAC_ST_STALE_EPOCH);
    g_now = 210;
    deliver_work(idxB);                           /* BUSY retry now runs */
    CHECK(g_res.status == DFAC_OK);
    tick_to(400);
    CHECK(work.chan[1].gain_db_x10 == 500);
    printf("  BUSY NACK retriable + stale-epoch rejection: ok\n");
}

static void test_seq_wrap(void)
{
    uint8_t pl[DFAC_PARAM_BYTES], f[DFAC_MAX_FRAME];
    size_t n = 0;
    int i, params = 0;
    const uint32_t seqs[3] = { 0xFFFFFFFEu, 0xFFFFFFFFu, 0x00000000u };

    reset_all();
    hb(0);
    pl[0] = 0; pl[1] = 1; pl[2] = 0; pl[3] = 0;
    pl[4] = 0; pl[5] = 0; pl[6] = 0; pl[7] = 100;
    for (i = 0; i < 3; i++) {
        CHECK(dfac_encode(1, 0x09, seqs[i], 1, 2, pl, 8, f, sizeof(f), &n)
              == DFAC_OK);
        g_now = (uint32_t)(10 + i);
        CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_OK);
    }
    CHECK(dfac_encode(1, 0x0B, 0xFFFFFFFFu, 1, 2, pl, 8, f, sizeof(f), &n)
          == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ST_DUPLICATE);
    CHECK(dfac_encode(1, 0x09, 0xFFFFFFFDu, 1, 2, pl, 8, f, sizeof(f), &n)
          == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ST_STALE);
    for (i = 0; i < g_evt_n; i++) {
        if (g_evt[i].type == DFAC_EVT_PARAM) {
            params++;
        }
    }
    CHECK(params == 3);                           /* executed exactly 3x */
    printf("  u32 sequence wraparound dedup (FE->FF->00): ok\n");
}

static void test_clamps(void)
{
    dfac_config_t cfg;
    dfac_hal_t hal;

    g_now = 0; g_hal_n = 0; g_tx_n = 0; g_evt_n = 0;
    g_hal_fail = 0; g_drop_ack = 0;
    memset(&hal, 0, sizeof(hal));
    hal.relay_write = hal_relay;
    hal.gain_write = hal_gain;
    hal.mute = hal_mute;
    dfac_config_default(&cfg);
    cfg.fade_down_ms = 1; cfg.fade_up_ms = 1;
    cfg.discharge_ms = 50; cfg.relay_settle_ms = 2;
    cfg.heartbeat_timeout_ms = 10;
    CHECK(dfac_init(&ctrl, 1, NULL, NULL, fake_send, NULL, fake_event,
                    NULL) == DFAC_OK);
    CHECK(dfac_init(&work, 2, &cfg, &hal, fake_send, NULL, fake_event,
                    NULL) == DFAC_OK);
    CHECK(work.cfg.fade_down_ms == 10 && work.cfg.fade_up_ms == 10);
    CHECK(work.cfg.discharge_ms == 200 && work.cfg.relay_settle_ms == 10);
    CHECK(work.cfg.heartbeat_timeout_ms == 100);
    /* Restore a long watchdog for the timing run below (the 100 ms clamp
     * was verified above; keeping it would trip LINK_LOST mid-discharge). */
    work.cfg.heartbeat_timeout_ms = 1000u;
    hb(0);
    (void)scene_cmd(0, 0, 1, 0, 400, 1, 0, 1);
    tick_to(100);
    (void)scene_cmd(0, 1, 0, 0, 10, 2, 200, 1);
    tick_to(500);
    CHECK(g_hal[4].kind == 3 && g_hal[4].t == 200);
    CHECK(g_hal[5].kind == 1 && g_hal[5].k48 == 0 && g_hal[5].t == 210);
    CHECK(g_hal[6].kind == 1 && g_hal[6].kl == 1 && g_hal[6].t == 410);
    CHECK(g_hal[7].kind == 2 && g_hal[7].t == 420);
    CHECK(g_hal[6].t - g_hal[5].t == 200);        /* floor honored */
    CHECK(g_hal[7].t - g_hal[6].t == 10);
    printf("  config clamped to docs/08 floors (10/200/10 ms): ok\n");
}

static void test_hw_fault_resume(void)
{
    uint32_t seq;
    int idx;
    uint8_t rf[DFAC_MAX_FRAME];
    size_t rn;

    reset_all();
    hb(0);
    g_hal_fail = 1;
    seq = scene_cmd(4, 0, 1, 0, 400, 1, 10, 1);
    idx = find_scene_tx(seq);
    tick_to(30);                                  /* relay_write fails at 25 */
    CHECK(work.scene.phase == DFAC_SCENE_ERROR_SAFE);
    CHECK(find_evt(DFAC_EVT_SCENE_ABORTED, seq) >= 0);
    g_hal_fail = 0;
    rn = retry_frame(idx, rf);
    g_now = 60;
    CHECK(dfac_rx(&work, rf, rn, g_now, &g_res) == DFAC_ST_RESUMED);
    tick_to(200);
    CHECK(work.scene.phase == DFAC_SCENE_IDLE);
    CHECK(work.chan[4].gain_db_x10 == 400);
    printf("  HAL fault -> ERROR_SAFE -> retry resume: ok\n");
}

static void test_misc_gates(void)
{
    uint8_t pl[DFAC_SCENE_BYTES], f[DFAC_MAX_FRAME];
    size_t n = 0;
    uint32_t seq;
    int i;
    dfac_scene_t s;

    reset_all();
    hb(0);
    /* TX queue depth */
    for (i = 0; i < (int)DFAC_TX_QUEUE_DEPTH; i++) {
        CHECK(dfac_tx_enqueue(&ctrl, 1, DFAC_FLAG_CRC16, 2, f, 0, 0, &seq)
              == DFAC_OK);
    }
    CHECK(dfac_tx_enqueue(&ctrl, 1, DFAC_FLAG_CRC16, 2, f, 0, 0, &seq)
          == DFAC_ERR_NO_SPACE);

    reset_all();
    hb(0);
    s.channel = 3; s.k_line = 1; s.k_48v = 0; s.k_xfmr_sel = 0;
    s.preamp_gain_db_x10 = 10; s.epoch_id = 7;
    CHECK(dfac_scene_pack(&s, pl) == DFAC_OK);
    /* wrong destination / own loopback */
    CHECK(dfac_encode(3, 0x09, 50, 1, 3, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ST_IGNORED);
    CHECK(dfac_encode(3, 0x09, 51, 2, 2, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ST_IGNORED);
    /* SCENE without REQ_ACK is refused */
    CHECK(dfac_encode(3, 0x08, 52, 1, 2, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ST_PROTO);
    /* payload range gates */
    pl[0] = 16;                                   /* channel out of range */
    CHECK(dfac_encode(3, 0x09, 53, 1, 2, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ERR_PARAM);
    pl[0] = 3; pl[3] = 3;                         /* xfmr_sel out of range */
    CHECK(dfac_encode(3, 0x09, 54, 1, 2, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ERR_PARAM);
    pl[3] = 0; pl[4] = 0x02; pl[5] = 0xBC;        /* gain 700 > 650 */
    CHECK(dfac_encode(3, 0x09, 55, 1, 2, pl, 10, f, sizeof(f), &n) == DFAC_OK);
    CHECK(dfac_rx(&work, f, n, g_now, &g_res) == DFAC_ERR_PARAM);
    /* no-op scene: same target twice, second is NOOP without mute */
    reset_all();
    hb(0);
    (void)scene_cmd(6, 0, 1, 0, 400, 1, 0, 1);
    tick_to(100);
    {
        int n0 = g_hal_n;
        (void)scene_cmd(6, 0, 1, 0, 400, 1, 120, 1);
        CHECK(g_res.status == DFAC_ST_NOOP);
        CHECK(g_hal_n == n0);
    }
    printf("  queue-full / dst filter / no-REQ_ACK / range / NOOP gates: ok\n");
}

/* ------------------------------------------------------------------ */
/* Python interop modes (tools/test_stack_dfac_c_interop.py)           */
/* ------------------------------------------------------------------ */
/* Payload fields interpreted per message type:
 *   HEARTBEAT   b0=role b1=state x0=boot_id x1=epoch
 *   PARAM_*     x0=param_id b0=src_id v=value(i32)
 *   SCENE_RELAY b0=ch b1=k_line b2=k_48v b3=k_xfmr_sel v=gain x1=epoch
 *   METER_TELEM b0=ch b1=flags v=rms w=peak x0=clips
 *   ACK/NACK    x0=ack_seq b0=status b1=orig_type
 * Mirrors VECTORS in tools/test_stack_dfac_c_interop.py. */
typedef struct {
    const char *name;
    uint8_t  type;
    uint8_t  flags;
    uint32_t seq;
    uint8_t  src;
    uint8_t  dst;
    uint8_t  b0, b1, b2, b3;
    int32_t  v, w;
    uint32_t x0, x1;
    uint8_t  no_payload;
} interop_vec_t;

static const interop_vec_t VEC[] = {
    { "hb_master_crc", 0, 0x08, 1u, 1, 2,
      0, 1, 0, 0, 0, 0, 42u, 7u, 0 },
    { "hb_worker_nocrc", 0, 0x00, 0u, 2, 0xFF,
      1, 0, 0, 0, 0, 0, 0u, 0u, 0 },
    { "hb_fallback_retry", 0, 0x0F, 0xFFFFFFFFu, 3, 1,
      1, 2, 0, 0, 0, 0, 0xFFFFFFFFu, 0xFFFFFFFFu, 0 },
    { "hb_reqack_nocrc", 0, 0x01, 2u, 1, 2,
      0, 3, 0, 0, 0, 0, 1u, 0xFFFFFFFFu, 0 },
    { "param_set_crc", 1, 0x09, 0x12345678u, 1, 2,
      5, 0, 0, 0, -123456, 0, 0x1234u, 0u, 0 },
    { "param_sync_nocrc", 2, 0x01, 0u, 1, 0xFF,
      7, 0, 0, 0, 2147483647, 0, 0xFFFFu, 0u, 0 },
    { "param_set_retry_min", 1, 0x0B, 0xFFFFFFFFu, 4, 2,
      0, 0, 0, 0, (-2147483647 - 1), 0, 0u, 0u, 0 },
    { "scene_golden_crc", 3, 0x09, 101u, 1, 2,
      3, 1, 0, 0, 10, 0, 0u, 7u, 0 },
    { "scene_gain_min_nocrc", 3, 0x01, 0u, 1, 2,
      0, 0, 0, 2, DFAC_GAIN_MIN_X10, 0, 0u, 0u, 0 },
    { "scene_gain_max_crc", 3, 0x0B, 0xFFFFFFFFu, 7, 0xFF,
      15, 1, 0, 1, DFAC_GAIN_MAX_X10, 0, 0u, 0xFFFFFFFFu, 0 },
    { "scene_interlock_req", 3, 0x0D, 0xFFFFFFFEu, 2, 3,
      5, 1, 1, 2, 0, 0, 0u, 1u, 0 },
    { "meter_crc", 4, 0x08, 0x12345678u, 2, 1,
      9, 1, 0, 0, -235, -120, 7u, 0u, 0 },
    { "meter_nocrc_extremes", 4, 0x04, 0xFFFFFFFFu, 2, 0xFF,
      15, 0xFF, 0, 0, -32768, 32767, 0xFFFFu, 0u, 0 },
    { "ack_golden_crc", 5, 0x08, 5u, 2, 1,
      0, 3, 0, 0, 0, 0, 101u, 0u, 0 },
    { "nack_interlock_nocrc", 6, 0x02, 0u, 2, 1,
      15, 3, 0, 0, 0, 0, 0xFFFFFFFFu, 0u, 0 },
    { "ack_retry_crc", 5, 0x0B, 0xFFFFFFFFu, 3, 4,
      13, 1, 0, 0, 0, 0, 0u, 0u, 0 },
    { "ack_empty_nocrc", 5, 0x00, 7u, 2, 1,
      0, 0, 0, 0, 0, 0, 0u, 0u, 1 }
};
#define VEC_N ((int)(sizeof(VEC) / sizeof(VEC[0])))

/* Exact names of the STATUS table in tools/dfac_codec.py. */
static const char *dfac_status_name(dfac_status_t st)
{
    switch (st) {
    case DFAC_OK:             return "OK";
    case DFAC_ERR_NULL:       return "ERR_NULL";
    case DFAC_ERR_BOUNDS:     return "ERR_BOUNDS";
    case DFAC_ERR_MAGIC:      return "ERR_MAGIC";
    case DFAC_ERR_VERSION:    return "ERR_VERSION";
    case DFAC_ERR_TYPE:       return "ERR_TYPE";
    case DFAC_ERR_FLAGS:      return "ERR_FLAGS";
    case DFAC_ERR_LENGTH:     return "ERR_LENGTH";
    case DFAC_ERR_CRC:        return "ERR_CRC";
    case DFAC_ERR_PARAM:      return "ERR_PARAM";
    case DFAC_ERR_BUSY:       return "ERR_BUSY";
    case DFAC_ERR_NO_SPACE:   return "ERR_NO_SPACE";
    case DFAC_ERR_HW:         return "ERR_HW";
    case DFAC_ST_DUPLICATE:   return "ST_DUPLICATE";
    case DFAC_ST_STALE:       return "ST_STALE";
    case DFAC_ST_INTERLOCK:   return "ST_INTERLOCK";
    case DFAC_ST_LINK_LOST:   return "ST_LINK_LOST";
    case DFAC_ST_STALE_EPOCH: return "ST_STALE_EPOCH";
    case DFAC_ST_IGNORED:     return "ST_IGNORED";
    case DFAC_ST_RESUMED:     return "ST_RESUMED";
    case DFAC_ST_PROTO:       return "ST_PROTO";
    case DFAC_ST_NOOP:        return "ST_NOOP";
    default:                  return "UNKNOWN";
    }
}

static void wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFFu);
}

static uint16_t vec_payload(const interop_vec_t *e, uint8_t *pl)
{
    if (e->no_payload != 0u) {
        return 0u;
    }
    switch (e->type) {
    case DFAC_MSG_HEARTBEAT:
        pl[0] = e->b0;
        pl[1] = e->b1;
        wr32(pl + 2, e->x0);
        wr32(pl + 6, e->x1);
        return DFAC_HEARTBEAT_BYTES;
    case DFAC_MSG_PARAM_SET:
    case DFAC_MSG_PARAM_SYNC:
        wr16(pl, (uint16_t)e->x0);
        pl[2] = e->b0;
        pl[3] = 0u;
        wr32(pl + 4, (uint32_t)e->v);
        return DFAC_PARAM_BYTES;
    case DFAC_MSG_SCENE_RELAY: {
        dfac_scene_t s;
        s.channel = e->b0;
        s.k_line = e->b1;
        s.k_48v = e->b2;
        s.k_xfmr_sel = e->b3;
        s.preamp_gain_db_x10 = (int16_t)e->v;
        s.epoch_id = e->x1;
        CHECK(dfac_scene_pack(&s, pl) == DFAC_OK);
        return DFAC_SCENE_BYTES;
    }
    case DFAC_MSG_METER_TELEM:
        pl[0] = e->b0;
        pl[1] = e->b1;
        wr16(pl + 2, (uint16_t)e->v);
        wr16(pl + 4, (uint16_t)e->w);
        wr16(pl + 6, (uint16_t)e->x0);
        return DFAC_METER_BYTES;
    default:                    /* ACK / NACK */
        wr32(pl, e->x0);
        pl[4] = e->b0;
        pl[5] = e->b1;
        return DFAC_ACK_BYTES;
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
    uint8_t pl[DFAC_MAX_PAYLOAD], frame[DFAC_MAX_FRAME];
    size_t n = 0;
    int i;

    for (i = 0; i < VEC_N; i++) {
        const interop_vec_t *e = &VEC[i];
        uint16_t plen = vec_payload(e, pl);
        if (dfac_encode(e->type, e->flags, e->seq, e->src, e->dst, pl, plen,
                        frame, sizeof(frame), &n) != DFAC_OK) {
            fprintf(stderr, "emit encode failed: %s\n", e->name);
            return 2;
        }
        printf("%s ", e->name);
        print_hex(frame, n);
        printf("\n");
    }
    return 0;
}

static int decode_mode(void)
{
    /* ASSUMPTION: 512 B frame / 1024 char line caps bound the interop
     * harness only; valid v1 frames are <= DFAC_MAX_FRAME (78 B) and the
     * malformed matrix stays far below these caps. */
    char line[1024];
    uint8_t buf[512], re[DFAC_MAX_FRAME];
    dfac_header_t h;
    const uint8_t *pl;
    dfac_status_t st;
    size_t n, rn;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        char *p = line;
        n = 0;
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        while (p[0] != '\0' && p[0] != '\n' && p[0] != '\r') {
            int hi = hex_nib(p[0]);
            int lo = hex_nib(p[1]);
            if (hi < 0 || lo < 0 || n >= sizeof(buf)) {
                fprintf(stderr, "bad hex input\n");
                return 2;
            }
            buf[n++] = (uint8_t)((hi << 4) | lo);
            p += 2;
        }
        pl = NULL;
        st = dfac_decode(buf, n, &h, &pl);
        if (st != DFAC_OK) {
            printf("ERR %s\n", dfac_status_name(st));
            continue;
        }
        printf("OK %u %u %lu %u %u %u %u ",
               (unsigned)h.type, (unsigned)h.flags, (unsigned long)h.seq,
               (unsigned)h.src_unit, (unsigned)h.dst_unit,
               (unsigned)h.payload_len, (unsigned)h.crc_present);
        if (h.payload_len != 0u) {
            print_hex(pl, h.payload_len);
        } else {
            printf("-");
        }
        rn = 0;
        st = dfac_encode(h.type, h.flags, h.seq, h.src_unit, h.dst_unit,
                         pl, h.payload_len, re, sizeof(re), &rn);
        if (st != DFAC_OK) {
            fprintf(stderr, "re-encode failed: %s\n", dfac_status_name(st));
            return 2;
        }
        printf(" ");
        print_hex(re, rn);
        printf("\n");
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--emit-hex") == 0) {
        return emit_vectors();
    }
    if (argc == 2 && strcmp(argv[1], "--decode-hex") == 0) {
        return decode_mode();
    }
    if (argc != 1) {
        fprintf(stderr, "usage: %s [--emit-hex | --decode-hex]\n", argv[0]);
        return 2;
    }
    printf("TEST_STACK_DFAC: host unit tests (GAP-05)\n");
    test_codec_roundtrip();
    test_golden_vectors();
    test_malformed();
    test_interlock();
    test_timing_full();
    test_coarse_tick();
    test_idempotent_retry();
    test_retry_backoff();
    test_ack_stops_retry();
    test_link_loss_freeze_resume();
    test_epoch_busy();
    test_seq_wrap();
    test_clamps();
    test_hw_fault_resume();
    test_misc_gates();
    printf("TEST_STACK_DFAC: PASS\n");
    return 0;
}
