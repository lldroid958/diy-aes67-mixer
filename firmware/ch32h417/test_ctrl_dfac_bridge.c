/*
 * test_ctrl_dfac_bridge.c - host unit tests for ctrl_dfac_bridge.{h,c}.
 *
 * Build & run:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/ctrl_surface_map.c \
 *     firmware/ch32h417/stack_dfac.c firmware/ch32h417/ctrl_dfac_bridge.c \
 *     firmware/ch32h417/test_ctrl_dfac_bridge.c -o build/test_ctrl_dfac_bridge.exe -lm
 *   ./build/test_ctrl_dfac_bridge.exe
 */
#include "ctrl_dfac_bridge.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_CTRL_DFAC_BRIDGE: FAIL %s:%d: %s\n", __FILE__,      \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t frame[DFAC_MAX_FRAME];
    size_t  len;
    uint8_t dst;
    unsigned count;
} cap_pkt_t;

typedef struct {
    cap_pkt_t pkts[8];
    unsigned  n;
} cap_bus_t;

static int cap_send(void *user, const uint8_t *frame, size_t len, uint8_t dst)
{
    cap_bus_t *b = (cap_bus_t *)user;
    if (b->n < 8u && len <= DFAC_MAX_FRAME) {
        memcpy(b->pkts[b->n].frame, frame, len);
        b->pkts[b->n].len = len;
        b->pkts[b->n].dst = dst;
        b->pkts[b->n].count = b->n;
        b->n++;
    }
    return 0;
}

typedef struct {
    dfac_ctx_t *unit_a;
    cdfac_ctx_t *bridge;
    unsigned param_events;
    uint16_t last_param_id;
    uint32_t last_param_val;
    unsigned scene_applied;
} test_env_t;

static void on_evt_a(void *user, const dfac_event_t *evt)
{
    test_env_t *e = (test_env_t *)user;
    cdfac_on_dfac_event(e->bridge, evt);
}

static void on_evt_b(void *user, const dfac_event_t *evt)
{
    test_env_t *e = (test_env_t *)user;
    if (evt->type == DFAC_EVT_PARAM && evt->payload != NULL &&
        evt->payload_len == DFAC_PARAM_BYTES) {
        e->param_events++;
        e->last_param_id = (uint16_t)(((uint16_t)evt->payload[0] << 8) |
                                      (uint16_t)evt->payload[1]);
        e->last_param_val = ((uint32_t)evt->payload[4] << 24) |
                            ((uint32_t)evt->payload[5] << 16) |
                            ((uint32_t)evt->payload[6] << 8) |
                            (uint32_t)evt->payload[7];
    } else if (evt->type == DFAC_EVT_SCENE_APPLIED) {
        e->scene_applied++;
    }
}

static void setup_pair(dfac_ctx_t *ua, dfac_ctx_t *ub, cdfac_ctx_t *br,
                       cap_bus_t *bus_a, cap_bus_t *bus_b, test_env_t *env)
{
    dfac_rx_result_t res;
    memset(bus_a, 0, sizeof(*bus_a));
    memset(bus_b, 0, sizeof(*bus_b));
    memset(env, 0, sizeof(*env));
    env->unit_a = ua;
    env->bridge = br;

    CHECK(dfac_init(ua, 0u, NULL, NULL, cap_send, bus_a, on_evt_a, env) == DFAC_OK);
    CHECK(dfac_init(ub, 1u, NULL, NULL, cap_send, bus_b, on_evt_b, env) == DFAC_OK);
    CHECK(cdfac_init(br, ua, 1u) == CDFAC_OK);

    /* Bring link UP on both units with mutual heartbeats. */
    CHECK(dfac_send_heartbeat(ua, 1u, DFAC_ROLE_MASTER, DFAC_HB_PTP_LOCK,
                              100u, 1u, 10u) == DFAC_OK);
    CHECK(bus_a->n == 1u);
    CHECK(dfac_rx(ub, bus_a->pkts[0].frame, bus_a->pkts[0].len, 10u, &res) == DFAC_OK);
    CHECK(dfac_link_state(ub) == DFAC_LINK_UP);

    CHECK(dfac_send_heartbeat(ub, 0u, DFAC_ROLE_WORKER, DFAC_HB_PTP_LOCK,
                              200u, 1u, 10u) == DFAC_OK);
    CHECK(bus_b->n == 1u);
    CHECK(dfac_rx(ua, bus_b->pkts[0].frame, bus_b->pkts[0].len, 10u, &res) == DFAC_OK);
    CHECK(dfac_link_state(ua) == DFAC_LINK_UP);

    bus_a->n = 0u;
    bus_b->n = 0u;
}

static void test_phase_labels(void)
{
    unsigned ord = 99u;
    dfac_ctx_t ua;
    cdfac_ctx_t br;
    CHECK(dfac_init(&ua, 0u, NULL, NULL, NULL, NULL, NULL, NULL) == DFAC_OK);
    CHECK(cdfac_init(&br, &ua, 1u) == CDFAC_OK);

    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_FADE_DOWN, &ord) == CDFAC_OK && ord == 0u);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_PHANTOM_DISCHARGE, &ord) == CDFAC_OK && ord == 2u);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_RELAY_SETTLE, &ord) == CDFAC_OK && ord == 4u);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_APPLY_GAIN, &ord) == CDFAC_OK && ord == 5u);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_FADE_UP, &ord) == CDFAC_OK && ord == 6u);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_IDLE, &ord) == CDFAC_ERR_ARG);
    CHECK(cdfac_phase_to_csm_afe_ord(DFAC_SCENE_ERROR_SAFE, &ord) == CDFAC_ERR_ARG);

    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_IDLE), "UNCONFIRMED") == 0);
    br.ch[0].confirm_state = CDFAC_PENDING_ACK;
    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_IDLE), "PENDING") == 0);
    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_PHANTOM_DISCHARGE), "DISCHARGING") == 0);
    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_RELAY_SETTLE), "SETTLING") == 0);
    br.ch[0].confirm_state = CDFAC_CONFIRMED;
    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_IDLE), "CONFIRMED") == 0);
    br.ch[0].confirm_state = CDFAC_ERROR_SAFE;
    CHECK(strcmp(cdfac_ui_state_label(&br, 0u, DFAC_SCENE_FADE_DOWN), "ERROR_SAFE") == 0);
    printf("  phase mapping and UI state labels: ok\n");
}

static void test_interlock_and_xfmr_scope(void)
{
    dfac_ctx_t ua, ub;
    cdfac_ctx_t br;
    cap_bus_t bus_a, bus_b;
    test_env_t env;
    uint32_t seq = 0u;

    setup_pair(&ua, &ub, &br, &bus_a, &bus_b, &env);

    /* pad_in (1) + 48V on (1) must be rejected with no wire packet emitted. */
    CHECK(cdfac_request_remote_afe(&br, 0u, 1u, 1u, 0u, 10.0, 2u, 20u, &seq)
          == CDFAC_ERR_INTERLOCK);
    CHECK(bus_a.n == 0u);
    CHECK(br.ch[0].confirm_state == CDFAC_UNCONFIRMED);

    /* XFMR (1 or 2) rejected on channels 5..16 (index 4..15). */
    CHECK(cdfac_request_remote_afe(&br, 4u, 0u, 0u, 1u, 10.0, 2u, 20u, &seq)
          == CDFAC_ERR_CSM);
    CHECK(cdfac_request_remote_afe(&br, 15u, 0u, 0u, 2u, 10.0, 2u, 20u, &seq)
          == CDFAC_ERR_CSM);
    CHECK(bus_a.n == 0u);

    /* Ch 1..4 (index 0..3) allows XFMR. */
    CHECK(cdfac_request_remote_afe(&br, 3u, 0u, 1u, 1u, 10.0, 2u, 20u, &seq)
          == CDFAC_OK);
    CHECK(bus_a.n == 1u);
    CHECK(br.ch[3].confirm_state == CDFAC_PENDING_ACK);
    CHECK(br.ch[3].pending_scene.preamp_gain_db_x10 == 100);
    /* Second concurrent request on same channel must return BUSY. */
    CHECK(cdfac_request_remote_afe(&br, 3u, 0u, 0u, 0u, 1.0, 3u, 25u, &seq)
          == CDFAC_ERR_BUSY);
    printf("  interlock, Ch1-4 XFMR scope, and busy guard: ok\n");
}

static void test_scene_roundtrip_and_ack(void)
{
    dfac_ctx_t ua, ub;
    cdfac_ctx_t br;
    cap_bus_t bus_a, bus_b;
    test_env_t env;
    dfac_rx_result_t res;
    dfac_header_t hdr;
    const uint8_t *pl = NULL;
    uint32_t seq = 0u;

    setup_pair(&ua, &ub, &br, &bus_a, &bus_b, &env);

    /* 11.4 dB snaps on the 3 dB grid (-8 + 6*3 = 10.0 dB -> 100 x10). */
    CHECK(cdfac_request_remote_afe(&br, 1u, 0u, 1u, 1u, 11.4, 5u, 50u, &seq)
          == CDFAC_OK);
    CHECK(bus_a.n == 1u);
    CHECK(dfac_decode(bus_a.pkts[0].frame, bus_a.pkts[0].len, &hdr, &pl) == DFAC_OK);
    CHECK(hdr.type == (uint8_t)DFAC_MSG_SCENE_RELAY);
    CHECK((hdr.flags & (DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16)) ==
          (DFAC_FLAG_REQ_ACK | DFAC_FLAG_CRC16));

    /* Unit B accepts SCENE_RELAY and emits ACK. */
    CHECK(dfac_rx(&ub, bus_a.pkts[0].frame, bus_a.pkts[0].len, 50u, &res) == DFAC_OK);
    CHECK(res.replied == 1u && bus_b.n == 1u);

    /* Deliver ACK back to Unit A -> on_evt_a updates bridge -> CONFIRMED. */
    CHECK(dfac_rx(&ua, bus_b.pkts[0].frame, bus_b.pkts[0].len, 55u, &res) == DFAC_OK);
    CHECK(br.ch[1].confirm_state == CDFAC_CONFIRMED);
    CHECK(br.ch[1].has_pending == 0u);
    CHECK(br.ch[1].committed.k_48v == 1u);
    CHECK(br.ch[1].committed.k_xfmr_sel == 1u);
    CHECK(br.ch[1].committed.preamp_gain_db_x10 == 100);
    CHECK(br.ch[1].committed.epoch_id == 5u);
    CHECK(strcmp(cdfac_ui_state_label(&br, 1u, DFAC_SCENE_IDLE), "CONFIRMED") == 0);
    printf("  Unit A -> Unit B SCENE_RELAY ACK confirmation: ok\n");
}

static void test_nack_exhaustion_and_link_lost(void)
{
    dfac_ctx_t ua, ub;
    cdfac_ctx_t br;
    cap_bus_t bus_a, bus_b;
    test_env_t env;
    uint32_t seq0 = 0u, seq1 = 0u, seq2 = 0u;

    setup_pair(&ua, &ub, &br, &bus_a, &bus_b, &env);

    /* Channel 0: NACK -> ERROR_SAFE */
    CHECK(cdfac_request_remote_afe(&br, 0u, 0u, 0u, 0u, 1.0, 2u, 20u, &seq0) == CDFAC_OK);
    CHECK(cdfac_on_ack_or_nack(&br, (uint8_t)DFAC_MSG_NACK, seq0, DFAC_ERR_BUSY) == CDFAC_OK);
    CHECK(br.ch[0].confirm_state == CDFAC_ERROR_SAFE);

    /* Channel 1: TX exhaustion -> ERROR_SAFE */
    CHECK(cdfac_request_remote_afe(&br, 1u, 0u, 0u, 0u, 1.0, 3u, 20u, &seq1) == CDFAC_OK);
    cdfac_on_tx_exhausted(&br, seq1);
    CHECK(br.ch[1].confirm_state == CDFAC_ERROR_SAFE);
    CHECK(br.ch[1].has_pending == 0u);

    /* Channel 2: CONFIRMED -> link loss demotes to UNCONFIRMED */
    CHECK(cdfac_request_remote_afe(&br, 2u, 0u, 0u, 0u, 1.0, 4u, 20u, &seq2) == CDFAC_OK);
    CHECK(cdfac_on_ack_or_nack(&br, (uint8_t)DFAC_MSG_ACK, seq2, DFAC_OK) == CDFAC_OK);
    CHECK(br.ch[2].confirm_state == CDFAC_CONFIRMED);

    cdfac_on_link_lost(&br);
    CHECK(br.ch[0].confirm_state == CDFAC_ERROR_SAFE);  /* preserved */
    CHECK(br.ch[1].confirm_state == CDFAC_ERROR_SAFE);  /* preserved */
    CHECK(br.ch[2].confirm_state == CDFAC_UNCONFIRMED); /* demoted */
    printf("  NACK, TX exhaustion ERROR_SAFE, and link-loss demotion: ok\n");
}

static void test_send_remote_param(void)
{
    dfac_ctx_t ua, ub;
    cdfac_ctx_t br;
    cap_bus_t bus_a, bus_b;
    test_env_t env;
    dfac_rx_result_t res;
    uint32_t seq = 0u;
    double applied = 0.0;

    setup_pair(&ua, &ub, &br, &bus_a, &bus_b, &env);

    /* comp.threshold_db (-12.3 -> -12.5 -> -125000 = 0xFFFE17B8). */
    CHECK(cdfac_send_remote_param(&br, "comp.threshold_db",
                                  CSM_SCOPE_CHANNEL_STRIP, 3u, 0u, -12.3,
                                  30u, &seq, &applied) == CDFAC_OK);
    CHECK(applied == -12.5);
    CHECK(bus_a.n == 1u);
    CHECK(dfac_rx(&ub, bus_a.pkts[0].frame, bus_a.pkts[0].len, 30u, &res) == DFAC_OK);
    CHECK(env.param_events == 1u);
    CHECK(env.last_param_id == 0x0301u);
    CHECK(env.last_param_val == 0xFFFE17B8u);

    /* Unknown / uncontracted param must fail without emitting a frame. */
    CHECK(cdfac_send_remote_param(&br, "no.such.param",
                                  CSM_SCOPE_CHANNEL_STRIP, 1u, 0u, 0.0,
                                  35u, &seq, &applied) == CDFAC_ERR_CSM);
    CHECK(cdfac_send_remote_param(&br, "in.digital_trim_db",
                                  CSM_SCOPE_CHANNEL_STRIP, 1u, 0u, 0.0,
                                  35u, &seq, &applied) == CDFAC_ERR_CSM);
    CHECK(bus_a.n == 1u);
    printf("  remote PARAM_SET encode & Unit B round-trip: ok\n");
}

int main(void)
{
    printf("test_ctrl_dfac_bridge:\n");
    test_phase_labels();
    test_interlock_and_xfmr_scope();
    test_scene_roundtrip_and_ack();
    test_nack_exhaustion_and_link_lost();
    test_send_remote_param();
    printf("TEST_CTRL_DFAC_BRIDGE: PASS\n");
    return 0;
}
