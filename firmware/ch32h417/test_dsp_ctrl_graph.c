/*
 * test_dsp_ctrl_graph.c - host unit tests for ECO-005 / GAP-20 DSP Control Graph
 *                         & External Control Surface Protocol v1.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/dsp_ctrl_graph.c \
 *     firmware/ch32h417/test_dsp_ctrl_graph.c -o build/test_dsp_ctrl_graph -lm
 *
 * Prints "TEST_DSP_CTRL_GRAPH: PASS" only if every assertion passes.
 */
#include "dsp_ctrl_graph.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_DSP_CTRL_GRAPH: FAIL %s:%d: %s\n", __FILE__,        \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

static void test_v1_fixed_order_and_phase2_reorder(void)
{
    dcg_ctx_t ctx;
    dcg_caps_t v1 = dcg_caps_v1_pilot();
    dcg_caps_t p2 = dcg_caps_phase2_default();
    dcg_block_t comp_before_eq[3] = {
        {DCG_BLK_COMP, 0u}, {DCG_BLK_EQ, 0u}, {DCG_BLK_DELAY, 0u}
    };
    dcg_block_t eq_comp[2] = {
        {DCG_BLK_EQ, 0u}, {DCG_BLK_COMP, 0u}
    };
    dcg_block_t mid_insert[4] = {
        {DCG_BLK_EQ, 0u}, {DCG_BLK_INSERT, 3u}, {DCG_BLK_COMP, 0u}, {DCG_BLK_DELAY, 0u}
    };

    /* v1 pilot rejects reordering, allows EQ -> COMP */
    CHECK(dcg_init(&ctx, &v1) == DCG_OK);
    CHECK(dcg_set_strip_chain(&ctx, 0u, comp_before_eq, 3u) == DCG_ERR_FIXED_ORDER);
    CHECK(dcg_set_strip_chain(&ctx, 0u, eq_comp, 2u) == DCG_OK);
    CHECK(ctx.strips[0].chain_len == 2u);

    /* Phase 2 allows arbitrary order and mid-chain inserts, rejects slot reuse */
    CHECK(dcg_init(&ctx, &p2) == DCG_OK);
    CHECK(dcg_set_strip_chain(&ctx, 0u, comp_before_eq, 3u) == DCG_OK);
    CHECK(dcg_set_strip_chain(&ctx, 1u, mid_insert, 4u) == DCG_OK);
    CHECK(dcg_set_strip_chain(&ctx, 2u, mid_insert, 4u) == DCG_ERR_INSERT_IN_USE);
    printf("  v1 fixed_strip_order & Phase 2 reorder/insert ownership: ok\n");
}

static void test_cycle_detection(void)
{
    dcg_ctx_t ctx;
    dcg_caps_t p2 = dcg_caps_phase2_default();
    uint8_t bus0 = DCG_MAX_STRIPS + 0u;
    uint8_t bus1 = DCG_MAX_STRIPS + 1u;
    uint8_t bus2 = DCG_MAX_STRIPS + 2u;

    CHECK(dcg_init(&ctx, &p2) == DCG_OK);
    CHECK(dcg_set_route(&ctx, 0u, bus0, DCG_Q230_UNITY) == DCG_OK);
    CHECK(dcg_set_route(&ctx, bus0, bus1, DCG_Q230_UNITY) == DCG_OK);
    CHECK(dcg_set_route(&ctx, bus1, bus2, DCG_Q230_UNITY) == DCG_OK);

    /* Self-loop and 3-hop bus feedback loop must be rejected */
    CHECK(dcg_set_route(&ctx, bus0, bus0, DCG_Q230_UNITY) == DCG_ERR_CYCLE);
    CHECK(dcg_set_route(&ctx, bus2, bus0, DCG_Q230_UNITY) == DCG_ERR_CYCLE);
    CHECK(ctx.routes[bus2][bus0] == DCG_Q230_MUTE);

    /* Breaking bus1 -> bus2 allows bus2 -> bus0 */
    CHECK(dcg_set_route(&ctx, bus1, bus2, DCG_Q230_MUTE) == DCG_OK);
    CHECK(dcg_set_route(&ctx, bus2, bus0, DCG_Q230_UNITY) == DCG_OK);
    printf("  crossbar DAG DFS cycle rejection: ok\n");
}

static void test_pdc_and_iem_bypass(void)
{
    dcg_ctx_t ctx;
    dcg_caps_t p2 = dcg_caps_phase2_default();
    uint8_t foh_bus = DCG_MAX_STRIPS + 0u;
    uint8_t iem_bus = DCG_MAX_STRIPS + 1u;
    dcg_block_t with_vst3[4] = {
        {DCG_BLK_INSERT, 0u}, {DCG_BLK_EQ, 0u}, {DCG_BLK_COMP, 0u}, {DCG_BLK_DELAY, 0u}
    };

    CHECK(dcg_init(&ctx, &p2) == DCG_OK);
    CHECK(dcg_set_insert_latency(&ctx, 0u, 20u) == DCG_OK); /* GAP-11 20-sample VST3 */
    CHECK(dcg_set_strip_chain(&ctx, 0u, with_vst3, 4u) == DCG_OK);

    /* Strip 0 (22 smp) and Strip 1 (2 smp) feed FOH bus 0 => Strip 1 gets +20 smp PDC */
    CHECK(dcg_set_route(&ctx, 0u, foh_bus, DCG_Q230_UNITY) == DCG_OK);
    CHECK(dcg_set_route(&ctx, 1u, foh_bus, DCG_Q230_UNITY) == DCG_OK);
    CHECK(ctx.strips[0].total_latency_samples == 22u);
    CHECK(ctx.strips[1].total_latency_samples == 2u);
    CHECK(ctx.strips[0].pdc_delay_samples == 0u);
    CHECK(ctx.strips[1].pdc_delay_samples == 20u);

    /* Strip 2 feeds ONLY IEM bus 1 with PDC bypass => 0 PDC delay */
    CHECK(dcg_set_bus_pdc_bypass(&ctx, 1u, 1u) == DCG_OK);
    CHECK(dcg_set_route(&ctx, 2u, iem_bus, DCG_Q230_UNITY) == DCG_OK);
    CHECK(ctx.strips[2].pdc_delay_samples == 0u);
    printf("  PDC latency calculation & IEM bypass: ok\n");
}

static void test_stereo_link_pan_balance_and_scene(void)
{
    dcg_ctx_t ctx;
    dcg_scene_t snap;
    dcg_caps_t p2 = dcg_caps_phase2_default();
    uint8_t main_l = DCG_MAX_STRIPS + 0u;
    uint8_t main_r = DCG_MAX_STRIPS + 1u;
    dcg_block_t stereo_ins[4] = {
        {DCG_BLK_EQ, 0u}, {DCG_BLK_INSERT, 4u}, {DCG_BLK_COMP, 0u}, {DCG_BLK_DELAY, 0u}
    };

    CHECK(dcg_init(&ctx, &p2) == DCG_OK);

    /* Mono center pan (-3 dB constant power: cos(pi/4) = sin(pi/4) ~= 0.70710678) */
    CHECK(dcg_set_mono_pan_route(&ctx, 4u, main_l, main_r, 1.0, 0.0) == DCG_OK);
    CHECK(ctx.routes[4][main_l] == ctx.routes[4][main_r]);
    CHECK(fabs((double)ctx.routes[4][main_l] / (double)DCG_Q230_UNITY - 0.70710678) < 1e-6);

    /* Stereo link pair 0 (strips 0 & 1): even insert slot 4 -> L=4, R=5 */
    CHECK(dcg_set_stereo_link(&ctx, 0u, 1u) == DCG_OK);
    CHECK(dcg_set_strip_chain(&ctx, 0u, stereo_ins, 4u) == DCG_OK);
    CHECK(ctx.strips[0].chain[1].slot_id == 4u);
    CHECK(ctx.strips[1].chain[1].slot_id == 5u);

    /* Stereo balance +0.5 => L attenuated to 0.5, R stays unity */
    CHECK(dcg_set_stereo_balance_route(&ctx, 0u, main_l, main_r, 1.0, 0.5) == DCG_OK);
    CHECK(ctx.routes[0][main_l] == (DCG_Q230_UNITY / 2u));
    CHECK(ctx.routes[1][main_r] == DCG_Q230_UNITY);

    /* Save scene, mutate, recall, verify atomic restore & epoch increment */
    CHECK(dcg_scene_save(&ctx, &snap) == DCG_OK);
    uint16_t epoch_before = ctx.scene_epoch;
    CHECK(dcg_set_route(&ctx, 0u, main_l, DCG_Q230_MUTE) == DCG_OK);
    CHECK(ctx.routes[0][main_l] == DCG_Q230_MUTE);
    CHECK(dcg_scene_recall(&ctx, &snap) == DCG_OK);
    CHECK(ctx.routes[0][main_l] == (DCG_Q230_UNITY / 2u));
    CHECK(ctx.scene_epoch == (uint16_t)(epoch_before + 1u));
    printf("  stereo link, pan/balance lowering & scene save/recall: ok\n");
}

static void test_surface_protocol_v1(void)
{
    dcg_ctx_t ctx;
    dcg_caps_t v1 = dcg_caps_v1_pilot();
    uint8_t rx[DCG_SURF_MAX_FRAME], tx[DCG_SURF_MAX_FRAME];
    size_t rx_len = 0u, tx_len = 0u;
    dcg_surf_hdr_t hdr;
    dcg_block_t bad_reorder[3] = {
        {DCG_BLK_COMP, 0u}, {DCG_BLK_EQ, 0u}, {DCG_BLK_DELAY, 0u}
    };

    CHECK(dcg_init(&ctx, &v1) == DCG_OK);

    /* HELLO -> CAPS advertising fixed_strip_order = 1 */
    CHECK(dcg_surf_encode_hello(10u, 0x0007u, rx, sizeof(rx), &rx_len) == DCG_OK);
    CHECK(dcg_surf_handle_frame(&ctx, rx, rx_len, tx, sizeof(tx), &tx_len) == DCG_OK);
    CHECK(dcg_surf_decode_header(tx, tx_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_CAPS && hdr.seq == 10u && hdr.payload_len == 8u);
    CHECK(tx[DCG_SURF_HDR_BYTES + 0u] == 1u); /* fixed_strip_order */
    CHECK(tx[DCG_SURF_HDR_BYTES + 2u] == 8u); /* strip_count */

    /* STRIP_CHAIN_SET with reordered chain on v1 -> ACK_NACK(DCG_ERR_FIXED_ORDER) */
    CHECK(dcg_surf_encode_strip_chain(11u, ctx.scene_epoch, 0u,
                                      bad_reorder, 3u, rx, sizeof(rx), &rx_len) == DCG_OK);
    CHECK(dcg_surf_handle_frame(&ctx, rx, rx_len, tx, sizeof(tx), &tx_len) == DCG_OK);
    CHECK(dcg_surf_decode_header(tx, tx_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_ACK_NACK);
    CHECK(tx[DCG_SURF_HDR_BYTES + 4u] == (uint8_t)DCG_ERR_FIXED_ORDER);

    /* ROUTE_SET -> ACK_NACK(DCG_OK) + scene_epoch bump */
    uint16_t ep = ctx.scene_epoch;
    CHECK(dcg_surf_encode_route(12u, ep, 0u, DCG_MAX_STRIPS + 0u,
                                DCG_Q230_UNITY, rx, sizeof(rx), &rx_len) == DCG_OK);
    CHECK(dcg_surf_handle_frame(&ctx, rx, rx_len, tx, sizeof(tx), &tx_len) == DCG_OK);
    CHECK(dcg_surf_decode_header(tx, tx_len, &hdr) == DCG_OK);
    CHECK(hdr.msg_type == DCG_SURF_ACK_NACK);
    CHECK(tx[DCG_SURF_HDR_BYTES + 4u] == (uint8_t)DCG_OK);
    CHECK(ctx.scene_epoch == (uint16_t)(ep + 1u));

    /* Corrupted CRC must be rejected */
    rx[rx_len - 1u] ^= 0xFFu;
    CHECK(dcg_surf_handle_frame(&ctx, rx, rx_len, tx, sizeof(tx), &tx_len) == DCG_ERR_CRC);
    printf("  SURF v1 wire protocol (HELLO/CAPS, CHAIN, ROUTE, CRC): ok\n");
}

int main(void)
{
    printf("test_dsp_ctrl_graph:\n");
    test_v1_fixed_order_and_phase2_reorder();
    test_cycle_detection();
    test_pdc_and_iem_bypass();
    test_stereo_link_pan_balance_and_scene();
    test_surface_protocol_v1();
    printf("TEST_DSP_CTRL_GRAPH: PASS\n");
    return 0;
}
