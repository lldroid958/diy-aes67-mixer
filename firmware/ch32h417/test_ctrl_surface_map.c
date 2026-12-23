/*
 * test_ctrl_surface_map.c - host unit tests for the GAP-13 control-surface map.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c firmware/ch32h417/ctrl_surface_map.c \
 *     firmware/ch32h417/test_ctrl_surface_map.c -o build/test_ctrl_surface_map -lm
 *
 * Prints "TEST_CTRL_SURFACE_MAP: PASS" only if every assertion passes.
 * Golden SPI frames share the CRC-8/framing peer fpga/rtl/spi_ctrl_bridge.sv.
 */
#include "ctrl_surface_map.h"
#include "fpga_ctrl_spi.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_CTRL_SURFACE_MAP: FAIL %s:%d: %s\n", __FILE__,      \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

/* Golden frames (CRC-8 computed over CMD..last payload byte). */
static const uint8_t g1_thr[12] = {
    0x60,0x04,0x08, 0x03,0x01,0x21,0xC0, 0xFF,0xFE,0x17,0xB8, 0x71
};
static const uint8_t g2_f0[12] = {
    0x40,0x1E,0x08, 0x02,0x02,0x10,0x58, 0x00,0xBC,0x5E,0xA8, 0xC1
};
static const uint8_t g3_mute[12] = {
    0x60,0x00,0x08, 0x05,0x03,0x54,0x00, 0x00,0x00,0x00,0x00, 0x88
};
static const uint8_t g4_epoch[8] = { 0x00,0x82,0x04, 0x00,0x00,0x12,0x34, 0xC0 };
static const uint8_t g5_commit[8] = { 0x00,0x85,0x04, 0x00,0x00,0x00,0x00, 0xEE };

static void test_table_integrity(void)
{
    size_t i, j;
    CHECK(csm_count() == 25u);
    for (i = 0u; i < csm_count(); i++) {
        const csm_param_t *p = &csm_table()[i];
        CHECK(p->num_id != 0u);
        CHECK(csm_find_id(p->id) == p);
        CHECK(csm_find_num(p->num_id) == p);
        for (j = i + 1u; j < csm_count(); j++) {
            CHECK(strcmp(p->id, csm_table()[j].id) != 0);
            CHECK(p->num_id != csm_table()[j].num_id);
        }
        if (p->type == CSM_T_ENUM) {
            CHECK(p->en != NULL && p->en->count > 0u && p->en->count <= CSM_MAX_ENUM);
            for (j = 0u; j < p->en->count; j++) {
                CHECK(p->en->values[j] != NULL && p->en->labels[j] != NULL);
            }
        }
        if (p->curve == CSM_CURVE_STEPPED) {
            CHECK(p->steps != NULL && p->steps_count >= 2u);
        }
    }
    CHECK(csm_find_num(0x0000u) == NULL);
    CHECK(csm_find_id("no.such.param") == NULL);
    CHECK(csm_find_id(NULL) == NULL);
    printf("  table integrity (25 rows, unique IDs, enum/step coverage): ok\n");
}

static void test_defaults(void)
{
    size_t i;
    uint32_t w;
    unsigned ok = 0u;
    for (i = 0u; i < csm_count(); i++) {
        const csm_param_t *p = &csm_table()[i];
        csm_status_t st = csm_default_word(p, &w);
        if (p->type == CSM_T_ROUTING) {
            CHECK(st == CSM_ERR_TYPE);
        } else if ((p->flags & CSM_F_UNCONTRACTED) != 0u) {
            CHECK(st == CSM_ERR_UNCONTRACTED);
        } else {
            CHECK(st == CSM_OK);
            ok++;
        }
    }
    CHECK(ok == 22u);
    CHECK(csm_default_word(csm_find_id("comp.threshold_db"), &w) == CSM_OK && w == 0u);
    CHECK(csm_default_word(csm_find_id("eq.band{band}.q"), &w) == CSM_OK && w == 7071u);
    CHECK(csm_default_word(csm_find_id("delay.manual_samples"), &w) == CSM_OK && w == 0u);
    CHECK(csm_default_word(csm_find_id("route.crosspoint_gain_db"), &w) == CSM_OK && w == CSM_Q230_UNITY);
    CHECK(csm_default_word(csm_find_id("route.send_tap"), &w) == CSM_OK && w == 1u);
    CHECK(csm_default_word(csm_find_id("comp.ratio"), &w) == CSM_OK && w == 20000u);
    CHECK(csm_default_word(csm_find_id("in.preamp_gain_db"), &w) == CSM_OK && w == 10000u);
    CHECK(csm_default_word(csm_find_id("in.pad"), &w) == CSM_OK && w == 0u);
    printf("  default words (22 encodable, spot values): ok\n");
}

static void test_clamp_quantize(void)
{
    double q;
    uint32_t w;
    const csm_param_t *thr = csm_find_id("comp.threshold_db");
    const csm_param_t *g = csm_find_id("eq.band{band}.gain_db");
    const csm_param_t *ratio = csm_find_id("comp.ratio");
    const csm_param_t *f0 = csm_find_id("eq.band{band}.f0_hz");
    const csm_param_t *qq = csm_find_id("eq.band{band}.q");
    const csm_param_t *dly = csm_find_id("delay.manual_samples");
    const csm_param_t *cp = csm_find_id("route.crosspoint_gain_db");

    CHECK(csm_quantize(thr, -12.3, &q) == CSM_OK && q == -12.5);
    CHECK(csm_quantize(thr, -12.25, &q) == CSM_OK && q == -12.0);  /* tie up */
    CHECK(csm_quantize(thr, 5.0, &q) == CSM_OK && q == 0.0);
    CHECK(csm_quantize(thr, -100.0, &q) == CSM_OK && q == -60.0);

    CHECK(csm_quantize(g, 0.3, &q) == CSM_OK && q == 0.5);
    CHECK(csm_quantize(g, 0.2, &q) == CSM_OK && q == 0.0);
    CHECK(csm_quantize(g, 20.0, &q) == CSM_OK && q == 18.0);
    CHECK(csm_quantize(g, -20.0, &q) == CSM_OK && q == -18.0);

    CHECK(csm_quantize(ratio, 5.0, &q) == CSM_OK && q == 6.0);     /* tie -> higher */
    CHECK(csm_quantize(ratio, 1.2, &q) == CSM_OK && q == 1.0);
    CHECK(csm_quantize(ratio, 0.5, &q) == CSM_OK && q == 1.0);
    CHECK(csm_quantize(ratio, 100.0, &q) == CSM_OK && q == 64.0);

    CHECK(csm_quantize(f0, 5.0, &q) == CSM_OK && q == 20.0);
    CHECK(csm_quantize(f0, 30000.0, &q) == CSM_OK && q == 20000.0);
    CHECK(csm_quantize(f0, 1234.5, &q) == CSM_OK && q == 1234.5);  /* log: no grid */
    CHECK(csm_quantize(qq, 0.05, &q) == CSM_OK && q == 0.1);
    CHECK(csm_quantize(qq, 100.0, &q) == CSM_OK && q == 10.0);

    CHECK(csm_quantize(dly, 1024.7, &q) == CSM_OK && q == 1024.0);
    CHECK(csm_quantize(dly, -3.0, &q) == CSM_OK && q == 0.0);
    CHECK(csm_quantize(dly, 5.4, &q) == CSM_OK && q == 5.0);

    CHECK(csm_quantize(cp, -INFINITY, &q) == CSM_OK && isinf(q) && q < 0.0);
    CHECK(csm_value_word(cp, q, &w) == CSM_OK && w == 0u);
    CHECK(csm_quantize(cp, 0.0, &q) == CSM_OK && csm_value_word(cp, q, &w) == CSM_OK && w == CSM_Q230_UNITY);
    CHECK(csm_quantize(cp, 6.0, &q) == CSM_OK && csm_value_word(cp, q, &w) == CSM_OK && w == 2142396597u);
    CHECK(csm_quantize(cp, 20.0, &q) == CSM_OK && q == 6.0);
    CHECK(csm_quantize(cp, -0.5, &q) == CSM_OK && csm_value_word(cp, q, &w) == CSM_OK && w == 1013677647u);
    CHECK(csm_quantize(cp, -200.0, &q) == CSM_OK && csm_value_word(cp, q, &w) == CSM_OK && w == 1u);
    CHECK(csm_quantize(thr, NAN, &q) == CSM_ERR_ARG);
    printf("  clamp + step/log/stepped quantize + Q2.30 mute/unity/edges: ok\n");
}

static void test_enum(void)
{
    unsigned ord;
    const csm_param_t *ph = csm_find_id("in.phantom_48v");
    const csm_param_t *tap = csm_find_id("route.send_tap");
    CHECK(csm_enum_ordinal(ph, "off", &ord) == CSM_OK && ord == 0u);
    CHECK(csm_enum_ordinal(ph, "on", &ord) == CSM_OK && ord == 1u);
    CHECK(csm_enum_ordinal(ph, "bogus", &ord) == CSM_ERR_ARG);
    CHECK(strcmp(csm_enum_label(ph, 0u), "48V OFF") == 0);
    CHECK(strcmp(csm_enum_label(ph, 1u), "48V ON") == 0);
    CHECK(csm_enum_label(ph, 2u) == NULL);
    CHECK(csm_enum_ordinal(tap, "post_dsp", &ord) == CSM_OK && ord == 1u);
    CHECK(csm_enum_ordinal(csm_find_id("comp.bypass"), "x", &ord) == CSM_ERR_TYPE);
    printf("  enum ordinal/label lookup (off/on strings, coverage): ok\n");
}

static void test_pending(void)
{
    double q;
    uint32_t w;
    const csm_param_t *trim = csm_find_id("in.digital_trim_db");
    const csm_param_t *pre = csm_find_id("in.preamp_gain_db");
    CHECK((trim->flags & CSM_F_UNCONTRACTED) != 0u);
    CHECK(csm_quantize(trim, 1.0, &q) == CSM_ERR_UNCONTRACTED);
    CHECK(csm_default_word(trim, &w) == CSM_ERR_UNCONTRACTED);
    CHECK((pre->flags & CSM_F_PROVISIONAL) != 0u);
    CHECK(csm_quantize(pre, 5.0, &q) == CSM_OK && q == 4.0);   /* -8 + 3*4 */
    CHECK(csm_quantize(pre, 6.0, &q) == CSM_OK && q == 7.0);   /* -8 + 3*5 */
    CHECK(csm_quantize(pre, 100.0, &q) == CSM_OK && q == 34.0);
    CHECK(csm_quantize(pre, -100.0, &q) == CSM_OK && q == -8.0);
    CHECK(csm_quantize(pre, 1.0, &q) == CSM_OK && q == 1.0);   /* default on grid */
    printf("  GAP-06 pending: trim unconcontracted, preamp provisional grid: ok\n");
}

static void test_routing(void)
{
    double q;
    uint32_t words[2];
    const csm_param_t *src = csm_find_id("route.src_id");
    CHECK(csm_quantize(src, 1.0, &q) == CSM_ERR_TYPE);
    CHECK(csm_encode_routing(src, CSM_SCOPE_CHANNEL_STRIP, 3u, 0xDEADBEEFu, words) == CSM_OK);
    CHECK(words[1] == 0xDEADBEEFu);
    CHECK((words[0] & 0x7u) == CSM_T_ROUTING);
    CHECK(csm_encode_routing(src, CSM_SCOPE_OUTPUT, 1u, 0u, words) == CSM_ERR_ARG);
    printf("  routing_id: quantize refused, opaque word passthrough: ok\n");
}

static void test_instance(void)
{
    const csm_param_t *dly = csm_find_id("delay.manual_samples");
    const csm_param_t *thr = csm_find_id("comp.threshold_db");
    const csm_param_t *sel = csm_find_id("in.input_select");
    const csm_param_t *f0 = csm_find_id("eq.band{band}.f0_hz");
    CHECK(csm_instance_ok(dly, CSM_SCOPE_MIX_BUS, 1u, 0u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(thr, CSM_SCOPE_CHANNEL_STRIP, 0u, 0u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(thr, CSM_SCOPE_CHANNEL_STRIP, 33u, 0u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(sel, CSM_SCOPE_CHANNEL_STRIP, 5u, 0u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(sel, CSM_SCOPE_CHANNEL_STRIP, 4u, 0u) == CSM_OK);
    CHECK(csm_instance_ok(f0, CSM_SCOPE_CHANNEL_STRIP, 1u, 0u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(f0, CSM_SCOPE_CHANNEL_STRIP, 1u, 5u) == CSM_OK);
    CHECK(csm_instance_ok(f0, CSM_SCOPE_CHANNEL_STRIP, 1u, 6u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(f0, CSM_SCOPE_MIX_BUS, 1u, 5u) == CSM_ERR_ARG);
    CHECK(csm_instance_ok(f0, CSM_SCOPE_MIX_BUS, 1u, 4u) == CSM_OK);
    CHECK(csm_instance_ok(thr, CSM_SCOPE_CHANNEL_STRIP, 1u, 1u) == CSM_ERR_ARG);
    printf("  instance validation (scope/index/band/Ch1-4): ok\n");
}

static void test_golden_frames(void)
{
    uint32_t words[2];
    uint8_t f[FPGA_SPI_MAX_FRAME];
    size_t n = 0;
    double applied = 0.0;

    CHECK(csm_encode_number(csm_find_id("comp.threshold_db"), CSM_SCOPE_MIX_BUS,
                            7u, 0u, -12.3, words, &applied) == CSM_OK);
    CHECK(applied == -12.5 && words[0] == 0x030121C0u && words[1] == 0xFFFE17B8u);
    CHECK(csm_build_param_write(words, 4u, 1u, f, sizeof(f), &n) == CSM_OK);
    CHECK(n == sizeof(g1_thr) && memcmp(f, g1_thr, n) == 0);

    CHECK(csm_encode_number(csm_find_id("eq.band{band}.f0_hz"), CSM_SCOPE_CHANNEL_STRIP,
                            1u, 3u, 1234.5, words, &applied) == CSM_OK);
    CHECK(words[0] == 0x02021058u && words[1] == 0x00BC5EA8u);
    CHECK(csm_build_param_write(words, 30u, 0u, f, sizeof(f), &n) == CSM_OK);
    CHECK(n == sizeof(g2_f0) && memcmp(f, g2_f0, n) == 0);

    CHECK(csm_encode_number(csm_find_id("route.crosspoint_gain_db"), CSM_SCOPE_OUTPUT,
                            16u, 0u, -INFINITY, words, NULL) == CSM_OK);
    CHECK(words[0] == 0x05035400u && words[1] == 0u);
    CHECK(csm_build_param_write(words, 0u, 1u, f, sizeof(f), &n) == CSM_OK);
    CHECK(n == sizeof(g3_mute) && memcmp(f, g3_mute, n) == 0);

    CHECK(csm_build_epoch_set(0x1234u, f, sizeof(f), &n) == CSM_OK);
    CHECK(n == sizeof(g4_epoch) && memcmp(f, g4_epoch, n) == 0);
    CHECK(csm_build_commit(f, sizeof(f), &n) == CSM_OK);
    CHECK(n == sizeof(g5_commit) && memcmp(f, g5_commit, n) == 0);

    CHECK(csm_encode_enum(csm_find_id("route.send_tap"), CSM_SCOPE_CHANNEL_STRIP,
                          2u, 0u, "post_dsp", words) == CSM_OK);
    CHECK(words[0] == 0x05041081u && words[1] == 1u);

    CHECK(csm_build_param_write(words, 31u, 0u, f, sizeof(f), &n) == CSM_ERR_ARG);
    CHECK(csm_build_param_write(words, 0u, 0u, f, 11u, &n) == CSM_ERR_BOUNDS);
    CHECK(csm_build_param_write(NULL, 0u, 0u, f, sizeof(f), &n) == CSM_ERR_NULL);
    printf("  golden SPI frames (descriptor+value, commit, epoch, bounds): ok\n");
}

static void test_afe(void)
{
    CHECK(csm_afe_sequence.count == 7u);
    CHECK(strcmp(csm_afe_sequence.values[0], "mute_fade") == 0);
    CHECK(strcmp(csm_afe_sequence.labels[0], "FADING") == 0);
    CHECK(strcmp(csm_afe_sequence.values[6], "fade_up") == 0);
    CHECK(strcmp(csm_afe_sequence.labels[6], "UNMUTE") == 0);
    CHECK(csm_afe_interlock_ok(1u, 1u) == 0);   /* pad_in + on: blocked */
    CHECK(csm_afe_interlock_ok(0u, 1u) == 1);
    CHECK(csm_afe_interlock_ok(1u, 0u) == 1);
    CHECK(csm_afe_interlock_ok(0u, 0u) == 1);
    CHECK(csm_afe_interlock_ok(2u, 0u) == 0);
    printf("  afe.afe_sequence enum + K_LINE/K_48V interlock: ok\n");
}

int main(void)
{
    test_table_integrity();
    test_defaults();
    test_clamp_quantize();
    test_enum();
    test_pending();
    test_routing();
    test_instance();
    test_golden_frames();
    test_afe();
    printf("TEST_CTRL_SURFACE_MAP: PASS\n");
    return 0;
}
