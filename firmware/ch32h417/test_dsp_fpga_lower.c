/*
 * test_dsp_fpga_lower.c - host unit tests for GAP-20 bit-exact DSP lowering pass.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -Werror -O2 \
 *     firmware/ch32h417/fpga_ctrl_spi.c \
 *     firmware/ch32h417/dsp_ctrl_graph.c \
 *     firmware/ch32h417/dsp_fpga_lower.c \
 *     firmware/ch32h417/test_dsp_fpga_lower.c -o build/test_dsp_fpga_lower -lm
 *
 * Prints "TEST_DSP_FPGA_LOWER: PASS" only if every assertion passes.
 * Golden SVF & Comp vectors were generated verbatim from frozen fpga/golden/.
 */
#include "dsp_fpga_lower.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("TEST_DSP_FPGA_LOWER: FAIL %s:%d: %s\n", __FILE__,        \
                   __LINE__, #cond);                                         \
            exit(1);                                                         \
        }                                                                    \
    } while (0)

static void test_svf_bit_exact_golden(void)
{
    /* Frozen fpga/golden/svf_tpt/svf_model.py :: quantize_coeffs() outputs */
    const int64_t g_bell[8] = {
        8028592978LL, 526221785LL, 140753515LL, 537513080LL,
        0LL, 534966512LL, 0LL, 536870912LL
    };
    const int64_t g_hpf[8] = {
        8526562116LL, 44645383LL, 11244301LL, 759257406LL,
        0LL, 0LL, 0LL, 536870912LL
    };
    const int64_t g_lshf[8] = {
        8535803569LL, 38155446LL, 9599353LL, 759257406LL,
        0LL, -173268982LL, -217077234LL, 536870912LL
    };
    dfl_eq_params_t p;
    dfl_svf_packet_t pkt;
    int i;

    p.fs_hz = 48000.0; p.ftype = DFL_FTYPE_BELL; p.f0_hz = 1000.0; p.q = 0.7071; p.gain_db = 6.0;
    CHECK(dfl_quantize_svf(&p, &pkt) == DFL_OK);
    for (i = 0; i < 8; i++) CHECK(pkt.w[i] == g_bell[i]);

    p.fs_hz = 48000.0; p.ftype = DFL_FTYPE_HPF; p.f0_hz = 80.0; p.q = 0.7071; p.gain_db = 0.0;
    CHECK(dfl_quantize_svf(&p, &pkt) == DFL_OK);
    for (i = 0; i < 8; i++) CHECK(pkt.w[i] == g_hpf[i]);

    p.fs_hz = 96000.0; p.ftype = DFL_FTYPE_LOW_SHELF; p.f0_hz = 120.0; p.q = 0.7071; p.gain_db = -4.5;
    CHECK(dfl_quantize_svf(&p, &pkt) == DFL_OK);
    for (i = 0; i < 8; i++) CHECK(pkt.w[i] == g_lshf[i]);

    printf("  SVF Q2.33 bit-exact match vs fpga/golden/svf_model.py (bell/hpf/lshf): ok\n");
}

static void test_comp_bit_exact_golden(void)
{
    /* Frozen fpga/golden/compressor/comp_model.py :: quantize_params() output */
    const int32_t g_comp[8] = {
        -589824, 196608, 1610612736, 134217728,
        4469267, 447346, 2980546, 98304
    };
    dfl_comp_params_t p;
    dfl_comp_packet_t pkt;
    int i;

    p.fs_hz = 48000.0;
    p.threshold_db = -18.0;
    p.ratio = 4.0;
    p.knee_db = 6.0;
    p.attack_ms = 10.0;
    p.release_ms = 100.0;
    p.makeup_db = 3.0;
    p.detector = DFL_DET_RMS;
    p.rms_ms = 15.0;

    CHECK(dfl_quantize_comp(&p, &pkt) == DFL_OK);
    CHECK(pkt.detector == DFL_DET_RMS);
    for (i = 0; i < 8; i++) CHECK(pkt.w[i] == g_comp[i]);

    printf("  Comp Q9.15/Q0.31 bit-exact match vs fpga/golden/comp_model.py: ok\n");
}

static void test_m3a_descriptor_bitfields_and_unified_batch(void)
{
    dfl_batch_t batch;
    dfl_eq_params_t eq = { 96000.0, DFL_FTYPE_LOW_SHELF, 120.0, 0.7071, -4.5 };
    dfl_comp_params_t cp = { 48000.0, -18.0, 4.0, 6.0, 10.0, 100.0, 3.0, DFL_DET_RMS, 15.0 };
    dfl_desc_t d;

    dfl_batch_reset(&batch);
    CHECK(dfl_batch_push_eq_band(&batch, 3u, 2u, &eq) == DFL_OK);
    CHECK(batch.count == 9u);

    /* Verify word 5 (negative dbp/16 = -173268982) has 35-bit sign bits 0x7 in HI[2:0] */
    d = batch.desc[5];
    CHECK((d.hi >> 31) == 1u);
    CHECK(((d.hi >> 20) & 0x7u) == (uint32_t)DFL_FTYPE_LOW_SHELF);
    CHECK(((d.hi >> 17) & 0x7u) == 5u);       /* addr = 5 */
    CHECK(((d.hi >> 10) & 0x7u) == 2u);       /* band = 2 */
    CHECK(((d.hi >> 6) & 0xFu) == 3u);        /* chan = 3 */
    CHECK(((d.hi >> 3) & 0x7u) == (uint32_t)DFL_OP_EQ_WE);
    CHECK((d.hi & 0x7u) == 0x7u);             /* negative sign extension in Q2.33 */
    CHECK(d.lo == (uint32_t)(-173268982));

    /* Verify EQ_COMMIT descriptor */
    d = batch.desc[8];
    CHECK(((d.hi >> 3) & 0x7u) == (uint32_t)DFL_OP_EQ_COMMIT);

    /* Append Comp (9) + 1 Route + Route Commit (2) => 20 <= 30 pairs */
    CHECK(dfl_batch_push_comp(&batch, 3u, &cp) == DFL_OK);
    CHECK(batch.count == 18u);
    CHECK(((batch.desc[9].hi >> 23) & 1u) == 1u); /* det = RMS */
    CHECK(((batch.desc[17].hi >> 3) & 0x7u) == (uint32_t)DFL_OP_COMP_COMMIT);

    CHECK(dfl_batch_push_route(&batch, 3u, 5u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(dfl_batch_push_route_commit(&batch) == DFL_OK);
    CHECK(batch.count == 20u);
    CHECK(((batch.desc[18].hi >> 13) & 0xFu) == 3u); /* src = 3 */
    CHECK(((batch.desc[18].hi >> 6) & 0xFu) == 5u);  /* dst = 5 */
    CHECK(batch.desc[18].lo == DCG_Q230_UNITY);

    /* LIVE_CTRL bit layout check */
    CHECK(dfl_pack_live_ctrl(1u, 1u, 0u, 0x05u, 0x0Au) == 0x000A0503u);
    printf("  m3a_system_top LO/HI descriptor bitfields & unified batch: ok\n");
}

static void test_graph_to_spi_frames(void)
{
    dcg_ctx_t ctx;
    dcg_caps_t v1 = dcg_caps_v1_pilot();
    dfl_batch_t batch;
    uint8_t frames[4][FPGA_SPI_MAX_FRAME];
    size_t lens[4];
    size_t nframes = 0u;

    CHECK(dcg_init(&ctx, &v1) == DCG_OK);
    CHECK(dcg_set_mono_pan_route(&ctx, 0u, DCG_MAX_STRIPS + 0u,
                                 DCG_MAX_STRIPS + 1u, 1.0, 0.0) == DCG_OK);
    CHECK(dcg_set_route(&ctx, 1u, DCG_MAX_STRIPS + 2u, DCG_Q230_UNITY) == DCG_OK);

    dfl_batch_reset(&batch);
    CHECK(dfl_lower_graph_routes(&ctx, &batch, 8u) == DFL_OK);
    CHECK(batch.count == 4u); /* 3 ROUTE_WE + 1 ROUTE_COMMIT */

    /* Convert to SPI2 write frames (8 words -> 1 SPI frame with BURST+COMMIT) */
    CHECK(dfl_batch_to_spi_frames(&batch, DFL_M3A_DESC_BASE, 1u,
                                  frames, lens, 4u, &nframes) == DFL_OK);
    CHECK(nframes == 1u);
    CHECK(lens[0] == (4u + 4u * 8u));
    CHECK(frames[0][0] == (FPGA_SPI_CMD_BURST | FPGA_SPI_CMD_COMMIT));
    CHECK(frames[0][1] == DFL_M3A_DESC_BASE);
    CHECK(frames[0][2] == 32u);
    CHECK(frames[0][lens[0] - 1u] == fpga_spi_crc8(frames[0], lens[0] - 1u));

    /* Test multi-frame chunking: 10 descriptors = 20 words -> 2 SPI frames (16 + 4) */
    dfl_batch_reset(&batch);
    {
        dfl_eq_params_t eq = { 48000.0, DFL_FTYPE_BELL, 1000.0, 0.7071, 6.0 };
        CHECK(dfl_batch_push_eq_band(&batch, 0u, 1u, &eq) == DFL_OK); /* 9 desc = 18 words */
        CHECK(dfl_batch_push_route_commit(&batch) == DFL_OK);         /* +1 desc = 20 words */
    }
    CHECK(dfl_batch_to_spi_frames(&batch, DFL_M3A_DESC_BASE, 1u,
                                  frames, lens, 4u, &nframes) == DFL_OK);
    CHECK(nframes == 2u);
    /* First frame: BURST only (NO COMMIT), 16 words at addr 4 */
    CHECK(frames[0][0] == FPGA_SPI_CMD_BURST);
    CHECK(frames[0][1] == DFL_M3A_DESC_BASE);
    CHECK(frames[0][2] == 64u);
    /* Second frame: BURST + COMMIT, 4 words at addr 20 */
    CHECK(frames[1][0] == (FPGA_SPI_CMD_BURST | FPGA_SPI_CMD_COMMIT));
    CHECK(frames[1][1] == (DFL_M3A_DESC_BASE + 16u));
    CHECK(frames[1][2] == 16u);
    CHECK(frames[1][lens[1] - 1u] == fpga_spi_crc8(frames[1], lens[1] - 1u));

    printf("  graph -> m3a descriptors -> multi-frame SPI2 CRC-8 bursts: ok\n");
}

int main(void)
{
    printf("test_dsp_fpga_lower:\n");
    test_svf_bit_exact_golden();
    test_comp_bit_exact_golden();
    test_m3a_descriptor_bitfields_and_unified_batch();
    test_graph_to_spi_frames();
    printf("TEST_DSP_FPGA_LOWER: PASS\n");
    return 0;
}
