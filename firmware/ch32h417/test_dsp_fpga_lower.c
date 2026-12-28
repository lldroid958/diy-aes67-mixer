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

static void test_stage_and_target_validation(void)
{
    dfl_batch_t batch;
    dfl_eq_params_t eq = { 48000.0, DFL_FTYPE_BELL, 1000.0, 0.7071, 3.0 };
    dfl_comp_params_t cp = { 48000.0, -18.0, 4.0, 6.0, 10.0, 100.0, 0.0, DFL_DET_PEAK, 15.0 };

    dfl_batch_reset(&batch);
    /* m3a_system_top rejects any stage != STRIP */
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                     DFL_STAGE_BUS, 0u, 1u, DCG_Q230_UNITY) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_route_commit_stage(&batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                            DFL_STAGE_MAIN) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_eq_band_stage(&batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                       DFL_STAGE_BUS, 0u, 0u, &eq) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_comp_stage(&batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                    DFL_STAGE_MATRIX, 0u, &cp) == DFL_ERR_ARG);

    /* mixer_fpga_top encodes stage in d_hi[25:24] */
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_STRIP, 0u, 1u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_BUS, 1u, 0u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_MAIN, 0u, 2u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(dfl_batch_push_route_commit_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                            DFL_STAGE_MATRIX) == DFL_OK);
    CHECK(((batch.desc[0].hi >> 24) & 0x3u) == (uint32_t)DFL_STAGE_STRIP);
    CHECK(((batch.desc[1].hi >> 24) & 0x3u) == (uint32_t)DFL_STAGE_BUS);
    CHECK(((batch.desc[2].hi >> 24) & 0x3u) == (uint32_t)DFL_STAGE_MAIN);
    CHECK(((batch.desc[3].hi >> 24) & 0x3u) == (uint32_t)DFL_STAGE_MATRIX);
    printf("  stage encoding d_hi[25:24] & m3a_system_top guard: ok\n");
}

static void test_eco006_ext_descriptors(void)
{
    dfl_batch_t batch;
    dfl_insert_cfg_t icfg = { 1u, 1u, 0u, 0x2Au, 0x15u, 0x0305u };
    dfl_pdc_chan_cfg_t pcfg = { 1024u, 17u, 1023u, 1u };
    dfl_pdc_chan_cfg_t bad_p = { 1025u, 0u, 0u, 0u };
    uint8_t s;

    dfl_batch_reset(&batch);
    CHECK(dfl_batch_push_insert_commit(&batch, DFL_STAGE_BUS, 3u, &icfg) == DFL_OK);
    CHECK(batch.desc[0].lo == 0x0305152Au);
    CHECK(((batch.desc[0].hi >> 31) & 1u) == 1u);
    CHECK(((batch.desc[0].hi >> 24) & 3u) == (uint32_t)DFL_STAGE_BUS);
    CHECK(((batch.desc[0].hi >> 12) & 1u) == 0u);  /* ext_rt */
    CHECK(((batch.desc[0].hi >> 11) & 1u) == 1u);  /* tap_post */
    CHECK(((batch.desc[0].hi >> 10) & 1u) == 1u);  /* en */
    CHECK(((batch.desc[0].hi >> 6) & 0xFu) == 3u); /* chan */
    CHECK(((batch.desc[0].hi >> 3) & 7u) == (uint32_t)DFL_OP_EXT);
    CHECK((batch.desc[0].hi & 7u) == (uint32_t)DFL_EXT_INS_COMMIT);

    CHECK(dfl_batch_push_insert_bypass(&batch, DFL_STAGE_MATRIX, 0x00A5u) == DFL_OK);
    CHECK(batch.desc[1].lo == 0x000000A5u);
    CHECK(((batch.desc[1].hi >> 24) & 3u) == (uint32_t)DFL_STAGE_MATRIX);
    CHECK((batch.desc[1].hi & 7u) == (uint32_t)DFL_EXT_INS_BYPASS);

    CHECK(dfl_batch_push_insert_fault_clear(&batch, 0x03u, 0u) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_insert_fault_clear(&batch, 0x03u, 16u) == DFL_ERR_ARG);
    s = dfl_next_oneshot_seq(0u);
    CHECK(s == 1u);
    CHECK(dfl_next_oneshot_seq(15u) == 1u);
    CHECK(dfl_batch_push_insert_fault_clear(&batch, 0x05u, s) == DFL_OK);
    CHECK(batch.desc[2].lo == 0x00000005u);
    CHECK(((batch.desc[2].hi >> 26) & 0xFu) == 1u);
    CHECK((batch.desc[2].hi & 7u) == (uint32_t)DFL_EXT_INS_FAULT_CLR);

    CHECK(dfl_batch_push_pdc_global(&batch, 1u, 1025u, 0x000Fu) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_pdc_global(&batch, 1u, 240u, 0x0003u) == DFL_OK);
    CHECK(batch.desc[3].lo == ((0x0003u << 16) | (240u << 1) | 1u));
    CHECK((batch.desc[3].hi & 7u) == (uint32_t)DFL_EXT_PDC_GLOBAL);

    CHECK(dfl_batch_push_pdc_chan(&batch, 2u, &bad_p) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_pdc_chan(&batch, 16u, &pcfg) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_pdc_chan(&batch, 2u, &pcfg) == DFL_OK);
    CHECK((batch.desc[4].lo & 0x7FFu) == 1024u);
    CHECK(((batch.desc[4].lo >> 11) & 0x7FFu) == 17u);
    CHECK(((((batch.desc[4].hi >> 10) & 1u) << 10) | ((batch.desc[4].lo >> 22) & 0x3FFu)) == 1023u);
    CHECK(((batch.desc[4].hi >> 11) & 1u) == 1u);
    CHECK(((batch.desc[4].hi >> 6) & 0xFu) == 2u);
    CHECK((batch.desc[4].hi & 7u) == (uint32_t)DFL_EXT_PDC_CHAN);

    CHECK(dfl_batch_push_pdc_ping_thresh(&batch, 0x01000000u) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_pdc_ping_thresh(&batch, 0x00010000u) == DFL_OK);
    CHECK(batch.desc[5].lo == 0x00010000u);
    CHECK((batch.desc[5].hi & 7u) == (uint32_t)DFL_EXT_PDC_PING_THRESH);

    CHECK(dfl_batch_push_pdc_ping_cmd(&batch, 0x0001u, 0x0002u, 0u) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_pdc_ping_cmd(&batch, 0x0001u, 0x0002u, 15u) == DFL_OK);
    CHECK(batch.desc[6].lo == 0x00020001u);
    CHECK(((batch.desc[6].hi >> 26) & 0xFu) == 15u);
    CHECK((batch.desc[6].hi & 7u) == (uint32_t)DFL_EXT_PDC_PING_CMD);
    printf("  ECO-006 extended descriptors (subops 0..6 & bounds): ok\n");
}

static void test_bank_depth_and_stale_clear(void)
{
    dfl_batch_t batch;
    uint8_t frames[8][FPGA_SPI_MAX_FRAME];
    size_t lens[8];
    size_t nframes = 0u;
    uint8_t i;

    /* 32-word bank: 14 pairs exact fit, 15 pairs rejected */
    dfl_batch_reset(&batch);
    for (i = 0u; i < DFL_M3A_MAX_DESC_32; i++) {
        CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                         DFL_STAGE_STRIP, 0u, (uint8_t)(i & 7u),
                                         DCG_Q230_UNITY) == DFL_OK);
    }
    CHECK(batch.count == 14u);
    CHECK(dfl_batch_to_spi_frames_ex(&batch, DFL_M3A_DESC_BASE, 32u, 0u, 1u,
                                     frames, lens, 8u, &nframes) == DFL_OK);
    CHECK(nframes == 2u); /* 28 words -> 16 + 12 */
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_STRIP, 0u, 0u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(batch.count == 15u);
    CHECK(dfl_batch_to_spi_frames_ex(&batch, DFL_M3A_DESC_BASE, 32u, 0u, 1u,
                                     frames, lens, 8u, &nframes) == DFL_ERR_BOUNDS);

    /* 64-word bank: 30 pairs exact fit, 31st push rejected */
    dfl_batch_reset(&batch);
    for (i = 0u; i < DFL_M3A_MAX_DESC_64; i++) {
        CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                         DFL_STAGE_STRIP, 0u, (uint8_t)(i & 7u),
                                         DCG_Q230_UNITY) == DFL_OK);
    }
    CHECK(batch.count == 30u);
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_STRIP, 0u, 0u, DCG_Q230_UNITY) == DFL_ERR_FULL);
    CHECK(dfl_batch_to_spi_frames_ex(&batch, DFL_M3A_DESC_BASE, 64u, 0u, 1u,
                                     frames, lens, 8u, &nframes) == DFL_OK);
    CHECK(nframes == 4u); /* 60 words -> 16 + 16 + 16 + 12 */

    /* Invalid bank_regs rejected */
    CHECK(dfl_batch_to_spi_frames_ex(&batch, DFL_M3A_DESC_BASE, 48u, 0u, 1u,
                                     frames, lens, 8u, &nframes) == DFL_ERR_ARG);

    /* Shorter batch after longer batch: trailing slots zero-filled (valid=0) */
    dfl_batch_reset(&batch);
    CHECK(dfl_batch_push_route_stage(&batch, DFL_TARGET_MIXER_FPGA_TOP,
                                     DFL_STAGE_STRIP, 0u, 0u, DCG_Q230_UNITY) == DFL_OK);
    CHECK(dfl_batch_to_spi_frames_ex(&batch, DFL_M3A_DESC_BASE, 64u, 4u, 1u,
                                     frames, lens, 8u, &nframes) == DFL_OK);
    CHECK(nframes == 1u);
    CHECK(frames[0][2] == 32u); /* 4 pairs * 8 bytes */
    /* Words 2..7 (bytes 3+8 .. 3+31) must all be 0x00 */
    for (i = 0u; i < 24u; i++) {
        CHECK(frames[0][3u + 8u + i] == 0x00u);
    }
    CHECK(frames[0][lens[0] - 1u] == fpga_spi_crc8(frames[0], lens[0] - 1u));
    printf("  bank depth (14/15@32w, 30/31@64w) + stale-slot zero fill: ok\n");
}

static void test_telem_decoders(void)
{
    uint8_t hdr[4];
    dfl_top_caps_t tc;
    dfl_pdc_caps_t pc;
    dfl_ins_status_t is;
    dfl_ins_act_cfg_t ac;
    dfl_pdc_status_t ps;
    dfl_pdc_ch_status_t pcs;

    CHECK(dfl_build_telem_read(0x05u, 64u, hdr) == DFL_ERR_ARG);
    CHECK(dfl_build_telem_read(DFL_SPI_REG_TOP_CAPS, 64u, hdr) == DFL_OK);
    CHECK(hdr[0] == FPGA_SPI_CMD_READ && hdr[1] == 0x86u && hdr[2] == 4u);
    CHECK(dfl_build_telem_read(DFL_SPI_REG_INS_ACT_CFG(2u, 3u), 64u, hdr) == DFL_OK);
    CHECK(hdr[1] == 0xB3u);
    CHECK(dfl_build_telem_read(DFL_SPI_REG_PDC_CH_DELAY(5u), 64u, hdr) == DFL_OK);
    CHECK(hdr[1] == 0xE5u);
    CHECK(dfl_build_telem_read(DFL_SPI_REG_PDC_CH_PING(7u), 64u, hdr) == DFL_OK);
    CHECK(hdr[1] == 0xF7u);

    CHECK(dfl_decode_top_caps(0x04020204u, &tc) == DFL_OK);
    CHECK(tc.n_strips == 4u && tc.n_buses == 2u && tc.n_main == 2u && tc.n_matrix == 4u);
    CHECK(dfl_decode_pdc_caps(0x01400010u, &pc) == DFL_OK);
    CHECK(pc.abi_version == 1u && pc.num_regs == 64u && pc.pdc_max_delay == 16u);

    CHECK(dfl_decode_ins_status(0x0A30915Fu, 0x03020100u, 0x00020001u,
                                0x00040003u, 0x000A0005u, 0x000C0006u, &is) == DFL_OK);
    CHECK(is.cfg_ready_mask == 0xFu && is.fault_latched_mask == 0x5u);
    CHECK(is.any_fault_latched == 1u && is.fault_code[0] == DFL_INS_FAULT_SELF_LOOP);
    CHECK(is.fault_code[1] == DFL_INS_FAULT_BUS_CYCLE);
    CHECK(is.last_fclr_seq == 3u && is.last_ping_seq == 0xAu);
    CHECK(is.fault_chan[2] == 2u && is.reject_count[3] == 4u && is.bypass_mask[1] == 0x000Au);

    CHECK(dfl_decode_ins_act_cfg(0x000D152Au, &ac) == DFL_OK);
    CHECK(ac.dst_id == 0x2Au && ac.src_id == 0x15u && ac.en == 1u &&
          ac.tap_post == 0u && ac.ext_rt == 1u && ac.bypass == 1u);

    CHECK(dfl_decode_pdc_status(0x0004100Au, 0x00030002u, 0x00010001u,
                                0x00040005u, 0x00020003u, 0x00010000u, &ps) == DFL_OK);
    CHECK(ps.group_l_max == 10u && ps.bus_en == 1u && ps.pdc_cap == 4u);
    CHECK(ps.clamped_mask == 2u && ps.xfade_active_mask == 3u);
    CHECK(ps.ping_busy_mask == 1u && ps.ping_mute_mask == 1u);
    CHECK(ps.ping_valid_mask == 5u && ps.ping_timeout_mask == 4u);
    CHECK(ps.ch_en_mask == 3u && ps.use_ext_mask == 2u && ps.ping_thresh == 0x00010000u);

    CHECK(dfl_decode_pdc_ch_status(0xB1001802u, 0x00028803u, &pcs) == DFL_OK);
    CHECK(pcs.target_delay == 2u && pcs.active_delay == 3u && pcs.xfade_pos == 4u);
    CHECK(pcs.clamped == 1u && pcs.xfade_active == 1u && pcs.in_sat == 0u && pcs.sat == 1u);
    CHECK(pcs.ping_latency == 3u && pcs.ping_valid == 1u && pcs.ping_busy == 0u &&
          pcs.ping_mute == 0u && pcs.ping_timeout == 0u && pcs.insert_lat_use_ext == 1u &&
          pcs.d_manual == 2u);
    printf("  ECO-006 telemetry read headers & 6 decoders: ok\n");
}

static void test_extended_addresses(void)
{
    dfl_batch_t b;
    dfl_batch_reset(&b);
    CHECK(dfl_batch_push_route_stage(&b, DFL_TARGET_MIXER_FPGA_TOP,
          DFL_STAGE_STRIP, 16, 0, 0) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_route_stage(&b, DFL_TARGET_CONSOLE_WIDE,
          DFL_STAGE_STRIP, 32, 0, 0) == DFL_ERR_ARG);
    CHECK(dfl_batch_push_route_stage(&b, DFL_TARGET_CONSOLE_WIDE,
          DFL_STAGE_STRIP, 31, 17, DCG_Q230_UNITY) == DFL_OK);
    CHECK(b.count == 1 && b.desc[0].hi == 0x8c01e058u);
}

int main(void)
{
    test_extended_addresses();
    printf("test_dsp_fpga_lower:\n");
    test_svf_bit_exact_golden();
    test_comp_bit_exact_golden();
    test_m3a_descriptor_bitfields_and_unified_batch();
    test_graph_to_spi_frames();
    test_stage_and_target_validation();
    test_eco006_ext_descriptors();
    test_bank_depth_and_stale_clear();
    test_telem_decoders();
    printf("TEST_DSP_FPGA_LOWER: PASS\n");
    return 0;
}
