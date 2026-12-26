/*
 * dsp_fpga_lower.c - GAP-20 Bit-Exact DSP Lowering Pass
 *                    (dsp_ctrl_graph + user params -> m3a_system_top.sv -> fpga_ctrl_spi).
 *
 * Pure portable C99 (-std=c99 -Wall -Wextra -Werror), zero dynamic allocation.
 */
#include "dsp_fpga_lower.h"

#include <math.h>
#include <string.h>

#ifndef DFL_PI
#define DFL_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Quantization helpers (ties -> +inf, exact match to Python floor(x+0.5)) */
/* ------------------------------------------------------------------ */
static int64_t quantize_q233(double v)
{
    const double scale = (double)(1ULL << DFL_SVF_COEFF_FRAC);
    const int64_t hi = ((int64_t)1 << (DFL_SVF_COEFF_FRAC + 1u)) - 1;
    const int64_t lo = -((int64_t)1 << (DFL_SVF_COEFF_FRAC + 1u));
    double scaled = floor(v * scale + 0.5);
    if (scaled >= (double)hi) {
        return hi;
    }
    if (scaled <= (double)lo) {
        return lo;
    }
    return (int64_t)scaled;
}

static int32_t quantize_i32_scaled(double v, unsigned frac_bits)
{
    const double scale = (double)(1ULL << frac_bits);
    double scaled = floor(v * scale + 0.5);
    if (scaled >= 2147483647.0) {
        return INT32_MAX;
    }
    if (scaled <= -2147483648.0) {
        return INT32_MIN;
    }
    return (int32_t)scaled;
}

static int32_t comp_beta_q(double tau_ms, double fs_hz)
{
    double beta = 1.0 - exp(-1.0 / (tau_ms * 1e-3 * fs_hz));
    return quantize_i32_scaled(beta, DFL_COMP_COEFF_FRAC);
}

/* ------------------------------------------------------------------ */
/* Bit-exact quantization                                              */
/* ------------------------------------------------------------------ */
dfl_status_t dfl_quantize_svf(const dfl_eq_params_t *p, dfl_svf_packet_t *out)
{
    double g, ge, k, dhp, dbp, dlp, G, a1, a2;

    if (p == NULL || out == NULL) {
        return DFL_ERR_NULL;
    }
    if (p->fs_hz <= 0.0 || p->f0_hz <= 0.0 || p->f0_hz >= 0.5 * p->fs_hz ||
        p->q <= 0.0) {
        return DFL_ERR_ARG;
    }

    g = tan(DFL_PI * p->f0_hz / p->fs_hz);
    switch (p->ftype) {
    case DFL_FTYPE_BELL: {
        double A = pow(10.0, p->gain_db / 40.0);
        ge = g;
        k = 1.0 / (A * p->q);
        dhp = 0.0;
        dbp = A / p->q - k;
        dlp = 0.0;
        G = 1.0;
        break;
    }
    case DFL_FTYPE_LOW_SHELF: {
        double A = pow(10.0, p->gain_db / 40.0);
        ge = g / sqrt(A);
        k = 1.0 / p->q;
        dhp = 0.0;
        dbp = A / p->q - k;
        dlp = A * A - 1.0;
        G = 1.0;
        break;
    }
    case DFL_FTYPE_HIGH_SHELF: {
        double A = pow(10.0, p->gain_db / 40.0);
        ge = g * sqrt(A);
        k = 1.0 / p->q;
        dhp = A * A - 1.0;
        dbp = A / p->q - k;
        dlp = 0.0;
        G = 1.0;
        break;
    }
    case DFL_FTYPE_HPF:
    case DFL_FTYPE_LPF:
        ge = g;
        k = 1.0 / p->q;
        dhp = 0.0;
        dbp = 0.0;
        dlp = 0.0;
        G = pow(10.0, p->gain_db / 20.0);
        break;
    default:
        return DFL_ERR_ARG;
    }

    a1 = 1.0 / (1.0 + ge * (ge + k));
    a2 = ge * a1;

    out->w[0] = quantize_q233(a1);
    out->w[1] = quantize_q233(a2);
    out->w[2] = quantize_q233(ge / 4.0);
    out->w[3] = quantize_q233(k / 16.0);
    out->w[4] = quantize_q233(dhp / 16.0);
    out->w[5] = quantize_q233(dbp / 16.0);
    out->w[6] = quantize_q233(dlp / 16.0);
    out->w[7] = quantize_q233(G / 16.0);
    out->ftype = p->ftype;
    return DFL_OK;
}

dfl_status_t dfl_quantize_comp(const dfl_comp_params_t *p, dfl_comp_packet_t *out)
{
    double slope, knee;

    if (p == NULL || out == NULL) {
        return DFL_ERR_NULL;
    }
    if (p->fs_hz <= 0.0 || p->ratio < 1.0 || p->knee_db < 0.0 ||
        p->attack_ms <= 0.0 || p->release_ms <= 0.0 || p->rms_ms <= 0.0 ||
        (p->detector != DFL_DET_PEAK && p->detector != DFL_DET_RMS)) {
        return DFL_ERR_ARG;
    }

    slope = 1.0 - (1.0 / p->ratio);
    knee = (p->knee_db >= 1.0) ? (slope / (2.0 * p->knee_db)) : 0.0;

    out->w[0] = quantize_i32_scaled(p->threshold_db, DFL_COMP_GR_FRAC);
    out->w[1] = quantize_i32_scaled(p->knee_db, DFL_COMP_GR_FRAC);
    out->w[2] = quantize_i32_scaled(slope, DFL_COMP_COEFF_FRAC);
    out->w[3] = quantize_i32_scaled(knee, DFL_COMP_COEFF_FRAC);
    out->w[4] = comp_beta_q(p->attack_ms, p->fs_hz);
    out->w[5] = comp_beta_q(p->release_ms, p->fs_hz);
    out->w[6] = comp_beta_q(p->rms_ms, p->fs_hz);
    out->w[7] = quantize_i32_scaled(p->makeup_db, DFL_COMP_GR_FRAC);
    out->detector = p->detector;
    return DFL_OK;
}

/* ------------------------------------------------------------------ */
/* m3a_system_top.sv descriptor packing                                */
/* ------------------------------------------------------------------ */
static dfl_desc_t make_desc(dfl_opcode_t op, uint8_t chan, uint8_t band,
                            uint8_t src, uint8_t addr, uint8_t ftype,
                            uint8_t det, int64_t wdata)
{
    dfl_desc_t d;
    uint64_t u = (uint64_t)wdata;
    d.lo = (uint32_t)(u & 0xFFFFFFFFULL);
    d.hi = (1u << 31) |
           (((uint32_t)(det & 0x1u)) << 23) |
           (((uint32_t)(ftype & 0x7u)) << 20) |
           (((uint32_t)(addr & 0x7u)) << 17) |
           (((uint32_t)(src & 0xFu)) << 13) |
           (((uint32_t)(band & 0x7u)) << 10) |
           (((uint32_t)(chan & 0xFu)) << 6) |
           (((uint32_t)(op & 0x7u)) << 3) |
           ((uint32_t)((u >> 32) & 0x7ULL));
    return d;
}

void dfl_batch_reset(dfl_batch_t *batch)
{
    if (batch != NULL) {
        memset(batch, 0, sizeof(*batch));
    }
}

uint32_t dfl_pack_live_ctrl(uint8_t force_backup, uint8_t auto_recover,
                            uint8_t clear_fault, uint8_t bypass_eq_mask,
                            uint8_t bypass_comp_mask)
{
    return ((uint32_t)(force_backup & 1u) << 0) |
           ((uint32_t)(auto_recover & 1u) << 1) |
           ((uint32_t)(clear_fault & 1u) << 2) |
           ((uint32_t)bypass_eq_mask << 8) |
           ((uint32_t)bypass_comp_mask << 16);
}

dfl_status_t dfl_batch_push_eq_band(dfl_batch_t *batch, uint8_t chan,
                                    uint8_t band, const dfl_eq_params_t *p)
{
    dfl_svf_packet_t pkt;
    dfl_status_t st;
    uint8_t a;

    if (batch == NULL || p == NULL) {
        return DFL_ERR_NULL;
    }
    if (chan >= 16u || band >= 5u) {
        return DFL_ERR_ARG;
    }
    if ((uint8_t)(batch->count + 9u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    st = dfl_quantize_svf(p, &pkt);
    if (st != DFL_OK) {
        return st;
    }
    for (a = 0u; a < 8u; a++) {
        batch->desc[batch->count++] =
            make_desc(DFL_OP_EQ_WE, chan, band, 0u, a,
                      (uint8_t)pkt.ftype, 0u, pkt.w[a]);
    }
    batch->desc[batch->count++] =
        make_desc(DFL_OP_EQ_COMMIT, chan, band, 0u, 0u,
                  (uint8_t)pkt.ftype, 0u, 0);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_comp(dfl_batch_t *batch, uint8_t chan,
                                 const dfl_comp_params_t *p)
{
    dfl_comp_packet_t pkt;
    dfl_status_t st;
    uint8_t a;

    if (batch == NULL || p == NULL) {
        return DFL_ERR_NULL;
    }
    if (chan >= 16u) {
        return DFL_ERR_ARG;
    }
    if ((uint8_t)(batch->count + 9u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    st = dfl_quantize_comp(p, &pkt);
    if (st != DFL_OK) {
        return st;
    }
    for (a = 0u; a < 8u; a++) {
        batch->desc[batch->count++] =
            make_desc(DFL_OP_COMP_WE, chan, 0u, 0u, a, 0u,
                      (uint8_t)pkt.detector, (int64_t)pkt.w[a]);
    }
    batch->desc[batch->count++] =
        make_desc(DFL_OP_COMP_COMMIT, chan, 0u, 0u, 0u, 0u,
                  (uint8_t)pkt.detector, 0);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_route(dfl_batch_t *batch, uint8_t src,
                                  uint8_t dst, uint32_t gain_q230)
{
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (src >= 16u || dst >= 16u || gain_q230 > DCG_Q230_MAX) {
        return DFL_ERR_ARG;
    }
    if ((uint8_t)(batch->count + 1u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    batch->desc[batch->count++] =
        make_desc(DFL_OP_ROUTE_WE, dst, 0u, src, 0u, 0u, 0u, (int64_t)gain_q230);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_route_commit(dfl_batch_t *batch)
{
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if ((uint8_t)(batch->count + 1u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    batch->desc[batch->count++] =
        make_desc(DFL_OP_ROUTE_COMMIT, 0u, 0u, 0u, 0u, 0u, 0u, 0);
    return DFL_OK;
}

dfl_status_t dfl_lower_graph_routes(const dcg_ctx_t *ctx, dfl_batch_t *batch,
                                    uint8_t max_ch)
{
    uint8_t s, d;
    uint8_t pushed = 0u;
    dfl_status_t st;

    if (ctx == NULL || batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (max_ch == 0u || max_ch > 16u ||
        max_ch > ctx->caps.strip_count || max_ch > ctx->caps.bus_count) {
        return DFL_ERR_ARG;
    }

    for (s = 0u; s < max_ch; s++) {
        for (d = 0u; d < max_ch; d++) {
            uint32_t g = ctx->routes[s][DCG_MAX_STRIPS + d];
            if (g != DCG_Q230_MUTE) {
                st = dfl_batch_push_route(batch, s, d, g);
                if (st != DFL_OK) {
                    return st;
                }
                pushed = 1u;
            }
        }
    }
    if (pushed != 0u) {
        return dfl_batch_push_route_commit(batch);
    }
    return DFL_OK;
}

dfl_status_t dfl_batch_to_spi_frames(const dfl_batch_t *batch,
                                     uint8_t reg_base,
                                     uint8_t commit,
                                     uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                     size_t frame_lens_out[],
                                     size_t max_frames,
                                     size_t *num_frames_out)
{
    uint32_t words[2u * DFL_M3A_MAX_DESC];
    size_t total_words, offset = 0u, fidx = 0u;
    uint8_t i;

    if (batch == NULL || frames_out == NULL || frame_lens_out == NULL ||
        num_frames_out == NULL) {
        return DFL_ERR_NULL;
    }
    total_words = (size_t)batch->count * 2u;
    if (total_words == 0u) {
        *num_frames_out = 0u;
        return DFL_OK;
    }
    /* Note: fpga_ctrl_spi default REG_NUM_REGS is 32; callers targeting 64-reg
     * m3a_system_top over SPI must keep reg_base + chunk <= FPGA_SPI_REG_NUM_REGS
     * or extend FPGA_SPI_REG_NUM_REGS when bridging 64-reg banks. */
    if ((size_t)reg_base + total_words > FPGA_SPI_REG_NUM_REGS) {
        return DFL_ERR_BOUNDS;
    }

    for (i = 0u; i < batch->count; i++) {
        words[2u * i]      = batch->desc[i].lo;
        words[2u * i + 1u] = batch->desc[i].hi;
    }

    while (offset < total_words) {
        uint8_t chunk = (uint8_t)((total_words - offset > FPGA_SPI_MAX_WORDS)
                                  ? FPGA_SPI_MAX_WORDS
                                  : (total_words - offset));
        uint8_t is_last = (offset + chunk == total_words) ? 1u : 0u;
        fpga_spi_status_t sst;
        if (fidx >= max_frames) {
            return DFL_ERR_BOUNDS;
        }
        sst = fpga_spi_build_write((uint8_t)(reg_base + offset),
                                   &words[offset],
                                   chunk,
                                   (is_last && commit) ? 1u : 0u,
                                   frames_out[fidx],
                                   FPGA_SPI_MAX_FRAME,
                                   &frame_lens_out[fidx]);
        if (sst != FPGA_SPI_OK) {
            return DFL_ERR_SPI;
        }
        offset += chunk;
        fidx++;
    }
    *num_frames_out = fidx;
    return DFL_OK;
}
