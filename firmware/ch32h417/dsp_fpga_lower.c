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
/* Descriptor packing (m3a_system_top / mixer_fpga_top ECO-006)        */
/* ------------------------------------------------------------------ */
static dfl_desc_t make_desc_stage(dfl_stage_t stage, dfl_opcode_t op,
                                  uint8_t chan, uint8_t band, uint8_t src,
                                  uint8_t addr, uint8_t ftype, uint8_t det,
                                  int64_t wdata)
{
    dfl_desc_t d;
    uint64_t u = (uint64_t)wdata;
    d.lo = (uint32_t)(u & 0xFFFFFFFFULL);
    d.hi = (1u << 31) |
           (((uint32_t)(src & 0x10u)) << 23) |
           (((uint32_t)(chan & 0x10u)) << 22) |
           (((uint32_t)(stage & 0x3u)) << 24) |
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

static dfl_status_t check_stage_target(dfl_target_t target, dfl_stage_t stage)
{
    if ((unsigned)stage > (unsigned)DFL_STAGE_MATRIX) {
        return DFL_ERR_ARG;
    }
    if (target == DFL_TARGET_M3A_SYSTEM_TOP) {
        if (stage != DFL_STAGE_STRIP) {
            return DFL_ERR_ARG; /* m3a_system_top ignores d_hi[25:24] */
        }
        return DFL_OK;
    }
    if (target == DFL_TARGET_MIXER_FPGA_TOP || target == DFL_TARGET_CONSOLE_WIDE) {
        return DFL_OK;
    }
    return DFL_ERR_ARG;
}

uint8_t dfl_next_oneshot_seq(uint8_t prev_seq)
{
    uint8_t s = (uint8_t)(prev_seq & 0xFu);
    s = (uint8_t)((s >= 15u) ? 1u : (s + 1u));
    return s;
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

dfl_status_t dfl_batch_push_eq_band_stage(dfl_batch_t *batch, dfl_target_t target,
                                          dfl_stage_t stage, uint8_t chan,
                                          uint8_t band, const dfl_eq_params_t *p)
{
    dfl_svf_packet_t pkt;
    dfl_status_t st;
    uint8_t a;

    if (batch == NULL || p == NULL) {
        return DFL_ERR_NULL;
    }
    st = check_stage_target(target, stage);
    if (st != DFL_OK) {
        return st;
    }
    if (chan >= (target == DFL_TARGET_CONSOLE_WIDE ? 32u : 16u) || band >= 5u) {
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
            make_desc_stage(stage, DFL_OP_EQ_WE, chan, band, 0u, a,
                            (uint8_t)pkt.ftype, 0u, pkt.w[a]);
    }
    batch->desc[batch->count++] =
        make_desc_stage(stage, DFL_OP_EQ_COMMIT, chan, band, 0u, 0u,
                        (uint8_t)pkt.ftype, 0u, 0);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_comp_stage(dfl_batch_t *batch, dfl_target_t target,
                                       dfl_stage_t stage, uint8_t chan,
                                       const dfl_comp_params_t *p)
{
    dfl_comp_packet_t pkt;
    dfl_status_t st;
    uint8_t a;

    if (batch == NULL || p == NULL) {
        return DFL_ERR_NULL;
    }
    st = check_stage_target(target, stage);
    if (st != DFL_OK) {
        return st;
    }
    if (chan >= (target == DFL_TARGET_CONSOLE_WIDE ? 32u : 16u)) {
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
            make_desc_stage(stage, DFL_OP_COMP_WE, chan, 0u, 0u, a, 0u,
                            (uint8_t)pkt.detector, (int64_t)pkt.w[a]);
    }
    batch->desc[batch->count++] =
        make_desc_stage(stage, DFL_OP_COMP_COMMIT, chan, 0u, 0u, 0u, 0u,
                        (uint8_t)pkt.detector, 0);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_route_stage(dfl_batch_t *batch, dfl_target_t target,
                                        dfl_stage_t stage, uint8_t src,
                                        uint8_t dst, uint32_t gain_q230)
{
    dfl_status_t st;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    st = check_stage_target(target, stage);
    if (st != DFL_OK) {
        return st;
    }
    unsigned limit = target == DFL_TARGET_CONSOLE_WIDE ? 32u : 16u;
    if (src >= limit || dst >= limit || gain_q230 > DCG_Q230_MAX) {
        return DFL_ERR_ARG;
    }
    if ((uint8_t)(batch->count + 1u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    batch->desc[batch->count++] =
        make_desc_stage(stage, DFL_OP_ROUTE_WE, dst, 0u, src, 0u, 0u, 0u,
                        (int64_t)gain_q230);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_route_commit_stage(dfl_batch_t *batch,
                                               dfl_target_t target,
                                               dfl_stage_t stage)
{
    dfl_status_t st;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    st = check_stage_target(target, stage);
    if (st != DFL_OK) {
        return st;
    }
    if ((uint8_t)(batch->count + 1u) > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    batch->desc[batch->count++] =
        make_desc_stage(stage, DFL_OP_ROUTE_COMMIT, 0u, 0u, 0u, 0u, 0u, 0u, 0);
    return DFL_OK;
}

dfl_status_t dfl_batch_push_eq_band(dfl_batch_t *batch, uint8_t chan,
                                    uint8_t band, const dfl_eq_params_t *p)
{
    return dfl_batch_push_eq_band_stage(batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                        DFL_STAGE_STRIP, chan, band, p);
}

dfl_status_t dfl_batch_push_comp(dfl_batch_t *batch, uint8_t chan,
                                 const dfl_comp_params_t *p)
{
    return dfl_batch_push_comp_stage(batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                     DFL_STAGE_STRIP, chan, p);
}

dfl_status_t dfl_batch_push_route(dfl_batch_t *batch, uint8_t src,
                                  uint8_t dst, uint32_t gain_q230)
{
    return dfl_batch_push_route_stage(batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                      DFL_STAGE_STRIP, src, dst, gain_q230);
}

dfl_status_t dfl_batch_push_route_commit(dfl_batch_t *batch)
{
    return dfl_batch_push_route_commit_stage(batch, DFL_TARGET_M3A_SYSTEM_TOP,
                                             DFL_STAGE_STRIP);
}

/* ------------------------------------------------------------------ */
/* ECO-006 extended descriptors (DFL_OP_EXT = 7)                       */
/* ------------------------------------------------------------------ */
dfl_status_t dfl_batch_push_insert_commit(dfl_batch_t *batch, dfl_stage_t stage,
                                          uint8_t chan,
                                          const dfl_insert_cfg_t *cfg)
{
    dfl_desc_t d;
    if (batch == NULL || cfg == NULL) {
        return DFL_ERR_NULL;
    }
    if ((unsigned)stage > (unsigned)DFL_STAGE_MATRIX || chan >= 16u) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = ((uint32_t)cfg->bus_zd_mask << 16) |
           ((uint32_t)cfg->src_id << 8) |
           ((uint32_t)cfg->dst_id);
    d.hi = (1u << 31) |
           (((uint32_t)stage & 0x3u) << 24) |
           (((uint32_t)(cfg->ext_rt ? 1u : 0u)) << 12) |
           (((uint32_t)(cfg->tap_post ? 1u : 0u)) << 11) |
           (((uint32_t)(cfg->en ? 1u : 0u)) << 10) |
           (((uint32_t)chan & 0xFu) << 6) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_INS_COMMIT & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_patch(dfl_batch_t *batch, uint8_t map, uint8_t slot, uint16_t value)
{
    if (!batch) return DFL_ERR_NULL;
    if (map >= 6u || slot >= 32u || value > 256u ||
        (map == 5u && value > 1u && value != 256u)) return DFL_ERR_ARG;
    if (batch->count >= DFL_M3A_MAX_DESC) return DFL_ERR_FULL;
    batch->desc[batch->count].lo = value;
    batch->desc[batch->count++].hi = (1u << 31) | ((uint32_t)map << 14) |
        (1u << 13) | ((uint32_t)slot << 8) | (3u << 6) |
        (DFL_OP_EXT << 3) | DFL_EXT_BYPASS_MASK;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_strip_delay(dfl_batch_t *batch, uint8_t strip, uint16_t delay)
{
    if (!batch) return DFL_ERR_NULL;
    if (strip >= DCG_MAX_STRIPS || delay > DCG_MAX_DELAY_SAMPLES) return DFL_ERR_ARG;
    if (batch->count >= DFL_M3A_MAX_DESC) return DFL_ERR_FULL;
    batch->desc[batch->count].lo = delay;
    batch->desc[batch->count++].hi = (1u << 31) | ((uint32_t)strip << 8) |
        (3u << 6) | (DFL_OP_EXT << 3) | DFL_EXT_BYPASS_MASK;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_bypass_mask(dfl_batch_t *batch, dfl_stage_t stage,
                                        uint8_t kind, uint32_t mask)
{
    if (!batch) return DFL_ERR_NULL;
    if ((unsigned)stage > DFL_STAGE_MATRIX || kind > 2u ||
        (stage == DFL_STAGE_MATRIX && kind != 2u)) return DFL_ERR_ARG;
    if (batch->count >= DFL_M3A_MAX_DESC) return DFL_ERR_FULL;
    batch->desc[batch->count].lo = mask;
    batch->desc[batch->count++].hi = (1u << 31) | ((uint32_t)stage << 24) |
        ((uint32_t)kind << 6) | (DFL_OP_EXT << 3) | DFL_EXT_BYPASS_MASK;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_insert_bypass(dfl_batch_t *batch, dfl_stage_t stage,
                                          uint16_t bypass_mask)
{
    dfl_desc_t d;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if ((unsigned)stage > (unsigned)DFL_STAGE_MATRIX) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = (uint32_t)bypass_mask;
    d.hi = (1u << 31) |
           (((uint32_t)stage & 0x3u) << 24) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_INS_BYPASS & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_insert_fault_clear(dfl_batch_t *batch,
                                               uint8_t stage_mask,
                                               uint8_t cmd_seq)
{
    dfl_desc_t d;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (cmd_seq == 0u || cmd_seq > 15u) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = (uint32_t)(stage_mask & 0xFu);
    d.hi = (1u << 31) |
           (((uint32_t)cmd_seq & 0xFu) << 26) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_INS_FAULT_CLR & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_pdc_global(dfl_batch_t *batch, uint8_t bus_en,
                                       uint16_t pdc_cap, uint16_t ch_en_mask)
{
    dfl_desc_t d;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (pdc_cap > DFL_MAX_DELAY_SAMPLES) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = ((uint32_t)ch_en_mask << 16) |
           (((uint32_t)pdc_cap & 0x7FFu) << 1) |
           ((uint32_t)(bus_en ? 1u : 0u));
    d.hi = (1u << 31) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_PDC_GLOBAL & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_pdc_chan(dfl_batch_t *batch, uint8_t chan,
                                     const dfl_pdc_chan_cfg_t *cfg)
{
    dfl_desc_t d;
    if (batch == NULL || cfg == NULL) {
        return DFL_ERR_NULL;
    }
    if (chan >= 16u ||
        cfg->d_manual > DFL_MAX_DELAY_SAMPLES ||
        cfg->l_internal > DFL_MAX_DELAY_SAMPLES ||
        cfg->ext_insert_latency > DFL_MAX_DELAY_SAMPLES) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = (((uint32_t)cfg->ext_insert_latency & 0x3FFu) << 22) |
           (((uint32_t)cfg->l_internal & 0x7FFu) << 11) |
           ((uint32_t)cfg->d_manual & 0x7FFu);
    d.hi = (1u << 31) |
           (((uint32_t)(cfg->insert_lat_use_ext ? 1u : 0u)) << 11) |
           (((uint32_t)((cfg->ext_insert_latency >> 10) & 1u)) << 10) |
           (((uint32_t)chan & 0xFu) << 6) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_PDC_CHAN & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_pdc_ping_thresh(dfl_batch_t *batch,
                                            uint32_t thresh_q23)
{
    dfl_desc_t d;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (thresh_q23 > 0x00FFFFFFu) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = thresh_q23 & 0x00FFFFFFu;
    d.hi = (1u << 31) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_PDC_PING_THRESH & 0x7u);
    batch->desc[batch->count++] = d;
    return DFL_OK;
}

dfl_status_t dfl_batch_push_pdc_ping_cmd(dfl_batch_t *batch,
                                         uint16_t start_mask,
                                         uint16_t abort_mask,
                                         uint8_t cmd_seq)
{
    dfl_desc_t d;
    if (batch == NULL) {
        return DFL_ERR_NULL;
    }
    if (cmd_seq == 0u || cmd_seq > 15u) {
        return DFL_ERR_ARG;
    }
    if (batch->count >= DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    d.lo = ((uint32_t)abort_mask << 16) | (uint32_t)start_mask;
    d.hi = (1u << 31) |
           (((uint32_t)cmd_seq & 0xFu) << 26) |
           (((uint32_t)DFL_OP_EXT & 0x7u) << 3) |
           ((uint32_t)DFL_EXT_PDC_PING_CMD & 0x7u);
    batch->desc[batch->count++] = d;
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

dfl_status_t dfl_batch_to_spi_frames_ex(const dfl_batch_t *batch,
                                        uint8_t reg_base,
                                        uint8_t bank_regs,
                                        uint8_t prev_desc_count,
                                        uint8_t commit,
                                        uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                        size_t frame_lens_out[],
                                        size_t max_frames,
                                        size_t *num_frames_out)
{
    uint32_t words[2u * DFL_M3A_MAX_DESC];
    size_t total_words, offset = 0u, fidx = 0u;
    uint8_t emit_desc, i;

    if (batch == NULL || frames_out == NULL || frame_lens_out == NULL ||
        num_frames_out == NULL) {
        return DFL_ERR_NULL;
    }
    if (bank_regs != FPGA_SPI_REG_NUM_REGS &&
        bank_regs != FPGA_SPI_REG_NUM_REGS_64) {
        return DFL_ERR_ARG;
    }
    emit_desc = (batch->count > prev_desc_count) ? batch->count : prev_desc_count;
    if (emit_desc == 0u) {
        *num_frames_out = 0u;
        return DFL_OK;
    }
    if (batch->count > DFL_M3A_MAX_DESC || emit_desc > DFL_M3A_MAX_DESC) {
        return DFL_ERR_FULL;
    }
    total_words = (size_t)emit_desc * 2u;
    if ((size_t)reg_base + total_words > (size_t)bank_regs) {
        return DFL_ERR_BOUNDS;
    }

    for (i = 0u; i < batch->count; i++) {
        words[2u * i]      = batch->desc[i].lo;
        words[2u * i + 1u] = batch->desc[i].hi;
    }
    /* Zero-fill unused trailing slots so stale descriptors never replay */
    for (i = batch->count; i < emit_desc; i++) {
        words[2u * i]      = 0u;
        words[2u * i + 1u] = 0u;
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
        sst = fpga_spi_build_write_ex((uint8_t)(reg_base + offset),
                                      &words[offset],
                                      chunk,
                                      (is_last && commit) ? 1u : 0u,
                                      bank_regs,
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

dfl_status_t dfl_batch_to_spi_frames(const dfl_batch_t *batch,
                                     uint8_t reg_base,
                                     uint8_t commit,
                                     uint8_t frames_out[][FPGA_SPI_MAX_FRAME],
                                     size_t frame_lens_out[],
                                     size_t max_frames,
                                     size_t *num_frames_out)
{
    return dfl_batch_to_spi_frames_ex(batch, reg_base, FPGA_SPI_REG_NUM_REGS,
                                      0u, commit, frames_out, frame_lens_out,
                                      max_frames, num_frames_out);
}

/* ------------------------------------------------------------------ */
/* ECO-006 RO telemetry read-frame builder & decoders                  */
/* ------------------------------------------------------------------ */
dfl_status_t dfl_build_telem_read(uint8_t addr, uint8_t bank_regs,
                                  uint8_t out_hdr[4])
{
    fpga_spi_status_t sst;
    if (out_hdr == NULL) {
        return DFL_ERR_NULL;
    }
    if (addr < FPGA_SPI_ADDR_BRIDGE) {
        return DFL_ERR_ARG;
    }
    sst = fpga_spi_build_read_ex(addr, 1u, 0u, bank_regs, out_hdr);
    return (sst == FPGA_SPI_OK) ? DFL_OK : DFL_ERR_SPI;
}

dfl_status_t dfl_decode_top_caps(uint32_t w, dfl_top_caps_t *out)
{
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->n_strips = (uint8_t)(w & 0xFFu);
    out->n_buses  = (uint8_t)((w >> 8) & 0xFFu);
    out->n_main   = (uint8_t)((w >> 16) & 0xFFu);
    out->n_matrix = (uint8_t)((w >> 24) & 0xFFu);
    return DFL_OK;
}

dfl_status_t dfl_decode_pdc_caps(uint32_t w, dfl_pdc_caps_t *out)
{
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->pdc_max_delay = (uint16_t)(w & 0xFFFFu);
    out->num_regs      = (uint8_t)((w >> 16) & 0xFFu);
    out->abi_version   = (uint8_t)((w >> 24) & 0xFFu);
    return DFL_OK;
}

dfl_status_t dfl_decode_ins_status(uint32_t w_status, uint32_t w_fchan,
                                   uint32_t w_rej01, uint32_t w_rej23,
                                   uint32_t w_byp01, uint32_t w_byp23,
                                   dfl_ins_status_t *out)
{
    unsigned s;
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->cfg_ready_mask     = (uint8_t)(w_status & 0xFu);
    out->fault_latched_mask = (uint8_t)((w_status >> 4) & 0xFu);
    out->any_fault_latched  = (uint8_t)((w_status >> 8) & 0x1u);
    out->con_replay_busy    = (uint8_t)((w_status >> 9) & 0x1u);
    out->sat_sticky         = (uint8_t)((w_status >> 10) & 0x1u);
    out->sat_any            = (uint8_t)((w_status >> 11) & 0x1u);
    out->last_fclr_seq      = (uint8_t)((w_status >> 20) & 0xFu);
    out->last_ping_seq      = (uint8_t)((w_status >> 24) & 0xFu);
    for (s = 0u; s < 4u; s++) {
        out->fault_code[s] =
            (dfl_ins_fault_code_t)((w_status >> (12u + 2u * s)) & 0x3u);
        out->fault_chan[s] = (uint8_t)((w_fchan >> (8u * s)) & 0xFFu);
    }
    out->reject_count[0] = (uint16_t)(w_rej01 & 0xFFFFu);
    out->reject_count[1] = (uint16_t)((w_rej01 >> 16) & 0xFFFFu);
    out->reject_count[2] = (uint16_t)(w_rej23 & 0xFFFFu);
    out->reject_count[3] = (uint16_t)((w_rej23 >> 16) & 0xFFFFu);
    out->bypass_mask[0]  = (uint16_t)(w_byp01 & 0xFFFFu);
    out->bypass_mask[1]  = (uint16_t)((w_byp01 >> 16) & 0xFFFFu);
    out->bypass_mask[2]  = (uint16_t)(w_byp23 & 0xFFFFu);
    out->bypass_mask[3]  = (uint16_t)((w_byp23 >> 16) & 0xFFFFu);
    return DFL_OK;
}

dfl_status_t dfl_decode_ins_act_cfg(uint32_t w, dfl_ins_act_cfg_t *out)
{
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->dst_id   = (uint8_t)(w & 0xFFu);
    out->src_id   = (uint8_t)((w >> 8) & 0xFFu);
    out->en       = (uint8_t)((w >> 16) & 0x1u);
    out->tap_post = (uint8_t)((w >> 17) & 0x1u);
    out->ext_rt   = (uint8_t)((w >> 18) & 0x1u);
    out->bypass   = (uint8_t)((w >> 19) & 0x1u);
    return DFL_OK;
}

dfl_status_t dfl_decode_pdc_status(uint32_t w_stat, uint32_t w_fl0,
                                   uint32_t w_pf0, uint32_t w_pf1,
                                   uint32_t w_mask, uint32_t w_thresh,
                                   dfl_pdc_status_t *out)
{
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->group_l_max       = (uint16_t)(w_stat & 0x0FFFu);
    out->bus_en            = (uint8_t)((w_stat >> 12) & 0x1u);
    out->pdc_cap           = (uint16_t)((w_stat >> 16) & 0x07FFu);
    out->clamped_mask      = (uint16_t)(w_fl0 & 0xFFFFu);
    out->xfade_active_mask = (uint16_t)((w_fl0 >> 16) & 0xFFFFu);
    out->ping_busy_mask    = (uint16_t)(w_pf0 & 0xFFFFu);
    out->ping_mute_mask    = (uint16_t)((w_pf0 >> 16) & 0xFFFFu);
    out->ping_valid_mask   = (uint16_t)(w_pf1 & 0xFFFFu);
    out->ping_timeout_mask = (uint16_t)((w_pf1 >> 16) & 0xFFFFu);
    out->ch_en_mask        = (uint16_t)(w_mask & 0xFFFFu);
    out->use_ext_mask      = (uint16_t)((w_mask >> 16) & 0xFFFFu);
    out->ping_thresh       = w_thresh & 0x00FFFFFFu;
    return DFL_OK;
}

dfl_status_t dfl_decode_pdc_ch_status(uint32_t w_delay, uint32_t w_ping,
                                      dfl_pdc_ch_status_t *out)
{
    if (out == NULL) {
        return DFL_ERR_NULL;
    }
    out->target_delay       = (uint16_t)(w_delay & 0x07FFu);
    out->active_delay       = (uint16_t)((w_delay >> 11) & 0x07FFu);
    out->xfade_pos          = (uint8_t)((w_delay >> 22) & 0x3Fu);
    out->clamped            = (uint8_t)((w_delay >> 28) & 0x1u);
    out->xfade_active       = (uint8_t)((w_delay >> 29) & 0x1u);
    out->in_sat             = (uint8_t)((w_delay >> 30) & 0x1u);
    out->sat                = (uint8_t)((w_delay >> 31) & 0x1u);
    out->ping_latency       = (uint16_t)(w_ping & 0x07FFu);
    out->ping_valid         = (uint8_t)((w_ping >> 11) & 0x1u);
    out->ping_busy          = (uint8_t)((w_ping >> 12) & 0x1u);
    out->ping_mute          = (uint8_t)((w_ping >> 13) & 0x1u);
    out->ping_timeout       = (uint8_t)((w_ping >> 14) & 0x1u);
    out->insert_lat_use_ext = (uint8_t)((w_ping >> 15) & 0x1u);
    out->d_manual           = (uint16_t)((w_ping >> 16) & 0x07FFu);
    return DFL_OK;
}
