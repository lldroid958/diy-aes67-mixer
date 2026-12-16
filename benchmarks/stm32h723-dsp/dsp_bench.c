#include "dsp_bench.h"
#include <string.h>
#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifdef BENCH_HOST
#include <time.h>
static inline uint32_t cyc_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000000000ULL + ts.tv_nsec);
}
#define CYC_NOW() cyc_now()
#define IRQ_OFF() ((void)0)
#define IRQ_ON()  ((void)0)
#else
#define DEMCR_REG      (*(volatile uint32_t *)0xE000EDFCUL)
#define DWT_CTRL_REG   (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG (*(volatile uint32_t *)0xE0001004UL)
#define DEMCR_TRCENA_MSK    (1UL << 24)
#define DWT_CTRL_CYCCNT_MSK (1UL << 0)
#define CYC_NOW() DWT_CYCCNT_REG
#define IRQ_OFF() __asm volatile("cpsid i" ::: "memory")
#define IRQ_ON()  __asm volatile("cpsie i" ::: "memory")
#endif

#define NSTR BENCH_NUM_STRIPS
#define NBUS BENCH_NUM_BUSES
#define NMTX BENCH_NUM_MATRIX
#define BLK  BENCH_MAX_BLOCK
#define DMASK (BENCH_DELAY_LEN - 1U)
#define PATLEN 4096U

#ifdef BENCH_COVERAGE
volatile uint32_t g_cov_comp_over, g_cov_comp_under,
                 g_cov_comp_attack, g_cov_out_nonzero;
#endif

/* ---- State ---------------------------------------------------------- */
static BENCH_DTCM_DATA q31_biquad_t s_strip_eq[NSTR][BENCH_PEQ_STAGES];
static BENCH_DTCM_DATA q31_comp_t s_strip_comp[NSTR];
static BENCH_DTCM_DATA strip_misc_t s_strip_misc[NSTR];
static BENCH_AXI_DATA int32_t s_delay[NSTR][BENCH_DELAY_LEN];
static BENCH_DTCM_DATA int32_t s_ch_io[NSTR][BLK];
static BENCH_DTCM_DATA int32_t s_send_in[BLK][NSTR];
static BENCH_DTCM_DATA int32_t s_send_g[NBUS][NSTR];
static BENCH_DTCM_DATA int32_t s_sparse_g[NBUS][BENCH_SPARSE_SENDS_PER_BUS];
static BENCH_DTCM_DATA uint8_t s_sparse_i[NBUS][BENCH_SPARSE_SENDS_PER_BUS];
static BENCH_DTCM_DATA int32_t s_bus_buf[NBUS][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_bus_eq[NBUS][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t s_bus_comp[NBUS];
static BENCH_DTCM_DATA strip_misc_t s_bus_misc[NBUS];
static BENCH_DTCM_DATA int32_t s_main_g[2][NBUS];
static BENCH_DTCM_DATA int32_t s_main_buf[2][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_main_eq[2][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t s_main_comp[2];
static BENCH_DTCM_DATA strip_misc_t s_main_misc[2];
static BENCH_DTCM_DATA int32_t s_mtx_g[NMTX][NBUS + 2U];
static BENCH_DTCM_DATA int32_t s_mtx_buf[NMTX][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_mtx_eq[NMTX][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t s_mtx_comp[NMTX];
static BENCH_DTCM_DATA strip_misc_t s_mtx_misc[NMTX];
static BENCH_DTCM_DATA int32_t s_pattern[PATLEN];

/* Isolated micro-benchmark instances */
static BENCH_DTCM_DATA q31_biquad_t s_iso_eq[BENCH_PEQ_STAGES];
static BENCH_DTCM_DATA f64_biquad_t s_iso_f64;
static BENCH_DTCM_DATA q31_comp_t s_iso_comp;
static BENCH_DTCM_DATA int32_t s_iso_q31[BLK];
static BENCH_DTCM_DATA double s_iso_f64buf[BLK];

/* ---- Helpers -------------------------------------------------------- */
static inline int32_t sat_q31(int64_t acc)
{
    if (acc > 2147483647LL)  { return 2147483647L; }
    if (acc < -2147483648LL) { return (int32_t)(-2147483648LL); }
    return (int32_t)acc;
}

static int32_t to_q30(double v)
{
    double s = v * 1073741824.0;
    if (s > 2147483647.0)  { s = 2147483647.0; }
    if (s < -2147483648.0) { s = -2147483648.0; }
    return (int32_t)lrint(s);
}

static uint32_t s_lcg = 12345U;
static uint32_t lcg(void)
{
    s_lcg = s_lcg * 1664525U + 1013904223U;
    return s_lcg >> 8;
}

static void set_coeffs(q31_biquad_t *q,
                       double b0, double b1, double b2,
                       double a0, double a1, double a2)
{
    q->b0 = to_q30(b0 / a0);
    q->b1 = to_q30(b1 / a0);
    q->b2 = to_q30(b2 / a0);
    q->a1 = to_q30(a1 / a0);
    q->a2 = to_q30(a2 / a0);
    q->x1 = q->x2 = q->y1 = q->y2 = 0;
}

static void make_hpf(q31_biquad_t *q, double fc, double qf)
{
    const double w0 = 2.0 * M_PI * fc / (double)BENCH_SAMPLE_RATE_HZ;
    const double c = cos(w0), al = sin(w0) / (2.0 * qf);
    set_coeffs(q, (1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0,
               1.0 + al, -2.0 * c, 1.0 - al);
}

static void make_peq(q31_biquad_t *q, double fc, double gain_db, double qf)
{
    const double A = pow(10.0, gain_db / 40.0);
    const double w0 = 2.0 * M_PI * fc / (double)BENCH_SAMPLE_RATE_HZ;
    const double c = cos(w0), al = sin(w0) / (2.0 * qf);
    set_coeffs(q, 1.0 + al * A, -2.0 * c, 1.0 - al * A,
               1.0 + al / A, -2.0 * c, 1.0 - al / A);
}

static void init_comp(q31_comp_t *c)
{
    c->env_q31 = 0;
    c->gain_q31 = 2147483647L;
    c->thresh_q31 = (int32_t)(0.1 * 2147483648.0);
    c->ratio_q31 = (int32_t)(0.75 * 2147483648.0);
    c->atk_coeff_q31 =
        (int32_t)((1.0 - exp(-1.0 / (0.005 * 48000.0))) * 2147483648.0);
    c->rel_coeff_q31 =
        (int32_t)((1.0 - exp(-1.0 / (0.100 * 48000.0))) * 2147483648.0);
}

static void init_misc(strip_misc_t *m, uint32_t idx)
{
    m->trim_q31 = (int32_t)(0.9 * 2147483648.0);
    m->meter = 0;
    m->wr = 0U;
    m->dly = 16U * (idx + 1U);
}

static void init_eq_set(q31_biquad_t *eq, uint32_t stages, uint32_t idx)
{
    static const double fc[4] = { 250.0, 1000.0, 4000.0, 10000.0 };
    const double skew = 1.0 + 0.01 * (double)idx;
    uint32_t s = 0U;
    if (stages == BENCH_PEQ_STAGES) {
        make_hpf(&eq[s++], 80.0 * skew, 0.7071);
    }
    for (uint32_t k = 0U; k < 4U; ++k) {
        make_peq(&eq[s++], fc[k] * skew, (k & 1U) ? -3.0 : 3.0, 1.0);
    }
}

/* ---- DSP kernels (ITCM) --------------------------------------------- */
BENCH_ITCM_FUNC static void q31_biquad_chain(
    int32_t *buf, uint32_t n_samples, q31_biquad_t *stages, uint32_t n_stages)
{
    for (uint32_t s = 0U; s < n_stages; ++s) {
        q31_biquad_t *st = &stages[s];
        int32_t x1 = st->x1, x2 = st->x2;
        int32_t y1 = st->y1, y2 = st->y2;
        for (uint32_t i = 0U; i < n_samples; ++i) {
            int32_t x0 = buf[i];
            int64_t acc = (int64_t)st->b0 * x0
                        + (int64_t)st->b1 * x1
                        + (int64_t)st->b2 * x2
                        - (int64_t)st->a1 * y1
                        - (int64_t)st->a2 * y2;
            int32_t y0 = sat_q31(acc >> 30);
            x2 = x1; x1 = x0;
            y2 = y1; y1 = y0;
            buf[i] = y0;
        }
        st->x1 = x1; st->x2 = x2;
        st->y1 = y1; st->y2 = y2;
    }
}

BENCH_ITCM_FUNC static void f64_biquad_hpf(
    double *buf, uint32_t n_samples, f64_biquad_t *st)
{
    double x1 = st->x1, x2 = st->x2;
    double y1 = st->y1, y2 = st->y2;
    for (uint32_t i = 0U; i < n_samples; ++i) {
        double x0 = buf[i];
        double y0 = st->b0 * x0 + st->b1 * x1 + st->b2 * x2
                  - st->a1 * y1 - st->a2 * y2;
        x2 = x1; x1 = x0;
        y2 = y1; y1 = y0;
        buf[i] = y0;
    }
    st->x1 = x1; st->x2 = x2;
    st->y1 = y1; st->y2 = y2;
}

BENCH_ITCM_FUNC static void q31_compressor(
    int32_t *buf, uint32_t n_samples, q31_comp_t *c)
{
    int32_t env = c->env_q31;
    int32_t gain = c->gain_q31;
    for (uint32_t i = 0U; i < n_samples; ++i) {
        int32_t x = buf[i];
        int32_t abs_x = (x < 0) ? -x : x;
        int32_t coeff = (abs_x > env) ? c->atk_coeff_q31 : c->rel_coeff_q31;
#ifdef BENCH_COVERAGE
        if (abs_x > env) { g_cov_comp_attack++; }
#endif
        env += (int32_t)(((int64_t)(abs_x - env) * coeff) >> 31);
        if (env > c->thresh_q31) {
#ifdef BENCH_COVERAGE
            g_cov_comp_over++;
#endif
            int32_t over = env - c->thresh_q31;
            int32_t red = (int32_t)(((int64_t)over * c->ratio_q31) >> 31);
            int32_t target = 2147483647L - red;
            gain += (int32_t)(((int64_t)(target - gain) * c->atk_coeff_q31) >> 31);
        } else {
#ifdef BENCH_COVERAGE
            g_cov_comp_under++;
#endif
            gain += (int32_t)(((int64_t)(2147483647L - gain) * c->rel_coeff_q31) >> 31);
        }
        buf[i] = (int32_t)(((int64_t)x * gain) >> 31);
    }
    c->env_q31 = env;
    c->gain_q31 = gain;
}

BENCH_ITCM_FUNC static void strip_misc(
    int32_t *buf, uint32_t n_samples, strip_misc_t *m, int32_t *dl)
{
    const int32_t trim = m->trim_q31;
    uint32_t wr = m->wr;
    int32_t meter = m->meter;
    for (uint32_t i = 0U; i < n_samples; ++i) {
        int32_t x = (int32_t)(((int64_t)buf[i] * trim) >> 31);
        if (dl != 0) {
            dl[wr & DMASK] = x;
            x = dl[(wr - m->dly) & DMASK];
            ++wr;
        }
        int32_t ax = (x < 0) ? -x : x;
        meter = (ax > meter) ? ax : (meter - (meter >> 12));
        buf[i] = x;
    }
    m->wr = wr;
    m->meter = meter;
}

/* ---- Full-chain passes ---------------------------------------------- */
BENCH_ITCM_FUNC static void dsp1_block(uint32_t n)
{
    for (uint32_t c = 0U; c < NSTR; ++c) {
        q31_biquad_chain(s_ch_io[c], n, s_strip_eq[c], BENCH_PEQ_STAGES);
        q31_compressor(s_ch_io[c], n, &s_strip_comp[c]);
        strip_misc(s_ch_io[c], n, &s_strip_misc[c], s_delay[c]);
    }
}

BENCH_ITCM_FUNC static void sends_dense(uint32_t n)
{
    for (uint32_t b = 0U; b < NBUS; ++b) {
        const int32_t *g = s_send_g[b];
        for (uint32_t i = 0U; i < n; ++i) {
            const int32_t *x = s_send_in[i];
            int64_t acc = 0;
            for (uint32_t c = 0U; c < NSTR; ++c) {
                acc += (int64_t)g[c] * x[c];
            }
            s_bus_buf[b][i] = sat_q31(acc >> 30);
        }
    }
}

BENCH_ITCM_FUNC static void sends_sparse(uint32_t n)
{
    for (uint32_t b = 0U; b < NBUS; ++b) {
        const int32_t *g = s_sparse_g[b];
        const uint8_t *ix = s_sparse_i[b];
        for (uint32_t i = 0U; i < n; ++i) {
            const int32_t *x = s_send_in[i];
            int64_t acc = 0;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
            for (uint32_t k = 0U; k < BENCH_SPARSE_SENDS_PER_BUS; ++k) {
                acc += (int64_t)g[k] * x[ix[k]];
            }
            s_bus_buf[b][i] = sat_q31(acc >> 30);
        }
    }
}

BENCH_ITCM_FUNC static void buses_process(uint32_t n)
{
    for (uint32_t b = 0U; b < NBUS; ++b) {
        q31_biquad_chain(s_bus_buf[b], n, s_bus_eq[b], BENCH_BUS_STAGES);
        q31_compressor(s_bus_buf[b], n, &s_bus_comp[b]);
        strip_misc(s_bus_buf[b], n, &s_bus_misc[b], 0);
    }
}

BENCH_ITCM_FUNC static void main_matrix_process(uint32_t n)
{
    int64_t acc[2][BLK];
    memset(acc, 0, sizeof acc);
    for (uint32_t b = 0U; b < NBUS; ++b) {
        const int32_t gl = s_main_g[0][b], gr = s_main_g[1][b];
        for (uint32_t i = 0U; i < n; ++i) {
            acc[0][i] += (int64_t)gl * s_bus_buf[b][i];
            acc[1][i] += (int64_t)gr * s_bus_buf[b][i];
        }
    }
    for (uint32_t k = 0U; k < 2U; ++k) {
        for (uint32_t i = 0U; i < n; ++i) {
            s_main_buf[k][i] = sat_q31(acc[k][i] >> 30);
        }
        q31_biquad_chain(s_main_buf[k], n, s_main_eq[k], BENCH_BUS_STAGES);
        q31_compressor(s_main_buf[k], n, &s_main_comp[k]);
        strip_misc(s_main_buf[k], n, &s_main_misc[k], 0);
    }
    for (uint32_t m = 0U; m < NMTX; ++m) {
        int64_t ma[BLK];
        memset(ma, 0, sizeof ma);
        for (uint32_t b = 0U; b < NBUS; ++b) {
            const int32_t g = s_mtx_g[m][b];
            for (uint32_t i = 0U; i < n; ++i) {
                ma[i] += (int64_t)g * s_bus_buf[b][i];
            }
        }
        for (uint32_t k = 0U; k < 2U; ++k) {
            const int32_t g = s_mtx_g[m][NBUS + k];
            for (uint32_t i = 0U; i < n; ++i) {
                ma[i] += (int64_t)g * s_main_buf[k][i];
            }
        }
        for (uint32_t i = 0U; i < n; ++i) {
            s_mtx_buf[m][i] = sat_q31(ma[i] >> 30);
        }
        q31_biquad_chain(s_mtx_buf[m], n, s_mtx_eq[m], BENCH_BUS_STAGES);
        q31_compressor(s_mtx_buf[m], n, &s_mtx_comp[m]);
        strip_misc(s_mtx_buf[m], n, &s_mtx_misc[m], 0);
    }
}

/* ---- Setup ---------------------------------------------------------- */
void dsp_bench_init_dwt(void)
{
#ifndef BENCH_HOST
    DEMCR_REG |= DEMCR_TRCENA_MSK;
    DWT_CYCCNT_REG = 0U;
    DWT_CTRL_REG |= DWT_CTRL_CYCCNT_MSK;
#endif
}

void dsp_bench_init(void)
{
    dsp_bench_init_dwt();
    memset(s_delay, 0, sizeof s_delay);

    static const double amp[6] = { 0.02, 0.30, 0.05, 0.35, 0.01, 0.25 };
    for (uint32_t i = 0U; i < PATLEN; ++i) {
        const double t = (double)i / (double)BENCH_SAMPLE_RATE_HZ;
        const double a = amp[(i / 512U) % 6U];
        const double v = a * (0.5 * sin(2.0 * M_PI * 220.0 * t)
                            + 0.3 * sin(2.0 * M_PI * 1300.0 * t)
                            + 0.2 * sin(2.0 * M_PI * 7000.0 * t));
        s_pattern[i] = (int32_t)(v * 2147483647.0);
    }

    for (uint32_t c = 0U; c < NSTR; ++c) {
        init_eq_set(s_strip_eq[c], BENCH_PEQ_STAGES, c);
        init_comp(&s_strip_comp[c]);
        init_misc(&s_strip_misc[c], c);
    }
    for (uint32_t b = 0U; b < NBUS; ++b) {
        init_eq_set(s_bus_eq[b], BENCH_BUS_STAGES, b);
        init_comp(&s_bus_comp[b]);
        init_misc(&s_bus_misc[b], b);
        s_bus_misc[b].dly = 0U;
        for (uint32_t c = 0U; c < NSTR; ++c) {
            s_send_g[b][c] = (int32_t)((lcg() << 4) & 0x0FFFFFFFUL);
        }
        for (uint32_t k = 0U; k < BENCH_SPARSE_SENDS_PER_BUS; ++k) {
            const uint32_t idx = (b * 7U + k * 4U) % NSTR;
            s_sparse_i[b][k] = (uint8_t)idx;
            s_sparse_g[b][k] = s_send_g[b][idx];
        }
        s_main_g[0][b] = 1 << 28;
        s_main_g[1][b] = 1 << 28;
    }
    for (uint32_t k = 0U; k < 2U; ++k) {
        init_eq_set(s_main_eq[k], BENCH_BUS_STAGES, k);
        init_comp(&s_main_comp[k]);
        init_misc(&s_main_misc[k], k);
        s_main_misc[k].dly = 0U;
    }
    for (uint32_t m = 0U; m < NMTX; ++m) {
        init_eq_set(s_mtx_eq[m], BENCH_BUS_STAGES, m);
        init_comp(&s_mtx_comp[m]);
        init_misc(&s_mtx_misc[m], m);
        s_mtx_misc[m].dly = 0U;
        for (uint32_t k = 0U; k < NBUS + 2U; ++k) {
            s_mtx_g[m][k] = 1 << 28;
        }
    }

    /* Isolated micro-benchmark instances */
    init_eq_set(s_iso_eq, BENCH_PEQ_STAGES, 0U);
    init_comp(&s_iso_comp);
    {
        const double w0 = 2.0 * M_PI * 80.0 / (double)BENCH_SAMPLE_RATE_HZ;
        const double c = cos(w0), al = sin(w0) / (2.0 * 0.7071);
        const double a0 = 1.0 + al;
        s_iso_f64.b0 = ((1.0 + c) / 2.0) / a0;
        s_iso_f64.b1 = (-(1.0 + c)) / a0;
        s_iso_f64.b2 = s_iso_f64.b0;
        s_iso_f64.a1 = (-2.0 * c) / a0;
        s_iso_f64.a2 = (1.0 - al) / a0;
        s_iso_f64.x1 = s_iso_f64.x2 = s_iso_f64.y1 = s_iso_f64.y2 = 0.0;
    }
}

static void fill_inputs(uint32_t blk, uint32_t n)
{
    for (uint32_t c = 0U; c < NSTR; ++c) {
        for (uint32_t i = 0U; i < n; ++i) {
            s_ch_io[c][i] = s_pattern[(blk * n + c * 37U + i) % PATLEN];
            s_send_in[i][c] =
                s_pattern[(blk * n + c * 53U + i + 1000U) % PATLEN];
        }
    }
}

static uint32_t per_smp(uint32_t cycles, uint32_t ovh, uint32_t n)
{
    const uint32_t c = (cycles > ovh) ? (cycles - ovh) : 0U;
    return (c + n - 1U) / n;
}

static uint32_t pct_x10(uint32_t cyc)
{
    return (cyc * 1000U) / BENCH_USABLE_CYCLES_PER_SMP;
}

/* ---- Statistics ----------------------------------------------------- */
typedef struct {
    uint16_t bin[BENCH_HIST_BINS];
    uint32_t shift;
} bench_hist_t;

static BENCH_AXI_DATA bench_hist_t s_h_dsp1, s_h_dsp2d, s_h_dsp2s;
static BENCH_AXI_DATA bench_hist_t s_h_sends_d, s_h_buses, s_h_mainmtx;
static BENCH_AXI_DATA bench_hist_t s_h_iso;

static void hist_reset(bench_hist_t *h, uint32_t shift)
{
    memset(h->bin, 0, sizeof h->bin);
    h->shift = shift;
}

static void hist_add(bench_hist_t *h, uint32_t v)
{
    uint32_t b = v >> h->shift;
    if (b >= BENCH_HIST_BINS) { b = BENCH_HIST_BINS - 1U; }
    if (h->bin[b] != 0xFFFFU) { h->bin[b]++; }
}

static uint32_t hist_quantile(const bench_hist_t *h,
                              uint32_t num, uint32_t den, uint32_t total)
{
    const uint32_t target =
        (uint32_t)(((uint64_t)total * num + den - 1U) / den);
    uint32_t acc = 0U;
    for (uint32_t b = 0U; b < BENCH_HIST_BINS; ++b) {
        acc += h->bin[b];
        if (acc >= target) {
            const uint32_t half =
                (h->shift > 0U) ? (1U << (h->shift - 1U)) : 0U;
            return (b << h->shift) + half;
        }
    }
    return (BENCH_HIST_BINS - 1U) << h->shift;
}

static void stat_finalize(dsp_stat_t *s, const bench_hist_t *h,
                          uint32_t total, uint32_t mn, uint32_t mx,
                          uint64_t sum)
{
    s->min = mn;
    s->max = mx;
    s->avg = (total != 0U) ? (uint32_t)(sum / total) : 0U;
    s->median = hist_quantile(h, 1U, 2U, total);
    s->p99 = hist_quantile(h, 99U, 100U, total);
}

typedef void (*iso_kernel_fn)(uint32_t n);

static void iso_k_q31_5(uint32_t n)
{
    q31_biquad_chain(s_iso_q31, n, s_iso_eq, BENCH_PEQ_STAGES);
}
static void iso_k_f64_1(uint32_t n)
{
    f64_biquad_hpf(s_iso_f64buf, n, &s_iso_f64);
}
static void iso_k_comp(uint32_t n)
{
    q31_compressor(s_iso_q31, n, &s_iso_comp);
}
static void iso_k_send_dense(uint32_t n)  { sends_dense(n); }
static void iso_k_send_sparse(uint32_t n) { sends_sparse(n); }

static void measure_isolated(dsp_stat_t *out, iso_kernel_fn fn,
                             uint32_t n, uint32_t ovh)
{
    uint32_t mn = 0xFFFFFFFFUL, mx = 0U;
    uint64_t sum = 0U;
    /* 2 cycles/bin, 4096 bins => 0..8190 cycles/sample. */
    hist_reset(&s_h_iso, 1U);

    for (uint32_t blk = 0U; blk < BENCH_MEASURE_BLOCKS; ++blk) {
        /* Refill outside the timed region so every block crosses the
         * compressor threshold and never settles into silence. */
        fill_inputs(blk, n);
        for (uint32_t i = 0U; i < n; ++i) {
            s_iso_q31[i] = s_pattern[(blk * n + i) % PATLEN];
            s_iso_f64buf[i] = (double)s_iso_q31[i] / 2147483648.0;
        }

        IRQ_OFF();
        uint32_t t0 = CYC_NOW();
        fn(n);
        uint32_t t1 = CYC_NOW();
        IRQ_ON();

        const uint32_t d = per_smp(t1 - t0, ovh, n);
        if (d < mn) { mn = d; }
        if (d > mx) { mx = d; }
        sum += d;
        hist_add(&s_h_iso, d);
    }
    stat_finalize(out, &s_h_iso, BENCH_MEASURE_BLOCKS, mn, mx, sum);
}

/* ---- Main benchmark entry ------------------------------------------- */
void dsp_bench_run(dsp_bench_result_t *out, uint32_t n)
{
    if (!out) { return; }
    if (n == 0U || n > BLK) { n = BLK; }
    memset(out, 0, sizeof *out);
    out->block_samples = n;
    out->measure_blocks = BENCH_MEASURE_BLOCKS;

    /* CYCCNT read overhead: min over back-to-back reads */
    uint32_t ovh = 0xFFFFFFFFUL;
    for (uint32_t k = 0U; k < 256U; ++k) {
        const uint32_t a = CYC_NOW();
        const uint32_t b = CYC_NOW();
        if ((b - a) < ovh) { ovh = b - a; }
    }
    out->cyc_read_overhead = ovh;

    /* Warm-up: caches, branch predictor, compressor/EQ state */
    for (uint32_t blk = 0U; blk < BENCH_WARMUP_BLOCKS; ++blk) {
        fill_inputs(blk, n);
        dsp1_block(n);
        sends_dense(n);
        buses_process(n);
        main_matrix_process(n);
        sends_sparse(n);
        buses_process(n);
        main_matrix_process(n);
    }

#ifdef BENCH_COVERAGE
    g_cov_comp_over = g_cov_comp_under = g_cov_comp_attack =
        g_cov_out_nonzero = 0U;
#endif

    hist_reset(&s_h_dsp1, 2U);
    hist_reset(&s_h_dsp2d, 2U);
    hist_reset(&s_h_dsp2s, 2U);
    hist_reset(&s_h_sends_d, 2U);
    hist_reset(&s_h_buses, 2U);
    hist_reset(&s_h_mainmtx, 2U);

    uint32_t mn_d1 = 0xFFFFFFFFUL, mx_d1 = 0U;
    uint32_t mn_d2d = 0xFFFFFFFFUL, mx_d2d = 0U;
    uint32_t mn_d2s = 0xFFFFFFFFUL, mx_d2s = 0U;
    uint32_t mn_snd = 0xFFFFFFFFUL, mx_snd = 0U;
    uint32_t mn_bus = 0xFFFFFFFFUL, mx_bus = 0U;
    uint32_t mn_mm = 0xFFFFFFFFUL, mx_mm = 0U;
    uint64_t sum_d1 = 0U, sum_d2d = 0U, sum_d2s = 0U;
    uint64_t sum_snd = 0U, sum_bus = 0U, sum_mm = 0U, sum_snds = 0U;

    for (uint32_t blk = 0U; blk < BENCH_MEASURE_BLOCKS; ++blk) {
        fill_inputs(blk + BENCH_WARMUP_BLOCKS, n);
        uint32_t t0, t1, t2, t3;

        /* DSP #1 */
        IRQ_OFF();
        t0 = CYC_NOW();
        dsp1_block(n);
        t1 = CYC_NOW();
        IRQ_ON();
        const uint32_t d1 = per_smp(t1 - t0, ovh, n);
        if (d1 < mn_d1) { mn_d1 = d1; }
        if (d1 > mx_d1) { mx_d1 = d1; }
        sum_d1 += d1;
        hist_add(&s_h_dsp1, d1);

        /* DSP #2, dense sends */
        IRQ_OFF();
        t0 = CYC_NOW();
        sends_dense(n);
        t1 = CYC_NOW();
        buses_process(n);
        t2 = CYC_NOW();
        main_matrix_process(n);
        t3 = CYC_NOW();
        IRQ_ON();
        const uint32_t snd = per_smp(t1 - t0, ovh, n);
        const uint32_t bus = per_smp(t2 - t1, ovh, n);
        const uint32_t mm  = per_smp(t3 - t2, ovh, n);
        const uint32_t d2d = per_smp(t3 - t0, 3U * ovh, n);
        if (snd < mn_snd) { mn_snd = snd; }
        if (snd > mx_snd) { mx_snd = snd; }
        if (bus < mn_bus) { mn_bus = bus; }
        if (bus > mx_bus) { mx_bus = bus; }
        if (mm < mn_mm)   { mn_mm = mm; }
        if (mm > mx_mm)   { mx_mm = mm; }
        if (d2d < mn_d2d) { mn_d2d = d2d; }
        if (d2d > mx_d2d) { mx_d2d = d2d; }
        sum_snd += snd; sum_bus += bus; sum_mm += mm; sum_d2d += d2d;
        hist_add(&s_h_sends_d, snd);
        hist_add(&s_h_buses, bus);
        hist_add(&s_h_mainmtx, mm);
        hist_add(&s_h_dsp2d, d2d);

        /* DSP #2, sparse sends */
        IRQ_OFF();
        t0 = CYC_NOW();
        sends_sparse(n);
        t1 = CYC_NOW();
        buses_process(n);
        main_matrix_process(n);
        t2 = CYC_NOW();
        IRQ_ON();
        const uint32_t snds = per_smp(t1 - t0, ovh, n);
        const uint32_t d2s = per_smp(t2 - t0, 2U * ovh, n);
        if (d2s < mn_d2s) { mn_d2s = d2s; }
        if (d2s > mx_d2s) { mx_d2s = d2s; }
        sum_snds += snds;
        sum_d2s += d2s;
        hist_add(&s_h_dsp2s, d2s);
    }

    stat_finalize(&out->dsp1, &s_h_dsp1, BENCH_MEASURE_BLOCKS,
                  mn_d1, mx_d1, sum_d1);
    stat_finalize(&out->dsp2_dense, &s_h_dsp2d, BENCH_MEASURE_BLOCKS,
                  mn_d2d, mx_d2d, sum_d2d);
    stat_finalize(&out->dsp2_sparse, &s_h_dsp2s, BENCH_MEASURE_BLOCKS,
                  mn_d2s, mx_d2s, sum_d2s);
    stat_finalize(&out->dsp2_sends_dense, &s_h_sends_d, BENCH_MEASURE_BLOCKS,
                  mn_snd, mx_snd, sum_snd);
    stat_finalize(&out->dsp2_buses, &s_h_buses, BENCH_MEASURE_BLOCKS,
                  mn_bus, mx_bus, sum_bus);
    stat_finalize(&out->dsp2_main_matrix, &s_h_mainmtx, BENCH_MEASURE_BLOCKS,
                  mn_mm, mx_mm, sum_mm);

    out->dsp1_avg = out->dsp1.avg;
    out->dsp1_max = out->dsp1.max;
    out->dsp2_sends_dense_avg = out->dsp2_sends_dense.avg;
    out->dsp2_buses_avg = out->dsp2_buses.avg;
    out->dsp2_main_matrix_avg = out->dsp2_main_matrix.avg;
    out->dsp2_dense_avg = out->dsp2_dense.avg;
    out->dsp2_dense_max = out->dsp2_dense.max;
    out->dsp2_sends_sparse_avg =
        (uint32_t)(sum_snds / BENCH_MEASURE_BLOCKS);
    out->dsp2_sparse_avg = out->dsp2_sparse.avg;
    out->dsp2_sparse_max = out->dsp2_sparse.max;
    out->dsp1_pct_x10 = pct_x10(out->dsp1.p99);
    out->dsp2_dense_pct_x10 = pct_x10(out->dsp2_dense.p99);
    out->dsp2_sparse_pct_x10 = pct_x10(out->dsp2_sparse.p99);
    out->gate_pass_dsp2 = (uint8_t)(out->dsp2_dense.max <= BENCH_GATE_CYCLES);
    out->gate_pass_dsp2_p99 =
        (uint8_t)(out->dsp2_dense.p99 <= BENCH_GATE_CYCLES);

#ifdef BENCH_COVERAGE
    for (uint32_t m = 0U; m < NMTX; ++m) {
        g_cov_out_nonzero += (s_mtx_buf[m][n - 1U] != 0);
    }
    for (uint32_t c = 0U; c < NSTR; ++c) {
        g_cov_out_nonzero += (s_ch_io[c][n - 1U] != 0);
    }
#endif

    /* Isolated kernels, each over BENCH_MEASURE_BLOCKS blocks. */
    measure_isolated(&out->q31_5biquad, iso_k_q31_5, n, ovh);
    measure_isolated(&out->f64_1biquad, iso_k_f64_1, n, ovh);
    measure_isolated(&out->q31_comp, iso_k_comp, n, ovh);
    measure_isolated(&out->send_dense_mac, iso_k_send_dense, n, ovh);
    measure_isolated(&out->send_sparse_mac, iso_k_send_sparse, n, ovh);

    out->cycles_q31_5biquad_per_sample = out->q31_5biquad.median;
    out->cycles_f64_1biquad_per_sample = out->f64_1biquad.median;
    out->cycles_q31_comp_per_sample = out->q31_comp.median;
}
