#include "dsp_bench.h"
#include <math.h>
#include <string.h>

/*
 * Bench measurement code ONLY (Nucleo-H723ZG Step 1 gate).
 * Not final audio DSP firmware or product sign-off.
 *
 * Changes vs. first revision:
 *  - Biquad / compressor coefficients are actually loaded (previously zero ->
 *    buffer collapsed to silence and the compressor's gain-reduction path was
 *    never executed).
 *  - Test signal crosses the compressor threshold (both attack and release
 *    branches run).
 *  - DSP #1 and DSP #2 are MEASURED end-to-end (sends, buses, main, matrix)
 *    instead of extrapolated from hard-coded M33 constants.
 *  - All 32 strips / 32 buses carry distinct state; strip delay lines sit in
 *    AXI SRAM behind the D-cache.
 *  - Interrupts masked during timed regions; DWT read overhead subtracted;
 *    average AND worst-block figures reported.
 */

#ifdef BENCH_HOST
#include <time.h>
static inline uint32_t cyc_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000000000ULL + ts.tv_nsec);
}
#define CYC_NOW()   cyc_now()
#define IRQ_OFF()   ((void)0)
#define IRQ_ON()    ((void)0)
#else
#define DEMCR_REG           (*(volatile uint32_t *)0xE000EDFCUL)
#define DWT_CTRL_REG        (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG      (*(volatile uint32_t *)0xE0001004UL)
#define DEMCR_TRCENA_MSK    (1UL << 24)
#define DWT_CTRL_CYCCNT_MSK (1UL << 0)
#define CYC_NOW()   DWT_CYCCNT_REG
#define IRQ_OFF()   __asm volatile("cpsid i" ::: "memory")
#define IRQ_ON()    __asm volatile("cpsie i" ::: "memory")
#endif

#define NSTR   BENCH_NUM_STRIPS
#define NBUS   BENCH_NUM_BUSES
#define NMTX   BENCH_NUM_MATRIX
#define BLK    BENCH_MAX_BLOCK
#define DMASK  (BENCH_DELAY_LEN - 1U)
#define PATLEN 4096U

#ifdef BENCH_COVERAGE
volatile uint32_t g_cov_comp_over, g_cov_comp_under, g_cov_comp_attack, g_cov_out_nonzero;
#endif

/* ---- State ------------------------------------------------------------ */
static BENCH_DTCM_DATA q31_biquad_t s_strip_eq[NSTR][BENCH_PEQ_STAGES];
static BENCH_DTCM_DATA q31_comp_t   s_strip_comp[NSTR];
static BENCH_DTCM_DATA strip_misc_t s_strip_misc[NSTR];
static BENCH_AXI_DATA  int32_t      s_delay[NSTR][BENCH_DELAY_LEN];
static BENCH_DTCM_DATA int32_t      s_ch_io[NSTR][BLK];

static BENCH_DTCM_DATA int32_t      s_send_in[BLK][NSTR];          /* sample-major, as delivered by TDM */
static BENCH_DTCM_DATA int32_t      s_send_g[NBUS][NSTR];          /* Q30 */
static BENCH_DTCM_DATA int32_t      s_sparse_g[NBUS][BENCH_SPARSE_SENDS_PER_BUS];
static BENCH_DTCM_DATA uint8_t      s_sparse_i[NBUS][BENCH_SPARSE_SENDS_PER_BUS];
static BENCH_DTCM_DATA int32_t      s_bus_buf[NBUS][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_bus_eq[NBUS][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t   s_bus_comp[NBUS];
static BENCH_DTCM_DATA strip_misc_t s_bus_misc[NBUS];

static BENCH_DTCM_DATA int32_t      s_main_g[2][NBUS];             /* bus -> main L/R, Q30 */
static BENCH_DTCM_DATA int32_t      s_main_buf[2][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_main_eq[2][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t   s_main_comp[2];
static BENCH_DTCM_DATA strip_misc_t s_main_misc[2];
static BENCH_DTCM_DATA int32_t      s_mtx_g[NMTX][NBUS + 2U];      /* 32 buses + main L/R, Q30 */
static BENCH_DTCM_DATA int32_t      s_mtx_buf[NMTX][BLK];
static BENCH_DTCM_DATA q31_biquad_t s_mtx_eq[NMTX][BENCH_BUS_STAGES];
static BENCH_DTCM_DATA q31_comp_t   s_mtx_comp[NMTX];
static BENCH_DTCM_DATA strip_misc_t s_mtx_misc[NMTX];

static BENCH_DTCM_DATA int32_t      s_pattern[PATLEN];

/* Isolated micro-benchmark instances */
static BENCH_DTCM_DATA q31_biquad_t s_iso_eq[BENCH_PEQ_STAGES];
static BENCH_DTCM_DATA f64_biquad_t s_iso_f64;
static BENCH_DTCM_DATA q31_comp_t   s_iso_comp;
static BENCH_DTCM_DATA int32_t      s_iso_q31[BLK];
static BENCH_DTCM_DATA double       s_iso_f64buf[BLK];

/* ---- Helpers ---------------------------------------------------------- */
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
static uint32_t lcg(void) { s_lcg = s_lcg * 1664525U + 1013904223U; return s_lcg >> 8; }

static void set_coeffs(q31_biquad_t *q, double b0, double b1, double b2,
                       double a0, double a1, double a2)
{
    q->b0 = to_q30(b0 / a0); q->b1 = to_q30(b1 / a0); q->b2 = to_q30(b2 / a0);
    q->a1 = to_q30(a1 / a0); q->a2 = to_q30(a2 / a0);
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
    /* thresh ~ -20 dBFS, 4:1 (linear-domain stand-in), 5 ms attack, 100 ms release */
    c->env_q31 = 0;
    c->gain_q31 = 2147483647L;
    c->thresh_q31 = (int32_t)(0.1 * 2147483648.0);
    c->ratio_q31 = (int32_t)(0.75 * 2147483648.0);
    c->atk_coeff_q31 = (int32_t)((1.0 - exp(-1.0 / (0.005 * 48000.0))) * 2147483648.0);
    c->rel_coeff_q31 = (int32_t)((1.0 - exp(-1.0 / (0.100 * 48000.0))) * 2147483648.0);
}

static void init_misc(strip_misc_t *m, uint32_t idx)
{
    m->trim_q31 = (int32_t)(0.9 * 2147483648.0);
    m->meter = 0;
    m->wr = 0U;
    m->dly = 16U * (idx + 1U);     /* 16..512 samples */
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

/* ---- DSP kernels (ITCM) ----------------------------------------------- */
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

/* NOTE: linear-domain feed-forward stand-in. A production compressor usually
 * works in the log domain (log2/exp2 approximations per sample) and may cost
 * noticeably more than this; treat this figure as a lower bound. */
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

/* trim + optional alignment delay + peak meter */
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

/* ---- Full-chain passes ------------------------------------------------ */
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

/* bus -> main L/R, main processing, 8 matrix outputs (32 bus taps + main L/R each)
 * with 4 PEQ + comp per matrix output. */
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

/* ---- Setup ------------------------------------------------------------ */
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

    /* Test pattern: 3-tone signal with stepped level so every compressor
     * crosses its threshold (-20 dBFS) in both directions. Peak <= ~-9 dBFS
     * so 64-bit biquad accumulators cannot overflow. */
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
            s_send_g[b][c] = (int32_t)((lcg() << 4) & 0x0FFFFFFFUL);  /* 0..~0.25 in Q30 */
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
            s_ch_io[c][i]   = s_pattern[(blk * n + c * 37U + i) % PATLEN];
            s_send_in[i][c] = s_pattern[(blk * n + c * 53U + i + 1000U) % PATLEN];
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

void dsp_bench_run(dsp_bench_result_t *out, uint32_t n)
{
    if (!out) { return; }
    if (n == 0U || n > BLK) { n = BLK; }
    memset(out, 0, sizeof *out);
    out->block_samples = n;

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
        sends_dense(n);  buses_process(n);  main_matrix_process(n);
        sends_sparse(n); buses_process(n);  main_matrix_process(n);
    }

#ifdef BENCH_COVERAGE
    g_cov_comp_over = g_cov_comp_under = g_cov_comp_attack = g_cov_out_nonzero = 0U;
#endif

    uint64_t s_d1 = 0, s_snd = 0, s_bus = 0, s_mm = 0, s_sp = 0, s_d2 = 0, s_d2s = 0;
    uint32_t mx_d1 = 0, mx_d2 = 0, mx_d2s = 0;

    IRQ_OFF();
    for (uint32_t blk = 0U; blk < BENCH_MEASURE_BLOCKS; ++blk) {
        uint32_t t0, t1, t2, t3;
        fill_inputs(blk + BENCH_WARMUP_BLOCKS, n);

        /* DSP #1 */
        t0 = CYC_NOW(); dsp1_block(n); t1 = CYC_NOW();
        {
            const uint32_t d = per_smp(t1 - t0, ovh, n);
            s_d1 += d; if (d > mx_d1) { mx_d1 = d; }
        }

        /* DSP #2, dense sends */
        t0 = CYC_NOW(); sends_dense(n);         t1 = CYC_NOW();
        buses_process(n);                       t2 = CYC_NOW();
        main_matrix_process(n);                 t3 = CYC_NOW();
        {
            const uint32_t a = per_smp(t1 - t0, ovh, n);
            const uint32_t b = per_smp(t2 - t1, ovh, n);
            const uint32_t c = per_smp(t3 - t2, ovh, n);
            const uint32_t d = per_smp(t3 - t0, 3U * ovh, n);
            s_snd += a; s_bus += b; s_mm += c; s_d2 += d;
            if (d > mx_d2) { mx_d2 = d; }
        }

        /* DSP #2, sparse sends (informational) */
        t0 = CYC_NOW(); sends_sparse(n);        t1 = CYC_NOW();
        buses_process(n);
        main_matrix_process(n);                 t2 = CYC_NOW();
        {
            const uint32_t a = per_smp(t1 - t0, ovh, n);
            const uint32_t d = per_smp(t2 - t0, 2U * ovh, n);
            s_sp += a; s_d2s += d;
            if (d > mx_d2s) { mx_d2s = d; }
        }
    }
    IRQ_ON();

#ifdef BENCH_COVERAGE
    for (uint32_t m = 0U; m < NMTX; ++m) { g_cov_out_nonzero += (s_mtx_buf[m][n - 1U] != 0); }
    for (uint32_t c = 0U; c < NSTR; ++c) { g_cov_out_nonzero += (s_ch_io[c][n - 1U] != 0); }
#endif

    const uint32_t N = BENCH_MEASURE_BLOCKS;
    out->dsp1_avg = (uint32_t)(s_d1 / N);   out->dsp1_max = mx_d1;
    out->dsp2_sends_dense_avg  = (uint32_t)(s_snd / N);
    out->dsp2_buses_avg        = (uint32_t)(s_bus / N);
    out->dsp2_main_matrix_avg  = (uint32_t)(s_mm / N);
    out->dsp2_dense_avg        = (uint32_t)(s_d2 / N);  out->dsp2_dense_max  = mx_d2;
    out->dsp2_sends_sparse_avg = (uint32_t)(s_sp / N);
    out->dsp2_sparse_avg       = (uint32_t)(s_d2s / N); out->dsp2_sparse_max = mx_d2s;

    out->dsp1_pct_x10        = pct_x10(out->dsp1_max);
    out->dsp2_dense_pct_x10  = pct_x10(out->dsp2_dense_max);
    out->dsp2_sparse_pct_x10 = pct_x10(out->dsp2_sparse_max);
    out->gate_pass_dsp2      = (uint8_t)(out->dsp2_dense_max <= BENCH_GATE_CYCLES);

    /* Isolated micro-benchmarks (single instance, loaded coefficients) */
    for (uint32_t i = 0U; i < n; ++i) {
        s_iso_q31[i] = s_pattern[(512U + i) % PATLEN];
        s_iso_f64buf[i] = (double)s_pattern[(512U + i) % PATLEN] / 2147483648.0;
    }
    uint32_t t0, t1;
    IRQ_OFF();
    t0 = CYC_NOW(); q31_biquad_chain(s_iso_q31, n, s_iso_eq, BENCH_PEQ_STAGES); t1 = CYC_NOW();
    out->cycles_q31_5biquad_per_sample = per_smp(t1 - t0, ovh, n);
    t0 = CYC_NOW(); f64_biquad_hpf(s_iso_f64buf, n, &s_iso_f64); t1 = CYC_NOW();
    out->cycles_f64_1biquad_per_sample = per_smp(t1 - t0, ovh, n);
    t0 = CYC_NOW(); q31_compressor(s_iso_q31, n, &s_iso_comp); t1 = CYC_NOW();
    out->cycles_q31_comp_per_sample = per_smp(t1 - t0, ovh, n);
    IRQ_ON();
}
