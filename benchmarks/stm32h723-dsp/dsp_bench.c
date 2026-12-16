#include "dsp_bench.h"

/*
 * Bench measurement code ONLY (Nucleo-H723ZG Step 1 gate).
 * Not final audio DSP firmware or product sign-off.
 */

/* Cortex-M7 CoreDebug / DWT registers for cycle-accurate bench timing */
#define DEMCR_REG           (*(volatile uint32_t *)0xE000EDFCUL)
#define DWT_CTRL_REG        (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG      (*(volatile uint32_t *)0xE0001004UL)
#define DEMCR_TRCENA_MSK    (1UL << 24)
#define DWT_CTRL_CYCCNT_MSK (1UL << 0)

static BENCH_DTCM_DATA q31_biquad_t s_strip_eq[BENCH_PEQ_STAGES];
static BENCH_DTCM_DATA f64_biquad_t s_hpf_f64;
static BENCH_DTCM_DATA q31_comp_t   s_comp;
static BENCH_DTCM_DATA int32_t      s_buf_q31[BENCH_BLOCK_SAMPLES];
static BENCH_DTCM_DATA double       s_buf_f64[BENCH_BLOCK_SAMPLES];

void dsp_bench_init_dwt(void)
{
    DEMCR_REG |= DEMCR_TRCENA_MSK;
    DWT_CYCCNT_REG = 0U;
    DWT_CTRL_REG |= DWT_CTRL_CYCCNT_MSK;
}

static inline int32_t sat_q31(int64_t acc)
{
    if (acc > 2147483647LL) {
        return 2147483647L;
    }
    if (acc < -2147483648LL) {
        return (int32_t)(-2147483648LL);
    }
    return (int32_t)acc;
}

BENCH_ITCM_FUNC static void bench_q31_biquad_chain(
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

            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            buf[i] = y0;
        }

        st->x1 = x1; st->x2 = x2;
        st->y1 = y1; st->y2 = y2;
    }
}

BENCH_ITCM_FUNC static void bench_f64_biquad_hpf(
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

BENCH_ITCM_FUNC static void bench_q31_compressor(
    int32_t *buf, uint32_t n_samples, q31_comp_t *c)
{
    int32_t env = c->env_q31;
    int32_t gain = c->gain_q31;

    for (uint32_t i = 0U; i < n_samples; ++i) {
        int32_t x = buf[i];
        int32_t abs_x = (x < 0) ? -x : x;
        int32_t coeff = (abs_x > env) ? c->atk_coeff_q31 : c->rel_coeff_q31;
        env += (int32_t)(((int64_t)(abs_x - env) * coeff) >> 31);

        if (env > c->thresh_q31) {
            int32_t over = env - c->thresh_q31;
            int32_t red = (int32_t)(((int64_t)over * c->ratio_q31) >> 31);
            int32_t target = 2147483647L - red;
            gain += (int32_t)(((int64_t)(target - gain) * c->atk_coeff_q31) >> 31);
        } else {
            gain += (int32_t)(((int64_t)(2147483647L - gain) * c->rel_coeff_q31) >> 31);
        }

        buf[i] = (int32_t)(((int64_t)x * gain) >> 31);
    }

    c->env_q31 = env;
    c->gain_q31 = gain;
}

void dsp_bench_run(dsp_bench_result_t *out)
{
    if (!out) {
        return;
    }

    /* Seed non-zero test buffers to avoid branch-predictor / zero-skip skew */
    for (uint32_t i = 0U; i < BENCH_BLOCK_SAMPLES; ++i) {
        s_buf_q31[i] = (int32_t)(100000L + (int32_t)i * 137L);
        s_buf_f64[i] = 0.001 * (double)(i + 1U);
    }

    /* Warm-up cache/branch predictor */
    bench_q31_biquad_chain(s_buf_q31, BENCH_BLOCK_SAMPLES, s_strip_eq, BENCH_PEQ_STAGES);
    bench_f64_biquad_hpf(s_buf_f64, BENCH_BLOCK_SAMPLES, &s_hpf_f64);
    bench_q31_compressor(s_buf_q31, BENCH_BLOCK_SAMPLES, &s_comp);

    uint32_t t0 = DWT_CYCCNT_REG;
    bench_q31_biquad_chain(s_buf_q31, BENCH_BLOCK_SAMPLES, s_strip_eq, BENCH_PEQ_STAGES);
    uint32_t t1 = DWT_CYCCNT_REG;
    out->cycles_q31_5biquad_per_sample = (t1 - t0) / BENCH_BLOCK_SAMPLES;

    t0 = DWT_CYCCNT_REG;
    bench_f64_biquad_hpf(s_buf_f64, BENCH_BLOCK_SAMPLES, &s_hpf_f64);
    t1 = DWT_CYCCNT_REG;
    out->cycles_f64_1biquad_per_sample = (t1 - t0) / BENCH_BLOCK_SAMPLES;

    t0 = DWT_CYCCNT_REG;
    bench_q31_compressor(s_buf_q31, BENCH_BLOCK_SAMPLES, &s_comp);
    t1 = DWT_CYCCNT_REG;
    out->cycles_q31_comp_per_sample = (t1 - t0) / BENCH_BLOCK_SAMPLES;

    /* Extrapolate using measured EQ + comp plus conservative strip/send overhead */
    const uint32_t strip_overhead_cons = 40U;
    const uint32_t send_mac_32x32_cons = 32U * 32U * 3U; /* 3072 */
    const uint32_t main_matrix_cons    = 1790U;

    out->est_dsp1_cycles_per_sample =
        32U * (out->cycles_q31_5biquad_per_sample + out->cycles_q31_comp_per_sample + strip_overhead_cons);

    /* 32 buses use 4 PEQ (scaled 4/5 of 5-biquad) + comp + bus overhead */
    uint32_t bus_4peq = (out->cycles_q31_5biquad_per_sample * 4U) / 5U;
    out->est_dsp2_cycles_per_sample =
        send_mac_32x32_cons + 32U * (bus_4peq + out->cycles_q31_comp_per_sample + 25U) + main_matrix_cons;
}
