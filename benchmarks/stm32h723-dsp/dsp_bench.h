#ifndef DSP_BENCH_H
#define DSP_BENCH_H
#include <stdint.h>

#define BENCH_SYSCLK_HZ 550000000UL
#define BENCH_SAMPLE_RATE_HZ 48000UL
#define BENCH_RAW_CYCLES_PER_SMP (BENCH_SYSCLK_HZ / BENCH_SAMPLE_RATE_HZ) /* 11458 */
#define BENCH_USABLE_CYCLES_PER_SMP 8600U
#define BENCH_GATE_PCT 70U
#define BENCH_GATE_CYCLES ((BENCH_USABLE_CYCLES_PER_SMP * BENCH_GATE_PCT) / 100U) /* 6020 */

#define BENCH_MAX_BLOCK 24U
#define BENCH_NUM_STRIPS 32U
#define BENCH_NUM_BUSES 32U
#define BENCH_NUM_MATRIX 8U
#define BENCH_PEQ_STAGES 5U
#define BENCH_BUS_STAGES 4U
#define BENCH_DELAY_LEN 1024U
#define BENCH_SPARSE_SENDS_PER_BUS 8U
#define BENCH_WARMUP_BLOCKS 64U

/* Target build: >= 10,000 blocks per configuration.
 * Host build: 2,000 by default to keep the logic/coverage self-test fast.
 * Override with -DBENCH_MEASURE_BLOCKS=10000 if you want the host to
 * execute the full target count. */
#ifndef BENCH_MEASURE_BLOCKS
#ifdef BENCH_HOST
#define BENCH_MEASURE_BLOCKS 2000U
#else
#define BENCH_MEASURE_BLOCKS 10000U
#endif
#endif

/* Histogram bins used for median/p99. */
#define BENCH_HIST_BINS 4096U

#if defined(__GNUC__) && !defined(BENCH_HOST)
#define BENCH_ITCM_FUNC __attribute__((section(".itcm_text"), noinline))
#define BENCH_DTCM_DATA __attribute__((section(".dtcm_data")))
#define BENCH_AXI_DATA  __attribute__((section(".axi_data")))
#elif defined(__GNUC__)
#define BENCH_ITCM_FUNC __attribute__((noinline))
#define BENCH_DTCM_DATA
#define BENCH_AXI_DATA
#else
#define BENCH_ITCM_FUNC
#define BENCH_DTCM_DATA
#define BENCH_AXI_DATA
#endif

typedef struct {
    int32_t b0, b1, b2, a1, a2;   /* Q30 */
    int32_t x1, x2, y1, y2;       /* Q31 */
} q31_biquad_t;

typedef struct {
    double b0, b1, b2, a1, a2;
    double x1, x2, y1, y2;
} f64_biquad_t;

typedef struct {
    int32_t env_q31;
    int32_t gain_q31;
    int32_t thresh_q31;
    int32_t ratio_q31;
    int32_t atk_coeff_q31;
    int32_t rel_coeff_q31;
} q31_comp_t;

typedef struct {
    int32_t trim_q31;
    int32_t meter;
    uint32_t wr;
    uint32_t dly;
} strip_misc_t;

typedef struct {
    uint32_t min;
    uint32_t median;
    uint32_t p99;
    uint32_t max;
    uint32_t avg;
} dsp_stat_t;

typedef struct {
    uint32_t block_samples;
    uint32_t cyc_read_overhead;
    uint32_t measure_blocks;

    /* Isolated kernels: stats over BENCH_MEASURE_BLOCKS blocks. */
    dsp_stat_t q31_5biquad;
    dsp_stat_t f64_1biquad;
    dsp_stat_t q31_comp;
    dsp_stat_t send_dense_mac;
    dsp_stat_t send_sparse_mac;

    /* Full chains. */
    dsp_stat_t dsp1;
    dsp_stat_t dsp2_dense;
    dsp_stat_t dsp2_sparse;

    /* DSP #2 dense component breakdown. */
    dsp_stat_t dsp2_sends_dense;
    dsp_stat_t dsp2_buses;
    dsp_stat_t dsp2_main_matrix;

    /* Legacy scalar fields kept for existing consumers. */
    uint32_t cycles_q31_5biquad_per_sample;
    uint32_t cycles_f64_1biquad_per_sample;
    uint32_t cycles_q31_comp_per_sample;
    uint32_t dsp1_avg, dsp1_max;
    uint32_t dsp2_sends_dense_avg;
    uint32_t dsp2_buses_avg;
    uint32_t dsp2_main_matrix_avg;
    uint32_t dsp2_dense_avg, dsp2_dense_max;
    uint32_t dsp2_sends_sparse_avg;
    uint32_t dsp2_sparse_avg, dsp2_sparse_max;
    uint32_t dsp1_pct_x10;
    uint32_t dsp2_dense_pct_x10;
    uint32_t dsp2_sparse_pct_x10;
    uint8_t gate_pass_dsp2;
    uint8_t gate_pass_dsp2_p99;
} dsp_bench_result_t;

#ifdef BENCH_COVERAGE
extern volatile uint32_t g_cov_comp_over, g_cov_comp_under,
                         g_cov_comp_attack, g_cov_out_nonzero;
#endif

void dsp_bench_init_dwt(void);
void dsp_bench_init(void);
void dsp_bench_run(dsp_bench_result_t *out, uint32_t block_samples);
#endif
