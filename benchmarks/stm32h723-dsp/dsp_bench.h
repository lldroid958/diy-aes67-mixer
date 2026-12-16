#ifndef DSP_BENCH_H
#define DSP_BENCH_H

#include <stdint.h>

/* Bench measurement configuration (550 MHz @ 48 kHz) */
#define BENCH_SYSCLK_HZ             550000000UL
#define BENCH_SAMPLE_RATE_HZ        48000UL
#define BENCH_RAW_CYCLES_PER_SMP    (BENCH_SYSCLK_HZ / BENCH_SAMPLE_RATE_HZ) /* 11458 */
#define BENCH_USABLE_CYCLES_PER_SMP 8600U   /* ~75% after ISRs, DMA, sync, metering (ASSUMPTION: validate, see README) */
#define BENCH_GATE_PCT              70U
#define BENCH_GATE_CYCLES           ((BENCH_USABLE_CYCLES_PER_SMP * BENCH_GATE_PCT) / 100U) /* 6020 */

/* Workload shape (headline spec) */
#define BENCH_MAX_BLOCK             24U     /* run with 12 and 24 */
#define BENCH_NUM_STRIPS            32U
#define BENCH_NUM_BUSES             32U
#define BENCH_NUM_MATRIX            8U
#define BENCH_PEQ_STAGES            5U      /* strips: 1x HPF + 4x PEQ */
#define BENCH_BUS_STAGES            4U      /* buses / main / matrix: 4x PEQ */
#define BENCH_DELAY_LEN             1024U   /* power of two, ~21 ms per strip, lives in AXI SRAM */
#define BENCH_SPARSE_SENDS_PER_BUS  8U      /* 25% density variant */
#define BENCH_WARMUP_BLOCKS         64U
#define BENCH_MEASURE_BLOCKS        512U

/* Section placement macros for STM32CubeH7 / ARM-GCC linker scripts.
 * .axi_data must map to AXI SRAM (D-cache enabled), NOT DTCM, so delay lines
 * see realistic cache behaviour. */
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
    int32_t b0, b1, b2, a1, a2; /* Q30 coefficients (|c| < 2.0), y = b.x - a.y */
    int32_t x1, x2, y1, y2;     /* Q31 state */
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
    int32_t  trim_q31;
    int32_t  meter;
    uint32_t wr;
    uint32_t dly;
} strip_misc_t;

/* All "per_smp" values are cycles per sample (block cycles / block_samples),
 * after subtracting DWT read overhead. */
typedef struct {
    uint32_t block_samples;
    uint32_t cyc_read_overhead;

    /* Isolated micro-benchmarks (single instance, coefficients loaded) */
    uint32_t cycles_q31_5biquad_per_sample;
    uint32_t cycles_f64_1biquad_per_sample;
    uint32_t cycles_q31_comp_per_sample;

    /* Measured full DSP #1 pass: 32 strips (5 biquads + comp + trim/delay/meter) */
    uint32_t dsp1_avg, dsp1_max;

    /* Measured full DSP #2 pass, dense 32x32 sends */
    uint32_t dsp2_sends_dense_avg;
    uint32_t dsp2_buses_avg;
    uint32_t dsp2_main_matrix_avg;
    uint32_t dsp2_dense_avg, dsp2_dense_max;

    /* Same with 25%-density sparse sends (informational) */
    uint32_t dsp2_sends_sparse_avg;
    uint32_t dsp2_sparse_avg, dsp2_sparse_max;

    /* Percent of BENCH_USABLE_CYCLES_PER_SMP, x10 (e.g. 712 = 71.2%) */
    uint32_t dsp1_pct_x10;
    uint32_t dsp2_dense_pct_x10;
    uint32_t dsp2_sparse_pct_x10;

    /* Gate: DSP #2 dense worst-block <= BENCH_GATE_CYCLES */
    uint8_t  gate_pass_dsp2;
} dsp_bench_result_t;

#ifdef BENCH_COVERAGE
extern volatile uint32_t g_cov_comp_over, g_cov_comp_under, g_cov_comp_attack, g_cov_out_nonzero;
#endif

void dsp_bench_init_dwt(void);
void dsp_bench_init(void);   /* DWT + coefficients + test pattern + state reset; call once */
void dsp_bench_run(dsp_bench_result_t *out, uint32_t block_samples); /* call with 12 and 24 */

#endif /* DSP_BENCH_H */
