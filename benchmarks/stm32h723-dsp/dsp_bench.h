#ifndef DSP_BENCH_H
#define DSP_BENCH_H

#include <stdint.h>

/* Bench measurement configuration (550 MHz @ 48 kHz) */
#define BENCH_SYSCLK_HZ             550000000UL
#define BENCH_SAMPLE_RATE_HZ        48000UL
#define BENCH_RAW_CYCLES_PER_SMP    (BENCH_SYSCLK_HZ / BENCH_SAMPLE_RATE_HZ) /* 11458 */
#define BENCH_USABLE_CYCLES_PER_SMP 8600U   /* ~75% after ISRs, DMA, sync, metering */
#define BENCH_BLOCK_SAMPLES         24U     /* Test 12 and 24 samples */
#define BENCH_PEQ_STAGES            5U      /* 1x HPF + 4x PEQ */

/* Section placement macros for STM32CubeH7 / ARM-GCC linker scripts */
#if defined(__GNUC__)
#define BENCH_ITCM_FUNC __attribute__((section(".itcm_text"), noinline))
#define BENCH_DTCM_DATA __attribute__((section(".dtcm_data")))
#else
#define BENCH_ITCM_FUNC
#define BENCH_DTCM_DATA
#endif

typedef struct {
    int32_t b0, b1, b2, a1, a2; /* Q31 coefficients (scaled by 2^30 or 2^31) */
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
    uint32_t cycles_q31_5biquad_per_sample;
    uint32_t cycles_f64_1biquad_per_sample;
    uint32_t cycles_q31_comp_per_sample;
    uint32_t est_dsp1_cycles_per_sample;
    uint32_t est_dsp2_cycles_per_sample;
} dsp_bench_result_t;

void dsp_bench_init_dwt(void);
void dsp_bench_run(dsp_bench_result_t *out);

#endif /* DSP_BENCH_H */
