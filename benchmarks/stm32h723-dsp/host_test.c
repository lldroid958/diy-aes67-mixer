/* Host functional self-test: gcc -O2 -DBENCH_HOST -DBENCH_COVERAGE dsp_bench.c host_test.c -lm
 * Timings are meaningless on host (ns, not cycles). Checks logic only. */
#include <stdio.h>
#include "dsp_bench.h"
int main(void)
{
    dsp_bench_result_t r;
    dsp_bench_init();
    dsp_bench_run(&r, 24);
    printf("comp: attack=%u over=%u under=%u nonzero_outputs=%u\n",
           g_cov_comp_attack, g_cov_comp_over, g_cov_comp_under, g_cov_out_nonzero);
    int ok = g_cov_comp_over && g_cov_comp_under && g_cov_comp_attack && g_cov_out_nonzero > 0;
    printf("%s\n", ok ? "COVERAGE OK" : "COVERAGE FAIL");
    return ok ? 0 : 1;
}
