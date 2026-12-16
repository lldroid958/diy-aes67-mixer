# `STM32H723` DSP Cycle Benchmark Harness (Nucleo-H723ZG Gate)

> [!IMPORTANT]
> **Scope:** bench measurement code for the mandatory Step 1 hardware gate. It is **not** final product sign-off. It replaces M33-derived estimates with **measured** Cortex-M7 cycle counts before PCB schematic/layout lock-in.

## What is measured (all end-to-end, nothing extrapolated)
- **DSP #1:** 32 strips, each `HPF + 4 PEQ` (Q31, 64-bit accumulator) + compressor + trim/alignment-delay/peak-meter. 32 distinct coefficient/state sets; delay lines (32 x 1024 x 4 B) live in **AXI SRAM** behind the D-cache.
- **DSP #2:** dense `32x32` sends (sample-major input, as delivered by TDM) -> 32 buses x `4 PEQ + comp + trim/meter` -> bus->Main L/R (+ Main `4 PEQ + comp`) -> 8 matrix outputs (32 bus taps + Main L/R each, `4 PEQ + comp`). Reported as sends / buses / main+matrix and total.
- A **25%-density sparse-send** variant (informational).
- Isolated single-instance micro-benchmarks (5-biquad Q31, `float64` HPF, compressor) with real coefficients.
- Reports average **and worst block**, cycles/sample, after subtracting `DWT->CYCCNT` read overhead. Interrupts are masked during timed regions.

## Build / run
- Target: `SYSCLK = 550 MHz`, I/D-cache **on**, `.itcm_text` -> ITCM, `.dtcm_data` -> DTCM, `.axi_data` -> AXI SRAM, `-O3`.
- Call `dsp_bench_init()` once, then `dsp_bench_run(&r, 12)` and `dsp_bench_run(&r, 24)`; read `r` in the debugger or print over UART.
- Host functional self-test (logic and coverage only; host timings are meaningless):
  `gcc -O2 -DBENCH_HOST -DBENCH_COVERAGE dsp_bench.c host_test.c -o host_test -lm && ./host_test`

## Gate criteria
- **Proceed with dual `STM32H723`** only if `gate_pass_dsp2` (worst-block dense DSP #2 <= `~70%` of `8,600` = `6,020` cycles/sample) **and** the `SAI`/`I2S` data-line topology is verified against the target package datasheet (`4x SAI` gives at most `8` data lines vs `~14` in the `RP2354` baseline).
- Otherwise **pivot to an FPGA-based DSP engine**, not more MCUs.

## Known limits (do not read a pass as sign-off)
1. **The `75%` usable factor is an assumption.** Re-run with SAI TDM8 DMA, the 1 ms control/meter timer and SPI parameter-bridge traffic active, and use the worst block.
2. **Compressor is a linear-domain stand-in.** A log-domain compressor (log2/exp2 per sample) will cost more; treat the compressor figure as a lower bound.
3. **Not modelled:** insert send/return slot management, TDM packing, coefficient recompute on parameter change, 96 kHz (out of scope).
4. **Test signal** peaks near `-10 dBFS` so 64-bit accumulators cannot overflow; saturation/clip paths are not stress-tested.
5. **Coefficients are Q30**; `|a1| < 2.0` must hold for every filter (an 80 Hz HPF at 48 kHz has `a1 ~ -1.985`, very close to the limit, so check low-frequency filters at other sample rates).
