# `STM32H723` DSP Cycle Benchmark Harness (Nucleo-H723ZG Gate)

> [!IMPORTANT]
> **Scope:** bench measurement code for the mandatory Step 1 hardware gate. It is **not** final product sign-off. It replaces M33-derived estimates with **measured** Cortex-M7 cycle counts before PCB schematic/layout lock-in.

## What to wrap in `DWT->CYCCNT`
1. **Isolated DSP kernels (interrupts masked, `DWT->CYCCNT` read overhead subtracted):**
   - `Q31` biquad cascade with 64-bit accumulate (`HPF + 4 PEQ`, 5 stages)
   - Low-frequency `float64` HPF (`80 Hz` @ `48 kHz`)
   - Compressor envelope/gain stage (real thresholds and attack/release paths)
   - Send accumulation (`32×32` sample-major MACs)
   - Full DSP #1 (`32` strips) and DSP #2 (`32×32` sends, `32` buses, `Main L/R`, `8` matrix) chains
2. **Complete `12`- and `24`-sample (`48 kHz`) audio block callback (interrupts unmasked):**
   - Wrap the full audio block callback while **`SAI` TDM8 DMA**, **`SPI` parameter-bridge DMA**, **peak metering**, and **parameter/coefficient updates** are actively running in the background so real bus contention and ISR preemption are captured.

## How to run the benchmark
- **Worst-case active workload (no silent early-outs):**
  - Keep all `32` strips, `32` buses, `Main L/R`, and `8` matrix outputs active with non-zero stepped-level inputs exercising attack, release, and gain-reduction paths.
  - Run both **`100%` dense** and **`25%` sparse** send-matrix configurations.
- **Memory placement & build flags:**
  - `SYSCLK = 550 MHz`, `I-Cache` and `D-Cache` **enabled**.
  - DSP functions in **`ITCM`** (`.itcm_text`), hot per-strip/bus filter & compressor state in **`DTCM`** (`.dtcm_data`), and alignment delay lines (`32 × 1024 × 4 B`) in **`AXI SRAM`** (`.axi_data`, behind D-cache).
  - Recommended ARM-GCC flags: `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3` (plus `-ffunction-sections -fdata-sections`).
- **Execution & statistical logging (`>= 10,000` audio blocks):**
  - Call `dsp_bench_init()` once, then run `dsp_bench_run(&r, 12)` and `dsp_bench_run(&r, 24)` across **`>= 10,000` audio blocks** per configuration.
  - Record **min / median / p99 / max** cycles per sample (via debugger or UART) and evaluate against the `~70%` usable-cycle gate on DSP #2.
- **Host functional self-test** (logic and coverage only; host timings are meaningless):
  `gcc -O2 -DBENCH_HOST -DBENCH_COVERAGE dsp_bench.c host_test.c -o host_test -lm && ./host_test`

## Gate criteria
- **Proceed with dual `STM32H723`** only if `p99` and `max` (worst-block) dense DSP #2 stay `<= ~70%` of `8,600` usable cycles/sample (`<= 6,020` cycles/sample; or `<= ~70%` of `11,458` raw cycles/sample when measuring the unmasked callback with full `SAI`/`SPI` DMA and ISR traffic active) **and** the `SAI`/`I2S` data-line topology is verified against the target package datasheet (`4x SAI` gives at most `8` data lines vs `~14` in the `RP2354` baseline).
- Otherwise **pivot to an FPGA-based DSP engine**, not more MCUs.

## Known limits (do not read a pass as sign-off)
1. **The `75%` usable factor is an assumption.** Re-run with SAI TDM8 DMA, the 1 ms control/meter timer and SPI parameter-bridge traffic active, and use the worst block.
2. **Compressor is a linear-domain stand-in.** A log-domain compressor (log2/exp2 per sample) will cost more; treat the compressor figure as a lower bound.
3. **Not modelled:** insert send/return slot management, TDM packing, coefficient recompute on parameter change, 96 kHz (out of scope).
4. **Test signal** peaks near `-10 dBFS` so 64-bit accumulators cannot overflow; saturation/clip paths are not stress-tested.
5. **Coefficients are Q30**; `|a1| < 2.0` must hold for every filter (an 80 Hz HPF at 48 kHz has `a1 ~ -1.985`, very close to the limit, so check low-frequency filters at other sample rates).
