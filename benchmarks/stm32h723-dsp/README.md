# `STM32H723` DSP Cycle Benchmark Harness (Nucleo-H723ZG Gate)

> [!IMPORTANT]
> **Scope:** This is **bench measurement code** for the mandatory Step 1 hardware gate on an `STM32H723` Nucleo board (`NUCLEO-H723ZG`). It is **not** final product sign-off—it exists to replace M33-derived cycle estimates with measured Cortex-M7 cycle counts before PCB schematic/layout lock-in.

## What Is Measured
1. **`Q31` Biquad Chain (`HPF + 4 PEQ`, 5 stages):** Direct-Form I with 64-bit accumulator (`int64_t` / `SMLAL`), plus an optional `float64` `80 Hz` HPF comparison to quantify the multi-cycle non-SIMD cost of double precision.
2. **Feedforward Compressor (`Q31` / `float32` envelope + gain):** Peak/RMS detector, soft-knee gain computer, and attack/release smoothing.
3. **Extrapolated System Load (`550 MHz` @ `48 kHz`):**
   - Raw budget: `11,458` cycles/sample
   - Usable budget (`~75%` after ISRs, DMA contention, sync/metering, coefficient updates): **`8,600` cycles/sample**
   - **DSP #1:** `32` strips (`HPF + 4 PEQ + comp` + per-strip overhead)
   - **DSP #2:** Dense `32×32` sends + `32` buses × (`4 PEQ + comp`) + `Main` + `8` matrix + bus→main

## Gate Criteria (Pass / Pivot)
- **Step 1:** Run `dsp_bench_run()` on `NUCLEO-H723ZG` at `550 MHz` (`SYSCLK = 550 MHz`), with DSP functions placed in **`ITCM`** (`64 KB`) and state/buffers in **`DTCM`** (`128 KB`), I-Cache/D-Cache enabled, and `DWT->CYCCNT` timing `12`-sample and `24`-sample blocks.
- **Step 2 (Proceed with Dual `STM32H723`):** Only if measured conservative **DSP #2 load is `≤ ~70%` of `8,600` usable cycles (`≤ ~6,020` cycles/sample)** **and** the `STM32H723` datasheet/package `SAI` + `I2S` pinout supports a verified inter-chip TDM topology (recall `4× SAI` provides at most `8` data lines vs. `~14` in the `RP2354` baseline).
- **Step 3 (Pivot):** Otherwise pivot to an FPGA-based DSP engine rather than chaining additional MCUs.
