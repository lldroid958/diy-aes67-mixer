# STM32H723 Pre-Benchmark Cycle, Kernel, and Memory Model (`48 kHz`)

> [!NOTE]
> **Historical / Superseded by FPGA Pivot (`v0.1-mcu-baseline`):** The project has pivoted the DSP and routing engine to an **AMD/Xilinx Artix-7 FPGA** (see [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md)). This model is retained for reference alongside `benchmarks/stm32h723-dsp/`.

This document provides the pre-Nucleo analytical baseline for `STM32H723` (`550 MHz` Cortex-M7 @ `48 kHz`): separating per-block fixed work from per-sample inner-loop work (`N = 12` vs. `N = 24`), defining assembly/kernel inspection TODOs, budgeting `ITCM` / `DTCM` / `AXI SRAM` and DMA traffic, and tracking outstanding measurements for both `100%` dense and `25%` sparse send cases.

---

## 1. Per-Block vs. Per-Sample Cycle Model (`48 kHz`)

At `48 kHz` (`20.833 µs/sample`) and `550 MHz`, the raw budget is **`11,458` cycles/sample** (`11,458 × N` cycles per block of `N` samples; `~8,600` usable cycles/sample assuming `~75%` after ISRs and bus contention).

Split total block cycles into **per-block fixed work** ($C_{\text{blk}}$, paid once every $N$ samples) and **per-sample work** ($C_{\text{smp}}$, paid $N$ times per block):

$$C_{\text{avg/sample}} = C_{\text{smp}} + \frac{C_{\text{blk}}}{N}$$

- **Per-block fixed work ($C_{\text{blk}}$ for $N = 12$ vs. $N = 24$):** DMA half/full transfer ISR entry/exit, block loop setup, coefficient updates/smoothing, and peak/RMS meter decay. Doubling $N$ from `12` to `24` halves $\frac{C_{\text{blk}}}{N}$ at the cost of `+0.25 ms` (`12` samples @ `48 kHz`) latency per hop.
- **Per-sample work ($C_{\text{smp}}$):** Biquad cascade stages, compressor envelope/gain/multiply, send matrix MACs, and bus/main/matrix summing.

### Parameterized Load Equations (Before Cortex-M7 Calibration)

Let:
- $b_{\text{biq}}$ = cycles per biquad stage per sample (`Q31` with 64-bit `SMLAL` accumulate or error-feedback `float32`; `float64` reserved for low-frequency poles such as an `80 Hz` HPF)
- $c_{\text{comp}}$ = cycles per compressor per sample (envelope follower + gain computer + VCA multiply)
- $o_{\text{strip}}$ = per-strip non-EQ/non-comp sample work (trim/gain, alignment delay tap, patch/routing)
- $m_{\text{send}}$ = cycles per active send MAC per sample
- $B_{\text{blk}}$ = per-block fixed cycles (ISR + coeff/meter update + loop setup)

**DSP #1** ($S = 32$ strips, $K_s = 5$ biquads [`HPF + 4 PEQ`], $u_s = 1$ compressor):

$$\text{Load}_{\text{DSP1}} = \frac{S \cdot \left(K_s \cdot b_{\text{biq}} + u_s \cdot c_{\text{comp}} + o_{\text{strip}}\right) + B_{\text{blk,1}} / N}{11{,}458}$$

**DSP #2** ($M_{\text{bus}} = 32$ buses, $K_b = 4$ biquads, $u_b = 1$ compressor, active send count $E_{\text{sends}}$, plus Main and $M_{\text{mtx}} = 8$ matrix outputs):

$$\text{Load}_{\text{DSP2}} = \frac{E_{\text{sends}} \cdot m_{\text{send}} + M_{\text{bus}} \cdot \left(K_b \cdot b_{\text{biq}} + u_b \cdot c_{\text{comp}}\right) + C_{\text{main+mtx}} + B_{\text{blk,2}} / N}{11{,}458}$$

- **Dense vs. sparse send check:** For `32 × 32` sends, `100%` dense is $E_{\text{sends}} = 1{,}024$ MACs/sample; at `25%` density (typical live IEM/aux routing), $E_{\text{sends}} = 256$ MACs/sample (`4×` lower send-matrix cost).

---

## 2. Pre-Bench Kernel & Assembly Verification TODO

Before running the full Nucleo gate, compile candidate kernels with `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3` (avoiding unsafe `-ffast-math` on `Q31` / `float64` filter state) and inspect `arm-none-eabi-objdump -d`:

- [x] **`Q31` Biquad Cascade (`SMLAL` / `SMLALD`):** Compiled with `arm-none-eabi-gcc 14.2.1` (`-O3`); inner sample loop (`0x542..0x59e`) is `31` instructions with `0` stack spills. (`sends_dense`: `5` insns / `0` spills; `sends_sparse`: `38` insns / `11` SP refs.)
- [ ] **Low-Frequency Filter Precision (`80 Hz` HPF @ `48 kHz`):** Analytical check `|a1| ≈ 1.985 < 2.0` (`Q30` has headroom); `f64_biquad_hpf` inner loop is `13` insns / `0` spills; measured `float64` scalar vs. `Q31` / error-feedback `float32` cycle comparison `Pending Nucleo`.
- [x] **Compressor Ballistics & Gain Path:** `q31_compressor` active-GR inner loop is `28` insns with `0` stack spills; harness refills the test signal every block outside the timed region so attack/release/gain-reduction branches stay covered.
- [ ] **Per-Block Overhead ($B_{\text{blk}}$):** Measure `SAI` + `SPI` DMA ISR entry/exit, coefficient smoothing, and meter decay separately for $N = 12$ and $N = 24$ (hardware ISR numbers `Pending Nucleo`).

---

## 3. Memory Placement (`ITCM` / `DTCM` / `AXI SRAM`) & DMA Budget

| Resource | Capacity (`STM32H723`) | Assigned Data / Code | Est. Footprint & Bandwidth | Pre-Bench Check |
|---|---|---|---|---|
| **`ITCM`** | `64 KB` | Hot DSP inner loops (`Q31` biquad, comp, send/sum) + audio block ISR | `~8–20 KB` `.itcm_text` | Verify `.itcm_text` fits with zero flash wait/cache misses |
| **`DTCM`** | `128 KB` | Biquad states, compressor states, send gains, `N = 12/24` scratchpads | `~16–32 KB` `.dtcm_data` | Single-cycle core access; zero `AXI` contention |
| **`AXI SRAM`** | `320 KB` | Alignment delay lines (`32 × 1024 × 4 B = 128 KB`), `7` histograms (`56 KB`), + `SAI`/`SPI`/`I2C` DMA buffers | `~184 KB` `.axi_data` + DMA buffers | Link with `stm32h723_bench.ld` & run `arm-none-eabi-size -A`; MPU non-cacheable DMA buffers or `SCB_Clean/InvalidateDCache_by_Addr` |
| **DMA Traffic** | `SAI`/`SPI`/`I2C` | Up to `8` `TDM8` data lines (`8 × 4 B × 48 kHz = 1.536 MB/s` per line) + `SPI`/`I2C` control | `~12.3 MB/s` (`SAI`) + `< 0.5 MB/s` (`SPI`/`I2C`) | Run `DWT->CYCCNT` with active DMA to measure real bus contention |

---

## 4. Outstanding Pre-Bench & Nucleo Gate Results

Harness status: `dsp_bench_run()` executes `≥ 10,000` blocks in the target build for $N = 12$ and $N = 24$ and reports `min / median / p99 / max` for isolated kernels, DSP #1, and DSP #2 dense/sparse. See [benchmarks/stm32h723-dsp/RESULTS.md](../benchmarks/stm32h723-dsp/RESULTS.md) for the full measured tables (all toolchain-derived counts and board runtime numbers remain `PENDING` / `Pending Nucleo` until run with `arm-none-eabi-gcc` and `NUCLEO-H723ZG`).

| Case | Block Size (`N`) | Min | Median | `p99` | Max (Worst Block) | Gate (`≤ 6,020` / `~70%`) | Status |
|---|---|---|---|---|---|---|---|
| **DSP #1 (`32` strips)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | Informational | `Pending Nucleo` |
| **DSP #1 (`32` strips)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | Informational | `Pending Nucleo` |
| **DSP #2 (`100%` dense sends)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | **Primary Gate** | `Pending Nucleo` |
| **DSP #2 (`100%` dense sends)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | **Primary Gate** | `Pending Nucleo` |
| **DSP #2 (`25%` sparse sends)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | Informational | `Pending Nucleo` |
| **DSP #2 (`25%` sparse sends)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | Informational | `Pending Nucleo` |
