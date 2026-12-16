# DSP Compute Budget, SAI Topology & STM32H723 Benchmark Gate

> [!NOTE]
> **Historical / Superseded by FPGA Pivot (`v0.1-mcu-baseline`):** The project has pivoted the DSP and crossbar routing engine to an **AMD/Xilinx Artix-7 FPGA** (see [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md)). This document and `benchmarks/stm32h723-dsp/` are retained as the rationale behind that decision.

This document records the cycle-budget analysis for the **32-strip / 32-bus / 8-matrix @ 48 kHz** target, explains why the original dual-`RP2354` baseline does not fit at the headline spec, evaluates **`STM32H723` (550 MHz)** and alternative architectures, and defines the **mandatory hardware benchmark gate** before PCB schematic/layout lock-in.

---

## 1. Baseline Reality Check: Dual `RP2354` (`150 MHz` @ `48 kHz`)

At `150 MHz` and `48 kHz`, each Cortex-M33 core has `3,125` raw cycles/sample (`6,250` dual-core). Assuming `~75%` usable cycles after ISRs, DMA contention, cross-core sync, metering, and coefficient updates yields **`~4,700` usable cycles/sample** per chip.

Using M33-derived per-sample cycle constants (biquad `12–20`, compressor `30–50`, per-strip overhead `25–40`, send MAC `2–3`):

| Workload (`48 kHz`) | Optimistic | Conservative | % of `4,700` Usable |
|---|---|---|---|
| **RP1: 32 strips** (`HPF + 4 PEQ + comp`) | `3,680` | `6,080` | **`78–130%`** |
| **RP2: Dense `32×32` sends** | `2,048` | `3,072` | `44–65%` |
| **RP2: 32 buses × (`4 PEQ + comp`)** | `2,976` | `4,960` | `63–106%` |
| **RP2: Main + 8 matrix + bus→main** | `~1,090` | `~1,790` | `23–38%` |
| **RP2 Total** | **`~6,100`** | **`~9,800`** | **`130–210%`** |

- The send matrix is **not** the dominant cost—**32 buses each running full EQ and compression** are.
- **Overclocking** (`196.608 MHz` = `8 × 24.576 MHz`, `4,096` cycles/sample/core) is outside Raspberry Pi's spec and still leaves RP2 at `~100–160%`.
- **`96 kHz`** halves every budget and is off the table on this silicon.
- **RAM-resident code:** DSP loops must execute from SRAM/ITCM; XIP flash cache misses destroy deterministic cycle counts.

---

## 2. `STM32H723` (`550 MHz` @ `48 kHz`) Cycle Budget & Realistic Load

At `550 MHz` and `48 kHz`:
- **Raw budget:** `11,458` cycles/sample (`550,000,000 / 48,000`).
- **Usable budget (`~75%`):** **`~8,600` usable cycles/sample** after ISRs, DMA contention, sync/metering, and coefficient updates.

Applying the same M33-derived cycle constants as a pre-measurement baseline:

| Engine (`550 MHz` @ `48 kHz`) | Optimistic | Conservative | % of `8,600` Usable |
|---|---|---|---|
| **DSP #1** (`32` strips: `HPF + 4 PEQ + comp`) | `3,680` | `6,080` | **`~43–71%`** |
| **DSP #2** (`32×32` sends + `32` buses × `[4 PEQ + comp]` + main + `8` matrix + bus→main) | `~6,100` | `~9,800` | **`~71–114%`** |

> [!WARNING]
> Do **not** assume DSP #1 is `"<45%"` or DSP #2 is `"<65%"`. At the conservative end (`~114%`), **DSP #2 exceeds `100%` of usable cycles even at `550 MHz`**.

### Cortex-M7 vs. Cortex-M33 & Precision Nuance
- **Dual-issue M7:** Cortex-M7 is dual-issue and can beat M33-derived constants on well-scheduled `Q31` or `float32` loops.
- **Precision cost:** `float32` biquads at an `80 Hz` HPF (`48 kHz`) suffer quantization noise at 24-bit depth, while `float64` biquads are **multi-cycle with no SIMD**. Practical precision is **`Q31` with a 64-bit accumulator (`SMLAL`)** or error-feedback `float32`, reserving `float64` only for low-frequency filters (such as an `80 Hz` HPF)—never assume double precision has zero overhead.

### Clocking Advantage (`I2S_CKIN`)
- `STM32H7` provides a dedicated **`I2S_CKIN`** pin that accepts the external `24.576 MHz` `MCLK_MASTER` directly into the `SAI`/audio clock tree, avoiding the `RP2350`/`RP2354` `XIN`-PLL constraint.

---

## 3. `SAI` Frame & TDM Data-Line Reality Check

- A single `SAI` frame is capped at **`256` bits** (up to `8` slots of `32` bits = **max `8` channels per data line**).
- DSP #1's assumed `RP2354` topology requires **`~14` data lines**:
  - `2` lines from local ADCs (`4× TLV320ADC5140`)
  - `4` lines from `CH32H417`
  - `4` lines to `CH32H417`
  - `4` lines to DSP #2
- A part with **four `SAI` peripherals** (two sub-blocks per `SAI`) provides **at most `8` data lines**.
- Exact peripheral/package pinouts (`SAI` vs. `I2S` instances across `STM32H723` variants and packages) **must** be verified directly in the ST datasheet before assuming any topology maps cleanly onto `SAI`. Inter-chip TDM/data-line links require explicit redesign once the exact part and verified data-line count are locked.

---

## 4. Scoped / Rejected Alternatives

- **`STM32H747` (Dual-Core M7 `480 MHz` + M4 `240 MHz`):** Removes the `DSP #1 → DSP #2` hop and latency, but `15,000` raw cycles (`~11,250` usable) and a Cortex-M4 core lacking a double-precision FPU only fit the optimistic case with zero margin.
- **Partial FPGA (Matrix Offload Only):** Relieves the `32×32` send matrix, **not** the `32` bus EQ/compressor chains (the larger cycle cost). A **full FPGA DSP engine** fits a static, sample-synchronous dataflow best architecturally, but carries the highest build/verification risk for a solo project.
- **SHARC / SigmaDSP (`ADSP-21489` / `ADAU1467`):** High DSP efficiency, but proprietary toolchains and legacy/single-source friction conflict with an open-source mixer, and `ADAU1467` was previously named without evaluation.

---

## 5. Mandatory Measurement / Benchmark Gate (Before Hardware Lock-In)

1. **Step 1 — Nucleo-H723ZG Bench Measurement:** Run the `benchmarks/stm32h723-dsp/` harness on an `STM32H723` Nucleo board (`SYSCLK = 550 MHz`, `ITCM` code, `DTCM` hot state/buffers, `AXI SRAM` delay lines behind D-cache, `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3`). Wrap in `DWT->CYCCNT` both:
   - **Isolated DSP kernels:** `Q31` biquad cascade with 64-bit accumulate, low-frequency `float64` HPF, compressor envelope/gain stage, and `32×32` send accumulation.
   - **Complete `12`- and `24`-sample (`48 kHz`) audio block callback:** Full DSP #1 / DSP #2 callback with active `SAI` + `SPI` DMA traffic, metering, and parameter updates running.
   Run worst-case active channel/bus/matrix counts (no silent early-outs; test **`100%` dense** and **`25%` sparse** sends) and record **min / median / p99 / max** cycles per sample across **`≥ 10,000` audio blocks**.
2. **Step 2 — Go / No-Go Criteria:** Proceed with dual `STM32H723` **only** if measured `p99` and `max` (worst-block) conservative load keeps **DSP #2 under `~70%` of usable cycles** (`≤ ~6,020` cycles/sample out of `8,600` usable) **and** the `SAI`/TDM data-line topology is verified against the target package datasheet.
3. **Step 3 — Pivot Rule:** If DSP #2 exceeds the `~70%` gate or `SAI` data lines cannot be reconciled cleanly, **pivot to an FPGA-based DSP engine** rather than chaining additional MCUs.

### 5.1 Harness workload definition & caveats
- The harness **measures the full DSP #1 / DSP #2 chains** (32 strips; dense `32x32` sends, 32 buses, Main L/R, 8 matrix outputs). Earlier revisions added unmeasured M33 constants (`3,072` sends + `1,790` main/matrix = `4,862` of the `6,020`-cycle gate) so the gate could not pass regardless of M7 behaviour; those constants are gone.
- Test input is a stepped-level 3-tone signal with loaded coefficients, so compressors run both attack and release / gain-reduction paths. Strip state and delay lines are per-strip (AXI SRAM, D-cache on).
- Remaining assumptions to validate: the `75%` usable factor (re-run with SAI DMA + ISRs active), linear-domain compressor (lower bound), and exclusion of insert/TDM-packing/coefficient-update cost. See `benchmarks/stm32h723-dsp/README.md`.

