# `STM32H723` Nucleo-H723ZG Benchmark Results Log

> [!NOTE]
> Populate after running `benchmarks/stm32h723-dsp/` on `NUCLEO-H723ZG` (`SYSCLK = 550 MHz`, `I/D-Cache ON`, flags: `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3 -ffunction-sections -fdata-sections`). See [docs/10-stm32h7-pre-bench-model.md](../../docs/10-stm32h7-pre-bench-model.md).

## Build & Memory Footprint

- **Commit / Toolchain:** `arm-none-eabi-gcc.exe (Arm GNU Toolchain 14.2.Rel1) 14.2.1 20241119`
- **`.itcm_text` size:** **`2,080` B** / `64 KB` (`65,536` B)
- **`.dtcm_data` size:** **`48,612` B** (`~47.5 KB`) / `128 KB` (`131,072` B)
- **`.axi_data` size:** **`188,444` B** (`~184.0 KB`) / `320 KB` (`327,680` B)
- **Linked ELF `.text` (FLASH):** **`6,776` B** / `1024 KB` (`dsp_bench.elf` total `246,584` B)
- **DMA Traffic Enabled:** `[ ] SAI TDM8` `[ ] SPI Bridge` `[ ] I2C Control` *(Nucleo runtime pending)*

## 1. Isolated Kernel & Disassembly Measurements (`DWT->CYCCNT`)

`objdump -d` inner-loop counts and spill checks are produced by `python3 inspect_kernels.py dsp_bench.o`.

| Kernel | Precision | `objdump -d` Inner-Loop Insns | Stack Spills | Measured Cycles / Sample (`min / median / p99 / max`) | Notes |
|---|---|---|---|---|---|
| `5`-stage Biquad (`HPF + 4 PEQ`) | `Q31` + 64-bit `SMLAL` | **`31`** (`0x542..0x59e`, `smull`/`smlal`) | **`0`** (inner loop) | `Pending Nucleo` | `ITCM`; `.constprop.0`/`.1` |
| `80 Hz` HPF (`48 kHz`) | `float64` scalar | **`13`** (`0x378..0x3a6`) | **`0`** | `Pending Nucleo` | Analytical `|a1| ≈ 1.985 < 2.0` |
| Compressor (active GR) | `Q31` | **`28`** (`0x036..0x088`) | **`0`** | `Pending Nucleo` | Attack + release paths |
| `32×32` Send MACs (`100%`) | `Q31` + 64-bit | **`5`** (`0x142..0x150`) | **`0`** | `Pending Nucleo` | Sample-major TDM input |
| `32×32` Send MACs (`25%`) | `Q31` + 64-bit | **`6`** (`0x1d2..0x1e4`) | **`0`** | `Pending Nucleo` | `#pragma GCC unroll 1`; `8` sends/bus |
| Per-block fixed ($B_{\text{blk}}$) | ISR + meter + coeff | — | — | `Pending Nucleo` | Compare $N=12$ vs $N=24$ |

## 2. Full-Callback Measurements (`>= 10,000` Audio Blocks @ `48 kHz`)

Target and host builds both default to `BENCH_MEASURE_BLOCKS = 10000` (host timings are meaningless; `host_test` validates logic/coverage only). Full-chain histograms (`shift = 2`, `4096` bins) clamp values above `16,380` cycles/sample into the top bin (`max` is tracked separately and remains exact); isolated-kernel histograms (`shift = 1`) clamp above `8,190` cycles/sample.

| Workload | `N` | Min | Median | `p99` | Max | % of `8,600` Usable (`p99` / `max`) | Pass (`<= 70%`)? |
|---|---|---|---|---|---|---|---|
| **DSP #1 (`32` strips)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #1 (`32` strips)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #2 (`100%` dense)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` |
| **DSP #2 (`100%` dense)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` |
| **DSP #2 (`25%` sparse)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #2 (`25%` sparse)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |

Gate rule: `p99` and `max` dense DSP #2 must stay `<= 6,020` cycles/sample (`70%` of `8,600` usable). The harness reports both `gate_pass_dsp2` (`max`) and `gate_pass_dsp2_p99`.
