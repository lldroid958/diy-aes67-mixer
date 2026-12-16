# `STM32H723` Nucleo-H723ZG Benchmark Results Log

> [!NOTE]
> Populate after running `benchmarks/stm32h723-dsp/` on `NUCLEO-H723ZG` (`SYSCLK = 550 MHz`, `I/D-Cache ON`, flags: `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3 -ffunction-sections -fdata-sections`). See [docs/10-stm32h7-pre-bench-model.md](../../docs/10-stm32h7-pre-bench-model.md).

## Build & Memory Footprint

- **Commit / Toolchain:** `PENDING` (`arm-none-eabi-gcc --version`)
- **`.itcm_text` size:** `PENDING` / `64 KB` (run `arm-none-eabi-size -A dsp_bench.o`)
- **`.dtcm_data` size:** `PENDING` / `128 KB`
- **`.axi_data` size:** `PENDING` / `320 KB` (analytical baseline: `128 KB` delay lines + `56 KB` histograms ≈ `184 KB`)
- **Linked ELF section sizes:** `PENDING` / `size_linked.txt`
- **DMA Traffic Enabled:** `[ ] SAI TDM8` `[ ] SPI Bridge` `[ ] I2C Control`

## 1. Isolated Kernel & Disassembly Measurements (`DWT->CYCCNT`)

`objdump -d` inner-loop counts and spill checks are produced by `python3 inspect_kernels.py dsp_bench.o`.

| Kernel | Precision | `objdump -d` Inner-Loop Insns | Stack Spills | Measured Cycles / Sample (`min / median / p99 / max`) | Notes |
|---|---|---|---|---|---|
| `5`-stage Biquad (`HPF + 4 PEQ`) | `Q31` + 64-bit `SMLAL` | `PENDING` | `PENDING` | `PENDING` | `ITCM`; zero-spill target |
| `80 Hz` HPF (`48 kHz`) | `float64` scalar | `PENDING` | `PENDING` | `PENDING` | Analytical `|a1| ≈ 1.985 < 2.0` |
| Compressor (active GR) | `Q31` | `PENDING` | `PENDING` | `PENDING` | Attack + release paths |
| `32×32` Send MACs (`100%`) | `Q31` + 64-bit | `PENDING` | `PENDING` | `PENDING` | Sample-major TDM input |
| `32×32` Send MACs (`25%`) | `Q31` + 64-bit | `PENDING` | `PENDING` | `PENDING` | `8` sends/bus |
| Per-block fixed ($B_{\text{blk}}$) | ISR + meter + coeff | — | — | `PENDING` | Compare $N=12$ vs $N=24$ |

## 2. Full-Callback Measurements (`>= 10,000` Audio Blocks @ `48 kHz`)

Target build: `BENCH_MEASURE_BLOCKS = 10000`. Host self-test: default `2,000` blocks (host timings are meaningless).

| Workload | `N` | Min | Median | `p99` | Max | % of `8,600` Usable (`p99` / `max`) | Pass (`<= 70%`)? |
|---|---|---|---|---|---|---|---|
| **DSP #1 (`32` strips)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #1 (`32` strips)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #2 (`100%` dense)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` |
| **DSP #2 (`100%` dense)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` |
| **DSP #2 (`25%` sparse)** | `12` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |
| **DSP #2 (`25%` sparse)** | `24` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | `Pending Nucleo` | — |

Gate rule: `p99` and `max` dense DSP #2 must stay `<= 6,020` cycles/sample (`70%` of `8,600` usable). The harness reports both `gate_pass_dsp2` (`max`) and `gate_pass_dsp2_p99`.
