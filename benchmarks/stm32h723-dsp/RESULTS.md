# `STM32H723` Nucleo-H723ZG Benchmark Results Log

> [!NOTE]
> Populate this log after running `benchmarks/stm32h723-dsp/` on `NUCLEO-H723ZG` (`SYSCLK = 550 MHz`, `I/D-Cache ON`, `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -O3`). See [docs/10-stm32h7-pre-bench-model.md](../../docs/10-stm32h7-pre-bench-model.md).

## Build & Memory Footprint
- **Commit / Toolchain:** *TBD* (`arm-none-eabi-gcc --version`)
- **`.itcm_text` size:** *TBD* / `64 KB`
- **`.dtcm_data` size:** *TBD* / `128 KB`
- **`.axi_data` size:** *TBD* / `320 KB`
- **DMA Traffic Enabled:** `[ ] SAI TDM8` `[ ] SPI Bridge` `[ ] I2C Control`

## 1. Isolated Kernel & Disassembly Measurements (`DWT->CYCCNT`)
| Kernel | Precision | `objdump -d` Inner-Loop Insns | Measured Cycles / Sample | Notes |
|---|---|---|---|---|
| `5`-stage Biquad (`HPF + 4 PEQ`) | `Q31` + 64-bit `SMLAL` | *TBD* | *TBD* | |
| `80 Hz` HPF (`48 kHz`) | `float64` scalar | *TBD* | *TBD* | Check `|a1| < 2.0` vs Q30 |
| Compressor (active GR) | `Q31` / `float32` | *TBD* | *TBD* | Attack + release paths |
| `32×32` Send MACs (`100%` / `25%`) | `Q31` + 64-bit | *TBD* | *TBD* | Sample-major TDM input |
| Per-block fixed ($B_{\text{blk}}$) | ISR + meter + coeff | — | *TBD* (per block) | Compare $N=12$ vs $N=24$ |

## 2. Full-Callback Measurements (`>= 10,000` Audio Blocks @ `48 kHz`)
| Workload | `N` | Min | Median | `p99` | Max | % of `8,600` Usable (`p99` / `max`) | Pass (`<= 70%`)? |
|---|---|---|---|---|---|---|---|
| **DSP #1 (`32` strips)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | — |
| **DSP #1 (`32` strips)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | — |
| **DSP #2 (`100%` dense)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| **DSP #2 (`100%` dense)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| **DSP #2 (`25%` sparse)** | `12` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | — |
| **DSP #2 (`25%` sparse)** | `24` | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* | — |
