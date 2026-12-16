# Chips, SDKs & Firmware Stack

## Key Silicon
- **MCU / Network / USB:** `WCH CH32H417QEU6` (QFN128, dual-core RISC-V: 400 MHz V5F + 160 MHz V3F; internal PHY is `10/100M` only) + external `RTL8211F` or `TI DP83867IR` (`1 Gbps` RGMII PHY; `DP83867IR` provides `SFD` hardware timestamping).
- **DSP Engines (×2):**
  - *Initial Baseline:* `Raspberry Pi RP2354` (`RP2354B` 80-pin QFN) — does not fit full `32`-bus EQ/comp spec at `150 MHz`.
  - *Current Candidate (Gated):* `ST STM32H723` (`550 MHz` Cortex-M7 with `I2S_CKIN`) — subject to the `Nucleo-H723ZG` cycle benchmark (`DSP #2 ≤ ~70%` usable) and `SAI` data-line verification. See [DSP Compute Budget & Benchmark Gate](07-dsp-compute-and-benchmark-gate.md).
  - *Scoped / Rejected Alternatives:* `STM32H747` (M4 lacks DP-FPU, optimistic fit only), Partial FPGA (relieves matrix, not `32` bus EQ/comp), Full FPGA (architecturally ideal, high solo build risk), `ADSP-21489` / `ADAU1467` (proprietary toolchain / legacy / unevaluated).
- **Audio Converters & Clock:** `4× TLV320ADC5140`, `2× PCM3168A`, `PCM5102A` + `TPA6120A2`, `24.576 MHz` `VCXO` + 16-bit DAC (`DAC8571`/`AD5693R` on `I2C1`, or `DAC8551`/`AD5662` on `SPI1` with `CS_VCXO_DAC_N`, primary) or `CS2100-CP` (`CLK_IN` fallback), `CDCLVC1108`.
- **Analog Front-End & Output Buffers:** `THAT6263` (or `THAT1580`/`PGA2500` per [Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)), `OPA1679` (balanced DAC line output buffers for `2× PCM3168A`), `G6K-2F-Y` relays (`-20 dB` input pad, `+48 V`, vocal transformer matrix), `74HC595` shift registers, Mu-metal shielded vocal input transformers (e.g., Lundahl `LL1538`/`LL1576` or Cinemag `CMMI-2C`).

## SDKs & Open-Source Stack
- **CH32H417:** WCH `CH32H417EVT` SDK (`openwch/ch32h417`) / RISC-V toolchain + `lwIP` (`LWIP_IGMP = 1` + MAC multicast hash filter for AES67 `239.69.x.x` & SAP `239.255.255.255`) + bare-metal `PTPv2` (`IEEE 1588-2008`, `UDP 319/320`, `224.0.1.129`) + custom zero-copy `SAI` TDM8 `DTCM` ↔ `RFC 3550` RTP (`L24`) & `SAP/SDP` module + `UDP 0xDFAC` stacking/control protocol. See [Gigabit Ethernet & AES67 Bring-Up Guide](06-gigabit-aes67-bringup.md).
- **RP2354 #1 & #2 (Baseline):** `pico-sdk` (C/C++) or `embassy-rp` / `rp235x-hal` (Rust) with custom `PIO` TDM8 state machines and `DMA` ping-pong ring buffers.
- **STM32H723 (Benchmark Gate):** `STM32CubeH7` / `ARM-GCC` + `CMSIS-DSP` (`Q31` with 64-bit accumulator / error-feedback `float32`, selective `float64` for low-frequency HPFs) + `DWT->CYCCNT` harness in `benchmarks/stm32h723-dsp/`.
