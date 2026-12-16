# Chips, SDKs & Firmware Stack

## Key Silicon
- **MCU / Network / USB:** `WCH CH32H417QEU6` (QFN128, dual-core RISC-V: 400 MHz V5F + 160 MHz V3F; internal PHY is `10/100M` only) + external `RTL8211F` or `TI DP83867IR` (`1 Gbps` RGMII PHY; `DP83867IR` provides `SFD` hardware timestamping).
- **DSP & Crossbar Engine (×1):**
  - *Active Architecture:* **`AMD/Xilinx Artix-7`** (`XC7A35T`, `XC7A50T`, or `XC7A100T`) — single sample-synchronous FPGA handling all TDM8/I2S I/O, non-blocking crossbar routing, `32` channel strips, `32` buses, `Main`, and `8` matrix outputs. See [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md).
  - *Archived MCU Baseline (`v0.1-mcu-baseline`):* Dual `RP2354` (`150 MHz`) and dual `STM32H723` (`550 MHz`) — superseded due to `32`-bus cycle-budget and `SAI` `8`-data-line limits (see [DSP Compute Budget & Benchmark Gate](07-dsp-compute-and-benchmark-gate.md)).
- **Audio Converters & Clock:** `4× TLV320ADC5140`, `2× PCM3168A`, `PCM5102A` + `TPA6120A2`, `24.576 MHz` `VCXO` + 16-bit DAC (`DAC8571`/`AD5693R` on `I2C1`, or `DAC8551`/`AD5662` on `SPI1` with `CS_VCXO_DAC_N`, primary) or `CS2100-CP` (`CLK_IN` fallback), `CDCLVC1108`.
- **Analog Front-End & Output Buffers:** `THAT6263` (or `THAT1580`/`PGA2500` per [Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)), `OPA1679` (balanced DAC line output buffers for `2× PCM3168A`), `G6K-2F-Y` relays (`-20 dB` input pad, `+48 V`, vocal transformer matrix), `74HC595` shift registers, Mu-metal shielded vocal input transformers (e.g., Lundahl `LL1538`/`LL1576` or Cinemag `CMMI-2C`).

## SDKs & Open-Source Stack
- **CH32H417:** WCH `CH32H417EVT` SDK (`openwch/ch32h417`) / RISC-V toolchain + `lwIP` (`LWIP_IGMP = 1` + MAC multicast hash filter for AES67 `239.69.x.x` & SAP `239.255.255.255`) + bare-metal `PTPv2` (`IEEE 1588-2008`, `UDP 319/320`, `224.0.1.129`) + custom zero-copy `SAI` TDM8 `DTCM` ↔ `RFC 3550` RTP (`L24`) & `SAP/SDP` module + `UDP 0xDFAC` stacking/control protocol. See [Gigabit Ethernet & AES67 Bring-Up Guide](06-gigabit-aes67-bringup.md).
- **Artix-7 FPGA (Active DSP Stack):** `SystemVerilog` / `Amaranth` (subject to pilot benchmark) + `Python`/`NumPy`/`SciPy` two-stage quantized golden oracle + `Verilator` / `cocotb` / `Icarus` + `SymbiYosys` formal + `Vivado` / `openFPGALoader` in `fpga/`. See [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md).
