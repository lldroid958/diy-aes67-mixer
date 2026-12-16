# Chips, SDKs & Firmware Stack

## Key Silicon
- **MCU / Network / USB:** `WCH CH32H417QEU6` (QFN128, dual-core RISC-V: 400 MHz V5F + 160 MHz V3F; internal PHY is `10/100M` only) + external `RTL8211F` or `TI DP83867IR` (`1 Gbps` RGMII PHY; `DP83867IR` provides `SFD` hardware timestamping).
- **DSP Engines (×2):** `Raspberry Pi RP2354` (`RP2354B` 80-pin QFN recommended for GPIO count).
- **Audio Converters & Clock:** `4× TLV320ADC5140`, `2× PCM3168A`, `PCM5102A` + `TPA6120A2`, `24.576 MHz` `VCXO` + 16-bit DAC (`DAC8551`/`AD5662`, primary) or `CS2100-CP` (`CLK_IN` fallback), `CDCLVC1108`.
- **Analog Front-End & Output Buffers:** `THAT6263` (or `THAT1580`/`PGA2500` per [Headroom & Clock Servo](08-analog-headroom-and-clock-servo.md)), `OPA1679` (balanced DAC line output buffers for `2× PCM3168A`), `G6K-2F-Y` relays (`-20 dB` input pad, `+48 V`, vocal transformer matrix), `74HC595` shift registers, Mu-metal shielded vocal input transformers (e.g., Lundahl `LL1538`/`LL1576` or Cinemag `CMMI-2C`).

## SDKs & Open-Source Stack
- **CH32H417:** WCH `CH32H417EVT` SDK (`openwch/ch32h417`) / RISC-V toolchain + `lwIP` (`LWIP_IGMP = 1` + MAC multicast hash filter for AES67 `239.69.x.x` & SAP `239.255.255.255`) + bare-metal `PTPv2` (`IEEE 1588-2008`, `UDP 319/320`, `224.0.1.129`) + custom zero-copy `SAI` TDM8 `DTCM` ↔ `RFC 3550` RTP (`L24`) & `SAP/SDP` module + `UDP 0xDFAC` stacking/control protocol. See [Gigabit Ethernet & AES67 Bring-Up Guide](06-gigabit-aes67-bringup.md).
- **RP2354 #1 & #2:** `pico-sdk` (C/C++) or `embassy-rp` / `rp235x-hal` (Rust) with custom `PIO` TDM8 state machines and `DMA` ping-pong ring buffers.
