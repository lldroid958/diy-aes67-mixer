# Chips, SDKs & Firmware Stack

## Key Silicon
- **MCU / Network / USB:** `WCH CH32H417` (dual-core RISC-V: 400 MHz V5F + 160 MHz V3F) + `RTL8211F` or `TI DP83867IR` (`1 Gbps` RGMII PHY).
- **DSP Engines (×2):** `Raspberry Pi RP2354` (`RP2354B` 80-pin QFN recommended for GPIO count).
- **Audio Converters & Clock:** `4× TLV320ADC5140`, `2× PCM3168A`, `PCM5102A` + `TPA6120A2`, `CS2100-CP`, `CDCLVC1108`.
- **Analog Front-End:** `THAT6263`, `OPA1679`, `G6K-2F-Y` relays, `74HC595` shift registers, Mu-metal shielded vocal input transformers (e.g., Lundahl `LL1538`/`LL1576` or Cinemag `CMMI-2C`).

## SDKs & Open-Source Stack
- **CH32H417:** WCH `CH32H417` SDK / RISC-V toolchain + `lwIP` (with IGMPv2/v3 multicast for AES67 `239.69.x.x` & SAP `239.255.255.255`) + bare-metal `PTPv2` (`IEEE 1588-2008`, `UDP 319/320`) + custom zero-copy `RFC 3550` RTP (`L24`) & `SAP/SDP` module + `UDP 0xDFAC` stacking/control protocol.
- **RP2354 #1 & #2:** `pico-sdk` (C/C++) or `embassy-rp` / `rp235x-hal` (Rust) with custom `PIO` TDM8 state machines and `DMA` ping-pong ring buffers.
