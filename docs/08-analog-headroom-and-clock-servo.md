# Analog Front-End Headroom, PTP Clock Servo & Stacking Reliability Notes

This document addresses three open hardware/firmware design risks identified during architecture review and records concrete engineering proposals (plus deferred TODOs) before schematic capture.

---

## 1. Input Level Headroom & Mic Preamp Gain Range

### Issues Identified
- **`THAT6263` Headroom & Gain Limits:** The `THAT6263` is a dual digitally-controlled preamp + ADC driver (`3 dB` steps, `-8 dB` to `+34 dB` gain, `+16.5 dBu` max input at minimum gain).
  1. **Line-Level Clipping (`+24 dBu`):** Pro balanced line sources up to `+24 dBu` will clip the `THAT6263` (`+16.5 dBu` ceiling), and the initial docs did not specify an attenuator/pad on the `K_LINE` bypass path.
  2. **Quiet Dynamic Mics (`+34 dB` Ceiling):** A `+34 dB` maximum analog gain is limiting for low-sensitivity dynamic microphones (e.g., Shure SM7B, EV RE20) that routinely require `+55` to `+60 dB` of clean gain.

### Proposed Solutions

#### A. Dedicated `+24 dBu` Line-Bypass Path (`K_LINE`)
- When `K_LINE` engages (hardware-interlocked with `+48 V` off), bypass the mic preamp completely into a dedicated **`OPA1679` balanced differential line receiver + resistive scaling pad**:
  - Scale **`+24 dBu` (`12.28 Vrms`) → `TLV320ADC5140` full-scale (`2.0 Vrms` / `+8.2 dBu`)**, requiring `~-15.8 dB` attenuation (`~0.163×` gain) using `0.1%` matched resistors to preserve CMRR.
  - Optionally add a relay-switched **`-20 dB` mic pad** ahead of the preamp for hot condensers or active DIs.

#### B. Mic Preamp Gain Range (Two Options)
- **Option 1 (Recommended for Pro Mic Gain):** Replace `THAT6263` with **`THAT1580` + `THAT5171`/`THAT5173`** (`0` to `+60 dB`, `-129 dBu` EIN, SPI-controlled) or **`TI PGA2500`** (`+10` to `+65 dB` in `1 dB` SPI steps + `0 dB` / `-20 dB` pad). Either option handles quiet dynamic mics in the analog domain with full headroom when paired with the `-15.8 dB` `K_LINE` bypass path.
- **Option 2 (Compact BOM / Keeping `THAT6263`):** Keep `THAT6263` (`-8` to `+34 dB`) for dual-channel density, add the dedicated `-15.8 dB` `K_LINE` bypass path for `+24 dBu` line inputs, and use `TLV320ADC5140`'s internal low-noise programmable gain (`0` to `+42 dB` in `1 dB` steps) for the upper gain range—accepting a slightly higher noise-floor tradeoff at high gain that must be verified on a bench prototype.

---

## 2. PTP-to-Audio-Clock Servo, `SFD` Timestamps & `RP2354` Clocking

### A. Clock Discipline (`CS2100-CP` vs. VCXO + DAC Servo)
- **Issue:** The `CS2100-CP` `12.20` ratio register has roughly **`~1 ppm` LSB resolution** (`2^-20 ≈ 0.95 ppm`; verify exact datasheet quantization/dither limits). Steering a software PTP PI loop through `1 ppm` `I2C` register steps causes limit-cycling and makes smooth phase lock difficult.
- **Proposed Primary Path — `24.576 MHz` VCXO + 16-bit DAC Servo:**
  - Use a low-jitter **`24.576 MHz` VCXO** (e.g., `±50 ppm` pull range) driven by a **16-bit SPI/I2C DAC** (e.g., `TI DAC8551` or `ADI AD5662`) feeding `CDCLVC1108`.
  - This yields **`<0.002 ppm` (`~1.5 ppb`)** frequency step resolution, smooth analog PI control, zero digital phase jumps, and lower audio clock jitter—matching standard AES67/Dante hardware practice.
- **Proposed Fallback (If Keeping `CS2100-CP`):**
  - Run `CS2100-CP` in **`CLK_IN` fractional-N PLL mode** driven by a high-resolution `CH32H417` timer/NCO `PLL_REF` pulse train rather than stepping the `I2C` ratio register directly.

### B. `DP83867IR` `SFD` Timestamps & RGMII Asymmetry
- **Issue:** `DP83867IR`'s `SFD` (Start-of-Frame Detect) pin pulses on **every Ethernet frame**, not just `PTPv2` packets. Firmware must correlate each timer-capture timestamp to the exact `UDP 319` (`Sync` / `Delay_Req`) frame, and must calibrate RGMII TX/RX path delay asymmetry.
- **Proposed Path:**
  - **Baseline (`DP83867IR` `SFD`):** Route `SFD` to a `CH32H417` hardware timer input-capture channel backed by a small **DMA capture ring buffer**, match each capture sequentially against MAC RX/TX descriptor completions, and store a calibrated TX/RX RGMII asymmetry offset in flash.
  - **Cleaner Hardware Upgrade (If `SFD` Correlation Proves Fragile):** Substitute a `1 Gbps` RGMII PHY with a **native IEEE 1588v2 hardware timestamper** (e.g., `Microchip LAN8840` or `VSC8541`) that parses PTP event frames in hardware and exposes dedicated timestamp registers / `1 PPS`.

### C. `RP2354` Clocking (`GPIO20` `GPIN` vs. `XIN`)
- **Issue:** On the `RP2350`/`RP2354` family, `GPIO20` (`CLOCK GPIN0`) can feed clock generators directly, **but cannot be used as the `PLL_SYS` reference** (only `XOSC`/`XIN` feeds the PLLs; verify against the `RP2350` datasheet).
- **Proposed Fix:**
  - **If staying on `RP2354`:** Feed the `24.576 MHz` `MCLK_MASTER` from `CDCLVC1108` directly into **`XIN`** (external CMOS clock / `XOSC` bypass mode, verifying voltage/swing limits in the datasheet) so `PLL_SYS` can lock and cleanly generate integer-divided `12.288 MHz` `AUDIO_BCLK` and `48 kHz` `AUDIO_FSYNC`.
  - **If migrating to `STM32H723`:** Feed `24.576 MHz` directly into `STM32H7` **`I2S_CKIN`**, avoiding the `RP2350` `XIN`-PLL constraint altogether.

---

## 3. Stacking Protocol (`UDP 0xDFAC`) Reliability — Future TODO

> [!NOTE]
> **Deferred to Future Protocol Spec:** `UDP 0xDFAC` currently specifies a basic frame header without **ACK/retry semantics**, idempotent sequence handling, or a **safe-state policy on lost packets**. Because `SCENE_RELAY` remotely toggles `+48 V` phantom power, `K_LINE` bypass, and vocal transformer relays on Unit B, reliable delivery and deterministic fault/timeout behavior must be designed before implementing stacking control firmware. Tracked in [Unit A/B Stacking Protocol & Failover](05-stacking-protocol.md).
