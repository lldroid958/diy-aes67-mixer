# Analog Front-End Headroom, PTP Clock Servo & Stacking Reliability Notes

This document addresses three open hardware/firmware design risks identified during architecture review and records concrete engineering proposals (plus deferred TODOs) before schematic capture.

---

## 1. Input Level Headroom & Mic Preamp Gain Range

### Issues Identified
- **`THAT6263` Headroom & Gain Limits:** The `THAT6263` is a dual digitally-controlled preamp + ADC driver (`3 dB` steps, `-8 dB` to `+34 dB` gain, `+16.5 dBu` max input at minimum gain).
  1. **Line-Level Clipping (`+24 dBu`):** Pro balanced line sources up to `+24 dBu` will clip the `THAT6263` (`+16.5 dBu` ceiling), and the initial docs did not specify an attenuator/pad on the `K_LINE` bypass path.
  2. **Quiet Dynamic Mics (`+34 dB` Ceiling):** A `+34 dB` maximum analog gain is limiting for low-sensitivity dynamic microphones (e.g., Shure SM7B, EV RE20) that routinely require `+55` to `+60 dB` of clean gain.

### Proposed Solutions

#### A. Unified `-20 dB` Front-End Pad (`K_LINE` as Pad In/Out — Recommended)
- **Primary Recommendation:** Reuse a single relay-switched **`-20 dB` pad** ahead of the preamp for both hot mic/active DI signals and `+24 dBu` line inputs (`K_LINE` becomes a `PAD_IN / PAD_OUT` state rather than a separate preamp bypass):
  - **Headroom & Dynamic Range (`THAT6263`):** `+24 dBu` through the `-20 dB` pad is `+4 dBu` at the preamp input (well below `THAT6263`'s `+16.5 dBu` ceiling). At minimum gain (`-8 dB`), it lands at `-4 dBu` (`~-12 dBFS`) at the `TLV320ADC5140` (`2 Vrms` / `+8.2 dBu` full-scale); raising preamp gain to `+1 dB` places `+24 dBu` near `~-3 dBFS`, with DSP digital trim smoothing the `3 dB` preamp steps.
  - **What It Removes:** Eliminates the separate `OPA1679` line-receiver stage (`~16` sections / `4` quad op-amps), removes the single-ended vs. differential `TLV320ADC5140` drive ambiguity, and simplifies relay routing.
  - **Checks Required Before Schematic Lock-In:**
    1. *Pad position & interlock:* Place the `-20 dB` pad at the XLR/TRS input ahead of the preamp, with `+48 V` hardware-interlocked off whenever `K_LINE` is in line mode.
    2. *Input impedance & CMRR:* Pad must present a bridging impedance (`≥ 10 kΩ` differential) to line sources using `0.1%` matched resistors to preserve CMRR.
    3. *Noise floor:* Pad resistor thermal noise plus preamp noise at low gain (referred to the line input) will be higher than a direct line receiver—verify on the bench; only add a dedicated `OPA1679` bypass receiver (`~-15.8 dB` scaling `+24 dBu` → `2 Vrms`) if the lowest possible line noise floor is required.
    4. *Phantom feed & blocking caps:* With `K_48V` open, phantom bias resistors should float, but confirm DC-blocking caps and the feed network do not load or roll off the line input.

#### B. `-20 dB` Pad Schematic Note, `K_LINE` State Table & Gain Staging

- **Balanced H-Pad Topology, Values & Pole Count:**
  - Place a balanced H-pad ahead of the DC-blocking capacitors and preamp:
    - Series input legs: `R_s = 4.99 kΩ` (`0.1%`) on Pin 2 (`+`) and Pin 3 (`−`)
    - Shunt resistor: `R_p = 1.10 kΩ` (`0.1%`) switched across the differential node after `R_s`
  - **Resulting specs:** Differential attenuation `R_p / (2·R_s + R_p) = 1.10 / 11.08 ≈ -20.06 dB`; differential bridging impedance `Z_in = 11.08 kΩ` (`≥ 10 kΩ`); source impedance into preamp `≈ 1.0 kΩ`.
  - **Relay Pole Count (`2× G6K-2F-Y` or `1× 4PDT`):** When the pad is out (`PAD_OUT`), both `4.99 kΩ` series legs must be bypassed (otherwise they degrade mic EIN and CMRR), while the `1.10 kΩ` shunt must be disconnected. That requires **3 poles per channel** (2 poles to bypass `R_s` on Pin 2/3 + 1 pole to disconnect `R_p`). Because Omron `G6K-2F-Y` is **DPDT (2 poles)** (`1 A` / `30 VDC` / `125 VAC`, bifurcated crossbar AgPd/Au-clad contacts, `< 1.3 mA` at `+24 dBu`), use **2× `G6K-2F-Y` per channel** (both coils driven in parallel from the single `K_LINE[n]` latch/driver) or a single **4PDT** signal relay.
  - **Placement Relative to `4×2` Vocal Transformer Matrix (Ch 1–4):** For vocal channels 1–4 (selectable between front XLR and rear transformer-fed DB25), place the `-20 dB` pad **after the `4×2` transformer matrix / input selector and directly ahead of the preamp input**. This protects the preamp regardless of source and avoids disturbing the transformer primary source impedance/loading.
  - **Phantom Feed Coexistence:** `+48 V` `6.81 kΩ` feed resistors (`K_48V`) connect at the XLR node *ahead* of the DC-blocking capacitors (`C_block`); when `K_48V` is open, the `6.81 kΩ` resistors float so they do not load the `-20 dB` pad.

- **`K_LINE` / `K_48V` State Table & `SCENE_RELAY` Semantics:**

| Mode | `K_LINE` (`PAD`) | `K_48V` | Hardware Interlock | Typical Gain / Target |
|---|---|---|---|---|
| **Mic (Unpadded)** | `0` (`PAD_OUT`) | `0` (`OFF`) | Allowed | `-8` to `+34 dB` (`THAT6263`) or `0–60 dB` (`THAT1580`/`PGA2500`) |
| **Mic + Phantom** | `0` (`PAD_OUT`) | `1` (`ON`) | Allowed (`K_LINE = 0`) | Condenser / active DI |
| **Mic + `-20 dB` Pad** | `1` (`PAD_IN`) | `0` (`OFF`) | `K_LINE = 1` forces `K_48V = 0` | Hot condenser / active DI (no phantom when padded) |
| **Line (`+24 dBu`)** | `1` (`PAD_IN`) | `0` (`OFF`) | `K_LINE = 1` forces `K_48V = 0` | **`+1 dB` default** (`+24 dBu` → `~-3 dBFS`) |

  - **`SCENE_RELAY` & Phantom-Discharge Sequence:** Contact settling (`10–15 ms`) is much shorter than `+48 V` / blocking-cap discharge through `6.81 kΩ` + mic capacitance. Sequence transitions locally on the owning unit as:
    1. Mute / fade channel down (`~10–20 ms`)
    2. If `K_48V` was ON and is turning OFF (e.g., entering `PAD_IN` / `LINE` mode), latch `K_48V = 0` first and **wait for phantom & blocking-cap discharge** (`~200–500 ms`, sized to `C_block` and worst-case mic capacitance) before switching `K_LINE`—preventing pops or residual DC on a line source
    3. Latch `K_LINE` / `K_XFMR` relays and wait `~10–15 ms` for `G6K-2F-Y` contact settling
    4. Apply target preamp gain & DSP trim, then fade back up

- **Gain-Staging Policy (`THAT6263` + ADC + DSP Trim):**
  - **Line Mode Default:** Default `THAT6263` gain to **`+1 dB`** when `K_LINE = 1` (`+24 dBu` → `+4 dBu` post-pad → `~+5 dBu` / `~-3 dBFS` at `TLV320ADC5140`), or `-8 dB` (`~-12 dBFS`) if `12 dB` of extra peak margin is preferred.
  - **Stage Interaction:** Coarse `3 dB` analog `THAT6263` steps (`-8` to `+34 dB`) are combined with fine `0.1 dB` DSP trim in `DSP #1` so UI gain adjustments are continuous; in Option 2, `TLV320ADC5140`'s `1 dB` internal PGA (`0–42 dB`) supplies upper gain above `+34 dB` while DSP trim interpolates sub-dB steps.

#### C. Mic Preamp Gain Range (Two Options)
- **Option 1 (Recommended for Pro Mic Gain):** Replace `THAT6263` with **`THAT1580` + `THAT5171`/`THAT5173`** (`0` to `+60 dB`, `-129 dBu` EIN, SPI-controlled) or **`TI PGA2500`** (`+10` to `+65 dB` in `1 dB` SPI steps). Either option handles quiet dynamic mics in the analog domain with full headroom when paired with the unified `-20 dB` front-end pad.
- **Option 2 (Compact BOM / Keeping `THAT6263`):** Keep `THAT6263` (`-8` to `+34 dB`) for dual-channel density, pair it with the unified `-20 dB` front-end pad for `+24 dBu` line inputs, and use `TLV320ADC5140`'s internal low-noise programmable gain (`0` to `+42 dB` in `1 dB` steps) for the upper gain range—accepting a slightly higher noise-floor tradeoff at high gain that must be verified on a bench prototype.

---

## 2. PTP-to-Audio-Clock Servo, `SFD` Timestamps & `RP2354` Clocking

### A. Clock Discipline (`CS2100-CP` vs. VCXO + DAC Servo)
- **Issue:** The `CS2100-CP` `12.20` ratio register has roughly **`~1 ppm` LSB resolution** (`2^-20 ≈ 0.95 ppm`; verify exact datasheet quantization/dither limits). Steering a software PTP PI loop through `1 ppm` `I2C` register steps causes limit-cycling and makes smooth phase lock difficult.
- **Proposed Primary Path — `24.576 MHz` VCXO + 16-bit DAC Servo:**
  - Use a low-jitter **`24.576 MHz` VCXO** (e.g., `±50 ppm` pull range) driven by a **16-bit DAC** feeding `CDCLVC1108`: either an **`I2C1`-native 16-bit DAC** (`TI DAC8571` or `ADI AD5693R` on `I2C1`, requiring no extra chip-select) or an **SPI-only 16-bit DAC** (`TI DAC8551` or `ADI AD5662`) on `SPI1` with a dedicated **`CS_VCXO_DAC_N`** chip-select.
  - This yields **`<0.002 ppm` (`~1.5 ppb`)** frequency step resolution, smooth analog PI control, zero digital phase jumps, and lower audio clock jitter—matching standard AES67/Dante hardware practice.
- **Proposed Fallback (If Keeping `CS2100-CP`):**
  - Run `CS2100-CP` in **`CLK_IN` fractional-N PLL mode** driven by a high-resolution `CH32H417` timer/NCO `PLL_REF` pulse train rather than stepping the `I2C` ratio register directly.
- **Future Decision (WMAS `40.000 MHz` Coherent Sync):**
  - If integrating a `40.000 MHz` WMAS RF baseband (`AD9361`) over LVDS without ASRC, reserve a sync output (`2 kHz` `500 µs` `SUPERFRAME_SYNC` / `1 PPS` / `24.576 MHz`) to feed a jitter-cleaning PLL (`Si5345` / `LMK04828` / `AD9528`)—or upgrade to a shared dual-output jitter cleaner—so `24.576 MHz` audio and `40.000 MHz` RF stay frequency- and phase-locked with clean RF phase noise (see [Artix-7 FPGA Architecture](11-fpga-dsp-architecture.md#5-direct-synchronous-wmas--co-located-stacking-link-future-expansion)).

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
> **Deferred to Future Protocol Spec:** `UDP 0xDFAC` currently specifies a basic frame header without **ACK/retry semantics**, idempotent sequence handling, or a **safe-state policy on lost packets**. Because `SCENE_RELAY` remotely toggles `+48 V` phantom power, `K_LINE` (`-20 dB` pad), and vocal transformer relays on Unit B, reliable delivery and deterministic fault/timeout behavior must be designed before implementing stacking control firmware. Tracked in [Unit A/B Stacking Protocol & Failover](05-stacking-protocol.md).
