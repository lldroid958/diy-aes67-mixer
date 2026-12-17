# Section B — Analog Front-End, Converters & Clocking

*(Detailed notes: `docs/02-pinout-and-clocks.md`, `docs/08-analog-headroom-and-clock-servo.md`; parameters: `params/analog_frontend.yaml`, `params/clocking.yaml`.)*

## B.1 Input Headroom, Unified `-20 dB` H-Pad & Preamps
- **Unified `-20 dB` Balanced H-Pad (`K_LINE` = `PAD_IN / PAD_OUT`):**
  - `R_s = 4.99 kΩ` (`0.1%`) on Pin 2/3 + `R_p = 1.10 kΩ` (`0.1%`) shunt → `Z_in = 11.08 kΩ` bridging (`≥ 10 kΩ`), attenuation `-20.06 dB`.
  - **Relay Pole Count:** `3` poles/channel (bypass both `R_s` legs + open `R_p` when `PAD_OUT`) → **`2× G6K-2F-Y` (DPDT)** driven in parallel from `K_LINE[n]`, or `1× 4PDT`. Placed *after* the Ch `1–4` `4×2` Mu-metal vocal transformer matrix and directly *ahead* of the preamp.
  - **Line-Mode Gain Staging:** `+24 dBu` through the `-20 dB` pad = `+4 dBu` at preamp input; default `THAT6263` gain `+1 dB` places `+24 dBu` near `~-3 dBFS` at `TLV320ADC5140` (`2 Vrms` / `+8.2 dBu` full-scale).
  - **Mic Preamp Selection (`GAP-06`):** Bench-verify `THAT1580`/`PGA2500` (`0–65 dB` analog) vs. `THAT6263` (`-8` to `+34 dB`) + `TLV320ADC5140` internal PGA (`0–42 dB`) on a 1–2 ch coupon (`M3B`).
- **Safe `+48 V` Discharge Sequence:** `mute fade (10–20 ms) → K_48V OFF → wait for 6.81 kΩ / blocking-cap discharge (~200–500 ms) → latch K_LINE / K_XFMR → settle (10–15 ms) → gain/trim → unmute`.

## B.2 Converters & Master Clock Tree
- **Converters:** `4× TLV320ADC5140` (`I2C1` `0x4C–0x4F`, `2× TDM8`), `2× PCM3168A` (`I2C1` `0x44–0x45`, `2× TDM8` + `OPA1679` balanced output buffers), `PCM5102A` + `TPA6120A2` headphone cue (`I2S`).
- **Master Clock Servo:** **`24.576 MHz` VCXO (`±50 ppm`) + 16-bit DAC** (`I2C1` `DAC8571`/`AD5693R` or `SPI1` `DAC8551`/`AD5662` with `CS_VCXO_DAC_N`) → `CDCLVC1108` fanout (`CS2100-CP` `CLK_IN` pulse-train mode as fallback).
- **WMAS Coherent Sync (`GAP-07`):** Both `24.576 MHz` (`12,288` cycles) and `40.000 MHz` (`20,000` cycles) divide cleanly into the `500 µs` (`2 kHz`) superframe; reserve a `2 kHz` `SUPERFRAME_SYNC` / `1 PPS` sync export for future jitter-cleaning PLL (`Si5345`/`LMK04828`) lock.
