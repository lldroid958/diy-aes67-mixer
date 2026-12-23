# Section A — Overall System Architecture & Latency

*(Detailed notes: `docs/01-architecture.md`, `docs/03-signal-and-latency.md`; parameters: `params/system.yaml`, `params/fpga_and_latency.yaml`.)*

## A.1 Physical & I/O Split (2U Rack System)
- **1U Main Unit (`~1.0 kg` core / `~3.2 kg` populated):** `12×` front XLR/TRS combo jacks, `1/4"` headphone cue (`PCM5102A` + `TPA6120A2`), `ST7789` LCD + push-encoder; rear `1×` DB25 input (`4` vocal channels), `8×` male XLR outputs, `1×` DB25 output (`8` IEM channels), `2×` RJ45/EtherCON (`1 Gbps`), `USB-C` (`32×32` UAC2), buffered/ESD-protected **open LVDS expansion ports** (`Bank 34` + `Bank 16`, available to WMAS, stacking, and 3rd-party dev-kit modules, `GAP-19`), and `IEC C14` mains inlet.
- **1U Companion Passive Patchbay:** Wireless receiver outputs, half-normalled IEM transmitter inputs (`Out 9–16`), DB25 links to the `4` transformer-routable vocal inputs, and `4` spare front pass-through jacks.

## A.2 Unified Routing, Inserts & Auto Delay Compensation (PDC)
- **Arbitrary Patching:** Any local analog (`16`), stacked Unit B (`16`), `AES67`, `USB` (`32×32`), or open **LVDS expansion** (`WMAS` / 3rd-party module) input patches to any of `32` mixer strips via the Artix-7 non-blocking crossbar (`src_id` / `dst_id`).
- **Pre/Post-DSP Insert Loops:** Any channel, bus (`1–32`), `Main`, or `Matrix` (`1–8`) Insert Send/Return patches through the unified `dst_id`/`src_id` table with a delay-matched `Active` vs. `Direct Thru` bypass and feedback-loop guard.
- **Insert Ping & PDC:** Internal FPGA DSP stages have fixed, delay-matched pipeline latencies; external inserts are measured via user-triggered fabric **"Ping Insert"** (`20.8 µs` @ `48 kHz`) and compensated in BRAM (`128 KB` = up to `21.3 ms`/ch), with per-bus opt-in/cap so low-latency IEM buses bypass global PDC.

## A.3 Deterministic Latency Summary
- **Local Analog-to-Analog (`48 kHz`):** `~0.35 – 0.65 ms` (ADC + `1–2` sample FPGA pipeline + DAC).
- **AES67 Wire-Out (`48 kHz`, `1 ms` `ptime`):** `~1.27 – 1.52 ms` (`~3.3 – 3.5 ms` end-to-end into Dante RX).
- **Direct Synchronous WMAS / Co-Located Link (`48 kHz`):** `~60 – 85 µs` (`3–4` samples; `~21 µs` @ `96 kHz`).
