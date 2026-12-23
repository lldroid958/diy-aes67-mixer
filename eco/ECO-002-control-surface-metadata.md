# ECO-002: Control and Labeling Metadata for Control Surface (`mixer-control`)

- **Status:** `PROPOSED`
- **Date:** 2026-12-18
- **Related Gap:** `GAP-13` (also interacts with `GAP-05`, `GAP-06`, `GAP-11`; item 7 also concerns `wmas-spec` control plane)
- **Origin:** `mixer-control`
- **Affected Files:** `eco/BACKLOG.md` (this filing); future `params/` metadata schema, `spec/sections/d-network-control-and-stacking.md`, `docs/05-stacking-protocol.md`, `docs/08-analog-headroom-and-clock-servo.md`. **No changes to `fpga/golden/`, `fpga/rtl/`, or `fpga/sim/`.**

## 1. Context & Problem Statement
The `mixer-control` hardware control surface (8 channel strips, 32 encoders each with a small display, touch screen, fader displays) must render parameter names, units, scaling, ranges, defaults, meter/readout formats, and routing/location labels for every user-facing parameter.

Currently, the frozen FPGA DSP contracts (`fpga/golden/contracts/biquad_cascade.yaml`, `compressor.yaml`, `halfband_fir.yaml`, `tdm_crossbar_router.yaml`) and `params/analog_frontend.yaml` define quantized internals and Gate A1 test `parameter_ranges`/`vector_matrix`, not user-facing control metadata. Under `AGENTS.md` rules 1–2, `mixer-control` cannot invent this metadata downstream.

## 2. Requested Scope & Open Items (`GAP-13`)
Define a single-source-of-truth control metadata specification for:
1. **Stable parameter IDs** surviving spec revisions (for encoder assignments).
2. **Display names** (long form + short form for encoder displays; surface handles truncation to physical display width).
3. **Units and display scaling** (`dB`, `Hz`, `ms`, `x:1` ratio; linear, log, or stepped mapping).
4. **User-level range, step, and default** for each FPGA effect (`biquad_cascade`: `bell`, `low_shelf`, `high_shelf`, `hpf`, `lpf`; `compressor`: `threshold_db`, `ratio`, `knee_db`, `attack_ms`, `release_ms`, `makeup_db`, `rms_ms`; alignment `delay`; and future `SRC`/`reverb` once contracted).
5. **Enumerated value labels** (`compressor` `detector_mode`: `peak`/`rms`; EQ `types`; preamp mode table in `docs/08`).
6. **Grouping and ordering** for paging across 32 encoders (e.g., EQ bands `1..N`, compressor main/ballistics).
7. **Meter and readout definitions:** `compressor` gain-reduction meter (`Q9.15` dB), `sat_flag` clip/saturation indicator, per-channel meter source/tap point, and `"Ping Insert"` latency readout (`20.8 µs` @ `48 kHz` fabric resolution) — coordinated with `wmas-spec` control plane.
8. **Analog front-end control labels:** `THAT6263` / preamp gain (range & step blocked on `GAP-06`), `-20 dB` pad (`K_LINE`), `+48 V` (`K_48V`), Ch 1–4 `4×2` vocal transformer matrix (`K_XFMR_A/B`), and the transient UI state shown during the `+48 V` mute/discharge/settle sequence (`10–20 ms` fade, `200–500 ms` discharge, `10–15 ms` relay settle; `PENDING_MEASUREMENT`).
9. **Source and destination naming:** Whether `src_id` / `dst_id` carry user-editable names, default names (`A:In 1–16`, `B:In 1–16`, `A:Out 1–16`, `B:Out 1–16`, `A:Bus 1–32`, `B:Bus 1–32`, `A:Main`, `A:Matrix 1–8`, etc.), max character length, and storage location (scene, console, or unit).
10. **Processing location tag** per chain node (`FPGA`, `host/Mac` under `GAP-11`, `external insert`) for surface badges.

### Spec Gap Confirmations (Baseline Audit)
- **No "preamp bypass" control:** Confirmed absent in `params/analog_frontend.yaml` and `docs/08-analog-headroom-and-clock-servo.md`; `mixer-control` drops it.
- **`SCENE_RELAY` over `UDP 0xDFAC` (`GAP-05`):** Confirmed `DEFERRED`; ACK/retry and safe-state policy are required before the surface can display confirmed remote `+48 V` state.
- **Label storage & channel/bus colors:** Confirmed unspecified in current `params/` and `spec/sections/`; tracked in `GAP-13`.
- **Non-user-facing blocks:** `halfband_fir.yaml` (`static_frozen_prototype`) exposes no user DSP tuning parameters; `tdm_crossbar_router.yaml` exposes runtime routing (`src_id` → `dst_id`) and `crosspoint_gain` (`Q2.30`), while `ramp_ms: 2.0` and `watchdog_ramp_samples_96k: 4` are fixed.

## 3. Verification & Parameter Impact
- [ ] Control metadata schema added under `params/` and `python3 tools/check_params.py` passes
- [ ] `spec/sections/d-network-control-and-stacking.md` (and `docs/05` / `docs/08` as needed) updated and `make pdf` builds cleanly
- [ ] `wmas-spec` control-plane alignment verified for item 7 (`METER_TELEM` / Ping Insert)
- [ ] `GAP-05` and `GAP-06` dependencies cross-checked before closing `GAP-13`
