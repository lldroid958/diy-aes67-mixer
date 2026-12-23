# ECO-002: Control and Labeling Metadata for Control Surface (`mixer-control`)

- **Status:** `ACCEPTED` — schema v1 landed (`params/control_metadata.yaml` + `tools/check_control_metadata.py`); `GAP-13` remains `OPEN` pending `GAP-05` / `GAP-06`
- **Date:** 2026-12-18
- **Updated:** 2026-12-23 (schema v1 resolution, section 4)
- **Related Gap:** `GAP-13` (also interacts with `GAP-05`, `GAP-06`, `GAP-11`; item 7 also concerns `wmas-spec` control plane)
- **Origin:** `mixer-control`
- **Affected Files:** `eco/BACKLOG.md` (this filing); `params/control_metadata.yaml` (new), `tools/check_control_metadata.py` (new), `spec/sections/d-network-control-and-stacking.md` (new D.4). `docs/05-stacking-protocol.md` / `docs/08-analog-headroom-and-clock-servo.md` are referenced read-only (no edits needed for schema v1). **No changes to `fpga/golden/`, `fpga/rtl/`, or `fpga/sim/`.**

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
- [x] Control metadata schema added under `params/` and `python3 tools/check_params.py` passes — see §4 verification record (`PARAMS OK`, `CONTROL_METADATA OK`, `SELF-TEST 20/20`; combined re-run + `export_json` at merge gate)
- [ ] `spec/sections/d-network-control-and-stacking.md` updated (D.4 added; `docs/05` / `docs/08` unchanged) and `make pdf` builds cleanly (`make pdf`: `PENDING_VERIFICATION` — not run for this change)
- [ ] `wmas-spec` control-plane alignment verified for item 7 (`METER_TELEM` / Ping Insert)
- [ ] `GAP-05` and `GAP-06` dependencies cross-checked before closing `GAP-13`

## 4. Resolution — Schema v1 (2026-12-23)

**Landed artifacts (this change; `params/` + `tools/` + `spec/` + `eco/` only):**
- `params/control_metadata.yaml` — single source of truth covering items 1–10 (see the `eco002_item_map` inside the file).
- `tools/check_control_metadata.py` — schema integrity + frozen-contract cross-checks (`CONTROL_METADATA OK`), with a mutation self-test suite (`--self-test`, `20/20` caught).
- `spec/sections/d-network-control-and-stacking.md` — new D.4 summary.
- `eco/BACKLOG.md` — `GAP-13` row annotated; status stays `OPEN`.

**Decisions taken (`LOCKED`, `resolved_by: ECO-002`):**
- **IDs (item 1):** append-only `uint16` per parameter template + dotted string IDs (`{band}` placeholder; instance = scope + index). IDs are never reused or reassigned across spec revisions; retirement keeps the ID.
- **Ranges (item 4):** compressor user ranges equal the frozen `parameter_ranges` exactly; EQ `f0 20 Hz–20 kHz`, `Q 0.1–10`, gain `±18 dB` (contract-verified envelope); crosspoint `MUTE…+6.0 dB` (gain words `0` and `2^30` exact, `+6.0 dB` inside the `Q2.30` max); alignment delay `0–1024` samples, step `1` (docs/11 §4 BRAM line; the delay module contract itself is still to be frozen — capacity changes need an ECO).
- **Paging (item 6):** `32` encoders = `8` strips × `4`; pages `Input → EQ → Comp Main → Comp Ballistics → Delay/Insert → Routing`; channel EQ bands `1–5` (band `1` = HPF power-up), bus/Main/Matrix `1–4`.
- **Naming (item 9):** user-editable, `≤12` ASCII chars, `8`-color RGB888 palette, stored per **unit** (not scene-recalled; Unit B owns `B:*` labels; Unit A caches them for display via `PARAM_SYNC`).
- **Badges (item 10):** `FPGA` / `HOST` (`GAP-11`) / `EXT`, plus surface-local `AFE`; UI selectors carry no badge.
- **Confirmations:** no preamp-bypass control (`K_LINE` is the `-20 dB` pad); `halfband_fir` stays `static_frozen_prototype`; crossbar `ramp_ms: 2.0` and `watchdog_ramp_samples_96k: 4` are fixed, non-user-facing.

**Verification record (2026-12-23):**
- `python3 tools/check_control_metadata.py` → `CONTROL_METADATA OK`
- `python3 tools/check_control_metadata.py --self-test` → `CONTROL_METADATA SELF-TEST OK: 20/20 mutations caught`
- `python3 tools/check_params.py` → `PARAMS OK`
- `python3 tools/export_json.py` → `build/export/params.json` merged cleanly

**Still pending (`GAP-13` stays `OPEN`):**

| Item | Status | Blocker |
|---|---|---|
| Preamp gain user range/step/default + digital-trim range | `PENDING_DECISION` (`THAT6263` `-8…+34 dB` / `3 dB` provisional only) | `GAP-06` |
| `+48 V` mute/discharge/settle UI timings (`10–20` / `200–500` / `10–15 ms`) | `PENDING_MEASUREMENT` | bench (`M3B`) |
| Remote `B:` relay/`+48 V` confirmed-state display (`UNCONFIRMED` until then) | `PENDING_DECISION` | `GAP-05` ACK/retry + safe state |
| `HOST` badge enablement | `PENDING_DECISION` | `GAP-11` |
| AES67/WMAS port-map label counts (`32`/`20` envelope) | `PENDING_DECISION` | contract `production_dimensioning` (`GAP-02` envelope) |
| `wmas-spec` control-plane alignment (`METER_TELEM` / Ping Insert) | open checkbox in §3 | `wmas-spec` |
