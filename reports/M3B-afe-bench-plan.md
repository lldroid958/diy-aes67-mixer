# M3B — Analog Front-End Bench Coupon (1–2 Ch) — GAP-06 Decision Report

- **Coupon:** 1–2 channel analog input front-end (`M3B`, `docs/09`), rev `PENDING`
- **Decision:** `GAP-06` (`eco/BACKLOG.md`) — Option A (`THAT1580` / `PGA2500`) vs Option B (`THAT6263` + `TLV320ADC5140` internal PGA)
- **Params baseline:** `params/analog_frontend.yaml` @ commit `PENDING` (H-pad `4990 Ω ×2 / 1100 Ω`, `0.1%`; ADC FS `2.0 Vrms`; `+24 dBu` line; phantom windows `mute 10–20 ms / discharge 200–500 ms / settle 10–15 ms`)
- **Model oracle:** `python3 tools/sim_afe_noise_budget.py --self-test` → `AFE_NOISE_BUDGET: PASS`; predictions: `python3 tools/sim_afe_noise_budget.py --json build/afe_model.json` (ANALYTICAL only — **not** acceptance data)
- **Spec refs:** `spec/sections/b-analog-and-clocking.md`, `spec/sections/e-verification-and-standards.md` (M3B), `docs/05` §4, `docs/08` §1
- **Date / Operator / Analyzer cal due:** `PENDING` / `PENDING` / `PENDING`

> **Data discipline:** every measured cell below is `PENDING_MEASUREMENT` until filled with a
> recorded instrument reading + raw capture file + commit hash. Numbers labeled `DATASHEET`
> are vendor figures (condition + ref); numbers labeled `ANALYTICAL` come from the model script
> and are predictions, never measurements. Do not copy predictions into measured cells.

> **Safety:** `+48 V` phantom and charged blocking caps can deliver multi-amp transients into
> protection networks (THAT app notes). Current-limit the bench supply, use HV-rated probes,
> and never hot-plug the coupon with phantom ON except in the dedicated fault test T3.5.

---

## 1. Coupon BOM Variants

### 1.1 Shared front-end (per channel, both options)

| Item | Value / Part | Notes | Source |
|---|---|---|---|
| H-pad series legs | `4.99 kΩ ×2`, `0.1%` thin film | Pin 2 / Pin 3, ahead of `C_block` | PARAMS |
| H-pad shunt | `1.10 kΩ`, `0.1%` | switched across diff node | PARAMS |
| `K_LINE` relays | `2× Omron G6K-2F-Y DC5` (DPDT), coils paralleled | 3 poles used (2× bypass `R_s`, 1× open `R_p`), 1 spare; `42.2 mA/ch` coil budget | PARAMS + DATASHEET (en-g6k.pdf) |
| `K_48V` relay | `G6K-2F-Y DC5` (or HV-rated alternative) | 48 VDC break > 30 VDC rated-load voltage, < 60 VDC max → interlock mandatory | DATASHEET (en-g6k.pdf) |
| Phantom feed | `6.81 kΩ ×2`, `≥0.5 W`, `1%` | 338 mW continuous under pin-to-GND fault (ANALYTICAL) | PARAMS + IEC 61938 |
| `C_block` candidates | `10 / 22 / 47 µF`, `≥63 V` (NP if unipolar rails) | 22 µF = 626x app, 47 µF = 1580 app; fit all three footprints | DATASHEET (THAT app circuits) |
| Input protection | `R3/R4 ≥ 20 Ω` pulse-rated `≥0.25 W` + low-leakage clamps | 1N4148 GP (1580 app) / PMEG6020AELPX (626x app) | DATASHEET |
| CM bleed candidates | `10k / 22k / 47k / 100k / 220k / 330k` per leg + switched `2.2 kΩ` discharge FET | populate per T3 matrix; switched bleed engaged only during discharge | ASSUMPTION (model §5) |
| Relay drive | `74HC595` + transistor/ULN-class drivers, HW interlock gate `K_LINE=1 ⇒ K_48V=0` | interlock in hardware, not firmware-only (docs/05 §4) | docs/05 |
| ADC | `TLV320ADC5140` (coupon or `ADC5140EVM-PDK`), AVDD `3.3 V`, FS `2 Vrms` diff, input-Z sel `10 kΩ`, **DRE OFF** baseline | TDM8 to FPGA dev board / logic analyzer capture | PARAMS + DATASHEET (TI DS rev A) |
| SPI host | any bench MCU / USB-SPI adapter | gain + relay sequencing per docs/08 §1.B | docs/08 |

### 1.2 Option A1 — THAT1580 (fixed-R_G coupon)

| Item | Value | Notes |
|---|---|---|
| Preamp | `THAT1580N16-U`, `±15 V` rails (ASSUMPTION, CLI-overridable) | DS allows ±5…±18 V; max out +28.1 dBu typ @±15 V (DATASHEET) |
| `R_A = R_B` | `2.21 kΩ` (DS default noise condition) | gain `G = 1 + 4420/R_G` (DATASHEET) |
| `R_G` per gain row | 0 dB: open · 10 dB: 2.05 k · 20 dB: 499 · 30 dB: 143 · 40 dB: 44.2 · 50 dB: 14.0 · 60 dB: 4.42 · 65 dB: 2.49 Ω (E96) | ≤0.1 Ω trace/contact resistance at 60–65 dB (Kelvin layout) — ANALYTICAL |
| Production variant (optional row) | `THAT5171N32-U` controller | grid 5.6 / 13.6–68.6 dB ×1 dB; EIN −128 dBu @60 dB (DATASHEET, ~2 dB penalty vs fixed R_G) |
| ADC interface | diff out → RC anti-alias → AC-couple into ADC5140 | CM per ADC DS/EVM (`VERIFY_DATASHEET`) |

### 1.3 Option A2 — PGA2500

| Item | Value | Notes |
|---|---|---|
| Preamp | `PGA2500IDB`, **±5 V required** (DATASHEET) | gain 0 (unity) or 10–65 dB ×1 dB; **no 1–9 dB settings** |
| Extras | unity-gain pin, overload (OC) output → clip flag, DC servo caps | EIN −128 dBu @30 dB, Zs=150 Ω (DATASHEET; BW condition `VERIFY_DATASHEET`) |
| Line-mode risk | input R per pin `VERIFY_DATASHEET` (model placeholder 2 kΩ/pin) | low Z_in loads pad → ~−22 dB atten (ANALYTICAL); buffer or recalibrate |

### 1.4 Option B — THAT6263 + ADC PGA

| Item | Value | Notes |
|---|---|---|
| Preamp | `THAT6263N48-U` (dual), `±5 V` or `+10/0 V`, `VAD=+5 V`, `VD=+3.3 V` | −8…+34 dB ×3 dB (PARAMS); EIN −126 dBu @+34 dB, 150 Ω, 20 kHz (DATASHEET) |
| `C_G` / interstage | `470 µF` C_G; `10 µF` interstage; `V_CM` from ADC input CM (`VERIFY_DATASHEET`) | power-up thump procedure per DS (see T4.4) |
| Mic termination `R9` | **must switch out in PAD_IN** | else pad atten ≈ −22 dB (ANALYTICAL) |
| Upper gain | ADC5140 channel gain 0–42 dB ×1 dB + DSP 0.1 dB trim | noise-optimal split: max 6263 gain first (model §3) |

---

## 2. Test Equipment Required

| Equipment | Purpose | Min capability |
|---|---|---|
| Audio analyzer (APx515 class, or QA403 + balanced interface) | IL / THD+N / EIN / DR, A-wt + 22 Hz–22 kHz unwt | residual EIN ≤ −135 dBu, 20 kHz LPF + IEC 61672 A-wt |
| 150 Ω source jig + shielded short | EIN convention (150 Ω) and shorted-input floor | precision 150 Ω build-out, shielded enclosure |
| 6.5-digit DMM + LCR meter | pad R values, `C_block` actual C, bleed R | 0.01% R, C @1 kHz |
| 4-ch scope ≥200 MHz + HV differential probe | phantom V(t), relay coil/contact timing, click peaks | ≥100 V rated diff probe, single-shot capture |
| Programmable `+48 V` supply w/ current limit + fast output discharge (crowbar FET) | S1 rail-collapse scenario, fault injection | 0–60 V, ≥100 mA, remote on/off |
| Mic-load emulator | CC load 2/5 mA per leg + R 2k/3.3k/10k | IEC 61938 P48 budget checks |
| TDM capture (FPGA dev board or LA w/ TDM decode) | dBFS peaks, noise floor, clip flags | 24-bit, 48 kHz, sample-accurate |
| Thermal camera / thermocouple | feed-resistor & coil temperature rise | ±2 K |

> **Instrumentation & Outsourcing Decision (2026-12-25):** Preamp selection (`GAP-06`) may proceed analytically from vendor datasheets and `tools/sim_afe_noise_budget.py` without an upfront APx bench sweep. APx / freelancer outsourcing is **skipped** for `M3B` so outsourcing budget stays reserved for `wmas-spec` `M3-RF-1` calibrated RF characterization. Before spinning the 16-channel mainboard PCB, the 1–2 ch `M3B` coupon will still be sanity-checked locally using: (1) the on-board `TLV320ADC5140` + shielded `150 Ω` jig + FFT at high gain (`60 dB`) for EIN, (2) a standard oscilloscope + HV probe for `+48 V` discharge timing (`T3`, closing the `GAP-13` UI lock window) and relay click/pop (`T4`), and (3) a QuantAsylum QA403 or balanced pro audio interface looped into `ADC5140` for H-pad insertion loss and `+24 dBu` headroom (`T1`). Full APx sweeps are deferred unless publishable `< -110 dB` spec-sheet THD+N/CMRR figures are later required.

---

## 3. T1 — H-Pad Insertion Loss, Z_in, CMRR, +24 dBu THD+N

**Setup:** PAD_IN, preamp populated per variant, analyzer balanced out (Z_src recorded),
differential measurement at preamp input; sweep 20 Hz–20 kHz; DMM 4-wire for DC R.

**Steps:** (1) measure `R_s`, `R_p` actual; (2) IL(f) = 20·log10(V_pre/V_in); (3) Z_in(f) via
series-R substitution; (4) CMRR: drive both pins common-mode, 1 kHz + 20 kHz; (5) +24 dBu at
1 kHz, THD+N 22 Hz–22 kHz at ADC (default line gain), repeat 20 Hz / 20 kHz; (6) confirm
`+24 dBu → ~−3 dBFS` (Option B, +1 dB) per docs/09 acceptance.

| Metric | Condition | Prediction (ANALYTICAL) | Measured |
|---|---|---|---|
| IL, unloaded | params convention | −20.063 dB | `PENDING_MEASUREMENT` |
| IL, loaded (A1 / A2 / B) | Z_pre 20k / 4k(V) / 40k | −20.56 / −22.06 / −20.35 dB | `PENDING_MEASUREMENT` |
| IL flatness | 20 Hz–20 kHz | ±0.1 dB (MODEL) | `PENDING_MEASUREMENT` |
| Z_in | 1 kHz | ≥10 kΩ (PARAMS); 11080 Ω unloaded | `PENDING_MEASUREMENT` |
| CMRR | 1 kHz / 20 kHz, 0.1% matching | ≥60 dB (PROPOSED gate) | `PENDING_MEASUREMENT` |
| THD+N @ +24 dBu | 1 kHz, default line gain | ≤ −90 dB (PROPOSED gate) | `PENDING_MEASUREMENT` |
| ADC level @ +24 dBu | B: +1 dB; A1/A2: 0 dB | −3.6 / −4.8 / −6.3 dBFS | `PENDING_MEASUREMENT` |
| Pad dissipation | +24 dBu continuous | 6.1 mW/leg + 1.35 mW shunt; no drift | `PENDING_MEASUREMENT` |

**Gate T1 (PROPOSED):** IL within ±0.3 dB of loaded prediction, flat ±0.1 dB; Z_in ≥ 10 kΩ;
no clipping at +24 dBu; THD+N ≤ −90 dB. Record whether line-mode Z_pre ≥ 200 kΩ is needed.

---

## 4. T2 — 150 Ω EIN & Shorted-Input Noise, 0–65 dB, PAD_IN & PAD_OUT

**Setup:** 150 Ω jig at XLR (and shorted XLR), shielded box, DRE OFF, ADC Z-sel 10 kΩ,
gain grid `0,10,20,30,40,50,60,65 dB` (A2: mark 1–9 dB `n/a`); measure output noise at ADC,
EIN = noise_dBu − gain_total (+ pad atten correction when PAD_IN). Both weightings:
A-wt (20 Hz–20 kHz) and unweighted 22 Hz–22 kHz. ≥60 s averaging per cell.

**Steps:** (1) shorted-input floor per gain; (2) 150 Ω EIN per gain, PAD_OUT; (3) repeat
PAD_IN (line-referred); (4) THD+N vs gain at −1 dBFS; (5) optional DRE-ON low-level row
(label level-dependent); (6) optional A1+5171 production row.

| Option | G (dB) | EIN A-wt pred. | EIN unwt pred. | Measured A-wt | Measured unwt | Shorted floor |
|---|---|---|---|---|---|---|
| A1 THAT1580 | 0 | −99.5 | −97.0 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| A1 | 30 | −126.3 | −123.8 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| A1 | 60 | −131.3 | −128.8 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| A1 | 65 | −131.3 | −128.8 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| A2 PGA2500 | 30 | −126.9 | −124.4 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| A2 | 65 | −130.4 | −128.0 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| B 6263+PGA | 30 (28+2) | −125.6 | −123.1 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| B | 60 (34+26) | −127.9 | −125.4 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| B | 65 (34+31) | −127.9 | −125.4 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |

(Predictions = ANALYTICAL model @298.15 K; full grid via the model command above.
DATASHEET anchors: 1580 fig3 −129.8 U / −132 A @60 dB; 6263 −126 U @34 dB; PGA2500 −128 U @30 dB.)

**Gate T2 (PROPOSED):** measured EIN within 1.5 dB of DATASHEET anchor at each device's max
gain; A-vs-B high-gain delta recorded (model predicts ~3.4 dB at 60–65 dB favoring A).

---

## 5. T3 — +48 V Phantom Discharge & Relay Safety Interlock

**Setup:** HV diff probe pin2→shield (and pin3), scope single-shot; supply crowbar for S1;
mic emulator for S3; open XLR for S2/S4. `C_block` ∈ {10, 22, 47 µF} measured with LCR.

**Steps:** (1) charge to 48 V, phantom ON ≥10 s; (2) execute scenario; (3) capture V(t),
extract t(<1.0 V) and t(<0.1 V); (4) repeat ×10, log worst; (5) fault test T3.5: hot-plug /
pin-to-GND with phantom ON, verify clamp network survives and rails don't pump (220 µF on
VA− per 626x DS); (6) feed-resistor temp rise at 10 mA for 10 min; (7) interlock fault
injection: attempt `K_LINE=1 & K_48V=1` via 595 path and via `SCENE_RELAY` (docs/05) ×100 —
hardware must block every attempt; (8) verify sequence `mute 10–20 ms → K_48V=0 → wait
discharge → K_LINE latch → settle 10–15 ms → gain/trim → unmute` on scope (coil + contact).

| Scenario | C_block | t(<1 V) pred. | t(<0.1 V) pred. | Measured t1 | Measured t0.1 |
|---|---|---|---|---|---|
| S1 rail-collapse via 6.81k | 10 µF | 0.264 s | 0.421 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S1 | 22 µF | 0.580 s | 0.925 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S1 | 47 µF | 1.239 s | 1.976 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S2 bleed 100k, no mic | 22 µF | 8.52 s | 13.59 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S3 mic 3.3k present | 22 µF | 0.281 s | 0.448 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S4 switched 2.2k | 22 µF | 0.187 s | 0.299 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| S4 switched 2.2k | 47 µF | 0.400 s | 0.639 s | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |

| Safety check | Target | Measured |
|---|---|---|
| Interlock `K_LINE=1 ⇒ K_48V=0` (HW) | 100/100 blocked | `PENDING_MEASUREMENT` |
| Phantom budget w/ bleed (10 mA mic) | node ≥ 11 V (PROPOSED) | `PENDING_MEASUREMENT` |
| Feed R temp rise @10 mA, 10 min | < 40 K (PROPOSED) | `PENDING_MEASUREMENT` |
| Power-up/reset relay state | K_48V=0, muted (docs/05 safe state) | `PENDING_MEASUREMENT` |
| Rail pumping under T3.5 fault | no rail excursion beyond abs-max | `PENDING_MEASUREMENT` |

**Gate T3 (HARD):** chosen C_block + discharge scheme meets the params `200–500 ms` window
to <1.0 V **with mic present and open XLR**, and <0.1 V before unmute; interlock 100/100.
If unachievable, raise an ECO against `discharge_wait_ms` (do not silently relax).

---

## 6. T4 — Click/Pop During 2× G6K-2F-Y Switching (Mute-Before-Switch Sweep)

**Setup:** worst-case stimuli: (a) +24 dBu line, PAD toggle; (b) 150 Ω mic at +60 dB,
phantom OFF→PAD_IN; (c) K_XFMR toggle (if transformer coupon fitted). Capture ADC dBFS peak
and diff mVpp at preamp output; 20 cycles per cell, worst kept.

**Sweep:** mute lead ∈ {0, 5, 10, 15, 20} ms × settle hold ∈ {10, 15, 20} ms
(params: mute 10–20 ms, settle 10–15 ms; G6K operate/release ≤3 ms, bounce ≤0.7 ms — DATASHEET).

| Stimulus | lead/hold (ms) | Peak dBFS | Peak mVpp | Audible? |
|---|---|---|---|---|
| PAD toggle @ +24 dBu | 0/10 (mute defeated, characterization) | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| PAD toggle @ +24 dBu | 10/15 (production) | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| PAD toggle @ +24 dBu | 20/20 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| Phantom→PAD_IN @ +60 dB | 10/15 + T3 wait | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| K_XFMR toggle | 10/15 | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |

**T4.4 (Option B):** 626x power-up C_G thump procedure (DS: enable at +34 dB, system muted,
wait a few hundred ms, then target gain) — verify no thump on unmute: `PENDING_MEASUREMENT`.
**T4.5:** gain-change zipper with ZCD ON vs OFF (22–35 ms timeout, DATASHEET): `PENDING_MEASUREMENT`.

**Gate T4 (PROPOSED):** ≤ −70 dBFS peak at ADC with production timing (≈0.63 mVpk /
~1.3 mVpp sine-equiv at 2 Vrms FS); no audible pop at reference monitor gain.

---

## 7. T5 — GAP-06 Decision Rubric & Sign-Off

| # | Criterion | Weight | Pass threshold | A score | B score |
|---|---|---|---|---|---|
| 1 | High-gain EIN (60–65 dB, 150 Ω, unwt) | 25% | A ≤ −128 dBu; B ≤ −124 dBu; delta recorded | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| 2 | Line DR / THD+N / +24 dBu headroom | 20% | no clip @+24 dBu; THD+N ≤ −90 dB; DR ≥ 100 dB A-wt (PROPOSED) | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| 3 | Phantom discharge + interlock (T3) | 20% | HARD gate: window + 100/100 interlock | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| 4 | Click-free switching (T4) | 15% | ≤ −70 dBFS peak (PROPOSED) | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| 5 | BOM / power / rails / density | 10% | 16-ch fit: rails, mA, board area recorded | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |
| 6 | Gain grid / UX (zipper, ZCD, trim) | 10% | continuous UI gain via DSP trim; no zipper | `PENDING_MEASUREMENT` | `PENDING_MEASUREMENT` |

**Decision rule (PROPOSED):** weighted ≥ 80/100 with **zero hard-gate failures** (rows 2–3
hard items); if both pass, prefer A for quiet-dynamic EIN margin unless B's BOM/density
advantage is decisive — record rationale. Update `eco/BACKLOG.md` GAP-06 → `DONE` and
`params/analog_frontend.yaml` statuses (`h_pad`, `that6263`, `phantom_48v`) only via the
maintainer's normal params PR (this report changes no params).

**Sign-off:** Analog lead `PENDING` · Firmware/sequencing `PENDING` · System owner `PENDING` · Date `PENDING`

---

## 8. Evidence Conventions

- Raw captures (CSV/WAV/scope PNG) under `reports/data/M3B/<date>-<coupon-sn>/` with the
  instrument model, cal date, ambient T, and repo commit hash in a `README.txt`.
- Model predictions regenerated with `python3 tools/sim_afe_noise_budget.py --json …`;
  attach the JSON alongside measurements for delta tables. Never edit measured cells
  to match predictions — investigate deltas > 1.5 dB (EIN) / > 0.3 dB (IL).

## 9. VERIFY_DATASHEET Checklist (human double-check)

| Figure used | Where to verify |
|---|---|
| PGA2500 input R per pin (model: 2 kΩ/pin placeholder) | TI PGA2500 datasheet (SBOS232, doc no. recalled), ti.com/product/PGA2500 |
| PGA2500 unity-gain EIN (model: 20 nV/√Hz ASSUMPTION) | same |
| PGA2500 EIN BW/weighting @30 dB (assumed 20 kHz unwt incl. 150 Ω) | same |
| PGA2500 output swing / input limit @±5 V (1.5 V/leg headroom ASSUMPTION) | same |
| THAT1580 BW/THD @65 dB, R_G=2.49 Ω (extrapolated) | thatcorp.com THAT1580 DS 600187 rev01, figs 5/6 |
| THAT5171 EIN penalty per grid gain (−128 dBu @60 dB only) | thatcorp.com 1580/5171 page + 5171 DS |
| ADC5140 unweighted noise (white-noise conversion from A-wt DR) | TI TLV320ADC5140 DS rev A §7.5 |
| ADC5140 input CM for 626x V_CM / A1 AC-coupling | TI DS + ADC5140EVM user guide |
| G6K-2F-Y endurance @48 VDC / ≤15 mA (rated 1 A @30 VDC; UL 0.5 A @60 VDC) | Omron en-g6k.pdf + UL file |

## 10. Disposition

- **M3B coupon:** `PENDING` (Designed → Bench-tested requires T1–T4 evidence)
- **GAP-06:** `OPEN` → decision `PENDING_MEASUREMENT`
- **Instrumentation & Outsourcing (2026-12-25):** APx/outsourcing waived for `M3B` coupon; local scope + `ADC5140`/QA403 sanity check required before 16-ch PCB (see §2 note).
- **Known model limitations:** single-pole phantom RC ignores clamp diodes/mic reservoir;
  6263/PGA2500 two-parameter fits ±~1 dB between anchors; ADC unweighted floor assumes
  white noise; PGA2500 unity noise assumed; 5171 grid penalty from one published point.
