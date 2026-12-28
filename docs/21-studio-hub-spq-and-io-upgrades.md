# 21 — Studio Hub SPQ Room-Correction DSP & Hardware I/O Upgrades

> **Status:** `PENDING_DECISION` (`GAP-22`) — Follow-up specification to [docs/20-daw-studio-bridge.md](20-daw-studio-bridge.md) (`GAP-21` / PR #118). Defines the **SPQ-class room-correction DSP** (`16 ch × 16 SVF = 256` filters + fractional-sample speaker alignment delay), the **MTRX Studio–style `512×512` 1:N routing + `256×16` monitor summing** split, and the **1U studio carrier hardware/clocking upgrades** (`2×` ADAT optical, BNC Word Clock, optional `44.1/88.2 kHz` clock support, flagship `ES9038PRO`/`ES9028PRO` DACs, and flagship tracking ADCs) while preserving the locked `ECO-001` Artix-7 `FGG484`/`FBG484` core and frozen `fpga/golden/` contracts until a formal ECO closes `GAP-22`.

---

## 1. Architectural Scope & Relationship to `GAP-21`

[PR #118](https://github.com/lldroid958/diy-aes67-mixer/pull/118) (`GAP-21`) established the host-side DAW/EUCON tracking and cue-monitoring bridge on top of the existing `32×32` live-mixer hardware. Replicating a full **Avid MTRX Studio–class 1U studio hub** (handling up to `9.1.6` Dolby Atmos room calibration, multi-format studio I/O, and reference-grade converter headroom) requires two extensions that `GAP-21` intentionally left out of scope:

1. **FPGA SPQ Room-Correction DSP & Studio Routing Split:**
   - Refactoring `fpga/rtl/biquad_cascade_5band.sv` into a **BRAM-backed, pipelined time-multiplexed `16 ch × 16 SVF` (`256`-filter) engine** (`spq_svf_engine.sv`) plus a **per-channel integer + fractional-sample alignment delay** stage (`spq_frac_delay.sv`).
   - Splitting the studio routing fabric into a **`512×512` 1:N non-blocking patchbay** + a **`256×16` monitor/fold-down/cue summing matrix** (dropping full-console 32-strip/32-bus dynamics when running the studio-hub bitstream).
2. **1U Studio Carrier PCB, Converter & Clocking Upgrades:**
   - Adding **`2×` ADAT optical RX/TX**, **BNC Word Clock In/Out**, optional **`44.1 / 88.2 kHz`** clock-family support, **flagship `128–132 dB` DR DACs** (`ES9038PRO`/`ES9028PRO`), and a **flagship 2- or 4-channel tracking ADC** on Ch 1–4 inside Bank 35's spare I/O budget on a dedicated **1U studio carrier PCB** with strict analog/digital isolation.

> **Governance Rule:** This document does **not** modify locked `params/*.yaml`, `fpga/golden/`, or `ECO-001` bank assignments. All Vivado resource/timing figures and analog bench numbers below are analytical estimates (`PENDING_MEASUREMENT` per `AGENTS.md` §2.1) until verified on hardware and ratified via an ECO.

---

## 2. SPQ Room-Correction DSP Architecture (`256` SVFs + Fractional Delay)

### 2.1 Why `biquad_cascade_5band.sv` Must Be Refactored
The frozen Phase-1 `fpga/rtl/biquad_cascade_5band.sv` matches `fpga/golden/svf_tpt/svf_model.py` (`Q1.23` data, `Q5.43` state, `Q2.33` coeffs) bit-for-bit, but cannot be scaled directly to `16 ch × 16 bands = 256` filters by parameter change alone:
- `NUM_BANDS` is hardcoded as `localparam int NUM_BANDS = 5`.
- Coefficient shadow/active tables (`sh`, `act`) and recursive state (`s1_mem`, `s2_mem`) are register arrays: `256 × 8 × 35 bits × 2 banks = 143,360` flip-flops alone (exceeding `XC7A100T`'s `126,800` FFs).
- The `9` wide (`35 × 48`-bit) multiplies inside `always_comb` are unfolded and combinational (`~54` DSP48E1 equivalent and unable to close timing at `98.304` / `147.456 MHz`).

### 2.2 BRAM-Backed, Pipelined TDM SVF Engine (`spq_svf_engine.sv`)
To preserve **Tier-1 bit-exactness** against the frozen `fpga/golden/svf_tpt/svf_model.py` oracle while fitting comfortably inside Artix-7:

| Design Parameter | Specification | Rationale |
|---|---|---|
| **Filter Capacity** | `NUM_CHANNELS = 16` × `NUM_BANDS = 16` = **`256` SVF/TPT filters** | Covers `9.1.6` Atmos (16 speaker channels) × 16 bands/ch (PEQ, shelves, HPF/LPF, and cascaded 2nd-order Butterworth sections for Linkwitz-Riley 24 dB/oct bass management) |
| **Numerics (Unchanged)** | `Q1.23` I/O, `Q5.43` state, `Q2.33` coeffs (`COEFF_FRAC = 33`) | Preserves frozen Gate A1 oracle (`biquad_cascade.yaml`); zero limit-cycle noise at `20 Hz` / `96 kHz` |
| **Cycle Budget** | **`8` cycles/filter @ `48 kHz`** (`98.304 MHz`, `2,048` cyc/smp)<br>**`6` cycles/filter @ `96 kHz`** (`147.456 MHz`, `1,536` cyc/smp) | Running **`2–3` parallel pipelined SVF lanes** provides `12–18` cycles/filter @ `96 kHz` (`16–24` @ `48 kHz`) |
| **MAC Folding** | Pipelined `35×48` multiplier (`6` DSP48E1 per lane) executing the `9` band products sequentially | `2–3` lanes = **`12–18` DSP48E1** total with registered pipeline stages for clean `147.456 MHz` timing closure |
| **Storage Hierarchy** | Inferred `RAMB36E1` (`(* ram_style = "block" *)`) for `act`/`sh` coeffs and `s1`/`s2` state | Coeffs: `256 × 8 × 35 × 2 = 143.4 Kb` (**`~4–6` BRAM36**); State: `256 × 2 × 48 = 24.6 Kb` (**`~1–2` BRAM36**); total **`~6–8` BRAM36** |
| **Update Atomicity** | Frame-boundary shadow→active bank swap (per-channel or global `coef_commit`) | Zero zipper noise when recalling SPQ speaker profiles or monitor calibration presets |
| **Latency** | **Deterministic `1` sample** (delay-matched whole-channel and per-band bypass) | Preserves exact inter-channel phase coherence across Atmos speaker arrays |

### 2.3 Per-Channel Integer + Fractional-Sample Alignment Delay
Acoustic speaker alignment in `9.1.6` rooms requires both multi-millisecond integer delay (physical distance compensation) and sub-sample fractional delay (phase/crossover alignment):

1. **Integer Delay Stage (Direct Reuse of `pdc_delay_and_ping.sv`):**
   - Reuses `fpga/rtl/pdc_delay_and_ping.sv` inferred True-Dual-Port BRAM with glitch-free dual-tap linear crossfading (`XFADE_SHIFT = 3`).
   - Sizing: `16` channels × `1024` samples (`21.3 ms` @ `48 kHz` / `10.7 ms` @ `96 kHz`) = **`11–16` BRAM36**, or `2048` samples (`21.3 ms` @ `96 kHz`, `~7.3 m` acoustic path) = **`~22` BRAM36** when packed into a time-multiplexed shared BRAM.
   - Retains user-triggered `Ping Insert` / acoustic impulse latency capture and `l_internal` mixed-ADC group-delay compensation (§4.3).
2. **Fractional-Sample Delay Stage (`spq_frac_delay.sv` — New Gate A1 Contract Required):**
   - Appended in series with the integer delay tap to provide continuous **`0.00–1.00` sample** sub-sample delay (`< 0.1 µs` / `< 0.03 mm` resolution).
   - **Topology Candidates (decide in Gate A1 contract `spq_frac_delay.yaml`):**
     - *Option A — 4-Tap Cubic Lagrange / Farrow FIR (Recommended):* Linear-phase-adjacent flat magnitude up to `~0.4 fs`, exact fractional interpolation via `3` Horner-form multiplies (`2–4` DSP48E1 time-multiplexed across 16 channels), fixed `2`-sample base latency, unconditionally stable with no recursive state transients during delay sweeps.
     - *Option B — 1st-Order Thiran Allpass:* Flat magnitude to Nyquist (`0 dB` ripple), minimal `1`-multiply cost, but non-linear phase near Nyquist and requires careful state-transient damping when swept.
   - Must pass Gate A1 (`fpga/golden/` Tier-2 Python oracle: magnitude/group-delay sweep + `SNR`/`THD+N` bounds) and Gate A2 (`Verilator`/`cocotb` bit-exact + `Icarus` 4-state reset + `SymbiYosys` control formal) before integration.

---

## 3. Studio-Hub Routing Split & Artix-7 Resource Budget (`96 kHz`)

Matching Avid MTRX Studio's architecture, the studio-hub bitstream replaces the full live-console summing/dynamics stack (`mixer_console_engine.sv`) with:
1. **`512×512` 1:N Non-Blocking Digital Patchbay (`patchbay_512x512.sv`):**
   - `512 × 24-bit` input frame BRAM (`1` BRAM36) + double-buffered `512 × 9-bit` route LUT (`2` BRAM36) + optional per-output `Q2.30` trim/mute crossfade (`2` DSP48E1).
   - Completes all `512` outputs sequentially in `512` cycles/frame (`25%` of `48 kHz` budget, `33%` of `96 kHz` budget), `1`-sample deterministic latency.
2. **`256×16` Monitor / Fold-Down / Cue Summing Matrix:**
   - Reuses the frozen `Q2.30` gain / `Q9.38` accumulator contract of `fpga/rtl/tdm_crossbar_router.sv` backed by BRAM gain tables (`4,096 × 32-bit × 3` banks = `393 Kb` ≈ `12` BRAM36 + `1` BRAM36 input frame buffer).
   - Compute: `2` MAC lanes @ `48 kHz` (`4` DSP48E1) or `3` MAC lanes @ `96 kHz` (`6` DSP48E1).
   - Drives multi-channel monitor profiles (up to `9.1.6`), Atmos fold-downs (`7.1.4 → 5.1 → Stereo → Mono`), bass-management LFE summing, Dim/Cut/Solo-in-Place, and artist cue mixes.

### Analytical `96 kHz` (`147.456 MHz`) Utilization Estimate (`PENDING_MEASUREMENT`)

| Subsystem | DSP48E1 | BRAM36 | LUTs (Est.) | Notes |
|---|---:|---:|---:|---|
| `512×512` 1:N Non-Blocking Patchbay | `2` | `4` | `~1,500` | BRAM time-slot interchange + mute/trim ramp |
| `256×16` Monitor / Fold-Down / Cue Summing Matrix | `6` | `13` | `~2,500` | `3` MAC lanes @ `96 kHz` (`Q2.30`/`Q9.38` contract) |
| SPQ Room EQ (`16 ch × 16 SVF = 256` filters) | `12–18` | `8` | `~4,500` | `2–3` pipelined `Q2.33`/`Q5.43` SVF lanes |
| `16`-Ch Alignment (`2048` smp @ `96 kHz`) + Frac Delay | `4` | `22` | `~1,500` | TDM BRAM delay + 4-tap Farrow/Lagrange |
| Dual-GigE 3-Port Switch + `64×64` AES67 RTP/PTP (`8×` 8-ch) | `2` | `20–24` | `~14,000` | Scaled from [docs/12 §7A](12-fpga-chip-and-board-selection.md#a-estimated-xc7a100t-fgg484-resource-budget) |
| `2×` Open LVDS + TDM8 Codecs + USB + `2×` ADAT I/O | `0` | `6` | `~4,500` | `ISERDES`/`OSERDES`, async FIFOs, ADAT NRZI RX/TX |
| Monitor FSM, Metering, SPI/Regbank, PCIe XDMA Shim | `2` | `4` | `~4,500` | Reuses `atomic_ctrl_regbank`, `channel_meter`, `unit_failover_crossfader` |
| **Total Analytical Estimate** | **`28–34`** | **`77–81`** | **`~33,000–35,000`** | **Synthesis numbers `PENDING_MEASUREMENT` (Vivado)** |
| **`XC7A100T-FGG484` Available** | `240` (`14%`) | `135` (`60%`) | `63,400` (`55%`) | Fits with moderate BRAM/LUT margin |
| **`XC7A200T-FBG484` Available** *(Pin-compatible upgrade)* | `740` (`5%`) | `365` (`22%`) | `134,600` (`26%`) | Recommended production silicon for studio-hub variant (matches Nexys Video dev board) |

---

## 4. Studio I/O, Flagship Converter & Clocking Upgrades (1U Studio Carrier Variant)

The studio-hub variant preserves the locked `ECO-001` Artix-7 `FGG484`/`FBG484` digital core (**Banks 14/15** dual RGMII PHYs, **Banks 16/34** `2×` buffered/ESD-protected Open LVDS ports, **Bank 216** PCIe Gen2 ×1 GTP) and spins a **dedicated 1U studio carrier PCB** to replace the live-mixer's front-combo-jack analog perimeter.

### 4.1 Bank 35 (`3.3 V`, `50` I/Os) Pin Budget — Zero Impact on `ECO-001` Banks
Per [docs/12 §5B](12-fpga-chip-and-board-selection.md#bank-35-ch32h417-32x32-usb--codec-pin-budget-50-ios), the live-mixer baseline consumes `~32–36` of `50` I/Os on Bank 35 (`14–18` spare):

| Studio Upgrade Interface | Delta Pins on Bank 35 | RTL / Hardware Interface |
|---|---|---|
| **`2×` ADAT Optical RX/TX** (`16×16` @ `48 kHz` / `8×8` S/MUX2 @ `96 kHz`) | **`+4` pins** | `2×` TOSLINK RX + `2×` TOSLINK TX (`TOTX147`/`TORX147` or `DLT1160`/`DLR1160`) → new `adat_rx_tx.sv` (oversampled NRZI CDR @ `98.304`/`147.456 MHz` + 10-zero sync + S/MUX2) |
| **BNC Word Clock In / Out** | **`+2` pins** | `75 Ω` switchable termination + Schmitt trigger RX buffer / `75 Ω` driver TX |
| **Main 16-Ch DAC Upgrade (`2× ES9038PRO` or `ES9028PRO`)** | **`0` net pins** | Replaces `2× PCM3168A` on the same **`2` TDM8 TX pins**; drop-in with `tdm8_i2s_framer.sv` (`MODE=1`, `32`-bit slots, `24`-bit audio) |
| **Flagship 2- or 4-Ch Tracking ADC (Ch 1–4)** | **`+1` pin** | `ES9842PRO` / `AK5574EN` (4-ch TDM4/8) on main mic/tracking inputs; keeps `TLV320ADC5140` on Ch 5–16 line/inserts |
| **Dedicated Dual Headphone DAC** | **`+1` pin** | Stereo/quad `CS43198` or `ES9038Q2M` (`1` I2S/TDM TX pin) feeding two independent headphone amps |
| **Updated Bank 35 Total** | **`~40–44 / 50` I/Os** | **`6–10` pins still spare**; Banks 14, 15, 16, 34, and 216 untouched |

> **Native Dante vs. AES67 Boundary:** Built-in FPGA AoIP provides `64×64` **AES67** (interoperable with Dante in AES67 mode @ `48 kHz`, plus air-gapped guest bridging per [docs/15](15-aes67-guest-dante-bridge.md)). Adding a proprietary **Audinate Brooklyn 3** mezzanine (`64×64` TDM8 = `18` pins) would exceed Bank 35's spare pins and require repurposing Bank 16 (LVDS Port 2) or dropping `CH32H417` USB TDM8.

### 4.2 Clocking Upgrades (External Sync, `44.1/88.2 kHz` & ESS SABRE PRO)
1. **External Sync (Word Clock BNC & ADAT Optical):**
   - `ptp_vcxo_pi_servo.sv` currently locks the `24.576 MHz` VCXO solely to PTPv2 timestamps.
   - Add a **multi-source digital PFD** front-end (selecting `PTPv2`, `BNC Word Clock`, or `ADAT RX` recovered word clock) driving the VCXO DAC servo (or fallback `CS2100-CP` / `Si5345`), **and/or** include an optional fabric ASRC on ADAT RX inputs so asynchronous optical gear can connect without pulling the PTP house clock.
2. **Optional `44.1 / 88.2 kHz` Clock Family (`PENDING_DECISION`):**
   - Pure `48 / 96 kHz` Atmos/post hubs keep the single `24.576 MHz` VCXO (`params/clocking.yaml`).
   - If studio clients require native `44.1 / 88.2 kHz` sessions, populate either a **dual-VCXO mux (`24.576 MHz` + `22.5792 MHz`)** or a **dual-domain jitter-cleaning PLL (`Si5345`)** on the 1U studio carrier.
3. **ESS `ES9038PRO` / `ES9028PRO` Master Clocking (`MCLK` vs. ASRC):**
   - **Option A — Synchronous Mode (Recommended for Atmos/SPQ Phase Lock):** Disable ESS internal ASRC and feed a clean **`49.152 MHz`** (`2×` PTP VCXO via low-additive-jitter PLL/fanout) so all 16 DAC outputs stay 100% phase-locked with deterministic latency to the FPGA PTP domain.
   - **Option B — Shared-XO ESS ASRC Mode:** Feed both `ES9038PRO` chips from **one shared ultra-low-phase-noise `100 MHz` XO** (`CCHD-957` / `NZ2520SDA`) with matched clock trace lengths and synchronized `RESET`/`BCLK`/`FSYNC` to prevent inter-chip sub-sample drift.

### 4.3 Flagship Analog Path, Mixed-ADC Delay Alignment & 1U PCB Isolation
1. **Path Into the FPGA (Modular Front End + Mixed ADCs):**
   - Front panel exposes `2–4` studio mic/DI preamps (transparent or transformer-coupled, reusing the `+48 V`/relay safety interlocks of [docs/08](08-analog-headroom-and-clock-servo.md)) feeding the flagship 2/4-ch ADC, while rear **DB25 (Tascam pinout)** connectors carry `16×16` balanced line I/O.
   - **Mixed-ADC Phase Alignment:** Because flagship Ch 1–4 ADCs and `TLV320ADC5140` Ch 5–16 ADCs have different decimation-filter group delays (`~5–40` samples apart), populate each converter's fixed latency into `pdc_delay_and_ping.sv` (`l_internal`) so multi-mic tracking across mixed inputs stays sample-aligned automatically.
2. **Path Out of the FPGA (`128–132 dB` DR Monitoring Headroom):**
   - `2× ES9038PRO` (current-output, `~132 dB` DR in 8-ch mode) or `ES9028PRO` (`~129 dB` DR) allow `30–40 dB` of digital monitor attenuation + SPQ room-EQ boost headroom with an inaudible speaker noise floor—eliminating a 16-channel relay-ladder attenuator.
   - Pair each current-output channel with a low-noise differential I/V stage + balanced LPF/line driver (`OPA1612` / `OPA1656`) on **`±15 V`** rails (`+24 dBu` headroom). Budget `~24–32` dual op-amps, `~0.6–0.8 A` quiescent on `±15 V`, and 1U thermal airflow.
3. **1U Carrier PCB Isolation ("The Glue"):**
   - **Unified Solid Ground Plane + Strict Spatial Zoning:** Never cut a ground-plane split beneath `TDM8`/`MCLK` traces (which enlarges return loops and degrades jitter). Partition the 1U PCB into **Zone A (Digital/Noisy: Artix-7, dual RGMII PHYs, `CH32H417`, DC-DC pre-regulators, LVDS/PCIe)** and **Zone B (Quiet Analog: VCXO + clock fanout, ADCs, DACs, I/V, preamps)**.
   - **Dedicated Low-Noise LDO Islands:** Ultra-low-noise LDOs (`LT3045` for `ES9038PRO` `AVCC_L/R` & `VREF`, `TPS7A47`/`TPS7A33` for `±15 V` op-amp rails) locally decoupled at each converter/op-amp cluster.
   - **Clock Placement & Boundary Damping:** Place the `24.576 MHz` VCXO + `CDCLVC1108` fanout **inside Zone B** next to the converters and route `MCLK` *out* to Artix-7 Bank 35 MRCC (never back from FPGA fabric). Place `22–47 Ω` series damping resistors on all Bank 35 `TDM8`/`I2C` lines crossing the Zone A/B boundary.

---

## 5. Open Decisions & Verification Gates (`GAP-22` — `PENDING_MEASUREMENT`)

Before locking an ECO to update `params/*.yaml` or capture the 1U studio carrier schematic:

1. **Open Design Decisions:**
   - **Fractional Delay Topology:** 4-tap Lagrange/Farrow FIR vs. 1st-order Thiran allpass (`spq_frac_delay.yaml`).
   - **Clocking Scope:** `48/96 kHz` single-VCXO Atmos/post hub vs. `44.1/48/88.2/96 kHz` dual-VCXO / `Si5345` studio hub; synchronous `49.152 MHz` vs. shared `100 MHz` XO for `ES9038PRO`.
   - **Silicon Target:** Confirm `XC7A200T-FBG484` default for the studio-hub SKU after Vivado Pareto/timing sign-off on `XC7A100T` vs. `XC7A200T`.
   - **Analog Headphone & Native Dante Options:** `CS43198`/`ES9038Q2M` dedicated dual headphone DAC; AES67-only vs. optional Brooklyn 3 mezzanine trade-off.
2. **Verification Gates (`PENDING_MEASUREMENT`, archive under `reports/`):**
   - **Gate A1/A2 (`spq_svf_engine.sv`):** Bit-exact (`0` tolerance) match against frozen `fpga/golden/svf_tpt/svf_model.py` across `16 ch × 16 bands`, `Icarus` 4-state reset, and `SymbiYosys` formal proof of BRAM double-buffer atomicity and sequencer handshakes.
   - **Gate A1/A2 (`spq_frac_delay.sv`, `patchbay_512x512.sv`, `adat_rx_tx.sv`):** Frozen Python oracles, `Verilator`/`cocotb` Tier-1 scoreboards, and ADAT NRZI / S/MUX2 clock-recovery stress tests.
   - **Vivado Synthesis & Timing Gate:** `WNS >= 0` at `147.456 MHz` (`96 kHz`) on `XC7A100T-FGG484` and `XC7A200T-FBG484` with actual LUT/FF/DSP48E1/BRAM36 reports.
   - **Gate B1/B2 Hardware Proof:** `Nexys Video` digital bit-exact loopback (`Gate B1`), followed by 1U studio carrier bench measurements (`Gate B2`: `ES9038PRO` `DR`/`THD+N` under `-35 dB` digital attenuation, mixed-ADC phase alignment, ADAT/Word Clock lock jitter, and Zone A/B crosstalk).
