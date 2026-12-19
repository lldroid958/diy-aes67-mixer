# ECO-003: Cross-Project Requirements & Coexistence Review (`System-Wide Notice`)

- **Status:** `PROPOSED`
- **Date:** 2026-12-19
- **Related Gaps:** `GAP-14`, `GAP-15`, `GAP-16`, `GAP-17`, `GAP-18` (also interacts with `GAP-07`, `GAP-11`, `GAP-13`)
- **Origin:** System-Wide Engineering Notice (Quad-Link Hybrid RF Video · `mixer-control` · `diy-aes67-mixer` · WMAS `v6.3-REV1`)
- **Affected Files:** `eco/BACKLOG.md`, `eco/ECO-003-cross-project-coexistence.md`. **No changes to `params/*.yaml`, `fpga/golden/`, `fpga/rtl/`, or `fpga/sim/` pending measurements and cross-project sign-off.**

## 1. Context & Problem Statement
The System-Wide Engineering Notice (regulatory baseline: Singapore IMDA TS SRD Issue 1 Rev 3) flags shared RF, clock-domain, latency-budget, and control-plane constraints across the four co-located subsystems. This ECO logs the `diy-aes67-mixer` scope items, conflicts with current repository documents, and unverified assumptions into [BACKLOG.md](BACKLOG.md).

**Scope Boundary:** Sub-1 GHz (917–925 MHz) and 2.4 GHz (2400–2483.5 MHz) RF spectrum coexistence (Notice §§2.1, 2.2, 3.A, 3.B, 3.D) are outside `diy-aes67-mixer`'s hardware scope and are owned by Quad-Link, `mixer-control`, and WMAS.

## 2. Gaps, Conflicts & Unverified Assumptions Logged

### 2.1 Clock Domain Alignment & DMA Period Conflict (`GAP-14`, extends `GAP-07`)
- **Single-Master Lock (No Free-Running ASRC):** Confirm how the `96 kHz` Artix-7, Thunderbolt PCIe link, and Mac VST3 host lock to the WMAS single-master clock domain (Option A: WMAS Base as PTP GM; Option B: Dante/venue PTP Master → `2500/3` fractional-N PLL + jitter cleaner → `40.000 MHz`). Independent `±20 ppm` clocks drift at `0.96 samples/s` (`48 kHz`), slipping the `0.05–0.26 ms` elastic buffer every `2.5–13 s` (consistent with [docs/11](../docs/11-fpga-dsp-architecture.md#L83-L86) and [docs/08](../docs/08-analog-headroom-and-clock-servo.md#L71-L72)).
- **Documented Period Discrepancy (`8`-sample vs. `32`-sample):** The notice specifies a **`32`-sample period (`~333 µs` deadline @ `96 kHz`)** for the Artix-7 / TB4 PCIe / Mac host loop, whereas [params/fpga_and_latency.yaml](../params/fpga_and_latency.yaml#L71-L83) (`dma_block_samples: 8`) and [docs/14](../docs/14-m4-mac-thunderbolt-pcie-vst3-host.md#L54-L61) currently assume an **`8`-sample DMA block (`83.33 µs` period)**. Reconcile before freezing `GAP-11` / XDMA RTL and dry-alignment delay (`20` samples @ `96 kHz`).
- **LVDS / Half-Band SRC Alignment:** Confirm the `47`-tap Kaiser half-band SRC (`23` samples = `239.6 µs` 1-way @ `96 kHz`, locked under `GAP-10`) + LVDS (`~15 µs`) matches the Master Clock Tree Diagram owned jointly with WMAS.
- **Coordination Artifact:** Produce the **Master Clock Tree Diagram** (`diy-aes67-mixer` + WMAS) reconciling `96 kHz` Artix-7/Mac ↔ `48 kHz` SRC ↔ WMAS PTP / `40.000 MHz`.

### 2.2 Unmeasured Open Latency Items (`GAP-15`)
Per `AGENTS.md` Rule 1, all unmeasured values remain `PENDING_MEASUREMENT`:
1. **Neural DSP PDC & Native `96 kHz`:** Measure Neural DSP reported plugin delay compensation (PDC) at `96 kHz` and confirm native `96 kHz` processing (no hidden internal SRC). Current [docs/14](../docs/14-m4-mac-thunderbolt-pcie-vst3-host.md#L119) figure (`0.65–0.95 ms`) is unverified.
2. **Worst-Case Render Time (`32`-Sample Period):** Benchmark the heaviest preset at a `32`-sample period (`96 kHz`, target `< ~60%` of `333 µs` deadline). Fallback to `64` samples adds **`+0.67 ms`** to guitar and drum paths.
3. **Artix-7 Mix-Engine & Serial EQ/Comp Latency:** Measure actual Artix-7 mix-engine latency (`< 0.1 ms` assumed in notice; [docs/03](../docs/03-signal-and-latency.md#L49) estimates `0.02–0.05 ms` @ `48 kHz`) and serial EQ/compressor latency (`0.10–0.25 ms` assumed).
4. **Drum Hit-Detection Method:** Select and measure slope-based vs. peak-scan detection (up to `1.2 ms` latency lever).
5. **Cross-Project WMAS Upstream Dependency (Notice §3.D):** [docs/14 §5](../docs/14-m4-mac-thunderbolt-pcie-vst3-host.md#L113-L121) currently lists unverified TX pack ADC (`0.25–0.50 ms`) and WMAS RF uplink (`1.00–1.50 ms`) values. Hold end-to-end budget sign-off until WMAS publishes measured TX pack ADC+encode latency, exact uplink radio / TDD-wait latency, and stages 1–6 breakdown.

### 2.3 FOH Latency Alignment (`GAP-16`)
- Document FOH converter latency and size the Artix-7 delay-alignment buffer if FOH outputs must time-align with WMAS IEM paths.

### 2.4 Atomic Apply Contract & Control-Plane Separation (`GAP-17`)
- **Shadow Registers & Frame-Boundary Atomic Apply:** Confirm all `mixer-control` parameter writes land on shadow registers with frame-boundary atomic apply so late control arrivals never glitch audio. Extend the double-buffered atomic commit rule currently stated for `biquad_cascade` in [docs/13](../docs/13-fpga-dsp-rtl-acceptance-standards.md#L83-L84) to all writable FPGA DSP blocks and host VST3 parameter updates.
- **Control-Plane Separation (Notice §2.4):** Keep the `mixer-control` human/scene plane (`SCENE_RECALL`, `scene_epoch`, `PARAM_DELTA`, P0–P3 framing, `~16.63 kbps` steady-state) strictly separate from the WMAS RF/audio control plane (`2.4 GHz` mesh + in-band Sub-GHz DL control SCs).
- **Latency Budget Boundary (Notice §2.3):** Control-surface latency is excluded from the audio latency budget and must not be added to `latency_budget_ms`.

### 2.5 Pinned Cross-Project `spec.lock` (`GAP-18`)
- Align `params/*.yaml` / `tools/export_json.py` with a single pinned `spec.lock` export consumed across Quad-Link, `mixer-control`, `diy-aes67-mixer`, and WMAS so shared numeric budgets and limits cannot drift silently.

## 3. Verification & Parameter Impact
- [x] Gaps logged in `eco/BACKLOG.md` (`GAP-14` – `GAP-18`) without modifying frozen `fpga/golden/` or unverified `params/*.yaml`
- [x] `python3 tools/check_params.py` passes (no parameter regression)
- [ ] Reconcile `8`-sample vs. `32`-sample PCIe DMA period and update `params/fpga_and_latency.yaml` + `docs/14` once decided
- [ ] Record bench measurements for `GAP-15` in `reports/` before marking any latency spec `VALIDATED`
- [ ] Complete joint Master Clock Tree Diagram (`diy-aes67-mixer` + WMAS) and pinned `spec.lock` workflow (`GAP-18`)
