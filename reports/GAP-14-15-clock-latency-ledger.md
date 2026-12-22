# GAP-14/15/16 — Clock & Latency Ledger (+ GAP-18 `spec.lock` Workflow)

- **Status:** `PROPOSED` (decision-ready; no `params/*.yaml`, `fpga/golden/`, or `tools/export_json.py` changes)
- **Date:** 2026-12-22
- **Related:** GAP-14, GAP-15, GAP-16, GAP-18 (interacts GAP-07, GAP-10, GAP-11, GAP-17)
- **Sources:** `params/{system,clocking,fpga_and_latency}.yaml`; frozen contracts
  `fpga/golden/contracts/{halfband_fir,pcie_insert_wrapper,tdm_crossbar_router}.yaml`;
  `docs/03`, `docs/11`, `docs/14`; `eco/ECO-003-cross-project-coexistence.md` (PR #38).
- **Tooling:** `tools/gen_spec_lock.py`, `tools/sim_latency_and_clock_budget.py` (this PR; read-only).

> Repo-state note: at authoring time PR #38 (ECO-003) was still open, stacked on #37; the ECO text
> was read from branch `eco/003-cross-project-coexistence`. Both tools run on current `main`
> regardless of #38's merge state. All unmeasured values below remain `PENDING_MEASUREMENT`.

## 1. Single-Master Clock Tree (GAP-14, extends GAP-07)

```mermaid
flowchart LR
    subgraph GM["Single PTP grandmaster - GAP-14 decision"]
        OPTA["Option A: WMAS Base as PTP GM"]
        OPTB["Option B: Dante / venue PTP master"]
    end
    OPTA -->|"PTPv2 media clock"| VCXO
    OPTB -->|"PTPv2 media clock"| VCXO
    VCXO["24.576 MHz VCXO + 16-bit DAC servo<br/>pull +/-50 ppm (clocking.yaml LOCKED)"]
    VCXO --> FAB["Artix-7 96 kHz DSP / PCIe<br/>147.456 MHz = 1536 x 96 kHz"]
    VCXO --> TDM["48 kHz TDM / AES67<br/>BCLK 12.288 MHz / FSYNC 48 kHz"]
    FAB -->|"8-sample DMA blocks<br/>paced playout L=20"| HOST["M4 Mac mini VST3 host<br/>DMA-paced, no local audio clock"]
    FAB --> HB["47-tap Kaiser half-band SRC<br/>23 samples = 239.58 us @ 96 kHz (GAP-10)"]
    HB -->|"48->96 up"| WMAS["WMAS baseband FPGA<br/>48 kHz audio domain"]
    WMAS -->|"96->48 down"| HB
    VCXO -->|"2 kHz / 500 us SUPERFRAME_SYNC + 1 PPS"| JC["WMAS jitter cleaner<br/>Si5345 / LMK04828 (GAP-07)"]
    JC -->|"40.000 MHz = 24.576 MHz x 625/384"| RF["AD9361 CLKIN<br/>20000 cycles per superframe"]
```

Quantitative reconciliation (derived, not measured):

- **Exact rational ratio:** `40.000 MHz / 24.576 MHz = 625/384 = 2500/1536`. ECO-003 Option B's
  "`2500/3` fractional-N" notation should be corrected to `2500/1536` (flag for ECO-003 edit).
- Both clocks integer-divide the `2 kHz` / `500 µs` superframe: `12288` and `20000` cycles
  (`check_params.py` asserts both). Phase realigns every `625` superframes = `312.5 ms`.
- **Free-run drift:** `±20 ppm` → `0.96 samples/s @ 48 kHz`, `1.92 @ 96 kHz` (confirms ECO-003).
  Worst-case differential (both ends at opposite corners) = `40 ppm` → `1.92 / 3.84 samples/s`
  (docs/11's 0.96–1.92 range). Elastic-buffer slip intervals: `0.05 ms → 2.5 s`, `0.26 ms → 13 s`,
  `1.0 ms → 50 s` (rate-independent; halved for the differential case).
- **Servo authority:** VCXO pull `±50 ppm` (params) = `2.5×` the `±20 ppm` scenario; `16-bit` DAC →
  `0.001526 ppm/LSB` (`7.3e-5 samples/s @ 48 kHz`). Slips only matter in free-run / CS2100 fallback.
- **No free-running ASRC:** docs/11 quantifies it at `~0.50 ms` added latency, breaking the
  `3.00 ms` IEM ceiling. The `47`-tap HB SRC (`23 samples = 239.58 µs @ 96 kHz`, `11.5` output
  samples @ 48 kHz) is synchronous and locked under GAP-10.
- The Mac host has **no independent audio clock**: it is paced by the FPGA's DMA block cadence.

Grandmaster decision (pick one; joint sign-off with WMAS):

- [ ] **Option A** — WMAS Base as PTP GM; mixer VCXO servo disciplines to it.
- [ ] **Option B** — Dante/venue PTP master; mixer exports `2 kHz`/`1 PPS` sync into the WMAS
      jitter cleaner to synthesize `40.000 MHz` (GAP-07 hardware decision).

## 2. `8` vs `32` vs `64`-Sample PCIe DMA Reconciliation (GAP-14 / GAP-11)

Frozen geometry (`pcie_insert_wrapper.yaml`, Gate A1 passed): block `B=8`, wet/dry latency
`L=20`, host return window `W = L − B = 12` samples (`125 µs @ 96 kHz`), watchdog `R=4 ≤ B`.
Block `b` completes at sample `8b+8` and plays out at `8b+20`; on-time iff arrival `< 8b+20`.

| B (samples) | period @ 96 kHz | I/O floor (2B) | 60% render budget | W = L−B @ L=20 | L_min keep W=12 | L_min render-scaled* | ΔL_min vs 20 |
|---|---|---|---|---|---|---|---|
| **8 (current)** | 83.33 µs | 166.67 µs | 50.00 µs | **12 (125 µs) OK** | **20** | 20 | 0 |
| **32 (notice)** | 333.33 µs | 666.67 µs | 200.00 µs | **−12 INFEASIBLE** | **44** | 58 | +24 (+250 µs) |
| **64 (fallback)** | 666.67 µs | 1333.33 µs | 400.00 µs | **−44 INFEASIBLE** | **76** | 109 | +56 (+583.33 µs) |

\* `L_min render = B + ceil(0.6·B + transport_samples)` with docs/14's **unverified** worst-case
transport `65 µs` (TB bridge 25–40 + wakeup 10–25). For `B=8` this closes exactly at `L=20`
(`0.6·8 + 6.24 → 12`), i.e. the current params are self-consistent with the frozen contract.

Invariants that do **not** change with B: payload `32 ch × 96 kHz × 4 B = 12.288 MB/s/dir =
2.46%` of Gen2 x1 (TLP overhead `PENDING_MEASUREMENT`); watchdog `R=4 ≤ B` for 8/32/64.
What does change: blocks/s `12000 → 3000 → 1500`; TX block `1024 → 4096 → 8192 B`; host ring
(16 slots) `16 → 64 → 128 KiB` per ring; Mach RT period `83.33 → 333.33 → 666.67 µs`
(docs/14 constraint ≈ 96% of period scales accordingly). `64` vs `32` adds `2·32 = 64` samples
= **`666.67 µs` ≈ ECO-003's "+0.67 ms"**; `32` vs `8` adds `500 µs` of I/O floor.

Decision (mutually exclusive; any change to B/L requires re-freezing the CODEOWNERS-protected
`pcie_insert_wrapper.yaml` with a full Gate A1 re-run, plus `params/fpga_and_latency.yaml` and
docs/14 in the same PR):

- [ ] **Keep `B=8 / L=20 / W=12 / R=4`** (recommended interim default until the heaviest-preset
      host benchmark lands; lowest latency, frozen contract already green).
- [ ] **Adopt notice `B=32`**: set `L ≥ 44` (keep W=12) or `L ≥ 58` if render may use the full
      60% budget with worst-case transport; re-run Gate A1; update docs/14 §2.1/§4.3.
- [ ] **`B=64` fallback only** if the heaviest preset misses 60% @ 32 samples: accept +0.67 ms
      on guitar/drum paths; `L ≥ 76` (keep W) or `≥ 109` (render-scaled).

## 3. End-to-End Latency Ledger (GAP-15 / GAP-16)

Known/locked (exact sample-index math from frozen contracts; reproduce with
`python3 tools/sim_latency_and_clock_budget.py`):

| Stage | Value | Status |
|---|---|---|
| TDM crossbar core | 1 sample/hop (10.42 µs @ 96k, 20.83 µs @ 48k) | LOCKED contract |
| 47-tap HB SRC (each direction) | 23 samples = 239.58 µs @ 96k (479.17 µs round-trip) | LOCKED (GAP-10) |
| PCIe insert wrapper wet latency | 20 samples = 208.33 µs @ 96k | LOCKED contract |
| **Subtotal 2×SRC + wrapper (guitar→IEM)** | **66 samples = 687.50 µs @ 96 kHz** | derived |
| AES67 ptime | 1.0 ms @ 48k / 0.5 ms @ 96k (48 samples both) | config (block PM) |
| Analog→analog / AES67 wire / Dante e2e budgets | [0.35,0.65] / [1.27,1.52] / [3.3,3.5] ms | YAML budgets, PM |

Dante e2e budget (3.3–3.5 ms) exceeds the 3.00 ms IEM ceiling (docs/11) → **IEM monitoring must
use the synchronous WMAS LVDS path**, not AES67/Dante hops.

Open `PENDING_MEASUREMENT` items — **no value below is measured; owners/methods are placeholders**:

| # | Item | Unverified claim (source) | Owner | Method | Gap |
|---|---|---|---|---|---|
| 1 | Neural DSP PDC + native 96 kHz | 0.65–0.95 ms (docs/14 §5) | TBD (host SW) | plugin PDC report + impulse @ 96k; confirm no hidden internal SRC | GAP-15 |
| 2 | Worst-case render @ 32 (and @ 8) samples | < 60% of 333 µs target (ECO-003) | TBD (host SW) | heaviest preset, Mach RT thread, multi-hour worst-case capture | GAP-15 |
| 3 | COM-MTHC6 roundtrip | no repo value | TBD | fabric-timestamped impulse Insert Send→Return over the TB4 loop | GAP-15 |
| 4 | TB bridge + wakeup transport | 25–40 + 10–25 µs (docs/14 §2.1) | TBD (FPGA/host) | PCIe TLP capture + GPIO toggle timestamps | GAP-15 |
| 5 | Artix-7 mix-engine + serial EQ/comp | < 0.1 ms (notice); 0.02–0.05 ms @ 48k (docs/03) | TBD (FPGA) | Gate B1 fabric sample-index timestamps post-synth | GAP-15 |
| 6 | Drum hit-detection (slope vs peak-scan) | up to 1.2 ms method lever | TBD (DSP) | benchmark both detectors on recorded hit sets | GAP-15 |
| 7 | WMAS TX pack ADC + encode | 0.25–0.50 ms (docs/14 §5) | WMAS team | WMAS publishes measured stage breakdown (Notice §3.D) | GAP-15 |
| 8 | WMAS RF uplink (TDD wait + air) | 1.00–1.50 ms (docs/14 §5) | WMAS team | radio timestamp capture | GAP-15 |
| 9 | WMAS RF downlink + IEM DAC | 1.25–2.00 ms (docs/14 §5) | WMAS team | radio + DAC loopback impulse | GAP-15 |
| 10 | LVDS one-way latency | ~15 µs estimate (docs/11 / ECO-003) | TBD (FPGA) | fabric ping over LVDS TDM | GAP-14 |
| 11 | FOH converter latency (ADC→DAC) | unknown | TBD (analog) | analog loopback impulse, per converter chain | GAP-16 |
| 12 | FOH↔IEM path delta for alignment | unknown | TBD (system) | dual-path impulse capture at FOH + IEM jack | GAP-16 |
| 13 | PTP offset/drift targets | 1.0 µs / 1.0 ppm (params `ptp_targets`, PM) | TBD (network) | servo stats over venue network, long soak | GAP-14 |

**Glass-to-glass total stays `PENDING_MEASUREMENT`** (docs/14's 4.15–5.85 ms is an unverified
estimate). Sign-off is held until items 1–9 land in `reports/` with bench data.

## 4. FOH Delay-Alignment Sizing (GAP-16)

`D_align = max(0, L_IEM_path − L_FOH_path) + margin` — both latencies are `PENDING_MEASUREMENT`,
so the table is a **sizing envelope**, not a latency claim. Per channel:
`samples = ceil(D_ms · fs / 1000)`; `bytes = samples × 4 B` (Q1.23 in 32-bit words);
`BRAM36 = ceil(total_bytes / 4608)`; `n_ch = 8` matrix outputs (`params/system.yaml`).

| D (ms) | smp/ch @48k | smp/ch @96k | KiB tot @48k (8 ch) | BRAM36 @48k | KiB tot @96k (8 ch) | BRAM36 @96k |
|---|---|---|---|---|---|---|
| 1 | 48 | 96 | 1.50 | 1 | 3.00 | 1 |
| 5 | 240 | 480 | 7.50 | 2 | 15.00 | 4 |
| 10 | 480 | 960 | 15.00 | 4 | 30.00 | 7 |
| 15 | 720 | 1440 | 22.50 | 5 | 45.00 | **10** |

- Worst case `15 ms @ 96 kHz × 8 ch = 10 BRAM36 = 7.4%` of XC7A100T's 135 BRAM36 (params).
- **Cap alert:** docs/11's existing alignment line is `1024 samples/ch` (32 ch × 1024 × 4 B =
  128 KiB) → `21.33 ms @ 48 kHz` but only **`10.67 ms @ 96 kHz`**. A 15 ms @ 96 kHz requirement
  needs `1440 samples/ch` — extend the line or run FOH alignment in the 48 kHz domain.
- **GAP-17 boundary:** control-surface latency is excluded from this ledger; FOH alignment delay
  must not leak into IEM buses (docs/11 opt-in PDC cap ≤ 2–5 ms for IEM).

## 5. GAP-18 `spec.lock` Workflow

```bash
python3 tools/gen_spec_lock.py --self-test
python3 tools/gen_spec_lock.py --write build/export/spec.lock
python3 tools/gen_spec_lock.py --verify build/export/spec.lock
python3 tools/sim_latency_and_clock_budget.py --self-test
python3 tools/sim_latency_and_clock_budget.py
python3 tools/check_params.py
```

- Lockfile pins SHA-256 of every `params/*.yaml` + `fpga/golden/contracts/*.yaml` (9 files today),
  status counts (today: LOCKED=11, PENDING_DECISION=3, PENDING_MEASUREMENT=6, VALIDATED=0),
  23 shared constants, and a `bundle_sha256` over the canonical payload. Measurement-pending
  budgets export `value: null` + `status: PENDING_MEASUREMENT` with the YAML `budget` preserved.
- `--verify` exits 1 with an exact diff list on any file hash, shared-constant, status-count, or
  lockfile-tamper drift. Artifacts live in `build/export/` only (never committed; never in `params/`).
- Suggested CI step (maintainer to add to `.github/workflows/ci.yml` after `export_json.py`):
  `python3 tools/gen_spec_lock.py --self-test && python3 tools/gen_spec_lock.py --write build/export/spec.lock && python3 tools/gen_spec_lock.py --verify build/export/spec.lock`.
- Cross-project rule: `mixer-control`, `Quad-Link`, and `WMAS` pin the `bundle_sha256` they
  consume; any params/contract change requires a regeneration PR that bumps all four pins
  together — silent drift becomes a CI failure, not a show-day surprise.

## 6. Verification Status

- Executed in an analysis sandbox (Python 3.10, pyyaml 6.0.2) against verbatim-reconstructed
  `params/*.yaml` from `main` + contract fixtures containing the exact keys read:
  `GEN_SPEC_LOCK: PASS`, `SPEC_LOCK: VERIFY OK` (9 files), tamper verify exits 1 with exact diffs,
  `LATENCY_CLOCK_BUDGET: PASS`, `PARAMS OK` (counts match). Determinism: byte-identical re-writes.
- `PENDING_VERIFICATION`: maintainer re-run on the real clone (full contract files, real
  `git rev-parse HEAD` path), CI on Python 3.12, Mermaid rendering on GitHub.
- All latency items in §3 remain `PENDING_MEASUREMENT`; nothing here is a bench measurement.
