# GATE-A1 - `tdm_crossbar_router` (`TDM8 Crossbar + Atomic Route Commit`) - Tier-2 Report (Phase 0, Pilot Module 3)

- **Branch:** `feat/tdm-crossbar-phase0-tier2`
- **Contract:** `fpga/golden/contracts/tdm_crossbar_router.yaml`
  (`frozen_gate_a1_passed`; `Q1.23` data, `Q2.30` crosspoint gain, `Q9.38` 48-bit accumulator, latency `1` sample)
- **Golden model & suite:** `fpga/golden/tdm_crossbar/crossbar_model.py`, `fpga/golden/tdm_crossbar/test_tier2_crossbar.py`
- **Environment:** Python `3.14.4` (`numpy 2.5.5`, `pyyaml 6.0.5`)
- **Command:** `python3 -m unittest fpga/golden/tdm_crossbar/test_tier2_crossbar.py -v`
  (`22` tests in `87.057s`: **`OK` - `22/22` PASS**)
- **Hold-out seed (docs/11 Sec.3, drawn at gate time):** `708977433`
  (set `CROSSBAR_SEED=708977433` to reproduce)
- **RTL status:** NONE written (`fpga/rtl/` untouched). Phase 0 Tier-2 software gate only (AGENTS.md Sec.2, docs/13 Sec.1).

## 1. Measured Summary (`22/22` PASS)

Gate thresholds (`tdm_crossbar_router.yaml`): `arith <= -140 dBFS`, `total <= -140 dBFS`,
`mean <= 0.1 LSB`, `mask <= 0.02 dB`, `spur < -125 dBFS`, `zipper < -90 dBc`,
`unity/sum = bit-exact`, `atomic commit`, `latency = 1`, `sat = 0`, `idle < 1 LSB`, `DC toggles = 0`.

| `fs` | `geom` | `arith` dBFS | `total` dBFS | `mean` LSB | `mask` dB | `spur` dBFS | `zipper` dBc | `unity` | `sum` | `atomic` | `endpoint` | `untouched` | `steps` | `sat` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `48000` | `32x32` | `-146.3` | `-146.3` | `0.0002` | `0.016513` | `-170.6` | `-144.3` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |
| `48000` | `116x116` | `-146.1` | `-146.1` | `0.0036` | `-` | `-165.8` | `-` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |
| `96000` | `32x32` | `-146.2` | `-146.2` | `0.0118` | `-` | `-170.7` | `-148.9` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |
| `96000` | `116x116` | `-146.1` | `-146.1` | `0.0099` | `-` | `-166.3` | `-` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |

- **Geometry:** `32x32` = pilot (fpga/README Pilot 3, `params mix_strips/mix_buses = 32`);
  `116x116` = production dimensioning corner (docs/12 Sec.7, `GAP-02` `PENDING_DECISION`).
- **Bottom-up prediction vs. measurement:** output rounding `-146.26 dBFS` (single `q = 2^-23` site,
  noise gain 1) + `K = 116` product sites `-215.9 dBFS` + gain-quant deterministic `-186.6 dBFS` ->
  predicted `-146.2 dBFS`; measured `-146.1` to `-146.3 dBFS` (agrees within `0.1 dB`), passing the
  `-140 dBFS` gate with `> 6 dB` margin.

## 2. Mutation Tests (`7/7` Caught)

| mutant | metric | clean | mutant | gate | caught |
|---|---|---|---|---|---|
| `off_by_one_slot` | unity bit-exact | `1.0000` | `0.0000` | `1` | `YES` |
| `truncate` | residual mean (LSB) | `0.0019` | `0.5023` | `0.1` | `YES` |
| `narrow_acc` | arith residual (dBFS) | `-146.2762` | `-137.0383` | `-140` | `YES` |
| `non_atomic_commit` | commit atomic | `1.0000` | `0.0000` | `1` | `YES` |
| `no_crossfade` | commit gain step (Q2.30 LSB) | `11184811.0000` | `1073741824.0000` | `1.11848e+07` | `YES` |
| `missing_sat` | overdrive sat events | `511.0000` | `0.0000` | `1` | `YES` |
| `wrong_q` | unity bit-exact | `1.0000` | `0.0000` | `1` | `YES` |

## 3. Structural & Geometry Checks (0 tolerance)

- TDM8 = `8` slots x `32`-bit, `24`-bit left-justified (`[31:8]`, TX low `8` bits `0`); `256` BCLK/frame;
  BCLK `12.288 MHz @ 48k` / `24.576 MHz @ 96k`: `PASS`
- Slot bijection (ADC `2x TDM8 = 16`, CH32 link `4x TDM8 = 32`); pack/unpack bit-exact round-trip: `PASS`
- Fabric `2048` cycles/sample `@ 48k` / `1536 @ 96k`; production `116x12 + 144 = 1536`, `116x17 + 76 = 2048`: `PASS`
- Accumulator L1 bound `232 < 512` FS units (`Q9.38`, exact & order-independent): `PASS`
- Unity passthrough + all-unity bus sum == exact integer sum (both rates, both geometries): `PASS`
- Atomic mid-block + block-aligned commit (all dsts switch at frame `c+1`); ramp endpoint exact,
  monotonic, step `<= ceil(|dg|/R)`; untouched routes bit-exact: `PASS`
- Clickless worst-case `+FS -> -FS` DC swap bounded steps; live-sweep zipper `< -90 dBc`;
  watchdog `4`-sample ramp `@ 96k`: `PASS`
- `channel -> bus -> main -> matrix` chain bit-exact, latency `1`/hop; insert send/return with
  external latency; feedback-loop guard rejects Send -> own Return: `PASS`
- Cross-rate: static-table wiring rate-agnostic; crossfade constant `2.0 ms` (`96/192` samples): `PASS`

## 4. Disposition

- **Gate A1:** **PASS (`22/22` tests, `7/7` mutants caught at both `48 kHz` and `96 kHz`, `32x32` and `116x116`).**
- `fpga/golden/contracts/tdm_crossbar_router.yaml` is now frozen (`frozen_gate_a1_passed`), completing
  the `tdm_crossbar_router` Gate A1 leg of Milestone `M3A` (`spec/sections/e-verification-and-standards.md`),
  alongside `biquad_cascade` and `compressor`.
- Phase 1 RTL (`tdm_crossbar_router` @ `48 kHz`) is unlocked -> Gate A2 (Verilator/cocotb Tier-1
  bit-exact `0` tolerance + Icarus 4-state reset + SymbiYosys slot-allocation/double-buffer
  atomicity formal) -> Gate B1. Synthesis/timing/resource numbers remain `PENDING` until RTL exists.
- **Deferred (not Tier-2 scope):** multi-hour soak and on-hardware sample-index latency timestamps
  belong to Gate B1 / HIL (docs/09 M3A); the `20`-sample PCIe dry-align delay and `8`-sample DMA block
  are insert-WRAPPER parameters (`GAP-11`), not crossbar-core latency (core stays `1` sample).

## 5. Reproduce

```bash
python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"
python3 -m unittest fpga/golden/tdm_crossbar/test_tier2_crossbar.py -v   # full gate (both rates, both geometries)
TIER2_FAST=1 python3 -m unittest fpga/golden/tdm_crossbar/test_tier2_crossbar.py   # fast smoke (every gate kept)
CROSSBAR_SEED=708977433 python3 -m unittest fpga/golden/tdm_crossbar/test_tier2_crossbar.py   # reproduce hold-out
python3 tools/check_params.py   # must print PARAMS OK (params/*.yaml unchanged by this package)
```
