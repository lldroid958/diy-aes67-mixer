# GATE-A1 - `pcie_insert_wrapper` (`PCIe Gen2 x1 32x32 @ 96 kHz VST3 Insert Wrapper`) - Tier-2 Report (Phase 0, GAP-11)

- **Branch:** `feat/pcie-insert-phase0-tier2`
- **Contract:** `fpga/golden/contracts/pcie_insert_wrapper.yaml`
  (`frozen_gate_a1_passed`; `Q1.23` data packed in `32`-bit DMA words, `Q2.30` complementary fade,
  `Q9.38` 48-bit accumulator, exact `20`-sample wet latency, `8`-sample DMA blocks,
  `12`-sample return deadline, `4`-sample watchdog crossfade)
- **Golden model & suite:** `fpga/golden/pcie_insert/pcie_insert_model.py`, `fpga/golden/pcie_insert/test_tier2_pcie_insert.py`
- **Environment:** `Python 3.14.4` (`numpy 2.5.5`, `pyyaml 6.0.5`)
- **Command:** `python3 -m unittest fpga/golden/pcie_insert/test_tier2_pcie_insert.py -v`
  (`23` tests in `16.655s`: **`OK`**)
- **Hold-out seed (docs/11 Sec.3, drawn at gate time):** `3459311926`
  (set `PCIE_INSERT_SEED=3459311926` to reproduce)
- **RTL status:** NONE written (`fpga/rtl/` untouched). Phase 0 Tier-2 software gate only (AGENTS.md Sec.2, docs/13 Sec.1).
- **Params:** `params/*.yaml` UNCHANGED by this package (`pcie_gtp_stream` already carries
  `32x32 @ 96 kHz`, `dma_block_samples: 8`, `dry_align_delay_samples: 20`, `watchdog_crossfade_samples: 4`).

## 1. Measured Summary (`PASS`)

Gate thresholds (`pcie_insert_wrapper.yaml`): `arith <= -140 dBFS`, `total <= -140 dBFS`,
`mean in [-0.1, +0.3] LSB`, `spur < -125 dBFS`, `zipper < -90 dBc`,
`unity/dry-align/framing = bit-exact`, `deadline/watchdog exact`, `latency = 20`,
`step <= 4194306 LSB`, `discontinuities = 0`, `sat = 0`, `idle < 1 LSB`, `DC toggles = 0`.
Residual/spur/zipper/mean are measured on MIXER-ACTIVE samples (`0 < a_q < 2^30`); steady state
(WET/DRY) is an exact wire with zero added arithmetic.

| `fs` | `arith` dBFS | `total` dBFS | `mean` LSB | `spur` dBFS | `zipper` dBc | `step` LSB | `unity` | `dry` | `frame` | `deadline` | `watchdog` | `endpoint` | `sat` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `48000` | `-145.3` | `-145.3` | `0.1676` | `-162.9` | `-153.7` | `4194304` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |
| `96000` | `-145.3` | `-145.3` | `0.1664` | `-162.6` | `-152.6` | `4194304` | `yes` | `yes` | `yes` | `yes` | `yes` | `yes` | `0` |

- **Bottom-up prediction vs. measurement:** output rounding (single `q = 2^-23` site, noise gain 1)
  uniform `-146.26 dBFS`; coarse `a = k/4` fade shifts give worst per-position `-144.5 dBFS`
  (`a = 1/2`), absolute single-site bound `-141.5 dBFS`; `2` product sites `-233.5 dBFS`;
  default `R = 4` ramp exact (zero fade-word quant). Predicted worst `~ -144.5 dBFS`;
  measured `-145.3 dBFS` (agrees with prediction), passing the `-140 dBFS` gate.
- **Mean bias:** clean ties+inf `+1/6 LSB` avg (`+0.25` at `a = 1/2`), gate `[-0.1, +0.3]`;
  measured `+0.1676` / `+0.1664 LSB` (matches `+1/6 = +0.1667 LSB` analytical derivation).

## 2. Mutation Tests (`7/7 CAUGHT`)

| mutant | metric | clean | mutant | gate | caught |
|---|---|---|---|---|---|
| `off_by_one_channel` | unity bit-exact | `1.0000` | `0.0000` | `1` | `YES` |
| `truncate` | residual mean (LSB) | `0.1645` | `-0.3316` | `-0.1` | `YES` |
| `dry_align_off_by_one` | dry-align bit-exact | `1.0000` | `0.0000` | `1` | `YES` |
| `no_crossfade` | crossfade step (LSB) | `4194304.0000` | `16777214.0000` | `4.19431e+06` | `YES` |
| `missing_sat` | overdrive sat events | `1401.0000` | `0.0000` | `1` | `YES` |
| `wrong_q` | crossfade endpoint exact | `1.0000` | `0.0000` | `1` | `YES` |
| `deadline_off_by_one_block` | watchdog miss events | `1.0000` | `0.0000` | `1` | `YES` |

## 3. Structural & Geometry Checks (0 tolerance)

- DMA word = `32`-bit, `24`-bit left-justified `[31:8]`, TX low `8` bits `0`; pack/unpack bit-exact: `PASS`
- `32x32` @ `96 kHz` = `12.288 MB/s`/dir = `2.46%` of a Gen2 x1 lane (`< 3%`, docs/14): `PASS`
- `8`-sample DMA blocks; TX block `b == x_q[8b:8b+8]`; playout boundary `8b+20` exact: `PASS`
- Exact `20`-sample wet latency; first `20` output samples zero; impulse latency `= 20`: `PASS`
- `20`-sample dry-align: DRY steady `== x_q[n-20]`; unity recovery fade bit-exact; `0`-sample comb: `PASS`
- Deadline window `L-B = 12` samples (`125 us @ 96k` / `250 us @ 48k`); `T=11` on-time / `T=12` miss;
  on-time jitter `[4,11]` absorbed (bit-exact wire); late blocks discarded: `PASS`
- Watchdog `4`-sample fade to dry (hold last-good wet) + `4`-sample recovery to wet; endpoint exact,
  monotonic, per-sample `|da_q| <= 2^28`; miss/recovery events at exact boundaries; `R <= B` invariant: `PASS`
- Worst-case anti-phase DC swap steps `<= 4194306 LSB`, `0` discontinuities (reset onset excluded);
  bandlimited steps `<= max_slope + bound`; live zipper `< -90 dBc`; residual spur `< -125 dBFS`: `PASS`
- Silence -> exact `0` (no LSB toggling); DC + unity host -> constant through recovery (`0` toggles);
  overdrive (host `> FS`) clamps AND flags; rated headroom `sat_flag == 0`: `PASS`
- Accumulator L1 bound `2 FS < 512` (`Q9.38`, exact/order-independent); convex mix output clamp
  unreachable for in-range words: `PASS`
- Cross-rate: identical input + schedule -> identical `Q1.23` output at `48k`/`96k`: `PASS`
- Contract `<->` `params/fpga_and_latency.yaml pcie_gtp_stream` consistency: `PASS`

## 4. Disposition

- **Gate A1:** **`PASS`** (`23/23` tests, `7/7` mutants caught at BOTH `48 kHz` and `96 kHz`).
- `fpga/golden/contracts/pcie_insert_wrapper.yaml` flipped to `status: frozen_gate_a1_passed` (`fpga/golden/` protected by `.github/CODEOWNERS`), completing the `pcie_insert_wrapper` Gate A1 leg of GAP-11.
- Phase 1 RTL (`pcie_insert_wrapper` @ `48 kHz`) is unlocked ONLY after this PASS -> Gate A2
  (Verilator/cocotb Tier-1 bit-exact `0` tolerance + Icarus 4-state reset + SymbiYosys async-FIFO /
  deadline-monitor / watchdog-state-machine formal) -> Gate B1. Synthesis/timing/resource and
  PCIe link/TLP numbers remain `PENDING` until RTL exists.
- **Deferred (not Tier-2 scope):** multi-hour soak, on-hardware sample-index latency timestamps,
  real `PCIDriverKit`/Mach-RT host jitter capture, and PCIe TLP/MPS wire-rate measurement belong to
  Gate B1 / HIL (docs/09). The `20`-sample dry-align + `8`-sample DMA block are insert-WRAPPER
  parameters (GAP-11); the crossbar core latency stays `1` sample (frozen `tdm_crossbar_router`).

## 5. Reproduce

```bash
python3 -m pip install "numpy>=1.24" "pyyaml>=6.0"
python3 tools/check_params.py   # must print PARAMS OK (params/*.yaml unchanged by this package)
python3 -m unittest fpga/golden/pcie_insert/test_tier2_pcie_insert.py -v   # full gate (both rates)
TIER2_FAST=1 python3 -m unittest fpga/golden/pcie_insert/test_tier2_pcie_insert.py   # fast smoke (every gate kept)
PCIE_INSERT_SEED=<drawn-seed> python3 -m unittest fpga/golden/pcie_insert/test_tier2_pcie_insert.py   # reproduce hold-out
```
