# GATE-A1 — `biquad_cascade` (`Simper SVF/TPT`) — Tier-2 Report (Phase 0, `GAP-08`)

- **Branch:** `feat/svf-tpt-phase0-tier2`
- **Contract:** `fpga/golden/contracts/biquad_cascade.yaml` (`draft_pending_phase0_tier2_vetting`, `Q1.23` data, `Q2.30` coeffs, `Q5.43` state)
- **Environment:** Python `3.14` (`numpy 2.5.5`, `pyyaml 6.0.5`)
- **Command:** `python3 -m unittest fpga/golden/svf_tpt/test_tier2_svf.py` (`8` tests in `23.583s`: `6` passed, `2` failed on `Q2.30` total-residual gate; `TestRemedyQ233` passed)

## 1. Measured Summary (`Q2.30` Draft Coefficients)

Gate thresholds (`biquad_cascade.yaml`): `arith <= -135`, `total <= -118 dBFS`, `mask <= 0.02 dB`, `f0 <= 0.05%`, `spur < -125 dBFS`, `zipper < -90 dBc`, `unity = bit-exact`, `sat = 0`, `tail < 1 LSB`.

| `fs` | `type` | `arith` dBFS | `total` dBFS | `mask` dB | `f0` err % | `spur` dBFS | `zipper` dBc | `unity` | `struct` | `sat` | `tail` LSB |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `48000` | `bell` | `-145.0` | `-154.7` | `0.00000` | `0.00000` | `-154.2` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `high_shelf` | `-144.4` | `-147.4` | `0.00000` | `0.00000` | `-151.7` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `hpf` | `-145.0` | `-159.5` | `0.00000` | `0.00012` | `-161.1` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `low_shelf` | `-146.2` | `-165.1` | `0.00000` | `0.00000` | `-155.8` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `lpf` | `-146.2` | `-160.1` | `0.00000` | `0.00012` | `-149.9` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `96000` | `bell` | `-146.2` | **`-102.7`** | `0.00011` | `0.00002` | `-171.7` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `high_shelf` | `-146.2` | **`-108.7`** | `0.00004` | `0.00004` | `-171.5` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `hpf` | `-146.2` | **`-107.1`** | `0.00006` | `0.00068` | `-170.9` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `low_shelf` | `-146.2` | **`-99.2`** | `0.00015` | `0.00009` | `-171.4` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `lpf` | `-146.2` | **`-107.1`** | `0.00007` | `0.00074` | `-171.8` | `-145.7` | `yes` | `yes` | `0` | `0` |

## 2. Phase-0 Finding (`Q2.30` Total-Residual Gate Failure)

- **`Q5.43` state arithmetic:** **PASS** (`-144.4` to `-146.2 dBFS`, `> 9 dB` margin below `-135 dBFS`).
- **Mutation tests (`TestMutation`):** **PASS** (`narrow_state_24bit` fails arithmetic gate; `truncate` sustains an idle limit cycle and fails idle-tail gate).
- **`Q2.30` coefficients:** **FAIL** `total <= -118 dBFS` at **`73` combinations** (deterministic coefficient phase error at `Q = 10` low-frequency resonance; magnitude stays within `0.00015 dB` vs. `±0.02 dB` mask):
  - Worst 5:
    1. `-99.2 dBFS` @ `96000 Hz`, `f0 = 20 Hz`, `Q = 10`, `g = +18 dB` (`low_shelf`)
    2. `-99.2 dBFS` @ `96000 Hz`, `f0 = 20 Hz`, `Q = 10`, `g = -18 dB` (`high_shelf`)
    3. `-102.7 dBFS` @ `96000 Hz`, `f0 = 20 Hz`, `Q = 10`, `g = +18 dB` (`bell`)
    4. `-106.1 dBFS` @ `96000 Hz`, `f0 = 40 Hz`, `Q = 10`, `g = +18 dB` (`low_shelf`)
    5. `-106.1 dBFS` @ `48000 Hz`, `f0 = 20 Hz`, `Q = 10`, `g = +18 dB` (`low_shelf`)

## 3. Disposition (`AGENTS.md` §2.2 — Add Bits, Never Widen Gate)

`TestRemedyQ233` confirms that widening coefficients from **`Q2.30` → `Q2.33`** (`35`-bit signed / `2× DSP48E1` cascade) clears the `-118 dBFS` total-residual gate across all headline corners. Recommend updating `fpga/golden/contracts/biquad_cascade.yaml` to `Q2.33` in a follow-up commit/ECO and re-running Tier 2 to green before freezing `fpga/golden/` for Phase 1 RTL.
