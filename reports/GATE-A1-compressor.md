# GATE-A1 — `compressor` (`Feedforward Log-Domain`) — Tier-2 Report (Phase 0)

- **Branch:** `feat/compressor-phase0-tier2`
- **Contract:** `fpga/golden/contracts/compressor.yaml` (`frozen_gate_a1_passed`, `Q1.23` data, `Q9.15` GR envelope + `Q0.31` residue, `Q2.46` RMS power, `Q0.31` coeffs, `Q5.27` gain)
- **Command:** `python3 -m unittest fpga/golden/compressor/test_tier2_comp.py` (`15` tests in `108.980s`: **`OK` — `15/15` PASS**)

## 1. Measured Summary (`15/15` PASS)

Gate thresholds (`compressor.yaml`): `GR steady <= 0.2 dB`, `transient <= 0.5 dB`, `atk/rel <= 5% (+1 sample floor)`, `overshoot <= 0.5 dB`, `unity = bit-exact`, `sat = 0`, `idle < 1 LSB`, `cross-rate <= 0.5 dB`, `zipper < -90 dBc`.

| `fs` | `det` | `GR steady` dB | `GR trans` dB | `atk` err % | `rel` err % | `overshoot` dB | `tail` dB | `cross-rate` dB | `zipper` dBc | `unity` | `bypass` | `idle` | `sat` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `48000` | `peak` | `0.0002` | `0.0001` | `0.424` | `0.002` | `0.0000` | `0.0001` | `0.0021` | `-117.6` | `yes` | `yes` | `yes` | `0` |
| `48000` | `rms` | `0.0001` | `0.0001` | `0.002` | `0.011` | `0.0001` | `0.0001` | `—` | `-116.7` | `yes` | `yes` | `yes` | `0` |
| `96000` | `peak` | `0.0002` | `0.0001` | `0.425` | `0.002` | `0.0000` | `0.0001` | `0.0021` | `-118.1` | `yes` | `yes` | `yes` | `0` |
| `96000` | `rms` | `0.0001` | `0.0001` | `0.003` | `0.011` | `0.0001` | `0.0001` | `—` | `-116.8` | `yes` | `yes` | `yes` | `0` |

- **Approximated-Math dense sweeps:** `log2` max err `0.000372 dB` (`<= 0.001`), `exp2` exhaustive `0.000127 dB` (`<= 0.001`), gain curve `0.028838 dB` (`<= 0.05` over `[0, 120] dB`).

## 2. Mutation Tests (`2/2` Caught)

| mutant | metric | clean | mutant | gate | caught |
|---|---|---|---|---|---|
| `narrow_env` | steady GR dev (dB) | `0.0001` | `6.1599` | `0.2` | `YES` |
| `truncate` | release-tail GR dev (dB) | `0.0001` | `1.4509` | `0.5` | `YES` |

## 3. Disposition

- **Test-Harness Settling Fix (`test_tier2_comp.py`):** Full-matrix `rms` testing uncovered two test-window bugs not exercised under `TIER2_FAST=1`: `TestStaticTransferCurve.test_curve` used a `6 ms` window shorter than the default `10 ms` `rms_ms` (fixed by passing `rms_ms = tau * 1e3`), and `TestAttackReleaseTiming._release` needed `+60 ms` for the `10 ms` RMS power detector to decay below threshold before release.
- **Contract Frozen:** `fpga/golden/contracts/compressor.yaml` is now frozen (`frozen_gate_a1_passed`), unlocking **Phase 1 RTL** (`compressor` @ `48 kHz`).
