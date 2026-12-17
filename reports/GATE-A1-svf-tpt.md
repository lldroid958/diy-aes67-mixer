# GATE-A1 — `biquad_cascade` (`Simper SVF/TPT`) — Tier-2 Report (Phase 0, `GAP-08`)

- **Branch:** `feat/svf-tpt-phase0-tier2`
- **Contract:** `fpga/golden/contracts/biquad_cascade.yaml` (`frozen_gate_a1_passed`, `Q1.23` data, **`Q2.33`** coeffs, `Q5.43` state)
- **Environment:** Python `3.14` (`numpy 2.5.5`, `pyyaml 6.0.5`)
- **Command:** `python3 -m unittest fpga/golden/svf_tpt/test_tier2_svf.py` (`8` tests in `29.313s`: **`OK` — `8/8` PASS**)

## 1. Measured Summary (`Q2.33` Frozen Coefficients — `8/8` PASS)

Gate thresholds (`biquad_cascade.yaml`): `arith <= -135`, `total <= -118 dBFS`, `mask <= 0.02 dB`, `f0 <= 0.05%`, `spur < -125 dBFS`, `zipper < -90 dBc`, `unity = bit-exact`, `sat = 0`, `tail < 1 LSB`.

| `fs` | `type` | `arith` dBFS | `total` dBFS | `mask` dB | `f0` err % | `spur` dBFS | `zipper` dBc | `unity` | `struct` | `sat` | `tail` LSB |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `48000` | `bell` | `-146.2` | `-181.4` | `0.00000` | `0.00000` | `-154.2` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `high_shelf` | `-144.4` | `-174.0` | `0.00000` | `0.00000` | `-151.7` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `hpf` | `-145.2` | `-179.4` | `0.00000` | `0.00012` | `-161.1` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `low_shelf` | `-146.2` | `-179.6` | `0.00000` | `0.00000` | `-155.8` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `48000` | `lpf` | `-146.2` | `-180.0` | `0.00000` | `0.00012` | `-149.9` | `-140.4` | `yes` | `yes` | `0` | `0` |
| `96000` | `bell` | `-146.2` | `-118.6` | `0.00002` | `0.00000` | `-171.6` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `high_shelf` | `-146.2` | `-126.2` | `0.00000` | `0.00001` | `-172.5` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `hpf` | `-146.2` | `-120.8` | `0.00001` | `0.00003` | `-172.7` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `low_shelf` | `-146.2` | `-125.4` | `0.00001` | `0.00000` | `-170.9` | `-145.7` | `yes` | `yes` | `0` | `0` |
| `96000` | `lpf` | `-146.2` | `-120.8` | `0.00001` | `0.00001` | `-171.5` | `-145.7` | `yes` | `yes` | `0` | `0` |

## 2. Phase-0 Finding & Resolution (`Q2.30 → Q2.33`)

- **Initial `Q2.30` Run (`23.583s`):** `73` low-`f0`/high-`Q` combos exceeded `-118 dBFS` total residual (worst `-99.2 dBFS` @ `96 kHz 20 Hz Q10 +18 dB` `low_shelf`) due to deterministic coefficient phase error at the `Q = 10` resonance.
- **Resolution (`AGENTS.md` §2.2 — Add Bits, Never Widen Gate):** Widened coefficients from `Q2.30` → **`Q2.33`** (`35`-bit signed, still `2× DSP48E1` cascade with zero extra DSP slices). Re-running `test_tier2_svf.py` passed **`8/8` (`29.313s`)**, including `TestMutation` (`narrow_state_24bit` and `truncate`).
- **Disposition:** `fpga/golden/contracts/biquad_cascade.yaml` is now frozen (`frozen_gate_a1_passed`), unlocking **Phase 1 RTL** (`biquad_cascade` single band @ `48 kHz`).
