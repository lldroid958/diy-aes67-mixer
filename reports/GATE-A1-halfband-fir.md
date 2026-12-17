# Gate A1 Report — `halfband_fir` (Phase 0 Tier-2 Verification & `GAP-10` ECO)

- **Module:** `halfband_fir` (48 ↔ 96 kHz synchronous 2× interpolator / 2× decimator bridge for WMAS LVDS and 48 kHz AES67 feeds)
- **Contract:** [`fpga/golden/contracts/halfband_fir.yaml`](../fpga/golden/contracts/halfband_fir.yaml) (`status: frozen_gate_a1_passed`)
- **Golden model & suite:** [`fpga/golden/halfband_fir/hb_model.py`](../fpga/golden/halfband_fir/hb_model.py), [`fpga/golden/halfband_fir/test_tier2_hb.py`](../fpga/golden/halfband_fir/test_tier2_hb.py)
- **ECO:** `GAP-10` in [`eco/BACKLOG.md`](../eco/BACKLOG.md) (`DONE`)

## 1. Local Gate A1 Verification Result

Command:
```bash
python3 -m unittest fpga/golden/halfband_fir/test_tier2_hb.py
```
Result: **`Ran 22 tests in 37.286s` — `OK` (`0` failures)** (all Tier-2 gates, structural checks, rated-headroom saturation=0 check, DC/impulse ringout checks, and all 5 mutation tests killed).

### Tier-2 Measured Summary

Gate thresholds (from `halfband_fir.yaml`): `ripple <= 0.01 dB`, `stop >= 90 dB`, `gd err <= 0 (+eps 1e-09)`, `arith <= -140 dBFS`, `total <= -118 dBFS`, `mask <= 0.02 dB`, `spur < -125 dBFS`, `THD+N <= -135 dBc`, `SNR >= 135 dB`, `bias <= 0.1 LSB`, `sat <= 0`, `DC toggles <= 0`, `odd-phase bit-exact`.

| mode | arith dBFS | total dBFS | mask dB | spur dBFS | THD+N dBc | SNR dB | bias LSB | ripple dB | stop dB | image dB | gd err | sat | struct | odd |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| decim_2x | -145.99 | -139.62 | 0.000002 | -163.46 | -138.99 | 139.85 | 0.0054 | 0.00027 | 90.07 | 90.07 | 2.84e-14 | 0 | yes | - |
| interp_2x | -148.94 | -137.60 | 0.000002 | -177.11 | -142.13 | 142.21 | 0.0018 | 0.00027 | 90.07 | 90.07 | 2.84e-14 | 0 | yes | yes |

## 2. `GAP-10` ECO Decision: 47-Tap Kaiser (`beta = 9.0`, `0–18 kHz` / `30–48 kHz`)

The initial `23`-tap prototype (`11` samples @ `96 kHz`) hit the physical FIR order limit (`~39 dB` stopband / `~0.10 dB` ripple vs. `90 dB` / `0.01 dB` gates), while a `75`-tap brickwall (`0–20 kHz` / `28–48 kHz`) cost `37` samples (`385.4 µs` 1-way / `770.8 µs` round-trip).

We locked **`47` taps (`beta = 9.0`, `0–18 kHz` passband, `30–48 kHz` stopband, `12` odd-tap pairs)** with exact group delay **`23` samples @ `96 kHz` (`239.6 µs` 1-way, `479.2 µs` round-trip)** for two reasons:

1. **Perceptual equivalence (impossible for any human to detect vs. 75 taps):**
   - Across `0–18 kHz`, the `47`-tap filter has `0.00027 dB` passband ripple and `90.07 dB` stopband/image rejection.
   - The only difference relative to `75` taps is above `18 kHz`: `-0.15 dB` droop at `20 kHz` and finite transition attenuation in the `18–20 kHz` image band (`28–30 kHz` aliased/imaged). On live IEMs, `-0.15 dB` at `20 kHz` and `18–20 kHz` transition content are completely inaudible to any human listener.
2. **Latency acceptance (`~5.34–5.38 ms` glass-to-ear):**
   - With `2.50 ms` mic → WMAS base-station FPGA and `2.30 ms` WMAS base-station FPGA → IEM ear jack, adding the synchronous LVDS/SFP+ link + `96 kHz` strip EQ/compressor + `47`-tap 2× bridge (`479 µs` round-trip) yields **`~5.34–5.38 ms`** total glass-to-ear latency.
   - This is well below the **`10 ms`** live IEM comfort threshold, so trading `~146 µs` per direction (`23` vs `11` samples) to keep `90+ dB` stopband rejection and `0.0003 dB` passband flatness over `0–18 kHz` is accepted.

## 3. Next Gate

- **Phase 1 RTL (`48 ↔ 96 kHz` polyphase half-band FIR):** Implement against the frozen `47`-tap contract and `hb_bit_accurate`, targeting **Gate A2** (Verilator/cocotb Tier-1 bit-exact `0` tolerance + Icarus 4-state reset + SymbiYosys control-plane formal). Synthesis/timing/resource numbers remain `PENDING` until Phase 1 RTL exists.
