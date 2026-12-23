# FPGA DSP RTL Acceptance Standards (Pre-RTL Gate)

This document defines the **mandatory pre-RTL milestone and acceptance standard** for every FPGA DSP module in `fpga/`. **No RTL porting or coding starts** for a module until its two-tier oracle, bottom-up error budget, block-class metrics, and frozen YAML contract pass **Tier 2** software validation.

---

## 1. Two-Tier Gate Split (Never Compare RTL Directly to Float)

Comparing RTL directly to a `float64` SDK forces an arbitrary epsilon where real implementation bugs and legitimate rounding differences look identical. Split verification into two independent tiers:

| Tier | Comparison | Acceptance Rule |
|---|---|---|
| **Tier 1 — Implementation** (`Gate A2` / `B1`) | RTL (`Verilator` / hardware capture) vs. **bit-accurate quantized model** (fixed-point Python/C mirroring every rounding, saturation, LUT, and accumulation order) | **Bit-exact (`0` mismatches).** No tolerance at all. |
| **Tier 2 — Intent** (`Gate A1`) | Bit-accurate quantized model vs. **`float64` reference** ("intent" model) | **Analytically derived error budget** (validated in software before RTL exists). |

- **Tier 1** catches implementation bugs (wrong coefficient load, off-by-one MAC, saturation mismatch, state reset, pipeline hazard) via exact hash/vector matching.
- **Tier 2** is a design-time architecture question: if Tier 2 fails, **add bits or change topology**—never widen the epsilon.

---

## 2. Bottom-Up Error Budget Derivation (Never Fit to Observed Diff)

Setting `threshold = measured_diff × 1.5` legalizes existing bugs. Every Tier 2 threshold must be derived bottom-up before running tests:

1. **Rounding Noise (`||h_i||_2^2` Noise Gain):**
   Each rounding site $i$ with step $q_i$ injects uniform noise $\sigma_i^2 = q_i^2 / 12$, amplified by the noise transfer function $h_i$ from that node to the output:
   $$\sigma_{\text{out}}^2 = \sum_i \frac{q_i^2}{12}\,\lVert h_i\rVert_2^2$$
   Low-frequency IIR poles have high noise gain (e.g., `20 Hz` `Q = 0.7` HPF @ `48 kHz` has $r \approx 0.998 \Rightarrow \approx 25\text{ dB}$ noise gain); cascaded sections stack this.
2. **Deterministic Biases (Do Not Average by $\sqrt{\cdot}$):**
   - *Coefficient quantization:* Compute $|H_{\text{float}}(e^{j\omega}) - H_{\text{quant}}(e^{j\omega})|$ directly and check pole displacement.
   - *Truncation vs. rounding:* Mean bias $-q/2$ per site × DC gain (causes DC offset and limit cycles).
   - *LUT / CORDIC:* Piecewise-linear max error $f''_{\max}\Delta^2 / 8$; CORDIC bounded by iteration count.
3. **Threshold & Cross-Check:**
   - `threshold = deterministic_bias_bound + k · σ_out` ($k \approx 5\text{–}6$), validated by Monte Carlo over randomized signals, coefficients, and states (if prediction and measurement disagree by `> ~2×`, fix the bug or noise model).
   - *Top-down allocation:* If the mixer bus targets `−130 dBFS` residual across $K$ blocks, each block receives roughly $\sigma_{\text{total}} / \sqrt{K}$ in power. If bottom-up exceeds top-down, **add bits or change topology**.

---

## 3. Three-Axis Tolerance Mask (Not a Single Scalar)

1. **Level:** $|y_{\text{bit}} - y_{\text{ref}}| \le \text{atol} + \text{rtol} \cdot |y_{\text{ref}}|$, gated on a high percentile (`99.9%`) **plus** a hard outlier max.
2. **Frequency (Residual Spectrum Mask):** Residual noise must be white or noise-shaped. **Any discrete tone, harmonic, or IMD spur** (e.g., `> −125 dBFS`) fails—even if total RMS passes—because it indicates limit cycles, truncation asymmetry, or saturation.
3. **Time & Latency:** Allow a bounded transient window for $N$ samples after a parameter change/step, tight bounds in steady state, and **align integer/fractional latency first** (report latency as its own spec; never leak it into amplitude tolerance).

---

## 4. Metric Selection by Block Class

| Block Class | Required Metrics | Invalid Metrics (Do Not Use) |
|---|---|---|
| **LTI** (FIR, EQ, crossover, gain) | Impulse-response error, magnitude/phase mask (`±0.02–0.05 dB`), residual noise floor + spur check | Max sample diff alone |
| **Static Nonlinear** (saturator, waveshaper) | Transfer-curve error vs. level sweep, THD/IMD at matched drive, aliasing floor | Waveform null without drive alignment |
| **Dynamic Nonlinear** (compressor, limiter, gate) | Gain-reduction trajectory in dB vs. time (`±0.2 dB` steady, `±0.5 dB` transient), attack/release timing, overshoot | Sample-wise waveform diff |
| **Chaotic / Recursive** (modulated delay, FDN reverb, adaptive) | Statistical invariants: energy-decay curve, `RT60` %, tail spectral envelope, envelope correlation, bounded energy | Sample-wise diff (diverges exponentially from `1 LSB`) |
| **Approximated Math** (`log`/`exp`/`sin`/`div`/`sqrt`) | Exhaustive or dense-sweep max error over full domain | Sparse statistical sampling |
| **Time-Varying Control** (smoothing, LFO) | Sideband energy around test tone during defined-rate sweep (e.g. `< −90 dBc` zipper noise) | Steady-state-only tests |

---

## 5. Signal-Class Matrix & Independent Assertions

- **Signal Matrix:** Impulse; step; grid & off-grid sines (`0 / −6 / −20 / −60 / −100 dBFS`); `32`-tone log multitone (IMD); full-scale square/saw; white/pink noise; **digital silence & DC**; max-amplitude impulse → silence (ring-out); worst-case crest factor; parameter step + ramp at block boundaries and mid-block; multi-hour soak.
- **Independent Assertions (No Tolerance):**
  1. `sat_flag == 0` under specified headroom.
  2. Idle-channel output settles `< 1 LSB` with no persistent LSB toggling.
- **Clean-Gate Techniques:** Use **TPDF dither** or **error feedback / fraction-saving** inside biquads to convert correlated limit-cycle distortion into benign noise; freeze the derivation in `fpga/golden/contracts/` and track error metrics as **CI trends** (flagging regressions even if still passing).

---

## 6. Worked Preliminary Spec: Parametric EQ (`biquad_cascade`, `48 kHz`)

> [!NOTE]
> **Status — Preliminary (Pending Tier 2 Python Vetting):** The numbers below are an unvetted design baseline for `fpga/golden/contracts/biquad_cascade.yaml` and must be confirmed by the Tier 2 Python verification script before freezing `fpga/golden/`.

1. **Topology & Coefficient Format:**
   - Direct-form `a1 = -2r·cos(θ)` is ill-conditioned near DC (`18`-bit coeffs give `~13.9%` $f_0$ error / `~10.07 dB` error at `20 Hz Q10 +18 dB`).
   - Use **`Q2.30` coefficients** (`2× DSP48E1` per tap, split `hi-18 / lo-14`), **or** use **Simper `SVF/TPT`** (`g = tan(π f0/fs)`, `k = 1/Q`) for low bands (`< ~200 Hz`) or throughout (`4` multiplies, stable under live modulation).
2. **Full-Precision Recursive Feedback:**
   - Rounding recursive state to `24` bits amplifies quantization noise by `‖1/A‖_2^2` (`~89 dB` at `20 Hz Q10`, degrading residual from `~−143 dBFS` to `~−59 dBFS`).
   - Keep recursive state at **`48`-bit accumulator precision (`Q5.43`)** with **round-to-nearest** (never truncate, which sustains limit cycles on silence).
3. **HPF/LPF Coupled Numerator Assertion:**
   - Never quantize HPF/LPF numerator taps independently; quantize `b0` only and derive `b1 = -2·b0`, `b2 = b0` by shift/negate, with static assertion **`b0 + b1 + b2 == 0`** (and Nyquist equivalent for LPF) so DC stopband rejection holds.
4. **Live-Control & Atomicity Rules:**
   - Double-buffered single-cycle atomic commit of all `5` coefficients; interpolate in `(f0, Q, gain)` or SVF `(g, k)`—never raw `(b, a)`; delay-matched bypass.
5. **Preliminary Tier 2 Gate Targets (`biquad_cascade`):**
   - Arithmetic-only residual: `≤ −135 dBFS` RMS; Total residual vs. `float64` intent: `≤ −118 dBFS` RMS
   - Magnitude mask (`10 Hz–20 kHz`): `±0.02 dB`; $f_0$ accuracy: `±0.05%`
   - Discrete spur in residual: `< −125 dBFS`; Zipper noise during `20 Hz → 10 kHz` sweep: `< −90 dBc`
   - `gain = 0 dB`: bit-exact unity; `sat_flag == 0`; idle tail monotonic decay `< 1 LSB`

---

## 7. Sample-Rate Decision: Build RTL at `48 kHz`, Dimension for `96 kHz`

**Locked Decision:** **Defer `96 kHz` RTL bring-up, NOT `96 kHz` dimensioning.** Bring up RTL at `48 kHz` first (AES67 Level A mandatory conformance), while dimensioning arithmetic, topology, and contracts for `96 kHz` from day one and running **Tier 2** software validation at *both* rates before writing RTL.

- **Worst-Corner Split:**
  - *Arithmetic dimensioning is derived at the `96 kHz` worst corner* (`20 Hz / Q10 / +18 dB @ 96 kHz` — `Q5.43` `48`-bit accumulator already covers the `38.2` fractional bits needed at `96 kHz`); `48 kHz` bring-up does not constitute `96 kHz` verification.
  - *Top-octave response fidelity is verified at `48 kHz`* (`18 kHz` sits at `0.375 · fs` where bilinear warping is severest).
- **Topology Lock (`Simper SVF/TPT`):** Lock **Simper `SVF/TPT`** (`g = tan(π f0 / fs)`, `k = 1 / Q`) instead of `DF1`. Its conditioning advantage over `DF1` grows from `~300×` at `48 kHz` to `~650×` at `96 kHz`, uses `4` multiplies instead of `5`, and stays unconditionally stable under live parameter modulation.
- **Cross-Rate Prototype Policy:** Coefficient generation preserves the **analog prototype** (`tan(π f0 / fs)`), so high-frequency shelves/bells near Nyquist intentionally differ between `48 kHz` and `96 kHz` due to bilinear warping; do not treat cross-rate warping differences as a bug.
- **Parameterization & Phasing (Pipeline Depth First, Parameter Breadth Second):**
  - Keep `fs`, sequencer folding factor, and block length (`48` vs. `96` samples) parameterized as RTL generics/runtime inputs.
  - **Phase 0:** Run Tier 2 Python verification at both `48 kHz` and `96 kHz` (zero RTL) and freeze `fpga/golden/contracts/biquad_cascade.yaml`.
  - **Phase 1:** Single `SVF/TPT` band at `48 kHz` end-to-end (`RTL → Tier 1 bit-exact → cocotb → Verilator → Gate B1`).
  - **Phase 2:** Flip `fs` to `96 kHz` on the same RTL and re-verify.
  - **Phase 3:** Fan out across bands, filter types, corners, then `compressor` → `tdm_crossbar_router`.

---

## 8. Formal Verification Patterns, Allowed Abstractions & Toolchain Pitfalls

This section records the canonical control-plane formal patterns established during PR #55 and PR #64 CI bring-up (see [AUDIT-formal-ci-bringup.md](../reports/AUDIT-formal-ci-bringup.md) for the exact failure signatures, run IDs, and fix commits).

### 8.1 Allowed Formal Abstractions (Not Gate Weakening)

Numeric bit-exactness is owned by **Tier-1 `Verilator`/`cocotb` scoreboards** (`0` tolerance), and 4-state reset / X-propagation is owned by **Icarus Verilog (`-g2012`) testbenches**. SymbiYosys (`yosys` + `smtbmc` + `z3`) owns **control-plane invariants** (reset, handshake stability, atomicity, cadence, OE gating, lock/drop state machines, counter bounds). To keep SMT proofs tractable without weakening any gate, the following abstractions are sanctioned:

1. **Datapath / CRC `(* anyseq *)` abstraction under `` `ifdef FORMAL ``:**
   - Replace wide multipliers, log/exp LUTs, and polynomial CRC-16 match comparisons with `(* anyseq *)` symbolic wires while keeping all control logic and protocol checks real (precedents: `halfband_fir.sv`, `compressor_core.sv`, `tdm_crossbar_router.sv`, and `lvds_expansion_link.sv`, which abstracts CRC match as `(* anyseq *) logic f_crc_ok` while keeping the real `PROTO_VER_MAJOR` check).
   - **Why this does not weaken gates:** Control invariants are proven for *every* possible arithmetic or CRC pass/fail sequence (strictly stronger than concrete math), while bit-exact math/CRC stays strictly gated in Tier-1.
2. **Task-scoped operating-point `assume`s:**
   - When a host-loaded configuration constant makes a multiply intractable in `bmc` but pinning it pushes a deep `cover` target out of reach, split the `.sby` `[script]` read per task (precedent: `ptp_vcxo_pi_servo.sby` passes `-DPTP_BMC_OPERATING_GAINS` to `bmc` only, pinning `kp_q`/`ki_q` to `KP_DEF`/`KI_DEF`, while keeping `cover` free-gain at depth `48` so DAC-rail covers hit at step `12`).
3. **Elaboration shrinking via `chparam`:**
   - When control FSMs are width- or channel-count-independent, elaborate small formal configurations via `chparam` (precedents: `m3a_pilot_top`, `tdm_crossbar_router`, `atomic_ctrl_regbank`, `spi_ctrl_bridge`, `lvds_expansion_link` at `N_CH=1, FRAME_SYMS=26`). Full-scale configurations remain covered by Tier-1 cocotb.

### 8.2 SymbiYosys / Yosys / Icarus Pitfalls & Required Conventions

- **Inline formal blocks only (`yosys#647`):** Include formal property files inside the RTL module via `` `ifdef FORMAL `include "<mod>_formal.sv" `endif `` instead of standalone wrappers with `dut.*` hierarchical references. When a module is composed inside a higher-level formal harness, guard the submodule's formal include (e.g., `` `ifndef M3A_TOP_FORMAL ``) so the parent harness owns the composed properties without pulling submodule assumptions/assertions in twice.
- **Prune dead trees before SMT2 export:** Run `memory_map` (when register arrays are present) and `opt -fast` after `prep -top <mod>` in `.sby` scripts so arrays lower cleanly and dead datapath/CRC XOR trees are stripped from the SMT2 model.
- **No `!== 1'bx` assertions in 2-state SMT formal:** Yosys/`smtbmc` models signals in 2-state logic, making `assert(^sig !== 1'bx)` false-by-construction. Keep 4-state X-propagation checks in the Icarus testbench.
- **Guard uninitialized-register invariants with `if (f_pv)`:** Registers without power-on initializers are unconstrained in BMC before synchronous reset applies; guard assertions on those registers with `if (f_pv)` (skipping only the unreachable free-initial cycle) so step-0/step-1 false failures do not trigger.
- **Default-assign `always_comb` temporaries:** Assign default values to every local temporary at the top of `always_comb` blocks so Yosys `proc_dlatch` does not infer spurious latches across branches (even when those wires are later pruned/cutpointed).
- **Check preconditions on optional-mode assertions:** Guard mode-conditional invariants (e.g., `max_step_lsb != 16'd0` for slew clamping in `ptp_vcxo_pi_servo_formal.sv`) so disabled modes are not falsely asserted as active.
- **Check `cover` reachability for tautological guards:** Never place an assertion/cover requiring `rst` inside an `if (... && !rst)` block (e.g., `c_reset_abort` in `m3a_pilot_top_formal.sv`).
- **Icarus Verilog (`-g2012`) compatibility pitfalls:**
  - Avoid part-selects directly on function calls (`fn(x)[23:0]`); return a sized vector (`reg signed [23:0]`) instead.
  - Avoid passing unpacked array elements (`rbuf[i]`) directly as `output` arguments to `task automatic`; capture into a scalar temp first.
  - Wrap sign-extending concatenations in `$signed(...)` before `>>>` (concatenations `{...}` are unsigned in IEEE 1800, silently turning `>>>` into a logical shift).
  - Run loopback TX and RX loops concurrently inside `fork ... join` with an explicit simulation watchdog timeout so a missed frame never hangs CI to the job timeout.
