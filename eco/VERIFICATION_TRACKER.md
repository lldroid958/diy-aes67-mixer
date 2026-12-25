# Verification implementation tracker

Base 0d50f74. The attached specification below is normative including all subrequirements, safeguards and acceptance criteria. Each row is a separate planned PR. Initial status applies to every item except the existing features explicitly listed. I = implemented, T = tested locally, V = independently validated. Blank stages remain open. No approved exceptions.

PR | Sections and acceptance gates | Existing at base | I/T/V
---|---|---|---
1 | 2,3,9,13.1 registry, discovery, CLI list/validate, matrices, hashes, mocked tests | partial, planner discovery, hashes and formal include isolation exist | I/T/-
2 | 4.5,5,13.2 structural integrity, setundef, backend, warnings and macro checks | partial, tools run in jobs without unified preflight | partial/partial/-
3 | 4.1–4.4,4.6,12,13.3 proof integrity, depth, engines, contracts, ledger, experiments | partial, SBY tasks and harnesses exist | partial/partial/-
4 | 2,6,9,13.4 local affected checks, CI parity, deterministic simulation and harness audit | partial, separate make targets and crossbar shards exist | partial/partial/-
5 | 7,8,9,11,13.5 formal results, evidence, measured performance, regression, toolchain and cloud | partial, task timeouts and CI job caps exist, pins and history missing | partial/partial/-
6 | 1,10,12–15 agent compliance, mutations, operational docs, independent full CI and all acceptance rows | partial, AGENTS and CI gates exist, mutation programme missing | partial/partial/-

## Affected verification follow-up

- PR #75 PCIe blocker. A sequence change during a partial transfer must report the abandoned block independently of the replacement window. See [reproduction and evidence](../reports/pcie-restart-20261225.md). Require fresh PR results and proof-input sign-off before merge.
- Nonblocking lint work. Audit the reported 213 existing width diagnostics, review broader -Wall coverage and replace line-sensitive matching without accepting new warnings.
- Nonblocking formal work. Record per-task expected elaborated assertion, assumption and cover counts and fail on unexpected changes, including partial loss. The current nonzero check alone cannot detect that failure.

- PR #75 on cc3e4e2 passed all 40 GitHub checks in [run 51651504312](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51651504312). All 34 target artifacts passed with seed 1. Timing baselines remain pending. Code-owner review and acceptance items remain open. Recheck the latest head after every push.
- Adaptive CI polling lives in tools/watch-ci.ps1. Offline timing, failure, cancellation, action-required and timeout tests run with `powershell -NoProfile -File tools/test-watch-ci.ps1`.
- M3 implemented and tested on Windows. Channel meter BMC timed out with Z3. Bitwuzla passed at the same depth with the same memory lowering. Z3 cover passed unchanged. See reports/verification-20261224.md. Ledger review and independent validation remain open.
- M3 LVDS Bitwuzla comparison and runner passed on Windows at all original bounds. Linux rerun and ledger sign-off remain open.
- M3 targeted PTP and failover BMC and SPI cover repairs in d25650f passed all tasks on Windows. Biquad replay passed unchanged on ece7df8. See reports/formal-20261225.md. Slow-runner timing, proof review and independent PR validation remain open.
- M4/M5 Debian run stopped under the revised workflow. Two passes, eight timeouts and a Linux Icarus startup error. Local emulation removed. Icarus launcher fix tested with a fixture, Linux confirmation pending.
- M5/M6 user-directed workflow change on 2026-12-25. Quick gate for feature pushes, single-target GCP authoring and full PR CI. The GCP helper's scope and shutdown were tested with mocks. Live cloud use, PR results and reviewer sign-off remain open. This changes when the matrix runs. No acceptance criterion is waived.

## Acceptance dashboard

Updated 2026-12-25. See reports/verification-20261224.md and reports/verification-20261225.md.
Branches are stacked in the order below. Commits are local review points.
No independent acceptance or waiver has been recorded.

Criterion | Implementation and local evidence | Remaining gate
---|---|---
Target coverage | 20 simulations and 14 formal jobs registered, explicit shared RTL links | Reconciled through bfd951e, PR 70 open
Discovery | Both missing-registration tests and stale metadata rejected | Exercise new branch additions on CI
Local workflow | Quick gate before feature push, targeted debugging | Full PR matrix belongs to Actions
CI | Same runner in both workflow matrices, workflow structure tests | Clean Linux execution including forced sweep
Structural integrity | 34 formal task elaborations, real undriven negative control | Independent rerun
setundef | Script allowlist and backend undriven diagnostics, negative tests | Backend audit across full sweep
Formal results | Status parser tests, real PASS, FAIL, TIMEOUT and ERROR | Solver UNKNOWN fixture integration
Proof integrity | Reviewed inventory and scope table, PTP experiment isolated | Depth/witness audit, independent arithmetic and component contracts
Simulation | Seed recorded, crossbar disjoint/exhaustive check, Icarus passes | Icarus replay tested, Windows Verilator link blocked, full harness review pending
Performance | Time and sampled RSS evidence | Complete cohorts and memory limits on measured machines
Regression | Sustained excursion test and four PTP samples | Calibrate class policies and validate CI history
Toolchain | Pinned Linux and Windows tool probes passed | Linux Icarus rerun, independent CI and on-demand worker verification
Agent compliance | AGENTS, opt-in pre-push hook, CODEOWNERS and CI checks | Hook enabled and main rejection tested here, live PR review pending
Evidence | Per-task configs, logs, traces, reports and history | Confirm artifact uploads and retention
Defect detection | Undriven wire, commit inversion, ready corruption, PCIe replay | Independent repeat in CI

Review sequence | Local commit
---|---
M1 feat/verification-foundation | f11064b
M2 feat/verification-preflight | 35cfe60
M3 feat/verification-strength | 569a630
M4 feat/verification-runner | 32d41b5
M5 feat/verification-metrics | 5861a28
M6 feat/verification-enforcement | 15560fb
Follow-up fix/verification-solver-and-pcie | Solver comparisons and counterexample regression

## Blockers and scope

At bfd951e PR 68 is merged. All 20 make targets and 14 SBY files are registered. PR 70 remains open. WSL reports disabled virtualisation and no distribution. Pinned native HDL tools installed in ignored build storage. Do not infer validation from unit tests.

## Earlier integration results before the 25 December workflow change

The dated report supersedes the earlier running notes below. Solver fixes af49db4 and main integration f7cc147 are local. Atomic register bank, halfband and M3A tasks passed before integration. PCIe passed both tasks with the register-lowered script. M3A BMC and cover both passed again after integration. Biquad passed after integration. All 14 Icarus benches passed. The channel meter passed both cocotb configurations and a deliberate ready error replayed twice. No aggregate standard or full PASS. Thirteen Verilator jobs require the missing bridge. No external PRs opened and no exceptions granted.

## Normative request
Yes. Having analysed the repository and compared the Gemini, Qwen and Opus recommendations, I would approach this as a **redesign of the verification engineering system**, not simply an improvement to the test scripts.

The recurring problem is not just that formal proofs and simulations sometimes take too long. It is that the repository currently lacks a sufficiently integrated mechanism to prevent verification problems from recurring, detect them locally, diagnose them efficiently and ensure that a green result actually means what we think it means.

My proposal is to build a verification system that makes it difficult to introduce poorly structured proofs, difficult to hide design defects, and unnecessary to wait for GitHub Actions to discover ordinary mistakes.

# **Comprehensive implementation proposal**

## **1. The objective**

Build one coherent verification environment for `diy-aes67-mixer` with five objectives:

1. **Fast feedback:** Catch ordinary RTL, testbench and formal errors locally before pushing.
2. **Predictable formal verification:** Make proofs tractable through appropriate decomposition, engines, abstractions and proof depths.
3. **Verification integrity:** Prevent accidental weakening of assertions, assumptions or design coverage.
4. **Reproducibility:** Ensure developers, AI agents, local machines and CI execute equivalent verification procedures.
5. **Continuous improvement:** Measure verification performance and automatically detect regressions.

The desired workflow:

**RTL / testbench / formal change**

Developer or AI agent

**Local verification**

**Preflight**

Lint, elaboration, structural checks

**Simulation**

Unit and integration tests

**Formal**

Assertions, assumptions, covers

**Performance**

Runtime, memory, proof depth

**Verification results and evidence**

Reproducible logs, traces, metrics and status

PASS

**Push / PR**

CI independently verifies

FAIL

**Diagnose locally**

No waiting for CI to discover routine errors

The key is that every layer feeds the same verification framework.

# **2. Establish a unified verification system**

This is the foundation. I would preserve the existing `tools/ci_plan.py` rather than replace it.

The repository already has useful automatic target discovery, dependency tracking, content hashes and CI matrices. We should build on that.

### **Proposed repository structure**

```plaintext
tools/
    verify.py
    verify_config.py
    ci_plan.py
    test_verify.py
    test_ci_plan.py

    verification/
        fpga_verification.yaml
        toolchain.yaml
        policies.yaml

    verification_lib/
        manifest.py
        preflight.py
        simulator.py
        formal.py
        metrics.py
        results.py
        regression.py

docs/
    17-fpga-formal-verification-engineering.md
    18-verification-toolchain.md

.github/
    workflows/
        ci.yml
        hw-ci.yml
```

The purpose of each component:

| Component                | Responsibility                                                           |
| ------------------------ | ------------------------------------------------------------------------ |
| `verify.py`              | Unified command-line interface                                           |
| `fpga_verification.yaml` | Authoritative target registry                                            |
| `toolchain.yaml`         | Tool versions and environment                                            |
| `policies.yaml`          | Verification rules and thresholds                                        |
| `preflight.py`           | Static and structural checks                                             |
| `formal.py`              | Formal execution and result interpretation                               |
| `simulator.py`           | Simulation execution and sharding                                        |
| `metrics.py`             | Runtime and resource collection                                          |
| `regression.py`          | Compare results against historical baselines                             |
| `ci_plan.py`             | Existing dependency-aware CI planning, extended to validate the registry |

### **Unified commands**

I would standardise on:

```bash
python tools/verify.py validate
python tools/verify.py list
python tools/verify.py check
python tools/verify.py check rtl:crossbar
python tools/verify.py check formal:ptp_vcxo_pi_servo
python tools/verify.py check --changed
python tools/verify.py report
```

The commands should behave consistently on Windows/WSL, Linux, local servers and CI.

`check` should support progressively deeper verification levels, rather than always running every target.

For example:

- Quick: preflight and fast unit tests.
- Standard: affected simulation and formal targets.
- Full: all registered verification targets.

A successful quick check must never be presented as a successful full verification.

# **3. Create an authoritative verification manifest**

This is important because automatic target discovery alone is insufficient.

The current repository has:

- 16 simulation targets.
- 12 formal targets.

The system should explicitly register all 28, including the relationships between targets.

For example, simulation `ptp_vcxo_servo` and formal `ptp_vcxo_pi_servo` should be linked explicitly rather than assumed to have identical names.

An illustrative entry:

```yaml
targets:
  - id: formal:ptp_vcxo_pi_servo
    type: formal
    config: fpga/sim/ptp_vcxo_pi_servo.sby

    owner:
      rtl: fpga/rtl/ptp_vcxo_pi_servo.sv
      simulation: rtl:ptp_vcxo_servo

    verification:
      tasks:
        - bmc
        - cover

      expected_result: PASS

    resources:
      timeout_seconds: 900

    evidence:
      require_status: true
      retain_failure_trace: true
```

This is an example of the intended schema, not a claim that these exact fields already exist in the repository.

The complete manifest should record:

- Target identity and type.
- RTL ownership.
- Simulation and formal relationships.
- Configuration files and parameters.
- Formal tasks and engines.
- Expected results.
- Resource budgets.
- Required coverage evidence.
- Any intentional exceptions.

### **Mandatory registry validation**

The system must fail if:

- An `.sby` file has no registry entry.
- A simulation target has no registry entry.
- A registered target points to a nonexistent file.
- An RTL module has an intended verification target but no recorded ownership.
- A new target is added without an explicit verification classification.
- A target's configuration changes without its dependency hash changing.

This closes the gap between discovering targets and actually managing their verification.

# **4. Formal verification engineering**

This is the most important technical part.

I would introduce a formal engineering standard covering six areas.

## **4.1 Proof decomposition**

The recurring problem of top-level proofs re-proving everything needs to be addressed.

The principle:

**Prove components at the lowest sensible level, then prove system integration at the system level.**

For example:

**System-level formal**

Integration, reset, wiring, handshakes, frame-boundary commits

**Control block**

Local properties and contracts

**DSP block**

Local properties and contracts

**Interface block**

Local properties and contracts

**Timing block**

Local properties and contracts

**Leaf-level verification**

Arithmetic, state transitions, saturation, bounds, invariants

System-level formal should not unnecessarily re-prove complex arithmetic that has already been verified at leaf level.

Instead, it should concentrate on integration properties.

However, this only works if the contracts between levels are sound.

### **Contract rules**

- A leaf property must be proven before it is relied upon as an assumption.
- A bounded proof must not be represented as an unbounded guarantee.
- Every assumption must have an identifiable source and justification.
- The system-level proof must still establish that the component interfaces are connected and used correctly.
- Covers crossing abstraction boundaries require special care because abstraction can create artificial reachable states.

## **4.2 Solver and engine selection**

Do not use one engine for every problem.

Create a documented selection policy:

| Problem type                         | Preferred starting strategy                               |
| ------------------------------------ | --------------------------------------------------------- |
| Small control-state BMC              | ABC `bmc3`                                                |
| Sequential control properties        | ABC PDR or suitable SMT engine                            |
| Arithmetic and bit-vector properties | SMTBMC with an appropriate solver                         |
| Reachability and covers              | SMTBMC or a suitable cover engine                         |
| Large datapaths                      | Decomposition and justified abstraction                   |
| Integration properties               | Reduced system model and shallow proofs where appropriate |

This is a selection guide, not an automatic guarantee that one engine will be fastest.

The framework should support running multiple configurations experimentally and recording their performance.

We should retain existing `.sby` configurations initially, then optimise targets based on evidence.

## **4.3 Proof depth engineering**

A common mistake is to increase proof depth whenever a proof fails to reach its objective.

Instead, the system should ask:

- What event must occur for this property to be demonstrated?
- How many cycles does that event require?
- Are counters, frame sizes or pipeline delays unnecessarily large?
- Can a reduced formal configuration preserve the relevant behaviour while making the event occur earlier?

Each depth should have a rationale.

For example, if a commit occurs only at a frame boundary, the proof depth should reflect the frame-boundary event and required preceding interactions.

A depth of 64 should not be selected simply because a previous run used 48 and timed out.

## **4.4 Arithmetic abstraction and cutpoints**

This is where the Opus suggestion deserves serious consideration.

For example, a PTP servo proof may become expensive because a multiplier introduces a large arithmetic cone.

One experiment is to abstract the multiplier output using a cutpoint, allowing downstream saturation and slew logic to be verified independently of the multiplier's internal implementation.

But the proof boundary must be explicit:

- The downstream proof establishes correctness for arbitrary permitted multiplier outputs.
- It does not establish that the multiplier produces the mathematically correct output.
- The multiplier needs its own arithmetic proof or independent verification.
- The integration must establish that the correct multiplier output is connected.

This is a legitimate decomposition strategy, not a way to make an otherwise failing proof green.

I would introduce abstraction experiments as separate formal targets, with explicit records of what each one proves.

## **4.5 Formal backend compatibility**

SystemVerilog that works in simulation may not work identically in Yosys/SymbiYosys.

We should explicitly test for:

- Unsupported language constructs.
- Unsupported function behaviour.
- Width and signedness inconsistencies.
- Uninitialised and undriven signals.
- Four-state versus two-state semantic differences.
- Formal-only macros leaking into other verification targets.
- Incorrect assumptions about X propagation.
- Invalid or ineffective symbolic input declarations.

In particular, a check like:

```systemverilog
signal !== 1'bx
```

should not be treated as meaningful protection in a two-state formal model.

Formal-specific properties should use semantics that the selected backend can actually establish.

## **4.6 Anti-vacuity and proof-strength checks**

A property passing is not enough.

We need evidence that the property is meaningful.

Each formal target should identify:

- Assertions that must pass.
- Covers that must be reachable.
- Assumptions that constrain the environment.
- Relevant reset and initial-state conditions.
- Critical scenarios that must remain possible.

We should also introduce deliberately seeded bugs for selected properties to establish that the verification environment actually detects regressions.

Mutation testing, potentially using MCY, can help here.

# **5. Fail-fast structural and preflight verification**

This is one of the requirements I would make non-negotiable.

## **5.1 Replace&#x20;**`setundef`**&#x20;workarounds with fail-fast checks**

I would not abandon this requirement.

The policy should be:

Mandatory policy

**Unexpected undriven signals must fail preflight. They must not be silently converted into defined values.**

The sequence should be:

1. Parse and elaborate the design.
2. Run Yosys structural checks.
3. Run `check -assert`.
4. Identify unexpected undriven nets.
5. Reject the target if any are found.
6. Only then proceed to formal preparation and backend conversion.

Intentional symbolic signals must be explicitly declared and documented, for example:

```systemverilog
(* anyseq *) logic [7:0] external_data;
```

If a particular formal backend genuinely requires undefined-value handling, any `setundef` exception must be narrowly scoped, documented and tested.

The exception must never conceal an unexpected design defect.

## **5.2 Static checks**

The preflight should also cover:

| Check                        | Purpose                                        |
| ---------------------------- | ---------------------------------------------- |
| Verilator lint               | Catch RTL warnings and errors                  |
| Yosys elaboration            | Catch formal frontend incompatibilities        |
| Yosys `check -assert`        | Detect structural issues                       |
| Width checks                 | Detect truncation and mismatches               |
| Signedness checks            | Catch arithmetic interpretation errors         |
| Formal macro checks          | Prevent configuration leakage                  |
| SBY configuration validation | Detect malformed tasks and engine declarations |
| Dependency validation        | Ensure all required source files are included  |

I would not immediately make every Verilator warning fatal. Instead, establish a baseline and introduce a controlled warning policy.

Existing warnings should be classified as:

- Errors.
- New warnings that must be fixed.
- Existing accepted warnings with documented justification.

# **6. Simulation verification architecture**

The simulation side needs similar discipline.

The current target makefiles already provide a foundation, but we should improve the execution framework.

### **6.1 Sharding**

Each independent simulation target should execute separately.

Long suites should be split into smaller groups where possible.

For example:

```plaintext
crossbar
    ├── basic routing
    ├── simultaneous traffic
    ├── backpressure
    ├── reset recovery
    └── stress tests
```

This provides:

- Faster feedback when one test fails.
- Better parallel execution.
- Less wasted time rerunning successful tests.
- More useful CI logs.

### **6.2 Deterministic execution**

Every test should record:

- Random seed.
- Simulator version.
- Cocotb version.
- Test parameters.
- Simulation time.
- Result and failure information.

A failure must be reproducible locally.

We should also audit known harness issues:

- Reset-cycle assertion timing.
- Four-state versus two-state assumptions.
- Missing test preconditions.
- Signedness and valid/hold behaviour.
- Cocotb floating-point timestamp truncation.

### **6.3 Regression selection**

Use the existing dependency tracking in `ci_plan.py`.

When a particular RTL file changes, only affected simulation and formal targets should run in the quick and standard workflows.

A full regression remains available and should run at appropriate milestones.

# **7. Measured performance instead of arbitrary complexity limits**

This addresses the second annotation directly.

I would explicitly reject free-bit counts as the primary proof complexity budget.

Free-bit counts, mux widths, arithmetic structures and state sizes can remain useful diagnostic indicators.

But proof acceptance should be based on actual behaviour.

### **Required measurements**

| Measurement         | Why it matters                         |
| ------------------- | -------------------------------------- |
| Solver wall time    | Actual computational cost              |
| Peak memory         | Whether a target is resource-intensive |
| Proof depth reached | Progress and completeness              |
| Solver result       | PASS, FAIL, UNKNOWN or TIMEOUT         |
| Engine and solver   | Reproducibility                        |
| Configuration hash  | Ensure comparisons are meaningful      |
| Runtime history     | Detect performance regressions         |

### **Performance policy**

For each target, establish a baseline from actual runs.

Then introduce:

- Per-task timeouts.
- Memory budgets where measurable.
- Runtime regression warnings.
- Runtime regression failures for significant, sustained regressions.
- Separate thresholds for different target classes.

For example, a proof that historically takes 15 seconds and now takes 8 minutes deserves investigation.

But we should not reject a proof merely because it has a large multiplier or a high estimated free-bit count.

The actual solver performance is the more important evidence.

### **Critical distinction**

A timeout is not a functional failure.

Likewise, a timeout is not a pass.

The result taxonomy should distinguish:

- `PASS`: Required proof completed successfully.
- `FAIL`: Counterexample or failed property.
- `UNKNOWN`: Solver could not establish the result.
- `TIMEOUT`: Resource or time limit reached.
- `ERROR`: Configuration, elaboration or infrastructure failure.
- `SKIPPED`: Explicitly excluded with a recorded reason.

This prevents CI from treating inconclusive formal verification as success.

# **8. Reproducible local and cloud toolchain**

The toolchain should be consistent across machines.

I would use the OSS CAD Suite as the main FPGA verification environment.

It provides a useful integrated collection of tools including:

- Yosys.
- SymbiYosys.
- ABC.
- Icarus Verilog.
- Verilator.

Cocotb and its Python dependencies should be installed in a separately controlled environment.

### **Three execution environments**

**Local verification machine**

Always available

Fast linting, elaboration, unit simulation, small formal proofs and debugging.

**On-demand cloud machine**

Heavy workloads

Memory-intensive proofs, large regressions and experiments that exceed local resources.

**GitHub Actions**

Independent validation

PR checks, regression verification, evidence collection and release gates.

The local laptop and on-demand Google Cloud VM approach we discussed fits this architecture.

However, I would not commit to a specific cloud VM size until we have measured actual memory and runtime requirements.

### **Toolchain reproducibility**

We should pin:

- OSS CAD Suite release.
- Yosys version.
- SymbiYosys version.
- ABC version.
- Icarus version.
- Verilator version.
- Python version.
- Cocotb version.
- SMT solver version.

I would not invent a toolchain version and call it tested. First select a known release, install it and run the repository's existing targets.

Local and CI should use the same version definition.

# **9. CI and dependency-aware execution**

This is where the existing infrastructure is particularly valuable.

I would extend `ci_plan.py`, not replace it.

### **Required changes**

1. Include the verification manifest in shared dependencies.
2. Bump the cache version when planner semantics change.
3. Validate that all discovered targets are registered.
4. Validate target relationships and file references.
5. Preserve content-addressed cache isolation.
6. Preserve the existing special handling of formal-only dependencies.
7. Generate simulation and formal matrices from the manifest.
8. Add measured runtime data to the reporting process.
9. Keep task-level SBY timeouts rather than applying one arbitrary timeout to everything.

CI should use the same underlying commands as local verification.

The goal is that GitHub Actions becomes a second line of defence, not the first place ordinary mistakes are discovered.

# **10. AI agent workflow enforcement**

This is particularly important for this repository because multiple AI coding tools may modify the RTL.

`AGENTS.md` should become the authoritative verification contract.

I would add mandatory rules such as:

**Before changing RTL:**

- Identify affected verification targets.
- Understand existing assertions and assumptions.
- Preserve verification coverage.

**After changing RTL:**

- Run preflight.
- Run affected simulation targets.
- Run affected formal targets.
- Inspect failures and resource regressions.

**Before proposing a PR:**

- Report exact commands executed.
- Report actual results.
- Identify tests not run.
- Explain any changed assumptions, parameters, depths or abstractions.
- Never claim a formal property is proven if it timed out or returned unknown.

**Forbidden shortcuts:**

- Silently adding `setundef` to suppress structural problems.
- Weakening assertions to obtain a pass.
- Adding assumptions without justification.
- Reducing parameters without documenting coverage implications.
- Increasing timeouts as the default response to a difficult proof.
- Treating an unproven abstraction as a proven component.

I would also add automated checks for these rules where practical, so they are not merely instructions that an agent can overlook.

# **11. Verification evidence and regression reporting**

Every run should produce machine-readable results.

For example:

```plaintext
build/verification/
    run.json

    targets/
        rtl_crossbar/
            result.json
            simulation.log

        formal_ptp_vcxo_pi_servo/
            result.json
            bmc.log
            cover.log
            traces/
```

A result record might look like:

```json
{
  "target": "formal:ptp_vcxo_pi_servo",
  "task": "bmc",
  "status": "PASS",
  "engine": "smtbmc",
  "solver": "z3",
  "runtime_seconds": 12.4,
  "peak_memory_mb": 420,
  "depth": 64,
  "configuration_hash": "..."
}
```

These values are illustrative, not actual measurements.

The reporting system should distinguish:

- A proof that completed.
- A proof that was inconclusive.
- A proof that failed.
- A proof that was not run.

It should also compare historical performance and preserve failure traces.

This creates the evidence needed to make future decisions about proof decomposition and cloud resources.

# **12. Protect verification strength**

This deserves its own explicit acceptance standard.

An implementation that makes every formal target green by weakening the properties is not a successful implementation.

I would introduce a **Verification Strength Ledger**.

For every formal target, document:

| Item         | Required documentation                      |
| ------------ | ------------------------------------------- |
| Property     | What is actually being proven               |
| Assumptions  | What the environment is allowed to do       |
| Parameters   | Configuration under which the proof applies |
| Abstractions | Which logic is replaced or simplified       |
| Proof type   | BMC, induction, PDR or other                |
| Bound        | Whether the result is bounded or unbounded  |
| Coverage     | Which scenarios are demonstrated reachable  |
| Limitations  | What the proof does not establish           |

Changes to any of these should trigger review.

A proof that becomes faster because its implementation was intelligently decomposed is a good result.

A proof that becomes faster because its assumptions accidentally exclude difficult cases is not.

I would add a small mutation-testing programme for critical control and handshake properties to validate that the verification system can detect deliberately introduced defects.

# **13. Implementation roadmap**

I would not try to implement all of this in one enormous change. That would make it difficult to distinguish infrastructure problems from RTL problems.

Instead, I would use six milestones.

1. **Milestone 1 — Verification foundation**
   - Create manifest covering all 28 existing targets.
   - Implement `verify.py`.
   - Implement `validate` and `list`.
   - Add mocked command-execution tests.
   - Extend `ci_plan.py`.
   - Integrate manifest validation into CI.

   First priority
2. **Milestone 2 — Fail-fast preflight**
   - Yosys structural checks.
   - Undriven-net detection.
   - Formal configuration validation.
   - Verilator lint policy.
   - Formal macro isolation.
   - Backend compatibility checks.

   No silent `setundef` workarounds.
3. **Milestone 3 — Formal engineering**
   - Document proof decomposition.
   - Establish engine-selection policy.
   - Review proof depths.
   - Audit assumptions and covers.
   - Experiment with arithmetic cutpoints.
   - Introduce proof-strength ledger.

   No weakening existing properties just to obtain green results.
4. **Milestone 4 — Simulation engineering**
   - Deterministic execution.
   - Test sharding.
   - Harness correctness checks.
   - Reproducible failure seeds.
   - Efficient incremental execution.
5. **Milestone 5 — Performance and toolchain**
   - Pin tool versions.
   - Collect runtime and memory measurements.
   - Establish baselines.
   - Introduce performance regression detection.
   - Connect local and cloud execution.
6. **Milestone 6 — Enforcement and hardening**
   - Update `AGENTS.md`.
   - Enforce required local checks.
   - Add selected mutation tests.
   - Validate full CI execution.
   - Document operational procedures.

## **14. Acceptance criteria: how we know the problem is solved**

I would not consider the project complete merely because `verify.py` exists or CI turns green.

These are the actual acceptance criteria:

| Area                 | Acceptance criterion                                      |
| -------------------- | --------------------------------------------------------- |
| Target coverage      | All 16 simulation and 12 formal targets registered        |
| Discovery            | Adding an unregistered target fails validation            |
| Local workflow       | One documented command runs affected verification         |
| CI                   | Uses the same verification interface                      |
| Structural integrity | Unexpected undriven nets fail before formal conversion    |
| `setundef`           | No undocumented workaround can conceal structural defects |
| Formal results       | PASS, FAIL, UNKNOWN and TIMEOUT correctly distinguished   |
| Proof integrity      | Assumptions, abstractions and proof boundaries documented |
| Simulation           | Deterministic and reproducible failures                   |
| Performance          | Actual runtime and memory recorded                        |
| Regression           | Significant performance deterioration detected            |
| Toolchain            | Reproducible versions across local and CI                 |
| Agent compliance     | Required checks and reporting documented and enforced     |
| Evidence             | Logs, configurations and failure traces retained          |

Additionally, I would select several deliberately introduced defects and verify that the system catches them. This is essential to establish that the verification infrastructure itself works.

# **15. What I would deliberately not do**

There are several tempting changes I would avoid during the initial implementation.

1. **I would not rewrite all existing&#x20;**`.sby`**&#x20;files.** First measure their behaviour.
2. **I would not replace&#x20;**`ci_plan.py`**.** Its dependency tracking and content-addressed cache are valuable.
3. **I would not impose arbitrary free-bit limits.** They are diagnostic, not proof-quality metrics.
4. **I would not blanket-apply&#x20;**`setundef`**.** Structural defects must fail early.
5. **I would not blindly apply multiplier cutpoints.** Each abstraction needs a documented proof contract.
6. **I would not increase every timeout.** First investigate the proof structure.
7. **I would not treat a bounded proof as an unbounded proof.**
8. **I would not change RTL assertions just to make the initial implementation pass.**

# **My recommendation**

I see this as building a small but serious verification engineering platform inside the repository.

The most important architectural decision is to make the manifest and verification runner the central authority, with the existing CI planner extended to consume them.

The most important technical decision is to separate three questions:

- **Is the RTL structurally correct?**
- **Can we demonstrate that its required behaviour is correct?**
- **Can we do so efficiently and reproducibly?**

These are related, but they are not interchangeable.

I would start with Milestones 1 and 2, then work through the formal proof engineering in Milestone 3. That gives us a dependable foundation before we start changing individual proofs.

**The end state should be simple:** an AI agent or developer changes an RTL module, runs one command, gets a clear explanation of what failed, and can fix the problem without waiting 15–40 minutes for CI to tell them something the local machine could have detected.
M1 I/T/- see reports/verification-20261224.md. Independent CI pending.
M2 partial I/T/- see Windows report. All targets passed preflight. Width review, broader macro and symbolic semantic checks and independent CI remain open.
M3 partial I/T/- input review gate and ledger tested. Pending witness review, concrete arithmetic and integration validation, engine comparison and experimental result.
M4 partial I/T/- affected CLI, shard tests and two Icarus runs passed. Cocotb failure replay, complete timing/reset/hold audit and full suite remain open. Halfband TIMEOUT recorded.
M5 partial I/T/- pinned Windows tools and samples verified, CI and Linux/cloud unverified. Missing measured cohorts, calibrated memory caps and cross-platform replay. See M5 evidence.

## Enforcement and current blockers

M6 partial I/T/-. Mutation checks and local gate scripts implemented. Review reports/verification-20261224.md. CI installation, independent full run, cloud machine and real cocotb failure replay remain unvalidated. Windows cocotb lacks the Verilator VPI library. WSL virtualization unavailable. Timed-out proofs remain open. No exception approved. The local hook is enabled for this checkout. Other clones must activate it. No release or merge authorized by these results.
