# Agent & Contributor Guidelines (`diy-aes67-mixer`)

This file is the canonical instruction set for AI agents (Claude, Gemini, Antigravity, etc.) and human contributors working in this repository.

## 1. Where Data Lives (Single Source of Truth)
- **Numerical parameters & budgets (`params/*.yaml`):** Every numerical spec (sample rates, clocks, pad resistors, I/O bank pin budgets, FPGA resource estimates, latency targets) lives in `params/*.yaml` with an explicit `status` field:
  - `LOCKED` — Committed design choice; requires an ECO (`eco/TEMPLATE.md`) to change.
  - `PENDING_DECISION` — Tied to an open `GAP-XX` in `eco/BACKLOG.md`.
  - `PENDING_MEASUREMENT` — Analytically derived; awaiting bench, HIL, or synthesis proof.
  - `VALIDATED` — Proven by recorded hardware/sim evidence in `reports/`.
- **Master 5-section specification (`spec/sections/a..e.md`):** Concise, compiled specification (`make pdf` → `build/diy-aes67-mixer-spec.pdf`). Keep numbers consistent with `params/*.yaml`.
- **Detailed engineering notes (`docs/`):** Deep-dive design docs (`01`–`13`). Docs `07` and `10` are archived MCU-baseline rationale (`v0.1-mcu-baseline`).
- **Open decisions & change orders (`eco/`):** Track all open architectural gaps in `eco/BACKLOG.md` and major changes via `eco/TEMPLATE.md`.
- **Test evidence & logs (`reports/`):** Store dated bench captures, `Gate A1/A2/B1/B2` reports, and measurement logs here.
- **FPGA DSP workspace (`fpga/`):**
  - `fpga/golden/` — **Frozen oracle & contracts** (protected by `.github/CODEOWNERS`).
  - `fpga/rtl/` — Synthesizable RTL (Artix-7, vendor primitives isolated in wrappers).
  - `fpga/sim/` — `Verilator`/`cocotb` scoreboards, `Icarus` 4-state reset tests, `SymbiYosys` formal checks.

## 2. Hard Engineering Rules
1. **Never fabricate measurements:** Leave unrun toolchain, synthesis, or hardware numbers explicitly marked `PENDING` / `Pending Nucleo` / `PENDING_MEASUREMENT`.
2. **Never weaken gates to pass a red build:** Follow `docs/13-fpga-dsp-rtl-acceptance-standards.md`—Tier 1 (RTL vs. bit-accurate model) is **bit-exact (`0` tolerance)**; Tier 2 (bit-accurate model vs. `float64` intent) is derived bottom-up before coding. If Tier 2 fails, add bits or change topology.
3. **Never commit build artifacts:** Keep `build/`, `*.o`, `*.elf`, `*.disasm`, `host_test*`, and `__pycache__/` untracked (`.gitignore`).
4. **Always use feature branches & PRs:** Never push directly to `main`.
5. **Estimate CI runtime & shard proactively:** For any new or modified `rtl-tier1` (`fpga/sim/targets/*.mk`) or `rtl-formal` (`fpga/sim/*.sby`) target, estimate **fast-VM (~1×) to slow-VM (~2–2.5×)** GitHub runner runtime before opening a PR (`~50k–80k ns/s` Verilator/cocotb on slow runners):
   - **Tier-1 (`timeout-minutes: 30`):** If slow-VM runtime may exceed **~15–20 min**, proactively shard into parallel `fpga/sim/targets/<name>_a.mk`, `_b.mk`, … targets via cocotb `TESTCASE=` (verified disjoint and exhaustive).
   - **Formal (`timeout-minutes: 45`):** If unabstracted datapaths (multipliers, CRC trees, deep frame locks) risk >**20–25 min** on a slow VM, apply allowed control-plane abstractions (`docs/13-fpga-dsp-rtl-acceptance-standards.md` §8.1) or smaller `chparam` bounds up front.
   - **Wire CI targets immediately:** Add `fpga/sim/targets/*.mk` in the same PR as the RTL/testbench so CI runs and caches it on day 1.

## 3. Required Checks Before Opening a PR
- Run `python3 tools/check_params.py` (must print `PARAMS OK` and valid status counts).
- Run `python3 tools/export_json.py` if `params/*.yaml` changed (do not commit `build/`).
- If modifying `benchmarks/stm32h723-dsp/`, keep `host_test.c` passing (`COVERAGE OK`).

## 4. Handoff & Verification Rules
1. **Check live PRs & maintain the local handoff tracker (`handoff/README.md`):** Use `git worktree list --porcelain` to locate the worktree on `refs/heads/main`. Before issuing or checking in any external-agent handoff, check `gh pr list --state open` (live source of truth for open work), `handoff/README.md`, and `eco/BACKLOG.md` to ensure no overlap. Read and update `handoff/README.md` in that `main` worktree before dispatch and at every lifecycle transition (`DRAFTED` → `HANDED_OFF` → `IN_REVIEW` → `PR_OPEN` → `MERGED`), even when working on another branch. Keep tracker edits unstaged and new briefs untracked — **never** commit, push, or include handoff records in a PR unless the user explicitly requests publication (matching the `wmas-spec` convention). If no local `main` worktree is available, report the blocker before dispatch. (`eco/HANDOFF_TRACKER.md` is retained as legacy/historical context; do not edit it in feature PRs or open routine tracker-sync PRs.)
2. **Local handoff briefs (`handoff/`):** Store per-task briefs (`handoff/qwen-task-<N>-<slug>.md`, copied from `handoff/TEMPLATE.md`) beside `handoff/README.md` in the `refs/heads/main` worktree and keep them untracked unless the user explicitly requests publication. Verify each entry and link before dispatch.
3. **Required brief contents:** State the full public repo URL (`https://github.com/lldroid958/diy-aes67-mixer`), the pinned `origin/main` SHA, `main`-only dependencies (no unmerged branches or sibling tasks), exact assigned paths, protected layers, `# ASSUMPTION:` tagging for non-repo values, zero-fallback `params/*.yaml` loading, and exact verification commands.
4. **Local Qwen authoring:** Give each task a fresh detached worktree at the recorded `origin/main` commit. Qwen may edit only its assigned files, run native Python, Icarus, and other relevant local tools, and fix failures there. Qwen must leave changes uncommitted and unstaged, and report changed paths, commands run, outcomes, and omissions. No staging, commits, pushes, PRs, merges, or changes to other worktrees by Qwen.
5. **Integrator check-in:** Inspect tracked and untracked files, review the diff, and independently rerun relevant checks on the approved changes on a feature branch from `origin/main`. Run `python tools/check_params.py` and `python tools/verify.py check --level quick`, disclose failures or omissions in the PR, and remove the task worktree only after preserving all needed work. GitHub Actions owns full verification.
6. **Assumptions & zero fallbacks:** All non-repo estimates must be tagged `# ASSUMPTION:`, and `params/*.yaml` loaders must use zero silent fallbacks (`fallback_count == 0`).
7. **Protected layers:** Handoff tasks must never modify `spec/`, `params/`, `freeze/`, `reference/vectors/*.json`, or `fpga/golden/` without a formal ECO.

### Native Windows handoff

Use a trusted local session. A detached worktree separates edits but shares Git metadata and Windows account permissions. No container or custom tool server is required. For Icarus/OSS CAD Suite, prepend this repo's `build\cad\oss-cad-suite\{bin,lib}` directories to `$env:Path` in the dispatch shell only:

```powershell
$cad = "C:\Users\user1\Documents\diy-aes67-mixer\build\cad\oss-cad-suite"
$env:Path = "$cad\bin;$cad\lib;$env:Path"
```

Run the following from the `main` worktree after preparing the brief. Set `$brief` to its path and `$pin` to the full SHA recorded from the fetched `origin/main`. On Windows without a sandbox, headless `--approval-mode auto -p` disables `write_file`, `edit`, and `run_shell_command`; use `--approval-mode yolo` so Qwen can edit assigned files and run local Python/Icarus (the unsandboxed warning is expected and runs at the caller's privilege level).

```powershell
$task = Join-Path $env:TEMP ("diy-aes67-qwen-" + [guid]::NewGuid())
$instructions = Get-Content -Raw -LiteralPath $brief -ErrorAction Stop
git worktree add --detach $task $pin
if ($LASTEXITCODE) { throw 'Worktree creation failed' }
Push-Location -LiteralPath $task -ErrorAction Stop
try {
    $instructions | qwen --approval-mode yolo -p "Follow the supplied brief and leave edits uncommitted."
    if ($LASTEXITCODE) { Write-Warning "Review incomplete Qwen run in $task" }
    git status --short --untracked-files=all
    git diff
} finally {
    Pop-Location
}
```

For interactive work, use `qwen --approval-mode auto-edit` inside the task worktree, supply the brief in the session, and review shell requests. Inspect new files separately because `git diff` omits untracked files. Keep the brief and tracker outside the task worktree.

## 5. FPGA verification contract

Before RTL work, run `python tools/verify.py list`, identify the owners and
related shards in the registry and read their assertions, assumptions,
parameters, covers and ledger entries. Preserve coverage.

Before feature pushes run `python tools/check_params.py` and
`python tools/verify.py check --level quick` in the pinned Windows environment
(`build\verify-env\Scripts\python.exe` when present).
Use `git config --local core.hooksPath .githooks` after checking existing hooks;
when `.githooks` is enabled, `git push` runs both checks automatically in
`build/verify-env` (resolving `build/verify-env` and `build/cad/oss-cad-suite`
from the primary repo root when pushing from a linked worktree), so you do not
need to rerun them manually right before pushing unless debugging.
Quick runs unit tests and preflight only. Do not run a full matrix locally
before a commit or push. Shared tooling edits need no local Verilator bridge.
Use a specific local formal or Icarus target when debugging it.

Use GCP `cocotb-with-verilator` in `us-central1-f` only for targeted Verilator
authoring. Run `python tools/gcp_verify.py rtl:<shard>` for one committed
shard. Set a two-hour shutdown timer immediately after start and stop the VM
in a finally block even on failure. Never sweep the VM. A manual affected
run is allowed only for RTL/testbench-only changes, with a known base,
no SHARED_DEPS and a verified selection of just the intended Verilator
targets. See docs/18-verification-toolchain.md for replay and push rules.

Fallback PowerShell wrapper (only if `tools/gcp_verify.py` is unavailable or bypassed):

```powershell
gcloud compute instances start cocotb-with-verilator --zone=us-central1-f
if ($?) {
  try {
    gcloud compute ssh cocotb-with-verilator --zone=us-central1-f --command="sudo shutdown -h +120"
    gcloud compute ssh cocotb-with-verilator --zone=us-central1-f --command="source ~/cocotb-env/bin/activate && cd ~/diy-aes67-mixer && python tools/verify.py check rtl:<shard>"
  } finally {
    gcloud compute instances stop cocotb-with-verilator --zone=us-central1-f
  }
}
```

Open a feature or draft PR. GitHub Actions runs every simulation and formal
job on PRs. Inspect each task, trace, skipped target and performance
warning. Require green checks and proof-input review before merging.
Include the exact command, revision,
seed, actual outcomes, omitted tests and reasons in the PR. Explain every
assumption, parameter, depth, timeout, engine and abstraction change with
its source, evidence and coverage implications.

Never suppress an undriven signal with setundef, weaken assertions,
add unjustified assumptions, silently reduce parameters, raise timeouts
as a first response, or treat abstract or bounded results as stronger
guarantees. UNKNOWN, TIMEOUT, ERROR and SKIPPED establish no proof.
Changes to proof inputs require a ledger diff and reviewer sign-off.

## Token-efficient CI monitoring

- Poll every 60 seconds for the first 3 minutes.
- After 3 minutes, poll every 180 seconds until completion.
- Implement polling within a single shell script, avoiding
  repeated model invocations.
- Use the longest practical tool wait duration.
- Redirect verbose output to a local log file.
- Return control to the model only upon failure, completion,
  timeout, or an actionable change.
- Avoid redundant progress updates.
- Automatically resume investigation when CI completes.

Run `powershell -NoProfile -File tools/watch-ci.ps1 -Pr 123` with the
actual PR number. The script owns all polling and logs to `build/`.
After it exits, inspect the reported checks and log per section 5.
