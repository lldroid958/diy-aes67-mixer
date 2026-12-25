# Verification workflow

From the repository root run `python tools/verify.py validate` and
`python tools/verify.py list`. Both check the entire registry before
returning. The registry uses JSON syntax within YAML to keep planning
independent of third-party packages. Update entries alongside recipes.
Related targets share RTL dependencies, including integration dependencies.
Job ceilings come from CI. Task limits come from SBY options.

Run `python -m unittest tools.test_ci_plan tools.test_verify` before review.
Registry validation establishes configuration consistency only.

## Preflight

Set PATH to include the OSS CAD Suite bin and lib directories and on
Windows set VERILATOR_ROOT to its share/verilator directory. Run
`python tools/verify.py preflight` or append a single listed ID.
Inspect build/verify/<suite>_<name> for per-variant lint and staged
Yosys scripts and logs. No solver runs here. Structural checks bracket
preparation. Conversion and setundef are forbidden in user scripts.
Verilator preflight uses -Wall. Every WIDTH-family warning fails, even
if added to the exception list. Other existing diagnostics must match
target, variant, category, path, message, trimmed source line and count.
Stale entries fail too. When a warning is fixed, remove the corresponding
entry in tools/verification/policies.yaml. Inspect the original log for
line and column details. Do not regenerate exceptions from a failing run.
Use Icarus reset benches for X semantics.

The PCIe observer uses PCIE_INSERT_PROPERTIES only in SBY. The native
frontend rejects bind. Both ready inputs now come from the interface.
M3A and PCIe environment variables are explicitly anyseq. Native SMT
memories avoid unused mux branches after mapping non-power-of-two arrays.
No change to proof depths, reset constraints, or assertions.

## Running checks

Before a feature push use `python tools/check_params.py` and
`python tools/verify.py check --level quick`. This runs the planner and
runner tests and preflights all targets. SKIPPED describes unexecuted
tasks. QUICK_ONLY means preflight succeeded. Never claim a simulation
or formal pass from this result. Do not run a local matrix before a
commit or push, including when SHARED_DEPS changes.

For scoped work, `python tools/verify.py check --changed` uses Git dependencies.
The comparison uses origin/main plus tracked and untracked working changes.
Use --base to compare stacked branches. Missing base selects all targets.
Quick adds unit tests and preflight only, standard runs selected tasks,
and --level full forbids selectors. Use rtl:crossbar for the entire group
or a listed shard to replay one configuration. For example run
`python tools/verify.py check rtl:ptp_vcxo_servo --seed 7`.
Run `python tools/verify.py report` to print the latest completed run.
Each invocation retains its own configurations, logs and SBY workspaces
in build/verification. Run one invocation at a time per checkout because
existing simulation recipes share build outputs. Use separate worktrees
for parallel jobs. Native Windows executes Icarus recipes directly to avoid
MSYS pipe crashes. Use Linux for the cocotb build until native validation.

## Pinned worker setup

On a clean Linux x64 laptop, WSL distribution or existing cloud VM,
use the Python version recorded in tools/verification/toolchain.yaml.

    python -m venv build/verify-env
    . build/verify-env/bin/activate
    python tools/verify_config.py install
    export PATH="$VIRTUAL_ENV/bin:$PWD/build/cad/oss-cad-suite/bin:$PATH"
    python tools/verify_config.py
    python tools/verify.py check --level quick

On Windows activate build/verify-env/Scripts/Activate.ps1, install as
above and use the Windows paths in Preflight. The installer verifies
the release digest before extraction. Do not put suite Python ahead of
the cocotb environment. The native Python version and all HDL versions
are checked before standard execution. CI invokes the same runner and
uploads build/verification on uncached jobs, including failures.

Results retain each task's own status. TIMEOUT includes external resource
limits. UNKNOWN remains inconclusive. A missing status is ERROR. The
maximum logged solver step is progress only. RSS samples sum the process
tree roughly every 50 ms and can double count shared pages or miss spikes.
History compares the same hash, platform, versions and seed against the
first three successful samples. Two consecutive severe excursions fail
the performance gate independently of functional status. Thresholds in
policies.yaml are provisional. Do not size a VM from a single sample.

## Native Windows limitations and replay

The pinned Windows cocotb wheel provides Icarus VPI but lacks the
Verilator bridge. A standard selection needing the missing library fails
environment preflight and records the affected IDs. On this worker run
python tools/verify.py check rtl:channel_meter_and_hit_det --seed 7
to exercise both Icarus configurations. Run python tools/replay_meter_mutation.py
to repeat the ready defect in an isolated build directory. Each trial
requires the specified reset assertion, a failing XML case and matching
simulated failure times. On Linux, the pinned suite's vvp wrapper sets
PYTHONHOME and PYTHONEXECUTABLE for its bundled interpreter. The cocotb
launcher drops these two exports in memory and retains its loader and args.

## On-demand authoring worker

Use the configured GCP project and authenticated Google Cloud SDK on PATH.
From a clean feature commit run, for example, `python tools/gcp_verify.py rtl:crossbar_b`
only while developing or debugging that shard. The helper sends the committed
HEAD and its reachable history as a Git bundle to cocotb-with-verilator
in us-central1-f. It requires ~/cocotb-env and the pinned CAD tools on
the worker. It reuses ~/mixer-authoring and ccache, rejects group aliases
and non-Verilator targets, schedules shutdown after 120 minutes and stops
the instance immediately after the command, including on failure.
Check the active project first. If interrupted confirm the instance is
TERMINATED. Stop it with
`gcloud compute instances stop cocotb-with-verilator --zone=us-central1-f`.

For manual replay start the same instance, immediately run
`sudo shutdown -h +120` over SSH, activate ~/cocotb-env and check the
worker revision. Use one registered shard or TESTCASE for one case.
Recipe TESTCASE assignments take precedence over environment values.
Check the actual XML before reporting coverage. Stop in a finally block.
Only use --changed on that VM if all edits are RTL/testbench files,
the comparison base exists and the selected jobs are exclusively intended
Verilator targets. Never use it for shared changes, a missing base,
all Verilator targets or the full suite. Prefer the single-target helper.

## Push and merge

Enable .githooks after inspecting existing hooks. The hook rejects main,
dirty or mismatched revisions and failed quick checks. A feature push
does not need the Verilator VPI bridge. If a legacy hook still aborts
solely for missing cocotbvpi_verilator, first verify clean HEAD, the
feature destination, parameters and quick results. Only then use
`git push --no-verify origin HEAD:refs/heads/<feature>` and disclose it.
Never bypass failed tests, proof review or main protection.

PRs including drafts schedule all registered RTL and formal jobs and
bypass pass-stamp restores. Successful jobs save stamps. GitHub Actions
manages .ci-cache. Run `powershell -NoProfile -File tools/watch-ci.ps1 -Pr 75`
with the current PR number. Leave the script running until it returns.
It checks immediately, every minute through minute three and every three
minutes thereafter. It writes snapshots to build/ci-<PR>-<PID>.log.
Exit 124 means timeout. On failure inspect the reported check and
`gh run view <run-id> --log-failed`. On completion verify the head SHA,
skips, artifacts and required reviews. Require green checks on the latest
revision and reviewer approval before merging into main.
