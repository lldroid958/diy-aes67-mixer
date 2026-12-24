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
The exact width warning inventory is version specific and subject to review.
Use Icarus reset benches for X semantics.

The PCIe observer uses PCIE_INSERT_PROPERTIES only in SBY. The native
frontend rejects bind. Both ready inputs now come from the interface.
M3A and PCIe environment variables are explicitly anyseq. Native SMT
memories avoid unused mux branches after mapping non-power-of-two arrays.
No change to proof depths, reset constraints, or assertions.

## Running checks

Use `python tools/verify.py check --changed` from a feature branch.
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
    python tools/verify.py check --changed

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
simulated failure times. Use a Linux worker for the Verilator shards.
