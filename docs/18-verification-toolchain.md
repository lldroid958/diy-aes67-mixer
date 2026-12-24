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
