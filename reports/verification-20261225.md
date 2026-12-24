# Verification follow-up, 25 December 2026

## Results before the change to PR-only matrix execution

Local Debian 12 x86-64 under QEMU software emulation passed
`python tools/verify_config.py` and `python tools/check_params.py`.
Run 1798121775790209632 used `python -u tools/verify.py check --changed`
on 8e042ef against bfd951e, seed 1. The runner selected all 34 jobs.

- PASS for atomic_ctrl_regbank and gate_b1_wrapper.
- TIMEOUT for cascade, comp, crossbar_a, crossbar_b, crossbar_small,
  crossbar_wd_a, crossbar_wd_b and hb. No limits changed.
- ERROR for channel_meter_and_hit_det. The suite's vvp wrapper set
  PYTHONHOME to the CAD installation and Python could not import encodings.
  The Linux-only SIM_CMD_PREFIX preserves the suite loader and removes
  the two Python overrides. A Git Bash fixture verified argument handling,
  loader path and both removed exports. Linux execution is pending PR CI.
- Stopped during lvds_expansion_link when the user moved full verification
  to Actions. No result for that job or the remaining 22 targets. The
  partial evidence archive remains local under build/verification.
  Shut down and removed the portable emulator, disks, installer, seed,
  private key and guest package downloads. Kept the native Windows
  verification environment required for quick checks, Icarus and formal.

Windows seed 1 runs used `python tools/verify.py check formal:<name>`.
On 139399d, meter, LVDS, PTP, SPI, crossbar and failover timed out.
The other eight targets passed. On bb827b9, the 13-target follow-up
excluding LVDS passed nine targets and timed out on PTP, SPI, failover
and biquad. These runs overlapped with emulation. Different outcomes for
crossbar and biquad require independent timing evidence. The meter and
LVDS solver comparisons are in the previous report. No aggregate pass.

## Workflow checks

The revised hook rejected main updates and deletion, dirty files and a
failed check in a temporary Git repository. A clean feature ref invoked
only the parameter and quick commands. The smoke test used a stub Python
command to inspect invocation and failure propagation. The runner tests
exercise VM selection and shutdown with mocked start, timer, copy and SSH.
No GCP instance was needed for a shared tooling change. No push, live
workflow run, status check or merge is claimed.

On bb827b9 with the workflow changes applied, `python tools/check_params.py`
returned PARAMS OK (11/4/6/0). `python tools/verify.py check --level quick`
returned QUICK_ONLY, run 1798138099622299900, default seed 1. All 25 unit
tests passed in 215.953 s and all 34 target preflights passed. Actual
simulation and formal tasks are deliberately marked SKIPPED at this level.

## Follow-up evidence

See [task-specific solver comparisons](formal-20261225.md) for the PTP,
SPI and failover reruns in d25650f. The strength and experimental-engine
tests passed. Registry validation counted 20 simulation and 14 formal
targets. The parameter check returned PARAMS OK.

On ece7df8, `python tools/verify.py check formal:biquad_cascade_5band`,
seed 1, run 1798138618695472000 passed BMC in 267.25 s through step 23
and cover in 24.61 s through witness step 9. No configuration changed.
The previous timeout is retained. CI timing and reviewer approval remain
open. The local Verilator crossbar object directory was also removed.

## PR 75 runner compatibility

[Run 51650502769](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51650502769)
on afc1fb4 failed during Python setup in both FPGA matrices. Ubuntu 26.04
lacked the requested x64 CPython 3.12.10 build. Missing artifact errors
followed because no FPGA task ran. The Actions Python release manifest
lists python-3.12.10-linux-24.04-x64.tar.gz. Pin both FPGA runners to
Ubuntu 24.04 and test the workflow configuration. Keep the tool versions,
matrix sizes, artifact requirements, timeouts and proof inputs unchanged.

## Full PR run after the runner fix

[Run 51651504312](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51651504312)
tested the GitHub merge commit 4ec3bc4 for head cc3e4e2. All 40 checks
passed. The 34 target artifacts show seed 1, 20 passing simulation tasks
with 268 XML cases and no failures or skips, 13 BMC passes, seven proof
passes and 14 cover passes. Performance baselines are still pending.
The 32-channel M3A simulation took 1130.86 s inside a 19 min 39 s job.
Earlier uncached runs also passed on main in jobs
[159261790112](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51532431761/job/159261790112)
and [158921443661](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51430341318/job/158921443661).
