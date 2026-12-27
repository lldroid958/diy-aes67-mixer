# Production console implementation

Utilization and timing remain **PENDING_MEASUREMENT**. The Windows authoring
host could generate commands but had no Vivado executable on PATH.

From the repository root in a Vivado shell with Python and PyYAML, run

    python tools/synth_console.py --dry-run
    python tools/synth_console.py
    python tools/synth_console.py --bringup

Use --upgrade on either run to evaluate the alternate part. Keep the initial
part results even if strict checks fail. Record the revision, Vivado version,
command and exit status alongside the tagged build/syn reports. Inspect
hierarchical utilization for optimized-away paths, routed setup and hold
slack, unconstrained endpoints, clock interactions, CDC, DRC and the GAP-02
upgrade trigger before recording dated evidence in reports/.

The wrapper reads console dimensions and rates from params/system.yaml and
device and speed grade from params/fpga_and_latency.yaml. It uses the strict
out-of-context flow in synth_mixer_top.tcl with its existing transport, main
and delay settings. The current top ties local frame slots to strip count.
This exercise does not validate board pins, physical TDM framing, simultaneous
transport capacity or complete patch connectivity. Re-run after patching
changes and check that each intended audio path survives synthesis.
