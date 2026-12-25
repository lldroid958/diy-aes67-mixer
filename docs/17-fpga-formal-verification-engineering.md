# Formal engineering and verification strength ledger

Before solving, compare each task's elaborated Yosys $check cells with
tools/verification/elaborated.json. The expected assert, assume and cover
counts are exact per target and task. Inspect properties.txt and counts.json
for each affected task, explain additions and removals, and request review
alongside the proof ledger. Never regenerate the baseline on a failing run.
Equal counts alone cannot establish semantic equivalence.

Review this table together with tools/verification/strength.json (exact
source inventory including disabled branches and input digests) and the
matching registry tasks (actual chparam, engines, depths, timeouts).
The inventory is textual. Only elaborated cells and task results establish
active coverage. A changed input blocks planning until reviewers can inspect a
regenerated snapshot alongside the diff. Generate from the root with

    python -c "import json,pathlib; from tools import ci_plan as c; from tools.verification_lib.strength import snapshot,LEDGER; r=pathlib.Path.cwd(); pathlib.Path(LEDGER).write_text(json.dumps(snapshot(r,c.discover_formal_targets(r)),indent=2)+'\n')"

BMC establishes safety only through its configured horizon. Prove requires
base and induction success for an invariant. Cover requires witnesses for
every active cover and proves no safety claim. No row certifies reachability
until the corresponding traces exist. Except as stated the reset constraint
models two startup clocks, allowing later resets. Index constraints restrict
proofs to legal commands. A producer must keep its payload stable under
backpressure. None of these constraints proves the upstream implementation.
All depths are inherited candidate windows. Check the events below against
actual witness steps before shrinking parameters or changing a window.

Target | Property, critical event and depth rationale | Assumption source and limit
---|---|---
atomic_ctrl_regbank | Write shadow, arm, cross a frame boundary, observe epoch and conflict | Startup only, reduced address space
channel_meter_and_hit_det | Clip, clear, hit and refire after refractory interval | First-cycle reset, reduced sample and counter widths
compressor_core | Accept, stall, drain, bypass freeze and parameter swap | No startup constraint, past guards, no numeric equivalence
halfband_fir | Shift, sequence pairs, hold output and change mode when idle | Single channel and legal tap address per coefficient interface, no general MAC proof
lvds_expansion_link | Complete frames, acquire lock, inject error and recover | TX producer hold, reduced framing, no physical link claim
m3a_pilot_top | Fill pipeline and stall, release and commit at frame boundaries | Valid block/channel and dirty-before-commit configuration protocol, abstract EQ arithmetic and leaf logic, no numerical claim
pcie_insert_wrapper | Fill dry delay, miss a block, fade and recover with stalls. Restart RX on beats 4 and 8 inside and outside the commit window | Input hold, one channel, reduced fade, no DMA host correctness
ptp_vcxo_pi_servo | Update, blank, lock and reach both rails | Active-low startup, operating gains only in BMC, free cover gains cannot demonstrate operating-gain reachability
spi_ctrl_bridge | Receive bytes, CRC, deselect and replay | COVER_FAST constrains clock and select and shortens payload only for covers, no full-size timing claim
svf_tpt_band | Shadow writes, pending commit, consumption and stalled output | Startup, no floating-point equivalence
tdm8_i2s_framer | Observe successive frames, underrun and overrun | Initial active-low reset and stalled TX hold, reduced slots and divider
tdm_crossbar_router | MAC traversal, commit during traffic, ramp and drain | Legal source/destination selectors, small matrix
unit_failover_crossfader | Expire heartbeat, fade, recover and interrupt recovery | Reduced hold and heartbeat intervals, no analogue continuity claim

## Decomposition and experiments

Prove arithmetic and state invariants locally. At integration retain reset,
wiring, ordering, handshake and commit assertions. Before assuming a leaf
guarantee require its proof at matching parameters, environment and horizon.
A bounded result cannot discharge an unbounded obligation. Replay abstract
witnesses on concrete logic before treating them as system coverage.

Try ABC bmc3 for small control BMC, PDR or SMT induction for sequential
control, SMTBMC for arithmetic and reachability. Compare actual runs before
changing engines. For large cones isolate the contract first.

Run python tools/experiment.py for an isolated 64-step PTP BMC, optionally
with --engine "abc bmc3". Both products become arbitrary on every cycle.
Only downstream properties are tested. The concrete target retains both
multiplications and wiring. Independent arithmetic validation remains a
Tier-1 obligation. Never use this experiment for a cache stamp or cover.

## Integration of main bfd951e

PR 68 added the 14th formal target. The biquad control harness keeps its
two-channel independence and five-band sequencing checks. The two-clock
startup and legal channel/band assumptions model valid host and stream
indices. Arbitrary symbolic arithmetic results isolate commit, saturation
flag, sequencing and stall logic. BMC remains bounded at 24 steps. The
32-step cover window admits multi-band processing, stalls and commits.
Neither proves numeric equivalence. The inherited M3A sequencer stand-in
remains a separate integration boundary. Its original frontend rationale
predates PR 68, which made the real leaf parseable.

Use frontend memory lowering and SMTBMC Bitwuzla for the biquad. The
preflight inspects the elaborated check cells before solving. Counts and
property dumps are retained per task alongside the staged Yosys script.
