# PCIe RX discard contract and regression

On an accepted RX word, a sequence change with a nonempty partial block
abandons the old block. Raise dma_rx_discard for that transfer and stage
the arriving word at index zero. The incoming sequence's eligibility is
irrelevant until its own block completes. A same-sequence final word
outside the commit window also raises discard. Those are the only two
events. Consecutive drops may keep the output high on consecutive cycles.
Reset clears the pulse. No host protocol or frozen numerical model changed.

## Reproduction

Icarus against 78a0c57 with the new test cases, one channel, eight words
per block. Each row starts after eight input samples. Sequence 0 is
eligible and sequence 4 is outside the window. Both address slot zero.

Restart word | Replacement | Old pulse | Fixed pulse
---|---|---|---
4 | 0 | absent | present
4 | 4 | absent | present
8 | 0 | absent | present
8 | 4 | present | present

Production geometry also failed on words 4 and 8 for both replacements
and on word 256 for the eligible replacement. The original no-sample
restart case remains. Both geometries passed after the change with zero
errors. The test checks pulse count, no premature slot publication,
the replacement's first word, all committed words and a distinct second
discard for a complete rejected replacement.

Run from the repository root. Repeat without the -P argument for 32 channels.

    iverilog -g2012 -Ptb_pcie_insert_reset.NC1=1 -o build/pcie-test.vvp fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv
    vvp build/pcie-test.vvp

The pcie_insert recipe requires both PASS markers and the existing
Verilator scoreboard. Only Icarus and RTL preflight ran locally for
simulation. The unchanged Verilator scoreboard runs in PR CI.

## Proof scope

The previous a_disc_det assertion only checked the final word position
against the arriving sequence's window. Its replacement checks exact
equivalence to the prior accepted restart or completed rejection.
Two additional assertions check that restart retains word count one,
adopts the new sequence and preserves slot metadata. Five new covers
distinguish all four restart cases and complete rejection. Both tasks
elaborated 73 assertions, two assumptions and 17 covers. No assumption,
engine, bound, parameter, timeout or abstraction changed. Review the
RTL and observer hashes and property diff in tools/verification/strength.json.

# ASSUMPTION: The prior PCIe simulation took 165.75 seconds in Actions
run 51651504312. Including the extra short Icarus pass, allow roughly
3–8 minutes at 1–2.5x before setup, below the sharding threshold.

Windows run 1798156533117748300 on 78a0c57 plus this change used
`python tools/verify.py check formal:pcie_insert_wrapper` with seed 1.
BMC passed depth 56 through step 55 in 324.52 seconds. Cover passed
depth 64 in 308.78 seconds with all 17 covers reached by step 35.
The four restart witnesses occurred at steps 6, 10 and 11. Complete
rejection was observed at step 11. This is bounded control evidence.
`python tools/verify.py preflight rtl:pcie_insert` and
`python tools/check_params.py` passed (11/4/6/0).
