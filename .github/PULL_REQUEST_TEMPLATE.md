## Summary
<Concise description of what this PR changes and why.>

## Related Gap / Milestone
- Gap / ECO: `GAP-XX` / `ECO-XXXX` (see `eco/BACKLOG.md`)
- Milestone: `M1` / `M2` / `M3A` / `M3B` / `M4`

## Checklist
- [ ] Updated `params/*.yaml` if any numerical spec changed, and ran `python3 tools/check_params.py`
- [ ] Updated relevant `spec/sections/*.md` and `docs/*.md`
- [ ] If touching `fpga/rtl/`, `fpga/golden/` was **not** weakened (Tier 1 bit-exact, Tier 2 derived bottom-up)
- [ ] No temporary build artifacts (`*.o`, `*.elf`, `host_test*`, `build/`) committed

## FPGA verification (when applicable)
- [ ] Record revision, seed, parameter check, quick preflight and targeted commands with outcomes. Identify omitted tests, failures and reasons.
- [ ] Link full PR simulation and formal results. Review traces, skips and performance warnings before merge.
- [ ] Explain every proof input change, link the strength ledger diff and obtain reviewer sign-off before merge.
