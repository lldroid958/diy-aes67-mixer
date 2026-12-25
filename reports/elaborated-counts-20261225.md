# Formal count baseline

The 34 task inventories in tools/verification/elaborated.json come from
the preflight counts.json artifacts of [run 51691675704](https://github.com/lldroid958/diy-aes67-mixer/actions/runs/51691675704)
on the merge candidate for PR 75. The baseline retains distinct counts
for different configurations, including the SPI cover assumptions.

On 8fa9e2d with this change, python -m unittest tools.test_verify.PreflightTests
passed five tests covering partial losses, assumption growth, invalid and
missing entries, structural checks and undriven signals. The pinned Windows
command python tools/verify.py preflight formal:spi_ctrl_bridge passed.
These are preflight results. CI owns simulation and solver execution.
