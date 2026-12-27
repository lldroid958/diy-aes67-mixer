# ECO-007 Extended console channel addresses

- Status PROPOSED
- Date 2026-12-28
- Related gap GAP-20
- Affected files include dsp_fpga_lower, mixer_fpga_top and their interop tests.

## Context

The locked system has 32 strips and 32 buses. ECO-006 ordinary descriptors
encode only four bits apiece for source and channel. A configuration that
silently truncates these fields could change another user's route.

## Proposed wire change

Read register 0x8E before selecting DFL_TARGET_CONSOLE_WIDE. Bit 0 advertises
five-bit ordinary indices and bits 15 through 8 give the first descriptor
word address. Remaining bits read zero. A zero response or failed read does
not authorize wide addresses. Check TOP_CAPS for physical counts and
TOP_PDC_CAPS for bank depth. Do not infer wide support from counts alone.

For ordinary operations 1 through 6, bit 26 of the high word carries bit 4
of the channel or destination. For ROUTE_WE bit 27 carries source bit 4.
Low fields and stage codes stay unchanged. Opcode 7 retains its existing
one-shot and insert fields. Legacy lowering rejects indices above 15.
The receiver suppresses writes and commits that would truncate an index.

## Verification and impact

No change to locked dimensions, leaf datapaths or proof inputs. Host tests
check old-target rejection, a 32 boundary and a packed 31 to 17 route.
The Icarus test sends a real CRC-framed write at base 7 to a 32 by 32 top and
checks active gain for 31 to 17 and absence of an alias at 15 to 1. The
smaller top verifies base 4 via SPI. Insert and PDC addressing retain ECO-006
limits. Hardware use and synthesis timing are pending review and measurement.
