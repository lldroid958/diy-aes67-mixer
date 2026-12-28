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

## Integrated SURF capability extension

Bit 1 of DESC_CAPS advertises full-stage bypass masks under EXT sub-opcode
7. Bits 7 through 6 of the high descriptor select EQ (0), compressor (1)
or insert (2). The low word is a channel bitset. The stage field follows
ECO-006. Bypass is ORed with external controls. A zero bit cannot override
a hardware bypass request. Matrix supports insert only. A controller must
not emit this sub-opcode unless the capability bit is set.

After a coordinated reset, probe TOP_CAPS, TOP_PDC_CAPS and DESC_CAPS.
Reject a depth mismatch and unsupported ABI. Use the reported base even
when odd. Software resets alone cannot reconstruct DSP coefficients or
routes retained by a running FPGA. The first image clears unused
descriptors but does not reset leaf state. Recovery from an uncoordinated
reset requires reinitializing the devices together.

## Strip alignment delay

DESC_CAPS bit 2 signals a separate strip alignment instance. In sub-opcode 7
kind 3, bits 12 through 8 give the zero-based strip, stage must be zero, and
the low word gives the manual delay in samples. The limit is the locked
delay.manual_samples metadata maximum. SURF ID 0x0401 uses one-based strip
indices and the standard fixed-point scale. Non-integral values are rejected.

The production flow enables this block after compression and before the
post-DSP insert. It reuses pdc_delay_and_ping with automatic compensation
and ping disabled. The output slot is reserved from input acceptance until
the post-insert handshake. The existing dual-tap crossfade and clamp rules
apply. No extra sample of delay is requested at zero. The default standalone
engine retains its original pipeline when STRIP_DELAY_ENABLE is zero.

This adds a second alignment memory and pipeline to the production flow.
Physical capacity and timing are PENDING_MEASUREMENT. Review synthesis
utilization, RAM inference and sample throughput before enabling on hardware.
