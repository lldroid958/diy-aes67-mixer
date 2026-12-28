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

## Proposed frame patch controls

DESC_CAPS bit 3 enables SURF patch controls. Register 0x8F then returns
local, AES67, PCIe and LVDS slot counts in ascending byte order. Firmware
rejects a zero or over-32 count. This protocol describes synchronous audio
slots, independent of stream discovery, clock recovery and packet setup.

PARAM_SET uses a zero band, one-based resource index and a routing word
with a zero high half, port in bits 15 through 8 and one-based slot in the
low byte. Ports 0 through 3 follow register order. All flags are zero
unless specified below.

- 0x0501 assigns a strip input. Word zero mutes it.
- 0x0502 assigns a matrix to a local backup slot, or a protected local
  output to an external slot. The destination owns the assignment. Flag
  bit 0 removes that assignment, leaving other fanout legs intact. Insert
  destinations require the separate loop-guarded insert path and are
  rejected here.
- 0x0504 chooses pre-DSP (0) or post-DSP (1) across sends from a strip.
  Pre is sampled after the pre-insert, before EQ. Its copy travels with
  the processed frame through post-insert backpressure. The chain may
  omit delay under ECO-005, retaining the setting for reinsertion.
- Crosspoint gains use ROUTE_SET with the Q2.30 gain word. A single
  PARAM_SET lacks the second crosspoint coordinate.

Extended opcode 7, subtype 7, kind 3 uses bit 13 clear for strip delay and
set for patch. Map bits 16 through 14 select strip input, local backup,
AES67, PCIe, LVDS or pre-send in that order, starting at zero. Bits 12
through 8 select the zero-based destination. The low word holds a zero-based
selector, 255 for silence or 256 to restore board ownership. Input selectors
concatenate the four source groups. Pre-send uses one for pre and zero for
post. At reset the board owns all selectors and sends are post. Board
integration must supply the metadata defaults including the first 16 local
inputs and silence on the remaining strips.

The FPGA publishes the replayed map on the next local frame tick. A scene
diff that exceeds one bank is rejected before mutation. ACTIVE_EPOCH
confirms bank selection. It does not certify an audible transition, an
individual coefficient latch or a completed crossfade. End-to-end transport
clocking, utilization and timing remain PENDING_MEASUREMENT.
