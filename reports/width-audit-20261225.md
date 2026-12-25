# RTL width audit

On main 8fa9e2d the policy contained 213 width exceptions (126 expand,
87 truncate). With the pinned Windows Verilator and -Wall the original
sources produced 124 expand and 87 truncate diagnostics. Two additional
atomic register address checks in the inventory were stale. All 213
exceptions are removed. Replaying the variants after sizing changes
yielded zero width warnings.

## Sizing decisions

- Compare unsigned addresses and counters at the 32-bit parameter width.
  Truncating the limit would turn a power-of-two channel count into zero.
  Preserve each destination width for last-index constants and thresholds.
- Keep signed ramp operands and divisors at RW, and sign-extend the gain
  before the wide arithmetic shift and remainder subtraction. Compressor
  integer conversions occur after the wide shifts. Meter decay retains
  the upper DATA_W bits after the Q0.16 shift.
- Keep UART indexing inside its existing bit < 8 branch. Preserve the
  low address bits, low response byte and modulo-24-bit BIST output in
  the Gate B1 wrapper. Widen bounds checks before addition.
- No SBY, assertion, assumption, cover, parameter override, engine,
  timeout, tolerance or golden reference changed. Only RTL input hashes
  changed in the strength ledger. Reviewer sign-off remains required.

## Lint policy and local evidence

The original and edited -Wall runs matched exactly on all 221 non-width
diagnostics across variants. These comprise 104 unused parameters, 96
unused signals or bit ranges, ten empty named pins, six similar names,
three declaration initializers with procedural assignments and three
blocking assignments to the TDM next-frame temporary. These existing
diagnostics remain visible as 74 distinct exceptions across targets.
No category is disabled. New or stale occurrences fail.

With these edits, python -m unittest tools.test_verify.WidthLintTests
passed both tests. python tools/verify.py check rtl:gate_b1_wrapper and
python tools/verify.py check rtl:tdm8_i2s_framer passed on Windows,
seed 1. A diagnostic collection run using duplicate -Wall flags crashed
Verilator on m3a_32ch. The production command with one -Wall passed
python tools/verify.py preflight rtl:m3a_32ch. Full simulation and formal
execution belong to the PR workflow.
