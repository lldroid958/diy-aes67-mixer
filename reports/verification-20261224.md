# Windows verification, 2026-12-24

M1 on 0d50f74 plus registry changes. Python 3.14.4.
- python tools/verify.py validate reported 20 rtl and 13 formal.
- python tools/verify.py list emitted 33 lines.
- python -m unittest tools.test_ci_plan tools.test_verify passed 12 tests in 43.199 s.
- python tools/check_params.py printed PARAMS OK, statuses 11 locked, 4 pending decision, 6 pending measurement, 0 validated.

No HDL or CI claim follows from these tests.
