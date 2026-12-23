# Formal & Tier-1 CI Bring-Up Audit (PR #55 & PR #64)

Forensic log of the root causes, exact failure signatures, fixes, and CI outcomes encountered while wiring PRs #41–#52 (and PR #57 / PR #59) into GitHub Actions CI. Canonical policy and ongoing troubleshooting rules live in [`docs/13-fpga-dsp-rtl-acceptance-standards.md` §8](../docs/13-fpga-dsp-rtl-acceptance-standards.md).

## Summary Matrix

| Target | Failure Signature | Root Cause | Fix & Commit | Observed CI Status |
|---|---|---|---|---|
| `m3a_pilot_top.sby` | `Module '\m3a_pilot_top' ... is not part of the design` (PR #53); `Latch inferred for signal ...compressor_core.d_abs` (`3b8bea8` prev); `bmc` timeout at 300s/600s; `a_rt_align` FAIL step 17; `c_reset_abort` unreached | Missing `always_comb` defaults in `compressor_core.sv`; submodules read without `-formal -DM3A_TOP_FORMAL` so 56-bit math entered Z3; missing `memory_map` + `opt -fast`; `f_rt_expect` sampled live `rt_target` instead of `$past(rt_target)` on b2b commit; `c_reset_abort` nested inside `!rst` | PR #55 (`3b8bea8`, `7c18b38`, `cce0fa7`, `8739510`, `f55db12`, merged `8880128`) | **PASS** (run `51365687427`, `14m8s`) |
| `ptp_vcxo_pi_servo.sby` | `bmc` FAIL step 1 on `assert (!(sat_hi_q && sat_lo_q))` (`51315112195`); latent `slew` FAIL when `max_step_lsb==0`; `bmc` slow with free gains; `cover` unreachable at depth `48` with pinned gains | Unguarded assertion hit unconstrained pre-reset initial state; `max_step_lsb==0` disables slew limiting in RTL; free `kp_q`/`ki_q` made multiplies non-constant in BMC while pinned `ki=966` needs ~530 steps to reach DAC rails | PR #64 (`589d1b9`, `701a3d9`, `c7f2735`): `if (f_pv)` guard, `if (f_p_step != 16'd0)` guard, task-scoped `-DPTP_BMC_OPERATING_GAINS` (`bmc` pinned + `timeout 1200`, `cover` free + `depth 48`) | **PASS** (run `51365687427`, `8m31s`) |
| `tdm8_i2s_framer.sby` | `bmc` FAIL step 3 on lines 60–64 (`assert(^... !== 1'bx)`) (`51353166512`); `cover` PASS in 45s | `!== 1'bx` is false-by-construction in 2-state SMT formal (Yosys/smtbmc) | PR #64 (`4b74e32`): removed the 5 `!== 1'bx` asserts; X-prop remains gated by `tb_tdm8_i2s_framer.sv` | **PASS** (run `51365687427`, `1m36s`) |
| `lvds_expansion_link.sby` | `prove` PASS; `bmc` (depth 140) and `cover` (depth 160) `DONE (TIMEOUT, rc=8)` at 900s (`51365687427`) | Z3 had to invert two consecutive CRC-16/CCITT-FALSE polynomials across 80-bit shift registers to hit `link_up` (`LOCK_THRESH=2`) and downstream covers | PR #64 (`0e7891c`): `(* anyseq *) logic f_crc_ok` under `` `ifdef FORMAL `` (keeps real `PROTO_VER_MAJOR` check), `chparam` `N_CH=1, FRAME_SYMS=26`, `depth 110`, `opt -fast` | `PENDING_VERIFICATION` (run `51371427914`) |
| `atomic_ctrl_regbank.sby` | — | First CI execution after unblocking `tdm8_i2s_framer` | PR #55 (`tb_atomic_ctrl_regbank.sv` fix) | **PASS** (run `51365687427`, `3m4s`) |
| `unit_failover_crossfader.sby` | — | First CI execution after unblocking `tdm8_i2s_framer` | PR #41–#52 | **PASS** (run `51365687427`, `6m4s`) |
| `spi_ctrl_bridge.sby` | — | First CI execution after unblocking `tdm8_i2s_framer` | PR #57 | **PASS** (run `51365687427`, `10m50s`) |

## Tier-1 / Icarus Verilog Fixes (PR #55)

1. **`pcie_insert_wrapper.sv` & `tb_pcie_insert_reset.sv` & `test_tier1_pcie_insert.py`** (`3b8bea8`, `7c18b38`, `cce0fa7`):
   - **Signedness bug:** `({{(W-AW){acc48[AW-1]}}, acc48} + OHALF) >>> OUT_SHIFT` evaluated unsigned because concatenations `{...}` are unsigned in IEEE 1800, turning `>>>` into a logical shift and corrupting every negative sample. Fixed by wrapping the concatenation in `$signed(...)`.
   - **Icarus syntax:** changed `x0_word`/`x1_word` return types to `reg signed [23:0]` and removed `[23:0]` part-selects at call sites.
   - **TB assertions:** `chk_reset_cleared` expected `rx_ready === 1'b1` while `rst == 1'b1` (`dma_rx_ready = ~rst`); Test D advanced `nsent` to `50` while asserting `40`.
   - **cocotb script:** masked `unpack_frame` to 24 bits (`& ((1 << DW) - 1)`) and absorbed `headroom`/`silence`/`sat_expected` kwargs in `_run_case(...)` so they were not forwarded to `_Harness.run()`.
2. **`tdm8_i2s_framer.sv` & `tb_tdm8_i2s_framer.sv`** (`3b8bea8`):
   - **RTL wrap-cycle replay bug:** cleared `tx_hold_valid <= 1'b0` in the `!tx_hold_valid && tx_valid && tx_ready` wrap branch so the loaded frame was not emitted twice.
   - **45-min hang:** sequential TX-then-RX loops dropped received frames while `rx_ready == 1`, deadlocking the RX `while (k < 5)` loop. Replaced with concurrent `fork ... join` loops indexing `a_vec`/`b_vec` directly (no SV queues), moved golden monitor to `posedge b_bclk`, and added a `#50_000_000` watchdog.
3. **`gate_b1_m3a_wrapper.sv` & `tb_gate_b1_wrapper.sv`** (`3b8bea8`, `7c18b38`, `cce0fa7`, `8739510`):
   - **RX FIFO double-pop:** added `fifo_avail = !fifo_empty && !parser_pop`.
   - **Stale NBA read:** used `{fifo_dout, r_wdata[31]}` / `{fifo_dout[CW-33:0], r_wdata[31:0]}` in `OP_LOAD_CFG` `rec_bidx == 12`.
   - **Immediate timeout:** widened `wdog` from 16-bit to 21-bit (`WDOG_LIMIT = (1 << 20)` previously truncated to `16'd0`).
   - **Parser/TX handshake:** cleared `p_resp_req` on `p_resp_req && p_ack` in the parser `always_ff`; fixed `re_seq <= seq_r` for `OP_RUN`; enforced 2-phase `u_tx_valid && u_tx_ready` handshaking in `RE_HDR`/`RE_PAY`/`RE_CRC`; gated `RE_GAP` on `u_tx_ready`.
   - **Icarus TB:** passed scalar `btmp` to `uart_rx_byte` in `recv_pkt`, extended reset-release waits (`repeat (32)` / `repeat (40)`), extended post-`ferr_inject` idle wait (`repeat (12 * DIV)`), removed extra `repeat (2)` after stop bit in `uart_tx_byte`, and matched identity expectation at `(f==0, d==0)` to `load_pattern`'s `-8388608` (clamped to `-8388607`).

## CI Workflow Fixes (PR #55)

- **`c4d37f8`:** Restricted `push` trigger to `branches: [main]` and added `concurrency: { group: ${{ github.workflow }}-${{ github.ref }}, cancel-in-progress: true }` to stop duplicate `push` + `pull_request` runs on feature branches and auto-cancel superseded runs. (Superseded by content-addressed matrix caching in PR #65.)

## Related Documents

- [`docs/13-fpga-dsp-rtl-acceptance-standards.md` §8](../docs/13-fpga-dsp-rtl-acceptance-standards.md) — Canonical formal abstractions & toolchain conventions.
- [`reports/AUDIT-m3a-scoreboards.md`](AUDIT-m3a-scoreboards.md) — Prior M3A scoreboard & Yosys `return`-statement audit.
