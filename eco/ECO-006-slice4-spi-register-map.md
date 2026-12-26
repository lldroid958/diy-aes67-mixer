# ECO-006: Slice 4 SPI2 Register Map, Descriptor Encoding & Bank-Depth Policy

- **Status:** `PROPOSED` (pending `formal:spi_ctrl_bridge` ledger review and sign-off)
- **Date:** 2026-12-26
- **Related Gap:** `GAP-20` (extends `ECO-005` / PR #105 and Slice 4 `mixer_fpga_top.sv` / PR #106)
- **Affected Files:** `eco/ECO-006-slice4-spi-register-map.md`, `fpga/rtl/mixer_console_engine.sv`, `fpga/rtl/spi_ctrl_bridge.sv`, `fpga/rtl/mixer_fpga_top.sv`, `fpga/sim/tb_mixer_console_engine.sv`, `fpga/sim/tb_spi_ctrl_bridge.sv`, `fpga/sim/tb_spi_ctrl_bridge_c_interop.sv`, `fpga/sim/tb_mixer_fpga_top_lower_interop.sv`, `firmware/ch32h417/fpga_ctrl_spi.{h,c}`, `firmware/ch32h417/dsp_fpga_lower.{h,c}`, `firmware/ch32h417/test_fpga_ctrl_spi.c`, `firmware/ch32h417/test_dsp_fpga_lower.c`, `tools/test_dsp_fpga_lower_interop.py` (**No edits to frozen DSP leaf modules `biquad_cascade_5band.sv`, `compressor_core.sv`, `tdm_crossbar_router.sv`, `insert_tap_router.sv`, `pdc_delay_and_ping.sv`, `atomic_ctrl_regbank.sv`, or `fpga/golden/`.**)

## 1. Context & Problem Statement

In `origin/main` (`89affbd`), `mixer_fpga_top.sv` (Slice 4, PR #106) integrated `mixer_console_engine.sv`, `insert_tap_router.sv`, and `pdc_delay_and_ping.sv`, while `dsp_fpga_lower.{h,c}` (ECO-005, PR #105) still targeted `m3a_system_top.sv` (`NUM_REGS = 32` cap in `fpga_ctrl_spi.h`, no `d_hi[25:24]` stage encoding, no insert/PDC descriptor encoding, and no SPI readback map for insert or PDC telemetry).

Four concrete gaps blocked end-to-end CH32H417 control and status over SPI2:
1. No SPI-accessible read-only telemetry registers existed for `pdc_delay_and_ping.sv` or `insert_tap_router.sv` (bridge space `0x86..0xFF` returned `0`).
2. `mixer_console_engine.sv` left all five `insert_tap_router` active-patch readback ports (`act_en_o`, `act_tap_post_o`, `act_ext_rt_o`, `act_dst_id_o`, `act_src_id_o`) unconnected. Because guarded commits can be rejected, the requested patch in the regbank can differ from the active patch carrying audio.
3. The descriptor replay FSM decoded only opcodes `1..6` (`EQ`/`COMP`/`ROUTE` `WE`/`COMMIT`) and did not define payload encoding for `BLK_INSERT = 3` or PDC/Ping commands, stale trailing descriptor clearing, or one-shot replay deduplication.
4. `fpga_ctrl_spi.h` capped regbank accesses at `32` words while `mixer_fpga_top.sv` defaults to `M3A_NUM_REGS = 64` (30 descriptor pairs at `4..63`).

## 2. Decision / Change

### 2.1 Q1 Option C — SPI2 Address Ownership (`0x00..0xFF`)
- **`0x00..M3A_NUM_REGS-1` (RW shadow/active regbank):** Preserved exclusively for `atomic_ctrl_regbank` (`32` words => `14` descriptor pairs at `4..31`; `64` words => all `30` descriptor pairs at `4..63` for 8-ch `M3A_BBR = 2`, `M3A_DESC_BASE = 4`).
- **`0x80..0x85` (bridge-local registers):** Unchanged (`STATUS`, `IRQ_EN`, `EPOCH`, `SCRATCH`, `ACTIVE_EPOCH`, `COMMIT`).
- **`0x86..0xFF` (RO Slice 4 telemetry & active-config readbacks):** Exposed from `mixer_fpga_top.sv` via new `ext_rd_addr[7:0]` / `ext_rd_data[31:0]` ports on `spi_ctrl_bridge.sv`. Single-word reads only; writes ignored; unmapped addresses return `32'd0`.

| Addr | Name | Bitfields (MSB..LSB) |
|---|---|---|
| `0x86` | `TOP_CAPS` | `[31:24]` `N_MATRIX`, `[23:16]` `N_MAIN`, `[15:8]` `N_BUSES`, `[7:0]` `N_STRIPS` |
| `0x87` | `TOP_PDC_CAPS` | `[31:24]` ABI ver (`0x01`), `[23:16]` `M3A_NUM_REGS`, `[15:0]` `PDC_MAX_DELAY` |
| `0x88` | `INS_STATUS` | `[31:28]` `0`, `[27:24]` `last_ping_seq`, `[23:20]` `last_fclr_seq`, `[19:12]` `ins_fault_code[7:0]` (2b/stage), `[11]` `sat_any`, `[10]` `sat_sticky`, `[9]` `con_replay_busy`, `[8]` `any_fault_latched`, `[7:4]` `ins_fault_latched[3:0]`, `[3:0]` `ins_cfg_ready[3:0]` |
| `0x89` | `INS_FAULT_CHAN` | `[31:24]` MTX, `[23:16]` MAIN, `[15:8]` BUS, `[7:0]` STRIP (zero-extended) |
| `0x8A` | `INS_REJECT_CNT_01` | `[31:16]` BUS reject_count, `[15:0]` STRIP reject_count |
| `0x8B` | `INS_REJECT_CNT_23` | `[31:16]` MTX reject_count, `[15:0]` MAIN reject_count |
| `0x8C` | `INS_BYPASS_01` | `[31:16]` eff `bypass_bus_ins`, `[15:0]` eff `bypass_strip_ins` |
| `0x8D` | `INS_BYPASS_23` | `[31:16]` eff `bypass_mtx_ins`, `[15:0]` eff `bypass_main_ins` |
| `0x90 + (stg<<4) + ch` | `INS_ACT_CFG` (`0x90..0xCF`) | `[31:20]` `0`, `[19]` eff Direct-Thru `bypass`, `[18]` `act_ext_rt`, `[17]` `act_tap_post`, `[16]` `act_en`, `[15:8]` `act_src_id`, `[7:0]` `act_dst_id` (0 if `ch` out of range) |
| `0xD0` | `PDC_STATUS` | `[31:27]` `0`, `[26:16]` eff `pdc_cap`, `[15:13]` `0`, `[12]` eff `pdc_bus_en`, `[11:0]` `pdc_group_l_max` |
| `0xD1` | `PDC_FLAGS_0` | `[31:16]` `pdc_xfade_active`, `[15:0]` `pdc_clamped` |
| `0xD2` | `PDC_PING_FLAGS_0` | `[31:16]` `pdc_ping_mute`, `[15:0]` `pdc_ping_busy` |
| `0xD3` | `PDC_PING_FLAGS_1` | `[31:16]` `pdc_ping_timeout`, `[15:0]` `pdc_ping_valid` |
| `0xD4` | `PDC_CH_EN_MASK` | `[31:16]` eff `pdc_insert_lat_use_ext`, `[15:0]` eff `pdc_ch_en` |
| `0xD5` | `PDC_PING_THRESH_RD` | `[31:24]` `0`, `[23:0]` eff `pdc_ping_thresh` |
| `0xE0 + ch` | `PDC_CH_DELAY` (`0xE0..0xEF`) | `[31]` `sat_flag`, `[30]` `in_sat_flag`, `[29]` `xfade_active`, `[28]` `pdc_clamped`, `[27:22]` `xfade_pos`, `[21:11]` `active_delay`, `[10:0]` `target_delay` |
| `0xF0 + ch` | `PDC_CH_PING` (`0xF0..0xFF`) | `[31:27]` `0`, `[26:16]` eff `d_manual`, `[15]` eff `insert_lat_use_ext`, `[14]` `ping_timeout`, `[13]` `ping_mute`, `[12]` `ping_busy`, `[11]` `ping_valid`, `[10:0]` `ping_latency` |

### 2.2 Active Insert Readbacks (`mixer_console_engine.sv`)
All five `insert_tap_router` active-config outputs (`act_en_o`, `act_tap_post_o`, `act_ext_rt_o`, `act_dst_id_o`, `act_src_id_o`) are exported per stage (`strip`, `bus`, `main`, `mtx`) from `mixer_console_engine.sv` and wired into the `0x90..0xCF` readback mux in `mixer_fpga_top.sv`.

### 2.3 Descriptor Encoding (`d_hi[31]=1`, `d_hi[25:24]=cfg_stage`, `d_hi[5:3]=opcode`)
- **Opcodes `1..6`:** Existing `EQ_WE`, `COMP_WE`, `ROUTE_WE`, `EQ_COMMIT`, `COMP_COMMIT`, `ROUTE_COMMIT`. `d_hi[25:24]` selects `cfg_stage` (`0=STRIP`, `1=BUS`, `2=MAIN`, `3=MATRIX`). `m3a_system_top` targets ignore `d_hi[25:24]`, so C99 lowering enforces `stage == STRIP (0)` for `DFL_TARGET_M3A_SYSTEM_TOP`.
- **Opcode `7` (`DFL_OP_EXT`), sub-opcode in `d_hi[2:0]`:**

| `subop` | Name | `d_hi` fields | `d_lo` fields | Semantics |
|---|---|---|---|---|
| `0` | `DFL_EXT_INS_COMMIT` | `[25:24]` stage, `[12]` `ins_ext_rt`, `[11]` `ins_tap_post`, `[10]` `ins_en`, `[9:6]` chan | `[31:16]` `ins_bus_zd_mask`, `[15:8]` `ins_src_id`, `[7:0]` `ins_dst_id` | Drives `cfg_block = BLK_INSERT (2'd3)`, `cfg_commit = 1`. Replay FSM stalls while `ins_cfg_ready[stage] == 0` so back-to-back insert commits are never dropped. |
| `1` | `DFL_EXT_INS_BYPASS` | `[25:24]` stage | stage Direct-Thru bypass mask (OR'd with top-level pin) | Persistent latch `spi_bypass_<stg>_ins`. |
| `2` | `DFL_EXT_INS_FAULT_CLR` | `[29:26]` `cmd_seq` (`1..15`) | `[3:0]` stage clear mask | **One-shot:** 1-cycle pulse on `spi_ins_fault_clear` iff `cmd_seq != 0 && cmd_seq != last_fclr_seq`; updates `last_fclr_seq <= cmd_seq`. |
| `3` | `DFL_EXT_PDC_GLOBAL` | — | `[31:16]` `pdc_ch_en`, `[11:1]` `pdc_cap`, `[0]` `pdc_bus_en` | Persistent latch; sets `spi_pdc_global_valid = 1`. |
| `4` | `DFL_EXT_PDC_CHAN` | `[11]` `insert_lat_use_ext`, `[10]` `ext_insert_latency[10]`, `[9:6]` chan | `[31:22]` `ext_insert_latency[9:0]`, `[21:11]` `l_internal[10:0]`, `[10:0]` `d_manual[10:0]` | Persistent per-channel latch; sets `spi_pdc_ch_valid[chan] = 1`. |
| `5` | `DFL_EXT_PDC_PING_THRESH` | — | `[23:0]` `ping_thresh` | Persistent latch; sets `spi_pdc_thresh_valid = 1`. |
| `6` | `DFL_EXT_PDC_PING_CMD` | `[29:26]` `cmd_seq` (`1..15`) | `[31:16]` `ping_abort`, `[15:0]` `ping_start` | **One-shot:** 1-cycle pulses iff `cmd_seq != 0 && cmd_seq != last_ping_seq`; updates `last_ping_seq <= cmd_seq`. |

### 2.4 Replay Rules: Stale Slots & One-Shot Commands
- **Stale descriptor slots:** When emitting a shorter batch after a longer one, `dfl_batch_to_spi_frames_ex()` accepts `prev_desc_count` and zero-fills (`{lo=0, hi=0}`, `d_hi[31]=0`) slots `batch->count .. prev_desc_count - 1` so older valid descriptors never replay on subsequent commits.
- **One-shot commands:** `INS_FAULT_CLR` and `PDC_PING_CMD` carry a 4-bit `cmd_seq` (`1..15`; `0` is ignored as NOP). Hardware deduplicates against `last_fclr_seq` / `last_ping_seq`, guaranteeing unrelated commits (e.g., `LIVE_CTRL`-only) never retrigger fault clear, ping start, or ping abort.
- **Top-level override isolation:** `spi_pdc_global_valid`, `spi_pdc_ch_valid`, and `spi_pdc_thresh_valid` stay `0` after reset so existing top-level pin-driven verification (`tb_mixer_fpga_top.sv`) behaves identically until SPI writes PDC configuration.

### 2.5 Q2 Option A — Bank-Depth API Contract (`32` or `64`)
- Existing `fpga_spi_build_write`, `fpga_spi_build_read`, and `dfl_batch_to_spi_frames` remain unchanged as `32`-word wrappers.
- New explicit-depth variants `fpga_spi_build_write_ex`, `fpga_spi_build_read_ex`, and `dfl_batch_to_spi_frames_ex` accept **only** `bank_regs` in `{32u, 64u}` (`ERR_ARG` otherwise) and pass the same bound through every layer.
- For the 8-channel layout (`M3A_NUM_CHANNELS` in `7..12`, `M3A_BBR = 2`, `M3A_DESC_BASE = 4`): `32`-word bank holds **exact max `14` pairs** (`4..31`), `64`-word bank holds **exact max `30` pairs** (`4..63`). Note: builds overriding `M3A_NUM_CHANNELS <= 6` shrink `M3A_BBR` to `1` (`M3A_DESC_BASE = 3`) and must pass the matching `reg_base`.

### 2.6 Formal Impact (`formal:spi_ctrl_bridge`)
Adding `ext_rd_addr` / `ext_rd_data` modifies proof input `fpga/rtl/spi_ctrl_bridge.sv`. No assertions, assumptions, parameters, depths, or covers in `fpga/sim/spi_ctrl_bridge_formal.sv` are weakened or removed. **Requires `formal:spi_ctrl_bridge` rerun, `tools/verification/strength.json` ledger diff, and reviewer sign-off per `AGENTS.md` §5 before merging.**

## 3. Verification & Parameter Impact
- [ ] `params/*.yaml` unchanged (`python tools/check_params.py` passes)
- [ ] Host C99 (`-std=c99 -Wall -Wextra -Werror`) tests pass (`test_fpga_ctrl_spi`, `test_dsp_fpga_lower`, `test_dsp_ctrl_graph`, `test_mixer_surface_bridge`)
- [ ] Icarus 12.0 smoke & interop tests pass (`test_mixer_fpga_top.py`, `test_spi_ctrl_bridge_interop.py`, `test_dsp_fpga_lower_interop.py`, `tb_spi_ctrl_bridge.sv`, `tb_mixer_console_engine.sv`)
- [ ] `formal:spi_ctrl_bridge` rerun and ledger diff reviewed
- [ ] `python tools/verify.py check --level quick` passes
