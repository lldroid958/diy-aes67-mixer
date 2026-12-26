"""Tier-1 (Gate A2) bit-exact scoreboard: pdc_delay_and_ping RTL (Icarus 12+) vs
frozen PdcDelayPingModel (0 tolerance across every output signal).

Runs two configurations completely natively with iverilog/vvp (works on both
Windows OSS CAD Suite and Linux CI without needing cocotb VPI libraries):
  1. Compact (N_CH=4, MAX_DELAY=16, XFADE_SHIFT=2, PING_TIMEOUT_SAMPLES=12):
     back-to-back and gapped sample_en, random delays/PDC/caps/exclusions,
     mid-fade deferred updates, ping impulse/mute/latch/timeout/abort/async,
     polarity inversion, RAW_MIN clamping.
  2. Full-depth (N_CH=2, MAX_DELAY=1024, XFADE_SHIFT=3, PING_TIMEOUT_SAMPLES=1024):
     wraparound past 1024 samples (21.33 ms @ 48 kHz), d=0/1/512/1023/1024,
     and ping arrival latch at 1024 samples.

Run from repo root:
    python fpga/sim/test_tier1_pdc_delay_ping.py
"""
from __future__ import annotations

import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RTL = ROOT / "fpga" / "rtl" / "pdc_delay_and_ping.sv"
MODEL_DIR = ROOT / "fpga" / "golden" / "pdc_delay_ping"
sys.path.insert(0, str(MODEL_DIR))

import pdc_delay_ping_model as m  # noqa: E402


def _u(val: int, width: int) -> int:
    return int(val) & ((1 << width) - 1)


def _s(val: int, width: int) -> int:
    v = int(val) & ((1 << width) - 1)
    return v - (1 << width) if (v & (1 << (width - 1))) else v


def _pack(vals: list[int], width: int) -> int:
    acc = 0
    for c, v in enumerate(vals):
        acc |= _u(v, width) << (c * width)
    return acc


def _unpack(word: int, n_ch: int, width: int, signed: bool = False) -> list[int]:
    mask = (1 << width) - 1
    out = []
    for c in range(n_ch):
        raw = (word >> (c * width)) & mask
        out.append(_s(raw, width) if signed else raw)
    return out


def _make_wrapper_sv(
    n_ch: int,
    max_delay: int,
    xfade_shift: int,
    ping_timeout: int,
    n_events: int,
    vec_hex: Path,
    out_hex: Path,
) -> str:
    delay_w = (max_delay + 1 - 1).bit_length()
    lat_w = delay_w + 1
    pos_w = xfade_shift + 1
    in_w = (
        1  # kind: 0=async_ping, 1=sample_en
        + n_ch * 24  # audio_in
        + 1  # pdc_bus_en
        + n_ch  # pdc_ch_en
        + delay_w  # pdc_cap
        + n_ch * delay_w  # l_internal
        + n_ch  # insert_lat_use_ext
        + n_ch * delay_w  # ext_insert_latency
        + n_ch * delay_w  # d_manual
        + n_ch  # ping_start
        + n_ch  # ping_abort
        + 24  # ping_thresh
        + n_ch * 24  # insert_return_in
        + 2  # gap_clks (0..3)
    )
    out_w = (
        n_ch * 24  # audio_out
        + n_ch  # in_sat_flag
        + n_ch  # sat_flag
        + lat_w  # group_l_max
        + n_ch * delay_w  # target_delay
        + n_ch * delay_w  # active_delay
        + n_ch  # pdc_clamped
        + n_ch  # xfade_active
        + n_ch * pos_w  # xfade_pos
        + n_ch * 24  # insert_send_out
        + n_ch  # ping_busy
        + n_ch  # ping_mute
        + n_ch  # ping_done
        + n_ch  # ping_timeout
        + n_ch  # ping_valid
        + n_ch * delay_w  # ping_latency
    )
    vec_p = vec_hex.as_posix()
    out_p = out_hex.as_posix()
    return f"""`timescale 1ns/1ps
`default_nettype none
module tb_tier1_wrap;
  localparam int unsigned N_CH     = {n_ch};
  localparam int unsigned DW       = 24;
  localparam int unsigned MAX_D    = {max_delay};
  localparam int unsigned XF_SH    = {xfade_shift};
  localparam int unsigned P_TO     = {ping_timeout};
  localparam int unsigned DELAY_W  = {delay_w};
  localparam int unsigned LAT_W    = {lat_w};
  localparam int unsigned POS_W    = {pos_w};
  localparam int unsigned N_EVT    = {n_events};
  localparam int unsigned IN_W     = {in_w};
  localparam int unsigned OUT_W    = {out_w};

  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst = 1'b1;
  logic sample_en = 1'b0;
  logic [N_CH*DW-1:0] audio_in = '0;
  logic [N_CH*DW-1:0] audio_out;
  logic out_valid;
  logic [N_CH-1:0] in_sat_flag, sat_flag;
  logic pdc_bus_en = 1'b0;
  logic [N_CH-1:0] pdc_ch_en = '0;
  logic [DELAY_W-1:0] pdc_cap = '0;
  logic [N_CH*DELAY_W-1:0] l_internal = '0;
  logic [N_CH-1:0] insert_lat_use_ext = '0;
  logic [N_CH*DELAY_W-1:0] ext_insert_latency = '0;
  logic [N_CH*DELAY_W-1:0] d_manual = '0;
  logic [LAT_W-1:0] group_l_max;
  logic [N_CH*DELAY_W-1:0] target_delay, active_delay;
  logic [N_CH-1:0] pdc_clamped, xfade_active;
  logic [N_CH*POS_W-1:0] xfade_pos;
  logic [N_CH-1:0] ping_start = '0;
  logic [N_CH-1:0] ping_abort = '0;
  logic [DW-1:0] ping_thresh = '0;
  logic [N_CH*DW-1:0] insert_return_in = '0;
  logic [N_CH*DW-1:0] insert_send_out;
  logic [N_CH-1:0] ping_busy, ping_mute, ping_done, ping_timeout, ping_valid;
  logic [N_CH*DELAY_W-1:0] ping_latency;

  pdc_delay_and_ping #(
      .N_CH(N_CH), .DATA_W(DW), .MAX_DELAY(MAX_D), .XFADE_SHIFT(XF_SH),
      .PING_TIMEOUT_SAMPLES(P_TO), .PING_IMPULSE_AMP(24'sh400000)
  ) dut (.*);

  reg [IN_W-1:0] stim [0:N_EVT-1];
  integer fd, i, g, p;
  reg kind;
  reg [1:0] gap;
  reg [N_CH-1:0] cap_in_sat, cap_ping_done;
  reg [OUT_W-1:0] out_word;

  initial begin
    $readmemh("{vec_p}", stim);
    fd = $fopen("{out_p}", "w");
    repeat (4) @(posedge clk);
    @(negedge clk);
    rst = 1'b0;
    for (i = 0; i < N_EVT; i = i + 1) begin
      p = 0;
      gap              = stim[i][p +: 2];            p = p + 2;
      insert_return_in = stim[i][p +: N_CH*DW];      p = p + N_CH*DW;
      ping_thresh      = stim[i][p +: DW];           p = p + DW;
      ping_abort       = stim[i][p +: N_CH];         p = p + N_CH;
      ping_start       = stim[i][p +: N_CH];         p = p + N_CH;
      d_manual         = stim[i][p +: N_CH*DELAY_W]; p = p + N_CH*DELAY_W;
      ext_insert_latency = stim[i][p +: N_CH*DELAY_W]; p = p + N_CH*DELAY_W;
      insert_lat_use_ext = stim[i][p +: N_CH];       p = p + N_CH;
      l_internal       = stim[i][p +: N_CH*DELAY_W]; p = p + N_CH*DELAY_W;
      pdc_cap          = stim[i][p +: DELAY_W];      p = p + DELAY_W;
      pdc_ch_en        = stim[i][p +: N_CH];         p = p + N_CH;
      pdc_bus_en       = stim[i][p +: 1];            p = p + 1;
      audio_in         = stim[i][p +: N_CH*DW];      p = p + N_CH*DW;
      kind             = stim[i][p +: 1];
      if (!kind) begin
        // Async between-sample_en ping_start/abort pulse
        sample_en = 1'b0;
        @(posedge clk);
        @(negedge clk);
        ping_start = '0;
        ping_abort = '0;
      end else begin
        sample_en = 1'b1;
        @(posedge clk);
        #1;
        cap_in_sat    = in_sat_flag;
        cap_ping_done = ping_done;
        @(negedge clk);
        sample_en  = 1'b0;
        ping_start = '0;
        ping_abort = '0;
        @(posedge clk);
        #1;
        out_word = {{
          ping_latency, ping_valid, ping_timeout, cap_ping_done,
          ping_mute, ping_busy, insert_send_out, xfade_pos, xfade_active,
          pdc_clamped, active_delay, target_delay, group_l_max,
          sat_flag, cap_in_sat, audio_out
        }};
        $fwrite(fd, "%0h\\n", out_word);
        for (g = 0; g < gap; g = g + 1) @(negedge clk);
      end
    end
    $fclose(fd);
    $display("TB_TIER1_PDC_DELAY_PING: DONE");
    $finish;
  end
endmodule
`default_nettype wire
"""


def _pack_event(
    kind: int,
    audio_in: list[int],
    pdc_bus_en: int,
    pdc_ch_en: int,
    pdc_cap: int,
    l_internal: list[int],
    insert_lat_use_ext: int,
    ext_insert_latency: list[int],
    d_manual: list[int],
    ping_start: int,
    ping_abort: int,
    ping_thresh: int,
    insert_return_in: list[int],
    gap: int,
    delay_w: int,
) -> tuple[int, int]:
    fields = [
        (gap, 2),
        (_pack(insert_return_in, 24), len(audio_in) * 24),
        (_u(ping_thresh, 24), 24),
        (_u(ping_abort, len(audio_in)), len(audio_in)),
        (_u(ping_start, len(audio_in)), len(audio_in)),
        (_pack(d_manual, delay_w), len(audio_in) * delay_w),
        (_pack(ext_insert_latency, delay_w), len(audio_in) * delay_w),
        (_u(insert_lat_use_ext, len(audio_in)), len(audio_in)),
        (_pack(l_internal, delay_w), len(audio_in) * delay_w),
        (_u(pdc_cap, delay_w), delay_w),
        (_u(pdc_ch_en, len(audio_in)), len(audio_in)),
        (_u(pdc_bus_en, 1), 1),
        (_pack(audio_in, 24), len(audio_in) * 24),
        (_u(kind, 1), 1),
    ]
    val = 0
    pos = 0
    for fval, fw in fields:
        val |= _u(fval, fw) << pos
        pos += fw
    return val, pos


def _run_case(
    name: str,
    n_ch: int,
    max_delay: int,
    xfade_shift: int,
    ping_timeout: int,
    events: list[dict],
) -> None:
    delay_w = (max_delay).bit_length()
    lat_w = delay_w + 1
    pos_w = xfade_shift + 1
    cfg = m.EngineConfig(
        n_ch=n_ch,
        data_w=24,
        max_delay=max_delay,
        xfade_shift=xfade_shift,
        ping_timeout_samples=ping_timeout,
        ping_impulse_amp=0x400000,
    )
    model = m.PdcDelayPingModel(cfg)
    expected: list[m.StepOutput] = []
    vec_lines: list[str] = []
    total_w = 0

    for ev in events:
        if ev["kind"] == 0:
            model.trigger_ping_async(ev["ping_start"], ev["ping_abort"])
        else:
            expected.append(
                model.step_sample(
                    ev["audio_in"],
                    pdc_bus_en=bool(ev["pdc_bus_en"]),
                    pdc_ch_en=[bool((ev["pdc_ch_en"] >> c) & 1) for c in range(n_ch)],
                    pdc_cap=ev["pdc_cap"],
                    l_internal=ev["l_internal"],
                    insert_lat_use_ext=[bool((ev["insert_lat_use_ext"] >> c) & 1) for c in range(n_ch)],
                    ext_insert_latency=ev["ext_insert_latency"],
                    d_manual=ev["d_manual"],
                    ping_start=ev["ping_start"],
                    ping_abort=ev["ping_abort"],
                    ping_thresh=ev["ping_thresh"],
                    insert_return_in=ev["insert_return_in"],
                )
            )
        wval, total_w = _pack_event(
            ev["kind"],
            ev["audio_in"],
            ev["pdc_bus_en"],
            ev["pdc_ch_en"],
            ev["pdc_cap"],
            ev["l_internal"],
            ev["insert_lat_use_ext"],
            ev["ext_insert_latency"],
            ev["d_manual"],
            sum((ev["ping_start"][c] & 1) << c for c in range(n_ch)),
            sum((ev["ping_abort"][c] & 1) << c for c in range(n_ch)),
            ev["ping_thresh"],
            ev["insert_return_in"],
            ev["gap"],
            delay_w,
        )
        vec_lines.append(f"{wval:0{(total_w + 3) // 4}x}")

    with tempfile.TemporaryDirectory(prefix="pdc_t1_") as td:
        tdir = Path(td)
        vec_hex = tdir / "vec.hex"
        out_hex = tdir / "out.hex"
        wrap_sv = tdir / "wrap.sv"
        vvp = tdir / "wrap.vvp"
        vec_hex.write_text("\n".join(vec_lines) + "\n", encoding="utf-8")
        wrap_sv.write_text(
            _make_wrapper_sv(n_ch, max_delay, xfade_shift, ping_timeout, len(events), vec_hex, out_hex),
            encoding="utf-8",
        )
        subprocess.run(
            ["iverilog", "-g2012", "-Wall", "-o", str(vvp), str(RTL), str(wrap_sv)],
            check=True,
        )
        res = subprocess.run(["vvp", str(vvp)], check=True, capture_output=True, text=True)
        if "TB_TIER1_PDC_DELAY_PING: DONE" not in res.stdout:
            raise AssertionError(f"{name}: wrapper did not finish cleanly:\n{res.stdout}\n{res.stderr}")
        got_lines = [ln.strip() for ln in out_hex.read_text(encoding="utf-8").splitlines() if ln.strip()]

    assert len(got_lines) == len(expected), f"{name}: row count {len(got_lines)} != {len(expected)}"

    mismatches = 0
    for idx, (ln, exp) in enumerate(zip(got_lines, expected)):
        assert "x" not in ln.lower() and "z" not in ln.lower(), f"{name} sample {idx}: X/Z in {ln}"
        word = int(ln, 16)
        p = 0
        got = {}
        got["audio_out"] = _unpack(word >> p, n_ch, 24, signed=True); p += n_ch * 24
        got["in_sat_flag"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["sat_flag"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["group_l_max"] = (word >> p) & ((1 << lat_w) - 1); p += lat_w
        got["target_delay"] = _unpack(word >> p, n_ch, delay_w); p += n_ch * delay_w
        got["active_delay"] = _unpack(word >> p, n_ch, delay_w); p += n_ch * delay_w
        got["pdc_clamped"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["xfade_active"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["xfade_pos"] = _unpack(word >> p, n_ch, pos_w); p += n_ch * pos_w
        got["insert_send_out"] = _unpack(word >> p, n_ch, 24, signed=True); p += n_ch * 24
        got["ping_busy"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["ping_mute"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["ping_done"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["ping_timeout"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["ping_valid"] = _unpack(word >> p, n_ch, 1); p += n_ch
        got["ping_latency"] = _unpack(word >> p, n_ch, delay_w); p += n_ch * delay_w

        for field_name in got:
            ev_val = getattr(exp, field_name)
            if got[field_name] != ev_val:
                if mismatches < 8:
                    print(f"MISMATCH [{name}] sample={idx} {field_name}: got={got[field_name]} exp={ev_val}")
                mismatches += 1

    assert mismatches == 0, f"{name}: {mismatches} bit-exact mismatches vs frozen golden model"
    print(f"TIER1 {name}: PASS ({len(expected)} samples, 0 mismatches)")


def _gen_compact_events(seed: int = 20261226) -> list[dict]:
    rng = random.Random(seed)
    n_ch = 4
    max_d = 16
    events: list[dict] = []
    for i in range(400):
        # Mix occasional async ping_start/abort events between samples
        if i in (25, 110, 220, 310):
            ps = [1 if c == (i % n_ch) else 0 for c in range(n_ch)]
            events.append({
                "kind": 0, "audio_in": [0] * n_ch, "pdc_bus_en": 0, "pdc_ch_en": 0,
                "pdc_cap": 0, "l_internal": [0] * n_ch, "insert_lat_use_ext": 0,
                "ext_insert_latency": [0] * n_ch, "d_manual": [0] * n_ch,
                "ping_start": ps, "ping_abort": [0] * n_ch, "ping_thresh": 65536,
                "insert_return_in": [0] * n_ch, "gap": 0,
            })
        if i == 224:
            events.append({
                "kind": 0, "audio_in": [0] * n_ch, "pdc_bus_en": 0, "pdc_ch_en": 0,
                "pdc_cap": 0, "l_internal": [0] * n_ch, "insert_lat_use_ext": 0,
                "ext_insert_latency": [0] * n_ch, "d_manual": [0] * n_ch,
                "ping_start": [0] * n_ch, "ping_abort": [1 if c == (220 % n_ch) else 0 for c in range(n_ch)],
                "ping_thresh": 65536, "insert_return_in": [0] * n_ch, "gap": 0,
            })
        audio = [
            (-8388608 if (i % 37 == 0 and c == 0) else rng.randint(-8388607, 8388607))
            for c in range(n_ch)
        ]
        # Drive deliberate return spikes around ping windows (normal + inverted polarity)
        ret = [0] * n_ch
        if i in (29, 123, 315):
            ch_hit = {29: 25 % n_ch, 123: 110 % n_ch, 315: 310 % n_ch}[i]
            ret[ch_hit] = -0x400000 if i == 123 else 0x400000
        if i == 160:
            ps = [0, 1, 0, 0]
        else:
            ps = [0] * n_ch
        pa = [0, 1, 0, 0] if i == 163 else [0] * n_ch
        # Change PDC / manual delays periodically to exercise crossfade + mid-fade deferral + cap
        if i % 10 == 0:
            bus_en = rng.randint(0, 1)
            ch_en = rng.randint(0, (1 << n_ch) - 1)
            cap = rng.randint(0, max_d + 2)
            l_int = [rng.randint(0, max_d) for _ in range(n_ch)]
            use_ext = rng.randint(0, (1 << n_ch) - 1)
            ext_l = [rng.randint(0, max_d) for _ in range(n_ch)]
            d_man = [rng.randint(0, max_d) for _ in range(n_ch)]
        events.append({
            "kind": 1, "audio_in": audio, "pdc_bus_en": bus_en, "pdc_ch_en": ch_en,
            "pdc_cap": cap, "l_internal": l_int, "insert_lat_use_ext": use_ext,
            "ext_insert_latency": ext_l, "d_manual": d_man, "ping_start": ps,
            "ping_abort": pa, "ping_thresh": 65536, "insert_return_in": ret,
            "gap": rng.randint(0, 2),
        })
    return events


def _gen_full1024_events(seed: int = 99) -> list[dict]:
    rng = random.Random(seed)
    n_ch = 2
    events: list[dict] = []
    for i in range(1120):
        audio = [rng.randint(-8388607, 8388607) for _ in range(n_ch)]
        ps = [1, 0] if i == 10 else [0, 0]
        # Return hits channel 0 after exactly 1024 samples in P_WAIT (sample 10 + 1 + 1 + 1024 = 1036)
        ret = [0x400000 if i == 1036 else 0, 0]
        d_man = [0, 1024] if i < 1070 else [512, 1023]
        events.append({
            "kind": 1, "audio_in": audio, "pdc_bus_en": 0, "pdc_ch_en": 0,
            "pdc_cap": 0, "l_internal": [0, 0], "insert_lat_use_ext": 0,
            "ext_insert_latency": [0, 0], "d_manual": d_man,
            "ping_start": ps, "ping_abort": [0, 0], "ping_thresh": 65536,
            "insert_return_in": ret, "gap": 0,
        })
    return events


def main() -> int:
    _run_case("compact_4ch_d16", 4, 16, 2, 12, _gen_compact_events())
    _run_case("full_2ch_d1024", 2, 1024, 3, 1024, _gen_full1024_events())
    print("TEST_TIER1_PDC_DELAY_PING: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
