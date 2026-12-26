"""Bit-accurate & float64 intent golden models for pdc_delay_and_ping (Gate A1).

Single source of truth contract: fpga/golden/contracts/pdc_delay_ping.yaml.
Reference: docs/11-fpga-dsp-architecture.md Sec. 4 & docs/13-fpga-dsp-rtl-acceptance-standards.md.
No RTL here. Zero silent fallbacks on contract loading (AGENTS.md Sec. 4.6).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

try:
    import yaml
except ImportError as exc:
    raise SystemExit("Missing dependency: pyyaml>=6.0") from exc

CONTRACT_PATH = Path(__file__).resolve().parents[1] / "contracts" / "pdc_delay_ping.yaml"


def _load_contract() -> dict:
    if not CONTRACT_PATH.is_file():
        raise FileNotFoundError(f"Contract not found: {CONTRACT_PATH}")
    with open(CONTRACT_PATH, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError(f"Invalid contract YAML: {CONTRACT_PATH}")
    return data


CONTRACT = _load_contract()
N_CH_DEFAULT = int(CONTRACT["interface"]["channels"])
DATA_BITS = int(CONTRACT["interface"]["data_bits"])
DATA_FRAC = DATA_BITS - 1
SYM_MAX = (1 << DATA_FRAC) - 1
SYM_MIN = -SYM_MAX
RAW_MIN = -(1 << DATA_FRAC)
OUT_LIM = SYM_MAX / (2.0 ** DATA_FRAC)
MAX_DELAY_DEFAULT = int(CONTRACT["interface"]["max_delay_samples"])
XFADE_SHIFT_DEFAULT = int(CONTRACT["numerics"]["xfade_shift"])
N_XFADE_DEFAULT = 1 << XFADE_SHIFT_DEFAULT
assert N_XFADE_DEFAULT == int(CONTRACT["numerics"]["xfade_samples"])
PING_IMPULSE_AMP_DEFAULT = int(CONTRACT["ping_insert"]["impulse_amplitude_q23"])
PING_TIMEOUT_DEFAULT = int(CONTRACT["ping_insert"]["timeout_samples"])
RATES = tuple(int(v) for v in CONTRACT["interface"]["sample_rates_hz"])

P_IDLE, P_SEND, P_WAIT = 0, 1, 2


def quantize_q23(x) -> np.ndarray:
    """Float -> Q1.23 signed integer, round-to-nearest ties+inf, symmetric clamp."""
    arr = np.asarray(x, dtype=np.float64)
    q = np.floor(arr * (2.0 ** DATA_FRAC) + 0.5).astype(np.int64)
    return np.clip(q, SYM_MIN, SYM_MAX)


def clamp_sym(val: int, data_w: int = DATA_BITS) -> tuple[int, int]:
    """Symmetric Q1.(W-1) clamp; returns (clamped_val, in_sat_flag)."""
    smax = (1 << (data_w - 1)) - 1
    smin = -smax
    raw_min = -(1 << (data_w - 1))
    v = int(val)
    if v <= raw_min:
        return smin, 1
    if v < smin:
        return smin, 1
    if v > smax:
        return smax, 1
    return v, 0


def dbfs_rms(residual) -> float:
    """RMS in dBFS relative to a full-scale sine (AES17: 0 dBFS = 1/sqrt(2))."""
    r = np.asarray(residual, dtype=np.float64)
    rms = math.sqrt(float(np.mean(r * r))) if r.size else 0.0
    return 20.0 * math.log10(max(rms, 1e-300) / (1.0 / math.sqrt(2.0)))


def to_lsb(x) -> np.ndarray:
    return np.asarray(x, dtype=np.float64) * (2.0 ** DATA_FRAC)


def crossfade_step_bound_lsb(xfade_shift: int = XFADE_SHIFT_DEFAULT) -> int:
    """Worst-case per-sample output step during anti-phase +/-SYM_MAX fade."""
    n_xf = 1 << xfade_shift
    return int(math.ceil((2 * SYM_MAX) / n_xf)) + 2


def compute_pdc(
    l_internal: list[int] | np.ndarray,
    l_insert: list[int] | np.ndarray,
    pdc_bus_en: bool,
    pdc_ch_en: list[bool] | np.ndarray,
    pdc_cap: int,
    d_manual: list[int] | np.ndarray,
    *,
    max_delay: int = MAX_DELAY_DEFAULT,
    pdc_ignore_cap: bool = False,
    pdc_ignore_bus_en: bool = False,
) -> tuple[int, list[int], list[bool]]:
    """Exact integer PDC formula matching RTL.

    Returns (group_l_max, target_delays, clamped_flags).
    """
    n_ch = len(l_internal)
    l_tot = [int(l_internal[c]) + int(l_insert[c]) for c in range(n_ch)]
    eff_cap = max_delay if pdc_ignore_cap else min(max(int(pdc_cap), 0), max_delay)
    bus_en = True if pdc_ignore_bus_en else bool(pdc_bus_en)

    l_max = 0
    for c in range(n_ch):
        if bool(pdc_ch_en[c]) and l_tot[c] > l_max:
            l_max = l_tot[c]

    targets: list[int] = []
    clamped: list[bool] = []
    for c in range(n_ch):
        raw_clamped = False
        if bus_en and bool(pdc_ch_en[c]):
            diff = l_max - l_tot[c] if l_max >= l_tot[c] else 0
            if diff > eff_cap:
                auto_d = eff_cap
                raw_clamped = True
            else:
                auto_d = diff
        else:
            auto_d = 0
        total_d = auto_d + int(d_manual[c])
        if total_d > max_delay:
            targets.append(max_delay)
            clamped.append(True)
        else:
            targets.append(total_d)
            clamped.append(raw_clamped)
    return l_max, targets, clamped


def _mix_int(
    tap_a: int,
    tap_b: int,
    pos: int,
    xfade_shift: int,
    truncate: bool = False,
    missing_clamp: bool = False,
) -> tuple[int, int]:
    """Exact integer dual-tap mix; returns (y_q, sat_flag)."""
    n_xf = 1 << xfade_shift
    w_a = n_xf - pos
    w_b = pos
    mix = int(tap_a) * w_a + int(tap_b) * w_b
    if truncate:
        shifted = mix >> xfade_shift
    else:
        rnd_half = 1 << (xfade_shift - 1)
        shifted = (mix + rnd_half) >> xfade_shift
    if missing_clamp:
        return shifted, 0
    if shifted > SYM_MAX:
        return SYM_MAX, 1
    if shifted < SYM_MIN:
        return SYM_MIN, 1
    return shifted, 0


def _mix_float(tap_a_f: float, tap_b_f: float, pos: int, xfade_shift: int) -> tuple[float, int]:
    n_xf = float(1 << xfade_shift)
    w_a = (n_xf - float(pos)) / n_xf
    w_b = float(pos) / n_xf
    y = w_a * tap_a_f + w_b * tap_b_f
    if y > OUT_LIM:
        return OUT_LIM, 1
    if y < -OUT_LIM:
        return -OUT_LIM, 1
    return y, 0


@dataclass
class EngineConfig:
    n_ch: int = N_CH_DEFAULT
    data_w: int = DATA_BITS
    max_delay: int = MAX_DELAY_DEFAULT
    xfade_shift: int = XFADE_SHIFT_DEFAULT
    ping_timeout_samples: Optional[int] = None
    ping_impulse_amp: int = PING_IMPULSE_AMP_DEFAULT

    def __post_init__(self) -> None:
        if self.ping_timeout_samples is None:
            self.ping_timeout_samples = self.max_delay


@dataclass
class StepOutput:
    audio_out: list[int]
    in_sat_flag: list[int]
    sat_flag: list[int]
    group_l_max: int
    target_delay: list[int]
    active_delay: list[int]
    pdc_clamped: list[int]
    xfade_active: list[int]
    xfade_pos: list[int]
    insert_send_out: list[int]
    ping_busy: list[int]
    ping_mute: list[int]
    ping_done: list[int]
    ping_timeout: list[int]
    ping_valid: list[int]
    ping_latency: list[int]
    # Debug/verification helper: exact pos used inside mix on this sample
    mix_pos: list[int] = field(default_factory=list)


class PdcDelayPingModel:
    """Cycle- and sample-exact integer model mirroring pdc_delay_and_ping.sv.

    Can also be switched to float64 intent mode via use_float=True for Tier-2 comparisons.
    Mutation flags mirror pdc_delay_ping.yaml mutation_tests.
    """

    def __init__(
        self,
        cfg: Optional[EngineConfig] = None,
        *,
        use_float: bool = False,
        truncate: bool = False,
        delay_off_by_one: bool = False,
        no_crossfade: bool = False,
        pdc_ignore_cap: bool = False,
        pdc_ignore_bus_en: bool = False,
        ping_no_mute: bool = False,
        ping_latency_off_by_one: bool = False,
        missing_clamp: bool = False,
    ) -> None:
        self.cfg = cfg or EngineConfig()
        assert self.cfg.max_delay >= 2 and (self.cfg.max_delay & (self.cfg.max_delay - 1)) == 0
        assert 1 <= self.cfg.xfade_shift
        assert 1 <= self.cfg.ping_timeout_samples <= self.cfg.max_delay
        self.use_float = use_float
        self.truncate = truncate
        self.delay_off_by_one = delay_off_by_one
        self.no_crossfade = no_crossfade
        self.pdc_ignore_cap = pdc_ignore_cap
        self.pdc_ignore_bus_en = pdc_ignore_bus_en
        self.ping_no_mute = ping_no_mute
        self.ping_latency_off_by_one = ping_latency_off_by_one
        self.missing_clamp = missing_clamp
        self.n_xfade = 1 << self.cfg.xfade_shift
        self.reset()

    def reset(self) -> None:
        n = self.cfg.n_ch
        md = self.cfg.max_delay
        self.wr_ptr = 0
        self.fill_cnt = 0
        self.mem = [[0 for _ in range(md)] for _ in range(n)]
        self.cur_delay = [0] * n
        self.tgt_delay = [0] * n
        self.xfade_active = [0] * n
        self.xfade_pos = [0] * n
        self.ping_state = [P_IDLE] * n
        self.ping_cnt = [0] * n
        self.ping_latency = [0] * n
        self.ping_valid = [0] * n
        self.ping_timeout = [0] * n
        self.insert_send_out = [0] * n

    def trigger_ping_async(self, ping_start: list[int], ping_abort: Optional[list[int]] = None) -> None:
        """Apply asynchronous (between-sample_en) ping_start / ping_abort pulses."""
        n = self.cfg.n_ch
        aborts = ping_abort if ping_abort is not None else [0] * n
        for c in range(n):
            if aborts[c]:
                self.ping_state[c] = P_IDLE
                self.ping_cnt[c] = 0
                self.ping_timeout[c] = 0
            elif ping_start[c] and self.ping_state[c] == P_IDLE:
                self.ping_state[c] = P_SEND
                self.ping_cnt[c] = 0
                self.ping_timeout[c] = 0

    def step_sample(
        self,
        audio_in: list[int],
        *,
        pdc_bus_en: bool = False,
        pdc_ch_en: Optional[list[bool]] = None,
        pdc_cap: Optional[int] = None,
        l_internal: Optional[list[int]] = None,
        insert_lat_use_ext: Optional[list[bool]] = None,
        ext_insert_latency: Optional[list[int]] = None,
        d_manual: Optional[list[int]] = None,
        ping_start: Optional[list[int]] = None,
        ping_abort: Optional[list[int]] = None,
        ping_thresh: int = 65536,
        insert_return_in: Optional[list[int]] = None,
    ) -> StepOutput:
        """Process one sample_en event across all N_CH channels.

        Semantics match the RTL posedge on sample_en (Stage 1 capture + ping FSM advance)
        followed 1 clock later by Stage 2 output computation.
        """
        n = self.cfg.n_ch
        md = self.cfg.max_delay
        ch_en = pdc_ch_en if pdc_ch_en is not None else [False] * n
        cap = self.cfg.max_delay if pdc_cap is None else int(pdc_cap)
        l_int = l_internal if l_internal is not None else [0] * n
        use_ext = insert_lat_use_ext if insert_lat_use_ext is not None else [False] * n
        ext_l = ext_insert_latency if ext_insert_latency is not None else [0] * n
        d_man = d_manual if d_manual is not None else [0] * n
        p_start = ping_start if ping_start is not None else [0] * n
        p_abort = ping_abort if ping_abort is not None else [0] * n
        ins_ret = insert_return_in if insert_return_in is not None else [0] * n

        l_ins = [int(ext_l[c]) if use_ext[c] else self.ping_latency[c] for c in range(n)]
        l_max, target_d, pdc_clamped = compute_pdc(
            l_int,
            l_ins,
            pdc_bus_en,
            ch_en,
            cap,
            d_man,
            max_delay=md,
            pdc_ignore_cap=self.pdc_ignore_cap,
            pdc_ignore_bus_en=self.pdc_ignore_bus_en,
        )

        # Compute clamped input words
        x_cl = [0] * n
        in_sat = [0] * n
        for c in range(n):
            if self.missing_clamp:
                x_cl[c] = int(audio_in[c])
                in_sat[c] = 0
            else:
                x_cl[c], in_sat[c] = clamp_sym(audio_in[c], self.cfg.data_w)

        audio_out: list = [0.0 if self.use_float else 0] * n
        sat_flag = [0] * n
        mix_pos_list = [0] * n
        ping_done = [0] * n

        # Pre-edge ping_mute is captured into Stage 1 at sample_en
        s1_mute = [0 if self.ping_no_mute else int(self.ping_state[c] != P_IDLE) for c in range(n)]

        for c in range(n):
            # Crossfade tap selection and pos_use
            if self.no_crossfade:
                self.cur_delay[c] = target_d[c]
                self.tgt_delay[c] = target_d[c]
                self.xfade_active[c] = 0
                self.xfade_pos[c] = 0
                d_a = target_d[c]
                d_b = target_d[c]
                pos_use = 0
            elif not self.xfade_active[c]:
                if target_d[c] != self.cur_delay[c]:
                    d_a = self.cur_delay[c]
                    d_b = target_d[c]
                    pos_use = 1
                    self.tgt_delay[c] = target_d[c]
                    self.xfade_active[c] = 1
                    self.xfade_pos[c] = 1
                else:
                    d_a = self.cur_delay[c]
                    d_b = self.cur_delay[c]
                    pos_use = 0
            else:
                d_a = self.cur_delay[c]
                d_b = self.tgt_delay[c]
                pos_use = self.xfade_pos[c] + 1
                if pos_use >= self.n_xfade:
                    self.cur_delay[c] = self.tgt_delay[c]
                    self.xfade_active[c] = 0
                    self.xfade_pos[c] = 0
                else:
                    self.xfade_pos[c] = pos_use

            mix_pos_list[c] = pos_use

            # Tap read helper (read-before-write at wr_ptr, gated by fill_cnt)
            def _read_tap(d: int) -> int:
                dd = d
                if self.delay_off_by_one and dd > 0:
                    dd = dd - 1
                if dd == 0:
                    return x_cl[c]
                if dd > self.fill_cnt:
                    return 0
                addr = (self.wr_ptr - dd) & (md - 1)
                return self.mem[c][addr]

            tap_a = _read_tap(d_a)
            tap_b = _read_tap(d_b)

            if s1_mute[c]:
                audio_out[c] = 0.0 if self.use_float else 0
                sat_flag[c] = 0
            elif self.use_float:
                scale = 2.0 ** (self.cfg.data_w - 1)
                y_f, sf = _mix_float(tap_a / scale, tap_b / scale, pos_use, self.cfg.xfade_shift)
                audio_out[c] = y_f
                sat_flag[c] = sf
            else:
                y_q, sf = _mix_int(
                    tap_a,
                    tap_b,
                    pos_use,
                    self.cfg.xfade_shift,
                    truncate=self.truncate,
                    missing_clamp=self.missing_clamp,
                )
                audio_out[c] = y_q
                sat_flag[c] = sf

            # BRAM write (after reads so d == MAX_DELAY gets old slot value)
            self.mem[c][self.wr_ptr] = x_cl[c]

            # Ping Insert FSM on sample_en (matches RTL always_ff priority)
            if p_abort[c]:
                self.ping_state[c] = P_IDLE
                self.ping_cnt[c] = 0
                self.ping_timeout[c] = 0
                self.insert_send_out[c] = x_cl[c]
            elif self.ping_state[c] == P_IDLE:
                self.insert_send_out[c] = x_cl[c]
                if p_start[c]:
                    self.ping_state[c] = P_SEND
                    self.ping_cnt[c] = 0
                    self.ping_timeout[c] = 0
            elif self.ping_state[c] == P_SEND:
                self.insert_send_out[c] = self.cfg.ping_impulse_amp
                self.ping_cnt[c] = 0
                self.ping_state[c] = P_WAIT
            else:  # P_WAIT
                self.insert_send_out[c] = 0
                ret_abs = abs(int(ins_ret[c]))
                if ret_abs > int(ping_thresh):
                    lat = self.ping_cnt[c] + (1 if self.ping_latency_off_by_one else 0)
                    self.ping_latency[c] = lat
                    self.ping_valid[c] = 1
                    self.ping_timeout[c] = 0
                    ping_done[c] = 1
                    self.ping_state[c] = P_IDLE
                    self.ping_cnt[c] = 0
                elif self.ping_cnt[c] >= self.cfg.ping_timeout_samples:
                    self.ping_timeout[c] = 1
                    self.ping_state[c] = P_IDLE
                    self.ping_cnt[c] = 0
                else:
                    self.ping_cnt[c] += 1

        self.wr_ptr = (self.wr_ptr + 1) & (md - 1)
        if self.fill_cnt < md:
            self.fill_cnt += 1

        # Post-edge combinational PDC outputs reflect updated ping_latency
        l_ins_post = [int(ext_l[c]) if use_ext[c] else self.ping_latency[c] for c in range(n)]
        l_max_post, target_d_post, pdc_clamped_post = compute_pdc(
            l_int,
            l_ins_post,
            pdc_bus_en,
            ch_en,
            cap,
            d_man,
            max_delay=md,
            pdc_ignore_cap=self.pdc_ignore_cap,
            pdc_ignore_bus_en=self.pdc_ignore_bus_en,
        )

        return StepOutput(
            audio_out=audio_out,
            in_sat_flag=in_sat,
            sat_flag=sat_flag,
            group_l_max=l_max_post,
            target_delay=list(target_d_post),
            active_delay=list(self.cur_delay),
            pdc_clamped=[int(v) for v in pdc_clamped_post],
            xfade_active=list(self.xfade_active),
            xfade_pos=list(self.xfade_pos),
            insert_send_out=list(self.insert_send_out),
            ping_busy=[int(s != P_IDLE) for s in self.ping_state],
            ping_mute=[int(s != P_IDLE) for s in self.ping_state],
            ping_done=ping_done,
            ping_timeout=list(self.ping_timeout),
            ping_valid=list(self.ping_valid),
            ping_latency=list(self.ping_latency),
            mix_pos=mix_pos_list,
        )


def run_sequence(
    x_q: np.ndarray,
    *,
    d_manual_seq: Optional[np.ndarray] = None,
    pdc_bus_en: bool = False,
    pdc_ch_en: Optional[list[bool]] = None,
    pdc_cap: Optional[int] = None,
    l_internal: Optional[list[int]] = None,
    insert_lat_use_ext: Optional[list[bool]] = None,
    ext_insert_latency: Optional[list[int]] = None,
    cfg: Optional[EngineConfig] = None,
    **model_kw,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Run an (N, N_CH) Q1.23 sequence through PdcDelayPingModel.

    Returns (y, sat_flag, mix_pos).
    """
    n_smp, n_ch = x_q.shape
    c = cfg or EngineConfig(n_ch=n_ch)
    model = PdcDelayPingModel(c, **model_kw)
    y_dtype = np.float64 if model.use_float else np.int64
    y = np.zeros((n_smp, n_ch), dtype=y_dtype)
    sat = np.zeros((n_smp, n_ch), dtype=np.int64)
    mpos = np.zeros((n_smp, n_ch), dtype=np.int64)
    for n in range(n_smp):
        dman = d_manual_seq[n].tolist() if d_manual_seq is not None else [0] * n_ch
        out = model.step_sample(
            x_q[n].tolist(),
            pdc_bus_en=pdc_bus_en,
            pdc_ch_en=pdc_ch_en,
            pdc_cap=pdc_cap,
            l_internal=l_internal,
            insert_lat_use_ext=insert_lat_use_ext,
            ext_insert_latency=ext_insert_latency,
            d_manual=dman,
        )
        y[n] = out.audio_out
        sat[n] = out.sat_flag
        mpos[n] = out.mix_pos
    return y, sat, mpos
