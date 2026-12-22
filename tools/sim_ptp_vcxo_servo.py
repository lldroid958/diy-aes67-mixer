#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# sim_ptp_vcxo_servo.py -- Milestone M2 closed-loop plant simulation for
# ptp_vcxo_pi_servo (ECO-001 / GAP-01: Artix-7 owns the VCXO DAC).
# -----------------------------------------------------------------------------
import numpy as np

GAIN_FRAC = 16
KP_Q_DEFAULT = 12886
KI_Q_DEFAULT = 966
LOCK_THRESH_NS = 500
UNLOCK_THRESH_NS = 1000
LOCK_COUNT_DEFAULT = 64
P_BLANK_UPDATES = 8
PHASE_CLAMP_NS = 1_000_000
KVCO_PPM_PER_LSB = 100.0 / 65536.0
JITTER_RMS_NS = 150.0


class PtpVcxoPiServoTwin:
    """Bit-accurate mirror of ptp_vcxo_pi_servo.sv (integer-only)."""

    def __init__(self, rate_shift=4, kp_q=KP_Q_DEFAULT, ki_q=KI_Q_DEFAULT,
                 max_step_lsb=256, lock_count=LOCK_COUNT_DEFAULT,
                 phase_clamp_ns=PHASE_CLAMP_NS, lock_thresh_ns=LOCK_THRESH_NS,
                 unlock_thresh_ns=UNLOCK_THRESH_NS, p_blank_updates=P_BLANK_UPDATES):
        self.clamp = phase_clamp_ns
        self.lock_thr = lock_thresh_ns
        self.unlock_thr = unlock_thresh_ns
        self.lock_count = lock_count
        self.p_blank = p_blank_updates
        self.acc_frac = GAIN_FRAC + rate_shift
        self.int_lim = 32768 << self.acc_frac
        self.kp_q = kp_q
        self.ki_q = ki_q
        self.max_step = max_step_lsb
        self.reset()

    def reset(self):
        self.dac = 0x8000
        self.acc = 0
        self.lock_cnt = 0
        self.blank = 0
        self.locked = False
        self.sat_hi = False
        self.sat_lo = False
        self.dac_valid = False

    def step(self, sample_valid, phase_err_ns, holdover_en=False, gm_switch_pulse=False):
        self.dac_valid = False
        if holdover_en:
            return
        if gm_switch_pulse:
            self.locked = False
            self.lock_cnt = 0
            self.blank = self.p_blank
        if not sample_valid:
            return
        e = int(phase_err_ns)
        if e > self.clamp:
            e = self.clamp
        elif e < -self.clamp:
            e = -self.clamp
        err = -e
        blank_active = (self.blank != 0) or gm_switch_pulse
        p = 0 if blank_active else (err * self.kp_q) >> GAIN_FRAC
        i = self.acc >> self.acc_frac
        raw = 32768 + p + i
        sat_hi = raw > 65535
        sat_lo = raw < 0
        integ_en = not ((sat_hi and err > 0) or (sat_lo and err < 0))
        acc = self.acc + (err * self.ki_q if integ_en else 0)
        if acc > self.int_lim:
            acc = self.int_lim
        elif acc < -self.int_lim:
            acc = -self.int_lim
        self.acc = acc
        target = 65535 if sat_hi else (0 if sat_lo else raw)
        nxt = target
        if self.max_step != 0:
            up = self.dac + self.max_step
            dn = max(0, self.dac - self.max_step)
            if target > up:
                nxt = up
            elif target < dn:
                nxt = dn
        self.dac = nxt
        self.dac_valid = True
        self.sat_hi = sat_hi
        self.sat_lo = sat_lo
        if self.blank != 0 and not gm_switch_pulse:
            self.blank -= 1
        if gm_switch_pulse:
            self.locked = False
            self.lock_cnt = 0
        elif e >= self.unlock_thr or e <= -self.unlock_thr:
            self.locked = False
            self.lock_cnt = 0
        elif -self.lock_thr < e < self.lock_thr:
            old = self.lock_cnt
            if old < self.lock_count:
                self.lock_cnt = old + 1
            if old >= self.lock_count - 1:
                self.locked = True
        else:
            self.lock_cnt = 0


def thermal_ppm(t):
    return 0.3 * np.sin(2.0 * np.pi * t / 900.0) + 0.05 * np.sin(2.0 * np.pi * t / 137.0)


class VcxoPlant:
    def __init__(self, crystal_ppm=15.0):
        self.phase_ns = 0.0
        self.crystal0 = crystal_ppm
        self.gm_offset_ns = 0.0

    def freq_ppm(self, code, t):
        return self.crystal0 + thermal_ppm(t) + (code - 32768) * KVCO_PPM_PER_LSB

    def advance(self, code, t, dt):
        f = self.freq_ppm(code, t)
        self.phase_ns += f * 1000.0 * dt
        return f

    def measure(self, rng):
        return int(round(self.phase_ns + self.gm_offset_ns + rng.normal(0.0, JITTER_RMS_NS)))


def closed_loop(rate_shift, seed=12345, lock_count=None, gm_step_ns=-3000.0):
    fs = 2 ** rate_shift
    dt = 1.0 / fs
    lc = LOCK_COUNT_DEFAULT if lock_count is None else lock_count
    servo = PtpVcxoPiServoTwin(rate_shift=rate_shift, lock_count=lc,
                               max_step_lsb=4096 >> rate_shift)
    plant = VcxoPlant()
    rng = np.random.default_rng(seed)
    prev = servo.dac
    acq = gm_relock = relock = None
    steady, gm_peak, hold_df, hold_drift = [], 0.0, 0.0, None
    hold_code = hold_f0 = hold_ph0 = None
    max_delta = 0
    for k in range(int(1100 * fs)):
        t = k * dt
        hold = 800.0 <= t < 860.0
        gm = (k == int(600 * fs))
        if gm:
            plant.gm_offset_ns += gm_step_ns
        if k == int(800 * fs):
            hold_code = servo.dac
            hold_f0 = plant.freq_ppm(servo.dac, t)
            hold_ph0 = plant.phase_ns
        if k == int(860 * fs):
            hold_drift = abs(plant.phase_ns - hold_ph0)
        servo.step(True, plant.measure(rng), holdover_en=hold, gm_switch_pulse=gm)
        assert 0 <= servo.dac <= 65535
        if hold:
            assert servo.dac == hold_code, "holdover DAC glitch"
            assert not servo.dac_valid
        else:
            d = abs(servo.dac - prev)
            max_delta = max(max_delta, d)
            assert d <= servo.max_step, "slew-rate limit violated"
        prev = servo.dac
        f = plant.advance(servo.dac, t, dt)
        if hold:
            hold_df = max(hold_df, abs(f - hold_f0))
        err_true = plant.phase_ns + plant.gm_offset_ns
        if acq is None and servo.locked and abs(err_true) < 1000.0:
            acq = t
        if 300.0 <= t < 600.0:
            steady.append(plant.phase_ns)
        if 600.0 <= t < 800.0:
            gm_peak = max(gm_peak, abs(err_true))
            if gm_relock is None and servo.locked and abs(err_true) < 1000.0:
                gm_relock = t - 600.0
        if t >= 860.0 and relock is None and servo.locked and abs(err_true) < 1000.0:
            relock = t - 860.0
    s = np.array(steady)
    rms = float(np.sqrt(np.mean(s ** 2)))
    peak = float(np.max(np.abs(s)))
    res_ppm = float((s[-1] - s[0]) / (len(s) * dt) / 1000.0)
    return dict(fs=fs, acq=acq, rms=rms, peak=peak, res_ppm=res_ppm,
                gm_relock=gm_relock, gm_peak=gm_peak, hold_df=hold_df,
                hold_drift=hold_drift, relock=relock, max_delta=max_delta,
                locked_end=servo.locked)


def rail_windup_scenario():
    servo = PtpVcxoPiServoTwin(rate_shift=4, max_step_lsb=256)
    plant = VcxoPlant()
    rng = np.random.default_rng(777)
    for _ in range(4000):
        servo.step(True, plant.measure(rng))
        plant.advance(servo.dac, 0.0, 1.0 / 16.0)
    assert servo.locked
    learned = servo.acc
    for _ in range(400):
        servo.step(True, 50_000_000)
    assert servo.dac == 0 and servo.sat_lo
    assert servo.acc == learned, "integrator wound up at low rail"
    servo.step(True, -50_000_000)
    assert servo.dac == 256 and servo.sat_hi, "stuck at low rail after reversal"
    for _ in range(399):
        servo.step(True, -50_000_000)
    assert servo.dac == 65535 and servo.sat_hi
    assert servo.acc == learned, "integrator wound up at high rail"
    for _ in range(300):
        servo.step(True, 0)
    assert servo.dac == 32768 + (learned >> 20), "learned frequency estimate lost"
    assert not servo.sat_hi and not servo.sat_lo
    d0 = servo.dac
    for _ in range(200):
        servo.step(True, 0)
    assert servo.dac == d0, "idle DAC toggling (limit cycle)"
    return learned / 2 ** 20


def main():
    print("PTPv2 -> 24.576 MHz VCXO 16-bit DAC PI servo -- Milestone M2 plant sim")
    print(f"kp_q={KP_Q_DEFAULT} (Q0.16), ki_q={KI_Q_DEFAULT} (Q0.16, 1 Hz ref), "
          f"jitter={JITTER_RMS_NS:.0f} ns RMS, crystal=+15 ppm, thermal=+/-0.3 ppm")
    for rs, lc in ((4, 64), (0, 16), (7, 64)):
        r = closed_loop(rs, lock_count=lc)
        print(f"\n[fs={r['fs']:3d} Hz] acquisition={r['acq']:.1f} s | "
              f"steady RMS={r['rms']:.1f} ns peak={r['peak']:.1f} ns | "
              f"residual={r['res_ppm'] * 1e3:.4f} ppb")
        print(f"          GM step: relock={r['gm_relock']:.1f} s peak={r['gm_peak']:.0f} ns | "
              f"holdover 60 s: df={r['hold_df']:.4f} ppm drift={r['hold_drift'] / 1e3:.2f} us | "
              f"post-holdover relock={r['relock']:.1f} s | max DAC step={r['max_delta']} LSB")
        assert r['acq'] is not None and r['acq'] < (300.0 if rs == 0 else 180.0)
        assert r['peak'] < 1000.0
        assert r['rms'] < 300.0
        assert abs(r['res_ppm']) < 1.0
        assert r['gm_relock'] is not None and r['gm_relock'] < 150.0
        assert r['gm_peak'] < 10_000.0
        assert r['hold_df'] < 1.0
        assert r['hold_drift'] < 25_000.0
        assert r['relock'] is not None and r['relock'] < 150.0
        assert r['locked_end']
    learned = rail_windup_scenario()
    print(f"\nrail anti-windup: integrator preserved at {learned:.2f} LSB "
          f"through both rails; prompt reversal; quiet idle stable")
    print("\nSIM_PTP_VCXO_SERVO: PASS")


if __name__ == "__main__":
    main()
