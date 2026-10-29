"""
timesim.py — discrete-time simulation of the POS_HOLD cascade at the firmware control rate.
ファームの制御周期（400 Hz）での POS_HOLD カスケードの離散時間シミュレーション。

Faithful to firmware / ファーム忠実な点:
  * PID.compute port (pid.hpp:81-157): trapezoidal integral, conditional-integration anti-windup, output clamp
  * position PI output clamp +-1.0 m/s (pid_controller.hpp:351), velocity PI clamp +-g*0.1745 m/s^2 (:255),
    then tilt = a/g, clamp +-0.1745 rad (pid_controller.cpp:1604-1612)
Extras for candidates that need new code / 新規コードが要る候補: lag section (Tustin), feedback LPF (Tustin).
Plant (design model): a = g*K*tilt(t-L), v' = a, p' = v  (no drag, as in the design model).
"""
import numpy as np
from loopshape import Ctrl

G = 9.80665
FS = 400.0
DT = 1.0 / FS
TILT_LIM = 0.1745
VEL_LIM = 1.0


class FwPID:
    """Port of sf::PID (td = 0) / sf::PID（td=0）の移植"""
    def __init__(self, kp, ti, limit):
        self.kp, self.ti, self.limit = kp, ti, limit
        self.integral = 0.0; self.prev_error = 0.0

    def compute(self, sp, meas, dt, limit_override=None):
        lim = self.limit
        err = sp - meas
        p = self.kp * err
        if self.ti >= 0.01:
            i_next = self.integral + (self.kp / self.ti) * (err + self.prev_error) * (dt * 0.5)
            out_test = p + i_next
            push_hi = out_test > lim and err > 0
            push_lo = out_test < -lim and err < 0
            if not (push_hi or push_lo):
                self.integral = i_next
            self.integral = min(max(self.integral, -lim), lim)
        self.prev_error = err
        out = p + self.integral
        return min(max(out, -lim), lim)


class Tustin1:
    """First-order section (b0 + b1 s)/(a0 + a1 s), Tustin / 1次系のTustin離散化"""
    def __init__(self, b0, b1, a0, a1, dt=DT):
        k = 2.0 / dt
        self.nb0 = (b0 + b1 * k); self.nb1 = (b0 - b1 * k)
        self.na0 = (a0 + a1 * k); self.na1 = (a0 - a1 * k)
        self.x1 = 0.0; self.y1 = 0.0; self.first = True

    def step(self, x):
        if self.first:
            self.x1 = x; self.y1 = x * (self.nb0 + self.nb1) / (self.na0 + self.na1); self.first = False
        y = (self.nb0 * x + self.nb1 * self.x1 - self.na1 * self.y1) / self.na0
        self.x1, self.y1 = x, y
        return y


def make_noise(freq, psd, n, seed=1, fs=FS):
    """Gaussian noise with one-sided PSD psd(freq) [unit^2/Hz], n samples / 片側PSD指定のガウスノイズ"""
    rng = np.random.default_rng(seed)
    f = np.fft.rfftfreq(n, 1 / fs)
    P = np.interp(f, freq, psd, left=psd[0], right=psd[-1])
    P[0] = 0.0
    amp = np.sqrt(P * fs * n / 2.0)
    X = amp * (rng.standard_normal(len(f)) + 1j * rng.standard_normal(len(f))) / np.sqrt(2)
    X[0] = 0
    return np.fft.irfft(X, n)


def simulate(c: Ctrl, K, T=30.0, L=0.15, p_sp=None, a_dist=None, v_gust=None, noise=None, p0=0.0, v0=0.0, plant_fit=None):
    """One axis. p_sp(t) callable or None (=0), a_dist(t) [m/s^2] callable, v_gust=(t0, dv) impulse on velocity,
    noise: array [m/s] added to the velocity measurement (length >= n).
    plant_fit=(K0, L, fz_hz, fp_hz): use the measured plant  g K0 e^{-Ls}(1+s/wz)/(1+s/wp)  instead of g K e^{-Ls}.
    Returns dict(t, p, v, tilt)."""
    n = int(T * FS)
    if plant_fit is not None:
        K0f, L, fzf, fpf = plant_fit
        wzf, wpf = 2 * np.pi * fzf, 2 * np.pi * fpf
        pf = Tustin1(K0f, K0f / wzf, 1.0, 1.0 / wpf)
    nd = int(round(L * FS))
    nb = nd + 1
    buf = np.zeros(nb)                   # tilt command delay line (circular) / 傾き指令の遅延バッファ（循環）
    pos_pid = FwPID(c.pos_kp, c.pos_ti, VEL_LIM)
    vel_lim = G * TILT_LIM
    vel_pid = FwPID(c.vel_kp, c.vel_ti, vel_lim if c.lag is None else 1e9)
    lag = None
    if c.lag is not None:
        beta, fz = c.lag
        wz = 2 * np.pi * fz
        lag = Tustin1(beta, beta / wz, 1.0, beta / wz)    # beta(1+s/wz)/(1+s beta/wz)
    lpf = Tustin1(1.0, 0.0, 1.0, 1 / (2 * np.pi * c.lpf_hz)) if c.lpf_hz else None
    p, v = p0, v0
    out = dict(t=np.arange(n) * DT, p=np.zeros(n), v=np.zeros(n), tilt=np.zeros(n))
    a_prev = 0.0
    gust_k = int(v_gust[0] * FS) if v_gust else -1
    for k in range(n):
        t = k * DT
        vm = v + (noise[k] if noise is not None else 0.0)
        if lpf is not None:
            vm = lpf.step(vm)
        sp = p_sp(t) if p_sp else 0.0
        vsp = pos_pid.compute(sp, p, DT)
        if lag is None:
            a_cmd = vel_pid.compute(vsp, vm, DT)
        else:
            # PI (no internal clamp) -> lag -> clamp; conditional integration on the previous final output
            err = vsp - vm
            pt = vel_pid.kp * err
            i_next = vel_pid.integral + (vel_pid.kp / vel_pid.ti) * (err + vel_pid.prev_error) * (DT * 0.5)
            sat_hi = a_prev >= vel_lim and err > 0
            sat_lo = a_prev <= -vel_lim and err < 0
            if not (sat_hi or sat_lo):
                vel_pid.integral = i_next
            vel_pid.prev_error = err
            a_cmd = lag.step(pt + vel_pid.integral)
            a_cmd = min(max(a_cmd, -vel_lim), vel_lim)
        a_prev = a_cmd
        tilt = min(max(a_cmd / G, -TILT_LIM), TILT_LIM)
        buf[k % nb] = tilt
        tilt_d = buf[(k - nd) % nb] if k >= nd else 0.0
        base = pf.step(tilt_d) if plant_fit is not None else K * tilt_d
        acc = G * base + (a_dist(t) if a_dist else 0.0)
        if k == gust_k:
            v += v_gust[1]
        v += acc * DT
        p += v * DT
        out["p"][k], out["v"][k], out["tilt"][k] = p, v, tilt
    return out
