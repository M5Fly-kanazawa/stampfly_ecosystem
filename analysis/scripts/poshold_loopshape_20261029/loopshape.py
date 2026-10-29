"""
loopshape.py — frequency-domain loop analysis of the POS_HOLD cascade.
POS_HOLD カスケードの周波数領域ループ解析。

Block structure (per horizontal axis; both axes identical) / 構造（水平1軸）:

    p_sp --(+)-->[C_p]--v_sp-->(+)-->[C_v]--a_cmd--->[ /g ]--tilt_cmd-->[ M(s)·g ]--> a --1/s--> v --1/s--> p
           (-)                (-)                                                        |           |
            ^                  ^----[F(s)]--- v_meas (+ noise n) <------------------------+-----------+
            +---------------------------------------- p ----------------------------------------------

Because C_v outputs an acceleration [m/s^2] and the firmware divides by g to get the tilt, the
plant seen from a_cmd to v is  P_v(s) = M(s)/s  with  M = (acceleration per unit tilt)/g
(= K e^{-Ls} for the design model).  g cancels.
C_v は加速度[m/s^2]を出し、ファームは /g で傾きにするので、a_cmd→v のプラントは M(s)/s（g は相殺）。
"""
import numpy as np

G = 9.80665
RAD2DEG = 180.0 / np.pi
FGRID = np.logspace(-3, 1.7, 6000)          # [Hz] 0.001 .. 50 Hz
WGRID = 2 * np.pi * FGRID


class Ctrl:
    """Candidate controller set / 候補コントローラ一式
    pos_kp, pos_ti : position PI (firmware PID, td=0)
    vel_kp, vel_ti : velocity PI
    lag            : None or (beta, fz_hz): extra lag section  beta*(1+s/wz)/(1+s*beta/wz)
                     DC gain beta, HF gain 1, zero at fz  (low-frequency gain boost)
    lpf_hz         : None or fc [Hz]: 1st-order LPF on the velocity FEEDBACK (noise filter)
    """
    def __init__(self, name, pos_kp=0.4, pos_ti=5.0, vel_kp=3.0, vel_ti=2.0, lag=None, lpf_hz=None, note=""):
        self.name, self.pos_kp, self.pos_ti = name, pos_kp, pos_ti
        self.vel_kp, self.vel_ti, self.lag, self.lpf_hz, self.note = vel_kp, vel_ti, lag, lpf_hz, note

    def Cp(self, w):
        return self.pos_kp * (1 + 1 / (self.pos_ti * 1j * w))

    def Cv(self, w):
        s = 1j * w
        c = self.vel_kp * (1 + 1 / (self.vel_ti * s))
        if self.lag is not None:
            beta, fz = self.lag
            wz = 2 * np.pi * fz
            c = c * beta * (1 + s / wz) / (1 + s * beta / wz)
        return c

    def F(self, w):
        if self.lpf_hz is None:
            return np.ones_like(w, dtype=complex)
        return 1 / (1 + 1j * w / (2 * np.pi * self.lpf_hz))

    def label(self):
        s = f"pos {self.pos_kp:g}/{self.pos_ti:g}, vel {self.vel_kp:g}/{self.vel_ti:g}"
        if self.lag:
            s += f", lag b={self.lag[0]:g} fz={self.lag[1]:g}Hz"
        if self.lpf_hz:
            s += f", LPF {self.lpf_hz:g}Hz"
        return s


# ----- plants: M(jw) = acceleration per unit tilt command / g -----
def M_design(K, L=0.15):
    return lambda w: K * np.exp(-1j * w * L)


def M_design_drag(K, L=0.15, kd=0.5):
    """Design model with aerodynamic drag: a = g K tilt(t-L) - kd v  ->  M = K e^{-Ls} s/(s+kd)
    抗力付き設計モデル（a = gK·tilt - kd·v）"""
    return lambda w: K * np.exp(-1j * w * L) * (1j * w) / (1j * w + kd)


def M_fit(K0, L, fz, fp):
    return lambda w: K0 * np.exp(-1j * w * L) * (1 + 1j * w / (2 * np.pi * fz)) / (1 + 1j * w / (2 * np.pi * fp))


def loops(c: Ctrl, M, w=WGRID):
    """Return dict with L_v, T_v, S_v, L_p and noise->a_cmd transfer / 各ループ伝達関数"""
    s = 1j * w
    P = M(w) / s                      # a_cmd -> v
    Cv, Cp, F = c.Cv(w), c.Cp(w), c.F(w)
    Lv = Cv * P * F                   # velocity loop broken at the measurement
    Sv = 1 / (1 + Lv)
    Tv_true = Cv * P / (1 + Lv)       # v_sp -> true v
    Lp = Cp * Tv_true / s             # position loop broken at C_p output (velocity loop closed)
    n2a = -Cv * F * Sv                # velocity-measurement noise -> a_cmd  [m/s^2 per m/s]
    return dict(w=w, Lv=Lv, Sv=Sv, Lp=Lp, n2a=n2a, Tv=Tv_true)


def _unwrap_from_minus180(L):
    ph = np.unwrap(np.angle(L))
    # bring the low-frequency start into (-360, 0], branch of -180 for type-2 loops
    ph = ph - 2 * np.pi * np.floor((ph[0] + np.pi / 4) / (2 * np.pi) + 0.0) if False else ph
    k = np.round((ph[0] + np.pi) / (2 * np.pi))
    return ph - 2 * np.pi * k            # make the start near -pi


def margins(L, w=WGRID):
    """Phase margin at the HIGHEST downward |L|=1 crossing (conservative), gain margins at
    -180 deg crossings.  Phase branch: starts near -180 deg for type-2 loops.
    最高周波数側の |L|=1 下向き交差で位相余裕（保守側）。-180°交差でゲイン余裕。"""
    mag = np.abs(L)
    ph = _unwrap_from_minus180(L)
    out = dict(wc=np.nan, PM=np.nan, GM_up_db=np.inf, w_gm=np.nan, GM_low_db=np.inf, w_gml=np.nan)
    down = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(down):
        i = down[-1]
        f = (1 - mag[i]) / (mag[i + 1] - mag[i]) if mag[i + 1] != mag[i] else 0   # linear interp
        phc = ph[i] + f * (ph[i + 1] - ph[i])
        out["wc"] = w[i] + f * (w[i + 1] - w[i])
        out["PM"] = float(np.degrees(phc) + 180.0)
    elif mag[0] < 1:
        out["PM"] = np.nan
    # -180 crossings (phase curve passes -pi)
    d = ph + np.pi
    cr = np.where(np.sign(d[:-1]) != np.sign(d[1:]))[0]
    for i in cr:
        f = d[i] / (d[i] - d[i + 1])
        wg = w[i] + f * (w[i + 1] - w[i])
        mg = mag[i] + f * (mag[i + 1] - mag[i])
        gm_db = -20 * np.log10(mg)
        if d[i] > 0 and d[i + 1] < 0:         # downward crossing -> upper gain margin
            if gm_db < out["GM_up_db"]:
                out["GM_up_db"], out["w_gm"] = gm_db, wg
        else:                                 # upward crossing -> lower (gain-reduction) margin
            if abs(gm_db) < abs(out["GM_low_db"]) or np.isinf(out["GM_low_db"]):
                out["GM_low_db"], out["w_gml"] = gm_db, wg
    return out


def sens_stats(Sv, w=WGRID):
    """Peak |S| and its frequency, and the frequency band(s) where |S|>1 / |S| ピークと |S|>1 の帯域"""
    a = np.abs(Sv)
    i = int(np.argmax(a))
    above = a > 1
    band = (np.nan, np.nan)
    if above.any():
        idx = np.where(above)[0]
        band = (w[idx[0]] / 2 / np.pi, w[idx[-1]] / 2 / np.pi)
    return float(a[i]), float(w[i] / 2 / np.pi), band


def noise_to_tilt_deg_per_mps(n2a, w, f_hz):
    """|C_v F S| / g in deg per (m/s) at f_hz / 周波数 f での 速度ノイズ→傾き指令 [deg/(m/s)]"""
    k = int(np.argmin(np.abs(w / 2 / np.pi - f_hz)))
    return float(np.abs(n2a[k]) / G * RAD2DEG)


# ----- exact closed-loop stability via Pade(4) of the delay -----
def pade_delay_poly(L, n=4):
    from math import factorial
    num = np.array([(-1) ** k * factorial(2 * n - k) * factorial(n) / (factorial(2 * n) * factorial(k) * factorial(n - k)) * L ** k
                    for k in range(n + 1)])
    den = np.array([factorial(2 * n - k) * factorial(n) / (factorial(2 * n) * factorial(k) * factorial(n - k)) * L ** k
                    for k in range(n + 1)])
    return num[::-1], den[::-1]       # highest power first


def cascade_stable(c: Ctrl, K0, L, fz=None, fp=None):
    """Closed-loop poles of the full cascade with the plant K0 e^{-Ls}[(1+s/wz)/(1+s/wp)]
    (delay by Pade(4)).  Returns max real part [1/s]. 全カスケードの閉ループ極の最大実部。"""
    pm = np.polymul
    nd, dd = pade_delay_poly(L)
    # plant M(s)
    Mn, Md = K0 * nd, dd
    if fz is not None:
        wz, wp = 2 * np.pi * fz, 2 * np.pi * fp
        Mn = pm(Mn, [1 / wz, 1]); Md = pm(Md, [1 / wp, 1])
    # a_cmd -> v:  M/s ; v -> p: 1/s
    # C_v = vel_kp (Ti s + 1)/(Ti s) [* lag]
    Cvn, Cvd = c.vel_kp * np.array([c.vel_ti, 1.0]), np.array([c.vel_ti, 0.0])
    if c.lag:
        beta, fzl = c.lag
        wzl = 2 * np.pi * fzl
        Cvn = pm(Cvn, beta * np.array([1 / wzl, 1])); Cvd = pm(Cvd, [beta / wzl, 1])
    Fn, Fd = np.array([1.0]), np.array([1.0])
    if c.lpf_hz:
        Fd = np.array([1 / (2 * np.pi * c.lpf_hz), 1])
    Cpn, Cpd = c.pos_kp * np.array([c.pos_ti, 1.0]), np.array([c.pos_ti, 0.0])
    # loop: velocity inner loop char poly: Cvd*Md*s*Fd + Cvn*Mn*Fn
    s1 = np.array([1.0, 0.0])
    inner_den = np.polyadd(pm(pm(Cvd, Md), pm(s1, Fd)), pm(pm(Cvn, Mn), Fn))
    # Tv = Cvn Mn Fd / inner_den  (v_sp -> v) ; position char poly: Cpd*s*inner_den + Cpn*Tv_num ... (L_p = Cp*Tv/s)
    Tv_num = pm(pm(Cvn, Mn), Fd)
    ch = np.polyadd(pm(pm(Cpd, s1), inner_den), pm(Cpn, Tv_num))
    return float(np.max(np.roots(ch).real))
