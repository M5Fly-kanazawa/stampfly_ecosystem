"""
ident_core.py — pooled Welch H1 estimation for the manual ALT_HOLD sweeps.
手動 ALT_HOLD スティックスイープの Welch H1 周波数応答推定（複数ログ・複数軸のプール）。
"""
import numpy as np
from ls_common import *

NPERSEG = 512        # 10.24 s at 50 Hz -> df = 0.0977 Hz / 50Hz で 10.24 秒
OVERLAP = 0.75
FS = 50.0
COH_MIN = 0.5


def airborne_window(c, margin_s=1.5, tof_min=0.25):
    """Index range of continuous airborne ALT_HOLD flight / 連続した ALT_HOLD 飛行区間"""
    ok = (c["tof"] > tof_min) & (c["mode"] == 2)
    idx = np.where(ok)[0]
    if len(idx) == 0:
        return None
    a, b = idx[0] + int(margin_s * FS), idx[-1] - int(1.0 * FS)
    return (a, b) if b - a > NPERSEG else None


def segments(sig_list, a, b):
    """Yield windowed, linearly-detrended segments of several signals
    複数信号の窓掛け・線形トレンド除去済みセグメントを返す"""
    step = int(NPERSEG * (1 - OVERLAP))
    win = np.hanning(NPERSEG)
    t = np.arange(NPERSEG)
    for s in range(a, b - NPERSEG + 1, step):
        out = []
        for x in sig_list:
            seg = x[s:s + NPERSEG]
            p = np.polyfit(t, seg, 1)
            out.append((seg - np.polyval(p, t)) * win)
        yield out


class Acc:
    """Accumulates Pxx, Pyy, Pxy over segments / セグメントを跨いで Pxx,Pyy,Pxy を蓄積"""
    def __init__(self):
        self.pxx = 0; self.pyy = 0; self.pxy = 0; self.n = 0

    def add(self, x, y):
        X = np.fft.rfft(x); Y = np.fft.rfft(y)
        self.pxx = self.pxx + np.abs(X) ** 2
        self.pyy = self.pyy + np.abs(Y) ** 2
        self.pxy = self.pxy + np.conj(X) * Y
        self.n += 1

    def merge(self, o):
        self.pxx = self.pxx + o.pxx; self.pyy = self.pyy + o.pyy
        self.pxy = self.pxy + o.pxy; self.n += o.n

    def H1(self):
        H = self.pxy / self.pxx
        coh = np.abs(self.pxy) ** 2 / (self.pxx * self.pyy)
        return H, coh


FREQ = np.fft.rfftfreq(NPERSEG, 1 / FS)


def axis_signals(c, axis):
    """Per-axis signals in the heading frame (forward/right).
    axis 0 = roll -> right (East at yaw 0): tilt_eff = roll,  a = a_right
    axis 1 = pitch-> forward (North)     : tilt_eff = -pitch, a = a_fwd
    機体進行方向(heading)座標系の軸別信号。pitch は前進加速度が -g·pitch なので符号反転。"""
    yaw = c["eul"][:, 2]
    cy, sy = np.cos(yaw), np.sin(yaw)

    def hdg(v):  # NED (N,E) -> (fwd,right)
        return cy * v[:, 0] + sy * v[:, 1], -sy * v[:, 0] + cy * v[:, 1]

    fw_a_e, rt_a_e = hdg(c["a_eskf"]); fw_a_g, rt_a_g = hdg(c["a_gyro"]); fw_v, rt_v = hdg(c["vel"])
    if axis == 0:
        return dict(ref=c["ref"][:, 0], tilt=c["eul"][:, 0], tilt_g=c["eul_g"][:, 0],
                    a_eskf=rt_a_e, a_gyro=rt_a_g, v=rt_v)
    return dict(ref=-c["ref"][:, 1], tilt=-c["eul"][:, 1], tilt_g=-c["eul_g"][:, 1],
                a_eskf=fw_a_e, a_gyro=fw_a_g, v=fw_v)


# estimate keys: name -> (input key, output key)
PAIRS = {
    "alpha":      ("ref",  "tilt"),    # angle_ref -> ESKF tilt
    "alpha_g":    ("ref",  "tilt_g"),  # angle_ref -> gyro-integrated tilt
    "gam_eskf":   ("tilt", "a_eskf"),  # tilt -> accel (accelerometer rotated by ESKF att)
    "gam_gyro":   ("tilt_g", "a_gyro"),# gyro-tilt -> accel (rotated by gyro att)
    "gam_v":      ("tilt", "v"),       # tilt -> ESKF velocity (divide by jw later)
    "Pa_acc":     ("ref",  "a_gyro"),  # angle_ref -> accel direct
    "Pv":         ("ref",  "v"),       # angle_ref -> ESKF velocity direct
}


def pooled(logs=SWEEP_LOGS, axes=(0, 1)):
    """Return {axis_or_'pool': {pair: Acc}} / 軸別とプールの Acc を返す"""
    res = {0: {k: Acc() for k in PAIRS}, 1: {k: Acc() for k in PAIRS}}
    info = []
    for st in logs:
        c = channels_50hz(st)
        w = airborne_window(c)
        if w is None:
            info.append((st, None)); continue
        a, b = w
        info.append((st, (a / FS, b / FS)))
        for ax in axes:
            sg = axis_signals(c, ax)
            keys = list(sg.keys())
            for seg in segments([sg[k] for k in keys], a, b):
                d = dict(zip(keys, seg))
                for name, (ik, ok) in PAIRS.items():
                    res[ax][name].add(d[ik], d[ok])
    pool = {k: Acc() for k in PAIRS}
    for ax in axes:
        for k in PAIRS:
            pool[k].merge(res[ax][k])
    res["pool"] = pool
    return res, info
