"""
noise_psd.py — velocity-estimate noise spectrum from steady POS_HOLD hover logs.
POS_HOLD 定常ホバーログから、速度推定ノイズのスペクトルを求める。

Method / 方法:
  1) Gains actually in effect are recovered from the data (implied_vel_kp): only logs whose velocity loop
     really ran at Kp = 3.0 are used for the noise model (20260622T173150, 20260717T224906, 231940, 20260718T022929).
  2) In closed loop v_meas = S (n + d_eq), S = 1/(1+L_v) of the CURRENT controller with the measured plant.
     Real hover motion d_eq cannot be separated from n with these logs, so
        Phi_n(f) = Phi_vmeas(f) / |S(f)|^2     for f >= 0.5 Hz            (UPPER BOUND on the noise)
     and below 0.5 Hz (where the real position-hold motion lives) Phi_n is held flat at its 0.5-0.8 Hz mean.
  3) The noise spectrum is the average of the forward and right velocity PSDs.
"""
import numpy as np
from hover_core import *
from loopshape import Ctrl, loops, WGRID
import analysis_lib as al

NOISE_LOGS = ["20260622T173150", "20260717T224906", "20260717T231940", "20260718T022929"]
F_FLAT = 0.5


def vel_psd(stamp):
    h = hover_data(stamp)
    f, pf = psd(h["v_f"]); _, pr = psd(h["v_r"])
    return f, 0.5 * (pf + pr), h


def deconvolved(stamp, cur=None, tag="meas_pool"):
    cur = cur or Ctrl("current")
    f, p, h = vel_psd(stamp)
    S = loops(cur, al.models()[tag][0], 2 * np.pi * np.maximum(f, 1e-3))["Sv"]
    pn = p / np.abs(S) ** 2
    flat = pn[(f >= F_FLAT) & (f <= 0.8)].mean()
    pn = np.where(f >= F_FLAT, pn, flat)
    pn[0] = pn[1]
    return f, pn, p, h


def pooled_noise(tag="meas_pool"):
    acc = None; wt = 0
    per = {}
    for st in NOISE_LOGS:
        f, pn, p, h = deconvolved(st, tag=tag)
        per[st] = (pn, p, h["dur"])
        acc = pn * h["dur"] if acc is None else acc + pn * h["dur"]
        wt += h["dur"]
    return f, acc / wt, per
