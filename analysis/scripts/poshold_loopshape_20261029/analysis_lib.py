"""
analysis_lib.py — metric evaluation of one candidate controller (frequency + time domain).
候補コントローラ1つの評価（周波数領域・時間領域）。
"""
import json
import os
import numpy as np
from loopshape import *
import timesim as ts

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
DESIGN_K = [0.3, 0.4, 0.7, 1.0]
SCAN_K = np.round(np.arange(0.2, 1.2001, 0.05), 3)
L_DESIGN = 0.15
PM_MIN, GM_MIN_DB, NOISE_RATIO_MAX = 45.0, 8.0, 2.0 / 3.0
# a coarser grid for the big search / 探索用の粗い周波数格子
W_SEARCH = 2 * np.pi * np.logspace(-2.3, 1.5, 1500)


def load_models():
    m = json.load(open(os.path.join(OUT, "measured_model.json")))
    models = {}
    for key, tag in (("pool", "meas_pool"), ("roll", "meas_roll"), ("pitch", "meas_pitch")):
        p = m[key]["Pa_vel"]
        models[tag] = (M_fit(p["K0"], p["L"], p["fz"], p["fp"]), p)
    p = m["pool"]["Pa_acc"]
    models["meas_acc_pool"] = (M_fit(p["K0"], p["L"], p["fz"], p["fp"]), p)
    return models


MODELS = None


def models():
    global MODELS
    if MODELS is None:
        MODELS = load_models()
    return MODELS


def design_block(c, w=WGRID, with_scan=False):
    """Position-loop PM on the design model for the 4 K values (+ scan) / 設計モデルの位置ループ PM"""
    res = {}
    for K in DESIGN_K:
        r = loops(c, M_design(K, L_DESIGN), w)
        res[f"posPM_K{K}"] = margins(r["Lp"], w)["PM"]
        mv = margins(r["Lv"], w)
        res[f"velPM_K{K}"] = mv["PM"]
        res[f"velGM_K{K}"] = mv["GM_up_db"]
    if with_scan:
        scan = []
        for K in SCAN_K:
            r = loops(c, M_design(K, L_DESIGN), w)
            scan.append(margins(r["Lp"], w)["PM"])
        res["scan"] = np.array(scan)
    return res


def measured_block(c, w=WGRID, tag="meas_pool", fpsd=None, phi_n=None):
    M = models()[tag][0]
    r = loops(c, M, w)
    mv = margins(r["Lv"], w)
    mp = margins(r["Lp"], w)
    sp, fpk, band = sens_stats_contig(r["Sv"], w)
    out = dict(vel_wc_hz=mv["wc"] / 2 / np.pi, vel_PM=mv["PM"], vel_GM_db=mv["GM_up_db"],
               vel_GM_hz=mv["w_gm"] / 2 / np.pi, S_peak=sp, S_peak_hz=fpk, S_gt1_lo=band[0], S_gt1_hi=band[1],
               n2t_1Hz=noise_to_tilt_deg_per_mps(r["n2a"], w, 1.0), pos_PM_meas=mp["PM"],
               S_at_0p1Hz=float(np.abs(r["Sv"][np.argmin(np.abs(w / 2 / np.pi - 0.1))])))
    if phi_n is not None:
        wp = 2 * np.pi * fpsd
        rr = loops(c, M, wp)
        t2 = np.abs(rr["n2a"]) ** 2 / G ** 2 * phi_n          # (rad)^2/Hz
        df = np.gradient(fpsd)
        for lo, hi, nm in ((0.1, 3.0, "03"), (0.1, 20.0, "20"), (0.7, 2.0, "wobble")):
            sel = (fpsd >= lo) & (fpsd <= hi)
            out[f"tilt_rms_deg_{nm}"] = float(np.degrees(np.sqrt(np.sum(t2[sel] * df[sel]))))
    return out


def sens_stats_contig(Sv, w):
    """Peak of |S|, and the contiguous band around the peak where |S|>1 (up to 10 Hz)
    |S| のピークと、ピークを含む連続した |S|>1 の帯域。"""
    a = np.abs(Sv)
    f = w / 2 / np.pi
    lim = f <= 10.0
    ia = np.where(lim)[0]
    i = ia[np.argmax(a[ia])]
    lo = i
    while lo > 0 and a[lo - 1] > 1:
        lo -= 1
    hi = i
    while hi < len(a) - 1 and a[hi + 1] > 1:
        hi += 1
    return float(a[i]), float(f[i]), (float(f[lo]), float(f[hi]))


def robust_gm(c, w=WGRID):
    """Worst velocity-loop upper GM over the set of measured models / 実測モデル群での最悪 GM"""
    out = {}
    for tag in models():
        r = loops(c, models()[tag][0], w)
        out[tag] = margins(r["Lv"], w)["GM_up_db"]
    return out


def time_metrics(c, K, noise=None, quick=False):
    """Time-domain metrics on the design model with gain K (or K="meas": the measured pooled plant)
    設計モデル(K)、または K="meas"（実測の合成プラント）での時間応答指標"""
    res = {}
    kw = {}
    if K == "meas":
        p = models()["meas_pool"][1]
        kw = dict(plant_fit=(p["K0"], p["L"], p["fz"], p["fp"]))
        K = p["K0"]
    # constant acceleration disturbance 0.17 m/s^2 (~1 deg of trim error) from t=1 s
    r = ts.simulate(c, K, T=25, a_dist=lambda t: 0.17 if t >= 1.0 else 0.0, **kw)
    res["accstep_peak_m"] = float(np.max(np.abs(r["p"])))
    if quick:
        return res
    # 0.3 m position step
    r = ts.simulate(c, K, T=40, p_sp=lambda t: 0.3 if t >= 1.0 else 0.0, **kw)
    p = r["p"]; t = r["t"]
    res["step_overshoot_pct"] = float(max(0.0, (p.max() - 0.3) / 0.3 * 100))
    out = np.where(np.abs(p - 0.3) > 0.03)[0]
    res["step_settle_s"] = float(t[out[-1]] - 1.0) if len(out) and out[-1] < len(t) - 1 else (np.inf if len(out) else 0.0)
    res["step_peak_tilt_deg"] = float(np.degrees(np.abs(r["tilt"]).max()))
    # 0.5 m/s gust (velocity impulse) at t=1 s
    r = ts.simulate(c, K, T=40, v_gust=(1.0, 0.5), **kw)
    p = r["p"]; t = r["t"]
    res["gust_peak_m"] = float(np.max(np.abs(p)))
    out = np.where(np.abs(p) > 0.03)[0]
    res["gust_return_s"] = float(t[out[-1]] - 1.0) if len(out) and out[-1] < len(t) - 1 else (np.inf if len(out) else 0.0)
    res["gust_peak_tilt_deg"] = float(np.degrees(np.abs(r["tilt"]).max()))
    if noise is not None:
        r = ts.simulate(c, K, T=len(noise) / ts.FS, noise=noise, **kw)
        k0 = int(5 * ts.FS)                      # drop the start-up / 立上がりを除く
        res["noise_pos_rms_mm"] = float(np.std(r["p"][k0:]) * 1000)
        res["noise_tilt_rms_deg"] = float(np.degrees(np.std(r["tilt"][k0:])))
    return res
