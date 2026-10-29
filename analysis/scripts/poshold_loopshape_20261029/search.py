"""
search.py — grid search of controller parameters against the acceptance criteria.
合格基準に対する制御器パラメータのグリッド探索。

Families / 系統:
  A  PI only               (live `param set` – no firmware change)       pos_kp, pos_ti, vel_kp, vel_ti
  B  PI + lag section      (new code: one 1st-order section in vel loop)  + beta (LF gain boost), f_p (pole), fz = beta*f_p
  C  PI + feedback LPF     (new code: `position.vel_lpf_hz`)              + fc
  D  PI + lag + LPF (0.8/1.5/2.5 Hz) (new code)

Lag section:  beta (1 + s/wz) / (1 + s beta/wz)  = beta (1 + s/(beta wp)) ... : DC gain beta, HF gain 1, pole at f_p = fz/beta.
The velocity Kp is therefore the HIGH-frequency gain and beta*Kp the low-frequency gain.

Level 1 (task criteria) / 第1水準（依頼の合格基準）:
  (a) position-loop PM >= 45 deg for K = 0.3, 0.4, 0.7, 1.0 (design model, L = 0.15 s)
  (b) measured-plant velocity-loop upper GM >= 8 dB
  (c) 1 Hz velocity-noise -> tilt-command gain <= 2/3 of the current PI
Level 2 (added so that "passing" does not mean "fragile") / 第2水準（脆い解の排除のため追加）:
  (d) velocity-loop PM >= 30 deg on the design model K = 0.3..1.0 and >= 45 deg on the measured plant
  (e) exact closed-loop stability (Pade 4) for design K = 0.2 .. 1.2
  (f) worst-case GM >= 8 dB over the set of measured models (pooled / roll / pitch / accelerometer-based)
  (g) predicted broadband tilt-command RMS (0.1-20 Hz, measured-like noise) <= current
  (h) hold stiffness: peak position excursion for a 0.17 m/s^2 step disturbance <= 1.25 x current at K = 0.3 and 1.0
"""
import itertools
import multiprocessing as mp
import os
import numpy as np
from loopshape import *
import analysis_lib as al

GRID = dict(
    vel_kp=[1.0, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0],
    vel_ti=[1.5, 2.0, 3.0, 4.0],
    pos_kp=[0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5],
    pos_ti=[5.0, 10.0, 20.0],
    beta=[1.25, 1.5, 2.0, 3.0],
    fp=[0.2, 0.3, 0.45, 0.6, 0.9],
    lpf=[0.5, 0.8, 1.0, 1.5, 2.0, 3.0],
    lpf_d=[0.8, 1.5, 2.5],
)
VEL_PM_DESIGN_MIN = 30.0   # velocity-loop PM floor on the design model K = 0.3..1.0 [deg]
WOBBLE_BAND = (0.7, 2.0)   # [Hz] band of the ~1 Hz POS_HOLD wobble (poshold_wobble_velocity_noise.md 2.1)
STIFF_MAX = 1.25     # hold may be at most 25 % looser than the current PI (1.0 is unreachable together with (a)-(g); see README)


def families():
    g = GRID
    for vk, vt, pk, pt in itertools.product(g["vel_kp"], g["vel_ti"], g["pos_kp"], g["pos_ti"]):
        yield "A", Ctrl("A", pk, pt, vk, vt)
        for fc in g["lpf"]:
            yield "C", Ctrl("C", pk, pt, vk, vt, lpf_hz=fc)
        for b, fp in itertools.product(g["beta"], g["fp"]):
            yield "B", Ctrl("B", pk, pt, vk, vt, lag=(b, b * fp))
            for fd in g["lpf_d"]:
                yield "D", Ctrl("D", pk, pt, vk, vt, lag=(b, b * fp), lpf_hz=fd)


def n2t_1hz(c, Mfun):
    w = np.array([2 * np.pi * 1.0])
    r = loops(c, Mfun, w)
    return float(np.abs(r["n2a"][0]) / G * RAD2DEG)


_CTX = {}


def _post(c):
    """Expensive checks for survivors: hold excursion (time sim) and exact stability / 生存候補の重い検査"""
    exc = [al.time_metrics(c, K, quick=True)["accstep_peak_m"] for K in (0.3, 1.0)]
    worst = max(cascade_stable(c, K, al.L_DESIGN) for K in np.round(np.arange(0.2, 1.2001, 0.1), 3))
    return exc, worst


def tilt_rms(c, Mm, fpsd, phi_n, band=(0.1, 20.0)):
    wp = 2 * np.pi * fpsd
    rr = loops(c, Mm, wp)
    t2 = np.abs(rr["n2a"]) ** 2 / G ** 2 * phi_n
    df = np.gradient(fpsd)
    sel = (fpsd >= band[0]) & (fpsd <= band[1])
    return float(np.degrees(np.sqrt(np.sum(t2[sel] * df[sel]))))


def run(fpsd, phi_n, verbose=True, procs=None):
    Mm = al.models()["meas_pool"][0]
    cur = Ctrl("cur")
    ref = n2t_1hz(cur, Mm)
    rms_cur = tilt_rms(cur, Mm, fpsd, phi_n)
    wob_cur = tilt_rms(cur, Mm, fpsd, phi_n, WOBBLE_BAND)
    cands = list(families())
    stage = {"all": len(cands)}
    rows = []
    for fam, c in cands:
        ratio = n2t_1hz(c, Mm) / ref
        if ratio > al.NOISE_RATIO_MAX:
            continue
        r = loops(c, Mm, al.W_SEARCH)
        mv = margins(r["Lv"], al.W_SEARCH)
        if mv["GM_up_db"] < al.GM_MIN_DB:
            continue
        pms, vpm, ok = [], [], True
        for K in al.DESIGN_K:
            rr = loops(c, M_design(K, al.L_DESIGN), al.W_SEARCH)
            pm = margins(rr["Lp"], al.W_SEARCH)["PM"]
            if not (pm >= al.PM_MIN):
                ok = False; break
            pms.append(pm)
            vpm.append(margins(rr["Lv"], al.W_SEARCH)["PM"])
        if not ok:
            continue
        rows.append(dict(fam=fam, ctrl=c, ratio=ratio, gm=mv["GM_up_db"], pms=pms, vpm=vpm, vpm_meas=mv["PM"]))
    stage["level1"] = len(rows)
    # level 2, cheap part
    rows2 = []
    for r in rows:
        if min(r["vpm"]) < VEL_PM_DESIGN_MIN or not (r["vpm_meas"] >= 45.0):
            continue
        gm_w = min(al.robust_gm(r["ctrl"], al.W_SEARCH).values())
        if gm_w < al.GM_MIN_DB:
            continue
        r["gm_worst"] = gm_w
        r["tilt_rms"] = tilt_rms(r["ctrl"], Mm, fpsd, phi_n)
        r["rms_ratio"] = r["tilt_rms"] / rms_cur
        r["wob_ratio"] = tilt_rms(r["ctrl"], Mm, fpsd, phi_n, WOBBLE_BAND) / wob_cur
        if r["rms_ratio"] > 1.0:
            continue
        rows2.append(r)
    stage["level2_cheap"] = len(rows2)
    procs = procs or max(1, (os.cpu_count() or 2) - 1)
    with mp.get_context("fork").Pool(procs) as pool:
        post = pool.map(_post, [r["ctrl"] for r in rows2], chunksize=8)
    base = np.array(al.time_metrics(cur, 0.3, quick=True)["accstep_peak_m"]), np.array(al.time_metrics(cur, 1.0, quick=True)["accstep_peak_m"])
    base = np.array([float(base[0]), float(base[1])])
    final = []
    for r, (exc, worst) in zip(rows2, post):
        r["exc"] = exc
        r["stiff"] = float(np.max(np.array(exc) / base))
        r["max_re_pole"] = worst
        if worst >= 0 or r["stiff"] > STIFF_MAX:
            continue
        final.append(r)
    stage["level2_all"] = len(final)
    if verbose:
        print("search stages:", stage, f"(ref n@1Hz = {ref:.2f} deg/(m/s), current broadband tilt rms {rms_cur:.2f} deg)")
    return final, rows, stage, ref, rms_cur, base
