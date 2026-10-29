#!/usr/bin/env python3
"""
ident.py — Step 1: measured tilt-command -> horizontal-acceleration models from the
manual ALT_HOLD stick sweeps (2026-06-22).
Step 1: 手動 ALT_HOLD スティックスイープから「傾き指令→水平加速度」の実測モデルを同定する。

Outputs / 出力 (out/):
  ident_freqresp.csv   pooled/per-axis H1 estimates (alpha, gamma, products) with coherence
  ident_summary.csv    values at 0.1/0.25/0.5/1/2 Hz
  measured_model.json  parametric fits used by the loop analysis (run_analysis.py)
  fig_ident_*.png      figures

Run:  python3 ident.py
"""
import json
import os
import numpy as np
from scipy.optimize import least_squares
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from ident_core import *

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)
FIT_FMIN, FIT_FMAX = 0.09, 2.0        # [Hz] fit band / 当てはめ帯域
REPORT_F = [0.1, 0.25, 0.5, 1.0, 2.0]


def jw():
    return 1j * 2 * np.pi * FREQ


def estimates(acc_dict):
    """All frequency responses of one group (axis or pooled) / 1グループの全周波数応答"""
    H = {}; C = {}
    for k in PAIRS:
        H[k], C[k] = acc_dict[k].H1()
    w = jw()
    n = acc_dict["alpha"].n
    out = {}
    out["alpha"] = (H["alpha"], C["alpha"])
    out["alpha_gyro"] = (H["alpha_g"], C["alpha_g"])
    out["gamma_acc"] = (H["gam_gyro"] / G, C["gam_gyro"])          # accelerometer, gyro attitude
    out["gamma_acc_eskf"] = (H["gam_eskf"] / G, C["gam_eskf"])     # accelerometer, ESKF attitude
    with np.errstate(all="ignore"):
        out["gamma_vel"] = (w * H["gam_v"] / G, C["gam_v"])          # d/dt(ESKF velocity)/(g*tilt)
        out["Pa_vel"] = (w * H["Pv"] / G, C["Pv"])                   # angle_ref -> d/dt(ESKF vel)/g
    out["Pa_acc"] = (H["Pa_acc"] / G, C["Pa_acc"])                   # angle_ref -> accelerometer/g
    out["alpha_x_gamma_vel"] = (H["alpha"] * out["gamma_vel"][0], np.minimum(C["alpha"], C["gam_v"]))
    out["alpha_x_gamma_acc"] = (H["alpha"] * out["gamma_acc"][0], np.minimum(C["alpha"], C["gam_gyro"]))
    return out, n


def sigma_log(coh, n_seg):
    """Std of ln|H| and arg H for H1 with n averages (Bendat-Piersol): sqrt((1-g2)/(2 n g2))
    H1 の ln|H| と位相の標準偏差（Bendat & Piersol）。窓の重なりを考え n_eff=n/2 とする。"""
    n_eff = max(n_seg / 2.0, 1.0)
    return np.sqrt(np.clip(1 - coh, 1e-6, 1) / (2 * n_eff * np.clip(coh, 1e-3, 1)))


def model_Pa(p, w):
    """K0 e^{-Ls} (1+s/wz)/(1+s/wp) — normalised so the K at DC is K0
    DC ゲイン K0、遅れ L、極零点 wz,wp（wp>wz で低域<高域ゲイン）"""
    K0, L, fz, fp = p
    s = 1j * w
    return K0 * np.exp(-s * L) * (1 + s / (2 * np.pi * fz)) / (1 + s / (2 * np.pi * fp))


def fit_model(Hc, coh, n_seg, fmin=FIT_FMIN, fmax=FIT_FMAX, coh_min=COH_MIN):
    sel = (FREQ >= fmin) & (FREQ <= fmax) & (coh >= coh_min)
    w = 2 * np.pi * FREQ[sel]
    Hd = Hc[sel]
    sig = np.maximum(sigma_log(coh[sel], n_seg), 0.05)

    def resid(p):
        r = np.log(model_Pa(p, w) / Hd)       # complex log: real = ln|ratio|, imag = phase error
        r = np.concatenate([r.real, np.angle(np.exp(1j * r.imag))]) / np.concatenate([sig, sig])
        return r
    best = None
    for fz0, fp0 in [(0.2, 0.8), (0.3, 1.2), (0.1, 0.6), (0.5, 2.0), (0.3, 0.31)]:
        for L0 in (0.05, 0.12):
            p0 = [0.3, L0, fz0, fp0]
            try:
                r = least_squares(resid, p0, bounds=([0.02, 0.0, 0.02, 0.05], [2.0, 0.4, 3.0, 20.0]))
            except Exception:
                continue
            if best is None or r.cost < best.cost:
                best = r
    p = best.x
    rms_log = np.sqrt(np.mean(np.log(model_Pa(p, w) / Hd).real ** 2))
    rms_ph = np.sqrt(np.mean(np.angle(model_Pa(p, w) / Hd) ** 2))
    return dict(K0=p[0], L=p[1], fz=p[2], fp=p[3], n_bins=int(sel.sum()),
                rms_ln_mag=float(rms_log), rms_phase_deg=float(np.degrees(rms_ph)),
                fmin=float(FREQ[sel].min()), fmax=float(FREQ[sel].max()))


def drag_fit(H, coh, n_seg):
    """Fit V/tilt = c g/(s+kd)  (c=1: pure a = g*theta - kd*v;  c free) to H1(tilt->ESKF vel)
    ESKF 速度/傾き = c·g/(s+kd)。c=1 固定（a=gθ-kd·v）と c 自由の2通り。"""
    sel = (FREQ >= 0.09) & (FREQ <= 1.6) & (coh >= 0.3)
    w = 2 * np.pi * FREQ[sel]; Hd = H[sel]
    sig = np.maximum(sigma_log(coh[sel], n_seg), 0.05)

    def res(p, free):
        c = p[1] if free else 1.0
        m = c * G / (1j * w + p[0])
        r = np.log(m / Hd)
        return np.concatenate([r.real, np.angle(np.exp(1j * r.imag))]) / np.concatenate([sig, sig])
    r1 = least_squares(res, [1.0], args=(False,), bounds=([0.0], [30.0]))
    r2 = least_squares(res, [1.0, 0.5], args=(True,), bounds=([0.0, 0.01], [30.0, 3.0]))
    return dict(kd_c1=float(r1.x[0]), kd_free=float(r2.x[0]), c_free=float(r2.x[1]),
                n_bins=int(sel.sum()), cost_c1=float(r1.cost), cost_free=float(r2.cost))


def physical_drag_regression(logs=SWEEP_LOGS):
    """Time-domain regression of body-frame specific force on body-frame ESKF velocity.
    f_xy = -kd * v_xy  (accelerometer measures drag only; thrust is along body z).
    機体系比力 f_xy を機体系 ESKF 速度に回帰。推力は機体 z 方向なので f_xy は抗力のみ。"""
    from ls_common import load_log, quat_to_euler
    out = {}
    num = {0: 0.0, 1: 0.0}; den = {0: 0.0, 1: 0.0}
    for st in logs:
        S = load_log(st)
        c = channels_50hz(st)
        w = airborne_window(c)
        if w is None:
            continue
        a, b = w
        tu, _ = imu_time(S)
        t50 = c["t"] + np.array([r["ts"] for r in S["ctrl_ref"]])[0] / 1e6
        acc = np.array([r["accel"] for r in S["imu"]]); vel = np.array([r["vel"] for r in S["posvel"]])
        q = np.array([r["quat"] for r in S["imu"]])
        R = rot_body_to_ned(q)
        vb = np.einsum("nji,nj->ni", R, vel)          # R^T v : NED -> body
        sel = (tu >= t50[a]) & (tu <= t50[b])
        for ax in (0, 1):
            f = lowpass_zero_phase(acc[sel, ax], 400.0, 5.0)
            v = lowpass_zero_phase(vb[sel, ax], 400.0, 5.0)
            f = f - f.mean(); v = v - v.mean()
            num[ax] += -np.dot(v, f); den[ax] += np.dot(v, v)
    for ax, nm in ((0, "body_x"), (1, "body_y")):
        out[nm] = num[ax] / den[ax]
    out["pooled"] = (num[0] + num[1]) / (den[0] + den[1])
    return out


def bode_plot(ax_m, ax_p, f, H, coh, label, **kw):
    ok = coh >= COH_MIN
    ax_m.semilogx(f[ok], 20 * np.log10(np.abs(H[ok])), "o", ms=4, label=label, **kw)
    ax_p.semilogx(f[ok], np.degrees(np.angle(H[ok])), "o", ms=4, **kw)


def main():
    res, info = pooled()
    print("windows used (airborne, s):", info)
    groups = {"roll": res[0], "pitch": res[1], "pool": res["pool"]}
    rows = []; summ = []; E = {}
    for gname, acc in groups.items():
        est, n = estimates(acc)
        E[gname] = (est, n)
        for k in range(1, len(FREQ)):
            if FREQ[k] > 4.0:
                break
            for name, (H, C) in est.items():
                rows.append((gname, name, FREQ[k], abs(H[k]), np.degrees(np.angle(H[k])), C[k]))
        for f in REPORT_F:
            i = int(np.argmin(abs(FREQ - f)))
            for name, (H, C) in est.items():
                summ.append((gname, name, FREQ[i], abs(H[i]), np.degrees(np.angle(H[i])), C[i]))
    hdr = "group,quantity,freq_hz,mag,phase_deg,coherence"
    np.savetxt(os.path.join(OUT, "ident_freqresp.csv"), np.array(rows, dtype=object), fmt="%s", delimiter=",", header=hdr, comments="")
    np.savetxt(os.path.join(OUT, "ident_summary.csv"), np.array(summ, dtype=object), fmt="%s", delimiter=",", header=hdr, comments="")

    models = {}
    for gname in groups:
        est, n = E[gname]
        models[gname] = {}
        for qn in ("Pa_vel", "Pa_acc", "alpha_x_gamma_vel", "alpha_x_gamma_acc", "alpha"):
            Hc, coh = est[qn]
            if qn == "alpha":
                continue
            models[gname][qn] = fit_model(Hc, coh, n)
        Hgv, Cgv = groups[gname]["gam_v"].H1()
        models[gname]["drag_vel"] = drag_fit(Hgv, Cgv, n)
    models["drag_physical_regression"] = physical_drag_regression()
    models["n_segments_pool"] = E["pool"][1]
    models["windows"] = [(s, None if w is None else [float(w[0]), float(w[1])]) for s, w in info]
    json.dump(models, open(os.path.join(OUT, "measured_model.json"), "w"), indent=2)
    print(json.dumps(models, indent=2))

    # ---- figures ----
    est, n = E["pool"]
    fig, axs = plt.subplots(2, 3, figsize=(15, 7))
    f = FREQ
    sel = (f > 0.05) & (f < 4)
    for j, (title, names) in enumerate([("alpha: angle_ref -> tilt", ["alpha", "alpha_gyro"]),
                                        ("gamma: tilt -> accel/g", ["gamma_acc", "gamma_vel"]),
                                        ("P_a/g: angle_ref -> accel/g", ["Pa_vel", "Pa_acc"])]):
        for nm in names:
            H, C = est[nm]
            ok = sel & (C >= COH_MIN)
            axs[0, j].semilogx(f[ok], np.abs(H[ok]), "o-", ms=4, label=nm + " (coh>=0.5)")
            axs[1, j].semilogx(f[ok], np.degrees(np.angle(H[ok])), "o-", ms=4)
            lo = sel & (C < COH_MIN)
            axs[0, j].semilogx(f[lo], np.abs(H[lo]), "x", color="0.7", ms=3)
        axs[0, j].set_title(title); axs[0, j].set_ylabel("|H|"); axs[1, j].set_ylabel("phase [deg]")
        axs[1, j].set_xlabel("Hz"); axs[0, j].grid(True, which="both", alpha=.3); axs[1, j].grid(True, which="both", alpha=.3)
        axs[0, j].legend(fontsize=7)
    # overlay parametric fit of Pa_vel / Pa_acc
    w = 2 * np.pi * f[sel]
    for key, col in (("Pa_vel", "C0"), ("Pa_acc", "C1")):
        p = models["pool"][key]
        m = model_Pa([p["K0"], p["L"], p["fz"], p["fp"]], w)
        axs[0, 2].semilogx(f[sel], np.abs(m), "--", color=col, label=f"fit {key}")
        axs[1, 2].semilogx(f[sel], np.degrees(np.angle(m)), "--", color=col)
    axs[0, 2].legend(fontsize=7)
    fig.suptitle("Pooled roll+pitch ALT_HOLD sweeps, H1, gray x = coherence<0.5")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_ident_pooled.png"), dpi=110); plt.close(fig)

    # coherence figure
    fig, ax = plt.subplots(figsize=(7, 3.5))
    for nm in ("alpha", "gamma_acc", "gamma_vel", "Pa_vel", "Pa_acc"):
        ax.semilogx(f[sel], est[nm][1][sel], label=nm)
    ax.axhline(COH_MIN, color="k", ls=":"); ax.set_xlabel("Hz"); ax.set_ylabel("coherence"); ax.legend(fontsize=7); ax.grid(True, which="both", alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_ident_coherence.png"), dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
