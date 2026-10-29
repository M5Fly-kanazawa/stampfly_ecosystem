#!/usr/bin/env python3
"""
run_analysis.py — Step 2: POS_HOLD loop analysis, candidate search and time-domain comparison.
Step 2: POS_HOLD ループ解析・候補探索・時間領域比較。

Prerequisite / 前提: `python3 ident.py` has produced out/measured_model.json.
Run:  python3 run_analysis.py
Outputs (out/): candidates_table.csv, search_passers.csv, noise_psd.csv, summary.json, fig_*.png
"""
import csv
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from loopshape import *
import analysis_lib as al
import timesim as ts
import search
import noise_psd as npsd

OUT = al.OUT
NOISE_T = 65.0       # [s] noise-driven simulation length / ノイズ駆動シミュレーション長


def pick(rows, fam, pred, key):
    sel = [r for r in rows if (fam is None or r["fam"] == fam) and pred(r)]
    return min(sel, key=key) if sel else None


def stiff(r):
    """max over K of (excursion / current's excursion) — smaller = firmer hold
    現行比の最大位置変位（小さいほど締まる）"""
    return max(np.array(r["exc"]) / BASE_EXC)


def full_eval(c, label, noise, fpsd, phi_n):
    d = al.design_block(c, with_scan=True)
    m = al.measured_block(c, tag="meas_pool", fpsd=fpsd, phi_n=phi_n)
    rob = al.robust_gm(c)
    out = dict(name=label, params=c.label())
    for k in ("posPM_K0.3", "posPM_K0.4", "posPM_K0.7", "posPM_K1.0"):
        out[k] = d[k]
    out["posPM_min_scan_0.3-1.0"] = float(np.min(d["scan"][(al.SCAN_K >= 0.3) & (al.SCAN_K <= 1.0)]))
    out["posPM_min_scan_0.2-1.2"] = float(np.min(d["scan"]))
    for K in al.DESIGN_K:
        out[f"velPM_design_K{K}"] = d[f"velPM_K{K}"]
    out.update(m)
    out["ratio_n2t_1Hz_vs_current"] = m["n2t_1Hz"] / REF_N2T
    out["GM_worst_over_model_set_db"] = min(rob.values())
    for tag, v in rob.items():
        out[f"GM_{tag}_db"] = v
    # exact closed-loop stability (Pade(4)): worst real pole part over K=0.15..1.5, and measured plant
    worst = max(cascade_stable(c, K, al.L_DESIGN) for K in np.round(np.arange(0.15, 1.5001, 0.05), 3))
    out["max_re_pole_design_K0.15-1.5"] = worst
    p = al.models()["meas_pool"][1]
    out["max_re_pole_measured"] = cascade_stable(c, p["K0"], p["L"], p["fz"], p["fp"])
    # time domain
    for K in (0.3, 1.0, "meas"):
        tm = al.time_metrics(c, K, noise=noise)
        for k, v in tm.items():
            out[f"{k}_K{K}"] = v
    out["PASS_PM"] = bool(all(out[f"posPM_K{K}"] >= al.PM_MIN for K in al.DESIGN_K))
    out["PASS_GM"] = bool(out["vel_GM_db"] >= al.GM_MIN_DB)
    out["PASS_NOISE"] = bool(out["ratio_n2t_1Hz_vs_current"] <= al.NOISE_RATIO_MAX)
    out["PASS_ALL"] = out["PASS_PM"] and out["PASS_GM"] and out["PASS_NOISE"]
    out["_scan"] = d["scan"]
    return out


def main():
    global BASE_EXC, REF_N2T
    cur = Ctrl("current", 0.4, 5.0, 3.0, 2.0)
    Mm = al.models()["meas_pool"][0]
    REF_N2T = noise_to_tilt_deg_per_mps(loops(cur, Mm)["n2a"], WGRID, 1.0)

    # ---- noise spectrum ----
    f, phi_n, per = npsd.pooled_noise()
    sel = f > 0
    fpsd, phi = f[sel], phi_n[sel]
    with open(os.path.join(OUT, "noise_psd.csv"), "w") as fh:
        fh.write("freq_hz,phi_n_pooled_(m/s)^2/Hz," + ",".join(f"phi_vmeas_{s}" for s in per) + "\n")
        for i in range(len(f)):
            fh.write(f"{f[i]:.4f},{phi_n[i]:.6e}," + ",".join(f"{per[s][1][i]:.6e}" for s in per) + "\n")
    noise = ts.make_noise(f, phi_n, int(NOISE_T * ts.FS), seed=7)
    print(f"synthetic velocity noise rms {noise.std()*1000:.1f} mm/s (deconvolved pooled spectrum)")

    # ---- search ----
    BASE_EXC = np.array([al.time_metrics(cur, K, quick=True)["accstep_peak_m"] for K in (0.3, 1.0)])
    final, lvl1, stage, ref, rms_cur, _ = search.run(fpsd, phi)
    # gain-only (A) and LPF-only (C) families have no level-2 survivor: show the stiffest level-1 passer instead
    import multiprocessing as mp
    extra = [r for r in lvl1 if r["fam"] in ("A", "C")]
    with mp.get_context("fork").Pool(8) as pool:
        exc = pool.map(search._post, [r["ctrl"] for r in extra], chunksize=8)
    for r, (e, worst) in zip(extra, exc):
        r["exc"], r["max_re_pole"] = e, worst
        r["stiff"] = float(np.max(np.array(e) / BASE_EXC))
    with open(os.path.join(OUT, "search_passers.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["level", "family", "pos_kp", "pos_ti", "vel_kp", "vel_ti", "lag_beta", "lag_fz_hz", "lag_pole_hz", "lpf_hz",
                    "n2t_ratio", "GM_meas_db", "GM_worst_db", "posPM_K0.3", "posPM_K0.4", "posPM_K0.7", "posPM_K1.0",
                    "velPM_design_min", "velPM_meas", "tilt_rms_ratio_vs_current", "wobble_band_rms_ratio", "accstep_exc_K0.3_m", "accstep_exc_K1.0_m",
                    "stiffness_vs_current", "max_re_pole_K0.2-1.2"])
        for lvl, rr in (("L1+L2", final), ("L1-only(A,C)", extra)):
            for r in rr:
                c = r["ctrl"]
                w.writerow([lvl, r["fam"], c.pos_kp, c.pos_ti, c.vel_kp, c.vel_ti, c.lag[0] if c.lag else "", c.lag[1] if c.lag else "",
                            f"{c.lag[1]/c.lag[0]:.3g}" if c.lag else "", c.lpf_hz or "", f"{r['ratio']:.3f}", f"{r['gm']:.1f}",
                            f"{r.get('gm_worst', float('nan')):.1f}", *[f"{x:.1f}" for x in r["pms"]], f"{min(r['vpm']):.1f}",
                            f"{r['vpm_meas']:.1f}", f"{r.get('rms_ratio', float('nan')):.3f}", f"{r.get('wob_ratio', float('nan')):.3f}", f"{r['exc'][0]:.3f}", f"{r['exc'][1]:.3f}",
                            f"{r['stiff']:.2f}", f"{r['max_re_pole']:.4f}"])

    # ---- candidate list ----
    named = [
        ("N0 current PI", cur),
        ("N1 old gains", Ctrl("old", 1.0, 5.0, 0.8, 2.0)),
        ("N2 pos Ti 10 s", Ctrl("posTi10", 0.4, 10.0, 3.0, 2.0)),
        ("N3 vel Kp 2.0", Ctrl("velKp2", 0.4, 5.0, 2.0, 2.0)),
        ("N4 LPF 2.5 Hz (current gains)", Ctrl("lpf2.5", 0.4, 5.0, 3.0, 2.0, lpf_hz=2.5)),
        ("N5 LPF 2.0 Hz (current gains)", Ctrl("lpf2.0", 0.4, 5.0, 3.0, 2.0, lpf_hz=2.0)),
        ("N6 vel Kp 2.0 + LPF 2.0 Hz", Ctrl("kp2lpf", 0.4, 5.0, 2.0, 2.0, lpf_hz=2.0)),
        ("N7 LPF 1.0 Hz (current gains)", Ctrl("lpf1.0", 0.4, 5.0, 3.0, 2.0, lpf_hz=1.0)),
        ("N8 LPF 0.8 Hz (current gains)", Ctrl("lpf0.8", 0.4, 5.0, 3.0, 2.0, lpf_hz=0.8)),
        ("N9 LPF 0.5 Hz (current gains)", Ctrl("lpf0.5", 0.4, 5.0, 3.0, 2.0, lpf_hz=0.5)),
    ]
    auto = []
    r = pick(extra, "A", lambda r: True, lambda r: r["stiff"])
    if r: auto.append(("A* gain-only, stiffest level-1 passer", r))
    for fam, nm in (("C", "C PI+LPF"), ("B", "B PI+lag"), ("D", "D PI+lag+LPF")):
        for tag, desc, key in (("q", "quietest at 1 Hz", lambda r: r["ratio"]),
                               ("b", "lowest broadband tilt noise", lambda r: r["rms_ratio"]),
                               ("f", "firmest hold", lambda r: r["stiff"])):
            r = pick(final, fam, lambda r: True, key)
            if r: auto.append((f"{fam}{tag} {nm}, {desc}", r))
    r = pick(final, "B", lambda r: r["ctrl"].vel_kp <= 1.5, lambda r: r["ratio"])
    if r: auto.append(("Bk PI+lag, low Kp (<=1.5), quietest at 1 Hz", r))
    def balance(r):
        # worst normalised margin: 1 = exactly on a limit (noise 2/3, hold 1.25x, PM 45 deg, tilt rms 1.0x, wobble-band tilt 0.75x)
        return max(r["ratio"] / al.NOISE_RATIO_MAX, r["stiff"] / search.STIFF_MAX, al.PM_MIN / min(r["pms"]),
                   r["rms_ratio"], r["wob_ratio"] / 0.75)
    for fam in ("B", "C", "D"):
        r = pick(final, fam, lambda r: True, balance)
        if r: auto.append((f"{fam}* {fam}-family balanced (largest worst-case margin)", r))
    r = pick(final, None, lambda r: True, balance)
    if r: auto.append((f"X* overall balanced ({r['fam']})", r))
    seen = {c.label() for _, c in named}
    for lab, r in auto:
        if r["ctrl"].label() in seen:
            continue                       # same parameters already listed under another pick
        seen.add(r["ctrl"].label())
        named.append((lab, r["ctrl"]))
    robust = final

    results = []
    for lab, c in named:
        print("evaluating", lab, "-", c.label())
        results.append(full_eval(c, lab, noise, fpsd, phi))

    # ---- CSV ----
    keys = [k for k in results[0] if not k.startswith("_")]
    with open(os.path.join(OUT, "candidates_table.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(keys)
        for r in results:
            w.writerow([f"{r[k]:.4g}" if isinstance(r[k], (float, np.floating)) else r[k] for k in keys])
    json.dump(dict(ref_n2t_1Hz_deg_per_mps=REF_N2T, search_stages=stage, current_tilt_rms_deg=rms_cur,
                   base_accstep_exc_m=BASE_EXC.tolist(),
                   named=[dict(name=lab, params=c.label()) for lab, c in named]),
              open(os.path.join(OUT, "summary.json"), "w"), indent=1)

    # ---- sensitivity to aerodynamic drag (design model with a = gK*tilt - kd*v) ----
    with open(os.path.join(OUT, "drag_sensitivity.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["candidate", "kd_1_per_s", "K", "posPM_deg", "velPM_deg", "velGM_db"])
        for lab, c in named:
            for kd in (0.0, 0.5, 0.9):
                for K in (0.3, 1.0):
                    rr = loops(c, M_design_drag(K, al.L_DESIGN, kd) if kd > 0 else M_design(K, al.L_DESIGN))
                    mp_, mv_ = margins(rr["Lp"]), margins(rr["Lv"])
                    w.writerow([lab, kd, K, f"{mp_['PM']:.1f}", f"{mv_['PM']:.1f}", f"{mv_['GM_up_db']:.1f}"])

    make_figures(named, results, f, phi_n, per, noise)
    return results


# ---------------------------------------------------------------- figures
# One distinct colour per candidate (21 candidates): black + the 20 tab20 colours + olive
# 候補ごとに一意の色（21 候補）: 黒 + tab20 の 20 色 + olive
import matplotlib as _mpl
COLORS = ["k"] + [_mpl.colormaps["tab20"](i) for i in range(20)] + ["olive"]


def make_figures(named, results, f, phi_n, per, noise):
    sel_idx = list(range(len(named)))
    # --- noise PSD
    fig, ax = plt.subplots(figsize=(7, 4))
    for s, (pn, p, dur) in per.items():
        ax.loglog(f[1:], p[1:], lw=0.8, label=f"v_meas {s}")
    ax.loglog(f[1:], phi_n[1:], "k", lw=2, label="deconvolved noise (pooled)")
    ax.set_xlabel("Hz"); ax.set_ylabel("PSD [(m/s)^2/Hz]"); ax.grid(True, which="both", alpha=.3); ax.legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_noise_psd.png"), dpi=110); plt.close(fig)

    # --- Bode of velocity loop (measured) + |S| + noise->tilt
    Mm = al.models()["meas_pool"][0]
    fig, axs = plt.subplots(2, 2, figsize=(14, 8))
    for i, (lab, c) in enumerate(named):
        r = loops(c, Mm)
        col = COLORS[i % len(COLORS)]
        mag = 20 * np.log10(np.abs(r["Lv"]))
        ph = np.degrees(np.unwrap(np.angle(r["Lv"])))
        ph = ph - 360 * np.round((ph[0] + 180) / 360)
        axs[0, 0].semilogx(FGRID, mag, color=col, label=lab)
        axs[1, 0].semilogx(FGRID, ph, color=col)
        axs[0, 1].semilogx(FGRID, np.abs(r["Sv"]), color=col)
        axs[1, 1].loglog(FGRID, np.abs(r["n2a"]) / G * RAD2DEG, color=col)
    axs[0, 0].set_ylim(-60, 60); axs[0, 0].axhline(0, color="k", lw=.5); axs[0, 0].set_ylabel("|L_v| [dB]"); axs[0, 0].set_title("velocity loop open loop, measured plant (pooled Pa_vel fit)")
    axs[1, 0].set_ylim(-300, -60); axs[1, 0].axhline(-180, color="k", lw=.5); axs[1, 0].set_ylabel("phase [deg]")
    axs[0, 1].set_ylim(0, 2); axs[0, 1].axhline(1, color="k", lw=.5); axs[0, 1].set_title("|S_v|")
    axs[1, 1].set_ylabel("|C_v F S_v|/g  [deg per m/s]"); axs[1, 1].set_title("velocity-noise -> tilt command"); axs[1, 1].axvline(1.0, color="k", ls=":")
    axs[1, 1].set_ylim(0.3, 40)
    for a in axs.flat:
        a.set_xlim(0.01, 20); a.grid(True, which="both", alpha=.3); a.set_xlabel("Hz")
    axs[0, 0].legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_velocity_loop_measured.png"), dpi=110); plt.close(fig)

    # --- position loop Bode for design K = 0.3, 1.0
    fig, axs = plt.subplots(2, 2, figsize=(14, 8))
    for j, K in enumerate((0.3, 1.0)):
        for i, (lab, c) in enumerate(named):
            r = loops(c, M_design(K, al.L_DESIGN))
            col = COLORS[i % len(COLORS)]
            axs[0, j].semilogx(FGRID, 20 * np.log10(np.abs(r["Lp"])), color=col, label=lab)
            ph = np.degrees(np.unwrap(np.angle(r["Lp"]))); ph = ph - 360 * np.round((ph[0] + 180) / 360)
            axs[1, j].semilogx(FGRID, ph, color=col)
        axs[0, j].set_title(f"position loop L_p (velocity loop closed), design model K={K}, L=0.15 s")
        axs[0, j].set_ylim(-40, 50); axs[0, j].axhline(0, color="k", lw=.5)
        axs[1, j].set_ylim(-270, -90); axs[1, j].axhline(-135, color="k", lw=.5, ls=":"); axs[1, j].axhline(-180, color="k", lw=.5)
        for a in (axs[0, j], axs[1, j]):
            a.set_xlim(0.005, 5); a.grid(True, which="both", alpha=.3); a.set_xlabel("Hz")
    axs[0, 0].legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_position_loop_design.png"), dpi=110); plt.close(fig)

    # --- PM vs K
    fig, ax = plt.subplots(figsize=(9, 5))
    for i, (lab, c) in enumerate(named):
        ax.plot(al.SCAN_K, results[i]["_scan"], color=COLORS[i % len(COLORS)], label=lab, marker=".")
    ax.axhline(al.PM_MIN, color="k", ls="--"); ax.axvspan(0.3, 1.0, color="0.9", zorder=0)
    ax.set_ylim(-40, 90); ax.set_xlabel("K  (fraction of ideal g per rad)"); ax.set_ylabel("position-loop phase margin [deg]")
    ax.grid(True, alpha=.3); ax.legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_pm_vs_K.png"), dpi=110); plt.close(fig)

    # --- time domain for K = 0.3 and 1.0
    for K in (0.3, 1.0, "meas"):
        kw = {}
        Kn = K
        if K == "meas":
            pm_ = al.models()["meas_pool"][1]
            kw = dict(plant_fit=(pm_["K0"], pm_["L"], pm_["fz"], pm_["fp"])); Kn = pm_["K0"]
        fig, axs = plt.subplots(2, 3, figsize=(16, 8))
        for i, (lab, c) in enumerate(named):
            col = COLORS[i % len(COLORS)]
            if lab.startswith("N1"):
                continue                       # old gains diverge at low K; omit from the time plots
            r1 = ts.simulate(c, Kn, T=30, p_sp=lambda t: 0.3 if t >= 1 else 0.0, **kw)
            r2 = ts.simulate(c, Kn, T=30, v_gust=(1.0, 0.5), **kw)
            r3 = ts.simulate(c, Kn, T=len(noise) / ts.FS, noise=noise, **kw)
            n0 = int(40 * ts.FS)
            axs[0, 0].plot(r1["t"], r1["p"], color=col, label=lab)
            axs[1, 0].plot(r1["t"], np.degrees(r1["tilt"]), color=col)
            axs[0, 1].plot(r2["t"], r2["p"], color=col)
            axs[1, 1].plot(r2["t"], np.degrees(r2["tilt"]), color=col)
            axs[0, 2].plot(r3["t"][n0:n0 + 800] - r3["t"][n0], r3["p"][n0:n0 + 800] * 1000, color=col)
            axs[1, 2].plot(r3["t"][n0:n0 + 800] - r3["t"][n0], np.degrees(r3["tilt"][n0:n0 + 800]), color=col, lw=.8)
        axs[0, 0].set_title(f"0.3 m position step (plant K={K})"); axs[0, 0].set_ylabel("position [m]"); axs[1, 0].set_ylabel("tilt cmd [deg]")
        axs[0, 1].set_title("0.5 m/s gust (velocity impulse)"); axs[0, 1].set_ylabel("position [m]")
        axs[0, 2].set_title("measured-like velocity noise, 2 s excerpt"); axs[0, 2].set_ylabel("position [mm]")
        for a in axs.flat:
            a.grid(True, alpha=.3); a.set_xlabel("s")
        axs[0, 0].legend(fontsize=6)
        fig.tight_layout(); fig.savefig(os.path.join(OUT, f"fig_time_K{K}.png"), dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
