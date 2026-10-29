#!/usr/bin/env python3
"""
solo_report.py -- one command: run folder -> per-tone T, S, L table (attitude loop).
solo_report.py -- 1 コマンド: 実験フォルダ -> トーンごとの T・S・L の表（姿勢ループ）。

What it does / 何をするか
  * Finds the tone windows from the `excite_active` flag of the 200 Hz attitude_loop
    stream (no PC-clock <-> vehicle-clock mapping needed), trims the 2 s raised-cosine
    taper at both ends, and matches the windows to the accepted rows of index.csv in order.
  * For every tone it fits a sinusoid by least squares (sine_fit.tone_ratio, joint fit with
    offset + drift) and prints
        T = (tilt tone) / (setpoint tone)        two ways:
          (a) setpoint = ctrl_ref.angle_ref (50 Hz, logged)   tilt = estimator roll/pitch
          (b) setpoint = att_sp_* of attitude_loop (200 Hz, what the attitude PID used)
        S = 1 - T,   L = T / (1 - T)   (open loop implied by a unity-feedback loop)
        the flag "angle(L) > -90 deg" = NOT a linear loop with the rate->angle integrator
    plus the attitude-integral range, the clamp-flag fractions and the fit quality.
  * 窓は 200 Hz の attitude_loop の excite_active 旗で自動検出（PC と機体の時計の対応づけは不要）。
    両端 2 s の坂を除き、index.csv の「受理された行」と順番に対応づける。
  * T = (傾きの正弦波成分) / (設定値の正弦波成分) を 2 通りで出す。(a) ログの angle_ref 基準、
    (b) 姿勢 PID が実際に使った att_sp 基準。S = 1 - T、L = T/(1 - T)。
    「∠L > -90 度」は「レート→角度の積分器を持つ線形ループではない」の目印。

Fit quality / 当てはめの品質
  r2 = 1 - (residual variance) / (variance of the signal after removing offset+drift).
  This is the share of the signal explained by the fitted tone (a coherence stand-in; it is NOT a
  Welch coherence). Low r2 means noise, other tones or nonlinearity dominate.
  r2 = 1 - 残差分散 / （オフセットとドリフトを除いた信号の分散）。当てはめた正弦波が信号の何割を
  説明するか（コヒーレンスの代用で、Welch 法のコヒーレンスではない）。小さければ雑音・他の成分・
  非線形が支配的。

Usage / 使い方
  python3 solo_report.py RUN_FOLDER [--csv out.csv] [--freqs 0.5,1] [--taper 2]
  python3 solo_report.py --selftest        # synthetic data: T = 0.5 at 0 deg and T = 1 at -10 deg
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import attlib as A  # noqa: E402
import field_map  # noqa: E402
import sine_fit  # noqa: E402

TAPER_S = 2.0              # firmware raised-cosine taper at each end [s] / 両端の坂 [s]
MIN_REF_AMP_RAD = 1e-4     # below this the reference tone is "absent" / これ未満は基準の振幅なし [rad]
L_LINEAR_PHASE_DEG = -90.0  # a loop with the rate->angle integrator has angle(L) <= -90 deg


# ---------------------------------------------------------------------------
# Pure-signal core / 信号だけのコア
# ---------------------------------------------------------------------------
def r2_of_fit(t, y, freq_hz, poly=1):
    """Share of the (offset+drift removed) variance explained by the tone. / 当てはめの寄与率。"""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    _, rms_poly, _ = sine_fit.fit_tones(t, y, [], poly)
    _, rms_tone, _ = sine_fit.fit_tones(t, y, [freq_hz], poly)
    if rms_poly <= 0:
        return float("nan")
    return float(max(0.0, 1.0 - (rms_tone / rms_poly) ** 2))


def fit_ratio(t, ref, out, freq_hz, poly=1, min_ref_amp=MIN_REF_AMP_RAD):
    """
    Complex T = out/ref at freq_hz by joint LS (offset + drift + sine). Returns a dict.
    'ok' is False when the reference tone is too small to divide by (then T is not computed).
    freq_hz での複素比 T = out/ref。基準の振幅が小さすぎれば ok=False（割り算しない）。
    """
    t = np.asarray(t, float)
    ratio, a_in, a_out, rel, r_in, r_out = sine_fit.tone_ratio(t, ref, out, [freq_hz], poly)
    res = {
        "ok": bool(abs(a_in[0]) >= min_ref_amp),
        "ref_amp": float(abs(a_in[0])),
        "out_amp": float(abs(a_out[0])),
        "rel_sigma": float(rel[0]),
        "resid_ref": float(r_in),
        "resid_out": float(r_out),
        "r2_ref": r2_of_fit(t, ref, freq_hz, poly),
        "r2_out": r2_of_fit(t, out, freq_hz, poly),
        "n": int(len(t)),
        "T": complex("nan"),
    }
    if res["ok"]:
        res["T"] = complex(ratio[0])
    return res


def h1_at(t, ref, out, freq_hz, nseg=3):
    """
    H1 = Sxy/Sxx (Welch, Hann, 50% overlap, ~nseg segments) at the bin nearest freq_hz, as in the
    manual-sweep analysis (sweep_frf.py). Returns (|H1|, angle deg, coherence, bin Hz) or None.
    freq_hz に最も近いビンの H1 = Sxy/Sxx（Welch 法）。手動スイープ解析（sweep_frf.py）と同じ流儀。
    """
    from scipy import signal
    t = np.asarray(t, float)
    if len(t) < 40:
        return None
    fs = 1.0 / float(np.median(np.diff(t)))
    nper = max(16, int(len(t) / (1 + (nseg - 1) * 0.5)))
    x = np.asarray(ref, float) - np.mean(ref)
    y = np.asarray(out, float) - np.mean(out)
    f, sxx = signal.welch(x, fs=fs, nperseg=nper, window="hann")
    _, sxy = signal.csd(x, y, fs=fs, nperseg=nper, window="hann")
    _, syy = signal.welch(y, fs=fs, nperseg=nper, window="hann")
    k = int(np.argmin(np.abs(f - freq_hz)))
    h1 = sxy[k] / sxx[k]
    coh = float(abs(sxy[k]) ** 2 / (sxx[k] * syy[k]))
    return float(abs(h1)), float(math.degrees(np.angle(h1))), coh, float(f[k])


def stick_stats(streams, t_a, t_b, dead=0.08):
    """
    Pilot stick activity in [t_a, t_b] from the `pilot` stream: fraction of time any of roll/pitch/yaw
    is outside +-dead, and the largest |stick|. None if the stream is absent.
    pilot ストリームから [t_a, t_b] のスティック操作量: ロール・ピッチ・ヨーのどれかが ±dead の外にある
    時間の割合と最大値。ストリームが無ければ None。
    """
    p = streams.get("pilot")
    if not p or "timestamp_us" not in p:
        return None
    imu = streams.get("imu")
    t0 = float(imu["timestamp_us"][0]) if imu else float(p["timestamp_us"][0])
    tp = (p["timestamp_us"] - t0) * 1e-6
    sel = (tp >= t_a) & (tp <= t_b)
    if sel.sum() < 2:
        return None
    mag = np.max(np.abs(np.stack([p["roll"][sel], p["pitch"][sel], p["yaw"][sel]])), axis=0)
    return float(np.mean(mag > dead)), float(np.max(mag))


def derive_loop(T):
    """
    S = 1 - T, L = T/(1 - T), their magnitudes and phases [deg], and the flag.
    S, L と大きさ・位相［度］、旗 "∠L > -90 度"。
    """
    if not np.isfinite(T):
        nan = float("nan")
        return {"absT": nan, "angT": nan, "absS": nan, "angS": nan, "absL": nan, "angL": nan,
                "not_linear_integrator_loop": None}
    S = 1.0 - T
    L = T / S if abs(S) > 1e-12 else complex("inf")
    ang_l = math.degrees(np.angle(L)) if np.isfinite(L) else float("nan")
    return {
        "absT": float(abs(T)), "angT": float(math.degrees(np.angle(T))),
        "absS": float(abs(S)), "angS": float(math.degrees(np.angle(S))),
        "absL": float(abs(L)), "angL": float(ang_l),
        "not_linear_integrator_loop": bool(ang_l > L_LINEAR_PHASE_DEG) if np.isfinite(ang_l) else None,
    }


def segment_runs(active, t, min_len_s=0.5):
    """Contiguous runs of active==1 as [(i0, i1), ...] (i1 exclusive). / active==1 の連続区間。"""
    a = (np.nan_to_num(np.asarray(active, float)) > 0.5).astype(int)
    edges = np.flatnonzero(np.diff(np.concatenate([[0], a, [0]])))
    runs = []
    for i0, i1 in zip(edges[0::2], edges[1::2]):
        if t[i1 - 1] - t[i0] >= min_len_s:
            runs.append((int(i0), int(i1)))
    return runs


# ---------------------------------------------------------------------------
# Bundle level / 一式（バンドル）単位
# ---------------------------------------------------------------------------
def read_index(folder):
    """Accepted rows of index.csv as dicts, in file order. / index.csv の受理された行（記載順）。"""
    path = os.path.join(folder, "index.csv")
    if not os.path.exists(path):
        return None
    rows = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            if str(r.get("accepted", "1")).strip() in ("1", "true", "True"):
                rows.append(r)
    return rows


def find_bundle(folder):
    if os.path.isfile(folder):
        return folder
    cands = sorted(glob.glob(os.path.join(folder, "*.sflog.zip")))
    if not cands:
        raise SystemExit(f"no *.sflog.zip in {folder}")
    return cands[0]


def analyze_bundle(bundle, freqs=None, amps_deg=None, taper_s=TAPER_S):
    """
    Return a list of per-tone result dicts. freqs: one frequency per excite_active run, in
    time order (from index.csv). Without freqs the runs are only listed (no fit).
    トーンごとの結果 dict のリスト。freqs は excite_active の区間と時刻順に対応する周波数。
    """
    ls = A.load_loop_stream(bundle, allow_fallback=False)
    try:
        fl = A.load_flight(bundle)
    except Exception as exc:  # noqa: BLE001 - report and continue with (b) only
        print(f"NOTE: flight streams unreadable ({exc}); (a) angle_ref based T is skipped.")
        fl = None
    t = ls.t
    d0 = ls.axes["roll"]
    if "excite_active" not in d0:
        raise SystemExit("attitude_loop has no excite_active column (see field_map.py)")
    runs = segment_runs(d0["excite_active"], t)
    results = []
    if freqs is not None and len(freqs) != len(runs):
        print(f"WARNING: {len(runs)} excitation run(s) in the log but {len(freqs)} accepted row(s) "
              f"in index.csv; pairing the first {min(len(runs), len(freqs))} in time order.")
    for k, (i0, i1) in enumerate(runs):
        axis_id = int(round(float(np.nanmedian(d0["excite_axis"][i0:i1])))) if "excite_axis" in d0 else 0
        ax = field_map.AXES[axis_id if axis_id in (0, 1) else 0]
        d = ls.axes[ax]
        t_start, t_end = float(t[i0]), float(t[i1 - 1])
        w0, w1 = t_start + taper_s, t_end - taper_s
        row = {"tone_no": k + 1, "axis": ax, "run_start_s": t_start, "run_end_s": t_end,
               "run_len_s": t_end - t_start,
               "stop_reason": int(d["excite_stop_reason"][min(i1, len(t) - 1)]) if "excite_stop_reason" in d else None}
        f = freqs[k] if freqs is not None and k < len(freqs) else None
        row["freq_hz"] = f
        if amps_deg is not None and k < len(amps_deg):
            row["amp_deg"] = amps_deg[k]
        if f is None:
            results.append(row)
            continue
        sel = (t >= w0) & (t <= w1)
        row["win_s"] = w1 - w0
        row["periods"] = (w1 - w0) * f
        if sel.sum() < 20 or w1 - w0 <= 0:
            row["note"] = "window too short"
            results.append(row)
            continue
        if row["periods"] < 2:
            row["note"] = "fewer than 2 periods in the flat part"
        # (b) the setpoint the PID used (attitude_loop) -> estimator tilt (attitude_loop)
        fb = fit_ratio(t[sel], d["setpoint"][sel], d["tilt"][sel], f)
        row["b"] = fb
        row["b_loop"] = derive_loop(fb["T"])
        # (a) the logged angle_ref (50 Hz ctrl_ref) -> estimator tilt on the same grid
        if fl is not None:
            tc = fl.t_ctrl
            selc = (tc >= w0) & (tc <= w1)
            if selc.sum() >= 20:
                est_r, est_p = A.est_tilt_on_ctrl(fl)
                est = est_r if ax == "roll" else est_p
                ref = fl.angle_ref[:, 0 if ax == "roll" else 1]
                fa = fit_ratio(tc[selc], ref[selc], est[selc], f)
                row["a"] = fa
                row["a_loop"] = derive_loop(fa["T"])
        # H1 spectral estimate of the same window, for comparison with the manual-sweep analysis
        # 同じ窓の H1 スペクトル推定（手動スイープ解析との比較用）
        row["b_h1"] = h1_at(t[sel], d["setpoint"][sel], d["tilt"][sel], f)
        if fl is not None:
            st = stick_stats(fl.raw["streams"], t_start, t_end)
            if st is not None:
                row["stick_off_frac"], row["stick_max"] = st
        # integrator range and clamp fractions inside the window / 窓内の積分範囲とクランプ旗の割合
        if "att_i" in d:
            seg = d["att_i"][sel]
            row["att_i_min"], row["att_i_max"] = float(np.nanmin(seg)), float(np.nanmax(seg))
            row["att_i_range"] = row["att_i_max"] - row["att_i_min"]
        if "clamp_flags" in d:
            cf = np.nan_to_num(d["clamp_flags"][sel]).astype(np.int64)
            for bit, name in field_map.CLAMP_BITS.items():
                row["clamp_" + name.replace(" ", "_")] = float(np.mean((cf >> bit) & 1))
        results.append(row)
    return results


# ---------------------------------------------------------------------------
# Printing / 表示
# ---------------------------------------------------------------------------
def _fmt_block(tag, fit, loop):
    if fit is None:
        return f"    {tag}: (not available)"
    if not fit["ok"]:
        return (f"    {tag}: reference tone too small (|ref|={math.degrees(fit['ref_amp']):.3f} deg) "
                "-> T not computed / 基準の振幅が小さく T を出さない")
    flag = loop["not_linear_integrator_loop"]
    flag_txt = ("YES: angle(L) > -90 deg = NOT a linear loop with the rate->angle integrator "
                "/ ∠L > -90度: レート→角度の積分器を持つ線形ループではない") if flag else "no"
    return (f"    {tag}: |T|={loop['absT']:.3f}  angle(T)={loop['angT']:+.1f} deg   "
            f"|S|={loop['absS']:.3f}  angle(S)={loop['angS']:+.1f} deg   "
            f"|L|={loop['absL']:.3f}  angle(L)={loop['angL']:+.1f} deg\n"
            f"         flag [angle(L) > -90 deg]: {flag_txt}\n"
            f"         ref tone {math.degrees(fit['ref_amp']):.3f} deg, out tone "
            f"{math.degrees(fit['out_amp']):.3f} deg, ~1sigma {fit['rel_sigma']*100:.1f}%, "
            f"r2(ref/out)={fit['r2_ref']:.3f}/{fit['r2_out']:.3f}, "
            f"resid rms(ref/out)={math.degrees(fit['resid_ref']):.4f}/{math.degrees(fit['resid_out']):.4f} deg")


def print_report(results, source=""):
    print(f"source: {source}")
    if not results:
        print("no excitation run (excite_active never 1) / 試験信号の区間なし")
        return
    for r in results:
        print(f"\n[tone {r['tone_no']}] axis={r['axis']}  freq={r.get('freq_hz')} Hz  "
              f"run {r['run_start_s']:.1f}..{r['run_end_s']:.1f} s ({r['run_len_s']:.1f} s)  "
              f"stop_reason={r.get('stop_reason')}")
        if r.get("freq_hz") is None:
            print("    (no frequency given: pass index.csv or --freqs) / 周波数が未指定")
            continue
        if "win_s" not in r:
            print(f"    {r.get('note', 'not fitted')}")
            continue
        print(f"    fit window {r['win_s']:.1f} s = {r['periods']:.1f} periods"
              + (f"   NOTE: {r['note']}" if r.get("note") else ""))
        print(_fmt_block("(a) angle_ref (logged, 50 Hz) -> tilt", r.get("a"), r.get("a_loop")))
        print(_fmt_block("(b) att_sp (used by PID, 200 Hz) -> tilt", r.get("b"), r.get("b_loop")))
        if r.get("b_h1"):
            h = r["b_h1"]
            print(f"    H1 (Welch, same window, bin {h[3]:.3f} Hz): |H1|={h[0]:.3f} angle={h[1]:+.1f} deg coherence={h[2]:.2f}"
                  "   (compare with (b); coarse bin for short windows)")
        if "stick_off_frac" in r:
            print(f"    pilot sticks during the tone: off-centre {r['stick_off_frac']*100:.0f}% of the time, max |stick| {r['stick_max']:.2f}")
        if "att_i_range" in r:
            print(f"    attitude integral term: range {r['att_i_range']:.4f} rad/s "
                  f"(min {r['att_i_min']:+.4f}, max {r['att_i_max']:+.4f})")
        clamp = {k: v for k, v in r.items() if k.startswith("clamp_")}
        if clamp:
            print("    clamp-flag fractions in window: "
                  + ", ".join(f"{k[6:].replace('_', ' ')} {v*100:.1f}%" for k, v in clamp.items()))


def write_csv(results, path):
    cols = ["tone_no", "axis", "freq_hz", "amp_deg", "run_start_s", "run_end_s", "win_s", "periods"]
    sub = ["absT", "angT", "absS", "angS", "absL", "angL", "not_linear_integrator_loop"]
    extra = ["att_i_range"] + ["clamp_" + n.replace(" ", "_") for n in field_map.CLAMP_BITS.values()]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols + [f"{p}_{s}" for p in ("a", "b") for s in sub + ["r2_out"]] + extra)
        for r in results:
            row = [r.get(c, "") for c in cols]
            for p in ("a", "b"):
                lp, ft = r.get(p + "_loop"), r.get(p)
                row += [("" if lp is None else lp[s]) for s in sub] + ["" if ft is None else ft["r2_out"]]
            row += [r.get(c, "") for c in extra]
            w.writerow(row)


# ---------------------------------------------------------------------------
# Synthetic bundle for tests / 試験用の合成バンドル
# ---------------------------------------------------------------------------
def make_synthetic_bundle(folder, T_complex, freq_hz=0.5, amp_deg=2.0, t_on=20.0, t_off=80.0,
                          dur=120.0, trim_deg=0.5, noise_deg=0.02, seed=0, clamp_frac=0.0):
    """
    Write a directory bundle (imu, attitude, ctrl_ref, attitude_loop) whose roll tilt tone is
    T_complex times the setpoint tone: setpoint = trim + env*A*sin(wt), tilt = trim + env*A*|T|*sin(wt + angle(T)).
    T_complex 倍の傾き成分を持つ合成バンドル（ディレクトリ形式）を書く。
    """
    rng = np.random.default_rng(seed)
    os.makedirs(folder, exist_ok=True)
    A_rad = math.radians(amp_deg)
    w = 2 * math.pi * freq_hz
    t0_us = 5_000_000

    def env(t):
        e = ((t >= t_on) & (t <= t_off)).astype(float)
        up = (t >= t_on) & (t < t_on + TAPER_S)
        dn = (t > t_off - TAPER_S) & (t <= t_off)
        e[up] = 0.5 - 0.5 * np.cos(math.pi * (t[up] - t_on) / TAPER_S)
        e[dn] = 0.5 - 0.5 * np.cos(math.pi * (t_off - t[dn]) / TAPER_S)
        return e

    def sp_of(t):
        return math.radians(trim_deg) + env(t) * A_rad * np.sin(w * (t - t_on))

    def tilt_of(t):
        return (math.radians(trim_deg) * 0.9
                + env(t) * A_rad * abs(T_complex) * np.sin(w * (t - t_on) + np.angle(T_complex)))

    def write(name, cols):
        names = list(cols)
        n = len(cols[names[0]])
        with open(os.path.join(folder, name + ".csv"), "w") as fh:
            fh.write(",".join(names) + "\n")
            for i in range(n):
                fh.write(",".join(str(int(cols[c][i])) if c in ("timestamp_us", "seq", "flight_mode") or
                                  c.startswith("excite") or c.endswith(("_sat_roll", "_lim_roll", "_sat_pitch", "_lim_pitch"))
                                  or c == "integration_held"
                                  else f"{cols[c][i]:.9g}" for c in names) + "\n")

    # imu + attitude on the 400 Hz grid (lockstep timestamps) / 400 Hz 格子
    ti = np.arange(0, dur, 1 / 400.0)
    tilt = tilt_of(ti) + rng.normal(0, math.radians(noise_deg), len(ti))
    ts_i = (t0_us + ti * 1e6).astype(np.int64)
    zero = np.zeros(len(ti))
    write("imu", {"timestamp_us": ts_i, "gyro_x": zero, "gyro_y": zero, "gyro_z": zero})
    write("attitude", {"timestamp_us": ts_i, "quat_w": np.cos(tilt / 2), "quat_x": np.sin(tilt / 2),
                       "quat_y": zero, "quat_z": zero})
    # ctrl_ref at 50 Hz / 50 Hz
    tc = np.arange(0, dur, 1 / 50.0)
    write("ctrl_ref", {"timestamp_us": (t0_us + tc * 1e6).astype(np.int64),
                       "flight_mode": np.full(len(tc), 2), "angle_ref_roll": sp_of(tc),
                       "angle_ref_pitch": np.zeros(len(tc)), "total_thrust": np.full(len(tc), 0.35)})
    # attitude_loop at 200 Hz / 200 Hz
    tl = np.arange(0, dur, 1 / 200.0)
    tilt_l = tilt_of(tl) + rng.normal(0, math.radians(noise_deg), len(tl))
    on = ((tl >= t_on) & (tl <= t_off)).astype(int)
    sp = sp_of(tl)
    flag = (rng.random(len(tl)) < clamp_frac).astype(int)
    cols = {"timestamp_us": (t0_us + tl * 1e6).astype(np.int64), "seq": np.arange(len(tl))}
    for axn in field_map.AXES:
        isroll = axn == "roll"
        cols[f"att_sp_{axn}"] = sp if isroll else np.zeros(len(tl))
        cols[f"tilt_{axn}"] = tilt_l if isroll else np.zeros(len(tl))
        cols[f"att_p_{axn}"] = 6.0 * (sp - tilt_l) if isroll else np.zeros(len(tl))
        cols[f"att_i_{axn}"] = (0.02 * np.sin(0.3 * tl)) if isroll else np.zeros(len(tl))
        cols[f"att_d_{axn}"] = np.zeros(len(tl))
        cols[f"att_out_{axn}"] = 6.0 * (sp - tilt_l) if isroll else np.zeros(len(tl))
        cols[f"rate_i_{axn}"] = np.zeros(len(tl))
        cols[f"rate_pre_{axn}"] = np.zeros(len(tl))
        cols[f"rate_out_{axn}"] = np.zeros(len(tl))
        cols[f"att_out_sat_{axn}"] = flag if isroll else np.zeros(len(tl), int)
        cols[f"att_i_lim_{axn}"] = np.zeros(len(tl), int)
        cols[f"rate_out_sat_{axn}"] = np.zeros(len(tl), int)
        cols[f"rate_i_lim_{axn}"] = np.zeros(len(tl), int)
    cols["tilt_excite"] = env(tl) * A_rad * np.sin(w * (tl - t_on))
    cols["excite_active"] = on
    cols["excite_axis"] = np.zeros(len(tl), int)
    cols["integration_held"] = np.zeros(len(tl), int)
    cols["excite_stop_reason"] = np.where(tl > t_off, 1, 0)
    write("attitude_loop", cols)
    return folder


def selftest():
    import tempfile
    ok_all = True
    cases = [
        ("T=0.5 at 0 deg", 0.5 + 0j, dict(absT=0.5, angT=0.0, absS=0.5, angS=0.0, absL=1.0, angL=0.0, flag=True)),
        ("T=1 at -10 deg", np.exp(-1j * math.radians(10)),
         dict(absT=1.0, angT=-10.0, absS=2 * math.sin(math.radians(5)), angS=85.0, absL=None, angL=-95.0, flag=False)),
    ]
    for name, T, exp in cases:
        with tempfile.TemporaryDirectory() as td:
            make_synthetic_bundle(td, T, clamp_frac=0.25)
            res = analyze_bundle(td, freqs=[0.5], amps_deg=[2.0])
            print(f"\n=== {name} ===")
            print_report(res, td)
            r = res[0]
            good = True
            for key in ("a", "b"):
                lp = r[key + "_loop"]
                checks = [abs(lp["absT"] - exp["absT"]) < 0.02 * exp["absT"] + 0.005,
                          abs(lp["angT"] - exp["angT"]) < 1.0,
                          abs(lp["absS"] - exp["absS"]) < 0.03 * exp["absS"] + 0.005,
                          abs(lp["angS"] - exp["angS"]) < 2.0,
                          abs(lp["angL"] - exp["angL"]) < 2.0,
                          lp["not_linear_integrator_loop"] is exp["flag"]]
                if exp["absL"] is not None:
                    checks.append(abs(lp["absL"] - exp["absL"]) < 0.03 * exp["absL"])
                good &= all(checks)
                print(f"  check {key}: {checks}")
            good &= abs(r["clamp_att_output_saturated"] - 0.25) < 0.05
            print(f"  -> {'PASS' if good else 'FAIL'}")
            ok_all &= good
    return ok_all


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", help="run folder (solo_tilt_run.py output) or a .sflog.zip")
    ap.add_argument("--freqs", help="comma-separated tone frequencies [Hz] in time order (when no index.csv)")
    ap.add_argument("--taper", type=float, default=TAPER_S, help="seconds trimmed at each end (default 2)")
    ap.add_argument("--csv", help="also write the table to this CSV (default: <folder>/tone_report.csv)")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(0 if selftest() else 1)
    if not args.folder:
        ap.error("folder or --selftest required")
    bundle = find_bundle(args.folder)
    folder = args.folder if os.path.isdir(args.folder) else os.path.dirname(os.path.abspath(args.folder))
    freqs = amps = None
    if args.freqs:
        freqs = [float(x) for x in args.freqs.split(",")]
    else:
        rows = read_index(folder)
        if rows is not None:
            freqs = [float(r["freq_hz"]) for r in rows]
            amps = [float(r["amp_deg"]) for r in rows]
        else:
            print("NOTE: no index.csv and no --freqs: tone windows are listed but not fitted.")
    results = analyze_bundle(bundle, freqs, amps, args.taper)
    print_report(results, bundle)
    out_csv = args.csv or os.path.join(folder, "tone_report.csv")
    if results:
        write_csv(results, out_csv)
        print(f"\nwritten: {out_csv}")


if __name__ == "__main__":
    main()
