#!/usr/bin/env python3
"""
sine_fit.py -- ratio (actual / setpoint) and phase at KNOWN excitation frequencies by
least-squares tone fitting. For the planned sine / multisine tilt tests.
sine_fit.py -- 既知の加振周波数での比（実際/目標）と位相を最小二乗の正弦波あてはめで求める。

Method / 方法
  For each signal y(t) in the window [t0, t1] fit, jointly for all frequencies,
      y = c0 + c1*t [+ c2*t^2] + sum_k ( a_k sin(w_k t) + b_k cos(w_k t) )
  Joint fitting (not one tone at a time) keeps neighbouring tones from leaking into each
  other when the window is not an integer number of periods. Complex amplitude
  A_k = b_k - j a_k  (so y_k = Re(A_k e^{j w_k t})). Result: ratio_k = A_y,k / A_x,k;
  |ratio| = amplitude ratio, angle = phase (negative = output lags the setpoint).
  The "~1 sigma" is the white-residual LS estimate (it ignores correlated noise/nonlinearity).
  全周波数を同時にあてはめるので、窓が周期の整数倍でなくても隣のトーンの漏れ込みが出ない。

Field names of the new stream live ONLY in field_map.py (FIELD_MAP).
新ストリームの項目名は field_map.py の FIELD_MAP だけにある。

Usage / 使い方
  python3 sine_fit.py --selftest
  python3 sine_fit.py LOG --t0 20 --t1 80 --freqs 0.125,0.25,0.5,0.875,1.5,3 [--axes roll,pitch]
                      [--input setpoint|excitation] [--output tilt|rate_sp ...] [--poly 1]
  LOG = *.jsonl (UDP capture), *.sflog.zip / directory (`sf sils` bundle), or a plain *.csv.
  Without the new stream (e.g. today's logs) it falls back to ctrl_ref.angle_ref vs the
  estimator tilt on the 50 Hz grid and says so.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attlib as A  # noqa: E402
import field_map  # noqa: E402


def fit_tones(t, y, freqs, poly=1):
    """
    Joint LS fit. Returns (A, resid_rms, n): A[k] complex amplitude (y_k = Re(A e^{jwt})).
    同時最小二乗。A[k] は複素振幅。
    """
    t = np.asarray(t, float)
    tc = (t - t[0]) - 0.5 * (t[-1] - t[0])
    scale = max(1e-9, 0.5 * (t[-1] - t[0]))
    cols = [(tc / scale) ** p for p in range(poly + 1)]
    for f in freqs:
        w = 2 * math.pi * f
        cols += [np.sin(w * (t - t[0])), np.cos(w * (t - t[0]))]
    M = np.stack(cols, axis=1)
    ok = np.isfinite(y)
    coef, *_ = np.linalg.lstsq(M[ok], np.asarray(y, float)[ok], rcond=None)
    res = np.asarray(y, float)[ok] - M[ok] @ coef
    off = poly + 1
    amp = np.array([coef[off + 2 * k + 1] - 1j * coef[off + 2 * k] for k in range(len(freqs))])
    return amp, float(np.sqrt(np.mean(res ** 2))), int(ok.sum())


def tone_ratio(t, x, y, freqs, poly=1):
    """
    Complex ratio y/x per frequency with a rough 1-sigma relative error.
    周波数ごとの複素比 y/x と概略の相対 1σ。
    """
    ax, rx, n = fit_tones(t, x, freqs, poly)
    ay, ry, _ = fit_tones(t, y, freqs, poly)
    ratio = ay / ax
    s = math.sqrt(2.0 / n)
    rel = np.sqrt((rx * s / np.abs(ax)) ** 2 + (ry * s / np.abs(ay)) ** 2)
    return ratio, ax, ay, rel, rx, ry


def report(ls: A.LoopStream, t0, t1, freqs, axes, in_name, out_name, poly):
    t = ls.t
    sel = (t >= t0) & (t <= t1)
    if sel.sum() < 10:
        raise SystemExit(f"window [{t0},{t1}] s holds {sel.sum()} samples (log spans {t[0]:.1f}..{t[-1]:.1f} s)")
    span = t[sel][-1] - t[sel][0]
    if span < 2.0 / min(freqs):
        print(f"WARNING: window {span:.1f}s < 2 periods of {min(freqs)} Hz; low tones will be poorly separated.")
    print(f"source: {ls.source}\nwindow {t0}..{t1} s ({span:.1f}s, fs~{ls.fs:.0f}Hz) poly={poly} "
          f"input={in_name} output={out_name}")
    results = {}
    for ax in axes:
        d = ls.axes[ax]
        if in_name not in d or out_name not in d:
            print(f"[{ax}] skipped: missing {[n for n in (in_name, out_name) if n not in d]} (see field_map.py)")
            continue
        ratio, ax_, ay_, rel, rx, ry = tone_ratio(t[sel], d[in_name][sel], d[out_name][sel], freqs, poly)
        print(f"\n[{ax}] freq(Hz)  |in|      |out|     ratio   phase(deg)  ~1sigma(rel)   resid_rms in/out")
        for k, f in enumerate(freqs):
            print(f"       {f:7.4f}  {abs(ax_[k]):.4e} {abs(ay_[k]):.4e} {abs(ratio[k]):7.4f} "
                  f"{math.degrees(np.angle(ratio[k])):9.2f}   {rel[k]*100:6.2f}%   {rx:.2e}/{ry:.2e}")
        results[ax] = ratio
    return results


# ---------------------------------------------------------------------------
# Synthetic data / 合成データ
# ---------------------------------------------------------------------------
def h2nd(f, fn=2.0, zeta=0.6, delay=0.0):
    """True 2nd-order response (+ pure delay) at frequency f [Hz]. / 真の2次系応答（＋むだ時間）。"""
    s = 1j * 2 * math.pi * np.asarray(f, float)
    wn = 2 * math.pi * fn
    return wn ** 2 / (s ** 2 + 2 * zeta * wn * s + wn ** 2) * np.exp(-s * delay)


def synth_multisine(freqs, fs=200.0, T=100.0, amp=0.04, fn=2.0, zeta=0.6, delay=0.0,
                    noise_in=0.001, noise_out=0.002, trim=0.01, drift=2e-4, seed=1):
    """
    Setpoint = trim + multisine (random phases); output via time-domain lsim of the 2nd-order
    plant (+ delay by shifting the input) plus drift and noise. Window should start after the
    transient. 時間領域シミュレーション（lsim）で出力を作る。
    """
    from scipy import signal
    rng = np.random.default_rng(seed)
    t = np.arange(0, T, 1 / fs)
    ph = rng.uniform(0, 2 * math.pi, len(freqs))
    exc = sum(amp * np.sin(2 * math.pi * f * t + p) for f, p in zip(freqs, ph))
    sp = trim + exc
    wn = 2 * math.pi * fn
    sys_ = signal.lti([wn ** 2], [1, 2 * zeta * wn, wn ** 2])
    sd = np.interp(t - delay, t, sp, left=sp[0])
    _, y, _ = signal.lsim(sys_, sd, t, X0=[0, 0])
    y = y + drift * t
    return t, sp + rng.normal(0, noise_in, len(t)), y + rng.normal(0, noise_out, len(t)), exc


def selftest(tol=0.02):
    freqs = [0.125, 0.25, 0.5, 0.875, 1.5, 3.0]
    ok_all = True
    for delay in (0.0, 0.04):
        t, sp, y, exc = synth_multisine(freqs, delay=delay)
        # pass through the real loader path: write a CSV with FIELD_MAP names, read it back
        # 実ローダ経路の検証: FIELD_MAP の名前で CSV を書いて読み戻す
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "synthetic.csv")
            nm = lambda key, ax="roll": field_map.FIELD_MAP[key][0].format(axis=ax)  # noqa: E731
            with open(p, "w") as fh:
                fh.write(f"{field_map.TIME_COLUMNS[0]},{nm('setpoint')},{nm('tilt')}\n")
                for i in range(len(t)):
                    fh.write(f"{int(t[i]*1e6)},{sp[i]:.9f},{y[i]:.9f}\n")
            ls = A.load_loop_stream(p)
        res = report(ls, 30.0, 100.0, freqs, ["roll"], "setpoint", "tilt", poly=1)["roll"]
        truth = h2nd(freqs, delay=delay)
        err = np.abs(res / truth - 1)
        pherr = np.degrees(np.angle(res / truth))
        print(f"\nSELFTEST delay={delay*1e3:.0f} ms: true |H| = {np.round(np.abs(truth), 4).tolist()}")
        print(f"  relative complex error = {np.round(err*100, 3).tolist()} %   phase error = {np.round(pherr, 3).tolist()} deg")
        good = bool(np.all(err < tol))
        print(f"  -> {'PASS' if good else 'FAIL'} (all < {tol*100:.0f} %)")
        ok_all &= good
    return ok_all


def synth_loop_stream(path_csv, fs=400.0, T=90.0, freqs=(0.125, 0.25, 0.5, 0.875, 1.5, 3.0), amp=0.03,
                      sat=0.05):
    """
    Write a synthetic CSV carrying ALL logical signals (for plotting demos): a simple
    attitude PID -> rate PID -> torque (clamped) -> rate -> tilt closed loop, roll + pitch.
    全論理信号を含む合成 CSV（作図デモ用）。単純な姿勢PID→レートPID→トルク(クランプ)→傾き。
    """
    rng = np.random.default_rng(3)
    n = int(T * fs)
    dt = 1 / fs
    cols = {field_map.TIME_COLUMNS[0]: (np.arange(n) * dt * 1e6 + 1e8).astype(np.int64)}
    for axi, ax in enumerate(field_map.AXES):
        ph = rng.uniform(0, 2 * math.pi, len(freqs))
        tt = np.arange(n) * dt
        exc = sum(amp * np.sin(2 * math.pi * f * tt + p) for f, p in zip(freqs, ph)) * (1.0 if axi == 0 else 0.8)
        trim = 0.005 * (axi + 1)
        tilt = rate = ui_rate = ui_att = 0.0
        prev_err = 0.0
        out = {k: np.zeros(n) for k in (*field_map.FIELD_MAP, "clamp_flags")}
        kp_att, ki_att, kd_att = 6.0, 1.5, 0.05
        kp_r, ki_r = 0.05, 0.5
        for i in range(n):
            sp = trim + exc[i]
            err = sp - tilt
            p_ = kp_att * err
            ui_att += ki_att * err * dt
            d_ = kd_att * (err - prev_err) / dt
            prev_err = err
            rate_sp = p_ + ui_att + d_
            flags = 0
            if abs(rate_sp) > 3.0:
                rate_sp = math.copysign(3.0, rate_sp); flags |= 1
            e_r = rate_sp - rate
            ui_rate += ki_r * e_r * dt
            pre = kp_r * e_r + ui_rate
            post = max(-sat, min(sat, pre))
            if post != pre:
                flags |= 4
                ui_rate -= (pre - post)  # simple back-calculation / 簡易バックカルキュレーション
            rate += dt * (60.0 * post - 20.0 * rate)
            tilt += dt * rate
            rec = dict(setpoint=sp, tilt=tilt + rng.normal(0, 5e-4), att_p=p_, att_i=ui_att, att_d=d_,
                       rate_sp=rate_sp, rate_i=ui_rate, rate_out_pre=pre, rate_out_post=post,
                       clamp_flags=flags, excitation=exc[i])
            for k, v in rec.items():
                out[k][i] = v
        for k, v in out.items():
            if k == "clamp_flags":
                # unpack to the real stream's per-flag 0/1 columns / 実ストリームの旗別 0/1 列へ展開
                for bit, pat in field_map.FLAG_COLUMNS.items():
                    cols[pat.format(axis=ax)] = ((v.astype(np.int64) >> bit) & 1).astype(float)
            else:
                cols[field_map.FIELD_MAP[k][0].format(axis=ax)] = v
    flag_cols = {pat.format(axis=a) for pat in field_map.FLAG_COLUMNS.values() for a in field_map.AXES}
    names = list(cols)
    with open(path_csv, "w") as fh:
        fh.write(",".join(names) + "\n")
        for i in range(n):
            fh.write(",".join(str(int(cols[c][i])) if c == field_map.TIME_COLUMNS[0] or c in flag_cols
                              else f"{cols[c][i]:.7g}" for c in names) + "\n")
    return path_csv


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--t0", type=float, default=None, help="window start [s] (flight-relative)")
    ap.add_argument("--t1", type=float, default=None, help="window end [s]")
    ap.add_argument("--freqs", default="0.125,0.25,0.5,0.875,1.5,3")
    ap.add_argument("--axes", default="roll,pitch")
    ap.add_argument("--input", default="setpoint", help="logical name of the reference (field_map.FIELD_MAP key)")
    ap.add_argument("--output", default="tilt", help="logical name of the output")
    ap.add_argument("--poly", type=int, default=1, help="0=offset, 1=offset+drift, 2=+quadratic")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(0 if selftest() else 1)
    if not args.log:
        ap.error("LOG or --selftest required")
    try:
        ls = A.load_loop_stream(args.log)
    except (LookupError, ValueError) as exc:
        sys.exit(f"Cannot read signals: {exc}")
    if not ls.full:
        print("NOTE: new loop stream not present in this log -> fallback to ctrl_ref.angle_ref vs estimator tilt (50 Hz).")
    t0 = ls.t[0] if args.t0 is None else args.t0
    t1 = ls.t[-1] if args.t1 is None else args.t1
    report(ls, t0, t1, [float(f) for f in args.freqs.split(",")], args.axes.split(","),
           args.input, args.output, args.poly)


if __name__ == "__main__":
    main()
