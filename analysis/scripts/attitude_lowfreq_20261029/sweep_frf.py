#!/usr/bin/env python3
"""
sweep_frf.py -- frequency response of the tilt loop from manual stick-sweep flights.
sweep_frf.py -- 手動スティックスイープ飛行から傾きループの周波数応答を求める。

input  x = ctrl_ref.angle_ref  (tilt setpoint incl. trim, rad, 50 Hz)
output y = estimator tilt (from the quaternion)            -> "est"
           gyro-integrated tilt (independent of the estimator) -> "gyro"
check  est-vs-gyro: y = estimator tilt, x = gyro tilt        -> "est/gyro"

Estimators (Welch cross-spectra; conj(X)*Y convention, so phase<0 = output lags):
  H1 = Sxy / Sxx        (unbiased if the INPUT is clean; output noise averages out;
                         input-side noise biases it LOW)
  H2 = Syy / conj(Sxy)  (unbiased if the OUTPUT is clean; input-side noise averages out;
                         output-side noise biases it HIGH)
  coherence = |Sxy|^2 / (Sxx Syy)
The truth lies between H1 and H2 when both sides are noisy.
真値は、入出力の両方にノイズがあるとき H1 と H2 の間にある。

Segment length: fs = 50 Hz, nperseg = 800 -> 16 s windows, bin spacing 0.0625 Hz
(< 0.1 Hz, resolves 0.1 Hz; every target 0.125/0.25/0.5/0.875/1.5/3 Hz is exactly on a bin;
a 16 s window holds two periods of 0.125 Hz). Cost: few averages on a 20-50 s flight.
nperseg = 400 (8 s, 0.125 Hz bins) is run as well because the 2026-06-22 flights are
only 11-23 s airborne. Hann window, 75 % overlap, linear detrend per window.
Spectra are POOLED per date by summing window spectra (not by averaging H).

Usage: python3 sweep_frf.py [--nperseg 800,400] [--coh-min 0.5] [--modes 2] [--outdir out] [logs...]
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attlib as A  # noqa: E402

FS = 50.0
TARGETS = [0.125, 0.25, 0.5, 0.875, 1.5, 3.0]
BAND = (0.15, 3.0)

DEFAULT_LOGS = {
    "2026-06-22": ["20260622T174939", "20260622T180635", "20260622T180708",
                   "20260622T180739", "20260622T180847"],
    "2026-07-17": ["20260717T211648", "20260717T223206", "20260717T224508"],
}


class Acc:
    """Accumulator of windowed auto/cross spectra. / 窓ごとのスペクトルの累積器。"""

    def __init__(self, nperseg: int):
        self.n = nperseg
        self.f = np.fft.rfftfreq(nperseg, 1 / FS)
        self.sxx = np.zeros(len(self.f))
        self.syy = np.zeros(len(self.f))
        self.sxy = np.zeros(len(self.f), complex)
        self.k = 0
        self.dur = 0.0

    def add_segment(self, x, y, overlap=0.75):
        n = self.n
        if len(x) < n:
            return
        hop = max(1, int(round(n * (1 - overlap))))
        win = np.hanning(n)
        tt = np.arange(n)
        for s in range(0, len(x) - n + 1, hop):
            xs, ys = x[s:s + n], y[s:s + n]
            # linear detrend / 線形デトレンド
            xs = xs - np.polyval(np.polyfit(tt, xs, 1), tt)
            ys = ys - np.polyval(np.polyfit(tt, ys, 1), tt)
            X, Y = np.fft.rfft(xs * win), np.fft.rfft(ys * win)
            self.sxx += np.abs(X) ** 2
            self.syy += np.abs(Y) ** 2
            self.sxy += np.conj(X) * Y
            self.k += 1
        self.dur += len(x) / FS

    def merge(self, o: "Acc"):
        self.sxx += o.sxx; self.syy += o.syy; self.sxy += o.sxy
        self.k += o.k; self.dur += o.dur

    def frf(self):
        h1 = self.sxy / self.sxx
        h2 = self.syy / np.conj(self.sxy)
        coh = np.abs(self.sxy) ** 2 / (self.sxx * self.syy)
        return h1, h2, coh


def collect_flight(fl: A.Flight, nperseg: int, modes, accs: dict):
    """Fill accs[(axis, signal)] for one flight. Returns (longest_seg_s, n_windows). / 1 フライト分を累積。"""
    segs = A.airborne_segments(fl, modes=modes, min_len=2.0)
    r_est, p_est = A.est_tilt_on_ctrl(fl)
    est = (r_est, p_est)
    longest = max([(b - a) / FS for a, b in segs], default=0.0)
    for (a, b) in segs:
        gr, gp = A.gyro_tilt_on_ctrl(fl, a, b)
        gyro = (gr, gp)
        for ax in range(2):
            x = fl.angle_ref[a:b, ax]
            accs[(ax, "est")].add_segment(x, est[ax][a:b])
            accs[(ax, "gyro")].add_segment(x, gyro[ax])
            accs[(ax, "est/gyro")].add_segment(gyro[ax], est[ax][a:b])
    return longest


def new_accs(nperseg):
    return {(ax, s): Acc(nperseg) for ax in range(2) for s in ("est", "gyro", "est/gyro")}


def bin_of(f, target):
    return int(np.argmin(np.abs(f - target)))


def summarize(acc: Acc, coh_min: float):
    """Rows at target bins + band stats. / 目標周波数ビンの値と帯域統計。"""
    f = acc.f
    h1, h2, coh = acc.frf()
    rows = []
    for t in TARGETS:
        i = bin_of(f, t)
        ok = coh[i] >= coh_min
        rows.append(dict(freq=f[i], h1=h1[i] if ok else np.nan, h2=h2[i] if ok else np.nan, coh=coh[i]))
    sel = (f >= BAND[0]) & (f <= BAND[1]) & (coh >= coh_min)
    band = dict(nbins=int(sel.sum()), nband=int(((f >= BAND[0]) & (f <= BAND[1])).sum()))
    if sel.any():
        band["h1_mean_mag"] = float(np.mean(np.abs(h1[sel])))
        band["h2_mean_mag"] = float(np.mean(np.abs(h2[sel])))
        band["h1_mean_phase"] = float(np.degrees(np.angle(np.mean(h1[sel] / np.abs(h1[sel])))))
        band["h2_mean_phase"] = float(np.degrees(np.angle(np.mean(h2[sel] / np.abs(h2[sel])))))
        # input-power-weighted band estimate / 入力パワー重み付きの帯域推定
        band["h1_pw"] = complex(np.sum(acc.sxy[sel]) / np.sum(acc.sxx[sel]))
        band["h2_pw"] = complex(np.sum(acc.syy[sel]) / np.sum(np.conj(acc.sxy[sel])))
    return rows, band


def fmt(h):
    if h is None or not np.isfinite(np.abs(h)):
        return "    --       --"
    return f"{abs(h):6.3f} {np.degrees(np.angle(h)):7.1f}"


def print_table(title, acc, signal, coh_min):
    rows, band = summarize(acc, coh_min)
    print(f"\n[{title}] {signal}  windows={acc.k} data={acc.dur:.0f}s nperseg={acc.n} df={FS/acc.n:.4f}Hz")
    print("  freq(Hz)  |H1| ph1(deg) | |H2| ph2(deg) | coh")
    for r in rows:
        print(f"  {r['freq']:7.4f}  {fmt(r['h1'])} | {fmt(r['h2'])} | {r['coh']:.2f}")
    if band["nbins"]:
        print(f"  band {BAND[0]}-{BAND[1]}Hz (coh>={coh_min}, {band['nbins']}/{band['nband']} bins): "
              f"mean|H1|={band['h1_mean_mag']:.3f} ph={band['h1_mean_phase']:.1f} | "
              f"mean|H2|={band['h2_mean_mag']:.3f} ph={band['h2_mean_phase']:.1f} | "
              f"power-weighted H1={fmt(band['h1_pw']).strip()} H2={fmt(band['h2_pw']).strip()}")
    else:
        print(f"  band {BAND[0]}-{BAND[1]}Hz: no bin with coherence >= {coh_min}")
    return rows, band


def write_csv(path, records):
    cols = ["tag", "group", "axis", "signal", "freq_hz", "H1_mag", "H1_phase_deg", "H2_mag",
            "H2_phase_deg", "coherence", "gated", "windows", "data_s"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        w.writerows(records)


def make_records(tag, group, acc, ax, signal, coh_min):
    h1, h2, coh = acc.frf()
    out = []
    for i, f in enumerate(acc.f):
        if f == 0:
            continue
        out.append([tag, group, ("roll", "pitch")[ax], signal, f"{f:.4f}",
                    f"{abs(h1[i]):.5f}", f"{np.degrees(np.angle(h1[i])):.2f}",
                    f"{abs(h2[i]):.5f}", f"{np.degrees(np.angle(h2[i])):.2f}",
                    f"{coh[i]:.4f}", int(coh[i] >= coh_min), acc.k, f"{acc.dur:.1f}"])
    return out


def bode_plot(path, title, accs, coh_min):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 2, figsize=(11, 10), sharex=True)
    style = {"est": ("C0", "-"), "gyro": ("C3", "--")}
    for ax in range(2):
        for sig, (col, ls) in style.items():
            acc = accs[(ax, sig)]
            if acc.k == 0:
                continue
            h1, h2, coh = acc.frf()
            g = coh >= coh_min
            f = acc.f[1:]
            for name, h, mk in (("H1", h1, "o"), ("H2", h2, "s")):
                hh = h[1:]; gg = g[1:]
                mag = np.where(gg, np.abs(hh), np.nan)
                ph = np.where(gg, np.degrees(np.angle(hh)), np.nan)
                lab = f"{name} {sig}"
                kw = dict(color=col, ls=ls, marker=mk, ms=3, lw=1, alpha=0.9 if name == "H1" else 0.5, label=lab)
                axs[0, ax].plot(f, mag, **kw)
                axs[1, ax].plot(f, 20 * np.log10(mag), **kw)
                axs[2, ax].plot(f, ph, **kw)
            axs[3, ax].plot(f, coh[1:], color=col, ls=ls, lw=1, label=f"coh {sig}")
        axs[0, ax].axhline(1, color="k", lw=0.5)
        axs[1, ax].axhline(0, color="k", lw=0.5)
        axs[3, ax].axhline(coh_min, color="gray", lw=0.8, ls=":")
        axs[0, ax].set_title(("roll", "pitch")[ax])
        axs[0, ax].set_ylabel("|H| (ratio)")
        axs[1, ax].set_ylabel("|H| (dB)")
        axs[2, ax].set_ylabel("phase (deg)")
        axs[3, ax].set_ylabel("coherence")
        axs[3, ax].set_xlabel("frequency (Hz)")
        for r in range(4):
            axs[r, ax].set_xscale("log"); axs[r, ax].set_xlim(0.08, 8)
            axs[r, ax].grid(True, which="both", alpha=0.3)
        axs[0, ax].set_ylim(0, 2.5)
        axs[3, ax].set_ylim(0, 1.02)
    axs[0, 0].legend(fontsize=7, ncol=2)
    fig.suptitle(f"{title}  (points shown only where coherence >= {coh_min})")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*", help="jsonl / sflog paths (default: the 8 sweep flights)")
    ap.add_argument("--nperseg", default="800,400", help="comma list of window lengths in samples at 50 Hz")
    ap.add_argument("--coh-min", type=float, default=0.5)
    ap.add_argument("--modes", default="2", help="flight_mode values to keep (2=ALT_HOLD)")
    ap.add_argument("--outdir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
    args = ap.parse_args()
    modes = tuple(int(m) for m in args.modes.split(","))
    os.makedirs(args.outdir, exist_ok=True)

    groups = {}
    if args.logs:
        groups["custom"] = args.logs
    else:
        for d, stamps in DEFAULT_LOGS.items():
            groups[d] = [A.jsonl_path(s) for s in stamps]
    flights = {}
    for g, paths in groups.items():
        for p in paths:
            flights[p] = A.load_flight(p)
    for g, paths in groups.items():
        print(f"\n=== {g}: gains (status pid_roll/pid_pitch = [Kp, Ti, Td]) ===")
        for p in paths:
            fl = flights[p]
            segs = A.airborne_segments(fl, modes=modes, min_len=2.0)
            print(f"  {fl.name}: roll={np.round(fl.gains.get('pid_roll', []), 6).tolist()} "
                  f"pitch={np.round(fl.gains.get('pid_pitch', []), 6).tolist()} "
                  f"airborne segs(s)={[float(round((b - a) / FS, 1)) for a, b in segs]}")

    for nps in [int(s) for s in args.nperseg.split(",")]:
        tag = f"n{nps}"
        print(f"\n################ nperseg={nps} ({nps/FS:.1f} s, df={FS/nps:.4f} Hz) ################")
        records = []
        for g, paths in groups.items():
            pooled = new_accs(nps)
            for p in paths:
                fl = flights[p]
                accs = new_accs(nps)
                collect_flight(fl, nps, modes, accs)
                if accs[(0, "est")].k == 0:
                    print(f"\n[{fl.name}] skipped: no airborne segment >= {nps/FS:.0f} s")
                    continue
                for key, acc in accs.items():
                    pooled[key].merge(acc)
                    records += make_records(tag, fl.name, acc, key[0], key[1], args.coh_min)
                for ax in range(2):
                    for sig in ("est", "gyro", "est/gyro"):
                        print_table(f"{fl.name} {('roll','pitch')[ax]}", accs[(ax, sig)], sig, args.coh_min)
                bode_plot(os.path.join(args.outdir, f"bode_{tag}_{fl.name}.png"),
                          f"{fl.name} nperseg={nps}", accs, args.coh_min)
            for key, acc in pooled.items():
                records += make_records(tag, f"POOLED {g}", acc, key[0], key[1], args.coh_min)
            print(f"\n----- POOLED {g} (nperseg={nps}) -----")
            for ax in range(2):
                for sig in ("est", "gyro", "est/gyro"):
                    print_table(f"POOLED {g} {('roll','pitch')[ax]}", pooled[(ax, sig)], sig, args.coh_min)
            if pooled[(0, "est")].k:
                bode_plot(os.path.join(args.outdir, f"bode_{tag}_pooled_{g}.png"),
                          f"POOLED {g} nperseg={nps}", pooled, args.coh_min)
        write_csv(os.path.join(args.outdir, f"frf_{tag}.csv"), records)
    print(f"\nwrote CSV + PNG to {args.outdir}")


if __name__ == "__main__":
    main()
