#!/usr/bin/env python3
"""
loop_signals_plot.py -- time-series view of the attitude / rate loop signals (new log stream).
loop_signals_plot.py -- 姿勢・レートループ信号の時系列表示（新ログストリーム用）。

Per axis (roll, pitch), top to bottom:
  1 setpoint (after trim + test signal) vs estimator tilt, plus excitation
  2 attitude PID terms P, I, D
  3 attitude PID output = rate setpoint
  4 rate PID I term
  5 rate PID output before / after clamp
  6 clamp flag bits (one row per bit, bit meanings in field_map.CLAMP_BITS)
and prints the fraction of time each clamp flag bit is set (also in the window).
軸ごとに上から: 目標と傾き／姿勢PID P,I,D／レート目標／レートI項／クランプ前後出力／クランプ旗。

If the stream is absent the script says so and exits with status 2 (nothing is faked).
ストリームが無ければ明示して終了コード 2 で終わる（偽の図は作らない）。

Usage: python3 loop_signals_plot.py LOG [--t0 S --t1 S] [--outdir DIR]
       python3 loop_signals_plot.py --demo        # synthetic stream, only to test plotting
Field names: field_map.py.   項目名: field_map.py
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attlib as A  # noqa: E402
import field_map  # noqa: E402

D2R_NOTE = "angles in rad, rates in rad/s unless the firmware says otherwise"


def clamp_summary(ls: A.LoopStream, sel):
    print("\nClamp flag summary (fraction of samples with the bit set):")
    for ax in field_map.AXES:
        fl = ls.axes[ax].get("clamp_flags")
        if fl is None:
            print(f"  [{ax}] clamp_flags missing")
            continue
        v = np.nan_to_num(fl[sel]).astype(np.int64)
        print(f"  [{ax}] samples={len(v)}  any bit set: {np.mean(v != 0) * 100:.2f} %")
        for b in sorted(field_map.CLAMP_BITS):
            print(f"      bit{b} ({field_map.CLAMP_BITS[b]}): {np.mean((v >> b) & 1) * 100:.2f} %")
        extra = int(np.bitwise_or.reduce(v)) >> (max(field_map.CLAMP_BITS) + 1)
        if extra:
            print("      WARNING: bits above the documented ones are used; update CLAMP_BITS in field_map.py")


def plot(ls: A.LoopStream, t0, t1, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sel = (ls.t >= t0) & (ls.t <= t1)
    t = ls.t[sel]
    fig, axs = plt.subplots(6, 2, figsize=(14, 14), sharex=True)
    for c, ax in enumerate(field_map.AXES):
        d = ls.axes[ax]

        def g(k):
            return d[k][sel] if k in d else None

        def line(r, k, label, **kw):
            y = g(k)
            if y is not None:
                axs[r, c].plot(t, y, lw=0.8, label=label, **kw)

        line(0, "setpoint", "setpoint"); line(0, "tilt", "estimator tilt"); line(0, "excitation", "excitation", alpha=0.5)
        line(1, "att_p", "att P"); line(1, "att_i", "att I"); line(1, "att_d", "att D")
        line(2, "rate_sp", "rate setpoint (att out)")
        line(3, "rate_i", "rate I")
        line(4, "rate_out_pre", "rate out (pre-clamp)"); line(4, "rate_out_post", "rate out (post-clamp)", ls="--")
        fl = g("clamp_flags")
        if fl is not None:
            v = np.nan_to_num(fl).astype(np.int64)
            for b in sorted(field_map.CLAMP_BITS):
                axs[5, c].step(t, ((v >> b) & 1) * 0.8 + b, where="post", lw=0.8,
                               label=f"bit{b}: {field_map.CLAMP_BITS[b]}")
        axs[0, c].set_title(ax)
        for r, yl in enumerate(["tilt [rad]", "att PID terms", "rate sp [rad/s]", "rate I", "rate out", "clamp bits"]):
            axs[r, c].set_ylabel(yl); axs[r, c].grid(alpha=0.3)
            if axs[r, c].get_legend_handles_labels()[0]:
                axs[r, c].legend(fontsize=6, loc="upper right")
        axs[5, c].set_xlabel("time [s]")
    fig.suptitle(os.path.basename(ls.source))
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?")
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--outdir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    if args.demo:
        import sine_fit
        args.log = sine_fit.synth_loop_stream(os.path.join(args.outdir, "synthetic_loop_stream.csv"), T=60.0)
        print(f"demo: wrote synthetic stream {args.log} (NOT flight data)")
    if not args.log:
        ap.error("LOG or --demo required")
    try:
        ls = A.load_loop_stream(args.log)
    except (LookupError, ValueError) as exc:
        print(f"Cannot read the loop stream: {exc}\nNothing plotted.")
        sys.exit(2)
    if not ls.full:
        print(f"The new loop stream is NOT present in {args.log}.\n"
              f"Looked for stream/id names {field_map.STREAM_SOURCES['bundle_stream_names']} "
              f"(and {field_map.STREAM_SOURCES['jsonl_ids']} in jsonl). If the firmware uses other names, "
              f"edit field_map.py. Nothing plotted.")
        sys.exit(2)
    if ls.missing:
        print("Missing logical signals (not plotted):", ", ".join(ls.missing))
    t0 = ls.t[0] if args.t0 is None else args.t0
    t1 = ls.t[-1] if args.t1 is None else args.t1
    sel = (ls.t >= t0) & (ls.t <= t1)
    name = os.path.basename(args.log).replace(".sflog.zip", "").replace(".jsonl", "").replace(".csv", "")
    out = os.path.join(args.outdir, f"loop_signals_{name}.png")
    plot(ls, t0, t1, out)
    clamp_summary(ls, sel)
    print(f"\nwrote {out}  ({D2R_NOTE})")


if __name__ == "__main__":
    main()
