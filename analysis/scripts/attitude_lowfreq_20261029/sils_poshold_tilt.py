#!/usr/bin/env python3
"""
sils_poshold_tilt.py - SILS check of the tilt test signal in POS_HOLD (position loop holds the
vehicle while the sine is added after the position loop's output).
sils_poshold_tilt.py - POS_HOLD で傾き試験信号を SILS で確認する（位置ループが機体を保持し、
その出力の後に正弦波を加算する）。

For each tone: POS_HOLD auto-takeoff, `sysid tilt roll sine`, then reports stable (the signal ran to
the end, stop reason 1), max horizontal excursion from the hold point (truth, at excitation start),
and T = tilt / att_sp (solo_report method (b)).
各トーンについて POS_HOLD で自動離陸し `sysid tilt` を実行、安定（最後まで走行）、保持点からの
水平最大変位（真値）、T = tilt / att_sp を表示する。
Usage: python3 sils_poshold_tilt.py [freq,amp_deg,dur ...]    (default: the 5 tones of the plan)
"""
import glob
import math
import os
import shutil
import subprocess
import sys
import zipfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import attlib as A  # noqa: E402
import solo_report  # noqa: E402

WORKTREE = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SCN = """\
#  <t>  ch  <thr> <roll> <pitch> <yaw> <arm> <hold_ms> <rate_hz> <alt> <?> <pos>
   0    rc   2048  2048   2048    2048  0     6000      50
   +    rc   2048  2048   2048    2048  0     1500      50        0     0     1
   +    rc   2048  2048   2048    2048  1     1000      50        0     0     1
   +    rc   2048  2048   2048    2048  1     10000     50        0     0     1
   +    api  "command"
   +    api  "sysid tilt roll sine {amp} {f} {dur}"
   +    rc   2048  2048   2048    2048  1     {hold}     50        0     0     1
"""
DEFAULT = ["0.25,2,20", "0.5,2,20", "1,2,15", "2,2,15", "0.5,4,15"]


def run(f, amp, dur, extra=()):
    rid = f"poshold_{str(f).replace('.', 'p')}_{amp:g}deg"
    scn = f"/tmp/ph/{rid}.scn"
    os.makedirs("/tmp/ph", exist_ok=True)
    open(scn, "w").write(SCN.format(amp=amp, f=f, dur=dur, hold=int((dur + 6) * 1000)))
    total = int((6 + 1.5 + 1 + 10 + 0.5 + dur + 6 + 8) * 1e6)
    cmd = (f"cd {WORKTREE} && source setup_env.sh >/dev/null 2>&1 && PYTHONPATH={WORKTREE}/lib "
           f"sf sils scenario {scn} --target vehicle --duration {total} --param attitude.trim.learn=0 " + " ".join(extra))
    subprocess.run(["zsh", "-c", cmd], capture_output=True, text=True)
    d = os.path.join(WORKTREE, "simulator", "sils", "viz", f"out_scn_{rid}")
    zips = glob.glob(os.path.join(d, "*.sflog.zip"))
    if not zips:
        return None
    out = f"/tmp/ph/{rid}.sflog.zip"
    shutil.copy(zips[0], out)
    shutil.rmtree(d, ignore_errors=True)
    return out


def analyse(path, f, amp, dur):
    s = A.read_bundle_streams(path)
    al = s["attitude_loop"]
    ta = al["timestamp_us"] * 1e-6
    act = al["excite_active"] > 0.5
    if act.sum() < 20:
        return "excitation never active"
    t_on, t_off = ta[act][0], ta[act][-1]
    res = {"ran_s": t_off - t_on, "stop_reason": int(al["excite_stop_reason"][-1]),
           "ended_early": (t_off - t_on) < dur - 0.5}
    tr = s["truth"]
    tt = tr["timestamp_us"] * 1e-6
    i0 = np.searchsorted(tt, t_on)
    m = (tt >= t_on) & (tt <= t_off + 3)
    dx, dy = tr["pos_x"][m] - tr["pos_x"][i0], tr["pos_y"][m] - tr["pos_y"][i0]
    res["max_excursion_m"] = float(np.max(np.hypot(dx, dy)))
    res["max_dy_m"] = float(np.max(np.abs(dy)))
    res["alt_drift_m"] = float(np.max(np.abs(tr["pos_z"][m] - tr["pos_z"][i0])))
    sel = (ta >= t_on + 2) & (ta <= t_off - 2)
    fit = solo_report.fit_ratio(ta[sel], al["att_sp_roll"][sel], al["tilt_roll"][sel], f)
    lp = solo_report.derive_loop(fit["T"])
    res.update(absT=lp["absT"], angT=lp["angT"], sp_amp_deg=math.degrees(fit["ref_amp"]), r2=fit["r2_out"])
    res["tilt_max_deg"] = float(np.degrees(np.max(np.abs(al["tilt_roll"][act]))))
    return res


def main():
    specs = sys.argv[1:] or DEFAULT
    for spec in specs:
        f, amp, dur = (float(x) for x in spec.split(","))
        p = run(f, amp, dur)
        if p is None:
            print(f"{spec}: NO BUNDLE (scenario failed)")
            continue
        r = analyse(p, f, amp, dur)
        if isinstance(r, str):
            print(f"{spec}: {r}")
            continue
        stable = (not r["ended_early"]) and r["stop_reason"] == 1 and r["max_excursion_m"] < 0.4 and r["tilt_max_deg"] < 15
        print(f"{f:g} Hz {amp:g} deg {dur:g} s: stable={'yes' if stable else 'NO'} ran {r['ran_s']:.1f}s stop={r['stop_reason']} "
              f"max_excursion={r['max_excursion_m']:.3f} m (|dy| {r['max_dy_m']:.3f}) alt_drift={r['alt_drift_m']:.3f} m "
              f"tilt_max={r['tilt_max_deg']:.1f} deg  |T|={r['absT']:.3f} angT={r['angT']:+.1f} deg "
              f"sp_amp={r['sp_amp_deg']:.2f} deg r2={r['r2']:.3f}", flush=True)


if __name__ == "__main__":
    main()
