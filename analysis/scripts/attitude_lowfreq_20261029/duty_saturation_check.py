#!/usr/bin/env python3
"""Motor-duty saturation check: real flight logs vs SILS bundles.
モータのデューティ比の飽和の確認: 実機の飛行記録と SILS の記録を比べる。

Why / なぜ:
    In SILS with sensor noise (--noise n0) the tilt tracking collapsed although the
    rate-PID clamp flag stayed almost unset. The duty then swung with std ~0.26 and sat
    at 1.0 ~27 % of the time, so low-frequency torque was lost after the mixer.
    This script checks whether real flights show the same duty saturation.
    SILS で雑音あり（--noise n0）にすると、角速度 PID のクランプの旗はほぼ立たないのに傾きの
    追従が大きく落ちた。そのときデューティ比は標準偏差 約 0.26 で振れ、約 27% の時間 1.0 に
    当たっていた（ミキサーの先で低い周波数のトルクが失われる）。実機でも同じ飽和が起きているかを確かめる。

Usage / 使い方:
    python3 duty_saturation_check.py                       # default real logs / 既定の実機の記録
    python3 duty_saturation_check.py --sils B.sflog.zip    # also a SILS bundle / SILS の記録も
"""
import argparse
import csv
import io
import json
import zipfile

import numpy as np

LOG_DIR = "/Users/kouhei/tmp/github/stampfly_ecosystem/logs"
DEFAULT_STAMPS = ["20260622T174939", "20260622T180847", "20260622T173150",
                  "20260717T211648", "20260717T224508"]
SATURATED_DUTY = 0.99   # duty at or above this counts as saturated / これ以上を飽和とみなす
AIRBORNE_THRUST_N = 0.25  # thrust above this counts as airborne / これを超える推力を空中とみなす
ALT_HOLD_MODE = 2         # ctrl_ref mode of ALT_HOLD (POS_HOLD is 3) / ALT_HOLD のモード番号


def real_duty(stamp):
    """Duty samples (50 Hz ctrl_ref) while airborne in ALT_HOLD or above.
    ALT_HOLD 以上で空中のときのデューティ比（50 Hz の ctrl_ref）。"""
    rows = []
    with open(f"{LOG_DIR}/stampfly_udp_{stamp}.jsonl") as f:
        for line in f:
            if '"ctrl_ref"' not in line:
                continue
            record = json.loads(line)
            if record["total_thrust"] > AIRBORNE_THRUST_N and record["mode"] >= ALT_HOLD_MODE:
                rows.append(record["motor_duty"])
    return np.array(rows)


def sils_duty(path, t0, t1):
    """Duty samples (400 Hz motor.csv) of a SILS bundle within [t0, t1] s.
    SILS の記録の [t0, t1] 秒のデューティ比（400 Hz の motor.csv）。"""
    with zipfile.ZipFile(path) as bundle:
        reader = csv.DictReader(io.TextIOWrapper(bundle.open("motor.csv")))
        rows = [(float(r["timestamp_us"]) * 1e-6,
                 [float(r[k]) for k in ("duty_FR", "duty_RR", "duty_RL", "duty_FL")])
                for r in reader]
    return np.array([d for t, d in rows if t0 < t < t1])


def report(name, duty):
    """Print mean, std and saturated fraction per motor (FR, RR, RL, FL).
    モータごと（FR, RR, RL, FL）の平均・標準偏差・飽和の割合を表示する。"""
    print(f"{name:42s} n={len(duty):6d} mean={np.round(duty.mean(0), 3)} "
          f"std={np.round(duty.std(0), 3)} frac>={SATURATED_DUTY}="
          f"{np.round((duty >= SATURATED_DUTY).mean(0), 3)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sils", nargs="*", default=[], help="SILS .sflog.zip bundles")
    parser.add_argument("--t0", type=float, default=28.5, help="SILS window start [s]")
    parser.add_argument("--t1", type=float, default=48.5, help="SILS window end [s]")
    args = parser.parse_args()
    for stamp in DEFAULT_STAMPS:
        report(stamp, real_duty(stamp))
    for path in args.sils:
        report(path.split("/")[-1], sils_duty(path, args.t0, args.t1))


if __name__ == "__main__":
    main()
