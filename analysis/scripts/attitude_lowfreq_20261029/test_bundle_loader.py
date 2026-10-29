#!/usr/bin/env python3
"""
test_bundle_loader.py -- check that the flight-log v1 bundle reader (the `sf sils` output format)
gives the same numbers as the JSONL reader. A real UDP log is written out as a bundle
(imu / attitude / ctrl_ref / flight_phase CSV in a .sflog.zip, column names from
protocol/spec/flight_log.yaml), read back with attlib.load_bundle, and compared.
`sf sils` が書くバンドル形式の読み出しが JSONL 読み出しと一致することを確認する。
Usage: python3 test_bundle_loader.py [STAMP]
"""
import io
import os
import sys
import tempfile
import zipfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attlib as A  # noqa: E402


def write_bundle(fl: A.Flight, path: str):
    ts = lambda t: (np.round(t * 1e6) + fl.t0_us).astype(np.int64)  # noqa: E731
    sts = ts(fl.t_imu)
    tabs = {
        "imu.csv": (["timestamp_us", "gyro_x", "gyro_y", "gyro_z"],
                    np.column_stack([sts, fl.gyro])),
        "attitude.csv": (["timestamp_us", "quat_w", "quat_x", "quat_y", "quat_z"],
                         np.column_stack([sts, fl.quat])),
        "ctrl_ref.csv": (["timestamp_us", "flight_mode", "angle_ref_roll", "angle_ref_pitch", "total_thrust"],
                         np.column_stack([ts(fl.t_ctrl), fl.mode, fl.angle_ref, fl.thrust])),
        "flight_phase.csv": (["timestamp_us", "flight_state"],
                             np.column_stack([ts(fl.t_state), fl.state])),
    }
    with zipfile.ZipFile(path, "w") as zf:
        for name, (hdr, arr) in tabs.items():
            buf = io.StringIO()
            buf.write(",".join(hdr) + "\n")
            for row in arr:
                buf.write(",".join(repr(float(v)) for v in row) + "\n")
            zf.writestr(name, buf.getvalue())


def main():
    stamp = sys.argv[1] if len(sys.argv) > 1 else "20260717T211648"
    a = A.load_jsonl(A.jsonl_path(stamp))
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "t.sflog.zip")
        write_bundle(a, p)
        b = A.load_bundle(p)
    ra, pa = A.est_tilt_on_ctrl(a)
    rb, pb = A.est_tilt_on_ctrl(b)
    sa = A.airborne_segments(a)
    sb = A.airborne_segments(b)
    print("tilt max |diff| roll/pitch [rad]:", float(np.abs(ra - rb).max()), float(np.abs(pa - pb).max()))
    print("angle_ref max |diff|:", float(np.abs(a.angle_ref - b.angle_ref).max()))
    print("airborne segments jsonl:", sa, " bundle:", sb)
    ok = np.abs(ra - rb).max() < 1e-9 and np.abs(pa - pb).max() < 1e-9 and sa == sb
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
