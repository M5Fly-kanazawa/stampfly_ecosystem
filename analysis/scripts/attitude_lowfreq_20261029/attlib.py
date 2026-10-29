"""
attlib.py -- common loader / alignment helpers for the low-frequency attitude study.
attlib.py -- 低周波姿勢追従スタディの共通ローダ・時刻合わせ関数。

Supported inputs / 対応入力:
  * legacy UDP capture  *.jsonl   (tools/log_analyzer/udp_capture.py save_jsonl)
  * flight-log v1 bundle *.sflog.zip or an extracted directory (written by `sf sils`)
    -- read with csv + numpy only (lib/sflog needs pandas, which is not installed here)
    -- 標準 csv + numpy だけで読む（lib/sflog は pandas が必要だがここには無い）

Conventions (verified in the firmware, see README section 5) / 規約（ファームで確認済み、README 5章）:
  * quaternion order = [w, x, y, z]   (data_stream_wire.hpp:167)
  * Euler = ZYX, roll = atan2(2(wx+yz), 1-2(x^2+y^2)), pitch = asin(2(wy-zx))
    (sf_math Quat::to_euler, the same formula the attitude PID uses)
  * ctrl_ref.angle_ref = [roll, pitch] tilt setpoint in RADIANS, trim INCLUDED
    (data_stream_wire.hpp:302, pid_controller.cpp:613-617,1055)
  * ctrl_ref is sampled once per 8 IMU samples (50 Hz) at the LAST sample of the
    batch (data_stream.cpp:368-376); its ts equals an IMU ts exactly in every log used.
"""
from __future__ import annotations

import csv
import io
import json
import math
import os
import zipfile
from dataclasses import dataclass, field

import numpy as np

import field_map

FLIGHT_STATE_FLYING = 5  # sf_state/flight_state.hpp:44
LOGDIR = "/Users/kouhei/tmp/github/stampfly_ecosystem/logs"


def jsonl_path(stamp: str) -> str:
    """Absolute path of a UDP-capture log from its timestamp. / 時刻文字列からログの絶対パスを返す。"""
    return os.path.join(LOGDIR, f"stampfly_udp_{stamp}.jsonl")


# ---------------------------------------------------------------------------
# Data container / データ容器
# ---------------------------------------------------------------------------
@dataclass
class Flight:
    name: str
    t_imu: np.ndarray              # [s] relative to first IMU sample
    gyro: np.ndarray               # (N,3) [rad/s] body rates
    quat: np.ndarray               # (N,4) [w,x,y,z]
    t_ctrl: np.ndarray             # [s] ctrl_ref time (same origin)
    mode: np.ndarray               # flight_mode enum (0 ACRO,1 STAB,2 ALT,3 POS)
    angle_ref: np.ndarray          # (M,2) [rad] roll, pitch
    thrust: np.ndarray             # [N]
    t_state: np.ndarray            # [s] flight_state sample times
    state: np.ndarray              # flight_state enum
    gains: dict = field(default_factory=dict)  # last status pid_* if available
    t0_us: float = 0.0
    source: str = ""
    raw: dict = field(default_factory=dict)    # extra raw records (new loop stream etc.)


def _unwrap_us(ts: np.ndarray) -> np.ndarray:
    """Undo 32-bit microsecond wrap. / 32bit マイクロ秒カウンタの巻き戻りを補正。"""
    ts = np.asarray(ts, dtype=np.float64)
    wraps = np.concatenate([[0], np.cumsum(np.diff(ts) < -2**31)])
    return ts + wraps * 2**32


# ---------------------------------------------------------------------------
# JSONL loader / JSONL ローダ
# ---------------------------------------------------------------------------
def read_jsonl_records(path: str, keep_ids=None) -> dict:
    """Group records by "id" (bad / truncated lines skipped). / "id" ごとに記録を分類。"""
    out: dict = {}
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            rid = rec.get("id")
            if keep_ids is None or rid in keep_ids:
                out.setdefault(rid, []).append(rec)
    return out


def load_jsonl(path: str) -> Flight:
    ids = {"imu", "ctrl_ref", "status"} | set(field_map.STREAM_SOURCES["jsonl_ids"])
    recs = read_jsonl_records(path, ids)
    imu, cr, st = recs.get("imu", []), recs.get("ctrl_ref", []), recs.get("status", [])
    if not imu or not cr:
        raise ValueError(f"{path}: no imu / ctrl_ref records")
    ts_imu = _unwrap_us([r["ts"] for r in imu])
    t0 = ts_imu[0]
    ts_cr = _unwrap_us([r["ts"] for r in cr])
    gains = {}
    if st:
        last = st[-1]
        for k in ("pid_roll", "pid_pitch", "pid_yaw"):
            if k in last:
                gains[k] = list(last[k])
    raw = {k: v for k, v in recs.items() if k in field_map.STREAM_SOURCES["jsonl_ids"]}
    return Flight(
        name=os.path.basename(path).replace("stampfly_udp_", "").replace(".jsonl", ""),
        t_imu=(ts_imu - t0) * 1e-6,
        gyro=np.array([r["gyro"] for r in imu], dtype=float),
        quat=np.array([r["quat"] for r in imu], dtype=float),
        t_ctrl=(ts_cr - t0) * 1e-6,
        mode=np.array([r["mode"] for r in cr], dtype=int),
        angle_ref=np.array([r["angle_ref"] for r in cr], dtype=float),
        thrust=np.array([r["total_thrust"] for r in cr], dtype=float),
        t_state=(_unwrap_us([r["ts"] for r in st]) - t0) * 1e-6 if st else np.zeros(0),
        state=np.array([r["flight_state"] for r in st], dtype=int),
        gains=gains, t0_us=t0, source=path, raw=raw)


# ---------------------------------------------------------------------------
# Bundle loader (no pandas) / バンドルローダ（pandas なし）
# ---------------------------------------------------------------------------
def _csv_to_cols(text: str) -> dict:
    rd = csv.reader(io.StringIO(text))
    header = next(rd)
    rows = list(rd)
    cols = {}
    for i, h in enumerate(header):
        vals = []
        for r in rows:
            try:
                vals.append(float(r[i]) if r[i] != "" else np.nan)
            except (ValueError, IndexError):
                vals.append(np.nan)
        cols[h] = np.array(vals)
    return cols


def read_bundle_streams(path: str) -> dict:
    """Return {stream_file_stem: {column: ndarray}} for every CSV in a bundle. / バンドル内の全 CSV を列辞書に。"""
    streams = {}
    if os.path.isdir(path):
        for fn in os.listdir(path):
            if fn.endswith(".csv"):
                with open(os.path.join(path, fn), newline="") as fh:
                    streams[fn[:-4]] = _csv_to_cols(fh.read())
    else:
        with zipfile.ZipFile(path) as zf:
            for fn in zf.namelist():
                if fn.endswith(".csv"):
                    streams[os.path.basename(fn)[:-4]] = _csv_to_cols(zf.read(fn).decode("utf-8"))
    return streams


def load_bundle(path: str) -> Flight:
    s = read_bundle_streams(path)
    for need in ("imu", "attitude", "ctrl_ref"):
        if need not in s:
            raise ValueError(f"{path}: bundle has no '{need}' stream")
    imu, att, cr = s["imu"], s["attitude"], s["ctrl_ref"]
    t0 = float(imu["timestamp_us"][0])
    t_att = (att["timestamp_us"] - t0) * 1e-6
    t_imu = (imu["timestamp_us"] - t0) * 1e-6
    quat_att = np.stack([att["quat_w"], att["quat_x"], att["quat_y"], att["quat_z"]], axis=1)
    # attitude.csv may have its own timestamps: resample onto the IMU grid
    # attitude.csv の時刻が IMU と違う場合は IMU 格子へ再標本化
    if len(t_att) == len(t_imu) and np.allclose(t_att, t_imu):
        quat = quat_att
    else:
        quat = np.stack([np.interp(t_imu, t_att, quat_att[:, k]) for k in range(4)], axis=1)
        quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    fp = s.get("flight_phase")
    return Flight(
        name=os.path.basename(path.rstrip("/")).replace(".sflog.zip", ""),
        t_imu=t_imu,
        gyro=np.stack([imu["gyro_x"], imu["gyro_y"], imu["gyro_z"]], axis=1),
        quat=quat,
        t_ctrl=(cr["timestamp_us"] - t0) * 1e-6,
        mode=cr["flight_mode"].astype(int),
        angle_ref=np.stack([cr["angle_ref_roll"], cr["angle_ref_pitch"]], axis=1),
        thrust=cr["total_thrust"],
        t_state=(fp["timestamp_us"] - t0) * 1e-6 if fp else np.zeros(0),
        state=fp["flight_state"].astype(int) if fp else np.zeros(0, int),
        t0_us=t0, source=path, raw={"streams": s})


def load_flight(path: str) -> Flight:
    """Dispatch on file type. / 拡張子で読み分け。"""
    if path.endswith(".jsonl"):
        return load_jsonl(path)
    return load_bundle(path)


# ---------------------------------------------------------------------------
# Attitude math / 姿勢計算
# ---------------------------------------------------------------------------
def euler_from_quat(q: np.ndarray):
    """(roll, pitch, yaw) [rad] from [w,x,y,z] rows (ZYX, same as firmware). / ファームと同じ ZYX オイラー角。"""
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def integrate_gyro_quat(t: np.ndarray, gyro: np.ndarray, q0: np.ndarray) -> np.ndarray:
    """
    Integrate body rates into a quaternion history (exact rotation-vector step).
    The per-segment mean rate is removed first (bias + any DC), so the result keeps
    only fluctuations; slow drift is further removed by the detrend in the FRF stage.
    ボディ角速度を回転ベクトル刻みでクォータニオンへ積分する。区間平均レート（バイアス
    等の直流分）を先に除去し、残るドリフトは FRF 段のデトレンドで除く。
    """
    w = gyro - gyro.mean(axis=0, keepdims=True)
    q = np.empty((len(t), 4))
    q[0] = q0 / np.linalg.norm(q0)
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        om = 0.5 * (w[k] + w[k - 1])            # trapezoid rate / 台形則
        ang = np.linalg.norm(om) * dt
        if ang < 1e-12:
            dq = np.array([1.0, 0, 0, 0])
        else:
            ax = om / np.linalg.norm(om)
            dq = np.concatenate([[math.cos(ang / 2)], ax * math.sin(ang / 2)])
        q[k] = _qmul(q[k - 1], dq)              # body-frame increment: q <- q (x) dq
        q[k] /= np.linalg.norm(q[k])
    return q


# ---------------------------------------------------------------------------
# Airborne segment selection / 飛行区間の選択
# ---------------------------------------------------------------------------
def state_at(fl: Flight, t: np.ndarray) -> np.ndarray:
    """flight_state held from the last status sample at or before t. / 直前の状態サンプルを保持。"""
    if len(fl.t_state) == 0:
        return np.full(len(t), FLIGHT_STATE_FLYING)
    idx = np.searchsorted(fl.t_state, t, side="right") - 1
    out = fl.state[np.clip(idx, 0, len(fl.state) - 1)].copy()
    out[idx < 0] = -1
    return out


def airborne_segments(fl: Flight, modes=(2,), thrust_min=0.25, margin_start=1.0,
                      margin_end=1.0, min_len=4.0, bridge=0.3):
    """
    Contiguous airborne index ranges [i0, i1) on the ctrl_ref grid.
    Airborne = flight_state==FLYING (status is only 1 Hz, so shrink both ends by a
    margin) AND total_thrust > thrust_min [N] AND flight_mode in `modes`.
    Gaps shorter than `bridge` s are bridged; segments shorter than `min_len` s dropped.
    ctrl_ref 格子上の連続飛行区間 [i0,i1)。FLYING かつ推力>しきい値かつモードが指定内。
    状態は 1Hz なので両端を margin だけ縮める。短い隙間は連結、短い区間は破棄。
    """
    t = fl.t_ctrl
    flying = state_at(fl, t) == FLIGHT_STATE_FLYING
    # shrink FLYING runs by margins / FLYING の連なりを両端で縮める
    ok = np.zeros(len(t), bool)
    edges = np.flatnonzero(np.diff(np.concatenate([[0], flying.astype(int), [0]])))
    for a, b in zip(edges[0::2], edges[1::2]):
        ok[a:b] = (t[a:b] >= t[a] + margin_start) & (t[a:b] <= t[b - 1] - margin_end)
    ok &= fl.thrust > thrust_min
    ok &= np.isin(fl.mode, modes)
    dt = float(np.median(np.diff(t)))
    gap = int(round(bridge / dt))
    edges = np.flatnonzero(np.diff(np.concatenate([[0], ok.astype(int), [0]])))
    runs = [[a, b] for a, b in zip(edges[0::2], edges[1::2])]
    merged = []
    for r in runs:
        if merged and r[0] - merged[-1][1] <= gap:
            merged[-1][1] = r[1]
        else:
            merged.append(r)
    return [(a, b) for a, b in merged if (b - a) * dt >= min_len]


# ---------------------------------------------------------------------------
# Signals on the 50 Hz ctrl grid / 50Hz 制御格子上の信号
# ---------------------------------------------------------------------------
def est_tilt_on_ctrl(fl: Flight):
    """Estimator roll, pitch [rad] at the ctrl_ref times (linear interpolation). / 推定器の傾きを ctrl_ref 時刻で内挿。"""
    r, p, _ = euler_from_quat(fl.quat)
    return np.interp(fl.t_ctrl, fl.t_imu, r), np.interp(fl.t_ctrl, fl.t_imu, p)


def gyro_tilt_on_ctrl(fl: Flight, i0: int, i1: int):
    """
    Gyro-integrated roll, pitch [rad] for ctrl-grid range [i0,i1), sampled at ctrl times.
    Initial attitude = estimator quaternion at the segment start (only sets the DC /
    drift anchor, irrelevant above ~0.1 Hz).
    ジャイロ積分の傾き。初期姿勢のみ推定器から借りる（直流・ドリフト基準のみで 0.1Hz 以上には無関係）。
    """
    ta, tb = fl.t_ctrl[i0], fl.t_ctrl[i1 - 1]
    j0 = int(np.searchsorted(fl.t_imu, ta - 1e-9))
    j1 = int(np.searchsorted(fl.t_imu, tb + 1e-9, side="right"))
    q = integrate_gyro_quat(fl.t_imu[j0:j1], fl.gyro[j0:j1], fl.quat[j0])
    r, p, _ = euler_from_quat(q)
    tt = fl.t_imu[j0:j1]
    return np.interp(fl.t_ctrl[i0:i1], tt, r), np.interp(fl.t_ctrl[i0:i1], tt, p)


# ---------------------------------------------------------------------------
# New attitude-loop stream loader / 新しい姿勢ループストリームのローダ
# ---------------------------------------------------------------------------
@dataclass
class LoopStream:
    t: np.ndarray                 # [s], flight-relative when the flight origin is known
    axes: dict                    # {"roll": {logical_name: ndarray}, "pitch": {...}}
    source: str = ""
    full: bool = False            # True = real new stream, False = fallback (setpoint/tilt only)
    missing: list = field(default_factory=list)  # logical names not found
    fs: float = 0.0


def _pick(cols: dict, candidates, axis):
    for c in candidates:
        name = c.format(axis=axis)
        if name in cols:
            return cols[name]
    return None


def _cols_from_records(recs: list) -> dict:
    keys = [k for k, v in recs[0].items() if isinstance(v, (int, float))]
    return {k: np.array([r.get(k, np.nan) for r in recs], dtype=float) for k in keys}


def _stream_to_loop(cols: dict, t0_us, source: str) -> LoopStream:
    tcol = next((c for c in field_map.TIME_COLUMNS if c in cols), None)
    if tcol is None:
        raise ValueError(f"{source}: no time column among {field_map.TIME_COLUMNS}")
    ts = _unwrap_us(cols[tcol])
    t = (ts - (ts[0] if t0_us is None else t0_us)) * 1e-6
    axes, missing = {}, []
    for ax in field_map.AXES:
        axes[ax] = {}
        for logical, cands in field_map.FIELD_MAP.items():
            arr = _pick(cols, cands, ax)
            if arr is None:
                missing.append(f"{ax}.{logical}")
            else:
                axes[ax][logical] = arr
    # Pack the per-axis 0/1 flag columns into one integer "clamp_flags" (bits: field_map.FLAG_COLUMNS)
    # 軸ごとの 0/1 旗列を整数 "clamp_flags" にまとめる（ビット: field_map.FLAG_COLUMNS）
    for ax in field_map.AXES:
        packed, found = np.zeros(len(t)), False
        for bit, pat in field_map.FLAG_COLUMNS.items():
            c = cols.get(pat.format(axis=ax))
            if c is not None:
                packed = packed + np.nan_to_num(c).astype(np.int64) * (1 << bit)
                found = True
        if found:
            axes[ax]["clamp_flags"] = packed
    # Global columns are copied onto both axes / 軸に依らない列は両軸へ複写
    for ax in field_map.AXES:
        for g in field_map.GLOBAL_COLUMNS:
            if g in cols:
                axes[ax][g] = cols[g]
    fs = 1.0 / float(np.median(np.diff(t))) if len(t) > 2 else 0.0
    return LoopStream(t=t, axes=axes, source=source, full=True, missing=missing, fs=fs)


def load_loop_stream(path: str, allow_fallback: bool = True) -> LoopStream:
    """
    Load the new per-axis loop stream (names from field_map.py). If the log has no such
    stream and allow_fallback, return setpoint (= ctrl_ref.angle_ref) and tilt
    (= estimator attitude) on the 50 Hz grid only (this also covers `sf sils` bundles
    written before the new stream exists). Raises LookupError otherwise.
    新ストリームを読む。無ければ（許可時）ctrl_ref の目標と推定姿勢の傾きだけを返す。
    """
    src = field_map.STREAM_SOURCES
    t0_us = None
    fl = None
    if not path.endswith(".csv"):
        try:
            fl = load_flight(path)
            t0_us = fl.t0_us
        except Exception:
            fl = None
    if path.endswith(".csv"):
        with open(path, newline="") as fh:
            return _stream_to_loop(_csv_to_cols(fh.read()), None, path)
    if path.endswith(".jsonl"):
        recs = read_jsonl_records(path, set(src["jsonl_ids"]))
        for rid in src["jsonl_ids"]:
            if rid in recs and recs[rid]:
                return _stream_to_loop(_cols_from_records(recs[rid]), t0_us, f"{path}#{rid}")
    else:
        streams = read_bundle_streams(path)
        for name in src["bundle_stream_names"]:
            if name in streams:
                return _stream_to_loop(streams[name], t0_us, f"{path}:{name}.csv")
    if not allow_fallback or fl is None:
        raise LookupError(f"{path}: new loop stream not found "
                          f"(looked for {src['bundle_stream_names']} / {src['jsonl_ids']})")
    r, p = est_tilt_on_ctrl(fl)
    axes = {"roll": {"setpoint": fl.angle_ref[:, 0], "tilt": r},
            "pitch": {"setpoint": fl.angle_ref[:, 1], "tilt": p}}
    missing = [f"{a}.{k}" for a in field_map.AXES for k in field_map.FIELD_MAP if k not in axes[a]]
    return LoopStream(t=fl.t_ctrl, axes=axes, source=path + " (FALLBACK: ctrl_ref + attitude)",
                      full=False, missing=missing, fs=50.0)
