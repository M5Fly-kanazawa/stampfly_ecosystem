"""
ls_common.py — shared helpers for the POS_HOLD loop-shaping study (2026-10-29).
POS_HOLD ループ整形スタディ用の共通ヘルパ。

Contents / 内容:
  * flight-log loader (JSON lines) / 飛行ログ読込
  * firmware PID (continuous TF and discrete implementation) / ファーム PID の連続 TF・離散実装
  * plant models / プラントモデル
"""
import json
import math
import numpy as np

LOG_DIR = "/Users/kouhei/tmp/github/stampfly_ecosystem/logs/stampfly_udp_"
G = 9.80665                 # [m/s^2] sf::math::kGravity
TILT_LIMIT = 0.1745         # [rad] max_pos_tilt_  (pid_controller.hpp:255)
VEL_SP_LIMIT = 1.0          # [m/s] max_pos_vel_   (pid_controller.hpp:351)
FS_CTRL = 400.0             # [Hz] control rate (IMU_DT = 2.5 ms, control_task.cpp:393)
DT_CTRL = 1.0 / FS_CTRL

SWEEP_LOGS = ["20260622T174939", "20260622T180635", "20260622T180708",
              "20260622T180739", "20260622T180847"]
HOVER_LOGS = ["20260622T161055", "20260622T165808", "20260622T173150",
              "20260717T224906", "20260717T231940", "20260718T022929"]


def load_log(stamp):
    """Read one jsonl log into {id: [records]} / jsonl を {id: [レコード]} に読む"""
    S = {}
    for line in open(LOG_DIR + stamp + ".jsonl"):
        line = line.strip()
        if not line:
            continue
        try:
            d = json.loads(line)
        except Exception:
            continue
        S.setdefault(d.get("id"), []).append(d)
    return S


def quat_to_euler(q):
    """q = [w,x,y,z] -> roll, pitch, yaw arrays (ZYX) / クォータニオン→オイラー角"""
    w, x, y, z = q.T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rot_body_to_ned(q):
    """Rotation matrices R_nb for each quaternion row (N,3,3) / 機体→NED 回転行列"""
    w, x, y, z = q.T
    R = np.empty((len(w), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - w * z); R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y); R[:, 2, 1] = 2 * (y * z + w * x); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


# ---------------------------------------------------------------------------
# Controller transfer functions (continuous) / コントローラ伝達関数（連続）
# firmware PID (pid.hpp:14): C(s) = Kp (1 + 1/(Ti s)) with td = 0
# ---------------------------------------------------------------------------
def C_pi(kp, ti, w):
    s = 1j * w
    return kp * (1 + 1 / (ti * s))


def C_lag(w, f_zero, f_pole):
    """Lag section (1 + s/wz)/(1 + s/wp), wz > wp gives LF boost, unity at HF
    ラグ要素 (1+s/wz)/(1+s/wp)。wp<wz で低域ゲイン持ち上げ（高域は 1）の逆: ここでは
    f_zero<f_pole だと低域 1・高域 f_pole/f_zero 倍になるので、LF boost には
    f_pole < f_zero を使う（低域 f_zero/f_pole 倍→高域 1）。"""
    s = 1j * w
    return (1 + s / (2 * np.pi * f_zero)) / (1 + s / (2 * np.pi * f_pole))


def lpf1(w, fc):
    return 1 / (1 + 1j * w / (2 * np.pi * fc))


def pade_delay(w, L):
    return np.exp(-1j * w * L)


# ---------------------------------------------------------------------------
# Log -> uniform 50 Hz channels / ログ→50Hz 一様チャネル
# ---------------------------------------------------------------------------
def lowpass_zero_phase(x, fs, fc, order=4):
    from scipy.signal import butter, sosfiltfilt
    sos = butter(order, fc / (fs / 2), output="sos")
    return sosfiltfilt(sos, x, axis=0)


def imu_time(S):
    """Uniform IMU time axis (timestamps are batched/jittery; samples are 400 Hz)
    IMU の一様時間軸（ts はバッチで揺れるが、サンプルは 400 Hz）"""
    ts = np.array([r["ts"] for r in S["imu"]]) / 1e6
    idx = np.arange(len(ts))
    p = np.polyfit(idx, ts, 1)
    return np.polyval(p, idx), ts[0]


def channels_50hz(stamp, fc_lp=15.0):
    """Return dict of 50 Hz channels aligned to ctrl_ref time stamps.
    ctrl_ref のタイムスタンプに揃えた 50 Hz チャネルを返す。
    Keys: t, mode, tof, ref(roll,pitch), eul(roll,pitch,yaw) [ESKF], eul_g (gyro-integrated),
    a_ned_eskf, a_ned_gyro (accelerometer-derived, NED), vel_ned (ESKF)."""
    S = load_log(stamp)
    tu, t_first = imu_time(S)
    q = np.array([r["quat"] for r in S["imu"]])
    acc = np.array([r["accel"] for r in S["imu"]])
    gyr = np.array([r["gyro"] for r in S["imu"]])
    vel = np.array([r["vel"] for r in S["posvel"]])
    tcr = np.array([r["ts"] for r in S["ctrl_ref"]]) / 1e6
    ref = np.array([r["angle_ref"] for r in S["ctrl_ref"]])
    mode = np.array([r["mode"] for r in S["ctrl_ref"]])
    ttof = np.array([r["ts"] for r in S["tof_b"]]) / 1e6
    dtof = np.array([r["distance"] for r in S["tof_b"]])

    fs = 400.0
    roll, pitch, yaw = quat_to_euler(q)
    # ESKF-attitude accelerometer -> NED kinematic acceleration: a = R f + g_vec
    R = rot_body_to_ned(q)
    a_eskf = np.einsum("nij,nj->ni", R, acc) + np.array([0, 0, G])

    # gyro-integrated attitude (seeded from ESKF at t0) — independent of accel-attitude correction
    qg = np.empty_like(q); qg[0] = q[0]
    dt = 1 / fs
    for k in range(1, len(q)):
        w = gyr[k]; ang = np.linalg.norm(w) * dt
        if ang > 1e-12:
            ax = w / np.linalg.norm(w); dq = np.concatenate([[math.cos(ang / 2)], ax * math.sin(ang / 2)])
        else:
            dq = np.array([1.0, 0, 0, 0])
        a_, b_ = qg[k - 1], dq
        qn = np.array([a_[0]*b_[0]-a_[1]*b_[1]-a_[2]*b_[2]-a_[3]*b_[3],
                       a_[0]*b_[1]+a_[1]*b_[0]+a_[2]*b_[3]-a_[3]*b_[2],
                       a_[0]*b_[2]-a_[1]*b_[3]+a_[2]*b_[0]+a_[3]*b_[1],
                       a_[0]*b_[3]+a_[1]*b_[2]-a_[2]*b_[1]+a_[3]*b_[0]])
        qg[k] = qn / np.linalg.norm(qn)
    rg, pg, yg = quat_to_euler(qg)
    Rg = rot_body_to_ned(qg)
    a_gyro = np.einsum("nij,nj->ni", Rg, acc) + np.array([0, 0, G])

    def to50(x):
        xl = lowpass_zero_phase(x, fs, fc_lp)
        return np.stack([np.interp(tcr, tu + (t_first - tu[0]) * 0, xl[:, i]) for i in range(xl.shape[1])], 1)

    # tu already is absolute device time (same clock as ctrl_ref ts)
    out = dict(
        t=tcr - tcr[0], mode=mode, ref=ref,
        eul=to50(np.stack([roll, pitch, np.unwrap(yaw)], 1)),
        eul_g=to50(np.stack([rg, pg, np.unwrap(yg)], 1)),
        a_eskf=to50(a_eskf), a_gyro=to50(a_gyro), vel=to50(vel),
        tof=np.interp(tcr, ttof, dtof),
    )
    return out
