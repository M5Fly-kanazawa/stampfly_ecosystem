"""
hover_core.py — steady POS_HOLD hover logs: velocity-estimate spectrum and the gains actually in effect.
定常 POS_HOLD ホバーログ: 速度推定スペクトルと、実際に効いていた速度ループゲインの復元。
"""
import numpy as np
from scipy.signal import welch, butter, sosfiltfilt
from ls_common import *

TRIM_S = 3.0          # [s] cut after take-off / before landing / 離陸直後・着陸直前を除く


def hover_data(stamp):
    S = load_log(stamp)
    tu, _ = imu_time(S)
    tcr = np.array([r["ts"] for r in S["ctrl_ref"]]) / 1e6
    mode = np.array([r["mode"] for r in S["ctrl_ref"]])
    ref = np.array([r["angle_ref"] for r in S["ctrl_ref"]])
    ttof = np.array([r["ts"] for r in S["tof_b"]]) / 1e6
    dtof = np.array([r["distance"] for r in S["tof_b"]])
    q = np.array([r["quat"] for r in S["imu"]])
    vel = np.array([r["vel"] for r in S["posvel"]])
    pos = np.array([r["pos"] for r in S["posvel"]])
    _, _, yaw = quat_to_euler(q)
    # window: POS_HOLD and airborne / POS_HOLD かつ飛行中
    ok = (mode == 3) & (np.interp(tcr, ttof, dtof) > 0.25)
    idx = np.where(ok)[0]
    t_a, t_b = tcr[idx[0]] + TRIM_S, tcr[idx[-1]] - TRIM_S
    m = (tu >= t_a) & (tu <= t_b)
    cy, sy = np.cos(yaw[m]), np.sin(yaw[m])
    v_f = cy * vel[m, 0] + sy * vel[m, 1]
    v_r = -sy * vel[m, 0] + cy * vel[m, 1]
    mc = (tcr >= t_a) & (tcr <= t_b)
    return dict(stamp=stamp, t=tu[m], v_f=v_f, v_r=v_r, pos=pos[m], tc=tcr[mc], ref=ref[mc], dur=t_b - t_a,
                yaw_c=np.interp(tcr[mc], tu, yaw), vel_c=np.stack([np.interp(tcr[mc], tu, vel[:, i]) for i in range(2)], 1))


def psd(x, fs=400.0, nperseg=4096):
    f, p = welch(x - x.mean(), fs=fs, nperseg=nperseg, noverlap=nperseg // 2, window="hann", detrend="linear")
    return f, p


def implied_vel_kp(h, band=(0.7, 4.0)):
    """Back out Kp_v from data: angle_ref(pitch) = +(Kp/g) v_fwd, angle_ref(roll) = -(Kp/g) v_right
    at frequencies where the setpoint (position loop output) is quiet. Least squares, band-passed.
    データから速度ループ Kp を逆算（pitch_ref=+(Kp/g)v_fwd、roll_ref=-(Kp/g)v_right）。"""
    fs = 50.0
    sos = butter(2, [band[0] / (fs / 2), band[1] / (fs / 2)], btype="band", output="sos")
    yaw = h["yaw_c"]; cy, sy = np.cos(yaw), np.sin(yaw)
    # 400->50 Hz: use ESKF velocity sampled at ctrl_ref instants (already anti-aliased by 50 Hz sampling of a 400 Hz hold; acceptable in 0.7-4 Hz)
    vf = cy * h["vel_c"][:, 0] + sy * h["vel_c"][:, 1]
    vr = -sy * h["vel_c"][:, 0] + cy * h["vel_c"][:, 1]
    rp = sosfiltfilt(sos, h["ref"][:, 1]); rr = sosfiltfilt(sos, h["ref"][:, 0])
    vfb = sosfiltfilt(sos, vf); vrb = sosfiltfilt(sos, vr)
    kp_p = G * np.dot(vfb, rp) / np.dot(vfb, vfb)
    kp_r = -G * np.dot(vrb, rr) / np.dot(vrb, vrb)
    cp = np.corrcoef(vfb, rp)[0, 1]; cr = np.corrcoef(vrb, rr)[0, 1]
    return kp_p, kp_r, cp, cr
