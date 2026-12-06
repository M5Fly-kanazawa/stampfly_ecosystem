"""
rate_sysid.py — rate-loop identification + PID auto-tuning (sf sysid backend)
rate_sysid.py — レートループ同定＋PID 自動チューニング（sf sysid バックエンド）

Pipeline / 手順:
 1. Load the Data Stream CSV (400 Hz): r = rate_ref_<axis> (the excitation rides
    on it), y = gyro_<axis>.
 2. RECOVER the rate-loop output u (torque [Nm]). The PRIMARY path reads the
    400 Hz motor-duty entry (kPktDuty400) directly and inverts firmware/vehicle's
    real mixer (B^-1 allocation + nonlinear motor curve, sf_actuator/
    actuator.cpp) -- exact, and correct even if the firmware gains are unknown
    or were changed mid-flight (shared implementation with `sf sysid fit
    --mixer vehicle`, see sysid.plant_fit). Only when a log has no genuine
    400 Hz duty (older firmware/capture) does this fall back to REPLAYING the
    firmware's exact discrete PID (D-on-M, Tustin, conditional anti-windup —
    a line-for-line port of pid.hpp) on (r, y) with the gains that flew --
    this legacy path requires knowing those gains and assumes the firmware PID
    math exactly, so prefer the duty path whenever it's available.
 3. ETFE: G_hat(jω) = S_ur*(ω)... actually S_uy/S_uu via Welch cross-spectra over
    the excited band.
 4. Parametric fit of G(s) = b·e^{-Ls} / (s(Ts+1)) — b = 1/J effective inverse
    inertia, T = motor/prop lag, L = loop dead time — by Nelder-Mead on a
    log-magnitude + wrapped-phase cost.
 5. TUNE: given (b, T, L) and specs (gain-crossover ωc, phase margin PM), solve
    the firmware's exact PID form C(s) = Kp(1 + 1/(Ti s) + Td s/(η Td s + 1)),
    η = 0.125: Ti is placed below crossover (Ti = ti_factor/ωc), Td solves the
    phase condition by bisection, Kp the magnitude condition. Margins of the
    resulting loop are verified numerically and reported.

 1. Data Stream CSV（400Hz）を読む: r = rate_ref_<axis>（励振が乗っている）、
    y = gyro_<axis>。
 2. レートループ出力 u（トルク [Nm]）を「復元」する。**基本の経路**は400Hzの
    モータduty エントリ（kPktDuty400）を直接読み、firmware/vehicle の実際の
    ミキサー（B^-1配分＋非線形モータ曲線、sf_actuator/actuator.cpp）を逆算する
    ——厳密で、ファームのゲインが未知でも・飛行中に変更されていても正しい
    （`sf sysid fit --mixer vehicle` と実装を共有、sysid.plant_fit 参照）。
    本物の400Hz duty が無い（旧ファーム/旧キャプチャの）ログのときだけ、
    ファームの離散 PID（D-on-M・Tustin・条件付き AW — pid.hpp の逐語移植）を
    飛行時ゲインで (r,y) に再生する経路にフォールバックする——こちらはゲイン
    の情報を持っている必要があり、ファーム PID の数式をそのまま仮定するため、
    duty 経路が使えるときは常にそちらを優先する。
 3. ETFE: Welch クロススペクトルで G_hat = S_uy/S_uu（励振帯域のみ）。
 4. G(s) = b·e^{-Ls}/(s(Ts+1)) のパラメトリックフィット（b=有効慣性逆数、
    T=モータ/プロペラ遅れ、L=むだ時間）。対数振幅＋折返し位相コストの Nelder-Mead。
 5. チューニング: (b,T,L) と仕様（ゲイン交差 ωc・位相余裕 PM）から、ファームの
    PID 形 C(s)=Kp(1+1/(Ti s)+Td s/(η Td s+1)), η=0.125 を解く: Ti は交差より
    下に配置（ti_factor/ωc）、Td は位相条件の二分法、Kp は振幅条件。得られた
    ループの余裕は数値検証して報告する。

Mechanical-spec default plant / 機械仕様ベースの既定プラント:
    b = 1/J  (J: Ixx 11.5e-6 / Iyy 15.3e-6 / Izz 22.6e-6 kg m²,
              docs/architecture/stampfly-parameters.md)
    T = 0.02 s (motor+prop thrust lag — real-hardware structural default; as of
                2026-07-26 the SILS plant's own lag comes from its motor ODE's
                electromechanical time constant, not a hand-set T, see plant.hpp)
    L = 0.005 s (1.5 control periods @400 Hz + BMI270 OSR4 group delay)
"""

import json
import math
import re
import sys as _sys
from pathlib import Path as _Path

import numpy as np

# Import the duty->torque physics from sysid.plant_fit (--mixer vehicle) so
# this module and `sf sysid fit` share ONE implementation of firmware/
# vehicle's actual mixer inversion instead of two copies that can silently
# drift apart (exactly the bug this whole effort started from -- see
# _duty_differential_vehicle()'s docstring in plant_fit.py).
# duty->トルクの物理計算は sysid.plant_fit（--mixer vehicle）から import し、
# このモジュールと `sf sysid fit` が firmware/vehicle 実ミキサー逆算の実装を
# 1つだけ共有する（2つのコピーが黙って食い違う——今回の一連の作業の発端と
# 同じバグ——のを防ぐ。plant_fit.py の _duty_differential_vehicle() の
# docstring参照）。
_TOOLS_DIR = str(_Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in _sys.path:
    _sys.path.insert(0, _TOOLS_DIR)
from sysid.plant_fit import (  # noqa: E402
    _duty_differential_vehicle, _classify_duty_source,
    _V_BATT_NOMINAL, _V_BATT_MIN,
    _ARM_D, _MOTOR_AM, _MOTOR_BM, _MOTOR_CM, _MOTOR_CT,
)

ETA = 0.125                  # firmware incomplete-derivative coefficient / 不完全微分係数
FS = 400.0                   # Data Stream rate [Hz]
DT = 1.0 / FS

# Mechanical-spec defaults / 機械仕様の既定値
SPEC_INERTIA = {"roll": 11.5e-6, "pitch": 15.3e-6, "yaw": 22.6e-6}   # [kg m^2]
SPEC_MOTOR_T = 0.02          # [s] motor/prop lag (real-hardware structural default; see module docstring)
SPEC_DELAY_L = 0.005         # [s] loop dead time (1.5 ctrl periods + IMU filter)

# Flight-proven firmware gains (params.cpp defaults) used for the u replay.
# Synced with firmware/vehicle/components/sf_core/params.cpp table[] (checked
# 2026-09-06; roll/pitch/yaw kp/ti/td at that file's lines 712-720, roll/pitch
# limit = max_roll_pitch_torque_ in pid_controller.hpp, yaw limit =
# rate.yaw.max_torque). Previous values here (kp 1.365e-3/1.995e-3/5.31e-3,
# yaw ti 1.6, yaw limit 2.2e-3) were stale relative to the current firmware.
# u 再構成に使う飛行時ゲイン（params.cpp 既定 = 実績値）。
# firmware/vehicle/components/sf_core/params.cpp の table[]（2026-09-06 確認、
# 712〜720行目）と同期。roll/pitch の limit は pid_controller.hpp の
# max_roll_pitch_torque_、yaw の limit は rate.yaw.max_torque。旧値
# （kp 1.365e-3/1.995e-3/5.31e-3、yaw ti 1.6、yaw limit 2.2e-3）は
# 現行ファームより古い値だった。
DEFAULT_GAINS = {
    "roll":  {"kp": 1.0e-3,      "ti": 0.7, "td": 0.002, "limit": 5.2e-3},
    "pitch": {"kp": 1.426432e-3, "ti": 0.7, "td": 0.025, "limit": 5.2e-3},
    "yaw":   {"kp": 8.029796e-4, "ti": 0.8, "td": 0.0,   "limit": 1.226e-3},   # td 0.01 until 2026-11-22; logs flown before that need --td 0.01 / 2026-11-22 まで 0.01。それ以前の記録は --td 0.01 が必要
}


# =============================================================================
# 1-2. Firmware PID replay (line-for-line port of pid.hpp compute())
#      ファーム PID の再生（pid.hpp compute() の逐語移植）
# =============================================================================

def replay_pid(r, y, kp, ti, td, limit, dt=DT):
    """Reconstruct u[k] from (r[k], y[k]) with the firmware's exact discrete PID.
    ファームの離散 PID で (r,y) から u を厳密再構成する。"""
    n = len(r)
    u = np.zeros(n)
    integral = 0.0
    deriv_filter = 0.0
    prev_error = 0.0
    prev_meas = 0.0
    first_run = True
    for k in range(n):
        error = r[k] - y[k]
        p_term = kp * error
        d_term = 0.0
        if td > 0.0:
            if first_run:
                prev_meas = y[k]
            else:
                alpha = 2.0 * ETA * td / dt
                a = (alpha - 1.0) / (alpha + 1.0)
                b = 2.0 * td / ((alpha + 1.0) * dt)
                deriv_filter = a * deriv_filter - b * (y[k] - prev_meas)
                d_term = kp * deriv_filter
        prev_meas = y[k]
        first_run = False
        if ti >= 0.01:
            i_next = integral + (kp / ti) * (error + prev_error) * (dt * 0.5)
            out_test = p_term + i_next + d_term
            push_high = (out_test > limit) and (error > 0)
            push_low = (out_test < -limit) and (error < 0)
            if not (push_high or push_low):
                integral = i_next
            integral = max(-limit, min(limit, integral))
        prev_error = error
        u[k] = max(-limit, min(limit, p_term + integral + d_term))
    return u


# =============================================================================
# 3. ETFE via Welch cross-spectra / Welch クロススペクトルの ETFE
# =============================================================================

def etfe(u, y, fs=FS, f_lo=0.8, f_hi=30.0, nperseg=1024):
    """Empirical transfer function S_uy/S_uu over [f_lo, f_hi].
    励振帯域の経験伝達関数。Returns (omega [rad/s], G complex, coherence)."""
    n = len(u)
    nperseg = min(nperseg, n)
    step = nperseg // 2
    win = np.hanning(nperseg)
    suu = syu = syy = None
    count = 0
    for start in range(0, n - nperseg + 1, step):
        uw = (u[start:start + nperseg] - np.mean(u[start:start + nperseg])) * win
        yw = (y[start:start + nperseg] - np.mean(y[start:start + nperseg])) * win
        fu = np.fft.rfft(uw)
        fy = np.fft.rfft(yw)
        if suu is None:
            suu = np.abs(fu) ** 2
            syu = fy * np.conj(fu)
            syy = np.abs(fy) ** 2
        else:
            suu += np.abs(fu) ** 2
            syu += fy * np.conj(fu)
            syy += np.abs(fy) ** 2
        count += 1
    if count == 0:
        raise ValueError("log too short for ETFE")
    freqs = np.fft.rfftfreq(nperseg, 1.0 / fs)
    # NaN/inf in u or y poisons every Welch sum; `suu > 0` alone would silently
    # drop every bin (NaN > 0 is False) and the fit would return its start values.
    # Count them for the error message and require finite bins.
    # u/y に NaN/inf があると Welch の和が全て汚染される。`suu > 0` だけだと全ビンが
    # 黙って落ち（NaN > 0 は False）、フィットが初期値を返してしまう。エラー文用に
    # 数え、有限なビンだけを残す。
    bad_u = int(np.sum(~np.isfinite(u)))
    bad_y = int(np.sum(~np.isfinite(y)))
    ok_bin = np.isfinite(suu) & np.isfinite(syy) & np.isfinite(syu) & (suu > 0)
    mask = (freqs >= f_lo) & (freqs <= f_hi) & ok_bin
    if not np.any(mask):
        raise ValueError(
            f"ETFE has no finite points in {f_lo:g}-{f_hi:g} Hz "
            f"({bad_u} non-finite u samples, {bad_y} non-finite y samples of {n}; "
            f"nperseg={nperseg}) -- refusing to return the start values")
    G = syu[mask] / suu[mask]
    coh = np.abs(syu[mask]) ** 2 / (suu[mask] * syy[mask] + 1e-30)
    return 2.0 * np.pi * freqs[mask], G, coh


# =============================================================================
# 4. Parametric fit / パラメトリックフィット
# =============================================================================

def plant_response(omega, b, T, L):
    """G(jω) = b e^{-jωL} / (jω (jωT + 1))"""
    jw = 1j * omega
    return b * np.exp(-jw * L) / (jw * (jw * T + 1.0))


def _fit_cost(params, omega, G_hat, weights):
    b, T, L = params
    if b <= 0 or T <= 0 or L < 0:
        return 1e9
    Gm = plant_response(omega, b, T, L)
    dmag = np.log(np.abs(G_hat) + 1e-12) - np.log(np.abs(Gm) + 1e-12)
    dph = np.angle(G_hat / Gm)          # wrapped phase difference / 折返し位相差
    return float(np.sum(weights * (dmag ** 2 + dph ** 2)))


def _nelder_mead(f, x0, scale, iters=400):
    """Tiny dependency-free Nelder-Mead (3 params). / 依存なしの小型 Nelder-Mead。"""
    n = len(x0)
    simplex = [np.array(x0, dtype=float)]
    for i in range(n):
        p = np.array(x0, dtype=float)
        p[i] += scale[i]
        simplex.append(p)
    vals = [f(p) for p in simplex]
    for _ in range(iters):
        order = np.argsort(vals)
        simplex = [simplex[i] for i in order]
        vals = [vals[i] for i in order]
        centroid = np.mean(simplex[:-1], axis=0)
        xr = centroid + (centroid - simplex[-1])           # reflect
        fr = f(xr)
        if fr < vals[0]:
            xe = centroid + 2.0 * (centroid - simplex[-1])  # expand
            fe = f(xe)
            simplex[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            simplex[-1], vals[-1] = xr, fr
        else:
            xc = centroid + 0.5 * (simplex[-1] - centroid)  # contract
            fc = f(xc)
            if fc < vals[-1]:
                simplex[-1], vals[-1] = xc, fc
            else:                                           # shrink
                for i in range(1, n + 1):
                    simplex[i] = simplex[0] + 0.5 * (simplex[i] - simplex[0])
                    vals[i] = f(simplex[i])
    best = int(np.argmin(vals))
    return simplex[best], vals[best]


def fit_plant(omega, G_hat, coherence, axis="roll"):
    """Fit (b, T, L), weighting by coherence. / コヒーレンス重み付きで (b,T,L) を推定。"""
    omega = np.asarray(omega, dtype=float)
    G_hat = np.asarray(G_hat)
    coherence = np.asarray(coherence, dtype=float)
    if omega.size == 0 or not (np.all(np.isfinite(omega)) and np.all(np.isfinite(G_hat))
                               and np.all(np.isfinite(coherence))):
        raise ValueError(
            "fit_plant: ETFE is empty or has non-finite points "
            f"({omega.size} points, coherence finite={bool(np.all(np.isfinite(coherence)))}) "
            "-- refusing to return the start values")
    weights = np.clip(coherence, 0.0, 1.0) ** 2
    x0 = [1.0 / SPEC_INERTIA[axis], SPEC_MOTOR_T, SPEC_DELAY_L]
    best, cost = _nelder_mead(
        lambda p: _fit_cost(p, omega, G_hat, weights),
        x0, scale=[x0[0] * 0.5, 0.02, 0.004])
    b, T, L = (float(v) for v in best)
    return {"b": b, "T": T, "L": L, "cost": cost,
            "inertia_eff": 1.0 / b, "n_points": int(len(omega)),
            "coherence_mean": float(np.mean(coherence))}


# =============================================================================
# 5. PID auto-tuning for the firmware's exact form
#    ファーム PID 形そのものの自動チューニング
# =============================================================================

def pid_freq(omega, kp, ti, td, eta=ETA):
    """C(jω) of the firmware PID. / ファーム PID の周波数応答。"""
    jw = 1j * omega
    c = 1.0 + 1.0 / (jw * ti)
    if td > 0:
        c = c + jw * td / (1.0 + jw * eta * td)
    return kp * c


def tune_pid(b, T, L, wc, pm_deg, ti_factor=10.0, eta=ETA):
    """Solve Kp, Ti, Td so |C·G(jωc)| = 1 and arg = −180° + PM.
    |C·G(jωc)|=1 と位相条件を満たす Kp, Ti, Td を解く。"""
    ti = ti_factor / wc
    g_c = plant_response(np.array([wc]), b, T, L)[0]
    phi_g = math.degrees(math.atan2(g_c.imag, g_c.real))
    phi_needed = -180.0 + pm_deg - phi_g          # required controller phase [deg]

    def c_phase(td):
        c = pid_freq(np.array([wc]), 1.0, ti, td, eta)[0]
        return math.degrees(math.atan2(c.imag, c.real))

    # C's phase is NOT monotonic in Td (the lead peak moves past wc): find the
    # peak first, then bisect on the ASCENDING segment [0, Td_peak] only.
    # C の位相は Td に単調でない（リードのピークが wc を跨ぐ）: まずピークを探し、
    # 単調上昇区間 [0, Td_peak] でのみ二分する。
    td_grid = np.logspace(-4, math.log10(4.0 / (eta * wc)), 200)
    phases = [c_phase(td_k) for td_k in td_grid]
    i_peak = int(np.argmax(phases))
    td_peak, phase_max = td_grid[i_peak], phases[i_peak]
    if phi_needed <= c_phase(0.0):
        td = 0.0                                   # integral lag alone suffices
    elif phi_needed > phase_max:
        raise ValueError(
            f"required lead {phi_needed:.1f} deg exceeds the PID maximum "
            f"{phase_max:.1f} deg at wc={wc:.1f} rad/s — lower --wc or --pm "
            f"(plant phase {phi_g:.1f} deg there)")
    else:
        lo, hi = 0.0, td_peak
        for _ in range(60):                        # bisection / 二分法
            mid = 0.5 * (lo + hi)
            if c_phase(mid) < phi_needed:
                lo = mid
            else:
                hi = mid
        td = 0.5 * (lo + hi)

    c_unit = pid_freq(np.array([wc]), 1.0, ti, td, eta)[0]
    kp = 1.0 / (abs(c_unit) * abs(g_c))

    return {"kp": float(kp), "ti": float(ti), "td": float(td),
            "achieved": loop_margins(b, T, L, kp, ti, td, eta)}


def loop_margins(b, T, L, kp, ti, td, eta=ETA):
    """Numerically verify crossover/PM/GM of C·G. / 交差・余裕の数値検証。"""
    omega = np.logspace(-1, math.log10(FS * math.pi), 4000)
    Lw = pid_freq(omega, kp, ti, td, eta) * plant_response(omega, b, T, L)
    mag = np.abs(Lw)
    ph = np.unwrap(np.angle(Lw))
    # gain crossover: |L|=1 / ゲイン交差
    idx = np.where(np.diff(np.sign(mag - 1.0)))[0]
    out = {"wc": None, "pm_deg": None, "gm_db": None, "w180": None}
    if len(idx):
        i = idx[0]
        f = (1.0 - mag[i]) / (mag[i + 1] - mag[i])
        wc = omega[i] * (omega[i + 1] / omega[i]) ** f
        phc = ph[i] + f * (ph[i + 1] - ph[i])
        out["wc"] = float(wc)
        out["pm_deg"] = float(math.degrees(phc) + 180.0)
    # phase crossover: arg = −180° / 位相交差
    target = -math.pi
    idx = np.where(np.diff(np.sign(ph - target)))[0]
    if len(idx):
        i = idx[0]
        f = (target - ph[i]) / (ph[i + 1] - ph[i])
        w180 = omega[i] * (omega[i + 1] / omega[i]) ** f
        m180 = mag[i] * (mag[i + 1] / mag[i]) ** f
        out["w180"] = float(w180)
        out["gm_db"] = float(-20.0 * math.log10(m180))
    return out


def margins_stable(m):
    """True if the margins dict from loop_margins() describes a stable loop:
    a gain crossover exists, PM > 0, and (if a phase crossover exists) GM > 0.
    This is the usual margin criterion, not a full Nyquist test.
    loop_margins() の戻り値が安定なループを表すか: ゲイン交差があり、PM > 0、
    位相交差があるなら GM > 0。通常の余裕による判定で、ナイキストの完全な判定ではない。"""
    if m.get("wc") is None or m.get("pm_deg") is None:
        return False
    if m["pm_deg"] <= 0.0:
        return False
    if m.get("gm_db") is not None and m["gm_db"] <= 0.0:
        return False
    return True


# =============================================================================
# 6. Closed-loop unit-step response (numerical time integration)
#    閉ループ単位ステップ応答（数値時間積分）
# =============================================================================

STEP_DT = 1.0 / 4000.0       # integration step [s] / 積分刻み
STEP_T_END = 3.0             # default simulation time [s] / 既定のシミュレーション時間
STEP_T_MAX = 30.0            # upper bound when the response has not settled [s] / 整定しない場合の上限


def simulate_step(b, T, L, kp, ti, td, eta=ETA, dt=STEP_DT, t_end=STEP_T_END):
    """Unit-step response y(t) of T(s) = CG/(1+CG), C = Kp(1 + 1/(Ti s) + Td s/(eta Td s + 1)),
    G = b e^{-Ls}/(s(Ts+1)), by fixed-step RK4 time integration.
    States: integral of e, derivative-filter state z (D = (e - z)/eta, z' = (e - z)/(eta Td)),
    motor lag a (T a' = b u(t-L) - a), rate y (y' = a). The dead time L is a delay on
    the history of u, read with linear interpolation (L = 0 uses u directly).
    The step is shortened if needed so that RK4 stays stable for small eta*Td or T.
    Returns (t, y) as numpy arrays.
    C = Kp(1 + 1/(Ti s) + Td s/(eta Td s + 1)) と G = b e^{-Ls}/(s(Ts+1)) の閉ループ
    T(s) = CG/(1+CG) の単位ステップ応答 y(t) を、固定刻みの RK4 で時間積分して求める。
    状態: e の積分、不完全微分の状態 z（D = (e - z)/eta）、モータ 1 次遅れ a、角速度 y。
    むだ時間 L は u の履歴に対する遅延（線形補間で読む。L = 0 なら u を直接使う）。
    eta*Td や T が小さいときは RK4 が不安定にならないよう刻みを自動で縮める。"""
    if ti <= 0.0 or kp <= 0.0 or td < 0.0 or T <= 0.0 or b <= 0.0 or L < 0.0:
        raise ValueError("need kp>0, ti>0, td>=0, b>0, T>0, L>=0")
    h = float(dt)
    h = min(h, 0.5 * T)
    if td > 0.0:
        h = min(h, 0.5 * eta * td)
    n = int(math.ceil(t_end / h))
    inv_ti = 0.0 if math.isinf(ti) else 1.0 / ti
    tau_d = eta * td

    def u_of(x):
        e = 1.0 - x[3]
        u = kp * (e + x[0] * inv_ti)
        if td > 0.0:
            u += kp * (e - x[1]) / eta
        return u

    def deriv(x, ud):
        e = 1.0 - x[3]
        dz = (e - x[1]) / tau_d if td > 0.0 else 0.0
        return (e, dz, (b * ud - x[2]) / T, x[2])

    hist = np.zeros(n + 1)           # u at grid times t_k = k h / 格子時刻での u
    t = np.arange(n + 1) * h
    y = np.zeros(n + 1)
    x = (0.0, 0.0, 0.0, 0.0)

    def delayed(tau, k):
        """u(tau) from the history up to index k. / 履歴（添字 k まで）から u(tau)。"""
        if tau < 0.0:
            return 0.0
        j = tau / h
        i = int(j)
        if i >= k:                   # needs u beyond the last stored point: extrapolate
            if k == 0:
                return hist[0]
            return hist[k] + (hist[k] - hist[k - 1]) * (j - k)
        f = j - i
        return hist[i] * (1.0 - f) + hist[i + 1] * f

    for k in range(n):
        hist[k] = u_of(x)
        if L == 0.0:
            def f_at(xs, c):
                return deriv(xs, u_of(xs))
        else:
            def f_at(xs, c, k=k):
                return deriv(xs, delayed(t[k] + c * h - L, k))
        k1 = f_at(x, 0.0)
        x2 = tuple(xi + 0.5 * h * ki for xi, ki in zip(x, k1))
        k2 = f_at(x2, 0.5)
        x3 = tuple(xi + 0.5 * h * ki for xi, ki in zip(x, k2))
        k3 = f_at(x3, 0.5)
        x4 = tuple(xi + h * ki for xi, ki in zip(x, k3))
        k4 = f_at(x4, 1.0)
        x = tuple(xi + h / 6.0 * (a1 + 2 * a2 + 2 * a3 + a4)
                  for xi, a1, a2, a3, a4 in zip(x, k1, k2, k3, k4))
        y[k + 1] = x[3]
    return t, y


def step_metrics(t, y, final=1.0, band=0.02):
    """Overshoot [%], rise time 10->90% [s], settling time (last exit from +-band
    of `final`, then stays inside) [s] from a step response. A value is None if
    it does not exist in the record (e.g. never reaches 90%, not settled).
    ステップ応答から、オーバーシュート [%]・立ち上がり時間（10%→90%）[s]・整定時間
    （±band に入って以後出ない最初の時刻）[s] を求める。記録内に無ければ None。"""
    yn = np.asarray(y) / final
    overshoot = max(0.0, (float(np.max(yn)) - 1.0) * 100.0)

    def first_cross(level):
        idx = np.where(yn >= level)[0]
        if len(idx) == 0:
            return None
        i = int(idx[0])
        if i == 0:
            return float(t[0])
        f = (level - yn[i - 1]) / (yn[i] - yn[i - 1])
        return float(t[i - 1] + f * (t[i] - t[i - 1]))

    t10, t90 = first_cross(0.1), first_cross(0.9)
    rise = None if (t10 is None or t90 is None) else t90 - t10
    outside = np.where(np.abs(yn - 1.0) > band)[0]
    if len(outside) == 0:
        settle = float(t[0])
    elif outside[-1] + 1 >= len(yn):
        settle = None
    else:
        settle = float(t[outside[-1] + 1])
    return {"overshoot_pct": overshoot, "rise_s": rise, "settle_s": settle}


def closed_loop_step(b, T, L, kp, ti, td, eta=ETA, dt=STEP_DT,
                     t_end=STEP_T_END, t_max=STEP_T_MAX):
    """simulate_step() + step_metrics(). If the response has not settled by t_end
    the simulation time is doubled, up to t_max. Returns the metrics dict plus
    't_end' (the time simulated) and 'settled'.
    simulate_step() と step_metrics() の組。t_end までに整定しなければ、t_max を上限に
    シミュレーション時間を 2 倍にして再計算する。"""
    te = float(t_end)
    while True:
        t, y = simulate_step(b, T, L, kp, ti, td, eta=eta, dt=dt, t_end=te)
        m = step_metrics(t, y)
        if m["settle_s"] is not None or te >= t_max:
            break
        te = min(2.0 * te, float(t_max))
    m["t_end"] = float(t[-1])
    m["settled"] = m["settle_s"] is not None
    return m


def plot_fit(omega, G_hat, coh, b, T, L, axis, path):
    """Bode (measured ETFE vs fitted model) + coherence, saved to `path` (PNG).
    Bode（実測 ETFE vs フィット）＋コヒーレンスを path に保存。コヒーレンスが低い帯域＝外乱支配で
    フィットが信用できない箇所が一目で分かる（γ²=0.6 は CIFER 流の採否しきい線）。"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    f = omega / (2.0 * np.pi)
    G_fit = plant_response(omega, b, T, L)
    fig, ax = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
    ax[0].semilogx(f, 20 * np.log10(np.abs(G_hat) + 1e-12), ".", color="tab:blue",
                   label="measured (ETFE)")
    ax[0].semilogx(f, 20 * np.log10(np.abs(G_fit) + 1e-12), "-", color="tab:red",
                   label=f"fit  b={b:.0f}  T={T*1e3:.1f}ms  L={L*1e3:.2f}ms")
    ax[0].set_ylabel("|G|  [dB]"); ax[0].grid(True, which="both", alpha=0.3)
    ax[0].legend(fontsize=8); ax[0].set_title(f"{axis} rate-loop plant — Bode + coherence")
    ax[1].semilogx(f, np.unwrap(np.angle(G_hat)) * 180 / np.pi, ".", color="tab:blue")
    ax[1].semilogx(f, np.unwrap(np.angle(G_fit)) * 180 / np.pi, "-", color="tab:red")
    ax[1].set_ylabel("phase  [deg]"); ax[1].grid(True, which="both", alpha=0.3)
    ax[2].semilogx(f, np.clip(coh, 0, 1), "-", color="tab:green")
    ax[2].axhline(0.6, color="gray", ls="--", lw=1, label="γ²=0.6 (CIFER gate)")
    ax[2].set_ylabel("coherence γ²"); ax[2].set_xlabel("frequency  [Hz]")
    ax[2].set_ylim(0, 1.05); ax[2].grid(True, which="both", alpha=0.3); ax[2].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def _fit_core(r, y, duty_u, duty_quality, duty_reason, axis, gains, f_lo, f_hi,
              plot_path, input_mode, nperseg=1024):
    """Shared tail of the pipeline, from "recover u" onward: input-mode
    resolution -> ETFE -> parametric (b, T, L) -> optional plot. fit_from_df()
    (both SILS-recorded and real-vehicle flight-log-bundle callers --
    both now go through the SAME StampFly flight-log v1 bundle, see the
    module docstring) builds (r, y, duty_u, duty_quality, duty_reason) its own
    way, then calls this ONE function.
    パイプラインの後半（「u を復元」以降）の共有部分: 入力モード解決 -> ETFE ->
    パラメトリックフィット (b,T,L) -> 任意のプロット。fit_from_df()（SILS 記録と
    実機フライトログ一式の両方の呼び出し元 -- 今はどちらも同じ
    StampFly フライトログ v1 一式を経由する。モジュール docstring 参照）が
    (r, y, duty_u, duty_quality, duty_reason) を組み立てた後、この1つの関数を
    呼ぶ。
    """
    if input_mode not in ('auto', 'duty', 'kp'):
        raise ValueError(f"Unknown input_mode: {input_mode!r}. Choose from: auto, duty, kp")

    g = dict(DEFAULT_GAINS[axis])
    if gains:
        g.update(gains)

    resolved_mode = input_mode
    if resolved_mode == 'auto':
        resolved_mode = 'duty' if (duty_u is not None and duty_quality == 'duty400') else 'kp'

    if resolved_mode == 'duty':
        if duty_u is None:
            raise ValueError(
                "--input duty requested but this log has no genuine motor-duty "
                f"data ({duty_reason}). Capture with firmware sending the 400Hz "
                "duty entry (kPktDuty400), or pass --input kp.")
        if duty_quality != 'duty400':
            raise ValueError(
                f"--input duty requested but this log's duty is not genuine "
                f"400Hz data ({duty_reason}). Pass --input kp instead (needs "
                "--kp/--ti/--td for the firmware gains that flew).")
        u = duty_u
    else:
        u = replay_pid(r, y, g["kp"], g["ti"], g["td"], g["limit"])

    omega, G_hat, coh = etfe(u, y, f_lo=f_lo, f_hi=f_hi, nperseg=nperseg)
    result = fit_plant(omega, G_hat, coh, axis)
    result["axis"] = axis
    result["input_mode"] = resolved_mode
    result["duty_reason"] = duty_reason
    result["nperseg"] = int(min(nperseg, len(u)))
    result["n_samples"] = int(len(u))
    if resolved_mode == 'kp':
        result["gains_used"] = g
    if plot_path:
        plot_fit(omega, G_hat, coh, result["b"], result["T"], result["L"], axis, plot_path)
        result["plot_path"] = str(plot_path)
    return result


def _valid_span(df, cols):
    """Slice `df` to the contiguous rows between the first and last row where
    every column in `cols` is present (not NaN). Returns (sliced_df,
    gap_rows) where gap_rows counts rows INSIDE that span still missing a
    value -- the caller decides whether a gap is acceptable.
    `cols` の全列が揃う（NaN でない）最初と最後の行の間の連続区間へ `df` を
    切り出す。(切り出した df, gap_rows) を返し、gap_rows は区間内部でなお値の
    無い行数 -- 穴を許すかどうかは呼び出し側が決める。
    """
    present = df[list(cols)].notna().all(axis=1).to_numpy()
    idx = np.flatnonzero(present)
    if idx.size == 0:
        raise ValueError(f"no row has all of {tuple(cols)} -- the bundle holds no "
                         "excitation data for this axis")
    first, last = int(idx[0]), int(idx[-1])
    gap_rows = int((~present[first:last + 1]).sum())
    return df.iloc[first:last + 1].reset_index(drop=True), gap_rows


# =============================================================================
# Excitation window from the bundle's text_log / バンドルの text_log から励振区間
# =============================================================================

#: Firmware lines (pid_controller.cpp startExcitation / the done path), e.g.
#: "I (65002) PID: Sysid excitation start: axis=0 chirp amp=0.44 rad/s dur=10.0 s"
#: and "I (75004) PID: Sysid excitation done"; axis 0/1/2 = roll/pitch/yaw.
#: ファーム側の行（pid_controller.cpp の startExcitation と完了側）。axis 0/1/2 = roll/pitch/yaw。
_EXC_START_RE = re.compile(
    r"Sysid excitation start:\s*axis=(\d+)\s+(\w+)\s+amp=([0-9.eE+-]+).*?dur=([0-9.eE+-]+)")
_EXC_DONE_RE = re.compile(r"Sysid excitation done")
_AXIS_INDEX = {"roll": 0, "pitch": 1, "yaw": 2}


def find_excitation_windows(text_log, axis):
    """All excitation windows of `axis` in a bundle's text_log DataFrame.
    バンドルの text_log DataFrame から `axis` の励振区間を全て返す。

    Returns a list (in log order) of dicts {start_us, end_us, dur_s,
    waveform, amp, end_source}; `end_source` is "done" (the done line) or
    "start+dur" (no done line: start + the parsed duration). A `done` line
    carries no axis, so it closes the most recent open start (the firmware
    runs one excitation at a time). Other axes' excitations are ignored.
    `text_log` None/empty gives [].
    `end_source` は "done"（完了行）または "start+dur"（完了行が無いので開始 +
    解析した継続時間）。完了行は軸を持たないため直近の未完了の開始を閉じる
    （ファームは同時に 1 つしか励振しない）。他の軸の励振は無視する。
    """
    if text_log is None or len(text_log) == 0:
        return []
    want = _AXIS_INDEX[axis]
    events = []                       # (kind, ts_us, axis_idx, waveform, amp, dur)
    for ts, text in zip(text_log["timestamp_us"], text_log["text"]):
        if not isinstance(text, str):
            continue
        m = _EXC_START_RE.search(text)
        if m:
            events.append(("start", int(ts), int(m.group(1)), m.group(2),
                           float(m.group(3)), float(m.group(4))))
        elif _EXC_DONE_RE.search(text):
            events.append(("done", int(ts), None, None, None, None))
    out = []
    open_ev = None

    def _close(ev, end_us, source):
        if ev[2] == want:
            out.append({"start_us": ev[1], "end_us": int(end_us), "dur_s": ev[5],
                        "waveform": ev[3], "amp": ev[4], "end_source": source})

    for ev in events:
        if ev[0] == "start":
            if open_ev is not None:       # previous one never reported done
                _close(open_ev, open_ev[1] + open_ev[5] * 1e6, "start+dur")
            open_ev = ev
        elif open_ev is not None:
            _close(open_ev, ev[1], "done")
            open_ev = None
    if open_ev is not None:
        _close(open_ev, open_ev[1] + open_ev[5] * 1e6, "start+dur")
    return out


#: Firmware chirp band (pid_controller.hpp: kChirpF0 / kChirpF1). The chirp is
#: logarithmic: f(t) = F0 * (F1/F0)^(t/dur).
#: ファームのチャープ帯域（pid_controller.hpp の kChirpF0 / kChirpF1）。対数チャープ。
EXC_CHIRP_F0_HZ = 1.0
EXC_CHIRP_F1_HZ = 25.0

#: A row counts as "analysed" when the summed Hann^2 weight of the Welch segments
#: covering it is at least this (two 50 %-overlapping Hann segments always give >= 0.5).
#: Welch の各区間の Hann^2 重みの和がこの値以上の行を「解析された」とみなす
#: （50 % 重なりの Hann 窓 2 枚が重なる所は常に 0.5 以上）。
COVER_MIN_WEIGHT = 0.5
_COVER_TOL = 5e-3             # slack for the discrete window / 離散窓の誤差の許容
COVER_WARN_S = 0.05           # warn when more than this much of either end is under-weighted


def auto_pads(nperseg, fs=FS):
    """Pads (before_s, after_s) that put every excitation sample where two Welch
    segments overlap: one hop (nperseg/2) before, one segment (nperseg) after.
    励振の全サンプルを Welch 区間 2 枚の重なる所に置くパッド（前 = 1 ホップ、後 = 1 区間）。"""
    return nperseg / (2.0 * fs), nperseg / fs


def resolve_nperseg_and_pads(duration_s, pad_s="auto", nperseg="auto", fs=FS):
    """Decide the Welch segment length and the pads together, once.
    Welch 区間長とパッドを一度にまとめて決める。

    pad_s "auto": pads from `auto_pads(nperseg)`; a number: that many seconds on both
    sides. nperseg "auto": 1024 if the padded window has at least 4096 rows, else 512
    (the pads of the chosen length are used); an int is taken as given.
    Returns (nperseg, pad_before_s, pad_after_s).
    pad_s "auto" は auto_pads(nperseg)、数値なら前後に同じ秒数。nperseg "auto" は
    パッド込みの窓が 4096 行以上なら 1024、未満なら 512（選んだ長さのパッドを使う）。
    """
    def pads_for(n):
        if pad_s == "auto":
            return auto_pads(n, fs)
        return float(pad_s), float(pad_s)

    if nperseg != "auto":
        n = int(nperseg)
        return (n,) + pads_for(n)
    pb, pa = pads_for(1024)
    if (duration_s + pb + pa) * fs >= 4096:
        return (1024, pb, pa)
    return (512,) + pads_for(512)


def welch_coverage(ts_us, exc_us, nperseg):
    """How well the Welch averaging of etfe() covers the excitation, on the ACTUAL rows.
    Reproduces etfe()'s segment placement (from the first row, hop nperseg//2, the
    leftover rows dropped) and sums Hann^2 per row. Pure function; no log needed.
    etfe() の Welch 平均が励振をどれだけ覆うかを、実際の行で調べる。etfe() と同じ区間配置
    （先頭行から nperseg//2 ずつ、端数は捨てる）を再現し、行ごとに Hann^2 の和を取る。

    ts_us: timestamps [us] of the rows that go into the fit; exc_us: (start_us, end_us).
    Returns a dict: covered_from_s / covered_to_s (excitation-relative times between
    which the weight is >= 0.5; None when nothing is), min_weight (over the excitation
    rows), last_row_s (excitation-relative time of the last analysed row), dur_s,
    uncovered_head_s / uncovered_tail_s (excitation lengths below weight 0.5 at each
    end), nperseg.
    """
    ts = np.asarray(ts_us, dtype=float)
    n = len(ts)
    nperseg = min(int(nperseg), n)
    step = nperseg // 2
    w2 = np.hanning(nperseg) ** 2
    weight = np.zeros(n)
    last_row = -1
    for start in range(0, n - nperseg + 1, step):
        weight[start:start + nperseg] += w2
        last_row = start + nperseg - 1
    t0, t1 = float(exc_us[0]), float(exc_us[1])
    dur = (t1 - t0) / 1e6
    inside = (ts >= t0) & (ts <= t1)
    out = {"dur_s": dur, "nperseg": int(nperseg),
           "last_row_s": (float(ts[last_row]) - t0) / 1e6 if last_row >= 0 else None,
           "covered_from_s": None, "covered_to_s": None, "min_weight": 0.0,
           "uncovered_head_s": dur, "uncovered_tail_s": dur}
    if not np.any(inside):
        return out
    out["min_weight"] = float(weight[inside].min())
    ok = inside & (weight >= COVER_MIN_WEIGHT - _COVER_TOL)
    if np.any(ok):
        idx = np.flatnonzero(ok)
        out["covered_from_s"] = (float(ts[idx[0]]) - t0) / 1e6
        out["covered_to_s"] = (float(ts[idx[-1]]) - t0) / 1e6
        out["uncovered_head_s"] = max(0.0, out["covered_from_s"])
        out["uncovered_tail_s"] = max(0.0, dur - out["covered_to_s"])
    return out


def chirp_freq_at(t_s, dur_s, f0=EXC_CHIRP_F0_HZ, f1=EXC_CHIRP_F1_HZ):
    """Instantaneous frequency [Hz] of the log chirp `t_s` seconds after its start.
    チャープ開始から t_s 秒後の瞬時周波数 [Hz]（対数チャープ）。"""
    return f0 * (f1 / f0) ** (min(max(t_s, 0.0), dur_s) / dur_s)


def resolve_window(df, axis, mode="auto", time_range=None, pad_s="auto", nperseg="auto"):
    """Choose the time window [t0_us, t1_us] (absolute `timestamp_us`) to fit.
    同定に使う時間窓 [t0_us, t1_us]（`timestamp_us` の絶対値）を決める。

    time_range=(T0, T1) [s from the first row of `df`] overrides `mode`.
    mode "auto": the LAST excitation of `axis` in df.attrs["text_log"], padded by
    `pad_s`; None (with a note in info["warning"]) when the log has none. mode "all":
    None (whole log). pad_s "auto" (default): one Welch hop before and one Welch
    segment after the excitation, so every excitation sample is covered by two
    overlapping segments (see resolve_nperseg_and_pads); a number: that many
    seconds on both sides. `nperseg` ("auto" or an int) is resolved together with
    the pads.
    Returns (window_us or None, info dict {source, note, warning, nperseg,
    pad_before_s, pad_after_s, exc_us, waveform, exc_dur_s}); nperseg is an int
    only for the text_log source (else the value passed in), and the pads / exc_*
    entries are None when no excitation was found.
    time_range は mode より優先（df の先頭行からの秒）。"auto" は df.attrs["text_log"]
    にある `axis` の最後の励振を pad_s で広げた区間。無ければ None（info["warning"]
    に理由）。"all" は None（ログ全体）。pad_s "auto"（既定）は励振の前に Welch の
    1 ホップ・後に 1 区間分を取り、励振の全サンプルが 2 枚の重なる区間に入るようにする。
    数値なら前後に同じ秒数。nperseg はパッドと一緒に決める。
    """
    t_first = float(df["timestamp_us"].iloc[0])
    base = {"nperseg": nperseg, "pad_before_s": None, "pad_after_s": None,
            "exc_us": None, "waveform": None, "exc_dur_s": None}
    if time_range is not None:
        t0, t1 = float(time_range[0]), float(time_range[1])
        if not t1 > t0:
            raise ValueError(f"--time-range needs T1 > T0 (got {t0:g} {t1:g})")
        return ((t_first + t0 * 1e6, t_first + t1 * 1e6),
                dict(base, source="time-range", note="", warning=""))
    if mode == "all":
        return None, dict(base, source="whole log", note="", warning="")
    if mode != "auto":
        raise ValueError(f"unknown window mode {mode!r} (auto or all)")
    wins = find_excitation_windows(df.attrs.get("text_log"), axis)
    if not wins:
        return None, dict(base, source="whole log", note="",
                          warning=(f"no '{axis}' excitation found in the bundle's text_log "
                                   "-- fitting the WHOLE log (unexcited segments can dominate "
                                   "the result on hardware; use --time-range)"))
    w = wins[-1]
    note = f"excitation end from {w['end_source']}"
    if len(wins) > 1:
        note += f"; {len(wins)} {axis} excitations in the log, using the last"
    dur_s = (w["end_us"] - w["start_us"]) / 1e6
    nps, pad_b, pad_a = resolve_nperseg_and_pads(dur_s, pad_s, nperseg)
    return ((w["start_us"] - pad_b * 1e6, w["end_us"] + pad_a * 1e6),
            {"source": "text_log", "note": note, "warning": "", "nperseg": nps,
             "pad_before_s": pad_b, "pad_after_s": pad_a,
             "exc_us": (w["start_us"], w["end_us"]), "waveform": w["waveform"],
             "exc_dur_s": dur_s})


def fit_from_df(df, axis, gains=None, f_lo=0.8, f_hi=30.0, plot_path=None,
                 input_mode='auto', window_us=None, nperseg=1024, exc_us=None):
    """Full pipeline on an aligned flight-log-bundle DataFrame: df -> recover
    u -> ETFE -> parametric (b, T, L). This is the entry point `sf sysid
    rate-fit` uses for a real vehicle flight-log bundle, AND the entry point
    for a SILS-recorded bundle (the old SILS `sysid-gate` used it until 2026-11-01) (both go through the
    SAME StampFly flight-log v1 bundle format now -- see
    docs/plans/flight-log-format-plan.md section 3.3).
    整列済みフライトログ一式 DataFrame での全手順: df -> u 復元 -> ETFE ->
    (b,T,L)。実機フライトログ一式に対して `sf sysid rate-fit` が使う入口で
    あり、かつ SILS 記録の一式に対して使う入口でもある（旧 SILS `sysid-gate` が 2026-11-01 まで使用）
    （どちらも今は同じ StampFly フライトログ v1 一式形式を経由する --
    flight-log-format-plan.md 3.3節参照）。

    Args:
        df: the aligned DataFrame from tools/sysid/loader.load_aligned()
            (base="imu", method="hold") -- must contain 'rate_ref_<axis>' and
            'gyro_x'/'gyro_y'/'gyro_z', and OPTIONALLY 'duty_FR'/'duty_RR'/
            'duty_RL'/'duty_FL' (genuine 400Hz duty when the bundle's `motor`
            stream is present, else the ctrl_ref stream's 50Hz-held values --
            distinguished via df.attrs["bundle_streams"], NOT by column
            presence alone) and 'voltage' (battery voltage, from the bundle's
            `status` stream, held/forward-filled onto every row). See
            tools/sysid/loader.py and
            docs/plans/flight-log-format-plan.md section 2.2/3.2 for the full
            column contract -- this is the SAME DataFrame contract
            tools/sysid/plant_fit.py's fit_plant() uses.
        input_mode: 'auto' (default) -- prefer the 400Hz motor-duty
            reconstruction (exact, no firmware-gain assumption) and fall back
            to the legacy PID-replay reconstruction only when the bundle has
            no genuine 400Hz duty (older firmware/capture). 'duty' forces the
            duty path (error if unavailable). 'kp' forces the legacy replay
            path.
        df: tools/sysid/loader.load_aligned()（base="imu", method="hold"）が
            返す整列済み DataFrame -- 'rate_ref_<axis>' と
            'gyro_x'/'gyro_y'/'gyro_z' が必須、'duty_FR'/'duty_RR'/'duty_RL'/
            'duty_FL'（一式の `motor` ストリームがあれば本物の400Hz duty、
            無ければ ctrl_ref ストリームの50Hz保持値 -- 列の有無ではなく
            df.attrs["bundle_streams"] で判別する）と 'voltage'（バッテリ
            電圧、一式の `status` ストリーム由来、全行へ前方保持）は任意。
            列の全契約は tools/sysid/loader.py と
            docs/plans/flight-log-format-plan.md 2.2/3.2節を参照 --
            tools/sysid/plant_fit.py の fit_plant() と同じ DataFrame 契約。
        input_mode: 'auto'（既定）—— 400Hzモータduty復元（厳密、ファーム
            ゲインの仮定不要）を優先し、本物の400Hz duty が無い一式（旧ファー
            ム/旧キャプチャ）のときだけ従来のPID再生経路にフォールバックする。
            'duty' は duty 経路を強制（使えなければエラー）。'kp' は従来の
            再生経路を強制。
        window_us: optional (t0_us, t1_us) in the bundle's absolute
            `timestamp_us`; only rows inside are used (see resolve_window()).
            Default None = the whole log (previous behaviour). On hardware the
            ground/takeoff/unexcited hover segments dominate the Welch average
            (closed loop + sensor noise), so fit the excitation window.
        nperseg: Welch segment length (default 1024); "auto" = 1024 when the
            used rows number at least 4096, else 512.
        exc_us: optional (start_us, end_us) of the excitation; when given, the
            result's "window" dict gets a "coverage" entry (welch_coverage() on the
            rows actually used).
        exc_us: 任意。励振の (start_us, end_us)。与えると result["window"] に、実際に使う
            行での welch_coverage() の結果 "coverage" が入る。
        window_us: 任意。バンドルの絶対 `timestamp_us` での (t0_us, t1_us)。区間内の行
            だけを使う（resolve_window() 参照）。既定 None = ログ全体（従来動作）。実機では
            地上・離陸・励振していないホバーが Welch 平均を支配するので励振区間を使う。
        nperseg: Welch の区間長（既定 1024）。"auto" は使う行が 4096 以上なら 1024、
            未満なら 512。
    """
    col_r = f"rate_ref_{axis}"
    col_y = {"roll": "gyro_x", "pitch": "gyro_y", "yaw": "gyro_z"}[axis]
    if col_r not in df.columns or col_y not in df.columns:
        raise ValueError(
            f"bundle DataFrame has no '{col_r}'/'{col_y}' column -- need a "
            "flight-log bundle with the rate_ref and imu streams "
            "(docs/plans/flight-log-format-plan.md section 2.2)")
    # The lockstep streams behind rate_ref/duty exist only while the control
    # loop actually ran (SILS: the armed window; the vehicle's Data Stream
    # publishes them every cycle), while imu.csv runs from boot -- so the
    # aligned table is NaN before/after that span. Fit the contiguous span
    # between the first and last row that has both signals; an interior gap
    # would mean lost packets, and those rows are refused rather than filled
    # (the format's no-filled-values rule, plan section 2.1).
    # rate_ref/duty の背後にあるロックステップ系ストリームは制御ループが実際に
    # 回った区間（SILS: ARM 中。実機の Data Stream は毎周期発行）にしか無く、
    # imu.csv は起動時から続くため、整列表はその区間の前後で NaN になる。両信号が
    # 揃う最初と最後の行の間の連続区間を同定に使う。区間内部の穴はパケット欠落を
    # 意味し、埋めずに拒否する（形式の「埋め値なし」規則、計画書 2.1 節）。
    bundle_streams = df.attrs.get("bundle_streams", set())
    n_rows_total = len(df)
    if "voltage" in df.columns:
        # Fill NaN battery voltage (the 1 Hz status stream starts later than the
        # 400 Hz streams, so a real log's first ~1 s is NaN) from the nearest valid
        # samples BEFORE windowing, so a window cannot lose its only valid sample.
        # バッテリ電圧の NaN（1 Hz の status ストリームは 400 Hz ストリームより遅れて
        # 始まるので、実機ログは最初の約 1 秒が NaN）を、窓で切る前に近傍の有効値で補う。
        df = df.copy()
        df["_voltage_was_nan"] = df["voltage"].isna()
        df["voltage"] = df["voltage"].ffill().bfill()
    if window_us is not None:
        ts = df["timestamp_us"].to_numpy(dtype=float)
        df = df[(ts >= window_us[0]) & (ts <= window_us[1])]
        if len(df) == 0:
            raise ValueError(f"time window {window_us[0] / 1e6:.2f}-{window_us[1] / 1e6:.2f} s "
                             "contains no rows of the log")
    df, gap_rows = _valid_span(df, (col_r, col_y))
    if gap_rows:
        raise ValueError(
            f"{gap_rows} rows inside the excitation span have no {col_r}/{col_y} "
            "(lost packets) -- refusing to fill them; trim with --time-range or recapture")

    r = df[col_r].to_numpy(dtype=float)
    y = df[col_y].to_numpy(dtype=float)
    if len(r) < 1024:
        raise ValueError(f"too few samples ({len(r)}) — capture with the "
                          "excitation running (sf log wifi + api sysid)")
    if nperseg == "auto":
        nperseg = 1024 if len(r) >= 4096 else 512
    t_us = df["timestamp_us"].to_numpy(dtype=float)
    window_info = {"t0_s": float(t_us[0] / 1e6), "t1_s": float(t_us[-1] / 1e6),
                   "n_samples": int(len(r)), "nperseg": int(nperseg),
                   "rows_in_log": n_rows_total}
    if exc_us is not None:
        window_info["coverage"] = welch_coverage(t_us, exc_us, nperseg)

    # Real per-row timestamps are available (unlike an exact-400Hz-spacing
    # assumption via `len(t) * DT`) but this function's own math
    # (etfe()/fit_plant()/loop_margins()) all key off the MODULE-level FS/DT
    # constants (Welch windowing, PID replay's dt, etc.), so we don't
    # build/return a separate high-fidelity time vector here -- there is no
    # `t` in this function's return value at all. If per-row timing ever
    # matters here, derive it the same way tools/sysid/plant_fit.py's
    # _load_axis_data() does: (df['timestamp_us'] - df['timestamp_us'].iloc[0]) / 1e6.
    # 本物の行ごとのタイムスタンプは使えるが、この関数自身の計算
    # （etfe()/fit_plant()/loop_margins()）は全てモジュールレベルの FS/DT
    # 定数に基づく（Welch窓・PID再生の dt 等）ため、ここで別途高精度の時刻配列は
    # 作らない・返さない。行ごとの時刻が必要になったら、tools/sysid/plant_fit.py の
    # _load_axis_data() と同じ要領で導出する:
    # (df['timestamp_us'] - df['timestamp_us'].iloc[0]) / 1e6。

    duty_u = duty_quality = None
    duty_reason = "no motor/ctrl_ref duty_FR/RR/RL/FL columns in bundle DataFrame"
    duty_cols = ('duty_FR', 'duty_RR', 'duty_RL', 'duty_FL')
    duty_gap_rows = int(df[list(duty_cols)].isna().any(axis=1).sum()) \
        if all(c in df.columns for c in duty_cols) else 0
    if duty_gap_rows:
        # motor.csv rows come in their own packets (Duty400), so a lost one
        # leaves a NaN row here even though rate_ref/gyro are complete. The
        # FIR/mixer-inverse path cannot take gaps; report and let _fit_core()
        # use the Kp/indirect path instead of filling.
        # motor.csv の行は別パケット（Duty400）で届くため、欠落すると rate_ref/
        # gyro が揃っていてもここに NaN 行が残る。FIR/ミキサー逆算の経路は穴を
        # 扱えないので、埋めずに報告し _fit_core() に Kp/間接経路を使わせる。
        duty_reason = (f"{duty_gap_rows} rows inside the excitation span have no "
                       "duty_FR/RR/RL/FL (lost Duty400 packets) -- duty path unavailable")
    elif all(c in df.columns for c in duty_cols):
        duty_fr = df['duty_FR'].to_numpy(dtype=float)
        duty_rr = df['duty_RR'].to_numpy(dtype=float)
        duty_rl = df['duty_RL'].to_numpy(dtype=float)
        duty_fl = df['duty_FL'].to_numpy(dtype=float)

        # "motor" in bundle_streams is the EXACT (non-heuristic) signal for
        # whether duty_FR/RR/RL/FL came from the bundle's motor.csv stream
        # (genuine 400Hz kPktDuty400 entries) or, when motor.csv is absent,
        # from ctrl_ref.csv's 50Hz-held values (aligned()'s column-collision
        # rule keeps ctrl_ref's bare 'duty_FR' name only when motor.csv did
        # NOT also supply one -- see lib/sflog/align.py). Synthesize a
        # duty_rate_hz_col array from this boolean so the UNMODIFIED
        # _classify_duty_source() (shared with tools/sysid/plant_fit.py, same
        # trick used there) reaches the correct verdict via its existing
        # hz >= 200.0 threshold, without needing a real CSV rate column.
        # "motor" が bundle_streams に含まれるかは、duty_FR/RR/RL/FL が一式の
        # motor.csv ストリーム（本物の400Hz kPktDuty400エントリ）由来か、
        # motor.csv が無いときの ctrl_ref.csv の50Hz保持値由来かを判別する
        # 厳密な（ヒューリスティックでない）シグナル（aligned() の列衝突改名
        # 規則により、motor.csv が同じ列を供給しない場合のみ ctrl_ref の
        # 素の 'duty_FR' が残る -- lib/sflog/align.py 参照）。この真偽値から
        # duty_rate_hz_col 配列を合成することで、変更していない
        # _classify_duty_source()（tools/sysid/plant_fit.py と共有、同じ
        # 手法をあちらでも使用）が既存の hz >= 200.0 しきい値判定で正しい結果
        # に達する -- 本物の CSV レート列は不要。
        motor_present = "motor" in bundle_streams
        duty_rate_hz_arr = np.full(len(duty_fr), 400.0 if motor_present else 50.0)
        duty_quality, duty_reason = _classify_duty_source(
            duty_fr, duty_rr, duty_rl, duty_fl, duty_rate_hz_arr)

        # vbat: bundle's `voltage` column (status stream, held/forward-filled)
        # -- nominal-fallback when absent/implausible (see _V_BATT_NOMINAL).
        # vbat: 一式の `voltage` 列（status ストリーム、前方保持）——
        # 無い/非現実的な場合は公称値にフォールバック（_V_BATT_NOMINAL 参照）。
        vbat_note = ''
        if 'voltage' in df.columns:
            vbat_arr = df['voltage'].to_numpy(dtype=float)
            n_filled = int(df['_voltage_was_nan'].sum()) if '_voltage_was_nan' in df else 0
            if n_filled:
                vbat_note += (f" ({n_filled}/{len(vbat_arr)} rows had no voltage yet -- "
                              "filled from the nearest valid sample)")
            # non-finite (an all-NaN column) is as bad as implausibly low
            # 有限でない値（全行 NaN の列）は非現実的な低電圧と同様に不良扱い
            bad = ~np.isfinite(vbat_arr) | (vbat_arr < _V_BATT_MIN)
            if np.any(bad):
                vbat_arr = np.where(bad, _V_BATT_NOMINAL, vbat_arr)
                vbat_note += (f" ({int(np.sum(bad))}/{len(vbat_arr)} rows had no/"
                              f"implausible voltage -- used the nominal {_V_BATT_NOMINAL}V there)")
        else:
            vbat_arr = np.full(len(duty_fr), _V_BATT_NOMINAL)
            vbat_note = (f" (no voltage column in bundle -- used the nominal "
                         f"{_V_BATT_NOMINAL}V throughout; capture with the "
                         "bundle's status stream present for the real "
                         "battery-sag-corrected fit)")
        duty_reason += vbat_note
        duty_u = _duty_differential_vehicle(duty_fr, duty_rr, duty_rl, duty_fl, vbat_arr, axis)

    result = _fit_core(r, y, duty_u, duty_quality, duty_reason, axis, gains,
                       f_lo, f_hi, plot_path, input_mode, nperseg=nperseg)
    result["window"] = window_info
    return result


# =============================================================================
# Self-test: synthesize a flight from a KNOWN plant, recover it, tune it.
# 自己テスト: 既知プラントから飛行を合成し、復元・チューニングを検証。
# =============================================================================

def selftest(verbose=True):
    rng = np.random.default_rng(7)
    b_true, T_true, L_true = 1.0 / 9.16e-6, 0.025, 0.006
    g = DEFAULT_GAINS["roll"]
    n = 8000                                       # 20 s at 400 Hz
    t = np.arange(n) * DT
    # log chirp 1→25 Hz over 6 s, repeated — same waveform the firmware injects
    k = (25.0 / 1.0) ** (1.0 / 6.0)
    r = 0.4 * np.sin(2 * np.pi * 1.0 * ((k ** (t % 6.0)) - 1) / np.log(k))

    # discrete closed-loop sim: plant b/(s(Ts+1)) via two integrators + delay
    delay = int(round(L_true / DT))
    ubuf = np.zeros(delay + 1)
    y = np.zeros(n)
    u = np.zeros(n)
    rate = 0.0
    acc_state = 0.0                                # motor-lag state (alpha filt)
    integral = 0.0
    deriv_filter = 0.0
    prev_error = 0.0
    prev_meas = 0.0
    first = True
    for kk in range(n):
        yk = rate + rng.normal(0, 0.002)           # gyro noise / ジャイロノイズ
        y[kk] = yk
        # firmware PID (same as replay) / ファーム PID（replay と同一）
        error = r[kk] - yk
        p_term = g["kp"] * error
        d_term = 0.0
        if first:
            prev_meas = yk
        else:
            alpha = 2.0 * ETA * g["td"] / DT
            a = (alpha - 1.0) / (alpha + 1.0)
            bb = 2.0 * g["td"] / ((alpha + 1.0) * DT)
            deriv_filter = a * deriv_filter - bb * (yk - prev_meas)
            d_term = g["kp"] * deriv_filter
        prev_meas = yk
        first = False
        i_next = integral + (g["kp"] / g["ti"]) * (error + prev_error) * (DT * 0.5)
        out_test = p_term + i_next + d_term
        if not ((out_test > g["limit"] and error > 0) or
                (out_test < -g["limit"] and error < 0)):
            integral = i_next
        integral = max(-g["limit"], min(g["limit"], integral))
        prev_error = error
        uk = max(-g["limit"], min(g["limit"], p_term + integral + d_term))
        u[kk] = uk
        # plant: delay → motor lag → inertia integration
        ubuf = np.roll(ubuf, 1)
        ubuf[0] = uk
        ud = ubuf[-1]
        acc_state += DT / T_true * (ud * b_true - acc_state)
        rate += acc_state * DT

    u_rec = replay_pid(r, y, g["kp"], g["ti"], g["td"], g["limit"])
    err_u = float(np.max(np.abs(u_rec - u)))
    omega, G_hat, coh = etfe(u_rec, y)
    fit = fit_plant(omega, G_hat, coh, "roll")
    tune = tune_pid(fit["b"], fit["T"], fit["L"], wc=20.0, pm_deg=60.0)
    ach = tune["achieved"]
    ok = (err_u < 1e-9 and
          abs(fit["b"] / b_true - 1) < 0.15 and
          abs(fit["T"] / T_true - 1) < 0.30 and
          abs(fit["L"] - L_true) < 0.004 and
          abs(ach["wc"] / 20.0 - 1) < 0.05 and
          abs(ach["pm_deg"] - 60.0) < 3.0)

    # --- duty-path regression (the NEW, preferred path): forward-map the
    # SAME true u[] (roll torque) through firmware/vehicle's real forward
    # mixer (B^-1 allocation, pitch=yaw=0, then thrustToDuty()) to synthesize
    # 4 motor duties, then invert with _duty_differential_vehicle() -- the
    # function fit_from_df(input_mode='duty'/'auto') uses -- and confirm it
    # recovers u AND fits the same known plant. Proves the duty path reaches
    # the same result as the PID-replay path above WITHOUT knowing the PID
    # gains. vbat_true is deliberately off V_BATT_NOMINAL so a bug that
    # silently used the nominal fallback instead of the real voltage would
    # show up here as a scale error.
    # duty経路の回帰（新しい・優先すべき経路）: 同じ真の u[]（ロールトルク）を
    # firmware/vehicle の実順方向ミキサー（B^-1配分、pitch=yaw=0、その後
    # thrustToDuty()）で4モータduty に変換し、_duty_differential_vehicle()
    # （fit_from_df(input_mode='duty'/'auto') が使う関数）で逆算してuと
    # 既知プラントの両方を復元できることを確認する。duty経路がPIDゲインの
    # 情報を持っていなくても上のPID再生経路と同じ結果に到達することの証明。vbat_true は
    # 意図的に V_BATT_NOMINAL からずらしてあり、実電圧を使わず黙ってノミナル
    # にフォールバックするバグがあればスケール誤差として現れる。
    vbat_true = 3.85    # [V] != V_BATT_NOMINAL (3.7)
    thrust_hover = 0.4  # [N] arbitrary in-flight value; keeps all 4 motor
                         # thrusts positive across the excitation amplitude
    t_fr = 0.25 * (thrust_hover - u / _ARM_D)
    t_rr = 0.25 * (thrust_hover - u / _ARM_D)
    t_rl = 0.25 * (thrust_hover + u / _ARM_D)
    t_fl = 0.25 * (thrust_hover + u / _ARM_D)

    def _thrust_to_duty(t_arr):
        omega_m = np.sqrt(np.maximum(t_arr, 0.0) / _MOTOR_CT)
        volts = _MOTOR_AM * omega_m ** 2 + _MOTOR_BM * omega_m + _MOTOR_CM
        return volts / vbat_true

    duty_fr, duty_rr = _thrust_to_duty(t_fr), _thrust_to_duty(t_rr)
    duty_rl, duty_fl = _thrust_to_duty(t_rl), _thrust_to_duty(t_fl)
    vbat_arr = np.full(n, vbat_true)

    u_duty = _duty_differential_vehicle(duty_fr, duty_rr, duty_rl, duty_fl, vbat_arr, "roll")
    err_u_duty = float(np.max(np.abs(u_duty - u)))
    omega_d, G_hat_d, coh_d = etfe(u_duty, y)
    fit_d = fit_plant(omega_d, G_hat_d, coh_d, "roll")
    ok_duty = (err_u_duty < 1e-6 and
               abs(fit_d["b"] / b_true - 1) < 0.15 and
               abs(fit_d["T"] / T_true - 1) < 0.30 and
               abs(fit_d["L"] - L_true) < 0.004)
    ok = ok and ok_duty

    # --- fit_from_df() regression: package the SAME synthetic flight as a
    # minimal bundle DataFrame (reusing r/y/duty_fr../vbat_arr already built
    # above) and confirm the DataFrame front-end (used by `sf sysid rate-fit`
    # on a real vehicle flight-log bundle, AND on a
    # SILS-recorded bundle) reaches the same fit via input_mode='duty'.
    # fit_from_df() の再確認試験: 同じ合成フライト（上で作った r/y/duty_fr../
    # vbat_arr を再利用）を最小限の一式 DataFrame に詰め、DataFrame 側の入口
    # （実機フライトログ一式に `sf sysid rate-fit` が使い、かつ SILS
    # 記録の一式にも使う）が input_mode='duty' で同じ
    # フィットに到達することを確認する。
    import pandas as _pd
    df_selftest = _pd.DataFrame({
        "timestamp_us": (t * 1e6).astype("int64"),
        "rate_ref_roll": r,
        "gyro_x": y,
        "duty_FR": duty_fr, "duty_RR": duty_rr, "duty_RL": duty_rl, "duty_FL": duty_fl,
        "voltage": vbat_arr,
    })
    df_selftest.attrs["bundle_streams"] = {"imu", "rate_ref", "motor", "status"}
    fit_df = fit_from_df(df_selftest, "roll", input_mode='duty')
    ok_df = (abs(fit_df["b"] / b_true - 1) < 0.15 and
             abs(fit_df["T"] / T_true - 1) < 0.30 and
             abs(fit_df["L"] - L_true) < 0.004 and
             fit_df["input_mode"] == 'duty')
    ok = ok and ok_df

    if verbose:
        print(f"replay max|u_rec-u| = {err_u:.2e} (exactness of the PID port)")
        print(f"fit : b={fit['b']:.0f} (true {b_true:.0f})  "
              f"T={fit['T'] * 1000:.1f}ms (true {T_true * 1000:.1f})  "
              f"L={fit['L'] * 1000:.2f}ms (true {L_true * 1000:.2f})  "
              f"coh={fit['coherence_mean']:.2f}")
        print(f"tune: kp={tune['kp']:.3e} ti={tune['ti']:.3f} td={tune['td']:.4f}")
        print(f"      achieved wc={ach['wc']:.1f} rad/s pm={ach['pm_deg']:.1f} deg "
              f"gm={ach['gm_db']:.1f} dB")
        print(f"duty path: max|u_duty-u| = {err_u_duty:.2e}  "
              f"fit b={fit_d['b']:.0f} T={fit_d['T'] * 1000:.1f}ms "
              f"L={fit_d['L'] * 1000:.2f}ms coh={fit_d['coherence_mean']:.2f}  "
              f"{'PASS' if ok_duty else 'FAIL'}")
        print(f"fit_from_df (bundle DataFrame path): "
              f"fit b={fit_df['b']:.0f} T={fit_df['T'] * 1000:.1f}ms "
              f"L={fit_df['L'] * 1000:.2f}ms input_mode={fit_df['input_mode']}  "
              f"{'PASS' if ok_df else 'FAIL'}")
        print("SELFTEST:", "PASS" if ok else "FAIL")
    return ok


if __name__ == "__main__":
    import sys
    sys.exit(0 if selftest() else 1)
