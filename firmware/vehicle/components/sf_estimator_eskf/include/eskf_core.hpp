/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file eskf_core.hpp
 * @brief Error-State Kalman Filter (15-state) — core implementation
 *        誤差状態カルマンフィルタ（15状態）— コア実装
 *
 * Implemented from mathematical foundations. State vector:
 *   [pos(3), vel(3), att_err(3), gyro_bias(3), accel_bias(3)] = 15 states
 *
 * 数学的基礎から実装。状態ベクトル:
 *   [位置(3), 速度(3), 姿勢誤差(3), ジャイロバイアス(3), 加速度バイアス(3)] = 15状態
 *
 * @design requirements.md §4 — Component #2: state estimation         [OK]
 * @design detailed_design.md §5 — Sensor observation switch           [OK]
 */

#pragma once

#include "data_types.hpp"   // sf::ToFObservation
#include "sf_math.hpp"
#include <cstdint>

namespace sf {

using namespace math;

// State indices / 状態インデックス
// 各状態変数の開始インデックス
enum StateIdx {
    POS_X = 0, POS_Y = 1, POS_Z = 2,
    VEL_X = 3, VEL_Y = 4, VEL_Z = 5,
    ATT_X = 6, ATT_Y = 7, ATT_Z = 8,
    BG_X = 9,  BG_Y = 10, BG_Z = 11,
    BA_X = 12, BA_Y = 13, BA_Z = 14,
};

/// ESKF configuration / ESKF設定
struct EskfConfig {
    // Process noise (Q) / プロセスノイズ
    float gyro_noise       = 0.009655f;   // [rad/s/√Hz]
    float accel_noise      = 0.3f;        // [m/s²/√Hz]
    float gyro_bias_noise  = 0.000013f;   // [rad/s/√Hz]
    float accel_bias_noise = 0.0001f;     // [m/s²/√Hz]

    // Observation noise (R) / 観測ノイズ
    float tof_noise        = 0.03f;       // [m]
    float flow_noise       = 0.30f;       // [m/s]
    float baro_noise       = 0.1f;        // [m]
    float mag_noise        = 1.0f;        // [uT]
    float accel_att_noise  = 2.0f;        // [m/s²] — matches vibration noise at hover
    // Low-pass (1-pole, Hz) on the accel used for the ATTITUDE update only (NOT predict's
    // velocity integration). The gravity reference is disturbed by airframe vibration
    // (broadband prop + a structural mode); a ~30 Hz LPF removes the vibration so the accel-bias is
    // pulled less and fewer updates are χ²-rejected — the flight-log offline sweep cut the
    // accel-bias drift 0.28→0.18 m/s² at 30 Hz (a 12 Hz notch did NOT help: broadband).
    // 0 = off. 姿勢更新「のみ」に使う accel の1次ローパス[Hz]（predict の速度積分には掛けない）。
    // 重力基準に機体振動（広帯域プロペラ＋構造モード）が混入するのを ~30Hz で除去 → accel
    // バイアスが引きずられにくく χ² 棄却も減る（実機ログ掃引で 30Hz がドリフト 0.28→0.18。
    // 12Hz ノッチは広帯域ゆえ無効）。0=無効。
    float accel_att_lpf_hz = 0.0f;        // [Hz] 0 = off

    // Initial covariance / 初期共分散
    float init_pos_std     = 0.1f;        // [m]
    float init_vel_std     = 0.1f;        // [m/s]
    // Uncertainty of the horizontal/vertical VELOCITY at the takeoff release (resetPositionVelocity()), apart from init_vel_std (the boot value, unchanged).
    // At 0.08 m the craft already moves (the true velocity is a few tenths of m/s; the reset puts 0), so 0.1 m/s put too much weight on the 0: the flow update was
    // too stiff to pull the velocity to the measurement. 0.3 m/s: the study of the five flights of 2026-11-23 (offline replay of the flight ESKF, the velocity error after
    // the release 15-20 % smaller than with 0.1). A fixed constant like init_*_std, not a parameter: it is the initial uncertainty of a state, not a noise the pilot tunes.
    // 離陸の解除（resetPositionVelocity()）での水平・鉛直「速度」の不確かさ。init_vel_std（起動時の値。変えない）とは別。0.08 m では機体はすでに動いている（真の速度は
    // 数 0.1 m/s、リセットは 0 を置く）ので、0.1 m/s は速度の共分散を小さくし（0 に重みを置きすぎる）、フローの更新が速度を測定値へ十分に寄せられなかった。0.3 m/s: 2026-11-23 の飛行 5 回の
    // 検討（実機のフライト ESKF のオフライン再生。解除後の速度の追従の誤差が 0.1 より 15〜20 % 小さい）。init_*_std と同じ固定の定数で、パラメータにしない:
    // 状態の初期の不確かさであって、操縦者が調整する雑音ではない。
    float release_vel_std  = 0.3f;        // [m/s]
    float init_att_std     = 0.1f;        // [rad]
    float init_bg_std      = 0.01f;       // [rad/s]
    float init_ba_std      = 0.1f;        // [m/s²]

    // Constants / 定数
    float gravity          = math::kGravity;  // [m/s²] (SSOT: sf::math)
    Vec3 mag_ref           = {20.0f, 0.0f, 40.0f};  // NED [uT]

    // Gates / 判定しきい値
    float tof_innov_gate   = 0.15f;       // [m] absolute (eskf.gate.tof_abs_innov)
    float baro_innov_gate  = 0.5f;        // [m] absolute
    float mag_chi2_gate    = 7.81f;       // χ²(3, 0.95)
    float accel_chi2_gate  = 7.81f;       // χ²(3, 0.95)
    float tof_tilt_threshold = 0.70f;     // [rad]

    // Flip re-acquisition window (flip-maneuver-plan.md §3.6): upper bound on how long
    // the ToF absolute-innovation gate stays suspended after ResumeAttitudeCorrection
    // before it self-restores even if no ToF sample was accepted (e.g. ToF still
    // tilt-gated, or the sensor dropped out) — a stuck suspension must not disable the
    // gate forever. 1s matches the plan's worst-case recovery-time budget.
    // 宙返り再取り込み窓（plan §3.6）: ResumeAttitudeCorrection 後、ToF の絶対値
    // イノベーション判定を一時停止したままにできる上限時間。ToF が採用されないまま
    // （傾き判定で棄却され続ける・センサ欠測等）でも自動的に判定を復帰させる —
    // 判定停止が永久化してはならない。1s は計画の最悪復帰時間の見積りに合わせた。
    float tof_reacquire_timeout_s = 1.0f; // [s]

    // UWB horizontal position / UWB の水平位置
    // The noise is the smallest standard deviation given to a fix; the solver's own value is used when larger.
    // ノイズは測位値に与える標準偏差の下限。ソルバ自身の値のほうが大きければそちらを使う。
    float uwb_noise          = 0.15f;     // [m] eskf.obs.uwb_noise
    float uwb_innov_gate     = 0.5f;      // [m] eskf.gate.uwb_innov, distance / 距離
    // Largest move of the estimate by one fix: a jump of the estimate is a jump of the position error, and the
    // position loop would answer it with speed.
    // 測位値 1 つで推定を動かす量の上限: 推定が跳ぶと位置の誤差が跳び、位置ループが速度で応えてしまう。
    float uwb_max_step       = 0.02f;     // [m] eskf.gate.uwb_step
    float uwb_max_age_s      = 0.5f;      // [s] older fixes are not used / これより古い測位値は使わない
    // Fixes outside the gate that must agree with each other before they are believed: about 0.5 s at 28.6 Hz.
    // Without this way back, an estimate that drifted past the gate during a dropout would reject every fix for good.
    // 判定しきい値の外の測位値を信用する前に、互いに一致しなければならない数: 28.6 Hz で約 0.5 s。この戻り道がないと、
    // 途切れている間にしきい値を超えてずれた推定は、以後の測位値をすべて棄却し続ける。
    int   uwb_reacquire_fixes = 15;
    int   uwb_disagree_cost   = 3;        // agreement lost by one stray fix / 外れた測位値 1 つで失う一致の数

    // Flow / フロー
    float flow_rad_per_pixel = 0.00222f;
    float flow_gyro_scale    = 1.0f;
    // The optical-flow velocity is height x angular flow. Just after the takeoff release the ESTIMATED height still lags the true one (the estimate starts at 0 and the ToF
    // pulls it up over a few samples), which scales the velocity down (0.13-0.4 times at 0.05-0.10 m). For this long after the release the height of the conversion is the downward
    // ToF reading (tilt-corrected) instead, when the last valid reading is not older than flow_tof_max_age_s; otherwise the estimated height as before. 0 = off.
    // オプティカルフローの速度は 高さ × 角度のフロー。離陸の解除の直後は「推定の」高さがまだ真の高さに遅れる（推定は 0 から始まり、ToF の更新が数サンプルで真の高さへ寄せる）ので、
    // 速度を小さく見積もる（0.05〜0.10 m で 0.13〜0.4 倍）。解除からこの時間の間は、換算の高さを下向き ToF の読み（傾き補正済み）にする。最後の有効な読みが
    // flow_tof_max_age_s より古ければ、従来どおり推定の高さ。0 = 無効。
    float flow_tof_height_window_s = 0.3f;   // [s] after the release / 解除から
    float flow_tof_max_age_s       = 0.2f;   // [s] oldest usable ToF reading / 使える ToF の読みの最大の古さ
    float flow_min_height    = 0.02f;
    float flow_innov_clamp   = 0.3f;
    // Minimum PMW3901 surface quality (SQUAL) to fuse a flow sample. Low-quality
    // surfaces (poor texture, dark, high altitude) give noisy displacement that
    // would disturb the POS_HOLD estimate; reject below this. Default 10 only drops near-no-lock
    // flow (real usable flow has SQUAL well above this; the SILS plant reports 100).
    // Tune up from real POS_HOLD SQUAL logs during bring-up (code_review L-1).
    // フローを融合する PMW3901 表面品質(SQUAL)の下限。低品質面（特徴乏しい/暗い/高高度）は
    // ノイズだらけの変位を出し POS_HOLD の推定を乱すため、これ未満は棄却。既定 10 はほぼ no-lock の
    // フローのみ落とす（実用フローの SQUAL はこれより十分高い。SILS プラントは 100 を報告）。
    // 実機 POS_HOLD の SQUAL ログから引き上げて調整する (L-1)。
    uint8_t flow_min_squal   = 10;

    // Gyro-bias deviation limit around the boot-calibration nominal [rad/s].
    // The Kalman gain routes EVERY observation into the bias states through the
    // cross-covariances — that coupling is what makes the bias observable, but it
    // also lets an "irrelevant" sensor that outputs abnormal values (mag disturbance, bad-surface
    // flow) move the bias that feeds the rate loop. The clamp bounds the effect:
    // the in-flight estimate may refine the bias only within ± this value of the
    // verified-still boot measurement. Budget: BMI270 temperature drift is
    // ~0.02 dps/K → a 30 K warm-up shifts ~0.6 dps ≈ 0.01 rad/s; 0.03 rad/s
    // (~1.7 dps) leaves 3x headroom while capping a rate feedback offset that contains an error
    // offset at 0.03 rad/s (PX4-style bias limiting).
    // 起動校正ノミナルまわりのジャイロバイアス偏差上限 [rad/s]。カルマンゲインは
    // 全観測をクロス共分散経由でバイアス状態へ流す — この結合がバイアスを可観測に
    // する一方、レート制御に無関係なセンサの異常（磁気外乱・質の悪い床のフロー）が
    // レートループに使うバイアスを動かす経路にもなる。クランプは影響を有界化する:
    // 飛行中の推定は静止確認済み起動測定値の ± この値の範囲でのみバイアスを更新
    // できる。上限の根拠: BMI270 の温度ドリフトは ~0.02 dps/K → 30 K の昇温で ~0.6 dps ≈
    // 0.01 rad/s。0.03 rad/s（~1.7 dps）は 3 倍の余裕を残しつつ、誤差混入時のレート
    // フィードバックのオフセットを 0.03 rad/s に制限する（PX4 流バイアス制限）。
    float bg_deviation_max   = 0.03f;

    // Attitude correction / 姿勢補正 (proven firmware/vehicle values; no norm gate —
    // the accel-attitude update downweights via k_adaptive + χ², never hard-gates).
    // 実証済み firmware/vehicle 値。norm gate は持たない（k_adaptive＋χ² で弱める）。
    float att_correction_clamp = 0.05f;   // [rad] per-update roll/pitch correction clamp
    float k_adaptive       = 10.0f;       // Adaptive R: R *= (1 + k * |a-g|²)

    // Acceleration-compensated accel-attitude (POS_HOLD). The accelerometer measures the
    // specific force f = a_kin − g; the plain accel-attitude update assumes a_kin = 0, so
    // during a horizontal maneuver it treats the kinematic term a_kin as a tilt and the
    // estimate stays at the "apparent gravity" angle atan(a/g) → POS_HOLD position diverges. We
    // estimate a_kin from the OPTICAL-FLOW velocity (independent of attitude-from-accel) with
    // an α-β tracker, and updateAccelAttitude predicts f = g_expected + R^T·a_kin so the
    // residual is the TRUE attitude error. SILS Layer-4: all of roll/pitch/diagonal/yaw hold
    // (clean + N0). 運動加速度補償の accel-attitude（POS_HOLD）。加速度計は f=a_kin−g（加速度計の測定値）を
    // 測り、素の更新は a_kin=0 を仮定するので水平マニューバ中に a_kin を傾きとして扱い推定が
    // 「見かけの重力」角 atan(a/g) に固定され POS_HOLD の位置が発散する。a_kin を（姿勢-加速度と独立な）
    // オプティカルフロー速度から α-β トラッカで推定し、updateAccelAttitude が
    // f = g_expected + R^T·a_kin と予測 → 残差が真の姿勢誤差に。SILS Layer-4 で roll/pitch/斜め/
    // yaw すべて保持（clean + N0）。
    bool  accel_comp_enable = true;     // master enable / マスタ有効
    float accel_comp_alpha  = 0.2f;     // α-β velocity gain / α-β 速度ゲイン
    float accel_comp_beta   = 0.02f;    // α-β acceleration gain (small = capture DC drift)
    float accel_comp_max    = 5.0f;     // [m/s²] physical clamp on a_kin / a_kin の物理クランプ

    // Sensor enable / センサ有効
    bool use_tof           = true;
    bool use_flow          = true;
    bool use_baro          = false;
    bool use_mag           = false;
    bool use_uwb           = false;       // the parameter exists only with CONFIG_SF_ENABLE_UWB / パラメータは CONFIG_SF_ENABLE_UWB のときだけ存在する
};

/// ESKF core class / ESKFコアクラス
class EskfCore {
public:
    /// Initialize with config / 設定で初期化
    void init(const EskfConfig& cfg);

    /// Apply a new config WITHOUT touching the state/covariance — live tuning
    /// (param set → ReloadParams). Recomputes the active mask in case use_*
    /// sensor switches changed.
    /// 状態・共分散に触れずに新しい設定を適用する — ライブチューニング
    /// （param set → ReloadParams）。use_* センサスイッチの変化に備えて
    /// active mask を再計算する。
    void setConfig(const EskfConfig& cfg);

    /// Reset all state / 全状態リセット
    void reset();

    /// Reset position and velocity only (the takeoff release): position std init_pos_std, velocity std release_vel_std, and the clock of the flow-height window starts.
    /// 位置・速度のみリセット（離陸の解除）: 位置の不確かさは init_pos_std、速度は release_vel_std。フローの高さの窓の時計が始まる。
    void resetPositionVelocity();

    /// Height [m] that the optical-flow velocity is converted with: for flow_tof_height_window_s after resetPositionVelocity() the tilt-corrected downward-ToF reading
    /// (when it is not older than flow_tof_max_age_s), otherwise the estimated height; never below 0.02 m.
    /// オプティカルフローの速度の換算に使う高さ [m]: resetPositionVelocity() から flow_tof_height_window_s の間は傾き補正した下向き ToF の読み（flow_tof_max_age_s より古くないとき）、
    /// それ以外は推定の高さ。0.02 m 未満にはしない。
    /// @design detailed_design.md §3 注16 — flow height right after the estimator release [OK]
    float flowHeightM() const;

    /// Inflate covariance for the states selected by `state_mask` (bit i = StateIdx i):
    /// set each selected diagonal back to its init value and zero its cross-covariance,
    /// WITHOUT changing the state estimate. Declares these states uncertain
    /// again while keeping the best estimate — used at the ground→flight boundary where
    /// the on-ground convergence is not flight-representative, but a full reset of the
    /// state destabilizes the takeoff transient.
    /// state_mask（ビット i = StateIdx i）で選んだ状態の共分散を膨張する: 各対角を init 値に
    /// 戻しクロス共分散をゼロ化するが、状態推定値は変えない。これらの状態を不確かとする
    /// 宣言で最良推定は保持 — 地上収束が飛行を代表しないが状態の全リセットは離陸過渡を
    /// 不安定化する、地上→飛行境界で使う。
    void inflateCovariance(uint16_t state_mask);

    // =========================================================================
    // Prediction / 予測
    // =========================================================================

    /// IMU prediction step / IMU予測ステップ
    /// @param accel Raw accelerometer [m/s²] / 加速度計生値
    /// @param gyro  Raw gyroscope [rad/s] / ジャイロ生値
    /// @param dt    Time step [s] / タイムステップ
    void predict(const Vec3& accel, const Vec3& gyro, float dt);

    // =========================================================================
    // Observation updates / 観測更新
    // =========================================================================

    void updateToF(float distance);
    /// What updateToF() did with the last sample (adopted or gated out, and the innovation).
    /// updateToF() が直近のサンプルをどう扱ったか（採用か棄却か、とイノベーション）。
    ToFObservation lastToFObservation() const { return last_tof_; }
    void updateToFVelocity(float distance, float dt);  // ToF velocity observation
    void updateBaro(float altitude);
    void updateMag(const Vec3& mag);
    void updateAccelAttitude(const Vec3& accel);
    void updateFlowRaw(int16_t dx, int16_t dy, float height,
                       float dt, float gyro_x, float gyro_y, uint8_t squal);

    /// Correct the horizontal position from a UWB fix. ONLY POS_X and POS_Y move: velocity, attitude and the
    /// biases are untouched, so a wrong fix cannot reach the attitude and rate loops through the estimator.
    /// Needs the optical flow (the horizontal states are frozen without it). Returns true when it was applied.
    /// UWB の測位値で水平位置を直す。動くのは POS_X と POS_Y「だけ」: 速度・姿勢・バイアスには触れないので、誤った
    /// 測位値が推定器を通って姿勢・角速度ループに届くことはない。オプティカルフローが要る（無いと水平の状態は
    /// フリーズされる）。適用したら true を返す。
    ///
    /// @design docs/plans/uwb-positioning.md §4 — position correction in the estimator [OK]
    bool updateUwbPosition(const UwbPosition& uwb);

    // =========================================================================
    // State access / 状態アクセス
    // =========================================================================

    Quat getAttitude() const { return q_; }
    Vec3 getPosition() const { return pos_; }
    Vec3 getVelocity() const { return vel_; }
    Vec3 getGyroBias() const { return bg_; }
    Vec3 getAccelBias() const { return ba_; }

    /// Get bias-corrected body angular rate FRD [rad/s] / バイアス補正済み機体角速度を取得
    Vec3 getAngularRate() const { return ang_rate_; }

    /// Get P-matrix diagonal element / P行列対角要素を取得
    float getPDiag(int idx) const { return P_(idx, idx); }

    /// Set gyro bias from calibration. Also anchors the NOMINAL for the
    /// deviation clamp (cfg_.bg_deviation_max): in-flight Kalman corrections may
    /// move the bias only within ± the limit of this verified-still measurement.
    /// キャリブレーションからジャイロバイアスを設定。偏差クランプ
    /// （cfg_.bg_deviation_max）の「ノミナル」もここで固定する: 飛行中のカルマン
    /// 補正は、この静止確認済み測定値の ± 上限の範囲でのみバイアスを動かせる。
    void setGyroBias(const Vec3& bias) { bg_ = bias; bg_nominal_ = bias; }

    /// Set accel bias (from calibration) / 加速度バイアスを設定（キャリブレーションから）
    void setAccelBias(const Vec3& bias) { ba_ = bias; }

    /// Set the magnetometer NED reference [uT] (boot capture; see EskfEstimator)
    /// 地磁気 NED 参照 [uT] を設定（起動時捕捉。EskfEstimator 参照）
    void setMagReference(const Vec3& ned) { cfg_.mag_ref = ned; }

    /// Set initial attitude from gravity vector (roll/pitch from accel)
    /// 重力ベクトルから初期姿勢を設定（加速度からroll/pitch）
    void setAttitudeFromGravity(const Vec3& accel_avg);

    /// Shrink bias covariance (weight the calibration result)
    /// バイアス共分散を縮小（キャリブレーション結果に重みを置く）
    void shrinkBiasCovariance(float factor);

    /// Get active sensor mask / 有効センサマスクを取得
    uint16_t getActiveMask() const { return active_mask_; }

    /// Set sensor enable / センサ有効設定
    void setSensorEnabled(int group, bool enabled);

    /// Hold position/velocity at zero (for landed state)
    /// 位置/速度をゼロにホールド（着陸状態用）
    void holdPositionVelocity();

    /// Freeze accel bias estimation / 加速度バイアス推定をフリーズ
    void setFreezeAccelBias(bool freeze);

    /// Hold (true) / resume (false) the accel/mag attitude correction — see
    /// IEstimator::holdAttitudeCorrection for the full rationale. Resuming also
    /// inflates the vertical (POS_Z/VEL_Z) covariance and suspends the ToF
    /// absolute-innovation gate for the next accepted ToF sample (or
    /// cfg_.tof_reacquire_timeout_s, whichever comes first).
    /// 加速度/磁気姿勢補正をホールド(true)/再開(false)する — 詳細は
    /// IEstimator::holdAttitudeCorrection 参照。再開時は鉛直（POS_Z/VEL_Z）共分散も
    /// 膨張し、次に採用される ToF（または cfg_.tof_reacquire_timeout_s、いずれか早い
    /// 方）まで ToF の絶対値イノベーション判定を一時停止する。
    ///
    /// @design docs/plans/flip-maneuver-plan.md §3.6 — estimator handling during flip [OK]
    void holdAttitudeCorrection(bool hold);

    /// Re-acquire the vertical channel from the ToF: inflate the vertical (POS_Z/VEL_Z)
    /// covariance and suspend the ToF absolute-innovation gate for the next accepted sample (or
    /// cfg_.tof_reacquire_timeout_s). The ONE mechanism shared by the end of a flip
    /// (holdAttitudeCorrection(false)) and the end of a ToF silence (IEstimator::reacquireAltitude).
    /// 鉛直チャネルを ToF から取り込み直す: 鉛直（POS_Z/VEL_Z）共分散を膨張し、次に採用される
    /// サンプル（または cfg_.tof_reacquire_timeout_s）まで ToF の絶対値イノベーション判定を
    /// 一時停止する。宙返りの終わり（holdAttitudeCorrection(false)）と ToF 出力停止の終わり
    /// （IEstimator::reacquireAltitude）が共有する「唯一の」仕組み。
    ///
    /// @design detailed_design.md §3 注12 — ToF re-acquisition after a silence [OK]
    void reacquireVertical();

private:
    // Nominal state / 名目状態
    Vec3 pos_;         // Position NED [m] / 位置
    Vec3 vel_;         // Velocity NED [m/s] / 速度
    Quat q_;           // Attitude quaternion / 姿勢クォータニオン
    Vec3 bg_;          // Gyro bias [rad/s] / ジャイロバイアス
    Vec3 ba_;          // Accel bias [m/s²] / 加速度バイアス
    Vec3 ang_rate_;    // Bias-corrected body angular rate FRD [rad/s] / バイアス補正済み機体角速度

    // Error-state covariance P (15x15) / 誤差状態共分散
    SymMat15 P_;

    // Config / 設定
    EskfConfig cfg_;

    // Flow-height window (flowHeightM): the last valid downward-ToF reading and the times since it and since resetPositionVelocity() [s]. Advanced by predict(); kNeverS = never.
    // フローの高さの窓（flowHeightM）: 最後の有効な下向き ToF の読みと、それから・resetPositionVelocity() からの経過時間 [s]。predict() が進める。kNeverS = 一度もない。
    static constexpr float kNeverS = 1.0e9f;
    float last_tof_distance_m_ = 0.0f;
    float since_tof_s_         = kNeverS;
    float since_release_s_     = kNeverS;

    // Gyro-bias nominal for the deviation clamp (= boot calibration measurement;
    // {0,0,0} until seeded). See EskfConfig::bg_deviation_max.
    // 偏差クランプ用ジャイロバイアスノミナル（= 起動校正測定値。種付けまで {0,0,0}）。
    // EskfConfig::bg_deviation_max 参照。
    Vec3 bg_nominal_{};

    // Active mask (bit i = state i is active) / 有効マスク
    uint16_t active_mask_ = 0x7FFF;  // All 15 states active
    bool freeze_accel_bias_ = false;

    // Mag calibration gate, INDEPENDENT of the param-derived cfg_.use_mag. The
    // boot-mag policy (ImuTask) clears this when the magnetometer is uncalibrated
    // so hard-iron offsets cannot introduce an error into yaw, regardless of eskf.use_mag.
    // It is NOT touched by setConfig()/reloadParams(), so live tuning or
    // re-calibration cannot re-admit an uncalibrated mag without a warning (code_review
    // L-5). updateMag fuses only when (cfg_.use_mag && mag_calib_gate_).
    // 磁気校正判定。param 由来の cfg_.use_mag とは独立。起動磁気ポリシー(ImuTask)が
    // 未校正時にこれを下ろし、eskf.use_mag に関わらずハードアイアンの影響がヨーに混入しない
    // ようにする。setConfig()/reloadParams() では触らないので、ライブチューニングや再校正で
    // 未校正磁気が通知なしに復帰しない (L-5)。updateMag は (cfg_.use_mag && mag_calib_gate_)
    // のときのみ融合する。
    bool mag_calib_gate_ = true;

    // Acceleration-compensated accel-attitude state (α-β tracker on the flow velocity).
    // flow_vel_lpf_ = filtered velocity state, a_kin_ned_ = the horizontal NED kinematic
    // acceleration that updateAccelAttitude subtracts from the specific force.
    // 運動加速度補償の状態（フロー速度の α-β トラッカ）。flow_vel_lpf_=濾波速度状態、
    // a_kin_ned_=updateAccelAttitude が加速度計の測定値から差し引く水平 NED 運動加速度。
    Vec3  flow_vel_lpf_  = {0, 0, 0};   // α-β velocity state / α-β 速度状態
    Vec3  a_kin_ned_     = {0, 0, 0};   // α-β acceleration state (a_kin, NED) / α-β 加速度状態
    bool  have_flow_vel_ = false;

    // Accel-attitude LPF state (cfg_.accel_att_lpf_hz). dt comes from predict() (same
    // IMU cycle as the attitude update). NED-frame-agnostic: it filters the body accel.
    // accel 姿勢 LPF の状態（cfg_.accel_att_lpf_hz）。dt は predict() から（姿勢更新と同一
    // IMU サイクル）。body accel を濾波する。
    Vec3  accel_att_lpf_ = {0, 0, 0};   // filtered body accel for the attitude update
    float accel_lpf_dt_  = 0.0f;        // [s] last predict dt (for the LPF coefficient)
    bool  accel_lpf_init_ = false;      // seed the filter to the first sample (no ramp)

    // ToF-velocity differentiation history (updateToFVelocity). Member, not a
    // function-local static, so reset() discards it (no spike on re-takeoff).
    // ToF 速度微分の履歴（updateToFVelocity）。関数ローカル static でなくメンバとし、
    // reset() で破棄する（再離陸時のスパイク防止）。
    float tof_prev_height_      = 0;
    bool  tof_have_prev_height_ = false;

    // Flip maneuver window state (flip-maneuver-plan.md §3.6). attitude_correction_held_
    // gates updateAccelAttitude()/updateMag() (predict() is never gated — gyro
    // integration continues). tof_gate_suspended_ gives the ToF absolute-innovation
    // gate a one-sample pass right after Resume (cleared on the first accepted ToF, or
    // after cfg_.tof_reacquire_timeout_s of predict() time, whichever first).
    // 宙返りマニューバ窓の状態（plan §3.6）。attitude_correction_held_ は
    // updateAccelAttitude()/updateMag() をゲートする（predict() はゲートしない —
    // ジャイロ積分は継続）。tof_gate_suspended_ は Resume 直後の ToF 絶対値
    // イノベーション判定を1回だけ免除する（最初に採用された ToF、または
    // cfg_.tof_reacquire_timeout_s 経過のいずれか早い方でクリア）。
    bool  attitude_correction_held_        = false;
    bool  tof_gate_suspended_              = false;
    ToFObservation last_tof_;   // outcome of the last updateToF() / 直近の updateToF() の結果
    float tof_gate_suspended_elapsed_s_    = 0.0f;

    // UWB fixes outside the gate that agree with each other (acceptUwbResidual) / 判定しきい値の外で互いに一致する UWB の測位値
    int   uwb_agreeing_       = 0;
    float uwb_agreed_north_   = 0.0f;   // [m] residual they agree on / 一致している残差
    float uwb_agreed_east_    = 0.0f;   // [m]

    // Internal / 内部
    /// Judge the residual of a UWB fix: near the estimate, or one of a run of fixes that agree with each other.
    /// UWB の測位値の残差を判定する: 推定に近いか、互いに一致する測位値の並びの 1 つか。
    bool acceptUwbResidual(float north, float east);
    /// Move one position state by gain x residual and update the covariance for that gain (other states keep their value).
    /// 位置の状態 1 つを「ゲイン × 残差」だけ動かし、そのゲインで共分散を更新する（ほかの状態の値は変えない）。
    void correctPositionState(int index, float& position, float residual, float gain, float variance);
    void recomputeActiveMask();
    void enforceCovarianceConstraints();
    void applyMaskedErrorState(float dx[N]);

    /// Scalar Kalman update (1D observation) / スカラーカルマン更新
    void scalarUpdate(const float H[N], float innovation, float R);

    /// 3D Kalman update / 3次元カルマン更新
    void vectorUpdate3(const float H[3][N], const float innov[3], float R,
                       float chi2_gate);
};

}  // namespace sf
