/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file estimator.hpp
 * @brief State estimation interface definition
 *        状態推定インターフェース定義
 *
 * Defines the contract that all state estimators must satisfy.
 * ESKF, EKF, Complementary Filter, or any custom estimator can
 * be used by implementing this interface.
 *
 * 全ての状態推定器が満たすべき規約を定義する。
 * ESKF、EKF、相補フィルタ、その他のカスタム推定器は
 * このインターフェースを実装すれば使用可能。
 *
 * Sensor observation ON/OFF is controlled via parameters inside
 * the estimator implementation. Raw data always reaches the
 * estimator; it decides whether to use each observation.
 *
 * センサ観測のON/OFFは推定器実装内部でパラメータ制御する。
 * 生データは常に推定器に届き、各観測を使うかはパラメータに従って推定器が決める。
 *
 * @design requirements.md §4 — Component #2: replaceable estimation   [OK]
 * @design requirements.md §10 — Replaceable estimation                [OK]
 * @design architecture.md §2 — Estimation: unified interface          [OK]
 * @design detailed_design.md §5 — IEstimator definition               [OK]
 * @design coding_and_education.md §2 — Bilingual comments             [OK]
 */

#pragma once

#include "data_types.hpp"

namespace sf {

/// State estimation interface
/// 状態推定インターフェース
///
/// All estimator implementations (ESKF, EKF, etc.) inherit from this
/// class and implement the virtual methods. The estimation task calls
/// these methods; the estimator has no dependency on FreeRTOS tasks.
///
/// 全推定器実装（ESKF、EKF等）はこのクラスを継承し、
/// 仮想メソッドを実装する。推定タスクがこれらのメソッドを呼ぶ。
/// 推定器はFreeRTOSタスクの情報を持たない。
///
/// @design detailed_design.md §5 — predict/update*/getState/reset     [OK]
class IEstimator {
public:
    virtual ~IEstimator() = default;

    // =========================================================================
    // Prediction
    // 予測ステップ
    // =========================================================================

    /// IMU prediction step — called at IMU rate (400Hz)
    /// IMU予測ステップ — IMUレート（400Hz）で呼ばれる
    ///
    /// Propagates the state forward using accelerometer and gyroscope.
    /// 加速度計とジャイロスコープを使って状態を前方に伝搬する。
    ///
    /// @param imu  Raw IMU data / IMU生データ
    /// @param dt   Time step [s] / タイムステップ
    virtual void predict(const ImuData& imu, float dt) = 0;

    // =========================================================================
    // Observation Updates (async — called when sensor data arrives)
    // 観測更新（非同期 — センサデータ到着時に呼ばれる）
    //
    // Each method receives raw sensor data. The estimator internally
    // decides whether to use it based on parameter settings
    // (e.g., eskf.use_tof = false → skip ToF update).
    //
    // 各メソッドは生センサデータを受け取る。推定器内部で
    // パラメータ設定に基づいて使用または省略する
    // （例: eskf.use_tof = false → ToF更新をスキップ）。
    //
    // @design detailed_design.md §5 — Sensor observation switch       [OK]
    // =========================================================================

    /// ToF distance observation update
    /// ToF距離観測更新
    virtual void updateTof(const TofData& tof) = 0;

    /// Optical flow observation update
    /// オプティカルフロー観測更新
    virtual void updateFlow(const FlowData& flow) = 0;

    /// Magnetometer observation update
    /// 地磁気観測更新
    virtual void updateMag(const MagData& mag) = 0;

    /// Barometer observation update
    /// 気圧観測更新
    virtual void updateBaro(const BaroData& baro) = 0;

    /// UWB horizontal position observation update (optional, eskf.use_uwb). Default no-op: an estimator that
    /// does not track the horizontal position has nothing to correct.
    /// UWB の水平位置の観測更新（任意。eskf.use_uwb）。既定では何もしない: 水平位置を推定しない推定器には、
    /// 直すものがない。
    ///
    /// @design docs/plans/uwb-positioning.md §4 — position correction in the estimator [OK]
    virtual void updateUwb(const UwbPosition& uwb) { (void)uwb; }

    // =========================================================================
    // State Output
    // 状態出力
    // =========================================================================

    /// Get the current state estimate
    /// 現在の推定値を取得する
    ///
    /// Returns a snapshot of the estimated state. Thread-safe when
    /// called from a different task than predict/update.
    ///
    /// 推定状態のスナップショットを返す。predict/updateとは
    /// 別のタスクから呼んでもスレッドセーフ。
    virtual StateEstimate getState() const = 0;

    // =========================================================================
    // Reset
    // リセット
    // =========================================================================

    /// Reset full state (called on ARM, mode transitions)
    /// 全状態リセット（ARM時、モード遷移時に呼ばれる）
    virtual void reset() = 0;

    /// Reset position and velocity only (keep attitude)
    /// 位置・速度のみリセット（姿勢は保持）
    ///
    /// Called at the takeoff release (the first valid ToF sample above kEstimatorReleaseHeightM,
    /// not the airborne side of the ground flag) to start position tracking from origin
    /// with a fresh covariance (clean ToF lock at takeoff).
    /// 離陸の解除（kEstimatorReleaseHeightM を超える最初の有効な ToF サンプル。接地フラグの空中側ではない）で
    /// 呼ばれ、新しい共分散で原点から位置追跡を開始する（離陸時の混入のない ToF ロック）。
    virtual void resetPositionVelocity() = 0;

    /// Hold position and velocity at zero (called every cycle while on the ground)
    /// 位置・速度をゼロに保持（接地中は毎サイクル呼ばれる）
    ///
    /// While on the ground the only vertical observation (ToF) is invalid below its
    /// minimum range, so the predict-only vertical state would drift (vel_z
    /// integrates into a pos_z ramp). Clamping pos/vel to zero fixes the estimate
    /// at the known ground state. Default no-op: estimators that do not track
    /// position (e.g. attitude-only filters) need not implement it.
    /// 接地中は唯一の鉛直観測 ToF が最小レンジ未満で無効なため、予測のみの鉛直状態が
    /// ドリフトする（vel_z が積分され pos_z がランプ）。pos/vel をゼロに固定して既知の
    /// 地上状態に固定する。既定 no-op: 位置を推定しない推定器（姿勢のみ等）は未実装でよい。
    virtual void holdPositionVelocity() {}

    // =========================================================================
    // Flip maneuver window (attitude-correction hold)
    // 宙返りマニューバ窓（姿勢補正ホールド）
    // =========================================================================

    /// Hold (true) or resume (false) the accelerometer/magnetometer attitude
    /// correction. Called from EstimatorCmd::HoldAttitudeCorrection /
    /// ResumeAttitudeCorrection (FlightState::FLIP onEnter/onExit — StateManager
    /// side, dispatched by ImuTask). Gyro-only prediction stays accurate enough
    /// over the <=0.6s flip window (flip-maneuver-plan.md §3.6), so holding just
    /// stops the accel/mag observation updates from conflicting with the maneuver's own
    /// specific-force signature; predict() is UNAFFECTED and keeps running.
    /// Resuming is more than a flag flip: an estimator with an explicit
    /// covariance (ESKF) should also re-inflate the vertical position/velocity
    /// uncertainty and allow the ToF gate to re-acquire, because
    /// altitude can have drifted out of gate range while corrections were held
    /// (flip-maneuver-plan.md §3.6, "ToFの絶対イノベーション判定"). Default no-op
    /// for estimators without an accel/mag attitude correction to hold (e.g. the
    /// complementary filter, which has no separate hold state).
    ///
    /// 加速度計/磁気による姿勢補正をホールド(true)/再開(false)する。
    /// EstimatorCmd::HoldAttitudeCorrection / ResumeAttitudeCorrection
    /// （FlightState::FLIP の onEnter/onExit — StateManager 側、ImuTask が配送）から
    /// 呼ばれる。0.6s 以内の宙返り窓ではジャイロ積分だけで十分な精度が出る
    /// （flip-maneuver-plan.md §3.6）ため、ホールドは加速度/磁気の観測更新が
    /// マニューバ自身の比力（specific force）と衝突するのを止めるだけ。predict()
    /// は影響を受けず動き続ける。再開は単なるフラグ反転ではない: 明示的な共分散を
    /// 持つ推定器（ESKF）は、ホールド中に鉛直位置・速度の信頼度が実際のずれより
    /// 高いまま残る（＝共分散を再膨張すべき）ことと、高度が ToF 判定の範囲外へ
    /// ドリフトしている可能性（＝ToF 判定に再取り込みの猶予を与えるべきこと）にも
    /// 対応する（flip-maneuver-plan.md §3.6「ToFの絶対イノベーション判定」）。
    /// 保持する加速度/磁気姿勢補正を持たない推定器（相補フィルタ等、別建てのホールド
    /// 状態を持たない）は既定 no-op。
    ///
    /// @param hold true = stop correction (flip entry) / false = resume (flip exit)
    ///             true=補正停止（宙返り突入）/ false=再開（宙返り終了）
    ///
    /// @design docs/plans/flip-maneuver-plan.md §3.6 — estimator handling during flip [OK]
    /// @design detailed_design.md §3 — FLIP row: HoldAttitudeCorrection/ResumeAttitudeCorrection [OK]
    virtual void holdAttitudeCorrection(bool hold) { (void)hold; }

    // =========================================================================
    // ToF re-acquisition (after a silence of the downward ToF)
    // ToF の取り込み直し（下向き ToF の出力停止の後）
    // =========================================================================

    /// Re-acquire the vertical channel from the ToF: the estimator may hold an altitude that is
    /// metres off (position/velocity pinned or integrated blind while the ToF was silent), and its
    /// innovation gate would reject the very samples that correct it. Inflate the vertical
    /// uncertainty (covariance) and lift the ToF innovation gate for the next accepted sample. It is the SAME
    /// mechanism the end of a flip uses (holdAttitudeCorrection(false)); there is one
    /// implementation, not a parallel one. Called by ImuTask before the first valid ToF sample
    /// after a loss. Default no-op for estimators without an innovation gate.
    /// 鉛直チャネルを ToF から取り込み直す: 推定器は数 m ずれた高度を保持しているかもしれず（ToF の
    /// 出力停止中に位置・速度が固定された、または ToF なしで積分された）、そのイノベーション判定は
    /// 直すはずのサンプルをまさに棄却する。鉛直の不確かさ（共分散）を広げ、次に採用するサンプルだけ ToF の
    /// イノベーション判定を外す。宙返りの終わり（holdAttitudeCorrection(false)）と「同じ」仕組みで、
    /// 実装は 1 つ（並列に作らない）。喪失後の最初の有効な ToF サンプルの前に ImuTask が呼ぶ。
    /// イノベーション判定を持たない推定器では既定で何もしない。
    ///
    /// @design detailed_design.md §3 注12 — ToF re-acquisition after a silence [OK]
    virtual void reacquireAltitude() {}

    /// What happened to the last ToF sample passed to updateTof(): adopted or not, and how far the
    /// estimate was from it. Default: every valid sample is adopted with a zero innovation (an
    /// estimator without an innovation gate uses the ToF as it comes).
    /// 直近に updateTof() へ渡した ToF サンプルがどうなったか: 採用されたか、推定がどれだけ離れて
    /// いたか。既定: 有効なサンプルは全て、イノベーション 0 で採用（イノベーション判定を持たない
    /// 推定器は ToF をそのまま採用する）。
    virtual ToFObservation lastToFObservation() const { return ToFObservation{true, 0.0f}; }

    // =========================================================================
    // Calibration
    // キャリブレーション
    // =========================================================================

    /// Initialize the estimator with boot-calibration biases measured at rest (gyro and
    /// accel offsets, body frame, gravity already removed). Called ONCE on the ground
    /// before flight so the filter starts at the true bias instead of converging from
    /// zero during the critical takeoff transient — an uncalibrated accel bias is the
    /// documented ESKF attitude-loop destabilizer.
    ///
    /// Default no-op so an estimator that does not initialize bias (e.g. an attitude-only
    /// complementary filter) need not implement it. NOTE: a full reset() zeros the
    /// bias, so if a future onEnter(ARMED_GROUND) wires an ESKF reset, the calibration
    /// must be re-applied AFTER that reset.
    ///
    /// 静止で測った起動校正バイアス（機体系のジャイロ/加速度オフセット、重力は除去済み）を
    /// 推定器の初期値として設定する。飛行前に地上で1回呼び、フィルタがゼロから収束する代わりに真の
    /// バイアスから始められるようにする（離陸過渡で未校正の加速度バイアスは ESKF 姿勢ループを
    /// 不安定化させる既知の要因）。既定 no-op: バイアスの初期値を設定しない推定器（姿勢のみの相補
    /// フィルタ等）は未実装でよい。注意: full reset() はバイアスをゼロ化するため、将来
    /// onEnter(ARMED_GROUND) で ESKF reset を配線したら、その後に校正を再適用すること。
    ///
    /// @param gyro_bias   Measured gyro bias [rad/s], body frame / 測定ジャイロバイアス
    /// @param accel_bias  Measured accel bias [m/s²], body frame (gravity removed) / 加速度バイアス
    virtual void applyCalibration(const float gyro_bias[3], const float accel_bias[3]) {}

    /// Set the magnetometer NED reference vector [uT] (captured at boot from the
    /// calibrated mag + converged attitude — defines "yaw 0 = boot heading").
    /// Default no-op for estimators without a mag observation.
    /// 地磁気の NED 参照ベクトル [uT] を設定（起動時に校正済み磁気と収束済み姿勢から
    /// 捕捉 — 「ヨー0 = 起動方位」を定義する）。磁気観測を持たない推定器では no-op。
    virtual void setMagReference(const float ned[3]) {}

    /// Enable/disable one observation group at runtime (0=ToF,1=Baro,2=Mag,3=Flow).
    /// Used to keep an UNCALIBRATED mag out of the fusion. Default no-op.
    /// 観測グループの実行時有効/無効（0=ToF,1=Baro,2=Mag,3=Flow）。未校正の磁気を
    /// 融合に入れないために使う。既定 no-op。
    virtual void setSensorEnabled(int group, bool enabled) {}

    // =========================================================================
    // Bias freeze (ground / flight regimes)
    // バイアス凍結（地上 / 飛行レジーム）
    //
    // CAUTION (NOT currently wired): the ESKF freeze mechanism (active_mask +
    // enforceCovarianceConstraints) is for PERMANENT sensor-absence isolation — it resets
    // the frozen state's covariance to its init value each cycle. Toggling it across the
    // ground↔flight boundary therefore restores a huge covariance at unfreeze and
    // destabilizes the takeoff transient (SILS-validated). detailed_design §3 note 3 defers
    // it; bias estimation stays active in flight. Do NOT re-wire into a transition without a
    // covariance-preserving "soft freeze". Kept as a capability for that future redesign.
    // 注意（現在未配線）: ESKF の凍結機構（active_mask＋enforceCovarianceConstraints）は
    // 「センサ恒久不在」の切り分け用で、凍結状態の共分散を毎周期 init 値へ戻す。地上↔飛行で
    // トグルすると解除時に巨大な共分散が復活し離陸過渡を不安定化する（SILS 実証）。
    // detailed_design §3 注3 で見送り。バイアス推定は飛行中もアクティブのまま。共分散保持の
    // 「ソフト凍結」なしに遷移へ再配線しないこと。将来の再設計用に capability として残置。
    // =========================================================================

    /// Freeze bias estimation (on the ground / at landing). The at-rest bias is held
    /// constant instead of being re-estimated, so ground vibration/settling does not
    /// perturb the calibrated bias. Default no-op for estimators that do not estimate
    /// bias (e.g. the attitude-only complementary filter).
    /// バイアス推定を凍結（地上・着陸時）。静止バイアスを再推定せず一定に保ち、地上の振動・
    /// 整定が校正済みバイアスを乱さないようにする。バイアスを推定しない推定器（姿勢のみの相補
    /// フィルタ等）は既定 no-op。
    ///
    /// @design detailed_design.md §3 注3 — bias freeze: capability retained, NOT wired (dropped) [OK]
    virtual void freezeBias() {}

    /// Unfreeze bias estimation (at takeoff). Resumes online bias estimation for the
    /// dynamic flight regime. Default no-op.
    /// バイアス推定の凍結を解除（離陸時）。動的な飛行域でのオンライン推定を再開。既定 no-op。
    ///
    /// @design detailed_design.md §3 注3 — bias unfreeze: capability retained, NOT wired (dropped) [OK]
    virtual void unfreezeBias() {}

    /// Inflate the covariance of the states selected by `state_mask` (bit i = state i in
    /// the estimator's own ordering) back to "uncertain", WITHOUT changing the state
    /// estimate. Lets the state machine declare, at the ground→flight boundary, that the
    /// on-ground convergence is not flight-representative — without the destabilizing full
    /// reset of the state. Default no-op for estimators without an explicit covariance
    /// (e.g. the complementary filter).
    /// state_mask（ビット i = 推定器固有順の状態 i）で選んだ状態の共分散を「不確か」に膨張する。
    /// 状態推定値は変えない。地上→飛行境界で「地上収束は飛行を代表しない」ことを、状態の全
    /// リセット(不安定化)なしに宣言できる。明示的な共分散を持たない推定器(相補フィルタ等)は既定 no-op。
    ///
    /// @design architecture.md §4 — ground→flight covariance handoff (sweep)  [OK]
    virtual void inflateCovariance(uint16_t state_mask) { (void)state_mask; }

    /// Re-read the estimator's parameters from the parameter system and apply
    /// them WITHOUT resetting the filter state — live tuning. Issued via
    /// EstimatorCmd::ReloadParams when a parameter changes (param set callback).
    /// Default no-op for estimators without parameters (complementary filter).
    /// 推定器のパラメータをパラメータシステムから読み直し、フィルタ状態をリセット
    /// せずに適用する — ライブチューニング。パラメータ変更時（param set コールバック）
    /// に EstimatorCmd::ReloadParams 経由で実行。パラメータを持たない推定器
    /// （相補フィルタ）は既定 no-op。
    virtual void reloadParams() {}
};

}  // namespace sf
