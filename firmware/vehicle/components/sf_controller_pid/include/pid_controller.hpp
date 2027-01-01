/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file pid_controller.hpp
 * @brief Cascade PID controller — IController implementation
 *        カスケードPIDコントローラ — IController実装
 *
 * @design requirements.md §4 — Component #6: replaceable control      [OK]
 * @design detailed_design.md §4 — IController                        [OK]
 * @design detailed_design.md §3 注4/注5/注6 — takeoff/landing law    [OK]
 * @design architecture.md INV-1 — one attitude pipeline, all phases  [OK]
 * @design architecture.md INV-2 — pilot keeps attitude; level only   [OK]
 *         on a dead link (setpoint staleness, R16)
 * @design analysis/scripts/alt_dob_design/README.md §5 — accel-based [OK]
 *         altitude disturbance observer (DOB), opt-in (altitude.dob.fc),
 *         Airborne-only, INV-1 vertical channel only
 */

#pragma once

#include "blind_descent.hpp"   // sf::BlindDescent (velocity loop of the descent without a ToF)
#include "controller.hpp"
#include "flight_limits.hpp"   // sf::limits::kAltitudeCeilingM
#include "flip_sequencer.hpp"
#include "pid.hpp"
#include "sensor_freshness.hpp"
#include "sf_math.hpp"
#include "thrust_excitation.hpp"   // sf::ThrustExcitation (waveform, start / abort judgement, state machine)
#include "trajectory_guidance.hpp"   // sf::TrajectoryGuidance (mode 3: a moving target with feedforward)
#include "vertical_velocity_estimator.hpp"   // sf::VerticalVelocityEstimator

namespace sf {

class PidController : public IController {
public:
    void init();

    ControlOutput compute(
        const StateEstimate& state,
        const CommandSetpoint& setpoint,
        float dt) override;

    /// Feed the link / guidance staleness watches (every cycle, armed or not; idempotent).
    /// リンク・誘導の鮮度監視器へ観測を与える（ARM 中か否かに関わらず毎周期。冪等）。
    void observeLinks(const StateEstimate& state, const CommandSetpoint& setpoint) override;

    void reset() override;
    void onModeChange(FlightMode new_mode) override;
    void onLanding() override;
    void onTakeoff() override;
    void onTakeoffComplete() override;
    bool isTakeoffComplete() const override { return takeoff_reached_; }
    float verticalVelocityUp() const override { return vertical_velocity_.velocityUp(); }
    float blindThrustRatio() const override { return blind_descent_.thrustRatio(); }
    float verticalRiseM() const override { return vertical_velocity_.riseM(); }
    bool positionHoldTarget(float& north_m, float& east_m) const override;
    void setGuidanceTarget(const GuidanceTarget& target,
                           const CommandSetpoint& current_sticks) override;
    bool isGuidanceActive() const override { return guidance_active_; }
    void startExcitation(const SysidCommand& cmd) override;
    void startThrustExcitation(const ThrustExcitationCommand& command) override;
    void fillDiagnostics(ControllerStatus& status) const override;

    // Flip maneuver (docs/plans/flip-maneuver-plan.md §4.1) / 宙返りマニューバ
    void onFlip(FlipDirection dir) override;
    void onFlipComplete() override;
    bool isFlipReady(FlipBlockReason& reason) const override;
    bool isFlipActive() const override { return flip_.active(); }
    FlipPhase flipPhase() const override { return flip_.phase(); }
    float flipRotationRad() const override { return flip_.rotationAngleRad(); }
    bool isFlipDone(FlipResult& result) const override { return flip_.done(result); }

    /// One-shot fetch of a completed stepped-sine point (autotune). Returns
    /// true once per completed excitation; the TASK layer publishes it (core
    /// components must not touch topics — they also build in the smoke tests
    /// without FreeRTOS).
    /// 完了したステップドサイン点の一回限り取得（自動チューン）。励振完了ごとに
    /// 一度だけ true。publish は「タスク層」が行う（コア部品はトピックに触れない —
    /// FreeRTOS なしの smoke テストでもビルドされるため）。
    bool fetchSysidResult(SysidFreqResult& out);
    void reloadParams() override;

private:
    /// Load PID gains from parameter system / パラメータからゲインを読み込み
    void loadParams();

    /// Schedule alt_vel_.ti by vertical phase (INV-1: vertical channel only).
    /// Called from loadParams() and every phase_ transition handler so ti never
    /// desyncs from phase_, even across a mid-flight param reload.
    /// フェーズ別に alt_vel_.ti を設定（INV-1: 鉛直チャネルのみ）。loadParams() と
    /// 全ての phase_ 遷移ハンドラから呼び、飛行中の param 再読込でも ti が phase_ と
    /// ずれないようにする。
    void applyAltVelTiForPhase();

    /// Hold (or release) the attitude and rate integrators for the current phase:
    /// held while Grounded. Called once per compute() cycle.
    /// 現在のフェーズに応じて姿勢・レート積分器を保持（または解放）する: Grounded では保持。
    /// compute() の毎周期に1回呼ぶ。
    void loadBlindDescentParams();   // ToF-silent descent settings / ToF なしの降下の設定
    void applyGroundIntegratorHold();
    float stickClimbRate(float throttle_axis) const;                      // climb rate the throttle stick commands / スロットルスティックが指令する上昇率
    float altitudeHoldClimbRate(float throttle_axis, float altitude);   // stick / rc-guidance climb rate, limited at the altitude ceiling / スティック・rc 誘導の上昇率（高度上限で制限）
    float limitClimbAboveCeiling(float velocity_setpoint, float altitude);   // no climb command above the ceiling + margin; the target returns to the ceiling / 上限 + 余裕を超えたら上昇の指令を出さず、目標を上限へ戻す
    float ceilingBrakeClimbRate(const StateEstimate& state, float eskf_climb_rate) const;   // climb rate the ceiling brake judges (integral only where the ESKF cannot be believed) / 天井ブレーキが判定する上昇率（ESKF を信用できない場面だけ積分）
    float brakeAboveCeiling(float thrust, float altitude, float climb_rate) const;   // thrust at most kAltitudeCeilingBrakeFrac x support while the craft would stop above the ceiling + margin / 上限 + 余裕より上で止まる見込みなら推力を支持推力の kAltitudeCeilingBrakeFrac 倍以下に
    float takeoffClimbRate(float eskf_climb_rate) const;   // climb rate of the auto-takeoff velocity loop: the ESKF's plus the excess climb that only the accelerometer integral shows / 自動離陸の速度ループの上昇率: ESKF の値に、加速度積分だけが示す超過分の上昇を足したもの
    bool  restingOnGround(float thrust) const;   // Grounded phase and a thrust below kVerticalVelocityRestThrustFrac x hover / Grounded フェーズかつ推力が hover の kVerticalVelocityRestThrustFrac 倍未満
    float supportReferenceThrust() const;   // the thrust that holds the craft (support calibration, early estimate, lowered hover estimate) / 機体を支える推力（支持推力の較正、早い推定、低くしたホバー推力の見積もり）

    /// POS_HOLD cascade: position/velocity error → tilt setpoints (roll/pitch).
    /// Writes roll_sp/pitch_sp [rad], overriding the stick values in the caller.
    /// Roll/pitch sticks REPOSITION the hold point (deflect to move, release to hold): a
    /// deflected stick commands a horizontal velocity; releasing it re-captures the
    /// current position as the new hold target.
    /// POS_HOLD カスケード: 位置/速度誤差 → 傾き指令（roll/pitch）。roll_sp/pitch_sp[rad]
    /// を書き込み、呼び出し側のスティック値を上書きする。roll/pitch スティックは保持点を
    /// 「再配置」する（倒して動かし、離して保持）: 倒すと水平速度を指令、離すと現在位置を
    /// 新しい保持目標として再捕捉する。
    void computePositionHold(const StateEstimate& state, const CommandSetpoint& setpoint,
                             float yaw, float dt, float& roll_sp, float& pitch_sp);

    // Shortest-path heading-rate P law (target - current, wrapped to
    // [-pi,pi], clamped to +-rate_max) — shared by the normal yaw-hold block,
    // the guidance position-mode (1) yaw seek, and the FLIP Boost/Recover
    // heading hold below, so all three read from ONE formula instead of three
    // near-identical copies.
    // 最短経路のヘディングレート P 則（target-current を [-pi,pi] に折返し、
    // ±rate_max にクランプ）— 通常のヘディングホールド、誘導位置モード(1)の
    // ヨーシーク、下のFLIP Boost/Recoverヘディングホールドの3箇所が、
    // ほぼ同一の3コピーでなく「1つの式」を共有する。
    float shortestPathYawRate(float target_yaw, float current_yaw,
                              float kp, float rate_max) const;

    FlightMode current_mode_ = FlightMode::STABILIZE;

    // Vertical flight phase. INV-1 (architecture.md): ALL phases share the ONE
    // attitude+rate pipeline in compute() — a phase may change ONLY the vertical
    // channel (thrust / climb / descent) and its own exit condition, never the
    // attitude law. There is deliberately NO separate per-phase control function.
    // The phase gates the vertical loop (raw throttle→thrust makes no sense in
    // ALT/POS, and Landing must descend regardless of mode):
    //   Grounded     — armed on the ground: thrust forced to ZERO (props stopped;
    //                  without this gate ALT_HOLD would command hover thrust at ARM);
    //                  attitude/rate PID integrators are HELD (floor-constrained windup,
    //                  applyGroundIntegratorHold(); ends at TakeoffComplete)
    //   TakeoffClimb — auto-takeoff (ControllerCmd::Takeoff): the altitude cascade
    //                  climbs toward takeoff_target_alt_ (0.5m), velocity-limited to
    //                  takeoff_climb_rate_. Attitude is the PILOT's (INV-2) — only the
    //                  vertical channel is automated. The cascade decelerates near the
    //                  target, so the craft CAPTURES it (no overshoot); isTakeoffComplete()
    //                  reports it and the state machine moves TAKEOFF→FLYING. The ToF
    //                  0.15m airborne edge is the ground flag's (not a takeoff trigger); the ESKF
    //                  vertical handoff (ImuTask) has its own lower height, kEstimatorReleaseHeightM.
    //   Airborne     — normal mode law. ALT_HOLD holds the target captured at takeoff,
    //                  or the current altitude on an in-flight switch into ALT/POS
    //                  (onModeChange). STABILIZE/ACRO ignore the phase (manual throttle).
    //   Landing      — autonomous landing (ControllerCmd::Landing): the vertical channel
    //                  descends at landing_descent_rate_ regardless of flight mode (a
    //                  comm-loss landing can start from ACRO/STABILIZE, which have no
    //                  altitude loop). Attitude stays the PILOT's WHILE THE LINK IS LIVE
    //                  (a pilot-commanded landing is steerable, INV-2; in POS_HOLD and above
    //                  the position hold owns roll/pitch down to kLandingPositionHoldCutoffM);
    //                  on a stale link (comm-loss failsafe, API-only flight) a stale stick is
    //                  never used: the hold runs with centred sticks, otherwise the single
    //                  level gate forces roll/pitch to zero (yaw always). Touchdown is detected by TakeoffLandingMgr
    //                  (INV-3), which drives LANDING → IDLE_GROUND → disarm.
    // 鉛直飛行フェーズ。INV-1: 全フェーズが compute() の単一姿勢+レートパイプラインを共有
    // し、フェーズが変えてよいのは鉛直チャネル（推力/上昇/降下）と自身の脱出条件のみ。姿勢則は
    // 変えない。フェーズ別の制御関数は意図的に持たない。フェーズは鉛直ループを判定する:
    //   Grounded     — 地上 ARM 中: 推力を強制ゼロ（プロペラ停止）。姿勢/レート PID の
    //                  積分器は保持（床拘束による巻き上がり防止、TakeoffComplete で終了）
    //   TakeoffClimb — 自動離陸: 高度カスケードが目標(0.5m)へ速度制限上昇。姿勢はパイロット
    //                  （INV-2, 鉛直のみ自動）。目標近傍で減速し捕捉、isTakeoffComplete() が報告。
    //   Airborne     — 通常のモード則（捕捉した目標 or 飛行中切替で現在高度を保持）。
    //   Landing      — 自動着陸: 鉛直チャネルが landing_descent_rate_ で降下（モード非依存=
    //                  ACRO/STABILIZE からの通信途絶着陸にも対応）。リンク生存中は姿勢は
    //                  パイロット（操縦可, INV-2。POS_HOLD 以上は打ち切り高度まで位置保持が
    //                  roll/pitch を持つ）、リンク途絶（パイロット不在、API だけの飛行）では古い
    //                  スティックを使わない: 保持は中立のスティックで動き、それ以外は単一の
    //                  水平判定で roll/pitch を 0 にする（yaw は常に 0）。接地は TakeoffLandingMgr が検出
    //                  （INV-3）し LANDING→IDLE_GROUND→disarm へ。
    enum class VerticalPhase : uint8_t { Grounded, TakeoffClimb, Airborne, Landing };
    VerticalPhase phase_ = VerticalPhase::Grounded;

    // Rate control PIDs (innermost loop) / レート制御PID（最内ループ）
    PID rate_roll_, rate_pitch_, rate_yaw_;

    // Attitude control PIDs (outer loop) / 姿勢制御PID（外ループ）
    PID att_roll_, att_pitch_;

    // Altitude control PIDs / 高度制御PID
    PID alt_pos_, alt_vel_;

    // Cached alt_vel_ integral times by vertical phase (param altitude.vel.ti /
    // .ti_hover). climb applies in TakeoffClimb/Landing/Grounded (bounds windup
    // and capture overshoot); hover applies only in Airborne (strong integral to
    // reject the low-freq battery-sag disturbance). applyAltVelTiForPhase() is the
    // single writer of alt_vel_.ti — see its definition in pid_controller.cpp.
    // @design architecture.md INV-1 — phase changes the vertical channel only [OK]
    // フェーズ別 alt_vel_ 積分時間キャッシュ（param altitude.vel.ti / .ti_hover）。
    // climb は TakeoffClimb/Landing/Grounded に適用（巻き上がり・捕捉オーバーシュート
    // 抑制）、hover は Airborne のみ（低周波の電池電圧低下外乱を除去する強い積分）。
    // alt_vel_.ti の唯一の書き手は applyAltVelTiForPhase()（定義は pid_controller.cpp）。
    float alt_vel_ti_climb_ = 2.5f;
    // Initial values only: loadParams() overwrites both from the table (altitude.vel.ti_hover
    // default 2.0, the counterpart of the merge-off ToF; see params.cpp).
    // 初期値のみ。loadParams() が table から両方を上書きする（altitude.vel.ti_hover の既定 2.0。
    // 併合なしの ToF と対。params.cpp 参照）。
    float alt_vel_ti_hover_ = 2.0f;

    // Position control PIDs / 位置制御PID
    PID pos_x_, pos_y_;
    PID vel_x_, vel_y_;

    // Constants / 定数
    float max_rate_       = 1.0f;    // [rad/s] ACRO stick → rate sp scale (same value as ROLL/PITCH_RATE_MAX of the flight-proven reference firmware)
    float max_yaw_rate_   = 5.0f;    // [rad/s] max yaw rate (same value as YAW_RATE_MAX of the flight-proven reference firmware)
    float max_angle_      = 0.5236f; // [rad] max tilt (30 deg)
    // Attitude-loop output limit: how hard the angle loop may command the rate
    // loop. Distinct from max_rate_ (the ACRO stick scale): a 30° tilt error with
    // kp=5 wants 2.6 rad/s, so clamping at the 1.0 rad/s stick scale would cripple
    // STABILIZE recovery. Same value as MAX_RATE_SETPOINT (3.0 rad/s) of the flight-proven reference firmware.
    // 姿勢ループ出力上限: 角度ループがレートループに指令できる上限。max_rate_
    // （ACRO スティックスケール）とは別物 — 30° 誤差×kp=5 は 2.6 rad/s を要求するため
    // 1.0 rad/s で切ると STABILIZE の復元が利かない。飛行実績のある別ファームの
    // MAX_RATE_SETPOINT = 3.0 rad/s と同じ値。
    float max_att_rate_sp_ = 3.0f;   // [rad/s] attitude-loop output limit
    // Thrust output is PHYSICAL total thrust [N]: the B^-1 mixer (actuator.cpp)
    // allocates it across the motors and converts to duty via the motor curve.
    // max_thrust_ = 4 × max-per-motor (0.168 N) = 0.672 N (T/W ≈ 1.85).
    // hover_thrust_ = mg × 1.12: the 1.12 is the FLIGHT-MEASURED correction of the flight-proven reference firmware
    // correction (HOVER_THRUST_CORRECTION, stable 1.11–1.13 across logs) — the
    // motor curve over-promises thrust by ~12% on real hardware, and both
    // firmwares share that curve. In SILS the plant inverts the curve exactly, so
    // the +12% bias is absorbed by the velocity-loop integrator (within its
    // ±0.15 N limit).
    // スラスト出力は物理の総推力 [N]: B^-1 ミキサーが各モータに配分しモータ曲線で duty に。
    // max_thrust_ = 4×最大/モータ(0.168N) = 0.672N（T/W≈1.85）。
    // hover_thrust_ = mg×1.12: 1.12 は飛行実績のある別ファームの「飛行実測」補正
    // （HOVER_THRUST_CORRECTION、ログ全体で 1.11–1.13 と安定）— モータ曲線は実機で
    // 推力を約12%過大に見積もり、曲線は両ファーム共通。SILS ではプラントが曲線を厳密に
    // 逆変換するため +12% の偏りは速度ループ積分（±0.15N 上限内）が吸収する。
    float max_thrust_     = 0.672f;  // [N] total (4 × 0.168 N per motor)
    float hover_thrust_   = 0.407f;  // [N] mg × 1.12 = 0.037·9.80665·1.12
    // ALT_HOLD manual stick rates (param altitude.climb_rate / .descent_rate, separately
    // tunable). Throttle stick is spring-centred (centre=hold); up commands a climb up to
    // max_climb_rate_, down a descent up to max_descent_rate_. Distinct from the AUTO rates
    // (takeoff_climb_rate_ / landing_descent_rate_). Same values as MAX_CLIMB/DESCENT_RATE of the flight-proven reference firmware.
    // ALT_HOLD の手動スティック速度（param altitude.climb_rate / .descent_rate、別々に調整可）。
    // スロットルはバネ中央（中央=ホールド）、上=max_climb_rate_ まで上昇・下=max_descent_rate_
    // まで降下。自動レート（takeoff_climb_rate_ / landing_descent_rate_）とは別物。
    float max_climb_rate_   = 0.5f;  // [m/s] up   (= MAX_CLIMB_RATE / ALT_OUTPUT_MAX of the reference firmware)
    float max_descent_rate_ = 0.5f;  // [m/s] down (= MAX_DESCENT_RATE of the reference firmware)
    // Vertical-velocity-loop output limit [N]. VEL_OUTPUT_MAX of the flight-proven reference firmware:
    // the proven alt gains were tuned against this saturation, and it also bounds
    // how far the hover-thrust bias can pull the integrator.
    // 鉛直速度ループ出力上限 [N]。飛行実績のある別ファームの VEL_OUTPUT_MAX。実績高度ゲインは
    // この飽和と組で調整されており、ホバー推力偏りによる積分の引き込みも抑える。
    float max_thrust_correction_ = 0.15f;  // [N] (= VEL_OUTPUT_MAX of the reference firmware)
    float stick_deadzone_ = 0.1f;
    float alt_setpoint_   = 0;       // [m] captured altitude (ALT_HOLD target)
    bool  capture_alt_    = false;   // capture alt_setpoint on the next ALT_HOLD compute

    // Throttle re-center gate. After an (auto-)takeoff or an
    // in-flight switch INTO ALT/POS, the throttle stick may rest off-center; treating
    // it immediately as a climb/descend command would jump the altitude. The gate
    // stays CLOSED (throttle ignored for altitude) until the stick is first seen within
    // the center deadzone, then OPENS so the stick commands climb/descent normally.
    // Closed by onTakeoff (Case A: ground ARM) and onModeChange into ALT/POS (Case B:
    // in-flight switch) and reset(). RC-only: guidance/API drives altitude via the
    // walking setpoint, not the throttle path, so the gate never blocks an API flight.
    // No timeout — re-centering the throttle is the pilot's natural next action.
    // スロットル再センターロック。（自動）離陸後や飛行中の ALT/POS
    // 進入直後はスロットルが中央から外れていることがあり、それを即座に上昇/下降指令と
    // みなすと高度がジャンプする。ロックはスティックが初めて中央デッドゾーン内に入るまで
    // 「掛かった」状態（高度に対しスロットル無視）で、中央に戻ると「解除」されて通常どおり上昇/下降を指令する。
    // onTakeoff（Case A: 地上 ARM）・ALT/POS への onModeChange（Case B: 飛行中切替）・
    // reset() でロックを掛ける。RC 限定: 誘導/API は歩く設定点で高度を動かしスロットル経路を使わない
    // ため、API 飛行をロックが妨げることはない。タイムアウトなし — スロットルを中央へ戻すのは
    // パイロットの自然な次動作。
    bool  throttle_recentered_ = false;
    float gravity_        = math::kGravity;  // [m/s²] accel→tilt mapping in POS_HOLD (SSOT: sf::math)
    float max_pos_tilt_   = 0.1745f; // [rad] POS_HOLD tilt limit (10 deg; matches the
                                     // proven firmware/vehicle margin so altitude holds
                                     // without 1/cosθ thrust compensation, and the small
                                     // tilt keeps |a|≈g so accel-attitude stays valid)
    float pos_setpoint_x_ = 0;       // [m] captured position N (POS_HOLD target, NED)
    float pos_setpoint_y_ = 0;       // [m] captured position E (POS_HOLD target, NED)
    bool  capture_pos_    = false;   // capture pos_setpoint on the next POS_HOLD compute

    // POS_HOLD stick repositioning (deflect to move, release to hold). A deflected roll/pitch
    // stick commands a horizontal velocity (body frame) into the velocity loop instead
    // of the position-hold output; releasing the stick re-captures the current position
    // as the new hold target, so the craft stops where the pilot let go. Velocity scale
    // is param position.stick_vel. Sticks are deadbanded upstream (command.cpp), so a
    // centred stick reads exactly 0 = "hold". reposition_active_ tracks the moving state
    // so the falling edge (stick → neutral) triggers the re-capture.
    // POS_HOLD スティック再配置（倒して動かし、離して保持）。roll/pitch スティックを倒すと
    // 位置保持出力でなく水平速度（機体座標）を速度ループに指令し、離すと現在位置を新しい
    // 保持目標として再捕捉する → パイロットが離した位置で止まる。速度スケールは param
    // position.stick_vel。スティックは上流（command.cpp）で不感帯処理済ゆえ中央は厳密に
    // 0 =「保持」。reposition_active_ は移動状態を追跡し、立下りエッジ（中立復帰）で再捕捉する。
    float stick_reposition_vel_ = 0.4f;  // [m/s] max stick reposition speed (param position.stick_vel)
    bool  reposition_active_    = false; // pilot is repositioning via stick

    // Guidance (Tello-style API / future Navigator, R11). While active the
    // POS_HOLD setpoints WALK toward guide_pos_ at guide_speed_ (the cascade
    // tracks the walking setpoint — same proven loops, just a moving target),
    // the altitude target follows guide_pos_[2], and yaw turns to guide_yaw_
    // with a rate-limited P loop. Pilot stick MOVEMENT (departure from the
    // snapshot taken when the target was set) cancels guidance instantly.
    // 誘導（Tello 風 API / 将来の Navigator, R11）。アクティブ中は POS_HOLD の設定点が
    // guide_pos_ へ guide_speed_ で「歩き」（カスケードは歩く設定点を追従 — 実績ループ
    // のまま目標だけ動く）、高度目標は guide_pos_[2] に従い、yaw はレート制限付き P で
    // guide_yaw_ に向く。スティックの「動き」（目標設定時のスナップショットからの逸脱）
    // で誘導は即時解除される。
    // Rate-loop sysid excitation (see IController::startExcitation). The signal
    // adds to ONE axis' rate setpoint; everything else flies normally. Safety:
    // amplitude clamped to ±1.5 rad/s, duration to 10 s, active only Airborne,
    // killed by reset()/mode change/landing.
    // レートループ同定励振。1軸のレート目標にのみ加算し、他は通常飛行。安全:
    // 振幅±1.5 rad/s・時間10 s にクランプ、Airborne 中のみ、reset()/モード切替/
    // 着陸で停止。
    bool    excite_active_   = false;
    uint8_t excite_axis_     = 0;
    uint8_t excite_waveform_ = 0;
    float   excite_amp_      = 0;      // [rad/s]
    float   excite_dur_      = 0;      // [s]
    float   excite_t_        = 0;      // [s] elapsed / 経過
    // Stepped-sine (waveform=2, autotune) state: excitation phase, settle gate
    // and the I/Q correlation sums of (u = actual axis torque, y = gyro).
    // ステップドサイン（waveform=2, 自動チューン）状態: 励振位相・整定判定・
    // （u=実トルク, y=ジャイロ）の I/Q 相関和。
    float   excite_freq_     = 0;      // [Hz]
    float   excite_phase_    = 0;      // [rad] accumulated / 積算位相
    float   excite_settle_s_ = 0;      // [s] transient to skip / 捨てる整定時間
    float   iq_ur_ = 0, iq_ui_ = 0, iq_yr_ = 0, iq_yi_ = 0;
    uint32_t iq_n_ = 0;
    // Coherence/SNR gate: accumulate the gyro I/Q at an OFF-tone (a nearby UNexcited
    // frequency) to measure the disturbance/noise FLOOR, and a slow running mean of the
    // rate to DETREND the near-DC disturbance (CW/CCW trim) before the lock-in. The
    // per-point coh = on/(on+off) then down-weights disturbed frequencies in the fit.
    // コヒーレンス/SNR判定: オフ周波数点(非励振の近傍周波数)でジャイロI/Qを積算し雑音床を測る＋レートの
    // 遅い走査平均で近DC外乱(CW/CCWトリム)を除トレンドしてからロックインする。
    float   excite_phase_off_ = 0;     // [rad] off-tone phase / オフ周波数点位相
    float   iq_yr_off_ = 0, iq_yi_off_ = 0;   // off-tone gyro I/Q (noise floor)
    float   y_dc_ = 0;                  // slow running mean of the rate (detrend) / レートの遅い平均
    uint32_t sysid_seq_ = 0;           // result sequence / 結果シーケンス
    SysidFreqResult sysid_pending_{};  // completed point awaiting fetch / 取得待ちの完了点
    bool     sysid_pending_valid_ = false;
    // Thrust excitation (see IController::startThrustExcitation and thrust_excitation.hpp). The request is latched here and
    // judged in the next compute(), where the state estimate and the setpoint are at hand; the signal is added to the total
    // thrust at the end of compute() (output.thrust), after the hover thrust, the correction, the DOB and the clamps.
    // 推力励振（IController::startThrustExcitation と thrust_excitation.hpp 参照）。要求はここで保持し、状態推定と設定点が
    // 手元にある次の compute() で判断する。信号は compute() の最後（output.thrust）、ホバー推力・補正・DOB・クランプの後で総推力へ足す。
    ThrustExcitation thrust_excitation_;
    ThrustExcitationCommand thrust_excitation_pending_command_{};
    bool     thrust_excitation_pending_ = false;      // a request waits for the next compute() / 要求が次の compute() を待っている
    uint32_t thrust_excitation_ack_ = 0;              // sequence of the last request seen / 最後に見た要求の通し番号
    float    thrust_excitation_sticks_[4] = {};       // stick snapshot at the request: roll, pitch, yaw, throttle axis / 要求のときのスティック
    // Control references mirrored for the 50 Hz log (see fillDiagnostics): the velocity command of the altitude loop and the
    // stick / rc climb-rate command of this cycle.
    // 50 Hz の記録のために写す制御目標（fillDiagnostics 参照）: 高さのループの速度指令と、この周期のスティック・rc の上昇率の指令。
    float    reference_velocity_command_ = 0.0f;      // [m/s]
    float    reference_climb_rate_command_ = 0.0f;    // [m/s]
    float runThrustExcitation(const StateEstimate& state, const CommandSetpoint& setpoint, const math::Vec3& euler);   // judge a latched request and step the excitation / 保持した要求を判断し、励振を 1 歩進める
    ThrustExcitationFacts buildThrustExcitationFacts(const StateEstimate& state, const CommandSetpoint& setpoint,
                                                     const math::Vec3& euler) const;   // the facts the judgement reads / 判断が読む事実
    bool guidanceStill(const StateEstimate& state) const;   // no guidance, or one that has arrived and is not moving the craft / 誘導なし、または着いていて機体を動かしていない
    bool sticksMovedSinceRequest(const CommandSetpoint& setpoint) const;   // any stick left its snapshot by more than stick_move_cancel_ / スティックがスナップショットから stick_move_cancel_ を超えて動いた
    float addExcitation(float thrust, float excitation) const;   // thrust + excitation clamped to the physical range; thrust itself when the excitation is 0 / 物理範囲にクランプした thrust + 励振。励振が 0 なら thrust そのもの
    static constexpr float kExciteAmpMax = 1.5f;   // [rad/s]
    static constexpr float kExciteDurMax = 10.0f;  // [s]
    static constexpr float kChirpF0      = 1.0f;   // [Hz] chirp start
    static constexpr float kChirpF1      = 25.0f;  // [Hz] chirp end
    static constexpr float kDoubletHalfS = 0.3f;   // [s] doublet half period

    bool  guidance_active_   = false;

    /// True only while guidance really drives the yaw rate: the guidance block in compute()
    /// runs in POS_HOLD and above, in the Airborne vertical phase. The heading hold must be
    /// skipped under exactly this condition and no other. `guidance_active_` alone is not
    /// enough: it stays set through TakeoffClimb and LANDING, where the guidance block does
    /// not run, so a yaw-stick offset would become the yaw-rate setpoint (2026-11-22 flight).
    /// @design detailed_design.md §4 — heading hold through LANDING (INV-2, §3 note 6, §3.1 sequence default row)   [OK]
    /// guidance がヨー角速度を実際に駆動しているときだけ真。compute() の guidance ブロックは
    /// POS_HOLD 以上かつ Airborne でだけ動く。ヘディングホールドを止めるのはこの条件だけ。
    /// `guidance_active_` だけでは足りない: TakeoffClimb と LANDING でも立ったままで、そこでは
    /// guidance ブロックが動かないため、ヨースティックのずれが角速度の目標になる（2026-11-22 の飛行）。
    bool guidanceOwnsYaw() const
    {
        return guidance_active_ && current_mode_ >= FlightMode::POS_HOLD &&
               phase_ == VerticalPhase::Airborne;
    }
    uint8_t guide_mode_      = 0;          // 1=position seek, 2=velocity(rc), 3=trajectory / 1=位置シーク,2=速度,3=軌道
    // Trajectory guidance (mode 3) and the feedforward it gives the POS_HOLD / altitude loops in this cycle (all 0 in
    // every other case, so the loops are unchanged bit for bit).
    // 軌道の誘導（mode 3）と、この周期に POS_HOLD・高度のループへ与えるフィードフォワード（それ以外では全て 0 で、
    // ループはビット単位で変わらない）。
    TrajectoryGuidance trajectory_;
    TrajectoryPoint    feedforward_{};     // only velocity and acceleration are used / 速度と加速度だけを使う
    bool setTrajectoryTarget(const GuidanceTarget& target, const CommandSetpoint& current_sticks);
    void followTrajectory(uint32_t now_us);   // setpoints + feedforward of this cycle, or release when stale / この周期の設定点とフィードフォワード。途絶なら手を離す
    void snapshotSticks(const CommandSetpoint& current_sticks);
    void endGuidanceAndHold();
    float guide_pos_[3]      = {0, 0, 0};  // [m] NED target (mode 1) / NED 目標
    float guide_yaw_         = 0;          // [rad] target yaw (mode 1) / 目標ヨー
    float guide_speed_       = 0.3f;       // [m/s] setpoint walk speed (mode 1) / 設定点速度
    // Velocity command (mode 2 — Tello `rc`). Body frame: x fwd, y right, z up;
    // yaw cw+. Injected into the SAME reposition path the pilot sticks use
    // (computePositionHold) and the ALT_HOLD climb-rate path — no parallel law (INV-1).
    // guide_stamp_ is the last rc timestamp; if it goes stale (>kLandingLinkStaleUs)
    // the velocities decay to 0 so a stopped client cannot run away (R16).
    // 速度指令（mode 2 — Tello `rc`）。機体系 x前/y右/z上, yaw cw+。パイロットスティックと
    // 同じ再配置経路（computePositionHold）＋ALT_HOLD 上昇率経路に注入 — 並列制御則なし（INV-1）。
    // guide_stamp_ は最終 rc 時刻。古く（>kLandingLinkStaleUs）なれば速度を 0 に減衰し意図しない加速を防止（R16）。
    float guide_vx_          = 0;          // [m/s] body forward (mode 2) / 機体前後
    float guide_vy_          = 0;          // [m/s] body right   (mode 2) / 機体左右
    float guide_vz_          = 0;          // [m/s] climb rate up+ (mode 2) / 上昇率
    float guide_vyaw_        = 0;          // [rad/s] yaw rate cw+ (mode 2) / ヨーレート
    uint32_t guide_stamp_    = 0;          // [us] last velocity-target stamp / 最終速度目標時刻
    SilenceWatch guide_watch_;             // time since guide_stamp_ changed / 時刻印の更新からの経過
    SilenceWatch link_watch_;              // time since the setpoint stamp changed / setpoint 時刻印の更新からの経過
    float stick_snapshot_[4] = {0, 0, 0, 0};  // r,p,y,thr at engage / 設定時スティック
    float guide_yaw_kp_      = sf::limits::kGuidanceYawKpPerSec;       // [1/s] yaw P gain / ヨー P ゲイン
    float guide_yaw_rate_max_ = sf::limits::kGuidanceYawRateMaxRadPerSec;      // [rad/s] yaw turn rate limit / ヨー回頭率上限
    float stick_move_cancel_ = 0.15f;      // stick departure to cancel / 解除閾値
    float max_pos_vel_    = 1.0f;    // [m/s] POS_HOLD horizontal velocity setpoint limit

    // Heading hold (STABILIZE and above). While the yaw stick is neutral, hold
    // the heading captured at stick release with a rate-limited P loop on the
    // estimator yaw (= bias-corrected gyro integral — no magnetometer needed).
    // Rationale: the rate loop nulls yaw RATE, not angle, so a yaw disturbance
    // torque random-walks the heading between pilot corrections. Flight-log
    // replay (kp=3): hands-off heading excursion 12.3°→5.7° mean,
    // and the heading RETURNS to target instead of drifting. Pilot yaw input
    // wins instantly; guidance owns yaw in API flights; kp=0 disables.
    // ヘディングホールド（STABILIZE 以上）。ヨースティック中立の間、離した瞬間に捕捉
    // した方位を推定ヨー角（=バイアス補正済みジャイロ積分 — 地磁気不要）のレート制限
    // 付き P ループで保持する。理由: レートループはヨー「角速度」しか戻さないため、
    // ヨー外乱トルクで方位は操縦修正の合間にランダムウォークする。フライトログ再生
    // （kp=3）: 手放し方位ずれ平均 12.3°→5.7°、かつ方位は流れず目標へ
    // 戻る。パイロットのヨー入力が常に優先。API 飛行では誘導がヨーを所有。kp=0 で無効。
    bool  yaw_hold_active_ = false;
    float yaw_hold_target_ = 0;        // [rad] captured heading / 捕捉方位
    float yaw_hold_kp_     = 3.0f;     // [1/s] P gain (param attitude.yawhold.kp)
    float yaw_hold_rate_max_ = 2.0f;   // [rad/s] correction rate limit (param attitude.yawhold.rate_max)
    // Engage gates: the stick deadband mirrors guidance's cancel threshold scale,
    // and the throttle floor keeps the hold OFF on the ground in STABILIZE
    // (ALT_HOLD+ gates on phase_ == Airborne instead — throttle is a climb
    // command there, not thrust).
    // 係合判定: スティック不感帯と、STABILIZE で地上では保持しないためのスロットル
    // 床値（ALT_HOLD 以上は phase_ == Airborne で判定 — そこではスロットルは上昇
    // 指令であり推力ではない）。
    static constexpr float kYawHoldStickDeadband = 0.03f;
    static constexpr float kYawHoldThrottleFloor = 0.25f;

    // Attitude trim (equilibrium tilt) applied to the angle-loop SETPOINT at the
    // attitude confluence — one injection for every mode (STABILIZE / ALT_HOLD /
    // POS_HOLD / Landing), after the POS_HOLD override and the Landing level gate.
    // The angle loop drives the craft to this tilt, cancelling steady horizontal
    // drift (CG offset / sensor-level bias) with no extra thrust. Flight-identified
    // (sf trim analyze); the true equilibrium tilt is unknowable on the ground.
    // 姿勢トリム（平衡傾き）。姿勢合流点で角度ループの「目標」に加算 — 全モード
    // （STABILIZE / ALT_HOLD / POS_HOLD / Landing）で1点、POS_HOLD 上書きと Landing
    // 水平判定の後。角度ループが機体をこの傾きへ駆動し、CG オフセットやセンサ水平
    // バイアス由来の定常水平ドリフトを推力を余分に食わず打ち消す。飛行で同定（sf trim
    // analyze）— 真の平衡傾きは地上では判別できない。
    float roll_trim_  = 0.0f;  // [rad] roll equilibrium tilt (param attitude.roll.trim)
    float pitch_trim_ = 0.0f;  // [rad] pitch equilibrium tilt (param attitude.pitch.trim)

    // --- Always-on onboard trim learning (hover-gated) ---
    // Slowly drives roll_trim_/pitch_trim_ to cancel steady horizontal drift while
    // hovering, so the pilot need not run sf trim analyze by hand. StateEstimate has
    // NO acceleration state, so the observation is the ESKF velocity differentiated to
    // a body-frame accel and EMA-smoothed; integrated with time constant kTrimLearnTau;
    // clamped to kTrimMax (= the param range); persisted to NVS on the landing edge.
    // See learnTrim(). Signs match sf trim analyze (SILS-verified).
    // 常時オンボード・トリム学習（ホバー限定）。ホバー中に roll_trim_/pitch_trim_ を
    // ゆっくり動かし定常水平ドリフトを打ち消す（手動 sf trim analyze 不要）。StateEstimate
    // に加速度状態が無いので、観測は ESKF 速度の微分による機体加速度を EMA 平滑、時定数
    // kTrimLearnTau で積分、kTrimMax（=param 範囲）にクランプ、着陸エッジで NVS 保存。
    // learnTrim() 参照。符号は sf trim analyze（SILS 検証済み）と一致。
    static constexpr float kTrimMax            = 0.1f;   // [rad] trim clamp (= param range)
    static constexpr float kTrimLearnTau       = 20.0f;  // [s] learning time constant
    static constexpr float kTrimLearnAccelHz   = 0.3f;   // [Hz] accel EMA cutoff (rejects ~99% of the 400Hz differentiation noise, passes <0.1Hz drift)
    static constexpr float kTrimLearnStickDead = 0.08f;  // [-] roll/pitch neutral band
    bool  trim_learn_enable_ = true;             // param attitude.trim.learn (0 = off, manual only)
    bool  trim_learn_init_   = false;            // first-hover-sample guard
    float trim_vel_prev_[2]  = {0.0f, 0.0f};     // [m/s] prev NED horiz velocity (N,E)
    float trim_accel_lpf_[2] = {0.0f, 0.0f};     // [m/s^2] EMA body accel (fwd,right)
    VerticalPhase trim_prev_phase_ = VerticalPhase::Grounded;  // landing-edge detect
    void learnTrim(const StateEstimate& state, const CommandSetpoint& setpoint,
                   float yaw, float dt);

    // --- Always-on onboard hover-thrust learning (steady-hover-gated) ---
    // Robustness to thrust variation (motor wear over flight time, battery sag): hover
    // thrust is otherwise a FIXED feed-forward (mg·corr) and only the bounded velocity-loop
    // correction (±max_thrust_correction_) adapts, so a motor that weakens beyond the
    // correction's reach makes the craft sink / under-climb — then hover.thrust_corr must be
    // hand-tuned per flight (a band-aid). This learner slowly transfers the STEADY velocity-
    // loop output into hover_thrust_, so the feed-forward tracks the TRUE hover thrust and
    // the correction re-centres (full ±limit authority restored for climb/disturbance). The
    // vertical analogue of learnTrim() — a "hover thrust estimator" (cf. PX4/ArduPilot).
    // Persisted to hover.thrust_corr on the landing edge, so degradation self-compensates
    // across flights WITHOUT per-flight tuning. See learnHoverThrust().
    // 常時オンボード・ホバー推力学習（定常ホバー限定）。推力変動（飛行時間によるモータ劣化・
    // 電圧低下）へのロバスト化: ホバー推力は固定FF（mg·corr）で適応するのは制限付き補正
    // （±max_thrust_correction_）のみゆえ、補正の届く範囲を超えてモータが弱ると機体が沈む／
    // 上昇不足（→ hover.thrust_corr のフライト毎手調整＝場当たり）。本学習は定常ホバーの速度
    // ループ定常出力をゆっくり hover_thrust_ に移し、FF を真のホバー推力へ追従させ補正を
    // 中心化（離陸／外乱に ±上限の全権限が復活）。learnTrim() の鉛直版（"hover thrust
    // estimator"）。着陸エッジで hover.thrust_corr に保存し、劣化を手調整なしで自己補償。
    // @design architecture.md INV-1 — vertical channel only; one pipeline  [OK]
    static constexpr float kMassG            = 0.037f * 9.80665f;  // mg [N]
    static constexpr float kHoverLearnTau    = 20.0f;   // [s] learning time constant
    static constexpr float kHoverLearnVzDead = 0.30f;   // [m/s] reject only FAST transients; the slow tau averages the bob, and a gentle sink (FF too low) MUST be learnable
    static constexpr float kHoverCorrMin     = 0.5f;    // hover.thrust_corr clamp (= params.cpp range)
    static constexpr float kHoverCorrMax     = 2.0f;
    bool  hover_learn_enable_ = true;            // param hover.thrust.learn (0 = off, manual corr only)
    VerticalPhase hover_prev_phase_ = VerticalPhase::Grounded;  // landing-edge detect for NVS persist
    void learnHoverThrust(float thrust_correction, float vz_up, float climb_rate_sp, float dt);
    void persistHoverThrust();   // NVS save on the landing edge (called every cycle)

    // --- Acceleration-based disturbance observer (DOB) for the altitude vel
    // loop (opt-in, param altitude.dob.fc = 0 disables it — default OFF). ---
    // Design: analysis/scripts/alt_dob_design/README.md §5 (flight-log-driven
    // closed-loop replay). Compares a nominal actuation
    // model (pure delay + 1st-order lag) driven by the PAST thrust command
    // against the measured vertical specific force; the residual (external
    // disturbance the model does not explain) passes through a 2nd-order
    // Butterworth low-pass (Q, tunable fc) then a fixed 0.03 Hz high-pass
    // (washout) that hands DC ownership back to the vel-loop integrator and
    // the hover-thrust learner (band separation — see README §3). Airborne
    // only (INV-1: a phase may change only the vertical channel); see
    // computeDobCorrection() / resetDobStates() in pid_controller.cpp.
    // --- 高度速度ループ用の加速度ベース外乱オブザーバ（DOB, opt-in, param
    // altitude.dob.fc=0 で無効=既定OFF）。---
    // 設計: analysis/scripts/alt_dob_design/README.md §5（フライトログ駆動の
    // 閉ループ再生）。過去の推力指令で駆動したノミナルアクチュエーション
    // モデル（純遅れ+1次遅れ）と実測鉛直の加速度計測定値を比較し、残差（モデルで説明できない
    // 外乱）を2次バターワースLPF（Q, 調整可fc）→固定0.03Hz HP（ウォッシュアウト、
    // DC所有権を速度ループ積分器＋ホバー推力学習へ残す＝帯域分離。README §3）に
    // 通す。Airborne限定（INV-1: フェーズが変えてよいのは鉛直チャネルのみ）。
    // pid_controller.cpp の computeDobCorrection() / resetDobStates() 参照。
    static constexpr float kDobWashoutHz   = 0.03f;    // [Hz] washout HP cutoff (fixed, not tunable)
    static constexpr float kDobClampN      = 0.10f;    // [N] d_hat safety clamp
    static constexpr float kDobModelDelayS = 0.0624f;  // [s] nominal pure delay L (flight-measured, README §2)
    static constexpr float kDobModelLagS   = 0.02f;    // [s] nominal 1st-order lag T (motor time constant)
    // Nominal control rate for filter-coefficient discretization. ControlTask
    // runs IMU-synced at 400 Hz with small dt jitter, so the Q/washout
    // coefficients are computed ONCE from this nominal rate (loadParams()) —
    // NOT re-derived from the per-cycle dt. The per-cycle dt still drives the
    // 1st-order actuation MODEL update (a continuous-time formula, exact for
    // any dt), which is a different quantity from the fixed-rate Q/washout.
    // フィルタ係数離散化用のノミナル制御レート。ControlTask はIMU同期400Hzで
    // dtジッタが小さいため、Q/ウォッシュアウト係数はこのノミナルレートから
    // loadParams() で一度だけ計算する — 毎サイクルのdtからは再計算しない。
    // 毎サイクルのdtが動かすのは1次遅れアクチュエーションモデルの更新のみ
    // （連続時間式で任意dtに厳密、固定レートのQ/ウォッシュアウトとは別物）。
    static constexpr float kDobRateHz = 400.0f;   // [Hz]
    static constexpr int   kDobDelaySamples =
        static_cast<int>(kDobModelDelayS * kDobRateHz + 0.5f);  // round() → 25 samples
    static constexpr float kDobFcMin = 0.2f;   // [Hz] sim-validated opt-in range floor
    static constexpr float kDobFcMax = 5.0f;   // [Hz] sim-validated opt-in range ceiling
    // Specific-force plausibility floor: in-flight f_up sits near +g (≈9.8 m/s²);
    // below this the measurement is missing (estimator without specific_force
    // support publishes zeros) or a free-fall-class transient — either way, do
    // not feed it to the filters (see the guard in computeDobCorrection()).
    // 加速度計の測定値の妥当性下限: 飛行中の f_up は +g（≈9.8 m/s²）近傍。これ未満は計測
    // 欠如（specific_force 非対応の推定器はゼロを出す）か自由落下級の過渡 —
    // いずれもフィルタへ入れない（computeDobCorrection() のガード参照）。
    static constexpr float kDobMinFupMs2 = 2.0f;   // [m/s²]
    // Airframe mass, derived from kMassG (SSOT above) so the DOB does not
    // introduce a second copy of the 0.037 kg magic number.
    // 機体質量。上の kMassG（SSOT）から導出し、0.037kg のマジックナンバーを
    // 二重管理しない。
    static constexpr float kMassKg = kMassG / math::kGravity;
    // Washout coefficient (1st-order HP, backward-difference/DC-blocker form),
    // fixed at compile time from kDobWashoutHz and the nominal kDobRateHz.
    // ウォッシュアウト係数（1次HP, 後退差分/DCブロッカー形）。kDobWashoutHz と
    // ノミナル kDobRateHz からコンパイル時に固定。
    static constexpr float kDobWashoutTauS = 1.0f / (2.0f * 3.14159265f * kDobWashoutHz);
    static constexpr float kDobDtNominalS  = 1.0f / kDobRateHz;
    static constexpr float kDobWashoutAlpha =
        kDobWashoutTauS / (kDobWashoutTauS + kDobDtNominalS);

    bool  dob_enabled_ = false;   // param altitude.dob.fc > 0 (set by loadParams)
    float dob_delay_ring_[kDobDelaySamples] = {};  // [N] commanded-thrust delay line
    int   dob_delay_idx_   = 0;
    float dob_model_state_ = 0.0f;   // [N] nominal actuation-model output
    // Q-filter (2nd-order Butterworth LPF, Direct Form II — RBJ Audio EQ
    // Cookbook recipe). Coefficients set by computeDobQCoeffs() (loadParams());
    // states persist across a live param reload, reset only by resetDobStates().
    // Qフィルタ（2次バターワースLPF, Direct Form II — RBJ Audio EQ Cookbook式）。
    // 係数は computeDobQCoeffs()（loadParams()）が設定。状態はライブ param
    // 再読込を跨いで保持、resetDobStates() でのみリセット。
    float dob_q_b0_ = 0.0f, dob_q_b1_ = 0.0f, dob_q_b2_ = 0.0f;
    float dob_q_a1_ = 0.0f, dob_q_a2_ = 0.0f;
    float dob_q_w1_ = 0.0f, dob_q_w2_ = 0.0f;   // Direct Form II delay states
    float dob_wo_x_prev_ = 0.0f;   // washout previous input
    float dob_wo_y_prev_ = 0.0f;   // washout previous output
    float dob_d_hat_     = 0.0f;   // [N] latest DOB correction (telemetry/debug)

    // --- Engage conditioning (3 stages). The residual carries a standing DC
    // (thrust-calibration deficit k_T≈0.95, README §2) AND the Airborne entry
    // usually happens mid-transient (takeoff capture / in-flight switch while
    // arresting a climb). Zero-init or instantaneous-sample priming turns
    // either into a multi-second thrust bump — SILS flight test showed a full
    // clamp-pinned collapse (alt_flight, DOB-enabled run). So:
    //  1) PRIME: average the residual over kDobPrimeCycles (0.25 s — the same
    //     window the sim's equilibrium init used), d_hat forced 0 meanwhile,
    //     then preset Q+washout to that average's steady state.
    //  2) FAST-SETTLE: for kDobEngageRampCycles after priming, run the washout
    //     with the short kDobWashoutFastTauS so any prime error (transient
    //     contamination) is forgotten in ~0.5 s instead of the normal ~5 s.
    //  3) RAMP: scale the applied d_hat linearly 0→1 over the same window, so
    //     whatever the filters do while settling cannot step the thrust.
    // --- エンゲージ整形（3段）。残差には定在DC（推力較正欠損 k_T≈0.95、README
    // §2）があり、さらに Airborne 進入はたいてい過渡の最中（離陸捕捉・上昇減速
    // 中の飛行中切替）に起きる。ゼロ初期化や瞬時値プライミングはどちらも数秒
    // スケールの推力バンプになる — DOB有効SILS飛行試験でクランプ張り付きの墜落を
    // 実測（alt_flight）。よって:
    //  1) プライム: kDobPrimeCycles（0.25s、シムの平衡初期化と同じ窓）の残差
    //     平均を取り（その間 d_hat=0）、その定常状態へ Q+ウォッシュアウトを
    //     プリセット。
    //  2) 高速整定: プライム後 kDobEngageRampCycles の間、ウォッシュアウトを
    //     短時定数 kDobWashoutFastTauS で動かし、プライム誤差（過渡汚染）を
    //     通常の約5秒でなく約0.5秒で忘れる。
    //  3) ランプ: 適用する d_hat を同じ窓で 0→1 に線形で立ち上げ、整定中の
    //     フィルタ挙動が推力にステップを入れないようにする。
    static constexpr int   kDobPrimeCycles      = 100;   // 0.25 s @ 400 Hz
    static constexpr int   kDobEngageRampCycles = 800;   // 2.0 s @ 400 Hz
    static constexpr float kDobWashoutFastTauS  = 0.5f;  // [s] fast-settle washout
    static constexpr float kDobWashoutFastAlpha =
        kDobWashoutFastTauS / (kDobWashoutFastTauS + kDobDtNominalS);
    int   dob_prime_count_  = 0;     // samples accumulated toward the prime
    float dob_prime_accum_  = 0.0f;  // [N] residual sum over the prime window
    int   dob_engage_count_ = 0;     // samples since priming (saturates at ramp end)

    /// Recompute the Q-filter biquad coefficients for a new cutoff fc [Hz]
    /// (loadParams(), from param altitude.dob.fc). States untouched.
    /// 新しいカットオフ fc [Hz] で Qフィルタ biquad 係数を再計算
    /// （loadParams()、param altitude.dob.fc から）。状態は変更しない。
    void computeDobQCoeffs(float fc);

    /// Compute this cycle's DOB thrust correction d_hat [N] (Airborne only,
    /// caller-gated by dob_enabled_). See pid_controller.cpp for the algorithm.
    /// 今サイクルのDOB推力補正 d_hat [N] を計算（Airborne限定、呼び出し側が
    /// dob_enabled_ で判定）。アルゴリズムは pid_controller.cpp 参照。
    float computeDobCorrection(const StateEstimate& state, float dt);

    /// Q-filter single-sample update (Direct Form II biquad).
    /// Qフィルタ1サンプル更新（Direct Form II biquad）。
    float dobBiquad(float x);

    /// Washout single-sample update (1st-order high-pass). alpha selects the
    /// time constant: kDobWashoutAlpha (normal) or kDobWashoutFastAlpha
    /// (engage fast-settle) — switching alpha keeps state continuity.
    /// ウォッシュアウト1サンプル更新（1次HP）。alpha で時定数を選ぶ:
    /// kDobWashoutAlpha（通常）/ kDobWashoutFastAlpha（エンゲージ高速整定）。
    /// alpha 切替でも状態は連続。
    float dobWashout(float x, float alpha);

    /// Equilibrium (steady-state) re-initialization of all DOB filter states to
    /// current_thrust — sim-validated as necessary (README §4-1: a cold start
    /// otherwise injects a multi-second thrust transient on every Airborne
    /// (re-)entry). Called from loadParams() (fc change) and every phase_
    /// transition helper that calls applyAltVelTiForPhase() (same INV-1
    /// vertical-channel-only scope) — never a one-off inline assignment.
    /// DOB全フィルタ状態を current_thrust へ平衡（定常）再初期化 — シム検証で
    /// 必須と確定（README §4-1: 冷開始だとAirborne(再)進入毎に数秒スケールの
    /// 推力過渡が注入される）。loadParams()（fc変更）と applyAltVelTiForPhase()
    /// を呼ぶ全フェーズ遷移ヘルパから呼ぶ（同じINV-1鉛直チャネル限定スコープ）—
    /// 場当たりの個別代入は行わない。
    void resetDobStates(float current_thrust);

    // Rate-loop output limits for the PID anti-windup (see loadParams). Each PID
    // clamps its output and gates its integrator at ±output_limit, so the limit
    // must be on the order of what the plant can deliver — with the default 1.0
    // the rate integrators could wind up to ~130× the available torque.
    // Roll/pitch is the FLIGHT-PROVEN limit of the reference firmware (ROLL/PITCH
    // _OUTPUT_LIMIT): the proven rate gains were tuned against this saturation.
    // It sits below the geometric maximum (2·0.168 N·0.023 m ≈ 7.7e-3 Nm),
    // leaving thrust headroom — full differential torque would starve the
    // collective. Yaw (geometric max 2·0.168 N·κ ≈ 1.38e-3 Nm at κ=4.10e-3,
    // actuator.cpp) is runtime-tunable via rate.yaw.max_torque after the
    // NT-Kanazawa yaw-saturation diagnosis — default is the treatment value,
    // scaled by the same ratio as κ (a pure rescale, physical torque
    // cap unchanged); provenance and the flight-proven-equivalent fallback
    // are in params.cpp.
    // レートループ出力上限（PID アンチワインドアップ用、loadParams 参照）。各 PID は
    // 出力と積分器を ±output_limit で判定するため、上限はプラントが出せる量の
    // オーダーと一致させる必要がある — 既定 1.0 のままだと積分器は実トルクの約130倍
    // まで巻き上がる。ロール/ピッチは飛行実績のある別ファームの「飛行実績」上限（*_OUTPUT_LIMIT）で、
    // 幾何最大値（2·0.168N·0.023m≈7.7e-3 Nm）より低く総推力の余裕を残す。ヨー（幾何最大
    // 2·0.168N·κ≈1.38e-3 Nm、κ=4.10e-3）は NT金沢ヨー飽和診断を受け rate.yaw.max_torque でランタイム
    // 調整可能 — 既定は治療値で、κと同じ比で換算した値（純粋な再スケール、
    // 物理トルク上限は不変）。出典と飛行実績等価のフォールバック値は params.cpp のコメント参照。
    float max_roll_pitch_torque_ = 5.2e-3f;  // [Nm] ROLL/PITCH_OUTPUT_LIMIT of the reference firmware
    float max_yaw_torque_        = 1.226e-3f; // [Nm] default = param rate.yaw.max_torque (SSOT params.cpp)

    // Autonomous landing descent rate (VerticalPhase::Landing — set by onLanding,
    // cleared by reset() at the next ARM). 0.3 m/s ≈ gentle indoor descent; the
    // touchdown detector (TakeoffLandingMgr) ends the state at the ground (INV-3).
    // Landing is NOT a separate control path — it is a vertical phase in compute()
    // (INV-1); attitude stays the pilot's while the link is live (INV-2).
    // 自動着陸の降下率（VerticalPhase::Landing — onLanding で設定、reset()=次の ARM で
    // 解除）。0.3 m/s は屋内の穏やかな降下率で、接地は TakeoffLandingMgr が検出（INV-3）。
    // Landing は別経路でなく compute() の鉛直フェーズ（INV-1）、姿勢はリンク生存中パイロット（INV-2）。
    float landing_descent_rate_ = 0.3f;   // [m/s] downward / 下向き降下率

    // Near-ground settle assist (Landing). A constant-velocity descent is balanced by
    // ground effect near the floor (more rotor lift on reduced thrust), so the craft
    // lingers and stalls. Below kLandingSettleAltM the thrust CEILING ramps from hover
    // toward kLandingSettleThrustFrac·hover over kLandingSettleRampS, so a craft still
    // floating is positively settled within a bounded time — gentle (the velocity loop
    // works under the ceiling) yet decisive (the ceiling falls below ground-effect lift).
    // landing_settle_t_ accumulates time spent below the altitude trigger (reset by
    // onLanding / reset()). See pid_controller.cpp Landing branch + detailed_design §3 注8.
    // 近地面の着地アシスト（Landing）。定速降下は接地近傍で地面効果と釣り合い、機体が低い推力のまま高度を保つ。
    // kLandingSettleAltM 未満で推力上限を hover→kLandingSettleThrustFrac·hover へ
    // kLandingSettleRampS かけて絞り、まだ浮く機体を有界時間で確実に沈める（速度ループは上限内
    // で動くので穏やか、上限が地面効果揚力を下回るので確実）。landing_settle_t_ は高度トリガ未満で
    // 過ごした時間を積算（onLanding / reset() でクリア）。
    static constexpr float kLandingSettleAltM      = 0.15f;  // [m] altitude to start the settle ramp / アシスト開始高度
    static constexpr float kLandingSettleThrustFrac = 0.70f; // [-] ceiling floor = frac·hover / 上限の床
    static constexpr float kLandingSettleRampS     = 1.0f;   // [s] ramp duration hover→floor / ランプ時間
    float landing_settle_t_ = 0.0f;       // [s] time below the settle altitude / アシスト高度未満の経過時間

    // Position hold during the LANDING (POS_HOLD and above): the cascade runs down to this estimated height, below it the tilt is the
    // stick's (level under the API). 0 = hold to the touchdown. Basis: the height at which the estimator takes up position tracking at
    // takeoff (kEstimatorReleaseHeightM, 0.08 m); on the way down the estimator pins position and velocity at zero once the ground flag
    // is set (ToF below 0.05 m, two valid samples, ImuTask::applyVerticalGroundHandoff), and a pinned position against a hold target
    // that is not 0 would be a constant error; the cutoff stays above that height with a margin. CANDIDATE.
    // LANDING の位置保持（POS_HOLD 以上）: 推定高度がこの値まで位置カスケードを動かし、これより下の傾きはスティックのもの（リンク途絶、例えば API だけの飛行では水平）。
    // 0 = 接地まで保持。根拠: 離陸で推定器が位置の追従を始める高さ（kEstimatorReleaseHeightM、0.08 m）。降下では接地フラグが立つ（ToF が 0.05 m 未満、
    // 有効な 2 サンプル。ImuTask::applyVerticalGroundHandoff）と推定器が位置・速度を 0 に固定し、0 でない保持目標に対して固定した位置は一定の誤差になるので、
    // 打ち切り高度はその高さの上に余裕を持たせる。候補値。
    static constexpr float kLandingPositionHoldCutoffM = sf::limits::kEstimatorReleaseHeightM;   // [m]

    // Descent without a ToF (Landing phase while state.tof_silent): the altitude estimate and the ToF
    // touchdown detection cannot be trusted, and the ESKF vertical velocity is not usable either
    // (no altitude observation; pinned at zero below the ToF handoff height). The thrust is bounded by
    // kNoTofThrustCapRatio x the SUPPORT thrust (the commanded thrust that held the craft, calibrated by the
    // accelerometer over a window that opens when the craft leaves the floor: support_filter_), below the weight:
    // the craft cannot climb whatever the velocity estimate says. While the vertical velocity of vertical_velocity_
    // (an accelerometer integral that follows the ESKF while the ToF is healthy, vertical_velocity_estimator.hpp) is
    // trusted (kVerticalVelocityTrustS after its last reset) sf::BlindDescent tracks -kBlindDescentRateMps by PI around
    // the support thrust; after that the thrust is the constant ceiling. The late fall (blind_landing.hpp) is the last
    // safety for an integral that has drifted. The loop starts when the descent begins (silence detected, or LANDING
    // entered while already silent). The end of LANDING is not decided here: the touchdown detector (ImuTask: impact,
    // then stillness, or the floor holding the craft up) or the time limit (StateManager). All the numbers live in
    // sf::limits (one place) so the barometer stage can feed the same estimator.
    // ToF なしの降下（state.tof_silent の間の Landing フェーズ）: 高度推定と ToF の接地検出を信用できず、
    // ESKF の鉛直速度も使えない（高度の観測が無い。ToF の引き継ぎ高さより下では 0 に固定）。推力は
    // kNoTofThrustCapRatio × 「支持推力」（機体を支えていた指令推力を、機体が床を離れたときに開く窓で加速度計により
    // 較正した値: support_filter_）で上から抑える。これは重さより小さく、速度推定が何であれ機体は上昇できない。
    // vertical_velocity_（ToF が健全な間は ESKF に従う加速度積分、vertical_velocity_estimator.hpp）の鉛直速度を
    // 信用できる間（最後のリセットから kVerticalVelocityTrustS）は、sf::BlindDescent が支持推力を中心にした PI で
    // −kBlindDescentRateMps を追従する。それを過ぎたら推力は上限の一定値。後半の低下（blind_landing.hpp）が、
    // 積分がドリフトした場合の最後の安全策になる。ループは降下が始まる時点（出力停止を検知、または既に出力停止中に
    // LANDING へ入った時点）から動く。LANDING の終わりはここでは決めない: 接地検出器（ImuTask: 衝撃のあとの静止、または
    // 床が機体を支えている）か時間切れ（StateManager）。数値はすべて sf::limits（1 か所）にあり、気圧計の
    // 段階で同じ推定器へ速度を融合できる。
    float blindLandingThrust(float dt);
    float landingBaseThrust() const;   // base of the closed-loop landing: the hover estimate, bounded by the support reference (calibrated, early estimate or lowered hover estimate) / 閉ループ着陸の基準: ホバー推力の見積もり（支持推力の基準 = 較正値、早い推定、低くしたホバー推力の見積もりで上を抑える）
    float brakeRiseInLanding(float thrust, float climb_rate) const;   // while the craft rises in the LANDING, thrust at most a falling fraction of the support reference / LANDING 中に機体が上昇しているあいだ、推力を支持推力の基準の（下がる）割合以下に
    float landingSettleCeiling(float altitude, float dt);   // near-ground settle assist: the falling thrust ceiling / 近地面の着地アシスト: 下がる推力の上限
    bool  landingPositionHoldActive(const StateEstimate& state) const;   // LANDING: does the position cascade run (POS_HOLD or above, ToF alive, above the cutoff; the link is not a condition) / LANDING で位置カスケードを動かすか（POS_HOLD 以上、ToF 動作、打ち切り高度より上。リンクは条件でない）
    bool  landingLinkLive() const;   // LANDING: the setpoint is fresher than kLandingLinkStaleUs / 設定点が kLandingLinkStaleUs より新しい
    void  applyLandingLevelGate(bool position_hold_ran, float& roll_sp, float& pitch_sp, float& rate_sp_yaw) const;   // the single level gate of the LANDING (INV-2) / LANDING の単一の水平判定（INV-2）
    CommandSetpoint landingHoldSetpoint(const CommandSetpoint& setpoint) const;   // the setpoint the cascade reads: centred roll/pitch in LANDING on a stale link / カスケードが読む設定点: リンク途絶の LANDING では roll/pitch を中立に
    float closedLoopLandingThrust(const StateEstimate& state, float dt);   // the ToF-alive descent / ToF 生存中の降下
    float last_thrust_            = 0.0f;    // [-] thrust commanded last cycle (all phases) / 前周期の指令推力（全フェーズ）
    SupportThrustFilter support_filter_;     // means of the commanded thrust and of the upward specific force over the window that opens when the craft
                                             // has left the floor (the support thrust = their quotient x g; blind_landing.hpp)
                                             // 機体が床を離れたときに開く窓での、指令推力と上向きの加速度計の測定値の平均（支持推力 = その商 × g）
    void  updateBlindStartFilters(const StateEstimate& state, float thrust, float dt);   // feed support_filter_ / support_filter_ を進める
    BlindDescent blind_descent_;             // the velocity loop of the blind descent / ToF なしの降下の速度ループ
    BlindDescentGains blind_gains_;          // its gains (params safety.blind_descent.*; defaults sf::limits) / そのゲイン
    VerticalVelocityEstimator vertical_velocity_;   // accelerometer-based vertical velocity (every armed cycle) / 加速度計に基づく鉛直速度（ARM 中は毎周期）
    bool  tof_was_silent_ = false;           // state.tof_silent of the last cycle (the end of an episode aligns the velocity to the ESKF) / 前周期の state.tof_silent（エピソードの終わりに速度を ESKF へ合わせる）
    void  updateVerticalVelocity(const StateEstimate& state, float dt);   // feed vertical_velocity_ / vertical_velocity_ を進める

    // Landing steerability gate: the pilot keeps roll/pitch/yaw during a landing
    // ONLY while the command link is live. Link-liveness = setpoint freshness
    // (R16): if (state.timestamp − setpoint.timestamp) exceeds this, the link is
    // assumed lost (comm-loss failsafe, no pilot) and the descent is forced LEVEL.
    // Matches the Failsafe comm-loss timeout so the two agree. No separate flag is
    // threaded from the StateManager — freshness alone tells us if the pilot is there,
    // and it also self-levels if the link drops mid-descent.
    // 着陸の操縦判定: リンク生存中のみパイロットが roll/pitch/yaw を保つ。生存判定は設定点
    // の新鮮さ（R16）: (state.timestamp − setpoint.timestamp) がこれを超えたらリンク途絶
    // （通信途絶フェイルセーフ＝パイロット不在）とみなし水平降下に強制。Failsafe の通信途絶
    // タイムアウトと一致させ両者を整合。StateManager からフラグを配線しない — 新鮮さだけで
    // パイロットの在否が分かり、降下中にリンクが切れても自動で水平化する。
    static constexpr uint32_t kLandingLinkStaleUs = 500000;  // 500 ms / R16 timeout

    // Auto-takeoff climb rate (TakeoffClimb phase). Mirror of the landing descent
    // rate: gentle, vertical-velocity-loop tracked, indoor-safe. It is the velocity
    // CLAMP on the altitude cascade's climb toward takeoff_target_alt_ — the position
    // loop decelerates below this rate as the target nears, capturing it smoothly.
    // 自動離陸の上昇率（TakeoffClimb フェーズ）。着陸降下率の鏡像: 穏やかで、鉛直速度
    // ループが追従し屋内でも安全。高度カスケードが takeoff_target_alt_ へ上昇する際の
    // 速度クランプで、目標が近づくと位置ループがこの率以下に減速し滑らかに捕捉する。
    float takeoff_climb_rate_ = 0.3f;     // [m/s] upward / 上向き上昇率

    // Auto-takeoff target altitude (TakeoffClimb phase, ALT/POS): the hover height after
    // an auto-takeoff, high enough to clear ground effect (the 0.15m ToF airborne edge of the ground
    // flag and the ESKF handoff height kEstimatorReleaseHeightM are NOT this control target). The value is sf::limits::kAutoTakeoffTargetAltitudeM,
    // shared with the API takeoff, which seeds its guidance target at the same height; the
    // altitude ceiling (sf::limits::kAltitudeCeilingM) bounds it at build time.
    // 自動離陸の目標高度（TakeoffClimb フェーズ, ALT/POS）: 自動離陸後のホバー高度。地面効果を
    // 抜ける高さ（接地フラグの 0.15m ToF 空中検知と ESKF ハンドオフの高さ kEstimatorReleaseHeightM はこの制御目標ではない）。値は
    // sf::limits::kAutoTakeoffTargetAltitudeM で、API の離陸と共有する（API は誘導目標を同じ高さで
    // 初期化する）。高度上限（sf::limits::kAltitudeCeilingM）がビルド時にこれを縛る。
    static constexpr float kTakeoffTargetAltM = limits::kAutoTakeoffTargetAltitudeM;   // [m] / 目標高度
    float takeoff_target_alt_ = kTakeoffTargetAltM;     // [m] / 目標高度

    // Auto-takeoff complete (TakeoffClimb → Airborne, the controller-side TAKEOFF→FLYING
    // signal isTakeoffComplete). ROBUST one-sided "reached" + timeout backstop:
    //   reached  = altitude has climbed to within kTakeoffCaptureBandM of the target
    //              (one-sided, altitude >= target - band) sustained kTakeoffSettleCycles.
    //   backstop = after kTakeoffMaxCycles in TakeoffClimb, complete unconditionally. A craft that the ToF positively shows to be still on the floor is NOT let through by StateTask
    //              (decideTakeoff(), takeoff_policy.hpp: it holds TAKEOFF there and aborts after kAutoTakeoffNoLiftAbortUs); this controller does not judge the floor.
    // Rejected alternative: a two-sided band (|target-alt|<band) + low-velocity-settle never fires on
    // hardware: a steady-state offset (real hover altitude ≠ setpoint) or vertical-velocity
    // noise keeps it out of the tight window, so the craft stays in TakeoffClimb with the
    // roll/pitch sticks dead-sticked level (pid_controller.cpp lines ~190). The one-sided
    // reach is offset-immune (it fires on the way UP), and the timeout guarantees we always
    // leave TakeoffClimb so the pilot regains attitude control. Airborne ALT_HOLD then holds
    // alt_setpoint_ = target and arrests any climb overshoot.
    // 自動離陸完了（TakeoffClimb→Airborne、制御器側 TAKEOFF→FLYING 信号 isTakeoffComplete）。
    // ロバストな「片側到達」＋タイムアウト・バックストップ:
    //   到達 = 高度が目標の kTakeoffCaptureBandM 以内まで上昇（片側, altitude>=target-band）を
    //          kTakeoffSettleCycles 持続。backstop = TakeoffClimb で kTakeoffMaxCycles 経過で無条件完了。ToF が床の上にいると「積極的に」示す機体は StateTask が通さず
    //          （decideTakeoff()、takeoff_policy.hpp: そこで TAKEOFF を保ち、kAutoTakeoffNoLiftAbortUs 後に中止する）、この制御器は床の判断をしない。
    // 不採用の案: 両側バンド+低速整定は実機で成立しない: 定常偏差（実保持高度≠setpoint）や鉛直速度
    // ノイズで窓に入らず、機体が TakeoffClimb に留まりロール/ピッチが0固定される（compute 行~190）。
    // 片側到達は偏差非依存（上昇途中で成立）、タイムアウトは必ず TakeoffClimb を抜けることを保証し
    // パイロットが姿勢制御を取り戻す。Airborne ALT_HOLD は alt_setpoint_=target を保持し
    // 行き過ぎを吸収する。
    static constexpr float    kTakeoffCaptureBandM = 0.05f;  // [m] reach within 5 cm below target
    static constexpr uint16_t kTakeoffSettleCycles = 20;     // 20 × 2.5ms = 50 ms sustained
    static constexpr uint16_t kTakeoffMaxCycles    = 1200;   // 3 s @ 400Hz timeout backstop
    bool     takeoff_reached_        = false;
    uint16_t takeoff_settle_cycles_  = 0;
    uint16_t takeoff_elapsed_cycles_ = 0;   // time in TakeoffClimb, for the timeout backstop

    // --- Flip maneuver (docs/plans/flip-maneuver-plan.md §3/§4/§7) ---
    // The sequencer holds no control law of its own (INV-1); this controller
    // routes the EXISTING rate/attitude PIDs' setpoints through it while a
    // flip is active() — see computeFlipAttitude() in pid_controller.cpp.
    // --- 宙返りマニューバ（plan §3/§4/§7） ---
    // 列生成器は自身の制御則を持たない（INV-1）。本制御器は、フリップが
    // active() の間、既存のレート/姿勢 PID の「設定点」だけを列生成器経由に
    // 差し替える — pid_controller.cpp の computeFlipAttitude() 参照。
    FlipSequencer flip_;

    // onFlip() cannot capture "current" yaw/height itself (IController's
    // onFlip(dir) receives no StateEstimate, matching onTakeoff()/onLanding()).
    // It defers the actual flip_.start() to the NEXT compute() cycle instead —
    // the same one-cycle-deferred-capture idiom this file already uses for
    // capture_alt_/capture_pos_.
    // onFlip() は自ら「現在の」ヨー/高度を取り込めない（IController の
    // onFlip(dir) は StateEstimate を受け取らない、onTakeoff()/onLanding()と
    // 同型）。実際の flip_.start() は「次の」compute() 周期に遅延させる —
    // 本ファイルが capture_alt_/capture_pos_ で既に使っている1周期遅延取り込み
    // と同じ作法。
    bool          flip_start_pending_ = false;
    FlipDirection flip_pending_dir_   = FlipDirection::Right;

    // Edge-detects Spin/Recover entry so the rate-loop integrators can be
    // reset exactly at those two points (flip-maneuver-plan.md §3.3), not
    // just once at onFlip(). Idle outside an active flip.
    // Spin/Recover 突入のエッジを検出し、その2点で正確にレートループ積分器を
    // リセットする（plan §3.3）— onFlip() 時の1回だけでは足りない。
    // フリップ非活性中は Idle。
    FlipSequencer::Phase flip_prev_phase_ = FlipSequencer::Phase::Idle;
    // Post-flip settle window countdown [s] (FlipSequencer::Config::settle_ms):
    // while > 0 the position-loop tilt and the yaw torque stay capped.
    // 宙返り後の整定窓の残り時間 [s]（FlipSequencer::Config::settle_ms）: 正の間は
    // 位置ループの傾きとヨートルクを抑える。
    float flip_settle_remaining_s_ = 0.0f;

    // Cached result of the LAST readiness evaluation (updateFlipReadiness(),
    // called every compute() cycle) — isFlipReady() is const and cannot
    // itself call compute()'s state-dependent evaluation, the same reason
    // isTakeoffComplete()/isGuidanceActive() read a cached flag instead of
    // computing on demand.
    // 直近の readiness 評価結果のキャッシュ（updateFlipReadiness()、毎
    // compute() 周期で呼ぶ）— isFlipReady() は const であり state 依存の
    // 評価を自ら呼べない。isTakeoffComplete()/isGuidanceActive() が
    // オンデマンド計算でなくキャッシュ済みフラグを読むのと同じ理由。
    bool            flip_ready_  = false;
    // Master switch cached from param flip.enable (default OFF: the flip is
    // not yet reliable on hardware). / param flip.enable のマスタースイッチ（既定OFF:
    // 宙返りは実機でまだ信頼できない）。
    bool            flip_enabled_ = false;
    FlipBlockReason flip_reason_ = FlipBlockReason::NotFlying;

    /// Build this cycle's FlipSequencer::Input from the state estimate.
    /// See the sign-convention notes in pid_controller.cpp (matches the
    /// existing altitude/vel_up conventions used elsewhere in compute()).
    /// この周期の FlipSequencer::Input を state から組み立てる。符号規約は
    /// pid_controller.cpp のコメント参照（compute() の他所で使う
    /// altitude/vel_up と同じ規約）。
    FlipSequencer::Input buildFlipInput(const StateEstimate& state, float dt) const;

    /// Re-evaluate flip readiness (C2-C8) into flip_ready_/flip_reason_.
    /// Called once per compute() cycle.
    /// フリップ実行条件（C2-C8）を再評価し flip_ready_/flip_reason_ を更新。
    /// compute() 周期ごとに1回呼ぶ。
    void updateFlipReadiness(const StateEstimate& state, float dt);

    /// Route roll/pitch/yaw setpoints for one FLIP cycle: Spin/Brake drive
    /// the rate PID directly (bypassing the attitude PID so its integrators
    /// cannot wind up against the meaningless mid-flip Euler-angle error);
    /// Boost/Recover reuse the EXISTING attitude PID for a level hold plus
    /// the shared heading-hold law. See pid_controller.cpp.
    /// 1 FLIP周期分の roll/pitch/yaw 設定点を配線する: Spin/Brake はレート
    /// PID を直接駆動（姿勢 PID を迂回し、フリップ中の無意味なオイラー角
    /// 誤差で積分器が巻き上がらないようにする）。Boost/Recover は既存の
    /// 姿勢 PID を水平保持に再利用し、共有のヘディングホールド則を使う。
    /// pid_controller.cpp 参照。
    void computeFlipAttitude(const StateEstimate& state,
                             const FlipSequencer::Output& flip_out, float dt,
                             float& rate_sp_roll, float& rate_sp_pitch,
                             float& rate_sp_yaw, float& roll_sp, float& pitch_sp);

    /// Reset the rate-loop integrators exactly at the Spin and Recover phase
    /// entries (flip-maneuver-plan.md §3.3), edge-detected against
    /// flip_prev_phase_.
    /// Spin と Recover のフェーズ突入時点で正確にレートループ積分器を
    /// リセットする（plan §3.3）。flip_prev_phase_ に対するエッジ検出。
    void trackFlipPhaseTransition(FlipSequencer::Phase now);
};

}  // namespace sf
