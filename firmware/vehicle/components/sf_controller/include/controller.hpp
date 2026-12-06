/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file controller.hpp
 * @brief Control interface definition
 *        制御インターフェース定義
 *
 * Defines the contract that all controllers must satisfy.
 * PID, MPC, LQR, or any custom controller can be used
 * by implementing this interface.
 *
 * 全てのコントローラが満たすべき規約を定義する。
 * PID、MPC、LQR、その他のカスタムコントローラは
 * このインターフェースを実装すれば使用可能。
 *
 * The controller receives state estimates and command setpoints,
 * and outputs thrust/torque in body frame. It does not know about
 * motors, mixers, or FreeRTOS tasks.
 *
 * コントローラは状態推定値とコマンドセットポイントを受け取り、
 * 機体座標系での推力/トルクを出力する。モーター、ミキサー、
 * FreeRTOSタスクの情報を持たない。
 *
 * @design requirements.md §4 — Component #6: replaceable control      [OK]
 * @design requirements.md §10 — Replaceable control                   [OK]
 * @design architecture.md §2 — Control: unified interface             [OK]
 * @design detailed_design.md §4 — IController definition              [OK]
 * @design coding_and_education.md §2 — Bilingual comments             [OK]
 */

#pragma once

#include "data_types.hpp"
#include "flight_state.hpp"

namespace sf {

/// Control interface
/// 制御インターフェース
///
/// All controller implementations (PID, MPC, LQR, etc.) inherit from
/// this class and implement the virtual methods. The control task calls
/// compute() every cycle; the controller does not manage its own timing.
///
/// 全コントローラ実装（PID、MPC、LQR等）はこのクラスを継承し、
/// 仮想メソッドを実装する。制御タスクが毎周期compute()を呼ぶ。
/// コントローラは自身のタイミングを管理しない。
///
/// @design detailed_design.md §4 — compute/reset/onModeChange         [OK]
class IController {
public:
    virtual ~IController() = default;

    // =========================================================================
    // Control Computation
    // 制御演算
    // =========================================================================

    /// Compute control output for one cycle
    /// 1周期分の制御出力を計算する
    ///
    /// Called at 400Hz, synchronized with IMU. The controller reads
    /// the current state and setpoint, and returns thrust/torque.
    ///
    /// 400Hzで呼ばれ、IMUに同期する。コントローラは現在の状態と
    /// セットポイントを読み、推力/トルクを返す。
    ///
    /// @param state    Current state estimate / 現在の推定値
    /// @param setpoint Target setpoint / 目標セットポイント
    /// @param dt       Time step [s] / タイムステップ
    /// @return         Thrust and torque in body frame / 機体座標系での推力とトルク
    virtual ControlOutput compute(
        const StateEstimate& state,
        const CommandSetpoint& setpoint,
        float dt
    ) = 0;

    /// Observe link liveness for ONE cycle, in every flight state (armed or not)
    /// 1 周期分のリンク生存の観測。飛行状態（ARM 中か否か）に関わらず毎周期呼ぶ
    ///
    /// The control task calls this every cycle BEFORE the arm gate, because compute() runs
    /// only while armed: a stamp watcher that is fed only by compute() would see nothing
    /// during a long DISARM and could misjudge a dead link as alive (stamps wrap every
    /// 71.6 min). Default no-op for controllers that do no staleness judgement.
    /// 制御タスクは ARM の gate より「前」に毎周期これを呼ぶ。compute() は ARM 中しか走らず、
    /// compute() だけが与える時刻印の監視器は長い DISARM の間なにも見られず、途絶したリンクを
    /// 生存と誤判定しうる（時刻印は 71.6 分で巻き戻る）ため。鮮度判定をしない制御器は既定 no-op。
    ///
    /// @param state    Current state estimate (its timestamp is "now") / 現在の推定値（時刻印が「今」）
    /// @param setpoint Latest setpoint / 最新のセットポイント
    virtual void observeLinks(const StateEstimate& state, const CommandSetpoint& setpoint) {}

    // =========================================================================
    // Reset
    // リセット
    // =========================================================================

    /// Reset internal state (integrators, filters, history)
    /// 内部状態をリセットする（積分器、フィルタ、履歴）
    ///
    /// Called on ARM, DISARM, and state transitions via
    /// StateManager onExit/onEnter callbacks.
    ///
    /// ARM、DISARM、状態遷移時にStateManagerの
    /// onExit/onEnterコールバック経由で呼ばれる。
    virtual void reset() = 0;

    // =========================================================================
    // Mode Notification
    // モード通知
    // =========================================================================

    /// Notify that the flight mode has changed
    /// フライトモードの変更を通知する
    ///
    /// Called when switching between ACRO/STABILIZE/ALT_HOLD/POS_HOLD.
    /// The controller may reconfigure its internal structure
    /// (e.g., enable/disable cascade loops).
    ///
    /// ACRO/STABILIZE/ALT_HOLD/POS_HOLD間の切替時に呼ばれる。
    /// コントローラは内部構成を再構成できる
    /// （例: カスケードループの有効/無効切替）。
    ///
    /// @param new_mode The new flight mode / 新しいフライトモード
    virtual void onModeChange(FlightMode new_mode) = 0;

    // =========================================================================
    // Autonomous Landing
    // 自動着陸
    // =========================================================================

    /// Enter autonomous landing: level attitude + fixed descent rate, pilot
    /// sticks ignored. Issued via ControllerCmd::Landing when the StateManager
    /// enters LANDING (comm loss, battery emergency). The landing override is
    /// cleared by the next reset() (the ARM of the next flight). Default no-op
    /// so simple teaching controllers are not forced to implement it.
    /// 自動着陸開始: 水平姿勢＋固定降下率でパイロットスティックは無視。StateManager
    /// が LANDING に入ると ControllerCmd::Landing 経由で呼ばれる（通信断・電池緊急）。
    /// 着陸オーバーライドは次の reset()（次飛行の ARM）で解除される。教育用の単純な
    /// 制御器に実装を強制しないよう既定は no-op。
    virtual void onLanding() {}

    /// Auto-takeoff start (ControllerCmd::Takeoff, TAKEOFF entry in ALT/POS mode):
    /// climb at a fixed rate with level attitude until onTakeoffComplete().
    /// Default no-op for controllers without an altitude loop.
    /// 自動離陸開始（ControllerCmd::Takeoff, ALT/POS モードの TAKEOFF 突入）:
    /// onTakeoffComplete() まで固定上昇率＋水平姿勢で上昇する。
    /// 高度ループを持たない制御器では既定 no-op。
    virtual void onTakeoff() {}

    /// Takeoff finished (ControllerCmd::TakeoffComplete, FLYING entry): engage the
    /// normal mode law. Default no-op.
    /// 離陸完了（ControllerCmd::TakeoffComplete, FLYING 突入）: 通常のモード則を係合。
    /// 既定 no-op。
    virtual void onTakeoffComplete() {}

    /// Whether the ALT/POS auto-takeoff has captured its target altitude. The task
    /// layer publishes this on controller_status; the state machine uses it to drive
    /// TAKEOFF → FLYING for auto-takeoff (decoupled from the ToF 0.15m airborne edge of the
    /// ground flag; the ESKF vertical handoff has its own lower height, kEstimatorReleaseHeightM). Default false
    /// (controllers without an altitude loop fall back to ToF airborne detection).
    /// ALT/POS 自動離陸が目標高度を捕捉したか。タスク層が controller_status で publish し、
    /// 状態機械が自動離陸の TAKEOFF→FLYING を駆動する（接地フラグの ToF 0.15m 空中エッジとは
    /// 分離。ESKF 鉛直ハンドオフは専用のより低い高さ kEstimatorReleaseHeightM）。既定 false（高度ループを持たない制御器は
    /// ToF 空中検知にフォールバック）。
    virtual bool isTakeoffComplete() const { return false; }

    /// Vertical velocity estimate [m/s], up positive, from the controller's own estimator (short
    /// accelerometer integral while the ToF is silent; while the ToF is healthy a second-order observer that
    /// follows the ESKF vertical velocity). The task layer publishes it on controller_status for the touchdown
    /// detector of the descent without a ToF. Default 0.
    /// 制御器自身の推定器による鉛直速度 [m/s]（上が正。ToF が出力停止の間は加速度計の積分、ToF が健全な間は
    /// ESKF の鉛直速度に追従する 2 次のオブザーバ）。タスク層が ToF なし降下の接地検出器のために controller_status で
    /// publish する。既定 0。
    virtual float verticalVelocityUp() const { return 0.0f; }

    /// Commanded thrust / support thrust while the blind descent runs, 0 otherwise. Published like
    /// verticalVelocityUp(). Default 0.
    /// ToF なし降下の間は 指令推力 ÷ 支持推力、それ以外は 0。verticalVelocityUp() と同様に publish する。既定 0。
    virtual float blindThrustRatio() const { return 0.0f; }

    /// Horizontal hold target of the position cascade (NED north, east [m]). Returns false when the
    /// controller holds no captured target (not in POS_HOLD, or the capture is still pending); the task
    /// layer publishes it on controller_status. Default false (controllers without a position hold).
    /// 位置カスケードの水平の保持目標（NED の北・東 [m]）。取り込み済みの目標を持たないとき（POS_HOLD でない、
    /// または取り込みがまだ保留中）は false を返す。タスク層が controller_status で publish する。
    /// 既定 false（位置保持を持たない制御器）。
    virtual bool positionHoldTarget(float& north_m, float& east_m) const
    {
        (void)north_m;
        (void)east_m;
        return false;
    }

    /// Estimated rise since the craft last rested on the ground [m] (integral of the vertical velocity
    /// estimate; 0 at rest). Published like verticalVelocityUp(); the ToF health tracker uses it to tell a craft
    /// that has left the floor from one still in the sensor's dead zone. Default 0.
    /// 機体が地上に最後に静止してからの上昇量の推定 [m]（鉛直速度の推定の積分。静止中は 0）。verticalVelocityUp()
    /// と同様に publish する。ToF 健全性トラッカーが、床を離れた機体とセンサの不感帯にまだいる機体を区別するのに使う。既定 0。
    virtual float verticalRiseM() const { return 0.0f; }

    /// Guidance/API position+yaw target (R11). Only meaningful in POS_HOLD —
    /// implementations may ignore it in other modes. Pilot stick MOVEMENT
    /// cancels guidance (the pilot always wins). Default no-op.
    /// Guidance/API の位置+yaw 目標（R11）。POS_HOLD でのみ意味を持ち、他モードでは
    /// 無視してよい。スティックを「動かす」と誘導は解除される（パイロット優先）。
    /// 既定 no-op。
    virtual void setGuidanceTarget(const GuidanceTarget& target,
                                   const CommandSetpoint& current_sticks) {}

    /// Whether a guidance target is currently engaged. Goes false when the
    /// controller self-cancels guidance (pilot stick movement or a mode change).
    /// The task layer publishes this on controller_status so the API source can
    /// release its target on the falling edge — keeping "the pilot always wins"
    /// observable to the API (M-3). Default false (controllers without guidance).
    /// 誘導目標が現在係合中か。制御器がスティック動作やモード変更で誘導を自発解除すると
    /// false。タスク層がこれを controller_status で publish し、API ソースが立下りで自分自身の
    /// 目標を解放できる — 「パイロット優先」を API から観測可能にする (M-3)。既定 false。
    virtual bool isGuidanceActive() const { return false; }

    /// Rate-loop sysid excitation (API `sysid`): add a chirp/doublet to one
    /// axis' rate setpoint while flying. Default no-op.
    /// レートループ同定励振（API `sysid`）: 飛行中に1軸のレート目標へチャープ/
    /// ダブレットを加算する。既定 no-op。
    virtual void startExcitation(const SysidCommand& cmd) {}

    /// One-shot fetch of a completed stepped-sine point (see startExcitation).
    /// The task layer publishes it. Default: none.
    /// 完了ステップドサイン点の一回限り取得。publish はタスク層。既定: なし。
    virtual bool fetchSysidResult(SysidFreqResult& out) { return false; }

    /// Thrust excitation (API `sysid thrust ...`): add a small signal to the total thrust while the altitude loop stays
    /// closed. The request (including Cancel) is judged at the next compute(); the answer is read back through
    /// fillDiagnostics(). Default no-op: a controller that does not implement it is never excited.
    /// 推力励振（API `sysid thrust ...`）: 高さのループを閉じたまま総推力へ小さな信号を足す。要求（Cancel を含む）は
    /// 次の compute() で判断し、答えは fillDiagnostics() で読み返す。既定 no-op: 実装しない制御器は励振されない。
    /// @design detailed_design.md §3 — thrust excitation [OK]
    virtual void startThrustExcitation(const ThrustExcitationCommand& command) {}

    /// Copy the controller's diagnostic facts into the status that the task layer publishes: the thrust excitation state and
    /// the control references (altitude and horizontal targets) of the 50 Hz log. Default: leaves the status untouched.
    /// 制御器の診断の事実を、タスク層が発行する状態へ写す: 推力励振の状態と、50 Hz の記録用の制御目標（高さと水平の目標）。
    /// 既定: 状態に触れない。
    virtual void fillDiagnostics(ControllerStatus& status) const {}

    // =========================================================================
    // Live Parameter Reload
    // ライブパラメータ再読込
    // =========================================================================

    /// Re-read the controller's gains/limits from the parameter system, keeping
    /// the integrator state — live tuning. Issued via ControllerCmd::ReloadParams
    /// when a parameter changes (param set callback). Default no-op.
    /// 制御器のゲイン/リミットをパラメータシステムから読み直す。積分器状態は維持 —
    /// ライブチューニング。パラメータ変更時（param set コールバック）に
    /// ControllerCmd::ReloadParams 経由で実行。既定 no-op。
    virtual void reloadParams() {}

    // =========================================================================
    // Learned values (read by the task layer)
    // 学習した値（タスク層が読む）
    // =========================================================================

    /// Fetch the values the controller learned in flight (hover thrust, attitude trim): returns true once
    /// when learning has changed them since the previous fetch or parameter load. The controller never writes
    /// the flash itself (ControlTask runs at 400 Hz and a flash write stalls it): ControlTask publishes the
    /// values on learned_params while the craft is disarmed and LogTask saves them. Default: nothing learned.
    /// 制御器が飛行中に学習した値（ホバー推力・姿勢トリム）を取り出す。前回の取り出しまたはパラメータの読み込みの
    /// あとに学習が値を変えていれば 1 回だけ true。制御器は自分ではフラッシュを書かない（ControlTask は 400 Hz で動き、
    /// フラッシュの書き込みはそれを止める）: ControlTask が機体の DISARM の間に learned_params へ発行し、LogTask が保存する。
    /// 既定: 学習なし。
    virtual bool fetchLearnedParams(LearnedParams& out) { (void)out; return false; }

    // =========================================================================
    // Flip Maneuver (Tello-compatible flip l/r/f/b)
    // 宙返りマニューバ（Tello 互換 flip l/r/f/b）
    //
    // @design docs/plans/flip-maneuver-plan.md §4.1 — ControllerCmd/IController [OK]
    //         hooks (same shape as onTakeoff/onTakeoffComplete)
    // =========================================================================

    /// Flip entry (ControllerCmd::Flip, FLYING->FLIP entry): run the
    /// angle-scheduled flip maneuver in `dir`. Default no-op for controllers
    /// without a flip sequencer.
    /// 宙返り突入（ControllerCmd::Flip, FLYING→FLIP突入）: dir 方向の角度
    /// スケジュール型宙返りを実行する。列生成器を持たない制御器では既定 no-op。
    virtual void onFlip(FlipDirection dir) {}

    /// Flip finished (ControllerCmd::FlipComplete, FLIP->FLYING exit):
    /// re-capture altitude/position targets and resume the normal mode law.
    /// Default no-op.
    /// 宙返り完了（ControllerCmd::FlipComplete, FLIP→FLYING退出）: 高度・位置
    /// 目標を取り直し通常のモード則を再開する。既定 no-op。
    virtual void onFlipComplete() {}

    /// Whether the flip execution conditions C2-C8 currently hold. Re-evaluated
    /// every cycle while FLYING; can only be true while Airborne (C1,
    /// FlightState::FLYING, is judged by StateManager, not here — see
    /// flip-maneuver-plan.md §3.1/§4.2 INV-3). `reason` is filled with why not
    /// when this returns false. Default: never ready (no flip capability).
    /// 実行条件 C2-C8 が現在成立しているか。FLYING 中毎周期評価し、Airborne
    /// 中のみ真になり得る（C1＝FlightState::FLYING は StateManager が判定し、
    /// ここでは扱わない — plan §3.1/§4.2 INV-3）。false のとき `reason` に
    /// 理由を格納。既定: 常に不成立（宙返り機能なし）。
    virtual bool isFlipReady(FlipBlockReason& reason) const {
        reason = FlipBlockReason::NotFlying;
        return false;
    }

    /// Whether a flip maneuver is currently in progress. Default false.
    /// 宙返りマニューバが現在進行中か。既定 false。
    virtual bool isFlipActive() const { return false; }

    /// Current flip-sequencer phase (telemetry). Default Idle.
    /// 現在の宙返りシーケンサのフェーズ（テレメトリ用）。既定 Idle。
    virtual FlipPhase flipPhase() const { return FlipPhase::Idle; }

    /// Rotation angle accumulated since the flip started [rad] (telemetry). Default 0.
    /// 宙返り開始からの積算回転角 [rad]（テレメトリ用）。既定 0。
    virtual float flipRotationRad() const { return 0.0f; }

    /// Whether the in-progress (or just-finished) flip has reached its
    /// terminal state (completed normally OR aborted-then-recovered).
    /// `result` carries the outcome. Default: never done (no flip capability).
    /// 進行中（または完了直後）の宙返りが終端状態に達したか（正常完了 or
    /// 打ち切り後回復完了）。`result` に結果を格納。既定: 常に未完了
    /// （宙返り機能なし）。
    virtual bool isFlipDone(FlipResult& result) const {
        result = FlipResult::None;
        return false;
    }
};

}  // namespace sf
