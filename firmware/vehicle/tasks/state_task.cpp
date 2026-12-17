/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file state_task.cpp
 * @brief State management task — event-driven (priority 22)
 *        状態管理タスク — イベント駆動（優先度22）
 *
 * Waits for events (alerts, commands) and delegates to StateManager.
 * This is the sole task that modifies flight state.
 *
 * イベント（アラート、コマンド）を待ち、StateManagerに委譲する。
 * フライト状態を変更する唯一のタスク。
 *
 * @design architecture.md §6 — StateTask: event-driven, priority 22   [OK]
 * @design architecture.md §2 — State Management: sole transition owner [OK]
 * @design detailed_design.md §8 — StateTask                          [OK]
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <cmath>

#include "topics.hpp"
#include "state_manager.hpp"
#include "takeoff_policy.hpp"
#include "config.hpp"
#include "params.hpp"

static const char* TAG = "StateTask";

/// State manager instance — file-local (static): the StateManager is owned by
/// StateTask alone and all transitions arrive via topics (R5/R6). Without static
/// the symbol could be extern'd from another translation unit, bypassing that restriction.
/// 状態管理インスタンス — ファイルローカル（static）: StateManager は StateTask が単独
/// 所有し、遷移は全てトピック経由（R5/R6）。static が無いと他の翻訳単位から extern で
/// 触れることができ、このアクセス制限を迂回できる。
static sf::StateManager g_state_manager;

// =============================================================================
// Ground→flight covariance handoff at ARM — why ATTITUDE-only, not a full reset
//
// detailed_design §3 originally called for a full ESKF reset at ARM (rationale: the
// on-ground covariance convergence is not flight-representative). A SILS reset-timing
// sweep (8 strategies × the flight suite) showed the literal full reset — and any
// inflation of the POSITION/VELOCITY/BIAS covariance — destabilizes the takeoff
// transient: the re-inflated covariance puts too much weight on the thrust-contaminated
// accelerometer and POS_HOLD attitude diverges (pos_roll/pitch/flight crash). Only two
// strategies passed the whole suite: doing nothing, and inflating the ATTITUDE
// covariance alone. We adopt the latter: it honors the design intent (declare flight-
// uncertainty about attitude at ARM) yet stays stable, because attitude re-converges
// from gravity on the ground before takeoff. The position/velocity "ground is zero, not
// flight-representative" handoff is handled separately and precisely at the estimator release
// edge (the ToF sample above kEstimatorReleaseHeightM) by ImuTask's resetPositionVelocity (class-B, architecture §4); the bias is the
// same IMU in flight, so its ground estimate is kept. (CLAUDE.md: control changes are
// backed by simulation — the sweep is the evidence.)
//
// ARM での地上→飛行 共分散ハンドオフ — なぜ「姿勢のみ」で全リセットでないか。
// detailed_design §3 は当初 ARM時 ESKF 全リセットを求めた（地上の共分散収束は飛行を代表
// しない、という根拠）。SILS のリセットタイミング掃引（8方策×飛行スイート）で、字義通りの
// 全リセット — および位置/速度/バイアスの共分散の膨張 — は離陸過渡を不安定化すると判明:
// 再膨張した共分散がスラストが混入した加速度計に過大な重みを置き POS_HOLD 姿勢が発散
// （pos_roll/pitch/flight 墜落）。スイート全PASS は2方策のみ＝「何もしない」と「姿勢の共分散
// だけ膨張」。後者を採用: 設計意図（ARM で姿勢の不確かさ（共分散）をリセット）を満たしつつ安定 — 姿勢は
// 離陸前に地上で重力から再収束するため。位置/速度の「地上ゼロは飛行を代表しない」ハンドオフは
// 推定器の解除のエッジ（kEstimatorReleaseHeightM を超える ToF サンプル）で ImuTask の resetPositionVelocity が別途・正確に処理（クラスB, architecture §4）。
// バイアスは飛行中も同じ IMU ゆえ地上推定を保持。（CLAUDE.md: 制御変更はシミュレーションで裏付け。）
//
// @design detailed_design.md §3 — ARM: ESKF attitude-covariance inflation (not a full reset) [OK]
// @design architecture.md §4 — ground→flight covariance handoff (SILS-validated)            [OK]

/// Register the StateManager transition callbacks (called once at task start, after
/// init()). Each callback publishes reset commands on the estimator/controller/notify
/// command topics per the detailed_design §3 transition table; the resource-owning
/// tasks (ImuTask=estimator, ControlTask=controller, NotifyTask=LED/buzzer) consume them.
/// This is the single place that encodes the transition table and makes the state
/// machine the sole owner of transition resets (ImuTask/ControlTask have no edge detection
/// of their own).
/// StateManager の遷移コールバックを登録する（タスク開始時に init() 後1回）。各コールバックは
/// detailed_design §3 遷移表に従い推定器/制御器/通知の指令トピックにリセット指令を publish し、
/// リソース所有タスク（ImuTask=推定器, ControlTask=制御器, NotifyTask=LED/ブザー）が消費する。
/// ここが遷移表を符号化する唯一の場所で、遷移リセットの唯一の所有者は状態機械である
/// （ImuTask/ControlTask に独自のエッジ検出はない）。
///
/// @design architecture.md §4 — onExit/onEnter callbacks consolidate reset    [OK]
/// @design detailed_design.md §3 — state transition table                     [OK]
static void registerStateCallbacks(sf::StateManager& manager)
{
    using sf::FlightState;
    using sf::FlightMode;

    // onEnter — reset/init on entering the new state (detailed_design §3 onEnter column).
    // The (from, to) pair disambiguates transitions that share a destination.
    // onEnter — 新状態に入った時の reset/初期化（detailed_design §3 onEnter 列）。
    // (from, to) ペアで、行き先を共有する遷移を区別する。
    manager.onEnter([](FlightState from, FlightState to) {
        const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());
        switch (to) {
        case FlightState::IDLE_GROUND:
            if (from == FlightState::INIT || from == FlightState::IDLE_HELD) {
                // INIT → IDLE_GROUND: boot calibration. IDLE_HELD → IDLE_GROUND (placed
                // back down): re-calibration for re-fly readiness — the pre-arm check then
                // rejects ARM until calibration completes (requirements ②③). Both are
                // callback-driven (architecture §6).
                // INIT→IDLE_GROUND: 起動校正。IDLE_HELD→IDLE_GROUND（置き直し）: 再飛行
                // readiness のための再校正 — ARM前チェックが完了までARMを拒否（要件②③）。
                // どちらもコールバック駆動（architecture §6）。
                if (from == FlightState::IDLE_HELD) {
                    // Placed back down after handling a crashed craft: the estimator may carry
                    // a LATCHED gross attitude error from the crash — a tumble/inversion drives
                    // the attitude estimate far from truth, and the accel-attitude χ² gate then
                    // rejects the very correction that would fix it (the residual exceeds the
                    // gate forever), so it never self-rights. The craft is now KNOWN level and
                    // stationary on the ground, so a full ESKF reset re-seeds the attitude to
                    // level (identity) and re-inflates the covariance, clearing the latch — the
                    // missing half of re-fly readiness (SILS crash_refly surfaced this). INIT
                    // boots from a clean estimator (constructor reset), so it skips this.
                    // 墜落機を扱って置き直した直後: 推定器が墜落由来の大姿勢誤差を latch しうる ―
                    // タンブル/反転で姿勢推定が真値から大きく外れ、accel-attitude の χ² 判定が
                    // それを直す補正自体を棄却し（残差が判定しきい値を超え続ける）自己復帰しない。機体は
                    // 今 level・静止と既知ゆえ、ESKF 全リセットで姿勢を level（identity）へ再シード・
                    // 共分散を再膨張し latch を解除する ― 再飛行 readiness の欠けていた部分
                    // （SILS crash_refly が明らかにした）。INIT は構築時 reset で初期化済みの推定器
                    // から起動するため不要。
                    sf::estimator_command.publish(
                        {static_cast<uint8_t>(sf::EstimatorCmd::Reset), now, 0});
                }
                sf::estimator_command.publish(
                    {static_cast<uint8_t>(sf::EstimatorCmd::Recalibrate), now, 0});
            } else {
                // Return to ground from an armed/airborne state (DISARM / crash / land).
                // detailed_design §3: FLYING→IDLE_GROUND and LANDING→IDLE_GROUND do an
                // ESKF full reset (clear in-flight/diverged state — re-fly readiness,
                // requirement ①); ARMED_GROUND→IDLE_GROUND (disarm without flying) does
                // it too, because spinning propellers on the ground (ACRO/STABILIZE raw
                // throttle below TAKEOFF_THROTTLE_THRESH) can shake the estimate off and
                // latch the accel-attitude χ² gate (Issue #4) (§3 注10). Reset ONLY, never
                // Recalibrate, on these automatic paths: the calibration assumes a level
                // craft and nothing here can detect that (a tip-over / impact disarm can leave
                // it tilted), so a tilted calibration would inject gravity into the accel
                // bias. A human placing the craft down (IDLE_HELD→IDLE_GROUND) can, and
                // does recalibrate. imu_task re-seeds the boot calibration after the reset
                // (reseedCalibration), and reset() un-freezes the accel bias.
                // 武装/空中状態からの接地復帰（DISARM/墜落/着陸）。detailed_design §3:
                // FLYING→IDLE_GROUND と LANDING→IDLE_GROUND は ESKF を全リセット（飛行中・
                // 発散状態を一掃 — 再飛行 readiness 要件①）、ARMED_GROUND→IDLE_GROUND
                // （飛ばずに DISARM）も行う。地上でプロペラが回る（ACRO/STABILIZE の生
                // スロットルが TAKEOFF_THROTTLE_THRESH 未満）と推定が振動で外れ accel-attitude
                // の χ² 判定が latch しうるため（Issue #4、§3 注10）。これらの自動経路は
                // Reset のみで Recalibrate はしない: 校正は機体が水平である前提で、ここでは
                // それを検出できない（転倒・衝撃による DISARM では傾いていうる）ため、傾いた
                // まま校正すると重力成分が加速度バイアスに混入する。人が置き直す場合
                // （IDLE_HELD→IDLE_GROUND）は水平と分かるので再校正する。reset 後に imu_task が
                // 起動校正を再注入（reseedCalibration）し、reset() は加速度バイアスの凍結を解除する。
                if (from == FlightState::ARMED_GROUND) {
                    sf::estimator_command.publish(
                        {static_cast<uint8_t>(sf::EstimatorCmd::Reset), now, 0});
                } else if (sf::isAirborne(from)) {
                    sf::estimator_command.publish(
                        {static_cast<uint8_t>(sf::EstimatorCmd::Reset), now, 0});
                    // FLIP → IDLE_GROUND (DISARM/impact/emergency stop mid-maneuver):
                    // the maneuver window's accel-attitude-correction hold (onEnter
                    // FLIP, EstimatorCmd::HoldAttitudeCorrection) must be released even
                    // though we are NOT returning to FLYING — ControllerCmd::FlipComplete
                    // is deliberately NOT sent here (the existing Reset path above already
                    // covers the controller side; plan §4.3 FLIP→IDLE_GROUND row).
                    // FLIP → IDLE_GROUND（マニューバ中の DISARM/衝撃/緊急停止）: FLYING に
                    // 戻らなくても、マニューバ窓の加速度姿勢補正の停止（onEnter FLIP の
                    // EstimatorCmd::HoldAttitudeCorrection）は解除する必要がある —
                    // ControllerCmd::FlipComplete は意図的に発行しない（上の既存 Reset 経路が
                    // 制御器側を既にカバーする、plan §4.3 FLIP→IDLE_GROUND 行）。
                    if (from == FlightState::FLIP) {
                        sf::estimator_command.publish(
                            {static_cast<uint8_t>(sf::EstimatorCmd::ResumeAttitudeCorrection),
                             now, 0});
                    }
                    // A controlled landing (LANDING→IDLE_GROUND) ends at rest on the
                    // ground → freeze the bias to keep "ground = frozen" (reset un-froze
                    // it). The crash/emergency path (FLYING/TAKEOFF→IDLE_GROUND) leaves it
                    // un-frozen and re-freezes at the next ARM instead (detailed_design §3
                    // lists バイアスフリーズ only for LANDING→IDLE_GROUND).
                    // 制御着陸（LANDING→IDLE_GROUND）は地上静止で終わる → バイアスを凍結し
                    // 「地上=frozen」を保つ（reset が解除済み）。墜落/緊急経路（FLYING/
                    // TAKEOFF→IDLE_GROUND）は凍結せず次の ARM で再凍結する（detailed_design
                    // §3 はバイアスフリーズを LANDING→IDLE_GROUND にのみ記載）。
                    // [CANDIDATE] FreezeBias DROPPED (freeze mechanism broken — see ARM).
                    // if (from == FlightState::LANDING) {
                    //     sf::estimator_command.publish(
                    //         {static_cast<uint8_t>(sf::EstimatorCmd::FreezeBias), now});
                    // }
                }
                sf::notify_command.publish(
                    {static_cast<uint8_t>(sf::NotifyEvent::DisarmTone), now});
            }
            break;
        case FlightState::ARMED_GROUND:
            if (from == FlightState::IDLE_GROUND) {
                // ARM (detailed_design §3: 全PIDリセット、ESKF姿勢共分散の膨張、arm音):
                //  1. controller Reset — clear the PID integrators (no stale wind-up).
                //  2. estimator InflateCov(Attitude) — declare flight-uncertainty about the
                //     attitude (the ground convergence is re-asserted against gravity before
                //     takeoff). NOT a full reset / not pos-vel-bias — those destabilize the
                //     takeoff transient (see the header note: SILS sweep result).
                //  3. arm tone.
                // ARM（detailed_design §3: 全PIDリセット、ESKF姿勢共分散の膨張、arm音）:
                //  1. controller Reset — PID 積分器クリア。
                //  2. estimator InflateCov(Attitude) — 姿勢の飛行不確かさを宣言（地上収束は
                //     離陸前に重力で再主張される）。全リセットでも pos/vel/bias でもない — それらは
                //     離陸過渡を不安定化する（ヘッダ注記: SILS 掃引結果）。
                //  3. arm 音。
                sf::controller_command.publish(
                    {static_cast<uint8_t>(sf::ControllerCmd::Reset), 0, now, 0});
                sf::estimator_command.publish(
                    {static_cast<uint8_t>(sf::EstimatorCmd::InflateCov), now,
                     static_cast<uint16_t>(sf::CovScope::Attitude)});
                sf::notify_command.publish(
                    {static_cast<uint8_t>(sf::NotifyEvent::ArmTone), now});
            }
            break;
        case FlightState::LANDING:
            // Autonomous landing: tell the controller to take over (level attitude
            // + fixed descent, sticks ignored). Same "WHEN = state machine, HOW =
            // controller" split as the reset consolidation (architecture §4). The
            // landing override is cleared by the controller Reset at the next ARM.
            // 自動着陸: 制御器に引き継ぎを指示（水平姿勢＋固定降下、スティック無視）。
            // reset 集約と同じ「いつ=状態機械、どう=制御器」の分担（architecture §4）。
            // 着陸上書きは次の ARM の controller Reset で解除される。
            sf::controller_command.publish(
                {static_cast<uint8_t>(sf::ControllerCmd::Landing), 0, now, 0});
            break;
        case FlightState::TAKEOFF:
            // ALT_HOLD/POS_HOLD flight starts with an AUTO-takeoff:
            // ARM ITSELF enters TAKEOFF (no throttle input) after the spool dwell — in
            // these modes raw throttle→thrust makes no sense, so the controller climbs
            // the altitude cascade to the target (0.5m) with level attitude (POS: holds
            // the launch point) and reports capture to complete the takeoff. STABILIZE/
            // ACRO keep the manual throttle takeoff (no verb).
            // ALT_HOLD/POS_HOLD の飛行開始は「自動離陸」: ARM 自体が
            // （スロットル入力なしで）スプールドウェル後 TAKEOFF に入る — これらのモードでは
            // 生スロットル→推力は意味を持たないため、制御器が高度カスケードで目標（0.5m）まで
            // 水平姿勢（POS は発進点保持）で上昇し、捕捉を報告して離陸を完了させる。
            // STABILIZE/ACRO は手動スロットル離陸（verb なし）。
            if (g_state_manager.getMode() >= sf::FlightMode::ALT_HOLD) {
                sf::controller_command.publish(
                    {static_cast<uint8_t>(sf::ControllerCmd::Takeoff),
                     static_cast<uint8_t>(g_state_manager.getMode()), now, 0});
            }
            break;
        case FlightState::FLYING:
            if (from == FlightState::FLIP) {
                // FLIP → FLYING (completion OR abort-then-recover, both reported as
                // controller_status.flip_done — plan §4.3): NOT the TakeoffComplete
                // path below. ControllerCmd::FlipComplete tells the controller to
                // re-capture the PRE-flip position/altitude targets and reset the
                // altitude/position integrators (plan §4.1 onExit) — TakeoffComplete's
                // "capture the CURRENT altitude" semantics would instead re-anchor to
                // the post-flip altitude, defeating requirement F3 (altitude target =
                // the value captured at flip entry). Also resumes the estimator's
                // accel-attitude correction and lets it re-seed ToF (plan §3.6/§4.1).
                // FLIP → FLYING（完了 or 打ち切り後回復、いずれも controller_status.
                // flip_done として報告される — plan §4.3）: 下の TakeoffComplete 経路
                // ではない。ControllerCmd::FlipComplete は制御器に flip 開始「前」の
                // 位置/高度目標を取り直させ、高度・位置積分器をリセットさせる
                // （plan §4.1 onExit）— TakeoffComplete の「現在高度を捕捉」という
                // 意味では flip 後の高度に再アンカーされ要件 F3（高度目標=
                // flip 突入時に取り込んだ値）を満たさない。推定器の加速度姿勢補正も
                // 再開させ ToF を再取り込ませる（plan §3.6/§4.1）。
                sf::controller_command.publish(
                    {static_cast<uint8_t>(sf::ControllerCmd::FlipComplete), 0, now, 0});
                sf::estimator_command.publish(
                    {static_cast<uint8_t>(sf::EstimatorCmd::ResumeAttitudeCorrection), now, 0});
                break;
            }
            // Takeoff finished: the controller leaves the auto-takeoff climb and
            // engages the normal mode law (ALT_HOLD captures the current altitude).
            // Published for every mode — a manual STABILIZE takeoff also marks the
            // controller airborne, so a later in-flight switch to ALT/POS behaves
            // identically regardless of how the craft got airborne.
            // 離陸完了: 制御器は自動離陸の上昇を抜け、通常のモード則を係合する
            // （ALT_HOLD は現在高度を捕捉）。全モードで発行 — 手動 STABILIZE 離陸でも
            // 制御器を「空中」と記録し、以後の飛行中 ALT/POS 切替が離陸方法に
            // よらず同一挙動になる。
            sf::controller_command.publish(
                {static_cast<uint8_t>(sf::ControllerCmd::TakeoffComplete), 0, now, 0});
            break;
        // TAKEOFF → FLYING needs no class-A reset here. The "ESKF position/velocity reset"
        // of detailed_design §3 is the timing-critical ToF-synced vertical handoff (class B,
        // ImuTask::applyVerticalGroundHandoff) — a ~20 ms-late reset via this callback
        // degrades POS_HOLD attitude (architecture §4). The bias unfreeze is dropped: the
        // ESKF freeze mechanism (active_mask) is for permanent sensor-absence isolation, not
        // ground↔flight toggling, so bias estimation simply stays active in flight.
        // TAKEOFF→FLYING はここでのクラスA reset 不要。detailed_design §3 の「ESKF 位置/速度
        // リセット」はタイミング命の ToF 同期鉛直ハンドオフ（クラスB, ImuTask）— 本コールバック
        // 経由の ~20ms 遅れ reset は POS_HOLD 姿勢を劣化させる（architecture §4）。bias 解除は
        // 見送り: ESKF 凍結機構（active_mask）は恒久センサ不在の切り分け用で地上↔飛行トグル用でない
        // ため、バイアス推定は飛行中も単にアクティブのまま。
        case FlightState::FLIP:
            // Flip maneuver entry (FLYING → FLIP only — StateManager::requestFlip
            // gates this to C1). Hand the captured direction to the controller's
            // flip sequencer and stop the estimator's accel-attitude correction for
            // the maneuver window (plan §3.6/§4.1 onEnter: "推定器の加速度姿勢補正の
            // 停止"). Same "WHEN = state machine, HOW = controller/estimator" split
            // as every other transition callback here (architecture §4). The
            // sequencer itself (reading ControllerCommand.arg as FlipDirection) is
            // sf_controller_pid's responsibility — a later task.
            // 宙返りマニューバ突入（FLYING → FLIP のみ — StateManager::requestFlip が
            // C1 で判定）。捕捉した方向を制御器の列生成器へ渡し、マニューバ窓の間は
            // 推定器の加速度姿勢補正を止める（plan §3.6/§4.1 onEnter）。「いつ=状態
            // 機械、どう=制御器/推定器」の分担は本ファイルの他の遷移コールバックと
            // 同じ（architecture §4）。列生成器本体（ControllerCommand.arg を
            // FlipDirection として読む側）は sf_controller_pid の責務 — 後続タスク。
            sf::controller_command.publish(
                {static_cast<uint8_t>(sf::ControllerCmd::Flip), 0, now,
                 static_cast<uint8_t>(g_state_manager.getFlipDirection())});
            sf::estimator_command.publish(
                {static_cast<uint8_t>(sf::EstimatorCmd::HoldAttitudeCorrection), now, 0});
            break;
        default:
            break;
        }
    });

    // onModeChange — FLYING sub-mode switch: reconfigure the controller (resets the
    // relevant loops, captures hold targets). detailed_design §3 FLYING row.
    // onModeChange — FLYING サブモード切替: 制御器を再構成（該当ループ reset、保持目標捕捉）。
    manager.onModeChange([](FlightMode /*old_mode*/, FlightMode new_mode) {
        const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());
        sf::controller_command.publish(
            {static_cast<uint8_t>(sf::ControllerCmd::ModeChange),
             static_cast<uint8_t>(new_mode), now, 0});
    });
}

// -----------------------------------------------------------------------------
// FLIP button (Phase 3, flip-maneuver-plan.md §4.1/§9-6, F6): the controller's
// FLIP button requests the same maneuver as the API `flip` verb, direction
// chosen from stick deflection instead of a command-line token.
// FLIP ボタン（Phase 3, plan §4.1/§9-6, F6）: コントローラの FLIP ボタンは API
// flip verb と同じマニューバを、コマンド行トークンの代わりにスティック倒れ方向
// から選んで要求する。
//
// @design docs/plans/flip-maneuver-plan.md §4.1 / §9-6   [OK]
// @design detailed_design.md §3.1 — FLIP row, "Flip request" column [OK]
// -----------------------------------------------------------------------------

/// requestFlipManeuver — FLYING → FLIP entry point shared by the API `flip`
/// verb (ApiCmd::Flip, below) and the RC FLIP button (handled in the main
/// loop): both route through StateManager::requestFlip() via this one call
/// site, so there is a single place to change if the entry point ever needs
/// a shared side effect.
/// requestFlipManeuver — API の flip verb（下の ApiCmd::Flip）とコントローラの
/// FLIP ボタン（メインループ）が共有する FLYING→FLIP 突入口。どちらも
/// StateManager::requestFlip() をこの1箇所経由で呼ぶ — 共通の副作用が要る
/// ようになったときに直す場所を一本化する。
static void requestFlipManeuver(sf::StateManager& manager, sf::FlipDirection direction)
{
    manager.requestFlip(direction);
}

/// determineFlipButtonDirection — pick a flip direction from the current stick
/// deflection (plan §9-6). Whichever of roll/pitch has the larger magnitude
/// wins IF it exceeds `flip.button_stick_threshold`; sign follows the same
/// stick convention the controller already uses for POS_HOLD stick-reposition
/// velocity (pid_controller.cpp: v_right = +roll, v_fwd = -pitch) — roll>0
/// (right) = Right, roll<0 = Left, pitch>0 (commands nose-up / backward
/// travel) = Back, pitch<0 (nose-down / forward travel) = Forward. Below
/// threshold on both axes, falls back to `flip.button_default_direction`.
/// determineFlipButtonDirection — 現在のスティック倒れ方向から宙返り方向を選ぶ
/// （plan §9-6）。roll/pitch のうち絶対値が大きい方が `flip.button_stick_threshold`
/// を超えていればそちらを採用。符号は制御器が POS_HOLD のスティック再配置速度に
/// 既に使っている規約と同じ（pid_controller.cpp: v_right=+roll, v_fwd=-pitch）—
/// roll>0（右）=Right、roll<0=Left、pitch>0（機首上げ＝後方移動指令）=Back、
/// pitch<0（機首下げ＝前方移動指令）=Forward。両軸とも閾値未満なら
/// `flip.button_default_direction` を使う。
static sf::FlipDirection determineFlipButtonDirection()
{
    const sf::CommandSetpoint sp = sf::command_setpoint.latest();

    float threshold = 0.5f;
    sf::params::get_float("flip.button_stick_threshold", threshold);

    if (fabsf(sp.roll) >= fabsf(sp.pitch) && fabsf(sp.roll) > threshold) {
        return (sp.roll > 0.0f) ? sf::FlipDirection::Right : sf::FlipDirection::Left;
    }
    if (fabsf(sp.pitch) > threshold) {
        return (sp.pitch > 0.0f) ? sf::FlipDirection::Back : sf::FlipDirection::Forward;
    }

    int32_t default_dir = 1;   // Right — see params.cpp flip.button_default_direction
    sf::params::get_int("flip.button_default_direction", default_dir);
    if (default_dir < 0 || default_dir > 3) default_dir = 1;
    return static_cast<sf::FlipDirection>(default_dir);
}

/// A FLIP button press that is waiting for the controller's flip_ready (see
/// handleFlipButtonEdge). The direction is fixed at the press: it is the stick
/// position the pilot meant, not wherever the stick is when the window opens.
/// flip_ready（handleFlipButtonEdge 参照）を待っている FLIP ボタン押下。方向は
/// 押下時に確定する — 窓が開いた時のスティック位置ではなく、操縦者が意図した位置。
struct FlipButtonLatch {
    bool              pending     = false;
    uint32_t          deadline_us = 0;
    sf::FlipDirection direction   = sf::FlipDirection::Right;
};

/// Cancel a FLIP button press: log one line and play the error tone (the
/// pilot has no other feedback channel — the serial log is not at hand in flight).
/// FLIP ボタン押下を取り消す: ログ1行とエラー音（操縦者に他のフィードバック経路が
/// 無い — 飛行中にシリアルログは手元に無い）。
static void rejectFlipButton(const char* why)
{
    ESP_LOGI(TAG, "Flip button: rejected (%s)", why);
    sf::notify_command.publish({static_cast<uint8_t>(sf::NotifyEvent::FlipRejected),
                                static_cast<uint32_t>(esp_timer_get_time())});
}

/// handleFlipButtonEdge — called once per rising edge of the FLIP button
/// (PilotRequest.flip_button). Gates on the SAME normative condition as the
/// API (detailed_design.md §3.1 FLIP row: FLYING accepts, FLIP itself is
/// "busy", every other state rejects) plus the controller's execution-
/// condition fact (ControllerStatus.flip_ready, C2-C8). Unlike the API path
/// there is no reply channel, so every rejection is logged (one line) AND
/// sounded (error tone). The one transient reason, NotSteady (hover jitter —
/// on hardware: all bounds held only ~17 % of the time, longest window
/// 0.38 s), is not rejected at once but latched for flip.button_wait_ms
/// (serviceFlipButtonLatch starts the flip when a steady window opens).
/// Every other reason (Disabled, TooLow, BatteryLow, ...) will not clear by
/// itself within a second, so those reject immediately.
/// handleFlipButtonEdge — FLIP ボタンの立ち上がりエッジで1回呼ばれる。API と同じ
/// 規範条件（detailed_design.md §3.1 FLIP 行: FLYING で受理、FLIP 自身は
/// busy、他は拒否）に加え制御器の実行条件の事実（ControllerStatus.flip_ready,
/// C2-C8）で判定する。API と違い返答先が無いので、不成立は必ずログ1行「と」
/// エラー音で知らせる。一過性の理由 NotSteady（ホバーの揺れ — 実機では
/// 全条件が成立したのは約 17 % の時間、最長の窓 0.38 s）は即拒否せず
/// flip.button_wait_ms の間ラッチする（定常の窓が開けば serviceFlipButtonLatch が
/// 開始する）。他の理由（Disabled, TooLow, BatteryLow など）は 1 秒で自然に
/// 解消しないため即拒否する。
static void handleFlipButtonEdge(sf::StateManager& manager, FlipButtonLatch& latch)
{
    latch.pending = false;   // a new press supersedes an older waiting one / 新しい押下が古い待機を置き換える
    const sf::FlightState fs = manager.getState();
    if (fs == sf::FlightState::FLIP) {
        rejectFlipButton("busy");
        return;
    }
    if (fs != sf::FlightState::FLYING) {
        ESP_LOGI(TAG, "Flip button: not flying, state=%s", sf::flightStateName(fs));
        rejectFlipButton("not flying");
        return;
    }
    const sf::FlipDirection direction = determineFlipButtonDirection();
    const sf::ControllerStatus cs = sf::controller_status.latest();
    if (cs.flip_ready) {
        requestFlipManeuver(manager, direction);
        return;
    }
    const auto reason = static_cast<sf::FlipBlockReason>(cs.flip_block_reason);
    float wait_ms = 0.0f;
    sf::params::get_float("flip.button_wait_ms", wait_ms);
    if (reason != sf::FlipBlockReason::NotSteady || wait_ms <= 0.0f) {
        rejectFlipButton(sf::flipBlockReasonName(reason));
        return;
    }
    ESP_LOGI(TAG, "Flip button: waiting up to %.0f ms for a steady hover", static_cast<double>(wait_ms));
    latch.pending     = true;
    latch.direction   = direction;
    latch.deadline_us = static_cast<uint32_t>(esp_timer_get_time()) +
                        static_cast<uint32_t>(wait_ms * 1000.0f);
}

/// serviceFlipButtonLatch — called every StateTask cycle. Resolves a waiting
/// FLIP button press: start the flip as soon as flip_ready is true; cancel
/// (error tone) when the block reason is no longer the transient NotSteady,
/// when the deadline passes, or without notice when the craft is no longer FLYING
/// (the pilot is already doing something else).
/// serviceFlipButtonLatch — StateTask の毎周期に呼ぶ。待機中の FLIP ボタン押下を
/// 決着させる: flip_ready が true になったらすぐ開始。阻害理由が一過性の
/// NotSteady でなくなった、または期限が来たら取り消す（エラー音）。機体が FLYING
/// でなくなったときは通知せずに破棄する（操縦者は既に別の操作中）。
static void serviceFlipButtonLatch(sf::StateManager& manager, FlipButtonLatch& latch)
{
    if (!latch.pending) {
        return;
    }
    if (manager.getState() != sf::FlightState::FLYING) {
        latch.pending = false;
        return;
    }
    const sf::ControllerStatus cs = sf::controller_status.latest();
    if (cs.flip_ready) {
        latch.pending = false;
        requestFlipManeuver(manager, latch.direction);
        return;
    }
    const auto reason = static_cast<sf::FlipBlockReason>(cs.flip_block_reason);
    const bool expired = static_cast<int32_t>(static_cast<uint32_t>(esp_timer_get_time()) -
                                              latch.deadline_us) >= 0;
    if (reason != sf::FlipBlockReason::NotSteady) {
        latch.pending = false;
        rejectFlipButton(sf::flipBlockReasonName(reason));
    } else if (expired) {
        latch.pending = false;
        rejectFlipButton("NotSteady, wait expired");
    }
}

/// Edge/once bookkeeping for handleAttitudeMismatch().
/// handleAttitudeMismatch() のエッジ/1回限りの記録。
struct AttitudeMismatchTracker {
    bool previous_mismatch = false;   // Previous flag, for the rising edge / 前回値（立ち上がり用）
    bool self_healed       = false;   // Self-heal already used this IDLE_GROUND stay / 今回の滞在で使用済み
};

/// Act on system_status.attitude_mismatch (detected by ImuTask's TiltConsistencyMonitor,
/// INV-3: detection there, decision here). Only ground states act — never an airborne one:
///  - ARMED_GROUND: DISARM. Refusing the TAKEOFF transition would not stop liftoff in
///    ACRO/STABILIZE (thrust follows the throttle regardless of state), so the remedy is to
///    cut the motors; onEnter(IDLE_GROUND) from ARMED_GROUND then re-levels the estimator.
///  - IDLE_GROUND: on the rising edge, re-level with an estimator Reset ONLY (never
///    Recalibrate: the calibration assumes a level craft, which an automatic path cannot
///    know), and at most ONCE per IDLE_GROUND stay — a craft lying tilted would otherwise
///    re-trigger every ~1.5 s. If the mismatch persists, ARM stays rejected until a human
///    picks the craft up and places it down (IDLE_HELD→IDLE_GROUND recalibrates).
/// system_status.attitude_mismatch（ImuTask の TiltConsistencyMonitor が検出、INV-3: 検出は
/// あちら、判断はここ）に対処する。作用するのは地上状態のみ — 空中状態では決して動かない:
///  - ARMED_GROUND: DISARM。TAKEOFF 遷移を拒否しても ACRO/STABILIZE ではスロットルに推力が
///    追従して浮上を止められないので、モータを切る。ARMED_GROUND からの onEnter(IDLE_GROUND)
///    が推定器を再水平化する。
///  - IDLE_GROUND: 立ち上がりエッジで推定器 Reset のみで再水平化する（Recalibrate はしない:
///    校正は水平前提で、自動経路はそれを検出できない）。かつ IDLE_GROUND 滞在ごとに最大1回 —
///    傾いて横たわる機体で約1.5秒毎に再発火するのを防ぐ。不一致が続く場合は、人が持ち上げて
///    置き直す（IDLE_HELD→IDLE_GROUND で再校正）まで ARM は拒否され続ける。
///
/// @subscriber system_status
/// @design architecture.md INV-3 — detection (ImuTask) vs decision (here)           [OK]
/// @design architecture.md §4 — reset consolidation (state machine decides WHEN)    [OK]
/// @design detailed_design.md §3 注10 — attitude/gravity mismatch on the ground     [OK]
static void handleAttitudeMismatch(AttitudeMismatchTracker& tracker)
{
    const bool mismatch = sf::system_status.latest().attitude_mismatch;
    const sf::FlightState state = g_state_manager.getState();

    // The once-per-stay allowance is re-armed whenever the state is not IDLE_GROUND.
    // 1回限りの許可は、状態が IDLE_GROUND でない間に再装填される。
    if (state != sf::FlightState::IDLE_GROUND) {
        tracker.self_healed = false;
    }

    if (mismatch && state == sf::FlightState::ARMED_GROUND) {
        ESP_LOGW(TAG, "Disarmed on ground: attitude estimate disagrees with gravity");
        g_state_manager.requestDisarm();
    } else if (mismatch && !tracker.previous_mismatch && !tracker.self_healed &&
               state == sf::FlightState::IDLE_GROUND) {
        const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());
        sf::estimator_command.publish(
            {static_cast<uint8_t>(sf::EstimatorCmd::Reset), now, 0});
        tracker.self_healed = true;
        ESP_LOGW(TAG, "Attitude estimate disagrees with gravity → estimator reset (once per ground stay)");
    }
    tracker.previous_mismatch = mismatch;
}

/// Apply the requested flight mode on the mode-switch EDGE (and re-level it in IDLE_GROUND): the mode
/// arbitration of the NORMATIVE event x state table (detailed_design.md §3.1), including the rule that an edge
/// refused IN FLIGHT by a ToF-silence episode is CONSUMED.
/// モードスイッチの「エッジ」で要求された飛行モードを適用する（IDLE_GROUND ではレベル合わせも）: 規範の
/// イベント×状態の表（detailed_design.md §3.1）のモード調停。飛行中に ToF 出力停止のエピソードで拒否された
/// エッジは「消費」する規則を含む。
///
/// RE-LEVEL in IDLE_GROUND: parked and disarmed, the switch position
/// IS the truth. Without this, the crash-return mode reset (ground →
/// STABILIZE, a re-fly-safety rule) leaves the actual mode disagreeing
/// with a switch that never moved — no edge ever comes, the LED shows
/// STABILIZE while the pilot's switch says ACRO. Armed/flying states stay edge-only so a parked
/// transmitter can never override the API mid-flight.
/// IDLE_GROUND では「レベル合わせ」: 設置・非 ARM ならスイッチ位置こそが
/// 真。これが無いと墜落復帰のモードリセット（接地→STABILIZE、再飛行安全則）
/// の後、動いていないスイッチと実モードの不一致が固定化する — エッジは
/// 永遠に来ず、スイッチが ACRO でも LED は STABILIZE のまま。ARM 後・飛行中はエッジのみ＝放置送信機が飛行中の API
/// モードを覆せない性質は不変。
/// Mode arbitration — implements the NORMATIVE event×state table in
/// detailed_design.md §3.1 (モード調停表). Two rules:
///  EDGE:    a switch flip requests the mode; if the current state
///           rejects it (INIT/TAKEOFF/LANDING/FLIP/IDLE_HELD), prev_want
///           is NOT updated, so the edge PERSISTS and retries until a
///           state accepts it (e.g. a flip during the ~1 s TAKEOFF
///           window applies on reaching FLYING — hole #2 found while
///           writing the table; a flip during FLIP applies the same way
///           once FLIP → FLYING, plan §4.3 FLIP row — no extra code:
///           requestModeChange() simply excludes FLIP from
///           mode_change_allowed, same shape as TAKEOFF/LANDING).
///  RELEVEL: in IDLE_GROUND (parked + disarmed) the switch position
///           IS the truth — any mismatch re-applies it (covers the
///           crash-return STABILIZE reset under an un-moved switch —
///           hole #1, hardware LED bug).
/// Armed/flying states stay edge-only: a parked transmitter can never
/// override the API mode mid-flight.
/// モード調停 — detailed_design.md §3.1 の「規範」遷移表を写す。2 規則:
///  エッジ:   スイッチ反転で要求。現状態が拒否（INIT/TAKEOFF/LANDING/FLIP/
///            IDLE_HELD）なら prev_want を更新せず、エッジは「持続」して
///            受理される状態まで再試行（例: 約1秒の TAKEOFF 窓中の反転は
///            FLYING 到達時に適用 — 表の作成中に発見した抜け②。FLIP 中の
///            反転も同様に FLIP → FLYING 到達時に適用される、plan §4.3
///            FLIP 行 — 追加コード不要: requestModeChange() は単に FLIP を
///            mode_change_allowed から除くだけで TAKEOFF/LANDING と同型）。
///  再適用:   IDLE_GROUND（設置・非 ARM）ではスイッチ位置が真 — 不一致は
///            再適用（墜落復帰の STABILIZE リセット×不動スイッチ＝抜け①、
///            実機 LED バグ）。
/// ARM 後・飛行中はエッジのみ: 放置送信機は API モードを覆せない。
static void arbitrateFlightMode(sf::FlightMode want)
{
    static sf::FlightMode prev_want = sf::FlightMode::STABILIZE;
    const bool edge = (want != prev_want);
    const bool relevel =
        (g_state_manager.getState() == sf::FlightState::IDLE_GROUND) &&
        (want != g_state_manager.getMode());
    if (!edge && !relevel) {
        prev_want = want;
        return;
    }
    if (g_state_manager.requestModeChange(want)) {
        if (relevel && !edge) {
            ESP_LOGI(TAG, "Mode re-leveled to switch position");
        }
        prev_want = want;
        return;
    }
    if (g_state_manager.isModeRequestConsumed()) {
        // Refused IN FLIGHT by a ToF-silence episode: the edge is CONSUMED, not
        // retried. Retrying would switch to ALT_HOLD/POS_HOLD by itself at the
        // instant the ToF recovers, long after the pilot flipped the switch; the
        // pilot flips it again (CLI `status` shows modeblock: TofSwitchConsumed).
        // 飛行中に ToF 出力停止のエピソードで拒否: エッジは再試行せず「消費」する。
        // 再試行すると、パイロットがスイッチを入れてからずっと後の ToF 復帰の瞬間に
        // ALT_HOLD/POS_HOLD へパイロットの操作なしに切り替わる。パイロットが入れ直す（CLI `status` が
        // modeblock: TofSwitchConsumed を示す）。
        prev_want = want;
    }
    // Otherwise rejected: prev_want unchanged — the edge persists (see above).
    // それ以外の拒否時: prev_want 不変 — エッジは持続（上記参照）。
}

/// Collect the facts of ARMED_GROUND and ask takeoff_policy.hpp (decideArmedGroundTakeoff()) whether it must become TAKEOFF now: the judgement is the pure function's, StateTask only collects the facts (INV-3).
/// ARMED_GROUND の事実を集め、今 TAKEOFF にすべきかを takeoff_policy.hpp（decideArmedGroundTakeoff()）に問う: 判断は純関数のもので、StateTask は事実を集めるだけ（INV-3）。
/// @design detailed_design.md §3.1 — ARMED_GROUND -> TAKEOFF (auto: spool dwell; manual: throttle above the threshold, or the healthy ToF shows the craft off the floor) [OK]
static bool armedGroundTakeoffDue(uint32_t now_us, uint32_t armed_ground_since_us)
{
    sf::ArmedGroundFacts facts;
    facts.auto_takeoff            = sf::flightModeNeedsAltitude(g_state_manager.getMode());
    facts.spool_elapsed           = static_cast<int32_t>(now_us - armed_ground_since_us) >= static_cast<int32_t>(config::ARMED_GROUND_SPOOL_US);
    facts.throttle_past_threshold = sf::command_setpoint.latest().throttle > config::TAKEOFF_THROTTLE_THRESH;
    facts.lifted_off              = sf::tof_health.latest().lifted_off && !g_state_manager.isToFSilent();   // detected by ImuTask (INV-3), only a healthy ToF counts / ImuTask が検出（INV-3）。健全な ToF だけが数える
    return sf::decideArmedGroundTakeoff(facts);
}

/// Execute the TAKEOFF decision of takeoff_policy.hpp (decideTakeoff()): the judgement is the pure function's, StateTask only collects the facts and acts (INV-3).
/// takeoff_policy.hpp の TAKEOFF の判断（decideTakeoff()）を実行する: 判断は純関数のもので、StateTask は事実を集めて実行するだけ（INV-3）。
/// @design detailed_design.md §3.1 — TAKEOFF -> FLYING (manual: ToF airborne / auto: captured, no floor evidence, none latched; the latch is released by the craft leaving the floor) [OK]
/// @design detailed_design.md §3.1 — TAKEOFF -> IDLE_GROUND (auto: the healthy ToF shows the craft on the floor for 5 s) [OK]
/// @design detailed_design.md §3.1 — TAKEOFF -> LANDING (auto: the floor evidence is latched, not there now, after 5 s) [OK]
static void updateTakeoff(uint32_t now_us)
{
    sf::TakeoffFacts facts;
    facts.auto_takeoff       = sf::flightModeNeedsAltitude(g_state_manager.getMode());
    facts.airborne           = sf::system_status.latest().airborne;
    facts.controller_reached = sf::controller_status.latest().takeoff_reached;
    facts.floor_stays        = sf::tof_health.latest().floor_stays && !g_state_manager.isToFSilent();   // detected by ImuTask (INV-3), only a healthy ToF counts / ImuTask が検出（INV-3）。健全な ToF だけが数える
    facts.floor_seen         = sf::tof_health.latest().floor_seen;   // the latch of the evidence (ImuTask); not gated by the silence judgement, see ToFHealth / 証拠のラッチ（ImuTask）。出力停止の判定の条件にはしない（ToFHealth 参照）
    facts.floor_leaving      = sf::tof_health.latest().floor_leaving && !g_state_manager.isToFSilent();   // the craft is lifting off the floor now; only a healthy ToF counts / 機体は今、床を離れつつある。健全な ToF だけが数える
    facts.elapsed_us         = static_cast<uint32_t>(now_us - sf::system_mode.latest().state_since_us);   // the one clock of "time in this state" (StateManager::enterState); unsigned difference: correct across a wrap / 「この状態にいる時間」の唯一の時計。符号なしの差: 巻き戻りをまたいでも正しい
    switch (sf::decideTakeoff(facts)) {
    case sf::TakeoffAction::Complete:
        g_state_manager.notifyTakeoffComplete();   // → FLYING
        break;
    case sf::TakeoffAction::AbortDisarm:
        ESP_LOGW(TAG, "Auto-takeoff aborted: the healthy ToF has shown the craft on the floor for %u ms → DISARM",
                 static_cast<unsigned>(sf::limits::kAutoTakeoffNoLiftAbortUs / 1000u));
        g_state_manager.requestDisarm();   // in TAKEOFF a DISARM is the motor cut / TAKEOFF での DISARM はモータ停止
        break;
    case sf::TakeoffAction::Land:
        ESP_LOGW(TAG, "Auto-takeoff ended by a landing: the floor evidence is latched and not released after %u ms",
                 static_cast<unsigned>(sf::limits::kAutoTakeoffNoLiftAbortUs / 1000u));
        g_state_manager.notifyTakeoffEndedByLanding();   // → LANDING (a craft that the takeoff thrust did not lift is not lifted by the landing thrust) / LANDING（離陸の推力で浮かなかった機体は、着陸の推力でも浮かない）
        break;
    case sf::TakeoffAction::Continue:
        break;
    }
}

void StateTask(void* pvParameters)
{
    ESP_LOGI(TAG, "StateTask started");

    // Transition from INIT → IDLE_GROUND
    // INIT → IDLE_GROUNDへ遷移
    //
    // @design requirements.md §2 — INIT → IDLE_GROUND on init complete [OK]
    g_state_manager.init();

    // Register the transition callbacks that consolidate all reset processing
    // (architecture §4). Must be after init() — init() zeroes the callback counts.
    // 全リセット処理を集約する遷移コールバックを登録する（architecture §4）。init() の後で
    // 行う — init() はコールバック数をゼロにするため。
    registerStateCallbacks(g_state_manager);

    // Previous ARM switch state, for rising/falling edge detection across iterations.
    // 前回の ARM スイッチ状態（立上り/立下りエッジ検出用、反復間で保持）。
    bool prev_arm = false;
    // Previous FLIP button state (Phase 3), same rising-edge-only treatment as
    // ARM: held-down must not re-request (flip-maneuver-plan.md §4.1/§9-6).
    // 前回の FLIP ボタン状態（Phase 3）。ARM と同じ立ち上がりエッジのみの扱い:
    // 押しっぱなしで再要求しない（plan §4.1/§9-6）。
    bool prev_flip_button = false;
    FlipButtonLatch flip_button_latch;   // press waiting for a steady window / 定常の窓を待つ押下
    bool init_done = false;   // INIT → IDLE_GROUND done once / 初期化完了遷移を1回

    // Previous comm bind flag (pairing_complete.bound), for false→true edge detection.
    // We react to the EDGE (comm became bound) once, robustly to the SILS virtual clock
    // reading 0 (a timestamp-based sentinel would be unreliable there).
    // 前回の comm バインドフラグ（pairing_complete.bound）。false→true エッジ検出用。
    // SILS 仮想クロックが 0 を返しても頑健なよう、エッジ（comm がバインドした瞬間）に1回反応する。
    bool prev_bound = false;

    // ARMED_GROUND entry time, for the ALT/POS auto-takeoff spool/settle dwell
    // (config::ARMED_GROUND_SPOOL_US). prev_fs detects the entry edge.
    // ARMED_GROUND 突入時刻（ALT/POS 自動離陸のスプール/整定ドウェル用,
    // config::ARMED_GROUND_SPOOL_US）。prev_fs で突入エッジを検出する。
    uint32_t armed_ground_since_us = 0;
    sf::FlightState prev_fs = sf::FlightState::INIT;

    // Bench motor test bookkeeping: a test has run and its re-level is still owed,
    // and the last time motor_test was seen active (start of the quiet window).
    // ベンチ用モータテストの記録: テストが実行され再水平化が未実施か、および motor_test が
    // 最後に active だった時刻（静穏窓の起点）。
    bool     bench_test_pending        = false;
    uint32_t bench_test_quiet_since_us = 0;

    // Edge / once-per-stay bookkeeping for the attitude mismatch self-heal in IDLE_GROUND.
    // IDLE_GROUND の姿勢不一致の自己回復用の、エッジ/滞在ごと1回の記録。
    AttitudeMismatchTracker attitude_mismatch_tracker;

    while (true) {
        // =====================================================================
        // Wake on a failsafe notification OR every 20 ms to poll the pilot's RC
        // stream (the controller sends at 50 Hz). Still event-driven for alerts;
        // the periodic tick lets us edge-detect the ARM/mode switches the pilot
        // holds without each packet having to notify this task across components.
        // フェイルセーフ通知、または 20ms 毎にウェイクしてパイロットの RC 列をポーリング
        // （コントローラは 50Hz 送信）。アラートはイベント駆動のまま、周期ティックで ARM/
        // モードのエッジ検出を行う（各パケットがコンポーネント跨ぎで通知しなくて済む）。
        //
        // @design detailed_design.md §8 — StateTask: event-driven + 50 Hz RC poll [OK]
        // =====================================================================

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));


        // =====================================================================
        // INIT → IDLE_GROUND once the estimator is producing valid output, i.e.
        // sensors are up and fused (our "initialization complete" signal). Until
        // then ARM is correctly rejected (not IDLE_GROUND).
        // 推定器が有効出力を出したら（センサ立上り＋融合済み＝「初期化完了」信号）
        // INIT → IDLE_GROUND。それまで ARM は正しく拒否される（IDLE_GROUND でない）。
        // =====================================================================
        if (!init_done && sf::sensor_imu.latest().timestamp != 0) {
            g_state_manager.notifyInitComplete();
            init_done = true;
        }

        // =====================================================================
        // Process pilot requests (ARM edge + flight-mode selection). sf_comm
        // reports the switches as facts; StateManager makes the decisions (it
        // gates ARM to IDLE_GROUND and validates mode transitions internally).
        // パイロット要求（ARM エッジ＋飛行モード選択）を処理。sf_comm はスイッチを事実
        // として報告し、判断は StateManager が行う（ARM を IDLE_GROUND に限定し、モード
        // 遷移を内部で検証）。
        //
        // @design architecture.md §2 — detection reports, state management decides [OK]
        // =====================================================================

        sf::PilotRequest req = sf::pilot_request.latest();
        if (req.timestamp != 0) {                          // skip until a packet arrives
            // ARM is a TOGGLE on the rising edge — the controller's ARM control
            // is a momentary stick-press button, so the wire flag is 1 only
            // while held. Each PRESS toggles arm/disarm; the release does
            // nothing. (Level-follow semantics armed the craft only while the
            // button was held — ~100ms — verified wrong on hardware. The
            // proven firmware/vehicle uses this same press-toggle.)
            // ARM は立ち上がりエッジの「トグル」 — コントローラの ARM はスティック
            // 押し込みのモーメンタリボタンで、電文フラグは押している間だけ 1。
            // 「押すたび」に arm/disarm が切り替わり、離しても何も起きない。
            // （レベル追従だと押している間（~100ms）しか ARM されない — 実機で
            // 確認済みの誤り。実証済み firmware/vehicle も同じ押下トグル。）
            if (req.arm && !prev_arm) {
                if (sf::isArmed(g_state_manager.getState())) {
                    g_state_manager.requestDisarm();       // press while armed → DISARM
                } else {
                    g_state_manager.requestArm();          // press while idle → ARM
                }
            }
            prev_arm = req.arm;

            // FLIP button (Phase 3, plan §4.1/§9-6): rising edge only, same
            // press-toggle discipline as ARM above — held down must not
            // re-request, release-then-press-again requests the next one.
            // FLIP ボタン（Phase 3, plan §4.1/§9-6）: 上の ARM と同じ立ち上がり
            // エッジのみ — 押しっぱなしで再要求せず、離して再度押すと次の要求。
            if (req.flip_button && !prev_flip_button) {
                handleFlipButtonEdge(g_state_manager, flip_button_latch);
            }
            prev_flip_button = req.flip_button;
            serviceFlipButtonLatch(g_state_manager, flip_button_latch);

            // Derive the requested FlightMode from the mode switches (priority:
            // POS_HOLD > ALT_HOLD > ACRO > STABILIZE default), and apply it on
            // the switch EDGE only — a switch position is the pilot's intent at
            // the moment it was flipped, not a standing override. Level-apply
            // would let a parked transmitter revert a mode set by another
            // authority every 20 ms (found by SILS api_flight: the API set
            // POS_HOLD, the neutral RC reverted it to STABILIZE the instant
            // FLYING was reached → zero thrust → impact). Flipping the switch
            // mid-flight still changes the mode immediately — the pilot wins —
            // mirroring the controller's guidance cancel-on-stick-MOVEMENT rule.
            // モードスイッチから要求 FlightMode を導出（優先: POS>ALT>ACRO>STAB）し、
            // 「スイッチのエッジでのみ」適用する — スイッチ位置は倒した瞬間の意図で
            // あり、常時上書きではない。レベル適用だと放置された送信機が他権限の設定
            // モードを 20ms 毎に引き戻す（SILS api_flight が発見: API の POS_HOLD を
            // 中立 RC が FLYING 到達直後に STABILIZE へ戻し → 推力ゼロ → 墜落）。
            // 飛行中にスイッチを倒せば即座にモードが変わる — パイロット優先 — で、
            // 制御器の「スティックを動かしたら誘導解除」則と同じ思想。
            sf::FlightMode want = sf::FlightMode::STABILIZE;
            if (req.pos_hold)      want = sf::FlightMode::POS_HOLD;
            else if (req.alt_hold) want = sf::FlightMode::ALT_HOLD;
            else if (req.acro)     want = sf::FlightMode::ACRO;
            arbitrateFlightMode(want);
        }

        // =====================================================================
        // Button gestures (ButtonTask → button_event): a click toggles ARM/DISARM
        // on the GROUND only. The on-board button is an ARM action (requirements §2:
        // "ARM action (button or controller)"). We deliberately restrict the toggle to
        // IDLE_GROUND ↔ ARMED_GROUND: a single accidental short click must NOT cut the
        // motors in flight — an in-flight kill is a deliberate failsafe / controller
        // DISARM, not a button tap. requestArm()/requestDisarm() still validate
        // internally (pre-arm gates, armed-state check), so this is a request, not a
        // forced transition. The button reports the gesture as a fact; this task — the
        // sole transition authority — decides. Long-press gestures are reserved
        // (pairing / system reset) and ignored here.
        // ボタンジェスチャ（ButtonTask → button_event）: クリックは地上でのみ ARM/DISARM を
        // トグルする。機体ボタンは ARM 操作（要件§2「ARM 操作（ボタン or コントローラ）」）。
        // トグルを IDLE_GROUND↔ARMED_GROUND に意図的に限定する: 誤った単発の短押しが飛行中に
        // モータを切ってはならない — 飛行中のキルは意図的な failsafe/コントローラ DISARM で
        // あってボタンのタップではない。requestArm()/requestDisarm() は内部で検証する
        // （ARM前判定・armed 判定）ため、これは強制遷移でなく「要求」。ボタンはジェスチャを
        // 事実として報告し、唯一の遷移実行者である本タスクが判断する。長押しは予約
        // （ペアリング/システムリセット）でここでは無視する。
        //
        // @subscriber button_event
        // @design requirements.md §2 — ARM action (button or controller)   [OK]
        // @design architecture.md §2 — detection reports, state decides     [OK]
        // =====================================================================
        sf::ButtonEvent button;
        // =====================================================================
        // Network-API flight verbs (ApiTask → api_command, requirements §7
        // command receive; the CLI's arm / disarm / emergency / mode, CLITask →
        // api_command, use the same entry: detailed_design.md §3.1 "CLI input
        // columns"). Same authority split as button/pilot input: the API
        // reports facts, this task — through the StateManager — decides.
        // Takeoff composes the EXISTING proven chain: ground mode change →
        // requestArm (pre-arm gates incl. still-calibration apply) → the
        // auto-takeoff trigger (mode >= ALT_HOLD publishes ControllerCmd::Takeoff
        // on TAKEOFF entry). Emergency is an unconditional disarm — the same
        // motor-cut a pilot DISARM performs.
        // ネットワーク API の飛行 verb（ApiTask → api_command, requirements §7）。
        // ボタン/パイロット入力と同じ権限分担: API は事実を報告し、本タスクが
        // StateManager を通して判断する。Takeoff は「実績のある既存の鎖」の合成:
        // 地上モード変更 → requestArm（静止校正含む事前判定有効）→ 自動離陸
        // トリガ（mode≥ALT_HOLD の TAKEOFF 突入で ControllerCmd::Takeoff 発行）。
        // Emergency は無条件 DISARM — パイロット DISARM と同じモータ停止。
        sf::ApiCommand api_cmd;
        while (sf::api_command.read(api_cmd)) {
            switch (static_cast<sf::ApiCmd>(api_cmd.command)) {
            case sf::ApiCmd::Arm:
                g_state_manager.requestArm();
                break;
            case sf::ApiCmd::Disarm:
                g_state_manager.requestDisarm();        // ALT/POS in flight → auto-land
                break;
            case sf::ApiCmd::ArmManual:
                // CLI `arm`: ARM only in STABILIZE / ACRO (the mode condition is the StateManager's).
                // CLI の `arm`: STABILIZE / ACRO のときだけ ARM（モードの条件は StateManager の判断）。
                g_state_manager.requestArmManualMode();
                break;
            case sf::ApiCmd::SetManualMode:
                // CLI `mode`: one-shot request, the transmitter switch's edge memory (prev_want in
                // arbitrateFlightMode) is not touched; on the ground the relevel rule may put the
                // switch position back on the next cycle (detailed_design.md §3.1, CLI columns).
                // CLI の `mode`: 1 回限りの要求で、送信機スイッチのエッジの記憶（arbitrateFlightMode の
                // prev_want）には触れない。地上では不一致則が次の周期にスイッチ位置へ戻しうる
                // （detailed_design.md §3.1 の CLI の列）。
                g_state_manager.requestManualModeChange(static_cast<sf::FlightMode>(api_cmd.mode));
                break;
            case sf::ApiCmd::Emergency:
                g_state_manager.requestEmergencyStop(); // unconditional immediate cut
                break;
            case sf::ApiCmd::Takeoff: {
                // Set the (ALT/POS) mode and ARM; the auto-takeoff is then triggered by
                // the SAME path as a manual ARM — the takeoff sequencing below issues
                // notifyTakeoff() once ARMED_GROUND + mode>=ALT_HOLD have settled through
                // the spool dwell. Unifying here (rather than calling notifyTakeoff()
                // directly) means API and RC takeoff share one trigger and one dwell.
                // （ALT/POS）モードを設定して ARM する。自動離陸はその後、手動 ARM と「同じ」
                // 経路でトリガされる — 下の離陸シーケンスが ARMED_GROUND + mode>=ALT_HOLD が
                // スプールドウェルを経た時点で notifyTakeoff() を出す。ここで直接 notifyTakeoff()
                // を呼ばず統一することで、API と RC の離陸が1つのトリガ・1つのドウェルを共有する。
                // A refused ARM puts the previous mode back (requestArmForTakeoff).
                // 拒否された ARM は以前のモードに戻す（requestArmForTakeoff）。
                g_state_manager.requestArmForTakeoff(static_cast<sf::FlightMode>(api_cmd.mode));
                break;
            }
            case sf::ApiCmd::Land:
                g_state_manager.notifyLandingRequest();
                break;
            case sf::ApiCmd::Flip:
                // The requester (ApiTask cmdFlip) has already read
                // controller_status.flip_ready (execution conditions C2-C8, plan
                // §3.1/§4.4) and replied `error flip: <reason>` if it was false.
                // Re-checking it here ~20 ms later raced against conditions
                // sitting on their threshold (SILS --motor-delay 10:
                // ready at the API, not ready here, API replied "rejected").
                // StateManager judges C1 (FLYING) in requestFlip(); the controller
                // re-evaluates C2-C8 in onFlip() without blocking.
                // 要求元（ApiTask の cmdFlip）が既に controller_status.flip_ready
                // （実行条件 C2〜C8、plan §3.1/§4.4）を読み、偽なら `error flip: <理由>`
                // を返している。ここで約 20 ms 後に再判定すると、しきい値上の条件と
                // 競合する（SILS --motor-delay 10: API では成立、ここでは
                // 不成立で API が「rejected」を返した）。StateManager は requestFlip()
                // で C1（FLYING）を判断し、制御器が onFlip() で C2〜C8 を非停止で再評価する。
                requestFlipManeuver(g_state_manager, static_cast<sf::FlipDirection>(api_cmd.arg));
                break;
            case sf::ApiCmd::None:
            default:
                break;
            }
        }

        while (sf::button_event.read(button)) {
            const auto gesture = static_cast<sf::ButtonGesture>(button.gesture);
            if (gesture == sf::ButtonGesture::Click) {
                switch (g_state_manager.getState()) {
                case sf::FlightState::IDLE_GROUND:  g_state_manager.requestArm();    break;
                case sf::FlightState::ARMED_GROUND: g_state_manager.requestDisarm(); break;
                default: break;  // airborne / INIT / held: ignore a click (see note above)
                }
            } else if (gesture == sf::ButtonGesture::LongPress3s) {
                // Long-press 3 s = (re-)pair: discard the existing bind and re-enter
                // Pairing so a new transmitter can take over. requestPairing() is
                // internally gated to IDLE_GROUND/IDLE_HELD (ground or held in hand)
                // and is idempotent, so this is safe to call regardless of
                // the current state.
                // 長押し3秒 = （再）ペア: 既存バインドを破棄し Pairing に再突入して新しい
                // 送信機が引き継げるようにする。requestPairing() は内部で IDLE_GROUND/
                // IDLE_HELD（地上または手持ち）に限定され冪等なので、現在状態に
                // 関わらず安全に呼べる。
                g_state_manager.requestPairing();
            }
        }

        // =====================================================================
        // Takeoff sequencing: ARMED_GROUND → TAKEOFF → FLYING.
        // 離陸シーケンス: ARMED_GROUND → TAKEOFF → FLYING。
        //
        // ARMED_GROUND → TAKEOFF — split by mode:
        //   ALT_HOLD/POS_HOLD: ARM ITSELF triggers the auto-takeoff (no throttle input),
        //     after a short spool/settle dwell (ARMED_GROUND_SPOOL_US) so the ARM-time
        //     attitude-covariance inflation re-converges from gravity and the launch is
        //     not instantaneous. The pilot need not time the throttle stick (Tello-like).
        //   ACRO/STABILIZE: manual takeoff — throttle past TAKEOFF_THROTTLE_THRESH
        //     (raw throttle is thrust in these modes; no auto-takeoff), or the healthy ToF
        //     shows the craft off the floor (tof_health.lifted_off): a craft that rises at
        //     or below the threshold is in the air (takeoff_policy.hpp).
        // TAKEOFF → FLYING — also split:
        //   ALT/POS auto-takeoff: completes when the CONTROLLER captures its target
        //     altitude (controller_status.takeoff_reached) — decoupled from the ToF
        //     0.15m airborne edge of the ground flag (the ESKF vertical handoff has its own
        //     lower height, kEstimatorReleaseHeightM, ImuTask).
        //   ACRO/STABILIZE manual: completes on the ToF airborne detection
        //     (system_status.airborne).
        // Reaching FLYING unlocks requestModeChange.
        //
        // ARMED_GROUND → TAKEOFF — モード別:
        //   ALT_HOLD/POS_HOLD: ARM 自体が自動離陸をトリガ（スロットル入力不要）、短い
        //     スプール/整定ドウェル（ARMED_GROUND_SPOOL_US）後に。ARM 時の姿勢共分散膨張が
        //     重力から再収束し、打ち上げが即座にならないようにする。パイロットはスロットルの
        //     タイミングを計る必要がない（Tello 風）。
        //   ACRO/STABILIZE: 手動離陸 — スロットルが TAKEOFF_THROTTLE_THRESH 超
        //     （これらのモードでは生スロットルが推力。自動離陸なし）、または健全な ToF が
        //     機体は床を離れたと示す（tof_health.lifted_off）: 閾値以下で浮く機体は空中に
        //     いる（takeoff_policy.hpp）。
        // TAKEOFF → FLYING — これもモード別:
        //   ALT/POS 自動離陸: 制御器が目標高度を捕捉したとき完了
        //     （controller_status.takeoff_reached）— 接地フラグの ToF 0.15m 空中エッジとは分離。
        //     ESKF 鉛直ハンドオフは専用のより低い高さ kEstimatorReleaseHeightM（ImuTask）。
        //   ACRO/STABILIZE 手動: ToF 空中検知（system_status.airborne）で完了。
        // FLYING 到達で requestModeChange が解放される。
        //
        // @design requirements.md §2 — ARMED_GROUND→TAKEOFF→FLYING              [OK]
        // @design detailed_design.md §3 — ALT/POS auto-takeoff (ARM-triggered)  [OK]
        // =====================================================================

        const sf::FlightState fs = g_state_manager.getState();
        const uint32_t now_us = static_cast<uint32_t>(esp_timer_get_time());

        // Mark the ARMED_GROUND entry edge for the spool dwell timer.
        // スプールドウェル用に ARMED_GROUND 突入エッジを記録する。
        if (fs == sf::FlightState::ARMED_GROUND && prev_fs != sf::FlightState::ARMED_GROUND) {
            armed_ground_since_us = now_us;
        }
        prev_fs = fs;

        if (fs == sf::FlightState::ARMED_GROUND) {
            if (armedGroundTakeoffDue(now_us, armed_ground_since_us)) {
                g_state_manager.notifyTakeoff();   // → TAKEOFF (auto: after the spool dwell; manual: throttle, or the ToF shows the craft off the floor) / → TAKEOFF（自動: スプールの後、手動: スロットル、または ToF が機体は床を離れたと示す）
            }
        } else if (fs == sf::FlightState::TAKEOFF) {
            updateTakeoff(now_us);   // manual: ToF airborne; auto: 0.5 m captured, or the floor shown for 5 s / 手動: ToF が空中、自動: 0.5 m 捕捉、または床が 5 s 示された
        } else if (fs == sf::FlightState::FLIP) {
            // Flip sequencer reports completion OR abort-then-recovery the same way
            // (controller_status.flip_done), same shape as takeoff_reached above —
            // notifyFlipComplete() is itself a no-op unless state_ == FLIP, so no
            // separate edge-latch is needed (plan §4.3 FLIP → FLYING row).
            // 列生成器は完了と打ち切り後回復のどちらも同じフラグで報告する
            // （controller_status.flip_done）、上の takeoff_reached と同型 —
            // notifyFlipComplete() 自体が state_ != FLIP なら無操作なので、別途
            // エッジ検出は不要（plan §4.3 FLIP → FLYING 行）。
            if (sf::controller_status.latest().flip_done) {
                g_state_manager.notifyFlipComplete();  // → FLYING
            }
        }

        // =====================================================================
        // Ground-situation transitions from the ToF detector (system_status): the held
        // flag drives IDLE_GROUND ↔ IDLE_HELD (lifted / placed), and the landing flag
        // drives LANDING → IDLE_GROUND (landing complete). Detection lives in ImuTask
        // (it owns the ToF); the transition DECISION is here.
        // ToF 検出器（system_status）からの地上状況遷移: held フラグが IDLE_GROUND↔IDLE_HELD
        // （持上げ/設置）を、landing フラグが LANDING→IDLE_GROUND（着陸完了）を駆動する。検出は
        // ImuTask（ToF 所有）、遷移の判断はここ。
        //
        // @design requirements.md §2 — IDLE_GROUND ↔ IDLE_HELD, LANDING → IDLE_GROUND [OK]
        // @design architecture.md §2 — separate detection from decision               [OK]
        // =====================================================================
        const sf::SystemStatus status = sf::system_status.latest();
        if (fs == sf::FlightState::IDLE_GROUND || fs == sf::FlightState::IDLE_HELD) {
            g_state_manager.notifyIdleGroundHeld(status.held);
        } else if (fs == sf::FlightState::LANDING &&
                   sf::landingVerdictCounts(status.landing, status.verdict_state_since_us, sf::system_mode.latest().state_since_us)) {
            // Only a verdict judged in this very LANDING counts / この LANDING の中で判定されたものだけを数える（landingVerdictCounts()、takeoff_policy.hpp）
            g_state_manager.notifyLandingComplete();
        }

        // =====================================================================
        // Pairing: reflect sf_comm's bind status and auto-enter pairing when unpaired.
        // sf_comm publishes its bind status on pairing_complete (bound + learned MAC);
        // the StateManager owns the PairingState. A FRESH bound=true report → Paired.
        // While still NotPaired and on the ground OR held in hand we (auto-)enter
        // Pairing so a transmitter can discover us (mutual MAC learning) — an unpaired
        // vehicle powered on while being picked up should start advertising too, not
        // only once it is set down. requestPairing() is gated to IDLE_GROUND/IDLE_HELD
        // internally and idempotent, so calling it each cycle is safe. We process the
        // bind report BEFORE the auto-enter so a boot-restored bind takes precedence.
        // ペアリング: sf_comm のバインド状態を反映し、未ペアなら自動で Pairing に入る。
        // sf_comm は pairing_complete にバインド状態（bound + 学習MAC）を発行し、PairingState は
        // StateManager が所有する。新しい bound=true 報告 → Paired。まだ NotPaired かつ地上または
        // 手持ちなら自動で Pairing に入り、送信機が我々を発見できるようにする（相互 MAC 学習）——
        // 手に持ったまま電源を入れた未ペア機も、設置を待たず広告を始めるべきである。
        // requestPairing() は内部で IDLE_GROUND/IDLE_HELD に限定され冪等ゆえ毎周期呼んで安全。
        // 起動時の復元バインドが優先されるようバインド報告を自動突入より先に処理する。
        //
        // @subscriber pairing_complete
        // @design requirements.md §2 — PairingState, auto-enter on IDLE_GROUND/IDLE_HELD [OK]
        // @design architecture.md §4 — StateManager owns PairingState                    [OK]
        // =====================================================================
        const sf::PairingComplete bind = sf::pairing_complete.latest();
        if (bind.timestamp != 0) {                         // comm has reported its bind status
            const bool bound = bind.bound;
            if (bound && !prev_bound) {
                g_state_manager.notifyPairingComplete();   // false→true edge → Paired
            }
            prev_bound = bound;
            const sf::FlightState fs_now = g_state_manager.getState();
            if (!bound &&
                g_state_manager.getPairingState() == sf::PairingState::NotPaired &&
                (fs_now == sf::FlightState::IDLE_GROUND ||
                 fs_now == sf::FlightState::IDLE_HELD)) {   // ground or held
                g_state_manager.requestPairing();          // unpaired, ground/held → Pairing
            }
        }

        // =====================================================================
        // Bench motor test aftermath: re-level the estimator once a CLI motor test
        // (`motor test/all/sweep`, DISARMED only) has ended and the motors have been
        // quiet for config::MOTOR_TEST_SETTLE_US. Spinning propellers shake the IMU
        // while the craft sits still; the attitude estimate can drift past the
        // accel-attitude χ² gate, which then rejects the very correction that would
        // fix it — the same latch as the placed-back-down case in onEnter(IDLE_GROUND)
        // — and a later ARM would fly on that tilted estimate (seen on hardware: roll
        // 16° / pitch −33° and growing after a 10% sweep, accel reading level). The
        // craft is still level on the ground, so apply the same remedy: full ESKF
        // reset + re-calibration (the pre-arm check then waits for the calibration).
        // If the craft is not on the ground by then (held in hand), the owed re-level
        // is dropped: placing it back down (IDLE_HELD → IDLE_GROUND) does it anyway.
        // ベンチ用モータテストの後始末: CLI のモータテスト（`motor test/all/sweep`,
        // disarmed 限定）が終わり、モータが config::MOTOR_TEST_SETTLE_US 静止したら推定器を
        // 再水平化する。機体静止のままプロペラが回ると IMU が揺すられ、姿勢推定が
        // accel-attitude の χ² 判定を超えて外れると、それを直す補正自体が棄却され続ける
        // （onEnter(IDLE_GROUND) の置き直しケースと同じ latch）。その推定のまま ARM すると
        // 傾いた推定で飛ぶことになる（実機で確認: 10% スイープ後 roll 16°/pitch −33° で
        // なお増加、accel は水平）。機体は地上で水平のままなので同じ処置 ― ESKF 全リセット
        // ＋再キャリブ（プリアーム判定がキャリブ完了を待つ）― を行う。その時点で地上に
        // 無い（手持ち）なら未実施分は破棄: 置き直し（IDLE_HELD → IDLE_GROUND）が同処置を行う。
        //
        // @subscriber motor_test
        // @design architecture.md §4 — reset consolidation (state machine decides WHEN) [OK]
        // @design detailed_design.md §3 注9 — re-level after a bench motor test          [OK]
        // @design detailed_design.md §3 注9 — ARM blocked until re-level issued (StateManager) [OK]
        // =====================================================================
        {
            const sf::MotorTest bench = sf::motor_test.latest();
            const uint32_t bench_now_us = static_cast<uint32_t>(esp_timer_get_time());
            if (bench.active) {
                bench_test_pending        = true;
                bench_test_quiet_since_us = bench_now_us;
                g_state_manager.setBenchRelevelPending(true);   // block ARM / ARM を阻止
            } else if (bench_test_pending &&
                       (bench_now_us - bench_test_quiet_since_us) >= config::MOTOR_TEST_SETTLE_US) {
                bench_test_pending = false;
                // Cleared at issue time: from here the calibrated gate blocks ARM.
                // 発行時に解除: 以後は calibrated 判定が ARM を阻む。
                g_state_manager.setBenchRelevelPending(false);
                if (g_state_manager.getState() == sf::FlightState::IDLE_GROUND) {
                    sf::estimator_command.publish(
                        {static_cast<uint8_t>(sf::EstimatorCmd::Reset), bench_now_us, 0});
                    sf::estimator_command.publish(
                        {static_cast<uint8_t>(sf::EstimatorCmd::Recalibrate), bench_now_us, 0});
                    ESP_LOGI(TAG, "Bench motor test ended → estimator reset + recalibration");
                }
            }
        }

        // Attitude/gravity mismatch on the ground: disarm (ARMED_GROUND) / self-heal
        // (IDLE_GROUND, rising edge, once per stay). See handleAttitudeMismatch().
        // 地上での姿勢/重力の不一致: DISARM（ARMED_GROUND）/ 自己回復（IDLE_GROUND、
        // 立ち上がりエッジ）。handleAttitudeMismatch() 参照。
        handleAttitudeMismatch(attitude_mismatch_tracker);

        // =====================================================================
        // Process system alerts from failsafe
        // フェイルセーフからのシステムアラートを処理
        //
        // @design architecture.md §4 — FAILSAFE as event              [OK]
        // =====================================================================

        sf::SystemAlert alert;
        while (sf::system_alert.read(alert)) {
            g_state_manager.handleAlert(alert);

            // Mirror battery alerts onto notify_command so NotifyTask can sound the
            // buzzer. Notify cannot read system_alert (this task owns that shared
            // queue; a second reader would take failsafe events away from the consumer), so we forward.
            // 電池アラートを notify_command に転送し NotifyTask がブザーを鳴らせるように
            // する。Notify は system_alert を読めない (本タスクが所有する共有キューで、
            // 2 番目の読み手が failsafe のイベントを取ってしまい本来の受け手に届かない) ため、ここで転送する。
            if (alert.type == static_cast<uint8_t>(sf::AlertType::LOW_BATTERY) ||
                alert.type == static_cast<uint8_t>(sf::AlertType::USB_POWER)) {
                sf::notify_command.publish(
                    {static_cast<uint8_t>(sf::NotifyEvent::LowBattery),
                     static_cast<uint32_t>(esp_timer_get_time())});
            }
        }

        // =====================================================================
        // Drive time-deferred transitions (the comm-loss hover→LANDING grace,
        // requirements §9). Called every cycle: the failsafe raises COMM_LOST only
        // once (rising edge), so the deferred landing needs this periodic tick, not
        // another alert. No-op unless a timer is pending.
        // 時間遅延つき遷移を駆動（通信断のホバー→LANDING 猶予、要件§9）。毎周期呼ぶ:
        // failsafe は COMM_LOST を1回（立ち上がり）しか出さないので、遅延着陸には
        // アラート再来でなくこの周期ティックが要る。保留タイマが無ければ no-op。
        //
        // @design requirements.md §9 — comm loss: hover 3 s → LANDING   [OK]
        // =====================================================================
        g_state_manager.update(static_cast<uint32_t>(esp_timer_get_time()));
    }
}
