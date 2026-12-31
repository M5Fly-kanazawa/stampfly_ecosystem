/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file notify.cpp
 * @brief Notification manager implementation
 *        通知マネージャー実装
 *
 * @design architecture.md §2 — Notification (responsibility #14)       [OK]
 * @design architecture.md §5 — Notify data flow (LED/buzzer)           [OK]
 */

#include "notify.hpp"
#include "topics.hpp"
#include "params.hpp"   // low-battery LED threshold (safety.battery.low_v)
#include "esp_log.h"
#include "esp_timer.h"

static const char* TAG = "notify";

namespace sf {

// =============================================================================
// LED colours and patterns — matched to the LEDManager scheme of another flight-proven firmware.
// LED 色とパターン — 飛行実績のある別ファームの LEDManager 配色に合わせる。
//
// @design architecture.md §5 — Notify data flow (LED pattern per state) [OK]
// =============================================================================

// Named colours (RGB), so the table below has no magic numbers.
// 名前付き色（RGB）。下のテーブルにマジックナンバーを置かないため。
static constexpr LedColor kWhite       = {255, 255, 255};
static constexpr LedColor kGreen       = {0, 255, 0};
static constexpr LedColor kBlue        = {0, 0, 255};
static constexpr LedColor kCyan        = {0, 255, 255};
static constexpr LedColor kMagenta     = {255, 0, 255};
static constexpr LedColor kOrange      = {255, 128, 0};   // ALT_HOLD mode / 高度保持
static constexpr LedColor kYellowGreen = {128, 255, 0};   // STABILIZE mode / 姿勢安定
static constexpr LedColor kRed         = {255, 0, 0};     // autotune failed / autotune 失敗
// Yellow: the one hue no flight state, mode or alert uses (white/green/cyan/blue/magenta/orange/
// yellow-green/red/flip-orange are taken), so the ToF-silent warning is told apart by COLOUR, not only by
// its blink speed (orange fast blink looked like ALT_HOLD's orange and LANDING's orange).
// 黄: 飛行状態・モード・警告のどれも使っていない唯一の色相（白・緑・シアン・青・マゼンタ・オレンジ・
// 黄緑・赤・宙返りの橙は使用済み）。ToF 出力停止の警告を点滅の速さだけでなく「色」で区別する
// （オレンジ高速点滅は ALT_HOLD のオレンジや LANDING のオレンジと見分けにくかった）。
static constexpr LedColor kYellow      = {255, 255, 0};   // downward ToF silent / 下向き ToF 出力停止
// FLIP state colour — matches the original factory firmware's flip indicator
// (0xFF9933), deliberately distinct from LANDING's kOrange (0xFF8000) so the two
// sequence states are not confused at a glance (flip-maneuver-plan.md §4.1).
// FLIP 状態色 — 工場出荷ファームの宙返り表示（0xFF9933）に合わせる。LANDING の
// kOrange（0xFF8000）とは意図的に区別し、一見して2つのシーケンス状態を
// 混同しないようにする（plan §4.1）。
static constexpr LedColor kFlipOrange  = {0xFF, 0x99, 0x33};   // FLIP maneuver / 宙返り

// Blink timings [ms]. SOLID = always on (off_ms 0). / 点滅タイミング。SOLID は常灯。
static constexpr uint16_t kSolidOn = 1000, kSolidOff = 0;
static constexpr uint16_t kSlowOn  = 500,  kSlowOff  = 500;   // 1 Hz blink / 低速点滅
static constexpr uint16_t kFastOn  = 100,  kFastOff  = 100;   // 5 Hz blink / 高速点滅

// Flight-state LED table (colours of another flight-proven firmware): white(INIT)→green(IDLE)→green-blink(ARMED)→
// mode colour(FLYING)→orange-blink(LANDING)→flip-orange-fast-blink(FLIP). FLYING is
// replaced by flyingPattern().
// 飛行状態 LED テーブル（飛行実績のある別ファームの色）。FLYING は flyingPattern() が置き換える。
static const LedPattern kPatternTable[FLIGHT_STATE_COUNT] = {
    { kWhite,     kSolidOn, kSolidOff },  // INIT:         white solid     / 白 常灯（静置）
    { kGreen,     kSolidOn, kSolidOff },  // IDLE_GROUND:  green solid      / 緑 常灯（ARM可）
    { kCyan,      kFastOn,  kFastOff  },  // IDLE_HELD:    cyan fast blink  / シアン 高速点滅
    { kGreen,     kSlowOn,  kSlowOff  },  // ARMED_GROUND: green slow blink / 緑 低速点滅
    { kWhite,     kFastOn,  kFastOff  },  // TAKEOFF:      white fast blink / 白 高速点滅
    { kGreen,     kSolidOn, kSolidOff },  // FLYING:       (overridden by flight-mode colour)
    { kOrange,    kSlowOn,  kSlowOff  },  // LANDING:      orange slow blink/ オレンジ 低速点滅
    { kFlipOrange,kFastOn,  kFastOff  },  // FLIP:         orange fast blink/ 橙(0xFF9933) 高速点滅
};

// Overlay patterns (priority over the flight-state table, see computeActivePattern):
// オーバーレイ（飛行状態テーブルより優先、computeActivePattern 参照）:
static constexpr LedPattern kLowBatteryPattern = { kCyan,    kSlowOn, kSlowOff };  // 低電圧
static constexpr LedPattern kPairingPattern    = { kBlue,    kFastOn, kFastOff };  // 探索中
static constexpr LedPattern kCalibratingPattern= { kMagenta, kSlowOn, kSlowOff };  // 待機（校正/整定）
// Red SLOW blink = "estimate disagrees with gravity: pick the craft up and place it level".
// Deliberately unlike the fatal red FAST blink (sf_board) and the autotune-fail red fast blink.
// 赤の「低速」点滅 =「推定が重力と不一致: 持ち上げて水平に置き直す」。致命停止の赤「高速」
// 点滅（sf_board）や autotune 失敗の赤高速点滅とは意図的に区別する。
static constexpr LedPattern kTiltMismatchPattern = { kRed, kSlowOn, kSlowOff };
// Yellow FAST blink = "the downward ToF is silent (sensor stopped): on the ground ARM is refused;
// check the sensor / power-cycle; armed, the altitude is unknown". Yellow is used by nothing else.
// 黄の「高速」点滅 =「下向き ToF が出力停止（センサ停止）: 地上では ARM は拒否される。センサ確認・
// 電源再投入。ARM 中は高度が不明」。黄は他のどの表示にも使われない。
static constexpr LedPattern kTofSilentPattern = { kYellow, kFastOn, kFastOff };

// Below this voltage the sensor_power reading is "unknown" (power monitor absent or a
// failed read publishes 0) — do NOT show the low-battery LED for it.
// この電圧未満は sensor_power の読みが「不明」（電源モニタ不在 or 0 発行）— 低電圧表示しない。
static constexpr float kVoltageValidMin = 0.1f;

// -----------------------------------------------------------------------------
// init — initialize LED and buzzer HAL
// 初期化 — LEDとブザーHALを初期化
// -----------------------------------------------------------------------------
void Notify::init(const NotifyConfig& config)
{
    body_led_count_ = config.led_count;
    mcu_led_count_  = config.mcu_led_count;

    // Two independent WS2812 strips (see the class comment for the UI design):
    // body LEDs = flight-mode channel, MCU LED = system-state channel. The HAL
    // guards its own calls, so a failed init simply makes setColor() a no-op.
    // The MCU LED GPIO is also used by sf_board's FATAL halt path (fast red
    // blink) — that path never returns, so there is no runtime conflict.
    // 独立した 2 つの WS2812（UI 設計はクラスコメント参照）: 本体 LED=モード色
    // チャネル、MCU LED=システム状態チャネル。HAL が自前でガードするので init
    // 失敗時は setColor() が no-op になるだけ。MCU LED の GPIO は sf_board の
    // 致命停止経路（赤高速点滅）も使うが、あちらは戻らないため実行時競合はない。
    stampfly::LED::Config led_cfg{};
    led_cfg.gpio     = config.led_gpio;
    led_cfg.num_leds = config.led_count;
    body_led_.init(led_cfg);

    stampfly::LED::Config mcu_cfg{};
    mcu_cfg.gpio       = config.mcu_led_gpio;
    mcu_cfg.num_leds   = config.mcu_led_count;
    mcu_cfg.power_gpio = config.mcu_led_power_gpio;
    mcu_led_.init(mcu_cfg);

    // LEDC buzzer (timer separate from the motor's timer 0).
    // LEDC ブザー (モータのタイマ0とは別タイマ)。
    stampfly::Buzzer::Config buz_cfg{};
    buz_cfg.gpio         = config.buzzer_gpio;
    buz_cfg.ledc_channel = config.buzzer_ledc_channel;
    buz_cfg.ledc_timer   = config.buzzer_ledc_timer;
    buzzer_.init(buz_cfg);

    // Cache the low-battery LED threshold (params are loaded in Phase 3, before this
    // task runs). The value rarely changes at runtime, so a one-time read suffices.
    // 低電圧 LED 閾値をキャッシュ（params は Phase 3 で本タスク起動前に読込済）。実行時に
    // ほぼ変わらないので一度読めば十分。
    params::get_float("safety.battery.low_v", low_v_threshold_);

    // Restore the buzzer mute setting. The power-on chime (startTone, the
    // C5→E5→G5 melody of another flight-proven firmware) is NOT played here but DEFERRED ~2s
    // into update(): `sf flash` resets the chip and esptool enters download
    // mode within ~1s of the reboot — if that lands mid-melody, the LEDC PWM
    // state survives the download-mode entry and the buzzer drones for the
    // whole write. Playing at ~3s keeps the chime clear of that window (a
    // flash-bound reboot never reaches it). The "ready to arm" chime
    // (readyTone) still follows the boot calibration (NotifyEvent::Ready).
    // ブザーの mute 設定を復元する。起動音（startTone, 飛行実績のある別ファームの C5→E5→G5）は
    // ここでは鳴らさず update() 側で約2秒「遅延」させる: `sf flash` はチップを
    // リセットし、再起動から約1秒以内に esptool がダウンロードモードへ突入する —
    // それがメロディ再生中に重なると LEDC の PWM 状態がダウンロードモード突入後も
    // 残り、書き込み中ずっとブザーが鳴り続ける。約3秒時点での再生ならその窓に
    // 入らない（フラッシュ目的の再起動はそこまで到達しない）。「ARM 可能」音
    // （readyTone）は従来どおり起動校正完了に続く（NotifyEvent::Ready）。
    buzzer_.loadFromNVS();

    ESP_LOGI(TAG, "Notify initialized (body LED gpio=%d x%d, MCU LED gpio=%d, "
                  "buzzer gpio=%d)",
             config.led_gpio, config.led_count, config.mcu_led_gpio,
             config.buzzer_gpio);
}

/// True while armed with the downward ToF silent (the guarded failsafe_status of this cycle).
/// ARM 中に下向き ToF が出力停止しているとき true（この周期のガード済みの failsafe_status）。
bool Notify::tofSilentWhileArmed() const
{
    const FlightState state = static_cast<FlightState>(system_mode.latest().state);
    return isArmed(state) && tof_status_.tof_silent;
}

// -----------------------------------------------------------------------------
// computeStatePattern — system-state channel (MCU LED) by priority overlay.
// computeStatePattern — システム状態チャネル（MCU LED）。優先度オーバーレイ。
//
// Mirrors the LEDManager priority order of another flight-proven firmware:
//   autotune > low-battery > pairing > ARM-blocked (tilt / calibrating / re-level) > flight state.
// 飛行実績のある別ファームの LEDManager 優先度を踏襲: 低電圧 > ペアリング > 校正中 > 飛行状態。
// -----------------------------------------------------------------------------
// autotuneOverlay — highest-priority LED cue while an autotune is running/finishing.
// The buzzer is unreliable over motor noise in flight, so a solo pilot reads the
// autotune state on the LED: white fast blink = sweeping, green = applied OK, red =
// failed (gains kept). Shown on BOTH channels so it is unmissable on the craft.
// autotuneOverlay — autotune 中/終了直後の最優先 LED 合図。飛行中はモータ騒音でブザーが
// 当てにならないため、ソロ操縦者は LED で状態を読む: 白高速点滅=掃引中、緑=適用成功、
// 赤=失敗（ゲイン据え置き）。両チャネルに出して機体上で見逃さない。
bool Notify::autotuneOverlay(LedPattern& out) const
{
    switch (autotune_led_) {
        case 1: out = { kWhite, kFastOn, kFastOff }; return true;  // sweeping
        case 2: out = { kGreen, kFastOn, kFastOff }; return true;  // applied OK
        case 3: out = { kRed,   kFastOn, kFastOff }; return true;  // failed
        default: return false;
    }
}

/// On the ground with ARM blocked (reason published by StateManager — read, never re-derived):
/// tilt mismatch → red slow blink (act: place it level); calibrating / tilt check pending / bench
/// re-level → magenta slow blink (wait, keep still); downward ToF silent → yellow fast blink (act:
/// check the sensor). Returns true and fills `out` when one of them applies.
/// 地上で ARM 阻害中（理由は StateManager が発行 — 読むだけで再導出しない）: 傾き不一致 → 赤低速点滅
/// （操作: 水平に置き直す）、校正中/傾き判定待ち/ベンチ再水平化 → マゼンタ低速点滅（待つ・動かさない）、
/// 下向き ToF が出力停止 → 黄高速点滅（操作: センサを確認）。当てはまれば true を返し out に入れる。
bool Notify::armBlockOverlay(const SystemMode& mode, LedPattern& out) const
{
    if (static_cast<FlightState>(mode.state) != FlightState::IDLE_GROUND) return false;
    switch (static_cast<ArmBlock>(mode.arm_block)) {
        case ArmBlock::TiltMismatch:  out = kTiltMismatchPattern; return true;
        case ArmBlock::TofSilent:     out = kTofSilentPattern;    return true;
        case ArmBlock::Calibrating:
        case ArmBlock::TiltPending:
        case ArmBlock::BenchRelevel:  out = kCalibratingPattern;  return true;
        default:                      return false;   // Pairing/Battery shown earlier; None → table
    }
}

LedPattern Notify::computeStatePattern() const
{
    LedPattern at;
    if (autotuneOverlay(at)) return at;   // 0. autotune cue (highest priority)

    // 1. Low battery (cyan slow blink) — a VALID reading at/below the threshold.
    // 1. 低電圧（シアン低速点滅）— 有効な読みが閾値以下。
    const float voltage = sensor_power.latest().voltage;
    if (voltage > kVoltageValidMin && voltage <= low_v_threshold_) {
        return kLowBatteryPattern;
    }

    // 1b. Armed (or flying) with the downward ToF silent: yellow fast blink, same cue as the
    // on-ground ARM-blocked ToF case — the altitude is unknown. In ACRO/STABILIZE the pilot flies on.
    // 1b. ARM 中（飛行中）に下向き ToF が出力停止: 黄高速点滅（地上の ARM 阻害の ToF と同じ合図）
    // — 高度が不明。ACRO/STABILIZE ではパイロットは飛び続ける。
    if (tofSilentWhileArmed()) {
        return kTofSilentPattern;
    }

    // 2. Pairing (blue fast blink) — searching for a transmitter.
    // 2. ペアリング（青高速点滅）— 送信機を探索中。
    if (pairing_state.latest().state == static_cast<uint8_t>(PairingState::Pairing)) {
        return kPairingPattern;
    }

    // 3. On the ground, ARM blocked (the reason is read, never re-derived), see armBlockOverlay().
    // 3. 地上で ARM 阻害中（理由は読むだけで再導出しない）。armBlockOverlay() 参照。
    const SystemMode mode = system_mode.latest();
    const FlightState state = static_cast<FlightState>(mode.state);
    if (armBlockOverlay(mode, at)) return at;

    // 4. Flight state (table). The flight-mode colour lives on the BODY LEDs
    // (computeModePattern) — here FLYING is plain green solid.
    // 4. 飛行状態（テーブル）。モード色は本体 LED（computeModePattern）が担当 —
    // ここでは FLYING は緑の常灯。
    return getPattern(state);
}

// -----------------------------------------------------------------------------
// computeModePattern — flight-mode channel (body LEDs).
// Shows the ACTIVE flight mode (sub_mode) everywhere: the state machine accepts
// mode changes on the ground (IDLE_GROUND/ARMED_GROUND), so flipping the
// transmitter switch while parked changes the actual mode — and this LED —
// immediately. Solid = stationary on the ground, slow blink = airborne. Low
// battery overrides with cyan fast blink — the body LEDs are what the pilot
// sees in flight, so the urgent overlay must live here too.
// computeModePattern — フライトモードチャネル（本体 LED）。
// 常に「実モード」（sub_mode）を表示する: 状態機械が地上（IDLE_GROUND/ARMED_GROUND）
// でのモード変更を受理するため、設置中にスイッチを切り替えると実モードも —
// この LED も — 即座に変わる。常灯=地上静止、低速点滅=空中。低電圧はシアン
// 高速点滅で上書き — 飛行中にパイロットが見るのは本体 LED のため、緊急表示は
// こちらにも必要。
// -----------------------------------------------------------------------------
LedPattern Notify::computeModePattern() const
{
    LedPattern at;
    if (autotuneOverlay(at)) return at;   // autotune cue (body LED = seen in flight)

    // Urgent overlay: low battery (valid reading at/below threshold).
    // 緊急オーバーレイ: 低電圧（有効な読みが閾値以下）。
    const float voltage = sensor_power.latest().voltage;
    if (voltage > kVoltageValidMin && voltage <= low_v_threshold_) {
        return { kCyan, kFastOn, kFastOff };
    }

    // Urgent overlay: downward ToF silent while armed (the pilot sees the body LEDs in flight).
    // 緊急オーバーレイ: ARM 中に下向き ToF が出力停止（飛行中にパイロットが見るのは本体 LED）。
    if (tofSilentWhileArmed()) {
        return kTofSilentPattern;
    }

    const SystemMode mode = system_mode.latest();
    const FlightState state = static_cast<FlightState>(mode.state);

    // Booting: mirror INIT white until the system is up.
    // 起動中: システムが立ち上がるまで INIT の白をそのまま。
    if (state == FlightState::INIT) {
        return getPattern(state);
    }

    // Airborne: ACTIVE mode, slow blink — motion is signalled by blinking
    // (the ARM state on the ground stays visible on the MCU LED's state
    // channel, which blinks green for ARMED_GROUND).
    // 空中: 実モードの低速点滅 — 「動いている」ことを点滅で示す
    // （地上での ARM 状態は MCU LED の状態チャネルが緑点滅で表示）。
    if (isAirborne(state)) {
        return { modeColor(static_cast<FlightMode>(mode.sub_mode)),
                 kSlowOn, kSlowOff };
    }

    // On the ground (idle, held, or armed): ACTIVE mode (follows the switch),
    // solid — the craft is stationary, so the light is steady.
    // 地上（IDLE/手持ち/ARM 中）: 実モード（スイッチに追従）の常灯 — 機体が
    // 静止しているので灯りも静止。
    return { modeColor(static_cast<FlightMode>(mode.sub_mode)),
             kSolidOn, kSolidOff };
}

// -----------------------------------------------------------------------------
// modeColor — flight-mode colour (mode colours of another flight-proven firmware).
// modeColor — モード色（飛行実績のある別ファームのモード色）。
// -----------------------------------------------------------------------------
LedColor Notify::modeColor(FlightMode mode) const
{
    switch (mode) {
        case FlightMode::ACRO:      return kBlue;         // 青
        case FlightMode::STABILIZE: return kYellowGreen;  // 黄緑
        case FlightMode::ALT_HOLD:  return kOrange;       // オレンジ
        case FlightMode::POS_HOLD:  return kMagenta;      // マゼンタ
        default:                    return kGreen;
    }
}

/// Count down the boot mute window and play the deferred power-on chime once when it ends.
/// 起動ミュート窓をカウントダウンし、終わったら遅延させた起動音を 1 回鳴らす。
void Notify::playDeferredBootChime()
{
    // Boot mute window (flash-safety, see notify.hpp): while it counts down, ALL
    // buzzer tones are suppressed (playEvent/playTone). When it reaches 0, play the
    // deferred power-on chime once: standard (startTone) unless boot_melody_ selects
    // the workshop-only school chime (schoolChimeTone) — see notify.hpp for how that
    // selection is set. A flash-bound reboot enters download mode within the window,
    // so no LEDC tone is ever active when esptool resets the chip.
    //
    // ORDERING NOTE: this block runs BEFORE the ui_command drain later in update()
    // (below), so on any given cycle a UiCmd::BootMelody arriving THIS cycle would be
    // consumed one cycle too late to affect a countdown-zero firing on the SAME cycle.
    // That is harmless here: the workshop firmware publishes UiCmd::BootMelody exactly
    // once, right after topics_init() and before any task starts, so it is already
    // queued when this task's very first update() runs — boot_melody_ is set on cycle
    // 1, ~89 cycles before this countdown can reach 0 (~cycle 90). The vehicle firmware
    // never publishes UiCmd::BootMelody, so boot_melody_ stays 0 and this branch is
    // byte-for-byte the pre-existing vehicle behaviour.
    // 起動ミュート窓（フラッシュ安全、notify.hpp 参照）: カウントダウン中は全ブザー音を
    // 抑止（playEvent/playTone）。0 で遅延起動音を1回再生する: 標準（startTone）、ただし
    // boot_melody_ が workshop 専用の授業チャイム（schoolChimeTone）を選択している場合は
    // それを再生する — 選択の設定方法は notify.hpp 参照。フラッシュ目的の再起動は窓内に
    // ダウンロードモードへ入るため、esptool リセット時に鳴っている LEDC 音は無い。
    //
    // 順序についての注記: 本ブロックは後方の ui_command drain（下記）より先に実行されるため、
    // 「同じ周期に届いた」UiCmd::BootMelody は1周期遅れて反映され、同一周期のカウント
    // ダウン0成立には間に合わない。ここでは無害: workshop ファームは topics_init() 直後・
    // タスク起動前に一度だけ publish するため、本タスクの最初の update() が実行される時点で
    // 既にキュー投入済み — boot_melody_ は cycle 1 で設定され、本カウントダウンが 0 に
    // なり得る（≈cycle 90）約89周期前に間に合う。vehicle は UiCmd::BootMelody を publish
    // しないため boot_melody_ は 0 のままで、この分岐は vehicle の既存動作とバイト単位で
    // 同一のまま。
    if (boot_mute_countdown_ > 0 && --boot_mute_countdown_ == 0) {
        boot_melody_ == 1 ? buzzer_.schoolChimeTone() : buzzer_.startTone();
    }
}

// -----------------------------------------------------------------------------
// update — read system_mode topic, apply LED pattern
// 更新 — system_modeトピックを読み、LEDパターンを適用
// -----------------------------------------------------------------------------
void Notify::update()
{
    // The ToF-silence verdict of this cycle through the staleness guard (EVERY cycle).
    // この周期の ToF 出力停止の判定。鮮度のガードを通す（「毎周期」）。
    tof_status_ = tof_guard_.guard(static_cast<uint32_t>(esp_timer_get_time()), failsafe_status.latest());

    playDeferredBootChime();   // boot mute window countdown, then the power-on chime / 起動ミュート窓のカウントダウンと起動音

    // Autotune LED cue countdown (~30Hz): clear the overlay when it elapses. Running
    // (1) has a long safety timeout; the ok/fail flash (2/3) lasts ~4s.
    // autotune LED 合図のカウントダウン: 経過で解除。掃引中(1)は安全タイムアウト、終了(2/3)は約4s。
    if (autotune_led_ != 0 && autotune_led_ticks_ > 0 && --autotune_led_ticks_ == 0) {
        autotune_led_ = 0;
    }

    // Two independent LED channels (class comment): MCU LED = system state,
    // body LEDs = flight-mode colour (preview on the ground, active in the air).
    // Skipped entirely while a user override (ws::disable_led_task/led_color) is
    // active — the user has taken both channels over for a lesson demo.
    // 独立した 2 チャネル（クラスコメント参照）: MCU LED=システム状態、
    // 本体 LED=モード色（地上はプレビュー、空中は実モード）。ユーザーオーバーライド
    // （ws::disable_led_task/led_color）が有効な間は両チャネルとも描画をスキップする
    // — レッスンデモのためユーザーが両チャネルを占有している状態。
    if (user_override_) {
        setLeds(mcu_led_, mcu_led_count_, user_color_);
        setLeds(body_led_, body_led_count_, user_color_);
    } else {
        applyPattern(computeStatePattern(), mcu_channel_, mcu_led_, mcu_led_count_);
        applyPattern(computeModePattern(), body_channel_, body_led_, body_led_count_);
    }

    // Discrete notify events (ARM/DISARM tones, low-battery warning) arrive on the
    // notify_command queue. Notify is its ONLY consumer, so draining it here is
    // safe. We deliberately do NOT read system_alert — state_task owns that queue
    // (failsafe), and a shared FreeRTOS queue would have Notify consume its events.
    // 離散通知イベント（ARM/DISARM 音、低電圧警告）は notify_command キューで届く。
    // 消費者は Notify のみゆえここで drain して安全。system_alert は読まない —
    // それは state_task(failsafe) が所有する共有キューで、読むとイベントを消費し、state_task に届かなくなる。
    NotifyCommand cmd;
    while (notify_command.read(cmd)) {
        playEvent(static_cast<NotifyEvent>(cmd.event));
    }

    applyUiCommands();   // CLI → buzzer mute / LED brightness / user LED override / 通知の UI コマンド
}

/// Drain the UI commands (CLI → here): apply buzzer mute / LED brightness and persist to NVS.
/// UI コマンドを排出する（CLI → ここ）: ブザー mute / LED 輝度を適用し NVS に保存。
void Notify::applyUiCommands()
{
    // Topic-based so a future WiFi/UDP path can inject the same commands.
    // トピック経由ゆえ将来 WiFi/UDP からも同じコマンドを注入できる。
    UiCommand uic;
    while (ui_command.read(uic)) {
        switch (static_cast<UiCmd>(uic.command)) {
            case UiCmd::SoundMute:
                buzzer_.setMuted(uic.value != 0, /*save_to_nvs=*/true);
                break;
            case UiCmd::LedBrightness:
                // Same brightness for both channels; persist once (shared NVS key).
                // 両チャネル同輝度。保存は1回（NVS キーは共有）。
                body_led_.setBrightness(uic.value, /*save_to_nvs=*/true);
                mcu_led_.setBrightness(uic.value, /*save_to_nvs=*/false);
                break;
            case UiCmd::LedUserOverride:
                // value: 1 = user takes over both LED channels, 0 = release back
                // to normal state/mode pattern drawing (next update() cycle).
                // value: 1=ユーザーが両 LED チャネルを占有、0=通常の状態/モード
                // パターン描画へ復帰（次の update() 周期から）。
                user_override_ = (uic.value != 0);
                break;
            case UiCmd::LedUserColor:
                // Setting a color implies override on, matching the
                // workshop's ws::led_color() semantics (spec §1-2).
                // 色の指定は override も on にする（workshop の ws::led_color() と
                // 同じ意味付け、仕様 §1-2）。
                user_color_    = {uic.r, uic.g, uic.b};
                user_override_ = true;
                break;
            case UiCmd::BootMelody:
                // Workshop-only boot chime selection (0 = standard, 1 = school
                // chime), consumed by the boot-mute countdown block above on
                // this task's next cycle. See notify.hpp for the ordering
                // argument (selection lands well before the countdown fires).
                // workshop 専用の起動音選択（0=標準、1=授業チャイム）。上の起動
                // ミュートカウントダウンが次周期で参照する。順序の根拠は
                // notify.hpp 参照（カウントダウン成立より十分前に反映される）。
                boot_melody_ = uic.value;
                break;
            case UiCmd::None:
            default:
                break;
        }
    }
}

// -----------------------------------------------------------------------------
// playEvent — buzzer sequence for a discrete notify event (notify_command)
// playEvent — 離散通知イベント用のブザー（notify_command）
// -----------------------------------------------------------------------------
void Notify::playEvent(NotifyEvent event)
{
    // Boot mute window (flash-safety): drop every tone so none is mid-play when
    // esptool enters download mode. The calibration-start beep falls here; the
    // ready chime fires after calibration (~4s), past the window.
    // 起動ミュート窓（フラッシュ安全）: esptool のダウンロードモード突入時に音が鳴って
    // いないよう全音を捨てる。校正開始 beep はここに入る。ready 音は校正後（≈4秒）で窓外。
    if (boot_mute_countdown_ > 0) return;

    switch (event) {
        case NotifyEvent::ArmTone:     buzzer_.armTone();           break;
        case NotifyEvent::DisarmTone:  buzzer_.disarmTone();        break;
        case NotifyEvent::LowBattery:  buzzer_.lowBatteryWarning(); break;
        case NotifyEvent::Calibrating: buzzer_.beep();              break;
        case NotifyEvent::Ready:       buzzer_.readyTone();         break;
        case NotifyEvent::PairingMode: buzzer_.pairingTone();       break;
        case NotifyEvent::ArmRejected: buzzer_.errorTone();         break;
        case NotifyEvent::FlipRejected: buzzer_.errorTone();        break;
        case NotifyEvent::TofSilentWarn: buzzer_.errorTone();       break;
        // Buzzer + a parallel LED cue (LED is reliable over motor noise): white blink
        // while sweeping (safety timeout 30s), then green/red for ~4s. update() clears it.
        // ブザー＋並行 LED 合図（騒音に強い）: 掃引中は白点滅（安全 30s）、終了で緑/赤 約4s。
        case NotifyEvent::AutotuneStart: buzzer_.autotuneStartTone();
                                         autotune_led_ = 1; autotune_led_ticks_ = 900; break;
        case NotifyEvent::AutotuneOk:    buzzer_.autotuneOkTone();
                                         autotune_led_ = 2; autotune_led_ticks_ = 120; break;
        case NotifyEvent::AutotuneFail:  buzzer_.autotuneFailTone();
                                         autotune_led_ = 3; autotune_led_ticks_ = 120; break;
        case NotifyEvent::None:
        default:                                                    break;
    }
}

// -----------------------------------------------------------------------------
// playTone — play buzzer tone for alert event
// トーン再生 — アラートイベント用ブザートーンを再生
// -----------------------------------------------------------------------------
void Notify::playTone(AlertType type)
{
    // Maps a failsafe AlertType to a buzzer sound. Public helper for callers that
    // hold an alert directly; the periodic update() path uses notify_command/
    // playEvent so it does not consume the state_task-owned system_alert queue.
    // failsafe の AlertType をブザー音に対応づける公開ヘルパ。アラートを直接持つ
    // 呼び出し側用。周期 update() は notify_command/playEvent を使い、state_task が
    // 所有する system_alert キューを消費しない。
    // Boot mute window (flash-safety): no tone during esptool's download-mode entry.
    // 起動ミュート窓（フラッシュ安全）: esptool のダウンロードモード突入中は鳴らさない。
    if (boot_mute_countdown_ > 0) return;
    switch (type) {
        case AlertType::LOW_BATTERY:
        case AlertType::USB_POWER:     buzzer_.lowBatteryWarning(); break;
        case AlertType::COMM_LOST:
        case AlertType::IMPACT:
        case AlertType::ESKF_DIVERGED:
        case AlertType::GYRO_ANOMALY:  buzzer_.errorTone();         break;
        case AlertType::NONE:
        default:                                                    break;
    }
}

// -----------------------------------------------------------------------------
// getPattern — look up LED pattern by flight state
// パターン取得 — フライト状態でLEDパターンを検索
// -----------------------------------------------------------------------------
const LedPattern& Notify::getPattern(FlightState state) const
{
    uint8_t idx = static_cast<uint8_t>(state);
    if (idx >= FLIGHT_STATE_COUNT) {
        idx = 0;  // Fallback to INIT pattern / INITパターンにフォールバック
    }
    return kPatternTable[idx];
}

// -----------------------------------------------------------------------------
// applyPattern — toggle one LED channel based on on/off timing
// applyPattern — ON/OFFタイミングに基づき1チャネルのLEDを切り替え
// -----------------------------------------------------------------------------
void Notify::applyPattern(const LedPattern& pattern, LedChannelState& channel,
                          stampfly::LED& led, int count)
{
    uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);

    // Solid mode (off_ms == 0): always on
    // 常灯モード (off_ms == 0): 常にON
    if (pattern.off_ms == 0) {
        setLeds(led, count, pattern.color);
        return;
    }

    // Blink mode: toggle based on timing
    // 点滅モード: タイミングに基づき切り替え
    uint32_t period = channel.on ? pattern.on_ms : pattern.off_ms;
    if (now_ms - channel.last_toggle_ms >= period) {
        channel.on = !channel.on;
        channel.last_toggle_ms = now_ms;
        setLeds(led, count, channel.on ? pattern.color : LedColor{0, 0, 0});
    }
}

// -----------------------------------------------------------------------------
// setLeds — set every LED of one strip to one color (0xRRGGBB packed for the HAL)
// setLeds — 1 ストリップの全 LED を 1 色に（HAL 用に 0xRRGGBB へパック）
// -----------------------------------------------------------------------------
void Notify::setLeds(stampfly::LED& led, int count, const LedColor& color)
{
    // Apply the strip's brightness HERE: the HAL's brightness_ scaling lives in
    // LED::update(), but Notify drives the strips via setColor() (it never calls
    // update()), so without this the CLI `led <n>` brightness command — and the
    // ~12% default — would have no effect without any message and the LEDs would be at full
    // brightness (code_review M-4).
    // 輝度をここで適用する: HAL の brightness_ スケーリングは LED::update() にあるが、
    // Notify は setColor() 経路で駆動し update() を呼ばないため、これが無いと CLI
    // `led <n>` 輝度コマンド（と既定 ~12%）が無効化され LED が常時フル輝度になる (M-4)。
    const uint8_t bri = led.getBrightness();
    const uint8_t r = static_cast<uint8_t>(color.r * bri / 255);
    const uint8_t g = static_cast<uint8_t>(color.g * bri / 255);
    const uint8_t b = static_cast<uint8_t>(color.b * bri / 255);
    const uint32_t packed = (static_cast<uint32_t>(r) << 16) |
                            (static_cast<uint32_t>(g) << 8)  |
                             static_cast<uint32_t>(b);
    for (int i = 0; i < count; ++i) {
        led.setColor(static_cast<uint8_t>(i), packed);
    }
}

}  // namespace sf
