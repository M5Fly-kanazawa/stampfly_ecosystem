/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file cli_task.cpp
 * @brief CLI + parameter access task (USB serial console)
 *        CLI + パラメータアクセスタスク（USB シリアルコンソール）
 *
 * Owns the interactive serial console. Registers a small command set via the
 * ESP-IDF console registry — `param` (list/get/set/save), `status`, `reboot` — then
 * starts the USB REPL, which reads the serial line in its own task. Commands are
 * held in a static {name, help, func} table and registered in a loop (R6: registry
 * pattern, no extern global console pointer). The CLI is a ground/bring-up tool and
 * is not on the flight-critical path.
 *
 * 対話式シリアルコンソールを所有する。ESP-IDF コンソールレジストリに小さなコマンド集
 * （param(list/get/set/save)・status・reboot）を登録し、USB REPL を起動する。REPL は
 * 自前のタスクでシリアル行を読む。コマンドは静的な {name, help, func} テーブルに持ち、
 * ループで登録する（R6: レジストリパターン、extern グローバルのコンソールポインタを作らない）。
 * CLI は地上/ブリングアップ用ツールで、飛行クリティカル経路には載らない。
 *
 * @subscriber system_mode, sensor_power, sensor_health, pairing_state, pairing_complete,
 *             pairing_diag
 * @publisher button_event (CLI `pair` injects a LongPress3s gesture fact)
 * @publisher tof_merge_command (EXPERIMENT exp/tof-merge-20261123: CLI `tof merge` asks TofTask) / @subscriber tof_merge_status
 * @publisher api_command (CLI `arm` / `disarm` / `emergency` / `mode` publish a flight request; StateTask decides)
 * @design architecture.md §6 — CLITask: CLI + Parameters              [OK]
 * @design architecture.md §3 — R6 CLI command registry pattern         [OK]
 * @design detailed_design.md §8 — CLITask                            [OK]
 * @design detailed_design.md §3.1 — CLI input columns (arm / disarm / emergency / mode)  [OK]
 */

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>     // quaternion → euler for `status`/`sensor`

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_mac.h"       // esp_read_mac(ESP_MAC_WIFI_SOFTAP) for `mac` / `mac` の SoftAP BSSID 読み
#include "esp_console.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"   // internal-RAM free size for `status`
#include "nvs.h"       // wifi credentials (CLI writes, sf_comm reads at boot)
#include "lwip/sockets.h"   // TCP CLI server (requirements §7: CLI over TCP)
#include <cerrno>

#include "topics.hpp"
#include "barometric_height_estimator.hpp"   // kBaroHeightFlag* (the CLI shows the barometric height)
#include "tasks.hpp"      // flush_log_sink()
#include "params.hpp"
#include "flight_state.hpp"
#include "failsafe_status_guard.hpp"   // a stale failsafe_status reads as ToF silent
#include "config.hpp"
#include "nonfinite_guard.hpp"   // nonFiniteStageName() for `status`
#include "tof_silence_policy.hpp"   // flightModeNeedsAltitude(): why `arm` is refused (display only)
#include "tof_merge_policy.hpp"      // EXPERIMENT: `tof merge` argument rules / 実験用: `tof merge` の引数の規則
#include "tof_interrupt_policy.hpp"  // EXPERIMENT: `tof wait` argument rules / 実験用: `tof wait` の引数の規則
#include "driver/gpio.h"             // EXPERIMENT: `tof irq` reads the GPIO1 line levels / 実験用: `tof irq` が GPIO1 の線のレベルを読む

static const char* TAG = "CLITask";

namespace {

// =============================================================================
// Command handlers — signature int(int argc, char** argv) per esp_console.
// コマンドハンドラ — esp_console の int(int argc, char** argv) シグネチャ。
// =============================================================================

/// Find a registered parameter by name (linear scan over the params table).
/// 名前で登録パラメータを探す（params テーブルの線形走査）。
const sf::params::ParamEntry* findParam(const char* name)
{
    for (int i = 0, n = sf::params::count(); i < n; ++i) {
        const sf::params::ParamEntry* entry = sf::params::entry(i);
        if (entry != nullptr && std::strcmp(entry->name, name) == 0) {
            return entry;
        }
    }
    return nullptr;
}

/// Print one parameter's current value, formatted by its type.
/// パラメータ1件の現在値を型に応じて整形表示する。
void printParam(const sf::params::ParamEntry* entry)
{
    using sf::params::ParamType;
    switch (entry->type) {
    case ParamType::FLOAT: {
        float value = 0.0f;
        sf::params::get_float(entry->name, value);
        std::printf("%s = %.6g (float)\n", entry->name, value);
        break;
    }
    case ParamType::BOOL: {
        bool value = false;
        sf::params::get_bool(entry->name, value);
        std::printf("%s = %s (bool)\n", entry->name, value ? "true" : "false");
        break;
    }
    case ParamType::INT: {
        int32_t value = 0;
        sf::params::get_int(entry->name, value);
        std::printf("%s = %ld (int)\n", entry->name, static_cast<long>(value));
        break;
    }
    }
}

/// `param [list | get <name> | set <name> <value> | save]` — read/write parameters.
/// set_*() validates the range and runs the change callback (RAM only —
/// persistence is `param save`).
/// `param [list | get <name> | set <name> <value> | save]` — パラメータ読み書き。
/// set_*() は範囲検証・変更コールバックのみ（RAM 反映のみ — 永続化は
/// `param save`）。
int cmd_param(int argc, char** argv)
{
    if (argc < 2 || std::strcmp(argv[1], "list") == 0) {
        sf::params::list();
        return 0;
    }
    if (std::strcmp(argv[1], "save") == 0) {
        // Flash sector erase during the NVS commit disables the cache and
        // stalls the 400Hz IMU loop >10ms (verified on hardware: the ControlTask
        // watchdog fired during a bench save). Harmless disarmed; in flight it
        // would zero the motors for the stall — so refuse while armed. Live
        // tuning (param set → ReloadParams) works in flight; persist on the
        // ground afterwards.
        // NVS commit のフラッシュセクタ消去中はキャッシュが止まり 400Hz IMU ループが
        // 10ms 超ストールする（実機検証: ベンチ save 中に ControlTask ウォッチドッグ
        // 作動）。disarmed では無害だが飛行中はストール分モータがゼロになる — armed 中は
        // 拒否する。ライブチューニング（param set → ReloadParams）は飛行中も使え、
        // 永続化は着陸後に行えばよい。
        const sf::SystemMode mode = sf::system_mode.latest();
        if (sf::isArmed(static_cast<sf::FlightState>(mode.state))) {
            std::printf("refused: param save stalls the 400Hz loop (flash erase) — "
                        "land/disarm first\n");
            return 1;
        }
        sf::params::save();
        std::printf("params saved to NVS\n");
        return 0;
    }
    if (std::strcmp(argv[1], "reset") == 0) {
        // Restore compiled-in defaults (RAM + live reload via the change
        // callbacks). NVS is untouched until `param save`, so a reboot before
        // saving undoes the reset. Needed after a firmware update changes the
        // defaults: saved NVS values would otherwise keep overriding them.
        // コンパイル時既定値へ復元（RAM＋変更コールバックでライブ反映）。`param save`
        // までは NVS は変わらず、保存前に再起動すれば元に戻る。ファーム更新で既定値が
        // 変わった後に必要 — NVS の保存値が新既定値を覆い隠し続けるため。
        sf::params::reset_all();
        std::printf("all params reset to compiled defaults (RAM only). "
                    "run 'param save' (disarmed) to persist\n");
        return 0;
    }
    if (std::strcmp(argv[1], "get") == 0 && argc >= 3) {
        const sf::params::ParamEntry* entry = findParam(argv[2]);
        if (entry == nullptr) {
            std::printf("unknown param: %s\n", argv[2]);
            return 1;
        }
        printParam(entry);
        return 0;
    }
    if (std::strcmp(argv[1], "set") == 0 && argc >= 4) {
        const sf::params::ParamEntry* entry = findParam(argv[2]);
        if (entry == nullptr) {
            std::printf("unknown param: %s\n", argv[2]);
            return 1;
        }
        using sf::params::ParamType;
        bool ok = false;
        switch (entry->type) {
        case ParamType::FLOAT:
            ok = sf::params::set_float(entry->name, std::strtof(argv[3], nullptr));
            break;
        case ParamType::BOOL: {
            const bool value = (std::strcmp(argv[3], "1") == 0 ||
                                std::strcmp(argv[3], "true") == 0);
            ok = sf::params::set_bool(entry->name, value);
            break;
        }
        case ParamType::INT:
            ok = sf::params::set_int(
                entry->name, static_cast<int32_t>(std::strtol(argv[3], nullptr, 10)));
            break;
        }
        if (ok) {
            printParam(entry);
        } else {
            std::printf("set failed (out of range?): %s\n", entry->name);
        }
        return ok ? 0 : 1;
    }
    std::printf("usage: param [list | get <name> | set <name> <value> | save | reset]\n");
    return 0;
}

/// Human-readable PairingState name (NotPaired/Pairing/Paired).
/// PairingState の名前（NotPaired/Pairing/Paired）。
const char* pairingStateName(uint8_t state)
{
    switch (static_cast<sf::PairingState>(state)) {
        case sf::PairingState::Pairing: return "Pairing";
        case sf::PairingState::Paired:  return "Paired";
        default:                        return "NotPaired";
    }
}

/// Convert an attitude quaternion [w,x,y,z] to roll/pitch/yaw in DEGREES (ZYX).
/// 姿勢クォータニオン [w,x,y,z] を roll/pitch/yaw（度, ZYX）へ変換する。
void quatToEulerDeg(const float q[4], float& roll, float& pitch, float& yaw)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float kRad2Deg = 57.29578f;
    roll  = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * kRad2Deg;
    float sinp = 2.0f * (w * y - z * x);
    sinp = (sinp > 1.0f) ? 1.0f : (sinp < -1.0f ? -1.0f : sinp);  // clamp for asin
    pitch = std::asin(sinp) * kRad2Deg;
    yaw   = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * kRad2Deg;
}

/// Short operator-facing description of an ARM-block reason (for `status`).
/// ARM 阻害理由の操作者向け短い説明（`status` 用）。
const char* armBlockDescription(sf::ArmBlock block)
{
    switch (block) {
        case sf::ArmBlock::Pairing:      return "pairing in progress";
        case sf::ArmBlock::Battery:      return "battery low / USB power";
        case sf::ArmBlock::Calibrating:  return "boot calibration running - keep still";
        case sf::ArmBlock::BenchRelevel: return "bench motor test / re-level - wait";
        case sf::ArmBlock::TiltPending:  return "tilt check pending - keep still";
        case sf::ArmBlock::TiltMismatch: return "tilt mismatch - place level";
        case sf::ArmBlock::TofSilent:    return "downward ToF silent / not re-acquired - check the sensor, wait ~1 s after it returns";
        case sf::ArmBlock::None:
        default:                         return "none";
    }
}

/// Short operator-facing description of a flight-mode refusal reason (for `status`).
/// フライトモード拒否理由の操作者向け短い説明（`status` 用）。
const char* modeBlockDescription(sf::ModeBlock block)
{
    switch (block) {
        case sf::ModeBlock::TofSilent: return "ALT_HOLD/POS_HOLD need the downward ToF - silence episode in progress; applies by itself when it ends";
        case sf::ModeBlock::TofSwitchConsumed:
            return "ALT_HOLD/POS_HOLD refused IN FLIGHT (ToF silence) - the switch request was consumed: flip the switch again after the ToF recovers";
        case sf::ModeBlock::None:
        default:                       return "none";
    }
}

/// Short operator-facing description of a FLIP block reason (for `status`).
/// FLIP 阻害理由の操作者向け短い説明（`status` 用）。
const char* flipBlockDescription(sf::FlipBlockReason reason)
{
    switch (reason) {
        case sf::FlipBlockReason::NotFlying:          return "not flying";
        case sf::FlipBlockReason::TooLow:             return "too low - climb above flip.min_height_m";
        case sf::FlipBlockReason::NotSteady:          return "not steady - hold still (tilt/rate/velocity)";
        case sf::FlipBlockReason::BatteryLow:         return "battery low";
        case sf::FlipBlockReason::EstimatorUnhealthy: return "estimator / ToF not valid";
        case sf::FlipBlockReason::Cooldown:           return "cooldown after the previous flip";
        case sf::FlipBlockReason::Busy:               return "flip in progress";
        case sf::FlipBlockReason::SourceConflict:     return "excitation active";
        case sf::FlipBlockReason::Disabled:           return "disabled - param set flip.enable 1";
        case sf::FlipBlockReason::None:
        default:                                      return "none";
    }
}

/// `status`, first part: state, mode, armed, pairing, attitude, altitude, battery, sensors.
/// `status` の前半: 状態、モード、ARM、ペアリング、姿勢、高度、電池、センサ。
static void printStatusBasics(const sf::SystemMode& mode)
{
    const sf::PowerData power = sf::sensor_power.latest();
    const sf::SensorHealth health = sf::sensor_health.latest();
    const sf::PairingStatus pairing = sf::pairing_state.latest();
    const sf::StateEstimate est = sf::estimate_state.latest();
    float roll, pitch, yaw;
    quatToEulerDeg(est.attitude, roll, pitch, yaw);
    std::printf("state   : %s\n",
                sf::flightStateName(static_cast<sf::FlightState>(mode.state)));
    std::printf("mode    : %s\n",
                sf::flightModeName(static_cast<sf::FlightMode>(mode.sub_mode)));
    std::printf("armed   : %s\n", mode.armed ? "yes" : "no");
    std::printf("pairing : %s\n", pairingStateName(pairing.state));
    std::printf("attitude: roll %.1f  pitch %.1f  yaw %.1f  deg\n", roll, pitch, yaw);
    std::printf("altitude: %.2f m (ESKF)\n", -est.position[2]);  // NED: up = -z
    std::printf("battery : %.2f V, %.0f mA\n", power.voltage, power.current);
    std::printf("sensors : present=0x%02X healthy=0x%02X\n",
                health.present_mask, health.healthy_mask);
}

/// `status`, second part: why ARM / a mode request / the downward ToF is refused or silent.
/// `status` の中盤: ARM・モード要求・下向き ToF が拒否または出力停止の理由。
static void printStatusRefusals(const sf::SystemMode& mode)
{
    // Pre-arm: the ESP_LOGW "ARM rejected" lines go to the serial console only, so show the
    // published reason (StateManager::evaluateArmBlock, SystemMode.arm_block) — what a WiFi
    // (TCP) CLI user sees to understand why ARM is refused. Read-only fact display.
    // ARM 前判定: ESP_LOGW の "ARM rejected" はシリアルにしか出ないため、発行済みの理由
    // （StateManager::evaluateArmBlock、SystemMode.arm_block）を表示する — WiFi（TCP）CLI の
    // 利用者が ARM 拒否の理由を知る手段。読み取り専用の事実表示。
    const auto block = static_cast<sf::ArmBlock>(mode.arm_block);
    if (block == sf::ArmBlock::None) {
        std::printf("prearm  : ready\n");
    } else {
        std::printf("prearm  : BLOCKED (%s)\n", armBlockDescription(block));
    }

    // Flight-mode refusal reason (SystemMode.mode_block): shown only while a refused request is
    // pending (an ALT_HOLD/POS_HOLD request while the downward ToF is silent).
    // フライトモード拒否の理由（SystemMode.mode_block）: 拒否された要求があるときだけ表示する
    // （下向き ToF の出力停止中の ALT_HOLD・POS_HOLD 要求）。
    const auto mode_block = static_cast<sf::ModeBlock>(mode.mode_block);
    if (mode_block != sf::ModeBlock::None) {
        std::printf("modeblock: REFUSED (%s)\n", modeBlockDescription(mode_block));
    }
    // The ToF-silence episode, with the age of the failsafe_status stamp (a status nobody refreshes reads
    // as silent). Stateless: the stamp's age is computed here, so this command observes nothing and the two
    // CLI tasks (serial, TCP) share no guard state.
    // ToF 出力停止のエピソードと、failsafe_status の時刻印の経過（誰も更新しない状態は出力停止と読む）。
    // 状態を持たない: 時刻印の経過をここで計算するので、このコマンドは何も観測せず、2 つの CLI タスク
    // （シリアル・TCP）は保護の状態を共有しない。
    const sf::FailsafeStatus tof_status = sf::failsafe_status.latest();
    const uint32_t now_us = static_cast<uint32_t>(esp_timer_get_time());
    const bool stale = sf::isFailsafeStatusStaleForDisplay(now_us, tof_status.timestamp);
    if (tof_status.tof_silent || stale) {
        const sf::ToFSilenceReason reason = stale ? sf::ToFSilenceReason::StatusStale
                                                  : static_cast<sf::ToFSilenceReason>(tof_status.tof_reason);
        std::printf("tof     : SILENT - %s (altitude not vouched for; status stamp age %d ms)\n",
                    sf::toFSilenceReasonName(reason),
                    static_cast<int>(sf::timestampAgeUs(now_us, tof_status.timestamp) / 1000));
    }
}

/// Microseconds per millisecond (the loop timing is kept in microseconds, shown in milliseconds).
/// 1 ミリ秒あたりのマイクロ秒（周期は µs で保持し、ms で表示する）。
static constexpr double kMicrosecondsPerMillisecond = 1000.0;

/// Microseconds per second (the first-detection time is kept in microseconds, shown in seconds).
/// 1 秒あたりのマイクロ秒（最初の検出の時刻は µs で保持し、秒で表示する）。
static constexpr double kMicrosecondsPerSecond = 1000000.0;

/// One line of the 400Hz loop timing: the cycles counted, the longest period between two wakes, the
/// wakes later than 1.5 periods (a missed 400Hz tick), and the longest/over-budget busy time.
/// 400Hz ループ周期の 1 行: 数えた周期、連続する周期の実行開始の最長の間隔、1.5 周期を超えて始まった実行開始（400Hz ティックの
/// 取りこぼし）、最長の処理時間と 1 周期を超えた回数。
static void printLoopTimingLine(const char* task_name, const char* scope_name, uint32_t cycles,
                                uint32_t period_max_us, uint32_t late_count, uint32_t busy_max_us,
                                uint32_t over_budget_count)
{
    std::printf("          %-7s %-5s: cycles %lu, period max %.2f ms, late %lu, busy max %.2f ms, over budget %lu\n",
                task_name, scope_name, static_cast<unsigned long>(cycles),
                static_cast<double>(period_max_us) / kMicrosecondsPerMillisecond, static_cast<unsigned long>(late_count),
                static_cast<double>(busy_max_us) / kMicrosecondsPerMillisecond, static_cast<unsigned long>(over_budget_count));
}

/// `status`, loop part: how well ImuTask and ControlTask keep the 2.5 ms period (since boot; the
/// "armed" row counts only the cycles that began while armed).
/// `status` のループ部分: ImuTask と ControlTask が 2.5 ms の周期をどれだけ守れているか（起動以降。
/// 「armed」の行は ARM 中に始まった周期だけ）。
static void printLoopTiming()
{
    const sf::LoopTiming imu     = sf::imu_loop_timing.latest();
    const sf::LoopTiming control = sf::control_loop_timing.latest();
    if (imu.cycles == 0 && control.cycles == 0) {
        std::printf("loop    : no timing published yet\n");
        return;
    }
    std::printf("loop    : 400Hz period %lu us; late = a wake more than 1.5 periods after the previous one\n",
                static_cast<unsigned long>(config::IMU_PERIOD_US));
    printLoopTimingLine("imu", "all", imu.cycles, imu.period_max_us, imu.late_count,
                        imu.busy_max_us, imu.over_budget_count);
    printLoopTimingLine("imu", "armed", imu.armed_cycles, imu.armed_period_max_us, imu.armed_late_count,
                        imu.armed_busy_max_us, imu.armed_over_budget_count);
    printLoopTimingLine("control", "all", control.cycles, control.period_max_us, control.late_count,
                        control.busy_max_us, control.over_budget_count);
    printLoopTimingLine("control", "armed", control.armed_cycles, control.armed_period_max_us,
                        control.armed_late_count, control.armed_busy_max_us,
                        control.armed_over_budget_count);
}

/// `status`, finite-number part: whether NaN / infinity appeared on the control path while armed, and
/// where it first appeared. Read-only fact display (nonfinite_status).
/// `status` の有限性の部分: ARM 中に制御経路へ NaN・無限大が現れたか、最初にどこに現れたか。読み取り専用の
/// 事実表示（nonfinite_status）。
static void printNonFinite()
{
    const sf::NonFiniteStatus status = sf::nonfinite_status.latest();
    if (status.checked_cycles == 0) {
        std::printf("finite  : no armed cycle checked yet\n");
        return;
    }
    if (status.detected_cycles == 0) {
        std::printf("finite  : all control values finite (%lu armed cycles checked)\n",
                    static_cast<unsigned long>(status.checked_cycles));
        return;
    }
    std::printf("finite  : NON-FINITE in %lu of %lu armed cycles; first at %s, %.3f s after boot\n",
                static_cast<unsigned long>(status.detected_cycles),
                static_cast<unsigned long>(status.checked_cycles),
                sf::nonFiniteStageName(status.first_stage),
                static_cast<double>(status.first_us) / kMicrosecondsPerSecond);
    const auto cycles_at = [&status](sf::NonFiniteStage stage) {
        return static_cast<unsigned long>(status.stage_count[static_cast<size_t>(stage)]);
    };
    std::printf("          cycles per boundary: estimate %lu, setpoint %lu, reference %lu, "
                "controller %lu, mixer %lu, motor %lu\n",
                cycles_at(sf::NonFiniteStage::EstimateInput), cycles_at(sf::NonFiniteStage::SetpointInput),
                cycles_at(sf::NonFiniteStage::ControlReference), cycles_at(sf::NonFiniteStage::ControlOutput),
                cycles_at(sf::NonFiniteStage::MixerOutput), cycles_at(sf::NonFiniteStage::MotorCommand));
}

/// `status`, heap part: free internal RAM, the lowest it has been since boot, and the largest single
/// block. MALLOC_CAP_INTERNAL alone also counts instruction-only IRAM, which a task stack or a
/// buffer cannot use; adding MALLOC_CAP_8BIT keeps only byte-accessible internal RAM (what
/// xTaskCreate and malloc draw from). Display only: the calls take the heap lock briefly
/// (largest block walks all blocks), and the 400 Hz tasks do not allocate.
/// `status` のヒープ部分: 内蔵 RAM の空き、起動以降の最小値、最大の連続ブロック。MALLOC_CAP_INTERNAL だけだと
/// 命令専用の IRAM も数えるが、タスクのスタックやバッファには使えない。MALLOC_CAP_8BIT を足すと、バイト
/// 単位で読み書きできる内蔵 RAM（xTaskCreate や malloc が使う領域）だけになる。表示のみ。
static void printHeap()
{
    constexpr uint32_t kUsableInternalCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    std::printf("heap    : internal free %lu B, minimum since boot %lu B, largest block %lu B\n",
                static_cast<unsigned long>(heap_caps_get_free_size(kUsableInternalCaps)),
                static_cast<unsigned long>(heap_caps_get_minimum_free_size(kUsableInternalCaps)),
                static_cast<unsigned long>(heap_caps_get_largest_free_block(kUsableInternalCaps)));
}

/// `status` — flight state / mode / arm, pairing, attitude, altitude, battery, sensors, the
/// refusal reasons and the flip gate.
/// `status` — フライト状態/モード/ARM、ペアリング、姿勢、高度、電池、センサ、拒否の理由、宙返りの判定。
int cmd_status(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    const sf::SystemMode mode = sf::system_mode.latest();
    printStatusBasics(mode);
    printStatusRefusals(mode);

    // Flip gate: the controller's published fact (ControllerStatus.flip_ready /
    // flip_block_reason, C2-C8) — the same one the FLIP button and the API read, so
    // this line says why a press is refused. Read-only fact display.
    // 宙返りの判定: 制御器が発行した事実（ControllerStatus.flip_ready /
    // flip_block_reason、C2-C8）— FLIP ボタンと API が読むものと同じで、押下が
    // 拒否される理由をこの行が示す。読み取り専用の事実表示。
    const sf::ControllerStatus controller = sf::controller_status.latest();
    if (controller.flip_ready) {
        std::printf("flip    : ready\n");
    } else {
        std::printf("flip    : BLOCKED (%s)\n", flipBlockDescription(
                    static_cast<sf::FlipBlockReason>(controller.flip_block_reason)));
    }
    printLoopTiming();
    printNonFinite();
    printHeap();
    return 0;
}

/// `sensor [imu|mag|baro|tof|flow|power|all]` — print the latest reading of one (or all)
/// sensors. Reads the sensor_* topics directly (read-only fact display, like status).
/// `sensor [imu|mag|baro|tof|flow|power|all]` — 1つ（または全部）のセンサの最新値を表示。
/// sensor_* トピックを直接読む（status と同じ読み取り専用の事実表示）。
int cmd_sensor(int argc, char** argv)
{
    const char* which = (argc >= 2) ? argv[1] : "all";
    const bool all = (std::strcmp(which, "all") == 0);

    // IMU (RingBuffer) and power (Latest) expose a non-consuming latest(). The async
    // sensors (mag/baro/tof/flow) are SPSC queues consumed by ImuTask, so we read their
    // mirrored values from sensor_snapshot (Latest) instead of stealing from the queues.
    // IMU(RingBuffer)と power(Latest)は非消費の latest() を持つ。非同期センサ(mag/baro/tof/
    // flow)は ImuTask が消費する SPSC キューなので、奪わずに sensor_snapshot(Latest)のミラーを読む。
    const sf::SensorSnapshot snap = sf::sensor_snapshot.latest();

    if (all || std::strcmp(which, "imu") == 0) {
        const sf::ImuData d = sf::sensor_imu.latest();
        std::printf("imu  : accel[%.2f %.2f %.2f] m/s2  gyro[%.3f %.3f %.3f] rad/s  %.1fC\n",
                    d.accel[0], d.accel[1], d.accel[2], d.gyro[0], d.gyro[1], d.gyro[2],
                    d.temperature);
    }
    if (all || std::strcmp(which, "mag") == 0) {
        std::printf("mag  : [%.1f %.1f %.1f] uT\n", snap.mag[0], snap.mag[1], snap.mag[2]);
    }
    if (all || std::strcmp(which, "baro") == 0) {
        std::printf("baro : %.1f Pa  alt %.2f m (absolute)\n", snap.baro_pressure, snap.baro_altitude);
        // Floor-relative height (observation only): the age is the time since the offset was last learned from the ToF.
        // 床基準の高さ（観測専用）: 経過時間は、オフセットを最後に ToF から学習してからの時間。
        const bool height_learned = (snap.baro_height_flags & sf::kBaroHeightFlagLearned) != 0;
        std::printf("       height %.2f m  offset %.2f m  %s%s", snap.baro_height, snap.baro_offset,
                    (snap.baro_height_flags & sf::kBaroHeightFlagValid) ? "valid" : "not valid",
                    height_learned ? "" : ", offset not learned\n");
        if (height_learned) {
            std::printf(", offset age %.1f s\n", snap.baro_offset_age_decis / sf::kBaroAgeDecisPerSecond);
        }
    }
    if (all || std::strcmp(which, "tof") == 0) {
        std::printf("tof  : %.3f m  status=%u valid=%s\n", snap.tof_distance, snap.tof_status,
                    snap.tof_valid ? "yes" : "no");
        // Front ToF is optional: show its reading only while sensor_health reports it
        // present (it is cleared when the sensor is absent or was disabled after failures).
        // 前方 ToF は任意センサ: sensor_health が present と報告している間だけ値を表示する
        // （未搭載、または連続失敗で停止した場合は present が落ちる）。
        const uint8_t front_bit = 1u << static_cast<int>(sf::SensorId::TofFront);
        if (sf::sensor_health.latest().present_mask & front_bit) {
            std::printf("tof_f: %.3f m  status=%u\n", snap.tof_front_distance,
                        snap.tof_front_status);
        } else {
            std::printf("tof_f: absent\n");
        }
    }
    if (all || std::strcmp(which, "flow") == 0) {
        std::printf("flow : dx=%d dy=%d squal=%u\n", snap.flow_dx, snap.flow_dy, snap.flow_squal);
    }
    if (all || std::strcmp(which, "power") == 0) {
        const sf::PowerData d = sf::sensor_power.latest();
        std::printf("power: %.2f V  %.0f mA  %.0f mW\n", d.voltage, d.current, d.power);
    }
    return 0;
}

/// `version` — firmware name + build date/time.
/// `version` — ファーム名＋ビルド日時。
int cmd_version(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    std::printf("StampFly vehicle firmware\n");
    std::printf("build : %s %s\n", __DATE__, __TIME__);
    return 0;
}

/// `mac` — print this vehicle's own MAC and the 4-hex-digit label (bytes[4..5],
/// upper case, no colon) for a physical label / for picking this vehicle on a
/// controller's own-screen candidate list (pairing-methods-plan.md §4.1, §6
/// item 5). Reads the pairing_diag topic (comm publishes it each update() cycle)
/// instead of querying the radio directly — CLI never reaches into another
/// component (R5).
/// `mac` — この機体の MAC と、物理ラベル／コントローラの候補一覧選択で使う下4桁
/// ラベル（bytes[4..5]、大文字、コロン無し）を表示する（pairing-methods-plan.md
/// §4.1、§6の5）。無線を直接問い合わせず pairing_diag トピック（comm が update() 毎に
/// 発行）を読む — CLI は他コンポーネントへ直接触れない（R5）。
int cmd_mac(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    const sf::PairingDiag diag = sf::pairing_diag.latest();
    std::printf("MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                diag.own_mac[0], diag.own_mac[1], diag.own_mac[2],
                diag.own_mac[3], diag.own_mac[4], diag.own_mac[5]);
    std::printf("Label: %02X%02X\n", diag.own_mac[4], diag.own_mac[5]);

    // The SoftAP SSID is built from the same STA MAC tail (Comm::startSoftAp), so
    // label, controller list and SSID all show one identity -- print it for
    // convenience.
    // SoftAP の SSID も同じ STA 側 MAC 末尾から作る（Comm::startSoftAp）ので、
    // ラベル・コントローラ一覧・SSID は同じ識別子になる。参考として併記する。
    std::printf("SoftAP SSID: StampFly-%02X%02X\n", diag.own_mac[4], diag.own_mac[5]);

    // The SoftAP interface's own MAC (the BSSID a Wi-Fi scanner shows) is
    // STA MAC + 1 by ESP32 rule (two interfaces cannot share a MAC); print it
    // with the relation so the +1 never surprises anyone.
    // SoftAP インターフェース自身の MAC（Wi-Fi スキャンで見える BSSID）は ESP32 の
    // 仕様で STA MAC + 1（2 つのインターフェースは同じ MAC を持てない）。関係式を
    // 添えて表示し、+1 で戸惑わないようにする。
    uint8_t ap_mac[6] = {};
    esp_read_mac(ap_mac, ESP_MAC_WIFI_SOFTAP);
    std::printf("SoftAP BSSID: %02X:%02X:%02X:%02X:%02X:%02X (= MAC + 1, ESP32 rule)\n",
                ap_mac[0], ap_mac[1], ap_mac[2], ap_mac[3], ap_mac[4], ap_mac[5]);
    return 0;
}

/// `unpair` — clear the stored controller pairing and re-enter Pairing so a (new)
/// transmitter can bind. Publishes a LongPress3s button gesture FACT — the same path
/// as a 3 s button hold — so the StateManager decides (no cross-task coupling).
/// `unpair` — 保存済みペアリングを破棄し Pairing に再突入して（新しい）送信機がバインドできる
/// ようにする。LongPress3s ジェスチャの事実を発行（ボタン長押し3秒と同一経路）し、StateManager
/// が判断する（タスク間結合なし）。
int cmd_unpair(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    sf::ButtonEvent ev{};
    ev.gesture   = static_cast<uint8_t>(sf::ButtonGesture::LongPress3s);
    ev.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::button_event.publish(ev);
    std::printf("unpair requested — clearing bind, re-entering pairing "
                "(ground or held in hand)\n");
    return 0;
}

/// `pair` — pairing control. `pair` / `pair start` re-enters Pairing (discards the
/// current bind and searches for a transmitter, like a 3 s button long-press);
/// `pair status` prints own MAC/label, the PairingState, the bound transmitter MAC
/// (if any), and the own-address filter's rejected-packet counter (pairing-
/// methods-plan.md §4.1). The start path publishes a button_event FACT
/// (LongPress3s) so the StateManager — the sole authority — decides, exactly as
/// for the physical button (no cross-task coupling).
/// `pair` — ペアリング操作。`pair`/`pair start` は Pairing に再突入（現在のバインドを破棄し
/// 送信機を探索、ボタン長押し3秒と同じ）、`pair status` は自 MAC/ラベル・PairingState・
/// バインド済み送信機 MAC（あれば）・自局宛フィルタの棄却カウンタ（pairing-methods-
/// plan.md §4.1）を表示。start は button_event の事実（LongPress3s）を発行し、唯一の
/// 権限者である StateManager が判断する（物理ボタンと同一経路、タスク間結合なし）。
int cmd_pair(int argc, char** argv)
{
    if (argc >= 2 && std::strcmp(argv[1], "status") == 0) {
        const sf::PairingStatus ps = sf::pairing_state.latest();
        const sf::PairingComplete bind = sf::pairing_complete.latest();
        const sf::PairingDiag diag = sf::pairing_diag.latest();
        const char* name = "NotPaired";
        switch (static_cast<sf::PairingState>(ps.state)) {
            case sf::PairingState::Pairing: name = "Pairing"; break;
            case sf::PairingState::Paired:  name = "Paired";  break;
            default:                        break;
        }
        std::printf("own mac : %02X:%02X:%02X:%02X:%02X:%02X (label %02X%02X)\n",
                    diag.own_mac[0], diag.own_mac[1], diag.own_mac[2],
                    diag.own_mac[3], diag.own_mac[4], diag.own_mac[5],
                    diag.own_mac[4], diag.own_mac[5]);
        std::printf("pairing : %s\n", name);
        if (bind.bound) {
            std::printf("bound   : %02X:%02X:%02X:%02X:%02X:%02X%s\n",
                        bind.controller_mac[0], bind.controller_mac[1],
                        bind.controller_mac[2], bind.controller_mac[3],
                        bind.controller_mac[4], bind.controller_mac[5],
                        bind.restored ? " (restored)" : "");
        } else {
            std::printf("bound   : none\n");
        }
        // Own-address filter diagnostic (pairing-methods-plan.md §4.1): how many
        // ControlPackets were rejected during Pairing because they addressed a
        // different vehicle (a neighbour's controller in a crowded room).
        // 自局宛フィルタの診断値（pairing-methods-plan.md §4.1）: Pairing 中に
        // 別の機体宛だったため棄却した ControlPacket の件数（混雑した会場の隣の
        // コントローラ等）。
        std::printf("rejected: %lu (packets addressed to a different vehicle)\n",
                    static_cast<unsigned long>(diag.rejected_count));
        return 0;
    }
    if (argc < 2 || std::strcmp(argv[1], "start") == 0) {
        // Inject a LongPress3s gesture fact; the StateManager re-enters Pairing
        // (it gates this to IDLE_GROUND/IDLE_HELD — ground or held in hand,
        // disarmed — and clears the existing bind).
        // LongPress3s ジェスチャの事実を注入。StateManager が Pairing に再突入する
        // （IDLE_GROUND/IDLE_HELD — 地上または手持ち、disarmed — に限定し既存バインドを
        // 破棄する）。
        sf::ButtonEvent ev{};
        ev.gesture   = static_cast<uint8_t>(sf::ButtonGesture::LongPress3s);
        ev.timestamp = static_cast<uint32_t>(esp_timer_get_time());
        sf::button_event.publish(ev);
        std::printf("pairing requested (takes effect on the ground or held in hand, "
                    "disarmed)\n");
        return 0;
    }
    std::printf("usage: pair [start | status]\n");
    return 0;
}

// =============================================================================
// Flight commands: arm / disarm / emergency / mode
// 飛行命令: arm / disarm / emergency / mode
//
// Each command publishes ONE request on api_command (a fact: "the operator asked"); StateTask,
// through the StateManager, decides and executes (INV-3). The command then polls system_mode for
// a short, bounded time to report what happened. The checks here only choose the words of the
// report; they never decide. The transmitter's messages (command_setpoint, pilot_request) are not
// touched, so the communication-loss watch is not affected.
// 各命令は api_command に要求を 1 つ出し（事実:「操作者が求めた」）、判断と実行は StateTask が
// StateManager を通して行う（INV-3）。その後、命令は system_mode を短い有限の時間だけ見て結果を報告する。
// ここでの検査は報告の言葉を選ぶだけで、判断はしない。送信機の電文（command_setpoint・pilot_request）には
// 触れないので、通信途絶の見張りには影響しない。
// =============================================================================

/// True when the published state is one of the armed states.
/// 発行された状態が armed の状態のどれかなら true。
bool isArmedMode(const sf::SystemMode& mode)
{
    return sf::isArmed(static_cast<sf::FlightState>(mode.state));
}

/// Publish one flight request on api_command (the StateTask reads it).
/// api_command に飛行の要求を 1 つ出す（StateTask が読む）。
void publishFlightRequest(sf::ApiCmd command, sf::FlightMode mode = sf::FlightMode::STABILIZE)
{
    sf::ApiCommand request{};
    request.command   = static_cast<uint8_t>(command);
    request.mode      = static_cast<uint8_t>(mode);
    request.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::api_command.publish(request);
}

/// Poll system_mode every CLI_REQUEST_POLL_MS until `reached` is true or CLI_REQUEST_WAIT_MS has
/// passed; returns the last reading. The handlers keep no state, so the USB and TCP consoles can run them at once.
/// `reached` が真になるか CLI_REQUEST_WAIT_MS が過ぎるまで CLI_REQUEST_POLL_MS ごとに system_mode を読み、
/// 最後の読みを返す。ハンドラは状態を持たないので、USB と TCP のコンソールが同時に実行してよい。
template <typename Predicate>
sf::SystemMode waitForSystemMode(Predicate reached)
{
    sf::SystemMode latest = sf::system_mode.latest();
    for (uint32_t waited_ms = 0; !reached(latest) && waited_ms < config::CLI_REQUEST_WAIT_MS;
         waited_ms += config::CLI_REQUEST_POLL_MS) {
        vTaskDelay(pdMS_TO_TICKS(config::CLI_REQUEST_POLL_MS));
        latest = sf::system_mode.latest();
    }
    return latest;
}

/// Why an ARM was not accepted, in the order the StateManager judges: the state, the flight mode
/// (the CLI arms only in STABILIZE / ACRO), then the pre-arm gates (the `prearm` line of `status`).
/// ARM が受理されなかった理由。StateManager が判断する順に: 状態、飛行モード（CLI が ARM するのは
/// STABILIZE / ACRO だけ）、ARM 前判定（`status` の `prearm` 行）。
void printArmRefusal(const sf::SystemMode& mode)
{
    const auto state       = static_cast<sf::FlightState>(mode.state);
    const auto flight_mode = static_cast<sf::FlightMode>(mode.sub_mode);
    const auto block       = static_cast<sf::ArmBlock>(mode.arm_block);
    if (state != sf::FlightState::IDLE_GROUND) {
        std::printf("refused: ARM needs IDLE_GROUND (state is %s)\n", sf::flightStateName(state));
    } else if (sf::flightModeNeedsAltitude(flight_mode)) {
        std::printf("refused: the CLI arms only in STABILIZE or ACRO (mode is %s: an ARM there starts an "
                    "auto-takeoff) - use `mode stabilize` or `mode acro`\n", sf::flightModeName(flight_mode));
    } else if (block != sf::ArmBlock::None) {
        std::printf("refused: %s\n", armBlockDescription(block));
    } else {
        std::printf("not armed yet (state %s): see `status`\n", sf::flightStateName(state));
    }
}

/// `arm` — request ARM. Accepted only in STABILIZE / ACRO (an ARM in ALT_HOLD / POS_HOLD starts an
/// auto-takeoff) and when the pre-arm gates pass; no transmitter packet is needed.
/// `arm` — ARM を要求する。STABILIZE / ACRO のときだけ（ALT_HOLD / POS_HOLD の ARM は自動離陸を始める）、
/// かつ ARM 前判定を通ったときだけ受理される。送信機の電文は要らない。
int cmd_arm(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    const sf::SystemMode before = sf::system_mode.latest();
    publishFlightRequest(sf::ApiCmd::ArmManual);
    const sf::SystemMode after = waitForSystemMode(isArmedMode);
    if (isArmedMode(before)) {
        std::printf("no change: already armed (state %s)\n",
                    sf::flightStateName(static_cast<sf::FlightState>(before.state)));
    } else if (isArmedMode(after)) {
        std::printf("ok: armed (state %s, mode %s)\n",
                    sf::flightStateName(static_cast<sf::FlightState>(after.state)),
                    sf::flightModeName(static_cast<sf::FlightMode>(after.sub_mode)));
    } else {
        printArmRefusal(after);
    }
    return 0;
}

/// Report what a DISARM / emergency request did to the state.
/// DISARM・非常停止の要求が状態に何をしたかを報告する。
void printMotorStopResult(const sf::SystemMode& before, const sf::SystemMode& after)
{
    const auto before_state = static_cast<sf::FlightState>(before.state);
    const auto after_state  = static_cast<sf::FlightState>(after.state);
    if (!sf::isArmed(before_state)) {
        std::printf("no change: not armed (state %s)\n", sf::flightStateName(before_state));
    } else if (after_state == sf::FlightState::IDLE_GROUND) {
        std::printf("ok: motors stopped (state %s -> IDLE_GROUND)\n", sf::flightStateName(before_state));
    } else if (after_state == sf::FlightState::LANDING && before_state != sf::FlightState::LANDING) {
        std::printf("ok: auto-landing started (ALT_HOLD / POS_HOLD in flight); `disarm` again stops the "
                    "motors at once, `emergency` stops them now\n");
    } else {
        std::printf("no change yet (state %s): see `status`\n", sf::flightStateName(after_state));
    }
}

/// Publish a motor-stop request (`disarm` or `emergency`) and report its outcome. Nothing to wait
/// for when the craft is not armed.
/// モータ停止の要求（`disarm`・`emergency`）を出して結果を報告する。armed でなければ待つものは無い。
int requestMotorStop(sf::ApiCmd command)
{
    const sf::SystemMode before = sf::system_mode.latest();
    publishFlightRequest(command);
    sf::SystemMode after = before;
    if (isArmedMode(before)) {
        after = waitForSystemMode([&before](const sf::SystemMode& latest) { return latest.state != before.state; });
    }
    printMotorStopResult(before, after);
    return 0;
}

/// `disarm` — request DISARM, accepted from any armed state whoever armed the craft. On the
/// ground, in TAKEOFF and in STABILIZE / ACRO in flight it stops the motors at once; in ALT_HOLD /
/// POS_HOLD in flight the first request starts an auto-landing (the same rule as the transmitter).
/// `disarm` — DISARM を要求する。誰が ARM したかを問わず、armed のどの状態でも受理される。地上・TAKEOFF・
/// 飛行中の STABILIZE / ACRO ではすぐモータを止め、飛行中の ALT_HOLD / POS_HOLD では最初の要求が
/// 自動着陸を始める（送信機と同じ規則）。
int cmd_disarm(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    return requestMotorStop(sf::ApiCmd::Disarm);
}

/// `emergency` — stop the motors at once in every armed state (no auto-landing).
/// `emergency` — armed のどの状態でも即モータ停止（自動着陸にしない）。
int cmd_emergency(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    return requestMotorStop(sf::ApiCmd::Emergency);
}

/// Parse the mode word of `mode`; only STABILIZE and ACRO can be selected from the CLI.
/// `mode` のモード語を解釈する。CLI から選べるのは STABILIZE と ACRO だけ。
bool parseManualMode(const char* word, sf::FlightMode& mode)
{
    if (std::strcmp(word, "stabilize") == 0) {
        mode = sf::FlightMode::STABILIZE;
        return true;
    }
    if (std::strcmp(word, "acro") == 0) {
        mode = sf::FlightMode::ACRO;
        return true;
    }
    return false;
}

/// Report the result of `mode`. On the ground the mode arbitration may put the transmitter's
/// switch position back within one StateTask cycle, so the mode is read again after a short settle.
/// `mode` の結果を報告する。地上ではモード調停が 1 周期以内に送信機のスイッチ位置を戻しうるので、
/// 短い間をおいてモードを読み直す。
void printModeResult(sf::FlightMode requested, const sf::SystemMode& after)
{
    const auto state = static_cast<sf::FlightState>(after.state);
    if (static_cast<sf::FlightMode>(after.sub_mode) != requested) {
        std::printf("refused: mode %s not applied in state %s (the mode changes in IDLE_GROUND, "
                    "ARMED_GROUND and FLYING); mode is %s\n", sf::flightModeName(requested),
                    sf::flightStateName(state), sf::flightModeName(static_cast<sf::FlightMode>(after.sub_mode)));
        return;
    }
    if (state != sf::FlightState::IDLE_GROUND) {
        std::printf("ok: mode %s (state %s)\n", sf::flightModeName(requested), sf::flightStateName(state));
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(config::CLI_MODE_SETTLE_MS));
    const auto settled = static_cast<sf::FlightMode>(sf::system_mode.latest().sub_mode);
    if (settled == requested) {
        std::printf("ok: mode %s (on the ground a received transmitter switch position sets the mode back)\n",
                    sf::flightModeName(requested));
    } else {
        std::printf("changed, then put back to %s by the transmitter's switch position (IDLE_GROUND follows "
                    "the switches; the mode stays after ARM)\n", sf::flightModeName(settled));
    }
}

/// `mode [stabilize|acro]` — select the flight mode (same arbitration target as the transmitter's
/// switches), or show the current one. ALT_HOLD / POS_HOLD cannot be selected from the CLI.
/// `mode [stabilize|acro]` — 飛行モードを選ぶ（送信機のスイッチと同じ調停の対象）。引数なしは現在のモードを
/// 表示する。ALT_HOLD / POS_HOLD は CLI から選べない。
int cmd_mode(int argc, char** argv)
{
    sf::FlightMode requested = sf::FlightMode::STABILIZE;
    if (argc < 2) {
        const sf::SystemMode mode = sf::system_mode.latest();
        std::printf("mode    : %s (state %s)\nusage: mode [stabilize|acro]\n",
                    sf::flightModeName(static_cast<sf::FlightMode>(mode.sub_mode)),
                    sf::flightStateName(static_cast<sf::FlightState>(mode.state)));
        return 0;
    }
    if (!parseManualMode(argv[1], requested)) {
        std::printf("usage: mode [stabilize|acro] - the CLI cannot select ALT_HOLD / POS_HOLD "
                    "(they need the downward ToF and an ARM there starts an auto-takeoff)\n");
        return 0;
    }
    publishFlightRequest(sf::ApiCmd::SetManualMode, requested);
    const sf::SystemMode after = waitForSystemMode([requested](const sf::SystemMode& latest) {
        return static_cast<sf::FlightMode>(latest.sub_mode) == requested;
    });
    printModeResult(requested, after);
    return 0;
}

/// `sound [on|off]` — enable/disable the buzzer (mute), persisted to NVS. Publishes a
/// UiCommand FACT; NotifyTask (which owns the buzzer) applies it.
/// `sound [on|off]` — ブザー有効/無効（ミュート, NVS 保存）。UiCommand を発行し、ブザーを所有
/// する NotifyTask が適用する。
int cmd_sound(int argc, char** argv)
{
    // `sound test [start|ok|fail]` — play an autotune cue NOW (disarmed, on the
    // ground) to verify the buzzer is working/audible without flying. Respects mute,
    // so `sound on` first if you hear nothing. Goes via notify_command (NotifyTask
    // owns the buzzer); default = the loud start warble.
    // `sound test [start|ok|fail]` — autotune 合図音を今すぐ鳴らして地上で可聴性を確認。
    // mute を尊重するので無音なら先に `sound on`。
    if (argc >= 2 && std::strcmp(argv[1], "test") == 0) {
        sf::NotifyEvent ev = sf::NotifyEvent::AutotuneStart;
        if (argc >= 3 && std::strcmp(argv[2], "ok")   == 0) ev = sf::NotifyEvent::AutotuneOk;
        if (argc >= 3 && std::strcmp(argv[2], "fail") == 0) ev = sf::NotifyEvent::AutotuneFail;
        sf::notify_command.publish({static_cast<uint8_t>(ev),
                                    static_cast<uint32_t>(esp_timer_get_time())});
        std::printf("sound test: playing %s tone (mute on = silent; `sound on` first)\n",
                    argc >= 3 ? argv[2] : "start");
        return 0;
    }
    const bool on  = (argc >= 2 && std::strcmp(argv[1], "on") == 0);
    const bool off = (argc >= 2 && std::strcmp(argv[1], "off") == 0);
    if (!on && !off) {
        std::printf("usage: sound [on|off|test [start|ok|fail]]\n");
        return 0;
    }
    sf::UiCommand c{};
    c.command   = static_cast<uint8_t>(sf::UiCmd::SoundMute);
    c.value     = off ? 1 : 0;   // off → mute / off=ミュート
    c.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::ui_command.publish(c);
    std::printf("sound %s\n", on ? "on" : "off");
    return 0;
}

/// `led <0-255>` — set body-LED brightness, persisted to NVS (UiCommand → NotifyTask).
/// `led <0-255>` — 本体 LED 輝度を設定（NVS 保存, UiCommand → NotifyTask）。
int cmd_led(int argc, char** argv)
{
    if (argc < 2) {
        std::printf("usage: led <0-255>\n");
        return 0;
    }
    int b = std::atoi(argv[1]);
    if (b < 0)   b = 0;
    if (b > 255) b = 255;
    sf::UiCommand c{};
    c.command   = static_cast<uint8_t>(sf::UiCmd::LedBrightness);
    c.value     = static_cast<uint8_t>(b);
    c.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::ui_command.publish(c);
    std::printf("led brightness = %d\n", b);
    return 0;
}

// =============================================================================
// `motor sweep` abort support — stop the motors and unblock the CLI as soon as
// the operator asks, instead of running the up-to-~45s worst case to the end.
// `motor sweep` 中断サポート — 操縦者が求めた瞬間にモータを止め CLI を解放する
// （最悪 ~45秒の実行を最後まで待たせない）。
// =============================================================================

/// Publish a MotorTest FACT that stops every motor immediately (duty 0, active
/// defaults to false). One definition of "off" shared by `motor stop`, the
/// inter-motor rest in a sweep, the pre-baseline clear, and an aborted sweep
/// (input received / low battery, both below in collectPower()).
/// 全モータを即座に停止する MotorTest FACT を発行する（duty 0, active は既定
/// false）。「停止」の定義1つを `motor stop`・スイープのモータ間休止・ベースライン
/// 前のクリア・下記 collectPower() のスイープ中断（入力受信/低電圧）で共有する。
void publishMotorStop()
{
    sf::MotorTest off{};
    off.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::motor_test.publish(off);
}

/// TCP client socket currently dispatching a CLI command, or -1 when the CLI is
/// idle or the running command came from the USB REPL. Set by
/// serveTcpClient() around its esp_console_run() calls (§ TCP CLI server,
/// below); read by tcpAbortRequested() so a blocking `motor sweep` can be
/// aborted from the SAME TCP session that started it.
/// 現在 CLI コマンドを実行中の TCP クライアントソケット。CLI が idle か、実行中の
/// コマンドが USB REPL から来た場合は -1。serveTcpClient() が
/// esp_console_run() 呼び出しの前後で設定する（下記「TCP CLI サーバ」節）。
/// tcpAbortRequested() が読み、ブロッキングする `motor sweep` を起動したのと
/// 同じ TCP セッションから中断できるようにする。
int s_active_tcp_client_fd = -1;

/// Non-blocking abort check for `motor sweep` (used by collectPower(), below):
/// true if the TCP session that issued the command has sent anything (or hung
/// up) since the last poll. Uses MSG_DONTWAIT — the same per-call-non-blocking
/// idiom api_task.cpp uses for its UDP command socket — so it never stalls the
/// 20ms sample loop.
///
/// Always false for a USB-REPL-issued sweep (s_active_tcp_client_fd == -1): the
/// REPL task IS the one blocked running this command, so nothing else is free
/// to read stdin concurrently, and ESP-IDF exposes no PUBLIC non-blocking
/// "bytes waiting" query for the USB console (only a private one explicitly
/// marked "not for applications" — esp_private/usb_console.h). A USB user
/// currently has to wait out the sweep (its duration is bounded) or
/// power-cycle; the WiFi/TCP path aborts immediately (a `motor stop` sent
/// over WiFi is read).
/// `motor sweep` の非ブロッキング中断チェック（下記 collectPower() が使用）:
/// コマンドを発行した TCP セッションが前回ポーリング以降に何か送信（または切断）
/// していれば true。MSG_DONTWAIT（api_task.cpp の UDP コマンドソケットと同じ
/// 呼び出し単位の非ブロッキング流儀）を使うので 20ms サンプリングループを止めない。
///
/// USB REPL から起動したスイープでは常に false（s_active_tcp_client_fd == -1）—
/// REPL タスク自身が本コマンドの実行でブロックしており並行して stdin を読める者が
/// おらず、ESP-IDF は USB コンソールの「入力待ち」を問い合わせる公開の非ブロッキング
/// API を持たない（非公開・「アプリから呼ぶな」明記の esp_private/usb_console.h の
/// みが存在）。USB ユーザーはスイープ（所要時間には上限がある）を待つか電源断で
/// 対応するしかないが、WiFi/TCP 経路は即座に中断できる（WiFi 越しの
/// `motor stop` は読まれる）。
bool tcpAbortRequested()
{
    if (s_active_tcp_client_fd < 0) {
        return false;   // USB REPL command — see block comment above / USB REPL コマンド
    }
    char buf[32];
    const ssize_t received =
        ::recv(s_active_tcp_client_fd, buf, sizeof(buf), MSG_DONTWAIT);
    if (received < 0) {
        return false;   // EAGAIN/EWOULDBLOCK — nothing queued yet / 未着（通常経路）
    }
    if (received > 0) {
        // Drain any further immediately-available bytes (best effort, bounded)
        // so the rest of the line / a queued follow-up command is not replayed
        // once the TCP recv loop in serveTcpClient() resumes.
        // 直後にすぐ読める分もあれば読み捨てる（ベストエフォート、回数上限あり）—
        // serveTcpClient() の TCP recv ループ再開後にはぐれコマンドが再生されない
        // ように。
        for (int extra = 0; extra < 4; ++extra) {
            if (::recv(s_active_tcp_client_fd, buf, sizeof(buf), MSG_DONTWAIT) <= 0) {
                break;
            }
        }
    }
    return true;   // received > 0 (input) or == 0 (peer hung up) / 入力あり、または切断
}

/// Aggregated current/voltage statistics over a sweep sampling window (see
/// `collectPower`): sample count, mean/std current [mA], mean voltage [V], and
/// whether the poll loop was cut short by an abort (input on the issuing TCP
/// session, or pack voltage at/under safety.battery.low_v).
/// スイープの1サンプリング区間の集計結果（`collectPower` 参照）: サンプル数、
/// 平均/標準偏差電流[mA]、平均電圧[V]、および中断（発行元 TCP セッションへの入力、
/// または電圧が safety.battery.low_v 以下）でポーリングを打ち切ったか。
struct SweepStat {
    int   n       = 0;
    float i_mean  = 0.0f;
    float i_std   = 0.0f;
    float v_mean  = 0.0f;
    bool  aborted = false;
};

/// Poll `sensor_power` for `duration_us`, deduping repeated Latest-topic reads
/// by timestamp (the 10Hz PowerTask publishes slower than our poll), and
/// average current/voltage over the BACK part only — samples inside the first
/// `skip_us` (start-up transient / not-yet-settled window) are polled but not
/// counted. If `keepalive` is non-null, its MotorTest FACT is republished
/// every MOTOR_SWEEP_KEEPALIVE_US in ONE continuous timer spanning both the
/// skip and sample windows, so a call longer than MOTOR_TEST_DURATION_US never
/// drops to zero duty mid-sample (splitting this into two separate polling
/// calls would each reset the keepalive timer and could stack close to the
/// 2s auto-expiry at the boundary — kept as one loop to avoid that).
///
/// Every 20ms tick also checks two abort conditions BEFORE sampling: input on
/// the issuing TCP session (tcpAbortRequested()) and pack voltage at/under
/// `low_v_threshold` (safety.battery.low_v, cached once by the caller — see
/// cmd_motor_sweep). Either one stops the motor (publishMotorStop()) and
/// breaks out of the poll loop immediately, with SweepStat::aborted set and the
/// reason already printed — the caller just needs to check `.aborted` and
/// return without printing its own summary line.
/// `duration_us` の間 `sensor_power` をポーリングし、Latest トピックの重複読み
/// （PowerTask の 10Hz publish はポーリングより遅い）をタイムスタンプで除きながら
/// 後半のみ平均する — 先頭 `skip_us`（起動過渡・未整定区間）はポーリングするが
/// 集計しない。`keepalive` が非 null なら MOTOR_SWEEP_KEEPALIVE_US 毎に MotorTest
/// FACT を再発行する。このタイマーは skip・sample 両区間にまたがる単一ループで
/// 動かす（2回のポーリング呼び出しに分けると各々でタイマーがリセットされ、境界で
/// 2秒の自動失効に接近しうるため、1ループに保つ）。
///
/// 20ms ティック毎に、サンプリングの前に2つの中断条件もチェックする: 発行元 TCP
/// セッションへの入力（tcpAbortRequested()）と、`low_v_threshold`
/// （safety.battery.low_v、呼び出し元が1回キャッシュ — cmd_motor_sweep 参照）以下の
/// パック電圧。どちらもモータを止め（publishMotorStop()）ポーリングループを即座に
/// 抜ける — SweepStat::aborted を立て、理由は既に印字済みなので、呼び出し元は
/// `.aborted` を見て自前のサマリ行を印字せず戻ればよい。
SweepStat collectPower(uint32_t duration_us, uint32_t skip_us, const sf::MotorTest* keepalive,
                        float low_v_threshold)
{
    const uint32_t start = static_cast<uint32_t>(esp_timer_get_time());
    uint32_t last_ts = sf::sensor_power.latest().timestamp;  // seed: don't recount the stale sample
    uint32_t last_keepalive = start;
    double sum_i = 0.0, sum_i2 = 0.0, sum_v = 0.0;
    int n = 0;
    SweepStat stat{};

    while (static_cast<uint32_t>(esp_timer_get_time()) - start < duration_us) {
        vTaskDelay(pdMS_TO_TICKS(config::MOTOR_SWEEP_POLL_MS));
        const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());

        // Abort request: the channel that issued `motor sweep` has sent
        // something (or hung up) — stop NOW rather than finishing the up to
        // ~45s worst case run (MOTOR_SWEEP_MAX_SEC, config.hpp).
        // 中断要求: `motor sweep` を発行したチャネルから入力があった（または
        // 切断された）— 最悪 ~45秒（MOTOR_SWEEP_MAX_SEC, config.hpp）かかる実行を
        // 最後まで待たず今すぐ止める。
        if (tcpAbortRequested()) {
            publishMotorStop();
            stat.aborted = true;
            std::printf("SWEEP ABORTED (input received)\n");
            break;
        }

        // Low-battery auto-abort. MOTOR_SWEEP_VOLTAGE_VALID_MIN guards against a
        // stale/zero reading before PowerTask's first publish (same idiom as
        // sf_notify's low-battery LED guard, notify.cpp: kVoltageValidMin).
        // 低電圧自動中止。MOTOR_SWEEP_VOLTAGE_VALID_MIN は PowerTask 初回 publish
        // 前の未初期化/ゼロ読みに対するガード（sf_notify の低電圧 LED ガードと
        // 同じ流儀, notify.cpp の kVoltageValidMin）。
        const sf::PowerData d = sf::sensor_power.latest();
        if (d.voltage > config::MOTOR_SWEEP_VOLTAGE_VALID_MIN && d.voltage <= low_v_threshold) {
            publishMotorStop();
            stat.aborted = true;
            std::printf("SWEEP ABORTED (low battery %.2fV)\n", d.voltage);
            break;
        }

        if (keepalive != nullptr && now - last_keepalive >= config::MOTOR_SWEEP_KEEPALIVE_US) {
            sf::MotorTest t = *keepalive;
            t.timestamp = now;
            t.expiry_us = now + config::MOTOR_TEST_DURATION_US;
            sf::motor_test.publish(t);
            last_keepalive = now;
        }
        if (now - start < skip_us) {
            continue;   // still settling — keepalive only, don't sample / 整定待ち
        }
        if (d.timestamp == last_ts) {
            continue;   // no fresh sample yet / まだ新規サンプルなし
        }
        last_ts = d.timestamp;
        sum_i  += d.current;
        sum_i2 += static_cast<double>(d.current) * d.current;
        sum_v  += d.voltage;
        ++n;
    }

    stat.n = n;
    if (n > 0) {
        stat.i_mean = static_cast<float>(sum_i / n);
        stat.v_mean = static_cast<float>(sum_v / n);
        const double variance = (sum_i2 / n) - static_cast<double>(stat.i_mean) * stat.i_mean;
        stat.i_std = static_cast<float>(variance > 0.0 ? std::sqrt(variance) : 0.0);
    }
    return stat;
}

/// Spin one motor at `duty` for `duration_us`, sampling only the back half
/// (MOTOR_SWEEP_SETTLE_FRACTION skipped as start-up transient) via
/// `collectPower`. Stops the motor and rests MOTOR_SWEEP_REST_US before
/// returning so the next motor's baseline is not contaminated by this one's
/// spin-down — unless collectPower() aborted (input / low battery), in which
/// case the motor is already stopped and the rest is skipped so control
/// returns to the operator immediately instead of eating one more second.
/// 1モータを `duty` で `duration_us` の間回し、`collectPower` で後半のみ
/// サンプルする（先頭 MOTOR_SWEEP_SETTLE_FRACTION は起動過渡としてスキップ）。
/// モータ停止後 MOTOR_SWEEP_REST_US 休止してから戻り、次のモータの計測がこの
/// モータの回転停止過渡で汚染されないようにする — ただし collectPower() が
/// 中断（入力/低電圧）した場合はモータは既に停止済みなので休止をスキップし、
/// 追加で1秒待たせず即座に操縦者へ制御を戻す。
SweepStat runSingleMotor(uint8_t motor_id, float duty, uint32_t duration_us, float low_v_threshold)
{
    const uint32_t settle_us = static_cast<uint32_t>(duration_us * config::MOTOR_SWEEP_SETTLE_FRACTION);
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());

    sf::MotorTest t{};
    t.active    = true;
    t.motor_id  = motor_id;
    t.duty      = duty;
    t.expiry_us = now + config::MOTOR_TEST_DURATION_US;
    t.timestamp = now;
    sf::motor_test.publish(t);

    const SweepStat stat = collectPower(duration_us, settle_us, &t, low_v_threshold);

    publishMotorStop();
    if (!stat.aborted) {
        vTaskDelay(pdMS_TO_TICKS(config::MOTOR_SWEEP_REST_US / 1000));
    }
    return stat;
}

/// `motor sweep [duty% sec_per_motor]` — bench CW/CCW current-asymmetry sweep.
/// Spins M1..M4 in turn at a fixed duty, measures an all-off baseline first,
/// samples the back half of each motor's run (skipping the spin-up transient),
/// and prints a per-motor current/voltage table plus one machine-readable
/// summary line. DISARMED ONLY (explicit refusal — unlike `motor test`, this
/// blocks the CLI task for many seconds, so silently doing nothing while armed
/// would just waste that wait). Blocking is vTaskDelay-based, the same
/// ground-tool-blocking precedent as `magcal start`. Abortable mid-run from the
/// issuing TCP session (any input) or automatically on low battery — see
/// collectPower()/tcpAbortRequested() above.
/// `motor sweep [duty% sec_per_motor]` — ベンチの CW/CCW 電流非対称スイープ。
/// M1..M4 を順に固定 duty で回し、まず全停止ベースラインを測定、各モータの回転
/// 区間の後半（起動過渡を除く）をサンプルし、モータ毎の電流/電圧表と機械可読な
/// サマリ行を1行印字する。**disarmed 限定**（明示拒否 — `motor test` と異なり
/// 本コマンドは数秒間 CLI タスクをブロックするため、armed 中に無言で何もせず
/// 待つだけになるのを避ける）。ブロックは vTaskDelay ベースで `magcal start` と
/// 同じ地上ツール・ブロッキングの前例に倣う。発行元 TCP セッションへの入力で実行中
/// 中断可能、低電圧では自動中断（上記 collectPower()/tcpAbortRequested() 参照）。
int cmd_motor_sweep(int argc, char** argv)
{
    if (sf::isArmed(static_cast<sf::FlightState>(sf::system_mode.latest().state))) {
        std::printf("refused: motor sweep needs the craft disarmed\n");
        return 1;
    }

    int duty_pct = config::MOTOR_SWEEP_DEFAULT_DUTY_PCT;
    float sec    = config::MOTOR_SWEEP_DEFAULT_SEC;
    if (argc >= 3) duty_pct = std::atoi(argv[2]);
    if (argc >= 4) sec      = std::strtof(argv[3], nullptr);
    if (duty_pct < config::MOTOR_SWEEP_MIN_DUTY_PCT) duty_pct = config::MOTOR_SWEEP_MIN_DUTY_PCT;
    if (duty_pct > config::MOTOR_SWEEP_MAX_DUTY_PCT) duty_pct = config::MOTOR_SWEEP_MAX_DUTY_PCT;
    if (sec < config::MOTOR_SWEEP_MIN_SEC) sec = config::MOTOR_SWEEP_MIN_SEC;
    if (sec > config::MOTOR_SWEEP_MAX_SEC) sec = config::MOTOR_SWEEP_MAX_SEC;

    // Cache the low-battery abort threshold once (safety.battery.low_v) — same
    // one-shot-read rationale as sf_notify's low_v_threshold_ (notify.cpp): the
    // value rarely changes mid-run, and collectPower() polls it every 20ms.
    // 低電圧中断閾値（safety.battery.low_v）を1回だけ読みキャッシュ — sf_notify の
    // low_v_threshold_（notify.cpp）と同じ一括読みの理由: 実行中はほぼ変わらず、
    // collectPower() は 20ms 毎にポーリングする。
    float low_v = 3.4f;   // matches params.cpp's compiled default / params.cpp のコンパイル時既定値
    sf::params::get_float("safety.battery.low_v", low_v);

    const float total_s = (config::MOTOR_SWEEP_BASELINE_US / 1.0e6f) +
                           4.0f * (sec + config::MOTOR_SWEEP_REST_US / 1.0e6f);
    std::printf("motor sweep: duty=%d%% sec/motor=%.1f (~%.0fs total) — "
                "PROPS OFF or hold the craft, DISARMED only. Send anything "
                "(or Enter) on this session to abort.\n", duty_pct, sec, total_s);

    publishMotorStop();   // clear any leftover test before the baseline / ベースライン前のクリア
    const SweepStat base = collectPower(config::MOTOR_SWEEP_BASELINE_US, 0, nullptr, low_v);
    if (base.aborted) {
        return 1;   // ABORTED message already printed by collectPower() / メッセージは collectPower() が印字済み
    }
    std::printf("baseline    : V=%.2fV I=%.0fmA (n=%d)\n", base.v_mean, base.i_mean, base.n);

    static const char* kNames[4] = {"M1(FR,CCW)", "M2(RR,CW) ", "M3(RL,CCW)", "M4(FL,CW) "};
    SweepStat results[4];
    const uint32_t duration_us = static_cast<uint32_t>(sec * 1.0e6f);
    for (int i = 0; i < 4; ++i) {
        results[i] = runSingleMotor(static_cast<uint8_t>(i), duty_pct / 100.0f, duration_us, low_v);
        if (results[i].aborted) {
            return 1;   // ABORTED message already printed by collectPower() / 同上
        }
        std::printf("%s : V=%.2fV I=%.0fmA std=%.0f dI=%+.0fmA (n=%d)\n", kNames[i],
                    results[i].v_mean, results[i].i_mean, results[i].i_std,
                    results[i].i_mean - base.i_mean, results[i].n);
    }

    std::printf("SWEEP m1=%.1f m2=%.1f m3=%.1f m4=%.1f base=%.1f duty=%d vbat=%.2f\n",
                results[0].i_mean, results[1].i_mean, results[2].i_mean, results[3].i_mean,
                base.i_mean, duty_pct, base.v_mean);
    return 0;
}

/// `motor [test <1-4> <0-100> [sec] | all <0-100> [sec] | sweep [duty% sec] | stop]` — bench
/// motor wiring/direction check + CW/CCW current-asymmetry sweep. `test`/`all` spin at a
/// fixed duty for `sec` seconds (optional last argument, default MOTOR_TEST_DURATION_US,
/// clamped to MOTOR_TEST_MIN_SEC..MOTOR_TEST_MAX_SEC), DISARMED ONLY — refused with a message, same as
/// `sweep` (cmd_motor_sweep): ControlTask already ignores this FACT while armed, but a
/// silent no-op that still prints a success-looking line is a UX trap, so we refuse
/// up front instead. `sweep` is a longer, self-contained measurement — see
/// `cmd_motor_sweep`. Publishes a MotorTest FACT. IDs: M1=FR M2=RR M3=RL M4=FL. KEEP
/// PROPS OFF / hold the craft. `motor stop` ends it early (always allowed — it is the
/// safety net, not a test).
/// `motor [test <1-4> <0-100> | all <0-100> | sweep [duty% sec] | stop]` — ベンチのモータ
/// 配線/回転方向確認＋CW/CCW 電流非対称スイープ。`test`/`all` は `sec` 秒（省略可能な最後の
/// 引数、既定 MOTOR_TEST_DURATION_US、MOTOR_TEST_MIN_SEC〜MOTOR_TEST_MAX_SEC に制限）の
/// 間固定 duty で回転、**disarmed 限定** — `sweep`（cmd_motor_sweep）と同様メッセージ付きで
/// 拒否する: ControlTask は armed 中このFACTを元々無視するが、それでも成功風の行を印字する
/// 無言の空振りは UX の罠なので、事前に拒否する。`sweep` はより長い自己完結型の計測
/// （`cmd_motor_sweep` 参照）。MotorTest を発行。ID: M1=FR M2=RR M3=RL M4=FL。
/// **プロペラを外すか機体を保持**。`motor stop` で即停止（常に許可 — テストではなく安全弁）。
int cmd_motor(int argc, char** argv)
{
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time());

    if (argc >= 2 && std::strcmp(argv[1], "stop") == 0) {
        publishMotorStop();
        std::printf("motor test stopped\n");
        return 0;
    }

    if (argc >= 2 && std::strcmp(argv[1], "sweep") == 0) {
        return cmd_motor_sweep(argc, argv);
    }

    bool all = (argc >= 2 && std::strcmp(argv[1], "all") == 0);
    bool test = (argc >= 2 && std::strcmp(argv[1], "test") == 0);
    if ((test && argc >= 4) || (all && argc >= 3)) {
        // Same disarmed-only guard as `motor sweep` (cmd_motor_sweep) — see the
        // function doc comment above for why this refuses rather than staying a
        // silent, ControlTask-ignored no-op.
        // `motor sweep`（cmd_motor_sweep）と同じ disarmed 限定ガード — 無言で
        // ControlTask に無視される空振りのままにせず拒否する理由は上の関数
        // ドキュメントコメント参照。
        if (sf::isArmed(static_cast<sf::FlightState>(sf::system_mode.latest().state))) {
            std::printf("refused: motor test needs the craft disarmed\n");
            return 1;
        }
        int pct = std::atoi(all ? argv[2] : argv[3]);
        if (pct < 0)   pct = 0;
        if (pct > 100) pct = 100;

        // Optional last argument: run time in seconds (default MOTOR_TEST_DURATION_US).
        // 省略可能な最後の引数: 回転時間 [秒]（既定 MOTOR_TEST_DURATION_US）。
        const int sec_index = all ? 3 : 4;
        float sec = config::MOTOR_TEST_DURATION_US / 1.0e6f;
        if (argc > sec_index) sec = std::strtof(argv[sec_index], nullptr);
        if (sec < config::MOTOR_TEST_MIN_SEC) sec = config::MOTOR_TEST_MIN_SEC;
        if (sec > config::MOTOR_TEST_MAX_SEC) sec = config::MOTOR_TEST_MAX_SEC;

        sf::MotorTest t{};
        t.active    = true;
        t.duty      = pct / 100.0f;
        t.expiry_us = now + static_cast<uint32_t>(sec * 1.0e6f);
        t.timestamp = now;
        if (all) {
            t.motor_id = 0xFF;
            std::printf("motor ALL test @ %d%% for %.1fs (DISARMED only — props off!)\n", pct, sec);
        } else {
            int id = std::atoi(argv[2]);   // M1..M4
            if (id < 1 || id > 4) {
                std::printf("usage: motor test <1-4> <0-100> [sec]\n");
                return 0;
            }
            t.motor_id = static_cast<uint8_t>(id - 1);   // M1→FR(0) … M4→FL(3)
            std::printf("motor M%d test @ %d%% for %.1fs (DISARMED only — props off!)\n", id, pct, sec);
        }
        sf::motor_test.publish(t);
        return 0;
    }
    std::printf("usage: motor [test <1-4> <0-100> [sec] | all <0-100> [sec] | sweep [duty%% sec] | stop]\n");
    return 0;
}

/// `wifi` — telemetry WiFi configuration. Mode lives in the wifi.mode parameter
/// (boot-time; `param save` + reboot to apply); the STA credentials live in the
/// NVS namespace "sf_wifi" that sf_comm reads at boot (keys "ssid"/"pass" — the
/// CLI is the writer, sf_comm the reader; plain config storage, not state).
/// `wifi` — テレメトリ WiFi 設定。モードは wifi.mode パラメータ（起動時反映;
/// `param save`＋再起動で適用）、STA 資格情報は sf_comm が起動時に読む NVS
/// namespace "sf_wifi"（キー "ssid"/"pass" — CLI が書き手・sf_comm が読み手。
/// 状態でなく単なる設定ストレージ）。
int cmd_wifi(int argc, char** argv)
{
    constexpr const char* kNvsNamespace = "sf_wifi";   // matches sf_comm / sf_comm と一致

    if (argc >= 2 && std::strcmp(argv[1], "mode") == 0 && argc >= 3) {
        int32_t mode = -1;
        if (std::strcmp(argv[2], "sta") == 0) mode = 0;
        if (std::strcmp(argv[2], "ap")  == 0) mode = 1;
        if (mode < 0) {
            std::printf("usage: wifi mode <sta|ap>\n");
            return 0;
        }
        sf::params::set_int("wifi.mode", mode);
        std::printf("wifi.mode = %s — run `param save` and reboot to apply\n",
                    mode == 0 ? "sta" : "ap");
        return 0;
    }

    if (argc >= 2 && (std::strcmp(argv[1], "ssid") == 0 ||
                      std::strcmp(argv[1], "pass") == 0) && argc >= 3) {
        // ssid/pass write commits to NVS; the flash sector erase stalls the 400Hz
        // loop >10ms exactly like `param save` / `magcal save`, which both refuse
        // while armed. Mirror that guard here (in flight the stall would zero the
        // motors). `wifi mode` above only touches RAM, so it needs no guard.
        // ssid/pass の書込みは NVS commit を伴い、フラッシュセクタ消去が `param save` /
        // `magcal save`（いずれも armed 中拒否）と同様に 400Hz ループを 10ms 超ストール
        // させる。同じガードをここにも置く（飛行中はストール分モータがゼロになる）。
        // 上の `wifi mode` は RAM のみ変更ゆえガード不要。
        const sf::SystemMode mode = sf::system_mode.latest();
        if (sf::isArmed(static_cast<sf::FlightState>(mode.state))) {
            std::printf("refused: wifi config writes NVS (flash erase stalls the "
                        "400Hz loop) — land/disarm first\n");
            return 1;
        }
        nvs_handle_t handle;
        if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
            std::printf("NVS open failed\n");
            return 0;
        }
        const esp_err_t set_err    = nvs_set_str(handle, argv[1], argv[2]);
        const esp_err_t commit_err = nvs_commit(handle);
        nvs_close(handle);
        if (set_err != ESP_OK || commit_err != ESP_OK) {
            std::printf("NVS write failed (%s/%s)\n",
                        esp_err_to_name(set_err), esp_err_to_name(commit_err));
        } else {
            std::printf("wifi %s saved — reboot to apply\n", argv[1]);
        }
        return 0;
    }

    if (argc == 1 || std::strcmp(argv[1], "show") == 0) {
        int32_t mode = 0;
        sf::params::get_int("wifi.mode", mode);
        char ssid[33] = {};
        size_t len = sizeof(ssid);
        nvs_handle_t handle;
        if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) == ESP_OK) {
            nvs_get_str(handle, "ssid", ssid, &len);
            nvs_close(handle);
        }
        // The password is deliberately never printed.
        // パスワードは意図的に表示しない。
        std::printf("mode : %s\n", mode == 0 ? "sta" : "ap");
        std::printf("ssid : %s\n", ssid[0] ? ssid : "(unset)");
        return 0;
    }

    std::printf("usage: wifi [show | mode <sta|ap> | ssid <name> | pass <secret>]\n");
    return 0;
}

/// `magcal [start|stop|status|save|clear]` — magnetometer hard/soft-iron
/// calibration. The calibrator is OWNED by MagTask; this command only publishes
/// verbs (mag_command) and reads the status topic (mag_cal_status) — R5.
/// Flow: `magcal start` → rotate the craft in all orientations (figure-8) →
/// `magcal stop` (computes the sphere fit) → `magcal save` (NVS). The new
/// calibration takes effect immediately; the ESKF yaw aiding engages at the
/// next boot/recalibration (mag reference capture).
/// `magcal [start|stop|status|save|clear]` — 地磁気のハード/ソフトアイアン校正。
/// 校正器は MagTask が所有し、本コマンドは verb の発行（mag_command）と状態トピック
/// （mag_cal_status）の読み出しのみ行う（R5）。
/// 手順: `magcal start` → 機体を全方位に回す（8の字）→ `magcal stop`（球面フィット
/// 計算）→ `magcal save`（NVS）。補正は即時有効。ESKF のヨー補助は次回起動/再校正
/// 時（磁気参照捕捉）に係合する。
const char* magCalStateName(uint8_t state)
{
    // Mirrors stampfly::MagCalibrator::State order (sf_hal_bmm150).
    // stampfly::MagCalibrator::State の順序を写す（sf_hal_bmm150）。
    static const char* kNames[] = {"IDLE", "COLLECTING", "COMPUTING", "DONE", "ERROR"};
    return (state < 5) ? kNames[state] : "?";
}

void printMagCalStatus(const sf::MagCalStatus& st)
{
    std::printf("state: %s  samples: %u  calibrated: %s\n",
                magCalStateName(st.state), st.sample_count, st.valid ? "yes" : "no");
    if (st.valid) {
        std::printf("offset: [%.1f %.1f %.1f] uT  scale: [%.2f %.2f %.2f]  fitness: %.2f\n",
                    st.offset[0], st.offset[1], st.offset[2],
                    st.scale[0], st.scale[1], st.scale[2], st.fitness);
    }
}

int cmd_magcal(int argc, char** argv)
{
    if (argc < 2 || std::strcmp(argv[1], "status") == 0) {
        printMagCalStatus(sf::mag_cal_status.latest());
        if (argc < 2) {
            std::printf("usage: magcal [start|stop|status|save|clear]\n"
                        "  start  - begin collection, then rotate the craft (figure-8)\n"
                        "  stop   - finish collection and compute the fit\n"
                        "  save   - persist to NVS (disarmed only)\n"
                        "  clear  - erase the saved calibration\n");
        }
        return 0;
    }

    sf::MagCalCmd verb = sf::MagCalCmd::None;
    if      (std::strcmp(argv[1], "start") == 0) verb = sf::MagCalCmd::Start;
    else if (std::strcmp(argv[1], "stop")  == 0) verb = sf::MagCalCmd::Stop;
    else if (std::strcmp(argv[1], "save")  == 0) verb = sf::MagCalCmd::Save;
    else if (std::strcmp(argv[1], "clear") == 0) verb = sf::MagCalCmd::Clear;
    else {
        std::printf("unknown subcommand: %s\n", argv[1]);
        return 1;
    }

    if (verb == sf::MagCalCmd::Start &&
        sf::isArmed(static_cast<sf::FlightState>(sf::system_mode.latest().state))) {
        std::printf("refused: magcal needs the craft disarmed in your hands\n");
        return 1;
    }

    sf::mag_command.publish(
        {static_cast<uint8_t>(verb), static_cast<uint32_t>(esp_timer_get_time())});

    // Give MagTask one cycle (25Hz = 40ms) to execute, then report the outcome.
    // MagTask の 1 周期（25Hz = 40ms）待って結果を報告する。
    vTaskDelay(pdMS_TO_TICKS(100));
    printMagCalStatus(sf::mag_cal_status.latest());

    if (verb == sf::MagCalCmd::Start) {
        std::printf("rotate the craft in ALL orientations (figure-8), then run "
                    "'magcal stop'\n('magcal status' shows the sample count)\n");
    } else if (verb == sf::MagCalCmd::Save) {
        std::printf("saved. yaw aiding engages at the next boot "
                    "(set 'param set eskf.use_mag 1' to enable fusion)\n");
    }
    return 0;
}

/// EXPERIMENT (exp/tof-merge-20261123, not for main): `tof merge [<max> [<threshold>] [both]]` — change or show the VL53L3CX
/// histogram-merge setting without re-flashing. The CLI only parses and asks (tof_merge_command); TofTask checks that the
/// craft is not armed and executes stop -> set -> restart, then reports on tof_merge_status. Power cycle = driver defaults.
/// 実験用: `tof merge [<max> [<threshold>] [both]]` — 書き込み直しなしに VL53L3CX のヒストグラム併合設定を変える・表示する。
/// CLI は読んで頼むだけ（tof_merge_command）。ARM されていないことの確認と、停止 -> 設定 -> 再開は TofTask が行い、
/// tof_merge_status で報告する。電源の入れ直しでドライバの既定値に戻る。
const char* tofMergeResultName(uint8_t result)
{
    static const char* kNames[] = {"none yet", "applied", "REFUSED (armed)", "stored (sensor not ranging)", "FAILED"};
    constexpr size_t kNameCount = sizeof(kNames) / sizeof(kNames[0]);
    return (result < kNameCount) ? kNames[result] : "?";
}

void printTofMergeStatus(const sf::TofMergeStatus& status)
{
    std::printf("tof merge: bottom max=%u threshold=%lu | front max=%u threshold=%lu | last: %s (handled %u)\n"
                "  max 0 = merging off, 1..6 = most frames summed (the driver's own default is 6, threshold 15000; this branch boots with 0 = off)\n",
                status.bottom_max_frames, static_cast<unsigned long>(status.bottom_threshold),
                status.front_max_frames, static_cast<unsigned long>(status.front_threshold),
                tofMergeResultName(status.last_result), status.handled_count);
}

/// Publish the request and wait (bounded) until TofTask has handled it; returns false on a timeout.
/// 要求を出し、TofTask が処理するまで（上限つきで）待つ。時間切れなら false。
bool requestTofMerge(const sf::TofMergeRequest& request)
{
    const uint16_t handled_before = sf::tof_merge_status.latest().handled_count;
    sf::tof_merge_command.publish({request.max_frames, request.threshold, request.include_front,
                                   static_cast<uint32_t>(esp_timer_get_time())});
    for (uint32_t waited_ms = 0; waited_ms < config::CLI_TOF_MERGE_WAIT_MS; waited_ms += config::CLI_REQUEST_POLL_MS) {
        if (sf::tof_merge_status.latest().handled_count != handled_before) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(config::CLI_REQUEST_POLL_MS));
    }
    return false;
}

const char* tofWaitResultName(uint8_t result)
{
    static const char* kNames[] = {"none yet", "applied", "REFUSED (armed)", "REFUSED (the bottom interrupt is not armed)"};
    constexpr size_t kNameCount = sizeof(kNames) / sizeof(kNames[0]);
    return (result < kNameCount) ? kNames[result] : "?";
}

const char* tofReadModeName(uint8_t mode)
{
    return (mode == static_cast<uint8_t>(sf::TofReadMode::Irq)) ? "irq (wake on the GPIO1 edge)" : "poll (every 33 ms)";
}

const char* tofFallbackReasonName(uint8_t reason)
{
    static const char* kNames[] = {"none", "no edge (time-outs)", "noise", "edge storm (pin switched off)"};
    constexpr size_t kNameCount = sizeof(kNames) / sizeof(kNames[0]);
    return (reason < kNameCount) ? kNames[reason] : "?";
}

/// `tof wait`: the read method in force and the outcome of the last request.
/// `tof wait`: 有効な読み方と、直近の要求の結果。
void printTofWaitStatus(const sf::TofIrqStatus& status)
{
    std::printf("tof wait: read method = %s | last request: %s (handled %u) | automatic returns to poll %lu (last reason: %s)\n",
                tofReadModeName(status.mode), tofWaitResultName(status.last_result), status.handled_count,
                static_cast<unsigned long>(status.fallbacks), tofFallbackReasonName(status.last_fallback_reason));
}

/// `tof irq`: the interrupt lines and counters. Level now is read here (a plain pin read); the level / register pair is the one
/// TofTask sampled at its last data-ready check, so the CLI never touches the I2C bus.
/// `tof irq`: 割り込みの線と累計。いまのレベルはここで読む（ピンを読むだけ）。レベルとレジスタの組は ToF のタスクが直近の
/// 準備完了の確認で取ったもので、CLI は I2C バスに触れない。
/// Size of the text of the latest wait w. / 最新の待ち w の文字列の大きさ。
constexpr size_t kTofIrqWaitTextSize = 64;

void printTofIrqStatus(const sf::TofIrqStatus& status)
{
    const int bottom_now = gpio_get_level(static_cast<gpio_num_t>(config::GPIO_TOF_INT_BOTTOM));
    const int front_now  = gpio_get_level(static_cast<gpio_num_t>(config::GPIO_TOF_INT_FRONT));
    std::printf("tof irq: read method = %s\n", tofReadModeName(status.mode));
    char wait_text[kTofIrqWaitTextSize];
    if (status.last_edge_wait_us >= sf::kTofEdgeWaitUnknown) {
        std::snprintf(wait_text, sizeof(wait_text), "unknown (no edge with the last sample)");
    } else {
        std::snprintf(wait_text, sizeof(wait_text), "%lu us (last edge -> data-ready confirmed)",
                      static_cast<unsigned long>(status.last_edge_wait_us));
    }
    std::printf("  bottom GPIO%d: level now %d | last check: level %u, data-ready register %u | level low == ready: agree %lu, differ %lu\n"
                "                interrupt %s | falling edges %lu | latest wait w %s\n",
                config::GPIO_TOF_INT_BOTTOM, bottom_now, status.bottom_level, status.bottom_ready,
                static_cast<unsigned long>(status.level_agree_count), static_cast<unsigned long>(status.level_disagree_count),
                status.bottom_irq_armed ? "armed" : "OFF", static_cast<unsigned long>(status.bottom_edges), wait_text);
    std::printf("  front  GPIO%d: level now %d | last check: level %u, data-ready register %u | interrupt %s | falling edges %lu\n"
                "                (the front sensor is always read by polling; its edges are only counted)\n",
                config::GPIO_TOF_INT_FRONT, front_now, status.front_level, status.front_ready,
                status.front_irq_armed ? "armed" : "OFF (front absent or not running)", static_cast<unsigned long>(status.front_edges));
    std::printf("  wake-ups %lu (noisy %lu) | waits without an edge %lu | automatic returns to poll %lu (last reason: %s)\n",
                static_cast<unsigned long>(status.irq_wakes), static_cast<unsigned long>(status.noisy_wakes),
                static_cast<unsigned long>(status.timeouts), static_cast<unsigned long>(status.fallbacks),
                tofFallbackReasonName(status.last_fallback_reason));
}

/// Publish the `tof wait` request and wait (bounded) until TofTask has handled it; returns false on a timeout.
/// `tof wait` 要求を出し、TofTask が処理するまで（上限つきで）待つ。時間切れなら false。
bool requestTofWait(sf::TofReadMode mode)
{
    const uint16_t handled_before = sf::tof_irq_status.latest().handled_count;
    sf::tof_wait_command.publish({static_cast<uint8_t>(mode), static_cast<uint32_t>(esp_timer_get_time())});
    for (uint32_t waited_ms = 0; waited_ms < config::CLI_TOF_MERGE_WAIT_MS; waited_ms += config::CLI_REQUEST_POLL_MS) {
        if (sf::tof_irq_status.latest().handled_count != handled_before) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(config::CLI_REQUEST_POLL_MS));
    }
    return false;
}

/// EXPERIMENT: `tof wait [irq|poll]` — show or choose how TofTask reads the bottom ToF. The CLI only parses and asks; TofTask
/// checks that the craft is not armed (INV-3). A power cycle returns to poll.
/// 実験用: `tof wait [irq|poll]` — ToF のタスクが下向き ToF を読む方法を表示・選択する。CLI は読んで頼むだけで、ARM されて
/// いないことの確認は ToF のタスクが行う（INV-3）。電源の入れ直しで poll に戻る。
int cmd_tof_wait(int argc, char** argv)
{
    const sf::TofWaitRequest request = sf::parseTofWaitArguments(argc, argv);
    if (request.kind == sf::TofWaitParse::Invalid) {
        std::printf("tof wait: %s\nusage: tof wait [irq|poll]\n", request.error);
        return 1;
    }
    if (request.kind == sf::TofWaitParse::Show) {
        printTofWaitStatus(sf::tof_irq_status.latest());
        return 0;
    }
    if (!requestTofWait(request.mode)) {
        std::printf("tof wait: TofTask did not answer within %u ms\n", static_cast<unsigned>(config::CLI_TOF_MERGE_WAIT_MS));
        return 1;
    }
    const sf::TofIrqStatus status = sf::tof_irq_status.latest();
    printTofWaitStatus(status);
    if (status.last_result == static_cast<uint8_t>(sf::TofWaitResult::RefusedArmed)) {
        std::printf("refused: the read method can be changed only while the craft is not armed\n");
    }
    return (status.last_result == static_cast<uint8_t>(sf::TofWaitResult::Applied)) ? 0 : 1;
}

int cmd_tof(int argc, char** argv)
{
    if (argc >= 2 && std::strcmp(argv[1], "irq") == 0) {
        printTofIrqStatus(sf::tof_irq_status.latest());
        return 0;
    }
    if (argc >= 2 && std::strcmp(argv[1], "wait") == 0) {
        return cmd_tof_wait(argc, argv);
    }
    if (argc < 2 || std::strcmp(argv[1], "merge") != 0) {
        std::printf("usage: tof merge [<max 0-6> [<threshold>] [both]] | tof irq | tof wait [irq|poll]  (experiment; changes only while disarmed)\n");
        return (argc < 2) ? 0 : 1;
    }
    const sf::TofMergeRequest request = sf::parseTofMergeArguments(argc, argv);
    if (request.kind == sf::TofMergeParse::Invalid) {
        std::printf("tof merge: %s\nusage: tof merge [<max 0-6> [<threshold 0-1000000>] [both]]\n", request.error);
        return 1;
    }
    if (request.kind == sf::TofMergeParse::Show) {
        printTofMergeStatus(sf::tof_merge_status.latest());
        return 0;
    }
    // No state check here (INV-3): TofTask decides with sf::tofMergeChangeAllowedInState() at the moment it executes, so a
    // request that races an ARM is refused there; the result comes back on tof_merge_status.
    // ここでは状態を検査しない（INV-3）: 実行する瞬間に TofTask が sf::tofMergeChangeAllowedInState() で判断するので、
    // ARM と競った要求もそこで拒否される。結果は tof_merge_status で戻る。
    if (!requestTofMerge(request)) {
        std::printf("tof merge: TofTask did not answer within %u ms\n", static_cast<unsigned>(config::CLI_TOF_MERGE_WAIT_MS));
        return 1;
    }
    const sf::TofMergeStatus status = sf::tof_merge_status.latest();
    printTofMergeStatus(status);
    if (status.last_result == static_cast<uint8_t>(sf::TofMergeResult::RefusedArmed)) {
        std::printf("refused: the merge setting can be changed only while the craft is not armed\n");
    }
    return (status.last_result == static_cast<uint8_t>(sf::TofMergeResult::Applied)) ? 0 : 1;
}

/// One row of the `stack` table: the task name and the stack size it was created with
/// (kStackSizeUnknown for ESP-IDF tasks, whose size is not readable without the trace facility).
/// `stack` 表の 1 行: タスク名と生成時のスタックの大きさ（ESP-IDF のタスクは、トレース機能なしでは
/// 大きさを読めないので kStackSizeUnknown）。
struct StackRow {
    const char* name;
    uint32_t    size_bytes;
};

constexpr uint32_t kStackSizeUnknown = 0;

// Own tasks first (sizes from config.hpp, names as created in tasks.cpp), then ESP-IDF tasks.
// A name that cannot be looked up in this build is skipped.
// 自前のタスク（大きさは config.hpp、名前は tasks.cpp の生成時のもの）、続いて ESP-IDF のタスク。
// このビルドで名前を引けないものは飛ばす。
const StackRow kStackRows[] = {
    {"ImuTask",        config::STACK_IMU},
    {"ControlTask",    config::STACK_CONTROL},
    {"StateTask",      config::STACK_STATE},
    {"FlowTask",       config::STACK_OPTFLOW},
    {"MagTask",        config::STACK_MAG},
    {"BaroTask",       config::STACK_BARO},
    {"TofTask",        config::STACK_TOF},
    {"PowerTask",      config::STACK_POWER},
    {"CommTask",       config::STACK_COMM},
    {"TelemetryTask",  config::STACK_TELEMETRY},
    {"ButtonTask",     config::STACK_BUTTON},
    {"NotifyTask",     config::STACK_NOTIFY},
    {"CLITask",        config::STACK_CLI},
    {"LogTask",        config::STACK_LOG},
    {"ApiTask",        config::STACK_API},
    {"TelloStateTask", config::STACK_TELLO_STATE},
    {"main",           kStackSizeUnknown},
    {"esp_timer",      kStackSizeUnknown},
    {"ipc0",           kStackSizeUnknown},
    {"ipc1",           kStackSizeUnknown},
    {"IDLE0",          kStackSizeUnknown},
    {"IDLE1",          kStackSizeUnknown},
    {"Tmr Svc",        kStackSizeUnknown},
    {"wifi",           kStackSizeUnknown},
    {"sys_evt",        kStackSizeUnknown},
    {"tiT",            kStackSizeUnknown},
    {"console_repl",   kStackSizeUnknown},
};

/// Print one `stack` row and add it to the totals. In ESP-IDF uxTaskGetStackHighWaterMark()
/// returns BYTES, not words (see its comment in freertos/task.h: "minimum free stack space ...
/// in bytes (as opposed to words in the standard FreeRTOS documentation)").
/// `stack` の 1 行を出し、合計に足す。ESP-IDF では uxTaskGetStackHighWaterMark() の戻り値は
/// ワードではなくバイト（freertos/task.h のコメント: "in bytes (as opposed to words ...)"）。
static void printStackRow(const StackRow& row, TaskHandle_t handle,
                          uint32_t& total_size, uint32_t& total_min_free)
{
    const uint32_t min_free = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(handle));
    const BaseType_t core = xTaskGetCoreID(handle);
    char core_text[16];
    if (core == tskNO_AFFINITY) {
        std::snprintf(core_text, sizeof(core_text), "-");
    } else {
        std::snprintf(core_text, sizeof(core_text), "%d", static_cast<int>(core));
    }
    total_min_free += min_free;
    if (row.size_bytes == kStackSizeUnknown) {
        std::printf("          %-14s %6s %9lu %9s %6s %4lu\n", row.name, "-",
                    static_cast<unsigned long>(min_free), "-", core_text,
                    static_cast<unsigned long>(uxTaskPriorityGet(handle)));
        return;
    }
    total_size += row.size_bytes;
    std::printf("          %-14s %6lu %9lu %9lu %6s %4lu\n", row.name,
                static_cast<unsigned long>(row.size_bytes), static_cast<unsigned long>(min_free),
                static_cast<unsigned long>(row.size_bytes - min_free), core_text,
                static_cast<unsigned long>(uxTaskPriorityGet(handle)));
}

/// `stack` — per-task stack usage (bytes). DISARMED ONLY: looking a task up by name walks the
/// task lists with the scheduler held briefly, which could delay the 400 Hz tasks, so it is
/// refused while armed. Display only. The trace facility is off in this build, so tasks are
/// found by name (xTaskGetHandle) instead of uxTaskGetSystemState().
/// `stack` — タスクごとのスタック使用量（バイト）。**disarmed 限定**: 名前でタスクを引くと
/// スケジューラを短く止めてタスク一覧をたどるので 400 Hz のタスクを遅らせうる。armed 中は拒否する。
/// 表示のみ。このビルドはトレース機能が無効なので、uxTaskGetSystemState() ではなく
/// 名前引き（xTaskGetHandle）で探す。
int cmd_stack(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    if (sf::isArmed(static_cast<sf::FlightState>(sf::system_mode.latest().state))) {
        std::printf("refused: stack scan briefly holds the scheduler — land/disarm first\n");
        return 1;
    }
    std::printf("stack   : name            size  min free  used max   core prio\n");
    uint32_t total_size = 0;
    uint32_t total_min_free = 0;
    for (const StackRow& row : kStackRows) {
        const TaskHandle_t handle = xTaskGetHandle(row.name);
        if (handle != nullptr) {
            printStackRow(row, handle, total_size, total_min_free);
        }
    }
    std::printf("          total (sized) %lu B, min free sum (all listed) %lu B\n",
                static_cast<unsigned long>(total_size),
                static_cast<unsigned long>(total_min_free));
    return 0;
}

/// `reboot` — restart the flight controller. DISARMED ONLY: the restart stops the motors at
/// once, so it is refused with a message while armed, like `param save`.
/// `reboot` — フライトコントローラを再起動する。**disarmed 限定**: 再起動はモータを即座に
/// 止めるので、`param save` と同様に armed 中はメッセージ付きで拒否する。
int cmd_reboot(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    // Guard first: nothing is flushed or printed as "rebooting..." when the restart is refused.
    // 先にガードする: 拒否するときは、フラッシュも "rebooting..." の表示もしない。
    if (!sf::isRebootAllowed(static_cast<sf::FlightState>(sf::system_mode.latest().state))) {
        std::printf("refused: reboot stops the motors — land/disarm first\n");
        return 1;
    }
    sf::tasks::flush_log_sink();   // the messages logged just before reach the console / 直前までのログをコンソールへ出す
    std::printf("rebooting...\n");
    std::fflush(stdout);
    esp_restart();
    return 0;  // not reached / 到達しない
}

// =============================================================================
// TCP CLI server (requirements §7: CLI = USB Serial / TCP)
// TCP CLI サーバ（要件§7: CLI = USB Serial / TCP）
//
// Bench operations (motor test, tuning) run on battery with the USB cable off,
// so the same registered commands must be reachable over WiFi. One client at a
// time; commands are dispatched with esp_console_run() in THIS task, and since
// stdout is task-local in ESP-IDF, swapping it to the socket FILE routes every
// command's printf output to the TCP client without touching any handler.
// ベンチ作業（モータテスト・チューニング）は USB を外した電池駆動で行うため、同じ
// 登録済みコマンドが WiFi 経由で届く必要がある。クライアントは同時1接続。コマンドは
// 「本タスク内」で esp_console_run() により実行され、ESP-IDF の stdout はタスク
// ローカルなので、ソケットの FILE に差し替えるだけで全コマンドの printf 出力が
// ハンドラ無改変のまま TCP クライアントへ流れる。
// =============================================================================

/// TCP CLI port — telnet's, so `nc <ip> 23` and telnet clients both work.
/// TCP CLI ポート — telnet と同じにして `nc <ip> 23` でも telnet でも繋がる。
constexpr uint16_t kTcpCliPort = 23;

/// Serve one connected client until it disconnects (or the link dies).
/// 接続中のクライアント 1 つを切断（またはリンク死亡）まで担当する。
void serveTcpClient(const int client_fd)
{
    // Route printf to the socket via the task-local stdout (see block comment).
    // タスクローカル stdout 経由で printf をソケットへ（上のブロックコメント参照）。
    FILE* client = fdopen(client_fd, "w");
    if (client == nullptr) {
        ::close(client_fd);
        return;
    }
    FILE* saved_stdout = stdout;
    stdout = client;

    // This session now owns the CLI — route `motor sweep` abort polling to it
    // (s_active_tcp_client_fd / tcpAbortRequested(), above collectPower()).
    // Restored to -1 (no active TCP session) when this client disconnects,
    // below.
    // このセッションが CLI を保持する間、`motor sweep` の中断ポーリングをここへ
    // 向ける（collectPower() 手前の s_active_tcp_client_fd / tcpAbortRequested()
    // 参照）。このクライアントが切断したら下で -1（TCP セッション無し）へ戻す。
    s_active_tcp_client_fd = client_fd;

    std::printf("StampFly vehicle TCP CLI — type 'help' for commands\n");
    std::printf("stampfly> ");
    std::fflush(client);

    char line[256];
    size_t length = 0;
    while (true) {
        uint8_t byte = 0;
        const ssize_t received = ::recv(client_fd, &byte, 1, 0);
        if (received == 0) {
            break;   // orderly close / 正常切断
        }
        if (received < 0) {
            if (errno == EWOULDBLOCK || errno == EAGAIN) {
                continue;
            }
            break;   // link error (keepalive timeout etc.) / リンク異常
        }
        if (byte == '\r') {
            continue;   // tolerate CRLF clients (telnet) / CRLF クライアント許容
        }
        if (byte != '\n') {
            if (length < sizeof(line) - 1) {
                line[length++] = static_cast<char>(byte);
            }
            continue;
        }
        line[length] = '\0';
        length = 0;
        if (line[0] != '\0') {
            int command_ret = 0;
            const esp_err_t err = esp_console_run(line, &command_ret);
            if (err == ESP_ERR_NOT_FOUND) {
                std::printf("unknown command (try 'help')\n");
            } else if (err != ESP_OK) {
                std::printf("error: %s\n", esp_err_to_name(err));
            }
        }
        std::printf("stampfly> ");
        std::fflush(client);
    }

    s_active_tcp_client_fd = -1;
    stdout = saved_stdout;
    std::fclose(client);   // also closes client_fd / client_fd も閉じる
}

/// Accept loop — runs forever in CLITask after the USB REPL has started.
/// accept ループ — USB REPL 起動後、CLITask 内で永続的に動く。
void runTcpCliServer()
{
    const int listen_fd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listen_fd < 0) {
        ESP_LOGW(TAG, "TCP CLI disabled: socket() errno=%d", errno);
        while (true) {
            vTaskDelay(portMAX_DELAY);
        }
    }
    int yes = 1;
    ::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr = {};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(kTcpCliPort);
    if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(listen_fd, 1) < 0) {
        ESP_LOGW(TAG, "TCP CLI disabled: bind/listen errno=%d", errno);
        ::close(listen_fd);
        while (true) {
            vTaskDelay(portMAX_DELAY);
        }
    }
    ESP_LOGI(TAG, "TCP CLI listening on port %u (nc <vehicle-ip> %u)",
             static_cast<unsigned>(kTcpCliPort),
             static_cast<unsigned>(kTcpCliPort));

    while (true) {
        sockaddr_in peer = {};
        socklen_t peer_len = sizeof(peer);
        const int client_fd =
            ::accept(listen_fd, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (client_fd < 0) {
            vTaskDelay(pdMS_TO_TICKS(500));   // no client yet / クライアント未着
            continue;
        }

        // TCP keepalive: a client that vanishes without FIN (WiFi drop, sleep)
        // would otherwise hold the single CLI slot forever. ~60s detection.
        // TCP keepalive: FIN なしで消えたクライアント（WiFi 断・スリープ）が唯一の
        // CLI 枠を永久に塞ぐのを防ぐ。検出は約60秒。
        ::setsockopt(client_fd, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
#ifdef TCP_KEEPIDLE
        int idle = 30, interval = 10, count = 3;
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
#endif

        ESP_LOGI(TAG, "TCP CLI client connected");
        serveTcpClient(client_fd);
        ESP_LOGI(TAG, "TCP CLI client disconnected");
    }
}

// =============================================================================
// Command registry (R6) — static {name, help, func} table registered in a loop.
// コマンドレジストリ（R6）— 静的な {name, help, func} テーブルをループ登録。
// =============================================================================

struct CliCommand {
    const char* name;
    const char* help;
    esp_console_cmd_func_t func;
};

const CliCommand kCommands[] = {
    {"param",   "param [list|get <name>|set <name> <value>|save]", &cmd_param},
    {"status",  "Show flight state, pairing, attitude, battery, sensors", &cmd_status},
    {"sensor",  "sensor [imu|mag|baro|tof|flow|power|all] — print readings", &cmd_sensor},
    {"version", "Show firmware version / build date",            &cmd_version},
    {"mac",     "Show this vehicle's MAC and 4-hex-digit label",  &cmd_mac},
    {"pair",    "pair [start|status] — (re-)enter pairing / show bind", &cmd_pair},
    {"unpair",  "Clear pairing and re-enter pairing mode",       &cmd_unpair},
    {"arm",       "arm - ARM (STABILIZE / ACRO only; ALT_HOLD / POS_HOLD start an auto-takeoff)", &cmd_arm},
    {"disarm",    "disarm - DISARM from any armed state (ALT/POS in flight: auto-landing first)", &cmd_disarm},
    {"emergency", "emergency - stop the motors at once in any armed state", &cmd_emergency},
    {"mode",      "mode [stabilize|acro] - select the flight mode / show it", &cmd_mode},
    {"sound",   "sound [on|off|test [start|ok|fail]] — buzzer mute / play a cue", &cmd_sound},
    {"led",     "led <0-255> — body LED brightness",             &cmd_led},
    {"motor",   "motor [test <1-4> <0-100> [sec]|all <0-100> [sec]|sweep [duty% sec]|stop] — bench test (disarmed)", &cmd_motor},
    {"wifi",    "wifi [show|mode <sta|ap>|ssid <name>|pass <secret>] — telemetry WiFi", &cmd_wifi},
    {"magcal",  "magcal [start|stop|status|save|clear] — magnetometer calibration", &cmd_magcal},
    {"tof",     "tof merge [<max 0-6> [<threshold>] [both]] | tof irq | tof wait [irq|poll] — EXPERIMENT: VL53L3CX merge setting / GPIO1 interrupt lines / read method (changes: disarmed only)", &cmd_tof},
    {"stack",   "Show every task's stack usage in bytes (disarmed only)", &cmd_stack},
    {"reboot",  "Reboot the flight controller",                  &cmd_reboot},
};

void registerCommands()
{
    for (const CliCommand& command : kCommands) {
        esp_console_cmd_t cmd = {};
        cmd.command  = command.name;
        cmd.help     = command.help;
        cmd.hint     = nullptr;
        cmd.func     = command.func;
        cmd.argtable = nullptr;
        esp_console_cmd_register(&cmd);
    }
}

}  // namespace

void CLITask(void* pvParameters)
{
    (void)pvParameters;
    ESP_LOGI(TAG, "CLITask started");

    // Create the USB console REPL on the built-in USB Serial/JTAG controller
    // (hardware CDC: works even if the cable is plugged in after a battery boot).
    // esp_console_new_repl_usb_serial_jtag() runs esp_console_init() internally,
    // so commands must be registered AFTER it.
    // チップ内蔵 USB Serial/JTAG（ハードウェア CDC: 電池起動後にケーブルを挿しても
    // 通信できる）で USB コンソール REPL を生成する。
    // esp_console_new_repl_usb_serial_jtag() は内部で esp_console_init() を呼ぶため、
    // コマンド登録はこの後で行う。
    esp_console_repl_t* repl = nullptr;
    esp_console_repl_config_t repl_config = {};
    repl_config.max_history_len    = 16;
    repl_config.history_save_path  = nullptr;
    repl_config.task_stack_size    = config::STACK_CLI;
    repl_config.task_priority      = config::PRIORITY_CLI;
    repl_config.prompt             = "stampfly> ";
    repl_config.max_cmdline_length = 256;

    esp_console_dev_usb_serial_jtag_config_t usb_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();

    esp_err_t err = esp_console_new_repl_usb_serial_jtag(&usb_config, &repl_config, &repl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "console REPL init failed: %s — CLI disabled",
                 esp_err_to_name(err));
        vTaskDelete(nullptr);
        return;
    }

    esp_console_register_help_command();  // built-in 'help' / 組み込みの 'help'
    registerCommands();                   // R6 registry / R6 レジストリ

    // Start the interactive REPL — esp_console reads the USB serial line in its
    // own task. On the SILS host this is inert (commands stay registered and remain
    // dispatchable via a scenario console feeder).
    // 対話 REPL を起動 — esp_console が自前タスクで USB シリアル行を読む。SILS ホスト
    // では inert（コマンドは登録済みのままで、シナリオのコンソールフィーダから dispatch 可）。
    esp_console_start_repl(repl);

    // The REPL task now owns USB interactive input. This task serves the TCP
    // CLI (requirements §7: CLI = USB Serial / TCP): bench operations like the
    // motor test run on battery with the USB cable OFF, so commands must be
    // reachable over WiFi. Connect with `nc <vehicle-ip> 23` (SoftAP:
    // 192.168.10.1). On the SILS host the inert socket shim never accepts, so
    // this loop just idles.
    // 以降は REPL タスクが USB の対話入力を所有する。本タスクは TCP CLI を提供する
    // （要件§7: CLI = USB Serial / TCP）: モータテスト等のベンチ作業は USB ケーブルを
    // 外した電池駆動で行うため、コマンドは WiFi 経由で届く必要がある。接続は
    // `nc <機体IP> 23`（SoftAP なら 192.168.10.1）。SILS ホストでは inert ソケットシムが
    // accept しないため、このループは待機するだけ。
    runTcpCliServer();
}
