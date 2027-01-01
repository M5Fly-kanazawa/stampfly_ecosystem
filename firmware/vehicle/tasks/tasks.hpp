/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file tasks.hpp
 * @brief FreeRTOS task function declarations
 *        FreeRTOSタスク関数宣言
 *
 * All 16 task functions declared here. Each task file implements
 * one function. Tasks are started in main.cpp app_main().
 *
 * 全16タスク関数をここで宣言。各タスクファイルが1関数を実装する。
 * タスクはmain.cppのapp_main()で起動される。
 *
 * @design architecture.md §6 — Task design (16 tasks)                 [OK]
 * @design detailed_design.md §8 — Task list                           [OK]
 */

#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// === Task lifecycle (sf::tasks) ===
// === タスクのライフサイクル（sf::tasks） ===

namespace sf {
namespace tasks {

/// Create all 16 FreeRTOS tasks with their configured priorities/stacks/cores.
/// Called once from app_main() Phase 4 — keeps the entry point declarative.
/// 16 個の FreeRTOS タスクを所定の優先度/スタック/コアで生成する。app_main() の
/// Phase 4 から 1 回呼ぶ — エントリポイントを宣言的に保つ。
///
/// @design hardware_init.md §4 — Phase 4: tasks::start_all()           [OK]
void start_all();

/// Handle of the ControlTask, registered by the task itself at startup
/// (xTaskGetCurrentTaskHandle). ImuTask reads this to wake ControlTask after each
/// estimate. Returns nullptr until ControlTask has run its setup. Exposed through
/// this accessor, not an extern global (R3: no extern task handles).
/// ControlTask のハンドル。タスク自身が起動時に登録する（xTaskGetCurrentTaskHandle）。
/// ImuTask が推定後に ControlTask に通知して実行を再開させるために読む。ControlTask の setup 実行前は
/// nullptr。extern グローバルでなくこのアクセサで公開する（R3: extern 排除）。
TaskHandle_t control_handle();

/// True once ImuTask has finished initializing the BMI270 on the shared SPI bus
/// (success or terminal failure). FlowTask waits on this before initializing the
/// PMW3901: both init sequences manipulate chip-select lines at GPIO level on the
/// SAME bus from different cores, and a PMW3901 CS pulse landing inside a BMI270
/// init transaction makes both slaves drive MISO (electrical contention, corrupted
/// reads). Serializing the two inits removes the race by construction.
/// ImuTask が共有 SPI バス上の BMI270 初期化を終えたら true（成功・確定失敗とも）。
/// FlowTask はこれを待ってから PMW3901 を初期化する: 両者の init は同一バスの CS を
/// 別コアから GPIO レベルで操作し、BMI270 の init トランザクション中に PMW3901 の
/// CS パルスが重なると両スレーブが MISO を駆動（電気的競合・読み値化け）する。
/// 初期化の直列化で競合を構造的に排除する。
bool imu_spi_init_done();

/// Write every line waiting in the log sink to the console now (blocks until done). Call
/// it before something that ends the program (esp_restart) so the last messages are not
/// lost. Not for the 400 Hz tasks: a console write can wait. Does nothing until LogTask has
/// installed the sink (before that, ESP_LOG already writes straight to the console).
/// ログシンクで待っている行をすべて今コンソールへ書く（終わるまで待つ）。プログラムを終わらせる
/// 処理（esp_restart）の前に呼び、最後のメッセージを失わないようにする。400 Hz のタスクからは
/// 呼ばない: コンソールへの書き込みは待たされうる。LogTask がシンクを入れるまでは何もしない
/// （それ以前の ESP_LOG は既に直接コンソールへ出ている）。
void flush_log_sink();

}  // namespace tasks
}  // namespace sf

// === Core pipeline tasks (highest priority)
// === コアパイプラインタスク（最高優先度）

/// IMU reading + state estimation (400Hz, priority 24)
/// IMU読み取り + 状態推定（400Hz、優先度24）
void ImuTask(void* pvParameters);

/// Control + actuation (400Hz IMU-synced, priority 23)
/// 制御 + アクチュエーション（400Hz IMU同期、優先度23）
void ControlTask(void* pvParameters);

/// State management — event-driven (priority 22)
/// 状態管理 — イベント駆動（優先度22）
void StateTask(void* pvParameters);

// === Sensor tasks
// === センサタスク

/// Optical flow (100Hz, priority 20)
/// オプティカルフロー（100Hz、優先度20）
void FlowTask(void* pvParameters);

/// Magnetometer (25Hz, priority 18)
/// 地磁気（25Hz、優先度18）
void MagTask(void* pvParameters);

/// Barometer (50Hz, priority 16)
/// 気圧（50Hz、優先度16）
void BaroTask(void* pvParameters);

/// ToF + takeoff/landing manager (30Hz, priority 14)
/// ToF + 離着陸マネージャー（30Hz、優先度14）
void TofTask(void* pvParameters);

// === Communication and service tasks
// === 通信・サービスタスク

/// Communication + command processing (50Hz, priority 15)
/// 通信 + コマンド処理（50Hz、優先度15）
void CommTask(void* pvParameters);

/// Telemetry — UDP (50Hz, priority 13)
/// テレメトリ — UDP（50Hz、優先度13）
void TelemetryTask(void* pvParameters);

/// Power monitor + failsafe (10Hz, priority 12)
/// 電源モニタ + フェイルセーフ（10Hz、優先度12）
void PowerTask(void* pvParameters);

/// Button input (50Hz, priority 10)
/// ボタン入力（50Hz、優先度10）
void ButtonTask(void* pvParameters);

/// Notification — LED/buzzer (30Hz, priority 8)
/// 通知 — LED/ブザー（30Hz、優先度8）
void NotifyTask(void* pvParameters);

/// CLI + parameter access (20Hz, priority 5)
/// CLI + パラメータアクセス（20Hz、優先度5）
void CLITask(void* pvParameters);

/// Data logger + Blackbox (async, priority 5)
/// データロガー + Blackbox（非同期、優先度5）
void LogTask(void* pvParameters);

/// Tello-style network API — UDP:8889 text commands (priority 6)
/// Tello 風ネットワーク API — UDP:8889 テキストコマンド（優先度6）
void ApiTask(void* pvParameters);

/// Tello state stream — UDP:8890 ~10Hz state string for djitellopy (priority 6)
/// Tello 状態ストリーム — UDP:8890 で djitellopy 用状態文字列を ~10Hz 送出（優先度6）
void TelloStateTask(void* pvParameters);

/// Flies the stored show file (50Hz, priority 7)
/// 保存した演技ファイルを飛ばす（50Hz、優先度7）
void ShowTask(void* pvParameters);

/// UWB positioning, record only (one cycle per ~9 ms and anchor, priority 11); build option CONFIG_SF_ENABLE_UWB
/// UWB 測位、記録専用（1 周はアンカー 1 台あたり約 9 ms、優先度11）。ビルドの選択肢 CONFIG_SF_ENABLE_UWB
void UwbTask(void* pvParameters);
