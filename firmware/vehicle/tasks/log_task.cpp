/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file log_task.cpp
 * @brief Data logger + Blackbox task (100 Hz)
 *        データロガー + Blackboxタスク（100Hz）
 *
 * Drives sf::Logger, which samples the IMU / estimate / control / motor topics
 * into a binary Blackbox record on SPIFFS. The Blackbox session is gated on the
 * armed flag: one session spans one flight (ARM → DISARM), so the small SPIFFS
 * partition holds whole flights instead of ground idle. If no SPIFFS partition
 * exists, Logger::init() leaves it disabled and writes become no-ops (graceful).
 *
 * sf::Logger を駆動する。Logger は IMU/推定/制御/モータの各トピックを SPIFFS 上の
 * バイナリ Blackbox レコードに記録する。Blackbox セッションは armed フラグで判定
 * する: 1 セッション = 1 飛行（ARM→DISARM）。これにより小さな SPIFFS には地上待機で
 * なく飛行全体が残る。SPIFFS パーティションが無ければ init() が無効のままにし書き込みは
 * no-op になる（グレースフル）。
 *
 * LogTask also installs the log sink (sf_core/log_sink.cpp) when it starts and writes its console
 * exit every period; the WiFi exit of the same sink is read by TelemetryTask (Data Stream).
 * LogTask は起動時にログシンク（sf_core/log_sink.cpp）を入れ、毎周期そのコンソール側の出口を書く。同じシンクの
 * WiFi 側の出口は TelemetryTask（Data Stream）が読む。
 *
 * @design architecture.md §5 — Log flow: all topics → logger          [OK]
 * @design architecture.md §6 — LogTask: Data Logger + Blackbox        [OK]
 * @design detailed_design.md §8 — LogTask: 100 Hz, priority 5         [OK]
 * @design requirements.md §7 — Blackbox (SPIFFS)                      [OK]
 * @design detailed_design.md §8 — Log sink: 400 Hz tasks never wait for the console  [OK]
 * @design detailed_design.md §6 — Learned values are saved here (NVS), only while disarmed  [OK]
 * @subscriber system_mode, sensor_imu, estimate_state, control_output, actuator_motor, learned_params
 */

// LogTask is also the owner of a job that must never run on a 400 Hz task: saving the values the controller learned
// in flight (hover thrust, attitude trim) to NVS while the craft is not armed. A flash write stalls every task that runs
// from flash for its duration, so it is done only on the ground; LogTask already owns the other flash writer (the
// Blackbox), has the lowest priority and no deadline.
// LogTask は、400 Hz のタスクで行ってはならない仕事の担い手でもある: 制御器が飛行中に学習した値（ホバー推力・姿勢トリム）
// を、機体が ARM されていない間に NVS へ保存する。フラッシュの書き込みは、その間フラッシュ上のコードで動くすべてのタスクを
// 止めるので、地上でだけ行う。LogTask は既にもう 1 つのフラッシュの書き手（Blackbox）を持ち、優先度が最も低く、締切がない。

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include "esp_log.h"
#include "esp_timer.h"
#include "tasks.hpp"
#include "topics.hpp"
#include "config.hpp"
#include "logger.hpp"
#include "log_sink.hpp"   // the log sink (ESP_LOG → rings → console / WiFi) / ログシンク（ESP_LOG → リング → コンソール / WiFi）
#include "params.hpp"   // log.blackbox.enable gate, saving the learned values / Blackbox 有効化の条件、学習した値の保存
#include "flight_state.hpp"            // FlightState: saving is allowed while disarmed only / FlightState: 保存は DISARM の間だけ
#include "learned_params_policy.hpp"   // when the learned values may be saved / 学習した値を保存してよい時機

static const char* TAG = "LogTask";

namespace {

/// Console bytes written per LogTask period. Small enough that one period is not spent
/// waiting on a slow console (a stalled USB host makes a write wait up to 50 ms; the
/// Blackbox record of this task can then miss a period).
/// LogTask の 1 周期にコンソールへ書くバイト数。1 周期を遅いコンソールの待ちで使い切らない
/// 程度に小さくする（USB のホストが止まると書き込みは最大 50 ms 待つ。その間、本タスクの
/// Blackbox 記録が 1 周期抜けうる）。
constexpr size_t kDrainBytesPerPeriod = 512;

// -----------------------------------------------------------------------------
// Saving the learned values (detailed_design.md §6)
// 学習した値の保存（detailed_design.md §6）
// -----------------------------------------------------------------------------

/// One learned value and the parameter it is saved as.
/// 学習した値 1 つと、保存先のパラメータ。
struct LearnedItem {
    const char* name;    ///< parameter name / パラメータ名
    float       value;   ///< learned value / 学習した値
};

/// Two values differ when they are further apart than this (the float round trip of hover_thrust / (m·g) is not
/// exact, and an unchanged value must not wear the flash). Far below any change one learned flight makes.
/// この値より離れていれば違う値とみなす（hover_thrust / (m·g) の float の往復は厳密でなく、変わっていない値で
/// フラッシュを摩耗させてはならない）。学習した飛行 1 回が起こす変化よりずっと小さい。
constexpr float kLearnedValueTolerance = 1.0e-6f;

/// True while the craft is not armed and may be saved: the states with the motors off (IDLE_GROUND, and
/// IDLE_HELD, where the craft is held in the hand).
/// 機体が ARM されておらず保存してよい間は true: モータが止まっている状態（IDLE_GROUND と、手に持った IDLE_HELD）。
bool savingAllowed()
{
    const sf::FlightState state = static_cast<sf::FlightState>(sf::system_mode.latest().state);
    return state == sf::FlightState::IDLE_GROUND || state == sf::FlightState::IDLE_HELD;
}

/// Copy every learned value that differs from the parameter store into it (RAM only, no flash; the parameter
/// callback makes the controller reload them) and mark it pending for NVS. All values are copied before the first
/// flash write, so a controller reload never sees a half-updated set.
/// パラメータの保管庫と違う学習値をすべて保管庫へ写し（RAM だけでフラッシュは書かない。パラメータのコールバックで制御器が
/// 読み直す）、NVS への保存待ちとして印す。最初のフラッシュの書き込みより前にすべて写すので、制御器の読み直しが
/// 半分だけ更新された組を見ることはない。
void stageLearnedValues(const LearnedItem (&items)[sf::LearnedParamsPersistPolicy::kItemCount],
                        sf::LearnedParamsPersistPolicy& policy)
{
    for (size_t i = 0; i < sf::LearnedParamsPersistPolicy::kItemCount; ++i) {
        float stored = 0.0f;
        sf::params::get_float(items[i].name, stored);
        if (std::fabs(items[i].value - stored) <= kLearnedValueTolerance) {
            continue;
        }
        if (sf::params::set_float(items[i].name, items[i].value)) {
            policy.markPending(i);
        } else {
            ESP_LOGW(TAG, "Persist: %s = %f rejected (out of range), not saved", items[i].name,
                     static_cast<double>(items[i].value));
        }
    }
}

/// Write the pending items to NVS one at a time (each save_one() is one short flash write). The flight state is read
/// again before every write: an ARM that arrived stops the remaining writes, which stay pending for the next DISARM.
/// Returns true when nothing is pending any more. An item whose write fails is dropped (logged), so a broken NVS is
/// not retried every period; its value stays in the parameter store until the next learned flight.
/// 保存待ちの項目を 1 つずつ NVS へ書く（save_one() 1 回が短いフラッシュの書き込み 1 回）。書く前に毎回、飛行状態を
/// 読み直す: ARM が来ていたら残りの書き込みをやめ、それらは次の DISARM まで保存待ちのまま残る。保存待ちが無くなったら
/// true。書き込みに失敗した項目は（ログに出して）落とす。壊れた NVS を毎周期試し直さないため。その値は次に学習した飛行まで
/// パラメータの保管庫に残る。
bool writePendingToNvs(const LearnedItem (&items)[sf::LearnedParamsPersistPolicy::kItemCount],
                       sf::LearnedParamsPersistPolicy& policy)
{
    for (size_t i = 0; i < sf::LearnedParamsPersistPolicy::kItemCount; ++i) {
        if (!policy.isPending(i)) {
            continue;
        }
        if (!savingAllowed()) {
            ESP_LOGW(TAG, "Persist: armed during the save; the remaining values wait for the next DISARM");
            return false;
        }
        if (!sf::params::save_one(items[i].name)) {
            ESP_LOGW(TAG, "Persist: %s was not saved (NVS error)", items[i].name);
        }
        policy.clearPending(i);
    }
    return true;
}

/// Save one revision of the learned values: stage the changed values in RAM, then write them to NVS while the craft
/// stays disarmed, and log the time it took and the stack left. Returns true when the revision is done.
/// 学習した値の revision を 1 つ保存する: 変わった値を RAM に写し、機体が DISARM のままの間に NVS へ書き、所要時間と
/// 残りのスタックをログに出す。revision を処理し終えたら true。
bool saveLearnedParams(const sf::LearnedParams& learned, sf::LearnedParamsPersistPolicy& policy)
{
    const LearnedItem items[sf::LearnedParamsPersistPolicy::kItemCount] = {
        {"hover.thrust_corr",   learned.hover_thrust_corr},
        {"attitude.roll.trim",  learned.roll_trim},
        {"attitude.pitch.trim", learned.pitch_trim},
    };
    stageLearnedValues(items, policy);
    if (!policy.anyPending()) {
        ESP_LOGI(TAG, "Persist: revision %lu equals the saved values, nothing written",
                 static_cast<unsigned long>(learned.revision));
        return true;
    }
    ESP_LOGI(TAG, "Persist: saving revision %lu (disarmed)", static_cast<unsigned long>(learned.revision));
    const int64_t started_us = esp_timer_get_time();
    if (!writePendingToNvs(items, policy)) {
        return false;
    }
    ESP_LOGI(TAG, "Persist: saved revision %lu in %lu ms (LogTask stack free %u B)",
             static_cast<unsigned long>(learned.revision),
             static_cast<unsigned long>((esp_timer_get_time() - started_us) / 1000),
             static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    return true;
}

}  // namespace

namespace sf {
namespace tasks {

void flush_log_sink()
{
    log_sink::flushToConsole();
}

}  // namespace tasks
}  // namespace sf

/// Logging cadence: 100 Hz (matches the 76-byte BlackboxRecord budget).
/// ロギング周期: 100Hz（76 バイト BlackboxRecord の収支に整合）。
static constexpr TickType_t kPeriodTicks = pdMS_TO_TICKS(10);

void LogTask(void* pvParameters)
{
    sf::log_sink::install();   // from here every ESP_LOG goes through the sink / 以後の ESP_LOG はすべてシンク経由
    ESP_LOGI(TAG, "LogTask started");

    sf::Logger logger;
    logger.init();
    logger.setMode(sf::LogMode::BLACKBOX);

    bool was_armed = false;
    sf::LearnedParamsPersistPolicy persist_policy;   // when the values learned in flight may be saved / 飛行中に学習した値を保存してよい時機

    while (true) {
        sf::log_sink::drainToConsole(kDrainBytesPerPeriod);   // console writes for the lines logged since the last period / 前の周期以降に出たログのコンソール出力

        // Record while armed; flush+close on the disarm edge. update() lazy-opens
        // the session file on its first call (and rotates at the size cap), so the
        // session spans exactly one flight (ARM → DISARM).
        // ARM 中は記録、DISARM 立ち下がりで flush+close。update() が初回呼び出しで
        // セッションファイルを遅延 open する（上限でローテート）ので、セッションは
        // ちょうど 1 飛行（ARM→DISARM）になる。
        const sf::SystemMode mode = sf::system_mode.latest();

        // Blackbox is gated on log.blackbox.enable (DEFAULT OFF): each in-flight SPIFFS
        // write erases flash, which disables the flash cache and STALLS BOTH CORES for
        // ~37ms — the 400Hz control loop freezes ~every 0.5s and the craft kicks (yaw).
        // Off by default so flight is stall-free; analysis uses WiFi telemetry instead.
        // Blackbox は log.blackbox.enable で判定（既定 OFF）: 飛行中の SPIFFS 書込は
        // フラッシュ消去でキャッシュ無効化し両コアを ~37ms 停止 → 400Hz 制御が約0.5秒毎に
        // 凍結し機体がキック（ヨー）。既定 OFF で飛行をストールなしに。解析は WiFi で行う。
        int32_t blackbox_enable = 0;
        sf::params::get_int("log.blackbox.enable", blackbox_enable);

        if (mode.armed && blackbox_enable != 0) {
            logger.update();
        } else if (was_armed) {
            logger.stopSession();
        }
        was_armed = mode.armed;

        // Save the values learned in the last flight, once, while the craft is disarmed (never armed).
        // 前の飛行で学習した値を、機体が DISARM の間に 1 回保存する（ARM 中は決して保存しない）。
        const sf::LearnedParams learned = sf::learned_params.latest();
        if (persist_policy.shouldSave(learned.revision, savingAllowed()) && saveLearnedParams(learned, persist_policy)) {
            persist_policy.markSaved(learned.revision);
        }

        vTaskDelay(kPeriodTicks);
    }
}
