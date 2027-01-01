/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_task.cpp
 * @brief UWB positioning task (build option CONFIG_SF_ENABLE_UWB, default off)
 *        UWB 測位タスク（ビルドの選択肢 CONFIG_SF_ENABLE_UWB。既定は無効）
 *
 * Ranges with each anchor in turn (about 9 ms per anchor) and computes the position from the distances. The
 * horizontal position goes to the estimator on sensor_uwb; the estimator applies it only with eskf.use_uwb = 1
 * (default 0). Everything that was measured goes to the log and the CLI on uwb_measurement.
 *
 * The solver is given the height of the craft: the height on the floor (uwb.fixed_height) plus the estimated
 * altitude, which comes from the ToF. See uwb_position_solver.hpp for the reasons.
 *
 * アンカーと 1 台ずつ測距し（1 台あたり約 9 ms）、距離から位置を計算する。水平位置は sensor_uwb で推定器に渡す。
 * 推定器が適用するのは eskf.use_uwb = 1（既定は 0）のときだけ。測った内容はすべて uwb_measurement に発行する
 * （ログと CLI のため）。
 *
 * ソルバには機体の高さを与える: 床にあるときの高さ（uwb.fixed_height）に、ToF による推定高度を足した値。理由は
 * uwb_position_solver.hpp を参照。
 *
 * @publisher  sensor_uwb, uwb_measurement
 * @subscriber estimate_state
 *
 * Failure classification (hardware_init.md §5): Optional. Without the module the task logs one warning and
 * ends; its stack is returned to the heap.
 * 失敗の分類（hardware_init.md §5）: Optional。モジュールが無ければ警告を 1 行出してタスクを終え、スタックはヒープに戻る。
 *
 * @design architecture.md §6 — UwbTask: optional, core 0                  [OK]
 * @design detailed_design.md §8 — UwbTask: priority 11, stack 8192        [OK]
 * @design topic_reference.md §3 — uwb_measurement: Latest                 [OK]
 * @design docs/plans/uwb-positioning.md §2 — from the module to the estimator  [OK]
 */

#include "freertos/FreeRTOS.h"   // brings in sdkconfig.h / sdkconfig.h もここから入る

#if CONFIG_SF_ENABLE_UWB

#include <algorithm>
#include <cstdio>
#include <iterator>

#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "topics.hpp"
#include "params.hpp"
#include "config.hpp"
#include "sf_board.hpp"
#include "uwb_tag_wrapper.hpp"

static const char* TAG = "UwbTask";

static_assert(sf::kUwbMaxAnchors == static_cast<int>(stampfly::kUwbMaxAnchors),
              "the topic and the driver must agree on the number of anchors");

/// UWB tag — task-local file-scope static (no extern global).
/// UWB のタグ — タスクローカルなファイルスコープ static（extern グローバル禁止）。
static stampfly::UwbTagWrapper g_uwb_tag;

/// Free internal RAM a task stack or a buffer can use [bytes].
/// タスクのスタックやバッファに使える内蔵 RAM の空き [バイト]。
static unsigned long freeInternalRam()
{
    return static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

static stampfly::UwbTagWrapper::Config tagConfig()
{
    const sf::internal::board::UwbSpiBus bus = sf::internal::board::uwb_spi();
    stampfly::UwbTagWrapper::Config cfg{};
    cfg.spi_host      = bus.host;
    cfg.pin_mosi      = bus.mosi;
    cfg.pin_miso      = bus.miso;
    cfg.pin_sck       = bus.sclk;
    cfg.pin_cs        = config::GPIO_UWB_CS;
    cfg.pin_reset     = config::GPIO_UWB_RESET;
    cfg.pin_irq       = config::GPIO_UWB_IRQ;
    cfg.pin_wakeup    = config::GPIO_UWB_WAKEUP;
    cfg.slow_clock_hz = config::UWB_SPI_SLOW_HZ;
    cfg.fast_clock_hz = config::UWB_SPI_FAST_HZ;
    return cfg;
}

/// One anchor from its parameters uwb.anchor<number>.* (number counts from 1).
/// パラメータ uwb.anchor<番号>.* からアンカー 1 台分を読む（番号は 1 から）。
static stampfly::UwbAnchor anchorFromParams(int number)
{
    char name[24];
    const auto readFloat = [&](const char* field) {
        float value = 0.0f;
        std::snprintf(name, sizeof(name), "uwb.anchor%d.%s", number, field);
        sf::params::get_float(name, value);
        return value;
    };

    int32_t address = 0;
    std::snprintf(name, sizeof(name), "uwb.anchor%d.addr", number);
    sf::params::get_int(name, address);

    stampfly::UwbAnchor anchor{};
    anchor.address          = static_cast<uint16_t>(address);
    anchor.position_room[0] = readFloat("x");
    anchor.position_room[1] = readFloat("y");
    anchor.position_room[2] = readFloat("z");
    anchor.antenna_delay_m  = readFloat("delay");
    return anchor;
}

/// Hand the anchors in the parameters to the driver.
/// パラメータのアンカーをドライバに渡す。
/// @return number of anchors, 0 when none is configured / アンカーの数。設定が無ければ 0
static int configureAnchors()
{
    int32_t count = 0;
    sf::params::get_int("uwb.anchor.count", count);
    count = std::clamp<int32_t>(count, 0, sf::kUwbMaxAnchors);
    if (count == 0) {
        return 0;
    }

    stampfly::UwbAnchor anchors[sf::kUwbMaxAnchors];
    for (int i = 0; i < count; ++i) {
        anchors[i] = anchorFromParams(i + 1);
    }
    const esp_err_t err = g_uwb_tag.setAnchors(anchors, static_cast<size_t>(count));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "anchors rejected: %s", esp_err_to_name(err));
        return 0;
    }
    return static_cast<int>(count);
}

static const char* solveModeText(stampfly::UwbSolveMode mode)
{
    switch (mode) {
        case stampfly::UwbSolveMode::FixedHeight:      return "x,y at the known height";
        case stampfly::UwbSolveMode::ThreeDimensional: return "x,y,z";
        default:                                       return "distances only";
    }
}

/// Start the radio and register the anchors. Publishes the outcome.
/// 無線チップを起動し、アンカーを登録する。結果を発行する。
/// @return true when there is something to measure / 測る対象があれば true
static bool startTag(sf::UwbMeasurement& measurement)
{
    const unsigned long ram_before = freeInternalRam();
    const esp_err_t err = g_uwb_tag.init(tagConfig());
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UWB module not started: %s — UWB disabled (Optional)", esp_err_to_name(err));
        measurement.state = sf::UwbTaskState::ModuleAbsent;
        sf::uwb_measurement.publish(measurement);
        return false;
    }

    const int anchors = configureAnchors();
    measurement.device_id          = g_uwb_tag.deviceId();
    measurement.anchors_configured = static_cast<uint8_t>(anchors);
    measurement.fixed_height       = (g_uwb_tag.solveMode() == stampfly::UwbSolveMode::FixedHeight);
    measurement.state = (anchors > 0) ? sf::UwbTaskState::Ranging : sf::UwbTaskState::NoAnchors;
    sf::uwb_measurement.publish(measurement);

    ESP_LOGI(TAG, "%d anchors, solving %s; free RAM %lu B before, %lu B after the start",
             anchors, solveModeText(g_uwb_tag.solveMode()), ram_before, freeInternalRam());
    if (anchors == 0) {
        ESP_LOGI(TAG, "uwb.anchor.count is 0: the radio answers, nothing to measure");
        return false;
    }
    return true;
}

/// Room height of the tag now: its height on the floor plus the estimated altitude.
/// 今のタグの部屋での高さ: 床にあるときの高さ ＋ 推定高度。
static float tagHeight(float floor_height_m)
{
    return floor_height_m - sf::estimate_state.latest().position[2];   // NED: z is down / NED: z は下向き
}

/// Give the horizontal position of one cycle to the estimator. A cycle without a position is not published: the
/// estimator side detects the silence.
/// 1 周ぶんの水平位置を推定器に渡す。位置が出なかった周は発行しない: 途絶は推定器の側が検出する。
static void publishFix(const stampfly::UwbCycle& cycle, float tag_height_m)
{
    if (!cycle.horizontal_valid) {
        return;
    }
    sf::UwbFix fix{};
    fix.position_room[0] = cycle.horizontal_room[0];
    fix.position_room[1] = cycle.horizontal_room[1];
    fix.position_room[2] = tag_height_m;
    fix.sigma_m          = cycle.horizontal_sigma_m;
    fix.anchors_used     = cycle.horizontal_anchors;
    fix.valid            = true;
    fix.timestamp        = cycle.timestamp_us;
    sf::sensor_uwb.publish(fix);
}

/// Copy one ranging cycle into the topic format.
/// 測距 1 周の結果をトピックの形に写す。
static void copyCycle(const stampfly::UwbCycle& cycle, sf::UwbMeasurement& out)
{
    std::copy(std::begin(cycle.position_room), std::end(cycle.position_room), out.position_room);
    std::copy(std::begin(cycle.distance_m), std::end(cycle.distance_m), out.distance_m);
    for (int i = 0; i < out.anchors_configured; ++i) {
        const stampfly::UwbAnchorCount count = g_uwb_tag.anchorCount(static_cast<size_t>(i));
        out.attempts[i]  = count.attempts;
        out.successes[i] = count.successes;
    }
    out.sigma_m       = cycle.sigma_m;
    out.residual_m    = cycle.residual_m;
    out.cycle_ms      = cycle.cycle_ms;
    out.solve_us      = cycle.solve_us;
    out.anchors_used  = cycle.anchors_used;
    out.excluded_mask = cycle.excluded_mask;
    out.valid         = cycle.valid;
    out.ambiguous     = cycle.ambiguous;
    out.timestamp     = cycle.timestamp_us;
    out.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
}

void UwbTask(void* /*pvParameters*/)
{
    ESP_LOGI(TAG, "UwbTask started");

    sf::UwbMeasurement measurement{};
    if (!startTag(measurement)) {
        vTaskDelete(NULL);
        return;
    }

    float floor_height_m = 0.0f;
    sf::params::get_float("uwb.fixed_height", floor_height_m);

    while (true) {
        stampfly::UwbCycle cycle{};
        const float tag_height_m = tagHeight(floor_height_m);
        if (g_uwb_tag.measure(tag_height_m, cycle)) {
            publishFix(cycle, tag_height_m);
            copyCycle(cycle, measurement);
            sf::uwb_measurement.publish(measurement);
        }
        // The cycle itself sets the pace: the next one starts at once. One tick always goes to the lower tasks,
        // also when the radio stops answering and every ranging fails without waiting.
        // 周期は測距そのものが決める: 次の周はすぐ始める。無線チップが応答しなくなり、どの測距も待たずに失敗する
        // ときでも、1 ティックは必ず下位のタスクに渡す。
        vTaskDelay(1);
    }
}

#endif  // CONFIG_SF_ENABLE_UWB
