/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_task.cpp
 * @brief UWB positioning task, RECORD ONLY (build option CONFIG_SF_ENABLE_UWB, default off)
 *        UWB 測位タスク。**記録専用**（ビルドの選択肢 CONFIG_SF_ENABLE_UWB。既定は無効）
 *
 * Ranges with each anchor in turn (about 9 ms per anchor), computes a position from the distances and
 * publishes both on uwb_measurement for the log and the CLI. It does NOT publish sensor_uwb, the topic the
 * estimator reads: the measured position cannot reach the estimator or the control, even with
 * eskf.use_uwb = 1. Connecting the two is a later stage (docs/plans/uwb-positioning.md).
 *
 * アンカーと 1 台ずつ測距し（1 台あたり約 9 ms）、距離から位置を計算して、両方を uwb_measurement に発行する
 * （ログと CLI のため）。推定器が読む sensor_uwb には**発行しない**: eskf.use_uwb = 1 にしても、測った位置が
 * 推定や制御に届くことはない。両者をつなぐのは後の段階（docs/plans/uwb-positioning.md）。
 *
 * @publisher  uwb_measurement
 * @subscriber none
 *
 * Failure classification (hardware_init.md §5): Optional. Without the module the task logs one warning and
 * ends; its stack is returned to the heap.
 * 失敗の分類（hardware_init.md §5）: Optional。モジュールが無ければ警告を 1 行出してタスクを終え、スタックはヒープに戻る。
 *
 * @design architecture.md §6 — UwbTask: optional, core 0, record only     [OK]
 * @design detailed_design.md §8 — UwbTask: priority 11, stack 8192        [OK]
 * @design topic_reference.md §3 — uwb_measurement: Latest                 [OK]
 * @design docs/plans/uwb-positioning.md — stage 2                         [OK]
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
    float fixed_height_m = 0.0f;
    sf::params::get_float("uwb.fixed_height", fixed_height_m);
    const esp_err_t err = g_uwb_tag.setAnchors(anchors, static_cast<size_t>(count), fixed_height_m);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "anchors rejected: %s", esp_err_to_name(err));
        return 0;
    }
    return static_cast<int>(count);
}

static const char* solveModeText(stampfly::UwbSolveMode mode)
{
    switch (mode) {
        case stampfly::UwbSolveMode::FixedHeight:      return "x,y at the fixed height";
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

    while (true) {
        stampfly::UwbCycle cycle{};
        if (g_uwb_tag.measure(cycle)) {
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
