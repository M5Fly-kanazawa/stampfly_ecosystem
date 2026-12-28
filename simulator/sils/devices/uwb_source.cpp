/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_source.cpp
 * @brief Simulated UWB positioning task (uwb_source.hpp).
 *        模擬の UWB 測位タスク（uwb_source.hpp）。
 *
 * @publisher  sensor_uwb
 * @subscriber none
 */

#include "uwb_source.hpp"

#include <algorithm>
#include <deque>
#include <map>

#include "uwb_model.hpp"
#include "virtual_board.hpp"

#include "topics.hpp"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

// Ranging cycle measured with 4 anchors: 35 ms (28.6 Hz). / アンカー 4 台で実測した測距の周期: 35 ms（28.6 Hz）。
constexpr int64_t kCycleUs = 35000;
constexpr uint8_t kAnchors = 4;
// Core and priority planned for the UWB task of the vehicle. / 機体の UWB タスクに予定しているコアと優先度。
constexpr UBaseType_t kTaskPriority = 11;
constexpr BaseType_t  kTaskCore     = 0;
constexpr uint32_t    kTaskStack    = 8192;

struct DelayedFix {
    sf::UwbFix fix;
    int64_t    publish_at_us;
};

sils::UwbModel g_model;
bool           g_enabled      = false;
bool           g_task_created = false;

DelayedFix measureNow(int64_t now_us)
{
    DelayedFix delayed{};
    float north = 0.0f;
    float east  = 0.0f;
    float yaw   = 0.0f;
    delayed.fix.valid = sils_board_true_horizontal_pose(&north, &east, &yaw) != 0;
    g_model.measure(north, east, delayed.fix.position_room[0], delayed.fix.position_room[1]);
    delayed.fix.sigma_m      = g_model.config.noise_m;
    delayed.fix.anchors_used = kAnchors;
    delayed.fix.timestamp    = static_cast<uint32_t>(now_us);
    delayed.publish_at_us    = now_us + static_cast<int64_t>(g_model.config.delay_s * 1e6f);
    return delayed;
}

void uwbSourceTask(void*)
{
    std::deque<DelayedFix> in_flight;   // measured, not yet published / 測定済みで未発行
    int64_t next_cycle_us = esp_timer_get_time();
    for (;;) {
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_cycle_us) {
            if (g_enabled) in_flight.push_back(measureNow(now_us));
            next_cycle_us += kCycleUs;
        }
        while (!in_flight.empty() && in_flight.front().publish_at_us <= now_us) {
            sf::sensor_uwb.publish(in_flight.front().fix);
            in_flight.pop_front();
        }
        int64_t wake_us = next_cycle_us;
        if (!in_flight.empty()) wake_us = std::min(wake_us, in_flight.front().publish_at_us);
        const int64_t wait_ms = (wake_us - now_us + 999) / 1000;
        vTaskDelay(pdMS_TO_TICKS(std::max<int64_t>(wait_ms, 1)));
    }
}

const std::map<std::string, float sils::UwbModelConfig::*>& modelKeys()
{
    static const std::map<std::string, float sils::UwbModelConfig::*> keys = {
        {"noise", &sils::UwbModelConfig::noise_m},
        {"delay", &sils::UwbModelConfig::delay_s},
        {"heading", &sils::UwbModelConfig::heading_deg},
        {"outlier_rate", &sils::UwbModelConfig::outlier_rate},
        {"outlier_size", &sils::UwbModelConfig::outlier_size_m},
        {"shift", &sils::UwbModelConfig::shift_m},
    };
    return keys;
}

}  // namespace

namespace sils {

bool uwb_key_known(const std::string& key)
{
    return key == "on" || key == "off" || modelKeys().count(key) > 0;
}

void uwb_set(const std::string& key, float value)
{
    const auto property = modelKeys().find(key);
    if (property != modelKeys().end()) {
        g_model.config.*(property->second) = value;
        return;
    }
    g_enabled = (key == "on");
    if (g_enabled && !g_task_created) {
        g_task_created = true;
        float north = 0.0f;
        float east  = 0.0f;
        sils_board_true_horizontal_pose(&north, &east, &g_model.boot_yaw_rad);   // switch on while the craft rests / 機体が静止している間に on にする
        xTaskCreatePinnedToCore(uwbSourceTask, "uwb_source", kTaskStack, nullptr, kTaskPriority, nullptr, kTaskCore);
    }
}

}  // namespace sils
