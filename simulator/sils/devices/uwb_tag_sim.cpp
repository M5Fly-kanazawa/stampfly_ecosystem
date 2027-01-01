/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_tag_sim.cpp
 * @brief Stand-in for the UWB driver (sf_hal_uwb/uwb_tag_wrapper.cpp): no module, or a simulated one (uwb_tag_sim.hpp)
 *        UWB ドライバ（sf_hal_uwb/uwb_tag_wrapper.cpp）の代わり: モジュール無し、または模擬のモジュール（uwb_tag_sim.hpp）
 *
 * The radio is not simulated, only its result: one distance per anchor, each measured at its own time within the cycle.
 * The position is computed by the firmware's own solver (sf_hal_uwb/uwb_position_solver.cpp).
 * 無線は模擬せず、その結果だけを作る: アンカーごとに 1 つの距離で、1 周の中のそれぞれの時刻に測る。位置は、ファーム自身の
 * ソルバ（sf_hal_uwb/uwb_position_solver.cpp）が計算する。
 */

#include "uwb_tag_sim.hpp"

#include <cmath>
#include <map>
#include <random>

#include "uwb_model.hpp"
#include "uwb_position_solver.hpp"
#include "uwb_tag_wrapper.hpp"
#include "virtual_board.hpp"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr uint32_t kDeviceId = 0xDECA0314;   // what a QM33120W answers / QM33120W の応答
constexpr uint32_t kStartMs  = 50;           // the scenario's settings of t = 0 are applied meanwhile / この間にシナリオの t = 0 の設定が適用される
constexpr uint32_t kRangingMs = 9;           // one anchor, measured on the bench / アンカー 1 台。卓上の実測値
constexpr uint32_t kNoAnswerMs = 33;         // three tries of 9 ms and two waits of 2 ms, rounded up / 9 ms の試行 3 回と 2 ms の待ち 2 回（切り上げ）
constexpr uint32_t kSeed = 20270101;

struct RangeModelConfig {
    float noise_m     = 0.05f;   ///< white noise of a distance, 1 sigma [m] / 距離の白色ノイズ（1σ）[m]
    float drop_rate   = 0.0f;    ///< share of the rangings without an answer / 応答が無い測距の割合
    float long_rate   = 0.0f;    ///< share of the distances that are too long (reflection) / 長すぎる距離（反射）の割合
    float long_size_m = 1.0f;    ///< by how much [m] / その長さ [m]
    float heading_deg = 0.0f;    ///< as in the scenario `uwb` / シナリオ `uwb` と同じ
};

bool             g_has_module = false;
bool             g_answering  = false;
RangeModelConfig g_config;
float            g_error_m[stampfly::kUwbMaxAnchors] = {};   // constant error per anchor: not calibrated / アンカーごとの一定の誤差: 未校正の分

const std::map<std::string, float RangeModelConfig::*>& modelKeys()
{
    static const std::map<std::string, float RangeModelConfig::*> keys = {
        {"noise", &RangeModelConfig::noise_m},         {"drop_rate", &RangeModelConfig::drop_rate},
        {"long_rate", &RangeModelConfig::long_rate},   {"long_size", &RangeModelConfig::long_size_m},
        {"heading", &RangeModelConfig::heading_deg},
    };
    return keys;
}

/// Index of the anchor in `error1`..`error8`, or -1. / `error1`〜`error8` のアンカーの添字。違えば −1。
int errorKeyIndex(const std::string& key)
{
    constexpr char kPrefix[] = "error";
    constexpr size_t kPrefixLength = sizeof(kPrefix) - 1;
    if (key.size() != kPrefixLength + 1 || key.compare(0, kPrefixLength, kPrefix) != 0) return -1;
    const int index = key.back() - '1';
    return (index >= 0 && index < static_cast<int>(stampfly::kUwbMaxAnchors)) ? index : -1;
}

}  // namespace

namespace stampfly {

struct UwbTagWrapper::Impl {
    UwbPositionSolver solver;
    UwbAnchor         anchors[kUwbMaxAnchors] = {};
    size_t            count = 0;
    UwbAnchorCount    counts[kUwbMaxAnchors] = {};
    sils::UwbModel    room;   // only its room frame is used / 部屋の座標系だけを使う
    std::mt19937      rng{kSeed};
    std::normal_distribution<float>       normal{0.0f, 1.0f};
    std::uniform_real_distribution<float> uniform{0.0f, 1.0f};

    uwb::RangingSample range(size_t index);
};

/// Range with one anchor from the true place of the craft now. / 今の機体の真の位置から、アンカー 1 台と測距する。
uwb::RangingSample UwbTagWrapper::Impl::range(size_t index)
{
    uwb::RangingSample sample;
    sample.anchor_index = index;
    sample.t_us         = esp_timer_get_time();
    sample.ok           = g_answering && uniform(rng) >= g_config.drop_rate;
    ++counts[index].attempts;
    if (!sample.ok) return sample;
    ++counts[index].successes;

    float north = 0.0f, east = 0.0f, yaw = 0.0f, x = 0.0f, y = 0.0f;
    sils_board_true_horizontal_pose(&north, &east, &yaw);
    room.config.heading_deg = g_config.heading_deg;
    room.toRoom(north, east, x, y);
    const float* anchor = anchors[index].position_room;
    const float distance = std::hypot(x - anchor[0], y - anchor[1], sils_board_true_height() - anchor[2]);
    sample.distance_m = distance + anchors[index].antenna_delay_m + g_error_m[index] + g_config.noise_m * normal(rng);
    if (uniform(rng) < g_config.long_rate) sample.distance_m += g_config.long_size_m;
    return sample;
}

UwbTagWrapper::~UwbTagWrapper() { delete impl_; }

esp_err_t UwbTagWrapper::init(const Config&)
{
    if (!g_has_module) return ESP_ERR_NOT_FOUND;
    vTaskDelay(pdMS_TO_TICKS(kStartMs));
    impl_ = new Impl;
    float north = 0.0f, east = 0.0f;
    sils_board_true_horizontal_pose(&north, &east, &impl_->room.boot_yaw_rad);
    return ESP_OK;
}

esp_err_t UwbTagWrapper::setAnchors(const UwbAnchor* anchors, size_t count)
{
    if (impl_ == nullptr) return ESP_ERR_INVALID_STATE;
    if (!impl_->solver.setAnchors(anchors, count)) return ESP_ERR_INVALID_ARG;
    std::copy(anchors, anchors + count, impl_->anchors);
    impl_->count = count;
    return ESP_OK;
}

bool UwbTagWrapper::measure(float tag_height_m, UwbCycle& cycle)
{
    if (impl_ == nullptr || impl_->count == 0) return false;
    cycle = UwbCycle{};
    const int64_t start_us = esp_timer_get_time();
    uwb::RangingSample samples[kUwbMaxAnchors];
    int64_t time_sum_us = 0;
    int     answers     = 0;
    for (size_t i = 0; i < impl_->count; ++i) {
        samples[i] = impl_->range(i);
        if (samples[i].ok) {
            time_sum_us += samples[i].t_us - start_us;
            ++answers;
        }
        vTaskDelay(pdMS_TO_TICKS(samples[i].ok ? kRangingMs : kNoAnswerMs));
    }
    cycle.timestamp_us = static_cast<uint32_t>(start_us + (answers > 0 ? time_sum_us / answers : 0));
    cycle.cycle_ms     = static_cast<uint32_t>((esp_timer_get_time() - start_us) / 1000);
    impl_->solver.solve(samples, impl_->count, tag_height_m, cycle);
    return true;
}

UwbAnchorCount UwbTagWrapper::anchorCount(size_t index) const
{
    return (impl_ != nullptr && index < kUwbMaxAnchors) ? impl_->counts[index] : UwbAnchorCount{};
}

UwbSolveMode UwbTagWrapper::solveMode() const
{
    return (impl_ != nullptr) ? impl_->solver.mode() : UwbSolveMode::DistancesOnly;
}

uint32_t UwbTagWrapper::deviceId() const { return (impl_ != nullptr) ? kDeviceId : 0; }

}  // namespace stampfly

namespace sils {

void uwb_range_fit_module() { g_has_module = true; }

bool uwb_range_key_known(const std::string& key)
{
    return key == "on" || key == "off" || modelKeys().count(key) > 0 || errorKeyIndex(key) >= 0;
}

void uwb_range_set(const std::string& key, float value)
{
    const auto property = modelKeys().find(key);
    if (property != modelKeys().end()) {
        g_config.*(property->second) = value;
        return;
    }
    const int anchor = errorKeyIndex(key);
    if (anchor >= 0) {
        g_error_m[anchor] = value;
        return;
    }
    g_answering = (key == "on");
}

}  // namespace sils
