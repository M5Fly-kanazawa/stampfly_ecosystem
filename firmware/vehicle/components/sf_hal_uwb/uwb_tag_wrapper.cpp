/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_tag_wrapper.cpp
 * @brief UWB ranging tag on the vendored localizer (uwb_tag_wrapper.hpp)
 *        取り込んだ測位ライブラリを使う UWB 測距のタグ（uwb_tag_wrapper.hpp）
 *
 * The solver level is Lv2 (least squares on one cycle of distances). The library's own Kalman filter
 * (Lv3) is not used: the craft's estimator already filters, and filtering twice would hide the delay.
 *
 * ソルバは Lv2（1 周ぶんの距離の最小二乗）。ライブラリが持つカルマンフィルタ（Lv3）は使わない: 機体の推定器が
 * すでにフィルタをかけるので、二重にかけると遅れが見えなくなる。
 *
 * @design docs/plans/uwb-positioning.md — stage 2: driver and recording task     [OK]
 */

#include "uwb_tag_wrapper.hpp"

#include <new>

#include "esp_log.h"
#include "esp_timer.h"

#include "uwb_qm33120.hpp"
#include "uwb_qm33120_phy_kconfig.hpp"
#include "uwb_ranging_anchor_table.hpp"
#include "uwb_ranging_pipeline.hpp"
#include "uwb_ranging_scheduler.hpp"

namespace stampfly {

static_assert(kUwbMaxAnchors == uwb::kMaxAnchors, "CONFIG_UWB_LOC_MAX_ANCHORS must match kUwbMaxAnchors");

namespace {

constexpr const char* TAG = "UwbTag";

/// Radio network id and address of the tag, as the anchor firmware expects them
/// アンカーのファームが想定する、無線のネットワーク番号とタグのアドレス
constexpr uint16_t kPanId      = 0xDECA;
constexpr uint16_t kTagAddress = 0x0001;

/// Retries of one anchor within a cycle and the wait before each [ms]. Values measured on the bench in the
/// localizer repository (firmware/tag Kconfig: 99.5% of the cycles succeed with 2 retries after 2 ms).
/// 1 周の中での、アンカー 1 台への再試行の回数と、その前の待ち [ms]。測位ライブラリのリポジトリの卓上の実測値
/// （firmware/tag の Kconfig: 2 ms 待って 2 回まで再試行すると、周の 99.5% が成功）。
constexpr uint8_t  kRetryMax     = 2;
constexpr uint32_t kRetryDelayMs = 2;

uwb::Config toRadioConfig(const UwbTagWrapper::Config& config)
{
    uwb::Config radio;
    radio.spi_host     = config.spi_host;
    radio.pin_sck      = config.pin_sck;
    radio.pin_mosi     = config.pin_mosi;
    radio.pin_miso     = config.pin_miso;
    radio.pin_cs       = config.pin_cs;
    radio.pin_rst      = config.pin_reset;
    radio.pin_irq      = config.pin_irq;
    radio.pin_wakeup   = config.pin_wakeup;
    radio.spi_slow_hz  = config.slow_clock_hz;
    radio.spi_fast_hz  = config.fast_clock_hz;
    radio.init_spi_bus = false;   // sf_board owns the bus (R1) / バスは sf_board が所有する（R1）
    return radio;
}

/// Mean time of the successful rangings: the time the position belongs to (the craft moves during a cycle).
/// 成功した測距の時刻の平均: 位置が表す時刻（1 周の間にも機体は動く）。
uint32_t meanMeasurementTime(const uwb::RangingSample* samples, size_t count, int64_t cycle_start_us)
{
    int64_t offset_sum = 0;
    int64_t successes  = 0;
    for (size_t i = 0; i < count; ++i) {
        if (samples[i].ok) {
            offset_sum += samples[i].t_us - cycle_start_us;
            ++successes;
        }
    }
    const int64_t mean_offset = (successes > 0) ? offset_sum / successes : 0;
    return static_cast<uint32_t>(cycle_start_us + mean_offset);
}

}  // namespace

/// The vendored objects. Allocated by init(), so a build with UWB on a craft without the module keeps its RAM.
/// 取り込んだ側のオブジェクト。init() で確保するので、モジュールの無い機体では RAM を使わない。
struct UwbTagWrapper::Impl {
    uwb::Qm33120             radio;
    uwb::AnchorTable         anchors;
    uwb::RangingScheduler    scheduler{radio, anchors};
    uwb::PositioningPipeline solver{anchors};
    bool                     ready = false;
};

UwbTagWrapper::~UwbTagWrapper()
{
    delete impl_;
}

esp_err_t UwbTagWrapper::init(const Config& config)
{
    if (impl_ != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    impl_ = new (std::nothrow) Impl;
    if (impl_ == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    uwb::Qm33120& radio = impl_->radio;
    if (!radio.begin(toRadioConfig(config), uwb::phyConfigFromKconfig())) {
        const bool no_answer = (radio.lastError() == uwb::Error::ProbeFailed);
        ESP_LOGW(TAG, "radio start failed: %s", radio.lastErrorName());
        delete impl_;
        impl_ = nullptr;
        return no_answer ? ESP_ERR_NOT_FOUND : ESP_FAIL;
    }

    // The coarse tuning code written into this module at the factory; without it about half of the first tries fail.
    // このモジュールに工場で書かれた粗調整の値。使わないと最初の試行の約半分が失敗する。
    if (!radio.forcePllCoarseFromOtp()) {
        ESP_LOGW(TAG, "no factory tuning code in the module: automatic tuning is used");
    }

    uwb::SchedulerConfig ranging;
    ranging.method       = uwb::RangingMethod::DS;
    ranging.panId        = kPanId;
    ranging.tagShortAddr = kTagAddress;
    ranging.retryMax     = kRetryMax;
    ranging.retryDelayMs = kRetryDelayMs;
    uwb::applyTimingProfile(ranging.dsDefaults, radio.config().timing_profile);
    impl_->scheduler.setConfig(ranging);

    ESP_LOGI(TAG, "radio ready (device id 0x%08lx, waits by %s)",
             static_cast<unsigned long>(radio.deviceId()), radio.irqActive() ? "interrupt" : "polling");
    return ESP_OK;
}

esp_err_t UwbTagWrapper::setAnchors(const UwbAnchor* anchors, size_t count, float fixed_height_m)
{
    if (impl_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (anchors == nullptr || count == 0 || count > kUwbMaxAnchors) {
        return ESP_ERR_INVALID_ARG;
    }

    uwb::AnchorEntry entries[kUwbMaxAnchors];
    for (size_t i = 0; i < count; ++i) {
        entries[i].short_addr      = anchors[i].address;
        entries[i].antenna_delay_m = anchors[i].antenna_delay_m;
        entries[i].enabled         = true;
        for (int axis = 0; axis < 3; ++axis) {
            entries[i].pos[axis] = anchors[i].position_room[axis];
        }
    }
    impl_->anchors.setZFixedM(fixed_height_m);
    if (!impl_->anchors.set(entries, count)) {
        return ESP_ERR_INVALID_ARG;
    }
    // Three anchors, or anchors all in one plane, do not determine z: the solver then keeps the height fixed.
    // 3 台のとき、または全アンカーが同じ平面にあるときは z が決まらない。そのときソルバは高さを固定する。
    impl_->anchors.evaluateMode();
    impl_->ready = true;
    return ESP_OK;
}

bool UwbTagWrapper::measure(UwbCycle& cycle)
{
    if (impl_ == nullptr || !impl_->ready) {
        return false;
    }

    cycle = UwbCycle{};
    uwb::RangingSample samples[kUwbMaxAnchors];
    const int64_t cycle_start_us = esp_timer_get_time();
    const size_t count = impl_->scheduler.runCycle(samples, kUwbMaxAnchors);
    cycle.cycle_ms     = impl_->scheduler.lastCycleMs();
    cycle.timestamp_us = meanMeasurementTime(samples, count, cycle_start_us);
    for (size_t i = 0; i < count; ++i) {
        cycle.distance_m[samples[i].anchor_index] = samples[i].ok ? samples[i].distance_m : 0.0f;
    }
    if (solveMode() == UwbSolveMode::DistancesOnly) {
        return true;
    }

    const int64_t solve_start_us = esp_timer_get_time();
    const uwb::PositionResult position = impl_->solver.solve(samples, count);
    cycle.solve_us = static_cast<uint32_t>(esp_timer_get_time() - solve_start_us);

    cycle.valid         = position.ok;
    cycle.ambiguous     = position.ambiguous;
    cycle.sigma_m       = position.sigma;
    cycle.residual_m    = position.residualRms;
    cycle.anchors_used  = static_cast<uint8_t>(position.nUsed);
    cycle.excluded_mask = static_cast<uint8_t>(position.excluded);
    for (int axis = 0; axis < 3; ++axis) {
        cycle.position_room[axis] = position.p[axis];
    }
    return true;
}

UwbAnchorCount UwbTagWrapper::anchorCount(size_t index) const
{
    if (impl_ == nullptr || index >= kUwbMaxAnchors) {
        return UwbAnchorCount{};
    }
    const uwb::AnchorStats& stats = impl_->scheduler.stats(index);
    return UwbAnchorCount{stats.attempts, stats.successes};
}

UwbSolveMode UwbTagWrapper::solveMode() const
{
    if (impl_ == nullptr) {
        return UwbSolveMode::DistancesOnly;
    }
    switch (impl_->anchors.modeDecision().mode) {
        case uwb::PositioningMode::Mode2D: return UwbSolveMode::FixedHeight;
        case uwb::PositioningMode::Mode3D: return UwbSolveMode::ThreeDimensional;
        default:                           return UwbSolveMode::DistancesOnly;
    }
}

uint32_t UwbTagWrapper::deviceId() const
{
    return (impl_ != nullptr) ? impl_->radio.deviceId() : 0;
}

}  // namespace stampfly
