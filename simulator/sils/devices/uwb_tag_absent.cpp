/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_tag_absent.cpp
 * @brief Stand-in for the UWB driver (sf_hal_uwb/uwb_tag_wrapper.cpp): a craft without the module
 *        UWB ドライバ（sf_hal_uwb/uwb_tag_wrapper.cpp）の代わり: モジュールの無い機体
 *
 * The radio is not simulated. init() reports "not found", so UwbTask takes the path of a craft without the
 * module (one warning, the task ends). The scenario command `uwb` publishes simulated fixes on sensor_uwb
 * (uwb_source.cpp); that path is separate from UwbTask.
 *
 * 無線チップは模擬しない。init() が「見つからない」と答えるので、UwbTask はモジュールの無い機体の経路を通る
 * （警告 1 行を出してタスクを終える）。シナリオの `uwb` は模擬の測位値を sensor_uwb に発行する（uwb_source.cpp）が、
 * それは UwbTask とは別の経路である。
 */

#include "uwb_tag_wrapper.hpp"

namespace stampfly {

UwbTagWrapper::~UwbTagWrapper() = default;

esp_err_t UwbTagWrapper::init(const Config&) { return ESP_ERR_NOT_FOUND; }
esp_err_t UwbTagWrapper::setAnchors(const UwbAnchor*, size_t, float) { return ESP_ERR_INVALID_STATE; }
bool UwbTagWrapper::measure(UwbCycle&) { return false; }
UwbAnchorCount UwbTagWrapper::anchorCount(size_t) const { return UwbAnchorCount{}; }
UwbSolveMode UwbTagWrapper::solveMode() const { return UwbSolveMode::DistancesOnly; }
uint32_t UwbTagWrapper::deviceId() const { return 0; }

}  // namespace stampfly
