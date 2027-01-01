/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_source.hpp
 * @brief Simulated UWB positioning: a task that publishes sensor_uwb from the plant truth (scenario `uwb`).
 *        模擬の UWB 測位: Plant の真値から sensor_uwb を発行するタスク（シナリオ `uwb`）。
 *
 * It replaces the vehicle's UwbTask with finished positions; `uwb_range` (uwb_tag_sim.hpp) runs the real UwbTask on
 * simulated distances instead. Use one of the two in a scenario. The task is created by the first `uwb on`, so
 * a run whose scenario has no `uwb` event has no extra task and is unchanged.
 * 機体の UwbTask の代わりに、計算済みの位置を発行する。`uwb_range`（uwb_tag_sim.hpp）では、実物の UwbTask が模擬した距離に
 * 対して動く。1 つのシナリオではどちらか一方を使う。タスクは最初の `uwb on` で作るので、`uwb` 事象のないシナリオの
 * 実行にはタスクが増えず、結果は変わらない。
 *
 * @design docs/plans/uwb-positioning.md §5 — simulated UWB in SILS [OK]
 */

#pragma once

#include <string>

namespace sils {

/// Whether `key` is one of on, off, noise, delay, heading, outlier_rate, outlier_size, shift. `key` が既知のキーか。
bool uwb_key_known(const std::string& key);

/// Switch the fixes on/off or set one property of the model (`value` is ignored for on and off).
/// 測位値の出力の入/切、またはモデルの値を 1 つ設定する（on と off では `value` を無視する）。
void uwb_set(const std::string& key, float value);

}  // namespace sils
