/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_tag_sim.hpp
 * @brief Simulated UWB module on the craft (scenario `uwb_range`): distances to the anchors from the plant truth
 *        機体に載せた UWB モジュールの模擬（シナリオ `uwb_range`）: Plant の真値から、アンカーまでの距離を作る
 *
 * Unlike the scenario `uwb`, which publishes finished positions on sensor_uwb, the craft's own UwbTask and position
 * solver run here on simulated distances, so the whole path of the firmware is exercised. The anchors stand where the
 * parameters uwb.anchor<n>.x/y/z say. A craft whose scenario has no `uwb_range` event has no module.
 * 計算済みの位置を sensor_uwb に発行するシナリオ `uwb` と違い、機体自身の UwbTask と位置のソルバが、模擬した距離に対して
 * 動く。だからファームの経路全体を試せる。アンカーは、パラメータ uwb.anchor<n>.x/y/z の場所に立っているとする。
 * シナリオに `uwb_range` の事象が無ければ、機体にモジュールは無い。
 *
 * @design docs/plans/uwb-positioning.md §5 — simulated UWB in SILS [OK]
 */

#pragma once

#include <string>

namespace sils {

/// The scenario contains a `uwb_range` event: the craft has the module. Call while the scenario is loaded.
/// シナリオに `uwb_range` の事象がある: 機体にモジュールがある。シナリオの読み込み中に呼ぶ。
void uwb_range_fit_module();

bool uwb_range_key_known(const std::string& key);

/// Apply `on`, `off` (the anchors stop answering) or `<key> <value>`; the keys are listed in scenario.hpp.
/// `on`・`off`（アンカーが応答しなくなる）・`<キー> <値>` を適用する。キーは scenario.hpp を参照。
void uwb_range_set(const std::string& key, float value);

}  // namespace sils
