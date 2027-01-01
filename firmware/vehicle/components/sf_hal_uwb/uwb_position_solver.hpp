/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_position_solver.hpp
 * @brief Position from the distances of one ranging cycle (private to sf_hal_uwb; shared with the host simulation)
 *        測距 1 周ぶんの距離から位置を計算する（sf_hal_uwb の内部用。ホストのシミュレーションも同じものを使う）
 *
 * Separate from the radio, so that the SILS runs the same solver as the craft on simulated distances.
 * 無線から分けてあるので、SILS は模擬した距離に対して機体と同じソルバを動かせる。
 *
 * Two positions come out of one cycle:
 *   - horizontal_room: x, y with the height given by the caller. For the estimator. The height is known much better
 *     from the ToF than from the radio, and giving it has two effects: the mirror image above or below the anchors
 *     cannot be chosen, and four distances are enough to find one that is wrong (with x, y
 *     and z unknown, one distance to spare shows that something is wrong, but not which distance).
 *   - position_room: x, y, z when the anchors determine z. For the log: it tells how good the anchor positions are.
 * 1 周から 2 つの位置を出す:
 *   - horizontal_room: 呼び出し側が与えた高さでの x, y。推定器のため。高さは無線より ToF のほうがずっと正確にわかり、
 *     与えることで 2 つの効果がある: アンカーの上下の鏡像が選ばれなくなる。また、距離が 4 つあれば誤った 1 つを
 *     見つけられる（x, y, z を解くと余りは 1 つで、誤りがあることはわかっても、どの距離かは決められない）。
 *   - position_room: アンカーから z が決まるときの x, y, z。記録のため: アンカーの位置の良し悪しがわかる。
 *
 * @design docs/plans/uwb-positioning.md §2 — the two positions of a cycle        [OK]
 */

#pragma once

#include <cstddef>

#include "uwb_tag_wrapper.hpp"

#include "uwb_ranging_anchor_table.hpp"
#include "uwb_ranging_pipeline.hpp"

namespace stampfly {

static_assert(kUwbMaxAnchors == uwb::kMaxAnchors, "CONFIG_UWB_LOC_MAX_ANCHORS must match kUwbMaxAnchors");

class UwbPositionSolver {
public:
    /// Register the anchors and decide what they can determine. / アンカーを登録し、何が決まるかを判定する。
    /// @return false for no anchors or too many / アンカーが 0 台か多すぎれば false
    bool setAnchors(const UwbAnchor* anchors, size_t count);

    /// Fill the distances and the positions of `cycle` from the samples of one cycle.
    /// 1 周の測距の結果から、`cycle` の距離と位置を埋める。
    /// @param tag_height_m room height (z) of the tag now / 今のタグの部屋での高さ（z）
    void solve(const uwb::RangingSample* samples, size_t count, float tag_height_m, UwbCycle& cycle);

    UwbSolveMode mode() const;

    /// The anchor table the ranging scheduler reads. / 測距のスケジューラが読むアンカーの表。
    uwb::AnchorTable& anchors() { return anchors_; }

private:
    uwb::AnchorTable         anchors_;
    uwb::PositioningPipeline pipeline_{anchors_};
};

}  // namespace stampfly
