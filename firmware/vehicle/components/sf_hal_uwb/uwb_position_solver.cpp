/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_position_solver.cpp
 * @brief Position from the distances of one ranging cycle (uwb_position_solver.hpp)
 *        測距 1 周ぶんの距離から位置を計算する（uwb_position_solver.hpp）
 *
 * The solver level is Lv2 (least squares on one cycle of distances). The library's own Kalman filter
 * (Lv3) is not used: the craft's estimator already filters, and filtering twice would hide the delay.
 *
 * ソルバは Lv2（1 周ぶんの距離の最小二乗）。ライブラリが持つカルマンフィルタ（Lv3）は使わない: 機体の推定器が
 * すでにフィルタをかけるので、二重にかけると遅れが見えなくなる。
 *
 * @design docs/plans/uwb-positioning.md §2 — the two positions of a cycle        [OK]
 */

#include "uwb_position_solver.hpp"

namespace stampfly {

namespace {

/// Copy the library's result into the recorded position. / ライブラリの結果を、記録する位置に写す。
void copyRecorded(const uwb::PositionResult& result, UwbCycle& cycle)
{
    cycle.valid         = result.ok;
    cycle.ambiguous     = result.ambiguous;
    cycle.sigma_m       = result.sigma;
    cycle.residual_m    = result.residualRms;
    cycle.anchors_used  = static_cast<uint8_t>(result.nUsed);
    cycle.excluded_mask = static_cast<uint8_t>(result.excluded);
    for (int axis = 0; axis < 3; ++axis) {
        cycle.position_room[axis] = result.p[axis];
    }
}

}  // namespace

bool UwbPositionSolver::setAnchors(const UwbAnchor* anchors, size_t count)
{
    if (anchors == nullptr || count == 0 || count > kUwbMaxAnchors) {
        return false;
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
    if (!anchors_.set(entries, count)) {
        return false;
    }
    // Three anchors, or anchors all in one plane, do not determine z.
    // 3 台のとき、または全アンカーが同じ平面にあるときは、z が決まらない。
    anchors_.evaluateMode();
    return true;
}

void UwbPositionSolver::solve(const uwb::RangingSample* samples, size_t count, float tag_height_m, UwbCycle& cycle)
{
    for (size_t i = 0; i < count; ++i) {
        cycle.distance_m[samples[i].anchor_index] = samples[i].ok ? samples[i].distance_m : 0.0f;
    }
    if (mode() == UwbSolveMode::DistancesOnly) {
        return;
    }

    anchors_.setDimension2D(tag_height_m);
    const uwb::PositionResult horizontal = pipeline_.solve(samples, count);
    cycle.horizontal_room[0]  = horizontal.p[0];
    cycle.horizontal_room[1]  = horizontal.p[1];
    cycle.horizontal_sigma_m  = horizontal.sigma;
    cycle.horizontal_anchors  = static_cast<uint8_t>(horizontal.nUsed);
    cycle.horizontal_valid    = horizontal.ok;
    if (mode() == UwbSolveMode::FixedHeight) {
        copyRecorded(horizontal, cycle);
        return;
    }
    anchors_.setDimension3D();
    copyRecorded(pipeline_.solve(samples, count), cycle);
}

UwbSolveMode UwbPositionSolver::mode() const
{
    switch (anchors_.modeDecision().mode) {
        case uwb::PositioningMode::Mode2D: return UwbSolveMode::FixedHeight;
        case uwb::PositioningMode::Mode3D: return UwbSolveMode::ThreeDimensional;
        default:                           return UwbSolveMode::DistancesOnly;
    }
}

}  // namespace stampfly
