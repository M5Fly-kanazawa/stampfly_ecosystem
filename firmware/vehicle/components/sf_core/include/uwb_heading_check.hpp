/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_heading_check.hpp
 * @brief Finds out in flight that the nose was not put along room +X
 *        機首が部屋の +X に向けて置かれていなかったことを、飛行中に検出する
 *
 * Pure logic (no ESP-IDF / FreeRTOS), host unit-testable (tests/test_uwb_heading_check.cpp). ImuTask owns one instance.
 *
 * With the nose off by an angle, a correction by UWB pushes the craft in a direction that is off by the same angle. Up to
 * about 50 deg the hold stays stable; near 90 deg it diverges. No sensor shows the angle while the craft rests, but as
 * soon as the craft moves, the same movement is measured twice: by the optical flow (the integral of the estimated velocity,
 * which UWB never touches) and by UWB. The angle between the two is the error of the heading.
 * 機首がある角度だけずれていると、UWB による補正は、同じ角度だけずれた向きに機体を動かす。約 50 度までは保持は安定で、
 * 90 度付近では発散する。機体が静止している間、その角度を示すセンサはない。機体が動けば、同じ移動が 2 通りに測れる:
 * オプティカルフロー（推定速度の積分。UWB は速度に触れない）と UWB である。2 つの移動の間の角度が、方位の誤差になる。
 *
 * The movement is compared over the last kBlocks blocks (about 4 s). A block is the median of kBlockFixes fixes, so that
 * a single outlier has no effect. The angle counts only when the craft really moved, and when both movements have a
 * similar size: a velocity error of the flow alone gives a movement that UWB does not measure.
 * 最近の kBlocks ブロック（約 4 s）の移動を比べる。1 ブロックは測位値 kBlockFixes 個の中央値なので、1 個の外れ値は
 * 影響しない。角度を採用するのは、機体が実際に動き、かつ 2 つの移動の大きさが近いときだけである: フローの速度の誤差は、
 * それだけでもフローの積分では移動になるが、UWB の測位値には現れない。
 *
 * @design docs/plans/uwb-positioning.md §3 — heading check in flight            [OK]
 * @design architecture.md INV-3 — detection only; ImuTask stops using the fixes [OK]
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace sf {

class UwbHeadingCheck {
public:
    static constexpr int   kBlockFixes = 3;
    static constexpr int   kBlocks     = 40;
    /// RMS distance from the mean position within the window that counts as a movement [m]. CANDIDATE, SILS only.
    /// 移動と見なす、窓の中の平均位置からの距離の二乗平均平方根 [m]。候補値、SILS だけで確認。
    static constexpr float kMinSpreadM = 0.15f;
    /// Size of the movement measured by UWB over that measured by the flow. / UWB で測った移動の、フローで測った移動に対する比。
    static constexpr float kMinRatio = 0.5f;
    static constexpr float kMaxRatio = 2.0f;
    /// Largest heading error that is accepted [rad] (45 deg). / 許す方位の誤差の上限 [rad]（45 度）。
    static constexpr float kMaxOffsetRad = 0.7854f;
    /// Blocks in a row that must exceed it: about 0.5 s. / 続けて超えるべきブロックの数: 約 0.5 s。
    static constexpr int   kConfirmBlocks = 5;

    void reset()
    {
        fixes_      = 0;
        next_       = 0;
        count_      = 0;
        exceeded_   = 0;
        offset_rad_ = 0.0f;
    }

    /// Add one fix, in the estimator's frame, with the place the integrated velocity gives for the same time.
    /// 測位値を 1 つ、推定器の座標系で加える。同じ時刻の、速度の積分による位置とともに。
    /// @return true when the heading is wrong / 方位が誤っていれば true
    bool add(float fix_north, float fix_east, float flow_north, float flow_east)
    {
        pending_[fixes_] = {fix_north, fix_east, flow_north, flow_east};
        if (++fixes_ < kBlockFixes) return isWrong();
        fixes_ = 0;

        blocks_[next_] = medianOfPending();
        next_  = (next_ + 1) % kBlocks;
        count_ = std::min(count_ + 1, kBlocks);
        const bool exceeds = measureOffset() && std::fabs(offset_rad_) > kMaxOffsetRad;
        exceeded_ = exceeds ? exceeded_ + 1 : 0;
        return isWrong();
    }

    bool  isWrong() const { return exceeded_ >= kConfirmBlocks; }
    /// Last measured heading of the nose from room +X [rad], clockwise from above. 0 until the craft has moved.
    /// 最後に測った、部屋の +X から機首までの角度 [rad]。上から見て時計回りが正。機体が動くまでは 0。
    float offset() const { return offset_rad_; }

private:
    using Sample = std::array<float, 4>;   // fix north, fix east, flow north, flow east / 測位値の北・東、フローの北・東

    Sample medianOfPending() const
    {
        Sample median{};
        for (size_t axis = 0; axis < median.size(); ++axis) {
            std::array<float, kBlockFixes> values{};
            for (int i = 0; i < kBlockFixes; ++i) values[i] = pending_[i][axis];
            std::sort(values.begin(), values.end());
            median[axis] = values[kBlockFixes / 2];
        }
        return median;
    }

    /// Least-squares rotation that turns the flow's movement into that of UWB. False when the offset cannot be decided.
    /// フローで測った移動を UWB で測った移動に重ねる回転（最小二乗）。決められないときは false。
    bool measureOffset()
    {
        Sample mean{};
        for (int i = 0; i < count_; ++i) {
            for (size_t axis = 0; axis < mean.size(); ++axis) mean[axis] += blocks_[i][axis] / static_cast<float>(count_);
        }
        float along = 0.0f, across = 0.0f, flow_square = 0.0f;
        for (int i = 0; i < count_; ++i) {
            const float fix_north  = blocks_[i][0] - mean[0], fix_east  = blocks_[i][1] - mean[1];
            const float flow_north = blocks_[i][2] - mean[2], flow_east = blocks_[i][3] - mean[3];
            along       += flow_north * fix_north + flow_east * fix_east;
            across      += flow_north * fix_east - flow_east * fix_north;
            flow_square += flow_north * flow_north + flow_east * flow_east;
        }
        if (flow_square < kMinSpreadM * kMinSpreadM * static_cast<float>(count_)) return false;
        const float ratio = std::hypot(along, across) / flow_square;
        if (ratio < kMinRatio || ratio > kMaxRatio) return false;
        offset_rad_ = std::atan2(across, along);
        return true;
    }

    std::array<Sample, kBlockFixes> pending_{};
    std::array<Sample, kBlocks>     blocks_{};
    int   fixes_      = 0;
    int   next_       = 0;
    int   count_      = 0;
    int   exceeded_   = 0;
    float offset_rad_ = 0.0f;
};

}  // namespace sf
