/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_model.hpp
 * @brief What a UWB positioning system would report for a true position: room frame, noise, outliers.
 *        真の位置に対して UWB 測位が出す値のモデル: 部屋座標・ノイズ・外れ値。
 *
 * Pure and seeded (its own random sequence, so the other noise streams of the SILS keep theirs). It models the SOLVED
 * position, not the ranges to the anchors: errors that depend on the anchor geometry are not in it.
 * 純粋な計算で、シード付き（専用の乱数列なので、SILS の他のノイズの列は変わらない）。模擬するのは「計算済みの位置」で、
 * アンカーとの距離ではない: アンカー配置に依存する誤差は含まない。
 *
 * @design docs/plans/uwb-positioning.md §5 — simulated UWB in SILS [OK]
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <random>

namespace sils {

struct UwbModelConfig {
    float noise_m       = 0.05f;   ///< white noise of each axis, 1 sigma [m] / 各軸の白色ノイズ（1σ）[m]
    float delay_s       = 0.04f;   ///< measurement to publication [s] / 測定から発行まで [s]
    float heading_deg   = 0.0f;    ///< room +X axis to the nose at boot, + = clockwise from above [deg] / 部屋の +X 軸から起動時の機首まで。上から見て時計回りが正
    float outlier_rate  = 0.0f;    ///< share of the fixes that are outliers [0-1] / 外れ値の割合
    float outlier_size_m = 2.0f;   ///< distance of an outlier from the true position [m] / 外れ値の、真の位置からの距離
    float shift_m       = 0.0f;    ///< constant error along room X [m] / 部屋の X 方向の一定の誤差
};

class UwbModel {
public:
    static constexpr uint32_t kSeed = 20261228;
    /// Room position of the Plant's origin: not zero, so that the origin alignment is exercised.
    /// Plant の原点の部屋座標: 原点合わせが試されるように、0 にしない。
    static constexpr float kStartX = 2.0f;
    static constexpr float kStartY = 1.5f;

    UwbModelConfig config;

    /// Yaw NED [rad] of the nose at boot: together with heading_deg it says where room +X points.
    /// 起動時の機首のヨー NED [rad]。heading_deg とあわせて、部屋の +X がどちらを向くかを決める。
    float boot_yaw_rad = 0.0f;

    /// Room x, y of the true position NED [m]. 真の位置 NED [m] の部屋座標 x, y。
    void toRoom(float north_m, float east_m, float& room_x, float& room_y) const
    {
        // Turn NED into the axes along room X and room -Y, then into the z-up room frame.
        // NED を、部屋の X と −Y に沿った軸に回してから、z が上の部屋座標にする。
        const float room_x_yaw = boot_yaw_rad - config.heading_deg * static_cast<float>(M_PI) / 180.0f;
        const float along_x    = std::cos(room_x_yaw) * north_m + std::sin(room_x_yaw) * east_m;
        const float right_of_x = -std::sin(room_x_yaw) * north_m + std::cos(room_x_yaw) * east_m;
        room_x = kStartX + along_x;
        room_y = kStartY - right_of_x;
    }

    /// Fix for the true position NED [m]. 真の位置 NED [m] に対する測位値。
    void measure(float north_m, float east_m, float& room_x, float& room_y)
    {
        toRoom(north_m, east_m, room_x, room_y);
        room_x += config.shift_m + config.noise_m * normal_(rng_);
        room_y += config.noise_m * normal_(rng_);
        if (uniform_(rng_) < config.outlier_rate) {
            const float direction = 2.0f * static_cast<float>(M_PI) * uniform_(rng_);
            room_x += config.outlier_size_m * std::cos(direction);
            room_y += config.outlier_size_m * std::sin(direction);
        }
    }

private:
    std::mt19937 rng_{kSeed};
    std::normal_distribution<float> normal_{0.0f, 1.0f};
    std::uniform_real_distribution<float> uniform_{0.0f, 1.0f};
};

}  // namespace sils
