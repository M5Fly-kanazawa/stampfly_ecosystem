/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_room_alignment.hpp
 * @brief Turns UWB fixes (room frame) into positions in the estimator's frame
 *        UWB の測位値（部屋座標）を、推定器の座標系の位置へ変換する
 *
 * Pure logic (no ESP-IDF / FreeRTOS), host unit-testable (tests/test_uwb_position.cpp). ImuTask owns one instance.
 *
 * The two frames differ in three ways:
 *   1. Axes. The room frame is right-handed with z UP; the estimator uses NED (z DOWN).
 *   2. Heading. The estimator's yaw is 0 in the direction the nose had at its last full reset (boot, and every
 *      return to IDLE_GROUND), and no sensor corrects it. The operating rule is: put the craft down with its
 *      nose along the room's +X axis. Then  north = +x_room,  east = -y_room.
 *   3. Origin. The estimator puts (0, 0) where the craft leaves the floor. While the estimate is held at zero on the
 *      floor, the last kOriginSamples fixes are kept, and their median becomes the room position of that origin.
 *      The median, not the mean: a few outliers must not move the origin.
 *
 * 2 つの座標系の違いは 3 つ:
 *   1. 軸。部屋座標は z が「上」の右手系、推定器は NED（z が「下」）。
 *   2. 方位。推定器のヨーは、最後の全リセット（起動時と、IDLE_GROUND に戻るたび）に機首が向いていた方向を 0 とし、
 *      それを直すセンサはない。運用の決まりは「機首を部屋の +X 軸に向けて置く」。このとき 北 = +x_room、東 = −y_room。
 *   3. 原点。推定器は、機体が床を離れた場所を (0, 0) とする。床の上で推定が 0 に固定されている間、最後の
 *      kOriginSamples 個の測位値を保ち、その中央値を原点の部屋座標とする。平均でなく中央値にするのは、
 *      少数の外れ値で原点を動かさないため。
 *
 * @design docs/plans/uwb-positioning.md §3 — room frame, heading and origin [OK]
 * @design architecture.md INV-3 — facts only, no flight decision here        [OK]
 */

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

#include "data_types.hpp"

namespace sf {

class UwbRoomAlignment {
public:
    /// Fixes whose median gives the origin: about 1.6 s at 28.6 Hz. An error of the origin stays for the whole flight.
    /// 原点の中央値に使う測位値の数。28.6 Hz で約 1.6 s。原点の誤差は、その飛行の間ずっと残る。
    static constexpr int kOriginSamples = 45;
    /// Kept fixes are dropped after a gap longer than this: the craft may have been carried meanwhile.
    /// これより長く途切れたら、保った測位値を捨てる: その間に機体が運ばれたかもしれない。
    static constexpr uint32_t kMaxGapUs = 1000000;

    /// Tell whether the estimator's position is held at zero on the floor (call every cycle).
    /// 推定器の位置が床の上で 0 に固定されているかを伝える（毎周期呼ぶ）。
    void setHeld(bool held, uint32_t now_us)
    {
        if (held && !held_) {   // back on the floor: learn a new origin / 床に戻った: 原点を学習し直す
            restartOrigin();
            heading_known_ = true;
        }
        // Leaving the floor without recent fixes: what was learned may belong to another place.
        // 最近の測位値がないまま床を離れた: 学習した原点は別の場所のものかもしれない。
        if (!held && held_ && now_us - last_fix_us_ > kMaxGapUs) restartOrigin();
        held_ = held;
    }

    /// The estimator's position jumped to zero: the origin has moved. 推定器の位置が 0 に跳んだ: 原点が動いた。
    void onPositionReset()
    {
        if (!held_) restartOrigin();
    }

    /// The estimator's attitude was reset. In flight the direction of its yaw 0 is then unknown, so no fix is
    /// used until the craft is on the floor again.
    /// 推定器の姿勢がリセットされた。飛行中なら、ヨー 0 の方向がわからなくなるので、床に戻るまで測位値を使わない。
    void onAttitudeReset()
    {
        if (held_) return;
        restartOrigin();
        heading_known_ = false;
    }

    /// The heading turned out to be wrong (UwbHeadingCheck): no fix is used until the craft is on the floor again.
    /// 方位が誤っているとわかった（UwbHeadingCheck）: 床に戻るまで測位値を使わない。
    void onHeadingWrong() { heading_known_ = false; }

    /// Convert one fix. Returns true when `out` holds a position the estimator can use; false while the origin
    /// is being learned, or when the fix is not usable.
    /// 測位値を 1 つ変換する。`out` に推定器が使える位置が入れば true。原点の学習中や、使えない測位値なら false。
    bool convert(const UwbFix& fix, const StateEstimate& estimate, uint32_t now_us, UwbPosition& out)
    {
        if (!fix.valid || !heading_known_) return false;

        const float north = fix.position_room[0];
        const float east  = -fix.position_room[1];
        const float age_s = static_cast<float>(now_us - fix.timestamp) * 1e-6f;
        const uint32_t gap_us = fix.timestamp - last_fix_us_;
        last_fix_us_ = fix.timestamp;

        if (held_ || !origin_set_) {
            if (gap_us > kMaxGapUs) restartOrigin();
            // Origin = fix - where the estimate was when the fix was measured.
            // 原点 = 測位値 − 測定した時刻の推定位置。
            learnOrigin(north - (estimate.position[0] - estimate.velocity[0] * age_s),
                        east  - (estimate.position[1] - estimate.velocity[1] * age_s));
            return false;
        }

        out.north_m = north - origin_north_;
        out.east_m  = east  - origin_east_;
        out.sigma_m = fix.sigma_m;
        out.age_s   = age_s;
        return true;
    }

    bool  originSet() const { return origin_set_; }
    bool  isHeld() const { return held_; }
    bool  headingKnown() const { return heading_known_; }
    /// Room position of the estimator's origin [m]. 推定器の原点の部屋座標 [m]。
    float originRoomX() const { return origin_north_; }
    float originRoomY() const { return -origin_east_; }

private:
    void restartOrigin()
    {
        count_      = 0;
        next_       = 0;
        origin_set_ = false;
    }

    void learnOrigin(float north, float east)
    {
        norths_[next_] = north;
        easts_[next_]  = east;
        next_  = (next_ + 1) % kOriginSamples;
        count_ = std::min(count_ + 1, kOriginSamples);
        if (count_ < kOriginSamples) return;
        origin_north_ = median(norths_);
        origin_east_  = median(easts_);
        origin_set_   = true;
    }

    /// Median of the ring (taken by value: it is reordered). リングの中央値（並べ替えるので値で受け取る）。
    static float median(std::array<float, kOriginSamples> values)
    {
        auto middle = values.begin() + kOriginSamples / 2;
        std::nth_element(values.begin(), middle, values.end());
        return *middle;
    }

    std::array<float, kOriginSamples> norths_{};
    std::array<float, kOriginSamples> easts_{};
    int      next_          = 0;
    int      count_         = 0;
    bool     held_          = true;    // boot state: on the floor / 起動時は床の上
    bool     heading_known_ = true;
    bool     origin_set_    = false;
    float    origin_north_  = 0.0f;
    float    origin_east_   = 0.0f;
    uint32_t last_fix_us_   = 0;
};

}  // namespace sf
