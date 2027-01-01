/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file trajectory_guidance.hpp
 * @brief Trajectory guidance (GuidanceTarget mode 3): the moving target between two samples, and who may refresh it
 *        軌道の誘導（GuidanceTarget mode 3）: 2 つの標本の間の動く目標と、更新を受け付ける相手
 *
 * A trajectory source publishes position + velocity + acceleration at a lower rate than the control loop. This class
 * extrapolates the last sample to the time of each control cycle, so that the target moves smoothly. The controller adds
 * the velocity and the acceleration to the outputs of its position and velocity loops (feedforward): without them the
 * craft can only move after it has fallen behind.
 * 軌道の発行元は、位置・速度・加速度を制御ループより低い頻度で発行する。このクラスは最後の標本を各制御周期の時刻まで
 * 外挿し、目標を滑らかに動かす。制御器は速度と加速度を、位置ループと速度ループの出力に足す（フィードフォワード）。
 * これが無いと、機体は遅れが生じてからしか動けない。
 *
 * One session = one run of a trajectory. A session that has ended (pilot stick, landing, another target, stale samples)
 * is never taken up again, so a source that has not noticed yet cannot pull the craft back (INV-2).
 * 1 つのセッション = 軌道の 1 回の実行。終わったセッション（スティック・着陸・別の目標・標本の途絶）は二度と受け付けない。
 * 終わったことにまだ気づいていない発行元が、機体を引き戻すことはない（INV-2）。
 *
 * @design architecture.md INV-1 — one pipeline: only the setpoints and the feedforward of the POS_HOLD cascade change   [OK]
 * @design architecture.md INV-2 — an ended session cannot re-engage                                                     [OK]
 * @design detailed_design.md §9 — trajectory guidance (mode 3)                                                          [OK]
 */

#pragma once

#include <cmath>
#include <cstdint>

#include "data_types.hpp"

namespace sf {

/// Target of one control cycle, NED. / 1 制御周期の目標（NED）。
struct TrajectoryPoint {
    float position[3];       // [m]
    float velocity[3];       // [m/s]
    float acceleration[3];   // [m/s^2]
};

class TrajectoryGuidance {
public:
    /// Samples older than this end the session: the source has stopped. 10 periods of the 50 Hz source. CANDIDATE value.
    /// これより古い標本はセッションを終わらせる: 発行元が止まった。50 Hz の発行元の 10 周期分。候補値。
    static constexpr uint32_t kStaleUs = 200000;

    bool     isActive() const { return active_; }
    uint32_t session() const { return active_ ? session_ : 0u; }

    /// Take a sample. Returns false when it must be ignored: no session number, a session that has ended, or a value
    /// that is not finite.
    /// 標本を受け取る。無視すべきとき（番号なし、終わったセッション、有限でない値）は false を返す。
    bool accept(const GuidanceTarget& target)
    {
        const bool is_ended_session = !active_ && target.session == session_;
        if (target.session == 0 || is_ended_session || !isFinite(target)) {
            return false;
        }
        active_  = true;
        session_ = target.session;
        sample_  = target;
        return true;
    }

    void end() { active_ = false; }

    /// The target at `now_us`. The age is limited to kStaleUs and is never negative (the source runs on the other core
    /// and may stamp a sample slightly after the estimate of this cycle).
    /// 時刻 `now_us` の目標。経過時間は kStaleUs で制限し、負にしない（発行元は別のコアで動き、この周期の推定値より少し後の
    /// 時刻印を付けることがある）。
    TrajectoryPoint at(uint32_t now_us) const
    {
        constexpr float kSecondsPerMicrosecond = 1.0e-6f;
        int32_t age_us = static_cast<int32_t>(now_us - sample_.timestamp);
        if (age_us < 0) age_us = 0;
        if (age_us > static_cast<int32_t>(kStaleUs)) age_us = static_cast<int32_t>(kStaleUs);
        const float age = static_cast<float>(age_us) * kSecondsPerMicrosecond;

        TrajectoryPoint point{};
        for (int axis = 0; axis < 3; ++axis) {
            const float velocity     = sample_.velocity_ned[axis];
            const float acceleration = sample_.acceleration_ned[axis];
            point.position[axis]     = sample_.position[axis] + age * (velocity + 0.5f * age * acceleration);
            point.velocity[axis]     = velocity + age * acceleration;
            point.acceleration[axis] = acceleration;
        }
        return point;
    }

private:
    static bool isFinite(const GuidanceTarget& target)
    {
        float sum = target.yaw;   // a sum is finite only if every term is / 和が有限なのは全ての項が有限なときだけ
        for (int axis = 0; axis < 3; ++axis) {
            sum += target.position[axis] + target.velocity_ned[axis] + target.acceleration_ned[axis];
        }
        return std::isfinite(sum);
    }

    bool           active_  = false;
    uint32_t       session_ = 0;   // the last session taken up / 最後に受け付けたセッション
    GuidanceTarget sample_{};
};

}  // namespace sf
