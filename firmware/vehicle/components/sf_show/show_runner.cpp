/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_runner.cpp
 * @brief The sequence of one performance / 1 回の演技の進行
 *
 * @design detailed_design.md §9 — show flight sequence   [OK]
 */

#include "show_runner.hpp"

#include <algorithm>
#include <cmath>

namespace sf::show {

namespace {
constexpr int64_t kMicrosecondsPerMillisecond = 1000;

bool isOnFloorDisarmed(FlightState state)
{
    return state == FlightState::INIT || state == FlightState::IDLE_GROUND || state == FlightState::IDLE_HELD;
}
}  // namespace

RunnerOutput ShowRunner::start(const ShowFile& file, const RunnerInput& input)
{
    file_             = file;
    state_            = ShowState::Takeoff;
    result_           = ShowResult::None;
    start_us_         = input.now_us;
    show_time_ms_     = 0;
    armed_seen_       = false;
    engaged_          = false;
    heading_          = input.yaw;
    error_m_          = 0.0f;
    error_max_m_      = 0.0f;
    error_square_sum_ = 0.0f;
    error_count_      = 0;
    ++session_;

    RunnerOutput output{};
    output.request_takeoff = true;
    return output;
}

RunnerOutput ShowRunner::update(const RunnerInput& input)
{
    if (!isRunning()) return RunnerOutput{};
    show_time_ms_ = static_cast<uint32_t>((input.now_us - start_us_) / kMicrosecondsPerMillisecond);
    return state_ == ShowState::Takeoff ? waitForFlight(input) : follow(input);
}

RunnerOutput ShowRunner::waitForFlight(const RunnerInput& input)
{
    RunnerOutput output{};
    if (input.flight_state == FlightState::FLYING && input.hold_valid) {
        const TrackPoint first = file_.pointAt(0);
        float offset[3];
        toNed(first.position, offset);
        origin_ned_[0]   = input.hold_ned[0] - offset[0];
        origin_ned_[1]   = input.hold_ned[1] - offset[1];
        follow_start_us_ = input.now_us;
        state_           = ShowState::Performing;
        return follow(input);
    }
    const bool on_floor = isOnFloorDisarmed(input.flight_state);
    armed_seen_ = armed_seen_ || !on_floor;
    const bool never_armed = !armed_seen_ && input.now_us - start_us_ > kArmTimeoutUs;
    const bool came_back   = armed_seen_ && (on_floor || input.flight_state == FlightState::LANDING);
    const bool too_late    = show_time_ms_ >= file_.trackStartMs();   // the others are moving already / ほかの機体はもう動いている
    if (never_armed || came_back || too_late) {
        output.request_land = too_late && !on_floor;
        finish(ShowResult::TakeoffFailed);
    }
    return output;
}

RunnerOutput ShowRunner::follow(const RunnerInput& input)
{
    RunnerOutput output{};
    if (input.flight_state != FlightState::FLYING) {
        finish(ShowResult::FlightEnded);
        return output;
    }
    const bool is_followed = input.trajectory_session == session_;
    if (engaged_ && !is_followed) {   // pilot stick, `stop`: the craft belongs to them now / スティックや `stop`: 機体はもうその人のもの
        finish(ShowResult::Interrupted);
        return output;
    }
    engaged_ = engaged_ || is_followed;
    if (!engaged_ && input.now_us - follow_start_us_ > kEngageTimeoutUs) {
        output.request_land = true;   // nobody is steering / 誰も操縦していない
        finish(ShowResult::NotFollowed);
        return output;
    }
    if (show_time_ms_ >= file_.trackEndMs()) {
        output.request_land = true;
        finish(ShowResult::Completed);
        return output;
    }
    output.has_target = true;
    output.target     = makeTarget(file_.pointAt(show_time_ms_), input);
    if (engaged_ && show_time_ms_ >= file_.trackStartMs()) recordError(output.target, input);
    return output;
}

/// Rotate a room vector (x forward, y left, z up at the start) into NED. / 部屋のベクトル（開始時の前・左・上）を NED に回す。
void ShowRunner::toNed(const float room[3], float ned[3]) const
{
    const float cosine = std::cos(heading_);
    const float sine   = std::sin(heading_);
    ned[0] = cosine * room[0] + sine * room[1];
    ned[1] = sine * room[0] - cosine * room[1];
    ned[2] = -room[2];
}

GuidanceTarget ShowRunner::makeTarget(const TrackPoint& point, const RunnerInput& input) const
{
    constexpr uint8_t kTrajectoryMode = 3;
    GuidanceTarget target{};
    toNed(point.position, target.position);
    toNed(point.velocity, target.velocity_ned);
    toNed(point.acceleration, target.acceleration_ned);
    target.position[0] += origin_ned_[0];
    target.position[1] += origin_ned_[1];
    target.yaw       = heading_;
    target.mode      = kTrajectoryMode;
    target.session   = session_;
    target.timestamp = static_cast<uint32_t>(input.now_us);
    return target;
}

void ShowRunner::recordError(const GuidanceTarget& target, const RunnerInput& input)
{
    error_m_ = std::hypot(input.position_ned[0] - target.position[0], input.position_ned[1] - target.position[1]);
    error_max_m_ = std::max(error_max_m_, error_m_);
    error_square_sum_ += error_m_ * error_m_;
    ++error_count_;
}

void ShowRunner::finish(ShowResult result)
{
    state_  = ShowState::Idle;
    result_ = result;
}

void ShowRunner::fillStatus(ShowStatus& status) const
{
    status.state        = static_cast<uint8_t>(state_);
    status.result       = static_cast<uint8_t>(result_);
    status.show_time_ms = show_time_ms_;
    status.error_m      = error_m_;
    status.error_max_m  = error_max_m_;
    status.error_rms_m  = error_count_ > 0 ? std::sqrt(error_square_sum_ / static_cast<float>(error_count_)) : 0.0f;
}

}  // namespace sf::show
