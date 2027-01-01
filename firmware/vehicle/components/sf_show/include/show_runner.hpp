/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_runner.hpp
 * @brief The sequence of one performance: take off, wait, follow the track, land
 *        1 回の演技の進行: 離陸、待機、軌道の追従、着陸
 *
 * Pure logic: ShowTask gives it the facts of each cycle and carries out what it asks for. Show time 0 is the moment the
 * takeoff is requested. The runner never changes the flight state; it requests takeoff and landing like any other source
 * (INV-3), and it stops as soon as somebody else ends the flight or the guidance.
 * 純粋なロジック: ShowTask が周期ごとの事実を渡し、求められたことを実行する。演技時刻 0 は離陸を要求した瞬間。
 * 飛行状態は変えず、ほかの入力源と同じく離陸と着陸を要求するだけ（INV-3）。誰かが飛行か誘導を終わらせたら、すぐにやめる。
 *
 * Room frame → NED: the craft stands on its mark with the nose along room +X. Keyframe 0 (x, y) is therefore the point
 * the controller holds after the takeoff, and room +X is the heading at the start.
 * 部屋座標 → NED: 機体は離陸の印の上に、機首を部屋の +X に向けて置く。したがって最初のキーフレームの x, y は、制御器が
 * 離陸の後に保持する点、部屋の +X は開始時の機首の向きである。
 *
 * @design detailed_design.md §9 — show flight sequence                                  [OK]
 * @design architecture.md INV-2, INV-3 — others can end the show at any time; requests only   [OK]
 */

#pragma once

#include <cstdint>

#include "data_types.hpp"
#include "flight_state.hpp"
#include "show_file.hpp"

namespace sf::show {

/// Facts of one cycle. / 1 周期の事実。
struct RunnerInput {
    int64_t     now_us;
    FlightState flight_state;
    float       position_ned[2];        // estimated position, north and east [m] / 推定位置
    float       yaw;                    // estimated heading [rad] / 推定の機首の向き
    float       hold_ned[2];            // ControllerStatus::position_hold_ned
    bool        hold_valid;             // ControllerStatus::position_hold_valid
    uint32_t    trajectory_session;     // ControllerStatus::trajectory_session
};

/// What the task must do in this cycle. / この周期にタスクが行うこと。
struct RunnerOutput {
    bool           request_takeoff = false;
    bool           request_land    = false;
    bool           has_target      = false;
    GuidanceTarget target{};
};

class ShowRunner {
public:
    /// The takeoff must leave the floor state within this time after the request. CANDIDATE value.
    /// 離陸の要求から、この時間のうちに ARM されること。候補値。
    static constexpr int64_t kArmTimeoutUs = 2000000;
    /// The controller must take up the trajectory within this time. 25 cycles of ShowTask. CANDIDATE value.
    /// 制御器がこの時間のうちに軌道を受け取ること。ShowTask の 25 周期。候補値。
    static constexpr int64_t kEngageTimeoutUs = 500000;

    /// Begin a performance of `file`, which must be open and must stay readable until the end.
    /// `file` の演技を始める。ファイルは開いていて、終わりまで読めること。
    RunnerOutput start(const ShowFile& file, const RunnerInput& input);

    RunnerOutput update(const RunnerInput& input);

    /// The file could not be opened, so nothing was started. / ファイルを開けず、何も始めなかった。
    void refuse() { finish(ShowResult::BadFile); }

    /// Stop steering; the caller decides what the craft does next. / 誘導をやめる。機体が次に何をするかは呼び出し側が決める。
    void cancel() { if (isRunning()) finish(ShowResult::Interrupted); }

    bool isRunning() const { return state_ != ShowState::Idle; }

    /// Fill the published status (not sequence and timestamp). / 発行する状態を埋める（sequence と timestamp 以外）。
    void fillStatus(ShowStatus& status) const;

private:
    RunnerOutput waitForFlight(const RunnerInput& input);
    RunnerOutput follow(const RunnerInput& input);
    GuidanceTarget makeTarget(const TrackPoint& point, const RunnerInput& input) const;
    void toNed(const float room[3], float ned[3]) const;
    void recordError(const GuidanceTarget& target, const RunnerInput& input);
    void finish(ShowResult result);

    ShowFile   file_{};
    ShowState  state_   = ShowState::Idle;
    ShowResult result_  = ShowResult::None;
    uint32_t   session_ = 0;
    int64_t    start_us_ = 0;
    int64_t    follow_start_us_ = 0;
    uint32_t   show_time_ms_ = 0;
    bool       armed_seen_ = false;
    bool       engaged_ = false;
    float      heading_ = 0.0f;         // NED heading of room +X [rad] / 部屋の +X の NED での向き
    float      origin_ned_[2] = {};     // NED position of the room origin [m] / 部屋の原点の NED での位置
    float      error_m_ = 0.0f;
    float      error_max_m_ = 0.0f;
    float      error_square_sum_ = 0.0f;
    uint32_t   error_count_ = 0;
};

}  // namespace sf::show
