/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_show_flight.cpp
 * @brief Host tests: the show file, its storage, the sequence of one performance and the trajectory target
 *        演技ファイル・保存・1 回の演技の進行・軌道の目標の host 試験
 *
 * shows/circle.sfshow and the expected values below come from the test vectors of the show file format (version 0.1).
 * shows/circle.sfshow と下の期待値は、演技ファイル形式（版 0.1）の試験データから取った。
 *
 * @design detailed_design.md §9 — show flight   [OK]
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <vector>

#include "flight_limits.hpp"
#include "show_file.hpp"
#include "show_runner.hpp"
#include "show_storage.hpp"
#include "trajectory_guidance.hpp"

using namespace sf;
using namespace sf::show;
using stampfly::show::Keyframe;
using stampfly::show::ShowFileHeader;

namespace {

constexpr CraftLimits kLimits{limits::kAltitudeCeilingM, limits::kAutoTakeoffTargetAltitudeM};
constexpr float kTolerance = 1.0e-5f;
constexpr int64_t kCycleUs = 20000;   // ShowTask, 50 Hz

std::vector<uint8_t> readCircle()
{
    std::vector<uint8_t> bytes;
    FILE* file = std::fopen(SF_TEST_SHOW_DIR "/circle.sfshow", "rb");
    if (file == nullptr) return bytes;
    uint8_t buffer[1024];
    bytes.assign(buffer, buffer + std::fread(buffer, 1, sizeof(buffer), file));
    std::fclose(file);
    return bytes;
}

ShowFileHeader& headerOf(std::vector<uint8_t>& bytes) { return *reinterpret_cast<ShowFileHeader*>(bytes.data()); }
Keyframe& keyframeOf(std::vector<uint8_t>& bytes, int index)
{
    return reinterpret_cast<Keyframe*>(bytes.data() + sizeof(ShowFileHeader))[index];
}

/// Change the circle, make its checksum right again and open it. / 円の中身を変え、CRC を合わせ直して開く。
FileError openChanged(const std::function<void(std::vector<uint8_t>&)>& change)
{
    std::vector<uint8_t> bytes = readCircle();
    change(bytes);
    headerOf(bytes).file_crc32 = 0;
    headerOf(bytes).file_crc32 = crc32(0, bytes.data(), bytes.size());
    ShowFile file;
    const FileError error = file.open(bytes.data(), bytes.size(), kLimits);
    EXPECT_EQ(file.isOpen(), error == FileError::None);
    return error;
}

struct ExpectedPoint {
    uint32_t time_ms;
    float position[3], velocity[3], acceleration[3];
};

}  // namespace

// --- File / ファイル ---

TEST(ShowFile, MatchesTheVectorsOfTheFormat)
{
    const std::vector<uint8_t> bytes = readCircle();
    ShowFile file;
    ASSERT_EQ(file.open(bytes.data(), bytes.size(), kLimits), FileError::None);
    EXPECT_EQ(file.header().show_id, 0x12345678u);
    EXPECT_EQ(file.trackStartMs(), 5000u);
    EXPECT_EQ(file.trackEndMs(), 13000u);
    const ExpectedPoint expected[] = {
        {0, {0.3f, 0, 0.5f}, {0, 0, 0}, {0, 0, 0}},
        {5250, {0.3f, 0.000098f, 0.5f}, {0, 0.001266f, 0}, {0, 0.01175f, 0}},
        {6123, {0.299652f, 0.018149f, 0.5f}, {-0.00381f, 0.057232f, 0}, {-0.018612f, 0.123124f, 0}},
        {8999, {-0.3f, 0.000515f, 0.5f}, {-0.000886f, -0.514999f, 0}, {0.885986f, -0.001447f, 0}},
        {9000, {-0.3f, 0, 0.5f}, {0, -0.515f, 0}, {0.886f, 0, 0}},
        {11250, {0.288066f, -0.084336f, 0.5f}, {0.047266f, 0.159562f, 0}, {-0.14425f, -0.1685f, 0}},
        {20000, {0.3f, 0, 0.5f}, {0, 0, 0}, {0, 0, 0}},
    };
    for (const ExpectedPoint& point : expected) {
        SCOPED_TRACE(point.time_ms);
        const TrackPoint actual = file.pointAt(point.time_ms);
        for (int axis = 0; axis < 3; ++axis) {
            EXPECT_NEAR(actual.position[axis], point.position[axis], kTolerance);
            EXPECT_NEAR(actual.velocity[axis], point.velocity[axis], kTolerance);
            EXPECT_NEAR(actual.acceleration[axis], point.acceleration[axis], kTolerance);
        }
    }
}

TEST(ShowFile, RefusesDamagedBytes)
{
    const std::vector<uint8_t> good = readCircle();
    ShowFile file;
    EXPECT_EQ(file.open(nullptr, 0, kLimits), FileError::NoFile);
    EXPECT_EQ(file.open(good.data(), sizeof(ShowFileHeader) - 1, kLimits), FileError::NoFile);
    EXPECT_EQ(file.open(good.data(), good.size() - 1, kLimits), FileError::Length);
    const std::vector<uint8_t> erased(good.size(), 0xff);
    EXPECT_EQ(file.open(erased.data(), erased.size(), kLimits), FileError::NoFile);
    for (size_t index = sizeof(ShowFileHeader); index < good.size(); index += 37) {
        std::vector<uint8_t> damaged = good;
        damaged[index] ^= 0x10;
        EXPECT_EQ(file.open(damaged.data(), damaged.size(), kLimits), FileError::Checksum) << index;
    }
    EXPECT_FALSE(file.isOpen());
}

TEST(ShowFile, RefusesBrokenRules)
{
    using Bytes = std::vector<uint8_t>;
    EXPECT_EQ(openChanged([](Bytes&) {}), FileError::None);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).version_minor += 1; }), FileError::Version);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).keyframe_count -= 1; }), FileError::Length);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).show_id = 0; }), FileError::Number);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).role_id = headerOf(b).role_count; }), FileError::Number);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).keyframe_interval_ms = 0; }), FileError::Number);
    EXPECT_EQ(openChanged([](Bytes& b) { headerOf(b).heading_cdeg = 9000; }), FileError::Heading);
    EXPECT_EQ(openChanged([](Bytes& b) { keyframeOf(b, 0).velocity_mmps[1] = 1; }), FileError::NotAtRest);
    EXPECT_EQ(openChanged([](Bytes& b) { keyframeOf(b, 0).position_mm[2] = 600; }), FileError::StartHeight);
    EXPECT_EQ(openChanged([](Bytes& b) { b[b.size() - 1] = 2; }), FileError::Light);   // fade of the last event / 最後の出来事の fade
    EXPECT_EQ(openChanged([](Bytes& b) { std::memset(&b[b.size() - 8], 0, 4); }), FileError::Light);   // its time / その時刻
}

TEST(ShowFile, RefusesAHeightAboveTheCeilingAlsoBetweenKeyframes)
{
    EXPECT_EQ(openChanged([](std::vector<uint8_t>& b) { keyframeOf(b, 4).position_mm[2] = 1200; }), FileError::None);
    EXPECT_EQ(openChanged([](std::vector<uint8_t>& b) { keyframeOf(b, 4).position_mm[2] = 1300; }), FileError::TooHigh);
    EXPECT_EQ(openChanged([](std::vector<uint8_t>& b) {
        keyframeOf(b, 4).position_mm[2] = 1200;
        keyframeOf(b, 4).velocity_mmps[2] = 800;   // still rising at the ceiling / 上限でまだ上昇中
    }), FileError::TooHigh);
}

TEST(ShowStorage, KeepsAFileAndReplacesIt)
{
    const std::vector<uint8_t> bytes = readCircle();
    ShowStorage storage;
    ASSERT_TRUE(storage.init());
    ShowFile file;
    EXPECT_EQ(file.open(storage.data(), storage.capacity(), kLimits), FileError::NoFile);
    for (int round = 0; round < 2; ++round) {
        ASSERT_TRUE(storage.erase(bytes.size()));
        for (size_t offset = 0; offset < bytes.size(); offset += 20) {
            const size_t size = std::min<size_t>(20, bytes.size() - offset);
            ASSERT_TRUE(storage.write(offset, &bytes[offset], size));
            ASSERT_TRUE(storage.write(offset, &bytes[offset], size));   // sent twice / 2 回届いた
        }
        EXPECT_EQ(file.open(storage.data(), storage.capacity(), kLimits), FileError::None);
    }
    EXPECT_FALSE(storage.erase(0));
    EXPECT_FALSE(storage.erase(storage.capacity() + 1));
    EXPECT_FALSE(storage.write(storage.capacity() - 1, bytes.data(), 2));
}

// --- Sequence / 進行 ---

struct Performance {
    std::vector<uint8_t> bytes = readCircle();
    ShowFile file;
    ShowRunner runner;
    RunnerInput input{};
    RunnerOutput output{};

    explicit Performance(float yaw = 0.0f)
    {
        EXPECT_EQ(file.open(bytes.data(), bytes.size(), kLimits), FileError::None);
        input.now_us = 7000000000;   // later than 2^32 us / 2^32 us より後
        input.flight_state = FlightState::IDLE_GROUND;
        input.yaw = yaw;
        output = runner.start(file, input);
    }
    void stepTo(uint32_t show_time_ms)
    {
        while (input.now_us < 7000000000 + show_time_ms * int64_t{1000}) {
            input.now_us += kCycleUs;
            output = runner.update(input);
            if (output.has_target) input.trajectory_session = output.target.session;   // the controller follows / 制御器が追う
            if (!runner.isRunning()) return;
        }
    }
    void fly(float north = 0.0f, float east = 0.0f)
    {
        input.flight_state = FlightState::ARMED_GROUND;
        stepTo(1000);
        input.flight_state = FlightState::FLYING;
        input.hold_valid = true;
        input.hold_ned[0] = north;
        input.hold_ned[1] = east;
    }
    ShowStatus status() const { ShowStatus s{}; runner.fillStatus(s); return s; }
    ShowResult result() const { return static_cast<ShowResult>(status().result); }
};

TEST(ShowRunner, TakesOffFollowsAndLands)
{
    Performance show;
    EXPECT_TRUE(show.output.request_takeoff);
    show.fly(2.0f, 3.0f);
    show.stepTo(5000);
    ASSERT_TRUE(show.output.has_target);
    EXPECT_NEAR(show.output.target.position[0], 2.0f, kTolerance);   // keyframe 0 is the hold point / 最初の点 = 保持点
    EXPECT_NEAR(show.output.target.position[1], 3.0f, kTolerance);
    EXPECT_NEAR(show.output.target.position[2], -0.5f, kTolerance);
    show.stepTo(9000);   // the far side of the circle: 0.6 m back, moving to room -y = east / 円の反対側: 0.6 m 後ろ、部屋の −y = 東へ
    EXPECT_NEAR(show.output.target.position[0], 1.4f, kTolerance);
    EXPECT_NEAR(show.output.target.position[1], 3.0f, kTolerance);
    EXPECT_NEAR(show.output.target.velocity_ned[1], 0.515f, kTolerance);
    EXPECT_NEAR(show.output.target.acceleration_ned[0], 0.886f, kTolerance);
    show.stepTo(20000);
    EXPECT_TRUE(show.output.request_land);
    EXPECT_EQ(show.result(), ShowResult::Completed);
    EXPECT_EQ(show.status().show_time_ms, 13000u);
}

TEST(ShowRunner, TurnsTheTrackWithTheHeadingAtTheStart)
{
    Performance show(static_cast<float>(M_PI_2));   // nose east: room +X = east, room +Y = north / 機首が東
    show.fly();
    show.stepTo(9000);
    EXPECT_NEAR(show.output.target.position[0], 0.0f, kTolerance);
    EXPECT_NEAR(show.output.target.position[1], -0.6f, kTolerance);
    EXPECT_NEAR(show.output.target.velocity_ned[0], -0.515f, kTolerance);
    EXPECT_NEAR(show.output.target.yaw, M_PI_2, kTolerance);
}

TEST(ShowRunner, MeasuresTheErrorOnTheTrackOnly)
{
    Performance show;
    show.fly();
    show.input.position_ned[0] = 5.0f;   // before the track: not counted / 軌道の前: 数えない
    show.stepTo(4980);
    EXPECT_EQ(show.status().error_max_m, 0.0f);
    show.input.position_ned[0] = 0.0f;
    show.stepTo(13000);
    EXPECT_NEAR(show.status().error_max_m, 0.6f, 1.0e-3f);   // it never moved: the diameter / 動かなかった: 直径
}

TEST(ShowRunner, StopsWhenOthersTakeOver)
{
    Performance stick;
    stick.fly();
    stick.stepTo(6000);
    stick.input.trajectory_session = 0;   // the controller let go (stick) / 制御器が誘導を終えた（スティック）
    stick.input.now_us += kCycleUs;
    stick.output = stick.runner.update(stick.input);
    EXPECT_FALSE(stick.output.has_target);
    EXPECT_FALSE(stick.output.request_land);   // the pilot has the craft / 機体は操縦者のもの
    EXPECT_EQ(stick.result(), ShowResult::Interrupted);

    Performance landing;
    landing.fly();
    landing.stepTo(6000);
    landing.input.flight_state = FlightState::LANDING;
    landing.stepTo(6100);
    EXPECT_FALSE(landing.output.has_target);
    EXPECT_EQ(landing.result(), ShowResult::FlightEnded);
}

TEST(ShowRunner, GivesUpWhenTheTakeoffFails)
{
    Performance refused;   // never armed / ARM されない
    refused.stepTo(4000);
    EXPECT_EQ(refused.result(), ShowResult::TakeoffFailed);
    EXPECT_FALSE(refused.output.request_land);

    Performance late;   // still climbing when the track begins / 軌道が始まってもまだ上昇中
    late.input.flight_state = FlightState::TAKEOFF;
    late.stepTo(6000);
    EXPECT_EQ(late.result(), ShowResult::TakeoffFailed);
    EXPECT_TRUE(late.output.request_land);
}

TEST(ShowRunner, LandsWhenNobodyFollows)
{
    Performance show;
    show.fly();
    for (int cycle = 0; cycle < 30 && show.runner.isRunning(); ++cycle) {
        show.input.now_us += kCycleUs;
        show.output = show.runner.update(show.input);   // trajectory_session stays 0 / 0 のまま
    }
    EXPECT_EQ(show.result(), ShowResult::NotFollowed);
    EXPECT_TRUE(show.output.request_land);
}

// --- Trajectory target / 軌道の目標 ---

GuidanceTarget sampleOf(uint32_t session, uint32_t timestamp)
{
    GuidanceTarget target{};
    target.mode = 3;
    target.session = session;
    target.timestamp = timestamp;
    target.position[0] = 1.0f;
    target.velocity_ned[0] = 0.5f;
    target.acceleration_ned[0] = 2.0f;
    return target;
}

TEST(TrajectoryGuidance, ExtrapolatesBetweenSamples)
{
    TrajectoryGuidance guidance;
    const uint32_t stamp = 0xFFFFFFFFu - 5000u;   // the clock wraps within the sample period / 標本の間に時計が一周する
    ASSERT_TRUE(guidance.accept(sampleOf(1, stamp)));
    const TrajectoryPoint later = guidance.at(stamp + 10000u);
    EXPECT_NEAR(later.position[0], 1.0f + 0.005f + 0.0001f, kTolerance);
    EXPECT_NEAR(later.velocity[0], 0.52f, kTolerance);
    EXPECT_NEAR(guidance.at(stamp - 300u).position[0], 1.0f, kTolerance);   // stamped after this cycle / この周期より後の時刻印
}

TEST(TrajectoryGuidance, NeverTakesUpAnEndedSession)
{
    TrajectoryGuidance guidance;
    EXPECT_FALSE(guidance.accept(sampleOf(0, 1)));
    ASSERT_TRUE(guidance.accept(sampleOf(1, 1)));
    EXPECT_TRUE(guidance.accept(sampleOf(1, 2)));
    guidance.end();
    EXPECT_EQ(guidance.session(), 0u);
    EXPECT_FALSE(guidance.accept(sampleOf(1, 3)));
    EXPECT_TRUE(guidance.accept(sampleOf(2, 4)));
    GuidanceTarget bad = sampleOf(2, 5);
    bad.velocity_ned[1] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(guidance.accept(bad));
}
