/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_uwb_solver.cpp
 * @brief The vendored UWB solver as UwbTagWrapper uses it: distances of a known position in, the position out
 *        UwbTagWrapper が使うのと同じ使い方での、取り込んだ UWB のソルバ: 既知の位置の距離を入れ、位置を得る
 *
 * Covers what the task relies on: the height mode chosen from the anchors, the position in 3D and at a fixed
 * height, an anchor that does not answer, one wrong distance, and too few anchors.
 *
 * タスクが当てにしている点を確かめる: アンカーから選ばれる高さの扱い、3D と高さ固定での位置、応答しないアンカー、
 * 誤った距離が 1 つあるとき、アンカーが足りないとき。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uwb_position_solver.hpp"
#include "uwb_ranging_anchor_table.hpp"
#include "uwb_ranging_pipeline.hpp"

namespace {

struct Point {
    float x, y, z;
};

// A 4 m x 3 m room; five anchors at different heights, so z is determined.
// 4 m × 3 m の部屋。高さの違うアンカー 5 台なので、z が決まる。
const std::vector<Point> kVolumeAnchors = {{0, 0, 2.0f}, {4, 0, 0.3f}, {4, 3, 2.0f}, {0, 3, 0.3f}, {2, 0, 1.5f}};
// Four anchors on tripods of the same height: z is not determined. / 同じ高さの三脚に立てた 4 台: z は決まらない。
const std::vector<Point> kFlatAnchors = {{0, 0, 1.5f}, {4, 0, 1.5f}, {4, 3, 1.5f}, {0, 3, 1.5f}};
const Point kCraft = {1.2f, 2.1f, 0.8f};
constexpr float kToleranceM = 0.01f;

void setAnchors(uwb::AnchorTable& table, const std::vector<Point>& anchors, float antenna_delay_m = 0.0f)
{
    std::vector<uwb::AnchorEntry> entries(anchors.size());
    for (size_t i = 0; i < anchors.size(); ++i) {
        entries[i].short_addr = static_cast<uint16_t>(i + 2);
        entries[i].pos[0] = anchors[i].x;
        entries[i].pos[1] = anchors[i].y;
        entries[i].pos[2] = anchors[i].z;
        entries[i].antenna_delay_m = antenna_delay_m;
        entries[i].enabled = true;
    }
    ASSERT_TRUE(table.set(entries.data(), entries.size()));
    table.evaluateMode();
}

std::vector<uwb::RangingSample> distancesFrom(const Point& craft, const std::vector<Point>& anchors, float extra_m = 0.0f)
{
    std::vector<uwb::RangingSample> samples(anchors.size());
    for (size_t i = 0; i < anchors.size(); ++i) {
        samples[i].anchor_index = i;
        samples[i].ok = true;
        samples[i].distance_m = std::hypot(craft.x - anchors[i].x, craft.y - anchors[i].y, craft.z - anchors[i].z) + extra_m;
    }
    return samples;
}

}  // namespace

TEST(UwbSolver, position_in_3d)
{
    uwb::AnchorTable table;
    setAnchors(table, kVolumeAnchors);
    ASSERT_EQ(table.modeDecision().mode, uwb::PositioningMode::Mode3D);
    uwb::PositioningPipeline solver(table);
    const auto samples = distancesFrom(kCraft, kVolumeAnchors);
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    ASSERT_TRUE(result.ok);
    EXPECT_NEAR(result.p[0], kCraft.x, kToleranceM);
    EXPECT_NEAR(result.p[1], kCraft.y, kToleranceM);
    EXPECT_NEAR(result.p[2], kCraft.z, kToleranceM);
    EXPECT_EQ(result.nUsed, 5);
}

TEST(UwbSolver, antenna_delay_is_subtracted)
{
    constexpr float kDelayM = 0.25f;
    uwb::AnchorTable table;
    setAnchors(table, kVolumeAnchors, kDelayM);
    uwb::PositioningPipeline solver(table);
    const auto samples = distancesFrom(kCraft, kVolumeAnchors, kDelayM);
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    ASSERT_TRUE(result.ok);
    EXPECT_NEAR(result.p[0], kCraft.x, kToleranceM);
    EXPECT_NEAR(result.p[1], kCraft.y, kToleranceM);
}

// Anchors in one plane: the solver keeps z at the given height; with that height right, x and y come out right.
// 同じ平面のアンカー: ソルバは z を与えた高さに保つ。その高さが合っていれば x と y も合う。
TEST(UwbSolver, flat_anchors_use_the_fixed_height)
{
    uwb::AnchorTable table;
    table.setZFixedM(kCraft.z);
    setAnchors(table, kFlatAnchors);
    ASSERT_EQ(table.modeDecision().mode, uwb::PositioningMode::Mode2D);
    uwb::PositioningPipeline solver(table);
    const auto samples = distancesFrom(kCraft, kFlatAnchors);
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    ASSERT_TRUE(result.ok);
    EXPECT_NEAR(result.p[0], kCraft.x, kToleranceM);
    EXPECT_NEAR(result.p[1], kCraft.y, kToleranceM);
    EXPECT_FLOAT_EQ(result.p[2], kCraft.z);
}

TEST(UwbSolver, an_anchor_without_answer_is_left_out)
{
    uwb::AnchorTable table;
    setAnchors(table, kVolumeAnchors);
    uwb::PositioningPipeline solver(table);
    auto samples = distancesFrom(kCraft, kVolumeAnchors);
    samples[4].ok = false;
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    ASSERT_TRUE(result.ok);
    EXPECT_EQ(result.nUsed, 4);
    EXPECT_NEAR(result.p[0], kCraft.x, kToleranceM);
    EXPECT_NEAR(result.p[1], kCraft.y, kToleranceM);
}

TEST(UwbSolver, too_few_distances_give_no_position)
{
    uwb::AnchorTable table;
    setAnchors(table, kVolumeAnchors);
    uwb::PositioningPipeline solver(table);
    auto samples = distancesFrom(kCraft, kVolumeAnchors);
    samples[3].ok = false;
    samples[4].ok = false;
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    EXPECT_FALSE(result.ok);
}

TEST(UwbSolver, two_anchors_only_measure_distances)
{
    uwb::AnchorTable table;
    setAnchors(table, {kVolumeAnchors[0], kVolumeAnchors[1]});
    EXPECT_EQ(table.modeDecision().mode, uwb::PositioningMode::RangingOnly);
}

// One distance 1 m too long (a reflection): with 5 anchors it is found, left out, and named by the anchor's index.
// 1 つの距離が 1 m 長い（反射）: 5 台あれば見つけて外し、アンカーの添字で示す。
TEST(UwbSolver, one_wrong_distance_is_excluded)
{
    constexpr size_t kWrongAnchor = 1;
    uwb::AnchorTable table;
    setAnchors(table, kVolumeAnchors);
    uwb::PositioningPipeline solver(table);
    auto samples = distancesFrom(kCraft, kVolumeAnchors);
    samples[kWrongAnchor].distance_m += 1.0f;
    const uwb::PositionResult result = solver.solve(samples.data(), samples.size());
    ASSERT_TRUE(result.ok);
    EXPECT_EQ(result.excluded, 1ul << kWrongAnchor);
    EXPECT_NEAR(result.p[0], kCraft.x, 0.05f);
    EXPECT_NEAR(result.p[1], kCraft.y, 0.05f);
}

// --- UwbPositionSolver: the two positions of a cycle / 1 周から出す 2 つの位置 ---------------------------------

namespace {

// Four anchors at two heights, as planned for the room. / 2 通りの高さの 4 台。部屋での計画と同じ。
const std::vector<Point> kFourAnchors = {{0, 0, 0.3f}, {4, 0, 1.8f}, {4, 3, 0.3f}, {0, 3, 1.8f}};

stampfly::UwbCycle solveCycle(const std::vector<Point>& anchors, const std::vector<uwb::RangingSample>& samples,
                              float tag_height_m, float antenna_delay_m = 0.0f)
{
    std::vector<stampfly::UwbAnchor> configured;
    for (size_t i = 0; i < anchors.size(); ++i) {
        configured.push_back({static_cast<uint16_t>(i + 2), {anchors[i].x, anchors[i].y, anchors[i].z}, antenna_delay_m});
    }
    stampfly::UwbPositionSolver solver;
    stampfly::UwbCycle cycle{};
    EXPECT_TRUE(solver.setAnchors(configured.data(), configured.size()));
    solver.solve(samples.data(), samples.size(), tag_height_m, cycle);
    return cycle;
}

void expectHorizontalNearCraft(const stampfly::UwbCycle& cycle, float tolerance_m)
{
    ASSERT_TRUE(cycle.horizontal_valid);
    EXPECT_NEAR(cycle.horizontal_room[0], kCraft.x, tolerance_m);
    EXPECT_NEAR(cycle.horizontal_room[1], kCraft.y, tolerance_m);
}

}  // namespace

TEST(UwbPositionSolver, both_positions_from_four_anchors)
{
    const auto cycle = solveCycle(kFourAnchors, distancesFrom(kCraft, kFourAnchors), kCraft.z);
    expectHorizontalNearCraft(cycle, kToleranceM);
    EXPECT_EQ(cycle.horizontal_anchors, 4);
    ASSERT_TRUE(cycle.valid);
    EXPECT_NEAR(cycle.position_room[2], kCraft.z, kToleranceM);
}

TEST(UwbPositionSolver, one_wrong_distance_of_four_is_left_out)
{
    for (size_t wrong = 0; wrong < kFourAnchors.size(); ++wrong) {
        auto samples = distancesFrom(kCraft, kFourAnchors);
        samples[wrong].distance_m += 1.0f;   // a reflection / 反射
        const auto cycle = solveCycle(kFourAnchors, samples, kCraft.z);
        expectHorizontalNearCraft(cycle, kToleranceM);
        EXPECT_EQ(cycle.horizontal_anchors, 3) << wrong;
    }
}

TEST(UwbPositionSolver, one_silent_anchor_of_four)
{
    auto samples = distancesFrom(kCraft, kFourAnchors);
    samples[1].ok = false;
    const auto cycle = solveCycle(kFourAnchors, samples, kCraft.z);
    expectHorizontalNearCraft(cycle, kToleranceM);
    EXPECT_EQ(cycle.distance_m[1], 0.0f);
}

TEST(UwbPositionSolver, anchors_of_one_height_give_the_horizontal_position)
{
    const auto cycle = solveCycle(kFlatAnchors, distancesFrom(kCraft, kFlatAnchors), kCraft.z);
    expectHorizontalNearCraft(cycle, kToleranceM);
    ASSERT_TRUE(cycle.valid);
    EXPECT_FLOAT_EQ(cycle.position_room[2], kCraft.z);   // the height that was given / 与えた高さ
}

TEST(UwbPositionSolver, small_error_of_the_height_hardly_matters)
{
    const auto cycle = solveCycle(kFourAnchors, distancesFrom(kCraft, kFourAnchors), kCraft.z + 0.05f);
    expectHorizontalNearCraft(cycle, 0.05f);
}

TEST(UwbPositionSolver, antenna_delay_is_removed)
{
    const auto cycle = solveCycle(kFourAnchors, distancesFrom(kCraft, kFourAnchors, 0.4f), kCraft.z, 0.4f);
    expectHorizontalNearCraft(cycle, kToleranceM);
}

TEST(UwbPositionSolver, two_anchors_give_distances_only)
{
    const std::vector<Point> two(kFourAnchors.begin(), kFourAnchors.begin() + 2);
    const auto cycle = solveCycle(two, distancesFrom(kCraft, two), kCraft.z);
    EXPECT_FALSE(cycle.horizontal_valid);
    EXPECT_FALSE(cycle.valid);
    EXPECT_GT(cycle.distance_m[0], 0.0f);
}
