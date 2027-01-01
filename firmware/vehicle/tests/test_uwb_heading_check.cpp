/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_uwb_heading_check.cpp
 * @brief UwbHeadingCheck: the heading error found from one movement measured by the optical flow and by UWB
 *        UwbHeadingCheck: オプティカルフローと UWB で測った同じ移動から、方位の誤差を求める
 *
 * @design docs/plans/uwb-positioning.md §3 [OK]
 */

#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "uwb_heading_check.hpp"

namespace {

constexpr float kDegToRad    = 0.01745329f;
constexpr float kFixPeriodS  = 0.035f;   // one ranging cycle with 4 anchors / アンカー 4 台の測距 1 周期
constexpr float kFixNoiseM   = 0.05f;
constexpr int   kFixesIn10s  = 286;
constexpr int   kFixesIn3min = 5143;

class UwbHeading : public ::testing::Test {
protected:
    // Fly a circle; the flow measures it in the estimator's frame, UWB turned by `heading_deg`.
    // 円を飛ぶ。フローは推定器の座標系で測る。UWB で測ると `heading_deg` だけ回っている。
    void fly(float radius_m, float heading_deg, int fixes)
    {
        const float cosine = std::cos(heading_deg * kDegToRad), sine = std::sin(heading_deg * kDegToRad);
        for (int i = 0; i < fixes; ++i) {
            time_s += kFixPeriodS;
            const float north = radius_m * std::cos(time_s), east = radius_m * std::sin(time_s);
            const bool outlier = outlier_every > 0 && i % outlier_every == 0;
            check.add(cosine * north - sine * east + noise(random) + (outlier ? 3.0f : 0.0f),
                      sine * north + cosine * east + noise(random),
                      north + flow_error_m_s * time_s, east);
            detected |= check.isWrong();
        }
    }

    sf::UwbHeadingCheck check;
    std::mt19937 random{1};
    std::normal_distribution<float> noise{0.0f, kFixNoiseM};
    float time_s         = 0.0f;
    float flow_error_m_s = 0.0f;
    int   outlier_every  = 0;
    bool  detected       = false;
};

TEST_F(UwbHeading, NoseAlongRoomXIsAccepted)
{
    fly(0.5f, 0.0f, kFixesIn10s);
    EXPECT_FALSE(detected);
    EXPECT_NEAR(check.offset(), 0.0f, 5.0f * kDegToRad);
}

TEST_F(UwbHeading, SmallErrorIsMeasuredButAccepted)
{
    fly(0.5f, 30.0f, kFixesIn10s);
    EXPECT_FALSE(detected);
    EXPECT_NEAR(check.offset(), 30.0f * kDegToRad, 5.0f * kDegToRad);
}

TEST_F(UwbHeading, LargeErrorsAreFoundInBothDirections)
{
    for (const float heading_deg : {60.0f, 90.0f, 180.0f, -90.0f, -60.0f}) {
        check.reset();
        detected = false;
        fly(0.5f, heading_deg, kFixesIn10s);
        EXPECT_TRUE(detected) << heading_deg;
        // Compare as directions: 180 and -180 deg are the same. / 向きとして比べる: 180 度と −180 度は同じ。
        EXPECT_GT(std::cos(check.offset() - heading_deg * kDegToRad), std::cos(5.0f * kDegToRad)) << heading_deg;
    }
}

TEST_F(UwbHeading, HoldingStillSaysNothing)
{
    fly(0.0f, 90.0f, kFixesIn3min);
    EXPECT_FALSE(detected);
    EXPECT_EQ(check.offset(), 0.0f);
}

TEST_F(UwbHeading, VelocityErrorOfTheFlowAloneIsNotAHeadingError)
{
    // The flow reports 20 cm/s although the craft stays in place: about 0.24 m RMS within the window.
    // 機体は動いていないのに、フローは 20 cm/s を示す: 窓の中で二乗平均平方根が約 0.24 m の移動になる。
    flow_error_m_s = 0.20f;
    fly(0.05f, 0.0f, kFixesIn3min);
    EXPECT_FALSE(detected);
}

TEST_F(UwbHeading, OutliersDoNotMatter)
{
    outlier_every = 10;
    fly(0.5f, 0.0f, kFixesIn3min);
    EXPECT_FALSE(detected);
}

TEST_F(UwbHeading, ResetForgetsTheResult)
{
    fly(0.5f, 90.0f, kFixesIn10s);
    ASSERT_TRUE(check.isWrong());
    check.reset();
    EXPECT_FALSE(check.isWrong());
    EXPECT_EQ(check.offset(), 0.0f);
}

}  // namespace
