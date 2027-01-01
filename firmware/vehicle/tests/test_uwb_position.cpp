/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_uwb_position.cpp
 * @brief UWB position aiding: room frame -> estimator frame (UwbRoomAlignment) and the position correction of the
 *        ESKF (EskfCore::updateUwbPosition).
 *        UWB 位置補正: 部屋座標 → 推定器の座標系（UwbRoomAlignment）と、ESKF の位置の補正
 *        （EskfCore::updateUwbPosition）。
 *
 * @design docs/plans/uwb-positioning.md §3 §4 [OK]
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "eskf_core.hpp"
#include "uwb_room_alignment.hpp"

namespace {

constexpr uint32_t kCycleUs = 35000;   // one ranging cycle with 4 anchors / アンカー 4 台の測距 1 周期
constexpr float    kCycleS  = 0.035f;

sf::UwbFix roomFix(float x, float y, uint32_t timestamp_us)
{
    sf::UwbFix fix{};
    fix.position_room[0] = x;
    fix.position_room[1] = y;
    fix.sigma_m      = 0.05f;
    fix.anchors_used = 4;
    fix.valid        = true;
    fix.timestamp    = timestamp_us;
    return fix;
}

sf::StateEstimate estimateAt(float north, float east, float velocity_north = 0.0f)
{
    sf::StateEstimate estimate{};
    estimate.position[0] = north;
    estimate.position[1] = east;
    estimate.velocity[0] = velocity_north;
    return estimate;
}

// --- UwbRoomAlignment --------------------------------------------------------

class UwbAlignment : public ::testing::Test {
protected:
    // Give `count` fixes at one room position. / 同じ部屋座標の測位値を count 個与える。
    void feed(float x, float y, int count, const sf::StateEstimate& estimate = {})
    {
        for (int i = 0; i < count; ++i) {
            now_us += kCycleUs;
            converted = alignment.convert(roomFix(x, y, now_us), estimate, now_us, out);
        }
    }
    void takeoff() { alignment.setHeld(false, now_us); }

    sf::UwbRoomAlignment alignment;
    sf::UwbPosition out{};
    uint32_t now_us    = 5000000;
    bool     converted = false;
};

TEST_F(UwbAlignment, RoomXIsNorthAndRoomYIsWest)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    EXPECT_FALSE(converted);   // on the floor only the origin is learned / 床の上では原点を学習するだけ
    takeoff();

    feed(3.0f, 1.0f, 1);   // 1 m along room X, 0.5 m along room -Y / 部屋の X に 1 m、−Y に 0.5 m
    ASSERT_TRUE(converted);
    EXPECT_NEAR(out.north_m, 1.0f, 1e-5f);
    EXPECT_NEAR(out.east_m, 0.5f, 1e-5f);
}

TEST_F(UwbAlignment, OutliersOnTheFloorDoNotMoveTheOrigin)
{
    constexpr int kOutliers = sf::UwbRoomAlignment::kOriginSamples / 4;
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples - kOutliers);
    feed(9.0f, -7.0f, kOutliers);
    takeoff();
    EXPECT_FLOAT_EQ(alignment.originRoomX(), 2.0f);
    EXPECT_FLOAT_EQ(alignment.originRoomY(), 1.5f);
}

TEST_F(UwbAlignment, OriginIsLearnedInFlightWhenTheFixesComeLate)
{
    takeoff();
    // The estimate says 0.4 m north of the takeoff point: the origin is 0.4 m behind the fix.
    // 推定は離陸点の 0.4 m 北: 原点は測位値の 0.4 m 後ろ。
    feed(3.4f, 1.0f, sf::UwbRoomAlignment::kOriginSamples, estimateAt(0.4f, 0.0f));
    EXPECT_FALSE(converted);
    EXPECT_NEAR(alignment.originRoomX(), 3.0f, 1e-5f);
    feed(3.4f, 1.0f, 1, estimateAt(0.4f, 0.0f));
    ASSERT_TRUE(converted);
    EXPECT_NEAR(out.north_m, 0.4f, 1e-5f);
}

TEST_F(UwbAlignment, OriginLearnedInFlightUsesTheTimeOfTheMeasurement)
{
    takeoff();
    // 1 m/s north, fixes 100 ms old: they were measured 0.1 m behind the estimate of now.
    // 北へ 1 m/s、測位値は 100 ms 前のもの: 今の推定より 0.1 m 後ろで測った。
    const uint32_t delay_us = 100000;
    for (int i = 0; i < sf::UwbRoomAlignment::kOriginSamples; ++i) {
        now_us += kCycleUs;
        const float north_now = i * kCycleS;
        alignment.convert(roomFix(5.0f + north_now - 0.1f, 0.0f, now_us - delay_us),
                          estimateAt(north_now, 0.0f, 1.0f), now_us, out);
    }
    EXPECT_NEAR(alignment.originRoomX(), 5.0f, 1e-4f);
}

TEST_F(UwbAlignment, OldOriginIsDroppedWhenTheFixesStoppedBeforeTakeoff)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    now_us += 2 * sf::UwbRoomAlignment::kMaxGapUs;   // carried elsewhere without UWB / UWB なしで別の場所へ運ばれた
    takeoff();
    EXPECT_FALSE(alignment.originSet());
}

TEST_F(UwbAlignment, OriginSurvivesADropoutInFlight)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    now_us += 20 * sf::UwbRoomAlignment::kMaxGapUs;
    feed(2.5f, 1.5f, 1);
    ASSERT_TRUE(converted);
    EXPECT_NEAR(out.north_m, 0.5f, 1e-5f);
}

TEST_F(UwbAlignment, LandingLearnsANewOrigin)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    alignment.setHeld(true, now_us);
    feed(4.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    feed(4.0f, 1.5f, 1);
    ASSERT_TRUE(converted);
    EXPECT_NEAR(out.north_m, 0.0f, 1e-5f);
}

TEST_F(UwbAlignment, AttitudeResetInFlightStopsTheAidingUntilTheFloor)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    alignment.onAttitudeReset();
    feed(2.0f, 1.5f, 3 * sf::UwbRoomAlignment::kOriginSamples);
    EXPECT_FALSE(converted);

    alignment.setHeld(true, now_us);
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    feed(2.0f, 1.5f, 1);
    EXPECT_TRUE(converted);
}

TEST_F(UwbAlignment, WrongHeadingStopsTheAidingUntilTheFloor)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    alignment.onHeadingWrong();
    feed(2.0f, 1.5f, 3 * sf::UwbRoomAlignment::kOriginSamples);
    EXPECT_FALSE(converted);
    EXPECT_FALSE(alignment.headingKnown());

    alignment.setHeld(true, now_us);   // put down again, now the right way round / 今度は正しい向きに置き直した
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    feed(2.0f, 1.5f, 1);
    EXPECT_TRUE(converted);
}

TEST_F(UwbAlignment, PositionResetInFlightLearnsTheOriginAgain)
{
    feed(2.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    takeoff();
    alignment.onPositionReset();
    feed(3.0f, 1.5f, sf::UwbRoomAlignment::kOriginSamples);
    feed(3.0f, 1.5f, 1);
    ASSERT_TRUE(converted);
    EXPECT_NEAR(out.north_m, 0.0f, 1e-5f);
}

TEST_F(UwbAlignment, InvalidFixIsNotUsed)
{
    sf::UwbFix fix = roomFix(2.0f, 1.5f, now_us);
    fix.valid = false;
    for (int i = 0; i < 2 * sf::UwbRoomAlignment::kOriginSamples; ++i) {
        alignment.convert(fix, {}, now_us, out);
    }
    EXPECT_FALSE(alignment.originSet());
}

// --- EskfCore::updateUwbPosition ----------------------------------------------

sf::EskfConfig uwbConfig()
{
    sf::EskfConfig config;
    config.use_uwb = true;
    return config;
}

class UwbCorrection : public ::testing::Test {
protected:
    void SetUp() override { eskf.init(uwbConfig()); }

    // One ranging cycle at rest, then one fix. Returns whether it was applied.
    // 静止したまま測距 1 周期を進め、測位値を 1 つ与える。適用されたかを返す。
    bool fixAt(float north, float east, float age_s = 0.0f)
    {
        const sf::math::Vec3 level_accel(0.0f, 0.0f, -sf::math::kGravity);
        for (int i = 0; i < 14; ++i) eskf.predict(level_accel, {}, 0.0025f);
        eskf.updateFlowRaw(0, 0, 0.5f, 0.01f, 0.0f, 0.0f, 100);   // at rest over the floor / 床の上で静止
        return eskf.updateUwbPosition({north, east, 0.0f, age_s});
    }

    sf::EskfCore eskf;
};

TEST_F(UwbCorrection, ConvergesToTheFixes)
{
    for (int i = 0; i < 600; ++i) fixAt(0.3f, -0.2f);
    EXPECT_NEAR(eskf.getPosition().x, 0.3f, 0.01f);
    EXPECT_NEAR(eskf.getPosition().y, -0.2f, 0.01f);
}

TEST_F(UwbCorrection, SwitchedOffChangesNothing)
{
    eskf.init(sf::EskfConfig{});   // the default configuration / 既定の設定
    const float variance = eskf.getPDiag(sf::POS_X);
    EXPECT_FALSE(eskf.updateUwbPosition({0.3f, 0.3f, 0.0f, 0.0f}));
    EXPECT_EQ(eskf.getPosition().x, 0.0f);
    EXPECT_EQ(eskf.getPDiag(sf::POS_X), variance);
}

TEST_F(UwbCorrection, OnlyTheHorizontalPositionMoves)
{
    for (int i = 0; i < 20; ++i) fixAt(0.0f, 0.0f);   // build cross-covariances / クロス共分散を作る
    const sf::math::Quat attitude = eskf.getAttitude();
    const sf::math::Vec3 velocity = eskf.getVelocity(), gyro_bias = eskf.getGyroBias(), accel_bias = eskf.getAccelBias();
    const float height = eskf.getPosition().z;

    ASSERT_TRUE(eskf.updateUwbPosition({0.4f, -0.2f, 0.0f, 0.0f}));
    EXPECT_GT(eskf.getPosition().x, 0.0f);
    EXPECT_LT(eskf.getPosition().y, 0.0f);
    EXPECT_EQ(eskf.getPosition().z, height);
    EXPECT_EQ(eskf.getVelocity().x, velocity.x);
    EXPECT_EQ(eskf.getVelocity().y, velocity.y);
    EXPECT_EQ(eskf.getAttitude().w, attitude.w);
    EXPECT_EQ(eskf.getAttitude().x, attitude.x);
    EXPECT_EQ(eskf.getAttitude().y, attitude.y);
    EXPECT_EQ(eskf.getAttitude().z, attitude.z);
    EXPECT_EQ(eskf.getGyroBias().x, gyro_bias.x);
    EXPECT_EQ(eskf.getAccelBias().x, accel_bias.x);
}

TEST_F(UwbCorrection, OneFixMovesTheEstimateByAtMostTheStep)
{
    ASSERT_TRUE(eskf.updateUwbPosition({0.35f, 0.35f, 0.0f, 0.0f}));
    const sf::math::Vec3 position = eskf.getPosition();
    EXPECT_LE(std::hypot(position.x, position.y), uwbConfig().uwb_max_step + 1e-6f);
    EXPECT_NEAR(position.x, position.y, 1e-6f);   // the direction is kept / 向きは変わらない
}

TEST_F(UwbCorrection, CovarianceIsTheKalmanResultWhenTheStepIsNotLimited)
{
    const float before   = eskf.getPDiag(sf::POS_X);
    const float variance = uwbConfig().uwb_noise * uwbConfig().uwb_noise;
    ASSERT_TRUE(eskf.updateUwbPosition({0.0f, 0.0f, 0.0f, 0.0f}));
    EXPECT_NEAR(eskf.getPDiag(sf::POS_X), before * variance / (before + variance), 1e-7f);
}

TEST_F(UwbCorrection, SingleOutliersAreRejected)
{
    for (int i = 0; i < 200; ++i) {
        const bool outlier = (i % 10 == 9);
        const bool applied = outlier ? fixAt(2.0f, 0.0f) : fixAt(0.0f, 0.0f);
        EXPECT_EQ(applied, !outlier);
    }
    EXPECT_NEAR(eskf.getPosition().x, 0.0f, 1e-3f);
}

TEST_F(UwbCorrection, FixesThatAgreeBringADriftedEstimateBack)
{
    // 1.5 m from the estimate, far outside the gate: rejected at first, believed after enough of them agree.
    // 推定から 1.5 m（判定しきい値のはるか外）: 最初は棄却し、十分な数が一致したら信用する。
    int rejected = 0;
    while (!fixAt(1.5f, 0.0f)) ASSERT_LT(++rejected, 100);
    EXPECT_EQ(rejected, uwbConfig().uwb_reacquire_fixes - 1);

    // The estimate returns, one limited step per fix, with occasional outliers on the way.
    // 推定は、測位値ごとに制限された量だけ戻る。途中にたまの外れ値があっても戻る。
    float previous = eskf.getPosition().x;
    for (int i = 0; i < 600; ++i) {
        fixAt((i % 10 == 9) ? -2.0f : 1.5f, 0.0f);
        const float now = eskf.getPosition().x;
        EXPECT_LE(std::fabs(now - previous), uwbConfig().uwb_max_step + 1e-3f);
        previous = now;
    }
    EXPECT_NEAR(previous, 1.5f, 0.05f);
}

TEST_F(UwbCorrection, ScatteredFixesFarAwayAreNeverBelieved)
{
    for (int i = 0; i < 300; ++i) {
        const float direction = static_cast<float>(i) * 2.4f;
        EXPECT_FALSE(fixAt(3.0f * std::cos(direction), 3.0f * std::sin(direction)));
    }
}

TEST_F(UwbCorrection, AnOldFixIsCarriedForwardByTheVelocity)
{
    // The flow says the craft flies north; the estimate stays where a fix that is `age` old and on the track expects it.
    // フローは北への飛行を示す。age だけ古く、軌跡の上にある測位値を与えても、推定は動かない。
    const sf::math::Vec3 level_accel(0.0f, 0.0f, -sf::math::kGravity);
    for (int i = 0; i < 400; ++i) {
        eskf.predict(level_accel, {}, 0.0025f);
        if (i % 4 == 3) eskf.updateFlowRaw(2, 0, 0.5f, 0.01f, 0.0f, 0.0f, 100);
    }
    const float velocity = eskf.getVelocity().x;
    ASSERT_GT(velocity, 0.1f);

    const float age_s    = 0.4f;
    const float position = eskf.getPosition().x;
    ASSERT_TRUE(eskf.updateUwbPosition({position - velocity * age_s, 0.0f, 0.0f, age_s}));
    EXPECT_NEAR(eskf.getPosition().x, position, 1e-5f);
}

TEST_F(UwbCorrection, UnusableFixesAreRejected)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(eskf.updateUwbPosition({nan, 0.0f, 0.0f, 0.0f}));
    EXPECT_FALSE(eskf.updateUwbPosition({0.0f, nan, 0.0f, 0.0f}));
    EXPECT_FALSE(eskf.updateUwbPosition({0.0f, 0.0f, nan, 0.0f}));
    EXPECT_FALSE(eskf.updateUwbPosition({0.0f, 0.0f, 0.0f, nan}));
    EXPECT_FALSE(eskf.updateUwbPosition({0.0f, 0.0f, 0.0f, uwbConfig().uwb_max_age_s + 0.1f}));
    // A time stamp in the future becomes an age of over an hour. / 未来の時刻印は 1 時間を超える経過時間になる。
    EXPECT_FALSE(eskf.updateUwbPosition({0.0f, 0.0f, 0.0f, 4294.0f}));
}

}  // namespace
