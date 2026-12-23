/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_calibration.cpp
 * @brief Host tests of CalibrationMgr: the stillness gate, the window checks, the biases and the level offset
 *        CalibrationMgr のホスト試験: 静止判定、窓の検査、バイアス、水平オフセット
 *
 * calibration.cpp is compiled unmodified; the clock, the log and the in-memory NVS come from the SILS shims. The
 * samples are built by the tests from the geometry (a craft at rest, tilted by a known roll and pitch) and not from
 * the formulas of calibration.cpp, so the expected angles and biases are an independent statement of the behaviour.
 * calibration.cpp は無改変でコンパイルする。時計・ログ・インメモリ NVS は SILS のシムから取る。サンプルは、
 * calibration.cpp の式ではなく幾何（既知のロールとピッチで傾いた静止機体）から試験が作るので、期待する角度や
 * バイアスは挙動の独立した記述になる。
 *
 * The stillness thresholds are the product values (main/config.hpp CALIB_STILL_* and CALIB_LEVEL_MAX_DEG). They are
 * copied here as named constants with the source line, because config.hpp is not usable on the host.
 * 静止判定の閾値は製品の値（main/config.hpp の CALIB_STILL_* と CALIB_LEVEL_MAX_DEG）。config.hpp はホストで使えない
 * ので、出典の行を添えて名前付き定数として写してある。
 *
 * Not tested as a requirement: a rotation so slow that the gyro window variance stays under the limit is accepted
 * by the gate; detailed_design.md note 10 lists it as an open issue, not as a requirement.
 * 要件としては試験しない: ジャイロの窓内分散が上限を超えないほどゆっくりした回転は、判定を通ってしまう。
 * detailed_design.md 注10 は、これを要件でなく未解決の課題として挙げている。
 *
 * @design detailed_design.md §3 note 10 — Calibration: EMA stillness gate, window variance, level check 5 deg   [OK]
 * @design detailed_design.md §3 note 10 — Gravity is removed from the body Z axis only                          [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                                      [OK]
 */

#include <gtest/gtest.h>

#include "silence_firmware_log.hpp"

#include <cmath>
#include <cstdint>

#include "calibration.hpp"

using sf::CalibrationData;
using sf::CalibrationMgr;
using sf::StillnessConfig;

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

// Standard gravity [m/s²], the value the firmware subtracts from the body Z axis (calibration.cpp G).
// 標準重力加速度 [m/s²]。ファームが機体 Z 軸から引く値（calibration.cpp の G）。
constexpr float kGravity = 9.80665f;

// Sample count of a calibration window in these tests (even, so the alternating jitter averages out exactly).
// これらの試験での校正窓のサンプル数（偶数。交互の揺れがちょうど平均で消える）。
constexpr uint32_t kWindowSamples = 100;

// The product stillness settings: main/config.hpp lines 194-214 (CALIB_STILL_GYRO_MAX .. CALIB_LEVEL_MAX_DEG).
// 製品の静止判定の設定: main/config.hpp の 194〜214 行（CALIB_STILL_GYRO_MAX 〜 CALIB_LEVEL_MAX_DEG）。
constexpr float kGyroMax       = 0.05f;    // CALIB_STILL_GYRO_MAX       [rad/s]
constexpr float kGyroVarMax    = 1.0e-3f;  // CALIB_STILL_GYRO_VAR_MAX   [(rad/s)²]
constexpr float kAccelNormMin  = 9.3f;     // CALIB_STILL_ACCEL_NORM_MIN [m/s²]
constexpr float kAccelNormMax  = 10.3f;    // CALIB_STILL_ACCEL_NORM_MAX [m/s²]
constexpr float kAccelVarMax   = 0.05f;    // CALIB_STILL_ACCEL_VAR_MAX  [(m/s²)²]
constexpr float kEmaAlpha      = 0.05f;    // CALIB_STILL_EMA_ALPHA
constexpr float kLevelMaxDeg   = 5.0f;     // CALIB_LEVEL_MAX_DEG        [deg]

StillnessConfig productConfig()
{
    StillnessConfig config;
    config.gyro_max       = kGyroMax;
    config.gyro_var_max   = kGyroVarMax;
    config.accel_norm_min = kAccelNormMin;
    config.accel_norm_max = kAccelNormMax;
    config.accel_var_max  = kAccelVarMax;
    config.ema_alpha      = kEmaAlpha;
    config.level_max_deg  = kLevelMaxDeg;
    return config;
}

// Jitter on a still craft [rad/s] and [m/s²]; the alternating sign makes the window mean exactly the offset.
// 静止した機体の揺れ [rad/s]、[m/s²]。符号を交互にするので、窓の平均はちょうどオフセットになる。
constexpr float kGyroJitter  = 0.002f;
constexpr float kAccelJitter = 0.01f;

// A raw gyro offset and a raw accelerometer offset of a sensor at rest (what the calibration must find).
// 静止したセンサの、生のジャイロのオフセットと生の加速度のオフセット（校正が見つけるべき値）。
constexpr float kGyroOffset[3]  = {0.010f, -0.005f, 0.003f};
constexpr float kAccelOffset[3] = {0.10f, -0.20f, 0.15f};

// Tolerances. The biases are float means of float inputs; the angles go through float trigonometry.
// 許容差。バイアスは float の入力の float の平均。角度は float の三角関数を通る。
constexpr float kBiasTolerance  = 1.0e-5f;
constexpr float kAngleTolerance = 1.0e-5f;

// A motion spike must end the window; the EMA then takes some samples to settle back under the limit. This bound
// is far below the window length, so it only checks that the gate recovers.
// 動きのスパイクは窓を終わらせる。EMA が上限の下へ戻るまでには数サンプルかかる。この上限は窓の長さよりずっと小さく、
// 判定が回復することだけを確かめる。
constexpr uint32_t kMaxSettlingSamples = 20;
// A gyro spike [rad/s] and an accelerometer spike [m/s², norm] that push the EMA over the limits in one sample.
// 1 サンプルで EMA を上限の外へ出すジャイロのスパイク [rad/s] と加速度のスパイク [m/s²、ノルム]。
constexpr float kGyroSpike  = 1.5f;
constexpr float kAccelSpike = 30.0f;

// Variance cases. A gyro ramp of this half-width [rad/s] has a variance of (2h)²/12 = 3e-4, under the product limit
// but over kTightGyroVarMax. The accelerometer alternates by this much [m/s²] around the mean: variance 0.25.
// 分散の場合。この半幅 [rad/s] のジャイロのランプの分散は (2h)²/12 = 3e-4 で、製品の上限の下だが kTightGyroVarMax の上。
// 加速度は平均のまわりでこの量 [m/s²] ずつ交互に振れる: 分散 0.25。
constexpr float kGyroRampHalfWidth = 0.03f;
constexpr float kTightGyroVarMax   = 2.0e-4f;
constexpr float kAccelSwing        = 0.5f;

// Margin around the level limit [deg].
// 水平の上限のまわりの余裕 [deg]。
constexpr float kLevelMarginDeg = 0.1f;

struct Sample {
    float gyro[3];
    float accel[3];
};

/// The accelerometer reading of a craft at rest, rolled by `roll` and pitched by `pitch` [rad] (FRD body frame).
/// Gravity in the body frame is g·(−sinθ, sinφ·cosθ, cosφ·cosθ); the accelerometer reads the opposite.
/// 静止した機体を `roll`、`pitch` [rad] だけ傾けたときの加速度の読み（FRD の機体座標）。機体座標の重力は
/// g·(−sinθ, sinφ·cosθ, cosφ·cosθ) で、加速度計はその逆を読む。
void restingAccel(float roll, float pitch, float accel[3])
{
    accel[0] =  kGravity * std::sin(pitch);
    accel[1] = -kGravity * std::sin(roll) * std::cos(pitch);
    accel[2] = -kGravity * std::cos(roll) * std::cos(pitch);
}

/// A still sample: the level craft with the sensor offsets and an alternating jitter (index i selects the sign).
/// 静止サンプル: 水平な機体にセンサのオフセットと交互の揺れを足したもの（i が符号を決める）。
Sample stillSample(uint32_t i)
{
    const float sign = (i % 2 == 0) ? 1.0f : -1.0f;
    Sample s{};
    s.gyro[0]  = kGyroOffset[0] + sign * kGyroJitter;
    s.gyro[1]  = kGyroOffset[1];
    s.gyro[2]  = kGyroOffset[2];
    s.accel[0] = kAccelOffset[0] + sign * kAccelJitter;
    s.accel[1] = kAccelOffset[1];
    s.accel[2] = -kGravity + kAccelOffset[2];
    return s;
}

/// A resting sample with no offsets and no jitter, tilted by `roll` and `pitch` [rad].
/// オフセットも揺れも無い静止サンプル。`roll`、`pitch` [rad] だけ傾ける。
Sample tiltedSample(float roll, float pitch)
{
    Sample s{};
    restingAccel(roll, pitch, s.accel);
    return s;
}

/// Feed `count` samples built by `make(i)`; return the index of the sample that completed the calibration, or -1.
/// `make(i)` が作る `count` 個のサンプルを渡す。校正が完了したサンプルの番号を返す。完了しなければ -1。
template <typename MakeSample>
int feed(CalibrationMgr& manager, uint32_t count, MakeSample make)
{
    for (uint32_t i = 0; i < count; ++i) {
        const Sample s = make(i);
        if (manager.feedSample(s.gyro, s.accel)) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

/// A calibration manager, initialized as in the boot path (the shim NVS holds nothing).
/// 起動の経路と同じく初期化した校正マネージャ（シムの NVS は空）。
class CalibrationFixture : public ::testing::Test {
protected:
    void SetUp() override { manager_.init(); }

    void start(const StillnessConfig& config) { manager_.startGyroCal(kWindowSamples, config); }

    CalibrationMgr manager_;
};

}  // namespace

/// Samples fed while no calibration is running are ignored: the call returns false and the data stays untouched.
/// Why: the IMU task feeds every sample; only the boot calibration may change the stored biases.
/// 校正が動いていない間に渡したサンプルは無視される。戻り値は false でデータは変わらない。
/// なぜ: IMU タスクはすべてのサンプルを渡す。保存されたバイアスを変えてよいのは起動時の校正だけ。
TEST_F(CalibrationFixture, FeedSampleIsIgnoredWhenNotCalibrating)
{
    EXPECT_FALSE(manager_.isCalibrating());
    const Sample s = stillSample(0);
    EXPECT_FALSE(manager_.feedSample(s.gyro, s.accel));
    EXPECT_FALSE(manager_.data().valid);
    EXPECT_EQ(0.0f, manager_.data().gyro_bias[0]);
    EXPECT_EQ(0.0f, manager_.data().accel_bias[2]);

    // After a completed calibration, further samples must not change the result.
    // 校正の完了後に渡したサンプルは結果を変えない。
    start(productConfig());
    ASSERT_GE(feed(manager_, kWindowSamples, stillSample), 0);
    const CalibrationData done = manager_.data();
    const Sample moved = tiltedSample(0.0f, 0.3f);
    EXPECT_FALSE(manager_.feedSample(moved.gyro, moved.accel));
    EXPECT_EQ(done.gyro_bias[0], manager_.data().gyro_bias[0]);
    EXPECT_EQ(done.level_offset[1], manager_.data().level_offset[1]);
}

/// N still samples complete the calibration on the N-th sample: the gyro bias is the mean of the readings, the
/// accelerometer bias is the mean with gravity added on the body Z axis only, and the calibration stops.
/// Why: the biases are subtracted from every later reading; gravity on X or Y would tilt the attitude estimate.
/// 静止サンプルが N 個で、N 個目のサンプルで校正が完了する。ジャイロのバイアスは読みの平均、加速度のバイアスは平均に
/// 重力を機体 Z 軸にだけ足したもの。校正はそこで止まる。
/// なぜ: バイアスは以後のすべての読みから引かれる。重力が X や Y に入ると姿勢の推定が傾く。
TEST_F(CalibrationFixture, StillSamplesCompleteWithMeanBiasesAndGravityOnZOnly)
{
    start(productConfig());
    EXPECT_TRUE(manager_.isCalibrating());

    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));

    EXPECT_FALSE(manager_.isCalibrating());
    const CalibrationData& data = manager_.data();
    EXPECT_TRUE(data.valid);
    for (int axis = 0; axis < 3; ++axis) {
        EXPECT_NEAR(kGyroOffset[axis], data.gyro_bias[axis], kBiasTolerance) << "gyro axis " << axis;
        EXPECT_NEAR(kAccelOffset[axis], data.accel_bias[axis], kBiasTolerance) << "accel axis " << axis;
    }
}

/// One sample fewer than the window does not complete the calibration.
/// Why: the average must be over the full N verified-still samples.
/// 窓より 1 サンプル少なければ校正は完了しない。
/// なぜ: 平均は、静止を確認した N サンプルのすべてにわたるものでなければならない。
TEST_F(CalibrationFixture, OneSampleShortOfTheWindowDoesNotComplete)
{
    start(productConfig());
    EXPECT_EQ(-1, feed(manager_, kWindowSamples - 1, stillSample));
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_FALSE(manager_.data().valid);
}

/// A gyro spike in the middle of the window discards the samples before it: the calibration completes at least N
/// samples after the spike, and the bias is the mean of the samples after the spike only.
/// Why: averaging through motion gives a garbage bias; the result must not depend on when the craft was set down.
/// 窓の途中のジャイロのスパイクは、それ以前のサンプルを捨てる。校正はスパイクから少なくとも N サンプル後に完了し、
/// バイアスはスパイク後のサンプルだけの平均になる。
/// なぜ: 動きを平均するとバイアスが当てにならない値になる。結果は、機体をいつ置いたかに依存してはならない。
TEST_F(CalibrationFixture, GyroSpikeDiscardsTheSamplesBeforeIt)
{
    constexpr uint32_t kBeforeSpike = kWindowSamples / 2;
    constexpr float kBiasBefore = 0.010f;
    constexpr float kBiasAfter  = 0.020f;
    start(productConfig());

    // Samples before the spike carry one bias, those after it another; a window kept across the spike would
    // average them.
    // スパイクより前のサンプルと後のサンプルでバイアスを変える。スパイクをまたいで窓が残れば両者が平均される。
    ASSERT_EQ(-1, feed(manager_, kBeforeSpike, [](uint32_t i) {
        Sample s = stillSample(i);
        s.gyro[0] = kBiasBefore;
        return s;
    }));
    Sample spike = stillSample(0);
    spike.gyro[0] = kGyroSpike;
    EXPECT_FALSE(manager_.feedSample(spike.gyro, spike.accel));

    const int completed_at = feed(manager_, kWindowSamples + kMaxSettlingSamples, [](uint32_t i) {
        Sample s = stillSample(i);
        s.gyro[0] = kBiasAfter;
        return s;
    });
    ASSERT_GE(completed_at, 0) << "the gate never recovered after the spike";
    EXPECT_GE(completed_at, static_cast<int>(kWindowSamples) - 1)
        << "completed with fewer than N samples after the spike";
    EXPECT_LE(completed_at, static_cast<int>(kWindowSamples + kMaxSettlingSamples) - 1);
    EXPECT_NEAR(kBiasAfter, manager_.data().gyro_bias[0], kBiasTolerance);
}

/// An accelerometer norm spike (a knock) in the middle of the window also discards the samples before it.
/// Why: the gate watches |accel| as well as |gyro|; a bump moves the craft without much rotation.
/// 窓の途中の加速度ノルムのスパイク（ぶつけられた）も、それ以前のサンプルを捨てる。
/// なぜ: 判定は |gyro| だけでなく |accel| も参照する。ぶつけられても回転は小さいことがある。
TEST_F(CalibrationFixture, AccelNormSpikeDiscardsTheSamplesBeforeIt)
{
    constexpr uint32_t kBeforeSpike = kWindowSamples / 2;
    start(productConfig());
    ASSERT_EQ(-1, feed(manager_, kBeforeSpike, stillSample));

    Sample knock = stillSample(0);
    knock.accel[2] = -kAccelSpike;
    EXPECT_FALSE(manager_.feedSample(knock.gyro, knock.accel));

    const int completed_at = feed(manager_, kWindowSamples + kMaxSettlingSamples, stillSample);
    ASSERT_GE(completed_at, 0) << "the gate never recovered after the knock";
    EXPECT_GE(completed_at, static_cast<int>(kWindowSamples) - 1)
        << "completed with fewer than N samples after the knock";
}

/// A gyro window whose variance is over the limit is rejected at the target count even though every sample passes
/// the EMA gate; the same ramp passes with the looser limit. The second half shows that the variance limit, and
/// not another gate, made the difference.
/// Why: the EMA gate tolerates the sensor offset, so the window variance is the precise judge of slow handling.
/// 窓内の分散が上限を超えたジャイロの窓は、どのサンプルも EMA の判定を通っていても、目標数で棄却される。同じランプが
/// ゆるい上限では通る。後半は、違いを生んだのが他の判定でなく分散の上限であることを示す。
/// なぜ: EMA の判定はセンサのオフセットを許すので、ゆっくりした取り扱いは窓内分散が精密に判定する。
TEST_F(CalibrationFixture, GyroWindowVarianceOverTheLimitIsRejected)
{
    const auto ramp = [](uint32_t i) {
        Sample s = stillSample(0);
        const float position = static_cast<float>(i) / static_cast<float>(kWindowSamples - 1);
        s.gyro[0] = (2.0f * position - 1.0f) * kGyroRampHalfWidth;
        s.gyro[1] = 0.0f;
        s.gyro[2] = 0.0f;
        return s;
    };

    StillnessConfig tight = productConfig();
    tight.gyro_var_max = kTightGyroVarMax;
    start(tight);
    EXPECT_EQ(-1, feed(manager_, kWindowSamples, ramp));
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_FALSE(manager_.data().valid);

    start(productConfig());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, ramp));
    EXPECT_TRUE(manager_.data().valid);
}

/// An accelerometer window whose variance is over the limit is rejected, and the rejection restarts the window:
/// N still samples afterwards complete the calibration on exactly the N-th.
/// Why: vibration or a hand tremor keeps the mean near 1 g while the window is not at rest.
/// 窓内の分散が上限を超えた加速度の窓は棄却され、棄却で窓がやり直しになる。その後の静止サンプル N 個の N 個目で
/// ちょうど校正が完了する。
/// なぜ: 振動や手の震えは、平均を 1 g の近くに保ったまま、窓を静止でなくする。
TEST_F(CalibrationFixture, AccelWindowVarianceOverTheLimitIsRejectedAndRestarts)
{
    start(productConfig());
    EXPECT_EQ(-1, feed(manager_, kWindowSamples, [](uint32_t i) {
        Sample s = stillSample(0);
        s.accel[0] = ((i % 2 == 0) ? 1.0f : -1.0f) * kAccelSwing;
        return s;
    }));
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_FALSE(manager_.data().valid);

    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));
    EXPECT_TRUE(manager_.data().valid);
}

/// The level limit, with the product value: a still window tilted just under the limit completes, one tilted just
/// over it is rejected and restarts (N level samples afterwards complete on exactly the N-th). Roll and pitch.
/// Why: calibrating a tilted craft would put gravity into the accelerometer bias (30 degrees gives 4.9 m/s²).
/// 製品の値での水平の上限: 上限のすぐ下に傾いた静止窓は完了し、すぐ上に傾いた窓は棄却されてやり直しになる
/// （その後の水平なサンプル N 個の N 個目でちょうど完了する）。ロールとピッチの両方。
/// なぜ: 傾いた機体を校正すると、重力が加速度のバイアスに入る（30 度で 4.9 m/s²）。
TEST_F(CalibrationFixture, LevelLimitBoundaryForPitch)
{
    const float under = (kLevelMaxDeg - kLevelMarginDeg) * kDegToRad;
    const float over  = (kLevelMaxDeg + kLevelMarginDeg) * kDegToRad;

    start(productConfig());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1,
              feed(manager_, kWindowSamples, [=](uint32_t) { return tiltedSample(0.0f, under); }));

    start(productConfig());
    EXPECT_EQ(-1, feed(manager_, kWindowSamples, [=](uint32_t) { return tiltedSample(0.0f, over); }));
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));
}

TEST_F(CalibrationFixture, LevelLimitBoundaryForRoll)
{
    const float under = (kLevelMaxDeg - kLevelMarginDeg) * kDegToRad;
    const float over  = (kLevelMaxDeg + kLevelMarginDeg) * kDegToRad;

    start(productConfig());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1,
              feed(manager_, kWindowSamples, [=](uint32_t) { return tiltedSample(under, 0.0f); }));

    start(productConfig());
    EXPECT_EQ(-1, feed(manager_, kWindowSamples, [=](uint32_t) { return tiltedSample(over, 0.0f); }));
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));
}

/// The level offset matches a known small roll, a known small pitch and both together, with the angles taken from
/// the geometry that built the samples.
/// Why: the level offset is the reference the attitude estimate is corrected by; a swapped or sign-flipped axis
/// would tilt every flight.
/// 水平オフセットは、既知の小さなロール、既知の小さなピッチ、その両方に一致する。角度はサンプルを作った幾何から取る。
/// なぜ: 水平オフセットは姿勢推定を補正する基準。軸の入れ違いや符号の誤りは、すべての飛行を傾ける。
TEST_F(CalibrationFixture, LevelOffsetMatchesKnownRollAndPitch)
{
    struct Tilt {
        float roll_deg;
        float pitch_deg;
    };
    const Tilt tilts[] = {{2.0f, 0.0f}, {-3.0f, 0.0f}, {0.0f, 2.5f}, {0.0f, -1.5f}, {2.0f, -3.0f}};
    for (const Tilt& tilt : tilts) {
        const float roll  = tilt.roll_deg * kDegToRad;
        const float pitch = tilt.pitch_deg * kDegToRad;
        start(productConfig());
        ASSERT_EQ(static_cast<int>(kWindowSamples) - 1,
                  feed(manager_, kWindowSamples, [=](uint32_t) { return tiltedSample(roll, pitch); }))
            << "roll " << tilt.roll_deg << " pitch " << tilt.pitch_deg;
        EXPECT_NEAR(roll, manager_.data().level_offset[0], kAngleTolerance)
            << "roll " << tilt.roll_deg << " pitch " << tilt.pitch_deg;
        EXPECT_NEAR(pitch, manager_.data().level_offset[1], kAngleTolerance)
            << "roll " << tilt.roll_deg << " pitch " << tilt.pitch_deg;
    }
}

/// Calling startGyroCal() in the middle of a run starts a fresh window: the new target count applies, nothing of the
/// earlier samples is kept, and the EMA starts again.
/// Why: the boot path and the re-level path both start a calibration regardless of the state of the last one.
/// 実行の途中で startGyroCal() を呼ぶと、新しい窓から始まる。新しい目標数が使われ、以前のサンプルは残らず、EMA も
/// 最初からになる。
/// なぜ: 起動の経路も再水平の経路も、前回の状態によらず校正を始める。
TEST_F(CalibrationFixture, RestartingMidRunStartsAFreshWindow)
{
    constexpr uint32_t kBeforeRestart = kWindowSamples - 5;
    constexpr uint32_t kNewWindow     = 60;
    constexpr float kBiasBefore = 0.010f;
    constexpr float kBiasAfter  = 0.020f;
    start(productConfig());
    ASSERT_EQ(-1, feed(manager_, kBeforeRestart, [](uint32_t i) {
        Sample s = stillSample(i);
        s.gyro[0] = kBiasBefore;
        return s;
    }));

    manager_.startGyroCal(kNewWindow, productConfig());
    EXPECT_TRUE(manager_.isCalibrating());
    EXPECT_EQ(static_cast<int>(kNewWindow) - 1, feed(manager_, kNewWindow, [](uint32_t i) {
        Sample s = stillSample(i);
        s.gyro[0] = kBiasAfter;
        return s;
    }));
    EXPECT_NEAR(kBiasAfter, manager_.data().gyro_bias[0], kBiasTolerance);
}

/// Calling startGyroCal() after a window that ended in motion starts the stillness EMAs again: a still craft
/// completes on exactly the N-th sample, with no settling time left over from the motion.
/// Why: a retry after a failed boot calibration must not inherit the filter state of the failed one.
/// 動きで終わった窓の後に startGyroCal() を呼ぶと、静止判定の EMA も最初からになる。静止した機体は、動きの影響で残る整定時間
/// なしに、ちょうど N 個目のサンプルで完了する。
/// なぜ: 起動時の校正に失敗した後の再試行は、失敗した校正のフィルタの状態を引き継いではならない。
TEST_F(CalibrationFixture, RestartingAfterMotionDoesNotInheritTheFilterState)
{
    constexpr float kHandlingRate = 1.0f;  // [rad/s], far over the gyro limit / ジャイロの上限よりずっと大きい
    start(productConfig());
    ASSERT_EQ(-1, feed(manager_, kWindowSamples, [](uint32_t i) {
        Sample s = stillSample(i);
        s.gyro[0] = kHandlingRate;
        return s;
    }));

    start(productConfig());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));
}

/// A craft whose accelerometer norm stays outside the window (here below it and above it, with no motion in the
/// gyro) never completes the calibration; the same samples with a norm inside the window do.
/// Why: a norm far from 1 g means the sensor is faulty or the craft is accelerating, not at rest.
/// 加速度ノルムが窓の外にとどまる機体（ここでは下側と上側。ジャイロに動きは無い）は、校正を完了しない。ノルムが窓の
/// 内側の同じサンプルは完了する。
/// なぜ: 1 g から遠いノルムは、センサの異常か機体が加速していることを示し、静止ではない。
TEST_F(CalibrationFixture, AccelNormOutsideTheWindowNeverCompletes)
{
    // Norms [m/s²] just outside the product window [kAccelNormMin, kAccelNormMax].
    // 製品の窓 [kAccelNormMin, kAccelNormMax] のすぐ外のノルム [m/s²]。
    constexpr float kNormMargin = 0.5f;
    for (const float norm : {kAccelNormMin - kNormMargin, kAccelNormMax + kNormMargin}) {
        start(productConfig());
        EXPECT_EQ(-1, feed(manager_, kWindowSamples + kMaxSettlingSamples, [=](uint32_t) {
            Sample s{};
            s.accel[2] = -norm;
            return s;
        })) << "norm " << norm;
        EXPECT_FALSE(manager_.data().valid);
    }

    start(productConfig());
    EXPECT_EQ(static_cast<int>(kWindowSamples) - 1, feed(manager_, kWindowSamples, stillSample));
}
