/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_actuator.cpp
 * @brief Host tests of the Actuator: what it tells the motor HAL, and the mixer it applies on the way
 *        Actuator のホスト試験: モータの HAL に何を伝えるかと、その途中で通すミキサ
 *
 * actuator.cpp is compiled unmodified. The motor HAL is replaced at link time by mocks/motor_driver_seam.cpp, which
 * forwards every call to a gMock object (MotorDriverMock), so the tests can check which HAL functions are called, with
 * which arguments, how many times and in which order, and can make the HAL fail. The SILS never sees these calls: its
 * motor driver only stores the duties. The topics come from sf_core/params.cpp and the clock and log from the SILS
 * shims, as in test_failsafe.cpp.
 * actuator.cpp は無改変でコンパイルする。モータの HAL はリンク時に mocks/motor_driver_seam.cpp に差し替え、すべての
 * 呼び出しを gMock のモック（MotorDriverMock。呼び出しを記録し、戻り値を指定できる代替オブジェクト）に渡す。
 * これで、どの HAL の関数が、どの引数で、何回、どの順に呼ばれたかを
 * 調べられ、HAL をわざと失敗させられる。SILS ではこれらの呼び出しを確認できない（SILS のモータドライバは duty を保存するだけ）。
 * トピックは sf_core/params.cpp から、時計とログは SILS のシムから取る（test_failsafe.cpp と同じ）。
 *
 * The mock is a StrictMock: a HAL call that a test did not expect fails the test. That is how "arm() twice reaches the
 * HAL once" and "disarm() before arm() reaches nothing" are checked.
 * モックは StrictMock にする: 試験が期待していない HAL の呼び出しは試験を失敗にする。「arm() を 2 回呼んでも HAL に
 * 届くのは 1 回」「arm() の前の disarm() はどこにも届かない」はこれで確かめる。
 *
 * The mixer cases compare duties with each other (which motor is faster, the ratio between two battery voltages) and
 * do not repeat the motor constants of actuator.cpp, so they keep holding when the motor curve is re-identified.
 * ミキサの場合は duty 同士を比べる（どのモータが速いか、2 つの電池電圧での比）。actuator.cpp のモータ定数は
 * 書き写さないので、モータ曲線を同定し直しても成り立つ。
 *
 * @design detailed_design.md §8 — Non-finite number monitor, exit guard (sf::guardMotorDuties)   [OK]
 * @design architecture.md INV-5 — Mixer input in physical units, geometry then motor curve        [OK]
 * @design hardware_init.md §5 — Motor HAL init failure is Critical: the owning task halts          [OK]
 */

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "silence_firmware_log.hpp"

#include <array>
#include <cmath>
#include <limits>

#include "actuator.hpp"
#include "data_types.hpp"
#include "mocks/motor_driver_mock.hpp"
#include "mocks/task_halt.hpp"
#include "motor_hw.hpp"
#include "nonfinite_guard.hpp"
#include "topics.hpp"

using sf::Actuator;
using sf::ControlOutput;
using sf::NonFiniteMonitor;
using sf::NonFiniteStage;
using sf::PowerData;
using sf::test::MotorDriverMock;
using sf::test::ScopedMotorDriverMock;
using sf::test::TaskHalted;
using stampfly::MotorDriver;
using ::testing::_;
using ::testing::AllOf;
using ::testing::Each;
using ::testing::ElementsAre;
using ::testing::FloatEq;
using ::testing::Gt;
using ::testing::InSequence;
using ::testing::Lt;
using ::testing::Return;
using ::testing::SaveArg;
using ::testing::StrictMock;

namespace {

using Duties = std::array<float, 4>;

// Motor index names, from the HAL (M1 = FR, M2 = RR, M3 = RL, M4 = FL).
// モータ番号の名前。HAL のもの（M1 = FR、M2 = RR、M3 = RL、M4 = FL）。
constexpr int kFR = MotorDriver::MOTOR_FR;
constexpr int kRR = MotorDriver::MOTOR_RR;
constexpr int kRL = MotorDriver::MOTOR_RL;
constexpr int kFL = MotorDriver::MOTOR_FL;

// A total thrust near hover for the 35 g craft [N]; each motor then sits inside (0, 1), away from both limits.
// 35 g の機体のホバー付近の総推力 [N]。各モータは (0, 1) の内側で、どちらの上下限からも離れている。
constexpr float kHoverThrustN = 0.35f;
// Small torques that move the motors apart without reaching a limit [Nm].
// 上下限に届かずにモータの間に差をつける小さなトルク [Nm]。
constexpr float kRollPitchTorqueNm = 1.0e-3f;
constexpr float kYawTorqueNm       = 1.0e-4f;
// Battery voltages [V]: a charged pack, a low pack, and the nominal value the actuator falls back to.
// 電池電圧 [V]: 充電済み、低下、actuator が代わりに使う公称値。
constexpr float kChargedVoltage = 4.2f;
constexpr float kLowVoltage     = 3.5f;
constexpr float kNominalVoltage = 3.7f;
// A reading below the actuator's validity limit (2.5 V): no battery, or USB power only.
// actuator の有効下限（2.5 V）より低い読み値: 電池なし、または USB 給電だけ。
constexpr float kInvalidVoltage = 1.75f;

// The motor GPIO pins of the StampFly main board (M1 FR, M2 RR, M3 RL, M4 FL).
// StampFly の主基板のモータの GPIO（M1 FR、M2 RR、M3 RL、M4 FL）。
constexpr int kGpioM1 = 42;
constexpr int kGpioM2 = 41;
constexpr int kGpioM3 = 10;
constexpr int kGpioM4 = 5;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

/// A control output with the given thrust [N] and torques [Nm] (roll, pitch, yaw).
/// 指定の推力 [N] とトルク [Nm]（ロール・ピッチ・ヨー）を持つ制御出力。
ControlOutput makeCommand(float thrust, float roll, float pitch, float yaw)
{
    ControlOutput command{};
    command.thrust    = thrust;
    command.torque[0] = roll;
    command.torque[1] = pitch;
    command.torque[2] = yaw;
    return command;
}

/// Publish the battery voltage that the actuator reads from sensor_power.
/// actuator が sensor_power から読む電池電圧を発行する。
void publishVoltage(float volts)
{
    PowerData power{};
    power.voltage = volts;
    sf::sensor_power.publish(power);
}

/// The duties last published on actuator_motor (telemetry and the SILS plant).
/// actuator_motor（テレメトリと SILS の機体モデル）に最後に発行された duty。
Duties publishedDuties()
{
    const sf::MotorOutput out = sf::actuator_motor.latest();
    return {out.duty[0], out.duty[1], out.duty[2], out.duty[3]};
}

/// The motor HAL behind a StrictMock, with the topics reset and a charged battery.
/// StrictMock のモータの HAL。トピックは初期化済み、電池は充電済み。
class ActuatorFixture : public ::testing::Test {
protected:
    void SetUp() override
    {
        sf::topics_init();
        publishVoltage(kChargedVoltage);
    }

    /// Run Actuator::init(); the HAL init answers `result`. The HAL object is shared by every test of the program,
    /// so each test sets its initialized fact here.
    /// Actuator::init() を実行する。HAL の init は `result` を返す。HAL のオブジェクトはプログラムの全試験で
    /// 共有なので、各試験がここで初期化済みかどうかを決める。
    void initHal(esp_err_t result)
    {
        EXPECT_CALL(motor_, init(_)).WillOnce(Return(result));
        if (result == ESP_OK) {
            actuator_.init();
        } else {
            EXPECT_THROW(actuator_.init(), TaskHalted);
        }
    }

    StrictMock<MotorDriverMock> motor_;
    ScopedMotorDriverMock installed_{motor_};
    Actuator actuator_;
    NonFiniteMonitor monitor_;
};

/// The HAL initialized and armed: the state of a normal flight.
/// HAL は初期化済みで ARM 済み。通常の飛行の状態。
class ArmedActuator : public ActuatorFixture {
protected:
    void SetUp() override
    {
        ActuatorFixture::SetUp();
        initHal(ESP_OK);
        EXPECT_CALL(motor_, arm()).WillOnce(Return(ESP_OK));
        actuator_.arm();
        ::testing::Mock::VerifyAndClearExpectations(&motor_);
    }

    /// Run one mixer cycle for `command` at `volts` and return the duties that reached the HAL. Also checks that the
    /// same duties were published on actuator_motor.
    /// `command` と `volts` でミキサを 1 周期実行し、HAL に届いた duty を返す。同じ duty が actuator_motor に
    /// 発行されたことも確かめる。
    Duties mix(const ControlOutput& command, float volts)
    {
        sf::control_output.publish(command);
        publishVoltage(volts);
        Duties written{};
        EXPECT_CALL(motor_, setMotorDuties(_)).WillOnce(SaveArg<0>(&written));
        actuator_.update(monitor_);
        ::testing::Mock::VerifyAndClearExpectations(&motor_);
        EXPECT_EQ(publishedDuties(), written);
        return written;
    }
};

}  // namespace

// ---------------------------------------------------------------------------
// The HAL boundary: initialization / HAL の境界: 初期化
// ---------------------------------------------------------------------------

/// init() configures the HAL with the four motor pins of the main board, in the HAL's motor order, and the PWM
/// settings shared with sf_board; sf_board owns the LEDC timer, so the HAL must not start it again.
/// init() は主基板の 4 つのモータのピンを HAL のモータ順に、sf_board と共有する PWM の設定とともに HAL に渡す。
/// LEDC のタイマは sf_board が持つので、HAL がもう一度始動してはならない。
TEST_F(ActuatorFixture, InitPassesTheMotorPinsAndPwmSettings)
{
    MotorDriver::Config passed{};
    EXPECT_CALL(motor_, init(_)).WillOnce(::testing::DoAll(SaveArg<0>(&passed), Return(ESP_OK)));
    actuator_.init();

    EXPECT_EQ(passed.gpio[kFR], kGpioM1);
    EXPECT_EQ(passed.gpio[kRR], kGpioM2);
    EXPECT_EQ(passed.gpio[kRL], kGpioM3);
    EXPECT_EQ(passed.gpio[kFL], kGpioM4);
    EXPECT_EQ(passed.pwm_freq_hz, sf::hw::kMotorPwmFreqHz);
    EXPECT_EQ(passed.pwm_resolution_bits, sf::hw::kMotorPwmResolutionBit);
    EXPECT_TRUE(passed.skip_timer_init);
}

/// A failed HAL init halts the task (hardware_init.md §5: Critical, the craft cannot make thrust) instead of
/// carrying on without motors.
/// HAL の init が失敗したらタスクを止める（hardware_init.md §5: Critical、推力を出せない）。モータなしで続けない。
TEST_F(ActuatorFixture, FailedHalInitHaltsTheTask)
{
    initHal(ESP_FAIL);   // expects init() to throw TaskHalted / init() が TaskHalted を投げることを期待する
}

// ---------------------------------------------------------------------------
// The HAL boundary: arm and disarm / HAL の境界: ARM と DISARM
// ---------------------------------------------------------------------------

/// arm() is called every control cycle; only the first call reaches the HAL.
/// arm() は毎制御周期に呼ばれる。HAL に届くのは最初の 1 回だけ。
TEST_F(ActuatorFixture, ArmReachesTheHalOnlyOnTheFirstCall)
{
    initHal(ESP_OK);
    EXPECT_CALL(motor_, arm()).Times(1).WillOnce(Return(ESP_OK));
    actuator_.arm();
    actuator_.arm();
    actuator_.arm();
}

/// disarm() zeroes the motors through the HAL once and publishes zero duties; later calls reach nothing.
/// disarm() は HAL を通してモータを 1 回 0 にし、duty 0 を発行する。その後の呼び出しはどこにも届かない。
TEST_F(ArmedActuator, DisarmStopsTheMotorsOnceAndPublishesZero)
{
    sf::control_output.publish(makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f));
    EXPECT_CALL(motor_, setMotorDuties(_));
    actuator_.update(monitor_);   // the motors are spinning / モータは回っている

    EXPECT_CALL(motor_, disarm()).Times(1).WillOnce(Return(ESP_OK));
    actuator_.disarm();
    actuator_.disarm();

    EXPECT_THAT(publishedDuties(), Each(FloatEq(0.0f)));
}

/// disarm() before any arm() reaches nothing: the motors are already stopped.
/// arm() の前の disarm() はどこにも届かない。モータはすでに止まっている。
TEST_F(ActuatorFixture, DisarmBeforeArmReachesNothing)
{
    initHal(ESP_OK);
    actuator_.disarm();   // a HAL call here would fail the StrictMock / ここで HAL を呼べば StrictMock で失敗する
}

/// A flight in the order the ControlTask drives it: the HAL is armed before the first duty and disarmed after the last.
/// ControlTask が動かす順の飛行: HAL は最初の duty の前に ARM され、最後の duty の後に DISARM される。
TEST_F(ActuatorFixture, ArmDutiesDisarmReachTheHalInOrder)
{
    initHal(ESP_OK);
    sf::control_output.publish(makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f));
    {
        InSequence order;
        EXPECT_CALL(motor_, arm()).WillOnce(Return(ESP_OK));
        EXPECT_CALL(motor_, setMotorDuties(_)).Times(2);
        EXPECT_CALL(motor_, disarm()).WillOnce(Return(ESP_OK));
    }
    actuator_.arm();
    actuator_.update(monitor_);
    actuator_.update(monitor_);
    actuator_.disarm();
}

// ---------------------------------------------------------------------------
// The HAL boundary: a HAL that is not initialized / HAL の境界: 初期化されていない HAL
// ---------------------------------------------------------------------------

/// With the HAL not initialized, arm() and disarm() never reach it and update() writes no duty, but the duties are
/// still published (telemetry and the SILS read them).
/// HAL が初期化されていなければ、arm() と disarm() は HAL に届かず、update() は duty を書かない。ただし duty は
/// 発行する（テレメトリと SILS が読む）。
TEST_F(ActuatorFixture, NothingReachesAHalThatIsNotInitialized)
{
    initHal(ESP_FAIL);
    sf::control_output.publish(makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f));

    actuator_.arm();
    actuator_.update(monitor_);
    actuator_.disarm();

    EXPECT_THAT(publishedDuties(), Each(AllOf(Gt(0.0f), Lt(1.0f))));
}

// ---------------------------------------------------------------------------
// The HAL boundary: non-finite values (detailed_design.md §8) / HAL の境界: 有限でない値（detailed_design.md §8）
// ---------------------------------------------------------------------------

/// A NaN torque makes every motor non-finite: the HAL and the topic get duty 0 on all four. The monitor counts the
/// cycle once at the mixer output and once at the motor command (it counts cycles, not motors), and names the mixer
/// output as the first boundary that saw it.
/// NaN のトルクは全モータを有限でなくする: HAL とトピックは 4 つとも duty 0 を受け取る。モニタはその周期を、
/// ミキサの出力で 1 回、モータ指令で 1 回数え（数えるのはモータでなく周期）、最初に検出した境界をミキサの
/// 出力とする。
TEST_F(ArmedActuator, NaNTorqueDrivesEveryMotorWithZero)
{
    const Duties written = mix(makeCommand(kHoverThrustN, kNaN, 0.0f, 0.0f), kChargedVoltage);

    EXPECT_THAT(written, Each(FloatEq(0.0f)));
    const sf::NonFiniteStatus& status = monitor_.result();
    EXPECT_EQ(status.stage_count[static_cast<size_t>(NonFiniteStage::MixerOutput)], 1u);
    EXPECT_EQ(status.stage_count[static_cast<size_t>(NonFiniteStage::MotorCommand)], 1u);
    EXPECT_EQ(status.first_stage, static_cast<uint8_t>(NonFiniteStage::MixerOutput));
}

/// An infinite yaw torque sends +infinity to the two CCW motors and -infinity to the two CW motors. The upper limit
/// alone would turn +infinity into full throttle (duty 1); the guard records those two motors before the limits and
/// zeroes them. The CW motors end at 0 through the "no negative thrust" rule. The cycle is counted at both boundaries.
/// 無限大のヨートルクは、CCW の 2 モータに +無限大、CW の 2 モータに -無限大を送る。上限だけなら +無限大は全開
/// （duty 1）になってしまう。保護は上下限の前にその 2 モータを記録して 0 にする。CW のモータは「負の推力なし」の規則で
/// 0 になる。その周期は両方の境界で数える。
TEST_F(ArmedActuator, InfiniteYawTorqueIsNotTurnedIntoFullThrottle)
{
    const Duties written = mix(makeCommand(kHoverThrustN, 0.0f, 0.0f, kInfinity), kChargedVoltage);

    EXPECT_THAT(written, Each(FloatEq(0.0f)));
    const sf::NonFiniteStatus& status = monitor_.result();
    EXPECT_EQ(status.stage_count[static_cast<size_t>(NonFiniteStage::MixerOutput)], 1u);
    EXPECT_EQ(status.stage_count[static_cast<size_t>(NonFiniteStage::MotorCommand)], 1u);
}

// ---------------------------------------------------------------------------
// The bench motor test / ベンチ用のモータ試験
// ---------------------------------------------------------------------------

/// applyTestDuties() arms the HAL once and writes the raw duties without the mixer; a NaN duty becomes 0.
/// applyTestDuties() は HAL を 1 回 ARM し、ミキサを通さずに生の duty を書く。NaN の duty は 0 になる。
TEST_F(ActuatorFixture, BenchTestArmsOnceAndWritesRawDuties)
{
    initHal(ESP_OK);
    const float first[4]  = {0.10f, 0.20f, 0.30f, kNaN};
    const float second[4] = {0.05f, 0.05f, 0.05f, 0.05f};
    {
        InSequence order;
        EXPECT_CALL(motor_, arm()).WillOnce(Return(ESP_OK));
        EXPECT_CALL(motor_, setMotorDuties(ElementsAre(FloatEq(0.10f), FloatEq(0.20f), FloatEq(0.30f), FloatEq(0.0f))));
        EXPECT_CALL(motor_, setMotorDuties(Each(FloatEq(0.05f))));
    }
    actuator_.applyTestDuties(first);
    actuator_.applyTestDuties(second);

    EXPECT_THAT(publishedDuties(), Each(FloatEq(0.05f)));
}

// ---------------------------------------------------------------------------
// The mixer (detailed_design.md, actuator.hpp; architecture.md INV-5) / ミキサ
// ---------------------------------------------------------------------------

/// Thrust alone gives the same duty on all four motors, inside (0, 1).
/// 推力だけなら 4 つのモータは同じ duty で、(0, 1) の内側。
TEST_F(ArmedActuator, ThrustAloneGivesEqualDuties)
{
    const Duties duty = mix(makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f), kChargedVoltage);

    EXPECT_THAT(duty, Each(FloatEq(duty[kFR])));
    EXPECT_THAT(duty[kFR], AllOf(Gt(0.0f), Lt(1.0f)));
}

/// A positive roll torque (right side down, body FRD) speeds up the left motors (RL, FL) and slows the right ones.
/// 正のロールトルク（右下がり、機体 FRD）は左のモータ（RL、FL）を速め、右のモータを遅くする。
TEST_F(ArmedActuator, PositiveRollTorqueSpeedsUpTheLeftMotors)
{
    const Duties duty = mix(makeCommand(kHoverThrustN, kRollPitchTorqueNm, 0.0f, 0.0f), kChargedVoltage);

    EXPECT_GT(duty[kRL], duty[kRR]);
    EXPECT_GT(duty[kFL], duty[kFR]);
    EXPECT_FLOAT_EQ(duty[kRL], duty[kFL]);
    EXPECT_FLOAT_EQ(duty[kFR], duty[kRR]);
}

/// A positive pitch torque (nose up, body FRD) speeds up the front motors (FR, FL) and slows the rear ones.
/// 正のピッチトルク（機首上げ、機体 FRD）は前のモータ（FR、FL）を速め、後ろのモータを遅くする。
TEST_F(ArmedActuator, PositivePitchTorqueSpeedsUpTheFrontMotors)
{
    const Duties duty = mix(makeCommand(kHoverThrustN, 0.0f, kRollPitchTorqueNm, 0.0f), kChargedVoltage);

    EXPECT_GT(duty[kFR], duty[kRR]);
    EXPECT_GT(duty[kFL], duty[kRL]);
    EXPECT_FLOAT_EQ(duty[kFR], duty[kFL]);
    EXPECT_FLOAT_EQ(duty[kRR], duty[kRL]);
}

/// A positive yaw torque (nose right, body FRD) speeds up the CCW motors (FR, RL): their drag turns the body clockwise.
/// 正のヨートルク（機首右、機体 FRD）は CCW のモータ（FR、RL）を速める。その反作用トルクが機体を時計回りに回す。
TEST_F(ArmedActuator, PositiveYawTorqueSpeedsUpTheCcwMotors)
{
    const Duties duty = mix(makeCommand(kHoverThrustN, 0.0f, 0.0f, kYawTorqueNm), kChargedVoltage);

    EXPECT_GT(duty[kFR], duty[kRR]);
    EXPECT_GT(duty[kRL], duty[kFL]);
    EXPECT_FLOAT_EQ(duty[kFR], duty[kRL]);
    EXPECT_FLOAT_EQ(duty[kRR], duty[kFL]);
}

/// The motor curve gives a voltage; the duty is that voltage over the battery voltage. A lower battery therefore needs
/// a proportionally higher duty for the same thrust.
/// モータ曲線は電圧を与え、duty はその電圧を電池電圧で割ったもの。電池電圧が下がれば、同じ推力のために電圧に反比例して高い duty が要る。
TEST_F(ArmedActuator, DutyScalesInverselyWithTheBatteryVoltage)
{
    const ControlOutput hover = makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f);
    const Duties charged = mix(hover, kChargedVoltage);
    const Duties low     = mix(hover, kLowVoltage);

    EXPECT_FLOAT_EQ(low[kFR] * kLowVoltage, charged[kFR] * kChargedVoltage);
}

/// A battery reading below the validity limit (no battery, USB power) is replaced by the nominal 3.7 V.
/// 有効下限より低い電池の読み値（電池なし、USB 給電）は公称 3.7 V に置き換える。
TEST_F(ArmedActuator, InvalidBatteryReadingFallsBackToNominal)
{
    const ControlOutput hover = makeCommand(kHoverThrustN, 0.0f, 0.0f, 0.0f);
    const Duties nominal = mix(hover, kNominalVoltage);
    const Duties invalid = mix(hover, kInvalidVoltage);

    EXPECT_EQ(invalid, nominal);
}

/// The duties stay inside [0, 1]: a huge thrust saturates at 1, a negative thrust gives 0 (a motor cannot pull).
/// duty は [0, 1] に収まる: 大きすぎる推力は 1 で飽和し、負の推力は 0 になる（モータは引けない）。
TEST_F(ArmedActuator, DutiesStayBetweenZeroAndOne)
{
    constexpr float kHugeThrustN     = 10.0f;
    constexpr float kNegativeThrustN = -1.0f;

    EXPECT_THAT(mix(makeCommand(kHugeThrustN, 0.0f, 0.0f, 0.0f), kChargedVoltage), Each(FloatEq(1.0f)));
    EXPECT_THAT(mix(makeCommand(kNegativeThrustN, 0.0f, 0.0f, 0.0f), kChargedVoltage), Each(FloatEq(0.0f)));
}
