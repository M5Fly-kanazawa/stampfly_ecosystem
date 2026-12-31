/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_notify.cpp
 * @brief Host tests of Notify: which LED colour and which buzzer sound each situation produces
 *        Notify のホスト試験: 状況ごとに、どの LED の色とどのブザー音が出るか
 *
 * notify.cpp is compiled unmodified. The two HALs it drives are replaced at link time by mocks/led_seam.cpp and
 * mocks/buzzer_seam.cpp, which forward every call to gMock objects. The buzzer is a StrictMock: a sound that a test did
 * not expect fails the test, which is how "nothing plays during the boot mute window" and "exactly one sound per
 * event" are checked. The LED mock is a NiceMock that also records the last colour of each LED, so a test reads what
 * each LED is showing after update(), as the pilot would see it. The topics come from sf_core/params.cpp and the
 * clock from the SILS shim (sils::compat::set_virtual_time_us), as in test_state_manager.cpp.
 * notify.cpp は無改変でコンパイルする。それが操作する 2 つの HAL は、リンク時に mocks/led_seam.cpp と
 * mocks/buzzer_seam.cpp に差し替え、すべての呼び出しを gMock のモック（呼び出しを記録し、戻り値を指定できる
 * 代替オブジェクト）に渡す。ブザーは StrictMock にする: 試験が期待して
 * いない音は試験を失敗にする。「起動ミュート窓の間は何も鳴らない」「イベント 1 つにつき音 1 つ」はこれで確かめる。
 * LED のモックは NiceMock で、各 LED の最後の色も記録する。試験は update() の後に各 LED が何を表示しているかを、
 * 操縦者に見えるとおりに読める。トピックは sf_core/params.cpp から、時計は SILS のシム
 * （sils::compat::set_virtual_time_us）から取る（test_state_manager.cpp と同じ）。
 *
 * Expected colours are written out as 0xRRGGBB numbers. Each is the colour of docs/operation_manual.md §3 scaled by the
 * brightness (r * brightness / 255, truncated): the HAL default is 32, so a full-scale 255 channel reads 0x20.
 * 期待する色は 0xRRGGBB の数値として書き出す。どれも docs/operation_manual.md §3 の色に輝度を掛けたもの
 * （r × 輝度 / 255、切り捨て）。HAL の既定は 32 なので、フルスケール 255 のチャネルは 0x20 になる。
 *
 * @design architecture.md §2 — Notification (responsibility #14)                    [OK]
 * @design architecture.md §5 — Notify data flow (LED / buzzer)                      [OK]
 * @design hardware_init.md §6 — HAL connection rules (construct, then init)         [OK]
 * @design coding_and_education.md §2 — Bilingual comments                           [OK]
 */

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "silence_firmware_log.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <ostream>
#include <utility>
#include <vector>

#include "data_types.hpp"
#include <esp_timer.h>
#include "flight_state.hpp"
#include "mocks/buzzer_mock.hpp"
#include "mocks/led_mock.hpp"
#include "notify.hpp"
#include "params.hpp"
#include "topics.hpp"

using sf::AlertType;
using sf::ArmBlock;
using sf::FlightMode;
using sf::FlightState;
using sf::Notify;
using sf::NotifyConfig;
using sf::NotifyEvent;
using sf::UiCmd;
using sf::test::BuzzerMock;
using sf::test::LedMock;
using sf::test::ScopedBuzzerMock;
using sf::test::ScopedLedMock;
using stampfly::Buzzer;
using stampfly::LED;
using ::testing::_;
using ::testing::Field;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::StrictMock;

namespace {

// ---------------------------------------------------------------------------
// Test data: the hardware configuration and the colours / timings the manual specifies
// 試験データ: ハードの構成と、マニュアルが定める色・タイミング
// ---------------------------------------------------------------------------

// The pins and counts of the StampFly main board (docs/operation_manual.md §3: body LEDs GPIO39 x2, MCU LED GPIO21).
// The buzzer pins are the values of main/config.hpp.
// StampFly の主基板のピンと数（operation_manual.md §3: 本体 LED は GPIO39 を 2 個、MCU LED は GPIO21）。
// ブザーのピンは main/config.hpp の値。
constexpr int kBodyGpio    = 39;
constexpr int kBodyCount   = 2;
constexpr int kMcuGpio     = 21;
constexpr int kMcuCount    = 1;
constexpr int kMcuPowerGpio  = 38;   // StampS3A: enables the MCU LED supply / StampS3A: MCU LED の電源を入れる
constexpr int kNoPowerGpio   = -1;   // the body LEDs are always powered / 本体 LED の電源は常に入っている
constexpr int kBuzzerGpio  = 40;
constexpr int kBuzzerChannel = 4;
constexpr int kBuzzerTimer   = 1;

/// A packed 0xRRGGBB colour; the wrapper only exists so that a failure prints it in hexadecimal.
/// 0xRRGGBB にパックした色。これを包む構造体は、失敗時に 16 進で表示するためだけにある。
struct Rgb {
    uint32_t packed;
};
bool operator==(Rgb a, Rgb b) { return a.packed == b.packed; }
void PrintTo(Rgb colour, std::ostream* out)
{
    char text[16];
    std::snprintf(text, sizeof(text), "0x%06X", static_cast<unsigned>(colour.packed));
    *out << text;
}

// Colours at the HAL's default brightness 32: each channel is 255 * 32 / 255 = 32 = 0x20, 128 -> 0x10,
// 153 -> 19 = 0x13, 51 -> 6 = 0x06.
// HAL の既定輝度 32 での色: 255 のチャネルは 255 × 32 / 255 = 32 = 0x20、128 は 0x10、153 は 19 = 0x13、51 は 6 = 0x06。
constexpr Rgb kOff             {0x000000};
constexpr Rgb kWhite32         {0x202020};
constexpr Rgb kGreen32         {0x002000};
constexpr Rgb kBlue32          {0x000020};
constexpr Rgb kCyan32          {0x002020};
constexpr Rgb kMagenta32       {0x200020};
constexpr Rgb kOrange32        {0x201000};
constexpr Rgb kYellowGreen32   {0x102000};
constexpr Rgb kRed32           {0x200000};
constexpr Rgb kYellow32        {0x202000};
constexpr Rgb kFlipOrange32    {0x201306};   // 0xFF9933 at brightness 32 / 輝度 32 の 0xFF9933

// Colours at full brightness 255 (the value is the colour itself).
// 輝度 255（フル）の色（値は色そのもの）。
constexpr Rgb kYellowGreenFull {0x80FF00};

// The blink periods of operation_manual.md §3: slow 500 ms on / 500 ms off, fast 100 ms / 100 ms.
// operation_manual.md §3 の点滅周期: 低速は 500 ms 点灯 / 500 ms 消灯、高速は 100 ms / 100 ms。
constexpr uint32_t kSlowHalfPeriodMs = 500;
constexpr uint32_t kFastHalfPeriodMs = 100;

// The colour of a LED that no test has driven yet. It is not a 24-bit colour, so it cannot be mistaken for one.
// どの試験もまだ駆動していない LED の色。24 ビットの色ではないので、色と取り違えない。
constexpr Rgb kNeverSet        {0xFF000000u};

// Boot mute window: the first 89 update() calls are silent and the 90th plays the power-on sound (notify.hpp).
// 起動ミュート窓: 最初の 89 回の update() は無音で、90 回目に起動音を鳴らす（notify.hpp）。
constexpr int kBootWindowUpdates = 90;

// Autotune LED cue lengths in update() calls (notify.cpp playEvent): sweeping 900, finished (ok / fail) 120. The
// overlay is drawn by the updates before the last one: the update that counts the cue down to 0 draws the normal pattern.
// autotune の LED 合図の長さ（update() の回数。notify.cpp の playEvent）: 掃引中 900、終了（成功・失敗）120。
// 合図は最後の 1 回より前の update が描く。0 まで数え終える update は通常のパターンを描く。
constexpr int kAutotuneSweepTicks    = 900;
constexpr int kAutotuneFinishedTicks = 120;

// Time steps. The virtual clock starts late so that the first blink toggle (against last toggle time 0) is due at once.
// 時間刻み。仮想時計は遅く始め、最初の点滅の切り替え（最終切替時刻 0 に対して）がすぐ成立するようにする。
constexpr int64_t  kStartTimeUs     = 10'000'000;   // 10 s
constexpr uint32_t kUpdateStepMs    = 30;           // about the 30 Hz of NotifyTask / NotifyTask の約 30 Hz
constexpr uint32_t kBlinkStepMs     = 100;          // one fast-blink half period per step / 1 刻みで高速点滅の半周期

// Battery voltages [V]: a charged pack, and the unknown reading (power monitor absent or a failed read).
// 電池電圧 [V]: 充電済み、不明の読み（電源モニタが無い、または読み取り失敗）。
constexpr float kHealthyVoltage = 4.0f;
constexpr float kUnknownVoltage = 0.0f;

/// The one sound an event or alert must make (None = no sound at all).
/// イベントやアラートが鳴らすべき唯一の音（None = 何も鳴らさない）。
enum class Tone {
    None, Beep, Start, SchoolChime, Ready, Arm, Disarm, LowBattery, Error, Pairing,
    AutotuneStart, AutotuneOk, AutotuneFail
};

// ---------------------------------------------------------------------------
// Fixture / フィクスチャ（試験ごとの共通の準備）
// ---------------------------------------------------------------------------

/// Notify on top of the two mocked HALs, with the topics reset, a charged battery, a fresh failsafe_status on every
/// update, the craft on the ground in ACRO, and the virtual clock at kStartTimeUs.
/// モックにした 2 つの HAL の上に載せた Notify。トピックは初期化済み、電池は充電済み、failsafe_status は update のたびに更新し、
/// 機体は地上で ACRO、仮想時計は kStartTimeUs。
class NotifyFixture : public ::testing::Test {
protected:
    void SetUp() override
    {
        sf::topics_init();
        sils::compat::set_virtual_time_us(kStartTimeUs);
        // Record what each LED shows: the last colour written to each LED of each strip.
        // 各 LED が何を表示しているかを記録する: 各ストリップの各 LED に最後に書いた色。
        ON_CALL(led_, setColor(_, _, _))
            .WillByDefault(Invoke([this](int gpio, uint8_t index, uint32_t colour) {
                shown_[{gpio, static_cast<int>(index)}] = colour;
            }));
        EXPECT_TRUE(sf::params::get_float("safety.battery.low_v", low_battery_threshold_v_));
        publishVoltage(kHealthyVoltage);
        publishMode(FlightState::IDLE_GROUND, FlightMode::ACRO, ArmBlock::None);
        publishPairing(sf::PairingState::NotPaired);
    }

    static NotifyConfig hardwareConfig()
    {
        NotifyConfig config{};
        config.led_gpio             = kBodyGpio;
        config.led_count            = kBodyCount;
        config.mcu_led_gpio         = kMcuGpio;
        config.mcu_led_count        = kMcuCount;
        config.mcu_led_power_gpio   = kMcuPowerGpio;
        config.buzzer_gpio          = kBuzzerGpio;
        config.buzzer_ledc_channel  = kBuzzerChannel;
        config.buzzer_ledc_timer    = kBuzzerTimer;
        return config;
    }

    /// Notify::init() with the two HALs accepting it (the calls themselves are checked by the init tests).
    /// 2 つの HAL が受け入れる前提での Notify::init()（呼び出しそのものは init の試験が調べる）。
    void initNotify()
    {
        EXPECT_CALL(buzzer_, init(_));
        EXPECT_CALL(buzzer_, loadFromNVS());
        notify_.init(hardwareConfig());
        ::testing::Mock::VerifyAndClearExpectations(&buzzer_);
    }

    // --- inputs published on the topics / トピックに発行する入力 ---

    void publishVoltage(float volts)
    {
        sf::PowerData power{};
        power.voltage = volts;
        sf::sensor_power.publish(power);
    }

    void publishMode(FlightState state, FlightMode mode, ArmBlock arm_block)
    {
        sf::SystemMode system_mode{};
        system_mode.state     = static_cast<uint8_t>(state);
        system_mode.sub_mode  = static_cast<uint8_t>(mode);
        system_mode.armed     = sf::isArmed(state);
        system_mode.arm_block = static_cast<uint8_t>(arm_block);
        system_mode.timestamp = nowUs();
        sf::system_mode.publish(system_mode);
    }

    void publishPairing(sf::PairingState state)
    {
        sf::PairingStatus status{};
        status.state     = static_cast<uint8_t>(state);
        status.timestamp = nowUs();
        sf::pairing_state.publish(status);
    }

    /// failsafe_status as Failsafe publishes it: the ToF-silence level, stamped with the current time.
    /// Failsafe が発行するとおりの failsafe_status: ToF 出力停止の水準に現在時刻を付ける。
    void publishFailsafe(bool tof_silent)
    {
        sf::FailsafeStatus status{};
        status.tof_silent = tof_silent;
        status.tof_reason = static_cast<uint8_t>(tof_silent ? sf::ToFSilenceReason::NoSample
                                                            : sf::ToFSilenceReason::None);
        status.timestamp  = nowUs();
        sf::failsafe_status.publish(status);
    }

    void publishNotifyEvent(NotifyEvent event)
    {
        sf::NotifyCommand command{};
        command.event     = static_cast<uint8_t>(event);
        command.timestamp = nowUs();
        sf::notify_command.publish(command);
    }

    void publishUiCommand(UiCmd command, uint8_t value = 0, uint8_t r = 0, uint8_t g = 0, uint8_t b = 0)
    {
        sf::UiCommand ui{};
        ui.command   = static_cast<uint8_t>(command);
        ui.value     = value;
        ui.r         = r;
        ui.g         = g;
        ui.b         = b;
        ui.timestamp = nowUs();
        sf::ui_command.publish(ui);
    }

    // --- the clock and the update cycle / 時計と update の周期 ---

    static uint32_t nowUs() { return static_cast<uint32_t>(esp_timer_get_time()); }
    static void advanceMs(uint32_t milliseconds)
    {
        sils::compat::advance_virtual_time_us(static_cast<int64_t>(milliseconds) * 1000);
    }
    static void setTimeMs(int64_t milliseconds)
    {
        sils::compat::set_virtual_time_us(milliseconds * 1000);
    }

    /// One NotifyTask cycle now, with a fresh failsafe_status carrying the current ToF-silence level.
    /// 今の NotifyTask の 1 周期。現在の ToF 出力停止の水準を載せた新しい failsafe_status を伴う。
    void updateNow()
    {
        publishFailsafe(tof_silent_);
        notify_.update();
    }

    /// Move the clock forward by `milliseconds`, then run one cycle.
    /// 時計を `milliseconds` 進めてから 1 周期を実行する。
    void updateAfterMs(uint32_t milliseconds)
    {
        advanceMs(milliseconds);
        updateNow();
    }

    /// Run `count` cycles of kUpdateStepMs each.
    /// kUpdateStepMs ずつの `count` 周期を実行する。
    void runUpdates(int count)
    {
        for (int i = 0; i < count; ++i) {
            updateNow();
            advanceMs(kUpdateStepMs);
        }
    }

    // --- what the LEDs show / LED の表示 ---

    /// The colour of a strip; every LED of the strip must show the same colour (kNeverSet if never driven).
    /// ストリップの色。ストリップのすべての LED が同じ色でなければならない（未駆動なら kNeverSet）。
    Rgb stripColour(int gpio, int led_count)
    {
        Rgb first = kNeverSet;
        for (int index = 0; index < led_count; ++index) {
            const auto found = shown_.find({gpio, index});
            const Rgb colour = (found == shown_.end()) ? kNeverSet : Rgb{found->second};
            if (index == 0) {
                first = colour;
            }
            EXPECT_EQ(colour, first) << "LED " << index << " of strip GPIO" << gpio << " differs from LED 0";
        }
        return first;
    }
    Rgb bodyColour() { return stripColour(kBodyGpio, kBodyCount); }
    Rgb mcuColour() { return stripColour(kMcuGpio, kMcuCount); }

    // --- expectations on the buzzer / ブザーへの期待 ---

    /// Expect exactly one call of the sound for `tone`; every other buzzer call fails the test (StrictMock).
    /// `tone` の音の呼び出しをちょうど 1 回期待する。ほかのブザーの呼び出しは試験を失敗にする（StrictMock）。
    void expectOnly(Tone tone)
    {
        switch (tone) {
            case Tone::None:          break;
            case Tone::Beep:          EXPECT_CALL(buzzer_, beep()).Times(1); break;
            case Tone::Start:         EXPECT_CALL(buzzer_, startTone()).Times(1); break;
            case Tone::SchoolChime:   EXPECT_CALL(buzzer_, schoolChimeTone()).Times(1); break;
            case Tone::Ready:         EXPECT_CALL(buzzer_, readyTone()).Times(1); break;
            case Tone::Arm:           EXPECT_CALL(buzzer_, armTone()).Times(1); break;
            case Tone::Disarm:        EXPECT_CALL(buzzer_, disarmTone()).Times(1); break;
            case Tone::LowBattery:    EXPECT_CALL(buzzer_, lowBatteryWarning()).Times(1); break;
            case Tone::Error:         EXPECT_CALL(buzzer_, errorTone()).Times(1); break;
            case Tone::Pairing:       EXPECT_CALL(buzzer_, pairingTone()).Times(1); break;
            case Tone::AutotuneStart: EXPECT_CALL(buzzer_, autotuneStartTone()).Times(1); break;
            case Tone::AutotuneOk:    EXPECT_CALL(buzzer_, autotuneOkTone()).Times(1); break;
            case Tone::AutotuneFail:  EXPECT_CALL(buzzer_, autotuneFailTone()).Times(1); break;
        }
    }

    StrictMock<BuzzerMock> buzzer_;
    NiceMock<LedMock> led_;
    ScopedBuzzerMock installed_buzzer_{buzzer_};
    ScopedLedMock installed_led_{led_};
    Notify notify_;
    bool  tof_silent_ = false;                 // the level updateNow() publishes / updateNow() が発行する水準
    float low_battery_threshold_v_ = 0.0f;     // safety.battery.low_v, read from the parameter table / パラメータ表から読む
    std::map<std::pair<int, int>, uint32_t> shown_;
};

/// Notify initialized and past the boot mute window (the power-on sound has been played), so events make sounds.
/// 初期化済みで、起動ミュート窓を過ぎた（起動音は鳴らし済み）Notify。イベントは音を鳴らす。
class NotifyAfterBoot : public NotifyFixture {
protected:
    void SetUp() override
    {
        NotifyFixture::SetUp();
        initNotify();
        EXPECT_CALL(buzzer_, startTone()).Times(1);
        runUpdates(kBootWindowUpdates);
        ::testing::Mock::VerifyAndClearExpectations(&buzzer_);
    }
};

/// Notify initialized, with the LEDs fresh (no update yet). Used by the LED tests, which stay inside the mute window
/// (fewer than 90 updates), so any sound fails the test.
/// 初期化済みで LED が未駆動の（update をまだしていない）Notify。LED の試験が使う。試験は起動ミュート窓の中
/// （update が 90 回未満）にとどまるので、どんな音も試験を失敗にする。
class NotifyLed : public NotifyFixture {
protected:
    void SetUp() override
    {
        NotifyFixture::SetUp();
        initNotify();
    }
};

}  // namespace

// ---------------------------------------------------------------------------
// Init / 初期化
// ---------------------------------------------------------------------------

/// init() configures the body strip and the MCU strip separately from NotifyConfig, so that the two LED channels
/// (flight mode / system state) really drive different pins.
/// init() は NotifyConfig から本体のストリップと MCU のストリップを別々に設定する。2 つの LED チャネル
/// （飛行モード・システム状態）が確実に別のピンを駆動するため。
/// The MCU LED also gets the pin that switches its supply on: without it the LED of a StampS3A stays dark.
/// MCU LED には電源を入れるピンも渡す。渡さないと StampS3A の LED はつかない。
TEST_F(NotifyFixture, InitConfiguresTheBodyAndMcuLedsFromTheConfig)
{
    EXPECT_CALL(led_, init(AllOf(Field(&LED::Config::gpio, kBodyGpio), Field(&LED::Config::num_leds, kBodyCount),
                                 Field(&LED::Config::power_gpio, kNoPowerGpio))))
        .Times(1);
    EXPECT_CALL(led_, init(AllOf(Field(&LED::Config::gpio, kMcuGpio), Field(&LED::Config::num_leds, kMcuCount),
                                 Field(&LED::Config::power_gpio, kMcuPowerGpio))))
        .Times(1);
    EXPECT_CALL(buzzer_, init(_));
    EXPECT_CALL(buzzer_, loadFromNVS());
    notify_.init(hardwareConfig());
}

/// init() gives the buzzer HAL its pin, LEDC channel and LEDC timer, and restores the saved mute setting once. It
/// plays nothing: the power-on sound is deferred to the end of the boot mute window.
/// init() はブザーの HAL にピン・LEDC のチャンネル・LEDC のタイマを渡し、保存されたミュート設定を 1 回復元する。
/// 何も鳴らさない: 起動音は起動ミュート窓の終わりまで遅らせる。
TEST_F(NotifyFixture, InitConfiguresTheBuzzerAndRestoresTheMuteSettingOnce)
{
    EXPECT_CALL(buzzer_, init(AllOf(Field(&Buzzer::Config::gpio, kBuzzerGpio),
                                    Field(&Buzzer::Config::ledc_channel, kBuzzerChannel),
                                    Field(&Buzzer::Config::ledc_timer, kBuzzerTimer))))
        .Times(1);
    EXPECT_CALL(buzzer_, loadFromNVS()).Times(1);
    notify_.init(hardwareConfig());
}

// ---------------------------------------------------------------------------
// Boot mute window / 起動ミュート窓
// ---------------------------------------------------------------------------

/// esptool enters download mode 1-2 s after the reset, and a tone that is playing then drones through the whole write.
/// So the first 89 updates are silent, and an event that arrives in the window is dropped (not played later).
/// esptool はリセットの 1〜2 秒後にダウンロードモードに入り、そのとき鳴っている音は書き込みの間ずっと鳴り続ける。
/// そのため最初の 89 回の update は無音で、窓の中に届いたイベントは捨てる（あとで鳴らさない）。
TEST_F(NotifyFixture, NothingPlaysInTheFirst89Updates)
{
    initNotify();
    publishNotifyEvent(NotifyEvent::ArmTone);   // arrives inside the window / 窓の中に届く
    runUpdates(kBootWindowUpdates - 1);         // the buzzer is a StrictMock: any sound fails / 音が鳴れば失敗
}

/// The direct entry points are muted in the window too: playEvent() and playTone() drop their sound at update 89,
/// and play at update 90 (the boundary of the window).
/// 直接の入口も窓の中では無音: playEvent() と playTone() は 89 回目の update の後では音を捨て、90 回目の後に鳴らす。
TEST_F(NotifyFixture, DirectEventsAndAlertsAreDroppedUntilTheWindowEnds)
{
    initNotify();
    runUpdates(kBootWindowUpdates - 1);
    notify_.playEvent(NotifyEvent::ArmTone);       // dropped: 89 updates done / 捨てる: 89 回済み
    notify_.playTone(AlertType::LOW_BATTERY);      // dropped / 捨てる

    EXPECT_CALL(buzzer_, startTone()).Times(1);    // the 90th update ends the window / 90 回目で窓が終わる
    runUpdates(1);
    ::testing::Mock::VerifyAndClearExpectations(&buzzer_);

    EXPECT_CALL(buzzer_, armTone()).Times(1);      // now the same call plays / 今度は同じ呼び出しが鳴る
    notify_.playEvent(NotifyEvent::ArmTone);
}

/// The 90th update plays the power-on sound exactly once; later updates play nothing more.
/// 90 回目の update が起動音をちょうど 1 回鳴らす。その後の update は何も鳴らさない。
TEST_F(NotifyFixture, TheNinetiethUpdatePlaysTheStartToneOnce)
{
    initNotify();
    runUpdates(kBootWindowUpdates - 1);
    EXPECT_CALL(buzzer_, startTone()).Times(1);
    runUpdates(1);
    runUpdates(kBootWindowUpdates);   // no second chime / 2 回目の起動音は無い
}

/// Boot melody 1 (workshop) selects the school chime instead of the standard start tone. The selection arrives in
/// ui_command before the first update, as the workshop firmware publishes it.
/// 起動音 1（workshop）は標準の起動音の代わりに授業チャイムを選ぶ。選択は、workshop ファームの発行どおり、
/// 最初の update の前に ui_command で届く。
TEST_F(NotifyFixture, BootMelodyOneSelectsTheSchoolChime)
{
    initNotify();
    publishUiCommand(UiCmd::BootMelody, 1);
    runUpdates(kBootWindowUpdates - 1);
    EXPECT_CALL(buzzer_, schoolChimeTone()).Times(1);
    runUpdates(1);
}

// ---------------------------------------------------------------------------
// Event -> sound / イベント → 音
// ---------------------------------------------------------------------------

struct EventTone {
    const char* name;
    NotifyEvent event;
    Tone        tone;
};

class NotifyEventSound : public NotifyAfterBoot, public ::testing::WithParamInterface<EventTone> {};

/// Each notify event calls exactly one buzzer method. The three rejection / warning events share errorTone.
/// どの通知イベントも、ブザーのメソッドをちょうど 1 つ呼ぶ。拒否・警告の 3 つのイベントは errorTone を共有する。
TEST_P(NotifyEventSound, PlaysExactlyTheMappedSound)
{
    expectOnly(GetParam().tone);
    notify_.playEvent(GetParam().event);
}

/// The same mapping through the real path: the event arrives on notify_command and update() plays it.
/// 実際の経路でも同じ対応になる: イベントは notify_command に届き、update() が鳴らす。
TEST_P(NotifyEventSound, QueuedEventPlaysTheSameSoundOnUpdate)
{
    expectOnly(GetParam().tone);
    publishNotifyEvent(GetParam().event);
    updateNow();
}

INSTANTIATE_TEST_SUITE_P(
    EveryEvent, NotifyEventSound,
    ::testing::Values(
        EventTone{"None", NotifyEvent::None, Tone::None},
        EventTone{"ArmTone", NotifyEvent::ArmTone, Tone::Arm},
        EventTone{"DisarmTone", NotifyEvent::DisarmTone, Tone::Disarm},
        EventTone{"LowBattery", NotifyEvent::LowBattery, Tone::LowBattery},
        EventTone{"Calibrating", NotifyEvent::Calibrating, Tone::Beep},
        EventTone{"Ready", NotifyEvent::Ready, Tone::Ready},
        EventTone{"PairingMode", NotifyEvent::PairingMode, Tone::Pairing},
        EventTone{"AutotuneStart", NotifyEvent::AutotuneStart, Tone::AutotuneStart},
        EventTone{"AutotuneOk", NotifyEvent::AutotuneOk, Tone::AutotuneOk},
        EventTone{"AutotuneFail", NotifyEvent::AutotuneFail, Tone::AutotuneFail},
        EventTone{"ArmRejected", NotifyEvent::ArmRejected, Tone::Error},
        EventTone{"FlipRejected", NotifyEvent::FlipRejected, Tone::Error},
        EventTone{"TofSilentWarn", NotifyEvent::TofSilentWarn, Tone::Error}),
    [](const ::testing::TestParamInfo<EventTone>& info) { return std::string(info.param.name); });

struct AlertTone {
    const char* name;
    AlertType   alert;
    Tone        tone;
};

class NotifyAlertSound : public NotifyAfterBoot, public ::testing::WithParamInterface<AlertTone> {};

/// playTone(AlertType): the battery alerts play the low-battery warning, the failure alerts play the error tone, and
/// NONE plays nothing. TOF_SILENT is also silent here: its warning arrives as NotifyEvent::TofSilentWarn instead.
/// playTone(AlertType): 電池のアラートは低電圧警告、故障のアラートはエラー音、NONE は何も鳴らさない。TOF_SILENT も
/// ここでは無音: その警告は代わりに NotifyEvent::TofSilentWarn で届く。
TEST_P(NotifyAlertSound, PlaysExactlyTheMappedSound)
{
    expectOnly(GetParam().tone);
    notify_.playTone(GetParam().alert);
}

INSTANTIATE_TEST_SUITE_P(
    EveryAlert, NotifyAlertSound,
    ::testing::Values(
        AlertTone{"NONE", AlertType::NONE, Tone::None},
        AlertTone{"COMM_LOST", AlertType::COMM_LOST, Tone::Error},
        AlertTone{"IMPACT", AlertType::IMPACT, Tone::Error},
        AlertTone{"LOW_BATTERY", AlertType::LOW_BATTERY, Tone::LowBattery},
        AlertTone{"USB_POWER", AlertType::USB_POWER, Tone::LowBattery},
        AlertTone{"ESKF_DIVERGED", AlertType::ESKF_DIVERGED, Tone::Error},
        AlertTone{"GYRO_ANOMALY", AlertType::GYRO_ANOMALY, Tone::Error},
        AlertTone{"TOF_SILENT", AlertType::TOF_SILENT, Tone::None}),
    [](const ::testing::TestParamInfo<AlertTone>& info) { return std::string(info.param.name); });

// ---------------------------------------------------------------------------
// LED: low battery beats everything / LED: 低電圧はすべてに優先する
// ---------------------------------------------------------------------------

/// Armed, ToF silent and pairing at the same time, with the voltage exactly AT the threshold (the comparison is
/// inclusive): the MCU LED shows cyan, the body LED shows cyan. Neither shows the ToF yellow or the pairing blue.
/// ARM 中・ToF 出力停止・ペアリング中が同時で、電圧がちょうど閾値（比較は閾値を含む）: MCU LED はシアン、
/// 本体 LED もシアン。ToF の黄もペアリングの青も出ない。
TEST_F(NotifyLed, LowBatteryAtTheThresholdBeatsToFSilentAndPairing)
{
    publishVoltage(low_battery_threshold_v_);
    publishMode(FlightState::FLYING, FlightMode::ACRO, ArmBlock::None);
    publishPairing(sf::PairingState::Pairing);
    tof_silent_ = true;

    updateNow();

    EXPECT_EQ(mcuColour(), kCyan32);
    EXPECT_EQ(bodyColour(), kCyan32);
}

/// A voltage just above the threshold is not low: the same situation shows the ToF-silent yellow instead.
/// 閾値のすぐ上の電圧は低電圧ではない: 同じ状況は、代わりに ToF 出力停止の黄を出す。
TEST_F(NotifyLed, VoltageJustAboveTheThresholdIsNotLowBattery)
{
    publishVoltage(std::nextafter(low_battery_threshold_v_, kHealthyVoltage));
    publishMode(FlightState::FLYING, FlightMode::ACRO, ArmBlock::None);
    tof_silent_ = true;

    updateNow();

    EXPECT_EQ(mcuColour(), kYellow32);
    EXPECT_EQ(bodyColour(), kYellow32);
}

/// A reading of 0.0 V means "unknown" (power monitor absent, or the read failed), not an empty battery: no cyan.
/// 0.0 V の読みは「不明」（電源モニタ無し、または読み取り失敗）で、空の電池ではない: シアンにしない。
TEST_F(NotifyLed, UnknownVoltageDoesNotShowLowBattery)
{
    publishVoltage(kUnknownVoltage);
    publishMode(FlightState::IDLE_GROUND, FlightMode::ACRO, ArmBlock::None);

    updateNow();

    EXPECT_EQ(mcuColour(), kGreen32);   // IDLE_GROUND: green solid / 緑の常灯
    EXPECT_EQ(bodyColour(), kBlue32);   // ACRO on the ground: blue solid / 地上の ACRO: 青の常灯
}

/// The MCU LED blinks the low-battery cyan slowly (500 ms / 500 ms) and the body LED blinks it fast (100 ms / 100 ms):
/// the body LED is what the pilot watches in flight, so it has to be the more urgent one. Checked just before and
/// just at each toggle time.
/// MCU LED は低電圧のシアンを低速（500 ms / 500 ms）で、本体 LED は高速（100 ms / 100 ms）で点滅させる。飛行中に操縦者が
/// 見るのは本体 LED なので、そちらを切迫した表示にする。各切り替え時刻の直前と直後で確かめる。
TEST_F(NotifyLed, LowBatteryBlinksSlowOnTheMcuAndFastOnTheBody)
{
    publishVoltage(low_battery_threshold_v_);
    updateNow();                                  // t0: both come on / 両方点く
    EXPECT_EQ(mcuColour(), kCyan32);
    EXPECT_EQ(bodyColour(), kCyan32);

    advanceMs(kFastHalfPeriodMs - 1);
    updateNow();
    EXPECT_EQ(bodyColour(), kCyan32);             // 99 ms: not yet / まだ
    advanceMs(1);
    updateNow();
    EXPECT_EQ(bodyColour(), kOff);                // 100 ms: the fast half period is over / 高速の半周期が終わる
    EXPECT_EQ(mcuColour(), kCyan32);              // the MCU LED is still in its 500 ms / MCU はまだ 500 ms の中

    advanceMs(kSlowHalfPeriodMs - kFastHalfPeriodMs - 1);
    updateNow();
    EXPECT_EQ(mcuColour(), kCyan32);              // 499 ms
    advanceMs(1);
    updateNow();
    EXPECT_EQ(mcuColour(), kOff);                 // 500 ms: the slow half period is over / 低速の半周期が終わる
}

// ---------------------------------------------------------------------------
// LED: ToF silent while armed / LED: ARM 中の ToF 出力停止
// ---------------------------------------------------------------------------

/// Every armed state with the ToF silent shows yellow fast blink on BOTH LEDs (yellow is a hue nothing else uses).
/// ToF が出力停止の ARM 中のどの状態も、両方の LED に黄の高速点滅を出す（黄は他のどの表示にも使われない色相）。
TEST_F(NotifyLed, ToFSilentWhileArmedShowsYellowOnBothLeds)
{
    tof_silent_ = true;
    for (const FlightState state : {FlightState::ARMED_GROUND, FlightState::TAKEOFF, FlightState::FLYING,
                                    FlightState::LANDING, FlightState::FLIP}) {
        SCOPED_TRACE(static_cast<int>(state));
        publishMode(state, FlightMode::ACRO, ArmBlock::None);
        // A fast blink toggles every 100 ms, so one of two cycles that far apart shows the colour and the other is dark.
        // 高速点滅は 100 ms ごとに切り替わるので、それだけ離れた 2 周期のうち一方が色、他方が消灯になる。
        updateAfterMs(kBlinkStepMs);
        const Rgb mcu_first  = mcuColour();
        const Rgb body_first = bodyColour();
        updateAfterMs(kBlinkStepMs);
        EXPECT_TRUE((mcu_first == kYellow32 && mcuColour() == kOff) || (mcu_first == kOff && mcuColour() == kYellow32));
        EXPECT_TRUE((body_first == kYellow32 && bodyColour() == kOff) ||
                    (body_first == kOff && bodyColour() == kYellow32));
    }
}

/// The yellow blink is the FAST pattern (100 ms / 100 ms) on both LEDs, and it beats the pairing blue.
/// 黄の点滅は高速のパターン（100 ms / 100 ms）で、両方の LED に出る。ペアリングの青にも優先する。
TEST_F(NotifyLed, ToFSilentYellowBlinksFastAndBeatsPairing)
{
    tof_silent_ = true;
    publishMode(FlightState::FLYING, FlightMode::ACRO, ArmBlock::None);
    publishPairing(sf::PairingState::Pairing);

    updateNow();
    EXPECT_EQ(mcuColour(), kYellow32);
    EXPECT_EQ(bodyColour(), kYellow32);

    advanceMs(kFastHalfPeriodMs - 1);
    updateNow();
    EXPECT_EQ(mcuColour(), kYellow32);   // 99 ms
    EXPECT_EQ(bodyColour(), kYellow32);
    advanceMs(1);
    updateNow();
    EXPECT_EQ(mcuColour(), kOff);        // 100 ms
    EXPECT_EQ(bodyColour(), kOff);
}

/// failsafe_status is a level topic that stops being refreshed if Failsafe stops. A status that has not been refreshed
/// for 1 s reads as "ToF silent", so the warning appears instead of the normal pattern. A fresh status with tof_silent
/// false shows no yellow.
/// failsafe_status は水準のトピックで、Failsafe が止まると更新されなくなる。1 秒更新されない状態は「ToF 出力停止」と
/// 読むので、通常の表示のままにならず警告が出る。tof_silent が偽の新しい状態では黄は出ない。
TEST_F(NotifyLed, AStaleFailsafeStatusReadsAsToFSilentWhileArmed)
{
    publishMode(FlightState::FLYING, FlightMode::ACRO, ArmBlock::None);

    updateNow();                                   // fresh and not silent / 新しく、出力停止ではない
    EXPECT_EQ(mcuColour(), kGreen32);              // FLYING: green solid / 緑の常灯

    advanceMs(sf::limits::kFailsafeStatusStaleUs / 1000 + kBlinkStepMs);
    notify_.update();                              // the status was not refreshed / 状態は更新されていない
    const Rgb mcu_first  = mcuColour();
    const Rgb body_first = bodyColour();
    advanceMs(kBlinkStepMs);
    notify_.update();
    // The yellow fast blink: one of two cycles 100 ms apart shows yellow, the other is dark.
    // 黄の高速点滅: 100 ms 離れた 2 周期のうち一方が黄、他方が消灯。
    EXPECT_TRUE((mcu_first == kYellow32 && mcuColour() == kOff) || (mcu_first == kOff && mcuColour() == kYellow32));
    EXPECT_TRUE((body_first == kYellow32 && bodyColour() == kOff) || (body_first == kOff && bodyColour() == kYellow32));
}

/// A failsafe_status that was never published reads as silent too (stamp 0 = never published).
/// 一度も発行されない failsafe_status も出力停止と読む（時刻印 0 = 未発行）。
TEST_F(NotifyLed, ANeverPublishedFailsafeStatusReadsAsToFSilentWhileArmed)
{
    publishMode(FlightState::ARMED_GROUND, FlightMode::ACRO, ArmBlock::None);

    notify_.update();   // no publishFailsafe() / 発行しない
    EXPECT_EQ(mcuColour(), kYellow32);   // the first toggle of a fresh strip turns it on / 未駆動のストリップの最初の切り替えは点灯
    EXPECT_EQ(bodyColour(), kYellow32);
}

/// On the ground the armed-with-ToF-silent rule does not apply (ARM is refused there instead, through the ARM-block
/// overlay): IDLE_GROUND and IDLE_HELD with a silent ToF show their ordinary colours.
/// 地上では「ARM 中の ToF 出力停止」の規則は当てはまらない（そこでは代わりに ARM 阻害オーバーレイで ARM を拒否する）:
/// ToF が出力停止の IDLE_GROUND と IDLE_HELD は、通常の色を出す。
TEST_F(NotifyLed, ToFSilentOnTheGroundIsNotShownByTheArmedRule)
{
    tof_silent_ = true;
    publishMode(FlightState::IDLE_GROUND, FlightMode::ACRO, ArmBlock::None);
    updateNow();
    EXPECT_EQ(mcuColour(), kGreen32);
    EXPECT_EQ(bodyColour(), kBlue32);
}

// ---------------------------------------------------------------------------
// LED: the MCU LED (system state) priority / LED: MCU LED（システム状態）の優先度
// ---------------------------------------------------------------------------

/// Pairing (blue fast blink) beats an ARM-block overlay and the state table.
/// ペアリング中（青の高速点滅）は、ARM 阻害オーバーレイにも状態テーブルにも優先する。
TEST_F(NotifyLed, PairingBeatsTheArmBlockOverlay)
{
    publishMode(FlightState::IDLE_GROUND, FlightMode::ACRO, ArmBlock::TiltMismatch);
    publishPairing(sf::PairingState::Pairing);
    updateNow();
    EXPECT_EQ(mcuColour(), kBlue32);
}

/// Only the Pairing state makes the blue: a bound or never-paired craft shows its state colour.
/// 青にするのは Pairing の状態だけ。ペア済み・未ペアの機体は状態の色を出す。
TEST_F(NotifyLed, PairedAndNotPairedShowTheStateColour)
{
    publishPairing(sf::PairingState::Paired);
    updateNow();
    EXPECT_EQ(mcuColour(), kGreen32);   // IDLE_GROUND
}

struct ArmBlockLed {
    const char* name;
    ArmBlock    block;
    Rgb         colour;   // the MCU colour on IDLE_GROUND / IDLE_GROUND での MCU の色
};

class NotifyArmBlockLed : public NotifyLed, public ::testing::WithParamInterface<ArmBlockLed> {};

/// On IDLE_GROUND the published ARM-block reason picks the MCU colour: tilt red, calibration / tilt check pending /
/// bench re-level magenta, ToF silent yellow. Reasons shown elsewhere (pairing, battery) and "none" fall through to
/// the state table (green).
/// IDLE_GROUND では、発行済みの ARM 阻害の理由が MCU の色を決める: 傾きは赤、校正・傾き判定待ち・ベンチ再水平化は
/// マゼンタ、ToF 出力停止は黄。別の場所で表示する理由（ペアリング・電池）と「なし」は状態テーブル（緑）で決まる。
TEST_P(NotifyArmBlockLed, SelectsTheMcuColourOnTheGround)
{
    publishMode(FlightState::IDLE_GROUND, FlightMode::ACRO, GetParam().block);
    updateNow();
    EXPECT_EQ(mcuColour(), GetParam().colour);
}

INSTANTIATE_TEST_SUITE_P(
    EveryReason, NotifyArmBlockLed,
    ::testing::Values(
        ArmBlockLed{"None", ArmBlock::None, kGreen32},
        ArmBlockLed{"Pairing", ArmBlock::Pairing, kGreen32},
        ArmBlockLed{"Battery", ArmBlock::Battery, kGreen32},
        ArmBlockLed{"Calibrating", ArmBlock::Calibrating, kMagenta32},
        ArmBlockLed{"BenchRelevel", ArmBlock::BenchRelevel, kMagenta32},
        ArmBlockLed{"TiltPending", ArmBlock::TiltPending, kMagenta32},
        ArmBlockLed{"TiltMismatch", ArmBlock::TiltMismatch, kRed32},
        ArmBlockLed{"TofSilent", ArmBlock::TofSilent, kYellow32}),
    [](const ::testing::TestParamInfo<ArmBlockLed>& info) { return std::string(info.param.name); });

/// The overlay applies only on IDLE_GROUND: the same published reasons in other states leave the state table colour.
/// オーバーレイは IDLE_GROUND だけに効く: ほかの状態で同じ理由が発行されていても、状態テーブルの色のままになる。
TEST_F(NotifyLed, ArmBlockOverlayAppliesOnlyOnIdleGround)
{
    publishMode(FlightState::IDLE_HELD, FlightMode::ACRO, ArmBlock::TiltMismatch);
    updateNow();
    EXPECT_EQ(mcuColour(), kCyan32);   // IDLE_HELD: cyan fast blink / シアンの高速点滅

    publishMode(FlightState::FLYING, FlightMode::ACRO, ArmBlock::Calibrating);
    updateAfterMs(kBlinkStepMs);
    EXPECT_EQ(mcuColour(), kGreen32);  // FLYING: green solid / 緑の常灯
}

struct StateLed {
    const char*  name;
    FlightState  state;
    Rgb          colour;
    uint32_t     half_period_ms;   // 0 = solid / 0 = 常灯
};

class NotifyStateLed : public NotifyLed, public ::testing::WithParamInterface<StateLed> {};

/// The state table of the MCU LED (operation_manual.md §3): colour and blink speed of each flight state. Solid
/// patterns show the same colour a long time later; blinking ones go dark exactly at their half period.
/// MCU LED の状態テーブル（operation_manual.md §3）: 各飛行状態の色と点滅の速さ。常灯は長い時間が経っても同じ色、
/// 点滅は半周期ちょうどで消える。
TEST_P(NotifyStateLed, ShowsTheTableColourAndBlinkSpeed)
{
    publishMode(GetParam().state, FlightMode::ACRO, ArmBlock::None);
    updateNow();
    EXPECT_EQ(mcuColour(), GetParam().colour);

    if (GetParam().half_period_ms == 0) {
        advanceMs(kSlowHalfPeriodMs * 3);
        updateNow();
        EXPECT_EQ(mcuColour(), GetParam().colour);   // solid / 常灯
        return;
    }
    advanceMs(GetParam().half_period_ms - 1);
    updateNow();
    EXPECT_EQ(mcuColour(), GetParam().colour);       // just before the half period / 半周期の直前
    advanceMs(1);
    updateNow();
    EXPECT_EQ(mcuColour(), kOff);                    // the half period is over / 半周期が終わる
}

INSTANTIATE_TEST_SUITE_P(
    EveryState, NotifyStateLed,
    ::testing::Values(
        StateLed{"INIT", FlightState::INIT, kWhite32, 0},
        StateLed{"IDLE_GROUND", FlightState::IDLE_GROUND, kGreen32, 0},
        StateLed{"IDLE_HELD", FlightState::IDLE_HELD, kCyan32, kFastHalfPeriodMs},
        StateLed{"ARMED_GROUND", FlightState::ARMED_GROUND, kGreen32, kSlowHalfPeriodMs},
        StateLed{"TAKEOFF", FlightState::TAKEOFF, kWhite32, kFastHalfPeriodMs},
        StateLed{"FLYING", FlightState::FLYING, kGreen32, 0},
        StateLed{"LANDING", FlightState::LANDING, kOrange32, kSlowHalfPeriodMs},
        StateLed{"FLIP", FlightState::FLIP, kFlipOrange32, kFastHalfPeriodMs}),
    [](const ::testing::TestParamInfo<StateLed>& info) { return std::string(info.param.name); });

// ---------------------------------------------------------------------------
// LED: the body LED (flight mode) / LED: 本体 LED（飛行モード）
// ---------------------------------------------------------------------------

struct ModeLed {
    const char* name;
    FlightMode  mode;
    Rgb         colour;
};

class NotifyModeLed : public NotifyLed, public ::testing::WithParamInterface<ModeLed> {};

/// The body LED shows the active flight mode: ACRO blue, STABILIZE yellow-green, ALT_HOLD orange, POS_HOLD magenta.
/// On the ground the light is solid.
/// 本体 LED は実際の飛行モードを表示する: ACRO は青、STABILIZE は黄緑、ALT_HOLD はオレンジ、POS_HOLD はマゼンタ。
/// 地上では常灯。
TEST_P(NotifyModeLed, ShowsTheModeColourSolidOnTheGround)
{
    publishMode(FlightState::IDLE_GROUND, GetParam().mode, ArmBlock::None);
    updateNow();
    EXPECT_EQ(bodyColour(), GetParam().colour);

    advanceMs(kSlowHalfPeriodMs * 3);
    updateNow();
    EXPECT_EQ(bodyColour(), GetParam().colour);   // solid / 常灯
}

/// In the air the same colour blinks slowly (500 ms / 500 ms): dark exactly at 500 ms, on again at 1000 ms.
/// 空中では同じ色が低速で点滅する（500 ms / 500 ms）: ちょうど 500 ms で消え、1000 ms でまた点く。
TEST_P(NotifyModeLed, BlinksSlowlyInTheAir)
{
    publishMode(FlightState::FLYING, GetParam().mode, ArmBlock::None);
    updateNow();
    EXPECT_EQ(bodyColour(), GetParam().colour);

    advanceMs(kSlowHalfPeriodMs - 1);
    updateNow();
    EXPECT_EQ(bodyColour(), GetParam().colour);   // 499 ms
    advanceMs(1);
    updateNow();
    EXPECT_EQ(bodyColour(), kOff);                // 500 ms
    advanceMs(kSlowHalfPeriodMs - 1);
    updateNow();
    EXPECT_EQ(bodyColour(), kOff);                // 999 ms
    advanceMs(1);
    updateNow();
    EXPECT_EQ(bodyColour(), GetParam().colour);   // 1000 ms
}

INSTANTIATE_TEST_SUITE_P(
    EveryMode, NotifyModeLed,
    ::testing::Values(
        ModeLed{"ACRO", FlightMode::ACRO, kBlue32},
        ModeLed{"STABILIZE", FlightMode::STABILIZE, kYellowGreen32},
        ModeLed{"ALT_HOLD", FlightMode::ALT_HOLD, kOrange32},
        ModeLed{"POS_HOLD", FlightMode::POS_HOLD, kMagenta32}),
    [](const ::testing::TestParamInfo<ModeLed>& info) { return std::string(info.param.name); });

/// The ground / air split follows the flight state: IDLE_HELD and ARMED_GROUND are still "ground" (solid); TAKEOFF,
/// LANDING and FLIP are "air" (slow blink). INIT shows white solid until the system is up.
/// 地上と空中の区別は飛行状態に従う: IDLE_HELD と ARMED_GROUND はまだ「地上」（常灯）。TAKEOFF・LANDING・FLIP は
/// 「空中」（低速点滅）。INIT はシステムが立ち上がるまで白の常灯。
TEST_F(NotifyLed, BodyLedSolidStatesAndBlinkingStates)
{
    publishMode(FlightState::INIT, FlightMode::ALT_HOLD, ArmBlock::None);
    updateNow();
    EXPECT_EQ(bodyColour(), kWhite32);   // not the mode colour yet / まだモード色ではない

    publishMode(FlightState::ARMED_GROUND, FlightMode::ALT_HOLD, ArmBlock::None);
    updateAfterMs(kSlowHalfPeriodMs);
    EXPECT_EQ(bodyColour(), kOrange32);
    updateAfterMs(kSlowHalfPeriodMs);
    EXPECT_EQ(bodyColour(), kOrange32);  // armed on the ground: still solid / ARM 中の地上でも常灯

    publishMode(FlightState::IDLE_HELD, FlightMode::ALT_HOLD, ArmBlock::None);
    updateAfterMs(kSlowHalfPeriodMs);
    EXPECT_EQ(bodyColour(), kOrange32);  // held in the hand: solid / 手持ち: 常灯

    for (const FlightState state : {FlightState::TAKEOFF, FlightState::LANDING, FlightState::FLIP}) {
        SCOPED_TRACE(static_cast<int>(state));
        publishMode(state, FlightMode::ALT_HOLD, ArmBlock::None);
        // Two cycles one half period apart: a blinking light shows the colour in one of them and dark in the other.
        // 半周期だけ離れた 2 周期: 点滅する灯りは、一方で色、他方で消灯になる。
        updateAfterMs(kSlowHalfPeriodMs);
        const Rgb first = bodyColour();
        updateAfterMs(kSlowHalfPeriodMs);
        const Rgb second = bodyColour();
        EXPECT_TRUE((first == kOrange32 && second == kOff) || (first == kOff && second == kOrange32))
            << "blink expected";
    }
}

/// A mode value outside the four known modes falls back to green, so a corrupted sub_mode is still visible.
/// 4 つの既知のモードの範囲外の値は緑の表示になる。壊れた sub_mode も表示される。
TEST_F(NotifyLed, AnUnknownModeShowsGreen)
{
    sf::SystemMode mode{};
    mode.state    = static_cast<uint8_t>(FlightState::IDLE_GROUND);
    mode.sub_mode = sf::FLIGHT_MODE_COUNT;   // one past the last mode / 最後のモードの 1 つ先
    mode.timestamp = nowUs();
    sf::system_mode.publish(mode);
    updateNow();
    EXPECT_EQ(bodyColour(), kGreen32);
}

// ---------------------------------------------------------------------------
// LED brightness / LED の輝度
// ---------------------------------------------------------------------------

/// The HAL scales nothing when Notify drives it with setColor(), so Notify scales each colour by the HAL's brightness
/// itself. The default is 32 (about 12 %): blue 255 reads 0x20, not 0xFF.
/// Notify が setColor() で駆動すると HAL は輝度を掛けないので、Notify 自身が色に HAL の輝度を掛ける。既定は 32
/// （約 12 %）: 255 の青は 0xFF でなく 0x20 になる。
TEST_F(NotifyLed, ColoursAreScaledByTheDefaultBrightness)
{
    updateNow();
    EXPECT_EQ(bodyColour(), kBlue32);
    EXPECT_EQ(mcuColour(), kGreen32);
}

/// LedBrightness reaches both strips (the body strip saves it to NVS, the MCU strip does not: one shared key), and the
/// colours of the NEXT update use it. The command is applied at the end of an update, after the drawing.
/// LedBrightness は両方のストリップに届く（保存は本体のストリップだけで、MCU は保存しない。NVS のキーは共有）。
/// 次の update の色はそれを使う。コマンドは update の最後、描画の後に適用する。
TEST_F(NotifyLed, LedBrightnessCommandAppliesToBothStripsAndScalesTheNextColours)
{
    publishMode(FlightState::IDLE_GROUND, FlightMode::STABILIZE, ArmBlock::None);
    EXPECT_CALL(led_, setBrightness(kBodyGpio, 255, true)).Times(1);
    EXPECT_CALL(led_, setBrightness(kMcuGpio, 255, false)).Times(1);
    publishUiCommand(UiCmd::LedBrightness, 255);

    updateNow();
    EXPECT_EQ(bodyColour(), kYellowGreen32);   // drawn before the command was applied / コマンドの適用前に描いた

    updateAfterMs(kUpdateStepMs);
    EXPECT_EQ(bodyColour(), kYellowGreenFull);
}

/// Brightness 0 turns every colour to black (the LEDs stay "lit" at 0, they are not skipped).
/// 輝度 0 ではどの色も黒になる（LED は 0 で「点灯」したまま。描画を飛ばすのではない）。
TEST_F(NotifyLed, ZeroBrightnessShowsBlack)
{
    publishUiCommand(UiCmd::LedBrightness, 0);
    updateNow();
    updateAfterMs(kUpdateStepMs);
    EXPECT_EQ(bodyColour(), kOff);
    EXPECT_EQ(mcuColour(), kOff);
}

// ---------------------------------------------------------------------------
// UI commands / UI コマンド
// ---------------------------------------------------------------------------

/// SoundMute 1 mutes the buzzer and saves the setting; SoundMute 0 unmutes and saves too.
/// SoundMute 1 はブザーを消音して設定を保存する。SoundMute 0 は消音を解除して、これも保存する。
TEST_F(NotifyLed, SoundMuteCommandMutesAndUnmutesTheBuzzerAndSaves)
{
    EXPECT_CALL(buzzer_, setMuted(true, true)).Times(1);
    publishUiCommand(UiCmd::SoundMute, 1);
    updateNow();
    ::testing::Mock::VerifyAndClearExpectations(&buzzer_);

    EXPECT_CALL(buzzer_, setMuted(false, true)).Times(1);
    publishUiCommand(UiCmd::SoundMute, 0);
    updateNow();
}

/// LedUserColor takes over both LEDs with one solid colour (scaled by the brightness) from the next update, even where
/// the normal pattern would blink: the colour holds across a whole blink period.
/// LedUserColor は両方の LED を単色の常灯で占有する（色には輝度を掛ける）。次の update から、通常のパターンが点滅する
/// 状態でも、点滅の 1 周期にわたって色が保たれる。
TEST_F(NotifyLed, UserColorTakesOverBothLedsAsASolidColour)
{
    constexpr Rgb kUserColour32 {0x010203};   // (10, 20, 30) * 32 / 255 = (1, 2, 3)
    publishMode(FlightState::ARMED_GROUND, FlightMode::ACRO, ArmBlock::None);   // normally blinks / 普段は点滅
    publishUiCommand(UiCmd::LedUserColor, 0, 10, 20, 30);

    updateNow();                       // applies the command at its end / 最後でコマンドを適用
    updateAfterMs(kBlinkStepMs);
    EXPECT_EQ(mcuColour(), kUserColour32);
    EXPECT_EQ(bodyColour(), kUserColour32);

    advanceMs(kSlowHalfPeriodMs * 2);
    updateNow();
    EXPECT_EQ(mcuColour(), kUserColour32);
    EXPECT_EQ(bodyColour(), kUserColour32);
}

/// LedUserOverride 0 gives the LEDs back: the next drawing is the normal pattern again. LedUserOverride 1 alone
/// takes over with the colour that was set last (black if none was set).
/// LedUserOverride 0 は LED を返す: 次の描画は通常のパターンに戻る。LedUserOverride 1 だけなら、最後に設定した色
/// （設定がなければ黒）で占有する。
TEST_F(NotifyLed, UserOverrideCanBeReleasedAndRestoresNormalDrawing)
{
    publishUiCommand(UiCmd::LedUserOverride, 1);
    updateNow();
    updateAfterMs(kUpdateStepMs);
    EXPECT_EQ(mcuColour(), kOff);   // overridden, no colour set: black / 占有中で色未設定: 黒
    EXPECT_EQ(bodyColour(), kOff);

    publishUiCommand(UiCmd::LedUserOverride, 0);
    updateAfterMs(kUpdateStepMs);   // still drawn as overridden, then released at its end / 占有で描き、最後に解除
    updateAfterMs(kUpdateStepMs);
    EXPECT_EQ(mcuColour(), kGreen32);   // IDLE_GROUND solid again / IDLE_GROUND の常灯に戻る
    EXPECT_EQ(bodyColour(), kBlue32);
}

// ---------------------------------------------------------------------------
// LED: autotune overlay / LED: autotune の合図
// ---------------------------------------------------------------------------

struct AutotuneCue {
    const char* name;
    NotifyEvent event;
    Tone        tone;
    Rgb         colour;
    int         ticks;
};

class NotifyAutotuneCue : public NotifyAfterBoot, public ::testing::WithParamInterface<AutotuneCue> {
protected:
    /// Run one cycle 100 ms later (one fast-blink half period, so a fast blink toggles every cycle) and return the
    /// colours of both strips.
    /// 100 ms 後（高速点滅の半周期。高速点滅は毎周期切り替わる）に 1 周期を実行し、両方のストリップの色を返す。
    std::pair<Rgb, Rgb> blinkStep()
    {
        updateAfterMs(kBlinkStepMs);
        return {mcuColour(), bodyColour()};
    }
};

/// An autotune event makes its sound and a fast-blink cue on BOTH LEDs (the buzzer is hard to hear over the motors).
/// Over a low battery, a ToF warning and pairing it still wins; the strips show the cue colour or dark, never cyan.
/// autotune のイベントは音を鳴らし、両方の LED に高速点滅の合図を出す（モータの音でブザーは聞こえにくい）。
/// 低電圧・ToF の警告・ペアリングがあっても合図が優先する。ストリップは合図の色か消灯で、シアンにはならない。
TEST_P(NotifyAutotuneCue, FlashesBothLedsAndBeatsTheLowBatteryCue)
{
    publishMode(FlightState::ARMED_GROUND, FlightMode::ACRO, ArmBlock::None);
    publishVoltage(low_battery_threshold_v_);
    publishPairing(sf::PairingState::Pairing);
    tof_silent_ = true;
    expectOnly(GetParam().tone);
    notify_.playEvent(GetParam().event);

    bool mcu_showed_cue = false;
    bool body_showed_cue = false;
    for (int step = 0; step < 4; ++step) {
        const auto colours = blinkStep();
        EXPECT_TRUE(colours.first == GetParam().colour || colours.first == kOff);
        EXPECT_TRUE(colours.second == GetParam().colour || colours.second == kOff);
        mcu_showed_cue  = mcu_showed_cue || colours.first == GetParam().colour;
        body_showed_cue = body_showed_cue || colours.second == GetParam().colour;
    }
    EXPECT_TRUE(mcu_showed_cue);
    EXPECT_TRUE(body_showed_cue);
}

/// The cue lasts a fixed number of updates and then the normal drawing returns: the ticks - 1 cycles before the last
/// show the cue colour (or dark); the last one draws the normal pattern. Normal here is IDLE_HELD (cyan fast blink on
/// the MCU LED) over an ACRO body LED (blue solid), which are both unlike the cue colours.
/// 合図は決まった update の回数だけ続き、その後は通常の描画に戻る: 最後より前の ticks - 1 周期は合図の色（か消灯）で、
/// 最後の周期は通常のパターンを描く。ここでの通常は、MCU LED が IDLE_HELD（シアンの高速点滅）、本体 LED が ACRO
/// （青の常灯）で、どちらも合図の色と違う。
TEST_P(NotifyAutotuneCue, LastsTheCueLengthThenNormalDrawingReturns)
{
    publishMode(FlightState::IDLE_HELD, FlightMode::ACRO, ArmBlock::None);
    expectOnly(GetParam().tone);
    notify_.playEvent(GetParam().event);

    for (int step = 1; step < GetParam().ticks; ++step) {
        SCOPED_TRACE(step);
        const auto colours = blinkStep();
        ASSERT_TRUE(colours.first == GetParam().colour || colours.first == kOff);
        ASSERT_TRUE(colours.second == GetParam().colour || colours.second == kOff);
    }
    const auto last = blinkStep();                  // the cycle that counts the cue down to 0 / 合図を 0 まで数える周期
    EXPECT_EQ(last.second, kBlue32);                // body: normal solid ACRO / 本体: 通常の ACRO の常灯
    const auto after = blinkStep();                 // MCU: normal cyan blink, on one of the next two cycles / MCU: 次の 2 周期のどちらかで通常のシアン点滅
    const auto after2 = blinkStep();
    EXPECT_TRUE(after.first == kCyan32 || after2.first == kCyan32);
    EXPECT_TRUE(after.first == kCyan32 || after.first == kOff);
}

INSTANTIATE_TEST_SUITE_P(
    EveryCue, NotifyAutotuneCue,
    ::testing::Values(
        AutotuneCue{"Start", NotifyEvent::AutotuneStart, Tone::AutotuneStart, kWhite32, kAutotuneSweepTicks},
        AutotuneCue{"Ok", NotifyEvent::AutotuneOk, Tone::AutotuneOk, kGreen32, kAutotuneFinishedTicks},
        AutotuneCue{"Fail", NotifyEvent::AutotuneFail, Tone::AutotuneFail, kRed32, kAutotuneFinishedTicks}),
    [](const ::testing::TestParamInfo<AutotuneCue>& info) { return std::string(info.param.name); });
