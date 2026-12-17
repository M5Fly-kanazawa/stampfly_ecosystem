/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_landing_position_hold.cpp
 * @brief Host tests: when the position hold runs in LANDING, and that a stale stick is never used
 *        LANDING で位置保持が動く条件と、古いスティックを使わないことの host 試験
 *
 * 2026-12-06: in LANDING with the mode POS_HOLD or above, the position cascade keeps running above the cutoff height
 * (kLandingPositionHoldCutoffM, 0.08 m) while the downward ToF is in use. On a stale or never-received link (an API-only flight with no
 * transmitter) it runs with CENTRED sticks, so a stale stick is never used (INV-2). Below the cutoff, with the ToF silent, or in a mode
 * below POS_HOLD, the old law stays: the pilot's stick tilt with a live link, levelled with a stale link. The roll/pitch tilt setpoint is
 * read from ControlOutput::angle_ref (what the Data Stream logs). A craft displaced from the hold target by 0.3 m makes the cascade command
 * a tilt; a levelled craft commands exactly 0.
 * 2026-12-06（V3）: モードが POS_HOLD 以上の LANDING では、下向き ToF が動作している間、打ち切り高度（kLandingPositionHoldCutoffM、0.08 m）より
 * 上で位置カスケードが動き続ける。リンクが途絶、または一度も来ていない（送信機のない API だけの飛行）ときは中立のスティックで動くので、古い
 * スティックは使わない（INV-2）。打ち切り高度より下・ToF が出力停止・POS_HOLD 未満のモードでは従来の則: リンク継続中ならスティックの傾き、
 * 途絶なら水平。roll/pitch の傾きの目標は ControlOutput::angle_ref（Data Stream が記録する値）から読む。保持目標から 0.3 m ずれた機体では
 * カスケードが傾きを指令し、水平化された機体はちょうど 0 を指令する。
 *
 * pid_controller.cpp is compiled unmodified; params and the clock come from simulator/sils/compat.
 * pid_controller.cpp は無改変でコンパイルし、パラメータと時計は simulator/sils/compat から取る。
 *
 * @design detailed_design.md §3.1 FLYING → LANDING — a POS_HOLD landing holds the position down to the cutoff height   [OK]
 * @design architecture.md INV-2 — a stale stick is never used (hold with centred sticks, or level)                      [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                                                 [OK]
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <vector>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

#include "params.hpp"
#include "pid_controller.hpp"

using namespace sf;

// The SILS shims call vTaskDelay() only to wait for a lock; the tests are single-threaded.
// SILS のシムは vTaskDelay() をロック待ちのときだけ呼ぶ。試験は 1 スレッド。
extern "C" void vTaskDelay(TickType_t) {}

// =============================================================================
// Test framework (self-registering TEST, own main)
// 試験の枠組み（自己登録の TEST、独自の main）
// =============================================================================

struct TestCase {
    const char* name;
    void (*body)();
};

static std::vector<TestCase>& registry()
{
    static std::vector<TestCase> cases;
    return cases;
}

struct Registrar {
    Registrar(const char* name, void (*body)()) { registry().push_back({name, body}); }
};

struct AssertionFailure {};

#define TEST(name) \
    static void test_##name(); \
    static Registrar registrar_##name(#name, test_##name); \
    static void test_##name()

#define ASSERT_MSG(cond, ...) \
    do { \
        if (!(cond)) { \
            printf("\n      FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
            printf(__VA_ARGS__); \
            printf("\n"); \
            throw AssertionFailure{}; \
        } \
    } while (0)

// =============================================================================
// Named constants
// 名前つき定数
// =============================================================================

static constexpr float kControlPeriodS = 0.0025f;               ///< 400 Hz control cycle [s] / 400 Hz の制御周期
static constexpr uint32_t kControlPeriodUs = 2500;              ///< the same [us] / 同じ値 [us]
static constexpr uint32_t kStartTimeUs = 1000000;               ///< first virtual time (0 means "never") / 仮想時間の開始（0 は「一度も無い」）
static constexpr float kHoverHeightM = 0.5f;                    ///< height while flying [m] / 飛行中の高さ
static constexpr float kAboveCutoffM = 0.30f;                   ///< a height above the cutoff [m] / 打ち切り高度より上の高さ
static constexpr float kBelowCutoffM = 0.05f;                   ///< a height below the cutoff (0.08 m) [m] / 打ち切り高度（0.08 m）より下の高さ
static constexpr float kDisplacementM = 0.3f;                   ///< displacement from the hold target [m] / 保持目標からのずれ
static constexpr float kStaleLinkGapUs = 800000.0f;             ///< longer than kLandingLinkStaleUs (500 ms) / 500 ms より長い
static constexpr float kStaleStickPitch = 0.8f;                 ///< a stale stick value that must not steer / 操縦してはならない古いスティック値
static constexpr float kTiltCommandMinRad = 0.005f;             ///< the cascade commands at least this tilt [rad] / カスケードが指令する傾きの下限
static constexpr float kTiltEqualTolerance = 1.0e-6f;           ///< two tilts count as equal within this [rad] / 傾きが等しいとみなす許容
static constexpr float kGuidanceVelocityMps = 0.5f;            ///< a forward velocity left by the API `rc` / API の `rc` が残した前進速度
static constexpr float kRcTiltRemainingFraction = 0.2f;        ///< a tilt below this fraction of the rc tilt is not the rc velocity / rc の傾きのこの割合より小さい傾きは rc の速度でない
static constexpr int kSettleCycles = 40;                        ///< cycles to let the loops respond / ループの応答を待つ周期数

// =============================================================================
// Fixture: one PidController flying POS_HOLD, then landing
// 試験台: POS_HOLD で飛び、着陸に入る PidController
// =============================================================================

struct Rig {
    PidController controller;
    StateEstimate state{};
    CommandSetpoint sticks{};
    ControlOutput output{};

    explicit Rig(FlightMode mode)
    {
        params::init();
        controller.init();
        controller.reset();
        controller.onModeChange(mode);
        state.timestamp = kStartTimeUs;
        state.tof_valid = true;
        state.airborne = true;
        state.battery_voltage = 4.0f;
        state.attitude[0] = 1.0f;
        state.position[2] = -kHoverHeightM;   // NED z
        sticks.timestamp = state.timestamp;
        sticks.throttle = 0.6f;
    }

    /// Run cycles with a CONTINUING link (the stick stamp follows the clock). / リンク継続中のまま周期を進める。
    void run(int cycles)
    {
        for (int n = 0; n < cycles; ++n) {
            state.timestamp += kControlPeriodUs;
            sticks.timestamp = state.timestamp;
            output = controller.compute(state, sticks, kControlPeriodS);
        }
    }

    /// Run cycles with a LOST link (the stick stamp stays where it was). / リンク途絶のまま進める。
    void runWithStaleLink(int cycles)
    {
        for (int n = 0; n < cycles; ++n) {
            state.timestamp += kControlPeriodUs;
            output = controller.compute(state, sticks, kControlPeriodS);
        }
    }

    /// Take off, finish the takeoff (the hold target is captured at the origin), start the LANDING at the given height. / 離陸を終え（保持目標は原点で捕捉）、指定の高さで LANDING に入る。
    void flyThenLand(float landing_height_m)
    {
        controller.onTakeoff();
        run(kSettleCycles);
        controller.onTakeoffComplete();
        run(kSettleCycles);
        controller.onLanding();
        state.position[2] = -landing_height_m;
        run(kSettleCycles);
    }

    /// Displace the craft north of the hold target and run with the link continuing or stale. / 機体を保持目標の北へずらし、リンク継続中または途絶で進める。
    void displaceAndRun(bool link_live)
    {
        state.position[0] = kDisplacementM;
        if (link_live) {
            run(kSettleCycles);
        } else {
            state.timestamp += static_cast<uint32_t>(kStaleLinkGapUs);
            runWithStaleLink(kSettleCycles);
        }
    }

    /// Hand a forward velocity guidance (Tello `rc 50 0 0 0`) to the controller. / 前進の速度誘導（rc 50 0 0 0）を渡す。
    void engageForwardVelocityGuidance()
    {
        GuidanceTarget target{};
        target.mode = 2;
        target.vx = kGuidanceVelocityMps;
        target.timestamp = state.timestamp;
        controller.setGuidanceTarget(target, sticks);
    }

    float pitchSetpoint() const { return output.angle_ref[1]; }
};

static bool commandsATilt(float tilt_rad)
{
    return std::fabs(tilt_rad) > kTiltCommandMinRad;
}

// =============================================================================
// Tests
// 試験
// =============================================================================

TEST(live_link_above_the_cutoff_holds_the_position)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.flyThenLand(kAboveCutoffM);
    rig.displaceAndRun(true);
    ASSERT_MSG(commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad, expected the cascade to pull the craft back",
               static_cast<double>(rig.pitchSetpoint()));
}

TEST(stale_link_above_the_cutoff_still_holds_the_position)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.flyThenLand(kAboveCutoffM);
    rig.displaceAndRun(false);
    ASSERT_MSG(commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad on a stale link, expected the cascade to pull the craft back",
               static_cast<double>(rig.pitchSetpoint()));
}

TEST(stale_link_hold_ignores_the_stale_stick)
{
    Rig centred(FlightMode::POS_HOLD);
    centred.flyThenLand(kAboveCutoffM);
    centred.displaceAndRun(false);

    Rig stale_stick(FlightMode::POS_HOLD);
    stale_stick.flyThenLand(kAboveCutoffM);
    stale_stick.sticks.pitch = kStaleStickPitch;   // the last stick value before the link went silent / リンクが止まる前の最後のスティック値
    stale_stick.displaceAndRun(false);
    ASSERT_MSG(std::fabs(stale_stick.pitchSetpoint() - centred.pitchSetpoint()) < kTiltEqualTolerance,
               "pitch setpoint %g rad with a stale stick, %g rad with a centred one: they must be equal",
               static_cast<double>(stale_stick.pitchSetpoint()), static_cast<double>(centred.pitchSetpoint()));
}

TEST(a_velocity_left_by_the_api_rc_ends_with_the_landing_command)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.controller.onTakeoff();
    rig.run(kSettleCycles);
    rig.controller.onTakeoffComplete();
    rig.engageForwardVelocityGuidance();
    rig.run(kSettleCycles);
    const float tilt_while_rc_runs = rig.pitchSetpoint();   // forward motion tilts the nose down (negative) / 前進は機首下げ（負）
    ASSERT_MSG(commandsATilt(tilt_while_rc_runs), "pitch setpoint %g rad while the rc velocity runs, expected a tilt (the test must be able to see it)",
               static_cast<double>(tilt_while_rc_runs));

    rig.controller.onLanding();
    rig.state.position[2] = -kAboveCutoffM;
    rig.runWithStaleLink(kSettleCycles);   // no transmitter: the link is stale / 送信機なし: リンクは途絶
    ASSERT_MSG(std::fabs(rig.pitchSetpoint()) < kRcTiltRemainingFraction * std::fabs(tilt_while_rc_runs),
               "pitch setpoint %g rad in LANDING against %g rad while the rc velocity ran: the old rc velocity must not keep moving the craft",
               static_cast<double>(rig.pitchSetpoint()), static_cast<double>(tilt_while_rc_runs));
}

TEST(stale_link_below_the_cutoff_levels_the_craft)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.flyThenLand(kBelowCutoffM);
    rig.sticks.pitch = kStaleStickPitch;
    rig.displaceAndRun(false);
    ASSERT_MSG(!commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad below the cutoff on a stale link, expected level",
               static_cast<double>(rig.pitchSetpoint()));
}

TEST(live_link_below_the_cutoff_follows_the_stick_not_the_hold)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.flyThenLand(kBelowCutoffM);
    rig.displaceAndRun(true);
    ASSERT_MSG(!commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad below the cutoff with a centred stick, expected level (no hold)",
               static_cast<double>(rig.pitchSetpoint()));
    rig.sticks.pitch = kStaleStickPitch;
    rig.run(kSettleCycles);
    ASSERT_MSG(commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad below the cutoff with a live stick, expected the stick's tilt",
               static_cast<double>(rig.pitchSetpoint()));
}

TEST(silent_tof_in_the_landing_stops_the_hold)
{
    Rig rig(FlightMode::POS_HOLD);
    rig.flyThenLand(kAboveCutoffM);
    rig.state.tof_silent = true;
    rig.displaceAndRun(false);
    ASSERT_MSG(!commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad with the ToF silent on a stale link, expected level",
               static_cast<double>(rig.pitchSetpoint()));
}

TEST(stabilize_landing_on_a_stale_link_is_levelled)
{
    Rig rig(FlightMode::STABILIZE);
    rig.flyThenLand(kAboveCutoffM);
    rig.sticks.pitch = kStaleStickPitch;
    rig.displaceAndRun(false);
    ASSERT_MSG(!commandsATilt(rig.pitchSetpoint()), "pitch setpoint %g rad in STABILIZE on a stale link, expected level",
               static_cast<double>(rig.pitchSetpoint()));
}

// =============================================================================
// Runner
// 実行部
// =============================================================================

static int silentLogOutput(const char*, va_list)
{
    return 0;
}

int main()
{
    esp_log_set_vprintf(silentLogOutput);
    printf("=== Position hold in LANDING host tests ===\n");
    int failed = 0;
    for (const TestCase& test_case : registry()) {
        printf("  [TEST] %-82s ", test_case.name);
        try {
            test_case.body();
            printf("PASS\n");
        } catch (const AssertionFailure&) {
            printf("  FAIL  %s\n", test_case.name);
            ++failed;
        }
    }
    printf("\n=== %zu run, %d failed ===\n", registry().size(), failed);
    return failed == 0 ? 0 : 1;
}
