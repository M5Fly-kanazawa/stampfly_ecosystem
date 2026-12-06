/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_learned_params.cpp
 * @brief ControlTask never writes NVS: the controller's hand-over of learned values and the save decision
 *        ControlTask は NVS を書かない: 制御器が学習した値を渡す動作と、保存の判断
 *
 * On 2026-11-22 ControlTask saved 144 parameters (about 27 ms of stalled control) in the first cycle after ARM:
 * PidController::persistHoverThrust() watched a previous-cycle phase that reset() did not restore. These tests fix
 * the design that replaced it:
 *   - the controller never reaches NVS: the parameter store stays untouched through a flight, a DISARM in the air
 *     or a landing, reset() and the next compute() (nothing in NVS, no parameter value changed by the controller);
 *   - it hands the learned values over once per change (fetchLearnedParams) and keeps them across reset();
 *   - the save decision (LearnedParamsPersistPolicy) allows a write only while disarmed, once per revision, after
 *     a short settle time; items cut off by an ARM stay pending and the revision is retried at the next DISARM.
 * pid_controller.cpp is compiled unmodified; parameters, clock, log and NVS come from simulator/sils/compat.
 *
 * 2026-11-22 に ControlTask が ARM 直後の最初の周期に 144 個のパラメータを保存した（制御が約 27 ms 止まった）。原因は
 * PidController::persistHoverThrust() が見る「前の周期の段階」を reset() が戻さなかったこと。これらの試験は、それに替わる
 * 設計を固定する:
 *   - 制御器は NVS に触れない: 飛行・空中での DISARM または着陸・reset()・次の compute() のあいだ、パラメータの保管庫は
 *     変わらない（NVS に何もなく、制御器がパラメータの値を変えない）。
 *   - 学習した値を変化 1 回につき 1 回渡し（fetchLearnedParams）、reset() を跨いで保持する。
 *   - 保存の判断（LearnedParamsPersistPolicy）は、DISARM の間だけ、revision ごとに 1 回、短い待ちのあとに書くことを許す。
 *     ARM に中断された項目は保存待ちのまま残り、その revision は次の DISARM でやり直す。
 * pid_controller.cpp は無改変でコンパイルし、パラメータ・時計・ログ・NVS は simulator/sils/compat から取る。
 *
 * @design detailed_design.md §6 — Learned values are saved by LogTask while disarmed, never by ControlTask  [OK]
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

#include "learned_params_policy.hpp"
#include "params.hpp"
#include "pid_controller.hpp"
#include "topics.hpp"   // a parameter set publishes ReloadParams on controller_command / パラメータの設定は controller_command へ ReloadParams を発行する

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

static constexpr float kControlPeriodS = 0.0025f;     ///< 400 Hz control cycle [s] / 400 Hz の制御周期
static constexpr uint32_t kControlPeriodUs = 2500;    ///< the same [us] / 同じ値 [us]
static constexpr uint32_t kStartTimeUs = 1000000;     ///< first virtual time (0 means "never") / 仮想時間の開始
static constexpr float kTargetHeightM = 0.5f;         ///< auto-takeoff target [m] / 自動離陸の目標
static constexpr float kSagHeightM = 0.30f;           ///< the craft sags below the target, so the learner has work [m] / 目標より低く、学習器に仕事がある
static constexpr int kHoverCycles = 8000;             ///< 20 s of hover / 20 秒のホバー
static constexpr int kLandingCycles = 400;            ///< 1 s in the Landing phase / Landing の段階で 1 秒
static constexpr int kCyclesAfterArm = 8;             ///< first cycles after the next ARM / 次の ARM の後の最初の周期
static constexpr float kLearnedChangeMin = 1.0e-4f;   ///< the learner moved the hover thrust at least this much / 学習器がホバー推力を動かした最小量

static const char* const kLearnedNames[] = {"hover.thrust_corr", "attitude.roll.trim", "attitude.pitch.trim"};

// =============================================================================
// Fixture: a PidController in an ALT_HOLD hover below its target
// 試験台: 目標より低い ALT_HOLD のホバー中の PidController
// =============================================================================

struct Flight {
    PidController controller;
    StateEstimate state{};
    CommandSetpoint sticks{};

    Flight()
    {
        topics_init();
        params::init();
        controller.init();
        state.timestamp = kStartTimeUs;
        state.attitude[0] = 1.0f;
        state.position[2] = -kSagHeightM;   // NED z-down / NED の z は下向き
        state.tof_valid = true;
        state.airborne = true;
        state.battery_voltage = 4.0f;
        sticks.throttle = 0.5f;
    }

    void run(int cycles)
    {
        for (int n = 0; n < cycles; ++n) {
            state.timestamp += kControlPeriodUs;
            sticks.timestamp = state.timestamp;
            controller.compute(state, sticks, kControlPeriodS);
        }
    }

    /// ARM (reset), ALT_HOLD, the auto-takeoff completes at the target, then a hover below it.
    /// ARM（reset）、ALT_HOLD、目標で自動離陸が完了し、そのあと目標より低くホバーする。
    void flyAHover()
    {
        controller.reset();
        controller.onModeChange(FlightMode::ALT_HOLD);
        controller.onTakeoff();
        controller.onTakeoffComplete();
        state.position[2] = -kTargetHeightM;
        run(1);                               // captures the target / 目標を取り込む
        state.position[2] = -kSagHeightM;
        run(kHoverCycles);
    }
};

/// True when any learned parameter has a value in NVS. / 学習したパラメータのどれかが NVS に値を持てば true。
static bool anyLearnedValueInNvs()
{
    for (const char* name : kLearnedNames) {
        if (params::has_saved(name)) {
            return true;
        }
    }
    return false;
}

/// The parameter-store value of hover.thrust_corr. / パラメータの保管庫の hover.thrust_corr の値。
static float storedHoverCorrection()
{
    float value = 0.0f;
    params::get_float("hover.thrust_corr", value);
    return value;
}

// =============================================================================
// The controller hands the values over and never reaches NVS
// 制御器は値を渡し、NVS には触れない
// =============================================================================

TEST(a_flight_changes_the_learned_values_and_hands_them_over_once)
{
    Flight flight;
    const float before = storedHoverCorrection();
    LearnedParams learned{};
    ASSERT_MSG(!flight.controller.fetchLearnedParams(learned), "nothing learned before the flight");
    flight.flyAHover();
    ASSERT_MSG(flight.controller.fetchLearnedParams(learned), "the flight learned something");
    ASSERT_MSG(std::fabs(learned.hover_thrust_corr - before) > kLearnedChangeMin,
               "hover corr %f -> %f", static_cast<double>(before), static_cast<double>(learned.hover_thrust_corr));
    ASSERT_MSG(!flight.controller.fetchLearnedParams(learned), "handed over once per change");
}

TEST(the_controller_never_reaches_nvs_through_a_flight)
{
    Flight flight;
    const float before = storedHoverCorrection();
    flight.flyAHover();
    ASSERT_MSG(!anyLearnedValueInNvs(), "a learned value reached NVS during the flight");
    ASSERT_MSG(storedHoverCorrection() == before, "the controller changed the parameter store");
}

TEST(disarm_in_the_air_then_reset_then_compute_does_not_touch_nvs)
{
    // The 2026-11-22 sequence: the flight ended in the air (an impact DISARM runs no compute()), the next ARM's
    // reset() put the phase back to Grounded, and the first compute() saved every parameter in the old design.
    // 2026-11-22 の並び: 飛行は空中で終わり（衝撃の DISARM では compute() が呼ばれない）、次の ARM の reset() が段階を
    // Grounded に戻し、旧設計では最初の compute() が全パラメータを保存した。
    Flight flight;
    const float before = storedHoverCorrection();
    flight.flyAHover();                       // ends in the Airborne phase / Airborne の段階で終わる
    flight.controller.reset();                // the next ARM / 次の ARM
    flight.sticks.throttle = 0.0f;
    flight.state.airborne = false;
    flight.state.position[2] = 0.0f;
    for (int n = 0; n < kCyclesAfterArm; ++n) {
        flight.run(1);
        ASSERT_MSG(!anyLearnedValueInNvs(), "NVS written in cycle %d after the ARM", n + 1);
    }
    ASSERT_MSG(storedHoverCorrection() == before, "the controller changed the parameter store");
}

TEST(landing_then_reset_then_compute_does_not_touch_nvs)
{
    // A gentle landing: the Landing phase, then the reset of DISARM or the next ARM, then compute().
    // 穏やかな着陸: Landing の段階、DISARM または次の ARM の reset、そして compute()。
    Flight flight;
    flight.flyAHover();
    flight.controller.onLanding();
    flight.run(kLandingCycles);
    flight.controller.reset();
    flight.state.airborne = false;
    flight.state.position[2] = 0.0f;
    flight.run(kCyclesAfterArm);
    ASSERT_MSG(!anyLearnedValueInNvs(), "a learned value reached NVS around the landing");
}

TEST(learned_values_survive_reset_for_the_saver)
{
    Flight flight;
    flight.flyAHover();
    flight.controller.reset();                // DISARM or the next ARM before anyone fetched / 誰も取り出す前の DISARM または次の ARM
    LearnedParams learned{};
    ASSERT_MSG(flight.controller.fetchLearnedParams(learned), "the learned values were lost in reset()");
    ASSERT_MSG(learned.hover_thrust_corr >= 0.5f && learned.hover_thrust_corr <= 2.0f,
               "hover corr %f outside the parameter range", static_cast<double>(learned.hover_thrust_corr));
}

TEST(a_parameter_reload_supersedes_the_learned_values)
{
    // loadParams() takes the values from the parameters again: nothing is left to save.
    // loadParams() は値をパラメータから取り直す: 保存すべきものは残らない。
    Flight flight;
    flight.flyAHover();
    flight.controller.reloadParams();
    LearnedParams learned{};
    ASSERT_MSG(!flight.controller.fetchLearnedParams(learned), "a reload left learned values to save");
}

TEST(no_learning_hands_nothing_over)
{
    // With both learners off (hover.thrust.learn = 0, attitude.trim.learn = 0) the flight changes nothing.
    // 2 つの学習器を切ると（hover.thrust.learn = 0、attitude.trim.learn = 0）、飛行は何も変えない。
    Flight flight;
    params::set_int("hover.thrust.learn", 0);
    params::set_int("attitude.trim.learn", 0);
    flight.controller.reloadParams();
    flight.flyAHover();
    LearnedParams learned{};
    const bool handed_over = flight.controller.fetchLearnedParams(learned);
    params::set_int("hover.thrust.learn", 1);
    params::set_int("attitude.trim.learn", 1);
    ASSERT_MSG(!handed_over, "values handed over with the learners off");
}

// =============================================================================
// The save decision
// 保存の判断
// =============================================================================

TEST(policy_saves_only_while_disarmed_and_only_once_per_revision)
{
    LearnedParamsPersistPolicy policy;
    ASSERT_MSG(!policy.shouldSave(0, true), "nothing learned");
    ASSERT_MSG(!policy.shouldSave(1, false), "armed: never");
    ASSERT_MSG(!policy.shouldSave(1, true), "first disarmed period: settling");
    ASSERT_MSG(policy.shouldSave(1, true), "second disarmed period: save");
    policy.markSaved(1);
    for (int n = 0; n < 10; ++n) {
        ASSERT_MSG(!policy.shouldSave(1, true), "the same revision is not written again");
    }
    ASSERT_MSG(!policy.shouldSave(2, true), "a new revision settles first");
    ASSERT_MSG(policy.shouldSave(2, true), "a new flight's values are saved");
}

TEST(policy_never_saves_while_armed)
{
    LearnedParamsPersistPolicy policy;
    for (int n = 0; n < 100; ++n) {
        ASSERT_MSG(!policy.shouldSave(5, false), "a save allowed while armed (period %d)", n);
    }
}

TEST(policy_settle_restarts_when_the_craft_is_armed_in_between)
{
    LearnedParamsPersistPolicy policy;
    ASSERT_MSG(!policy.shouldSave(3, true), "settling");
    ASSERT_MSG(!policy.shouldSave(3, false), "an ARM interrupts the wait");
    ASSERT_MSG(!policy.shouldSave(3, true), "the wait starts over");
    ASSERT_MSG(policy.shouldSave(3, true), "then the save");
}

TEST(policy_retries_an_unsaved_revision_at_the_next_disarm)
{
    // A save cut off by an ARM does not call markSaved(): the revision is still due at the next DISARM, and the items
    // that did not reach NVS are still pending.
    // ARM に中断された保存は markSaved() を呼ばない: その revision は次の DISARM でもまだ保存待ちで、NVS へ届かなかった
    // 項目も保存待ちのまま。
    LearnedParamsPersistPolicy policy;
    ASSERT_MSG(!policy.shouldSave(4, true), "settling");
    ASSERT_MSG(policy.shouldSave(4, true), "the save starts");
    policy.markPending(0);
    policy.markPending(2);
    policy.clearPending(0);                   // item 0 reached NVS, then the ARM / 項目 0 は NVS へ届き、そのあと ARM
    ASSERT_MSG(!policy.shouldSave(4, false), "armed: no save");
    ASSERT_MSG(policy.isPending(2) && !policy.isPending(0), "item 2 still pending, item 0 done");
    ASSERT_MSG(!policy.shouldSave(4, true), "settling again");
    ASSERT_MSG(policy.shouldSave(4, true), "the next DISARM saves the revision again");
    policy.clearPending(2);
    ASSERT_MSG(!policy.anyPending(), "nothing pending after the retry");
}

TEST(policy_pending_ignores_an_index_out_of_range)
{
    LearnedParamsPersistPolicy policy;
    policy.markPending(LearnedParamsPersistPolicy::kItemCount);
    ASSERT_MSG(!policy.anyPending(), "an index out of range was marked");
    ASSERT_MSG(!policy.isPending(LearnedParamsPersistPolicy::kItemCount), "an index out of range reads pending");
}

// =============================================================================
// Runner
// 実行
// =============================================================================

int main()
{
    printf("=== learned values: ControlTask never writes NVS ===\n");
    int failed = 0;
    for (const TestCase& test_case : registry()) {
        printf("  [TEST] %-62s ", test_case.name);
        try {
            test_case.body();
            printf("PASS\n");
        } catch (const AssertionFailure&) {
            ++failed;
        }
    }
    printf("=== %zu run, %d failed ===\n", registry().size(), failed);
    return failed == 0 ? 0 : 1;
}
