/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_failsafe_battery_order.cpp
 * @brief Host tests: safety.battery.critical_v is always kept below safety.battery.low_v
 *        ホスト試験: safety.battery.critical_v は常に safety.battery.low_v より下に保たれる
 *
 * failsafe.cpp and params.cpp are compiled unmodified (same host shims as test_failsafe.cpp). The thresholds are set
 * through the parameter system, loaded by loadFailsafeConfigFromParams(), and a falling voltage is fed to Failsafe.
 * Expected values are written out (2.8 - 0.1 = 2.7 V), not recomputed with the production code.
 * failsafe.cpp と params.cpp は無改変でコンパイルする（test_failsafe.cpp と同じホストのシム）。閾値は
 * パラメータシステムに設定し、loadFailsafeConfigFromParams() で読み込み、下降する電圧を Failsafe に与える。
 * 期待値は書き下したもの（2.8 - 0.1 = 2.7 V）で、本番コードで再計算しない。
 *
 * @design requirements.md §9 — Safety requirements                    [OK]
 * @design detailed_design.md §3 注14 — battery alert levels           [OK]
 */

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <vector>

#include <esp_log.h>
#include <esp_timer.h>

#include "failsafe.hpp"
#include "params.hpp"
#include "topics.hpp"

using namespace sf;

extern "C" void vTaskDelay(TickType_t) {}

// Test framework (self-registering TEST, own main) / 試験の枠組み（自己登録の TEST、独自の main）
struct TestCase { const char* name; void (*body)(); };
static std::vector<TestCase>& registry() { static std::vector<TestCase> cases; return cases; }
struct Registrar { Registrar(const char* name, void (*body)()) { registry().push_back({name, body}); } };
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

static constexpr uint32_t kStartTimeUs = 1000000;   ///< first virtual time / 仮想時間の開始
static constexpr uint32_t kTickUs = 100000;         ///< Failsafe::update() period, 10 Hz [us] / 周期 10 Hz
static constexpr float kToleranceV = 1e-4f;    ///< float comparison tolerance [V] / 浮動小数の比較許容 [V]

struct BatteryResult { int warnings = 0; int emergencies = 0; };

static void publishVoltage(float voltage)
{
    PowerData power = {};
    power.voltage = voltage;
    sensor_power.publish(power);
}

static void publishSetpointStampedNow()
{
    CommandSetpoint setpoint = {};
    setpoint.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    command_setpoint.publish(setpoint);
}

/// Set the two thresholds through the parameter system, load the config and start a Failsafe with it.
/// 2 つの閾値をパラメータシステムに設定し、設定を読み込んで、それで Failsafe を始める。
struct Fixture {
    Failsafe failsafe;
    FailsafeConfig config;

    Fixture(float low_v, float critical_v)
    {
        topics_init();
        params::reset_all();
        sils::compat::set_virtual_time_us(kStartTimeUs);
        ASSERT_MSG(params::set_float("safety.battery.low_v", low_v), "low_v %.2f rejected", low_v);
        ASSERT_MSG(params::set_float("safety.battery.critical_v", critical_v), "critical_v %.2f rejected", critical_v);
        config = loadFailsafeConfigFromParams();
        publishVoltage(4.0f);
        publishSetpointStampedNow();
        failsafe.init(config);
        failsafe.update();
        SystemAlert alert = {};
        while (system_alert.read(alert)) {}   // empties the queue / キューを空にする
    }

    /// Feed one voltage, run one 10 Hz cycle, and count the LOW_BATTERY alerts it raised.
    /// 電圧を 1 つ与えて 10 Hz の周期を 1 回実行し、発報された LOW_BATTERY を数える。
    BatteryResult feed(float voltage)
    {
        publishVoltage(voltage);
        sils::compat::advance_virtual_time_us(kTickUs);
        publishSetpointStampedNow();
        failsafe.update();
        BatteryResult result;
        SystemAlert alert = {};
        while (system_alert.read(alert)) {
            if (alert.type != static_cast<uint8_t>(AlertType::LOW_BATTERY)) { continue; }
            result.warnings += (alert.severity == static_cast<uint8_t>(AlertSeverity::WARNING)) ? 1 : 0;
            result.emergencies += (alert.severity == static_cast<uint8_t>(AlertSeverity::EMERGENCY)) ? 1 : 0;
        }
        return result;
    }
};

TEST(defaults_raise_one_warning_then_one_emergency_on_a_falling_voltage)
{
    Fixture fixture(3.4f, 3.0f);
    ASSERT_MSG(std::fabs(fixture.config.critical_battery_v - 3.0f) < kToleranceV, "default critical changed to %.3f",
               fixture.config.critical_battery_v);
    const float falling_v[] = {3.5f, 3.35f, 3.30f, 3.20f, 3.05f, 2.95f, 2.90f};
    int warnings = 0;
    int emergencies = 0;
    for (float voltage : falling_v) {
        const BatteryResult result = fixture.feed(voltage);
        warnings += result.warnings;
        emergencies += result.emergencies;
    }
    ASSERT_MSG(warnings == 1 && emergencies == 1, "%d warnings, %d emergencies (expected 1, 1)", warnings, emergencies);
}

TEST(misordered_input_is_corrected_and_the_emergency_does_not_re_fire)
{
    Fixture fixture(2.8f, 3.0f);   // the combination from the review: low below critical / レビューで挙がった組
    ASSERT_MSG(fixture.config.critical_battery_v < fixture.config.low_battery_v, "critical %.3f not below low %.3f",
               fixture.config.critical_battery_v, fixture.config.low_battery_v);
    ASSERT_MSG(std::fabs(fixture.config.critical_battery_v - 2.7f) < kToleranceV, "critical %.3f, expected 2.7",
               fixture.config.critical_battery_v);
    ASSERT_MSG(std::fabs(fixture.config.low_battery_v - 2.8f) < kToleranceV, "low changed to %.3f", fixture.config.low_battery_v);
    // 3.05 and 2.95 V are above the corrected critical 2.7 V: the old code raised 3 emergencies here.
    // 3.05 V と 2.95 V は補正後の critical 2.7 V より上: 旧コードはここで EMERGENCY を 3 回出した。
    const float sequence_v[] = {3.05f, 2.95f, 2.95f, 2.95f};
    int emergencies = 0;
    for (float voltage : sequence_v) {
        emergencies += fixture.feed(voltage).emergencies;
    }
    ASSERT_MSG(emergencies == 0, "%d emergencies for a voltage above critical", emergencies);
    // Dropping through the warning band then below critical: one warning, then one emergency.
    // 警告帯を通って critical を下回る: WARNING が 1 回、続いて EMERGENCY が 1 回。
    const float falling_v[] = {2.75f, 2.65f, 2.60f};
    int warnings = 0;
    emergencies = 0;
    for (float voltage : falling_v) {
        const BatteryResult result = fixture.feed(voltage);
        warnings += result.warnings;
        emergencies += result.emergencies;
    }
    ASSERT_MSG(warnings == 1 && emergencies == 1, "%d warnings, %d emergencies (expected 1, 1)", warnings, emergencies);
}

TEST(equal_input_is_corrected)
{
    Fixture fixture(3.0f, 3.0f);
    ASSERT_MSG(std::fabs(fixture.config.critical_battery_v - 2.9f) < kToleranceV, "critical %.3f, expected 2.9",
               fixture.config.critical_battery_v);
    ASSERT_MSG(fixture.config.critical_battery_v < fixture.config.low_battery_v, "critical not below low");
}

TEST(a_correctly_ordered_input_is_left_alone)
{
    Fixture fixture(3.6f, 3.2f);
    ASSERT_MSG(std::fabs(fixture.config.critical_battery_v - 3.2f) < kToleranceV, "critical changed to %.3f",
               fixture.config.critical_battery_v);
    ASSERT_MSG(std::fabs(fixture.config.low_battery_v - 3.6f) < kToleranceV, "low changed to %.3f",
               fixture.config.low_battery_v);
}

static int silentLogOutput(const char*, va_list) { return 0; }

int main()
{
    esp_log_set_vprintf(silentLogOutput);   // firmware log lines are not part of the test output / ファームのログ行は出力に含めない
    printf("=== Failsafe battery threshold order host tests ===\n");
    int passed = 0;
    int failed = 0;
    for (const TestCase& test_case : registry()) {
        printf("  [TEST] %-84s ", test_case.name);
        try {
            test_case.body();
            printf("PASS\n");
            ++passed;
        } catch (const AssertionFailure&) {
            printf("  FAIL  %s\n", test_case.name);
            ++failed;
        }
    }
    printf("\n=== %d run, %d passed, %d failed ===\n", passed + failed, passed, failed);
    return failed == 0 ? 0 : 1;
}
