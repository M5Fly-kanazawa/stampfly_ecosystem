/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file motor_driver_seam.cpp
 * @brief Test definitions of stampfly::MotorDriver that forward every call to the installed MotorDriverMock
 *        stampfly::MotorDriver の試験用の定義。すべての呼び出しを登録された MotorDriverMock に渡す
 *
 * Linked instead of sf_hal_motor/motor_driver.cpp. Only the members that the code under test calls are defined; a
 * new call shows up as a link error, which is the signal to add it here.
 * sf_hal_motor/motor_driver.cpp の代わりにリンクする。試験対象のコードが呼ぶメンバだけを定義する。新しい呼び出しは
 * リンクエラーとして現れるので、そのときここに足す。
 *
 * The HAL keeps one fact itself: isInitialized() is an inline getter of `initialized_`, which the test cannot
 * forward. init() sets it from the mock's answer, as the real driver does (true only after a successful init).
 * HAL は 1 つの状態を自身で保持する: isInitialized() は `initialized_` を返すインライン関数で、試験からは渡し先を
 * 変えられない。init() がモックの返す値からそれを設定する。実物のドライバと同じく、init が成功したときだけ true。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#include "motor_driver_mock.hpp"

#include <gtest/gtest.h>

namespace {

// The mock the seam forwards to; nullptr outside a test that installed one.
// 差し替え用の .cpp の渡し先。登録した試験の外では nullptr。
sf::test::MotorDriverMock* g_motor_driver_mock = nullptr;

// The installed mock, or nullptr after recording a test failure.
// 登録されたモック。無ければ試験の失敗を記録して nullptr を返す。
sf::test::MotorDriverMock* installedMock()
{
    if (g_motor_driver_mock == nullptr) {
        ADD_FAILURE() << "the motor HAL was called with no MotorDriverMock installed";
    }
    return g_motor_driver_mock;
}

}  // namespace

namespace sf {
namespace test {

void installMotorDriverMock(MotorDriverMock* mock)
{
    g_motor_driver_mock = mock;
}

}  // namespace test
}  // namespace sf

namespace stampfly {

esp_err_t MotorDriver::init(const Config& config)
{
    // Keep the configuration and the initialized fact the way the real driver does.
    // 実物のドライバと同じく、設定と初期化済みかどうかの状態を保持する。
    config_ = config;
    sf::test::MotorDriverMock* mock = installedMock();
    const esp_err_t result = (mock != nullptr) ? mock->init(config) : ESP_FAIL;
    initialized_ = (result == ESP_OK);
    return result;
}

esp_err_t MotorDriver::arm()
{
    sf::test::MotorDriverMock* mock = installedMock();
    return (mock != nullptr) ? mock->arm() : ESP_FAIL;
}

esp_err_t MotorDriver::disarm()
{
    sf::test::MotorDriverMock* mock = installedMock();
    return (mock != nullptr) ? mock->disarm() : ESP_FAIL;
}

void MotorDriver::setMotorDuties(const float duties[4])
{
    sf::test::MotorDriverMock* mock = installedMock();
    if (mock != nullptr) {
        mock->setMotorDuties({duties[0], duties[1], duties[2], duties[3]});
    }
}

}  // namespace stampfly
