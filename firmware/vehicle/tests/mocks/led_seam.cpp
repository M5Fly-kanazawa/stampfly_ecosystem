/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file led_seam.cpp
 * @brief Test definitions of stampfly::LED that forward every call to the installed LedMock
 *        stampfly::LED の試験用の定義。すべての呼び出しを登録された LedMock に渡す
 *
 * Linked instead of sf_hal_led/led.cpp. Only the members that Notify calls are defined (init, setColor,
 * setBrightness); a new call shows up as a link error, which is the signal to add it here.
 * sf_hal_led/led.cpp の代わりにリンクする。Notify が呼ぶメンバ（init・setColor・setBrightness）だけを定義する。
 * 新しい呼び出しはリンクエラーとして現れるので、そのときここに足す。
 *
 * The HAL keeps two facts itself. getBrightness() is an inline getter of `brightness_`, so setBrightness() stores the
 * value as the real driver does (Notify scales colours by getBrightness()). The strip's GPIO is kept in `config_` so
 * that each forwarded call names the strip.
 * HAL は 2 つの状態を自身で保持する。getBrightness() は `brightness_` を返すインライン関数なので、setBrightness() は
 * 実物のドライバと同じく値を保存する（Notify は getBrightness() の値を色に掛ける）。ストリップの GPIO は `config_` に
 * 保持し、渡す各呼び出しでストリップを指定する。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#include "led_mock.hpp"

#include <gtest/gtest.h>

namespace {

// The mock the seam forwards to; nullptr outside a test that installed one.
// 差し替え用の .cpp の渡し先。登録した試験の外では nullptr。
sf::test::LedMock* g_led_mock = nullptr;

// The installed mock, or nullptr after recording a test failure.
// 登録されたモック。無ければ試験の失敗を記録して nullptr を返す。
sf::test::LedMock* installedMock()
{
    if (g_led_mock == nullptr) {
        ADD_FAILURE() << "the LED HAL was called with no LedMock installed";
    }
    return g_led_mock;
}

}  // namespace

namespace sf {
namespace test {

void installLedMock(LedMock* mock)
{
    g_led_mock = mock;
}

}  // namespace test
}  // namespace sf

namespace stampfly {

esp_err_t LED::init(const Config& config)
{
    // Keep the configuration and the brightness default, as a fresh real driver does.
    // 設定を保持する。輝度は新しい実物のドライバと同じ既定値に戻す。
    config_ = config;
    brightness_ = 32;
    sf::test::LedMock* mock = installedMock();
    return (mock != nullptr) ? mock->init(config) : ESP_FAIL;
}

void LED::setColor(uint8_t index, uint32_t color)
{
    sf::test::LedMock* mock = installedMock();
    if (mock != nullptr) {
        mock->setColor(config_.gpio, index, color);
    }
}

void LED::setBrightness(uint8_t brightness, bool save_to_nvs)
{
    brightness_ = brightness;
    sf::test::LedMock* mock = installedMock();
    if (mock != nullptr) {
        mock->setBrightness(config_.gpio, brightness, save_to_nvs);
    }
}

}  // namespace stampfly
