/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file led_mock.hpp
 * @brief gMock stand-in for the LED HAL (stampfly::LED)
 *        LED の HAL（stampfly::LED）の代わりになる gMock のモック
 *        （呼び出しを記録し、戻り値を指定できる代替オブジェクト）
 *
 * stampfly::LED is a concrete class with no virtual functions. The test program links led_seam.cpp in place of
 * sf_hal_led/led.cpp; the seam defines the LED member functions and forwards each call to the LedMock that the test
 * installed (the same link-time replacement as motor_driver_mock.hpp).
 * stampfly::LED は仮想関数を持たない具体クラスである。試験プログラムは sf_hal_led/led.cpp の代わりに led_seam.cpp を
 * リンクする。差し替え用の .cpp が LED のメンバ関数を定義し、各呼び出しを試験が登録した LedMock に渡す
 * （motor_driver_mock.hpp と同じリンク時の差し替え）。
 *
 * Notify owns two LED objects (body and MCU). The mock cannot tell them apart by object, so every method takes the
 * GPIO number that the LED was given at init(): a test says "the body LED (GPIO kBodyGpio) got this colour".
 * Notify は LED を 2 つ（本体と MCU）持つ。モックはオブジェクトでは区別できないので、各メソッドは init() で渡された GPIO 番号を
 * 先頭の引数に取る。試験は「本体 LED（GPIO kBodyGpio）がこの色になった」と書ける。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#pragma once

#include <gmock/gmock.h>

#include "esp_err.h"
#include "led.hpp"

namespace sf {
namespace test {

/// The calls the LED HAL receives (the strip is identified by its GPIO number).
/// LED の HAL が受け取る呼び出し（ストリップは GPIO 番号で区別する）。
class LedMock {
public:
    MOCK_METHOD(esp_err_t, init, (const stampfly::LED::Config& config));
    MOCK_METHOD(void, setColor, (int gpio, uint8_t index, uint32_t color));
    MOCK_METHOD(void, setBrightness, (int gpio, uint8_t brightness, bool save_to_nvs));
};

/// Point the seam at `mock` (nullptr removes it). A call that reaches the seam with no mock installed fails the test.
/// 差し替え用の .cpp の渡し先を `mock` にする（nullptr で外す）。モックが無いときに届いた呼び出しは試験を失敗にする。
void installLedMock(LedMock* mock);

/// Installs a mock for the lifetime of this object.
/// このオブジェクトが存在する間だけモックを登録する。
class ScopedLedMock {
public:
    explicit ScopedLedMock(LedMock& mock) { installLedMock(&mock); }
    ~ScopedLedMock() { installLedMock(nullptr); }
    ScopedLedMock(const ScopedLedMock&) = delete;
    ScopedLedMock& operator=(const ScopedLedMock&) = delete;
};

}  // namespace test
}  // namespace sf
