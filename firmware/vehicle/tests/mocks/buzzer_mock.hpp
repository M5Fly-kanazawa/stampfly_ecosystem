/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file buzzer_mock.hpp
 * @brief gMock stand-in for the buzzer HAL (stampfly::Buzzer)
 *        ブザーの HAL（stampfly::Buzzer）の代わりになる gMock のモック
 *        （呼び出しを記録し、戻り値を指定できる代替オブジェクト）
 *
 * stampfly::Buzzer is a concrete class with no virtual functions. The test program links buzzer_seam.cpp in place of
 * sf_hal_buzzer/buzzer.cpp; the seam defines the Buzzer member functions that Notify calls and forwards each call to
 * the BuzzerMock that the test installed (the same link-time replacement as motor_driver_mock.hpp).
 * stampfly::Buzzer は仮想関数を持たない具体クラスである。試験プログラムは sf_hal_buzzer/buzzer.cpp の代わりに
 * buzzer_seam.cpp をリンクする。差し替え用の .cpp が Notify の呼ぶ Buzzer のメンバ関数を定義し、各呼び出しを試験が
 * 登録した BuzzerMock に渡す（motor_driver_mock.hpp と同じリンク時の差し替え）。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#pragma once

#include <gmock/gmock.h>

#include "buzzer.hpp"
#include "esp_err.h"

namespace sf {
namespace test {

/// The calls the buzzer HAL receives: configuration, mute, and one method per sound.
/// ブザーの HAL が受け取る呼び出し: 設定、ミュート、音ごとの 1 メソッド。
class BuzzerMock {
public:
    MOCK_METHOD(esp_err_t, init, (const stampfly::Buzzer::Config& config));
    MOCK_METHOD(esp_err_t, loadFromNVS, ());
    MOCK_METHOD(void, setMuted, (bool muted, bool save_to_nvs));
    MOCK_METHOD(void, beep, ());
    MOCK_METHOD(void, startTone, ());
    MOCK_METHOD(void, schoolChimeTone, ());
    MOCK_METHOD(void, readyTone, ());
    MOCK_METHOD(void, armTone, ());
    MOCK_METHOD(void, disarmTone, ());
    MOCK_METHOD(void, lowBatteryWarning, ());
    MOCK_METHOD(void, errorTone, ());
    MOCK_METHOD(void, pairingTone, ());
    MOCK_METHOD(void, autotuneStartTone, ());
    MOCK_METHOD(void, autotuneOkTone, ());
    MOCK_METHOD(void, autotuneFailTone, ());
};

/// Point the seam at `mock` (nullptr removes it). A call that reaches the seam with no mock installed fails the test.
/// 差し替え用の .cpp の渡し先を `mock` にする（nullptr で外す）。モックが無いときに届いた呼び出しは試験を失敗にする。
void installBuzzerMock(BuzzerMock* mock);

/// Installs a mock for the lifetime of this object.
/// このオブジェクトが存在する間だけモックを登録する。
class ScopedBuzzerMock {
public:
    explicit ScopedBuzzerMock(BuzzerMock& mock) { installBuzzerMock(&mock); }
    ~ScopedBuzzerMock() { installBuzzerMock(nullptr); }
    ScopedBuzzerMock(const ScopedBuzzerMock&) = delete;
    ScopedBuzzerMock& operator=(const ScopedBuzzerMock&) = delete;
};

}  // namespace test
}  // namespace sf
