/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file motor_driver_mock.hpp
 * @brief gMock stand-in for the motor HAL (stampfly::MotorDriver)
 *        モータの HAL（stampfly::MotorDriver）の代わりになる gMock のモック
 *        （呼び出しを記録し、戻り値を指定できる代替オブジェクト）
 *
 * MotorDriver is a concrete class with no virtual functions, so gMock cannot derive from it. The test program links
 * motor_driver_seam.cpp in place of sf_hal_motor/motor_driver.cpp: the seam defines the MotorDriver member functions
 * and forwards every call to the MotorDriverMock that the test installed. This is the same link-time replacement the
 * SILS uses (simulator/sils/sim_hal/sim_motor_driver.cpp), so no firmware source is changed.
 * MotorDriver は仮想関数を持たない具体クラスなので、gMock はそこから派生できない。試験プログラムは
 * sf_hal_motor/motor_driver.cpp の代わりに motor_driver_seam.cpp をリンクする。差し替え用のその .cpp が MotorDriver の
 * メンバ関数を定義し、すべての呼び出しを試験が登録した MotorDriverMock に渡す。SILS と同じリンク時の差し替え
 * （simulator/sils/sim_hal/sim_motor_driver.cpp）なので、ファームのソースは変えない。
 *
 * Usage: keep the mock in the test fixture (gMock checks the expectations when the mock is destroyed) and install it
 * with ScopedMotorDriverMock, which removes it again at the end of the test.
 * 使い方: モックは試験のフィクスチャに持たせ（gMock はモックが破棄されるときに期待を照合する）、ScopedMotorDriverMock で
 * 登録する。試験の終わりに登録は外れる。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#pragma once

#include <gmock/gmock.h>

#include <array>

#include "esp_err.h"
#include "motor_driver.hpp"

namespace sf {
namespace test {

/// The calls the motor HAL receives. The duties are copied into a std::array so that matchers can compare them.
/// モータの HAL が受け取る呼び出し。duty は照合できるよう std::array に写す。
class MotorDriverMock {
public:
    MOCK_METHOD(esp_err_t, init, (const stampfly::MotorDriver::Config& config));
    MOCK_METHOD(esp_err_t, arm, ());
    MOCK_METHOD(esp_err_t, disarm, ());
    MOCK_METHOD(void, setMotorDuties, ((std::array<float, 4>) duties));
};

/// Point the seam at `mock` (nullptr removes it). A call that reaches the seam with no mock installed fails the test.
/// 差し替え用の .cpp の渡し先を `mock` にする（nullptr で外す）。モックが無いときに届いた呼び出しは試験を失敗にする。
void installMotorDriverMock(MotorDriverMock* mock);

/// Installs a mock for the lifetime of this object.
/// このオブジェクトが存在する間だけモックを登録する。
class ScopedMotorDriverMock {
public:
    explicit ScopedMotorDriverMock(MotorDriverMock& mock) { installMotorDriverMock(&mock); }
    ~ScopedMotorDriverMock() { installMotorDriverMock(nullptr); }
    ScopedMotorDriverMock(const ScopedMotorDriverMock&) = delete;
    ScopedMotorDriverMock& operator=(const ScopedMotorDriverMock&) = delete;
};

}  // namespace test
}  // namespace sf
