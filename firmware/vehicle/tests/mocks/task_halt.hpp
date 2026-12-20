/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file task_halt.hpp
 * @brief Turns the firmware's "halt this task forever" into an exception a test can catch
 *        ファームの「このタスクを永久に止める」を、試験が捕まえられる例外にする
 *
 * The firmware stops a task that cannot go on with `for (;;) vTaskDelay(portMAX_DELAY);` (for example
 * Actuator::init() when the motor HAL fails). On the host that loop would never end. task_halt.cpp defines
 * vTaskDelay(): a delay of portMAX_DELAY throws TaskHalted, so a test can check that the halt happens with
 * EXPECT_THROW. Any other delay returns at once.
 * ファームは続けられないタスクを `for (;;) vTaskDelay(portMAX_DELAY);` で止める（例: モータの HAL が失敗したときの
 * Actuator::init()）。ホストではこのループが終わらない。task_halt.cpp が vTaskDelay() を定義し、portMAX_DELAY の
 * 待ちで TaskHalted を投げる。試験はその停止を EXPECT_THROW で確かめられる。それ以外の待ちはすぐに戻る。
 *
 * Link task_halt.cpp only into programs whose firmware sources call vTaskDelay() for nothing but such a halt.
 * The exception leaves through an extern "C" function: GCC and Clang allow that; MSVC needs /EHs instead of /EHsc.
 * task_halt.cpp は、ファームのソースがこの停止のためだけに vTaskDelay() を呼ぶプログラムにだけリンクする。
 * 例外は extern "C" の関数を通って抜ける。GCC と Clang はこれを許す。MSVC では /EHsc でなく /EHs が要る。
 *
 * @design hardware_init.md §5 — Critical failures stop the boot   [OK]
 * @design coding_and_education.md §2 — Bilingual comments          [OK]
 */

#pragma once

#include <stdexcept>

namespace sf {
namespace test {

/// Thrown by the test vTaskDelay() when firmware code halts its task with portMAX_DELAY.
/// ファームのコードが portMAX_DELAY でタスクを止めたときに、試験用の vTaskDelay() が投げる。
class TaskHalted : public std::runtime_error {
public:
    TaskHalted() : std::runtime_error("vTaskDelay(portMAX_DELAY): the task halted") {}
};

}  // namespace test
}  // namespace sf
