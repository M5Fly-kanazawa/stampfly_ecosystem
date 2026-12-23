/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file task_halt.cpp
 * @brief Test vTaskDelay(): a delay of portMAX_DELAY throws sf::test::TaskHalted (see task_halt.hpp)
 *        試験用の vTaskDelay(): portMAX_DELAY の待ちで sf::test::TaskHalted を投げる（task_halt.hpp 参照）
 *
 * @design coding_and_education.md §2 — Bilingual comments   [OK]
 */

#include "task_halt.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" void vTaskDelay(TickType_t ticks)
{
    // A finite delay has no meaning without the RTOS scheduler; return at once.
    // 有限の待ちは RTOS のスケジューラが無いと意味を持たないので、すぐに戻る。
    if (ticks == portMAX_DELAY) {
        throw sf::test::TaskHalted();
    }
}
