/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 */

/**
 * @file silence_firmware_log.hpp
 * @brief Keeps the firmware's ESP_LOGx lines out of the test output
 *        ファームの ESP_LOGx の行を試験の出力に出さない
 *
 * Include this in a test file that links the SILS log shim (simulator/sils/compat/log_shim.cpp).
 * Before the first test runs, a GoogleTest global environment (a set-up step that runs once
 * per test program) points the shim's vprintf hook at a function that prints nothing.
 * SILS のログのシム（simulator/sils/compat/log_shim.cpp）をリンクする試験ファイルで取り込む。
 * 最初の試験の前に、GoogleTest のグローバル環境（試験プログラムごとに 1 回動く準備処理）が、
 * シムの vprintf フックを何も出さない関数に向ける。
 *
 * @design coding_and_education.md §2 — Bilingual comments   [OK]
 */

#pragma once

#include <gtest/gtest.h>

#include <cstdarg>

#include <esp_log.h>

namespace sf {
namespace test {

/// A vprintf replacement that discards the line. / 行を捨てる vprintf の代用。
inline int discardLogLine(const char*, va_list)
{
    return 0;
}

/// Global environment that silences the firmware log for the whole test program.
/// 試験プログラム全体でファームのログを黙らせるグローバル環境。
class SilenceFirmwareLog : public ::testing::Environment {
public:
    void SetUp() override { esp_log_set_vprintf(discardLogLine); }
};

}  // namespace test
}  // namespace sf

namespace {
// GoogleTest takes ownership of the registered environment. / 登録した環境の所有は GoogleTest に移る。
[[maybe_unused]] ::testing::Environment* const g_silence_firmware_log =
    ::testing::AddGlobalTestEnvironment(new ::sf::test::SilenceFirmwareLog);
}  // namespace
