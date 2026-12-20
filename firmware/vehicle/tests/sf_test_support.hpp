/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 */

/**
 * @file sf_test_support.hpp
 * @brief Small helpers shared by the GoogleTest files: printf-style failure messages
 *        GoogleTest の試験ファイルが共有する小さな補助: printf 形式の失敗メッセージ
 *
 * Several tests describe a failure with a printf-style message (the state names reached, the
 * value seen). GoogleTest streams messages with `<<`; format() builds that text from a
 * printf format so that the messages did not have to be rewritten.
 * いくつかの試験は失敗を printf 形式のメッセージで説明する（到達した状態名、見た値など）。
 * GoogleTest は `<<` でメッセージを流すので、format() が printf の書式からその文字列を作り、
 * メッセージを書き換えずに済むようにする。
 *
 * @design coding_and_education.md §2 — Bilingual comments   [OK]
 */

#pragma once

#include <gtest/gtest.h>

#include <cstdarg>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace sf {
namespace test {

/// Build a std::string from a printf-style format.
/// printf 形式の書式から std::string を作る。
inline std::string format(const char* format_text, ...) __attribute__((format(printf, 1, 2)));

inline std::string format(const char* format_text, ...)
{
    va_list arguments;
    va_start(arguments, format_text);
    va_list arguments_copy;
    va_copy(arguments_copy, arguments);
    // First pass measures the length, second pass writes it.
    // 1 回目で長さを測り、2 回目で書き込む。
    const int length = std::vsnprintf(nullptr, 0, format_text, arguments);
    va_end(arguments);
    std::string text;
    if (length > 0) {
        text.resize(static_cast<std::size_t>(length) + 1);
        std::vsnprintf(&text[0], text.size(), format_text, arguments_copy);
        text.resize(static_cast<std::size_t>(length));
    }
    va_end(arguments_copy);
    return text;
}

}  // namespace test
}  // namespace sf

/// Fatal assertion with a printf-style message: the test ends at the first failure.
/// printf 形式のメッセージ付きの致命的な検査: 最初の失敗でその試験を終える。
#define ASSERT_MSG(condition, ...) ASSERT_TRUE(condition) << ::sf::test::format(__VA_ARGS__)

/// Non-fatal check with a printf-style message: the test goes on after a failure.
/// printf 形式のメッセージ付きの非致命的な検査: 失敗してもその試験は続ける。
#define EXPECT_MSG(condition, ...) EXPECT_TRUE(condition) << ::sf::test::format(__VA_ARGS__)

/// Fatal check usable where ASSERT_* is not (a constructor, a function that returns a value): it records
/// the failure, then throws, and GoogleTest ends the test at the throw. Only for such places; use ASSERT_MSG elsewhere.
/// ASSERT_* が使えない場所（コンストラクタ、値を返す関数）で使える致命的な検査: 失敗を記録してから例外を投げ、
/// GoogleTest が投げられた所でその試験を終える。そういう場所だけに使い、他では ASSERT_MSG を使う。
#define REQUIRE_MSG(condition, ...) \
    do { \
        if (!(condition)) { \
            ADD_FAILURE() << #condition << " -- " << ::sf::test::format(__VA_ARGS__); \
            throw std::runtime_error("REQUIRE_MSG failed"); \
        } \
    } while (0)
