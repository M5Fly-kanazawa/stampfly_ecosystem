/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file api_show.hpp
 * @brief `show ...` lines of the network API that do not fly: upload, check, report
 *        ネットワーク API の `show ...` の行のうち、飛行しないもの: 転送・検査・報告
 *
 * @design detailed_design.md §9 — show flight, upload   [OK]
 */

#pragma once

#include <cstddef>

namespace api_show {

/// Find the storage. Call once from ApiTask. / 保存場所を見つける。ApiTask から 1 回呼ぶ。
void init();

/// Write the answer to `show begin|data|commit|?` or `show result?` into `answer`. Returns false for any other line.
/// `may_write` is false while the craft is armed or a show runs: the flash must not be written then.
/// `show begin|data|commit|?` と `show result?` への答えを `answer` に書く。ほかの行なら false。
/// `may_write` は、機体が ARM 中か演技中なら false: そのときフラッシュに書いてはならない。
bool handleLine(const char* line, bool may_write, char* answer, size_t answer_size);

/// Reason why the stored file cannot be flown, or nullptr. / 保存したファイルを飛ばせない理由。なければ nullptr。
const char* storedFileProblem();

}  // namespace api_show
