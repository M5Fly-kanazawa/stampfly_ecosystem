/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file tof_merge_policy.hpp
 * @brief Pure rules of the `tof merge` console command (histogram-merge setting of the VL53L3CX)
 *        `tof merge` コンソール命令（VL53L3CX のヒストグラム併合設定）の純粋な規則
 *
 * EXPERIMENT ONLY — branch exp/tof-merge-20261123, NOT for main. Purpose: change the merge settings of the ST driver on a
 * running vehicle (no re-flash) so that the delay of the downward ToF can be compared between settings on the floor. How to
 * remove: delete this file, the `tof` command in cli_task.cpp, the merge-request handling in tof_task.cpp, setHistogramMerge()
 * in vl53l3cx_wrapper.*, the topics tof_merge_command / tof_merge_status; the per-sample record (stream tof_sample, packet
 * 0x53) can stay or go separately. Design questions to settle before this goes to main:
 * logs/checkout/tof_merge_exp_20261123/README.md.
 * 実験用のみ — 枝 exp/tof-merge-20261123。本線には入れない。目的: 動作中の機体で（書き込み直しなしに）ST ドライバの併合設定を
 * 変え、床の上で設定ごとの下向き ToF の遅れを比べること。外し方: このファイル、cli_task.cpp の `tof` 命令、tof_task.cpp の
 * 併合要求の処理、vl53l3cx_wrapper.* の setHistogramMerge()、トピック tof_merge_command / tof_merge_status を消す
 * （標本ごとの記録 = ストリーム tof_sample・パケット 0x53 は別に残してよい）。本線に入れる前に決めること:
 * logs/checkout/tof_merge_exp_20261123/README.md。
 *
 * Grammar:  tof merge                         show the setting in force
 *           tof merge <max> [<threshold>] [both]
 *   max        0 = merging off, 1..6 = most frames summed (6 = the driver default, the size of its record array)
 *   threshold  RESET_MERGE_THRESHOLD, 0..kTofMergeThresholdLimit, default 15000 (the driver default)
 *   both       also apply to the front ToF (default: downward sensor only)
 *
 * @design architecture.md INV-3 — the CLI parses and asks, TofTask decides on the state and executes   [OK]
 * @design architecture.md INV-4 — the allowed states are listed per cell in toFReinitAllowedInState   [OK]
 */

#pragma once

#include <cstdint>
#include <cstring>

#include "flight_state.hpp"
#include "tof_silence_policy.hpp"

namespace sf {

/// Largest merge depth: the size of the driver's record array (VL53LX_BIN_REC_SIZE in vl53lx_ll_def.h).
/// 併合の深さの上限: ドライバの記録用配列の大きさ（vl53lx_ll_def.h の VL53LX_BIN_REC_SIZE）。
inline constexpr uint8_t kTofMergeMaxFramesLimit = 6;

/// Driver default of RESET_MERGE_THRESHOLD (vl53lx_tuning_parm_defaults.h). / RESET_MERGE_THRESHOLD のドライバ既定値。
inline constexpr uint32_t kTofMergeDefaultThreshold = 15000;

/// Largest threshold accepted. The PC bench tried 1000000 as "never reset"; anything above is refused as a typing error.
/// 受け付けるしきい値の上限。PC の台は「やり直さない」として 1000000 を試した。それ以上は入力ミスとして拒否する。
inline constexpr uint32_t kTofMergeThresholdLimit = 1000000;

/// Most digits of a number argument (kTofMergeThresholdLimit has 7). / 数の引数の最大桁数（上限は 7 桁）。
inline constexpr size_t kTofMergeMaxDigits = 7;

/// What the command line asks for. / 命令行が求めるもの。
enum class TofMergeParse : uint8_t {
    Show,      ///< `tof merge`: show the setting in force / 有効な設定を表示
    Apply,     ///< `tof merge <max> ...`: change it / 変更する
    Invalid,   ///< a malformed line: `error` says why / 形式の誤り。理由は error
};

/// Result of parseTofMergeArguments(). / parseTofMergeArguments() の結果。
struct TofMergeRequest {
    TofMergeParse kind          = TofMergeParse::Show;
    uint8_t       max_frames    = kTofMergeMaxFramesLimit;
    uint32_t      threshold     = kTofMergeDefaultThreshold;
    bool          include_front = false;
    const char*   error         = nullptr;   ///< static text, set when kind == Invalid / 静的な文字列。Invalid のとき設定
};

/// Parse a non-negative decimal integer made of digits only (no sign, no space, no 0x). Returns false for anything else,
/// including an empty string and more than kTofMergeMaxDigits digits. `negative` tells a leading '-' from other garbage.
/// 数字だけの非負の 10 進整数を読む（符号・空白・0x は不可）。それ以外は false。空文字列と kTofMergeMaxDigits 桁超も false。
/// `negative` は、先頭の '-' を他の不正と区別する。
inline bool parseTofMergeNumber(const char* text, uint32_t& value, bool& negative)
{
    negative = (text != nullptr && text[0] == '-');
    if (text == nullptr || text[0] == '\0') {
        return false;
    }
    const size_t length = std::strlen(text);
    if (length > kTofMergeMaxDigits) {
        return false;
    }
    uint32_t result = 0;
    for (size_t i = 0; i < length; ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return false;
        }
        result = result * 10u + static_cast<uint32_t>(text[i] - '0');
    }
    value = result;
    return true;
}

/// Parse the arguments of `tof merge ...`. argv[0] = "tof", argv[1] = "merge" (the caller checked argv[1]); the rest is
/// [<max> [<threshold>]] [both]. Every out-of-range or malformed value gives Invalid with a reason; nothing is clamped.
/// `tof merge ...` の引数を読む。argv[0] = "tof"、argv[1] = "merge"（呼び出し側が確認済み）。残りは
/// [<max> [<threshold>]] [both]。範囲外・形式の誤りはすべて理由つきで Invalid とし、丸めない。
inline TofMergeRequest parseTofMergeArguments(int argc, const char* const* argv)
{
    TofMergeRequest request;
    int last = argc;   // one past the last numeric argument / 最後の数の引数の次
    if (last > 2 && std::strcmp(argv[last - 1], "both") == 0) {
        request.include_front = true;
        --last;
    }
    if (last <= 2) {
        request.kind = request.include_front ? TofMergeParse::Invalid : TofMergeParse::Show;
        request.error = request.include_front ? "`both` needs a <max>" : nullptr;
        return request;
    }
    if (last > 4) {
        request.kind  = TofMergeParse::Invalid;
        request.error = "too many arguments (tof merge <max> [<threshold>] [both])";
        return request;
    }
    uint32_t max_frames = 0;
    bool negative = false;
    if (!parseTofMergeNumber(argv[2], max_frames, negative)) {
        request.kind  = TofMergeParse::Invalid;
        request.error = negative ? "<max> must not be negative" : "<max> must be a whole number 0..6";
        return request;
    }
    if (max_frames > kTofMergeMaxFramesLimit) {
        request.kind  = TofMergeParse::Invalid;
        request.error = "<max> is above 6 (the driver keeps 6 frames at most)";
        return request;
    }
    request.max_frames = static_cast<uint8_t>(max_frames);
    if (last == 4) {
        uint32_t threshold = 0;
        if (!parseTofMergeNumber(argv[3], threshold, negative)) {
            request.kind  = TofMergeParse::Invalid;
            request.error = negative ? "<threshold> must not be negative" : "<threshold> must be a whole number";
            return request;
        }
        if (threshold > kTofMergeThresholdLimit) {
            request.kind  = TofMergeParse::Invalid;
            request.error = "<threshold> is above 1000000";
            return request;
        }
        request.threshold = threshold;
    }
    request.kind = TofMergeParse::Apply;
    return request;
}

/// May the merge setting be changed in this flight state? Only while the craft is not armed (the same set as the ToF
/// re-initialisation, toFReinitAllowedInState: INIT / IDLE_GROUND / IDLE_HELD). In every armed state nothing is touched.
/// この飛行状態で併合設定を変えてよいか。機体が ARM されていない間だけ（ToF の再初期化と同じ集合
/// toFReinitAllowedInState: INIT / IDLE_GROUND / IDLE_HELD）。ARM 中のどの状態でも何も触らない。
///
/// @design architecture.md INV-4 — every FlightState cell is in the table of toFReinitAllowedInState   [OK]
inline constexpr bool tofMergeChangeAllowedInState(FlightState state)
{
    return toFReinitAllowedInState(state);
}

}  // namespace sf
