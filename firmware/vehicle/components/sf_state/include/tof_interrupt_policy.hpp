/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file tof_interrupt_policy.hpp
 * @brief Pure rules of the ToF "measurement done" interrupt experiment (GPIO1 of the VL53L3CX)
 *        ToF の「測距の完了」割り込み（VL53L3CX の GPIO1）の実験の純粋な規則
 *
 * EXPERIMENT ONLY — branch exp/tof-merge-20261123, NOT for main. Purpose: find out, on the real vehicle, when the sensor says
 * "measurement done" (the falling edge of GPIO1: bottom = GPIO6, front = GPIO8) relative to the moment the firmware notices it,
 * and whether waking TofTask by that edge and reading at once removes the wait w (0..33 ms) the 33 ms polling adds. Everything
 * here is free of ESP-IDF and FreeRTOS so the host tests (test/test_tof_interrupt.cpp) can run it:
 *   - TofEdgeRecorder: what the interrupt handler writes (time and count of the edges) and how the task reads it consistently.
 *   - describeEdges: the per-sample facts the log carries (wait from the edge to "ready confirmed", edges since the last sample).
 *   - TofIrqWaitMonitor: when the interrupt read method gives up and goes back to polling (time-outs, noise).
 *   - parseTofWaitArguments / tofWaitChangeAllowedInState: the `tof wait irq|poll` command (disarmed only).
 * How to remove: delete this file, the interrupt blocks of tof_task.cpp, the `irq` / `wait` parts of the `tof` command in
 * cli_task.cpp, the topics tof_wait_command / tof_irq_status, and the sample fields edge_wait_us / irq_count / woke_by_irq /
 * prev_clear_us (tof_sample, packet 0x53).
 * 実験用のみ — 枝 exp/tof-merge-20261123。本線には入れない。目的: 実機で、センサが「測距の完了」と言う時刻（GPIO1 の立ち下がり。
 * 下向き = GPIO6、前方 = GPIO8）が、ファームがそれに気づく時刻に対してどこにあるかを調べ、その立ち下がりで ToF のタスクを起こして
 * すぐ読むと、33 ms の定周期の確認が足す待ち w（0〜33 ms）が消えるかを確かめること。ここは ESP-IDF・FreeRTOS を含まないので、
 * ホスト試験（test/test_tof_interrupt.cpp）で動かせる:
 *   - TofEdgeRecorder: 割り込みハンドラが書くもの（立ち下がりの時刻と回数）と、タスクがそれを矛盾なく読む方法。
 *   - describeEdges: ログに載せる標本ごとの事実（立ち下がりから「準備完了の確認」までの待ち、前の標本からの回数）。
 *   - TofIrqWaitMonitor: 割り込みの読み方が諦めて定周期の確認へ戻る条件（時間切れ・雑音）。
 *   - parseTofWaitArguments / tofWaitChangeAllowedInState: 命令 `tof wait irq|poll`（DISARM のときだけ）。
 *
 * Grammar:  tof irq                 show the interrupt lines and counters
 *           tof wait                show the read method
 *           tof wait irq|poll       choose the read method (disarmed only; a power cycle returns to poll)
 *
 * @design architecture.md INV-3 — the CLI parses and asks, TofTask decides on the state and executes   [OK]
 * @design architecture.md INV-4 — the allowed states are listed per cell in toFReinitAllowedInState   [OK]
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "flight_state.hpp"
#include "tof_silence_policy.hpp"

namespace sf {

// ---------------------------------------------------------------------------------------------------------------------
// Constants / 定数
// ---------------------------------------------------------------------------------------------------------------------

/// How long the interrupt read method waits for an edge before it reads the old way [ms]. One ranging takes 33 ms, so a
/// healthy edge arrives within 33 ms of the previous clear; 40 ms leaves 7 ms for the I2C of the previous cycle.
/// 割り込みの読み方が、現状の読み方で読む前に立ち下がりを待つ時間 [ms]。測距 1 回は 33 ms なので、正常な立ち下がりは前回の
/// クリアから 33 ms 以内に来る。40 ms は前の周期の I2C の分に 7 ms の余裕を残す。
inline constexpr uint32_t kTofIrqWaitTimeoutMs = 40;

/// Consecutive time-outs after which the interrupt read method goes back to polling (5 x 40 ms = 200 ms).
/// 割り込みの読み方が定周期の確認へ戻る、連続の時間切れの回数（5 x 40 ms = 200 ms）。
inline constexpr uint32_t kTofIrqTimeoutFallbackCount = 5;

/// Consecutive noisy wake-ups after which it goes back to polling. A wake-up is noisy when the data-ready register says
/// "not ready", or when more than kTofIrqEdgesPerSampleLimit edges came with one sample.
/// 定周期の確認へ戻る、連続の雑音による起床の回数。準備完了のレジスタが「未完了」と言う起床、または 1 標本に
/// kTofIrqEdgesPerSampleLimit を超える立ち下がりが付いた起床を雑音とする。
inline constexpr uint32_t kTofIrqNoiseFallbackCount = 10;

/// Edges per sample above which the sample counts as noisy (one edge per ranging is normal).
/// これを超える立ち下がりが 1 標本に付いたら雑音とする（測距 1 回に立ち下がり 1 回が正常）。
inline constexpr uint32_t kTofIrqEdgesPerSampleLimit = 3;

/// Edges between two passes of the task loop above which the interrupt of that pin is switched off (a chattering line must
/// not fill core 0 with interrupts; a healthy line gives about 1 edge per 33 ms).
/// タスクのループの 2 周の間にこれを超える立ち下がりが来たら、そのピンの割り込みを止める（暴れる線がコア 0 を割り込みで
/// 埋めてはならない。正常な線は 33 ms に 1 回ほど）。
inline constexpr uint32_t kTofIrqStormEdgeLimit = 50;

/// edge_wait_us when no edge came with the sample (or the wait does not fit): the log marks "unknown" with the largest value.
/// 標本に立ち下がりが付かなかった（または待ちが収まらない）ときの edge_wait_us: ログは最大値で「不明」を表す。
inline constexpr uint32_t kTofEdgeWaitUnknown = 65535;

/// Most edges the log counts for one sample (6 bits of irq_info).
/// ログが 1 標本について数える立ち下がりの最大数（irq_info の 6 ビット）。
inline constexpr uint32_t kTofIrqCountMax = 63;

/// irq_info of the tof_sample entry: bit 7 = "this is the interrupt layout" (the old layout stored num_objects here, a small
/// number, so bit 7 is 0 there), bit 6 = the read was started by the interrupt wake-up, bits 0..5 = edges since the last sample.
/// tof_sample エントリの irq_info: ビット 7 =「割り込みの並び」（旧の並びはここに num_objects という小さい数を入れたので
/// ビット 7 は 0）、ビット 6 = 読みが割り込みの起床で始まった、ビット 0〜5 = 前の標本からの立ち下がりの回数。
inline constexpr uint8_t kTofIrqInfoLayoutBit = 0x80;
inline constexpr uint8_t kTofIrqInfoWokeBit   = 0x40;
inline constexpr uint8_t kTofIrqInfoCountMask = 0x3F;

/// How TofTask reads the bottom ToF. / ToF のタスクが下向き ToF を読む方法。
enum class TofReadMode : uint8_t {
    Poll = 0,   ///< every 33 ms: check data-ready, read, clear (the mainline way) / 33 ms ごとに確認・読み・クリア（本線の方法）
    Irq  = 1,   ///< wake on the GPIO1 edge, check data-ready, read at once, clear / 立ち下がりで起こし、確認し、すぐ読み、クリア
};

// ---------------------------------------------------------------------------------------------------------------------
// Edge recording / 立ち下がりの記録
// ---------------------------------------------------------------------------------------------------------------------

/// A consistent copy of the recorder. / 記録の、矛盾のない写し。
struct TofEdgeSnapshot {
    uint32_t count   = 0;   ///< edges since boot (wraps) / 起動からの立ち下がりの数（巻き戻る）
    uint32_t last_us = 0;   ///< time of the latest edge, esp_timer microseconds truncated to 32 bits / 最新の立ち下がりの時刻
};

/// What the GPIO interrupt handler writes. One writer (the handler), one reader (TofTask). 32-bit atomics only: on the
/// ESP32-S3 a 64-bit atomic is not lock-free and must not be used in an interrupt.
/// GPIO 割り込みハンドラが書くもの。書き手は 1（ハンドラ）、読み手は 1（ToF のタスク）。32 ビットの atomic だけ使う:
/// ESP32-S3 の 64 ビット atomic はロックフリーでなく、割り込みの中では使えない。
class TofEdgeRecorder {
public:
    /// Called by the interrupt handler: store the time, then count the edge (release, so a reader that sees the new count sees
    /// the new time). Nothing else happens in the handler.
    /// 割り込みハンドラが呼ぶ: 時刻を書き、その後に回数を増やす（release。新しい回数を見た読み手は新しい時刻も見る）。
    /// ハンドラの中ではこれ以外のことをしない。
    void record(uint32_t now_us)
    {
        last_us_.store(now_us, std::memory_order_relaxed);
        count_.store(count_.load(std::memory_order_relaxed) + 1u, std::memory_order_release);
    }

    /// Read count and time so that they belong to the same edge: read the count, the time, the count again, and retry if
    /// an edge arrived in between (bounded).
    /// 回数と時刻を同じ立ち下がりのものとして読む: 回数、時刻、回数をもう一度読み、間に立ち下がりが来たら読み直す（回数に上限）。
    TofEdgeSnapshot read() const
    {
        TofEdgeSnapshot snapshot;
        for (uint32_t attempt = 0; attempt < kReadRetries; ++attempt) {
            const uint32_t before = count_.load(std::memory_order_acquire);
            snapshot.last_us = last_us_.load(std::memory_order_relaxed);
            const uint32_t after = count_.load(std::memory_order_acquire);
            snapshot.count = after;
            if (before == after) {
                break;
            }
        }
        return snapshot;
    }

    /// The count only (cheap; for the storm check). / 回数だけ（軽い。雑音の暴走の確認用）。
    uint32_t count() const { return count_.load(std::memory_order_acquire); }

private:
    /// Reads retried when an edge arrives during a read (an edge needs 33 ms to come again, so 1 retry is enough; 4 is a bound).
    /// 読みの最中に立ち下がりが来たときの読み直しの回数（次の立ち下がりまで 33 ms あるので 1 回で足りる。4 は上限）。
    static constexpr uint32_t kReadRetries = 4;

    std::atomic<uint32_t> count_{0};
    std::atomic<uint32_t> last_us_{0};
};

/// The per-sample interrupt facts that go to the log. / ログへ行く、標本ごとの割り込みの事実。
struct TofEdgeFacts {
    uint32_t edge_wait_us = kTofEdgeWaitUnknown;   ///< ready_us - last edge; kTofEdgeWaitUnknown when no edge came / 準備完了 - 最後の立ち下がり。立ち下がり無しなら不明
    uint32_t irq_count    = 0;                     ///< edges since the previous sample, saturating at kTofIrqCountMax / 前の標本からの立ち下がりの数（飽和）
    uint32_t raw_edges    = 0;                     ///< the same count, not saturated (for the noise judgement) / 同じ数。飽和なし（雑音の判断用）
};

/// Describe the edges that came with the sample being read, and move the baseline to now. `ready_us` is the time "data ready" was
/// confirmed; the snapshot must be read right after it. An edge stamped after ready_us (it arrived while the snapshot was read)
/// gives wait 0. With no new edge the wait is unknown: the line was low before the last clear, so its edge is not this sample's.
/// 読んでいる標本に付いた立ち下がりを述べ、基準を現在へ進める。`ready_us` は「準備完了」を確かめた時刻で、写しはその直後に読む。
/// ready_us より後の刻印（写しを読む間に来た）は待ち 0。新しい立ち下がりが無ければ待ちは不明: 最後のクリアの前から線は Low
/// だったので、その立ち下がりはこの標本のものではない。
inline TofEdgeFacts describeEdges(const TofEdgeSnapshot& now, uint32_t& baseline_count, uint32_t ready_us)
{
    TofEdgeFacts facts;
    facts.raw_edges = now.count - baseline_count;
    baseline_count  = now.count;
    facts.irq_count = (facts.raw_edges > kTofIrqCountMax) ? kTofIrqCountMax : facts.raw_edges;
    if (facts.raw_edges == 0) {
        return facts;
    }
    const int32_t wait = static_cast<int32_t>(ready_us - now.last_us);
    if (wait < 0) {
        facts.edge_wait_us = 0;
    } else if (static_cast<uint32_t>(wait) >= kTofEdgeWaitUnknown) {
        facts.edge_wait_us = kTofEdgeWaitUnknown;   // saturated: reads as "unknown or longer than 65 ms" / 飽和: 「不明または 65 ms 超」と読む
    } else {
        facts.edge_wait_us = static_cast<uint32_t>(wait);
    }
    return facts;
}

// ---------------------------------------------------------------------------------------------------------------------
// Give-up rules of the interrupt read method / 割り込みの読み方の諦める規則
// ---------------------------------------------------------------------------------------------------------------------

/// What the monitor decided after an event. / 出来事の後のモニタの判断。
enum class TofIrqVerdict : uint8_t {
    Continue,            ///< keep the interrupt read method / 割り込みの読み方を続ける
    FallBackTimeouts,    ///< no edge for kTofIrqTimeoutFallbackCount waits in a row / 連続して立ち下がりが来なかった
    FallBackNoise,       ///< noisy wake-ups kTofIrqNoiseFallbackCount times in a row / 雑音による起床が連続した
};

/// Counts time-outs and noisy wake-ups of the interrupt read method and says when to go back to polling. Pure state machine.
/// 割り込みの読み方の時間切れと雑音による起床を数え、いつ定周期の確認へ戻すかを言う。純粋な状態機械。
class TofIrqWaitMonitor {
public:
    /// Forget the counts (call when the interrupt read method starts). / 数をリセットする（割り込みの読み方の開始時に呼ぶ）。
    void reset()
    {
        timeouts_ = 0;
        noisy_wakes_ = 0;
    }

    /// The wait ended without an edge. / 立ち下がりが来ないまま待ちが終わった。
    TofIrqVerdict onTimeout()
    {
        ++timeouts_;
        return (timeouts_ >= kTofIrqTimeoutFallbackCount) ? TofIrqVerdict::FallBackTimeouts : TofIrqVerdict::Continue;
    }

    /// An edge woke the task. `data_ready` = the data-ready register said so, `edges_with_sample` = edges since the last sample.
    /// A wake-up with data and at most kTofIrqEdgesPerSampleLimit edges is clean and clears the noise count.
    /// 立ち下がりがタスクを起こした。`data_ready` = 準備完了のレジスタがそう言った、`edges_with_sample` = 前の標本からの立ち下がり数。
    /// データがあり立ち下がりが kTofIrqEdgesPerSampleLimit 以下の起床は正常で、雑音の数をリセットする。
    TofIrqVerdict onWake(bool data_ready, uint32_t edges_with_sample)
    {
        timeouts_ = 0;   // an edge arrived: the line works / 立ち下がりが来た: 線は働いている
        const bool noisy = !data_ready || edges_with_sample > kTofIrqEdgesPerSampleLimit;
        noisy_wakes_ = noisy ? noisy_wakes_ + 1u : 0u;
        return (noisy_wakes_ >= kTofIrqNoiseFallbackCount) ? TofIrqVerdict::FallBackNoise : TofIrqVerdict::Continue;
    }

    uint32_t timeouts() const { return timeouts_; }
    uint32_t noisyWakes() const { return noisy_wakes_; }

private:
    uint32_t timeouts_ = 0;
    uint32_t noisy_wakes_ = 0;
};

/// Does the interrupt of this pin storm? `edges_since_last_check` = edges between two passes of the task loop.
/// このピンの割り込みは暴走しているか。`edges_since_last_check` = タスクのループの 2 周の間の立ち下がり数。
inline constexpr bool tofIrqStorm(uint32_t edges_since_last_check)
{
    return edges_since_last_check > kTofIrqStormEdgeLimit;
}

/// Does TofTask wait on the interrupt in this pass? Only when the interrupt method is chosen, the sensor is ranging and its
/// interrupt is armed; in every other case the loop keeps the 33 ms period untouched.
/// このループの 1 周で ToF のタスクは割り込みを待つか。割り込みの読み方が選ばれ、センサが測距中で、その割り込みが有効なときだけ。
/// それ以外はすべて、33 ms の周期をそのまま保つ。
inline constexpr bool tofWaitsOnInterrupt(TofReadMode mode, bool bottom_ranging, bool bottom_irq_armed)
{
    return mode == TofReadMode::Irq && bottom_ranging && bottom_irq_armed;
}

// ---------------------------------------------------------------------------------------------------------------------
// The `tof wait` command / 命令 `tof wait`
// ---------------------------------------------------------------------------------------------------------------------

/// What `tof wait ...` asks for. / `tof wait ...` が求めるもの。
enum class TofWaitParse : uint8_t {
    Show,      ///< `tof wait`: show the read method / 読み方を表示
    Apply,     ///< `tof wait irq|poll`: change it / 変更する
    Invalid,   ///< a malformed line: `error` says why / 形式の誤り。理由は error
};

/// Result of parseTofWaitArguments(). / parseTofWaitArguments() の結果。
struct TofWaitRequest {
    TofWaitParse kind  = TofWaitParse::Show;
    TofReadMode  mode  = TofReadMode::Poll;
    const char*  error = nullptr;   ///< static text, set when kind == Invalid / 静的な文字列。Invalid のとき設定
};

/// Parse `tof wait [irq|poll]`: argv[0] = "tof", argv[1] = "wait" (the caller checked argv[1]).
/// `tof wait [irq|poll]` を読む: argv[0] = "tof"、argv[1] = "wait"（呼び出し側が確認済み）。
inline TofWaitRequest parseTofWaitArguments(int argc, const char* const* argv)
{
    TofWaitRequest request;
    if (argc <= 2) {
        return request;   // Show
    }
    if (argc > 3) {
        request.kind  = TofWaitParse::Invalid;
        request.error = "too many arguments (tof wait [irq|poll])";
        return request;
    }
    if (std::strcmp(argv[2], "irq") == 0) {
        request.mode = TofReadMode::Irq;
    } else if (std::strcmp(argv[2], "poll") == 0) {
        request.mode = TofReadMode::Poll;
    } else {
        request.kind  = TofWaitParse::Invalid;
        request.error = "the read method must be irq or poll";
        return request;
    }
    request.kind = TofWaitParse::Apply;
    return request;
}

/// May the read method be changed in this flight state? Only while the craft is not armed (the same set as the ToF
/// re-initialisation and `tof merge`). The automatic return to polling is NOT subject to this: it touches no sensor.
/// この飛行状態で読み方を変えてよいか。機体が ARM されていない間だけ（ToF の再初期化・`tof merge` と同じ集合）。
/// 定周期の確認への自動の復帰はこの対象ではない: センサに触れないので。
///
/// @design architecture.md INV-4 — every FlightState cell is in the table of toFReinitAllowedInState   [OK]
inline constexpr bool tofWaitChangeAllowedInState(FlightState state)
{
    return toFReinitAllowedInState(state);
}

}  // namespace sf
