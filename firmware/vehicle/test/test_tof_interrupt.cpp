/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_tof_interrupt.cpp
 * @brief Host tests for the ToF GPIO1 interrupt rules (edge facts, give-up rules, `tof wait`)
 *        ToF の GPIO1 割り込みの規則（立ち下がりの事実・諦める規則・`tof wait`）のホスト試験
 *
 * EXPERIMENT ONLY (branch exp/tof-merge-20261123, not for main). Pure pieces, no ESP-IDF / FreeRTOS:
 *  1. sf::parseTofWaitArguments — show, irq, poll, and every refused form; the default read method is poll.
 *  2. sf::tofWaitChangeAllowedInState — allowed in exactly the three not-armed states (the "refused while armed" rule).
 *  3. sf::TofEdgeRecorder + sf::describeEdges — the per-sample facts: unknown wait without an edge, the wait of one edge, the
 *     baseline that moves, saturation, 32-bit wrap of time and count, an edge stamped after "ready".
 *  4. sf::TofIrqWaitMonitor — the automatic return to polling after time-outs, after noisy wake-ups, and what resets the counts.
 *  5. sf::tofWaitsOnInterrupt / sf::tofIrqStorm — when the loop waits on the interrupt at all, and the storm limit.
 *  6. The log field layout: irq_info bits agree between the policy and the wire, and the entry stays 17 bytes.
 * NOT covered here (needs the vehicle): the interrupt handler itself, the line polarity, the real timing — see
 * logs/checkout/tof_interrupt_design_20261123/README.md (steps E1-E4).
 * 実験用のみ（枝 exp/tof-merge-20261123。本線には入れない）。純粋な部品で ESP-IDF・FreeRTOS 不要:
 *  1. sf::parseTofWaitArguments — 表示・irq・poll と、拒否する形のすべて。既定の読み方は poll。
 *  2. sf::tofWaitChangeAllowedInState — ARM されていない 3 状態でだけ許可（「ARM 中は拒否」の規則）。
 *  3. sf::TofEdgeRecorder + sf::describeEdges — 標本ごとの事実: 立ち下がりが無ければ待ちは不明、立ち下がり 1 回の待ち、動く基準、
 *     飽和、時刻・回数の 32 ビットの巻き戻り、「準備完了」より後の刻印の立ち下がり。
 *  4. sf::TofIrqWaitMonitor — 時間切れ・雑音による起床の後の、定周期の確認への自動の復帰と、数をリセットするもの。
 *  5. sf::tofWaitsOnInterrupt / sf::tofIrqStorm — ループが割り込みを待つのはいつか、暴走の上限。
 *  6. ログの欄の並び: irq_info のビットが規則と電文で一致し、エントリは 17 バイトのまま。
 * ここで試験しないもの（実機が要る）: 割り込みハンドラ自体・線の極性・実際の時間。
 * logs/checkout/tof_interrupt_design_20261123/README.md（手順 E1〜E4）を参照。
 */

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "data_stream_wire.hpp"
#include "flight_state.hpp"
#include "tof_interrupt_policy.hpp"

using sf::FlightState;

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) \
    static void test_##name(); \
    static void run_##name() { \
        tests_run++; \
        printf("  [TEST] %-62s ", #name); \
        try { test_##name(); tests_passed++; printf("PASS\n"); } \
        catch (...) { tests_failed++; printf("FAIL\n"); } \
    } \
    static void test_##name()

#define ASSERT_TRUE(cond) \
    if (!(cond)) { \
        printf("FAIL: %s:%d: condition false\n", __FILE__, __LINE__); \
        throw 1; \
    }

template <size_t N>
static sf::TofWaitRequest parseWait(const char* const (&words)[N])
{
    const char* argv[2 + N + 1] = {"tof", "wait"};
    for (size_t i = 0; i < N; ++i) {
        argv[2 + i] = words[i];
    }
    return sf::parseTofWaitArguments(static_cast<int>(2 + N), argv);
}

// ----------------------------------------------------------------------------
// 1. `tof wait` arguments / 引数
// ----------------------------------------------------------------------------

TEST(no_argument_shows_the_read_method)
{
    const char* argv[] = {"tof", "wait"};
    const sf::TofWaitRequest request = sf::parseTofWaitArguments(2, argv);
    ASSERT_TRUE(request.kind == sf::TofWaitParse::Show && request.error == nullptr);
}

TEST(irq_and_poll_are_accepted)
{
    const char* const irq[] = {"irq"};
    const char* const poll[] = {"poll"};
    ASSERT_TRUE(parseWait(irq).kind == sf::TofWaitParse::Apply && parseWait(irq).mode == sf::TofReadMode::Irq);
    ASSERT_TRUE(parseWait(poll).kind == sf::TofWaitParse::Apply && parseWait(poll).mode == sf::TofReadMode::Poll);
}

TEST(anything_else_is_refused_with_a_reason)
{
    const char* const words[] = {"IRQ"};            // case matters / 大文字小文字は区別する
    const char* const number[] = {"1"};
    const char* const empty[] = {""};
    const char* const two[] = {"irq", "poll"};
    for (const sf::TofWaitRequest& request : {parseWait(words), parseWait(number), parseWait(empty), parseWait(two)}) {
        ASSERT_TRUE(request.kind == sf::TofWaitParse::Invalid && request.error != nullptr);
    }
}

TEST(the_default_read_method_is_poll)
{
    ASSERT_TRUE(static_cast<uint8_t>(sf::TofReadMode::Poll) == 0);   // zero-initialised state = the mainline way / ゼロ初期化の状態 = 本線の方法
    ASSERT_TRUE(sf::TofWaitRequest{}.mode == sf::TofReadMode::Poll);
}

// ----------------------------------------------------------------------------
// 2. Refusal while armed / ARM 中の拒否
// ----------------------------------------------------------------------------

TEST(the_change_is_allowed_only_while_the_craft_is_not_armed)
{
    const struct { FlightState state; bool allowed; } cells[] = {
        {FlightState::INIT, true},         {FlightState::IDLE_GROUND, true}, {FlightState::IDLE_HELD, true},
        {FlightState::ARMED_GROUND, false}, {FlightState::TAKEOFF, false},    {FlightState::FLYING, false},
        {FlightState::LANDING, false},      {FlightState::FLIP, false},
    };
    ASSERT_TRUE(sizeof(cells) / sizeof(cells[0]) == static_cast<size_t>(sf::FLIGHT_STATE_COUNT));
    for (const auto& cell : cells) {
        ASSERT_TRUE(sf::tofWaitChangeAllowedInState(cell.state) == cell.allowed);
        ASSERT_TRUE(cell.allowed == !sf::isArmed(cell.state));
    }
    ASSERT_TRUE(!sf::tofWaitChangeAllowedInState(static_cast<FlightState>(200)));
}

// ----------------------------------------------------------------------------
// 3. Edge facts / 立ち下がりの事実
// ----------------------------------------------------------------------------

TEST(the_recorder_keeps_the_latest_time_and_counts_edges)
{
    sf::TofEdgeRecorder recorder;
    ASSERT_TRUE(recorder.read().count == 0 && recorder.count() == 0);
    recorder.record(1000);
    recorder.record(34000);
    const sf::TofEdgeSnapshot snapshot = recorder.read();
    ASSERT_TRUE(snapshot.count == 2 && snapshot.last_us == 34000 && recorder.count() == 2);
}

TEST(no_new_edge_means_the_wait_is_unknown_and_the_count_zero)
{
    sf::TofEdgeRecorder recorder;
    recorder.record(1000);
    uint32_t baseline = 0;
    sf::describeEdges(recorder.read(), baseline, 2000);            // the sample that took the edge / 立ち下がりを取った標本
    const sf::TofEdgeFacts facts = sf::describeEdges(recorder.read(), baseline, 40000);   // the next sample, no new edge / 次の標本。新しい立ち下がり無し
    ASSERT_TRUE(facts.irq_count == 0 && facts.raw_edges == 0 && facts.edge_wait_us == sf::kTofEdgeWaitUnknown);
}

TEST(one_edge_gives_its_wait_and_moves_the_baseline)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0;
    recorder.record(100000);
    const sf::TofEdgeFacts facts = sf::describeEdges(recorder.read(), baseline, 101250);
    ASSERT_TRUE(facts.irq_count == 1 && facts.edge_wait_us == 1250 && baseline == 1);
}

TEST(several_edges_use_the_latest_and_the_count_saturates_at_63)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0;
    for (uint32_t i = 0; i < 100; ++i) {
        recorder.record(1000 + i * 10);
    }
    const sf::TofEdgeFacts facts = sf::describeEdges(recorder.read(), baseline, 5000);
    ASSERT_TRUE(facts.raw_edges == 100 && facts.irq_count == sf::kTofIrqCountMax);
    ASSERT_TRUE(facts.edge_wait_us == 5000 - (1000 + 99 * 10));
    ASSERT_TRUE(baseline == 100);
}

TEST(a_wait_beyond_65_ms_saturates_to_unknown)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0;
    recorder.record(1000);
    ASSERT_TRUE(sf::describeEdges(recorder.read(), baseline, 1000 + 65534).edge_wait_us == 65534);
    recorder.record(200000);
    ASSERT_TRUE(sf::describeEdges(recorder.read(), baseline, 200000 + 65535).edge_wait_us == sf::kTofEdgeWaitUnknown);
    recorder.record(400000);
    ASSERT_TRUE(sf::describeEdges(recorder.read(), baseline, 400000 + 1000000).edge_wait_us == sf::kTofEdgeWaitUnknown);
}

TEST(an_edge_stamped_after_ready_gives_zero_wait)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0;
    recorder.record(5010);   // arrived while the snapshot was being read / 写しを読む間に来た
    ASSERT_TRUE(sf::describeEdges(recorder.read(), baseline, 5000).edge_wait_us == 0);
}

TEST(the_32_bit_time_wrap_is_harmless)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0;
    recorder.record(0xFFFFFF00u);                      // 256 us before the wrap / 巻き戻りの 256 us 前
    const sf::TofEdgeFacts facts = sf::describeEdges(recorder.read(), baseline, 1000);   // 1000 us after the wrap / 巻き戻りの 1000 us 後
    ASSERT_TRUE(facts.edge_wait_us == 256 + 1000);
}

TEST(the_32_bit_count_wrap_is_harmless)
{
    sf::TofEdgeRecorder recorder;
    uint32_t baseline = 0xFFFFFFFFu;                   // one before the wrap / 巻き戻りの 1 つ前
    recorder.record(1000);                             // the count becomes 1, i.e. 2 edges after 0xFFFFFFFF
    const sf::TofEdgeFacts facts = sf::describeEdges(recorder.read(), baseline, 1500);
    ASSERT_TRUE(facts.raw_edges == 2 && facts.edge_wait_us == 500 && baseline == 1);
}

// ----------------------------------------------------------------------------
// 4. Give-up rules / 諦める規則
// ----------------------------------------------------------------------------

TEST(consecutive_timeouts_send_the_task_back_to_polling_at_the_documented_count)
{
    sf::TofIrqWaitMonitor monitor;
    for (uint32_t i = 1; i < sf::kTofIrqTimeoutFallbackCount; ++i) {
        ASSERT_TRUE(monitor.onTimeout() == sf::TofIrqVerdict::Continue);
    }
    ASSERT_TRUE(monitor.onTimeout() == sf::TofIrqVerdict::FallBackTimeouts);
    ASSERT_TRUE(sf::kTofIrqTimeoutFallbackCount == 5 && sf::kTofIrqWaitTimeoutMs == 40);
}

TEST(a_wake_up_resets_the_timeout_count)
{
    sf::TofIrqWaitMonitor monitor;
    for (uint32_t i = 1; i < sf::kTofIrqTimeoutFallbackCount; ++i) {
        monitor.onTimeout();
    }
    ASSERT_TRUE(monitor.onWake(true, 1) == sf::TofIrqVerdict::Continue);   // the line works / 線は働いている
    ASSERT_TRUE(monitor.timeouts() == 0);
    for (uint32_t i = 1; i < sf::kTofIrqTimeoutFallbackCount; ++i) {
        ASSERT_TRUE(monitor.onTimeout() == sf::TofIrqVerdict::Continue);   // counting from zero again / 0 から数え直し
    }
}

TEST(consecutive_noisy_wakeups_send_the_task_back_to_polling)
{
    sf::TofIrqWaitMonitor monitor;
    for (uint32_t i = 1; i < sf::kTofIrqNoiseFallbackCount; ++i) {
        ASSERT_TRUE(monitor.onWake(false, 0) == sf::TofIrqVerdict::Continue);   // woke but "not ready" / 起きたが「未完了」
    }
    ASSERT_TRUE(monitor.onWake(false, 0) == sf::TofIrqVerdict::FallBackNoise);
}

TEST(too_many_edges_with_one_sample_count_as_noise_and_a_clean_wake_clears_it)
{
    sf::TofIrqWaitMonitor monitor;
    for (uint32_t i = 1; i < sf::kTofIrqNoiseFallbackCount; ++i) {
        ASSERT_TRUE(monitor.onWake(true, sf::kTofIrqEdgesPerSampleLimit + 1) == sf::TofIrqVerdict::Continue);
    }
    ASSERT_TRUE(monitor.onWake(true, sf::kTofIrqEdgesPerSampleLimit) == sf::TofIrqVerdict::Continue);   // exactly the limit is clean / 上限ちょうどは正常
    ASSERT_TRUE(monitor.noisyWakes() == 0);
    ASSERT_TRUE(monitor.onWake(true, 0) == sf::TofIrqVerdict::Continue);
}

TEST(reset_forgets_both_counts)
{
    sf::TofIrqWaitMonitor monitor;
    monitor.onTimeout();
    monitor.onWake(false, 0);
    monitor.reset();
    ASSERT_TRUE(monitor.timeouts() == 0 && monitor.noisyWakes() == 0);
}

// ----------------------------------------------------------------------------
// 5. Waiting and storm / 待ちと暴走
// ----------------------------------------------------------------------------

TEST(the_loop_waits_on_the_interrupt_only_when_everything_allows_it)
{
    using sf::TofReadMode;
    for (int mode = 0; mode < 2; ++mode) {
        for (int ranging = 0; ranging < 2; ++ranging) {
            for (int armed = 0; armed < 2; ++armed) {
                const bool expected = (mode == 1) && ranging && armed;
                ASSERT_TRUE(sf::tofWaitsOnInterrupt(static_cast<TofReadMode>(mode), ranging != 0, armed != 0) == expected);
            }
        }
    }
}

TEST(the_storm_limit_is_exclusive_and_normal_traffic_is_far_below_it)
{
    ASSERT_TRUE(!sf::tofIrqStorm(0) && !sf::tofIrqStorm(1) && !sf::tofIrqStorm(sf::kTofIrqStormEdgeLimit));
    ASSERT_TRUE(sf::tofIrqStorm(sf::kTofIrqStormEdgeLimit + 1));
}

// ----------------------------------------------------------------------------
// 6. Log field layout / ログの欄の並び
// ----------------------------------------------------------------------------

TEST(the_irq_info_bits_agree_between_the_policy_and_the_wire)
{
    ASSERT_TRUE(sf::kTofIrqInfoLayoutBit == sf::datastream::kToFIrqInfoLayoutBit);
    ASSERT_TRUE(sf::kTofIrqInfoWokeBit == sf::datastream::kToFIrqInfoWokeBit);
    ASSERT_TRUE(sf::kTofIrqInfoCountMask == sf::datastream::kToFIrqInfoCountMask);
    ASSERT_TRUE(sf::kTofIrqCountMax == sf::kTofIrqInfoCountMask);
    ASSERT_TRUE((sf::kTofIrqInfoLayoutBit & sf::kTofIrqInfoWokeBit) == 0 && (sf::kTofIrqInfoWokeBit & sf::kTofIrqInfoCountMask) == 0);
    ASSERT_TRUE(sf::datastream::packToFIrqInfo(0, false) == 0x80);
    ASSERT_TRUE(sf::datastream::packToFIrqInfo(1, true) == 0xC1);
    ASSERT_TRUE(sizeof(sf::datastream::WireToFSample) == 17);
}

int main()
{
    printf("=== tof GPIO1 interrupt host tests (EXPERIMENT) ===\n");
    run_no_argument_shows_the_read_method();
    run_irq_and_poll_are_accepted();
    run_anything_else_is_refused_with_a_reason();
    run_the_default_read_method_is_poll();
    run_the_change_is_allowed_only_while_the_craft_is_not_armed();
    run_the_recorder_keeps_the_latest_time_and_counts_edges();
    run_no_new_edge_means_the_wait_is_unknown_and_the_count_zero();
    run_one_edge_gives_its_wait_and_moves_the_baseline();
    run_several_edges_use_the_latest_and_the_count_saturates_at_63();
    run_a_wait_beyond_65_ms_saturates_to_unknown();
    run_an_edge_stamped_after_ready_gives_zero_wait();
    run_the_32_bit_time_wrap_is_harmless();
    run_the_32_bit_count_wrap_is_harmless();
    run_consecutive_timeouts_send_the_task_back_to_polling_at_the_documented_count();
    run_a_wake_up_resets_the_timeout_count();
    run_consecutive_noisy_wakeups_send_the_task_back_to_polling();
    run_too_many_edges_with_one_sample_count_as_noise_and_a_clean_wake_clears_it();
    run_reset_forgets_both_counts();
    run_the_loop_waits_on_the_interrupt_only_when_everything_allows_it();
    run_the_storm_limit_is_exclusive_and_normal_traffic_is_far_below_it();
    run_the_irq_info_bits_agree_between_the_policy_and_the_wire();

    printf("\n=== Results: %d run, %d passed, %d failed ===\n", tests_run, tests_passed, tests_failed);
    return tests_failed == 0 ? 0 : 1;
}
