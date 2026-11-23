/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_tof_merge.cpp
 * @brief Host tests for the `tof merge` command rules and the tof_sample wire entry
 *        `tof merge` 命令の規則と、tof_sample の電文エントリのホスト試験
 *
 * EXPERIMENT ONLY (branch exp/tof-merge-20261123, not for main). Pure pieces, no ESP-IDF / FreeRTOS:
 *  1. sf::parseTofMergeArguments — every accepted form and every refused value (out of range, negative, not a number).
 *  2. sf::tofMergeChangeAllowedInState — allowed in exactly the three not-armed states, refused in every armed state
 *     (the "refused while armed" rule; TofTask calls this function when it executes a request).
 *  3. sf::datastream::toWireToFSample — layout, scales, saturation, the stamp relation ready = timestamp - processing.
 * Own TEST/ASSERT framework and main(), same pattern as test_tof_silence.cpp.
 *
 * 実験用のみ（枝 exp/tof-merge-20261123。本線には入れない）。純粋な部品で ESP-IDF・FreeRTOS 不要:
 *  1. sf::parseTofMergeArguments — 受理する形と、拒否する値（範囲外・負・数でない）のすべて。
 *  2. sf::tofMergeChangeAllowedInState — ARM されていない 3 状態でだけ許可、ARM 中のどの状態でも拒否
 *     （「ARM 中は拒否」の規則。TofTask が要求を実行するときにこの関数を呼ぶ）。
 *  3. sf::datastream::toWireToFSample — 並び・尺度・飽和・刻印の関係（準備完了の時刻 = timestamp - processing）。
 * test_tof_silence.cpp と同じ自前の TEST/ASSERT フレームワークと main()。
 */

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "data_stream_wire.hpp"
#include "flight_state.hpp"
#include "tof_merge_policy.hpp"

using sf::FlightState;
using sf::TofMergeParse;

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

/// Parse "tof merge a b c" given as a list of words after "merge". / "merge" の後の語の並びから読む。
template <size_t N>
static sf::TofMergeRequest parse(const char* const (&words)[N])
{
    const char* argv[2 + N + 1] = {"tof", "merge"};
    for (size_t i = 0; i < N; ++i) {
        argv[2 + i] = words[i];
    }
    return sf::parseTofMergeArguments(static_cast<int>(2 + N), argv);
}

static sf::TofMergeRequest parseNoArguments()
{
    const char* argv[] = {"tof", "merge"};
    return sf::parseTofMergeArguments(2, argv);
}

// ----------------------------------------------------------------------------
// 1. Arguments / 引数
// ----------------------------------------------------------------------------

TEST(no_arguments_shows_the_setting)
{
    const sf::TofMergeRequest request = parseNoArguments();
    ASSERT_TRUE(request.kind == TofMergeParse::Show);
}

TEST(max_alone_uses_the_driver_default_threshold_and_the_bottom_sensor_only)
{
    const char* const words[] = {"3"};
    const sf::TofMergeRequest request = parse(words);
    ASSERT_TRUE(request.kind == TofMergeParse::Apply);
    ASSERT_TRUE(request.max_frames == 3);
    ASSERT_TRUE(request.threshold == sf::kTofMergeDefaultThreshold);
    ASSERT_TRUE(!request.include_front);
}

TEST(every_depth_from_0_to_6_is_accepted)
{
    const char* const texts[] = {"0", "1", "2", "3", "4", "5", "6"};
    for (uint8_t depth = 0; depth <= sf::kTofMergeMaxFramesLimit; ++depth) {
        const char* const words[] = {texts[depth]};
        const sf::TofMergeRequest request = parse(words);
        ASSERT_TRUE(request.kind == TofMergeParse::Apply && request.max_frames == depth);
    }
}

TEST(threshold_and_both_in_every_combination)
{
    const char* const with_threshold[] = {"2", "3000"};
    sf::TofMergeRequest request = parse(with_threshold);
    ASSERT_TRUE(request.kind == TofMergeParse::Apply && request.max_frames == 2 && request.threshold == 3000 && !request.include_front);

    const char* const with_both[] = {"2", "both"};
    request = parse(with_both);
    ASSERT_TRUE(request.kind == TofMergeParse::Apply && request.threshold == sf::kTofMergeDefaultThreshold && request.include_front);

    const char* const with_both_and_threshold[] = {"0", "0", "both"};
    request = parse(with_both_and_threshold);
    ASSERT_TRUE(request.kind == TofMergeParse::Apply && request.max_frames == 0 && request.threshold == 0 && request.include_front);

    const char* const largest[] = {"6", "1000000"};
    request = parse(largest);
    ASSERT_TRUE(request.kind == TofMergeParse::Apply && request.threshold == sf::kTofMergeThresholdLimit);
}

TEST(values_above_the_driver_record_array_are_refused)
{
    const char* const seven[] = {"7"};
    ASSERT_TRUE(parse(seven).kind == TofMergeParse::Invalid);
    const char* const large[] = {"255"};
    ASSERT_TRUE(parse(large).kind == TofMergeParse::Invalid);
    const char* const wrap_attempt[] = {"256"};   // would be 0 as a uint8_t / uint8_t なら 0 になる値
    ASSERT_TRUE(parse(wrap_attempt).kind == TofMergeParse::Invalid);
    const char* const huge[] = {"99999999999"};
    ASSERT_TRUE(parse(huge).kind == TofMergeParse::Invalid);
}

TEST(negative_and_malformed_numbers_are_refused_with_a_reason)
{
    const char* const negative[] = {"-1"};
    sf::TofMergeRequest request = parse(negative);
    ASSERT_TRUE(request.kind == TofMergeParse::Invalid && request.error != nullptr);
    ASSERT_TRUE(std::strstr(request.error, "negative") != nullptr);

    const char* const bad_words[][1] = {{"3x"}, {"x"}, {""}, {"0x3"}, {"+3"}, {"3.0"}, {"1e1"}, {" 3"}, {"both"}};
    for (const auto& words : bad_words) {
        request = parse(words);
        ASSERT_TRUE(request.kind == TofMergeParse::Invalid && request.error != nullptr);
    }
}

TEST(threshold_out_of_range_or_malformed_is_refused)
{
    const char* const above[] = {"3", "1000001"};
    ASSERT_TRUE(parse(above).kind == TofMergeParse::Invalid);
    const char* const negative[] = {"3", "-5"};
    ASSERT_TRUE(parse(negative).kind == TofMergeParse::Invalid);
    const char* const letters[] = {"3", "abc"};
    ASSERT_TRUE(parse(letters).kind == TofMergeParse::Invalid);
    const char* const too_long[] = {"3", "00000000"};   // 8 digits / 8 桁
    ASSERT_TRUE(parse(too_long).kind == TofMergeParse::Invalid);
}

TEST(misplaced_both_and_extra_words_are_refused)
{
    const char* const both_alone[] = {"both"};
    ASSERT_TRUE(parse(both_alone).kind == TofMergeParse::Invalid);
    const char* const both_first[] = {"both", "3"};
    ASSERT_TRUE(parse(both_first).kind == TofMergeParse::Invalid);
    const char* const too_many[] = {"3", "3000", "both", "x"};
    ASSERT_TRUE(parse(too_many).kind == TofMergeParse::Invalid);
    const char* const too_many_numbers[] = {"3", "3000", "5"};
    ASSERT_TRUE(parse(too_many_numbers).kind == TofMergeParse::Invalid);
}

TEST(the_limits_are_the_documented_numbers)
{
    // The driver's record array holds 6 frames (VL53LX_BIN_REC_SIZE), its default threshold is 15000. The check against the
    // driver itself is the static_assert block at the top of vl53l3cx_wrapper.cpp (this host test cannot see the driver); here
    // the policy's own copies are pinned to the same numbers.
    // ドライバの記録配列は 6 フレーム（VL53LX_BIN_REC_SIZE）、既定のしきい値は 15000。ドライバ自身との照合は
    // vl53l3cx_wrapper.cpp の先頭の static_assert（このホスト試験はドライバを見られない）。ここでは規則側の写しを同じ数に固定する。
    ASSERT_TRUE(sf::kTofMergeMaxFramesLimit == 6);
    ASSERT_TRUE(sf::kTofMergeDefaultThreshold == 15000);
}

// ----------------------------------------------------------------------------
// 2. Refused while armed / ARM 中は拒否
// ----------------------------------------------------------------------------

TEST(the_change_is_allowed_only_while_the_craft_is_not_armed)
{
    const struct { FlightState state; bool allowed; } cells[] = {
        {FlightState::INIT, true},         {FlightState::IDLE_GROUND, true}, {FlightState::IDLE_HELD, true},
        {FlightState::ARMED_GROUND, false}, {FlightState::TAKEOFF, false},    {FlightState::FLYING, false},
        {FlightState::LANDING, false},      {FlightState::FLIP, false},
    };
    ASSERT_TRUE(sizeof(cells) / sizeof(cells[0]) == static_cast<size_t>(sf::FLIGHT_STATE_COUNT));   // every state is listed / 全状態を列挙
    for (const auto& cell : cells) {
        ASSERT_TRUE(sf::tofMergeChangeAllowedInState(cell.state) == cell.allowed);
        ASSERT_TRUE(cell.allowed == !sf::isArmed(cell.state));
    }
    ASSERT_TRUE(!sf::tofMergeChangeAllowedInState(static_cast<FlightState>(200)));   // an unknown value is refused / 未知の値は拒否
}

// ----------------------------------------------------------------------------
// 3. tof_sample wire entry / tof_sample の電文エントリ
// ----------------------------------------------------------------------------

TEST(the_wire_entry_has_the_documented_layout)
{
    using sf::datastream::WireToFSample;
    ASSERT_TRUE(sizeof(WireToFSample) == 17);
    ASSERT_TRUE(offsetof(WireToFSample, timestamp_us) == 0 && offsetof(WireToFSample, processing_us) == 4);
    ASSERT_TRUE(offsetof(WireToFSample, stream_count) == 6 && offsetof(WireToFSample, edge_wait_us) == 7);
    ASSERT_TRUE(offsetof(WireToFSample, irq_info) == 9);
    ASSERT_TRUE(offsetof(WireToFSample, range_status) == 10 && offsetof(WireToFSample, signal_q) == 11);
    ASSERT_TRUE(offsetof(WireToFSample, ambient_q) == 13 && offsetof(WireToFSample, prev_clear_us) == 15);
    ASSERT_TRUE(sf::datastream::kPktToFSample == 0x53);
}

TEST(the_wire_entry_carries_the_snapshot_values_and_the_scales)
{
    sf::SensorSnapshot snap = {};
    snap.tof_timestamp     = 5000000;
    snap.tof_processing_us = 7300;
    snap.tof_stream_count  = 201;
    snap.tof_edge_wait_us  = 1250;
    snap.tof_irq_count     = 1;
    snap.tof_woke_by_irq   = true;
    snap.tof_prev_clear_us = 2100;
    snap.tof_status        = 0;
    snap.tof_signal_rate   = 3.5f;     // x256 = 896
    snap.tof_ambient_rate  = 0.125f;   // x256 = 32
    snap.tof_sigma_mm      = 2.25f;    // no longer on the wire (the sigma slot is prev_clear_us) / もう電文に無い（sigma の枠は prev_clear_us）
    const sf::datastream::WireToFSample wire = sf::datastream::toWireToFSample(snap);
    ASSERT_TRUE(wire.timestamp_us == 5000000 && wire.processing_us == 7300);
    ASSERT_TRUE(wire.stream_count == 201 && wire.edge_wait_us == 1250 && wire.prev_clear_us == 2100);
    ASSERT_TRUE(wire.irq_info == (0x80 | 0x40 | 1));   // layout bit, woke by interrupt, one edge / 並びのビット、割り込みで起床、立ち下がり 1 回
    ASSERT_TRUE(wire.signal_q == 896 && wire.ambient_q == 32);
    ASSERT_TRUE(wire.timestamp_us - wire.processing_us == 5000000 - 7300);   // ready_us on the PC side / PC 側の ready_us
}

TEST(the_wire_entry_saturates_and_never_wraps)
{
    sf::SensorSnapshot snap = {};
    snap.tof_processing_us = 70000;     // above 65535
    snap.tof_signal_rate   = 1000.0f;   // x256 above 65535
    snap.tof_ambient_rate  = -1.0f;     // negative: 0
    snap.tof_edge_wait_us  = 100000;    // above 65535
    snap.tof_prev_clear_us = 70000;     // above 65535
    snap.tof_irq_count     = 200;       // above the 6-bit field
    sf::datastream::WireToFSample wire = sf::datastream::toWireToFSample(snap);
    ASSERT_TRUE(wire.processing_us == 65535 && wire.signal_q == 65535 && wire.ambient_q == 0);
    ASSERT_TRUE(wire.edge_wait_us == 65535 && wire.prev_clear_us == 65535);
    ASSERT_TRUE(wire.irq_info == (0x80 | 0x3F));   // the count saturates inside its 6 bits, the flag bits stay clean / 数は 6 ビットの中で飽和し、フラグのビットは汚れない

    snap.tof_signal_rate = std::nanf("");   // a NaN gives 0, not garbage / NaN はゴミでなく 0
    wire = sf::datastream::toWireToFSample(snap);
    ASSERT_TRUE(wire.signal_q == 0);
}

int main()
{
    printf("=== tof merge / tof_sample host tests (EXPERIMENT) ===\n");
    run_no_arguments_shows_the_setting();
    run_max_alone_uses_the_driver_default_threshold_and_the_bottom_sensor_only();
    run_every_depth_from_0_to_6_is_accepted();
    run_threshold_and_both_in_every_combination();
    run_values_above_the_driver_record_array_are_refused();
    run_negative_and_malformed_numbers_are_refused_with_a_reason();
    run_threshold_out_of_range_or_malformed_is_refused();
    run_misplaced_both_and_extra_words_are_refused();
    run_the_limits_are_the_documented_numbers();
    run_the_change_is_allowed_only_while_the_craft_is_not_armed();
    run_the_wire_entry_has_the_documented_layout();
    run_the_wire_entry_carries_the_snapshot_values_and_the_scales();
    run_the_wire_entry_saturates_and_never_wraps();

    printf("\n=== Results: %d run, %d passed, %d failed ===\n", tests_run, tests_passed, tests_failed);
    return tests_failed == 0 ? 0 : 1;
}
