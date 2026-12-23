/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_tof_health.cpp
 * @brief Host tests for the ToF re-acquisition judgement (the silence episode, the stale status, the mode refusal)
 *        ToF 取り込み直しの判定のホスト試験（出力停止のエピソード、古い状態、モード拒否）
 *
 * Pure pieces, no ESP-IDF / FreeRTOS:
 *  1. sf::ToFHealthTracker — "the estimator has re-acquired the ToF" (N adopted samples with a small
 *     innovation AND the ToF samples arriving without a break for kTofAliveMinUs), the stuck-invalid verdict while flying,
 *     the one-shot re-acquisition request, losses incl. silences beyond 36 / 72 minutes.
 *  2. sf::judgeToFSilenceReason — every cell of the verdict Failsafe publishes.
 *  3. sf::FailsafeStatusGuard — a failsafe_status nobody refreshes reads as silent.
 *  4. sf::decideToFModeRefusal / sf::toFSilenceRefusesArm — the "consume the edge in flight" rule
 *     and the ARM refusal in every mode.
 * GoogleTest (TEST, ASSERT_*), linked to gtest_main.
 *
 * @design architecture.md INV-4 — every (state x input) cell of the table is checked  [OK]
 * @design detailed_design.md §3.1 — ToF silent rows, 注 12                            [OK]
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "data_types.hpp"
#include "failsafe_status_guard.hpp"
#include "flight_limits.hpp"
#include "flight_state.hpp"
#include "tof_health_tracker.hpp"
#include "tof_silence_policy.hpp"

using sf::FlightMode;
using sf::FlightState;
using sf::ToFHealthTracker;
using sf::ToFModeRefusal;
using sf::InvalidSampleMeaning;
using sf::ToFFlightPhase;
using sf::ToFSampleFacts;
using sf::ToFSilenceReason;

static constexpr uint32_t kSamplePeriodUs = 33333;   // ~30 Hz ToF / 約 30 Hz の ToF


/// Where the craft is while the samples arrive. / サンプルが届く間の機体の状況。
struct Scene {
    ToFFlightPhase phase              = ToFFlightPhase::Ground;
    float          rise_m             = 0.0f;       // estimated rise since the craft last rested [m] / 最後の静止からの上昇量の推定 [m]
    uint32_t       takeoff_elapsed_us = 0;          // time since TAKEOFF was entered [us] / TAKEOFF に入ってからの時間 [us]
    float          distance_m         = 0.5f;       // distance of a VALID sample [m] / 有効サンプルの距離 [m]
};

static Scene sceneOf(ToFFlightPhase phase, float rise_m = 0.0f, uint32_t takeoff_elapsed_us = 0)
{
    Scene scene;
    scene.phase              = phase;
    scene.rise_m             = rise_m;
    scene.takeoff_elapsed_us = takeoff_elapsed_us;
    return scene;
}

/// A tracker driven like ImuTask drives it: tick() every 2.5 ms, onSample() every ~33 ms.
/// ImuTask が駆動するのと同じ形で駆動する追跡器: tick() は 2.5 ms ごと、onSample() は約 33 ms ごと。
struct Rig {
    ToFHealthTracker tracker;
    uint32_t now_us = 1000000;   // arbitrary non-zero start / 任意の 0 でない開始時刻
    uint32_t reacquire_requests = 0;   // times needsReacquire(valid) returned true / needsReacquire(valid) が true を返した回数

    // Advance the clock by `duration_us`, delivering samples every period when `deliver` is true.
    // 時計を duration_us 進める。deliver が true なら周期ごとにサンプルを届ける。
    void runIn(const Scene& scene, uint32_t duration_us, bool deliver, bool valid, bool adopted, float innovation_m)
    {
        uint32_t next_sample_us = now_us;
        const uint32_t end_us = now_us + duration_us;
        while (now_us < end_us) {
            tracker.tick(now_us);
            if (deliver && now_us >= next_sample_us) {
                if (tracker.needsReacquire(valid)) ++reacquire_requests;   // consumed here like ImuTask does / ImuTask と同じくここで消費
                ToFSampleFacts facts = {now_us, valid, adopted, innovation_m, scene.distance_m,
                                        scene.phase, scene.rise_m, scene.takeoff_elapsed_us};
                tracker.onSample(now_us, facts);
                next_sample_us += kSamplePeriodUs;
            }
            now_us += 2500;
        }
    }
    // `flying` = the old two-way split: FLYING or resting on the ground. / 旧来の二分: FLYING か地上静止。
    void run(uint32_t duration_us, bool deliver, bool valid, bool adopted, float innovation_m, bool flying)
    {
        runIn(sceneOf(flying ? ToFFlightPhase::Flying : ToFFlightPhase::Ground), duration_us, deliver, valid, adopted,
              innovation_m);
    }
    // Only invalid samples, in `scene`. / 無効サンプルだけを `scene` で。
    void invalidIn(const Scene& scene, uint32_t duration_us) { runIn(scene, duration_us, true, false, false, 0.0f); }
    void agree(uint32_t duration_us) { run(duration_us, true, true, true, 0.01f, false); }
    // Valid samples the estimator rejects for a large innovation (0.6 m), in `scene`. / 推定器が大きなイノベーション（0.6 m）で棄却する有効サンプルを `scene` で。
    void rejectedIn(const Scene& scene, uint32_t duration_us) { runIn(scene, duration_us, true, true, false, 0.6f); }
    // Valid samples the estimator adopts with a small innovation, in `scene`. / 推定器が小さなイノベーションで採用する有効サンプルを `scene` で。
    void adoptedIn(const Scene& scene, uint32_t duration_us) { runIn(scene, duration_us, true, true, true, 0.01f); }
};

/// A scene in the air with the ToF reading `distance_m`. / ToF が `distance_m` を読む空中の場面。
static Scene airScene(ToFFlightPhase phase, float distance_m)
{
    Scene scene = sceneOf(phase);
    scene.distance_m = distance_m;
    return scene;
}

// ----------------------------------------------------------------------------
// 1. Tracker / 追跡器
// ----------------------------------------------------------------------------

TEST(TofHealth, boot_is_not_reliable_until_alive_for_one_second_with_enough_agreement)
{
    Rig rig;
    rig.agree(400000);   // 0.4 s: enough samples (12) but the unbroken time is too short / 0.4 s: サンプルは足りる（12 個）が途切れず届いた時間が短い
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    rig.agree(700000);   // total 1.1 s / 合計 1.1 s
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, arrival_alone_proves_nothing_the_estimator_must_adopt_with_small_innovation)
{
    Rig rig;
    rig.run(2000000, true, true, false, 1.2f, false);   // valid samples, all gated out / 有効だが全て棄却
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    rig.run(2000000, true, true, true, 0.5f, false);    // adopted, but innovation 0.5 m: not "small" / 採用されたが 0.5 m は「小さく」ない
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    rig.agree(1500000);                                  // the estimator now agrees / 推定器が一致するようになった
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, a_large_innovation_breaks_the_streak_but_not_a_reliable_verdict)
{
    Rig rig;
    rig.agree(1500000);
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.run(100000, true, true, true, 0.4f, false);   // a disagreement mid-flight (maneuver) / 飛行中の不一致（機動）
    ASSERT_TRUE(rig.tracker.altitudeReliable());       // latched: only a LOSS clears it / ラッチ: 「喪失」だけが解除する
}

TEST(TofHealth, silence_is_a_loss_and_recovery_needs_the_full_episode)
{
    Rig rig;
    rig.agree(1500000);
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.run(400000, false, false, false, 0.0f, false);   // 0.4 s without a sample (> 0.3 s) / 0.4 s サンプル無し（0.3 s 超）
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    rig.agree(500000);                                    // samples are back; 0.5 s unbroken / サンプルが戻った。途切れず 0.5 s
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    rig.agree(700000);                                    // 1.2 s unbroken and > 10 agreeing samples / 途切れず 1.2 s、一致 10 個超
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, a_flickering_sensor_never_reaches_reliable)
{
    // Arriving for 0.5 s, silent for 0.4 s, repeated: the unbroken-arrival time restarts at every return.
    // 0.5 s 届き、0.4 s 停止の繰り返し: 途切れず届く時間は復帰ごとにやり直し。
    Rig rig;
    rig.agree(1500000);
    for (int i = 0; i < 10; ++i) {
        rig.run(400000, false, false, false, 0.0f, false);
        rig.agree(500000);
        ASSERT_TRUE(!rig.tracker.altitudeReliable());
    }
}

TEST(TofHealth, a_gap_just_below_the_silence_threshold_is_not_a_loss)
{
    Rig rig;
    rig.agree(1500000);
    rig.run(250000, false, false, false, 0.0f, false);   // 0.25 s < 0.3 s
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, reacquire_is_requested_once_for_the_first_valid_sample_after_a_loss)
{
    Rig rig;
    rig.agree(1500000);
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.run(400000, false, false, false, 0.0f, false);   // loss
    rig.tracker.tick(rig.now_us);
    ASSERT_TRUE(!rig.tracker.needsReacquire(false));      // an invalid sample does not consume it / 無効サンプルは消費しない
    ASSERT_TRUE(rig.tracker.needsReacquire(true));        // the first valid one does / 最初の有効サンプルが消費する
    ASSERT_TRUE(!rig.tracker.needsReacquire(true));       // once only / 1 回だけ
}

TEST(TofHealth, silence_longer_than_36_and_72_minutes_is_still_a_loss)
{
    // SilenceWatch saturates, so the tracker cannot read a very long silence as healthy.
    // SilenceWatch が飽和するので、追跡器が非常に長い出力停止を健全と読むことはない。
    for (uint32_t minutes : {40u, 80u}) {
        Rig rig;
        rig.agree(1500000);
        ASSERT_TRUE(rig.tracker.altitudeReliable());
        // Observe every second (callers observe continuously) for `minutes` minutes. / 毎秒観測する。
        for (uint32_t s = 0; s < minutes * 60u; ++s) {
            rig.now_us += 1000000u;
            rig.tracker.tick(rig.now_us);
        }
        ASSERT_TRUE(!rig.tracker.altitudeReliable());
    }
}

TEST(TofHealth, invalid_samples_on_the_ground_are_normal_and_count_as_agreement)
{
    Rig rig;
    rig.run(1500000, true, false, false, 0.0f, false);   // below the minimum range, not flying / 最小レンジ未満、飛行中でない
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    ASSERT_TRUE(!rig.tracker.invalidStuck());
}

TEST(TofHealth, only_invalid_samples_while_flying_become_stuck_after_the_persist_time)
{
    Rig rig;
    rig.agree(1500000);
    rig.run(sf::limits::kTofInvalidPersistUs - 100000, true, false, false, 0.0f, true);
    ASSERT_TRUE(!rig.tracker.invalidStuck());
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.run(200000, true, false, false, 0.0f, true);
    ASSERT_TRUE(rig.tracker.invalidStuck());
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
}

TEST(TofHealth, a_valid_sample_inside_the_invalid_run_restarts_the_timer)
{
    Rig rig;
    rig.agree(1500000);
    for (int i = 0; i < 5; ++i) {
        rig.run(400000, true, false, false, 0.0f, true);   // 0.4 s invalid
        rig.run(100000, true, true, true, 0.01f, true);    // a valid sample
        ASSERT_TRUE(!rig.tracker.invalidStuck());
    }
}

TEST(TofHealth, stuck_ends_with_a_valid_sample_and_the_altitude_must_be_re_acquired)
{
    Rig rig;
    rig.agree(1500000);
    rig.run(700000, true, false, false, 0.0f, true);
    ASSERT_TRUE(rig.tracker.invalidStuck());
    rig.run(30000, true, true, true, 0.01f, true);         // ONE valid sample again, innovation small / 有効サンプル「1 つ」が再び、イノベーション小
    ASSERT_TRUE(!rig.tracker.invalidStuck());
    ASSERT_TRUE(!rig.tracker.altitudeReliable());           // not yet: the episode ends on agreement + continuous arrival / まだ: 一致と連続到着でエピソードが終わる
    ASSERT_TRUE(rig.tracker.needsReacquire(true));           // and the estimator is asked to re-acquire / 推定器に取り込み直しを求める
    rig.run(1500000, true, true, true, 0.01f, true);
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, stuck_on_the_ground_is_not_started_and_a_started_one_survives_the_landing)
{
    // On the ground the invalid run does not even start...
    // 地上では無効の連続は始まりもしない…
    Rig fresh;
    fresh.agree(1500000);
    fresh.run(2000000, true, false, false, 0.0f, false);
    ASSERT_TRUE(!fresh.tracker.invalidStuck());
    // ...but a stuck verdict reached while flying is kept through the landing (until a valid
    // sample or the disarm), so the blind landing is not cut short by the state change.
    // …が、飛行中に成立した継続判定は着陸の間も保つ（有効サンプルか DISARM まで）。状態が変わっても
    // ToF なしの着陸が打ち切られない。
    Rig rig;
    rig.agree(1500000);
    rig.run(700000, true, false, false, 0.0f, true);
    ASSERT_TRUE(rig.tracker.invalidStuck());
    rig.invalidIn(sceneOf(ToFFlightPhase::Landing), 1000000);   // LANDING, last valid 0.5 m: counts, stays stuck / 最後の有効値 0.5 m: 数える、継続のまま
    ASSERT_TRUE(rig.tracker.invalidStuck());
    rig.invalidIn(sceneOf(ToFFlightPhase::Ground), 1000000);    // after touchdown: the verdict is kept until the disarm / 接地後: DISARM まで保つ
    ASSERT_TRUE(rig.tracker.invalidStuck());
    rig.tracker.onDisarm();
    ASSERT_TRUE(!rig.tracker.invalidStuck());
}

TEST(TofHealth, trust_returns_after_an_invalid_only_flight_even_when_the_stream_is_older_than_the_clock_range)
{
    // The ToF has been delivering samples for longer than 2^31 us (35.8 min), and than 2^32 us (71.6 min) in the second case, with
    // continuous samples. A flight then ends in the "invalid only" verdict, the craft is disarmed, and the ground samples
    // agree again: the ToF must be used again with them (a stream that keeps arriving keeps arriving; no new silence happened).
    // ToF は連続したサンプルで 2^31 us（35.8 分）より長く、2 つ目の場合は 2^32 us（71.6 分）より長く届き続けている。その後の飛行が
    // 「無効サンプルだけ」の判定で終わり、DISARM し、地上のサンプルがまた一致する: 信頼は一緒に戻らなければならない
    // （届き続けているストリームは届き続ける。新しい出力停止は起きていない）。
    constexpr uint32_t kChunkUs = 100000000u;   // [us] 100 s per step, so the end time never wraps inside run() / 1 回 100 s（run() の中で終了時刻が巻き戻らないように）
    for (uint32_t chunks : {22u, 43u, 44u}) {   // 2200 s > 2^31 us; 4300 s and 4400 s straddle 2^32 us (4295 s) / 2200 s は 2^31 us 超、4300・4400 s は 2^32 us（4295 s）をまたぐ
        Rig rig;
        rig.agree(1500000);
        ASSERT_TRUE(rig.tracker.altitudeReliable());
        for (uint32_t i = 0; i < chunks; ++i) {
            rig.agree(kChunkUs);
            ASSERT_TRUE(rig.tracker.altitudeReliable());   // continuous samples: never a loss / 連続したサンプル: 喪失にならない
        }
        rig.run(700000, true, false, false, 0.0f, true);   // flying, invalid samples only / 飛行中、無効サンプルだけ
        ASSERT_TRUE(rig.tracker.invalidStuck());
        ASSERT_TRUE(!rig.tracker.altitudeReliable());
        rig.tracker.onDisarm();
        rig.run(1500000, true, false, false, 0.0f, false);   // on the ground: invalid = below the minimum range = agreement / 地上: 無効 = 最小レンジ未満 = 一致
        ASSERT_TRUE(rig.tracker.altitudeReliable());
    }
}

// ----------------------------------------------------------------------------
// 1b. What an invalid sample means by phase / 無効サンプルの意味（フェーズ別）
// ----------------------------------------------------------------------------

TEST(TofHealth, classify_invalid_sample_covers_every_phase)
{
    using sf::ToFSampleFacts;
    const auto classify = [](ToFFlightPhase phase, float rise_m, uint32_t elapsed_us, float last_valid_m) {
        const ToFSampleFacts facts = {0, false, false, 0.0f, 0.0f, phase, rise_m, elapsed_us};
        return sf::classifyInvalidSample(facts, last_valid_m);
    };
    const uint32_t max_us = sf::limits::kTofInvalidTakeoffMaxUs;
    const float rise_m = sf::limits::kTofInvalidTakeoffRiseM;
    const float height_m = sf::limits::kTofInvalidLandingMinHeightM;
    // Ground: always normal. / 地上: いつも正常。
    ASSERT_TRUE(classify(ToFFlightPhase::Ground, 0.0f, 0, 0.0f) == InvalidSampleMeaning::Agrees);
    ASSERT_TRUE(classify(ToFFlightPhase::Ground, 9.0f, max_us + 1, 9.0f) == InvalidSampleMeaning::Agrees);
    // Flying: counts. / FLYING: 数える。
    ASSERT_TRUE(classify(ToFFlightPhase::Flying, 0.0f, 0, 0.0f) == InvalidSampleMeaning::Counts);
    // Takeoff: ignored until the rise OR the time limit, then counts. / TAKEOFF: 上昇量か時間の上限まで無視、その後数える。
    ASSERT_TRUE(classify(ToFFlightPhase::Takeoff, 0.0f, 0, 0.0f) == InvalidSampleMeaning::Ignored);
    ASSERT_TRUE(classify(ToFFlightPhase::Takeoff, rise_m - 0.01f, max_us - 1, 0.0f) == InvalidSampleMeaning::Ignored);
    ASSERT_TRUE(classify(ToFFlightPhase::Takeoff, rise_m, 0, 0.0f) == InvalidSampleMeaning::Counts);
    ASSERT_TRUE(classify(ToFFlightPhase::Takeoff, 0.0f, max_us, 0.0f) == InvalidSampleMeaning::Counts);
    // Landing: counts only while the last valid height was high enough. / LANDING: 最後の有効な高さが十分なときだけ数える。
    ASSERT_TRUE(classify(ToFFlightPhase::Landing, 0.0f, 0, height_m) == InvalidSampleMeaning::Counts);
    ASSERT_TRUE(classify(ToFFlightPhase::Landing, 0.0f, 0, height_m - 0.01f) == InvalidSampleMeaning::Ignored);
    // Flip: never counts, whatever the rise and the last height. / FLIP: 上昇量・最後の高さに関わらず数えない。
    ASSERT_TRUE(classify(ToFFlightPhase::Flip, 9.0f, max_us + 1, 9.0f) == InvalidSampleMeaning::Ignored);
}

TEST(TofHealth, takeoff_before_the_rise_or_the_time_limit_never_becomes_stuck)
{
    // The real takeoff: the floor reads invalid for 186-344 ms after TAKEOFF is entered, and a slow
    // craft (10 % low estimate: 0.575 s) must not be cut short by the 0.5 s persist time.
    // 実機の離陸: TAKEOFF に入った後、床は 186〜344 ms 無効を返す。離陸の遅い機体（見積もり 10 % 低で
    // 0.575 s）が、0.5 s の継続時間で打ち切られてはならない。
    Rig rig;
    rig.agree(1500000);                                                      // on the ground: reliable / 地上で信頼できる
    rig.invalidIn(sceneOf(ToFFlightPhase::Takeoff, 0.02f, 0), 575000);        // 0.575 s, rise 2 cm / 0.575 s、上昇 2 cm
    ASSERT_TRUE(!rig.tracker.invalidStuck());
    ASSERT_TRUE(rig.tracker.altitudeReliable());                              // ignored: neither evidence nor loss / 無視: 証拠でも喪失でもない
    rig.invalidIn(sceneOf(ToFFlightPhase::Takeoff, 0.02f, sf::limits::kTofInvalidTakeoffMaxUs - 100000), 1000000);
    ASSERT_TRUE(!rig.tracker.invalidStuck());                                 // still before the time limit / まだ時間の上限の前
}

TEST(TofHealth, takeoff_counts_after_the_rise_and_at_the_latest_after_the_time_limit)
{
    // Once the evidence counts, TAKEOFF needs the SHORTER kTofInvalidTakeoffPersistUs (a craft that left the dead
    // zone and sees nothing is already climbing blind), not the 0.5 s of FLYING.
    // 証拠が数えられるようになったら、TAKEOFF は FLYING の 0.5 s でなく「短い」kTofInvalidTakeoffPersistUs で足りる
    // （不感帯を出たのに何も見えない機体は、すでに ToF なしで上昇している）。
    Rig by_rise;
    by_rise.agree(1500000);
    by_rise.invalidIn(sceneOf(ToFFlightPhase::Takeoff, sf::limits::kTofInvalidTakeoffRiseM + 0.01f, 400000),
                      sf::limits::kTofInvalidTakeoffPersistUs - 50000);
    ASSERT_TRUE(!by_rise.tracker.invalidStuck());
    by_rise.invalidIn(sceneOf(ToFFlightPhase::Takeoff, 0.10f, 600000), 100000);
    ASSERT_TRUE(by_rise.tracker.invalidStuck());                              // short evidence after the rise / 上昇の後の短い証拠

    Rig by_time;
    by_time.agree(1500000);
    by_time.invalidIn(sceneOf(ToFFlightPhase::Takeoff, 0.0f, sf::limits::kTofInvalidTakeoffMaxUs),
                      sf::limits::kTofInvalidTakeoffPersistUs + 100000);
    ASSERT_TRUE(by_time.tracker.invalidStuck());                              // never rose, the limit was reached / 上昇せず、上限に達した

    // FLYING keeps the long persistence: 0.2 s of invalid samples are not enough there.
    // FLYING は長い継続時間のまま: 0.2 s の無効サンプルでは足りない。
    Rig flying;
    flying.agree(1500000);
    flying.invalidIn(sceneOf(ToFFlightPhase::Flying), sf::limits::kTofInvalidTakeoffPersistUs + 50000);
    ASSERT_TRUE(!flying.tracker.invalidStuck());
}

TEST(TofHealth, a_loss_then_invalid_only_samples_in_landing_is_stuck_not_reliable)
{
    // The case: a silence while flying, then LANDING with samples back but ALL invalid. They must
    // not count as agreement (the estimator would be declared reliable after ~1 s).
    // この場合: 飛行中の出力停止の後、サンプルは戻ったが LANDING で「全部」無効。一致と数えてはならない
    // （約 1 s で推定器が信頼できる状態と判定される）。
    Rig rig;
    Scene flying = sceneOf(ToFFlightPhase::Flying);
    rig.runIn(flying, 1500000, true, true, true, 0.01f);                      // healthy flight at 0.5 m / 0.5 m で健全な飛行
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.run(400000, false, false, false, 0.0f, true);                         // silence 0.4 s: a loss / 出力停止 0.4 s: 喪失
    rig.invalidIn(sceneOf(ToFFlightPhase::Landing), 3000000);
    ASSERT_TRUE(!rig.tracker.altitudeReliable());
    ASSERT_TRUE(rig.tracker.invalidStuck());
}

TEST(TofHealth, invalid_samples_in_landing_near_the_floor_and_in_flip_are_not_agreement_either)
{
    for (ToFFlightPhase phase : {ToFFlightPhase::Landing, ToFFlightPhase::Flip}) {
        Rig rig;
        Scene scene = sceneOf(ToFFlightPhase::Flying);
        scene.distance_m = 0.05f;                                             // the last valid sample was 5 cm high / 最後の有効サンプルは高さ 5 cm
        rig.runIn(scene, 1500000, true, true, true, 0.01f);
        rig.run(400000, false, false, false, 0.0f, true);                     // loss
        scene.phase = phase;
        rig.runIn(scene, 3000000, true, false, false, 0.0f);                  // invalid only, 3 s / 無効だけ 3 s
        ASSERT_TRUE(!rig.tracker.altitudeReliable());                         // not agreement / 一致ではない
        ASSERT_TRUE(!rig.tracker.invalidStuck());                             // not evidence either / 証拠でもない
    }
}

TEST(TofHealth, a_flip_never_starts_the_stuck_run_and_the_run_restarts_after_it)
{
    Rig rig;
    rig.agree(1500000);
    rig.invalidIn(sceneOf(ToFFlightPhase::Flip), 2000000);                    // a long flip with an invalid sensor / センサが無効のままの長い宙返り
    ASSERT_TRUE(!rig.tracker.invalidStuck());
    rig.invalidIn(sceneOf(ToFFlightPhase::Flying), sf::limits::kTofInvalidPersistUs - 100000);
    ASSERT_TRUE(!rig.tracker.invalidStuck());                                 // the 0.5 s counts from FLYING, not from the flip / 0.5 s は宙返りでなく FLYING から数える
    rig.invalidIn(sceneOf(ToFFlightPhase::Flying), 200000);
    ASSERT_TRUE(rig.tracker.invalidStuck());
}

TEST(TofHealth, stuck_asks_for_the_re_acquisition_before_the_first_valid_sample)
{
    // The order ImuTask uses: needsReacquire(valid) BEFORE onSample(). The stuck verdict must already
    // have requested the re-acquisition, so that the first valid sample is not adopted un-reacquired.
    // ImuTask の呼び順: onSample() の「前」に needsReacquire(valid)。継続判定の時点で取り込み直しを求めて
    // おくこと。最初の有効サンプルが取り込み直しなしで採用されないように。
    Rig rig;
    rig.agree(1500000);
    rig.run(700000, true, false, false, 0.0f, true);
    ASSERT_TRUE(rig.tracker.invalidStuck());
    ASSERT_TRUE(!rig.tracker.needsReacquire(false));   // an invalid sample does not consume it / 無効サンプルは消費しない
    ASSERT_TRUE(rig.tracker.needsReacquire(true));     // the first valid one does, BEFORE onSample() / 最初の有効サンプルが、onSample() の「前」に消費する
    ASSERT_TRUE(!rig.tracker.needsReacquire(true));    // once only / 1 回だけ
}

// A reliable tracker whose estimate then disagrees with a steady surface. The run of agreeing rejected
// samples is the surface-change case: no loss, but the next valid sample must follow a re-acquisition.
// 信頼済みの追跡器で、推定が安定した面とずれる。互いに一致して棄却される連続は面の変化の場合: 喪失ではないが、
// 次の有効サンプルは取り込み直しの後にする。
static Rig reliableRigWithoutPendingRequest()
{
    Rig rig;
    rig.agree(1500000);
    rig.reacquire_requests = 0;   // the boot request is not under test / 起動時の要求は試験の対象外
    return rig;
}

TEST(TofHealth, a_run_of_agreeing_rejected_samples_asks_for_the_re_acquisition_without_a_silence)
{
    Rig rig = reliableRigWithoutPendingRequest();
    ASSERT_TRUE(rig.tracker.altitudeReliable());
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), sf::limits::kTofSurfaceRunUs + 2 * kSamplePeriodUs);
    ASSERT_EQ(1u, rig.reacquire_requests);               // asked for once, before a later sample / 後のサンプルの前に 1 回求めた
    ASSERT_TRUE(rig.tracker.altitudeReliable());          // not a loss: no silence episode / 喪失ではない: 出力停止のエピソードなし
    ASSERT_TRUE(!rig.tracker.invalidStuck());
}

TEST(TofHealth, in_takeoff_and_landing_too_the_run_asks_for_the_re_acquisition)
{
    for (const ToFFlightPhase phase : {ToFFlightPhase::Takeoff, ToFFlightPhase::Landing}) {
        Rig rig = reliableRigWithoutPendingRequest();
        rig.rejectedIn(airScene(phase, 0.5f), sf::limits::kTofSurfaceRunUs + 2 * kSamplePeriodUs);
        ASSERT_EQ(1u, rig.reacquire_requests);
        ASSERT_TRUE(rig.tracker.altitudeReliable());
    }
}

TEST(TofHealth, a_run_shorter_than_the_surface_run_time_does_not_ask)
{
    Rig rig = reliableRigWithoutPendingRequest();
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), sf::limits::kTofSurfaceRunUs - 2 * kSamplePeriodUs);
    ASSERT_EQ(0u, rig.reacquire_requests);
    ASSERT_TRUE(!rig.tracker.takeSurfaceReacquireNote());
    ASSERT_TRUE(rig.tracker.altitudeReliable());
}

TEST(TofHealth, a_reading_jump_beyond_the_consistent_band_restarts_the_run)
{
    Rig rig = reliableRigWithoutPendingRequest();
    const uint32_t short_of_run_us = sf::limits::kTofSurfaceRunUs - 2 * kSamplePeriodUs;   // 0.23 s
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), short_of_run_us);
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f + sf::limits::kTofSurfaceConsistentM + 0.05f), short_of_run_us);
    ASSERT_EQ(0u, rig.reacquire_requests);   // 0.46 s in total, but two runs of 0.23 s / 合計 0.46 s だが 0.23 s の連続が 2 つ
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f + sf::limits::kTofSurfaceConsistentM + 0.05f), 4 * kSamplePeriodUs);
    ASSERT_EQ(1u, rig.reacquire_requests);   // the second run reaches 0.3 s / 2 つめの連続が 0.3 s に達する
}

TEST(TofHealth, a_step_inside_the_consistent_band_does_not_restart_the_run)
{
    Rig rig = reliableRigWithoutPendingRequest();
    const uint32_t half_run_us = sf::limits::kTofSurfaceRunUs / 2 + kSamplePeriodUs;
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), half_run_us);
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f + 0.5f * sf::limits::kTofSurfaceConsistentM), half_run_us);
    ASSERT_EQ(1u, rig.reacquire_requests);
}

TEST(TofHealth, an_adopted_sample_ends_the_run)
{
    Rig rig = reliableRigWithoutPendingRequest();
    const uint32_t short_of_run_us = sf::limits::kTofSurfaceRunUs - 2 * kSamplePeriodUs;
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), short_of_run_us);
    // One sample the estimator adopts although its innovation is large (inside a wide test). / 大きなイノベーションなのに
    // 推定器が採用したサンプル 1 つ（広い判定の内側）。
    rig.runIn(airScene(ToFFlightPhase::Flying, 0.5f), kSamplePeriodUs, true, true, true, 0.3f);
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), short_of_run_us);
    ASSERT_EQ(0u, rig.reacquire_requests);
}

TEST(TofHealth, a_rejected_sample_with_a_small_innovation_ends_the_run)
{
    // Rejected for another reason (e.g. the tilt check reports innovation 0): not evidence of a changed surface.
    // 別の理由で棄却された（例: 傾きの判定はイノベーション 0 と報告する）: 面が変わった証拠ではない。
    Rig rig = reliableRigWithoutPendingRequest();
    const uint32_t short_of_run_us = sf::limits::kTofSurfaceRunUs - 2 * kSamplePeriodUs;
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), short_of_run_us);
    rig.runIn(airScene(ToFFlightPhase::Flying, 0.5f), kSamplePeriodUs, true, true, false, 0.0f);
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), short_of_run_us);
    ASSERT_EQ(0u, rig.reacquire_requests);
}

TEST(TofHealth, on_the_ground_and_in_a_flip_the_run_never_asks)
{
    for (const ToFFlightPhase phase : {ToFFlightPhase::Ground, ToFFlightPhase::Flip}) {
        Rig rig = reliableRigWithoutPendingRequest();
        rig.rejectedIn(airScene(phase, 0.5f), 3 * sf::limits::kTofSurfaceRunUs);
        ASSERT_EQ(0u, rig.reacquire_requests);
        ASSERT_TRUE(!rig.tracker.takeSurfaceReacquireNote());
    }
}

TEST(TofHealth, the_surface_reacquire_note_is_true_exactly_once)
{
    Rig rig = reliableRigWithoutPendingRequest();
    ASSERT_TRUE(!rig.tracker.takeSurfaceReacquireNote());   // nothing yet / まだ無い
    rig.rejectedIn(airScene(ToFFlightPhase::Flying, 0.5f), sf::limits::kTofSurfaceRunUs + 2 * kSamplePeriodUs);
    ASSERT_TRUE(rig.tracker.takeSurfaceReacquireNote());
    ASSERT_TRUE(!rig.tracker.takeSurfaceReacquireNote());   // once only / 1 回だけ
}

// ----------------------------------------------------------------------------
// 2. Verdict / 判定
// ----------------------------------------------------------------------------

TEST(TofHealth, verdict_covers_every_cell)
{
    for (int no_sample = 0; no_sample < 2; ++no_sample) {
        for (int stuck = 0; stuck < 2; ++stuck) {
            for (int reliable = 0; reliable < 2; ++reliable) {
                const ToFSilenceReason got = sf::judgeToFSilenceReason(no_sample, stuck, reliable);
                if (no_sample) {
                    ASSERT_TRUE(got == ToFSilenceReason::NoSample);
                } else if (stuck) {
                    ASSERT_TRUE(got == ToFSilenceReason::InvalidStuck);
                } else if (!reliable) {
                    ASSERT_TRUE(got == ToFSilenceReason::Reacquiring);
                } else {
                    ASSERT_TRUE(got == ToFSilenceReason::None);
                }
            }
        }
    }
}

// ----------------------------------------------------------------------------
// 3. Stale failsafe_status / 古い failsafe_status
// ----------------------------------------------------------------------------

static sf::FailsafeStatus statusAt(uint32_t stamp_us, bool silent)
{
    sf::FailsafeStatus status = {};
    status.tof_silent = silent;
    status.tof_reason = silent ? static_cast<uint8_t>(ToFSilenceReason::NoSample) : 0;
    status.timestamp = stamp_us;
    return status;
}

TEST(TofHealth, a_refreshed_status_passes_through_unchanged)
{
    sf::FailsafeStatusGuard guard;
    uint32_t now = 2000000;
    for (int i = 0; i < 50; ++i) {   // 5 s at 10 Hz, "not silent"
        const sf::FailsafeStatus got = guard.guard(now, statusAt(now - 1000, false));
        ASSERT_TRUE(!got.tof_silent);
        now += 100000;
    }
}

TEST(TofHealth, a_status_nobody_refreshes_reads_as_silent_even_if_the_last_one_said_not_silent)
{
    sf::FailsafeStatusGuard guard;
    uint32_t now = 2000000;
    const sf::FailsafeStatus last = statusAt(now, false);
    ASSERT_TRUE(!guard.guard(now, last).tof_silent);
    now += sf::limits::kFailsafeStatusStaleUs - 100000;
    ASSERT_TRUE(!guard.guard(now, last).tof_silent);   // still within the window / まだ窓の内
    now += 200000;
    const sf::FailsafeStatus got = guard.guard(now, last);
    ASSERT_TRUE(got.tof_silent);
    ASSERT_TRUE(got.tof_reason == static_cast<uint8_t>(ToFSilenceReason::StatusStale));
    // Refreshed again: back to the published value. / 再び更新された: 発行された値に戻る。
    ASSERT_TRUE(!guard.guard(now + 100000, statusAt(now + 100000, false)).tof_silent);
}

TEST(TofHealth, a_status_never_published_reads_as_silent)
{
    sf::FailsafeStatusGuard guard;
    ASSERT_TRUE(guard.guard(5000000, sf::FailsafeStatus{}).tof_silent);
}

TEST(TofHealth, a_stale_status_stays_silent_beyond_36_and_72_minutes)
{
    for (uint32_t minutes : {40u, 80u}) {
        sf::FailsafeStatusGuard guard;
        uint32_t now = 2000000;
        const sf::FailsafeStatus last = statusAt(now, false);
        guard.guard(now, last);
        for (uint32_t s = 0; s < minutes * 60u; ++s) {
            now += 1000000u;
            guard.guard(now, last);
        }
        ASSERT_TRUE(guard.guard(now, last).tof_silent);
    }
}

TEST(TofHealth, the_display_staleness_test_needs_no_observation_and_catches_the_edges)
{
    const uint32_t now = 5000000;
    ASSERT_TRUE(!sf::isFailsafeStatusStaleForDisplay(now, now - 100000));                          // fresh / 新しい
    ASSERT_TRUE(!sf::isFailsafeStatusStaleForDisplay(now, now + 1000));                            // cross-task order inversion / 読み出し順序の逆転
    ASSERT_TRUE(!sf::isFailsafeStatusStaleForDisplay(now, now - sf::limits::kFailsafeStatusStaleUs + 1));
    ASSERT_TRUE(sf::isFailsafeStatusStaleForDisplay(now, now - sf::limits::kFailsafeStatusStaleUs));   // exactly the window: stale / ちょうど窓: 古い
    ASSERT_TRUE(sf::isFailsafeStatusStaleForDisplay(now, 0));                                      // never published / 未発行
    ASSERT_TRUE(sf::isFailsafeStatusStaleForDisplay(now + 2400000000u, now));                      // > 35.8 min wraps negative: stale / 35.8 分超は負に巻き戻る: 古い
}

// ----------------------------------------------------------------------------
// 4. Mode refusal and ARM refusal / モード拒否と ARM 拒否
// ----------------------------------------------------------------------------

TEST(TofHealth, altitude_mode_requests_are_consumed_in_flight_and_kept_on_the_ground)
{
    for (FlightMode mode : {FlightMode::ALT_HOLD, FlightMode::POS_HOLD}) {
        ASSERT_TRUE(sf::decideToFModeRefusal(FlightState::FLYING, mode, true) == ToFModeRefusal::Consume);
        ASSERT_TRUE(sf::decideToFModeRefusal(FlightState::IDLE_GROUND, mode, true) == ToFModeRefusal::Keep);
        ASSERT_TRUE(sf::decideToFModeRefusal(FlightState::ARMED_GROUND, mode, true) == ToFModeRefusal::Keep);
        ASSERT_TRUE(sf::decideToFModeRefusal(FlightState::FLYING, mode, false) == ToFModeRefusal::None);
    }
}

TEST(TofHealth, manual_mode_requests_are_never_refused)
{
    for (FlightMode mode : {FlightMode::ACRO, FlightMode::STABILIZE}) {
        for (FlightState state : {FlightState::IDLE_GROUND, FlightState::ARMED_GROUND, FlightState::FLYING}) {
            ASSERT_TRUE(sf::decideToFModeRefusal(state, mode, true) == ToFModeRefusal::None);
        }
    }
}

TEST(TofHealth, arm_is_refused_during_an_episode_in_every_mode)
{
    ASSERT_TRUE(sf::toFSilenceRefusesArm(true));
    ASSERT_TRUE(!sf::toFSilenceRefusesArm(false));
}

TEST(TofHealth, tracker_constants_are_consistent)
{
    // 10 samples at ~30 Hz must fit well inside the unbroken-arrival time, so that time is the binding
    // condition; the innovation threshold sits below the 0.15 m ground/airborne band and far below
    // the 0.5 m innovation gate; the invalid persist time is longer than the silence threshold.
    // 約 30 Hz で 10 サンプルは途切れず届く時間よりずっと短いので、拘束条件はその時間。イノベーションの
    // しきい値は接地/空中の帯 0.15 m より下で、イノベーション判定 0.5 m よりずっと下。無効の継続時間は
    // 出力停止のしきい値より長い。
    ASSERT_TRUE(sf::limits::kTofReacquireSamples * kSamplePeriodUs < sf::limits::kTofAliveMinUs);
    ASSERT_TRUE(sf::limits::kTofReacquireInnovationM < 0.15f);
    ASSERT_TRUE(sf::limits::kTofInvalidPersistUs > sf::limits::kTofSilenceUs);
    ASSERT_TRUE(sf::limits::kFailsafeStatusStaleUs > 100000u);
    // The takeoff time limit lets a stuck verdict form inside the controller's takeoff timeout (3 s), and the
    // rise is far above the dead zone of the real sensor (3 cm) and the accelerometer integral's error (~1 cm).
    // 離陸の時間の上限は、制御器の離陸のタイムアウト（3 s）の内側で継続判定が成立できる長さ。上昇量は、実機センサの
    // 不感帯（3 cm）と加速度積分の誤差（約 1 cm）よりずっと上。
    ASSERT_TRUE(sf::limits::kTofInvalidTakeoffMaxUs + sf::limits::kTofInvalidTakeoffPersistUs <= 3000000u);   // PidController::kTakeoffMaxCycles = 3 s
    ASSERT_TRUE(sf::limits::kTofInvalidTakeoffPersistUs < sf::limits::kTofInvalidPersistUs);
    ASSERT_TRUE(sf::limits::kTofInvalidTakeoffPersistUs >= 4 * kSamplePeriodUs);   // at least 4 ToF samples / 少なくとも ToF 4 サンプル
    ASSERT_TRUE(sf::limits::kTofInvalidTakeoffRiseM >= 0.05f);
    ASSERT_TRUE(sf::limits::kTofInvalidLandingMinHeightM > 3 * 0.031f);
    // The surface run is longer than a small object seen while crossing it (0.1-0.26 s), and its consistent band is
    // wider than the reading noise yet narrower than the 0.5 m steps of a real surface change.
    // 面の連続は、横切るときに小さな物が見える時間（0.1〜0.26 s）より長く、一致の幅は読みのノイズより広く、
    // 実際の面の変化の段差 0.5 m より狭い。
    ASSERT_TRUE(sf::limits::kTofSurfaceRunUs > 260000u);
    ASSERT_TRUE(sf::limits::kTofSurfaceConsistentM > sf::limits::kTofReacquireInnovationM);
    ASSERT_TRUE(sf::limits::kTofSurfaceConsistentM < 0.5f);
}
