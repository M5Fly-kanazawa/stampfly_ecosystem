/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file emu_realtime.cpp
 * @brief Wall-clock pacing implementation — see emu_realtime.hpp.
 *        壁時計ペーシングの実装 — emu_realtime.hpp 参照。
 */

#include "emu_realtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>   // usleep

namespace {

using Clock = std::chrono::steady_clock;

// Speed factor used when SILS_EMU_REALTIME is set but is not a positive finite
// number (e.g. "1", "0", "on", "-3", "abc"): plain 1.0x real time, exactly the
// behaviour before the factor existed ("set = enabled, real time").
// SILS_EMU_REALTIME が設定されているが「正の有限数」でない場合（"1"・"0"・"on"・
// "-3"・"abc" 等）に使う倍率: 素の等倍。倍率導入前の動作（「設定されていれば有効、
// 等倍」）そのまま。
constexpr double kDefaultSpeedFactor = 1.0;

// Fast boot (SILS_EMU_REALTIME_AFTER_READY): the longest virtual span the
// clock is allowed to run unpaced while waiting for the emulator to report READY.
// If READY never arrives (e.g. the vehicle is left unpaired, so it never reaches
// IDLE_GROUND), pacing starts anyway at this virtual time, so a stuck boot can
// never make the process spin flat out for its whole --duration.
// 早送り起動（SILS_EMU_REALTIME_AFTER_READY）: エミュレータが READY を報告するまで
// 仮想時計を無ペースで走らせてよい最大の仮想時間。READY が来ない場合（機体が未ペアの
// まま IDLE_GROUND に達しない等）もこの仮想時刻でペーシングを始め、起動が止まっても
// プロセスが --duration いっぱい全速で空回りしないようにする。
constexpr int64_t kFastBootMaxVirtualUs = 30'000'000;

// usleep() is only guaranteed for arguments below 1 s (POSIX), so a long surplus
// is slept off in chunks of at most this many microseconds.
// usleep() は 1 秒未満の引数だけが保証される（POSIX）ため、長い余剰は最大この
// マイクロ秒ずつに分けて眠る。
constexpr int64_t kMaxSleepChunkUs = 500'000;

// Cached once (env vars never change mid-run). -1 = not yet checked.
// 一度だけ判定してキャッシュ（実行中に env は変わらない）。-1=未判定。
int    g_enabled = -1;
double g_speed   = kDefaultSpeedFactor;

// Pacing state machine / ペーシングの状態機械:
//   Unstarted : first on_advance call not seen yet.
//   Deferred  : fast boot — running unpaced until READY (or the cap above).
//   Running   : paced against the wall clock.
// Unstarted=最初の on_advance 呼び出し前 / Deferred=早送り起動中（READY か上記上限まで
// 無ペース） / Running=壁時計にペーシング中。
enum class PaceState { Unstarted, Deferred, Running };
PaceState g_state = PaceState::Unstarted;

// Wall-clock instant paired with virtual time g_virt_base_us, latched when
// pacing starts. Normally that is the FIRST call (the scheduler always calls
// on_advance(0) once before the run loop starts — see scheduler.cpp
// Scheduler::run()), so the base is virtual t=0; with fast boot it is the
// virtual time at which READY was reached.
// 仮想時刻 g_virt_base_us に対応する壁時計時刻。ペーシング開始時にラッチする。通常は
// 最初の呼び出し（scheduler.cpp の run() は while ループの前に on_advance(0) を必ず
// 1回呼ぶ）で、基準は仮想 t=0。早送り起動では READY 到達時の仮想時刻。
Clock::time_point g_epoch{};
int64_t           g_virt_base_us = 0;

// True iff SILS_EMU_REALTIME_AFTER_READY asks for the fast-boot deferral:
// set, and not "0"/empty (a new variable, so "0" can mean "off").
// SILS_EMU_REALTIME_AFTER_READY が早送り起動を要求しているか: 設定済みで "0"/空でない
// （新しい変数なので "0" は「無効」の意味にできる）。
bool fast_boot_requested()
{
    const char* v = std::getenv("SILS_EMU_REALTIME_AFTER_READY");
    return v != nullptr && v[0] != '\0' && std::strcmp(v, "0") != 0;
}

// Parse SILS_EMU_REALTIME as a speed factor: the WHOLE string must be a finite
// number > 0 (surrounding whitespace tolerated); anything else falls back to
// kDefaultSpeedFactor (real time), never to "disabled" — the variable being set
// at all is what enables pacing.
// SILS_EMU_REALTIME を倍率として解釈: 文字列全体が 0 より大きい有限の数値でなければ
// ならない（前後の空白は許容）。それ以外は kDefaultSpeedFactor（等倍）に戻す。
// 「無効」にはしない — 変数が設定されていること自体がペーシングを有効にする。
double parse_speed_factor(const char* text)
{
    if (text == nullptr) return kDefaultSpeedFactor;
    char* end = nullptr;
    const double value = std::strtod(text, &end);
    if (end == text) return kDefaultSpeedFactor;   // no digits at all / 数字が全く無い
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') ++end;
    if (*end != '\0') return kDefaultSpeedFactor;  // trailing junk / 末尾に余計な文字
    if (!std::isfinite(value) || value <= 0.0) return kDefaultSpeedFactor;
    return value;
}

// Latch the (wall-clock, virtual-time) pair pacing is measured from.
// ペーシングの基準となる（壁時計, 仮想時刻）の組をラッチする。
void start_pacing(int64_t now_us)
{
    g_epoch        = Clock::now();
    g_virt_base_us = now_us;
    g_state        = PaceState::Running;
}

}  // namespace

extern "C" {

bool sils_realtime_enabled(void)
{
    if (g_enabled < 0) {
        const char* value = std::getenv("SILS_EMU_REALTIME");
        g_enabled = (value != nullptr) ? 1 : 0;
        if (value != nullptr) g_speed = parse_speed_factor(value);
    }
    return g_enabled != 0;
}

double sils_realtime_speed_factor(void)
{
    (void)sils_realtime_enabled();   // make sure the env has been parsed
    return g_speed;
}

void sils_realtime_pace(int64_t now_us)
{
    if (!sils_realtime_enabled()) return;   // default path: untouched

    if (g_state == PaceState::Unstarted) {
        // First call = virtual t=0. Either start pacing here, or (fast boot) stay
        // unpaced until sils_realtime_ready_reached() is called.
        // 最初の呼び出し＝仮想 t=0。ここでペーシングを始めるか、（早送り起動なら）
        // sils_realtime_ready_reached() が呼ばれるまで無ペースのままにする。
        if (fast_boot_requested()) {
            g_state = PaceState::Deferred;
        } else {
            start_pacing(now_us);   // nothing to pace against yet (this IS t=0)
        }
        return;
    }

    if (g_state == PaceState::Deferred) {
        if (now_us >= kFastBootMaxVirtualUs) start_pacing(now_us);   // READY never came
        return;
    }

    const auto wall_elapsed = Clock::now() - g_epoch;

    // Virtual time elapsed since the pacing base, stretched to the wall-clock span
    // it should occupy at this speed factor (speed 8 → 8 virtual s per wall s).
    // With factor 1.0 and base 0 this is exactly `microseconds(now_us)`, the
    // pre-factor computation. / ペーシング基準からの仮想経過時間を、この倍率で占めるべき
    // 壁時計上の長さに換算（倍率8→壁1秒で仮想8秒）。倍率1.0・基準0なら倍率導入前の
    // `microseconds(now_us)` と完全に同じ。
    const auto virt_elapsed = std::chrono::microseconds(
        static_cast<int64_t>(static_cast<double>(now_us - g_virt_base_us) / g_speed));

    // Ahead of the wall clock → sleep off the surplus. Behind → do nothing and
    // let the loop run flat out (no catch-up beyond "as fast as possible");
    // this matches real hardware, which never runs faster than real time but
    // also never owes itself time back.
    // 壁時計より進みすぎ→余剰分だけスリープする。遅れ→何もせず全速（それ以上の
    // 「追いつき」はしない）— 実機は実時間より速くは進まないが、自身に
    // 時間を貸し借りもしない、というのと同じ。
    if (virt_elapsed > wall_elapsed) {
        int64_t surplus_us =
            std::chrono::duration_cast<std::chrono::microseconds>(virt_elapsed - wall_elapsed).count();
        while (surplus_us > 0) {
            const int64_t chunk_us = std::min(surplus_us, kMaxSleepChunkUs);
            usleep(static_cast<useconds_t>(chunk_us));
            surplus_us -= chunk_us;
        }
    }
}

void sils_realtime_ready_reached(int64_t now_us)
{
    if (g_state == PaceState::Deferred) start_pacing(now_us);   // fast boot ends here
}

}  // extern "C"
