/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file emu_realtime.hpp
 * @brief Wall-clock pacing for the emulator's virtual clock (P6 stage 1 —
 *        keyboard-piloted SILS). SILS_EMU_REALTIME=1 slows the deterministic
 *        discrete-event scheduler down to real time so a human (or a live
 *        RC-over-stdin session) can fly it; unset, the scheduler runs exactly
 *        as before (as fast as the host CPU allows, byte-identical output).
 *        エミュレータの仮想時計を壁時計に同期させる（P6 stage 1 —
 *        キーボード操縦SILS）。SILS_EMU_REALTIME=1 で決定論的な離散事象
 *        スケジューラを実時間まで減速し、人間（またはRC-over-stdinの
 *        ライブセッション）が操縦できるようにする。未設定なら従来どおり
 *        （ホストCPUが許す限り高速・byte-identical）。
 *
 * Design: ONLY paces the scheduler's on_advance hook (called once per virtual-
 * time jump) with a plain usleep() when the virtual clock has gotten AHEAD of
 * the wall clock. When the virtual clock is BEHIND (a slow host, or a burst of
 * catch-up work), it never sleeps — it simply lets the loop run flat out until
 * the virtual clock catches back up, exactly like real hardware never "hurries"
 * but also never waits for itself. This is a pure ADDITIVE side effect (sleep
 * only), so the cooperative schedule (task order, notifications) — the thing
 * the determinism hash actually protects — is completely unchanged; only wall-
 * clock DURATION differs, which the trace/trajectory never encode.
 *
 * 設計: スケジューラの on_advance フック（仮想時刻が飛ぶたび1回呼ばれる）だけを
 * usleep() でペーシングする。仮想時計が壁時計より「進みすぎ」のときだけ待ち、
 * 「遅れ」のときは一切待たず全速で回して自然に追いつかせる（実機自体が
 * 急いだり待ったりしないのと同じ）。これは純粋な追加の副作用（sleep のみ）
 * であり、決定論ハッシュが実際に保護している協調スケジュール（タスク順序・
 * 通知）には一切触れない。変わるのは壁時計上の所要時間だけで、
 * トレース/軌跡には記録されない。
 *
 * Environment variables (all cached once; unset = the untouched default path):
 *   SILS_EMU_REALTIME=<factor>          pace the virtual clock to the wall clock.
 *       A finite number > 0 is the speed factor (1 = real time, 8 = 8x faster
 *       than real time, 0.5 = half speed). ANY other value ("0", "on", "-3",
 *       "abc", "inf", ...) still enables pacing at 1.0x — the pre-factor
 *       behaviour ("set = enabled, real time").
 *   SILS_EMU_REALTIME_AFTER_READY=1     fast boot: run UNPACED until the emulator
 *       reports READY (boot calibration done), and start pacing at that instant.
 *       The boot + calibration (~8 virtual seconds) then costs a fraction of a
 *       wall-clock second instead of 8 s / factor. Falls back to starting the
 *       pacing at virtual t=30 s if READY never comes. Ignored unless
 *       SILS_EMU_REALTIME is set; unset / "0" / empty = paced from t=0 as before.
 * 環境変数（いずれも初回のみ判定・キャッシュ。未設定＝既定経路は不変）:
 *   SILS_EMU_REALTIME=<倍率>          仮想時計を壁時計に同期。0 より大きい有限の数値なら
 *       それが倍率（1=等倍、8=実時間の8倍速、0.5=半分の速さ）。それ以外の値（"0"・
 *       "on"・"-3"・"abc"・"inf" 等）も従来どおり 1.0 倍でペーシングを有効にする
 *       （倍率導入前の動作「設定されていれば有効・等倍」）。
 *   SILS_EMU_REALTIME_AFTER_READY=1   早送り起動: エミュレータが READY（起動校正完了）を
 *       報告するまで「無ペース」で走り、その瞬間からペーシングを始める。起動＋校正
 *       （仮想約 8 秒）が 8 秒÷倍率 ではなく壁時計で 1 秒未満になる。READY が来ない
 *       場合は仮想 t=30 秒でペーシングを始める。SILS_EMU_REALTIME 未設定なら無視。
 *       未設定・"0"・空なら従来どおり t=0 からペーシング。
 *
 * @design docs/architecture/simulation-policy.md — SILS fidelity / tooling  [--]
 */

#pragma once

#include <cstdint>

extern "C" {

// True iff SILS_EMU_REALTIME is set (checked once, cached). Every other
// function in this header is a no-op when this is false, so the whole
// feature compiles to a single cached env-var check on the default path.
// SILS_EMU_REALTIME が設定されていれば true（初回のみ判定・キャッシュ）。false の
// 間は他の全関数が no-op ＝既定経路はキャッシュ済み env 判定1回のみ。
bool sils_realtime_enabled(void);

// The parsed speed factor (1.0 when SILS_EMU_REALTIME is unset or not a positive
// finite number). Only meaningful when sils_realtime_enabled().
// 解釈済みの倍率（SILS_EMU_REALTIME 未設定、または正の有限数でなければ 1.0）。
// sils_realtime_enabled() が true のときだけ意味を持つ。
double sils_realtime_speed_factor(void);

// Call once per on_advance(now_us) — sleeps just enough so the virtual clock
// never outruns the wall clock. No-op unless sils_realtime_enabled().
// on_advance(now_us) 毎に呼ぶ — 仮想時計が壁時計を追い越さない分だけスリープする。
// sils_realtime_enabled() が false なら no-op。
void sils_realtime_pace(int64_t now_us);

// Tell the pacer the emulator has reached READY at virtual time now_us. Under
// SILS_EMU_REALTIME_AFTER_READY this ends the unpaced boot and starts pacing from
// now_us; otherwise (or when pacing already runs) it does nothing.
// エミュレータが仮想時刻 now_us で READY に達したことをペーサへ伝える。
// SILS_EMU_REALTIME_AFTER_READY 指定時は無ペースの起動を終えて now_us からペーシングを
// 始める。それ以外（またはペーシング済み）は何もしない。
void sils_realtime_ready_reached(int64_t now_us);

}  // extern "C"
