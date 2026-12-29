/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file lockstep_bridge.hpp
 * @brief Opt-in link that lets an external program close a loop around the emulated craft,
 *        in step with the virtual clock.
 *        外部プログラムが、仮想時計と同期してエミュレータの機体の周りにループを閉じるための、
 *        任意で有効にするインターフェース。
 *
 * Enabled only when both SILS_EMU_BRIDGE_OUT and SILS_EMU_BRIDGE_IN name a file (normally a
 * named pipe). Every kPeriodUs of virtual time the emulator writes one state line and then
 * WAITS for the reply, so the virtual clock does not advance while the other side computes and
 * a run is reproducible whatever the speed of the other side. With the variables unset every
 * function returns at once and the emulator behaves exactly as before.
 * SILS_EMU_BRIDGE_OUT と SILS_EMU_BRIDGE_IN の両方がファイル（通常は名前付きパイプ）を指すとき
 * だけ有効。仮想時間 kPeriodUs ごとに状態を 1 行書き、返事を待つ。相手の計算中は仮想時計が進ま
 * ないので、相手の速さによらず実行は再現できる。未設定なら全ての関数はすぐ戻り、動作は従来と同じ。
 *
 * State line (emulator -> program), space separated, NED [m] / [m/s], quaternion body->NED:
 * 状態の行（エミュレータ → プログラム）:
 *   S <t_us> <true n e d> <true qw qx qy qz> <est n e d> <est qw qx qy qz> <est vn ve vd>
 *     <bottom ToF m> <bottom ToF valid> <flight state> <battery V> <duty FR RR RL FL>
 *
 * Reply (program -> emulator), any number of lines, ended by `go`:
 * 返事（プログラム → エミュレータ）。任意の行数で、`go` で終わる:
 *   api <text>                                     one Tello-style command line / Tello 風コマンド 1 行
 *   surface <x_min> <x_max> <y_min> <y_max> <h>    box under the craft (NED) / 機体の下の箱
 *   surface off
 *   go                                             continue / 続行
 *   quit                                           stop the emulator / エミュレータを終了
 *
 * @design docs/plans/tof-slam.md — ToF SLAM  [--]
 */

#pragma once

#include <cstdint>

namespace sils {
class Plant;
}

// Open the two files when the environment asks for it. Blocks until the other side opens them.
// 環境変数の指定があれば 2 つのファイルを開く。相手が開くまで待つ。
void sils_lockstep_bridge_init();

// Exchange one state / reply when a period has elapsed. Returns true when the program asked to
// stop (or closed its side): the caller ends the run.
// 周期が経過していれば状態と返事を 1 回やり取りする。相手が終了を求めた（または閉じた）とき true を
// 返し、呼び出し側が実行を終える。
bool sils_lockstep_bridge_tick(int64_t now_us, const sils::Plant& plant);
