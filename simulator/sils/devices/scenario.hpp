/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file scenario.hpp
 * @brief Declarative input-scenario loader + deterministic driver task.
 *        宣言的な入力シナリオのローダ＋決定論的ドライバタスク。
 *
 * A scenario is a line-based *.scn timeline of prepared inputs fed to the
 * UNMODIFIED firmware at chosen VIRTUAL times. It generalizes the scripted
 * virtual pilot: ESP-NOW ControlPackets (rc / rc_ramp), console bytes (key) and
 * — later — GPIO button / wind / fault. The whole file is parsed, validated and
 * frozen into a fixed sorted vector BEFORE the scheduler starts (no parsing or
 * host I/O during the run), so a run is fully deterministic and reproducible.
 *
 * The driver runs as a TASK holding the run-token (so injecting into the firmware
 * is a normal cooperative step), waiting on the virtual clock between events.
 *
 * シナリオは行ベースの *.scn タイムライン。無改変ファームへ仮想時刻で用意した入力を流す。
 * 仮想 pilot の一般化。起動前に全体をパース・検証して固定 vector に凍結（実行中は IO 無し）
 * ＝完全に決定論的・再現可能。ドライバは run-token 保持タスクとして仮想時計を待つ。
 *
 * Grammar (one event per line; '#' comment; blank ignored):
 *   <t> rc      <thr> <roll> <pitch> <yaw> <arm> [hold_ms] [rate_hz]
 *   <t> rc_ramp <throttle|roll|pitch|yaw> <from> <to> <step> <rate_hz> <arm>
 *   <t> key     "<text with \n \t \r \\ \" escapes>"
 *   <t> cli     "<command line>"                  run one firmware CLI command (`arm`, `status`, ...) in the
 *                                                  REAL registered handler, as typed at `stampfly>`; the
 *                                                  output goes to the console log (`key` cannot reach a handler)
 *   <t> btn     <down|up|click|hold_ms>            (deferred -> warn+skip)
 *   <t> wind    <fx> <fy> <fz> [dur_ms]            external force NED [N]
 *   <t> fault   <motor 0-3> <gain 0-1>             degrade one motor's thrust health
 *   <t> bias    <ax> <ay> <az> <gx> <gy> <gz>      deterministic raw IMU bias (FRD)
 *   <t> tof_silent <0|1>                           1 = stop the downward ToF's sample output
 *                                                  (fault injection: no new sample, no bus error),
 *                                                  0 = resume
 *   <t> tof_invalid <0|1>                          1 = every downward-ToF sample is invalid ("no
 *                                                  target"; samples keep arriving on time), 0 = restore
 *   <t> tof_deadzone <0|1>                         0 = turn the downward ToF's close-range dead zone model off
 *                                                  (the default of every run is 1: below 31 mm the floor reads "no target")
 *   <t> tof_offline <0|1>                             1 = the downward ToF does not answer on the I2C bus (every
 *                                                  transaction is NACKed), 0 = it answers again but has lost its configuration
 *   <t> battery <volts|model>                      hold the battery terminal voltage [V] at this value (motors' supply
 *                                                  and the power monitor's reading), or `model` to release the hold
 *   <t> surface <x_min> <x_max> <y_min> <y_max> <height>
 *                                                  a raised box (a table) under the craft: NED metres (x north,
 *                                                  y east, as `wind`), top height [m above the floor]; while the
 *                                                  craft's TRUE horizontal position is inside it the downward ToF
 *                                                  and the optical flow see its top. `surface off` removes it
 *   <t> flow_bias <forward> <right>                velocity error of the optical flow [m/s, body axes], until the next
 *                                                  `flow_bias` (0 0 = none): the estimated position drifts
 *   <t> uwb     <on|off|key value>                simulated UWB fixes on sensor_uwb (plant truth, 28.6 Hz, anchors'
 *                                                  room frame); `off` = the fixes stop (dropout). Keys: `noise` [m, 1 sigma],
 *                                                  `delay` [s], `heading` [deg, room X axis to the nose at boot, + = clockwise
 *                                                  from above], `outlier_rate` [0-1], `outlier_size` [m], `shift` [m, a constant
 *                                                  error along room X]. The estimator uses them only with eskf.use_uwb = 1
 *   <t> uwb_range <on|off|key value>               simulated UWB module: distances to the anchors uwb.anchor<n>.* (set them
 *                                                  with `param` at time 0), from which the firmware's UwbTask computes the
 *                                                  position. `off` (default) = the anchors do not answer. Keys: `noise` [m],
 *                                                  `error1`..`error8` [m, constant error of an anchor, e.g. not calibrated],
 *                                                  `drop_rate` [0-1, no answer], `long_rate` [0-1] and `long_size` [m] (reflections),
 *                                                  `heading` [deg, as `uwb`]
 *   <t> param   <name> <value>                     set one firmware parameter mid-run (type-correct,
 *                                                  range-validated; the change callback fires, so a
 *                                                  controller parameter is reloaded)
 *   <t> api     "<command line>"                  Tello-style API command into the
 *                                                  firmware ApiTask parser
 *   <t> show_upload "<file>"                       send a show file (.sfshow) with the real upload lines
 *                                                  (`show begin`, `show data`..., `show commit`, one every 25 ms);
 *                                                  the path is relative to the scenario file
 *   <t> handle  <carry_alt> <px> <py> <lift_ms> <carry_ms> <place_ms>
 *                                                  physical handling: lift→right→carry→place
 *                                                  (instantaneous trigger; Plant kinematic)
 * where <t> is either an absolute millisecond time, or '+<ms>' / '+' meaning
 * "<ms> after the previous event ends" (bare '+' = +0, i.e. immediately after).
 *
 * @design simulator/sils/RESET_PLAN.md §13 P8 — scripted input / scenario seam
 */

#pragma once

extern "C" {

// Parse + validate the scenario file. Returns:
//   1  = loaded a non-empty scenario (active),
//   0  = no scenario (path null/empty),
//  -1  = parse/validation error (message already printed to stderr with line no.)
// パース＋検証。1=有効なシナリオ, 0=シナリオ無し, -1=エラー（行番号付きで stderr 出力済）。
int sils_scenario_load(const char* path);

// True when a non-empty scenario is loaded.
// 有効なシナリオが読み込まれていれば true。
bool sils_scenario_active(void);

// Driver task: dispatches every event at its virtual time. Spawn only when
// sils_scenario_load() returned 1. Deletes itself when the timeline is exhausted.
// ドライバタスク: 各事象を仮想時刻で作動。load が 1 のときだけ起動。完了で自タスク削除。
void sils_scenario_driver_task(void* arg);

}  // extern "C"
