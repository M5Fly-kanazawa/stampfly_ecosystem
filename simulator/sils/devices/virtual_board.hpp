/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 */

/**
 * @file virtual_board.hpp
 * @brief StampFly virtual board — the bus-level device models the ESP-IDF host
 *        shims dispatch to (SPI chips, LEDC motors), connected to the Plant.
 *        StampFly 仮想ボード — ESP-IDF host シムが分岐する先のバスレベル
 *        デバイスモデル（SPIチップ・LEDCモータ）。Plant に接続。
 *
 * The driver shims (driver/spi_master.h, driver/ledc.h) call these C-linkage
 * hooks instead of touching real hardware. The board routes an SPI transaction
 * by chip-select to the right device model (E1: BMI270 register-level from the
 * Plant IMU), and LEDC duty to the 4 motors → Plant. Firmware-agnostic: any
 * firmware driving these chips over ESP-IDF reaches the same models.
 *
 * ドライバシムがこれら C リンケージのフックを呼ぶ。CS でSPIトランザクションを
 * デバイスへ振り分け（E1: BMI270 をレジスタレベルで Plant IMU から）、LEDC duty を
 * 4モータ→Plant へ。ファーム非依存。
 *
 * @design simulator/sils/RESET_PLAN.md §5-6 — register-level chip emulation  [--]
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Attach the MuJoCo Plant (opaque sils::Plant*). Called once from emu_main.
// MuJoCo Plant（不透明 sils::Plant*）を接続。emu_main から1回。
void sils_board_attach_plant(void* plant);

// Advance physics one step: push the latched motor duties into the Plant, step.
// 物理を1ステップ進める: ラッチされたモータ duty を Plant に渡して step。
void sils_board_step_plant(float dt_s);

// SPI transaction hook (driver/spi_master.h → here). cs = chip-select GPIO.
// tx/rx are the full-duplex buffers, nbytes the transfer length in bytes.
// SPI トランザクションフック。cs = CS GPIO、tx/rx は全二重バッファ。
int sils_board_spi_transfer(int cs, const uint8_t* tx, uint8_t* rx, size_t nbytes);

// I2C transaction hook (driver/i2c_master.h → here). addr = 7/10-bit device
// address (decoded from the opaque handle by the shim). A transfer has an
// optional write phase (write_buf/write_size) followed by an optional read phase
// (read_buf/read_size); write-then-read in one call models a repeated-START
// register read. Returns 0 on ACK. Unmodeled addresses zero-fill the read buffer
// and still return 0, matching the old inert shim (Optional sensors fail
// gracefully on their chip-ID check until their device models land).
// I2C トランザクションフック。addr = デバイスアドレス（シムが不透明ハンドルから復号）。
// 書き込み相＋読み出し相（同一呼び出しで repeated-START のレジスタ読みを表現）。
// 0 = ACK。未モデルアドレスは read をゼロ埋めし 0 を返す（旧 inert シムと同一）。
int sils_board_i2c_xfer(uint16_t addr,
                       const uint8_t* write_buf, size_t write_size,
                       uint8_t* read_buf, size_t read_size);

// LEDC duty hook (driver/ledc.h → here). channel 0..3 = motors M1..M4, duty is
// the raw N-bit LEDC value; max_duty is the resolution full-scale (e.g. 255).
// LEDC duty フック。channel 0..3 = モータ M1..M4、duty は生 LEDC 値。
void sils_board_ledc_set_duty(int channel, uint32_t duty, uint32_t max_duty);

// Read the latched per-motor duties [0,1] (M1..M4) the board last received over
// LEDC. Used by the review-video trajectory recorder; does not touch the Plant.
// ボードが LEDC で最後に受け取った各モータ duty[0,1]（M1..M4）を読む。動画軌跡記録用。
void sils_board_get_motor_duty(float out[4]);

// P7 disturbance hooks (scenario wind/fault events → Plant). Set the external wind
// force in NED [N], or degrade one motor's thrust health gain (motor 0..3, 1=healthy,
// 0=failed). No-op until a Plant is attached. RESET_PLAN §13 P7.
// P7 外乱フック（シナリオの wind/fault → Plant）。NED 風力 [N] の設定、または1モータの
// 推力健全度ゲインの劣化（motor 0..3, 1=正常/0=停止）。Plant 未接続なら no-op。
void sils_board_set_wind(float fx, float fy, float fz);

void sils_board_set_motor_health(int motor, float gain);

// Scenario `battery <V>`: hold the Plant's battery terminal voltage at `volts` [V] (the motors' supply and
// the INA3221 reading); `volts` <= 0 releases the hold (the battery model takes over again).
// シナリオ `battery <V>`: Plant の電池端子電圧（モータの電源と INA3221 の読み）を `volts` [V] に保つ。
// `volts` が 0 以下なら保持を解く（電池モデルが再び決める）。
void sils_board_hold_battery_voltage(float volts);

// Set a deterministic raw IMU bias (body FRD): accel [m/s²], gyro [rad/s]. Models a
// pre-calibration MEMS offset so the firmware boot calibration has something to remove
// (P2-3 contrast test). No-op until a Plant is attached.
// 決定論的な生 IMU バイアス（機体 FRD）を設定: accel[m/s²], gyro[rad/s]。校正前 MEMS
// オフセットを模擬し、ファーム起動校正に除去対象を与える（P2-3 対照試験）。Plant 未接続なら no-op。
void sils_board_set_imu_bias(float ax, float ay, float az, float gx, float gy, float gz);

// Fault injection (scenario `tof_silent`): stop (1) or resume (0) the downward ToF's
// sample output. While stopped the chip model never reports "data ready" (no new sample, no
// I2C error), so the firmware sees the sensor go silent. Independent of the Plant.
// 故障注入（シナリオ `tof_silent`）: 下向き ToF のサンプル出力を停止（1）/再開（0）する。
// 停止中はチップモデルが「データ準備完了」を返さない（新サンプル無し・I2C エラー無し）ので、
// ファームからはセンサが出力停止したように見える。Plant には依存しない。
void sils_board_set_tof_silent(int silent);

// Fault injection (scenario `tof_invalid`): make every sample of the downward ToF invalid ("no
// target", 1) or restore it (0). Samples keep arriving on time, so this is NOT a silence: it is the
// sensor that cannot range the surface below. Independent of the Plant.
// 故障注入（シナリオ `tof_invalid`）: 下向き ToF の全サンプルを無効（「目標なし」、1）にする、または
// 元に戻す（0）。サンプルは時間どおり届き続けるので出力停止ではない: 下の面を測れないセンサ。
// Plant には依存しない。
void sils_board_set_tof_invalid(int invalid);

// Scenario `tof_deadzone`: model (1, the default) or ignore (0) the close-range dead zone of the downward
// ToF (vl53_device.cpp MIN_MM): below it the sensor has no return pulse and reads "no target", as the real
// sensor does on the floor. Independent of the Plant.
// シナリオ `tof_deadzone`: 下向き ToF の近距離の不感帯（vl53_device.cpp の MIN_MM）を模擬する（1、既定）/
// しない（0）。この距離より近いとセンサは反射パルスが無く「目標なし」を返す（実機が床の上でそうなるのと同じ）。
// Plant には依存しない。
void sils_board_set_tof_deadzone(int enabled);

// Scenario `surface`: a raised box (a table) under the craft, in the NED horizontal plane [m] (x north, y east) with its
// top `height_m` above the floor. While the craft's TRUE horizontal position is inside the box, the downward ToF distance
// and the optical-flow height are measured from the box top. `enabled` = 0 removes it. The barometer and the plant's floor
// contact are unchanged (the box is not an obstacle).
// シナリオ `surface`: 機体の下の持ち上がった箱（机）。NED の水平面 [m]（x 北、y 東）、上面は床から `height_m`。機体の
// 真の水平位置が箱の中にある間、下向き ToF の距離とオプティカルフローの高さは箱の上面から測る。`enabled` = 0 で取り除く。
// 気圧計と Plant の床との接触は変えない（箱は障害物ではない）。
void sils_board_set_surface(int enabled, float x_min, float x_max, float y_min, float y_max, float height_m);

// Scenario `flow_bias`: velocity [m/s, body axes] added to the true one the optical flow sees (0, 0 = none, the default).
// A steady error of the flow makes the estimated position drift away from the true one.
// シナリオ `flow_bias`: オプティカルフローが見る真の速度に足す速度 [m/s、機体軸]（0, 0 = 無し、既定）。
// フローの一定の誤差で、推定位置が真の位置からずれていく。
void sils_board_set_flow_bias(float forward_mps, float right_mps);

// The craft's TRUE horizontal position NED [m] and yaw [rad], for the simulated UWB positioning (devices/uwb_source.cpp). Returns 0 when
// no Plant is attached.
// 機体の「真の」水平位置 NED [m] とヨー [rad]。模擬の UWB 測位（devices/uwb_source.cpp）が使う。Plant が接続されていなければ 0 を返す。
int sils_board_true_horizontal_pose(float* north_m, float* east_m, float* yaw_rad);

// The craft's TRUE height above the floor [m], for the simulated distances to the anchors (devices/uwb_tag_sim.cpp).
// 機体の床からの「真の」高さ [m]。アンカーとの距離の模擬（devices/uwb_tag_sim.cpp）が使う。
float sils_board_true_height(void);

// Fault injection (scenario `tof_offline`): the downward ToF stops answering on the I2C bus (1: every transaction is
// NACKed, as if its supply or its bus connection were lost) / answers again (0), but without its configuration: no
// sample until the firmware has reset and initialised it. Unlike `tof_silent` the firmware sees bus errors.
// Independent of the Plant.
// 故障注入（シナリオ `tof_offline`）: 下向き ToF が I2C バスに応答しなくなる（1: 全ての通信が NACK される。電源や
// バスの接続が失われたかのよう）/ 再び応答する（0。ただし設定は失っていて、ファームがリセットして初期化する
// までサンプルを出さない）。`tof_silent` と違い、ファームはバスのエラーを見る。Plant には依存しない。
void sils_board_set_tof_offline(int offline);

// Scenario `baro <key> [value]`: switch on the effects the real BMP280 adds to the true height (plant/baro_model.hpp).
// key: `offset` [m], `drift` [m/s], `wash` [m, x duty^2], `noise` (white, m), `slow` (first-order, m) set one effect and turn the model on;
// `typical [scale]` sets every effect to the typical magnitude times `scale` (default 1); `off` turns the model off.
// Returns 1 when the key is known, 0 otherwise. No-op (returns 1) until a Plant is attached.
// シナリオ `baro <key> [value]`: 実機の BMP280 が真の高さに足す効果（plant/baro_model.hpp）を有効にする。
// key: `offset`[m]・`drift`[m/s]・`wash`[m、× duty^2]・`noise`（白色、m）・`slow`（1 次、m）は効果を 1 つ設定してモデルを ON にする。
// `typical [scale]` は全効果を典型値 × scale（既定 1）にする。`off` でモデルを切る。key が既知なら 1、未知なら 0。Plant 未接続なら何もせず 1。
int sils_board_set_baro(const char* key, float value);

// P8 handling hook (scenario `handle` event → Plant). Begin a physical handling maneuver:
// the hand lifts the (crashed) craft to carry_alt [m up], rights it to level, carries it to
// place_x/place_y [NED m] and sets it back on the ground, over lift/carry/place seconds.
// The Plant prescribes a continuous kinematic trajectory and synthesizes the IMU/ToF/gyro
// (no teleport). No-op until a Plant is attached. RESET_PLAN §13 P8.
// P8 ハンドリングフック（シナリオ `handle` → Plant）。物理ハンドリング動作を開始: 手が（墜落
// した）機体を carry_alt[上方m]へ持上げ、水平へ起こし、place_x/place_y[NED m]へ運び地面に戻す
// （lift/carry/place 秒）。Plant が連続キネマティック軌道を規定し IMU/ToF/gyro を合成（teleport
// なし）。Plant 未接続なら no-op。
void sils_board_handle_place(float carry_alt_m, float place_x_ned, float place_y_ned,
                            float lift_s, float carry_s, float place_s);

#ifdef __cplusplus
}  // extern "C"
#endif
