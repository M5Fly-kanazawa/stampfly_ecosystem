/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file data_types.hpp
 * @brief Topic data type definitions
 *        トピックデータ型定義
 *
 * All data structures exchanged between components via Pub-Sub topics.
 * Sensor topics carry raw data only — filtering is the subscriber's
 * responsibility.
 *
 * Pub-Subトピック経由でコンポーネント間で交換される全データ構造体。
 * センサトピックは生値のみを運ぶ — フィルタリングは購読者側の責務。
 *
 * @design architecture.md §3 — Topic data types                       [OK]
 * @design detailed_design.md §2 — Data type definitions               [OK]
 * @design coding_and_education.md §2 — Bilingual comments             [OK]
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace sf {

// =============================================================================
// Sensor Data Types
// センサデータ型（生値のみ）
// =============================================================================

/// IMU data from BMI270 (400Hz)
/// IMUデータ — BMI270（400Hz）
struct ImuData {
    float accel[3];       // Accelerometer [m/s²]  / 加速度
    float gyro[3];        // Gyroscope [rad/s]     / ジャイロ
    float temperature;    // Chip temperature [°C]  / チップ温度
    uint32_t timestamp;   // Microseconds [us]     / マイクロ秒
};

/// ToF distance data from VL53L3CX (30Hz)
/// ToF距離データ — VL53L3CX（30Hz）
struct TofData {
    float distance;       // Distance [m]          / 距離
    uint8_t status;       // Sensor status code (VL53LX range status; 0 = valid, 254 = every target invalid, 255 = no target) / センサステータス（VL53LX の range status。0 = 有効、254 = 全ターゲット無効、255 = ターゲットなし）
    bool valid;           // Data validity flag    / データ有効フラグ
    uint32_t timestamp;   // [us]
    // Measurement-quality diagnostics the driver reports with each sample (log only; no consumer
    // decides on them). 0 when there is no target (status 255) and for a sample that did not come from the
    // driver (the plant model of the host simulation).
    // ドライバがサンプルごとに返す測定品質の診断値（ログ専用。これで判断する側はいない）。ターゲットなし
    // （status 255）のときと、ドライバ由来でないサンプル（ホストのシミュレーションの力学モデル）では 0。
    float signal_rate;    // Return signal rate [Mcps] (megacounts per second) / 反射信号レート [Mcps]（メガカウント毎秒）
    float ambient_rate;   // Ambient light rate [Mcps]                        / 環境光レート [Mcps]
    float sigma_mm;       // Range standard deviation estimate [mm]           / 距離の標準偏差の推定 [mm]
};

/// Optical flow data from PMW3901 (100Hz)
/// オプティカルフローデータ — PMW3901（100Hz）
struct FlowData {
    int16_t dx;           // X displacement [counts] / X変位
    int16_t dy;           // Y displacement [counts] / Y変位
    uint8_t squal;        // Surface quality        / 表面品質
    uint32_t timestamp;   // [us]
};

/// Position fix of the ultra-wideband (UWB) positioning system (about 28 Hz with 4 anchors)
/// 超広帯域無線（UWB）測位の測位値（アンカー 4 台で約 28 Hz）
///
/// Room frame: right-handed, z up, origin and axes as the anchor positions define them.
/// 部屋座標: z が上の右手系。原点と軸はアンカーの座標の決め方による。
struct UwbFix {
    float    position_room[3]; // [m] x, y, z in the room frame / 部屋座標の x, y, z
    float    sigma_m;          // [m] horizontal standard deviation reported by the solver (0 = not reported) / ソルバが出す水平の標準偏差（0 = なし）
    uint8_t  anchors_used;     // anchors in the solution / 計算に使ったアンカーの数
    bool     valid;            // the solver accepted the fix / ソルバが測位値を有効とした
    uint32_t timestamp;        // [us] when the ranges were MEASURED, not when the fix was published / 発行した時刻でなく、測距した時刻
};

/// One UWB fix expressed in the estimator's frame (UwbRoomAlignment → IEstimator::updateUwb)
/// 推定器の座標系で表した UWB の測位値 1 つ（UwbRoomAlignment → IEstimator::updateUwb）
struct UwbPosition {
    float north_m;   // [m] at the time of the measurement / 測定した時刻の位置
    float east_m;    // [m] at the time of the measurement / 測定した時刻の位置
    float sigma_m;   // [m] horizontal standard deviation (0 = not reported) / 水平の標準偏差（0 = なし）
    float age_s;     // [s] time since the measurement / 測定からの経過時間
};

/// Largest number of UWB anchors / UWB アンカーの最大数
inline constexpr int kUwbMaxAnchors = 8;

/// How far UwbTask has come / UwbTask がどこまで進んだか
enum class UwbTaskState : uint8_t {
    NotStarted = 0,  // the radio is not checked yet / 無線チップをまだ確認していない
    ModuleAbsent,    // no radio, or it could not be started; the task has ended / 無線チップが無いか起動できず、タスクは終了した
    NoAnchors,       // radio present, uwb.anchor.count is 0; the task has ended / 無線チップはあるが uwb.anchor.count が 0。タスクは終了した
    Ranging,         // measuring / 測定中
};

/// How the UWB fixes are used (published by ImuTask when it changes). Whether the estimator applies them at all is the
/// parameter eskf.use_uwb.
/// UWB の測位値をどう使っているか（変わったときに ImuTask が発行する）。推定器がそもそも適用するかは、パラメータ
/// eskf.use_uwb が決める。
enum class UwbAidingState : uint8_t {
    NoFixes = 0,      // no fix in the last second / 直近の 1 s に測位値が無い
    LearningOrigin,   // fixes arrive, the origin is not known yet / 測位値は届くが、原点がまだ決まっていない
    Ready,            // fixes can be converted to the estimator's frame / 測位値を推定器の座標系に変換できる
    HeadingWrong,     // the heading is wrong or unknown: no fix is used until the craft is on the floor / 方位が誤っているか不明: 床に戻るまで測位値を使わない
};

struct UwbAiding {
    float          origin_room[2];  // [m] room x, y of the estimator's origin; valid in Ready / 推定器の原点の部屋座標 x, y。Ready のとき有効
    float          heading_offset;  // [rad] nose from room +X, clockwise from above, measured while moving; 0 = not measured / 部屋の +X から機首までの角度（上から見て時計回りが正）。移動中に測る。0 = 未測定
    uint32_t       timestamp;       // [us]
    UwbAidingState state;
};

/// What the UWB module on the craft measured in one ranging cycle, for the log and the CLI. Nothing in the estimator or
/// the control reads it; the fixes for the estimator are `UwbFix` on sensor_uwb.
/// 機体の UWB モジュールが測距 1 周で測った内容。ログと CLI のため。推定も制御も読まない。推定器に渡す測位値は
/// sensor_uwb の `UwbFix`。
struct UwbMeasurement {
    float    position_room[3];            // [m] x, y, z in the room frame; valid only while `valid` / 部屋座標。`valid` のときだけ有効
    float    sigma_m;                     // [m] position standard deviation reported by the solver / ソルバが出す位置の標準偏差
    float    residual_m;                  // [m] RMS of the distance residuals / 距離の残差の二乗平均平方根
    float    distance_m[kUwbMaxAnchors];  // [m] as measured, antenna delay not removed; 0 = no answer / 測定値のまま（アンテナ遅延を引く前）。0 = 応答なし
    uint32_t attempts[kUwbMaxAnchors];    // cycles in which each anchor was polled, since boot / 各アンカーを呼んだ周の数（起動から）
    uint32_t successes[kUwbMaxAnchors];   // cycles that gave a distance, since boot / 距離が得られた周の数（起動から）
    uint32_t device_id;                   // radio chip id (0xDECA0314 = QM33120W) / 無線チップの識別番号（0xDECA0314 = QM33120W）
    uint32_t cycle_ms;                    // time to range with all anchors / 全アンカーとの測距にかかった時間
    uint32_t solve_us;                    // time spent in the solver / ソルバにかかった時間
    uint32_t stack_free_bytes;            // smallest free stack of UwbTask since boot / UwbTask のスタックの空きの最小値（起動から）
    uint32_t timestamp;                   // [us] when the distances were measured, 0 = nothing measured yet / 測距した時刻。0 = まだ測っていない
    UwbTaskState state;
    uint8_t  anchors_configured;          // uwb.anchor.count at boot / 起動時の uwb.anchor.count
    uint8_t  anchors_used;                // distances the solver used / ソルバが使った距離の数
    uint8_t  excluded_mask;               // bit i: distance of anchor i rejected as an outlier / ビット i: アンカー i の距離を外れ値として捨てた
    bool     valid;                       // the solver accepted the position / ソルバが位置を有効とした
    bool     ambiguous;                   // a mirror image of the position fits as well / 位置の鏡像も同じくらい合う
    bool     fixed_height;                // z is uwb.fixed_height + the estimated altitude, not measured by UWB / z は UWB の測定値でなく、uwb.fixed_height ＋ 推定高度
};

/// Magnetometer data from BMM150 (25Hz)
/// 地磁気データ — BMM150（25Hz）
struct MagData {
    float mag[3];         // Magnetic field [uT]   / 磁場
    bool  calibrated;     // Hard/soft-iron correction applied (MagTask) / 校正適用済み
    uint32_t timestamp;   // [us]
};

/// Barometer data from BMP280 (50Hz)
/// 気圧データ — BMP280（50Hz）
struct BaroData {
    float pressure;       // Pressure [Pa]         / 気圧
    float temperature;    // Temperature [°C]      / 温度
    float altitude;       // Pressure-derived [m]  / 気圧高度
    uint32_t timestamp;   // [us]
};

/// Power monitor data from INA3221 (10Hz)
/// 電源モニタデータ — INA3221（10Hz）
struct PowerData {
    float voltage;        // Battery voltage [V]   / バッテリー電圧
    float current;        // Current draw [mA]     / 電流
    float power;          // Power consumption [mW] / 消費電力
    uint32_t timestamp;   // [us]
};

/// Latest raw async-sensor readings, mirrored by ImuTask (the SPSC queue consumer)
/// into a Latest topic so monitors (CLI `sensor`, telemetry) can peek WITHOUT stealing
/// from the sensor_tof/flow/mag/baro queues (single-consumer SPSC). Updated each cycle.
/// 非同期センサの最新生値。ImuTask（SPSC キューの単一 consumer）が Latest トピックへミラーし、
/// 監視側（CLI `sensor`・テレメトリ）が sensor_tof/flow/mag/baro キューから奪わず覗けるように
/// する。毎サイクル更新。
struct SensorSnapshot {
    float    mag[3];          // Magnetometer [uT]        / 地磁気
    float    baro_pressure;   // Barometer pressure [Pa]  / 気圧
    float    baro_altitude;   // Pressure altitude [m] (ABSOLUTE: weather and place) / 気圧高度（絶対値: 天候と場所で決まる）
    // Floor-relative barometric height (BarometricHeightEstimator), updated with every NEW baro conversion.
    // OBSERVATION ONLY: no controller, estimator or detector reads it.
    // 床基準の気圧高度（BarometricHeightEstimator）。気圧計の「新しい」変換ごとに更新する。観測専用: 制御器・推定器・検出器は読まない。
    float    baro_height;           // [m] height above the floor, offset-corrected / 床からの高さ（オフセット補正済み）
    float    baro_offset;           // [m] learned offset (absolute altitude - floor zero - ToF height) / 学習したオフセット
    uint8_t  baro_height_flags;     // bit0 = valid (a floor zero is held or an offset is learned), bit1 = learned since the last ARM / bit0 = 有効、bit1 = 最後の ARM 以降に学習済み
    uint16_t baro_offset_age_decis; // [0.1 s] time since the offset was last updated, saturating; 0xFFFF = never / オフセットを最後に更新してからの時間（飽和）。0xFFFF = 未学習
    float    tof_distance;    // ToF distance [m]         / ToF 距離
    uint8_t  tof_status;      // ToF status code          / ToF ステータス
    bool     tof_valid;       // ToF validity             / ToF 有効
    int16_t  flow_dx;         // Optical flow dx [counts] / フロー dx
    int16_t  flow_dy;         // Optical flow dy [counts] / フロー dy
    uint8_t  flow_squal;      // Flow surface quality     / フロー品質
    float    tof_front_distance;   // Front ToF distance [m]   / 前方 ToF 距離
    uint8_t  tof_front_status;     // Front ToF status code    / 前方 ToF ステータス
    // ToF measurement-quality diagnostics (TofData::signal_rate / ambient_rate / sigma_mm of the latest
    // sample of each sensor), for the 1 Hz status packet.
    // ToF の測定品質の診断値（各センサの最新サンプルの TofData::signal_rate / ambient_rate / sigma_mm）。
    // 1 Hz のステータスパケット用。
    float    tof_signal_rate;      // [Mcps] bottom / 底面
    float    tof_ambient_rate;     // [Mcps] bottom / 底面
    float    tof_sigma_mm;         // [mm]   bottom / 底面
    float    tof_front_signal_rate;   // [Mcps] front / 前方
    float    tof_front_ambient_rate;  // [Mcps] front / 前方
    float    tof_front_sigma_mm;      // [mm]   front / 前方
    // Per-sensor sample timestamps (the producing sensor's own stamp). The Data
    // Stream uses a CHANGE in these to detect "new sample" per sensor — the
    // shared snapshot timestamp below cannot tell which sensor updated.
    // センサ別サンプル時刻（各センサ自身の刻印）。Data Stream はこの「変化」で
    // センサ毎の新サンプルを検出する — 下の共有時刻ではどのセンサが更新したか
    // 分からない。
    uint32_t mag_timestamp;   // [us] last mag sample   / 最終 mag サンプル時刻
    uint32_t baro_timestamp;  // [us] last baro sample  / 最終 baro サンプル時刻
    uint32_t tof_timestamp;   // [us] last ToF sample   / 最終 ToF サンプル時刻
    uint32_t flow_timestamp;  // [us] last flow sample  / 最終 flow サンプル時刻
    uint32_t tof_front_timestamp;  // [us] last front-ToF sample (0 = sensor absent) / 最終前方 ToF サンプル時刻（0 = センサ無し）
    uint32_t timestamp;       // [us] snapshot publish time / スナップショット発行時刻
};

// =============================================================================
// Estimation Data Types
// 推定データ型
// =============================================================================

/// State estimate output (400Hz)
/// 状態推定出力（400Hz）
struct StateEstimate {
    float attitude[4];    // Quaternion [w,x,y,z]  / 姿勢クォータニオン
    float position[3];    // Position [m] NED      / 位置
    float velocity[3];    // Velocity [m/s] NED    / 速度
    float gyro_bias[3];   // Gyro bias [rad/s]     / ジャイロバイアス
    float accel_bias[3];  // Accel bias [m/s²]     / 加速度バイアス
    float angular_rate[3];// Body rate [rad/s] FRD / 機体角速度（バイアス補正済み, gyro−bias）
    float specific_force[3]; // Bias-corrected specific force [m/s²] body FRD / バイアス補正済みの加速度計測定値（機体FRD）
    uint8_t sensor_mask;  // Active sensor bitmask / 有効センサマスク
    uint32_t timestamp;   // [us]
    // The two fields below are NOT populated by the estimator (core
    // components may not touch Pub-Sub topics). ControlTask (task layer)
    // fills them into its LOCAL copy of this struct — read from
    // sensor_power/sensor_snapshot — before calling IController::compute(),
    // so a core controller can still see them via its normal state
    // parameter (flip-maneuver-plan.md §3.1 C5/C6 gates; see
    // PidController::buildFlipInput() and control_task.cpp).
    // 以下2フィールドは推定器が埋めない（コア部品は Pub-Sub トピックに触れない）。
    // ControlTask（タスク層）が sensor_power/sensor_snapshot から読み、
    // IController::compute() を呼ぶ前にこの構造体の「ローカルコピー」へ
    // 注入する — コアの制御器も通常の state 引数経由でこれらを見られる
    // （flip-maneuver-plan.md §3.1 C5/C6 判定。PidController::buildFlipInput()
    // と control_task.cpp 参照）。
    float battery_voltage; // [V] live pack voltage, injected by ControlTask / 実電源電圧、ControlTaskが注入
    bool  tof_valid;       // ToF observation currently usable, injected by ControlTask / ToF観測が使用可能、ControlTaskが注入
    bool  tof_silent;      // A downward-ToF silence EPISODE is in progress (no new sample for
                           // sf::limits::kTofSilenceUs, only invalid samples while flying, or the
                           // estimator has not re-acquired the ToF yet; NOT one out-of-range
                           // sample): the altitude estimate cannot be trusted, so the autonomous
                           // landing descends blind (velocity loop on an accelerometer-based estimate). Injected by
                           // ControlTask from failsafe_status (through FailsafeStatusGuard).
                           // 下向き ToF の出力停止の「エピソード」が進行中（sf::limits::kTofSilenceUs
                           // の間新サンプル無し、飛行中に無効サンプルだけ、または推定器がまだ ToF を
                           // 取り込み直していない。単発の範囲外ではない）: 高度推定を信用できない
                           // ので、自動着陸は ToF なしの降下（加速度計に基づく速度推定の速度ループ）で降りる。
                           // ControlTask が failsafe_status から（FailsafeStatusGuard を通して）注入。
    bool  airborne;        // The ground-contact verdict says airborne (system_status.airborne, published by
                           // ImuTask; airborne side 0.15 m): then the estimator's vertical state is FREE for sure.
                           // It is the CONSERVATIVE reading of "free": the estimator is released earlier, at
                           // kEstimatorReleaseHeightM (0.08 m), so between the two heights (about 0.2 s of the
                           // take-off climb) this is false although the estimate already runs (detailed_design.md
                           // note 16). While it is false, treat state.velocity as saying nothing about the climb. Injected by
                           // ControlTask; the vertical velocity estimator (vertical_velocity_estimator.hpp)
                           // follows the ESKF only while this is true AND the ToF is not silent.
                           // 接地の判定が「空中」（ImuTask が発行する system_status.airborne。空中側 0.15 m）:
                           // このとき推定器の鉛直状態は確実に「自由」。「自由」の保守的な読み: 推定器は
                           // kEstimatorReleaseHeightM（0.08 m）でより早く解放されるので、2 つの高さの間（離陸の上昇の約 0.2 s）は
                           // 推定がすでに動いていてもこれは false（detailed_design.md 注16）。false の間は、
                           // state.velocity は上昇を表さないものとして扱う。ControlTask が注入する。鉛直速度の
                           // 推定器（vertical_velocity_estimator.hpp）は、これが true かつ ToF が出力停止でない間だけ
                           // ESKF に従う。
};

// =============================================================================
// Command Data Types
// コマンドデータ型
// =============================================================================

/// Raw pilot input as delivered by the comm link, BEFORE normalization.
/// sf_comm (HAL, responsibility #9) latches the decoded wire packet here as a
/// FACT and does not interpret it; sf_command (Service, responsibility #8) reads
/// it and produces the normalized CommandSetpoint + PilotRequest. This keeps the
/// physical-layer (comm) and the command-processing layer (command) decoupled.
/// 正規化前の生パイロット入力。sf_comm（HAL・責務#9）が復号した電波パケットを「事実」
/// として保持するだけで解釈しない。sf_command（Service・責務#8）がこれを読み、正規化済み
/// CommandSetpoint と PilotRequest を生成する。物理層（comm）とコマンド処理層（command）
/// を疎結合に保つ。
struct RawControlInput {
    uint16_t throttle;    // Raw 12-bit ADC [0..4095], 2048 = zero  / 生スロットル
    uint16_t roll;        // Raw 12-bit ADC [0..4095], 2048 = centre/ 生ロール
    uint16_t pitch;       // Raw 12-bit ADC [0..4095], 2048 = centre/ 生ピッチ
    uint16_t yaw;         // Raw 12-bit ADC [0..4095], 2048 = centre/ 生ヨー
    uint8_t  flags;       // Discrete switch bits (protocol SSOT)   / スイッチビット
    uint8_t  source;      // Input source ID (CommandSource)        / 入力ソースID
    uint32_t timestamp;   // [us]; 0 = never                        / 0=未受信
};

/// Pilot/API command setpoint
/// パイロット/APIコマンドセットポイント
struct CommandSetpoint {
    float throttle;       // Throttle [0..1], centre(2048)=0=off, top=1=max thrust —
                          // STABILIZE/ACRO direct thrust (upper half only, lower clipped).
                          // スロットル [0..1]、中央(2048)=0=OFF、上端=1=最大推力（STABILIZE/ACRO の
                          // 直接推力。上半分のみ、下半分はクリップ）
    float throttle_axis;  // Symmetric throttle [-1..1], centre(2048)=0 — ALT_HOLD/POS_HOLD
                          // vertical: 0=hold, up=climb, down=descend (target altitude up/down).
                          // 対称スロットル [-1..1]、中央(2048)=0 — ALT_HOLD/POS_HOLD の鉛直:
                          // 0=ホールド、上=上昇、下=降下（目標高度を上下）
    float roll;           // Roll command [-1..1]  / ロール指令
    float pitch;          // Pitch command [-1..1] / ピッチ指令
    float yaw;            // Yaw command [-1..1]   / ヨー指令
    uint8_t source;       // Input source ID       / 入力ソースID
    uint32_t timestamp;   // [us]
};

/// Discrete pilot requests (ARM switch + flight-mode selection), carried SEPARATELY
/// from the continuous CommandSetpoint stick stream. sf_command decodes the flags
/// byte (delivered raw by sf_comm) and publishes these as FACTS (it does not decide);
/// the StateManager — the sole transition authority — edge-detects ARM and applies
/// the mode (R5: this flows by topic, not a direct call). 離散パイロット要求（ARM
/// スイッチ＋飛行モード選択）。連続スティックの CommandSetpoint とは分離して運ぶ。
/// sf_command が（sf_comm が生で渡した）flags をデコードし「事実」として発行（判断しない）。
/// 判断は唯一の遷移実行者 StateManager が行う（R5: 直接呼び出しでなくトピック経由）。
struct PilotRequest {
    bool     arm;         // ARM switch          (flags bit0) / ARM スイッチ
    bool     flip_button; // FLIP button         (flags bit1) / FLIP ボタン
    bool     acro;        // ACRO/rate request   (flags bit2) / ACRO（レート）要求
    bool     alt_hold;    // ALTITUDE_HOLD switch(flags bit3) / 高度保持スイッチ
    bool     pos_hold;    // POSITION_HOLD switch(flags bit4) / 位置保持スイッチ
    uint8_t  source;      // input source ID                 / 入力ソース ID
    uint32_t timestamp;   // [us]; 0 = never published        / 0=未発行
};

// =============================================================================
// Input Event Data Types
// 入力イベントデータ型
// =============================================================================

/// Button gesture detected by ButtonTask at the GPIO. ButtonTask reports the gesture as
/// a FACT (it does not decide the action); the StateManager — the sole transition
/// authority — maps a click to an ARM/DISARM toggle (architecture §2: detection reports,
/// state management decides; R5: by topic, not a direct call). The 3 s / 5 s long-press
/// gestures are reserved for pairing / system-reset handling.
/// ButtonTask が GPIO で検出したボタンジェスチャ。ButtonTask はジェスチャを「事実」として
/// 報告するだけで動作を決めない。判断は唯一の遷移実行者 StateManager が行い、クリックを
/// ARM/DISARM トグルに対応づける（architecture §2: 検出は報告・判断は状態管理、R5: 直接
/// 呼び出しでなくトピック経由）。3秒/5秒の長押しはペアリング/システムリセット用に予約。
enum class ButtonGesture : uint8_t {
    None        = 0,   // no gesture                   / ジェスチャなし
    Click       = 1,   // short press (<1 s)           / 短押し
    DoubleClick = 2,   // two quick clicks             / ダブルクリック
    LongPress3s = 3,   // held 3 s (clear pairing)     / 長押し3秒
    LongPress5s = 4,   // held 5 s (system reset)      / 長押し5秒
};

/// Button event — ButtonTask publishes the detected gesture; StateTask consumes it.
/// ボタンイベント — ButtonTask が検出ジェスチャを発行し、StateTask が消費する。
struct ButtonEvent {
    uint8_t  gesture;     // ButtonGesture value         / ButtonGesture の値
    uint32_t timestamp;   // [us]; 0 = never published   / 0=未発行
};

// =============================================================================
// Control Data Types
// 制御データ型
// =============================================================================

/// Control output: thrust and torque in body frame
/// 制御出力: 機体座標系での推力とトルク
struct ControlOutput {
    float thrust;         // Total thrust [N]      / 全推力
    float torque[3];      // Torque [Nm] R,P,Y     / トルク
    // Cascade setpoints, exported for the Data Stream (analysis/identification:
    // the rate-loop reference at the control rate is what closes the loop on paper).
    // カスケードの目標値。Data Stream 用に公開（解析・同定では制御周期のレート目標が
    // ループを机上で閉じるのに必要）。
    float rate_ref[3];    // Inner-loop rate setpoint [rad/s] R,P,Y / 内側ループ角速度目標
    float angle_ref[2];   // Outer-loop tilt setpoint [rad] R,P (0 in ACRO) / 外側ループ傾き目標
    uint32_t timestamp;   // [us]
};

// =============================================================================
// Data Stream (requirements §7: analysis log at the CONTROL RATE)
// データストリーム（要件§7: 制御周期の解析用ログ）
// =============================================================================

/// One consolidated 400Hz record for the Data Stream. ControlTask builds and
/// publishes one per control cycle (it is the only place where the same cycle's
/// IMU sample, estimate, and control setpoints are all in hand); the
/// TelemetryTask drains the ring at 50Hz and batches 8 records per UDP packet
/// (same wire format and bandwidth design as the proven firmware/vehicle:
/// 50 sendto/s ≈ 48 KB/s).
/// Data Stream 用の 400Hz 統合レコード。ControlTask が制御周期毎に 1 件組んで発行
/// する（同一周期の IMU サンプル・推定値・制御目標が全て手元に揃う唯一の場所）。
/// TelemetryTask が 50Hz でリングを排出し UDP 1 パケットに 8 件をバッチする
/// （実証済み firmware/vehicle と同じ電文・帯域設計: 50 sendto/s ≈ 48KB/s）。
struct LogStreamSample {
    uint32_t timestamp;     // [us] IMU sample time          / IMU サンプル時刻
    float gyro[3];          // [rad/s] raw gyro, body FRD    / 生ジャイロ
    float accel[3];         // [m/s²] raw accel, body FRD    / 生加速度
    float quat[4];          // estimator attitude [w,x,y,z]  / 推定姿勢
    float gyro_bias[3];     // [rad/s] estimator gyro bias   / ジャイロバイアス推定
    float accel_bias[3];    // [m/s²] estimator accel bias   / 加速度バイアス推定
    float pos[3];           // [m] NED position estimate     / 位置推定
    float vel[3];           // [m/s] NED velocity estimate   / 速度推定
    float rate_ref[3];      // [rad/s] inner-loop setpoint   / 内側ループ角速度目標
    float angle_ref[2];     // [rad] tilt setpoint R,P       / 傾き目標
    float thrust;           // [N] commanded total thrust    / 指令総推力
    float torque[3];        // [Nm] commanded body torque R,P,Y (pre-mixer,
                             // control_output.torque)        / 指令機体トルク（ミキサー前）
    float duty[4];          // motor duty FR,RR,RL,FL        / モータ duty
    uint8_t flight_mode;    // FlightMode value              / フライトモード
    uint8_t flight_state;   // FlightState value             / フライト状態
    uint8_t flip_phase;     // FlipPhase value (0 = Idle)    / フリップのフェーズ（0=Idle）
    uint8_t flip_result;    // FlipResult value              / フリップの結果
    float   flip_phi_rad;   // [rad] flip rotation angle accumulated so far
                            //                               / フリップの積算回転角
};

// =============================================================================
// Actuation Data Types
// アクチュエーションデータ型
// =============================================================================

/// Motor duty output
/// モーターduty出力
struct MotorOutput {
    float duty[4];        // Motor duty [0..1] M1-M4 / モーターduty
    uint32_t timestamp;   // [us]
};

// =============================================================================
// System Data Types
// システムデータ型
// =============================================================================

/// Why ARM is currently refused (pre-arm gates) — the SINGLE reason, in gate priority order
/// (first failing gate wins). Evaluated once by StateManager (the only place the gates live)
/// and published in SystemMode.arm_block; NotifyTask (LED/tone) and the CLI read it instead
/// of re-deriving the gates. It is independent of the flight state: None means "the gates
/// pass", not "ARM is accepted" (requestArm() additionally requires IDLE_GROUND).
/// ARM が今拒否される理由（ARM 前判定）— 判定の優先順で「ただ1つ」（最初に落ちた判定が勝つ）。
/// StateManager（判定の唯一の置き場）が1回評価して SystemMode.arm_block に発行し、
/// NotifyTask（LED/音）と CLI は判定を再導出せずこれを読む。飛行状態とは独立: None は
/// 「判定を通る」の意で「ARM が受理される」ではない（requestArm() は更に IDLE_GROUND を要求）。
enum class ArmBlock : uint8_t {
    None         = 0,   // all pre-arm gates pass                        / 全判定を通る
    Pairing      = 1,   // searching for a transmitter                   / 送信機を探索中
    Battery      = 2,   // USB power or critically low battery          / USB 給電/危険な低電圧
    Calibrating  = 3,   // boot gyro/accel calibration not complete      / 起動校正が未完了
    BenchRelevel = 4,   // bench motor test active / re-level pending    / モータテスト中/再水平化待ち
    TiltPending  = 5,   // attitude check not judged yet (~1 s after reset) / 姿勢判定が未完了
    TiltMismatch = 6,   // estimate disagrees with gravity (place level) / 推定が重力と不一致
    TofSilent    = 7,   // a downward-ToF silence episode is in progress: no new samples, or the
                        // estimator has not re-acquired the ToF yet (NOT the same as a single
                        // out-of-range reading) / 下向き ToF の出力停止エピソード中: 新サンプルが
                        // 来ない、または推定器がまだ ToF を取り込み直していない（単発の範囲外の
                        // 読みとは別物）
                        // NOTE: appended LAST so the logged values 1..6 stay valid, but its
                        // gate priority is between BenchRelevel and TiltPending (gate 3b).
                        // 注: 記録済みの値 1..6 を保つため末尾に追加したが、判定の優先順位は
                        // BenchRelevel と TiltPending の間（判定 3b）。
};

/// Get human-readable ARM-block reason name
/// ARM 阻害理由の名前を取得する
inline const char* armBlockName(ArmBlock reason)
{
    switch (reason) {
        case ArmBlock::None:         return "None";
        case ArmBlock::Pairing:      return "Pairing";
        case ArmBlock::Battery:      return "Battery";
        case ArmBlock::Calibrating:  return "Calibrating";
        case ArmBlock::BenchRelevel: return "BenchRelevel";
        case ArmBlock::TiltPending:  return "TiltPending";
        case ArmBlock::TiltMismatch: return "TiltMismatch";
        case ArmBlock::TofSilent:    return "TofSilent";
        default:                     return "UNKNOWN";
    }
}

/// Why a flight-mode change request is refused (published in SystemMode.mode_block).
/// Not a state: it is set when StateManager::requestModeChange() refuses a mode and cleared
/// when a request is accepted or the condition ends.
/// フライトモード変更要求が拒否される理由（SystemMode.mode_block に発行）。状態ではない:
/// StateManager::requestModeChange() がモードを拒否したときに立ち、要求が受理されるか条件が
/// 解消すると下りる。
enum class ModeBlock : uint8_t {
    None      = 0,   // no refused request pending / 拒否中の要求なし
    TofSilent = 1,   // ALT_HOLD/POS_HOLD refused on the GROUND: a ToF-silence episode is in progress.
                     // The request persists and applies by itself when the episode ends.
                     // 地上で ALT_HOLD/POS_HOLD を拒否: ToF 出力停止のエピソード中。要求は持続し、
                     // エピソードが終わると自動で適用される。
    TofSwitchConsumed = 2,   // ALT_HOLD/POS_HOLD refused IN FLIGHT during an episode: the switch edge
                             // is CONSUMED (never applied by itself), the pilot must flip the switch again
                             // 飛行中のエピソードで ALT_HOLD/POS_HOLD を拒否: スイッチのエッジは「消費」
                             // され（自動では適用されない）、パイロットがスイッチを入れ直す必要がある
};

/// Get human-readable mode-block reason name
/// モード阻害理由の名前を取得する
inline const char* modeBlockName(ModeBlock reason)
{
    switch (reason) {
        case ModeBlock::None:      return "None";
        case ModeBlock::TofSilent: return "TofSilent";
        case ModeBlock::TofSwitchConsumed: return "TofSwitchConsumed";
        default:                   return "UNKNOWN";
    }
}

/// Current flight state and mode
/// 現在のフライト状態とモード
struct SystemMode {
    uint8_t state;        // FlightState enum      / フライト状態
    uint8_t sub_mode;     // FlightMode enum       / フライトモード
    bool armed;           // Armed flag            / ARM状態
    uint8_t arm_block;    // ArmBlock enum — why ARM is refused now (None = gates pass)
                          // ArmBlock — 今 ARM が拒否される理由（None=判定を通る）
    uint8_t mode_block;   // ModeBlock enum — why the latest flight-mode change request was
                          // refused (None = no refused request pending)
                          // ModeBlock — 直近のモード変更要求が拒否された理由（None=拒否中の要求なし）
    uint32_t timestamp;   // [us]
    uint32_t state_since_us;  // [us] when `state` was entered (StateManager::enterState): the ONE clock of "time in this state" (TAKEOFF elapsed time: ImuTask's ToF-invalid rule and StateTask's abort).
                          // Read the elapsed time as an unsigned difference now - state_since_us (correct across a wrap).
                          // `state` に入った時刻（StateManager::enterState）: 「この状態にいる時間」の唯一の時計（TAKEOFF の経過時間: ImuTask の ToF 無効の規則と StateTask の中止）。
                          // 経過時間は符号なしの差 now - state_since_us で読む（巻き戻りをまたいでも正しい）。
};

/// System alert from failsafe
/// フェイルセーフからのシステムアラート
struct SystemAlert {
    uint8_t type;         // Alert type enum       / アラート種別
    uint8_t severity;     // Severity level        / 重要度
    uint32_t timestamp;   // [us]
};

/// Why the downward ToF is in a silence episode (FailsafeStatus.tof_reason). 0 = no episode.
/// 下向き ToF が出力停止のエピソード中である理由（FailsafeStatus.tof_reason）。0 = エピソードなし。
enum class ToFSilenceReason : uint8_t {
    None         = 0,   // no episode / エピソードなし
    NoSample     = 1,   // no new sample for kTofSilenceUs (sensor stopped) / 新サンプルが来ない（センサ停止）
    InvalidStuck = 2,   // flying, only invalid samples for kTofInvalidPersistUs / 飛行中に無効サンプルだけが続く
    Reacquiring  = 3,   // samples are back, the estimator has not re-acquired the ToF yet
                        // サンプルは戻ったが、推定器がまだ ToF を取り込み直していない
    StatusStale  = 4,   // failsafe_status itself is not refreshed (set by the READER)
                        // failsafe_status 自体が更新されない（読む側が設定する）
};

/// Human-readable ToF-silence reason / ToF 出力停止の理由の名前
inline const char* toFSilenceReasonName(ToFSilenceReason reason)
{
    switch (reason) {
        case ToFSilenceReason::None:         return "none";
        case ToFSilenceReason::NoSample:     return "no new sample";
        case ToFSilenceReason::InvalidStuck: return "only invalid samples while flying";
        case ToFSilenceReason::Reacquiring:  return "estimator has not re-acquired the ToF yet";
        case ToFSilenceReason::StatusStale:  return "failsafe status is stale";
        default:                             return "UNKNOWN";
    }
}

/// Failsafe level facts — published by Failsafe (PowerTask, 10 Hz) every update. Alerts
/// (system_alert) carry the EVENTS; this carries the standing LEVEL that other components read
/// (StateManager pre-arm / mode gates, ImuTask ground-contact trust, ControlTask blind landing).
/// Readers go through sf::FailsafeStatusGuard (failsafe_status_guard.hpp), which turns a status
/// that is no longer refreshed into "silent".
/// フェイルセーフのレベル（継続状態）の事実 — Failsafe（PowerTask、10 Hz）が毎回発行する。
/// アラート（system_alert）は「イベント」を運び、こちらは他の部品が読む「継続状態」を運ぶ
/// （StateManager の ARM 前・モード判定、ImuTask の接地フラグ信用、ControlTask の ToF なし着陸）。
/// 読む側は sf::FailsafeStatusGuard（failsafe_status_guard.hpp）を通す。更新されなくなった状態は
/// 「出力停止」に読み替えられる。
struct FailsafeStatus {
    bool     tof_silent;  // A ToF-silence EPISODE is in progress: from the loss (no new sample for
                          // kTofSilenceUs, or only invalid samples while flying for
                          // kTofInvalidPersistUs) until the estimator has RE-ACQUIRED the ToF
                          // (tof_health_tracker.hpp). While set, nothing may trust the ToF altitude.
                          // 下向き ToF の出力停止の「エピソード」が進行中: 喪失（kTofSilenceUs の間
                          // 新サンプル無し、または飛行中に無効サンプルだけが kTofInvalidPersistUs
                          // 続く）から、推定器が ToF を「取り込み直す」まで。立っている間は、誰も
                          // ToF の高度を信用してはならない。
    uint8_t  tof_reason;  // ToFSilenceReason (0 while tof_silent is false) / ToFSilenceReason（tof_silent が偽なら 0）
    uint32_t timestamp;   // [us]
};

/// What the estimator did with the last ToF sample (IEstimator::lastToFObservation()).
/// 推定器が直近の ToF サンプルをどう扱ったか（IEstimator::lastToFObservation()）。
struct ToFObservation {
    bool  adopted      = false;   // the sample passed every gate and updated the state / 全ての判定を通り、状態を更新した
    float innovation_m = 0.0f;    // |ToF height - estimated height| before the update [m] / 更新前の |ToF の高さ − 推定高度|
};

/// What ImuTask knows about the downward ToF and the estimator's use of it — published by ImuTask
/// (the only consumer of the ToF samples) at every ToF sample; Failsafe turns it into the verdict
/// on failsafe_status. A fact, not a decision.
/// 下向き ToF と、推定器による ToF の使われ方について ImuTask が持っていること — ToF サンプルの
/// 唯一の消費者である ImuTask がサンプルごとに発行する。Failsafe がこれを failsafe_status の判定に
/// 変える。事実であって判断ではない。
struct ToFHealth {
    bool     altitude_reliable;  // the estimator adopted kTofReacquireSamples samples in a row with a
                                 // small innovation and the ToF has been alive for kTofAliveMinUs
                                 // 推定器が小さなイノベーションでサンプルを連続採用し、ToF が生存している
    bool     invalid_stuck;      // flying, only invalid samples for kTofInvalidPersistUs
                                 // 飛行中に無効サンプルだけが続いている
    bool     floor_stays;        // TAKEOFF: the healthy ToF has read a valid height at or below kTakeoffGroundBandM that has not risen by more than
                                 // kAutoTakeoffFloorRiseM for kAutoTakeoffFloorHoldUs (TakeoffFloorWatch, takeoff_policy.hpp): the POSITIVE evidence that
                                 // the craft is still on the floor. False otherwise, in particular when the ToF is silent or reads invalid.
                                 // TAKEOFF 中: 健全な ToF が kTakeoffGroundBandM 以下の有効な高さを読み、その読みが kAutoTakeoffFloorHoldUs の間 kAutoTakeoffFloorRiseM を
                                 // 超えて増えていない（TakeoffFloorWatch、takeoff_policy.hpp）: 機体がまだ床の上にいるという「積極的な」証拠。それ以外は false（特に ToF が出力停止・無効のとき）
                                 // The value has no age of its own: it is recomputed with every ToF sample (about 30 Hz, publishToFHealth before the snapshot), and the reader (StateTask) counts it only while Failsafe's
                                 // silence judgement (R16, SilenceWatch on the sample stamps and on the status itself) says the ToF is healthy, so a stale true cannot outlive the samples that made it.
                                 // この値自身は経過を持たない: ToF サンプルごと（約 30 Hz、スナップショットの前に publishToFHealth）に計算し直す。読む側（StateTask）は、Failsafe の
                                 // 出力停止の判定（R16。サンプルの時刻印と status 自体への SilenceWatch）が ToF を健全とする間だけ数えるので、古い true が、それを作ったサンプルより長く残らない。
    bool     floor_seen;         // TAKEOFF: the LATCH of floor_stays: the evidence has held in this TAKEOFF and the craft has not been shown to leave the floor since (TakeoffFloorWatch::seen(): released by valid readings above kTakeoffGroundBandM for kAutoTakeoffFloorHoldUs, or one above kTakeoffAirborneBandM).
                                 // It blocks the completion of the auto-takeoff (one stray reading outside the band must not let it complete on the floor); it is not gated by the silence judgement
                                 // (a silent ToF proves neither the floor nor the lift-off; the ToF rules end such a takeoff). TAKEOFF 中: floor_stays のラッチ: 証拠がこの TAKEOFF で一度立ち、以後
                                 // 機体が床を離れた証拠が来ていない（kTakeoffGroundBandM を超える有効な読みが kAutoTakeoffFloorHoldUs 続く、または kTakeoffAirborneBandM を超える有効な読みが 1 つで解ける）。自動離陸の完了を止める（帯の外へ外れた 1 つの読みで、床の上で完了してはならない）。出力停止の判定の条件にはしない（出力停止の ToF は床も離陸も証明しない。その離陸は ToF の規則が終わらせる）。
    bool     floor_leaving;      // TAKEOFF: the healthy ToF reads valid heights above kTakeoffGroundBandM NOW and that run continues (TakeoffFloorWatch::leaving()): the craft is lifting off the floor, and the latch (floor_seen) will be released after
                                 // kAutoTakeoffFloorHoldUs of it. While it is true a latched TAKEOFF is not ended by a LANDING (a slow lift must not be landed in the middle of leaving). False when the ToF is silent or the reading is back in the band.
                                 // TAKEOFF 中: 健全な ToF が kTakeoffGroundBandM を超える有効な高さを「今」読み、その区間が続いている（TakeoffFloorWatch::leaving()）: 機体は床を離れつつあり、ラッチ（floor_seen）は
                                 // その状態が kAutoTakeoffFloorHoldUs 続くと解ける。真の間は、ラッチ中の TAKEOFF を LANDING で終わらせない（ゆっくり浮く機体を、離れつつある途中で着陸させない）。ToF が出力停止、または読みが帯の中へ戻ったら偽。
    bool     lifted_off;         // ARMED_GROUND: the healthy ToF has read valid heights above kTakeoffGroundBandM for kAutoTakeoffFloorHoldUs without a break (LiftoffWatch::lifted(), takeoff_policy.hpp): the POSITIVE
                                 // evidence that the craft is off the floor. A latch (cleared when the state is not ARMED_GROUND). False when the ToF is silent, reads invalid or reads in the band.
                                 // ARMED_GROUND 中: 健全な ToF が kTakeoffGroundBandM を超える有効な高さを、途切れずに kAutoTakeoffFloorHoldUs 読んだ（LiftoffWatch::lifted()、takeoff_policy.hpp）: 機体が床を離れたという
                                 // 「積極的な」証拠。ラッチ（状態が ARMED_GROUND でないと消える）。ToF が出力停止・無効・帯の中の読みのときは偽。
    uint32_t timestamp;          // [us]
};

/// Boot/system readiness status — published by ImuTask, read by the pre-arm checks
/// in StateManager::requestArm(). Lets the transition authority gate ARM on readiness
/// without reaching into a task-local object across tasks (R16-style: status via topic).
/// 起動/システム準備状態 — ImuTask が発行し、StateManager::requestArm() の ARM 前チェックが
/// 読む。遷移実行者がタスクをまたいで task-local オブジェクトに触れずに ARM を準備状態で
/// 判定できるようにする（R16 流: 状態はトピック経由）。
struct SystemStatus {
    bool calibrated;      // boot gyro/accel bias calibration is no longer pending
                          // 起動バイアス校正が保留中でない（完了/スキップ/無効/中止）
    bool airborne;        // ToF-based airborne detection (TakeoffLandingMgr): off the
                          // ground. Drives TAKEOFF → FLYING for the MANUAL takeoff
                          // (ACRO/STABILIZE) only; ALT/POS auto-takeoff completes on the
                          // controller reaching its target altitude (ControllerStatus
                          // .takeoff_reached). / ToF 離陸検出: 空中。手動離陸(ACRO/STABILIZE)
                          // の TAKEOFF→FLYING を駆動。ALT/POS 自動離陸は制御器の目標高度到達で完了。
    bool held;            // ToF-based held-in-hand detection (disarmed + ToF valid above
                          // the airborne threshold). Drives IDLE_GROUND ↔ IDLE_HELD.
                          // ToF 手持ち検出（disarmed＋ToF有効＋空中閾値超）。IDLE地上↔手持ち。
    bool landing;         // landing-complete detection (low altitude + low vertical
                          // velocity sustained). Drives LANDING → IDLE_GROUND.
                          // 着陸完了検出（低高度＋低鉛直速度の持続）。LANDING→IDLE地上。
    bool attitude_mismatch;  // On the ground, the estimated attitude disagrees with the
                          // gravity direction measured by the accel (sustained). Detected
                          // by TiltConsistencyMonitor (ImuTask); StateManager rejects ARM
                          // and StateTask disarms / re-levels (detailed_design §3 注10).
                          // 地上で、推定姿勢が加速度計の測る重力方向と不一致（持続）。
                          // TiltConsistencyMonitor（ImuTask）が検出し、StateManager が ARM を
                          // 拒否、StateTask が DISARM / 再水平化する（detailed_design §3 注10）。
    bool attitude_verified;  // POSITIVE verdict: on the ground, the monitor has judged and the
                          // estimate agrees with gravity. False while unjudged (after boot /
                          // an estimator reset, ~lpf_s) or while disagreeing. ARM requires it.
                          // 肯定の判定: 地上で、モニタが判定済みかつ推定が重力と一致。未判定
                          // （起動/推定器リセット後の約 lpf_s）や不一致の間は false。ARM に必須。
    uint32_t timestamp;   // [us]
    uint32_t verdict_state_since_us;  // [us] SystemMode.state_since_us of the state that ImuTask had read when it judged `landing` (the state the verdict belongs to).
                          // StateTask counts `landing` only when this equals the CURRENT SystemMode.state_since_us: a verdict that was made while the previous state was still
                          // in force (a flag left over from before the LANDING began) never matches, whatever the order of the timestamps. Compare for equality, not for "newer".
                          // ImuTask が `landing` を判定したときに読んでいた状態の SystemMode.state_since_us（判定が属する状態）。StateTask は、これが「現在の」
                          // SystemMode.state_since_us と等しいときだけ `landing` を数える: 前の状態が有効だった間に出た判定（LANDING が始まる前から残ったフラグ）は、
                          // 時刻印の大小に関わらず一致しない。「新しいか」でなく、等しいかで比べる。
};

/// How well one 400 Hz task keeps its period — published by ImuTask (imu_loop_timing) and by ControlTask
/// (control_loop_timing) once a second, read by the CLI `status`. A fact about the task, not a decision.
/// The "armed_" members count only the cycles that begin while the craft is armed (ARM, flight, DISARM),
/// so the ground idle before the flight does not dilute them. The sums are since boot.
/// 400 Hz タスク 1 本が周期をどれだけ守れているか — ImuTask（imu_loop_timing）と ControlTask
/// （control_loop_timing）が毎秒発行し、CLI の `status` が読む。タスクについての事実であって判断ではない。
/// 「armed_」の項目は ARM 中（ARM・飛行・DISARM）に始まった周期だけを数えるので、飛行前の地上待機で薄まらない。
/// 数え方は起動以降の累計。
struct LoopTiming {
    uint32_t timestamp;                 // [us] when published / 発行時刻
    uint32_t cycles;                    // wakes counted / 数えた周期の実行開始の回数
    uint32_t period_max_us;             // [us] longest interval between two wakes / 連続する 2 回の周期の実行開始の間隔の最大
    uint32_t late_count;                // intervals longer than 1.5 periods (at least one 400 Hz tick was missed) / 間隔が 1.5 周期を超えた回数（400 Hz のティックを 1 つ以上取りこぼした）
    uint32_t busy_max_us;               // [us] longest time from a wake to the next wait (preemption by higher-priority tasks included) / 実行開始から次の待ちまでの最大（上位タスクに割り込まれた時間を含む）
    uint32_t over_budget_count;         // cycles whose busy time exceeded one period / 処理が 1 周期を超えた周期の数
    uint32_t last_late_us;              // [us] esp_timer time of the latest late wake (0 = none yet) / 最後に実行開始が遅れた周期の esp_timer 時刻（0 = まだ無い）
    uint32_t armed_cycles;              // the same measures, armed cycles only / 同じ測り方で、ARM 中の周期だけ
    uint32_t armed_period_max_us;       // [us]
    uint32_t armed_late_count;
    uint32_t armed_busy_max_us;         // [us]
    uint32_t armed_over_budget_count;
};

/// The boundaries of the control path at which ControlTask checks that numbers are finite, from the input
/// to the motor. The values are the indices of NonFiniteStatus::stage_count.
/// 制御経路のうち、ControlTask が数の有限性を検査する境界（入力からモータの順）。値は
/// NonFiniteStatus::stage_count の添字。
enum class NonFiniteStage : uint8_t {
    EstimateInput    = 0,   // estimate_state: attitude, position, velocity, angular rate (13 values) / 推定値の入力（姿勢・位置・速度・角速度の 13 個）
    SetpointInput    = 1,   // command_setpoint (throttle, throttle axis, roll, pitch, yaw = 5 values) and command_target (guidance: position 3, yaw, speed, velocity 3, yaw rate, trajectory velocity 3 and acceleration 3 = 15 values) / 目標値の入力（command_setpoint のスロットル・スロットル軸・ロール・ピッチ・ヨーの 5 個と、command_target の誘導目標: 位置 3・ヨー・速度・速度指令 3・ヨーレート・軌道の速度 3 と加速度 3 の 15 個）
    ControlReference = 2,   // controller outer-loop output: rate_ref[3], angle_ref[2] (5 values) / 制御器の外側ループの出力（rate_ref・angle_ref の 5 個）
    ControlOutput    = 3,   // controller output (the rate PID output): thrust and torque[3] (4 values) / 制御器の出力（レート PID の出力）: 推力とトルク 3 軸の 4 個
    MixerOutput      = 4,   // mixer output before the limits: 4 motor duties / 上下限の前のミキサの出力: 4 モータの duty
    MotorCommand     = 5,   // the duties about to go to the motors; a motor found non-finite here gets 0 / モータへ渡す直前の duty。ここで有限でないと分かったモータは 0 にする
};

/// Number of NonFiniteStage values. / NonFiniteStage の個数。
static constexpr size_t kNonFiniteStageCount = 6;

/// NonFiniteStatus::first_stage while nothing has been detected. / 何も検出していない間の NonFiniteStatus::first_stage。
static constexpr uint8_t kNonFiniteNoStage = 0xFF;

/// Non-finite numbers (NaN, +/-infinity) seen on the control path — published by ControlTask
/// (nonfinite_status) once a second and at every cycle that detects one, read by the CLI `status`. A
/// fact, not a decision: detection never stops the flight. Only ARMED control cycles are checked, and the
/// counts are since boot. stage_count[stage] is the number of cycles in which that boundary held a value
/// that was not finite (indexed by NonFiniteStage), so a NaN that travels down the path shows up in every
/// boundary after the first one.
/// 制御経路で見つかった有限でない数（NaN・±無限大）— ControlTask が毎秒と、検出した周期ごとに発行
/// （nonfinite_status）し、CLI の `status` が読む。事実であって判断ではない: 検出は飛行を止めない。検査するのは
/// ARM 中の制御周期だけで、数え方は起動以降の累計。stage_count[境界] はその境界に有限でない値があった周期の数
/// （NonFiniteStage で引く）なので、経路を流れ下る NaN は最初の境界より下流のすべての境界に現れる。
struct NonFiniteStatus {
    uint32_t timestamp;                         // [us] when published / 発行時刻
    uint32_t checked_cycles;                    // ARMED control cycles checked / 検査した ARM 中の制御周期の数
    uint32_t detected_cycles;                   // cycles in which any boundary held a non-finite value / どれかの境界に有限でない値があった周期の数
    uint32_t stage_count[kNonFiniteStageCount]; // per boundary, see above / 境界ごとの周期数（上記）
    uint32_t first_us;                          // [us] esp_timer time of the first detection / 最初の検出の esp_timer 時刻
    uint8_t  first_stage;                       // NonFiniteStage of the first detection (the most upstream boundary of that cycle), kNonFiniteNoStage = none yet / 最初の検出の境界（その周期で最も上流）。kNonFiniteNoStage = まだ無い
};

// =============================================================================
// Thrust excitation (vertical identification, a diagnostic overlay) — command and status types
// 推力励振（鉛直の同定。診断オーバーレイ）— 命令と状態の型
//
// A small signal is added to the total thrust while the altitude loop stays closed. The judgement and the
// waveform live in thrust_excitation.hpp (a pure header); these are the values that cross the task layer.
// 高さのループを閉じたまま総推力へ小さな信号を足す。判断と波形は thrust_excitation.hpp（純粋なヘッダ）が持ち、
// ここはタスク層を渡る値。
//
// @design detailed_design.md §3 — thrust excitation (normative cells) [OK]
// @design architecture.md §4 — diagnostic overlay shown by controller_status [OK]
// =============================================================================

/// What a ThrustExcitationCommand asks for. / ThrustExcitationCommand の要求。
enum class ThrustExcitationKind : uint8_t {
    Cancel    = 0,   // stop a running or waiting excitation / 実行中・待機中の励振を止める
    Multisine = 1,   // 8-tone multisine (amplitude, length) / 8 本の多重正弦波（振幅・長さ）
    Steps     = 2,   // positive/negative steps (amplitude, half period, count) / 正負の段（振幅・半周期・回数）
};

/// State of the excitation, shown in controller_status and (low 3 bits) in the 50 Hz ctrl_ref record.
/// 励振の状態。controller_status と、50 Hz の ctrl_ref の記録（下位 3 ビット）に出す。
enum class ThrustExcitationState : uint8_t {
    None     = 0,   // no excitation / 励振なし
    Standby  = 1,   // accepted, waiting for the craft to be still / 受理済み。機体が静止するのを待つ
    RampUp   = 2,   // the signal is rising / 信号の立ち上げ中
    Running  = 3,   // full signal / 信号が全振幅
    RampDown = 4,   // the signal is falling (end of the length or an abort) / 信号の立ち下げ中（終わり、または打ち切り）
};

/// Result of the last request. / 直近の要求の結果。
enum class ThrustExcitationResult : uint8_t {
    None      = 0,   // no request yet / 要求なし
    Running   = 1,   // accepted, not finished / 受理済みで未了
    Completed = 2,   // ran to the end of its length / 公称の長さを最後まで実行
    Rejected  = 3,   // refused at the start (reason says why) / 開始で拒否（理由は reason）
    Aborted   = 4,   // stopped while waiting or running (reason says why) / 待機中・実行中に打ち切り（理由は reason）
};

/// Why a request was rejected or a run was aborted (one code, one line in the log and in the API reply).
/// 要求が拒否された、または実行が打ち切られた理由（符号 1 つ。ログ 1 行と API の応答に出す）。
enum class ThrustExcitationReason : uint8_t {
    None           = 0,
    NotAirborne    = 1,    // vertical phase is not Airborne / 鉛直フェーズが Airborne でない
    ModeNotAllowed = 2,    // not ALT_HOLD / POS_HOLD / ALT_HOLD・POS_HOLD でない
    Busy           = 3,    // another excitation or a flip is active / ほかの励振かフリップが動いている
    AmplitudeLimit = 4,    // amplitude outside (0, 10 %] / 振幅が (0, 10 %] の外
    DurationLimit  = 5,    // length outside [2 s, 30 s] / 長さが [2 s, 30 s] の外
    StepLimit      = 6,    // amplitude x half period too large, or half period too short / 振幅×半周期が大きすぎる、または半周期が短すぎる
    BatteryLow     = 7,    // battery voltage low / 電池の電圧が低い
    HeightOutOfRange = 8,  // height outside the start window / 高さが開始の窓の外
    ToFInvalid     = 9,    // ToF not valid (start) or invalid / silent for 0.1 s (run) / ToF が無効（開始）、または 0.1 s 無効・出力停止（実行中）
    TiltTooLarge   = 10,   // tilt too large / 傾きが大きい
    NotSettled     = 11,   // the craft did not settle within the wait / 待機の間に機体が静止しなかった
    HeightWindow   = 12,   // height left the run window / 高さが実行中の窓を出た
    HeightError    = 13,   // height too far from its target / 高さが目標から遠い
    StickMoved     = 14,   // the pilot moved a stick / 操縦者がスティックを動かした
    Cancelled      = 15,   // cancel command / 取り消しの命令
    FlightEnded    = 16,   // the vertical phase left Airborne / 鉛直フェーズが Airborne でなくなった
    Preempted      = 17,   // a flip started / フリップが始まった
};

/// Thrust excitation request (API `sysid thrust ...` → controller). The amplitude is a percentage of the hover thrust.
/// 推力励振の要求（API `sysid thrust ...` → 制御器）。振幅はホバー推力に対する割合 [%]。
struct ThrustExcitationCommand {
    uint8_t  kind;              // ThrustExcitationKind / 種類
    float    amplitude_percent; // [%] of the hover thrust / ホバー推力に対する割合
    float    duration_s;        // [s] nominal length (Multisine) / 公称の長さ（多重正弦波）
    float    half_period_s;     // [s] length of one step (Steps) / 1 段の長さ（階段）
    uint16_t count;             // number of positive+negative pairs (Steps) / 正負の対の数（階段）
    uint32_t sequence;          // echoed in ControllerStatus::thrust_excitation_ack / ControllerStatus::thrust_excitation_ack に返す通し番号
    uint32_t timestamp;         // [us]
};

/// Controller state fact for the API/guidance source (ControlTask → ApiTask).
/// guidance_active is whether an API/Navigator position+yaw target is engaged in
/// the controller. It goes false when the controller self-cancels guidance (pilot
/// stick movement or a mode change), so the API releases its target on the falling
/// edge — "the pilot always wins" stays observable to the API source (M-3).
/// 制御器状態の事実を API/誘導ソースへ（ControlTask → ApiTask）。guidance_active は
/// API/Navigator の位置+yaw 目標が制御器で係合中か。制御器がスティック動作やモード変更で
/// 誘導を自発解除すると false になり、API は立下りで自分自身の目標を解放する —「パイロット
/// 優先」が API ソースから観測可能になる (M-3)。
struct ControllerStatus {
    bool     guidance_active;  // an API/Navigator guidance target is engaged / 誘導目標係合中
    bool     takeoff_reached;  // auto-takeoff (ALT/POS) has captured its target altitude —
                               // the controller-driven TAKEOFF → FLYING trigger (decoupled
                               // from the ToF 0.15m airborne edge of the ground flag; the ESKF handoff has its own lower height).
                               // 自動離陸(ALT/POS)が目標高度を捕捉した — 制御器駆動の
                               // TAKEOFF→FLYING トリガ（接地フラグの ToF 0.15m 空中エッジとは分離。ESKF ハンドオフは専用のより低い高さ）。
    uint32_t timestamp;        // [us]
    // Blind descent facts (ToF silent), carried by the task layer for the touchdown detector in ImuTask
    // (blind_touchdown.hpp): the accelerometer-based vertical velocity estimate and the commanded thrust
    // relative to the thrust that held the craft. Both are 0 when no blind descent runs.
    // ToF なしの降下の事実（ToF 出力停止中）。ImuTask の接地検出器（blind_touchdown.hpp）のためにタスク層が
    // 運ぶ: 加速度計に基づく鉛直速度の推定と、機体を支えていた推力に対する指令推力の比。ToF なし降下が
    // 無いときはどちらも 0。
    float    vertical_velocity_up;  // [m/s] vertical velocity estimate, up positive / 鉛直速度の推定（上が正）
    float    blind_thrust_ratio;    // [-] commanded / support thrust (0 = no blind descent) / 指令÷支持推力（0=ToF なし降下なし）
    float    vertical_rise_m;       // [m] estimated rise since the craft last rested on the ground (0 at rest; an accelerometer integral: it may drift on the floor, so it is used only where an error is harmless) / 地上で最後に静止してからの上昇量の推定（静止中は 0。加速度の積分なので床の上でもずれうる: 誤っても害の無い使い方だけをする）
    // Horizontal hold target of the position cascade (NED north, east [m]) and whether it is valid: the point
    // the controller holds in POS_HOLD (captured at the takeoff, moved by a stick reposition or a guidance
    // target). ApiTask reads it at the end of an API takeoff so that the guidance target it seeds keeps this
    // point instead of the estimate of that moment. Valid only when the controller holds a captured target.
    // 位置カスケードの水平の保持目標（NED の北・東 [m]）と、その有効の印: 制御器が POS_HOLD で保持している点
    // （離陸のときに取り込み、スティックの再配置や誘導目標で動く）。API の離陸の終わりに ApiTask が読み、
    // 初期化する誘導目標がその時点の推定の位置でなくこの点を保つようにする。制御器が取り込み済みの目標を
    // 持つときだけ有効。
    bool     position_hold_valid;
    float    position_hold_ned[2];
    // Flip maneuver status (flip-maneuver-plan.md §4.1/§4.3). Detection layer
    // facts published by the flip sequencer (sf_controller_pid, a later task);
    // StateManager/state_task read them to judge/execute the FLYING<->FLIP
    // transition (INV-3: detection vs. judgment). Default-false/None here
    // (this task adds the fields; the sequencer that fills them is separate).
    // 宙返りマニューバ状態（plan §4.1/§4.3）。列生成器（sf_controller_pid、後続
    // タスク）が発行する検出層の事実。StateManager/state_task がこれを読んで
    // FLYING<->FLIP 遷移を判断・実行する（INV-3: 検出と判断の分離）。既定は
    // false/None（本タスクはフィールドの追加のみ、埋めるのは後続タスク）。
    bool     flip_ready;        // execution conditions C2-C8 hold, re-evaluated every
                                // cycle while FLYING / 実行条件 C2-C8 成立（FLYING中毎周期評価）
    uint8_t  flip_block_reason; // FlipBlockReason — meaningful only when !flip_ready
                                // FlipBlockReason — flip_ready が false の時のみ意味を持つ
    bool     flip_active;       // the sequencer is running (state FLIP) / 列生成器が進行中
    bool     flip_done;         // completed OR aborted-then-recovered (state FLIP only)
                                // 完了 or 打ち切り後回復完了（state FLIP の間のみ意味）
    uint8_t  flip_result;       // FlipResult / FlipResult の値
    uint8_t  flip_phase;        // FlipPhase — sequencer phase (Idle when not engaged), for the
                                // flight log / シーケンサのフェーズ（未係合は Idle）。フライトログ用
    float    flip_phi_rad;      // [rad] rotation accumulated since the flip started (0 when
                                // Idle) / フリップ開始からの積算回転角（Idle では 0）
    // Thrust excitation status (detailed_design.md §3, "thrust excitation"): carried by the task layer from the controller,
    // read by ApiTask to answer the command and by TelemetryTask for the 50 Hz ctrl_ref record. State, result and reason are
    // ThrustExcitationState / ThrustExcitationResult / ThrustExcitationReason values.
    // 推力励振の状態（detailed_design.md §3「推力励振」）: タスク層が制御器から運ぶ。ApiTask が命令への応答に、TelemetryTask が
    // 50 Hz の ctrl_ref の記録に読む。state・result・reason は ThrustExcitationState / Result / Reason の値。
    uint8_t  thrust_excitation_state;              // ThrustExcitationState; the waveform kind is in bits 3..4 of the logged byte / 状態
    uint8_t  thrust_excitation_result;             // ThrustExcitationResult / 直近の要求の結果
    uint8_t  thrust_excitation_reason;             // ThrustExcitationReason (valid for Rejected / Aborted) / 理由（拒否・打ち切りのとき有効）
    uint8_t  thrust_excitation_waveform;           // ThrustExcitationKind of the accepted request (0 = none) / 受理した要求の種類（0 = なし）
    uint16_t thrust_excitation_amplitude_permille; // [1/1000 of the hover thrust] of the accepted request / 受理した要求の振幅（ホバー推力の千分率）
    uint32_t thrust_excitation_elapsed_ms;         // [ms] since the request was accepted (frozen after the end) / 受理からの経過（終了後は止まる）
    uint32_t thrust_excitation_ack;                // sequence of the last command the controller has seen / 制御器が最後に見た命令の通し番号
    // Control references for the 50 Hz ctrl_ref record (altitude and horizontal targets; all 0 outside the altitude modes).
    // 50 Hz の ctrl_ref の記録用の制御目標（高さと水平の目標。高度モード以外では全て 0）。
    float    reference_altitude_m;                 // [m] altitude target / 高さの目標
    float    reference_climb_velocity_mps;         // [m/s] vertical-velocity command (output of the position loop, or the stick climb rate) / 鉛直速度の指令（位置ループの出力、またはスティックの上昇率）
    float    reference_climb_rate_command_mps;     // [m/s] stick / rc climb-rate command (0 = hold) / スティック・rc の上昇率の指令（0 = 保持）
    float    reference_position_ned[2];            // [m] horizontal hold target north, east (POS_HOLD) / 水平の保持目標 北・東（POS_HOLD）
    uint32_t trajectory_session;                   // GuidanceTarget::session being followed (0 = none) / 追っている軌道の番号（0 = なし）
};

// =============================================================================
// Pairing — transmitter↔vehicle binding (crosstalk prevention)
// ペアリング — 送信機↔機体のバインド（混信対策）
//
// PairingState is a SEPARATE state machine, parallel to FlightState, single-owned
// by the StateManager (architecture.md §4). Two topics carry the split of duties:
//   - pairing_state    (StateManager → comm/notify): the decided PairingState.
//   - pairing_complete (comm → StateManager): comm's current bind status fact.
// The handshake: the vehicle broadcasts a PairingPacket
// advertising its own MAC; the controller learns it and unicasts ControlPackets to
// that MAC; the vehicle fixes the received src MAC as its peer (mutual MAC learning).
//
// PairingState は FlightState と並行する別の状態機械で、StateManager が単一所有する
// （architecture.md §4）。責務分担を2トピックで運ぶ:
//   - pairing_state    (StateManager → comm/notify): 決定された PairingState。
//   - pairing_complete (comm → StateManager): comm の現在のバインド状態という事実。
// ハンドシェイク: 機体が自 MAC を広告する PairingPacket を broadcast し、
// コントローラがそれを学習して機体 MAC へ ControlPacket をユニキャスト送信、機体は受信した
// src MAC を相手局として確定する（相互 MAC 学習）。
//
// @design requirements.md §2 — PairingState                            [OK]
// @design architecture.md §4 — Pairing positioning (parallel to FSM)   [OK]
// @design detailed_design.md §3 — Pairing state transitions            [OK]
// =============================================================================

/// Pairing state — parallel to FlightState, owned by StateManager
/// ペアリング状態 — FlightState と並行、StateManager が所有
enum class PairingState : uint8_t {
    NotPaired = 0,   // no bound controller (nothing in NVS)  / 未ペア（NVS保存なし）
    Pairing   = 1,   // searching; broadcasting PairingPacket / 探索中（PairingPacket送出）
    Paired    = 2,   // peer MAC fixed (saved in NVS)         / ペア確定（NVS保存済）
};

/// Pairing status — StateManager publishes the decided PairingState; comm reads it
/// to gate PairingPacket broadcast, notify reads it to drive the pairing LED/buzzer.
/// ペアリング状態 — StateManager が決定した PairingState を発行。comm は PairingPacket 送出の
/// 判定に、notify は LED/ブザー駆動に読む。
struct PairingStatus {
    uint8_t  state;       // PairingState value            / PairingState の値
    uint32_t timestamp;   // [us]; 0 = never published     / 0=未発行
};

/// Pairing bind status — comm's fact about whether it is bound to a controller and
/// to which MAC. Published at boot (NVS restore: restored=true) and on live pairing
/// completion (restored=false), and again with bound=false when the bind is cleared
/// (re-pair). StateManager reads it to decide Paired vs (Pairing/NotPaired).
/// ペアリングのバインド状態 — comm が「相手局にバインド済みか・どの MAC か」を報告する事実。
/// 起動時（NVS 復元: restored=true）と Pairing 成立時（restored=false）に発行し、バインド解除
/// （再ペア）時は bound=false で再発行する。StateManager は Paired か（Pairing/NotPaired）かの
/// 判断に読む。
struct PairingComplete {
    uint8_t  controller_mac[6];  // learned/restored transmitter MAC / 学習・復元した送信機MAC
    bool     bound;              // true: bound to a controller       / 相手局にバインド済み
    bool     restored;           // true: restored from NVS at boot   / 起動時のNVS復元
    uint32_t timestamp;          // [us]; 0 = never published         / 0=未発行
};

/// Pairing diagnostics — comm's own MAC (the exact value the own-address
/// acceptance filter compares against, pairing-methods-plan.md §4.1) and a
/// running count of ControlPackets rejected during Pairing because their
/// drone_mac did not address this vehicle (a neighbour's controller aimed at a
/// DIFFERENT vehicle). comm is the sole writer (internal pairing-logic state,
/// so it must reach the CLI over Pub-Sub rather than a cross-component getter,
/// R5); it republishes every update() cycle (50Hz) so the counter stays live
/// while Pairing is in progress. Read by the CLI (`mac`, `pair status`).
/// ペアリング診断 — comm の自 MAC（自局宛受理フィルタが照合する値そのもの、
/// pairing-methods-plan.md §4.1）と、Pairing 中に drone_mac が自局宛でなく棄却
/// した件数（隣のコントローラが別の機体を狙った混信）の累計。comm が唯一の書き手
/// （comm 内部のペアリング状態ゆえ、直接呼び出しでなく Pub-Sub 経由で CLI に届ける
/// — R5）。update() 毎（50Hz）に再発行し、Pairing 進行中もカウンタが生きた値になる。
/// CLI（`mac`、`pair status`）が読む。
struct PairingDiag {
    uint8_t  own_mac[6];       // this vehicle's own MAC (accept-filter value) / 自機 MAC（受理フィルタの値）
    uint32_t rejected_count;   // ControlPackets rejected for wrong drone_mac  / drone_mac不一致で棄却した件数
    uint32_t timestamp;        // [us]; 0 = never published                   / 0=未発行
};

// =============================================================================
// Transition Command Topics — reset commands issued by StateManager callbacks
// 遷移コマンドトピック — StateManager コールバックが発行するリセット指令
//
// architecture.md §4 mandates that reset processing be consolidated in the
// state-machine onExit/onEnter callbacks, and R5 mandates that cross-component
// communication go through Pub-Sub topics only. So a transition callback does
// not reach into the estimator/controller directly; it publishes a command and
// the owning task (ImuTask owns the estimator, ControlTask owns the controller)
// consumes it (the tasks do no edge detection of their own).
//
// architecture.md §4 は「リセット処理を状態機械の onExit/onEnter コールバックに集約」、
// R5 は「コンポーネント間通信は Pub-Sub トピックのみ」を要求する。よって遷移コールバックは
// 推定器/制御器を直接操作せず、コマンドを publish し、所有タスク（ImuTask=推定器、
// ControlTask=制御器）が消費して実行する（タスクが自前でエッジ検出をすることはない）。
// =============================================================================

/// Estimator command verbs — issued by StateManager transition callbacks
/// 推定器コマンドの種別 — StateManager の遷移コールバックが発行
enum class EstimatorCmd : uint8_t {
    None         = 0,   // no-op (default-constructed)        / 無操作
    Reset        = 1,   // full state reset (ARM, re-fly)     / 全状態リセット
    ResetPosVel  = 2,   // position/velocity reset (takeoff)  / 位置・速度のみリセット
    FreezeBias   = 3,   // freeze bias estimation (on ground) / バイアス推定を凍結
    UnfreezeBias = 4,   // unfreeze bias estimation (takeoff) / バイアス凍結を解除
    Recalibrate  = 5,   // restart boot bias calibration      / 起動バイアス校正を再実行
    InflateCov   = 6,   // inflate covariance, keep state x   / 共分散だけ膨張（推定値は保持）
    ReloadParams = 7,   // re-read eskf.* params, keep x and P / eskf.* を読み直す（x・P は保持）
                        // (live tuning via the param-set callback)
                        // （param set コールバック経由のライブチューニング）
    // Flip maneuver window (flip-maneuver-plan.md §3.6/§7): the accel-attitude
    // correction is stopped for the duration of the maneuver (gyro integration
    // alone is accurate enough over <0.6s, plan §3.6) and resumed — with a ToF
    // re-seed — once the controller returns to FLYING. The estimator-side
    // implementation (actually stopping/resuming the correction) is a later
    // task; only the verbs are defined here.
    // 宙返りマニューバ窓（plan §3.6/§7）: マニューバの間だけ加速度観測による姿勢補正を
    // 止める（0.6s未満ならジャイロ積分だけで十分な精度、plan §3.6）。制御器が FLYING に
    // 戻ったら ToF 再取り込みとともに再開する。推定器側の実装（実際の停止/再開）は
    // 後続タスク — ここでは verb のみを定義する。
    HoldAttitudeCorrection   = 8,   // flip entry: stop accel-attitude correction
                                    // 宙返り突入: 加速度姿勢補正を停止
    ResumeAttitudeCorrection = 9,   // FLYING return: resume correction + re-seed ToF
                                    // FLYING 復帰: 補正再開＋ToF 再取り込み
};

/// Covariance-inflation scope for EstimatorCmd::InflateCov. "Inflate" means re-set the
/// selected states' covariance diagonal to its initial (uncertain) value and zero their
/// cross-covariance, WITHOUT changing the state estimate x — i.e. "I no longer trust how
/// confident I am about these states, but my best guess stands." Used by the ground→flight
/// reset-timing sweep to declare that the on-ground convergence is not flight-representative
/// without the destabilizing full-reset of the state.
/// EstimatorCmd::InflateCov の膨張対象。"膨張"=選んだ状態の共分散対角を初期(不確か)値に
/// 戻しクロス共分散をゼロ化するが、状態推定値 x は変えない=「これらの状態の自信は捨てるが
/// 最良推定は据え置く」。地上→飛行のリセットタイミングsweepで、地上収束が飛行を代表しない
/// ことを、状態の全リセット(不安定化)なしに宣言するために使う。
enum class CovScope : uint16_t {
    All        = 0,   // all 15 states                         / 全15状態
    PosVel     = 1,   // position + velocity                   / 位置+速度
    PosVelBias = 2,   // position + velocity + biases (keep att)/ 位置+速度+バイアス(姿勢据置)
    Attitude   = 3,   // attitude only (culprit isolation)     / 姿勢のみ(原因切り分け)
};

/// Estimator command — ImuTask consumes and applies to the active IEstimator.
/// `arg` carries a CovScope for InflateCov; unused (0) for the other verbs.
/// 推定器コマンド — ImuTask が消費しアクティブな IEstimator に適用。`arg` は InflateCov の
/// CovScope を運ぶ。他の verb では未使用(0)。
struct EstimatorCommand {
    uint8_t  command;     // EstimatorCmd value / EstimatorCmd の値
    uint32_t timestamp;   // [us]
    uint16_t arg;         // CovScope for InflateCov (else 0) / InflateCov の CovScope
};

// =============================================================================
// Flip Maneuver Types — Tello-compatible `flip l/r/f/b`
// 宙返りマニューバ型 — Tello 互換 `flip l/r/f/b`
//
// FlightState::FLIP (sf_state/flight_state.hpp) is a dedicated sequence state,
// entered from FLYING only (like TAKEOFF/LANDING). The direction is carried by
// ApiCommand.arg / ControllerCommand.arg (both uint8_t) rather than a dedicated
// field on every verb — the same convention as EstimatorCommand.arg's CovScope.
// FlightState::FLIP（sf_state/flight_state.hpp）は FLYING からのみ突入する専用
// シーケンス状態（TAKEOFF/LANDING と同型）。方向は全 verb 個別のフィールドでなく
// ApiCommand.arg / ControllerCommand.arg（いずれも uint8_t）で運ぶ —
// EstimatorCommand.arg の CovScope と同じ流儀。
//
// @design docs/plans/flip-maneuver-plan.md §3.1 — C1-C8 execution conditions  [OK]
// @design docs/plans/flip-maneuver-plan.md §3.2 — phases / rotation axis      [OK]
// @design docs/plans/flip-maneuver-plan.md §4.1 — FlightState::FLIP placement [OK]
// =============================================================================

/// Flip direction — Tello SDK l/r/f/b. FRD body frame: Right = +p (roll rate),
/// Left = -p, Back = +q (pitch rate, nose-up start), Forward = -q
/// (flip-maneuver-plan.md §3.2 table).
/// 宙返り方向 — Tello SDK の l/r/f/b。FRD 機体座標: Right=+p（ロールレート）、
/// Left=-p、Back=+q（ピッチレート、機首上げから）、Forward=-q（plan §3.2 表）。
enum class FlipDirection : uint8_t {
    Left    = 0,
    Right   = 1,
    Forward = 2,
    Back    = 3,
};

/// Get human-readable flip-direction name
/// 宙返り方向の名前を取得する
inline const char* flipDirectionName(FlipDirection direction)
{
    switch (direction) {
        case FlipDirection::Left:    return "Left";
        case FlipDirection::Right:   return "Right";
        case FlipDirection::Forward: return "Forward";
        case FlipDirection::Back:    return "Back";
        default:                     return "UNKNOWN";
    }
}

/// Reason execution conditions C1-C8 (flip-maneuver-plan.md §3.1) are not met —
/// the controller evaluates C2-C8 every cycle while FLYING and publishes this in
/// ControllerStatus.flip_block_reason (meaningful only when flip_ready is false).
/// C1 (FlightState::FLYING) is judged by StateManager itself, not the controller,
/// so it never surfaces as a block reason here.
/// 実行条件 C1-C8（plan §3.1）の不成立理由 — 制御器が FLYING 中に毎周期 C2-C8 を評価し
/// ControllerStatus.flip_block_reason で発行する（flip_ready が false のときのみ意味を
/// 持つ）。C1（FlightState::FLYING）は制御器でなく StateManager 自身が判定するため、
/// ここには現れない。
enum class FlipBlockReason : uint8_t {
    None               = 0,   // no block — flip_ready may be true      / 不成立なし
    NotFlying          = 1,   // C1: not FLYING (TAKEOFF/LANDING/etc.)  / FLYING でない
    TooLow             = 2,   // C2: altitude < h_min                   / 高度不足
    NotSteady          = 3,   // C3/C4: attitude/rate/velocity out of bounds / 姿勢・速度不安定
    BatteryLow         = 4,   // C5: battery voltage < V_min under load / 電池電圧不足
    EstimatorUnhealthy = 5,   // C6: estimator unhealthy / ToF invalid  / 推定器不健全
    Cooldown           = 6,   // C7: less than t_gap since previous flip/ 前回からの間隔不足
    Busy               = 7,   // already FLIP / previous flip unsettled / 実行中
    SourceConflict     = 8,   // C8: sysid/autotune/guidance move active/ 他の励振・誘導と競合
    Disabled           = 9,   // param flip.enable == 0 (default; the first hardware flip attempt failed) / flip.enable が 0（既定。実機での最初の宙返りが失敗）
};

/// Get human-readable flip-block-reason name
/// フリップ不成立理由の名前を取得する
inline const char* flipBlockReasonName(FlipBlockReason reason)
{
    switch (reason) {
        case FlipBlockReason::None:               return "None";
        case FlipBlockReason::NotFlying:          return "NotFlying";
        case FlipBlockReason::TooLow:             return "TooLow";
        case FlipBlockReason::NotSteady:          return "NotSteady";
        case FlipBlockReason::BatteryLow:         return "BatteryLow";
        case FlipBlockReason::EstimatorUnhealthy: return "EstimatorUnhealthy";
        case FlipBlockReason::Cooldown:           return "Cooldown";
        case FlipBlockReason::Busy:                return "Busy";
        case FlipBlockReason::SourceConflict:      return "SourceConflict";
        case FlipBlockReason::Disabled:            return "Disabled";
        default:                                    return "UNKNOWN";
    }
}

/// Phase of the flip state machine (flip-maneuver-plan.md §3.2/§7) — published in
/// ControllerStatus.flip_phase and recorded by the Data Stream (flight_phase stream).
/// The numeric values are part of the log format (protocol/spec/flight_log.yaml).
/// フリップ状態機械のフェーズ（plan §3.2/§7）— ControllerStatus.flip_phase で発行し、
/// Data Stream（flight_phase ストリーム）が記録する。数値はログ形式の一部
/// （protocol/spec/flight_log.yaml）。
enum class FlipPhase : uint8_t {
    Idle    = 0,   // not engaged / 未係合
    Boost   = 1,   // pre-spin climb, level attitude / 反転前の上昇、水平姿勢
    Spin    = 2,   // rate-loop-only spin-up + inverted coast / レートループのみで加速+反転惰性
    Brake   = 3,   // rate-loop-only deceleration / レートループのみで減速
    Recover = 4,   // attitude-loop level hold + climb / 姿勢ループで水平保持+上昇
    Done    = 5,   // terminal — next flip needs reset() / 終端 — 次のフリップは reset() で再係合
};

/// Get human-readable flip-phase name
/// 宙返りフェーズの名前を取得する
inline const char* flipPhaseName(FlipPhase phase)
{
    switch (phase) {
        case FlipPhase::Idle:    return "Idle";
        case FlipPhase::Boost:   return "Boost";
        case FlipPhase::Spin:    return "Spin";
        case FlipPhase::Brake:   return "Brake";
        case FlipPhase::Recover: return "Recover";
        case FlipPhase::Done:    return "Done";
        default:                 return "UNKNOWN";
    }
}

/// Flip outcome — published in ControllerStatus.flip_result alongside flip_done.
/// 宙返り結果 — ControllerStatus.flip_result で flip_done と共に発行。
enum class FlipResult : uint8_t {
    None                  = 0,   // not engaged                          / 非係合
    Ok                    = 1,   // completed normally                   / 正常完了
    AbortedSpinTimeout    = 2,   // P2 spin_timeout_ms elapsed            / 回転進まず打ち切り
    AbortedGyroLimit      = 3,   // |omega| > gyro_abort_dps (IMU saturation) / ジャイロ飽和で打ち切り
    AbortedRecoverTimeout = 4,   // P4 recover_timeout_ms elapsed         / 回復整定タイムアウト
    AbortedBrakeTimeout   = 5,   // P3 brake_timeout_ms elapsed           / 減速が収束せずタイムアウト
};

/// Get human-readable flip-result name
/// 宙返り結果の名前を取得する
inline const char* flipResultName(FlipResult result)
{
    switch (result) {
        case FlipResult::None:                  return "None";
        case FlipResult::Ok:                    return "Ok";
        case FlipResult::AbortedSpinTimeout:    return "AbortedSpinTimeout";
        case FlipResult::AbortedGyroLimit:      return "AbortedGyroLimit";
        case FlipResult::AbortedRecoverTimeout: return "AbortedRecoverTimeout";
        case FlipResult::AbortedBrakeTimeout:   return "AbortedBrakeTimeout";
        default:                                return "UNKNOWN";
    }
}

/// Controller command verbs — issued by StateManager transition callbacks
/// 制御器コマンドの種別 — StateManager の遷移コールバックが発行
enum class ControllerCmd : uint8_t {
    None        = 0,   // no-op                                        / 無操作
    Reset       = 1,   // reset all integrators/filters (ARM)          / 全積分器・フィルタリセット
    ResetAltPos = 2,   // reset altitude/position loops (mode exit)    / 高度・位置ループのみリセット
    ModeChange  = 3,   // flight-mode switch: reconfigure + reset loops / モード切替: 再構成+ループreset
    Landing     = 4,   // autonomous landing: level attitude + fixed descent,
                       // sticks ignored (comm loss / battery emergency);
                       // cleared by the next Reset (ARM)
                       // 自動着陸: 水平姿勢+固定降下率でスティック無視
                       // （通信断/電池緊急）。次の Reset（ARM）で解除
    ReloadParams = 5,  // re-read gains/limits from params, keep integrators
                       // (live tuning via the param-set callback)
                       // ゲイン/リミットを params から読み直す。積分器は維持
                       // （param set コールバック経由のライブチューニング）
    Takeoff      = 6,  // auto-takeoff start (TAKEOFF entry in ALT/POS mode):
                       // level attitude + fixed climb rate until airborne
                       // 自動離陸開始（ALT/POS モードの TAKEOFF 突入）:
                       // 水平姿勢＋固定上昇率で空中検知まで
    TakeoffComplete = 7, // takeoff finished (FLYING entry): engage the normal
                       // mode law (ALT_HOLD captures the current altitude)
                       // 離陸完了（FLYING 突入）: 通常のモード則を係合
                       // （ALT_HOLD は現在高度を捕捉）
    Flip         = 8,  // FLIP entry: run the angle-scheduled flip sequencer for
                       // ControllerCommand.arg (FlipDirection) — the rate PID is
                       // driven open-loop by the sequencer, attitude PID is bypassed
                       // during the spin (plan §3.2/§4.1)
                       // FLIP 突入: ControllerCommand.arg（FlipDirection）方向で角度
                       // スケジュール型の列生成器を実行。回転中はレート PID を列生成器が
                       // 直接駆動し姿勢 PID は経由しない（plan §3.2/§4.1）
    FlipComplete = 9,  // FLIP → FLYING: re-capture position/altitude targets and
                       // reset the altitude/position integrators (plan §4.1 onExit)
                       // FLIP→FLYING: 位置/高度目標を取り直し、高度・位置積分器を
                       // リセット（plan §4.1 onExit）
};

/// Controller command — ControlTask consumes and applies to the active IController
/// 制御器コマンド — ControlTask が消費しアクティブな IController に適用
struct ControllerCommand {
    uint8_t  command;     // ControllerCmd value                              / ControllerCmd の値
    uint8_t  mode;        // FlightMode value (valid when command==ModeChange) / モード値
    uint32_t timestamp;   // [us]
    uint8_t  arg;          // FlipDirection for command==Flip (else 0), same
                           // convention as EstimatorCommand.arg / command==Flip
                           // 時の FlipDirection（それ以外0）。EstimatorCommand.arg
                           // と同じ流儀
};

/// Notification events — issued by StateManager/Failsafe, consumed by NotifyTask
/// 通知イベント — StateManager/Failsafe が発行し NotifyTask が消費
enum class NotifyEvent : uint8_t {
    None        = 0,   // no-op                       / 無操作
    ArmTone     = 1,   // arm confirmation tone        / ARM 確認音
    DisarmTone  = 2,   // disarm tone                  / DISARM 音
    LowBattery  = 3,   // low-battery warning          / 低電圧警告
    Calibrating = 4,   // calibration in progress      / 校正中
    Ready       = 5,   // ready to arm                 / ARM 可能
    PairingMode = 6,   // pairing started (one-shot tone)/ ペアリング開始（単発音）
    AutotuneStart = 7, // autotune starting (hold steady)/ autotune 開始（定位置保持）
    AutotuneOk    = 8, // autotune succeeded             / autotune 成功
    AutotuneFail  = 9, // autotune failed (gains kept)   / autotune 失敗（ゲイン据え置き）
    ArmRejected   = 10, // ARM request refused by a pre-arm gate (error tone) / ARM 要求が事前判定で拒否（エラー音）
    FlipRejected  = 11, // FLIP button press refused / timed out (error tone) / FLIP ボタン押下が拒否・時間切れ（エラー音）
    TofSilentWarn = 12, // downward ToF silent in a manual flight (ACRO/STABILIZE): warning, no forced landing / 手動飛行中に下向き ToF が出力停止: 警告のみ（強制着陸しない）
};

/// Notify command — NotifyTask consumes and drives LED/buzzer (HAL direct)
/// 通知コマンド — NotifyTask が消費し LED/ブザーを駆動（HAL 直接）
struct NotifyCommand {
    uint8_t  event;       // NotifyEvent value / NotifyEvent の値
    uint32_t timestamp;   // [us]
};

// =============================================================================
// Bench / UI commands — CLI → owning task (topic-based, so a future WiFi/UDP path
// can inject the same commands). 将来 WiFi/UDP からも同じコマンドを注入できるよう
// トピック経由にする（CLI が直接 HAL/状態に触れない）。
// =============================================================================

/// UI command verbs — CLI → NotifyTask (applies to the buzzer/LED HAL, with NVS save).
/// UI コマンドの種別 — CLI → NotifyTask（buzzer/LED HAL に適用、NVS 保存）。
enum class UiCmd : uint8_t {
    None            = 0,
    SoundMute       = 1,   // value: 1 = mute, 0 = unmute   / 1=ミュート, 0=解除
    LedBrightness   = 2,   // value: 0..255 brightness       / LED 輝度
    LedUserOverride = 3,   // value: 1 = user override on, 0 = off / ユーザー LED 制御 on/off
    LedUserColor    = 4,   // r,g,b: user color (implies override on) / ユーザー色（override も on になる）
    BootMelody      = 5,   // value: 0 = standard (C5-E5-G5), 1 = school chime / 起動音選択: 0=標準, 1=授業チャイム
};

/// UI command — NotifyTask consumes and applies to the buzzer/LED HAL (+ NVS).
/// UI コマンド — NotifyTask が消費し buzzer/LED HAL に適用（+ NVS）。
struct UiCommand {
    uint8_t  command;     // UiCmd value                   / UiCmd の値
    uint8_t  value;       // argument (mute flag / brightness) / 引数
    uint8_t  r, g, b;     // LedUserColor argument          / LedUserColor 用
    uint32_t timestamp;   // [us]
};

/// Motor test command — CLI → ControlTask. Spins one/all motors at a fixed duty WHILE
/// DISARMED ONLY (bench wiring/direction check). Auto-expires at expiry_us; default
/// inactive. ControlTask ignores it entirely when the vehicle is armed (safety).
/// モータテストコマンド — CLI → ControlTask。**disarmed のときのみ**1/全モータを固定 duty で
/// 回す（配線/回転方向確認）。expiry_us で自動失効、既定 inactive。armed 時は ControlTask が
/// 完全に無視する（安全）。
/// Magnetometer-calibration verb (CLI `magcal` → MagTask, the calibrator owner).
/// Same WHEN/HOW split as the controller verbs: the CLI decides WHEN, MagTask
/// (which owns the BMM150 and the sample stream) executes HOW.
/// 地磁気校正 verb（CLI `magcal` → 校正器を所有する MagTask）。コントローラ verb と
/// 同じ「いつ/どう」分担: CLI が「いつ」を決め、BMM150 とサンプル列を所有する
/// MagTask が「どう」を実行する。
enum class MagCalCmd : uint8_t {
    None  = 0,
    Start = 1,   // begin sample collection (rotate the craft) / 収集開始（機体を回す）
    Stop  = 2,   // stop collection and COMPUTE the fit         / 収集終了し計算
    Save  = 3,   // persist to NVS (disarmed only)              / NVS 保存（disarmed のみ）
    Clear = 4,   // clear NVS + revert to uncalibrated          / NVS 消去・未校正へ
};

/// CLI → MagTask command / CLI → MagTask コマンド
struct MagCalCommand {
    uint8_t  command;     // MagCalCmd value / MagCalCmd の値
    uint32_t timestamp;   // [us]
};

/// MagTask → CLI calibration status (Latest; CLI polls while the user rotates
/// the craft). Mirrors MagCalibrator state + result so the CLI never touches
/// the calibrator object across tasks (R5).
/// MagTask → CLI 校正状態（Latest。ユーザーが機体を回す間 CLI がポーリング）。
/// MagCalibrator の状態と結果を写し、CLI がタスク跨ぎで校正器オブジェクトに
/// 触れないようにする（R5）。
struct MagCalStatus {
    uint8_t  state;          // MagCalibrator::State value / 校正器状態
    uint16_t sample_count;   // collected samples           / 収集サンプル数
    bool     valid;          // current calibration valid   / 現校正の有効性
    float    offset[3];      // hard-iron offset [uT]       / ハードアイアン
    float    scale[3];       // soft-iron scale             / ソフトアイアン
    float    fitness;        // sphere-fit quality 0-1      / 球面フィット品質
    uint32_t timestamp;      // [us]
};

struct MotorTest {
    bool     active;      // test running                  / テスト実行中
    uint8_t  motor_id;    // 0..3 = one motor, 0xFF = all  / 0..3=単体, 0xFF=全部
    float    duty;        // [0,1] PWM duty                / PWM duty
    uint32_t expiry_us;   // auto-stop time [us]; ignored after / 自動停止時刻
    uint32_t timestamp;   // [us]
};

// =============================================================================
// Sensor Health (R15) — published ~1Hz by sf_board
// センサ健全性（R15）— sf_board が約1Hz発行
// =============================================================================

/// Sensor identity index for SensorHealth bitmasks / SensorHealth ビットマスク用の識別
enum class SensorId : uint8_t {
    // Bit numbers 0-5 are fixed (existing logs); TofFront = bit 6 is optional
    // (present only when the forward ToF is detected).
    // ビット番号 0〜5 は固定（既存ログ互換）。TofFront = bit6 は任意センサ
    // （前方 ToF を検出したときのみ present）。
    Imu = 0, Mag = 1, Baro = 2, Tof = 3, Flow = 4, Power = 5, TofFront = 6, Count = 7,
};

/// Sensor health — presence + freshness per sensor for failsafe/telemetry monitoring
/// センサ健全性 — フェイルセーフ/テレメトリ監視用のセンサ毎 presence と鮮度
struct SensorHealth {
    uint8_t  present_mask;   // bit per SensorId: hardware present     / センサ存在
    uint8_t  healthy_mask;   // bit per SensorId: producing fresh data / 鮮度OK
    uint32_t last_update_us[static_cast<int>(SensorId::Count)];  // last sample time / 最終更新
    uint32_t timestamp;      // [us]
};

// =============================================================================
// Reserved Topics — Guidance / Navigation (R11, detailed_design §9)
// 予約トピック — ガイダンス/ナビゲーション（R11、実装は将来）
//
// Placeholders so the topic location and I/O contract are fixed now (R11).
// 置き場所と入出力契約を今のうちに確定するためのプレースホルダ（R11）。
// =============================================================================

/// Discrete flight verbs from the network API (ApiTask → StateTask). The API
/// publishes FACTS ("the user asked to take off"); the StateManager — the sole
/// transition authority — validates and executes, exactly like pilot/button
/// input (architecture §2: detection reports, state management decides).
/// ネットワーク API の離散飛行 verb（ApiTask → StateTask）。API は「事実」を発行
/// （「離陸が要求された」）し、唯一の遷移権限である StateManager が検証・実行する。
/// パイロット/ボタン入力と同一の構図（architecture §2）。
enum class ApiCmd : uint8_t {
    None      = 0,
    Arm       = 1,   // arm motors (pre-arm gates still apply) / ARM（事前判定は有効）
    Disarm    = 2,   // disarm, any armed state (explicit request, accepted from every source; ALT/POS in flight lands first)
                     // DISARM（armed のどの状態でも。明示の要求はどの入力源からでも受理。飛行中の ALT/POS は先に着陸）
    Takeoff   = 3,   // mode→POS_HOLD + arm + auto-takeoff      / モード設定+ARM+自動離陸
    Land      = 4,   // autonomous landing                      / 自動着陸
    Emergency = 5,   // immediate motor cut (any state)         / 即時モータ停止
    // NOTE: flip-maneuver-plan.md §4.4 assigns "ApiCmd::Flip = 5", but Emergency
    // already occupies 5 in this codebase. 6 is used instead of duplicating an
    // enumerator value — flagged here per coding_and_education.md's "report design
    // contradictions" rule rather than silently reusing 5.
    // 注: plan §4.4 は「ApiCmd::Flip = 5」とするが、5 は既に Emergency が使用中。
    // 値の重複を避けるため 6 を採用 — coding_and_education.md の「設計矛盾は報告する」
    // 規則に従いここに明記する。
    Flip      = 6,   // Tello-compatible flip l/r/f/b (flip-maneuver-plan.md §4.4)
                     // Tello 互換 flip l/r/f/b（plan §4.4）
    ArmManual = 7,   // arm only while the mode is STABILIZE / ACRO (CLI `arm`: an ALT_HOLD / POS_HOLD ARM would start an auto-takeoff)
                     // STABILIZE / ACRO のときだけ ARM（CLI の `arm`: ALT_HOLD / POS_HOLD の ARM は自動離陸を始めてしまう）
    SetManualMode = 8,   // set the flight mode in `mode` (STABILIZE / ACRO only; CLI `mode`)
                         // `mode` の飛行モードを設定（STABILIZE / ACRO のみ。CLI の `mode`）
};

/// ApiTask → StateTask command / ApiTask → StateTask コマンド
struct ApiCommand {
    uint8_t  command;     // ApiCmd value / ApiCmd の値
    uint8_t  mode;        // FlightMode for Takeoff and SetManualMode / Takeoff と SetManualMode 用 FlightMode
    uint32_t timestamp;   // [us]
    uint8_t  arg;          // FlipDirection for command==Flip (else 0), same
                           // convention as EstimatorCommand.arg / command==Flip
                           // 時の FlipDirection（それ以外0）。EstimatorCommand.arg
                           // と同じ流儀
};

/// Rate-loop system-identification excitation (API `sysid` → controller). The
/// signal is ADDED to one axis' rate setpoint while the hover loops keep
/// flying (PX4-autotune style): the chirp/doublet band sits above the outer
/// loops' bandwidth, so the rate loop sees broadband excitation and the craft
/// stays in place. Logged in the Data Stream as rate_ref (post-injection) +
/// gyro at 400 Hz — exactly the u/y pair `sf sysid rate-fit` needs.
/// レートループのシステム同定励振（API `sysid` → 制御器）。ホバーループが飛行を
/// 維持したまま、1軸のレート目標に信号を「加算」する（PX4 autotune 流）: チャープ/
/// ダブレットの帯域は外側ループ帯域より上にあり、レートループだけが広帯域励振を
/// 受けて機体はその場に留まる。Data Stream に rate_ref（注入後）＋ジャイロが 400Hz
/// で記録される — `sf sysid rate-fit` が必要とする u/y 対そのもの。
struct SysidCommand {
    uint8_t  axis;        // 0=roll, 1=pitch, 2=yaw
    uint8_t  waveform;    // 0=doublet, 1=log chirp, 2=stepped sine (autotune)
                          // 0=ダブレット, 1=対数チャープ, 2=ステップドサイン（自動チューン）
    float    amplitude;   // [rad/s] (clamped by the controller) / 振幅（制御器でクランプ）
    float    duration;    // [s]
    float    frequency;   // [Hz] for waveform=2 / waveform=2 用周波数
    uint32_t timestamp;   // [us]
};

/// One stepped-sine measurement result (controller → autotune orchestrator).
/// I/Q correlation sums of the ACTUAL rate-loop output torque u and the gyro y
/// against the excitation phase: G(jω) = (yr+j·yi)/(ur+j·ui). The settle
/// transient is excluded by the controller before accumulation starts.
/// ステップドサイン測定結果1点（制御器 → 自動チューン編成側）。励振位相に対する
/// 「実際の」レートループ出力トルク u とジャイロ y の I/Q 相関和。整定過渡は
/// 制御器が蓄積開始前に除外する。
struct SysidFreqResult {
    float    w;           // [rad/s]
    float    ur, ui;      // U(jw) I/Q sums / U の I/Q 和
    float    yr, yi;      // Y(jw) I/Q sums / Y の I/Q 和
    float    off_power;   // off-tone gyro power (disturbance/noise floor) / オフ周波数点雑音床
    uint32_t samples;     // accumulated samples / 蓄積サンプル数
    uint32_t seq;         // increments per completed point / 完了毎に増加
    uint32_t timestamp;   // [us]
};

/// command_target — Guidance/API → Controller position+yaw target (R11 contract).
/// The controller SEEKS the position at `speed` (the setpoint walks toward the
/// target, the POS_HOLD cascade tracks the walking setpoint) and turns to `yaw`
/// with a rate-limited P loop. Published by the Tello-style API (ApiTask) and,
/// in the future, the Navigator.
/// command_target — Guidance/API → 制御器への位置+yaw目標（R11 契約）。制御器は
/// `speed` で位置目標へシーク（設定点が目標へ歩き、POS_HOLD カスケードが歩く設定点を
/// 追従）し、yaw はレート制限付き P ループで向く。Tello 風 API（ApiTask）と将来の
/// Navigator が発行する。
/// Mode 3 (trajectory, ShowTask): position + velocity + acceleration of a moving target, sampled at 50 Hz. The controller
/// follows it with feedforward instead of walking toward it; see trajectory_guidance.hpp.
/// mode 3（軌道、ShowTask）: 動く目標の位置・速度・加速度を 50 Hz で標本化したもの。制御器は歩いて向かうのでなく、
/// フィードフォワードを使って追う。trajectory_guidance.hpp 参照。
struct GuidanceTarget {
    float    position[3];   // target position [m] NED (mode 1, 3) / 目標位置
    float    yaw;           // target yaw [rad]        (mode 1, 3)  / 目標ヨー
    float    speed;         // approach speed [m/s]    (mode 1)  / 接近速度
    uint8_t  mode;          // 0=none, 1=position+yaw, 2=velocity(rc), 3=trajectory / 0=なし,1=位置+yaw,2=速度(rc),3=軌道
    // Velocity command (mode 2 — the Tello `rc a b c d` continuous control). The
    // controller reuses POS_HOLD's stick-velocity reposition path with these instead
    // of the pilot sticks; pilot stick movement still cancels guidance instantly
    // (INV-2). Body frame: x forward, y right, z up; yaw cw+.
    // 速度指令（mode 2 — Tello `rc a b c d` 連続操作）。制御器は POS_HOLD のスティック速度
    // 再配置経路を、パイロットスティックの代わりにこれで駆動する。パイロットのスティック動作で
    // 誘導は即解除（INV-2）。機体系: x前/y右/z上、yaw は cw+。
    float    vx;            // body forward velocity [m/s] (mode 2) / 機体前後速度
    float    vy;            // body right velocity   [m/s] (mode 2) / 機体左右速度
    float    vz;            // climb rate, up+       [m/s] (mode 2) / 上昇率
    float    vyaw;          // yaw rate, cw+       [rad/s] (mode 2) / ヨーレート
    uint32_t timestamp;     // [us]
    // Trajectory (mode 3). `session` numbers one run of a trajectory (not 0): samples of a session that the controller
    // has ended are ignored. `timestamp` is the time the sample is for.
    // 軌道（mode 3）。`session` は軌道の 1 回の実行の番号（0 以外）: 制御器が終わらせたセッションの標本は無視される。
    // `timestamp` は標本が表す時刻。
    float    velocity_ned[3];       // target velocity [m/s] NED (mode 3) / 目標の速度
    float    acceleration_ned[3];   // target acceleration [m/s^2] NED (mode 3) / 目標の加速度
    uint32_t session;               // run number (mode 3) / 実行の番号
};

// =============================================================================
// Show flight (docs/show_flight.md)
// 演技の飛行（docs/show_flight.md）
// =============================================================================

/// ApiTask → ShowTask: fly the stored show file, or let go of the craft.
/// ApiTask → ShowTask: 保存した演技ファイルを飛ばす、または機体から手を離す。
struct ShowCommand {
    bool     start;       // true = start, false = stop publishing targets / true = 始める、false = 目標の発行をやめる
    uint32_t sequence;    // echoed in ShowStatus::sequence / ShowStatus::sequence に返す通し番号
    uint32_t timestamp;   // [us]
};

/// What ShowTask is doing. / ShowTask がしていること。
enum class ShowState : uint8_t {
    Idle       = 0,   // no show / 演技をしていない
    Takeoff    = 1,   // takeoff requested, not flying yet / 離陸を要求し、まだ飛行していない
    Performing = 2,   // waiting at keyframe 0 or following the track / 最初の点で待つか、軌道を追っている
};

/// How the last show ended. / 直前の演技の終わり方。
enum class ShowResult : uint8_t {
    None          = 0,   // not ended yet, or none since boot / まだ終わっていない、または起動後まだ無い
    Completed     = 1,   // the track was flown to its end / 軌道を最後まで飛んだ
    BadFile       = 2,   // the stored file cannot be flown / 保存したファイルを飛ばせない
    TakeoffFailed = 3,   // not flying when the track began / 軌道の開始までに飛行に入れなかった
    FlightEnded   = 4,   // landing, disarm or a failsafe ended the flight / 着陸・DISARM・フェイルセーフで飛行が終わった
    Interrupted   = 5,   // the pilot's stick or `stop` took over / スティックか `stop` が引き取った
    NotFollowed   = 6,   // the controller did not take up the track / 制御器が軌道を受け取らなかった
};

inline const char* showStateText(ShowState state)
{
    switch (state) {
        case ShowState::Idle:       return "idle";
        case ShowState::Takeoff:    return "takeoff";
        case ShowState::Performing: return "performing";
    }
    return "unknown";
}

inline const char* showResultText(ShowResult result)
{
    switch (result) {
        case ShowResult::None:          return "none";
        case ShowResult::Completed:     return "completed";
        case ShowResult::BadFile:       return "bad file";
        case ShowResult::TakeoffFailed: return "takeoff failed";
        case ShowResult::FlightEnded:   return "flight ended";
        case ShowResult::Interrupted:   return "interrupted";
        case ShowResult::NotFollowed:   return "not followed";
    }
    return "unknown";
}

/// ShowTask → ApiTask, 50 Hz. The errors are horizontal distances between the estimated position and the track, from the
/// start of the track; they say nothing about an error of the estimate itself.
/// ShowTask → ApiTask、50 Hz。誤差は、軌道の開始からの、推定位置と軌道の水平の距離。推定そのものの誤差は含まない。
struct ShowStatus {
    uint8_t  state;          // ShowState
    uint8_t  result;         // ShowResult
    uint32_t sequence;       // of the last ShowCommand read (0 = none) / 最後に読んだ ShowCommand の番号（0 = なし）
    uint32_t show_time_ms;   // [ms] frozen at the end / 終了後は止まる
    float    error_m;        // [m] now / 現在
    float    error_rms_m;    // [m]
    float    error_max_m;    // [m]
    uint32_t timestamp;      // [us]
};

/// nav_path — RESERVED (Phase 6). Waypoint sequence from the Navigator.
/// 予約（Phase 6）。ナビゲータからの経路シーケンス。
struct NavigationPath {
    static constexpr int MAX_WAYPOINTS = 8;
    float    waypoints[MAX_WAYPOINTS][3];   // [m] NED / ウェイポイント
    uint8_t  count;                         // active waypoint count / 有効ウェイポイント数
    uint32_t timestamp;                     // [us]
};

}  // namespace sf
