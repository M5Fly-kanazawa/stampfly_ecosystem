/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file config.hpp
 * @brief Fixed parameters (compile-time constants)
 *        固定パラメータ（コンパイル時定数）
 *
 * This file contains hardware-specific constants that do not change
 * at runtime: GPIO assignments, task priorities, stack sizes, and
 * timing constants.
 *
 * 本ファイルには実行時に変更しないハードウェア固有の定数を集約する:
 * GPIOピン割当、タスク優先度、スタックサイズ、タイミング定数。
 *
 * For tunable parameters (PID gains, ESKF settings, etc.),
 * see the parameter system in sf_core/params.hpp.
 *
 * チューニング可能なパラメータ（PIDゲイン、ESKF設定等）は
 * sf_core/params.hpp のパラメータシステムを参照。
 *
 * @design requirements.md §3 — Fixed params as constexpr              [OK]
 * @design detailed_design.md §7 — config.hpp in main/                 [OK]
 */

#pragma once

#include "freertos/FreeRTOS.h"
#include "motor_hw.hpp"  // sf::hw motor PWM SSOT (aliased below; see Motor Configuration)

namespace config {

// =============================================================================
// GPIO Definitions
// GPIOピン定義
// =============================================================================

// SPI Bus (IMU, OptFlow)
// SPIバス（IMU、オプティカルフロー）
inline constexpr int GPIO_SPI_MOSI = 14;
inline constexpr int GPIO_SPI_MISO = 43;
inline constexpr int GPIO_SPI_SCK  = 44;
inline constexpr int GPIO_IMU_CS   = 46;
inline constexpr int GPIO_FLOW_CS  = 12;

// I2C Bus (ToF, Mag, Baro, Power)
// I2Cバス（ToF、地磁気、気圧、電源モニタ）
inline constexpr int GPIO_I2C_SDA = 3;
inline constexpr int GPIO_I2C_SCL = 4;

// ToF XSHUT pins
// ToF XSHUTピン
inline constexpr int GPIO_TOF_XSHUT_BOTTOM = 7;
inline constexpr int GPIO_TOF_XSHUT_FRONT  = 9;

// Motors (LEDC PWM) — X-quad layout
// モーター（LEDC PWM）— X-quad配置
inline constexpr int GPIO_MOTOR_M1 = 42;  // FR, CCW
inline constexpr int GPIO_MOTOR_M2 = 41;  // RR, CW
inline constexpr int GPIO_MOTOR_M3 = 10;  // RL, CCW
inline constexpr int GPIO_MOTOR_M4 = 5;   // FL, CW

// Peripherals
// 周辺機器
inline constexpr int GPIO_LED_MCU  = 21;  // M5Stamp S3 built-in LED
// Supply enable of the built-in LED on the StampS3A (high = on). The same supply (BL_3V3) also reaches the
// 12-pin FPC connector, so that contact carries 3.3 V while the LED is on. The UWB module does not use it: it
// is powered from VDD_3V3, and GPIO38 itself is not on the connector. On the StampS3 the LED is always powered.
// StampS3A の内蔵 LED の電源を入れるピン（High で入る）。同じ電源（BL_3V3）は 12 ピン FPC コネクタにも
// 出るので、LED の電源を入れている間、その端子は 3.3 V になる。UWB モジュールはこの端子を使わず
// VDD_3V3 から給電し、GPIO38 そのものはコネクタに出ていない。StampS3 では LED の電源は常に入っている。
inline constexpr int GPIO_LED_MCU_POWER = 38;
inline constexpr int GPIO_LED_BODY = 39;  // StampFly board LED (2x daisy-chain)
inline constexpr int GPIO_BUZZER   = 40;
inline constexpr int GPIO_BUTTON   = 0;

// UWB module on the 12-pin FPC connector at the back of the StampS3A (build option CONFIG_SF_ENABLE_UWB).
// The SPI bus pins belong to sf_board (board::uwb_spi).
// StampS3A の背面 12 ピン FPC コネクタにつなぐ UWB モジュール（ビルドの選択肢 CONFIG_SF_ENABLE_UWB）。
// SPI バスのピンは sf_board が持つ（board::uwb_spi）。
inline constexpr int GPIO_UWB_CS     = 37;
inline constexpr int GPIO_UWB_RESET  = 33;
inline constexpr int GPIO_UWB_IRQ    = 16;
inline constexpr int GPIO_UWB_WAKEUP = 17;
inline constexpr uint32_t UWB_SPI_SLOW_HZ = 2000000;    // until the radio clock runs (limit 7 MHz) / 無線のクロックが動くまで（上限 7 MHz）
inline constexpr uint32_t UWB_SPI_FAST_HZ = 16000000;   // while ranging / 測距中

// =============================================================================
// Task Priorities (higher number = higher priority)
// タスク優先度（大きいほど高優先度）
//
// @design detailed_design.md §8 — Task list                           [OK]
// @design architecture.md §6 — Task design                            [OK]
// =============================================================================

inline constexpr UBaseType_t PRIORITY_IMU       = 24;
inline constexpr UBaseType_t PRIORITY_CONTROL   = 23;
inline constexpr UBaseType_t PRIORITY_STATE     = 22;
inline constexpr UBaseType_t PRIORITY_OPTFLOW   = 20;
inline constexpr UBaseType_t PRIORITY_MAG       = 18;
inline constexpr UBaseType_t PRIORITY_BARO      = 16;
inline constexpr UBaseType_t PRIORITY_COMM      = 15;
inline constexpr UBaseType_t PRIORITY_TOF       = 14;
inline constexpr UBaseType_t PRIORITY_TELEMETRY = 13;
inline constexpr UBaseType_t PRIORITY_POWER     = 12;
inline constexpr UBaseType_t PRIORITY_UWB       = 11;  // optional, record only: below every flight task / 任意・記録専用: 飛行に関わる全タスクより下
inline constexpr UBaseType_t PRIORITY_BUTTON    = 10;
inline constexpr UBaseType_t PRIORITY_NOTIFY    = 8;
inline constexpr UBaseType_t PRIORITY_SHOW      = 7;   // above the API and the log: a late target is an error on the track / API とログより上: 目標の遅れは軌道のずれになる
inline constexpr UBaseType_t PRIORITY_CLI       = 5;
inline constexpr UBaseType_t PRIORITY_LOG       = 5;
inline constexpr UBaseType_t PRIORITY_API       = 6;   // Tello-style network API
inline constexpr UBaseType_t PRIORITY_TELLO_STATE = 6; // Tello UDP:8890 state stream

// =============================================================================
// Task Stack Sizes [bytes]
// タスクスタックサイズ [バイト]
//
// @design detailed_design.md §8 — RAM: 92KB total stacks              [OK]
// =============================================================================

inline constexpr uint32_t STACK_IMU       = 16384;
inline constexpr uint32_t STACK_CONTROL   = 8192;
inline constexpr uint32_t STACK_STATE     = 4096;
inline constexpr uint32_t STACK_OPTFLOW   = 8192;
inline constexpr uint32_t STACK_MAG       = 8192;
inline constexpr uint32_t STACK_BARO      = 8192;
inline constexpr uint32_t STACK_COMM      = 4096;
inline constexpr uint32_t STACK_TOF       = 8192;
inline constexpr uint32_t STACK_TELEMETRY = 4096;
inline constexpr uint32_t STACK_POWER     = 4096;
inline constexpr uint32_t STACK_BUTTON    = 4096;
inline constexpr uint32_t STACK_NOTIFY    = 4096;
inline constexpr uint32_t STACK_CLI       = 8192;
inline constexpr uint32_t STACK_LOG       = 6144;   // writes the log sink to the console (printf needs ~1.5 KB) / ログシンクをコンソールへ書く（printf は約 1.5 KB 要る）
inline constexpr uint32_t STACK_API       = 6144;   // Tello-style network API
inline constexpr uint32_t STACK_TELLO_STATE = 4096; // Tello UDP:8890 state stream
inline constexpr uint32_t STACK_SHOW      = 4096;   // flies the stored show file / 保存した演技ファイルを飛ばす
inline constexpr uint32_t STACK_UWB       = 8192;   // only with CONFIG_SF_ENABLE_UWB; the solver works in double / CONFIG_SF_ENABLE_UWB のときだけ。ソルバは double で計算する

// =============================================================================
// Timing Constants
// タイミング定数
//
// @design requirements.md §8 — Timing requirements                    [OK]
// =============================================================================

inline constexpr float IMU_DT     = 0.0025f;   // 400Hz
inline constexpr uint32_t IMU_PERIOD_US = 2500;  // 400Hz loop period [us] (= IMU_DT·1e6)

// Per-step time of the 400Hz ImuTask cycle (read, predict, each observation update, rest) and the
// observation mix of the over-budget cycles, logged every 60 s. Enabling it adds clock reads and
// bookkeeping to the 400Hz path; on the real craft the over-budget cycles became about 3 times as
// frequent. Leave it false for flight; set it true only to diagnose.
// 400Hz の ImuTask の 1 周期の工程別の所要時間（読み出し・予測・観測更新ごと・残り）と、周期超過（処理時間が 2500 µs を超えた周期）の
// 観測の組み合わせを、60 秒ごとにログへ出す。有効にすると 400Hz の経路に時計の読み出しと集計が加わり、
// 実機では周期超過が約 3 倍に増えた。飛行では false のままにし、診断のときだけ true にする。
inline constexpr bool IMU_STEP_TIMING_ENABLED = false;
inline constexpr float OPTFLOW_DT = 0.01f;     // 100Hz
inline constexpr float MAG_DT     = 0.04f;     // 25Hz
inline constexpr float BARO_DT    = 0.02f;     // 50Hz
inline constexpr float TOF_DT     = 0.033f;    // 30Hz

// ControlTask wake-up watchdog: ControlTask normally wakes on the ImuTask
// notification every IMU period (2.5 ms). If no notification arrives within
// this window (= 4 missed IMU cycles), the IMU pipeline is considered stalled
// and ControlTask forces the motors to zero. Without this, a dead IMU would
// leave the LEDC outputs frozen at the last written duty (flyaway).
// ControlTask 実行開始ウォッチドッグ: ControlTask は通常、IMU 周期（2.5ms）毎の ImuTask
// 通知で実行を再開する。この窓（= IMU 4 周期分）内に通知が来なければ IMU パイプライン停止と
// みなし、モータを強制的にゼロへ。これが無いと IMU 死亡時に LEDC 出力が最後の duty で
// 固着する（フライアウェイ）。
inline constexpr uint32_t CONTROL_NOTIFY_TIMEOUT_MS = 10;  // = 4 × IMU period

// =============================================================================
// Boot Calibration — 起動キャリブレーション
//
// @design detailed_design.md §3 — onEnter(IDLE): start calibration    [OK]
// =============================================================================

// Number of at-rest IMU samples averaged for the boot gyro/accel bias estimate.
// Collected one-per-400Hz-cycle in the loop (2.5 s), well inside the on-ground window
// before ARM. More samples → lower bias variance (σ/√N).
// 起動時のジャイロ/加速度バイアス推定で平均する静止サンプル数。ループ内で 400Hz の1周期に
// 1個収集（2.5秒）、ARM 前の地上時間に十分収まる。増やすとバイアス分散が下がる（σ/√N）。
inline constexpr uint32_t CALIB_GYRO_SAMPLES = 1000;

// Settle delay before collecting calibration samples [ms]. The craft must be at TRUE
// rest: at boot a freshly-placed (or, in SILS, ground-contact-settling) craft has a
// vertical transient that biases the accel average — averaging through it produces a
// spurious accel bias that degrades the estimator. Waiting lets the transient decay
// so the average reflects gravity + the true bias only.
// 校正サンプル収集前の整定待ち [ms]。機体は「真の静止」である必要がある: 起動直後は
// 置いた直後（SILS では接地接触の整定）の鉛直過渡があり加速度平均をバイアスする — 過渡を
// 含めて平均すると spurious な加速度バイアスを生み推定器を劣化させる。待つことで過渡が
// 減衰し、平均が重力＋真のバイアスのみを反映する。
inline constexpr uint32_t CALIB_SETTLE_MS = 1000;

// Stillness gate for calibration sample accumulation (sf_calibration
// StillnessConfig — see its header for the rationale). The boot/recalibration
// average is only valid at rest; motion (carrying the craft after battery
// plug-in, picking it up after a crash) discards the partial window and
// restarts it, so ARM stays blocked until a verified-still average exists.
// Thresholds follow the legacy vehicle/ StationaryDetector (proven in flight);
// the accel-norm window is widened for RAW (bias-uncorrected) boot readings.
// 校正サンプル蓄積の静止判定（sf_calibration StillnessConfig — 根拠はヘッダ参照）。
// 起動/再校正の平均は静止時のみ有効: 動き（電池接続後の運搬・墜落後の拾い上げ）は
// 部分蓄積を破棄してやり直すため、静止確認済みの平均ができるまで ARM は拒否され続ける。
// 閾値は旧 vehicle/ StationaryDetector（飛行実績あり）に従う。加速度ノルム窓は起動時の
// 生（バイアス未補正）読み向けに拡幅。
inline constexpr float CALIB_STILL_GYRO_MAX       = 0.05f;  // [rad/s] EMA RAW |gyro| max
                                                            // (raw-bias tolerant; see StillnessConfig)
inline constexpr float CALIB_STILL_GYRO_VAR_MAX   = 1.0e-3f;// [(rad/s)²] window variance max
                                                            // (bias-insensitive precise judge)
inline constexpr float CALIB_STILL_ACCEL_NORM_MIN = 9.3f;   // [m/s²] EMA |accel| min
inline constexpr float CALIB_STILL_ACCEL_NORM_MAX = 10.3f;  // [m/s²] EMA |accel| max
inline constexpr float CALIB_STILL_ACCEL_VAR_MAX  = 0.05f;  // [(m/s²)²] window variance max
inline constexpr float CALIB_STILL_EMA_ALPHA      = 0.05f;  // EMA factor (~3Hz @400Hz)

// Level check on the completed calibration window (@design detailed_design.md §3 note 10).
// Real craft sit at about 1-2 deg on a bench. The calibration removes gravity from body
// Z only, so a tilted craft (e.g. on its side after a crash) would seed a gravity
// component as accel bias. The tilt guard safety.tilt_check.max_deg is 10 deg, and a
// calibration at tilt θ later placed level leaves an attitude error of about θ, so this
// limit must stay well below 10 deg.
// 完了した校正窓の水平チェック（@design detailed_design.md §3 注10）。実機は机上で約 1〜2 度
// 傾く。校正は重力を機体 Z からのみ除去するので、傾いた機体（墜落後の横倒し等）では重力
// 成分が加速度バイアスとして種付けされる。傾き検査 safety.tilt_check.max_deg は 10 度で、
// 傾き θ で校正して後で水平に置くと姿勢誤差が約 θ 残るため、この上限は 10 度より十分
// 小さく保つこと。
inline constexpr float CALIB_LEVEL_MAX_DEG        = 5.0f;   // [deg] max tilt of mean accel from body -Z

// Bias deadband: if the measured boot bias is below these magnitudes it is treated as
// negligible and NOT seeded into the estimator — the calibration stays a true no-op
// instead of overwriting the filter's own (already ~zero) online bias estimate. This
// keeps a clean IMU byte-neutral (the SILS plant's only residual is the gravity-constant
// rounding ~0.002 m/s²), while a real MEMS offset (~0.1–0.4 m/s²) is well above and
// applied. Seeding a near-zero "calibration" mid-run otherwise discards the filter's
// converged estimate and perturbs the (marginal) POSITION_HOLD entry.
// バイアスのデッドバンド: 測定した起動バイアスがこの大きさ未満なら無視可能として推定器に
// 種付けしない — 校正をフィルタ自身の（既にほぼゼロの）オンライン推定の上書きでなく真の
// no-op に保つ。素性のよい IMU を byte 中立に保ち（SILS プラントの残差は重力定数の丸め
// ~0.002 m/s² のみ）、実機の MEMS オフセット（~0.1–0.4 m/s²）は十分上回り適用される。
// ほぼゼロの「校正」を実行中に種付けすると、フィルタの収束済み推定を捨て、（脆弱な）
// POSITION_HOLD 入口を撹乱してしまう。
inline constexpr float CALIB_GYRO_DEADBAND  = 0.002f;  // [rad/s]
inline constexpr float CALIB_ACCEL_DEADBAND = 0.010f;  // [m/s²]

// =============================================================================
// Motor Configuration
// モーター設定
// =============================================================================

// Catalogued here for readability, but the authoritative values live in
// sf_core/motor_hw.hpp (sf::hw) — the single source shared by sf_board and
// sf_actuator. Alias rather than redefine so this catalog cannot drift (M-5).
// 可読性のためここにも載せるが、正の値は sf_core/motor_hw.hpp (sf::hw) — sf_board
// と sf_actuator が共有する単一情報源 — にある。再定義でなく別名にして乖離を防ぐ (M-5)。
inline constexpr int MOTOR_PWM_FREQ_HZ        = sf::hw::kMotorPwmFreqHz;
inline constexpr int MOTOR_PWM_RESOLUTION_BIT = sf::hw::kMotorPwmResolutionBit;

// =============================================================================
// LED Configuration
// LED設定
// =============================================================================

inline constexpr int LED_NUM_MCU  = 1;   // M5Stamp S3 built-in
inline constexpr int LED_NUM_BODY = 2;   // StampFly board (top + bottom)

// =============================================================================
// Button Configuration
// ボタン設定
// =============================================================================

inline constexpr int BUTTON_DEBOUNCE_MS = 50;

// =============================================================================
// Buzzer Configuration
// ブザー設定
// =============================================================================

inline constexpr int BUZZER_LEDC_CHANNEL = 4;
inline constexpr int BUZZER_LEDC_TIMER   = 1;

// =============================================================================
// Flight State Transition Constants
// フライト状態遷移定数
//
// @design requirements.md §2 — ARMED_GROUND → TAKEOFF → FLYING        [OK]
// =============================================================================

// Manual-takeoff throttle threshold for ACRO/STABILIZE ONLY (mode < ALT_HOLD).
// Normalized throttle (0=stick centre/idle .. 1=full up) above which an
// ARMED_GROUND craft begins takeoff. Hover throttle is ≈0.54 (mg / max_thrust),
// so 0.5 means the pilot has advanced the stick toward/above hover — a deliberate
// intent to lift off. ALT_HOLD/POS_HOLD do NOT use this: there ARM itself triggers
// the auto-takeoff (see ARMED_GROUND_SPOOL_US below), so the pilot need not time
// the stick (Tello-like).
// 手動離陸スロットル閾値（ACRO/STABILIZE 専用, mode < ALT_HOLD）。正規化スロットル
// (0=中央/アイドル..1=全上げ)。ARMED_GROUND でこれを超えると離陸開始。ホバーは≈0.54
// ゆえ 0.5 は意図的な上げ＝離陸意思。ALT_HOLD/POS_HOLD はこれを使わない: そこでは ARM
// 自体が自動離陸をトリガする（下の ARMED_GROUND_SPOOL_US 参照）ため、パイロットは
// スティックのタイミングを計る必要がない（Tello 風）。
inline constexpr float TAKEOFF_THROTTLE_THRESH = 0.5f;

// Auto-takeoff spool/settle dwell for ALT_HOLD/POS_HOLD [us]. On ARM the craft
// enters ARMED_GROUND with the motors held at zero (the controller's Grounded
// phase) and the ESKF attitude covariance freshly inflated (onEnter(ARMED_GROUND)).
// We wait this long before issuing the auto-takeoff so (a) the attitude estimate
// re-converges from gravity on the ground (no climb on a momentarily-uncertain
// attitude) and (b) ARM cannot launch the craft instantaneously (anti-runaway
// pause). 0.3 s ≈ a deliberate beat; the motors do not spin until the climb begins.
// ALT_HOLD/POS_HOLD の自動離陸スプール/整定ドウェル [us]。ARM すると機体はモータ
// ゼロ（制御器の Grounded フェーズ）かつ ESKF 姿勢共分散が膨張直後（onEnter(ARMED_GROUND)）
// で ARMED_GROUND に入る。自動離陸を出す前にこの時間だけ待つことで、(a) 姿勢推定が地上で
// 重力から再収束し（瞬間的に不確かな姿勢のまま上昇しない）、(b) ARM が機体を即座に
// 打ち上げない（暴発防止の小休止）。0.3秒は意図的な一拍で、モータは上昇開始まで回らない。
inline constexpr uint32_t ARMED_GROUND_SPOOL_US = 300000;  // 0.3 s

// =============================================================================
// Sensor Health Monitoring (R15)
// センサ健全性監視（R15）
// =============================================================================

// A sensor counts as "healthy" only if its most recent topic sample is newer than
// this window. The slowest sensor is the power monitor at 10 Hz (100 ms period), so
// 500 ms tolerates several missed samples before flagging a sensor dead — it detects
// a stalled/absent sensor without false-tripping on transient single-sample drops.
// Published at 1 Hz by PowerTask (sensor_health topic).
// センサが「健全」とみなされるのは、直近のトピックサンプルがこの窓より新しい場合のみ。
// 最も遅いセンサは電源モニタの 10Hz（周期 100ms）ゆえ、500ms なら数サンプルの欠落を
// 許容してからセンサ故障と判定する — 単発の瞬間的欠落で誤って作動せず、停止/不在センサを
// 検出する。PowerTask が 1Hz で publish（sensor_health トピック）。
inline constexpr uint32_t SENSOR_HEALTH_STALE_US = 500000;  // 0.5 s

// =============================================================================
// Optional I2C sensor initialisation retry (BMM150 / BMP280 / INA3221)
// Optional な I2C センサの初期化再試行（BMM150 / BMP280 / INA3221）
// =============================================================================

// A transient I2C error at boot (the MCU restarted while the sensors stayed
// powered, and several tasks start talking on the shared bus at once) must not
// leave an Optional sensor disabled until the next boot. Each task therefore
// tries to initialise its sensor up to this many times (first try included),
// waiting the delay below between tries; only after all tries fail is the
// sensor treated as absent (hardware_init.md §5).
// 起動時の一時的な I2C エラー（マイコンだけが再起動してセンサが通電したまま、かつ
// 複数タスクが共有バスで同時に通信を始める）で、Optional なセンサが次の起動まで
// 無効のままになってはならない。各タスクはセンサの初期化を最大この回数（初回を含む）
// 試み、試行の間は下の時間だけ待つ。全回失敗して初めてセンサ不在として扱う
// （hardware_init.md §5）。
inline constexpr int      OPTIONAL_SENSOR_INIT_MAX_ATTEMPTS = 3;
inline constexpr uint32_t OPTIONAL_SENSOR_INIT_RETRY_DELAY_MS = 20;

// =============================================================================
// Power Monitor (INA3221) Wiring
// 電源モニタ（INA3221）配線
// =============================================================================

// The StampFly board wires the 1S LiPo to INA3221 channel index 1 (= chip
// channel 2). The driver default (index 0) is an UNCONNECTED rail and reads
// 0.00 V, which would disable the battery failsafe and the
// thrust→duty sag compensation. Value is the legacy vehicle/'s flight-proven
// POWER_BATTERY_CHANNEL.
// StampFly 基板は 1S LiPo を INA3221 のチャネル index 1（=チップのチャネル 2）に
// 配線している。ドライバ既定値（index 0）は未接続レールで 0.00 V を読み、
// 電池フェイルセーフと電圧低下の補償が無効になってしまう。値は旧 vehicle/ の
// 飛行実績 POWER_BATTERY_CHANNEL。
inline constexpr uint8_t POWER_BATTERY_CHANNEL = 1;

// Battery-path shunt resistor on INA3221 channel 2 (R12 in the StampFly v1.0
// schematic): 0.01 ohm. Current resolution is 40 uV / 0.01 ohm = 4 mA per count,
// full scale about +/-16.4 A. Assuming 0.1 ohm would report 1/10 of the true
// battery current.
// INA3221 チャネル 2 の電池経路シャント抵抗（StampFly v1.0 回路図の R12）:
// 0.01 Ω。電流分解能は 40 µV / 0.01 Ω = 1 カウントあたり 4 mA、フルスケールは
// 約 ±16.4 A。0.1 Ω と仮定すると、電池電流を真値の
// 1/10 で報告してしまう。
inline constexpr float POWER_BATTERY_SHUNT_OHM = 0.01f;

// =============================================================================
// Bench Motor Test (CLI `motor test|all|sweep|stop`)
// ベンチモータテスト（CLI `motor test|all|sweep|stop`）
// =============================================================================

// Auto-stop window for a single MotorTest FACT (control_task.cpp): the test
// duty is applied only while esp_timer_get_time() < expiry_us, so a CLI client
// that dies (USB unplugged, TCP drop) cannot leave a motor spinning forever.
// `motor sweep` republishes a fresh FACT before this window elapses (see
// MOTOR_SWEEP_KEEPALIVE_US) to hold a duty for longer than 2s.
// MotorTest FACT 1件の自動停止窓（control_task.cpp）: esp_timer_get_time() <
// expiry_us の間だけ duty が適用されるため、CLI クライアントが停止しても
// （USB切断・TCP切断）モータが回り続けない。`motor sweep` はこの窓が尽きる前に
// 新しい FACT を再発行し（MOTOR_SWEEP_KEEPALIVE_US 参照）2秒を超えて duty を保持する。
inline constexpr uint32_t MOTOR_TEST_DURATION_US = 2000000;  // 2 s

// Allowed range for the optional duration argument of `motor test`/`motor all`
// (`motor test 1 30 5` = 5 s). The upper bound keeps expiry_us - now far inside
// the int32 window ControlTask compares in, and bounds how long a forgotten
// bench test can run; MIN keeps a typo like "0" from being a silent no-op.
// `motor test`/`motor all` の任意の時間引数（`motor test 1 30 5` = 5秒）の許容範囲。
// 上限は ControlTask が比較する int32 窓に十分収め、忘れたベンチテストの継続時間を
// 抑える。下限は "0" 等の打ち間違いが無言の空振りになるのを防ぐ。
inline constexpr float MOTOR_TEST_MIN_SEC = 0.1f;
inline constexpr float MOTOR_TEST_MAX_SEC = 60.0f;

// Default duty/duration for `motor sweep` (no args): 40% is high enough for a
// CW/CCW current asymmetry to clear sensor/vibration noise while staying well
// under MOTOR_SWEEP_MAX_DUTY_PCT; 3 s/motor leaves >1s of settled samples
// after the transient-skip window (MOTOR_SWEEP_SETTLE_FRACTION).
// `motor sweep`（引数無し）の既定 duty・持続時間。40% は CW/CCW の電流非対称が
// センサ/振動ノイズを超えて現れるのに十分で、上限より十分低い。3秒/motor は
// 過渡除外窓（MOTOR_SWEEP_SETTLE_FRACTION）の後に1秒超の安定サンプル区間を残す。
inline constexpr int   MOTOR_SWEEP_DEFAULT_DUTY_PCT = 40;
inline constexpr float MOTOR_SWEEP_DEFAULT_SEC      = 3.0f;

// Duty range for `motor sweep`. Floor avoids a duty too low for some motors
// to spin at all (a stalled-rotor reading would look like a false CW/CCW
// asymmetry); ceiling keeps a safety margin under 100% with props mounted —
// this is a bench diagnostic duty, not a flight duty.
// `motor sweep` の duty 範囲。下限は一部モータが回転しない不動 duty を避ける
// （失速電流を偽の CW/CCW 非対称と誤判定するため）。上限はプロペラ装着時の
// 安全マージン — 飛行 duty ではなくベンチ診断用の duty。
inline constexpr int MOTOR_SWEEP_MIN_DUTY_PCT = 5;
inline constexpr int MOTOR_SWEEP_MAX_DUTY_PCT = 80;

// Per-motor spin duration range [s] for `motor sweep`. Floor leaves enough
// sampling time after the transient-skip half-window to average a handful of
// 10Hz power samples; ceiling bounds the CLI command's total blocking time.
// Worst case = MOTOR_SWEEP_BASELINE_US (1s) + 4 x (ceiling + MOTOR_SWEEP_REST_US
// (1s)) = 1 + 4 x (10 + 1) = 45 s. That worst case is abortable mid-run
// (see collectPower()/tcpAbortRequested() in cli_task.cpp — any input on the
// TCP session that issued the sweep stops it immediately), so this bound is a
// hard cap, not a wait every operator eats in full.
// `motor sweep` の1モータあたり回転時間の範囲[s]。下限は過渡除外の半窓の後、
// 10Hz 電源サンプルを数点平均するのに十分な時間を残す。上限は CLI コマンドの
// 合計ブロック時間を抑える。最悪ケース = MOTOR_SWEEP_BASELINE_US（1秒）+
// 4×（上限 + MOTOR_SWEEP_REST_US（1秒））= 1 + 4×(10+1) = 45秒。この最悪ケースは
// 実行中に中断可能（cli_task.cpp の collectPower()/tcpAbortRequested() 参照 —
// スイープを発行した TCP セッションへの入力で即座に停止）なので、この値は
// 上限であって操縦者が毎回丸ごと待つ時間ではない。
inline constexpr float MOTOR_SWEEP_MIN_SEC = 1.0f;
inline constexpr float MOTOR_SWEEP_MAX_SEC = 10.0f;

// All-off baseline sampling duration before the sweep starts, and the settle/
// rest gap held between motors. Both are long enough for the INA3221 at 10Hz
// (100ms period, see PowerTask) to yield several fresh samples, and for the
// previous motor's spin-down transient to clear before the next motor starts.
// スイープ開始前の全モータ停止時ベースライン取得時間、およびモータ間の休止時間。
// いずれも INA3221 の 10Hz（周期100ms, PowerTask 参照）で複数の新規サンプルを
// 得るのに十分な長さで、直前モータの回転停止過渡が収まってから次を開始する。
inline constexpr uint32_t MOTOR_SWEEP_BASELINE_US = 1000000;  // 1.0 s
inline constexpr uint32_t MOTOR_SWEEP_REST_US     = 1000000;  // 1.0 s

// Quiet time after a bench motor test ends before StateTask re-levels the
// estimator (full reset + re-calibration, state_task.cpp). Longer than
// MOTOR_SWEEP_REST_US so a `motor sweep` triggers it once, after its last motor,
// not in every rest gap between motors.
// ベンチ用モータテスト終了後、StateTask が推定器を再水平化（全リセット＋再キャリブ,
// state_task.cpp）するまでの静穏時間。MOTOR_SWEEP_REST_US より長くし、`motor sweep`
// ではモータ間の休止ごとではなく最後のモータの後に1回だけ発動させる。
inline constexpr uint32_t MOTOR_TEST_SETTLE_US = 1500000;  // 1.5 s

// Tilt consistency monitor (TiltConsistencyMonitor, detailed_design §3 注10): plausibility
// band for the accelerometer norm. Samples (and filtered values) outside it are glitches and
// are ignored. The thresholds themselves are parameters safety.tilt_check.*.
// 傾き整合モニタ（TiltConsistencyMonitor、detailed_design §3 注10）: 加速度ノルムの
// もっともらしさの帯。帯の外のサンプル（とフィルタ値）はグリッチとして無視する。
// 判定しきい値自体はパラメータ safety.tilt_check.*。
inline constexpr float TILT_CHECK_ACCEL_NORM_MIN = 4.9f;    // [m/s²] 0.5 g
inline constexpr float TILT_CHECK_ACCEL_NORM_MAX = 14.7f;   // [m/s²] 1.5 g

// Fraction of each motor's spin duration treated as start-up transient and
// excluded from the current/voltage average — only the back half is sampled.
// 各モータの回転時間のうち起動過渡として除外し平均に含めない割合 — 後半のみ
// サンプルする。
inline constexpr float MOTOR_SWEEP_SETTLE_FRACTION = 0.5f;

// Keep a MotorTest FACT alive well inside MOTOR_TEST_DURATION_US so a sweep
// step longer than the auto-expiry does not silently drop to zero duty
// mid-sample (must stay < MOTOR_TEST_DURATION_US).
// MOTOR_TEST_DURATION_US の余裕を持って MotorTest FACT を再発行し、自動失効
// より長いスイープ区間でサンプル中に duty がゼロへ落ちないようにする
// （MOTOR_TEST_DURATION_US より短いこと）。
inline constexpr uint32_t MOTOR_SWEEP_KEEPALIVE_US = 1000000;  // 1.0 s

// Power-topic poll period while collecting sweep statistics: finer than the
// 10Hz publish period (100ms, see PowerTask) so a fresh sample is never
// missed between polls; duplicate reads are rejected by PowerData.timestamp.
// スイープ統計収集中の power トピック・ポーリング周期。10Hz の publish 周期
// （100ms, PowerTask 参照）より細かく、新規サンプルを取りこぼさない。重複読みは
// PowerData.timestamp で除く。
inline constexpr uint32_t MOTOR_SWEEP_POLL_MS = 20;  // 20 ms

// Minimum plausible pack voltage for the low-battery sweep auto-abort
// (collectPower() in cli_task.cpp): guards against a stale/zero PowerData
// sample (e.g. polled before PowerTask's first publish) being misread as
// "below threshold" and aborting a perfectly healthy sweep. Mirrors sf_notify's
// own low-battery guard constant (kVoltageValidMin, notify.cpp) — same value.
// 低電圧スイープ自動中止（cli_task.cpp の collectPower()）の下限妥当性ガード:
// 未初期化/ゼロの PowerData サンプル（PowerTask 初回 publish 前のポーリング等）を
// 「閾値未満」と誤判定し、健全なスイープを誤って中断しないため。sf_notify 自身の
// 低電圧ガード定数（kVoltageValidMin, notify.cpp）と同じ値。
inline constexpr float MOTOR_SWEEP_VOLTAGE_VALID_MIN = 0.1f;

// CLI flight commands (`arm`, `disarm`, `emergency`, `mode`; cli_task.cpp). The CLI publishes the
// request on api_command and StateTask (one cycle = 20 ms) decides, so the command polls system_mode
// to report the outcome. The wait is bounded: a refused request leaves no change to wait for, so it
// costs the whole window; the window is 6 StateTask cycles. After a successful `mode` on the ground the
// command waits CLI_MODE_SETTLE_MS (3 StateTask cycles) and reads the mode again, because the mode
// arbitration re-applies the transmitter's switch position within one cycle.
// CLI の飛行命令（`arm`・`disarm`・`emergency`・`mode`、cli_task.cpp）。CLI は api_command に要求を
// 出し、判断は StateTask（1 周期 = 20 ms）が行うので、命令は system_mode を見て結果を報告する。待ちには
// 上限がある: 拒否された要求は待つ変化が起きないので窓の全体を使う。窓は StateTask 6 周期。地上で
// `mode` が受理された後は CLI_MODE_SETTLE_MS（StateTask 3 周期）待ってモードを読み直す。モード調停が
// 1 周期以内に送信機のスイッチ位置を再適用するため。
inline constexpr uint32_t CLI_REQUEST_POLL_MS = 10;
inline constexpr uint32_t SHOW_PERIOD_MS = 20;   // ShowTask: 50 Hz; the controller extrapolates in between / ShowTask は 50 Hz。間は制御器が外挿する
inline constexpr uint32_t CLI_REQUEST_WAIT_MS = 120;
inline constexpr uint32_t CLI_MODE_SETTLE_MS  = 60;

}  // namespace config
