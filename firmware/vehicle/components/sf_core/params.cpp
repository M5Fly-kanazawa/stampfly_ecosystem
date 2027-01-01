/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file params.cpp
 * @brief Parameter system and topic instance implementation
 *        パラメータシステムおよびトピックインスタンス実装
 *
 * @design detailed_design.md §6 — Parameter system                    [OK]
 * @design requirements.md §3 — Parameter management                   [OK]
 */

#include "topics.hpp"
#include "params.hpp"
#include "param_range.hpp"   // isFloatInRange: finite and inside the range / 有限かつ範囲内
#include "param_boot_notice.hpp"   // needsYawRateDerivativeNotice, needsAltitudeGainNotice / 保存済みの値の注意の判定
#include "flight_limits.hpp"   // limits::kBlindTouchdownAccelG (the default of safety.blind_touchdown.accel_g) / 同パラメータの既定値
#include "esp_log.h"
#include "esp_timer.h"   // reload-callback timestamps / 再読込コールバックの時刻印
#include "nvs_flash.h"
#include "nvs.h"
#include <cstring>
#include <cstdio>   // snprintf (NVS key derivation) / snprintf（NVSキー導出）
#include <cmath>

static const char* TAG = "Params";

namespace sf {

// =============================================================================
// Topic instances (defined here, declared extern in topics.hpp)
// トピックインスタンス（ここで定義、topics.hppでextern宣言）
// =============================================================================

Topic<ImuData,         RingBuffer, 8>  sensor_imu;
Topic<TofData,         Queue, 2>       sensor_tof;
Topic<TofData,         Queue, 2>       sensor_tof_front;
Topic<FlowData,        Queue, 2>       sensor_flow;
Topic<MagData,         Queue, 2>       sensor_mag;
Topic<BaroData,        Queue, 2>       sensor_baro;
#if CONFIG_SF_ENABLE_UWB
Topic<UwbFix,          Queue, 2>       sensor_uwb;
Topic<UwbMeasurement,  Latest, 1>      uwb_measurement;
Topic<UwbAiding,       Latest, 1>      uwb_aiding;
#endif
Topic<PowerData,       Latest, 1>      sensor_power;
Topic<SensorSnapshot,  Latest, 1>      sensor_snapshot;
Topic<StateEstimate,   Latest, 1>      estimate_state;
Topic<CommandSetpoint, Latest, 1>      command_setpoint;
Topic<PilotRequest,    Latest, 1>      pilot_request;
Topic<ButtonEvent,     Queue, 4>       button_event;
Topic<ControlOutput,   Latest, 1>      control_output;
Topic<ControllerStatus, Latest, 1>     controller_status;
Topic<MotorOutput,     Latest, 1>      actuator_motor;
Topic<LogStreamSample, RingBuffer, 32> log_stream;
Topic<FlowData,        RingBuffer, 8>  log_flow;
Topic<SystemMode,      Latest, 1>      system_mode;
Topic<SystemAlert,     Queue, 4>       system_alert;
Topic<SystemStatus,    Latest, 1>      system_status;
Topic<FailsafeStatus,  Latest, 1>      failsafe_status;
Topic<ToFHealth,       Latest, 1>      tof_health;
Topic<LoopTiming,      Latest, 1>      imu_loop_timing;
Topic<LoopTiming,      Latest, 1>      control_loop_timing;
Topic<NonFiniteStatus, Latest, 1>      nonfinite_status;
Topic<PairingStatus,   Latest, 1>      pairing_state;
Topic<PairingComplete, Latest, 1>      pairing_complete;
Topic<PairingDiag,     Latest, 1>      pairing_diag;
Topic<UiCommand,       Queue, 4>       ui_command;
Topic<MotorTest,       Latest, 1>      motor_test;
Topic<MagCalCommand,   Queue,  2>      mag_command;
Topic<ApiCommand,      Queue,  4>      api_command;
Topic<SysidCommand,    Queue,  2>      sysid_command;
Topic<ThrustExcitationCommand, Queue, 2> thrust_excitation_command;
Topic<SysidFreqResult, Latest, 1>      sysid_result;
Topic<ShowCommand,     Queue,  2>      show_command;
Topic<ShowStatus,      Latest, 1>      show_status;
Topic<MagCalStatus,    Latest, 1>      mag_cal_status;
Topic<EstimatorCommand,  Queue, 4>     estimator_command;
Topic<ControllerCommand, Queue, 4>     controller_command;
Topic<NotifyCommand,     Queue, 8>     notify_command;
Topic<SensorHealth,      Latest, 1>    sensor_health;
Topic<GuidanceTarget,    Latest, 1>    command_target;
Topic<NavigationPath,    Queue, 4>     nav_path;

void topics_init()
{
    sensor_imu.init();
    sensor_tof.init();
    sensor_tof_front.init();
    sensor_flow.init();
    sensor_mag.init();
    sensor_baro.init();
#if CONFIG_SF_ENABLE_UWB
    sensor_uwb.init();
    uwb_measurement.init();
    uwb_aiding.init();
#endif
    sensor_power.init();
    sensor_snapshot.init();
    estimate_state.init();
    command_setpoint.init();
    pilot_request.init();
    button_event.init();
    control_output.init();
    controller_status.init();
    actuator_motor.init();
    log_stream.init();
    log_flow.init();
    system_mode.init();
    system_alert.init();
    system_status.init();
    failsafe_status.init();
    tof_health.init();
    imu_loop_timing.init();
    control_loop_timing.init();
    nonfinite_status.init();
    pairing_state.init();
    pairing_complete.init();
    pairing_diag.init();
    ui_command.init();
    motor_test.init();
    mag_command.init();
    api_command.init();
    sysid_command.init();
    thrust_excitation_command.init();
    sysid_result.init();
    show_command.init();
    show_status.init();
    mag_cal_status.init();
    estimator_command.init();
    controller_command.init();
    notify_command.init();
    sensor_health.init();
    command_target.init();
    nav_path.init();
}

// =============================================================================
// Parameter System Implementation
// パラメータシステム実装
//
// @design detailed_design.md §6 — Parameter table (SSOT = params.cpp) [OK]
// =============================================================================

// Explicit parameter variable definitions
// 明示的なパラメータ変数定義
namespace param_vars {
    // Rate control
    // Rate gains are PHYSICAL [Nm/(rad/s)] (the mixer is a B^-1 allocation,
    // actuator.cpp). Values are the original M5StampFly (M5Fly-kanazawa) hand-tuned
    // ACRO rate gains, CONVERTED into this firmware's torque [Nm] form and VALIDATED
    // in real flight (roll kp/td excepted: the pilot tunes them in flight, see below).
    // The conversion bridges the two firmwares' output representations: the original
    // output is a motor "voltage" (linear duty = V/V_batt mixer); here the PID output
    // is body torque [Nm] (B^-1 + omega^2 motor curve). The rate-error input (rad/s),
    // the loop form (Tustin PID, D-on-M, eta=0.125, 400Hz), the mixer geometry
    // (d=0.023 m) and the motor curve are the same, so the plant seen by the rate loop
    // is identical: Ti/Td transfer 1:1 and only Kp is rescaled by d*g_VT (roll/pitch)
    // or kappa*g_VT (yaw), g_VT=dT/dV@hover=0.0653 N/V. Compared with the on-board
    // autotune values (roll 3.40e-4/ti0.4, pitch 5.16e-4/ti0.4, yaw 5.31e-3/ti1.6),
    // roll/pitch P is ~2.8x with a longer Ti (more low-freq phase margin in the
    // ~0.9 Hz band), yaw is gentler. See analysis/scripts/acro_gain_conversion.py +
    // the SILS/linear-margin validation report.
    // Roll kp=1.0e-3 and td=0.002 are the pilot's in-flight hand tuning ("extremely
    // stable" by pilot assessment). A study retune (kp 1.268773e-3, td 0.02) showed a
    // 3-8 Hz roughness reduction at adoption time, but its later flights measured
    // 2.4-2.7x the adoption-time reference even with identical gains (session-to-
    // session drift — craft condition and/or environment), so it is not used.
    // td=0.002 at 400 Hz is near-D-off, i.e. the pilot's stable point is a near-PI
    // roll rate loop.
    // レートゲインは物理 [Nm/(rad/s)]（ミキサーは B^-1 配分）。値はオリジナル M5StampFly
    // （M5Fly-kanazawa）のハンドチューン ACRO レートゲインを本ファームのトルク[Nm]形へ換算し、
    // 実機飛行で検証したもの（ロールの kp/td のみ、パイロットが飛行中に調整した値。下記）。
    // 換算は両ファームの出力表現の橋渡し（オリジナル＝モータ「電圧」線形ミキサ、本機＝
    // トルク[Nm] の B^-1＋ω²曲線）。レート誤差入力（rad/s）・ループ形式（Tustin PID・測定値
    // 微分・η=0.125・400Hz）・ミキサー幾何（d=0.023m）・モータ曲線が同一で、レートループから
    // 見たプラントが同じため、Ti/Td はそのまま、Kp のみ d*g_VT（roll/pitch）/ κ*g_VT（yaw）で
    // 再尺度（g_VT=0.0653 N/V）。オンボード autotune 値（roll 3.40e-4/ti0.4、pitch 5.16e-4/
    // ti0.4、yaw 5.31e-3/ti1.6）と比べ、roll/pitch は P が約2.8倍＋Ti 長め（~0.9Hz帯の低周波
    // 余裕増）、yaw は穏やか。
    // ロールの kp=1.0e-3・td=0.002 は、パイロットが飛行中に手で調整した値（パイロット評価で
    // 「極めて安定」）。スタディ再調整（kp 1.268773e-3, td 0.02）は採用時に 3-8Hz ざらつき
    // 低減を示したが、その後の飛行では同一ゲインのまま採用時参照の 2.4-2.7倍へ悪化した
    // （セッション間ドリフト=機体コンディション/環境差）ため使わない。td=0.002 は 400Hz では
    // ほぼ D オフで、パイロットの安定点はほぼ PI のロールレートループ。
    float rate_roll_kp    = 1.0e-3f;   // pilot in-flight hand tuning
    float rate_roll_ti    = 0.7f;
    float rate_roll_td    = 0.002f;    // pilot-chosen release default
    float rate_pitch_kp   = 1.426432e-3f;  // M5StampFly-converted, real-flight validated
    float rate_pitch_ti   = 0.7f;
    float rate_pitch_td   = 0.025f;
    // Yaw kp = 8.029796e-4 [Nm/(rad/s)] is proportional to the mixer's torque/thrust
    // ratio κ=Cq/Ct = 4.10e-3 m (actuator.cpp KAPPA; Cq is measured, Ct is
    // PROVISIONAL because no valid simultaneous voltage/RPM/thrust measurement exists
    // for the current propeller — see the KAPPA comment for the provenance). The
    // flight-proven yaw loop has kp = 1.901691e-3 with the mixer assuming κ=9.71e-3 m;
    // the mixer divides the commanded torque by κ, so holding kp/κ at that value keeps
    // the closed-loop duty output per rate error identical to the flight-proven loop:
    //   1.901691e-3 × (4.10e-3 / 9.71e-3) ≈ 8.029796e-4  [Nm/(rad/s)]
    // KAPPA and this kp therefore move together: whenever KAPPA changes, kp is
    // rescaled by the exact κ ratio. Ti/Td are time constants — unaffected by the κ
    // scale. Roll/pitch use the arm d, so only yaw is rescaled. An NVS-saved kp is not
    // rescaled: on REAL hardware `param reset` (or re-setting rate.yaw.* explicitly)
    // is REQUIRED after flashing a changed KAPPA.
    // ヨー kp = 8.029796e-4 [Nm/(rad/s)] は、ミキサーのトルク/推力比 κ=Cq/Ct = 4.10e-3 m
    // （actuator.cpp KAPPA。Cq は実測、Ct は現行プロペラで電圧/回転数/推力の有効な同時計測が
    // ないため暫定値。出所は KAPPA のコメント参照）に比例する。飛行実績のあるヨーループは
    // κ=9.71e-3 m 仮定のミキサーで kp = 1.901691e-3。ミキサーは指令トルクを κ で割るので、
    // kp/κ をその値に保てば、レート誤差あたりの閉ループ duty 出力は飛行実績ループと同一:
    //   1.901691e-3 × (4.10e-3 / 9.71e-3) ≈ 8.029796e-4  [Nm/(rad/s)]
    // よって KAPPA と本 kp は連動する: KAPPA を変えるときは kp を厳密な κ 比で再スケール
    // する。Ti/Td は時定数なので κ に依らない。ロール/ピッチはアーム長 d 基準なので対象外。
    // NVS に保存済みの kp は再スケールされない: 実機では KAPPA を変えて書き込んだ後に
    // `param reset`（または rate.yaw.* の明示再設定）が必須。
    float rate_yaw_kp     = 8.029796e-4f;  // = 1.901691e-3 × 4.10/9.71 (kp/κ held at the flight-proven value)
    float rate_yaw_ti     = 0.8f;
    // Yaw derivative time Td [s] = 0: NO derivative term on the yaw rate loop. With
    // eta = 0.125 the discretised derivative has a gain of kp/eta = 8*kp at the Nyquist
    // frequency (200 Hz) for ANY Td > 0, so the loop gain there is 9*kp; together with the
    // reaction torque of the rotor inertia this made the yaw torque flip sign every sample
    // (2026-11-22 flights: simulation-policy.md backlog #12, detailed_design.md §4 yaw PID).
    // With Td = 0 the Nyquist gain is kp. An NVS-saved 0.01 is NOT migrated: on a craft that
    // has already saved its parameters run `param set rate.yaw.td 0` and `param save`
    // (or `param reset`).
    // ヨーの微分時間 Td [s] = 0: ヨーのレートループに微分項を置かない。η = 0.125 では、離散化した
    // 微分項のナイキスト周波数（200 Hz）でのゲインは Td > 0 なら Td によらず kp/η = 8·kp で、
    // 一巡のゲインは 9·kp になる。回転体の慣性による反トルクとの積で、ヨーのトルクが 1 標本ごとに
    // 符号を反転していた（2026-11-22 の飛行。simulation-policy.md バックログ #12、
    // detailed_design.md §4 のヨー PID）。Td = 0 ならナイキストでのゲインは kp。NVS に保存済みの
    // 0.01 は移行されない: 既にパラメータを保存した機体では `param set rate.yaw.td 0` と
    // `param save`（または `param reset`）を実行する。
    float rate_yaw_td     = 0.0f;

    // Yaw torque cap [Nm] for the rate-PID output clamp / anti-windup (loaded by
    // pid_controller loadParams). Runtime-tunable because a constant CW/CCW trim
    // asymmetry plus a few-second aerodynamic disturbance (NT-Kanazawa yaw-saturation
    // logs) saturates a tight cap and the craft is spun ~180° in yaw. The default
    // 1.226e-3 is the relaxed cap for that case: 2.9e-3 in the units of the κ=9.71e-3
    // mixer × κ/9.71e-3 with κ=4.10e-3 (closed-loop replay of measured disturbances;
    // see analysis/scripts/yaw_nt_kanazawa/). Like rate_yaw_kp, the cap is
    // proportional to KAPPA (the mixer's KAPPA and this cap move together), so the
    // duty-equivalent limit stays the same. The table max 1.41e-3 is about the
    // geometric full scale 2·0.168 N·κ ≈ 1.38e-3.
    // ヨートルク上限 [Nm]（レートPID出力クランプ/アンチワインドアップ、pid_controller が
    // 読む）。ランタイム調整可能: CW/CCW トリム非対称＋数秒持続の空力外乱（NT金沢のヨー
    // 飽和ログ）が厳しい上限を飽和させ、ヨーが約180°回されるため。既定 1.226e-3 はその
    // 場合の緩和上限で、κ=9.71e-3 ミキサーの単位での 2.9e-3 × κ/9.71e-3（κ=4.10e-3）
    // （実測外乱の閉ループ再生シム: analysis/scripts/yaw_nt_kanazawa/）。rate_yaw_kp と
    // 同様に上限も KAPPA に比例し（ミキサーの KAPPA と本上限は連動）、duty 換算の上限は
    // 不変。テーブル最大値 1.41e-3 は幾何フルスケール 2·0.168N·κ ≈ 1.38e-3 程度。
    float rate_yaw_max_torque = 1.226e-3f;

    // Scheduled autotune (solo pilot, hands-free): a single operator cannot type
    // `autotune` mid-flight, so SET these on the GROUND, then arm and fly. After the
    // craft has been FLYING for sched_delay seconds, the rate-loop autotune runs
    // automatically on sched_axis (a beep cues the pilot to hold a steady hover).
    // One-shot per flight; -1 = OFF. Disable by setting axis back to -1.
    // スケジュール autotune（ソロ操縦・ハンズフリー）: 飛行中に `autotune` を打てないため、
    // 地上で設定→離陸。FLYING 到達から sched_delay 秒後に sched_axis のレート autotune が
    // 自動起動（ブザーで合図、定位置ホバー保持を促す）。1飛行1回・-1=OFF。
    int32_t autotune_sched_axis  = -1;     // -1=off, 0=roll, 1=pitch, 2=yaw
    float   autotune_sched_delay = 20.0f;  // [s] FLYING dwell before firing

    // Autotune system-identification result, per axis. Written by the onboard autotune
    // whenever the plant FIT succeeds (even if the gain design is then rejected, e.g.
    // a thin-margin yaw) — so the identified model is retained for analysis. NOT applied
    // to control (read-back only). Persisted with `param save`. Identified plant per axis:
    //   G(s) = b * e^{-L s} / (s (T s + 1));  b = gain, tau = T [s], delay = L [s],
    //   resid = fit residual (lower = better). 0 = not yet identified.
    // autotune システム同定結果（軸ごと）。プラントのフィット成功時に必ず記録（ゲイン設計が
    // 棄却される軸=余裕の薄い yaw 等でも同定結果は残す）。制御には未使用（読み出し専用）。
    // `param save` で永続。同定プラント: G(s)=b·e^{-Ls}/(s(Ts+1))、tau=T[s]、delay=L[s]、
    // resid=フィット残差（小さいほど良）。0=未同定。
    float autotune_roll_b    = 0.0f, autotune_roll_tau    = 0.0f,
          autotune_roll_delay  = 0.0f, autotune_roll_resid  = 0.0f;
    float autotune_pitch_b   = 0.0f, autotune_pitch_tau   = 0.0f,
          autotune_pitch_delay = 0.0f, autotune_pitch_resid = 0.0f;
    float autotune_yaw_b     = 0.0f, autotune_yaw_tau     = 0.0f,
          autotune_yaw_delay   = 0.0f, autotune_yaw_resid   = 0.0f;

    // Autotune design-margin result, per axis. Written by the onboard autotune right
    // after the loop-shaping design (tunePid) succeeds — BEFORE the GM-floor / gain-range
    // gates — so the margins are kept even when the design is then REJECTED (e.g. a thin
    // yaw GM): you can read WHY it was rejected. Read-back only, persisted with `param save`.
    //   wc = achieved crossover [rad/s], pm = phase margin [deg], gm = gain margin [dB]
    //   (gm = 99 means no −180° crossing in the sweep, i.e. effectively infinite/safe).
    //   0 = not yet designed.
    // autotune 設計余裕結果（軸ごと）。ループ整形設計(tunePid)成功直後＝GM下限/ゲイン範囲判定の
    // 前に記録するため、設計が棄却される軸(余裕の薄い yaw 等)でも余裕が残り「なぜ棄却されたか」が
    // 読める。読み出し専用・`param save` で永続。wc=交差[rad/s]、pm=位相余裕[deg]、gm=ゲイン余裕[dB]
    // （gm=99 は掃引中に −180°交差なし＝実質無限大/安全）。0=未設計。
    float autotune_roll_wc  = 0.0f, autotune_roll_pm  = 0.0f, autotune_roll_gm  = 0.0f;
    float autotune_pitch_wc = 0.0f, autotune_pitch_pm = 0.0f, autotune_pitch_gm = 0.0f;
    float autotune_yaw_wc   = 0.0f, autotune_yaw_pm   = 0.0f, autotune_yaw_gm   = 0.0f;

    // Autotune reject-reason code per axis (read-only diagnostic): 0=applied, 1=insufficient
    // coherent data, 2=bad/NaN fit, 3=residual>0.3, 4=out of physical bounds, 5=design
    // infeasible (wc too high), 6=phase margin below target, 7=gain margin below floor,
    // 8=param-table range. / 自動チューン棄却理由コード（軸別・読出専用）。
    float autotune_roll_reject = 0.0f, autotune_pitch_reject = 0.0f, autotune_yaw_reject = 0.0f;

    // Estimator selection (RESET_PLAN P2: replaceable estimation). The IMU task's
    // factory reads this: 0 = ESKF (15-state), 1 = complementary filter,
    // 2 = SNN (CUBA-LIF, UNTRAINED Stage 1 wiring skeleton — Stroobants et al.
    // 2025 port, arXiv:2411.13945). The SILS bench swaps estimators via this
    // parameter alone — no code change. Value 2 is selectable only in a build with
    // CONFIG_SF_ENABLE_SNN=y; otherwise the factory logs a warning and uses ESKF.
    // 推定器の選択（P2: 差し替え可能）。IMU タスクのファクトリが読む: 0=ESKF, 1=相補,
    // 2=SNN（CUBA-LIF、未学習のStage1配線骨格 — Stroobants et al. 2025 移植,
    // arXiv:2411.13945）。値 2 は CONFIG_SF_ENABLE_SNN=y のビルドでだけ選べる
    // （無効のビルドでは警告を出して ESKF で起動する）。
    int32_t estimator_type = 0;

    // Controller selection (0 = PID [default], 1 = SNN — CUBA-LIF, UNTRAINED
    // Stage 1 wiring skeleton, same port as estimator.type==2). The control task's
    // factory (sf::app::stock::controller()) reads this every call, same pattern as
    // estimator.type.
    // コントローラの選択（0=PID[既定], 1=SNN — CUBA-LIF、未学習のStage1配線
    // 骨格。estimator.type==2 と同じ移植元）。制御タスクのファクトリ
    // （sf::app::stock::controller()）が呼び出し毎に読む（estimator.type と同じ流儀）。
    // Value 1 is selectable only in a build with CONFIG_SF_ENABLE_SNN=y; otherwise
    // a warning is logged and PID is used.
    // 値 1 は CONFIG_SF_ENABLE_SNN=y のビルドでだけ選べる（無効のビルドでは
    // 警告を出して PID を使う）。
    int32_t controller_type = 0;

    // Telemetry WiFi mode (boot-time, sf_comm initWifi): 0 = STA — join the
    // router whose SSID/password are stored in NVS via the CLI `wifi` command
    // (unconfigured → ESP-NOW-only, telemetry inert); 1 = SoftAP — the vehicle
    // serves "StampFly-XXXX" on the ESP-NOW channel (no infrastructure needed).
    // ESP-NOW control works in every mode.
    // テレメトリ WiFi モード（起動時, sf_comm initWifi）: 0 = STA — CLI `wifi`
    // コマンドで NVS に保存した SSID/パスワードのルータへ接続（未設定なら
    // ESP-NOW のみ・テレメトリ無効）; 1 = SoftAP — 機体が ESP-NOW チャネル上で
    // "StampFly-XXXX" を提供（インフラ不要）。ESP-NOW 操縦は全モードで動く。
    int32_t wifi_mode = 0;

    // WiFi/ESP-NOW channel (boot-time, sf_comm initWifi): 1-13. Used by the SoftAP and
    // the fixed-channel STA/ESP-NOW radio. Reboot to apply (the radio is not re-channeled
    // in flight). Must match the transmitter, but the controller auto-scans 1-13 on
    // pairing and locks onto the channel our pairing packet advertises — so changing this
    // and re-pairing is enough; no controller reflash. Use 6 or 11 to avoid a busy CH 1.
    // WiFi/ESP-NOW チャンネル（起動時, sf_comm initWifi）: 1-13。SoftAP と固定チャネル
    // STA/ESP-NOW 無線が使う。反映には再起動（無線は飛行中に載せ替えない）。送信機と一致が
    // 必要だが、コントローラはペアリング時に 1-13 をスキャンし、ペアリングパケットが広告する
    // チャンネルにロックする — 変更後に再ペアリングするだけでよい（送信機の再書込み不要）。
    // 混雑する CH 1 を避けるなら 6 か 11。
    int32_t wifi_channel = 1;

    // Blackbox SPIFFS logger enable (0 = OFF default, 1 = ON). DEFAULT OFF because the
    // SPIFFS write done while ARMED triggers a flash erase that disables the flash
    // cache and STALLS BOTH CORES ~37ms every ~0.5s — the control loop freezes and the
    // craft drifts (a periodic yaw "kick"). WiFi telemetry (sf log wifi) already covers
    // analysis. Enable only when the onboard log is truly needed and the periodic stall
    // is acceptable. Proper fix (future): buffer in RAM, write on DISARM only.
    // Blackbox SPIFFS ロガー有効化（0=既定OFF, 1=ON）。既定OFF — ARM 中の SPIFFS 書き込みは
    // フラッシュ消去でフラッシュキャッシュを無効化し両コアを ~0.5 秒ごとに ~37ms 停止させる
    // （制御ループ凍結→機体ドリフト＝周期的ヨーキック）。解析は WiFi テレメトリで足りる。
    // 本当に必要かつ周期ストールを許容できる時のみ ON。恒久対策(将来)=RAM 緩衝し DISARM で書込。
    int32_t log_blackbox_enable = 0;

    // Attitude control. att.ti = 2.0 (rather than 4.0): pilot-preferred on hardware —
    // a faster attitude integral firms up the tilt-hold feel. (A wobble-flight ID
    // showed the loop-relevant tilt achievement is ~0.58 at the POS_HOLD band, capped
    // by the real motor torque effectiveness ~0.4-0.7x; ti=2 lifts the low-frequency
    // end. The measured POS_HOLD drift RMS with ti=2 was marginally looser than with
    // ti=4 (16->20 mm, within flight-to-flight scatter) but the pilot prefers the
    // firmer ti=2 response.) Keep initializer == table default below.
    // 姿勢制御。att.ti = 2.0（4.0 ではなく）: 実機でパイロットが好む — 速い姿勢積分で傾き保持の
    // 手応えが締まる。（ウォブル同定で POS_HOLD 帯の傾き達成度 ~0.58、実機トルク効き ~0.4-0.7倍で
    // 頭打ち。ti=2 は低域を持ち上げる。ti=2 の POS_HOLD ドリフト RMS は ti=4 より僅かに緩い計測
    // （16→20mm、飛行間ばらつき内）だが、締まった ti=2 の応答をパイロットが好む。）下の table
    // 既定と一致させる。
    float att_roll_kp     = 5.0f;
    float att_roll_ti     = 2.0f;
    float att_roll_td     = 0.04f;
    float att_pitch_kp    = 5.0f;
    float att_pitch_ti    = 2.0f;
    float att_pitch_td    = 0.04f;

    // Attitude trim (STABILIZE and above): equilibrium roll/pitch tilt [rad] added
    // to the angle-loop SETPOINT (not the rate). The craft holds this small tilt to
    // cancel steady horizontal drift from CG offset / sensor-level bias; the angle
    // loop drives the craft there and the inner rate loop costs no extra thrust.
    // The true equilibrium tilt is unknowable on the ground (it depends on CG and
    // thrust asymmetry), so it is identified by FLYING (sf trim analyze). Applies at
    // the attitude confluence for EVERY mode (STABILIZE / ALT_HOLD / POS_HOLD), so
    // POS_HOLD's position loop is relieved of carrying the equilibrium tilt.
    // Default 0.0; limited to ±0.1 rad (±5.7°).
    // 姿勢トリム（STABILIZE 以上）: 角度ループの「目標」に加算する平衡 roll/pitch 傾き [rad]
    // （レートでなく）。CG オフセットやセンサ水平バイアス由来の定常水平ドリフトを打ち消す
    // 小さな傾きを保つ。角度ループが機体をこの傾きへ駆動し、内側レートループは推力を余分に
    // 食わない。真の平衡傾きは地上では判別できない（CG と推力非対称に依存）ため飛行で同定する
    // （sf trim analyze）。姿勢合流点で全モードに効く（STABILIZE / ALT_HOLD / POS_HOLD）ので、
    // POS_HOLD の位置ループは平衡傾きを担う負担から解放される。既定 0.0、範囲 ±0.1 rad（±5.7°）。
    float trim_roll  = 0.0f;
    float trim_pitch = 0.0f;
    // Onboard trim-learning enable (1 = learn in hover, 0 = off / manual only). The
    // learner relies on the ESKF horizontal velocity (= optical flow); turn it OFF
    // when the flow is unreliable (low-texture/dark floor, too high) so a bad velocity
    // does not mis-learn the trim, or to tune by hand only. Default 1.
    // オンボード・トリム学習の有効化(1=ホバー中に学習, 0=オフ/手動のみ)。学習器は ESKF
    // 水平速度(=オプティカルフロー)に依存するので、フローが不安定(低テクスチャ/暗い床・
    // 高すぎ)なときはオフにし悪い速度で誤学習させない。手動のみで詰めるときも。既定 1。
    int32_t trim_learn = 1;

    // Heading hold (STABILIZE+, yaw stick neutral): P gain [1/s] on the estimator
    // yaw and the correction turn-rate limit [rad/s]. kp=0 disables the hold.
    // Defaults from flight-log replay (mean excursion 12.3°→5.7°).
    // ヘディングホールド（STABILIZE 以上・ヨースティック中立時）: 推定ヨー角への
    // P ゲイン [1/s] と補正回頭率上限 [rad/s]。kp=0 で無効。既定値はフライトログ再生で
    // 決定（方位ずれ平均 12.3°→5.7°）。
    float att_yawhold_kp       = 3.0f;
    float att_yawhold_rate_max = 2.0f;

    // Altitude control — cascade alt → vertical-velocity → thrust [N]: the position loop
    // outputs a climb rate [m/s], the velocity loop a thrust correction [N] (like the
    // flight-proven original firmware, config.hpp altitude_control "PI-v1": alt 0.6/7.0 →
    // vel 0.1/2.5, VEL_OUTPUT_MAX 0.15 N, so units match). The values below are NOT those: they are the user's decision of
    // 2026-11-23 and the COUNTERPART of switching the downward ToF histogram merge OFF
    // (tof_histogram_merge.hpp, VL53L3CXWrapper::Config::histogram_merge_enabled = false in
    // defaultBottom()). Do not revert one without the other.
    //
    // History. 0.45 / 0.1 / 2.5 (through 2026-11-22) were tuned against a ToF reading about
    // 220 ms old (merge on) plus the thrust actuation lag; with that delay there was no room
    // to raise the gains while keeping a 50 degree phase margin (real flight: altitude RMS
    // 53 mm at alt.kp 0.6 vs 33 mm at 0.45). The earlier remark "the ToF is lag-free" was
    // wrong: the merged ToF was ~220 ms old; with merge off it is ~50-75 ms.
    //
    // Now alt.kp 0.85 / vel.kp 0.12 / vel.ti_hover 2.0 (alt.ti 7 s and vel.ti 2.5 s unchanged):
    //  - Model (PC model validated on the flight-13 excitation record; thrust->accel gain
    //    19.6 (m/s^2)/N, delay 37 ms): crossover 1.9 -> 2.3 rad/s, phase margin 52 deg (50.1 deg
    //    at plant gain +-15 % and +10 ms delay), sensitivity peak 1.35, height error for a 5 %
    //    thrust offset 176 -> 106 mm, for a gust 147 -> 114 mm, thrust command noise from the
    //    sensor 3.0 -> 3.7 mN. With the merge back ON the phase margin is 28 deg.
    //  - Real flight 15 (2026-11-23, merge off + these gains, 5 % multisine thrust excitation):
    //    sensitivity (thrust command / excitation) max 1.21 (1.7 Hz 1.21 +- 0.08, 1.1 Hz
    //    1.09 +- 0.08, >= 2.7 Hz 0.95-1.01), hold-height standard deviation 12.4 mm, take-off
    //    overshoot 9.5 cm, 0.2 m climb overshoot 7.0 cm (35 %; flights 12 and 13 with the old
    //    gains: 5.9 and 7.9 cm), largest deviation between excitations 45 mm (flight 13: 79 mm).
    //  - TWO PRE-SET ACCEPTANCE LINES WERE MISSED: the 1.7 Hz sensitivity limit 1.15 (measured
    //    1.21; model 0.98) and the 0.2 m climb overshoot limit 20 % (measured 35 %). The hold
    //    improvement is NOT proven by one flight; this is adopted by the user's decision, not
    //    because a test passed.
    //  - NOT confirmed: the hold improvement over several flights and battery states; landing
    //    and the approach to the altitude ceiling on a real craft (the phase margin is for the
    //    hold). SILS cannot check the pairing with the merge: its ToF model has no reading age
    //    (simulation-policy.md backlog #25).
    // Saved values: NVS overrides these defaults, and the on-board learning saves ALL
    // parameters when a landing ends on the ground (not after an impact emergency DISARM). params::init() logs a notice when a saved value equals an
    // old default (param_boot_notice.hpp). See detailed_design.md §4 "Altitude control gains".
    // 高度制御 — カスケード 高度→鉛直速度→推力[N]: 位置ループは上昇速度[m/s]、速度ループは
    // 推力補正[N]を出力する（飛行実績のあるオリジナルファーム config.hpp altitude_control
    // 「PI-v1」: alt 0.6/7.0 → vel 0.1/2.5、VEL_OUTPUT_MAX 0.15N と単位が一致）。下の値はその値ではなく、
    // 2026-11-23 の利用者の決定による値で、下向き ToF のヒストグラム併合を切ったこと
    // （tof_histogram_merge.hpp、defaultBottom() の histogram_merge_enabled = false）と対である。
    // 片方だけを戻してはならない。
    //
    // 経緯。0.45 / 0.1 / 2.5（2026-11-22 まで）は、ToF の読みが約 220 ms 古い（併合あり）条件と
    // 推力の応答遅れに対して調整した値で、その遅れでは位相余裕 50 度を保ってゲインを上げる余地が
    // 無かった（実機: 高度 RMS は alt.kp 0.6 で 53mm、0.45 で 33mm）。以前の「ToF は遅れなし」
    // という記述は誤りで、併合ありの ToF は約 220 ms 古かった（併合なしで約 50〜75 ms）。
    //
    // 現在は alt.kp 0.85 / vel.kp 0.12 / vel.ti_hover 2.0（alt.ti 7 s・vel.ti 2.5 s は不変）:
    //  - モデル（PC 上のモデル。飛行 13 の励振の記録で検証。推力→加速度のゲイン 19.6 (m/s²)/N、
    //    遅れ 37 ms）: 交差 1.9 → 2.3 rad/s、位相余裕 52 度（機体のゲイン ±15 %・遅れ +10 ms の端で
    //    50.1 度）、感度の山 1.35、推力が 5 % ずれたときの高さのずれ 176 → 106 mm、突風 147 → 114 mm、
    //    センサの雑音による推力の指令 3.0 → 3.7 mN。併合ありに戻すと位相余裕は 28 度。
    //  - 実機の飛行 15（2026-11-23、併合なし＋このゲイン、推力 5 % の多重正弦波の励振）: 感度（推力の
    //    指令 ÷ 励振）の最大 1.21（1.7 Hz 1.21 ± 0.08、1.1 Hz 1.09 ± 0.08、2.7 Hz 以上 0.95〜1.01）、
    //    保持の高さの標準偏差 12.4 mm、離陸の行き過ぎ 9.5 cm、0.2 m の上昇の行き過ぎ 7.0 cm
    //    （35 %。変更前のゲインの飛行 12・13 は 5.9・7.9 cm）、励振の間の高さのずれの最大 45 mm
    //    （飛行 13 は 79 mm）。
    //  - 先に決めた合格の線のうち 2 つを割っている: 1.7 Hz の感度の上限 1.15（実測 1.21、モデルは
    //    0.98）と、0.2 m の上昇の行き過ぎの上限 20 %（実測 35 %）。保持の改善は 1 回の飛行では
    //    証明できていない。試験に合格したからではなく、利用者の決定で採用した。
    //  - 未確認: 保持の改善を複数回の飛行・電池の状態で確かめていないこと、実機での着陸と高さの
    //    上限の手前の挙動（位相余裕は保持の区間のもの）。SILS は併合との対を確かめられない
    //    （ToF のモデルに読みの古さが無い。simulation-policy.md バックログ #25）。
    // 保存値: NVS の値はこの既定値を上書きし、オンボード学習は着陸が地上で終わったとき（接地の衝撃での
    // 緊急 DISARM の後を除く）に全パラメータを保存する。
    // 保存値が古い既定値と一致するときは params::init() が注意を出す（param_boot_notice.hpp）。
    // detailed_design.md §4「高さの制御のゲイン」参照。
    float alt_alt_kp      = 0.85f;
    float alt_alt_ti      = 7.0f;
    float alt_vel_kp      = 0.12f;
    float alt_vel_ti      = 2.5f;
    // Phase-scheduled hover-only vel-loop Ti (VerticalPhase::Airborne). Default 2.0 differs
    // from alt_vel_ti (2.5, climb / landing), so the phase schedule is active by default
    // (it was a no-op while both were 2.5). The 2.0 is part of the merge-off set above.
    // Earlier evidence for a shorter hover Ti (kept as history): real hover shows a
    // low-frequency battery-voltage-drop thrust disturbance that a shorter Ti rejects, but a
    // uniformly shorter alt_vel_ti worsens the auto-takeoff capture overshoot (integrator
    // windup, +60 % in sim/flight); splitting Ti by phase (climb = alt_vel_ti, hover =
    // alt_vel_ti_hover) leaves TakeoffClimb unchanged (SILS isolation proof: take-off overshoot
    // 9.96 cm vs 9.22 cm with ti_hover = 1.5). Flight A/B (logs 224906/231940): on its own the
    // effect is band reshaping (~neutral total std); WITH the altitude DOB (altitude.dob.fc =
    // 1.5) the choice matters: same-log replay gives DOB + ti 1.5 = 94.2 mm vs DOB + ti 2.5 =
    // 107.1 mm, and the -67 % flight validation (log 022929) flew the 1.5 combination.
    // See PidController::applyAltVelTiForPhase() (architecture.md INV-1).
    // フェーズ別 hover 専用の速度ループ Ti（VerticalPhase::Airborne）。既定 2.0 は alt_vel_ti
    // （2.5、上昇・着陸）と異なるので、フェーズ別の切り替えが既定で働く（両方 2.5 の間は何もしな
    // かった）。2.0 は上の併合なしの組の一部。
    // 短い hover の Ti の以前の根拠（経緯として残す）: 実ホバーの低周波の電池電圧低下による推力外乱は
    // 短い Ti で除去できるが、alt_vel_ti の一律短縮は自動離陸の捕捉オーバーシュートを悪化させる
    // （積分巻き上がり、シム/実機 +60 %）。フェーズ分離（climb = alt_vel_ti、hover =
    // alt_vel_ti_hover）なら TakeoffClimb は不変（SILS 分離実証: 離陸の行き過ぎ 9.96 cm に対し
    // ti_hover = 1.5 で 9.22 cm）。実飛行 A/B（ログ 224906/231940）: 単独では帯域再配分（合計 std は
    // ほぼ中立）、高度 DOB（altitude.dob.fc = 1.5）併用では選択が効く: 同一ログ再生で DOB + ti 1.5 =
    // 94.2 mm、DOB + ti 2.5 = 107.1 mm。−67 % の実飛行検証（ログ 022929）は 1.5 の組合せで飛行。
    // PidController::applyAltVelTiForPhase() 参照（architecture.md INV-1）。
    float alt_vel_ti_hover = 2.0f;
    // ALT_HOLD manual stick rates (separately tunable). The throttle stick is
    // spring-centred (centre = hold); push up → climb at climb_rate, push down →
    // descend at descent_rate. Mirrors the separate MAX_CLIMB_RATE / MAX_DESCENT_RATE
    // constants of the flight-proven original firmware.
    // ALT_HOLD の手動スティック速度（別々にチューニング可）。スロットルはバネ中央
    // （中央=ホールド）、上=climb_rate で上昇・下=descent_rate で降下。飛行実績のある
    // オリジナルファームの MAX_CLIMB_RATE / MAX_DESCENT_RATE（別定数）を踏襲。
    float alt_climb_rate   = 0.5f;   // [m/s]
    float alt_descent_rate = 0.5f;   // [m/s]

    // Acceleration-based disturbance observer (DOB) cutoff for the Airborne
    // altitude vel loop. DEFAULT 0 = DISABLED (the vertical behavior without a DOB);
    // opt in per craft with `param set altitude.dob.fc 1.5`, in-flight over WiFi
    // works too (0 disables without landing).
    // Design: sim study (flight-log-driven closed-loop replay,
    // analysis/scripts/alt_dob_design/README.md §5) — clean-hover altitude
    // std -37..-56% predicted; cost is a 0.5-5Hz thrust-command RMS increase
    // (~8% of hover thrust, audible as motor-tone modulation; the flight
    // path itself is SMOOTHER than without DOB). Range [0.2, 5.0] when
    // enabled is enforced by PidController::loadParams() (WARN + clamp).
    // FLIGHT-VALIDATED (log 022929, hands-off POS_HOLD, fc=1.5):
    // alt std 55.2 mm under the same aircon disturbance the no-DOB baseline
    // held at 167.2 mm (-67%, beats the prediction); d_hat clamp saturation
    // 0%; fc/clamp detune sweep found no better point. SILS passes ALL flight
    // gates with the DOB enabled, and the inner-loop margins (thrust gain
    // +/-30%, mass +/-10%, delay +50 ms) cover craft-to-craft variation.
    // Venue-class environments are not yet flight-validated with the DOB — if
    // misbehavior is seen there (0.5-3 Hz thrust oscillation, alt excursions), set 0.
    // 高度速度ループ(Airborne)用の加速度ベース外乱オブザーバ(DOB)カットオフ。
    // 既定0=無効（DOBなしの鉛直挙動）。機体ごとに `param set altitude.dob.fc 1.5` で
    // opt-in、飛行中のWiFi設定も可（0で着陸不要の無効化）。
    // 設計: シム設計スタディ（フライトログ駆動
    // 閉ループ再生、analysis/scripts/alt_dob_design/README.md §5）— 清浄ホバーで
    // 高度std -37〜-56%予測、代償は0.5-5Hz帯の推力指令RMS増加（ホバー推力の約8%、
    // モータ音の変調として聞こえる。飛行経路自体はDOBなしより滑らか）。有効時の
    // 範囲[0.2,5.0]はPidController::loadParams()が強制（範囲外WARN+クランプ）。
    // 実飛行検証（ログ022929、手放しPOS_HOLD、fc=1.5）: 同一エアコン
    // 外乱下で alt std 55.2mm（DOBなし基準167.2mm、−67%＝予測超え）、d̂クランプ
    // 飽和0%、fc/クランプ掃引に現行超えなし。SILSはDOB有効で
    // 全飛行判定PASS、内部ループ余裕（推力ゲイン±30%・質量±10%・遅れ+50ms）が
    // 個体差をカバー。会場級環境は DOB での実飛行未検証 — 異常（0.5-3Hz推力振動・高度逸脱）
    // が出たら0にすること。
    float alt_dob_fc = 0.0f;

    // Hover thrust correction (HOVER_THRUST_CORRECTION): hover_thrust = mg × corr.
    // The idealized motor curve over-promises thrust, so worn hardware needs corr
    // ≈ 1.12 (flight-measured) to actually hover. FRESH/stronger motors produce
    // MORE thrust per duty → corr must DROP (else auto-takeoff over-climbs and the
    // rate loop runs hot). Tune from a hover log: corr_new = 1.12 × (duty_new/duty_old).
    // ホバー推力補正: hover_thrust = mg × corr。理想モータ曲線は推力を過大評価するため、
    // 摩耗ハードは corr≈1.12（飛行実測）でホバー。新品/強いモータは同 duty で推力が大きい
    // → corr を下げる（さもないと自動離陸が過上昇しレートループが過敏化）。ホバーログから
    // corr_new = 1.12 ×（新duty/旧duty）で調整。
    float hover_thrust_corr = 1.00f;

    // Onboard hover-thrust learning enable (1 = learn the true hover thrust in flight and
    // persist into hover.thrust_corr at touchdown, 0 = manual hover.thrust_corr only). Makes
    // altitude hold robust to thrust degradation (motor wear, battery sag) without per-flight
    // corr tuning. See pid_controller learnHoverThrust().
    // オンボード・ホバー推力学習の有効化（1 = 飛行中に真のホバー推力を学習し着地時 hover.thrust_corr
    // へ永続, 0 = 手動 corr のみ）。推力劣化（モータ劣化・電圧低下）に高度保持をロバスト化し、corr の
    // フライト毎手調整を不要にする。learnHoverThrust() 参照。
    int32_t hover_thrust_learn = 1;

    // Position control. Runtime defaults (these initializers are the boot value
    // when NVS has no saved entry; keep them EQUAL to the table[] default below).
    // Tuned from real POS_HOLD flights: the loop-relevant
    // tilt->measured-velocity gain on hardware is only ~0.4 g, which collapses the
    // inner velocity loop below the outer position loop (with vel.kp 0.8 / pos.kp 1.0
    // the closed loop slowly diverges into the wall). vel.kp = 3.0 restores the inner
    // velocity loop's authority; pos.kp = 0.4 slows the
    // outer loop -> cascade separation restored. Robust over K in [2.8,7] / tau in
    // [50,300] ms; SILS pos_* still pass. Tuned over TWO real flights: 0.3/2.0 first
    // stopped the divergence (held ~13 cm), then 0.4/3.0 tightened it (steady-hold
    // drift RMS 31->16 mm, max 126->83 mm) with no extra tilt buzz. The residual
    // wander is set by the ~0.4 g effective tilt->velocity gain (root cause, separate
    // task: attitude-loop tilt achievement / flow scale). See poshold_loop_design.py.
    // 位置制御。実行時の既定（NVS に保存がなければこの初期化子が起動値。下の table[] 既定と
    // 必ず一致させる）。実機 POS_HOLD 飛行から調整: 実機の実効
    // 「傾き→速度」ゲインが約 0.4 g しかなく内/外ループの分離が崩れる（vel.kp 0.8 / pos.kp 1.0
    // では閉ループが緩やかに発散して壁へ）。vel.kp = 3.0 で内側(速度)ループの権限を回復、
    // pos.kp = 0.4 で外ループを
    // 遅く → カスケード分離を回復。K∈[2.8,7]/τ∈[50,300]ms でロバスト、SILS pos_* 全 PASS。
    // 実機2飛行で調整: 0.3/2.0 でまず発散を止め（~13cm 保持）、0.4/3.0 で締めた（定常保持の
    // ドリフト RMS 31→16mm・最大 126→83mm、傾きのビビり増なし）。残る揺らぎは ~0.4 g の
    // 実効ゲインがボトルネック（根治は別タスク: 姿勢ループの傾き達成度／フロー速度スケール）。
    float pos_pos_kp      = 0.4f;
    float pos_pos_ti      = 5.0f;
    float pos_vel_kp      = 3.0f;
    float pos_vel_ti      = 2.0f;
    // POS_HOLD stick reposition speed [m/s]: deflecting roll/pitch in POS_HOLD drives the
    // craft at up to this speed (deflect to move, release to hold); centre = hold. Gentle default
    // for an indoor room; tune live with `param set position.stick_vel`.
    // POS_HOLD スティック再配置速度 [m/s]: POS_HOLD で roll/pitch を倒すとこの速度まで機体が
    // 動く（倒して動かし、離して保持）、中立=保持。屋内向けに穏やかな既定値。
    float pos_stick_vel   = 0.4f;

    // Flip maneuver (docs/plans/flip-maneuver-plan.md §3.4 — final defaults
    // from §5.3's v3 planar-model sweep). Read into
    // FlipSequencer::Config by PidController::loadParams(); FlipSequencer
    // itself never touches this param system. Ranges below follow the plan's
    // §3.4/§5.3 sweep windows where one is given.
    // 宙返りマニューバ（plan §3.4 — §5.3 v3平面モデル掃引の最終既定値）。
    // PidController::loadParams() が FlipSequencer::Config へ
    // 読み込む。FlipSequencer 自身はこの param システムに一切触れない。
    // 下の範囲は plan §3.4/§5.3 の掃引窓がある場合はそれに従う。
    float flip_rate_roll_dps    = 1500.0f;  // [deg/s] peak limit of the planned profile (measured ~+8 %) / 計画プロファイルのピーク上限（計測は約 +8 %）
    float flip_rate_pitch_dps   = 1400.0f;  // [deg/s] lower than roll: Iyy=1.33x Ixx / ロールより低い: Iyy=Ixxの1.33倍
    float flip_rate_ramp_rps2   = 145.0f;   // [rad/s^2] planned-profile ramp-up (roll needs 1.3 mNm of the 7 mNm limit) / 計画プロファイルの加速ランプ（ロールは上限 7 mNm のうち 1.3 mNm）
    float flip_boost_ms         = 150.0f;   // [ms] pre-spin climb / 反転前の上昇
    float flip_thrust_boost_ratio   = 0.9f;   // [-] Boost/Recover, x max_thrust_ / Boost/Recover、max_thrust_基準
    float flip_thrust_spin_hi_ratio = 0.5f;   // [-] Spin accel/decel windows + Brake / Spin加減速窓+Brake
    float flip_thrust_lo_n      = 0.03f;    // [N] inverted coast window / 反転惰性区間
    float flip_angle_a_deg      = 60.0f;    // [deg] accel window end / 加速窓終了角
    float flip_recover_boost_tilt_deg = 20.0f; // [deg] boost only below this tilt in Recover / Recover で増強する傾き上限
    float flip_recover_rate_limit_dps = 600.0f; // [deg/s] attitude-loop output cap during FLIP / FLIP中の姿勢ループ出力上限
    float flip_spin_yaw_torque_limit_nm = 0.3e-3f; // [Nm] yaw torque cap while spinning / 回転中のヨートルク上限
    float flip_spin_torque_limit_nm = 7.0e-3f;   // [Nm] flip-axis torque limit while spinning / 回転中の回転軸トルク上限
    float flip_brake_ramp_rps2  = 145.0f;   // [rad/s^2] planned-profile ramp-down / 計画プロファイルの減速ランプ
    float flip_settle_ms        = 1500.0f;  // [ms] post-flip settle window / 宙返り後の整定窓
    float flip_settle_tilt_deg  = 5.0f;     // [deg] position-loop tilt cap in the settle window / 整定窓の傾き上限
    float flip_handoff_rate_dps = 300.0f;   // [deg/s] Brake->Recover rate gate / Brake→Recoverレート判定
    float flip_handoff_force_deg = 360.0f;  // [deg] unconditional Brake->Recover (rotation complete) / 無条件Brake→Recover（回転完了）
    float flip_brake_timeout_ms = 300.0f;   // [ms] Brake->Recover backstop in time / Brake→Recoverの時間側安全弁
    float flip_recover_timeout_ms = 800.0f; // [ms] C: abort if vz never recovers / vz回復せず打ち切り
    float flip_spin_timeout_ms  = 700.0f;   // [ms] abort if the planned brake point is never reached / 計画の減速開始点に未到達で打ち切り
    float flip_gyro_abort_dps   = 1950.0f;  // [deg/s] measured-rate abort limit (gyro range 2000) / 計測レート打ち切り上限（レンジ2000）
    float flip_min_height_m     = 1.0f;     // [m] C2 / 実行条件C2
    float flip_min_voltage_v    = 3.6f;     // [V] C5 / 実行条件C5
    float flip_max_tilt_deg     = 15.0f;    // [deg] C3 / 実行条件C3
    float flip_max_rate_dps     = 60.0f;    // [deg/s] C3 / 実行条件C3
    float flip_max_hvel_mps     = 0.3f;     // [m/s] C4 / 実行条件C4
    float flip_max_vvel_mps     = 0.2f;     // [m/s] C4 / 実行条件C4
    float flip_cooldown_ms      = 2000.0f;  // [ms] C7, between flips / 実行条件C7、連続起動間隔

    // FLIP master switch. OFF by default: the flip is not yet validated on hardware
    // (the first hardware attempt went inverted and crashed, and its root cause is
    // not yet identified). While 0, the controller's flip preflight
    // reports FlipBlockReason::Disabled, so BOTH the FLIP button and the API
    // `flip` command are rejected. Set 1 (`param set flip.enable 1`, takes
    // effect immediately) only for supervised tests over a safety net.
    // FLIP のマスタースイッチ。既定は OFF: 宙返りは実機で未検証（実機初回は機体が反転して
    // 墜落し、原因は未特定）。0 の間は制御器の flip 事前判定が
    // FlipBlockReason::Disabled を返し、FLIP ボタンと API `flip` の「両方」を拒否する。
    // 1 にする（`param set flip.enable 1`、即時反映）のは、ネットを張った監督下の
    // 試験に限る。
    int32_t flip_enable = 0;

    // FLIP button direction rule (Phase 3, flip-maneuver-plan.md §4.1/§9-6):
    // read by state_task's determineFlipButtonDirection() at the button's
    // rising edge, NOT cached by the controller (no reload callback needed).
    // FLIP ボタンの方向決定則（Phase 3、plan §4.1/§9-6）: state_task の
    // determineFlipButtonDirection() がボタン立ち上がりエッジで読む。制御器は
    // キャッシュしない（reload コールバック不要）。
    float flip_button_stick_threshold = 0.5f;  // [-] |roll|/|pitch| stick threshold / 方向決定のスティック閾値
    float flip_button_wait_ms = 1000.0f;        // [ms] how long a press waits for flip_ready; 0 = reject at once / 押下が flip_ready を待つ時間。0=即拒否
    int32_t flip_button_default_direction = 1; // FlipDirection when both sticks are below
                                                // threshold: 0=Left,1=Right,2=Forward,3=Back.
                                                // Default Right — the factory firmware's flip
                                                // button is a single fixed roll direction ("left
                                                // shoulder up" positive); which physical sign that
                                                // is on THIS airframe is confirmed on hardware
                                                // (flip-maneuver-plan.md §6.1), so this is a param.
                                                // スティック閾値未満の既定方向。既定 Right — 工場
                                                // 出荷ファームの FLIP ボタンは単一方向固定ロール
                                                // （「左肩上がり」が正）で、この機体でどちらの物理
                                                // 方向に当たるかは実機で確認するためパラメータ化。

    // ESKF process noise
    float eskf_gyro_noise   = 0.009655f;
    float eskf_accel_noise  = 0.3f;
    float eskf_gyro_bias    = 0.000013f;
    float eskf_accel_bias   = 0.0001f;

    // Gyro-bias deviation limit around the boot-calibration nominal [rad/s]
    // (PX4-style bias limiting — bounds how far any sensor anomaly can drag the
    // bias that feeds the rate loop; see EskfConfig::bg_deviation_max).
    // 起動校正ノミナルまわりのジャイロバイアス偏差上限 [rad/s]（PX4 流バイアス制限 —
    // センサ異常がレートループ用バイアスを引きずれる距離を有界化。
    // EskfConfig::bg_deviation_max 参照）。
    float eskf_bg_dev_max   = 0.03f;

    // ESKF observation noise
    // tof_noise = 0.01 (not 0.03): the flight-log offline replay showed the ToF innovation
    // NIS ≪ 1 at 0.03 (over-conservative — ToF tracks within <1 cm), so 0.01 trusts ToF more
    // for tighter vertical tracking (altlog REPORT §4).
    // tof_noise = 0.01（0.03 ではない）: 実機ログ再生で 0.03 では ToF イノベ NIS≪1（保守的すぎ、
    // ToF は <1cm で追従）→ 0.01 で ToF を信用し鉛直追従を締める。
    float eskf_tof_noise      = 0.01f;
    float eskf_flow_noise     = 0.30f;
    float eskf_baro_noise     = 0.1f;
    float eskf_mag_noise      = 1.0f;
    // Accel-attitude observation noise σ [m/s²]. 1.2 is the data-optimum from the
    // flight-log offline replay: at 0.8 the χ² REJECTION on real data is ~10 %
    // (over-rejecting the x-axis 11.9 Hz airframe vibration), it hits the ideal ~5 % at
    // 1.2, and over-rejects-the-other-way (1.3 %, more accel-bias drift) at 2.0. Values
    // as low as 0.06 cause the χ² latch-up (chi2_latchup_finding). Pair it with
    // eskf_accel_att_lpf (the SILS n2 vibration is isotropic and could not show this —
    // the real x-axis mode is the driver; see altlog REPORT §3–4).
    // accel 姿勢観測ノイズ σ [m/s²]。1.2 が実機ログ再生でのデータ最適: 0.8 は実データで
    // χ² 棄却 ~10%（x軸 11.9Hz 機体振動を過剰棄却）、1.2 で理想 ~5%、2.0 で過小棄却（1.3%）＋
    // バイアスドリフト増。0.06 のような小さい値は χ² ラッチアップを起こす（chi2_latchup_finding）。
    // eskf_accel_att_lpf と併用（SILS の n2 振動は等方的で実機の
    // x軸モードを欠くため SILS では出ない）。
    float eskf_accel_att      = 1.2f;
    // Accel-attitude LPF cutoff [Hz] (0 = off). 30 Hz cleans the airframe vibration from the
    // gravity reference; in the offline sweep accel-bias drift is 0.18 with it vs 0.28 without
    // (12 Hz notch did NOT help — broadband). Applied to the attitude update only, NOT predict.
    // accel 姿勢 LPF カットオフ[Hz]（0=無効）。30Hz で重力基準から機体振動を清浄化、掃引で
    // バイアスドリフトは LPF なし 0.28 に対し 0.18（12Hz ノッチは広帯域ゆえ無効）。姿勢更新のみ、predict には不適用。
    float eskf_accel_att_lpf  = 30.0f;

    // Front ToF histogram merge (0 = off, 1 = on). Read ONCE when the front sensor is brought up at boot:
    // a change takes effect after param set -> param save -> reboot. Off = reads up to about 1.8 m with the
    // ~75 ms age of the bottom sensor; on = reads up to 3 m but the reading is about 0.2 s old in slow motion.
    // The downward ToF is fixed to off and has no parameter. See detailed_design.md §5 "Histogram merge of the downward and front ToF".
    // 前方 ToF のヒストグラム併合（0 = 併合なし、1 = 併合あり）。起動時に前方センサを立ち上げるときに 1 回だけ
    // 読む: 変更は param set → param save → 再起動で有効。なし = 約 1.8 m まで測れ、読みの古さは下向きと同じ約 75 ms。
    // あり = 3 m まで測れるが、ゆっくりの動きでは読みが約 0.2 s 古い。下向き ToF は併合なしの固定でパラメータは無い。
    int32_t tof_front_hist_merge = 0;

    // ESKF sensor enable
    bool eskf_use_tof   = true;
    bool eskf_use_flow  = true;
    bool eskf_use_baro  = false;
    bool eskf_use_mag   = false;
#if CONFIG_SF_ENABLE_UWB
    // UWB position aiding (build option). PROVISIONAL defaults: SILS only, not flown.
    // UWB 位置補正（ビルドの選択肢）。暫定の既定値: SILS だけで確かめ、実機では未飛行。
    bool  eskf_use_uwb       = false;
    float eskf_uwb_noise     = 0.10f;
    float eskf_uwb_innov     = 0.5f;
    float eskf_uwb_max_step  = 0.02f;

    // UWB anchors, read ONCE when UwbTask starts: param set -> param save -> reboot. 0 anchors (default) = the task
    // only checks that the radio answers. Addresses 2..9 are what the anchor firmware is numbered from.
    // UWB アンカー。UwbTask の開始時に 1 回だけ読む: param set → param save → 再起動で有効。0 台（既定）なら、無線チップが
    // 応答するかを確かめるだけ。アドレスの既定値 2〜9 は、アンカーのファームの番号の付け方に合わせた。
    int32_t uwb_anchor_count = 0;
    int32_t uwb_anchor_address[kUwbMaxAnchors] = {2, 3, 4, 5, 6, 7, 8, 9};
    float   uwb_anchor_position[kUwbMaxAnchors][3] = {};
    float   uwb_anchor_delay[kUwbMaxAnchors] = {};
    float   uwb_fixed_height = 0.0f;
#endif

    // ESKF gates
    float eskf_mahalanobis  = 15.0f;
    float eskf_tof_innov    = 0.15f;
    float eskf_baro_innov   = 0.5f;
    float eskf_flow_clamp   = 0.3f;
    int32_t eskf_flow_squal = 10;   // min PMW3901 SQUAL to fuse flow (L-1)

    // ESKF accel-attitude (proven firmware/vehicle values). Registered here as the
    // single source of truth so they are NOT silently taken from the struct defaults.
    // 加速度-姿勢（実証済み firmware/vehicle 値）。SSOT として登録し struct 既定値に
    // 暗黙依存しないようにする。
    float eskf_att_k_adaptive = 10.0f;   // adaptive R: R *= (1 + k|a-g|²)
    float eskf_att_chi2_gate  = 7.81f;   // χ²(3, 0.95) accel-attitude outlier gate
    float eskf_att_corr_clamp = 0.05f;   // [rad] per-update roll/pitch correction clamp

    // ESKF acceleration-compensated accel-attitude (POS_HOLD). The accelerometer measures
    // specific force f = a_kin − g; during a horizontal maneuver the kinematic term a_kin
    // is mistaken for a tilt and the attitude sticks at the "apparent gravity" angle
    // atan(a/g), so POS_HOLD flies away. An α-β tracker on the flow velocity estimates
    // a_kin (state = velocity + acceleration; β small so the SUSTAINED drift acceleration
    // is captured, not washed out like a naive derivative), and the accel-attitude update
    // subtracts R^T·a_kin → the residual is the TRUE attitude error.
    // ESKF 運動加速度補償の accel-attitude（POS_HOLD）。加速度計は f=a_kin−g（加速度計の測定値）を測り、水平
    // マニューバ中は運動加速度 a_kin を傾きと誤認し姿勢が「見かけの重力」角 atan(a/g) に張付き
    // POS_HOLD が飛び去る。フロー速度の α-β トラッカで a_kin を推定（状態=速度+加速度、β 小で
    // 持続ドリフト加速度を単純微分のように washout せず捕捉）、accel-attitude が R^T·a_kin を
    // 差し引き残差を真の姿勢誤差にする。
    bool  eskf_accel_comp_enable = true;  // on (SILS clean+N0 all 4 axes hold)
    float eskf_accel_comp_alpha  = 0.2f;  // α-β velocity gain
    float eskf_accel_comp_beta   = 0.02f; // α-β acceleration gain (small = capture DC drift)
    float eskf_accel_comp_max    = 5.0f;  // [m/s²] physical clamp on a_kin

    // Safety
    float safety_accel_g     = 3.0f;
    float safety_gyro_dps    = 800.0f;
    float safety_comm_timeout = 500.0f;
    float safety_low_v       = 3.4f;
    float safety_critical_v  = 3.0f;
    float safety_usb_v       = 3.3f;
    // Tilt consistency monitor (detailed_design §3 注10). PROVISIONAL defaults: basis is
    // the single real log vehicle_hover_20260908T121243 (1.0 s LPF mismatch: pre-spin ground
    // p99 0.98 deg, 0.45 s ground spin max 5.7 deg, first 2 s after liftoff max 7.3 deg,
    // hover p99 5.0 deg / max 5.3 deg; Issue #4 drift reached 16-33 deg). To be confirmed
    // with a long ground-spin log.
    // 傾き整合モニタ（detailed_design §3 注10）。既定値は暫定: 根拠は実ログ1本
    // （vehicle_hover_20260908T121243、LPF 1.0 s の不一致: 回転前の地上 p99 0.98°、
    // 地上回転 0.45 s で最大 5.7°、離陸後 2 s 最大 7.3°、ホバー p99 5.0°/最大 5.3°、
    // Issue #4 のドリフトは 16〜33°）。地上長時間回転ログで要確認。
    float safety_tilt_max_deg   = 10.0f;
    float safety_tilt_persist_s = 0.5f;
    float safety_tilt_lpf_s     = 1.0f;
    float safety_blind_descent_rate = limits::kBlindDescentRateMps;   // CANDIDATES, defined once in flight_limits.hpp / 候補値、定義は flight_limits.hpp に 1 か所
    float safety_blind_descent_kp   = limits::kBlindDescentKp;
    float safety_blind_descent_ti   = limits::kBlindDescentTiS;
    float safety_vvel_settle        = limits::kVerticalVelocityHandoffSettleS;
    float safety_vvel_tau           = limits::kVerticalVelocityEskfTauS;
    float safety_blind_cap_ratio    = limits::kNoTofThrustCapRatio;
    float safety_vvel_trust         = limits::kVerticalVelocityTrustS;
    float safety_blind_floor_s     = limits::kBlindFloorS;   // CANDIDATE, defined once in flight_limits.hpp / 候補値、定義は flight_limits.hpp に 1 か所
    float safety_blind_touchdown_g = limits::kBlindTouchdownAccelG;   // CANDIDATE, defined once in flight_limits.hpp / 候補値、定義は flight_limits.hpp に 1 か所

    // Calibration — boot gyro/accel bias calibration on/off (ImuTask seeds the
    // estimator at rest before flight). Default on.
    // キャリブレーション — 起動時バイアス校正の ON/OFF（ImuTask が飛行前に静止で推定器へ
    // 種付け）。既定 ON。
    bool calibration_enable = true;
}

namespace params {

using namespace param_vars;

// -----------------------------------------------------------------------------
// Live-reload callbacks — set on the table rows below. A param set publishes a
// ReloadParams verb on the owning task's command topic; the OWNER re-reads its
// parameters in its own context (thread-safe immediate application; the
// callback itself never touches another task's objects).
// ライブ再読込コールバック — 下のテーブル行に設定。param set が所有タスクの
// コマンドトピックへ ReloadParams verb を発行し、「所有者」が自分自身の文脈で
// パラメータを読み直す（スレッド安全な即時反映。コールバック自身は他タスクの
// オブジェクトに決して触らない）。
//
// @design detailed_design.md §5 — parameter change → immediate apply     [OK]
// -----------------------------------------------------------------------------

static void notifyControllerReload()
{
    controller_command.publish(
        {static_cast<uint8_t>(ControllerCmd::ReloadParams), 0,
         static_cast<uint32_t>(esp_timer_get_time()), 0});
}

static void notifyEstimatorReload()
{
    estimator_command.publish(
        {static_cast<uint8_t>(EstimatorCmd::ReloadParams),
         static_cast<uint32_t>(esp_timer_get_time()), 0});
}

/// For the parameters of the touchdown without a ToF: ImuTask reads both (the touchdown detector of TakeoffLandingMgr, reloaded on
/// EstimatorCmd::ReloadParams) and the controller reads the impact threshold too (the contact rule of its vertical velocity estimator,
/// loadBlindDescentParams()). A change reaches both tasks at once.
/// ToF なしの接地のパラメータ用: ImuTask は両方を読み（TakeoffLandingMgr の接地検出器。EstimatorCmd::ReloadParams で再読込される）、
/// 制御器も衝撃の閾値を読む（鉛直速度の推定器の接触の規則、loadBlindDescentParams()）。変更は両方のタスクに同時に届く。
static void notifyEstimatorAndControllerReload()
{
    notifyEstimatorReload();
    notifyControllerReload();
}

/// Parameter table — the single source of truth (SSOT). Each row binds a name to
/// a param_vars variable with its default/min/max/callback. To add a parameter,
/// add a variable to param_vars (above) and a row here.
/// パラメータテーブル — 唯一の真実源 (SSOT)。各行が名前を param_vars 変数に
/// 既定/最小/最大/コールバック付きで結ぶ。追加は param_vars に変数を、ここに行を。
static const ParamEntry table[] = {
    // Rate control — PHYSICAL gains [Nm/(rad/s)] for the B^-1 mixer (actuator.cpp).
    // See the variable declarations above for the rationale. Max 0.01 = ~25× headroom over kp.
    // レート制御 — B^-1 ミキサー用の物理ゲイン [Nm/(rad/s)]。根拠は上の変数宣言を参照。
    {"rate.roll.kp",    ParamType::FLOAT, &rate_roll_kp,   1.0e-3f,   0.0f,  0.01f,  &notifyControllerReload},
    {"rate.roll.ti",    ParamType::FLOAT, &rate_roll_ti,   0.7f,      0.01f, 100.0f, &notifyControllerReload},
    {"rate.roll.td",    ParamType::FLOAT, &rate_roll_td,   0.002f,    0.0f,  1.0f,   &notifyControllerReload},
    {"rate.pitch.kp",   ParamType::FLOAT, &rate_pitch_kp,  1.426432e-3f, 0.0f, 0.01f,  &notifyControllerReload},
    {"rate.pitch.ti",   ParamType::FLOAT, &rate_pitch_ti,  0.7f,      0.01f, 100.0f, &notifyControllerReload},
    {"rate.pitch.td",   ParamType::FLOAT, &rate_pitch_td,  0.025f,    0.0f,  1.0f,   &notifyControllerReload},
    {"rate.yaw.kp",     ParamType::FLOAT, &rate_yaw_kp,    8.029796e-4f, 0.0f, 0.01f,  &notifyControllerReload},
    {"rate.yaw.ti",     ParamType::FLOAT, &rate_yaw_ti,    0.8f,      0.01f, 100.0f, &notifyControllerReload},
    {"rate.yaw.td",     ParamType::FLOAT, &rate_yaw_td,    0.0f,      0.0f,  1.0f,   &notifyControllerReload},
    // Yaw torque cap — see the param_vars comment (NT-Kanazawa saturation treatment).
    // ヨートルク上限 — param_vars のコメント参照（NT金沢飽和の治療）。
    {"rate.yaw.max_torque", ParamType::FLOAT, &rate_yaw_max_torque, 1.226e-3f, 1.0e-4f, 1.41e-3f, &notifyControllerReload},
    {"autotune.sched.axis",  ParamType::INT,   &autotune_sched_axis,  -1.0f, -1.0f,  2.0f,   nullptr},
    {"autotune.sched.delay", ParamType::FLOAT, &autotune_sched_delay, 20.0f,  3.0f, 120.0f,  nullptr},
    // Autotune sysid results (written by autotune, read-back only). Wide ranges = result store.
    {"autotune.roll.b",      ParamType::FLOAT, &autotune_roll_b,      0.0f,  0.0f, 1.0e9f, nullptr},
    {"autotune.roll.tau",    ParamType::FLOAT, &autotune_roll_tau,    0.0f,  0.0f, 10.0f,  nullptr},
    {"autotune.roll.delay",  ParamType::FLOAT, &autotune_roll_delay,  0.0f,  0.0f, 1.0f,   nullptr},
    {"autotune.roll.resid",  ParamType::FLOAT, &autotune_roll_resid,  0.0f,  0.0f, 1.0e6f, nullptr},
    {"autotune.pitch.b",     ParamType::FLOAT, &autotune_pitch_b,     0.0f,  0.0f, 1.0e9f, nullptr},
    {"autotune.pitch.tau",   ParamType::FLOAT, &autotune_pitch_tau,   0.0f,  0.0f, 10.0f,  nullptr},
    {"autotune.pitch.delay", ParamType::FLOAT, &autotune_pitch_delay, 0.0f,  0.0f, 1.0f,   nullptr},
    {"autotune.pitch.resid", ParamType::FLOAT, &autotune_pitch_resid, 0.0f,  0.0f, 1.0e6f, nullptr},
    {"autotune.yaw.b",       ParamType::FLOAT, &autotune_yaw_b,       0.0f,  0.0f, 1.0e9f, nullptr},
    {"autotune.yaw.tau",     ParamType::FLOAT, &autotune_yaw_tau,     0.0f,  0.0f, 10.0f,  nullptr},
    {"autotune.yaw.delay",   ParamType::FLOAT, &autotune_yaw_delay,   0.0f,  0.0f, 1.0f,   nullptr},
    {"autotune.yaw.resid",   ParamType::FLOAT, &autotune_yaw_resid,   0.0f,  0.0f, 1.0e6f, nullptr},
    // Autotune design margins (written by autotune, read-back only). wc[rad/s] pm[deg] gm[dB].
    {"autotune.roll.wc",     ParamType::FLOAT, &autotune_roll_wc,     0.0f,  0.0f, 5000.0f, nullptr},
    {"autotune.roll.pm",     ParamType::FLOAT, &autotune_roll_pm,     0.0f, -360.0f, 360.0f, nullptr},
    {"autotune.roll.gm",     ParamType::FLOAT, &autotune_roll_gm,     0.0f, -200.0f, 200.0f, nullptr},
    {"autotune.pitch.wc",    ParamType::FLOAT, &autotune_pitch_wc,    0.0f,  0.0f, 5000.0f, nullptr},
    {"autotune.pitch.pm",    ParamType::FLOAT, &autotune_pitch_pm,    0.0f, -360.0f, 360.0f, nullptr},
    {"autotune.pitch.gm",    ParamType::FLOAT, &autotune_pitch_gm,    0.0f, -200.0f, 200.0f, nullptr},
    {"autotune.yaw.wc",      ParamType::FLOAT, &autotune_yaw_wc,      0.0f,  0.0f, 5000.0f, nullptr},
    {"autotune.yaw.pm",      ParamType::FLOAT, &autotune_yaw_pm,      0.0f, -360.0f, 360.0f, nullptr},
    {"autotune.yaw.gm",      ParamType::FLOAT, &autotune_yaw_gm,      0.0f, -200.0f, 200.0f, nullptr},
    {"autotune.roll.reject", ParamType::FLOAT, &autotune_roll_reject, 0.0f, 0.0f, 10.0f, nullptr},
    {"autotune.pitch.reject",ParamType::FLOAT, &autotune_pitch_reject,0.0f, 0.0f, 10.0f, nullptr},
    {"autotune.yaw.reject",  ParamType::FLOAT, &autotune_yaw_reject,  0.0f, 0.0f, 10.0f, nullptr},

    // Estimator selection (0 = ESKF, 1 = complementary, 2 = SNN placeholder) —
    // RESET_PLAN P2 + SNN Stage 1 port (arXiv:2411.13945).
    {"estimator.type",  ParamType::INT,   &estimator_type, 0.0f,      0.0f,  2.0f,   nullptr},

    // Controller selection (0 = PID, 1 = SNN placeholder) — SNN Stage 1 port
    // (arXiv:2411.13945), same pattern as estimator.type.
    {"controller.type", ParamType::INT,   &controller_type,0.0f,      0.0f,  1.0f,   nullptr},

    // Telemetry WiFi mode (0 = STA, 1 = SoftAP) — boot-time, no live reload
    // (the radio cannot be re-homed mid-flight).
    // テレメトリ WiFi モード（0=STA, 1=SoftAP）— 起動時のみ。ライブ再読込なし
    // （無線は飛行中に載せ替えられない）。
    {"wifi.mode",       ParamType::INT,   &wifi_mode,      0.0f,      0.0f,  1.0f,   nullptr},
    {"wifi.channel",    ParamType::INT,   &wifi_channel,   1.0f,      1.0f,  13.0f,  nullptr},
    {"log.blackbox.enable", ParamType::INT, &log_blackbox_enable, 0.0f, 0.0f, 1.0f, nullptr},

    // Attitude control
    {"attitude.roll.kp",  ParamType::FLOAT, &att_roll_kp,  5.0f,  0.0f,  50.0f,  &notifyControllerReload},
    {"attitude.roll.ti",  ParamType::FLOAT, &att_roll_ti,  2.0f,  0.01f, 100.0f, &notifyControllerReload},
    {"attitude.roll.td",  ParamType::FLOAT, &att_roll_td,  0.04f, 0.0f,  1.0f,   &notifyControllerReload},
    {"attitude.pitch.kp", ParamType::FLOAT, &att_pitch_kp, 5.0f,  0.0f,  50.0f,  &notifyControllerReload},
    {"attitude.pitch.ti", ParamType::FLOAT, &att_pitch_ti, 2.0f,  0.01f, 100.0f, &notifyControllerReload},
    {"attitude.pitch.td", ParamType::FLOAT, &att_pitch_td, 0.04f, 0.0f,  1.0f,   &notifyControllerReload},

    // Attitude trim — equilibrium tilt [rad] added to the angle SETPOINT, all modes
    // (flight-identified by sf trim analyze). Limited to ±0.1 rad (±5.7°).
    // 姿勢トリム — 角度「目標」に加算する平衡傾き [rad]、全モード（sf trim analyze で飛行同定）。
    {"attitude.roll.trim",  ParamType::FLOAT, &trim_roll,  0.0f, -0.1f, 0.1f, &notifyControllerReload},
    {"attitude.pitch.trim", ParamType::FLOAT, &trim_pitch, 0.0f, -0.1f, 0.1f, &notifyControllerReload},
    {"attitude.trim.learn", ParamType::INT,   &trim_learn, 1.0f,  0.0f, 1.0f, &notifyControllerReload},

    // Heading hold (kp=0 disables / kp=0 で無効)
    {"attitude.yawhold.kp",       ParamType::FLOAT, &att_yawhold_kp,       3.0f, 0.0f, 10.0f, &notifyControllerReload},
    {"attitude.yawhold.rate_max", ParamType::FLOAT, &att_yawhold_rate_max, 2.0f, 0.1f, 5.0f,  &notifyControllerReload},

    // Altitude control (alt.kp / vel.kp / vel.ti_hover are the counterpart of the merge-off
    // downward ToF: see the variable defaults above; keep equal to them)
    // 高度制御（alt.kp / vel.kp / vel.ti_hover は併合なしの下向き ToF と対。上の変数の既定値を
    // 参照し、必ず一致させる）
    {"altitude.alt.kp",   ParamType::FLOAT, &alt_alt_kp,  0.85f, 0.0f, 10.0f,  &notifyControllerReload},
    {"altitude.alt.ti",   ParamType::FLOAT, &alt_alt_ti,  7.0f,  0.1f, 100.0f, &notifyControllerReload},
    {"altitude.vel.kp",   ParamType::FLOAT, &alt_vel_kp,  0.12f, 0.0f, 10.0f,  &notifyControllerReload},
    {"altitude.vel.ti",   ParamType::FLOAT, &alt_vel_ti,  2.5f,  0.1f, 100.0f, &notifyControllerReload},
    {"altitude.vel.ti_hover", ParamType::FLOAT, &alt_vel_ti_hover, 2.0f, 0.1f, 100.0f, &notifyControllerReload},
    {"altitude.climb_rate",   ParamType::FLOAT, &alt_climb_rate,   0.5f, 0.05f, 2.0f, &notifyControllerReload},
    {"altitude.descent_rate", ParamType::FLOAT, &alt_descent_rate, 0.5f, 0.05f, 2.0f, &notifyControllerReload},
    {"altitude.dob.fc",       ParamType::FLOAT, &alt_dob_fc,       0.0f, 0.0f, 5.0f, &notifyControllerReload},
    {"hover.thrust_corr",     ParamType::FLOAT, &hover_thrust_corr, 1.00f, 0.5f, 2.0f, &notifyControllerReload},
    {"hover.thrust.learn",    ParamType::INT,   &hover_thrust_learn, 1.0f, 0.0f, 1.0f, &notifyControllerReload},

    // Position control. Gains tuned from real POS_HOLD flights
    // (log 20260622T161055): on hardware the loop-relevant
    // tilt->measured-velocity gain is only ~0.4 g (vs the g the cascade assumes),
    // because the commanded tilt is not fully achieved/measured and the optical
    // flow under-reads velocity. That collapses the inner (velocity) loop bandwidth
    // below the outer (position) loop and the closed loop slowly diverges
    // (observed with vel.kp 0.8 / pos.kp 1.0: growing ~0.1 Hz oscillation,
    // +/-0.37->0.62 m, wall strike). The gains restore cascade timescale separation
    // on the IDENTIFIED plant: a high vel.kp = 3.0 (the inner velocity loop's
    // authority) and a low pos.kp = 0.4 (slow outer loop). Robustly stable over K in
    // [2.8,7], tau in [50,300] ms; SILS pos_* pass. Real-flight tuned over 2 flights:
    // 0.3/2.0 first stopped the divergence (~13 cm hold), 0.4/3.0 tightened it
    // (steady-hold drift RMS 31->16 mm, max 126->83 mm). KEEP EQUAL to the
    // initializers above. See analysis/scripts/poshold_loop_design.py + the doc.
    // 位置制御。実機 POS_HOLD 飛行から調整したゲイン: 実機の「指令傾き→実測
    // 水平速度」の実効ゲインは約 0.4 g しかなく（傾き未達＋フロー速度の過小読み）、内側
    // (速度) ループ帯域が外側 (位置) ループより下がってカスケードの時間スケール分離が崩れ、
    // 閉ループが緩やかに発散（vel.kp 0.8 / pos.kp 1.0 では ~0.1Hz 振動が ±0.37→0.62m に
    // 成長し壁に激突）。このゲインは同定プラント上で分離を回復する: 高い vel.kp = 3.0
    // （内側ループの権限）と低い pos.kp = 0.4（外ループを遅く）。K∈[2.8,7]・τ∈[50,300]ms で
    // ロバスト、SILS pos_* 全 PASS。実機2飛行で調整: 0.3/2.0 で発散停止（~13cm）、0.4/3.0 で
    // 締め（ドリフト RMS 31→16mm・最大 126→83mm）。上の初期化子と必ず一致させる。
    {"position.pos.kp",   ParamType::FLOAT, &pos_pos_kp,  0.4f,  0.0f, 10.0f,  &notifyControllerReload},
    {"position.pos.ti",   ParamType::FLOAT, &pos_pos_ti,  5.0f,  0.1f, 100.0f, &notifyControllerReload},
    {"position.vel.kp",   ParamType::FLOAT, &pos_vel_kp,  3.0f,  0.0f, 10.0f,  &notifyControllerReload},
    {"position.vel.ti",   ParamType::FLOAT, &pos_vel_ti,  2.0f,  0.1f, 100.0f, &notifyControllerReload},
    {"position.stick_vel", ParamType::FLOAT, &pos_stick_vel, 0.4f, 0.05f, 2.0f, &notifyControllerReload},

    // Flip maneuver — see the param_vars comment above (flip-maneuver-plan.md §3.4/§5.3).
    // 宙返りマニューバ — 上の param_vars コメント参照（plan §3.4/§5.3）。
    {"flip.enable",            ParamType::INT,   &flip_enable,              0.0f,   0.0f,    1.0f, &notifyControllerReload},
    {"flip.rate_roll_dps",     ParamType::FLOAT, &flip_rate_roll_dps,    1500.0f, 500.0f, 1900.0f, &notifyControllerReload},
    {"flip.rate_pitch_dps",    ParamType::FLOAT, &flip_rate_pitch_dps,   1400.0f, 500.0f, 1900.0f, &notifyControllerReload},
    {"flip.rate_ramp_rps2",    ParamType::FLOAT, &flip_rate_ramp_rps2,    145.0f,  50.0f, 1000.0f, &notifyControllerReload},
    {"flip.boost_ms",          ParamType::FLOAT, &flip_boost_ms,          150.0f,   0.0f,  500.0f, &notifyControllerReload},
    {"flip.thrust_boost_ratio",   ParamType::FLOAT, &flip_thrust_boost_ratio,   0.9f,  0.5f, 1.0f, &notifyControllerReload},
    {"flip.thrust_spin_hi_ratio", ParamType::FLOAT, &flip_thrust_spin_hi_ratio, 0.5f, 0.2f, 1.0f, &notifyControllerReload},
    {"flip.thrust_lo_n",       ParamType::FLOAT, &flip_thrust_lo_n,        0.03f,   0.0f,   0.2f, &notifyControllerReload},
    {"flip.angle_a_deg",       ParamType::FLOAT, &flip_angle_a_deg,        60.0f,  10.0f,  120.0f, &notifyControllerReload},
    {"flip.recover_boost_tilt_deg", ParamType::FLOAT, &flip_recover_boost_tilt_deg, 20.0f, 5.0f, 60.0f, &notifyControllerReload},
    {"flip.recover_rate_limit_dps", ParamType::FLOAT, &flip_recover_rate_limit_dps, 600.0f, 100.0f, 1500.0f, &notifyControllerReload},
    {"flip.spin_yaw_torque_limit_nm", ParamType::FLOAT, &flip_spin_yaw_torque_limit_nm, 0.3e-3f, 0.0f, 2.0e-3f, &notifyControllerReload},
    {"flip.spin_torque_limit_nm", ParamType::FLOAT, &flip_spin_torque_limit_nm, 7.0e-3f, 2.0e-3f, 10.0e-3f, &notifyControllerReload},
    {"flip.brake_ramp_rps2",   ParamType::FLOAT, &flip_brake_ramp_rps2,   145.0f,  50.0f, 1500.0f, &notifyControllerReload},
    {"flip.settle_ms",         ParamType::FLOAT, &flip_settle_ms,        1500.0f,   0.0f, 5000.0f, &notifyControllerReload},
    {"flip.settle_tilt_deg",   ParamType::FLOAT, &flip_settle_tilt_deg,     5.0f,   1.0f,   30.0f, &notifyControllerReload},
    {"flip.handoff_rate_dps",  ParamType::FLOAT, &flip_handoff_rate_dps,  300.0f,  50.0f,  600.0f, &notifyControllerReload},
    {"flip.handoff_force_deg", ParamType::FLOAT, &flip_handoff_force_deg, 360.0f, 300.0f,  360.0f, &notifyControllerReload},
    {"flip.brake_timeout_ms",  ParamType::FLOAT, &flip_brake_timeout_ms,  300.0f,  50.0f, 1000.0f, &notifyControllerReload},
    {"flip.recover_timeout_ms", ParamType::FLOAT, &flip_recover_timeout_ms, 800.0f, 100.0f, 3000.0f, &notifyControllerReload},
    {"flip.spin_timeout_ms",   ParamType::FLOAT, &flip_spin_timeout_ms,   700.0f, 100.0f, 3000.0f, &notifyControllerReload},
    {"flip.gyro_abort_dps",    ParamType::FLOAT, &flip_gyro_abort_dps,   1950.0f, 1000.0f, 1950.0f, &notifyControllerReload},
    {"flip.min_height_m",      ParamType::FLOAT, &flip_min_height_m,       1.0f,   0.3f,    3.0f, &notifyControllerReload},
    {"flip.min_voltage_v",     ParamType::FLOAT, &flip_min_voltage_v,      3.6f,   3.0f,    4.2f, &notifyControllerReload},
    {"flip.max_tilt_deg",      ParamType::FLOAT, &flip_max_tilt_deg,      15.0f,   1.0f,   45.0f, &notifyControllerReload},
    {"flip.max_rate_dps",      ParamType::FLOAT, &flip_max_rate_dps,      60.0f,   5.0f,  200.0f, &notifyControllerReload},
    {"flip.max_hvel_mps",      ParamType::FLOAT, &flip_max_hvel_mps,      0.3f,   0.05f,   2.0f, &notifyControllerReload},
    {"flip.max_vvel_mps",      ParamType::FLOAT, &flip_max_vvel_mps,      0.2f,   0.05f,   2.0f, &notifyControllerReload},
    {"flip.cooldown_ms",       ParamType::FLOAT, &flip_cooldown_ms,     2000.0f,   0.0f, 10000.0f, &notifyControllerReload},
    {"flip.button_stick_threshold",   ParamType::FLOAT, &flip_button_stick_threshold,   0.5f, 0.1f, 1.0f, nullptr},
    {"flip.button_default_direction", ParamType::INT,   &flip_button_default_direction, 1.0f, 0.0f, 3.0f, nullptr},
    {"flip.button_wait_ms",           ParamType::FLOAT, &flip_button_wait_ms,        1000.0f, 0.0f, 5000.0f, nullptr},

    // ESKF process noise
    {"eskf.process.gyro_noise",  ParamType::FLOAT, &eskf_gyro_noise,  0.009655f, 0.001f, 1.0f,  &notifyEstimatorReload},
    {"eskf.process.accel_noise", ParamType::FLOAT, &eskf_accel_noise, 0.3f,      0.01f,  10.0f, &notifyEstimatorReload},
    {"eskf.process.gyro_bias",   ParamType::FLOAT, &eskf_gyro_bias,   0.000013f, 1e-7f,  0.01f, &notifyEstimatorReload},
    {"eskf.process.accel_bias",  ParamType::FLOAT, &eskf_accel_bias,  0.0001f,   1e-7f,  0.01f, &notifyEstimatorReload},
    // Min is 0 so eskf.bias.gyro_dev_max=0 FREEZES the gyro bias at the boot
    // still-calibration nominal (no in-flight ESKF update reaches the rate loop) — a
    // diagnostic toggle. Use 0.03 for normal random-walk tracking.
    // 最小が0なので、=0 で起動静止校正値にジャイロバイアスを凍結（飛行中ESKF更新を
    // レートループへ反映しない）。診断用トグル。通常は0.03で使う。
    {"eskf.bias.gyro_dev_max",   ParamType::FLOAT, &eskf_bg_dev_max,  0.03f,     0.0f, 1.0f,  &notifyEstimatorReload},

    // Front ToF histogram merge, read at boot only (reboot to apply) / 前方 ToF の併合。起動時だけ読む（再起動で有効）
    {"tof.front.hist_merge", ParamType::INT, &tof_front_hist_merge, 0.0f, 0.0f, 1.0f, nullptr},

    // ESKF observation noise
    {"eskf.obs.tof_noise",       ParamType::FLOAT, &eskf_tof_noise,     0.01f, 0.001f, 1.0f,  &notifyEstimatorReload},
    {"eskf.obs.flow_noise",      ParamType::FLOAT, &eskf_flow_noise,    0.30f, 0.01f,  5.0f,  &notifyEstimatorReload},
    {"eskf.obs.baro_noise",      ParamType::FLOAT, &eskf_baro_noise,    0.1f,  0.01f,  5.0f,  &notifyEstimatorReload},
    {"eskf.obs.mag_noise",       ParamType::FLOAT, &eskf_mag_noise,     1.0f,  0.01f,  10.0f, &notifyEstimatorReload},
    {"eskf.obs.accel_att_noise", ParamType::FLOAT, &eskf_accel_att,     1.2f,  0.001f, 2.0f,  &notifyEstimatorReload},
    {"eskf.obs.accel_att_lpf",   ParamType::FLOAT, &eskf_accel_att_lpf, 30.0f, 0.0f,   200.0f,&notifyEstimatorReload},

    // ESKF sensor enable
    {"eskf.use_tof",  ParamType::BOOL, &eskf_use_tof,  1.0f, 0.0f, 1.0f, &notifyEstimatorReload},
    {"eskf.use_flow", ParamType::BOOL, &eskf_use_flow, 1.0f, 0.0f, 1.0f, &notifyEstimatorReload},
    {"eskf.use_baro", ParamType::BOOL, &eskf_use_baro, 0.0f, 0.0f, 1.0f, &notifyEstimatorReload},
    {"eskf.use_mag",  ParamType::BOOL, &eskf_use_mag,  0.0f, 0.0f, 1.0f, &notifyEstimatorReload},
#if CONFIG_SF_ENABLE_UWB
    // UWB position aiding (docs/plans/uwb-positioning.md): switch, observation noise [m], distance gate [m] and
    // the largest correction of one fix [m].
    // UWB 位置補正（docs/plans/uwb-positioning.md）: スイッチ、観測ノイズ [m]、距離の判定しきい値 [m]、
    // 測位値 1 つで直す量の上限 [m]。
    {"eskf.use_uwb",         ParamType::BOOL,  &eskf_use_uwb,      0.0f,  0.0f,   1.0f, &notifyEstimatorReload},
    {"eskf.obs.uwb_noise",   ParamType::FLOAT, &eskf_uwb_noise,    0.10f, 0.01f,  5.0f, &notifyEstimatorReload},
    {"eskf.gate.uwb_innov",  ParamType::FLOAT, &eskf_uwb_innov,    0.5f,  0.05f,  5.0f, &notifyEstimatorReload},
    {"eskf.gate.uwb_step",   ParamType::FLOAT, &eskf_uwb_max_step, 0.02f, 0.001f, 0.5f, &notifyEstimatorReload},

    // UWB anchors (UwbTask, read at boot only): how many, then for each its radio address, its place in the room [m]
    // and the length subtracted from its distance [m]; and the room height z of the UWB antenna while the craft is on
    // the floor [m], to which the estimated altitude is added in flight.
    // UWB アンカー（UwbTask。起動時だけ読む）: 台数、続いて 1 台ごとに無線のアドレス、部屋の中の位置 [m]、距離から引く
    // 長さ [m]。最後は、機体が床にあるときの UWB のアンテナの部屋での高さ z [m]。飛行中はこれに推定高度を足す。
    {"uwb.anchor.count",     ParamType::INT,   &uwb_anchor_count,  0.0f,  0.0f,   static_cast<float>(kUwbMaxAnchors), nullptr},
#define SF_UWB_ANCHOR_ROWS(name, index, address) \
    {name ".addr",  ParamType::INT,   &uwb_anchor_address[index],     address, 1.0f, 65534.0f, nullptr}, \
    {name ".x",     ParamType::FLOAT, &uwb_anchor_position[index][0], 0.0f, -30.0f, 30.0f, nullptr}, \
    {name ".y",     ParamType::FLOAT, &uwb_anchor_position[index][1], 0.0f, -30.0f, 30.0f, nullptr}, \
    {name ".z",     ParamType::FLOAT, &uwb_anchor_position[index][2], 0.0f, -30.0f, 30.0f, nullptr}, \
    {name ".delay", ParamType::FLOAT, &uwb_anchor_delay[index],       0.0f,  -5.0f,  5.0f, nullptr},
    SF_UWB_ANCHOR_ROWS("uwb.anchor1", 0, 2.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor2", 1, 3.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor3", 2, 4.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor4", 3, 5.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor5", 4, 6.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor6", 5, 7.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor7", 6, 8.0f)
    SF_UWB_ANCHOR_ROWS("uwb.anchor8", 7, 9.0f)
#undef SF_UWB_ANCHOR_ROWS
    {"uwb.fixed_height",     ParamType::FLOAT, &uwb_fixed_height,  0.0f, -30.0f,  30.0f, nullptr},
#endif

    // ESKF gates
    {"eskf.gate.mahalanobis", ParamType::FLOAT, &eskf_mahalanobis, 15.0f, 1.0f,  100.0f, &notifyEstimatorReload},
    // The name changed from "eskf.gate.tof_innov" (default 0.5 m) when the default became 0.15 m: the NVS key is
    // "p" + FNV-1a hash of the NAME, so a 0.5 saved under the old name is never loaded (the old key is just ignored).
    // Without the rename a saved 0.5 would silently keep the old, too wide test (see detailed_design.md §3 note 12).
    // 既定値を 0.5 m から 0.15 m に変えたときに名前を "eskf.gate.tof_innov" から変えた。NVS のキーは
    // "p" + 名前の FNV-1a ハッシュなので、旧名で保存された 0.5 は読み込まれない（旧キーは無視されるだけ）。
    // 改名しないと、保存済みの 0.5 が広すぎる旧い判定を黙って保ち続ける（detailed_design.md §3 注 12 を参照）。
    {"eskf.gate.tof_abs_innov", ParamType::FLOAT, &eskf_tof_innov,   0.15f,  0.01f, 5.0f,   &notifyEstimatorReload},
    {"eskf.gate.baro_innov",  ParamType::FLOAT, &eskf_baro_innov,  0.5f,  0.01f, 5.0f,   &notifyEstimatorReload},
    {"eskf.gate.flow_clamp",  ParamType::FLOAT, &eskf_flow_clamp,  0.3f,  0.01f, 5.0f,   &notifyEstimatorReload},
    {"eskf.gate.flow_squal",  ParamType::INT,   &eskf_flow_squal,  10.0f, 0.0f,  255.0f, &notifyEstimatorReload},

    // ESKF accel-attitude (SSOT — proven firmware/vehicle values)
    {"eskf.att.k_adaptive",   ParamType::FLOAT, &eskf_att_k_adaptive, 10.0f, 0.0f,  100.0f, &notifyEstimatorReload},
    {"eskf.att.chi2_gate",    ParamType::FLOAT, &eskf_att_chi2_gate,  7.81f, 0.0f,  100.0f, &notifyEstimatorReload},
    {"eskf.att.corr_clamp",   ParamType::FLOAT, &eskf_att_corr_clamp, 0.05f, 0.001f, 1.0f,  &notifyEstimatorReload},

    // ESKF acceleration-compensated accel-attitude (POS_HOLD; α-β flow-acceleration tracker)
    {"eskf.accel_comp.enable", ParamType::BOOL,  &eskf_accel_comp_enable, 1.0f,  0.0f,  1.0f,  &notifyEstimatorReload},
    {"eskf.accel_comp.alpha",  ParamType::FLOAT, &eskf_accel_comp_alpha,  0.2f,  0.01f, 1.0f,  &notifyEstimatorReload},
    {"eskf.accel_comp.beta",   ParamType::FLOAT, &eskf_accel_comp_beta,   0.02f, 0.0f,  1.0f,  &notifyEstimatorReload},
    {"eskf.accel_comp.max",    ParamType::FLOAT, &eskf_accel_comp_max,    5.0f,  0.5f,  20.0f, &notifyEstimatorReload},

    // Safety
    {"safety.impact.accel_g",  ParamType::FLOAT, &safety_accel_g,     3.0f,   1.0f,   10.0f,   nullptr},
    {"safety.impact.gyro_dps", ParamType::FLOAT, &safety_gyro_dps,    800.0f, 100.0f, 2000.0f, nullptr},
    {"safety.comm.timeout_ms", ParamType::FLOAT, &safety_comm_timeout, 500.0f, 100.0f, 5000.0f, nullptr},
    {"safety.battery.low_v",      ParamType::FLOAT, &safety_low_v,       3.4f,   2.8f,   4.2f,    nullptr},
    {"safety.battery.critical_v", ParamType::FLOAT, &safety_critical_v,  3.0f,   2.5f,   3.5f,    nullptr},
    {"safety.battery.usb_v",      ParamType::FLOAT, &safety_usb_v,       3.3f,   2.5f,   3.5f,    nullptr},
    // Tilt consistency monitor — PROVISIONAL defaults (see param_vars comment). Read at boot.
    // 傾き整合モニタ — 暫定の既定値（param_vars のコメント参照）。起動時に読む。
    {"safety.tilt_check.max_deg",   ParamType::FLOAT, &safety_tilt_max_deg,   10.0f, 3.0f,  45.0f, nullptr},
    {"safety.tilt_check.persist_s", ParamType::FLOAT, &safety_tilt_persist_s, 0.5f,  0.1f,  5.0f,  nullptr},
    {"safety.tilt_check.lpf_s",     ParamType::FLOAT, &safety_tilt_lpf_s,     1.0f,  0.1f,  5.0f,  nullptr},
    // Impact threshold [G] of the touchdown while the downward ToF is silent (blind landing, CANDIDATE):
    // the touchdown is an impact above this, then stillness (blind_touchdown.hpp). At 10 G (max) no impact
    // is ever seen, so the blind landing ends by its time limit — used by the tof_silent_hover_timed scenario.
    // ToF 出力停止中の接地（ToF なしの着陸）の衝撃の閾値 [G]（候補値）: 接地は、これを超える衝撃のあとの静止
    // （blind_touchdown.hpp）。最大の 10 G にすると衝撃を見ないので、ToF なしの着陸は時間切れで終わる —
    // tof_silent_hover_timed シナリオが使う。
    {"safety.blind_touchdown.accel_g", ParamType::FLOAT, &safety_blind_touchdown_g, limits::kBlindTouchdownAccelG, 1.05f, 10.0f, &notifyEstimatorAndControllerReload},
    // Time [s] the floor must hold the craft up for the second touchdown path (thrust below 0.7 x the support thrust and |accel| near 1 g, no impact
    // needed). 100 s (max) switches the path off: with 10 G above too, the descent without a ToF ends only by its time limit (tof_silent_hover_timed).
    // 2 つ目の接地経路（推力が支持推力の 0.7 倍未満で |加速度| が 1 g の近く。衝撃は不要）で、床が機体を支えていなければならない時間 [s]。
    // 最大の 100 s でこの経路は働かない: 上の 10 G と合わせると、ToF なしの降下は時間切れでしか終わらない（tof_silent_hover_timed）。
    {"safety.blind_touchdown.floor_s", ParamType::FLOAT, &safety_blind_floor_s, limits::kBlindFloorS, 0.1f, 100.0f, &notifyEstimatorAndControllerReload},
    // Blind descent (ToF silent): target speed [m/s, down], P gain [1/(m/s), x hover thrust], integral
    // time [s] of the velocity loop (CANDIDATES; SILS sweeps them by parameter).
    // ToF なしの降下: 速度ループの目標速度 [m/s、下向き]・P ゲイン [1/(m/s)、hover 推力に対する割合]・積分時間 [s]
    // （候補値。SILS が掃引する）。
    {"safety.blind_descent.rate_mps", ParamType::FLOAT, &safety_blind_descent_rate, limits::kBlindDescentRateMps, 0.1f, 1.5f, &notifyControllerReload},
    {"safety.blind_descent.kp",       ParamType::FLOAT, &safety_blind_descent_kp,   limits::kBlindDescentKp,      0.1f, 5.0f, &notifyControllerReload},
    {"safety.vvel.settle_s",          ParamType::FLOAT, &safety_vvel_settle,        limits::kVerticalVelocityHandoffSettleS, 0.0f, 5.0f, &notifyControllerReload},
    {"safety.vvel.tau_s",             ParamType::FLOAT, &safety_vvel_tau,           limits::kVerticalVelocityEskfTauS, 0.2f, 20.0f, &notifyControllerReload},
    {"safety.blind_descent.ti_s",     ParamType::FLOAT, &safety_blind_descent_ti,   limits::kBlindDescentTiS,     0.2f, 20.0f, &notifyControllerReload},
    // Thrust ceiling / support thrust of the descent without a ToF, and how long the PI trusts the velocity estimate [s] (CANDIDATES;
    // SILS sweeps them. The upper bound kNoTofThrustCapRatioMax is below 1 so that the ceiling stays below the weight and the craft cannot climb).
    // ToF なしの降下の「推力の上限 ÷ 支持推力」と、PI が速度推定を信用する時間 [s]（候補値。SILS が掃引する。
    // 上限の kNoTofThrustCapRatioMax は 1 未満で、上限が重さを下回り機体が上昇できないことを保つ）。
    {"safety.blind_descent.cap_ratio", ParamType::FLOAT, &safety_blind_cap_ratio,   limits::kNoTofThrustCapRatio, 0.3f, limits::kNoTofThrustCapRatioMax, &notifyControllerReload},
    {"safety.vvel.trust_s",           ParamType::FLOAT, &safety_vvel_trust,         limits::kVerticalVelocityTrustS, 0.0f, 120.0f, &notifyControllerReload},

    // Calibration — boot gyro/accel bias calibration on/off
    {"calibration.enable",     ParamType::BOOL,  &calibration_enable, 1.0f,   0.0f,   1.0f,    nullptr},
};

static constexpr int TABLE_SIZE = sizeof(table) / sizeof(table[0]);
static const char* NVS_NAMESPACE = "sf_params";

// =============================================================================
// NVS key derivation
// NVS キー導出
//
// NVS limits key names to 15 characters; 31 of the 54 parameter names exceed
// that (e.g. "eskf.process.accel_noise" = 24), so storing under the raw name
// fails with ESP_ERR_NVS_KEY_TOO_LONG. We derive a fixed-length 9-character
// key "p" + 8-hex FNV-1a hash of the name. Hash keys are stable across table
// reordering (unlike index-based keys, which would silently load the wrong
// value after an insertion). init() verifies there are no hash collisions.
// NVS のキー名は15文字まで。54個中31個のパラメータ名がこれを超え（例:
// "eskf.process.accel_noise" は24文字）、生の名前では ESP_ERR_NVS_KEY_TOO_LONG で
// 保存に失敗する。そこで名前の FNV-1a ハッシュから固定長9文字のキー
// "p"+16進8桁 を導出する。ハッシュキーはテーブルの並べ替えに不変（インデックス
// ベースだと行挿入後に黙って別の値を読んでしまう）。init() で衝突がないことを検証。
// =============================================================================

static uint32_t fnv1aHash(const char* s)
{
    uint32_t hash = 2166136261u;            // FNV offset basis
    while (*s) {
        hash ^= static_cast<uint8_t>(*s++);
        hash *= 16777619u;                  // FNV prime
    }
    return hash;
}

static void nvsKeyFor(const char* name, char out[16])
{
    snprintf(out, 16, "p%08lx",
             static_cast<unsigned long>(fnv1aHash(name)));
}

// =============================================================================
// Find parameter by name
// 名前でパラメータを検索する
// =============================================================================

static const ParamEntry* find(const char* name)
{
    for (int i = 0; i < TABLE_SIZE; i++) {
        if (strcmp(table[i].name, name) == 0) {
            return &table[i];
        }
    }
    return nullptr;
}

// =============================================================================
// Public API Implementation
// 公開API実装
// =============================================================================

/// Log one warning when the yaw-rate derivative time left in NVS is not 0. The default became 0
/// on 2026-11-22 but a saved 0.01 is not migrated; with it the yaw torque can oscillate at 200 Hz.
/// The value is NOT rewritten (the user may have set it on purpose). Called once, from init().
/// NVS に残ったヨー角速度の微分時間が 0 でないとき、警告を 1 行ログに出す。既定値は 2026-11-22 に
/// 0 になったが、保存済みの 0.01 は移行されず、その値ではヨーのトルクが 200 Hz で振動しうる。
/// 値は書き換えない（利用者が意図して設定した可能性がある）。init() から 1 回だけ呼ぶ。
///
/// @design detailed_design.md §4 — Yaw rate PID: why it has no derivative  [OK]
static void warnIfYawRateDerivativeSaved()
{
    float yaw_rate_td_s = 0.0f;
    if (!get_float("rate.yaw.td", yaw_rate_td_s)) return;
    if (!needsYawRateDerivativeNotice(yaw_rate_td_s)) return;

    ESP_LOGW(TAG, "rate.yaw.td = %.4f s (default is 0): the yaw torque may oscillate at 200 Hz. "
                  "Fix: 'param set rate.yaw.td 0' then 'param save'",
             static_cast<double>(yaw_rate_td_s));
}

/// Log one warning when a saved altitude gain still equals its pre-2026-11-23 default. The defaults changed
/// (0.45 / 0.1 / 2.5 to 0.85 / 0.12 / 2.0, the counterpart of the merge-off downward ToF) but a saved value is not
/// migrated, and the on-board learning saves ALL parameters when a landing ends on the ground. The values are NOT rewritten.
/// Called once, from init(). Silent on a craft whose NVS holds the new values or nothing.
/// 保存済みの高さのゲインが 2026-11-23 より前の既定値のままのとき、警告を 1 行ログに出す。既定値は変わった
/// （0.45 / 0.1 / 2.5 → 0.85 / 0.12 / 2.0。併合なしの下向き ToF と対）が、保存値は移行されず、オンボード学習は
/// 着陸が地上で終わったときに全パラメータを保存する。値は書き換えない。init() から 1 回だけ呼ぶ。新しい値が保存されている
/// 機体、何も保存されていない機体では何も出さない。
///
/// @design detailed_design.md §4 — Altitude control gains (counterpart of the merge-off ToF)  [OK]
static void warnIfAltitudeGainsSuperseded()
{
    float alt_kp = 0.0f;
    float vel_kp = 0.0f;
    float vel_ti_hover_s = 0.0f;
    if (!get_float("altitude.alt.kp", alt_kp)) return;
    if (!get_float("altitude.vel.kp", vel_kp)) return;
    if (!get_float("altitude.vel.ti_hover", vel_ti_hover_s)) return;
    if (!needsAltitudeGainNotice(alt_kp, vel_kp, vel_ti_hover_s)) return;

    ESP_LOGW(TAG, "altitude gains alt.kp=%.3f vel.kp=%.3f vel.ti_hover=%.2f s include an old default "
                  "(0.45 / 0.1 / 2.5); the defaults are now 0.85 / 0.12 / 2.0 (for the merge-off ToF). "
                  "Fix: 'param set altitude.alt.kp 0.85', 'param set altitude.vel.kp 0.12', "
                  "'param set altitude.vel.ti_hover 2.0', then 'param save'",
             static_cast<double>(alt_kp), static_cast<double>(vel_kp), static_cast<double>(vel_ti_hover_s));
}

void init()
{
    // One-time NVS-key collision check: two names hashing to the same key would
    // silently alias their stored values. With ~100 names on a 32-bit hash the
    // probability is ~1e-6, but verify anyway — this is the kind of failure that
    // is invisible until a parameter "mysteriously" loads someone else's value.
    // NVS キー衝突の一回限り検査: 2つの名前が同じキーにハッシュされると保存値が
    // 黙って混線する。約100名×32bitハッシュで確率は ~1e-6 だが念のため検証 — これは
    // パラメータが「謎に」他人の値を読むまで見えない種類の故障。
    for (int i = 0; i < TABLE_SIZE; i++) {
        for (int j = i + 1; j < TABLE_SIZE; j++) {
            if (fnv1aHash(table[i].name) == fnv1aHash(table[j].name)) {
                ESP_LOGE(TAG, "NVS key collision: '%s' vs '%s' — rename one!",
                         table[i].name, table[j].name);
            }
        }
    }

    load();
    warnIfYawRateDerivativeSaved();
    warnIfAltitudeGainsSuperseded();
    ESP_LOGI(TAG, "Parameter system initialized (%d params)", TABLE_SIZE);
}

bool get_float(const char* name, float& out)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::FLOAT) return false;
    out = *static_cast<float*>(e->value_ptr);
    return true;
}

bool get_bool(const char* name, bool& out)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::BOOL) return false;
    out = *static_cast<bool*>(e->value_ptr);
    return true;
}

bool get_int(const char* name, int32_t& out)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::INT) return false;
    out = *static_cast<int32_t*>(e->value_ptr);
    return true;
}

bool set_float(const char* name, float value)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::FLOAT) {
        ESP_LOGW(TAG, "set_float: '%s' not found", name);
        return false;
    }

    // Validate range (a NaN or an infinity is refused)
    // 範囲を検証（NaN・無限大は拒否する）
    if (!isFloatInRange(value, e->min_val, e->max_val)) {
        ESP_LOGW(TAG, "set_float: '%s' = %f out of range [%f, %f]",
                 name, value, e->min_val, e->max_val);
        return false;
    }

    *static_cast<float*>(e->value_ptr) = value;
    ESP_LOGI(TAG, "set: %s = %f", name, value);

    // Call callback if registered
    // コールバックが登録されていれば呼ぶ
    if (e->callback) {
        e->callback();
    }

    return true;
}

bool set_bool(const char* name, bool value)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::BOOL) return false;

    *static_cast<bool*>(e->value_ptr) = value;
    ESP_LOGI(TAG, "set: %s = %s", name, value ? "true" : "false");

    if (e->callback) {
        e->callback();
    }
    return true;
}

bool set_int(const char* name, int32_t value)
{
    const ParamEntry* e = find(name);
    if (!e || e->type != ParamType::INT) return false;

    if (value < static_cast<int32_t>(e->min_val) ||
        value > static_cast<int32_t>(e->max_val)) {
        ESP_LOGW(TAG, "set_int: '%s' = %ld out of range", name, (long)value);
        return false;
    }

    *static_cast<int32_t*>(e->value_ptr) = value;
    ESP_LOGI(TAG, "set: %s = %ld", name, (long)value);

    if (e->callback) {
        e->callback();
    }
    return true;
}

// Write a single entry's current RAM value into an already-open NVS handle,
// under its hashed key. Shared by save() (all entries) and save_one()
// (single entry) so the type-dispatch logic lives in one place.
// 開いている NVS ハンドルへ、1エントリの現在の RAM 値をハッシュキーで書き込む。
// save()（全件）と save_one()（1件）で共用し、型分岐ロジックを一箇所にまとめる。
static esp_err_t saveEntryToNvs(nvs_handle_t handle, const ParamEntry& e)
{
    char key[16];
    nvsKeyFor(e.name, key);

    if (e.type == ParamType::FLOAT) {
        float val = *static_cast<float*>(e.value_ptr);
        // Store float as uint32_t bit pattern
        // floatをuint32_tビットパターンとして保存
        uint32_t raw;
        memcpy(&raw, &val, sizeof(float));
        return nvs_set_u32(handle, key, raw);
    } else if (e.type == ParamType::BOOL) {
        bool val = *static_cast<bool*>(e.value_ptr);
        return nvs_set_u8(handle, key, val ? 1 : 0);
    } else if (e.type == ParamType::INT) {
        return nvs_set_i32(handle, key, *static_cast<int32_t*>(e.value_ptr));
    }
    return ESP_ERR_INVALID_ARG;
}

void save()
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return;
    }

    int saved = 0;
    int failed = 0;
    for (int i = 0; i < TABLE_SIZE; i++) {
        const ParamEntry& e = table[i];
        esp_err_t set_err = saveEntryToNvs(handle, e);

        // Count failures instead of silently claiming success: an ignored
        // nvs_set_* error would log a bogus "Saved N parameters".
        // 失敗を数える（黙って成功を装わない）: nvs_set_* のエラーを無視すると
        // 偽の「Saved N parameters」を出してしまう。
        if (set_err == ESP_OK) {
            saved++;
        } else {
            failed++;
            ESP_LOGE(TAG, "save: '%s' failed: %s", e.name, esp_err_to_name(set_err));
        }
    }

    esp_err_t commit_err = nvs_commit(handle);
    nvs_close(handle);
    if (commit_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS commit failed: %s", esp_err_to_name(commit_err));
    } else if (failed > 0) {
        ESP_LOGW(TAG, "Saved %d parameters to NVS (%d FAILED)", saved, failed);
    } else {
        ESP_LOGI(TAG, "Saved %d parameters to NVS", saved);
    }
}

bool has_saved(const char* name)
{
    // Return true if this parameter has a value saved in NVS.
    // このパラメータが NVS に保存済みなら true を返す。
    const ParamEntry* e = find(name);
    if (!e) return false;

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        // Namespace not created yet — nothing has ever been saved.
        // namespace が未作成 — まだ何も保存されていない。
        return false;
    }

    char key[16];
    nvsKeyFor(e->name, key);
    bool found = (nvs_find_key(handle, key, nullptr) == ESP_OK);
    nvs_close(handle);
    return found;
}

bool save_one(const char* name)
{
    // Save ONLY this parameter to NVS (unlike save(), which writes all).
    // このパラメータ1件だけを NVS へ保存する（save() は全件書くのと対照）。
    const ParamEntry* e = find(name);
    if (!e) {
        ESP_LOGW(TAG, "save_one: '%s' not found", name);
        return false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return false;
    }

    esp_err_t set_err = saveEntryToNvs(handle, *e);
    esp_err_t commit_err = ESP_OK;
    if (set_err == ESP_OK) {
        commit_err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (set_err != ESP_OK) {
        ESP_LOGE(TAG, "save_one: '%s' failed: %s", name, esp_err_to_name(set_err));
        return false;
    }
    if (commit_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS commit failed: %s", esp_err_to_name(commit_err));
        return false;
    }
    return true;
}

void load()
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        // NVS not initialized or no data — use defaults
        // NVS未初期化またはデータなし — デフォルトを使用
        ESP_LOGI(TAG, "No saved parameters, using defaults");
        return;
    }

    int loaded = 0;
    for (int i = 0; i < TABLE_SIZE; i++) {
        const ParamEntry& e = table[i];
        char key[16];
        nvsKeyFor(e.name, key);

        if (e.type == ParamType::FLOAT) {
            uint32_t raw;
            if (nvs_get_u32(handle, key, &raw) == ESP_OK) {
                float val;
                memcpy(&val, &raw, sizeof(float));
                // Validate range before applying (a NaN or an infinity is refused)
                // 適用前に範囲を検証（NaN・無限大は拒否する）
                if (isFloatInRange(val, e.min_val, e.max_val)) {
                    *static_cast<float*>(e.value_ptr) = val;
                    loaded++;
                }
            }
        } else if (e.type == ParamType::BOOL) {
            uint8_t raw;
            if (nvs_get_u8(handle, key, &raw) == ESP_OK) {
                *static_cast<bool*>(e.value_ptr) = (raw != 0);
                loaded++;
            }
        } else if (e.type == ParamType::INT) {
            int32_t raw;
            if (nvs_get_i32(handle, key, &raw) == ESP_OK) {
                if (raw >= static_cast<int32_t>(e.min_val) &&
                    raw <= static_cast<int32_t>(e.max_val)) {
                    *static_cast<int32_t*>(e.value_ptr) = raw;
                    loaded++;
                }
            }
        }
    }

    nvs_close(handle);
    ESP_LOGI(TAG, "Loaded %d parameters from NVS", loaded);
}

void reset_all()
{
    for (int i = 0; i < TABLE_SIZE; i++) {
        const ParamEntry& e = table[i];
        if (e.type == ParamType::FLOAT) {
            *static_cast<float*>(e.value_ptr) = e.default_val;
        } else if (e.type == ParamType::BOOL) {
            *static_cast<bool*>(e.value_ptr) = (e.default_val != 0.0f);
        } else if (e.type == ParamType::INT) {
            *static_cast<int32_t*>(e.value_ptr) = static_cast<int32_t>(e.default_val);
        }
    }

    // Fire each DISTINCT change callback once so the owning tasks re-read the
    // restored defaults live (same path as `param set`). Firing per-row would
    // flood the small command queues with dozens of identical ReloadParams verbs.
    // 「異なる」変更コールバックを1回ずつ呼び出し、所有タスクに復元後の既定値を
    // ライブで読み直させる（`param set` と同じ経路）。行ごとに呼び出すと小さな
    // コマンドキューが同一の ReloadParams で溢れる。
    for (int i = 0; i < TABLE_SIZE; i++) {
        if (table[i].callback == nullptr) continue;
        bool seen = false;
        for (int j = 0; j < i; j++) {
            if (table[j].callback == table[i].callback) { seen = true; break; }
        }
        if (!seen) table[i].callback();
    }

    ESP_LOGI(TAG, "All %d parameters reset to defaults", TABLE_SIZE);
}

void list()
{
    ESP_LOGI(TAG, "=== Parameters (%d) ===", TABLE_SIZE);
    for (int i = 0; i < TABLE_SIZE; i++) {
        const ParamEntry& e = table[i];
        if (e.type == ParamType::FLOAT) {
            ESP_LOGI(TAG, "  %-30s = %f  [%f, %f]",
                     e.name, *static_cast<float*>(e.value_ptr),
                     e.min_val, e.max_val);
        } else if (e.type == ParamType::BOOL) {
            ESP_LOGI(TAG, "  %-30s = %s",
                     e.name, *static_cast<bool*>(e.value_ptr) ? "true" : "false");
        } else if (e.type == ParamType::INT) {
            ESP_LOGI(TAG, "  %-30s = %ld  [%ld, %ld]",
                     e.name, (long)*static_cast<int32_t*>(e.value_ptr),
                     (long)e.min_val, (long)e.max_val);
        }
    }
}

int count()
{
    return TABLE_SIZE;
}

const ParamEntry* entry(int index)
{
    if (index < 0 || index >= TABLE_SIZE) return nullptr;
    return &table[index];
}

}  // namespace params
}  // namespace sf
