/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file actuator.cpp
 * @brief Mixer and motor output implementation
 *        ミキサー＋モーター出力の実装
 *
 * Subscribes to `control_output` topic, applies an X-quad mixer, clamps
 * the resulting duties, publishes them to `actuator_motor` for telemetry,
 * and finally writes them to the LEDC PWM motor driver.
 *
 * `control_output` トピックを購読し、X-quad ミキサーを適用、duty をクランプ、
 * テレメトリ用に `actuator_motor` トピックへ発行し、最後に LEDC PWM モーター
 * ドライバへ書き込む。
 *
 * @design architecture.md §5 — Actuator subsystem                       [OK]
 * @design detailed_design.md §5 — X-quad mixer                          [OK]
 * @design coding_and_education.md §2 — Bilingual comments               [OK]
 */

#include <cmath>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "actuator.hpp"
#include "topics.hpp"
#include "motor_hw.hpp"   // sf::hw motor PWM numerics — SSOT shared with sf_board (M-5)
#include "motor_driver.hpp"
#include "esp_log.h"
#include "esp_timer.h"   // applyTestDuties timestamp

static const char* TAG = "actuator";

namespace sf {

// =============================================================================
// Motor hardware constants (GPIO + PWM)
//
// These currently mirror main/config.hpp because config.hpp lives under main/,
// which DEPENDS ON this component — so sf_actuator cannot include it without a
// circular dependency. Phase 4 (HW ownership, R1/R2) resolves this for real by
// moving the LEDC timer + motor GPIOs into sf_board (the BSP), which both this
// component and the motor HAL then borrow. Until then, keep these in sync with
// config.hpp.
//
// モータ HW 定数（GPIO + PWM）。config.hpp は main/ にあり本コンポーネントに依存するため、
// 循環依存になり include できない（その値をミラーしている理由）。Phase 4（HW 所有・R1/R2）で
// LEDC タイマーとモータ GPIO を sf_board（BSP）へ移し、本コンポーネントとモータ HAL が借りる
// 形で本質的に解消する。それまでは config.hpp と同期させること。
// =============================================================================

// Motor GPIOs (X-quad: M1=FR, M2=RR, M3=RL, M4=FL)
// モーター GPIO（X-quad: M1=FR, M2=RR, M3=RL, M4=FL）
static constexpr int GPIO_MOTOR_M1 = 42;  // FR, CCW
static constexpr int GPIO_MOTOR_M2 = 41;  // RR, CW
static constexpr int GPIO_MOTOR_M3 = 10;  // RL, CCW
static constexpr int GPIO_MOTOR_M4 = 5;   // FL, CW

// LEDC PWM settings — sourced from the shared SSOT (sf::hw, motor_hw.hpp) so the
// duty resolution fed to the motor HAL can never diverge from the LEDC timer
// resolution sf_board configures (M-5). Do NOT redefine these literally here.
// LEDC PWM 設定 — 共有 SSOT (sf::hw, motor_hw.hpp) から取得。モータ HAL に渡す
// duty 分解能が sf_board の構成するタイマ分解能と乖離し得ないようにする (M-5)。
// ここで数値を再定義しないこと。
static constexpr int MOTOR_PWM_FREQ_HZ        = sf::hw::kMotorPwmFreqHz;
static constexpr int MOTOR_PWM_RESOLUTION_BIT = sf::hw::kMotorPwmResolutionBit;

// Duty range — final clamp before writing to PWM
// duty 範囲 — PWM 書き込み前の最終クランプ値
static constexpr float MIN_DUTY = 0.0f;
static constexpr float MAX_DUTY = 1.0f;

// X-quad geometry + motor curve for the B^-1 control allocation. Mirrors the
// flight-proven legacy `vehicle/` allocator (control_allocation.hpp) and the
// documented motor model (docs/architecture/stampfly-parameters.md §3). The
// control inputs are PHYSICAL — thrust [N] and torques [Nm] — and the mixer
// inverts the allocation, then converts each motor thrust to a PWM duty through
// the motor curve (the exact inverse of the SILS plant's duty→thrust).
// X-quad 幾何＋モータ曲線（B^-1 制御配分用）。飛行実績のあるレガシー配分器と文書の
// モータモデルに準拠。制御入力は物理量（推力 [N]・トルク [Nm]）で、ミキサーは配分を
// 逆算し各モータ推力をモータ曲線で PWM duty に変換する（SILS プラントの duty→推力 の逆）。
static constexpr float ARM_D    = 0.023f;    // moment arm (x/y offset) [m]
// Torque/thrust ratio κ = Cq/Ct. Cq=4.10e-11 is coast-down MEASURED
// 2026-07-15 (open-circuit, confirmed by the user's own measurement --
// SSOT control/models/stampfly_physical.yaml measured_2026_07.Cq). Ct is a
// PROVISIONAL value as of 2026-08-03 (see below) -- the 2026-07-15
// thrust-stand Ct was retracted for lack of a valid simultaneous
// voltage/RPM/thrust measurement on the new propeller. κ = Cq/Ct = 4.10e-3
// (was 9.71e-3 before 2026-07-17, then 6.12e-3 from 2026-07-17 through
// 2026-08-02 while Ct was the now-retracted thrust-stand value). The
// 2026-07-17 fix (9.71e-3 -> 6.12e-3) corrected a mixer under-drive: at the
// old κ, τψ/κ delivered only 0.63× the commanded yaw torque. The 2026-08-03
// change (6.12e-3 -> 4.10e-3) is a PURE RESCALE tied to the Ct retraction
// above, not a new physical finding -- rate.yaw.kp and rate.yaw.max_torque
// were rescaled by the same ratio (params.cpp) so the physical yaw-torque
// output is UNCHANGED (closed-loop behavior identity), following the same
// pattern as the 2026-07-17 rescale.
// トルク/推力比 κ = Cq/Ct。Cq=4.10e-11 はコーストダウン法による 2026-07-15
// 実測（開回路、ユーザー自身の計測で信頼確定 — 正典
// control/models/stampfly_physical.yaml measured_2026_07.Cq）。Ct は
// 2026-08-03 時点で暫定値（下記参照）——2026-07-15 の thrust stand Ct は、
// 新プロペラでの電圧/回転数/推力の有効な同時計測を欠くため撤回。
// κ = Cq/Ct = 4.10e-3（2026-07-17 以前は 9.71e-3、2026-07-17〜2026-08-02は
// 撤回済みthrust stand Ct由来の 6.12e-3）。2026-07-17 の修正（9.71e-3→
// 6.12e-3）はミキサーの過小駆動を是正するもの（旧κではτψ/κが指令ヨー
// トルクの0.63倍しか出せていなかった）。2026-08-03 の変更（6.12e-3→
// 4.10e-3）は上記 Ct 撤回に伴う純粋な再スケールであり新たな物理的知見
// ではない——rate.yaw.kp と rate.yaw.max_torque を同率で再スケール
// （params.cpp）し、物理ヨートルク出力は不変（閉ループ挙動の恒等性）。
// 2026-07-17 の再スケールと同じパターンを踏襲。
static constexpr float KAPPA    = 4.10e-3f;  // torque/thrust ratio Cq/Ct [m], rescaled 2026-08-03 (Cq measured 2026-07-15, Ct provisional)
static constexpr float MOTOR_AM = 6.0368e-8f;  // V = Am·ω² + Bm·ω + Cm
static constexpr float MOTOR_BM = 6.699042e-4f;
static constexpr float MOTOR_CM = 1.53e-2f;
// thrust T = Ct·ω² [N]. PROVISIONAL as of 2026-08-03 (numerically unchanged
// from before: the retracted 2026-07-15 thrust-stand Ct never reached
// firmware, so this literal was and remains the pre-2026-07-15 legacy
// value). Provenance: (1) past same-diameter-propeller measurement,
// (2) theoretical-simulation consistency. Pending a bench V-ω-T
// co-measurement on the current propeller to confirm/replace. SSOT:
// control/models/stampfly_physical.yaml measured_2026_07.Ct.
// 推力 T = Ct·ω² [N]。2026-08-03 時点で暫定値（数値は不変——撤回された
// 2026-07-15 thrust stand Ct はそもそも firmware に反映されていなかった
// ため、この値は2026-07-15以前の旧値のまま）。拠り所: (1) 同径プロペラ
// での過去の確からしい実測、(2) 理論シミュレーションとの整合。現行
// プロペラでのベンチ V-ω-T 同時計測で確定・置換予定。正典:
// control/models/stampfly_physical.yaml measured_2026_07.Ct。
static constexpr float MOTOR_CT = 1.00e-8f;

// Supply voltage used to convert motor curve volts → PWM duty (duty = V/Vbat).
// Uses the LIVE battery voltage from sensor_power so the thrust→duty stage tracks
// the 1S LiPo as it sags under load — REQUIRED on real HW (a fixed assumption would
// under/over-drive the motors as the pack deviates from nominal) and matched in SILS
// by the plant's battery sag model (Model Identity). The floor guards the boot
// window (no PowerData yet → voltage 0) and any implausible reading so thrustToDuty
// never divides by ~0 and blows up the duty.
// モータ曲線の電圧 → PWM duty 変換（duty = V/Vbat）に使う電源電圧。sensor_power の実電圧を
// 使い、負荷で垂下する 1S LiPo に thrust→duty 段を追従させる。実機で必須（固定だとパックが
// 公称からずれると過/不足駆動）。SILS ではプラントの電池電圧低下モデルで一致（Model Identity）。
// 下限ガードは起動窓（PowerData 未発行→電圧0）と異常値を弾き、~0 除算で duty を暴発させない。
static constexpr float V_BATT_NOMINAL = 3.7f;   // 1S LiPo nominal fallback [V]
static constexpr float V_BATT_MIN     = 2.5f;   // below this → treat as invalid [V]

// =============================================================================
// Motor driver instance (file-local singleton)
// モータードライバインスタンス（ファイル内シングルトン）
// =============================================================================

// One MotorDriver shared by Actuator::init/update/disarm. Kept file-local so
// that the public header does not need to depend on the HAL.
// Actuator::init/update/disarm から共有する単一の MotorDriver。
// 公開ヘッダーが HAL に依存しないようファイルローカルに保持。
static stampfly::MotorDriver g_motor;

// -----------------------------------------------------------------------------
// makeMotorConfig — build the HAL Config from local mirror of config.hpp
// makeMotorConfig — config.hpp のローカルミラーから HAL Config を構築
// -----------------------------------------------------------------------------
static stampfly::MotorDriver::Config makeMotorConfig()
{
    // Map M1..M4 GPIOs into the FR/RR/RL/FL slots defined by MotorDriver.
    // MotorDriver で定義された FR/RR/RL/FL スロットに M1..M4 GPIO を対応付ける。
    stampfly::MotorDriver::Config cfg{};
    cfg.gpio[stampfly::MotorDriver::MOTOR_FR] = GPIO_MOTOR_M1;
    cfg.gpio[stampfly::MotorDriver::MOTOR_RR] = GPIO_MOTOR_M2;
    cfg.gpio[stampfly::MotorDriver::MOTOR_RL] = GPIO_MOTOR_M3;
    cfg.gpio[stampfly::MotorDriver::MOTOR_FL] = GPIO_MOTOR_M4;
    cfg.pwm_freq_hz         = MOTOR_PWM_FREQ_HZ;
    cfg.pwm_resolution_bits = MOTOR_PWM_RESOLUTION_BIT;
    // sf_board owns the shared LEDC timer (R1) and configures it in Phase 1, so
    // the motor HAL must not re-configure it — only bind its channels. Set as a
    // plain bool (not via sf_board) because this source is shared with the
    // partial SILS test programs that do not link sf_board.
    // 共有 LEDC タイマは sf_board が所有(R1)し Phase 1 で構成するため、モータ HAL
    // は再構成せずチャンネル紐付けのみ行う。この .cpp は sf_board をリンクしない
    // 部分 SILS 試験と共有のため bool で設定する。
    cfg.skip_timer_init = true;
    return cfg;
}

// -----------------------------------------------------------------------------
// init — initialize actuator subsystem and motor HAL
// 初期化 — アクチュエータサブシステムとモーター HAL を初期化
// -----------------------------------------------------------------------------
void Actuator::init()
{
    // Build PWM config and hand it to the HAL.
    // PWM 設定を構築して HAL へ渡す。
    const auto cfg = makeMotorConfig();
    const esp_err_t err = g_motor.init(cfg);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Actuator initialized (LEDC %d Hz, %d-bit)",
                 cfg.pwm_freq_hz, cfg.pwm_resolution_bits);
        return;
    }

    // Motor HAL is Critical (R4, hardware_init.md §5): no PWM means no thrust.
    // Do not return and let control_task run a dead motor path — halt loudly
    // (no esp_restart, so the cause stays observable; LED pattern is Phase 6).
    // モータ HAL は Critical (R4, §5): PWM 不能＝推力ゼロ。control_task に機能しない
    // モータ経路を回させず大きく停止する (esp_restart せず原因を保つ。LED は Phase 6)。
    ESP_LOGE(TAG, "CRITICAL: Motor HAL init failed: %s — vehicle cannot fly. Halting.",
             esp_err_to_name(err));
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}

// -----------------------------------------------------------------------------
// EXPERIMENT F1 (2026-11-03): thrustToDuty = exact steady-state inverse of the SILS plant
// (R_out drive), instead of the flight-tuned "Duty x voltage constant" curve.
// Plant constants and the R_out(D) table are HARD-CODED COPIES of
// simulator/sils/plant/generated_params.hpp (namespace sils_params::plant), which is
// generated from control/models/stampfly_physical.yaml (calibration_sets.bench_2026_10_15).
// `sf params check --strict` is therefore expected to flag these copies; not fixed here.
// 実験 F1（2026-11-03）: thrustToDuty を、飛行調整済みの「Duty×電圧一定」曲線ではなく、
// SILS プラント（R_out 駆動）の定常特性の厳密な逆写像にする。プラント定数と R_out(D) 表は
// generated_params.hpp（sils_params::plant、元は stampfly_physical.yaml の
// bench_2026_10_15）の手書き複製。`sf params check --strict` は検出する見込み（本実験では直さない）。
//
//   w = sqrt(T / (ETA*CT)) ;  I_req = (CQ*w^2 + KT*(I0A + I0B*w^2)) / KT
//   R_req = (Vbat - KE*w) / I_req ;  duty = D such that R_out(D) = R_req
// -----------------------------------------------------------------------------
namespace plant_inverse {
constexpr float KE  = 0.0005905f;   // back-EMF constant [V*s/rad]
constexpr float KT  = 0.0005905f;   // torque constant [N*m/A]
constexpr float CQ  = 3.38e-11f;    // torque coefficient [N*m/(rad/s)^2]
constexpr float CT  = 7.6e-09f;     // thrust coefficient [N/(rad/s)^2]
constexpr float I0A = 0.0443f;      // no-load current, constant part [A]
constexpr float I0B = 2.915e-09f;   // no-load current, w^2 part [A/(rad/s)^2]
constexpr float ETA = 0.976f;       // thrust efficiency
constexpr int   ROUT_N = 101;       // R_out(D) table: D = k * 0.01, k = 0..100
constexpr float ROUT_STEP = 0.01f;
constexpr float ROUT_OHM[ROUT_N] = {
    65.91173213056307f, 65.91173213056307f, 62.069121050341884f, 56.7674916909661f, 51.05506601978666f,
    45.556044185824724f, 40.56043249887678f, 36.15708797191361f, 32.333110770331594f, 29.032594216852182f,
    26.187f, 23.81460830935815f, 21.754564003620693f, 19.958255812572652f, 18.38470737606574f,
    16.99976719159469f, 15.775101057823576f, 14.687222457342648f, 13.716628790190413f, 12.847080958766051f,
    12.065f, 11.376345259487092f, 10.752071760986238f, 10.184311257075857f, 9.666357388162664f,
    9.19246511579568f, 8.757688503866271f, 8.357747573773151f, 7.988921059612961f, 7.647957355521924f,
    7.332f, 7.006179244014424f, 6.703421102640794f, 6.4214534888468835f, 6.158250986827146f,
    5.91200540038133f, 5.681099568188779f, 5.464083351415048f, 5.259652894141671f, 5.066641946879757f,
    4.884f, 4.711244867145366f, 4.5470560260956425f, 4.390700005900952f, 4.241526178162278f,
    4.098972358927935f, 3.962552816534319f, 3.8318561652720775f, 3.7065410544642257f, 3.5863285482327885f,
    3.4710000000000005f, 3.359842960937141f, 3.2533187385184f, 3.15134587170386f, 3.053874817959868f,
    2.9608791530794973f, 2.8723544789583717f, 2.7883030067758328f, 2.7087291519560477f, 2.6336329228864854f,
    2.563f, 2.4962757756933955f, 2.433948127411795f, 2.3759184481964986f, 2.3220496251631086f,
    2.272158353822165f, 2.226009660812823f, 2.1833092285050832f, 2.143701230491983f, 2.10676176526127f,
    2.072f, 2.02043039600521f, 1.9704272747079605f, 1.9213010230267527f, 1.8723435213722366f,
    1.822853317817622f, 1.7721605113167693f, 1.71966054463968f, 1.6648500807644697f, 1.6073626604130384f,
    1.547f, 1.4943839541127653f, 1.4383612824572924f, 1.3792726106555626f, 1.3176543995771488f,
    1.2542191732785632f, 1.1898085598342658f, 1.1253451840864626f, 1.0617805266136677f, 1.000042745464079f,
    0.941f, 0.8881735837543778f, 0.8391821407000162f, 0.7946221575624145f, 0.7549873119729211f,
    0.7206810811312235f, 0.6920303203649533f, 0.6693007814835199f, 0.6527087515434865f, 0.6424229926427995f,
    0.6385608623323293f,
};
}  // namespace plant_inverse

static float thrustToDuty(float thrust, float vbat)
{
    using namespace plant_inverse;
    if (thrust <= 0.0f) return MIN_DUTY;
    const float omega_sq = thrust / (ETA * CT);
    const float omega    = std::sqrt(omega_sq);
    const float drive    = vbat - KE * omega;                  // V - Ke*w [V]
    if (drive <= 0.0f) return MAX_DUTY;                        // cannot reach this speed
    const float current_required = (CQ * omega_sq + KT * (I0A + I0B * omega_sq)) / KT;   // [A]
    const float r_required = drive / current_required;         // [ohm]
    // R_out decreases with D; entry 1 is D = 0.01 (smallest usable duty), entry 100 is D = 1.
    // R_out は D とともに減少。要素 1 が D=0.01（最小の有効 duty）、要素 100 が D=1。
    if (r_required >= ROUT_OHM[1])          return MIN_DUTY;
    if (r_required <= ROUT_OHM[ROUT_N - 1]) return MAX_DUTY;
    int lo = 1;
    int hi = ROUT_N - 1;
    while (hi - lo > 1) {
        const int mid = (lo + hi) / 2;
        if (ROUT_OHM[mid] >= r_required) lo = mid; else hi = mid;
    }
    const float frac = (ROUT_OHM[lo] - r_required) / (ROUT_OHM[lo] - ROUT_OHM[lo + 1]);
    return (static_cast<float>(lo) + frac) * ROUT_STEP;
}

// -----------------------------------------------------------------------------
// mixerCompute — B^-1 control allocation (physical units, no I/O, unit-testable).
// mixerCompute — B^-1 制御配分（物理単位・I/O 無し・単体テスト可能）。
// -----------------------------------------------------------------------------
//
// Inputs are PHYSICAL (matching ControlOutput's declared units): u.thrust = total
// thrust [N], u.torque = body torques [Nm] (roll φ, pitch θ, yaw ψ). The mixing
// matrix B^-1 (from the flight-proven legacy allocator, control_allocation.hpp)
// gives each motor's thrust, then thrustToDuty gives the PWM duty. Rotor layout
// M1=FR, M2=RR, M3=RL, M4=FL; NED body frame (+X fwd, +Y right, +Z down);
// CCW props M1/M3, CW props M2/M4.
//
// 入力は物理量（ControlOutput の宣言単位どおり）: u.thrust = 総推力 [N]、u.torque =
// 機体トルク [Nm]（ロール/ピッチ/ヨー）。飛行実績のあるレガシー配分器の B^-1 で各モータ
// 推力を求め、thrustToDuty で PWM duty にする。
//
//   T_i = ¼( u_t  ±  u_φ/d  ±  u_θ/d  ±  u_ψ/κ )
//
// NOTE: yaw uses 1/κ (NOT ·κ). The old simplified mixer multiplied by κ and so
// under-drove yaw by ~1/κ² (a 1 rad/s yaw command tracked at 0.05 rad/s).
// 注意: ヨーは 1/κ（·κ ではない）。旧簡易ミキサーは ·κ でヨーを約 1/κ² も弱めていた。
//
static void mixerCompute(const ControlOutput& u, float vbat, float duties[4])
{
    const float ut = u.thrust;       // total thrust [N]
    const float up = u.torque[0];    // roll torque  [Nm]
    const float uq = u.torque[1];    // pitch torque [Nm]
    const float ur = u.torque[2];    // yaw torque   [Nm]
    const float id = 1.0f / ARM_D;   // 1/d
    const float ik = 1.0f / KAPPA;   // 1/κ

    // Per-motor thrust [N] from B^-1 (rows = M1FR, M2RR, M3RL, M4FL).
    // 各モータ推力 [N]（B^-1 の行 = M1FR, M2RR, M3RL, M4FL）。
    float T[4];
    T[stampfly::MotorDriver::MOTOR_FR] = 0.25f * (ut - id * up + id * uq + ik * ur);
    T[stampfly::MotorDriver::MOTOR_RR] = 0.25f * (ut - id * up - id * uq - ik * ur);
    T[stampfly::MotorDriver::MOTOR_RL] = 0.25f * (ut + id * up - id * uq + ik * ur);
    T[stampfly::MotorDriver::MOTOR_FL] = 0.25f * (ut + id * up + id * uq - ik * ur);

    for (int i = 0; i < 4; ++i) duties[i] = thrustToDuty(T[i], vbat);
}

// -----------------------------------------------------------------------------
// batteryVoltage — live 1S LiPo voltage from sensor_power, with a safe fallback.
// At boot (no PowerData yet → voltage 0) or on an implausible reading (< V_BATT_MIN)
// fall back to the nominal so thrustToDuty never divides by ~0 and blows up the duty.
// batteryVoltage — sensor_power からの実 1S LiPo 電圧（安全フォールバック付き）。起動時
// (PowerData 未発行→電圧0) や異常値(< V_BATT_MIN)では公称に戻し、thrustToDuty が ~0 で
// 割って duty を暴発させないようにする。
// -----------------------------------------------------------------------------
static float batteryVoltage()
{
    const float v = sensor_power.latest().voltage;
    return (v < V_BATT_MIN) ? V_BATT_NOMINAL : v;
}

// -----------------------------------------------------------------------------
// clampDuty — clamp a single duty value to [MIN_DUTY, MAX_DUTY]
// clampDuty — 1 つの duty 値を [MIN_DUTY, MAX_DUTY] にクランプ
// -----------------------------------------------------------------------------
static inline float clampDuty(float v)
{
    if (v < MIN_DUTY) return MIN_DUTY;
    if (v > MAX_DUTY) return MAX_DUTY;
    return v;
}

// -----------------------------------------------------------------------------
// clampDuties — clamp every duty in a 4-element array
// clampDuties — 4 要素配列の全 duty をクランプ
// -----------------------------------------------------------------------------
static void clampDuties(float duties[4])
{
    for (int i = 0; i < 4; ++i) {
        duties[i] = clampDuty(duties[i]);
    }
}

// -----------------------------------------------------------------------------
// publishMotorOutput — publish per-motor duty to telemetry topic
// publishMotorOutput — 各モーター duty をテレメトリトピックへ発行
// -----------------------------------------------------------------------------
static void publishMotorOutput(const float duties[4], uint32_t timestamp)
{
    MotorOutput out{};
    for (int i = 0; i < 4; ++i) {
        out.duty[i] = duties[i];
    }
    out.timestamp = timestamp;
    actuator_motor.publish(out);
}

// -----------------------------------------------------------------------------
// arm — enable motor output (safety gate for ARM transitions).
// arm — モーター出力を有効化（ARM 遷移用の安全判定）。
//
// The motor HAL gates every duty write behind its own armed_ flag, so update()
// is a no-op until the HAL is armed here. Idempotent: only the disarmed→armed
// edge touches the HAL, so control_task can call arm() each cycle while armed.
// モーター HAL は全 duty 書き込みを自身の armed_ で gate するため、ここで arm する
// まで update() は無効。冪等: 立上りエッジのみ HAL に触れ、armed 中は毎周期呼べる。
// -----------------------------------------------------------------------------
void Actuator::arm()
{
    if (armed_) {
        return;   // already armed — nothing to do / 既に arm 済み
    }
    if (!g_motor.isInitialized()) {
        return;   // HAL not ready; stay disarmed / HAL 未初期化なら disarm のまま
    }
    g_motor.arm();
    armed_ = true;
    ESP_LOGI(TAG, "Actuator armed (motor output enabled)");
}

// -----------------------------------------------------------------------------
// update — read control output, mix, publish, then drive motors
// 更新 — 制御出力を読み取り、ミキシングし、発行してからモーターを駆動
// -----------------------------------------------------------------------------
void Actuator::update()
{
    // Subscribe to the control output topic.
    // 制御出力トピックを購読する。
    const ControlOutput cmd = control_output.latest();

    // Compute mixer (with supply voltage) → clamp → publish for telemetry.
    // ミキサー計算（電源電圧で）→ クランプ → テレメトリ発行。
    float duties[4];
    mixerCompute(cmd, batteryVoltage(), duties);
    clampDuties(duties);
    publishMotorOutput(duties, cmd.timestamp);

    // Write duties to the physical motors. Skip if HAL is not ready yet.
    // 物理モーターへ duty を書き込む。HAL 未初期化ならスキップ。
    if (g_motor.isInitialized()) {
        g_motor.setMotorDuties(duties);
    }
}

// -----------------------------------------------------------------------------
// disarm — drive all motors to zero (safety hook for DISARM transitions)
// disarm — 全モーターを 0 にする（DISARM 遷移時に呼ばれる安全処理）
// -----------------------------------------------------------------------------
void Actuator::disarm()
{
    if (!armed_) {
        return;   // already disarmed — motors already at 0 / 既に disarm 済み
    }
    armed_ = false;

    // Telemetry: reflect motors-off. NOTE: zero the HAL via g_motor.disarm(),
    // NOT setMotorDuties(zeros) — the latter is itself gated behind the HAL
    // armed_ flag and would no-op exactly when we need it (during DISARM).
    // テレメトリ: モーター停止を反映。HAL のゼロ化は g_motor.disarm() で行う
    // （setMotorDuties は HAL の armed_ で gate されており DISARM 時に無効になる）。
    float zeros[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    publishMotorOutput(zeros, 0);

    if (g_motor.isInitialized()) {
        g_motor.disarm();   // forces LEDC duty=0 and clears the HAL arm gate
    }

    ESP_LOGI(TAG, "Actuator disarmed (all duties = 0)");
}

// -----------------------------------------------------------------------------
// applyTestDuties — bench motor test: drive raw per-motor duties, bypassing the mixer.
// applyTestDuties — ベンチ用モータテスト: ミキサーを介さず生 duty で各モータを駆動。
//
// SAFETY: the caller (ControlTask) gates this to the DISARMED state only; it is never
// reached while armed. We arm the HAL (idempotent) so it accepts the duty write, set the
// duties, and publish for telemetry/SILS. ControlTask calls disarm() to stop the test.
// 安全: 呼び出し側（ControlTask）が disarmed 限定に gate し、armed 中は到達しない。HAL を arm
// （冪等）して duty 書き込みを受理させ、duty を設定し、テレメトリ/SILS 用に発行する。テスト停止は
// ControlTask が disarm() を呼ぶ。
// -----------------------------------------------------------------------------
void Actuator::applyTestDuties(const float duties[4])
{
    arm();   // idempotent: ensure the motor HAL accepts duty writes
    if (g_motor.isInitialized()) {
        g_motor.setMotorDuties(duties);
    }
    publishMotorOutput(duties, static_cast<uint32_t>(esp_timer_get_time()));
}

}  // namespace sf
