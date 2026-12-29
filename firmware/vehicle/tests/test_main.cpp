/**
 * @file test_main.cpp
 * @brief Unit tests for the vehicle algorithm layer
 *        vehicleアルゴリズム層の単体テスト
 *
 * Runs on host PC (not ESP32). Tests sf_math, ESKF core, PID.
 * ホストPC上で実行（ESP32ではない）。sf_math、ESKFコア、PIDをテスト。
 *
 * Build and run: `sf test` (or cmake + ctest, see CMakeLists.txt). GoogleTest suites follow the former groups:
 * SfMath, Eskf, Pid, DataStreamWire, TelloState, TakeoffLanding.
 * ビルドと実行: `sf test`（または cmake + ctest。CMakeLists.txt 参照）。GoogleTest のスイートは従来のグループに従う:
 * SfMath、Eskf、Pid、DataStreamWire、TelloState、TakeoffLanding。
 *
 * @design requirements.md §10 — Unit testing on PC                    [--]
 * @design coding_and_education.md §2 — Bilingual comments             [--]
 */

#include <gtest/gtest.h>

#include "sf_test_support.hpp"
#include <cstdio>
#include <vector>
#include <cmath>
#include <cassert>

// Stub ESP logging for PC build
// PC用のESPロギング代替実装
#define ESP_LOGI(tag, fmt, ...) printf("[INFO] %s: " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) printf("[WARN] %s: " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGE(tag, fmt, ...) printf("[ERR]  %s: " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) // silent

#include <cstdint>

#include "sf_math.hpp"
#include "eskf_core.hpp"
#include "pid.hpp"
#include "autotune.hpp"
#include "data_stream_wire.hpp"   // Data Stream wire layout (vs udp_capture.py)
#include "tello_state.hpp"        // Tello UDP:8890 state-string builder
#include "takeoff_landing.hpp"    // ground/airborne + touchdown detection
#include <cstring>                // strstr for the Tello-state key check

// Mock monotonic clock for esp_timer.h (TakeoffLandingMgr time-based detection). Start at
// a large non-zero value so now_ms is never 0 (0 is the "timer unset" sentinel).
// esp_timer.h 用のモック単調クロック（TakeoffLandingMgr の時間ベース検出）。now_ms が 0 に
// ならないよう大きな非ゼロから開始（0 は「タイマ未設定」のセンチネル）。
int64_t g_mock_esp_time_us = 1'000'000'000;

// =============================================================================
// sf_math tests
// sf_math テスト
// =============================================================================

TEST(SfMath, vec3_add)
{
    sf::math::Vec3 a(1, 2, 3);
    sf::math::Vec3 b(4, 5, 6);
    auto c = a + b;
    ASSERT_NEAR(c.x, 5.0f, 1e-6f);
    ASSERT_NEAR(c.y, 7.0f, 1e-6f);
    ASSERT_NEAR(c.z, 9.0f, 1e-6f);
}

TEST(SfMath, vec3_cross)
{
    sf::math::Vec3 a(1, 0, 0);
    sf::math::Vec3 b(0, 1, 0);
    auto c = a.cross(b);
    ASSERT_NEAR(c.x, 0.0f, 1e-6f);
    ASSERT_NEAR(c.y, 0.0f, 1e-6f);
    ASSERT_NEAR(c.z, 1.0f, 1e-6f);
}

TEST(SfMath, vec3_norm)
{
    sf::math::Vec3 v(3, 4, 0);
    ASSERT_NEAR(v.norm(), 5.0f, 1e-6f);
}

TEST(SfMath, quat_identity_rotate)
{
    sf::math::Quat q;  // Identity (1,0,0,0)
    sf::math::Vec3 v(1, 2, 3);
    auto r = q.rotate(v);
    ASSERT_NEAR(r.x, 1.0f, 1e-5f);
    ASSERT_NEAR(r.y, 2.0f, 1e-5f);
    ASSERT_NEAR(r.z, 3.0f, 1e-5f);
}

TEST(SfMath, quat_90deg_z_rotate)
{
    // 90 degree rotation around Z axis
    // Z軸周りの90度回転
    float half = M_PI / 4.0f;
    sf::math::Quat q(cosf(half), 0, 0, sinf(half));
    sf::math::Vec3 v(1, 0, 0);  // X axis
    auto r = q.rotate(v);
    ASSERT_NEAR(r.x, 0.0f, 1e-5f);
    ASSERT_NEAR(r.y, 1.0f, 1e-5f);
    ASSERT_NEAR(r.z, 0.0f, 1e-5f);
}

TEST(SfMath, quat_normalize)
{
    sf::math::Quat q(2, 0, 0, 0);
    q.normalize();
    ASSERT_NEAR(q.w, 1.0f, 1e-6f);
}

TEST(SfMath, quat_from_rotvec)
{
    // Small rotation around Z
    // Z軸周りの微小回転
    sf::math::Vec3 rv(0, 0, 0.1f);
    auto q = sf::math::Quat::from_rotvec(rv);
    ASSERT_NEAR(q.w * q.w + q.z * q.z, 1.0f, 1e-5f);
    ASSERT_TRUE(q.w > 0.99f);
}

TEST(SfMath, quat_to_euler_identity)
{
    sf::math::Quat q;  // Identity
    auto e = q.to_euler();
    ASSERT_NEAR(e.x, 0.0f, 1e-6f);  // roll
    ASSERT_NEAR(e.y, 0.0f, 1e-6f);  // pitch
    ASSERT_NEAR(e.z, 0.0f, 1e-6f);  // yaw
}

TEST(SfMath, quat_dcm_identity)
{
    sf::math::Quat q;
    float R[3][3];
    q.to_dcm(R);
    ASSERT_NEAR(R[0][0], 1.0f, 1e-6f);
    ASSERT_NEAR(R[1][1], 1.0f, 1e-6f);
    ASSERT_NEAR(R[2][2], 1.0f, 1e-6f);
    ASSERT_NEAR(R[0][1], 0.0f, 1e-6f);
}

// =============================================================================
// ESKF Core tests
// ESKFコア テスト
// =============================================================================

TEST(Eskf, eskf_init_identity)
{
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);

    auto q = eskf.getAttitude();
    ASSERT_NEAR(q.w, 1.0f, 1e-6f);
    ASSERT_NEAR(q.x, 0.0f, 1e-6f);

    auto p = eskf.getPosition();
    ASSERT_NEAR(p.x, 0.0f, 1e-6f);
    ASSERT_NEAR(p.y, 0.0f, 1e-6f);
    ASSERT_NEAR(p.z, 0.0f, 1e-6f);
}

TEST(Eskf, eskf_predict_stationary)
{
    // Stationary IMU: accel = [0, 0, -9.81], gyro = [0, 0, 0]
    // 静止IMU: accel = [0, 0, -9.81], gyro = [0, 0, 0]
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);

    sf::math::Vec3 accel(0, 0, -9.81f);
    sf::math::Vec3 gyro(0, 0, 0);

    // Predict 100 steps (0.25s at 400Hz)
    // 100ステップ予測（400Hzで0.25秒）
    for (int i = 0; i < 100; i++) {
        eskf.predict(accel, gyro, 0.0025f);
    }

    // Position should remain near zero (gravity cancels)
    // 位置はほぼゼロのまま（重力が相殺）
    auto p = eskf.getPosition();
    ASSERT_NEAR(p.x, 0.0f, 0.01f);
    ASSERT_NEAR(p.y, 0.0f, 0.01f);
    ASSERT_NEAR(p.z, 0.0f, 0.1f);  // Z may drift slightly

    // Attitude should remain identity
    // 姿勢は単位クォータニオンのまま
    auto q = eskf.getAttitude();
    ASSERT_NEAR(q.w, 1.0f, 0.01f);
}

TEST(Eskf, eskf_predict_freefall)
{
    // Free fall: accel = [0, 0, 0], gyro = [0, 0, 0]
    // 自由落下: accel = [0, 0, 0], gyro = [0, 0, 0]
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);

    sf::math::Vec3 accel(0, 0, 0);
    sf::math::Vec3 gyro(0, 0, 0);

    // Predict 400 steps (1s at 400Hz)
    // 400ステップ予測（400Hzで1秒）
    for (int i = 0; i < 400; i++) {
        eskf.predict(accel, gyro, 0.0025f);
    }

    // Should fall: z ≈ 0.5*g*t² = 0.5*9.81*1 ≈ 4.9m
    // 落下するはず: z ≈ 0.5*g*t² = 0.5*9.81*1 ≈ 4.9m
    auto p = eskf.getPosition();
    ASSERT_NEAR(p.z, 4.9f, 0.5f);  // NED: z positive is down
}

TEST(Eskf, eskf_tof_update)
{
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    cfg.use_tof = true;
    eskf.init(cfg);

    // The estimate starts at height 0; a ToF reading of 0.1 m is inside the default absolute
    // innovation test (0.15 m), so it is adopted and pulls the position up.
    // 推定は高さ 0 から始まる。0.1 m の ToF は既定の絶対イノベーション判定（0.15 m）の内側なので
    // 採用され、位置を上へ引く。
    eskf.updateToF(0.1f);

    auto p = eskf.getPosition();
    // Position should move toward -0.1 (0.1m up)
    // 位置は-0.1（0.1m上方）に向かうはず
    ASSERT_TRUE(p.z < 0.0f);
}

TEST(Eskf, eskf_reset_position)
{
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);

    // Predict to move position
    sf::math::Vec3 accel(1, 0, -9.81f);
    sf::math::Vec3 gyro(0, 0, 0);
    for (int i = 0; i < 100; i++) {
        eskf.predict(accel, gyro, 0.0025f);
    }

    // Reset position
    eskf.resetPositionVelocity();
    auto p = eskf.getPosition();
    ASSERT_NEAR(p.x, 0.0f, 1e-6f);
    ASSERT_NEAR(p.y, 0.0f, 1e-6f);
    ASSERT_NEAR(p.z, 0.0f, 1e-6f);
}

// The takeoff release (resetPositionVelocity) starts the velocity uncertainty at release_vel_std (0.3 m/s), apart from the boot value init_vel_std (0.1 m/s);
// the position uncertainty stays init_pos_std. (detailed_design.md note 16)
// 離陸の解除（resetPositionVelocity）は、速度の不確かさを release_vel_std（0.3 m/s）から始める。起動時の値 init_vel_std（0.1 m/s）とは別。位置の不確かさは init_pos_std のまま。
TEST(Eskf, eskf_release_uses_its_own_velocity_std_and_leaves_the_boot_value)
{
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);
    ASSERT_NEAR(eskf.getPDiag(sf::VEL_X), cfg.init_vel_std * cfg.init_vel_std, 1e-6f);   // boot: 0.1 m/s / 起動: 0.1 m/s
    for (int i = 0; i < 400; i++) {
        eskf.predict(sf::math::Vec3(0, 0, -9.81f), sf::math::Vec3(0, 0, 0), 0.0025f);
    }
    eskf.resetPositionVelocity();
    for (int axis = 0; axis < 3; axis++) {
        ASSERT_NEAR(eskf.getPDiag(sf::VEL_X + axis), 0.3f * 0.3f, 1e-6f);
        ASSERT_NEAR(eskf.getPDiag(sf::POS_X + axis), cfg.init_pos_std * cfg.init_pos_std, 1e-6f);
    }
    ASSERT_TRUE(cfg.release_vel_std > cfg.init_vel_std);
}

// Flow conversion height: the estimated height (floor 0.02 m) except for flow_tof_height_window_s (0.3 s) after the release, when the downward ToF reading is used if it is not older than
// flow_tof_max_age_s (0.2 s). The ToF reading 1.0 m is rejected by the innovation gate (0.5 m), so the estimate stays near 0 and the two heights stay apart.
// フローの換算の高さ: 推定の高さ（下限 0.02 m）。ただし解除から flow_tof_height_window_s（0.3 s）の間は、下向き ToF の読みが flow_tof_max_age_s（0.2 s）より古くなければそれを使う。
// 1.0 m の ToF の読みはイノベーション判定（0.5 m）で棄却されるので、推定は 0 付近のままで、2 つの高さは離れたまま。
TEST(Eskf, eskf_flow_height_uses_the_tof_for_a_short_window_after_the_release)
{
    constexpr float kDt = 0.0025f;
    constexpr float kTofPeriodS = 0.033f;
    constexpr float kRejectedTofM = 1.0f;
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);
    const sf::math::Vec3 accel(0, 0, -9.81f);
    const sf::math::Vec3 gyro(0, 0, 0);
    float since_tof_s = 1.0f;
    auto step = [&](bool feed_tof) {
        eskf.predict(accel, gyro, kDt);
        since_tof_s += kDt;
        if (feed_tof && since_tof_s >= kTofPeriodS) { eskf.updateToF(kRejectedTofM); since_tof_s = 0.0f; }
    };
    for (int i = 0; i < 200; i++) step(true);                       // on the ground, ToF read but the window is not open / 地上: ToF は読むが窓は開いていない
    ASSERT_NEAR(eskf.flowHeightM(), 0.02f, 1e-4f);                  // the estimated height, at its floor / 推定の高さ（下限）
    eskf.resetPositionVelocity();                                   // the release / 解除
    ASSERT_NEAR(eskf.flowHeightM(), kRejectedTofM, 1e-3f);          // the window opens: the ToF height / 窓が開く: ToF の高さ
    for (int i = 0; i < 100; i++) step(true);                       // 0.25 s after the release, ToF fresh / 解除から 0.25 s、ToF は新しい
    ASSERT_NEAR(eskf.flowHeightM(), kRejectedTofM, 1e-3f);
    for (int i = 0; i < 40; i++) step(true);                        // 0.35 s: the window has closed / 窓は閉じた
    ASSERT_NEAR(eskf.flowHeightM(), -eskf.getPosition().z < 0.02f ? 0.02f : -eskf.getPosition().z, 1e-4f);
    ASSERT_TRUE(eskf.flowHeightM() < 0.5f);
}

TEST(Eskf, eskf_flow_height_falls_back_to_the_estimate_when_the_tof_reading_is_stale)
{
    constexpr float kDt = 0.0025f;
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    eskf.init(cfg);
    const sf::math::Vec3 accel(0, 0, -9.81f);
    const sf::math::Vec3 gyro(0, 0, 0);
    eskf.updateToF(1.0f);                                           // one reading, then silence / 1 回読んで、あとは出力なし
    eskf.resetPositionVelocity();
    for (int i = 0; i < 40; i++) eskf.predict(accel, gyro, kDt);    // 0.10 s: not stale / まだ古くない
    ASSERT_NEAR(eskf.flowHeightM(), 1.0f, 1e-3f);
    for (int i = 0; i < 60; i++) eskf.predict(accel, gyro, kDt);    // 0.25 s: older than 0.2 s, inside the 0.3 s window / 0.2 s より古い、窓の中
    ASSERT_NEAR(eskf.flowHeightM(), 0.02f, 1e-4f);
}

TEST(Eskf, eskf_flow_height_window_is_off_when_configured_zero_and_closed_by_a_full_reset)
{
    constexpr float kDt = 0.0025f;
    const sf::math::Vec3 accel(0, 0, -9.81f);
    const sf::math::Vec3 gyro(0, 0, 0);
    sf::EskfConfig off;
    off.flow_tof_height_window_s = 0.0f;
    sf::EskfCore eskf;
    eskf.init(off);
    eskf.updateToF(1.0f);
    eskf.resetPositionVelocity();
    eskf.predict(accel, gyro, kDt);
    ASSERT_NEAR(eskf.flowHeightM(), 0.02f, 1e-4f);                  // 0 = off: the old formula / 0 = 無効: 従来の式
    sf::EskfConfig on;
    eskf.init(on);
    eskf.updateToF(1.0f);
    eskf.resetPositionVelocity();
    eskf.reset();                                                   // a full reset forgets the release and the reading / 全リセットは解除も読みも忘れる
    eskf.predict(accel, gyro, kDt);
    ASSERT_NEAR(eskf.flowHeightM(), 0.02f, 1e-4f);
}

// =============================================================================
// PID tests
// PIDテスト
// =============================================================================

TEST(Pid, pid_proportional)
{
    sf::PID pid;
    pid.kp = 2.0f;
    pid.ti = 1000.0f;  // Effectively no integral
    pid.td = 0;
    pid.output_limit = 100.0f;

    float out = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(out, 2.0f, 0.01f);
}

TEST(Pid, pid_integral)
{
    sf::PID pid;
    pid.kp = 1.0f;
    pid.ti = 1.0f;
    pid.td = 0;
    pid.output_limit = 100.0f;

    // Accumulate integral over 10 steps
    // 10ステップで積分を蓄積
    for (int i = 0; i < 10; i++) {
        pid.compute(1.0f, 0.0f, 0.1f);
    }

    // Trapezoidal (Tustin) integration: each step adds kp/ti·(e+e_prev)·dt/2.
    // The first step sees prev_error=0 and adds only 0.05; steps 2..10 add 0.1
    // each → 0.05 + 9×0.1 = 0.95 (rectangular integration would give 1.0).
    // 台形（Tustin）積分: 各ステップで kp/ti·(e+e_prev)·dt/2 を加算。初回は
    // prev_error=0 で 0.05 のみ、2〜10 回目は各 0.1 → 0.05 + 9×0.1 = 0.95
    // （矩形積分なら 1.0）。
    ASSERT_NEAR(pid.integral, 0.95f, 0.01f);
}

TEST(Pid, pid_reset)
{
    sf::PID pid;
    pid.kp = 1.0f;
    pid.ti = 1.0f;
    pid.output_limit = 100.0f;

    pid.compute(1.0f, 0.0f, 0.1f);
    ASSERT_TRUE(pid.integral != 0.0f);

    pid.reset();
    ASSERT_NEAR(pid.integral, 0.0f, 1e-6f);
    ASSERT_NEAR(pid.prev_error, 0.0f, 1e-6f);
}

TEST(Pid, pid_integration_hold)
{
    // integration_enabled == false HOLDS the integrator (value kept, not reset) while P
    // keeps acting; re-enabling resumes accumulation from the held value.
    // integration_enabled == false は積分器を「保持」する（値は保たれリセットされない）。
    // P は働き続け、再許可すると保持値から蓄積が再開する。
    sf::PID pid;
    pid.kp = 1.0f;
    pid.ti = 1.0f;
    pid.td = 0;
    pid.output_limit = 100.0f;

    // Accumulate, then hold: the integral must stay constant under a constant error.
    // 蓄積してから保持: 一定誤差の下で積分値は一定のまま。
    for (int i = 0; i < 5; i++) {
        pid.compute(1.0f, 0.0f, 0.1f);
    }
    const float held_value = pid.integral;
    ASSERT_TRUE(held_value > 0.0f);

    pid.integration_enabled = false;
    float out_held = 0.0f;
    for (int i = 0; i < 20; i++) {
        out_held = pid.compute(1.0f, 0.0f, 0.1f);
    }
    ASSERT_NEAR(pid.integral, held_value, 1e-6f);
    // P still acts: output = Kp·error + held integral.
    // P は働く: 出力 = Kp·誤差 + 保持した積分値。
    ASSERT_NEAR(out_held, 1.0f + held_value, 1e-5f);

    // Re-enable: the integral grows again by kp/ti·e·dt per step (error is steady).
    // 再許可: 積分値は再び 1 ステップあたり kp/ti·e·dt ずつ増える（誤差は一定）。
    pid.integration_enabled = true;
    pid.compute(1.0f, 0.0f, 0.1f);
    ASSERT_NEAR(pid.integral, held_value + 0.1f, 1e-5f);
}

TEST(Pid, pid_integration_hold_from_reset)
{
    // The ground case: reset at ARM, then hold for a long time under a persistent error
    // — the integrator must stay exactly zero (no windup), while P still responds.
    // 地上のケース: ARM で reset し、持続誤差の下で長時間保持 — 積分器は厳密に 0 のまま
    // （巻き上がりなし）で、P は応答する。
    sf::PID pid;
    pid.kp = 1.0f;
    pid.ti = 0.7f;
    pid.td = 0;
    pid.output_limit = 100.0f;
    pid.reset();
    pid.integration_enabled = false;

    for (int i = 0; i < 10000; i++) {
        pid.compute(0.01f, 0.0f, 0.0025f);
    }
    ASSERT_NEAR(pid.integral, 0.0f, 1e-9f);
    ASSERT_NEAR(pid.compute(0.01f, 0.0f, 0.0025f), 0.01f, 1e-6f);
}

TEST(Pid, pid_output_limit)
{
    sf::PID pid;
    pid.kp = 100.0f;
    pid.ti = 1000.0f;
    pid.td = 0;
    pid.output_limit = 5.0f;

    float out = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(out, 5.0f, 1e-6f);  // Clamped to limit
}

TEST(Pid, pid_derivative_on_measurement)
{
    // D-on-M: a setpoint step must NOT kick the derivative; a measurement step
    // must produce a negative (opposing) derivative response.
    // 測定値微分: 目標値ステップは微分に急変を与えない。測定値ステップには負（抑制方向）の
    // 微分応答が出る。
    sf::PID pid;
    pid.kp = 1.0f;
    pid.ti = 1000.0f;   // effectively no integral / 実質積分なし
    pid.td = 0.1f;
    pid.output_limit = 100.0f;

    // Settle at sp=0, meas=0 (first call only primes the D input).
    // sp=0, meas=0 で慣らす（初回は微分入力の初期化のみ）。
    pid.compute(0.0f, 0.0f, 0.01f);
    pid.compute(0.0f, 0.0f, 0.01f);

    // Setpoint step: output = P only (no derivative kick).
    // 目標値ステップ: 出力は P のみ（微分キックなし）。
    float out_sp_step = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(out_sp_step, 1.0f, 1e-4f);

    // Measurement step: derivative opposes the rise → output < pure P (= 0.5).
    // 測定値ステップ: 微分が上昇に抗う → 出力は純粋な P（0.5）より小さい。
    float out_meas_step = pid.compute(1.0f, 0.5f, 0.01f);
    ASSERT_TRUE(out_meas_step < 0.5f);
}

// =============================================================================
// Onboard autotune (sf_autotune) — mirror of the Python rate_sysid self-test:
// synthesize frequency points from a KNOWN plant, recover it, tune it, verify
// the margins. The numbers must match tools/log_analyzer/rate_sysid.py.
// オンボード自動チューニング — Python 自己テストの鏡像: 既知プラントから周波数点を
// 合成→復元→チューニング→余裕検証。数値は rate_sysid.py と一致すること。
// =============================================================================

TEST(Eskf, autotune_fit_and_tune)
{
    // True plant: roll-axis spec inertia, 25 ms lag, 6 ms delay.
    // 真のプラント: ロール軸仕様慣性、遅れ25ms、むだ時間6ms。
    const float b_true = 1.0f / 9.16e-6f;
    const float T_true = 0.025f, L_true = 0.006f;

    // Synthetic stepped-sine measurement points (G = Y/U with U = 1).
    // 合成ステップドサイン測定点（U=1 で G=Y/U）。
    const float freqs_hz[] = {2, 3, 4.5f, 7, 10, 14, 20, 27, 35};
    sf::autotune::FreqPoint pts[9];
    for (int i = 0; i < 9; i++) {
        const float w = 2.0f * 3.14159265f * freqs_hz[i];
        // G(jw) = b e^{-jwL} / (jw(jwT+1)) computed inline / 直接計算
        const float nr = b_true * cosf(-w * L_true);
        const float ni = b_true * sinf(-w * L_true);
        const float dr = -w * w * T_true;     // jw(jwT+1) = -w^2 T + jw
        const float di = w;
        const float dd = dr * dr + di * di;
        pts[i].w  = w;
        pts[i].ur = 1.0f;  pts[i].ui = 0.0f;
        pts[i].yr = (nr * dr + ni * di) / dd;
        pts[i].yi = (ni * dr - nr * di) / dd;
    }

    sf::autotune::Plant plant{};
    ASSERT_TRUE(sf::autotune::fitPlant(pts, 9, 1.0f / 9.16e-6f, plant));
    ASSERT_NEAR(plant.b / b_true, 1.0f, 0.05f);
    ASSERT_NEAR(plant.T, T_true, 0.005f);
    ASSERT_NEAR(plant.L, L_true, 0.002f);

    sf::autotune::TuneResult tune{};
    ASSERT_TRUE(sf::autotune::tunePid(plant, 20.0f, 60.0f, 10.0f, tune));
    ASSERT_NEAR(tune.wc, 20.0f, 1.0f);        // crossover met / 交差達成
    ASSERT_NEAR(tune.pm_deg, 60.0f, 2.0f);    // phase margin met / 余裕達成
    ASSERT_TRUE(tune.gm_db > 6.0f);           // healthy gain margin / 健全GM
    ASSERT_TRUE(tune.kp > 0 && tune.ti > 0);
}

// Coherence-weighted fit: a clean plant with several DISTURBANCE-corrupted points is
// recovered by down-weighting the low-coherence points (the onboard ETFE-style robustness
// that fixes the disturbed-yaw degeneracy). With coh=1 everywhere the fit is unchanged.
// コヒーレンス重みフィット: 外乱で汚れた点を低 coh で軽視し真のプラントを復元（yaw 退化の対処）。
TEST(Eskf, autotune_fit_coherence_weighting)
{
    const float b_true = 1.0f / 9.16e-6f;
    const float T_true = 0.025f, L_true = 0.006f;
    const float freqs_hz[] = {2, 3, 4.5f, 7, 10, 14, 20, 27, 35};
    sf::autotune::FreqPoint pts[9];
    for (int i = 0; i < 9; i++) {
        const float w = 2.0f * 3.14159265f * freqs_hz[i];
        const float nr = b_true * cosf(-w * L_true);
        const float ni = b_true * sinf(-w * L_true);
        const float dr = -w * w * T_true;     // jw(jwT+1) = -w^2 T + jw
        const float di = w;
        const float dd = dr * dr + di * di;
        pts[i].w  = w;
        pts[i].ur = 1.0f;  pts[i].ui = 0.0f;
        pts[i].yr = (nr * dr + ni * di) / dd;
        pts[i].yi = (ni * dr - nr * di) / dd;
        pts[i].coh = 1.0f;
    }
    // Corrupt the 3 lowest-freq points (the band a real yaw trim disturbance hits) with
    // gross errors, and flag them with LOW coherence (γ²≈0.05) — the off-tone SNR gate output.
    // 低周波3点をひどく汚し、低コヒーレンス(γ²≈0.05)を付与（オフ周波数点SNR判定の出力相当）。
    for (int i = 0; i < 3; i++) {
        pts[i].yr *= 4.0f; pts[i].yi += 8.0f;
        pts[i].coh = 0.05f;
    }

    // (a) WITHOUT the weight (force coh=1): the corrupted points pull the fit off truth.
    // (a) 重みなし(coh=1強制): 汚れた点がフィットを真値から引き離す。
    sf::autotune::FreqPoint pts_uw[9];
    for (int i = 0; i < 9; i++) { pts_uw[i] = pts[i]; pts_uw[i].coh = 1.0f; }
    sf::autotune::Plant p_uw{};
    sf::autotune::fitPlant(pts_uw, 9, b_true, p_uw);

    // (b) WITH the coherence weight: the fit RECOVERS the true plant from the clean points.
    // (b) 重みあり: clean な点から真のプラントを復元。
    sf::autotune::Plant p_w{};
    ASSERT_TRUE(sf::autotune::fitPlant(pts, 9, b_true, p_w));
    ASSERT_NEAR(p_w.b / b_true, 1.0f, 0.10f);
    ASSERT_NEAR(p_w.T, T_true, 0.008f);
    ASSERT_NEAR(p_w.L, L_true, 0.004f);
    // The weighted fit is strictly closer to the truth than the unweighted one.
    // 重み付きは重みなしより真値に近い。
    ASSERT_TRUE(fabsf(p_w.T - T_true) < fabsf(p_uw.T - T_true));
}

// Safety gate: an all-noise / failed-excitation sweep (every point low-coherence) must be
// REJECTED (fitPlant returns false), so the hands-free scheduled autotune never applies a
// garbage gain. The coh²-weighted residual alone would be misleadingly tiny here.
// 安全判定: 全点低コヒーレンス（励振失敗）の掃引は棄却（fitPlant=false）。ハンズフリー予約で
// ゴミゲインを適用しないため。coh²重み残差だけでは偽の小ささになる。
TEST(Eskf, autotune_fit_rejects_all_noise)
{
    const float b_true = 1.0f / 9.16e-6f, T_true = 0.025f, L_true = 0.006f;
    const float freqs_hz[] = {2, 3, 4.5f, 7, 10, 14, 20, 27, 35};
    sf::autotune::FreqPoint pts[9];
    for (int i = 0; i < 9; i++) {
        const float w = 2.0f * 3.14159265f * freqs_hz[i];
        const float nr = b_true * cosf(-w * L_true);
        const float ni = b_true * sinf(-w * L_true);
        const float dr = -w * w * T_true, di = w, dd = dr * dr + di * di;
        pts[i].w  = w;  pts[i].ur = 1.0f;  pts[i].ui = 0.0f;
        pts[i].yr = (nr * dr + ni * di) / dd;
        pts[i].yi = (ni * dr - nr * di) / dd;
        pts[i].coh = 0.02f;        // every tone disturbance-dominated (failed excitation)
    }
    sf::autotune::Plant p{};
    // Even though the data is geometrically perfect, near-zero coh ⇒ too few effective
    // points ⇒ REJECT (must NOT pass with a tiny weighted residual).
    ASSERT_TRUE(!sf::autotune::fitPlant(pts, 9, b_true, p));

    // And a sweep with only 3 trusted points (< the 3-param over-determination floor) is
    // also rejected, while 5 trusted points pass.
    // 信頼点3つ（3パラの優決定下限未満）も棄却、5つなら通過。
    for (int i = 0; i < 3; i++) pts[i].coh = 1.0f;       // 3 trusted
    sf::autotune::Plant p3{};
    ASSERT_TRUE(!sf::autotune::fitPlant(pts, 9, b_true, p3));
    for (int i = 3; i < 5; i++) pts[i].coh = 1.0f;       // now 5 trusted
    sf::autotune::Plant p5{};
    ASSERT_TRUE(sf::autotune::fitPlant(pts, 9, b_true, p5));
    ASSERT_NEAR(p5.b / b_true, 1.0f, 0.10f);
}

// =============================================================================
// Gyro-bias deviation clamp (EskfConfig::bg_deviation_max)
// ジャイロバイアス偏差クランプ
// =============================================================================

TEST(Eskf, eskf_gyro_bias_deviation_clamp)
{
    // A persistent yaw-rotated mag (a magnetic disturbance below the chi2 gate)
    // drags bg_z through the ATT-BG cross-covariance. The clamp must stop it at
    // nominal + bg_deviation_max — the bounded-damage contract for the rate loop.
    // 持続的にヨー回転した磁気（χ² 判定以下の磁気外乱）はATT-BGクロス共分散経由で
    // bg_z を引きずる。クランプは nominal + bg_deviation_max で止めること —
    // レートループへの被害有界化の契約。
    sf::EskfConfig cfg;
    cfg.use_mag = true;
    cfg.use_tof = false;
    cfg.use_baro = false;
    cfg.use_flow = false;
    cfg.bg_deviation_max = 0.02f;
    sf::EskfCore eskf;
    eskf.init(cfg);

    // Boot calibration seeds the nominal.
    // 起動校正がノミナルを初期値に設定する。
    const sf::math::Vec3 nominal(0.005f, -0.003f, 0.004f);
    eskf.setGyroBias(nominal);

    // Level rest with a SLOWLY ROTATING mag field (0.05 rad/s — e.g. a drifting
    // magnetic disturbance): the gyro says "not rotating", the mag says
    // "rotating" — the only consistent explanation the filter has is a gyro-bias
    // error, so bg_z gets dragged toward the rotation rate. (A CONSTANT mag
    // offset would NOT do this: with no other yaw reference the yaw state simply
    // absorbs it and the bias barely moves.) 0.05 rad/s exceeds the 0.02 clamp,
    // so the clamp must be what stops the drag.
    // 水平静止＋「ゆっくり回転し続ける」磁気（0.05 rad/s — 漂う磁気外乱を模擬）:
    // ジャイロは「回転していない」、磁気は「回転中」と言う — フィルタに残る整合的な
    // 説明はジャイロバイアス誤差のみで、bg_z が回転レートへ引きずられる。
    // （「一定の」磁気オフセットではこうならない: 他にヨー参照が無ければヨー状態が
    // 吸収しバイアスはほぼ動かない。）0.05 rad/s はクランプ 0.02 を超えるため、
    // 引きずりを止めるのはクランプでなければならない。
    const float disturb_rate = 0.05f;               // [rad/s] mag-field rotation
    const sf::math::Vec3 gyro(nominal);             // rest: raw gyro = true bias
    const sf::math::Vec3 accel(0, 0, -9.80665f);    // level rest specific force

    for (int i = 0; i < 40000; i++) {               // 100 s at 400 Hz
        eskf.predict(accel, gyro, 0.0025f);
        if (i % 16 == 0) {                          // mag at 25 Hz
            const float th = disturb_rate * static_cast<float>(i) * 0.0025f;
            const sf::math::Vec3 mag_rot(
                cosf(th) * cfg.mag_ref.x - sinf(th) * cfg.mag_ref.y,
                sinf(th) * cfg.mag_ref.x + cosf(th) * cfg.mag_ref.y,
                cfg.mag_ref.z);
            eskf.updateMag(mag_rot);
        }
    }

    const sf::math::Vec3 bg = eskf.getGyroBias();
    // The disturbance must have dragged the bias to the clamp boundary
    // (the coupling is real, and only the clamp stops it)...
    // 外乱はバイアスをクランプ境界まで引きずっているはず
    // （結合は実在し、止めるのはクランプのみ）…
    ASSERT_TRUE(fabsf(bg.z - nominal.z) > 0.015f);
    // ...but never past the deviation limit (+ float-rounding epsilon).
    // …しかし偏差上限（＋浮動小数の丸め分）を超えてはならない。
    ASSERT_TRUE(fabsf(bg.x - nominal.x) <= cfg.bg_deviation_max + 1e-5f);
    ASSERT_TRUE(fabsf(bg.y - nominal.y) <= cfg.bg_deviation_max + 1e-5f);
    ASSERT_TRUE(fabsf(bg.z - nominal.z) <= cfg.bg_deviation_max + 1e-5f);
}

// =============================================================================
// Main
// =============================================================================

// =============================================================================
// Data Stream wire-format tests — the byte layout is the contract with the PC
// parser (tools/log_analyzer/udp_capture.py); these assert the exact offsets
// and the XOR checksum the parser verifies.
// Data Stream 電文テスト — バイトレイアウトは PC 側パーサ（udp_capture.py）との
// 契約。パーサが検証するオフセットと XOR チェックサムを正確に assert する。
// =============================================================================

TEST(DataStreamWire, wire_unified_layout)
{
    using namespace sf::datastream;

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        samples[i].timestamp    = 1000u + static_cast<uint32_t>(i);
        samples[i].gyro[0]      = 0.5f;
        samples[i].accel[2]     = -9.8f;
        samples[i].quat[0]      = 1.0f;
        samples[i].gyro_bias[1] = 0.0123f;     // → int16 123
        samples[i].pos[2]       = -0.8f;
        samples[i].vel[0]       = 0.25f;
        samples[i].rate_ref[2]  = -1.234f;     // → int16 -1234
    }

    UnifiedPacketBuilder builder;
    builder.begin(7, samples);
    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    // Fixed part: header 4 + 8*80 + 8*28 + 8*6 + entry_count 1 + checksum 1 = 918.
    // 固定部: ヘッダ4 + 8*80 + 8*28 + 8*6 + entry_count 1 + checksum 1 = 918。
    ASSERT_TRUE(length == 4 + 8 * 80 + 8 * 28 + 8 * 6 + 1 + 1);

    // Header: pkt_id 0x50, seq=7 (LE u16), count=8 — udp_capture FMT_HEADER '<B H B'.
    ASSERT_TRUE(buf[0] == 0x50);
    ASSERT_TRUE(buf[1] == 7 && buf[2] == 0);
    ASSERT_TRUE(buf[3] == 8);

    // ImuEskf block starts at 4; sample 0 timestamp little-endian = 1000.
    uint32_t ts;
    memcpy(&ts, &buf[4], 4);
    ASSERT_TRUE(ts == 1000u);

    // PosVel block starts at 4 + 640 = 644 (udp_capture offset arithmetic).
    memcpy(&ts, &buf[644], 4);
    ASSERT_TRUE(ts == 1000u);
    float pos_z;
    memcpy(&pos_z, &buf[644 + 4 + 8], 4);
    ASSERT_NEAR(pos_z, -0.8f, 1e-6f);

    // RateRef block starts at 644 + 224 = 868; yaw int16 = −1234 (×1000).
    int16_t rate_yaw;
    memcpy(&rate_yaw, &buf[868 + 4], 2);
    ASSERT_TRUE(rate_yaw == -1234);

    // entry_count at 868 + 48 = 916; zero entries in this build.
    ASSERT_TRUE(buf[916] == 0);

    // Gyro bias quantization: 0.0123 × 10000 = 123 (int16 at imu offset 68+2).
    int16_t bias;
    memcpy(&bias, &buf[4 + 68 + 2], 2);
    ASSERT_TRUE(bias == 123);

    // XOR checksum: parser computes xor(buf[0..len-2]) == buf[len-1].
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(DataStreamWire, wire_unified_entries)
{
    using namespace sf::datastream;

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, samples);

    WireControl control = {};
    control.timestamp_us = 42;
    control.throttle     = 0.5f;
    ASSERT_TRUE(builder.addEntry(kPktControl, &control, sizeof(control)));

    WireCtrlRef ctrl_ref = {};
    ctrl_ref.flight_mode = 2;   // ALT_HOLD
    ASSERT_TRUE(builder.addEntry(kPktCtrlRef, &ctrl_ref, sizeof(ctrl_ref)));

    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    // entry_count = 2; first entry [id][size][payload] right after it.
    ASSERT_TRUE(buf[916] == 2);
    ASSERT_TRUE(buf[917] == kPktControl && buf[918] == sizeof(WireControl));
    uint32_t ts;
    memcpy(&ts, &buf[919], 4);
    ASSERT_TRUE(ts == 42u);

    // Second entry follows the first; CtrlRef data_size 51 selects v6 on the PC (v3 = 30, v5 = 50).
    // 2 つ目のエントリは 1 つ目の直後。CtrlRef の data_size 51 で PC は v6 を選ぶ（v3 = 30、v5 = 50）。
    const size_t second = 919 + sizeof(WireControl);
    ASSERT_TRUE(buf[second] == kPktCtrlRef && buf[second + 1] == 51);

    ASSERT_TRUE(length == 917 + 2 + sizeof(WireControl) + 2 + sizeof(WireCtrlRef) + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(DataStreamWire, wire_status_packet)
{
    using namespace sf::datastream;

    WireStatusPayload payload = {};
    payload.uptime_ms    = 5000;
    payload.voltage      = 4.1f;
    payload.flight_state = 1;
    payload.pid_gains[0] = 1.83e-4f;
    payload.current_ma   = 612.5f;

    uint8_t buf[64];
    const size_t length = buildStatusPacket(buf, 3, payload);

    // 57 bytes total — the size udp_capture.py expects for 0x4F with gains + current.
    ASSERT_TRUE(length == 57);
    ASSERT_TRUE(buf[0] == kPktStatus);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);

    float volt;
    memcpy(&volt, &buf[4 + 4], 4);
    ASSERT_NEAR(volt, 4.1f, 1e-6f);

    // current_ma is the LAST field (offset: header 4B + payload up to pid_gains
    // end = 4 + 48 = 52), so this assert also pins the wire-compat append point.
    float current;
    memcpy(&current, &buf[4 + 48], 4);
    ASSERT_NEAR(current, 612.5f, 1e-3f);
}

TEST(DataStreamWire, wire_quantize_saturation)
{
    using namespace sf::datastream;
    ASSERT_TRUE(quantize(10.0f, 10000.0f) == 32767);     // saturate high
    ASSERT_TRUE(quantize(-10.0f, 10000.0f) == -32767);   // saturate low
    ASSERT_TRUE(quantize(0.5f, 1000.0f) == 500);
}

// kPktDuty400 (0x4A) — 400Hz motor duty entry, the plant-input record for
// `sf sysid fit`. Mirrors DataStream::appendEntries()'s FIRST entry (which
// this test cannot call directly: data_stream.cpp pulls in ESP-IDF sockets
// and is not host-buildable), built here straight from the wire-layout
// helpers so a firmware-side wire change is caught before it reaches
// udp_capture.py.
// kPktDuty400（0x4A）— 400Hz モータduty エントリ（`sf sysid fit` のプラント
// 入力記録）。DataStream::appendEntries() の先頭エントリを模す（data_stream.cpp
// は ESP-IDF ソケットに依存しホストビルド不可のため直接は呼べない）。
// 電文レイアウトのヘルパから直接組み立て、ファーム側の電文変更を
// udp_capture.py に届く前に検出する。
TEST(DataStreamWire, wire_duty400_entry)
{
    using namespace sf::datastream;

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        for (int m = 0; m < 4; ++m) {
            samples[i].duty[m] = 0.1f * static_cast<float>(i + 1)
                                + 0.01f * static_cast<float>(m);
        }
    }

    UnifiedPacketBuilder builder;
    builder.begin(0, samples);

    WireDuty400 duty400[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        for (int m = 0; m < 4; ++m) {
            duty400[i].duty[m] = quantizeDuty(samples[i].duty[m]);
        }
    }
    static_assert(sizeof(duty400) == 64, "wire drift");
    ASSERT_TRUE(builder.addEntry(kPktDuty400, duty400, sizeof(duty400)));

    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    // entry_count = 1; the duty400 entry is FIRST, right after it (offset 916/917).
    ASSERT_TRUE(buf[916] == 1);
    ASSERT_TRUE(buf[917] == kPktDuty400 && buf[918] == 64);

    // Sample 0, motor FR (m=0): duty = 0.1*1 + 0 = 0.10.
    uint16_t d0_fr;
    memcpy(&d0_fr, &buf[919], 2);
    ASSERT_TRUE(d0_fr == quantizeDuty(samples[0].duty[0]));

    // Sample 7 (last), motor FL (m=3): offset 919 + 7*8 + 3*2.
    uint16_t d7_fl;
    memcpy(&d7_fl, &buf[919 + 7 * 8 + 3 * 2], 2);
    ASSERT_TRUE(d7_fl == quantizeDuty(samples[7].duty[3]));

    ASSERT_TRUE(length == 917 + 2 + 64 + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(DataStreamWire, wire_quantize_duty_saturation)
{
    using namespace sf::datastream;
    ASSERT_TRUE(quantizeDuty(-0.5f) == 0);        // duty never negative -> clamp low
    ASSERT_TRUE(quantizeDuty(1.5f) == 65535);     // clamp high
    ASSERT_TRUE(quantizeDuty(0.5f) == 32768);     // round(0.5*65535=32767.5)
}

// kPktCtrlOutput400 (0x4B) — 400Hz pre-mixer commanded thrust+torque, the
// mixer-agnostic plant input for `sf sysid fit`/`rate-fit`. Mirrors
// wire_duty400_entry's approach (data_stream.cpp is not host-buildable).
// kPktCtrlOutput400（0x4B）— ミキサー手前の指令推力＋トルク（400Hz）。
// `sf sysid fit`/`rate-fit` のミキサー非依存なプラント入力。
// wire_duty400_entry と同じ手法（data_stream.cpp はホストビルド不可）。
TEST(DataStreamWire, wire_ctrl_output400_entry)
{
    using namespace sf::datastream;

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        samples[i].thrust = 0.1f * static_cast<float>(i + 1);
        for (int a = 0; a < 3; ++a) {
            samples[i].torque[a] = 0.01f * static_cast<float>(i + 1)
                                  + 0.001f * static_cast<float>(a);
        }
    }

    UnifiedPacketBuilder builder;
    builder.begin(0, samples);

    WireControlOutput400 ctrl_output400[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        ctrl_output400[i].thrust = samples[i].thrust;
        for (int a = 0; a < 3; ++a) {
            ctrl_output400[i].torque[a] = samples[i].torque[a];
        }
    }
    static_assert(sizeof(ctrl_output400) == 128, "wire drift");
    ASSERT_TRUE(builder.addEntry(kPktCtrlOutput400, ctrl_output400, sizeof(ctrl_output400)));

    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    // entry_count = 1; ctrl_output400 is the only entry, right after it
    // (offset 916/917), same convention as wire_duty400_entry.
    ASSERT_TRUE(buf[916] == 1);
    ASSERT_TRUE(buf[917] == kPktCtrlOutput400 && buf[918] == 128);

    // Sample 0, thrust: 0.1*1 = 0.10.
    float s0_thrust;
    memcpy(&s0_thrust, &buf[919], 4);
    ASSERT_TRUE(s0_thrust == samples[0].thrust);

    // Sample 7 (last), torque[2] (yaw): offset 919 + 7*16 + 4 + 2*4.
    float s7_torque_yaw;
    memcpy(&s7_torque_yaw, &buf[919 + 7 * 16 + 4 + 2 * 4], 4);
    ASSERT_TRUE(s7_torque_yaw == samples[7].torque[2]);

    ASSERT_TRUE(length == 917 + 2 + 128 + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

// kPktFlightPhase400 (0x4C) — 400Hz flight_state + flip phase/result/angle, and
// kPktFlightFlags (0x4D) — 50Hz pilot buttons / readiness flags. Same approach
// as wire_duty400_entry (data_stream.cpp is not host-buildable): pack with the
// wire structs and check the byte layout the PC side (udp_capture.py) decodes.
// kPktFlightPhase400（0x4C）— 400Hz の飛行状態＋フリップのフェーズ/結果/角度、
// kPktFlightFlags（0x4D）— 50Hz の操縦ボタン/準備フラグ。wire_duty400_entry と
// 同じ手法（data_stream.cpp はホストビルド不可）: 電文構造体で詰め、PC 側
// （udp_capture.py）が復号するバイト配置を検査する。
TEST(DataStreamWire, wire_flight_phase_and_flags_entries)
{
    using namespace sf::datastream;

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, samples);

    WireFlightPhase400 phase400[kSamplesPerPacket] = {};
    for (int i = 0; i < kSamplesPerPacket; ++i) {
        phase400[i].flight_state = 7;                       // FLIP
        phase400[i].flip_phase   = static_cast<uint8_t>(i % 6);
        phase400[i].flip_result  = 3;                       // AbortedGyroLimit
        phase400[i].flip_phi     = quantizeFlipPhi(0.5f * static_cast<float>(i));
    }
    static_assert(sizeof(phase400) == 40, "wire drift");
    ASSERT_TRUE(builder.addEntry(kPktFlightPhase400, phase400, sizeof(phase400)));

    WireFlightFlags flags = {};
    flags.timestamp_us      = 123456;
    flags.pilot_buttons     = kPilotButtonArm | kPilotButtonFlip;
    flags.status_flags      = kFlagFlipReady | kFlagAttitudeVerified;
    flags.flip_block_reason = 9;
    flags.arm_block         = 6;
    ASSERT_TRUE(builder.addEntry(kPktFlightFlags, &flags, sizeof(flags)));

    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    // Fixed part ends at 916; entry_count = 2; phase entry [id][size=40][40B];
    // flags entry [id][size=8][8B]; checksum last.
    ASSERT_TRUE(buf[916] == 2);
    ASSERT_TRUE(buf[917] == kPktFlightPhase400 && buf[918] == 40);
    // Sample 3: phase = 3, phi = round(1.5 * 1000) = 1500 (int16 LE at +3).
    // サンプル 3: phase = 3、phi = round(1.5×1000) = 1500（+3 に int16 LE）。
    const int base3 = 919 + 3 * 5;
    ASSERT_TRUE(buf[base3 + 0] == 7 && buf[base3 + 1] == 3 && buf[base3 + 2] == 3);
    int16_t phi3;
    memcpy(&phi3, &buf[base3 + 3], 2);
    ASSERT_TRUE(phi3 == 1500);

    const int flags_at = 919 + 40;
    ASSERT_TRUE(buf[flags_at] == kPktFlightFlags && buf[flags_at + 1] == 8);
    uint32_t ts;
    memcpy(&ts, &buf[flags_at + 2], 4);
    ASSERT_TRUE(ts == 123456);
    ASSERT_TRUE(buf[flags_at + 6] == 0x03 && buf[flags_at + 7] == 0x05);
    ASSERT_TRUE(buf[flags_at + 8] == 9 && buf[flags_at + 9] == 6);

    ASSERT_TRUE(length == flags_at + 10 + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(DataStreamWire, wire_quantize_flip_phi_saturation)
{
    using namespace sf::datastream;
    ASSERT_TRUE(quantizeFlipPhi(6.283f) == 6283);       // one full turn
    ASSERT_TRUE(quantizeFlipPhi(1000.0f) == 32767);     // saturate, not wrap / 巻き戻らず飽和
    ASSERT_TRUE(quantizeFlipPhi(-1000.0f) == -32767);
}

// Worst case: every entry the firmware can emit in one packet must fit under
// kUnifiedMaxSize, otherwise addEntry() drops the LAST one (mag) without a warning —
// see the kUnifiedMaxSize doc. Sizes mirror DataStream::appendEntries().
// 最悪ケース: 1 パケットにファームが積み得る全エントリが kUnifiedMaxSize に収まる
// こと。収まらないと addEntry() が最後（mag）を警告なしに弾く。サイズは
// DataStream::appendEntries() と対応。
TEST(DataStreamWire, wire_unified_worst_case_fits)
{
    using namespace sf::datastream;
    constexpr size_t kEntryHeader = 2;
    constexpr size_t kFixedPart   = 917;   // header + 8 blocks + entry_count
    constexpr size_t kDuty        = kEntryHeader + sizeof(WireDuty400) * kSamplesPerPacket;
    constexpr size_t kCtrlOutput  = kEntryHeader + sizeof(WireControlOutput400) * kSamplesPerPacket;
    constexpr size_t kPhase       = kEntryHeader + sizeof(WireFlightPhase400) * kSamplesPerPacket;
    constexpr size_t kFlags       = kEntryHeader + sizeof(WireFlightFlags);
    constexpr size_t kToFSilence  = kEntryHeader + sizeof(WireToFSilence);
    constexpr size_t kControl     = kEntryHeader + sizeof(WireControl);
    constexpr size_t kCtrlRef     = kEntryHeader + sizeof(WireCtrlRef);
    constexpr size_t kFlow        = (kEntryHeader + sizeof(WireFlow)) * kMaxFlowEntriesPerPacket;   // the per-packet cap / 1 パケットの上限
    constexpr size_t kTof         = (kEntryHeader + sizeof(WireTof)) * 2;   // bottom + front
    constexpr size_t kBaro        = kEntryHeader + sizeof(WireBaro);
    constexpr size_t kBaroHeight  = kEntryHeader + sizeof(WireBaroHeight);
    constexpr size_t kMag         = kEntryHeader + sizeof(WireMag);
    constexpr size_t kChecksum    = 1;
    constexpr size_t kTotal = kFixedPart + kDuty + kCtrlOutput + kPhase + kFlags + kToFSilence + kControl +
                              kCtrlRef + kFlow + kTof + kBaro + kBaroHeight + kMag + kChecksum;
    printf("\n    worst-case unified packet: %zu B, cap %zu B, margin %zu B\n",
           kTotal, kUnifiedMaxSize, kUnifiedMaxSize - kTotal);
    ASSERT_TRUE(kTotal <= kUnifiedMaxSize);
    ASSERT_TRUE(kTotal == kUnifiedWorstCaseBytes);   // this list and the header's compile-time sum agree / この一覧とヘッダのコンパイル時の合計が一致

    // The same worst case built through the real builder: every addEntry() must be accepted and the
    // datagram must stay within the cap (an entry that does not fit is DROPPED, with no warning on the wire).
    // 同じ最悪ケースを実際のビルダで組む: 全 addEntry() が受理され、データグラムが上限内に収まること
    // （収まらないエントリは回線上では通知されずに捨てられる）。
    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, samples);
    uint8_t payload[sizeof(WireControlOutput400) * kSamplesPerPacket] = {};
    ASSERT_TRUE(builder.addEntry(kPktDuty400, payload, sizeof(WireDuty400) * kSamplesPerPacket));
    ASSERT_TRUE(builder.addEntry(kPktCtrlOutput400, payload, sizeof(WireControlOutput400) * kSamplesPerPacket));
    ASSERT_TRUE(builder.addEntry(kPktFlightPhase400, payload, sizeof(WireFlightPhase400) * kSamplesPerPacket));
    ASSERT_TRUE(builder.addEntry(kPktFlightFlags, payload, sizeof(WireFlightFlags)));
    ASSERT_TRUE(builder.addEntry(kPktToFSilence, payload, sizeof(WireToFSilence)));
    ASSERT_TRUE(builder.addEntry(kPktControl, payload, sizeof(WireControl)));
    ASSERT_TRUE(builder.addEntry(kPktCtrlRef, payload, sizeof(WireCtrlRef)));
    for (size_t flow = 0; flow < kMaxFlowEntriesPerPacket; ++flow) {
        ASSERT_TRUE(builder.addEntry(kPktFlow, payload, sizeof(WireFlow)));
    }
    ASSERT_TRUE(builder.addEntry(kPktTofBottom, payload, sizeof(WireTof)));
    ASSERT_TRUE(builder.addEntry(kPktTofFront, payload, sizeof(WireTof)));
    ASSERT_TRUE(builder.addEntry(kPktBaro, payload, sizeof(WireBaro)));
    ASSERT_TRUE(builder.addEntry(kPktBaroHeight, payload, sizeof(WireBaroHeight)));
    ASSERT_TRUE(builder.addEntry(kPktMag, payload, sizeof(WireMag)));
    const size_t length = builder.finish();
    ASSERT_TRUE(length == kTotal);
    ASSERT_TRUE(length <= kUnifiedMaxSize);
}

// The 50 Hz control-reference entry is the 51-byte v6 layout: its first 30 bytes are the v3 layout the PC decodes for older
// firmware and its first 50 bytes are v5 (alt_setpoint at offset 30), so the PC picks the version by data_size.
// 50 Hz の制御目標エントリは 51 バイトの v6: 先頭 30 バイトは PC が旧ファームのために復号する v3、先頭 50 バイトは v5
// （alt_setpoint はオフセット 30）。PC は data_size で版を選ぶ。
TEST(DataStreamWire, wire_ctrl_ref_v6_layout)
{
    using namespace sf::datastream;
    static_assert(offsetof(WireCtrlRef, thrust_excitation) == 5, "the byte V3 called reserved");
    static_assert(offsetof(WireCtrlRef, total_thrust) == 10, "v3 layout");
    static_assert(offsetof(WireCtrlRef, motor_duty) == 14, "v3 layout");
    static_assert(offsetof(WireCtrlRef, alt_setpoint) == 30, "v5 starts after the 30 bytes of v3");
    static_assert(offsetof(WireCtrlRef, pos_setpoint_y) == 46, "v5 ends at 50");
    static_assert(offsetof(WireCtrlRef, thrust_excitation_amplitude) == 50, "v6 appends one byte");
    static_assert(kThrustExcitationStateMask == 0x07 && kThrustExcitationWaveformShift == 3, "packing of the state byte");
    ASSERT_TRUE(static_cast<uint8_t>(sf::ThrustExcitationState::RampDown) <= kThrustExcitationStateMask);
}

// The unified packet for every number of flow samples that the 8-deep flow ring can hand to one packet (2 at the nominal 50 Hz; a
// late TelemetryTask drains up to 8 at once): the real builder, all other entries at their maximum. It prints the table and asserts the
// part that the design needs: the nominal 2 and a late drain of up to 6 fit; at 7 and 8 the last entries (mag first, then the barometric height) do not.
// 8 深さのフローのリングが 1 つのパケットへ渡しうる全てのフロー標本数（公称 50 Hz で 2 件、遅れた TelemetryTask は一度に最大 8 件を
// 排出する）の統合パケット: 実際のビルダで、ほかのエントリは最大。表を出し、設計が要る部分を検査する: 公称の 2 件と、遅れによる 6 件までは
// 収まり、7 件と 8 件では最後のエントリ（磁気、次に気圧高度）が収まらない。
TEST(DataStreamWire, wire_unified_packet_size_by_flow_samples)
{
    using namespace sf::datastream;
    constexpr size_t kFlowRingDepth = 8;   // topics.hpp: log_flow RingBuffer 8
    size_t most_that_fit = 0;
    printf("\n    flow samples | packet bytes | accepted entries (cap %zu B)\n", kUnifiedMaxSize);
    for (size_t flows = 0; flows <= kFlowRingDepth; ++flows) {
        sf::LogStreamSample samples[kSamplesPerPacket] = {};
        UnifiedPacketBuilder builder;
        builder.begin(0, samples);
        uint8_t payload[sizeof(WireControlOutput400) * kSamplesPerPacket] = {};
        size_t accepted = 0;
        accepted += builder.addEntry(kPktDuty400, payload, sizeof(WireDuty400) * kSamplesPerPacket);
        accepted += builder.addEntry(kPktCtrlOutput400, payload, sizeof(WireControlOutput400) * kSamplesPerPacket);
        accepted += builder.addEntry(kPktFlightPhase400, payload, sizeof(WireFlightPhase400) * kSamplesPerPacket);
        accepted += builder.addEntry(kPktFlightFlags, payload, sizeof(WireFlightFlags));
        accepted += builder.addEntry(kPktToFSilence, payload, sizeof(WireToFSilence));
        accepted += builder.addEntry(kPktControl, payload, sizeof(WireControl));
        accepted += builder.addEntry(kPktCtrlRef, payload, sizeof(WireCtrlRef));
        for (size_t flow = 0; flow < flows; ++flow) {
            accepted += builder.addEntry(kPktFlow, payload, sizeof(WireFlow));
        }
        accepted += builder.addEntry(kPktTofBottom, payload, sizeof(WireTof));
        accepted += builder.addEntry(kPktTofFront, payload, sizeof(WireTof));
        accepted += builder.addEntry(kPktBaro, payload, sizeof(WireBaro));
        accepted += builder.addEntry(kPktBaroHeight, payload, sizeof(WireBaroHeight));
        accepted += builder.addEntry(kPktMag, payload, sizeof(WireMag));
        const size_t length = builder.finish();
        const size_t offered = 12 + flows;
        printf("    %12zu | %12zu | %zu of %zu\n", flows, length, accepted, offered);
        ASSERT_TRUE(length <= kUnifiedMaxSize);
        if (accepted == offered) {
            most_that_fit = flows;
        }
    }
    ASSERT_TRUE(most_that_fit >= 6);
}

// A stand-in for the log_flow ring: oldest first, read() returns false when empty (the sf::Topic ring behaves so; its
// drop-oldest overflow is not needed here because the test stays within 8 samples).
// log_flow リングの代役: 古い順、空なら read() が false（sf::Topic のリングも同じ。8 件以内で試すので、
// 満杯時の最古捨ては要らない）。
struct FakeFlowRing {
    std::vector<sf::FlowData> samples;
    size_t next = 0;
    bool read(sf::FlowData& out)
    {
        if (next >= samples.size()) {
            return false;
        }
        out = samples[next++];
        return true;
    }
    size_t left() const { return samples.size() - next; }
};

// Eight flow samples waiting (a TelemetryTask that ran 60 ms late): the first packet takes the 4 oldest, the second the next 4;
// the time order holds across the two; every packet still carries all its barometer/magnetometer entries; no entry is dropped.
// フロー 8 件が溜まった状態（TelemetryTask が 60 ms 遅れた）: 1 個目は古い 4 件、2 個目は次の 4 件を載せる。2 個をまたいで
// 時刻の順が保たれ、どのパケットも気圧・磁気のエントリを全部載せ、落ちるエントリは 0。
TEST(DataStreamWire, wire_flow_entries_are_capped_per_packet)
{
    using namespace sf::datastream;
    constexpr size_t kBacklog = 8;   // topics.hpp: log_flow RingBuffer 8
    FakeFlowRing ring;
    for (size_t i = 0; i < kBacklog; ++i) {
        sf::FlowData sample = {};
        sample.timestamp = 1000 + 10000 * static_cast<uint32_t>(i);   // 100 Hz
        sample.dx = static_cast<int16_t>(i);
        ring.samples.push_back(sample);
    }
    size_t drops = 0;
    uint32_t last_timestamp = 0;
    for (int packet = 0; packet < 2; ++packet) {
        sf::LogStreamSample samples[kSamplesPerPacket] = {};
        UnifiedPacketBuilder builder;
        builder.begin(static_cast<uint16_t>(packet), samples);
        uint8_t payload[sizeof(WireControlOutput400) * kSamplesPerPacket] = {};
        drops += !builder.addEntry(kPktDuty400, payload, sizeof(WireDuty400) * kSamplesPerPacket);
        drops += !builder.addEntry(kPktCtrlOutput400, payload, sizeof(WireControlOutput400) * kSamplesPerPacket);
        drops += !builder.addEntry(kPktFlightPhase400, payload, sizeof(WireFlightPhase400) * kSamplesPerPacket);
        drops += !builder.addEntry(kPktFlightFlags, payload, sizeof(WireFlightFlags));
        drops += !builder.addEntry(kPktToFSilence, payload, sizeof(WireToFSilence));
        drops += !builder.addEntry(kPktControl, payload, sizeof(WireControl));
        drops += !builder.addEntry(kPktCtrlRef, payload, sizeof(WireCtrlRef));
        const size_t entries_before_flow = 7;

        const FlowAppendResult result = appendFlowEntries(builder, ring);
        ASSERT_TRUE(result.appended == kMaxFlowEntriesPerPacket && result.rejected == 0);
        drops += result.rejected;

        drops += !builder.addEntry(kPktTofBottom, payload, sizeof(WireTof));
        drops += !builder.addEntry(kPktTofFront, payload, sizeof(WireTof));
        drops += !builder.addEntry(kPktBaro, payload, sizeof(WireBaro));
        drops += !builder.addEntry(kPktBaroHeight, payload, sizeof(WireBaroHeight));
        drops += !builder.addEntry(kPktMag, payload, sizeof(WireMag));   // the entry that used to be lost / 以前は失われていたエントリ
        const size_t length = builder.finish();
        const uint8_t* buf = builder.buffer();
        ASSERT_TRUE(length <= kUnifiedMaxSize);
        ASSERT_TRUE(buf[kUnifiedFixedBytes - 1] == entries_before_flow + kMaxFlowEntriesPerPacket + 5);   // entry_count

        // Walk the entries and check the flow timestamps rise with no gap and no repeat.
        // エントリをたどり、フローの時刻が欠けも重複もなく増えることを検査する。
        size_t at = kUnifiedFixedBytes;
        size_t flows_seen = 0;
        while (at + 1 < length - 1) {
            const uint8_t id = buf[at];
            const uint8_t size = buf[at + 1];
            if (id == kPktFlow) {
                uint32_t timestamp;
                memcpy(&timestamp, &buf[at + 2], sizeof(timestamp));
                ASSERT_TRUE(timestamp > last_timestamp);
                ASSERT_TRUE(timestamp == 1000 + 10000 * static_cast<uint32_t>(packet * kMaxFlowEntriesPerPacket + flows_seen));
                last_timestamp = timestamp;
                ++flows_seen;
            }
            at += 2 + size;
        }
        ASSERT_TRUE(flows_seen == kMaxFlowEntriesPerPacket);
        ASSERT_TRUE(at == length - 1);   // the entries end exactly at the checksum / エントリはチェックサムの直前でちょうど終わる
    }
    ASSERT_TRUE(drops == 0);
    ASSERT_TRUE(ring.left() == 0);

    // The ring drains faster than it fills: 4 leave per 20 ms packet, 2 arrive (100 Hz).
    // リングは溜まる速さより速く空く: 20 ms のパケットごとに 4 件出て、2 件入る（100 Hz）。
    constexpr size_t kArrivalsPerPacket = 2;
    static_assert(kMaxFlowEntriesPerPacket > kArrivalsPerPacket, "the cap must outpace the arrival of flow samples");
}

// The 50 Hz ToF-silence entry (0x4E): 19 bytes, field order as the PC side (udp_capture.py FMT_TOF_SILENCE
// '<I3f3B') decodes it, the flag bits distinct.
// 50 Hz の ToF 出力停止エントリ（0x4E）: 19 バイト、フィールド順は PC 側（udp_capture.py の FMT_TOF_SILENCE
// '<I3f3B'）のデコードと同じ。フラグのビットは互いに異なる。
TEST(DataStreamWire, wire_tof_silence_entry)
{
    using namespace sf::datastream;
    static_assert(sizeof(WireToFSilence) == 19, "wire drift");
    static_assert((kToFFlagSilent | kToFFlagAltitudeReliable | kToFFlagInvalidStuck | kToFFlagStatusStale) == 0x0F,
                  "the four flag bits must be distinct");

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, samples);
    WireToFSilence entry = {};
    entry.timestamp_us         = 654321;
    entry.vertical_velocity_up = -0.4f;
    entry.vertical_rise_m      = 0.25f;
    entry.descent_thrust_ratio = 0.95f;
    entry.tof_flags            = kToFFlagSilent | kToFFlagInvalidStuck;
    entry.tof_reason           = 2;   // InvalidStuck
    entry.mode_block           = 1;   // TofSilent
    ASSERT_TRUE(builder.addEntry(kPktToFSilence, &entry, sizeof(entry)));
    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    ASSERT_TRUE(buf[916] == 1);   // entry_count / エントリ数
    ASSERT_TRUE(buf[917] == kPktToFSilence && buf[918] == 19);
    uint32_t timestamp;
    float values[3];
    memcpy(&timestamp, &buf[919], 4);
    memcpy(values, &buf[923], 12);
    ASSERT_TRUE(timestamp == 654321);
    ASSERT_TRUE(values[0] == -0.4f && values[1] == 0.25f && values[2] == 0.95f);
    ASSERT_TRUE(buf[935] == 0x05 && buf[936] == 2 && buf[937] == 1);
    ASSERT_TRUE(length == 919 + 19 + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

// The 50 Hz barometric-height entry (0x52): 15 bytes, field order as the PC side (udp_capture.py FMT_BARO_HEIGHT
// '<I2fHB') decodes it. The raw baro entry (0x45) keeps its 12 bytes.
// 50 Hz の気圧高度エントリ（0x52）: 15 バイト、フィールド順は PC 側（udp_capture.py の FMT_BARO_HEIGHT
// '<I2fHB'）のデコードと同じ。生の baro エントリ（0x45）は 12 バイトのまま。
TEST(DataStreamWire, wire_baro_height_entry)
{
    using namespace sf::datastream;
    static_assert(sizeof(WireBaroHeight) == 15, "wire drift");
    static_assert(sizeof(WireBaro) == 12, "the raw baro entry stays as it is / 生の baro エントリは変えない");
    static_assert(kPktBaroHeight == 0x52 && kPktBaroHeight > kPktTextLog, "0x52 follows the ids in use / 0x52 は使用中の id の次");

    sf::LogStreamSample samples[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, samples);
    WireBaroHeight entry = {};
    entry.timestamp_us     = 777777;
    entry.height_m         = 0.75f;
    entry.offset_m         = -0.5f;
    entry.offset_age_decis = 123;
    entry.flags            = 0x03;
    ASSERT_TRUE(builder.addEntry(kPktBaroHeight, &entry, sizeof(entry)));
    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    ASSERT_TRUE(buf[916] == 1);   // entry_count / エントリ数
    ASSERT_TRUE(buf[917] == 0x52 && buf[918] == 15);
    uint32_t timestamp;
    float values[2];
    uint16_t age;
    memcpy(&timestamp, &buf[919], 4);
    memcpy(values, &buf[923], 8);
    memcpy(&age, &buf[931], 2);
    ASSERT_TRUE(timestamp == 777777);
    ASSERT_TRUE(values[0] == 0.75f && values[1] == -0.5f);
    ASSERT_TRUE(age == 123 && buf[933] == 0x03);
    ASSERT_TRUE(length == 919 + 15 + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

// The UWB entry (0x53): 37 bytes, field order as the PC side (udp_capture.py FMT_UWB '<I3hHH8H3BHH') decodes it;
// lengths in millimetres, rounded and saturated.
// UWB のエントリ（0x53）: 37 バイト、フィールド順は PC 側（udp_capture.py の FMT_UWB '<I3hHH8H3BHH'）のデコードと同じ。
// 長さは mm で、四捨五入し、端で飽和する。
TEST(DataStreamWire, wire_uwb_entry)
{
    using namespace sf::datastream;
    static_assert(offsetof(WireUwb, position_mm) == 4 && offsetof(WireUwb, distance_mm) == 14, "wire drift");
    static_assert(offsetof(WireUwb, flags) == 30 && offsetof(WireUwb, cycle_ms) == 33, "wire drift");
    static_assert(kPktUwb == 0x53 && kPktUwb > kPktBaroHeight, "0x53 follows the ids in use / 0x53 は使用中の id の次");

    sf::UwbMeasurement measurement = {};
    measurement.timestamp        = 555555;
    measurement.position_room[0] = 1.2346f;
    measurement.position_room[1] = -0.5004f;
    measurement.position_room[2] = 100.0f;    // beyond int16 millimetres / int16 の mm を超える
    measurement.sigma_m          = 0.05f;
    measurement.residual_m       = 100.0f;    // beyond uint16 millimetres / uint16 の mm を超える
    measurement.distance_m[0]    = 2.5f;
    measurement.distance_m[1]    = -0.02f;    // answered, but the antenna delay is not removed / 応答あり、アンテナ遅延を引く前
    measurement.distance_m[7]    = 3.0f;
    measurement.anchors_used     = 3;
    measurement.excluded_mask    = 0x80;
    measurement.cycle_ms         = 35;
    measurement.solve_us         = 1500;
    measurement.valid            = true;
    measurement.fixed_height     = true;

    const WireUwb entry = makeWireUwb(measurement);
    ASSERT_EQ(entry.timestamp_us, 555555u);
    ASSERT_EQ(entry.position_mm[0], 1235);
    ASSERT_EQ(entry.position_mm[1], -500);
    ASSERT_EQ(entry.position_mm[2], 32767);
    ASSERT_EQ(entry.sigma_mm, 50);
    ASSERT_EQ(entry.residual_mm, 65535);
    ASSERT_EQ(entry.distance_mm[0], 2500);
    ASSERT_EQ(entry.distance_mm[1], 1);       // never 0 when the anchor answered / 応答があれば 0 にしない
    ASSERT_EQ(entry.distance_mm[2], 0);       // no answer / 応答なし
    ASSERT_EQ(entry.distance_mm[7], 3000);
    ASSERT_EQ(entry.flags, kUwbFlagValid | kUwbFlagFixedHeight);
    ASSERT_EQ(entry.anchors_used, 3);
    ASSERT_EQ(entry.excluded_mask, 0x80);
    ASSERT_EQ(entry.cycle_ms, 35);
    ASSERT_EQ(entry.solve_us, 1500);
    ASSERT_EQ(saturate<int16_t>(-1e9f), -32768);
    ASSERT_EQ(saturate<uint16_t>(std::nanf("")), 0);
}

// The UWB entry goes in last. With the 2 flow samples of an undelayed TelemetryTask it fits next to every other entry;
// with 4 it is refused, the packet stays valid, and the entry waits for the next packet (DataStream::appendEntries).
// UWB のエントリは最後に積む。遅れのない TelemetryTask のフロー 2 件なら、他の全エントリと並んで収まる。4 件では拒否され、
// パケットは有効なまま、エントリは次のパケットに回る（DataStream::appendEntries）。
TEST(DataStreamWire, wire_uwb_entry_fits_a_nominal_packet_and_waits_otherwise)
{
    using namespace sf::datastream;
    for (const size_t flows : {kNominalFlowEntriesPerPacket, kMaxFlowEntriesPerPacket}) {
        sf::LogStreamSample samples[kSamplesPerPacket] = {};
        UnifiedPacketBuilder builder;
        builder.begin(0, samples);
        uint8_t payload[sizeof(WireControlOutput400) * kSamplesPerPacket] = {};
        ASSERT_TRUE(builder.addEntry(kPktDuty400, payload, sizeof(WireDuty400) * kSamplesPerPacket));
        ASSERT_TRUE(builder.addEntry(kPktCtrlOutput400, payload, sizeof(WireControlOutput400) * kSamplesPerPacket));
        ASSERT_TRUE(builder.addEntry(kPktFlightPhase400, payload, sizeof(WireFlightPhase400) * kSamplesPerPacket));
        ASSERT_TRUE(builder.addEntry(kPktFlightFlags, payload, sizeof(WireFlightFlags)));
        ASSERT_TRUE(builder.addEntry(kPktToFSilence, payload, sizeof(WireToFSilence)));
        ASSERT_TRUE(builder.addEntry(kPktControl, payload, sizeof(WireControl)));
        ASSERT_TRUE(builder.addEntry(kPktCtrlRef, payload, sizeof(WireCtrlRef)));
        for (size_t flow = 0; flow < flows; ++flow) {
            ASSERT_TRUE(builder.addEntry(kPktFlow, payload, sizeof(WireFlow)));
        }
        ASSERT_TRUE(builder.addEntry(kPktTofBottom, payload, sizeof(WireTof)));
        ASSERT_TRUE(builder.addEntry(kPktTofFront, payload, sizeof(WireTof)));
        ASSERT_TRUE(builder.addEntry(kPktBaro, payload, sizeof(WireBaro)));
        ASSERT_TRUE(builder.addEntry(kPktBaroHeight, payload, sizeof(WireBaroHeight)));
        ASSERT_TRUE(builder.addEntry(kPktMag, payload, sizeof(WireMag)));
        const bool fits = (flows == kNominalFlowEntriesPerPacket);
        ASSERT_EQ(builder.addEntry(kPktUwb, payload, sizeof(WireUwb)), fits);
        ASSERT_EQ(builder.finish(), fits ? kUnifiedNominalWithUwbBytes : kUnifiedWorstCaseBytes);
    }
}

// Status packet v4: v3 prefix byte-identical (an older reader decodes it), the extension appended at offset 56,
// total 224 B, every field at the offset udp_capture.py's struct format reads it from.
// ステータスパケット v4: v3 の先頭部分はバイト単位で同一（旧い読み手がデコードできる）、拡張部は offset 56 から、
// 全長 224 B、各項目は udp_capture.py の struct 書式が読む offset にある。
TEST(DataStreamWire, wire_status_packet_v4)
{
    using namespace sf::datastream;
    WireStatusPayload payload = {};
    payload.uptime_ms    = 5000;
    payload.voltage      = 4.1f;
    payload.current_ma   = 612.5f;
    WireStatusV4Extension extension = {};
    extension.tof_bottom = toWireToFDiagnostic(0, 2.5f, 0.125f, 3.0f);
    extension.tof_front  = toWireToFDiagnostic(255, 0.0f, 0.0f, 0.0f);
    sf::LoopTiming imu_timing = {};
    imu_timing.cycles = 1000; imu_timing.period_max_us = 2600; imu_timing.late_count = 2;
    imu_timing.busy_max_us = 900; imu_timing.over_budget_count = 1; imu_timing.last_late_us = 777;
    imu_timing.armed_cycles = 400; imu_timing.armed_period_max_us = 2550; imu_timing.armed_late_count = 1;
    imu_timing.armed_busy_max_us = 800; imu_timing.armed_over_budget_count = 0;
    extension.imu_loop = toWire(imu_timing);
    sf::LoopTiming control_timing = {};
    control_timing.cycles = 999;
    extension.control_loop = toWire(control_timing);
    sf::NonFiniteStatus nonfinite = {};
    nonfinite.checked_cycles = 400; nonfinite.detected_cycles = 3; nonfinite.first_us = 123456; nonfinite.first_stage = 2;
    for (size_t stage = 0; stage < sf::kNonFiniteStageCount; ++stage) {
        nonfinite.stage_count[stage] = static_cast<uint32_t>(10 + stage);
    }
    extension.nonfinite = toWire(nonfinite);
    extension.link.log_stream_overflow_count = 11;
    extension.link.send_drops = 12;
    extension.link.entry_drops = 13;
    extension.link.text_dropped_lines = 14;

    uint8_t v3[64];
    const size_t v3_length = buildStatusPacket(v3, 7, payload);
    uint8_t v4[kStatusV4PacketSize];
    const size_t length = buildStatusPacketV4(v4, 7, payload, extension);
    ASSERT_TRUE(length == 224 && length == kStatusV4PacketSize);
    ASSERT_TRUE(xorChecksum(v4, length - 1) == v4[length - 1]);
    // v1-v3 compatibility: the first 56 bytes (header + payload) equal the v3 packet's.
    // v1〜v3 との互換: 先頭 56 バイト（ヘッダ＋ペイロード）は v3 パケットと同じ。
    ASSERT_TRUE(v3_length == 57);
    ASSERT_TRUE(memcmp(v4, v3, 56) == 0);

    // Offsets the PC decodes (udp_capture.py): extension at 56; ToF 13 B x 2; loop timing 44 B x 2; non-finite 37 B; link 16 B.
    // PC がデコードする offset: 拡張部は 56、ToF 13 B × 2、ループ周期 44 B × 2、有限でない数 37 B、欠落 16 B。
    ASSERT_TRUE(v4[56] == 0);                                   // bottom range status / 底面の range status
    float signal;
    memcpy(&signal, &v4[57], 4);
    ASSERT_NEAR(signal, 2.5f, 1e-6f);
    ASSERT_TRUE(v4[56 + 13] == 255);                            // front range status / 前方の range status
    uint32_t value;
    memcpy(&value, &v4[56 + 26], 4);                            // imu_loop.cycles
    ASSERT_TRUE(value == 1000);
    memcpy(&value, &v4[56 + 26 + 20], 4);                       // imu_loop.last_late_us (6th field)
    ASSERT_TRUE(value == 777);
    memcpy(&value, &v4[56 + 26 + 44], 4);                       // control_loop.cycles
    ASSERT_TRUE(value == 999);
    memcpy(&value, &v4[56 + 26 + 88], 4);                       // nonfinite.checked_cycles
    ASSERT_TRUE(value == 400);
    memcpy(&value, &v4[56 + 26 + 88 + 8 + 5 * 4], 4);           // nonfinite.stage_count[5]
    ASSERT_TRUE(value == 15);
    ASSERT_TRUE(v4[56 + 26 + 88 + 36] == 2);                    // nonfinite.first_stage
    memcpy(&value, &v4[56 + 26 + 88 + 37 + 12], 4);             // link.text_dropped_lines (last field)
    ASSERT_TRUE(value == 14);
    ASSERT_TRUE(56 + 26 + 88 + 37 + 16 + 1 == static_cast<int>(length));
}

// The v4 extension adds only facts a task published; the front sensor that is absent stays all zero.
// v4 の拡張部が足すのは他のタスクが発行した事実だけ。無い前方センサはすべて 0 のまま。
TEST(DataStreamWire, wire_status_v4_conversions_copy_every_field)
{
    using namespace sf::datastream;
    sf::LoopTiming timing = {};
    uint32_t* fields[] = {&timing.cycles, &timing.period_max_us, &timing.late_count, &timing.busy_max_us,
                          &timing.over_budget_count, &timing.last_late_us, &timing.armed_cycles,
                          &timing.armed_period_max_us, &timing.armed_late_count, &timing.armed_busy_max_us,
                          &timing.armed_over_budget_count};
    uint32_t next = 1;
    for (uint32_t* field : fields) {
        *field = next++;
    }
    timing.timestamp = 99999;   // not on the wire / 電文には載らない
    const WireLoopTiming wire = toWire(timing);
    const uint32_t* wire_fields = reinterpret_cast<const uint32_t*>(&wire);
    for (uint32_t i = 0; i < 11; ++i) {
        ASSERT_TRUE(wire_fields[i] == i + 1);   // same order as sf::LoopTiming without the time stamp / タイムスタンプを除いて sf::LoopTiming と同じ順
    }
    static_assert(sizeof(WireLoopTiming) == 11 * sizeof(uint32_t), "every counter is one uint32_t");
}

// Text-log packet 0x51: layout, the per-cycle byte budget, the longest line, and what does not fit stays out.
// テキストログのパケット 0x51: レイアウト、1 周期のバイト数の上限、最長の行、収まらないものは入れない。
TEST(DataStreamWire, wire_text_log_packet)
{
    using namespace sf::datastream;
    TextLogPacketBuilder builder;
    builder.begin(0xABCD);
    ASSERT_TRUE(builder.remainingTextBytes() == kTextLogBytesPerPacket - kTextRecordHeaderBytes);
    ASSERT_TRUE(builder.addLine(0x01020304u, kTextFlagTruncated, 5, "hello\n", 6));
    ASSERT_TRUE(builder.addLine(0x0A0B0C0Du, 0, 0, "x", 1));
    ASSERT_TRUE(builder.recordCount() == 2);
    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();
    ASSERT_TRUE(length == 4 + (8 + 6) + (8 + 1) + 1);
    ASSERT_TRUE(buf[0] == kPktTextLog && buf[1] == 0xCD && buf[2] == 0xAB && buf[3] == 2);   // id, sequence (LE), record count
    ASSERT_TRUE(buf[4] == 0x04 && buf[7] == 0x01);                                           // timestamp LE
    ASSERT_TRUE(buf[8] == kTextFlagTruncated && buf[9] == 5 && buf[10] == 6 && buf[11] == 0);   // flags, dropped_before, length LE
    ASSERT_TRUE(memcmp(&buf[12], "hello\n", 6) == 0);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(DataStreamWire, wire_text_log_budget_and_longest_line)
{
    using namespace sf::datastream;
    char longest[sf::log_sink::kMaxLineBytes];
    memset(longest, 'L', sizeof(longest));

    // The longest lines always fit an empty packet, two of them at least; the packet never exceeds
    // kTextLogPacketMaxSize, which is far under the datagram cap. A line that does not fit is refused and nothing is written.
    // 最長の行は空のパケットに必ず収まり、少なくとも 2 つ入る。パケットは kTextLogPacketMaxSize を超えず、それはデータ
    // グラムの上限よりはるかに小さい。収まらない行は断り、何も書かない。
    TextLogPacketBuilder builder;
    builder.begin(0);
    ASSERT_TRUE(builder.remainingTextBytes() >= sizeof(longest));
    size_t longest_lines = 0;
    while (builder.addLine(1, 0, 0, longest, sizeof(longest))) {
        ++longest_lines;
    }
    ASSERT_TRUE(longest_lines >= 2);
    ASSERT_TRUE(builder.recordCount() == longest_lines);
    ASSERT_TRUE(!builder.addLine(2, 0, 0, longest, sizeof(longest)));   // refused again, nothing written / もう一度断る。何も書かない
    ASSERT_TRUE(builder.recordCount() == longest_lines);

    // A shorter line that fits the rest is accepted, and the budget then reads zero.
    // 残りに収まる、より短い行は受け付け、その後の残り容量は 0 になる。
    const size_t rest = builder.remainingTextBytes();
    ASSERT_TRUE(rest < sizeof(longest));
    ASSERT_TRUE(builder.addLine(3, 0, 0, longest, rest));
    ASSERT_TRUE(builder.remainingTextBytes() == 0);
    ASSERT_TRUE(!builder.addLine(4, 0, 0, "y", 1));
    const size_t length = builder.finish();
    ASSERT_TRUE(length == kTextLogPacketMaxSize);   // the budget is used up exactly / 上限のバイト数をちょうど使い切る
    ASSERT_TRUE(length == 1029 && length <= kUnifiedMaxSize);
    printf("\n    text-log packet: at most %zu B (cap %zu B), at most %d packets/s (every %dth 50 Hz cycle) = %zu B/s\n",
           length, kUnifiedMaxSize, 50 / kTextLogSendPeriodCycles, kTextLogSendPeriodCycles,
           length * (50 / kTextLogSendPeriodCycles));
    // At most one sendto per kTextLogSendPeriodCycles cycles: 10/s, a fifth of the 50/s of the unified packet.
    // kTextLogSendPeriodCycles 周期に高々 1 回の sendto: 毎秒 10 回で、統合パケットの毎秒 50 回の 5 分の 1。
    static_assert(50 / kTextLogSendPeriodCycles == 10, "text packets per second");
}

// Text packets and unified packets use different ids and their own sequence counters; a unified packet never
// grows because of the text exit (its worst case is asserted in wire_unified_worst_case_fits).
// テキストパケットと統合パケットは別の id と専用の通し番号を使う。テキスト側の出口で統合パケットが大きくなることはない
// （その最悪値は wire_unified_worst_case_fits で検査する）。
TEST(DataStreamWire, wire_text_log_id_is_distinct)
{
    using namespace sf::datastream;
    static_assert(kPktTextLog != kPktUnified && kPktTextLog != kPktStatus, "ids");
    static_assert(kPktTextLog > kPktUnified, "0x51 follows the highest id in use / 0x51 は使用中の最大 id の次");
    ASSERT_TRUE(kPktTextLog == 0x51);
}

// The same packets as the Python side builds independently (tools/log_analyzer/tests/test_udp_capture_text_log.py), compared
// byte for byte with the golden files both sides share (firmware/vehicle/tests/golden/). A drift of the C++ builders or of
// the Python mirror fails this test or the Python one. The directory comes from SF_TEST_GOLDEN_DIR (set by CMakeLists.txt), so the working directory does not matter.
// Python 側が独立に組むのと同じパケット（tools/log_analyzer/tests/test_udp_capture_text_log.py）を、両側が共有する基準ファイル
// （firmware/vehicle/tests/golden/）とバイト単位で比較する。C++ のビルダーか Python の写しのどちらかがずれれば、この試験
// か Python 側の試験が落ちる。ディレクトリは SF_TEST_GOLDEN_DIR（CMakeLists.txt が設定）から得るので、作業ディレクトリは問わない。
static std::vector<uint8_t> readHexFile(const char* path)
{
    std::vector<uint8_t> bytes;
    FILE* file = fopen(path, "r");
    if (file == nullptr) {
        return bytes;
    }
    unsigned value = 0;
    char pair[3] = {0, 0, 0};
    while (fread(pair, 1, 2, file) == 2) {
        if (sscanf(pair, "%2x", &value) != 1) {
            break;
        }
        bytes.push_back(static_cast<uint8_t>(value));
    }
    fclose(file);
    return bytes;
}

TEST(DataStreamWire, wire_golden_vectors_match_the_python_side)
{
    using namespace sf::datastream;

    // Status v4: values 100 + i / 200 + i per loop-timing field, the patterns of golden_status_v4_values().
    // ステータス v4: ループ周期の各項目は 100 + i / 200 + i。golden_status_v4_values() と同じ並び。
    WireStatusPayload payload = {};
    payload.uptime_ms = 123456; payload.voltage = 3.75f; payload.flight_state = 5; payload.sensor_health = 0x7F;
    payload.eskf_status = 1; payload.reset_reason = 3; payload.current_ma = 1500.5f;
    for (int i = 0; i < 9; ++i) {
        payload.pid_gains[i] = 0.5f * static_cast<float>(i + 1);
    }
    WireStatusV4Extension extension = {};
    extension.tof_bottom = toWireToFDiagnostic(0, 2.5f, 0.125f, 1.75f);
    extension.tof_front  = toWireToFDiagnostic(255, 0.0f, 0.0f, 0.0f);
    uint32_t* imu_fields = reinterpret_cast<uint32_t*>(&extension.imu_loop);
    uint32_t* control_fields = reinterpret_cast<uint32_t*>(&extension.control_loop);
    for (uint32_t i = 0; i < 11; ++i) {
        imu_fields[i] = 100 + i;
        control_fields[i] = 200 + i;
    }
    extension.nonfinite.checked_cycles = 400;
    extension.nonfinite.detected_cycles = 3;
    const uint32_t stage_counts[sf::kNonFiniteStageCount] = {0, 0, 3, 3, 3, 3};
    for (size_t i = 0; i < sf::kNonFiniteStageCount; ++i) {
        extension.nonfinite.stage_count[i] = stage_counts[i];
    }
    extension.nonfinite.first_us = 1234567;
    extension.nonfinite.first_stage = 2;
    extension.link.log_stream_overflow_count = 11;
    extension.link.send_drops = 12;
    extension.link.entry_drops = 13;
    extension.link.text_dropped_lines = 14;
    uint8_t status[kStatusV4PacketSize];
    const size_t status_length = buildStatusPacketV4(status, 42, payload, extension);
    const std::vector<uint8_t> golden_status = readHexFile(SF_TEST_GOLDEN_DIR "/status_v4.golden");
    ASSERT_TRUE(golden_status.size() == status_length);
    ASSERT_TRUE(memcmp(golden_status.data(), status, status_length) == 0);

    // Text-log packet: three lines, one truncated with a loss, one with the time at the 32-bit limit, UTF-8.
    // テキストログのパケット: 3 行。1 行は切り詰めと欠落つき、1 行は時刻が 32 ビットの上限、UTF-8 を含む。
    TextLogPacketBuilder builder;
    builder.begin(513);
    ASSERT_TRUE(builder.addLine(1000000u, 0, 0, "I (1000) Test: hello\n", 21));
    ASSERT_TRUE(builder.addLine(1000500u, kTextFlagTruncated, 7, "W (1000) Test: cut line\n", 24));
    ASSERT_TRUE(builder.addLine(4294967295u, 0, 0, "E (4294967) Test: non-ASCII \xc3\xa9\n", 31));
    const size_t text_length = builder.finish();
    const std::vector<uint8_t> golden_text = readHexFile(SF_TEST_GOLDEN_DIR "/text_log.golden");
    ASSERT_TRUE(golden_text.size() == text_length);
    ASSERT_TRUE(memcmp(golden_text.data(), builder.buffer(), text_length) == 0);
}

// =============================================================================
// TakeoffLandingMgr tests — touchdown detection (firm ground + stalled descent)
// 離着陸マネージャ — 接地検出（確実な接地＋降下停滞）
// =============================================================================

// Feed n update() cycles to the manager, advancing the mock clock dt_ms each cycle.
// マネージャに n 回 update() を与え、毎回モッククロックを dt_ms 進める。
static void feed(sf::TakeoffLandingMgr& mgr, float tof_m, bool tof_valid, bool armed,
                 float vz, bool in_landing_descent, int n, int dt_ms)
{
    sf::TofData tof{};
    tof.distance = tof_m;
    tof.valid    = tof_valid;
    for (int i = 0; i < n; ++i) {
        g_mock_esp_time_us += static_cast<int64_t>(dt_ms) * 1000;
        mgr.update(tof, armed, vz, in_landing_descent);
    }
}

// Firm-ground touchdown: ToF confirms <5cm + at rest, held landing_hold_ms → detected.
// 確実な接地: ToF<5cm 確認＋静止を landing_hold_ms 持続 → 検出。
// =============================================================================
// Tello state-string tests (UDP:8890 — what djitellopy connect()/get_*() parse)
// Tello 状態文字列テスト（UDP:8890 — djitellopy connect()/get_*() がパースする）
// =============================================================================

TEST(TelloState, tello_state_all_keys_present)
{
    sf::tello::TelloStateInputs in{};
    in.pitch = 1;  in.roll = -2;  in.yaw = 3;
    in.vgx  = 4;   in.vgy = -5;   in.vgz = 6;
    in.templ = 30; in.temph = 31;
    in.tof = 120;  in.h = 118;    in.bat = 75;
    in.baro = 1.23f; in.time_s = 42;
    in.agx = 0.0f; in.agy = 0.0f; in.agz = -1000.0f;

    char buf[256];
    int len = sf::tello::buildTelloState(buf, sizeof(buf), in);
    ASSERT_TRUE(len > 0);
    ASSERT_TRUE(len < static_cast<int>(sizeof(buf)));   // not truncated / 切り詰め無し

    // djitellopy splits on ';' then ':' and casts a fixed key set to int/float —
    // a MISSING key throws in its parser. Assert every required "key:" is present.
    // djitellopy は ';'→':' で分割し固定キー集合を int/float に変換 — キー欠落は例外。
    const char* keys[] = {
        "pitch:", "roll:", "yaw:",
        "vgx:", "vgy:", "vgz:",
        "templ:", "temph:",
        "tof:", "h:", "bat:", "baro:", "time:",
        "agx:", "agy:", "agz:",
    };
    for (const char* k : keys) {
        ASSERT_TRUE(std::strstr(buf, k) != nullptr);
    }
    // Mission-pad prefix block must be exact (mid:-2 = detection disabled).
    // ミッションパッド前置ブロックは厳密一致（mid:-2 = 検出無効）。
    ASSERT_TRUE(std::strstr(buf, "mid:-2;x:0;y:0;z:0;mpry:0,0,0;") != nullptr);
    // Trailing CRLF — each Tello state datagram ends with \r\n.
    // 末尾 CRLF — Tello の状態データグラムは \r\n で終わる。
    ASSERT_TRUE(len >= 2 && buf[len-2] == '\r' && buf[len-1] == '\n');
    // Spot-check a few values round-trip into the wire form.
    // いくつかの値が電文形にそのまま載ることを確認。
    ASSERT_TRUE(std::strstr(buf, "bat:75;")   != nullptr);
    ASSERT_TRUE(std::strstr(buf, "h:118;")    != nullptr);
    ASSERT_TRUE(std::strstr(buf, "baro:1.23;") != nullptr);
}

TEST(TakeoffLanding, land_firm_ground)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, false, 5, 30);   // airborne first → on_ground=false
    ASSERT_TRUE(!mgr.isOnGround());
    feed(mgr, 0.03f, true, true, 0.02f, false, 40, 30);  // <5cm + at rest > 1000ms
    ASSERT_TRUE(mgr.isOnGround());
    ASSERT_TRUE(mgr.isLandingDetected());
}

// Stalled-descent touchdown (ground-effect float): ToF stuck at ~8cm (never <5cm, so the
// firm-ground path can NOT fire), in a commanded landing descent, vz stalled → detected
// via the stalled-descent branch within stall_hold_ms.
// 降下停滞による接地（地面効果フロート）: ToF が ~8cm で停滞（<5cm に届かず firm-ground は
// 作動不可）、着陸降下の指令中、vz 停滞 → stall_hold_ms 以内に降下停滞経路で検出。
TEST(TakeoffLanding, land_stalled_descent_ground_effect)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, true, 5, 30);    // airborne, descending
    ASSERT_TRUE(!mgr.isOnGround());
    feed(mgr, 0.08f, true, true, 0.02f, true, 30, 30);   // float at 8cm, stalled, > stall_hold_ms
    ASSERT_TRUE(!mgr.isOnGround());                       // never reached <5cm
    ASSERT_TRUE(mgr.isLandingDetected());                // caught by the stalled-descent path
}

// A deliberate LOW HOVER is NOT a landing: same near-ground + stalled, but NOT in a landing
// descent (in_landing_descent=false) → the stalled-descent branch is gated off, and the
// firm-ground branch needs <5cm (here 8cm) → no false touchdown.
// 意図的な低ホバーは着陸でない: 同じ接地近傍＋停滞でも着陸降下でない（in_landing_descent=false）
// → 降下停滞経路は判定で遮断、firm-ground は <5cm 必須（ここは 8cm）→ 誤接地なし。
TEST(TakeoffLanding, land_low_hover_not_landing)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, false, 5, 30);   // airborne
    feed(mgr, 0.08f, true, true, 0.02f, false, 40, 30);  // hover at 8cm, NOT a landing descent
    ASSERT_TRUE(!mgr.isLandingDetected());               // must not false-trigger
}

// Disarmed clears the landing latch (ready for the next flight).
// disarmed で着陸ラッチをクリア（次飛行に備える）。
TEST(TakeoffLanding, land_disarm_clears)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, true, 5, 30);
    feed(mgr, 0.08f, true, true, 0.02f, true, 30, 30);
    ASSERT_TRUE(mgr.isLandingDetected());
    feed(mgr, 0.01f, false, false, 0.0f, false, 2, 30);  // disarmed
    ASSERT_TRUE(!mgr.isLandingDetected());
}

// Touchdown in the ToF DEAD ZONE: in a landing descent, a valid reading inside the band (kLandingDeadZoneBandM)
// followed by ONLY invalid samples for kLandingDeadZoneHoldMs = on the floor. The sensor reads "no target"
// below about 0.031 m, so the last centimetres of a soft landing are invalid samples.
// 不感帯での接地: 着陸降下中、帯（kLandingDeadZoneBandM）の中の有効な読みの後、無効サンプルだけが
// kLandingDeadZoneHoldMs 続いたら床の上。センサは約 0.031 m より近いと「目標なし」を返すので、柔らかい着陸の
// 最後の数 cm は無効サンプルになる。
static void landingApproach(sf::TakeoffLandingMgr& mgr, float last_valid_m)
{
    feed(mgr, 0.30f, true, true, 0.28f, true, 5, 33);          // descending, far above the band / 帯よりずっと上を降下中
    feed(mgr, 0.08f, true, true, 0.28f, true, 1, 33);          // inside the band / 帯の中
    feed(mgr, last_valid_m, true, true, 0.28f, true, 1, 33);   // the last valid reading / 最後の有効な読み
}

TEST(TakeoffLanding, land_dead_zone_touchdown_after_a_valid_reading_near_the_floor)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    landingApproach(mgr, 0.039f);
    feed(mgr, 0.0f, false, true, 0.28f, true, 5, 33);          // 5 invalid samples = 165 ms < 200 ms / 165 ms
    ASSERT_TRUE(!mgr.isLandingDetected());
    feed(mgr, 0.0f, false, true, 0.28f, true, 1, 33);          // 198 ms: still short / まだ足りない
    ASSERT_TRUE(!mgr.isLandingDetected());
    feed(mgr, 0.0f, false, true, 0.28f, true, 1, 33);          // 231 ms >= 200 ms: on the floor / 床の上
    ASSERT_TRUE(mgr.isLandingDetected());
    ASSERT_TRUE(!mgr.isOnGround());                            // on_ground_ is a different fact (valid < 5 cm) / on_ground_ は別の事実
    feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);         // the level flag holds / レベルフラグは保持される
    ASSERT_TRUE(mgr.isLandingDetected());
}

// One valid reading inside the band restarts the count (the real sensor flickers at 0.031 m): the
// real log had a single invalid sample between two valid ones before it went invalid for good.
// 帯の中の有効な読みが 1 つあれば数え直す（実機のセンサは 0.031 m でちらつく）: 実機ログでは、有効な読みの
// 間に無効が 1 サンプル挟まった後、ずっと無効になった。
TEST(TakeoffLanding, land_dead_zone_flicker_restarts_the_count)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    landingApproach(mgr, 0.039f);
    feed(mgr, 0.0f, false, true, 0.28f, true, 1, 33);          // the one invalid sample between two valid ones / 有効の間の無効 1 サンプル
    feed(mgr, 0.031f, true, true, 0.28f, true, 1, 33);         // valid again at 0.031 m / 0.031 m で再び有効
    feed(mgr, 0.0f, false, true, 0.28f, true, 6, 33);          // 198 ms since the last valid reading / 最後の有効な読みから 198 ms
    ASSERT_TRUE(!mgr.isLandingDetected());
    feed(mgr, 0.0f, false, true, 0.28f, true, 1, 33);          // 231 ms
    ASSERT_TRUE(mgr.isLandingDetected());
}

// What must NOT count: invalid samples with no valid reading in the band before them (a ToF dropout high above
// the floor), a valid reading ABOVE the band after them (not at the floor), and anything outside a landing
// descent (a low hover, a take-off from the floor).
// 数えてはならないもの: 帯の中の有効な読みが先に無い無効サンプル（床よりずっと上での ToF の途切れ）、その後に
// 帯より「上」の有効な読みが来た場合（床にいない）、着陸降下の外（低いホバー、床からの離陸）。
TEST(TakeoffLanding, land_dead_zone_does_not_fire_without_the_evidence)
{
    {   // dropout high above the floor / 床よりずっと上での途切れ
        sf::TakeoffLandingMgr mgr;
        mgr.init();
        feed(mgr, 0.50f, true, true, 0.28f, true, 5, 33);
        feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);
        ASSERT_TRUE(!mgr.isLandingDetected());
    }
    {   // a valid reading above the band cancels / 帯より上の有効な読みが取り消す
        sf::TakeoffLandingMgr mgr;
        mgr.init();
        landingApproach(mgr, 0.039f);
        feed(mgr, 0.0f, false, true, 0.28f, true, 3, 33);
        feed(mgr, 0.40f, true, true, 0.28f, true, 1, 33);      // the craft is NOT at the floor / 床にいない
        feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);
        ASSERT_TRUE(!mgr.isLandingDetected());
    }
    {   // not a landing descent: a low hover with a dropout / 着陸降下でない
        sf::TakeoffLandingMgr mgr;
        mgr.init();
        feed(mgr, 0.30f, true, true, 0.0f, false, 5, 33);
        feed(mgr, 0.08f, true, true, 0.0f, false, 3, 33);
        feed(mgr, 0.0f, false, true, 0.0f, false, 30, 33);
        ASSERT_TRUE(!mgr.isLandingDetected());
    }
    {   // the evidence collected before the landing began is not used / 着陸が始まる前の証拠は使わない
        sf::TakeoffLandingMgr mgr;
        mgr.init();
        feed(mgr, 0.08f, true, true, 0.0f, false, 3, 33);      // a low hover inside the band, not LANDING yet / 帯の中の低いホバー
        mgr.noteLandingDescent(true);                          // the notice ImuTask gives every cycle: the stillness seen before the LANDING is cleared with the rest / ImuTask が毎周期出す通知: LANDING の前に見た静止も他の証拠と一緒に消える
        feed(mgr, 0.0f, false, true, 0.28f, true, 1, 33);      // LANDING starts with an invalid sample (no valid reading of this LANDING: not the stalled-descent path) / LANDING が無効サンプルで始まる（この LANDING の有効な読みが無い: 降下停滞の経路ではない）
        feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);
        ASSERT_TRUE(!mgr.isLandingDetected());
    }
}

// Disarming (the landing ended) and markAirborne() (a ToF silence episode) clear the evidence.
// disarm（着陸が終わった）と markAirborne()（ToF 出力停止のエピソード）は証拠を消す。
TEST(TakeoffLanding, land_dead_zone_evidence_is_cleared_by_disarm_and_silence)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    landingApproach(mgr, 0.039f);
    feed(mgr, 0.0f, false, false, 0.0f, false, 2, 33);         // disarmed / disarm
    feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);         // armed again, invalid only / 再び ARM、無効のみ
    ASSERT_TRUE(!mgr.isLandingDetected());

    landingApproach(mgr, 0.039f);
    mgr.markAirborne();                                        // ToF silence episode / ToF 出力停止
    feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);
    ASSERT_TRUE(!mgr.isLandingDetected());
}

// Blind touchdown (downward ToF silent): an IMPACT followed by STILLNESS (blind_touchdown.hpp). The
// manager feeds the detector and clears it when the blind landing ends. Detailed cases of the
// detector itself are in test_blind_landing; here: the wiring and the latch life cycle.
// ToF なし接地（下向き ToF 出力停止）: 「衝撃」のあとの「静止」（blind_touchdown.hpp）。マネージャが検出器に
// 供給し、ToF なし着陸が終わるとクリアする。検出器自体の細かいケースは test_blind_landing にあり、ここでは
// 配線とラッチの寿命を検査する。
static sf::BlindTouchdownInput blindSample(float accel_mps2, float thrust_ratio, float vz_up)
{
    sf::BlindTouchdownInput input{};
    input.dt_s                 = 0.0025f;   // 400 Hz
    input.accel_magnitude      = accel_mps2;
    input.thrust_ratio         = thrust_ratio;
    input.vertical_velocity_up = vz_up;
    return input;
}

TEST(TakeoffLanding, land_blind_touchdown_impact_then_stillness)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    const float kHigh = sf::limits::kBlindTouchdownAccelMps2 + 1.0f;   // over the impact threshold / 衝撃の閾値超
    const float kRest = 9.8f;                                          // 1 g: at rest or hovering / 静止・ホバー
    const int   kStillSamples = static_cast<int>(sf::limits::kBlindTouchdownStillS / 0.0025f) + 80;   // + low-pass settling / ローパスの整定分

    // Not a blind landing: an impact and the stillness after it are ignored. / ToF なし着陸でなければ無視。
    for (int i = 0; i < 20; ++i) mgr.updateBlindTouchdown(blindSample(kHigh, 0.2f, 0.0f), false);
    for (int i = 0; i < kStillSamples; ++i) mgr.updateBlindTouchdown(blindSample(kRest, 0.2f, 0.0f), false);
    ASSERT_TRUE(!mgr.isBlindTouchdown());

    // Blind landing, steady descent (1 g, -0.4 m/s, thrust at the support thrust): never latches. / 定常の降下: ラッチしない。
    for (int i = 0; i < kStillSamples; ++i) mgr.updateBlindTouchdown(blindSample(kRest, 1.0f, -0.4f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());

    // An impact alone: not yet (it must not latch). / 衝撃だけ: まだ（ラッチしない）。
    for (int i = 0; i < sf::limits::kBlindTouchdownSamples; ++i) mgr.updateBlindTouchdown(blindSample(kHigh, 0.5f, -0.4f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());

    // ... the stillness after it latches, and the latch holds while the blind landing lasts. / 静止が続くとラッチし、保持する。
    for (int i = 0; i < kStillSamples; ++i) mgr.updateBlindTouchdown(blindSample(kRest, 0.4f, 0.0f), true);
    ASSERT_TRUE(mgr.isBlindTouchdown());
    mgr.updateBlindTouchdown(blindSample(kHigh, 0.4f, 0.0f), true);
    ASSERT_TRUE(mgr.isBlindTouchdown());

    // The blind landing ends (state left LANDING or the ToF is in use): cleared. / 終了でクリア。
    mgr.updateBlindTouchdown(blindSample(kRest, 0.4f, 0.0f), false);
    ASSERT_TRUE(!mgr.isBlindTouchdown());
}

// The impact settings of the config are honoured (the param safety.blind_touchdown.accel_g reaches here):
// with a threshold of 30 m/s^2 a reading of 25 m/s^2 is not an impact, so the stillness alone never
// latches (with 10 G the blind landing ends by its time limit: scenario tof_silent_hover_timed).
// config の衝撃の設定が尊重される（param safety.blind_touchdown.accel_g がここに届く）: 閾値 30 m/s^2 の
// とき 25 m/s^2 は衝撃でなく、静止だけではラッチしない（10 G にするとToF なし着陸は時間切れで終わる:
// シナリオ tof_silent_hover_timed）。
// (thrust ratio 0.85: above the floor path's 0.7, so the stillness alone is judged by the impact path)
// （推力比 0.85: 床の経路の 0.7 より上なので、静止だけは衝撃の経路が判定する）
TEST(TakeoffLanding, land_blind_touchdown_threshold_is_configurable)
{
    sf::TakeoffLandingConfig config;
    config.blind_touchdown_accel_mps2 = 30.0f;
    config.blind_touchdown_samples    = 2;
    sf::TakeoffLandingMgr mgr;
    mgr.init(config);
    const int kLong = static_cast<int>((sf::limits::kBlindTouchdownStillS + 0.6f) / 0.0025f);
    for (int i = 0; i < 10; ++i) mgr.updateBlindTouchdown(blindSample(25.0f, 0.85f, 0.0f), true);   // below the configured threshold / 設定閾値未満
    for (int i = 0; i < kLong; ++i) mgr.updateBlindTouchdown(blindSample(9.8f, 0.85f, 0.0f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());                                  // no impact seen / 衝撃なし
    mgr.updateBlindTouchdown(blindSample(31.0f, 0.85f, 0.0f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());                                  // 1 of 2 / 2 個中 1 個
    mgr.updateBlindTouchdown(blindSample(31.0f, 0.85f, 0.0f), true);
    for (int i = 0; i < kLong; ++i) mgr.updateBlindTouchdown(blindSample(9.8f, 0.85f, 0.0f), true);
    ASSERT_TRUE(mgr.isBlindTouchdown());
}

// A live parameter reload (reloadConfig): the new impact threshold reaches the touchdown detector, and a latch
// that is already set is NOT cleared by it (init() would clear it).
// パラメータのライブ再読込（reloadConfig）: 新しい衝撃の閾値は接地検出器に届き、すでにラッチしていれば消えない
// （init() なら消える）。
TEST(TakeoffLanding, land_reload_config_reaches_the_detector_and_keeps_the_latch)
{
    const float kHigh = sf::limits::kBlindTouchdownAccelMps2 + 1.0f;
    const int   kStillSamples = static_cast<int>(sf::limits::kBlindTouchdownStillS / 0.0025f) + 80;
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    for (int i = 0; i < sf::limits::kBlindTouchdownSamples; ++i) mgr.updateBlindTouchdown(blindSample(kHigh, 0.4f, 0.0f), true);
    for (int i = 0; i < kStillSamples; ++i) mgr.updateBlindTouchdown(blindSample(9.8f, 0.85f, 0.0f), true);
    ASSERT_TRUE(mgr.isBlindTouchdown());                       // latched with the default threshold / 既定の閾値でラッチ

    sf::TakeoffLandingConfig config;
    config.blind_touchdown_accel_mps2 = 30.0f;                 // the pilot raised safety.blind_touchdown.accel_g / 閾値を上げた
    mgr.reloadConfig(config);
    ASSERT_TRUE(mgr.isBlindTouchdown());                       // the latch survives the reload / ラッチは再読込で消えない

    mgr.updateBlindTouchdown(blindSample(9.8f, 0.85f, 0.0f), false);   // the descent ended: cleared / 降下が終わる: クリア
    ASSERT_TRUE(!mgr.isBlindTouchdown());
    for (int i = 0; i < 10; ++i) mgr.updateBlindTouchdown(blindSample(kHigh, 0.85f, 0.0f), true);   // 21.6 m/s^2 < 30: no impact now / 衝撃でない
    for (int i = 0; i < kStillSamples; ++i) mgr.updateBlindTouchdown(blindSample(9.8f, 0.85f, 0.0f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());                      // the NEW threshold is in force / 新しい閾値が効いている
}

// The floor holding the craft up (second path): a thrust below 0.7 of the support thrust with |accel| at 1 g for 0.5 s latches without an
// impact; a thrust ratio at the ceiling of the descent (0.95) does not.
// 床が機体を支えている（2 つ目の経路）: 支持推力の 0.7 倍未満の推力で |加速度| が 1 g の状態が 0.5 s 続くと、衝撃なしでラッチする。
// 降下の上限の推力比（0.95）ではラッチしない。
TEST(TakeoffLanding, land_blind_touchdown_floor_holds_the_craft_up_without_an_impact)
{
    const float kRest = sf::math::kGravity;
    const int kHalfSecond = static_cast<int>((sf::limits::kBlindFloorS + 0.15f) / 0.0025f);
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    for (int i = 0; i < kHalfSecond; ++i) mgr.updateBlindTouchdown(blindSample(kRest, sf::limits::kNoTofThrustCapRatio, -0.4f), true);
    ASSERT_TRUE(!mgr.isBlindTouchdown());
    for (int i = 0; i < kHalfSecond; ++i) mgr.updateBlindTouchdown(blindSample(kRest, 0.5f, 0.0f), true);
    ASSERT_TRUE(mgr.isBlindTouchdown());
}

// A ToF-silence episode while ARMED must not leave the raw ground flag
// frozen at "ground". markAirborne() flips it to the safe side, and it returns to "ground" ONLY
// through the existing air->ground debounce (consecutive VALID ground readings): neither an invalid
// first sample after the silence nor a few valid ones fewer than the debounce count may restore it.
// ARM 中の ToF 出力停止のエピソードで、生の接地フラグを「接地」のまま
// 固定されたままにしてはならない。markAirborne() は安全側へ倒し、「接地」へ戻るのは既存の空中→接地デバウンス
// （有効な地上読みの連続）だけ: 出力停止後の最初の無効サンプルでも、デバウンス回数に満たない有効
// サンプルでも戻ってはならない。
TEST(TakeoffLanding, land_mark_airborne_returns_to_ground_only_by_the_debounce)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    ASSERT_TRUE(mgr.isOnGround());                            // boot: on the ground (frozen value) / 起動: 接地（固定されたままの値）
    mgr.markAirborne();
    ASSERT_TRUE(!mgr.isOnGround());
    feed(mgr, 2.0f, false, true, 0.0f, false, 20, 30);        // invalid samples (out of range): no change / 無効サンプル: 変化なし
    ASSERT_TRUE(!mgr.isOnGround());
    feed(mgr, 0.03f, true, true, 0.0f, false, 1, 30);         // ONE valid ground reading: not enough / 有効な地上読み 1 個: 足りない
    ASSERT_TRUE(!mgr.isOnGround());
    feed(mgr, 0.03f, true, true, 0.0f, false, 1, 30);         // flip_confirm_samples (2) reached / 2 個で成立
    ASSERT_TRUE(mgr.isOnGround());
}

// The landing verdict is judged AFRESH when the LANDING begins (noteLandingDescent(), called every control cycle by ImuTask before the samples of the cycle).
// A verdict left over from before (the hysteresis band between kTakeoffGroundBandM and kTakeoffAirborneBandM keeps the ground flag at 0.05-0.15 m) is no evidence of a touchdown in the LANDING.
// 着陸の判定は LANDING が始まるとき「新たに」行う（noteLandingDescent()。ImuTask が、その周期のサンプルより前に、制御周期ごとに呼ぶ）。以前から残った判定
// （kTakeoffGroundBandM と kTakeoffAirborneBandM の間のヒステリシス帯では、接地フラグが 0.05〜0.15 m で保たれる）は、LANDING の中の接地の証拠ではない。
// Feed like ImuTask does: the notice first, then the ToF sample (every cycle, not only on a sample).
// ImuTask と同じ順で与える: 先に通知、次に ToF サンプル（サンプルのときだけでなく毎周期）。
static void feedWithNotice(sf::TakeoffLandingMgr& mgr, float tof_m, bool in_landing_descent, int n)
{
    for (int i = 0; i < n; ++i) {
        mgr.noteLandingDescent(in_landing_descent);
        feed(mgr, tof_m, true, true, 0.02f, in_landing_descent, 1, 33);
    }
}

// A craft that rested on the floor (ground flag set, verdict true), then holds 0.10 m at rest in FLYING: the verdict is still true there (the hysteresis band).
// 床に置かれていた機体（接地フラグが立ち、判定が true）が、FLYING で 0.10 m に静止して保つ: 判定は（ヒステリシス帯なので）まだ true。
static void restedThenLowHover(sf::TakeoffLandingMgr& mgr)
{
    mgr.init();
    feedWithNotice(mgr, 0.03f, false, 40);
    feedWithNotice(mgr, 0.10f, false, 40);
    REQUIRE_MSG(mgr.isOnGround() && mgr.isLandingDetected(), "a step of the test setup failed");   // the stale verdict that the LANDING must not inherit / LANDING が引き継いではならない、古い判定
}

TEST(TakeoffLanding, land_notice_clears_the_verdict_of_before_at_the_rising_edge_of_the_landing)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLowHover(mgr);
    mgr.noteLandingDescent(true);                                // the first cycle of the LANDING, before any sample / LANDING の最初の周期、サンプルの前
    ASSERT_TRUE(!mgr.isLandingDetected());                       // gone at once, so StateTask cannot read it / すぐ消える（StateTask が読めない）
}

TEST(TakeoffLanding, land_after_the_notice_only_a_new_sample_ends_the_landing)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLowHover(mgr);
    feedWithNotice(mgr, 0.10f, true, 14);                        // 462 ms of new samples: more than stall_hold_ms (400 ms) but less than rest_hold_ms (1 s: the held estimate is no evidence, the readings are) / 新しいサンプル 462 ms: stall_hold_ms（400 ms）より長いが rest_hold_ms（1 s: 固定された推定は証拠でなく、読みが証拠）より短い
    ASSERT_TRUE(!mgr.isLandingDetected());                       // the verdict of before did not come back / 以前の判定は戻らない
    feedWithNotice(mgr, 0.10f, true, 18);                        // 32 samples = 1.06 s of a craft at rest at 0.10 m in the LANDING: touchdown / LANDING の中で 0.10 m に静止して 32 サンプル = 1.06 s: 接地
    ASSERT_TRUE(mgr.isLandingDetected());
    mgr.noteLandingDescent(true);                                // the notice every cycle is NOT an edge: it must not clear a verdict made in the LANDING / 毎周期の通知は立ち上がりではない: LANDING の中の判定を消してはならない
    ASSERT_TRUE(mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_notice_judges_afresh_again_at_every_new_landing)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLowHover(mgr);
    feedWithNotice(mgr, 0.10f, true, 32);
    ASSERT_TRUE(mgr.isLandingDetected());
    feedWithNotice(mgr, 0.10f, false, 40);                       // the LANDING ended (a take-off from it): the flag follows the level / LANDING が終わる: フラグは水準に従う
    ASSERT_TRUE(mgr.isLandingDetected());                        // ground flag still set in the band, at rest / 帯の中、静止で接地フラグが残る
    mgr.noteLandingDescent(true);                                // the next LANDING: afresh again / 次の LANDING: また新たに
    ASSERT_TRUE(!mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_notice_without_a_landing_descent_changes_nothing)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLowHover(mgr);
    mgr.noteLandingDescent(false);
    ASSERT_TRUE(mgr.isLandingDetected());                        // the verdict follows the level outside a LANDING / LANDING の外では判定は水準に従う
}

// The dead-zone evidence (a valid reading near the floor, then only invalid samples) is a ToF fact of before the LANDING too: the notice clears it with the verdict, so a LANDING that begins with
// invalid samples after a low hover is not ended by the evidence of the hover.
// 不感帯の証拠（床の近くの有効な読みの後に無効サンプルだけ）も、LANDING の前の ToF の事実: 通知は判定と一緒にこれを消すので、低いホバーの後に無効サンプルで始まる LANDING は、
// ホバーの間の証拠では終わらない。
TEST(TakeoffLanding, land_notice_clears_the_dead_zone_evidence_of_before_the_landing)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feedWithNotice(mgr, 0.08f, true, 3);                         // a valid reading inside the band: the dead-zone evidence is armed (a descent is commanded) / 帯の中の有効な読み: 不感帯の証拠が立つ（降下が指令されている）
    mgr.noteLandingDescent(false);
    mgr.noteLandingDescent(true);                                // the notice at the rising edge clears the evidence / 立ち上がりの通知が証拠を消す
    feed(mgr, 0.0f, false, true, 0.28f, true, 30, 33);           // 0.99 s of invalid samples, the craft still descending / 無効サンプルが 0.99 s、機体はまだ降下中
    ASSERT_TRUE(!mgr.isLandingDetected());
}

// -----------------------------------------------------------------------------
// At rest while the estimate is HELD at zero. While the ground flag is true (set below kTakeoffGroundBandM, kept up to kTakeoffAirborneBandM) ImuTask holds the vertical state at zero (below the estimator release height; above it a young estimate), so the
// injected velocity is 0 (or a young estimate) whatever the craft does: a craft that climbs or descends between 0.05 and 0.15 m reports "at rest". The evidence of rest is then the ToF itself (rest_band_m).
// 推定が 0 に「固定」されている間の静止。接地フラグが true の間（kTakeoffGroundBandM 未満で立ち、kTakeoffAirborneBandM まで保たれる）、ImuTask は鉛直状態を 0 に固定する（推定器の解除の高さより下。それより上は解除直後の推定）ので、機体が何をしても
// 注入される速度は 0（か解除直後の推定）: 0.05〜0.15 m を上昇または降下する機体も「静止」と報告する。そのときの静止の証拠は ToF そのもの（rest_band_m）。
// -----------------------------------------------------------------------------

/// Feed a LANDING like ImuTask does (the notice first, then the sample), the ToF moving by step_m per sample, the velocity injected as the held zero.
/// ImuTask と同じ形で LANDING を与える（先に通知、次にサンプル）。ToF は 1 サンプルごとに step_m ずつ動き、速度は固定された 0 として注入する。
static void feedLandingToFRamp(sf::TakeoffLandingMgr& mgr, float from_m, float step_m, int n, float velocity)
{
    for (int i = 0; i < n; ++i) {
        mgr.noteLandingDescent(true);
        feed(mgr, from_m + step_m * static_cast<float>(i), true, true, velocity, true, 1, 33);
    }
}

/// A craft that sat on the floor (ground flag true) and has lifted to 0.06 m: the state at which a LANDING can begin while the craft climbs.
/// 床に置かれていた（接地フラグ true）機体が 0.06 m まで浮いた状態: 機体が上昇している間に LANDING が始まりうる状態。
static void restedThenLiftedTo(sf::TakeoffLandingMgr& mgr, float height_m)
{
    mgr.init();
    feedWithNotice(mgr, 0.04f, false, 10);
    feed(mgr, height_m, true, true, 0.0f, false, 1, 33);
    REQUIRE_MSG(mgr.isOnGround(), "a step of the test setup failed");   // the flag has not been released (it needs a reading above 0.15 m) / フラグは解けていない（0.15 m を超える読みが要る）
}

TEST(TakeoffLanding, land_climbing_craft_with_a_held_estimate_is_not_at_rest)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.06f);
    feedLandingToFRamp(mgr, 0.06f, 0.0055f, 14, 0.0f);          // climbing at 0.17 m/s (0.0055 m per 33 ms) from 0.06 m to 0.13 m: 0.46 s, past stall_hold_ms, the ToF below near_ground_tof_m (0.15 m) all the time / 0.17 m/s で 0.06 m から 0.13 m へ上昇（33 ms に 0.0055 m）: 0.46 s で stall_hold_ms を超え、ToF はずっと near_ground_tof_m（0.15 m）未満
    ASSERT_TRUE(!mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_descending_craft_with_a_held_estimate_is_not_at_rest)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.14f);
    feedLandingToFRamp(mgr, 0.14f, -0.0055f, 14, 0.0f);         // sinking at 0.17 m/s from 0.14 m to 0.07 m (0.46 s, past stall_hold_ms) / 0.14 m から 0.07 m へ 0.17 m/s で降下（0.46 s で stall_hold_ms を超える）
    ASSERT_TRUE(!mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_low_hover_with_a_held_estimate_ends_by_the_stalled_descent)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.10f);
    static const float kNoise[] = {0.0f, 0.004f, -0.003f, 0.002f, -0.004f, 0.003f, -0.002f, 0.001f};   // +-4 mm: inside rest_band_m / rest_band_m の内側
    for (int i = 0; i < 34; ++i) {                              // 1.12 s of a craft that holds 0.10 m: the LANDING never moves it / 0.10 m を保つ機体の 1.12 s: LANDING は機体を動かさない
        mgr.noteLandingDescent(true);
        feed(mgr, 0.10f + kNoise[i % 8], true, true, 0.0f, true, 1, 33);
    }
    ASSERT_TRUE(mgr.isLandingDetected());                       // ends in bounded time: a LANDING begun in a low hover is not endless / 有限の時間で終わる: 低いホバーで始まった LANDING は終わらないことはない
    ASSERT_TRUE(mgr.isOnGround());
}

TEST(TakeoffLanding, land_stalled_descent_needs_the_stillness_to_last_the_hold)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.10f);
    feedLandingToFRamp(mgr, 0.10f, 0.0f, 30, 0.0f);             // 0.99 s still: short of rest_hold_ms (1 s), the readings are in the 5-15 cm band with the estimate held / 0.99 s の静止: rest_hold_ms（1 s）に足りない。読みは推定が固定された 5〜15 cm の帯にある
    ASSERT_TRUE(!mgr.isLandingDetected());
    feedLandingToFRamp(mgr, 0.10f, 0.0f, 2, 0.0f);              // 1.05 s / 1.05 s
    ASSERT_TRUE(mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_stillness_below_the_ground_band_keeps_the_base_hold)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.04f);
    feedLandingToFRamp(mgr, 0.04f, 0.0f, 22, 0.0f);             // on the floor (readings below kTakeoffGroundBandM): the base hold landing_hold_ms (0.7 s) applies, not rest_hold_ms / 床の上（読みが kTakeoffGroundBandM 未満）: rest_hold_ms でなく基本の landing_hold_ms（0.7 s）
    ASSERT_TRUE(mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_held_estimate_without_a_valid_reading_is_not_at_rest)
{
    sf::TakeoffLandingMgr mgr;
    restedThenLiftedTo(mgr, 0.10f);
    mgr.noteLandingDescent(true);
    feed(mgr, 0.0f, false, true, 0.0f, true, 30, 33);           // 1 s of invalid samples: no evidence either way (the dead-zone path needs its own valid reading in the band, which this LANDING has not seen) / 無効サンプルが 1 s: どちらの証拠でもない（不感帯の経路は帯の中の有効な読みを要し、この LANDING はそれを見ていない）
    ASSERT_TRUE(!mgr.isLandingDetected());
}

TEST(TakeoffLanding, land_live_estimate_that_still_climbs_is_not_at_rest)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.0f, false, 5, 33);           // above 0.15 m: the ground flag is released, the estimate is live / 0.15 m より上: 接地フラグは解け、推定は有効
    ASSERT_TRUE(!mgr.isOnGround());
    mgr.noteLandingDescent(true);
    feed(mgr, 0.12f, true, true, -0.20f, true, 30, 33);         // near the floor, the estimate says 0.2 m/s up (NED down is negative): not at rest / 床の近く、推定は上向き 0.2 m/s（NED の下向きが正なので負）: 静止でない
    ASSERT_TRUE(!mgr.isLandingDetected());
}

