/**
 * @file test_main.cpp
 * @brief Unit test runner for vehicle algorithm layer
 *        vehicleアルゴリズム層の単体テストランナー
 *
 * Runs on host PC (not ESP32). Tests sf_math, ESKF core, PID.
 * ホストPC上で実行（ESP32ではない）。sf_math、ESKFコア、PIDをテスト。
 *
 * Build: g++ -std=c++17 -I../components/sf_math/include
 *            -I../components/sf_estimator_eskf/include
 *            -I../components/sf_controller_pid/include
 *            -I../components/sf_core/include
 *            -I../components/sf_estimator/include
 *            -I../components/sf_controller/include
 *            -I../components/sf_state/include
 *            test_main.cpp ../components/sf_estimator_eskf/eskf_core.cpp
 *            -o test_vehicle -lm
 *
 * @design requirements.md §10 — Unit testing on PC                    [--]
 * @design coding_and_education.md §2 — Bilingual comments             [--]
 */

#include <cstdio>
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
#include "tilt_test_signal.hpp"   // tilt test signal: limits, peak normalisation, abort
#include "tello_state.hpp"        // Tello UDP:8890 state-string builder
#include "takeoff_landing.hpp"    // ground/airborne + touchdown detection
#include <cstring>                // strstr for the Tello-state key check

// Mock monotonic clock for esp_timer.h (TakeoffLandingMgr time-based detection). Start at
// a large non-zero value so now_ms is never 0 (0 is the "timer unset" sentinel).
// esp_timer.h 用のモック単調クロック（TakeoffLandingMgr の時間ベース検出）。now_ms が 0 に
// ならないよう大きな非ゼロから開始（0 は「タイマ未設定」のセンチネル）。
int64_t g_mock_esp_time_us = 1'000'000'000;

// =============================================================================
// Test framework (minimal)
// テストフレームワーク（最小）
// =============================================================================

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) \
    static void test_##name(); \
    static void run_##name() { \
        tests_run++; \
        printf("  [TEST] %-40s ", #name); \
        try { test_##name(); tests_passed++; printf("PASS\n"); } \
        catch (...) { tests_failed++; printf("FAIL\n"); } \
    } \
    static void test_##name()

#define ASSERT_NEAR(a, b, tol) \
    if (fabsf((a) - (b)) > (tol)) { \
        printf("FAIL: %s:%d: %.6f != %.6f (tol=%.6f)\n", \
               __FILE__, __LINE__, (float)(a), (float)(b), (float)(tol)); \
        throw 1; \
    }

#define ASSERT_TRUE(cond) \
    if (!(cond)) { \
        printf("FAIL: %s:%d: condition false\n", __FILE__, __LINE__); \
        throw 1; \
    }

// =============================================================================
// sf_math tests
// sf_math テスト
// =============================================================================

TEST(vec3_add)
{
    sf::math::Vec3 a(1, 2, 3);
    sf::math::Vec3 b(4, 5, 6);
    auto c = a + b;
    ASSERT_NEAR(c.x, 5.0f, 1e-6f);
    ASSERT_NEAR(c.y, 7.0f, 1e-6f);
    ASSERT_NEAR(c.z, 9.0f, 1e-6f);
}

TEST(vec3_cross)
{
    sf::math::Vec3 a(1, 0, 0);
    sf::math::Vec3 b(0, 1, 0);
    auto c = a.cross(b);
    ASSERT_NEAR(c.x, 0.0f, 1e-6f);
    ASSERT_NEAR(c.y, 0.0f, 1e-6f);
    ASSERT_NEAR(c.z, 1.0f, 1e-6f);
}

TEST(vec3_norm)
{
    sf::math::Vec3 v(3, 4, 0);
    ASSERT_NEAR(v.norm(), 5.0f, 1e-6f);
}

TEST(quat_identity_rotate)
{
    sf::math::Quat q;  // Identity (1,0,0,0)
    sf::math::Vec3 v(1, 2, 3);
    auto r = q.rotate(v);
    ASSERT_NEAR(r.x, 1.0f, 1e-5f);
    ASSERT_NEAR(r.y, 2.0f, 1e-5f);
    ASSERT_NEAR(r.z, 3.0f, 1e-5f);
}

TEST(quat_90deg_z_rotate)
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

TEST(quat_normalize)
{
    sf::math::Quat q(2, 0, 0, 0);
    q.normalize();
    ASSERT_NEAR(q.w, 1.0f, 1e-6f);
}

TEST(quat_from_rotvec)
{
    // Small rotation around Z
    // Z軸周りの微小回転
    sf::math::Vec3 rv(0, 0, 0.1f);
    auto q = sf::math::Quat::from_rotvec(rv);
    ASSERT_NEAR(q.w * q.w + q.z * q.z, 1.0f, 1e-5f);
    ASSERT_TRUE(q.w > 0.99f);
}

TEST(quat_to_euler_identity)
{
    sf::math::Quat q;  // Identity
    auto e = q.to_euler();
    ASSERT_NEAR(e.x, 0.0f, 1e-6f);  // roll
    ASSERT_NEAR(e.y, 0.0f, 1e-6f);  // pitch
    ASSERT_NEAR(e.z, 0.0f, 1e-6f);  // yaw
}

TEST(quat_dcm_identity)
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

TEST(eskf_init_identity)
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

TEST(eskf_predict_stationary)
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

TEST(eskf_predict_freefall)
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

TEST(eskf_tof_update)
{
    sf::EskfCore eskf;
    sf::EskfConfig cfg;
    cfg.use_tof = true;
    eskf.init(cfg);

    // Set position to z = -0.5 (0.5m up in NED)
    // Then observe ToF at 0.5m → should correct
    eskf.updateToF(0.5f);

    auto p = eskf.getPosition();
    // Position should move toward -0.5 (0.5m up)
    // 位置は-0.5（0.5m上方）に向かうはず
    ASSERT_TRUE(p.z < 0.0f);
}

TEST(eskf_reset_position)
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

// =============================================================================
// PID tests
// PIDテスト
// =============================================================================

TEST(pid_proportional)
{
    sf::PID pid;
    pid.kp = 2.0f;
    pid.ti = 1000.0f;  // Effectively no integral
    pid.td = 0;
    pid.output_limit = 100.0f;

    float out = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(out, 2.0f, 0.01f);
}

TEST(pid_integral)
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

TEST(pid_reset)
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

TEST(pid_integration_hold)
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

TEST(pid_integration_hold_from_reset)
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

TEST(pid_output_limit)
{
    sf::PID pid;
    pid.kp = 100.0f;
    pid.ti = 1000.0f;
    pid.td = 0;
    pid.output_limit = 5.0f;

    float out = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(out, 5.0f, 1e-6f);  // Clamped to limit
}

TEST(pid_diagnostics_terms_and_flags)
{
    // The diagnostics must report the P/I/D terms, the pre-clamp sum and the saturation
    // flags without changing the output.
    // 診断値が P/I/D 項・クランプ前の合計・飽和フラグを、出力を変えずに報告すること。
    sf::PID pid;
    pid.kp = 2.0f;
    pid.ti = 1.0f;
    pid.td = 0.0f;
    pid.output_limit = 100.0f;
    const float out = pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_NEAR(pid.last_p_term, 2.0f, 1e-6f);
    ASSERT_NEAR(pid.last_i_term, pid.integral, 1e-9f);
    ASSERT_NEAR(pid.last_unclamped, pid.last_p_term + pid.last_i_term + pid.last_d_term, 1e-6f);
    ASSERT_NEAR(pid.last_output, out, 1e-9f);
    ASSERT_TRUE(!pid.last_output_saturated);
    ASSERT_TRUE(!pid.last_integral_limited);

    pid.output_limit = 1.0f;   // now the P term alone saturates / P 項だけで飽和する
    pid.compute(1.0f, 0.0f, 0.01f);
    ASSERT_TRUE(pid.last_output_saturated);
    ASSERT_NEAR(pid.last_output, 1.0f, 1e-6f);
    ASSERT_TRUE(pid.last_unclamped > 1.0f);
    ASSERT_TRUE(pid.last_integral_limited);   // anti-windup refused to integrate further

    pid.integration_enabled = false;
    pid.compute(0.0f, 0.0f, 0.01f);
    ASSERT_TRUE(pid.last_integral_limited);   // held integrator is reported / 保持中も報告
}

TEST(pid_derivative_on_measurement)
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

TEST(autotune_fit_and_tune)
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
TEST(autotune_fit_coherence_weighting)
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
TEST(autotune_fit_rejects_all_noise)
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

TEST(eskf_gyro_bias_deviation_clamp)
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
    // 起動校正がノミナルを種付けする。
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

TEST(wire_unified_layout)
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

TEST(wire_unified_entries)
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

    // Second entry follows the first; CtrlRef data_size 30 selects v3 on the PC.
    const size_t second = 919 + sizeof(WireControl);
    ASSERT_TRUE(buf[second] == kPktCtrlRef && buf[second + 1] == 30);

    ASSERT_TRUE(length == 917 + 2 + sizeof(WireControl) + 2 + sizeof(WireCtrlRef) + 1);
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(wire_status_packet)
{
    using namespace sf::datastream;

    WireStatusPayload payload = {};
    payload.uptime_ms    = 5000;
    payload.voltage      = 4.1f;
    payload.flight_state = 1;
    payload.pid_gains[0] = 1.83e-4f;
    payload.current_ma   = 612.5f;
    payload.vehicle_id[0] = 0xA1;
    payload.vehicle_id[1] = 0xB2;
    payload.vehicle_id[2] = 0xC3;

    uint8_t buf[64];
    const size_t length = buildStatusPacket(buf, 3, payload);

    // 60 bytes total — the size udp_capture.py expects for 0x4F v4 (gains + current + vehicle ID).
    ASSERT_TRUE(length == 60);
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

    // vehicle_id is appended after current_ma (offset 4 + 52 = 56), printed order.
    // vehicle_id は current_ma の後ろ（offset 56）に表記順で追記。
    ASSERT_TRUE(buf[56] == 0xA1 && buf[57] == 0xB2 && buf[58] == 0xC3);
}

// kPktAttitudeLoop200 (0x4E): pack a trace, check the byte layout the PC side decodes and the
// quantization scales (udp_capture.py FMT_ATTITUDE_LOOP200 '<18hH').
// kPktAttitudeLoop200（0x4E）: トレースを詰め、PC 側が復号するバイト配置と量子化スケールを検査。
TEST(wire_attitude_loop200_entry)
{
    using namespace sf::datastream;

    sf::AttitudeLoopTrace trace = {};
    trace.att_setpoint[0]  = 0.0349f;      // 2 deg roll
    trace.att_setpoint[1]  = -0.0175f;
    trace.tilt_estimate[1] = 0.01f;
    trace.att_p[0]         = 0.2f;
    trace.att_i[1]         = -0.05f;
    trace.att_output[0]    = 3.0f;
    trace.rate_i[0]        = 1.0e-3f;
    trace.rate_unclamped[1] = 6.0e-3f;
    trace.rate_output[1]   = 5.2e-3f;
    trace.tilt_excite      = 0.0349f;
    trace.flags            = sf::trace_flag::kExciteActive | sf::trace_flag::kRateOutputSaturated;

    WireAttitudeLoop200 samples[kAttitudeLoopSamplesPerPacket] = {};
    for (int k = 0; k < kAttitudeLoopSamplesPerPacket; ++k) {
        samples[k] = packAttitudeLoop(trace);
    }
    static_assert(sizeof(samples) == 160, "wire drift");

    sf::LogStreamSample batch[kSamplesPerPacket] = {};
    UnifiedPacketBuilder builder;
    builder.begin(0, batch);
    ASSERT_TRUE(builder.addEntry(kPktAttitudeLoop200, samples, sizeof(samples)));
    const size_t length = builder.finish();
    const uint8_t* buf = builder.buffer();

    ASSERT_TRUE(buf[917] == kPktAttitudeLoop200 && buf[918] == 160);
    ASSERT_TRUE(length == 917 + 2 + 160 + 1);

    int16_t field[20];
    memcpy(field, &buf[919 + 2 * 40], sizeof(field));   // sample 2
    // Field order = struct order: sp[2] tilt[2] p[2] i[2] d[2] out[2] rate_i[2] unclamped[2]
    // rate_out[2] excite flags.
    // 並びは構造体の順: sp[2] tilt[2] p[2] i[2] d[2] out[2] rate_i[2] unclamped[2] rate_out[2]
    // excite flags。
    ASSERT_TRUE(field[0] == 349 && field[1] == -175);   // att_setpoint x1e4
    ASSERT_TRUE(field[3] == 100);                       // tilt_estimate[1]
    ASSERT_TRUE(field[4] == 1000);                      // att_p[0] 0.2 x5000
    ASSERT_TRUE(field[7] == -250);                      // att_i[1] -0.05 x5000
    ASSERT_TRUE(field[10] == 15000);                    // att_output[0] 3.0 x5000
    ASSERT_TRUE(field[12] == 4000);                     // rate_i[0] 1e-3 x4e6
    ASSERT_TRUE(field[15] == 24000);                    // rate_unclamped[1] 6e-3 x4e6
    ASSERT_TRUE(field[17] == 20800);                    // rate_output[1] 5.2e-3 x4e6
    ASSERT_TRUE(field[18] == 349);                      // tilt_excite
    uint16_t flags;
    memcpy(&flags, &field[19], 2);
    ASSERT_TRUE(flags == (sf::trace_flag::kExciteActive | sf::trace_flag::kRateOutputSaturated));
    ASSERT_TRUE(xorChecksum(buf, length - 1) == buf[length - 1]);
}

TEST(wire_quantize_saturation)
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
TEST(wire_duty400_entry)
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

TEST(wire_quantize_duty_saturation)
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
TEST(wire_ctrl_output400_entry)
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
TEST(wire_flight_phase_and_flags_entries)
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

// Tilt test signal (tilt_test_signal.hpp): limits, peak normalisation, taper, abort.
// 傾きテスト信号: 上限・ピーク正規化・テーパ・中止。
TEST(tilt_signal_limits)
{
    using namespace sf::tilt_excite;
    const float tones[2] = {0.1f, 0.5f};
    const float peak = 6.0f * kDegToRad;
    ASSERT_TRUE(requestWithinLimits(0, 2, tones, peak, 30.0f));
    ASSERT_TRUE(requestWithinLimits(1, 1, tones, peak, kDurationMaxS));
    ASSERT_TRUE(!requestWithinLimits(2, 2, tones, peak, 30.0f));               // axis / 軸
    ASSERT_TRUE(!requestWithinLimits(0, 2, tones, 6.5f * kDegToRad, 30.0f));   // amplitude / 振幅
    ASSERT_TRUE(!requestWithinLimits(0, 2, tones, peak, 61.0f));               // duration / 時間
    ASSERT_TRUE(!requestWithinLimits(0, 2, tones, peak, 3.0f));                // shorter than 2 tapers
    const float slow[2] = {0.02f, 0.5f};
    const float fast[2] = {0.5f, 3.5f};
    ASSERT_TRUE(!requestWithinLimits(0, 2, slow, peak, 30.0f));                // below 0.03 Hz
    ASSERT_TRUE(!requestWithinLimits(0, 2, fast, peak, 30.0f));                // above 3 Hz
    ASSERT_TRUE(!requestWithinLimits(0, 0, tones, peak, 30.0f));               // no tone
    ASSERT_TRUE(!requestWithinLimits(0, 9, tones, peak, 30.0f));               // too many
}

TEST(tilt_signal_multisine_peak_and_crest)
{
    using namespace sf::tilt_excite;
    // 5 non-harmonic tones inside 0.05-1.5 Hz, 60 s. / 0.05〜1.5 Hz の非調和 5 トーン、60 s。
    const float tones[5] = {0.05f, 0.13f, 0.31f, 0.67f, 1.43f};
    const float peak = 4.0f * kDegToRad;
    const float tone_amp = normalizedToneAmplitude(tones, 5, peak, 60.0f);
    ASSERT_TRUE(tone_amp > 0.0f && tone_amp < peak);

    // Dense scan (1 kHz) of the REAL waveform: the peak must stay within the request.
    // 実波形の密な走査（1 kHz）: ピークが要求内に収まること。
    float max_abs = 0.0f;
    double sum_sq = 0.0;
    int n = 0;
    for (float t = 0.0f; t <= 60.0f; t += 0.001f) {
        const float v = tone_amp * unitToneSum(tones, 5, t);
        max_abs = fmaxf(max_abs, fabsf(v));
        sum_sq += static_cast<double>(v) * v;
        ++n;
    }
    ASSERT_TRUE(max_abs <= peak);
    ASSERT_TRUE(max_abs >= 0.9f * peak);   // not needlessly conservative / 過度に保守的でない
    const float rms = static_cast<float>(sqrt(sum_sq / n));
    const float crest = max_abs / rms;
    printf("    crest factor (5 tones, Schroeder) = %.2f\n", static_cast<double>(crest));
    ASSERT_TRUE(crest < 2.8f);             // in-phase worst case would be sqrt(2*5) = 3.16

    // Harmonic set (the case Schroeder phases are designed for): much lower crest factor.
    // 調和セット（シュレーダー位相の本来の想定）: 波高率ははるかに低い。
    const float harmonic[5] = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f};
    const float harmonic_amp = normalizedToneAmplitude(harmonic, 5, peak, 60.0f);
    float harmonic_max = 0.0f;
    double harmonic_sq = 0.0;
    int harmonic_n = 0;
    for (float t = 0.0f; t <= 60.0f; t += 0.001f) {
        const float v = harmonic_amp * unitToneSum(harmonic, 5, t);
        harmonic_max = fmaxf(harmonic_max, fabsf(v));
        harmonic_sq += static_cast<double>(v) * v;
        ++harmonic_n;
    }
    ASSERT_TRUE(harmonic_max <= peak);
    const float harmonic_crest = harmonic_max / static_cast<float>(sqrt(harmonic_sq / harmonic_n));
    printf("    crest factor (5 harmonic tones, Schroeder) = %.2f\n", static_cast<double>(harmonic_crest));
    ASSERT_TRUE(harmonic_crest < 2.0f);
}

TEST(tilt_signal_taper_complete_and_abort)
{
    using namespace sf::tilt_excite;
    sf::TiltExciteCommand cmd = {};
    cmd.axis = 1;
    cmd.tone_count = 1;
    cmd.frequency_hz[0] = 0.5f;
    cmd.peak_limit = 3.0f * kDegToRad;
    cmd.tone_amplitude = cmd.peak_limit;
    cmd.duration = 10.0f;

    TiltTestSignal signal;
    ASSERT_TRUE(signal.start(cmd));
    ASSERT_TRUE(signal.active() && signal.axis() == 1);

    const float dt = 0.0025f;
    float previous = 0.0f;
    float max_step = 0.0f;
    float max_abs = 0.0f;
    int cycles = 0;
    while (signal.active() && cycles < 10000) {
        const float v = signal.step(dt);
        max_step = fmaxf(max_step, fabsf(v - previous));
        max_abs = fmaxf(max_abs, fabsf(v));
        previous = v;
        ++cycles;
    }
    ASSERT_TRUE(!signal.active());
    ASSERT_TRUE(signal.lastReason() == sf::TiltExciteStop::Completed);
    ASSERT_NEAR(static_cast<float>(cycles) * dt, 10.0f, 0.02f);
    ASSERT_TRUE(max_abs <= cmd.peak_limit);
    // No step: one 2.5 ms sample can move at most (2*pi*f*A) * dt = 0.0003 rad (0.017 deg).
    // 段差なし: 2.5 ms で動ける量は高々 (2*pi*f*A)*dt。
    ASSERT_TRUE(max_step < 2.0f * 3.14159f * 0.5f * cmd.peak_limit * dt * 1.5f);
    ASSERT_NEAR(previous, 0.0f, 1e-3f);   // ends at zero / 0 で終わる

    // Hard stop clears at once; fade stop reaches zero within kAbortFadeS.
    // ハード停止は即時クリア、フェード停止は kAbortFadeS 以内に 0。
    ASSERT_TRUE(signal.start(cmd));
    for (int i = 0; i < 2000; ++i) signal.step(dt);   // 5 s in
    signal.stop(sf::TiltExciteStop::PhaseChanged, false);
    ASSERT_TRUE(!signal.active() && signal.lastReason() == sf::TiltExciteStop::PhaseChanged);
    ASSERT_TRUE(signal.step(dt) == 0.0f);

    ASSERT_TRUE(signal.start(cmd));
    for (int i = 0; i < 2000; ++i) signal.step(dt);
    signal.stop(sf::TiltExciteStop::StickMoved, true);
    ASSERT_TRUE(signal.active());   // still fading / フェード中
    int fade_cycles = 0;
    while (signal.active() && fade_cycles < 1000) { signal.step(dt); ++fade_cycles; }
    ASSERT_TRUE(!signal.active() && signal.lastReason() == sf::TiltExciteStop::StickMoved);
    ASSERT_TRUE(static_cast<float>(fade_cycles) * dt <= kAbortFadeS + 0.01f);
}

TEST(wire_quantize_flip_phi_saturation)
{
    using namespace sf::datastream;
    ASSERT_TRUE(quantizeFlipPhi(6.283f) == 6283);       // one full turn
    ASSERT_TRUE(quantizeFlipPhi(1000.0f) == 32767);     // saturate, not wrap / 巻き戻らず飽和
    ASSERT_TRUE(quantizeFlipPhi(-1000.0f) == -32767);
}

// Worst case: every entry the firmware can emit in one packet must fit under
// kUnifiedMaxSize, otherwise addEntry() silently drops the LAST one (mag) —
// see the kUnifiedMaxSize doc. Sizes mirror DataStream::appendEntries().
// 最悪ケース: 1 パケットにファームが積み得る全エントリが kUnifiedMaxSize に収まる
// こと。収まらないと addEntry() が最後（mag）を黙って弾く。サイズは
// DataStream::appendEntries() と対応。
TEST(wire_unified_worst_case_fits)
{
    using namespace sf::datastream;
    constexpr size_t kEntryHeader = 2;
    constexpr size_t kFixedPart   = 917;   // header + 8 blocks + entry_count
    constexpr size_t kDuty        = kEntryHeader + sizeof(WireDuty400) * kSamplesPerPacket;
    constexpr size_t kCtrlOutput  = kEntryHeader + sizeof(WireControlOutput400) * kSamplesPerPacket;
    constexpr size_t kPhase       = kEntryHeader + sizeof(WireFlightPhase400) * kSamplesPerPacket;
    constexpr size_t kFlags       = kEntryHeader + sizeof(WireFlightFlags);
    constexpr size_t kControl     = kEntryHeader + sizeof(WireControl);
    constexpr size_t kCtrlRef     = kEntryHeader + sizeof(WireCtrlRef);
    constexpr size_t kFlow        = (kEntryHeader + sizeof(WireFlow)) * 2;   // 2 per packet at 100 Hz
    constexpr size_t kTof         = kEntryHeader + sizeof(WireTof);
    constexpr size_t kBaro        = kEntryHeader + sizeof(WireBaro);
    constexpr size_t kMag         = kEntryHeader + sizeof(WireMag);
    constexpr size_t kAttitude    = kEntryHeader + sizeof(WireAttitudeLoop200) * kAttitudeLoopSamplesPerPacket;
    constexpr size_t kChecksum    = 1;
    constexpr size_t kTotal = kFixedPart + kDuty + kCtrlOutput + kPhase + kFlags + kControl +
                              kCtrlRef + kFlow + kTof + kBaro + kMag + kAttitude + kChecksum;
    ASSERT_TRUE(kTotal == 1447);                 // documented in the kUnifiedMaxSize comment
    ASSERT_TRUE(kTotal <= kUnifiedMaxSize);
    ASSERT_TRUE(kUnifiedMaxSize <= 1472);        // never IP-fragmented on a 1500-byte MTU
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

TEST(tello_state_all_keys_present)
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

TEST(land_firm_ground)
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
TEST(land_stalled_descent_ground_effect)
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
TEST(land_low_hover_not_landing)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, false, 5, 30);   // airborne
    feed(mgr, 0.08f, true, true, 0.02f, false, 40, 30);  // hover at 8cm, NOT a landing descent
    ASSERT_TRUE(!mgr.isLandingDetected());               // must not false-trigger
}

// Disarmed clears the landing latch (ready for the next flight).
// disarmed で着陸ラッチをクリア（次飛行に備える）。
TEST(land_disarm_clears)
{
    sf::TakeoffLandingMgr mgr;
    mgr.init();
    feed(mgr, 0.30f, true, true, 0.30f, true, 5, 30);
    feed(mgr, 0.08f, true, true, 0.02f, true, 30, 30);
    ASSERT_TRUE(mgr.isLandingDetected());
    feed(mgr, 0.01f, false, false, 0.0f, false, 2, 30);  // disarmed
    ASSERT_TRUE(!mgr.isLandingDetected());
}

int main()
{
    printf("=== vehicle Unit Tests ===\n\n");

    printf("[sf_math]\n");
    run_vec3_add();
    run_vec3_cross();
    run_vec3_norm();
    run_quat_identity_rotate();
    run_quat_90deg_z_rotate();
    run_quat_normalize();
    run_quat_from_rotvec();
    run_quat_to_euler_identity();
    run_quat_dcm_identity();

    printf("\n[ESKF]\n");
    run_eskf_init_identity();
    run_eskf_predict_stationary();
    run_eskf_predict_freefall();
    run_eskf_tof_update();
    run_eskf_reset_position();
    run_eskf_gyro_bias_deviation_clamp();
    run_autotune_fit_and_tune();
    run_autotune_fit_coherence_weighting();
    run_autotune_fit_rejects_all_noise();

    printf("\n[PID]\n");
    run_pid_proportional();
    run_pid_integral();
    run_pid_reset();
    run_pid_integration_hold();
    run_pid_integration_hold_from_reset();
    run_pid_output_limit();
    run_pid_derivative_on_measurement();
    run_pid_diagnostics_terms_and_flags();

    printf("\n[Tilt test signal]\n");
    run_tilt_signal_limits();
    run_tilt_signal_multisine_peak_and_crest();
    run_tilt_signal_taper_complete_and_abort();

    printf("\n[DataStream wire]\n");
    run_wire_unified_layout();
    run_wire_unified_entries();
    run_wire_status_packet();
    run_wire_quantize_saturation();
    run_wire_duty400_entry();
    run_wire_quantize_duty_saturation();
    run_wire_ctrl_output400_entry();
    run_wire_flight_phase_and_flags_entries();
    run_wire_attitude_loop200_entry();
    run_wire_quantize_flip_phi_saturation();
    run_wire_unified_worst_case_fits();

    printf("\n[Tello state]\n");
    run_tello_state_all_keys_present();

    printf("\n[TakeoffLanding]\n");
    run_land_firm_ground();
    run_land_stalled_descent_ground_effect();
    run_land_low_hover_not_landing();
    run_land_disarm_clears();

    printf("\n=== Results: %d/%d passed, %d failed ===\n",
           tests_passed, tests_run, tests_failed);

    return tests_failed > 0 ? 1 : 0;
}
