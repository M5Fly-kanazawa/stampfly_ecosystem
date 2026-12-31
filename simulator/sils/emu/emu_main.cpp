/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file emu_main.cpp
 * @brief StampFly emulator host entry — runs the REAL firmware app_main on host,
 *        with the MuJoCo Plant wired to the virtual board (E1).
 *        StampFly エミュレータのホスト入口 — 実 app_main をホストで動かし、MuJoCo
 *        Plant を仮想ボードに接続（E1）。
 *
 * E0: app_main + 14 tasks link and run against inert virtual devices.
 * E1: the BMI270 SPI device + LEDC motors are backed by the MuJoCo Plant, so the
 *     REAL BMI270 driver feeds the REAL estimator with Plant-sourced IMU, and the
 *     control output drives the motors back into the physics — a real closed
 *     hardware loop through the unmodified firmware.
 *
 * @design simulator/sils/RESET_PLAN.md §5-7 — run the real firmware unmodified  [--]
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>    // strcmp — parse the SILS_EMU_NOISE level
#include <fcntl.h>    // fcntl, O_NONBLOCK — non-blocking host stdin for the CLI
#include <unistd.h>   // STDIN_FILENO
#include <fstream>    // SILS_EMU_PARAMS_FILE — general param overrides (GUI)
#include <string>
#include <sstream>

#include "scheduler.hpp"
#include "plant.hpp"
#include "virtual_board.hpp"
#include "topics.hpp"
#include "data_types.hpp"
#include "params.hpp"           // P2-3 contrast: toggle calibration.enable via env
#include "scenario.hpp"          // P8: deterministic *.scn scripted-input driver
#include "scenario_inject.hpp"   // pairing NVS seed (boot Paired unless SILS_EMU_UNPAIRED)
#include "console_feeder.hpp"    // P8: scripted console bytes → firmware stdin
#include "emu_record.hpp"        // P8: virtual-time-stamped input/event log
#include "emu_flightlog.hpp"     // StampFly flight-log v1 bundle recorder (SILS_EMU_FLIGHTLOG)
#include "emu_realtime.hpp"      // P6 stage 1: wall-clock pacing (SILS_EMU_REALTIME)
#include "lockstep_bridge.hpp"   // external loop in step with the virtual clock (SILS_EMU_BRIDGE_OUT/IN)
#include "rc_stdin.hpp"          // P6 stage 1: live RC-over-stdin (SILS_EMU_RC_STDIN)
#include "nonfinite_guard.hpp"   // sf::nonFiniteStageName (final nonfinite line)
#include "flight_state.hpp"      // sf::flightStateName / sf::flightModeName (STATE HUD line)
#include "sf_math.hpp"           // sf::math::Quat (STATE HUD line: attitude → Euler)
#include "tasks.hpp"             // sf::tasks::flush_log_sink() before _Exit
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" void app_main(void);

namespace {

sils::Plant g_plant;
int64_t    g_last_step_us = 0;

// Start clearance above the resting height [m]: the craft is released this far above the
// floor and settles onto the ground standoff (Plant::restHeightM()).
// 静止高さの上の開始クリアランス [m]: 床からこの分だけ上で放し、地上の底上げ
// （Plant::restHeightM()）へ着地して静止する。
constexpr float kStartClearanceM = 0.0027f;

// P6 stage 1 (keyboard-piloted SILS): print a one-line HUD state row at ~30Hz,
// ONLY in realtime mode (a non-realtime batch run would flood stdout with
// lines nobody reads, and the log-anchored *.scn `.expect` assertions never
// look for this prefix, so it is harmless either way — but gating on realtime
// keeps the normal/regression console output exactly as before it existed).
// Reads the REAL firmware's own published estimate/mode/power topics — the
// same numbers `sf sils fly`'s HUD and a real telemetry client would see.
// P6 stage 1（キーボード操縦SILS）: ~30Hzで状態行を1行出力（realtimeモード限定 —
// バッチ実行だと誰も読まない行でstdoutが埋まる。*.scn の `.expect` はログ内容で
// 判定するがこのprefixは探さないのでどちらでも無害。realtime限定にすることで
// 通常/再確認試験のコンソール出力を本機能追加前と完全に同じに保つ）。
// 実ファーム自身が発行する推定/モード/電源トピックを読む — `sf sils fly` の HUD や
// 実テレメトリクライアントが見るのと同じ数値。
void print_state_line_if_due(int64_t now_us)
{
    if (!sils_realtime_enabled()) return;

    static int64_t next_us = 0;
    if (now_us < next_us) return;
    constexpr int64_t kStatePeriodUs = 33'000;   // ~30 Hz
    next_us = now_us + kStatePeriodUs;

    const sf::StateEstimate est  = sf::estimate_state.latest();
    const sf::SystemMode    mode = sf::system_mode.latest();
    const sf::PowerData     pwr  = sf::sensor_power.latest();

    constexpr float kRad2Deg = 57.2957795131f;
    const sf::math::Quat q(est.attitude[0], est.attitude[1], est.attitude[2], est.attitude[3]);
    sf::math::Vec3 e{0.0f, 0.0f, 0.0f};
    const float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 > 1e-6f) e = q.to_euler();   // [rad] (x=roll, y=pitch, z=yaw)

    const float alt = -est.position[2];   // NED z (down+) → altitude (up+)
    const char* state_name = sf::flightStateName(static_cast<sf::FlightState>(mode.state));
    const char* mode_name  = sf::flightModeName(static_cast<sf::FlightMode>(mode.sub_mode));

    // "STATE " prefix (never used by any other emu log line) lets a reader
    // (e.g. `sf sils fly`'s HUD) pick this out of the mixed firmware log stream
    // with a trivial startswith() check.
    // 「STATE 」接頭辞（他のemuログ行では使わない）により、読み手（`sf sils fly`の
    // HUD等）が混在するファームログの中から単純な startswith() で拾える。
    std::printf("STATE t=%.3f alt=%.3f roll=%.2f pitch=%.2f yaw=%.2f mode=%s:%s%s vbatt=%.2f\n",
                (double)now_us * 1e-6, alt, e.x * kRad2Deg, e.y * kRad2Deg, e.z * kRad2Deg,
                state_name, mode_name, mode.armed ? "*" : "", pwr.voltage);
}

// Scheduler advance hook: step the physics by the elapsed virtual time, pushing
// the latched motor duties into the Plant (the BMI270 device then reads the new
// IMU on the firmware's next SPI read).
// スケジューラ advance フック: 経過仮想時間ぶん物理を進める。
void on_advance(int64_t now_us)
{
    if (now_us > g_last_step_us) {
        const float dt = (float)(now_us - g_last_step_us) * 1e-6f;
        sils_board_step_plant(dt);
        g_last_step_us = now_us;
        // Record one flight-log bundle sample: a truth.csv row at the fixed
        // virtual cadence, plus (via the vehicle-topic glue) the firmware
        // streams edge-detected on the new IMU sample. No-op unless
        // SILS_EMU_FLIGHTLOG was set.
        // フライトログ一式を1サンプル記録: 固定間隔の truth.csv 行、および
        // （vehicle トピック glue 経由で）新しい IMU サンプルでエッジ検出した
        // ファームストリーム。SILS_EMU_FLIGHTLOG 未設定なら no-op。
        sils_emu_flightlog_sample(now_us, &g_plant);
    }

    // P6 stage 1 (keyboard-piloted SILS) — every hook below is a cached env-var
    // check that is a complete no-op on the default path (neither env var
    // set), so normal/regression runs are byte-identical to before this block
    // existed. Placed OUTSIDE the `now_us > g_last_step_us` guard above so
    // pacing/stdin-draining/HUD also run on the t=0 call (the very first
    // on_advance, before the scheduler's run loop starts).
    // P6 stage 1（キーボード操縦SILS）— 以下は全てキャッシュ済みenv判定で、
    // 両env変数とも未設定の既定経路では完全なno-op（本ブロック追加前と
    // byte-identical）。上のg_last_step_usガードの外に置き、t=0呼び出し
    // （スケジューラのrunループ開始前、最初のon_advance）でもペーシング/
    // stdin排出/HUDが動くようにする。
    sils_realtime_pace(now_us);
    sils_rc_stdin_tick(now_us);
    if (sils_rc_stdin_quit_requested()) {
        std::printf("[emu] 'quit' received via RC-over-stdin — shutting down\n");
        sf::tasks::flush_log_sink();   // lines still in the log sink would be lost by _Exit / シンクに残る行は _Exit で失われる
        std::fflush(stdout);
        std::fflush(stderr);
        // Same rationale as the normal end-of-run _Exit(0) below: the firmware's
        // static singletons are never destructed on real hardware, so skip
        // static destruction here too (see the long comment at the bottom of
        // main() for the full argument).
        // 通常終了時の_Exit(0)と同じ理由: 実機ではファームの静的シングルトンは
        // 破棄されないため、ここでも静的破棄を動かさない（詳しい根拠はmain()末尾の
        // 長いコメント参照）。
        std::_Exit(0);
    }
    print_state_line_if_due(now_us);

    // External loop in step with the virtual clock; no-op unless SILS_EMU_BRIDGE_OUT/IN are set.
    // 仮想時計に同期した外部ループ。SILS_EMU_BRIDGE_OUT/IN が未設定なら何もしない。
    if (sils_lockstep_bridge_tick(now_us, g_plant)) {
        std::printf("[emu] lockstep bridge closed — shutting down\n");
        sf::tasks::flush_log_sink();
        std::fflush(stdout);
        std::fflush(stderr);
        std::_Exit(0);   // same reason as the 'quit' path above / 上の 'quit' の経路と同じ理由
    }
}

// Build the Plant config from the environment. Sensor noise stays OFF unless
// SILS_EMU_NOISE selects a level: n0 (static white + bias + RW), n1 (n0 + broadband
// throttle vibration), or n2 (n1 + band-limited vibration + ToF/baro observation
// noise). Seed is overridable via SILS_EMU_SEED. Unset/off → byte-identical.
// 環境変数から Plant 設定を作る。SILS_EMU_NOISE で準位選択: n0（静的）/ n1（n0＋広帯域
// スロットル振動）/ n2（n1＋帯域制限振動＋ToF/baro 観測ノイズ）。未設定/off は byte-identical。
sils::Plant::Config plant_config_from_env()
{
    sils::Plant::Config cfg;   // defaults: noise OFF (clean path unchanged)

    // Battery sag/discharge model ON for the closed-loop emulator: the full firmware
    // runs power_task and reads the live INA3221 voltage to compensate thrust→duty,
    // so the dynamic supply is consistent end-to-end (Model Identity). Override with
    // SILS_EMU_BATTERY=off for an ideal constant supply (debugging / A-B contrast).
    // 閉ループ emu では電池電圧低下モデル ON（full firmware が power_task 稼働＋実 INA3221 電圧で
    // thrust→duty 補償）。動的電源が端から端まで整合（Model Identity）。SILS_EMU_BATTERY=off で
    // 理想定電圧（デバッグ/A-B 対照）に切替。
    cfg.batt_model_enable = true;
    if (const char* batt = std::getenv("SILS_EMU_BATTERY")) {
        if (std::strcmp(batt, "off") == 0) cfg.batt_model_enable = false;
    }
    // SILS_EMU_BATT_INITIAL_FRAC = initial state of charge [0..1] (Config::batt_initial_frac,
    // default 1.0 = 4.2 V open-circuit). Used by the flip robustness sweeps to start the
    // scenario at a lower battery voltage (OCV is linear 3.3 V..4.2 V in SoC).
    // SILS_EMU_BATT_INITIAL_FRAC = 初期充電率 [0..1]（既定 1.0 = 開放電圧 4.2 V）。宙返りの
    // 頑健性掃引で低い電池電圧から始めるために使う（OCV は SoC に対し 3.3〜4.2 V の線形）。
    if (const char* bf = std::getenv("SILS_EMU_BATT_INITIAL_FRAC")) {
        const float frac = (float)std::atof(bf);
        if (frac > 0.0f && frac <= 1.0f) { cfg.batt_initial_frac = frac;
            std::printf("[emu] battery initial SoC override = %.3f\n", cfg.batt_initial_frac); }
    }

    // Opt-in physics knobs (default OFF). SILS_EMU_GROUND_EFFECT = near-floor lift gain;
    // SILS_EMU_TURBULENCE = 1-3 Hz lateral turbulence force [N] (wobble-minimization study).
    // These must be read BEFORE the noise early-return below so they apply with or without noise.
    // オプトイン物理ノブ（既定OFF）。noise の早期 return より前に読む（ノイズ有無に依らず適用）。
    if (const char* ge = std::getenv("SILS_EMU_GROUND_EFFECT")) {
        float gain = (std::strcmp(ge, "1") == 0 || std::strcmp(ge, "on") == 0) ? 0.30f
                                                                               : (float)std::atof(ge);
        if (gain > 0.0f) { cfg.ge_gain = gain;
            std::printf("[emu] ground effect ON (gain=%.2f)\n", cfg.ge_gain); }
    }
    if (const char* tb = std::getenv("SILS_EMU_TURBULENCE")) {
        float amp = (float)std::atof(tb);
        if (amp > 0.0f) { cfg.turbulence_n = amp;
            std::printf("[emu] turbulence ON (amplitude=%.3f N, 1-3 Hz)\n", cfg.turbulence_n); }
    }
    // SILS_EMU_THRUST_EFF overrides the plant real-vs-ideal thrust efficiency. DEFAULT
    // 0.7133 as of 2026-08-22 (backlog #3, see paragraph below); briefly 1.0 as of
    // 2026-07-26 (backlog #2, motor ODE) before that: the prior-prior default 0.893 =
    // 1/1.12 was a fudge compensating for the pre-2026-07-15 Ct (1.00e-8) being ~1.49x
    // too large vs the 2026-07-15 thrust-stand measurement (6.7e-9) then wired in
    // directly -- with that (then believed accurate) smaller Ct in place, the
    // compensation was no longer warranted. NOTE (2026-08-03): that thrust-stand Ct
    // was itself RETRACTED (no valid simultaneous voltage/RPM/thrust measurement
    // exists for the new propeller) and Ct reverted to a PROVISIONAL 1.00e-8 (see
    // plant.hpp's Config::thrust_efficiency comment) -- the (then-current) 1.0 default
    // was NOT reassessed as part of that retraction. Lower it (e.g. below the default)
    // to model a WORN/weaker airframe, or raise it for a FRESH/stronger one,
    // reproducing an over/under-thrust (hover duty shift + auto-takeoff climb-rate
    // shift). OFF by default (env var unset -> the Config default above is used
    // unmodified).
    // SILS_EMU_THRUST_EFF はプラント実/理想推力効率を上書き。既定 0.7133（2026-08-22,
    // バックログ#3, 下段落参照）。その前は一時期 既定 1.0（2026-07-26, バックログ#2,
    // モータODE化）: さらにその前の既定 0.893=1/1.12 は2026-07-14以前のCt(1.00e-8)が
    // 2026-07-15のthrust stand実測(6.7e-9、当時直接配線)より約1.49倍過大だったことを
    // 打ち消すファッジ係数だった -- その（当時は正確とされていた）小さいCtを配線
    // した状態では補正は不要と判断された。注記（2026-08-03）: そのthrust stand Ct自体
    // が撤回（新プロペラでの電圧/回転数/推力の有効な同時計測が存在しないため）され、Ctは
    // 暫定値1.00e-8に戻った（plant.hpp の Config::thrust_efficiency コメント参照）——
    // この（当時の）既定1.0はそのCt撤回に伴って再検討されていない。値を下げて摩耗/弱い
    // 機体、上げて新品/強い機体を模擬し、過不足推力（ホバー duty シフト＋自動離陸上昇率
    // シフト）を再現。既定 OFF（環境変数未設定なら上の Config 既定のまま）。
    //
    // UPDATE (2026-08-22, backlog #3): the default changed again, 1.0 -> 0.7133. The
    // firmware's static motor curve (SSOT legacy_motor_curve family) and this Plant's
    // ODE (measured_2026_07 family) describe two DIFFERENT motors: unscaled, the Plant
    // outputs 1.252x the firmware's commanded thrust at hover, and combined with
    // hover.thrust_corr=1.12 that was 1.402x the airframe weight. thrust_efficiency =
    // 0.7133 = 1/1.402 cancels that gap so feed-forward lands exactly at hover -- a
    // stand-in for the real, unmeasured difference between the idealized ODE and the
    // flight-proven firmware+airframe combo, pending a bench V-ω-T co-measurement that
    // could let this return to 1.0 (see plant.hpp's Config::thrust_efficiency comment
    // and docs/architecture/simulation-policy.md backlog #3).
    // 追記（2026-08-22, バックログ#3）: 既定値が再度変更され、1.0→0.7133 になった。
    // ファームの静的モータ曲線（SSOT legacy_motor_curve 系）と本 Plant の ODE
    // （measured_2026_07 系）は別のモータを記述しており、無補正だとホバー点でプラントは
    // ファーム指令推力の1.252倍を出し、hover.thrust_corr=1.12 と合わせて機体重量の
    // 1.402倍過大推力だった。thrust_efficiency=0.7133=1/1.402 はその差を打ち消して
    // 「フィードフォワードでちょうどホバーする」状態にする値 —— 理想 ODE と、飛行実証
    // 済みのファーム＋実機の組み合わせとの、未計測の差の暫定的な代理値。ベンチ V-ω-T
    // 同時計測が済めば 1.0 に戻せる見込み（plant.hpp の Config::thrust_efficiency
    // コメントおよび docs/architecture/simulation-policy.md バックログ#3 参照）。
    //
    // UPDATE (2026-10-30): the default is now sils_params::plant::THRUST_EFFICIENCY =
    // 1.0 (SSOT bench_2026_10_15). The plant uses the bench Ct with the measured R_out(D)
    // drive, which removes the two-motor-family mismatch the 0.7133 above papered over
    // (see plant.hpp's Config::thrust_efficiency comment).
    // 追記（2026-10-30）: 既定値は sils_params::plant::THRUST_EFFICIENCY = 1.0（SSOT
    // bench_2026_10_15）。プラントはベンチの Ct と実測 R_out(D) 駆動を使い、上の 0.7133 が
    // 帳尻を合わせていた「2 モータ族の不一致」は解消した（plant.hpp の
    // Config::thrust_efficiency コメント参照）。
    // UPDATE (2026-10-31): the default is now sils_params::plant::THRUST_EFFICIENCY = 0.976,
    // determined from the flight hover balance (299 hover samples in 9 flight logs; see
    // plant.hpp's Config::thrust_efficiency comment).
    // 追記（2026-10-31）: 既定値は sils_params::plant::THRUST_EFFICIENCY = 0.976。飛行ログの
    // ホバー釣り合い（9 本の飛行ログの 299 サンプル）から決定（plant.hpp の
    // Config::thrust_efficiency コメント参照）。
    if (const char* te = std::getenv("SILS_EMU_THRUST_EFF")) {
        float eff = (float)std::atof(te);
        if (eff > 0.0f) { cfg.thrust_efficiency = eff;
            std::printf("[emu] thrust efficiency override = %.3f (default %.4f)\n", cfg.thrust_efficiency,
                        sils_params::plant::THRUST_EFFICIENCY); }
    }
    // SILS_EMU_TORQUE_AUTHORITY overrides the plant's roll/pitch differential-torque
    // authority (Config::torque_authority; NET vertical thrust is unaffected — see
    // plant.hpp's Config comment and substep()'s redistribution formula). hikoki64
    // §3.3 SILS injection study (2026-08-02): in-flight system ID attributes the
    // divergence to ~0.4-0.7x motor torque effectiveness. Unlike SILS_EMU_THRUST_EFF
    // (which also cuts net thrust and was found to stall takeoff/hover at this
    // magnitude), this knob isolates the differential/attitude-authority loss.
    // SILS_EMU_TORQUE_AUTHORITY はプラントのロール/ピッチ差動トルク効き（Config::
    // torque_authority; 正味鉛直推力は無影響 — plant.hpp の Config コメントと substep()
    // の再配分式参照）を上書き。hikoki64 §3.3 SILS注入実験（2026-08-02）: 実飛行同定は
    // 発散を約0.4-0.7倍のモータトルク効きに帰属。SILS_EMU_THRUST_EFF（正味推力も削減し、
    // この規模では離陸/ホバーが止まると判明）と異なり、本ノブは差動/姿勢権限の損失のみ切り分ける。
    if (const char* ta = std::getenv("SILS_EMU_TORQUE_AUTHORITY")) {
        float ta_val = (float)std::atof(ta);
        if (ta_val > 0.0f) { cfg.torque_authority = ta_val;
            std::printf("[emu] torque authority override = %.3f (default 1.0)\n", cfg.torque_authority); }
    }
    // SILS_EMU_FLOW_SCALE overrides the plant's optical-flow velocity under-read model
    // (Config::flow_vel_scale). hikoki64 §3.3 SILS injection study (2026-08-02): the
    // real PMW3901 pipeline was identified to read ~0.66x true velocity near the
    // divergence frequency. Lower it (e.g. 0.66) to reproduce that under-read; unset
    // -> the Config default 1.0 (no effect, byte-identical clean path) is used.
    // SILS_EMU_FLOW_SCALE はプラントの光学フロー速度過小読みモデル（Config::flow_vel_scale）
    // を上書き。hikoki64 §3.3 SILS注入実験（2026-08-02）: 実機 PMW3901 パイプラインは発散
    // 周波数近傍で真速度の約0.66倍しか読めないと同定。下げて(例: 0.66)再現。未設定なら
    // Config既定1.0（無効、バイト一致クリーン経路）。
    if (const char* fs = std::getenv("SILS_EMU_FLOW_SCALE")) {
        float scale = (float)std::atof(fs);
        if (scale > 0.0f) { cfg.flow_vel_scale = scale;
            std::printf("[emu] flow velocity scale override = %.3f (default 1.0)\n", cfg.flow_vel_scale); }
    }
    // SILS_EMU_MOTOR_DELAY = duty-path transport delay [ms] (model-match retrofit #1,
    // docs/architecture/simulation-policy.md backlog #1). Real-hw identified L =
    // 14.7/8.4/11.0 ms (roll/pitch/yaw); current SILS has no explicit dead time. OFF
    // by default (0 ms, byte-identical clean path).
    // SILS_EMU_MOTOR_DELAY = duty 経路の輸送遅れ[ms]（モデル一致改修#1）。実機同定
    // L=14.7/8.4/11.0ms（roll/pitch/yaw）、現状 SILS に明示的なむだ時間は無い。既定 OFF。
    if (const char* md = std::getenv("SILS_EMU_MOTOR_DELAY")) {
        float delay_ms = (float)std::atof(md);
        if (delay_ms >= 0.0f) { cfg.motor_delay_ms = delay_ms;
            std::printf("[emu] motor transport delay override = %.2f ms\n", cfg.motor_delay_ms); }
    }
    // SILS_EMU_MOTOR_SLEW = duty slew-rate limit [duty/s] (Config::motor_slew_per_s;
    // default 0 = off; the 2026-10-02 flip-log fit was discontinued 2026-10-31).
    // SILS_EMU_MOTOR_SLEW = duty スルーレート制限 [duty/s]（既定 0 = OFF。2026-10-02 の
    // 宙返りログのフィットは 2026-10-31 に廃止）。
    if (const char* sl = std::getenv("SILS_EMU_MOTOR_SLEW")) {
        float v = (float)std::atof(sl);
        if (v >= 0.0f) { cfg.motor_slew_per_s = v;
            std::printf("[emu] motor duty slew limit override = %.2f duty/s\n",
                        cfg.motor_slew_per_s); }
    }
    // SILS_EMU_IMU_GYRO_RANGE_DPS / SILS_EMU_IMU_ACCEL_RANGE_G override the plant's
    // IMU measurement-range saturation (Config::imu_gyro_range_dps/imu_accel_range_g,
    // plant.hpp; flip-maneuver-plan.md §5.2). Unlike the OFF-by-default knobs above,
    // this clamp is ALWAYS ON at the firmware's BMI270 defaults (2000 dps / 8 g) --
    // these env vars only let a scenario pick a NON-default range (e.g. an
    // artificially small one, to prove the clamp is effective) or disable it (<=0).
    // Unset -> the Config default (2000/8) is used unmodified.
    // SILS_EMU_IMU_GYRO_RANGE_DPS / SILS_EMU_IMU_ACCEL_RANGE_G はプラントの IMU
    // レンジ飽和（Config::imu_gyro_range_dps/imu_accel_range_g、plant.hpp;
    // flip-maneuver-plan.md §5.2）を上書きする。上のノブ群と違いこのクランプは
    // ファーム既定（2000dps/8g）で常時有効 -- これらの環境変数は既定と異なるレンジ
    // （例: 効果を確認するための極端に小さい値）を選ぶか、無効化（0以下）するためだけに
    // 使う。未設定なら Config 既定（2000/8）のまま。
    if (const char* gr = std::getenv("SILS_EMU_IMU_GYRO_RANGE_DPS")) {
        cfg.imu_gyro_range_dps = (float)std::atof(gr);
        std::printf("[emu] IMU gyro range override = %.1f dps (default 2000, <=0 disables)\n",
                    cfg.imu_gyro_range_dps);
    }
    if (const char* ar = std::getenv("SILS_EMU_IMU_ACCEL_RANGE_G")) {
        cfg.imu_accel_range_g = (float)std::atof(ar);
        std::printf("[emu] IMU accel range override = %.2f g (default 8, <=0 disables)\n",
                    cfg.imu_accel_range_g);
    }

    const char* noise = std::getenv("SILS_EMU_NOISE");
    if (!noise) return cfg;
    const bool n0 = (std::strcmp(noise, "n0") == 0);
    const bool n1 = (std::strcmp(noise, "n1") == 0);
    const bool n2 = (std::strcmp(noise, "n2") == 0);
    if (n0 || n1 || n2) {
        cfg.noise.enable        = true;
        cfg.noise.vib_enable    = (n1 || n2);   // throttle-dependent vibration
        cfg.noise.vib_bandlimit = n2;           // n2: band-limit the vibration spectrum
        cfg.noise.obs_enable    = n2;           // n2: ToF/baro observation noise
        if (const char* seed = std::getenv("SILS_EMU_SEED")) {
            cfg.noise.seed = (uint32_t)std::atoi(seed);
        }
        std::printf("[emu] sensor noise: %s ON (seed=%u%s%s)\n", noise, cfg.noise.seed,
                    (n1 || n2) ? ", vibration" : "",
                    n2 ? " (band-limited) + ToF/baro obs" : "");
    }
    return cfg;
}

// Fault injection: write a value that is not finite (NaN, infinity) into a float parameter,
// past the range check that params::set_float applies to every value that reaches the vehicle
// (the CLI, the API, the NVS load). Only this SILS driver does so, to test the non-finite number
// check downstream of the parameters; the check of the vehicle itself stays as it is. The
// parameter's change callback runs as it does after a set.
// 故障注入: 有限でない値（NaN・無限大）を、float パラメータへ範囲検査を通さずに書き込む。
// 範囲検査（params::set_float）は機体に届くすべての値（CLI・API・NVS の読み込み）に掛かる。
// それを通さないのはこの SILS の駆動部だけで、パラメータより下流の有限でない数の検査を試すため。
// 機体側の検査はそのまま。変更コールバックは、設定の後と同じく呼ぶ。
bool injectNonFiniteFloatParam(const sf::params::ParamEntry& entry, float value)
{
    *static_cast<float*>(entry.value_ptr) = value;
    std::printf("[emu] PARAMS_FILE: '%s'=%g written without the range check (fault injection)\n",
                entry.name, static_cast<double>(value));
    if (entry.callback) {
        entry.callback();
    }
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    // P6 stage 1 (keyboard-piloted SILS): MUST run before STDIN_FILENO is
    // repurposed below — it dup()s the process's REAL stdin first. No-op
    // unless SILS_EMU_RC_STDIN is set (see rc_stdin.hpp).
    // P6 stage 1（キーボード操縦SILS）: 下でSTDIN_FILENOが差し替えられる前に必ず
    // 実行 — プロセスの実stdinを先にdup()する。SILS_EMU_RC_STDIN未設定ならno-op
    // （rc_stdin.hpp 参照）。
    sils_rc_stdin_init();

    const char* model_path =
        (argc > 1) ? argv[1] : "simulator/sils/models/stampfly.xml";
    const int64_t duration_us =
        (argc > 2) ? (int64_t)std::atoll(argv[2]) : 1'000'000;   // 1 s default

    std::setvbuf(stdout, nullptr, _IONBF, 0);   // unbuffered: keep logs across _Exit
    std::setvbuf(stderr, nullptr, _IONBF, 0);
    std::printf("[emu] === StampFly emulator: vehicle app_main on host ===\n");

    // Non-blocking, never-written pipe as stdin so the firmware's CLI read() gets
    // EAGAIN (not block, not EOF). A scenario "key" event writes scripted bytes here
    // via the console feeder. Same pattern as emu_main_generic.cpp.
    // 非ブロッキングの空パイプを stdin に被せ CLI read() を EAGAIN にする。シナリオの key
    // 事象がフィーダ経由で書き込む。emu_main_generic.cpp と同じ手法。
    int cli_pipe[2];
    if (pipe(cli_pipe) == 0) {
        fcntl(cli_pipe[0], F_SETFL, O_NONBLOCK);
        fcntl(cli_pipe[1], F_SETFL, O_NONBLOCK);
        dup2(cli_pipe[0], STDIN_FILENO);
        sils_console_set_fd(cli_pipe[1]);
    }

    // P8: open the deterministic event log + flight-log bundle if requested
    // (env from the sf CLI). Unset → both stay closed and every call is a no-op.
    // P8: 要求時に決定論イベントログ＋フライトログ一式を開く。未設定なら no-op。
    sils_emu_record_open(std::getenv("SILS_EMU_EVENTS"));
    sils_emu_flightlog_open(std::getenv("SILS_EMU_FLIGHTLOG"));

    // P8: load a scripted input scenario (argv[3]) BEFORE the scheduler starts. A
    // parse error aborts before any firmware singleton exists (safe return).
    // P8: 入力シナリオ（argv[3]）をスケジューラ起動前にロード。パースエラーは安全に中断。
    const char* scenario_path = (argc > 3) ? argv[3] : nullptr;
    if (sils_scenario_load(scenario_path) < 0) {
        std::fprintf(stderr, "[emu] scenario load failed — aborting before run\n");
        sils_emu_record_close();
        sils_emu_flightlog_close();
        return 2;
    }

    // Bring up the MuJoCo Plant and connect it to the virtual board (E1).
    // MuJoCo Plant を初期化し、仮想ボードに接続（E1）。
    if (!g_plant.init(model_path, plant_config_from_env())) {
        std::fprintf(stderr, "[emu] plant init failed (model: %s)\n", model_path);
        return 1;
    }
    g_plant.setStartHeight(g_plant.restHeightM() + kStartClearanceM);
    sils_board_attach_plant(&g_plant);

    sils_lockstep_bridge_init();
    sils::rtos::Scheduler::instance().set_on_advance(on_advance);

    // Seed the pairing NVS BEFORE app_main() so comm::init() boots the vehicle PAIRED
    // to the injector's transmitter MAC. Real hardware boots unpaired and auto-enters
    // Pairing (which blocks ARM); the flight scenarios inject RC without a pairing
    // handshake, so we pre-bind them (a vehicle that "was paired before"). The pairing
    // scenario sets SILS_EMU_UNPAIRED to skip this and exercise the real handshake.
    // ペアリング NVS を app_main() の前に seed し、comm::init() が機体をインジェクタの送信機
    // MAC にペア済みで起動させる。実機は未ペア起動→自動 Pairing（ARM を阻む）だが、飛行
    // シナリオはペアリングなしで RC を注入するため事前バインドする。ペアリングシナリオは
    // SILS_EMU_UNPAIRED を設定してこれをスキップし実ハンドシェイクを試験する。
    sils::seed_pairing_nvs();

    // BSP init + create all 14 tasks (the real firmware startup, unmodified).
    // BSP 初期化＋14タスク生成（実ファーム起動、無改変）。
    app_main();
    std::printf("[emu] app_main returned; running scheduler for %lld us\n",
                (long long)duration_us);

    // P8: spawn the scenario driver task — it injects the scripted ESP-NOW
    // ControlPackets (via the real recv seam) at their virtual times. Only when a
    // scenario was loaded; the no-scenario path is unchanged.
    // P8: シナリオドライバを起動 — 台本の ESP-NOW ControlPacket を実受信シーム経由で
    // 仮想時刻に注入する。シナリオ読込時のみ。無シナリオ経路は不変。
    if (sils_scenario_active()) {
        TaskHandle_t ph = nullptr;
        xTaskCreatePinnedToCore(sils_scenario_driver_task, "scn_driver", 8192, nullptr, 1, &ph, 0);
    }

    // P2-3 contrast: SILS_EMU_NO_CALIB disables the firmware boot calibration so the
    // estimator runs with the raw injected bias — the "without calibration" half of the
    // contrast test. Set AFTER app_main (params already loaded from the empty SILS NVS,
    // which leaves the table defaults) and BEFORE the scheduler runs (ImuTask setup
    // reads calibration.enable). Unset → calibration stays on (default), path unchanged.
    // P2-3 対照: SILS_EMU_NO_CALIB でファーム起動校正を無効化し、推定器を生バイアスのまま
    // 動かす（対照試験の「校正なし」側）。app_main 後（params は空 SILS NVS から読まれ table
    // 既定が残る）かつ scheduler 実行前（ImuTask setup が calibration.enable を読む）に設定。
    // 未設定なら校正は ON のまま（既定）で経路不変。
    if (std::getenv("SILS_EMU_NO_CALIB")) {
        sf::params::set_bool("calibration.enable", false);
        std::printf("[emu] SILS_EMU_NO_CALIB set — boot calibration DISABLED\n");
    }

    // χ² latch-up investigation sweep hooks: override the accel-attitude robustness
    // params before the estimator reads them (same timing window as NO_CALIB above).
    // SILS_EMU_CHI2_GATE = accel χ² gate, SILS_EMU_KADAPT = adaptive-R k, SILS_EMU_ACCEL_ATT
    // = accel-attitude noise. Unset → table defaults, path unchanged (byte-identical).
    // χ²ラッチアップ調査の掃引用オーバーライド: 推定器が読む前に accel 姿勢ロバスト性 param を上書き。
    if (const char* v = std::getenv("SILS_EMU_CHI2_GATE")) {
        sf::params::set_float("eskf.att.chi2_gate", std::atof(v));
        std::printf("[emu] SILS_EMU_CHI2_GATE=%s — accel χ² gate overridden\n", v);
    }
    if (const char* v = std::getenv("SILS_EMU_KADAPT")) {
        sf::params::set_float("eskf.att.k_adaptive", std::atof(v));
        std::printf("[emu] SILS_EMU_KADAPT=%s — adaptive-R k overridden\n", v);
    }
    if (const char* v = std::getenv("SILS_EMU_ACCEL_ATT")) {
        sf::params::set_float("eskf.obs.accel_att_noise", std::atof(v));
        std::printf("[emu] SILS_EMU_ACCEL_ATT=%s — accel-att noise overridden\n", v);
    }

    // General parameter overrides for the SILS GUI: SILS_EMU_PARAMS_FILE points to a text
    // file of "<param.name> <value>" lines (one per line, '#' comments allowed). Each line
    // is applied through the type-correct setter — the param's type is looked up in the
    // SSOT table (params::entry), so a float/bool/int param is set with the right call and
    // range-validated. Same timing window as the env overrides above (after app_main loads
    // the table defaults, before the scheduler reads them). Unset → table defaults, path
    // unchanged. This is how the GUI's parameter panel feeds a run without a rebuild.
    // SILS GUI 用の汎用パラメータ上書き: SILS_EMU_PARAMS_FILE は "<param名> <値>" 行のテキスト
    // ファイル（1行1個、'#' コメント可）。各行を型に正しいセッタで適用（型は SSOT テーブル
    // params::entry で引く）→ float/bool/int を正しい呼び出しで範囲検証付き設定。上の env
    // 上書きと同じタイミング窓。未設定なら既定のまま。GUI のパラメータパネルが再ビルド無しで
    // 実行に値を渡す経路。
    if (const char* path = std::getenv("SILS_EMU_PARAMS_FILE")) {
        std::ifstream pf(path);
        if (!pf) {
            std::printf("[emu] SILS_EMU_PARAMS_FILE=%s — cannot open, skipped\n", path);
        } else {
            std::string line;
            int applied = 0;
            while (std::getline(pf, line)) {
                size_t hash = line.find('#');
                if (hash != std::string::npos) line.erase(hash);   // strip comment
                std::istringstream ls(line);
                // The value is read as text and converted with strtod, which (unlike the stream
                // extraction) also accepts "nan" and "inf": a run can set a parameter to a value that
                // is not finite, to test the non-finite number check.
                // 値は文字列で読み strtod で変換する。strtod は（ストリーム抽出と違い）"nan"・"inf" も
                // 受け付けるので、有限でない値をパラメータに設定して、有限でない数の検査を試せる。
                std::string name; std::string value_text;
                if (!(ls >> name >> value_text)) continue;         // blank / malformed
                char* value_end = nullptr;
                const double value = std::strtod(value_text.c_str(), &value_end);
                if (value_end == value_text.c_str()) continue;     // malformed / 数として読めない
                // Look up the param's type in the SSOT table.
                // パラメータの型を SSOT テーブルで引く。
                const sf::params::ParamEntry* found = nullptr;
                for (int i = 0; i < sf::params::count(); ++i) {
                    const sf::params::ParamEntry* e = sf::params::entry(i);
                    if (e && name == e->name) { found = e; break; }
                }
                if (found == nullptr) {
                    std::printf("[emu] PARAMS_FILE: unknown param '%s' — skipped\n", name.c_str());
                    continue;
                }
                const sf::params::ParamType type = found->type;
                bool ok = false;
                switch (type) {
                    case sf::params::ParamType::FLOAT:
                        ok = std::isfinite(value)
                                 ? sf::params::set_float(name.c_str(), (float)value)
                                 : injectNonFiniteFloatParam(*found, (float)value);
                        break;
                    case sf::params::ParamType::BOOL:
                        ok = std::isfinite(value) && sf::params::set_bool(name.c_str(), value != 0.0);
                        break;
                    case sf::params::ParamType::INT:
                        ok = std::isfinite(value) && sf::params::set_int(name.c_str(), (int32_t)value);
                        break;
                }
                if (ok) ++applied;
                else std::printf("[emu] PARAMS_FILE: '%s'=%g rejected (out of range?)\n", name.c_str(), value);
            }
            std::printf("[emu] SILS_EMU_PARAMS_FILE=%s — %d param(s) overridden\n", path, applied);
        }
    }

    // Flight-log bundle: snapshot the LIVE rate-loop gains (SSOT params, after
    // every override above) into the bundle's gains.json sidecar — this is the
    // gain set a rate-loop replay (tools/log_analyzer/rate_sysid.py) needs to
    // reconstruct the rate loop's torque output. No-op unless SILS_EMU_FLIGHTLOG was set.
    // フライトログ一式: 上の全上書き適用後の実ゲイン（SSOT params）を一式の
    // gains.json sidecar へ書く — レートループの再生（tools/log_analyzer/rate_sysid.py）に必要。
    // SILS_EMU_FLIGHTLOG 未設定なら no-op。
    sils_emu_flightlog_write_gains();

    sils::rtos::Scheduler::instance().run(duration_us);

    sils_emu_record_close();      // flush/close the events log
    sils_emu_flightlog_close();   // flush/close the flight-log bundle (if open)

    // --- post-run validation: did the real estimator track the Plant? ---------
    // 実行後の検証: 実推定器が Plant を追従したか。
    sf::ImuData imu = sf::sensor_imu.latest();
    sf::StateEstimate est = sf::estimate_state.latest();
    sils::Plant::Truth truth = g_plant.truth();
    std::printf("[emu] scheduler stopped — emulator run complete\n");
    std::printf("[emu] IMU (body-FRD, via real BMI270 driver): "
                "accel=[%.3f %.3f %.3f] m/s^2  gyro=[%.4f %.4f %.4f] rad/s\n",
                imu.accel[0], imu.accel[1], imu.accel[2],
                imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    std::printf("[emu] estimate quat=[%.4f %.4f %.4f %.4f]  truth alt=%.3f m\n",
                est.attitude[0], est.attitude[1], est.attitude[2], est.attitude[3],
                -truth.pos_ned.z);
    // Confirm the real comm decoded the controller's SSOT ControlPacket: the last
    // command_setpoint should reflect the injected sticks (non-zero when the
    // scenario commanded throttle/attitude). Before the 14-byte alignment fix the
    // comm rejected every packet and this stayed all-zero. 受信確認: 実 comm が SSOT
    // ControlPacket を復号したか。注入スティックが反映されれば成功（整合前は全て0）。
    sf::CommandSetpoint cmd = sf::command_setpoint.latest();
    std::printf("[emu] last command_setpoint: throttle=%.3f roll=%.3f pitch=%.3f yaw=%.3f (src=%u)\n",
                cmd.throttle, cmd.roll, cmd.pitch, cmd.yaw, cmd.source);
    sf::SystemMode sm = sf::system_mode.latest();
    std::printf("[emu] final state=%u sub_mode=%u armed=%d | imu.ts=%u est.ts=%u\n",
                sm.state, sm.sub_mode, (int)sm.armed,
                sf::sensor_imu.latest().timestamp, est.timestamp);

    // Non-finite numbers seen on the control path while armed (nonfinite_status, the same facts the
    // CLI `status` shows). `sf sils scenario` reads this line: a scenario passes only if no cycle
    // held a NaN / infinity, unless its .expect says otherwise (nonfinite <count>).
    // ARM 中に制御経路で見つかった有限でない数（nonfinite_status、CLI の `status` と同じ事実）。
    // `sf sils scenario` がこの行を読む: .expect に別の指定（nonfinite <回数>）が無い限り、NaN・無限大が
    // 1 周期もなかったシナリオだけが合格する。
    const sf::NonFiniteStatus nonfinite = sf::nonfinite_status.latest();
    std::printf("[emu] nonfinite: detected %u of %u armed cycles, first boundary: %s\n",
                nonfinite.detected_cycles, nonfinite.checked_cycles,
                sf::nonFiniteStageName(nonfinite.detected_cycles == 0 ? sf::kNonFiniteNoStage
                                                                      : nonfinite.first_stage));
    std::printf("[emu] nonfinite cycles per boundary: estimate %u, setpoint %u, reference %u, "
                "controller %u, mixer %u, motor %u\n",
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::EstimateInput)],
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::SetpointInput)],
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::ControlReference)],
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::ControlOutput)],
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::MixerOutput)],
                nonfinite.stage_count[static_cast<size_t>(sf::NonFiniteStage::MotorCommand)]);

    // Exit WITHOUT running static destructors — same rationale (and pattern) as
    // emu_main_generic.cpp: the firmware's singletons are designed to live for the
    // MCU's whole power-on life and are never destructed on real hardware (the
    // program never returns). Destructing them here, in arbitrary host link order,
    // double-touches mutexes/semaphores and crashes — an artifact of the host, not
    // a firmware defect. Confirmed on MinGW/Windows: a plain `return 0` reliably
    // segfaults during global destruction (MuJoCo's Plant + the firmware's many
    // pub-sub topic singletons) even though the run itself completes correctly and
    // every gate/log assertion already passed by this point. _Exit models "the MCU
    // was powered off": clean, faithful, and matches emu_main_generic.cpp exactly.
    // 静的破棄を動かさずに終了する — emu_main_generic.cpp と同じ理由・同じパターン。
    // ファームの静的シングルトンは MCU の電源投入中ずっと生き続ける設計で、実機では
    // 破棄されない（プログラムは戻らない）。ホスト終了時の任意リンク順での破棄は
    // mutex/semaphore の二重操作でクラッシュする（ホスト固有の人工物、ファームの
    // 欠陥ではない）。MinGW/Windows で確認済み: 素の `return 0` は大域破棄中
    // （MuJoCo の Plant ＋ ファームの多数の Pub-Sub トピック単体）で確実にセグフォルト
    // する（実行自体は正しく完了し、この時点で全判定/ログアサーションは既に合格
    // 済み）。_Exit は「MCU の電源断」を模し、emu_main_generic.cpp と同じくクリーン
    // かつ忠実。
    sf::tasks::flush_log_sink();   // lines still in the log sink would be lost by _Exit / シンクに残る行は _Exit で失われる
    std::fflush(stdout);
    std::fflush(stderr);
    std::_Exit(0);
}
