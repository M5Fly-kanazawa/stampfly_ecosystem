/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file actuator.hpp
 * @brief Mixer and motor output — ControlOutput to MotorOutput conversion
 *        ミキサー＋モーター出力 — ControlOutputからMotorOutputへの変換
 *
 * Implements an X-quad mixer that maps thrust + torque commands into
 * per-motor duty cycles, publishes them on the `actuator_motor` topic
 * for telemetry, and drives the LEDC PWM motor HAL.
 *
 * X-quadミキサーとして推力＋トルク指令を各モーターdutyに変換し、
 * テレメトリ用に `actuator_motor` トピックに発行し、LEDC PWM モーター
 * HAL を駆動する。
 *
 * Motor layout (X-quad, top view, M1=FR, M2=RR, M3=RL, M4=FL):
 * モーター配置（X-quad、上面図、M1=FR, M2=RR, M3=RL, M4=FL）:
 *
 *           Front
 *      M4(CW)   M1(CCW)
 *         \  ^  /
 *          \ | /
 *           \|/
 *            X
 *           /|\
 *          / | \
 *         /  |  \
 *      M3(CCW)  M2(CW)
 *           Rear
 *
 * Mixer formula — B⁻¹ control allocation in PHYSICAL units. Inputs are total
 * thrust T [N] and torques τ [Nm]; per-motor thrust divides by the moment arm d
 * and the torque/thrust ratio κ (matches the implementation in actuator.cpp):
 * ミキサー式 — 物理単位の B⁻¹ 制御配分。入力は総推力 T [N] とトルク τ [Nm]。
 * 各モータ推力はモーメントアーム d とトルク/推力比 κ で「割る」
 * （actuator.cpp の実装と一致）:
 *
 *     T_FR (CCW) =  ¼·(T − τφ/d + τθ/d + τψ/κ)
 *     T_RR (CW)  =  ¼·(T − τφ/d − τθ/d − τψ/κ)
 *     T_RL (CCW) =  ¼·(T + τφ/d − τθ/d + τψ/κ)
 *     T_FL (CW)  =  ¼·(T + τφ/d + τθ/d − τψ/κ)
 *
 * @design architecture.md §5 — Actuator subsystem                       [OK]
 * @design detailed_design.md §5 — X-quad mixer                          [OK]
 * @design coding_and_education.md §2 — Bilingual comments               [OK]
 */

#pragma once

#include "data_types.hpp"
#include "nonfinite_guard.hpp"

namespace sf {

/// Actuator: mixer + motor output
/// アクチュエータ: ミキサー＋モーター出力
class Actuator {
public:
    /// Initialize actuator subsystem (configures the LEDC PWM motor HAL)
    /// アクチュエータサブシステムを初期化（LEDC PWM モーター HAL を設定）
    void init();

    /// Enable motor output (safety gate for ARM transitions). Idempotent: the
    /// motor HAL is armed only on the disarmed→armed edge. Until armed, the HAL
    /// discards every duty write without any output — so update() does nothing useful
    /// unless arm() has been called first.
    /// モーター出力を有効化（ARM 遷移用の安全判定）。冪等: 立上りエッジでのみ HAL を
    /// arm する。arm されるまで HAL は全 duty 書き込みを破棄するため、arm() 後でないと
    /// update() は実際にはモーターを回さない。
    void arm();

    /// Run mixer: read ControlOutput, compute motor duties, publish & apply. The mixer output and the
    /// final motor command are checked for NaN / infinity and recorded in `monitor` (the caller owns it,
    /// see nonfinite_guard.hpp); a motor whose value is not finite is driven with duty 0, finite duties
    /// are not changed.
    /// ミキサー実行: ControlOutput読み取り、モーターduty計算、発行＆適用。ミキサーの出力と最終のモーター指令は
    /// NaN・無限大を検査して `monitor`（呼び出し側が持つ。nonfinite_guard.hpp 参照）に記録する。値が有限でない
    /// モーターは duty 0 で駆動し、有限な duty は変えない。
    void update(NonFiniteMonitor& monitor);

    /// Stop all motors immediately (safety hook for DISARM transitions).
    /// Idempotent: zeroes the LEDC outputs and clears the HAL arm gate on the
    /// armed→disarmed edge.
    /// 全モーターを直ちに停止（DISARM 遷移時に呼ばれる安全処理）。冪等: 立下りエッジで LEDC を
    /// 0 にし HAL の arm 判定を下げる。
    void disarm();

    /// BENCH MOTOR TEST: drive the 4 motors to the given raw duties [0,1], bypassing the
    /// mixer (a value that is not finite is driven as duty 0). Arms the HAL and publishes actuator_motor for telemetry/SILS. The CALLER
    /// (ControlTask) must gate this to the DISARMED state only — it exists for the
    /// wiring/direction check (development_roadmap Phase 2). Not used in flight.
    /// ベンチ用モータテスト: ミキサーを介さず 4 モータを生 duty [0,1] で駆動。HAL を arm し
    /// テレメトリ用に actuator_motor を発行。呼び出し側（ControlTask）が **disarmed 限定**に
    /// gate すること — 配線/回転方向確認用（development_roadmap Phase 2）。飛行では使わない。
    void applyTestDuties(const float duties[4]);

private:
    /// Actuator-level arm state, mirrors the motor HAL gate so arm()/disarm()
    /// can be called every control cycle without re-arming or log spam.
    /// アクチュエータ層の arm 状態。HAL 判定を写し、毎制御周期に arm()/disarm() を
    /// 呼んでも再 arm やログ氾濫が起きないようにする。
    bool armed_ = false;
};

}  // namespace sf
