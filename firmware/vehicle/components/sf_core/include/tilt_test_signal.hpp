/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file tilt_test_signal.hpp
 * @brief Attitude (tilt) test signal: sine / multisine generator with a raised-cosine
 *        taper, the limits, and the peak normalisation. Pure math, no topics, no
 *        FreeRTOS, so the host unit tests and the API task can share it.
 *        姿勢（傾き）テスト信号: 正弦波/マルチサイン生成器（レイズドコサインのテーパ付き）、
 *        各種上限、ピーク正規化。純粋な計算のみ（トピックも FreeRTOS も使わない）ため、
 *        ホスト単体テストと API タスクで共有できる。
 *
 * Waveform / 波形:
 *   u(t) = A_tone · w(t) · Σ_j sin(2π f_j t + φ_j),  clipped to ±peak_limit
 *   w(t) = raised-cosine taper of kTaperS at the start and at the end (no step).
 *   w(t) = 開始・終了に kTaperS のレイズドコサイン・テーパ（段差なし）。
 *   φ_j  = −π · j · (j+1) / N  (j = 0..N−1)  — Schroeder phases. For N tones of EQUAL
 *          amplitude these spread the energy over time and lower the crest factor
 *          (peak/rms) compared with the in-phase worst case √(2N), so more rms
 *          excitation fits under the same peak-angle limit. They are optimal for
 *          HARMONIC tone sets (measured crest factor ≈1.9 for 0.1..0.5 Hz in 0.1 Hz
 *          steps); for non-harmonic sets the benefit is smaller (≈2.5 measured for five
 *          tones, vs 3.16 in-phase and 1.41 for a single sine; host test
 *          tilt_signal_multisine_peak_and_crest). The peak limit holds either way.
 *   φ_j  — シュレーダー位相。等振幅 N トーンのエネルギーを時間方向に分散し、同位相の最悪
 *          √(2N) より波高率（ピーク/実効値）を下げる。同じピーク角度の上限内でより大きな
 *          実効値の励振を入れられる。調和セットで最適（0.1〜0.5 Hz を 0.1 Hz 刻みで実測 ≈1.9）。
 *          非調和セットでは効果は小さい（5 トーンで実測 ≈2.5。同位相 3.16、単一正弦 1.41。
 *          ホスト試験 tilt_signal_multisine_peak_and_crest）。ピーク上限はどちらでも守られる。
 *
 * Peak normalisation / ピーク正規化:
 *   The peak of Σ sin(...) is found numerically on a grid of 20 points per period of the
 *   fastest tone (plus a 3 % margin) and the per-tone amplitude is peak_limit / peak, so
 *   the sum never exceeds the requested peak angle. The grid search costs ~tens of ms, so
 *   the API task does it once at command time; the control task only evaluates the sum.
 *   和の波高値は最速トーンの 1 周期 20 点の格子（＋3 % の余裕）で数値的に求め、トーン毎の
 *   振幅を peak_limit / peak とする。格子探索は数十 ms かかるので指令時に API タスクが
 *   1 回だけ行い、制御タスクは和の評価だけを行う。
 *
 * @design architecture.md INV-1/INV-2 — additive term on the single attitude setpoint;
 *         finite duration, operator-started, abortable                       [OK]
 */

#pragma once

#include <cmath>
#include <cstdint>

#include "data_types.hpp"

namespace sf {
namespace tilt_excite {

// =============================================================================
// Limits and shape constants (SSOT; the API reply, the controller and the tests use these)
// 上限・形状の定数（基準値。API 応答・制御器・試験が共通で使う）
// =============================================================================

inline constexpr float kPi               = 3.14159265358979f;
inline constexpr float kDegToRad         = kPi / 180.0f;
inline constexpr float kAmplitudeMaxDeg  = 6.0f;    // [deg]  peak attitude amplitude limit / ピーク角度の上限
inline constexpr float kFrequencyMinHz   = 0.03f;   // [Hz]   lowest tone / 最低トーン周波数
inline constexpr float kFrequencyMaxHz   = 3.0f;    // [Hz]   highest tone / 最高トーン周波数
inline constexpr float kDurationMaxS     = 60.0f;   // [s]    longest run / 最長実行時間
inline constexpr float kTaperS           = 2.0f;    // [s]    raised-cosine taper at each end / 両端のテーパ時間
inline constexpr float kDurationMinS     = 2.0f * kTaperS;   // [s] shortest run (two tapers) / 最短（テーパ 2 回分）
inline constexpr float kAbortFadeS       = 0.25f;   // [s]    fade-out when the pilot moves a stick / スティック操作時のフェード
inline constexpr float kPeakGridPointsPerPeriod = 20.0f;     // peak search resolution / ピーク探索の格子密度
inline constexpr float kPeakGridMargin   = 1.03f;   // safety margin on the grid peak / 格子ピークへの安全余裕

// =============================================================================
// Pure functions
// 純粋関数
// =============================================================================

/// Schroeder phase of tone `index` (0-based) among `tone_count` equal-amplitude tones [rad].
/// 等振幅 `tone_count` トーン中、`index` 番目（0 始まり）のシュレーダー位相 [rad]。
inline float schroederPhase(int index, int tone_count)
{
    return -kPi * static_cast<float>(index) * static_cast<float>(index + 1) /
           static_cast<float>(tone_count);
}

/// Unit-amplitude sum of the tones at time t: Σ sin(2π f_j t + φ_j).
/// 時刻 t におけるトーンの単位振幅和: Σ sin(2π f_j t + φ_j)。
inline float unitToneSum(const float* frequency_hz, int tone_count, float t)
{
    float sum = 0.0f;
    for (int j = 0; j < tone_count; ++j) {
        sum += sinf(2.0f * kPi * frequency_hz[j] * t + schroederPhase(j, tone_count));
    }
    return sum;
}

/// Check the request against the limits. `peak_limit_rad` is the requested peak amplitude.
/// 要求を上限と照合する。`peak_limit_rad` は要求ピーク振幅。
inline bool requestWithinLimits(uint8_t axis, int tone_count, const float* frequency_hz,
                                float peak_limit_rad, float duration_s)
{
    if (axis > 1) return false;
    if (tone_count < 1 || tone_count > TiltExciteCommand::kMaxTones) return false;
    if (!(peak_limit_rad > 0.0f) || peak_limit_rad > kAmplitudeMaxDeg * kDegToRad + 1e-6f) return false;
    if (!(duration_s >= kDurationMinS) || duration_s > kDurationMaxS) return false;
    for (int j = 0; j < tone_count; ++j) {
        if (!(frequency_hz[j] >= kFrequencyMinHz) || frequency_hz[j] > kFrequencyMaxHz) return false;
    }
    return true;
}

/// Equal per-tone amplitude [rad] such that the peak of the sum over the whole run does not
/// exceed `peak_limit_rad` (conservative: the taper is ignored, which only lowers the peak).
/// 和のピークが実行全体で `peak_limit_rad` を超えない、トーン共通の振幅 [rad]
/// （保守的: テーパは無視する。テーパはピークを下げるだけ）。
inline float normalizedToneAmplitude(const float* frequency_hz, int tone_count,
                                     float peak_limit_rad, float duration_s)
{
    if (tone_count <= 1) return peak_limit_rad;   // a single sine peaks at exactly 1 / 単一正弦のピークは 1

    float fastest_hz = 0.0f;
    for (int j = 0; j < tone_count; ++j) {
        if (frequency_hz[j] > fastest_hz) fastest_hz = frequency_hz[j];
    }
    const float step_s = 1.0f / (kPeakGridPointsPerPeriod * fastest_hz);
    float peak = 0.0f;
    for (float t = 0.0f; t <= duration_s; t += step_s) {
        const float value = fabsf(unitToneSum(frequency_hz, tone_count, t));
        if (value > peak) peak = value;
    }
    peak *= kPeakGridMargin;
    return (peak > 1.0f) ? peak_limit_rad / peak : peak_limit_rad;
}

/// Raised-cosine ramp: 0 at x = 0, 1 at x >= 1 (x in taper fractions).
/// レイズドコサインの立ち上がり: x = 0 で 0、x >= 1 で 1（x はテーパ比）。
inline float raisedCosine(float x)
{
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    return 0.5f * (1.0f - cosf(kPi * x));
}

// =============================================================================
// Generator state machine
// 生成器の状態機械
// =============================================================================

/// Runs one test-signal command: step() once per control cycle gives the value [rad] to add
/// to the attitude setpoint. Gating (mode, phase, sticks, link) is the CALLER's job: it calls
/// stop() with the reason. A fade-out stop keeps active() true until the value reaches 0.
/// テスト信号 1 件を実行する: 制御周期ごとに step() が姿勢目標へ加える値 [rad] を返す。
/// 許可条件（モード・フェーズ・スティック・リンク）の判定は呼び出し側の仕事で、理由付きで
/// stop() を呼ぶ。フェードアウト停止は値が 0 になるまで active() が true のまま。
class TiltTestSignal {
public:
    /// Accept a command if it is within the limits. False (state unchanged) otherwise.
    /// 上限内なら指令を受理する。範囲外なら false（状態は変えない）。
    bool start(const TiltExciteCommand& command)
    {
        if (!requestWithinLimits(command.axis, command.tone_count, command.frequency_hz,
                                 command.peak_limit, command.duration)) {
            return false;
        }
        if (!(command.tone_amplitude > 0.0f)) return false;
        command_   = command;
        elapsed_s_ = 0.0f;
        fade_gain_ = 1.0f;
        fading_    = false;
        active_    = true;
        return true;
    }

    /// Advance one control cycle; returns the value [rad] to add to the attitude setpoint.
    /// 制御 1 周期進め、姿勢目標へ加える値 [rad] を返す。
    float step(float dt)
    {
        if (!active_) return 0.0f;

        const float remaining_s = command_.duration - elapsed_s_;
        const float window = raisedCosine(elapsed_s_ / kTaperS) * raisedCosine(remaining_s / kTaperS);
        float value = command_.tone_amplitude * window * fade_gain_ *
                      unitToneSum(command_.frequency_hz, command_.tone_count, elapsed_s_);
        if (value >  command_.peak_limit) value =  command_.peak_limit;   // backstop clip / 保険のクリップ
        if (value < -command_.peak_limit) value = -command_.peak_limit;

        elapsed_s_ += dt;
        if (fading_) {
            fade_gain_ -= dt / kAbortFadeS;
            if (fade_gain_ <= 0.0f) finish(last_reason_);
        }
        if (active_ && elapsed_s_ >= command_.duration) finish(TiltExciteStop::Completed);
        return value;
    }

    /// Stop the run. fade=true fades the value to 0 over kAbortFadeS; fade=false clears at once.
    /// 実行を止める。fade=true なら kAbortFadeS で 0 へ減衰、false なら即時にクリア。
    void stop(TiltExciteStop reason, bool fade)
    {
        if (!active_) return;
        if (fade) {
            if (!fading_) {
                fading_      = true;
                last_reason_ = reason;
            }
        } else {
            finish(reason);
        }
    }

    bool           active() const { return active_; }
    uint8_t        axis() const { return command_.axis; }
    TiltExciteStop lastReason() const { return last_reason_; }

private:
    void finish(TiltExciteStop reason)
    {
        active_      = false;
        fading_      = false;
        last_reason_ = reason;
    }

    TiltExciteCommand command_{};
    float             elapsed_s_   = 0.0f;
    float             fade_gain_   = 1.0f;
    bool              fading_      = false;
    bool              active_      = false;
    TiltExciteStop    last_reason_ = TiltExciteStop::None;
};

}  // namespace tilt_excite
}  // namespace sf
