/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file buzzer.cpp
 * @brief Buzzer Driver Implementation (LEDC PWM)
 */

#include "buzzer.hpp"
#include "esp_log.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char* TAG = "Buzzer";
static const char* NVS_NAMESPACE = "buzzer";
static const char* NVS_KEY_MUTED = "muted";

namespace stampfly {

// LEDC mode
static constexpr ledc_mode_t BUZZER_LEDC_MODE = LEDC_LOW_SPEED_MODE;

// Async tone state
static struct {
    bool active;
    uint32_t end_time_ms;
    ledc_channel_t channel;
} s_async_state = {false, 0, LEDC_CHANNEL_0};

esp_err_t Buzzer::init(const Config& config)
{
    if (initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    config_ = config;

    ESP_LOGI(TAG, "Initializing Buzzer on GPIO%d", config.gpio);

    // Configure LEDC timer for buzzer
    ledc_timer_config_t timer_config = {
        .speed_mode = BUZZER_LEDC_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,  // 10-bit for good frequency range
        .timer_num = static_cast<ledc_timer_t>(config.ledc_timer),
        .freq_hz = 1000,  // Default frequency, will be changed
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };

    esp_err_t ret = ledc_timer_config(&timer_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configure LEDC channel
    ledc_channel_config_t channel_config = {
        .gpio_num = config.gpio,
        .speed_mode = BUZZER_LEDC_MODE,
        .channel = static_cast<ledc_channel_t>(config.ledc_channel),
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = static_cast<ledc_timer_t>(config.ledc_timer),
        .duty = 0,  // Start with 0% duty (silent)
        .hpoint = 0,
        .flags = {
            .output_invert = 0,
        },
    };

    ret = ledc_channel_config(&channel_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC channel: %s", esp_err_to_name(ret));
        return ret;
    }

    s_async_state.channel = static_cast<ledc_channel_t>(config.ledc_channel);

    initialized_ = true;
    ESP_LOGI(TAG, "Buzzer initialized successfully");

    return ESP_OK;
}

void Buzzer::playTone(uint16_t frequency, uint32_t duration_ms)
{
    if (!initialized_ || muted_) return;

    if (frequency == 0) {
        // Rest (silence)
        ledc_set_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel), 0);
        ledc_update_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel));
    } else {
        // Set frequency. Capture the return so an LEDC failure (e.g. suspected clock
        // contention while motors drive LEDC at 400Hz armed) is OBSERVABLE instead of
        // unreported — a discarded return value would make any in-flight buzzer fault invisible.
        // 周波数設定。戻り値を捕捉し、LEDC 失敗（armed 中にモータが 400Hz で LEDC を直接操作するクロック
        // 競合疑い等）をログに残す — 戻り値を破棄すると飛行中の不具合が見えなくなる。
        const esp_err_t fe = ledc_set_freq(BUZZER_LEDC_MODE,
                                           static_cast<ledc_timer_t>(config_.ledc_timer), frequency);
        if (fe != ESP_OK) {
            ESP_LOGW(TAG, "ledc_set_freq(%u Hz) failed: %s", frequency, esp_err_to_name(fe));
        }
        // Set 50% duty cycle for square wave tone
        uint32_t duty = (1 << 10) / 2;  // 50% of 10-bit resolution
        ledc_set_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel), duty);
        ledc_update_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel));
    }

    // Wait for duration
    vTaskDelay(pdMS_TO_TICKS(duration_ms));

    // Stop tone after duration
    ledc_set_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel), 0);
    ledc_update_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel));
}

void Buzzer::playToneAsync(uint16_t frequency, uint32_t duration_ms)
{
    if (!initialized_ || muted_) return;

    if (frequency == 0) {
        stop();
        return;
    }

    // Set frequency
    ledc_set_freq(BUZZER_LEDC_MODE, static_cast<ledc_timer_t>(config_.ledc_timer), frequency);

    // Set 50% duty cycle for square wave tone
    uint32_t duty = (1 << 10) / 2;  // 50% of 10-bit resolution
    ledc_set_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel), duty);
    ledc_update_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel));

    // Set async state for automatic stop
    s_async_state.active = true;
    s_async_state.end_time_ms = esp_timer_get_time() / 1000 + duration_ms;
}

void Buzzer::stop()
{
    if (!initialized_) return;

    ledc_set_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel), 0);
    ledc_update_duty(BUZZER_LEDC_MODE, static_cast<ledc_channel_t>(config_.ledc_channel));
    s_async_state.active = false;
}

void Buzzer::beep()
{
    playTone(NOTE_C5, 100);
}

void Buzzer::startTone()
{
    playTone(NOTE_C5, 100);
    playTone(NOTE_E5, 100);
    playTone(NOTE_G5, 200);
}

// schoolChimeTone — Westminster Quarters, FIRST PHRASE ONLY: the four-note
// "キーンコーンカーンコーン" bell Japanese schools use for class start/end.
// E5→C5→D5→G4, 550ms each with a 60ms rest between notes, final G4 held
// 850ms (550*3 + 60*3 + 850 = 2680ms ≈ 2.6s total). Deliberately ONE phrase,
// not the full four-phrase chime (~4x longer, ≈6s): playTone() busy-waits, so
// Notify::update() blocks for the whole melody, and a 6s stall would freeze
// the 30Hz LED loop (mode/state/battery patterns) for that long. Workshop-only
// (selected via UiCmd::BootMelody=1, notify.cpp); the vehicle firmware never
// calls this.
// schoolChimeTone — ウェストミンスターの鐘、第1フレーズのみ:「キーンコーンカーン
// コーン」の4音、日本の学校で授業開始/終了に使われる。E5→C5→D5→G4、各550ms
// （音間60ms休符）、最後のG4は850ms保持（550×3+60×3+850=2680ms≈2.6秒）。
// あえて1フレーズのみとし全4フレーズ（約4倍、≈6秒）にしない理由: playTone()は
// ビジーウェイトのため Notify::update() はメロディ再生中ずっとブロックし、6秒の
// 停止は30HzのLEDループ（モード/状態/低電圧パターン）をその間まるごと止める。
// workshop 専用（UiCmd::BootMelody=1 で選択、notify.cpp）。vehicle は
// 本関数を呼ばない。
void Buzzer::schoolChimeTone()
{
    playTone(NOTE_E5, 550);
    playTone(0, 60);          // rest between notes / 音間の休符
    playTone(NOTE_C5, 550);
    playTone(0, 60);
    playTone(NOTE_D5, 550);
    playTone(0, 60);
    playTone(NOTE_G4, 850);   // final note held longer / 最後の音は長めに保持
}

void Buzzer::readyTone()
{
    // 3 short beeps with a brief rest between — "system ready to arm" (matches the
    // boot-complete chime of another flight-proven firmware). frequency 0 = rest (silence).
    // 3連の短いビープ（間に休符）— 「ARM 可能（起動完了）」。飛行実績のある別ファームの起動完了音に合わせる。
    for (int i = 0; i < 3; ++i) {
        playTone(NOTE_C5, 100);
        if (i < 2) {
            playTone(0, 80);   // short rest / 短い休符
        }
    }
}

void Buzzer::armTone()
{
    playTone(NOTE_E5, 100);
    playTone(NOTE_G5, 100);
}

void Buzzer::disarmTone()
{
    playTone(NOTE_G5, 100);
    playTone(NOTE_E5, 100);
}

void Buzzer::lowBatteryWarning()
{
    playTone(NOTE_A4, 200);
    playTone(0, 100);
    playTone(NOTE_A4, 200);
}

void Buzzer::errorTone()
{
    playTone(NOTE_C4, 500);
}

void Buzzer::pairingTone()
{
    playTone(NOTE_C5, 100);
    playTone(NOTE_G5, 100);
}

// autotuneStartTone — loud, distinct, repeated high warble so it is unmissable over
// motor noise: "autotune is starting now — hold a steady hover". 3× (A5→C6).
// autotuneStartTone — モータ音に埋もれない高音の3連ワーブルで「autotune 開始・定位置保持」を
// 明確に知らせる。A5→C6 を3回。
void Buzzer::autotuneStartTone()
{
    for (int i = 0; i < 3; ++i) {
        playTone(NOTE_A5, 130);
        playTone(NOTE_C6, 130);
        if (i < 2) playTone(0, 60);   // short rest between warbles / ワーブル間の休符
    }
}

// autotuneOkTone — ascending fanfare ending high+long: "succeeded" (new gains applied).
// autotuneOkTone — 上昇ファンファーレ（最後を高く長く）: 「成功」（新ゲイン適用）。
void Buzzer::autotuneOkTone()
{
    playTone(NOTE_C5, 120);
    playTone(NOTE_E5, 120);
    playTone(NOTE_G5, 120);
    playTone(NOTE_C6, 320);
}

// autotuneFailTone — descending to a long low note: "failed" (gains unchanged).
// autotuneFailTone — 下降して低音を長く: 「失敗」（ゲイン据え置き）。
void Buzzer::autotuneFailTone()
{
    playTone(NOTE_G5, 150);
    playTone(NOTE_E5, 150);
    playTone(NOTE_C5, 150);
    playTone(NOTE_C4, 450);
}

void Buzzer::setMuted(bool muted, bool save_to_nvs)
{
    muted_ = muted;
    ESP_LOGI(TAG, "Sound %s", muted ? "OFF" : "ON");
    if (save_to_nvs) {
        saveToNVS();
    }
}

esp_err_t Buzzer::loadFromNVS()
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (ret != ESP_OK) {
        // NVS not found, use default (not muted)
        muted_ = false;
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t muted_val = 0;
    ret = nvs_get_u8(handle, NVS_KEY_MUTED, &muted_val);
    if (ret == ESP_OK) {
        muted_ = (muted_val != 0);
        ESP_LOGI(TAG, "Loaded sound setting: %s", muted_ ? "OFF" : "ON");
    } else {
        muted_ = false;
    }

    nvs_close(handle);
    return ret;
}

esp_err_t Buzzer::saveToNVS()
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS: %s", esp_err_to_name(ret));
        return ret;
    }

    uint8_t muted_val = muted_ ? 1 : 0;
    ret = nvs_set_u8(handle, NVS_KEY_MUTED, muted_val);
    if (ret == ESP_OK) {
        ret = nvs_commit(handle);
        ESP_LOGI(TAG, "Saved sound setting: %s", muted_ ? "OFF" : "ON");
    } else {
        ESP_LOGE(TAG, "Failed to save: %s", esp_err_to_name(ret));
    }

    nvs_close(handle);
    return ret;
}

}  // namespace stampfly
