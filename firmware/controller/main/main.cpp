/*
 * StampFly コントローラー - ESP-IDF版
 *
 * MIT License
 * Copyright (c) 2024 Kouhei Ito
 *
 * 機能:
 * - ESP-NOW TDMA通信 (マスター/スレーブ対応)
 * - ジョイスティック入力
 * - LCD表示
 * - ブザー音
 */

#include <M5Unified.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <esp_system.h>
#include <string.h>
#include <buzzer.h>
#include <atoms3joy.h>
#include <espnow_tdma.h>
#include <espnow_protocol.hpp>  // shared ControlPacket SSOT (firmware/common/protocol)
#include <menu_system.h>
#include <usb_hid.hpp>
#include <udp_client.hpp>

static const char* TAG = "MAIN";

// Project-specific color macros for AtomS3/GC9107 panel
// AtomS3/GC9107パネル用のプロジェクト独自カラーマクロ
// This panel has R/B swap (TFT_RED→Blue, TFT_BLUE→Red, TFT_GREEN→Green)
// rgb_order=true, R and B channels are swapped
#define SF_BLACK   TFT_BLACK
#define SF_WHITE   TFT_WHITE
#define SF_RED     TFT_BLUE    // Swapped: BLUE displays as RED
#define SF_GREEN   TFT_GREEN   // No swap: GREEN displays as GREEN
#define SF_BLUE    TFT_RED     // Swapped: RED displays as BLUE
#define SF_YELLOW  TFT_CYAN    // R+G→B+G: CYAN displays as YELLOW
#define SF_CYAN    TFT_YELLOW  // G+B→G+R: YELLOW displays as CYAN
#define SF_MAGENTA TFT_MAGENTA // R+B→B+R: same (MAGENTA stays MAGENTA)
#define SF_ORANGE  0x051F      // Custom: swap R/B in original orange
#define SF_GRAY    TFT_DARKGREY // Gray (no swap needed, equal R/G/B)

// ログレベル
#define GLOBAL_LOG_LEVEL ESP_LOG_INFO

// 制御モード
#define ANGLECONTROL 0
#define RATECONTROL 1
#define ALT_CONTROL_MODE 1
#define NOT_ALT_CONTROL_MODE 0
#define POS_CONTROL_MODE 1
#define NOT_POS_CONTROL_MODE 0

// 制御変数
static uint16_t Throttle = 0;
static uint16_t Phi = 0, Theta = 0, Psi = 0;
static uint8_t Mode = ANGLECONTROL;
static uint8_t AltMode = NOT_ALT_CONTROL_MODE;
static uint8_t PosMode = NOT_POS_CONTROL_MODE;
static uint8_t StickMode = 2;
static float Timer = 0.0f;
static uint8_t Timer_state = 0;
static volatile uint8_t proactive_flag = 0;

// スティックキャリブレーション（NVS保存）
// Stick calibration (stored in NVS)
typedef struct {
    int16_t left_x;    // 左スティックX軸オフセット
    int16_t left_y;    // 左スティックY軸オフセット
    int16_t right_x;   // 右スティックX軸オフセット
    int16_t right_y;   // 右スティックY軸オフセット
} StickCalibration;

static StickCalibration g_stick_cal = {0, 0, 0, 0};

// キャリブレーション中の累積データ
// Calibration accumulation data
static struct {
    int32_t sum_lx, sum_ly, sum_rx, sum_ry;
    uint32_t count;
    bool active;
} g_cal_accum = {0, 0, 0, 0, 0, false};

// 入力タスク用共有データ
typedef struct {
    int16_t throttle_raw;
    int16_t phi_raw;
    int16_t theta_raw;
    int16_t psi_raw;
    bool btn_pressed;
    bool btn_long_pressed;
    uint8_t mode_changed;
    uint8_t alt_mode_changed;
} InputData;

static InputData shared_inputdata;
static SemaphoreHandle_t input_mutex = NULL;
static TaskHandle_t input_task_handle = NULL;
static TaskHandle_t display_task_handle = NULL;

// ループタイミング
static uint32_t stime = 0, etime = 0, dtime = 0;
static const float dTime = 0.01f;

// 通信モード (ESP-NOW / UDP / USB HID)
// Communication mode (ESP-NOW / UDP / USB HID)
// comm_mode_t is defined in menu_system.h
static comm_mode_t g_comm_mode = COMM_MODE_ESPNOW;

// NVS設定
// NVS settings
#define NVS_NAMESPACE "controller"
#define NVS_KEY_COMM_MODE "comm_mode"
#define NVS_KEY_STICK_MODE "stick_mode"
#define NVS_KEY_BATT_WARN "batt_warn"
#define NVS_KEY_STICK_CAL "stick_cal"
#define NVS_KEY_DEADBAND "deadband"
#define NVS_KEY_DEVICE_ID "device_id"

// バッテリー警告閾値 (voltage * 10, e.g., 33 = 3.3V)
// Battery warning threshold
static uint8_t g_battery_warn_threshold = 33;  // Default: 3.3V

// デッドバンド設定（0-5%、フルレンジ4096に対する割合）
// Deadband setting (0-5%, percentage of full range 4096)
// Default: 2%
static uint8_t g_deadband = 2;

// 通信モードをNVSから読み込み
// Load communication mode from NVS
static comm_mode_t load_comm_mode_from_nvs(void) {
    nvs_handle_t handle;
    uint8_t mode = COMM_MODE_ESPNOW;  // デフォルト

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_COMM_MODE, &mode);
        nvs_close(handle);
    }

    // 有効な値のみ受け入れ (ESPNOW, UDP, USB_HID)
    // Only accept valid values
    if (mode > COMM_MODE_USB_HID) {
        mode = COMM_MODE_ESPNOW;
    }

    return (comm_mode_t)mode;
}

// 通信モードをNVSに保存
// Save communication mode to NVS
static esp_err_t save_comm_mode_to_nvs(comm_mode_t mode) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, NVS_KEY_COMM_MODE, (uint8_t)mode);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

// Stick ModeをNVSから読み込み
// Load stick mode from NVS
static uint8_t load_stick_mode_from_nvs(void) {
    nvs_handle_t handle;
    uint8_t mode = STICK_MODE_2;  // デフォルト

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_STICK_MODE, &mode);
        nvs_close(handle);
    }

    // 有効な値のみ受け入れ (2 or 3)
    if (mode != STICK_MODE_2 && mode != STICK_MODE_3) {
        mode = STICK_MODE_2;
    }

    return mode;
}

// Stick ModeをNVSに保存
// Save stick mode to NVS
static esp_err_t save_stick_mode_to_nvs(uint8_t mode) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, NVS_KEY_STICK_MODE, mode);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

// Stick Mode切替コールバック（メニューから呼ばれる）
// Stick mode switch callback (called from menu)
static void on_stick_mode_selected(void) {
    // トグル: Mode 2 <-> Mode 3
    uint8_t new_mode = (StickMode == STICK_MODE_2) ? STICK_MODE_3 : STICK_MODE_2;

    if (save_stick_mode_to_nvs(new_mode) == ESP_OK) {
        ESP_LOGI(TAG, "Stick Mode変更: %d -> %d", StickMode, new_mode);
        StickMode = new_mode;
        joy_set_stick_mode(new_mode);
        menu_set_stick_mode_label(new_mode);
    } else {
        ESP_LOGE(TAG, "Stick Mode保存失敗");
    }
}

// バッテリー警告閾値をNVSから読み込み
// Load battery warning threshold from NVS
static uint8_t load_battery_warn_from_nvs(void) {
    nvs_handle_t handle;
    uint8_t threshold = 33;  // デフォルト: 3.3V

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_BATT_WARN, &threshold);
        nvs_close(handle);
    }

    // 有効な範囲: 30-40 (3.0V - 4.0V)
    if (threshold < 30 || threshold > 40) {
        threshold = 33;
    }

    return threshold;
}

// バッテリー警告閾値をNVSに保存
// Save battery warning threshold to NVS
static esp_err_t save_battery_warn_to_nvs(uint8_t threshold) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, NVS_KEY_BATT_WARN, threshold);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

// バッテリー警告閾値変更コールバック（メニューから呼ばれる）
// Battery warning threshold change callback
static void on_battery_warn_change(void) {
    // サイクル: 3.0V -> 3.1V -> ... -> 4.0V -> 3.0V
    // Cycle: 3.0V -> 3.1V -> ... -> 4.0V -> 3.0V
    uint8_t new_threshold = g_battery_warn_threshold + 1;
    if (new_threshold > 40) {
        new_threshold = 30;
    }

    if (save_battery_warn_to_nvs(new_threshold) == ESP_OK) {
        ESP_LOGI(TAG, "Battery Warning変更: %d.%dV -> %d.%dV",
                 g_battery_warn_threshold / 10, g_battery_warn_threshold % 10,
                 new_threshold / 10, new_threshold % 10);
        g_battery_warn_threshold = new_threshold;
        menu_set_battery_warn_threshold(new_threshold);
    } else {
        ESP_LOGE(TAG, "Battery Warning保存失敗");
    }
}

// デッドバンドをNVSから読み込み
// Load deadband from NVS
static void load_deadband_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_DEADBAND, &g_deadband);
        nvs_close(handle);
    }
    // 古い値（生値）が保存されていた場合は%値に変換
    // Convert old raw values to percentage if needed
    if (g_deadband > 5) {
        g_deadband = 2;  // Reset to default 2%
    }
    ESP_LOGI(TAG, "デッドバンド読込: %d%%", g_deadband);
}

// デッドバンドをNVSに保存
// Save deadband to NVS
static esp_err_t save_deadband_to_nvs(uint8_t deadband) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, NVS_KEY_DEADBAND, deadband);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

// デッドバンド変更コールバック（メニューから呼ばれる）
// Deadband change callback (called from menu)
static void on_deadband_change(void) {
    // サイクル: 0% -> 1% -> 2% -> 3% -> 4% -> 5% -> 0%
    // Cycle through deadband values (percentage)
    uint8_t new_deadband = (g_deadband + 1) % 6;

    if (save_deadband_to_nvs(new_deadband) == ESP_OK) {
        ESP_LOGI(TAG, "デッドバンド変更: %d%% -> %d%%", g_deadband, new_deadband);
        g_deadband = new_deadband;
        menu_set_deadband(new_deadband);
    } else {
        ESP_LOGE(TAG, "デッドバンド保存失敗");
    }
}

// ============================================================================
// デバイスID NVS保存
// Device ID NVS storage
// ============================================================================

// デバイスIDをNVSから読み込み
// Load device ID from NVS
static uint8_t load_device_id_from_nvs(void) {
    nvs_handle_t handle;
    uint8_t device_id = TDMA_DEVICE_ID_DEFAULT;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        nvs_get_u8(handle, NVS_KEY_DEVICE_ID, &device_id);
        nvs_close(handle);
    }

    // 範囲チェック
    if (device_id > TDMA_DEVICE_ID_MAX) {
        device_id = TDMA_DEVICE_ID_DEFAULT;
    }
    return device_id;
}

// デバイスIDをNVSに保存
// Save device ID to NVS
static esp_err_t save_device_id_to_nvs(uint8_t device_id) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, NVS_KEY_DEVICE_ID, device_id);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

// デバイスID変更コールバック（メニューから呼ばれる）
// Device ID change callback (called from menu)
static void on_device_id_changed(void) {
    uint8_t current = tdma_get_device_id();
    uint8_t new_id = current + 1;
    if (new_id > TDMA_DEVICE_ID_MAX) {
        new_id = TDMA_DEVICE_ID_MIN;
    }

    if (save_device_id_to_nvs(new_id) == ESP_OK) {
        ESP_LOGI(TAG, "デバイスID変更: %d -> %d (再起動後に反映)", current, new_id);
        tdma_set_device_id(new_id);
        // 再起動が必要なため、ビープ音で通知
        beep();
        vTaskDelay(pdMS_TO_TICKS(100));
        beep();
    } else {
        ESP_LOGE(TAG, "デバイスID保存失敗");
    }
}

// WiFiチャンネル変更コールバック（メニューから呼ばれる、ID 0 のみ）
// WiFi channel change callback (called from menu, ID 0 only)
static void on_channel_changed(void) {
    uint8_t current = espnow_get_channel();
    uint8_t new_ch;
    if (current < 6)       new_ch = 6;
    else if (current < 11) new_ch = 11;
    else                   new_ch = 1;

    espnow_set_channel(new_ch);
    peer_info_save();
    ESP_LOGI(TAG, "チャンネル変更: %d -> %d (再起動後に反映)", current, new_ch);
    beep();
    vTaskDelay(pdMS_TO_TICKS(100));
    beep();
}

// スティックキャリブレーションをNVSから読み込み
// Load stick calibration from NVS
static void load_stick_cal_from_nvs(void) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        size_t size = sizeof(StickCalibration);
        err = nvs_get_blob(handle, NVS_KEY_STICK_CAL, &g_stick_cal, &size);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "キャリブレーション読込: LX=%d LY=%d RX=%d RY=%d",
                     g_stick_cal.left_x, g_stick_cal.left_y,
                     g_stick_cal.right_x, g_stick_cal.right_y);
        } else {
            // 保存データなし、デフォルト値を使用
            memset(&g_stick_cal, 0, sizeof(g_stick_cal));
        }
        nvs_close(handle);
    }
}

// スティックキャリブレーションをNVSに保存
// Save stick calibration to NVS
static esp_err_t save_stick_cal_to_nvs(void) {
    nvs_handle_t handle;

    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, NVS_KEY_STICK_CAL, &g_stick_cal, sizeof(StickCalibration));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS set failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);

    ESP_LOGI(TAG, "キャリブレーション保存: LX=%d LY=%d RX=%d RY=%d",
             g_stick_cal.left_x, g_stick_cal.left_y,
             g_stick_cal.right_x, g_stick_cal.right_y);
    return err;
}

// キャリブレーション累積開始
// Start calibration accumulation
static void calibration_start(void) {
    g_cal_accum.sum_lx = 0;
    g_cal_accum.sum_ly = 0;
    g_cal_accum.sum_rx = 0;
    g_cal_accum.sum_ry = 0;
    g_cal_accum.count = 0;
    g_cal_accum.active = true;
    ESP_LOGI(TAG, "キャリブレーション開始");
}

// キャリブレーション累積停止
// Stop calibration accumulation
static void calibration_stop(void) {
    g_cal_accum.active = false;
}

// キャリブレーション値を確定してNVS保存
// Confirm calibration values and save to NVS
static void calibration_confirm(void) {
    if (g_cal_accum.count > 0) {
        // 平均値を計算（中央値2048からのオフセット）
        g_stick_cal.left_x = (int16_t)(g_cal_accum.sum_lx / (int32_t)g_cal_accum.count) - 2048;
        g_stick_cal.left_y = (int16_t)(g_cal_accum.sum_ly / (int32_t)g_cal_accum.count) - 2048;
        g_stick_cal.right_x = (int16_t)(g_cal_accum.sum_rx / (int32_t)g_cal_accum.count) - 2048;
        g_stick_cal.right_y = (int16_t)(g_cal_accum.sum_ry / (int32_t)g_cal_accum.count) - 2048;

        save_stick_cal_to_nvs();
        ESP_LOGI(TAG, "キャリブレーション確定 (samples=%lu)", g_cal_accum.count);
    }
    calibration_stop();
}

// キャリブレーション累積更新（入力タスクから呼ばれる）
// Update calibration accumulation
static void calibration_update(uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry) {
    if (g_cal_accum.active) {
        g_cal_accum.sum_lx += lx;
        g_cal_accum.sum_ly += ly;
        g_cal_accum.sum_rx += rx;
        g_cal_accum.sum_ry += ry;
        g_cal_accum.count++;
    }
}

// 補正済みスティック値を取得（0-4095にクランプ）
// Get calibrated stick value (clamped to 0-4095)
static int16_t get_calibrated_value(uint16_t raw, int16_t offset) {
    int32_t result = (int32_t)raw - offset;
    if (result < 0) result = 0;
    if (result > 4095) result = 4095;
    return (int16_t)result;
}

// デッドバンド適用（中央値2048付近をデッドゾーンにする）
// Apply deadband (make values near center 2048 a dead zone)
static int16_t apply_deadband(int16_t value) {
    const int16_t center = 2048;
    int16_t diff = value - center;

    // g_deadbandは%値（0-5）、生値に変換: 4096 * percent / 100
    // g_deadband is percentage (0-5), convert to raw: 4096 * percent / 100
    int16_t deadband_raw = (int16_t)(4096 * g_deadband / 100);

    if (diff > -deadband_raw && diff < deadband_raw) {
        return center;
    }
    return value;
}

// 通信モード切替コールバック（メニューから呼ばれる）
// Communication mode switch callback (called from menu)
static void on_comm_mode_selected(void) {
    // サイクル: ESP-NOW -> UDP -> USB HID -> ESP-NOW
    // Cycle: ESP-NOW -> UDP -> USB HID -> ESP-NOW
    comm_mode_t new_mode;
    switch (g_comm_mode) {
        case COMM_MODE_ESPNOW:
            new_mode = COMM_MODE_UDP;
            break;
        case COMM_MODE_UDP:
            new_mode = COMM_MODE_USB_HID;
            break;
        case COMM_MODE_USB_HID:
        default:
            new_mode = COMM_MODE_ESPNOW;
            break;
    }

    ESP_LOGI(TAG, "通信モード変更: %s -> %s",
             menu_get_comm_mode_name(g_comm_mode),
             menu_get_comm_mode_name(new_mode));

    if (save_comm_mode_to_nvs(new_mode) == ESP_OK) {
        // メニュー表示を更新
        // Update menu display
        menu_set_comm_mode(new_mode);
        g_comm_mode = new_mode;

        // ESP-NOWとUDP間の切替は再起動不要（将来対応）
        // USB HIDモード切替は再起動が必要
        // Switching between ESP-NOW and UDP doesn't require restart (future)
        // USB HID mode change requires restart
        if (new_mode == COMM_MODE_USB_HID ||
            (g_comm_mode == COMM_MODE_USB_HID && new_mode != COMM_MODE_USB_HID)) {
            ESP_LOGI(TAG, "USB HIDモード変更のため再起動します");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
        }
    } else {
        ESP_LOGE(TAG, "モード保存失敗");
    }
}

// millis()相当
static inline uint32_t millis_now(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// 制御モード変更チェック
static uint8_t check_control_mode_change(void)
{
    static uint8_t button_state = 0;
    uint8_t state = 0;

    if (joy_get_mode_button() == 1 && button_state == 0) {
        state = 1;
        button_state = 1;
    } else if (joy_get_mode_button() == 0 && button_state == 1) {
        button_state = 0;
    }

    return state;
}

// 高度モード変更チェック
static uint8_t check_alt_mode_change(void)
{
    static uint8_t button_state = 0;
    uint8_t state = 0;

    if (joy_get_option_button() == 1 && button_state == 0) {
        state = 1;
        button_state = 1;
    } else if (joy_get_option_button() == 0 && button_state == 1) {
        button_state = 0;
    }

    return state;
}

// 入力タスク (100Hz)
static void input_task(void* parameter)
{
    ESP_LOGI(TAG, "入力タスク開始");

    const TickType_t xFrequency = pdMS_TO_TICKS(10);  // 100Hz
    TickType_t xLastWakeTime = xTaskGetTickCount();
    InputData local_input;

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // M5ボタンとジョイスティック更新
        M5.update();
        joy_update();

        // キャリブレーション中は物理スティック値を累積
        // Accumulate physical stick values during calibration
        if (g_cal_accum.active) {
            calibration_update(
                joy_get_stick_left_x(),
                joy_get_stick_left_y(),
                joy_get_stick_right_x(),
                joy_get_stick_right_y()
            );
        }

        // 生値読み取り
        local_input.throttle_raw = joy_get_throttle();
        local_input.phi_raw = joy_get_aileron();
        local_input.theta_raw = joy_get_elevator();
        local_input.psi_raw = joy_get_rudder();

        // ボタン状態
        local_input.btn_pressed = M5.BtnA.wasPressed();
        local_input.btn_long_pressed = M5.BtnA.pressedFor(400);

        // モード変更チェック (フラグは一度セットしたらメインループがリセットするまで保持)
        if (check_control_mode_change()) {
            local_input.mode_changed = 1;
        }
        if (check_alt_mode_change()) {
            local_input.alt_mode_changed = 1;
        }

        // 共有バッファ更新
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            // mode_changedとalt_mode_changedはフラグとして保持
            uint8_t prev_mode_changed = shared_inputdata.mode_changed;
            uint8_t prev_alt_mode_changed = shared_inputdata.alt_mode_changed;
            memcpy(&shared_inputdata, &local_input, sizeof(InputData));
            if (prev_mode_changed) shared_inputdata.mode_changed = 1;
            if (prev_alt_mode_changed) shared_inputdata.alt_mode_changed = 1;
            xSemaphoreGive(input_mutex);
        }

        // ローカルフラグをリセット (次のエッジ検出のため)
        local_input.mode_changed = 0;
        local_input.alt_mode_changed = 0;
    }
}

// RGB order設定を適用するヘルパー関数
// Helper function to apply RGB order setting
static void apply_rgb_order(void)
{
    auto panel = M5.Display.getPanel();
    if (panel) {
        auto cfg = panel->config();
        cfg.rgb_order = true;  // R/B swap for AtomS3/GC9107
        panel->config(cfg);
    }
}

// LCD初期化
static void init_display(void)
{
    M5.Display.init();

    // Apply rgb_order AFTER init() to prevent reset
    // init()の後にrgb_orderを適用（リセット防止）
    apply_rgb_order();

    M5.Display.setRotation(0);
    M5.Display.setTextSize(1);
    M5.Display.setTextFont(2);
    M5.Display.fillScreen(SF_BLACK);

    ESP_LOGI(TAG, "LCD初期化完了 (rgb_order=true)");
}

// メニュー画面描画
static void render_menu_screen(void)
{
    const int line_height = 17;
    const int visible_lines = 6;

    // タイトルバー
    M5.Display.setCursor(4, 2);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("=== MENU ===    ");

    // メニュー項目（スクロール対応）
    // Menu items (with scroll support)
    uint8_t item_count = menu_get_item_count();
    uint8_t selected = menu_get_selected_index();
    uint8_t scroll_offset = menu_get_scroll_offset();
    int w = M5.Display.width();

    // Clear old cursor position only when selection/scroll changes
    // カーソル移動時のみ旧位置をクリア（毎フレームのfillRectによるちらつき防止）
    static uint8_t prev_selected = 0;
    static uint8_t prev_scroll = 0;
    if (scroll_offset != prev_scroll) {
        // Scroll changed: clear all menu lines once
        // スクロール変化時: 全行を一度クリア
        for (int j = 0; j < visible_lines; j++) {
            M5.Display.fillRect(0, 2 + (j + 1) * line_height, w, line_height, SF_BLACK);
        }
    } else if (selected != prev_selected) {
        // Cursor moved: clear old cursor line once
        // カーソル移動: 旧カーソル行のみクリア
        int old_pos = (int)prev_selected - (int)scroll_offset;
        if (old_pos >= 0 && old_pos < visible_lines) {
            M5.Display.fillRect(0, 2 + (old_pos + 1) * line_height, w, line_height, SF_BLACK);
        }
    }
    prev_selected = selected;
    prev_scroll = scroll_offset;

    for (int i = 0; i < visible_lines; i++) {
        uint8_t item_index = scroll_offset + i;
        int y = 2 + (i + 1) * line_height;

        if (item_index < item_count) {
            if (item_index == selected) {
                // Selected: fill full line with white background
                // 選択行: 行全体を白背景で塗りつぶし
                M5.Display.fillRect(0, y, w, line_height, SF_WHITE);
                M5.Display.setCursor(4, y);
                M5.Display.setTextColor(SF_BLACK, SF_WHITE);
                M5.Display.printf("> %s", menu_get_item_label(item_index));
            } else {
                // Non-selected: text with bg color, no fillRect
                // 非選択行: テキスト背景色で描画、fillRectなし
                M5.Display.setCursor(4, y);
                M5.Display.setTextColor(SF_WHITE, SF_BLACK);
                M5.Display.printf("  %-14s", menu_get_item_label(item_index));
            }
        } else {
            // 空行: テキストでクリア
            // Empty line: clear with text
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_WHITE, SF_BLACK);
            M5.Display.printf("                ");
        }
    }
}

// バッテリー警告設定画面描画
// Battery warning setting screen rendering
static void render_battery_warn_screen(void)
{
    const int line_height = 17;

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("= BATT WARN =   ");

    // 行1: 空行
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.printf("                ");

    // 行2: 現在の閾値
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("Threshold:      ");

    // 行3: 値（大きく表示）
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("   %d.%dV        ",
                      g_battery_warn_threshold / 10,
                      g_battery_warn_threshold % 10);

    // 行4: 範囲
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("(3.0V - 4.0V)   ");

    // 行5: 空行
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.printf("                ");

    // 行6: 操作説明
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Mode:+  BTN:Back");
}

// Calibration画面描画
// Calibration screen rendering
static void render_calibration_screen(void)
{
    const int line_height = 17;

    // 累積平均のオフセット値を計算（中央値2048からの差）
    // Calculate average offset from center (2048)
    int16_t avg_lx = 0, avg_ly = 0, avg_rx = 0, avg_ry = 0;
    if (g_cal_accum.count > 0) {
        avg_lx = (int16_t)(g_cal_accum.sum_lx / (int32_t)g_cal_accum.count) - 2048;
        avg_ly = (int16_t)(g_cal_accum.sum_ly / (int32_t)g_cal_accum.count) - 2048;
        avg_rx = (int16_t)(g_cal_accum.sum_rx / (int32_t)g_cal_accum.count) - 2048;
        avg_ry = (int16_t)(g_cal_accum.sum_ry / (int32_t)g_cal_accum.count) - 2048;
    }

    // 行0: タイトル（サンプル数表示）
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("CAL N=%5lu     ", g_cal_accum.count);

    // 行1: 左スティック平均オフセット
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("L Avg:          ");

    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf(" X:%+5d Y:%+5d", avg_lx, avg_ly);

    // 行3: 右スティック平均オフセット
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("R Avg:          ");

    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf(" X:%+5d Y:%+5d", avg_rx, avg_ry);

    // 行5: 保存済みキャリブレーション値
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("Saved:%+4d %+4d",
                      g_stick_cal.left_x, g_stick_cal.right_x);

    // 行6: 操作説明
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Mode:OK BTN:Canc");
}

// Stick Test画面描画（補正済み値を表示）
// Stick Test screen rendering (shows calibrated values)
static void render_stick_test_screen(void)
{
    const int line_height = 17;

    // 補正済みスティック値を計算
    // Calculate calibrated stick values
    uint16_t lx_raw = joy_get_stick_left_x();
    uint16_t ly_raw = joy_get_stick_left_y();
    uint16_t rx_raw = joy_get_stick_right_x();
    uint16_t ry_raw = joy_get_stick_right_y();

    int16_t lx = get_calibrated_value(lx_raw, g_stick_cal.left_x);
    int16_t ly = get_calibrated_value(ly_raw, g_stick_cal.left_y);
    int16_t rx = get_calibrated_value(rx_raw, g_stick_cal.right_x);
    int16_t ry = get_calibrated_value(ry_raw, g_stick_cal.right_y);

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("= STICK TEST =  ");

    // 行1: 左スティック（補正済み）
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("L X:%4d Y:%4d ", lx, ly);

    // 行2: 右スティック（補正済み）
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.printf("R X:%4d Y:%4d ", rx, ry);

    // 行3: ボタン状態タイトル
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("Buttons:        ");

    // 行4: ボタン状態（押下時に反転表示）
    M5.Display.setCursor(4, 2 + 4 * line_height);
    uint8_t arm = joy_get_arm_button();
    uint8_t flip = joy_get_flip_button();
    uint8_t mode = joy_get_mode_button();
    uint8_t opt = joy_get_option_button();

    if (arm) M5.Display.setTextColor(SF_BLACK, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("[AM]");

    if (flip) M5.Display.setTextColor(SF_BLACK, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("[FP]");

    if (mode) M5.Display.setTextColor(SF_BLACK, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("[AT]");

    if (opt) M5.Display.setTextColor(SF_BLACK, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("[AL]");

    // 行5: StickMode表示
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("StickMode: %d    ", StickMode);

    // 行6: 操作説明
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Press BTN: Back ");
}

// WiFi Channel 画面描画
// WiFi Channel screen rendering
static void render_channel_screen(void)
{
    const int line_height = 17;
    uint8_t device_id = tdma_get_device_id();

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("= WiFi Channel =");

    // 行1: 空行
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.printf("                ");

    // 行2: ESP-NOW Channel
    M5.Display.setCursor(4, 2 + 2 * line_height);
    if (device_id == 0) {
        // ID 0: 変更可能（黄色ハイライト）
        // ID 0: editable (yellow highlight)
        M5.Display.setTextColor(SF_BLACK, SF_YELLOW);
    } else {
        // ID ≠ 0: 読み取り専用（グレー）
        // ID ≠ 0: read-only (grey)
        M5.Display.setTextColor(SF_GRAY, SF_BLACK);
    }
    M5.Display.printf(" Channel: %02d    ", espnow_get_channel());

    // 行3: 空行
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.printf("                ");

    // 行4: 説明
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(SF_GRAY, SF_BLACK);
    if (device_id == 0) {
        M5.Display.printf("(Reboot to apply)");
    } else {
        M5.Display.printf("(Set by pairing) ");
    }

    // 行5: 操作説明1
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    if (device_id == 0) {
        M5.Display.printf("Mode:Change CH  ");
    } else {
        M5.Display.printf("                ");
    }

    // 行6: 操作説明2
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Btn:Back        ");
}

// Device ID 画面描画
// Device ID screen rendering
static void render_device_id_screen(void)
{
    const int line_height = 17;

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("== Device ID == ");

    // 行1: 空行
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.printf("                ");

    // 行2: Device ID（変更可能、黄色ハイライト）
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_BLACK, SF_YELLOW);
    M5.Display.printf(" Device ID: %d   ", tdma_get_device_id());

    // 行3: 空行
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.printf("                ");

    // 行4: 説明
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(SF_GRAY, SF_BLACK);
    M5.Display.printf("(Reboot to apply)");

    // 行5: 操作説明1
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Mode:Change ID  ");

    // 行6: 操作説明2
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.printf("Btn:Back        ");
}

// MAC Address画面描画
// MAC Address screen rendering
static void render_mac_screen(void)
{
    const int line_height = 17;
    const uint8_t* drone_mac = get_drone_peer_addr();

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("= MAC ADDRESS = ");

    // 行1: 空行
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.printf("                ");

    // 行2: Paired Drone
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("Paired Drone:   ");

    // 行3: MAC上位3バイト
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("%02X:%02X:%02X:       ",
                      drone_mac[0], drone_mac[1], drone_mac[2]);

    // 行4: MAC下位3バイト
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("   %02X:%02X:%02X    ",
                      drone_mac[3], drone_mac[4], drone_mac[5]);

    // 行5: 空行
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.printf("                ");

    // 行6: 操作説明
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
    M5.Display.printf("Press BTN: Back ");
}

// About画面描画
// About screen rendering
static void render_about_screen(void)
{
    const int line_height = 17;

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("=== ABOUT ===   ");

    // 行1: バージョン
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("StampFly v2.0   ");

    // 行2: ファームウェア
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.printf("Controller      ");

    // 行3: 空行
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.printf("                ");

    // 行4: 著作権
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.printf("(c) 2024-2025   ");

    // 行5: 著者
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.printf("Kouhei Ito     ");

    // 行6: 操作説明
    M5.Display.setCursor(4, 2 + 6 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("Press BTN: Back ");
}

// ESP-NOWフライト画面更新
// ESP-NOW flight screen update
static void update_display(void)
{
    const int line_height = 17;

    // フライト画面描画
    // Flight screen rendering with StickMode-based color
    // StickMode 2: 緑 (GREEN), StickMode 3: 黄 (YELLOW)
    const uint8_t* drone_mac = get_drone_peer_addr();
    uint16_t base_color = (StickMode == 2) ? SF_GREEN : SF_YELLOW;  // uint16_t に変更

    // 行0: MACアドレス
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    M5.Display.printf("MAC ADR %02X:%02X    ", drone_mac[4], drone_mac[5]);

    // 行1: バッテリー電圧
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    M5.Display.printf("BAT 1:%4.1f 2:%4.1f",
        joy_get_battery_voltage1(), joy_get_battery_voltage2());

    // 行2: スティックモード
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    M5.Display.printf("MODE: %d        ", StickMode);

    // 行3: チャンネル/ID
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    M5.Display.printf("CH: %02d ID: %d  ", espnow_get_channel(), tdma_get_device_id());

    // 行4: 高度/位置モード
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    if (PosMode == POS_CONTROL_MODE)
        M5.Display.printf("-Pos HOLD-  ");
    else if (AltMode == ALT_CONTROL_MODE)
        M5.Display.printf("-Auto ALT-  ");
    else
        M5.Display.printf("-Mnual ALT- ");

    // 行5: 制御モード
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(base_color, SF_BLACK);
    if (Mode == ANGLECONTROL)
        M5.Display.printf("-STABILIZE-");
    else
        M5.Display.printf("-ACRO-     ");

    // 行6: 周波数/同期状態
    M5.Display.setCursor(4, 2 + 6 * line_height);
    #if TDMA_DEVICE_ID == 0
        M5.Display.setTextColor(base_color, SF_BLACK);
        M5.Display.printf("Freq:%4d M    ", (int)actual_send_freq_hz);
    #else
        if (first_beacon_received) {
            if (is_beacon_lost()) {
                M5.Display.setTextColor(SF_RED, SF_BLACK);
                M5.Display.printf("F:%4d LOST!  ", (int)actual_send_freq_hz);
            } else {
                M5.Display.setTextColor(SF_GREEN, SF_BLACK);
                M5.Display.printf("F:%4d SYNC   ", (int)actual_send_freq_hz);
            }
        } else {
            M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
            M5.Display.printf("F:%4d WAIT   ", (int)actual_send_freq_hz);
        }
    #endif
}

// LCD更新タスク (低優先度, 10Hz)
// LCD update task (low priority, 10Hz)
static volatile bool display_task_enabled = false;

// 前方宣言 / Forward declarations
static void update_usb_hid_display(void);
static void usb_hid_main_loop(void);
static void udp_main_loop(void);
static void update_udp_display(void);

static void display_task(void* parameter)
{
    ESP_LOGI(TAG, "LCD更新タスク開始");

    // メインループ開始まで待機
    while (!display_task_enabled) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    const TickType_t xFrequency = pdMS_TO_TICKS(100);  // 10Hz
    TickType_t xLastWakeTime = xTaskGetTickCount();

    // 画面状態追跡（状態変化時に画面クリア）
    // Track screen state for clearing on transition
    static screen_state_t prev_screen_state = SCREEN_STATE_FLIGHT;
    static bool first_render = true;

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        apply_rgb_order();

        screen_state_t current_screen_state = menu_get_state();

        // 画面状態変化時または初回描画時にクリア
        // USB HIDフライト画面は青背景、それ以外は黒背景
        if (first_render || prev_screen_state != current_screen_state) {
            if (current_screen_state == SCREEN_STATE_FLIGHT && g_comm_mode == COMM_MODE_USB_HID) {
                M5.Display.fillScreen(SF_BLUE);
            } else {
                M5.Display.fillScreen(SF_BLACK);
            }
            prev_screen_state = current_screen_state;
            first_render = false;
        }

        // 画面状態に応じて描画（両モード共通）
        // Render based on screen state (common to both modes)
        if (current_screen_state == SCREEN_STATE_BATTERY_WARN) {
            render_battery_warn_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_CALIBRATION) {
            render_calibration_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_STICK_TEST) {
            render_stick_test_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_CHANNEL) {
            render_channel_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_DEVICE_ID) {
            render_device_id_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_MAC) {
            render_mac_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_ABOUT) {
            render_about_screen();
            continue;
        }
        if (current_screen_state == SCREEN_STATE_MENU) {
            render_menu_screen();
            continue;
        }

        // フライト画面はモードに応じて分岐
        // Flight screen branches by mode
        if (g_comm_mode == COMM_MODE_USB_HID) {
            update_usb_hid_display();
        } else if (g_comm_mode == COMM_MODE_UDP) {
            update_udp_display();
        } else {
            update_display();
        }
    }
}

// USB HIDモード画面更新
// USB HID mode display update
static void update_usb_hid_display(void)
{
    const int line_height = 17;
    InputData local_input;

    // 入力データ取得
    if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        memcpy(&local_input, &shared_inputdata, sizeof(InputData));
        xSemaphoreGive(input_mutex);
    } else {
        memset(&local_input, 0, sizeof(InputData));
    }

    // キャリブレーション適用（StickModeに応じてマッピング）
    // Apply calibration based on StickMode
    int16_t _throttle, _phi, _theta, _psi;
    if (StickMode == STICK_MODE_2) {
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.left_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.right_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.right_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.left_x));
    } else {
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.right_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.left_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.left_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.right_x));
    }

    // 8bit変換値（補正済み + デッドバンド適用済み）
    uint8_t t_val = convert_12bit_to_8bit(4095 - _throttle);
    uint8_t r_val = convert_12bit_to_8bit(_phi);
    uint8_t p_val = convert_12bit_to_8bit(_theta);
    uint8_t y_val = convert_12bit_to_8bit(_psi);

    // USB HIDモードは青背景
    // USB HID mode uses blue background
    const uint16_t bg_color = SF_BLUE;

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_YELLOW, bg_color);
    M5.Display.printf("= USB HID MODE =");

    // 行1: 空行
    M5.Display.setCursor(4, 2 + 1 * line_height);
    M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("                ");

    // 行2: T/R値
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("T:%3d    R:%3d  ", t_val, r_val);

    // 行3: P/Y値
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.printf("P:%3d    Y:%3d  ", p_val, y_val);

    // 行4: 空行
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.printf("                ");

    // 行5: ボタン状態
    M5.Display.setCursor(4, 2 + 5 * line_height);
    uint8_t arm = joy_get_arm_button();
    uint8_t flip = joy_get_flip_button();
    uint8_t mode = joy_get_mode_button();
    uint8_t opt = joy_get_option_button();

    // ボタン表示（押下時は反転）
    if (arm) M5.Display.setTextColor(bg_color, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("[A]");

    if (flip) M5.Display.setTextColor(bg_color, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("[F]");

    if (mode) M5.Display.setTextColor(bg_color, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("[M]");

    if (opt) M5.Display.setTextColor(bg_color, SF_WHITE);
    else M5.Display.setTextColor(SF_WHITE, bg_color);
    M5.Display.printf("[O]  ");

    // 行6: 接続状態
    M5.Display.setCursor(4, 2 + 6 * line_height);
    if (usb_hid_is_mounted()) {
        M5.Display.setTextColor(SF_GREEN, bg_color);
        M5.Display.printf("Connected: Yes ");
    } else {
        M5.Display.setTextColor(SF_YELLOW, bg_color);
        M5.Display.printf("Connected: No  ");
    }
}

// USB HIDモードメインループ
// USB HID mode main loop
static void usb_hid_main_loop(void)
{
    InputData local_input;

    // 入力データ取得
    if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        memcpy(&local_input, &shared_inputdata, sizeof(InputData));
        xSemaphoreGive(input_mutex);
    } else {
        memset(&local_input, 0, sizeof(InputData));
    }

    // 画面状態取得
    screen_state_t current_state = menu_get_state();

    // キャリブレーション画面: 累積開始/停止制御
    // Calibration screen: control accumulation start/stop
    static screen_state_t prev_state_usb = SCREEN_STATE_FLIGHT;
    if (current_state == SCREEN_STATE_CALIBRATION && prev_state_usb != SCREEN_STATE_CALIBRATION) {
        // キャリブレーション画面に入った
        calibration_start();
    } else if (current_state != SCREEN_STATE_CALIBRATION && prev_state_usb == SCREEN_STATE_CALIBRATION) {
        // キャリブレーション画面から出た（キャンセル）
        calibration_stop();
    }
    prev_state_usb = current_state;

    // キャリブレーション画面: Modeボタンで確定
    // Calibration screen: Mode button confirms
    if (current_state == SCREEN_STATE_CALIBRATION && local_input.mode_changed == 1) {
        calibration_confirm();
        menu_set_state(SCREEN_STATE_MENU);
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // ボタンイベント処理（メニュー）
    // Button event handling (menu)
    if (local_input.btn_pressed) {
        if (current_state == SCREEN_STATE_ABOUT ||
            current_state == SCREEN_STATE_BATTERY_WARN ||
            current_state == SCREEN_STATE_CHANNEL ||
            current_state == SCREEN_STATE_DEVICE_ID ||
            current_state == SCREEN_STATE_MAC ||
            current_state == SCREEN_STATE_CALIBRATION ||
            current_state == SCREEN_STATE_STICK_TEST) {
            menu_set_state(SCREEN_STATE_MENU);
        } else {
            menu_toggle();
        }
    }

    // メニューナビゲーション（メニュー状態時のみ）
    // Menu navigation (when in menu state only)
    // 常に物理的な右スティックを使用（StickModeに依存しない）
    // Always use physical right stick (independent of StickMode)
    if (current_state == SCREEN_STATE_MENU) {
        static uint32_t last_nav_time = 0;
        const uint32_t NAV_DEBOUNCE_MS = 200;
        uint32_t now = millis_now();

        // 物理右スティックY値を使用
        // Use physical right stick Y value
        int16_t stick_y = (int16_t)joy_get_stick_right_y() - 2048;

        if (now - last_nav_time > NAV_DEBOUNCE_MS) {
            // スティック上（値が負）→カーソル上、スティック下（値が正）→カーソル下
            // Stick up (negative value) → cursor up, Stick down (positive value) → cursor down
            if (stick_y < -800) {
                menu_move_up();
                last_nav_time = now;
            } else if (stick_y > 800) {
                menu_move_down();
                last_nav_time = now;
            }

            if (local_input.mode_changed == 1) {
                menu_select();
                last_nav_time = now;
                if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                    shared_inputdata.mode_changed = 0;
                    xSemaphoreGive(input_mutex);
                }
            }
        }
    }

    // Battery warning screen: Mode button changes threshold
    // バッテリー警告画面: Modeボタンで閾値変更
    if (menu_get_state() == SCREEN_STATE_BATTERY_WARN && local_input.mode_changed == 1) {
        on_battery_warn_change();
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // Channel screen: Modeボタンでチャンネル変更（ID 0 のみ）
    // Channel screen: Mode button changes channel (ID 0 only)
    if (menu_get_state() == SCREEN_STATE_CHANNEL) {
        if (local_input.mode_changed == 1 && tdma_get_device_id() == 0) {
            on_channel_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // Device ID screen: ModeボタンでDevice ID変更
    // Device ID screen: Mode button changes Device ID
    if (menu_get_state() == SCREEN_STATE_DEVICE_ID) {
        if (local_input.mode_changed == 1) {
            on_device_id_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // メニューアクティブ時はHIDレポートを送信しない
    // Don't send HID report when menu is active
    if (menu_is_active()) {
        return;
    }

    // キャリブレーション適用（StickModeに応じてマッピング）
    // Apply calibration based on StickMode
    int16_t _throttle, _phi, _theta, _psi;
    if (StickMode == STICK_MODE_2) {
        // Mode 2: Throttle=左Y, Aileron=右X, Elevator=右Y, Rudder=左X
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.left_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.right_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.right_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.left_x));
    } else {
        // Mode 3: Throttle=右Y, Aileron=左X, Elevator=左Y, Rudder=右X
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.right_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.left_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.left_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.right_x));
    }

    // HIDレポート作成（デッドバンド適用済み）
    HIDJoystickReport report;
    report.throttle = convert_12bit_to_8bit(4095 - _throttle);
    report.roll = convert_12bit_to_8bit(_phi);
    report.pitch = convert_12bit_to_8bit(_theta);
    report.yaw = convert_12bit_to_8bit(_psi);

    // ボタン状態
    report.buttons = 0;
    if (joy_get_arm_button()) report.buttons |= 0x01;
    if (joy_get_flip_button()) report.buttons |= 0x02;
    if (joy_get_mode_button()) report.buttons |= 0x04;
    if (joy_get_option_button()) report.buttons |= 0x08;

    report.reserved = 0;

    // レポート送信
    usb_hid_send_report(&report);
}

// UDP画面更新
// UDP mode display update
static void update_udp_display(void)
{
    const int line_height = 17;
    auto& udp_client = stampfly::UDPClient::getInstance();

    // 行0: タイトル
    M5.Display.setCursor(4, 2 + 0 * line_height);
    M5.Display.setTextColor(SF_CYAN, SF_BLACK);
    M5.Display.printf("=== UDP MODE ===");

    // 行1: WiFi接続状態
    M5.Display.setCursor(4, 2 + 1 * line_height);
    if (udp_client.isWiFiConnected()) {
        M5.Display.setTextColor(SF_GREEN, SF_BLACK);
        M5.Display.printf("WiFi: Connected ");
    } else {
        M5.Display.setTextColor(SF_RED, SF_BLACK);
        M5.Display.printf("WiFi: Disconn   ");
    }

    // 行2: 送信パケット数
    M5.Display.setCursor(4, 2 + 2 * line_height);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    M5.Display.printf("TX: %lu        ", udp_client.getTxCount());

    // 行3: 受信パケット数
    M5.Display.setCursor(4, 2 + 3 * line_height);
    M5.Display.printf("RX: %lu        ", udp_client.getRxCount());

    // 行4: エラー数
    M5.Display.setCursor(4, 2 + 4 * line_height);
    M5.Display.printf("Err: %lu       ", udp_client.getErrorCount());

    // 行5: スティックモード
    M5.Display.setCursor(4, 2 + 5 * line_height);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("Stick Mode: %d  ", StickMode);

    // 行6: 制御モード
    M5.Display.setCursor(4, 2 + 6 * line_height);
    if (Mode == ANGLECONTROL)
        M5.Display.printf("-STABILIZE-    ");
    else
        M5.Display.printf("-ACRO-         ");
}

// UDPメインループ処理
// UDP mode main loop
static void udp_main_loop(void)
{
    int16_t _throttle, _phi, _theta, _psi;
    InputData local_input;
    auto& udp_client = stampfly::UDPClient::getInstance();

    // タイミング計測
    etime = stime;
    stime = millis_now();
    dtime = stime - etime;

    // 入力データ取得
    if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        memcpy(&local_input, &shared_inputdata, sizeof(InputData));
        xSemaphoreGive(input_mutex);
    } else {
        memset(&local_input, 0, sizeof(InputData));
    }

    // 画面状態取得
    screen_state_t current_state = menu_get_state();

    // キャリブレーション画面: 累積開始/停止制御
    static screen_state_t prev_state_udp = SCREEN_STATE_FLIGHT;
    if (current_state == SCREEN_STATE_CALIBRATION && prev_state_udp != SCREEN_STATE_CALIBRATION) {
        calibration_start();
    } else if (current_state != SCREEN_STATE_CALIBRATION && prev_state_udp == SCREEN_STATE_CALIBRATION) {
        calibration_stop();
    }
    prev_state_udp = current_state;

    // キャリブレーション画面: Modeボタンで確定
    if (current_state == SCREEN_STATE_CALIBRATION && local_input.mode_changed == 1) {
        calibration_confirm();
        menu_set_state(SCREEN_STATE_MENU);
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // ボタンイベント処理
    if (local_input.btn_pressed) {
        if (current_state == SCREEN_STATE_ABOUT ||
            current_state == SCREEN_STATE_BATTERY_WARN ||
            current_state == SCREEN_STATE_CHANNEL ||
            current_state == SCREEN_STATE_DEVICE_ID ||
            current_state == SCREEN_STATE_MAC ||
            current_state == SCREEN_STATE_CALIBRATION ||
            current_state == SCREEN_STATE_STICK_TEST) {
            menu_set_state(SCREEN_STATE_MENU);
        } else {
            menu_toggle();
        }
    }

    // タイマー更新 (メニュー外のみ)
    if (!menu_is_active()) {
        if (Timer_state == 1) {
            Timer += dTime;
        } else if (Timer_state == 2) {
            Timer = 0.0f;
            Timer_state = 0;
        }
    }

    // メニューナビゲーション
    if (menu_get_state() == SCREEN_STATE_MENU) {
        static uint32_t last_nav_time = 0;
        const uint32_t NAV_DEBOUNCE_MS = 200;
        uint32_t now = millis_now();

        int16_t stick_y = (int16_t)joy_get_stick_right_y() - 2048;

        if (now - last_nav_time > NAV_DEBOUNCE_MS) {
            if (stick_y < -800) {
                menu_move_up();
                last_nav_time = now;
            } else if (stick_y > 800) {
                menu_move_down();
                last_nav_time = now;
            }

            if (local_input.mode_changed == 1) {
                menu_select();
                last_nav_time = now;
                if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                    shared_inputdata.mode_changed = 0;
                    xSemaphoreGive(input_mutex);
                }
            }
        }
    }

    // Battery warning screen: Mode button changes threshold
    if (menu_get_state() == SCREEN_STATE_BATTERY_WARN && local_input.mode_changed == 1) {
        on_battery_warn_change();
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // Channel screen: Modeボタンでチャンネル変更（ID 0 のみ）
    // Channel screen: Mode button changes channel (ID 0 only)
    if (menu_get_state() == SCREEN_STATE_CHANNEL) {
        if (local_input.mode_changed == 1 && tdma_get_device_id() == 0) {
            on_channel_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // Device ID screen: ModeボタンでDevice ID変更
    // Device ID screen: Mode button changes Device ID
    if (menu_get_state() == SCREEN_STATE_DEVICE_ID) {
        if (local_input.mode_changed == 1) {
            on_device_id_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // モード変更処理 (メニュー外のみ)
    if (!menu_is_active() && local_input.mode_changed == 1) {
        Mode = (Mode == ANGLECONTROL) ? RATECONTROL : ANGLECONTROL;
        ESP_LOGI(TAG, "モード変更: %s", Mode == ANGLECONTROL ? "STABILIZE" : "ACRO");

        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    if (!menu_is_active() && local_input.alt_mode_changed == 1) {
        // 3-state cycle: OFF -> ALT_HOLD -> POS_HOLD -> OFF
        // 3状態サイクル: OFF → 高度維持 → 位置保持 → OFF
        if (AltMode == NOT_ALT_CONTROL_MODE && PosMode == NOT_POS_CONTROL_MODE) {
            // OFF -> ALT_HOLD
            AltMode = ALT_CONTROL_MODE;
            PosMode = NOT_POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Auto ALT");
        } else if (AltMode == ALT_CONTROL_MODE && PosMode == NOT_POS_CONTROL_MODE) {
            // ALT_HOLD -> POS_HOLD
            AltMode = ALT_CONTROL_MODE;
            PosMode = POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Pos HOLD");
        } else {
            // POS_HOLD -> OFF
            AltMode = NOT_ALT_CONTROL_MODE;
            PosMode = NOT_POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Manual ALT");
        }

        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.alt_mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // メニューアクティブ時は制御送信しない
    if (menu_is_active()) {
        return;
    }

    // スティック値取得（キャリブレーション + デッドバンド適用）
    if (StickMode == STICK_MODE_2) {
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.left_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.right_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.right_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.left_x));
    } else {
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.right_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.left_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.left_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.right_x));
    }

    // 制御値計算
    Throttle = 4095 - _throttle;
    Phi = _phi;
    Theta = _theta;
    Psi = _psi;

    // フラグ構築
    uint8_t flags = (0x01 & PosMode) << 4 |
                    (0x01 & AltMode) << 3 |
                    (0x01 & Mode) << 2 |
                    (0x01 & joy_get_flip_button()) << 1 |
                    (0x01 & joy_get_arm_button());

    // UDP送信（接続時のみ）
    if (udp_client.isConnected()) {
        esp_err_t ret = udp_client.sendControl(Throttle, Phi, Theta, Psi, flags);
        if (ret != ESP_OK) {
            // エラーは統計にカウントされる
        }
    }
}

// メインループ処理 (ESP-NOW mode)
static void main_loop(void)
{
    int16_t _throttle, _phi, _theta, _psi;
    InputData local_input;

    // タイミング計測
    etime = stime;
    stime = millis_now();
    dtime = stime - etime;

    // 入力データ取得
    if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        memcpy(&local_input, &shared_inputdata, sizeof(InputData));
        xSemaphoreGive(input_mutex);
    } else {
        memset(&local_input, 0, sizeof(InputData));
    }

    // 画面状態取得
    screen_state_t current_state = menu_get_state();

    // キャリブレーション画面: 累積開始/停止制御
    // Calibration screen: control accumulation start/stop
    static screen_state_t prev_state_espnow = SCREEN_STATE_FLIGHT;
    if (current_state == SCREEN_STATE_CALIBRATION && prev_state_espnow != SCREEN_STATE_CALIBRATION) {
        // キャリブレーション画面に入った
        calibration_start();
    } else if (current_state != SCREEN_STATE_CALIBRATION && prev_state_espnow == SCREEN_STATE_CALIBRATION) {
        // キャリブレーション画面から出た（キャンセル）
        calibration_stop();
    }
    prev_state_espnow = current_state;

    // キャリブレーション画面: Modeボタンで確定
    // Calibration screen: Mode button confirms
    if (current_state == SCREEN_STATE_CALIBRATION && local_input.mode_changed == 1) {
        calibration_confirm();
        menu_set_state(SCREEN_STATE_MENU);
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // ボタンイベント処理
    // Button event handling
    if (local_input.btn_pressed) {
        if (current_state == SCREEN_STATE_ABOUT ||
            current_state == SCREEN_STATE_BATTERY_WARN ||
            current_state == SCREEN_STATE_CHANNEL ||
            current_state == SCREEN_STATE_DEVICE_ID ||
            current_state == SCREEN_STATE_MAC ||
            current_state == SCREEN_STATE_CALIBRATION ||
            current_state == SCREEN_STATE_STICK_TEST) {
            // サブ画面からメニューに戻る
            // Return from sub screen to Menu
            menu_set_state(SCREEN_STATE_MENU);
        } else {
            // その他は通常のトグル動作
            // Otherwise, normal toggle
            menu_toggle();
        }
    }

    // Long press: Reset timer (only when not in menu)
    // 長押し: タイマーリセット（メニュー外のみ）
    if (local_input.btn_long_pressed && !menu_is_active()) {
        Timer_state = 2;
    }

    // タイマー更新 (only when not in menu)
    if (!menu_is_active()) {
        if (Timer_state == 1) {
            Timer += dTime;
        } else if (Timer_state == 2) {
            Timer = 0.0f;
            Timer_state = 0;
        }
    }

    // Menu navigation using stick (when in menu state only)
    // メニューナビゲーション（メニュー状態時のみ）
    // 常に物理的な右スティックを使用（StickModeに依存しない）
    // Always use physical right stick (independent of StickMode)
    // Use current_state (captured at frame start) to prevent same-frame
    // transition from sub-screen triggering menu_select()
    // フレーム開始時の状態を使い、同一フレーム内遷移での誤選択を防止
    if (current_state == SCREEN_STATE_MENU) {
        static uint32_t last_nav_time = 0;
        const uint32_t NAV_DEBOUNCE_MS = 200;
        uint32_t now = millis_now();

        // 物理右スティックY値を使用
        // Use physical right stick Y value
        int16_t stick_y = (int16_t)joy_get_stick_right_y() - 2048;

        if (now - last_nav_time > NAV_DEBOUNCE_MS) {
            // スティック上（値が負）→カーソル上、スティック下（値が正）→カーソル下
            // Stick up (negative value) → cursor up, Stick down (positive value) → cursor down
            if (stick_y < -800) {
                menu_move_up();
                last_nav_time = now;
            } else if (stick_y > 800) {
                menu_move_down();
                last_nav_time = now;
            }

            // Use mode button as select
            if (local_input.mode_changed == 1) {
                menu_select();
                last_nav_time = now;
                // Clear the flag
                if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                    shared_inputdata.mode_changed = 0;
                    xSemaphoreGive(input_mutex);
                }
            }
        }
    }

    // Battery warning screen: Mode button changes threshold
    // バッテリー警告画面: Modeボタンで閾値変更
    if (menu_get_state() == SCREEN_STATE_BATTERY_WARN && local_input.mode_changed == 1) {
        on_battery_warn_change();
        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // Channel screen: Modeボタンでチャンネル変更（ID 0 のみ）
    // Channel screen: Mode button changes channel (ID 0 only)
    if (menu_get_state() == SCREEN_STATE_CHANNEL) {
        if (local_input.mode_changed == 1 && tdma_get_device_id() == 0) {
            on_channel_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // Device ID screen: ModeボタンでDevice ID変更
    // Device ID screen: Mode button changes Device ID
    if (menu_get_state() == SCREEN_STATE_DEVICE_ID) {
        if (local_input.mode_changed == 1) {
            on_device_id_changed();
            if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                shared_inputdata.mode_changed = 0;
                xSemaphoreGive(input_mutex);
            }
        }
    }

    // モード変更処理 (only when not in menu)
    // Mode change processing (メニュー外のみ)
    if (!menu_is_active() && local_input.mode_changed == 1) {
        Mode = (Mode == ANGLECONTROL) ? RATECONTROL : ANGLECONTROL;
        ESP_LOGI(TAG, "モード変更: %s", Mode == ANGLECONTROL ? "STABILIZE" : "ACRO");

        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    if (!menu_is_active() && local_input.alt_mode_changed == 1) {
        // 3-state cycle: OFF -> ALT_HOLD -> POS_HOLD -> OFF
        // 3状態サイクル: OFF → 高度維持 → 位置保持 → OFF
        if (AltMode == NOT_ALT_CONTROL_MODE && PosMode == NOT_POS_CONTROL_MODE) {
            AltMode = ALT_CONTROL_MODE;
            PosMode = NOT_POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Auto ALT");
        } else if (AltMode == ALT_CONTROL_MODE && PosMode == NOT_POS_CONTROL_MODE) {
            AltMode = ALT_CONTROL_MODE;
            PosMode = POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Pos HOLD");
        } else {
            AltMode = NOT_ALT_CONTROL_MODE;
            PosMode = NOT_POS_CONTROL_MODE;
            ESP_LOGI(TAG, "モード変更: Manual ALT");
        }

        if (xSemaphoreTake(input_mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            shared_inputdata.alt_mode_changed = 0;
            xSemaphoreGive(input_mutex);
        }
    }

    // スティック値取得（キャリブレーション + デッドバンド適用）
    // Get stick values (with calibration and deadband applied)
    // Note: StickModeに応じてマッピングされた値を補正
    // Throttle/Elevator: 左Y or 右Y, Aileron/Rudder: 右X or 左X
    // キャリブレーションは物理スティック単位で保存されているので適切にマッピング
    if (StickMode == STICK_MODE_2) {
        // Mode 2: Throttle=左Y, Aileron=右X, Elevator=右Y, Rudder=左X
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.left_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.right_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.right_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.left_x));
    } else {
        // Mode 3: Throttle=右Y, Aileron=左X, Elevator=左Y, Rudder=右X
        _throttle = get_calibrated_value(local_input.throttle_raw, g_stick_cal.right_y);
        _phi = apply_deadband(get_calibrated_value(local_input.phi_raw, g_stick_cal.left_x));
        _theta = apply_deadband(get_calibrated_value(local_input.theta_raw, g_stick_cal.left_y));
        _psi = apply_deadband(get_calibrated_value(local_input.psi_raw, g_stick_cal.right_x));
    }

    // 制御値計算（デッドバンド適用済み）
    Throttle = 4095 - _throttle;
    Phi = _phi;
    Theta = _theta;
    Psi = _psi;

    // 送信データ作成（共有 ControlPacket SSOT: espnow_protocol.hpp）
    // Build the control packet (shared ControlPacket SSOT: espnow_protocol.hpp)
    stampfly::protocol::ControlPacket pkt{};
    const uint8_t* drone_mac = get_drone_peer_addr();

    pkt.drone_mac[0] = drone_mac[3];
    pkt.drone_mac[1] = drone_mac[4];
    pkt.drone_mac[2] = drone_mac[5];

    pkt.throttle = Throttle;
    pkt.roll     = Phi;
    pkt.pitch    = Theta;
    pkt.yaw      = Psi;

    pkt.flags = (0x01 & PosMode) << 4 |
                (0x01 & AltMode) << 3 |
                (0x01 & Mode) << 2 |
                (0x01 & joy_get_flip_button()) << 1 |
                (0x01 & joy_get_arm_button());
    pkt.reserved = proactive_flag;

    // チェックサム
    pkt.checksum = stampfly::protocol::checksum8(
        reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

    static_assert(sizeof(pkt) == CONTROL_PACKET_SIZE,
                  "ControlPacket size must match CONTROL_PACKET_SIZE");

    // TDMAタスクに送信データを渡す
    tdma_update_senddata(reinterpret_cast<const uint8_t*>(&pkt));

    // ビーコンロストチェック (スレーブのみ)
    static uint32_t last_beep_time = 0;
    if (is_beacon_lost()) {
        uint32_t current_millis = millis_now();
        if (current_millis - last_beep_time >= 500) {
            beep_beacon_loss();
            last_beep_time = current_millis;
        }
    }
}

// ============================================================================
// ペアリング候補一覧UI（方式W3: 最初に受信した1通を無条件採用せず、
// 利用者が候補一覧から選んで確定する。docs/plans/pairing-methods-plan.md §4.2）
// Pairing candidate list UI (method W3: never adopt the first packet received
// unconditionally — the user picks from a candidate list. See
// docs/plans/pairing-methods-plan.md §4.2)
// ============================================================================

// ペアリングUIの状態（画面遷移を明示的な列挙にする）
// Pairing UI states (an explicit enum for the screen's state machine)
typedef enum {
    PAIRING_UI_SCANNING_SELECTING = 0,  // 走査しながら候補一覧から選ぶ / scan while selecting from the candidate list
    PAIRING_UI_WAITING_REPLY,           // 確定後、機体からの応答待ち / waiting for a reply after confirming
    PAIRING_UI_DONE                     // ペアリング成立 / pairing established
} pairing_ui_state_t;

// 1回分の描画に必要な情報（毎フレーム組み立てて描画関数へ渡す）
// Everything one render needs (assembled fresh each frame and handed to the render function)
typedef struct {
    pairing_ui_state_t state;
    uint8_t  candidate_count;                              // 可視ウィンドウ内の候補数(0-6) / candidates in the visible window (0-6)
    pairing_candidate_t candidates[PAIRING_CANDIDATE_MAX];  // 可視ウィンドウの内容、受信強度順 / visible window contents, RSSI order
    int      selected_pos;                                  // candidates[]内の選択位置、-1は未選択 / index into candidates[], -1 = none
    pairing_candidate_t confirmed_candidate;                // WAITING_REPLYで表示する確定候補 / candidate shown while WAITING_REPLY
    uint32_t waiting_elapsed_ms;                             // WAITING_REPLYの経過時間 / elapsed time in WAITING_REPLY
    uint32_t waiting_timeout_ms;                             // WAITING_REPLYのタイムアウト値 / WAITING_REPLY timeout
    bool     show_no_reply_message;                          // タイムアウト直後の案内を出すか / show the "no reply" hint briefly
} pairing_ui_view_t;

// 受信強度を3段階の目安記号に変換する（常に3桁固定幅、再描画時のちらつき防止）
// Convert RSSI to a rough 3-level bar symbol (always 3 chars wide to avoid
// leaving stray pixels behind on redraw)
static const char* pairing_rssi_bar(int8_t rssi_dbm)
{
    static const int16_t RSSI_STRONG_DBM = -55;  // これ以上で強 / at or above this: strong
    static const int16_t RSSI_MEDIUM_DBM = -75;  // これ以上で中 / at or above this: medium
    if (rssi_dbm >= RSSI_STRONG_DBM) return "***";
    if (rssi_dbm >= RSSI_MEDIUM_DBM) return "** ";
    return "*  ";
}

// 候補一覧の1行分ラベルを組み立てる（例 "A1B2 CH06 ***"）
// MAC下4桁 = 下位2バイトを16進4桁で表示（update_display()等の既存表示慣例と同じ）
// Build one candidate row's label (e.g. "A1B2 CH06 ***").
// Last 4 hex digits of the MAC = the lower 2 bytes, same convention already
// used elsewhere on this LCD (e.g. update_display()'s "MAC ADR" row)
static void pairing_format_candidate_label(char* buf, size_t buf_size, const pairing_candidate_t* c)
{
    snprintf(buf, buf_size, "%02X%02X CH%02d %s",
              c->mac[4], c->mac[5], c->channel, pairing_rssi_bar(c->rssi_dbm));
}

// ペアリング画面の描画（~10Hzで呼ばれる想定）
// 表示行数(VISIBLE_ROWS=6)はフォント2・行高17pxで、タイトル+6行が128px画面に収まる数
// Render the pairing screen (called at ~10Hz).
// The row count (VISIBLE_ROWS=6) was chosen so title + 6 rows (font 2,
// 17px/line) fit on the 128px-tall LCD.
static void render_pairing_screen(const pairing_ui_view_t* view)
{
    const int line_height = 17;
    const int visible_lines = 6;
    int w = M5.Display.width();

    // タイトル行（常に同一内容。毎フレーム描画してもコストは軽微）
    // Title row (constant content; redrawing it every frame is cheap)
    M5.Display.setCursor(4, 2);
    M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
    M5.Display.printf("=== PAIRING === ");

    // 表示モードの判定（一覧/検索中/応答なし案内/応答待ち）
    // Determine the display mode (list / searching / no-reply hint / waiting)
    enum { MODE_LIST, MODE_SEARCHING, MODE_NO_REPLY, MODE_WAITING };
    int mode;
    if (view->state == PAIRING_UI_WAITING_REPLY) {
        mode = MODE_WAITING;
    } else if (view->show_no_reply_message) {
        mode = MODE_NO_REPLY;
    } else if (view->candidate_count == 0) {
        mode = MODE_SEARCHING;
    } else {
        mode = MODE_LIST;
    }

    // モードが変わった直後は一覧領域を1回だけ黒でクリアする。
    // 毎フレームのfillRectはちらつきの原因になるため、変化時のみに限定する
    // (render_menu_screen()と同じ考え方)
    // Clear the list area once, right after a mode change. Doing a fillRect
    // every frame causes visible flicker, so it is limited to transitions
    // only (same reasoning as render_menu_screen() elsewhere in this file)
    static int prev_mode = -1;
    static int prev_selected_pos = -1;
    if (mode != prev_mode) {
        M5.Display.fillRect(0, 2 + line_height, w, visible_lines * line_height, SF_BLACK);
        prev_selected_pos = -1;
        prev_mode = mode;
    }

    if (mode == MODE_WAITING) {
        char label[20];
        pairing_format_candidate_label(label, sizeof(label), &view->confirmed_candidate);
        uint32_t remain_ms = (view->waiting_elapsed_ms >= view->waiting_timeout_ms)
            ? 0 : (view->waiting_timeout_ms - view->waiting_elapsed_ms);
        // バッファはuint32_t全域を10進表示しても収まる余裕を持たせる
        // (実際の値はWAITING_REPLY_TIMEOUT_MS=5秒以内で1桁だが、-Wformat-truncation
        //  を避けるため型の最大表示幅を確保する)
        // Size the buffer to fit any uint32_t decimal value (the real value
        // is always a single digit within WAITING_REPLY_TIMEOUT_MS=5s, but
        // sizing for the type's full range avoids -Wformat-truncation)
        char timeout_line[32];
        snprintf(timeout_line, sizeof(timeout_line), "Timeout in %lus ", (unsigned long)(remain_ms / 1000));

        const char* lines[6] = {
            "Pairing...      ",
            "                ",
            label,
            "waiting for     ",
            "vehicle reply...",
            timeout_line
        };
        for (int i = 0; i < visible_lines; i++) {
            int y = 2 + (i + 1) * line_height;
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor((i == 2) ? SF_YELLOW : SF_WHITE, SF_BLACK);
            M5.Display.printf("%-16s", lines[i]);
        }
        return;
    }

    if (mode == MODE_NO_REPLY) {
        static const char* lines[6] = {
            "No reply - is  ",
            "vehicle in     ",
            "pairing mode?  ",
            "                ",
            "                ",
            "                "
        };
        for (int i = 0; i < visible_lines; i++) {
            int y = 2 + (i + 1) * line_height;
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.printf("%-16s", lines[i]);
        }
        return;
    }

    if (mode == MODE_SEARCHING) {
        static const char* lines[6] = {
            "Searching...    ",
            "                ",
            "Hold vehicle's  ",
            "button to pair  ",
            "                ",
            "                "
        };
        for (int i = 0; i < visible_lines; i++) {
            int y = 2 + (i + 1) * line_height;
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_WHITE, SF_BLACK);
            M5.Display.printf("%-16s", lines[i]);
        }
        return;
    }

    // MODE_LIST: 受信強度順の候補一覧。選択行はfillRectで白背景反転する。
    // 選択行が変わった場合は旧選択行を黒で明示的にクリアしてから描画し直す
    // (fillRectの白背景がテキスト再描画だけでは完全に消えないため。
    //  render_menu_screen()と同じ対策)
    // MODE_LIST: RSSI-sorted candidate list. The selected row is inverted
    // with a white fillRect. If the selection changed, the old selected row
    // is explicitly cleared to black before redrawing (plain text redraw
    // alone does not fully erase a previous fillRect's white background —
    // same fix as render_menu_screen() elsewhere in this file)
    if (view->selected_pos != prev_selected_pos &&
        prev_selected_pos >= 0 && prev_selected_pos < visible_lines) {
        int old_y = 2 + (prev_selected_pos + 1) * line_height;
        M5.Display.fillRect(0, old_y, w, line_height, SF_BLACK);
    }
    prev_selected_pos = view->selected_pos;

    for (int i = 0; i < visible_lines; i++) {
        int y = 2 + (i + 1) * line_height;
        if (i >= view->candidate_count) {
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_WHITE, SF_BLACK);
            M5.Display.printf("                ");
            continue;
        }

        char label[20];
        pairing_format_candidate_label(label, sizeof(label), &view->candidates[i]);
        if (i == view->selected_pos) {
            M5.Display.fillRect(0, y, w, line_height, SF_WHITE);
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_BLACK, SF_WHITE);
            M5.Display.printf("> %s", label);
        } else {
            M5.Display.setCursor(4, y);
            M5.Display.setTextColor(SF_WHITE, SF_BLACK);
            M5.Display.printf("  %-14s", label);
        }
    }
}

// ペアリングUIのメインループ（force_pairingまたはMAC未設定時のみ呼ばれる）
// 候補確定・機体応答待ちが終わる(PAIRING_UI_DONE)までブロックする
// Pairing UI main loop (called only when force_pairing or the MAC is unset).
// Blocks until candidate confirmation + vehicle reply completes (PAIRING_UI_DONE).
static void run_pairing_ui(bool force_pairing)
{
    static const uint32_t REDRAW_INTERVAL_MS       = 100;   // LCD再描画間隔(10Hz) / LCD redraw interval (10Hz)
    static const int16_t  STICK_CENTER             = 2048;  // 右スティックYの中央値 / right-stick Y center value
    static const int16_t  STICK_NAV_THRESHOLD      = 800;   // 上下判定の閾値 / up/down decision threshold
    static const int16_t  STICK_NAV_RELEASE        = 400;   // この幅まで戻れば「離した」とみなす（ヒステリシス） / back inside this band = released (hysteresis)
    static const uint32_t NAV_REPEAT_DELAY_MS      = 700;   // 倒し続けて自動送りが始まるまで / hold this long before auto-repeat starts
    static const uint32_t NAV_REPEAT_INTERVAL_MS   = 400;   // 自動送りの間隔（ゆっくり） / auto-repeat step interval (slow)
    static const uint32_t WAITING_REPLY_TIMEOUT_MS = 5000;  // 応答待ちタイムアウト / reply-wait timeout
    static const uint32_t PROBE_SEND_INTERVAL_MS   = 200;   // プローブ送信間隔 / probe send interval
    static const uint32_t NO_REPLY_MESSAGE_MS      = 2000;  // "応答なし"案内の表示時間 / "no reply" hint display duration
    static const int      VISIBLE_ROWS             = 6;     // 一度に見せる候補行数（画面に収まる行数） / rows shown at once (fits the screen)

    // 起動ログ（M5.Display.println()によるスクロール表示）を消し、
    // 固定座標グリッド描画に切り替える
    // Clear the boot log (drawn with scrolling M5.Display.println()) before
    // switching to this screen's fixed-coordinate grid rendering
    M5.Display.fillScreen(SF_BLACK);

    pairing_candidates_reset();
    pairing_scan_start();

    pairing_ui_state_t state = PAIRING_UI_SCANNING_SELECTING;
    bool has_selection = false;
    uint8_t selected_mac[6] = {0};
    uint8_t scroll_offset = 0;
    pairing_candidate_t confirmed_candidate = {};
    uint32_t waiting_reply_start_ms = 0;
    uint32_t last_probe_ms = 0;
    uint32_t no_reply_message_until_ms = 0;
    uint32_t last_redraw_ms = 0;
    uint32_t last_nav_ms = 0;
    int      nav_dir_prev = 0;        // 前周期のナビ入力方向(-1/0/+1) / previous navigation direction (-1/0/+1)
    uint32_t nav_hold_since_ms = 0;   // 倒し始めた時刻 / when the current deflection started

    // 表示順の凍結用状態（決定事項「option B」: ナビゲーション開始までは受信強度順
    // で並べ替え続け、最初の一歩を踏んだ瞬間の並びで凍結する。以後は行の並び順を
    // 維持したまま新規発見機体を末尾に追加する。RSSIバー等の値は凍結後も毎フレーム
    // 最新化する（凍結するのは「並び」だけ）
    // Display-order freeze state ("option B"): keep re-sorting by RSSI until
    // the user starts navigating, then freeze the order at that instant. From
    // then on, existing rows keep their order and newly discovered vehicles
    // are appended at the bottom. Per-row values (RSSI bar, etc.) still
    // refresh every frame after the freeze -- only the *order* is frozen
    uint8_t  display_order[PAIRING_CANDIDATE_MAX][6];  // 凍結後に維持する表示順（MACの並び） / display order kept after freezing (a list of MACs)
    uint8_t  display_order_count = 0;                   // display_order[]の有効件数 / valid entries in display_order[]
    bool     order_frozen = false;                      // 最初のナビ操作でtrueになり、UI終了まで戻らない / becomes true on the first nav step and never reverts until the UI exits

    while (state != PAIRING_UI_DONE) {
        M5.update();
        joy_update();
        uint32_t now = millis_now();

        // 現在の候補をテーブル本来の並び（受信強度順）で毎フレーム取得する
        // Snapshot the current candidates every frame, in the table's native
        // RSSI-ranked order
        pairing_candidate_t rssi_ranked[PAIRING_CANDIDATE_MAX];
        uint8_t total_count = pairing_candidate_count();
        for (uint8_t i = 0; i < total_count; i++) {
            pairing_candidate_get_by_rank(i, &rssi_ranked[i]);
        }

        // 表示順の確定。凍結前は受信強度順をそのまま使い、その並びを
        // display_order[]へ複写しておく（凍結が起きた瞬間の並びがそのまま
        // display_order[]に残るようにするため）。凍結後はdisplay_order[]の
        // 並びを維持したまま、新規に見つかった機体だけを末尾へ追加する
        // （初出順）。各行の中身(RSSI等)はrssi_ranked[]から都度引き直すので
        // 値そのものは常に最新のまま
        // Resolve the display order. Before the freeze, just use the
        // RSSI-ranked order as-is and mirror it into display_order[] so that
        // whichever order is on screen at the instant a freeze happens is
        // exactly what gets frozen. After the freeze, keep display_order[]'s
        // existing order and append newly discovered vehicles at the bottom
        // (first-seen order). Each row's contents are still looked up fresh
        // from rssi_ranked[] every frame, so only the order is frozen
        pairing_candidate_t sorted[PAIRING_CANDIDATE_MAX] = {};
        if (!order_frozen) {
            for (uint8_t i = 0; i < total_count; i++) {
                memcpy(display_order[i], rssi_ranked[i].mac, 6);
            }
            display_order_count = total_count;
            memcpy(sorted, rssi_ranked, sizeof(pairing_candidate_t) * total_count);
        } else {
            for (uint8_t i = 0; i < total_count; i++) {
                bool already_listed = false;
                for (uint8_t j = 0; j < display_order_count; j++) {
                    if (memcmp(display_order[j], rssi_ranked[i].mac, 6) == 0) {
                        already_listed = true;
                        break;
                    }
                }
                if (!already_listed && display_order_count < PAIRING_CANDIDATE_MAX) {
                    memcpy(display_order[display_order_count], rssi_ranked[i].mac, 6);
                    display_order_count++;
                }
            }
            for (uint8_t i = 0; i < display_order_count; i++) {
                for (uint8_t j = 0; j < total_count; j++) {
                    if (memcmp(rssi_ranked[j].mac, display_order[i], 6) == 0) {
                        sorted[i] = rssi_ranked[j];
                        break;
                    }
                }
            }
            total_count = display_order_count;
        }

        // 選択中のMACを一覧内で探す（同一MACは表から消えないので、選択済みなら
        // 必ず見つかる。未選択なら最有力候補を初期選択する）
        // Find the selected MAC in the list (candidates are never removed, so
        // a selection is always found once made; default to the strongest
        // candidate if nothing is selected yet)
        int selected_rank = -1;
        if (has_selection) {
            for (uint8_t i = 0; i < total_count; i++) {
                if (memcmp(sorted[i].mac, selected_mac, 6) == 0) {
                    selected_rank = (int)i;
                    break;
                }
            }
        }
        if (selected_rank < 0 && total_count > 0) {
            selected_rank = 0;
            memcpy(selected_mac, sorted[0].mac, 6);
            has_selection = true;
        }

        if (state == PAIRING_UI_SCANNING_SELECTING) {
            pairing_scan_service();

            // ナビゲーション: 右スティック上下、または黄ボタン2つ（左=上、右=下）。
            // 1回倒す（押す）ごとに1行だけ動き、中央付近まで戻すまで次へ進まない
            // （エッジ検出＋ヒステリシス）。倒し続けた場合だけ、遅い自動送りに入る。
            // 端では周回せず止まる（行き過ぎて反対側の端へ飛ばないように）。
            // Navigation: right-stick up/down, or the two yellow buttons (left=up,
            // right=down). One step per deflection/press; no further step until the
            // input returns near center (edge detection + hysteresis). Holding the
            // input starts a slow auto-repeat. No wrap-around at the ends (an
            // overshoot must not jump to the opposite end).
            if (total_count > 0) {
                int16_t stick_y = (int16_t)joy_get_stick_right_y() - STICK_CENTER;
                bool buttons_up   = joy_get_button_left();
                bool buttons_down = joy_get_button_right();
                int nav_dir = nav_dir_prev;   // hysteresis band keeps the previous state / ヒステリシス帯では前状態を保持
                if (stick_y < -STICK_NAV_THRESHOLD || buttons_up) {
                    nav_dir = -1;
                } else if (stick_y > STICK_NAV_THRESHOLD || buttons_down) {
                    nav_dir = +1;
                } else if (stick_y > -STICK_NAV_RELEASE && stick_y < STICK_NAV_RELEASE) {
                    nav_dir = 0;   // released / 離した
                }

                bool step = false;
                if (nav_dir != 0 && nav_dir_prev == 0) {
                    step = true;                  // edge: first step / 倒した瞬間の1歩
                    nav_hold_since_ms = now;
                    last_nav_ms = now;
                    // 最初のナビ操作で表示順を凍結する。このフレームのsorted[]が
                    // 「その瞬間」の並びであり、以後はdisplay_order[]としてこの
                    // 並びを維持する（confirm済みなら以降も呼ばれるが、trueを
                    // 再代入するだけで無害）
                    // Freeze the display order on the first navigation step.
                    // This frame's sorted[] is "that instant"'s order, kept
                    // from here on as display_order[] (re-setting true on a
                    // later deflection is harmless)
                    order_frozen = true;
                } else if (nav_dir != 0 && nav_dir == nav_dir_prev &&
                           now - nav_hold_since_ms >= NAV_REPEAT_DELAY_MS &&
                           now - last_nav_ms >= NAV_REPEAT_INTERVAL_MS) {
                    step = true;                  // slow auto-repeat while held / 保持中の遅い自動送り
                    last_nav_ms = now;
                }
                nav_dir_prev = nav_dir;

                if (step) {
                    int next_rank = selected_rank + nav_dir;
                    if (next_rank < 0) {
                        next_rank = 0;
                    } else if (next_rank > (int)total_count - 1) {
                        next_rank = (int)total_count - 1;
                    }
                    selected_rank = next_rank;
                    memcpy(selected_mac, sorted[selected_rank].mac, 6);
                }
            } else {
                nav_dir_prev = 0;
            }

            // スクロール位置を選択行が常に見えるように追随させる
            // Keep the scroll offset following the selected row
            if (selected_rank >= 0) {
                if (selected_rank < scroll_offset) {
                    scroll_offset = (uint8_t)selected_rank;
                } else if (selected_rank >= scroll_offset + VISIBLE_ROWS) {
                    scroll_offset = (uint8_t)(selected_rank - VISIBLE_ROWS + 1);
                }
            } else {
                scroll_offset = 0;
            }

            // 確定: 画面押し込みボタン。候補が1件でも明示操作を要求する
            // (隣の機体しか見えていない場合の誤確定を防ぐ。決定事項#4)
            // Confirm: the screen push button. Require an explicit press even
            // with a single candidate (avoids mis-confirming a neighbor's
            // vehicle — decision #4 in the plan)
            if (M5.BtnA.wasPressed() && selected_rank >= 0) {
                confirmed_candidate = sorted[selected_rank];
                pairing_confirm(&confirmed_candidate);
                drone_peer_init();
                pairing_link_reset();
                state = PAIRING_UI_WAITING_REPLY;
                waiting_reply_start_ms = now;
                last_probe_ms = 0;
            }
        } else if (state == PAIRING_UI_WAITING_REPLY) {
            if (last_probe_ms == 0 || now - last_probe_ms >= PROBE_SEND_INTERVAL_MS) {
                pairing_send_probe();
                last_probe_ms = now;
            }

            if (pairing_link_confirmed()) {
                state = PAIRING_UI_DONE;
            } else if (now - waiting_reply_start_ms >= WAITING_REPLY_TIMEOUT_MS) {
                // 応答なし: 走査を再開して一覧に戻る（候補表は保持する）
                // No reply: resume scanning and return to the list (keep the candidate table)
                pairing_scan_start();
                state = PAIRING_UI_SCANNING_SELECTING;
                no_reply_message_until_ms = now + NO_REPLY_MESSAGE_MS;
            }
        }

        if (now - last_redraw_ms >= REDRAW_INTERVAL_MS) {
            pairing_ui_view_t view = {};
            view.state = state;
            view.confirmed_candidate = confirmed_candidate;
            view.waiting_elapsed_ms = now - waiting_reply_start_ms;
            view.waiting_timeout_ms = WAITING_REPLY_TIMEOUT_MS;
            view.show_no_reply_message =
                (state == PAIRING_UI_SCANNING_SELECTING) && (now < no_reply_message_until_ms);

            if (state == PAIRING_UI_SCANNING_SELECTING) {
                uint8_t visible = (total_count > scroll_offset) ? (total_count - scroll_offset) : 0;
                if (visible > VISIBLE_ROWS) {
                    visible = VISIBLE_ROWS;
                }
                for (uint8_t i = 0; i < visible; i++) {
                    view.candidates[i] = sorted[scroll_offset + i];
                }
                view.candidate_count = visible;
                view.selected_pos = (selected_rank >= 0) ? (selected_rank - (int)scroll_offset) : -1;
            } else {
                view.selected_pos = -1;
            }

            render_pairing_screen(&view);
            last_redraw_ms = now;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    pairing_scan_stop();

    // The user explicitly selected and confirmed a vehicle on screen, so the
    // result is always persisted -- whether pairing was forced by the button
    // or triggered by an unset peer. (Previously an unset-peer pairing was not
    // saved and had to be repeated at every power-on.)
    // 利用者が画面で機体を選んで確定した結果なので、ボタン起動でも相手局未設定
    // 起動でも常に保存する（以前は相手局未設定時の結果を保存せず、電源投入の
    // たびにペアリングが必要だった）。
    (void)force_pairing;
    peer_info_save();
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "StampFly Controller 起動中...");

    // NVS初期化
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // 共有入力データ初期化
    memset(&shared_inputdata, 0, sizeof(shared_inputdata));

    // ログレベル設定
    esp_log_level_set("*", GLOBAL_LOG_LEVEL);

    // ブザー初期化
    buzzer_init();

    // M5Unified初期化
    auto cfg = M5.config();
    cfg.internal_imu = true;
    cfg.internal_rtc = false;
    cfg.internal_spk = false;
    cfg.internal_mic = false;
    cfg.led_brightness = 0;
    M5.begin(cfg);
    ESP_LOGI(TAG, "M5Unified初期化完了");

    // LCD初期化
    init_display();

    // NVSから通信モード読み込み
    // Load communication mode from NVS
    g_comm_mode = load_comm_mode_from_nvs();
    menu_set_comm_mode(g_comm_mode);  // メニュー表示を初期化
    ESP_LOGI(TAG, "通信モード: %s", menu_get_comm_mode_name(g_comm_mode));

    M5.Display.setCursor(4, 2);
    M5.Display.setTextColor(SF_WHITE, SF_BLACK);
    switch (g_comm_mode) {
        case COMM_MODE_USB_HID:
            M5.Display.println("StampFly USB HID");
            break;
        case COMM_MODE_UDP:
            M5.Display.println("StampFly UDP");
            break;
        case COMM_MODE_ESPNOW:
        default:
            M5.Display.println("StampFly ESP-NOW");
            break;
    }

    // メニューシステム初期化
    menu_init();
    menu_register_comm_mode_callback(on_comm_mode_selected);
    menu_register_stick_mode_callback(on_stick_mode_selected);
    ESP_LOGI(TAG, "メニューシステム初期化完了");

    // Stick ModeをNVSから読み込み (両モード共通)
    // Load stick mode from NVS (common to both modes)
    StickMode = load_stick_mode_from_nvs();
    joy_set_stick_mode(StickMode);
    menu_set_stick_mode_label(StickMode);
    ESP_LOGI(TAG, "スティックモード: %d (NVSより)", StickMode);

    // バッテリー警告閾値をNVSから読み込み
    // Load battery warning threshold from NVS
    g_battery_warn_threshold = load_battery_warn_from_nvs();
    menu_set_battery_warn_threshold(g_battery_warn_threshold);
    menu_register_battery_warn_callback(on_battery_warn_change);
    ESP_LOGI(TAG, "バッテリー警告閾値: %d.%dV (NVSより)",
             g_battery_warn_threshold / 10, g_battery_warn_threshold % 10);

    // スティックキャリブレーションをNVSから読み込み
    // Load stick calibration from NVS
    load_stick_cal_from_nvs();

    // デッドバンドをNVSから読み込み
    // Load deadband from NVS
    load_deadband_from_nvs();
    menu_set_deadband(g_deadband);
    menu_register_deadband_callback(on_deadband_change);
    ESP_LOGI(TAG, "デッドバンド: %d%% (NVSより)", g_deadband);

    // Note: ESP-NOWチャンネルはペアリング情報（SPIFFS）から読み込まれる
    // Note: ESP-NOW channel is loaded from pairing info (SPIFFS) via peer_info_load()

    // TDMAデバイスIDをNVSから読み込み
    // Load TDMA device ID from NVS
    uint8_t saved_device_id = load_device_id_from_nvs();
    tdma_set_device_id(saved_device_id);
    ESP_LOGI(TAG, "TDMAデバイスID: %d (NVSより)", saved_device_id);

    // ジョイスティック初期化 (レガシーI2Cドライバで共有)
    ret = joy_init();
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ジョイスティック初期化完了");
        M5.Display.setTextColor(SF_GREEN, SF_BLACK);
        M5.Display.println("JOY: OK");
    } else {
        ESP_LOGE(TAG, "ジョイスティック初期化失敗: %s", esp_err_to_name(ret));
        M5.Display.setTextColor(SF_RED, SF_BLACK);
        M5.Display.println("JOY: FAIL");
    }

    // モード別初期化
    // Mode-specific initialization
    if (g_comm_mode == COMM_MODE_USB_HID) {
        // USB HIDモード初期化
        // USB HID mode initialization
        ret = usb_hid_init();
        if (ret == ESP_OK) {
            M5.Display.setTextColor(SF_GREEN, SF_BLACK);
            M5.Display.println("USB HID: OK");
            ESP_LOGI(TAG, "USB HID初期化完了");
        } else {
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.println("USB HID: FAIL");
            ESP_LOGE(TAG, "USB HID初期化失敗");
        }
    } else if (g_comm_mode == COMM_MODE_UDP) {
        // UDPモード初期化
        // UDP mode initialization
        M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
        M5.Display.println("UDP Mode");
        ESP_LOGI(TAG, "UDPモード初期化開始");

        // UDPクライアント初期化
        // Initialize UDP client
        auto& udp_client = stampfly::UDPClient::getInstance();
        stampfly::UDPClient::Config udp_config;
        udp_config.vehicle_ssid_prefix = "StampFly";  // StampFly APを検索
        udp_config.vehicle_password = "";              // オープンネットワーク
        udp_config.vehicle_ip = "192.168.4.1";
        udp_config.control_port = 8888;
        udp_config.telemetry_port = 8889;
        udp_config.connection_timeout_ms = 10000;

        ret = udp_client.init(udp_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "UDPクライアント初期化失敗: %s", esp_err_to_name(ret));
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.println("UDP Init: FAIL");
        } else {
            M5.Display.setTextColor(SF_GREEN, SF_BLACK);
            M5.Display.println("UDP Init: OK");
        }

        // WiFi開始
        // Start WiFi
        ret = udp_client.start();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "WiFi開始失敗: %s", esp_err_to_name(ret));
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.println("WiFi: FAIL");
        } else {
            M5.Display.setTextColor(SF_YELLOW, SF_BLACK);
            M5.Display.println("WiFi: Scanning...");
        }

        // StampFly APをスキャンして接続
        // Scan for StampFly AP and connect
        char found_ssid[33] = {0};
        M5.Display.println("Searching AP...");
        vTaskDelay(pdMS_TO_TICKS(500));  // WiFi安定待ち

        ret = udp_client.scanForVehicle(found_ssid, sizeof(found_ssid));
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "StampFly AP発見: %s", found_ssid);
            M5.Display.setTextColor(SF_GREEN, SF_BLACK);
            M5.Display.printf("Found: %s\n", found_ssid);

            // 接続
            ret = udp_client.connectToAP(found_ssid, "");
            if (ret == ESP_OK) {
                M5.Display.println("Connecting...");
                // IP取得を待つ（最大5秒）
                for (int i = 0; i < 50 && !udp_client.isWiFiConnected(); i++) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                if (udp_client.isWiFiConnected()) {
                    M5.Display.setTextColor(SF_GREEN, SF_BLACK);
                    M5.Display.println("WiFi: Connected!");
                    ESP_LOGI(TAG, "WiFi接続完了");
                } else {
                    M5.Display.setTextColor(SF_RED, SF_BLACK);
                    M5.Display.println("WiFi: Timeout");
                    ESP_LOGW(TAG, "WiFi接続タイムアウト");
                }
            }
        } else {
            ESP_LOGW(TAG, "StampFly AP未検出");
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.println("AP Not Found");
            M5.Display.println("Check Vehicle");
        }

        AltMode = NOT_ALT_CONTROL_MODE;
        PosMode = NOT_POS_CONTROL_MODE;
    } else {
        // ESP-NOWモード初期化
        // ESP-NOW mode initialization

        // ピア情報読み込み
        peer_info_load();

        // ESP-NOW初期化
        ret = espnow_init();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ESP-NOW初期化失敗");
            M5.Display.setTextColor(SF_RED, SF_BLACK);
            M5.Display.println("ESP-NOW: FAIL");
            while (1) vTaskDelay(pdMS_TO_TICKS(1000));
        }
        M5.Display.setTextColor(SF_GREEN, SF_BLACK);
        M5.Display.println("ESP-NOW: OK");

        // ペアリング処理 (ボタン押下時またはMAC未設定時)
        // 最初に受信した1通を無条件採用するのではなく、run_pairing_ui()が
        // 候補一覧をLCDに表示し、利用者が選んで確定する（方式W3）
        // Pairing process (on button press or MAC not set).
        // Instead of adopting the first packet received, run_pairing_ui() shows
        // a candidate list on the LCD and lets the user pick one (method W3)
        M5.update();
        bool force_pairing = M5.BtnA.isPressed();
        if (pairing_is_needed(force_pairing)) {
            run_pairing_ui(force_pairing);
        }

        // ピア初期化（ペアリング後にチャンネル確定してから初期化）
        // Initialize peers after pairing so channel is finalized
        beacon_peer_init();
        drone_peer_init();

        // Stick Modeは既にNVSから読み込み済み
        // Stick mode already loaded from NVS
        AltMode = NOT_ALT_CONTROL_MODE;
        PosMode = NOT_POS_CONTROL_MODE;
    }

    // 入力Mutex作成
    input_mutex = xSemaphoreCreateMutex();
    if (input_mutex == NULL) {
        ESP_LOGE(TAG, "入力Mutex作成失敗");
    }

    // 入力タスク作成 (高優先度)
    BaseType_t task_ret = xTaskCreatePinnedToCore(
        input_task,
        "InputTask",
        4096,
        NULL,
        configMAX_PRIORITIES - 2,
        &input_task_handle,
        1
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "入力タスク作成失敗");
    } else {
        ESP_LOGI(TAG, "入力タスク作成完了");
    }

    // LCD更新タスク作成 (低優先度)
    // Create LCD update task (low priority)
    task_ret = xTaskCreatePinnedToCore(
        display_task,
        "DisplayTask",
        4096,
        NULL,
        2,  // 低優先度
        &display_task_handle,
        1
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "LCD更新タスク作成失敗");
    } else {
        ESP_LOGI(TAG, "LCD更新タスク作成完了");
    }

    // TDMA初期化 (ESP-NOWモードのみ)
    // TDMA initialization (ESP-NOW mode only)
    if (g_comm_mode == COMM_MODE_ESPNOW) {
        ret = tdma_init();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "TDMA初期化失敗");
        }

        // 安定化待機
        ESP_LOGI(TAG, "システム安定化待機 (200ms)...");
        vTaskDelay(pdMS_TO_TICKS(200));

        // TDMA開始
        ret = tdma_start();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "TDMA開始失敗");
        }
    }

    // 起動音
    beep_start_tone();
    ESP_LOGI(TAG, "起動完了");

    vTaskDelay(pdMS_TO_TICKS(500));
    M5.Display.fillScreen(SF_BLACK);

    // LCD更新タスク有効化
    // Enable LCD update task
    display_task_enabled = true;

    ESP_LOGI(TAG, "メインループ開始");

    // メインループ (モードに応じて分岐)
    // Main loop (branch by mode)
    while (true) {
        if (g_comm_mode == COMM_MODE_USB_HID) {
            usb_hid_main_loop();
        } else if (g_comm_mode == COMM_MODE_UDP) {
            udp_main_loop();
        } else {
            // ESP-NOWモード
            // ESP-NOW mode
            main_loop();
        }
        vTaskDelay(pdMS_TO_TICKS(10));  // 100Hz
    }
}
