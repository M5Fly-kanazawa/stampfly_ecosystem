/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file vl53l3cx_wrapper.cpp
 * @brief C++ wrapper implementation for VL53L3CX ToF Sensor
 */

#include "vl53l3cx_wrapper.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstring>

// The driver's private state (merge record) is read and cleared here, as vl53lx_platform_user_data.h exposes it.
// ドライバの内部状態（併合の記録）をここで読み・消す（vl53lx_platform_user_data.h が公開している）。
extern "C" {
#include "vl53lx_core.h"
#include "vl53lx_platform_user_data.h"
#include "vl53lx_tuning_parm_defaults.h"
}

static const char* TAG = "VL53L3CX";

// EXPERIMENT (exp/tof-merge-20261123): the wrapper repeats two driver numbers; these checks make a drift a build error.
// 実験用: ラッパーはドライバの 2 つの数を繰り返し持つ。ずれたらビルドエラーになるようにする。
static_assert(stampfly::VL53L3CXWrapper::kMergeMaxFramesLimit == VL53LX_BIN_REC_SIZE,
              "the merge depth limit must be the size of the driver's merge record array");
static_assert(stampfly::VL53L3CXWrapper::kMergeDefaultResetThreshold == VL53LX_TUNINGPARM_RESET_MERGE_THRESHOLD_DEFAULT,
              "the default reset threshold must be the driver's own default");
static_assert(stampfly::VL53L3CXWrapper::kMergeMaxFramesLimit == VL53LX_TUNINGPARM_HIST_MERGE_MAX_SIZE_DEFAULT,
              "the default merge depth (the limit) must be the driver's own default");

/// Low 8 bits of the sensor's frame counter. / センサの測距の通し番号の下位 8 ビット。
static constexpr uint32_t kStreamCountMask = 0xFFu;

namespace stampfly {

VL53L3CXWrapper::~VL53L3CXWrapper()
{
    if (initialized_) {
        if (ranging_) {
            VL53LX_StopMeasurement(&device_);
        }
        if (i2c_dev_handle_) {
            i2c_master_bus_rm_device(i2c_dev_handle_);
        }
        initialized_ = false;
    }
}

VL53L3CXWrapper::VL53L3CXWrapper(VL53L3CXWrapper&& other) noexcept
    : device_(other.device_)
    , config_(other.config_)
    , initialized_(other.initialized_)
    , ranging_(other.ranging_)
    , i2c_dev_handle_(other.i2c_dev_handle_)
    , merge_customised_(other.merge_customised_)
    , merge_max_frames_(other.merge_max_frames_)
    , merge_reset_threshold_(other.merge_reset_threshold_)
{
    other.initialized_ = false;
    other.ranging_ = false;
    other.i2c_dev_handle_ = nullptr;
}

VL53L3CXWrapper& VL53L3CXWrapper::operator=(VL53L3CXWrapper&& other) noexcept
{
    if (this != &other) {
        // Cleanup existing resources
        if (initialized_ && i2c_dev_handle_) {
            i2c_master_bus_rm_device(i2c_dev_handle_);
        }

        device_ = other.device_;
        config_ = other.config_;
        initialized_ = other.initialized_;
        ranging_ = other.ranging_;
        i2c_dev_handle_ = other.i2c_dev_handle_;
        merge_customised_ = other.merge_customised_;
        merge_max_frames_ = other.merge_max_frames_;
        merge_reset_threshold_ = other.merge_reset_threshold_;

        other.initialized_ = false;
        other.ranging_ = false;
        other.i2c_dev_handle_ = nullptr;
    }
    return *this;
}

void VL53L3CXWrapper::releaseI2cDevice()
{
    // Remove the I2C device handle and forget it, so a failed init() never leaves a stale handle behind.
    // I2C デバイスのハンドルを外して忘れる。init() が失敗しても古いハンドルを残さない。
    if (i2c_dev_handle_ != nullptr) {
        i2c_master_bus_rm_device(i2c_dev_handle_);
        i2c_dev_handle_ = nullptr;
    }
}

void VL53L3CXWrapper::release()
{
    // Give the I2C device handle back and clear the state so init() can run again (a re-initialisation after the
    // sensor stopped). No I2C transaction is made: the XSHUT pulse of the next init() stops the sensor anyway, and a
    // sensor that does not answer must not cost a bus timeout here.
    // I2C デバイスのハンドルを返して状態を消し、init() をもう一度実行できるようにする（センサが出力停止した後の
    // 再初期化）。I2C 通信はしない: 次の init() の XSHUT パルスがどのみちセンサを止めるし、応答しないセンサに
    // ここでバスのタイムアウトを払いたくない。
    releaseI2cDevice();
    initialized_ = false;
    ranging_ = false;
}

esp_err_t VL53L3CXWrapper::setXshut(bool enable)
{
    // Configure XSHUT pin as output
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << config_.xshut_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        return ret;
    }

    return gpio_set_level(config_.xshut_pin, enable ? 1 : 0);
}

esp_err_t VL53L3CXWrapper::waitDeviceBoot()
{
    VL53LX_Error status = VL53LX_WaitDeviceBooted(&device_);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "WaitDeviceBooted failed: %d", status);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::init(const Config& config)
{
    if (initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    config_ = config;

    // Initialize device structure
    memset(&device_, 0, sizeof(device_));

    // Put sensor in reset
    esp_err_t ret = setXshut(false);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set XSHUT low");
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Release reset
    ret = setXshut(true);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set XSHUT high");
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Add I2C device at default address first
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = DEFAULT_I2C_ADDR,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = 0,
        },
    };

    ret = i2c_master_bus_add_device(config_.i2c_bus, &dev_cfg, &i2c_dev_handle_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    // Set device handle in VL53LX structure
    device_.I2cHandle = i2c_dev_handle_;
    device_.I2cDevAddr = DEFAULT_I2C_ADDR;

    // Wait for device boot
    ret = waitDeviceBoot();
    if (ret != ESP_OK) {
        releaseI2cDevice();
        return ret;
    }

    // Change I2C address if different from default
    if (config_.i2c_addr != DEFAULT_I2C_ADDR) {
        VL53LX_Error status = VL53LX_SetDeviceAddress(&device_, config_.i2c_addr << 1);
        if (status != VL53LX_ERROR_NONE) {
            ESP_LOGE(TAG, "SetDeviceAddress failed: %d", status);
            releaseI2cDevice();
            return ESP_FAIL;
        }

        // Remove old device and add with new address
        releaseI2cDevice();

        dev_cfg.device_address = config_.i2c_addr;
        ret = i2c_master_bus_add_device(config_.i2c_bus, &dev_cfg, &i2c_dev_handle_);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add I2C device with new address");
            return ret;
        }

        device_.I2cHandle = i2c_dev_handle_;
        device_.I2cDevAddr = config_.i2c_addr;
    }

    // Initialize sensor
    VL53LX_Error status = VL53LX_DataInit(&device_);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "DataInit failed: %d", status);
        releaseI2cDevice();
        return ESP_FAIL;
    }

    // Set distance mode (Long for altitude sensing)
    status = VL53LX_SetDistanceMode(&device_, VL53LX_DISTANCEMODE_LONG);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "SetDistanceMode failed: %d", status);
        releaseI2cDevice();
        return ESP_FAIL;
    }

    // Set timing budget
    status = VL53LX_SetMeasurementTimingBudgetMicroSeconds(&device_,
                                                           config_.timing_budget_ms * 1000);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "SetTimingBudget failed: %d", status);
        releaseI2cDevice();
        return ESP_FAIL;
    }

    initialized_ = true;

    const char* location_str = (config_.location == ToFLocation::BOTTOM) ? "BOTTOM" : "FRONT";
    ESP_LOGI(TAG, "VL53L3CX (%s) initialized at address 0x%02X", location_str, config_.i2c_addr);

    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::startRanging()
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    if (merge_customised_ && applyMergeTuning() != ESP_OK) {
        return ESP_FAIL;
    }

    VL53LX_Error status = VL53LX_StartMeasurement(&device_);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "StartMeasurement failed: %d", status);
        return ESP_FAIL;
    }

    ranging_ = true;
    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::stopRanging()
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    VL53LX_Error status = VL53LX_StopMeasurement(&device_);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "StopMeasurement failed: %d", status);
        return ESP_FAIL;
    }

    ranging_ = false;
    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::isDataReady(bool& ready)
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t data_ready = 0;
    VL53LX_Error status = VL53LX_GetMeasurementDataReady(&device_, &data_ready);
    if (status != VL53LX_ERROR_NONE) {
        return ESP_FAIL;
    }

    ready = (data_ready != 0);
    return ESP_OK;
}

void VL53L3CXWrapper::readMergeFacts(DistanceData& data, uint32_t stream_count)
{
    // EXPERIMENT: read the merge facts the driver keeps (no I2C). compute_histo_merge_nb() counts the filled slots of the
    // record array for the frame parity just read, as the driver itself does when it post-processes; 0 (merge off, or just
    // after a reset) is reported as 1, as the driver treats it.
    // 実験用: ドライバが持つ併合の事実を読む（I2C なし）。compute_histo_merge_nb() は、ドライバが後処理で行うのと同じく、
    // いま読んだフレームの奇偶に対する記録配列の埋まったスロットを数える。0（併合なし、またはやり直しの直後）は、
    // ドライバの扱いと同じく 1 として報告する。
    uint8_t merged_frames = 0;
    VL53LX_compute_histo_merge_nb(&device_, &merged_frames);
    data.stream_count = static_cast<uint8_t>(stream_count & kStreamCountMask);
    data.merge_count  = (merged_frames == 0) ? 1 : merged_frames;
    VL53LX_Dev_t* device = &device_;   // the macro takes a pointer variable / マクロはポインタ変数を取る
    data.recom_wait   = VL53LXDevStructGetLLDriverHandle(device)->pos_before_next_recom;
}

esp_err_t VL53L3CXWrapper::getDistance(DistanceData& data)
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    VL53LX_MultiRangingData_t ranging_data;
    VL53LX_Error status = VL53LX_GetMultiRangingData(&device_, &ranging_data);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "GetMultiRangingData failed: %d", status);
        return ESP_FAIL;
    }

    data.num_objects = ranging_data.NumberOfObjectsFound;
    data.timestamp = ranging_data.StreamCount;
    readMergeFacts(data, ranging_data.StreamCount);

    if (ranging_data.NumberOfObjectsFound > 0) {
        // Minimum distance threshold to filter ghost reflections [mm]
        constexpr int16_t MIN_VALID_DISTANCE_MM = 30;

        // Count objects (capped at max)
        int n = ranging_data.NumberOfObjectsFound;
        if (n > VL53LX_MAX_RANGE_RESULTS) n = VL53LX_MAX_RANGE_RESULTS;

        // Find the farthest valid target (for altitude measurement, ground is usually farthest)
        // Valid: status == 0 and distance > MIN_VALID_DISTANCE_MM
        int best_idx = -1;
        int16_t max_distance = 0;
        for (int i = 0; i < n; i++) {
            const VL53LX_TargetRangeData_t& t = ranging_data.RangeData[i];
            if (t.RangeStatus == 0 && t.RangeMilliMeter > MIN_VALID_DISTANCE_MM) {
                if (t.RangeMilliMeter > max_distance) {
                    max_distance = t.RangeMilliMeter;
                    best_idx = i;
                }
            }
        }

        if (best_idx >= 0) {
            const VL53LX_TargetRangeData_t& target = ranging_data.RangeData[best_idx];
            data.distance_mm = target.RangeMilliMeter;
            data.range_status = target.RangeStatus;
            data.signal_rate = target.SignalRateRtnMegaCps / 65536.0f;
            data.ambient_rate = target.AmbientRateRtnMegaCps / 65536.0f;
            data.sigma_mm = target.SigmaMilliMeter / 65536.0f;

            if (best_idx > 0 || n > 1) {
                ESP_LOGD(TAG, "Selected target[%d]=%dmm from %d objects",
                         best_idx, data.distance_mm, n);
            }
        } else {
            // All targets invalid - use first target's data for status reporting
            const VL53LX_TargetRangeData_t& target = ranging_data.RangeData[0];
            data.distance_mm = 0;
            data.range_status = (target.RangeStatus != 0) ? target.RangeStatus : 254;  // 254 = all targets invalid
            data.signal_rate = target.SignalRateRtnMegaCps / 65536.0f;
            data.ambient_rate = target.AmbientRateRtnMegaCps / 65536.0f;
            data.sigma_mm = target.SigmaMilliMeter / 65536.0f;
        }
    } else {
        data.distance_mm = 0;
        data.range_status = 255;  // No target
        data.signal_rate = 0;
        data.ambient_rate = 0;
        data.sigma_mm = 0;
    }

    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::getDistance(uint16_t& distance_mm, uint8_t& status)
{
    DistanceData data;
    esp_err_t ret = getDistance(data);
    if (ret != ESP_OK) {
        return ret;
    }

    distance_mm = (data.distance_mm > 0) ? static_cast<uint16_t>(data.distance_mm) : 0;
    status = data.range_status;
    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::clearInterruptAndStartMeasurement()
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    VL53LX_Error status = VL53LX_ClearInterruptAndStartMeasurement(&device_);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "ClearInterruptAndStartMeasurement failed: %d", status);
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::applyMergeTuning()
{
    // Merging off = HIST_MERGE 0 (the record array is then never filled). Otherwise HIST_MERGE 1 with MAX_SIZE = depth.
    // 併合なし = HIST_MERGE 0（記録配列は埋まらない）。それ以外は HIST_MERGE 1 と MAX_SIZE = 深さ。
    const bool merging = (merge_max_frames_ > 0);
    const uint8_t depth = merging ? merge_max_frames_ : kMergeMaxFramesLimit;
    VL53LX_Error status = VL53LX_SetTuningParameter(&device_, VL53LX_TUNINGPARM_HIST_MERGE, merging ? 1 : 0);
    if (status == VL53LX_ERROR_NONE) {
        status = VL53LX_SetTuningParameter(&device_, VL53LX_TUNINGPARM_HIST_MERGE_MAX_SIZE, depth);
    }
    if (status == VL53LX_ERROR_NONE) {
        status = VL53LX_SetTuningParameter(&device_, VL53LX_TUNINGPARM_RESET_MERGE_THRESHOLD,
                                           static_cast<int32_t>(merge_reset_threshold_));
    }
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "SetTuningParameter (merge) failed: %d", status);
        return ESP_FAIL;
    }
    // Clear the record so no frame summed under the old depth is carried over (the driver also clears it on the first
    // frame after a start; this makes the order independent of that).
    // 古い深さで足したフレームを持ち越さないよう記録を消す（ドライバも測距開始後の最初のフレームで消すが、
    // この順序をそれに依存させない）。
    VL53LX_Dev_t* device = &device_;
    VL53LX_LLDriverData_t* driver = VL53LXDevStructGetLLDriverHandle(device);
    std::memset(driver->multi_bins_rec, 0, sizeof(driver->multi_bins_rec));
    driver->bin_rec_pos = 0;
    driver->pos_before_next_recom = 0;
    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::setHistogramMerge(uint8_t max_frames, uint32_t reset_threshold)
{
    if (max_frames > kMergeMaxFramesLimit) {
        return ESP_ERR_INVALID_ARG;
    }
    merge_customised_      = true;
    merge_max_frames_      = max_frames;
    merge_reset_threshold_ = reset_threshold;
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;   // stored; applied by the startRanging() after the next init() / 保持した。次の init() の後の startRanging() で効く
    }
    if (!ranging_) {
        return applyMergeTuning();      // the next startRanging() applies it again; harmless / 次の startRanging() でも掛かる。無害
    }
    if (stopRanging() != ESP_OK) {
        return ESP_FAIL;
    }
    return startRanging();              // startRanging() applies the tuning before it starts / startRanging() が開始の前に調整値を掛ける
}

esp_err_t VL53L3CXWrapper::setDistanceMode(DistanceMode mode)
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    VL53LX_Error status = VL53LX_SetDistanceMode(&device_, static_cast<VL53LX_DistanceModes>(mode));
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "SetDistanceMode failed: %d", status);
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::setTimingBudget(uint32_t budget_ms)
{
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }

    VL53LX_Error status = VL53LX_SetMeasurementTimingBudgetMicroSeconds(&device_, budget_ms * 1000);
    if (status != VL53LX_ERROR_NONE) {
        ESP_LOGE(TAG, "SetTimingBudget failed: %d", status);
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t VL53L3CXWrapper::initDualSensors(
    VL53L3CXWrapper& bottom_sensor,
    VL53L3CXWrapper& front_sensor,
    i2c_master_bus_handle_t i2c_bus,
    gpio_num_t bottom_xshut,
    gpio_num_t front_xshut)
{
    ESP_LOGI(TAG, "Initializing dual ToF sensors...");

    // Configure both XSHUT pins as outputs and hold both sensors in reset
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << bottom_xshut) | (1ULL << front_xshut),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure XSHUT GPIO pins");
        return ret;
    }

    // Hold both sensors in reset
    gpio_set_level(bottom_xshut, 0);
    gpio_set_level(front_xshut, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Initialize bottom sensor first
    gpio_set_level(bottom_xshut, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    Config bottom_config = Config::defaultBottom(i2c_bus);
    bottom_config.xshut_pin = bottom_xshut;

    ret = bottom_sensor.init(bottom_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize bottom sensor");
        return ret;
    }

    // Now try to initialize front sensor (optional - may not be connected)
    gpio_set_level(front_xshut, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    Config front_config = Config::defaultFront(i2c_bus);
    front_config.xshut_pin = front_xshut;

    ret = front_sensor.init(front_config);
    if (ret != ESP_OK) {
        // Front sensor not connected - this is OK, keep XSHUT low to avoid I2C errors
        gpio_set_level(front_xshut, 0);
        ESP_LOGW(TAG, "Front ToF not detected (optional sensor) - disabled");
        // Return OK since bottom sensor is working
        ESP_LOGI(TAG, "Bottom ToF sensor initialized successfully (front not available)");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Dual ToF sensors initialized successfully");
    return ESP_OK;
}

}  // namespace stampfly
