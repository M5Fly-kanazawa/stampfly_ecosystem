/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file vl53l3cx_wrapper.hpp
 * @brief C++ wrapper for VL53L3CX ToF Sensor
 *
 * This header provides a modern C++ interface for the VL53L3CX ToF sensor
 * with RAII support, type safety, and dual sensor management for StampFly.
 */

#ifndef VL53L3CX_WRAPPER_HPP
#define VL53L3CX_WRAPPER_HPP

#include <cstdint>
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"

// C driver headers
extern "C" {
#include "vl53lx_api.h"
#include "vl53lx_platform.h"
}

namespace stampfly {

/**
 * @brief ToF sensor location
 */
enum class ToFLocation {
    BOTTOM,  ///< Bottom sensor (altitude)
    FRONT    ///< Front sensor (obstacle detection)
};

/**
 * @brief Distance measurement data
 */
struct DistanceData {
    int16_t distance_mm;      ///< Distance in millimeters
    uint8_t range_status;     ///< Range status (0 = valid)
    uint8_t num_objects;      ///< Number of detected objects
    float signal_rate;        ///< Signal rate (MCPS)
    float ambient_rate;       ///< Ambient rate (MCPS)
    float sigma_mm;           ///< Sigma in mm (measurement uncertainty)
    uint32_t timestamp;       ///< Timestamp (stream count)
    // EXPERIMENT (exp/tof-merge-20261123, not for main): per-sample driver facts for telling a histogram-merge delay
    // from other causes. 実験用: ヒストグラム併合の遅れを他の原因と見分けるための、サンプルごとのドライバの事実。
    uint8_t stream_count;     ///< Sensor frame counter (the low 8 bits of `timestamp`) / センサの測距の通し番号（timestamp の下位 8 ビット）
    uint8_t merge_count;      ///< Frames summed into this histogram, >= 1 (1 = no merge; a reset waiting or merging off also gives 1) / このヒストグラムに足されたフレーム数（1 以上。併合なし・やり直し待ちも 1）
    uint8_t recom_wait;       ///< Frames left before merging restarts after a reset (pos_before_next_recom; 0 = merging) / やり直し後、併合が再開するまでの残りフレーム数（0 = 併合中）
};

/**
 * @brief C++ wrapper class for VL53L3CX ToF sensor
 *
 * This class provides:
 * - RAII (Resource Acquisition Is Initialization)
 * - ESP-IDF error handling (esp_err_t)
 * - Dual sensor management (front and bottom)
 * - XSHUT control for address assignment
 */
class VL53L3CXWrapper {
public:
    static constexpr uint8_t DEFAULT_I2C_ADDR = 0x29;
    static constexpr uint8_t BOTTOM_I2C_ADDR = 0x30;
    static constexpr uint8_t FRONT_I2C_ADDR = 0x31;

    /**
     * @brief Configuration structure for VL53L3CX
     */
    struct Config {
        i2c_master_bus_handle_t i2c_bus;  ///< I2C bus handle (must be initialized)
        gpio_num_t xshut_pin;             ///< XSHUT pin for this sensor
        uint8_t i2c_addr;                 ///< Target I2C address
        ToFLocation location;             ///< Sensor location
        uint32_t timing_budget_ms;        ///< Timing budget in ms

        /**
         * @brief Get default configuration for bottom sensor
         */
        static Config defaultBottom(i2c_master_bus_handle_t bus) {
            Config config;
            config.i2c_bus = bus;
            config.xshut_pin = GPIO_NUM_7;
            config.i2c_addr = BOTTOM_I2C_ADDR;
            config.location = ToFLocation::BOTTOM;
            config.timing_budget_ms = 33;  // 30Hz
            return config;
        }

        /**
         * @brief Get default configuration for front sensor
         */
        static Config defaultFront(i2c_master_bus_handle_t bus) {
            Config config;
            config.i2c_bus = bus;
            config.xshut_pin = GPIO_NUM_9;
            config.i2c_addr = FRONT_I2C_ADDR;
            config.location = ToFLocation::FRONT;
            config.timing_budget_ms = 33;  // 30Hz
            return config;
        }
    };

    /**
     * @brief Distance mode
     */
    enum class DistanceMode {
        SHORT = VL53LX_DISTANCEMODE_SHORT,    ///< Short range (up to 1.3m)
        MEDIUM = VL53LX_DISTANCEMODE_MEDIUM,  ///< Medium range (up to 3m)
        LONG = VL53LX_DISTANCEMODE_LONG       ///< Long range (up to 4m)
    };

    /**
     * @brief Default constructor (uninitialized)
     */
    VL53L3CXWrapper() = default;

    /**
     * @brief Destructor
     */
    ~VL53L3CXWrapper();

    /**
     * @brief Copy constructor (deleted)
     */
    VL53L3CXWrapper(const VL53L3CXWrapper&) = delete;

    /**
     * @brief Copy assignment (deleted)
     */
    VL53L3CXWrapper& operator=(const VL53L3CXWrapper&) = delete;

    /**
     * @brief Move constructor
     */
    VL53L3CXWrapper(VL53L3CXWrapper&& other) noexcept;

    /**
     * @brief Move assignment operator
     */
    VL53L3CXWrapper& operator=(VL53L3CXWrapper&& other) noexcept;

    /**
     * @brief Initialize single VL53L3CX sensor
     *
     * This function:
     * 1. Controls XSHUT to reset the sensor
     * 2. Waits for boot
     * 3. Changes I2C address if needed
     * 4. Initializes the sensor
     *
     * @param config Configuration parameters
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t init(const Config& config);

    /**
     * @brief Give back the I2C device handle and clear the state, so init() can run again
     *
     * Makes no I2C transaction (the XSHUT pulse of the next init() stops the sensor).
     * I2C 通信はしない（次の init() の XSHUT パルスがセンサを止める）。
     */
    void release();

    /**
     * @brief Start continuous ranging
     *
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t startRanging();

    /**
     * @brief Stop ranging
     *
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t stopRanging();

    /**
     * @brief Check if measurement data is ready
     *
     * @param ready Output: true if data is ready
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t isDataReady(bool& ready);

    /**
     * @brief Get distance measurement
     *
     * @param data Output: distance data
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t getDistance(DistanceData& data);

    /**
     * @brief Get distance in millimeters (simple interface)
     *
     * @param distance_mm Output: distance in mm
     * @param status Output: range status (0 = valid)
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t getDistance(uint16_t& distance_mm, uint8_t& status);

    /**
     * @brief Clear interrupt and start next measurement
     *
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t clearInterruptAndStartMeasurement();

    /**
     * @brief Set distance mode
     *
     * @param mode Distance mode
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t setDistanceMode(DistanceMode mode);

    /**
     * @brief Set timing budget
     *
     * @param budget_ms Timing budget in milliseconds
     * @return ESP_OK on success, error code otherwise
     */
    esp_err_t setTimingBudget(uint32_t budget_ms);

    /**
     * @brief Set the histogram-merge tuning (EXPERIMENT, exp/tof-merge-20261123, not for main)
     *
     * Order (UM2778 5.3.1 and the PC bench of logs/checkout/tof_driver_pc_experiment_20261123): if ranging, stop the
     * measurement; set HIST_MERGE / HIST_MERGE_MAX_SIZE / RESET_MERGE_THRESHOLD; clear the driver's merge record;
     * start the measurement again. The setting is kept in this object and applied again at every startRanging(), so it
     * survives a re-initialisation (but not a power cycle). A sensor that is not initialised only stores it.
     * 順序（UM2778 5.3.1 と PC の台の実証）: 測距中なら止める → 3 つの調整値を設定 → ドライバの併合の記録を消す →
     * 測距を始め直す。設定は本オブジェクトに保持し startRanging() のたびに掛け直すので、再初期化をまたいで
     * 残る（電源の入れ直しでは戻る）。初期化前のセンサでは保持するだけ。
     *
     * @param max_frames 0 = merging off, 1..kMergeMaxFramesLimit = most frames summed
     * @param reset_threshold RESET_MERGE_THRESHOLD (driver default 15000)
     * @return ESP_OK done; ESP_ERR_INVALID_ARG out of range; ESP_ERR_INVALID_STATE not initialised (stored only); ESP_FAIL
     */
    esp_err_t setHistogramMerge(uint8_t max_frames, uint32_t reset_threshold);

    /// Merge depth in force: 0 = merging off. / 有効な併合の深さ（0 = 併合なし）。
    uint8_t mergeMaxFrames() const { return merge_max_frames_; }

    /// RESET_MERGE_THRESHOLD in force. / 有効な RESET_MERGE_THRESHOLD。
    uint32_t mergeResetThreshold() const { return merge_reset_threshold_; }

    /// Largest merge depth: the size of the driver's record array (VL53LX_BIN_REC_SIZE). / 併合の深さの上限（ドライバの記録配列の大きさ）。
    static constexpr uint8_t kMergeMaxFramesLimit = 6;

    /// Driver default of RESET_MERGE_THRESHOLD. / RESET_MERGE_THRESHOLD のドライバ既定値。
    static constexpr uint32_t kMergeDefaultResetThreshold = 15000;

    /**
     * @brief Get sensor location
     *
     * @return Sensor location (BOTTOM or FRONT)
     */
    ToFLocation getLocation() const { return config_.location; }

    /**
     * @brief Check if sensor is initialized
     *
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Get raw C device handle (for advanced use)
     *
     * @return Pointer to VL53LX device structure
     */
    VL53LX_Dev_t* getDeviceHandle() { return &device_; }

    // ====== Static Helper Functions for Dual Sensor Setup ======

    /**
     * @brief Initialize dual ToF sensors (bottom and front)
     *
     * This is a convenience function that properly sequences the
     * initialization of both sensors with XSHUT control.
     *
     * @param bottom_sensor Output: bottom sensor wrapper
     * @param front_sensor Output: front sensor wrapper
     * @param i2c_bus I2C bus handle
     * @param bottom_xshut Bottom sensor XSHUT pin (default: GPIO7)
     * @param front_xshut Front sensor XSHUT pin (default: GPIO9)
     * @return ESP_OK on success, error code otherwise
     */
    static esp_err_t initDualSensors(
        VL53L3CXWrapper& bottom_sensor,
        VL53L3CXWrapper& front_sensor,
        i2c_master_bus_handle_t i2c_bus,
        gpio_num_t bottom_xshut = GPIO_NUM_7,
        gpio_num_t front_xshut = GPIO_NUM_9
    );

private:
    VL53LX_Dev_t device_;        ///< VL53LX device structure
    Config config_;              ///< Current configuration
    bool initialized_ = false;   ///< Initialization status
    bool ranging_ = false;       ///< Ranging active status
    i2c_master_dev_handle_t i2c_dev_handle_ = nullptr;

    // EXPERIMENT (exp/tof-merge-20261123): the merge setting. Until setHistogramMerge() is called the driver's own defaults
    // run untouched (merge_customised_ false), so the boot behaviour is exactly the mainline one.
    // 実験用: 併合の設定。setHistogramMerge() が呼ばれるまでドライバ自身の既定値がそのまま動く（merge_customised_ が偽）ので、
    // 起動時の動作は本線と完全に同じ。
    bool     merge_customised_      = false;
    uint8_t  merge_max_frames_      = kMergeMaxFramesLimit;
    uint32_t merge_reset_threshold_ = kMergeDefaultResetThreshold;

    /// Write the three tuning parameters of the merge setting to the driver and clear its merge record (no I2C traffic).
    /// 併合設定の 3 つの調整値をドライバに書き、併合の記録を消す（I2C 通信なし）。
    esp_err_t applyMergeTuning();

    /// Fill the EXPERIMENT merge facts of `data` from the driver state (right after GetMultiRangingData). / ドライバの状態から data の併合の事実を埋める。
    void readMergeFacts(DistanceData& data, uint32_t stream_count);

    /**
     * @brief Remove the I2C device handle (if any) and forget it
     */
    void releaseI2cDevice();

    /**
     * @brief Control XSHUT pin
     */
    esp_err_t setXshut(bool enable);

    /**
     * @brief Wait for device boot
     */
    esp_err_t waitDeviceBoot();
};

}  // namespace stampfly

#endif // VL53L3CX_WRAPPER_HPP
