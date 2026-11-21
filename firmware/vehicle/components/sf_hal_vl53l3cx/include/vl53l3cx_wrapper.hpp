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

    // ====== Crosstalk calibration (experimental) ======
    // ====== クロストーク較正（実験の段階） ======
    // Both calibration calls block (about 1.5 s) and need the ranging stopped by the caller (stopRanging()) and started
    // again afterwards (startRanging()). The result lives in the driver's RAM only: it is lost at power off and at
    // every re-initialisation (init()). Use it with the target at least 0.6 m away, filling the field of view.
    // 較正の呼び出しはブロックし（約 1.5 秒）、呼び出し側が先に測距を止め（stopRanging()）、あとで再開する
    // （startRanging()）こと。結果はドライバの RAM だけにあり、電源断と再初期化（init()）のたびに消える。
    // 目標は 0.6 m 以上離し、視野を覆う面に正対させて使う。

    /// False in builds whose sensor is a software model (SILS defines SF_TOF_XTALK_CALIBRATION_UNSUPPORTED): the model
    /// has no crosstalk calibration, so the callers must not run it.
    /// センサがソフトウェアのモデルであるビルドでは false（SILS が SF_TOF_XTALK_CALIBRATION_UNSUPPORTED を定義する）:
    /// モデルにはクロストーク較正が無いので、呼び出し側は実行してはならない。
#ifdef SF_TOF_XTALK_CALIBRATION_UNSUPPORTED
    static constexpr bool kXTalkCalibrationSupported = false;
#else
    static constexpr bool kXTalkCalibrationSupported = true;
#endif

    /// State of the crosstalk correction as the driver holds it (driver memory only, no I2C transaction).
    /// ドライバが保持するクロストーク補正の状態（ドライバのメモリだけを読み、I2C 通信はしない）。
    struct XTalkState {
        bool     enabled;              ///< The correction is applied to the ranging / 補正が測距に適用されている
        uint32_t plane_offset_kcps;    ///< Plane offset [kcps] (raw driver value, divide by 512 for Mcps) / 平面オフセット [kcps]
        int32_t  cal_status;           ///< Status of the last extraction (0 = no error) / 直近の抽出の状態（0 = 異常なし）
        bool     fallback;             ///< The driver installed its default values instead of a measured result / 測定結果の代わりにドライバが既定値を入れた
    };

    /**
     * @brief Run VL53LX_PerformXTalkCalibration() with the target `target_distance_mm` away; the correction is
     *        enabled at its end. The driver's return value only reflects its last step (restoring the timing
     *        budget), so the success must be judged with getXTalkState() (cal_status and fallback).
     *        目標が `target_distance_mm` の位置にあるものとしてクロストーク較正を行い、終了時に補正が有効になる。
     *        ドライバの戻り値は最後の手順（測定時間の復元）の結果しか表さないので、成否は getXTalkState()
     *        （cal_status と fallback）で判定すること。
     */
    VL53LX_Error performXTalkCalibration(int32_t target_distance_mm);

    /// Switch the correction on/off, keeping the calibrated values. / 補正の有効・無効を切り替える（較正値は保持）。
    VL53LX_Error setXTalkCompensationEnable(bool enable);

    /// Read the correction state (driver memory only). / 補正の状態を読む（ドライバのメモリだけ）。
    XTalkState getXTalkState() const;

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
