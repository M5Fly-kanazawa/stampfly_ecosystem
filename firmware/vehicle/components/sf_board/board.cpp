/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/getting-started-with-stampfly-ecosystem
 */

/**
 * @file board.cpp
 * @brief BSP implementation — owns I2C bus and (future) other shared HW
 *        BSP 実装 — I2C バスと (将来の) 他共有 HW を所有
 *
 * @design hardware_init.md §3 — sf_board の責務               [OK]
 * @design hardware_init.md §4 — 起動シーケンス                [OK]
 * @design hardware_init.md §5 — 失敗 3 段階分類               [OK]
 */

#include "sf_board.hpp"

#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi_default.h"  // esp_netif_create_default_wifi_sta() (board owns STA netif, R1)
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "driver/gpio.h"

#include "led.hpp"  // board-owned emergency status LED (Critical-fail pattern)
#include "motor_hw.hpp"  // sf::hw motor PWM numerics — SSOT shared with sf_actuator (M-5)

namespace sf::internal::board {

namespace {

constexpr const char* TAG = "sf_board";

// ---------------------------------------------------------------------------
// StampFly hardware pin configuration
// StampFly のハードウェアピン構成
// ---------------------------------------------------------------------------
//
// I2C bus is shared by BMP280 (baro), BMM150 (mag), VL53L3CX (ToF),
// and INA3221 (power monitor). SDA=GPIO3, SCL=GPIO4 are fixed by the
// StampFly PCB design.
//
// I2C バスは BMP280 / BMM150 / VL53L3CX / INA3221 で共有する。
// SDA=GPIO3、SCL=GPIO4 は StampFly 基板で固定。

constexpr i2c_port_num_t kI2cPort = I2C_NUM_0;
constexpr gpio_num_t     kI2cSda  = GPIO_NUM_3;
constexpr gpio_num_t     kI2cScl  = GPIO_NUM_4;

// ---------------------------------------------------------------------------
// IMU SPI bus (shared by BMI270 and PMW3901 OptFlow)
// IMU SPI バス (BMI270 と PMW3901 OptFlow で共有)
// ---------------------------------------------------------------------------
//
// ピン配置は M5StampFly 公式ハードウェアで固定。BMI270Wrapper の
// defaultStampFly() と同じ値を使う必要がある。BMI270 と PMW3901 が
// 同じバスを共有し、CS は別々 (BMI270=GPIO46, PMW3901=GPIO12)。
//
// Pin assignments are fixed by M5StampFly PCB. Must match
// BMI270Wrapper::Config::defaultStampFly(). BMI270 (CS=GPIO46) and
// PMW3901 (CS=GPIO12) share this bus with separate chip-select lines.
constexpr spi_host_device_t kImuSpiHost = SPI2_HOST;
constexpr gpio_num_t        kSpiMosi    = GPIO_NUM_14;
constexpr gpio_num_t        kSpiMiso    = GPIO_NUM_43;
constexpr gpio_num_t        kSpiSclk    = GPIO_NUM_44;

// BMI270 config_file は最大 8KB。max_transfer_sz は config_file_size + header
// で十分。ここでは BMI270 ドライバの BMI270_CONFIG_FILE_SIZE と整合する
// 12KB (8192 + alignment margin) にする。
//
// BMI270 firmware config blob is 8 KiB. max_transfer_sz must accommodate
// it plus a small header. 12 KiB matches sf_hal_bmi270's BMI270_CONFIG_FILE_SIZE.
constexpr int kSpiMaxTransferSize = 12288;

#if CONFIG_SF_ENABLE_UWB
// ---------------------------------------------------------------------------
// UWB SPI bus (only the UWB module, on the 12-pin FPC connector at the back of the StampS3A)
// UWB SPI バス (StampS3A の背面 12 ピン FPC コネクタにつなぐ UWB モジュールだけが使う)
// ---------------------------------------------------------------------------
//
// A bus of its own, so a UWB transfer never makes the 400 Hz IMU read wait.
// 専用のバスなので、UWB の転送が 400 Hz の IMU の読み出しを待たせることはない。
constexpr spi_host_device_t kUwbSpiHost            = SPI3_HOST;
constexpr gpio_num_t        kUwbSpiMosi            = GPIO_NUM_35;
constexpr gpio_num_t        kUwbSpiMiso            = GPIO_NUM_34;
constexpr gpio_num_t        kUwbSpiSclk            = GPIO_NUM_36;
constexpr int               kUwbSpiMaxTransferSize = 512;   // one radio frame is 127 B at most / 無線の 1 フレームは最大 127 B
#endif

// ---------------------------------------------------------------------------
// Motor LEDC timer
// モータ LEDC タイマー
// ---------------------------------------------------------------------------
//
// MotorDriver と整合する設定。150kHz / 8bit は M5StampFly モータの
// 標準設定 (sf_actuator::actuator.cpp と同値)。
//
// Matches sf_actuator/MotorDriver: 150 kHz / 8-bit, low-speed mode for
// ESP32-S3 (high-speed mode does not exist on S3).
constexpr ledc_timer_t      kMotorTimer        = LEDC_TIMER_0;
constexpr ledc_mode_t       kMotorSpeedMode    = LEDC_LOW_SPEED_MODE;
// Frequency and resolution come from the shared SSOT (sf::hw, motor_hw.hpp) so
// the timer this configures and the duty resolution sf_actuator feeds the motor
// HAL can never diverge (M-5). The LEDC timer-bit enum value equals the bit
// count, so the static_cast + static_assert pins the mapping at compile time:
// bump kMotorPwmResolutionBit and the assert forces you to confirm the enum.
// 周波数・分解能は共有 SSOT (sf::hw, motor_hw.hpp) から導出する。これにより、
// ここで構成するタイマと sf_actuator がモータ HAL に渡す duty 分解能が乖離し得
// ない (M-5)。LEDC の timer-bit enum 値はビット数に等しいので、static_cast +
// static_assert でマッピングをコンパイル時に固定する。
constexpr int               kMotorPwmFreqHz    = sf::hw::kMotorPwmFreqHz;
constexpr ledc_timer_bit_t  kMotorPwmResolution =
    static_cast<ledc_timer_bit_t>(sf::hw::kMotorPwmResolutionBit);
static_assert(kMotorPwmResolution == LEDC_TIMER_8_BIT,
              "sf::hw::kMotorPwmResolutionBit changed: confirm the LEDC timer-bit "
              "enum mapping and that the motor HAL duty math still matches (M-5).");

// ---------------------------------------------------------------------------
// Emergency status LED (Critical-fail error pattern)
// 緊急ステータス LED (Critical 失敗のエラーパターン)
// ---------------------------------------------------------------------------
//
// The M5Stamp S3 built-in WS2812 (GPIO21, 1 LED) is owned by sf_board as the
// emergency status indicator. It is SEPARATE from the body LEDs (GPIO39) that
// NotifyTask drives for flight status — so the board can light its error pattern
// without conflicting with notify, and can do so during Phase 1 (bus bring-up)
// before NotifyTask exists. Pin is fixed by the M5Stamp S3 module.
//
// M5Stamp S3 内蔵 WS2812 (GPIO21・1 個) を sf_board が緊急ステータス表示として所有する。
// NotifyTask が飛行状態に使う本体 LED (GPIO39) とは別なので、notify と競合せずエラー
// パターンを点灯でき、かつ NotifyTask 起動前の Phase 1 (バス起動) でも点灯できる。
// ピンは M5Stamp S3 モジュールで固定。
//
// On the StampS3A the LED supply is switched by GPIO38 (high = on); see config.hpp GPIO_LED_MCU_POWER.
// StampS3A では LED の電源を GPIO38 で入れる（High で入る）。config.hpp の GPIO_LED_MCU_POWER を参照。
constexpr int kStatusLedGpio      = 21;
constexpr int kStatusLedCount     = 1;
constexpr int kStatusLedPowerGpio = 38;

// ---------------------------------------------------------------------------
// Singleton state
// シングルトン状態
// ---------------------------------------------------------------------------
//
// File-scope statics are intentional: sf_board is the *one* place that owns
// these handles. Exposing them via getters (i2c_bus()) keeps the singleton
// pattern explicit but free of extern globals.
//
// ファイルスコープの static は意図的なもの。sf_board だけがハンドルを
// 所有し、getter (i2c_bus()) 経由で公開することでシングルトンを明示
// しつつ extern グローバルを避ける。

i2c_master_bus_handle_t g_i2c_bus = nullptr;
esp_netif_t*            g_sta_netif = nullptr;  // default WiFi STA netif (R1: board-owned)
esp_netif_t*            g_ap_netif  = nullptr;  // default WiFi AP netif (R1: board-owned; used in wifi.mode=AP)
bool                    g_initialized = false;

// Optional-sensor presence flags, indexed by SensorId. Written once per sensor
// by its task setup (set_sensor_present), read by Failsafe / Telemetry. atomic
// so the cross-task read needs no lock. Size tracks the SensorId enum.
// Optional センサの存在フラグ。SensorId で索引。各センサの setup が1回書き込み
// (set_sensor_present)、Failsafe / Telemetry が読む。クロスタスク読み取りを
// ロック無しにするため atomic。サイズは SensorId enum に追従。
constexpr size_t kSensorSlots = 6;  // Mag, BottomToF, Flow, Baro, Power, FrontToF
std::atomic<bool> g_sensor_present[kSensorSlots] = {};

// Optional-sensor last-publish timestamp [us], indexed by SensorId. Each sensor task
// stamps this right after it publishes its topic (set_sensor_update); the sensor_health
// publisher (PowerTask) reads it to derive per-sensor freshness (R15: presence /
// last_update_us / quality). We track it HERE rather than peeking the topics because the
// Queue-policy sensor topics (mag/baro/tof/flow) are consumed by the fusion task — a second
// reader would consume their data (R5). atomic for the lock-free cross-task read.
// Optional センサの最終 publish 時刻 [us]。SensorId で索引。各センサタスクがトピックを
// publish した直後にここへ記録し (set_sensor_update)、sensor_health の publisher
// (PowerTask) が読んでセンサ毎の鮮度を導く (R15: presence / last_update_us / quality)。
// トピックを覗かずここで追跡するのは、Queue 方式のセンサトピック (mag/baro/tof/flow) が
// 融合タスクに消費されるため — 2番目の読者がデータを消費する (R5)。ロックフリーな
// クロスタスク読み取りのため atomic。
std::atomic<uint32_t> g_sensor_update_us[kSensorSlots] = {};

// ---------------------------------------------------------------------------
// Step: default event loop
// ステップ: デフォルトイベントループ
// ---------------------------------------------------------------------------
//
// Required by WiFi / netif (used later by sf_comm and sf_telemetry). It is
// safe to create here even if WiFi is not used in a given build, because
// esp_event_loop_create_default() reserves only minimal resources.
//
// WiFi / netif (後で sf_comm と sf_telemetry が使う) で必要。WiFi を
// 使わないビルドでも esp_event_loop_create_default() は最小資源で済む
// ので、ここで生成しておいて問題ない。
esp_err_t init_event_loop()
{
    esp_err_t err = esp_event_loop_create_default();
    if (err == ESP_ERR_INVALID_STATE) {
        // Already created (e.g. by another component that ran earlier). Benign.
        // 既に生成済み (先に動いた別コンポーネントが作った場合など)。問題なし。
        ESP_LOGI(TAG, "default event loop already exists");
        return ESP_OK;
    }
    return err;
}

// ---------------------------------------------------------------------------
// Step: TCP/IP stack
// ステップ: TCP/IP スタック
// ---------------------------------------------------------------------------
//
// esp_netif_init() initialises the lwIP TCP/IP stack, then we create the default
// WiFi STA netif here so that sf_board is its single owner (R1). sf_comm must not
// call esp_netif_create_default_wifi_sta() itself — that is the ownership-scatter
// anti-pattern this BSP exists to remove (hardware_init.md §3/§4). sf_comm
// borrows the handle via sta_netif() and only does esp_wifi_init/start (which bind to
// this default STA netif). Creating it needs the default event loop (L0 step 1, already
// up) and esp_netif_init (above); it does NOT need esp_wifi_init, so doing it here in
// Phase 1 is correct. Idempotent: ESP_ERR_INVALID_STATE from esp_netif_init on re-call
// is benign.
//
// esp_netif_init() で lwIP TCP/IP スタックを初期化し、続けてデフォルト WiFi STA netif を
// ここで生成して sf_board を唯一の所有者にする (R1)。sf_comm が自前で
// esp_netif_create_default_wifi_sta() を呼んではならない — この BSP が排除する
// 「所有分散アンチパターン」(hardware_init.md §3/§4) になるため。sf_comm は sta_netif() で
// handle を借用し esp_wifi_init/start のみ行う (このデフォルト STA netif に bind される)。
// 生成にはデフォルト event loop (L0 step1・起動済) と esp_netif_init (上) が要るが
// esp_wifi_init は不要なので、Phase 1 のここで行うのが正しい。
esp_err_t init_netif()
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;  // real failure / 真の失敗
    }
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGI(TAG, "TCP/IP stack already initialized");  // benign (already initialized by an earlier caller) / 無害（先の呼び出しで初期化済み）
    }

    g_sta_netif = esp_netif_create_default_wifi_sta();
    if (g_sta_netif == nullptr) {
        ESP_LOGE(TAG, "Failed to create default WiFi STA netif");
        return ESP_FAIL;
    }

    // Also create the default AP netif. Creating it is side-effect free (no AP
    // beacons until esp_wifi starts in AP/APSTA mode); sf_comm selects the mode
    // at runtime via the wifi.mode parameter and borrows this handle (R1).
    // デフォルト AP netif も生成する。生成自体は副作用なし（esp_wifi が AP/APSTA
    // モードで start するまでビーコンは出ない）。sf_comm が wifi.mode パラメータで
    // 実行時にモードを選び、このハンドルを借用する（R1）。
    g_ap_netif = esp_netif_create_default_wifi_ap();
    if (g_ap_netif == nullptr) {
        ESP_LOGE(TAG, "Failed to create default WiFi AP netif");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Step: I2C master bus
// ステップ: I2C マスターバス
// ---------------------------------------------------------------------------
//
// glitch_ignore_cnt = 7 and internal pullup are the StampFly proven
// settings (also used in examples/05_read_tof). Multiple devices share
// this bus; each HAL adds itself with i2c_master_bus_add_device().
//
// glitch_ignore_cnt = 7 と内部プルアップは StampFly で実績のある設定
// (examples/05_read_tof でも使用)。複数デバイスがこのバスを共有し、
// 各 HAL は i2c_master_bus_add_device() で自身を追加する。
esp_err_t init_i2c_bus()
{
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port                   = kI2cPort;
    cfg.sda_io_num                 = kI2cSda;
    cfg.scl_io_num                 = kI2cScl;
    cfg.clk_source                 = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt          = 7;
    cfg.flags.enable_internal_pullup = true;
    return i2c_new_master_bus(&cfg, &g_i2c_bus);
}

// ---------------------------------------------------------------------------
// Step: I2C bus recovery (right after the bus is created, before any sensor)
// ステップ: I2C バス回復（バス生成の直後、どのセンサにも触る前）
// ---------------------------------------------------------------------------
//
// The MCU can restart (USB serial reset, watchdog) while the sensors stay
// powered from the battery, and a slave may then be stopped in the middle of
// a transaction, holding SDA low. i2c_master_bus_reset() clocks SCL (up to
// nine times) and issues a STOP, which releases such a slave. A failure is not
// fatal: the sensors have their own bounded retry, so the boot goes on and
// the result is logged once.
//
// マイコンだけが再起動（USB シリアルのリセット・ウォッチドッグ）してセンサが電池で
// 通電したままの場合、スレーブが通信の途中で止まって SDA を Low に保つことがある。
// i2c_master_bus_reset() は SCL を（最大 9 回）振って STOP を出し、そのスレーブを解放する。
// 失敗しても致命ではない（各センサが有限回の再試行を持つ）ので、起動は続け、
// 結果を 1 行ログに出す。
void recover_i2c_bus()
{
    const esp_err_t err = i2c_master_bus_reset(g_i2c_bus);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "  L1: I2C bus recovery done (SCL clocks + STOP)");
    } else {
        ESP_LOGW(TAG, "  L1: I2C bus recovery failed: %s — boot continues",
                 esp_err_to_name(err));
    }
}

// ---------------------------------------------------------------------------
// Step: SPI bus (IMU + OptFlow)
// ステップ: SPI バス (IMU + OptFlow)
// ---------------------------------------------------------------------------
//
// sf_board が SPI bus を所有し (R1)、BMI270Wrapper と PMW3901Wrapper は
// spi_bus_add_device() のみ自身で行う。両ドライバとも Config の
// skip_bus_init=true を受け取り、自前の spi_bus_initialize() を省く。
// (二重初期化の "破棄" ではなく、所有権を明示した省略。)
//
// sf_board owns the SPI bus (R1); BMI270Wrapper and PMW3901Wrapper only call
// spi_bus_add_device(). Both receive skip_bus_init=true in their Config and
// skip their own spi_bus_initialize() — an explicit ownership-driven skip,
// not a swallowed double-init.
esp_err_t init_spi_bus()
{
    spi_bus_config_t cfg = {};
    cfg.mosi_io_num     = kSpiMosi;
    cfg.miso_io_num     = kSpiMiso;
    cfg.sclk_io_num     = kSpiSclk;
    cfg.quadwp_io_num   = -1;
    cfg.quadhd_io_num   = -1;
    cfg.max_transfer_sz = kSpiMaxTransferSize;
    cfg.flags           = SPICOMMON_BUSFLAG_MASTER;
    return spi_bus_initialize(kImuSpiHost, &cfg, SPI_DMA_CH_AUTO);
}

#if CONFIG_SF_ENABLE_UWB
/// UWB SPI bus. Optional (R4): a failure is logged and the craft flies without UWB; the driver then fails its own init.
/// UWB SPI バス。Optional（R4）: 失敗はログに出し、機体は UWB なしで飛ぶ。そのときはドライバの init も失敗する。
void init_uwb_spi_bus()
{
    spi_bus_config_t cfg = {};
    cfg.mosi_io_num     = kUwbSpiMosi;
    cfg.miso_io_num     = kUwbSpiMiso;
    cfg.sclk_io_num     = kUwbSpiSclk;
    cfg.quadwp_io_num   = -1;
    cfg.quadhd_io_num   = -1;
    cfg.max_transfer_sz = kUwbSpiMaxTransferSize;
    cfg.flags           = SPICOMMON_BUSFLAG_MASTER;
    const esp_err_t err = spi_bus_initialize(kUwbSpiHost, &cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "  UWB SPI bus init failed: %s — UWB disabled (Optional)", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "  UWB SPI bus ready (host=%d, MOSI=%d, MISO=%d, SCLK=%d)",
             kUwbSpiHost, kUwbSpiMosi, kUwbSpiMiso, kUwbSpiSclk);
}
#endif

// ---------------------------------------------------------------------------
// Step: LEDC motor timer
// ステップ: LEDC モータタイマー
// ---------------------------------------------------------------------------
//
// MotorDriver は ledc_channel_config() のみ自身で行う。ledc_timer_config()
// を MotorDriver 側でも呼ぶ可能性があるが、ESP-IDF は同じ timer 番号への
// 重複呼び出しを reconfiguration として扱うため衝突しない。それでも、
// 「物理的所有は sf_board」「channel 設定は MotorDriver」の責務分離を
// 明確化する目的で、ここで先に config しておく。
//
// MotorDriver only calls ledc_channel_config(). Even if it also calls
// ledc_timer_config() on the same timer number, ESP-IDF treats this as
// reconfiguration (no conflict). We pre-configure here to make ownership
// explicit per v3 design (R1).
esp_err_t init_motor_timer()
{
    ledc_timer_config_t cfg = {};
    cfg.speed_mode      = kMotorSpeedMode;
    cfg.duty_resolution = kMotorPwmResolution;
    cfg.timer_num       = kMotorTimer;
    cfg.freq_hz         = static_cast<uint32_t>(kMotorPwmFreqHz);
    cfg.clk_cfg         = LEDC_AUTO_CLK;
    cfg.deconfigure     = false;
    return ledc_timer_config(&cfg);
}

// ---------------------------------------------------------------------------
// Critical-failure handling (R4, hardware_init.md §5)
// Critical 失敗の処理 (R4, hardware_init.md §5)
// ---------------------------------------------------------------------------
//
// A Critical shared-HW failure (bus/timer/infra) means the vehicle cannot fly.
// We must NOT continue: log the cause and halt (do NOT esp_restart, so the cause
// stays observable and a future LED pattern stays lit — §5). The halt loop uses
// vTaskDelay so the idle task keeps feeding the watchdog (no reboot). board::init
// runs in app_main before any flight task starts, so halting here stops the
// whole bring-up cleanly.
//
// 共有 HW の Critical 失敗 (バス/タイマ/インフラ) は飛行不能を意味する。続行禁止:
// 原因をログして停止する (esp_restart しない＝原因と将来の LED 表示を保つ, §5)。
// 停止ループは vTaskDelay を使い idle タスクが WDT をクリアし続ける (リブート無し)。
// board::init は飛行タスク開始前の app_main で実行されるため、ここで停止すれば
// ブリングアップ全体を綺麗に止められる。
enum class FatalReason {
    EventLoop,   ///< default event loop / イベントループ
    Netif,       ///< TCP/IP stack / TCP/IP スタック
    I2cBus,      ///< shared I2C master bus / 共有 I2C マスターバス
    SpiBus,      ///< shared SPI bus (IMU + Flow) / 共有 SPI バス
    LedcTimer,   ///< motor LEDC timer / モータ LEDC タイマー
};

const char* fatalReasonText(FatalReason r)
{
    switch (r) {
        case FatalReason::EventLoop: return "default event loop init";
        case FatalReason::Netif:     return "TCP/IP stack init";
        case FatalReason::I2cBus:    return "I2C master bus init";
        case FatalReason::SpiBus:    return "SPI bus init";
        case FatalReason::LedcTimer: return "LEDC motor timer init";
    }
    return "unknown";
}

[[noreturn]] void fatal(FatalReason reason, esp_err_t err)
{
    ESP_LOGE(TAG, "CRITICAL: %s failed: %s — vehicle cannot fly. Halting.",
             fatalReasonText(reason), esp_err_to_name(err));

    // LED error pattern (hardware_init.md §5, R4): drive the board's built-in status
    // LED with the fast-red error pattern so the failure is visible without a serial
    // console. The LED is lazy-initialised HERE because a Critical failure can occur in
    // Phase 1 — before NotifyTask/LED ownership exists — and board owns this LED
    // (separate from notify's body LEDs, so there is no conflict). If the LED itself
    // fails to init we just halt without any output (the cause is already on the log). The blink
    // is animated by calling update() at ~20 Hz; the loop never returns.
    // LED エラーパターン (hardware_init.md §5, R4): board 内蔵ステータス LED を高速赤の
    // エラーパターンで点灯し、シリアルコンソール無しでも失敗が見えるようにする。Critical
    // 失敗は NotifyTask/LED 所有確立前の Phase 1 でも起こり得るためここで遅延初期化する。
    // この LED は board 所有 (notify の本体 LED とは別ゆえ競合なし)。LED 自体の init が
    // 失敗したら何も出力せずに停止する (原因はログ済み)。点滅は update() を ~20Hz で呼んで描画し、
    // ループは戻らない。
    stampfly::LED status_led;
    stampfly::LED::Config led_cfg{};
    led_cfg.gpio       = kStatusLedGpio;
    led_cfg.num_leds   = kStatusLedCount;
    led_cfg.power_gpio = kStatusLedPowerGpio;
    const bool led_ok = (status_led.init(led_cfg) == ESP_OK);
    if (led_ok) {
        status_led.showError();  // fast red blink / 高速赤点滅
    }

    for (;;) {
        if (led_ok) {
            status_led.update();
            vTaskDelay(pdMS_TO_TICKS(50));  // ~20 Hz to animate the blink / 点滅描画
        } else {
            vTaskDelay(portMAX_DELAY);      // no LED — just halt / LED 無し=停止のみ
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// 公開 API
// ---------------------------------------------------------------------------

esp_err_t init()
{
    if (g_initialized) {
        // init() called twice. Treat as logic error and return without
        // re-initialising hardware (which would leak handles).
        // init() の二重呼び出し。ハンドルリークを避けるため再初期化しない。
        ESP_LOGW(TAG, "init() called twice — ignored");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Phase 1 boot: initializing shared HW");

    // Level 0: pre-kernel resources (event loop + TCP/IP stack). All Critical:
    // every networked service depends on them — a failure halts via fatal().
    // Level 0: 全て Critical。全ネットワークサービスが依存するため失敗は fatal() で停止。
    esp_err_t err = init_event_loop();
    if (err != ESP_OK) {
        fatal(FatalReason::EventLoop, err);
    }
    err = init_netif();
    if (err != ESP_OK) {
        fatal(FatalReason::Netif, err);
    }
    ESP_LOGI(TAG, "  L0: event loop + TCP/IP stack ready");

    // Level 1: I2C master bus (Critical — every I2C HAL depends on it).
    // Level 1: I2C マスターバス (Critical — 全 I2C HAL が依存)。
    err = init_i2c_bus();
    if (err != ESP_OK) {
        fatal(FatalReason::I2cBus, err);
    }
    ESP_LOGI(TAG, "  L1: I2C bus ready (port=%d, SDA=%d, SCL=%d)",
             kI2cPort, kI2cSda, kI2cScl);
    recover_i2c_bus();

    // Level 2: SPI bus (shared by IMU and OptFlow; Critical — the IMU needs it).
    // Level 2: SPI バス (IMU + OptFlow 共有; Critical — IMU が依存)。
    err = init_spi_bus();
    if (err != ESP_OK) {
        fatal(FatalReason::SpiBus, err);
    }
    ESP_LOGI(TAG, "  L2: SPI bus ready (host=%d, MOSI=%d, MISO=%d, SCLK=%d)",
             kImuSpiHost, kSpiMosi, kSpiMiso, kSpiSclk);

    // Level 3: LEDC motor timer (Critical — no timer, no motor PWM).
    // Level 3: LEDC モータタイマー (Critical — タイマ無しでは PWM 出力不能)。
    err = init_motor_timer();
    if (err != ESP_OK) {
        fatal(FatalReason::LedcTimer, err);
    }
    ESP_LOGI(TAG, "  L3: LEDC motor timer ready (timer=%d, freq=%d Hz, %d-bit)",
             kMotorTimer, kMotorPwmFreqHz, kMotorPwmResolution);

#if CONFIG_SF_ENABLE_UWB
    init_uwb_spi_bus();
#endif

    g_initialized = true;
    ESP_LOGI(TAG, "Phase 1 complete: BSP ready");
    return ESP_OK;
}

i2c_master_bus_handle_t i2c_bus()
{
    return g_i2c_bus;
}

esp_netif_t* sta_netif()
{
    return g_sta_netif;
}

esp_netif_t* ap_netif()
{
    return g_ap_netif;
}

spi_host_device_t imu_spi()
{
    return kImuSpiHost;
}

spi_host_device_t flow_spi()
{
    // Flow shares the IMU's physical SPI bus (separate CS). Same host on purpose.
    // フローは IMU と物理 SPI バスを共有 (CS は別)。意図的に同一ホストを返す。
    return kImuSpiHost;
}

#if CONFIG_SF_ENABLE_UWB
UwbSpiBus uwb_spi()
{
    return UwbSpiBus{kUwbSpiHost, kUwbSpiMosi, kUwbSpiMiso, kUwbSpiSclk};
}
#endif

ledc_timer_t motor_timer()
{
    return kMotorTimer;
}

ledc_mode_t motor_speed_mode()
{
    return kMotorSpeedMode;
}

void set_sensor_present(SensorId id, bool present)
{
    const size_t idx = static_cast<size_t>(id);
    if (idx >= kSensorSlots) {
        return;  // Out of range — ignore (defensive). / 範囲外は無視 (防御的)。
    }
    g_sensor_present[idx].store(present, std::memory_order_relaxed);
}

bool sensor_present(SensorId id)
{
    const size_t idx = static_cast<size_t>(id);
    if (idx >= kSensorSlots) {
        return false;
    }
    return g_sensor_present[idx].load(std::memory_order_relaxed);
}

void set_sensor_update(SensorId id, uint32_t timestamp_us)
{
    const size_t idx = static_cast<size_t>(id);
    if (idx >= kSensorSlots) {
        return;  // Out of range — ignore (defensive). / 範囲外は無視 (防御的)。
    }
    g_sensor_update_us[idx].store(timestamp_us, std::memory_order_relaxed);
}

uint32_t sensor_last_update_us(SensorId id)
{
    const size_t idx = static_cast<size_t>(id);
    if (idx >= kSensorSlots) {
        return 0;  // Out of range — never updated. / 範囲外は未更新扱い。
    }
    return g_sensor_update_us[idx].load(std::memory_order_relaxed);
}

}  // namespace sf::internal::board
