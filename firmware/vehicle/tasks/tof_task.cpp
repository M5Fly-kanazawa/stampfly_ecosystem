/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file tof_task.cpp
 * @brief ToF sensor reading task (30Hz)
 *        ToFセンサ読み取りタスク（30Hz）
 *
 * Reads VL53L3CX bottom ToF data via the shared I2C bus owned by
 * sf_board, and publishes distance measurements to sensor_tof topic.
 * The forward-facing ToF (optional, log only) is read in the same cycle,
 * AFTER the bottom sensor, and published to sensor_tof_front.
 *
 * sf_board が所有する共有 I2C バス経由で VL53L3CX 底面 ToF を
 * 読み取り、sensor_tof トピックに距離計測を発行する。
 * 前方 ToF（任意センサ・ログ専用）は同じ周期内で底面の「後」に読み、
 * sensor_tof_front トピックに発行する。
 *
 * @publisher  sensor_tof, sensor_tof_front
 * @subscriber system_mode, failsafe_status (facts for the re-initialisation decision)
 *
 * @design architecture.md §6 — TofTask: Sensing(ToF)                  [OK]
 * @design detailed_design.md §8 — TofTask: 30Hz, priority 14         [OK]
 * @design hardware_init.md §3 — sf_board が i2c_bus を所有 (R1)      [OK]
 * @design hardware_init.md §5 — bottom ToF: Recoverable while disarmed [OK]
 * @design detailed_design.md §3 note 12 — ToF re-initialisation        [OK]
 * @design architecture.md INV-3 — detect + execute here, decide in sf::mayReinitializeToF [OK]
 * @design topic_reference.md §3 — sensor_tof: Queue 2, 30Hz          [OK]
 *
 * Failure classification (hardware_init.md §5):
 *   - VL53L3CX **bottom** sensor: Recoverable while the craft is NOT armed
 *     (INIT / IDLE_GROUND / IDLE_HELD). If init or startRanging fails at boot, or the
 *     sensor has delivered no sample for kTofReinitSilenceUs, this task resets it
 *     through XSHUT (GPIO 7) and brings it up again, every kTofReinitRetryIntervalUs
 *     for as long as it stays silent. The decision "may it be re-initialised now" is
 *     the pure sf::mayReinitializeToF (tof_silence_policy.hpp); this task only
 *     observes the facts and executes. While ARMED (ARMED_GROUND / TAKEOFF / FLYING /
 *     LANDING / FLIP) the sensor is never touched. ARM stays refused during the
 *     whole silence by ArmBlock::TofSilent; the task never exits.
 *     底面センサ: ARM されていない間（INIT / IDLE_GROUND / IDLE_HELD）は復旧可能。
 *     起動時の init / startRanging の失敗、または kTofReinitSilenceUs の間サンプルが
 *     無いとき、本タスクが XSHUT（GPIO 7）でリセットして立ち上げ直し、出力停止が
 *     続く間 kTofReinitRetryIntervalUs ごとに繰り返す。「今再初期化してよいか」の判断は
 *     純関数 sf::mayReinitializeToF（tof_silence_policy.hpp）で、本タスクは事実の観測と
 *     実行だけを行う。ARM 中（ARMED_GROUND / TAKEOFF / FLYING / LANDING / FLIP）は
 *     センサに触れない。出力停止の間ずっと ArmBlock::TofSilent が ARM を拒否する。
 *     タスクは終了しない。
 *   - VL53L3CX init failure for **front** sensor → Optional. Logged as
 *     a warning, XSHUT is held low, bottom sensing continues unchanged.
 *     前方センサの初期化失敗は Optional 扱い: 警告のみ、XSHUT を Low に保ち
 *     底面の測距は継続する。
 *   - Front sensor fails kFrontDisableFailCycles reads in a row (seen with USB
 *     power only) → disabled at run time the same way (reset + presence cleared).
 *     前方が kFrontDisableFailCycles 回連続で読み出しに失敗（USB 給電のみで発生）
 *     → 実行中に同じ方法で停止する（リセット保持 + presence を落とす）。
 *
 * EXPERIMENT (branch exp/tof-merge-20261123, NOT for main): this task also executes `tof merge` requests from the CLI
 * (tof_merge_command): while the craft is not armed it stops ranging, sets the VL53L3CX histogram-merge tuning, and starts
 * ranging again (handleMergeRequests). It also stamps each downward sample with the time spent from "data ready confirmed"
 * to "read and post-processing done" and with the driver's merge facts (stream counter, merged frames, reset wait), which go
 * to the log (stream tof_sample). How to remove: tof_merge_policy.hpp, the "EXPERIMENT" blocks here and in the wrapper.
 * 実験用（枝 exp/tof-merge-20261123。本線には入れない）: 本タスクは CLI の `tof merge` 要求（tof_merge_command）も実行する。
 * ARM されていない間に、測距を止め、VL53L3CX のヒストグラム併合の調整値を設定し、測距を始め直す（handleMergeRequests）。
 * また下向きの各サンプルに、「準備完了の確認」から「読み出しと後処理の完了」までの時間と、ドライバの併合の事実
 * （通し番号・併合フレーム数・やり直しの待ち）を付け、ログ（ストリーム tof_sample）へ送る。外し方: tof_merge_policy.hpp と、
 * ここおよびラッパーの「EXPERIMENT」ブロックを消す。
 *
 * EXPERIMENT (interrupt, same branch): the GPIO1 "measurement done" lines (bottom GPIO6, front GPIO8) are armed for a falling-edge
 * interrupt that only stores the edge time and count (and, in the interrupt read method, wakes this task). Every sample carries
 * edge_wait_us / irq_count / woke_by_irq / prev_clear_us in the log (tof_sample). `tof wait irq` (disarmed only) makes the
 * bottom sensor be read at once when its edge arrives (check data-ready, read, clear) instead of at the 33 ms check; with no edge
 * within kTofIrqWaitTimeoutMs the sensor is read the old way, and repeated time-outs or noise send the task back to the 33 ms
 * check by itself. The front sensor is always read by the 33 ms-style check (its edges are only counted). The stamp of a sample
 * stays "after the read" in both methods. Rules: tof_interrupt_policy.hpp; plan and test steps:
 * logs/checkout/tof_interrupt_design_20261123/.
 * 実験用（割り込み。同じ枝）: GPIO1「測距の完了」の線（下向き GPIO6、前方 GPIO8）を立ち下がりの割り込みにし、ハンドラは立ち下がりの
 * 時刻と回数を記録するだけ（割り込みの読み方では、このタスクを起こす）。すべての標本が edge_wait_us / irq_count / woke_by_irq /
 * prev_clear_us をログ（tof_sample）に持つ。`tof wait irq`（DISARM のときだけ）は、下向きセンサを 33 ms の確認ではなく立ち下がりが
 * 来たらすぐ読む（準備完了の確認、読み、クリア）。kTofIrqWaitTimeoutMs の間に立ち下がりが無ければ現状の読み方で読み、時間切れや
 * 雑音が続けばタスクが自分で 33 ms の確認へ戻る。前方は常に 33 ms 式の確認で読む（立ち下がりは数えるだけ）。標本の時刻の印は
 * どちらの読み方でも「読み出しの後」のまま。規則: tof_interrupt_policy.hpp。計画と試験の手順: logs/checkout/tof_interrupt_design_20261123/。
 *
 * Takeoff/Landing detection logic (TakeoffLandingMgr) runs in a
 * different layer and is wired in a later milestone (M4+) — this
 * task focuses on raw sensing only.
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"   // front-ToF XSHUT control / 前方ToF XSHUT制御
#if __has_include("esp_attr.h")
#include "esp_attr.h"      // IRAM_ATTR (target only; the host shims have none) / IRAM_ATTR（実機のみ。ホストの代用品には無い）
#endif
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#include <atomic>

#include "topics.hpp"
#include "config.hpp"
#include "sf_board.hpp"
#include "flight_limits.hpp"
#include "tof_silence_policy.hpp"
#include "tof_merge_policy.hpp"   // EXPERIMENT: the `tof merge` request rules / `tof merge` 要求の規則
#include "tof_interrupt_policy.hpp"   // EXPERIMENT: GPIO1 interrupt rules and `tof wait` / GPIO1 割り込みの規則と `tof wait`
#include "vl53l3cx_wrapper.hpp"

static const char* TAG = "TofTask";

/// Cycle period [ticks]: 33ms ≈ 30Hz, matching VL53L3CX timing budget.
/// 周期 [tick]: 33ms ≈ 30Hz、VL53L3CX の測距 1 回の時間設定（timing budget）と整合
static constexpr TickType_t kPeriodTicks = pdMS_TO_TICKS(33);

/// Throttle interval for read-failure warnings.
/// At 30Hz, log at most once every ~3 seconds during persistent failure.
/// 読み取り失敗ログの抑制間隔。30Hz で持続的失敗時は約 3 秒に 1 回まで警告
static constexpr uint32_t kReadFailLogIntervalCycles = 90;

/// Consecutive front-sensor I2C failures after which the front ToF is disabled.
/// 30 cycles ≈ 1 s at 30Hz. Seen on hardware with USB power only: the front part
/// re-addresses fine but every later read fails, flooding the console.
/// 前方 ToF を停止する連続 I2C 失敗回数。30Hz で 30 回 ≈ 1 秒。USB 給電のみの実機で、
/// 前方はアドレス付け替えまで成功するがその後の読み出しが全て失敗し、コンソールを埋めた。
static constexpr uint32_t kFrontDisableFailCycles = 30;

/// Front sensor I2C address after re-addressing (bottom is 0x30). Both parts boot at
/// 0x29, so the front one is moved only AFTER the bottom one has left 0x29.
/// 前方センサの付け替え後 I2C アドレス（底面は 0x30）。両センサとも 0x29 で起動するため、
/// 底面が 0x29 を離れた「後」に前方を付け替える。
static constexpr uint8_t kFrontI2cAddress = stampfly::VL53L3CXWrapper::FRONT_I2C_ADDR;

/// VL53L3CX bottom sensor wrapper. File-scope static — owned by this
/// task only, never shared (per @publisher annotation above).
/// VL53L3CX 底面センサのラッパー。ファイルスコープ static で本タスクが
/// 所有し、外部共有しない (上記 @publisher アノテーション参照)。
static stampfly::VL53L3CXWrapper g_tof_bottom;

/// VL53L3CX front sensor wrapper (optional; used only when g_front_present is true).
/// VL53L3CX 前方センサのラッパー（任意。g_front_present が true のときのみ使用）。
static stampfly::VL53L3CXWrapper g_tof_front;
static bool g_front_present = false;

static uint32_t nowMicroseconds()
{
    return static_cast<uint32_t>(esp_timer_get_time());
}

// =====================================================================================================================
// EXPERIMENT (exp/tof-merge-20261123): the GPIO1 "measurement done" interrupts
// 実験用: GPIO1「測距の完了」の割り込み
// =====================================================================================================================

/// One GPIO1 line: its pin, what the interrupt handler writes, and what TofTask keeps about it. The handler touches only `edges`.
/// GPIO1 の線 1 本: ピン、割り込みハンドラが書くもの、ToF のタスクがそれについて持つもの。ハンドラは `edges` だけに触れる。
struct EdgeChannel {
    explicit EdgeChannel(int pin) : gpio(static_cast<gpio_num_t>(pin)) {}
    const gpio_num_t    gpio;
    sf::TofEdgeRecorder edges;                 ///< written by the interrupt handler / 割り込みハンドラが書く
    bool                handler_added = false; ///< gpio_isr_handler_add done (once per pin) / gpio_isr_handler_add 済み（ピンごとに 1 回）
    bool                armed = false;         ///< the falling-edge interrupt is enabled / 立ち下がりの割り込みが有効
    uint32_t            baseline_count = 0;    ///< edge count at the previous sample (sf::describeEdges) / 前の標本の時点の立ち下がり数
    uint32_t            storm_count = 0;       ///< edge count at the previous loop pass (storm check) / 前のループの周の時点の立ち下がり数
    uint32_t            prev_clear_us = 0;     ///< stamp -> clear done of the previous sample, carried into the next one / 前の標本の刻印からクリア完了まで。次の標本へ持ち越す
    uint8_t             last_level = 1;        ///< line level just before the last data-ready read / 直近の準備完了の読みの直前の線のレベル
    uint8_t             last_ready = 0;        ///< the data-ready register read right after it / その直後に読んだ準備完了のレジスタ
    uint32_t            level_agree = 0;       ///< checks with (level low) == (register ready) / (Low) == (レジスタ完了) だった確認の数
    uint32_t            level_disagree = 0;    ///< checks where they differed / 食い違った確認の数
};

static EdgeChannel g_bottom_edges(config::GPIO_TOF_INT_BOTTOM);
static EdgeChannel g_front_edges(config::GPIO_TOF_INT_FRONT);

/// The task the bottom interrupt wakes, and whether it may (only in the interrupt read method).
/// 下向きの割り込みが起こすタスクと、起こしてよいか（割り込みの読み方のときだけ）。
static std::atomic<TaskHandle_t> g_wake_task{nullptr};
static std::atomic<bool>         g_wake_enabled{false};

/// Interrupt handler of the bottom GPIO1: store the edge time and count, and wake TofTask in the interrupt read method. Nothing
/// else: no logging, no I2C, no allocation. Installed without ESP_INTR_FLAG_IRAM, so during a flash operation (a parameter save)
/// the edge is served late, never lost in a crash.
/// 下向き GPIO1 の割り込みハンドラ: 立ち下がりの時刻と回数を記録し、割り込みの読み方なら ToF のタスクを起こす。それだけ:
/// ログ・I2C・メモリ確保はしない。ESP_INTR_FLAG_IRAM なしで導入するので、フラッシュ操作（パラメータ保存）の間は立ち下がりの
/// 処理が遅れるだけで、クラッシュで失われはしない。
static void IRAM_ATTR onBottomEdge(void* arg)
{
    static_cast<EdgeChannel*>(arg)->edges.record(static_cast<uint32_t>(esp_timer_get_time()));
    if (g_wake_enabled.load(std::memory_order_relaxed)) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(g_wake_task.load(std::memory_order_relaxed), &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/// Interrupt handler of the front GPIO1: store the edge time and count only (the front sensor is not read by interrupt).
/// 前方 GPIO1 の割り込みハンドラ: 立ち下がりの時刻と回数を記録するだけ（前方は割り込みで読まない）。
static void IRAM_ATTR onFrontEdge(void* arg)
{
    static_cast<EdgeChannel*>(arg)->edges.record(static_cast<uint32_t>(esp_timer_get_time()));
}

/// Enable the falling-edge interrupt of one line: pin as input (the board has the pull-up), handler added once, counters
/// restarted so the next sample counts only edges after this moment. The GPIO interrupt service is installed from TofTask,
/// which runs on core 0, so the interrupts are served on core 0 too (an "already installed" answer is fine).
/// 線 1 本の立ち下がりの割り込みを有効にする: ピンは入力（基板にプルアップがある）、ハンドラは 1 回だけ登録、数え直して次の標本が
/// この瞬間以降の立ち下がりだけを数えるようにする。GPIO 割り込みサービスはコア 0 で動く ToF のタスクから導入するので、割り込みも
/// コア 0 で処理される（「導入済み」の答えは問題ない）。
static void armEdgeInterrupt(EdgeChannel& channel, gpio_isr_t handler)
{
    if (!channel.handler_added) {
        gpio_config_t input = {};
        input.pin_bit_mask = 1ULL << channel.gpio;
        input.mode         = GPIO_MODE_INPUT;
        input.pull_up_en   = GPIO_PULLUP_DISABLE;
        input.pull_down_en = GPIO_PULLDOWN_DISABLE;
        input.intr_type    = GPIO_INTR_DISABLE;
        gpio_config(&input);
        const esp_err_t service = gpio_install_isr_service(0);
        if (service != ESP_OK && service != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "GPIO%d interrupt: isr service failed: %s (edges not recorded)", static_cast<int>(channel.gpio), esp_err_to_name(service));
            return;
        }
        const esp_err_t added = gpio_isr_handler_add(channel.gpio, handler, &channel);
        if (added != ESP_OK) {
            ESP_LOGW(TAG, "GPIO%d interrupt: handler add failed: %s (edges not recorded)", static_cast<int>(channel.gpio), esp_err_to_name(added));
            return;
        }
        channel.handler_added = true;
    }
    channel.baseline_count = channel.edges.count();
    channel.storm_count    = channel.baseline_count;
    gpio_set_intr_type(channel.gpio, GPIO_INTR_NEGEDGE);
    gpio_intr_enable(channel.gpio);
    channel.armed = true;
}

/// Stop the interrupt of one line (before XSHUT is touched or the sensor is stopped, and when the line is not trusted).
/// 線 1 本の割り込みを止める（XSHUT に触れる前・センサを止める前、線が信用できないとき）。
static void disarmEdgeInterrupt(EdgeChannel& channel)
{
    if (channel.handler_added) {
        gpio_intr_disable(channel.gpio);
    }
    channel.armed = false;
}

/// How TofTask reads the bottom sensor now, and what it keeps for the interrupt method.
/// ToF のタスクがいま下向きセンサをどう読むかと、割り込みの読み方のために持つもの。
struct IrqControl {
    sf::TofReadMode      mode = sf::TofReadMode::Poll;   ///< the mainline way until `tof wait irq` / `tof wait irq` までは本線の方法
    sf::TofIrqWaitMonitor monitor;                       ///< time-out and noise counts / 時間切れと雑音の数
};
static IrqControl g_irq;

/// Counters and levels published for `tof irq` / `tof wait`. File-scope static, owned by this task.
/// `tof irq` / `tof wait` 向けに発行する累計とレベル。ファイルスコープ static で本タスクが所有。
static sf::TofIrqStatus g_irq_status;

/// Publish g_irq_status with the current counters. / 現在の累計で g_irq_status を発行する。
static void publishIrqStatus()
{
    g_irq_status.mode             = static_cast<uint8_t>(g_irq.mode);
    g_irq_status.bottom_irq_armed = g_bottom_edges.armed;
    g_irq_status.front_irq_armed  = g_front_edges.armed;
    g_irq_status.bottom_level     = g_bottom_edges.last_level;
    g_irq_status.bottom_ready     = g_bottom_edges.last_ready;
    g_irq_status.front_level      = g_front_edges.last_level;
    g_irq_status.front_ready      = g_front_edges.last_ready;
    g_irq_status.level_agree_count    = g_bottom_edges.level_agree;
    g_irq_status.level_disagree_count = g_bottom_edges.level_disagree;
    g_irq_status.bottom_edges     = g_bottom_edges.edges.count();
    g_irq_status.front_edges      = g_front_edges.edges.count();
    g_irq_status.timestamp        = nowMicroseconds();
    sf::tof_irq_status.publish(g_irq_status);
}

/// Start the interrupt read method: drop notifications from before (an old edge must not look like a new sample), restart the
/// give-up counts, then allow the handler to wake this task.
/// 割り込みの読み方を始める: 前の通知を捨て（古い立ち下がりが新しい標本に見えてはならない）、諦めの数を数え直し、その後
/// ハンドラがこのタスクを起こすのを許す。
static void enterIrqMode()
{
    (void)ulTaskNotifyTake(pdTRUE, 0);
    g_irq.monitor.reset();
    g_irq.mode = sf::TofReadMode::Irq;
    g_wake_enabled.store(true, std::memory_order_relaxed);
}

/// Go back to the 33 ms check: the handler stops waking the task first.
/// 33 ms の確認へ戻る: 先にハンドラがタスクを起こすのを止める。
static void leaveIrqMode()
{
    g_wake_enabled.store(false, std::memory_order_relaxed);
    g_irq.mode = sf::TofReadMode::Poll;
}

static const char* fallbackReasonText(sf::TofIrqFallbackReason reason)
{
    switch (reason) {
        case sf::TofIrqFallbackReason::Timeouts: return "no edge for several waits in a row";
        case sf::TofIrqFallbackReason::Noise:    return "noisy wake-ups in a row";
        case sf::TofIrqFallbackReason::Storm:    return "edge storm (the pin's interrupt is switched off)";
        default:                                 return "?";
    }
}

/// Return to polling by itself (never touches a sensor, so it is allowed in any flight state) and leave one line in the log.
/// 自分で定周期の確認へ戻る（センサに触れないのでどの飛行状態でも許される）。ログに 1 行残す。
static void fallBackToPoll(sf::TofIrqFallbackReason reason)
{
    leaveIrqMode();
    ++g_irq_status.fallbacks;
    g_irq_status.last_fallback_reason = static_cast<uint8_t>(reason);
    ESP_LOGW(TAG, "tof wait irq -> poll: %s (time-outs %u, noisy wake-ups %u, edges %u)", fallbackReasonText(reason),
             static_cast<unsigned>(g_irq.monitor.timeouts()), static_cast<unsigned>(g_irq.monitor.noisyWakes()),
             static_cast<unsigned>(g_bottom_edges.edges.count()));
}

/// Act on the monitor's verdict. / モニタの判断に従う。
static void applyVerdict(sf::TofIrqVerdict verdict)
{
    if (verdict == sf::TofIrqVerdict::FallBackTimeouts) {
        fallBackToPoll(sf::TofIrqFallbackReason::Timeouts);
    } else if (verdict == sf::TofIrqVerdict::FallBackNoise) {
        fallBackToPoll(sf::TofIrqFallbackReason::Noise);
    }
}

/// Wait for the bottom edge, at most kTofIrqWaitTimeoutMs. Returns true when the handler woke the task.
/// 下向きの立ち下がりを待つ（最長 kTofIrqWaitTimeoutMs）。ハンドラが起こしたら true。
static bool waitForBottomEdge()
{
    return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(sf::kTofIrqWaitTimeoutMs)) != 0;
}

/// Switch off the interrupt of a line that produced too many edges between two loop passes (a chattering line must not fill
/// core 0). A storm on the bottom line also sends the read method back to polling.
/// 暴れる線（ループの 2 周の間に立ち下がりが多すぎる）の割り込みを止める（コア 0 を埋めてはならない）。下向きの線の暴走は、
/// 読み方も定周期の確認へ戻す。
static void checkEdgeStorm(EdgeChannel& channel, bool is_bottom)
{
    const uint32_t count = channel.edges.count();
    const uint32_t delta = count - channel.storm_count;
    channel.storm_count = count;
    if (!channel.armed || !sf::tofIrqStorm(delta)) {
        return;
    }
    disarmEdgeInterrupt(channel);
    ESP_LOGW(TAG, "GPIO%d: %u edges in one loop pass - interrupt switched off", static_cast<int>(channel.gpio), static_cast<unsigned>(delta));
    if (is_bottom && g_irq.mode == sf::TofReadMode::Irq) {
        fallBackToPoll(sf::TofIrqFallbackReason::Storm);
    }
}

/// Convert wrapper distance reading to sf::TofData topic format.
/// Conversion: mm → m, range_status==0 means valid measurement.
/// ラッパーの距離値を sf::TofData トピック形式に変換する。
/// 変換: mm → m、range_status==0 を有効計測とする。
static sf::TofData buildTofTopic(const stampfly::DistanceData& src,
                                  uint32_t now_us, uint32_t ready_us,
                                  const sf::TofEdgeFacts& edge_facts, bool woke_by_irq, uint32_t prev_clear_us)
{
    sf::TofData out{};
    out.timestamp = now_us;
    out.distance  = static_cast<float>(src.distance_mm) * 1e-3f;
    out.status    = src.range_status;
    out.valid     = (src.range_status == 0);
    out.signal_rate  = src.signal_rate;    // [Mcps] diagnostics for the log / ログ用の診断値
    out.ambient_rate = src.ambient_rate;   // [Mcps]
    out.sigma_mm     = src.sigma_mm;       // [mm]
    out.stream_count  = src.stream_count;                // EXPERIMENT: per-sample driver facts / 実験用: サンプルごとのドライバの事実
    out.processing_us = now_us - ready_us;              // unsigned difference: correct across the 32-bit wrap / 符号なしの差: 32 ビットの巻き戻りをまたいで正しい
    out.edge_wait_us  = edge_facts.edge_wait_us;        // last GPIO1 edge -> ready confirmed / 最後の GPIO1 の立ち下がり -> 準備完了の確認
    out.irq_count     = static_cast<uint8_t>(edge_facts.irq_count);
    out.woke_by_irq   = woke_by_irq;
    out.prev_clear_us = prev_clear_us;
    return out;
}

/// EXPERIMENT: merge depth the sensors start with. The user decided (2026-11-23) that merging is OFF by default; `tof merge`
/// changes it at run time and a power cycle returns to it. Stored in the wrapper BEFORE init(): the wrapper keeps it across
/// release() and applies it at every startRanging(), so the very first measurement already runs without merging.
/// 実験用: センサの起動時の併合の深さ。利用者の決定（2026-11-23）で既定は「併合なし」。`tof merge` で実行時に変え、電源の
/// 入れ直しで戻る。init() の「前」にラッパーへ保持する: ラッパーは release() をまたいで保持し、startRanging() のたびに掛けるので、
/// 最初の測距から併合なしで動く。
static constexpr uint8_t kBootMergeMaxFrames = 0;

/// Store the boot merge setting in a wrapper that is not initialised yet (the wrapper then answers ESP_ERR_INVALID_STATE
/// by design: "stored only").
/// 初期化前のラッパーに起動時の併合設定を保持させる（ラッパーは設計どおり ESP_ERR_INVALID_STATE を返す: 「保持のみ」）。
static void storeBootMergeSetting(stampfly::VL53L3CXWrapper& sensor)
{
    (void)sensor.setHistogramMerge(kBootMergeMaxFrames, stampfly::VL53L3CXWrapper::kMergeDefaultResetThreshold);
}

/// Hold a ToF in reset (its XSHUT low) so it cannot answer on the bus.
/// ToF をリセット保持（XSHUT Low）し、バスに応答させない。
static void holdInReset(int xshut_gpio)
{
    gpio_config_t xshut = {};
    xshut.pin_bit_mask = 1ULL << xshut_gpio;
    xshut.mode         = GPIO_MODE_OUTPUT;
    gpio_config(&xshut);
    gpio_set_level(static_cast<gpio_num_t>(xshut_gpio), 0);
}

/// Hold the front ToF in reset (XSHUT low) so it cannot answer at 0x29.
/// 前方 ToF をリセット保持（XSHUT Low）し、0x29 に応答させない。
static void holdFrontInReset()
{
    disarmEdgeInterrupt(g_front_edges);   // EXPERIMENT: the line is not trusted while the part is in reset / 実験用: リセット中は線を信用しない
    holdInReset(config::GPIO_TOF_XSHUT_FRONT);
}

/// Bring up the optional front sensor. Call only after the bottom sensor has been
/// moved off 0x29. On failure XSHUT is returned to low and bottom sensing is untouched.
/// 任意の前方センサを起動する。底面が 0x29 を離れた後にのみ呼ぶこと。失敗時は
/// XSHUT を Low に戻し、底面の測距には影響しない。
static void initFrontTof()
{
    auto cfg = stampfly::VL53L3CXWrapper::Config::defaultFront(
        sf::internal::board::i2c_bus());
    cfg.xshut_pin = static_cast<gpio_num_t>(config::GPIO_TOF_XSHUT_FRONT);
    cfg.i2c_addr  = kFrontI2cAddress;

    bool ok = (g_tof_front.init(cfg) == ESP_OK) && (g_tof_front.startRanging() == ESP_OK);
    if (!ok) {
        ESP_LOGW(TAG, "VL53L3CX front not detected (optional sensor) — disabled");
        holdFrontInReset();
        return;
    }
    g_front_present = true;
    sf::internal::board::set_sensor_present(
        sf::internal::board::SensorId::FrontToF, true);
    armEdgeInterrupt(g_front_edges, onFrontEdge);   // EXPERIMENT: front present only; edges are counted, never waited on / 実験用: 前方があるときだけ。数えるだけで待たない
    ESP_LOGI(TAG, "VL53L3CX front ready (addr 0x%02X, ~30Hz)", kFrontI2cAddress);
}

/// What one pollSensor() call found. / pollSensor() の 1 回の呼び出しが見たもの。
struct PollResult {
    bool     io_ok      = true;    ///< false when an I2C transaction failed ("no new sample yet" is not a failure) / I2C 通信が失敗したら false（「新サンプル未到達」は失敗ではない）
    bool     data_ready = false;   ///< the data-ready register said ready / 準備完了のレジスタが完了と言った
    bool     sampled    = false;   ///< a new sample was read and published / 新サンプルを読んで発行した
    uint32_t edges      = 0;       ///< GPIO1 falling edges since the previous sample / 前の標本からの GPIO1 の立ち下がりの数
    uint32_t edge_wait_us = sf::kTofEdgeWaitUnknown;   ///< last edge -> ready confirmed of the sample read / 読んだ標本の、最後の立ち下がり -> 準備完了の確認
};

/// Poll one sensor once: if a sample is ready, read it, publish it to `topic`, stamp the BSP freshness for `sensor_id`, and rearm
/// the sensor. Read failures are log-throttled per sensor through `last_fail_log_cycle`. EXPERIMENT: the GPIO1 line level is taken
/// right before the data-ready register is read (for `tof irq`), the sample carries the interrupt facts of `channel`, and the
/// time the clear took is kept for the next sample (`woke_by_irq` = this read was started by the interrupt wake-up).
/// センサ 1 個を 1 回ポーリングする。新サンプルがあれば読み、`topic` に発行し、`sensor_id` の鮮度を BSP に記録し、センサを再アームする。
/// 読み取り失敗のログは `last_fail_log_cycle` でセンサ毎に抑制する。実験用: GPIO1 の線のレベルは準備完了のレジスタを読む直前に取り
/// （`tof irq` 用）、標本は `channel` の割り込みの事実を持ち、クリアにかかった時間は次の標本のために持ち越す
/// （`woke_by_irq` = この読みは割り込みの起床で始まった）。
static PollResult pollSensor(stampfly::VL53L3CXWrapper& sensor,
                             sf::Topic<sf::TofData, sf::Queue, 2>& topic,
                             sf::internal::board::SensorId sensor_id,
                             const char* label,
                             uint32_t cycle_count,
                             uint32_t& last_fail_log_cycle,
                             EdgeChannel& channel,
                             bool woke_by_irq)
{
    PollResult result;
    // Step 1: poll for new data / ステップ 1: 新規データの有無をポーリング
    const uint8_t level = static_cast<uint8_t>(gpio_get_level(channel.gpio));   // EXPERIMENT: just before the register read / 実験用: レジスタを読む直前
    bool ready = false;
    esp_err_t err = sensor.isDataReady(ready);
    if (err != ESP_OK) {
        if (cycle_count - last_fail_log_cycle >= kReadFailLogIntervalCycles) {
            ESP_LOGW(TAG, "%s isDataReady failed: %s", label, esp_err_to_name(err));
            last_fail_log_cycle = cycle_count;
        }
        result.io_ok = false;
        return result;
    }
    channel.last_level = level;                                  // EXPERIMENT: line low must mean "ready" / 実験用: 線が Low は「完了」のはず
    channel.last_ready = ready ? 1 : 0;
    if ((level == 0) == ready) {
        ++channel.level_agree;
    } else {
        ++channel.level_disagree;
    }
    result.data_ready = ready;
    if (!ready) {
        // No new sample yet — retry on next cycle.
        // 新サンプル未到達 — 次サイクルに再試行
        result.edges = channel.edges.count() - channel.baseline_count;
        return result;
    }
    const uint32_t ready_us = nowMicroseconds();   // EXPERIMENT: "data ready confirmed" time / 実験用: 準備完了を確認した時刻
    // EXPERIMENT: the edge facts of THIS sample (read right after ready_us; the baseline moves to now) / 実験用: この標本の立ち下がりの事実
    const sf::TofEdgeFacts edge_facts = sf::describeEdges(channel.edges.read(), channel.baseline_count, ready_us);
    result.edges = edge_facts.raw_edges;
    result.edge_wait_us = edge_facts.edge_wait_us;

    // Step 2: read distance and publish / ステップ 2: 距離を読んで発行
    stampfly::DistanceData reading{};
    err = sensor.getDistance(reading);
    uint32_t stamp_us = ready_us;   // the stamp the clear time is measured from / クリアの時間を測る起点の刻印
    if (err == ESP_OK) {
        const uint32_t now_us = nowMicroseconds();
        stamp_us = now_us;
        topic.publish(buildTofTopic(reading, now_us, ready_us, edge_facts, woke_by_irq, channel.prev_clear_us));
        // Report freshness to the BSP for the 1 Hz sensor_health snapshot (R15).
        // 1Hz の sensor_health 用に鮮度を BSP へ報告する (R15)。
        sf::internal::board::set_sensor_update(sensor_id, now_us);
        result.sampled = true;
    } else if (cycle_count - last_fail_log_cycle >= kReadFailLogIntervalCycles) {
        ESP_LOGW(TAG, "%s getDistance failed: %s", label, esp_err_to_name(err));
        last_fail_log_cycle = cycle_count;
    }

    // Required after each read to rearm the sensor for the next
    // measurement (per VL53L3CX driver contract).
    // 各読み取り後、次の計測用にセンサを再アームする必要がある
    // (VL53L3CX ドライバの契約)。
    sensor.clearInterruptAndStartMeasurement();
    channel.prev_clear_us = nowMicroseconds() - stamp_us;   // EXPERIMENT: unknown until now, so it rides on the NEXT sample / 実験用: ここまで分からないので「次の」標本に載せる
    result.io_ok = (err == ESP_OK);
    return result;
}

/// Count consecutive front-sensor failures and disable the front ToF once the streak
/// reaches kFrontDisableFailCycles: hold it in reset and clear its presence so
/// sensor_health, the CLI and the log all show it as absent. Bottom is unaffected.
/// 前方センサの連続失敗を数え、kFrontDisableFailCycles に達したら前方 ToF を停止する:
/// リセット保持し presence を落とすので、sensor_health・CLI・ログとも「前方なし」になる。
/// 底面には影響しない。
static void trackFrontFailure(bool ok, uint32_t& fail_streak)
{
    if (ok) {
        fail_streak = 0;
        return;
    }
    if (++fail_streak < kFrontDisableFailCycles) {
        return;
    }
    ESP_LOGW(TAG, "VL53L3CX front failed %u reads in a row — disabled "
                  "(battery not connected?)", static_cast<unsigned>(fail_streak));
    holdFrontInReset();
    g_front_present = false;
    sf::internal::board::set_sensor_present(
        sf::internal::board::SensorId::FrontToF, false);
}

/// What TofTask keeps about the bottom sensor between cycles.
/// 底面センサについて TofTask が周期をまたいで保持するもの。
struct BottomState {
    bool     ranging = false;             ///< Initialised and ranging; polled only while true / 初期化済みで測距中。真の間だけポーリングする
    uint32_t last_fail_log_cycle = 0;     ///< Read-failure log throttle (pollSensor) / 読み取り失敗ログの抑制（pollSensor）
    uint32_t last_seen_update_us = 0;     ///< Last BSP freshness stamp seen: a change means a sample was published / 最後に見た BSP 鮮度の時刻印: 変化は発行を意味する
    uint32_t attempts = 0;                ///< Re-initialisation attempts since the sensor last delivered / センサが最後に出力してからの再初期化の試行回数
    sf::ToFReinitClock clock;             ///< Silence and attempt times for sf::mayReinitializeToF / sf::mayReinitializeToF 用の出力停止と試行の時間
};

/// Reset the bottom sensor through XSHUT, initialise it and start ranging. Presence is reported to the BSP
/// (R15) according to the result; a failed sensor is released so the next call can try again. The sensor
/// is configured with the same code at boot and at every re-initialisation.
/// XSHUT で底面センサをリセットし、初期化して測距を開始する。結果に応じて presence を BSP へ報告する (R15)。
/// 失敗したセンサは解放し、次の呼び出しでやり直せるようにする。起動時も再初期化でも同じコードで設定する。
static esp_err_t bringUpBottom()
{
    g_tof_bottom.release();
    auto cfg = stampfly::VL53L3CXWrapper::Config::defaultBottom(sf::internal::board::i2c_bus());
    esp_err_t result = g_tof_bottom.init(cfg);
    if (result == ESP_OK) {
        result = g_tof_bottom.startRanging();
    }
    if (result != ESP_OK) {
        g_tof_bottom.release();
    }
    sf::internal::board::set_sensor_present(sf::internal::board::SensorId::BottomToF, result == ESP_OK);
    return result;
}

/// Note a sample of the bottom sensor, seen as a change of its BSP freshness stamp (pollSensor writes it
/// when it publishes), so the silence clock starts over.
/// 底面センサのサンプルを記録する。BSP の鮮度の時刻印の変化として見える（発行時に pollSensor が書く）ので、
/// 出力停止の時計を数え直す。
static void noteBottomSample(BottomState& bottom, uint32_t now_us)
{
    const uint32_t stamp = sf::internal::board::sensor_last_update_us(sf::internal::board::SensorId::BottomToF);
    if (stamp == bottom.last_seen_update_us) {
        return;
    }
    bottom.last_seen_update_us = stamp;
    bottom.clock.onSample(now_us);
    bottom.attempts = 0;
}

/// The facts mayReinitializeToF() decides on: what this task observed plus what Failsafe and the state machine
/// published (failsafe_status read raw: a stale or missing status never says "silent", so nothing is reset).
/// mayReinitializeToF() が判断に使う事実: 本タスクの観測と、Failsafe・状態機械が発行したもの
/// （failsafe_status は生で読む。古い・無い状態は「出力停止」と言わないので、何もリセットしない）。
static sf::ToFReinitFacts observeReinitFacts(const BottomState& bottom, uint32_t now_us)
{
    const sf::FailsafeStatus status = sf::failsafe_status.latest();
    sf::ToFReinitFacts facts{};
    facts.state             = static_cast<sf::FlightState>(sf::system_mode.latest().state);
    facts.no_sample_episode = status.tof_silent &&
                              status.tof_reason == static_cast<uint8_t>(sf::ToFSilenceReason::NoSample);
    facts.silent_us         = bottom.clock.silentUs(now_us);
    facts.since_attempt_us  = bottom.clock.sinceAttemptUs(now_us);
    return facts;
}

/// Judge the finished attempt: too slow counts as failed (the sensor goes back in reset), and report the result.
/// One line on success; a failure line on the first failure and then every kTofReinitFailLogEveryAttempts-th attempt.
/// 終わった試行を判定して結果を報告する。遅すぎれば失敗とする（センサはリセットに戻す）。
/// 成功は 1 行。失敗の行は最初の失敗と、その後 kTofReinitFailLogEveryAttempts 回目ごと。
static void reportReinitResult(BottomState& bottom, esp_err_t result, uint32_t elapsed_us)
{
    if (result == ESP_OK && elapsed_us > sf::limits::kTofReinitAttemptTimeoutUs) {
        result = ESP_ERR_TIMEOUT;
        g_tof_bottom.release();
        holdInReset(config::GPIO_TOF_XSHUT_BOTTOM);
        sf::internal::board::set_sensor_present(sf::internal::board::SensorId::BottomToF, false);
    }
    bottom.ranging = (result == ESP_OK);
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "VL53L3CX bottom re-init succeeded (attempt %u, %u ms)",
                 static_cast<unsigned>(bottom.attempts), static_cast<unsigned>(elapsed_us / 1000u));
    } else if ((bottom.attempts - 1u) % sf::limits::kTofReinitFailLogEveryAttempts == 0u) {
        ESP_LOGW(TAG, "VL53L3CX bottom re-init failed (attempt %u, %u ms): %s",
                 static_cast<unsigned>(bottom.attempts), static_cast<unsigned>(elapsed_us / 1000u),
                 esp_err_to_name(result));
    }
}

/// One re-initialisation attempt of the bottom sensor. Called only after mayReinitializeToF() said yes. Nothing
/// else runs in this task meanwhile, so no sample is published and the silence episode (hence the ARM refusal)
/// lasts for the whole attempt.
/// 底面センサの再初期化の試行 1 回。mayReinitializeToF() が「可」と答えた後でだけ呼ぶ。その間、本タスクは他の
/// ことをせず、サンプルは発行されないので、出力停止のエピソード（つまり ARM の拒否）は試行の全期間続く。
static void reinitBottom(BottomState& bottom, uint32_t now_us)
{
    ++bottom.attempts;
    ESP_LOGI(TAG, "VL53L3CX bottom re-init: attempt %u (no sample for %u ms)",
             static_cast<unsigned>(bottom.attempts), static_cast<unsigned>(bottom.clock.silentUs(now_us) / 1000u));
    disarmEdgeInterrupt(g_bottom_edges);   // EXPERIMENT: XSHUT pulses the line; no edge is counted while the part restarts / 実験用: XSHUT で線が動く。立ち上げ直しの間は立ち下がりを数えない
    const esp_err_t result = bringUpBottom();
    const uint32_t end_us = nowMicroseconds();
    reportReinitResult(bottom, result, end_us - now_us);
    bottom.clock.onAttemptEnd(end_us);
    if (bottom.ranging) {
        armEdgeInterrupt(g_bottom_edges, onBottomEdge);   // EXPERIMENT: counters restart from here / 実験用: ここから数え直す
    }
}

/// EXPERIMENT: the merge setting in force and the outcome of the last `tof merge` request, published for the CLI.
/// File-scope static, owned by this task. / 実験用: 有効な併合設定と、直近の `tof merge` 要求の結果。CLI 向けに発行する。ファイルスコープ static で本タスクが所有。
static sf::TofMergeStatus g_merge_status;

/// Publish g_merge_status with the result of the request just handled (handled_count says "a request was handled").
/// 処理した要求の結果とともに g_merge_status を発行する（handled_count が「要求を処理した」ことを示す）。
static void publishMergeResult(sf::TofMergeResult result)
{
    g_merge_status.last_result = static_cast<uint8_t>(result);
    ++g_merge_status.handled_count;
    g_merge_status.timestamp = nowMicroseconds();
    sf::tof_merge_status.publish(g_merge_status);
}

/// Publish the driver defaults at start, so `tof merge` can show them before any request.
/// 起動時にドライバの既定値を発行し、要求の前でも `tof merge` が表示できるようにする。
static void initMergeStatus()
{
    g_merge_status = sf::TofMergeStatus{};
    g_merge_status.bottom_max_frames = g_tof_bottom.mergeMaxFrames();         // read back from the wrappers, not assumed / 仮定せずラッパーから読み戻す
    g_merge_status.bottom_threshold  = g_tof_bottom.mergeResetThreshold();
    g_merge_status.front_max_frames  = g_tof_front.mergeMaxFrames();
    g_merge_status.front_threshold   = g_tof_front.mergeResetThreshold();
    g_merge_status.timestamp = nowMicroseconds();
    sf::tof_merge_status.publish(g_merge_status);
    ESP_LOGI(TAG, "tof merge at boot: bottom %s, front %s (max frames %u / %u; `tof merge <max>` changes it while disarmed)",
             g_merge_status.bottom_max_frames == 0 ? "OFF" : "ON", g_merge_status.front_max_frames == 0 ? "OFF" : "ON",
             static_cast<unsigned>(g_merge_status.bottom_max_frames), static_cast<unsigned>(g_merge_status.front_max_frames));
}

/// Set the merge tuning of one sensor (stop ranging, set, start again — inside the wrapper) and classify the outcome.
/// 1 つのセンサの併合の調整値を設定し（測距を止める → 設定 → 始め直す。ラッパーの中で）、結果を分類する。
static sf::TofMergeResult applyMerge(stampfly::VL53L3CXWrapper& sensor, const sf::TofMergeCommand& command)
{
    const esp_err_t err = sensor.setHistogramMerge(command.max_frames, command.threshold);
    if (err == ESP_OK) {
        return sf::TofMergeResult::Applied;
    }
    return (err == ESP_ERR_INVALID_STATE) ? sf::TofMergeResult::SensorNotRunning : sf::TofMergeResult::Failed;
}

/// Handle one `tof merge` request: refuse while armed (nothing is touched), otherwise apply it to the downward sensor and,
/// if asked and present, to the front one. A failed restart leaves the sensor silent; the usual re-initialisation (while
/// disarmed) then brings it back with the stored setting.
/// `tof merge` 要求を 1 件処理する: ARM 中は拒否（何も触らない）。そうでなければ下向きセンサに適用し、求められて
/// いて前方があれば前方にも適用する。再開に失敗したセンサは出力停止になるが、通常の再初期化（DISARM の間）が
/// 保持した設定で立ち上げ直す。
static void handleMergeRequest(BottomState& bottom, const sf::TofMergeCommand& command)
{
    const auto state = static_cast<sf::FlightState>(sf::system_mode.latest().state);
    if (!sf::tofMergeChangeAllowedInState(state)) {
        ESP_LOGW(TAG, "tof merge refused: the craft is armed (state %u)", static_cast<unsigned>(state));
        publishMergeResult(sf::TofMergeResult::RefusedArmed);
        return;
    }
    // EXPERIMENT: stopping and restarting the sensor moves its GPIO1; stop counting edges for the change and start again after it.
    // 実験用: センサの停止・再開で GPIO1 が動く。変更の間は立ち下がりを数えず、終わったらまた数える。
    const bool bottom_was_armed = g_bottom_edges.armed;   // only what was armed is armed again (a line switched off for a storm stays off) / 有効だったものだけ戻す（暴走で止めた線は止めたまま）
    const bool front_was_armed  = g_front_edges.armed;
    disarmEdgeInterrupt(g_bottom_edges);
    if (command.include_front) {
        disarmEdgeInterrupt(g_front_edges);
    }
    sf::TofMergeResult result = applyMerge(g_tof_bottom, command);
    g_merge_status.bottom_max_frames = g_tof_bottom.mergeMaxFrames();
    g_merge_status.bottom_threshold  = g_tof_bottom.mergeResetThreshold();
    if (result == sf::TofMergeResult::Failed) {
        bottom.ranging = false;   // the restart failed: stop polling, the silence logic re-initialises / 再開に失敗: ポーリングをやめ、出力停止の処理が再初期化する
    }
    if (command.include_front && g_front_present) {
        const sf::TofMergeResult front = applyMerge(g_tof_front, command);
        g_merge_status.front_max_frames = g_tof_front.mergeMaxFrames();
        g_merge_status.front_threshold  = g_tof_front.mergeResetThreshold();
        result = (front == sf::TofMergeResult::Failed) ? front : result;
    }
    if (bottom.ranging && bottom_was_armed) {
        armEdgeInterrupt(g_bottom_edges, onBottomEdge);
    }
    if (g_front_present && front_was_armed && command.include_front) {
        armEdgeInterrupt(g_front_edges, onFrontEdge);
    }
    ESP_LOGI(TAG, "tof merge: bottom max=%u threshold=%u (front %s) result=%u",
             static_cast<unsigned>(g_merge_status.bottom_max_frames), static_cast<unsigned>(g_merge_status.bottom_threshold),
             (command.include_front && g_front_present) ? "also" : "untouched", static_cast<unsigned>(result));
    publishMergeResult(result);
}

/// Handle every pending `tof merge` request (the queue holds at most 2).
/// 待っている `tof merge` 要求をすべて処理する（キューは最大 2 件）。
static void handleMergeRequests(BottomState& bottom)
{
    sf::TofMergeCommand command;
    while (sf::tof_merge_command.read(command)) {
        handleMergeRequest(bottom, command);
    }
}

/// Handle every pending `tof wait` request (the queue holds at most 2): refuse while armed (nothing is touched); `poll` always
/// applies; `irq` applies only while the bottom sensor is ranging with its interrupt armed. The result goes out on tof_irq_status.
/// 待っている `tof wait` 要求をすべて処理する（キューは最大 2 件）: ARM 中は拒否（何も触らない）。`poll` は常に適用。`irq` は
/// 下向きセンサが測距中で割り込みが有効なときだけ適用。結果は tof_irq_status で出る。
static void handleWaitRequests(const BottomState& bottom)
{
    sf::TofWaitCommand command;
    while (sf::tof_wait_command.read(command)) {
        const auto state = static_cast<sf::FlightState>(sf::system_mode.latest().state);
        sf::TofWaitResult result = sf::TofWaitResult::Applied;
        if (!sf::tofWaitChangeAllowedInState(state)) {
            ESP_LOGW(TAG, "tof wait refused: the craft is armed (state %u)", static_cast<unsigned>(state));
            result = sf::TofWaitResult::RefusedArmed;
        } else if (command.mode == static_cast<uint8_t>(sf::TofReadMode::Irq)) {
            if (bottom.ranging && g_bottom_edges.armed) {
                enterIrqMode();
            } else {
                result = sf::TofWaitResult::NoInterrupt;
            }
        } else {
            leaveIrqMode();
        }
        if (result == sf::TofWaitResult::Applied) {
            ESP_LOGI(TAG, "tof wait: read method = %s", (g_irq.mode == sf::TofReadMode::Irq) ? "irq" : "poll");
        }
        g_irq_status.last_result = static_cast<uint8_t>(result);
        ++g_irq_status.handled_count;
        publishIrqStatus();
    }
}

/// Poll the bottom sensor while it is ranging, note its samples, and re-initialise it when the policy allows. Returns what the
/// poll found (nothing found when the sensor is not ranging).
/// 底面センサが測距中ならポーリングし、サンプルを記録し、判断が許せば再初期化する。ポーリングが見たものを返す
/// （測距中でなければ何も見ていない）。
static PollResult serviceBottom(BottomState& bottom, uint32_t cycle_count, bool woke_by_irq)
{
    PollResult result;
    if (bottom.ranging) {
        result = pollSensor(g_tof_bottom, sf::sensor_tof, sf::internal::board::SensorId::BottomToF, "bottom",
                            cycle_count, bottom.last_fail_log_cycle, g_bottom_edges, woke_by_irq);
    }
    const uint32_t now_us = nowMicroseconds();
    noteBottomSample(bottom, now_us);
    if (sf::mayReinitializeToF(observeReinitFacts(bottom, now_us))) {
        reinitBottom(bottom, now_us);
    }
    return result;
}

/// One pass of the interrupt read method: the wait is over (`woke` = the handler woke the task, otherwise it timed out), and
/// the bottom sensor has been read by serviceBottom() in the old way if there was no edge. Judge the pass for the give-up
/// rules. Returns true when the wake-up was noise (no data, or too many edges), so the caller can skip the rest of the pass.
/// 割り込みの読み方の 1 周: 待ちは終わった（`woke` = ハンドラが起こした、でなければ時間切れ）。立ち下がりが無ければ
/// serviceBottom() が現状の読み方で読んだ。その周を諦めの規則に照らして判断する。起床が雑音（データ無し、または立ち下がり過多）
/// なら true を返し、呼び出し側はその周の残りを省ける。
static bool judgeIrqPass(bool woke, const PollResult& result)
{
    if (!woke) {
        return false;
    }
    ++g_irq_status.irq_wakes;
    const bool clean = result.io_ok && result.data_ready;
    const bool noisy = !clean || result.edges > sf::kTofIrqEdgesPerSampleLimit;
    if (noisy) {
        ++g_irq_status.noisy_wakes;
    }
    applyVerdict(g_irq.monitor.onWake(clean, result.edges));
    return !clean;
}

void TofTask(void* /*pvParameters*/)
{
    ESP_LOGI(TAG, "TofTask started");

    // -------------------------------------------------------------------
    // Two-sensor bring-up. Both VL53L3CX parts power up at the same I2C address
    // 0x29, so they must never be awake together while one is being re-addressed:
    //   1. Hold FRONT in reset, then bring up BOTTOM (0x29 -> 0x30).
    //   2. Only then release FRONT (0x29 -> 0x31), as an optional sensor.
    // A bottom sensor that fails here is not the end: the loop below re-initialises it
    // while the craft is not armed (the front sensor stays in reset until the next boot).
    // 2 センサ起動手順。VL53L3CX は 2 個とも同じ I2C アドレス 0x29 で起動するため、
    // 片方の付け替え中にもう片方が起きていてはならない:
    //   1. 前方をリセット保持したまま底面を起動する（0x29 -> 0x30）。
    //   2. その後に前方を解除する（0x29 -> 0x31）。前方は任意センサ。
    // ここで底面が失敗しても終わりではない: 下のループが、ARM されていない間に再初期化する
    // （前方センサは次の起動までリセットのまま）。
    // -------------------------------------------------------------------
    holdFrontInReset();

    BottomState bottom;
    storeBootMergeSetting(g_tof_bottom);   // EXPERIMENT: merging off from the first measurement / 実験用: 最初の測距から併合なし
    storeBootMergeSetting(g_tof_front);    // (also when the front part is absent: the status then shows the real setting) / （前方が無くても。表示が実際の設定になる）
    const esp_err_t bring_up = bringUpBottom();
    bottom.clock.onBringUp(nowMicroseconds());
    bottom.ranging = (bring_up == ESP_OK);
    if (bottom.ranging) {
        ESP_LOGI(TAG, "VL53L3CX bottom ready (continuous ranging at ~30Hz)");
        // Bottom has left 0x29, so the optional front sensor can now be released safely.
        // 底面が 0x29 を離れたので、任意の前方センサを安全に解除できる。
        initFrontTof();
    } else {
        ESP_LOGE(TAG, "VL53L3CX bottom bring-up failed: %s - retried while the craft is not armed",
                 esp_err_to_name(bring_up));
    }

    initMergeStatus();   // EXPERIMENT / 実験用

    g_wake_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_relaxed);   // EXPERIMENT: the task the bottom edge wakes / 実験用: 下向きの立ち下がりが起こすタスク
    if (bottom.ranging) {
        armEdgeInterrupt(g_bottom_edges, onBottomEdge);   // EXPERIMENT: record edges from now on (read method stays poll) / 実験用: 以後の立ち下がりを記録（読み方は poll のまま）
    }
    g_irq_status.last_edge_wait_us = sf::kTofEdgeWaitUnknown;
    publishIrqStatus();

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t cycle_count = 1;
    uint32_t last_front_fail_log_cycle = 0;
    uint32_t front_fail_streak = 0;

    while (true) {
        handleMergeRequests(bottom);   // EXPERIMENT: `tof merge` requests / 実験用: `tof merge` 要求
        handleWaitRequests(bottom);    // EXPERIMENT: `tof wait` requests / 実験用: `tof wait` 要求

        // The interrupt read method waits here for the bottom edge instead of the 33 ms delay at the end of the loop; every other
        // case (poll mode, sensor not ranging, interrupt not armed) keeps the 33 ms period exactly as before.
        // 割り込みの読み方は、ループ末尾の 33 ms の遅延の代わりにここで下向きの立ち下がりを待つ。ほかのすべての場合
        // （poll、センサが測距中でない、割り込みが無効）は、33 ms の周期を従来どおりに保つ。
        const bool wait_irq = sf::tofWaitsOnInterrupt(g_irq.mode, bottom.ranging, g_bottom_edges.armed);
        bool woke = false;
        if (wait_irq) {
            woke = waitForBottomEdge();
            if (!woke) {
                ++g_irq_status.timeouts;
                applyVerdict(g_irq.monitor.onTimeout());   // this pass still reads the old way below / この周は下で従来の方法で読む
            }
        }

        // Bottom first, so its timing is unaffected by the front sensor's I2C traffic.
        // 底面を先に処理し、前方センサの I2C 通信が底面のタイミングに影響しないようにする。
        const PollResult bottom_result = serviceBottom(bottom, cycle_count, woke);
        const bool noise_wake = judgeIrqPass(woke, bottom_result);
        if (g_front_present && !noise_wake) {   // a noise wake-up must not make the front I2C and its failure streak run fast / 雑音の起床で前方の I2C と失敗の連続が速く進んではならない
            const PollResult front_result = pollSensor(g_tof_front, sf::sensor_tof_front,
                                                       sf::internal::board::SensorId::FrontToF,
                                                       "front", cycle_count,
                                                       last_front_fail_log_cycle,
                                                       g_front_edges, false);
            trackFrontFailure(front_result.io_ok, front_fail_streak);
        }
        checkEdgeStorm(g_bottom_edges, true);
        checkEdgeStorm(g_front_edges, false);
        if (bottom_result.sampled) {
            g_irq_status.last_edge_wait_us = bottom_result.edge_wait_us;
        }
        publishIrqStatus();

        if (!noise_wake) {
            ++cycle_count;   // the log throttles count real passes, not noise wake-ups / ログの抑制は雑音の起床でなく実際の周を数える
        }
        if (wait_irq) {
            last_wake = xTaskGetTickCount();   // so a return to polling starts a fresh 33 ms period, with no catch-up burst / 定周期へ戻ったとき新しい 33 ms の周期から始め、遅れを取り戻す連続実行を起こさない
        } else {
            vTaskDelayUntil(&last_wake, kPeriodTicks);
        }
    }
}
