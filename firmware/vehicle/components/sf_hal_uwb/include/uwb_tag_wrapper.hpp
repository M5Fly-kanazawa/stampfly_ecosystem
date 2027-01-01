/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file uwb_tag_wrapper.hpp
 * @brief UWB ranging tag: distances to the anchors and the position computed from them
 *        UWB 測距のタグ: アンカーまでの距離と、そこから計算した位置
 *
 * Wraps the vendored localizer (vendor/m5stamp_uwb_localizer): the QM33120W radio driver, the two-way
 * ranging with each anchor in turn, and the position solver. This header exposes none of the vendored
 * headers, so a user of it (and the host simulation, which replaces the implementation) needs only this file.
 *
 * 取り込んだ測位ライブラリ（vendor/m5stamp_uwb_localizer）を包む: 無線チップ QM33120W のドライバ、アンカー 1 台ずつ
 * との往復の測距、位置のソルバ。取り込んだヘッダはここから見せないので、使う側（と、実装を差し替えるホストの
 * シミュレーション）はこのファイルだけで足りる。
 *
 * @design hardware_init.md §6 — HAL connection rules: borrows the SPI bus (R2)   [OK]
 * @design docs/plans/uwb-positioning.md — §2: driver and task                   [OK]
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/spi_master.h"
#include "esp_err.h"

namespace stampfly {

/// Largest number of anchors one tag handles (the size of every per-anchor array here)
/// 1 台のタグが扱うアンカーの最大数（ここのアンカーごとの配列の大きさ）
inline constexpr size_t kUwbMaxAnchors = 8;

/// One anchor of the positioning system: its radio address and where it stands in the room
/// 測位システムのアンカー 1 台: 無線のアドレスと、部屋の中の位置
struct UwbAnchor {
    uint16_t address;          // radio short address / 無線のショートアドレス
    float    position_room[3]; // [m] x, y, z in the room frame (z up) / 部屋座標の x, y, z（z が上）
    float    antenna_delay_m;  // [m] subtracted from the measured distance / 測定した距離から引く長さ
};

/// Cumulative ranging count of one anchor since the tag was started
/// 1 台のアンカーとの測距の、起動からの累積回数
struct UwbAnchorCount {
    uint32_t attempts;   // cycles in which the anchor was polled / そのアンカーを呼んだ周の数
    uint32_t successes;  // cycles that gave a distance (retries included) / 距離が得られた周の数（再試行で得たものを含む）
};

/// Result of one ranging cycle over all anchors
/// 全アンカーを一巡した測距 1 回の結果
struct UwbCycle {
    float    horizontal_room[2];          // [m] x, y solved at the given height; valid only while `horizontal_valid` / 与えた高さで解いた x, y。`horizontal_valid` のときだけ有効
    float    horizontal_sigma_m;          // [m] standard deviation of horizontal_room reported by the solver / ソルバが出す horizontal_room の標準偏差
    float    position_room[3];            // [m] x, y, z for the record; valid only while `valid` / 記録用の x, y, z。`valid` のときだけ有効
    float    sigma_m;                     // [m] position standard deviation reported by the solver / ソルバが出す位置の標準偏差
    float    residual_m;                  // [m] RMS of the distance residuals / 距離の残差の二乗平均平方根
    float    distance_m[kUwbMaxAnchors];  // [m] as measured, antenna delay not removed; 0 = no answer / 測定値のまま（アンテナ遅延を引く前）。0 = 応答なし
    uint32_t timestamp_us;                // mean time of the successful rangings (start of the cycle when none) / 成功した測距の時刻の平均（1 つも無ければ周の開始時刻）
    uint32_t cycle_ms;                    // time spent ranging with all anchors / 全アンカーとの測距にかかった時間
    uint32_t solve_us;                    // time spent in the solver / ソルバにかかった時間
    uint8_t  horizontal_anchors;          // distances horizontal_room was solved from / horizontal_room を解くのに使った距離の数
    bool     horizontal_valid;            // the solver accepted horizontal_room / ソルバが horizontal_room を有効とした
    uint8_t  anchors_used;                // distances the solver used / ソルバが使った距離の数
    uint8_t  excluded_mask;               // bit i: distance of anchor i rejected as an outlier / ビット i: アンカー i の距離を外れ値として捨てた
    bool     valid;                       // the solver accepted the position / ソルバが位置を有効とした
    bool     ambiguous;                   // a mirror image of the position fits as well / 位置の鏡像も同じくらい合う
};

/// How the solver gets a position from the anchors that are configured
/// 設定されたアンカーから、ソルバがどう位置を出すか
enum class UwbSolveMode : uint8_t {
    DistancesOnly = 0,  // too few anchors for a position / アンカーが足りず、位置は出さない
    FixedHeight,        // x, y solved at the given height / 与えた高さで x, y を解く
    ThreeDimensional,   // x, y, z solved as well, for the record / x, y, z も解く（記録用）
};

/**
 * @brief UWB tag on the craft (one instance; used by one task only)
 *        機体に載せた UWB のタグ（インスタンスは 1 つ。1 つのタスクだけが使う）
 */
class UwbTagWrapper {
public:
    /// Connection of the module. The SPI bus itself is initialized by its owner (sf_board, R1).
    /// モジュールの接続。SPI バス自体は所有者（sf_board、R1）が初期化する。
    struct Config {
        spi_host_device_t spi_host;
        int      pin_mosi;
        int      pin_miso;
        int      pin_sck;
        int      pin_cs;
        int      pin_reset;     // open drain: driven low or released / オープンドレイン: 0 に引くか離すだけ
        int      pin_irq;
        int      pin_wakeup;
        uint32_t slow_clock_hz; // until the radio is configured / 無線の設定が終わるまで
        uint32_t fast_clock_hz; // afterwards / その後
    };

    UwbTagWrapper() = default;
    ~UwbTagWrapper();
    UwbTagWrapper(const UwbTagWrapper&) = delete;
    UwbTagWrapper& operator=(const UwbTagWrapper&) = delete;

    /// Find the radio chip and configure it. The interrupt is served on the core that calls this.
    /// 無線チップを探して設定する。割り込みは、これを呼んだコアで処理される。
    /// @return ESP_OK, ESP_ERR_NOT_FOUND (no module), ESP_ERR_NO_MEM or ESP_FAIL
    esp_err_t init(const Config& config);

    /// Register the anchors and choose how to solve. Call after init(), before measure().
    /// アンカーを登録し、解き方を決める。init() のあと、measure() の前に呼ぶ。
    /// @return ESP_OK, ESP_ERR_INVALID_STATE or ESP_ERR_INVALID_ARG
    esp_err_t setAnchors(const UwbAnchor* anchors, size_t count);

    /// Range with every anchor once and solve the position. Blocks for about 9 ms per anchor.
    /// 全アンカーと 1 回ずつ測距し、位置を解く。アンカー 1 台あたり約 9 ms 待つ。
    /// @param tag_height_m room height (z) of the tag now / 今のタグの部屋での高さ（z）
    /// @return false when the tag is not ready / タグの準備ができていなければ false
    bool measure(float tag_height_m, UwbCycle& cycle);

    UwbAnchorCount anchorCount(size_t index) const;
    UwbSolveMode solveMode() const;
    uint32_t deviceId() const;

private:
    struct Impl;             // keeps the vendored types out of this header / 取り込んだ型をこのヘッダに出さない
    Impl* impl_ = nullptr;
};

}  // namespace stampfly
