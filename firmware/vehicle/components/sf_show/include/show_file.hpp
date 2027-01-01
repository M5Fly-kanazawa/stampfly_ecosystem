/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_file.hpp
 * @brief Show file (.sfshow): check it and compute the target at any show time
 *        演技ファイル（.sfshow）: 検査し、任意の演技時刻の目標を計算する
 *
 * ShowFile is a view: it keeps a pointer to the bytes (memory-mapped flash) and copies nothing, so a file costs no RAM.
 * The layout is in show_protocol.hpp; the meaning is summarised in docs/show_flight.md.
 * ShowFile は参照だけを持つ: バイト列（メモリに割り付けたフラッシュ）へのポインタを持ち、何も複製しないので RAM を使わない。
 * 並びは show_protocol.hpp、意味の要約は docs/show_flight.md。
 *
 * @design detailed_design.md §9 — show flight: a file that breaks a rule is never flown   [OK]
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "show_protocol.hpp"

namespace sf::show {

/// Why a file is refused. / ファイルを拒否した理由。
enum class FileError : uint8_t {
    None = 0,
    NoFile,        // no show file magic / 演技ファイルの印がない
    Version,       // another version of the format / 形式の版が違う
    Length,        // lengths do not agree / 長さが合わない
    Checksum,      // CRC-32 does not match / CRC-32 が合わない
    Number,        // show_id, role or keyframe interval is invalid / 演技・役の番号、キーフレームの間隔が不正
    NotAtRest,     // the track does not start and end at rest / 軌道が静止で始まり静止で終わらない
    Light,         // light events out of order or unknown / 灯火の順序か種類が不正
    Heading,       // a nose direction this craft cannot fly / 対応していない機首の向き
    StartHeight,   // keyframe 0 is not at the auto-takeoff height / 最初の点が自動離陸の高さでない
    TooHigh,       // above the altitude ceiling somewhere / どこかで高度の上限を超える
};

/// Short English text for a reply or a log. / 応答・ログ用の短い英文。
const char* fileErrorText(FileError error);

/// Target at one show time, room frame (x = nose direction at the start, y = left, z = up from the floor).
/// ある演技時刻の目標。部屋座標（x = 開始時の機首の向き、y = 左、z = 床から上）。
struct TrackPoint {
    float position[3];       // [m]
    float velocity[3];       // [m/s]
    float acceleration[3];   // [m/s^2]
};

/// Limits of the craft that a file is checked against. / ファイルと照らし合わせる機体側の値。
struct CraftLimits {
    float ceiling_m;          // altitude ceiling [m] / 高度の上限
    float takeoff_height_m;   // auto-takeoff height [m] / 自動離陸の高さ
};

class ShowFile {
public:
    /// Check the file at the start of `data` (`available` bytes may be read) and, when it is good, refer to it.
    /// `data` の先頭にあるファイルを検査し（`available` バイトまで読んでよい）、合格なら参照する。
    FileError open(const uint8_t* data, size_t available, const CraftLimits& limits);

    bool isOpen() const { return data_ != nullptr; }

    /// Header of the open file. / 開いているファイルのヘッダ。
    const stampfly::show::ShowFileHeader& header() const;

    uint32_t trackStartMs() const { return header().track_start_ms; }
    uint32_t trackEndMs() const;

    /// Target at a show time. Before the track it is keyframe 0, after it the last keyframe, both at rest.
    /// 演技時刻の目標。軌道の前は最初のキーフレーム、後は最後のキーフレームで、どちらも静止。
    TrackPoint pointAt(uint32_t show_time_ms) const;

private:
    const stampfly::show::Keyframe& keyframe(uint32_t index) const;
    const stampfly::show::LightEvent& lightEvent(uint32_t index) const;
    FileError checkRules(const CraftLimits& limits) const;
    bool staysBelow(float ceiling_m) const;
    bool lightsAreOrdered() const;

    const uint8_t* data_ = nullptr;
};

/// CRC-32 of zlib and Ethernet, continued from `crc` (0 to start). / zlib・Ethernet と同じ CRC-32。`crc` から続ける（最初は 0）。
uint32_t crc32(uint32_t crc, const uint8_t* data, size_t size);

}  // namespace sf::show
