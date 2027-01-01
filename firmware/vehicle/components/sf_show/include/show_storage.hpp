/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_storage.hpp
 * @brief The flash partition that keeps one show file / 演技ファイルを 1 つ保存するフラッシュの区画
 *
 * The file is written straight to flash as it arrives and read through the memory map, so it never needs a RAM buffer.
 * Starting a new file destroys the old one. Write only while disarmed: a flash write stops the code of both cores that
 * runs from flash.
 * ファイルは届いた順に直接フラッシュへ書き、メモリに割り付けて読むので、RAM のバッファは要らない。新しいファイルを
 * 書き始めると、前のファイルは消える。書くのは DISARM 中だけにする: フラッシュに書いている間は、フラッシュ上のコードが
 * 両方のコアで止まる。
 *
 * @design detailed_design.md §8 — partition table: "show"   [OK]
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_partition.h"

namespace sf::show {

class ShowStorage {
public:
    /// Find the partition and map it. Returns false when this craft has no such partition (old partition table).
    /// 区画を見つけて割り付ける。区画が無い機体（古いパーティション表）では false。
    bool init();

    /// Mapped contents, nullptr before a successful init(). / 割り付けた中身。init() が成功するまで nullptr。
    const uint8_t* data() const { return data_; }
    size_t capacity() const { return data_ != nullptr ? partition_->size : 0u; }

    /// Erase enough room for a file of `size` bytes. / `size` バイトのファイルの分を消去する。
    bool erase(size_t size);

    /// Write into the erased room. / 消去した範囲に書く。
    bool write(size_t offset, const uint8_t* bytes, size_t size);

private:
    const esp_partition_t* partition_ = nullptr;
    const uint8_t* data_ = nullptr;
};

}  // namespace sf::show
