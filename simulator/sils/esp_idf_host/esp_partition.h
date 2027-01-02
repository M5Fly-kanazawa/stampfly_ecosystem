/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 * Part of StampFly Ecosystem (SILS host bench — ESP-IDF host platform).
 */

/**
 * @file esp_partition.h
 * @brief Host stand-in for ESP-IDF's partition API: one data partition, "show", in memory
 *        ESP-IDF のパーティション API のホスト用の代用: データ区画 "show" を 1 つだけメモリに持つ
 *
 * It behaves like NOR flash: an erase sets every bit to 1, a write can only clear bits. A write into bytes that were not
 * erased therefore gives wrong contents here as it does on the craft. The contents do not survive the process.
 * NOR フラッシュと同じに振る舞う: 消去は全ビットを 1 にし、書き込みはビットを 0 にすることしかできない。消去していない
 * バイトへ書くと、機体と同じくここでも中身が壊れる。中身はプロセスが終わると消える。
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"

typedef enum { ESP_PARTITION_TYPE_APP = 0x00, ESP_PARTITION_TYPE_DATA = 0x01 } esp_partition_type_t;
typedef enum { ESP_PARTITION_SUBTYPE_ANY = 0xff } esp_partition_subtype_t;
typedef enum { ESP_PARTITION_MMAP_DATA, ESP_PARTITION_MMAP_INST } esp_partition_mmap_memory_t;
typedef uint32_t esp_partition_mmap_handle_t;

typedef struct {
    uint32_t size;
    uint32_t erase_size;
    char     label[17];
} esp_partition_t;

inline constexpr uint32_t kHostShowPartitionSize = 0x10000;   // firmware/vehicle/partitions.csv
inline constexpr uint32_t kHostFlashSectorSize   = 0x1000;

inline uint8_t* hostShowPartitionBytes()
{
    static uint8_t* bytes = [] {
        static uint8_t storage[kHostShowPartitionSize];
        memset(storage, 0xff, sizeof(storage));
        return storage;
    }();
    return bytes;
}

inline const esp_partition_t* esp_partition_find_first(esp_partition_type_t type, esp_partition_subtype_t,
                                                       const char* label)
{
    static const esp_partition_t partition = {kHostShowPartitionSize, kHostFlashSectorSize, "show"};
    const bool found = type == ESP_PARTITION_TYPE_DATA && label != nullptr && strcmp(label, partition.label) == 0;
    return found ? &partition : nullptr;
}

inline esp_err_t esp_partition_mmap(const esp_partition_t*, size_t offset, size_t, esp_partition_mmap_memory_t,
                                    const void** out_pointer, esp_partition_mmap_handle_t* out_handle)
{
    *out_pointer = hostShowPartitionBytes() + offset;
    *out_handle  = 1;
    return ESP_OK;
}

inline esp_err_t esp_partition_erase_range(const esp_partition_t* partition, size_t offset, size_t size)
{
    if (offset % partition->erase_size != 0 || size % partition->erase_size != 0) return ESP_ERR_INVALID_ARG;
    if (offset > partition->size || size > partition->size - offset) return ESP_ERR_INVALID_SIZE;
    memset(hostShowPartitionBytes() + offset, 0xff, size);
    return ESP_OK;
}

inline esp_err_t esp_partition_write(const esp_partition_t* partition, size_t offset, const void* source, size_t size)
{
    if (offset > partition->size || size > partition->size - offset) return ESP_ERR_INVALID_SIZE;
    const uint8_t* bytes = static_cast<const uint8_t*>(source);
    for (size_t index = 0; index < size; ++index) {
        hostShowPartitionBytes()[offset + index] &= bytes[index];
    }
    return ESP_OK;
}
