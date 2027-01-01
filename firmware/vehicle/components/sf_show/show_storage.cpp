/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_storage.cpp
 * @brief The flash partition that keeps one show file / 演技ファイルを 1 つ保存するフラッシュの区画
 *
 * @design detailed_design.md §8 — partition table: "show"   [OK]
 */

#include "show_storage.hpp"

#include "esp_log.h"

namespace sf::show {

namespace {
constexpr const char* TAG = "show_storage";
constexpr const char* kPartitionLabel = "show";   // partitions.csv
}  // namespace

bool ShowStorage::init()
{
    partition_ = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, kPartitionLabel);
    if (partition_ == nullptr) {
        ESP_LOGW(TAG, "No \"%s\" partition - show files cannot be stored", kPartitionLabel);
        return false;
    }
    const void* mapped = nullptr;
    esp_partition_mmap_handle_t handle = 0;   // never unmapped / 解除しない
    const esp_err_t error =
        esp_partition_mmap(partition_, 0, partition_->size, ESP_PARTITION_MMAP_DATA, &mapped, &handle);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "mmap failed: %s", esp_err_to_name(error));
        return false;
    }
    data_ = static_cast<const uint8_t*>(mapped);
    return true;
}

bool ShowStorage::erase(size_t size)
{
    if (size == 0 || size > capacity()) return false;
    const size_t sector = partition_->erase_size;
    const size_t rounded = (size + sector - 1u) / sector * sector;
    return esp_partition_erase_range(partition_, 0, rounded) == ESP_OK;
}

bool ShowStorage::write(size_t offset, const uint8_t* bytes, size_t size)
{
    if (offset > capacity() || size > capacity() - offset) return false;
    return esp_partition_write(partition_, offset, bytes, size) == ESP_OK;
}

}  // namespace sf::show
