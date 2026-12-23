/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file nvs_seam.cpp
 * @brief Test definitions of the NVS C functions that forward every call to the installed NvsMock
 *        NVS の C 関数の試験用の定義。すべての呼び出しを登録された NvsMock に渡す
 *
 * Linked instead of simulator/sils/compat/nvs_shim.cpp (never both: the symbols would be defined twice). The
 * declarations come from the SILS nvs.h. Without an installed mock a call fails the test and returns ESP_FAIL.
 * simulator/sils/compat/nvs_shim.cpp の代わりにリンクする（両方は不可。シンボルが二重定義になる）。宣言は SILS の
 * nvs.h から取る。モックが無いときの呼び出しは試験を失敗にし、ESP_FAIL を返す。
 *
 * @design hardware_init.md §6 — HAL connection rules                       [OK]
 * @design coding_and_education.md §2 — Bilingual comments                 [OK]
 */

#include "nvs_mock.hpp"

#include <gtest/gtest.h>

namespace {

// The mock the seam forwards to; nullptr outside a test that installed one.
// 差し替え用の .cpp の渡し先。登録した試験の外では nullptr。
sf::test::NvsMock* g_nvs_mock = nullptr;

// The installed mock, or nullptr after recording a test failure.
// 登録されたモック。無ければ試験の失敗を記録して nullptr を返す。
sf::test::NvsMock* installedMock()
{
    if (g_nvs_mock == nullptr) {
        ADD_FAILURE() << "an NVS function was called with no NvsMock installed";
    }
    return g_nvs_mock;
}

}  // namespace

namespace sf {
namespace test {

void installNvsMock(NvsMock* mock)
{
    g_nvs_mock = mock;
}

}  // namespace test
}  // namespace sf

extern "C" {

esp_err_t nvs_open(const char* name, nvs_open_mode_t open_mode, nvs_handle_t* out_handle)
{
    sf::test::NvsMock* mock = installedMock();
    return (mock != nullptr) ? mock->open(name, open_mode, out_handle) : ESP_FAIL;
}

esp_err_t nvs_get_blob(nvs_handle_t handle, const char* key, void* out_value, size_t* length)
{
    sf::test::NvsMock* mock = installedMock();
    return (mock != nullptr) ? mock->getBlob(handle, key, out_value, length) : ESP_FAIL;
}

esp_err_t nvs_set_blob(nvs_handle_t handle, const char* key, const void* value, size_t length)
{
    sf::test::NvsMock* mock = installedMock();
    return (mock != nullptr) ? mock->setBlob(handle, key, value, length) : ESP_FAIL;
}

esp_err_t nvs_commit(nvs_handle_t handle)
{
    sf::test::NvsMock* mock = installedMock();
    return (mock != nullptr) ? mock->commit(handle) : ESP_FAIL;
}

void nvs_close(nvs_handle_t handle)
{
    sf::test::NvsMock* mock = installedMock();
    if (mock != nullptr) {
        mock->close(handle);
    }
}

}  // extern "C"
