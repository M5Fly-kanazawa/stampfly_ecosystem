/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file nvs_mock.hpp
 * @brief gMock stand-in for the ESP-IDF NVS C functions that CalibrationMgr calls
 *        CalibrationMgr が呼ぶ ESP-IDF の NVS の C 関数の代わりになる gMock のモック
 *        （呼び出しを記録し、戻り値を指定できる代替オブジェクト）
 *
 * The NVS API is a set of C functions, so there is nothing to derive from. The test program links nvs_seam.cpp
 * instead of the SILS in-memory shim (simulator/sils/compat/nvs_shim.cpp, which always succeeds): the seam defines
 * the C functions and forwards every call to the NvsMock that the test installed. The tests can then make a call
 * fail, return a chosen blob, and check how often the handle is opened and closed. No firmware source is changed.
 * NVS の API は C の関数の集まりなので、派生元が無い。試験プログラムは SILS のインメモリのシム
 * （simulator/sils/compat/nvs_shim.cpp。常に成功する）の代わりに nvs_seam.cpp をリンクする。差し替え用のその .cpp が
 * C の関数を定義し、すべての呼び出しを試験が登録した NvsMock に渡す。これで、呼び出しをわざと失敗させ、選んだ blob を
 * 返し、ハンドルを何回開き何回閉じたかを調べられる。ファームのソースは変えない。
 *
 * Only the functions that calibration.cpp links are defined (open, get/set blob, commit, close); a new call shows up
 * as a link error, which is the signal to add it here.
 * calibration.cpp がリンクする関数（open、get/set blob、commit、close）だけを定義する。新しい呼び出しはリンクエラー
 * として現れるので、そのときここに足す。
 *
 * @design hardware_init.md §6 — HAL connection rules                       [OK]
 * @design coding_and_education.md §2 — Bilingual comments                 [OK]
 */

#pragma once

#include <gmock/gmock.h>

#include <cstddef>

#include "esp_err.h"
#include "nvs.h"

namespace sf {
namespace test {

/// The NVS calls CalibrationMgr makes. get_blob receives the caller's buffer and its capacity (*length) and the
/// mock writes the blob and the stored length through them, as the real function does.
/// CalibrationMgr が行う NVS の呼び出し。get_blob は呼び出し側のバッファとその容量（*length）を受け取り、モックが
/// 実物と同じくそこへ blob と保存されている長さを書く。
class NvsMock {
public:
    MOCK_METHOD(esp_err_t, open, (const char* name, nvs_open_mode_t mode, nvs_handle_t* out_handle));
    MOCK_METHOD(esp_err_t, getBlob, (nvs_handle_t handle, const char* key, void* out_value, size_t* length));
    MOCK_METHOD(esp_err_t, setBlob, (nvs_handle_t handle, const char* key, const void* value, size_t length));
    MOCK_METHOD(esp_err_t, commit, (nvs_handle_t handle));
    MOCK_METHOD(void, close, (nvs_handle_t handle));
};

/// Point the seam at `mock` (nullptr removes it). A call that reaches the seam with no mock installed fails the test.
/// 差し替え用の .cpp の渡し先を `mock` にする（nullptr で外す）。モックが無いときに届いた呼び出しは試験を失敗にする。
void installNvsMock(NvsMock* mock);

/// Installs a mock for the lifetime of this object.
/// このオブジェクトが存在する間だけモックを登録する。
class ScopedNvsMock {
public:
    explicit ScopedNvsMock(NvsMock& mock) { installNvsMock(&mock); }
    ~ScopedNvsMock() { installNvsMock(nullptr); }
    ScopedNvsMock(const ScopedNvsMock&) = delete;
    ScopedNvsMock& operator=(const ScopedNvsMock&) = delete;
};

}  // namespace test
}  // namespace sf
