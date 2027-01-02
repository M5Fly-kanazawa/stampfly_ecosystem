/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file api_show.cpp
 * @brief `show ...` lines of the network API that do not fly / ネットワーク API の `show ...` の行のうち、飛行しないもの
 *
 * A file is sent as text lines, 20 bytes in hexadecimal per line, so that it goes through the same path (and the same
 * SILS injection) as every other command. Each line is answered, and a line may be sent again when its answer is lost.
 * ファイルは 1 行 20 バイトの 16 進の文字で送る。ほかのコマンドと同じ経路（と同じ SILS の注入）を通すためである。各行に
 * 応答し、応答が失われたときは同じ行をもう一度送ってよい。
 *
 *   show begin <size>            erase room for the file / ファイルの分を消去する
 *   show data <offset> <hex>     write at the offset / その位置に書く
 *   show commit                  check the stored file / 保存したファイルを検査する
 *
 * @subscriber show_status
 * @design detailed_design.md §9 — show flight, upload   [OK]
 */

#include "api_show.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "flight_limits.hpp"
#include "show_file.hpp"
#include "show_storage.hpp"
#include "topics.hpp"

namespace api_show {

namespace {

constexpr size_t kChunkBytes = 20;   // "show data 65535 " + 40 digits fits the 63-character command line / 63 文字のコマンド行に収まる

sf::show::ShowStorage g_storage;
size_t g_upload_size = 0;   // size given by `show begin`, 0 = no upload / `show begin` の大きさ。0 = 転送中でない

sf::show::FileError openStored(sf::show::ShowFile& file)
{
    const sf::show::CraftLimits limits{sf::limits::kAltitudeCeilingM, sf::limits::kAutoTakeoffTargetAltitudeM};
    return file.open(g_storage.data(), g_storage.capacity(), limits);
}

int hexDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/// Decode a hexadecimal string. Returns the number of bytes, 0 when it is not valid or does not fit.
/// 16 進の文字列を読む。バイト数を返し、不正か入りきらなければ 0。
size_t parseHex(const char* text, uint8_t* bytes, size_t capacity)
{
    const size_t digits = std::strlen(text);
    if (digits % 2 != 0 || digits / 2 > capacity) return 0;
    for (size_t index = 0; index < digits / 2; ++index) {
        const int high = hexDigit(text[2 * index]);
        const int low  = hexDigit(text[2 * index + 1]);
        if (high < 0 || low < 0) return 0;
        bytes[index] = static_cast<uint8_t>(high * 16 + low);
    }
    return digits / 2;
}

const char* beginUpload(unsigned long size)
{
    if (g_storage.capacity() == 0) return "error no show partition - flash the whole firmware";
    if (size == 0 || size > g_storage.capacity()) return "error out of range";
    g_upload_size = 0;
    if (!g_storage.erase(size)) return "error flash erase failed";
    g_upload_size = size;
    return "ok";
}

const char* writeChunk(unsigned long offset, const char* hex)
{
    uint8_t bytes[kChunkBytes];
    const size_t size = parseHex(hex, bytes, sizeof(bytes));
    if (g_upload_size == 0) return "error send show begin first";
    if (size == 0) return "error bad data";
    if (offset > g_upload_size || size > g_upload_size - offset) return "error out of range";
    // Writing the same bytes twice is harmless (flash bits only go from 1 to 0). / 同じバイトを 2 回書いても害はない（フラッシュのビットは 1 から 0 にしかならない）。
    return g_storage.write(offset, bytes, size) ? "ok" : "error flash write failed";
}

void describeStored(char* answer, size_t answer_size)
{
    sf::show::ShowFile file;
    const sf::show::FileError error = openStored(file);
    if (error != sf::show::FileError::None) {
        std::snprintf(answer, answer_size, "error show file: %s", sf::show::fileErrorText(error));
        return;
    }
    const auto& header = file.header();
    std::snprintf(answer, answer_size, "ok show:%08lx;role:%u/%u;crc:%08lx;start:%lu;end:%lu;",
                  static_cast<unsigned long>(header.show_id), static_cast<unsigned>(header.role_id),
                  static_cast<unsigned>(header.role_count), static_cast<unsigned long>(header.file_crc32),
                  static_cast<unsigned long>(file.trackStartMs()), static_cast<unsigned long>(file.trackEndMs()));
}

void describeResult(char* answer, size_t answer_size)
{
    const sf::ShowStatus status = sf::show_status.latest();
    std::snprintf(answer, answer_size, "ok state:%s;result:%s;time:%lu;rms:%.3f;max:%.3f;",
                  sf::showStateText(static_cast<sf::ShowState>(status.state)),
                  sf::showResultText(static_cast<sf::ShowResult>(status.result)),
                  static_cast<unsigned long>(status.show_time_ms), static_cast<double>(status.error_rms_m),
                  static_cast<double>(status.error_max_m));
}

}  // namespace

void init()
{
    g_storage.init();
}

const char* storedFileProblem()
{
    sf::show::ShowFile file;
    const sf::show::FileError error = openStored(file);
    return error == sf::show::FileError::None ? nullptr : sf::show::fileErrorText(error);
}

bool handleLine(const char* line, bool may_write, char* answer, size_t answer_size)
{
    unsigned long number = 0;
    char hex[2 * kChunkBytes + 2] = {};   // one digit more than allowed, so that a longer line is refused / 許す長さより 1 文字多く読み、長すぎる行を拒否する
    const char* result = nullptr;
    const bool is_commit = std::strcmp(line, "show commit") == 0;
    const bool is_begin  = std::sscanf(line, "show begin %lu", &number) == 1;
    const bool is_data   = std::sscanf(line, "show data %lu %41s", &number, hex) == 2;

    if (std::strcmp(line, "show?") == 0) {
        describeStored(answer, answer_size);
        return true;
    }
    if (std::strcmp(line, "show result?") == 0) {
        describeResult(answer, answer_size);
        return true;
    }
    if (!is_commit && !is_begin && !is_data) return false;
    if (!may_write) {
        result = "error disarm first";
    } else if (is_commit) {
        g_upload_size = 0;
        describeStored(answer, answer_size);
        return true;
    } else {
        result = is_begin ? beginUpload(number) : writeChunk(number, hex);
    }
    std::snprintf(answer, answer_size, "%s", result);
    return true;
}

}  // namespace api_show
