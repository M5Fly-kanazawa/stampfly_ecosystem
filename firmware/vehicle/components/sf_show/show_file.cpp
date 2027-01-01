/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_file.cpp
 * @brief Checks and interpolation of a show file / 演技ファイルの検査と補間
 *
 * @design detailed_design.md §9 — show flight: a file that breaks a rule is never flown   [OK]
 */

#include "show_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sf::show {

using stampfly::show::Keyframe;
using stampfly::show::LightEvent;
using stampfly::show::LightFade;
using stampfly::show::ShowFileHeader;

namespace {

constexpr float kMetersPerMillimeter = 1.0e-3f;
constexpr float kSecondsPerMillisecond = 1.0e-3f;
constexpr float kStartHeightToleranceM = 1.0e-3f;   // the resolution of the file / ファイルの分解能
constexpr float kCeilingToleranceM = 1.0e-3f;       // rounding of the keyframes, not a margin / キーフレームの丸めの分。余裕ではない
// Points checked inside each interval: the height between two keyframes can exceed both. At 0.5 s between keyframes this
// is one point every 50 ms.
// 各区間の中で調べる点の数: 2 つのキーフレームの間の高さは、どちらよりも高くなりうる。間隔 0.5 s なら 50 ms ごと。
constexpr int kHeightSamplesPerInterval = 10;

/// Value, slope and curvature of one axis. / 1 軸の値・傾き・曲がり。
struct AxisPoint {
    float position;
    float velocity;
    float acceleration;
};

/// Quintic that matches position, velocity and acceleration of both keyframes. `fraction` is 0..1, `duration` in seconds.
/// 両方のキーフレームの位置・速度・加速度に一致する 5 次多項式。`fraction` は 0〜1、`duration` は秒。
AxisPoint interpolateAxis(const Keyframe& from, const Keyframe& to, int axis, float fraction, float duration)
{
    const float duration_squared = duration * duration;
    const float p0 = from.position_mm[axis];
    const float v0 = from.velocity_mmps[axis] * duration;
    const float v1 = to.velocity_mmps[axis] * duration;
    const float a0 = from.acceleration_mmps2[axis] * duration_squared;
    const float a1 = to.acceleration_mmps2[axis] * duration_squared;
    const float distance = to.position_mm[axis] - p0;

    const float c3 =  10.0f * distance - 6.0f * v0 - 4.0f * v1 - 1.5f * a0 + 0.5f * a1;
    const float c4 = -15.0f * distance + 8.0f * v0 + 7.0f * v1 + 1.5f * a0 - a1;
    const float c5 =   6.0f * distance - 3.0f * v0 - 3.0f * v1 - 0.5f * a0 + 0.5f * a1;
    const float u = fraction;

    AxisPoint point{};
    point.position = p0 + u * (v0 + u * (0.5f * a0 + u * (c3 + u * (c4 + u * c5))));
    point.velocity = (v0 + u * (a0 + u * (3.0f * c3 + u * (4.0f * c4 + u * 5.0f * c5)))) / duration;
    point.acceleration = (a0 + u * (6.0f * c3 + u * (12.0f * c4 + u * 20.0f * c5))) / duration_squared;
    point.position     *= kMetersPerMillimeter;
    point.velocity     *= kMetersPerMillimeter;
    point.acceleration *= kMetersPerMillimeter;
    return point;
}

bool isAtRest(const Keyframe& keyframe)
{
    for (int axis = 0; axis < 3; ++axis) {
        if (keyframe.velocity_mmps[axis] != 0 || keyframe.acceleration_mmps2[axis] != 0) {
            return false;
        }
    }
    return true;
}

bool isKnownVersion(const ShowFileHeader& header)
{
    // While the major version is 0 (draft), minor versions are not compatible either.
    // major が 0（初稿）の間は、minor が違っても互換とみなさない。
    return header.version_major == stampfly::show::kShowFileVersionMajor &&
           header.version_minor == stampfly::show::kShowFileVersionMinor;
}

bool isConsistentLength(const ShowFileHeader& header, size_t available)
{
    if (header.header_size != sizeof(ShowFileHeader) || header.keyframe_size != sizeof(Keyframe) ||
        header.light_event_size != sizeof(LightEvent)) {
        return false;
    }
    const size_t expected = sizeof(ShowFileHeader) + header.keyframe_count * sizeof(Keyframe) +
                            header.light_event_count * sizeof(LightEvent);
    return header.file_size == expected && expected <= available;
}

/// CRC-32 of the whole file with the file_crc32 field read as 0. / file_crc32 の欄を 0 とした全体の CRC-32。
uint32_t fileChecksum(const uint8_t* data, size_t size)
{
    constexpr size_t kFieldOffset = offsetof(ShowFileHeader, file_crc32);
    constexpr uint8_t kZeros[sizeof(uint32_t)] = {};
    const size_t rest = kFieldOffset + sizeof(kZeros);
    uint32_t crc = crc32(0, data, kFieldOffset);
    crc = crc32(crc, kZeros, sizeof(kZeros));
    return crc32(crc, data + rest, size - rest);
}

}  // namespace

const char* fileErrorText(FileError error)
{
    switch (error) {
        case FileError::None:        return "ok";
        case FileError::NoFile:      return "no show file";
        case FileError::Version:     return "unsupported version";
        case FileError::Length:      return "wrong length";
        case FileError::Checksum:    return "crc mismatch";
        case FileError::Number:      return "bad show, role or keyframe numbers";
        case FileError::NotAtRest:   return "track must start and end at rest";
        case FileError::Light:       return "bad light events";
        case FileError::Heading:     return "unsupported heading";
        case FileError::StartHeight: return "track must start at the takeoff height";
        case FileError::TooHigh:     return "track above the altitude ceiling";
    }
    return "unknown error";
}

uint32_t crc32(uint32_t crc, const uint8_t* data, size_t size)
{
    constexpr uint32_t kReversedPolynomial = 0xEDB88320u;
    constexpr int kBitsPerByte = 8;
    crc = ~crc;
    for (size_t index = 0; index < size; ++index) {
        crc ^= data[index];
        for (int bit = 0; bit < kBitsPerByte; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? kReversedPolynomial : 0u);
        }
    }
    return ~crc;
}

FileError ShowFile::open(const uint8_t* data, size_t available, const CraftLimits& limits)
{
    data_ = nullptr;
    if (data == nullptr || available < sizeof(ShowFileHeader) ||
        std::memcmp(data, stampfly::show::kShowFileMagic, sizeof(stampfly::show::kShowFileMagic)) != 0) {
        return FileError::NoFile;
    }
    const auto& candidate = *reinterpret_cast<const ShowFileHeader*>(data);   // packed: no alignment needed / packed なので境界を問わない
    if (!isKnownVersion(candidate)) return FileError::Version;
    if (!isConsistentLength(candidate, available)) return FileError::Length;
    if (fileChecksum(data, candidate.file_size) != candidate.file_crc32) return FileError::Checksum;

    data_ = data;
    const FileError error = checkRules(limits);
    if (error != FileError::None) data_ = nullptr;
    return error;
}

const ShowFileHeader& ShowFile::header() const
{
    return *reinterpret_cast<const ShowFileHeader*>(data_);
}

const Keyframe& ShowFile::keyframe(uint32_t index) const
{
    return reinterpret_cast<const Keyframe*>(data_ + sizeof(ShowFileHeader))[index];
}

const LightEvent& ShowFile::lightEvent(uint32_t index) const
{
    const uint8_t* first = data_ + sizeof(ShowFileHeader) + header().keyframe_count * sizeof(Keyframe);
    return reinterpret_cast<const LightEvent*>(first)[index];
}

FileError ShowFile::checkRules(const CraftLimits& limits) const
{
    constexpr int kMinKeyframes = 2;
    const ShowFileHeader& info = header();
    if (info.show_id == 0 || info.role_id >= info.role_count || info.keyframe_interval_ms == 0 ||
        info.keyframe_count < kMinKeyframes) {
        return FileError::Number;
    }
    if (!isAtRest(keyframe(0)) || !isAtRest(keyframe(info.keyframe_count - 1u))) return FileError::NotAtRest;
    if (!lightsAreOrdered()) return FileError::Light;
    if (info.heading_cdeg != 0) return FileError::Heading;   // only "nose along room +X" / 「機首は部屋の +X」だけ
    const float start_height = keyframe(0).position_mm[2] * kMetersPerMillimeter;
    if (std::fabs(start_height - limits.takeoff_height_m) > kStartHeightToleranceM) return FileError::StartHeight;
    if (!staysBelow(limits.ceiling_m)) return FileError::TooHigh;
    return FileError::None;
}

bool ShowFile::lightsAreOrdered() const
{
    for (uint32_t index = 0; index < header().light_event_count; ++index) {
        if (lightEvent(index).fade > static_cast<uint8_t>(LightFade::LINEAR)) return false;
        if (index > 0 && lightEvent(index).time_ms <= lightEvent(index - 1).time_ms) return false;
    }
    return true;
}

bool ShowFile::staysBelow(float ceiling_m) const
{
    constexpr int kUp = 2;
    const float duration = header().keyframe_interval_ms * kSecondsPerMillisecond;
    for (uint32_t index = 0; index + 1u < header().keyframe_count; ++index) {
        for (int sample = 0; sample <= kHeightSamplesPerInterval; ++sample) {
            const float fraction = static_cast<float>(sample) / kHeightSamplesPerInterval;
            const float height = interpolateAxis(keyframe(index), keyframe(index + 1u), kUp, fraction, duration).position;
            if (height > ceiling_m + kCeilingToleranceM) return false;
        }
    }
    return true;
}

uint32_t ShowFile::trackEndMs() const
{
    return header().track_start_ms + header().keyframe_interval_ms * (header().keyframe_count - 1u);
}

TrackPoint ShowFile::pointAt(uint32_t show_time_ms) const
{
    const uint32_t interval_ms = header().keyframe_interval_ms;
    const uint32_t elapsed_ms = std::clamp(show_time_ms, trackStartMs(), trackEndMs()) - trackStartMs();
    const uint32_t index = std::min<uint32_t>(elapsed_ms / interval_ms, header().keyframe_count - 2u);
    const float fraction = static_cast<float>(elapsed_ms - index * interval_ms) / static_cast<float>(interval_ms);
    const float duration = static_cast<float>(interval_ms) * kSecondsPerMillisecond;

    TrackPoint point{};
    for (int axis = 0; axis < 3; ++axis) {
        const AxisPoint value = interpolateAxis(keyframe(index), keyframe(index + 1u), axis, fraction, duration);
        point.position[axis]     = value.position;
        point.velocity[axis]     = value.velocity;
        point.acceleration[axis] = value.acceleration;
    }
    return point;
}

}  // namespace sf::show
