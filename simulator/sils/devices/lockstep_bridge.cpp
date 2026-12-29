/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file lockstep_bridge.cpp
 * @brief Lockstep link implementation — protocol and rationale in lockstep_bridge.hpp.
 *        仮想時計に同期するインターフェースの実装 — 書式と理由は lockstep_bridge.hpp を参照。
 */

#include "lockstep_bridge.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "plant.hpp"
#include "scenario_inject.hpp"   // sils::inject_rc (neutral sticks) / 中立スティック
#include "topics.hpp"
#include "virtual_board.hpp"     // sils_board_set_surface

extern "C" void sf_api_inject_line(const char* line);

namespace {

// Period of the front ToF (33 ms timing budget, vl53l3cx_wrapper.hpp).
// 前方 ToF の周期（測距時間 33 ms、vl53l3cx_wrapper.hpp）。
constexpr int64_t kPeriodUs = 33'000;
// The firmware expects a transmitter: keep sending neutral sticks at 50 Hz.
// ファームは送信機があることを前提にするので、中立スティックを 50 Hz で送り続ける。
constexpr int64_t kNeutralRcPeriodUs = 20'000;
constexpr size_t  kLineLength = 256;

std::FILE* g_out = nullptr;
std::FILE* g_in  = nullptr;
int64_t    g_next_exchange_us = 0;
int64_t    g_next_rc_us = 0;

void sendState(int64_t now_us, const sils::Plant& plant)
{
    const sils::Plant::Truth truth = plant.truth();
    const sf::StateEstimate estimate = sf::estimate_state.latest();
    const sf::SensorSnapshot sensors = sf::sensor_snapshot.latest();
    std::fprintf(g_out, "S %lld", static_cast<long long>(now_us));
    std::fprintf(g_out, " %.5f %.5f %.5f", truth.pos_ned.x, truth.pos_ned.y, truth.pos_ned.z);
    std::fprintf(g_out, " %.6f %.6f %.6f %.6f", truth.q_nb.w, truth.q_nb.x, truth.q_nb.y, truth.q_nb.z);
    for (float value : estimate.position) std::fprintf(g_out, " %.5f", value);
    for (float value : estimate.attitude) std::fprintf(g_out, " %.6f", value);
    for (float value : estimate.velocity) std::fprintf(g_out, " %.5f", value);
    std::fprintf(g_out, " %.4f %d %u %.3f", sensors.tof_distance, sensors.tof_valid ? 1 : 0,
                 static_cast<unsigned>(sf::system_mode.latest().state),
                 sf::sensor_power.latest().voltage);
    for (float duty : sf::actuator_motor.latest().duty) std::fprintf(g_out, " %.3f", duty);
    std::fputc('\n', g_out);
    std::fflush(g_out);
}

void applySurface(const char* arguments)
{
    float x_min, x_max, y_min, y_max, height;
    if (std::sscanf(arguments, "%f %f %f %f %f", &x_min, &x_max, &y_min, &y_max, &height) == 5) {
        sils_board_set_surface(1, x_min, x_max, y_min, y_max, height);
    } else {
        sils_board_set_surface(0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}

// Read reply lines until `go`. Returns true when the run must end.
// `go` まで返事の行を読む。実行を終えるべきとき true。
bool readReply()
{
    char line[kLineLength];
    while (std::fgets(line, sizeof(line), g_in) != nullptr) {
        line[std::strcspn(line, "\r\n")] = '\0';
        if (std::strcmp(line, "go") == 0) return false;
        if (std::strcmp(line, "quit") == 0) return true;
        if (std::strncmp(line, "api ", 4) == 0) {
            sf_api_inject_line(line + 4);
        } else if (std::strncmp(line, "surface ", 8) == 0) {
            applySurface(line + 8);
        } else {
            std::fprintf(stderr, "[bridge] unknown line '%s'\n", line);
        }
    }
    return true;   // the other side closed the pipe / 相手がパイプを閉じた
}

}  // namespace

void sils_lockstep_bridge_init()
{
    const char* out_path = std::getenv("SILS_EMU_BRIDGE_OUT");
    const char* in_path  = std::getenv("SILS_EMU_BRIDGE_IN");
    if (out_path == nullptr || in_path == nullptr) return;
    g_out = std::fopen(out_path, "w");
    g_in  = std::fopen(in_path, "r");
    if (g_out == nullptr || g_in == nullptr) {
        std::fprintf(stderr, "[bridge] cannot open %s / %s\n", out_path, in_path);
        std::exit(2);
    }
}

bool sils_lockstep_bridge_tick(int64_t now_us, const sils::Plant& plant)
{
    if (g_out == nullptr) return false;
    if (now_us >= g_next_rc_us) {
        g_next_rc_us = now_us + kNeutralRcPeriodUs;
        sils::inject_rc(sils::kAdcCentre, sils::kAdcCentre, sils::kAdcCentre, sils::kAdcCentre, 0);
    }
    if (now_us < g_next_exchange_us) return false;
    g_next_exchange_us += kPeriodUs;
    sendState(now_us, plant);
    return readReply();
}
