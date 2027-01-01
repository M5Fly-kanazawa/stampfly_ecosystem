/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file show_task.cpp
 * @brief Flies the stored show file (50 Hz) / 保存した演技ファイルを飛ばす（50 Hz）
 *
 * Waits for a request from ApiTask, then runs ShowRunner: it requests the takeoff, publishes the moving target of the
 * track and requests the landing at the end. Idle, it does nothing.
 * ApiTask の要求を待ち、ShowRunner を進める: 離陸を要求し、軌道の動く目標を発行し、最後に着陸を要求する。要求が無ければ
 * 何もしない。
 *
 * The file is read from the memory-mapped flash. ApiTask writes it only while the craft is disarmed and no show runs, so
 * the two never use it at the same time.
 * ファイルはメモリに割り付けたフラッシュから読む。ApiTask が書くのは DISARM 中で演技をしていないときだけなので、同時に
 * 使うことはない。
 *
 * @publisher  api_command (Takeoff, Land), command_target (trajectory), show_status
 * @subscriber show_command, system_mode, estimate_state, controller_status
 *
 * @design architecture.md §6 — ShowTask: core 0                              [OK]
 * @design detailed_design.md §8 — ShowTask: priority, stack                  [OK]
 * @design detailed_design.md §9 — show flight                                [OK]
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "config.hpp"
#include "flight_limits.hpp"
#include "sf_math.hpp"
#include "show_file.hpp"
#include "show_runner.hpp"
#include "show_storage.hpp"
#include "tasks.hpp"
#include "topics.hpp"

namespace {

constexpr const char* TAG = "ShowTask";

// Task-local objects, no extern (R3). / タスクローカルの実体。extern しない（R3）。
sf::show::ShowStorage g_storage;
sf::show::ShowRunner  g_runner;

sf::show::RunnerInput readInput()
{
    const sf::StateEstimate    estimate   = sf::estimate_state.latest();
    const sf::ControllerStatus controller = sf::controller_status.latest();
    const sf::math::Quat attitude(estimate.attitude[0], estimate.attitude[1], estimate.attitude[2], estimate.attitude[3]);

    sf::show::RunnerInput input{};
    input.now_us             = esp_timer_get_time();
    input.flight_state       = static_cast<sf::FlightState>(sf::system_mode.latest().state);
    input.position_ned[0]    = estimate.position[0];
    input.position_ned[1]    = estimate.position[1];
    input.yaw                = attitude.to_euler().z;
    input.hold_ned[0]        = controller.position_hold_ned[0];
    input.hold_ned[1]        = controller.position_hold_ned[1];
    input.hold_valid         = controller.position_hold_valid;
    input.trajectory_session = controller.trajectory_session;
    return input;
}

void requestVerb(sf::ApiCmd verb)
{
    sf::api_command.publish({static_cast<uint8_t>(verb), static_cast<uint8_t>(sf::FlightMode::POS_HOLD),
                             static_cast<uint32_t>(esp_timer_get_time()), 0});
}

void carryOut(const sf::show::RunnerOutput& output)
{
    if (output.request_takeoff) requestVerb(sf::ApiCmd::Takeoff);
    if (output.has_target) sf::command_target.publish(output.target);
    if (output.request_land) requestVerb(sf::ApiCmd::Land);
}

/// Open the stored file again (it may have been replaced since the last show) and start it.
/// 保存したファイルを開き直して（前の演技の後に入れ替わっていることがある）始める。
void startShow()
{
    const sf::show::CraftLimits limits{sf::limits::kAltitudeCeilingM, sf::limits::kAutoTakeoffTargetAltitudeM};
    sf::show::ShowFile file;
    const sf::show::FileError error = file.open(g_storage.data(), g_storage.capacity(), limits);
    if (error != sf::show::FileError::None) {
        ESP_LOGW(TAG, "Show not started: %s", sf::show::fileErrorText(error));
        g_runner.refuse();
        return;
    }
    ESP_LOGI(TAG, "Show %08lx role %u started", static_cast<unsigned long>(file.header().show_id),
             static_cast<unsigned>(file.header().role_id));
    carryOut(g_runner.start(file, readInput()));
}

void publishStatus(uint32_t sequence)
{
    sf::ShowStatus status{};
    g_runner.fillStatus(status);
    status.sequence  = sequence;
    status.timestamp = static_cast<uint32_t>(esp_timer_get_time());
    sf::show_status.publish(status);
}

}  // namespace

void ShowTask(void* /*pvParameters*/)
{
    ESP_LOGI(TAG, "ShowTask started");
    g_storage.init();   // without the partition every start is refused / 区画が無ければ開始は全て拒否になる
    uint32_t sequence = 0;
    TickType_t wake_time = xTaskGetTickCount();
    while (true) {
        const bool was_running = g_runner.isRunning();
        sf::ShowCommand command{};
        if (sf::show_command.read(command)) {
            sequence = command.sequence;
            if (!command.start) g_runner.cancel();
            if (command.start && !g_runner.isRunning()) startShow();
        }
        carryOut(g_runner.update(readInput()));
        publishStatus(sequence);
        if (was_running && !g_runner.isRunning()) {
            const sf::ShowStatus status = sf::show_status.latest();
            ESP_LOGI(TAG, "Show ended: %s, track error rms %.3f max %.3f m",
                     sf::showResultText(static_cast<sf::ShowResult>(status.result)),
                     static_cast<double>(status.error_rms_m), static_cast<double>(status.error_max_m));
        }
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(config::SHOW_PERIOD_MS));
    }
}
