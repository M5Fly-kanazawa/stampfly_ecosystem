/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file buzzer_seam.cpp
 * @brief Test definitions of stampfly::Buzzer that forward every call to the installed BuzzerMock
 *        stampfly::Buzzer の試験用の定義。すべての呼び出しを登録された BuzzerMock に渡す
 *
 * Linked instead of sf_hal_buzzer/buzzer.cpp. Only the members that Notify calls are defined; a new call shows up as
 * a link error, which is the signal to add it here.
 * sf_hal_buzzer/buzzer.cpp の代わりにリンクする。Notify が呼ぶメンバだけを定義する。新しい呼び出しはリンクエラー
 * として現れるので、そのときここに足す。
 *
 * The HAL keeps one fact itself: isMuted() is an inline getter of `muted_`, so setMuted() stores the value as the real
 * driver does.
 * HAL は 1 つの状態を自身で保持する: isMuted() は `muted_` を返すインライン関数なので、setMuted() は実物のドライバと
 * 同じく値を保存する。
 *
 * @design hardware_init.md §6 — HAL connection rules (construct, then init with a Config)   [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                 [OK]
 */

#include "buzzer_mock.hpp"

#include <gtest/gtest.h>

namespace {

// The mock the seam forwards to; nullptr outside a test that installed one.
// 差し替え用の .cpp の渡し先。登録した試験の外では nullptr。
sf::test::BuzzerMock* g_buzzer_mock = nullptr;

// The installed mock, or nullptr after recording a test failure.
// 登録されたモック。無ければ試験の失敗を記録して nullptr を返す。
sf::test::BuzzerMock* installedMock()
{
    if (g_buzzer_mock == nullptr) {
        ADD_FAILURE() << "the buzzer HAL was called with no BuzzerMock installed";
    }
    return g_buzzer_mock;
}

}  // namespace

namespace sf {
namespace test {

void installBuzzerMock(BuzzerMock* mock)
{
    g_buzzer_mock = mock;
}

}  // namespace test
}  // namespace sf

namespace stampfly {

esp_err_t Buzzer::init(const Config& config)
{
    config_ = config;
    sf::test::BuzzerMock* mock = installedMock();
    return (mock != nullptr) ? mock->init(config) : ESP_FAIL;
}

esp_err_t Buzzer::loadFromNVS()
{
    sf::test::BuzzerMock* mock = installedMock();
    return (mock != nullptr) ? mock->loadFromNVS() : ESP_FAIL;
}

void Buzzer::setMuted(bool muted, bool save_to_nvs)
{
    muted_ = muted;
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->setMuted(muted, save_to_nvs);
    }
}

void Buzzer::beep()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->beep();
    }
}

void Buzzer::startTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->startTone();
    }
}

void Buzzer::schoolChimeTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->schoolChimeTone();
    }
}

void Buzzer::readyTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->readyTone();
    }
}

void Buzzer::armTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->armTone();
    }
}

void Buzzer::disarmTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->disarmTone();
    }
}

void Buzzer::lowBatteryWarning()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->lowBatteryWarning();
    }
}

void Buzzer::errorTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->errorTone();
    }
}

void Buzzer::pairingTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->pairingTone();
    }
}

void Buzzer::autotuneStartTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->autotuneStartTone();
    }
}

void Buzzer::autotuneOkTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->autotuneOkTone();
    }
}

void Buzzer::autotuneFailTone()
{
    sf::test::BuzzerMock* mock = installedMock();
    if (mock != nullptr) {
        mock->autotuneFailTone();
    }
}

}  // namespace stampfly
