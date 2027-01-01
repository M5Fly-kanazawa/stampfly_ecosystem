# 仕様

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

StampFly の機体、センサ、機体ソフトウェア、送信機、開発ツールの仕様の一覧です。数値の出典と求め方は[物理パラメータリファレンス](../architecture/stampfly-parameters.md)、回路図は[回路図の一覧](schematics/README.md)にあります。

## 2. 機体

| 項目 | 仕様 |
|------|------|
| マイコン | ESP32-S3（M5Stack の StampS3 または StampS3A） |
| 質量 | 約 37 g（実測 36.8 g） |
| 寸法 | モータ間距離（対角）65 mm、中心からモータまで 32.5 mm |
| 慣性モーメント | Ixx 11.5e-6、Iyy 15.3e-6、Izz 22.6e-6 kg·m² |
| モータ | 4 基（X 配置）、PWM 150 kHz で駆動 |
| 電池 | 1S LiPo（3.7 V）。3.4 V で警告、3.3 V 未満では離陸できない、3.0 V で自動着陸 |

## 3. センサ

| センサ | 型番 | 更新の速さ | 用途 |
|--------|------|---------|------|
| IMU（加速度・角速度） | BMI270 | 400 Hz | 姿勢の推定 |
| 地磁気 | BMM150 | 25 Hz | 機体の向きの推定（研究用。既定では使わない） |
| 気圧 | BMP280 | 50 Hz | 記録と観察（高度の推定には使わない） |
| ToF 距離（下面・前面） | VL53L3CX × 2 | 30 Hz | 高度の計測、前方の距離の計測 |
| オプティカルフロー | PMW3901 | 100 Hz | 水平位置の推定 |
| 電源モニタ | INA3221 | 10 Hz | 電池の電圧と電流 |

ToF センサの実機の測定記録は [VL53L3CX の測定記録](tof-vl53l3cx.md)、マイコンのメモリの仕様は[マイコンのメモリ](mcu-memory.md)にあります。

## 4. 機体ソフトウェア

| 項目 | 仕様 |
|------|------|
| フレームワーク | ESP-IDF v5.5.2、FreeRTOS |
| 制御周期 | 400 Hz（IMU に同期） |
| 状態の推定 | ESKF（Error-State Kalman Filter: 誤差状態カルマンフィルタ）で姿勢、速度、位置を推定 |
| 飛行モード | ACRO（角速度制御）、STABILIZE（角度制御）、ALT_HOLD（高度維持）、POS_HOLD（位置保持） |
| 送信機との通信 | ESP-NOW（TDMA で同期、設計上は最大 10 台） |
| PC との通信 | WiFi（既定では切）。状態の表示 50 Hz、記録 400 Hz、Tello SDK 互換の API |
| 設定 | PID ゲインなどは飛ばす前に変更でき、NVS（電源を切っても消えない保存領域）に保存できる |

要件と設計は[要件定義書](../../firmware/vehicle/docs/requirements.md)と[アーキテクチャ設計書](../../firmware/vehicle/docs/architecture.md)、機能ごとの確認の状況は[機能の状態](../../firmware/vehicle/docs/feature_status.md)にあります。

## 5. 送信機

| 項目 | 仕様 |
|------|------|
| 本体 | M5Stack AtomS3（ESP32-S3、画面つき）と Atom JoyStick |
| 通信モード | ESP-NOW（機体の操縦）、USB HID（PC のゲームパッドとして使う）。画面に出る UDP は、今の機体ファームウェアでは使えない |
| スティック | 2 軸 × 2 本、押し込みボタンつき。Mode 2 と Mode 3 を切り替えられる |

## 6. 開発ツール

| 項目 | 仕様 |
|------|------|
| sf CLI | ビルド、書き込み、記録、校正、シミュレータなどを行うコマンド。Python 3.12 は専用のものが自動で入る（既存の環境を使うときは 3.10〜3.12） |
| シミュレータ | VPython 版（ブラウザの 3D 表示）、Genesis 版（高精度の物理計算）、SILS（機体のファームウェアそのものを PC で実行） |
| 対応 OS | Windows、macOS、Ubuntu |

物理パラメータを機械で読む形にしたものは [stampfly_physical.yaml](../../control/models/stampfly_physical.yaml) です。

---

<a id="english"></a>

# Specifications

## 1. Overview

Specifications of the StampFly vehicle, its sensors and software, the transmitter and the development tools. Sources and methods for the values are in the [Physical Parameters Reference](../architecture/stampfly-parameters.md); schematics are in the [schematics list](schematics/README.md).

## 2. Vehicle

| Item | Specification |
|------|---------------|
| MCU | ESP32-S3 (M5Stack StampS3 or StampS3A) |
| Mass | about 37 g (measured 36.8 g) |
| Size | motor-to-motor (diagonal) 65 mm, centre to motor 32.5 mm |
| Moments of inertia | Ixx 11.5e-6, Iyy 15.3e-6, Izz 22.6e-6 kg·m² |
| Motors | 4 (X configuration), 150 kHz PWM drive |
| Battery | 1S LiPo (3.7 V). Warning at 3.4 V, no take-off below 3.3 V, automatic landing at 3.0 V |

## 3. Sensors

| Sensor | Part | Rate | Purpose |
|--------|------|------|---------|
| IMU (accelerometer + gyro) | BMI270 | 400 Hz | Attitude estimation |
| Magnetometer | BMM150 | 25 Hz | Heading estimation (research use, off by default) |
| Barometer | BMP280 | 50 Hz | Recording and observation (not used for altitude estimation) |
| ToF range (down, front) | VL53L3CX × 2 | 30 Hz | Altitude measurement, forward distance |
| Optical flow | PMW3901 | 100 Hz | Horizontal position estimation |
| Power monitor | INA3221 | 10 Hz | Battery voltage and current |

See the [measurement record of the VL53L3CX](tof-vl53l3cx.md) and the [memory of the microcontroller](mcu-memory.md).

## 4. Vehicle software

| Item | Specification |
|------|---------------|
| Framework | ESP-IDF v5.5.2, FreeRTOS |
| Control rate | 400 Hz (synchronised to the IMU) |
| State estimation | ESKF (Error-State Kalman Filter) for attitude, velocity and position |
| Flight modes | ACRO (rate control), STABILIZE (angle control), ALT_HOLD (altitude hold), POS_HOLD (position hold) |
| Link to the transmitter | ESP-NOW (TDMA-synchronised, designed for up to 10 vehicles) |
| Link to a PC | WiFi (off by default): state at 50 Hz, recording at 400 Hz, Tello-SDK-compatible API |
| Configuration | PID gains and other parameters can be changed before a flight and saved to NVS (storage kept without power) |

Requirements and design: [Requirements](../../firmware/vehicle/docs/requirements.md) and [Architecture](../../firmware/vehicle/docs/architecture.md). What has been checked for each feature: [Feature Status](../../firmware/vehicle/docs/feature_status.md).

## 5. Transmitter

| Item | Specification |
|------|---------------|
| Hardware | M5Stack AtomS3 (ESP32-S3 with a screen) and Atom JoyStick |
| Communication modes | ESP-NOW (flying the vehicle), USB HID (a gamepad for the PC). The UDP mode shown on the screen does not work with the current vehicle firmware |
| Sticks | 2 axes × 2, with push buttons. Mode 2 and Mode 3 can be switched |

## 6. Development tools

| Item | Specification |
|------|---------------|
| sf CLI | Commands for build, flash, recording, calibration, simulators and more. A private Python 3.12 is installed automatically (3.10-3.12 when you use an existing environment) |
| Simulators | VPython (3D in the browser), Genesis (high-accuracy physics), SILS (the vehicle firmware itself running on the PC) |
| Supported OS | Windows, macOS, Ubuntu |

The machine-readable physical parameters are in [stampfly_physical.yaml](../../control/models/stampfly_physical.yaml).
