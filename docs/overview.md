# StampFly Ecosystem 概要

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このプロジェクトについて

StampFly Ecosystem は、手のひらサイズのドローン StampFly で制御を学び、教え、研究するための、
ファームウェア、道具、教材の一式です。設計、実装、実験、解析、教育の各段階で使うものがそろっています。

機体ファームウェア（`firmware/vehicle/`）は ACRO（角速度制御）・STABILIZE（姿勢制御）・ALT_HOLD（高度維持）・
POS_HOLD（位置保持）の4つの飛行モードに対応しており、POS_HOLD は実機飛行での位置保持動作まで確認済みです。
送信機からの通常のスティック操作に加えて、Tello SDK 互換の Python API（`tools/stampfly_py/`）を使い、
WiFi経由でPCから離陸・着陸・移動・回転などをプログラムで指示することもできます。

### 主な部品のつながり

```text
送信機（AtomS3 + Atom JoyStick）
  ├─ 無線（ESP-NOW） ─→ 機体（StampFly）
  └─ USB（USB HID） ──→ PC のシミュレータ

機体（StampFly）
  └─ WiFi（UDP、既定では切） ←→ PC（状態の表示、400 Hz の記録、Tello 互換の操縦）
```

## 2. 通信アーキテクチャ

| 相手 | 方式 | 使い道 |
|-------|-----------|------|
| 送信機と機体 | ESP-NOW（Espressif 社の無線直接通信方式） | 操縦 |
| 送信機と PC | USB HID（USB のゲームパッド等の標準規格） | シミュレータの操縦 |
| PC と機体 | WiFi の UDP | 記録、状態の表示、プログラムからの操縦 |

送信機のメニューには UDP モードもありますが、今の機体ファームウェアには受ける側がなく、操縦には使えません。

### ESP-NOW（送信機と機体）

```
Controller ─── ESP-NOW (TDMA) ───→ Vehicle
     ↑                                ↓
  ビーコン同期              テレメトリ (ESP-NOW)
```

- **TDMA（時分割多元接続）で同期**: 設計上は最大 10 台の送信機が、順番に時間を分けて送る
- **最初に 1 回ペアリングする**: 機体と送信機の組み合わせを MAC アドレスで覚える
- **50 Hz**: 20 ms ごとに操縦の値を送る

### WiFi（PC と機体）

機体の WiFi は既定では切れています。入れ方は[次のステップ](next_step.md#wifi)にあります。機体のアドレスは `192.168.10.1` です。

| 用途 | ポート |
|---|---|
| 飛行の命令と問い合わせ | UDP 8889 |
| 400 Hz の記録 | UDP 8890 |
| 状態の表示（50 Hz） | UDP 5005 |

### プログラムからの制御（Tello SDK 互換 API）

送信機での操縦に加えて、機体は **Tello SDK 互換の UDP テキストコマンド**（`UDP:8889`）
を受け付けます。既存の Tello 用 Python プログラム（`djitellopy` 等）がほぼ無改変で動作し、離陸・着陸・
移動・回転・連続操作・各種テレメトリ取得をプログラムから行えます。詳細は
[`tools/stampfly_py/README.md`](../tools/stampfly_py/README.md) を参照してください。

## 3. リポジトリ構成

```
stampfly_ecosystem/
├── docs/           # ドキュメントと公開サイト
├── firmware/       # 組込みファームウェア
│   ├── vehicle/     # 機体ファームウェア（主力）
│   ├── controller/  # 送信機ファームウェア
│   ├── common/      # 共有コード（ESP-NOW プロトコル構造体）
│   ├── apps/        # sf app new で作る自分のプロジェクト
│   ├── workshop/    # 講習会用の学習環境（ws:: API とレッスン）
│   └── legacy/      # 出荷時バイナリ（sf flash --legacy）
├── protocol/       # 通信・ログ形式の仕様と整合検査
├── control/        # 制御設計資産（物理パラメータの基準の値、ループ整形ツール）
├── analysis/       # 実験データ解析
├── tools/          # sf CLI のバックエンドと補助ツール
├── lib/            # PC 側 Python（sf CLI 本体・ログ・SDK）
├── simulator/      # SILS と 3D フライトシミュレータ
└── scripts/        # インストーラの実装
```

構成の意図と各ディレクトリの責務は [PROJECT_PLAN.md](../PROJECT_PLAN.md) にあります。

## 4. 進め方

### 初めての飛行

1. [開発環境を入れる](setup/README.md)
2. ビルドして書き込み、[はじめて飛ばす](guides/first-flight.md)

### 自分の制御を作るとき

| 段階 | すること | 使うもの |
|---|---|---|
| 設計 | 制御則とゲインを決める | `control/`、`sf sysid` |
| 実装 | ひな形に書く | `sf app new` |
| 検証 | 機体と同じコードを PC の中で飛ばす（SILS） | `sf app sils` |
| 実験 | 実機に書き込み、飛ばして記録する | `sf app flash`、`sf log wifi` |
| 解析 | 記録をグラフや動画にする | `sf log analyze`、`sf log video` |

手順は[独自プログラム開発入門](guides/custom_program.md)にあります。

## 5. 次のステップ

- [次のステップ](next_step.md) - シミュレータ、ほかの飛び方、開発者向け機能
- [プロトコル仕様](../protocol/README.md) - 通信プロトコル詳細
- [コントローラ](../firmware/controller/README.md) - コントローラファームウェア
- [TDMA使用ガイド](architecture/tdma-usage.md) - 複数機運用
- [tools/stampfly_py/README.md](../tools/stampfly_py/README.md) - Tello SDK 互換 API 詳細

---

<a id="english"></a>

# StampFly Ecosystem Overview

## 1. Overview

### About This Project

StampFly Ecosystem is a set of firmware, tools and lessons for learning, teaching and researching
control with the palm-sized StampFly drone. It covers design, implementation, experiment, analysis
and teaching.

The vehicle firmware (`firmware/vehicle/`) supports four flight modes — ACRO (rate control),
STABILIZE (attitude control), ALT_HOLD (altitude hold), and POS_HOLD (position hold) — with
POS_HOLD validated on real hardware. In addition to normal stick control from the controller,
a Tello-SDK-compatible Python API (`tools/stampfly_py/`) lets you command takeoff, landing,
moves, and rotation programmatically from a PC over WiFi.

### How the parts connect

```text
Transmitter (AtomS3 + Atom JoyStick)
  ├─ radio (ESP-NOW) ──→ Vehicle (StampFly)
  └─ USB (USB HID) ────→ Simulator on the PC

Vehicle (StampFly)
  └─ WiFi (UDP, off by default) ←→ PC (live state, 400 Hz recording, Tello-compatible control)
```

## 2. Communication Architecture

| Between | Method | Use |
|------|----------|----------|
| Transmitter and vehicle | ESP-NOW (Espressif's direct wireless protocol) | Piloting |
| Transmitter and PC | USB HID (a standard USB gamepad protocol) | Piloting the simulator |
| PC and vehicle | UDP over WiFi | Recording, live state, control from a program |

The transmitter's menu also has a UDP mode, but the current vehicle firmware has no receiver for it, so it cannot be used for piloting.

### ESP-NOW (transmitter and vehicle)

- **Synchronised by TDMA** (time-division multiple access): designed for up to 10 transmitters taking turns
- **Paired once**: the vehicle and the transmitter remember each other by MAC address
- **50 Hz**: stick values are sent every 20 ms

### WiFi (PC and vehicle)

The vehicle's WiFi is off by default; [Next Steps](next_step.md#wifi-en) shows how to switch it on. The vehicle's address is `192.168.10.1`.

| Purpose | Port |
|---|---|
| Flight commands and queries | UDP 8889 |
| 400 Hz recording | UDP 8890 |
| Live state (50 Hz) | UDP 5005 |

### Programmatic Control (Tello SDK-Compatible API)

In addition to piloting with the transmitter, the vehicle accepts **Tello SDK-compatible
UDP text commands** (`UDP:8889`). Existing Tello Python programs (e.g. `djitellopy`) run
nearly unmodified, letting you command takeoff, landing, moves, rotation, continuous
control, and telemetry queries programmatically. See
[`tools/stampfly_py/README.md`](../tools/stampfly_py/README.md) for details.

## 3. Repository Layout

```
stampfly_ecosystem/
├── docs/           # Documentation and the public site
├── firmware/       # Embedded firmware
│   ├── vehicle/     # Vehicle firmware (primary)
│   ├── controller/  # Transmitter firmware
│   ├── common/      # Shared code (ESP-NOW protocol structs)
│   ├── apps/        # Your own projects created with sf app new
│   ├── workshop/    # Workshop environment (ws:: API and lessons)
│   └── legacy/      # Factory binaries (sf flash --legacy)
├── protocol/       # Communication/log-format specs and conformance checks
├── control/        # Control design assets (reference physical parameters, loop-shaping tool)
├── analysis/       # Experiment data analysis
├── tools/          # sf CLI backends and helper tools
├── lib/            # PC-side Python (the sf CLI itself, logs, SDK)
├── simulator/      # SILS and 3D flight simulators
└── scripts/        # Installer implementation
```

The intent and responsibility of each directory are in [PROJECT_PLAN.md](../PROJECT_PLAN.md).

## 4. How to proceed

### First flight

1. [Install the development environment](setup/README.md#english)
2. Build, flash and [fly for the first time](guides/first-flight.md#english)

### Making your own control

| Stage | What you do | What you use |
|---|---|---|
| Design | Choose the control law and gains | `control/`, `sf sysid` |
| Implement | Fill in the template | `sf app new` |
| Verify | Fly the same code as the vehicle inside the PC (SILS) | `sf app sils` |
| Experiment | Flash the real drone, fly and record | `sf app flash`, `sf log wifi` |
| Analyse | Turn the record into graphs and videos | `sf log analyze`, `sf log video` |

The steps are in the [Custom Program Guide](guides/custom_program.md#english).

## 5. Next Steps

- [Next Steps](next_step.md) - Simulator, other flight modes, developer features
- [Protocol Specification](../protocol/README.md) - Communication protocol details
- [Controller](../firmware/controller/README.md) - Controller firmware
- [TDMA Guide](architecture/tdma-usage.md) - Multi-vehicle operation
- [tools/stampfly_py/README.md](../tools/stampfly_py/README.md) - Tello SDK-compatible API details
