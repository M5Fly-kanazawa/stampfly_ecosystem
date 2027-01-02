# sf CLI コマンドリファレンス

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

`sf` は StampFly Ecosystem の統合コマンドラインツールです。ファームウェア開発、ログ取得、シミュレーション、キャリブレーションを一元管理します。

### インストール

```bash
cd stampfly_ecosystem
./install.sh
source setup_env.sh
```

### 基本構文

```bash
sf <command> [subcommand] [options]
```

## 2. コマンド一覧

`source setup_env.sh && sf --help` の実測（45 コマンド、2026-09-13 時点）。専用ページが無いコマンドは
`sf <command> --help` で詳細を確認してください。

| コマンド | 説明 | リファレンス |
|---------|------|-------------|
| `sf version` | バージョン情報表示 | [sf-version.md](sf-version.md) |
| `sf doctor` | 環境診断 | [sf-doctor.md](sf-doctor.md) |
| `sf setup` | 追加の依存パッケージをインストール | [sf-setup.md](sf-setup.md) |
| `sf build` | ファームウェアビルド | [sf-build.md](sf-build.md) |
| `sf flash` | ファームウェア書き込み | [sf-flash.md](sf-flash.md) |
| `sf flasher` | ネイティブ GUI フラッシャアプリの管理（試験中。書き込みは `sf flash`） | [sf-flasher.md](sf-flasher.md) |
| `sf monitor` | シリアルモニタを開く | [sf-monitor.md](sf-monitor.md) |
| `sf hub` | USB ハブのポート電源制御（uhubctl） | [sf-hub.md](sf-hub.md) |
| `sf telemetry` | 50Hz テレメトリのライブ表示（既定=ターミナル、`--web` でブラウザ） | `sf telemetry --help` |
| `sf blocks` | Blockly ブロックプログラミング連携（ブラウザ UI ↔ 機体 UDP API） | `sf blocks --help` |
| `sf log` | ログ取得・解析 | [sf-log.md](sf-log.md) |
| `sf sim` | フライトシミュレータ実行 | [sf-sim.md](sf-sim.md) |
| `sf sils`（`sf sil`） | SILS 試験環境（閉ループホバー・レビュー動画・合否判定）。`sf sils regression` の既定は最重要の 30 本、全本数は `--all`（main に取り込む前・CI）、`--list` で一覧、`--match <接頭辞>` で絞り込み | `sf sils --help` |
| `sf dashboard` | 機体なしの開発を 1 つの画面で行う（コードの変更、ビルド、SILS で実験、合否、AI エージェントへの質問と変更の依頼） | [sf-dashboard.md](sf-dashboard.md) |
| `sf slam` | 前方・下面 ToF による SLAM のシミュレーションと 3D ダッシュボード（`run`・`view`・`evaluate`・`export`） | [README](../../simulator/slam/README.md) |
| `sf test` | PC 上の単体テスト（GoogleTest + CTest）。`sf test` で vehicle の全テスト、`--list` で一覧、`--filter <正規表現>` で絞り込み、`-j N` で並列数 | `sf test --help` |
| `sf cal` | センサキャリブレーション | [sf-cal.md](sf-cal.md) |
| `sf sysid` | フライトログからのシステム同定 | [sf-sysid.md](sf-sysid.md) |
| `sf params` | 物理パラメータ整合検査（C_T・C_Q・κ・慣性 等） | `sf params --help` |
| `sf trim` | ホバリングログから平衡姿勢トリムを同定 | `sf trim --help` |
| `sf takeoff` | 自動離陸（高度は機体固定の 0.5 m） | [flight-commands.md](flight-commands.md) |
| `sf land` | 着陸 | [flight-commands.md](flight-commands.md) |
| `sf up` | 指定距離 (cm) だけ上昇 | [flight-commands.md](flight-commands.md) |
| `sf down` | 指定距離 (cm) だけ下降 | [flight-commands.md](flight-commands.md) |
| `sf cw` | 時計回りに回転（度） | [flight-commands.md](flight-commands.md) |
| `sf ccw` | 反時計回りに回転（度） | [flight-commands.md](flight-commands.md) |
| `sf emergency` | 緊急モーター停止 | [flight-commands.md](flight-commands.md) |
| `sf forward` | 前方へ指定距離 (cm) 移動 | [flight-commands.md](flight-commands.md) |
| `sf back` | 後方へ指定距離 (cm) 移動 | [flight-commands.md](flight-commands.md) |
| `sf left` | 左へ指定距離 (cm) 移動 | [flight-commands.md](flight-commands.md) |
| `sf right` | 右へ指定距離 (cm) 移動 | [flight-commands.md](flight-commands.md) |
| `sf stop` | 現在位置を保持 | [flight-commands.md](flight-commands.md) |
| `sf motor` | ベンチモータ試験／CW-CCW 電流スイープ（DISARM 時のみ） | `sf motor --help` |
| `sf battery` | バッテリー残量 (%) を取得 | [query-commands.md](query-commands.md) |
| `sf height` | 推定高度 (cm) を取得 | [query-commands.md](query-commands.md) |
| `sf tof` | ToF 底面距離 (cm) を取得 | [query-commands.md](query-commands.md) |
| `sf baro` | 気圧高度 (m) を取得 | [query-commands.md](query-commands.md) |
| `sf attitude` | 姿勢角 (deg) を取得 | [query-commands.md](query-commands.md) |
| `sf acceleration` | 加速度 (0.001 g) を取得 | [query-commands.md](query-commands.md) |
| `sf speed` | 設定速度 (cm/s) を取得 | [query-commands.md](query-commands.md) |
| `sf rc` | RC 操作（単発またはキーボード対話。UDP 8889） | [sf-rc.md](sf-rc.md) |
| `sf show` | 演技ファイル（`.sfshow`）の転送・開始・結果の表示、試験用の円の作成 | [show_flight.md](../../firmware/vehicle/docs/show_flight.md) |
| `sf lesson` | 実習管理 | [sf-lesson.md](sf-lesson.md) |
| `sf competition` | ワークショップ競技会用ツール | [sf-competition.md](sf-competition.md) |
| `sf app` | 自分のドローンファームプロジェクトを管理 | [sf-app.md](sf-app.md) |
| `sf docs` | ドキュメントサイトの配信・ビルド | [sf-docs.md](sf-docs.md) |
| `sf upgrade` | 最新版を取得し環境を再同期 | [sf-upgrade.md](sf-upgrade.md) |

## 3. クイックリファレンス

### ファームウェア開発

```bash
# ビルド
sf build vehicle           # vehicleファームウェアをビルド
sf build controller        # controllerファームウェアをビルド
sf build vehicle -c        # クリーンビルド

# 書き込み
sf flash vehicle           # vehicleに書き込み
sf flash vehicle -m        # 書き込み後にモニタを開く

# モニタ
sf monitor                 # シリアルモニタを開く

# 単体テスト（PC 上。ESP32 不要）
sf test                    # vehicle の単体テストをビルドして全部実行
sf test --list             # テストの一覧だけ表示
sf test --filter Failsafe  # 名前が合うものだけ実行（正規表現）
```

### ログ・解析

```bash
# キャプチャ
sf log wifi -d 30          # WiFiで30秒キャプチャ

# 解析
sf log list                # ログファイル一覧
sf log info                # 最新ログの情報
sf log stats boot          # 実機確認用の要約（モード: tof/spread/loop/events/turn/baro/boot）
sf log analyze             # フライト解析
```

### シミュレーション

```bash
sf sim list                # 利用可能なバックエンド一覧
sf sim run                 # VPythonシミュレータ起動
sf sim run genesis         # Genesisシミュレータ起動
sf sim headless -d 30      # 30秒ヘッドレス実行
```

### キャリブレーション

```bash
sf cal list                # キャリブレーション一覧
sf cal mag start           # 磁気キャリブレーション開始
sf cal mag save            # 磁気キャリブレーション保存
sf cal plot                # 磁気XYプロット
```

### 環境診断

```bash
sf doctor                  # 環境チェック
sf version                 # バージョン情報
sf upgrade                 # 最新版に更新
```

## 4. グローバルオプション

| オプション | 説明 |
|-----------|------|
| `-h, --help` | ヘルプを表示 |
| `-V, --version` | バージョンを表示 |
| `--no-color` | カラー出力を無効化 |

---

<a id="english"></a>

## 1. Overview

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

`sf` is the integrated command-line tool for StampFly Ecosystem. It manages firmware development, log capture, simulation, and calibration in one place.

### Installation

```bash
cd stampfly_ecosystem
./install.sh
source setup_env.sh
```

### Basic Syntax

```bash
sf <command> [subcommand] [options]
```

## 2. Command List

Measured from `source setup_env.sh && sf --help` (45 commands, as of 2026-09-13). For a
command with no dedicated page, run `sf <command> --help` for details.

| Command | Description | Reference |
|---------|-------------|-----------|
| `sf version` | Show version information | [sf-version.md](sf-version.md) |
| `sf doctor` | Diagnose environment issues | [sf-doctor.md](sf-doctor.md) |
| `sf setup` | Install optional dependencies | [sf-setup.md](sf-setup.md) |
| `sf build` | Build firmware | [sf-build.md](sf-build.md) |
| `sf flash` | Flash firmware to device | [sf-flash.md](sf-flash.md) |
| `sf flasher` | Manage the native StampFly Flasher GUI app (under test; flash with `sf flash`) | [sf-flasher.md](sf-flasher.md) |
| `sf monitor` | Open serial monitor | [sf-monitor.md](sf-monitor.md) |
| `sf hub` | Control USB hub port power (uhubctl) | [sf-hub.md](sf-hub.md) |
| `sf telemetry` | Live 50Hz telemetry — terminal dashboard, or browser with `--web` | `sf telemetry --help` |
| `sf blocks` | Blockly block-programming bridge (browser UI <-> drone UDP API) | `sf blocks --help` |
| `sf log` | Log capture and analysis | [sf-log.md](sf-log.md) |
| `sf sim` | Run flight simulator | [sf-sim.md](sf-sim.md) |
| `sf sils` (`sf sil`) | Software-in-the-Loop bench (closed-loop hover, review video, gate). `sf sils regression` defaults to the 30 core scenarios; `--all` runs everything (before merging into main, and CI), `--list` shows the set, `--match <prefix>` narrows by name | `sf sils --help` |
| `sf dashboard` | Develop without a vehicle on one page (code changes, build, experiments on the SILS, verdict, questions and change requests to an AI agent) | [sf-dashboard.md](sf-dashboard.md#english) |
| `sf slam` | SLAM with the front and bottom ToF in simulation, with a 3D dashboard (`run`, `view`, `evaluate`, `export`) | [README](../../simulator/slam/README.md) |
| `sf test` | Host-PC unit tests (GoogleTest + CTest). `sf test` runs every vehicle test, `--list` lists them, `--filter <regex>` narrows by name, `-j N` sets the parallel jobs | `sf test --help` |
| `sf cal` | Sensor calibration | [sf-cal.md](sf-cal.md) |
| `sf sysid` | System identification from flight logs | [sf-sysid.md](sf-sysid.md) |
| `sf params` | Physical parameter consistency audit (C_T, C_Q, kappa, inertia, ...) | `sf params --help` |
| `sf trim` | Identify equilibrium attitude trim from hover logs | `sf trim --help` |
| `sf takeoff` | Auto-takeoff (fixed 0.5 m altitude) | [flight-commands.md](flight-commands.md) |
| `sf land` | Land | [flight-commands.md](flight-commands.md) |
| `sf up` | Move up by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf down` | Move down by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf cw` | Rotate clockwise (degrees) | [flight-commands.md](flight-commands.md) |
| `sf ccw` | Rotate counter-clockwise (degrees) | [flight-commands.md](flight-commands.md) |
| `sf emergency` | Emergency motor stop | [flight-commands.md](flight-commands.md) |
| `sf forward` | Move forward by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf back` | Move backward by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf left` | Move left by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf right` | Move right by distance (cm) | [flight-commands.md](flight-commands.md) |
| `sf stop` | Hold the current position | [flight-commands.md](flight-commands.md) |
| `sf motor` | Bench motor test / CW-CCW current sweep (disarmed only) | `sf motor --help` |
| `sf battery` | Query battery level (%) | [query-commands.md](query-commands.md) |
| `sf height` | Query estimated height (cm) | [query-commands.md](query-commands.md) |
| `sf tof` | Query ToF bottom distance (cm) | [query-commands.md](query-commands.md) |
| `sf baro` | Query barometric altitude (m) | [query-commands.md](query-commands.md) |
| `sf attitude` | Query attitude angles (deg) | [query-commands.md](query-commands.md) |
| `sf acceleration` | Query acceleration (0.001 g) | [query-commands.md](query-commands.md) |
| `sf speed` | Query configured speed (cm/s) | [query-commands.md](query-commands.md) |
| `sf rc` | RC control (one-shot or interactive keyboard) | [sf-rc.md](sf-rc.md) |
| `sf show` | Upload and fly a show file (`.sfshow`), show the result, make a test circle | [show_flight.md](../../firmware/vehicle/docs/show_flight.md#english) |
| `sf lesson` | Lesson management | [sf-lesson.md](sf-lesson.md) |
| `sf competition` | Workshop competition tools | [sf-competition.md](sf-competition.md) |
| `sf app` | Manage your own drone-firmware projects | [sf-app.md](sf-app.md) |
| `sf docs` | Serve and build documentation site | [sf-docs.md](sf-docs.md) |
| `sf upgrade` | Pull the latest changes and resync the environment | [sf-upgrade.md](sf-upgrade.md) |

## 3. Quick Reference

### Firmware Development

```bash
# Build
sf build vehicle           # Build vehicle firmware
sf build controller        # Build controller firmware
sf build vehicle -c        # Clean build

# Flash
sf flash vehicle           # Flash to vehicle
sf flash vehicle -m        # Flash and open monitor

# Monitor
sf monitor                 # Open serial monitor

# Unit tests (on the PC, no ESP32 needed)
sf test                    # Build and run every vehicle unit test
sf test --list             # List the tests only
sf test --filter Failsafe  # Run only the tests whose name matches (regular expression)
```

### Log & Analysis

```bash
# Capture
sf log wifi -d 30          # Capture 30s via WiFi

# Analysis
sf log list                # List log files
sf log info                # Latest log info
sf log stats boot          # Checkout summaries (modes: tof/spread/loop/events/turn/baro/boot)
sf log analyze             # Flight analysis
```

### Simulation

```bash
sf sim list                # List available backends
sf sim run                 # Start VPython simulator
sf sim run genesis         # Start Genesis simulator
sf sim headless -d 30      # 30s headless run
```

### Calibration

```bash
sf cal list                # List calibration types
sf cal mag start           # Start mag calibration
sf cal mag save            # Save mag calibration
sf cal plot                # Plot mag XY
```

### Diagnostics

```bash
sf doctor                  # Environment check
sf version                 # Version info
sf upgrade                 # Update to the latest version
```

## 4. Global Options

| Option | Description |
|--------|-------------|
| `-h, --help` | Show help |
| `-V, --version` | Show version |
| `--no-color` | Disable colored output |
