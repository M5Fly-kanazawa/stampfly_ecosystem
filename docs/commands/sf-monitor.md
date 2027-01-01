# sf monitor

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

シリアルモニタを開きます。ESP-IDF の `idf.py monitor` をラップします。

## 2. 構文

```bash
sf monitor [options]
```

### オプション

| オプション | 説明 |
|-----------|------|
| `-p, --port` | シリアルポート（自動検出） |
| `-b, --baud` | ボーレート（デフォルト: 115200） |
| `-t, --target` | ターゲット（vehicle/controller） |

## 3. 使用例

```bash
# モニタを開く
sf monitor

# ポートを指定
sf monitor -p /dev/ttyACM0

# ボーレートを指定
sf monitor -b 921600
```

## 4. モニタ操作

| キー | 動作 |
|------|------|
| `Ctrl+]` | モニタ終了 |
| `Ctrl+T` | メニュー表示 |
| `Ctrl+T` → `H` | ヘルプ |
| `Ctrl+T` → `R` | リセット |

## 5. ファームウェアCLIコマンド

モニタ内で使用できるファームウェアCLIコマンド：

| コマンド | 説明 |
|---------|------|
| `help` | コマンド一覧 |
| `status` | システム状態 |
| `sensor` | センサデータ表示 |
| `magcal start` | 磁気キャリブレーション開始 |
| `motor test` | モーターテスト |
| `param list` | 設定値の一覧（PID ゲイン、トリムなど）。変更は `param set <名前> <値>`、保存は `param save` |
| `wifi` | WiFi の設定を表示、変更 |

---

<a id="english"></a>

## 1. Overview

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

Open serial monitor. Wraps ESP-IDF's `idf.py monitor`.

## 2. Syntax

```bash
sf monitor [options]
```

### Options

| Option | Description |
|--------|-------------|
| `-p, --port` | Serial port (auto-detect) |
| `-b, --baud` | Baud rate (default: 115200) |
| `-t, --target` | Target (vehicle/controller) |

## 3. Examples

```bash
# Open monitor
sf monitor

# Specify port
sf monitor -p /dev/ttyACM0
```

## 4. Monitor Controls

| Key | Action |
|-----|--------|
| `Ctrl+]` | Exit monitor |
| `Ctrl+T` | Show menu |
| `Ctrl+T` → `R` | Reset |

## 5. Firmware CLI Commands

Commands available in monitor:

| Command | Description |
|---------|-------------|
| `help` | List commands |
| `status` | System status |
| `sensor` | Show sensor data |
| `magcal start` | Start mag calibration |
| `motor test` | Motor test |
