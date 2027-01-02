# sf devices

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

USB につながっている機器の、どれが機体でどれが送信機かを調べます。USB で見えるものはどちらも同じなので、中のファームウェアが持つ説明（プロジェクト名、ビルドの日時）を esptool で読みます。

読むと、機器は 1 回再起動します。書き込みはしません。

## 2. 構文

```bash
sf devices [options]
```

| オプション | 説明 |
|-----------|------|
| `-p, --port` | このポートだけを調べる |
| `--json` | プログラムから使うための 1 行（`sf-devices: [...]`）を出す |

## 3. 使用例

```bash
sf devices
```

```text
[OK] /dev/ttyACM0: controller (送信機)  serial F4:12:FA:00:00:01  firmware_controller, built Jan  1 2027 10:00:00
[OK] /dev/ttyACM1: vehicle (機体)  serial F4:12:FA:00:00:02  stampfly_vehicle, built Jan  1 2027 10:00:00
```

`serial` の後の番号（USB のシリアル番号）は、機器ごとに違い、変わりません。ポート名は、機器が再起動すると変わることがあります。だから書き込みには、番号を指定するのが確実です（例 `sf flash vehicle --serial F4:12:FA:00:00:02`）。

## 4. 見分けられるもの

| 中のファームウェア | 表示 |
|---|---|
| このリポジトリの機体、ワークショップ、機体に組み込む型の自作 app | `vehicle` |
| このリポジトリの送信機 | `controller` |
| 出荷時のもの（`firmware/legacy/` と同じ版） | `vehicle` または `controller`（`factory firmware` と付く） |
| そのほか、または消去されたもの | `unknown` |

読めないときは、`sf monitor` を閉じ、USB ケーブルをつなぎ直してください。全部見分けられたら終了コード 0、分からない機器があれば 1 です。

---

<a id="english"></a>

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

## 1. Overview

Shows which device on USB is the vehicle and which is the controller. Both look the same over USB, so the command reads the description inside the firmware (project name, build time) with esptool.

Each device restarts once when it is read. Nothing is written.

## 2. Syntax

```bash
sf devices [options]
```

| Option | Description |
|--------|-------------|
| `-p, --port` | Look at this port only |
| `--json` | Print one line for programs (`sf-devices: [...]`) |

## 3. Example

```bash
sf devices
```

```text
[OK] /dev/ttyACM0: controller (送信機)  serial F4:12:FA:00:00:01  firmware_controller, built Jan  1 2027 10:00:00
[OK] /dev/ttyACM1: vehicle (機体)  serial F4:12:FA:00:00:02  stampfly_vehicle, built Jan  1 2027 10:00:00
```

The number after `serial` (the USB serial number) differs between devices and never changes. The port name can change when a device restarts, so it is safer to flash by number (for example `sf flash vehicle --serial F4:12:FA:00:00:02`).

## 4. What can be told apart

| Firmware inside | Shown as |
|---|---|
| Vehicle or workshop of this repository, or your own app of the embedded type | `vehicle` |
| Controller of this repository | `controller` |
| Factory firmware (same version as in `firmware/legacy/`) | `vehicle` or `controller`, with `factory firmware` |
| Anything else, or erased | `unknown` |

If a device cannot be read, close `sf monitor` and reconnect the USB cable. The exit code is 0 when every device was recognised, and 1 otherwise.
