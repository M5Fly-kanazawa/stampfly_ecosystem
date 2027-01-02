# sf flash

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

ファームウェアをデバイスに書き込みます。ESP-IDF のビルド成果物（`build/flash_args`）を esptool で書き込みます。

## 2. 構文

```bash
sf flash [target] [options]
```

### 引数

| 引数 | 説明 | デフォルト |
|------|------|-----------|
| `target` | 書き込み対象（vehicle または controller） | vehicle |

### オプション

| オプション | 説明 |
|-----------|------|
| `-p, --port` | シリアルポート（省略時の選び方は 4 章） |
| `--serial` | USB のシリアル番号（[`sf devices`](sf-devices.md) で分かる）。ビルドの後、書き込む直前に、この番号の機器を探す。機体と送信機を両方つないでいるときに確実 |
| `-b, --baud` | ボーレート |
| `-m, --monitor` | 書き込み後にモニタを開く |

## 3. 使用例

```bash
# vehicleに書き込み
sf flash vehicle

# 書き込み後にモニタを開く
sf flash vehicle -m

# ポートを指定
sf flash vehicle -p /dev/ttyACM0

# controllerに書き込み
sf flash controller
```

## 4. ワークフロー

典型的な開発ワークフロー：

```bash
# ビルドして書き込み、モニタを開く
sf build vehicle && sf flash vehicle -m
```

### 書き込み先の選び方

`-p` を付けないとき、`sf flash` は USB の識別番号（VID `303a`、Espressif）で書き込み先を選びます。`sf monitor`、`sf app flash`、`sf lesson flash`、`sf cal` も同じです。

| つながっている機器 | 動作 |
|---|---|
| Espressif の機器が 1 台 | その機器を使う |
| Espressif の機器が 2 台以上（機体と送信機など） | 一覧を出し、番号で選んでもらう。端末から動かしていないときは止まる |
| Espressif の機器がない | 書き込まずに止まる。正しいポートが分かっていれば `-p` で指定する |

機体と送信機は USB では同じ種類の機器に見えます。見分けにくいときは、書き込まない方を抜いてください。

### リセット方式

書き込み後は `esptool --after watchdog_reset` でリセットします（`idf.py flash` は使いません）。BOOT ボタンで ROM ダウンロードモードに入れた場合、esptool 既定の `hard_reset` ではダウンロードモードに留まりますが、`watchdog_reset` ならファームウェアが起動します。ESP-IDF の Kconfig は `hard_reset`/`no_reset` しか選べないためです。書き込み前に差分ビルドを自動実行します（`--build` 指定時は二重に行いません）。`-m` 指定時は書き込み成功後に `idf.py monitor` を別途起動します。

---

<a id="english"></a>

## 1. Overview

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

Flash firmware to device. Writes the ESP-IDF build output (`build/flash_args`) with esptool.

## 2. Syntax

```bash
sf flash [target] [options]
```

### Arguments

| Argument | Description | Default |
|----------|-------------|---------|
| `target` | Flash target (vehicle or controller) | vehicle |

### Options

| Option | Description |
|--------|-------------|
| `-p, --port` | Serial port (section 4 explains the choice when omitted) |
| `--serial` | USB serial number (shown by [`sf devices`](sf-devices.md#english)). The device is looked up by this number after the build, right before writing. The sure way when the vehicle and the controller are both connected |
| `-b, --baud` | Baud rate |
| `-m, --monitor` | Open monitor after flash |

## 3. Examples

```bash
# Flash vehicle
sf flash vehicle

# Flash and open monitor
sf flash vehicle -m

# Build and flash workflow
sf build vehicle && sf flash vehicle -m
```

### How the port is chosen

Without `-p`, `sf flash` chooses the port by its USB ID (VID `303a`, Espressif). `sf monitor`, `sf app flash`, `sf lesson flash` and `sf cal` do the same.

| Connected devices | What happens |
|---|---|
| One Espressif device | It is used |
| Two or more Espressif devices (such as the vehicle and the controller) | They are listed and you choose by number. Outside a terminal the command stops |
| No Espressif device | The command stops without writing. If you know the right port, give it with `-p` |

The vehicle and the controller look like the same kind of device over USB. If you cannot tell them apart, unplug the one you do not want to write.

### Reset method

After writing, the chip is reset with `esptool --after watchdog_reset` (not `idf.py flash`). When ROM download mode was entered with the BOOT button, esptool's default `hard_reset` leaves the chip in download mode, whereas `watchdog_reset` boots the firmware; ESP-IDF's Kconfig only offers `hard_reset`/`no_reset`. An incremental build runs automatically before flashing (not duplicated when `--build` is given). With `-m`, `idf.py monitor` runs separately after a successful flash.
