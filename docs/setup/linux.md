# Linux セットアップ

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

StampFly の開発環境を Linux（Ubuntu、Debian）に入れ、機体に書き込めるようにする手順です。上から順に、ターミナルで実行します。

この環境だけで使う Python 3.12 と ESP-IDF v5.5.2、`sf` コマンドが自動で入ります。PC にもとからある Python や ESP-IDF には依存しません。

## 2. 用意する

| 項目 | 内容 |
|------|------|
| OS | Ubuntu 22.04 LTS 以降、または Debian 11 以降 |
| 空き容量 | 約 4〜6 GB |
| Python | 用意しなくてよい |

**① Git とビルドに必要な道具を入れる。** パスワードを求められたら入力します。

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**② USB のシリアルポートを使えるようにする**（一度だけ）。反映するには、ログインし直します。

```bash
sudo usermod -a -G dialout $USER
```

<a id="install-ja"></a>

## 3. インストールする

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

途中で、USB 機器を使うための設定（udev ルール）を入れるために `sudo` のパスワードを求められます。

### 途中の質問への答え方

質問は終わり近くに 2 つ出ます。次のように答えます。

| 質問 | 答え |
|------|------|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **`n` を入力して Enter。** 画面で操作する書き込みアプリは試験中で、OS ごとの確認はまだです。書き込みには `sf flash` を使います |
| `Install the SILS development toolchain ...? [Y/n]` | **そのまま Enter。** 自分の制御を PC の中で試す `sf app sils` に使います。Linux では、ここで追加のダウンロードはありません。2 章で入れた C++ の道具を使います |

`Installation Complete!` と出たら、インストールは終わりです。

## 4. 開発環境を有効にして診断する

`stampfly_ecosystem` の中で実行します。

```bash
source setup_env.sh
sf doctor
```

**こう見えたら成功:** 最後の `Summary` に、次のどちらかが出ます。

| 最後の行 | 意味 |
|------|------|
| `[OK] All checks passed!` | 問題なし |
| `[WARN] Environment has warnings but should work.` | これも成功。入れたばかりの PC では、`ffmpeg not found` のような警告が出ることがある。ビルドと書き込みには使わない物なので、そのままでよい |

直すのは `[ERROR]` の行だけです。このときは、最後に `Environment has critical issues. Please fix before proceeding.` と出ます。ただし、警告に `ESP-IDF not found` があるときはビルドできません。[3 章](#install-ja)のインストーラをもう一度実行してください。

専用の環境が使われていれば、`Dedicated environment: /home/<ユーザー名>/.stampfly` という行も出ます。

**次からの始め方:** 新しいターミナルを開くたびに `source setup_env.sh` が要ります。インストーラが作る「**StampFly Terminal**」（アプリ一覧）を開けば、有効になった端末がすぐに出るので、このコマンドは要りません。

## 5. ビルドして書き込む

機体をデータ通信用の USB-C ケーブルで PC につなぎ、次を実行します。ドライバは要りません。

```bash
sf build vehicle
sf flash vehicle
```

送信機に書き込むときは、`vehicle` を `controller` に替えます。絵つきの手順は[はじめて飛ばすの 3 章](../guides/first-flight.md#parts)に続きます。

## 6. 入る場所と、既存の環境を使う方法

### 何が、どこに入るか

`SF_HOME` という場所の下にまとめて入ります。既定は `~/.stampfly` で、環境変数 `SF_HOME` で変えられます。

| フォルダ／ファイル | 内容 |
|--------------------|------|
| `~/.stampfly/python/` | 専用CPython 3.12（`bin/python3`） |
| `~/.stampfly/esp-idf/` | 専用ESP-IDF v5.5.2（`--depth 1` クローン） |
| `~/.stampfly/espressif/` | ツールチェーンと仮想環境（`IDF_TOOLS_PATH`） |
| `~/.stampfly/downloads/` | 取得した配布物のキャッシュ（再導入時の再取得を省く） |
| `~/.stampfly/manifest.json` | 導入済みPython／ESP-IDFの版・SHA-256・導入日時の記録 |

### 旧来モード（既存のESP-IDFを使う・上級者向け）

自分で管理しているESP-IDFとシステムPythonをそのまま使いたい場合は、まず追加の
依存パッケージ（`python3` / `python3-pip` / `python3-venv`）を導入します。

```bash
sudo apt install -y python3 python3-pip python3-venv
```

続けてESP-IDFを手動で用意します。

```bash
mkdir -p ~/esp
cd ~/esp
git clone -b v5.5.2 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf
./install.sh esp32s3
```

最後に、リポジトリのフォルダに戻り、`--use-existing-idf`（または `--idf-path`）を
付けてインストーラを実行します。

```bash
./install.sh --use-existing-idf --idf-path ~/esp/esp-idf
```

> **Note**: 上記のESP-IDF自体のインストール手順では `source ~/esp/esp-idf/export.sh`
> を使いますが、StampFly Ecosystem での日常的な開発では（旧来モードでも）
> `source setup_env.sh` を使用してください。

## 7. トラブルシューティング

### シリアルポートが出てこない、権限がないと出る

データ通信用の USB-C ケーブルか、別の差し込み口ではどうかを確かめます。つないだ直後に次を実行し、`/dev/ttyACM0` のような名前を探します。

```bash
ls -la /dev/ttyACM*
dmesg | tail -20
```

名前は出るのに書き込めないときは、2 章の②の後にログインし直したかを確かめます。今開いている端末だけに反映するには、`newgrp dialout` を実行します。

udev ルールが入っていないときは、`stampfly_ecosystem` の中で手動で入れます。

```bash
sudo cp tools/udev/99-stampfly.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### pyserial がないと出る

開発環境を有効にした端末で入れます。

```bash
pip3 install pyserial
```

### そのほか

`SF_HOME` のパスに警告が出る、`Dedicated environment is incomplete` と出る、`sf doctor` が別の Python で動いていると警告する、といった問題は、[トラブルシューティングガイドの「7. 環境（専用環境）」](../guides/troubleshooting.md)にあります。

## 8. アンインストール

```bash
./install.sh --uninstall
```

sf CLI と設定ファイルが消えます。書き込みアプリを入れていれば、それも消えます。専用環境（`SF_HOME`、約 4〜6 GB）も消すときは `--purge` を付けます。確認なしで消えるので注意してください。

```bash
./install.sh --uninstall --purge
```

## 9. 画面で操作するインストーラ

「StampFly Setup」というインストーラもありますが、試験中で、OS ごとの確認はまだです（[GUI インストーラガイド](../guides/gui-installer.md)）。上の手順を使ってください。

---

<a id="english"></a>

# Linux Setup

## 1. Overview

How to install the StampFly development environment on Linux (Ubuntu, Debian) and get ready to flash the drone. Run the steps from top to bottom in a terminal.

A Python 3.12 and ESP-IDF v5.5.2 used only by this environment, and the `sf` command, are installed automatically. They do not depend on any Python or ESP-IDF already on the PC.

## 2. Prepare

| Item | Details |
|------|---------|
| OS | Ubuntu 22.04 LTS or later, or Debian 11 or later |
| Free disk space | About 4-6 GB |
| Python | Nothing to prepare |

**1. Install Git and the build tools.** Type your password when asked.

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**2. Allow access to the USB serial port** (once). Log out and back in to apply it.

```bash
sudo usermod -a -G dialout $USER
```

<a id="install-en"></a>

## 3. Install

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

On the way it asks for your `sudo` password, to install the settings for USB devices (udev rules).

### How to answer the questions

Two questions appear near the end. Answer them like this.

| Question | Answer |
|----------|--------|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **Type `n` and press Enter.** The graphical flashing app is under test and not yet checked on each OS. You flash with `sf flash` |
| `Install the SILS development toolchain ...? [Y/n]` | **Just press Enter.** `sf app sils`, which tries your own control inside the PC, needs it. Nothing more is downloaded here on Linux. It uses the C++ tools from section 2 |

The installation is finished when you see `Installation Complete!`.

## 4. Activate the environment and check it

Run this inside `stampfly_ecosystem`.

```bash
source setup_env.sh
sf doctor
```

**It works when** the final `Summary` shows one of these.

| Last line | Meaning |
|-----------|---------|
| `[OK] All checks passed!` | No problems |
| `[WARN] Environment has warnings but should work.` | This is also a success. A freshly set up PC may show warnings such as `ffmpeg not found`. Building and flashing do not use it, so you can leave it |

Only `[ERROR]` lines need fixing. In that case the last line is `Environment has critical issues. Please fix before proceeding.` One exception: with the warning `ESP-IDF not found` you cannot build. Run the installer in [section 3](#install-en) again.

When the dedicated environment is in use, a line `Dedicated environment: /home/<you>/.stampfly` also appears.

**From the next time:** every new terminal needs `source setup_env.sh`. Or open "**StampFly Terminal**", which the installer creates (your application list). It opens a terminal with the environment already active, so you do not need the command.

## 5. Build and flash

Connect the drone to the PC with a USB-C data cable and run the following. No driver is needed.

```bash
sf build vehicle
sf flash vehicle
```

For the transmitter, use `controller` in place of `vehicle`. The illustrated steps continue in [chapter 3 of First Flight](../guides/first-flight.md#parts-en).

## 6. Where it is installed, and using an existing environment

### What gets installed where

Everything goes under a place called `SF_HOME`. The default is `~/.stampfly`, and the environment variable `SF_HOME` changes it.

| Folder / File | Contents |
|----------------|----------|
| `~/.stampfly/python/` | A private CPython 3.12 (`bin/python3`) |
| `~/.stampfly/esp-idf/` | A private ESP-IDF v5.5.2 (`--depth 1` clone) |
| `~/.stampfly/espressif/` | Toolchain and virtual environment (`IDF_TOOLS_PATH`) |
| `~/.stampfly/downloads/` | Cached downloads (skips re-fetching on a later re-install) |
| `~/.stampfly/manifest.json` | Record of the installed Python/ESP-IDF versions, SHA-256, and install date |

### Legacy Mode (Use an Existing ESP-IDF -- Advanced)

If you already manage your own ESP-IDF and system Python and want to keep using
them, first install the additional dependency packages (`python3` /
`python3-pip` / `python3-venv`).

```bash
sudo apt install -y python3 python3-pip python3-venv
```

Then set up ESP-IDF by hand.

```bash
mkdir -p ~/esp
cd ~/esp
git clone -b v5.5.2 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf
./install.sh esp32s3
```

Finally, go back to the repository folder and run the installer with
`--use-existing-idf` (or `--idf-path`).

```bash
./install.sh --use-existing-idf --idf-path ~/esp/esp-idf
```

> **Note**: The ESP-IDF installation step above uses `source ~/esp/esp-idf/export.sh`,
> but for day-to-day StampFly Ecosystem development (legacy mode included), use
> `source setup_env.sh` instead.

## 7. Troubleshooting

### The serial port does not appear, or access is denied

Check that you use a USB-C data cable, and try another USB socket. Run this just after connecting and look for a name like `/dev/ttyACM0`.

```bash
ls -la /dev/ttyACM*
dmesg | tail -20
```

If the name appears but flashing fails, check that you logged out and back in after step 2 of section 2. To apply it only to the open terminal, run `newgrp dialout`.

If the udev rules are missing, install them by hand inside `stampfly_ecosystem`.

```bash
sudo cp tools/udev/99-stampfly.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### pyserial is missing

Install it in a terminal where the environment is active.

```bash
pip3 install pyserial
```

### Other problems

Warnings about the `SF_HOME` path, `Dedicated environment is incomplete`, or `sf doctor` warning that it runs under a different Python: see ["7. Environment (Dedicated)" in the Troubleshooting Guide](../guides/troubleshooting.md#english).

## 8. Uninstall

```bash
./install.sh --uninstall
```

This removes the sf CLI and its config file, and the flashing app if you installed it. To also delete the dedicated environment (`SF_HOME`, about 4-6 GB), add `--purge`. It deletes without asking, so be careful.

```bash
./install.sh --uninstall --purge
```

## 9. Graphical installer

An installer called "StampFly Setup" also exists, but it is under test and not yet checked on each OS ([GUI Installer Guide](../guides/gui-installer.md#english)). Use the steps above.
