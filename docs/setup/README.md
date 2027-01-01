# セットアップガイド / Setup Guide

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

プログラムを書き換えてビルドするための開発環境を、自分の PC に入れる手順です。

**機体を飛ばすだけなら、開発環境は要りません。** ブラウザから書き込めます（[はじめて飛ばす](../guides/first-flight.md)）。

## 2. 始める前に

| 項目 | 内容 |
|------|------|
| OS | Windows 10 バージョン 1803 以降、macOS、Ubuntu 22.04 LTS 以降 |
| 空き容量 | 約 4〜6 GB |
| 時間 | ダウンロードの速さで変わる。自動試験の環境（2026-12-31）では、インストーラの実行に Ubuntu で約 2 分、macOS と Windows で 3〜4 分 |
| Python、ESP-IDF | 用意しなくてよい。専用の Python 3.12 と ESP-IDF v5.5.2 が自動で入る |
| 費用 | 無料 |

手順はどの OS でも同じ 3 段階です。コードブロックを 1 つずつ端末に貼り付け、終わるのを待ってから次に進みます。

**コマンドラインで入れてください。** 画面で操作するインストーラ「StampFly Setup」もありますが、動作の安定性をまだ確認できていません（[GUI インストーラガイド](../guides/gui-installer.md)）。

## 3. Windows

コマンドプロンプト（CMD）で実行します。WSL は不要です。

**① Git を入れる**（すでにあれば省略）。末尾の 2 つのオプションは、初回に出る利用規約への同意の質問を省くためのものです。終わったら CMD を一度閉じて開き直します。

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

**② リポジトリを取得し、インストーラを実行する。** 途中の質問には、画面の指示に従って答えます。

```cmd
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

**③ 開発環境を有効にして診断する。** 新しい CMD を開くたびに `setup_env.bat` を実行します。

```cmd
setup_env.bat
sf doctor
```

**こう見えたら成功:** `sf doctor` が問題なしと表示します。うまくいかないときは [Windows の詳細](windows.md)を見てください。

## 4. macOS

ターミナルで実行します。

**① Homebrew を入れる**（すでにあれば省略）。Enter を押し、Mac のログインパスワードを入力します。Xcode Command Line Tools がなければ、ここで一緒に入ります。終わりに「Next steps」として表示されるコマンドを、そのままコピーして実行してください。

```bash
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
```

続けて、ビルドに必要な道具を入れます。

```bash
brew install cmake ninja dfu-util ccache
```

**② リポジトリを取得し、インストーラを実行する。** 途中の質問には、画面の指示に従って答えます。

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

**③ 開発環境を有効にして診断する。** 新しいターミナルを開くたびに、`stampfly_ecosystem` の中で `source setup_env.sh` を実行します。

```bash
source setup_env.sh
sf doctor
```

**こう見えたら成功:** `sf doctor` が問題なしと表示します。うまくいかないときは [macOS の詳細](macos.md)を見てください。

## 5. Ubuntu

ターミナルで実行します。

**① Git とビルドに必要な道具を入れる。** パスワードを求められたら入力します。

```bash
sudo apt update
sudo apt install -y git curl tar cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**② リポジトリを取得し、インストーラを実行する。** 途中の質問には、画面の指示に従って答えます。

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

**③ 開発環境を有効にして診断する。** 新しいターミナルを開くたびに、`stampfly_ecosystem` の中で `source setup_env.sh` を実行します。

```bash
source setup_env.sh
sf doctor
```

**④ USB のシリアルポートを使えるようにする**（一度だけ）。反映には、ログインし直します。

```bash
sudo usermod -a -G dialout $USER
```

**こう見えたら成功:** `sf doctor` が問題なしと表示します。うまくいかないときは [Linux の詳細](linux.md)を見てください。

## 6. 入った後の使い方

機体を USB でつなぎ、ビルドして書き込み、シリアルモニタを開きます。

```bash
sf build vehicle
sf flash vehicle
sf monitor
```

| したいこと | 読むもの |
|---|---|
| シミュレータで練習する、ほかの飛び方を覚える | [次のステップ](../next_step.md) |
| 自分の制御を書く | [独自プログラム開発入門](../guides/custom_program.md) |
| 後で最新版に更新する | `sf upgrade`（[アップグレードガイド](../guides/upgrading.md)） |
| 高精度のシミュレータ Genesis を足す（PyTorch を含み約 2 GB） | `sf setup genesis` の後に `sf sim run genesis` |
| 機体を家庭や教室の WiFi につなぐ | [WiFi STA](wifi-sta.md) |

## 7. 入る場所と、既存の環境を使う方法

専用の Python、ESP-IDF、道具の一式は、`SF_HOME` という場所にまとめて入ります。PC にもとからある Python や ESP-IDF には依存しません。

| OS | `SF_HOME` の既定の場所 |
|---|---|
| Windows | `C:\StampFly` |
| macOS、Linux | `~/.stampfly` |

環境変数 `SF_HOME` で場所を変えられます。sf CLI のほか、VPython シミュレータ（vpython、pygame など）と解析（numpy、matplotlib など）の部品も入ります。

すでにある ESP-IDF とシステムの Python（3.10〜3.12）をそのまま使いたい開発者には、**旧来モード**があります。インストーラに `--use-existing-idf`（または `--idf-path`）を付けて実行します。

中身の一覧、旧来モードの詳細、アンインストールは、[Windows](windows.md)、[macOS](macos.md)、[Linux](linux.md) の各ページにあります。

---

<a id="english"></a>

# Setup Guide

## 1. Overview

How to install, on your own PC, the development environment for changing and building the programs.

**You do not need it just to fly.** You can flash from a web browser ([First Flight](../guides/first-flight.md#english)).

## 2. Before you start

| Item | Details |
|------|---------|
| OS | Windows 10 version 1803 or later, macOS, Ubuntu 22.04 LTS or later |
| Free disk space | About 4-6 GB |
| Time | Depends on your download speed. On the automatic test machines (2026-12-31) the installer took about 2 minutes on Ubuntu, and 3-4 minutes on macOS and Windows |
| Python, ESP-IDF | Nothing to prepare. A private Python 3.12 and ESP-IDF v5.5.2 are installed automatically |
| Cost | Free |

The procedure has the same three stages on every OS. Paste one code block at a time into your terminal and wait for it to finish.

**Install from the command line.** A graphical installer, "StampFly Setup", also exists, but its stability is not yet confirmed ([GUI Installer Guide](../guides/gui-installer.md)).

## 3. Windows

Run in Command Prompt (CMD). WSL is not required.

**1. Install Git** (skip if you have it). The two trailing options skip the license-agreement questions that appear on first use. Close and reopen CMD when it finishes.

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

**2. Get the repository and run the installer.** Answer its questions as prompted on screen.

```cmd
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

**3. Activate the environment and check.** Run `setup_env.bat` in every new CMD window.

```cmd
setup_env.bat
sf doctor
```

**It works when** `sf doctor` reports no problems. If not, see [Windows in detail](windows.md).

## 4. macOS

Run in Terminal.

**1. Install Homebrew** (skip if you have it). Press Enter and type your Mac login password. If the Xcode Command Line Tools are missing, they are installed here as well. When it finishes, copy and run the commands shown under "Next steps".

```bash
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
```

Then install the build tools.

```bash
brew install cmake ninja dfu-util ccache
```

**2. Get the repository and run the installer.** Answer its questions as prompted on screen.

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

**3. Activate the environment and check.** In every new terminal, run `source setup_env.sh` inside `stampfly_ecosystem`.

```bash
source setup_env.sh
sf doctor
```

**It works when** `sf doctor` reports no problems. If not, see [macOS in detail](macos.md).

## 5. Ubuntu

Run in a terminal.

**1. Install Git and the build tools.** Type your password when asked.

```bash
sudo apt update
sudo apt install -y git curl tar cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**2. Get the repository and run the installer.** Answer its questions as prompted on screen.

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

**3. Activate the environment and check.** In every new terminal, run `source setup_env.sh` inside `stampfly_ecosystem`.

```bash
source setup_env.sh
sf doctor
```

**4. Allow access to the USB serial port** (once). Log out and back in to apply it.

```bash
sudo usermod -a -G dialout $USER
```

**It works when** `sf doctor` reports no problems. If not, see [Linux in detail](linux.md).

## 6. After the installation

Connect the drone by USB, build and flash its firmware, and open the serial monitor.

```bash
sf build vehicle
sf flash vehicle
sf monitor
```

| I want to | Read |
|---|---|
| Practise in the simulator, learn the other flight modes | [Next Steps](../next_step.md#english) |
| Write my own control | [Custom Program Guide](../guides/custom_program.md#english) |
| Update to the latest version later | `sf upgrade` ([Upgrading Guide](../guides/upgrading.md#english)) |
| Add Genesis, the high-accuracy simulator (about 2 GB with PyTorch) | `sf setup genesis`, then `sf sim run genesis` |
| Connect the drone to the WiFi of a home or classroom | [WiFi STA](wifi-sta.md) |

## 7. Where it is installed, and using an existing environment

The private Python, ESP-IDF and toolchain are kept together in a place called `SF_HOME`. They do not depend on a Python or ESP-IDF already on the PC.

| OS | Default `SF_HOME` |
|---|---|
| Windows | `C:\StampFly` |
| macOS, Linux | `~/.stampfly` |

The environment variable `SF_HOME` changes the place. Besides the sf CLI, the parts for the VPython simulator (vpython, pygame, etc.) and for analysis (numpy, matplotlib, etc.) are installed.

Developers who want to keep using an existing ESP-IDF and the system Python (3.10-3.12) can use the **legacy mode**: run the installer with `--use-existing-idf` (or `--idf-path`).

The list of contents, details of the legacy mode and uninstalling are on the pages for [Windows](windows.md), [macOS](macos.md) and [Linux](linux.md).
