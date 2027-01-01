# セットアップガイド / Setup Guide

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

StampFly に書き込み、飛ばし、プログラムを書き換えるための開発環境を、自分の PC に入れる手順です。**このリポジトリの説明は、ほとんどがこの環境の `sf` コマンドを使うので、最初に入れます。**

自分の PC の章だけを、上から順に実行してください: [Windows](#windows)、[macOS](#macos)、[Ubuntu](#ubuntu)。終わったら、[はじめて飛ばす](../guides/first-flight.md)に進みます。

## 2. 始める前に

| 項目 | 内容 |
|------|------|
| OS | Windows 10 バージョン 1809 以降、macOS、Ubuntu 22.04 LTS 以降 |
| 空き容量 | 約 4〜6 GB。Windows は、自分の制御を PC の中で試す道具の分が約 2 GB 加わる |
| 時間 | ダウンロードの速さで変わる。自動試験の環境（2026-12-31）では、追加の道具を除いた最小の構成で、Ubuntu で約 2 分、macOS と Windows で 3〜4 分。Windows の追加の道具は、さらに数分から 20 分ほどかかる |
| Python、ESP-IDF | 用意しなくてよい。専用の Python 3.12 と ESP-IDF v5.5.2 が自動で入る |
| 費用 | 無料 |

手順はどの OS でも同じ 3 段階です。コードブロックを 1 つずつ端末に貼り付け、終わるのを待ってから次に進みます。

### 途中の質問への答え方

インストーラは、終わり近くに 2 つ質問します。Ubuntu では、その前に PC のパスワードも聞かれます（USB 機器を使うための設定を入れるため）。

| 質問 | 答え |
|---|---|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **`n` を入力して Enter。** 画面で操作する書き込みアプリは試験中です。書き込みには `sf flash` を使います |
| `Install the SILS development toolchain ...? [Y/n]` | **そのまま Enter。** 自分の制御を PC の中で飛ばす `sf app sils` に使います。Windows では約 2 GB が追加で入ります |

### 成功の見分け方

どの OS でも、最後に `sf doctor` で診断します。最後の `Summary` に、次のどちらかが出れば成功です。

| 最後の行 | 意味 |
|---|---|
| `All checks passed!` | 問題なし |
| `Environment has warnings but should work.` | これも成功。入れたばかりの PC では `ffmpeg not found` などの警告が出ることがあるが、ビルドと書き込みには影響しない |

警告に `ESP-IDF not found` があるときと、`Environment has critical issues.` と出たときは、インストーラをもう一度実行します。

<a id="windows"></a>

## 3. Windows

コマンドプロンプト（CMD）で実行します。WSL は不要です。

**① Git を入れる**（すでにあれば省略）。末尾の 2 つのオプションは、初回に出る利用規約への同意の質問を省くためのものです。終わったら CMD を一度閉じて開き直します。`winget` が見つからないときは、[Git のページ](https://git-scm.com/download/win)から入れます。

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

**② リポジトリを取得し、インストーラを実行する。** `C:\dev` に置くのは、フォルダ名に日本語や空白があるとビルドできないことがあるためです。

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

**③ 開発環境を有効にして診断する。** 新しい CMD を開くたびに `setup_env.bat` を実行します。

```cmd
setup_env.bat
sf doctor
```

**こう見えたら成功:** `All checks passed!` か `Environment has warnings but should work.` と出ます。次は[はじめて飛ばす](../guides/first-flight.md)です。うまくいかないときは [Windows の詳細](windows.md)を見てください。

<a id="macos"></a>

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

**② リポジトリを取得し、インストーラを実行する。** 途中の質問への答え方は 2 章にあります。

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

**こう見えたら成功:** `All checks passed!` か `Environment has warnings but should work.` と出ます。次は[はじめて飛ばす](../guides/first-flight.md)です。うまくいかないときは [macOS の詳細](macos.md)を見てください。

<a id="ubuntu"></a>

## 5. Ubuntu

ターミナルで実行します。

**① Git とビルドに必要な道具を入れる。** パスワードを求められたら入力します。

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**② リポジトリを取得し、インストーラを実行する。** 途中の質問への答え方は 2 章にあります。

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

**こう見えたら成功:** `All checks passed!` か `Environment has warnings but should work.` と出ます。次は[はじめて飛ばす](../guides/first-flight.md)です。うまくいかないときは [Linux の詳細](linux.md)を見てください。

## 6. 入った後の使い方

新しい端末を開くたびに、環境を有効にします（Windows: `setup_env.bat`、macOS と Ubuntu: `source setup_env.sh`）。インストーラが作る「StampFly Terminal」から開けば、有効になった端末が出ます（Windows: スタートメニュー、macOS: `~/Applications`、Ubuntu: アプリ一覧）。

機体を USB でつなぎ、ビルドして書き込みます。`sf monitor` は、機体からの文字の表示を見る画面です。

```bash
sf build vehicle
sf flash vehicle
sf monitor
```

| したいこと | 読むもの |
|---|---|
| 機体と送信機に書き込んで飛ばす | [はじめて飛ばす](../guides/first-flight.md) |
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

## 8. どこまで確かめてあるか

| 項目 | 状態 |
|---|---|
| コマンドラインでの導入 | Windows、macOS、Ubuntu の新しい環境で、追加の道具を除いた最小の構成の、インストールから `sf doctor`、機体のビルドまでを自動で試験している（2027-01-01 に 3 つとも合格）。追加の道具を含む既定の構成は、自動試験に含めていない |
| USB での書き込み | 自動試験には含めていない |
| ブラウザからの書き込み、書き込みアプリ、画面で操作するインストーラ | 試験中。OS ごとの確認はまだ（[GUI インストーラガイド](../guides/gui-installer.md)） |

---

<a id="english"></a>

# Setup Guide

## 1. Overview

How to install, on your own PC, the development environment for flashing, flying and changing the StampFly. **Install it first: almost every guide in this repository uses its `sf` command.**

Follow only the chapter for your PC, from top to bottom: [Windows](#windows-en), [macOS](#macos-en), [Ubuntu](#ubuntu-en). Then go on to [First Flight](../guides/first-flight.md#english).

## 2. Before you start

| Item | Details |
|------|---------|
| OS | Windows 10 version 1809 or later, macOS, Ubuntu 22.04 LTS or later |
| Free disk space | About 4-6 GB. On Windows, the tools for trying your own control inside the PC add about 2 GB |
| Time | Depends on your download speed. On the automatic test machines (2026-12-31) the smallest configuration took about 2 minutes on Ubuntu, and 3-4 minutes on macOS and Windows. The optional tools on Windows take several to twenty-odd minutes more |
| Python, ESP-IDF | Nothing to prepare. A private Python 3.12 and ESP-IDF v5.5.2 are installed automatically |
| Cost | Free |

The procedure has the same three stages on every OS. Paste one code block at a time into your terminal and wait for it to finish.

### Answering the questions

Near the end, the installer asks two questions. On Ubuntu it also asks for your password before that, to install the settings for USB devices.

| Question | Answer |
|---|---|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **Type `n` and press Enter.** The graphical flashing app is under test. Use `sf flash` |
| `Install the SILS development toolchain ...? [Y/n]` | **Just press Enter.** `sf app sils` uses it to fly your own control inside the PC. On Windows it adds about 2 GB |

### How to tell that it worked

On every OS, `sf doctor` checks the result. Either of these lines under `Summary` at the end means success.

| Last line | Meaning |
|---|---|
| `All checks passed!` | No problems |
| `Environment has warnings but should work.` | Also a success. A fresh PC may show warnings such as `ffmpeg not found`; they do not affect building or flashing |

If the warnings include `ESP-IDF not found`, or you see `Environment has critical issues.`, run the installer again.

<a id="windows-en"></a>

## 3. Windows

Run in Command Prompt (CMD). WSL is not required.

**1. Install Git** (skip if you have it). The two trailing options skip the license-agreement questions that appear on first use. Close and reopen CMD when it finishes. If `winget` is not found, get Git from the [Git page](https://git-scm.com/download/win).

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

**2. Get the repository and run the installer.** It goes under `C:\dev` because building can fail when a folder name has non-ASCII characters or spaces.

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

**3. Activate the environment and check.** Run `setup_env.bat` in every new CMD window.

```cmd
setup_env.bat
sf doctor
```

**It works when** you see `All checks passed!` or `Environment has warnings but should work.` Next: [First Flight](../guides/first-flight.md#english). If not, see [Windows in detail](windows.md#english).

<a id="macos-en"></a>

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

**2. Get the repository and run the installer.** Chapter 2 says how to answer its questions.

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

**It works when** you see `All checks passed!` or `Environment has warnings but should work.` Next: [First Flight](../guides/first-flight.md#english). If not, see [macOS in detail](macos.md#english).

<a id="ubuntu-en"></a>

## 5. Ubuntu

Run in a terminal.

**1. Install Git and the build tools.** Type your password when asked.

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache \
    libffi-dev libssl-dev dfu-util libusb-1.0-0
```

**2. Get the repository and run the installer.** Chapter 2 says how to answer its questions.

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

**It works when** you see `All checks passed!` or `Environment has warnings but should work.` Next: [First Flight](../guides/first-flight.md#english). If not, see [Linux in detail](linux.md#english).

## 6. After the installation

In every new terminal, activate the environment first (Windows: `setup_env.bat`, macOS and Ubuntu: `source setup_env.sh`). "StampFly Terminal", which the installer creates, opens a terminal that is already active (Windows: Start menu, macOS: `~/Applications`, Ubuntu: app list).

Connect the drone by USB, then build and flash its firmware. `sf monitor` shows the text the drone sends.

```bash
sf build vehicle
sf flash vehicle
sf monitor
```

| I want to | Read |
|---|---|
| Flash the drone and transmitter, and fly | [First Flight](../guides/first-flight.md#english) |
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

## 8. What has been checked

| Item | Status |
|---|---|
| Installing from the command line | Tested automatically on fresh Windows, macOS and Ubuntu machines in the smallest configuration, from the installer through `sf doctor` to building the drone firmware (all three passed on 2027-01-01). The default configuration with the optional tools is not part of the automatic tests |
| Flashing over USB | Not part of the automatic tests |
| Flashing from a browser, the flashing app, the graphical installer | Under test; not yet checked on each OS ([GUI Installer Guide](../guides/gui-installer.md#english)) |
