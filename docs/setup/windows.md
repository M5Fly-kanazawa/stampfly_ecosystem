# Windows セットアップ

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

StampFly の開発環境を Windows に入れ、機体に書き込めるようにする手順です。上から順に、コマンドプロンプト（CMD）で実行します。WSL は不要です。

この環境だけで使う Python 3.12 と ESP-IDF v5.5.2、`sf` コマンドが自動で入ります。PC にもとからある Python や ESP-IDF には依存しません。

## 2. 用意する

| 項目 | 内容 |
|------|------|
| Windows | 10 バージョン 1809 以降。古いときは Windows Update で更新する |
| 空き容量 | 約 4〜6 GB。3 章の質問で SILS の道具も入れると、さらに約 2 GB |
| Git | 下の確認で出てこなければ入れる |
| Python | 用意しなくてよい |

スタートメニューで「cmd」と入力して CMD を開き、Git があるか確かめます。

```cmd
git --version
```

`git version 2.x` のように出なければ、次で入れます。終わったら CMD を閉じて開き直します。

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

<a id="install-ja"></a>

## 3. インストールする

`C:\dev` に置きます。フォルダ名に日本語や空白があると、ビルドできないことがあるためです。

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

### 途中の質問への答え方

質問は終わり近くに 2 つ出ます。次のように答えます。

| 質問 | 答え |
|------|------|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **`n` を入力して Enter。** 画面で操作する書き込みアプリは試験中で、OS ごとの確認はまだです。書き込みには `sf flash` を使います |
| `Install the SILS development toolchain ...? [Y/n]` | **そのまま Enter。** 自分の制御を PC の中で試す `sf app sils` に使います。約 2 GB のダウンロードが増えます |

`Installation Complete!` と出たら、インストールは終わりです。

## 4. 開発環境を有効にして診断する

`stampfly_ecosystem` の中で実行します。

```cmd
setup_env.bat
sf doctor
```

**こう見えたら成功:** 最後の `Summary` に、次のどちらかが出ます。

| 最後の行 | 意味 |
|------|------|
| `[OK] All checks passed!` | 問題なし |
| `[WARN] Environment has warnings but should work.` | これも成功。入れたばかりの PC では、`ffmpeg not found` のような警告が出ることがある。ビルドと書き込みには使わない物なので、そのままでよい |

直すのは `[ERROR]` の行だけです。このときは、最後に `Environment has critical issues. Please fix before proceeding.` と出ます。ただし、警告に `ESP-IDF not found` があるときはビルドできません。[3 章](#install-ja)のインストーラをもう一度実行してください。

専用の環境が使われていれば、`Dedicated environment: C:\StampFly` という行も出ます。

**次からの始め方:** 新しい CMD を開くたびに `setup_env.bat` が要ります。インストーラが作る「**StampFly Terminal**」（スタートメニュー）を開けば、有効になった端末がすぐに出るので、このコマンドは要りません。

## 5. ビルドして書き込む

機体をデータ通信用の USB-C ケーブルで PC につなぎ、次を実行します。ドライバは要りません。

```cmd
sf build vehicle
sf flash vehicle
```

送信機に書き込むときは、`vehicle` を `controller` に替えます。絵つきの手順は[はじめて飛ばすの 3 章](../guides/first-flight.md#parts)に続きます。

## 6. 入る場所と、既存の環境を使う方法

### 何が、どこに入るか

`SF_HOME` という場所の下にまとめて入ります。既定は `C:\StampFly` で、環境変数 `SF_HOME` で変えられます。`C:\StampFly` を作れないときは、警告を出して `%LOCALAPPDATA%\StampFly` を使います。ESP-IDF は、日本語や空白を含むパスに対応していません。

| フォルダ／ファイル | 内容 |
|--------------------|------|
| `SF_HOME\python\` | 専用CPython 3.12（`python.exe`） |
| `SF_HOME\esp-idf\` | 専用ESP-IDF v5.5.2（`--depth 1` クローン） |
| `SF_HOME\espressif\` | ツールチェーンと仮想環境（`IDF_TOOLS_PATH`） |
| `SF_HOME\downloads\` | 取得した配布物のキャッシュ（再導入時の再取得を省く） |
| `SF_HOME\manifest.json` | 導入済みPython／ESP-IDFの版・SHA-256・導入日時の記録 |

### 旧来モード（既存のESP-IDFを使う・上級者向け）

自分のPCに既にあるESP-IDF・システムPythonをそのまま使いたい場合は、
`install.bat --use-existing-idf`（または `--idf-path <path>`）を指定します。
この場合はシステムPython 3.10〜3.12が必要です。

| 確認コマンド | 期待される結果 | なければ |
|-------------|---------------|---------|
| `python --version` | Python 3.10〜3.12（推奨3.12） | `winget install Python.Python.3.12` |

インストール済みなら以下の場所を自動検出します:
- `%LOCALAPPDATA%\Programs\Python\Python3XX`
- `C:\Python3XX`
- pyenv-win

それ以外の場所にインストールした場合は、CMD で `set PATH=C:\your\python\path;%PATH%`
を実行してから `install.bat --use-existing-idf` を再実行してください。

## 7. トラブルシューティング

### シリアルポートが出てこない

データ通信用の USB-C ケーブルか、別の差し込み口ではどうかを確かめます。デバイスマネージャーの「ポート (COM と LPT)」に機体が出れば、つながっています。

### そのほか

`curl.exe` や `tar.exe` が見つからない、`SF_HOME` のパスに警告が出る、`Dedicated environment is incomplete` と出る、`sf doctor` が別の Python で動いていると警告する、といった問題は、[トラブルシューティングガイドの「7. 環境（専用環境）」](../guides/troubleshooting.md)にあります。旧来モードで Python が見つからないときは、6 章の「旧来モード」を見てください。

## 8. アンインストール

```cmd
install.bat --uninstall
```

sf CLI と設定ファイルが消えます。書き込みアプリを入れていれば、それも消えます。専用環境（`SF_HOME`、約 4〜6 GB）も消すときは `--purge` を付けます。確認なしで消えるので注意してください。

```cmd
install.bat --uninstall --purge
```

## 9. 画面で操作するインストーラ

「StampFly Setup」というインストーラもありますが、試験中で、OS ごとの確認はまだです（[GUI インストーラガイド](../guides/gui-installer.md)）。上の手順を使ってください。

---

<a id="english"></a>

# Windows Setup

## 1. Overview

How to install the StampFly development environment on Windows and get ready to flash the drone. Run the steps from top to bottom in Command Prompt (CMD). WSL is not required.

A Python 3.12 and ESP-IDF v5.5.2 used only by this environment, and the `sf` command, are installed automatically. They do not depend on any Python or ESP-IDF already on the PC.

## 2. Prepare

| Item | Details |
|------|---------|
| Windows | 10 version 1809 or later. Use Windows Update if yours is older |
| Free disk space | About 4-6 GB, plus about 2 GB for the SILS tools offered in section 3 |
| Git | Install it if the check below does not find it |
| Python | Nothing to prepare |

Type "cmd" in the Start menu to open CMD, and check for Git.

```cmd
git --version
```

If you do not see something like `git version 2.x`, install it as follows. Close and reopen CMD when it finishes.

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

<a id="install-en"></a>

## 3. Install

Put it under `C:\dev`: building can fail when a folder name has non-ASCII characters or spaces.

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

### How to answer the questions

Two questions appear near the end. Answer them like this.

| Question | Answer |
|----------|--------|
| `Install the GUI Flasher as a desktop app? [Y/n]` | **Type `n` and press Enter.** The graphical flashing app is under test and not yet checked on each OS. You flash with `sf flash` |
| `Install the SILS development toolchain ...? [Y/n]` | **Just press Enter.** `sf app sils`, which tries your own control inside the PC, needs it. It downloads about 2 GB more |

The installation is finished when you see `Installation Complete!`.

## 4. Activate the environment and check it

Run this inside `stampfly_ecosystem`.

```cmd
setup_env.bat
sf doctor
```

**It works when** the final `Summary` shows one of these.

| Last line | Meaning |
|-----------|---------|
| `[OK] All checks passed!` | No problems |
| `[WARN] Environment has warnings but should work.` | This is also a success. A freshly set up PC may show warnings such as `ffmpeg not found`. Building and flashing do not use it, so you can leave it |

Only `[ERROR]` lines need fixing. In that case the last line is `Environment has critical issues. Please fix before proceeding.` One exception: with the warning `ESP-IDF not found` you cannot build. Run the installer in [section 3](#install-en) again.

When the dedicated environment is in use, a line `Dedicated environment: C:\StampFly` also appears.

**From the next time:** every new CMD window needs `setup_env.bat`. Or open "**StampFly Terminal**", which the installer creates (Start menu). It opens a terminal with the environment already active, so you do not need the command.

## 5. Build and flash

Connect the drone to the PC with a USB-C data cable and run the following. No driver is needed.

```cmd
sf build vehicle
sf flash vehicle
```

For the transmitter, use `controller` in place of `vehicle`. The illustrated steps continue in [chapter 3 of First Flight](../guides/first-flight.md#parts-en).

## 6. Where it is installed, and using an existing environment

### What gets installed where

Everything goes under a place called `SF_HOME`. The default is `C:\StampFly`, and the environment variable `SF_HOME` changes it. If `C:\StampFly` cannot be created, the installer shows a warning and uses `%LOCALAPPDATA%\StampFly`. ESP-IDF does not support paths with non-ASCII characters or spaces.

| Folder / File | Contents |
|----------------|----------|
| `SF_HOME\python\` | A private CPython 3.12 (`python.exe`) |
| `SF_HOME\esp-idf\` | A private ESP-IDF v5.5.2 (`--depth 1` clone) |
| `SF_HOME\espressif\` | Toolchain and virtual environment (`IDF_TOOLS_PATH`) |
| `SF_HOME\downloads\` | Cached downloads (skips re-fetching on a later re-install) |
| `SF_HOME\manifest.json` | Record of the installed Python/ESP-IDF versions, SHA-256, and install date |

### Legacy Mode (Use an Existing ESP-IDF -- Advanced)

If you already have an ESP-IDF and system Python on your machine and want to keep
using them, pass `install.bat --use-existing-idf` (or `--idf-path <path>`). This
mode requires a system Python 3.10-3.12.

| Command | Expected Result | If Missing |
|---------|----------------|------------|
| `python --version` | Python 3.10-3.12 (3.12 recommended) | `winget install Python.Python.3.12` |

It is auto-detected if installed in these locations:
- `%LOCALAPPDATA%\Programs\Python\Python3XX`
- `C:\Python3XX`
- pyenv-win

For other locations, run `set PATH=C:\your\python\path;%PATH%` before re-running
`install.bat --use-existing-idf`.

## 7. Troubleshooting

### The serial port does not appear

Check that you use a USB-C data cable, and try another USB socket. The drone is connected when it appears under "Ports (COM & LPT)" in Device Manager.

### Other problems

`curl.exe` or `tar.exe` not found, warnings about the `SF_HOME` path, `Dedicated environment is incomplete`, or `sf doctor` warning that it runs under a different Python: see ["7. Environment (Dedicated)" in the Troubleshooting Guide](../guides/troubleshooting.md#english). If Python is not found in legacy mode, see "Legacy Mode" in section 6.

## 8. Uninstall

```cmd
install.bat --uninstall
```

This removes the sf CLI and its config file, and the flashing app if you installed it. To also delete the dedicated environment (`SF_HOME`, about 4-6 GB), add `--purge`. It deletes without asking, so be careful.

```cmd
install.bat --uninstall --purge
```

## 9. Graphical installer

An installer called "StampFly Setup" also exists, but it is under test and not yet checked on each OS ([GUI Installer Guide](../guides/gui-installer.md#english)). Use the steps above.
