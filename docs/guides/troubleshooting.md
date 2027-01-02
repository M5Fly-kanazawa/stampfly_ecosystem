# よくある問題と解決方法

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 最初に見るもの

書き込み、組み合わせ（ペアリング）、最初の飛行でつまずいたときは、先に[はじめて飛ばす](first-flight.md)の「うまくいかないとき」を見てください。

## 2. WiFi 接続

| 問題 | 原因 | 解決策 |
|------|------|--------|
| StampFly の WiFi が見つからない | 機体の WiFi は既定では切れている | USB でつないで一度だけ WiFi を入れる（[手順](../next_step.md#wifi)）。入れた後は、電池と電源を確かめる |
| 接続しても通信できない | IP アドレスが違う | `192.168.10.1` を確認 |
| 接続が不安定 | 距離が遠い | StampFly に近づく（1m以内推奨）|
| タイムアウトエラー | ファームウェアが応答しない | StampFly を再起動 |

## 3. 飛行関連

| 問題 | 原因 | 解決策 |
|------|------|--------|
| 機体に電池が入らない | 前にある距離センサの基板を付けたまま入れようとしている | その基板を抜き、電池を基板の裏に差してから、一緒に前方から差し込む（[絵つきの手順](first-flight.md#battery)） |
| 電池が充電されない | 画面に近い USB の口につないでいる | 送信機の下の USB-C の口につなぐ（[手順](first-flight.md#charge)） |
| モータが回らない、離陸しない（低い音が 1 回鳴る） | USB から電気が来ている、電池が少ない（3.3 V 未満）、起動後の準備が終わっていない | USB を抜き、電池を確かめ、水平な床に置いて「ピッピッピッ」と鳴るまで待つ。理由は `sf monitor` の `status` で見られる |
| 位置保持なのに流れていく | 床に模様がない、暗い、画面が `-Pos HOLD-` でない | 模様のある明るい床で飛ばす。画面の表示を確かめる |
| どのモードでも一方向に流れる | 送信機のスティックの中央がずれている | 送信機のメニューの Calibration を行う（[送信機の使い方](controller.md)） |
| 急に落ちる | 電池の電圧低下、飛行中にモードを切り替えた | 電池を充電・交換する。モードは着陸してから切り替える |
| 水色に点滅する | 電池が少ない（3.4 V 以下） | 着陸して充電する |
| 振動する | PID ゲインが高すぎる | ゲインを下げる |

## 4. シミュレータ関連

| 問題 | 原因 | 解決策 |
|------|------|--------|
| VPython が起動しない | vpython が入っていない | `sf setup sim` |
| 送信機が認識されない | USB HID モードになっていない | 送信機の画面に `= USB HID MODE =` と出ているか確かめ、USB を差し直す |

## 5. グラフ表示（matplotlib）

| 症状 | 原因 | 解決策 |
|------|------|--------|
| `sf log viz` / `sf sysid fit --plot` でウィンドウが開かず、`FigureCanvasAgg is non-interactive, and thus cannot be shown` という警告だけが出て終わる | この Python の matplotlib（グラフ描画ライブラリ）に使える GUI バックエンド（ウィンドウ表示の仕組み）が無く、自動的に画面を出さない "Agg" バックエンドが選ばれている | 何もしなくても sf が自動でログの隣に `<ログ名>.png` を保存し、既定の画像ビューアで開く（下記参照）。恒久的に直したい場合は下表の対処を行う |
| `Can't find a usable init.tcl in the following directories: ...` という `TclError` で終了する | pyenv-win 等でインストールした Python の Tcl/Tk（Tkウィンドウ表示に必要な一式）が不完全 | 同上（sf が自動で PNG 保存に切り替える）。恒久的に直すには下表の「pyenv-win」の行を参照 |

**sf が自動で行うこと（2026-09 対応）:** `lib/sfcli/utils/plotting.py` が、matplotlib の GUI バックエンドを候補順（macOS: macosx → Qt → Tk、Windows: Tk → Qt → wx、Linux: Qt → GTK → Tk → wx）に1つずつ試し、実際に使える物だけを選ぶ。全て使えない場合だけ画面なしの "Agg" に切り替え、ログファイルと同じフォルダに `<ログ名>.png` を保存して OS 標準の画像ビューアで自動的に開く。この仕組みは `sf log viz` と `sf sysid fit/noise --plot` の両方に入っている。**さらに（2026-09 追加の根本対処）** インストーラ（`install.bat` / `install.sh`）と `sf upgrade` は、GUI バックエンドが使える状態かを毎回確認し、Tk（Tcl/Tk 一式）が使えない環境では sf の Python 環境に自動で PyQt6（Qt バインディング、GUI ウィンドウ表示の仕組みの一種）を導入する。既にインストール済みの環境でこれを今すぐ反映したい場合は `sf doctor --fix` を実行する。

**事前確認:** `sf doctor` を実行し、「Checking plot window support (matplotlib)」の項目を見る。`GUI backend: macosx`（等）と出れば正常、`GUI backend: NONE` ならこの節の対処が必要（`sf doctor --fix` で自動修復を試みる）。

**恒久的に直す方法:**

| 環境 | 対処 |
|------|------|
| まず試す | `sf doctor --fix`（sf の Python 環境に PyQt6 を自動導入する） |
| Windows（新規インストール） | python.org から Python を再インストールする際、「tcl/tk and IDLE」にチェックを入れる。その後 `install.bat` を再実行する |
| Windows / macOS 共通 | sf の Python 環境に Qt バックエンドを追加する: `pip install "PyQt6>=6.5,<7"` |
| Linux | `sudo apt install python3-tk`。PyQt6 導入済みなのに起動しない場合は `libxcb-cursor0`（Qt6 のプラットフォームプラグインが必要とするライブラリ。Ubuntu 22.04 以降で必要になることがある） |
| pyenv-win（`Can't find a usable init.tcl` の場合） | 環境変数 `TCL_LIBRARY` / `TK_LIBRARY` を、ベースにした Python 本体の `tcl\tcl8.6` / `tcl\tk8.6` フォルダに設定する |
| バックエンドを自分で固定したいとき | 環境変数 `MPLBACKEND` で明示指定する（例: `MPLBACKEND=agg`）|
| そもそもウィンドウ不要で保存だけでよいとき | `--save <ファイル名>`（`sf log viz`）や `--plot-output <ファイル名>`（`sf sysid fit/noise`）を付けて実行する |

## 6. 環境（専用環境）

2026-09 以降の新規インストールは、参加者の PC にある Python や ESP-IDF に依存しない
**専用環境**（`SF_HOME` 配下に自己完結した Python 3.12 + ESP-IDF v5.5.2 一式。
Windows は `C:\StampFly`、macOS/Linux は `~/.stampfly`）を既定で使います。
詳細は [アップグレードガイド](upgrading.md) の「専用環境への移行」を参照してください。

| 問題 | 原因 | 解決策 |
|------|------|--------|
| `sf` を実行すると意図しない ESP-IDF が使われる／エラーになる | Espressif 公式インストーラが作る「ESP-IDF PowerShell」「ESP-IDF Command Prompt」等のショートカットから開いた端末で `sf` を実行している。そのショートカットは公式インストーラ自身の ESP-IDF・Python を環境変数に設定してしまい、専用環境と競合する | 通常のターミナル（コマンドプロンプト等）を開き、「StampFly Terminal」（スタートメニュー / ~/Applications / アプリ一覧）から始めるか、`setup_env.bat` / `source setup_env.sh` を実行する |
| Windows で `install.bat` が `[ERROR] curl.exe not found.` / `tar.exe not found.` で終了する | 専用モードは `curl.exe` と `tar.exe` を使って専用 Python を取得する。両方とも Windows 10 バージョン 1803（2018年4月更新）以降に標準搭載だが、それより古い Windows には無い | Windows を更新するか、`install.bat --use-existing-idf` で旧来モード（システムの Python 3.10〜3.12 と自分の ESP-IDF を使う）に切り替える |
| `[WARN] Could not create C:\StampFly, using ...\StampFly instead.` の後、パスに非ASCII文字が含まれる警告が出る | `C:\StampFly` が作成できず、ユーザー名が日本語等の非ASCII文字を含むために `%LOCALAPPDATA%\StampFly` も非ASCIIパスになった。ESP-IDF は非ASCII・空白入りのパスに対応していない | 環境変数 `SF_HOME` に、空白も非ASCII文字も含まないパス（例: `C:\StampFly`）を設定してから `install.bat` を実行し直す |
| `setup_env.bat` / `source setup_env.sh` が `[ERROR] Dedicated environment is incomplete.`（専用環境が不完全です）で失敗する | `SF_HOME` 配下の専用 Python または ESP-IDF の `export.sh`/`export.bat` が見つからない（導入が途中で終わった、`SF_HOME` の中身を誤って削除した等） | 表示された `./install.sh`（または `install.bat`）をもう一度実行して、専用環境を再導入する |
| `sf doctor` が「sf is running under a different Python than the dedicated one」（専用の Python とは別の Python で動いている）と警告する | 専用環境への移行後、移行前から開いたままのターミナルを使い続けている（環境変数が更新されていない） | 新しいターミナルを開き直すか、同じターミナルで `setup_env.bat` / `source setup_env.sh` を再実行する |

---

<a id="english"></a>

## 1. Look here first

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

If you are stuck at flashing, pairing or the first flight, see "When it does not work" in [First Flight](first-flight.md#english) first.

## 2. WiFi Connection

| Issue | Cause | Solution |
|-------|-------|----------|
| Cannot find StampFly WiFi | The drone's WiFi is off by default | Connect by USB and switch it on once ([steps](../next_step.md#wifi-en)). After that, check the battery and the power |
| Connected but no communication | Wrong IP | Verify `192.168.10.1` |
| Unstable connection | Too far | Move closer (within 1m) |

## 3. Flight Issues

| Issue | Cause | Solution |
|-------|-------|----------|
| The battery does not go into the drone | The distance sensor board at the front is still on | Pull the board off, plug the battery into its back, then slide both in from the front ([steps with pictures](first-flight.md#battery-en)) |
| The battery does not charge | The cable is in the USB socket near the screen | Use the lower USB-C socket of the transmitter ([steps](first-flight.md#charge-en)) |
| The motors do not start, no take-off (one low sound) | Power from USB, a low battery (below 3.3 V), or the start-up is not finished | Unplug the USB cable, check the battery, put the drone on a level floor and wait for the three beeps. `status` in `sf monitor` shows the reason |
| Drifts away in position hold | A plain floor, a dark room, or the screen does not show `-Pos HOLD-` | Fly over a bright floor with a pattern. Check the screen |
| Drifts one way in every mode | The centre of the transmitter's sticks is off | Run Calibration in the transmitter's menu ([Controller Guide](controller.md#english)) |

## 4. Simulator

| Issue | Cause | Solution |
|-------|-------|----------|
| VPython does not start | vpython not installed | `sf setup sim` |
| The transmitter is not recognised | It is not in USB HID mode | Check that its screen shows `= USB HID MODE =`, then reconnect the USB cable |

## 5. Plot Window (matplotlib)

| Symptom | Cause | Solution |
|---------|-------|----------|
| `sf log viz` / `sf sysid fit --plot` opens no window, and only prints a `FigureCanvasAgg is non-interactive, and thus cannot be shown` warning before exiting | This Python's matplotlib (the plotting library) has no usable GUI backend (window-display mechanism), so it picked the headless "Agg" backend | sf now saves a `<log>.png` next to the log and opens it with the default image viewer automatically (see below). To fix it permanently, see the table below |
| Exits with `TclError: Can't find a usable init.tcl in the following directories: ...` | The Python install (often via pyenv-win) has an incomplete Tcl/Tk (the toolkit Tk windows need) | Same as above -- sf automatically switches to saving a PNG. For a permanent fix, see the "pyenv-win" row below |

**What sf now does automatically (added 2026-09):** `lib/sfcli/utils/plotting.py` tries each GUI backend in order (macOS: macosx -> Qt -> Tk; Windows: Tk -> Qt -> wx; Linux: Qt -> GTK -> Tk -> wx) and picks the first one that actually works. Only when none of them work does it fall back to the headless "Agg" backend, save a `<log>.png` next to the log file, and open it with the OS default image viewer. This applies to both `sf log viz` and `sf sysid fit/noise --plot`. **Also (2026-09 root fix):** the installer (`install.bat` / `install.sh`) and `sf upgrade` both check for a working GUI backend every time they run, and install PyQt6 (a Qt binding, one kind of GUI window-display mechanism) into the sf Python environment automatically when Tk (the Tcl/Tk toolkit) is unusable. For an existing install, run `sf doctor --fix` to apply this right now.

**To check:** run `sf doctor` and look at "Checking plot window support (matplotlib)". `GUI backend: macosx` (or similar) means it is working; `GUI backend: NONE` means this section applies (try `sf doctor --fix` for an automatic repair).

**Permanent fixes:**

| Environment | Fix |
|-------------|-----|
| Try this first | `sf doctor --fix` (installs PyQt6 into the sf Python environment automatically) |
| Windows (fresh install) | Reinstall Python from python.org with "tcl/tk and IDLE" checked, then run `install.bat` again |
| Windows / macOS | Install a Qt backend into the sf Python environment: `pip install "PyQt6>=6.5,<7"` |
| Linux | `sudo apt install python3-tk`. If PyQt6 is installed but still fails to start, also install `libxcb-cursor0` (a library the Qt6 platform plugin needs, sometimes missing on Ubuntu 22.04+) |
| pyenv-win (`Can't find a usable init.tcl`) | Set the `TCL_LIBRARY` / `TK_LIBRARY` environment variables to the base Python install's `tcl\tcl8.6` / `tcl\tk8.6` folders |
| To pin the backend yourself | Set the `MPLBACKEND` environment variable (e.g. `MPLBACKEND=agg`) |
| When a window is not needed at all | Pass `--save <file>` (`sf log viz`) or `--plot-output <file>` (`sf sysid fit/noise`) |

## 6. Environment (Dedicated)

New installs since 2026-09 default to a **dedicated environment**: a self-contained
Python 3.12 + ESP-IDF v5.5.2 under `SF_HOME` (Windows: `C:\StampFly`; macOS/Linux:
`~/.stampfly`), independent of any Python or ESP-IDF already on the machine. See
"Migrating to the dedicated environment" in the [Upgrading Guide](upgrading.md) for
details.

| Issue | Cause | Solution |
|-------|-------|----------|
| Running `sf` uses the wrong ESP-IDF, or errors out | `sf` is being run inside a terminal opened from one of Espressif's own shortcuts ("ESP-IDF PowerShell", "ESP-IDF Command Prompt", etc.). Those set environment variables for the OFFICIAL Espressif installer's own Python/ESP-IDF, which conflicts with the dedicated environment | Open a plain terminal and start from "StampFly Terminal" (Start Menu / ~/Applications / your app launcher), or run `setup_env.bat` / `source setup_env.sh` there |
| On Windows, `install.bat` exits with `[ERROR] curl.exe not found.` / `tar.exe not found.` | Dedicated mode fetches the private Python using `curl.exe` and `tar.exe`. Both ship with Windows 10 version 1803 (April 2018 Update) and later, but not with older Windows | Update Windows, or run `install.bat --use-existing-idf` to use the legacy mode (a system Python 3.10-3.12 and your own ESP-IDF) instead |
| After `[WARN] Could not create C:\StampFly, using ...\StampFly instead.`, a warning about non-ASCII characters in the path appears | `C:\StampFly` could not be created, and `%LOCALAPPDATA%\StampFly` also becomes a non-ASCII path when the Windows user name contains non-ASCII characters (e.g. Japanese). ESP-IDF does not support non-ASCII or space-containing paths | Set the `SF_HOME` environment variable to a path with no spaces and no non-ASCII characters (e.g. `C:\StampFly`), then run `install.bat` again |
| `setup_env.bat` / `source setup_env.sh` fails with `[ERROR] Dedicated environment is incomplete.` | The private Python or ESP-IDF's `export.sh`/`export.bat` under `SF_HOME` cannot be found (an interrupted install, or the contents of `SF_HOME` were deleted by hand) | Run the `./install.sh` (or `install.bat`) command shown in the message again to re-provision the dedicated environment |
| `sf doctor` warns "sf is running under a different Python than the dedicated one" | You are still using a terminal that was open before migrating to the dedicated environment, so its environment variables were never updated | Open a new terminal, or re-run `setup_env.bat` / `source setup_env.sh` in the same one |
