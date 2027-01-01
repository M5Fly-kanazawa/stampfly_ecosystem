# 次のステップ

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

[はじめて飛ばす](guides/first-flight.md)の次に読む文書です。PC の中で操縦を練習し、ほかの飛び方を覚え、自分のプログラムを書くところまで進みます。

| したいこと | 読む章 |
|---|---|
| PC の中で操縦を練習する | [2 章](#simulator) |
| 飛ばす前に確かめる、ほかの飛び方を覚える | [3 章](#preflight)、[4 章](#flying) |
| 開発環境なしで書き込む | [5 章](#no-build) |
| `sf` コマンドと、記録や PC からの操縦を使う | [6 章](#sf-cli)、[7 章](#developer) |

---

## 1. 必要なもの

### ハードウェア

| 項目 | 型番 | 備考 |
|-----|------|------|
| StampFly 機体 | v1.1 など | StampS3 または StampS3A を搭載 |
| コントローラ | M5Stack AtomS3 + Atom JoyStick | セットで使用 |
| USB-C ケーブル | - | データ通信用 |
| LiPoバッテリー | 1S 3.7V | 機体用 |

### ソフトウェア

[セットアップガイド](setup/README.md)の手順で開発環境を入れます。Python と ESP-IDF は、専用のものが自動で入ります。

<a id="simulator"></a>

## 2. シミュレータの使い方

機体がなくても、送信機（AtomS3 + Atom JoyStick）と PC があれば、3D シミュレータで操縦を練習できます。送信機は USB のゲームパッドとして使います。

### 送信機を準備する

送信機に一度も書き込んでいないときは、先に書き込みます。[ブラウザから書き込む](guides/first-flight.md)か、USB でつないで次を実行します。

```bash
sf build controller
sf flash controller
```

次に、送信機の通信モードを USB HID（PC のゲームパッドとして働くモード）に切り替えます。

| 手順 | 操作 |
|------|------|
| 1 | 画面（ボタンになっている）を押してメニューを開く |
| 2 | 右スティックの上下で `Comm: ESP-NOW` の行を選ぶ |
| 3 | 右ボタンを 2 回押す。`Comm: UDP`、`Comm: USB HID` の順に変わり、送信機が自動で再起動する |
| 4 | 画面に `= USB HID MODE =` と出たら完了 |

実機を飛ばすときは、同じ行で右ボタンを 1 回押して `Comm: ESP-NOW` に戻し、**送信機の電源を入れ直します**。

### 起動する

```bash
sf sim run vpython
```

ブラウザが自動で開き、3D ビューが表示されます。

### スティック操作

| 操作 | Mode 2（既定） | Mode 3 |
|-----|---------------|--------|
| スロットル（上昇/下降） | 左スティック上下 | 右スティック上下 |
| ロール（左右移動） | 右スティック左右 | 左スティック左右 |
| ピッチ（前後移動） | 右スティック上下 | 左スティック上下 |
| ヨー（旋回） | 左スティック左右 | 右スティック左右 |

### 飛ばし方

1. スロットルをゆっくり上げると、機体が浮く
2. ほかのスティックを少し倒して、行きたい方向へ動かす
3. スロットルを下げると、降りる

### ワールドオプション

| オプション | コマンド | 説明 |
|-----------|---------|------|
| 既定 | `sf sim run vpython` | 標準のワールド |
| リングワールド | `sf sim run vpython --world ringworld` | リング状の地形 |
| シード指定 | `sf sim run vpython --seed 12345` | 地形などの乱数シードを固定 |

### Genesis シミュレータ（任意・高精度物理）

VPython より高精度な物理演算を行うシミュレータです。別途インストールが必要です。

```bash
sf setup genesis
sf sim run genesis
```

### トラブルシューティング

| 症状 | 対処 |
|-----|------|
| コントローラが認識されない | 送信機の画面に `= USB HID MODE =` と出ているか確かめ、USB ケーブルを差し直す |
| スティックがドリフトする | メニューから「Calibration」を実行 |
| vpython が見つからない | `sf setup sim` を実行 |

<a id="preflight"></a>

## 3. 飛行前の確認

### チェックリスト

- [ ] 電池は十分に充電されているか（3.7 V 以上を推奨）
- [ ] プロペラが正しく付いていて、傷がないか
- [ ] 2 m 四方より広く、人がいないか
- [ ] 送信機のスティックから手を離しているか
- [ ] USB ケーブルを抜いたか（USB から電気が来ている間は離陸できない）
- [ ] 水平な床に置いて、「ピッピッピッ」と鳴るまで待ったか

### スティックモード (Mode 2 / Mode 3)

スティックモードは送信機のメニューで切り替えます（画面を押してメニューを開き、右スティックで `Stick: Mode 2` の行を選び、右ボタンで決定すると Mode 2 と Mode 3 が入れ替わります）。設定は保存され、次回以降も維持されます。既定は Mode 2、本書では Mode 3 を推奨します。詳細は [送信機の使い方](guides/controller.md) を参照してください。

<a id="flying"></a>

## 4. 飛行方法

書き込み、組み合わせ（ペアリング）、最初の飛行は[はじめて飛ばす](guides/first-flight.md)にあります。

### スティック配置

#### Mode 2

```
        左スティック              右スティック
     ┌─────────────┐          ┌─────────────┐
     │      ↑      │          │      ↑      │
     │   スロットル  │          │   ピッチ    │
     │ ←ヨー    ヨー→│          │←ロール ロール→│
     │      ↓      │          │      ↓      │
     └─────────────┘          └─────────────┘
```

#### Mode 3（推奨）

```
        左スティック              右スティック
     ┌─────────────┐          ┌─────────────┐
     │      ↑      │          │      ↑      │
     │   ピッチ     │          │   スロットル │
     │ ←ロール ロール→│          │ ←ヨー    ヨー→│
     │      ↓      │          │      ↓      │
     └─────────────┘          └─────────────┘
```

### 飛行モード

| モード | 自動で保つもの | 送信機の画面 | 離陸と着陸 |
|-------|------|------|------|
| POS HOLD（位置保持） | 傾き、高さ、場所 | `-Pos HOLD-` | 自動 |
| ALT HOLD（高度維持） | 傾き、高さ | `-Auto ALT-` | 自動 |
| STABILIZE（角度制御） | 傾き | `-Mnual ALT-`、`-STABILIZE-` | 手動 |
| ACRO（角速度制御） | なし | `-Mnual ALT-`、`-ACRO-` | 手動 |

送信機の左ボタンを押すたびに STABILIZE、ALT HOLD、POS HOLD の順に変わり、右ボタンで STABILIZE と ACRO が入れ替わります。**切り替えは、着陸してモータが止まっているときに行います。** 必要なセンサが使えないときは、STABILIZE に切り替わります。

### 自動で離着陸するモード（POS HOLD、ALT HOLD）

1. モードを選び、機体から離れる
2. スロットル側のスティックを押し込む。自動で 50 cm まで上がる
3. 上下はスロットルで動かす。スティックはばねで中央に戻り、手を離すとその高さで止まる
4. もう一度押し込むと自動で着陸する。着陸の途中でさらに押し込むと、その場でモータが止まる

### 手動で離着陸するモード（STABILIZE、ACRO）

1. スロットル側のスティックを押し込む。モータが回り始める
2. スロットルをゆっくり上げて浮かせる。高さは保たれないので、手を離さず細かく動かす
3. スロットルをゆっくり下げて着陸する
4. スティックを押し込むと、モータが止まる。**飛んでいる間に押すと、落ちる**

### 練習の順番

1. POS HOLD で、前後左右、向き、上下を 1 つずつ動かす
2. ALT HOLD で、流れる機体を自分で止める
3. STABILIZE で、高さも自分で保つ
4. ACRO は、シミュレータで慣れてから

<a id="no-build"></a>

## 5. ビルドせずに書き込む

開発環境を構築しなくても、ブラウザから実機にファームウェアを書き込めます。

### Web Flasher

| 項目 | 内容 |
|-----|------|
| URL | https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/ |
| 必要環境 | Chrome または Edge（Web Serial対応）＋ USB-Cケーブル（データ通信対応） |
| できること | 最新の GitHub Release のフルイメージをブラウザから直接書き込み |

### デスクトップ版（StampFly Flasher）

ブラウザ書き込み（Web Serial）は macOS の Chrome でクラッシュする既知の不具合があるほか、
ブラウザなしでオフライン書き込みしたい教室にも便利なため、デスクトップ GUI アプリも用意されています。

| 項目 | 内容 |
|-----|------|
| 入手先 | [リリースページ](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest)（v2026.07.1 以降のリリースに添付。Linux版は v2026.07.2 以降） |
| 対応 | Windows / macOS（Apple Silicon・Intel）/ Linux（x64） |
| 使い方 | ダウンロード → 起動 → 対象を選んで書き込み（macOS初回は右クリック→開く） |
| ソースから | `python3 tools/flasher_gui/stampfly_flasher.py`（要 `pip install esptool`）または `sf flash --gui` |
| `sf` 導入済みなら | `sf flasher install` でダウンロード〜SHA256検証〜ネイティブアプリ導入を自動化（詳細: [sf flasher](commands/sf-flasher.md)） |

<a id="sf-cli"></a>

## 6. sf CLI クイックスタート

**sf CLI** は、ビルド、書き込み、モニタ、ログ取得などをシンプルに実行できる統合コマンドラインツールです。

環境を有効化します（新しい端末を開くたびに実行。Windows は `setup_env.bat`）。

```bash
source setup_env.sh
```

環境を診断します。

```bash
sf doctor
```

機体ファームウェアをビルドし、書き込み、モニタを開きます。

```bash
sf build vehicle && sf flash vehicle -m
```

### よく使うコマンド

| コマンド | 説明 |
|---------|------|
| `sf build vehicle` | 機体ファームウェアをビルド |
| `sf flash vehicle -m` | 書き込み後にモニタを開く |
| `sf monitor` | シリアルモニタを開く |
| `sf log wifi` | 飛行を WiFi で記録する（先に[機体の WiFi を入れる](#wifi)） |
| `sf sim run vpython` | シミュレータを起動 |
| `sf app new my_ctrl` | 自分の制御則プロジェクトを作成（研究・実験用） |

**→ [コマンドリファレンス](commands/README.md)** | **[セットアップガイド](setup/README.md)**

<a id="developer"></a>

## 7. 開発者向け機能

<a id="wifi"></a>

### WiFi を使う準備

機体の WiFi は、既定では切れています。使うときは、USB でつないで `sf monitor` を開き、一度だけ次を入れます。

```text
wifi mode ap
param save
reboot
```

再起動すると、機体が `StampFly-XXYY` という名前の WiFi（XXYY は機体ごとに違う）を出します。パスワードは `stampfly` です。PC をこの WiFi につなぐと、次のコマンドが使えます。WiFi を使っている間も、送信機で操縦できます。

| 用途 | ポート | PC 側のコマンド |
|-----|-------|------------|
| 飛行コマンド・問い合わせ（Tello 風テキスト） | UDP 8889 | `sf takeoff`・`sf land`・`sf battery` など（[飛行コマンド](commands/flight-commands.md)） |
| 状態の表示（50Hz） | UDP 5005 | `sf telemetry`（`--web` でブラウザ表示） |
| 400Hz の記録 | UDP 8890 | `sf log wifi` |

接続のしかたと全ポートは [Tello 互換 API リファレンス](architecture/tello-api-reference.md)にあります。

### 記録と解析

| コマンド | 説明 |
|---------|------|
| `sf log wifi -d 30` | WiFi で 30 秒間記録する |
| `sf log list` | ログ一覧を表示 |
| `sf log analyze` | フライトログを解析 |

### 校正（キャリブレーション）

ジャイロは、電源を入れて床に置いている間に自動で校正されます。コマンドは要りません。地磁気センサは既定では使っていません。使うときの校正は [sf cal](commands/sf-cal.md) にあります。

### CLI（コマンドラインインターフェース）

```bash
sf monitor
```

主要コマンド:

| コマンド | 説明 |
|---------|------|
| `help` | コマンド一覧 |
| `status` | システム状態 |
| `sensor` | センサデータ表示 |
| `motor test 1 30` | モータ 1 を 30% で回転（プロペラを外して使う） |
| `param list` | 設定値の一覧（PID ゲインなど）。変更は `param set <名前> <値>`、保存は `param save` |

### Tello SDK 互換 API（プログラムからの飛行制御）

コントローラでの通常操作に加えて、Vehicle は **Tello SDK 互換の UDP コマンド**（`UDP:8889`）を受け付け、
`djitellopy` など既存の Tello 用 Python プログラムがほぼ無改変で動作します。例（`tools/stampfly_py` 配下）:

```bash
python3 tools/stampfly_py/example_djitellopy.py
```

対応コマンド一覧・安全上の注意は [`tools/stampfly_py/README.md`](../tools/stampfly_py/README.md) を
参照してください。**送信機は安全装置として中立位置でONのまま保持してください**（スティックを動かせば
いつでもパイロットが介入・停止できます）。

### 自分の制御則・推定器を書く

`sf app new my_ctrl` から始めて、自分の制御則や推定器を vehicle 本体に組み込み、SILS で確認して実機で飛ばすまでの流れは [独自プログラム開発入門](guides/custom_program.md) を参照してください。

## 8. さらに学ぶ

| リンク | 説明 |
|-------|------|
| [コマンドリファレンス](commands/README.md) | sf CLI の全コマンド |
| [独自プログラム開発入門](guides/custom_program.md) | 自分の制御や推定を書いて飛ばす |
| [フライトログ可視化](guides/flight-log-viz.md) | 記録をグラフや動画にする |
| [講習の資料](events/README.md) | 4+1 日、2 時間、1 日の講習のスライドと手順書 |
| [firmware/vehicle/README.md](../firmware/vehicle/README.md) | 機体ファームウェア詳細 |
| [firmware/controller/README.md](../firmware/controller/README.md) | コントローラ詳細 |
| [tools/stampfly_py/README.md](../tools/stampfly_py/README.md) | Tello SDK 互換 API 詳細 |

---

<a id="english"></a>

# Next Steps

Read this after [First Flight](guides/first-flight.md#english). It takes you through practising inside the PC, learning the other flight modes, and starting to write your own program.

| I want to | Chapter |
|---|---|
| Practise piloting inside the PC | [2](#simulator-en) |
| Check before a flight, learn the other flight modes | [3](#preflight-en), [4](#flying-en) |
| Flash without a development environment | [5](#no-build-en) |
| Use the `sf` command, record flights, fly from the PC | [6](#sf-cli-en), [7](#developer-en) |

---

## 1. What You Need

### Hardware

| Item | Model | Notes |
|------|-------|-------|
| StampFly Vehicle | v1.1, etc. | With StampS3 or StampS3A |
| Controller | M5Stack AtomS3 + Atom JoyStick | Used together |
| USB-C Cable | - | A data cable |
| LiPo Battery | 1S 3.7V | For vehicle |

### Software

Install the development environment with the [Setup Guide](setup/README.md#english). A private Python and ESP-IDF are installed automatically.

<a id="simulator-en"></a>

## 2. Using the Simulator

You can practise piloting in a 3D simulator without a drone: you need the transmitter (AtomS3 + Atom JoyStick) and a PC. The transmitter acts as a USB gamepad.

### Prepare the transmitter

If you have never flashed the transmitter, do that first: [from a browser](guides/first-flight.md#english), or connect it by USB and run:

```bash
sf build controller
sf flash controller
```

Then switch its communication mode to USB HID (it acts as a gamepad for the PC).

| Step | Action |
|------|--------|
| 1 | Press the screen (it is a button) to open the menu |
| 2 | Move the right stick up or down to select the `Comm: ESP-NOW` row |
| 3 | Press the right button twice. The row changes to `Comm: UDP`, then `Comm: USB HID`, and the transmitter restarts by itself |
| 4 | It is done when the screen shows `= USB HID MODE =` |

To fly the real drone again, press the right button once on the same row to return to `Comm: ESP-NOW`, then **switch the transmitter off and on**.

### Launch

```bash
sf sim run vpython
```

A browser opens automatically with the 3D view.

### Stick Controls

| Control | Mode 2 (Default) | Mode 3 |
|---------|------------------|--------|
| Throttle | Left stick up/down | Right stick up/down |
| Roll | Right stick left/right | Left stick left/right |
| Pitch | Right stick up/down | Left stick up/down |
| Yaw | Left stick left/right | Right stick left/right |

### How to Fly

1. Raise the throttle slowly and the drone lifts off
2. Tilt the other stick a little to move where you want
3. Lower the throttle to come down

### World Options

| Option | Command | Description |
|--------|---------|-------------|
| Default | `sf sim run vpython` | Standard world |
| Ring world | `sf sim run vpython --world ringworld` | Ring-shaped terrain |
| Fixed seed | `sf sim run vpython --seed 12345` | Fix the random seed for terrain, etc. |

### Genesis Simulator (Optional, High-Precision Physics)

A higher-precision physics simulator than VPython. Requires a separate installation.

```bash
sf setup genesis
sf sim run genesis
```

### Troubleshooting

| Symptom | Solution |
|---------|----------|
| Controller not recognized | Check that the transmitter shows `= USB HID MODE =`, then reconnect the USB cable |
| Stick drifting | Run "Calibration" from menu |
| vpython not found | Run `sf setup sim` |

<a id="preflight-en"></a>

## 3. Pre-flight Checks

### Checklist

- [ ] The battery is charged (3.7 V or more recommended)
- [ ] The propellers are attached correctly and not damaged
- [ ] The area is larger than 2 m x 2 m and nobody is in it
- [ ] Your hands are off the transmitter's sticks
- [ ] The USB cable is unplugged (the drone does not take off while it gets power from USB)
- [ ] You put the drone on a level floor and waited for the three beeps

### Stick Mode (Mode 2 / Mode 3)

The stick mode is switched from the controller menu: press the screen to open the menu, select the `Stick: Mode 2` row with the right stick, and press the right button to toggle between Mode 2 and Mode 3. The setting is saved and kept for later sessions. The default is Mode 2; this guide recommends Mode 3. See the [Controller Guide](guides/controller.md) for details.

<a id="flying-en"></a>

## 4. How to Fly

Flashing, pairing and the first flight are in [First Flight](guides/first-flight.md#english).

### Stick Layout

#### Mode 2

```
        Left Stick                Right Stick
     ┌─────────────┐          ┌─────────────┐
     │      ↑      │          │      ↑      │
     │   Throttle   │          │    Pitch    │
     │ ←Yaw    Yaw→ │          │←Roll   Roll→│
     │      ↓      │          │      ↓      │
     └─────────────┘          └─────────────┘
```

#### Mode 3 (Recommended)

```
        Left Stick                Right Stick
     ┌─────────────┐          ┌─────────────┐
     │      ↑      │          │      ↑      │
     │    Pitch     │          │   Throttle  │
     │←Roll   Roll→ │          │ ←Yaw    Yaw→│
     │      ↓      │          │      ↓      │
     └─────────────┘          └─────────────┘
```

### Flight modes

| Mode | What it holds for you | Transmitter screen | Take-off and landing |
|------|-------------|-----------------|--------|
| POS HOLD (position hold) | Tilt, height, place | `-Pos HOLD-` | Automatic |
| ALT HOLD (altitude hold) | Tilt, height | `-Auto ALT-` | Automatic |
| STABILIZE (angle control) | Tilt | `-Mnual ALT-`, `-STABILIZE-` | Manual |
| ACRO (rate control) | Nothing | `-Mnual ALT-`, `-ACRO-` | Manual |

Each press of the left button moves through STABILIZE, ALT HOLD and POS HOLD; the right button switches between STABILIZE and ACRO. **Change the mode only after landing, with the motors stopped.** If a sensor the mode needs is not available, the drone falls back to STABILIZE.

### Modes with automatic take-off and landing (POS HOLD, ALT HOLD)

1. Choose the mode and step back
2. Press the throttle stick in. The drone climbs to 50 cm by itself
3. Move up and down with the throttle. The stick returns to the centre by a spring, and the drone stays at that height when you let go
4. Press it in again to land automatically. One more press during the landing stops the motors at once

### Modes with manual take-off and landing (STABILIZE, ACRO)

1. Press the throttle stick in. The motors start
2. Raise the throttle slowly to lift off. The height is not held, so keep adjusting it
3. Lower the throttle slowly to land
4. Press the stick in to stop the motors. **Pressing it in flight makes the drone fall**

### Order of practice

1. POS HOLD: move one direction at a time
2. ALT HOLD: stop the drifting drone yourself
3. STABILIZE: hold the height yourself as well
4. ACRO: only after practising in the simulator

<a id="no-build-en"></a>

## 5. Flashing Without Building

You can flash firmware to the real hardware straight from your browser — no build environment needed.

### Web Flasher

| Item | Details |
|------|---------|
| URL | https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/ |
| Requirements | Chrome or Edge (Web Serial support) + a USB-C data cable |
| What it does | Flashes the latest GitHub Release full firmware image directly from the browser |

### Desktop App (StampFly Flasher)

A desktop GUI app is also available — the browser flasher (Web Serial) has a known bug that
crashes Chrome on macOS, and some classrooms need offline/no-browser flashing anyway.

| Item | Details |
|------|---------|
| Get it | [Releases page](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest) (attached to releases from v2026.07.1 onward; Linux build from v2026.07.2 onward) |
| Supported | Windows / macOS (Apple Silicon and Intel) / Linux (x64) |
| Usage | Download → launch → select target → flash (on macOS, right-click → Open the first time) |
| From source | `python3 tools/flasher_gui/stampfly_flasher.py` (requires `pip install esptool`) or `sf flash --gui` |
| If `sf` is set up | `sf flasher install` automates download, SHA256 verification, and native-app install (details: [sf flasher](commands/sf-flasher.md)) |

<a id="sf-cli-en"></a>

## 6. sf CLI Quick Start

**sf CLI** is an integrated command-line tool for build, flash, monitor, log capture, and more.

Activate the environment (run in every new terminal; on Windows use `setup_env.bat`).

```bash
source setup_env.sh
```

Run the diagnostics.

```bash
sf doctor
```

Build the vehicle firmware, flash it, and open the monitor.

```bash
sf build vehicle && sf flash vehicle -m
```

### Common Commands

| Command | Description |
|---------|-------------|
| `sf build vehicle` | Build vehicle firmware |
| `sf flash vehicle -m` | Flash and open monitor |
| `sf monitor` | Open serial monitor |
| `sf log wifi` | Record a flight over WiFi (first [switch on the WiFi](#wifi-en)) |
| `sf sim run vpython` | Run simulator |
| `sf app new my_ctrl` | Create your own control-law project (research/experiments) |

**→ [Command Reference](commands/README.md)** | **[Setup Guide](setup/README.md)**

<a id="developer-en"></a>

## 7. Developer Features

<a id="wifi-en"></a>

### Getting ready to use WiFi

The drone's WiFi is off by default. To use it, connect the USB cable, open `sf monitor` and enter this once:

```text
wifi mode ap
param save
reboot
```

After the restart the drone provides a WiFi network named `StampFly-XXYY` (XXYY differs for each drone). The password is `stampfly`. Connect the PC to it and the commands below work. You can keep flying with the transmitter while the WiFi is in use.

| Purpose | Port | Entry on the PC |
|---------|------|-----------------|
| Flight commands and queries (Tello-style text) | UDP 8889 | `sf takeoff`, `sf land`, `sf battery`, ... ([flight commands](commands/flight-commands.md)) |
| Live state display (50 Hz) | UDP 5005 | `sf telemetry` (`--web` for the browser) |
| 400 Hz recording | UDP 8890 | `sf log wifi` |

See the [Tello-compatible API reference](architecture/tello-api-reference.md#english) for how to connect and for every port.

### Recording and analysis

| Command | Description |
|---------|-------------|
| `sf log wifi -d 30` | Record over WiFi for 30 seconds |
| `sf log list` | List logs |
| `sf log analyze` | Analyze a flight log |

### Calibration

The gyro is calibrated automatically while the drone rests on the floor after power-on. No command is needed. The magnetometer is off by default; see [sf cal](commands/sf-cal.md) if you use it.

### CLI

```bash
sf monitor
```

| Command | Description |
|---------|-------------|
| `help` | List of commands |
| `status` | System status |
| `sensor` | Sensor data |
| `motor test 1 30` | Run motor 1 at 30% (remove the propellers first) |
| `param list` | List of settings such as PID gains. Change with `param set <name> <value>`, keep with `param save` |

### Tello SDK-Compatible API (Programmatic Flight Control)

In addition to normal controller operation, the Vehicle accepts **Tello SDK-compatible UDP
commands** (`UDP:8889`), so existing Tello Python programs (e.g. `djitellopy`) run nearly
unmodified. Example (under `tools/stampfly_py`):

```bash
python3 tools/stampfly_py/example_djitellopy.py
```

See [`tools/stampfly_py/README.md`](../tools/stampfly_py/README.md) for the full command list
and safety notes. **Keep the paired RC transmitter ON with neutral sticks as a safety device**
— the pilot can intervene and stop the vehicle at any time by moving a stick.


### Writing Your Own Controller or Estimator

Starting from `sf app new my_ctrl`, to build your own control law or estimator into the vehicle firmware, verify it in SILS, and fly it on the real drone, see the [Custom Program Guide](guides/custom_program.md).

## 8. Learn More

| Link | Description |
|------|-------------|
| [Command Reference](commands/README.md) | All sf CLI commands |
| [Custom Program Guide](guides/custom_program.md#english) | Write and fly your own control or estimator |
| [Flight Log Visualization](guides/flight-log-viz.md#english) | Turn records into graphs and videos |
| [Course material](events/README.md#english) | Slides and guides of the 4+1-day, 2-hour and 1-day courses |
| [firmware/vehicle/README.md](../firmware/vehicle/README.md) | Vehicle firmware details |
| [firmware/controller/README.md](../firmware/controller/README.md) | Controller details |
| [tools/stampfly_py/README.md](../tools/stampfly_py/README.md) | Tello SDK-compatible API details |
</content>
