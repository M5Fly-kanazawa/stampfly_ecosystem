# StampFly Ecosystem

**手のひらサイズのドローン StampFly を、飛ばして、調べて、自分で書いた制御で飛ばすための、ファームウェアと道具と教材の一式です。**

> **English:** Firmware, tools and lessons for flying the palm-sized StampFly drone, and then flying it with control code you wrote yourself. [English version](#english)

### [開発環境を入れて、はじめて飛ばす](#setup)

Windows、macOS、Ubuntu の PC に、必要な道具をまとめて入れます（無料、約 4〜6 GB。Windows は約 2 GB 増えます）。機体と送信機は、電池つきで合わせて約 16,500 円です（[機体](https://www.switch-science.com/products/11202)、[送信機](https://www.switch-science.com/products/9819)、2026 年 10 月の国内価格）。機体がなくても、PC の中で飛ばすところから始められます。

<p align="center">
  <img src="docs/assets/readme/cg_stampfly_and_transmitter.jpg" width="49%" alt="机に並べた StampFly と送信機のCG">
  <img src="docs/assets/readme/cg_takeoff.webp" width="49%" alt="StampFly が床から離陸し、その場に浮いて、着陸するCGの動画">
</p>

2 つとも、機体の 3D モデルから描いた CG です。飛び方の説明のための絵で、飛行の記録ではありません。[実機の写真と飛行記録](#evidence)は下にあります。<br>*Both pictures are computer graphics made from the 3D model, not footage. [Real photo and flight record](#evidence-en)*

- **向いている人:** 制御や組み込みを、実際に飛ぶ機体で学びたい人、教えたい人、研究に使いたい人。
- **うれしいこと:** ファームウェア（機体の中で動くプログラム）を書き込むと、手を離してもその場に浮く飛行ができます。その中身は公開していて、一部を自分のコードに差し替え、PC の中で試してから実機で飛ばせます。

---

<a id="setup"></a>

## 1. 開発環境を入れる

この先の説明は、ほとんどが `sf` というコマンドを使います。最初に、自分の PC に合う所を上から順に実行してください。四角の中を 1 つずつ端末（文字で命令を打つ画面。Windows はコマンドプロンプト、macOS はターミナル）に貼り付けて Enter を押し、終わってから次に進みます。Python と ESP-IDF（ビルドの道具）は、専用のものが自動で入ります。

### Windows

コマンドプロンプトを開きます。Git がなければ先に入れ、終わったらコマンドプロンプトを開き直します。`winget` が見つからないときは、[Git のページ](https://git-scm.com/download/win)から入れます。

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

`C:\dev` に置くのは、フォルダ名に日本語や空白があるとビルドできないことがあるためです。

```cmd
setup_env.bat
sf doctor
```

### macOS

ターミナルを開きます。[Homebrew](https://brew.sh/) がなければ先に入れます（[入れ方](docs/setup/README.md#macos)）。

```bash
brew install cmake ninja dfu-util ccache
```

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

```bash
source setup_env.sh
sf doctor
```

### Ubuntu

端末を開きます。最後の行は、USB で書き込むための設定です。反映するには、ログインし直します。

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
sudo usermod -a -G dialout $USER
```

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

```bash
source setup_env.sh
sf doctor
```

### 3 つの OS で同じこと

- **途中の質問:** `Install the GUI Flasher ...?` には `n`、`Install the SILS ...?` にはそのまま Enter で答えます。SILS は、実機と同じプログラムを PC の中で飛ばす道具です。Windows では約 2 GB が加わり、数分から 20 分ほどかかります。Ubuntu では、途中で PC のパスワードも聞かれます。
- **こう見えたら成功:** `sf doctor` の最後に、`All checks passed!` か `Environment has warnings but should work.` と出ます。入れたばかりの PC では警告がいくつか並びますが、そのまま進めます。
- **次に端末を開いたとき:** もう一度 `setup_env.bat`（Windows）か `source setup_env.sh`（macOS、Ubuntu）を実行します。インストーラが作る「StampFly Terminal」から開けば、実行しなくても使えます。

うまくいかないとき、質問の意味を知りたいときは、[セットアップガイド](docs/setup/README.md)にあります。

## 2. 飛ばす

1. **機体をビルドして書き込む。** データ通信用の USB-C ケーブルで機体を PC につなぎ、次を実行します。
   ```bash
   sf build vehicle
   sf flash vehicle
   ```
2. **送信機にも書き込む。** 送信機につなぎ替えます。片方だけでは、つながりません。
   ```bash
   sf build controller
   sf flash controller
   ```
3. **機体と送信機を組み合わせる**（ペアリング。[やり方](docs/guides/first-flight.md#pairing)）。2 回目からは自動でつながります。
4. **床に置いて待つ。** 「ピッピッピッ」と鳴ったら準備完了です。
5. **送信機で位置保持（POS HOLD）を選び（[やり方](docs/guides/first-flight.md#fly)）、左スティックをカチッと押し込む。** 50 cm の高さまで自動で上がります。
6. **もう一度押し込む。** 自動で着陸します。急いで止めるときは、続けて 2 回押し込みます。モータが止まり、その場に落ちます。

**こう見えたら成功:** スティックから手を離しても、機体がその場に浮いています。

> **注意:** 位置保持と高度維持では、スティックを押し込んだだけで離陸します。人のいない、2 m 四方より広い場所で、機体から離れて押してください。書き込むと、工場出荷時のプログラムは消えます（[戻し方](docs/guides/first-flight.md#restore)）。

差し込み口とボタンの場所、うまくいかないときの見方は、絵のついた手順書「**[はじめて飛ばす](docs/guides/first-flight.md)**」にあります。電池 1 本で約 4 分飛べます（M5Stack の仕様）。

## 3. その先へ

どれも、1 章の開発環境で使えます。

| 段階 | 加えて用意する物 | できること |
|---|---|---|
| [シミュレータで飛ばす](docs/next_step.md#simulator) | 送信機 | 送信機を PC につなぎ、3D の画面で操縦の練習 |
| [自分の制御を書く](docs/guides/custom_program.md) | なし。実機で飛ばすときは機体と送信機 | C++ のひな形に自分の制御を書き、PC の中で試して実機へ |
| [記録して調べる](docs/guides/flight-log-viz.md) | 機体と送信機 | 毎秒 400 回の飛行記録を取り、グラフや 3D 動画にする |

機体も送信機もないときは、自分の制御を PC の中で飛ばすところから始められます。

```bash
sf app new my_ctrl       # ひな形から自分のプロジェクトを作る
sf app sils my_ctrl      # 実機と同じコードを PC の中で飛ばす
sf app flash my_ctrl     # 実機に書き込む（機体があるとき）
```

ひな形は、そのままでも飛びます。たとえば `firmware/apps/my_ctrl/app_controller.cpp` の次の値を変えると、前後の傾きを戻す力が変わります。

```cpp
constexpr float kPitchTorqueScale = 1.0f;
output.torque[1] *= kPitchTorqueScale;
```

C++ を書かない方法もあります。[Python から飛ばす](tools/stampfly_py/README.md)ことも、[ブロックを並べて飛ばす](docs/guides/block_programming.md)こともできます。

## 授業や講習で使う

これまでに開いた 3 つの講習の、スライドと手順書を公開しています（[講習の資料](docs/events/README.md)）。

| 講習 | 対象 | 内容 |
|---|---|---|
| 4 日間と競技会 1 日 | 大学生、大学院生 | モータ、センサ、P 制御で初飛行、システム同定、PID、姿勢推定 |
| 2 時間 | 高校の教員 | 操縦、開発環境、プログラムの書き換え、モータの制御 |
| 1 日 | 研究者、教育者 | 環境づくりから姿勢の安定化、シミュレータ、解析まで |

同時に飛ばせるのは、1 つの無線チャンネルで設計上 10 台までです。10 台を同時に飛ばした記録は、このリポジトリにはありません。

<a id="evidence"></a>

## できたこと、まだのこと

<p align="center">
  <img src="docs/assets/readme/stampfly_on_hand.jpg" width="49%" alt="手のひらに載せた StampFly の実機の写真">
  <img src="docs/assets/readme/poshold_log_replay.webp" width="49%" alt="位置保持で浮いている StampFly の飛行記録を 3D で再生した動画">
</p>

左は実機の写真です。右は実機の飛行記録（2026-06-27、位置保持）を 3D で再生したもので、撮影した映像ではありません。動きが見えるように、機体は 2 倍、傾きは 3 倍にしています。

| | 内容 |
|---|---|
| **実機で確かめた** | 位置保持で約 22 秒、手を離して浮き、水平のずれは最大 16 cm（2026-09-08、1 回の飛行）。[飛行の記録](analysis/datasets/flightlog/README.md)も公開しています |
| **自動で確かめている** | ファームウェアを変えるたびに、PC の中の飛行試験と、機体・送信機のビルドを実行。開発環境は、Windows、macOS、Ubuntu の新しい環境で、追加の道具を除いた最小の構成で、インストールから `sf doctor`、機体のビルドまでを実行（2027-01-01 に 3 つとも合格） |
| **まだ使えない、試験中** | 宙返り（実機の初回が失敗し、既定で無効）、無線での位置測定（UWB。実機は未確認）、距離センサでの地図作り（PC の中だけ）、ロボット用ソフト ROS 2 との連携（計画中）、送信機の UDP モード（今の機体では使えない）、[ブラウザからの書き込み](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/)と書き込みアプリ（OS ごとの確認がまだ） |
| **測っていない** | 位置保持のずれを、外の計測器で測った値。上の数字は機体自身の推定値です。ブロックの画面から実機を飛ばす通しの試験と、USB での書き込みの OS ごとの自動試験も、まだです |

## やりたいこと別の案内

| やりたいこと | 読むもの |
|---|---|
| 開発環境の詳しい説明を読む | [セットアップガイド](docs/setup/README.md) |
| 送信機のボタンとメニューを知る | [送信機の使い方](docs/guides/controller.md) |
| 安全に飛ばす | [安全ガイド](docs/guides/safety.md) |
| `sf` コマンドを引く | [コマンド一覧](docs/commands/README.md) |
| 寸法、センサ、回路図を知る | [仕様](docs/hardware/specifications.md) |
| ファームウェアの設計を読む | [機体ファームウェア](firmware/vehicle/README.md) |
| 全体の構成を知る | [全体図](docs/overview.md) |
| 最新版に更新する | [更新のしかた](docs/guides/upgrading.md) |
| 機体の 3D モデルを回して見る | [紹介ページ](https://m5fly-kanazawa.github.io/stampfly_ecosystem/) |
| 文書を探す | [検索できる文書サイト](https://m5fly-kanazawa.github.io/stampfly_ecosystem/docs/)、[文書の目録](docs/DOCUMENT_INDEX.md) |
| 困った | [よくある問題](docs/guides/troubleshooting.md)、[質問する（Issues）](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues) |

## ライセンス

[MIT License](LICENSE) です。同梱しているセンサのドライバなどには、それぞれのライセンスがあります（[一覧](firmware/vehicle/NOTICE.md)）。

StampFly は M5Stack が販売している機体です。ここで公開しているファームウェアは、工場出荷時に入っているものとは別のものです。

---

<a id="english"></a>

# StampFly Ecosystem (English)

**Firmware, tools and lessons for the palm-sized StampFly drone: fly it, study it, then fly it with control code you wrote yourself.**

- **For you if** you want to learn, teach or research control and embedded programming on something that really flies.
- **What you get:** firmware that lets the drone stay in place when you let go of the sticks, with its source code. Replace a part of it with your own code, try it in simulation on your PC, then fly it on the real drone.

### [Install the development environment and fly for the first time](#setup-en)

The tools install on Windows, macOS or Ubuntu (free, about 4-6 GB; about 2 GB more on Windows). The drone and its transmitter cost about 16,500 yen together in Japan, batteries included (October 2026: [drone](https://www.switch-science.com/products/11202), [transmitter](https://www.switch-science.com/products/9819)). Without a drone, you can start by flying in simulation on your PC. The two pictures at the top of this page are computer graphics made from the 3D model, not footage.

---

<a id="setup-en"></a>

## 1. Install the development environment

Most of what follows uses a command called `sf`. Start here: run the blocks for your OS from top to bottom. Paste one block at a time into your terminal, press Enter, and wait for it to finish. A private Python and ESP-IDF (the build tools) are installed automatically.

### Windows

Open Command Prompt. If you do not have Git, install it first, then close and reopen Command Prompt. If `winget` is not found, get it from the [Git page](https://git-scm.com/download/win).

```cmd
winget install Git.Git --accept-source-agreements --accept-package-agreements
```

```cmd
mkdir C:\dev
cd /d C:\dev
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
install.bat
```

```cmd
setup_env.bat
sf doctor
```

### macOS

Open Terminal. If you do not have [Homebrew](https://brew.sh/), install it first ([how](docs/setup/README.md#macos-en)).

```bash
brew install cmake ninja dfu-util ccache
```

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

```bash
source setup_env.sh
sf doctor
```

### Ubuntu

Open a terminal. The last line of the first block allows flashing over USB; log out and back in to apply it.

```bash
sudo apt update
sudo apt install -y git curl tar build-essential cmake ninja-build wget flex bison gperf ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
sudo usermod -a -G dialout $USER
```

```bash
git clone https://github.com/M5Fly-kanazawa/stampfly_ecosystem.git
cd stampfly_ecosystem
./install.sh
```

```bash
source setup_env.sh
sf doctor
```

### The same on all three

- **Questions on the way:** answer `n` to `Install the GUI Flasher ...?` and press Enter for `Install the SILS ...?`. SILS flies the same program as the real drone inside your PC. On Windows it adds about 2 GB and takes several to twenty-odd minutes. Ubuntu also asks for your password on the way.
- **It works when** `sf doctor` ends with `All checks passed!` or `Environment has warnings but should work.` A fresh PC shows a few warnings; you can go on.
- **The next time you open a terminal:** run `setup_env.bat` (Windows) or `source setup_env.sh` (macOS, Ubuntu) again. If you open "StampFly Terminal", which the installer creates, you do not need to.

If something goes wrong, or to see what the questions mean, read the [Setup Guide](docs/setup/README.md#english).

## 2. Fly

1. **Build and flash the drone.** Connect it to the PC with a USB-C data cable and run:
   ```bash
   sf build vehicle
   sf flash vehicle
   ```
2. **Flash the transmitter too.** Connect it instead of the drone. Flashing only one of them leaves them unable to connect.
   ```bash
   sf build controller
   sf flash controller
   ```
3. **Pair them** ([how](docs/guides/first-flight.md#pairing-en)). After that, they connect automatically.
4. **Put the drone on the floor and wait** for three beeps.
5. **Choose position hold (POS HOLD) on the transmitter ([how](docs/guides/first-flight.md#fly-en)) and push down the left stick until it clicks.** The drone climbs to 50 cm by itself.
6. **Push it down again.** The drone lands by itself. To stop at once, push it down twice in a row: the motors stop and the drone falls.

**It works when** the drone stays in place with your hands off the sticks.

> **Warning:** In position hold and altitude hold, pushing the stick down is enough to take off. Do it only in an area larger than 2 m x 2 m with nobody in it, and step back first. Flashing erases the factory program ([how to restore](docs/guides/first-flight.md#restore-en)).

**[First Flight](docs/guides/first-flight.md#english)** shows with pictures where the sockets and buttons are, and what to check when something goes wrong. One battery flies for about 4 minutes (M5Stack specification).

## 3. Going further

All of these use the development environment from chapter 1.

| Stage | What else you need | What you can do |
|---|---|---|
| [Fly in the simulator](docs/next_step.md#simulator-en) | The transmitter | Practise piloting in 3D with the transmitter connected to the PC |
| [Write your own control](docs/guides/custom_program.md#english) | Nothing. The drone and transmitter to fly it for real | Write your control in a C++ template, try it in simulation, then flash it |
| [Record and study](docs/guides/flight-log-viz.md#english) | The drone and transmitter | Record a flight 400 times per second, turn it into graphs or a 3D video |

Without a drone or transmitter, start by flying your own control in simulation.

```bash
sf app new my_ctrl       # create your project from a template
sf app sils my_ctrl      # fly the same code in simulation
sf app flash my_ctrl     # flash the real drone, when you have one
```

The template flies as it is. For example, changing this value in `firmware/apps/my_ctrl/app_controller.cpp` changes how strongly the drone corrects its forward/back tilt.

```cpp
constexpr float kPitchTorqueScale = 1.0f;
output.torque[1] *= kPitchTorqueScale;
```

You do not have to write C++: you can also [fly it from Python](tools/stampfly_py/README.md#english) or [by arranging blocks](docs/guides/block_programming.md#english).

## Teaching with it

Slides and guides of three courses we have run are public ([course material](docs/events/README.md#english), mostly in Japanese).

| Course | For | Contents |
|---|---|---|
| 4 days and a 1-day competition | University students | Motors, sensors, first flight with P control, system identification, PID, attitude estimation |
| 2 hours | High-school teachers | Flying, the development environment, editing a program, motor control |
| 1 day | Researchers and educators | From setup to attitude stabilisation, simulator and analysis |

By design, up to 10 drones can fly at once on one radio channel. This repository has no record of 10 flying at once.

<a id="evidence-en"></a>

## What works, what does not yet

<p align="center">
  <img src="docs/assets/readme/stampfly_on_hand.jpg" width="49%" alt="Photo of a real StampFly on a hand">
  <img src="docs/assets/readme/poshold_log_replay.webp" width="49%" alt="3D replay of a StampFly flight record in position hold">
</p>

Left: a photo of the real drone. Right: a real flight record (2026-06-27, position hold) replayed in 3D, not camera footage. The position is the drone's own estimate; the drone is drawn 2 times larger and its tilt 3 times stronger.

| | |
|---|---|
| **Checked on the real drone** | Hands-off position hold for about 22 s with a horizontal error of at most 16 cm (2026-09-08, one flight). [The flight record](analysis/datasets/flightlog/README.md#english) is public |
| **Checked automatically** | Every firmware change triggers simulated flight tests and builds both the drone and the transmitter firmware. The development environment is installed on fresh Windows, macOS and Ubuntu machines, in the smallest configuration without the optional tools, from the installer through `sf doctor` to building the drone firmware (all three passed on 2027-01-01) |
| **Not usable yet, or under test** | Flips (the first try on the real drone failed; off by default), radio (UWB) positioning (not yet checked on the real drone), mapping with the distance sensors (simulation only), ROS 2 (planned), the transmitter's UDP mode (does not work with the current drone firmware), [flashing from a browser](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/) and the flashing app (not yet checked on each OS) |
| **Not measured** | The position error seen by an external instrument; the numbers above are the drone's own estimate. Flying the real drone from the block page has not been tested end to end either, and flashing over USB is not part of the automatic tests on each OS |

## Find what you need

| I want to | Read |
|---|---|
| Read more about the development environment | [Setup Guide](docs/setup/README.md#english) |
| Learn the transmitter's buttons and menu | [Controller Guide](docs/guides/controller.md#english) |
| Fly safely | [Safety Guide](docs/guides/safety.md#english) |
| Look up an `sf` command | [Command reference](docs/commands/README.md#english) |
| See size, sensors and schematics | [Specifications](docs/hardware/specifications.md#english) |
| Read the firmware design | [Vehicle firmware](firmware/vehicle/README.md#english) |
| See how the parts fit together | [Overview](docs/overview.md#english) |
| Update to the latest version | [Upgrading Guide](docs/guides/upgrading.md#english) |
| View the drone in 3D | [Project page](https://m5fly-kanazawa.github.io/stampfly_ecosystem/) |
| Search the documents | [Documentation site](https://m5fly-kanazawa.github.io/stampfly_ecosystem/docs/), [document index](docs/DOCUMENT_INDEX.md#english) |
| Get help | [Troubleshooting](docs/guides/troubleshooting.md#english), [ask a question (Issues)](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues) |

## License

[MIT License](LICENSE). Bundled parts such as sensor drivers keep their own licenses ([list](firmware/vehicle/NOTICE.md)).

StampFly is a drone sold by M5Stack. The firmware published here is different from the one installed at the factory.
