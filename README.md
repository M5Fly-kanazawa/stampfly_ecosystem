# StampFly Ecosystem

**手のひらサイズのドローン StampFly を飛ばし、その飛び方を決めるプログラムを自分で書き換えるための、ファームウェアと道具と教材の一式です。**

> **English:** Fly the palm-sized StampFly drone, then rewrite the program that flies it. [English version](#english)

制御や組み込みを、実際に飛ぶ機体で学びたい人、教えたい人、研究に使いたい人のためのものです。

<p align="center">
  <img src="docs/assets/readme/cg_stampfly_and_transmitter.jpg" width="49%" alt="机に並べた StampFly と送信機のCG">
  <img src="docs/assets/readme/cg_takeoff.webp" width="49%" alt="StampFly が床から離陸し、その場に浮いて、着陸するCGの動画">
</p>

絵と動画は、機体の 3D モデルから描いた CG です。[実機の写真と飛行記録](#evidence)は下にあります。

<a id="first-flight"></a>

## はじめて飛ばす

ファームウェア（機体の中で動くプログラム）を書き込むと、手を離してもその場に浮く飛行ができます。絵つきの手順書 **[はじめて飛ばす](docs/guides/first-flight.md)** を、上から順に進めてください。

| 段階と、すること | こう見えたら成功 |
|---|---|
| **1. 開発環境を入れる**<br>[電池の充電](docs/guides/first-flight.md#prepare)を始めてから、自分の PC の手順を開く: **[Windows](docs/setup/README.md#windows)**、**[macOS](docs/setup/README.md#macos)**、**[Ubuntu](docs/setup/README.md#ubuntu)** | 診断（`sf doctor`）の最後に `All checks passed!` か `Environment has warnings but should work.` |
| **2. [書き込む](docs/guides/first-flight.md#parts)**<br>機体と送信機を順に USB でつなぎ、段階 1 で入る `sf` コマンドで書き込む | `Flash successful` |
| **3. [組み合わせる](docs/guides/first-flight.md#pairing)**<br>送信機の画面で、自分の機体を選ぶ（初回だけ） | 送信機が飛行用の画面に変わる |
| **4. [飛ばす](docs/guides/first-flight.md#stop)**<br>床に置き、位置保持（POS HOLD）を選んで、左スティックをカチッと押し込む。もう一度押し込むと着陸する | 50 cm の高さで、手を離しても浮いている |

- **用意する物:** [機体](https://www.switch-science.com/products/11202)と[送信機](https://www.switch-science.com/products/9819)（電池つきで合わせて約 16,500 円、2026 年 10 月の国内価格）、データ通信用の USB-C ケーブル、空きが約 4〜6 GB（Windows は約 6〜8 GB）の PC。ソフトは無料です。
- **時間:** 充電に約 55 分（1 回で約 4 分飛べます）。導入は、回線の速さで数分から数十分と変わります。
- **注意:** 左スティックを押し込んだだけで離陸します。人のいない、2 m 四方より広い屋内で、先に[止め方](docs/guides/first-flight.md#stop)を覚えてから飛ばしてください。書き込むと、工場出荷時のプログラムは消えます（[戻し方](docs/guides/first-flight.md#restore)）。

機体がまだなくても、段階 1 を済ませれば、次の「自分の制御を書く」を PC の中で始められます。

<a id="write-control"></a>

## 自分の制御を書く

段階 1 で開発環境を入れた端末で、ひな形から自分のプロジェクト（ここでは `my_ctrl`）を作り、PC の中で飛ばします。動くのは、機体に書き込むのと同じプログラムです。端末を開き直したときは、先に[環境を有効に](docs/setup/README.md#after)します。

```bash
sf app new my_ctrl
sf app sils my_ctrl
```

離陸と高度の維持を自動で試し、次のように `PASS` と出れば成功です（出力の一部）。

```text
[INFO] scenario alt_flight.scn: PASS (exit 0, 14 checks, events=events.jsonl)
  [PASS] log_contains any 'Takeoff complete'  (found)
  [PASS] log_contains any 'Mode change: STABILIZE → ALT_HOLD'  (found)
```

次に `firmware/apps/my_ctrl/app_controller.cpp` をエディタで開いて式や数字を変え、もう一度試します。機体があれば、`sf app flash my_ctrl` で書き込んで飛ばせます。書き方は[独自プログラム開発入門](docs/guides/custom_program.md)にあります（C++ の基本と、PID 制御を聞いたことがある人向け）。

- **土台の仕様:** ESP32-S3、約 37 g、毎秒 400 回の制御。加速度・角速度、距離、床の動きのセンサで姿勢と位置を推定します（ESKF）。制御器も推定器も差し替えられます。詳しくは[仕様](docs/hardware/specifications.md)へ。
- **C++ を書かないとき:** [ブロックを並べて飛ばす](docs/guides/block_programming.md)か、[Python から飛ばす](tools/stampfly_py/README.md)こともできます。

<a id="evidence"></a>

## できたこと、まだのこと

<p align="center">
  <img src="docs/assets/readme/stampfly_on_hand.jpg" width="49%" alt="手のひらに載せた StampFly の実機の写真">
  <img src="docs/assets/readme/poshold_log_replay.webp" width="49%" alt="位置保持で浮いている StampFly の飛行記録を 3D で再生した動画">
</p>

左は実機の写真です。右は実機の飛行記録（2026-06-27）を 3D で再生したもので、撮影した映像ではありません。動きが見えるように、機体は 2 倍、傾きは 3 倍にしています。

- **実機で確かめた:** 手を離したまま約 22 秒その場に浮き、水平のずれは最大 16 cm でした（2026-09-08、1 回の飛行。機体自身の推定値）。[飛行の記録](analysis/datasets/flightlog/README.md)も公開しています。
- **自動で確かめている:** 開発環境の導入から機体のビルドまでを、Windows、macOS、Ubuntu の新しい環境で試しています（2027-01-01 に 3 つとも合格。追加の道具を除いた最小の構成）。ファームウェアを変えるたびに、PC の中の飛行試験も実行します。
- **まだ使えない、試験中:** [ブラウザからの書き込み](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/)と書き込みアプリ（OS ごとの確認がまだ）、宙返り（実機の初回が失敗し、既定で無効）、無線での位置測定（UWB。実機は未確認）、距離センサでの地図作り（PC の中だけ）、ROS 2 との連携（計画中）。
- **測っていない:** 位置のずれは、外の計測器では測っていません。USB での書き込みは、OS ごとの自動試験に入っていません。設計上は 1 つの無線チャンネルで 10 台まで同時に飛ばせますが、10 台で飛ばした記録はありません。

## やりたいこと別の案内

| やりたいこと | 読むもの |
|---|---|
| PC の中で、送信機を使って操縦を練習する | [シミュレータの使い方](docs/next_step.md#simulator) |
| 飛行を記録して、グラフや 3D 動画で調べる | [フライトログ可視化](docs/guides/flight-log-viz.md) |
| 授業や講習で使う（高校の教員向け 2 時間、研究者・教育者向け 1 日、大学生向け 5 日の資料） | [講習の資料](docs/events/README.md) |
| 電池を充電する、機体に付ける | [充電](docs/guides/first-flight.md#charge)、[付け方](docs/guides/first-flight.md#battery) |
| 送信機のボタンとメニューを知る | [送信機の使い方](docs/guides/controller.md) |
| 安全に飛ばす | [安全ガイド](docs/guides/safety.md) |
| `sf` コマンドを引く | [コマンド一覧](docs/commands/README.md) |
| 寸法、センサ、回路図を知る | [仕様](docs/hardware/specifications.md) |
| ファームウェアの設計を読む | [機体ファームウェア](firmware/vehicle/README.md)、[全体図](docs/overview.md) |
| 機体の 3D モデルを回して見る | [紹介ページ](https://m5fly-kanazawa.github.io/stampfly_ecosystem/) |
| 最新版に更新する | [更新のしかた](docs/guides/upgrading.md) |
| ほかの文書を探す | [検索できる文書サイト](https://m5fly-kanazawa.github.io/stampfly_ecosystem/docs/)、[文書の目録](docs/DOCUMENT_INDEX.md) |
| 困った、質問したい | [よくある問題](docs/guides/troubleshooting.md)、[質問する（Issues）](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues) |

## ライセンス

[MIT License](LICENSE) です。同梱しているセンサのドライバなどには、それぞれのライセンスがあります（[一覧](firmware/vehicle/NOTICE.md)）。StampFly は M5Stack が販売している機体で、ここのファームウェアは、工場出荷時に入っているものとは別のものです。

---

<a id="english"></a>

# StampFly Ecosystem (English)

**Firmware, tools and lessons for flying the palm-sized StampFly drone, and for rewriting the program that decides how it flies.**

It is for people who want to learn, teach or research control and embedded programming on a real drone. The pictures at the top of this page are computer graphics made from the 3D model; [a real photo and flight record](#evidence-en) are below.

<a id="first-flight-en"></a>

## Fly for the first time

Once you flash the firmware (the program that runs inside the drone), it can stay in place with your hands off the sticks. Follow the illustrated guide **[First Flight](docs/guides/first-flight.md#english)** from top to bottom.

| Stage and what you do | It works when |
|---|---|
| **1. Install the development environment**<br>[Start charging the battery](docs/guides/first-flight.md#prepare-en), then open the steps for your PC: **[Windows](docs/setup/README.md#windows-en)**, **[macOS](docs/setup/README.md#macos-en)**, **[Ubuntu](docs/setup/README.md#ubuntu-en)** | The check (`sf doctor`) ends with `All checks passed!` or `Environment has warnings but should work.` |
| **2. [Flash](docs/guides/first-flight.md#parts-en)**<br>Connect the drone, then the transmitter, by USB and flash them with the `sf` command from stage 1 | `Flash successful` |
| **3. [Pair](docs/guides/first-flight.md#pairing-en)**<br>Choose your drone on the transmitter's screen (once only) | The transmitter changes to the flight screen |
| **4. [Fly](docs/guides/first-flight.md#stop-en)**<br>Put the drone on the floor, choose position hold (POS HOLD) and press the left stick in until it clicks. Press it again to land | It stays in the air at 50 cm with your hands off |

- **You need:** the [drone](https://www.switch-science.com/products/11202) and [transmitter](https://www.switch-science.com/products/9819) (about 16,500 yen together in Japan, batteries included, October 2026), a USB-C data cable, and a PC with about 4-6 GB free (about 6-8 GB on Windows). The software is free.
- **Time:** charging takes about 55 minutes and gives about 4 minutes of flight. The installation takes from a few minutes to several tens of minutes, depending on your connection.
- **Caution:** pressing the left stick in is enough to take off. Fly indoors, in an area larger than 2 m x 2 m with nobody in it, and learn [how to stop](docs/guides/first-flight.md#stop-en) first. Flashing erases the factory program ([how to restore it](docs/guides/first-flight.md#restore-en)).

No drone yet? Finish stage 1, and you can write your own control and fly it in simulation on your PC.

<a id="write-control-en"></a>

## Write your own control

In the terminal where you installed the development environment in stage 1, create your own project (here `my_ctrl`) from a template and fly it in simulation on your PC. It runs the same program that you flash to the drone. In a new terminal, [activate the environment](docs/setup/README.md#after-en) first.

```bash
sf app new my_ctrl
sf app sils my_ctrl
```

This tries take-off and altitude hold automatically. It works when you see `PASS` (part of the output):

```text
[INFO] scenario alt_flight.scn: PASS (exit 0, 14 checks, events=events.jsonl)
  [PASS] log_contains any 'Takeoff complete'  (found)
  [PASS] log_contains any 'Mode change: STABILIZE → ALT_HOLD'  (found)
```

Next, open `firmware/apps/my_ctrl/app_controller.cpp` in an editor, change the formulas and numbers, and try again. With a drone, `sf app flash my_ctrl` flashes it for a real flight. The [Custom Program Guide](docs/guides/custom_program.md#english) shows how (you need basic C++, and to have heard of PID control).

- **The platform:** ESP32-S3, about 37 g, a 400 Hz control loop, and an ESKF that estimates attitude and position from the IMU, distance and optical-flow sensors. You can replace both the controller and the estimator. See the [specifications](docs/hardware/specifications.md#english).
- **Without writing C++:** fly it [by arranging blocks](docs/guides/block_programming.md#english) or [from Python](tools/stampfly_py/README.md#english).

<a id="evidence-en"></a>

## What works, what does not yet

<p align="center">
  <img src="docs/assets/readme/stampfly_on_hand.jpg" width="49%" alt="Photo of a real StampFly on a hand">
  <img src="docs/assets/readme/poshold_log_replay.webp" width="49%" alt="3D replay of a StampFly flight record in position hold">
</p>

Left: a photo of the real drone. Right: a real flight record (2026-06-27) replayed in 3D, not camera footage. To make the motion visible, the drone is drawn 2 times larger and its tilt 3 times stronger.

- **Checked on the real drone:** it stayed in place hands-off for about 22 s, with a horizontal error of at most 16 cm (2026-09-08, one flight, the drone's own estimate). [The flight records](analysis/datasets/flightlog/README.md#english) are public.
- **Checked automatically:** installing the development environment and building the drone firmware on fresh Windows, macOS and Ubuntu machines (all three passed on 2027-01-01, in the smallest configuration without the optional tools). Every firmware change also runs simulated flight tests.
- **Not usable yet, or under test:** [flashing from a browser](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/) and the flashing app (not yet checked on each OS), flips (the first try on the real drone failed; off by default), radio (UWB) positioning (not yet checked on the real drone), mapping with the distance sensors (simulation only), ROS 2 (planned).
- **Not measured:** the position error has not been measured with an external instrument. The automatic tests do not cover flashing over USB. By design, 10 drones can fly at once on one radio channel, but there is no record of 10 doing so.

## Find what you need

| I want to | Read |
|---|---|
| Practise piloting in simulation with the transmitter | [Using the Simulator](docs/next_step.md#simulator-en) |
| Record a flight and study it as graphs or a 3D video | [Flight Log Visualization](docs/guides/flight-log-viz.md#english) |
| Use it in a class or course (2 hours for high-school teachers, 1 day for researchers and educators, 5 days for university students) | [Course material](docs/events/README.md#english) (mostly in Japanese) |
| Charge the battery and put it in the drone | [Charging](docs/guides/first-flight.md#charge-en), [putting it in](docs/guides/first-flight.md#battery-en) |
| Learn the transmitter's buttons and menu | [Controller Guide](docs/guides/controller.md#english) |
| Fly safely | [Safety Guide](docs/guides/safety.md#english) |
| Look up an `sf` command | [Command reference](docs/commands/README.md#english) |
| See size, sensors and schematics | [Specifications](docs/hardware/specifications.md#english) |
| Read the firmware design | [Vehicle firmware](firmware/vehicle/README.md#english), [overview](docs/overview.md#english) |
| Turn the 3D model of the drone around | [Project page](https://m5fly-kanazawa.github.io/stampfly_ecosystem/) |
| Update to the latest version | [Upgrading Guide](docs/guides/upgrading.md#english) |
| Find another document | [Documentation site](https://m5fly-kanazawa.github.io/stampfly_ecosystem/docs/), [document index](docs/DOCUMENT_INDEX.md#english) |
| Get help or ask a question | [Troubleshooting](docs/guides/troubleshooting.md#english), [Issues](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues) |

## License

[MIT License](LICENSE). Bundled parts such as sensor drivers keep their own licenses ([list](firmware/vehicle/NOTICE.md)). StampFly is a drone sold by M5Stack, and the firmware here is different from the one installed at the factory.
