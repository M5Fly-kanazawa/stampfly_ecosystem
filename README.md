# StampFly Ecosystem

**手のひらサイズのドローン StampFly を、飛ばして、調べて、自分で書いた制御で飛ばすための、ファームウェアと道具と教材の一式です。**

> **English:** Firmware, tools and lessons for flying the palm-sized StampFly drone, and then flying it with control code you wrote yourself. [English version](#english)

<p align="center">
  <img src="docs/assets/readme/stampfly_on_hand.jpg" width="49%" alt="手のひらに載せた StampFly の実機の写真">
  <img src="docs/assets/readme/poshold_log_replay.webp" width="49%" alt="位置保持で浮いている StampFly の飛行記録を 3D で再生した動画">
</p>

左は実機の写真、右は実機の飛行記録（2026-06-27、位置保持）を 3D で再生したものです。右は撮影した映像ではありません。動きが見えるように、機体は 2 倍、傾きは 3 倍にしています。<br>*Left: the real drone. Right: a real flight record replayed in 3D, not camera footage (drone drawn 2x larger, tilt 3x stronger).*

- **向いている人:** 制御や組み込みを、実際に飛ぶ機体で学びたい人、教えたい人、研究に使いたい人。
- **うれしいこと:** ファームウェア（機体の中で動くプログラム）を書き込むと、手を離してもその場に浮く飛行ができます。その中身は公開していて、一部を自分のコードに差し替え、PC の中で試してから実機で飛ばせます。

### [ブラウザから書き込んで、はじめて飛ばす](docs/guides/first-flight.md)

PC へのインストールは要りません。[StampFly](https://www.switch-science.com/products/11202) と[送信機](https://www.switch-science.com/products/9819)（電池つきで合わせて約 16,500 円、2026 年 10 月の国内価格）、データ通信用の USB-C ケーブル、Chrome か Edge が動く PC を使います。

---

## はじめて飛ばすまで

1. **機体と送信機の両方に書き込む。** ブラウザの画面でボタンを押します。片方だけでは、つながりません。
2. **機体と送信機を組み合わせる**（ペアリング）。2 回目からは自動でつながります。
3. **床に置いて待つ。** 「ピッピッピッ」と鳴ったら準備完了です。
4. **送信機で位置保持（POS HOLD）を選び、左スティックをカチッと押し込む。** 50 cm の高さまで自動で上がります。
5. **もう一度押し込む。** 自動で着陸します。急いで止めるときは、続けて 2 回押し込みます。モータが止まり、その場に落ちます。

**こう見えたら成功:** スティックから手を離しても、機体がその場に浮いています。

> **注意:** 位置保持と高度維持では、スティックを押し込んだだけで離陸します。人のいない、2 m 四方より広い場所で、機体から離れて押してください。書き込むと、工場出荷時のプログラムと保存した設定は消えます（[戻し方](docs/guides/first-flight.md#restore)）。

電池 1 本で約 4 分飛べます（M5Stack の仕様）。ボタンの位置、うまくいかないときの見方は、[はじめて飛ばす](docs/guides/first-flight.md)にあります。

## その先へ

| 段階 | 加えて用意する物 | できること |
|---|---|---|
| 1. [飛ばす](docs/guides/first-flight.md) | なし | 手を離しても留まる飛行 |
| 2. [シミュレータで飛ばす](docs/next_step.md#simulator) | [開発環境](docs/setup/README.md)（無料、約 4〜6 GB） | 送信機を PC につなぎ、3D の画面で操縦の練習 |
| 3. [自分の制御を書く](docs/guides/custom_program.md) | 同じ | C++ のひな形に自分の制御を書き、PC の中で試して実機へ |
| 4. [記録して調べる](docs/guides/flight-log-viz.md) | 同じ | 毎秒 400 回の飛行記録を取り、グラフや 3D 動画にする |

段階 3 は、開発環境に入っている `sf` コマンドで進みます。機体も送信機もないときは、2 行目までをシミュレーションで試せます。

```bash
sf app new my_ctrl       # ひな形から自分のプロジェクトを作る
sf app sils my_ctrl      # 実機と同じコードを PC の中で飛ばす
sf app flash my_ctrl     # 実機に書き込む
```

ひな形は、そのままでも飛びます。たとえば次の 1 行の値を変えると、前後の傾きを戻す力が変わります。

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
| 2 時間 | 高校の教員 | 操縦、ブラウザからの書き込み、モータの制御 |
| 1 日 | 研究者、教育者 | 環境づくりから姿勢の安定化、シミュレータ、解析まで |

同時に飛ばせるのは、1 つの無線チャンネルで設計上 10 台までです。10 台を同時に飛ばした記録は、このリポジトリにはありません。

## できたこと、まだのこと

| | 内容 |
|---|---|
| **実機で確かめた** | 位置保持で約 22 秒、手を離して浮き、水平のずれは最大 16 cm（2026-09-08、1 回の飛行）。[飛行の記録](analysis/datasets/flightlog/README.md)も公開しています |
| **自動で確かめている** | ファームウェアを変えるたびに、PC の中の飛行試験と、機体・送信機のビルドを実行 |
| **まだ使えない、試験中** | 宙返り（実機の初回が失敗し、既定で無効）、無線での位置測定（UWB。実機は未確認）、距離センサでの地図作り（PC の中だけ）、ロボット用ソフト ROS 2 との連携（計画中）、送信機の UDP モード（今の機体では使えない） |
| **測っていない** | 位置保持のずれを、外の計測器で測った値。上の数字は機体自身の推定値です。ブロックの画面から実機を飛ばす通しの試験も、まだです |

## やりたいこと別の案内

| やりたいこと | 読むもの |
|---|---|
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

The pictures at the top: a photo of the real drone (left), and a real flight record (2026-06-27, position hold) replayed in 3D (right). The replay is not camera footage. The position is the drone's own estimate, the drone is drawn 2 times larger and its tilt 3 times stronger.

- **For you if** you want to learn, teach or research control and embedded programming on something that really flies.
- **What you get:** firmware that lets the drone stay in place when you let go of the sticks, with its source code. Replace a part of it with your own code, try it in simulation on your PC, then fly it on the real drone.

### [Flash from your browser and fly for the first time](docs/guides/first-flight.md#english)

Nothing to install on the PC. You need a StampFly and its transmitter, both with batteries (about 16,500 yen together in Japan, October 2026: [drone](https://www.switch-science.com/products/11202), [transmitter](https://www.switch-science.com/products/9819)), a USB-C data cable, and a PC with Chrome or Edge.

---

## Your first flight

1. **Flash both the drone and the transmitter** by pressing a button on a web page. Flashing only one of them leaves them unable to connect.
2. **Pair them.** After that, they connect automatically.
3. **Put the drone on the floor and wait** for three beeps.
4. **Choose position hold (POS HOLD) on the transmitter and push down the left stick until it clicks.** The drone climbs to 50 cm by itself.
5. **Push it down again.** The drone lands by itself. To stop at once, push it down twice in a row: the motors stop and the drone falls.

**It works when** the drone stays in place with your hands off the sticks.

> **Warning:** In position hold and altitude hold, pushing the stick down is enough to take off. Do it only in an area larger than 2 m x 2 m with nobody in it, and step back first. Flashing erases the factory program and the saved settings ([how to restore](docs/guides/first-flight.md#restore-en)).

[First Flight](docs/guides/first-flight.md#english) shows where the buttons are and what to check when something goes wrong. One battery flies for about 4 minutes (M5Stack specification).

## Going further

| Stage | What else you need | What you can do |
|---|---|---|
| 1. [Fly](docs/guides/first-flight.md#english) | Nothing | Hands-off flight that stays in place |
| 2. [Fly in the simulator](docs/next_step.md#simulator-en) | [Development environment](docs/setup/README.md#english) (free, about 4-6 GB) | Practise piloting in 3D with the transmitter connected to the PC |
| 3. [Write your own control](docs/guides/custom_program.md#english) | Same | Write your control in a C++ template, try it in simulation, then flash it |
| 4. [Record and study](docs/guides/flight-log-viz.md#english) | Same | Record a flight 400 times per second, turn it into graphs or a 3D video |

Stage 3 uses the `sf` command, which comes with the development environment. Without a drone or transmitter you can still do the first two lines in simulation.

```bash
sf app new my_ctrl       # create your project from a template
sf app sils my_ctrl      # fly the same code in simulation
sf app flash my_ctrl     # flash the real drone
```

The template flies as it is. For example, changing the value in this line changes how strongly the drone corrects its forward/back tilt.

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
| 2 hours | High-school teachers | Flying, flashing from a browser, motor control |
| 1 day | Researchers and educators | From setup to attitude stabilisation, simulator and analysis |

By design, up to 10 drones can fly at once on one radio channel. This repository has no record of 10 flying at once.

## What works, what does not yet

| | |
|---|---|
| **Checked on the real drone** | Hands-off position hold for about 22 s with a horizontal error of at most 16 cm (2026-09-08, one flight). [The flight record](analysis/datasets/flightlog/README.md#english) is public |
| **Checked automatically** | Every firmware change triggers simulated flight tests and builds both the drone and the transmitter firmware |
| **Not usable yet, or under test** | Flips (the first try on the real drone failed; off by default), radio (UWB) positioning (not yet checked on the real drone), mapping with the distance sensors (simulation only), ROS 2 (planned), the transmitter's UDP mode (does not work with the current drone firmware) |
| **Not measured** | The position error seen by an external instrument; the numbers above are the drone's own estimate. Flying the real drone from the block page has not been tested end to end either |

## Find what you need

| I want to | Read |
|---|---|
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
