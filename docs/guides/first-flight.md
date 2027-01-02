# はじめて飛ばす

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

何も入れていない PC から始めて、手を離しても同じ場所に浮き続ける飛行をするまでの手順です。上から順に進めてください。

| 段階 | 章 |
|---|---|
| 1. 開発環境を入れる | [1 章](#prepare)で電池の充電を始め、待つ間に [2 章](#setup) |
| 2. 機体と送信機に書き込む | [3 章](#parts)、[4 章](#flash) |
| 3. 機体と送信機を組み合わせる | [5 章](#pairing) |
| 4. 飛ばす | [6 章](#stop)、[7 章](#fly) |

<a id="prepare"></a>

## 1. 用意する物と、電池の充電

| 物 | 説明 | 価格の目安 |
|---|---|---|
| StampFly（機体） | [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202) など。電池 1 本つき | 10,439 円 |
| 送信機 | [M5Atom Joystick](https://www.switch-science.com/products/9819)（AtomS3 つき）。電池 1 本つき。電池の充電もできる | 6,083 円 |
| USB-C ケーブル | データ通信用。充電専用のケーブルでは書き込めない | |
| PC | Windows、macOS、Ubuntu。空きが約 4〜6 GB（Windows は約 6〜8 GB） | |

価格はスイッチサイエンスの税込価格です（2026 年 10 月時点）。

<a id="charge"></a>

### 電池を充電する

**先に充電を始めます。** 電池は送信機で充電します。送信機も電池で動くので、機体用と送信機用の 2 本を用意し、いっしょに充電します。

1. 電池を、送信機の 2 本の溝（3）に入れる。溝の左の端にある口に、電池の端子を奥まで差し込む。
2. 送信機の**下の USB-C の口**（1）に、USB の充電器（コンセントにつなぐアダプタ）をつなぐ。画面のすぐ下にある口（2）は書き込み用で、つないでも充電できない。

![下の USB-C の口にケーブルを差した送信機のCG。1 が下の充電用の口、2 が画面のすぐ下の書き込み用の口、3 が 2 本の電池](../assets/readme/cg_battery_charge.jpg)

*CG。電池の模様は例です。*

**こう見えたら成功:** 電池の前のランプが、充電中は赤、終わると緑になります。

空の状態から約 55 分かかり、1 本で約 4 分飛べます（[M5Stack の仕様](https://docs.m5stack.com/ja/app/Atom_JoyStick_v1.1)）。充電中は目を離さないでください。待つ間に、2 章へ進みます。ケーブルが 1 本なら、充電が終わってから 4 章で使います。

<a id="setup"></a>

## 2. 開発環境を入れる

プログラムを機体用に変換する作業（ビルド）と、書き込みに使う `sf` コマンドを、PC に入れます。無料です。自分の PC の手順を開き、終わったら[3 章](#parts)に進みます。

**[Windows](../setup/README.md#windows)** ／ **[macOS](../setup/README.md#macos)** ／ **[Ubuntu](../setup/README.md#ubuntu)**

**こう見えたら成功:** `sf doctor` の最後に、`All checks passed!` か `Environment has warnings but should work.` と出ます。

<a id="parts"></a>

## 3. 各部の場所

この後の説明は、次の番号と名前を使います。

絵は、機体の 3D モデルから描いた CG です。

![StampFly を上から見たCGに、ボタン、ランプ、USB の位置を番号で示した図。上が前](../assets/readme/cg_parts_drone.jpg)

**機体**（上が前。StampS3 を載せた機体。v1.1 も配置はほぼ同じ）

| 番号 | 名前 | 使うとき |
|---|---|---|
| 1 | 機体のボタン | 組み合わせのやり直し、書き込みがうまくいかないとき |
| 2 | 状態のランプ | 準備の様子を色で示す（ケースの右後ろの角） |
| 3 | USB-C の差し込み口 | 書き込み |
| 4 | モードのランプ | 飛行モードを色で示す（機体の後ろの端） |

![送信機 Atom JoyStick のCGに、電源スイッチ、左ボタン、2 本のスティック、画面、電池の場所、USB の差し込み口を番号で示した図](../assets/readme/cg_parts_transmitter.jpg)

**送信機**

| 番号 | 名前 | 使うとき |
|---|---|---|
| 1 | 電源スイッチ | 右で入、左で切 |
| 2 | 左の黄色いボタン | 位置保持を選ぶ |
| 3 | 左スティック | 上下と向き。**カチッと押し込むと離陸、着陸** |
| 4 | 画面 | 画面そのものが押しボタンになっている |
| 5 | 右スティック | 前後と左右 |
| 6 | 電池の溝 | 送信機を動かす電池を入れる。機体の電池も[ここで充電する](#charge) |
| 7 | USB-C の差し込み口 | 書き込み。2 つ並ぶうちの、画面に近いほう。下の口は充電用 |

スティックの割り当ては、初めの設定（Mode 2）の場合です。左右を入れ替えた設定（Mode 3）では、3 と 5 の働きが逆になります。切り替え方は[送信機の使い方](controller.md)にあります。

<a id="flash"></a>

## 4. 書き込む

工場出荷時のプログラムを、このプロジェクトのファームウェアに入れ替えます。位置保持で飛ばすのも、後で自分の制御を書くのも、このファームウェアを使います。

書き込むと、工場出荷時のプログラムは消えます。戻し方は [9 章](#restore)にあります。**機体と送信機の両方**に書き込んでください。工場出荷時の送信機は、ここで書き込む機体とつながりません。

**① 端末を開き、開発環境を有効にする。** 開発環境を入れた端末をそのまま使うとき、「StampFly Terminal」を開いたときは、何も打たずに②へ進みます。

| OS | 打つもの |
|---|---|
| Windows | `cd /d C:\dev\stampfly_ecosystem` の後に `setup_env.bat` |
| macOS、Ubuntu | `cd ~/stampfly_ecosystem` の後に `source setup_env.sh` |

フォルダを別の所に置いたときは、その場所に読み替えます。

**② 機体を PC につなぐ。** 機体の 3 に、データ通信用の USB-C ケーブルを差します。USB から電気が来て、電源が入ります。送信機は、まだつなぎません。

![ノート PC と StampFly を USB ケーブルでつなぎ、画面で sf build vehicle と sf flash vehicle を実行しているCG](../assets/readme/cg_flash_drone.jpg)

*CG。画面の文字は、打つものと最後の行だけを抜き出した例です。行の頭の `$` は打ちません。*

**③ 機体のファームウェアをビルドして、書き込む。** 初めてのビルドには数分かかります。

```bash
sf build vehicle
```

```bash
sf flash vehicle
```

`Flash successful: vehicle` と出れば成功です。機体は自動で再起動し、起動音（ドミソ）を鳴らします。

**④ 送信機につなぎ替える。** 機体の USB を抜きます。送信機の電源を入れ、送信機の 7（**画面に近いほう**の差し込み口）に差します。

![ノート PC と送信機を USB ケーブルでつなぎ、画面で sf build controller と sf flash controller を実行しているCG](../assets/readme/cg_flash_transmitter.jpg)

**⑤ 送信機のファームウェアをビルドして、書き込む。**

```bash
sf build controller
```

```bash
sf flash controller
```

**こう見えたら成功:** `Flash successful: controller` と出ます。

| 見えること | すること |
|---|---|
| `No serial port detected` | 別のケーブルと別の差し込み口を試す |
| `Espressif devices are connected` | 機体と送信機が両方つながっている。書き込まない方を抜いて、もう一度動かす |
| つながらない、書き込みに失敗する | つなぐ物を抜き差しして増減するポートを調べ、`sf flash vehicle -p COM5`、`sf flash controller -p /dev/cu.usbmodem101` のように指定する。Windows はデバイスマネージャーの「ポート (COM と LPT)」、macOS は `ls /dev/cu.*`、Ubuntu は `ls /dev/ttyACM*` で見られる |

Ubuntu で `Permission denied` と出るときは、[USB の設定](../setup/README.md#ubuntu)の後に、ログインし直したかを確かめます。

機体で何度も失敗するときは、機体のボタン（機体の 1）を押しながら USB を差し直してから、もう一度書き込みます。

ブラウザから書き込むページと書き込みアプリもありますが、試験中です。OS ごとの確認がまだなので、今は上の方法を使ってください。

<a id="pairing"></a>

## 5. 機体と送信機を組み合わせる

初回だけの作業です（ペアリングと呼びます）。2 回目からは、電源を入れるだけでつながります。

<a id="battery"></a>

### 機体に電池を付ける

電池は、機体の**前方から**差し込みます。電池をつなぐ口は、機体の前にある「M5」と書かれた小さな板（距離センサの基板。以下「前の基板」）の裏にあります。この板を付けたままでは、電池は入りません。

1. 機体の USB ケーブルを抜く。前の基板をつまみ、前へまっすぐ抜く。

    ![StampFly の前から、M5 と書かれた前の基板を手前へ抜くCG](../assets/readme/cg_battery_1_remove.jpg)

2. 電池は、**黒い面を上、明るい印刷の面を下**にする。端子は片側が丸く、口と形が合う向きにだけ入る。

    ![電池の両面のCG。1 が明るい印刷の面、2 が黒い面](../assets/readme/cg_battery_sides.jpg)

    *1 の面を下、2 の面を上にします。*

3. 抜いた前の基板の裏にある**下側の白い口**に、電池の端子を奥まで差し込む。

    ![前の基板の裏を見たCG。2 つある口のうち、下側の白い口に電池の端子を差し込む](../assets/readme/cg_battery_2_attach.jpg)

4. 電池を、機体の前方から基板の下へ滑り込ませる。前の基板の上側の口を、機体の 8 本のピンにまっすぐ合わせて、奥まで押し込む。

    ![前の基板を付けた電池を、StampFly の前から差し込むCG](../assets/readme/cg_battery_3_insert.jpg)

*CG。機体の配線は省き、電池の模様は簡単にしています。電池は 320 mAh の例です。*

**こう見えたら成功:** 電源スイッチはありません。奥まで差し込むと、すぐに電源が入り、状態のランプが光ります。

- **入らないとき:** 力で押し込まず、いったん抜いて、ピンと口がずれていないかを見ます。配線の束が電池の通り道をふさいでいるときは、左右に分けて、その間に電池を通します。
- **外すとき:** 前の基板をつまみ、電池ごと前へまっすぐ抜きます。
- **USB より電池が先:** USB を先につなぐと、電源を入れ直すまで、前の距離センサが働きません。

### 送信機とつなぐ

1. 機体に[電池を付ける](#battery)。機体の電源が入り、組み合わせる送信機を探し始める。
2. 送信機の電源を切り、**画面（送信機の 4）を押しながら**電源を入れる。画面そのものがボタンで、横の小さなボタンではない。`=== PAIRING ===` と出たら、画面から指を離す。
3. 見つけた機体の番号が一覧に出る。右スティックの上下で自分の機体を選び、画面を押して決める。

![送信機の画面に機体の一覧が出て、機体の状態のランプが青く光っているCG](../assets/readme/cg_pairing.jpg)

*CG。左上は画面の拡大です。番号（A1B2）は例で、機体ごとに違います。*

近くでほかの人も組み合わせをしているときは、一覧に複数の機体が並びます。自分の機体の番号を確かめてから決めてください。番号は、機体を PC につなぎ、`sf monitor` の画面で `mac` と打つと出ます（MAC アドレスの下 4 桁）。

**こう見えたら成功:** 送信機が、`MODE` や `-STABILIZE-` の文字が並ぶ飛行用の画面に変わり、機体の状態のランプが青の点滅から緑になります。

機体が送信機を探さないときは、機体のボタン（機体の 1）を 3 秒ほど長押しします。前の組み合わせが消え、探し直します。

<a id="stop"></a>

## 6. 止め方を覚える

飛ばす前に読んでください。止めるのも、**左スティックの押し込み**です。

| 場面 | 操作 |
|---|---|
| ふつうに降ろす | 左スティックを 1 回押し込む。自動で着陸する |
| **すぐに止める** | 左スティックを続けて **2 回**押し込む。その場でモータが止まり、機体は落ちる |

これは、送信機の画面に `-Pos HOLD-`（位置保持）か `-Auto ALT-`（高度維持、ALT HOLD）と出ている場合です。どちらも選んでいないときは、1 回でモータが止まって落ちます。画面には `-STABILIZE-` の行も同時に出ますが、`-Pos HOLD-` が出ていれば、上の表のとおりです。

送信機との通信が切れたときや、電池の電圧が 3.0 V まで下がったときは、機体が自動で着陸に入ります。

<a id="fly"></a>

## 7. 飛ばす

**場所:** 人のいない、2 m 四方より広い屋内を選びます。床は、模様があるほうが場所を保ちやすくなります。機体は、下向きのカメラで床の模様の動きを見ているためです。プロペラとガードに傷がないことも確かめます。

1. 送信機の電源を入れる。5 章から続けるときは、送信機も機体も入れたままでよい。
2. 機体に[電池を付け](#battery)、前（「M5」と書かれた基板の側）を自分と反対に向けて平らな床に置き、触らずに待つ。「ピッピッピッ」と鳴ったら準備完了。動かすと、やり直しになる。
3. 送信機の**左の黄色いボタンを 2 回**押し、画面の表示を `-Pos HOLD-`（位置保持）にする。押すたびに `-Auto ALT-`、`-Pos HOLD-`、`-Mnual ALT-`（画面のつづりのまま）の順に変わるので、行きすぎたら `-Pos HOLD-` に戻るまで押す。機体のモードのランプは、マゼンタ（赤紫）になる。

    ![床に置いた StampFly を後ろから見たCG。状態のランプが緑、モードのランプが赤紫に光っている](../assets/readme/cg_ready.jpg)

    *CG。離陸の前は、状態のランプが緑、モードのランプが赤紫です。*

4. 手の届かない所まで機体から離れ、**左スティックを、カチッと押し込む**。
5. 機体が 50 cm の高さまで、自動で上がる。スティックから手を離す。
6. 左スティックをもう一度押し込むと、自動で着陸する。着陸の途中でまた押し込むと、その場でモータが止まって落ちるので、待つ。
7. モータが止まったら、機体の電池を外し、送信機の電源を切る。

**こう見えたら成功:** 手を離したまま、機体がその場に浮いています。揺れや、数 cm から 10 数 cm のずれはあります。

> **注意:** 左スティックを押し込んだだけで離陸します。機体の上に顔を出したり、飛んでいる機体に手を伸ばしたりしないでください。飛んでいる間は、黄色いボタンを押さないでください。高さを保つ機能が切れて、落ちることがあります。

動かすときは、スティックを少し倒して、離します。離した場所で止まります。右スティックで前後と左右、左スティックで上下と向きです。電池が少なくなると、機体の状態のランプ（機体の 2）が水色に点滅します。着陸して、電池を替えてください。

## 8. うまくいかないとき

| 見えること | 確かめること |
|---|---|
| 押し込んでも離陸しない（低い音が 1 回） | USB ケーブルを抜いたか。電池は足りるか。床に置いて「ピッピッピッ」と鳴るまで待ったか |
| いつまでも「ピッピッピッ」と鳴らない、状態のランプが赤でゆっくり点滅する | 持ち上げて、水平な床に置き直し、触らずに待つ |
| 送信機と機体がつながらない | 両方に書き込んだか。5 章をやり直す |
| 浮くが、流れていく | 画面が `-Pos HOLD-` か。無地の床や暗い部屋を避ける。送信機のメニューの Calibration で、スティックの中央を合わせ直す |

ほかの症状は[よくある問題](troubleshooting.md)、解決しないときは[質問（Issues）](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues)へどうぞ。使った機体の版（v1.1 など）と、どこまで進んだかを書いてください。

<a id="restore"></a>

## 9. 工場出荷時に戻す

機体、送信機を 1 つずつ USB でつなぎ、次を実行します。

```bash
sf flash vehicle --legacy
```

```bash
sf flash controller --legacy
```

M5Stack の書き込みツール M5Burner でも戻せます（[M5Stack の説明](https://docs.m5stack.com/ja/app/StampFly_v1.1)）。

## 10. 次にすること

| したいこと | 読むもの |
|---|---|
| PC の中で操縦を練習する | [シミュレータの使い方](../next_step.md#simulator) |
| ほかの飛び方を覚える | [飛行方法](../next_step.md#flying) |
| 自分の制御を書く | [独自プログラム開発入門](custom_program.md) |
| ブロックを並べて飛ばす | [ブロックプログラミング](block_programming.md) |

---

<a id="english"></a>

# First Flight

This guide starts from a PC with nothing installed and takes you to a flight that stays in place with your hands off the sticks. Follow it from top to bottom.

| Stage | Chapters |
|---|---|
| 1. Install the development environment | Start charging in [chapter 1](#prepare-en), then do [chapter 2](#setup-en) while you wait |
| 2. Flash the drone and the transmitter | [Chapter 3](#parts-en), [chapter 4](#flash-en) |
| 3. Pair them | [Chapter 5](#pairing-en) |
| 4. Fly | [Chapter 6](#stop-en), [chapter 7](#fly-en) |

<a id="prepare-en"></a>

## 1. What you need, and charging the battery

| Item | Notes | Price |
|---|---|---|
| StampFly (the drone) | For example [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202). One battery included | 10,439 yen |
| Transmitter | [M5Atom Joystick](https://www.switch-science.com/products/9819) (AtomS3 included). One battery included. It also charges the batteries | 6,083 yen |
| USB-C cable | A data cable. A charge-only cable cannot flash | |
| PC | Windows, macOS or Ubuntu with about 4-6 GB free (about 6-8 GB on Windows) | |

Prices are Switch Science (Japan), tax included, as of October 2026.

<a id="charge-en"></a>

### Charge the battery

**Start charging first.** The transmitter charges the batteries. It also runs on a battery itself, so prepare two, one for the drone and one for the transmitter, and charge them together.

1. Put the batteries into the two slots of the transmitter (3). Push the battery's connector all the way into the socket at the left end of the slot.
2. Connect a USB charger (the kind that goes into a wall outlet) to the **lower USB-C socket (1)** of the transmitter. The socket right below the screen (2) is for flashing and cannot charge.

![CG of the transmitter with a cable in its lower USB-C socket. 1 is the lower socket for charging, 2 is the socket for flashing right below the screen, 3 is the two batteries](../assets/readme/cg_battery_charge.jpg)

*CG. The pattern on the batteries is an example.*

**It works when:** the lamp in front of the battery is red while charging and turns green when it is done.

A full charge takes about 55 minutes and one battery flies for about 4 minutes ([M5Stack specification](https://docs.m5stack.com/en/app/Atom_JoyStick_v1.1)). Keep an eye on the batteries while they charge. Go on to chapter 2 while you wait. If you have only one cable, use it for chapter 4 when charging is done.

<a id="setup-en"></a>

## 2. Install the development environment

This puts the `sf` command on your PC. It builds the firmware (turns it into a form the drone can run) and flashes it. It is free. Open the steps for your PC, then go on to [chapter 3](#parts-en).

**[Windows](../setup/README.md#windows-en)** / **[macOS](../setup/README.md#macos-en)** / **[Ubuntu](../setup/README.md#ubuntu-en)**

**It works when** `sf doctor` ends with `All checks passed!` or `Environment has warnings but should work.`

<a id="parts-en"></a>

## 3. Where things are

The rest of this page uses these numbers and names.

The pictures are computer graphics (CG) made from the 3D model.

![CG top view of the StampFly with numbers on its button, lamps and USB socket. The front is at the top](../assets/readme/cg_parts_drone.jpg)

**Drone** (the front is at the top; drawn with the StampS3; v1.1 has nearly the same layout)

| No. | Name | When you use it |
|---|---|---|
| 1 | The drone's button | Pairing again, or when flashing fails |
| 2 | Status lamp | Shows by colour whether the drone is ready (right rear corner of the case) |
| 3 | USB-C socket | Flashing |
| 4 | Mode lamp | Shows the flight mode by colour (rear edge of the drone) |

![CG of the Atom JoyStick transmitter with numbers on its power switch, left button, two sticks, screen, battery slots and USB socket](../assets/readme/cg_parts_transmitter.jpg)

**Transmitter**

| No. | Name | When you use it |
|---|---|---|
| 1 | Power switch | Right is on, left is off |
| 2 | Left yellow button | Choosing position hold |
| 3 | Left stick | Up/down and heading. **Push it down until it clicks to take off and to land** |
| 4 | Screen | The screen itself is a push button |
| 5 | Right stick | Forward/back and left/right |
| 6 | Battery slots | Holds the battery that runs the transmitter. The drone's battery is [charged here](#charge-en) as well |
| 7 | USB-C socket | Flashing. The one closer to the screen of the two. The lower one is for charging |

The sticks are described for the initial setting (Mode 2). In Mode 3 the roles of 3 and 5 are swapped. The [Controller Guide](controller.md#english) shows how to switch.

<a id="flash-en"></a>

## 4. Flash

This replaces the factory program with the firmware of this project. You use this firmware both for flying in position hold and for writing your own control later.

Flashing erases the factory program. [Chapter 9](#restore-en) explains how to restore it. Flash **both the drone and the transmitter**: a transmitter with its factory program cannot connect to the drone you flash here.

**1. Open a terminal and activate the development environment.** If you are still in the terminal where you installed the environment, or opened "StampFly Terminal", skip to step 2.

| OS | Type |
|---|---|
| Windows | `cd /d C:\dev\stampfly_ecosystem`, then `setup_env.bat` |
| macOS, Ubuntu | `cd ~/stampfly_ecosystem`, then `source setup_env.sh` |

If you put the folder somewhere else, use that place instead.

**2. Connect the drone to the PC** with a USB-C data cable (drone 3). It gets power from USB and starts. Do not connect the transmitter yet.

![CG of a laptop connected to the StampFly by USB, running sf build vehicle and sf flash vehicle](../assets/readme/cg_flash_drone.jpg)

*CG. The screen is an example that shows only what you type and the last lines. Do not type the `$`.*

**3. Build and flash the drone firmware.** The first build takes a few minutes.

```bash
sf build vehicle
```

```bash
sf flash vehicle
```

It works when you see `Flash successful: vehicle`. The drone restarts by itself and plays its start-up sound (three rising notes).

**4. Connect the transmitter instead.** Unplug the drone. Switch the transmitter on and use its socket 7, the one **closer to the screen**.

![CG of a laptop connected to the transmitter by USB, running sf build controller and sf flash controller](../assets/readme/cg_flash_transmitter.jpg)

**5. Build and flash the transmitter firmware.**

```bash
sf build controller
```

```bash
sf flash controller
```

**It works when** you see `Flash successful: controller`.

| What you see | What to do |
|---|---|
| `No serial port detected` | Try another cable and another USB socket |
| `Espressif devices are connected` | The drone and the transmitter are both connected. Unplug the one you are not flashing and run the command again |
| It cannot connect, or flashing fails | Unplug the device and plug it in again to see which port comes and goes, then name it, for example `sf flash vehicle -p COM5` or `sf flash controller -p /dev/cu.usbmodem101`. Ports are listed under "Ports (COM & LPT)" in Device Manager on Windows, by `ls /dev/cu.*` on macOS and `ls /dev/ttyACM*` on Ubuntu |

If Ubuntu says `Permission denied`, check that you logged out and back in after the [USB setting](../setup/README.md#ubuntu-en).

If flashing the drone keeps failing, hold the drone's button (drone 1) while you plug in the USB cable, then flash again.

There is also a page for flashing from a browser, and a flashing app. Both are under test and not yet checked on each OS, so use the steps above for now.

<a id="pairing-en"></a>

## 5. Pair the drone and the transmitter

You do this once. After that, they connect automatically at power-on.

<a id="battery-en"></a>

### Put the battery in the drone

The battery goes in **from the front**. Its socket is on the back of the small plate marked "M5" at the front of the drone (the distance sensor board, called the front board below). The battery does not fit while this board is on the drone.

1. Unplug the USB cable from the drone. Hold the front board and pull it straight out to the front.

    ![CG of pulling the front board, marked M5, off the front of the StampFly](../assets/readme/cg_battery_1_remove.jpg)

2. Turn the battery so that its **black side is up and the brightly printed side is down**. The connector is round on one side and goes into the socket only one way.

    ![CG of both sides of the battery. 1 is the brightly printed side, 2 is the black side](../assets/readme/cg_battery_sides.jpg)

    *Side 1 faces down and side 2 faces up.*

3. Push the battery's connector all the way into the **lower, white socket** on the back of the front board.

    ![CG of the back of the front board. The battery's connector goes into the lower, white one of its two sockets](../assets/readme/cg_battery_2_attach.jpg)

4. Slide the battery under the main board from the front of the drone. Line up the upper socket of the front board with the 8 pins on the drone and push it all the way in.

    ![CG of sliding the battery, with the front board on it, into the front of the StampFly](../assets/readme/cg_battery_3_insert.jpg)

*CG. The wires of the drone are left out and the pattern on the battery is simplified. The battery is a 320 mAh example.*

**It works when:** there is no power switch. The drone turns on and its status lamp lights up as soon as the board is all the way in.

- **If it does not go in:** do not force it. Pull it out and check that the pins and the socket are lined up. If the wires block the way, part them to the left and right and pass the battery between them.
- **To take it out:** hold the front board and pull it straight out to the front, with the battery.
- **Battery before USB:** if you connect USB first, the front distance sensor stays off until you restart the drone.

### Connect the transmitter

1. [Put the battery in the drone](#battery-en). The drone starts and looks for a transmitter.
2. Switch the transmitter off, then switch it on **while pressing the screen** (transmitter 4). The screen itself is the button, not the small button beside it. Let go when `=== PAIRING ===` appears.
3. The drones it finds appear in a list. Choose yours by moving the right stick up or down, then press the screen.

![CG: the transmitter screen shows the list of drones and the status lamp of the drone is blue](../assets/readme/cg_pairing.jpg)

*CG. The upper left enlarges the screen. The number (A1B2) is an example; every drone has its own.*

If others are pairing nearby, several drones appear in the list. Check the number of your drone before you choose. To see it, connect the drone to the PC and type `mac` in `sf monitor` (the last 4 digits of the MAC address).

**It works when** the transmitter changes to the flight screen, with lines such as `MODE` and `-STABILIZE-`, and the status lamp of the drone turns from blinking blue to green.

If the drone is not looking for a transmitter, hold the drone's button (drone 1) for about 3 seconds. This clears the old pairing and starts again.

<a id="stop-en"></a>

## 6. Learn how to stop

Read this before you fly. **Pushing down the left stick** also stops the drone.

| Situation | What to do |
|---|---|
| Normal landing | Push down the left stick once. The drone lands by itself |
| **Stop at once** | Push down the left stick **twice** in a row. The motors stop and the drone falls |

This is when the transmitter shows `-Pos HOLD-` (position hold) or `-Auto ALT-` (altitude hold, ALT HOLD). With neither chosen, one push stops the motors and the drone falls. The screen shows `-STABILIZE-` at the same time, but as long as `-Pos HOLD-` is there, the table above applies.

The drone also starts landing by itself when it loses the transmitter, or when the battery voltage drops to 3.0 V.

<a id="fly-en"></a>

## 7. Fly

**Place:** choose an indoor area larger than 2 m x 2 m with nobody in it. A floor with a pattern helps the drone stay in place, because it watches the floor with a camera facing down. Check that the propellers and guards are not damaged.

1. Switch on the transmitter. If you come straight from chapter 5, leave both the transmitter and the drone on.
2. [Put the battery in the drone](#battery-en), put it on a flat floor with its front (the side with the plate marked "M5") pointing away from you, and do not touch it. Three beeps mean it is ready. Moving it starts the wait again.
3. Press the **left yellow button twice** on the transmitter until the screen shows `-Pos HOLD-` (position hold). Each press moves through `-Auto ALT-`, `-Pos HOLD-` and `-Mnual ALT-`, so keep pressing if you go past it. The mode lamp turns magenta.

    ![CG of the StampFly on the floor from behind. The status lamp is green and the mode lamp is magenta](../assets/readme/cg_ready.jpg)

    *CG. Before take-off, the status lamp is green and the mode lamp is magenta.*

4. Step back out of arm's reach and **push down the left stick until it clicks**.
5. The drone climbs to 50 cm by itself. Take your hands off the sticks.
6. Push down the left stick again and the drone lands by itself. Wait for it: one more push during the landing stops the motors and the drone falls.
7. When the motors have stopped, take the battery off the drone and switch off the transmitter.

**It works when** the drone stays in place with your hands off. Some sway, and an error from a few centimetres to a little over ten, is normal.

> **Warning:** Pushing down the left stick is enough to take off. Do not lean over the drone or reach for it in flight. Do not press the yellow buttons in flight: the drone can lose its height control and fall.

To move, tilt a stick a little and let go. The drone stops where you let go. The right stick moves it forward, back, left and right; the left stick moves it up and down and turns it. When the battery is low, the status lamp (drone 2) blinks light blue: land and change the battery.

## 8. When it does not work

| What you see | What to check |
|---|---|
| No take-off when you push down the stick (one low sound) | Is the USB cable unplugged? Is the battery charged? Did you wait for the three beeps on the floor? |
| The three beeps never come, or the status lamp blinks red slowly | Lift the drone, put it back on a level floor and do not touch it |
| The drone and the transmitter do not connect | Did you flash both? Repeat chapter 5 |
| It flies but drifts away | Does the screen show `-Pos HOLD-`? Avoid plain floors and dark rooms. Re-centre the sticks with Calibration in the transmitter's menu |

See [Troubleshooting](troubleshooting.md#english) for more, or [ask a question (Issues)](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/issues). Tell us the version of your drone (such as v1.1) and how far you got.

<a id="restore-en"></a>

## 9. Restore the factory firmware

Connect the drone and the transmitter by USB one at a time, and run:

```bash
sf flash vehicle --legacy
```

```bash
sf flash controller --legacy
```

You can also use M5Burner, the flashing tool from M5Stack ([M5Stack's page](https://docs.m5stack.com/ja/app/StampFly_v1.1)).

## 10. What next

| I want to | Read |
|---|---|
| Practise piloting in simulation | [Using the Simulator](../next_step.md#simulator-en) |
| Learn the other flight modes | [How to Fly](../next_step.md#flying-en) |
| Write my own control | [Custom Program Guide](custom_program.md#english) |
| Fly by arranging blocks | [Block Programming Guide](block_programming.md#english) |
