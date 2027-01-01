# はじめて飛ばす

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

StampFly と送信機にファームウェア（中で動くプログラム）を書き込み、手を離しても同じ場所に浮き続ける飛行をするまでの手順です。

> **先に済ませること:** [開発環境を入れて](../setup/README.md)、`sf doctor` の最後に `All checks passed!` か `Environment has warnings but should work.` と出ることを確かめてください。この手順は `sf` コマンドを使います。

## 1. 用意する物

| 物 | 説明 | 価格の目安 |
|---|---|---|
| StampFly（機体） | [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202) など。電池 1 本つき | 10,439 円 |
| 送信機 | [M5Atom Joystick](https://www.switch-science.com/products/9819)（AtomS3 つき）。機体の電池の充電もできる | 6,083 円 |
| USB-C ケーブル | データ通信用。充電専用のケーブルでは書き込めない | |
| PC | Windows、macOS、Ubuntu。[開発環境](../setup/README.md)を入れておく | |

価格はスイッチサイエンスの税込価格です（2026 年 10 月時点）。機体の電池は、送信機の充電口に差して充電します。飛べる時間は 1 本で約 4 分です（[M5Stack の仕様](https://docs.m5stack.com/ja/app/StampFly_v1.1)）。

## 2. 各部の場所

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
| 6 | 電池の場所 | 機体の電池もここで充電する |
| 7 | USB-C の差し込み口 | 書き込み。2 つ並ぶうちの、画面に近いほう |

スティックの割り当ては、初めの設定（Mode 2）の場合です。左右を入れ替えた設定（Mode 3）では、3 と 5 の働きが逆になります。切り替え方は[送信機の使い方](controller.md)にあります。

## 3. 電池を充電する

機体の電池を送信機の電池の場所（送信機の 6）に差し、送信機を USB-C ケーブルで電源につなぎます。空の状態から約 55 分かかります（M5Stack の仕様）。

## 4. 書き込む

工場出荷時のプログラムを、このプロジェクトのファームウェアに入れ替えます。位置保持で飛ばすのも、後で自分の制御を書くのも、このファームウェアを使います。

書き込むと、工場出荷時のプログラムは消えます。戻し方は [9 章](#restore)にあります。**機体と送信機の両方**に書き込んでください。工場出荷時の送信機は、ここで書き込む機体とつながりません。

**① 端末を開き、開発環境を有効にする。** 開発環境を入れた端末をそのまま使うとき、「StampFly Terminal」を開いたときは、何も打たずに②へ進みます。

| OS | 打つもの |
|---|---|
| Windows | `cd /d C:\dev\stampfly_ecosystem` の後に `setup_env.bat` |
| macOS、Ubuntu | `cd ~/stampfly_ecosystem` の後に `source setup_env.sh` |

**② 機体を PC につなぐ。** 機体の 3 に、データ通信用の USB-C ケーブルを差します。USB から電気が来て、電源が入ります。送信機は、まだつなぎません。

![ノート PC と StampFly を USB ケーブルでつなぎ、画面で sf build vehicle と sf flash vehicle を実行しているCG](../assets/readme/cg_flash_drone.jpg)

*CG。画面の文字は、打つものと最後の行だけを抜き出した例です。*

**③ 機体のファームウェアをビルドして、書き込む。** 初めてのビルドには数分かかります。

```bash
sf build vehicle
```

```bash
sf flash vehicle
```

**④ 送信機につなぎ替える。** 機体の USB を抜きます。送信機の電源を入れ、送信機の 7（**画面に近いほう**の差し込み口）に差します。

![ノート PC と送信機を USB ケーブルでつなぎ、画面で sf build controller と sf flash controller を実行しているCG](../assets/readme/cg_flash_transmitter.jpg)

**⑤ 送信機のファームウェアをビルドして、書き込む。**

```bash
sf build controller
```

```bash
sf flash controller
```

**こう見えたら成功:** それぞれの最後に `Flash successful: vehicle`、`Flash successful: controller` と出ます。機体は自動で再起動し、起動音（ドミソ）を鳴らします。

フォルダを別の所に置いたときは、その場所に読み替えてください。

| 見えること | すること |
|---|---|
| `No serial port detected` | 別のケーブルと別の差し込み口を試す |
| つながらない、書き込みに失敗する（ほかの USB 機器や Bluetooth がある PC） | 別のポートを選んでいることがある。機体を抜き差しして増減するポートを調べ、`sf flash vehicle -p COM5` のように指定する。Windows はデバイスマネージャーの「ポート (COM と LPT)」、macOS は `ls /dev/cu.*`、Ubuntu は `ls /dev/ttyACM*` で見られる |

機体で何度も失敗するときは、機体のボタン（機体の 1）を押しながら USB を差し直してから、もう一度書き込みます。

ブラウザから書き込むページと書き込みアプリもありますが、試験中です。OS ごとの確認がまだなので、今は上の方法を使ってください。

<a id="pairing"></a>

## 5. 機体と送信機を組み合わせる

初回だけの作業です（ペアリングと呼びます）。2 回目からは、電源を入れるだけでつながります。

1. USB ケーブルを抜き、機体に電池をつなぐ。機体の電源が入り、組み合わせる送信機を探し始める。
2. 送信機の電源を切り、**画面（送信機の 4）を押しながら**電源を入れる。
3. 見つけた機体の番号が一覧に出る。右スティックの上下で自分の機体を選び、画面を押して決める。

![送信機の画面に機体の一覧が出て、機体の状態のランプが青く光っているCG](../assets/readme/cg_pairing.jpg)

*CG。左上は画面の拡大です。番号（A1B2）は例で、機体ごとに違います。*

近くでほかの人も組み合わせをしているときは、一覧に複数の機体が並びます。自分の機体の番号を確かめてから決めてください。

**こう見えたら成功:** 送信機が、`MODE` や `-STABILIZE-` の文字が並ぶ飛行用の画面に変わり、機体の状態のランプが青の点滅から緑になります。

機体が送信機を探さないときは、機体のボタン（機体の 1）を 3 秒ほど長押しします。前の組み合わせが消え、探し直します。

## 6. 止め方を覚える

飛ばす前に読んでください。止めるのも、**左スティックの押し込み**です。

| 場面 | 操作 |
|---|---|
| ふつうに降ろす | 左スティックを 1 回押し込む。自動で着陸する |
| **すぐに止める** | 左スティックを続けて **2 回**押し込む。その場でモータが止まり、機体は落ちる |

これは位置保持（POS HOLD）と高度維持（ALT HOLD）の場合です。STABILIZE と ACRO では、1 回でモータが止まって落ちます。

送信機との通信が切れたときや、電池の電圧が 3.0 V まで下がったときは、機体が自動で着陸に入ります。

<a id="fly"></a>

## 7. 飛ばす

**場所:** 人のいない、2 m 四方より広い屋内を選びます。床は、模様があるほうが場所を保ちやすくなります。機体は、下向きのカメラで床の模様の動きを見ているためです。プロペラとガードに傷がないことも確かめます。

1. 送信機の電源を入れる。
2. 機体に電池をつなぎ、前（USB の反対側）を自分と反対に向けて平らな床に置き、触らずに待つ。「ピッピッピッ」と鳴ったら準備完了。動かすと、やり直しになる。
3. 送信機の**左の黄色いボタンを 2 回**押し、画面の表示を `-Pos HOLD-`（位置保持）にする。押すたびに `-Auto ALT-`、`-Pos HOLD-`、`-Mnual ALT-` の順に変わるので、行きすぎたら `-Pos HOLD-` に戻るまで押す。機体のモードのランプは、マゼンタ（赤紫）になる。

   ![床に置いた StampFly を後ろから見たCG。状態のランプが緑、モードのランプが赤紫に光っている](../assets/readme/cg_ready.jpg)

   *CG。離陸の前は、状態のランプが緑、モードのランプが赤紫です。*

4. 手の届かない所まで機体から離れ、**左スティックを、カチッと押し込む**。
5. 機体が 50 cm の高さまで、自動で上がる。スティックから手を離す。
6. 左スティックをもう一度押し込むと、自動で着陸する。

**こう見えたら成功:** 手を離したまま、機体がその場に浮いています。揺れや、数 cm から 10 数 cm のずれはあります。

> **注意:** 左スティックを押し込んだだけで離陸します。機体の上に顔を出したり、飛んでいる機体に手を伸ばしたりしないでください。飛んでいる間は、黄色いボタンを押さないでください。高さを保つ機能が切れて、落ちることがあります。

動かすときは、スティックを少し倒して、離します。離した場所で止まります。右スティックで前後と左右、左スティックで上下と向きです。電池が少なくなると、機体のランプが水色に点滅します。着陸して、電池を替えてください。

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

This guide flashes firmware (the program that runs inside) to the StampFly and its transmitter, and takes you to a flight that stays in place with your hands off the sticks.

> **Do this first:** [install the development environment](../setup/README.md#english) and check that `sf doctor` ends with `All checks passed!` or `Environment has warnings but should work.` This guide uses the `sf` command.

## 1. What you need

| Item | Notes | Price |
|---|---|---|
| StampFly (the drone) | For example [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202). One battery included | 10,439 yen |
| Transmitter | [M5Atom Joystick](https://www.switch-science.com/products/9819) (AtomS3 included). It also charges the drone's battery | 6,083 yen |
| USB-C cable | A data cable. A charge-only cable cannot flash | |
| PC | Windows, macOS or Ubuntu with the [development environment](../setup/README.md#english) installed | |

Prices are Switch Science (Japan), tax included, as of October 2026. The drone's battery is charged in the charging slot of the transmitter. One battery flies for about 4 minutes ([M5Stack specification](https://docs.m5stack.com/ja/app/StampFly_v1.1)).

## 2. Where things are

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
| 6 | Battery slots | The drone's battery is charged here as well |
| 7 | USB-C socket | Flashing. The one closer to the screen of the two |

The sticks are described for the initial setting (Mode 2). In Mode 3 the roles of 3 and 5 are swapped. The [Controller Guide](controller.md#english) shows how to switch.

## 3. Charge the battery

Insert the drone's battery into a battery slot of the transmitter (transmitter 6) and connect the transmitter to a USB power source with the USB-C cable. A full charge takes about 55 minutes (M5Stack specification).

## 4. Flash

This replaces the factory program with the firmware of this project. You use this firmware both for flying in position hold and for writing your own control later.

Flashing erases the factory program. [Chapter 9](#restore-en) explains how to restore it. Flash **both the drone and the transmitter**: a transmitter with its factory program cannot connect to the drone you flash here.

**1. Open a terminal and activate the development environment.** If you are still in the terminal where you installed the environment, or opened "StampFly Terminal", skip to step 2.

| OS | Type |
|---|---|
| Windows | `cd /d C:\dev\stampfly_ecosystem`, then `setup_env.bat` |
| macOS, Ubuntu | `cd ~/stampfly_ecosystem`, then `source setup_env.sh` |

**2. Connect the drone to the PC** with a USB-C data cable (drone 3). It gets power from USB and starts. Do not connect the transmitter yet.

![CG of a laptop connected to the StampFly by USB, running sf build vehicle and sf flash vehicle](../assets/readme/cg_flash_drone.jpg)

*CG. The screen is an example that shows only what you type and the last lines.*

**3. Build and flash the drone firmware.** The first build takes a few minutes.

```bash
sf build vehicle
```

```bash
sf flash vehicle
```

**4. Connect the transmitter instead.** Unplug the drone. Switch the transmitter on and use its socket 7, the one **closer to the screen**.

![CG of a laptop connected to the transmitter by USB, running sf build controller and sf flash controller](../assets/readme/cg_flash_transmitter.jpg)

**5. Build and flash the transmitter firmware.**

```bash
sf build controller
```

```bash
sf flash controller
```

**It works when** each ends with `Flash successful: vehicle` and `Flash successful: controller`. The drone restarts by itself and plays its start-up sound (three rising notes).

If you put the folder somewhere else, use that place instead.

| What you see | What to do |
|---|---|
| `No serial port detected` | Try another cable and another USB socket |
| It cannot connect, or flashing fails (on a PC with other USB or Bluetooth devices) | It may have chosen another port. Unplug and plug in the drone to see which port comes and goes, then name it, for example `sf flash vehicle -p COM5`. Ports are listed under "Ports (COM & LPT)" in Device Manager on Windows, by `ls /dev/cu.*` on macOS and `ls /dev/ttyACM*` on Ubuntu |

If flashing the drone keeps failing, hold the drone's button (drone 1) while you plug in the USB cable, then flash again.

There is also a page for flashing from a browser, and a flashing app. Both are under test and not yet checked on each OS, so use the steps above for now.

<a id="pairing-en"></a>

## 5. Pair the drone and the transmitter

You do this once. After that, they connect automatically at power-on.

1. Unplug the USB cable and connect the battery to the drone. The drone starts and looks for a transmitter.
2. Switch the transmitter off, then switch it on **while pressing the screen** (transmitter 4).
3. The drones it finds appear in a list. Choose yours by moving the right stick up or down, then press the screen.

![CG: the transmitter screen shows the list of drones and the status lamp of the drone is blue](../assets/readme/cg_pairing.jpg)

*CG. The upper left enlarges the screen. The number (A1B2) is an example; every drone has its own.*

If others are pairing nearby, several drones appear in the list. Check the number of your drone before you choose.

**It works when** the transmitter changes to the flight screen, with lines such as `MODE` and `-STABILIZE-`, and the status lamp of the drone turns from blinking blue to green.

If the drone is not looking for a transmitter, hold the drone's button (drone 1) for about 3 seconds. This clears the old pairing and starts again.

## 6. Learn how to stop

Read this before you fly. **Pushing down the left stick** also stops the drone.

| Situation | What to do |
|---|---|
| Normal landing | Push down the left stick once. The drone lands by itself |
| **Stop at once** | Push down the left stick **twice** in a row. The motors stop and the drone falls |

This is for position hold (POS HOLD) and altitude hold (ALT HOLD). In STABILIZE and ACRO, one push stops the motors and the drone falls.

The drone also starts landing by itself when it loses the transmitter, or when the battery voltage drops to 3.0 V.

<a id="fly-en"></a>

## 7. Fly

**Place:** choose an indoor area larger than 2 m x 2 m with nobody in it. A floor with a pattern helps the drone stay in place, because it watches the floor with a camera facing down. Check that the propellers and guards are not damaged.

1. Switch on the transmitter.
2. Connect the battery to the drone, put it on a flat floor with its front (the side opposite the USB socket) pointing away from you, and do not touch it. Three beeps mean it is ready. Moving it starts the wait again.
3. Press the **left yellow button twice** on the transmitter until the screen shows `-Pos HOLD-` (position hold). Each press moves through `-Auto ALT-`, `-Pos HOLD-` and `-Mnual ALT-`, so keep pressing if you go past it. The mode lamp turns magenta.

   ![CG of the StampFly on the floor from behind. The status lamp is green and the mode lamp is magenta](../assets/readme/cg_ready.jpg)

   *CG. Before take-off, the status lamp is green and the mode lamp is magenta.*

4. Step back out of arm's reach and **push down the left stick until it clicks**.
5. The drone climbs to 50 cm by itself. Take your hands off the sticks.
6. Push down the left stick again and the drone lands by itself.

**It works when** the drone stays in place with your hands off. Some sway, and an error from a few centimetres to a little over ten, is normal.

> **Warning:** Pushing down the left stick is enough to take off. Do not lean over the drone or reach for it in flight. Do not press the yellow buttons in flight: the drone can lose its height control and fall.

To move, tilt a stick a little and let go. The drone stops where you let go. The right stick moves it forward, back, left and right; the left stick moves it up and down and turns it. When the battery is low, the lamps blink light blue: land and change the battery.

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
