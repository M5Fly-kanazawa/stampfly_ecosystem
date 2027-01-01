# はじめて飛ばす

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

StampFly と送信機に、ブラウザからファームウェア（中で動くプログラム）を書き込み、手を離しても同じ場所に浮き続ける飛行をするまでの手順です。PC へのインストールは要りません。

## 1. 用意する物

| 物 | 説明 | 価格の目安 |
|---|---|---|
| StampFly（機体） | [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202) など。電池 1 本つき | 10,439 円 |
| 送信機 | [M5Atom Joystick](https://www.switch-science.com/products/9819)（AtomS3 つき）。機体の電池の充電もできる | 6,083 円 |
| USB-C ケーブル | データ通信用。充電専用のケーブルでは書き込めない | |
| PC | Windows、Linux、ChromeOS は Chrome か Edge を使う。Mac は下の注意を読む | |

価格はスイッチサイエンスの税込価格です（2026 年 10 月時点）。機体の電池は、送信機の充電口に差して充電します。飛べる時間は 1 本で約 4 分です（[M5Stack の仕様](https://docs.m5stack.com/ja/app/StampFly_v1.1)）。

**Mac の人へ:** Mac の Chrome と Edge では、書き込みの途中でブラウザが落ちる不具合が知られています。[書き込みアプリ StampFly Flasher](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest) を使ってください。初回は、アイコンを右クリックして「開く」を選びます。

## 2. 各部の場所

この後の説明は、次の番号と名前を使います。

![StampFly を上から見た写真に、ボタン、ランプ、USB の位置を番号で示した図。上が前](../assets/readme/stampfly_parts.jpg)

**機体**（写真は上が前。StampS3 を載せた機体の写真。v1.1 も配置はほぼ同じ）

| 番号 | 名前 | 使うとき |
|---|---|---|
| 1 | 機体のボタン | 組み合わせのやり直し、書き込みがうまくいかないとき |
| 2 | 状態のランプ | 準備の様子を色で示す（ケースの右後ろの角） |
| 3 | USB-C の差し込み口 | 書き込み |
| 4 | モードのランプ | 飛行モードを色で示す（機体の後ろの端） |

![送信機 Atom JoyStick の写真に、電源スイッチ、左ボタン、2 本のスティック、画面の位置を番号で示した図](../assets/readme/atom_joystick_parts.jpg)

**送信機**

| 番号 | 名前 | 使うとき |
|---|---|---|
| 1 | 電源スイッチ | 右で入、左で切 |
| 2 | 左の黄色いボタン | 位置保持を選ぶ |
| 3 | 左スティック | 上下と向き。**カチッと押し込むと離陸、着陸** |
| 4 | 画面 | 画面そのものが押しボタンになっている |
| 5 | 右スティック | 前後と左右 |

スティックの割り当ては、初めの設定（Mode 2）の場合です。左右を入れ替えた設定（Mode 3）では、3 と 5 の働きが逆になります。切り替え方は[送信機の使い方](controller.md)にあります。

## 3. 電池を充電する

機体の電池を送信機の充電口（画面の奥の 2 段の溝）に差し、送信機を USB-C ケーブルで電源につなぎます。空の状態から約 55 分かかります（M5Stack の仕様）。

## 4. 書き込む

工場出荷時のプログラムを、このプロジェクトのファームウェアに入れ替えます。位置保持で飛ばすのも、後で自分の制御を書くのも、このファームウェアを使います。

書き込むと、工場出荷時のプログラムと保存した設定は消えます。戻し方は [9 章](#restore)にあります。**機体と送信機の両方**に書き込んでください。工場出荷時の送信機は、ここで書き込む機体とつながりません。

1. PC で[書き込みのページ](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/)を開く。
2. 機体を USB-C ケーブルで PC につなぐ。USB から電気が来て、電源が入る。
3. 「StampFly 本体」の「インストール」を押し、「USB JTAG/serial debug unit」のような名前のポートを選ぶ。
4. 初めてのときは「Erase device」にチェックを入れて進める。終わると、機体は自動で再起動する。
5. 送信機も同じように書き込む。電源を入れ、画面の手前に並ぶ 2 つの差し込み口のうち、**画面に近いほう**につなぎ、「コントローラー」の「インストール」を押す。

**こう見えたら成功:** 書き込みのページに完了と出ます。機体は起動音（ドミソ）を鳴らします。

ポートが出てこないときは、別のケーブルと別の差し込み口を試してください。機体で何度も失敗するときは、機体のボタン（機体の 1）を押しながら USB を差し直してから、もう一度書き込みます。

## 5. 機体と送信機を組み合わせる

初回だけの作業です（ペアリングと呼びます）。2 回目からは、電源を入れるだけでつながります。

1. USB ケーブルを抜き、機体に電池をつなぐ。機体の電源が入り、組み合わせる送信機を探し始める。
2. 送信機の電源を切り、**画面（送信機の 4）を押しながら**電源を入れる。
3. そのまま待つと、見つけた機体に決まる。機体の一覧が出たときは、右スティックの上下で選び、画面を押して決める（版によって違う。[10 章](#versions)）。

近くでほかの人が組み合わせをしていないときに行ってください。ほかの人の機体に決まることがあります。

**こう見えたら成功:** 送信機が、`MODE` や `-STABILIZE-` の文字が並ぶ飛行用の画面に変わります。

機体が送信機を探さないときは、機体のボタン（機体の 1）を 3 秒ほど長押しします。前の組み合わせが消え、探し直します。

## 6. 止め方を覚える

飛ばす前に読んでください。止めるのも、**左スティックの押し込み**です。

| 場面 | 操作 |
|---|---|
| ふつうに降ろす | 左スティックを 1 回押し込む。自動で着陸する |
| **すぐに止める** | 左スティックを続けて **2 回**押し込む。その場でモータが止まり、機体は落ちる |

これは位置保持（POS HOLD）と高度維持（ALT HOLD）の場合です。STABILIZE と ACRO では、1 回でモータが止まって落ちます。

送信機との通信が切れたときや、電池の電圧が 3.0 V まで下がったときは、機体が自動で着陸に入ります。

## 7. 飛ばす

**場所:** 人のいない、2 m 四方より広い屋内を選びます。床は、模様があるほうが場所を保ちやすくなります。機体は、下向きのカメラで床の模様の動きを見ているためです。プロペラとガードに傷がないことも確かめます。

1. 送信機の電源を入れる。
2. 機体に電池をつなぎ、前（USB の反対側）を自分と反対に向けて平らな床に置き、触らずに待つ。「ピッピッピッ」と鳴ったら準備完了。動かすと、やり直しになる。
3. 送信機の**左の黄色いボタンを 2 回**押し、画面の表示を `-Pos HOLD-`（位置保持）にする。押すたびに `-Auto ALT-`、`-Pos HOLD-`、`-Mnual ALT-` の順に変わるので、行きすぎたら `-Pos HOLD-` に戻るまで押す。機体のモードのランプは、マゼンタ（赤紫）になる。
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

開発環境（[セットアップ](../setup/README.md)）があるときは、USB でつないで次を実行します。

```bash
sf flash vehicle --legacy
```

```bash
sf flash controller --legacy
```

開発環境がないときは、M5Stack の書き込みツール M5Burner を使います（[M5Stack の説明](https://docs.m5stack.com/ja/app/StampFly_v1.1)）。

<a id="versions"></a>

## 10. ブラウザで書き込まれる版

ブラウザと書き込みアプリが書き込むのは、[最新のリリース](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest)です。2027-01-01 に見た時点では v2026.07.6（2026 年 7 月）で、開発中の最新のコードとは次の所が違います。

| 項目 | v2026.07.6 | 最新のコード |
|---|---|---|
| StampFly v1.1（StampS3A）の状態のランプ | つかない。音と、モードのランプで見分ける | つく |
| 組み合わせる機体の選び方 | 最初に見つけた機体に決まる | 一覧から選ぶ |
| 高さと機体の向きの制御 | 2026 年 7 月の値 | 2026 年 11 月に見直した値 |

最新のコードを書き込むには、[開発環境](../setup/README.md)を入れて、次を実行します。

```bash
sf build vehicle
sf flash vehicle
sf build controller
sf flash controller
```

## 11. 次にすること

| したいこと | 読むもの |
|---|---|
| PC の中で操縦を練習する | [シミュレータの使い方](../next_step.md#simulator) |
| ほかの飛び方を覚える | [飛行方法](../next_step.md#flying) |
| 自分の制御を書く | [独自プログラム開発入門](custom_program.md) |
| ブロックを並べて飛ばす | [ブロックプログラミング](block_programming.md) |

---

<a id="english"></a>

# First Flight

This guide flashes the StampFly and its transmitter from a web browser, and takes you to a flight that stays in place with your hands off the sticks. Nothing is installed on the PC.

## 1. What you need

| Item | Notes | Price |
|---|---|---|
| StampFly (the drone) | For example [M5Stamp Fly v1.1](https://www.switch-science.com/products/11202). One battery included | 10,439 yen |
| Transmitter | [M5Atom Joystick](https://www.switch-science.com/products/9819) (AtomS3 included). It also charges the drone's battery | 6,083 yen |
| USB-C cable | A data cable. A charge-only cable cannot flash | |
| PC | Chrome or Edge on Windows, Linux or ChromeOS. On a Mac, see the note below | |

Prices are Switch Science (Japan), tax included, as of October 2026. The drone's battery is charged in the charging slot of the transmitter. One battery flies for about 4 minutes ([M5Stack specification](https://docs.m5stack.com/ja/app/StampFly_v1.1)).

**On a Mac:** Chrome and Edge are known to crash while flashing. Use the [StampFly Flasher app](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest). The first time, right-click the icon and choose "Open".

## 2. Where things are

The rest of this page uses these numbers and names.

![Top view of the StampFly with numbers on its button, lamps and USB socket. The front is at the top](../assets/readme/stampfly_parts.jpg)

**Drone** (the front is at the top; the photo shows a drone with the StampS3; v1.1 has nearly the same layout)

| No. | Name | When you use it |
|---|---|---|
| 1 | The drone's button | Pairing again, or when flashing fails |
| 2 | Status lamp | Shows by colour whether the drone is ready (right rear corner of the case) |
| 3 | USB-C socket | Flashing |
| 4 | Mode lamp | Shows the flight mode by colour (rear edge of the drone) |

![Photo of the Atom JoyStick transmitter with numbers on its power switch, left button, two sticks and screen](../assets/readme/atom_joystick_parts.jpg)

**Transmitter**

| No. | Name | When you use it |
|---|---|---|
| 1 | Power switch | Right is on, left is off |
| 2 | Left yellow button | Choosing position hold |
| 3 | Left stick | Up/down and heading. **Push it down until it clicks to take off and to land** |
| 4 | Screen | The screen itself is a push button |
| 5 | Right stick | Forward/back and left/right |

The sticks are described for the initial setting (Mode 2). In Mode 3 the roles of 3 and 5 are swapped. The [Controller Guide](controller.md#english) shows how to switch.

## 3. Charge the battery

Insert the drone's battery into the charging slot of the transmitter (the two-level groove behind the screen) and connect the transmitter to a USB power source with the USB-C cable. A full charge takes about 55 minutes (M5Stack specification).

## 4. Flash

This replaces the factory program with the firmware of this project. You use this firmware both for flying in position hold and for writing your own control later.

Flashing erases the factory program and the saved settings. [Chapter 9](#restore-en) explains how to restore them. Flash **both the drone and the transmitter**: a transmitter with its factory program cannot connect to the drone you flash here.

1. Open the [flashing page](https://m5fly-kanazawa.github.io/stampfly_ecosystem/flash/) on the PC.
2. Connect the drone to the PC with the USB-C cable. It gets power from USB and starts.
3. Press "Install" under "StampFly" and choose the port with a name like "USB JTAG/serial debug unit".
4. The first time, tick "Erase device" and continue. The drone restarts by itself at the end.
5. Flash the transmitter the same way. Switch it on and use the socket **closer to the screen** of the two sockets in front of the screen, then press "Install" under "Controller".

**It works when** the page reports that it is complete. The drone plays its start-up sound (three rising notes).

If no port appears, try another cable and another USB socket. If flashing the drone keeps failing, hold the drone's button (drone 1) while you plug in the USB cable, then flash again.

## 5. Pair the drone and the transmitter

You do this once. After that, they connect automatically at power-on.

1. Unplug the USB cable and connect the battery to the drone. The drone starts and looks for a transmitter.
2. Switch the transmitter off, then switch it on **while pressing the screen** (transmitter 4).
3. Wait, and the transmitter picks the drone it finds. If a list of drones appears, choose yours by moving the right stick up or down, then press the screen (this depends on the version, see [chapter 10](#versions-en)).

Do this when nobody nearby is pairing. Otherwise the transmitter can pick someone else's drone.

**It works when** the transmitter changes to the flight screen, with lines such as `MODE` and `-STABILIZE-`.

If the drone is not looking for a transmitter, hold the drone's button (drone 1) for about 3 seconds. This clears the old pairing and starts again.

## 6. Learn how to stop

Read this before you fly. **Pushing down the left stick** also stops the drone.

| Situation | What to do |
|---|---|
| Normal landing | Push down the left stick once. The drone lands by itself |
| **Stop at once** | Push down the left stick **twice** in a row. The motors stop and the drone falls |

This is for position hold (POS HOLD) and altitude hold (ALT HOLD). In STABILIZE and ACRO, one push stops the motors and the drone falls.

The drone also starts landing by itself when it loses the transmitter, or when the battery voltage drops to 3.0 V.

## 7. Fly

**Place:** choose an indoor area larger than 2 m x 2 m with nobody in it. A floor with a pattern helps the drone stay in place, because it watches the floor with a camera facing down. Check that the propellers and guards are not damaged.

1. Switch on the transmitter.
2. Connect the battery to the drone, put it on a flat floor with its front (the side opposite the USB socket) pointing away from you, and do not touch it. Three beeps mean it is ready. Moving it starts the wait again.
3. Press the **left yellow button twice** on the transmitter until the screen shows `-Pos HOLD-` (position hold). Each press moves through `-Auto ALT-`, `-Pos HOLD-` and `-Mnual ALT-`, so keep pressing if you go past it. The mode lamp turns magenta.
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

With the development environment ([Setup](../setup/README.md#english)), connect the USB cable and run:

```bash
sf flash vehicle --legacy
```

```bash
sf flash controller --legacy
```

Without it, use M5Burner, the flashing tool from M5Stack ([M5Stack's page](https://docs.m5stack.com/ja/app/StampFly_v1.1)).

<a id="versions-en"></a>

## 10. Which version the browser flashes

The browser page and the flashing app write the [latest release](https://github.com/M5Fly-kanazawa/stampfly_ecosystem/releases/latest). On 2027-01-01 this was v2026.07.6 (July 2026). It differs from the newest code as follows.

| Item | v2026.07.6 | Newest code |
|---|---|---|
| Status lamp of StampFly v1.1 (StampS3A) | Stays dark. Use the sounds and the mode lamp | Lights up |
| Choosing the drone to pair with | The first drone found | You choose from a list |
| Control values for height and yaw (heading) | July 2026 values | Revised in November 2026 |

To flash the newest code, install the [development environment](../setup/README.md#english) and run:

```bash
sf build vehicle
sf flash vehicle
sf build controller
sf flash controller
```

## 11. What next

| I want to | Read |
|---|---|
| Practise piloting in simulation | [Using the Simulator](../next_step.md#simulator-en) |
| Learn the other flight modes | [How to Fly](../next_step.md#flying-en) |
| Write my own control | [Custom Program Guide](custom_program.md#english) |
| Fly by arranging blocks | [Block Programming Guide](block_programming.md#english) |
