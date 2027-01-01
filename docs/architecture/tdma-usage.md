# TDMA（時分割多元接続方式）使用ガイド

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

> **前提:** この文書の `sf` コマンドを使うには、開発環境が必要です。入れ方は[セットアップガイド](../setup/README.md)にあります。

複数の送信機（コントローラ）を、同じ無線チャンネルで同時に使うときの設定と仕組みを説明します。

TDMA（Time Division Multiple Access、時分割多元接続）は、送信する時間を送信機ごとに分けて、電波の衝突を減らす方式です。送信機のファームウェア `firmware/controller` に入っています。働くのは、通信モードが ESP-NOW（既定）のときだけです。

| 使い方 | 必要な設定 |
|---|---|
| 送信機 1 台と機体 1 機 | なし。Device ID は既定の 0 のまま使います |
| 同じチャンネルで送信機を 2 台以上 | Device ID を 1 台ずつ変えます。0 は 1 台だけにします |
| 複数のチャンネルに分ける | チャンネルごとに、Device ID が 0 の送信機を 1 台ずつ置きます |

設計上は、1 つのチャンネルで最大 10 台です。10 台を同時に飛ばした記録は、このリポジトリにはありません。

## 2. 仕組み

| 役割 | Device ID | 働き |
|---|---|---|
| 親機（マスター） | 0 | 20 ms ごとに、時刻の基準になる信号（ビーコン）を送ります。操縦の電文も送ります |
| 子機（スレーブ） | 1〜9 | ビーコンを受信した時刻を基準にして、自分の送信時間（スロット）を計算します |

ビーコンを使うのは送信機だけです。機体はビーコンを使いません。

### 送信の時刻

時刻の基準は、親機では 20 ms タイマーが作動した時刻、子機ではビーコンを受信した時刻です。

```
  0 ms        0.5 ms      2.5 ms      4.5 ms            18.5 ms     20 ms
  |           |           |           |                 |           |
  ビーコン    ID 0        ID 1        ID 2     ...      ID 9        次のビーコン
```

スロットの開始時刻は、次の式で決まります。

```
開始時刻 = 基準の時刻 + 0.5 ms + Device ID × 2 ms
```

| 項目 | 値 | コードでの名前 |
|---|---|---|
| 周期 | 20 ms（50 Hz） | `TDMA_FRAME_US` |
| スロットの幅 | 2 ms | `TDMA_SLOT_US` |
| スロットの数 | 10 | `TDMA_NUM_SLOTS` |
| ビーコンから ID 0 のスロットまで | 0.5 ms | `TDMA_BEACON_ADVANCE_US` |
| ビーコンが途絶えたと判定する時間 | 200 ms | `BEACON_TIMEOUT_US` |

値は [`espnow_tdma.h`](../../firmware/controller/components/espnow_tdma/include/espnow_tdma.h) と [`espnow_tdma.c`](../../firmware/controller/components/espnow_tdma/espnow_tdma.c) にあります。

### 子機の送信がスロットからずれる場合

子機が送信の処理を始めるきっかけは、ビーコンではなく、子機自身の 20 ms タイマーです。タイマーが作動した時点で自分のスロットの開始時刻を過ぎていると、次のスロットを待たずに、すぐ送信します。

そのため、ビーコンを受信していても、子機の送信がスロットの時刻にそろうとは限りません。コードを読んで確かめたもので、実機では測っていません。

## 3. 設定のしかた

Device ID とチャンネルは、電源を切っても残ります。設定のためにビルドし直す必要はありません。メニューの操作は[送信機の使い方](../guides/controller.md)の 5 章にあります。

次の順に設定します。

| 順 | すること |
|---|---|
| 1 | 機体のチャンネルを決める |
| 2 | 送信機と機体を 1 組ずつペアリングする |
| 3 | 送信機の Device ID を決める |
| 4 | 送信機の電源を入れ直す |

### 機体のチャンネルを決める

機体のチャンネルは、機体のパラメータ `wifi.channel` で決まります。範囲は 1〜13、既定は 1 です。既定のまま使うときは、この手順は要りません。

変えるときは、機体を USB でつなぎ、シリアルモニタを開きます。

```bash
sf monitor
```

機体のコマンド入力で、次を実行します。例は 6 にする場合です。

```
param set wifi.channel 6
param save
```

機体の電源を入れ直すと反映されます。機体を WiFi ルータにつないでいるときは、機体のチャンネルはルータのチャンネルになります。

### ペアリングする

手順は[送信機の使い方](../guides/controller.md)の 7 章にあります。送信機のチャンネルは、選んだ機体のチャンネルに自動で合います。機体のチャンネルを変えたときは、ペアリングをやり直します。

### Device ID を決める

1. 送信機の画面を押してメニューを開き、「Device ID」を選びます
2. 右ボタンを押すたびに、0 から 9 まで 1 ずつ変わります。9 の次は 0 です
3. 画面を押すと、メニューに戻ります
4. 送信機の電源を入れ直します

同じチャンネルの中で、番号が重ならないようにします。0 は 1 台だけです。

### メニューの「Channel」

Device ID が 0 の送信機だけが、メニューの「Channel」でチャンネルを 1、6、11 の順に変えられます。電源を入れ直すと反映されます。

この操作で変わるのは送信機のチャンネルだけで、機体のチャンネルは変わりません。機体と食い違うと操縦できないので、ふだんは機体の `wifi.channel` を変えて、ペアリングで合わせます。

### 設定の例

チャンネル 1 に 3 組、チャンネル 6 に 2 組を置く例です。

| 組 | 機体の `wifi.channel` | 送信機の Device ID |
|---|---|---|
| A | 1 | 0（親機） |
| B | 1 | 1 |
| C | 1 | 2 |
| D | 6 | 0（親機） |
| E | 6 | 1 |

飛行画面の「CH」と「ID」で、送信機ごとの値を確かめられます。

### ファームウェアを書き込む

送信機にまだこのリポジトリのファームウェアを書き込んでいないときは、送信機を USB でつなぎ、次を実行します。

```bash
sf build controller
sf flash controller
```

## 4. ビーコンが途絶えたとき

| 状態 | 送信機の動作 |
|---|---|
| ビーコンを一度も受信していない子機 | 自分のタイマーで 20 ms ごとに送信します。警告音は鳴りません |
| 受信していたビーコンが 200 ms を超えて途絶えた子機 | 自分のタイマーで送信を続けます。約 0.5 秒ごとに警告音が鳴ります |
| ビーコンの受信が戻った子機 | 警告音が止まり、新しいビーコンの時刻を基準にします |

どの場合も、操縦の電文は止まりません。ただし、ほかの送信機と送信の時刻がそろわないので、電波が衝突しやすくなります。

親機の電源を切ると、そのチャンネルの子機はすべてこの状態になります。親機は最後まで電源を切らないでください。

## 5. 電文の形式

ESP-NOW で送る電文は次の 3 種類です。

| 電文 | 向き | 大きさ | 内容 |
|---|---|---|---|
| `TDMABeacon` | 親機から子機へ | 2 バイト | `0xBE 0xAC` |
| `ControlPacket` | 送信機から機体へ | 14 バイト | 宛先の機体、スティックの値、ボタンとモード、チェックサム |
| `PairingPacket` | 機体から送信機へ | 11 バイト | チャンネル、機体の MAC アドレス、識別用の 4 バイト |

バイトごとの並びは [`messages.yaml`](../../protocol/spec/messages.yaml) を基準とします。C++ の定義は [`espnow_protocol.hpp`](../../firmware/common/protocol/include/espnow_protocol.hpp) にあります。

今の機体ファームウェアは、飛行中のデータを ESP-NOW では送りません。

## 6. 制限

| 項目 | 内容 |
|---|---|
| 台数 | Device ID が 0〜9 なので、1 つのチャンネルで最大 10 台です。10 台を同時に飛ばした記録はありません |
| 親機の数 | 1 つのチャンネルに 1 台です。2 台あると、子機は両方のビーコンを基準にするので、時刻が定まりません |
| ビーコンの届く範囲 | ビーコンは、親機と同じチャンネルの子機だけを対象にします |
| ID 9 のスロット | 18.5〜20.5 ms です。終わりの 0.5 ms が次の周期に重なります |
| 子機の送信の時刻 | スロットにそろわない場合があります（2 章） |
| 画面の同期表示 | 今のファームウェアでは、どの Device ID でも最下段が「Freq:」と「M」（親機の表示）になります。同期の状態は画面では分かりません |

## 7. 困ったとき

| 症状 | 確かめること |
|---|---|
| 約 0.5 秒ごとに警告音が鳴る | 親機の電源が切れていないか、親機が離れすぎていないか、親機のチャンネルを変えていないかを確かめます |
| 子機がビーコンを受信しているか知りたい | 子機を USB でつなぎ、`sf monitor controller` を開いて電源を入れ直します。「初回ビーコン受信」と出れば、受信しています |
| Device ID を変えたのに働きが変わらない | 送信機の電源を入れ直します。親機の働きは、起動したときの Device ID が 0 のときだけ始まります |
| チャンネルを変えたら操縦できなくなった | 送信機と機体のチャンネルが食い違っています。ペアリングをやり直します |
| 台数を増やすと操縦が途切れる | Device ID が重なっていないか、0 が 1 台だけかを確かめます。そのうえで、チャンネルを 1、6、11 に分けます |
| 機体の電源を入れ直した後、しばらく操縦できない | 送信が続けて 10 回失敗すると、送信機は 5 秒間送信を止めてから再開します。5 秒ほど待ちます |
| 「Channel」でチャンネルを変えられない | 変えられるのは Device ID が 0 の送信機だけです。子機のチャンネルは、ペアリングで決まります |

ペアリングの問題は、[送信機の使い方](../guides/controller.md)の 12 章も参照してください。

---

<a id="english"></a>

# TDMA (Time Division Multiple Access) Guide

## 1. Overview

> **Prerequisite:** The `sf` commands in this document need the development environment. See the [Setup Guide](../setup/README.md#english) to install it.

This document explains how to set up several transmitters (controllers) on the same radio channel, and how the timing works.

TDMA (Time Division Multiple Access) gives each transmitter its own time to send, which reduces radio collisions. It is part of the transmitter firmware in `firmware/controller`. It runs only when the communication mode is ESP-NOW (the default).

| Use | Setup needed |
|---|---|
| One transmitter and one vehicle | None. Keep the default Device ID, 0 |
| Two or more transmitters on one channel | Give each transmitter a different Device ID. Only one may be 0 |
| Several channels | Put one transmitter with Device ID 0 on each channel |

By design, one channel supports up to 10 transmitters. This repository has no record of 10 flying at once.

## 2. How It Works

| Role | Device ID | What it does |
|---|---|---|
| Master | 0 | Sends a timing signal (the beacon) every 20 ms. It also sends control packets |
| Slave | 1 to 9 | Uses the time it received the beacon to calculate its own time to send (its slot) |

Only transmitters use the beacon. The vehicle does not use it.

### Send times

The time reference is the moment the 20 ms timer fires on the master, and the moment the beacon is received on a slave.

```
  0 ms        0.5 ms      2.5 ms      4.5 ms            18.5 ms     20 ms
  |           |           |           |                 |           |
  Beacon      ID 0        ID 1        ID 2     ...      ID 9        Next beacon
```

The start of each slot is:

```
start = time reference + 0.5 ms + Device ID × 2 ms
```

| Item | Value | Name in the code |
|---|---|---|
| Frame period | 20 ms (50 Hz) | `TDMA_FRAME_US` |
| Slot width | 2 ms | `TDMA_SLOT_US` |
| Number of slots | 10 | `TDMA_NUM_SLOTS` |
| From the beacon to the slot of ID 0 | 0.5 ms | `TDMA_BEACON_ADVANCE_US` |
| Time until the beacon is judged lost | 200 ms | `BEACON_TIMEOUT_US` |

The values are in [`espnow_tdma.h`](../../firmware/controller/components/espnow_tdma/include/espnow_tdma.h) and [`espnow_tdma.c`](../../firmware/controller/components/espnow_tdma/espnow_tdma.c).

### When a slave sends outside its slot

A slave starts each send from its own 20 ms timer, not from the beacon. If its slot has already started when the timer fires, it sends at once and does not wait for the next slot.

So a slave that receives the beacon does not always send at its slot time. This was found by reading the code. It has not been measured on real hardware.

## 3. Setup

The Device ID and the channel are kept when the power is off. You do not need to rebuild the firmware to change them. Chapter 5 of the [Controller Guide](../guides/controller.md#english) explains the menu.

Set things up in this order.

| Order | What to do |
|---|---|
| 1 | Choose the channel of each vehicle |
| 2 | Pair each transmitter with its vehicle |
| 3 | Set the Device ID of each transmitter |
| 4 | Switch each transmitter off and on |

### Choose the vehicle channel

The vehicle parameter `wifi.channel` sets the channel of the vehicle. The range is 1 to 13 and the default is 1. Skip this step if you use the default.

To change it, connect the vehicle by USB and open the serial monitor.

```bash
sf monitor
```

Enter these commands on the vehicle. This example sets channel 6.

```
param set wifi.channel 6
param save
```

Switch the vehicle off and on to apply the change. When the vehicle is connected to a WiFi router, it uses the channel of the router.

### Pair

Chapter 7 of the [Controller Guide](../guides/controller.md#english) has the steps. The transmitter takes the channel of the vehicle you select. Pair again after you change the channel of a vehicle.

### Set the Device ID

1. Press the screen of the transmitter to open the menu, and select "Device ID"
2. Each press of the right button adds 1, from 0 to 9. After 9 it returns to 0
3. Press the screen to return to the menu
4. Switch the transmitter off and on

Do not use the same number twice on one channel. Only one transmitter may be 0.

### The "Channel" menu item

Only the transmitter with Device ID 0 can change its channel with "Channel" in the menu. It steps through 1, 6 and 11. Switch the transmitter off and on to apply the change.

This changes the channel of the transmitter only, not of the vehicle. You cannot fly when the two differ, so normally change `wifi.channel` on the vehicle and pair again.

### Example

Three pairs on channel 1 and two pairs on channel 6:

| Pair | `wifi.channel` of the vehicle | Device ID of the transmitter |
|---|---|---|
| A | 1 | 0 (master) |
| B | 1 | 1 |
| C | 1 | 2 |
| D | 6 | 0 (master) |
| E | 6 | 1 |

"CH" and "ID" on the flight screen show the values of each transmitter.

### Flash the firmware

If a transmitter does not have the firmware of this repository yet, connect it by USB and run:

```bash
sf build controller
sf flash controller
```

## 4. When the Beacon Is Lost

| State | What the transmitter does |
|---|---|
| A slave that has never received a beacon | Sends every 20 ms from its own timer. There is no warning beep |
| A slave that received beacons, then none for more than 200 ms | Keeps sending from its own timer. A warning beep sounds about every 0.5 s |
| A slave that receives beacons again | The beep stops, and the new beacon becomes the time reference |

Control packets do not stop in any of these cases. The send times no longer line up with the other transmitters, so collisions become more likely.

If you switch off the master, every slave on that channel enters this state. Keep the master on until everyone has finished.

## 5. Packet Formats

Three kinds of packet are sent over ESP-NOW.

| Packet | Direction | Size | Content |
|---|---|---|---|
| `TDMABeacon` | Master to slaves | 2 bytes | `0xBE 0xAC` |
| `ControlPacket` | Transmitter to vehicle | 14 bytes | Destination vehicle, stick values, buttons and modes, checksum |
| `PairingPacket` | Vehicle to transmitter | 11 bytes | Channel, MAC address of the vehicle, 4 identification bytes |

[`messages.yaml`](../../protocol/spec/messages.yaml) is the reference for the byte layout. The C++ definitions are in [`espnow_protocol.hpp`](../../firmware/common/protocol/include/espnow_protocol.hpp).

The current vehicle firmware does not send flight data over ESP-NOW.

## 6. Limits

| Item | Detail |
|---|---|
| Number of transmitters | Up to 10 on one channel, because the Device ID is 0 to 9. There is no record of 10 flying at once |
| Number of masters | One per channel. With two, the slaves use both beacons as the reference, so their timing is not fixed |
| Reach of the beacon | The beacon is meant only for slaves on the same channel as the master |
| Slot of ID 9 | 18.5 to 20.5 ms. The last 0.5 ms overlaps the next frame |
| Send time of a slave | It may be outside the slot (Chapter 2) |
| Sync status on the screen | In the current firmware, the bottom row shows "Freq:" and "M" (the master display) for every Device ID. The screen does not show the sync status |

## 7. Troubleshooting

| Symptom | What to check |
|---|---|
| A warning beep about every 0.5 s | Check that the master is on, that it is not too far away, and that its channel has not been changed |
| You want to know whether a slave receives the beacon | Connect the slave by USB, open `sf monitor controller`, and switch it off and on. The log line 「初回ビーコン受信」 (first beacon received) means it does |
| The Device ID was changed but nothing is different | Switch the transmitter off and on. It works as the master only if its Device ID was 0 at power-on |
| You cannot fly after changing a channel | The transmitter and the vehicle are on different channels. Pair again |
| Control breaks up as you add transmitters | Check that no Device ID is used twice and that only one is 0. Then spread the pairs over channels 1, 6 and 11 |
| You cannot fly for a while after restarting the vehicle | After 10 failed sends in a row, the transmitter stops sending for 5 seconds and then tries again. Wait about 5 seconds |
| "Channel" does not change the channel | Only the transmitter with Device ID 0 can change it. Slaves get their channel by pairing |

For pairing problems, see also Chapter 12 of the [Controller Guide](../guides/controller.md#english).
