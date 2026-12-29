# UWB 測位による位置補正の計画

状態: **実装中**（段階 1 = コードと SILS まで。実機では未確認）。作成 2026-12-28、最終更新 2026-12-29。

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このドキュメントについて

UWB（超広帯域無線）測位の位置を vehicle の状態推定に取り込む、任意の機能の設計と進め方を書く。UWB 測位とは、部屋に置いた複数のアンカー（位置のわかっている無線機）と機体の距離を電波の往復時間で測り、機体の位置を計算する方法である。

### なぜ要るか

POS_HOLD の水平位置は、オプティカルフローの速度を積分して求めている。積分の誤差は溜まる一方で、部屋の中の絶対の位置もわからない。UWB は位置を直接測るので、溜まった誤差を直せる。

### 決めたこと

| 項目 | 決定 | 理由 |
|------|------|------|
| 既定の動作 | 無効。ビルドの選択肢 `CONFIG_SF_ENABLE_UWB`（既定 n）とパラメータ `eskf.use_uwb`（既定 0）の両方を有効にしたときだけ補正する | UWB の無い機体の動作を変えない |
| 取り込む量 | 測位モジュール側で計算した水平位置だけ | 高さは ToF のほうが正確。フィルタ済みの位置を入れると二重のフィルタになる |
| 機体の向き | 機首を部屋の +X 軸に向けて置く（利用者の決定、2026-12-28。当面の運用） | ヨーを補正するセンサがなく、方位は起動時の機首が基準になる |
| 通信の経路 | トピック `sensor_uwb`（Queue 2） | ほかの低レートのセンサと同じ |

## 2. 段階

| 段階 | 内容 | 合格の条件 | 状態 |
|------|------|-----------|------|
| 1 | 取り込みの経路・位置合わせ・位置の補正・SILS の模擬 | 無効のとき既存の試験の結果が変わらない。遅れ・途切れ・外れ値・方位ずれの試験に合格 | 実装済み |
| 2 | 機体に UWB モジュールのドライバとタスクを載せ、位置を記録する（制御には使わない） | 400 Hz のループの周期と空き RAM に問題がない | コードは実装済み、実機では未確認 |
| 3 | 飛行中に記録し、オフラインで精度を調べる | 測位値の誤差と遅れがわかり、既定値を選べる | 未着手 |
| 4 | 飛行中に補正する | 定点保持の誤差が小さくなり、途切れても安定 | 未着手 |
| 5 | 距離ごとの取り込み・部屋座標での経路の飛行 | 別に決める | 未着手 |

### 段階 2 の作り（記録専用）

UwbTask がアンカーと 1 台ずつ測距し、位置を計算して、トピック `uwb_measurement` に発行する。推定器が読む `sensor_uwb` には発行しない。だから `CONFIG_SF_ENABLE_UWB=y` のビルドで `eskf.use_uwb=1` にしても、実機で測った位置が推定や制御に届くことはない。両者をつなぐのは段階 4 である。

| 項目 | 内容 |
|------|------|
| ドライバ | `sf_hal_uwb`。測位ライブラリ m5stamp_uwb_localizer の、タグに要る部分だけを同梱（`vendor/m5stamp_uwb_localizer/VERSION.md` に版とライセンス）。無線チップのドライバは Qorvo 製の IC と共に使う場合に限り利用できる |
| 接続 | StampS3A の背面 12 ピン FPC コネクタ。IMU とは別の SPI バス（SPI3）なので、IMU の読み出しは待たされない |
| タスク | コア 0、優先度 11（飛行に関わる全タスクより下）、スタック 8 KB。400 Hz の 2 タスクはコア 1 で動く |
| 測距 | DS-TWR（2 往復の測距）。応答がなければ 2 ms 待って 2 回まで再試行する。1 周はアンカー 1 台あたり約 9 ms |
| 位置 | 1 周の距離の最小二乗（ライブラリの Lv2）。3 台のとき、または全アンカーが同じ平面にあるときは、z を `uwb.fixed_height` に固定して x・y だけを解く。2 台以下なら距離だけを記録する |
| 記録 | Data Stream のエントリ 0x53 → フライトログのストリーム `uwb`（アンカーごとの距離も残すので、後から解き直せる） |
| 表示 | CLI の `uwb`（アンカーごとの応答の割合・距離・位置・測距の時間・ソルバの時間・スタックの残り） |
| モジュールが無いとき | 警告を 1 行ログに出してタスクを終える。飛行は変わらない |

RAM の増加の見積もりは合計約 15 KB である。内訳は、タスクのスタック 8 KB、ドライバのオブジェクト約 3 KB、転送バッファ 1 KB、固定の領域など約 3 KB（ESP32 用ビルドの結果とソースからの計算で、実機では未測定）。起動ログの `free RAM ... before, ... after the start` で実測できる。

### 段階 2 の実機での手順

パラメータは起動時に 1 回だけ読む。設定したら `param save` のあと再起動する。

1. 初めて電源を入れる前に、変換基板のコネクタ J1 の 3V3 と GND が、モジュール側の 2 番ピンと 1 番ピンに正しくつながっていることをテスタで確かめる（測位ライブラリのリポジトリの `hardware/stampfly_uwb_adapter/README.md`）
2. `firmware/vehicle` で `idf.py -B build/uwb -DSDKCONFIG=build/uwb/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.uwb" build flash monitor` を実行し、UWB 入りのファームをビルドして書き込む。通常のビルドとは別のフォルダに作られ、通常のビルドには UWB は入らない
3. アンカーを設定しないまま起動し、CLI の `uwb` が `radio 0xdeca0314 answers` を出すことを確かめる
4. アンカーの数と位置を設定する。例: `param set uwb.anchor.count 4`、`param set uwb.anchor1.addr 2`、`param set uwb.anchor1.x 0`（`y`・`z` も同様）。アンカーから引く長さ（アンテナ遅延）は `uwb.anchor1.delay`
5. 再起動し、`uwb` で距離と位置を、`status` でループの周期と空き RAM を、`stack` でスタックの残りを見る。UWB なしのビルドの値と比べる
6. `sf log wifi` で記録し、ストリーム `uwb` を調べる

## 3. 部屋座標・方位・原点

`UwbRoomAlignment`（`sf_core/include/uwb_room_alignment.hpp`）が、部屋座標を推定器の座標系に変換する。

| 違い | 扱い |
|------|------|
| 軸 | 部屋座標は z が上の右手系、推定器は NED（z が下）。機首が部屋の +X を向くとき、北 = +x、東 = −y |
| 方位 | 推定器のヨーは、最後の全リセットのときの機首の向きを 0 とする。全リセットは起動時だけでなく、**着陸などで IDLE_GROUND に戻るたびに**起きる |
| 原点 | 推定器の位置は離陸で 0 になる。床の上で最後に受け取った 15 個（約 0.5 s）の測位値の中央値を、原点の部屋座標とする。床で足りなければ飛行中に学習する |

> **注意:** 機首を部屋の +X に向けるのは、起動のときだけでは足りない。着陸した向きが次の飛行のヨー 0 になるので、**毎回の離陸の前に**機首を +X に向けて置き直す。

飛行中に推定器が全リセットされたときは方位がわからなくなるので、床に戻るまで測位値を使わない。

## 4. 推定器での補正

`EskfCore::updateUwbPosition()` が行う。動かす状態は水平位置（POS_X・POS_Y）だけで、速度・姿勢・バイアスには触れない。誤った測位値が姿勢や角速度の制御に届かないようにするためである。

| 仕組み | 内容 | パラメータ（既定値） |
|--------|------|------|
| 遅れの補償 | 測位値は測距した時刻の位置なので、推定速度 × 経過時間だけ進めてから比べる。0.5 s より古いものは使わない | — |
| 観測ノイズ | パラメータと、ソルバが出す標準偏差の大きいほう | `eskf.obs.uwb_noise`（0.15 m） |
| 距離の判定 | 推定からこの距離を超える測位値は棄却する | `eskf.gate.uwb_innov`（0.5 m） |
| 戻り道 | 棄却した測位値が互いに 15 個（約 0.5 s）一致したら、推定のほうがずれていると見なして使う。これがないと、途切れている間にずれた推定は、以後の測位値を棄却し続ける | — |
| 量の制限 | 測位値 1 つで推定を動かす量の上限。推定が跳ぶと機体が急に動くため | `eskf.gate.uwb_step`（0.02 m） |

オプティカルフローが要る（`eskf.use_flow=0` では水平の状態がフリーズされるので、補正しない）。既定値はすべて SILS だけで確かめた暫定値で、段階 3 の記録から選び直す。

## 5. SILS

シナリオの事象 `uwb` が、Plant の真の位置から測位値を作って `sensor_uwb` に発行する（`simulator/sils/devices/uwb_source.cpp`、周期 35 ms）。ノイズ・遅れ・外れ値・方位のずれ・一定の誤差・途切れを与えられる。模擬するのは計算済みの位置で、アンカーの配置による誤差は含まない。

| シナリオ | 確かめること |
|----------|--------------|
| `uwb_hold` | 遅れ 100 ms・外れ値 10 % で定点を保つ |
| `uwb_heading_offset` | 機首が 30 度ずれていても安定 |
| `uwb_dropout_return` | 10 s 途切れ、1 m 離れて戻っても、棄却し続けず、急に動かない |
| `uwb_dropout_move` | 10 s 途切れている間に機体が 1 m 動き、フローの誤差で推定が 0.28 m ずれても、測位値が戻れば推定が真の位置に合う（2 s 後から 0.12 m 未満、実測 0.06 m） |
| `uwb_refly` | 着陸のあとに原点を学習し直す |
| `uwb_not_used` | `eskf.use_uwb=0` なら、5 m ずれた測位値が届いても何も変わらない |

### 調べた範囲（開発時の実行、ノイズ n2）

| 条件 | 離陸点からの水平のずれ（25〜43 s） |
|------|------|
| UWB なし、乱数の種 3 通り | RMS 0.08〜0.16 m |
| UWB あり、同じ種 | RMS 0.08〜0.10 m |
| 遅れ 400 ms | RMS 0.08 m |
| 方位のずれ 30 度 | RMS 0.08 m |
| 方位のずれ 60 度 | RMS 0.22 m、増えていく傾向 |
| 方位のずれ 90 度 | 発散（約 30 s で 4 m） |

SILS のオプティカルフローは実機より誤差が小さく、UWB の有無の差は小さい。**精度がどれだけ良くなるかは、この結果からは言えない。** 言えるのは、想定した乱れの中で保持が壊れないことである。

## 6. 残っている課題

- **方位の誤りの検出（段階 4 の前に要る）:** 機首を 90 度違う向きに置くと発散する。今は運用の決まりだけで防いでいる。補正と逆に動き続けることを見つけて補正を止める仕組みを検討する
- 400 Hz のループの周期と空き RAM への影響は、実機で未測定（2 章の手順 5）。推定器の補正の処理時間は段階 4 で測る（工程別の計測では、今は `rest` に入る）
- アンカーの高さがそろっていると z が決まらず、`uwb.fixed_height` と実際の高さの差が x・y の誤差になる。飛行中の記録では、高さの違うアンカーを置くか、記録した距離から ToF の高さを使って解き直す
- 推定器への取り込み（段階 1 の経路）の手がかりはシリアルのログ（`UWB fixes arriving`・`UWB fixes stopped`・`UWB origin learned`・`UWB re-acquisition`）
- アンテナ遅延の校正

---

<a id="english"></a>

# Plan: position correction with UWB positioning

Status: **in implementation** (stage 1: code and SILS only; not verified on hardware). Created 2026-12-28, last updated 2026-12-29.

## 1. Overview

### About This Document

The design and the stages of an optional feature: feeding the position from ultra-wideband (UWB) positioning into the vehicle's state estimation. UWB positioning measures the distance between the craft and several anchors (radios at known places in the room) by the travel time of radio pulses, and computes the craft's position from the distances.

### Why

The horizontal position of POS_HOLD is the integral of the optical-flow velocity. Its error only accumulates, and it says nothing about the absolute place in the room. UWB measures the position itself, so it can remove the accumulated error.

### Decisions

| Item | Decision | Reason |
|------|----------|--------|
| Default | Off. Corrections happen only when both the build option `CONFIG_SF_ENABLE_UWB` (default n) and the parameter `eskf.use_uwb` (default 0) are on | A craft without UWB must not change |
| What is used | Only the horizontal position solved by the positioning module | The ToF is more accurate in height; a position that was already filtered would be filtered twice |
| Heading | Put the craft down with its nose along the room's +X axis (user's decision, 2026-12-28, for now) | No sensor corrects the yaw, so the nose direction at boot is the reference |
| Path | Topic `sensor_uwb` (Queue 2) | As the other low-rate sensors |

## 2. Stages

| Stage | Content | Pass criteria | Status |
|-------|---------|---------------|--------|
| 1 | Consumption path, frame alignment, position correction, simulation in SILS | Existing test results unchanged when off; tests with delay, dropout, outliers and heading offset pass | Implemented |
| 2 | Driver and task of the UWB module on the craft; positions recorded, not used | No problem with the 400 Hz loop period and the free RAM | Code implemented, not verified on hardware |
| 3 | Record in flight, study the accuracy offline | Error and delay of the fixes known, defaults can be chosen | Not started |
| 4 | Correct in flight | Smaller hold error, stable through dropouts | Not started |
| 5 | Range-by-range fusion, paths in room coordinates | To be decided | Not started |

### How Stage 2 Is Built (Record Only)

UwbTask ranges with the anchors one by one, computes a position and publishes it on the topic `uwb_measurement`. It does not publish `sensor_uwb`, the topic the estimator reads. So even in a build with `CONFIG_SF_ENABLE_UWB=y` and with `eskf.use_uwb=1`, a position measured on the craft cannot reach the estimator or the control. Connecting the two is stage 4.

| Item | Content |
|------|---------|
| Driver | `sf_hal_uwb`, with the tag part of the library m5stamp_uwb_localizer (version and licenses in `vendor/m5stamp_uwb_localizer/VERSION.md`). The radio chip driver may be used only with an IC made by Qorvo |
| Connection | The 12-pin FPC connector at the back of the StampS3A. It is a separate SPI bus (SPI3), so the IMU read never waits for it |
| Task | Core 0, priority 11 (below every flight task), stack 8 KB. The two 400 Hz tasks run on core 1 |
| Ranging | DS-TWR (double-sided two-way ranging). Without an answer it waits 2 ms and retries up to twice. One cycle takes about 9 ms per anchor |
| Position | Least squares on the distances of one cycle (the library's Lv2). With 3 anchors, or with all anchors in one plane, z is fixed to `uwb.fixed_height` and only x and y are solved. With 2 anchors or fewer only the distances are recorded |
| Record | Data Stream entry 0x53, flight-log stream `uwb` (with the distance to each anchor, so a position can be solved again later) |
| Display | CLI `uwb` (answer rate and distance per anchor, position, ranging time, solver time, free stack) |
| Without the module | One warning in the log and the task ends; the flight does not change |

The RAM increase is estimated at about 15 KB in total: 8 KB task stack, about 3 KB driver objects, 1 KB transfer buffers and about 3 KB of static data and the like (from the ESP32 build and the source, not measured on the craft). The boot log line `free RAM ... before, ... after the start` shows the measured value.

### Stage 2 Procedure on the Craft

The parameters are read once at boot: `param save` and reboot after setting them.

1. Before the first power-on, check with a tester that 3V3 and GND of connector J1 on the adapter board reach pins 2 and 1 of the module (`hardware/stampfly_uwb_adapter/README.md` in the library's repository)
2. In `firmware/vehicle`, run `idf.py -B build/uwb -DSDKCONFIG=build/uwb/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.uwb" build flash monitor` to build and flash the firmware with UWB. It is built in its own folder; the normal build does not contain UWB
3. Boot without configured anchors and check that the CLI command `uwb` prints `radio 0xdeca0314 answers`
4. Set the number and places of the anchors, e.g. `param set uwb.anchor.count 4`, `param set uwb.anchor1.addr 2`, `param set uwb.anchor1.x 0` (and `y`, `z`). The length to subtract for an anchor (antenna delay) is `uwb.anchor1.delay`
5. Reboot. Read distances and position with `uwb`, loop period and free RAM with `status`, free stack with `stack`, and compare with a build without UWB
6. Record with `sf log wifi` and study the stream `uwb`

## 3. Room Frame, Heading and Origin

`UwbRoomAlignment` (`sf_core/include/uwb_room_alignment.hpp`) converts the room frame to the estimator's frame.

| Difference | Handling |
|------------|----------|
| Axes | The room frame is right-handed with z up, the estimator uses NED (z down). With the nose along room +X: north = +x, east = −y |
| Heading | The estimator's yaw is 0 in the nose direction of its last full reset. That happens at boot and also **every time the craft returns to IDLE_GROUND**, e.g. after a landing |
| Origin | The estimated position becomes 0 at takeoff. The median of the last 15 fixes received on the floor (about 0.5 s) is the room position of that origin. If there were not enough, it is learned in flight |

> **Caution:** pointing the nose along room +X at boot is not enough. The heading after a landing becomes yaw 0 of the next flight, so put the craft down with its nose along +X **before every takeoff**.

After a full reset of the estimator in flight the heading is unknown, so no fix is used until the craft is on the floor again.

## 4. Correction in the Estimator

`EskfCore::updateUwbPosition()`. Only the horizontal position (POS_X, POS_Y) moves. Velocity, attitude and biases are untouched, so that a wrong fix cannot reach the attitude and rate control.

| Mechanism | Content | Parameter (default) |
|-----------|---------|---------------------|
| Delay compensation | A fix is the position at the time of ranging; it is carried forward by estimated velocity x age before the comparison. Fixes older than 0.5 s are not used | — |
| Observation noise | The larger of the parameter and the solver's standard deviation | `eskf.obs.uwb_noise` (0.15 m) |
| Distance gate | Fixes farther than this from the estimate are rejected | `eskf.gate.uwb_innov` (0.5 m) |
| Way back | When 15 rejected fixes (about 0.5 s) agree with each other, the estimate is taken to be the wrong one and they are used. Without it, an estimate that drifted during a dropout would reject every later fix | — |
| Step limit | The largest move of the estimate by one fix, because a jump of the estimate makes the craft move suddenly | `eskf.gate.uwb_step` (0.02 m) |

The optical flow is required (with `eskf.use_flow=0` the horizontal states are frozen and nothing is corrected). All defaults are provisional, checked in SILS only, and will be chosen again from the records of stage 3.

## 5. SILS

The scenario event `uwb` makes fixes from the plant's true position and publishes them on `sensor_uwb` (`simulator/sils/devices/uwb_source.cpp`, every 35 ms), with noise, delay, outliers, heading offset, a constant error and dropouts. It models the solved position; errors that depend on the anchor geometry are not included.

| Scenario | What it checks |
|----------|----------------|
| `uwb_hold` | Holds the place with 100 ms delay and 10 % outliers |
| `uwb_heading_offset` | Stable with the nose 30 deg off |
| `uwb_dropout_return` | After a 10 s dropout and a return 1 m away the fixes are not rejected for good, and the craft does not jump |
| `uwb_dropout_move` | The craft moves 1 m during a 10 s dropout and a flow error puts the estimate 0.28 m off; when the fixes return, the estimate comes to the true position (within 0.12 m from 2 s later, measured 0.06 m) |
| `uwb_refly` | The origin is learned again after a landing |
| `uwb_not_used` | With `eskf.use_uwb=0`, fixes that are 5 m off change nothing |

### Range studied (development runs, noise n2)

| Condition | Horizontal distance from the launch point (25–43 s) |
|-----------|------|
| No UWB, 3 random seeds | RMS 0.08–0.16 m |
| UWB, same seeds | RMS 0.08–0.10 m |
| 400 ms delay | RMS 0.08 m |
| 30 deg heading offset | RMS 0.08 m |
| 60 deg heading offset | RMS 0.22 m, tending to grow |
| 90 deg heading offset | Diverges (4 m in about 30 s) |

The simulated optical flow has smaller errors than the real one, so the difference UWB makes here is small. **These results do not show how much the accuracy improves.** They show that the hold survives the disturbances considered.

## 6. Open Points

- **Detecting a wrong heading (needed before stage 4):** the hold diverges when the nose is put down 90 deg off. Today only the operating rule prevents it. A check that stops the correction when the craft keeps moving against it is to be studied
- The effect on the 400 Hz loop period and the free RAM has not been measured on the craft (step 5 of the procedure in section 2). The time of the correction in the estimator is measured in stage 4 (in the per-step timing it is counted in `rest` for now)
- With all anchors at one height z is not determined, and the difference between `uwb.fixed_height` and the real height becomes an error in x and y. For records in flight, place the anchors at different heights, or solve again from the recorded distances with the ToF height
- For the path into the estimator (stage 1) the serial log shows `UWB fixes arriving`, `UWB fixes stopped`, `UWB origin learned` and `UWB re-acquisition`
- Antenna delay calibration
