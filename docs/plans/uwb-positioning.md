# UWB 測位による位置補正の計画

状態: **実装中**（段階 1・2・4 のコードと SILS まで。実機では未確認）。作成 2026-12-28、最終更新 2027-01-01。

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
| 取り込む量 | 距離から計算した水平位置だけ。高さは ToF による推定高度をソルバに与える | 高さは ToF のほうが正確。フィルタ済みの位置を入れると二重のフィルタになる |
| 機体の向き | 機首を部屋の +X 軸に向けて置く（利用者の決定、2026-12-28。当面の運用） | ヨーを補正するセンサがなく、方位は起動時の機首が基準になる |
| 通信の経路 | トピック `sensor_uwb`（Queue 2） | ほかの低レートのセンサと同じ |
| 校正の値 | パラメータ `uwb.anchorN.*` にあとから入れる。校正を待たずに開発を進める（利用者の決定、2027-01-01） | 校正はいつでもできる |

## 2. 段階

| 段階 | 内容 | 合格の条件 | 状態 |
|------|------|-----------|------|
| 1 | 取り込みの経路・位置合わせ・位置の補正・SILS の模擬 | 無効のとき既存の試験の結果が変わらない。遅れ・途切れ・外れ値・方位ずれの試験に合格 | 実装済み |
| 2 | 機体に UWB モジュールのドライバとタスクを載せ、位置を記録する（制御には使わない） | 400 Hz のループの周期と空き RAM に問題がない | コードは実装済み、実機では未確認 |
| 3 | 飛行中に記録し、オフラインで精度を調べる | 測位値の誤差と遅れがわかり、既定値を選べる | 未着手 |
| 4 | 飛行中に補正する | 3 分の定点保持で、部屋の中の場所から 0.25 m 以内。UWB を切っても戻しても急に動かない | コードは実装済み、SILS で確認（5 章）。実機では未確認 |
| 5 | 距離ごとの取り込み・部屋座標での経路の飛行 | 別に決める | 未着手 |

### 実機の作り（段階 2・4）

UwbTask がアンカーと 1 台ずつ測距し、位置を計算する。水平位置はトピック `sensor_uwb` で推定器に渡し、測った内容はすべて `uwb_measurement` に記録する。推定器が水平位置を使うのは `eskf.use_uwb=1` のときだけで、既定は 0 である。0 のままなら、測った位置は推定にも制御にも影響しない。

| 項目 | 内容 |
|------|------|
| ドライバ | `sf_hal_uwb`。測位ライブラリ m5stamp_uwb_localizer の、タグに要る部分だけを同梱（`vendor/m5stamp_uwb_localizer/VERSION.md` に版とライセンス）。無線チップのドライバは Qorvo 製の IC と共に使う場合に限り利用できる |
| 接続 | StampS3A の背面 12 ピン FPC コネクタ。IMU とは別の SPI バス（SPI3）なので、IMU の読み出しは待たされない |
| タスク | コア 0、優先度 11（飛行に関わる全タスクより下）、スタック 8 KB。400 Hz の 2 タスクはコア 1 で動く |
| 測距 | DS-TWR（2 往復の測距）。応答がなければ 2 ms 待って 2 回まで再試行する。1 周はアンカー 1 台あたり約 9 ms |
| 位置 | 1 周の距離の最小二乗（ライブラリの Lv2）。推定器に渡す x・y は、機体の高さを与えて解く（下の節）。x・y・z を解いた位置も、アンカーから z が決まるときは記録する。2 台以下なら距離だけを記録する |
| 記録 | Data Stream のエントリ 0x53 → フライトログのストリーム `uwb`（アンカーごとの距離も残すので、後から解き直せる） |
| 表示 | CLI の `uwb`（アンカーごとの応答の割合・距離・位置・測距の時間・ソルバの時間・スタックの残りと、補正の状態・原点） |
| モジュールが無いとき | 警告を 1 行ログに出してタスクを終える。飛行は変わらない |

RAM の増加の見積もりは合計約 15 KB である。内訳は、タスクのスタック 8 KB、ドライバのオブジェクト約 3 KB、転送バッファ 1 KB、固定の領域など約 3 KB（ESP32 用ビルドの結果とソースからの計算で、実機では未測定）。起動ログの `free RAM ... before, ... after the start` で実測できる。

### 高さを与えて水平位置を解く

ソルバに与える高さは `uwb.fixed_height`（床に置いたときの UWB アンテナの、部屋座標での高さ）＋ 推定高度で、推定高度は ToF による。理由は 2 つある。

- アンカーの上下の対称な位置（鏡像）が選ばれない
- 未知数が x・y の 2 つなので、アンカー 4 台で距離が 2 つ余り、反射などで誤った距離 1 つを見つけて除ける。x・y・z を解くと余りは 1 つで、どの距離が誤りかを決められない

### 段階 2 の実機での手順

パラメータは起動時に 1 回だけ読む。設定したら `param save` のあと再起動する。

1. 初めて電源を入れる前に、変換基板のコネクタ J1 の 3V3 と GND が、モジュール側の 2 番ピンと 1 番ピンに正しくつながっていることをテスタで確かめる（測位ライブラリのリポジトリの `hardware/stampfly_uwb_adapter/README.md`）
2. `firmware/vehicle` で `idf.py -B build/uwb -DSDKCONFIG=build/uwb/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.uwb" build flash monitor` を実行し、UWB 入りのファームをビルドして書き込む。通常のビルドとは別のフォルダに作られ、通常のビルドには UWB は入らない
3. アンカーを設定しないまま起動し、CLI の `uwb` が `radio 0xdeca0314 answers` を出すことを確かめる
4. アンカーの数と位置を設定する。例: `param set uwb.anchor.count 4`、`param set uwb.anchor1.addr 2`、`param set uwb.anchor1.x 0`（`y`・`z` も同様）。アンカーから引く長さ（アンテナ遅延）は `uwb.anchor1.delay`
5. 再起動し、`uwb` で距離と位置を、`status` でループの周期と空き RAM を、`stack` でスタックの残りを見る。UWB なしのビルドの値と比べる
6. `sf log wifi` で記録し、ストリーム `uwb` を調べる

### 段階 4 の実機での手順

段階 2 の手順が終わり、アンカーの位置とアンテナ遅延（校正の値）を入れてから行う。

1. `param set uwb.fixed_height` に、床に置いた機体のアンテナの高さを、アンカーの z と同じ基準で入れる。`param save` のあと再起動する
2. `eskf.use_uwb` は 0 のまま、機首を部屋の +X に向けて置き、3 s 待つ。`uwb` の `correct` の行が `ready` になり、原点がメジャーで測った場所と合うことを確かめる
3. 0 のまま飛ばして前後左右に 1 m ほど動かす。方位の検査は補正が無効でも動くので、`UWB heading wrong` が出ないことを確かめる。次に、機首を 90 度違う向きに置いて同じように動かし、出ることを確かめる
4. 機首を +X に戻し、`param set eskf.use_uwb 1` で 10 s、次に 1 分の保持をする
5. 3 分の保持。床の印からのずれを真上か側面の映像で測り、0.25 m 以内を確かめる
6. 保持の途中でアンカーの電源を切り、10 s 後に入れ直す。急に動かず、元の場所に戻ることを確かめる

## 3. 部屋座標・方位・原点

`UwbRoomAlignment`（`sf_core/include/uwb_room_alignment.hpp`）が、部屋座標を推定器の座標系に変換する。

| 違い | 扱い |
|------|------|
| 軸 | 部屋座標は z が上の右手系、推定器は NED（z が下）。機首が部屋の +X を向くとき、北 = +x、東 = −y |
| 方位 | 推定器のヨーは、最後の全リセットのときの機首の向きを 0 とする。全リセットは起動時だけでなく、**着陸などで IDLE_GROUND に戻るたびに**起きる |
| 原点 | 推定器の位置は離陸で 0 になる。床の上で最後に受け取った 45 個（約 1.6 s）の測位値の中央値を、原点の部屋座標とする。原点の誤差は飛行の間ずっと残るので、長い時間の中央値を取る。床で足りなければ飛行中に学習する |

> **注意:** 機首を部屋の +X に向けるのは、起動のときだけでは足りない。着陸した向きが次の飛行のヨー 0 になるので、**毎回の離陸の前に**機首を +X に向けて置き直す。

飛行中に推定器が全リセットされたときは方位がわからなくなるので、床に戻るまで測位値を使わない。

### 飛行中の方位の検査

機首を 90 度違う向きに置くと、補正が機体を横へ動かし、位置が発散する。`UwbHeadingCheck`（`sf_core/include/uwb_heading_check.hpp`）は、直前の約 4 s の移動を、UWB の測位値と、推定速度の積分（オプティカルフローによる。UWB は速度を変えない）とで比べる。2 つの移動の向きの差が機首のずれである。45 度を超える状態が約 0.5 s 続いたら、警告 `UWB heading wrong` をログに出し、床に戻るまで測位値を使わない。機体が動くまでは（窓の中で二乗平均平方根 0.15 m 未満）何も判定しない。

検出までに機体は動く（5 章）。機首を +X に向けて置く決まりは、そのまま必要である。45 度以下のずれは検出せず、補正もしない。

## 4. 推定器での補正

`EskfCore::updateUwbPosition()` が行う。動かす状態は水平位置（POS_X・POS_Y）だけで、速度・姿勢・バイアスには触れない。誤った測位値が姿勢や角速度の制御に届かないようにするためである。

| 仕組み | 内容 | パラメータ（既定値） |
|--------|------|------|
| 遅れの補償 | 測位値は測距した時刻の位置なので、推定速度 × 経過時間だけ進めてから比べる。0.5 s より古いものは使わない | — |
| 観測ノイズ | パラメータと、ソルバが出す標準偏差の大きいほう | `eskf.obs.uwb_noise`（0.10 m。SILS の 3 分の保持で 0.15 m より最大のずれが小さく、さらに小さくしても変わらなかった） |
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

もう 1 つの事象 `uwb_range` は、UWB モジュールの代わりになる（`simulator/sils/devices/uwb_tag_sim.cpp`）。アンカーまでの距離を Plant の真の位置から作り、ファーム自身の UwbTask とソルバが位置を計算する。アンカーの配置・校正の残りの誤差・反射・応答なしの影響は、これに含まれる。

| シナリオ | 確かめること |
|----------|--------------|
| `uwb_range_hold3min` | 3 分の定点保持が 0.25 m 以内（段階 4 の条件） |
| `uwb_range_dropout` | アンカーが 10 s 応答しなくなり、戻る。切れても戻っても急に動かない |
| `uwb_range_heading_wrong` | 機首が 90 度ずれていたら検出し、UWB を使うのをやめて保持を続ける |

### 距離から計算した位置での結果（2027-01-01、ノイズ n2）

条件: 5 m 四方の部屋の隅に、高さ 0.3 m と 1.8 m を交互にしたアンカー 4 台。距離のノイズ 5 cm、校正の残りの誤差 +5・−5・+5・−3 cm、1 m 長い距離 3 %、応答なし 5 %。**どれも仮定した値で、実機の測定ではない。**

| 3 分の保持 | 離陸点からの最大のずれ | RMS |
|------|------|------|
| UWB あり、フローに誤差なし、種 5 通り | 0.19〜0.25 m | 0.08〜0.09 m |
| UWB あり、フローに 5 cm/s の誤差（向きはいろいろ）、種 7 通り | 0.21〜0.28 m | 0.08〜0.10 m |
| UWB なし、フローに誤差なし、種 2 通り | 0.74・0.81 m | 0.37 m |
| UWB なし、フローに 5 cm/s の誤差 | 9.1 m | — |

5 cm/s の誤差を与えた 7 本のうち 1 本が 0.25 m を超えた（最大 0.28 m、超えた時間は 0.4 %）。**0.25 m は余裕のない条件である。** ずれの大部分は保持の揺れ（各軸 ±5〜6 cm）で、UWB が無くても同じ大きさで出る。推定の誤差は、揺れが 1.3〜1.8 cm、フローの誤差によるずれが 4〜5 cm、原点の誤差が 1〜3 cm である。

| ほかの条件 | 結果 |
|------|------|
| 10 s の途切れ、フローに 5 cm/s の誤差 | 途切れの間に 0.71 m 離れ、戻るときの速さ 0.45 m/s 以下、傾き 4.3 度以下。途切れが始まってから 2 s の移動は 0.09 m 以下 |
| 機首のずれ 45 度以下 | 安定（最大 0.20〜0.27 m）、誤った検出なし |
| 機首のずれ 50〜180 度 | 検出して UWB を使うのをやめる。離陸点からの最大のずれは 90 度で 0.87 m、ほかの角度で 1.3〜3.4 m |

機首のずれの 2 行は、既定値を決める前（観測ノイズ 0.15 m、原点 15 個）の実行による。90 度だけは決めたあとにも確かめた（0.86 m）。

### 調べた範囲（計算済みの位置を模擬した、段階 1 の開発時の実行、ノイズ n2）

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

- **フローの速度の誤差:** 一定の誤差があると、UWB で補正していても推定が 4〜5 cm ずれ、途切れている間に離れていく。実機の誤差の大きさを段階 3 の記録で測り、必要なら推定器で誤差も推定する
- **部屋座標での演技:** 演技の軌道は、今も離陸点を基準にしている。部屋の決まった場所で飛ばすには、置く場所の精度がそのまま残る（段階 5）
- **方位のずれの補正:** 45 度以下のずれは検出も補正もしない。30 度ずれていれば、動いた向きも部屋に対して 30 度ずれる
- 400 Hz のループの周期と空き RAM への影響は、実機で未測定（2 章の手順 5）。推定器の補正の処理時間は、段階 4 の実機の確認で測る（工程別の計測では、今は `rest` に入る）
- 水平位置は、ソルバに与える高さの誤差の影響を受ける。`uwb.fixed_height` はアンカーの z と同じ基準で測る。床の段差や物の上を飛ぶときは、ToF の高さの誤差もここに入る
- 推定器への取り込みの様子は、CLI の `uwb` の `correct` の行と、シリアルのログ（`UWB fixes arriving`・`UWB fixes stopped`・`UWB origin learned`・`UWB re-acquisition`・`UWB heading wrong`）で確かめる
- アンテナ遅延の校正

---

<a id="english"></a>

# Plan: position correction with UWB positioning

Status: **in implementation** (code of stages 1, 2 and 4, checked in SILS only; not verified on hardware). Created 2026-12-28, last updated 2027-01-01.

## 1. Overview

### About This Document

The design and the stages of an optional feature: feeding the position from ultra-wideband (UWB) positioning into the vehicle's state estimation. UWB positioning measures the distance between the craft and several anchors (radios at known places in the room) by the travel time of radio pulses, and computes the craft's position from the distances.

### Why

The horizontal position of POS_HOLD is the integral of the optical-flow velocity. Its error only accumulates, and it says nothing about the absolute place in the room. UWB measures the position itself, so it can remove the accumulated error.

### Decisions

| Item | Decision | Reason |
|------|----------|--------|
| Default | Off. Corrections happen only when both the build option `CONFIG_SF_ENABLE_UWB` (default n) and the parameter `eskf.use_uwb` (default 0) are on | A craft without UWB must not change |
| What is used | Only the horizontal position computed from the distances. The solver is given the height from the ToF | The ToF is more accurate in height; a position that was already filtered would be filtered twice |
| Heading | Put the craft down with its nose along the room's +X axis (user's decision, 2026-12-28, for now) | No sensor corrects the yaw, so the nose direction at boot is the reference |
| Path | Topic `sensor_uwb` (Queue 2) | As the other low-rate sensors |
| Calibration values | Entered later as the parameters `uwb.anchorN.*`; the development does not wait for them (user's decision, 2027-01-01) | The calibration can be done at any time |

## 2. Stages

| Stage | Content | Pass criteria | Status |
|-------|---------|---------------|--------|
| 1 | Consumption path, frame alignment, position correction, simulation in SILS | Existing test results unchanged when off; tests with delay, dropout, outliers and heading offset pass | Implemented |
| 2 | Driver and task of the UWB module on the craft; positions recorded, not used | No problem with the 400 Hz loop period and the free RAM | Code implemented, not verified on hardware |
| 3 | Record in flight, study the accuracy offline | Error and delay of the fixes known, defaults can be chosen | Not started |
| 4 | Correct in flight | A 3-minute hold within 0.25 m of its place in the room; no sudden movement when UWB is switched off or on again | Code implemented and checked in SILS (section 5); not verified on hardware |
| 5 | Range-by-range fusion, paths in room coordinates | To be decided | Not started |

### How It Is Built on the Craft (Stages 2 and 4)

UwbTask ranges with the anchors one by one and computes the position. The horizontal position goes to the estimator on the topic `sensor_uwb`, and everything that was measured is recorded on `uwb_measurement`. The estimator uses the horizontal position only with `eskf.use_uwb=1`; the default is 0, and then the measured position affects neither the estimate nor the control.

| Item | Content |
|------|---------|
| Driver | `sf_hal_uwb`, with the tag part of the library m5stamp_uwb_localizer (version and licenses in `vendor/m5stamp_uwb_localizer/VERSION.md`). The radio chip driver may be used only with an IC made by Qorvo |
| Connection | The 12-pin FPC connector at the back of the StampS3A. It is a separate SPI bus (SPI3), so the IMU read never waits for it |
| Task | Core 0, priority 11 (below every flight task), stack 8 KB. The two 400 Hz tasks run on core 1 |
| Ranging | DS-TWR (double-sided two-way ranging). Without an answer it waits 2 ms and retries up to twice. One cycle takes about 9 ms per anchor |
| Position | Least squares on the distances of one cycle (the library's Lv2). The x and y for the estimator are solved with the height of the craft given (section below). A position with x, y and z solved is recorded as well when the anchors determine z. With 2 anchors or fewer only the distances are recorded |
| Record | Data Stream entry 0x53, flight-log stream `uwb` (with the distance to each anchor, so a position can be solved again later) |
| Display | CLI `uwb` (answer rate and distance per anchor, position, ranging time, solver time, free stack, and the state of the correction with the origin) |
| Without the module | One warning in the log and the task ends; the flight does not change |

The RAM increase is estimated at about 15 KB in total: 8 KB task stack, about 3 KB driver objects, 1 KB transfer buffers and about 3 KB of static data and the like (from the ESP32 build and the source, not measured on the craft). The boot log line `free RAM ... before, ... after the start` shows the measured value.

### Horizontal Position Solved With the Height Given

The height given to the solver is `uwb.fixed_height` (room height of the UWB antenna while the craft is on the floor) plus the estimated altitude, which comes from the ToF. There are two reasons:

- The mirror image of the position above or below the anchors cannot be chosen
- With only x and y unknown, four anchors leave two distances to spare, so that one wrong distance (a reflection, for example) can be found and left out. With x, y and z unknown only one is left, which does not tell which distance is wrong

### Stage 2 Procedure on the Craft

The parameters are read once at boot: `param save` and reboot after setting them.

1. Before the first power-on, check with a tester that 3V3 and GND of connector J1 on the adapter board reach pins 2 and 1 of the module (`hardware/stampfly_uwb_adapter/README.md` in the library's repository)
2. In `firmware/vehicle`, run `idf.py -B build/uwb -DSDKCONFIG=build/uwb/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.uwb" build flash monitor` to build and flash the firmware with UWB. It is built in its own folder; the normal build does not contain UWB
3. Boot without configured anchors and check that the CLI command `uwb` prints `radio 0xdeca0314 answers`
4. Set the number and places of the anchors, e.g. `param set uwb.anchor.count 4`, `param set uwb.anchor1.addr 2`, `param set uwb.anchor1.x 0` (and `y`, `z`). The length to subtract for an anchor (antenna delay) is `uwb.anchor1.delay`
5. Reboot. Read distances and position with `uwb`, loop period and free RAM with `status`, free stack with `stack`, and compare with a build without UWB
6. Record with `sf log wifi` and study the stream `uwb`

### Stage 4 Procedure on the Craft

After the stage 2 procedure, with the anchor places and antenna delays (calibration values) entered.

1. Set `uwb.fixed_height` to the height of the antenna with the craft on the floor, from the same reference as the z of the anchors. `param save` and reboot
2. Leave `eskf.use_uwb` at 0. Put the craft down with its nose along room +X and wait 3 s. In the output of `uwb`, the line `correct` must say `ready`, and the origin must agree with the place measured with a tape
3. Still at 0, fly about 1 m forward, back and sideways. The heading check also runs without the correction: `UWB heading wrong` must not appear. Then put the craft down 90 deg off and move in the same way: it must appear
4. Nose along +X again, `param set eskf.use_uwb 1`, hold for 10 s, then for 1 minute
5. Hold for 3 minutes. Measure the distance from a mark on the floor in a video from above or from the side: within 0.25 m
6. During a hold, switch the anchors off and on again 10 s later. The craft must not move suddenly and must return to its place

## 3. Room Frame, Heading and Origin

`UwbRoomAlignment` (`sf_core/include/uwb_room_alignment.hpp`) converts the room frame to the estimator's frame.

| Difference | Handling |
|------------|----------|
| Axes | The room frame is right-handed with z up, the estimator uses NED (z down). With the nose along room +X: north = +x, east = −y |
| Heading | The estimator's yaw is 0 in the nose direction of its last full reset. That happens at boot and also **every time the craft returns to IDLE_GROUND**, e.g. after a landing |
| Origin | The estimated position becomes 0 at takeoff. The median of the last 45 fixes received on the floor (about 1.6 s) is the room position of that origin; an error of the origin stays for the whole flight, hence the long time. If there were not enough, it is learned in flight |

> **Caution:** pointing the nose along room +X at boot is not enough. The heading after a landing becomes yaw 0 of the next flight, so put the craft down with its nose along +X **before every takeoff**.

After a full reset of the estimator in flight the heading is unknown, so no fix is used until the craft is on the floor again.

### Heading Check in Flight

With the nose put down 90 deg off, the correction moves the craft sideways and the position diverges. `UwbHeadingCheck` (`sf_core/include/uwb_heading_check.hpp`) compares the movement of the last 4 s or so as measured by UWB with the integral of the estimated velocity (from the optical flow; UWB never changes the velocity). The angle between the two movements is the heading error. When it stays above 45 deg for about 0.5 s, the warning `UWB heading wrong` is logged and no fix is used until the craft is on the floor again. Nothing is decided before the craft has moved (RMS below 0.15 m within the window).

The craft does move before the error is found (section 5), so the rule to put the nose along +X still applies. Errors of 45 deg or less are neither reported nor corrected.

## 4. Correction in the Estimator

`EskfCore::updateUwbPosition()`. Only the horizontal position (POS_X, POS_Y) moves. Velocity, attitude and biases are untouched, so that a wrong fix cannot reach the attitude and rate control.

| Mechanism | Content | Parameter (default) |
|-----------|---------|---------------------|
| Delay compensation | A fix is the position at the time of ranging; it is carried forward by estimated velocity x age before the comparison. Fixes older than 0.5 s are not used | — |
| Observation noise | The larger of the parameter and the solver's standard deviation | `eskf.obs.uwb_noise` (0.10 m; in 3-minute holds in SILS the largest offset was smaller than with 0.15 m, and did not change with smaller values) |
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

A second event, `uwb_range`, stands in for the UWB module (`simulator/sils/devices/uwb_tag_sim.cpp`): it makes the distances to the anchors from the plant's true position, and the firmware's own UwbTask and solver compute the position. The effects of the anchor geometry, remaining calibration errors, reflections and missing answers are included.

| Scenario | What it checks |
|----------|----------------|
| `uwb_range_hold3min` | A 3-minute hold within 0.25 m (criterion of stage 4) |
| `uwb_range_dropout` | The anchors stop answering for 10 s and return; no sudden movement at either moment |
| `uwb_range_heading_wrong` | With the nose 90 deg off, the error is found, UWB is no longer used and the hold goes on |

### Results With Positions Computed From Distances (2027-01-01, noise n2)

Conditions: four anchors in the corners of a 5 m x 5 m room, alternately 0.3 m and 1.8 m high. Distance noise 5 cm, remaining calibration errors +5, −5, +5 and −3 cm, 3 % of the distances 1 m too long, 5 % without an answer. **All of these are assumptions, not measurements on the craft.**

| 3-minute hold | Largest distance from the launch point | RMS |
|-----------|------|------|
| UWB, no flow error, 5 seeds | 0.19–0.25 m | 0.08–0.09 m |
| UWB, flow error of 5 cm/s in various directions, 7 seeds | 0.21–0.28 m | 0.08–0.10 m |
| No UWB, no flow error, 2 seeds | 0.74 and 0.81 m | 0.37 m |
| No UWB, flow error of 5 cm/s | 9.1 m | — |

One of the seven runs with the 5 cm/s error exceeded 0.25 m (0.28 m at most, for 0.4 % of the time). **The criterion of 0.25 m leaves no margin.** Most of the distance is the jitter of the hold (±5–6 cm per axis), which is as large without UWB. The estimate itself fluctuates by 1.3–1.8 cm, is offset by 4–5 cm due to the flow error, and the origin is off by 1–3 cm.

| Other conditions | Result |
|-----------|------|
| 10 s dropout, flow error of 5 cm/s | Drifts 0.71 m away during the dropout; returns at 0.45 m/s or less, tilt 4.3 deg or less. Moves 0.09 m or less in the first 2 s of the dropout |
| Nose off by 45 deg or less | Stable (0.20–0.27 m at most), no false detection |
| Nose off by 50–180 deg | Found, UWB no longer used. Largest distance from the launch point 0.87 m at 90 deg and 1.3–3.4 m at the other angles |

The two rows on the nose come from runs before the defaults were chosen (observation noise 0.15 m, 15 origin samples). Only 90 deg was repeated afterwards (0.86 m).

### Range studied (development runs of stage 1 with solved positions, noise n2)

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

- **Velocity error of the flow:** with a constant error the estimate is 4–5 cm off even with UWB, and the craft drifts during a dropout. Measure the size of the error on the craft with the records of stage 3; if needed, estimate it in the estimator
- **Shows in room coordinates:** a show track still starts from the takeoff point. To fly at a fixed place in the room, an error in where the craft is put down remains (stage 5)
- **Correcting the heading:** errors of 45 deg or less are neither reported nor corrected. With the nose 30 deg off, the movements are also 30 deg off in the room
- The effect on the 400 Hz loop period and the free RAM has not been measured on the craft (step 5 of the procedure in section 2). The time of the correction in the estimator is measured in stage 4 (in the per-step timing it is counted in `rest` for now)
- An error of the height given to the solver affects the horizontal position. Measure `uwb.fixed_height` from the same reference as the z of the anchors. Over steps or objects on the floor, the height error of the ToF enters here as well
- The path into the estimator can be followed with the line `correct` of the CLI command `uwb` and in the serial log (`UWB fixes arriving`, `UWB fixes stopped`, `UWB origin learned`, `UWB re-acquisition`, `UWB heading wrong`)
- Antenna delay calibration
