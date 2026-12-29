# 前方・下面 ToF による SLAM の計画

状態: **実装中**（段階 1 = シミュレーションは実装済み。実機では未確認）。作成 2026-12-29、最終更新 2026-12-29。

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このドキュメントについて

StampFly の前方 ToF と下面 ToF だけで SLAM（自己位置推定と地図作成の同時実行）を行う機能の、設計・評価・進め方を書く。使い方は [simulator/slam/README.md](../../simulator/slam/README.md) にある。

### 目的

ファームの水平位置は、オプティカルフロー（下面カメラの模様の動き）の速度を積分した値なので、飛ぶほどずれる。壁までの距離を地図と照らし合わせて、このずれを減らす。同時に部屋の地図を作り、未知の場所の探索と帰還を自動で行う。

### 段階

| 段階 | 内容 | 状態 |
|------|------|------|
| 1 | SILS（Software-in-the-Loop Simulation、ファームを PC 上で動かす模擬）の中で、離陸・探索・帰還・着陸までを行い、ダッシュボードで見る | 実装済み |
| 2 | 実機の飛行ログ（前方 ToF を含む）を同じ SLAM に通し、前方 ToF のモデルと雑音の値を実測に合わせる | 未着手 |
| 3 | 実機を PC から飛ばし、テレメトリを受けて実時間で SLAM と探索を動かす | 未着手 |

## 2. センサの制約と方式

### 前方 ToF で分かること

前方 ToF（VL53L3CX）は、約 25 度の円すいの中で最も近い面までの距離を 1 つだけ、毎秒約 30 回返す。レーザスキャナのような方向ごとの距離は得られない。既定の設定で測れるのは約 1.8 m までで、ヒストグラム併合を有効にすると 3 m まで測れるが、読みが約 0.2 秒古くなる（`firmware/vehicle/docs/detailed_design.md` §5）。

このため、機体の向きを左右に振って周りを見回し、読みを「円すいの幅の弧のどこかに面がある」という情報として地図に入れる。

### 採用した方式

| 部分 | 方式 | 理由 |
|------|------|------|
| 位置と地図 | 粒子フィルタ（位置の候補を 120 個持ち、読みに合う候補を残す方式）。候補ごとに 5 cm 格子の占有格子地図を持つ | 1 回の読みが曖昧なので、候補を 1 つに絞らずに済む方式が合う |
| 移動の予測 | ファームの推定位置の変化に雑音を加える | 実機でもテレメトリで得られる |
| 読みの照合 | 円すいの中で地図の障害物のうち最も近い群の平均距離と比べる | センサ自体の性質に合わせる |
| 下にある物の高さ | 下面 ToF の跳び（7 cm 以上）を段差として足し合わせる | ファームは直下の面からの高さを保つので、読みの値だけでは机が分からない |
| 探索 | 分かっている空きと未知の境目のうち、近くて大きい所へ順に向かう | 部屋の形を前もって知らなくてよい |
| 指令 | Tello 風の `rc` コマンド | 実機も同じコマンドを受け付ける |

SLAM と探索は PC 側で動き、機体ファームは変更していない。

### 模擬の範囲

| 項目 | 模擬の内容 |
|------|-----------|
| 機体・制御・推定 | 実機と同じファーム。物理は SILS（MuJoCo） |
| 前方 ToF | 円すいの中の 37 本の光線と部屋の形から計算。雑音（標準偏差 4 mm + 距離の 0.8 %）と欠測 2 % は**仮定した値** |
| 下面 ToF・オプティカルフロー・IMU | SILS の模擬、雑音の段階 `n1` |

含めていないもの: 黒い面や鏡・ガラスでの測り損ね、人や物の動き、床の模様によるフローの尺度の変化、壁の近くの空気の流れ、無線の遅れ。

## 3. 評価

### 条件

`sf slam evaluate --seeds 12`。4.6 × 6.0 m の 2 部屋と通路の住居、雑音 `n1`、1 回の飛行は約 2 分半・約 30 m。12 回とも探索して離陸地点へ帰り、着陸した。調整には乱数 1〜6 の飛行だけを使い、7〜12 は調整後に初めて飛ばした。

### 結果

位置のずれ（真の位置との差）。

| 飛行 | ファームの推定のみ、二乗平均 | SLAM、二乗平均 | ファームの推定のみ、帰着時 | SLAM、帰着時 |
|------|------|------|------|------|
| 12 回の平均 | 0.218 m | 0.155 m（29 % 減） | 0.343 m | 0.141 m（59 % 減） |
| 調整に使った 1〜6 の平均 | 0.220 m | 0.170 m | 0.322 m | 0.167 m |
| 使っていない 7〜12 の平均 | 0.215 m | 0.141 m | 0.364 m | 0.115 m |

| 項目 | 値 |
|------|-----|
| 二乗平均が SLAM で小さくなった飛行 | 12 回中 11 回 |
| 帰着時のずれが SLAM で小さくなった飛行 | 12 回中 11 回 |
| 地図が空きと示した床の割合 | 平均 84 % |

SLAM が負けた飛行もある（乱数 3 の二乗平均は 0.093 m から 0.122 m、乱数 2 の帰着時は 0.179 m から 0.301 m に増えた）。フローだけの推定が元々 0.1 m 程度まで合っている飛行では、SLAM で良くなる余地は小さい。

### 前方 ToF の設定の比較

3 m まで測れる設定（`--range long`）では、4 回の平均で帰着時のずれが 0.470 m から 0.249 m になり、床の 93 % を地図にした。広く見える一方、読みの遅れを補正していないので、同じ乱数 1〜4 の既定の設定（SLAM の帰着時の平均 0.146 m）よりずれが大きい。既定の設定のままとする。

## 4. 残る課題

| 項目 | 内容 |
|------|------|
| 実機の前方 ToF との照合 | 雑音・欠測・1.8 m 付近の有効な読みの割合を実測の値に置き換える（段階 2） |
| 読みの遅れの補正 | 測った時刻の位置に読みを合わせる。`long` の設定を使う前に要る |
| 向きのずれ | 前方 ToF 1 つでは向きの誤差を直す情報が少なく、今の SLAM は主に位置を直す |
| 部屋の種類 | 評価は 1 つの部屋だけ。広い部屋・細長い通路では手がかりが減る |
| 実時間性 | SLAM の計算は 1 回 2〜5 ms（周期 33 ms、PC）。無線の遅れを含めた確認は段階 3 |

---

<a id="english"></a>

# Plan: SLAM with the front and bottom ToF

Status: **in progress** (stage 1 = simulation is implemented; not confirmed on real hardware). Created 2026-12-29, last updated 2026-12-29.

## 1. Overview

### About this document

Design, evaluation and next steps of SLAM (simultaneous localization and mapping) using only the front and bottom ToF of StampFly. Usage is in [simulator/slam/README.md](../../simulator/slam/README.md).

### Purpose

The firmware's horizontal position integrates the velocity from optical flow, so it drifts as the craft flies. Comparing wall distances with a map reduces the drift. At the same time a map of the room is made, and exploration and return are automatic.

### Stages

| Stage | Content | Status |
|-------|---------|--------|
| 1 | Take-off, exploration, return and landing in the SILS (Software-in-the-Loop Simulation, the firmware running on a PC), shown on a dashboard | Implemented |
| 2 | Run real flight logs (with the front ToF) through the same SLAM and fit the front ToF model and noise to measurements | Not started |
| 3 | Fly the real craft from a PC, with SLAM and exploration in real time on its telemetry | Not started |

## 2. Sensor limits and method

### What the front ToF tells

The front ToF (VL53L3CX) returns one distance, to the nearest surface inside a cone of about 25 degrees, about 30 times a second. It does not give a distance per direction as a laser scanner does. With the default setting it reaches about 1.8 m; with histogram merge on, 3 m, but readings are about 0.2 s old (`firmware/vehicle/docs/detailed_design.md` §5).

The craft therefore turns left and right to look around, and each reading enters the map as "there is a surface somewhere on this arc".

### Method

| Part | Method | Reason |
|------|--------|--------|
| Position and map | Particle filter (120 candidate positions; those that agree with the readings survive), each with its own occupancy grid of 5 cm cells | One reading is ambiguous, so keeping several candidates fits |
| Motion prediction | Change of the firmware's estimate plus noise | Available from telemetry on the real craft |
| Matching a reading | Compared with the mean distance of the nearest group of mapped obstacles in the cone | Follows how the sensor works |
| Height of what is below | Jumps of the bottom ToF (7 cm or more) are added up as steps | The firmware holds the height above the surface, so the reading alone does not show a table |
| Exploration | Goes to near and large edges between known free space and the unknown | The shape of the room need not be known |
| Commands | Tello-style `rc` | The real craft accepts the same commands |

SLAM and exploration run on the PC; the vehicle firmware is not changed.

### What is simulated

| Item | Simulation |
|------|-----------|
| Craft, control, estimation | Same firmware as the real craft, physics by the SILS (MuJoCo) |
| Front ToF | 37 rays in the cone against the shape of the room. Noise (standard deviation 4 mm + 0.8 % of distance) and 2 % lost samples are **assumed values** |
| Bottom ToF, optical flow, IMU | SILS models, noise level `n1` |

Not included: failures on black surfaces, mirrors and glass, moving people or objects, flow scale changes from floor texture, air flow near walls, radio delay.

## 3. Evaluation

### Conditions

`sf slam evaluate --seeds 12`: an apartment of 4.6 × 6.0 m with two rooms and a corridor, noise `n1`, about two and a half minutes and 30 m per flight. All 12 flights explored, returned to the take-off point and landed. Only seeds 1 to 6 were used for tuning; 7 to 12 were flown for the first time afterwards.

### Results

Position error (distance from the true position).

| Flights | Firmware only, RMS | SLAM, RMS | Firmware only, at return | SLAM, at return |
|------|------|------|------|------|
| Mean of 12 | 0.218 m | 0.155 m (29 % less) | 0.343 m | 0.141 m (59 % less) |
| Mean of 1 to 6, used for tuning | 0.220 m | 0.170 m | 0.322 m | 0.167 m |
| Mean of 7 to 12, not used | 0.215 m | 0.141 m | 0.364 m | 0.115 m |

| Item | Value |
|------|-------|
| Flights with a smaller RMS error with SLAM | 11 of 12 |
| Flights with a smaller error at return with SLAM | 11 of 12 |
| Share of the floor mapped as free | 84 % on average |

SLAM lost in some flights (seed 3: RMS rose from 0.093 m to 0.122 m; seed 2: error at return rose from 0.179 m to 0.301 m). When the firmware alone is already within about 0.1 m, little is left to gain.

### Front ToF setting

With the 3 m setting (`--range long`) the mean error at return over 4 flights went from 0.470 m to 0.249 m and 93 % of the floor was mapped. It sees farther, but the delay of the readings is not compensated, so the error is larger than with the default setting on the same seeds 1 to 4 (mean 0.146 m at return with SLAM). The default setting stays.

## 4. Open issues

| Item | Content |
|------|---------|
| Comparison with the real front ToF | Replace noise, lost samples and the share of valid readings near 1.8 m with measurements (stage 2) |
| Compensating the reading delay | Place a reading at the pose of the time it was measured. Needed before using `long` |
| Heading error | One front ToF gives little information on heading; the present SLAM mainly corrects position |
| Kinds of rooms | Evaluated in one room only. Large rooms and long corridors give fewer cues |
| Real time | One SLAM step takes 2 to 5 ms on a PC (period 33 ms). Radio delay is to be checked in stage 3 |
