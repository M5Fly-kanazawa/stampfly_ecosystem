# 前方・下面 ToF による SLAM の計画

状態: **実装中**（段階 1 = シミュレーションは実装済み。実機では未確認）。作成 2026-12-29、最終更新 2026-12-29。

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このドキュメントについて

StampFly の前方 ToF と下面 ToF だけで SLAM（自己位置推定と地図作成の同時実行）を行う機能の、設計・評価・進め方を書く。使い方は [simulator/slam/README.md](../../simulator/slam/README.md) にある。

### 目的

ファームの水平位置は、オプティカルフロー（下面カメラの模様の動き）の速度を積分した値なので、飛ぶほどずれる。前に来た場所へ戻ったと分かれば、そこまでに溜まったずれの量が分かるので、経路と地図をまとめて直せる（ループクローズ）。同時に部屋の地図を作り、未知の場所の探索と帰還を自動で行う。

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
| 位置 | ポーズグラフ（1 秒ごとの姿勢を節点とし、節点間のファームの移動と、ループの照合結果を辺とする）。ガウス・ニュートン法で、全ての辺に最もよく合う経路を求める | 1 度の照合で、過去の経路と地図まで直せる |
| 場所の照合 | その場で 1 回転し、1.2 m 以内で 25 秒以上前に 1 回転した時の地図と比べる。位置 ±0.8 m、向き ±10° をずらして最もよく合う所を探す | 1 回の読みは曖昧だが、1 回転分（約 200 回の読み）と近づくときの読みがそろえば場所の形が分かる |
| 閉じる条件 | 一致の度合いが 0.55 以上で、合う場所の広がり（標準偏差）が 0.10 m 以下のときだけ閉じる | 誤って閉じると地図が壊れるので、疑わしければ閉じない |
| 地図 | 5 cm 格子の占有格子地図。ループを閉じるたびに全ての読みから描き直す | 直した経路と地図が食い違わない |
| 下にある物の高さ | 下面 ToF の跳び（7 cm 以上）を段差として足し合わせる | ファームは直下の面からの高さを保つので、読みの値だけでは机が分からない |
| 探索 | 分かっている空きと未知の境目のうち、近くて大きい所へ順に向かう。新しい場所では 1 回転する。50 秒以上ループを閉じておらず、寄り道が 1.5 m 以内なら、前に来た場所でも 1 回転する。着陸の前にも離陸地点で 1 回転する | 部屋の形を前もって知らなくてよい。ずれが大きくなる前に照合の機会を作る |
| 指令 | Tello 風の `rc` コマンド | 実機も同じコマンドを受け付ける |

最初の版は粒子フィルタ（位置の候補を多数持つ方式）だった。粒子フィルタは飛行中のずれを絶えず少しずつ直せるが、溜まったずれをはっきりした 1 回の修正として見つけることも、過去の地図を直すこともしない。同じ 4 回の飛行記録で比べると、飛行中のずれの二乗平均は粒子フィルタ 0.162 m、今の方式 0.220 m、帰着時は 0.083 m と 0.076 m、閉じた後の経路全体は今の方式で 0.164 m だった。経路と地図をまとめて直せることを優先して置き換えた。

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

`sf slam evaluate --seeds 12`。4.6 × 6.0 m の 2 部屋と通路の住居、雑音 `n1`、1 回の飛行は約 3 分・約 42 m で、電池電圧の低下で探索を終える。12 回とも探索して離陸地点へ帰り、着陸した。方式としきい値の調整には乱数 1〜4 の飛行だけを使った。

### 結果

位置のずれ（真の位置との差）。

| 飛行 | ファームの推定のみ、経路全体 | SLAM、直した経路全体 | ファームの推定のみ、帰着時 | SLAM、帰着時 |
|------|------|------|------|------|
| 12 回の平均 | 0.275 m | 0.173 m（37 % 減） | 0.494 m | 0.087 m（82 % 減） |
| 調整に使った 1〜4 の平均 | 0.197 m | 0.126 m | 0.300 m | 0.103 m |
| 使っていない 5〜12 の平均 | 0.314 m | 0.196 m | 0.591 m | 0.079 m |

経路全体は二乗平均である。SLAM の値は、着陸後の、全てのループで直した経路のもの。飛行中のその時々の位置では 0.246 m で、ループを閉じるまでは直らないため差は小さい。

| 項目 | 値 |
|------|-----|
| ループを閉じた飛行 | 12 回中 12 回 |
| 経路全体のずれが SLAM で小さくなった飛行 | 12 回中 12 回 |
| 帰着時のずれが SLAM で小さくなった飛行 | 12 回中 11 回（乱数 9 は 0.120 m から 0.131 m に増えた） |
| 地図の障害物の格子のうち、実際の面から 10 cm 以内の割合 | 平均 72 %（補正なしは 57 %） |
| 地図が空きと示した床の割合 | 平均 88 %（83〜91 %） |

壁の割合は 12 回中 4 回（乱数 3・6・9・11）で補正なしより少し低い。1 回のループが教えるのは出発点と到着点の差だけで、途中のどこでずれたかは分からず、経路へならして割り振るためである。床の残り約 12 % は、主に部屋の隅と家具の脇である。円すいの幅が 25 度あり、隅の奥より手前の壁を先に測るため、隅は丸く写る。

## 4. 残る課題

| 項目 | 内容 |
|------|------|
| 実機の前方 ToF との照合 | 雑音・欠測・1.8 m 付近の有効な読みの割合を実測の値に置き換える（段階 2） |
| 読みの遅れの補正 | 測った時刻の位置に読みを合わせる。`long` の設定を使う前に要る |
| 飛行中のずれ | ループを閉じるまでは直らない。粒子フィルタのような絶え間ない修正との組み合わせが考えられる |
| 部屋の種類 | 評価は 1 つの部屋だけ。広い部屋・細長い通路では手がかりが減る |
| 実時間性 | 普段の計算は 1 回 1 ms 以下（周期 33 ms、PC）。ループを閉じる計算は 1.5〜3.6 秒かかり、模擬ではその間、仮想時計が待つ。実機では別スレッドで計算し、その間はその場で待つ必要がある（段階 3） |

---

<a id="english"></a>

# Plan: SLAM with the front and bottom ToF

Status: **in progress** (stage 1 = simulation is implemented; not confirmed on real hardware). Created 2026-12-29, last updated 2026-12-29.

## 1. Overview

### About this document

Design, evaluation and next steps of SLAM (simultaneous localization and mapping) using only the front and bottom ToF of StampFly. Usage is in [simulator/slam/README.md](../../simulator/slam/README.md).

### Purpose

The firmware's horizontal position integrates the velocity from optical flow, so it drifts as the craft flies. When the craft recognises a place it has been to, the accumulated drift becomes known, and path and map can be corrected together (loop closure). At the same time a map of the room is made, and exploration and return are automatic.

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
| Position | Pose graph: one node a second, linked by the firmware's motion between nodes and by the result of each loop comparison. Gauss-Newton finds the path that agrees best with every link | One comparison corrects the past path and the map too |
| Comparing places | The craft makes a full turn and compares it with the map of an earlier full turn within 1.2 m and at least 25 s ago, trying offsets of ±0.8 m and ±10° | One reading is ambiguous, but a full turn (about 200 readings) and the approach show the shape of a place |
| When to close | Only when the match score is at least 0.55 and the spread of the matching positions (standard deviation) is at most 0.10 m | A wrong closure ruins the map, so a doubtful one is not made |
| Map | Occupancy grid of 5 cm cells, redrawn from all readings at every closure | Path and map never disagree |
| Height of what is below | Jumps of the bottom ToF (7 cm or more) are added up as steps | The firmware holds the height above the surface, so the reading alone does not show a table |
| Exploration | Goes to near and large edges between known free space and the unknown, with a full turn at each new place. If no loop was closed for 50 s and the detour is within 1.5 m, it also turns at a known place; and once more at the take-off point before landing | The shape of the room need not be known, and comparisons happen before the drift grows large |
| Commands | Tello-style `rc` | The real craft accepts the same commands |

The first version was a particle filter (many candidate positions). It corrects drift a little all the time, but neither finds the accumulated drift as one clear correction nor repairs the past map. On the same four recorded flights the RMS error during flight was 0.162 m with the particle filter and 0.220 m now; at return 0.083 m and 0.076 m; and the whole path after closing is at 0.164 m now. It was replaced because path and map are corrected together.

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

`sf slam evaluate --seeds 12`: an apartment of 4.6 × 6.0 m with two rooms and a corridor, noise `n1`, about 3 minutes and 42 m per flight, exploration ended by low battery voltage. All 12 flights explored, returned to the take-off point and landed. Only seeds 1 to 4 were used to tune the method and its thresholds.

### Results

Position error (distance from the true position).

| Flights | Firmware only, whole path | SLAM, whole corrected path | Firmware only, at return | SLAM, at return |
|------|------|------|------|------|
| Mean of 12 | 0.275 m | 0.173 m (37 % less) | 0.494 m | 0.087 m (82 % less) |
| Mean of 1 to 4, used for tuning | 0.197 m | 0.126 m | 0.300 m | 0.103 m |
| Mean of 5 to 12, not used | 0.314 m | 0.196 m | 0.591 m | 0.079 m |

Whole-path values are RMS. For SLAM it is the path after landing, corrected by every loop. The position known at each moment of the flight had 0.246 m: nothing is corrected until a loop closes, so the gain there is small.

| Item | Value |
|------|-------|
| Flights that closed a loop | 12 of 12 |
| Flights with a smaller whole-path error with SLAM | 12 of 12 |
| Flights with a smaller error at return with SLAM | 11 of 12 (seed 9 rose from 0.120 m to 0.131 m) |
| Obstacle cells within 10 cm of a real surface | 72 % on average (57 % without correction) |
| Share of the floor mapped as free | 88 % on average (83 to 91 %) |

In 4 of 12 flights (seeds 3, 6, 9, 11) the wall share is slightly lower than without correction. One loop tells only the difference between its two ends, not where on the way the drift arose, so the correction is spread evenly. The remaining 12 % of the floor is mainly corners and the sides of furniture: the 25 degree cone meets the nearer wall before the end of a corner, so corners come out round.

## 4. Open issues

| Item | Content |
|------|---------|
| Comparison with the real front ToF | Replace noise, lost samples and the share of valid readings near 1.8 m with measurements (stage 2) |
| Compensating the reading delay | Place a reading at the pose of the time it was measured. Needed before using `long` |
| Error during flight | Not corrected until a loop closes. Combining with continuous correction, as in a particle filter, is an option |
| Kinds of rooms | Evaluated in one room only. Large rooms and long corridors give fewer cues |
| Real time | A normal step takes under 1 ms on a PC (period 33 ms). Closing a loop takes 1.5 to 3.6 s, during which the virtual clock of the simulation waits. The real craft needs this in a separate thread while it hovers (stage 3) |
