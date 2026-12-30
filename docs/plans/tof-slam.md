# 前方・下面 ToF による SLAM の計画

状態: **実装中**（段階 1 = シミュレーションは実装済み。実機では未確認）。作成 2026-12-29、最終更新 2026-12-30。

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
| 飛行中の追跡 | 3 秒ごとに、直近 6 秒の読みを、その直前の 20〜40 秒で描いた小さな地図と比べ、分かる向きだけ今の位置を直す | ループを閉じるまでのずれの増え方を抑える。帰り道で壁に当たりにくくなる |
| 場所の照合 | その場で 1 回転し、1.6 m 以内で 25 秒以上前に 1 回転していれば、30 秒前までの全ての読みで描いた地図と比べる。位置 ±1.0 m、向き ±20° をずらして最もよく合う所を探す | 1 回の読みは曖昧だが、1 回転分（約 200 回の読み）と近づくときの読みがそろえば場所の形が分かる |
| 閉じる条件 | 一致の度合いが 0.6 以上で、最もよく合う所の近く（25 cm 以内）に確率の 93 % 以上が集まるときだけ閉じる | 誤って閉じると地図が壊れるので、別の所でも同じくらい合うときは閉じない |
| 地図 | 5 cm 格子の占有格子地図。ループを閉じるたびに全ての読みから描き直す | 直した経路と地図が食い違わない |
| 下にある物の高さ | 下面 ToF の跳び（7 cm 以上）を段差として足し合わせる | ファームは直下の面からの高さを保つので、読みの値だけでは机が分からない |
| 探索 | 分かっている空きと未知の境目のうち、近くて大きい所へ順に向かう。新しい場所では 1 回転する。50 秒以上ループを閉じておらず、寄り道が 1.5 m 以内なら、前に来た場所でも 1 回転する。着陸の前にも離陸地点で 1 回転する | 部屋の形を前もって知らなくてよい。ずれが大きくなる前に照合の機会を作る。帰る電池電圧は、離陸地点までの道のりが長いほど高くする |
| 指令 | Tello 風の `rc` コマンド | 実機も同じコマンドを受け付ける |

最初の版は粒子フィルタ（位置の候補を多数持つ方式）だった。粒子フィルタは飛行中のずれを絶えず少しずつ直せるが、溜まったずれをはっきりした 1 回の修正として見つけることも、過去の地図を直すこともしない。同じ 4 回の飛行記録で比べると、飛行中のずれの二乗平均は粒子フィルタ 0.162 m、置き換えた当時のポーズグラフ（飛行中の追跡なし）0.220 m、帰着時は 0.083 m と 0.076 m、閉じた後の経路全体は 0.164 m だった。経路と地図をまとめて直せることを優先して置き換えた。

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

`sf slam evaluate --all-rooms --seeds 8`。10 種類の部屋と建物を、乱数を変えて 8 回ずつ、計 80 回飛ばした。雑音は `n1`、1 回の飛行は約 3 分・約 40 m で、電池電圧の低下で探索を終える。方式としきい値の調整には乱数 1〜6 の飛行を使った。乱数 7・8 は使っていない。

### 結果

位置のずれ（真の位置との差）の 8 回の平均。経路全体は二乗平均で、SLAM は着陸後の、全てのループで直した経路のもの。壁に触れて落ちた飛行は、落ちた時点の値を「終わり」に入れた。

| 部屋 | 帰着した回数 | 経路全体、ファームの推定のみ | 経路全体、SLAM | 終わり、ファームの推定のみ | 終わり、SLAM | 地図にした床 | ループを閉じた飛行 |
|------|------|------|------|------|------|------|------|
| 2 部屋と通路の住居 | 8 | 0.36 m | 0.20 m | 0.63 m | 0.18 m | 87 % | 7 |
| 廊下でつながる 5 部屋 | 8 | 0.32 m | 0.18 m | 0.43 m | 0.25 m | 70 % | 8 |
| 机の並ぶオフィス | 6 | 0.30 m | 0.18 m | 0.56 m | 0.30 m | 67 % | 6 |
| 棚の並ぶ倉庫 | 7 | 0.27 m | 0.22 m | 0.53 m | 0.33 m | 78 % | 5 |
| 一周できる回廊 | 5 | 0.36 m | 0.26 m | 0.56 m | 0.33 m | 87 % | 5 |
| ダンジョン | 6 | 0.30 m | 0.17 m | 0.48 m | 0.24 m | 80 % | 6 |
| 迷路 | 6 | 0.31 m | 0.23 m | 0.52 m | 0.28 m | 75 % | 4 |
| 長い廊下（苦手） | 6 | 0.27 m | 0.24 m | 0.62 m | 0.47 m | 91 % | 3 |
| 円形の部屋（苦手） | 8 | 0.23 m | 0.24 m | 0.38 m | 0.32 m | 93 % | 0 |
| 広い何もない部屋（苦手） | 8 | 0.39 m | 0.30 m | 0.78 m | 0.60 m | 48 % | 4 |
| 全体（80 回） | 68 | 0.31 m | 0.22 m | 0.55 m | 0.33 m | 78 % | 48 |

| 区分 | 飛行 | 終わり、ファームの推定のみ | 終わり、SLAM |
|------|------|------|------|
| ループを閉じた飛行 | 48 | 0.45 m | 0.13 m |
| ループを閉じなかった飛行 | 32 | 0.70 m | 0.63 m |
| 調整に使っていない乱数 7・8 | 20 | 0.62 m | 0.32 m |

### 読み取れること

- **効くのはループを閉じたときである。** 閉じた 59 回のうち、直後のずれが 2 cm より大きく増えたのは 3 回（最大 15 cm）だった。誤った場所と取り違えた例はない
- **80 回中 12 回は、帰り道で壁に触れて落ちた。** 12 回中 10 回はループを一度も閉じていない。地図と実際の位置がずれたまま、自分の地図の上で経路を引くためである。5 回は乱数 6 で、ジャイロの偏りにより 3 分で機首の向きが約 17° ずれる条件だった
- **長い廊下**は、進んだ距離の手がかりが両端にしかない。8 回中 3 回しかループを閉じなかった
- **円形の部屋**は、どの向きでも壁の見え方が同じなので、1 回もループを閉じなかった。経路全体のずれは SLAM でわずかに増えた。部屋が小さく一目で見渡せるため、床の 93 % は地図になる
- **広い何もない部屋**は、中央で前方 ToF（約 1.8 m まで）が何も測れない。3 分では床の約半分しか見られず、壁沿いを飛ぶ間だけ手がかりがある
- 床の残りは、電池が尽きる前に行けなかった場所と、部屋の隅である。円すいの幅が 25 度あり、隅の奥より手前の壁を先に測るため、隅は丸く写る

ジャイロの偏りを飛行中の照合から推定して打ち消す方法も試したが、8 回の飛行記録で効果がなかったので入れていない。小さな地図も同じ速さで回っていくため、比べても偏りがほとんど見えない。

## 4. 残る課題

| 項目 | 内容 |
|------|------|
| 実機の前方 ToF との照合 | 雑音・欠測・1.8 m 付近の有効な読みの割合を実測の値に置き換える（段階 2） |
| 読みの遅れの補正 | 測った時刻の位置に読みを合わせる。`long` の設定を使う前に要る |
| 帰り道の安全 | 80 回中 12 回、壁に触れて落ちた。前方 ToF の読みが地図と食い違うときに止まって見回す、帰る前に早めにループを閉じる、などが考えられる |
| 機首の向きのずれ | ジャイロの偏りで大きくずれる場合がある。離陸前の静止中の校正や、廊下の壁の向きを基準に使う方法が考えられる |
| 苦手な部屋 | 円形の部屋・長い廊下・広い何もない部屋では、前方 ToF だけでは位置が決まらない。床の模様や目印など、別の手がかりが要る |
| 実時間性 | 普段の計算は 1 回あたり中央値 0.5 ms、最大 29 ms（周期 33 ms、PC）。ループを閉じる計算は 1.2〜3.7 秒かかり、模擬ではその間、仮想時計が待つ。実機では別スレッドで計算し、その間はその場で待つ必要がある（段階 3） |

---

<a id="english"></a>

# Plan: SLAM with the front and bottom ToF

Status: **in progress** (stage 1 = simulation is implemented; not confirmed on real hardware). Created 2026-12-29, last updated 2026-12-30.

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
| Tracking in flight | Every 3 s the last 6 s of readings are compared with a small map of the 20 to 40 s before them, and the present position is corrected in the directions they determine | Slows the drift until a loop closes, so the craft is less likely to touch a wall on the way home |
| Comparing places | The craft makes a full turn; if it turned within 1.6 m at least 25 s ago, the turn is compared with the map of all readings up to 30 s before, trying offsets of ±1.0 m and ±20° | One reading is ambiguous, but a full turn (about 200 readings) and the approach show the shape of a place |
| When to close | Only when the match score is at least 0.6 and at least 93 % of the probability lies within 25 cm of the best position | A wrong closure ruins the map, so none is made when another position fits as well |
| Map | Occupancy grid of 5 cm cells, redrawn from all readings at every closure | Path and map never disagree |
| Height of what is below | Jumps of the bottom ToF (7 cm or more) are added up as steps | The firmware holds the height above the surface, so the reading alone does not show a table |
| Exploration | Goes to near and large edges between known free space and the unknown, with a full turn at each new place. If no loop was closed for 50 s and the detour is within 1.5 m, it also turns at a known place; and once more at the take-off point before landing. The longer the way back, the higher the battery voltage at which it returns | The shape of the room need not be known, and comparisons happen before the drift grows large |
| Commands | Tello-style `rc` | The real craft accepts the same commands |

The first version was a particle filter (many candidate positions). It corrects drift a little all the time, but neither finds the accumulated drift as one clear correction nor repairs the past map. On the same four recorded flights the RMS error during flight was 0.162 m with the particle filter and 0.220 m with the pose graph of that time (without tracking in flight); at return 0.083 m and 0.076 m; and 0.164 m for the whole path after closing. It was replaced because path and map are corrected together.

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

`sf slam evaluate --all-rooms --seeds 8`: ten kinds of rooms and buildings, eight seeds each, 80 flights. Noise `n1`, about 3 minutes and 40 m per flight, exploration ended by low battery voltage. Seeds 1 to 6 were used to tune the method and its thresholds; 7 and 8 were not.

### Results

Position error (distance from the true position), mean of 8 flights. Whole-path values are RMS; for SLAM it is the path after landing, corrected by every loop. For flights that touched a wall and fell, "end" is the moment of the fall.

| Room | Returned | Whole path, firmware only | Whole path, SLAM | End, firmware only | End, SLAM | Floor mapped | Flights that closed a loop |
|------|------|------|------|------|------|------|------|
| Apartment | 8 | 0.36 m | 0.20 m | 0.63 m | 0.18 m | 87 % | 7 |
| Five rooms along a corridor | 8 | 0.32 m | 0.18 m | 0.43 m | 0.25 m | 70 % | 8 |
| Office | 6 | 0.30 m | 0.18 m | 0.56 m | 0.30 m | 67 % | 6 |
| Warehouse | 7 | 0.27 m | 0.22 m | 0.53 m | 0.33 m | 78 % | 5 |
| Ring corridor | 5 | 0.36 m | 0.26 m | 0.56 m | 0.33 m | 87 % | 5 |
| Dungeon | 6 | 0.30 m | 0.17 m | 0.48 m | 0.24 m | 80 % | 6 |
| Maze | 6 | 0.31 m | 0.23 m | 0.52 m | 0.28 m | 75 % | 4 |
| Long corridor (hard) | 6 | 0.27 m | 0.24 m | 0.62 m | 0.47 m | 91 % | 3 |
| Round room (hard) | 8 | 0.23 m | 0.24 m | 0.38 m | 0.32 m | 93 % | 0 |
| Empty hall (hard) | 8 | 0.39 m | 0.30 m | 0.78 m | 0.60 m | 48 % | 4 |
| All (80 flights) | 68 | 0.31 m | 0.22 m | 0.55 m | 0.33 m | 78 % | 48 |

| Group | Flights | End, firmware only | End, SLAM |
|------|------|------|------|
| Closed a loop | 48 | 0.45 m | 0.13 m |
| Closed none | 32 | 0.70 m | 0.63 m |
| Seeds 7 and 8, not used for tuning | 20 | 0.62 m | 0.32 m |

### What this shows

- **The gain comes from closing loops.** Of 59 closures, 3 raised the error by more than 2 cm (15 cm at most). No place was taken for another
- **12 of 80 flights touched a wall on the way home and fell.** 10 of them had closed no loop: the path home is planned on the craft's own map, which no longer matched the true position. Five were seed 6, where a gyro bias turns the heading by about 17° in 3 minutes
- **Long corridor**: only its ends tell the distance along it. A loop was closed in 3 of 8 flights
- **Round room**: the wall looks the same in every direction, so no loop was ever closed, and the whole-path error is slightly larger with SLAM. The room is small enough to see at a glance, so 93 % of the floor is mapped
- **Empty hall**: in the middle the front ToF (about 1.8 m) measures nothing. Three minutes show about half of the floor, and there are cues only while flying along a wall
- The rest of the floor is what the battery did not allow to reach, and corners: the 25 degree cone meets the nearer wall before the end of a corner, so corners come out round

Estimating the gyro bias from the comparisons in flight was also tried and left out: it did not help on eight recorded flights. The small map turns at the same rate, so comparing with it hardly shows the bias.

## 4. Open issues

| Item | Content |
|------|---------|
| Comparison with the real front ToF | Replace noise, lost samples and the share of valid readings near 1.8 m with measurements (stage 2) |
| Compensating the reading delay | Place a reading at the pose of the time it was measured. Needed before using `long` |
| Safety on the way home | 12 of 80 flights touched a wall and fell. Options: stop and look around when the front ToF disagrees with the map, or close a loop earlier before returning |
| Heading drift | A gyro bias can make it large. Options: calibration at rest before take-off, or using the direction of corridor walls as a reference |
| Hard rooms | In a round room, a long corridor or a large empty room the front ToF alone does not determine the position. Another cue is needed, such as floor texture or markers |
| Real time | A normal step takes 0.5 ms (median) and 29 ms at most on a PC (period 33 ms). Closing a loop takes 1.2 to 3.7 s, during which the virtual clock of the simulation waits. The real craft needs this in a separate thread while it hovers (stage 3) |
