# ToF SLAM シミュレーションとダッシュボード

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このフォルダについて

StampFly の前方 ToF（光で距離を測るセンサ）と下面 ToF で、部屋の地図を作りながら自分の位置を直す（SLAM、自己位置推定と地図作成の同時実行）。飛ぶのは実機と同じ無改変の機体ファームで、SILS（Software-in-the-Loop Simulation、ファームを PC 上で動かす模擬）の中を飛ぶ。設計の理由・評価・実機への進め方は [docs/plans/tof-slam.md](../../docs/plans/tof-slam.md) に書く。

### 対象読者

自律飛行・状態推定を学ぶ人、SLAM の方式を試したい人。

## 2. 使い方

### 準備

```bash
source setup_env.sh
sf sils build --target vehicle    # 機体ファームのエミュレータを作る（最初の 1 回）
```

### 実行と表示

```bash
sf slam run                       # 1 回飛ばし、実行中の様子をブラウザに表示する
sf slam run --seed 3 --no-view    # 表示せずに記録だけ残す
sf slam view                      # 最新の記録を再生する
sf slam evaluate --seeds 12       # 乱数を変えて飛ばし、誤差を表にする
sf slam export logs/slam/apartment_n1_s1.json site/   # どの Web サーバでも配れるフォルダにする
```

| 選択肢 | 意味 |
|--------|------|
| `--room` | `rooms/` の部屋（既定 `apartment`）。YAML を足せば部屋を増やせる |
| `--noise` | SILS のセンサ雑音の段階 `off` / `n0` / `n1` / `n2`（既定 `n1`） |
| `--range` | 前方 ToF の設定。`default` = 約 1.8 m、`long` = 3 m だが読みが約 0.2 秒古い |
| `--time-limit` | 探索を打ち切って帰る時間 [s]（既定 200） |

記録は `logs/slam/` に残る（Git には入らない）。`sf slam run` と `evaluate` は macOS と Linux で動く（名前付きパイプを使うため）。`view` はどの OS でも動く。

## 3. ダッシュボードの見方

| 場所 | 内容 |
|------|------|
| 3D 表示 | 青い弧は前方 ToF の読みで、1 回の読みが弧 1 本。1 回の読みは「25 度の円すいの中のこの距離に何かがある」ことを示す。緑の柱は地図が障害物とした格子（平面の地図なので、柱は飛行した高さまで描く）、床の色は空きと分かった範囲、細い線は実際の部屋 |
| 青い円すい・円 | 前方 ToF が今見ている範囲と、読みが示す面の位置 |
| 黄色い円すい・輪 | 下面 ToF と、その直下の面 |
| 白い点の集まり | 粒子（位置の候補）。広がりが位置の不確かさを表す |
| 線の色 | 緑 = SLAM、橙 = ファームの推定のみ、灰 = 実際 |
| 「SLAM補正」ボタン | 切ると、同じ読みを補正なしの位置に置いた地図になる |
| 地図の比較 | SLAM あり・なしの 2 枚の地図。数字は今の位置のずれ |

操作: 空白キーで再生・一時停止、左右の矢印キーで 5 秒ずつ移動。3D 表示はドラッグで回せる。機体は俯瞰と真上では見やすいよう 3.2 倍に拡大している。

## 4. 構成

| ファイル | 役割 |
|----------|------|
| `sils_link.py` | エミュレータを起動し、仮想時計に同期して状態と指令をやり取りする |
| `world.py`・`rooms/` | 部屋の形。光線との交差計算と、MuJoCo のモデルへの書き出し |
| `front_tof.py` | 前方 ToF の模擬（SILS に前方 ToF が無いため） |
| `grid_slam.py` | 粒子フィルタと占有格子地図による SLAM |
| `terrain.py` | 下面 ToF の段差から、直下の物の高さを求める |
| `explorer.py` | 未知の場所へ向かう自動探索と帰還 |
| `mission.py` | 飛行 1 回の進行・記録・採点 |
| `server.py`・`dashboard/` | ダッシュボード。`sf slam` が使うローカルの Web サーバと画面 |
| `tests/` | エミュレータの要らない単体試験 |

SLAM と探索が受け取るのは、ファームの推定位置・姿勢と 2 つの ToF の読みだけである。真の位置は、前方 ToF の模擬と採点にだけ使う。

### 座標系

x = 起動時の機首、y = その右、z = 上。ヨーは上から見て時計回りが正。原点は離陸した場所の床。

### エミュレータとの接続

`simulator/sils/devices/lockstep_bridge.hpp` に書式を書いた。環境変数 `SILS_EMU_BRIDGE_OUT` と `SILS_EMU_BRIDGE_IN` を設定したときだけ有効で、設定しなければ SILS の動作は変わらない。

---

<a id="english"></a>

# ToF SLAM simulation and dashboard

## 1. Overview

### About this folder

The front ToF (a sensor that measures distance with light) and the bottom ToF of StampFly build a map of a room while correcting the craft's own position: SLAM, simultaneous localization and mapping. What flies is the unmodified vehicle firmware, inside the SILS (Software-in-the-Loop Simulation, the firmware running on a PC). Design reasons, evaluation and the way to real hardware are in [docs/plans/tof-slam.md](../../docs/plans/tof-slam.md).

### Target readers

People learning autonomous flight and state estimation, or trying SLAM methods.

## 2. Usage

### Preparation

```bash
source setup_env.sh
sf sils build --target vehicle    # build the firmware emulator (once)
```

### Run and view

```bash
sf slam run                       # fly once and watch it live in the browser
sf slam run --seed 3 --no-view    # record only
sf slam view                      # replay the newest recording
sf slam evaluate --seeds 12       # fly several seeds and tabulate the errors
sf slam export logs/slam/apartment_n1_s1.json site/   # a folder any web server can serve
```

| Option | Meaning |
|--------|---------|
| `--room` | room in `rooms/` (default `apartment`); add a YAML file to add a room |
| `--noise` | SILS sensor noise level `off` / `n0` / `n1` / `n2` (default `n1`) |
| `--range` | front ToF setting: `default` = about 1.8 m, `long` = 3 m but readings about 0.2 s old |
| `--time-limit` | exploration time before returning [s] (default 200) |

Recordings go to `logs/slam/` (not in Git). `sf slam run` and `evaluate` work on macOS and Linux (they use named pipes); `view` works on every OS.

## 3. Reading the dashboard

| Place | Content |
|-------|---------|
| 3D view | Blue arcs are front ToF readings, one arc per reading: "something is at this distance inside the 25 degree cone". Green columns are cells the map calls obstacles (the map is flat, so columns are drawn up to the height flown), the floor colour is known free space, thin lines are the real room |
| Blue cone and circle | What the front ToF sees now, and where the reading places a surface |
| Yellow cone and ring | The bottom ToF and the surface below |
| White dots | Particles (candidate positions); their spread is the position uncertainty |
| Line colours | green = SLAM, orange = firmware estimate only, grey = truth |
| "SLAM補正" button | Off: the same readings placed at the uncorrected position |
| Map comparison | Maps with and without SLAM; the numbers are the current position error |

Space plays and pauses, left and right arrows move 5 seconds, dragging turns the 3D view. The craft is drawn 3.2 times larger in the overview and top views.

## 4. Structure

| File | Role |
|------|------|
| `sils_link.py` | Starts the emulator and exchanges states and commands in step with its virtual clock |
| `world.py`, `rooms/` | Shape of the room: ray intersections and export to the MuJoCo model |
| `front_tof.py` | Simulated front ToF (the SILS has none) |
| `grid_slam.py` | SLAM with a particle filter and occupancy grid maps |
| `terrain.py` | Height of whatever is below, from steps in the bottom ToF |
| `explorer.py` | Autonomous exploration towards the unknown, and return |
| `mission.py` | Runs, records and scores one flight |
| `server.py`, `dashboard/` | The dashboard: local web server used by `sf slam`, and the page |
| `tests/` | Unit tests that need no emulator |

SLAM and exploration receive only the firmware's estimated pose and the two ToF readings. The true pose is used only to simulate the front ToF and to score.

### Coordinates

x = heading at boot, y = to its right, z = up. Yaw is positive clockwise seen from above. The origin is the floor where the craft took off.

### Link to the emulator

The format is in `simulator/sils/devices/lockstep_bridge.hpp`. It is active only when the environment variables `SILS_EMU_BRIDGE_OUT` and `SILS_EMU_BRIDGE_IN` are set; without them the SILS behaves as before.
