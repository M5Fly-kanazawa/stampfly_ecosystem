# ToF SLAM シミュレーションとダッシュボード

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../../docs/setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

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
sf slam rooms                     # 部屋の一覧
sf slam run --room dungeon        # 1 回飛ばし、実行中の様子をブラウザに表示する
sf slam run --seed 3 --no-view    # 表示せずに記録だけ残す
sf slam view                      # 部屋ごとに最新の記録を再生する。画面の上のボタンで部屋を選ぶ
sf slam evaluate --all-rooms --seeds 3   # 全ての部屋を乱数を変えて飛ばし、誤差を表にする
sf slam export logs/slam/*_s1.json site/ # どの Web サーバでも配れるフォルダにする
```

| 選択肢 | 意味 |
|--------|------|
| `--room` | `rooms/` の部屋（既定 `apartment`）。下の「部屋と建物」を参照 |
| `--noise` | SILS のセンサ雑音の段階 `off` / `n0` / `n1` / `n2`（既定 `n1`） |
| `--range` | 前方 ToF の設定。`default` = 約 1.8 m、`long` = 3 m だが読みが約 0.2 秒古い |
| `--time-limit` | 探索を打ち切って帰る時間 [s]（既定 240。普通は先に電池電圧の低下で帰る） |

記録は `logs/slam/` に残る（Git には入らない）。`sf slam run` と `evaluate` は macOS と Linux で動く（名前付きパイプを使うため）。`view` はどの OS でも動く。

### 部屋と建物

| 区分 | `--room` | 内容 |
|------|----------|------|
| 標準の建物 | `apartment` | 2 部屋と通路の住居。家具あり |
| | `corridor_rooms` | 廊下でつながる 5 部屋 |
| | `office` | 同じ形の机の島が並ぶオフィス |
| | `warehouse` | 棚の並ぶ倉庫 |
| 入り組んだ建物 | `ring_corridor` | 一周できる回廊 |
| | `dungeon` | 小部屋と曲がった通路のダンジョン |
| | `maze` | 迷路 |
| StampFly が苦手な部屋 | `long_corridor` | まっすぐな長い廊下。進んだ距離の手がかりがない |
| | `round_room` | 円形の部屋。向きの手がかりがない |
| | `empty_hall` | 8 × 8 m の何もない部屋。中央では前方 ToF が何も測れない |

部屋を足すには `rooms/` に YAML を置く。壁は線分（`walls: [[x1, y1, x2, y2], ...]`）、家具は箱（`boxes`）、ダンジョンのような形は文字の地図（`plan: |`、`#` が壁、`S` が離陸地点、上の行が奥）で書ける。今ある 10 個が例になる。

## 3. ダッシュボードの見方

画面の上の「部屋」ボタンを押すと、記録のある部屋が間取りと経路の図で並び、選ぶとその飛行に切り替わる。

| 場所 | 内容 |
|------|------|
| 3D 表示 | 青い弧は前方 ToF の読みで、1 回の読みが弧 1 本。1 回の読みは「25 度の円すいの中のこの距離に何かがある」ことを示す。緑の柱は地図が障害物とした格子（平面の地図なので、柱は飛行した高さまで描く）、床の色は空きと分かった範囲、細い線は実際の部屋 |
| 青い円すい・円 | 前方 ToF が今見ている範囲と、読みが示す面の位置 |
| 黄色い円すい・輪 | 下面 ToF と、その直下の面 |
| 緑の線の上の点 | 経路の節点（1 秒に 1 つ）。ループを閉じるとき、SLAM はこの点を動かす |
| 線の色 | 緑 = SLAM、橙 = ファームの推定のみ、灰 = 実際 |
| 「SLAM補正」ボタン | 切ると、同じ読みを補正なしの位置に置いた地図になる |
| 地図の比較 | SLAM あり・なしの 2 枚の地図。数字は今の位置のずれ |

### ループを閉じるところ

前に来た場所だと分かると、それまでの経路と地図をまとめて引き直す（ループクローズ）。再生がその時刻に来ると飛行の時計が止まり、真上からの視点で次の順に見せる。

| 段階 | 表示 |
|------|------|
| 前に来た場所だと分かった | 直す前の地図と経路が桃色。桃色の輪が思っていた位置、緑の輪が照合で分かった位置 |
| 経路と地図を引き直し中 | 経路と読みの弧が、直した位置まで動く |
| ループを閉じた | 引き直した地図が緑、直す前の地図が薄い桃色。位置と向きの修正量、真の位置からのずれの前後 |

再生位置の棒の桃色の印がループを閉じた時刻である。「次のループへ」を押すと、その少し前から再生する。

### スマートフォンでの表示

画面の幅・高さと、指で操作する画面かどうかを見て、配置を自動で切り替える（`dashboard/style.css` のメディアクエリ）。スマートフォンでは全体が 1 画面に収まり、3D 表示は出したまま、下の計器を「地図・ToF・ずれ・機体・判断」のボタンで切り替える。横向きでは計器が右に並ぶ。3D 表示の「表示」ボタンで、凡例と重ねる物の切り替えが出る。1 本指で回し、2 本指で拡大する。

操作: 空白キーで再生・一時停止、左右の矢印キーで 5 秒ずつ移動。3D 表示はドラッグで回せる。機体は俯瞰と真上では見やすいよう 3.2 倍に拡大している。

## 4. 構成

| ファイル | 役割 |
|----------|------|
| `sils_link.py` | エミュレータを起動し、仮想時計に同期して状態と指令をやり取りする |
| `world.py`・`rooms/` | 部屋の形。光線との交差計算と、MuJoCo のモデルへの書き出し |
| `front_tof.py` | 前方 ToF の模擬（SILS に前方 ToF が無いため） |
| `grid_map.py` | 前方 ToF の読みから描く占有格子地図 |
| `loop_slam.py` | SLAM。飛行中は直近の地図と比べて小さなずれを直し、前に来た場所を見分けるとループを閉じて経路と地図を引き直す |
| `terrain.py` | 下面 ToF の段差から、直下の物の高さを求める |
| `explorer.py` | 未知の場所へ向かう自動探索、前に来た場所での見比べ、帰還 |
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

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../../docs/setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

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
sf slam rooms                     # list the rooms
sf slam run --room dungeon        # fly once and watch it live in the browser
sf slam run --seed 3 --no-view    # record only
sf slam view                      # replay the newest recording of each room; pick one at the top of the page
sf slam evaluate --all-rooms --seeds 3   # fly every room with several seeds and tabulate the errors
sf slam export logs/slam/*_s1.json site/ # a folder any web server can serve
```

| Option | Meaning |
|--------|---------|
| `--room` | room in `rooms/` (default `apartment`), see "Rooms and buildings" below |
| `--noise` | SILS sensor noise level `off` / `n0` / `n1` / `n2` (default `n1`) |
| `--range` | front ToF setting: `default` = about 1.8 m, `long` = 3 m but readings about 0.2 s old |
| `--time-limit` | exploration time before returning [s] (default 240; low battery voltage usually comes first) |

Recordings go to `logs/slam/` (not in Git). `sf slam run` and `evaluate` work on macOS and Linux (they use named pipes); `view` works on every OS.

### Rooms and buildings

| Group | `--room` | Content |
|-------|----------|---------|
| Standard | `apartment` | Two rooms and a passage, with furniture |
| | `corridor_rooms` | Five rooms along a corridor |
| | `office` | Office with desks of the same shape |
| | `warehouse` | Warehouse with rows of shelves |
| Complex | `ring_corridor` | A corridor that goes round |
| | `dungeon` | Small chambers and bent passages |
| | `maze` | Maze |
| Hard for StampFly | `long_corridor` | Long straight corridor: nothing shows the distance along it |
| | `round_room` | Round room: nothing shows the heading |
| | `empty_hall` | Empty room of 8 × 8 m: in the middle the front ToF measures nothing |

To add a room, put a YAML file in `rooms/`. Walls are segments (`walls: [[x1, y1, x2, y2], ...]`), furniture is boxes (`boxes`), and shapes such as a dungeon can be drawn with letters (`plan: |`, `#` = wall, `S` = take-off point, top line = far end). The ten rooms are examples.

## 3. Reading the dashboard

The "部屋" (room) button at the top shows the recorded rooms as floor plans with the path flown; choosing one switches to that flight.

| Place | Content |
|-------|---------|
| 3D view | Blue arcs are front ToF readings, one arc per reading: "something is at this distance inside the 25 degree cone". Green columns are cells the map calls obstacles (the map is flat, so columns are drawn up to the height flown), the floor colour is known free space, thin lines are the real room |
| Blue cone and circle | What the front ToF sees now, and where the reading places a surface |
| Yellow cone and ring | The bottom ToF and the surface below |
| Dots on the green line | Nodes of the path, one a second: what SLAM moves when it closes a loop |
| Line colours | green = SLAM, orange = firmware estimate only, grey = truth |
| "SLAM補正" button | Off: the same readings placed at the uncorrected position |
| Map comparison | Maps with and without SLAM; the numbers are the current position error |

### Closing a loop

When the craft recognises a place it has been to, the whole path and map are laid out again (loop closure). When playback reaches that moment the flight clock stops and the view from above shows three steps.

| Step | What is shown |
|------|---------------|
| 前に来た場所だと分かった (place recognised) | Map and path before the correction in pink. Pink ring: where the craft believed it was; green ring: where the comparison places it |
| 経路と地図を引き直し中 (laying out again) | Path and reading arcs move to the corrected position |
| ループを閉じた (loop closed) | New map in green, old one in faint pink, with the correction in position and heading and the error from the truth before and after |

Pink marks on the seek bar are the closures; the button "次のループへ" plays from just before the next one.

### On a phone

The layout follows the width, the height and whether the screen is used with a finger (media queries in `dashboard/style.css`). On a phone everything fits one screen: the 3D view stays, and buttons choose the instruments below it (map, ToF, error, craft, decisions). Held sideways, the instruments are at the right. The "表示" button in the 3D view shows the legend and the layers. One finger turns the view, two fingers zoom.

Space plays and pauses, left and right arrows move 5 seconds, dragging turns the 3D view. The craft is drawn 3.2 times larger in the overview and top views.

## 4. Structure

| File | Role |
|------|------|
| `sils_link.py` | Starts the emulator and exchanges states and commands in step with its virtual clock |
| `world.py`, `rooms/` | Shape of the room: ray intersections and export to the MuJoCo model |
| `front_tof.py` | Simulated front ToF (the SILS has none) |
| `grid_map.py` | Occupancy grid map drawn from front ToF readings |
| `loop_slam.py` | SLAM: corrects small errors against the latest map during flight, recognises earlier places, closes loops and lays path and map out again |
| `terrain.py` | Height of whatever is below, from steps in the bottom ToF |
| `explorer.py` | Autonomous exploration towards the unknown, comparing turns at known places, and return |
| `mission.py` | Runs, records and scores one flight |
| `server.py`, `dashboard/` | The dashboard: local web server used by `sf slam`, and the page |
| `tests/` | Unit tests that need no emulator |

SLAM and exploration receive only the firmware's estimated pose and the two ToF readings. The true pose is used only to simulate the front ToF and to score.

### Coordinates

x = heading at boot, y = to its right, z = up. Yaw is positive clockwise seen from above. The origin is the floor where the craft took off.

### Link to the emulator

The format is in `simulator/sils/devices/lockstep_bridge.hpp`. It is active only when the environment variables `SILS_EMU_BRIDGE_OUT` and `SILS_EMU_BRIDGE_IN` are set; without them the SILS behaves as before.
