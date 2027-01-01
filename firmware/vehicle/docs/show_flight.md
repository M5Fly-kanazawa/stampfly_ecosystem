# 演技の飛行（軌道の追従）

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

状態: **実装済み（SILS で確認、実機では未確認）**。作成・最終更新 2027-01-01。

## 1. 概要

### このドキュメントについて

機体が演技ファイル（`.sfshow`）を読んで保存し、書かれた軌道を時刻どおりに飛ぶ機能の、動作・使い方・確認の結果を書く。演技ファイルは、時刻ごとの位置・速度・加速度（キーフレーム）を並べたバイナリのファイルである。

### 対象読者

軌道を飛ばして試す人と、この機能を直す人。

### できることと、まだできないこと

| 項目 | 状態 |
|------|------|
| ファイルの転送・検査・保存（電源を切っても残る） | 実装済み |
| 自動の離陸、軌道の追従、終点の真下への着陸 | 実装済み |
| 演技ファイルの灯りのデータ | 検査と保存だけ。LED にはまだ出さない |
| 複数の機体の時刻合わせ、親機からの開始・一時停止 | 未実装。開始は機体ごとに `show start` |
| 実機の UWB 測位での位置補正 | 実装済み、既定は無効（`docs/plans/uwb-positioning.md`）。実機では未確認。軌道の基準は離陸点のまま |

## 2. 使い方

### 準備

この機能はフラッシュの区画 `show` を使う。区画の表が変わったので、**最初の 1 回はファーム全体を書き込む**（`sf flash vehicle`）。区画が無い機体は `error no show partition - flash the whole firmware` を返す。

### 手順

```bash
sf show circle circle.sfshow --radius 1.0 --speed 0.5 --laps 2   # 試験用の円を作る
sf show upload circle.sfshow      # 機体へ送る（DISARM 中だけ）
sf show status                    # 保存したファイルと、直前の結果
sf show start                     # 離陸して飛ぶ
```

| 途中で止める操作 | 機体の動き |
|------|------|
| `sf land` | その場で着陸 |
| `sf stop` | その場で保持 |
| `sf emergency` | モータを止める（落下する） |
| 送信機のスティックを動かす | 誘導を解除し、手動の操縦に戻る。演技は再開しない |

### 機体の置き方

機体は最初のキーフレームの真下に、**機首を部屋の +X に向けて**置く。機体は開始時の自分の位置と機首の向きを、ファイルの座標に合わせる基準にする。`sf show circle` の円の中心は機体の後ろ、半径の長さだけ離れた所にある。

## 3. 動作

### 時間の流れ

```
show start           軌道の開始            軌道の終わり
   │ 離陸（0.5 m）        │                      │
   ├──── 最初の点で待つ ──┼──── 軌道を追う ──────┼── 着陸
演技時刻 0             track_start          track_end
```

| 段階 | 内容 | 進めないとき |
|------|------|--------------|
| 離陸の待ち | `show start` を受けた瞬間を演技時刻 0 とし、通常の API の離陸を要求する | 2 s 以内に ARM されなければ `takeoff_failed` |
| 待機 | 飛行中になったら、軌道の開始まで最初の点を保持する | 軌道の開始までに離陸が終わらなければ着陸（`takeoff_late`） |
| 追従 | 50 Hz で次の点を計算し、`command_target`（`mode` 3）に出す | 制御器が 0.5 s 受け取らなければ着陸（`not_followed`） |
| 終わり | 着陸を要求する。着陸中は最後の点を保持する | — |

低電圧・通信断などのフェイルセーフは通常の飛行と同じに働き、演技より優先する。

### 制御

POS_HOLD の制御をそのまま使い、目標を軌道の点に置き換える。軌道の速度を位置制御の出力に、加速度を速度制御の出力に足す（フィードフォワード）。位置の誤差だけで追う従来の `go` は、0.5 m/s で目標から最大 0.87 m 遅れた（SILS）。

### ファイルの検査

次のどれかに当たるファイルは保存の確認（`show commit`）と開始で拒否し、飛ばない: 長さ・CRC・版の不一致、演技や役の番号が不正、最初と最後のキーフレームで静止していない、灯りの時刻の順が不正、機首の向きが 0 でない、最初の点の高さが自動離陸の高さ（0.5 m）でない、どこかで高さが 1.2 m を超える（キーフレームの間も含む）。大きさの上限は 64 KB。

**高さの下限は検査しない**（仕様に規則が無いため）。途中で床に近づく軌道も受け入れるので、軌道を作る側で確かめる。

形式はドローンショーのプロジェクトの仕様（版 0.1）に従う。読み取りの定義 `components/sf_show/include/show_protocol.hpp` はその仕様から生成した写しなので、ここでは手で直さない。

## 4. ネットワーク API

UDP 8889 のテキストコマンド（`command` の後で使う）。`sf show` はこれを送る。

| コマンド | 応答 | 内容 |
|----------|------|------|
| `show begin <大きさ>` | `ok` | DISARM 中だけ。要る分のフラッシュを消去する |
| `show data <位置> <16 進>` | `ok` | 1 行 20 バイトまで。同じ行をもう一度送ってもよい |
| `show commit` | `ok show:…;role:…;crc:…;start:…;end:…;` | 保存した内容を検査する。時刻は ms |
| `show?` | 同上 | 保存したファイル |
| `show start` | `ok` | 演技を始める |
| `show result?` | `ok state:…;result:…;time:…;rms:…;max:…;` | 進行と直前の結果。誤差は m、**機体の推定位置**と軌道の水平の差 |

演技中は、機体を動かすほかのコマンドに `error show running` を返す。`land`・`stop`・`emergency` と問い合わせは使える。

## 5. SILS の結果

計画の合格条件は「0.5 m/s の円で、水平の誤差が RMS 0.2 m 以下」。誤差は機体の推定値でなく、**真の位置**と軌道の差で測った。条件は半径 1 m、2 周、センサのノイズ n2、乱数のシード 9 個。

| 位置の補正 | RMS の範囲 | 最大の誤差 | 判定 |
|------------|-----------|-----------|------|
| UWB あり | 0.068〜0.107 m | 0.226 m | 9 本とも合格 |
| UWB なし（オプティカルフローだけ） | 0.079〜0.203 m | — | 8 本は合格、1 本は 0.203 m で不合格 |

UWB なしで不合格になった 1 本は、離陸中に推定位置が約 0.19 m ずれ、そのずれが演技の間残った。推定位置に対する誤差は 0.05〜0.07 m だった。つまり残る誤差は追従でなく位置の推定による。

10 機の隊形の例から 1 機ずつ飛ばした 10 本（UWB あり）は、すべて最後まで飛んで着陸した。RMS は 0.082〜0.122 m、最大の誤差は 0.19〜0.35 m。

| 再確認試験のシナリオ | 確かめること |
|----------|------|
| `show_circle` | 転送から着陸まで、円の誤差、演技中のコマンドの拒否 |
| `show_interrupt` | `stop` とスティックで演技が終わり、再開しない |

ホスト試験は `firmware/vehicle/tests/test_show_flight.cpp`。

## 6. 実機で確かめる手順

実機では何も確かめていない。次の順で進める。広さは、軌道の外側に 1 m 以上の余裕をとる（半径 1 m の円なら 4 × 4 m 以上）。送信機を持つ人が付き、いつでもスティックで手動の操縦に切り替えられるようにする。

| # | 操作 | 合格 |
|---|------|------|
| 1 | `sf flash vehicle` の後、`sf show upload` を 3 回 | 3 回とも `Stored`。電源を入れ直しても `sf show status` が同じ CRC を表示する |
| 2 | 通常の `sf takeoff`・`sf land` | 以前と同じに飛ぶ |
| 3 | 半径 0.5 m、0.2 m/s、1 周 | 終わりまで飛び、`result:completed` |
| 4 | 3 の途中で `sf stop` と、スティックでの解除 | その場で保持し、演技が再開しない |
| 5 | 半径 1 m、0.5 m/s、2 周を 3 回 | 下の測り方で RMS 0.2 m 以下 |

**誤差の測り方**: `sf show status` の誤差は機体の推定位置で計算するので、推定のずれは現れない。床に円を描いて真上か側面から撮影するか、UWB の測位の記録（`uwb_measurement`）と照らす。UWB による補正を有効にしない機体では、5 章の「UWB なし」に近い結果になると見込む。

---

<a id="english"></a>

# Show Flight (Following a Track)

Status: **implemented (checked in the SILS, not on the real craft)**. Created and last updated 2027-01-01.

## 1. Overview

### About This Document

How the vehicle reads and stores a show file (`.sfshow`) and flies its track on time: behaviour, use and results. A show file is a binary list of keyframes: position, velocity and acceleration at a time.

### Target Audience

People who fly a track, and people who change this function.

### What Works and What Does Not Yet

| Item | State |
|------|-------|
| Upload, check and storage of a file (kept without power) | implemented |
| Automatic takeoff, track following, landing below the end | implemented |
| Light events of the file | checked and stored only; not shown on the LED |
| Common time of several craft, start and pause from a conductor | not implemented; each craft starts on `show start` |
| Position correction by UWB on the real craft | implemented, off by default (`docs/plans/uwb-positioning.md`); not verified on hardware. Tracks still start from the takeoff point |

## 2. Use

### Preparation

The function uses the flash partition `show`. The partition table changed, so **flash the whole firmware once** (`sf flash vehicle`). Without the partition the craft answers `error no show partition - flash the whole firmware`.

### Steps

```bash
sf show circle circle.sfshow --radius 1.0 --speed 0.5 --laps 2   # make a test circle
sf show upload circle.sfshow      # send it (disarmed only)
sf show status                    # the stored file and the last result
sf show start                     # take off and fly
```

| To end it early | The craft |
|------|------|
| `sf land` | lands where it is |
| `sf stop` | holds where it is |
| `sf emergency` | stops the motors (it falls) |
| move a stick of the transmitter | leaves guidance for manual flight; the show never takes it back |

### Placing the Craft

Put the craft below the first keyframe with **its nose along room +X**. Its position and heading at the start tie the file's coordinates to the room. The centre of the circle made by `sf show circle` is one radius behind the craft.

## 3. Behaviour

### Sequence

| Phase | Content | Otherwise |
|-------|---------|-----------|
| Takeoff | show time 0 is the moment `show start` is received; the normal API takeoff is requested | not armed within 2 s: `takeoff_failed` |
| Wait | once flying, hold the first point until the track starts | not flying when the track starts: land (`takeoff_late`) |
| Follow | compute the next point at 50 Hz and publish it on `command_target` (`mode` 3) | not taken up by the controller for 0.5 s: land (`not_followed`) |
| End | request the landing, holding the last point | — |

The failsafes (battery, lost link and so on) act as in any flight and come before the show.

### Control

POS_HOLD is used as it is, with the setpoint placed on the track. The track's velocity is added to the output of the position loop and its acceleration to the output of the velocity loop (feedforward). The older `go`, driven by the position error alone, lagged by up to 0.87 m at 0.5 m/s (SILS).

### File Check

A file is refused at `show commit` and at the start, and never flown, when: length, CRC or version do not match; the show or role number is invalid; it does not rest at its first and last keyframe; the light events are out of order; the nose direction is not 0; the first point is not at the auto-takeoff height (0.5 m); or the track exceeds 1.2 m anywhere (also between keyframes). The limit is 64 KB.

**No lower height limit is checked** (the specification has no such rule): a track that goes near the floor is accepted, so whoever makes the track must check it.

The format follows the specification of the drone show project (version 0.1). `components/sf_show/include/show_protocol.hpp` is a copy generated from it and is not edited here.

## 4. Network API

Text commands on UDP 8889 (after `command`), sent by `sf show`.

| Command | Reply | Content |
|---------|-------|---------|
| `show begin <size>` | `ok` | disarmed only; erases the flash it needs |
| `show data <offset> <hex>` | `ok` | up to 20 bytes per line; a line may be sent again |
| `show commit` | `ok show:…;role:…;crc:…;start:…;end:…;` | checks what was stored; times in ms |
| `show?` | same | the stored file |
| `show start` | `ok` | starts the show |
| `show result?` | `ok state:…;result:…;time:…;rms:…;max:…;` | progress and last result; horizontal error [m] of the **estimated** position |

During a show every other command that moves the craft gets `error show running`. `land`, `stop`, `emergency` and the queries work.

## 5. SILS Results

The pass condition of the plan is a horizontal error of at most 0.2 m RMS on a circle at 0.5 m/s. The error is that of the **true position**, not of the estimate. Radius 1 m, two laps, sensor noise n2, nine random seeds.

| Position correction | RMS | Largest error | Result |
|---------------------|-----|---------------|--------|
| with UWB | 0.068-0.107 m | 0.226 m | all nine pass |
| without UWB (optical flow only) | 0.079-0.203 m | — | eight pass, one misses with 0.203 m |

In the one that missed, the estimated position drifted by about 0.19 m during the takeoff and the offset stayed for the whole show; the error against the estimate was 0.05-0.07 m. What remains comes from the position estimate, not from the following.

Ten runs, each flying one craft of a ten-craft formation example alone (with UWB), all completed and landed: RMS 0.082-0.122 m, largest error 0.19-0.35 m.

| Regression scenario | Checks |
|----------|------|
| `show_circle` | upload to landing, error on the circle, commands refused during the show |
| `show_interrupt` | `stop` and a stick end the show, which never takes the craft back |

Host tests: `firmware/vehicle/tests/test_show_flight.cpp`.

## 6. Checking on the Real Craft

Nothing has been checked on the real craft. Go in this order, with at least 1 m of free space around the track (4 x 4 m for the 1 m circle) and a person at the transmitter ready to take over with a stick.

| # | Action | Pass |
|---|--------|------|
| 1 | `sf flash vehicle`, then `sf show upload` three times | `Stored` each time; `sf show status` shows the same CRC after a power cycle |
| 2 | ordinary `sf takeoff` and `sf land` | flies as before |
| 3 | radius 0.5 m, 0.2 m/s, one lap | flies to the end, `result:completed` |
| 4 | `sf stop`, and a stick, in the middle of 3 | holds where it is; the show does not resume |
| 5 | radius 1 m, 0.5 m/s, two laps, three times | RMS at most 0.2 m, measured as below |

**Measuring the error:** `sf show status` uses the craft's estimated position, so a drift of the estimate does not appear. Draw the circle on the floor and film it, or compare with the recorded UWB positions (`uwb_measurement`). On a craft without the UWB correction switched on, expect results near "without UWB" in chapter 5.
