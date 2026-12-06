# 最初の 1 周: 飛ばす → 記録を取る → AI と解析する → 値を変えてもう一度

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. この文書でできること

飛行の記録（ログ）を AI（Claude Code などのコーディング支援。リポジトリ内のファイルを読み、`sf` コマンドや Python を実行できる）と一緒に調べ、制御パラメータを変えて飛ばし直すまでの 1 周を、順に示します。

```
書き込む → 飛ばす → 記録（ログ）を取り出す → AI と解析する → 値を設定する → もう一度飛ばして同じ命令で比べる
```

**道具が実際にすること、しないこと**

- `sf log analyze` は、ジャイロ・姿勢・位置のばらつき、周波数ごとの強さ（PSD）、時間区間ごとの値を出力します。「次に試す値」は出力しません（「Tuning observations」の欄は、所見が無ければ `none`）。
- `analysis/scripts/poshold_analysis.py` は、位置の制御（POS_HOLD）の記録 1 本から、目標の位置からのずれ、速度のばらつき、傾き指令の飽和率などの指標を出力します。
- `analysis/scripts/poshold_loop_design.py` は記録を読みません。位置の制御の二重のループ（カスケード制御。外側のループ: 位置 PI、内側のループ: 速度 PID）を、ファームウェアと同じ式でシミュレーションし、候補ゲインごとの揺れの角周波数 ω・育つ速さ σ・減衰比 ζ を表にします。使うには、ファイル内の定数（現在のゲイン `CURRENT`、観測した揺れ `OBS_OMEGA`・`OBS_SIGMA`）を自分の機体の値に書き換える必要があります（[`analysis/scripts/README.md`](../../analysis/scripts/README.md)）。
- したがって「AI に記録を渡せば次の値が自動で出る」道具はありません。AI は、上の出力を読み、定数を書き換えてシミュレーションを実行し、結果の数値を根拠に候補を示す役を担います。最後に値を決めて飛ばすのは人です。

## 2. 必要なもの

| 項目 | 内容 |
|------|------|
| 機体 | StampFly（M5Stamp S3 搭載）。購入先・型番は、確かめた情報を載せられる状態にないため空欄（[`next_step.md`](../next_step.md) 1 章も参照） |
| 送信機 | M5Stack AtomS3 + Atom JoyStick（[`next_step.md`](../next_step.md) 1 章） |
| PC | macOS / Windows / Ubuntu。このリポジトリを導入済みで、AI（Claude Code など）が使えること |
| そのほか | USB-C ケーブル（書き込み・初回の設定用）、1S の LiPo バッテリー、飛行エリア 2 m × 2 m 以上（[安全ガイド](safety.md)） |

## 3. 書き込む

[README の「インストール」](../../README.md)と「実際に飛ばしてみよう」に従います。

```bash
source setup_env.sh
sf doctor
sf build vehicle
sf flash vehicle
```

## 4. 飛ばす

送信機のペアリングと操縦は [README](../../README.md)、[操縦方法](../next_step.md#5-飛行方法)、[送信機の使い方](controller.md)、[安全ガイド](safety.md) を参照します。位置を保持するモードは POS_HOLD です。

## 5. 記録を取り出す

### 5.1 初回だけ: 機体の WiFi を出す設定

出荷時の設定（`wifi.mode` = 0）ではテレメトリ（記録の送信）が無効です。機体を USB でつなぎ、`sf monitor` の `stampfly>` に次を入力します。

```
param set wifi.mode 1
param save
reboot
```

`wifi.mode` は起動時にだけ読まれます。`param save` で保存されるので、2 回目以降は不要です。再起動後、機体は WiFi `StampFly-XXYY`（XXYY は機体ラベルの MAC 下 4 桁）を出します。パスワードの既定は `stampfly`、機体の IP は `192.168.10.1` です（根拠: `firmware/vehicle/components/sf_core/params.cpp`、`sf_comm/comm.cpp` の `startSoftAp`。詳しくは [`sf log`](../commands/sf-log.md) 3 章）。

### 5.2 取得する

1. 機体の電源を入れ、PC を WiFi `StampFly-XXYY` につなぐ。この WiFi にはインターネットが無いので、AI をクラウドで使う PC は、取得が終わったら元のネットワークへ戻す（PC によっては両方に同時につなげる）。
2. 取得を先に始める（取得は「いま」から始まります）。

```bash
sf log wifi -d 60
```

3. 取得中に離陸・飛行・着陸する。保存後に `sf log check` が自動で実行されます。
4. 保存された一式（`logs/flight_<日付>T<時刻>.sflog.zip`）を確かめる。

```bash
sf log list
sf log info
```

`sf log info` の MeasHz 列が実測のサンプリング周波数です（名目 400 Hz。実測は少し下がることがあります）。

## 6. AI に渡すもの

AI への最初のメッセージに、次を書きます。

| 渡すもの | 例 |
|----------|----|
| 記録の場所 | `logs/flight_20260101T120000.sflog.zip`（`sf log list` の先頭） |
| 機体の飛行モード | POS_HOLD（位置保持）。スティックは触れていない／触れた区間はいつか |
| いまのゲインの値 | 機体で `param get position.pos.kp`、`position.pos.ti`、`position.vel.kp`、`position.vel.ti`、`rate.roll.kp`、`rate.roll.ti` を実行して書き写す |
| 守ること | ルートの `CLAUDE.md` にあるとおり、制御パラメータの変更案は、実際の記録を使った計算で裏付けてから出す。計算していない案は出さない |

## 7. AI に使わせる命令

| 目的 | 命令 |
|------|------|
| 記録の概要（ストリームの一覧、サンプリング周波数、欠落） | `sf log info <記録>` |
| ジャイロ・姿勢・位置のばらつき、揺れの周波数、時間区間ごとの値 | `sf log analyze <記録>`（記録の隣に `_analysis.png` を保存する） |
| 位置の制御の診断（目標の位置からのずれ、速度のばらつき、傾き指令の飽和率） | `python3 analysis/scripts/poshold_analysis.py <記録.sflog.zip> <出力先>`（標準出力に指標、出力先に図と `metrics.json`） |
| 位置の制御のゲイン候補の比較（シミュレーション） | `python3 analysis/scripts/poshold_loop_design.py`（冒頭の定数を自分の機体の値に書き換えてから。記録は読まない） |
| 角速度の制御（内側のループ）の同定とゲイン | `sf sysid rate-fit <記録> --axis roll`、`sf sysid rate-tune --fit fit.json --wc 25 --pm 60`（[`sf-sysid.md`](../commands/sf-sysid.md)。`param set` の行を出力する） |

`poshold_analysis.py` に必要なストリームは `imu`・`ctrl_ref`・`posvel` です。実機の POS_HOLD の記録（`analysis/datasets/flightlog/vehicle_hover_20260908T121243.sflog.zip`、26 秒のホバリング）で実行し、位置のずれの最大 0.155 m、終了時 0.046 m、傾き指令の最大 7.4 度などが出ることを確かめてあります。

## 8. AI への頼み方の例

- 「`logs/flight_….sflog.zip` で、目標の点からの距離が時間とともにどう変わったかを `poshold_analysis.py` で調べ、最大値・終了時の値・平均を表にしてください。」
- 「位置のずれの揺れの周期と、振幅が大きくなる速さ（周期ごとの振幅の比）を、記録から読み取ってください。どの信号のどの区間を使ったかも書いてください。」
- 「揺れの周期と振幅の比を `poshold_loop_design.py` の `OBS_OMEGA`・`OBS_SIGMA` に、いまのゲインを `CURRENT` に入れて実行し、候補ごとの ω・σ・ζ の表を出してください。実行結果の数値だけを根拠にして、次に試す値を 1 つ選び、なぜそれかを書いてください。」
- 「その候補で、傾き指令の飽和（既定の上限は 10 度）に近づかないか、記録の傾き指令の最大値と比べて確かめてください。」

## 9. 値を設定して、もう一度飛ばす

AI が示した値を確認し、機体の CLI（`sf monitor`、または PC を機体の WiFi につないで `nc 192.168.10.1 23`）に入力します。

```
param set position.pos.kp 0.3
param set position.vel.kp 2.0
param save
```

- `param set` は RAM に書き、制御に即座に反映されます。`param save` は NVS（電源を切っても残る保存領域）に書き、機体が ARM している間は拒否されます（`firmware/vehicle/tasks/cli_task.cpp`）。着陸・DISARM してから実行します。上の数値は書式の例で、推奨値ではありません。
- ファームウェアを再書き込みしなくてかまいません。保存済みの値は電源を切っても残ります。逆に、再書き込みだけでは保存済みの旧値が残ります（`firmware/vehicle/docs/poshold_journey.md` の記述）。既定値に戻すには `param reset` のあと `param save` します。
- もう一度、5.2 の手順で記録し、同じ命令（`sf log analyze`、`poshold_analysis.py`）を新しい記録で実行して、前回の指標と比べます。AI には「前回と今回の記録の指標を同じ表に並べ、変わった量と変わらなかった量を分けて書く」と頼みます。1 回の変更では 1 つの量だけを動かすと、原因が分かります。

## 10. 安全

- 飛ばすかどうか、値を採用するかどうかは人が決めます。AI の出力は、記録と計算に基づく提案です。
- 止め方: 送信機のスロットル側スティックを押し込むと DISARM（モータ停止）します（[`controller.md`](controller.md)）。PC から止めるときは `sf emergency`（PC が機体の WiFi につながっている必要があります）。
- 値を変えた直後の飛行は、低い高度で、機体の近くで行います。飛行前の確認は [安全ガイド](safety.md) に従います。

---

<a id="english"></a>

# The first loop: fly, record, analyze with AI, change a value, fly again

## 1. What this page covers

It walks through one loop: look at a flight record (log) together with an AI (a coding assistant such as Claude Code, which reads files in this repository and runs `sf` commands and Python), change a control parameter, and fly again.

```
Flash -> fly -> take out the record (log) -> analyze with AI -> set a value -> fly again and compare with the same commands
```

**What the tools do and do not do**

- `sf log analyze` prints gyro, attitude and position spread, the frequency content (PSD), and per-time-window values. It does not print a "next value to try" (the "Tuning observations" section is `none` when there is nothing to report).
- `analysis/scripts/poshold_analysis.py` takes one position-control (POS_HOLD) log and prints metrics such as the deviation from the target point, the velocity spread and the tilt-command saturation rate.
- `analysis/scripts/poshold_loop_design.py` does not read a log. It simulates the double loop of position control (a cascade: outer loop = position PI, inner loop = velocity PID) with the same equations as the firmware and tabulates, for each candidate gain set, the oscillation angular frequency ω, the growth rate σ and the damping ratio ζ. To use it you must rewrite the constants in the file (current gains `CURRENT`, observed oscillation `OBS_OMEGA`, `OBS_SIGMA`) to your vehicle's values ([`analysis/scripts/README.md`](../../analysis/scripts/README.md)).
- So there is no tool where handing a log to an AI automatically yields the next value. The AI reads the outputs above, rewrites the constants, runs the simulation and proposes candidates on the basis of the numbers. A person decides the value and flies.

## 2. What you need

| Item | Content |
|------|---------|
| Vehicle | StampFly (with M5Stamp S3). Where to buy and the model number are left blank because no verified information could be put here (see also section 1 of [`next_step.md`](../next_step.md)) |
| Controller | M5Stack AtomS3 + Atom JoyStick (section 1 of [`next_step.md`](../next_step.md)) |
| PC | macOS / Windows / Ubuntu, with this repository installed and an AI (Claude Code etc.) available |
| Others | USB-C cable (flashing and the first-time setup), a 1S LiPo battery, a flight area of at least 2 m x 2 m ([Safety Guide](safety.md)) |

## 3. Flash

Follow "Installation" and "Fly the Real Drone" in the [README](../../README.md).

```bash
source setup_env.sh
sf doctor
sf build vehicle
sf flash vehicle
```

## 4. Fly

For controller pairing and flying see the [README](../../README.md), [How to Fly](../next_step.md#5-how-to-fly), the [Controller Guide](controller.md) and the [Safety Guide](safety.md). The mode that holds position is POS_HOLD.

## 5. Take out the record

### 5.1 First time only: make the vehicle serve its WiFi

With the factory setting (`wifi.mode` = 0) telemetry (sending the record) is disabled. Connect the vehicle by USB and type at the `stampfly>` prompt of `sf monitor`:

```
param set wifi.mode 1
param save
reboot
```

`wifi.mode` is read only at boot. `param save` stores it, so later sessions do not need this. After the reboot the vehicle serves the WiFi `StampFly-XXYY` (XXYY = the last 4 hex digits of the MAC on the vehicle label). The default password is `stampfly` and the vehicle IP is `192.168.10.1` (source: `firmware/vehicle/components/sf_core/params.cpp`, `startSoftAp` in `sf_comm/comm.cpp`; details in section 3 of [`sf log`](../commands/sf-log.md)).

### 5.2 Capture

1. Power on the vehicle and connect the PC to the WiFi `StampFly-XXYY`. This WiFi has no Internet, so a PC that uses a cloud AI should return to its normal network after the capture (some PCs can be on both at once).
2. Start the capture first (it starts "now").

```bash
sf log wifi -d 60
```

3. Take off, fly and land during the capture. `sf log check` runs automatically after saving.
4. Check the saved bundle (`logs/flight_<date>T<time>.sflog.zip`).

```bash
sf log list
sf log info
```

The MeasHz column of `sf log info` is the measured sampling frequency (nominal 400 Hz; the measured value can be a little lower).

## 6. What to give the AI

Put the following in your first message to the AI.

| Give | Example |
|------|---------|
| Where the log is | `logs/flight_20260101T120000.sflog.zip` (the top of `sf log list`) |
| The flight mode | POS_HOLD (position hold). Whether the sticks were untouched, or when they were touched |
| The current gains | Run `param get position.pos.kp`, `position.pos.ti`, `position.vel.kp`, `position.vel.ti`, `rate.roll.kp`, `rate.roll.ti` on the vehicle and copy the values |
| Rule to follow | As the root `CLAUDE.md` says, a proposal to change a control parameter must be backed by a calculation using the actual log. Do not offer a proposal that was not calculated |

## 7. Commands to let the AI use

| Purpose | Command |
|---------|---------|
| Overview of the log (stream list, sampling frequency, dropouts) | `sf log info <log>` |
| Gyro, attitude and position spread, oscillation frequencies, per-window values | `sf log analyze <log>` (saves `_analysis.png` next to the log) |
| Position-control diagnosis (deviation from the target point, velocity spread, tilt-command saturation) | `python3 analysis/scripts/poshold_analysis.py <log.sflog.zip> <out_dir>` (metrics on standard output; a figure and `metrics.json` in the output folder) |
| Compare position-control gain candidates (simulation) | `python3 analysis/scripts/poshold_loop_design.py` (after rewriting the constants at the top to your vehicle's values; it does not read a log) |
| Identify the angular-rate control (inner loop) and its gains | `sf sysid rate-fit <log> --axis roll`, `sf sysid rate-tune --fit fit.json --wc 25 --pm 60` ([`sf-sysid.md`](../commands/sf-sysid.md); it prints `param set` lines) |

`poshold_analysis.py` needs the streams `imu`, `ctrl_ref` and `posvel`. It was run on a real-vehicle POS_HOLD log (`analysis/datasets/flightlog/vehicle_hover_20260908T121243.sflog.zip`, a 26 s hover) and gave a maximum position error of 0.155 m, 0.046 m at the end, and a maximum tilt command of 7.4 degrees, among other values.

## 8. Example requests to the AI

- "With `logs/flight_….sflog.zip`, use `poshold_analysis.py` to find how the distance from the target point changed over time, and tabulate the maximum, the final value and the mean."
- "From the log, read the period of the position-error oscillation and how fast the amplitude grows (the amplitude ratio from one period to the next). Say which signal and which interval you used."
- "Put the oscillation period and amplitude ratio into `OBS_OMEGA` and `OBS_SIGMA` of `poshold_loop_design.py` and the current gains into `CURRENT`, run it, and give the table of ω, σ and ζ per candidate. Using only the numbers from that run, pick one value to try next and explain why."
- "Check against the maximum tilt command in the log whether that candidate would approach the tilt-command saturation (the default limit is 10 degrees)."

## 9. Set the value and fly again

Check the value the AI proposed and type it in the vehicle CLI (`sf monitor`, or, with the PC on the vehicle's WiFi, `nc 192.168.10.1 23`).

```
param set position.pos.kp 0.3
param set position.vel.kp 2.0
param save
```

- `param set` writes RAM and takes effect in the controller at once. `param save` writes NVS (storage that survives power-off) and is refused while the vehicle is ARMed (`firmware/vehicle/tasks/cli_task.cpp`), so run it after landing and DISARM. The numbers above show the format, not a recommendation.
- You do not need to re-flash. Saved values survive power-off. Conversely, re-flashing alone leaves the saved old values in place (as stated in `firmware/vehicle/docs/poshold_journey.md`). To return to the defaults, run `param reset` and then `param save`.
- Record again with the steps of 5.2, run the same commands (`sf log analyze`, `poshold_analysis.py`) on the new log, and compare with the previous metrics. Ask the AI to "put the metrics of the previous and the new log in one table and separate the quantities that changed from those that did not". Changing one quantity per trial shows the cause.

## 10. Safety

- A person decides whether to fly and whether to adopt a value. The AI's output is a proposal based on the log and a calculation.
- How to stop: pressing the throttle-side stick on the controller DISARMs (stops the motors) ([`controller.md`](controller.md)). To stop from the PC use `sf emergency` (the PC must be on the vehicle's WiFi).
- Fly the first time after a change at low altitude and close to you. Follow the [Safety Guide](safety.md) for the pre-flight check.
