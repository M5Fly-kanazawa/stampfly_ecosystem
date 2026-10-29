# 低い周波数の傾き指令への追従に関する飛行実験 手順書

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

作成: 2026-10-29。状態: **計画中**（飛行は未実施。ファームの追加と解析スクリプトは枝 `exp/attitude-lowfreq-20261029` で準備済み）。
実験の背景・仮説の根拠は [`docs/plans/attitude-lowfreq-tracking-plan.md`](../../plans/attitude-lowfreq-tracking-plan.md) を基準とする。本書は飛行当日の手順だけを書く。

## 1. 概要

### 目的

ゆっくりした傾き指令（0.03〜1 Hz）に対し、推定器（ESKF: 誤差状態カルマンフィルタ）の傾きが指令の約半分しか出ていないように見える。これが実機の性質なのか、手でスティックを振った飛行の解析方法の偏りなのかを、操縦者を介さない試験信号で切り分ける。あわせて、角速度ループの再同定、POS_HOLD（位置保持モード）の速度・位置ループの補償の候補の比較、機体ごとの差の測定を行う。

### 実験の一覧

| 実験 | 内容 | 判別する仮説 | 使うコマンド |
|------|------|--------------|--------------|
| E1 | 傾き設定値への正弦波・マルチサイン試験信号（ALT_HOLD） | H7（手で振った解析の偏り）、H1〜H3、H5、H6 | `sf sysid tilt-excite` |
| E2 | 角速度モデルの同定し直し | H4（トルクの効き・モータ非線形） | `sf sysid rate-excite`、`sf sysid rate-fit` |
| E3 | POS_HOLD のゲイン・補償の候補の比較 | Q3（速度ループの形） | `param set`（CLI） |
| E4 | 4 機それぞれで E1 の短い版 | H6（機体差） | `sf sysid tilt-excite` |

仮説の記号（H1〜H7）の意味は計画書 §3 を参照。要点だけ再掲する。

| ID | 要点 |
|----|------|
| H1 | 推定器の傾きが真の傾きと違う（推定の偏り） |
| H2 | 記録の `angle_ref` と姿勢 PID（比例・積分・微分制御）が使う設定値が違う |
| H3 | 積分が、出力の飽和（上限での打ち切り）などで効いていない |
| H4 | 角速度ループの制御対象の効き $b$ が同定値より小さい |
| H5 | 水平方向の運動との結合 |
| H6 | 軸（ロール・ピッチ）・機体による違い |
| H7 | 手で振った飛行の解析が、操縦者の補正のために低い周波数の比を小さく見積もっている |

### 実施順序

| 順 | 実験 | 理由 |
|----|------|------|
| 1 | E1 | H7 の判別が最優先。結果で E2 以降の重みが変わる |
| 2 | E2 | 同じ機体・同じ日に角速度ゲインの現状を押さえる |
| 3 | E4 | E1 の短い版を残り 3 機で行う |
| 4 | E3 | E1 の結果と、解析スクリプトによる候補の評価（計画書 §6）の後に行う |

## 2. 共通事項

### 安全

| 項目 | 内容 |
|------|------|
| 飛行場所 | 床が柔らかいか、ネットを張った場所。人は飛行範囲の外に出る |
| 広さ | E1 の 0.05 Hz の試験は 4 m × 4 m 以上、それ以外の E1・E4 は 3 m × 3 m 以上。E3 は 3 m × 3 m 以上 |
| 中止の基準 | 障害物まで 1 m を切る、または水平のずれが 1.5 m を超えたら、送信機のスティックを動かして中止する（下記「中止の方法」） |
| 電池電圧 | 各試験の開始時に **3.8 V 以上**（ホバー中の測定値）。**3.5 V に下がったら着陸**して電池を替える。根拠: 機体の低電圧警告のしきい値は `safety.battery.low_v` = 3.4 V（`firmware/vehicle/components/sf_core/params.cpp:1012`）で、LED（発光ダイオード）がシアンの低速点滅になる（`firmware/vehicle/docs/operation_manual.md:80`）。3.5 V はこれより 0.1 V 余裕を持たせた値。宙返りの下限は 3.6 V（`params.cpp:625`）で、本実験は宙返りを使わない |
| 電圧の読み方 | 機体の CLI（コマンドライン操作画面）の `status` で電池電圧を確認する（表示される行は未確認。電圧の時系列は記録の `status` ストリームからも取れる）。API（機体を UDP で操作する Tello 互換の命令群）の `battery?` は 3.3 V=0%、4.2 V=100% の線形換算の百分率（`docs/architecture/tello-api-reference.md:65`）なので、しきい値の判断には使わない |
| 着陸 | 送信機で行う。試験中は API の命令が処理されないことがあるため（下記） |
| 飛行しない条件 | 床のテクスチャが乏しい（光学フローセンサが効かない）、強い風や空調がある、プロペラの傷 |

### 中止の方法（重要）

`sf sysid tilt-excite` の命令（API の `sysid tilt`）は、試験が終わるまで応答を返さない作りになっている（`firmware/vehicle/tasks/api_task.cpp:1175-1222`）。その間、PC から送る UDP の `emergency`・`land` は処理されない。中止と着陸は送信機で行う。

| 操作 | 結果 |
|------|------|
| ロール・ピッチ・ヨー・スロットルのスティックを中立から動かす | 試験信号が 0.25 s でフェードアウトして止まる（`operation_manual.md:210`）。その後は通常の ALT_HOLD 飛行に戻る |
| DISARM（モータ停止の操作） | ALT_HOLD 飛行中の DISARM は自動着陸になる。着陸中にもう一度 DISARM すると即停止（`operation_manual.md:135`） |
| モード切替・着陸・宙返り開始・操縦指令の途絶 | 即時に中止（`operation_manual.md:210`） |

操縦者は試験中、送信機から手を離さず、スティックを中立のままにしておく。

### 離陸の方法

API の離陸は POS_HOLD で行われるが、傾きの試験信号は ALT_HOLD でしか受理されない（そのため `sf sysid tilt-excite` に `--takeoff` は無い）。したがって E1・E4 では、操縦者が送信機で次のとおり離陸する。

1. 送信機のモード切替で ALT_HOLD を選ぶ（フライトモードの選び方は `operation_manual.md:144-153`）
2. ARM する。ALT_HOLD では ARM で自動離陸になり、高度 0.5 m まで上昇する（`operation_manual.md:169`）
3. スロットルで高度 0.8 m（目標）に上げ、スティックを中立に戻してホバーを確認する。スロットル中央は現在高度の保持（`operation_manual.md:122`）

E3 は POS_HOLD で行うため、API の `takeoff` でも送信機でもよい。

### 試験が拒否されたとき

`sf sysid tilt-excite` は、機体が `error ...` を返すと `StampFlyError` として次の形で表示して終了する（`tools/stampfly_py/stampfly.py:64-65`、`lib/sfcli/commands/sysid.py:1912-1913`）。

```
'sysid tilt roll sine 2 0.1 40' -> error tilt: rejected: not ALT_HOLD
```

| 表示される理由 | 意味 | 対処 | 根拠 |
|----------------|------|------|------|
| `error tilt: not flying` | 飛行中でない | 離陸してから実行 | `api_task.cpp:1184` |
| `error tilt: ALT_HOLD only` | 飛行モードが ALT_HOLD でない | 送信機で ALT_HOLD にする（POS_HOLD は拒否される） | `api_task.cpp:1186` |
| `error tilt: rejected: not ALT_HOLD` / `not airborne` / `sticks not neutral` / `busy` | 制御器による拒否。順にモード違い・空中でない・スティックが中立でない・宙返り中か実行中 | スティックを中立に戻し、状態を直して再実行 | `data_types.hpp:247-285` |
| `error tilt: out of range (amp<=6 deg, 0.03-3 Hz, 4-60 s)` | 引数が範囲外 | 振幅・周波数・継続時間を直す | `api_task.cpp:1167` |
| `error tilt: bad ...` / `usage ...` | 引数の書式の誤り | コマンド行を直す | `api_task.cpp:1111,1153-1160` |
| `error tilt: no response from controller` | 制御器が 1 s 以内に応答しない | 機体の状態を確認し、再実行 | `api_task.cpp:1197`、`1112` |
| `error tilt: stopped (stick moved)` など | 実行中に中止された。括弧内が理由（`stick moved`、`mode changed`、`flight phase changed`、`controller reset`、`flip started`、`link lost`） | 理由を試験記録に書き、必要なら再実行 | `api_task.cpp:1218`、`data_types.hpp:270-280` |
| `ok`（コマンドは `tilt excitation done` を表示） | 最後まで実行された | — | `api_task.cpp:1213-1216` |

中止された記録も保存しておく（理由は 200 Hz の `attitude_loop` ストリームの旗の 4 bit にも入る。`data_types.hpp:247-250`）。

### 飛行前の記録（機体ごとに 1 回）

1. 機体の ID（MAC アドレスの下位 4 桁のラベル）を、USB 接続の CLI（`sf monitor` で開く）で `mac` を入力して読み、機体にシールを貼る（`operation_manual.md:537-549`）。
2. 機体の CLI（Wi-Fi 経由なら TCP ポート 23 の telnet。例: `telnet 192.168.4.1 23`。アクセスポイントの IP アドレスは `docs/setup/wifi-sta.md:434-455` を参照）で、次を行い、出力をファイルに保存する。

```
param list                    # 全パラメータ。出力を端末から保存する
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
param get rate.pitch.kp
param get rate.pitch.ti
param get rate.pitch.td
param get attitude.roll.kp
param get attitude.roll.ti
param get attitude.roll.td
param get attitude.pitch.kp
param get attitude.pitch.ti
param get attitude.pitch.td
param get position.pos.kp
param get position.pos.ti
param get position.vel.kp
param get position.vel.ti
status
```

`param list/get/set/save` は `operation_manual.md:305` に、パラメータ名は `params.cpp:813-818,871-876,923-926` にある。

保存ファイル名は `param_list_<日付>_<機体ID>.txt`（例: `param_list_20261101_A1B2.txt`）とし、データ置き場（後述）に置く。**機体に保存された値（NVS: 不揮発メモリ）は、ファームの既定値と違うことがある。** 2026-07-17 の飛行記録の `status` では、ロールの角速度ゲインが Kp = 1.269e-3、Td = 0.02 だった（既定値は Kp = 1.0e-3、Td = 0.002。`params.cpp:182-184`）。実験の解釈にはこの実測値を使うので、必ず記録する。

| 記録する量 | 既定値（`params.cpp`） | 当日の実測値 |
|------------|------------------------|--------------|
| `rate.roll.kp / ti / td` | 1.0e-3 / 0.7 / 0.002 | |
| `rate.pitch.kp / ti / td` | 1.426432e-3 / 0.7 / 0.025 | |
| `attitude.roll.kp / ti / td` | 5.0 / 2.0 / 0.04 | |
| `attitude.pitch.kp / ti / td` | 5.0 / 2.0 / 0.04 | |
| `position.pos.kp / ti` | 0.4 / 5.0 | |
| `position.vel.kp / ti` | 3.0 / 2.0 | |

3. **トリム学習を止める。**

```
param set attitude.trim.learn 0
param get attitude.trim.learn      # 0 になったことを確認
```

トリム学習（ALT_HOLD 等でスティックが中立のとき、水平加速度をドリフトとみなして傾きのトリムを自動修正する機能。`pid_controller.cpp` の `learnTrim()`）は、試験信号による傾きと、その結果の水平加速度を機体の偏りと誤認して打ち消してしまう。試験中はファームも自動で止めるが（`operation_manual.md:210`）、試験の間の飛行中に学習が進まないよう、飛行前に必ず 0 にする。`param save` は**しない**（電源を入れ直せば元の値に戻る）。実験が終わったら `param set attitude.trim.learn 1` で戻す。

### 環境の記録

実験の日ごとに 1 枚の表を作る。

| 項目 | 記入 |
|------|------|
| 日付・場所 | |
| 部屋の広さ（m × m）・天井高 | |
| 床の模様（光学フローセンサが見る面。無地・木目・カーペット等） | |
| 気温（℃）・空調・窓の開閉 | |
| 機体ごとの ID と、機体に書いた通し番号（E4 の表参照） | |
| 各試験の電池電圧（開始時・終了時）と電池の通し番号 | |
| 操縦者・記録係 | |

### ログの取得と命名

各試験の**前に**、PC の端末 A で `sf log wifi` を起動し、その後に端末 B で試験のコマンドを実行する。`sf log wifi` は、機体の 400 Hz のテレメトリ（飛行中の計測値を UDP で送る仕組み）を受信して、`.sflog.zip`（複数のストリームを zip にまとめた飛行記録の一式。バンドルと呼ぶ）に保存する（`lib/sfcli/commands/log.py:96-135`）。

| オプション | 意味 | 既定値 |
|-----------|------|--------|
| `-d`, `--duration` | 取得時間［s］ | 30 |
| `-o`, `--output` | 出力先。名前だけなら `.sflog.zip` が付く。カレントディレクトリ基準 | `logs/flight_<日時>.sflog.zip` |
| `-i`, `--ip` | 機体の IP アドレス | 192.168.10.1 |

名前を指定できるので、次の規則で付ける（小数点は `p` で書き、名前の中のドットを避ける）。

```
<日付>_<機体ID>_<実験>_<軸>_<周波数>Hz_<振幅>deg_<通し番号>
例: 20261101_A1B2_E1_roll_0p1Hz_2deg_1
```

```bash
# リポジトリの直下で実行する（logs/ は Git の管理外）
sf log wifi -d 60 -o logs/20261101_A1B2_E1_roll_0p1Hz_2deg_1.sflog.zip
```

取得時間 `-d` は、試験の継続時間に **前後の余裕 20 s 程度**を足した値にする。試験の前後に、試験信号の無いホバーの区間を残すためである（解析で基準にする）。`sf log wifi` を起動してから約 5 s 待って試験を開始する。

さらに、「記録ファイル → 条件」の対応表（`index.csv`）を、試験ごとに 1 行ずつ追記する。ファイル名に条件を入れていても、中止・拒否の有無はここにしか残らない。

| 列 | 内容 |
|----|------|
| file | バンドルのファイル名 |
| vehicle_id | `sf log info` の `Vehicle:` 行（下記） |
| exp / axis / waveform / freq_hz / amp_deg / dur_s | 試験条件（コマンドに渡した値） |
| result | `ok` / 拒否・中止の表示文（上の表） |
| vbat_start / vbat_end | 電池電圧［V］ |
| note | 風、操縦者の所見、障害物までの最小距離 |

保存後、各バンドルについて次を実行して、機体 ID とパケット損失を確認する。

```bash
sf log info logs/20261101_A1B2_E1_roll_0p1Hz_2deg_1
# 例: "Vehicle: A1B2C3 (lower 3 bytes of the Wi-Fi MAC)" の行、Capture の packets lost を見る
sf log check logs/20261101_A1B2_E1_roll_0p1Hz_2deg_1
```

`Vehicle:` の値は MAC の下位 3 バイト（6 桁の 16 進数）で、機体のラベル（下位 4 桁）はその末尾 4 桁と一致する（`log.py:586`、`operation_manual.md:558`）。

### データ置き場

実施日ごとに `analysis/datasets/attitude_lowfreq_YYYYMMDD/` を作り、次を置く。

| ファイル | 内容 |
|----------|------|
| `*.sflog.zip` | `logs/` からコピーしたバンドル |
| `index.csv` | 上記の対応表 |
| `param_list_<日付>_<機体ID>.txt` | 飛行前の `param list` |
| `environment.md` | 環境の記録 |

### 1 回の試験の共通の流れ

1. 電池電圧が 3.8 V 以上であることを確認する。
2. 送信機で離陸し、ALT_HOLD、高度 0.8 m でスティックを中立にしてホバーさせる。
3. 端末 A: `sf log wifi -d ... -o ...` を起動する。約 5 s 待つ。
4. 端末 B: 試験のコマンドを実行する。操縦者は送信機から手を離さず、機体と障害物の距離を見る。
5. コマンドが `tilt excitation done` を表示したら、`index.csv` に追記する。
6. 次の試験の前に、スティックで位置を部屋の中央に戻し、ホバーが落ち着くのを 10 s 待つ。

## 3. E1 傾きの正弦波試験

### 目的

傾き指令から実際の傾きまでの周波数応答 $\alpha(j\omega)$ を、操縦者を介さずに測る。H7（手で振った飛行の解析の偏り）の判別を最優先とする。判別ができた後は、旗（出力を上限で打ち切ったことを示す記録上の印）と積分項で H3 を、ジャイロ積分で H1 を調べる。

### 機材

| 機材 | 備考 |
|------|------|
| 機体（E1 は 1 機で足りる）、予備電池 | |
| 送信機（コントローラ） | 中止と着陸に使う |
| PC（`sf` が使える環境。`source setup_env.sh` 済み） | 機体の Wi-Fi に接続 |
| ネットまたは柔らかい床、距離の目印（床のテープ） | 障害物から 1 m の線を床に示しておく |
| 記録係 | 距離の監視と `index.csv` の記入 |

### 水平移動の見積り

持続した傾きは機体を水平に動かす。速度に比例する抵抗を持つモデル $dv/dt = g\,\theta - k_d\,v$（$v$: 水平速度［m/s］、$\theta$: 傾き［rad］、$g$: 重力加速度 9.8 m/s²、$k_d \approx 0.6$ /s: 抵抗の係数）から、傾き $\theta=\theta_0\sin\omega t$ に対する位置の振幅は次のとおり。

```
x = g·θ₀ / ( ω · √(ω² + k_d²) )     ω = 2π f   [rad/s]
```

両振幅（山から谷まで）で表すと次のとおり。周波数が低いほど、同じ角度で水平に大きく動くので、低い周波数では振幅を下げる。

| 周波数 | 1° | 2° | 3° |
|--------|-----|-----|-----|
| 0.05 Hz | 1.6 m | 3.2 m | 4.8 m |
| 0.1 Hz | 0.63 m | 1.25 m | 1.9 m |
| 0.2 Hz | — | — | 0.6 m |
| 0.5 Hz | — | — | 約 0.1 m |
| 1 Hz | — | — | 0.03 m 以下 |

0.05 Hz・1.5° では約 2.4 m（両振幅）動く。

### 試験の一覧

試験信号の両端には 2 s のレイズドコサイン（なめらかに 0 から立ち上がる形）の坂があり、振幅が本来の大きさになるのは継続時間から 4 s を引いた区間である（`sysid.py:1856-1857`）。継続時間は 4〜60 s、振幅は 6° 以下、周波数は 0.03〜3 Hz の範囲に限られる（`sysid.py:1815-1820`）。

| No. | 波形 | 周波数 | ピーク振幅 | 継続時間 | 周期数（坂を除く） | 水平の両振幅の見積り | 必要な広さ | 取得時間 `-d` |
|-----|------|--------|-----------|----------|----------------------|----------------------|------------|--------------|
| 1 | sine | 0.05 Hz | 1.5° | 60 s | 約 2.8 | 約 2.4 m | 4 m × 4 m 以上 | 80 s |
| 2 | sine | 0.1 Hz | 2° | 40 s | 約 3.6 | 約 1.25 m | 3 m × 3 m 以上 | 60 s |
| 3 | sine | 0.2 Hz | 3° | 25 s | 約 4.2 | 約 0.6 m | 3 m × 3 m 以上 | 45 s |
| 4 | sine | 0.5 Hz | 3° | 14 s | 5 | 約 0.1 m | 3 m × 3 m 以上 | 35 s |
| 5 | sine | 1 Hz | 3° | 9 s | 5 | 0.03 m 以下 | 3 m × 3 m 以上 | 30 s |
| 6（任意） | multisine | 0.1, 0.2, 0.5, 1 Hz | 3°（和のピーク） | 60 s | 0.1 Hz で約 5.6 | 小 | 3 m × 3 m 以上 | 80 s |

No. 1 の 60 s は坂を除いて約 2.8 周期である。3 周期以上にしたい場合は継続時間の上限 60 s に当たるので、周波数を 0.055 Hz（60 s で坂を除き約 3.1 周期）に上げるか、同じ条件を繰り返して平均する。本書は 0.05 Hz のまま 2 回以上繰り返す。

マルチサイン（複数の周波数の正弦波の和）は、各周波数の振幅が等しく、位相をシュレーダー位相でずらして、和のピークが指定の振幅を超えないように正規化される（`operation_manual.md:210`）。このため各周波数の振幅は 3° より小さい。正弦波の結果の確認用として、時間を節約するために使う。

ロール、ピッチの順に、No. 1〜5（と任意の No. 6）を行う。**各条件を少なくとも 2 回繰り返す**（通し番号 `_1`、`_2`）。

### 手順

1. 「飛行前の記録」「トリム学習を止める」を済ませる。
2. 「離陸の方法」で、送信機で ALT_HOLD・高度 0.8 m のホバーに入れ、スティックを中立にする。
3. 端末 A で `sf log wifi` を起動する。
4. 約 5 s 後、端末 B で試験のコマンドを実行する。

```bash
# 端末 A（取得）                                               # 端末 B（試験）
sf log wifi -d 80 -o logs/20261101_A1B2_E1_roll_0p05Hz_1p5deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 0.05 --amp 1.5 --dur 60

sf log wifi -d 60 -o logs/20261101_A1B2_E1_roll_0p1Hz_2deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 0.1 --amp 2 --dur 40

sf log wifi -d 45 -o logs/20261101_A1B2_E1_roll_0p2Hz_3deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 0.2 --amp 3 --dur 25

sf log wifi -d 35 -o logs/20261101_A1B2_E1_roll_0p5Hz_3deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 0.5 --amp 3 --dur 14

sf log wifi -d 30 -o logs/20261101_A1B2_E1_roll_1Hz_3deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 1 --amp 3 --dur 9

# 任意: マルチサインによる確認
sf log wifi -d 80 -o logs/20261101_A1B2_E1_roll_multi_3deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform multisine --freq 0.1,0.2,0.5,1 --amp 3 --dur 60
```

ピッチは `--axis pitch` に替え、ファイル名の `roll` を `pitch` に替える。`sf log wifi` と `sf sysid tilt-excite` は別の端末で実行する。`sf log wifi` は取得時間が過ぎるまで終了しない。

5. 「共通の流れ」の 5〜6 に従う。障害物まで 1 m を切る、水平のずれが 1.5 m を超えるなどしたら、送信機のスティックを動かして中止する。中止したときは、その試験を `index.csv` に記録して、再実行する。
6. 電池電圧が 3.5 V に下がったら着陸し、電池を替える。

### 記録

`sf log wifi` のバンドル（400 Hz のテレメトリと 200 Hz の `attitude_loop` ストリーム）、`index.csv`、`param list`。

### 実験後の確認

解析のスクリプトは `analysis/scripts/attitude_lowfreq_20261029/` にある（使い方は同ディレクトリの `README.md`）。

```bash
cd analysis/scripts/attitude_lowfreq_20261029
PY=/Users/kouhei/.pyenv/versions/3.12.12/bin/python3

# 試験の区間を時系列図で確認する（I 項、クランプ旗の割合も出る）
$PY loop_signals_plot.py ../../datasets/attitude_lowfreq_20261101/20261101_A1B2_E1_roll_0p1Hz_2deg_1.sflog.zip

# 設定値に対する推定傾きの比と位相。--t0/--t1 は図で確認した試験区間（坂を除く）に合わせる
$PY sine_fit.py ../../datasets/attitude_lowfreq_20261101/20261101_A1B2_E1_roll_0p1Hz_2deg_1.sflog.zip \
    --t0 22 --t1 58 --freqs 0.1 --axes roll
```

`--t0`、`--t1` の時刻は飛行区間の始点からの秒数なので、`loop_signals_plot.py` の図で試験信号の始まり（坂が終わる点）と終わりを読んで決める。上の `22`・`58` は例にすぎない。

### 判定基準

比は「設定値に対する推定器の傾きの振幅比」、位相は出力 − 入力（負が遅れ）。ロール・ピッチ別、繰り返し別に表にする。

| 結果 | 判断 |
|------|------|
| 0.05〜0.2 Hz で比が 0.9〜1.1 | H7 を支持する。手で振った飛行の解析方法の偏りで、実機の傾き追従は正常。速度ループの見直し（Q3）の前提となる効き $K$ の低下も、再検討が必要になる |
| 0.7〜0.9 | どちらとも言えない。繰り返しのばらつきと比べ、手で振った解析の値（0.125 Hz で約 0.45〜0.55）より明らかに大きければ H7 が一部を説明する。残りは下の行と同じ手順で H1・H3 を調べる |
| 0.5〜0.7 のまま | H7 を棄却する。クランプ旗の割合が 10% 以上、または姿勢 PID の I 項が試験信号の周期で動かないなら H3 を疑う。ジャイロ積分の傾きと推定傾きの比が 1 からずれるなら H1 を疑う |
| 設定値（`angle_ref`）と、姿勢 PID が実際に使った設定値の比・位相が 1.00±0.02、±2° を外れる | H2（指令の経路）を疑う |
| 水平加速度の大きい区間だけ比が低い | H5 を疑う |
| ロールとピッチ、繰り返しで差がある | 差が繰り返しのばらつきを超えるかを見る（H6） |

### 注意

- 持続した傾きによる水平移動は避けられない。見積りは抵抗モデルによる概算なので、実際は大きく動くことがある。余裕を持って中止する。
- 中止の方法は送信機のスティックである（上記）。PC からの `emergency` や `land` は試験中は効かない。
- 試験中の風の影響を減らすため、窓・空調は止めておく。

## 4. E2 角速度モデルの同定し直し

### 目的

角速度ループの制御対象 $G(s)=b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$（$b$: トルクから角加速度への効き＝慣性の逆数、$T$: モータの遅れ、$L$: むだ時間）を、現在の角速度ゲインのまま同定し直す。ロール $b\approx 65384$ から 20% 以上下がっていれば H4 を支持する。

### 機材

E1 と同じ。ほかに、機体は API の離陸ができる状態であること（`rate-excite` は POS_HOLD で離陸する）。

### 手順

1. 「飛行前の記録」を済ませる（E2 ではトリム学習を止めておいてよい）。
2. 軸ごとに次を行う（ロール、ピッチの順）。

```bash
# 端末 A（取得。励振 5 s に離陸・着陸の時間を足す）
sf log wifi -d 30 -o logs/20261101_A1B2_E2_roll_chirp_25dps_1.sflog.zip

# 端末 B（励振。離陸 → 励振 → 着陸）
sf sysid rate-excite --axis roll --takeoff --land

# 取得後の同定
sf sysid rate-fit logs/20261101_A1B2_E2_roll_chirp_25dps_1.sflog.zip --axis roll --plot \
    -o analysis/datasets/attitude_lowfreq_20261101/rate_fit_A1B2_roll.json
```

ピッチは `--axis pitch` に替える。`rate-excite` の既定は振幅 25 deg/s、継続時間 5 s、波形はチャープ（周波数を連続的に変える信号）で、`--amp`、`--dur`、`--waveform chirp|doublet` で変えられる（`sysid.py:1758-1777`）。`rate-fit` は、400 Hz のモータ出力（デューティ比）から混合器を逆算して制御入力を復元する（`sysid.py:1582-1600`）。

3. `rate-fit` の表示（$b$、$T$、$L$、コヒーレンス）を `index.csv` の `note` に書く。コヒーレンスが 0.6 未満なら、励振が弱い。`--amp` を上げるか、`--dur` を延ばして再度飛行する（`sysid.py:1682`）。

### BMI270（ジャイロセンサ）の設定とむだ時間

| 項目 | 内容 | 根拠 |
|------|------|------|
| 出力データレート（ODR） | 1600 Hz | `firmware/vehicle/components/sf_hal_bmi270/include/bmi270_wrapper.hpp:121` |
| フィルタのモード | 性能優先（`BMI270_FILTER_PERFORMANCE`）。帯域幅の設定ビットは 0 のままで、`feature_status.md` は「OSR4」（オーバーサンプリング 4 倍）と記す | `bmi270_wrapper.hpp:122`、`bmi270_data.c:540-544`、`firmware/vehicle/docs/feature_status.md:42` |
| 測定範囲 | ±2000 deg/s | `bmi270_wrapper.hpp:119` |
| 制御側の読み出し | 400 Hz。IMU タスク内にジャイロへの追加のローパスフィルタは見つからなかった（制御器は推定器の `angular_rate` をそのまま使う） | `firmware/vehicle/tasks/imu_task.cpp:11-26`、`pid_controller.cpp:977-1009` |
| 想定されるむだ時間 | 制御周期 400 Hz の 1.5 周期（約 3.75 ms）＋ BMI270 の内部フィルタの群遅延、合計で約 5 ms と見込まれている（`SPEC_DELAY_L = 0.005`） | `tools/log_analyzer/rate_sysid.py:56,92` |
| 同定値 | ロールの実測: むだ時間とモータ遅れの合計約 14.4 ms（計画書 §0） | `docs/plans/attitude-lowfreq-tracking-plan.md` §0 |

`rate-fit` の $L$ は、**センサの遅れを含むループ全体のむだ時間**として同定される。$L$ を、センサの遅れとそれ以外に分離する処理は無い。フィットの初期値は $L$ = 5 ms で、3 パラメータ $(b, T, L)$ を同時に当てはめる（`rate_sysid.py:248-250`）。BMI270 のデータシート上の群遅延の値は、本書では未確認（リポジトリ内の `bmi270_bosh_doc-34-40.pdf` で確認できる）。

### 記録

バンドル、`rate_fit_*.json`、Bode 線図（`--plot` の PNG）。

### 判定基準

| 結果 | 判断 |
|------|------|
| ロールの $b$ が 65384 から 20% 以上低下（約 52300 以下） | H4 を支持する。トルクの効きが低下している |
| 低下が 20% 未満 | H4 は低い周波数の半分の原因でない |
| コヒーレンスが 0.6 未満 | 励振をやり直す |

### 注意

- 離陸と着陸は API（`--takeoff --land`）が行う。励振中に PC からの中止が効くかは未確認なので、異常があれば E1 と同じく送信機で中止（スティックを動かす、または DISARM）する。
- 通常の API 離陸の飛行中は、送信機のスティックを中立に保つ（`sysid.py:1787`）。

## 5. E3 POS_HOLD のゲイン・補償の候補の比較

### 目的

POS_HOLD の位置・速度ループの候補を、同じ条件で現行のゲインと比べる。解析（計画書 §6）が選んだ候補の効果を、実機で確かめる。

### 候補

| 名称 | 設定 | 備考 |
|------|------|------|
| 現行 | 飛行前に記録した実測値（既定は `position.pos.kp` 0.4、`position.pos.ti` 5.0、`position.vel.kp` 3.0、`position.vel.ti` 2.0） | |
| 候補 B（位置 Ti 10 s、解析の N2） | `position.pos.ti 10` | パラメータだけ（`params.cpp:924` の範囲は 0.1〜100）。設計モデルで効き K=0.3g の位置の位相余裕 43.6°→54.8°。速度の雑音の増幅は変わらない |
| 候補 C（解析の A\*） | `position.pos.kp 0.35`、`position.pos.ti 20`、`position.vel.kp 2.0`、`position.vel.ti 1.5` | パラメータだけ。3 つの基準をすべて満たす（位置の位相余裕 48.9〜79.9°、速度ループのゲイン余裕 16.2 dB、1 Hz の雑音→傾き指令 0.62 倍）。予測では 0.7〜2 Hz の傾き指令の RMS が約 35% 減るが、外乱に対する位置のずれは約 1.5 倍になる |
| 参考（今回は飛ばさない） | 速度 PI の出力に遅れ補償を足す形（解析の B\*、Bb） | ファームの変更が要る。解析の README §6 を参照 |

E3 は A（現行）→ B → A′（現行）の組と、A → C → A′ の組を別の電池で行う。候補 C は位置のずれが大きくなる予測なので、判定基準は下の「候補 C の判定」を使う。

### 手順

1. 「飛行前の記録」を済ませる。トリム学習を止めるのは E3 でも行ってよい（POS_HOLD ではトリム学習は働かないが、念のため揃える）。
2. 送信機または API の `takeoff` で POS_HOLD のホバーに入れる。位置の目印を床に示し、毎回同じ場所で行う。
3. 次の順で 3 回、各 60 s 以上の保持飛行を記録する（A: 現行 → B: 候補 → A′: 現行）。電池電圧の範囲を揃えるため、全体を 1 本の電池で行う。開始時に 3.8 V 未満なら、電池を替えて最初からやり直す。

```bash
# A（現行）。切替後に 15 s 待ち、60 s 以上を取得する（先頭 15 s は解析から除く）
sf log wifi -d 90 -o logs/20261101_A1B2_E3_cur_1.sflog.zip

# B（候補）。機体の CLI で切り替える。保存（param save）はしない
#   param set position.pos.ti 10
#   （候補 C のときは: param set position.pos.kp 0.35 / position.pos.ti 20 / position.vel.kp 2.0 / position.vel.ti 1.5。
#    A′ では 4 つとも記録した現行値へ戻す）
sf log wifi -d 90 -o logs/20261101_A1B2_E3_posTi10_1.sflog.zip

# A′（現行へ戻す）
#   param set position.pos.ti 5
sf log wifi -d 90 -o logs/20261101_A1B2_E3_cur_2.sflog.zip
```

4. 切替直後は積分の状態などで過渡応答があるため、`param set` の後 15 s 待ってから 60 s 取得する（取得時間 `-d 90` のうち、先頭 15 s を除いて解析する）。
5. `param set` は即時に反映され（`params.cpp` の表の通知関数 `notifyControllerReload`）、NVS には保存されない。電源を入れ直せば保存済みの値に戻る。着陸後、`param get position.pos.ti` で元の値に戻っていることを確認する。

### 評価する量

| 量 | 内容 |
|----|------|
| 位置の RMS（二乗平均平方根） | 保持点からのずれ。解析窓は先頭 15 s を除いた 60 s |
| 傾き指令の RMS（1 Hz 付近） | 速度ループの雑音の増幅の指標 |
| 持続振動の有無 | 0.2〜0.5 Hz の持続した振動が無いか |

解析は `analysis/scripts/poshold_loopshape_20261029/` のスクリプト（主な入口は `run_analysis.py`。事前に `ident.py` を実行する。スクリプトは調整中で、最終の名前は同ディレクトリで確認する）か、`sf log convert <バンドル> --aligned` で作った CSV から行う。

### 判定基準

候補が、位置の揺れ（RMS）と傾き指令の RMS（1 Hz 付近）の**両方**で現行以下であり、かつ 0.2〜0.5 Hz の持続した振動が無ければ、候補を採用する価値がある。A と A′ の結果の差を、再現性（繰り返しのばらつき）の目安とする。候補の差が A と A′ の差より小さければ、差は有意とは言えない。

**候補 C の判定**: 候補 C は位置のずれが大きくなる代わりに傾き指令の雑音が減る、という予測である。0.7〜2 Hz の傾き指令の RMS が A・A′ の平均より 25% 以上減り、位置の RMS の増加が 1.5 倍以内で、持続振動が無ければ、予測どおりと判断する。採用するかどうか（位置のずれの増加を受け入れるか）は著者が決める。

### 注意

- 候補の飛行中に揺れが次第に大きくなる、または持続振動が出たら、**送信機で直ちに ALT_HOLD に切り替える**（POS_HOLD の保持が外れる）。切替後、安定を確認して着陸する。
- 揺れが障害物から 1 m に近づいたら、同様に ALT_HOLD に切り替える。

## 6. E4 機体ごとの効き

### 目的

H6 のうち機体の差を測る。機体 ID と記録を対応付ける。

### 機材

4 機（それぞれ ID シールと通し番号の目印を付ける）、電池、E1 と同じ機材。

### 手順

1. 各機体について、「飛行前の記録」（`param list` の保存、ゲインの実測、トリム学習の停止）を行う。
2. 各機体で、E1 の次の条件を各 1 回ずつ行う。

| No. | 軸 | 周波数 | ピーク振幅 | 継続時間 | 取得時間 |
|-----|-----|--------|-----------|----------|---------|
| 1 | roll | 0.1 Hz | 2° | 40 s | 60 s |
| 2 | pitch | 0.1 Hz | 2° | 40 s | 60 s |
| 3 | roll | 0.5 Hz | 3° | 14 s | 35 s |
| 4 | pitch | 0.5 Hz | 3° | 14 s | 35 s |

```bash
sf log wifi -d 60 -o logs/20261101_<機体ID>_E4_roll_0p1Hz_2deg_1.sflog.zip
sf sysid tilt-excite --axis roll --waveform sine --freq 0.1 --amp 2 --dur 40

sf log wifi -d 35 -o logs/20261101_<機体ID>_E4_pitch_0p5Hz_3deg_1.sflog.zip
sf sysid tilt-excite --axis pitch --waveform sine --freq 0.5 --amp 3 --dur 14
```

3. 機体の ID と、機体に書いた通し番号の対応を、次の表に記入する。ID は `sf log info` の `Vehicle:` 行で、バンドルの実際の記録と照合する。

| 機体の通し番号（機体に書く） | 機体 ID（ラベル、MAC 下位 4 桁） | `sf log info` の `Vehicle:`（下位 3 バイト） | 特記事項（プロペラ・モータの交換歴など） |
|------|------|------|------|
| 1 | | | |
| 2 | | | |
| 3 | | | |
| 4 | | | |

### 記録

各機体の `param list`、バンドル、上の対応表、`index.csv`。

### 判定基準

機体ごとの比の差が、同じ機体の繰り返し（E1 の通し番号 `_1`、`_2`）のばらつきより大きければ、機体差がある（H6 を支持する）。同じ機体の繰り返しは E1 で取る。ゲインが機体ごとに違う場合は、その差を考慮して比べる。

### 注意

E1 と同じ。機体を替えるたびに、トリム学習を止める手順と、ID の確認を行う。

## 7. 持ち帰るファイルと解析

| 持ち帰るもの | 置き場 | 実行するスクリプト・コマンド |
|--------------|--------|------------------------------|
| E1 のバンドル（`*_E1_*.sflog.zip`） | `analysis/datasets/attitude_lowfreq_YYYYMMDD/` | `analysis/scripts/attitude_lowfreq_20261029/loop_signals_plot.py`（時系列図・旗の割合）、`sine_fit.py`（比と位相）。必要なら `sweep_frf.py`（手で振った飛行との比較） |
| E2 のバンドルと `rate_fit_*.json` | 同上 | `sf sysid rate-fit`（既に実行済み。結果の $b$、$T$、$L$ を計画書 §8 に転記） |
| E3 のバンドル（`*_E3_*.sflog.zip`） | 同上 | `analysis/scripts/poshold_loopshape_20261029/` のスクリプト（`run_analysis.py` など。調整中）、または `sf log convert --aligned` の CSV |
| E4 のバンドルと機体の対応表 | 同上 | E1 と同じスクリプトを機体ごとに実行 |
| `param list` の保存（機体ごと） | 同上 | 角速度・姿勢・位置ゲインの実測値を解析の前提に使う |
| `index.csv`、`environment.md` | 同上 | 試験条件と中止の有無の確認 |
| 試験後の所見（風、操縦者の所見、中止の理由） | `index.csv` の `note` | 判定表に添える |

実験後は、`attitude.trim.learn` を元に戻す（`param set attitude.trim.learn 1`、または電源の入れ直し）。結果は計画書 §8 に記入する。

---

<a id="english"></a>

# Flight experiments on low-frequency tilt-command tracking: procedure

> Created 2026-10-29. Status: planned (no flights yet). Background and hypotheses are in `docs/plans/attitude-lowfreq-tracking-plan.md`. This section is a shorter summary; the Japanese section above is the full procedure.

## 1. Overview

| Experiment | Content | Command |
|------------|---------|---------|
| E1 | Sine/multisine added to the tilt setpoint in ALT_HOLD at 0.8 m (decides H7: bias of the hand-swept analysis) | `sf sysid tilt-excite` |
| E2 | Re-identify the rate loop per axis with the current gains (H4: b drops by 20% or more from roll 65384) | `sf sysid rate-excite`, `sf sysid rate-fit` |
| E3 | Compare current POS_HOLD gains with a candidate (default: position Ti 10 s), current - candidate - current, 60 s or more each | `param set` (CLI) |
| E4 | Short E1 on each of the 4 vehicles (0.1 Hz 2 deg and 0.5 Hz 3 deg, roll and pitch) | `sf sysid tilt-excite` |

Order: E1, E2, E4, E3.

## 2. Common items

| Item | Procedure |
|------|-----------|
| Safety | Net or soft floor, people outside the area. Start each run at 3.8 V or more; land at 3.5 V (the firmware low-battery warning is `safety.battery.low_v` = 3.4 V, `params.cpp:1012`). Area at least 4 m x 4 m for the 0.05 Hz run, 3 m x 3 m otherwise. Abort by moving a stick if within 1 m of an obstacle or drifting more than 1.5 m |
| Abort | `sysid tilt` blocks until the run ends, so UDP `emergency`/`land` are not processed. Move any RC stick (the signal fades out in 0.25 s and stops) or disarm. Keep the RC in hand |
| Takeoff | The API takeoff is POS_HOLD, which `tilt` refuses (`error tilt: ALT_HOLD only`). The pilot takes off with the RC in ALT_HOLD and hovers at 0.8 m with neutral sticks |
| Before flight | Save `param list` (file name with date and vehicle ID); `param get` rate (roll/pitch kp, ti, td), attitude and position gains and record them (stored NVS values may differ from defaults: on 2026-07-17 roll Kp was 1.269e-3 and Td 0.02, defaults 1.0e-3 and 0.002); `param set attitude.trim.learn 0` (the trim learner would treat the commanded tilt and resulting acceleration as drift; do not `param save`); record vehicle ID (`mac` command, `sf log info` `Vehicle:` line), battery voltage at start and end, room size, floor texture, temperature |
| Logging | Start `sf log wifi -d <seconds> -o logs/<name>.sflog.zip` before each test (duration = test length + about 20 s). Name: `<date>_<vehicleID>_<exp>_<axis>_<freq>Hz_<amp>deg_<n>` with `p` for the decimal point; keep an `index.csv` mapping file to condition and result |
| Data location | `analysis/datasets/attitude_lowfreq_YYYYMMDD/` |

## 3. E1 tilt sine test

Horizontal travel (peak to peak) from `x = g*theta / (omega * sqrt(omega^2 + k_d^2))`, `k_d` about 0.6 /s: 0.05 Hz 1 deg 1.6 m, 2 deg 3.2 m, 3 deg 4.8 m; 0.1 Hz 1 deg 0.63 m, 2 deg 1.25 m, 3 deg 1.9 m; 0.2 Hz 3 deg 0.6 m; 0.5 Hz and 1 Hz at 3 deg: 0.1 m or less.

| Run | Frequency | Peak | Duration | Capture `-d` |
|-----|-----------|------|----------|--------------|
| 1 | 0.05 Hz | 1.5 deg | 60 s | 80 s |
| 2 | 0.1 Hz | 2 deg | 40 s | 60 s |
| 3 | 0.2 Hz | 3 deg | 25 s | 45 s |
| 4 | 0.5 Hz | 3 deg | 14 s | 35 s |
| 5 | 1 Hz | 3 deg | 9 s | 30 s |
| 6 (optional) | multisine 0.1, 0.2, 0.5, 1 Hz | 3 deg peak | 60 s | 80 s |

```bash
sf log wifi -d 60 -o logs/20261101_A1B2_E1_roll_0p1Hz_2deg_1.sflog.zip     # terminal A
sf sysid tilt-excite --axis roll --waveform sine --freq 0.1 --amp 2 --dur 40  # terminal B
sf sysid tilt-excite --axis roll --waveform multisine --freq 0.1,0.2,0.5,1 --amp 3 --dur 60
```

Roll first, then pitch; repeat each condition at least twice. Analysis: `sine_fit.py` (ratio and phase of estimator tilt over setpoint per frequency) and `loop_signals_plot.py` (I terms, clamp flags) in `analysis/scripts/attitude_lowfreq_20261029/`.

| Result | Reading |
|--------|---------|
| Ratio 0.9-1.1 at 0.05-0.2 Hz | Supports H7 (bias of the manual-sweep analysis) |
| Ratio stays 0.5-0.7 | Rejects H7; check clamp flags and I terms (H3) and gyro integration (H1); compare setpoint used vs `angle_ref` (H2) |

## 4. E2 rate-model re-identification

```bash
sf log wifi -d 30 -o logs/20261101_A1B2_E2_roll_chirp_25dps_1.sflog.zip
sf sysid rate-excite --axis roll --takeoff --land
sf sysid rate-fit logs/20261101_A1B2_E2_roll_chirp_25dps_1.sflog.zip --axis roll --plot -o rate_fit_A1B2_roll.json
```

Repeat for pitch. The BMI270 gyro is set to ODR 1600 Hz, performance filter mode (OSR4), +-2000 deg/s (`bmi270_wrapper.hpp:119-122`); the IMU task reads it at 400 Hz with no additional software low-pass found. The fitted dead time L includes the sensor delay (b, T and L are fitted together from a 5 ms initial value, `rate_sysid.py:248-250`); the sensor delay cannot be separated. Judgement: b dropping 20% or more from roll 65384 supports H4. Coherence below 0.6 means the excitation was too weak.

## 5. E3 POS_HOLD candidates

Sequence: current, candidate (`param set position.pos.ti 10`), current (`param set position.pos.ti 5`, or the recorded value). Do not `param save`. Wait 15 s after each switch, then hold 60 s or more at the same place and in the same battery range (restart with a fresh battery if a run would start below 3.8 V). Other candidates: see the loop-shaping README in `analysis/scripts/poshold_loopshape_20261029/`; the coordinator will list the final set. Metrics: position RMS, tilt-command RMS around 1 Hz, presence of a sustained 0.2-0.5 Hz oscillation. If oscillation grows, switch to ALT_HOLD with the RC at once. Log names: `<date>_<vehicleID>_E3_<cur|posTi10>_<n>`.

## 6. E4 per-vehicle

On each of the 4 vehicles run E1 at 0.1 Hz 2 deg (40 s) and 0.5 Hz 3 deg (14 s) for roll and pitch, once each. Write a serial number on each vehicle and fill in a table: serial number, vehicle ID label, `sf log info` `Vehicle:` value, notes.

## 7. What to bring back

| File | Script |
|------|--------|
| E1 / E4 bundles | `loop_signals_plot.py`, `sine_fit.py` (`analysis/scripts/attitude_lowfreq_20261029/`) |
| E2 bundles and `rate_fit_*.json` | `sf sysid rate-fit` (already run) |
| E3 bundles | `analysis/scripts/poshold_loopshape_20261029/` (`run_analysis.py`, in progress) |
| `param list` per vehicle, `index.csv`, `environment.md` | Used as inputs and as the record of conditions |
