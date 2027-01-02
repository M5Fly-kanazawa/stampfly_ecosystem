# StampFly vehicle 操作マニュアル / Operation Manual

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../../../docs/setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

### このドキュメントについて

vehicle ファームウェアの**起動シーケンス・LED/音の意味・コントローラ操作・ペアリング手順・
CLI コマンド**をまとめた実機運用マニュアル。UI（LED/ブザー）と操作系は旧 vehicle ファームを踏襲する。

### 対象読者

実機（M5StampFly）を起動・操作する人、ブリングアップ（development_roadmap Phase 2/3）を行う人。

### 安全上の注意

- **モータ単体テスト（CLI `motor`）は必ずプロペラを外すか機体を保持して行う。**
- ARM/離陸は周囲の安全を確認してから。**ACRO/STABILIZE 飛行中・地上**はコントローラの DISARM（または機体ボタン）で即停止。**ALT_HOLD/POS_HOLD 飛行中**の DISARM は自動着陸（緩降下）になるため、即停止したいときは**もう一度 DISARM**（または緊急停止）する。

## 2. 起動シーケンス

電源 ON 後、ファームは Phase 0〜5 を順に実行し、LED と音で状態を知らせる。

### 起動フェーズと LED/音

| 段階 | 内容 | StampS3 LED（状態, GPIO21） | 音 |
|------|------|---------------------------|-----|
| Phase 0 | NVS 初期化 | — | — |
| Phase 1 | BSP（sf_board）: I2C/SPI/LEDC バス | — | — |
| Phase 2 | Pub-Sub トピック初期化 | — | — |
| Phase 3 | パラメータ読込（NVS or 既定） | — | — |
| Phase 4 | 17 タスク起動 → NotifyTask 起動 | **白 常灯**（INIT） | **startTone**（ドミソ: C5→E5→G5）|
| Phase 5 | アプリフック `sf::app::start()`（自作アプリの追加タスク起動。アプリ無しなら何もしない） | — | — |
| — | INIT → IDLE_GROUND（IMU が有効値を出す）| 白 → 緑/マゼンタへ | — |
| 校正 | 起動バイアス校正（静止確認済 2.5 秒分を平均。動かすとやり直し）| **マゼンタ 低速点滅** | （無音）|
| 完了 | 校正完了 → ARM 可能 | **緑 常灯** | **readyTone**（ピッ×3）|
| ペア | 未ペアなら自動ペアリング待機 | **青 高速点滅** | **pairingTone**（C5→G5）|

**ポイント:**
- 起動音（ドミソ）が鳴り**白点灯**＝電源 ON・初期化開始。
- **マゼンタ点滅中は静止**（バイアス校正中）。動きを検出すると蓄積を破棄してやり直すため、機体を置いて LED が緑になる（＋ピッ×3）まで待つ。
- **緑常灯＋ピッ×3**＝校正完了・ARM 可能。
- **青高速点滅**＝送信機を探索中（ペアリング待ち、§5 参照）。
- Critical なハード故障時は同じ StampS3 LED が**赤 高速点滅**して停止する（sf_board の致命停止経路）。

## 3. LED / 音 リファレンス

LED は**2 チャネル**に分かれる:

| チャネル | LED | 役割 |
|---------|-----|------|
| **モード色** | 本体 LED（基板の表裏 ×2、常に同一表示） | フライトモードの色。**常に実モード**を表示: 地上（DISARM/ARM とも）＝常灯、飛行中＝低速点滅 |
| **システム状態** | StampS3 内蔵 LED（GPIO21 ×1） | INIT/校正/ペアリング/IDLE/ARMED/離陸/着陸などの状態表示 |

基板の表裏は機体姿勢でどちらかが見えなくなるため同一表示とし、StampS3 LED を独立した状態表示に使う。

StampS3A を載せた機体では、内蔵 LED の電源を GPIO38 で入れる（High で入る）。ファームは LED の初期化のときに GPIO38 を High にする。StampS3（A の付かない版）では LED の電源は常に入っている。

### モード色（本体 LED, GPIO39×2）

| モード | 色 | 地上（DISARM/ARM とも） | 飛行中 |
|--------|-----|------------------------|--------|
| ACRO | 青 | 常灯 | 低速点滅 |
| STABILIZE | 黄緑 | 常灯 | 低速点滅 |
| ALT_HOLD | オレンジ | 常灯 | 低速点滅 |
| POS_HOLD | マゼンタ | 常灯 | 低速点滅 |
| （INIT 中）| 白 | 常灯 | — |
| **低電圧**（最優先）| シアン | 高速点滅 | 高速点滅 |

地上での ARM/DISARM の区別は StampS3 LED（下記: ARMED_GROUND＝緑低速点滅、IDLE_GROUND＝緑常灯）が担う。

- **モード変更は地上（DISARM/ARM 中）でも受理される**（仕様）。スイッチを切り替えると実モードと LED が即座に変わる。
- ALT_HOLD/POS_HOLD で ARM してもプロペラは回らない（制御器が接地中の推力をゼロに遮断）。これらのモードの飛行開始は**自動離陸**（下記 §4）。

### システム状態（StampS3 内蔵 LED, GPIO21）

優先度は上から（上位が下位を上書き）: 低電圧 > **ARM 中の下向き ToF 出力停止（手動飛行の警告）** > ペアリング > ARM 阻害表示（地上のみ。傾き不一致 / 待機 / 下向き ToF 出力停止）> 飛行状態。

| 状態 | 色 | パターン |
|------|-----|---------|
| 低電圧（電池電圧が `safety.battery.low_v` 以下）| シアン | 低速点滅 |
| ペアリング中（探索中）| 青 | 高速点滅 |
| **傾き不一致**（地上で姿勢推定が重力とずれている。**持ち上げて水平な地面に置き直す**）| **赤** | **低速点滅** |
| **待機**（地上。校正中〔**静止するまで完了しない**〕・傾き判定待ち〔リセット/DISARM 後の約 1 秒〕・モータテスト後の再水平化待ち〔約 1.5 秒〕。**動かさず待つ**）| マゼンタ | 低速点滅 |
| **下向き ToF 出力停止**（地上。高度センサ〔ToF〕が新しい測定値を出さない、または出力が戻った後に推定器が取り込み直す前〔約 1 秒〕。**センサを確認し、電源を入れ直す。復帰後も約 1 秒待つ**）| **黄** | **高速点滅** |
| **下向き ToF 出力停止**（ARM 中。新しい測定値が来ない・空中で無効な測定値だけが続く〔飛行中は 0.5 秒、離陸中は 5 cm 上がってから 0.15 秒（上昇量が見えないときは、離陸の開始から 2 秒たったとき）〕・復帰後に推定器が取り込み直す前〔約 1 秒〕。**ACRO・STABILIZE では強制着陸されない**ので自分で着陸させる。ALT_HOLD・POS_HOLD では自動で着陸に入る。本体 LED・MCU LED の両方）| **黄** | **高速点滅**（警告音も鳴る）|
| INIT（初期化中）| 白 | 常灯 |
| IDLE_GROUND（校正済・ARM 可）| 緑 | 常灯 |
| IDLE_HELD（手持ち検出）| シアン | 高速点滅 |
| ARMED_GROUND（ARM 済・地上）| 緑 | 低速点滅 |
| TAKEOFF（離陸シーケンス）| 白 | 高速点滅 |
| FLYING（飛行中）| 緑 | 常灯 |
| LANDING（着陸シーケンス）| オレンジ | 低速点滅 |
| Critical ハード故障（停止）| 赤 | 高速点滅 |

赤の**低速**点滅（傾き不一致＝置き直せば復帰）と赤の**高速**点滅（Critical 故障＝停止、または autotune 失敗の合図）は別物。緑常灯（IDLE_GROUND）は ARM 前判定を全て通過＝ARM 可能を意味する。

### イベント → 音（ブザー）

| イベント | 音 | 音列 |
|---------|-----|------|
| 起動 | startTone | C5→E5→G5（ドミソ）|
| 校正完了（ARM 可能）| readyTone | C5 ×3（ピッピッピッ）|
| ARM | armTone | E5→G5（上昇）|
| DISARM | disarmTone | G5→E5（下降）|
| ペアリング開始 | pairingTone | C5→G5 |
| 低電圧警告 | lowBatteryWarning | A4 …（繰返し）|
| エラー（フェイルセーフ）| errorTone | C4（長く低い）|
| **ARM 拒否**（ARM 操作が ARM 前判定で拒否された。理由の別なく同じ音。理由は LED と CLI `status` の `prearm` 行）| errorTone | C4（長く低い）|

ブザーは CLI `sound off` で無効化できる（NVS 保存）。LED 輝度は `led <0-255>`。

## 4. コントローラ操作

コントローラ（送信機）は固定ファーム。機体は SSOT プロトコル（`protocol/spec/messages.yaml` の
ControlPacket 14B）に準拠してデコードする。**操作は旧 vehicle と同一。**

### スティック割当

スロットルは**バネ復帰式**（離すと中央 raw 2048 に戻る）。**モードで解釈が変わる**:

| スティック | 役割 | 値（12bit ADC, 中央2048）|
|-----------|------|------------------------|
| スロットル（STABILIZE/ACRO）| 推力 | 中央2048=推力0（離すと降下）、上端4095=最大。上半分のみ使用（下半分は0クリップ）|
| スロットル（ALT_HOLD/POS_HOLD）| 目標高度を上下 | **中央2048=現在高度ホールド**、上=上昇（`altitude.climb_rate`）、下=降下（`altitude.descent_rate`）。対称。|
| ロール | 左右傾斜 | 中央2048、±でロール |
| ピッチ | 前後傾斜 | 中央2048、±でピッチ |
| ヨー | 旋回 | 中央2048、±でヨーレート |

中央付近はデッドバンド（±0.05）で 0 に丸める。記録（2026-11-22 の飛行）では、ヨースティックが操作されていないのに不感帯のあとの値が約 −0.02（−0.0198〜−0.0234）で、不感帯の前に戻すと中央から約 7 % ずれていた計算になる（ロールとピッチは 0 だった）。このずれの原因（送信機のスティックの中央、ADC の値、較正のどれか）は未確認。ヘディングホールドはこの程度のずれを中立とみなす（|yaw| < 0.03）。

### ARM / DISARM

| 操作 | 動作 |
|------|------|
| コントローラの ARM スイッチ ON（flags bit0 立ち上がり）| IDLE_GROUND → ARMED_GROUND（ARM）。校正完了・電圧正常が条件 |
| DISARM 操作（地上 / TAKEOFF 中 / ACRO・STABILIZE 飛行中）| → IDLE_GROUND。**即カット**（モータ停止）|
| DISARM 操作（**ALT_HOLD/POS_HOLD で飛行中**）| → **自動着陸**（FLYING → LANDING）。空中でモータを切らず緩降下（0.3 m/s）で接地し、接地検出で本当の DISARM。**着陸中にもう一度 DISARM すると即カット（中断）** |
| 機体ボタン クリック（地上）| ARM/DISARM トグル（飛行中のクリックは無視）|
| CLI の `arm` / `disarm` / `emergency`（USB・WiFi。下の CLI コマンド一覧）| `arm`: IDLE_GROUND → ARMED_GROUND（**STABILIZE・ACRO のときだけ**。ALT_HOLD・POS_HOLD は ARM で自動離陸が始まるので拒否）。`disarm`: 送信機の DISARM と同じ規則（地上・TAKEOFF・ACRO/STABILIZE の飛行中は即停止、ALT_HOLD/POS_HOLD の飛行中は 1 回目が自動着陸）。`emergency`: どの状態でも即停止 |

**DISARM の原則:** DISARM の明示の要求（送信機の ARM ボタン押下・API・CLI）は、どの入力源から来ても、誰が ARM したかを問わず、armed の状態であれば常に受理する（CLI で ARM した機体を送信機で、送信機で ARM した機体を CLI で止められる）。機体ボタンのクリックだけは、飛行中は無視する（誤タップでモータを切らないため）。

**ARM できない時**: ARM 操作（RC ボタン・機体ボタン・API）が拒否されると**エラー音（errorTone）が 1 回**鳴り、拒否中は LED が理由を示す（赤低速点滅＝傾き不一致、マゼンタ低速点滅＝待機、青高速点滅＝ペアリング中、シアン低速点滅＝低電圧、黄高速点滅＝下向き ToF 出力停止）。CLI `status` の `prearm` 行は `prearm  : ready` または `prearm  : BLOCKED (tilt mismatch - place level)` のように理由を 1 行で示す（WiFi CLI でも可）。拒否の対象: 校正中（マゼンタ点滅）・低電圧/USB 給電・**ペアリング中**・ベンチ用モータテスト中/テスト後の再水平化待ち（約 1.5 秒）・**下向き ToF（高度センサ）の出力停止のエピソード中**（新しい測定値が 0.3 秒以上来ない、空中で無効な測定値だけが続いた〔飛行中は 0.5 秒、離陸中は 5 cm 上がってから 0.15 秒（上昇量が見えないときは、離陸の開始から 2 秒たったとき）〕、または出力が戻っても推定器がまだ ToF を取り込み直していない〔測定値が 1 秒以上途切れず届き、かつ推定が ToF と 10 回連続で一致するまで、復帰の約 1 秒後〕。**ACRO を含む全モードで拒否**。測定値が「届いた」だけでは許可されない）（`ARM rejected: downward ToF is silent (理由)`、CLI `prearm  : BLOCKED (downward ToF silent / not re-acquired - ...)`。飛行中に出力停止した場合は、**ALT_HOLD・POS_HOLD・自動離陸では上昇を中止して自動で着陸する**（降下は高度を使わずに降りる。**推力の上限は、機体を支えていた推力（支持推力。加速度計で較正する）の 0.95 倍で、重さより小さいので、機体は上昇できない**。降下は、速度を 0.4 m/s に保つ速度制御ではなく、実質は**推力の上限による一定の下向き加速度（約 0.05 g = 0.49 m/s²）の降下**で、降りるほど速くなる（1.2 m の高さから約 1.1 m/s で接地する）。加速度計から推定した鉛直速度（最後のリセットから 2 秒だけ採用する）は、上昇を止める（推力を下げる）ためと降下の最初の加速のために使い、降下が速すぎても、推力を上限より上げて止めには行かない（機体が上昇しうるため）。さらに、降下が 5 秒続いたら推力を絞り始め、8.3 秒でゼロにする。接地は加速度計: 2 g 超の衝撃のあと 0.25 秒間、加速も降下もしていなければ着陸完了、または床が機体を支えている状態（推力が支持推力の 0.7 倍未満なのに加速度計が 1 g を示す）が 0.5 秒続けば着陸完了。ただし通常は 3 G の衝撃カットが先に働いて DISARM する（アラートの種別は ToF 出力停止中の LANDING では非常にならず、接地として扱う）。LANDING に入ってから 10 秒たち、かつ ToF の出力停止が 5.5 秒続いても接地を検出できないときは、時間切れで着陸完了とし、モータを止める（この時点で推力はすでにゼロで、機体は接地しているか自由落下中。ToF のサンプルが届いたまま 10 秒を超えた LANDING の後に止まったときも、少なくとも 5.5 秒は降下させてからモータを止める）。接地速度は SILS の実測（較正前の支持推力などの改修。場面が成立した 870 本）で、センサノイズなしの最大が 0.89 m/s（離陸直後に出力停止した場合）、ホバー中の出力停止で 0.93〜1.02 m/s、手動上昇中で 1.19 m/s、センサノイズ n2 の最悪が 2.04 m/s と、通常着陸の約 0.3 m/s よりずっと速いので、屋外や人の近くでは避ける。ALT_HOLD・POS_HOLD ではスティックで上げても高度 1.2 m で止まる（高度上限。自動離陸は 0.5 m）ので、落下距離は 1.2 m までに抑えられる。SILS の値で実機は未検証）。**ARMED_GROUND（ARM 済みで地上）で ToF が出力停止したときは、モードを問わず自動で DISARM する**（機体は飛んでいないので、飛ばさない）。**ACRO・STABILIZE では強制着陸せず**、本体の LED（2 系統）が黄の高速点滅になり警告音が鳴るので、パイロットが自分で着陸させる。出力停止中は ALT_HOLD・POS_HOLD への切り替えも拒否され、CLI `status` に `modeblock: REFUSED (...)` と `tof     : SILENT - 理由 ...` が出る。**飛行中に拒否したスイッチは「消費」される**: ToF が復帰しても自動では ALT_HOLD・POS_HOLD に切り替わらないので、復帰後（黄の点滅が消えてから）にスイッチを入れ直す。地上で拒否した切り替えは、エピソードが終わると自動で適用される）・**地上で姿勢推定が重力とずれている間**（`ARM rejected: attitude estimate disagrees with gravity`）は ARM 拒否（CLI `status` API `takeoff` の ARM が拒否されたときは、`takeoff` のために切り替えた飛行モードを元に戻す（拒否された離陸は何も残さない。戻さないと、送信機の電文が届いていない状態で機体のボタンから ARM したときに、POS_HOLD の自動離陸が手の下で始まる）。
で確認可）。ずれは IDLE_GROUND 中に自動で（滞在ごとに1回）推定器リセットで再水平化される。起動・リセット直後は判定に約 1 秒かかり、その間は `ARM rejected: attitude check not passed yet` で拒否される。ずれが残る（機体が傾いて置かれている等）場合は、LED が**赤の低速点滅**になる。機体を持ち上げて水平な地面に置き直す（置き直しで再校正される）。リセット/DISARM 直後の約 1 秒（傾き判定待ち）とモータテスト後の約 1.5 秒（再水平化待ち）は**マゼンタの低速点滅**で、動かさずに待つと緑に戻る。

**地上での自動 DISARM**: ARM したまま地上（ARMED_GROUND）でプロペラを回し続け、モータ振動で姿勢推定が重力方向から約 10° 以上ずれて 0.5 秒続くと、機体は自動で DISARM（モータ停止）し、ブザーが DISARM 音を鳴らす（ログ: `Disarmed on ground: attitude estimate disagrees with gravity`）。ACRO/STABILIZE ではスロットルを上げれば状態に関係なく浮くため、傾いた推定で離陸させないための措置。DISARM 後は推定器をリセットして再水平化する（再校正はしない）。判定が通るまでの約 1 秒は ARM できない。しきい値は暫定（`safety.tilt_check.max_deg/persist_s/lpf_s`）。


### フライトモード切替（flags）

| flags ビット | モード | 制御 |
|-------------|--------|------|
| （なし）| STABILIZE | 姿勢安定（既定）|
| bit2 = MODE | ACRO | 角速度制御 |
| bit3 = ALT_MODE | ALTITUDE_HOLD | 高度保持 |
| bit4 = POS_MODE | POSITION_HOLD | 位置保持 |

**優先順位: POS_HOLD > ALT_HOLD > ACRO > STABILIZE**（複数立っていれば上位を採用）。

#### ヘディングホールド（STABILIZE 以上）

ヨースティックが中立の間、離した瞬間の機首方位を自動保持する（推定ヨー角への P ループ。地磁気不要）。ヨー外乱があっても向きが流れず、振られても元の方位へ戻る。ヨースティックを動かすと即解除（パイロット優先）、次に中立へ戻した方位を再捕捉する。ACRO では無効（純レート制御）。

| パラメータ | 既定値 | 意味 |
|-----------|--------|------|
| `attitude.yawhold.kp` | 3.0 | 方位 P ゲイン [1/s]。**0 で機能無効** |
| `attitude.yawhold.rate_max` | 2.0 | 補正回頭率の上限 [rad/s] |

#### ヨーの角速度 PID の微分時間（`rate.yaw.td`、2026-11-22 に既定値を 0 へ変更）

| パラメータ | 既定値 | 意味 |
|-----------|--------|------|
| `rate.yaw.kp` | 8.03e-4 | ヨーの角速度の比例ゲイン [N·m/(rad/s)]（変更なし）|
| `rate.yaw.ti` | 0.8 | 積分時間 [s]（変更なし）|
| `rate.yaw.td` | **0**（旧 0.01）| 微分時間 [s]。0 は微分項なし。0 より大きいと、ヨーのトルクが 200 Hz（1 標本ごとに符号が反転）で不安定になり、機体が振動して降下や姿勢が乱れうる（理由は `detailed_design.md` §4「ヨーの角速度 PID」）|
| `rate.yaw.max_torque` | 1.226e-3 | ヨーのトルクの上限 [N·m]（変更なし）|

**既に 0.01 を保存している機体の手順。** 既定値を変えても、本体の不揮発メモリ（NVS）に 0.01 が保存されている機体は 0.01 のままである（`param save` は全パラメータを書くので、保存操作をしたことがある機体はほぼ該当する。パラメータの版による自動移行の仕組みは無い）。確かめて直す手順（機体は DISARM、USB のシリアル、または WiFi の CLI）:

```bash
param get rate.yaw.td
param set rate.yaw.td 0
param save
```

**起動時の警告。** 保存済みの値が 0 でない機体は、起動のたびに、パラメータの読み込みの直後（シリアルと WiFi のログ）に次の警告を 1 行出す。値は自動では書き換えない（利用者が意図して設定した可能性があるため）。この警告が出たら、上の手順で 0 に直す。直して `param save` したあとの起動では出なくなる。

```
[WARN] Params: rate.yaw.td = 0.0100 s (default is 0): the yaw torque may oscillate at 200 Hz. Fix: 'param set rate.yaw.td 0' then 'param save'
```

`param get` が 0.01 と答えた機体だけ、2 行目と 3 行目を実行する。`param reset` は全パラメータを既定値へ戻す（学習済みのホバー推力補正なども失う）ので、`rate.yaw.td` だけを直すなら使わない。利用者が意図して 0.01 以外の値を設定している機体は、その値のままでよい。

#### 高さの制御のゲイン（2026-11-23 に既定値を 3 つ変更。下向き ToF の併合なしと対）

| パラメータ | 既定値 | 意味 |
|-----------|--------|------|
| `altitude.alt.kp` | **0.85**（旧 0.45）| 高さの位置ループの比例ゲイン [1/s] |
| `altitude.vel.kp` | **0.12**（旧 0.1）| 速度ループの比例ゲイン [N/(m/s)] |
| `altitude.vel.ti_hover` | **2.0**（旧 2.5）| 保持中の速度ループの積分時間 [s]。上昇・着陸の `altitude.vel.ti`（2.5 s）は変更なし |

下向き ToF（高さの距離センサ）の読みの遅れが約 220 ms から約 50〜75 ms になったこと（併合なし）と対の値で、**併合ありのままこの値を使うと位相余裕が 28 度まで下がる**（モデルの見積もり）。実機の飛行 1 回では、先に決めた合格の線のうち 2 つ（1.7 Hz の感度の上限、0.2 m の上昇の行き過ぎ 20 %）を割っており、保持の改善は証明できていない（`detailed_design.md` §4「高さの制御のゲイン」）。

**既に古い値を保存している機体。** オンボード学習（`attitude.trim.learn`・`hover.thrust.learn`、既定で有効）が、着陸が地上で終わるときに全パラメータを保存する（接地の衝撃での緊急 DISARM の後は保存されない）ので、変更前にそう着陸したことのある機体は 0.45 / 0.1 / 2.5 を保存しており、既定値を変えてもそのままである。そうした機体は、起動のたびに、パラメータの読み込みの直後（シリアルと WiFi のログ）に次の警告を 1 行出す（値は書き換えない）。

```
[WARN] Params: altitude gains alt.kp=0.450 vel.kp=0.100 vel.ti_hover=2.50 s include an old default (0.45 / 0.1 / 2.5); the defaults are now 0.85 / 0.12 / 2.0 (for the merge-off ToF). Fix: 'param set altitude.alt.kp 0.85', 'param set altitude.vel.kp 0.12', 'param set altitude.vel.ti_hover 2.0', then 'param save'
```

直す手順は、機体を DISARM した状態で、警告のとおりに 3 つを `param set` し、`param save` する（`param reset` は学習済みのホバー推力補正やトリムも既定に戻すので使わない）。意図して別の値にしている機体は、そのままでよい。3 つのうち 1 つでも旧い値のままなら警告が出る（0.45・0.1・2.5 を意図して選んだ場合も出る）。

### 離陸・着陸

| 操作 | 動作 |
|------|------|
| ARMED_GROUND でスロットルを上げる（>0.5）— STABILIZE/ACRO | **手動離陸**: スロットル＝推力。TAKEOFF → FLYING（ToF が空中検出で確定）|
| **ALT_HOLD/POS_HOLD で ARM する**（スロットル操作不要）| **自動離陸**: ARM 自体がトリガ。短いスプール（0.3秒, プロペラはまだ回らない）の後、**目標高度 0.5m まで**固定 0.3 m/s で上昇（**鉛直のみ自動**）。**上昇中も姿勢はパイロット操縦可** — スティック中立なら水平で真上、ロール/ピッチを倒せば上昇中も傾けて操縦できる（POS は発進点保持）。**0.5m 到達で完了**（行き過ぎでなく目標値 0.5m を保持）。**スロットルを一度中央（raw 2048=バネ静止）に戻すまで**スティックで高度を動かせない（再センターロック＝意図しない動作の防止。バネ式は離せば中央に戻り解除）。以降は 中央=保持/上=上昇/下=降下 |
| スロットルを下げる（ALT/POS, 中央より下）| その場から降下（中央で再び保持）|
| **DISARM（ALT/POS 飛行中）**| **自動着陸**: 緩降下で接地まで（FLYING → LANDING → IDLE_GROUND）。途中でもう一度 DISARM すれば即カット |

ALT/POS の自動離陸は**鉛直（高度）だけが自動**で、上昇中も**ロール/ピッチ/ヨーはパイロットが操縦できる**（スティック中立なら水平で真上）。**自動着陸（DISARM 起動）の降下も同じ — 降下中もロール/ピッチ/ヨーで操縦できる**（鉛直だけ自動降下）。**ただし POS_HOLD では、着陸の降下中もスティックは位置を動かす**（中立なら離陸点の保持目標を保ち、倒すと水平速度を指令して再配置する。STABILIZE のように傾きを直接指令しない）。この位置保持は高さ 0.08 m まで（それより下、または下向き ToF の出力停止中は、スティックの傾き、リンク途絶なら水平）。**着陸中のヨー: ヨースティックが中立なら、着陸に入った時点の機首の向きを保つ**（API の離陸・着陸でも同じ。スティックの中立のわずかなずれ — 送信機の中央が 5 % の不感帯から少し外れている場合 — では機首は回らない）。ヨースティックを意図して倒せば、その入力に従って回る。ただし**通信途絶のフェイルセーフ着陸**はパイロット不在のため古いスティックを使わない（リンク途絶を検出する）。POS_HOLD 以上では高さ 0.08 m まで中立のスティックで位置を保持して降り、それ以外は水平降下になる。送信機のない API だけの着陸も同じ。**飛行中に STABILIZE/ACRO から ALT_HOLD/POS_HOLD へ切り替えた場合も**、切替時の高度を捕捉し、再センターロックが掛かる（スロットルを中央に通すまで高度ジャンプしない）。

### 操作フロー全体

```
電源ON →（自動ペアリング待機: 青点滅）
  → コントローラをペアリングモードに → 成立（緑常灯）
  → 校正完了（ピッ×3, 緑常灯）
  → モードスイッチで飛行モード選択（本体LED が選択モード色で常灯）
  → ARM（armTone, 本体LED モード色常灯のまま / StampS3 が緑点滅に）
  → 離陸: STAB/ACRO=スロットルUP（手動）、ALT/POS=ARM で自動離陸（0.3 m/s で 0.5m まで。飛行中は本体LED 点滅）
  → 飛行中もモードスイッチで切替可（ACRO/STAB/ALT/POS）
  → スロットルDOWN / DISARM → 着陸 → IDLE_GROUND（緑常灯）
```

### Python からのプログラム飛行（Tello 風 API）

機体は UDP :8889 で Tello SDK 互換のテキストコマンドを受け付ける（`tools/stampfly_py/`）:

```python
from stampfly import StampFly
with StampFly("192.168.10.1") as fly:  # connect() = SDK モード（SoftAP は Tello 互換の 192.168.10.1）
    fly.takeoff()                       # POS_HOLD 自動離陸 → 0.5 m ホバー（手動離陸と統一）
    fly.forward(50); fly.cw(90)         # 各コマンドは「到達後」に返る
    print(fly.battery(), fly.height(), fly.attitude())
    fly.land()
```

| コマンド | 動作 |
|---------|------|
| `command` | SDK モード（これが全ての前提）|
| `takeoff` / `land` / `emergency` / `stop` | 自動離陸（POS_HOLD・0.5m、手動 RC と統一）/ 自動着陸 / 即時モータ停止 / その場停止 |
| `up/down/left/right/forward/back <cm>`、`cw/ccw <deg>`（1〜360）、`go <x> <y> <z> <speed>` | 相対移動（10〜300cm、目標合成・到達後 ok）。数が有限でない（`nan`・`inf`）・範囲外のときは `error out of range` |
| `battery?` `height?` `attitude?` `speed?` | クエリ |

**待機中のコマンド:** `takeoff`・`land`・移動・`flip` などは目的を達成するまで応答を返さずに待つが、その間も機体はコマンドを読み続ける（50 ms ごと）。待機中に `emergency` を送ると**待機の残りを待たず**モータを止め、待機していたコマンドは `error interrupted by emergency` を返す。待機中の `stop` は飛行中（FLYING）で誘導目標があれば即座に受理され（現在位置と向きで止まる）、待機していたコマンドは `error interrupted by stop` を返す。`takeoff` / `land` / `flip` の待機中は飛行中でない（または FLIP 中）ため `stop` は通常どおり拒否され（`error not flying or guidance released ...`）、待機は続く。`takeoff` の待機中に届いた `land` は、他のコマンドと同じく後回しになり、離陸が終わってから実行される（機体が TAKEOFF の間は着陸に入らない。床の上で始めた着陸は機体を浮かせうるため）。`takeoff` の待機に入った直後の、状態がまだ IDLE_GROUND の短い間（ARM の直前）に届いた `land` も同じく後回しになる。`takeoff` の待機の外（例: RC の ARM が始めた自動離陸の最中）で TAKEOFF に届いた `land` も、TAKEOFF を抜けるまで保留してから実行される（以前は `error land timeout` を返した）。**例外は、高度モード（ALT_HOLD / POS_HOLD）で、モータが床の上で回り始めたところ（ARMED_GROUND）に届いた `land`** で、即時にモータを止める（`land` は `ok`、後回しにされていた行は `error cancelled by land` で捨てられる）。手動モード（ACRO / STABILIZE）の ARMED_GROUND では `land` を受け付けず `error not flying` を返す（手動モードは、スロットルだけで浮けるため）。それ以外のコマンドは待機が終わってから到着順に実行される（従来どおり）。実機での遅延は未確認（SILS では注入からモータ停止まで 40 ms）。 移動・回頭・`go`・`flip`・`sysid` の待機中に、機体が飛行中でなくなった（パイロットの DISARM や着陸、フェイルセーフの着陸）ときは、待機をタイムアウトまで続けず `error flight ended` を返す。**DISARM はどの経路でも最優先（後回しの行の取り消し）:** 機体が ARM された状態（ARMED_GROUND・TAKEOFF・FLYING・LANDING・FLIP）から地上へ戻ったら、原因が何であっても（送信機の DISARM・機体のボタン・CLI の `disarm` / `emergency`・API の `emergency` / `land`・フェイルセーフ・離陸の自動中止・着陸の完了）、その時点で後回しの列に並んでいる行を全て実行せずに捨て、それぞれの送信元へ `error cancelled: flight ended` を返す（API の `emergency`・受理された `stop`・ARMED_GROUND の `land` が捨てるときだけは、`error cancelled by emergency` / `error cancelled by stop` / `error cancelled by land` を返す）。後回しの `takeoff` が DISARM の後にまた ARM して離陸したり、後回しの移動が DISARM の後に実行されたりしないためである。待っていた `takeoff` は `error takeoff aborted` で終わる。**止まった後に届いた新しい行は通常どおり受け付ける**（姿勢確認が通った後なら、新しい `takeoff` は離陸する）。ただし、飛行が終わるのが LANDING（着陸の途中）で、地上に戻る前に後回しの行が実行される場合（離陸の中止が LANDING で終わるとき）は、その行は機体の状態に応じた通常の応答を返す（例: `takeoff` は `error not on ground`）。**`emergency` は `command` を送っていなくても受け付ける**（モータを止める最後の手段。他のコマンドは従来どおり `error not in command mode`）。

**浮かないときの自動離陸の扱い（ALT_HOLD / POS_HOLD の ARM 起動、API `takeoff`）:** 浮けない機体（モータが弱すぎる・電池が減っている）の扱いは、高度センサ（ToF）が床の上で何を返すかで 2 通りになる。(1) ToF が床の上で**有効な低い値**（5 cm 以下）を返し、その値が増えないまま離陸の開始から 5 秒（`kAutoTakeoffNoLiftAbortUs`）たつと、機体は離陸を中止して **DISARM（モータ停止、IDLE_GROUND）** する（ログ `Auto-takeoff aborted: the healthy ToF has shown the craft on the floor for 5000 ms`）。この間、制御器が目標高度を捕捉したと言っても TAKEOFF のまま保つ（床の上で FLYING にしない）。この保持は、一度証拠が立ったら、機体が床を離れたと ToF が示すまで続く（帯の外へ外れた 1 つの読みでは解けない）。解けるのは、有効な読みが 5 cm を超える状態が 1 秒続いたとき、または 15 cm を超える有効な読みが 1 つ来たとき。5〜15 cm の地面効果に留まる機体は、1 秒後に離陸が完了する（永久には保持しない）。ただし**実機の床では ToF が無効（status 254。実機ログ 3 本では離陸の最初の 0.19〜0.34 s）を返すのが普通なので、この経路が働くのは ToF が有効に読める床（マット、傾き）に限られる**。(2) ToF が床の上で**無効**を返す場合（実機の多くの床。最小距離 3 cm 未満では測れない）は、離陸の開始から約 2 秒 + 0.15 秒で ToF の出力停止として扱われ、ALT_HOLD・POS_HOLD では自動で**着陸に入る**。機体はまだ床の上にいるが、ToF なしの降下の推力は機体の重さより小さいので浮かず、床が機体を支えていると検出されるとモータが止まる。**したがって実機の床では、床の証拠による中止はほとんど働かず、ToF 無効の規則で LANDING になり、床の上で約 6 秒（SILS: LANDING の開始から 6.4 秒）、モータが支持推力（機体を支える推力）未満で回り続けてから止まる。** その間も機体は浮かないが、プロペラは回っているので手や物を近づけない。「証拠が無い」ことは中止の理由にしない: ゆっくり浮く機体（ToF の読みが増える）は中止されず、離陸を続ける。加速度計だけで「床を離れた」とは判定しない（ゆっくり浮く機体と床が支える機体を区別できないため）。もう一度飛ばすには ARM し直す前に、電池の残量とプロペラ・モータを確認する。**TAKEOFF の間の着陸要求:** API `land` は、TAKEOFF の間は着陸（LANDING）に入らない。`takeoff` の待機中に届いた `land` は後回しになり、離陸が完了すると（FLYING）実行される。離陸が中止された（上の (1)・(2)）ときは、(1) のように地上（IDLE_GROUND）へ戻って終わるなら、後回しの `land` は DISARM の規則で捨てられ `error cancelled: flight ended` を返す。(2) のように LANDING を経て終わるときは、後回しの `land` は機体がもう飛んでいないので `error not flying` を返す。`land` がモータの回り始め（ARMED_GROUND。API `takeoff` の直後の 0.3 秒ほど）に届いた場合は、降りる高さが無いので離陸の完了を待たず**即時にモータを止める**（DISARM）。`land` は `ok` を返し、待っていた `takeoff` は `error cancelled by land` を返す。TAKEOFF を LANDING で終わらせるのは、通信の途絶、電池の危険電圧（3.0 V 未満。健全な ToF が機体は床を離れたと示している〔5 cm を超える有効な高さを読んでいる〕ときだけ。示していないときは、床の上で始めた着陸が機体を浮かせうるので、すぐモータを止める〔DISARM〕。手動・自動のどのモードでも同じ。ToF が出力停止のときは LANDING）、ToF の規則（ToF 無効、ラッチした床の証拠が 5 秒たっても解けない）だけ。**TAKEOFF の間のパイロットの DISARM（ARM ボタンをもう一度押す）は、どのモードでも即モータ停止**（床の上で DISARM を着陸要求にすると、床にいる機体が浮き上がって空中でモータが止まりうるため。高度モードの DISARM が自動着陸になるのは FLYING の間だけ）。**手動（ACRO / STABILIZE）の離陸には、上の中止は適用しない**（スロットルはパイロットのもの）: ToF が床の上で無効を返す機体は、離陸の 2 秒 + 0.15 秒後に ToF の出力停止になり、床の上でも FLYING と表示されることがある（強制着陸はされない。パイロットがスロットルを握っているため）。

**API `takeoff` の結果と、その後の機体の状態:** 床を離れず中止された場合（上の (1) の DISARM、または (2) の自動の着陸）、`takeoff` は `error takeoff aborted` を返す。(1) ではそのとき機体は DISARM 済み（モータ停止）。(2) では床の上で着陸動作に入っており、床が機体を支えると検出されてモータが止まる（数 s かかる）。`error takeoff timeout`（12 秒）が出るのは、機体が床を離れたのに目標高度（0.5 m）を捕捉できないままの場合だけで、このときも離陸は取り消されず、機体は空中で TAKEOFF（制御器の時間切れの備え〔3 秒〕で FLYING へ進む）か FLYING のまま飛んでいる: 続けて `land` または `emergency` を送る。

**API `takeoff` が `ok` を返した後の高度:** `takeoff` は FLYING になった時点で `ok` を返す。機体が目標高度（0.5 m）に届かないまま、制御器の時間切れの備え（3 秒）で FLYING になった場合も `ok` を返し、そのとき機体が低い高度（例 0.2 m）にいても、保持する高度は自動離陸の目標高度（0.5 m）である（送信機の ARM で始めた離陸と同じ。機体はそこから 0.5 m まで上昇を続ける）。行き過ぎた後は目標へゆっくり戻る（SILS の弱い機体〔健全度 0.88〕では約 0.79 m まで行き過ぎ、整定に数十秒かかる）。続く `up` `down` `forward` などの移動は、この 0.5 m を基準に合成する。`stop` だけは、そのときの高度を保持する。

**API `takeoff` が `ok` を返した後の水平の位置:** 保持する水平の位置は、離陸の完了の瞬間の位置ではなく、**発進点**（高さ 0.15 m で推定器が位置・速度の固定を解いた点。床の点ではなく、それまでの水平の動きは推定に入らない）である（送信機の ARM で始めた離陸と同じ）。上昇中に流れた分は、`ok` の後に位置の制御が発進点へ戻す。続く移動は、この保持している点を起点にする。機体のログには、完了のとき 1 行 `Takeoff hold: target N .. E .. m ..., estimate N .. E .. m ..., target - estimate ..` が出る。

**システム同定（レートループ）:** ホバー中に `sysid <roll|pitch|yaw> <chirp|doublet> <amp_dps> <dur_s>` で1軸のレート目標に励振を加算できる（振幅は 0 より大きく 85.9 dps 以下、継続時間は 0 より大きく 10 s 以下。範囲外・有限でない数は `error out of range`。Airborne 限定。待機は `emergency`・`stop` で打ち切れる）。ホスト側は `sf log wifi` でキャプチャ → `sf sysid rate-fit` でプラント同定（b,T,L）→ `sf sysid rate-tune --wc <rad/s> --pm <deg>` で位相余裕・交差周波数仕様を満たす PID を自動算出（`param set` 行を出力）。励振飛行は `sf sysid rate-excite --takeoff --land` で自動化可。

**システム同定（鉛直の推力、2026-11-23）:** 高さ 0.7 m ほどでホバー中（ALT_HOLD か POS_HOLD。API の `up 20` などで上げる）に、総推力へ小さな信号を足して、推力 → 鉛直の加速度・高さの応答を記録に残す。`sysid thrust multisine <振幅%> <秒>`（0.4〜8.9 Hz の 8 本の正弦波。振幅は 0 より大きく 10 % 以下、長さは 2〜30 s）、`sysid thrust step <振幅%> <半周期秒> <回数>`（正負の段。振幅 × 半周期 ≤ 4.0 %·s、半周期 ≥ 0.2 s）、`sysid thrust stop`（取り消し）。振幅は推力のホバー値に対する割合。応答は `ok`、`error excitation rejected: <理由>`、`error excitation aborted: <理由>`、`error flight ended`。理由: `not_airborne`・`mode`・`busy`・`amplitude`・`duration`・`step_limit`・`battery`・`height`・`tof`・`tilt`・`not_settled`（開始時）、`height_window`・`height_error`・`stick`・`cancelled`・`flight_ended`・`preempted`（実行中）。開始の条件は高さ 0.35〜0.9 m、電池 3.8 V 以上、ToF 有効、傾き小、誘導が静止（待機 5 s 以内に高さの目標からのずれ 0.05 m 以下・鉛直速度 0.1 m/s 以下）。実行中に高さが 0.25〜1.05 m の外、高さの目標から 0.15 m 超のずれ、ToF の無効、傾き 0.2 rad 超、モードの変更、送信機のスティックの操作、電池 3.6 V 未満、取り消し、着陸・DISARM で、0.25 s かけて 0 に戻して打ち切る（DISARM・`emergency` では即時）。取得は別の端末の `sf log wifi`、解析は `sf sysid thrust-fit <記録>`、一連の飛行は `sf sysid thrust-excite`。例: `takeoff` → `up 20` → `sysid thrust multisine 5 20`。

**オンボード自動チューン:** ホバー中に `autotune <roll|pitch|yaw> [ωc rad/s] [PM deg]`（既定 25/60）で、機体が単独で ①ステップドサイン9点掃引（2〜35Hz）②プラント同定 G(s)=b·e^{-Ls}/(s(Ts+1)) ③仕様を満たす PID 設計＋余裕の数値検証 ④**ライブ適用**（NVS 非保存 — 着陸後に確認飛行してから `param save`）を行う。安全判定: フィット残差・余裕誤差±5°・param 範囲・ゲイン跳躍 [1/4,4]× — どれかに掛かると**旧ゲインのまま** "error … gains unchanged" を返す。応答例: `ok kp=9.3e-04 ti=0.167 td=0.0056 wc=60.0 pm=50.0 gm=27.8`。

**安全則:** ①ペアリング済み送信機を中立で保持（スティックを動かすと API 誘導は即解除＝パイロット優先。モードスイッチはエッジ適用なので置いたままの位置は API を妨げない）②通信断フェイルセーフ（自動着陸）は API の下で常に有効 ③移動は1回 3m、目標高度は 0.2〜1.2m（高度上限 `kAltitudeCeilingM`）にクランプ。上限や距離を超える指示は、**クランプした値で実行し `ok` を返す**（移動は要求より短く、高さは上限で止まる。機体側のログに警告 `target altitude clamped to the 1.20 m ceiling` が 1 行出る）。

**宙返り（Flip）は既定で無効（`flip.enable` = 0）。** 実機での初回の宙返りが失敗し、原因を解析中のためである。無効の間は API `flip` が `error flip: disabled` を返し、FLIP ボタンも拒否される（機体側のログに `Flip button: rejected (Disabled)`）。有効にするのは、ネットを張った監督下の試験に限る: `param set flip.enable 1`（即時反映、再起動不要。NVS に保存するなら `param save`）、試験後は `param set flip.enable 0`。

**宙返り（Flip）:** `flip <l/r/f/b>` は ALT_HOLD/POS_HOLD・対地高度 **1.0m 以上**・ほぼ水平で定常・電池電圧 **3.6V 以上**（負荷時）・前回の flip から 2 秒以上のときだけ実行される（不成立時は `error flip: <理由>`）。機体に上向きセンサが無いため天井までの距離は判定できない — **開始高度 + 0.6m 以上の天井余裕は操縦者の責任**。屋内では最初はネットのある場所・高天井（目安 2m 以上）で1方向ずつ試し、電池残量に余裕がある状態で行うこと。実行条件・応答語彙の詳細は [`docs/architecture/tello-api-reference.md`](../../../docs/architecture/tello-api-reference.md) を参照。

**FLIP ボタン:** コントローラの FLIP ボタンでも同じ宙返りを起動できる（全 FLYING モード対応、ACRO/STABILIZE を含む）。方向はボタンを押した瞬間のロール/ピッチスティックの向きで決まる — 大きく倒している軸（閾値超）があればその方向、両軸とも中立に近ければ既定方向（工場出荷時 Right）になる。実行条件は API の `flip` と同じ。不成立で拒否されると**エラー音（errorTone）が 1 回**鳴り（機体側のログにも1行）、CLI `status` の `flip  ` 行が `flip    : ready` または `flip    : BLOCKED (not steady - hold still ...)` のように理由を示す。理由が一過性の「不安定（NotSteady: 傾き/角速度/速度が範囲外）」のときだけは即拒否せず、押してから **1 秒（`flip.button_wait_ms`、0 で即拒否）** の間、機体が落ち着くのを待ち、落ち着けばそのまま宙返りを始める（1 秒経っても落ち着かなければエラー音）。Disabled・高度不足・電池低下などはすぐ拒否される。ボタンを押し続けても再要求はされない — 1回の押下につき1回だけ要求し、次に起動するには離してもう一度押す。

## 5. ペアリング手順

機体とコントローラを1対1に束ね、複数機・複数送信機の混信を防ぐ。詳細は
[`pairing_plan.md`](pairing_plan.md) と、教室での取り違え対策の検討経緯は
[`docs/plans/pairing-methods-plan.md`](../../../docs/plans/pairing-methods-plan.md)。

### 手順

1. 機体の電源を入れる。**未ペアなら自動でペアリング待機**（青 高速点滅 ＋ pairingTone）。
   機体は自 MAC を含む PairingPacket を 500ms 周期で broadcast する。
2. **コントローラをペアリングモードにする**（CH1-13 をスキャンし、受信した機体を候補表に集める。
   最初の1通を採用するのではなく、候補が集まる間 LCD の一覧を更新し続ける）。
3. コントローラの LCD に候補（機体 MAC 下4桁 + チャンネル、受信強度順）が一覧表示される。利用者が
   一覧から機体を選んでボタンで確定すると、その機体宛に ControlPacket を送信する。
4. **機体は、自機宛（`drone_mac` が自 MAC の下3バイトと一致）の ControlPacket だけをペア候補に
   する。** 別の組のコントローラが別の機体を選んで送る電文は、この機体ではペア候補にならず棄却
   される（棄却数は `pair status` の `rejected` に積算される）。
5. 自機宛の電文の送信元 MAC を相手側として確定 → **Paired**（青点滅停止 → 緑常灯）。
   相手側の MAC は NVS に保存され、次回起動時に自動復元される。
6. 以降、相手側以外の送信機のパケットは破棄される（混信対策）。

### 機体 ID（ラベル、MAC 下4桁）

コントローラの候補一覧は各機体を「MAC 下4桁」（例 `A1B2`）で表示する。取り違えを防ぐため、
機体ごとにこの下4桁を印字したラベル（シール等）を本体に貼っておく。ラベルの値は USB CLI の
`mac` コマンド（`sf monitor` で接続）で確認できる:

```
> mac
MAC: XX:XX:XX:XX:XX:XX
Label: XXYY
SoftAP SSID: StampFly-XXYY
SoftAP BSSID: XX:XX:XX:XX:XX:ZZ (= MAC + 1, ESP32 rule)
```

起動時のログにも `Own MAC: .. Label: XXYY` の1行が毎回出力される（モニタを開いたまま電源を
入れれば確認できる）。

**関係式（ESP32 の仕様）:**

| 値 | 由来・関係 |
|----|-----------|
| 機体 ID（ラベル、コントローラの候補一覧、SoftAP の SSID `StampFly-XXYY` の末尾、Tello 互換 API の `sn?`） | ステーション側 MAC（ESP-NOW の送信元）の下 4 桁。**機体の識別子はこれ 1 つ** |
| SoftAP の BSSID（Wi-Fi スキャンで見えるアクセスポイントの MAC） | ステーション側 MAC + 1（末尾 1 バイト）。ESP32 は 2 つのインターフェースに同じ MAC を割り当てられないため、SSID の末尾（= 機体 ID）とは 1 違う |

### 再ペアリング / 解除

| 操作 | 動作 |
|------|------|
| 機体ボタン 長押し3秒（地上でも手持ちでも可）| 既存バインドを破棄して再ペアリング |
| CLI `unpair` | 同上（バインド破棄＋ペアリング再突入）|
| CLI `pair status` | 自 MAC/ラベル・PairingState・バインド済み相手側の MAC・棄却カウンタを表示（下記例） |

```
> pair status
own mac : XX:XX:XX:XX:XX:XX (label XXYY)
pairing : Paired
bound   : XX:XX:XX:XX:XX:XX
rejected: 3 (packets addressed to a different vehicle)
```

### 注意（重要）

- **複数組を同時にペアリングモードにしてよい。** 機体は自機宛の電文だけをペア候補にするため
  （上記手順4）、隣の組のコントローラが送る電文が原因で取り違えが成立することはない。
- ただし**コントローラの候補一覧には、電波が届く範囲の他機体のラベルも一緒に並ぶ**。一覧から
  選ぶ操作そのものは人手なので、**必ず自分の機体に貼ったラベルと一致する行を選ぶこと**。他の
  組のラベルを誤って選ぶと、その機体との間でペアリングが成立してしまう（機体側の宛先確認は
  「別の組が誤って選んだ場合」を防ぐものではなく、「何も選んでいない機体が誤って拾われる」こと
  を防ぐ仕組みである点に注意）。
- 最終確認は**機体の LED が緑色に変わること**（ペア成立の合図）。誤って別のラベルを選んで
  しまった場合は、選んだ側の機体の LED が緑になり、本来ペアリングしたかった自分の機体は青点滅
  のまま残るので気づける。

## 6. CLI コマンド一覧

USB シリアル（USB Serial/JTAG）で接続し、`stampfly>` プロンプトにコマンドを入力する。`help` で一覧、
TAB で補完。

### vehicle の現行コマンド

| コマンド | 引数 | 説明 |
|---------|------|------|
| `param` | `[list\|get <name>\|set <name> <val>\|save]` | パラメータ読み書き（範囲検証・NVS 保存）|
| `status` | — | 状態/モード/ARM・ペアリング・姿勢・高度・電池・センサ・400Hz ループの周期（`loop` 行）・制御値の有限性（`finite` 行）・内蔵メモリの空き（`heap` 行） |
| `sensor` | `[imu\|mag\|baro\|tof\|flow\|power\|all]` | センサ最新値表示 |
| `version` | — | ファーム名・ビルド日時 |
| `mac` | — | 自 MAC とラベル用の下4桁を表示（機体ラベル用） |
| `pair` | `[start\|status]` | ペアリング再突入 / バインド状態表示 |
| `unpair` | — | バインド破棄＋ペアリング再突入 |
| `sound` | `[on\|off]` | ブザー有効/無効（NVS 保存）|
| `led` | `<0-255>` | 本体 LED 輝度（NVS 保存）|
| `motor` | `[test <1-4> <0-100> [秒]\|all <0-100> [秒]\|stop]` | **モータ単体テスト（disarmed 限定・要プロペラ除去）**。M1=FR M2=RR M3=RL M4=FL。最後の引数で回転時間（秒、0.1〜60、省略時 2 秒）。例: `motor test 1 30 5`。講習用ファームでも使える |
| `arm` | — | ARM を要求する。**STABILIZE・ACRO のときだけ**受理（ALT_HOLD・POS_HOLD は ARM で自動離陸が始まるので `refused: the CLI arms only in STABILIZE or ACRO ...`）。ARM 前判定（較正・電圧・ペアリング・傾き・下向き ToF）は送信機・ボタンと同じ。**送信機の電文が届いていなくてもよい**。結果を 1 行で返す（`ok: armed (state ARMED_GROUND, mode STABILIZE)` / `refused: <理由>`）。ARM すると、機体はアイドル回転でモータが回る（プロペラ周りに注意） |
| `disarm` | — | DISARM を要求する。**誰が ARM したかを問わず**受理。地上・TAKEOFF・STABILIZE/ACRO の飛行中は即モータ停止、ALT_HOLD/POS_HOLD の飛行中は 1 回目が自動着陸（`ok: auto-landing started ...`）で、着陸中にもう一度打つと即停止（送信機の押し込みと同じ規則）。armed でなければ `no change: not armed` |
| `emergency` | — | どの armed の状態でも即モータ停止（自動着陸にしない）。`ok: motors stopped (state FLYING -> IDLE_GROUND)` |
| `mode` | `[stabilize\|acro]` | 飛行モードを選ぶ。引数なしは現在のモードを表示。**選べるのは `stabilize` と `acro` だけ**（ALT_HOLD・POS_HOLD は CLI から選べない）。送信機のモード調停と同じ `requestModeChange` を通る: 地上・ARMED_GROUND・FLYING で受理、TAKEOFF・LANDING・FLIP などでは拒否。**ARM 前の地上（IDLE_GROUND）では、送信機の電文が 1 度でも届いていれば、送信機のスイッチ位置に合わせ直されるので指定が戻ることがある**（`changed, then put back to ... by the transmitter's switch position`）。電文が 1 度も届いていなければ指定は残る。ARM 後は次のスイッチ操作まで残る。DISARM で地上に戻ると STABILIZE に戻る |
| `magcal` | `[start\|stop\|status\|save\|clear]` | 地磁気のハード/ソフトアイアン校正（下記手順）|
| `uwb` | — | UWB モジュールが測った距離・位置・測距とソルバの時間を表示（記録専用。`CONFIG_SF_ENABLE_UWB` のビルドにだけある。`docs/plans/uwb-positioning.md`） |
| `stack` | — | 全タスクのスタック使用量の表（単位はバイト）。**disarmed 限定**: ARM 中は `refused: stack scan briefly holds the scheduler — land/disarm first` で拒否する（名前でタスクを引くときスケジューラを短く止め、400 Hz のループを遅らせうるため）。読み方は下の「スタック使用量の見方」 |
| `reboot` | — | 再起動。**disarmed 限定**: ARM 中は `refused: reboot stops the motors — land/disarm first` で拒否する（再起動はモータを即座に止めるため。`param save` の ARM 中の拒否と同じ形）|

**下向き ToF の出力停止のときの `status` の行と `sensor tof` の 2 行目:**

| 表示 | 出る条件 | すること |
|------|---------|---------|
| `modeblock: REFUSED (...)` | 下向き ToF の出力停止中に ALT_HOLD・POS_HOLD への切り替えを要求して拒否されたときだけ出る（拒否された要求がなければ行そのものが出ない）。括弧の中は、地上なら「エピソードが終われば自動で適用される」、飛行中なら「要求は消費された: ToF が復帰してからスイッチを入れ直す」 | 地上: 待つ。飛行中: ToF の復帰後（黄の点滅が消えてから）にスイッチを入れ直す |
| `tof     : SILENT - <理由> (altitude not vouched for; status stamp age <N> ms)` | 下向き ToF の出力停止のエピソード中（または、状態の発行が止まって古いとき）に出る。理由は `no new sample`（新しい測定値が来ない）、`only invalid samples while flying`（飛行中に無効な測定値だけ）、`estimator has not re-acquired the ToF yet`（出力は戻ったが推定器が取り込み直していない）、`failsafe status is stale`（状態の発行が止まっている）。`<N> ms` は状態の発行からの経過 | センサの接続と電源を確認する。復帰後は約 1 秒待つ（それまで ARM は拒否される）。`failsafe status is stale` のときは機体のソフトウェアの停止を疑い、再起動する |
| `sensor tof` の 2 行目 `tof_f: <距離> m  status=<n>` または `tof_f: absent` | 1 行目は下向き ToF。2 行目は前方 ToF（任意のセンサ）で、搭載され動作中なら距離と状態コード、未搭載または連続失敗で停止したときは `absent` | `absent` は前方 ToF がない、または停止した意味。下向き ToF の判定には影響しない |

**400Hz ループの周期の見方**（`status` の `loop` 行）: ImuTask と ControlTask が 2.5 ms の周期どおりに実行できているかを、起動以降の累計で表示する。`armed` の行は ARM 中に始まった周期だけの数え方で、飛行の評価にはこちらを見る。

| 見る値 | 健全 | 意味 |
|--------|------|------|
| `late` | ARM の瞬間に増えない（地上は 0） | 前の周期の実行開始から 1.5 周期（3.75 ms）を超えて実行を開始した回数。400Hz の合図（2.5 ms ごとにタイマが出すティック）の取りこぼし |
| `period max` | 地上は 2.5 ms 付近（ジッタで 3 ms 程度まで）。ARM の瞬間の停止が直っていれば 10 ms 未満 | 連続する周期の実行開始の間隔の最大。5 ms 付近なら 1 ティック、7.5 ms 付近なら 2 ティックを落とした |
| `busy max`、`over budget` | `busy max` が 2.5 ms 未満、`over budget` が 0 | 1 周期の処理時間（上位タスクに割り込まれた時間を含む）の最大と、2.5 ms を超えた回数 |

**工程別の所要時間の見方**（ログに 60 秒ごとに出る 2 行。USB コンソールで読む）: 1 周期の処理時間が何の工程でかかっているかを、直前の 60 秒の窓で表示する。直前に `ImuTask: 400Hz load: busy_avg=...` の行が出る。この 2 行は `config::IMU_STEP_TIMING_ENABLED`（`main/config.hpp`）を true にしてビルドしたときだけ出る。既定は false で、有効にすると 400Hz の周期に時計の読み出しと集計の費用が加わる（実機では、1 周期の処理時間が制御周期 2.5 ms を超える周期超過が約 3 倍に増えた）ので、診断のときだけ有効にする。

```
ImuTask: step us (n/avg/max): read=24000/210/480 predict=24000/830/1290 tof=1800/410/700 front=24000/20/60 flow=6000/520/900 mag=1500/90/200 baro=3000/60/150 rest=24000/180/650
ImuTask: over-budget cycles 142: flow+tof=88 flow+baro=21 flow=19 tof+mag=9 none=5; max updates in one cycle: tof=1 front=1 flow=2 mag=1 baro=2
```

| 見る値 | 意味 |
|--------|------|
| `step us (n/avg/max)` の各工程 | `n` はその工程を実行した周期の数、`avg` は 1 回あたりの平均 [µs]、`max` は最大 [µs]。`read` は BMI270 の SPI 読み出し・座標変換・`sensor_imu` の発行、`predict` は推定器の予測、`tof`・`front`・`flow`・`mag`・`baro` は下向き ToF・前方 ToF（ログ専用）・オプティカルフロー・地磁気・気圧の観測更新、`rest` は周期全体から上の工程を引いた残り（傾きモニタ、`system_status`・`estimate_state` の発行など） |
| 観測の工程の `n` | その種類の標本があった周期の数。同じ周期に標本が複数あればその周期の合計を 1 回として数える。標本がなかった周期は数えない（問い合わせだけの時間は `rest` に入る） |
| `over-budget cycles N` | 周期全体（実行開始から ControlTask への通知まで）が 2500 µs を超えた周期の数。`400Hz load` の `busy` は推定値の発行の手前までなので、数が少し食い違うことがある |
| `flow+tof=88` など | 超過した周期で、その周期に処理した観測の種類の組み合わせごとの回数（多い順に 8 組まで）。`none` はどの観測もなかった周期。8 組に入らない分は `others=` にまとめる |
| `max updates in one cycle` | 1 周期に同じ種類の標本を処理した個数の最大 |

読み方の例: `flow+tof` が超過の大半を占め、`flow` の `max` と `tof` の `max` の和が 2500 µs に近ければ、観測更新が同じ周期に重なったことが遅れの原因である。`none` や `predict` の `max` が大きければ、観測以外（推定器の予測、上位タスクによる割り込み）を疑う。

確かめ方: ① 起動して `status` で `imu all`・`control all` の `late` が小さいことを見る。② ARM して数秒おいてから DISARM し、`status` で `armed` 行の `late` と `period max` を見る（ARM の瞬間の 50 ms 級の停止が直っていれば `period max` は 10 ms 未満になる。ARM 中に 13〜22% の周期で続く 5 ms 級の遅れは別件（未解決）で、`late` が 0 にならなくても本対策の不合格ではない）。③ `imu` に出て `control` に出ない遅れは ImuTask の側、`control` だけに出る遅れは制御の計算が 1 周期を超えたか、BMI270 の読み出し失敗で ImuTask が通知を飛ばしたことを示す。`imu` の遅れには 400Hz の合図を出す `esp_timer` タスクの遅れも含む。④ ログ（USB コンソール）は最大 10 ms 遅れて出る（400Hz タスクを待たせないため）。満杯で捨てたときは、抜けた位置の直後に `log sink full: N lines dropped` と出る。TCP の CLI では、コマンド処理中の警告は従来どおりその接続へ直接出る。

**制御値の有限性の見方**（`status` の `finite` 行）: 制御の計算に NaN（非数）や無限大が現れなかったかを、ARM 中の制御周期だけについて、起動以降の累計で表示する。NaN が出ても機体は止まらない（検出と記録だけ）。ただしモータへの出力では、有限でない値のモータの出力を 0 にする。

| 表示 | 意味 | 対応 |
|------|------|------|
| `finite  : no armed cycle checked yet` | まだ ARM していない | 飛行後に見る |
| `finite  : all control values finite (N armed cycles checked)` | 健全。検査した N 周期で、どの値も有限だった | なし |
| `finite  : NON-FINITE in D of N armed cycles; first at <境界>, T s after boot` | N 周期のうち D 周期に NaN・無限大があった。`<境界>` は最初に見つかった場所（`estimate input` 推定値の入力、`setpoint input` 目標値の入力、`control reference` 制御器の外側ループの出力、`control output` 制御器の出力（レート PID の出力）、`mixer output` ミキサの出力、`motor command` モータ指令）で、T はその起動からの時刻 | 飛行ログと突き合わせて原因を調べる。`<境界>` が上流ほど原因に近い |
| `cycles per boundary: estimate …, setpoint …, reference …, controller …, mixer …, motor …` | 境界ごとの、有限でない値があった周期の数 | 0 でない最も上流の境界が発生箇所の手がかり（NaN は下流の境界すべてに伝わる） |

**内蔵メモリの空きの見方**（`status` の `heap` 行）: `heap    : internal free A B, minimum since boot M B, largest block L B`。単位はバイト。`internal free` は今の内蔵 RAM の空きの合計、`minimum since boot` は起動以降で空きが最も少なくなった値、`largest block` は今確保できる最大の連続した 1 塊。内蔵 RAM は小さく、`minimum since boot` が小さいと、新しいタスクの生成や通信（WiFi など）の確保が失敗しうる。`largest block` が小さいと、空きの合計が足りていても大きな確保（タスクのスタックなど）は失敗する。合否の目安の数値はまだ無い（実測待ち）。

**スタック使用量の見方**（`stack` コマンド）: 1 タスク 1 行で `name  size  min free  used max  core  prio` を出す。単位はすべてバイト。`size` は確保したスタックの大きさ（自前のタスクは `config.hpp` の値。ESP-IDF が作るタスクは取得できないので `-`）、`min free` は起動以降にスタックの空きが最も少なくなったときの残り（`uxTaskGetStackHighWaterMark()` の値。ESP-IDF ではワードではなくバイト）、`used max` は `size − min free`（`size` が分かるタスクだけ）、`core` は動くコア（固定でなければ `-`）、`prio` は優先度。最後の行は、`size` が分かるタスクの `size` の合計と、表示した全タスクの `min free` の合計。表示するのは自前の 17 タスクと、名前で引けた ESP-IDF のタスク（`main`、`esp_timer`、`ipc0`、`ipc1`、`IDLE0`、`IDLE1`、`Tmr Svc`、`wifi`、`sys_evt`、`tiT`、`console_repl`）で、引けない名前の行は出ない。`min free` が小さいタスクはスタックのあふれに近い。値は起動以降の最悪値なので、ARM・飛行・WiFi 接続・`param save` などを一通り行った後に、DISARM して読む。合否の目安の数値はまだ無い（実測待ち）。

**USB ケーブルなしで診断を読む（WiFi 取得）**: 飛行中は USB ケーブルを付けないので、`status` の `loop` 行・`finite` 行も、USB コンソールのログ（状態遷移・「Landing detected (...)」・フェイルセーフ・拒否の理由）も見えない。同じ内容は WiFi 取得（`sf log wifi`）の一式に入る。飛ばす前に飛行時間より長い取得を始め（`sf log wifi -d 120 -o flight1`）、着陸後に次のように読む。

| 読みたいもの | 読み方 | 見方 |
|-------------|--------|------|
| 400Hz ループの周期 | `sf log info flight1` の「Diagnostics」の `imu loop:`・`control loop:` 行（取得の最後の値）。時系列は一式の `loop_timing`（1 Hz、列 `imu_*`・`control_*`） | `status` の `loop` 行と同じ項目: `late` が遅れた回数、`period_max` が実行開始の間隔の最大 [µs]（2500 付近が健全）、`busy_max` が処理時間の最大 [µs]、`over_budget` が 2500 µs を超えた周期。`armed:` 以下は ARM 中だけの値で、飛行の評価にはこちらを見る。数え方は起動以降の累計なので、取得の前に動かしていたぶんを含む。増えた時刻を見るには `loop_timing` の行の差を取る |
| 制御値の有限性 | 同じ欄の `nonfinite:` 行。時系列は一式の `nonfinite` | `detected D of N armed cycles`。D が 0 でなければ、`first boundary` の番号が最初に見つかった場所（0 推定値の入力、1 目標値の入力、2 制御器の外側ループの出力、3 制御器の出力、4 ミキサの出力、5 モータ指令。255 は検出なし）。境界ごとの数は `nonfinite` の列 |
| ToF の測定品質 | 同じ欄の `ToF bottom`・`ToF front` 行（最後の 1 Hz の値）。時系列は一式の `tof_diagnostics` | `signal` は反射信号（小さいほど反射が弱く測距が不安定）、`ambient` は環境光、`sigma` は距離の標準偏差の推定 [mm]、`range_status` は 0 が有効・254 が全ターゲット無効・255 がターゲットなし。ToF が途切れた飛行では、途切れる直前に `signal` が落ち `ambient` や `sigma` が増えていないかを見る（`tof_bottom` の距離・`tof_silence` と合わせる）。前方センサが無いときは `front` がすべて 0。実機の健全な値の目安は取得を重ねて決める |
| ログ経路の欠落 | 同じ欄の `log paths:` 行。時系列は一式の `link_health` | `log_stream_overflow`・`send_drops`・`entry_drops` が 0 でなければ、数値ストリームのどこかに欠け（`sf log check` の `seq` の飛び）がある。`text_dropped_lines` は機体が破棄したテキストログの行数 |
| ログの行 | `sf log info flight1 --text`。絞り込みは `--grep "Landing detected"`・`--since 12 --until 18` | `[機体時刻 s] 本文` の形で、機体時刻は他のストリームの `timestamp_us` と同じ時計（秒に直したもの）。`*** N lines dropped here ***` はその位置でログの行が抜けたこと、`[truncated]` は 1 行が長すぎて切れたこと。取得を始める前に出た行（起動時のログなど）は届かない |

取得中は 50Hz のモニタ用テレメトリ（:5005）が止まる（解析ストリームが帯域を専有する）。ログの行は、行が出たときだけ最大 100 ms ごとに送られる（普通の飛行で毎秒 2 行ほど）。短時間に大量のログが出ると行が抜けうるが、抜けたことは `dropped_before` と `text_dropped_lines` で分かる。

**テレメトリの受信**: 機体は 50Hz のモニタ用テレメトリ（104B バイナリ、UDP ブロードキャスト :5005）を常時放送している。機体と同一ネットワークの PC で:

```bash
sf telemetry              # ターミナルのライブダッシュボード
sf telemetry --web        # ブラウザ表示（http://127.0.0.1:5006、グラフ付き）
sf telemetry --csv f.csv  # CSV 記録（ターミナル/--web どちらでも併用可）
```

グラフ・解析には Data Stream（400Hz・全センサ）を使う: `sf log wifi` → `sf log viz`。
なお `sf log wifi` キャプチャ中は排他ログ方針によりテレメトリ放送は停止する。

**地磁気校正の手順**（初回・搭載機器変更時・移設時に実施）:
1. disarmed のまま `magcal start`
2. 機体を手に持ち**全方位にゆっくり回す**（8の字、各軸一回転ずつ、20〜30秒。`magcal status` でサンプル数確認、100以上を目安）
3. `magcal stop` — 球面フィットを計算し offset/scale/fitness を表示
4. `magcal save` — NVS に永続化
5. 補正は即時有効。**ESKF のヨー補助は次回起動時**（静止校正完了時の磁気参照捕捉）に係合。融合に使うには `param set eskf.use_mag 1`（既定 off）

未校正のままだと: 磁気サンプルは生値（`calibrated=false`）で配信され、**ImuTask が磁気を融合から自動除外**する（ハードアイアンオフセットは磁場と同程度の大きさになり得るため、未校正で融合するとヨー参照に誤差が混入する）。

**実装方針:** 各コマンドは状態/HAL に直接触れず、トピックへ「事実」を publish して所有タスクが
適用する（例: `motor` → `motor_test` トピック → ControlTask、`sound`/`led` → `ui_command` → NotifyTask、
`unpair` → `button_event` → StateTask、`arm`/`disarm`/`emergency`/`mode` → `api_command` → StateTask）。
`arm`・`disarm`・`emergency`・`mode` は、API（UDP 8889）の飛行コマンドと同じ受け口（`api_command`）に要求を出し、判断は StateTask（StateManager）が行う。**送信機の電文（`command_setpoint`・`pilot_request`）には触れない**ので、通信途絶の監視には影響しない。要求の後、最長 120 ms だけ状態を見て結果を返す。規則の全体は `detailed_design.md` §3.1「CLI の入力列」。これにより**将来 WiFi/UDP から同じトピックへ注入すれば
WiFi 経由の制御を追加できる**（§7）。

**既知の問題:** 手動モード（ACRO / STABILIZE）の ARMED_GROUND は、スロットルが 0.5 未満でも浮いて上がれるので、この状態にいることは床の上にいることを保証しない（直していない。API の `land` は手動モードの ARMED_GROUND では拒否する）。

### 旧 vehicle のコマンド（参考・将来移植候補）

旧 vehicle には約50コマンドがある（移植は対応する内部機能が要るため順次）。この CLI（TCP 23）に飛行・移動・クエリのコマンドは無く、同等の操作は UDP 8889 の API（PC からは `sf takeoff`・`sf land`・`sf battery` など。`docs/commands/flight-commands.md`）で行う。主なもの:

| カテゴリ | コマンド例 | 説明 |
|---------|-----------|------|
| 飛行 | `takeoff [m]` / `land` / `hover [m] [s]` / `jump [m]` | 自律離着陸・ホバー |
| 移動 | `up/down/forward/back/left/right <cm>` / `cw/ccw <deg>` | 相対移動（Tello 風）|
| クエリ | `battery?` / `height?` / `tof?` / `attitude?` | 値問い合わせ（Tello 互換）|
| 制御 | `trim` / `gain <axis> <param> <val>` | トリム・PID ゲイン調整 |
| キャリブ | `magcal start/stop/save` | **→ 移植済み**（上の現行コマンド表参照）|
| 通信 | `comm [espnow\|udp]` / `wifi ...` | 通信モード・WiFi 設定 |

これらは「自律飛行・WiFi 制御・Tello 互換」用。コントローラ手動飛行には不要で、必要に応じて
vehicle に移植する。

## 7. 将来の WiFi 制御（方針）

CLI コマンドはすべて**トピック publish**で実装してあるため、UDP/TCP の受信経路を追加して同じ
トピック（`motor_test` / `ui_command` / `command_setpoint` 等）へ注入すれば、**コマンド実装を変えずに
WiFi 制御を追加できる**。受信層（UDP サーバ）の追加が今後の作業。

---

<a id="english"></a>

## 1. Overview

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../../../docs/setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

### About This Document

Operation manual for the vehicle firmware: **boot sequence, LED/sound meanings, controller
operation, pairing procedure, and CLI commands.** The UI (LED/buzzer) and controls follow the
legacy vehicle firmware.

### Safety Notes

- **Always remove the propellers or hold the craft when running the motor test (CLI `motor`).**
- Ensure the area is clear before ARM/takeoff; DISARM (controller or on-board button) cuts motors.

## 2. Boot Sequence

After power-on the firmware runs Phase 0–5 in order, signalling state via LED and sound.

| Stage | Action | StampS3 LED (state, GPIO21) | Sound |
|-------|--------|------------------------------|-------|
| Phase 0 | NVS init | — | — |
| Phase 1 | BSP (sf_board): I2C/SPI/LEDC buses | — | — |
| Phase 2 | Pub-Sub topics | — | — |
| Phase 3 | Parameters (NVS or defaults) | — | — |
| Phase 4 | 17 tasks start → NotifyTask | **white solid** (INIT) | **startTone** (C5→E5→G5) |
| Phase 5 | App hook `sf::app::start()` (starts the user application's extra tasks; does nothing without an app) | — | — |
| — | INIT → IDLE_GROUND (IMU valid) | white → green/magenta | — |
| Calib | Boot bias calibration (averages 2.5 s of VERIFIED-still samples; motion restarts it) | **magenta slow blink** | (silent) |
| Ready | Calibration done → can ARM | **green solid** | **readyTone** (beep ×3) |
| Pair | Auto-pairing if unpaired | **blue fast blink** | **pairingTone** (C5→G5) |

A Critical hardware failure lights the same StampS3 LED **red fast blink** and halts (sf_board).

## 3. LED / Sound Reference

The LEDs form **two channels**:

| Channel | LED | Role |
|---------|-----|------|
| **Mode colour** | Body LEDs (board top+bottom ×2, always identical) | Flight-mode colour. **Always the ACTIVE mode**: on the ground (disarmed or armed) = solid; airborne = slow blink |
| **System state** | StampS3 built-in LED (GPIO21 ×1) | INIT/calibrating/pairing/idle/armed/takeoff/landing status |

The board's top/bottom LEDs show the same content (one of them is hidden depending on the
craft's pose); the StampS3 LED serves as the independent status display.

On a craft with the StampS3A the supply of the built-in LED is switched by GPIO38 (high = on); the firmware drives
GPIO38 high when it initialises the LED. On the StampS3 (without the A) the LED is always powered.

### Mode colour (body LEDs, GPIO39×2)

| Mode | Colour | On ground (disarmed or armed) | Airborne |
|------|--------|-------------------------------|----------|
| ACRO | blue | solid | slow blink |
| STABILIZE | yellow-green | solid | slow blink |
| ALT_HOLD | orange | solid | slow blink |
| POS_HOLD | magenta | solid | slow blink |
| (during INIT) | white | solid | — |
| **Low battery** (top priority) | cyan | fast blink | fast blink |
| **Downward ToF silent while armed** (below low battery; manual-flight warning) | yellow | fast blink | fast blink |

The ARM/DISARM distinction on the ground lives on the StampS3 LED (ARMED_GROUND = green slow blink, IDLE_GROUND = green solid).

- **Mode changes are accepted on the ground** (disarmed or armed). Flipping
  the switch changes the actual mode — and the LED — immediately.
- ARMing in ALT_HOLD/POS_HOLD keeps the props stopped (the controller gates thrust to zero on
  the ground). In these modes **ARM ITSELF triggers an auto-takeoff** (no
  throttle input): after a short spool dwell (0.3 s, props still stopped) the craft climbs at
  0.3 m/s to the **0.5 m target altitude** and holds the target (not the climb overshoot). In
  ALT_HOLD/POS_HOLD the throttle is a SYMMETRIC altitude command: **centre (raw 2048, the spring
  rest) = hold**, up = climb (`altitude.climb_rate`), down = descend (`altitude.descent_rate`).
  A re-center gate keeps an off-center stick from jumping the altitude until it returns to centre
  (release the spring stick to unlock) after takeoff or an in-flight switch into ALT/POS.
  STABILIZE/ACRO keep the manual throttle takeoff (throttle = thrust, centre = off).

### System state (StampS3 built-in LED, GPIO21), priority: low-battery > **downward ToF silent while armed (manual-flight warning)** > pairing > ARM-blocked (ground only: tilt mismatch / wait / downward ToF silent) > flight state

| State | Colour | Pattern |
|-------|--------|---------|
| Low battery (≤ `safety.battery.low_v`) | cyan | slow blink |
| Pairing (searching) | blue | fast blink |
| **Tilt mismatch** (ground; the estimate disagrees with gravity — **pick the craft up and place it level**) | **red** | **slow blink** |
| **Wait** (ground; calibrating [**never completes while moving**], tilt check pending [~1 s after reset/DISARM], or bench re-level pending [~1.5 s]; **keep still and wait**) | magenta | slow blink |
| **Downward ToF silent** (ground: the altitude sensor [ToF] delivers no new measurement, or its output is back but the estimator has not re-acquired it yet [~1 s]; **check the sensor, power-cycle, and wait ~1 s after it returns**) | **yellow** | **fast blink** |
| **Downward ToF silent** (ARMED: no new measurement, only invalid measurements in the air [0.5 s while flying; 0.15 s in a takeoff once the craft has risen 5 cm, or, when the rise is not visible, once 2 s of the takeoff have passed], or the estimator has not re-acquired the ToF yet [~1 s]. **ACRO / STABILIZE are NOT force-landed**, land yourself; ALT_HOLD / POS_HOLD start an automatic landing. Body LED and MCU LED both) | **yellow** | **fast blink** (with a warning tone) |
| INIT | white | solid |
| IDLE_GROUND (ready) | green | solid |
| IDLE_HELD | cyan | fast blink |
| ARMED_GROUND | green | slow blink |
| TAKEOFF | white | fast blink |
| FLYING | green | solid |
| LANDING | orange | slow blink |
| Critical hardware failure (halt) | red | fast blink |

Red **slow** blink (tilt mismatch: recoverable by re-placing) is distinct from red **fast** blink (Critical failure = halt, or the autotune-failed cue). Solid green (IDLE_GROUND) means all pre-arm gates pass, i.e. ARM is possible.

### Event → Sound

| Event | Sound | Notes |
|-------|-------|-------|
| Boot | startTone | C5→E5→G5 |
| Calibration done (ready) | readyTone | beep ×3 |
| ARM | armTone | E5→G5 |
| DISARM | disarmTone | G5→E5 |
| Pairing start | pairingTone | C5→G5 |
| Low battery | lowBatteryWarning | repeated |
| Error (failsafe) | errorTone | low/long |
| **ARM rejected** (an ARM request was refused by a pre-arm gate; same tone for every reason — the reason is on the LED and in the `status` `prearm` line) | errorTone | low/long |

Mute via `sound off` (NVS-saved); LED brightness via `led <0-255>`.

## 4. Controller Operation

The transmitter is fixed firmware; the vehicle decodes the SSOT ControlPacket (14B). **Operation is
identical to the legacy vehicle.**

- **Sticks** (12-bit ADC, centre 2048): throttle (0..4095, low half clipped to 0), roll/pitch/yaw
  (±about centre, deadband ±0.05).
- **ARM/DISARM**: controller ARM switch (flags bit0) rising = ARM (gated on calibration + voltage),
  falling = DISARM. On-board button click (on ground) toggles ARM/DISARM.
  The CLI also arms and disarms (`arm`, `disarm`, `emergency`, `mode`; see the CLI table). **An explicit DISARM request
  (transmitter, API, CLI) is always accepted in an armed state, whoever armed the craft** (the on-board button click
  is the one exception: ignored in flight). The CLI `arm` is accepted only in STABILIZE / ACRO (an ARM in
  ALT_HOLD / POS_HOLD starts an auto-takeoff).
- **Flight modes** (flags): bit2 = ACRO, bit3 = ALT_HOLD, bit4 = POS_HOLD; default STABILIZE.
  Priority **POS_HOLD > ALT_HOLD > ACRO > STABILIZE**.
- **Heading hold** (STABILIZE and above): while the yaw stick is neutral the heading captured at
  stick release is held (P loop on the estimator yaw — no magnetometer). Any yaw input releases it
  instantly. Params: `attitude.yawhold.kp` (3.0, 0 disables), `attitude.yawhold.rate_max` (2.0 rad/s).
  Disabled in ACRO (pure rate control).
- **Yaw rate PID derivative time `rate.yaw.td`** (default changed to **0** on 2026-11-22; it was 0.01). A value above 0 makes the yaw torque unstable at 200 Hz (a sign flip every sample). `rate.yaw.kp` (8.03e-4), `ti` (0.8) and `max_torque` (1.226e-3) are unchanged. A craft whose NVS already holds 0.01 keeps it after the default changes (`param save` writes every parameter, and there is no migration by version). On such a craft, disarmed: `param get rate.yaw.td`; if it answers 0.01, run `param set rate.yaw.td 0` then `param save`. Do not use `param reset` for this alone: it restores every default (including the learned hover-thrust trim). At every boot, right after the parameters are loaded, a craft whose saved value is not 0 logs one warning line (`rate.yaw.td = 0.0100 s (default is 0): the yaw torque may oscillate at 200 Hz. Fix: 'param set rate.yaw.td 0' then 'param save'`); the value is not rewritten automatically (the user may have set it on purpose). After the fix and `param save` the warning no longer appears.
- **Altitude control gains** (three defaults changed on 2026-11-23, the counterpart of the merge-off downward ToF): `altitude.alt.kp` **0.85** (was 0.45), `altitude.vel.kp` **0.12** (was 0.1), `altitude.vel.ti_hover` **2.0** s (was 2.5; `altitude.vel.ti` for climb and landing stays 2.5 s). They go with the downward ToF reading age falling from about 220 ms to about 50-75 ms (merge off); **with the merge on these gains give a phase margin of only 28 degrees** (model estimate). In one real flight two of the acceptance lines set beforehand were missed (the 1.7 Hz sensitivity limit and the 20 % limit on the overshoot of a 0.2 m climb), so the hold improvement is not proven (`detailed_design.md` §4, "Altitude control gains"). The on-board learning (`attitude.trim.learn`, `hover.thrust.learn`, on by default) saves every parameter when a landing ends on the ground (not after an impact emergency DISARM), so a craft that landed that way before the change holds 0.45 / 0.1 / 2.5 and keeps them. Such a craft logs one warning right after the parameter load at every boot (`[WARN] Params: altitude gains alt.kp=0.450 ... Fix: 'param set altitude.alt.kp 0.85', ...`); the values are not rewritten. Fix, disarmed: `param set altitude.alt.kp 0.85`, `param set altitude.vel.kp 0.12`, `param set altitude.vel.ti_hover 2.0`, then `param save` (do not use `param reset`: it also resets the learned hover thrust and trim). The warning appears when any one of the three still equals its old value, also when 0.45, 0.1 or 2.5 was chosen on purpose.
- **Position in a POS_HOLD landing (2026-12-06)**: down to a height of 0.08 m (and with the downward ToF alive) the landing keeps the hold target of the flight: a centred stick holds, a deflected stick repositions (it does not tilt the craft directly, unlike STABILIZE). On a stale or never-received link (a comm-loss landing, or an API-only flight with no transmitter) the stick is not used: the hold runs with centred sticks above 0.08 m. Below that height, or with the ToF silent, the stick tilt is used with a live link and the craft is levelled without one.
- **Yaw during landing**: a neutral yaw stick (including a small offset left beyond the 5 % deadband) holds the heading at the moment the landing began, also after an API takeoff. A deliberate yaw input is followed.
- **Takeoff**: throttle > 0.5 in ARMED_GROUND → TAKEOFF → FLYING (ToF airborne). A craft that rises with the throttle at or below 0.5 (a gust, a fresh battery, the ground effect) also becomes TAKEOFF, about 1 s after it leaves the floor, once the healthy downward ToF has read heights above 5 cm without a break for 1 s; from then on the rules of the air apply (the comm-loss landing, the ToF-silence warning instead of a motor stop). With the ToF silent or invalid only the throttle decides. **Landing**: throttle
  down / DISARM.

ARM is refused while calibrating, on low/USB power, while pairing, during/after a bench motor test (re-level pending), or until the attitude check has passed on the ground (about 1 s after boot/reset; refused while it disagrees with gravity), or **during a downward-ToF silence episode** (no new measurement for 0.3 s, only invalid measurements in the air [0.5 s while flying; 0.15 s in a takeoff once the craft has risen 5 cm, or, when the rise is not visible, once 2 s of the takeoff have passed], or the output is back but the estimator has not re-acquired the ToF yet: it needs >= 1 s of continuous measurements AND 10 consecutive agreeing samples, ~1 s after the return; **refused in every mode, ACRO included**; a measurement that merely arrives is not enough; log `ARM rejected: downward ToF is silent (reason)`). A refused ARM request (RC button, on-board click or API) plays the error tone once, and while refused the StampS3 LED shows why (red slow blink = tilt mismatch: place the craft level; magenta slow blink = wait and keep still; blue fast = pairing; cyan slow = low battery; yellow fast = downward ToF silent). `status` prints one line: `prearm  : ready` or `prearm  : BLOCKED (tilt mismatch - place level)`. During a ToF silence episode `status` also prints `tof     : SILENT - <reason>` and, while a mode switch was refused, `modeblock: REFUSED (...)`. ALT_HOLD / POS_HOLD switches are refused during an episode: **in flight the refused switch is CONSUMED** (the mode never switches by itself when the ToF recovers: flip the switch again after the yellow blink has stopped); on the ground the refused switch applies by itself when the episode ends. In flight, a silence in ALT_HOLD / POS_HOLD / auto-takeoff aborts the climb and lands the craft automatically (the descent does not use altitude. **The thrust ceiling is 0.95 x the thrust that was holding the craft (the support thrust, calibrated by the accelerometer), which is below the weight, so the craft cannot climb.** The descent is NOT a regulated 0.4 m/s: in effect it is a descent at a constant downward acceleration set by the thrust ceiling (about 0.05 g = 0.49 m/s^2), so it speeds up as the craft falls (about 1.1 m/s at touchdown from a height of 1.2 m). The vertical velocity estimated from the accelerometer (used only for 2 s after its last reset) is used to stop a climb (by lowering the thrust) and for the first acceleration of the descent; it never raises the thrust above the ceiling to slow a fast descent (that could make the craft climb). After 5 s of descent the thrust is also reduced, reaching zero at 8.3 s. The touchdown is detected by the accelerometer: an impact above 2 g followed by 0.25 s with no acceleration and no descent, or the floor holding the craft up (the thrust is below 0.7 x the support thrust yet the accelerometer reads 1 g) for 0.5 s, completes the landing; normally the 3 G impact cut fires first and disarms (during a LANDING with a silent ToF it is treated as the touchdown, not as an emergency). If no touchdown is detected 10 s after LANDING was entered AND the ToF has been silent for 5.5 s, the time limit completes the landing and stops the motors (the thrust is already zero by then: the craft is on the floor or in free fall; a ToF that stops responding after a LANDING that already lasted more than 10 s gets at least 5.5 s of descent before the motors are cut). The touchdown speed measured in SILS (the pre-calibration-thrust build) over the 870 runs in which the scene held is at most 0.89 m/s without sensor noise (a silence right after take-off), 0.93-1.02 m/s for a silence in a hover, 1.19 m/s in a manual climb, and 2.04 m/s in the worst run with sensor noise n2 - much faster than a normal landing (about 0.3 m/s): avoid flying outdoors or near people when the ToF is unreliable. In ALT_HOLD / POS_HOLD the stick climb stops at 1.2 m (the altitude ceiling; the auto-takeoff target is 0.5 m), which bounds the fall height. SILS values; not validated on a real flight. **A craft that is ARMED on the ground (ARMED_GROUND) is disarmed automatically when the ToF goes silent, in every mode** (it is not flying: it is not launched blind). In ACRO / STABILIZE a silent ToF only WARNS (no forced landing). A craft left ARMED on the ground with spinning props whose estimate drifts ~10 deg or more from gravity for 0.5 s is disarmed automatically (the estimator is then reset to level; no recalibration, since the craft may be tilted); thresholds are provisional (`safety.tilt_check.*`). When the ARM of an API `takeoff` is refused, the flight mode that `takeoff` switched is put back (a refused takeoff leaves nothing behind; otherwise an ARM from the on-board button, with no transmitter packet received, would start a POS_HOLD auto-takeoff under the user's hand).

**Commands that wait:** `takeoff`, `land`, the moves, `flip` and similar commands do not reply until their goal is reached, but the vehicle keeps reading the command sources meanwhile (every 50 ms). An `emergency` sent while one waits stops the motors **without waiting for the rest of the wait**, and the waiting command replies `error interrupted by emergency` (SILS: 40 ms from the injection to the motors stopping; not measured on a real vehicle). A `stop` sent while a move waits in FLYING with a guidance target is accepted at once (the craft stops at its present position and heading) and the waiting command replies `error interrupted by stop`; during a `takeoff` / `land` / `flip` wait the craft is not in a state `stop` applies to (not flying, or in FLIP), so `stop` is refused as usual (`error not flying or guidance released ...`) and the wait goes on. A `land` that arrives while a `takeoff` waits is parked like every other command and runs after the takeoff has ended (it does not start a LANDING while the craft is in TAKEOFF: a landing that begins on the floor can float the craft up); so is a `land` that arrives in the short time right after the wait began, while the state is still IDLE_GROUND (just before the ARM). A `land` that arrives in TAKEOFF outside a `takeoff` wait (e.g. during an auto-takeoff started by the RC ARM) is likewise held until the TAKEOFF has been left and then runs (it used to reply `error land timeout`). The exception is a `land` that arrives in ARMED_GROUND in an ALTITUDE mode (ALT_HOLD / POS_HOLD; the motors have only begun to spool on the floor): it stops the motors at once (`land` replies `ok`, the lines parked before it are dropped with `error cancelled by land`). In ARMED_GROUND in a MANUAL mode (ACRO / STABILIZE) `land` is refused with `error not flying` (the throttle alone can lift a manual craft). Every other command is executed after the wait has ended, in the order of arrival. If the craft stops flying while a move, rotation, `go`, `flip` or `sysid` waits (a pilot DISARM or landing, a failsafe landing), the wait does not run to its timeout: it replies `error flight ended`. **DISARM takes precedence by every route (the parked lines are dropped):** when the craft goes from an armed state (ARMED_GROUND, TAKEOFF, FLYING, LANDING, FLIP) back to the ground, whatever the cause (a transmitter DISARM, the on-board button, the CLI `disarm` / `emergency`, the API `emergency` / `land`, a failsafe, the automatic abort of a takeoff, the end of a landing), every line parked in the deferred queue at that moment is dropped without running and answered `error cancelled: flight ended` at its own sender (when the API `emergency`, an accepted `stop` or the `land` in ARMED_GROUND drops them, the reply is `error cancelled by emergency` / `error cancelled by stop` / `error cancelled by land` instead). So a parked `takeoff` does not ARM and fly the craft after the DISARM, and a parked move does not run after it. The waiting `takeoff` ends with `error takeoff aborted`. **A new line that arrives after the stop is accepted as usual** (a new `takeoff` takes off once the attitude check has passed). One case differs: when the flight ends in LANDING (the abort of a takeoff that ends in a landing), the parked lines run before the craft is back on the ground and answer as the state says (e.g. `takeoff` replies `error not on ground`). **`emergency` is accepted even if no `command` has been sent** (the last-resort motor cut; every other command still replies `error not in command mode`). A number that is not finite (`nan`, `inf`, `1e39`) or out of range is answered `error out of range` (`cw` / `ccw` 1-360 degrees; `sysid` amplitude above 0 and at most 85.9 deg/s, duration above 0 and at most 10 s); `rc` ignores it without a reply.

**An auto-takeoff that does not lift (ALT_HOLD / POS_HOLD started by the ARM, API `takeoff`):** a craft that cannot lift (weak motors, a low battery) is treated in one of two ways, depending on what the downward ToF returns on the floor. (1) If the ToF returns a **valid low reading** (5 cm or less) that does not rise, 5 s (`kAutoTakeoffNoLiftAbortUs`) after the TAKEOFF began the craft aborts the takeoff and **DISARMS (motors stop, IDLE_GROUND)** (log `Auto-takeoff aborted: the healthy ToF has shown the craft on the floor for 5000 ms`); until then the TAKEOFF is held even if the controller says the target height is captured (no FLYING on the floor). Once the evidence has stood, the hold lasts until the ToF shows that the craft has left the floor (one stray reading outside the band does not release it): valid readings above 5 cm for 1 s, or one valid reading above 15 cm. A craft that hangs in the 5-15 cm ground effect therefore completes the takeoff after 1 s (it is not held for ever). **On a real floor the ToF normally returns INVALID samples (status 254; the first 0.19-0.34 s of the TAKEOFF in the three real logs), so this path works only on a floor the ToF can range validly (a mat, a tilt).** (2) If the ToF returns **invalid** samples on the floor (most real floors: it cannot range below about 3 cm), the ToF is treated as silent about 2 s + 0.15 s after the takeoff began and ALT_HOLD / POS_HOLD **start an automatic landing**. The craft is still on the floor but the thrust of the descent without a ToF is below its weight, so it does not lift, and the motors stop once the floor is detected to hold the craft. **On a real floor, therefore, the abort by floor evidence hardly ever works: the ToF-invalid rule starts a LANDING, and the motors run below the support thrust (the thrust that holds the craft) on the floor for about 6 s (SILS: 6.4 s from the start of the LANDING) before they stop.** The craft does not lift in that time, but the propellers are turning: keep hands and objects away. A missing proof of flight is never a reason to abort: a craft that lifts slowly (the ToF reading rises) is not aborted and keeps taking off. The accelerometer alone never decides "left the floor" (it cannot tell a slow lift from a craft that the floor holds). Check the battery, the propellers and the motors before you ARM again. **A land request during the TAKEOFF:** the API `land` does not start a LANDING while the craft is in TAKEOFF. A `land` that arrives while a `takeoff` is waiting is parked and runs once the takeoff has completed (FLYING); if the takeoff is aborted and the craft returns to the ground (above, (1)) the parked `land` is dropped by the DISARM rule and replies `error cancelled: flight ended`; if it ends through a LANDING (above, (2)) the parked `land` finds the craft no longer flying and replies `error not flying`. A `land` that arrives when the motors have only begun to turn (ARMED_GROUND, about 0.3 s after the API `takeoff`) has no height to land from: it **stops the motors at once** (DISARM) without waiting for the takeoff to complete, replies `ok`, and the waiting `takeoff` replies `error cancelled by land`. Only a lost link, a critical battery voltage (below 3.0 V; only when the healthy ToF shows that the craft is off the floor, i.e. it reads valid heights above 5 cm; otherwise the motors are cut at once (DISARM), because a landing that starts on the floor can float the craft up; the same in every manual and auto mode; a silent ToF lands) and the ToF rules (ToF invalid, a latched floor evidence that is not released after 5 s) end a TAKEOFF by a LANDING. **The pilot's DISARM (pressing the ARM button again) during the TAKEOFF is an immediate motor cut in every mode** (a DISARM that started a landing on the floor could let the craft float up and stop its motors in the air; in an altitude mode the DISARM starts the automatic landing only while FLYING). **The manual takeoff (ACRO / STABILIZE) is not affected by the abort above** (the throttle is the pilot's): a craft whose ToF reads invalid on the floor becomes ToF-silent 2 s + 0.15 s after the takeoff and may show FLYING on the floor (no forced landing; the pilot holds the throttle).

**API `takeoff`: result and the state of the craft afterwards:** when the takeoff does not leave the floor ((1) above: the DISARM, or (2): the automatic landing), `takeoff` replies `error takeoff aborted`; in (1) the craft is already DISARMED (motors stopped), in (2) it is landing on the floor and the motors stop once the floor is detected to hold it (a few seconds). `error takeoff timeout` (12 s) appears only when the craft has left the floor but has not captured the target height (0.5 m): the takeoff is NOT cancelled then, and the craft keeps flying in the air, in TAKEOFF (the controller's own time backstop [3 s] moves it to FLYING) or in FLYING: send `land` or `emergency` next.

**Altitude after API `takeoff` replies `ok`:** `takeoff` replies `ok` when the state is FLYING. This also holds when the craft reached FLYING below the target altitude (0.5 m) through the controller's time backstop (3 s): even if the craft is at a low altitude then (for example 0.2 m), the altitude it holds is the auto-takeoff target altitude (0.5 m), as after a takeoff started by the transmitter ARM, and it keeps climbing to 0.5 m. After an overshoot it returns to the target slowly (in SILS, a weak craft [health 0.88] overshoots to about 0.79 m and takes tens of seconds to settle). The moves that follow (`up`, `down`, `forward`, ...) are composed on this 0.5 m; only `stop` holds the altitude the craft is at.

**Horizontal position after API `takeoff` replies `ok`:** the horizontal position that is held is the **launch point** (the point where the estimator released its position / velocity pin at a height of 0.15 m; not a point on the floor, and the horizontal motion before the release does not enter the estimate), not the position at the moment the takeoff completed, as after a takeoff started by the transmitter ARM. What drifted during the climb is pulled back by the position loop after `ok`. The moves that follow start from this held point. The vehicle log shows one line at the completion: `Takeoff hold: target N .. E .. m ..., estimate N .. E .. m ..., target - estimate ..`.

**System identification (vertical thrust, 2026-11-23):** While hovering at about 0.7 m (ALT_HOLD or POS_HOLD; raise it with the API `up 20`), a small signal is added to the total thrust so that the response from thrust to vertical acceleration and height is recorded. `sysid thrust multisine <amp%> <s>` (8 sine waves from 0.4 to 8.9 Hz; amplitude above 0 and at most 10 %, length 2 to 30 s), `sysid thrust step <amp%> <half-period s> <count>` (positive and negative steps; amplitude x half period at most 4.0 %.s, half period at least 0.2 s), `sysid thrust stop` (cancel). The amplitude is a ratio of the hover thrust. Replies: `ok`, `error excitation rejected: <reason>`, `error excitation aborted: <reason>`, `error flight ended`. Reasons: `not_airborne`, `mode`, `busy`, `amplitude`, `duration`, `step_limit`, `battery`, `height`, `tof`, `tilt`, `not_settled` (at the start); `height_window`, `height_error`, `stick`, `cancelled`, `flight_ended`, `preempted` (while running). Start conditions: height 0.35 to 0.9 m, battery at least 3.8 V, ToF valid, small tilt, guidance still (within the 5 s wait: altitude error at most 0.05 m, vertical speed at most 0.1 m/s). While running, the signal returns to 0 over 0.25 s and the run ends if the height leaves 0.25 to 1.05 m, the altitude error exceeds 0.15 m, the ToF becomes invalid, the tilt exceeds 0.2 rad, the mode changes, the pilot moves a stick, the battery falls below 3.6 V, the run is cancelled, or the craft lands or disarms (at once on DISARM or `emergency`). Capture with `sf log wifi` in another terminal, analyse with `sf sysid thrust-fit <log>`, fly the whole sequence with `sf sysid thrust-excite`. Example: `takeoff`, `up 20`, `sysid thrust multisine 5 20`.

**Safety rules (API):** (1) Hold the paired transmitter at neutral (moving a stick releases the API guidance at once = pilot priority; mode switches are edge-applied, so a switch left in place does not hinder the API). (2) The comm-loss failsafe (auto-landing) is always active under the API. (3) A move is limited to 3 m per command and the target altitude to 0.2-1.2 m (the altitude ceiling `kAltitudeCeilingM`). A command that asks for more is **executed with the clamped value and still replies `ok`** (the move is shorter than asked, the height stops at the ceiling; the vehicle log carries one warning, `target altitude clamped to the 1.20 m ceiling`).

**Flip is disabled by default (`flip.enable` = 0).** The first hardware flip failed and the analysis is still open. While disabled, the API `flip` replies `error flip: disabled` and the FLIP button is rejected too (vehicle log: `Flip button: rejected (Disabled)`). Enable it only for supervised tests over a safety net: `param set flip.enable 1` (applies immediately, no reboot; `param save` to persist) and set it back to 0 afterwards.

**Flip:** sent via the Tello-style network API (`flip <l/r/f/b>`, UDP :8889 — see
`tools/stampfly_py/` and `docs/architecture/tello-api-reference.md`). Requires
ALT_HOLD/POS_HOLD, altitude above ground **>= 1.0 m**, near-level and steady flight,
battery **>= 3.6 V** under load, and >= 2 s since the previous flip; otherwise it
replies `error flip: <reason>`. The vehicle has no upward-facing sensor, so **a
ceiling clearance of start altitude + 0.6 m or more is the pilot's responsibility**.
Indoors, try one direction at a time with a net and a high ceiling (roughly 2 m or
more) first, with battery margin to spare.

**FLIP button:** the controller's FLIP button starts the same maneuver (any FLYING
mode, including ACRO/STABILIZE). The direction is read from the roll/pitch stick
deflection at the moment the button is pressed — whichever axis is held past the
threshold wins that direction; with both sticks near centre it falls back to the
default direction (factory default: Right). Execution conditions are the same as the
API `flip`. A refused press plays the error tone once (and logs one line on the vehicle), and
`status` prints the reason (`flip    : ready` / `flip    : BLOCKED (not steady - hold still ...)`).
When the only reason is the transient NotSteady (tilt/rate/velocity out of bounds), the press is
not refused at once but held for up to 1 s (`flip.button_wait_ms`; 0 = refuse at once) and the
flip starts as soon as the craft settles (error tone if it does not). Disabled, too low, low
battery etc. are refused immediately. Holding the button down does not re-request — one press
requests once; release and press again to fire the next one.

## 5. Pairing Procedure

Binds one transmitter to one vehicle to prevent crosstalk. See [`pairing_plan.md`](pairing_plan.md);
for the background on the classroom cross-pairing fix, see
[`docs/plans/pairing-methods-plan.md`](../../../docs/plans/pairing-methods-plan.md).

1. Power on the vehicle. **If unpaired it auto-enters Pairing** (blue fast blink + tone) and broadcasts
   a PairingPacket (its MAC) every 500 ms.
2. **Put the controller into pairing mode** (it scans CH1-13 and keeps collecting every vehicle it
   receives into a candidate table — it does not adopt the first packet).
3. The controller's LCD lists the candidates (vehicle MAC last 4 hex digits + channel, strongest
   signal first). The user picks one from the list and confirms; the controller then unicasts a
   ControlPacket to that vehicle.
4. **The vehicle only treats a ControlPacket as a bind candidate when it is addressed to itself**
   (`drone_mac` matches this vehicle's own MAC's lower 3 bytes). A packet from a neighboring
   controller that picked a different vehicle is never a candidate here (the count is tallied in
   `pair status`'s `rejected` field).
5. The vehicle fixes the source MAC of a packet addressed to itself as its peer → **Paired** (blue
   blink stops → green solid). The peer MAC is saved to NVS and restored on the next boot.
6. Thereafter ControlPackets from any other transmitter are dropped (against interference).

### Vehicle ID (label, last 4 hex digits of the MAC)

The controller's candidate list shows each vehicle as its "MAC last 4 hex digits" (e.g. `A1B2`).
To avoid mix-ups, put a sticker with these 4 digits on each vehicle. Read the value with the USB
CLI `mac` command (connect with `sf monitor`):

```
> mac
MAC: XX:XX:XX:XX:XX:XX
Label: XXYY
SoftAP SSID: StampFly-XXYY
SoftAP BSSID: XX:XX:XX:XX:XX:ZZ (= MAC + 1, ESP32 rule)
```

The boot log also prints one `Own MAC: .. Label: XXYY` line every time (visible if the monitor is
already open when power is applied).

**Relation (ESP32 rule):**

| Value | Origin / relation |
|-------|-------------------|
| Vehicle ID (label, controller candidate list, tail of the SoftAP SSID `StampFly-XXYY`, Tello-compatible `sn?`) | last 4 hex digits of the *station* MAC (the ESP-NOW source address). **This is the vehicle's single identity** |
| SoftAP BSSID (the access point's MAC a Wi-Fi scanner shows) | station MAC + 1 (last byte). ESP32 cannot give two interfaces the same MAC, so it differs from the SSID tail (= vehicle ID) by one |

**Re-pair / clear**: on-board button long-press 3 s (on the ground or held in hand), or CLI `unpair`. `pair status`
shows this vehicle's own MAC/label, the PairingState, the bound MAC, and the rejected-packet count:

```
> pair status
own mac : XX:XX:XX:XX:XX:XX (label XXYY)
pairing : Paired
bound   : XX:XX:XX:XX:XX:XX
rejected: 3 (packets addressed to a different vehicle)
```

**Important**:
- **Several pairs may enter pairing mode at the same time.** Because the vehicle only treats
  packets addressed to itself as candidates (step 4), a neighboring controller's packets alone
  cannot cause a cross-pair.
- However, **the controller's candidate list also shows any other vehicle's label that is within
  radio range.** Picking from the list is still a human action, so **always pick the row matching
  the label stuck on your own vehicle.** Picking another pair's label by mistake does complete a
  pairing with that vehicle (the vehicle-side destination check prevents an *unselected* vehicle
  from being picked up by accident — it does not prevent a *deliberately wrong* selection from
  working).
- The final check is **the vehicle's LED turning green** (the sign of a successful pairing). If
  you pick the wrong label, that other vehicle's LED turns green while the vehicle you meant to
  pair keeps blinking blue — so the mistake is noticeable.

## 6. CLI Commands

Connect over USB serial (USB Serial/JTAG); type at the `stampfly>` prompt. `help` lists commands, TAB
completes.

| Command | Args | Description |
|---------|------|-------------|
| `param` | `[list\|get <name>\|set <name> <val>\|save]` | Read/write parameters (validated, NVS) |
| `status` | — | State/mode/arm, pairing, attitude, altitude, battery, sensors, the 400 Hz loop period (`loop` lines), finiteness of the control values (`finite` line), free internal memory (`heap` line) |
| `sensor` | `[imu\|mag\|baro\|tof\|flow\|power\|all]` | Print sensor readings |
| `version` | — | Firmware name / build date |
| `mac` | — | Show this vehicle's MAC and its 4-hex-digit label (for the vehicle sticker) |
| `pair` | `[start\|status]` | Re-enter pairing / show bind |
| `unpair` | — | Clear bind and re-enter pairing |
| `sound` | `[on\|off]` | Enable/disable the buzzer (NVS) |
| `led` | `<0-255>` | Body LED brightness (NVS) |
| `motor` | `[test <1-4> <0-100> [sec]\|all <0-100> [sec]\|stop]` | **Bench motor test (DISARMED only — props off!)**. M1=FR M2=RR M3=RL M4=FL. Optional last argument = run time in seconds (0.1–60, default 2). Example: `motor test 1 30 5`. Also works on the workshop firmware |
| `arm` | — | Request ARM. Accepted **only in STABILIZE / ACRO** (an ARM in ALT_HOLD / POS_HOLD starts an auto-takeoff, so it is refused with `refused: the CLI arms only in STABILIZE or ACRO ...`). The pre-arm gates (calibration, voltage, pairing, tilt, downward ToF) are the same as for the transmitter and the button. **No transmitter packet is needed.** Prints one result line (`ok: armed (state ARMED_GROUND, mode STABILIZE)` / `refused: <reason>`). An armed craft idles its motors: keep clear of the propellers |
| `disarm` | — | Request DISARM. Accepted **whoever armed the craft**. On the ground, in TAKEOFF and in STABILIZE / ACRO in flight it stops the motors at once; in ALT_HOLD / POS_HOLD in flight the first request starts an auto-landing (`ok: auto-landing started ...`) and a second one while landing stops the motors at once (the transmitter's rule). When not armed: `no change: not armed` |
| `emergency` | — | Stop the motors at once in every armed state (no auto-landing): `ok: motors stopped (state FLYING -> IDLE_GROUND)` |
| `mode` | `[stabilize\|acro]` | Select the flight mode; no argument shows the current one. **Only `stabilize` and `acro` can be selected** (ALT_HOLD / POS_HOLD cannot from the CLI). It goes through the `requestModeChange` the transmitter's mode arbitration uses: accepted in IDLE_GROUND, ARMED_GROUND and FLYING, refused in TAKEOFF, LANDING, FLIP ... **On the ground before ARM (IDLE_GROUND), once a transmitter packet has arrived, the transmitter's switch position is re-applied, so the choice may be put back** (`changed, then put back to ... by the transmitter's switch position`); when no packet has ever arrived the choice stays. After ARM it stays until the next switch edge. Returning to the ground by DISARM resets the mode to STABILIZE |
| `magcal` | `[start\|stop\|status\|save\|clear]` | Magnetometer hard/soft-iron calibration: `start` → rotate the craft in all orientations (figure-8, ~100+ samples) → `stop` (sphere fit) → `save` (NVS). Yaw aiding engages at the next boot; enable fusion with `param set eskf.use_mag 1`. Uncalibrated mag is automatically kept OUT of the fusion |
| `uwb` | — | Show the distances and the position measured by the UWB module, and the ranging and solver times (record only; exists only in a build with `CONFIG_SF_ENABLE_UWB`; `docs/plans/uwb-positioning.md`) |
| `stack` | — | Table of the stack usage of every task (units: bytes). **DISARMED only**: while armed it is refused with `refused: stack scan briefly holds the scheduler — land/disarm first` (looking a task up by name holds the scheduler briefly, which could delay the 400 Hz loop). See "Reading the stack usage" below |
| `reboot` | — | Restart the flight controller. **DISARMED only**: while armed it is refused with `refused: reboot stops the motors — land/disarm first` (the restart stops the motors at once; the same form as the refusal of `param save` while armed) |

**The `status` lines during a downward-ToF silence episode, and the second line of `sensor tof`:**

| Output | When it appears | What to do |
|--------|-----------------|-----------|
| `modeblock: REFUSED (...)` | Only while a request for ALT_HOLD / POS_HOLD was refused during a downward-ToF silence episode (no refused request: no line). The text in brackets says: on the ground, it applies by itself when the episode ends; in flight, the request was consumed and the switch must be flipped again after the ToF recovers | On the ground: wait. In flight: flip the switch again after the ToF has recovered (after the yellow blink has stopped) |
| `tof     : SILENT - <reason> (altitude not vouched for; status stamp age <N> ms)` | During a downward-ToF silence episode (or when the failsafe status is no longer refreshed). The reason is `no new sample`, `only invalid samples while flying`, `estimator has not re-acquired the ToF yet` (the output is back but the estimator has not taken it in) or `failsafe status is stale` (the status is no longer updated). `<N> ms` is the age of the status stamp | Check the sensor connection and power; after it returns wait about 1 s (ARM is refused until then). For `failsafe status is stale` suspect a stopped firmware task and reboot |
| Second line of `sensor tof`: `tof_f: <distance> m  status=<n>` or `tof_f: absent` | The first line is the downward ToF. The second is the front ToF (an optional sensor): its distance and status code while it is fitted and running, `absent` when it is not fitted or was stopped after repeated failures | `absent` means there is no front ToF or it was stopped; it does not affect the downward-ToF judgement |

**Reading the 400 Hz loop period** (the `loop` lines of `status`): shows, as totals since boot, whether ImuTask and ControlTask keep the 2.5 ms period. The `armed` rows count only the cycles that began while armed; use them to judge a flight.

| Value | Healthy | Meaning |
|-------|---------|---------|
| `late` | does not grow at the ARM instant (0 on the ground) | Wakes that came more than 1.5 periods (3.75 ms) after the previous one = missed 400 Hz ticks |
| `period max` | about 2.5 ms on the ground (up to about 3 ms with jitter); below 10 ms once the ARM-instant stall is fixed | Longest interval between two consecutive wakes. About 5 ms means one tick was dropped, about 7.5 ms two |
| `busy max`, `over budget` | `busy max` below 2.5 ms, `over budget` 0 | Longest time of one cycle (preemption by higher-priority tasks included) and the number of cycles longer than 2.5 ms |

**Reading the per-step time** (two log lines printed every 60 seconds; read them on the USB console): shows which step of a cycle the time goes to, over the preceding 60-second window. The `ImuTask: 400Hz load: busy_avg=...` line comes just before them. These two lines appear only in a build with `config::IMU_STEP_TIMING_ENABLED` (`main/config.hpp`) set to true. The default is false: enabling it adds clock reads and bookkeeping to the 400 Hz cycle (on the real craft the over-budget cycles became about 3 times as frequent), so enable it only to diagnose.

```
ImuTask: step us (n/avg/max): read=24000/210/480 predict=24000/830/1290 tof=1800/410/700 front=24000/20/60 flow=6000/520/900 mag=1500/90/200 baro=3000/60/150 rest=24000/180/650
ImuTask: over-budget cycles 142: flow+tof=88 flow+baro=21 flow=19 tof+mag=9 none=5; max updates in one cycle: tof=1 front=1 flow=2 mag=1 baro=2
```

| Value | Meaning |
|-------|---------|
| Each step of `step us (n/avg/max)` | `n` is the number of cycles in which the step ran, `avg` the mean duration of one run [us], `max` the longest [us]. `read` is the BMI270 SPI read, the frame transform and the `sensor_imu` publish; `predict` the estimator prediction; `tof`, `front`, `flow`, `mag`, `baro` the observation updates of the downward ToF, the front ToF (log only), the optical flow, the magnetometer and the barometer; `rest` the whole cycle minus the steps above (tilt monitor, the `system_status` and `estimate_state` publishes, ...) |
| `n` of an observation step | Cycles in which that kind had a sample. When one cycle holds several samples, the cycle's total counts as one run. Cycles without a sample are not counted (the time of merely polling the queue falls into `rest`) |
| `over-budget cycles N` | Cycles whose whole length (wake to the notification of ControlTask) exceeded 2500 us. The `busy` of the `400Hz load` line stops before the estimate publish, so the two counts can differ slightly |
| `flow+tof=88` and so on | For the over-budget cycles, the count per combination of the observation kinds processed in that cycle (the 8 most frequent). `none` is a cycle with no observation. Combinations beyond the 8 are summed as `others=` |
| `max updates in one cycle` | The largest number of samples of one kind processed in a single cycle |

Example of reading: if `flow+tof` accounts for most of the overruns and the `max` of `flow` plus the `max` of `tof` is close to 2500 us, observation updates landing in the same cycle are the cause. If `none` is large, or the `max` of `predict` is, suspect something other than the observations (the estimator prediction, preemption by a higher-priority task).

How to check: (1) After boot, run `status` and see that `late` of `imu all` and `control all` is small. (2) ARM, wait a few seconds, DISARM, run `status` and read `late` and `period max` of the `armed` rows (if the 50 ms-class stall at the ARM instant is fixed, `period max` stays below 10 ms; a 5 ms-class delay that continues in 13-22% of the cycles while armed is a separate, unresolved issue, and `late` not reaching 0 is not a failure of this fix). (3) A delay that shows on `imu` and not on `control` is on the ImuTask side; a delay on `control` only means the control computation takes longer than one period or ImuTask skipped the notification after a failed BMI270 read. A delay on `imu` also includes delay of the `esp_timer` task that issues the 400 Hz tick. (4) Log lines on the USB console appear up to 10 ms late (so that the 400 Hz tasks never wait); a burst the ring could not hold prints `log sink full: N lines dropped` where the lines went missing. In the TCP CLI, warnings raised while a command runs still go straight to that connection.

**Reading the finiteness of the control values** (the `finite` line of `status`): shows, for ARMED control cycles only and as totals since boot, whether NaN (not a number) or infinity appeared in the control computation. A NaN does not stop the craft (detection and recording only), but at the motor output a motor whose value is not finite is driven with output 0.

| Display | Meaning | Action |
|---------|---------|--------|
| `finite  : no armed cycle checked yet` | not armed yet | check after a flight |
| `finite  : all control values finite (N armed cycles checked)` | healthy: every value was finite in the N cycles checked | none |
| `finite  : NON-FINITE in D of N armed cycles; first at <boundary>, T s after boot` | D of the N cycles held a NaN / infinity. `<boundary>` is where it was first seen (`estimate input`, `setpoint input`, `control reference` = outer-loop output of the controller, `control output` = controller output (the rate PID output), `mixer output`, `motor command`) and T is the time since boot | compare with the flight log to find the cause; the more upstream the boundary, the closer to the cause |
| `cycles per boundary: estimate ..., setpoint ..., reference ..., controller ..., mixer ..., motor ...` | per boundary, the number of cycles that held a non-finite value | the most upstream boundary that is not 0 points to where it came from (a NaN travels to every boundary downstream) |

**Reading the free internal memory** (the `heap` line of `status`): `heap    : internal free A B, minimum since boot M B, largest block L B`. Units are bytes. `internal free` is the total free internal RAM now, `minimum since boot` is the lowest the free amount has been since boot, and `largest block` is the largest single contiguous block that can be allocated now. Internal RAM is small: when `minimum since boot` is small, allocations for a new task or for communication (WiFi etc.) can fail; when `largest block` is small, a large allocation (a task stack, for example) fails even if the total is enough. No pass/fail figure exists yet (awaiting measurements).

**Reading the stack usage** (the `stack` command): one row per task: `name  size  min free  used max  core  prio`. All sizes are in bytes. `size` is the allocated stack (for our own tasks the value in `config.hpp`; `-` for ESP-IDF's tasks, which cannot be read), `min free` is the smallest remaining free stack since boot (the value of `uxTaskGetStackHighWaterMark()`; in ESP-IDF it is bytes, not words), `used max` is `size - min free` (only where `size` is known), `core` is the core it runs on (`-` if not pinned) and `prio` is the priority. The last line gives the sum of `size` over the tasks whose size is known and the sum of `min free` over all the rows shown. It lists our 17 tasks and the ESP-IDF tasks that can be found by name (`main`, `esp_timer`, `ipc0`, `ipc1`, `IDLE0`, `IDLE1`, `Tmr Svc`, `wifi`, `sys_evt`, `tiT`, `console_repl`); a name that cannot be found prints no row. A task with a small `min free` is close to overflowing its stack. The value is the worst case since boot, so read it after exercising ARM, flight, a WiFi connection, `param save` and so on, with the craft disarmed. No pass/fail figure exists yet (awaiting measurements).

**Reading the diagnostics without a USB cable (WiFi capture):** in flight there is no USB cable, so neither the `loop` and `finite` lines of `status` nor the USB console log (state transitions, "Landing detected (...)", failsafe, reasons for refusals) can be seen. The same content is in the bundle of a WiFi capture (`sf log wifi`). Before the flight start a capture longer than the flight (`sf log wifi -d 120 -o flight1`) and read it after landing as follows.

| What to read | How | How to interpret |
|--------------|-----|------------------|
| 400 Hz loop period | The `imu loop:` and `control loop:` lines of the "Diagnostics" block of `sf log info flight1` (the last values of the capture). The time series is the `loop_timing` stream of the bundle (1 Hz, columns `imu_*`, `control_*`) | The same items as the `loop` lines of `status`: `late` is the number of late wakes, `period_max` the longest wake interval [us] (about 2500 is healthy), `busy_max` the longest busy time [us], `over_budget` the cycles longer than 2500 us. Everything after `armed:` counts armed cycles only; use it to judge a flight. The counts are totals since boot, so they include what ran before the capture. To see when a count grew, take the difference of the rows of `loop_timing` |
| Finiteness of the control values | The `nonfinite:` line of the same block. The time series is the `nonfinite` stream | `detected D of N armed cycles`. When D is not 0, the number after `first boundary` is where it was first seen (0 estimate input, 1 setpoint input, 2 outer-loop output of the controller, 3 controller output, 4 mixer output, 5 motor command; 255 = none). The counts per boundary are columns of `nonfinite` |
| ToF measurement quality | The `ToF bottom` and `ToF front` lines of the same block (the last 1 Hz values). The time series is the `tof_diagnostics` stream | `signal` is the return signal (the smaller, the weaker the reflection and the less stable the range), `ambient` the ambient light, `sigma` the estimated standard deviation of the range [mm], `range_status` 0 = valid, 254 = every target invalid, 255 = no target. In a flight where the ToF dropped out, look at whether `signal` fell and `ambient` or `sigma` grew just before it (together with the distance in `tof_bottom` and `tof_silence`). `front` is all 0 when the front sensor is absent. Reference values for healthy hardware are to be set from repeated captures |
| Loss in the log paths | The `log paths:` line of the same block. The time series is the `link_health` stream | When `log_stream_overflow`, `send_drops` or `entry_drops` is not 0, a numeric stream has a gap somewhere (a `seq` jump in `sf log check`). `text_dropped_lines` is the number of text-log lines the vehicle dropped |
| Log lines | `sf log info flight1 --text`. Filter with `--grep "Landing detected"`, `--since 12 --until 18` | As `[vehicle time s] text`; the vehicle time is the clock of `timestamp_us` of the other streams (in seconds). `*** N lines dropped here ***` means log lines are missing at that place, `[truncated]` that a line was too long and cut. Lines logged before the capture started (the boot log, for example) do not arrive |

During a capture the 50 Hz monitoring telemetry (:5005) stops (the analysis stream owns the bandwidth). Log lines are sent at most every 100 ms and only when a line was logged (about 2 lines/s in a typical flight). A burst of many lines in a short time can lose lines, but the loss is visible in `dropped_before` and `text_dropped_lines`.

Every command publishes a FACT on a topic and the owning task applies it (e.g. `motor` → `motor_test`
→ ControlTask; `sound`/`led` → `ui_command` → NotifyTask; `unpair` → `button_event` → StateTask; `arm`/`disarm`/`emergency`/`mode` → `api_command` → StateTask). The four flight commands use
the same entry (`api_command`) as the API's flight verbs, the StateTask (StateManager) decides, and **the transmitter's messages
(`command_setpoint`, `pilot_request`) are not touched**, so the communication-loss watch is not affected; the command watches the
state for at most 120 ms and prints the result (full rules: `detailed_design.md` §3.1 "CLI input columns"). So a
future WiFi/UDP receiver can inject the same topics to add **WiFi control without changing the command
implementations** (§7).

**Known problem:** In a manual mode (ACRO / STABILIZE) the craft in ARMED_GROUND can lift off even with the throttle below 0.5, so being in that state does not guarantee being on the floor (not fixed; the API `land` is refused in ARMED_GROUND in a manual mode).

The legacy vehicle has ~50 commands (flight: `takeoff`/`hover`/`jump`; Tello-style moves and queries:
`battery?`/`height?`; `trim`/`gain`/`magcal`/`comm`/`wifi`). These are for autonomous flight / WiFi /
Tello compatibility and are ported to vehicle on demand. This CLI (TCP 23) has no flight, move or query
commands; the equivalent operations go through the UDP 8889 API (from the PC: `sf takeoff`, `sf land`,
`sf battery` and the like; `docs/commands/flight-commands.md`).

## 7. Future WiFi Control (Direction)

Because every CLI command is implemented as a topic publish, adding a UDP/TCP receiver that injects
the same topics (`motor_test` / `ui_command` / `command_setpoint`, …) adds WiFi control **without
changing the command logic**. The receiver layer (UDP server) is future work.
