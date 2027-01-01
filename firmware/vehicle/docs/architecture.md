# vehicle Architecture Design
# vehicle アーキテクチャ設計書

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

本文書はvehicleのアーキテクチャ設計を定義する。要件定義書（requirements.md）に基づき、以下の5つのサブ工程を記述する。

| サブ工程 | 内容 |
|---------|------|
| 3-1. 責務分割 | 14コンポーネントの定義 |
| 3-2. インターフェース設計 | 軽量Pub-Sub、トピック定義、データ型 |
| 3-3. 状態機械設計 | 状態遷移の実装方針 |
| 3-4. データフロー設計 | データの流れと同期方式 |
| 3-5. タスク設計 | FreeRTOSタスクへのマッピング |

## 2. 責務分割（14コンポーネント）

### レイヤードアーキテクチャ

```
┌─────────────────────────────────────────────────────┐
│  Application Layer    タスク: StateTask, etc.         │
├─────────────────────────────────────────────────────┤
│  Service Layer        状態管理, 通知, ログ, 通信        │
├─────────────────────────────────────────────────────┤
│  Algorithm Layer      状態推定, 制御, フィルタ          │
├─────────────────────────────────────────────────────┤
│  HAL Layer            IMU, Motor, LED, ToF, etc.      │
├─────────────────────────────────────────────────────┤
│  BSP Layer  (sf_board)  共有HW資源の唯一の所有者:        │
│                         I2C/SPI bus, LEDC timer,     │
│                         esp_netif, event_loop, NVS    │
├─────────────────────────────────────────────────────┤
│  Hardware             ESP32-S3 peripherals            │
└─────────────────────────────────────────────────────┘
```

**BSP（Board Support Package）層の役割:** 複数の HAL コンポーネント（ToF / Baro / Mag / Power 等が共有する I2C バス、IMU が使う SPI バス、Motor / LED / Buzzer が共有する LEDC タイマー、WiFi / ESP-NOW が必要とする esp_netif と event_loop など）を **唯一の場所で所有・初期化する**。各 HAL は `sf_board` から bus handle を借りて動作する（extern グローバル禁止）。詳細は [`hardware_init.md`](hardware_init.md) を参照。

### コンポーネント一覧

| # | コンポーネント | 責務 | レイヤー |
|---|---|---|---|
| 1 | センシング | センサからデータを読み、トピックに発行 | HAL |
| 2 | 状態推定 | センサデータから姿勢/位置/速度を推定（差し替え可能） | Algorithm |
| 3 | 状態管理 | モード遷移、ARM許可判定、onExit/onEnterコールバック | Service |
| 4 | フェイルセーフ | 異常検出、system.alert発行（状態管理より上位） | Service |
| 5 | 離着陸マネージャー | 地上/空中判定、TAKEOFF/LANDINGモード統括 | Service |
| 6 | 制御 | セットポイント追従演算（差し替え可能） | Algorithm |
| 7 | アクチュエーション | ミキサー＋安全チェック＋モーター出力 | HAL |
| 8 | コマンド処理 | 全入力ソース吸収・正規化・調停→セットポイント | Service |
| 9 | 通信 | ESP-NOW/UDP/WiFi/TCP送受信（物理レイヤー） | HAL |
| 10 | ナビゲーター | ウェイポイント、経路計画（将来） | Algorithm |
| 11 | キャリブレーション管理 | バイアス測定・保存・適用（タスクなし、コールバック駆動） | Service |
| 12 | パラメータ | パラメータ保持・変更・永続化 | Service |
| 13 | データロガー | Telemetry/Data Stream/Blackbox | Service |
| 14 | 通知 | LED/ブザーで状態表示（HAL直接操作） | Service |

### 設計原則

- **「検出」と「判断」の分離**: センシングが事実を報告（publish）、状態管理が判断する
- **インターフェース統一**: 制御・状態推定は差し替え可能な統一インターフェース
- **コールバック集約**: 状態遷移のリセット処理はonExit/onEnterに集約
- **疎結合**: コンポーネント間はPub-Subトピック経由で通信、直接依存しない

### 横断ルール（v3）

旧 vehicle/ で発生した依存関係の絡み合い、組み込み制御業界標準パターン、教育用ファームとしての要請をまとめた 16 項目。実装はこれらに違反しないこと。違反を発見したら設計矛盾として即時報告する。

**HW / 起動シーケンス**

| # | ルール |
|---|------|
| R1 | `sf_board` が共有 HW 資源（I2C/SPI/LEDC/esp_netif/event_loop/NVS）の唯一の所有者である |
| R2 | HAL は Config 経由で bus handle を借用する（2 段階初期化、戻り値は `esp_err_t`） |
| R3 | `main.cpp` は線形・宣言的（Phase 0→1→2→3→4 を読めば起動順序が完全に分かる） |
| R4 | 失敗を 3 段階に分類: Critical = `abort()`、Optional = `sensor_present(id) = false` で続行、Recoverable = task ループ内 retry + ログ throttle |

**コンポーネント間通信**

| # | ルール |
|---|------|
| R5 | データ共有は Pub-Sub Topic のみ。複数 producer / 複数 consumer が同じバッファに無ロック並走することを禁止 |
| R6 | CLI コマンドはレジストリパターン（`{name, callback}` 配列で登録）。CLI 用の extern グローバルポインタを作らない |
| R7 | 同期手段は **3 種類のみ**: Pub-Sub Topic / `xTaskNotify` / `std::atomic`。`volatile bool` の散在を禁止 |

**学習者対応（4 階層アクセス）**

| # | ルール |
|---|------|
| R8 | 公開 API は `sf::api` namespace、内部 API は `sf::internal` namespace に分離。学習者は `sf::api` のみを include する |
| R9 | `docs/topic_reference.md` を Topic SSOT 文書とする。Topic 追加時は同時に表を更新する PR 必須 |
| R10 | 学習者バイパス機構を提供（`params::sim::use_true_*` 等で Estimator/Controller を素朴化、SILS/学習段階で各層を独立検証可能） |
| R11 | Guidance / Navigation Topic を予約定義（`command_target`, `nav_path`）。実装は将来でも、置き場所と入出力契約を今決める |
| R12 | `firmware/workshop/` の HAL をコピーせず、vehicle の HAL を共有する。Workshop API は L0 ラッパーとして再実装する |
| R17 | モータミキサー（配分＋モータ曲線）は `sf::app::mixer()` を差し替え口とする単一の正典実装を持ち、L0/L1 双方が同じ実装を共有する（独自複製を禁止）。ミキサーへの入力は常に物理量（推力[N]・トルク[Nm]）とし、経験定数でduty直値に丸め込まない（詳細は §2「ミキサー差し替え口」節、実装は将来でも今契約を決める＝R11 と同じ原則）。設計提案・未実装、現状は `ws_internal.hpp` が独自の簡易線形ミキサーを複製している（既知の乖離、詳細は次節参照） |

**Topic 運用**

| # | ルール |
|---|------|
| R13 | 各 task ヘッダに `@publisher` / `@subscriber` アノテーションで Topic 利用関係を明記する |
| R14 | 各 Topic に `overflow_count` を内蔵し、telemetry / sensor_health から監視可能にする |
| R15 | `sensor_health` Topic を `sf_board` が 1Hz publish（各センサの presence / last_update_us / quality） |
| R16 | タイムスタンプ付きデータ（`CommandSetpoint` 等）は subscriber 側でタイムアウト判定し、Failsafe 発動の根拠とする。判定は `sf::SilenceWatch`（`sensor_freshness.hpp`）で行う（新サンプルの経過は符号付き、停止時間は飽和）。**判定器は Failsafe が持ち**、結果は「イベント」（`system_alert`）と「継続状態（レベル）」（`failsafe_status`）の 2 本で他へ渡す。現在の対象は通信断（`CommandSetpoint`）と下向き ToF 出力停止（`sensor_snapshot.tof_timestamp`）。**ToF の判定は「出力停止のエピソード」**: 新サンプルが 0.3 s 来ない、または飛行中（TAKEOFF・FLYING）に無効サンプルだけが 0.5 s 続くと始まり、**サンプルが届いたときでなく、推定器が ToF を取り込み直したとき**（小さなイノベーションでの採用が 10 回連続し、かつ ToF のサンプルが 1 s 途切れずに届く）に終わる（`tof_health` → `failsafe_status.tof_silent`、`detailed_design.md` §3 注12）。**読む側は `failsafe_status` を `sf::FailsafeStatusGuard`（`failsafe_status_guard.hpp`）に通す**: 1 s 更新されない状態（Failsafe の停止）は出力停止と読み、最後の「出力停止でない」を採用しない。単発の範囲外（サンプルは来るが無効）はエピソードではなく、気圧計と合わせて後段で扱う |

### アーキテクチャ不変条件（INV — 要件変更時に必ず再照合する）

横断ルール R が「コンポーネント間の構造規約」であるのに対し、INV は **個々の制御則・状態機械が常に満たすべき設計契約**である。**新機能の追加や要件変更で、ある機能の前提が変わったときは、ここに列挙された INV と、それを参照する `@design` タグを必ず再照合し、古い前提を持つ既存コンポーネントを洗い出して直すこと（リップル確認）。** SILS がたまたま通っても INV 違反は既存動作の破壊とみなす。違反・矛盾を見つけたら設計矛盾として即時報告する。

**なぜこの節があるか:** 「姿勢は常にパイロット」の原則で離陸を統一パイプラインに載せても、着陸（`computeLanding`）が「フェイルセーフ専用・スティック無視」という別の前提の並列経路として残っていると、パイロット起動の自動着陸を足したときに前提の食い違いを見落とし、着陸中にロール/ピッチが効かない不具合になる（実機で確認された不具合）。原則がコメントや作業の文脈にしか無いと、後の変更で失われる。そこで INV を必読文書に明文化し、機械的に照合できる契約として固定する。

| # | 不変条件 | 根拠／参照 |
|---|---------|-----------|
| INV-1 | **全鉛直フェーズ（Grounded / TakeoffClimb / Airborne / Landing）は単一の姿勢＋レートパイプラインを共有する。** いかなるフェーズも独自の姿勢則・並列の制御パイプライン（別関数での丸ごと上書き）を持ってはならない。フェーズが変えてよいのは**鉛直チャネル（推力／降下率）と、その鉛直フェーズ特有の遷移条件のみ**。（付記: 制御則そのものは全フェーズ同一のまま、`Grounded` の間だけ姿勢/レート PID の積分器の更新を止める＝保持する。床に拘束された機体が追従できない設定点を積分して巻き上がるのを防ぐため。`detailed_design.md` §3 注11。）| 並列経路は前提のズレを隠す。`pid_controller.cpp::compute()` の `phase_` switch が唯一の鉛直分岐点 |
| INV-2 | **空中の全フェーズで、姿勢チャネル（roll/pitch/yaw）の設定点の出所は操縦者（Pilot）である。** 出所が Pilot 以外になるのは次の 2 つに限る: (a) リンク途絶 — 設定点の新鮮さ（R16 のタイムアウト）で判定する。**リンク途絶（途絶した、または一度も届いていない。送信機のない API だけの飛行を含む）では、古いスティックを使わない**: POS_HOLD 以上の LANDING は打ち切り高度（`kLandingPositionHoldCutoffM` = 0.08 m）より上で、中立のスティックで位置保持を続け（保持の目標は FLYING のものを引き継ぐ。着陸の命令で取り直さない）、それ以外（打ち切り高度より下、下向き ToF の出力停止、POS_HOLD 未満のモード、LANDING 以外のフェーズ）は単一の判定で水平化する（Zero）。(b) 操縦者が明示的に起動した有限時間（通常 0.6 s 程度。打ち切り経路も全フェーズにタイムアウトがあり有限）のシーケンス状態（Sequence。現状は FLIP のみ。TAKEOFF/LANDING は鉛直チャネルだけを自動化し姿勢は Pilot のまま）。フェーズ名で姿勢を 0 固定しない。シーケンスは規範表の行で自動化する軸を宣言し、終了は単一の判定で通常則に戻る。 | 実機で起きた不具合2件（TakeoffClimb と Landing で姿勢が効かなくなった）の再発防止。FLIP のような操縦者起動のシーケンスにも適用できる一般形。**2026-12-06 改訂:** 送信機なしの API だけの着陸（突風 0.04 N の上昇のあと `land`）では、リンク途絶の水平化が降下の始めから働き、保持が残した水平速度で機体が流れた（SILS `api_land_hold_no_link_gust`: 接地は離陸点から 0.134 m）。リンク途絶でも POS_HOLD 以上は中立のスティックで保持を続けると 0.028 m になった。`land` の時刻 17.00〜21.00 s の 17 点の掃引は、送信機の送信ありのシナリオで変更前 0.019〜0.185 m、変更後 0.015〜0.039 m、送信機なしで変更後 0.007〜0.031 m |
| INV-3 | **「検出」と「判断」を分離する。** 接地・離陸・持上げ等の検出ロジックは検出層（`sf_takeoff_landing` 等）に置き、`publish` した事実を `StateManager` が判断する。制御器や状態機械に検出ロジックを散らさない。センサの出力停止・リンク途絶のような「鮮度」の検出は Failsafe（`system_alert` と `failsafe_status`）、応答の判断は `StateManager`（`tof_silence_policy.hpp` の純関数）、実行は `StateManager` が唯一の遷移実行者。下向き ToF の再初期化も同じ形: 検出と実行は TofTask、「今、試行してよいか」の判断は純関数 `sf::mayReinitializeToF()`（`tof_silence_policy.hpp`。ARM されていない状態だけで許可、`failsafe_status` のエピソード宣言済みが条件）。ToF 出力停止中は、ToF だけで動く接地フラグ（出力停止中は最後の値のまま固定される）を ImuTask が採用せず（`groundContactTrusted()`）、加速度計による接地（ToF なし接地）を検出層（`TakeoffLandingMgr`）が出す。ToF の「取り込み直し」の事実（推定器が採用したか・イノベーション・無効サンプルの継続）は ImuTask が `tof_health` に出し（`sf::ToFHealthTracker`）、Failsafe が判定を `failsafe_status.tof_silent`・`tof_reason` に出す。ARM 中に出力停止のエピソードが始まったら ImuTask が `TakeoffLandingMgr::markAirborne()` で生の接地フラグを「空中」へ倒し、エピソードの間は `groundContactTrusted()` が「ARM 中＝空中」を返し続ける（エピソードは推定器が ToF を取り込み直すまで続く。サンプルが戻っても生のフラグは採用しない）。**推定器の位置・速度の固定を解く判断は、接地フラグとは別の事実 `TakeoffLandingMgr::isEstimatorReleased()`（専用の高さ `kEstimatorReleaseHeightM`）を検出層が出し、ImuTask の `applyVerticalGroundHandoff()` だけが読む**（`estimatorHoldTrusted()`。ToF 出力停止中は `groundContactTrusted()` と同じ規則）。接地フラグ（空中側 `kTakeoffAirborneBandM`）のほかの使い手は変わらない（`detailed_design.md` §3 注16）。 | 設計原則「検出と判断の分離」、§4 |
| INV-4 | **状態機械の各 (状態 × 入力) セルは規範表（`detailed_design.md` §3.1）で全て規定される。** 表に無い暗黙の振る舞いを作らない。遷移の追加・変更は表を先に更新する。入力に飛行モードが関わるセル（例: ToF 出力停止は ALT_HOLD・POS_HOLD と ACRO・STABILIZE で応答が違う）は、モードごとに行を分けて規定する（`test/test_tof_silence.cpp`・`test/test_tof_health.cpp`・`test/test_takeoff_policy.cpp` が全セルを検査）。TAKEOFF の完了・中止・通信喪失の判断（手動の完了、自動の完了、床の積極的な証拠による中止、TAKEOFF・FLYING からの通信断着陸）は純関数 `takeoff_policy.hpp`（`decideTakeoff()`・`decideCommLossLanding()`）に置き、床の証拠の検出（`TakeoffFloorWatch`）は ImuTask、判断の実行は StateTask・StateManager が行う（INV-3）。**証拠が「無い」ことを、床にいる証拠として扱わない**（加速度計だけの「床を離れた」を、状態機械の安全判断の判定条件にしない）。制御器の内部には「床を離れた」の判定 `SupportThrustFilter::leftFloor()` が 1 つ残るが、これは支持推力の窓を開くための内部の判定で、他の処理はこの判定を参照しない（`controller_status` にも載せない）。誤っても、窓が早く開けば支持推力が「低く」出るだけ、遅く開けば低くした見積もりが効き続けるだけ（どちらも安全側。`blind_landing.hpp`）。出力停止のエピソード中は、ARM を**全モード（ACRO を含む）**で、ALT_HOLD・POS_HOLD への切り替えを拒否する。拒否したスイッチのエッジは、**飛行中は消費し**（復帰の瞬間にパイロットの操作なしにモードが切り替わらない。パイロットが入れ直す）、地上では持続する。  **明示の DISARM 要求は、どの入力源（送信機・API・CLI）から来ても、誰が ARM したかを問わず、armed の状態で常に受理する**（無人の機体を止められない状態を作らない。機体ボタンのクリックは飛行中を無視する例外。ARM の条件は入力源ごとに違ってよい: CLI の ARM は STABILIZE・ACRO に限る。`detailed_design.md` §3.1「CLI の入力列」）。 **DISARM は ApiTask の後回しの列にも優先する:** armed から IDLE_GROUND への状態の変化を `ApiTask::watchDisarmEdge()` が 1 か所で観測して並んでいた行を全て捨てる（ApiTask は状態を変えず自身の待ち行列だけを管理するので INV-3 を崩さない）。 | モード調停の不具合の再発防止 |
| INV-5 | **モータミキサーへの入力は常に物理量（推力[N]・機体トルク[Nm]）とし、幾何配分（B⁻¹、線形）とモータ曲線（duty変換、非線形・機体依存）の2段に分離する。** どちらの段も経験定数1個に押し込めない（例: `k=0.25/3.7` のように幾何・モータ曲線・電圧補償を1定数に丸め込まない）。学習者が自作するミキサーも含め、全実装がこの入出力契約を満たす。 | `sf sysid fit`/`rate-fit` がミキサーの中身に依存せずに `control_output`（ミキサー手前の物理量）を直接読めるようにするため。workshop と vehicle でミキサーが乖離すると、同定ツールがどちらのミキサーで飛んだログかを判別できず正しく逆算できないため |

### 責務 ↔ ESP-IDF コンポーネント対応表

設計上の14責務は、ESP-IDF のコンポーネント単位に展開すると、以下の対応で実装される。1つの責務がインターフェース層 + 実装層に分かれる場合（差し替え可能設計のため）や、責務に直接対応しない基盤コンポーネント（Pub-Subフレームワーク、数学ライブラリ）が存在する。

| # | 責務 | ESP-IDF コンポーネント | 備考 |
|---|------|----------------------|------|
| 1 | センシング | `sf_hal_bmi270`, `sf_hal_bmm150`, `sf_hal_bmp280`, `sf_hal_pmw3901`, `sf_hal_vl53l3cx`, `sf_hal_button`, `sf_hal_power`, `sf_hal_uwb`（任意） | センサごとに HAL コンポーネント |
| 2 | 状態推定 | `sf_estimator`（インターフェース）, `sf_estimator_eskf`（ESKF実装） | 差し替え可能設計のため2層 |
| 3 | 状態管理 | `sf_state` | — |
| 4 | フェイルセーフ | `sf_failsafe` | — |
| 5 | 離着陸マネージャー | `sf_takeoff_landing` | — |
| 6 | 制御 | `sf_controller`（インターフェース）, `sf_controller_pid`（PID実装）, `sf_app_hooks`（L1 差し替え口: `sf::app::controller()` / `estimator()` / `start()` と既定実装） | 差し替え可能設計のため2層＋差し替え口 |
| 7 | アクチュエーション | `sf_actuator`, `sf_hal_motor`, `sf_app_hooks`（L1 差し替え口: `sf::app::mixer()`、設計提案・未実装、R17/INV-5） | ロジック層 + ハード層 + 差し替え口 |
| 8 | コマンド処理 | `sf_command` | — |
| 9 | 通信 | `sf_comm` | — |
| 10 | ナビゲーター | （未実装、将来） | — |
| 11 | キャリブレーション管理 | `sf_calibration` | — |
| 12 | パラメータ | `sf_core` 内に統合（`params.cpp` の `param_vars`+`table[]` が SSOT） | コア基盤として配置 |
| 13 | データロガー | `sf_logger`, `sf_telemetry` | Blackbox + テレメトリで分離 |
| 14 | 通知 | `sf_notify`, `sf_hal_led`, `sf_hal_buzzer` | ロジック層 + ハード層 |
| — | （責務外）Pub-Sub基盤、データ型、トピック定義、パラメータ基盤 | `sf_core` | 全コンポーネントの基盤 |
| — | （責務外）数学ライブラリ（Vector / Matrix / Quaternion） | `sf_math` | 推定/制御から共有 |
| — | （責務外）BSP — 共有HW資源の所有・初期化 | `sf_board` | I2C/SPI/LEDC/netif/event_loop/NVS の所有者 |

**実装コンポーネント数: 28**（HAL 11 + 責務系 14 + コア基盤 3）

### 学習者の入口（4 階層アクセス）

vehicle は **学習者がレベルに応じて入口を選べる** 並列 API を提供する。Workshop 受講者から HW 学習者、ファーム実装者まで、全員が同じファームウェアを共有しつつ、自分のテーマに集中できる。

| 層 | 名前空間 | 典型ユーザー | できること |
|----|---------|------------|----------|
| **L0: Workshop API** | `ws::*` | Workshop 受講者・初心者 | `setup()` / `loop_400Hz(dt)`、`ws::motor_set_duty()`, `ws::gyro_x()` 等の 30+ 関数で完結。HW・タスク・Topic 知識ゼロでフライト制御まで体験 |
| **L1: Topic API** | `sf::api::*` | 推定・制御・ガイダンス学習者 | Topic を subscribe / publish して自分の ESKF / PID / Navigator を実装。`IEstimator` / `IController` を実装して既存と差替え。**入口は `sf app`**（`firmware/apps/<name>`）: `sf_app_hooks` の `sf::app::controller()` / `estimator()` / `start()`（`app_hooks.hpp`）を実装し、ビルド変数 `SF_APP_DIR` で vehicle の main コンポーネントに組み込む（実機と SILS の `emu_vehicle` で同一ソース） |
| **L2: HAL Direct** | `stampfly::*Wrapper` | HW 学習者 | `BMI270Wrapper.readSensorData()` 等を直接呼び、SPI / I2C / RMT / LEDC を理解。Topic を介さない経路 |
| **L3: BSP Internal** | `sf::internal::board` | ファーム実装者・拡張者 | `sf_board` の getter で bus handle を取得、esp-idf 直叩き。起動順序や HW 資源管理を変更できる |

各層は **並列に共存する** — Workshop 受講者は L0 だけ、PID 学習者は L1 だけ、BMI270 の SPI 通信を理解したい学生は L2 まで降りる。**HW を「隠す」のではなく「学べる」** よう、どの層も完成度高く整備する。

#### L1 の入口（アプリフック）と不変条件の照合

L1 の差し替え口は `sf_app_hooks`（`app_hooks.hpp`）の 3 関数だけである。`ControlTask` は起動時に `sf::app::controller()` から `IController` を、`ImuTask` は `sf::app::estimator()` から `IEstimator` を 1 回だけ受け取り、`app_main()` は全タスク起動後に `sf::app::start()` を呼ぶ（Phase 5）。アプリが無いときは `app_default.cpp` が既定（`PidController`、`estimator.type` による ESKF／相補の選択、何もしない `start()`）を供給し、既定挙動は変わらない。研究用の SNN（`controller.type` = 1、`estimator.type` = 2）は `CONFIG_SF_ENABLE_SNN=y` のビルドでだけ組み込まれ、無効のビルドで選ばれたときは警告を出して PID／ESKF で起動を続ける（任意機能の既定への退避）。アプリは `firmware/apps/<name>/*.cpp` として main コンポーネントに直接コンパイルされる（弱シンボルや同名コンポーネントの上書きは使わない — 理由は `docs/plans/sf-app-sils-plan.md` §2）。

**（設計提案・未実装）** 4 番目の差し替え口として `sf::app::mixer()` を追加し、`Actuator` が起動時に `IMixer` を 1 回だけ受け取る形にする。詳細は本節末尾「ミキサー差し替え口」参照。

| 不変条件 | 照合結果 |
|---------|---------|
| INV-1（単一の姿勢＋レートパイプライン） | フックは `IController` **全体**を差し替える。`compute()` の呼び出し位置・回数は変わらず、並列の姿勢則は生じない。**自作コントローラは鉛直フェーズ（Grounded / TakeoffClimb / Airborne / Landing）の扱いを自身の `compute()` 内で引き継ぐ責務を負う**（`onTakeoff()` / `onLanding()` 等の通知は届く） |
| INV-2（パイロットの姿勢操縦を奪わない） | フックは制御則の実装を替えるだけで、設定点の経路・リンク途絶判定（R16）には触れない。自作コントローラもこの規則を守ること |
| INV-3（検出と判断の分離） | 検出層・`StateManager` は無変更。フックは制御器と推定器の「どう計算するか」だけを差し替える |
| INV-4（状態機械の規範表） | 状態機械に変更なし |
| INV-5（ミキサー入力は物理量、設計提案） | `sf::app::mixer()` は `control_output`（推力[N]+トルク[Nm]）のみを受け取る。学習者が段2（モータ曲線）を粗く近似してもこの契約自体は変わらないため、`control_output` を直接ログすれば同定はミキサー実装に依存しない |

L0（`firmware/workshop`）は `ControlTask` を丸ごと `WorkshopControlTask` に置き換える別の入口であり、L1 のフックとは並列に共存する（本節冒頭の原則どおり）。workshop ビルドは vehicle の `ImuTask` を共有するため `sf_app_hooks` の既定実装を使う。

#### HW 要素から見た入口マッピング

| HW 要素 | L0 (Workshop) | L1 (Topic) | L2 (HAL) | L3 (BSP) |
|---------|-----------|-----------|----------|----------|
| BMI270 IMU | `ws::gyro_x()` | `sensor_imu` | `BMI270Wrapper` | SPI bus |
| BMP280 Baro | `ws::baro_altitude()` | `sensor_baro` | `BMP280Wrapper` | I2C bus |
| BMM150 Mag | `ws::mag_x()` | `sensor_mag` | `BMM150Wrapper` | I2C bus |
| VL53L3CX ToF | `ws::tof_bottom()` | `sensor_tof` | `VL53L3CXWrapper` | I2C + XSHUT |
| PMW3901 Flow | `ws::flow_vx()` | `sensor_flow` | `PMW3901Wrapper` | SPI bus |
| Power monitor | `ws::battery_voltage()` | `sensor_power` | `PowerMonitor` | I2C |
| LEDC PWM motor | `ws::motor_set_duty()` | `actuator_motor` | `MotorDriver` | LEDC timer |
| モータミキサー（配分＋モータ曲線） | `ws::set_rate_target()` 等の出力を内部ミキサーが変換（差替不可、設計提案） | `sf::app::mixer()`（`control_output`→duty、設計提案・未実装） | （ミキサーは L1/L0 共通実装、L2 では扱わない） | — |
| WS2812 RGB LED | `ws::led_color()` | (`notify_pattern`) | `LEDDriver` | RMT |
| Buzzer | (内部) | (`notify_tone`) | `BuzzerDriver` | LEDC ch |
| Button | (内部) | (`button_event`) | `ButtonDriver` | GPIO ISR |
| ESP-NOW | (内部) | `command_setpoint` | `sf_comm` | WiFi STA |
| WiFi UDP | (内部) | (telemetry pkt) | `sf_telemetry` | netif/socket |

L0〜L2 は学習者が任意に選択し、隣接層へ階段的に降りられる構造とする。L3 はファーム実装者専用（学習者は通常触らない）。

#### ミキサー差し替え口（設計提案・未実装、R17/INV-5）

**現状:** `firmware/vehicle` の `sf_actuator::mixerCompute()` は物理単位（推力[N]・トルク[Nm]）の B⁻¹ 幾何配分＋非線形モータ曲線（`thrustToDuty`: モータ曲線 + バッテリ電圧補償）を実装するが、`firmware/workshop` の `ws_internal.hpp::resolve()` は単純な線形近似（`duty = thrust + k*(±R±P±Y)`、`k=0.25/3.7` の経験定数1個に幾何・モータ曲線・電圧補償を丸め込む）を**独自に複製**している。両者は R12（HAL共有）の精神に反して乖離しており、`sf sysid fit` 等の同定ツールがどちらのミキサーで飛んだログかを事前に判別できないと正しく逆算できない、という問題になる（現在は `--mixer {legacy,vehicle}` で吸収している）。

**提案する設計（次回作業で着手、着手前に SILS 再確認試験（変更で既存の動作が壊れていないかを自動で確かめる試験）・既存実習ゲインへの影響をシミュレーションで検証すること — CLAUDE.md「制御系パラメータ変更」原則）:**

1. **ミキサーを2段に分離する（INV-5）:**
   - **段1: 幾何配分**（`(thrust, torque_roll, torque_pitch, torque_yaw) → 4モータ推力[N]`）。B⁻¹ 行列による純粋な線形代数で、近似の余地がない（腕の長さ・トルク推力比が分かれば誰が書いても同じ式になる）
   - **段2: モータ曲線**（`モータ推力[N] → duty[0,1]`）。ここが非線形・機体依存（√・2次式・バッテリ補償）で、初心者向けの粗い近似（例: `duty ≈ 推力/最大推力` の線形近似）と、上級者向けの正確なモデル（`duty=f(√(T/Ct))/Vbat`）を選べる、教育的に意味のある分岐点にする
   - 既定実装（両段とも）は `firmware/vehicle` の物理モデルを正典とし、`firmware/workshop`・`firmware/apps/*` が同じ実装を共有する（複製禁止）
2. **`sf_app_hooks` に4番目の差し替え口 `sf::app::mixer()` を追加**（`controller()`/`estimator()`/`start()` と同じパターン）。学習者は段1・段2どちらか、または両方を自作して差し替えられる。L0（Workshop）も同じ既定実装を使い、`ws::` 経由で段2まで自作できる上級者向け出口を用意する（L0の「HW知識ゼロ」という設計原則は既定実装が担保するので崩れない）
3. **`control_output`（ミキサー手前の物理量、推力[N]+トルク[Nm]）を400Hz Data Streamに追加する。** この信号は既に `control_output` トピックとして存在し、`sf_telemetry` の別パケット（`TELEM_TYPE_PHASE2A_BASIC`、`sf telemetry` ライブ表示用）では送信済みだが、`sf log wifi` が使う400Hz Data Streamにはまだ無い。追加すれば `sf sysid fit`/`rate-fit` はミキサーの実装（段1・段2どちらの精度でも、学習者の自作ミキサーでも）を一切知らずに `u(t)` を直接読める。これによりミキサーごとの逆算ロジック（`_thrust_from_duty()` 等）は新規ログに対しては不要になる（旧ログ向けの後方互換としては残す）

**この設計が解決する問題:** ミキサーの精度（幾何のみ／モータ曲線あり／電圧補償あり）に関わらず、システム同定は常に同じように扱える。学習者は自分のミキサー近似がどれだけ実飛行特性からズレるかを、同定結果そのものから測定できる（閉じた学習ループ）。

詳細な API 設計指針と Examples 計画は [`coding_and_education.md`](coding_and_education.md) を参照。

## 3. インターフェース設計

### 通信方式: 軽量Pub-Sub

StampFlyの制約に最適化した独自の軽量設計。

**特徴:**
- 同一MCU内のタスク間通信のみ（プロセス間通信不要）
- シリアライズ不要（構造体のメモリ直接共有）
- 全トピックはコンパイル時に確定（動的生成不要）
- 内部実装はデータフローの特性に応じて使い分け

**内部実装の使い分け:**

| データフロー | 内部方式 | 理由 |
|---|---|---|
| IMU → 状態推定 | Lock-free SPSC Ring Buffer | ISR安全、400Hzロスなし |
| ToF/Flow/Mag/Baro → 状態推定 | FreeRTOS Queue | 低レート、シンプルで十分 |
| 推定値 → 制御 | 共有メモリ + Task Notification | 最新値のみ、最低レイテンシ |
| 全データ → ログ | Lock-free Ring Buffer | 全サンプル保持、ロスなし |
| 推定値/モード → テレメトリ | 共有メモリ（最新値） | 50Hz間引き、古い値でも可 |

**外部インターフェース（統一）:**

```cpp
// Publisher side
// パブリッシャー側
topic.publish(data);

// Subscriber side
// サブスクライバー側
topic.subscribe(callback);
// or
auto data = topic.latest();
```

### トピック一覧

| 発行元 | トピック名 | レート | 購読者 |
|--------|-----------|--------|--------|
| センシング | `sensor.imu` | 400Hz | 状態推定、ログ |
| センシング | `sensor.tof` | 30Hz | 状態推定、離着陸MGR、ログ |
| センシング | `sensor.flow` | 100Hz | 状態推定、ログ |
| センシング | `sensor.mag` | 25Hz | 状態推定、ログ |
| センシング | `sensor.baro` | 50Hz | 状態推定、ログ |
| センシング | `sensor.power` | 10Hz | フェイルセーフ、ログ |
| 状態推定 | `estimate.state` | 400Hz | 制御、テレメトリ、ログ |
| 状態管理 | `system.mode` | イベント | 制御、通知、ログ |
| コマンド処理 | `command.setpoint` | 50Hz | 制御、ログ |
| 制御 | `control.output` | 400Hz | アクチュエーション、ログ |
| アクチュエーション | `actuator.motor` | 400Hz | ログ |
| フェイルセーフ | `system.alert` | イベント | 状態管理、通知 |

- トピック追加はコンパイル時のトピック定義ファイルに1行追加で対応
- 各コンポーネントは内部で加工値トピックを追加発行可能（例: `estimate.imu_filtered`）

### データ型定義

```cpp
// =============================================================
// Sensor topics (raw data only)
// センサトピック（生値のみ — フィルタは購読者側で実施）
// =============================================================

struct ImuData {              // sensor.imu (400Hz)
    float accel[3];           // Accelerometer [m/s²]
    float gyro[3];            // Gyroscope [rad/s]
    float temperature;        // Chip temperature [°C]
    uint32_t timestamp;       // Microseconds [us]
};

struct TofData {              // sensor.tof (30Hz)
    float distance;           // Distance [m]
    uint8_t status;           // Sensor status code
    bool valid;               // Data validity flag
    uint32_t timestamp;       // [us]
};

struct FlowData {             // sensor.flow (100Hz)
    int16_t dx, dy;           // Displacement [counts]
    uint8_t squal;            // Surface quality
    uint32_t timestamp;       // [us]
};

struct MagData {              // sensor.mag (25Hz)
    float mag[3];             // Magnetic field [uT]
    uint32_t timestamp;       // [us]
};

struct BaroData {             // sensor.baro (50Hz)
    float pressure;           // Pressure [Pa]
    float temperature;        // Temperature [°C]
    float altitude;           // Pressure-derived altitude [m]
    uint32_t timestamp;       // [us]
};

struct PowerData {            // sensor.power (10Hz)
    float voltage;            // Battery voltage [V]
    float current;            // Current draw [mA]
    float power;              // Power consumption [mW]
    uint32_t timestamp;       // [us]
};

// =============================================================
// Estimation topics
// 推定トピック
// =============================================================

struct StateEstimate {        // estimate.state (400Hz)
    float attitude[4];        // Quaternion [w,x,y,z]
    float position[3];        // Position [m] NED
    float velocity[3];        // Velocity [m/s] NED
    float gyro_bias[3];       // Gyro bias estimate [rad/s]
    float accel_bias[3];      // Accel bias estimate [m/s²]
    float angular_rate[3];    // Body angular rate [rad/s] FRD (gyro − bias)
    uint8_t sensor_mask;      // Active sensor bitmask
    uint32_t timestamp;       // [us]
};

// =============================================================
// Command topics
// コマンドトピック
// =============================================================

struct CommandSetpoint {      // command.setpoint
    float throttle;           // Throttle [0..1]
    float roll;               // Roll command [-1..1]
    float pitch;              // Pitch command [-1..1]
    float yaw;                // Yaw command [-1..1]
    uint8_t source;           // Input source ID
    uint32_t timestamp;       // [us]
};

// =============================================================
// Control topics
// 制御トピック
// =============================================================

struct ControlOutput {        // control.output (400Hz)
    float thrust;             // Total thrust [N]
    float torque[3];          // Torque [Nm] roll, pitch, yaw
    uint32_t timestamp;       // [us]
};

// =============================================================
// Actuation topics
// アクチュエーショントピック
// =============================================================

struct MotorOutput {          // actuator.motor (400Hz)
    float duty[4];            // Motor duty [0..1] M1-M4
    uint32_t timestamp;       // [us]
};

// =============================================================
// System topics
// システムトピック
// =============================================================

struct SystemMode {           // system.mode (event-driven)
    uint8_t state;            // FlightState enum value
    uint8_t sub_mode;         // FlightMode enum value
    bool armed;               // Armed flag (derived from state)
    uint32_t timestamp;       // [us]
};

struct SystemAlert {          // system.alert (event-driven)
    uint8_t type;             // Alert type enum
    uint8_t severity;         // Severity level
    uint32_t timestamp;       // [us]
};
```

## 4. 状態機械設計

### FAILSAFEの位置づけ

FAILSAFEは**状態ではなくイベント**として設計する。

```
フェイルセーフコンポーネント: 異常を検出 → system.alert を発行
                                              ↓
状態管理コンポーネント: alert を購読 → 判断 → 既存モードへの遷移を実行
                                              ↓
制御/離着陸マネージャー: 遷移先のモードに従って動作
```

| 異常 | フェイルセーフが検出 | 状態管理が判断 | 結果 |
|------|-------------------|--------------|------|
| 通信途絶 | `alert: COMM_LOST` | ホバー維持 → LANDING | 離着陸MGRが自動着陸 |
| 衝撃 | `alert: IMPACT` | → IDLE_GROUND | 即DISARM |
| 異常角速度 | `alert: GYRO_ANOMALY` | 状態 FLIP の間は無視（記録のみ）、それ以外は → IDLE_GROUND | FLIP 以外は即DISARM |
| 低電圧 | `alert: LOW_BATTERY`（WARNING: 低電圧閾値未満の領域へ入ったときと約 5 s ごと。EMERGENCY: 危険閾値未満の領域へ入ったときと、そこに留まる間は約 5 s ごと。`sf::BatteryAlertPolicy`） | WARNING は変化なし。EMERGENCY は空中なら LANDING（FLIP の間は FLYING 復帰後。地上では変化なし。TAKEOFF は、機体が床を離れた証拠〔`tof_health.floor_leaving`〕があれば LANDING、無ければ DISARM。`decideBatteryEmergency()`） | 通知がブザー鳴らす |
| USB給電 | `alert: USB_POWER` | ARM禁止 | — |
| ESKF発散 | `alert: ESKF_DIVERGED` | 変化なし | ESKFリセット |
| 下向き ToF 出力停止の**エピソード**（新サンプルが 0.3 s 無い／空中で無効サンプルだけが続く（飛行中 0.5 s・離陸中は上昇 5 cm の後 0.15 s）／サンプルは戻ったが推定器がまだ ToF を取り込み直していない） | `alert: TOF_SILENT`（ARM 中のみ。エピソードの間は約 1 s ごとに再発報）＋ `failsafe_status.tof_silent`・`tof_reason`（レベル、10 Hz）。`sensor_snapshot.tof_timestamp` の鮮度（R16）と、ImuTask が `tof_health` に出す事実（無効の継続・取り込み直し）を Failsafe が判定。通信断と同じ形。読む側は `FailsafeStatusGuard` を通す（1 s 更新されなければ出力停止と読む） | ARMED_GROUND → DISARM。TAKEOFF・FLYING は**飛行モードで分ける**: ALT_HOLD・POS_HOLD（と自動離陸）→ LANDING、ACRO・STABILIZE → **強制着陸しない**（LED・音で警告、パイロットが飛び続ける）。FLIP 中に始まったエピソードは、FLIP → FLYING に戻った**その場で**判断する。エピソード中は ARM（**ACRO を含む全モード**）と ALT_HOLD・POS_HOLD への切り替えを拒否し、飛行中に拒否したスイッチのエッジは消費する（地上では持続）。LANDING に入って 10 s 経っても出力停止なら時間で着陸完了（LANDING に入った時刻から数える） | ToF の出力が無いまま飛ばない・手動飛行は取り上げない・サンプルが「届いた」だけで再び採用しない。LANDING の降下は ToF なし（推力の上限は 支持推力 × 0.95 で重さ未満、速度推定が何であれ上昇できない形。速度推定が有効とみなせる間（最後のリセットから 2 s）は速度ループ（PI）、超えたら上限の一定推力。降下 5 s 後から推力を下げる後半の低下と、LANDING に入ってから 10 s の時間切れもある）、接地は加速度計（衝撃のあとの静止、または床が機体を支えている。ToF 出力停止中の LANDING での IMPACT は非常でなく接地）（[`detailed_design.md`](detailed_design.md) §3.1 の「ToF 出力停止」の行、§3 注12） |

### ペアリング状態の位置づけ（PairingState — FlightState と並行）

ペアリングは**飛行状態（FlightState）とは独立した並行状態機械** `PairingState{NotPaired, Pairing,
Paired}` として設計する。FAILSAFE と同様、状態管理（StateManager）が**単一所有**し、通信
コンポーネントは「事実」を publish、状態管理が「判断」、通知が LED/ブザーで表示する（R5 Pub-Sub）。

```
通信コンポーネント: PairingPacket送出 / ControlPacket受信(src MAC) を扱い pairing_complete を発行
                                              ↓
状態管理コンポーネント: pairing_complete を購読 → PairingState を Paired へ。pairing_state を発行
                                              ↓
通知コンポーネント: pairing_state を購読 → Pairing中は LED青点滅+ブザー、成立で解除
```

| 役割 | コンポーネント | 内容 |
|------|--------------|------|
| 事実の報告 | 通信（sf_comm） | 自MAC広告（PairingPacket 500ms）、Pairing 中の ControlPacket 受信で src MAC 学習・NVS保存・`pairing_complete` 発行 |
| 判断 | 状態管理（StateManager） | PairingState 遷移の唯一の実行者。Pairing 中は ARM を拒否。未ペア起動で自動 Pairing |
| 表示 | 通知（sf_notify） | `pairing_state` 購読 → `LED.showPairing` / `Buzzer.pairingTone` |

**設計原則との整合:**
- 「検出」と「判断」の分離（R5）: 通信は src MAC という事実を報告、状態管理が Paired を判断する。
- StateManager 単一所有: FlightState と同じく PairingState の遷移実行者は状態管理のみ。
- ボタン長押し3秒は通信ではなく状態管理が解釈する（`button_event` を購読し再ペアリングを判断）。

### 状態遷移の実装方針

- 状態管理コンポーネントが唯一の遷移実行者
- 遷移時にonExit(旧状態)/onEnter(新状態)コールバックを実行
- コールバック内でリセット処理を集約（PIDクリア、ESKFリセット等）
- 状態管理タスクの動作不具合はフェイルセーフが検知可能な構造とする

### シーケンス状態の設計規則

状態機械には `FlightState::FLIP`（`FLYING → FLIP → FLYING`。TAKEOFF/LANDING と同型の専用シーケンス状態）がある。詳細設計は [`detailed_design.md`](detailed_design.md) §3、要件は [`requirements.md`](requirements.md) §2、検討の詳細は `docs/plans/flip-maneuver-plan.md` を参照。

**なぜこの節があるか:** `Mode` / `Control_mode` / `Throttle_control_mode` / `Alt_flag` / `Flip_flag` の 5 つの状態が重なり合い、優先順位が暗黙で、フラグが遷移を跨いで残る設計では、Flip のような複合動作で不具合が出る（オリジナル実装の Flip 不具合はすべてこれに由来する。`docs/plans/flip-maneuver-plan.md` §6.1 参照）。vehicle は enum 状態 × 規範表（INV-4）、単一の遷移実行者、onExit/onEnter へのリセット集約でこれを避ける。これらを実装者が守れるよう、規則を明文化する。

| # | 規則 | Flip への適用 |
|---|------|--------------|
| 1 | **分類規則**: 操縦者のスティックの意味・自動化される軸・フェイルセーフの解釈のどれかが変わるなら FlightState のシーケンス。変わらず設定点を作るだけなら誘導（`GuidanceTarget`）。診断オーバーレイ（同定励振）も `controller_status` で可視化（推力励振は状態・結果・理由・経過・振幅を `controller_status` に出す。レート励振の同じ欄は未対応で、今後の課題）。推力励振の規範セルは [`detailed_design.md`](detailed_design.md) の「推力励振」節 | 3 つとも変わる → `FlightState::FLIP` |
| 2 | **チャネル別の設定点出所の宣言**: 各状態／フェーズが 姿勢・鉛直・水平・ヨー の出所（Pilot / Sequence / Zero）を表で宣言する（下表）。制御器は `VerticalPhase` を出所の一般化として持つ（INV-1 は保たれる: 出所が替わるだけで制御則は替えない）。INV-2 は「姿勢の出所が Pilot 以外になれるのはリンク途絶（Zero。POS_HOLD 以上の着陸は打ち切り高度まで中立入力の位置保持）と操縦者が起動した有限時間のシーケンス（Sequence）だけ」と規定する | Boost/Recover: 姿勢 Sequence(水平)・鉛直 Sequence(推力)・ヨー Sequence(保持)。Spin/Brake: 姿勢 Sequence(レート)・鉛直 Sequence(推力)・ヨー Sequence(0) |
| 3 | **規範表の「シーケンス状態の既定行」**: エッジ保留・API 誘導拒否・DISARM/emergency/IMPACT 即時・接地リセット無し・新規シーケンス要求拒否を 1 行で定義し、各シーケンスは差分だけ書く（[`detailed_design.md`](detailed_design.md) §3.1） | FLIP の差分: GYRO_ANOMALY 無視、LOW_BATTERY とリンク途絶は FLYING 復帰後 |
| 4 | **統合の時期**: 今は TAKEOFF と同じ形（`ControllerCmd` の動詞 + `controller_status` の完了フラグ + `IController` のフック）で足す。4 個目のシーケンスを足すときに `SequenceStart{kind}` / `sequence_done` / `onSequence(kind)` へ統合する | `ControllerCmd::Flip` / `FlipComplete`、`controller_status.flip_ready` / `flip_done` / `flip_result`、`IController::onFlip()` / `onFlipComplete()` |
| 5 | **状態追加手順のチェックリスト**: enum → 規範表（既定行 + 差分）→ StateManager 遷移 + onEnter/onExit → state_task 実行 → ControllerCmd/IController → controller_status → failsafe の判断 → notify/telemetry → API の待ち条件 → SILS シナリオ + メトリクス → `@design` タグ（[`detailed_design.md`](detailed_design.md) §3.2 参照） | FLIP の実装作業一覧そのもの |

**チャネル別の設定点出所（規則2）**

| 状態／フェーズ | 姿勢 | 鉛直 | 水平 | ヨー |
|---|---|---|---|---|
| FLYING(ALT_HOLD) | Pilot | Mode(高度保持。スティックは上昇率) | Pilot | Pilot |
| FLYING(POS_HOLD) | Mode(位置保持。スティックは速度) | Mode(高度保持) | Mode(位置保持) | Pilot |
| TAKEOFF | Pilot | Sequence(速度制限上昇) | Pilot | Pilot |
| LANDING（リンク継続中） | Pilot | Sequence(緩降下) | Pilot | Pilot |
| LANDING（リンク途絶） | Zero | Sequence(緩降下) | Zero | Zero |
| FLIP Boost/Recover | Sequence(水平) | Sequence(推力) | — | Sequence(保持) |
| FLIP Spin/Brake | Sequence(レート) | Sequence(推力) | — | Sequence(0) |
| 同定励振・レート（診断） | Sequence(レート注入・1軸) | Pilot | Pilot | Pilot |
| 同定励振・推力（診断。FLYING の ALT_HOLD / POS_HOLD かつ Airborne） | Pilot（POS_HOLD では Mode） | Mode(高度保持) ＋ Sequence(推力の重ね合わせ) | Pilot（POS_HOLD では Mode） | Pilot |

> **ヨーの「Pilot」の中身（2026-11-22）:** ヨースティックが中立のときは、ヘディングホールド（[`detailed_design.md`](detailed_design.md) §4）が方位を保つ — 「向きを保つ」が操縦者の意図である。これは TAKEOFF・LANDING でも変わらず、誘導の印が立ったままでも、モードやスロットルの値によらない（ヘディングホールドを止めてよいのは、誘導が実際にヨー角速度を駆動している間だけ）。ヨースティックを意図して倒せば、その入力に従う。

### リセット処理の2層分類（クラスA / クラスB）

reset には性質の異なる **2つの層** がある。「reset は onExit/onEnter に集約」という方針が成り立つのは、reset が状態遷移に紐づく離散イベントである場合に限る。推定器の一部の reset は **センサ事象に紐づく連続系の同期点** であり、別のタイミング論理（センサ1サンプル精度）を持つため、この方針の対象外である。

**どちらの層に属するかは下記の境界条件で機械的に決まる。** 実装者の裁量で例外を増やさない（依存関係の絡み合いを防ぐための制約）。

| | クラスA: 遷移リセット | クラスB: センサ同期リセット |
|---|---|---|
| 紐づく対象 | 状態遷移（離散・論理イベント） | センサ観測（連続系の物理事象） |
| 例 | ARM時のPID積分器クリア、接地復帰のESKF全状態リセット、通知音 | 離陸時の鉛直ハンドオフ（α-βトラッカ初期化・pos/vel reset） |
| 要求タイミング精度 | 状態遷移精度（±1ポーリング周期 ≒ 20ms で可） | センサ1サンプル精度（数ms以内） |
| 所有者 | StateManager の onExit/onEnter（唯一の遷移実行者） | そのセンサを観測するタスク（例: ImuTask） |

**クラスB を許す境界条件（3つすべてを満たす場合に限る。1つでも欠ければクラスA）:**

1. **トリガがセンサ事象** である（状態機械の論理判断でなく、センサが観測した物理事象。例: ToF が空中を検知）
2. **サンプル周期オーダーのタイミング精度が要求され、かつ数値で実証されている**（状態遷移経由の遅延では推定が壊れることを SILS の判定等で示せる。実証なき特例は認めない）
3. **対象が推定器の内部連続状態** である（積分器・トラッカ・フィルタ履歴。controller / actuator の状態は対象外）

**クラスB に課す制約（権限外の操作の防止）:**

- **estimation 層に閉じる**: 自身が所有する推定器のみを触る。他コンポーネント（controller / actuator）の reset をしてはならない
- **状態は読むが変えない**: `system_mode` を参照してよいが、FlightState を変える権限は持たない（遷移実行者は state_task のみ — 不変条件）
- **記載のない特例の禁止**: `@design` タグで「なぜ onEnter でなく当該タスクか」を上記3条件＋実証データ付きで明記する
- **独立した状態遷移監視ループを作らない**: 既存のセンサ→推定パイプライン（predict→observe）の一部として書く

**実例:** 鉛直ハンドオフ（`resetPositionVelocity` / `holdPositionVelocity`）は ToF（30Hz）の、推定器の解除の高さ（`kEstimatorReleaseHeightM` = 0.08 m）を超える有効サンプルに同期して ImuTask が行う（クラスB。接地フラグの空中側 0.15 m ではない。`detailed_design.md` §3 注16）。解除の高さを 0.15 → 0.08 m に変えても、クラスB の 3 条件は変わらない（トリガは ToF のセンサ事象、対象は推定器の内部状態、ImuTask の推定パイプラインの中）。条件 2 の実証（下記の att_rmse）は 0.15 m で解除していた時代の測定で、0.08 m での再測定は未確認（実機の項目は `hardware_checkout.md` 2-11）。onEnter(FLYING) に移すと state_task の 20ms ポーリング遅延が乗り、α-βトラッカの初期化が遅れて POS_HOLD 姿勢が劣化する（実測 att_rmse 3.1°→12.8°）。一方、ARM時のPIDリセットやESKF全状態リセットはクラスAで onEnter に集約する。

## 5. データフロー設計

### メインパイプライン

```
sensor.imu (400Hz)
    │ Lock-free Ring
    ▼
ImuTask [状態推定]
    │ predict (400Hz) + update (各センサレートで非同期)
    │
    ├── sensor.tof (30Hz)   ← FreeRTOS Queue
    ├── sensor.flow (100Hz) ← FreeRTOS Queue
    ├── sensor.mag (25Hz)   ← FreeRTOS Queue
    └── sensor.baro (50Hz)  ← FreeRTOS Queue
    │
    ▼ estimate.state (共有メモリ + Task Notify)
    │
ControlTask [制御 + アクチュエーション]
    │ command.setpoint を参照
    │ control.output → actuator.motor
    ▼
モーター出力
```

### 同期方式

- **IMU → 推定 → 制御**: IMUタスクが Task Notification で制御タスクに通知して実行を再開させる（400Hz同期）
- **他センサ → 推定**: 非同期。データが到着した周期のみ観測更新
- **全データ → ログ**: Lock-free Ring Bufferで全サンプル保持

### コマンドフロー

```
ESP-NOW ──┐
UDP/API ──┤
          ├──→ CommTask [通信 + コマンド処理]
SBUS ─────┘         │
(将来)               ▼ command.setpoint
                     │
              ControlTask [制御]
                     ↑
              ナビゲーター（自律モード時、将来）
```

### システムフロー

```
sensor.power ──→ PowerTask [フェイルセーフ]
                        │ system.alert
                        ▼
                 StateTask [状態管理]
                        │ system.mode
                        ▼
                 NotifyTask [通知] ──→ LED/ブザー（HAL直接操作）
```

### ログフロー

```
全トピック ──→ LogTask [データロガー]
                   ├── Telemetry: UDP送信（50Hz間引き）
                   ├── Data Stream: UDP/USB送信（全レート）
                   └── Blackbox: Flash書き込み（リングバッファ）

ESP_LOG（どのタスクでも）──→ ログシンク（sf_core/log_sink.cpp。呼び出し側はコピーだけ）
                              ├── コンソール用リング ──→ LogTask ──→ USB コンソール
                              └── WiFi 用リング（取得中だけ）──→ TelemetryTask（Data Stream）
                                                                 ──→ テキストパケット 0x51（最大 100 ms ごと、1 パケット最大 1024 バイト）
```

数値のストリーム（Data Stream の統合パケット 0x50・ステータス 0x4F）と文字列のログ（0x51）は、同じ UDP ソケット・同じ TelemetryTask の別のパケットで届く。ステータスパケット（v4）は ToF の診断値・ループ周期・有限でない数・ログ経路の欠落の計数も運ぶ（`docs/architecture/udp-telemetry-design.md`）。ログの機構は 1 つ（シンク）で、コンソールと WiFi はその 2 つの出口である。

## 6. タスク設計

### タスク一覧

| タスク | 周期 | 優先度 | スタック | 含むコンポーネント |
|--------|------|--------|---------|-------------------|
| ImuTask | 400Hz | 24 | 16KB | センシング(IMU) + 状態推定 |
| ControlTask | 400Hz(IMU同期) | 23 | 8KB | 制御 + アクチュエーション |
| StateTask | イベント駆動 | 22 | 4KB | 状態管理 |
| FlowTask | 100Hz | 20 | 8KB | センシング(OptFlow) |
| MagTask | 25Hz | 18 | 8KB | センシング(Mag) |
| BaroTask | 50Hz | 16 | 8KB | センシング(Baro) |
| CommTask | 50Hz | 15 | 4KB | 通信 + コマンド処理 |
| TofTask | 30Hz | 14 | 8KB | センシング(ToF) + 離着陸マネージャー |
| TelemetryTask | 50Hz | 13 | 4KB | テレメトリ |
| PowerTask | 10Hz | 12 | 4KB | センシング(Power) + フェイルセーフ |
| ButtonTask | 50Hz | 10 | 4KB | ボタン入力 |
| NotifyTask | 30Hz | 8 | 4KB | 通知(LED/ブザー) |
| ShowTask | 50Hz | 7 | 4KB | 演技の進行（離陸の要求・軌道の発行・着陸の要求。`show_flight.md`） |
| ApiTask | 50Hz(ポーリング) | 6 | 6KB | 外部API(Tello風 UDP:8889) + スケジュールautotune |
| TelloStateTask | 10Hz | 6 | 4KB | テレメトリ(Tello状態 UDP:8890) |
| CLITask | 20Hz | 5 | 8KB | CLI + パラメータ |
| LogTask | 非同期 | 5 | 6KB | データロガー + Blackbox + ログシンク（ESP_LOG の出力） |

`CONFIG_SF_ENABLE_UWB` のビルド（既定は無効）では、UwbTask（測距 1 周ごと、優先度 11、8KB、コア 0）が加わり、水平位置を `sensor_uwb` で推定器に渡す（推定器が使うのは `eskf.use_uwb=1` のときだけ）。モジュールが無いとき、またはアンカーが未設定のときは、起動時に終わる。

### 統合の理由

| 統合 | 理由 |
|------|------|
| IMU + 状態推定 | 400Hzで密結合、タスク切替コスト削減 |
| 制御 + アクチュエーション | 制御出力を即モーター反映、安全チェックも同タスク |
| 通信 + コマンド処理 | 受信と解釈は密接 |
| ToF + 離着陸マネージャー | ToFが離着陸判定の主入力 |
| Power + フェイルセーフ | 電圧監視が主な異常検出源 |

### 独立タスクの理由

| タスク | 理由 |
|--------|------|
| StateTask | 再構築の中心となる処理。モード遷移を一元管理。イベント駆動で即応 |
| LogTask | 記録失敗が制御系に影響してはならない。非同期で独立動作 |
| TelemetryTask | 通信遅延が制御系に波及しない |

### ログの出力経路（400Hz タスクをコンソールで待たせない）

`ESP_LOG` の出力先は USB コンソールで、書き込みは呼び出し側を待たせうる（送信バッファは小さく、USB のホストが取り出しを止めると最大 50 ms）。400Hz の ImuTask・ControlTask は周期が 2.5 ms なので、1 行のログで周期を落とす。ARM の遷移では ControlTask が「PID controller reset」「Mode: …」「Actuator armed …」「Motors armed」を、ImuTask が「Calibration re-seeded …」を出す。

そこで **`ESP_LOG` の出力関数を LogTask が差し替える（ログシンク: 出力の待ちを呼び出し側から切り離す受け渡しの仕組み）**。呼び出し側（どのタスクでも）は行を整形して固定長のリング（円環状に使い回すバッファ。`sf::LogRing`、4 KB）へ数 µs でコピーするだけで、コンソールには触れない。リングをコンソールへ書くのは LogTask（優先度 5、締切なし）だけ。WiFi 取得（`sf log wifi`）の間は、同じクリティカルセクションの中でもう 1 本のリング（WiFi 用、4 KB）へもコピーし、TelemetryTask が Data Stream の既存の経路（ノンブロッキング `sendto`）でテキストパケット（0x51）として最大 100 ms ごと・1 パケット最大 1024 バイトで送る（`ログフロー` 参照）。コンソールと WiFi は同じシンクの 2 つの出口で、ログの機構は 1 つ。取得が無い間は WiFi 用リングへ書かない。メッセージの文言・出る条件は変わらず、`ESP_LOG` どうしの順序も保つ。`printf`（CLI の応答・プロンプト）との前後は変わりうる（ログは最大 10 ms 程度遅れる）。TCP の CLI では `CLITask` が `stdout` をソケットへ差し替えているので、`CLITask` が出す `ESP_LOG` はリングを通さずそのソケットへ直接書く（USB には出ない）。リングが満ちたときは行を捨て、捨てた直後に入った最初の行の前に「log sink full: N lines dropped」を出す。LogTask 自身がコンソールで最大 50 ms 待ちうるため、Blackbox 有効時はその間の記録が抜けうる。LogTask の起動前（起動シーケンス）のログは直接コンソールへ出る。`reboot` は直前のログを失わないよう `sf::tasks::flush_log_sink()` で出し切ってから再起動する。

周期どおりに実行できているかは `sf::LoopTimingMonitor` が測る（ImuTask は `imu_loop_timing`、ControlTask は `control_loop_timing`、毎秒発行。CLI の `status` が表示し、WiFi 取得ではステータスパケット v4 が運ぶ）。詳細は `detailed_design.md` §8。 制御経路の NaN・無限大は `sf::NonFiniteMonitor` が境界ごとに数え（ControlTask が `nonfinite_status` を発行し、CLI の `status` が表示し、WiFi 取得ではステータスパケット v4 が運ぶ）、モータ指令の出口で有限でない値のモータを duty 0 にする（`detailed_design.md` §8）。

### 400Hz タスクのコードの置き場所と命令キャッシュ

400Hz の ImuTask の 1 周期（2.5 ms）に収めるため、ImuTask と ESKF のコードは IRAM（コードを置く内蔵 RAM）に置き、命令キャッシュ（フラッシュ上のコードを写しておく高速なメモリ）は 32 KB にする。制御則・状態機械・タスクの構成は変えない。コードの置き場所とキャッシュの大きさだけを変える。

| 項目 | 内容 |
|------|------|
| IRAM に置くコード | `main/hot_iram.lf`（リンカフラグメント）。libmain.a の imu_task と libsf_estimator_eskf.a の全部、.text のみ。`main/CMakeLists.txt` の LDFRAGMENTS から常時有効 |
| 命令キャッシュ | 32 KB（`sdkconfig.defaults` の `CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB`）。代償は内蔵 RAM 約 16 KB |
| 根拠と測定 | `docs/hardware/mcu-memory.md` 7・8 章。測定は実験ブランチのビルドで、この形のファームウェアでの測定は未実施 |
| 講習用ファームウェア（`firmware/workshop`） | 同じフラグメント（`firmware/vehicle/main/hot_iram.lf` を `firmware/workshop/main/CMakeLists.txt` の LDFRAGMENTS が参照。複製しない）と同じ命令キャッシュ設定（`firmware/workshop/sdkconfig.defaults`）を使う（開発者の決定 2026-11-21）。ビルドまで確認、実機での測定は未実施 |

### タスク非割当のコンポーネント

| コンポーネント | 方式 | 理由 |
|---|---|---|
| キャリブレーション管理 | 状態管理のonEnterコールバックから呼ばれる | INIT/IDLE時のみ動作、常駐不要 |
| ナビゲーター | 将来追加時に独立タスクとして追加 | 初期実装では構造のみ |
| BSP（`sf_board`） | `app_main()` の Phase 1 で `sf::board::init()` を 1 回呼ぶ | 起動時 1 回のみ、常駐タスクなし |

## 7. ハードウェア初期化と所有権

### 設計の背景

共有 HW 資源（I2C バス、esp_netif、WiFi 等）の所有が複数モジュールに分散した実装では、以下の問題が発生する。例（旧 `firmware/vehicle/`）: I2C バスは `init.cpp` の file-scope static、`esp_netif_create_default_wifi_sta()` は `controller_comm.cpp` 内、センサ wrapper 群は `globals.hpp` の extern グローバル。

- 初期化順序の暗黙依存（順番を間違えると crash）
- 「このグローバルは誰が所有しているか」がコードを読んで追えない
- センサ init 失敗時の挙動が WARN + fail-through で、後続の null pointer リスクがある

vehicle では、これらを **`sf_board` という単一の BSP コンポーネントに集約** する。

### sf_board の責務

`sf_board` は以下の共有 HW 資源の **唯一の所有者** である。

| 資源 | 用途 | 借用する HAL |
|------|------|------------|
| I2C master bus | 30Hz〜100Hz の低レートセンサ通信 | sf_hal_bmp280, sf_hal_bmm150, sf_hal_vl53l3cx, sf_hal_power |
| SPI host (IMU) | 400Hz の IMU 通信 | sf_hal_bmi270 |
| SPI host (Flow) | 100Hz の OptFlow 通信 | sf_hal_pmw3901 |
| SPI host (UWB) | UWB モジュールの通信（`CONFIG_SF_ENABLE_UWB` のビルドだけ。専用のバス） | sf_hal_uwb |
| LEDC timer | PWM モータ・LED・ブザー駆動 | sf_hal_motor, sf_hal_led, sf_hal_buzzer |
| esp_netif + event_loop | TCP/IP スタックとイベントループ | sf_comm（WiFi/ESP-NOW実体）, sf_telemetry（UDP socket） |
| NVS partition | パラメータ・キャリブレーション永続化 | sf_calibration, params system |

各 HAL は **`sf_board` から bus handle を Config 経由で借りて** 動作する（extern グローバル禁止、R1〜R2）。

### 起動シーケンス（main.cpp の宣言的構造）

```cpp
extern "C" void app_main() {
  // Phase 0: pre-kernel resources
  ESP_ERROR_CHECK(nvs_flash_init());

  // Phase 1: BSP init — all shared HW resources
  ESP_ERROR_CHECK(sf::board::init());

  // Phase 2: Pub-Sub topics
  sf::topics_init();

  // Phase 3: parameter loading from NVS (params.cpp table[] → NVS → runtime)
  sf::params::init();

  // Phase 4: tasks
  sf::tasks::start_all();
}
```

`main.cpp` は線形・宣言的（R3）。Phase 1 の `sf::board::init()` 内部で I2C → SPI → LEDC → netif → event_loop → 各センサ HAL → アクチュエータ HAL の順に初期化される。順序変更が必要な場合は `board.cpp` 1 ファイル内のみで完結する。

### 失敗の 3 段階分類

| 分類 | 例 | 挙動 |
|------|-----|-----|
| **Critical** | BMI270, モータ HAL, NVS | `abort()` でブートを止め、LED 赤点滅でユーザーに伝達 |
| **Optional** | BMM150, Front ToF | `sensor_present(id) = false` でフラグ降ろし、機能無効で続行 |
| **Recoverable** | 一時的 I/O エラー | task ループ内で retry、`READ_FAIL_LOG_INTERVAL` で警告抑制 |

詳細な分類リスト・LED エラーパターン・HAL との接続規約・namespace 規約は [`hardware_init.md`](hardware_init.md) を参照。

---

<a id="english"></a>

## 1. Overview

This document defines the architecture design of vehicle, based on the requirements definition (requirements.md). It covers five sub-phases:

| Sub-phase | Content |
|-----------|---------|
| 3-1. Responsibility Assignment | 14 component definitions |
| 3-2. Interface Design | Lightweight Pub-Sub, topic definitions, data types |
| 3-3. State Machine Design | State transition implementation policy |
| 3-4. Data Flow Design | Data flow and synchronization |
| 3-5. Task Design | FreeRTOS task mapping |

## 2. Responsibility Assignment (14 Components)

> **v3 update note:** The Japanese §2 has been extended with cross-cutting rules R1–R16, a new BSP layer (`sf_board`), and the 4-tier learner access model (L0 Workshop / L1 Topic / L2 HAL / L3 BSP). Full English translation will be completed in milestone M1c. For the authoritative v3 design, see the Japanese sections above and [`hardware_init.md`](hardware_init.md).

### Layered Architecture

```
┌─────────────────────────────────────────────────────┐
│  Application Layer    Tasks: StateTask, etc.         │
├─────────────────────────────────────────────────────┤
│  Service Layer        State Mgr, Notify, Log         │
├─────────────────────────────────────────────────────┤
│  Algorithm Layer      Estimation, Control, Filter    │
├─────────────────────────────────────────────────────┤
│  HAL Layer            IMU, Motor, LED, ToF, etc.     │
├─────────────────────────────────────────────────────┤
│  BSP Layer  (sf_board)  Sole owner of shared HW:     │
│                         I2C/SPI bus, LEDC timer,    │
│                         esp_netif, event_loop, NVS   │
├─────────────────────────────────────────────────────┤
│  Hardware             ESP32-S3 peripherals           │
└─────────────────────────────────────────────────────┘
```

### Component List

| # | Component | Responsibility | Layer |
|---|-----------|---------------|-------|
| 1 | Sensing | Read sensor data, publish to topics | HAL |
| 2 | State Estimation | Estimate attitude/position/velocity (replaceable) | Algorithm |
| 3 | State Management | Mode transitions, ARM permission, onExit/onEnter callbacks | Service |
| 4 | Failsafe | Anomaly detection, system.alert publishing (higher priority) | Service |
| 5 | Takeoff/Landing Mgr | Ground/air detection, TAKEOFF/LANDING orchestration | Service |
| 6 | Control | Setpoint tracking computation (replaceable) | Algorithm |
| 7 | Actuation | Mixer + safety check + motor output | HAL |
| 8 | Command Processing | Absorb all input sources, normalize, arbitrate → setpoint | Service |
| 9 | Communication | ESP-NOW/UDP/WiFi/TCP send/receive (physical layer) | HAL |
| 10 | Navigator | Waypoints, path planning (future) | Algorithm |
| 11 | Calibration Mgr | Bias measurement, storage, application (callback-driven) | Service |
| 12 | Parameters | Parameter storage, modification, persistence | Service |
| 13 | Data Logger | Telemetry/Data Stream/Blackbox | Service |
| 14 | Notification | LED/buzzer state display (direct HAL access) | Service |

### Design Principles

- **Separate detection from decision**: Sensing reports facts (publish), State Management decides
- **Unified interfaces**: Control and State Estimation are replaceable via unified interfaces
- **Callback consolidation**: Reset processing during state transitions consolidated in onExit/onEnter
- **Loose coupling**: Components communicate via Pub-Sub topics, no direct dependencies

### Responsibility ↔ ESP-IDF Component Mapping

The 14 design responsibilities expand to ESP-IDF component granularity as follows. Some responsibilities split into interface + implementation layers (for replaceability), and some infrastructure components (Pub-Sub, math) do not map to a single responsibility.

| # | Responsibility | ESP-IDF Component(s) | Notes |
|---|----------------|---------------------|-------|
| 1 | Sensing | `sf_hal_bmi270`, `sf_hal_bmm150`, `sf_hal_bmp280`, `sf_hal_pmw3901`, `sf_hal_vl53l3cx`, `sf_hal_button`, `sf_hal_power`, `sf_hal_uwb` (optional) | One HAL component per sensor |
| 2 | State Estimation | `sf_estimator` (interface), `sf_estimator_eskf` (ESKF impl) | Two layers for replaceability |
| 3 | State Management | `sf_state` | — |
| 4 | Failsafe | `sf_failsafe` | — |
| 5 | Takeoff/Landing Mgr | `sf_takeoff_landing` | — |
| 6 | Control | `sf_controller` (interface), `sf_controller_pid` (PID impl), `sf_app_hooks` (L1 swap-in point: `sf::app::controller()` / `estimator()` / `start()` with defaults) | Two layers plus a swap-in point for replaceability |
| 7 | Actuation | `sf_actuator`, `sf_hal_motor` | Logic + hardware |
| 8 | Command Processing | `sf_command` | — |
| 9 | Communication | `sf_comm` | — |
| 10 | Navigator | (not yet implemented) | Future |
| 11 | Calibration Mgr | `sf_calibration` | — |
| 12 | Parameters | folded into `sf_core` (`params.cpp` `param_vars`+`table[]` = SSOT) | Located in core infrastructure |
| 13 | Data Logger | `sf_logger`, `sf_telemetry` | Blackbox + telemetry split |
| 14 | Notification | `sf_notify`, `sf_hal_led`, `sf_hal_buzzer` | Logic + hardware |
| — | (infra) Pub-Sub framework, data types, topics, parameter base | `sf_core` | Foundation for all components |
| — | (infra) Math library (Vector / Matrix / Quaternion) | `sf_math` | Shared by estimator/controller |

**Implemented component count: 26** (HAL 10 + responsibility-mapped 14 + infra 2)

## 3. Interface Design

### Communication Method: Lightweight Pub-Sub

Lightweight custom design optimized for StampFly constraints.

**Characteristics:**
- Intra-MCU task communication only (no IPC needed)
- No serialization (direct struct memory sharing)
- All topics determined at compile time (no dynamic creation)
- Internal implementation varies by data flow characteristics

**Internal Implementation Selection:**

| Data Flow | Internal Method | Reason |
|---|---|---|
| IMU → Estimation | Lock-free SPSC Ring Buffer | ISR-safe, zero-loss at 400Hz |
| ToF/Flow/Mag/Baro → Estimation | FreeRTOS Queue | Low rate, simple and sufficient |
| Estimate → Control | Shared memory + Task Notification | Latest value only, minimal latency |
| All data → Logger | Lock-free Ring Buffer | Full sample retention, zero-loss |
| Estimate/Mode → Telemetry | Shared memory (latest value) | 50Hz decimation, stale OK |

### Topic List

| Publisher | Topic | Rate | Subscribers |
|-----------|-------|------|-------------|
| Sensing | `sensor.imu` | 400Hz | Estimation, Logger |
| Sensing | `sensor.tof` | 30Hz | Estimation, TL Manager, Logger |
| Sensing | `sensor.flow` | 100Hz | Estimation, Logger |
| Sensing | `sensor.mag` | 25Hz | Estimation, Logger |
| Sensing | `sensor.baro` | 50Hz | Estimation, Logger |
| Sensing | `sensor.power` | 10Hz | Failsafe, Logger |
| Estimation | `estimate.state` | 400Hz | Control, Telemetry, Logger |
| State Mgr | `system.mode` | Event | Control, Notification, Logger |
| Command | `command.setpoint` | 50Hz | Control, Logger |
| Control | `control.output` | 400Hz | Actuation, Logger |
| Actuation | `actuator.motor` | 400Hz | Logger |
| Failsafe | `system.alert` | Event | State Mgr, Notification |

- Adding topics requires only one line in the compile-time topic definition file
- Components can publish additional processed-data topics (e.g., `estimate.imu_filtered`)

### Data Type Definitions

See Section 3 of the Japanese version for complete struct definitions.

## 4. State Machine Design

### FAILSAFE as Event

FAILSAFE is designed as an **event, not a state**.

```
Failsafe component: detect anomaly → publish system.alert
                                          ↓
State Management: subscribe alert → decide → execute transition to existing mode
                                          ↓
Control / TL Manager: operate according to target mode
```

| Anomaly | Failsafe Detects | State Mgr Decides | Result |
|---------|-----------------|-------------------|--------|
| Comm loss | `alert: COMM_LOST` | Hover hold → LANDING | TL Mgr auto-lands |
| Impact | `alert: IMPACT` | → IDLE_GROUND | Immediate DISARM |
| Abnormal angular rate | `alert: GYRO_ANOMALY` | Ignored (log only) while in state FLIP, otherwise → IDLE_GROUND | Immediate DISARM except during FLIP |
| Low battery | `alert: LOW_BATTERY` (WARNING: on entry into the region below the low threshold and about every 5 s; EMERGENCY: on entry into the region below the critical threshold and, while it stays there, about every 5 s; `sf::BatteryAlertPolicy`) | WARNING: no change. EMERGENCY: LANDING when airborne (after the return to FLYING during a FLIP; no change on the ground; in TAKEOFF LANDING with evidence that the craft is off the floor (`tof_health.floor_leaving`), a DISARM without it: `decideBatteryEmergency()`) | Notification buzzer |
| USB power | `alert: USB_POWER` | ARM prohibited | — |
| ESKF divergence | `alert: ESKF_DIVERGED` | No change | ESKF reset |
| Downward-ToF silence **episode** (no new sample for 0.3 s / only invalid samples in the air (0.5 s flying; 0.15 s in takeoff after a 5 cm rise) / samples are back but the estimator has not re-acquired the ToF yet) | `alert: TOF_SILENT` (ARMED only, re-raised about once a second during the episode) + `failsafe_status.tof_silent` and `tof_reason` (level, 10 Hz). Failsafe judges the freshness of `sensor_snapshot.tof_timestamp` (R16) and the facts ImuTask publishes on `tof_health` (invalid run, re-acquisition); same form as comm loss. Readers pass the level through `FailsafeStatusGuard` (a status not refreshed for 1 s reads as silent) | ARMED_GROUND -> DISARM. TAKEOFF / FLYING split **by flight mode**: ALT_HOLD / POS_HOLD (and the auto-takeoff) -> LANDING; ACRO / STABILIZE -> **no forced landing** (LED + tone warning, the pilot flies on). An episode that begins during FLIP is decided **at once** when FLIP returns to FLYING. During an episode ARM (**every mode, ACRO included**) and a switch INTO ALT_HOLD / POS_HOLD are refused; in flight the refused switch edge is consumed (on the ground it persists). a LANDING that has lasted 10 s since its entry and still meets a silent ToF ends by time | Never fly blind, never take a manual pilot out of the loop, never adopt the ToF again just because a sample ARRIVED. The LANDING descent has no ToF: the thrust ceiling is 0.95 x the support thrust, below the weight (the craft cannot climb whatever the velocity estimate says); a velocity loop (PI) while the estimate is valid (2 s after its last reset), the constant ceiling thrust after that, a late fall of the thrust from 5 s into the descent, and a 10 s time limit counted from the entry into LANDING; touchdown by the accelerometer (impact then stillness, or the floor holding the craft up; the 3 G impact in a blind LANDING is the touchdown, not an emergency) (detailed_design.md §3.1 "ToF silent" rows, note 12) |

**DISARM principle (INV-4, 2026-11-22).** An explicit DISARM request (the transmitter's ARM-button edge, the API's `disarm` / `emergency`, the CLI's `disarm` / `emergency`) is always accepted in an armed state from every source, whoever armed the craft; an unmanned craft must never be left unstoppable. The on-board button click is the exception (ignored in flight). ARM conditions may differ per source: the CLI ARM requires STABILIZE / ACRO. See `detailed_design.md` §3.1 "CLI input columns".

**INV-2, stale link in LANDING (2026-12-06).** On a stale or never-received link (a comm-loss failsafe, or an API-only flight with no transmitter) the pilot's stick is not used. In POS_HOLD and above the landing keeps the position hold with CENTRED inputs above the cutoff height (`kLandingPositionHoldCutoffM` = 0.08 m; the hold target is the one of the FLYING phase, not re-captured at `land`); otherwise (below the cutoff, ToF silent, a mode below POS_HOLD) the attitude is levelled. Reason: an API-only landing drifted with the hold's residual velocity because the levelling started at the beginning of the descent; measured in SILS (`api_land_hold_no_link_gust`), the craft touched down 0.134 m from the launch point before the change and 0.028 m after it. A sweep of 17 `land` times (17.00-21.00 s) gave, with a transmitter stream, 0.019-0.185 m before and 0.015-0.039 m after the change, and 0.007-0.031 m after it with no transmitter.

**Cross-cutting rules for the ToF episode (the Japanese section has the full R1-R16 / INV-1..4 tables).** R16: timeouts are judged on the subscriber side with `sf::SilenceWatch`; Failsafe owns the judgement and hands it over as an EVENT (`system_alert`) and a LEVEL (`failsafe_status`); every reader passes the level through `sf::FailsafeStatusGuard`, so a status nobody refreshes reads as silent. INV-3: detection and decision are separate: ImuTask publishes the facts (`tof_health`: the estimator adopted N samples in a row with a small innovation and the ToF has been responding for 1 s; only invalid samples while flying), Failsafe judges the episode, StateManager decides through the pure functions of `tof_silence_policy.hpp` and is the only transition executor; while an episode lasts ImuTask never uses the raw ground-contact flag (`groundContactTrusted()`: armed = airborne), which `TakeoffLandingMgr::markAirborne()` has flipped to the safe side. The release of the estimator's position/velocity pin is a SEPARATE fact from the ground flag (`TakeoffLandingMgr::isEstimatorReleased()`, its own height `kEstimatorReleaseHeightM`), detected in the same layer and read by `ImuTask::applyVerticalGroundHandoff()` only (`estimatorHoldTrusted()`, the same ToF-silence rule); the other users of the ground flag are unchanged (`detailed_design.md` Note 16). INV-4: every (state x mode x input) cell is in the normative table (`detailed_design.md` §3.1) and checked on the host (`test/test_tof_silence.cpp`, `test/test_tof_health.cpp`, `test/test_takeoff_policy.cpp`). The TAKEOFF decisions (manual / auto completion, the abort on the POSITIVE floor evidence of a healthy ToF, the comm-loss landing from TAKEOFF / FLYING) are the pure functions of `takeoff_policy.hpp`; the floor evidence is detected in ImuTask (`TakeoffFloorWatch`, published as `tof_health.floor_stays`) and executed by StateTask / StateManager. A missing proof is never taken as proof that the craft is on the floor: no safety decision is gated on an accelerometer-only "left the floor".

> **What "Pilot" means for yaw (2026-11-22):** with the yaw stick neutral, the heading hold (`detailed_design.md` §4) keeps the heading: "hold the heading" is the pilot's intent. This is the same in TAKEOFF and LANDING, with the guidance flag still set, whatever the mode or the throttle value (the heading hold may be skipped only while guidance actually drives the yaw rate). A deliberate yaw stick input is followed.

## 5. Data Flow Design

### Main Pipeline

```
sensor.imu (400Hz)
    │ Lock-free Ring
    ▼
ImuTask [Estimation]
    │ predict (400Hz) + update (async per sensor rate)
    │
    ├── sensor.tof (30Hz)   ← FreeRTOS Queue
    ├── sensor.flow (100Hz) ← FreeRTOS Queue
    ├── sensor.mag (25Hz)   ← FreeRTOS Queue
    └── sensor.baro (50Hz)  ← FreeRTOS Queue
    │
    ▼ estimate.state (Shared memory + Task Notify)
    │
ControlTask [Control + Actuation]
    │ References command.setpoint
    │ control.output → actuator.motor
    ▼
Motor output
```

### Synchronization

- **IMU → Estimation → Control**: Task Notification from IMU task wakes Control task (400Hz sync)
- **Other sensors → Estimation**: Asynchronous. Observation update only when data arrives
- **All data → Logger**: Lock-free Ring Buffer retains all samples

### Log Flow

```
ESP_LOG (any task) ──→ log sink (sf_core/log_sink.cpp; the caller only copies)
                         ├── console ring ──→ LogTask ──→ USB console
                         └── WiFi ring (only while a capture is active) ──→ TelemetryTask (Data Stream)
                                                                        ──→ text-log packet 0x51 (at most every 100 ms, at most 1024 bytes per packet)
```

The numeric streams (the unified packet 0x50 and the status packet 0x4F of the Data Stream) and the text log (0x51) travel as separate packets over the same UDP socket from the same TelemetryTask. The status packet (v4) also carries the ToF diagnostics, the loop-timing counters, the non-finite counters and the loss counters of the log paths (`docs/architecture/udp-telemetry-design.md`). There is one logging mechanism (the sink); the console and the WiFi capture are its two exits.

## 6. Task Design

### Task List

| Task | Rate | Priority | Stack | Components |
|------|------|----------|-------|------------|
| ImuTask | 400Hz | 24 | 16KB | Sensing(IMU) + Estimation |
| ControlTask | 400Hz(IMU sync) | 23 | 8KB | Control + Actuation |
| StateTask | Event-driven | 22 | 4KB | State Management |
| FlowTask | 100Hz | 20 | 8KB | Sensing(OptFlow) |
| MagTask | 25Hz | 18 | 8KB | Sensing(Mag) |
| BaroTask | 50Hz | 16 | 8KB | Sensing(Baro) |
| CommTask | 50Hz | 15 | 4KB | Communication + Command Processing |
| TofTask | 30Hz | 14 | 8KB | Sensing(ToF) + TL Manager |
| TelemetryTask | 50Hz | 13 | 4KB | Telemetry |
| PowerTask | 10Hz | 12 | 4KB | Sensing(Power) + Failsafe |
| ButtonTask | 50Hz | 10 | 4KB | Button input |
| NotifyTask | 30Hz | 8 | 4KB | Notification(LED/Buzzer) |
| ShowTask | 50Hz | 7 | 4KB | Show sequence (takeoff request, trajectory, landing request; `show_flight.md`) |
| ApiTask | 50Hz(polling) | 6 | 6KB | External API(Tello-style UDP:8889) + scheduled autotune |
| TelloStateTask | 10Hz | 6 | 4KB | Telemetry(Tello state UDP:8890) |
| CLITask | 20Hz | 5 | 8KB | CLI + Parameters |
| LogTask | Async | 5 | 6KB | Data Logger + Blackbox + log sink (ESP_LOG output) |

A build with `CONFIG_SF_ENABLE_UWB` (off by default) adds UwbTask (one run per ranging cycle, priority 11, 8KB, core 0), which passes the horizontal position to the estimator on `sensor_uwb` (used only with `eskf.use_uwb=1`). It ends at boot when there is no module or no anchor is configured.

### Log Output Path (400 Hz tasks never wait for the console)

`ESP_LOG` writes to the USB console, and the write can make the caller wait (small transmit buffer; up to 50 ms when the USB host stops taking data). ImuTask and ControlTask run at 400 Hz (2.5 ms period), so one log line can cost a whole cycle. At the ARM transition ControlTask logs "PID controller reset", "Mode: ...", "Actuator armed ..." and "Motors armed", and ImuTask logs "Calibration re-seeded ...".

So **LogTask replaces the output function of `ESP_LOG` (the log sink)**. A caller (any task) formats the line and copies it into a fixed-size ring (`sf::LogRing`, 4 KB) in a few microseconds without touching the console; only LogTask (priority 5, no deadline) writes the ring to the console. During a WiFi capture (`sf log wifi`) the same critical section also copies the line into a second ring (for WiFi, 4 KB), and TelemetryTask sends it through the existing Data Stream path (non-blocking `sendto`) as the text-log packet (0x51), at most every 100 ms and at most 1024 bytes per packet (see the log flow). The console and the WiFi capture are two exits of the same sink: there is one logging mechanism. While no capture is active the WiFi ring is not written. The wording and conditions of every message are not altered by the sink, and `ESP_LOG` lines keep their order among themselves. Their order relative to `printf` (CLI replies and prompts) can change (logs are up to about 10 ms late). In the TCP CLI, `CLITask` redirects `stdout` to the socket, so the `ESP_LOG` lines of `CLITask` bypass the ring and are written straight to that socket (not to USB). When the ring is full the line is dropped, and "log sink full: N lines dropped" is printed before the first line stored after the loss. LogTask itself can wait up to 50 ms on the console, so Blackbox records can be missed during that wait when Blackbox is enabled. Logs before LogTask starts (the boot sequence) still go straight to the console. `reboot` drains the ring with `sf::tasks::flush_log_sink()` before restarting so the last messages are not lost.

Whether the period is kept is measured by `sf::LoopTimingMonitor` (`imu_loop_timing` from ImuTask, `control_loop_timing` from ControlTask, published every second, shown by the CLI `status` and carried by the status packet v4 of the WiFi capture). See `detailed_design.md` §8. NaN and infinity on the control path are counted per boundary by `sf::NonFiniteMonitor` (ControlTask publishes `nonfinite_status`, shown by the CLI `status` and carried by the status packet v4 of the WiFi capture), and at the motor command exit a motor whose value is not finite gets duty 0 (`detailed_design.md` §8).

### Placement of the 400 Hz Task Code and the Instruction Cache

To keep one 400 Hz ImuTask cycle (2.5 ms) within budget, the code of ImuTask and the ESKF is placed in IRAM (the internal RAM that holds code) and the instruction cache (the fast memory that holds copies of flash code) is set to 32 KB. The control laws, the state machine and the task structure are unchanged; only where the code lives and the cache size change.

| Item | Content |
|------|---------|
| Code placed in IRAM | `main/hot_iram.lf` (linker fragment): imu_task of libmain.a and all of libsf_estimator_eskf.a, .text only. Always on through LDFRAGMENTS in `main/CMakeLists.txt` |
| Instruction cache | 32 KB (`CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB` in `sdkconfig.defaults`). Cost: about 16 KB of internal RAM |
| Basis and measurements | Chapters 7 and 8 of `docs/hardware/mcu-memory.md`. The measurements are from builds of the experiment branch; the firmware in this form has not been measured yet |
| Workshop firmware (`firmware/workshop`) | Uses the same fragment (`LDFRAGMENTS` in `firmware/workshop/main/CMakeLists.txt` refers to `firmware/vehicle/main/hot_iram.lf`; it is not copied) and the same instruction cache setting (`firmware/workshop/sdkconfig.defaults`) (developer's decision, 2026-11-21). Checked up to the build; not measured on the real craft |

### Components Without Dedicated Tasks

| Component | Method | Reason |
|-----------|--------|--------|
| Calibration Mgr | Called from State Mgr onEnter callback | Active only during INIT/IDLE |
| Navigator | Future: add as independent task | Structure only in initial implementation |
