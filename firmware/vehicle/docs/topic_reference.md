# vehicle Topic Reference
# vehicle トピックリファレンス

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 本文書の位置づけ

### このドキュメントについて

vehicle の **Pub-Sub Topic システムの Single Source of Truth (SSOT)** 文書である。学習者・利用者・拡張者が Topic を使うために必要な情報を **この 1 文書で完結** させる。

### 対象読者

- L0 学習者（Workshop 受講者）— `ws::*` API の裏で何が起きているかを理解したい時の参考
- **L1 学習者（推定・制御・ガイダンス）** — メインターゲット。自分のロジックを書くために Topic を subscribe / publish する
- L2 / L3 学習者・実装者 — Topic が他のレイヤーとどう接続するかを把握する

### Topic SSOT ルール（R9）

- 新規 Topic を追加するときは、本文書の表 (§3) を **同じ PR で必ず更新** する
- Topic 名・データ型・rate・publisher / subscriber を変更したときも本文書を同期
- Topic を**削除**する場合は、本文書から削除し、変更履歴を §8 に記録する

### 関連文書

| 文書 | 役割 |
|------|------|
| [`architecture.md`](architecture.md) | 階層構造・コンポーネント・横断ルール |
| [`detailed_design.md`](detailed_design.md) §2 | Topic 実装方針（`extern` 宣言 + 実体定義）、API、追加手順 |
| [`hardware_init.md`](hardware_init.md) | BSP 層・HW 初期化（`sensor_health` の publisher 側） |
| **本文書** | **Topic 一覧の SSOT、使用パターン、ハマりポイント** |

---

## 2. 3 つのバッファ方式

vehicle の Topic はテンプレートで 3 つのバッファ方式から選ぶ。データの特性に合わせて使い分ける。

```cpp
Topic<DataType, BufferPolicy, BufferSize>  topic_name;
```

### 2.1 Latest — 最新値キャッシュ

| 項目 | 内容 |
|-----|-----|
| 実装 | `xSemaphoreTake` / `xSemaphoreGive` による mutex 保護 |
| 容量 | 常に最新 1 個のみ（古い値は上書き） |
| ISR 安全性 | × NG（mutex は ISR 禁止） |
| 複数 subscriber | ○ OK（latest() がコピーを返す） |
| 用途 | 状態推定値、制御出力、コマンド設定値、システムモード |
| 損失 | 損失許容（古い値は失われる） |

### 2.2 RingBuffer — ロックフリーリング

| 項目 | 内容 |
|-----|-----|
| 実装 | `std::atomic<uint32_t>` による head / tail、`memory_order_acquire/release` |
| 容量 | テンプレート指定（**2 のべき乗必須**、ビットマスクで高速化） |
| ISR 安全性 | ○ OK（ロックフリー atomic） |
| 複数 subscriber | × **SPSC（Single Producer / Single Consumer）専用** |
| 用途 | 高レート連続データ（IMU 400Hz） |
| 損失 | 満杯時は最古を上書き（FIFO） |

### 2.3 Queue — FreeRTOS Queue

| 項目 | 内容 |
|-----|-----|
| 実装 | `xQueueSend` / `xQueueReceive` |
| 容量 | テンプレート指定 |
| ISR 安全性 | ○ OK（`xQueueSendFromISR` 利用可） |
| 複数 subscriber | × NG（read で消費される） |
| タイムアウト | ○ `read(out, ticks)` で待機可 |
| 用途 | 低レートセンサ（ToF / Flow / Mag / Baro）、システムアラート |
| 損失 | 満杯時は publish ドロップ（**警告なし**） |

### 2.4 選択フローチャート

```
　Topic 設計
　　│
　　├─ 高レート (>100Hz) で全サンプル必要 ──→ RingBuffer (size = 2 のべき乗)
　　│
　　├─ 低レートでイベント駆動 ─────────→ Queue (size = ~2-4)
　　│
　　└─ 最新値だけ必要、複数 reader 想定 ──→ Latest (size = 1)
```

---

## 3. Topic 一覧表

### 3.1 定義済み Topic（実体定義済み）

| # | Topic 名 | データ型 | バッファ | サイズ | Publisher | Subscriber | レート | 用途 |
|---|---------|---------|--------|------|-----------|-----------|------|----|
| 1 | `sensor_imu` | `ImuData` | RingBuffer | 8 | ImuTask | ImuTask 内 estimator | 400Hz | IMU 加速度+ジャイロ（生 SPI 読み取り後の変換済み） |
| 2 | `sensor_tof` | `TofData` | Queue | 2 | TofTask | ImuTask::processAsyncSensors | 30Hz | ToF 距離（底面）。測定品質の診断値（`signal_rate`・`ambient_rate` [Mcps]、`sigma_mm` [mm]。ドライバの値で、`status` は VL53LX の range status）も含む。診断値は ImuTask が `sensor_snapshot` へミラーし、ステータスパケット v4 が WiFi 取得で送る（ログ専用。これで判断する側はない） |
| 2 | `sensor_tof_front` | `TofData` | Queue | 2 | TofTask | ImuTask::processAsyncSensors（SensorSnapshot へミラーのみ・融合しない） | 30Hz | ToF 距離（前方・任意センサ・ログ専用。テレメトリ 0x47）。底面と同じ診断値を運ぶ（ステータスパケット v4） |
| 3 | `sensor_flow` | `FlowData` | Queue | 2 | FlowTask | ImuTask::processAsyncSensors | 100Hz | OptFlow 速度 |
| 4 | `sensor_mag` | `MagData` | Queue | 2 | MagTask | ImuTask::processAsyncSensors | 25Hz | 地磁気 |
| 5 | `sensor_baro` | `BaroData` | Queue | 2 | BaroTask | ImuTask::processAsyncSensors | 50Hz | 気圧・高度 |
| 5b | `sensor_uwb` | `UwbFix` | Queue | 2 | UwbTask（SILS のシナリオ `uwb` も発行） | ImuTask::processAsyncSensors | 約 28 Hz | UWB 測位の水平位置（部屋座標、z が上。z はソルバに与えた高さ）・標準偏差・使ったアンカーの数・**測距した時刻**。`CONFIG_SF_ENABLE_UWB=y` のビルドでだけ存在する（既定は無効）。`docs/plans/uwb-positioning.md` |
| 5c | `uwb_measurement` | `UwbMeasurement` | Latest | 1 | UwbTask | TelemetryTask（Data Stream 0x53）、CLITask（`uwb`） | 測距 1 周ごと（約 28 Hz） | 機体の UWB モジュールが測った距離・位置・統計。記録と表示のため。推定器に渡す位置は `sensor_uwb`。`CONFIG_SF_ENABLE_UWB=y` のビルドでだけ存在する |
| 5d | `uwb_aiding` | `UwbAiding` | Latest | 1 | ImuTask（状態が変わったとき） | CLITask（`uwb`） | 変化時 | 推定器の UWB 補正の状態（測位値なし・原点の学習中・使える・機首の向きの誤り）・原点の部屋座標・測った機首のずれ。`CONFIG_SF_ENABLE_UWB=y` のビルドでだけ存在する |
| 6 | `sensor_power` | `PowerData` | Latest | 1 | PowerTask | TelemetryTask, FailsafeTask | 10Hz | 電源・電流 |
| 7 | `estimate_state` | `StateEstimate` | Latest | 1 | ImuTask | ControlTask, TelemetryTask | 400Hz | 姿勢・位置・速度 |
| 8 | `command_setpoint` | `CommandSetpoint` | Latest | 1 | CommTask (ESP-NOW recv) | ControlTask | 50Hz | パイロット指令 |
| 9 | `control_output` | `ControlOutput` | Latest | 1 | ControlTask | TelemetryTask | 400Hz | 推力・トルク出力 |
| 9b | `controller_status` | `ControllerStatus` | Latest | 1 | ControlTask | ApiTask, ImuTask（ToF なし接地検出器）, TelemetryTask（50 Hz の記録用の目標と励振の状態） | 400Hz | guidance_active の事実（誘導解除を API へ同期, M-3）。フリップ関連は `flip_ready`/`flip_block_reason`/`flip_active`/`flip_done`/`flip_result` に加え、フライトログ用の `flip_phase`（`FlipPhase`: Idle/Boost/Spin/Brake/Recover/Done）と `flip_phi_rad`（積算回転角）。ToF なしの降下の事実として `vertical_velocity_up`（加速度計に基づく鉛直速度の推定、上が正 [m/s]）と `blind_thrust_ratio`（指令推力 ÷ 支持推力。ToF なし降下がなければ 0）を載せ、ImuTask の加速度計による接地検出器（衝撃のあとの静止、または床が機体を支えている）が読む。検出器は ToF が出力停止の LANDING で働く。`vertical_rise_m`（地上で最後に静止してからの上昇量の推定 [m]、鉛直速度の推定の積分、静止中は 0）は、ImuTask の ToF 健全性トラッカーが、TAKEOFF で「床を離れた」と「まだセンサの不感帯にいる」を区別するのに読む（`tof_health_tracker.hpp`。誤っても無効サンプルを「早く」数えるだけなので、安全判断の判定条件には使わない）。`position_hold_valid` / `position_hold_ned`（制御器が POS_HOLD で保持している水平の点、NED の北・東 [m]。取り込み済みのときだけ有効）は、API の `takeoff` の完了のとき ApiTask が読み、誘導目標の水平を、その時点の推定の位置でなくこの点にする（上昇中のずれを目標に取り込まない。`detailed_design.md` 注4 ④）。ControlTask が armed 中のみ発行（disarm 中は最後の値のまま）。Data Stream が 400Hz `flight_phase`・50Hz `flight_flags` として記録（`protocol/spec/flight_log.yaml`）。`vertical_velocity_up`・`vertical_rise_m`・`blind_thrust_ratio`（ログの列名は `descent_thrust_ratio`）は 50Hz `tof_silence`（0x4E）にも載る 推力励振（診断オーバーレイ。detailed_design §3「推力励振」）の状態として `thrust_excitation_state`（0 なし・1 待機・2 立ち上げ・3 実行・4 立ち下げ）・`thrust_excitation_result`（0 なし・1 実行中・2 満了・3 拒否・4 打ち切り）・`thrust_excitation_reason`（理由の符号）・`thrust_excitation_elapsed_ms`・`thrust_excitation_amplitude_permille`・`thrust_excitation_ack`（制御器が受理・拒否した命令の通し番号）を載せる（ApiTask が応答に使う）。50 Hz の記録 `ctrl_ref` 用に、高さの目標 `reference_altitude_m`・鉛直速度の指令 `reference_climb_velocity_mps`・スティックの上昇率の指令 `reference_climb_rate_command_mps`・位置の保持の目標 `reference_position_ned`（TelemetryTask が読む）も載せる。 |
| 9c | `thrust_excitation_command` | `ThrustExcitationCommand` | Queue | 2 | ApiTask | ControlTask | event | 推力励振の命令（種類: 多重正弦波・階段・取り消し、振幅[%]・長さ・半周期・回数、通し番号）。ControlTask が飛行中（ARM 中）にだけ取り出して制御器の `startThrustExcitation()` / `cancelThrustExcitation()` に渡す。`Queue` なので `overflow_count` を持つ（R14）。角速度の励振用 `sysid_command` とは単位が違う（[rad/s] と [%]）ので別のトピックにした |
| 9d | `show_command` | `ShowCommand` | Queue | 2 | ApiTask | ShowTask | event | 演技の開始・取り消し（通し番号つき）。[`show_flight.md`](show_flight.md) |
| 9e | `show_status` | `ShowStatus` | Latest | 1 | ShowTask | ApiTask（`show result?`、演技中のコマンドの拒否） | 50Hz | 演技の進行・直前の結果・演技時刻・推定位置と軌道の水平の差 |
| 10 | `actuator_motor` | `MotorOutput` | Latest | 1 | ControlTask | (motor driver) | 400Hz | モータ duty |
| 11 | `system_mode` | `SystemMode` | Latest | 1 | StateTask | ControlTask, NotifyTask, CLI, ImuTask・StateTask（`state_since_us`） | event | ARM 状態・フライトモード・`arm_block`（ARM が今拒否される理由 `ArmBlock`: None/Pairing/Battery/Calibrating/BenchRelevel/TiltPending/TiltMismatch/TofSilent。StateManager が ARM 前判定を1か所で評価し、変化時のみ再発行。NotifyTask の LED と CLI `status` が読む。detailed_design §3 注10）。`mode_block`（直近のモード変更要求が拒否された理由 `ModeBlock`: None/TofSilent/TofSwitchConsumed。ToF 出力停止のエピソード中の ALT_HOLD・POS_HOLD 要求。TofSilent=地上で拒否（エッジは持続し、エピソード終了で自動適用）、TofSwitchConsumed=飛行中に拒否（エッジは消費、パイロットが入れ直す）、detailed_design 注12）。`state_since_us`（`state` に入った時刻 [us]。StateManager が刻む「この状態にいる時間」の唯一の時計。TAKEOFF の経過時間は ImuTask の ToF 無効の規則と StateTask の中止の両方がこれの差で求める）。Data Stream が `mode_block`（`arm_block` は 50Hz `flight_flags`） を 50Hz `tof_silence`（0x4E）として記録（`protocol/spec/flight_log.yaml`） |
| 12 | `system_alert` | `SystemAlert` | Queue | 4 | Failsafe (PowerTask) / ImuAnomalyDetector (ImuTask) | StateTask (StateManager), TelemetryTask | event | 警告・エラー。`AlertType` に `TOF_SILENT`（7: 下向き ToF 出力停止。ARM 中のみ・約 1 s ごとに再発報、detailed_design 注12）を追加。`LOW_BATTERY` の EMERGENCY は危険電圧未満の間、領域への突入時と約 5 s ごとに再発報する（detailed_design 注14） |
| 13 | `pilot_request` | `PilotRequest` | Latest | 1 | CommTask | StateTask | 50Hz | ARM + フライトモード選択（sf_comm → StateTask） |
| 14b | `failsafe_status` | `FailsafeStatus` | Latest | 1 | Failsafe (PowerTask) | StateManager（ARM 前判定3b・モード拒否・ToF なしの着陸の時間切れ）, ImuTask（接地フラグの採用）, ControlTask（制御器へ `StateEstimate.tof_silent` を注入）, NotifyTask, CLI | 10Hz | フェイルセーフの継続状態（レベル）。現在は `tof_silent`（下向き ToF の出力停止の「エピソード」中: 0.3 s 新サンプルが無い／一度も出していない／飛行中に無効サンプルだけが 0.5 s 続く／サンプルは戻ったが推定器がまだ ToF を取り込み直していない）と、その理由 `tof_reason`（`ToFSilenceReason`: None/NoSample/InvalidStuck/Reacquiring/StatusStale）。イベントは `system_alert`、継続状態はこちら。**読む側は `sf::FailsafeStatusGuard`（`failsafe_status_guard.hpp`）に通す**: 1 s 更新されない状態は出力停止（StatusStale）と読む（detailed_design 注12）。Data Stream が `tof_silent`・`tof_reason` を 50Hz `tof_silence`（0x4E）として記録（`protocol/spec/flight_log.yaml`） |
| 14c | `tof_health` | `ToFHealth` | Latest | 1 | ImuTask | Failsafe (PowerTask)、StateTask（`floor_stays`・`floor_seen`・`floor_leaving`・`lifted_off`） | ToF サンプルごと（約 30 Hz） | 下向き ToF について ImuTask（ToF サンプルの唯一の消費者）が持っている事実。`altitude_reliable`（推定器が小さなイノベーション 0.10 m 以下で 10 サンプル連続採用し、かつ ToF が 1 s 生存＝取り込み直した）、`invalid_stuck`（飛行中に無効サンプルだけが 0.5 s 続く）、`floor_stays`（TAKEOFF 中、健全な ToF が 5 cm 以下の有効な高さを読み、その読みが 1 s 増えない＝機体が床の上にいるという積極的な証拠。`sf::TakeoffFloorWatch`、`takeoff_policy.hpp`。StateTask が自動離陸の中止の判断に読む。この値は経過を持たず、ToF サンプルごとに計算し直す。読む側は Failsafe の出力停止の判定〔R16〕が健全と言う間だけ数える）、`floor_seen`（`floor_stays` のラッチ = 一度立ったら解除の条件まで保持する仕組み: 証拠が TAKEOFF の中で一度立ち、以後、機体が床を離れた証拠〔5 cm を超える有効な読みが 1 s 続く、または 15 cm を超える有効な読みが 1 つ〕が来ていない。StateTask が自動離陸の「完了」を止める判断と、解けないラッチを LANDING で終わらせる判断〔`decideTakeoff()`。`floor_stays`・`floor_leaving` と組み合わせる〕に読む。出力停止の判定の条件にはしない）、`floor_leaving`（健全な ToF が 5 cm を超える有効な高さを「今」読み、その区間が続いている＝機体が床を離れつつある。`TakeoffFloorWatch::leaving()`。ゆっくり浮く機体を、離れつつある途中で LANDING で終わらせないために StateTask が `decideTakeoff()` に渡す。読む側は `floor_stays` と同じく、Failsafe の出力停止の判定が健全と言う間だけ数える）、`lifted_off`（ARMED_GROUND 中、健全な ToF が 5 cm を超える有効な高さを 1 s 途切れずに読んだ＝機体は床を離れたという積極的な証拠。ラッチで、状態が ARMED_GROUND でないと消える。`sf::LiftoffWatch`、`takeoff_policy.hpp`。StateTask が手動モード〔ACRO / STABILIZE〕の ARMED_GROUND → TAKEOFF を `decideArmedGroundTakeoff()` で判断するのに読む。無効サンプルは区間を途切れさせる〔`floor_leaving` と違う〕。読む側は Failsafe の出力停止の判定が健全と言う間だけ数える）。純粋ロジック `sf::ToFHealthTracker` で追跡。判定（`failsafe_status`）は Failsafe、事実だけをここに出す（INV-3、detailed_design 注12）。Data Stream が `altitude_reliable`・`invalid_stuck` を 50Hz `tof_silence`（0x4E）として記録（`protocol/spec/flight_log.yaml`） |
| 14d | `imu_loop_timing` | `LoopTiming` | Latest | 1 | ImuTask | CLI（`status`）、TelemetryTask（Data Stream のステータスパケット v4。WiFi 取得の `loop_timing` ストリーム） | 1Hz | ImuTask が 400Hz の周期をどれだけ守れているか。連続する周期の実行開始の間隔の最大（`period_max_us`）、間隔が 1.5 周期を超えた回数（`late_count` = ティックの取りこぼし）、実行開始から次の待ちまでの最大（`busy_max_us`）と 1 周期を超えた回数（`over_budget_count`）。`armed_*` は ARM 中に始まった周期だけの同じ 5 項目。起動以降の累計。純粋ロジック `sf::LoopTimingMonitor`、発行は `tasks/loop_timing_scope.hpp`（detailed_design §8） |
| 14e | `control_loop_timing` | `LoopTiming` | Latest | 1 | ControlTask | CLI（`status`）、TelemetryTask（同上） | 1Hz | ControlTask について同じ（`imu_loop_timing` と同じ型・意味）。講習用ファーム（workshop）の ControlTask は発行しない（`cycles` が 0 のまま） |
| 14f | `nonfinite_status` | `NonFiniteStatus` | Latest | 1 | ControlTask | CLI（`status`）、TelemetryTask（ステータスパケット v4。WiFi 取得の `nonfinite` ストリーム） | 1Hz と検出した周期ごと | 制御経路で見つかった有限でない数（NaN・±無限大）。ARM 中の制御周期だけを検査し、`checked_cycles`（検査した周期）、`detected_cycles`（有限でない値があった周期）、`stage_count[境界]`（境界ごとの周期数。`NonFiniteStage`: 推定値の入力・目標値の入力・制御器の外側ループの出力・制御器の出力・ミキサの出力・モータ指令）、`first_stage`・`first_us`（最初の検出の境界と時刻）。起動以降の累計で、検出しても飛行は止めない。純粋ロジック `sf::NonFiniteMonitor`、発行は `tasks/nonfinite_scope.hpp`（detailed_design §8）。講習用ファーム（workshop）の ControlTask は発行しない（`checked_cycles` が 0 のまま） |
| 14 | `system_status` | `SystemStatus` | Latest | 1 | ImuTask | StateManager(pre-arm), StateTask | 400Hz | 起動準備（calibrated）+ airborne + held + attitude_mismatch（地上で姿勢推定が重力と不一致、StateTask が DISARM/自己回復）+ attitude_verified（地上で判定済みかつ一致＝肯定の判定、StateManager が ARM に要求）+ `verdict_state_since_us`（`landing` を判定したときに ImuTask が読んでいた `system_mode.state_since_us`＝判定が属する状態の刻印。StateTask は、これが現在の `state_since_us` と「等しい」ときだけ `landing` を数える。detailed_design §3 注7）。detailed_design §3 注10 |
| 15 | `estimator_command` | `EstimatorCommand` | Queue | 4 | StateManager callbacks | ImuTask | event | 推定器 reset / 位置速度reset / bias freeze / recalibrate 指令（onEnter/onExit 集約） |
| 16 | `controller_command` | `ControllerCommand` | Queue | 4 | StateManager callbacks | ControlTask | event | 制御器 reset 指令（onEnter/onExit 集約） |
| 17 | `notify_command` | `NotifyCommand` | Queue | 8 | StateManager / Failsafe | NotifyTask | event | LED/ブザー通知指令（arm/disarm 音等。配線は Phase 6） |
| 18 | `sensor_health` | `SensorHealth` | Latest | 1 | sf_board | TelemetryTask, FailsafeTask | 1Hz | センサ presence / 鮮度（R15。publish 配線は Phase 6）。ビット順 = `SensorId`: bit0 IMU, 1 Mag, 2 Baro, 3 下向き ToF, 4 Flow, 5 Power, 6 前方 ToF（任意。未検出なら 0） |
| 19 | `pairing_state` | `PairingStatus` | Latest | 1 | StateTask (StateManager) | CommTask, NotifyTask | event | 現在の PairingState（NotPaired/Pairing/Paired）。comm が送出制御、notify が LED/ブザー表示 |
| 20 | `pairing_complete` | `PairingComplete` | Latest | 1 | CommTask (ESP-NOW recv / NVS load) | StateTask | event | comm の現在のバインド状態（bound + 学習/復元した送信機 MAC）。起動時の NVS 復元と Pairing 成立の両方を運ぶ |
| 21 | `sensor_snapshot` | `SensorSnapshot` | Latest | 1 | ImuTask (processAsyncSensors) | CLI (`sensor`), Telemetry（Data Stream のステータスパケット v4 は ToF の診断値も読む）, Failsafe（`tof_timestamp` で ToF 出力停止を判定、注12） | 400Hz | mag/baro/tof/flow の最新生値ミラー（baro は絶対の気圧高度に加え、観測専用の床基準の高さ `baro_height`・`baro_offset`・`baro_height_flags`・`baro_offset_age_decis`）（ToF は距離・status のほか診断値 `*_signal_rate`・`*_ambient_rate`・`*_sigma_mm`）（SPSC キューを奪わず監視できるよう ImuTask が複製）|
| 22 | `ui_command` | `UiCommand` | Queue | 4 | CLI (`sound`/`led`) | NotifyTask | event | UI 設定指令（ブザー mute / LED 輝度）。将来 WiFi/UDP からも注入可 |
| 23 | `motor_test` | `MotorTest` | Latest | 1 | CLI (`motor`) | ControlTask, StateTask（テスト後の再水平化）, StateManager(pre-arm) | event | ベンチ用モータ単体テスト（**disarmed 限定**、active/motor_id/duty/expiry_us、既定 inactive）|

### 3.2 予約 Topic（実体定義済み・producer 未配線、または未定義）

vehicle v3 設計で予約した将来 Topic。`command_target` は配線済み、`nav_path` は実体だけを定義済み（producer は将来配線）、`sensor_imu_raw` は未定義（型 `ImuRawData` も未定義）。

| # | Topic 名 | データ型 | バッファ | サイズ | Publisher | Subscriber | レート | 用途 | 状態 |
|---|---------|---------|--------|------|-----------|-----------|------|------|------|
| 24 | `command_target` | `GuidanceTarget` | Latest | 1 | ApiTask, ShowTask（演技中だけ） | ControlTask | event / 50Hz（演技中） | 誘導の目標: 位置（`mode` 1）・速度（2）・軌道の標本（3: 位置・速度・加速度・セッション） | 配線済み |
| 25 | `nav_path` | `NavigationPath` | Queue | 4 | (Navigator) | (Guidance) | 1Hz | 経路シーケンス | 実体定義済 (Phase 6 配線) |
| 26 | `sensor_imu_raw` | `ImuRawData` | RingBuffer | 8 | ImuTask | (学習者・SILS 検証) | 400Hz | キャリブ前の生 IMU。教育用、L2 学習者向け | 未定義 (M2) |

**新規 Topic の根拠（横断ルール対応）:**
- `sensor_imu_raw` — L2 学習者が「キャリブ前の生 IMU を見たい」「自分でキャリブを学びたい」シナリオに対応
- `sensor_health` — R15: publisher 死活監視を Topic 経由で構造化し、`volatile bool g_*_healthy` のような extern グローバルを使わない
- `command_target` / `nav_path` — R11: Guidance / Navigation 層の置き場所と入出力契約を今のうちに確定

### 3.3 データ型定義の場所

各 Topic のデータ型は `components/sf_core/include/data_types.hpp` で一元定義。
詳細は [`detailed_design.md`](detailed_design.md) §2「データ型定義」を参照。

---


**トピックではないもの（ログシンク）:** `ESP_LOG` の行は Topic では運ばない。ログシンク（`sf_core/log_sink.hpp`、`sf::log_sink`）は `sf::params` と同じ性質の `sf_core` の共通機構で、入力は 1 つ（`ESP_LOG` の出力関数）・出力先は 2 つ（コンソール: LogTask、WiFi 取得: TelemetryTask の Data Stream）。可変長の文字列は固定長の Topic 型に収まらず、呼び出し側に数 µs 以内のコピーだけを許すため、固定長リング（`sf::LogRing`）をクリティカルセクションで守る専用の経路にしている（`detailed_design.md` §8）。TelemetryTask は取得中だけこのリングから読む（`takeWifiLine`）。

## 4. 使用パターン（学習者が真似する最小コード）

### 4.1 パターン A — 最新値だけ欲しい（典型: 制御学習者）

```cpp
// ControlTask: 400Hz で最新の状態とコマンドを読む
void ControlTask(void* pvParameters) {
    while (true) {
        // ImuTask からの通知で実行を再開する（IMU 同期）
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        // 最新値のスナップショットを取得（複数回呼んでも安全）
        sf::StateEstimate state = sf::estimate_state.latest();
        sf::CommandSetpoint cmd  = sf::command_setpoint.latest();

        // 制御計算
        sf::ControlOutput ctrl = controller.compute(state, cmd, dt);
        sf::control_output.publish(ctrl);
    }
}
```

### 4.2 パターン B — 全サンプルを順に処理（典型: 推定学習者）

```cpp
// ImuTask: RingBuffer に溜まった全 IMU サンプルを処理
sf::ImuData imu;
while (sf::sensor_imu.read(imu)) {
    estimator.predict(imu, dt);   // 1 サンプルずつ予測ステップ
}

// Queue 系も同じパターンで使える
sf::TofData tof;
while (sf::sensor_tof.read(tof)) {
    estimator.updateTof(tof);    // 観測更新
}
```

### 4.3 パターン C — Publisher 側（典型: HW 学習者）

```cpp
// TofTask: 30Hz で ToF を読んで publish
void TofTask(void* pvParameters) {
    auto cfg = stampfly::VL53L3CXWrapper::Config::defaultBottom(
        sf::internal::board::i2c_bus()
    );
    static stampfly::VL53L3CXWrapper tof;
    tof.init(cfg);
    tof.startRanging();

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(33);  // 30Hz

    while (true) {
        bool ready = false;
        tof.isDataReady(ready);
        if (ready) {
            stampfly::DistanceData d;
            if (tof.getDistance(d) == ESP_OK && d.range_status == 0) {
                sf::TofData out;
                out.timestamp = esp_timer_get_time();
                out.distance_m = d.distance_mm * 1e-3f;
                sf::sensor_tof.publish(out);  // ← Topic に流す
            }
            tof.clearInterruptAndStartMeasurement();
        }
        vTaskDelayUntil(&last_wake, period);
    }
}
```

---

## 5. 運用上のハマりポイント

### 5.1 Subscribe するタイミング

| 質問 | 回答 |
|-----|------|
| Topic を subscribe する前にタスクを起動しても大丈夫？ | **OK**。`sf::topics_init()` を `app_main()` の Phase 2 で先に呼んでバッファを確保する。タスク起動順は不問 |

### 5.2 Buffer overflow

| 方式 | 満杯時の挙動 | 検知方法 |
|-----|-----------|--------|
| Latest | 古い値を上書き（常に最新 1 つ） | overflow という概念なし |
| RingBuffer | **最古サンプルを上書き** | サイレント（log なし） — 課題、§6 で改善計画 |
| Queue | **publish がドロップ** | サイレント — 課題、§6 で改善計画 |

→ 現状はサイレント喪失の検知手段がない。R14 で `overflow_count` 内蔵を予定。

### 5.3 Publisher が止まったときの検知

Topic は「鮮度（age）」を持たない。Subscriber 側でタイムスタンプ判定が必要。

```cpp
// CommandSetpoint には timestamp [μs] が含まれる
auto cmd = sf::command_setpoint.latest();
uint32_t now = esp_timer_get_time();
if (now - cmd.timestamp > 500'000) {  // 500ms 以上古い
    // Failsafe 発動 (R16)
    sf::system_alert.publish(SystemAlert{AlertType::COMM_TIMEOUT, now});
}
```

### 5.4 1 つの Topic に複数 Subscriber

| 方式 | 複数 subscriber | 注意点 |
|-----|--------------|------|
| Latest | ○ OK | 各 subscriber が独立コピーを取得（mutex で保護） |
| RingBuffer | × NG | SPSC 専用。複数 reader は **動作未定義**。必要なら Latest 並置か、別 Topic で再 publish |
| Queue | × NG | `read` が値を消費するため、複数 reader 不可 |

**実例**: `estimate_state` は ControlTask と TelemetryTask の両方が `latest()` で読んでいる。`sensor_imu` は ImuTask 内 estimator のみが `read()` する（他から触らない）。

### 5.5 ISR からの publish

| 方式 | ISR 安全 | 備考 |
|-----|--------|----|
| Latest | × | mutex を ISR 内で取れない |
| RingBuffer | ○ | atomic のみ、追加コードなしで OK |
| Queue | ○ | ただし `xQueueSendFromISR` を呼ぶ必要あり |

**実装例**: ボタン GPIO 割り込みハンドラから `button_event` Topic（Queue）に publish するなど。

---

## 6. 設計上の課題と改善計画

### 6.1 サイレント overflow（R14）

**実装済み（R14 達成）**: 全 Topic テンプレート（`TopicRing` / `TopicQueue`）に `std::atomic<uint32_t> overflow_count_` を内蔵し、満杯時のドロップ（RingBuffer の最古上書き、Queue のドロップ）を計上する。`overflowCount()` getter で参照可能（`TopicLatest` は上書きが仕様ゆえ常に 0 を返す＝監視側の統一アクセス用）。telemetry / sensor_health 経由の監視出力への接続は Phase 6 で行う。

```cpp
template<typename T, int Size>
class TopicQueue {
public:
    void publish(const T& d) {
        if (xQueueSend(queue_, &d, 0) != pdTRUE) {
            overflow_count_.fetch_add(1, std::memory_order_relaxed);
        }
    }
    uint32_t overflow_count() const { return overflow_count_.load(); }
private:
    std::atomic<uint32_t> overflow_count_{0};
};
```

### 6.2 Publisher / Subscriber 関係の検証手段（R13）

**現状**: 「タスク A が publish、B が subscribe」を宣言する仕組みがなく、コメントと本文書 §3 表だけが頼り。

**改善計画**: 各 task ヘッダ（`tasks/*.cpp`）の冒頭に `@publisher` / `@subscriber` アノテーションを必須化。

```cpp
/**
 * @file imu_task.cpp
 * @publisher  sensor_imu, estimate_state
 * @subscriber sensor_tof, sensor_flow, sensor_mag, sensor_baro
 * @design architecture.md §6 — ImuTask
 */
```

将来 lint で「宣言 ↔ 実コードの一致」を検証する余地を残す。

### 6.3 RingBuffer の SPSC 制限

**現状**: `sensor_imu` を複数 task から `read()` すると未定義動作。

**回避策**: 必要が出たら、対象 Topic を Latest 化するか、派生 Topic（例: `sensor_imu_decimated_50hz`）を別 publisher が再発行する。

### 6.4 Publisher 死活監視（R15）

**現状**: Topic 自体は鮮度を持たない。

**改善計画**: `sensor_health` Topic を `sf_board` が 1Hz publish。各 publisher の presence / last_update_us / quality を集約。Failsafe / Telemetry がここを subscribe して死活を判定。

```cpp
struct SensorHealth {
    uint32_t timestamp;
    struct Item {
        bool present;
        uint32_t last_update_us;
        float quality;  // 0.0 (bad) - 1.0 (good)
    };
    Item imu, tof, flow, mag, baro, power, comm;
};
```

---

## 7. Topic 追加時の手順（PR チェックリスト）

新しい Topic を追加するときは以下を全て満たすこと。

- [ ] `data_types.hpp` にデータ構造を追加（`timestamp` フィールドを必ず含める）
- [ ] `topics.hpp` に `extern Topic<>` 宣言を 1 行追加
- [ ] `topics.cpp`（または `params.cpp` 中の topic 実体定義）に対応する実体定義を 1 行追加
- [ ] **本文書 §3 の表に 1 行追加**（Topic 名 / データ型 / バッファ方式 / サイズ / publisher / subscriber / レート / 用途）
- [ ] Publisher 側の task ヘッダに `@publisher <topic_name>` を追加（R13）
- [ ] Subscriber 側の task ヘッダに `@subscriber <topic_name>` を追加
- [ ] レビュアーは「同じ PR 内で本文書が更新されているか」を確認
- [ ] バッファ方式の選定根拠を PR description に記載（§2.4 のどのケースに該当するか）
- [ ] レート要件と overflow 時の挙動を確認（特に Queue サイズの根拠）

---

## 8. 変更履歴（Topic の追加 / 変更 / 削除）

新規 Topic の追加、データ型の変更、削除があったときに記録する。

| 日付 | 変更 | Topic | 理由 / PR |
|------|------|-------|---------|
| 2026-04-12 | 追加 | sensor_imu, sensor_tof, sensor_flow, sensor_mag, sensor_baro, sensor_power, estimate_state, command_setpoint, control_output, actuator_motor, system_mode, system_alert | 初期実装（12 Topic） |
| 2026-05-09 | 予約 | sensor_imu_raw, sensor_health, command_target, nav_path | v3 設計で予約定義（M1b） |
| 2026-06-07 | 追加 | estimator_command, controller_command, notify_command | 設計準拠リファクタ Phase 0 — reset を onEnter/onExit に集約するための指令チャネル（R5） |
| 2026-06-07 | 同期 | pilot_request, system_status | 既存だが §3.1 表に未記載だったため追記（R9 同期） |
| 2026-06-07 | 実体定義 | sensor_health（予約→実体, publish は Phase 6）, command_target, nav_path | 予約 Topic の実体を定義（producer は将来配線） |
| 2026-06-07 | 全 Topic | overflow_count 内蔵（R14） | TopicRing/TopicQueue に overflow_count_ + getter を追加 |
| 2026-06-14 | 追加 | controller_status | 誘導解除（パイロット介入/モード変更）を API へ同期する guidance_active 事実（ControlTask → ApiTask, code-review M-3） |
| 2026-11-09 | 追加 | failsafe_status | 下向き ToF 出力停止のレベルを Failsafe から StateManager・ImuTask・ControlTask・NotifyTask へ渡す（通信断と同じ形: イベントは system_alert、継続状態は failsafe_status。R16）。`system_alert` に `TOF_SILENT`、`system_mode` に `mode_block` を追加 |
| 2026-11-09 | 追加・変更 | tof_health / failsafe_status | 出力停止の判定の拡張（サンプルが届くだけでは健全と見なさない）。`tof_health`（ImuTask → Failsafe）を追加し、`failsafe_status.tof_silent` を「サンプルが届かない」から「出力停止のエピソード（取り込み直すまで）」に拡張、`tof_reason` を追加。読む側は `FailsafeStatusGuard` を通す（古い状態は出力停止）。`ModeBlock::TofSwitchConsumed` を追加 |
| 2026-11-09 | 変更 | controller_status / StateEstimate | ToF なしの降下を鉛直速度の閉ループにした。`controller_status` に `vertical_velocity_up`・`blind_thrust_ratio` を追加（制御器 → ImuTask の接地検出器）、制御器の入力 `StateEstimate` に `airborne`（`system_status.airborne`。推定器の鉛直状態が接地ホールドで固定されていない）を追加（ControlTask が注入） |
| 2026-11-09 | 変更 | controller_status | `vertical_rise_m`（地上で最後に静止してからの上昇量の推定 [m]）を追加（制御器 → ImuTask の ToF 健全性トラッカー。TAKEOFF の無効サンプルを数え始める条件に使う） |
| 2026-11-22 | 追加 | controller_status | `position_hold_valid`・`position_hold_ned`（制御器の水平の保持点。ControlTask → ApiTask。API `takeoff` の完了で誘導目標の水平を保持点にし、推定の位置から取り直さない）。ログのパケットの形は変えない |
| 2026-11-23 | 追加 | thrust_excitation_command / controller_status | 推力励振（鉛直の同定用の揺さぶり）。新しい Queue トピック `thrust_excitation_command`（ApiTask → ControlTask）。`controller_status` に `thrust_excitation_*` 6 欄と、`ctrl_ref` 用の目標 4 欄（`reference_*`）を追加（ControlTask → ApiTask・TelemetryTask）。ログのパケットの種類は増やさず、`ctrl_ref` の欄を埋める |
| 2026-11-10 | 追加 | tof_health / system_mode | `tof_health.floor_seen`（ImuTask → StateTask。`floor_stays` のラッチで、自動離陸の完了を止め、解けないラッチを LANDING で終わらせる）、`tof_health.floor_leaving`（ImuTask → StateTask。機体が床を離れつつある区間。この間は LANDING で終わらせない）と `system_mode.state_since_us`（StateManager → ImuTask・StateTask。「この状態にいる時間」の唯一の時計。ImuTask と StateTask が別々に数えていた TAKEOFF の経過時間を 1 か所にした）を追加 |
| 2026-11-10 | 追加 | system_status | `system_status.verdict_state_since_us`（ImuTask → StateTask。着陸の判定が属する状態の刻印。LANDING の突入で、以前から残った判定を数えないための、等しいかの比較）を追加。`tof_health.floor_seen` の解除の条件（5 cm 超の有効な読みが 1 s、または 15 cm 超が 1 つ）と、`system_mode` の読み手（`state_since_us` を読む ImuTask・StateTask）を明記 |
| 2026-11-10 | 追加 | tof_health | 床の積極的な証拠。`tof_health.floor_stays`（ImuTask → StateTask。健全な ToF が床の近くの有効な高さを読み続ける間 true。自動離陸の中止の判断に読む）を追加。加速度計だけの「床を離れた」は、状態機械の安全判断の判定条件にしない（制御器の内部の `SupportThrustFilter::leftFloor()` は、支持推力の窓を開く内部の判定で、推力の上限の基準値（較正した値、早い推定、低くしたホバー推力の見積もりのどれか）の選択にだけ使う。制御器の中だけにあり、判断の条件ではない。blind_landing.hpp） |
| 2026-11-10 | 追加 | imu_loop_timing, control_loop_timing | 400Hz タスクの周期の監視（ImuTask・ControlTask が毎秒発行、CLI の `status` が表示）。型 `LoopTiming`（`data_types.hpp`）を追加。ARM の遷移で ESP_LOG が 400Hz の周期を 5〜50 ms 止めた原因（USB コンソールの待ち）への対策（ログシンク）の効果を、実機で数で確かめるため |
| 2026-12-28 | 追加 | sensor_uwb | UWB 測位の水平位置を推定器へ渡す（段階 1: コードと SILS のみ、既定のビルドには入らない）。Queue 2: ほかの低レートのセンサと同じで、400 Hz の ImuTask が毎周期排出するので溜まらない。溢れた場合に失うのは測位値 1 つ |
| 2026-12-29 | 追加 | uwb_measurement | 実機の UWB の測定の記録（段階 2）。sensor_uwb と分けたのは、記録だけの段階で測位値が推定器に届かないようにするため。Latest: 読む側は最新の 1 周が要るだけで、読み手が 2 つある（Queue は 1 読み手） |
| 2027-01-01 | 変更 | sensor_uwb | 実機の UwbTask が発行する（段階 4）。推定器が使うのは `eskf.use_uwb=1` のときだけ |
| 2027-01-01 | 追加 | uwb_aiding | UWB 補正の状態を CLI に表示するため。Latest: 読む側は今の状態が要るだけ |
| 2027-01-01 | 追加・変更 | show_command, show_status / command_target, controller_status | 演技の飛行（軌道の追従）。`show_command` は開始と取り消しを失わないよう Queue、`show_status` は最新だけが要るので Latest。`GuidanceTarget` に軌道の速度・加速度・セッション、`ControllerStatus` に `trajectory_session` を追加 |

---

<a id="english"></a>

## 1. About This Document

> **Status:** Topic system Single Source of Truth (SSOT). The Japanese section above is the authoritative version. Full English translation pending in M1c.

This document is the SSOT reference for the vehicle Pub-Sub Topic system. It covers:

- The 3 buffer policies (Latest / RingBuffer / Queue) and selection criteria
- Complete topic catalog (12 implemented + 4 reserved in v3)
- Usage patterns with minimal code examples
- Operational pitfalls (subscribe timing, overflow, publisher liveness, multi-subscriber, ISR usage)
- Design issues and improvement plans (R13–R16)
- Procedure for adding a new topic (PR checklist)

See the Japanese section above for full content.

> **Non-topic service (log sink):** `ESP_LOG` lines are not carried by a Topic. The log sink (`sf_core/log_sink.hpp`, `sf::log_sink`) is a shared facility of `sf_core` like `sf::params`: one entry (the `ESP_LOG` output function) and two exits (console: LogTask; WiFi capture: the Data Stream in TelemetryTask). Variable-length text does not fit a fixed-size Topic type and callers may only copy within a few microseconds, so it uses fixed-size rings (`sf::LogRing`) guarded by a critical section (`detailed_design.md` §8).
> **Added fields:** `TofData` carries `signal_rate`, `ambient_rate` [Mcps] and `sigma_mm` [mm] besides `distance` and `status` (the VL53LX range status); `SensorSnapshot` mirrors them for both ToF sensors; `imu_loop_timing`, `control_loop_timing` and `nonfinite_status` are also read by TelemetryTask for the status packet v4.

> **Optional topic (2026-12-28):** `sensor_uwb` (`UwbFix`, Queue 2, ImuTask consumes) exists only in a build with `CONFIG_SF_ENABLE_UWB`. It carries positions from UWB positioning in the room frame with the time of ranging. UwbTask publishes it (2027-01-01), as does the SILS event `uwb`; the estimator uses it only with `eskf.use_uwb=1`. `uwb_measurement` (`UwbMeasurement`, Latest, 2026-12-29) carries what the UWB module on the craft measured (UwbTask → Data Stream entry 0x53 and CLI `uwb`). `uwb_aiding` (`UwbAiding`, Latest, 2027-01-01) carries the state of the correction (no fixes, learning the origin, ready, wrong heading) from ImuTask to the CLI. See `docs/plans/uwb-positioning.md`.

> **Show flight (2027-01-01):** `show_command` (`ShowCommand`, Queue 2, ApiTask → ShowTask) starts or cancels a show; `show_status` (`ShowStatus`, Latest, 50 Hz, ShowTask → ApiTask) carries its progress and last result. `command_target` has a mode 3 for the samples of a trajectory (position, velocity, acceleration, session), and `controller_status.trajectory_session` tells which session the controller follows. See [`show_flight.md`](show_flight.md).
