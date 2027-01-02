# vehicle 機能ステータス — 計画・追加・未移植の整理

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このドキュメントについて

vehicle は、旧 vehicle_old（実機87フライトの旧世代ファーム）の設計思想を改め、**コードの責務の範囲を明確にして依存関係の絡み合いを防ぎ、保守・発展・更新を容易にする**ことを狙った、機能的には vehicle_old 互換でさらに発展させたファームウェアである（POS_HOLD 実機検証を機に vehicle から vehicle へ昇格済み）。本書はその開発状況を3つの観点で整理する:

1. **計画当初（設計文書）にあって完了したもの**（§2）
2. **計画当初にあって未完了のもの**（§3）
3. **後から追加されたもの** — 実機検証・設計議論が駆動した設計外の追加・仕様変更（§4）
4. **vehicle_old にあって vehicle にないもの** — 未移植・意図的廃止・等価置換の区別（§5）

### 対象読者

vehicle の開発状況を把握したい開発者・教材利用者。次に何を作るべきか／何が意図的に無いのかを判断する材料とする。

### 判定基準と更新

- 「計画当初」= 6設計文書（requirements / architecture / detailed_design / coding_and_education / development_roadmap / hardware_init）に記載があるもの
- 「完了」= 実装済みかつ SILS 再確認試験（変更で既存の動作が壊れていないかを自動で確かめる試験）または実機ベンチで検証済み
- 最終更新: 2026-07-05。機能の出入りがあったら本書を更新すること

## 2. 計画当初にあって完了したもの

### アーキテクチャ基盤

| 機能 | 内容 | 検証 |
|------|------|------|
| 4階層アクセス＋横断ルール R1〜R16 | コンポーネント責務分離、@design タグ、直接呼び出し禁止 | 全コードレビュー済（2026-06-10） |
| Pub-Sub トピック通信 | Latest / Queue / RingBuffer の3種、約30トピック | SILS＋実機 |
| BSP（sf_board） | バス所有（I2C/SPI/LEDC/RMT/netif）、Critical/Optional/Recoverable 起動分類 | 実機 |
| パラメータシステム | params.cpp = SSOT、NVS 永続化（FNV-1aキー）、ReloadParams によるライブ反映 | 実機 |
| タスク構成 | 17タスク（IMU/Control 400Hz、State、センサ群、Comm、Telemetry、Log、CLI、Notify ほか）、コア分担 | 実機（負荷 watermark 毎分ログ） |

### センサ・推定・制御

| 機能 | 内容 | 検証 |
|------|------|------|
| センサ HAL 一式 | BMI270（SPI 1600Hz・OSR4）/ PMW3901 / BMM150（25Hz・DRDYゲート）/ BMP280 / VL53L3CX（底面）/ INA3221 | 実機（全センサ設計レート達成を Data Stream で確認） |
| 15状態 ESKF | χ² 判定（カイ二乗判定）・active_mask による P 行列隔離・疎構造化（predict 720積和） | SILS G2 判定＋実機 |
| 推定器差し替え | IEstimator、`estimator_type` パラメータで ESKF / 相補フィルタ切替 | SILS 比較検証（P6） |
| 鉛直系 | ToF-only 鉛直＋接地アンカー＋離陸エッジの鉛直ハンドオフ | SILS alt_rmse 1.6cm＋実機 |
| 制御器差し替え | IController、カスケード PID（ACRO/STABILIZE/ALT_HOLD/POS_HOLD） | SILS 16シナリオ |
| 研究用 SNN（推定器・制御器） | ビルド時の選択。既定のビルドには入らず、`CONFIG_SF_ENABLE_SNN=y` で有効にしたビルドでだけ `estimator.type` = 2・`controller.type` = 1 を選べる（重みは未学習の仮置き。有効にすると内蔵 RAM を約 31 KB 使う）。有効にする方法: `idf.py menuconfig` の「StampFly Research Features」、または `firmware/vehicle/sdkconfig` に `CONFIG_SF_ENABLE_SNN=y` を 1 行足してから `sf build vehicle`。無効のビルドで保存済みの値が SNN を指していても、警告を 1 行出して ESKF・PID で起動する。SILS は常に有効 | ビルド（有効・無効とも）、SILS（有効。未学習のため墜落が想定どおり） |
| UWB 測位による水平位置の補正（段階 1）と、実機での測位の記録（段階 2） | ビルド時の選択 `CONFIG_SF_ENABLE_UWB`（既定 n）と `eskf.use_uwb`（既定 0）。取り込みの経路・部屋座標との位置合わせ・位置の補正まで。実機のドライバと UwbTask は**記録専用**で、測った位置は推定器に渡さない。`docs/plans/uwb-positioning.md` | ホスト試験＋SILS（`uwb_*` 5 本）。実機は未確認 |
| 演技の飛行（軌道の追従） | 演技ファイル（`.sfshow`）の転送・保存・検査、自動離陸、速度と加速度のフィードフォワードによる追従、着陸。灯りと複数機の時刻合わせは未実装。[`show_flight.md`](show_flight.md) | ホスト試験＋SILS（`show_*` 2 本）。実機は未確認 |
| POS_HOLD 実機検証 | roadmap Phase 4 | **実機検証済み**（保持精度 ±6-7cm, RMS 16mm） |
| ミキサー | B⁻¹ 制御配分（物理単位 Nm/N）＋モータ曲線＋ライブ電池電圧補償 | SILS＋実機 |
| 起動校正 | ジャイロ/加速度バイアス測定→推定器の初期値設定、完了まで ARM 判定 | 実機（§4 の静止判定で強化） |

### 状態機械・安全

| 機能 | 内容 | 検証 |
|------|------|------|
| フライト状態機械 | INIT→IDLE_GROUND↔IDLE_HELD→ARMED_GROUND→TAKEOFF→FLYING→LANDING、StateManager 単一所有 | SILS＋実機 |
| フェイルセーフ | 通信断／電池 EMERGENCY → 自動着陸（Landing verb、−0.3 m/s）、衝撃・ジャイロ異常 → 即時 DISARM | SILS commloss/crash_refly |
| 墜落→再飛行 readiness | ESKF リセット＋再校正＋モード再伝播の全鎖 | SILS crash_refly 21/21 |
| ペアリング | 相互 MAC 学習・混信フィルタ・NVS 復元・チャネル追従（1教室30機前提） | SILS pairing＋実機 |

### 通信・ログ・UI

| 機能 | 内容 | 検証 |
|------|------|------|
| SSOT プロトコル準拠 | ControlPacket 14B（protocol/spec 準拠、コントローラ無改変） | 実機 |
| Telemetry | UDP 50Hz 状態モニタ。受信は `sf telemetry`（ターミナル、`--web` でブラウザ。UDP→SSE プロキシ） | 実機＋ループバック E2E |
| Data Stream | 制御周期 400Hz の解析ログ。**旧 vehicle 電文完全互換**（UDP 8890 / 0x50 統合パケット）で `sf log wifi` → `sf log viz` が無改造で動く | 実機 E2E（全センサ設計レート、欠損ゼロ） |
| Data Stream のフリップ解析用エントリ | 0x4C（400Hz: `flight_state`・フリップのフェーズ/結果/積算角、40B）と 0x4D（50Hz: 操縦 ARM/FLIP ボタン・`flip_ready`/`flip_block_reason`・`arm_block`・姿勢判定、8B）。計約 +2.6 KB/s。旧ファームのログには無い（`sf log` 各コマンドは両方を読める） | ホスト単体試験＋SILS（`api_flip_roll`） |
| Data Stream の ToF 出力停止エントリ | 0x4E（50Hz、19B）: 加速度計に基づく鉛直速度の推定・上昇量の推定・ToF なし降下の推力比・フェイルセーフの判定と理由（`tof_silent`・`tof_reason`）・ToF の健全状態・`mode_block`。ログのストリーム名は `tof_silence`。統合パケットの最悪の長さは 1296 B から 1317 B（上限 1400 B、余裕 83 B）。旧ファームのログには無い | ホスト単体試験（電文の配置・最悪長）＋SILS（`tof_silent_*`）＋合成データの `sf log` 各コマンド |
| Data Stream のステータス v4（診断値） | 1 Hz のステータスパケット（0x4F）を 57 B から 224 B へ。ToF の測定品質（range status・信号/環境光レート・σ。下向き・前方）、2 つの 400Hz タスクのループ周期の数え上げ、有限でない数の数え上げ、ログ経路の欠落の計数（`log_stream` の溢れ・`sendto` 失敗・エントリ棄却・テキストログの破棄した行数）。v1〜v3 の先頭部分は不変で、旧い読み手も読める。バンドルのストリームは `tof_diagnostics`・`loop_timing`・`nonfinite`・`link_health` | ホスト単体試験（電文の配置・両言語で共有する基準ベクトル）＋SILS（`diagnostics_log`）＋`sf log` 各コマンド（新旧の一式）。実機の取得は未確認 |
| テキストログの WiFi 取得 | `ESP_LOG` の行（USB コンソールに出るもの）を、取得中だけ WiFi で PC へ送る（パケット 0x51、最大 100 ms ごと・1 パケット 1029 B まで）。ログシンクへの入力は 1 つで、出力先はコンソールと WiFi の 2 つ。400Hz タスクは行をコピーするだけで待たない。欠落（行を破棄した数・パケットの欠落）と切り詰めはデータに残る。バンドルの `text_log` ストリームを `sf log info --text` で読む | ホスト単体試験（シンクの 2 つの出力先・欠落・切り詰め・電文）＋ループバック取得の試験＋SILS（`diagnostics_log`）。実機の取得と 400Hz 周期への影響は未確認 |
| Blackbox | SPIFFS バイナリ記録、ARM→DISARM で1セッション | 実装済（SPIFFS 無しはグレースフル無効） |
| CLI（USB＋TCP） | esp_console レジストリ（R6）。USB Serial/JTAG REPL＋**TCP ポート23**（電池駆動ベンチ用） | 実機（モータテストで使用） |
| WiFi STA/AP 両対応 | `wifi.mode` パラメータ＋CLI `wifi`、ESP-NOW チャネル共存 | 実機 |
| LED/ブザー UI | 状態別 LED・イベント音・mute/輝度の NVS 設定 | 実機（§4 の2チャネル化で発展） |

### 開発基盤（SILS）

| 機能 | 内容 | 検証 |
|------|------|------|
| StampFly エミュレータ | 実 app_main・全タスク・実ドライバを**無改変**でホスト実行（Code Identity） | 16 シナリオの再確認試験 |
| シナリオ DSL＋expect 判定 | rc/wind/fault/bias/handle 注入、G1〜G4 機械判定 | TEST_MATRIX.md |
| 3原則 | Code / Param / Model Identity（ロードマップ §2） | params.cpp 共有、ミキサー/モータ曲線が SILS プラントと厳密逆 |

## 3. 計画当初にあって未完了のもの

| 機能 | 計画箇所 | 状態 | 備考 |
|------|---------|------|------|
| Tello API / UDP コマンド受信 | requirements §7（TelloAPI: Yes） | **コア実装済**（2026-06-11, ApiTask）: command/takeoff/land/emergency/stop/移動/回頭/クエリ＋Python SDK（tools/stampfly_py）＋ `sf takeoff`/`sf land`/`sf rc`/`sf battery` 等（PC から UDP 8889 で送る）。SILS api_flight で全鎖検証。**flip 実装**（2026-09-16、`FlightState::FLIP`、docs/plans/flip-maneuver-plan.md）: `flip <l/r/f/b>` + Python SDK `flip()`/`flip_left()` 等 | 残: `flip` の実機飛行検証、コントローラ FLIP ボタン（Phase 3）、Tello 互換の拡張コマンド（curve 等）|
| Data Stream の USB 経路 | requirements §7（UDP/USB 選択） | UDP のみ | WiFi 不要環境向けの変種 |
| 校正の NVS 永続化 | calibration.cpp に保存系あり | **意図的保留** | NVS commit のフラッシュ消去が 400Hz ループを >10ms 停止させる。CONFIG_SPI_FLASH_AUTO_SUSPEND 調査とセットで再開 |
| 前方 ToF | hardware_init（XSHUT 配線済み） | HAL あり・未ブリングアップ | 障害物検知用途 |
| 磁気ヨー融合の常用化 | ESKF に観測枠あり | `eskf.use_mag` 既定 off | 校正機能は §4 で整備済み。実機ログで磁気健全性を見て判断 |

## 4. 後から追加されたもの（実機・設計議論が駆動）

設計文書に無かったが、実機ベンチ・飛行・設計レビューが必要性を示した追加。**いずれも設計文書に反映済み**（要件・詳細設計の該当箇所を更新）。

| 追加 | きっかけ | commit（2026-06） |
|------|---------|------------------|
| **静止判定付き起動校正**（動き検出で蓄積破棄・やり直し＋窓内分散チェック） | 実機で「起動直後/墜落後に突然反転」— 運搬中の動きが校正値に混入していた（旧 vehicle の Phase 2 安定判定の移植漏れ） | 8cc1932 |
| **旧実績 PID ゲイン移植＋D-on-M 化** | 制御則の新旧比較で微分対象の差（誤差微分→測定値微分）と出力リミット差を発見・整合。実績ゲイン 1:1 移植 | 3985cf0 |
| **ジャイロバイアス偏差クランプ**（ノミナル±0.03 rad/s） | 設計議論:「無関係なセンサの異常がクロス共分散経由でレートループ用バイアスを乱す」→ PX4 流の被害有界化 | 942a1c9 |
| **地上モード変更＋ALT/POS 自動離陸**（仕様変更） | 「設置時のモード変更が最も安全なのにできないのは不自然」。制御器に鉛直フェーズ（Grounded=推力ゼロ/TakeoffClimb/Airborne）導入 | 4220de1 |
| **2チャネル LED UI**（本体=モード色、StampS3=システム状態） | 「3つの LED の使い分けができていない」— disarm 中のモード視認の要望 | b5bba36 |
| **地磁気校正の配線**（magcal＋起動時磁気参照捕捉＋未校正は融合から自動除外） | 「校正機能がない」— 移植済みだが未配線の MagCalibrator を発見し配線 | 9598dd7 |
| **INIT 停止の原因除去**（-O2 固定＋ESKF 疎構造化＋StateTask コア0） | 実機でコア1飽和→StateTask に処理が回ってこない。SILS では CPU 飽和を検出できない教訓 | b4f4800 |
| ARM の press-toggle 化 | 実機でボタン押下中のみ ARM される誤実装が発覚（コントローラの ARM はモーメンタリ） | — |
| 設計保留事項の確定（A1〜A6） | レビューで設計保留 → ユーザー決定: 自動着陸 verb / WiFi 両対応 / 相補フィルタ ToF / ReloadParams / 衝撃検出 400Hz | 5コミット |
| 運用安全の小品 | `param save` の armed 拒否（フラッシュ停止対策）／`reboot` の armed 拒否（モータ停止対策）／起動音の2秒遅延（esptool 窓回避）／ControlTask 通知ウォッチドッグ／`param reset` | — |
| Data Stream 品質3点 | 差分量（flow）は全サンプル配送・DRDY はデータと同一バースト読み・容量上限棄却の計数可視化 — いずれも実機ベンチが検出 | 7bd69db ほか |

## 5. vehicle_old にあって vehicle にないもの

### 未移植（将来の移植候補）

| 旧機能 | 内容 | 優先度メモ |
|--------|------|-----------|
| CLI コマンド群（約50） | 自律飛行（`takeoff`/`land`/`hover`/`jump`）、Tello 風相対移動（`up/down/forward/.../cw/ccw`）、クエリ（`battery?` 等）、`trim`/`gain` | Tello API（§3）と同根。教材価値が高い。Tello 風の飛行・移動・クエリは UDP 8889 の API が担う（この CLI（TCP 23）に飛行コマンドは無い） |
| flight_command サービス | 上記コマンドの実行系（自律コマンドキュー） | 同上 |
| USB バイナリログ取得 | 旧 `sf log capture`（USB 経由） | Data Stream USB 変種（§3）として実現予定 |
| レベル基準の活用 | 旧 level_calibrator 相当。新は level_offset と同じ量（窓平均の重力ベクトルの傾き）を校正窓の**水平チェック**に使う（機体 −Z から `CALIB_LEVEL_MAX_DEG`=5° 超なら窓を棄却してやり直し）。傾き補正としての適用（姿勢への加算）は未実装 | 傾いた机での校正精度に関わる |

### 意図的に廃止（設計判断）

| 旧機能 | 廃止理由 |
|--------|---------|
| 12Hz ジャイロノッチフィルタ | 旧 vehicle の実験で「無効が最良」と確定済み（振動はフィードバック励振であり、ノッチは位相を悪化させた） |
| 気圧の鉛直融合 | ToF-only 鉛直をユーザー方針として決定（ESKF 鉛直発散の解決時）。気圧センサは読んでおり、床基準の気圧高度 `baro_height`（床のゼロ + ToF から学習するオフセット）を観測専用で Data Stream に流す。ToF なし降下への融合は評価の結果採用しない（detailed_design.md §5） |
| グローバル変数群（globals.cpp） | Pub-Sub トピックへ全面置換（依存関係が絡み合う主因だった） |
| sf_svc_* の旧サービス構造 | 新アーキテクチャ（4階層＋R1〜R16）で再設計。機能は等価実装で置換（下表） |

### 等価機能で置換済み

| 旧 | 新 | 備考 |
|----|----|------|
| sf_svc_wifi_cli | TCP CLI（ポート23、esp_console 共有） | 同一コマンドが USB/TCP 両方で動く |
| StationaryDetector | StillnessConfig（校正の静止判定） | 閾値は旧実績値を踏襲（生バイアス向けに拡幅） |
| mag_calibration（旧 magcal） | `magcal` CLI＋MagTask 所有（R5 準拠） | アルゴリズムは旧コードをそのまま移植 |
| HOVER_THRUST_CORRECTION | hover_thrust = mg×1.12 | 旧の飛行実測補正を継承 |
| altitude/position_controller | PidController 内カスケード | 実績ゲイン（PI-v1）移植済み |
| LEDManager 優先度 | Notify 優先度オーバーレイ＋2チャネル | 低電圧>ペアリング>校正>状態 の優先順は踏襲 |

---

<a id="english"></a>

## 1. Overview

### About This Document

vehicle is a redesign of the legacy vehicle_old firmware (87 real flights) aimed at **clear component responsibilities, no tangled dependencies, and easy maintenance/evolution** — functionally compatible with vehicle_old and extended beyond it (promoted from vehicle to vehicle after POS_HOLD was validated on real hardware). This document organizes the development status from three angles: originally-planned features that are done (§2), originally-planned features not yet done (§3), features added later driven by hardware testing and design discussions (§4), and legacy-vehicle features absent from vehicle (§5), distinguishing not-yet-ported / deliberately-dropped / replaced-by-equivalent.

### Criteria

- "Originally planned" = written in the six design documents (requirements / architecture / detailed_design / coding_and_education / development_roadmap / hardware_init)
- "Done" = implemented AND verified by the SILS regression or on hardware
- Last updated 2026-07-05; update this document when features move.

## 2. Planned and Completed

| Area | Highlights | Verified |
|------|-----------|----------|
| Architecture | 4-layer access + rules R1–R16, Pub-Sub topics (~30), BSP (sf_board) with Critical/Optional/Recoverable boot classes, params.cpp SSOT + NVS + live reload, 17 tasks (IMU/Control 400 Hz) | Full code review + hardware |
| Sensors | BMI270 (SPI 1600 Hz, OSR4) / PMW3901 / BMM150 (25 Hz, DRDY-gated) / BMP280 / VL53L3CX / INA3221 — all at design rates (confirmed via Data Stream) | Hardware E2E |
| Show flight (track following) | upload, storage and check of a show file (`.sfshow`), automatic takeoff, following with velocity and acceleration feedforward, landing; lights and a common time of several craft not yet. [`show_flight.md`](show_flight.md) | Host tests + SILS (`show_*`, 2 scenarios); not on hardware |
| Estimation | 15-state ESKF (chi2 gates, active_mask P isolation, sparse predict), swappable IEstimator (ESKF/complementary), ToF-only vertical + ground anchoring + takeoff handoff | SILS G2 + hardware |
| Control | Swappable IController, cascade PID (ACRO/STAB/ALT/POS), B^-1 mixer in physical units + motor curve + live battery compensation | SILS 16 scenarios |
| Research SNN (estimator and controller) | A build-time choice. Not in the default build; `estimator.type` = 2 and `controller.type` = 1 can be selected only in a build with `CONFIG_SF_ENABLE_SNN=y` (weights are an untrained placeholder; enabling it uses about 31 KB of internal RAM). To enable: `idf.py menuconfig`, "StampFly Research Features", or add the line `CONFIG_SF_ENABLE_SNN=y` to `firmware/vehicle/sdkconfig` and then run `sf build vehicle`. In a build without it, a stored value that points to the SNN makes the firmware log one warning line and boot with ESKF / PID. SILS always enables it | Build (enabled and disabled), SILS (enabled; a crash is expected because it is untrained) |
| Horizontal position correction from UWB positioning (stage 1) and recording on the craft (stage 2) | Build option `CONFIG_SF_ENABLE_UWB` (default n) and `eskf.use_uwb` (default 0). Consumption path, room-frame alignment and position correction. The driver and UwbTask on the craft **only record**; the measured position is not passed to the estimator. `docs/plans/uwb-positioning.md` | Host tests and SILS (five `uwb_*` scenarios); not verified on hardware |
| POS_HOLD hardware validation | roadmap Phase 4 | **Validated on real hardware** (hold accuracy ±6-7cm, RMS 16mm) |
| State machine & safety | Full flight state machine, comm-loss/battery auto-landing (Landing verb, −0.3 m/s), impact DISARM, crash→re-fly readiness chain, pairing (anti-cross-talk, 30 craft/classroom) | SILS + hardware |
| Comms & logging | SSOT ControlPacket 14B, Telemetry UDP 50 Hz (receiver: `sf telemetry`, terminal or `--web` browser via UDP→SSE), **Data Stream 400 Hz wire-compatible with legacy** (`sf log wifi`/`viz` unmodified; the 1 Hz status packet v4 adds the ToF diagnostics, loop-timing counters, non-finite counters and log-path loss counters, and a separate text-log packet 0x51 carries the `ESP_LOG` lines of the vehicle during a capture; read with `sf log info`, `sf log info --text`; not yet verified on hardware), Blackbox on SPIFFS, CLI over USB + TCP:23, WiFi STA/AP dual | Hardware E2E |
| SILS | Real app_main/tasks/drivers run UNMODIFIED on the host (Code Identity), scenario DSL + expect gates G1–G4, Code/Param/Model Identity principles | 16/16 regression |

## 3. Planned, Not Yet Done

| Feature | Status |
|---------|--------|
| Tello API / UDP command receive | CORE DONE (ApiTask: command/takeoff/land/emergency/stop/moves/rotate/queries + Python SDK, SILS-verified end-to-end); extended Tello verbs + hardware flights remain |
| Data Stream over USB | UDP only today |
| Calibration NVS persistence | Deliberately deferred — NVS flash erase stalls the 400 Hz loop >10 ms; revisit with CONFIG_SPI_FLASH_AUTO_SUSPEND |
| Front ToF | HAL present, not brought up |
| Mag yaw fusion as default | `eskf.use_mag` off; calibration tooling now exists (§4) — decide after flight-log review |

## 4. Added Later (driven by hardware & design discussions)

All retrofitted into the design documents.

| Addition | Trigger | Commit (2026-06) |
|----------|---------|------------------|
| Stillness-gated boot calibration (+ window variance check) | Hardware flips right after boot/crash — carry motion disturbed the bias average (legacy Phase-2 stability gate had not been ported) | 8cc1932 |
| Legacy flight-proven PID gains + D-on-M | Control-law comparison found derivative-input and limit differences; gains ported 1:1 | 3985cf0 |
| Gyro-bias deviation clamp (nominal ± 0.03 rad/s) | Design discussion: any sensor anomaly reaches the rate-loop bias through cross-covariances — PX4-style bounded damage | 942a1c9 |
| Ground mode change + ALT/POS auto-takeoff (spec change) | "Changing modes while parked is the safest time"; controller vertical phases (Grounded = zero thrust / TakeoffClimb / Airborne) | 4220de1 |
| Dual LED channels (body = mode colour, StampS3 = system state) | Bench UX feedback | b5bba36 |
| Magnetometer calibration wiring (magcal + boot mag-ref capture + uncalibrated keep-out) | "No mag calibration" — found the ported-but-unwired MagCalibrator | 9598dd7 |
| INIT-stuck root fix (-O2 + sparse ESKF + StateTask on core 0) | Core-1 saturation left StateTask without CPU time on hardware; SILS cannot detect CPU saturation | b4f4800 |
| ARM press-toggle, A1–A6 decisions, param-save armed refusal, deferred boot chime, ControlTask watchdog, `param reset`, Data Stream delivery fixes (flow full-rate, DRDY-in-burst, capacity-drop accounting) | Various hardware findings | — |

## 5. In vehicle_old but Not in vehicle

### Not yet ported (candidates)

| Legacy feature | Note |
|----------------|------|
| ~50 CLI commands (autonomous `takeoff`/`land`/`hover`/`jump`, Tello-style moves, queries, `trim`/`gain`) | Same root as the Tello API item (§3); high educational value. Tello-style flight, moves and queries go through the UDP 8889 API (this TCP 23 CLI has no flight commands) |
| flight_command service (autonomous command queue) | Ditto |
| USB binary log capture (`sf log capture`) | To be realized as the USB Data Stream variant |
| Level-reference usage | The window tilt (same gravity-vector angle as level_offset) is used as a level check: a calibration window whose mean accel is more than `CALIB_LEVEL_MAX_DEG` (5 deg) from body -Z is rejected and restarted. Applying the offset as an attitude correction is not implemented |

### Deliberately dropped

| Legacy feature | Reason |
|----------------|--------|
| 12 Hz gyro notch filter | Legacy experiments concluded "off is best" (the oscillation was feedback excitation) |
| Baro vertical fusion | ToF-only vertical chosen by policy; the baro is read and a floor-relative `baro_height` (floor zero + offset learned from the ToF) is streamed, observation only; fusing it into the descent without a ToF was evaluated and not adopted (detailed_design.md §5) |
| Global variables (globals.cpp) | Fully replaced by Pub-Sub topics — the main source of tangled dependencies |
| Legacy sf_svc_* service structure | Re-architected (4 layers + R1–R16); functions replaced by equivalents below |

### Replaced by equivalents

| Legacy (vehicle_old) | vehicle |
|--------|-------------|
| sf_svc_wifi_cli | TCP CLI (port 23, shared esp_console registry) |
| StationaryDetector | StillnessConfig (calibration stillness gate, raw-bias-widened thresholds) |
| mag_calibration | `magcal` CLI + MagTask ownership (R5), same algorithm |
| HOVER_THRUST_CORRECTION | hover_thrust = mg × 1.12 (flight-measured, inherited) |
| altitude/position_controller | Cascades inside PidController (proven PI-v1 gains ported) |
| LEDManager priority | Notify priority overlay + dual channels (same precedence) |
