# ドキュメント目録 / Document Index

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. プロジェクトルート

| ファイル | 説明 |
|---------|------|
| [README.md](../README.md) | プロジェクト全体の紹介・クイックスタート |
| [PROJECT_PLAN.md](../PROJECT_PLAN.md) | プロジェクト全体の設計方針・計画 |
| [CLAUDE.md](../CLAUDE.md) | Claude Code 向けプロジェクト設定 |

## 2. ユーザー向けドキュメント (`docs/`)

### 入門・セットアップ

| ファイル | 説明 |
|---------|------|
| [next_step.md](next_step.md) | 次のステップ（シミュレータの使い方・飛行方法・sf CLI・開発者向け機能） |
| [overview.md](overview.md) | プロジェクト全体の俯瞰図 |
| [setup/README.md](setup/README.md) | セットアップガイド（概要） |
| [setup/macos.md](setup/macos.md) | macOS セットアップ手順 |
| [setup/linux.md](setup/linux.md) | Linux (Ubuntu/Debian) セットアップ手順 |
| [setup/windows.md](setup/windows.md) | Windows セットアップ手順（コマンドプロンプト。WSL は不要） |
| [guides/first-flight.md](guides/first-flight.md) | はじめて飛ばす（ビルドして書き込み、位置保持で飛ぶまで） |

### sf CLI コマンドリファレンス

| ファイル | 説明 |
|---------|------|
| [commands/README.md](commands/README.md) | コマンド一覧・クイックリファレンス |
| [commands/sf-version.md](commands/sf-version.md) | `sf version` - バージョン情報 |
| [commands/sf-doctor.md](commands/sf-doctor.md) | `sf doctor` - 環境診断 |
| [commands/sf-setup.md](commands/sf-setup.md) | `sf setup` - 依存パッケージインストール |
| [commands/sf-build.md](commands/sf-build.md) | `sf build` - ファームウェアビルド |
| [commands/sf-flash.md](commands/sf-flash.md) | `sf flash` - ファームウェア書き込み |
| [commands/sf-devices.md](commands/sf-devices.md) | `sf devices` - 機体と送信機の見分け |
| [commands/sf-monitor.md](commands/sf-monitor.md) | `sf monitor` - シリアルモニタ |
| [commands/sf-dashboard.md](commands/sf-dashboard.md) | `sf dashboard` - 開発を 1 つの画面で行う |
| [commands/sf-hub.md](commands/sf-hub.md) | `sf hub` - USB ハブのポート電源制御 |
| [commands/sf-log.md](commands/sf-log.md) | `sf log` - ログキャプチャ・解析 |
| [commands/sf-sim.md](commands/sf-sim.md) | `sf sim` - シミュレータ |
| [commands/sf-cal.md](commands/sf-cal.md) | `sf cal` - センサキャリブレーション |
| [commands/sf-blocks.md](commands/sf-blocks.md) | `sf blocks` - ブロックプログラミング（Blockly、外側「ブロック」の入口） |
| [commands/sf-app.md](commands/sf-app.md) | `sf app` - 自分のプログラムを作る、PC で飛ばす、書き込む |
| [commands/sf-lesson.md](commands/sf-lesson.md) | `sf lesson` - 講習のレッスンの切り替え |
| [commands/sf-competition.md](commands/sf-competition.md) | `sf competition` - 競技会の計測 |
| [commands/sf-rc.md](commands/sf-rc.md) | `sf rc` - PC からの連続操縦 |
| [commands/flight-commands.md](commands/flight-commands.md) | `sf takeoff`・`sf land` などの飛行コマンド |
| [commands/query-commands.md](commands/query-commands.md) | `sf battery` などの照会コマンド |
| [commands/sf-sysid.md](commands/sf-sysid.md) | `sf sysid` - システム同定とゲイン計算 |
| [commands/sf-flasher.md](commands/sf-flasher.md) | `sf flasher` - デスクトップの書き込みアプリの導入 |
| [commands/sf-upgrade.md](commands/sf-upgrade.md) | `sf upgrade` - 最新版への更新 |
| [commands/sf-docs.md](commands/sf-docs.md) | `sf docs` - 文書サイトを手元で表示 |

### アーキテクチャ・設計

| ファイル | 説明 |
|---------|------|
| [architecture/control-system.md](architecture/control-system.md) | 制御系設計 |
| [architecture/control-allocation-migration.md](architecture/control-allocation-migration.md) | 制御配分マイグレーション |
| [architecture/coordinate-systems.md](architecture/coordinate-systems.md) | 座標系の定義 |
| [architecture/stampfly-parameters.md](architecture/stampfly-parameters.md) | 物理パラメータリファレンス |
| [hardware/specifications.md](hardware/specifications.md) | 仕様の一覧（機体・センサ・機体ソフトウェア・送信機・開発ツール） |
| [hardware/schematics/README.md](hardware/schematics/README.md) | 回路図（主基板・P3 に付く小基板・オプティカルフロー基板）の一覧と取り込みの記録 |
| [hardware/mcu-memory.md](hardware/mcu-memory.md) | マイコンモジュール（M5StampS3）のメモリの仕様と、今のファームウェアでの使われ方 |
| [hardware/tof-vl53l3cx.md](hardware/tof-vl53l3cx.md) | ToF センサ VL53L3CX の実機の測定記録（1 回の読み出し時間の内訳、測距の上限） |
| [architecture/genesis-integration.md](architecture/genesis-integration.md) | Genesis シミュレータ統合 |
| [architecture/simulation-policy.md](architecture/simulation-policy.md) | シミュレーション方針の正 — 3層構造・モデル一致の合否判定・SILSプラント改修の残作業 |

### ガイド・リファレンス (`guides/`)

| ファイル | 説明 |
|---------|------|
| [guides/safety.md](guides/safety.md) | 安全ガイド |
| [guides/upgrading.md](guides/upgrading.md) | アップグレードガイド（`sf upgrade`） |
| [guides/gui-installer.md](guides/gui-installer.md) | GUI インストーラガイド（StampFly Setup。試験中） |
| [guides/controller.md](guides/controller.md) | 送信機（コントローラ）操作ガイド |
| [guides/troubleshooting.md](guides/troubleshooting.md) | トラブルシューティング |
| [guides/glossary.md](guides/glossary.md) | 用語集 |
| [guides/tools.md](guides/tools.md) | 開発ツール使用ガイド |
| [guides/flight-log-viz.md](guides/flight-log-viz.md) | フライトログ可視化チュートリアル |
| [guides/block_programming.md](guides/block_programming.md) | ブロックプログラミングガイド（`sf blocks`）|
| [guides/custom_program.md](guides/custom_program.md) | 独自プログラム開発入門（`sf app`、L1 Topic API） |
| [guides/usb-hub-power-cycle.md](guides/usb-hub-power-cycle.md) | USB ハブの電源切り入れで StampS3 を抜き差しなしで書き込み・起動（StarTech HB31C3A1CPD3 + uhubctl、macOS で検証） |
| [setup/wifi-sta.md](setup/wifi-sta.md) | WiFi STA モードセットアップ |
| [architecture/tello-api-reference.md](architecture/tello-api-reference.md) | Tello 互換 API リファレンス |
| [architecture/udp-telemetry-design.md](architecture/udp-telemetry-design.md) | UDP テレメトリの設計記録 |
| [reference/flight-log-format.md](reference/flight-log-format.md) | フライトログの形式（仕様から自動生成） |

### 開発ガイドライン

| ファイル | 説明 |
|---------|------|
| [README.md](README.md) | docs/ ディレクトリガイド |
| [contributing/style-guide.md](contributing/style-guide.md) | ドキュメント記述スタイル規約 |
| [contributing/terminology.md](contributing/terminology.md) | 用語・言い換え辞書（言葉遣いのローカルの基準文書） |
| [contributing/commit-guidelines.md](contributing/commit-guidelines.md) | コミットメッセージ規約 |
| [contributing/adding-sf-commands.md](contributing/adding-sf-commands.md) | コマンド追加ガイド |
| [contributing/adding-firmware-commands.md](contributing/adding-firmware-commands.md) | CLI コマンド追加ガイド |
| [contributing/scaffolding-tool.md](contributing/scaffolding-tool.md) | スキャフォールディングツール |
| [contributing/claude-code-practices.md](contributing/claude-code-practices.md) | Claude Code 活用ノウハウ |
| [contributing/versioning.md](contributing/versioning.md) | バージョニング規約 |
| [contributing/release-workflow.md](contributing/release-workflow.md) | 更新からリリースまでの手順 |

### 教育資料

| ファイル | 説明 |
|---------|------|
| [events/README.md](events/README.md) | 講習・イベントの資料の入口 |
| [slides.md](slides.md) | スライド PDF の一覧 |
| [events/stampfly_workshop/workshop_guide.md](events/stampfly_workshop/workshop_guide.md) | ワークショップガイド |
| [events/stampfly_workshop/workshop_schedule.md](events/stampfly_workshop/workshop_schedule.md) | ワークショップスケジュール |
| [events/stampfly_workshop/competition_rules.md](events/stampfly_workshop/competition_rules.md) | 競技ルール |
| [events/_shared/README.md](events/_shared/README.md) | スライド資料ガイド |
| [events/sci_tutorial_2026/README.md](events/sci_tutorial_2026/README.md) | SCI/SICE チュートリアル講座 2026: 概要・事前準備・資料索引 |
| [events/sci_tutorial_2026/handson_guide.md](events/sci_tutorial_2026/handson_guide.md) | チュートリアル復習手順ガイド（セッション別） |
| [events/sci_tutorial_2026/cheatsheet.md](events/sci_tutorial_2026/cheatsheet.md) | sf CLI・ws:: API 早見表 |

### 開発計画 (`plans/`)

| ファイル | 説明 |
|---------|------|
| [plans/education-outreach-strategy.md](plans/education-outreach-strategy.md) | 教育普及戦略（階層別展開・3 Horizons） |
| [plans/flip-maneuver-plan.md](plans/flip-maneuver-plan.md) | 宙返り（フリップ）の実装計画 |
| [plans/tof-slam.md](plans/tof-slam.md) | 前方・下面 ToF による SLAM の計画 |
| [plans/propulsion-model-v2.md](plans/propulsion-model-v2.md) | 推進系モデル刷新の計画 |
| [plans/sf-app-sils-plan.md](plans/sf-app-sils-plan.md) | `sf app` 自作プロジェクトの SILS 対応計画（現状のギャップと Phase 0〜4） |
| [plans/user-programming-entry-review.md](plans/user-programming-entry-review.md) | 「独自コードの入口」見直しの起点 — 過去の検討の復元・現状の棚卸し・矛盾・問い（提案なし） |
| [plans/university-course-plan.md](plans/university-course-plan.md) | 大学講義用教材の作る予定（教材本体は 2026-09-13 に削除） |
| [plans/repository-cleanup-candidates.md](plans/repository-cleanup-candidates.md) | 整理対象の候補 — 重複・位置づけ未定・陳腐化・記録の扱い・実施状況（2026-09-13 に vehicle_old 等を削除） |
| [plans/ros2-integration.md](plans/ros2-integration.md) | ROS2 統合計画 |
| [plans/dedicated-environment-plan.md](plans/dedicated-environment-plan.md) | 専用 Python + 専用 ESP-IDF 環境への移行計画 |
| [plans/flight-log-format-plan.md](plans/flight-log-format-plan.md) | 標準フライトログ形式（一式 zip）の統一計画 |
| [plans/gui-installer-plan.md](plans/gui-installer-plan.md) | GUI インストーラ（StampFly Setup）実装計画 |
| [plans/pairing-methods-plan.md](plans/pairing-methods-plan.md) | 講習会でのペアリング取り違え対策（方式比較） |
| [plans/powerhub-beacon-station-plan.md](plans/powerhub-beacon-station-plan.md) | PowerHub を TDMA ビーコン専用局にする計画 |
| [plans/uwb-positioning.md](plans/uwb-positioning.md) | UWB 測位による水平位置の補正の計画（段階 1 = 取り込みの経路と SILS、段階 2 = 実機のドライバと記録のコードまで実装済み） |

## 3. ファームウェアドキュメント

### Vehicle（機体）

| ファイル | 説明 |
|---------|------|
| [firmware/vehicle/README.md](../firmware/vehicle/README.md) | 機体ファームウェア全体ガイド |

### Vehicle 設計文書 (`firmware/vehicle/docs/`)

現行ファームウェアの設計文書一式。中核となる6文書：

| ファイル | 説明 |
|---------|------|
| [firmware/vehicle/docs/requirements.md](../firmware/vehicle/docs/requirements.md) | 要件定義書 |
| [firmware/vehicle/docs/architecture.md](../firmware/vehicle/docs/architecture.md) | アーキテクチャ設計書（4階層アクセス・横断ルール R1〜R16・BSP 層） |
| [firmware/vehicle/docs/detailed_design.md](../firmware/vehicle/docs/detailed_design.md) | 詳細設計書 |
| [firmware/vehicle/docs/coding_and_education.md](../firmware/vehicle/docs/coding_and_education.md) | コーディング方針・教育計画 |
| [firmware/vehicle/docs/development_roadmap.md](../firmware/vehicle/docs/development_roadmap.md) | 開発ロードマップ・SILS→実機ワークフロー |
| [firmware/vehicle/docs/hardware_init.md](../firmware/vehicle/docs/hardware_init.md) | ハードウェア初期化設計（BSP・起動シーケンス） |
| [firmware/vehicle/docs/hardware_checkout.md](../firmware/vehicle/docs/hardware_checkout.md) | 実機確認手順（プロペラなしの机上から低空飛行までの段階別手順と結果表） |

上記6文書に加え、`firmware/vehicle/docs/` にはフライト調査・不具合診断ノート（`poshold_journey.md`、`feature_status.md`、`operation_manual.md`、`topic_reference.md`、`control_theory_overview.md`、`yaw_axis_model.md` 等、計約28ファイル）が格納されている。

### Vehicle コンポーネントドキュメント

| ファイル | 説明 |
|---------|------|
| [firmware/vehicle/components/sf_hal_bmi270/README.md](../firmware/vehicle/components/sf_hal_bmi270/README.md) | BMI270 IMU ドライバ |
| [firmware/vehicle/components/sf_hal_bmi270/docs/API.md](../firmware/vehicle/components/sf_hal_bmi270/docs/API.md) | BMI270 API リファレンス |
| [firmware/vehicle/components/sf_hal_bmi270/docs/bmi270_doc_ja.md](../firmware/vehicle/components/sf_hal_bmi270/docs/bmi270_doc_ja.md) | BMI270 日本語ドキュメント |
| [firmware/vehicle/components/sf_hal_bmi270/docs/esp_idf_bmi270_spi_guide.md](../firmware/vehicle/components/sf_hal_bmi270/docs/esp_idf_bmi270_spi_guide.md) | ESP-IDF BMI270 SPI ガイド |
| [firmware/vehicle/components/sf_hal_bmi270/docs/M5StamFly_spec_ja.md](../firmware/vehicle/components/sf_hal_bmi270/docs/M5StamFly_spec_ja.md) | M5StampFly ハードウェア仕様 |
| [firmware/vehicle/components/sf_hal_pmw3901/README.md](../firmware/vehicle/components/sf_hal_pmw3901/README.md) | PMW3901 オプティカルフロードライバ |
| [firmware/vehicle/components/sf_hal_pmw3901/docs/how_to_use_pwm3901.md](../firmware/vehicle/components/sf_hal_pmw3901/docs/how_to_use_pwm3901.md) | PMW3901 使用方法 |
| [firmware/vehicle/components/sf_hal_pmw3901/docs/PMW3901_IMPLEMENTATION_REFERENCE.md](../firmware/vehicle/components/sf_hal_pmw3901/docs/PMW3901_IMPLEMENTATION_REFERENCE.md) | PMW3901 実装リファレンス |
| [firmware/vehicle/components/sf_hal_pmw3901/docs/STAMPFLY_HARDWARE_SPEC.md](../firmware/vehicle/components/sf_hal_pmw3901/docs/STAMPFLY_HARDWARE_SPEC.md) | StampFly ハードウェア仕様 |
| [firmware/vehicle/components/sf_hal_vl53l3cx/README.md](../firmware/vehicle/components/sf_hal_vl53l3cx/README.md) | VL53L3CX ToF ドライバ |
| [firmware/vehicle/components/sf_hal_vl53l3cx/docs/API.md](../firmware/vehicle/components/sf_hal_vl53l3cx/docs/API.md) | VL53L3CX API リファレンス |
| [firmware/vehicle/components/sf_hal_vl53l3cx/docs/VL53L3CX_driver_doc.md](../firmware/vehicle/components/sf_hal_vl53l3cx/docs/VL53L3CX_driver_doc.md) | VL53L3CX ドライバドキュメント |
| [firmware/vehicle/components/sf_hal_vl53l3cx/docs/i2c_master_api_analysis.md](../firmware/vehicle/components/sf_hal_vl53l3cx/docs/i2c_master_api_analysis.md) | I2C マスタ API 分析 |

### Vehicle サンプルプロジェクト

| ディレクトリ | 説明 |
|-------------|------|
| [firmware/vehicle/components/sf_hal_bmi270/examples/](../firmware/vehicle/components/sf_hal_bmi270/examples/) | BMI270 使用例（polling, interrupt, FIFO, 開発ステージ） |
| [firmware/vehicle/components/sf_hal_vl53l3cx/examples/](../firmware/vehicle/components/sf_hal_vl53l3cx/examples/) | VL53L3CX 使用例（polling, interrupt, 開発ステージ） |

### Vehicle Old（レガシー機体ファームウェア、削除済み）

POS_HOLD 位置制御の実機検証を機に `firmware/vehicle_new` が `firmware/vehicle` へ昇格し、旧世代ファームウェア（旧 `sf_hal_*`/`sf_algo_*`/`sf_svc_*` 階層命名構成、実機87フライトの実績）は `firmware/vehicle_old` として凍結されていたが、2026-09-13 に削除した（タグ `archive/2026-09-13`）。詳細は `PROJECT_PLAN.md` §4 を参照。

### Controller（コントローラ）

| ファイル | 説明 |
|---------|------|
| [firmware/controller/README.md](../firmware/controller/README.md) | コントローラファームウェア全体ガイド |
| [architecture/tdma-usage.md](architecture/tdma-usage.md) | TDMA 通信詳細ガイド |

### Common（共有コード）

| ファイル | 説明 |
|---------|------|
| [firmware/common/README.md](../firmware/common/README.md) | 共有コード（ESP-NOW の通信プロトコル。機体と送信機が使う） |

### Workshop（ワークショップ教材）

| ファイル | 説明 |
|---------|------|
| [firmware/workshop/README.md](../firmware/workshop/README.md) | ワークショップ教材の概要 |
| [firmware/workshop/lessons/lesson_00_setup/](../firmware/workshop/lessons/lesson_00_setup/README.md) | Lesson 0: セットアップ |
| [firmware/workshop/lessons/lesson_01_motor/](../firmware/workshop/lessons/lesson_01_motor/README.md) | Lesson 1: モーター制御 |
| [firmware/workshop/lessons/lesson_02_controller/](../firmware/workshop/lessons/lesson_02_controller/README.md) | Lesson 2: コントローラ |
| [firmware/workshop/lessons/lesson_03_led/](../firmware/workshop/lessons/lesson_03_led/README.md) | Lesson 3: LED 制御 |
| [firmware/workshop/lessons/lesson_04_imu/](../firmware/workshop/lessons/lesson_04_imu/README.md) | Lesson 4: IMU |
| [firmware/workshop/lessons/lesson_05_p_control/](../firmware/workshop/lessons/lesson_05_p_control/README.md) | Lesson 5: P 制御 |
| [firmware/workshop/lessons/lesson_06_modeling/](../firmware/workshop/lessons/lesson_06_modeling/README.md) | Lesson 6: モデリング |
| [firmware/workshop/lessons/lesson_07_sysid/](../firmware/workshop/lessons/lesson_07_sysid/README.md) | Lesson 7: システム同定 |
| [firmware/workshop/lessons/lesson_08_pid/](../firmware/workshop/lessons/lesson_08_pid/README.md) | Lesson 8: PID 制御 |
| [firmware/workshop/lessons/lesson_09_estimation/](../firmware/workshop/lessons/lesson_09_estimation/README.md) | Lesson 9: 状態推定 |
| [firmware/workshop/lessons/lesson_10_api_overview/](../firmware/workshop/lessons/lesson_10_api_overview/README.md) | Lesson 10: API 概要 |
| [firmware/workshop/lessons/lesson_12_python_sdk/](../firmware/workshop/lessons/lesson_12_python_sdk/README.md) | Lesson 12: Python SDK |
| [firmware/workshop/lessons/lesson_13_competition/](../firmware/workshop/lessons/lesson_13_competition/README.md) | Lesson 13: 競技 |

## 4. その他のディレクトリ

| ファイル | 説明 |
|---------|------|
| [protocol/README.md](../protocol/README.md) | 通信プロトコル仕様 |
| [control/README.md](../control/README.md) | 制御設計資産 |
| [control/design/loop_shaping_tool/README.md](../control/design/loop_shaping_tool/README.md) | ループシェイピングツール |
| [analysis/README.md](../analysis/README.md) | 実験データ解析 |
| [analysis/datasets/README.md](../analysis/datasets/README.md) | データセット |
| [analysis/scripts/README.md](../analysis/scripts/README.md) | 解析スクリプト |
| [tools/README.md](../tools/README.md) | 補助ツール |
| [tools/calibration/README.md](../tools/calibration/README.md) | キャリブレーションツール |
| [tools/log_analyzer/README.md](../tools/log_analyzer/README.md) | ログ解析ツール |
| [simulator/README.md](../simulator/README.md) | シミュレータ概要 |
| [simulator/genesis/README.md](../simulator/genesis/README.md) | Genesis シミュレータ |
| [simulator/genesis/docs/urdf_mesh_normals.md](../simulator/genesis/docs/urdf_mesh_normals.md) | URDF メッシュ法線ガイド |
| [simulator/sandbox/README.md](../simulator/sandbox/README.md) | サンドボックス |

---

<a id="english"></a>

# Document Index

## 1. Project Root

| File | Description |
|------|-------------|
| [README.md](../README.md) | Project introduction and quick start |
| [PROJECT_PLAN.md](../PROJECT_PLAN.md) | Overall project design policy and plan |
| [CLAUDE.md](../CLAUDE.md) | Claude Code project configuration |

## 2. User Documentation (`docs/`)

### Getting Started & Setup

| File | Description |
|------|-------------|
| [next_step.md](next_step.md) | Next steps (using the simulator, how to fly, sf CLI, developer features) |
| [overview.md](overview.md) | Project overview |
| [setup/README.md](setup/README.md) | Setup guide (overview) |
| [setup/macos.md](setup/macos.md) | macOS setup instructions |
| [setup/linux.md](setup/linux.md) | Linux (Ubuntu/Debian) setup instructions |
| [setup/windows.md](setup/windows.md) | Windows setup (Command Prompt; WSL is not required) |
| [guides/first-flight.md](guides/first-flight.md#english) | First Flight (build, flash and fly in position hold) |

### sf CLI Command Reference

| File | Description |
|------|-------------|
| [commands/README.md](commands/README.md) | Command list and quick reference |
| [commands/sf-version.md](commands/sf-version.md) | `sf version` - Version info |
| [commands/sf-doctor.md](commands/sf-doctor.md) | `sf doctor` - Environment diagnostics |
| [commands/sf-setup.md](commands/sf-setup.md) | `sf setup` - Install dependencies |
| [commands/sf-build.md](commands/sf-build.md) | `sf build` - Build firmware |
| [commands/sf-flash.md](commands/sf-flash.md) | `sf flash` - Flash firmware |
| [commands/sf-devices.md](commands/sf-devices.md) | `sf devices` - tell the vehicle and the controller apart |
| [commands/sf-monitor.md](commands/sf-monitor.md) | `sf monitor` - Serial monitor |
| [commands/sf-dashboard.md](commands/sf-dashboard.md) | `sf dashboard` - develop on one page |
| [commands/sf-hub.md](commands/sf-hub.md) | `sf hub` - USB hub port power control |
| [commands/sf-log.md](commands/sf-log.md) | `sf log` - Log capture and analysis |
| [commands/sf-sim.md](commands/sf-sim.md) | `sf sim` - Simulator |
| [commands/sf-cal.md](commands/sf-cal.md) | `sf cal` - Sensor calibration |
| [commands/sf-blocks.md](commands/sf-blocks.md) | `sf blocks` - Block programming (Blockly, the outermost "blocks" entry) |
| [commands/sf-app.md](commands/sf-app.md) | `sf app` - create, fly in the PC and flash your own program |
| [commands/sf-lesson.md](commands/sf-lesson.md) | `sf lesson` - switch workshop lessons |
| [commands/sf-competition.md](commands/sf-competition.md) | `sf competition` - competition measurement |
| [commands/sf-rc.md](commands/sf-rc.md) | `sf rc` - continuous control from the PC |
| [commands/flight-commands.md](commands/flight-commands.md) | Flight commands such as `sf takeoff` and `sf land` |
| [commands/query-commands.md](commands/query-commands.md) | Query commands such as `sf battery` |
| [commands/sf-sysid.md](commands/sf-sysid.md) | `sf sysid` - system identification and gain calculation |
| [commands/sf-flasher.md](commands/sf-flasher.md) | `sf flasher` - install the desktop flashing app |
| [commands/sf-upgrade.md](commands/sf-upgrade.md) | `sf upgrade` - update to the latest version |
| [commands/sf-docs.md](commands/sf-docs.md) | `sf docs` - view the documentation site locally |

### Architecture & Design

| File | Description |
|------|-------------|
| [architecture/control-system.md](architecture/control-system.md) | Control system design |
| [architecture/control-allocation-migration.md](architecture/control-allocation-migration.md) | Control allocation migration |
| [architecture/coordinate-systems.md](architecture/coordinate-systems.md) | Coordinate system definitions |
| [architecture/stampfly-parameters.md](architecture/stampfly-parameters.md) | Physical parameters reference |
| [hardware/specifications.md](hardware/specifications.md#english) | Specifications (vehicle, sensors, vehicle software, transmitter, development tools) |
| [hardware/schematics/README.md](hardware/schematics/README.md) | Schematics (main board, the small board on P3, optical-flow board): list and import record |
| [hardware/mcu-memory.md](hardware/mcu-memory.md) | Memory specification of the microcontroller module (M5StampS3) and how the current firmware uses it |
| [hardware/tof-vl53l3cx.md](hardware/tof-vl53l3cx.md) | Measurement record of the ToF sensor VL53L3CX on the vehicle (time split of one read, ranging limit) |
| [architecture/genesis-integration.md](architecture/genesis-integration.md) | Genesis simulator integration |
| [architecture/simulation-policy.md](architecture/simulation-policy.md) | Authoritative simulation policy — three-layer structure, model-identity gate, SILS plant retrofit backlog |

### Guides & Reference (`guides/`)

| File | Description |
|------|-------------|
| [guides/safety.md](guides/safety.md) | Safety guide |
| [guides/upgrading.md](guides/upgrading.md) | Upgrading guide (`sf upgrade`) |
| [guides/gui-installer.md](guides/gui-installer.md) | GUI installer guide (StampFly Setup; under test) |
| [guides/controller.md](guides/controller.md) | Controller (transmitter) operation guide |
| [guides/troubleshooting.md](guides/troubleshooting.md) | Troubleshooting |
| [guides/glossary.md](guides/glossary.md) | Glossary |
| [guides/tools.md](guides/tools.md) | Development tools guide |
| [guides/flight-log-viz.md](guides/flight-log-viz.md) | Flight log visualization tutorial |
| [guides/block_programming.md](guides/block_programming.md) | Block programming guide (`sf blocks`) |
| [guides/custom_program.md](guides/custom_program.md) | Custom program development guide (`sf app`, L1 Topic API) |
| [guides/usb-hub-power-cycle.md](guides/usb-hub-power-cycle.md) | Flashing and booting a StampS3 without unplugging, by power-cycling a USB hub port (StarTech HB31C3A1CPD3 + uhubctl, verified on macOS) |
| [setup/wifi-sta.md](setup/wifi-sta.md) | WiFi STA mode setup |
| [architecture/tello-api-reference.md](architecture/tello-api-reference.md) | Tello-compatible API reference |
| [architecture/udp-telemetry-design.md](architecture/udp-telemetry-design.md) | Design record of the UDP telemetry |
| [reference/flight-log-format.md](reference/flight-log-format.md) | Flight log format (generated from the specification) |

### Development Guidelines

| File | Description |
|------|-------------|
| [README.md](README.md) | docs/ directory guide |
| [contributing/style-guide.md](contributing/style-guide.md) | Document writing style guide |
| [contributing/terminology.md](contributing/terminology.md) | Terminology and phrasing dictionary (local source of truth for word choice) |
| [contributing/commit-guidelines.md](contributing/commit-guidelines.md) | Commit message guidelines |
| [contributing/adding-sf-commands.md](contributing/adding-sf-commands.md) | Adding commands guide |
| [contributing/adding-firmware-commands.md](contributing/adding-firmware-commands.md) | Adding CLI commands guide |
| [contributing/scaffolding-tool.md](contributing/scaffolding-tool.md) | Scaffolding tool |
| [contributing/claude-code-practices.md](contributing/claude-code-practices.md) | Claude Code Best Practices |
| [contributing/versioning.md](contributing/versioning.md) | Versioning policy |
| [contributing/release-workflow.md](contributing/release-workflow.md) | From an update to a release |

### Educational Materials

| File | Description |
|------|-------------|
| [events/README.md](events/README.md) | Entry to course and event material |
| [slides.md](slides.md) | List of slide PDFs |
| [events/stampfly_workshop/workshop_guide.md](events/stampfly_workshop/workshop_guide.md) | Workshop guide |
| [events/stampfly_workshop/workshop_schedule.md](events/stampfly_workshop/workshop_schedule.md) | Workshop schedule |
| [events/stampfly_workshop/competition_rules.md](events/stampfly_workshop/competition_rules.md) | Competition rules |
| [events/_shared/README.md](events/_shared/README.md) | Slide materials guide |

### Development Plans (`plans/`)

| File | Description |
|------|-------------|
| [plans/education-outreach-strategy.md](plans/education-outreach-strategy.md) | Education outreach strategy (per-tier rollout, 3 horizons) |
| [plans/flip-maneuver-plan.md](plans/flip-maneuver-plan.md) | Flip manoeuvre plan |
| [plans/tof-slam.md](plans/tof-slam.md) | Plan: SLAM with the front and bottom ToF |
| [plans/propulsion-model-v2.md](plans/propulsion-model-v2.md) | Propulsion model renewal plan |
| [plans/sf-app-sils-plan.md](plans/sf-app-sils-plan.md) | Plan to run `sf app` projects in SILS (current gaps, Phases 0–4) |
| [plans/user-programming-entry-review.md](plans/user-programming-entry-review.md) | Starting point for rethinking the "write your own code" entry — history, current state, contradictions, open questions (no proposals) |
| [plans/university-course-plan.md](plans/university-course-plan.md) | University course plan (materials removed 2026-09-13; plan kept) |
| [plans/repository-cleanup-candidates.md](plans/repository-cleanup-candidates.md) | Cleanup candidates — duplicates, unplaced items, stale docs, records, and their status (vehicle_old etc. removed 2026-09-13) |
| [plans/ros2-integration.md](plans/ros2-integration.md) | ROS2 integration plan |
| [plans/dedicated-environment-plan.md](plans/dedicated-environment-plan.md) | Plan to migrate to a dedicated Python + ESP-IDF environment |
| [plans/flight-log-format-plan.md](plans/flight-log-format-plan.md) | Plan to unify the standard flight-log format (zip bundle) |
| [plans/gui-installer-plan.md](plans/gui-installer-plan.md) | GUI installer (StampFly Setup) implementation plan |
| [plans/pairing-methods-plan.md](plans/pairing-methods-plan.md) | Countermeasures for classroom pairing mix-ups (method comparison) |
| [plans/powerhub-beacon-station-plan.md](plans/powerhub-beacon-station-plan.md) | Plan to turn M5Stack PowerHub into a TDMA beacon station |
| [plans/uwb-positioning.md](plans/uwb-positioning.md) | Plan for the horizontal position correction from UWB positioning (implemented: stage 1, estimator path and SILS; stage 2, driver and recording code) |

## 3. Firmware Documentation

### Vehicle

| File | Description |
|------|-------------|
| [firmware/vehicle/README.md](../firmware/vehicle/README.md) | Vehicle firmware complete guide |

### Vehicle Design Documents (`firmware/vehicle/docs/`)

Full design document set for the current firmware. The six canonical documents:

| File | Description |
|------|-------------|
| [firmware/vehicle/docs/requirements.md](../firmware/vehicle/docs/requirements.md) | Requirements definition |
| [firmware/vehicle/docs/architecture.md](../firmware/vehicle/docs/architecture.md) | Architecture design (4-layer access, cross-cutting rules R1-R16, BSP layer) |
| [firmware/vehicle/docs/detailed_design.md](../firmware/vehicle/docs/detailed_design.md) | Detailed design |
| [firmware/vehicle/docs/coding_and_education.md](../firmware/vehicle/docs/coding_and_education.md) | Coding policy and education plan |
| [firmware/vehicle/docs/development_roadmap.md](../firmware/vehicle/docs/development_roadmap.md) | Development roadmap and SILS-to-real-hardware workflow |
| [firmware/vehicle/docs/hardware_init.md](../firmware/vehicle/docs/hardware_init.md) | Hardware initialization design (BSP, boot sequence) |
| [firmware/vehicle/docs/hardware_checkout.md](../firmware/vehicle/docs/hardware_checkout.md) | Hardware checkout procedure (staged, from the propeller-free bench to low flight, with a results sheet) |

Beyond these six, `firmware/vehicle/docs/` also holds flight-investigation and debugging notes (`poshold_journey.md`, `feature_status.md`, `operation_manual.md`, `topic_reference.md`, `control_theory_overview.md`, `yaw_axis_model.md`, etc. — about 28 files total).

### Vehicle Component Documentation

| File | Description |
|------|-------------|
| [firmware/vehicle/components/sf_hal_bmi270/README.md](../firmware/vehicle/components/sf_hal_bmi270/README.md) | BMI270 IMU driver |
| [firmware/vehicle/components/sf_hal_bmi270/docs/API.md](../firmware/vehicle/components/sf_hal_bmi270/docs/API.md) | BMI270 API reference |
| [firmware/vehicle/components/sf_hal_pmw3901/README.md](../firmware/vehicle/components/sf_hal_pmw3901/README.md) | PMW3901 optical flow driver |
| [firmware/vehicle/components/sf_hal_vl53l3cx/README.md](../firmware/vehicle/components/sf_hal_vl53l3cx/README.md) | VL53L3CX ToF driver |
| [firmware/vehicle/components/sf_hal_vl53l3cx/docs/API.md](../firmware/vehicle/components/sf_hal_vl53l3cx/docs/API.md) | VL53L3CX API reference |

### Vehicle Examples

| Directory | Description |
|-----------|-------------|
| [firmware/vehicle/components/sf_hal_bmi270/examples/](../firmware/vehicle/components/sf_hal_bmi270/examples/) | BMI270 examples (polling, interrupt, FIFO, dev stages) |
| [firmware/vehicle/components/sf_hal_vl53l3cx/examples/](../firmware/vehicle/components/sf_hal_vl53l3cx/examples/) | VL53L3CX examples (polling, interrupt, dev stages) |

### Vehicle Old (Legacy Vehicle Firmware, removed)

After POS_HOLD position control was validated on real hardware, `firmware/vehicle_new` was promoted to `firmware/vehicle`, and the previous-generation firmware (the old `sf_hal_*`/`sf_algo_*`/`sf_svc_*` layered naming convention, 87 real flights) was frozen as `firmware/vehicle_old` -- it was removed on 2026-09-13 (tag `archive/2026-09-13`). See `PROJECT_PLAN.md` section 4 for details.

### Controller

| File | Description |
|------|-------------|
| [firmware/controller/README.md](../firmware/controller/README.md) | Controller firmware complete guide |
| [architecture/tdma-usage.md](architecture/tdma-usage.md) | TDMA communication detailed guide |

### Common (Shared Code)

| File | Description |
|------|-------------|
| [firmware/common/README.md](../firmware/common/README.md) | Shared code (the ESP-NOW protocol used by the vehicle and the transmitter) |

### Workshop (Educational Firmware)

| File | Description |
|------|-------------|
| [firmware/workshop/README.md](../firmware/workshop/README.md) | Workshop materials overview |
| Lessons 0-13 | Setup, Motor, Controller, LED, IMU, P Control, Modeling, SysID, PID, Estimation, API, Python SDK, Competition |

## 4. Other Directories

| File | Description |
|------|-------------|
| [protocol/README.md](../protocol/README.md) | Communication protocol spec (WIP) |
| [control/README.md](../control/README.md) | Control design assets (WIP) |
| [analysis/README.md](../analysis/README.md) | Experiment data analysis (WIP) |
| [tools/README.md](../tools/README.md) | Utility tools (WIP) |
| [simulator/README.md](../simulator/README.md) | Simulator overview |
| [simulator/genesis/README.md](../simulator/genesis/README.md) | Genesis simulator |
