# StampFly SILS (host bench)

> **Note:** [English follows the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../../docs/setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。
>
> **設計の正は [`../../docs/architecture/simulation-policy.md`](../../docs/architecture/simulation-policy.md)。** ここはその実装。旧 `RESET_PLAN.md` は 2026-09-13 に削除（タグ `archive/2026-09-13`）、立ち上げ期の経緯は同書 §10 に要約。

## 1. 概要

物理ベース・MuJoCo・アルゴリズム非依存の SILS（Software-in-the-Loop）。vehicle（機体ファーム）を、ハードを壊さず PC 上で検証する。本体ファームを無改変でコンパイルし、決定論的な疑似 RTOS 上で動かす（忠実案）。

### ディレクトリ

| 場所 | 役割 |
|------|------|
| `compat/` | ESP-IDF / FreeRTOS のホスト用の代替実装。受動レイヤ（esp_log/esp_err/esp_timer/nvs・mutex/queue）＋能動面（`freertos/task.h`） |
| `rtos/` | 決定論的協調 RTOS エミュレータ（疑似OS、P1.1）。単一トークン＋仮想時計の離散事象スケジューラ |
| `physics/` | MuJoCo 物理＋自作のモータ/センサ/風モデル（P1.2） |
| `sim_hal/` | 合成センサを返す SILS 用 HAL ラッパー（`bmi270_wrapper` ＝ P1.1、残り ＝ P1.2） |
| `models/` | 機体の MJCF（`quad_smoke.xml`／`demo_drop.xml` ＝ P1.0、StampFly 完全版 ＝ P1.2） |
| `smoke/` | 最小動作確認（起動して基本動作が壊れていないかだけを見る試験。`mujoco_smoke`・`cores_smoke` ＝ P1.0、`rtos_smoke` ＝ P1.1） |
| `scenarios/` | `*.scn`（入力シナリオ）／`*.expect`（合否判定）のペア。書き方は [`docs/scenario_tutorial.md`](docs/scenario_tutorial.md) 参照 |

### エミュレータターゲット（vehicle / workshop）

`sf sils build --target <name>` と `sf sils scenario <scn> --target <name>` は2つのファームを選べる（いずれも同じ MuJoCo Plant／仮想ボード基盤に、無改変のファーム本体をリンクする）。レガシー `firmware/vehicle_old`（`emu_vehicle_old` ターゲット）は2026-09-13に削除した（タグ `archive/2026-09-13`）。

| target | 実行ファイル | 内容 |
|--------|------------|------|
| `vehicle`（既定） | `emu_vehicle` | 現行 `firmware/vehicle`。`sf::PidController`（ControlTask）が全軸を制御 |
| `workshop` | `emu_workshop` | `firmware/workshop`。タスク表は vehicle と同一で、ControlTask だけが `WorkshopControlTask` に置き換わり、学習者の `setup()`/`loop_400Hz()`（`sf lesson switch` がコピーする `firmware/workshop/main/user_code.cpp`）を毎周期呼ぶ |

```bash
sf sils build --target workshop
sf lesson switch 8 --solution   # main/user_code.cpp を Lesson 8 解答で上書き
touch firmware/workshop/main/user_code.cpp   # 切替直後は mtime が保たれるため（下記）
sf sils build --target workshop
sf sils scenario simulator/sils/scenarios/workshop_acro.scn --target workshop
```

`main/user_code.cpp` が無い（gitignore 対象・`sf lesson switch` 未実行）場合、`sf sils build --target workshop` の初回 configure で Lesson 0 のテンプレートから自動生成される（`firmware/workshop/main/CMakeLists.txt` の実ファームビルドと同じ配慮）。

**workshop ターゲットが実証すること:** 実機に書き込まれるのと同じ `user_code.cpp`（学習者コード）がここで動き、`emu_vehicle` と同じ Plant でループを閉じる — 学習者自身の制御則の Code Identity。ARM・状態遷移（ARMED_GROUND→TAKEOFF→FLYING）・モータ応答は vehicle と同一の StateTask/ImuTask/Actuator 経由で検証できる。

**既知の制約:** `ws::motor_mixer()` が再現する旧電圧スケールミキサー（`T + 0.25·(±R±P±Y)/3.7`、`ws_internal.hpp`）と Lesson 5/8 のゲインは、`firmware/vehicle_old` 実機向けに調整されたものであり、vehicle 用に同定された現行 SILS プラント（コンデンサ還流方式の平均化駆動回路 $R_\text{out}(D)$ によるモータモデル〔2026-10-30 に D·V の電気機械 ODE から置換、基準は `control/models/stampfly_physical.yaml` の `bench_2026_10_15`〕・`thrust_efficiency` 等、`docs/architecture/simulation-policy.md`）に対して検証・再チューニングされていない。加えて `ws::motor_mixer(T,...)` の `T` は `Actuator::applyTestDuties()` 経由でモータへ**そのまま PWM duty** として書き込まれる（vehicle 自身の `thrust = norm * max_thrust_` → 非線形モータ曲線 `thrustToDuty()` という推力比率規約とは別物）。`acro_flight.scn`（vehicle 用にチューニングされた raw 値、norm ~0.54-0.58）をそのまま workshop の duty として使うと実測ホバー duty（~0.676、`alt_flight.scn` の ALTITUDE_HOLD 定常区間で実測）に対して約35%不足し、離陸（ToF airborne 検知、`system_status.airborne`）まで届かない。**離陸・ホバー相当のデモには `workshop_acro.scn`（下記）を使う** — duty を実測ホバー値に合わせて調整済みで、Lesson 5/8 とも離陸を確認済み（レッスンのゲイン・ミキサー式は変更しない）。workshop ターゲットの目的は状態機械・Pub-Sub 配線・Code Identity の実証であることに変わりはない。

`sf lesson switch` は `shutil.copy2` でコピー元（`student.cpp`/`solution.cpp`）の mtime を保つ。そのため切替直後に `sf sils build --target workshop` を実行しても、コピー元の mtime が既存ビルドの `user_code.cpp.o` より古いと ninja が変更を検知せず「no work to do」になることがある。確実に反映させるには `touch firmware/workshop/main/user_code.cpp` してから `sf sils build --target workshop` を実行する。

**`workshop_acro.scn`（離陸+ホバー相当デモ, `simulator/sils/scenarios/`）:** ARM → 上昇バースト → 実測ホバー duty（~0.676）で巡航（スティック中立）→ 空中で DISARM して安全に沈降・着地、という構成。合格基準は緩め（`metric alt_max > 0.1`＝離陸検知、`metric tilt_max < 15.0`＝転倒なし）。開ループのスクリプト制御では真の高度保持ができない（37g級の機体はわずかな duty 過不足が1秒未満で m/s 級の昇降速度に積み上がる）ため、着陸はスロットルを絞る台本ではなく空中 DISARM 直行（`acro_flight.scn` で実証済みの安全パターン）を採用している。詳細な調査記録・スロットル値の導出はファイル冒頭のコメント参照。

`sf sils regression`（CI）は `vehicle` に加え、ヘッダで `--target workshop` を宣言するシナリオ（`workshop_acro.scn`）も `*.scn`/`*.expect` の対象に含むが、**既定ではスキップする**（`[SKIP] workshop_acro (target=workshop; ...)`、結果集計は PASS/FAIL に数えない）。理由: `main/user_code.cpp` は `sf lesson switch` が書き換える gitignore 対象ファイルで、新規チェックアウトでは CMake ブートストラップが Lesson 0（モータを動かさない）の内容で初期作成するため、離陸判定が、確かめたい既存動作とは無関係に構造的に失敗する。`sf lesson switch N --solution` でレッスンを切り替えた上で `sf sils regression --include-workshop` を渡すと実行される。

### ビルド（最小動作確認）

```bash
cd simulator/sils
# アルゴリズムコア＋RTOS エミュレータ（高速・ネット不要）
cmake -S . -B build -DSILS_BUILD_MUJOCO_SMOKE=OFF
cmake --build build
./build/cores_smoke      # 本物の ESKF/PID を host で実行（P1.0）
./build/rtos_smoke       # 実タスクを疑似OS上で動かし決定論スケジュール（P1.1）

# MuJoCo も含めて（初回は MuJoCo 3.9.0 を取得＝数分）
cmake -S . -B build
cmake --build build
./build/mujoco_smoke models/quad_smoke.xml   # 物理エンジン（P1.0）

# MuJoCo の対話ビューアで目視（GLFW を取得）
cmake -S . -B build -DSILS_MUJOCO_VIEWER=ON
cmake --build build --target simulate
./build/bin/simulate models/demo_drop.xml
```

### Windows ネイティブビルド（MinGW-w64）

MSVC は firmware 側の指定初期化子（C++17, 約35ファイル）で失敗するため使えない。GCC/MinGW は拡張として許容するため、MSYS2 の MinGW-w64（GCC 16, posix スレッドモデル）でビルドする。`sf sils build` は Windows で MinGW を自動検出し、別ディレクトリ `build-mingw/` を使う（既存の MSVC `build/` には触れない）。

```powershell
# 初回のみ: MinGW-w64 が無ければ sf sils build が自動導入する（確認プロンプトあり。
# 非対話実行なら sf sils build --yes、事前に済ませたいだけなら
# sf sils install-toolchain --yes）
sf sils build
sf sils scenario simulator/sils/scenarios/pos_flight.scn --target vehicle
```

**自動導入（`sf sils install-toolchain`、`sf sils build` からも自動的に呼ばれる）の中身:** [msys2-installer の Releases](https://github.com/msys2/msys2-installer/releases) から MSYS2 公式の base tarball 自己解凍アーカイブ（`msys2-base-x86_64-latest.sfx.exe`）を直接ダウンロードし、`C:\msys64` へ展開する（公式 GitHub Action `msys2/setup-msys2` が CI で使うのと同じ無人インストール方式。GUI インストーラも対話ウィザードも使わない）。続けて `pacman` で `mingw-w64-x86_64-toolchain`/`cmake`/`ninja` を導入する。実装は `lib/sfcli/utils/msys2_install.py`。

**winget は既定で使わない。** [msys2.org 自身のインストーラ文書](https://www.msys2.org/docs/installer/)が挙げるインストール方法は GUI インストーラ・sfx アーカイブ・tarball のみで、winget は含まれていない。`MSYS2.MSYS2` の winget マニフェストは Microsoft が運営する誰でも編集できる winget-pkgs リポジトリにあるもので MSYS2 プロジェクト自身の保守物ではなく、連携には既知の長期未解決の問題がある（`NoApplicableInstallers` エラー等。参照: [microsoft/winget-pkgs#287981](https://github.com/microsoft/winget-pkgs/issues/287981)、[msys2/msys2-installer#47](https://github.com/msys2/msys2-installer/issues/47)）。winget 経由での導入・管理を明確に望む場合のみ `sf sils install-toolchain --winget`（`sf sils build --winget` も同様）で先に winget を試すことができる（失敗すれば直接ダウンロードに自動フォールバック）。手動でインストールしたい場合は、[msys2.org](https://www.msys2.org/) からインストーラを直接ダウンロードし、既定の `C:\msys64` にインストールしてから `C:\msys64\usr\bin\bash.exe -lc "pacman -S --noconfirm --needed mingw-w64-x86_64-toolchain mingw-w64-x86_64-cmake mingw-w64-x86_64-ninja"` を実行する。

`sf doctor` が SILS ホストツールチェーン（MinGW-w64 の有無・スレッドモデル）を診断する（未導入は警告のみ、SILS を使わない人には必須でないため）。未導入時は `sf sils install-toolchain` の実行を案内する。

### シナリオの一時パラメータ上書き（`--param`）

`sf sils scenario`（`sysid-gate` も同様）は `--param NAME=VALUE` を繰り返し指定できる。ゲイン等のファームパラメータをリビルド無しで一時的に試すためのオプションで、ファームの永続パラメータや SSOT（`params.cpp` テーブル）そのものは変更しない。

```bash
sf sils scenario simulator/sils/scenarios/acro_flight.scn --param rate.roll.kp=0.5e-3 --param rate.roll.ti=0.03
```

存在しないパラメータ名は無視され、警告付きでスキップされる（クラッシュしない）。`--param` を指定しない通常実行は従来通り（byte-identical）。

**既知の制約:**
- MuJoCo 自身の `mju_error`/`mju_warning`（`%zu` 書式）と `mjz_encoder.cc`（Windows パスの `%s`/`wchar_t*` 不一致）は `-Wno-format` で抑制している（vendored コードにパッチを当てない方針）。どちらも本ベンチの実行経路（`.xml` モデル・`.mjb` 非使用）では到達しない。

**過去に発見・修正済みの Windows 固有バグ（記録として残す）:**
- `hover_smoke`/`rate_tune` は当初、離陸後の高度応答が期待値と異なった（`max_alt` 実測 0.013m、期待 0.5m）。gdb で追跡した結果、原因は Windows/MinGW 固有ではなく、`hover_smoke.cpp` が `system_mode`/`controller_command` を直接注入して StateManager をバイパスする一方、`onTakeoff()`/`onTakeoffComplete()`（PID コントローラ自身の Grounded→TakeoffClimb→Airborne フェーズ機械。通常は state_task.cpp の ARM+スプールドウェル経由で作動）を一度も呼んでいなかったこと ── フェーズが永久に Grounded のまま推力が 0 にクランプされていた。`hover_smoke.cpp` から実際の firmware ハンドシェイク（ALT_HOLD 進入で `ControllerCmd::Takeoff`、`controller_status.takeoff_reached` 確認後に `ControllerCmd::TakeoffComplete`）を作動させるよう修正し、実際の自動離陸クライム時間（~3.8秒、旧スケジュールの前提 1.6秒より長い）に合わせてスケジュール定数を再調整。現在は ESKF/相補フィルタ双方・N0ノイズ下で全判定 PASS。`.scn` シナリオ群（実 ARM/pilot_request 経路を使用）はこの問題の影響を最初から受けていなかった。

### `sf sils fly` — リアルタイム・キーボード操縦（P6 stage 1）

「コントローラで操縦できるグラフィカルシムが実ファームに無い」の解消・第1段。ターミナルのキーボードで、無改変の実ファーム（`emu_vehicle`）をリアルタイムに操縦できる。ブラウザ/ゲームパッド対応は第2段。

```bash
sf sils build          # 初回のみ（または firmware/vehicle 変更後）
sf sils fly
```

**起動:**
- `sf sils fly` は `emu_vehicle` を `SILS_EMU_REALTIME=1`（決定論スケジューラの仮想時計を壁時計にペーシング — 進みすぎたら待ち、遅れは追いつくのみ）と `SILS_EMU_RC_STDIN=1`（stdin から `rc`/`arm`/`land`/`quit` 行を非ブロッキングで読みRCとして注入）付きで起動する。
- どちらの環境変数も未設定の通常実行（`sf sils scenario`・`sf sils regression` 等）には一切影響しない — 決定論性（byte-identical）は絶対条件として維持している。

**キー割当:**

| キー | 動作 |
|------|------|
| W / S | ピッチ 前進 / 後退 |
| A / D | ロール 左 / 右 |
| , / . | ヨー 左 / 右 |
| Space / Z | スロットル 上げ / 下げ |
| R | ARM/DISARM 切替（1回タップ — 実機送信機のモーメンタリボタンと同じ） |
| + / - | スティック振れ幅（10〜100） |
| Q | 着陸してから終了 |
| Ctrl+C | 即終了（着陸なし） |

`sf rc`（実機用キーボードモード、`lib/sfcli/commands/rc.py`）の慣例に極力揃えたが、ヨーだけ `,`/`.` にした — `Q` を「着陸＋終了」専用に予約したため（`sf rc` の `Q`/`E` は使えない）。

**ARM 手順:** ARM はファームの状態機械が「ARM ワイヤビットの立ち上がり→立ち下がりエッジ」をトグルとして扱う（`state_task.cpp`、実機送信機のモーメンタリボタンと同じ規約）。`scenarios/stab_flight.scn` の ARM シーケンス（4 秒の中立保持で起動校正完了 → ARM 押下 → スロットル投入で離陸）と同じスティック操作がキーボードでも成立することを確認済み（`simulator/tests/test_realtime_fly.py` の自動テスト参照）。手順:
1. 起動直後は中立（何も押さない）のまま数秒待ち、起動校正が完了して `IDLE_GROUND` になるのを HUD の `mode=` で確認する。
2. `R` を1回タップして ARM（`ARMED_GROUND` に遷移）。
3. `Space` でスロットルを上げると自動的に `TAKEOFF` → `FLYING` に進む。

**`--scenario <path>`:** ARM 済み（またはさらに先の状態）まで進めてからキーボード操縦を引き継ぎたい場合に使う。シナリオのタイムラインが尽きるとドライバタスクが自動終了し、以降はキーボード入力のみが効く。**既知の制約:** シナリオ再生中にスティックキーを触ると、シナリオ自身の RC 注入とキーボードの RC 注入が独立に（同じ経路で）書き込むため、同一瞬間に競合する可能性がある — シナリオ再生が終わるまでスティックには触れないこと。

**`--param NAME=VALUE`:** `sf sils scenario --param` と同じ機構（一時上書き、SSOT 非変更）。

**第2段の予告:** ブラウザ UI（`sf sils gui` 相当のライブ操縦版）とゲームパッド入力。

### Python バインディング（pybind11・`stampfly_control`、P5 stage 1）

**目的:** ファームの C++ 制御則（`firmware/vehicle/components/sf_controller_pid/include/pid.hpp` の `sf::PID`）と、その Python 再実装（`tools/log_analyzer/rate_sysid.py` の `replay_pid()` 等）は、これまで「手で同期を保つ」運用だった ── pid.hpp が変わっても両者が一致し続ける保証が構造的になく、同期ドリフトのリスクがあった。本バインディングは pid.hpp を**無改変**でコンパイルし `stampfly_control.PID` として Python から直接呼べるようにすることで、翻訳ではなく本物の C++ 実装そのものを実行し、この手動同期リスクを解消する。

**ビルド:** `sf sils build`（または手動 `cmake` ビルド）で自動的にビルドされ、`simulator/sils/build/stampfly_control.*.so`（例: `stampfly_control.cpython-312-darwin.so`）が生成される。Python 開発ヘッダが見つからない環境では `SILS_BUILD_PYBIND_CONTROL` オプションが警告付きでスキップされる（configure 自体は失敗しない）。無効化する場合: `cmake -S . -B build -DSILS_BUILD_PYBIND_CONTROL=OFF`。

**lockstep テストの実行:**
```bash
source setup_env.sh && sf sils build
pytest simulator/tests/test_pid_lockstep.py -v
```
`stampfly_control.PID`（本物のファーム）と `rate_sysid.replay_pid()`（手動移植）を同一の入力列で1ステップずつ駆動し、出力を数値比較する。詳細は同テストファイル内のコメント参照。

## 2. ロードマップ

P0（既存コードの削除）→ P1（骨格）→ P2（差し替え実証）→ P3（CLI＋ダッシュボード）→ P4（共有用レビュー動画）。いずれも完了済み。各段の詳細は 2026-09-13 に削除した旧 `RESET_PLAN.md`（タグ `archive/2026-09-13`）にあり、要約は [`../../docs/architecture/simulation-policy.md`](../../docs/architecture/simulation-policy.md) §10。

---

<a id="english"></a>

## 1. Overview

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../../docs/setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

A physics-based, MuJoCo, algorithm-independent SILS (Software-in-the-Loop) bench. It verifies the vehicle firmware on a PC without risking hardware: it compiles the unmodified firmware and runs it on a deterministic emulated RTOS (the "faithful" approach). Design source of truth: [`../../docs/architecture/simulation-policy.md`](../../docs/architecture/simulation-policy.md). The former `RESET_PLAN.md` was deleted 2026-09-13 (tag `archive/2026-09-13`); its startup history is summarized in simulation-policy.md §10.

### Emulator targets (vehicle / workshop)

`sf sils build --target <name>` and `sf sils scenario <scn> --target <name>` pick one of two firmwares (both link the same, unmodified firmware sources onto the same MuJoCo Plant / virtual board infrastructure). The legacy `firmware/vehicle_old` (`emu_vehicle_old` target) was removed on 2026-09-13 (tag `archive/2026-09-13`). Scenario (`*.scn`) and assertion (`*.expect`) pairs live in `scenarios/` — see [`docs/scenario_tutorial.md`](docs/scenario_tutorial.md) for how to write your own.

| target | executable | what it is |
|--------|-----------|------------|
| `vehicle` (default) | `emu_vehicle` | Current `firmware/vehicle`. `sf::PidController` (ControlTask) drives every axis |
| `workshop` | `emu_workshop` | `firmware/workshop`. Same task table as vehicle, except ControlTask is replaced by `WorkshopControlTask`, which calls the learner's `setup()`/`loop_400Hz()` (`firmware/workshop/main/user_code.cpp`, copied there by `sf lesson switch`) every cycle |

```bash
sf sils build --target workshop
sf lesson switch 8 --solution   # overwrite main/user_code.cpp with the Lesson 8 solution
sf sils scenario simulator/sils/scenarios/acro_flight.scn --target workshop
```

If `main/user_code.cpp` is missing (gitignored; `sf lesson switch` never run yet), the first `sf sils build --target workshop` configure auto-bootstraps it from the Lesson 0 template — the same convenience `firmware/workshop/main/CMakeLists.txt` gives the real firmware build.

**What the workshop target proves:** the exact `user_code.cpp` (learner code) that gets flashed to hardware runs here and closes the loop through the same Plant as `emu_vehicle` — Code Identity for the learner's own control law. ARM, state transitions (ARMED_GROUND→TAKEOFF→FLYING) and motor response go through the same reused StateTask/ImuTask/Actuator as vehicle.

**Known limitation:** the legacy voltage-scale mixer `ws::motor_mixer()` reproduces (`T + 0.25·(±R±P±Y)/3.7`, `ws_internal.hpp`) and the Lesson 5/8 gains were tuned for the real `firmware/vehicle_old` hardware — neither has been validated or retuned against the current SILS plant identified for vehicle (averaged capacitor-recirculation drive model with $R_\text{out}(D)$ — replaced the D·V electromechanical ODE on 2026-10-30, SSOT `bench_2026_10_15` in `control/models/stampfly_physical.yaml` —, `thrust_efficiency`, etc. — see `docs/architecture/simulation-policy.md`). On top of that, `ws::motor_mixer(T, ...)`'s `T` is written straight to the motors as a **PWM duty** via `Actuator::applyTestDuties()` — a different convention from vehicle's own `thrust = norm * max_thrust_` -> nonlinear `thrustToDuty()` curve. Reusing `acro_flight.scn`'s raw values (tuned for vehicle, norm ~0.54-0.58) as workshop's duty undershoots the measured hover duty (~0.676, from `alt_flight.scn`'s ALTITUDE_HOLD steady state) by about 35% and never reaches liftoff (ToF airborne detection, `system_status.airborne`). **Use `workshop_acro.scn` (below) for a liftoff/hover-equivalent demo** — its duty is tuned to the measured hover value and Lesson 5/8 both lift off with it (lesson gains and the mixer formula are still not changed). The workshop target's purpose remains proving the state machine / Pub-Sub wiring / Code Identity, not retuning lesson gains.

`sf lesson switch` uses `shutil.copy2`, which preserves the source file's (`student.cpp`/`solution.cpp`) mtime. So running `sf sils build --target workshop` right after a switch can report "no work to do" if that mtime is older than the existing `user_code.cpp.o` — ninja never sees a change. To force a rebuild, `touch firmware/workshop/main/user_code.cpp` before `sf sils build --target workshop`.

**`workshop_acro.scn` (liftoff/hover-equivalent demo, `simulator/sils/scenarios/`):** ARM -> climb burst -> cruise at the measured hover duty (~0.676) with sticks centered -> DISARM directly while airborne, settling safely. Gates are loose (`metric alt_max > 0.1` = liftoff detected, `metric tilt_max < 15.0` = no tumble). An open-loop scripted throttle-down landing was tried and rejected — at ~37 g, even a small sustained duty deficit compounds into m/s-scale descent rates in under a second — so landing here is a direct in-air DISARM instead (the same pattern already proven safe by `acro_flight.scn`). See the file's header comments for the full derivation and investigation notes.

`sf sils regression` (CI) covers `vehicle` plus any scenario whose header declares `--target workshop` (`workshop_acro.scn`), but **skips workshop scenarios by default** (`[SKIP] workshop_acro (target=workshop; ...)`, not counted as PASS/FAIL). Reason: `main/user_code.cpp` is a gitignored file rewritten by `sf lesson switch`; a fresh checkout's CMake bootstrap creates it initially from Lesson 0 (drives no motors), so the liftoff gate would fail there regardless of any real regression. Switch to a lesson first (`sf lesson switch N --solution`) and pass `sf sils regression --include-workshop` to run it.

### Build (P1.0 smoke tests)

```bash
cd simulator/sils
cmake -S . -B build -DSILS_BUILD_MUJOCO_SMOKE=OFF   # cores only (fast)
cmake --build build && ./build/cores_smoke

cmake -S . -B build                                # + MuJoCo (first run fetches 3.9.0)
cmake --build build && ./build/mujoco_smoke models/quad_smoke.xml
```

### Windows native build (MinGW-w64)

MSVC cannot build this: the firmware uses C++17 designated initializers (~35 files) in a way MSVC rejects but GCC accepts as an extension. Build with MSYS2's MinGW-w64 (GCC 16, posix thread model) instead. `sf sils build` auto-detects MinGW on Windows and uses a separate `build-mingw/` directory (never touches an existing MSVC `build/`).

```powershell
# First time only: sf sils build auto-installs MinGW-w64 if it's missing
# (asks for confirmation). For non-interactive runs use --yes; to install
# it ahead of time on its own, use `sf sils install-toolchain --yes`.
sf sils build
sf sils scenario simulator/sils/scenarios/pos_flight.scn --target vehicle
```

**What the auto-install (`sf sils install-toolchain`, also called automatically by `sf sils build`) does:** it downloads MSYS2's official base-tarball self-extracting archive (`msys2-base-x86_64-latest.sfx.exe`) directly from the [msys2-installer releases page](https://github.com/msys2/msys2-installer/releases) and extracts it into `C:\msys64` — the same unattended approach the official `msys2/setup-msys2` GitHub Action uses in CI (no GUI installer, no interactive wizard). It then runs `pacman` to install `mingw-w64-x86_64-toolchain`/`cmake`/`ninja`. Implementation: `lib/sfcli/utils/msys2_install.py`.

**winget is not used by default.** [msys2.org's own installer docs](https://www.msys2.org/docs/installer/) list only the GUI installer, the sfx archive, and the tarballs as install methods — winget is not among them. The `MSYS2.MSYS2` winget manifest lives in Microsoft's community-editable winget-pkgs repo, not something the MSYS2 project maintains itself, and its integration has known, long-unresolved problems (a `NoApplicableInstallers` error, etc.; see [microsoft/winget-pkgs#287981](https://github.com/microsoft/winget-pkgs/issues/287981) and [msys2/msys2-installer#47](https://github.com/msys2/msys2-installer/issues/47)). If you specifically want MSYS2 registered with winget (e.g. for `winget upgrade`/uninstall tracking), pass `--winget` to `sf sils install-toolchain` (or `sf sils build --winget`) to try it first — it still falls back to the direct download if winget fails. To install fully by hand instead, download the installer directly from [msys2.org](https://www.msys2.org/), install it into the default `C:\msys64`, then run `C:\msys64\usr\bin\bash.exe -lc "pacman -S --noconfirm --needed mingw-w64-x86_64-toolchain mingw-w64-x86_64-cmake mingw-w64-x86_64-ninja"`.

`sf doctor` diagnoses the SILS host toolchain (MinGW-w64 presence + thread model); missing is a WARN only, since it is not required unless you use the SILS. It points at `sf sils install-toolchain` when missing.

### Temporary parameter overrides for a scenario run (`--param`)

`sf sils scenario` (and `sysid-gate`) accepts a repeatable `--param NAME=VALUE`. It is meant for trying a gain or other firmware param for a single run without rebuilding — it never touches firmware's persistent params or the SSOT (`params.cpp` table).

```bash
sf sils scenario simulator/sils/scenarios/acro_flight.scn --param rate.roll.kp=0.5e-3 --param rate.roll.ti=0.03
```

Unknown param names are skipped with a warning (never a crash). A normal run without `--param` is unaffected (byte-identical).

**Known limitations:**
- MuJoCo's own `mju_error`/`mju_warning` (`%zu` format) and `mjz_encoder.cc` (a Windows-path `%s`/`wchar_t*` mismatch) are silenced with `-Wno-format` (policy: no patching vendored code). Neither is reached by this bench's execution path (`.xml` models; the `.mjb` loader is unused).

**Windows-specific bug found and fixed previously (kept for the record):**
- `hover_smoke`/`rate_tune` initially showed a wrong post-takeoff altitude response (`max_alt` measured 0.013 m against an expected 0.5 m). Traced with gdb: the root cause was NOT Windows/MinGW-specific — `hover_smoke.cpp` injects `system_mode`/`controller_command` directly, bypassing StateManager, but never called `onTakeoff()`/`onTakeoffComplete()` (the PID controller's own Grounded→TakeoffClimb→Airborne phase machine, normally fired via state_task.cpp's ARM+spool-dwell sequence) — so the phase stayed Grounded forever with thrust clamped to 0. Fixed by having `hover_smoke.cpp` fire the real firmware handshake directly (`ControllerCmd::Takeoff` on ALT_HOLD entry; `ControllerCmd::TakeoffComplete` once `controller_status.takeoff_reached`), and re-timed the schedule constants to match the real auto-takeoff climb duration (~3.8 s, longer than the old schedule's 1.6 s assumption). All gates now PASS with both ESKF and the complementary filter, and under N0 noise. The `.scn` scenario suite (which drives the real ARM/pilot_request path) was never affected by this.

### `sf sils fly` — real-time keyboard control (P6 stage 1)

Stage 1 of closing the "no graphical sim you can fly with a controller against the real firmware" gap. Pilots the real, unmodified firmware (`emu_vehicle`) in real time from the terminal keyboard. Browser/gamepad support is stage 2.

```bash
sf sils build          # once (or after changing firmware/vehicle)
sf sils fly
```

**How it works:**
- `sf sils fly` launches `emu_vehicle` with `SILS_EMU_REALTIME=1` (paces the deterministic scheduler's virtual clock to the wall clock — sleeps when ahead, never tries to catch up when behind) and `SILS_EMU_RC_STDIN=1` (reads `rc`/`arm`/`land`/`quit` lines from stdin, non-blocking, and injects them as RC).
- Neither env var touches a normal run (`sf sils scenario`, `sf sils regression`, ...) that leaves both unset — determinism (byte-identical output) is kept as an absolute non-negotiable.

**Key map:**

| Key | Action |
|-----|--------|
| W / S | Pitch forward / back |
| A / D | Roll left / right |
| , / . | Yaw left / right |
| Space / Z | Throttle up / down |
| R | ARM/DISARM toggle (tap once — mirrors a real transmitter's momentary button) |
| + / - | Stick deflection (10-100) |
| Q | Land, then quit |
| Ctrl+C | Quit immediately (no land) |

Matches `sf rc`'s keyboard-mode conventions (`lib/sfcli/commands/rc.py`) as closely as possible, except yaw moved to `,`/`.` — `Q` is reserved for "land then quit" here, so `sf rc`'s `Q`/`E` were unavailable.

**ARM sequence:** the firmware's state machine treats a rising-then-falling edge on the ARM wire bit as a toggle (`state_task.cpp`, the same convention a real transmitter's momentary button uses). The same stick sequence `scenarios/stab_flight.scn` uses (4 s neutral hold for boot calibration → ARM press → throttle up for takeoff) has been verified to work from the keyboard too (see the automated check in `simulator/tests/test_realtime_fly.py`). Steps:
1. Right after launch, hold neutral (touch nothing) for a few seconds and watch the HUD's `mode=` field reach `IDLE_GROUND` (boot calibration complete).
2. Tap `R` once to ARM (transitions to `ARMED_GROUND`).
3. Raise the throttle with `Space` — the firmware auto-advances `TAKEOFF` → `FLYING`.

**`--scenario <path>`:** use this to advance to ARMED (or further) before keyboard control takes over. The scenario driver task ends itself once its timeline is exhausted; only your keyboard input drives RC after that. **Known limitation:** touching the stick keys while the scenario is still replaying can race — the scenario's own RC injection and your keyboard's write through the same path independently, so whichever writes last within a given instant wins. Leave the sticks alone until the scenario finishes.

**`--param NAME=VALUE`:** same mechanism as `sf sils scenario --param` (temporary override, never touches the SSOT).

**Coming in stage 2:** a browser UI (a live-piloting counterpart to `sf sils gui`) and gamepad input.

### Python bindings (pybind11, `stampfly_control`, P5 stage 1)

**Purpose:** the firmware C++ control law (`sf::PID` in `firmware/vehicle/components/sf_controller_pid/include/pid.hpp`) and its Python re-implementations (e.g. `tools/log_analyzer/rate_sysid.py`'s `replay_pid()`) used to be "kept in sync by hand" — nothing enforced that the two stayed identical as pid.hpp evolved, a structural sync-drift risk. This binding compiles pid.hpp **unmodified** and exposes it as `stampfly_control.PID`, so Python calls the real C++ implementation directly instead of a translation, eliminating that hand-sync risk.

**Build:** built automatically by `sf sils build` (or a manual `cmake` build), producing `simulator/sils/build/stampfly_control.*.so` (e.g. `stampfly_control.cpython-312-darwin.so`). On a machine without Python development headers, the `SILS_BUILD_PYBIND_CONTROL` option WARNs and skips it (configure itself does not fail). Disable it explicitly with `cmake -S . -B build -DSILS_BUILD_PYBIND_CONTROL=OFF`.

**Run the lockstep test:**
```bash
source setup_env.sh && sf sils build
pytest simulator/tests/test_pid_lockstep.py -v
```
It drives `stampfly_control.PID` (the real firmware) and `rate_sysid.replay_pid()` (the hand port) step-by-step on identical inputs and compares the outputs numerically. See the comments in that test file for details.
