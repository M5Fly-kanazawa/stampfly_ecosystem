# StampFly 物理パラメータリファレンス（シミュレータ＆ファームウェア）

> **【実測値ノート 2026-07-15、2026-08-03改定】** モータ+プロペラ系の物理パラメータは2026-07-15の再測定でいったん確定したが、
> このうち $C_T$（推力係数）は撤回済みである——新プロペラでは印加電圧・回転数・推力の3量同時計測が一度も行われておらず、
> thrust stand単独の実測値では根拠が不十分と判断された（詳細: `control/models/stampfly_physical.yaml` の
> `measured_2026_07.Ct` note）。SSOT採用値は **$C_T$=1.00e-8 N/(rad/s)²（暫定採用・ベンチでのV-ω-T同時計測待ち）**、
> **$C_Q$=4.10e-11 N·m/(rad/s)²（コーストダウン実測・確定）**、**κ=$C_Q$/$C_T$=4.10e-3 m**（2026-07-17〜2026-08-02は
> 撤回済みthrust stand Ct由来のκを採用していたが、Ct撤回に伴い2026-08-03に再改定）。$J_{mp}$=1.375e-8 kg·m² はコーストダウン+写真法実測のため
> 確定のまま変更なし（詳細: multicopter_introduction/notes/qa_log.md Q4-9..13、Cq/Jmp/Rm/Kmの根拠campaign）。
> ファームウェアは κ 改定と同率で `rate.yaw.kp`・`rate.yaw.max_torque` を再スケール済みのため、閉ループのデューティ出力は
> 改定前後で恒等（飛行挙動は不変）。
>
> **【2026-07-24更新】** 本文§3の推力・トルク特性表と回転子慣性を実測値へ更新した（旧値は表内に履歴併記）。**【2026-07-26更新】** SILSプラント（`simulator/sils/plant/plant.hpp`）は静的曲線Am/Bm/Cmを廃止しモータをODE化した。**【2026-08-03更新】** 上記Ct撤回・再改定により、ファームウェア実装（`sf_actuator/actuator.cpp` の `MOTOR_CT`）とSILSプラント（`plant.hpp`）は再び $C_T$=1.00e-8・κ=4.10e-3 で一致している（`docs/architecture/simulation-policy.md` §6 バックログ#3「ファームCt切替」は本改定により解消——ファーム値がそのまま採用値になったため、以前のような「ファームウェアのみ旧値のまま保留」という状態はなくなった）。本文書とファームウェア/SILS実装の整合は `sf params check` コマンドで機械的に検査できる（暫定状態にある値は EXEMPT、未確定値があれば UNRESOLVED として報告される）。
>
> **【2026-07-24 巻線抵抗Rm・機体質量 決着】** 巻線抵抗 Rm は3値並立が解消し **0.593 Ω**（論文 NanoVNA 実測の Foster 同定値（Rs）。秋田先生が NanoVNA-F V2 で測った 10 kHz–1 MHz のインピーダンスに、150 kHz 付近を重視して合わせた 2 段 Foster モデルの直列抵抗 Rs。直流抵抗の直接測定ではない。根拠: 開発者の手元の測定記録（モータのインピーダンスの測定））に統一した（先生決定、コミット `9a656a9f` 2026-07-15）。旧0.34Ω（旧LCRメータ実測、別個体の疑い）・旧0.63Ω（vpython側の更新漏れの旧初期値）はいずれも「競合する実測」ではなく更新漏れだったと判明。機体質量も **0.037 kg**（実測36.8g）に統一——ファームウェアは2026-03-31に反映済み（コミット `43841314`）だったが、シミュレータ側（genesis/vpython/URDF/`tools/sysid/defaults.py`）が0.035kgのまま更新漏れだった。genesis/vpython のモータモデルは Km・Dm・Qf を Rm から `Cq·Rm/Am` 等で導出する自己整合構造のため、Rm 変更のみで定常特性（ホバー電圧・ホバーω）は数値的に不変（代数的にRmがキャンセルする——数値検証済み、悪化なし）。詳細は本文§2「質量特性」・§3「モーター電気特性」参照。

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### このドキュメントについて

本ドキュメントは、StampFly のシミュレータおよびファームウェアで使用される物理定数・パラメータの一覧である。
シミュレータのパラメータは実機の測定・同定結果に基づいており、各モジュールに散在している値を一箇所にまとめたものである。
ファームウェア（`firmware/vehicle`。旧 `vehicle_new`、実機POS_HOLD検証を機に2026年promotionで現行機に昇格。レイヤード構成の旧ファーム `firmware/vehicle_old` は 2026-09-13 に削除）のチューニング可能なパラメータ（PIDゲイン・ESKF設定等）は、`firmware/vehicle/components/sf_core/params.cpp` 内の `table[]`（名前・変数・既定値/最小/最大/変更コールバックを結ぶ明示テーブル）を Single Source of Truth（SSOT）として記載している。GPIOピン割当やタスク優先度等の**変更しない**固定定数は別途 `firmware/vehicle/main/config.hpp` にある（本ドキュメントでは扱わない）。

### 対象読者

- シミュレータを使用・改良する開発者
- ファームウェアの制御パラメータを確認・調整する開発者
- 制御系を設計する学生・研究者
- モデルパラメータの根拠を確認したい人

### PID 表記の違い

シミュレータとファームウェアでは PID ゲインの表記形式が異なる。

| 項目 | シミュレータ | ファームウェア |
|------|------------|--------------|
| 表記形式 | Kp / Ki / Kd | Kp / Ti / Td |
| 名称 | 標準形式 | 時定数形式 |

ファームウェアの時定数形式の伝達関数：

```
C(s) = Kp × (1 + 1/(Ti·s) + Td·s / (η·Td·s + 1))
```

標準形式との変換関係：

| 変換 | 式 |
|------|-----|
| Ki → Ti | Ti = Kp / Ki |
| Kd → Td | Td = Kd / Kp |
| Ti → Ki | Ki = Kp / Ti |
| Td → Kd | Kd = Kp × Td |

η は不完全微分フィルタ係数（デフォルト 0.125）。微分項の高周波ゲインを 1/η に制限する。

### 参照ファイル

#### シミュレータ

VPython版（`simulator/vpython/`）とSILS/Genesis版が並存する（`simulator/README.md` 参照）。2026-01-15のディレクトリ再編で `simulator/core/` 等は `simulator/vpython/core/` 等へ移動済み。

| モジュール | ファイルパス |
|-----------|-------------|
| 機体ダイナミクス（VPython） | `simulator/vpython/core/dynamics.py` |
| モーター・プロペラ（VPython） | `simulator/vpython/core/motors.py` |
| 剛体物理（VPython） | `simulator/vpython/core/physics.py` |
| 空気力学（VPython） | `simulator/vpython/core/aerodynamics.py` |
| IMUセンサ（VPython） | `simulator/vpython/sensors/imu.py` |
| 気圧センサ（VPython） | `simulator/vpython/sensors/barometer.py` |
| モーターミキサー（VPython） | `simulator/vpython/control/motor_mixer.py` |
| SILSプラント（物理モデル、MuJoCo） | `simulator/sils/plant/plant.hpp` |
| SILSモデル定義（MuJoCo XML） | `simulator/sils/models/stampfly.xml` |
| Genesisモータモデル | `simulator/genesis/motor_model.py` |

#### ファームウェア

| モジュール | ファイルパス |
|-----------|-------------|
| パラメータ設定（SSOT、可変値） | `firmware/vehicle/components/sf_core/params.cpp` |
| 固定定数（GPIO・タスク優先度等） | `firmware/vehicle/main/config.hpp` |
| カスケードPID（レート/姿勢/高度/位置 全段） | `firmware/vehicle/components/sf_controller_pid/pid_controller.cpp` |
| ESKF | `firmware/vehicle/components/sf_estimator_eskf/include/eskf_estimator.hpp` |
| PIDコア | `firmware/vehicle/components/sf_controller_pid/include/pid.hpp` |
| 制御割当（ミキサー＋モーター曲線） | `firmware/vehicle/components/sf_actuator/actuator.cpp` |

## 2. 機体パラメータ

### 質量特性

| パラメータ | 記号 | シミュレータ | ファームウェア | 単位 | 備考 |
|-----------|------|------------|--------------|------|------|
| 機体質量 | m | 0.037 | 0.037 | kg | バッテリー込み |
| Roll慣性モーメント | Ixx | 11.5×10⁻⁶ | - | kg·m² | 部品の STL と実測質量からの試算値（2026-11-23。旧: 2点吊り法 9.16×10⁻⁶） |
| Pitch慣性モーメント | Iyy | 15.3×10⁻⁶ | - | kg·m² | 部品の STL と実測質量からの試算値（2026-11-23。旧: 2点吊り法 13.3×10⁻⁶） |
| Yaw慣性モーメント | Izz | 22.6×10⁻⁶ | - | kg·m² | 部品の STL と実測質量からの試算値（2026-11-23。旧: 2点吊り法 20.4×10⁻⁶） |

> **注記（2026-07-24統一済み）:** ファームウェアの機体質量 0.037 kg は高度制御の重力補償（`sf_controller_pid`, `PidController::kMassG` = 0.037×9.80665）で使用される。0.035→0.037への変更は2026-03-31、実測重量（36.8g）に合わせた修正（コミット `43841314` "fix(control): update vehicle mass to 37g for accurate hover thrust"）で、`analysis/reports/param_correction_impact_20260715.md`（撤回・削除済み 2026-08-03）も実測36.8gとして確認済み（変更不要と結論）。シミュレータの 0.035 kg はこの実測反映前の設計値のまま同期されていなかった（個体差ではなくシミュレータ側の更新漏れ）が、2026-07-24に `tools/sysid/defaults.py`・`simulator/genesis/motor_model.py`・`simulator/vpython/scripts/run_sim.py`・`lib/stampfly_edu` フォールバック・URDF（`simulator/shared/assets/meshes/parts/`）を含め全箇所を 0.037 kg へ統一し、ファームウェアと一致した。

### 機体形状

```
               Front
          FL (M4)   FR (M1)
             ╲   ▲   ╱
              ╲  │  ╱
               ╲ │ ╱
                ╲│╱
                 ╳         ← Center
                ╱│╲
               ╱ │ ╲
              ╱  │  ╲
             ╱   │   ╲
          RL (M3)    RR (M2)
                Rear
```

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| モーター間距離（対角） | 0.065 | m | 2 × アーム長 |
| アーム長（中心→モーター） | 0.0325 | m | √(x² + y²) = 0.023 × √2 |
| モーメントアーム | 0.023 | m | X/Y座標オフセット（= アーム長/√2） |
| モーター高さ（重心から） | 0.005 | m | |

### 空気抵抗

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| 並進抗力係数 | 0.1 | - | F_drag = 0.1 × v² |
| 回転抗力係数 | 1×10⁻⁵ | - | τ_drag = 1e-5 × ω² |
| 空気密度 | 1.225 | kg/m³ | 標準大気 |

## 3. モーター・プロペラパラメータ

<!-- AUTO-GENERATED:params BEGIN -->
> 以下は `control/models/stampfly_physical.yaml`（Single Source of Truth）から `sf params generate` が生成した確定値の一覧である。手編集しないこと。SILS プラントの推進系（`bench_2026_10_15`、2026-10-15 のベンチ実測。駆動回路の等価出力抵抗 R_out(D) の表は同ファイルにあり、プラントは D·V でなく R_out を介して電流を求める）と、ファームの推力→duty 換算の定数（`flight_anchored_motor_curve`）を別々に示す。旧セット `measured_2026_07` は SILS プラントについては置き換え済みで、独自の D·V 駆動モデルを持つ Genesis・VPython 等が移行までなお参照する（本節の下の手書き表）。

| 記号 | パラメータ | 値 | 単位 | 実測日 | 方法 |
|---|---|---|---|---|---|
| mass | 機体質量 | 0.037 | kg | 2026-03-31 | - |
| Ixx | Roll慣性モーメント | 1.15×10⁻⁵ | kg·m² | 2026-11-23 | - |
| Iyy | Pitch慣性モーメント | 1.53×10⁻⁵ | kg·m² | 2026-11-23 | - |
| Izz | Yaw慣性モーメント | 2.26×10⁻⁵ | kg·m² | 2026-11-23 | - |
| arm_offset | モーメントアーム | 0.023 | m | unknown | - |
| Ke | 逆起電力定数（SILS プラント） | 5.905×10⁻⁴ | V·s/rad | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（開回路EMF） |
| Kt | トルク定数（SILS プラント） | 5.905×10⁻⁴ | N·m/A | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（Ke と同値） |
| Cq | トルク係数（SILS プラント） | 3.38×10⁻¹¹ | N·m/(rad/s)² | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15） |
| Ct | 推力係数（SILS プラント） | 7.6×10⁻⁹ | N/(rad/s)² | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（推力は秤で計測） |
| J | ロータ慣性（SILS プラント） | 1.54×10⁻⁸ | kg·m² | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（プロペラ込みのロータ慣性） |
| I0a | 無負荷電流・定数部（SILS プラント） | 0.0443 | A | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（無負荷電流の定数部） |
| I0b | 無負荷電流・ω² 部（SILS プラント） | 2.915×10⁻⁹ | A/(rad/s)² | 2026-10-15 | ベンチ実測（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（無負荷電流の ω² 部） |
| C_C | 還流コンデンサ（SILS プラント） | 1×10⁻⁷ | F | 2026-10-15 | 基板の部品定数（2026-10-15、公開リポジトリ stampfly-motor-autotest の data/2026-10-15）（R_out 表の前提） |
| f_pwm | PWM 周波数（SILS プラント） | 150000 | Hz | 2026-10-15 | 基板の PWM 周波数（情報用） |
| η | 推力効率（SILS プラント） | 0.976 | - | 2026-10-31 | 飛行ログのホバー釣り合いから決定（η = m·g / Σ_i T(D_i, V)、9 本・299 サンプル） |
| Ct_gauge | 推力ゲージ係数（ファーム） | 1×10⁻⁸ | N/(rad/s)² | 2026-10-30 | ファームの換算が使う推力ゲージ係数（actuator.cpp の MOTOR_CT）。2026-08-03 の暫定採用値 |
| κ | トルク/推力比（ファーム） | 4.1×10⁻³ | m | 2026-08-03 | ファームのミキサー B^-1 が使うトルク/推力比（actuator.cpp の KAPPA）= Cq/Ct の丸め不要の値 |
| Am | 2次係数（ファーム） | 6.037×10⁻⁸ | V/(rad/s)² | 2026-08-22 | - |
| Bm | 1次係数（ファーム） | 6.699×10⁻⁴ | V/(rad/s) | 2026-08-22 | - |
| Cm | 定数項（ファーム） | 0.0153 | V | 2026-08-22 | - |
<!-- AUTO-GENERATED:params END -->

### モーター配置と回転方向

| モーター | 位置 | X座標 (m) | Y座標 (m) | 回転方向 |
|---------|------|-----------|-----------|----------|
| M1 (FR) | 前右 | +0.023 | +0.023 | CCW |
| M2 (RR) | 後右 | -0.023 | +0.023 | CW |
| M3 (RL) | 後左 | -0.023 | -0.023 | CCW |
| M4 (FL) | 前左 | +0.023 | -0.023 | CW |

### モーター電気特性

| パラメータ | 記号 | 値 | 単位 | 測定方法 |
|-----------|------|-----|------|----------|
| 巻線抵抗 | Rm | 0.593 | Ω | 論文 Foster 同定値（NanoVNA 実測）（2026-07-15、下記注記参照） |
| 巻線インダクタンス | Lm | 1.0×10⁻⁶ | H | LCRメータ測定 |
| 回転子慣性モーメント | Jmp | 1.375×10⁻⁸ | kg·m² | 実測（プロペラ写真デジタイズ+画素積分＋コーストダウン、2026-07-15確定）。旧値(参考): 2.01×10⁻⁸（形状・重量から推定、〜2026-07-14） |

> **注記（2026-07-24決着）:** 巻線抵抗 Rm はかつて 0.34Ω（本表旧値、旧LCRメータ実測）・0.593Ω（`tools/sysid/defaults.py`、論文 NanoVNA 実測の Foster 同定値（Rs））・0.63Ω（`simulator/vpython/core/motors.py`、visual simulator旧初期値）の3値が並立していたが、先生決定（コミット `9a656a9f` 2026-07-15）により **0.593Ω（論文 NanoVNA 実測の Foster 同定値（Rs））に統一**した。旧2値は競合する実測ではなく、0.34は別個体の疑いがある旧LCR値、0.63はvpython側の反映漏れだった単純な更新漏れと判明している（`analysis/reports/param_correction_impact_20260715.md` §F1、撤回・削除済み 2026-08-03）。genesis/vpython のモータモデルは下記「派生パラメータ」の Km・Dm を Rm から `Cq·Rm/Am` 等の式で導出する自己整合構造のため、Rm の値によらず定常特性（ホバー電圧・ホバーω）は代数的に不変であることを数値検証済み（Rmがモデルの定常方程式から完全にキャンセルする）。
>
> **追記（2026-07-29 飛行内ドリフトの発見、帰属は未確定）:** 飛行ログ解析（`analysis/scripts/thermal_ident_study_20260729/`、撤回・削除済み 2026-08-03）で、ホバー必要電圧が飛行中に約+0.16V 上昇し、休止ペア試験（同一電池・30〜37秒の地上休止で冷間値へリセット、n=2）により「休止で回復する状態量＝駆動経路のどこかの発熱」が有力と判別された（電池内部抵抗は負の温度係数のため消去）。**ただし発熱箇所の帰属は未確定**——巻線Rm・FETオン抵抗・配線・ブラシ接触抵抗はホバー1点の観測では区別できず、「全ドリフトがRm」と仮定した場合の逆算値（Rm_cold≈0.36Ω・Rm_hot≈0.52Ω）はモデル依存の参考値である。旧0.34Ω=冷間説は示唆的な符合にとどまる。なお採用値0.593Ωは、NanoVNA 実測（10 kHz–1 MHz）に150 kHz 付近を重視して合わせた Foster モデルの直列抵抗 Rs という同定パラメータであり、冷間の直流測定値ではないため、冷間 Rm の値を確認も否定もできない（根拠: 開発者の手元の測定記録（モータのインピーダンスの測定））。判別にはベンチでの直流（4端子法）による冷間/温間再測定が必要。採用値0.593Ωの決定自体は維持。

### 回転数-電圧特性

電圧 V と角速度 ω の関係は以下のモデルで記述される：

```
V = Am × ω² + Bm × ω + Cm
```

| パラメータ | 記号 | 値 | 単位 | 備考 |
|-----------|------|-----|------|------|
| 2次係数 | Am | 5.39×10⁻⁸ | V/(rad/s)² | 実験同定（`legacy_motor_curve`、生の同定記録） |
| 1次係数 | Bm | 6.33×10⁻⁴ | V/(rad/s) | 実験同定（`legacy_motor_curve`、生の同定記録） |
| 定数項 | Cm | 1.53×10⁻² | V | 実験同定（`legacy_motor_curve`、生の同定記録） |

> **注記（2026-08-22追加）:** 上表は `legacy_motor_curve`（実験同定の生値、`control/models/stampfly_physical.yaml` 参照）であり、実測記録として保存されている。**ファームウェア（`sf_actuator/actuator.cpp` の `MOTOR_AM`/`MOTOR_BM`/`MOTOR_CM`）は 2026-08-22 以降、下表の flight-anchored 値を使用しており、上表の値をそのまま実機の係数として読んではならない。**

| パラメータ | 記号 | 値 | 単位 | 備考 |
|-----------|------|-----|------|------|
| 2次係数（ファーム採用値） | Am | 6.0368×10⁻⁸ | V/(rad/s)² | `flight_anchored_motor_curve`。legacy Am×1.12 |
| 1次係数（ファーム採用値） | Bm | 6.699042×10⁻⁴ | V/(rad/s) | `flight_anchored_motor_curve`。legacy Bm×√1.12 |
| 定数項（ファーム採用値） | Cm | 1.53×10⁻² | V | `flight_anchored_motor_curve`。legacy Cm と同一（畳み込みで不変） |

> **導出（2026-08-22）:** これまで実機がホバーするには、上の legacy 曲線に加えて別途 `hover.thrust_corr = 1.12`（実飛行で計測）を掛ける必要があった——理想モータ曲線が推力を過大評価するためである。つまり実飛行で検証されていたのは「legacy 曲線 + corr 1.12」という組み合わせ全体であり、これを1つの曲線に畳み込み、`hover.thrust_corr` を本来の意味（個体差トリム、既定=1.0）に戻した。corr を 1.12→1.0 にしても同じ duty（同じ推力 T）を出すには ω_new = ω_legacy/√1.12 が必要で、V = Am·ω²+Bm·ω+Cm に代入すると Am_new = Am_legacy×1.12、Bm_new = Bm_legacy×√1.12、Cm_new = Cm_legacy（変更なし）とすれば全推力域で厳密に V_new(ω_new) = V_legacy(ω_legacy) が成立する。**この畳み込みは新しい物理を主張するものではなく、飛行実証済みの写像を1箇所に集約しただけである。** legacy 曲線の値自体は実験同定の記録として変更していない。SSOT: `control/models/stampfly_physical.yaml` の `calibration_sets.flight_anchored_motor_curve`。
>
> **重要な注記:** 本表（ファームの静的曲線）は `legacy_motor_curve` ファミリの代数的言い換え（Am=Rm·Cq/Km 等、下記「派生パラメータ」参照）であるのに対し、SILS プラントの ODE（`plant.hpp`）は下記「推力・トルク特性」表の `measured_2026_07` ファミリを使っている。両者は**別のモータを記述しており**、ホバー点で約1.252倍の推力差がある（新プロペラでの V-ω-T 同時計測が存在しないため、どちらが実体かは未決着——バックログ#3）。

### 推力・トルク特性

| パラメータ | 記号 | 値 | 単位 | 備考 |
|-----------|------|-----|------|------|
| 推力係数 | Ct | 1.00×10⁻⁸ | N/(rad/s)² | T = Ct × ω²。暫定採用値（2026-08-03、同径プロペラの過去実測＋理論シミュレーション整合、ベンチでのV-ω-T同時計測待ち）。2026-07-15のthrust stand実測値は新プロペラでの有効な同時計測を欠くため撤回 |
| トルク係数 | Cq | 4.10×10⁻¹¹ | N·m/(rad/s)² | Q = Cq × ω²。2026-07-15実測（コーストダウン、確定）。旧値(参考): 9.71×10⁻¹¹ (〜2026-07-14) |
| トルク/推力比 | κ | 4.10×10⁻³ | m | κ = Cq/Ct（丸め不要、厳密値）。2026-08-03改定（Ct撤回に伴う再スケール）。2026-07-17〜2026-08-02は撤回済みthrust stand Ct由来のκを採用していた。旧値(参考): 9.71×10⁻³ (〜2026-07-16) |

> **注記（2026-08-03更新）:** Ct は2026-07-15のthrust stand実測値（撤回済み）に代わり、暫定採用値 1.00×10⁻⁸ を採用した。ファームウェア（`sf_actuator/actuator.cpp` の `MOTOR_CT`）・SILSプラント（`simulator/sils/plant/plant.hpp`）とも本値で一致しており、`docs/architecture/simulation-policy.md` §6 バックログ#3（ファームCt切替）は本改定により解消した（以前のような「ファームウェアのみ旧値のまま保留」という状態はなくなった）。κ = Cq/Ct = 4.10×10⁻³ への改定に伴い、ファームウェアは `rate.yaw.kp`・`rate.yaw.max_torque` を旧κとの比（4.10/6.12 ≈ 0.6699）で同率再スケールしており、閉ループのデューティ出力は改定前後で恒等（飛行挙動は不変）。本文書とファームウェア/SILS実装の整合は `sf params check` コマンドで機械的に検査できる。

### 派生パラメータ

モデルから導出されるパラメータ：

| パラメータ | 記号 | 計算式 | 値 |
|-----------|------|--------|-----|
| 逆起電力定数 | Km | Cq×Rm/Am（式）／直接実測 | 採用値: **5.682×10⁻⁴ V/(rad/s)**（直接実測、2026-07-16確定、コーストダウン開回路EMF・SCPI公式換算）†† |
| 粘性摩擦係数 | Dm | (Bm - Cq×Rm/Am)×(Cq/Am) | 1.38×10⁻⁷ N·m·s/rad（新Cq=4.10×10⁻¹¹, Rm=0.593, Am=5.39×10⁻⁸, Bm=6.33×10⁻⁴ で計算） |
| 静止摩擦 | Qf | Cm×Cq/Am | 計算値 |

†† Km は式 Cq×Rm/Am でも参考計算できるが、新Cq=4.10×10⁻¹¹・Rm=0.593 に上表の Am=5.39×10⁻⁸ を代入した 4.51×10⁻⁴ V/(rad/s) は直接実測 5.682×10⁻⁴ と約20.6%ずれる。**この乖離は解明済み（2026-07-26）**: 上表の Am/Bm/Cm は独立実測ではなく**旧電気系ファミリ（Rm=0.34, Km=6.125×10⁻⁴, Cq=9.71×10⁻¹¹, Dm=3.69×10⁻⁸, Qf=2.76×10⁻⁵）の代数的な言い換え**である（検算: Am=Rm·Cq/Km=5.390×10⁻⁸、Bm=Rm·Dm/Km+Km=6.330×10⁻⁴、Cm=Rm·Qf/Km=1.532×10⁻²——3値とも上表と厳密一致）。新ファミリの Cq・Rm と旧ファミリの Am を混ぜて計算したため合わないだけで、直接実測 Km への疑義は無い。新ファミリで整合する Am は Rm·Cq/Km=4.28×10⁻⁸ となる見込みで、Am/Bm/Cm・Dm/Qf の新ファミリへの再導出はバックログ#3（3点セット再較正）の一部として行う。採用値は直接実測の 5.682×10⁻⁴ とする（`tools/sysid/defaults.py` の `_KM_VALUE` と一致）。なお `tools/sysid/inertia.py`・`tools/sysid/defaults.py` の Dm リテラル値（3.69×10⁻⁸）は上式とは異なる独立の値のまま残っており（本タスクの決定事項に含まれず今回は変更していない）、現在どちらも実際の推力・トルク計算（Ct・Cq・kappa 経由）には使われていない参考値である。

### ホバリング条件

機体重量 0.035 kg（旧モータ曲線例。下記注記参照）× 9.81 m/s² = 0.343 N を4モーターで分担：

| 条件 | 値 | 単位 |
|------|-----|------|
| 1モーターあたり推力 | 0.0858 | N |
| ホバリング角速度 | 約2930 | rad/s |
| ホバリング電圧 | 約2.1 | V |

> **注記（2026-08-03更新）:** 上表は firmware 基準の説明として、旧モータ曲線由来の Ct=1.00×10⁻⁸・m=0.035kg を使った参考計算を据え置いている。2026-07-26〜2026-08-02の期間は、SILSプラント（`plant.hpp`）が2026-07-15のthrust stand実測値（撤回済み）に基づく別のCtへ切替えており、ファームウェア（`sf_actuator/actuator.cpp` の `MOTOR_CT`）と数値が一時的に乖離していた。2026-08-03のCt撤回・再改定により、**ファームウェアとSILSプラントは再び Ct=1.00×10⁻⁸ で一致**した（`docs/architecture/simulation-policy.md` §6 バックログ#3はこれにより解消）。なお質量は2026-07-24にシミュレータ側も実測値0.037kgへ統一済み——上表の m=0.035kg はこの旧Ct計算例に限った歴史的な参考値であり、現在のシミュレータ既定質量ではない（現在の既定は§2「質量特性」参照）。ホバリング電圧はCtに依存しない実測値のためそのまま有効。

## 4. センサパラメータ

### IMU (BMI270)

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| サンプルレート | 400 | Hz | |
| ジャイロフルスケール | 2000 | deg/s | 設定可能: 125/250/500/1000/2000 |
| 加速度フルスケール | 8 | g | 設定可能: 2/4/8/16 |
| ジャイロ分解能 | 16 | bit | |
| 加速度分解能 | 16 | bit | |
| ジャイロノイズ密度 | 0.007 | deg/s/√Hz | データシート値 |
| 加速度ノイズ密度 | 120 | µg/√Hz | データシート値 |
| バイアス不安定性（ジャイロ） | 0.1 | deg/s | |
| バイアス不安定性（加速度） | 0.002 | g | |

### 気圧計 (BMP280)

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| 気圧分解能 | 0.16 | Pa | X16オーバーサンプリング時 |
| 温度分解能 | 0.01 | °C | |
| 気圧ノイズ | 1.3 | Pa RMS | X16オーバーサンプリング時 |
| 温度ノイズ | 0.005 | °C | |
| 基準海面気圧 | 101325 | Pa | 標準大気 |

### 物理定数

| 定数 | 記号 | シミュレータ | ファームウェア | 単位 | 備考 |
|------|------|------------|--------------|------|------|
| 重力加速度 | g | 9.80665 | 9.81 | m/s² | シミュレータは精密値、FWは簡易値 |
| 空気モル質量 | M | 0.0289644 | - | kg/mol | 気圧高度計算用 |
| 気体定数 | R | 8.31447 | - | J/(mol·K) | 気圧高度計算用 |
| 温度減率 | L | 0.0065 | - | K/m | 気圧高度計算用 |

## 5. シミュレータ制御パラメータ

### モーターミキサー

```
m1 = throttle + scale × (-roll + pitch + yaw)   # FR (M1)
m2 = throttle + scale × (-roll - pitch - yaw)   # RR (M2)
m3 = throttle + scale × (+roll - pitch + yaw)   # RL (M3)
m4 = throttle + scale × (+roll + pitch - yaw)   # FL (M4)
```

| パラメータ | 値 | 備考 |
|-----------|-----|------|
| 出力スケール | 0.0676 | 0.25/3.7 |
| アイドル出力 | 0.05 | ARM時スロットル0で5% |
| 最大推力/モーター | 0.15 N | 推定値 |

### PIDゲイン（シミュレータデフォルト）

> **注記:** シミュレータは標準形式（Kp/Ki/Kd）を使用する。ファームウェアの時定数形式との変換は「PID 表記の違い」節を参照。

#### 姿勢制御（角度→角速度）

| 軸 | Kp | Ki | Kd |
|----|-----|-----|-----|
| Roll | 5.0 | 1.0 | 0.0 |
| Pitch | 5.0 | 1.0 | 0.0 |
| Yaw | 0.5 | 0.01 | 0.0 |

#### 角速度制御（角速度→電圧）

| 軸 | Kp | Ki | Kd |
|----|-----|-----|-----|
| Roll rate | 0.2 | 10.0 | 0.002 |
| Pitch rate | 0.2 | 10.0 | 0.002 |
| Yaw rate | 1.0 | 2.0 | 0.001 |

#### 高度制御

| Kp | Ki | Kd |
|-----|-----|-----|
| 10.0 | 5.0 | 5.0 |

### 制御タイミング

| パラメータ | 値 | 単位 |
|-----------|-----|------|
| シミュレーション刻み | 0.001 | s (1 kHz) |
| 制御周期 | 0.01 | s (100 Hz) |
| バッテリー電圧（公称） | 3.7 | V |

## 6. 外乱モデル

シミュレーションでは以下の外乱を付加可能：

| パラメータ | デフォルト値 | 単位 | 備考 |
|-----------|-------------|------|------|
| モーメント外乱（L） | 4.4×10⁻⁶ | N·m | 正規分布σ |
| モーメント外乱（M） | 4.4×10⁻⁶ | N·m | 正規分布σ |
| モーメント外乱（N） | 4.0×10⁻⁶ | N·m | 正規分布σ |
| 力外乱（X, Y, Z） | 1×10⁻⁶ | N | 正規分布σ |

## 7. ファームウェア制御パラメータ

ファームウェアのチューニング可能パラメータは `firmware/vehicle/components/sf_core/params.cpp` の `table[]`（SSOT）で一元管理されている。パラメータ名は `<カテゴリ>.<サブカテゴリ>.<項目>` のドット区切り（例: `rate.roll.kp`）で、CLI `param get/set/save` から参照・変更できる。GPIOピン割当やタスク優先度等の固定定数は別ファイル `firmware/vehicle/main/config.hpp` にあり、本節では扱わない。
PID は時定数形式（Kp/Ti/Td）を使用する（「PID 表記の違い」節参照）。**物理単位（出力=トルク[Nm]・力[N]）が唯一のモードであり、コンパイルスイッチ（旧`USE_PHYSICAL_UNITS`のようなもの）や電圧出力のレガシーモードは存在しない。**

### レート制御

パラメータ名前空間: `rate.*`（`sf_controller_pid` のカスケードPID、出力は `sf_actuator` のB⁻¹ミキサー向け物理トルク [Nm]）

| 軸 | Kp [Nm/(rad/s)] | Ti [s] | Td [s] |
|----|-----------------|--------|--------|
| Roll | 1.00×10⁻³ | 0.7 | 0.002 |
| Pitch | 1.43×10⁻³ | 0.7 | 0.025 |
| Yaw | 8.03×10⁻⁴ | 0.8 | 0 |

不完全微分フィルタ係数: η = 0.125（`sf_controller_pid/include/pid.hpp` の固定値、パラメータ化されていない）

> **注記:** 上表は `params.cpp` の既定値（2027-01-01 に確認）。ロールは飛行中の手動調整、ピッチは 2026-06-27 の実機検証、ヨーは D 項を 0 にした 2026-11-22 の見直しによる。

### 姿勢制御

パラメータ名前空間: `attitude.*`

| 軸 | Kp [(rad/s)/rad] | Ti [s] | Td [s] |
|----|-----------------|--------|--------|
| Roll | 5.0 | 2.0 | 0.04 |
| Pitch | 5.0 | 2.0 | 0.04 |

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| 姿勢ループ出力上限 | 3.0 | rad/s | 角速度指令の上限（`max_att_rate_sp_`、固定値） |
| η | 0.125 | - | 不完全微分フィルタ係数（固定値） |

#### 姿勢トリム・ヘディングホールド（新規）

| パラメータ | 既定値 | 範囲 | 備考 |
|-----------|-------|------|------|
| `attitude.roll.trim` | 0.0 rad | ±0.1 | 平衡傾き（`sf trim analyze` で飛行同定、オンボード自動学習あり） |
| `attitude.pitch.trim` | 0.0 rad | ±0.1 | 同上 |
| `attitude.trim.learn` | 1（有効） | 0/1 | オンボード自動トリム学習の有効/無効 |
| `attitude.yawhold.kp` | 3.0 | 0〜10 | ヘディングホールドPゲイン（0で無効） |
| `attitude.yawhold.rate_max` | 2.0 rad/s | 0.1〜5 | ヘディング補正レート上限 |

### 高度制御

パラメータ名前空間: `altitude.*`（PIのみ、Tdなし）

| パラメータ | 値 | 単位 |
|-----------|-----|------|
| 機体質量（`kMassG` 計算用） | 0.037 | kg |
| 重力加速度 | 9.80665 | m/s² |

#### 高度 PID（位置→速度）

| Kp | Ti [s] | OutputMax [m/s] | 備考 |
|-----|--------|-----------------|------|
| 0.85 | 7.0 | 0.5（`altitude.climb_rate`） | 下降レート上限は別パラメータ `altitude.descent_rate`（既定 0.5 m/s）。Kp は 2026-11-23 に 0.45 から変更（下の注記） |

#### 速度 PID（速度→推力補正）

| Kp | Ti [s]（上昇・着陸） | Ti [s]（保持中、`altitude.vel.ti_hover`） | OutputMax [N] |
|-----|--------|--------|---------------|
| 0.12 | 2.5 | 2.0 | 0.15 |

> **注記（2026-11-23、高さのゲインを 3 つ変更）:** `altitude.alt.kp` 0.45 → 0.85、`altitude.vel.kp` 0.1 → 0.12、`altitude.vel.ti_hover` 2.5 → 2.0。下向き ToF（高さの距離センサ）のヒストグラム併合を切った（読みの遅れが約 220 ms → 約 50〜75 ms）のと対の値である。**併合ありのままでこの値を使うと位相余裕が 28 度まで下がる**（モデルでの見積もり）。併合の設定は `VL53L3CXWrapper::Config::histogram_merge_enabled`（`defaultBottom()` は `false`）。保存済みの値は新しい既定に置き換わらない（`param save` は全パラメータを書く。着陸が地上で終わるときの自動保存も全件を書く）ため、古い機体では `param set` 3 つと `param save` が要る。根拠と未確認の点は `firmware/vehicle/docs/detailed_design.md` §4「高さの制御のゲイン」。

#### ホバー推力フィードフォワード（新規）

| パラメータ | 既定値 | 範囲 | 備考 |
|-----------|-------|------|------|
| `hover.thrust_corr` | 1.12 | 0.5〜2.0 | モータ曲線が実機推力を約12%過大に見積もる分の補正係数（飛行実測） |
| `hover.thrust.learn` | 1（有効） | 0/1 | オンボード自動ホバー推力学習（着陸時にNVS保存） |

### 位置制御

パラメータ名前空間: `position.*`（PIのみ、Tdなし）

#### 位置 PID（位置→速度）

| Kp | Ti [s] | OutputMax [m/s] |
|-----|--------|-----------------|
| 0.4 | 5.0 | 1.0 |

#### 速度 PID（速度→水平加速度）

| Kp | Ti [s] | OutputMax [m/s²] | 備考 |
|-----|--------|-------------------|------|
| 3.0 | 2.0 | ≈1.71（= g × 傾き上限10°） | 出力は水平加速度。傾き角へは g で除算（POS_HOLD傾き上限10°でクランプ） |

> **注記:** 上記は2026-06-22の実機POS_HOLD飛行を経て再調整された値（初期値 pos.kp=1.0/vel.kp=0.3 から変更）。実機では「傾き指令→実測水平速度」の実効ゲインが理論値の約0.4倍しかなく、内側（速度）ループの権限を引き上げ外側（位置）ループを遅くすることで、成長する発散振動を解消した。

| パラメータ | 既定値 | 範囲 | 備考 |
|-----------|-------|------|------|
| `position.stick_vel` | 0.4 m/s | 0.05〜2.0 | POS_HOLDスティック再配置（倒して動かし、離して保持）の速度スケール |

### ESKF パラメータ

パラメータ名前空間: `eskf.*`

#### プロセスノイズ

| パラメータ | 値 | 備考 |
|-----------|-----|------|
| `eskf.process.gyro_noise` | 0.009655 | ジャイロ測定ノイズ |
| `eskf.process.accel_noise` | 0.3 | 加速度測定ノイズ |
| `eskf.process.gyro_bias` | 0.000013 | ジャイロバイアスランダムウォーク |
| `eskf.process.accel_bias` | 0.0001 | 加速度バイアスランダムウォーク |
| `eskf.bias.gyro_dev_max` | 0.03 rad/s | ジャイロバイアス偏差クランプ（起動校正値からの許容偏差） |

#### 観測ノイズ

| パラメータ | 値 | 備考 |
|-----------|-----|------|
| `eskf.obs.baro_noise` | 0.1 | 気圧高度 |
| `eskf.obs.tof_noise` | 0.01 | ToF測距 |
| `eskf.obs.mag_noise` | 1.0 | 地磁気 |
| `eskf.obs.flow_noise` | 0.30 | オプティカルフロー |
| `eskf.obs.accel_att_noise` | 1.2 | 加速度ベース姿勢 |
| `eskf.obs.accel_att_lpf` | 30.0 Hz | 加速度ベース姿勢の重力基準ローパス（機体振動除去） |

> **注記:** 上記は複数回のチューニングを経た現在値であり、初期設計時の値（例: accel_noise=0.062885、accel_att_noise=0.06）から大きく変わっている。特に `accel_att_noise` はχ² 判定（カイ二乗判定）過剰棄却の原因を除く修正を経て 0.06 → 0.8 → 1.2 と改定された。

#### センサ有効/無効

| パラメータ | 既定値 | 備考 |
|-----------|-------|------|
| `eskf.use_tof` | 1（有効） | |
| `eskf.use_flow` | 1（有効） | |
| `eskf.use_baro` | 0（無効） | 鉛直はToF専用（設計方針、気圧は不使用） |
| `eskf.use_mag` | 0（無効） | |
| `eskf.use_uwb` | 0（無効） | UWB 測位の水平位置。`CONFIG_SF_ENABLE_UWB` のビルドだけにある（`docs/plans/uwb-positioning.md`）。観測ノイズは `eskf.obs.uwb_noise`（0.15 m、暫定値） |

#### 前方 ToF のヒストグラム併合

| パラメータ | 既定値 | 範囲 | 備考 |
|-----------|-------|------|------|
| `tof.front.hist_merge` | 0（併合なし） | 0/1 | 1 = 併合あり。起動時に 1 回だけ読むので、`param set` → `param save` → 再起動で有効。併合なしは約 1.8 m まで、併合ありは 3 m まで測れるが、ゆっくりの動きで読みが約 0.2 秒古くなる。下向き ToF は併合なしの固定 |

#### 判定しきい値

観測ごとに自由度別のχ²閾値を持つ旧方式から、以下の方式へ再設計されている:

| パラメータ | 値 | 備考 |
|-----------|-----|------|
| `eskf.gate.mahalanobis` | 15.0 | 汎用マハラノビス距離判定 |
| `eskf.gate.tof_abs_innov` | 0.15 m | ToF の絶対イノベーション判定（超えた読みは棄却）。2026-12-23 に `eskf.gate.tof_innov`（既定 0.5 m）から改名・既定値変更。旧名で保存された値は読み込まれない。互いに一致する棄却が 0.3 s 続くと取り込み直し（`firmware/vehicle/docs/detailed_design.md` §3 注 12） |
| `eskf.gate.baro_innov` | 0.5 m | 気圧イノベーションクランプ |
| `eskf.gate.flow_clamp` | 0.3 | オプティカルフローイノベーションクランプ |
| `eskf.gate.flow_squal` | 10 | オプティカルフロー品質（SQUAL）最小閾値 |
| `eskf.gate.uwb_innov` | 0.5 m | UWB 測位値の距離の判定（`CONFIG_SF_ENABLE_UWB` のビルドだけ。暫定値） |
| `eskf.gate.uwb_step` | 0.02 m | UWB 測位値 1 つで位置を動かす量の上限（同上） |
| `uwb.anchor.count` | 0 | 機体で測る UWB アンカーの数（0〜8。0 は測らない）。記録専用。起動時だけ読む。アンカー N（1〜8）ごとに `uwb.anchorN.addr`（無線のアドレス、既定 N+1）・`.x`・`.y`・`.z`（部屋座標 [m]）・`.delay`（距離から引く長さ [m]） |
| `uwb.fixed_height` | 0 m | アンカーから z が決まらないときに使う高さ（部屋座標。同上） |
| `eskf.att.chi2_gate` | 7.81 | 加速度ベース姿勢更新専用のχ²閾値（自由度3、旧ACCEL_ATT閾値を継承） |
| `eskf.att.k_adaptive` | 10.0 | 加速度ベース姿勢の適応ゲイン |
| `eskf.att.corr_clamp` | 0.05 rad | 加速度ベース姿勢補正クランプ |

#### 加速度補償姿勢推定（POS_HOLD向け、新規）

α-βフロー加速度トラッカーで姿勢推定を補償する機構（旧設計にはない）:

| パラメータ | 既定値 | 備考 |
|-----------|-------|------|
| `eskf.accel_comp.enable` | 1（有効） | |
| `eskf.accel_comp.alpha` | 0.2 | |
| `eskf.accel_comp.beta` | 0.02 | |
| `eskf.accel_comp.max` | 5.0 | 補償クランプ |

### LPF・ノッチフィルタ

現行の `firmware/vehicle` には、旧設計にあった汎用IMU LPF（ACCEL_CUTOFF_HZ / GYRO_CUTOFF_HZ）やジャイロノッチフィルタに相当するコンポーネント・パラメータ（旧 `sf_algo_filter`）は存在しない。ESKF内の加速度ベース姿勢専用ローパス（上記 `eskf.obs.accel_att_lpf`）のみが現存する。

### 安全パラメータ

パラメータ名前空間: `safety.*`

| パラメータ | 値 | 単位 | 備考 |
|-----------|-----|------|------|
| `safety.impact.accel_g` | 3.0 | G | 衝撃検出閾値 |
| `safety.impact.gyro_dps` | 800 | deg/s | 衝撃検出閾値 |
| `safety.comm.timeout_ms` | 500 | ms | 通信途絶（コムロス）タイムアウト |
| `safety.battery.low_v` | 3.4 | V | バッテリー低電圧警告（範囲 2.8〜4.2。`critical_v` より上であること） |
| `safety.battery.critical_v` | 3.0 | V | バッテリー危険電圧。これを下回ると空中では直ちに着陸する（範囲 2.5〜3.5。`low_v` より下であること。`critical_v` が `low_v` 以上のときは、起動時に警告を出し `low_v` − 0.1 V に下げて使う） |
| `safety.battery.usb_v` | 3.3 | V | USB給電判定電圧 |

---

<a id="english"></a>

## 1. Overview

### About This Document

This document provides a comprehensive list of physical constants and parameters used in both the StampFly simulator and firmware.
Simulator parameters are based on measurements and system identification from the actual aircraft, consolidated from various simulator modules.
Firmware (`firmware/vehicle`, formerly `vehicle_new`; promoted to the primary firmware in 2026 after real-hardware POS_HOLD validation, with the earlier layered firmware `firmware/vehicle_old` removed on 2026-09-13) tunable parameters (PID gains, ESKF settings, etc.) are documented with the `table[]` in `firmware/vehicle/components/sf_core/params.cpp` (an explicit table binding name -> variable -> default/min/max/callback) as the Single Source of Truth (SSOT). Fixed constants that never change at runtime (GPIO assignments, task priorities, etc.) live separately in `firmware/vehicle/main/config.hpp` and are out of scope here.

### Target Audience

- Developers using or improving the simulator
- Developers checking or tuning firmware control parameters
- Students and researchers designing control systems
- Anyone verifying the basis of model parameters

### PID Notation Differences

The simulator and firmware use different PID gain notations.

| Item | Simulator | Firmware |
|------|-----------|----------|
| Notation | Kp / Ki / Kd | Kp / Ti / Td |
| Name | Standard form | Time-constant form |

Firmware time-constant form transfer function:

```
C(s) = Kp × (1 + 1/(Ti·s) + Td·s / (η·Td·s + 1))
```

Conversion between forms:

| Conversion | Formula |
|-----------|---------|
| Ki → Ti | Ti = Kp / Ki |
| Kd → Td | Td = Kd / Kp |
| Ti → Ki | Ki = Kp / Ti |
| Td → Kd | Kd = Kp × Td |

η is the incomplete derivative filter coefficient (default 0.125). It limits the high-frequency gain of the derivative term to 1/η.

### Reference Files

#### Simulator

The VPython simulator (`simulator/vpython/`) and the SILS/Genesis simulator coexist (see `simulator/README.md`). A 2026-01-15 directory reorganization moved `simulator/core/` etc. to `simulator/vpython/core/` etc.

| Module | File Path |
|--------|-----------|
| Vehicle Dynamics (VPython) | `simulator/vpython/core/dynamics.py` |
| Motor & Propeller (VPython) | `simulator/vpython/core/motors.py` |
| Rigid Body Physics (VPython) | `simulator/vpython/core/physics.py` |
| Aerodynamics (VPython) | `simulator/vpython/core/aerodynamics.py` |
| IMU Sensor (VPython) | `simulator/vpython/sensors/imu.py` |
| Barometric Sensor (VPython) | `simulator/vpython/sensors/barometer.py` |
| Motor Mixer (VPython) | `simulator/vpython/control/motor_mixer.py` |
| SILS Plant (physics model, MuJoCo) | `simulator/sils/plant/plant.hpp` |
| SILS Model Definition (MuJoCo XML) | `simulator/sils/models/stampfly.xml` |
| Genesis Motor Model | `simulator/genesis/motor_model.py` |

#### Firmware

| Module | File Path |
|--------|-----------|
| Parameter Config (SSOT, tunable values) | `firmware/vehicle/components/sf_core/params.cpp` |
| Fixed constants (GPIO, task priorities, etc.) | `firmware/vehicle/main/config.hpp` |
| Cascade PID (all stages: rate/attitude/altitude/position) | `firmware/vehicle/components/sf_controller_pid/pid_controller.cpp` |
| ESKF | `firmware/vehicle/components/sf_estimator_eskf/include/eskf_estimator.hpp` |
| PID core | `firmware/vehicle/components/sf_controller_pid/include/pid.hpp` |
| Control Allocation (mixer + motor curve) | `firmware/vehicle/components/sf_actuator/actuator.cpp` |

## 2. Vehicle Parameters

### Mass Properties

| Parameter | Symbol | Simulator | Firmware | Unit | Notes |
|-----------|--------|-----------|----------|------|-------|
| Vehicle Mass | m | 0.037 | 0.037 | kg | Including battery |
| Roll Moment of Inertia | Ixx | 11.5×10⁻⁶ | - | kg·m² | Computed from part STL meshes and measured masses (2026-11-23; was bifilar 9.16×10⁻⁶) |
| Pitch Moment of Inertia | Iyy | 15.3×10⁻⁶ | - | kg·m² | Computed from part STL meshes and measured masses (2026-11-23; was bifilar 13.3×10⁻⁶) |
| Yaw Moment of Inertia | Izz | 22.6×10⁻⁶ | - | kg·m² | Computed from part STL meshes and measured masses (2026-11-23; was bifilar 20.4×10⁻⁶) |

> **Note (unified 2026-07-24):** The firmware mass of 0.037 kg is used for gravity compensation in altitude control (`sf_controller_pid`, `PidController::kMassG` = 0.037 × 9.80665). The 0.035→0.037 change was made 2026-03-31 to match the measured weight (36.8 g; commit `43841314`, "fix(control): update vehicle mass to 37g for accurate hover thrust"), and `analysis/reports/param_correction_impact_20260715.md` (retracted/deleted 2026-08-03) also confirms 36.8 g measured (concluding no further change needed). The simulator's 0.035 kg was the pre-correction design value that had never been synced (a simulator update gap, not individual-unit variation); on 2026-07-24 every simulator copy (`tools/sysid/defaults.py`, `simulator/genesis/motor_model.py`, `simulator/vpython/scripts/run_sim.py`, the `lib/stampfly_edu` fallback dicts, and the URDF files under `simulator/shared/assets/meshes/parts/`) was unified to 0.037 kg to match the firmware.

### Vehicle Geometry

```
               Front
          FL (M4)   FR (M1)
             ╲   ▲   ╱
              ╲  │  ╱
               ╲ │ ╱
                ╲│╱
                 ╳         ← Center
                ╱│╲
               ╱ │ ╲
              ╱  │  ╲
             ╱   │   ╲
          RL (M3)    RR (M2)
                Rear
```

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| Motor-to-motor distance (diagonal) | 0.065 | m | 2 × arm length |
| Arm length (center to motor) | 0.0325 | m | √(x² + y²) = 0.023 × √2 |
| Moment arm | 0.023 | m | X/Y coordinate offset (= arm length/√2) |
| Motor height (from CG) | 0.005 | m | |

### Aerodynamic Drag

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| Translational drag coefficient | 0.1 | - | F_drag = 0.1 × v² |
| Rotational drag coefficient | 1×10⁻⁵ | - | τ_drag = 1e-5 × ω² |
| Air density | 1.225 | kg/m³ | Standard atmosphere |

## 3. Motor & Propeller Parameters

<!-- AUTO-GENERATED:params BEGIN -->
> The table below is generated from `control/models/stampfly_physical.yaml` (Single Source of Truth) by `sf params generate`. Do not hand-edit it. It lists the SILS plant propulsion constants (`bench_2026_10_15`, bench measurement of 2026-10-15; the drive circuit's equivalent output resistance R_out(D) is tabulated in the same file, and the plant derives the current from R_out rather than from D*V) and the firmware thrust-to-duty constants (`flight_anchored_motor_curve`) separately. The old set `measured_2026_07` is superseded for the SILS plant; Genesis, VPython and others, which keep their own D*V drive model, still use it until migrated (the hand tables in section 3 below).

| Symbol | Parameter | Value | Unit | Date | Method |
|---|---|---|---|---|---|
| mass | Vehicle mass | 0.037 | kg | 2026-03-31 | - |
| Ixx | Roll moment of inertia | 1.15×10⁻⁵ | kg·m² | 2026-11-23 | - |
| Iyy | Pitch moment of inertia | 1.53×10⁻⁵ | kg·m² | 2026-11-23 | - |
| Izz | Yaw moment of inertia | 2.26×10⁻⁵ | kg·m² | 2026-11-23 | - |
| arm_offset | Moment arm | 0.023 | m | unknown | - |
| Ke | Back-EMF constant (SILS plant) | 5.905×10⁻⁴ | V·s/rad | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (open-circuit EMF) |
| Kt | Torque constant (SILS plant) | 5.905×10⁻⁴ | N·m/A | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (equal to Ke) |
| Cq | Torque coefficient (SILS plant) | 3.38×10⁻¹¹ | N·m/(rad/s)² | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) |
| Ct | Thrust coefficient (SILS plant) | 7.6×10⁻⁹ | N/(rad/s)² | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (thrust on a scale) |
| J | Rotor inertia (SILS plant) | 1.54×10⁻⁸ | kg·m² | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (rotor inertia including the propeller) |
| I0a | No-load current, constant part (SILS plant) | 0.0443 | A | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (constant part of the no-load current) |
| I0b | No-load current, w^2 part (SILS plant) | 2.915×10⁻⁹ | A/(rad/s)² | 2026-10-15 | Bench measurement (2026-10-15, public repository stampfly-motor-autotest, data/2026-10-15) (w^2 part of the no-load current) |
| C_C | Recirculation capacitor (SILS plant) | 1×10⁻⁷ | F | 2026-10-15 | Board component value (premise of the R_out table) |
| f_pwm | PWM frequency (SILS plant) | 150000 | Hz | 2026-10-15 | Board PWM frequency (informational) |
| η | Thrust efficiency (SILS plant) | 0.976 | - | 2026-10-31 | Determined from the flight hover balance (eta = m*g / sum_i T(D_i, V), 9 logs, 299 samples) |
| Ct_gauge | Thrust gauge coefficient (firmware) | 1×10⁻⁸ | N/(rad/s)² | 2026-10-30 | Thrust gauge coefficient the firmware conversion uses (MOTOR_CT in actuator.cpp). Provisional adoption of 2026-08-03 |
| κ | Torque/thrust ratio (firmware) | 4.1×10⁻³ | m | 2026-08-03 | Torque/thrust ratio the firmware mixer B^-1 uses (KAPPA in actuator.cpp) = Cq/Ct, exact |
| Am | Quadratic coefficient (firmware) | 6.037×10⁻⁸ | V/(rad/s)² | 2026-08-22 | - |
| Bm | Linear coefficient (firmware) | 6.699×10⁻⁴ | V/(rad/s) | 2026-08-22 | - |
| Cm | Constant term (firmware) | 0.0153 | V | 2026-08-22 | - |
<!-- AUTO-GENERATED:params END -->

### Motor Layout and Rotation Direction

| Motor | Position | X (m) | Y (m) | Rotation |
|-------|----------|-------|-------|----------|
| M1 (FR) | Front-Right | +0.023 | +0.023 | CCW |
| M2 (RR) | Rear-Right | -0.023 | +0.023 | CW |
| M3 (RL) | Rear-Left | -0.023 | -0.023 | CCW |
| M4 (FL) | Front-Left | +0.023 | -0.023 | CW |

### Motor Electrical Characteristics

| Parameter | Symbol | Value | Unit | Method |
|-----------|--------|-------|------|--------|
| Winding Resistance | Rm | 0.593 | Ω | Paper's Foster fit (NanoVNA data) (2026-07-15, see note below) |
| Winding Inductance | Lm | 1.0×10⁻⁶ | H | LCR meter |
| Rotor Inertia | Jmp | 1.375×10⁻⁸ | kg·m² | Measured (propeller photo digitization + pixel integration + coast-down, confirmed 2026-07-15). Legacy value (reference): 2.01×10⁻⁸ (estimated from geometry, until 2026-07-14) |

> **Note (resolved 2026-07-24):** Winding resistance Rm previously had three values in parallel use: 0.34 Ω (this table's old value, an older LCR measurement), 0.593 Ω (`tools/sysid/defaults.py`, paper's Foster-model fit (Rs) to NanoVNA data), and 0.63 Ω (`simulator/vpython/core/motors.py`, visual simulator's stale initial value). The teacher's decision (commit `9a656a9f`, 2026-07-15) adopted **0.593 Ω (paper's Foster-model fit (Rs) to NanoVNA data)** as the single value. The other two were never competing measurements — 0.34 Ω was an older LCR reading possibly from a different unit, and 0.63 Ω was simply an un-synced stale value in vpython (`analysis/reports/param_correction_impact_20260715.md` §F1, retracted/deleted 2026-08-03). The genesis/vpython motor models derive Km and Dm below from Rm via `Cq·Rm/Am` etc. (a self-consistent formula package), so the steady-state behavior (hover voltage, hover ω) is algebraically invariant to the value of Rm — verified numerically, Rm cancels exactly out of the steady-state equations.
>
> **Addendum (2026-07-29, in-flight drift discovered; attribution unresolved):** Flight-log analysis (`analysis/scripts/thermal_ident_study_20260729/`, retracted/deleted 2026-08-03) found the required hover voltage rising ~+0.16 V within a flight; a pause-pair test (same battery, V resets toward the cold value after a 30-37 s motors-off ground gap, n=2) favors "a rest-recovering state = heating somewhere in the drive path" (battery internal resistance has the wrong temperature sign and is ruled out). **The heating location is NOT established** — winding Rm, FET on-resistance, board traces, and brush contact resistance are indistinguishable from a single hover operating point; the back-computed values under the all-drift-is-Rm assumption (Rm_cold~0.36, Rm_hot~0.52 ohm) are model-dependent reference numbers only. The old-0.34-as-cold reading is a suggestive coincidence only. Note that the adopted 0.593 ohm is a fitted parameter (series resistance Rs of a 2-stage Foster model fitted to the NanoVNA data, 10 kHz-1 MHz, weighted around 150 kHz), not a cold DC measurement, so it can neither confirm nor refute the cold Rm value (evidence: the developer's own measurement record of the motor impedance). A cold/warm DC (4-wire) bench remeasurement is required to discriminate. The adopted 0.593 ohm decision itself stands.

### Speed-Voltage Relationship

The relationship between voltage V and angular velocity ω:

```
V = Am × ω² + Bm × ω + Cm
```

| Parameter | Symbol | Value | Unit | Notes |
|-----------|--------|-------|------|-------|
| Quadratic coefficient | Am | 5.39×10⁻⁸ | V/(rad/s)² | Experimental (`legacy_motor_curve`, raw identification record) |
| Linear coefficient | Bm | 6.33×10⁻⁴ | V/(rad/s) | Experimental (`legacy_motor_curve`, raw identification record) |
| Constant term | Cm | 1.53×10⁻² | V | Experimental (`legacy_motor_curve`, raw identification record) |

> **Note (added 2026-08-22):** The table above is `legacy_motor_curve` (the raw experimentally-identified values, see `control/models/stampfly_physical.yaml`), kept as the historical measurement record. **As of 2026-08-22 the firmware (`MOTOR_AM`/`MOTOR_BM`/`MOTOR_CM` in `sf_actuator/actuator.cpp`) uses the flight-anchored values in the table below instead -- do not read the table above as the coefficients actually running on hardware.**

| Parameter | Symbol | Value | Unit | Notes |
|-----------|--------|-------|------|-------|
| Quadratic coefficient (firmware-adopted) | Am | 6.0368×10⁻⁸ | V/(rad/s)² | `flight_anchored_motor_curve`. legacy Am × 1.12 |
| Linear coefficient (firmware-adopted) | Bm | 6.699042×10⁻⁴ | V/(rad/s) | `flight_anchored_motor_curve`. legacy Bm × √1.12 |
| Constant term (firmware-adopted) | Cm | 1.53×10⁻² | V | `flight_anchored_motor_curve`. Same as legacy Cm (unchanged by the fold) |

> **Derivation (2026-08-22):** Real hardware previously needed a separate flight-measured correction `hover.thrust_corr = 1.12` on top of the legacy curve above just to hover -- because the idealized motor curve overestimates thrust. In other words, what flight testing actually validated was always the combination "legacy curve × corr 1.12", now folded into a single curve so `hover.thrust_corr` can revert to its intended meaning (per-unit trim, default 1.0). Holding duty (and thus thrust T) fixed while corr goes 1.12 → 1.0 requires omega_new = omega_legacy / sqrt(1.12); substituting into V = Am·ω² + Bm·ω + Cm gives Am_new = Am_legacy × 1.12, Bm_new = Bm_legacy × sqrt(1.12), Cm_new = Cm_legacy (unchanged) -- reproducing V_new(omega_new) = V_legacy(omega_legacy) exactly across the whole thrust range. **This fold does not assert new physics -- it only consolidates the single flight-validated mapping into one place.** The legacy curve's own values are unchanged, kept as the experimental-identification record. SSOT: `calibration_sets.flight_anchored_motor_curve` in `control/models/stampfly_physical.yaml`.
>
> **Important caveat:** This table (the firmware's static curve) is an algebraic paraphrase of the `legacy_motor_curve` family (Am = Rm·Cq/Km etc., see "Derived Parameters" below), while the SILS plant's ODE (`plant.hpp`) uses the `measured_2026_07` family from the "Thrust & Torque Characteristics" table below. The two families describe **different motors** -- they diverge by roughly 1.252× in thrust at the hover operating point. No simultaneous V-ω-T measurement exists for the new propeller, so which is physically correct remains undecided (backlog #3).

### Thrust & Torque Characteristics

| Parameter | Symbol | Value | Unit | Notes |
|-----------|--------|-------|------|-------|
| Thrust coefficient | Ct | 1.00×10⁻⁸ | N/(rad/s)² | T = Ct × ω². Provisional adoption (2026-08-03; past same-diameter-propeller measurement + theoretical simulation consistency; pending bench V-ω-T co-measurement). The 2026-07-15 thrust-stand measurement was retracted for lacking a valid simultaneous measurement on the new propeller |
| Torque coefficient | Cq | 4.10×10⁻¹¹ | N·m/(rad/s)² | Q = Cq × ω². Measured 2026-07-15 (coast-down, confirmed). Legacy value (reference): 9.71×10⁻¹¹ (until 2026-07-14) |
| Torque/Thrust ratio | κ | 4.10×10⁻³ | m | κ = Cq/Ct (exact, no rounding needed). Revised 2026-08-03 following the Ct retraction (pure rescale). From 2026-07-17 to 2026-08-02 this document used κ derived from the now-retracted thrust-stand Ct. Legacy value (reference): 9.71×10⁻³ (until 2026-07-16) |

> **Note (updated 2026-08-03):** Ct now uses the provisional adopted value 1.00×10⁻⁸, replacing the retracted 2026-07-15 thrust-stand measurement. The firmware (`MOTOR_CT` in `sf_actuator/actuator.cpp`) and the SILS plant (`simulator/sils/plant/plant.hpp`) now agree on this value, so `docs/architecture/simulation-policy.md` §6 backlog #3 (the firmware-side Ct switch) is resolved by this revision (the earlier state — firmware alone holding an intentionally-stale value — no longer exists). Following the κ = Cq/Ct = 4.10×10⁻³ revision, the firmware rescaled `rate.yaw.kp` and `rate.yaw.max_torque` by the same ratio as the old-to-new κ (≈0.6699 = 4.10/6.12), so the closed-loop duty output is identical before and after the revision (flight behavior unchanged). Consistency between this document and the firmware/SILS implementation can be checked mechanically with `sf params check`.

### Derived Parameters

| Parameter | Symbol | Formula | Value |
|-----------|--------|---------|-------|
| Back-EMF constant | Km | Cq×Rm/Am (formula) / direct measurement | Adopted value: **5.682×10⁻⁴ V/(rad/s)** (direct measurement, confirmed 2026-07-16, coast-down open-circuit EMF, SCPI-formula conversion) †† |
| Viscous friction | Dm | (Bm - Cq×Rm/Am)×(Cq/Am) | 1.38×10⁻⁷ N·m·s/rad (computed with the new Cq=4.10×10⁻¹¹, Rm=0.593, Am=5.39×10⁻⁸, Bm=6.33×10⁻⁴) |
| Static friction | Qf | Cm×Cq/Am | computed |

†† Km can also be computed via Cq×Rm/Am, but plugging the new Cq=4.10×10⁻¹¹ and Rm=0.593 into the table's Am=5.39×10⁻⁸ gives 4.51×10⁻⁴ V/(rad/s), about 20.6% off the direct measurement of 5.682×10⁻⁴. **This discrepancy is now explained (2026-07-26)**: the table's Am/Bm/Cm are not independent measurements but an **algebraic restatement of the legacy electrical family** (Rm=0.34, Km=6.125×10⁻⁴, Cq=9.71×10⁻¹¹, Dm=3.69×10⁻⁸, Qf=2.76×10⁻⁵) — verified: Am=Rm·Cq/Km=5.390×10⁻⁸, Bm=Rm·Dm/Km+Km=6.330×10⁻⁴, Cm=Rm·Qf/Km=1.532×10⁻², all three matching the table exactly. Mixing the new-family Cq/Rm with the old-family Am is what produces the mismatch; the direct Km measurement is not in question. The Am consistent with the new family would be Rm·Cq/Km=4.28×10⁻⁸; re-deriving Am/Bm/Cm and Dm/Qf as the new family is part of backlog #3 (the 3-value recalibration). The adopted value is the direct measurement, 5.682×10⁻⁴ (matching `_KM_VALUE` in `tools/sysid/defaults.py`). Note the separate Dm literal (3.69×10⁻⁸) used in `tools/sysid/inertia.py` / `tools/sysid/defaults.py` is an independent value not derived from the formula above and was left unchanged by this task's decisions — it, like the formula value here, is currently unused by the actual thrust/torque computation path (which goes through Ct/Cq/kappa, not Rm/Km/Dm/Qf).

### Hover Conditions

Vehicle weight 0.035 kg (legacy motor-curve worked example — see note below) × 9.81 m/s² = 0.343 N shared by 4 motors:

| Condition | Value | Unit |
|-----------|-------|------|
| Thrust per motor | 0.0858 | N |
| Hover angular velocity | ~2930 | rad/s |
| Hover voltage | ~2.1 | V |

> **Note (updated 2026-08-03):** The table above is kept as a firmware-referenced worked example using the legacy motor curve's Ct=1.00×10⁻⁸ and m=0.035 kg. Between 2026-07-26 and 2026-08-02, the SILS plant (`plant.hpp`) had switched to a different Ct derived from the (now-retracted) 2026-07-15 thrust-stand measurement, so it temporarily diverged numerically from the firmware (`MOTOR_CT` in `sf_actuator/actuator.cpp`). Following the 2026-08-03 Ct retraction and revision, **the firmware and the SILS plant again agree on Ct=1.00×10⁻⁸** (`docs/architecture/simulation-policy.md` §6 backlog #3 is resolved by this revision). Separately, the mass has been unified to the measured 0.037 kg in the simulator as of 2026-07-24 — the m=0.035 kg in this specific legacy-Ct worked example is a historical reference tied to that old Ct calculation, not the simulator's current default mass (see "Mass Properties" in §2 for the current default). Hover voltage is a direct measurement independent of Ct, so it remains valid as-is.

## 4. Sensor Parameters

### IMU (BMI270)

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| Sample rate | 400 | Hz | |
| Gyro full scale | 2000 | deg/s | Configurable: 125/250/500/1000/2000 |
| Accel full scale | 8 | g | Configurable: 2/4/8/16 |
| Gyro resolution | 16 | bit | |
| Accel resolution | 16 | bit | |
| Gyro noise density | 0.007 | deg/s/√Hz | From datasheet |
| Accel noise density | 120 | µg/√Hz | From datasheet |
| Gyro bias instability | 0.1 | deg/s | |
| Accel bias instability | 0.002 | g | |

### Barometer (BMP280)

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| Pressure resolution | 0.16 | Pa | X16 oversampling |
| Temperature resolution | 0.01 | °C | |
| Pressure noise | 1.3 | Pa RMS | X16 oversampling |
| Temperature noise | 0.005 | °C | |
| Sea level pressure | 101325 | Pa | Standard atmosphere |

### Physical Constants

| Constant | Symbol | Simulator | Firmware | Unit | Notes |
|----------|--------|-----------|----------|------|-------|
| Gravity | g | 9.80665 | 9.81 | m/s² | Simulator uses precise value, FW uses simplified |
| Molar mass of air | M | 0.0289644 | - | kg/mol | For barometric altitude |
| Gas constant | R | 8.31447 | - | J/(mol·K) | For barometric altitude |
| Temperature lapse rate | L | 0.0065 | - | K/m | For barometric altitude |

## 5. Simulator Control Parameters

### Motor Mixer

```
m1 = throttle + scale × (-roll + pitch + yaw)   # FR (M1)
m2 = throttle + scale × (-roll - pitch - yaw)   # RR (M2)
m3 = throttle + scale × (+roll - pitch + yaw)   # RL (M3)
m4 = throttle + scale × (+roll + pitch - yaw)   # FL (M4)
```

| Parameter | Value | Notes |
|-----------|-------|-------|
| Output scale | 0.0676 | 0.25/3.7 |
| Idle output | 0.05 | 5% when armed at zero throttle |
| Max thrust/motor | 0.15 N | Estimated |

### PID Gains (Simulator Default)

> **Note:** The simulator uses standard form (Kp/Ki/Kd). See "PID Notation Differences" for conversion to firmware time-constant form.

#### Attitude Control (angle → rate)

| Axis | Kp | Ki | Kd |
|------|-----|-----|-----|
| Roll | 5.0 | 1.0 | 0.0 |
| Pitch | 5.0 | 1.0 | 0.0 |
| Yaw | 0.5 | 0.01 | 0.0 |

#### Rate Control (rate → voltage)

| Axis | Kp | Ki | Kd |
|------|-----|-----|-----|
| Roll rate | 0.2 | 10.0 | 0.002 |
| Pitch rate | 0.2 | 10.0 | 0.002 |
| Yaw rate | 1.0 | 2.0 | 0.001 |

#### Altitude Control

| Kp | Ki | Kd |
|-----|-----|-----|
| 10.0 | 5.0 | 5.0 |

### Control Timing

| Parameter | Value | Unit |
|-----------|-------|------|
| Simulation step | 0.001 | s (1 kHz) |
| Control period | 0.01 | s (100 Hz) |
| Battery voltage (nominal) | 3.7 | V |

## 6. Disturbance Model

The following disturbances can be added in simulation:

| Parameter | Default | Unit | Notes |
|-----------|---------|------|-------|
| Moment disturbance (L) | 4.4×10⁻⁶ | N·m | Normal dist. σ |
| Moment disturbance (M) | 4.4×10⁻⁶ | N·m | Normal dist. σ |
| Moment disturbance (N) | 4.0×10⁻⁶ | N·m | Normal dist. σ |
| Force disturbance (X, Y, Z) | 1×10⁻⁶ | N | Normal dist. σ |

## 7. Firmware Control Parameters

Firmware tunable parameters are centrally managed in the `table[]` (SSOT) inside `firmware/vehicle/components/sf_core/params.cpp`. Parameter names use dot notation `<category>.<subcategory>.<item>` (e.g. `rate.roll.kp`) and can be read/written via the `param get/set/save` CLI. Fixed constants (GPIO assignments, task priorities, etc.) live separately in `firmware/vehicle/main/config.hpp` and are not covered here.
PID uses time-constant form (Kp/Ti/Td) — see "PID Notation Differences" for details. **Physical units (torque [Nm] / force [N] output) are the only mode — there is no compile-time switch (like the earlier `USE_PHYSICAL_UNITS`) and no legacy voltage-output mode.**

### Rate Control

Parameter namespace: `rate.*` (the `sf_controller_pid` cascade PID; output is the physical torque [Nm] fed to `sf_actuator`'s B⁻¹ mixer)

| Axis | Kp [Nm/(rad/s)] | Ti [s] | Td [s] |
|------|-----------------|--------|--------|
| Roll | 1.00×10⁻³ | 0.7 | 0.002 |
| Pitch | 1.43×10⁻³ | 0.7 | 0.025 |
| Yaw | 8.03×10⁻⁴ | 0.8 | 0 |

Incomplete derivative filter coefficient: η = 0.125 (a fixed constant in `sf_controller_pid/include/pid.hpp`, not a tunable parameter)

> **Note:** These are the defaults in `params.cpp` (checked 2027-01-01). Roll comes from manual tuning in flight, pitch from the real-flight verification of 2026-06-27, and yaw from the revision of 2026-11-22 that set its D term to 0.

### Attitude Control

Parameter namespace: `attitude.*`

| Axis | Kp [(rad/s)/rad] | Ti [s] | Td [s] |
|------|-----------------|--------|--------|
| Roll | 5.0 | 2.0 | 0.04 |
| Pitch | 5.0 | 2.0 | 0.04 |

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| Attitude-loop output limit | 3.0 | rad/s | Rate command upper limit (`max_att_rate_sp_`, fixed constant) |
| η | 0.125 | - | Incomplete derivative filter coefficient (fixed constant) |

#### Attitude Trim / Heading Hold (new)

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `attitude.roll.trim` | 0.0 rad | ±0.1 | Equilibrium tilt (flight-identified via `sf trim analyze`; also onboard auto-learned) |
| `attitude.pitch.trim` | 0.0 rad | ±0.1 | Same |
| `attitude.trim.learn` | 1 (on) | 0/1 | Enable/disable onboard automatic trim learning |
| `attitude.yawhold.kp` | 3.0 | 0-10 | Heading-hold P gain (0 disables) |
| `attitude.yawhold.rate_max` | 2.0 rad/s | 0.1-5 | Heading correction rate limit |

### Altitude Control

Parameter namespace: `altitude.*` (PI only — no Td)

| Parameter | Value | Unit |
|-----------|-------|------|
| Vehicle mass (used for `kMassG`) | 0.037 | kg |
| Gravity | 9.80665 | m/s² |

#### Altitude PID (position → velocity)

| Kp | Ti [s] | OutputMax [m/s] | Notes |
|-----|--------|-----------------|-------|
| 0.85 | 7.0 | 0.5 (`altitude.climb_rate`) | Descent rate limit is a separate parameter, `altitude.descent_rate` (default 0.5 m/s). Kp changed from 0.45 on 2026-11-23 (note below) |

#### Velocity PID (velocity → thrust correction)

| Kp | Ti [s] (climb, landing) | Ti [s] (hover, `altitude.vel.ti_hover`) | OutputMax [N] |
|-----|--------|--------|---------------|
| 0.12 | 2.5 | 2.0 | 0.15 |

> **Note (2026-11-23, three altitude gains changed):** `altitude.alt.kp` 0.45 to 0.85, `altitude.vel.kp` 0.1 to 0.12, `altitude.vel.ti_hover` 2.5 to 2.0. They are the counterpart of switching the histogram merge of the downward ToF (the height distance sensor) off (reading age about 220 ms to about 50-75 ms). **With the merge back on, these gains give a phase margin of only 28 degrees** (model estimate). The merge setting is `VL53L3CXWrapper::Config::histogram_merge_enabled` (`false` in `defaultBottom()`). A saved value is not replaced by the new default (`param save` writes every parameter, and so does the automatic save when a landing ends on the ground), so an older craft needs three `param set` commands and `param save`. Evidence and the unconfirmed points: `firmware/vehicle/docs/detailed_design.md` §4, "Altitude control gains".

#### Hover-Thrust Feedforward (new)

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `hover.thrust_corr` | 1.12 | 0.5-2.0 | Correction factor for the motor curve over-predicting real thrust by ~12% (flight-measured) |
| `hover.thrust.learn` | 1 (on) | 0/1 | Onboard automatic hover-thrust learning (persisted to NVS on landing) |

### Position Control

Parameter namespace: `position.*` (PI only — no Td)

#### Position PID (position → velocity)

| Kp | Ti [s] | OutputMax [m/s] |
|-----|--------|-----------------|
| 0.4 | 5.0 | 1.0 |

#### Velocity PID (velocity → horizontal acceleration)

| Kp | Ti [s] | OutputMax [m/s²] | Notes |
|-----|--------|-------------------|-------|
| 3.0 | 2.0 | ≈1.71 (= g × 10° tilt limit) | Output is horizontal acceleration; divided by g to get tilt angle (clamped to the 10° POS_HOLD tilt limit) |

> **Note:** These gains were re-tuned after the first real POS_HOLD flight on 2026-06-22 (from the initial pos.kp=1.0/vel.kp=0.3). On real hardware, the tilt-command-to-measured-velocity gain was only ~0.4x the theoretical value; raising the inner (velocity) loop's authority and slowing the outer (position) loop resolved a growing divergent oscillation.

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `position.stick_vel` | 0.4 m/s | 0.05-2.0 | Speed scale for POS_HOLD stick repositioning (deflect to move, release to hold) |

### ESKF Parameters

Parameter namespace: `eskf.*`

#### Process Noise

| Parameter | Value | Notes |
|-----------|-------|-------|
| `eskf.process.gyro_noise` | 0.009655 | Gyro measurement noise |
| `eskf.process.accel_noise` | 0.3 | Accelerometer measurement noise |
| `eskf.process.gyro_bias` | 0.000013 | Gyro bias random walk |
| `eskf.process.accel_bias` | 0.0001 | Accelerometer bias random walk |
| `eskf.bias.gyro_dev_max` | 0.03 rad/s | Gyro bias deviation clamp (allowed deviation from the boot-calibration nominal) |

#### Observation Noise

| Parameter | Value | Notes |
|-----------|-------|-------|
| `eskf.obs.baro_noise` | 0.1 | Barometric altitude |
| `eskf.obs.tof_noise` | 0.01 | ToF ranging |
| `eskf.obs.mag_noise` | 1.0 | Magnetometer |
| `eskf.obs.flow_noise` | 0.30 | Optical flow |
| `eskf.obs.accel_att_noise` | 1.2 | Accelerometer-based attitude |
| `eskf.obs.accel_att_lpf` | 30.0 Hz | Gravity-reference lowpass for accel-based attitude (rejects airframe vibration) |

> **Note:** These are current values after several rounds of tuning, and differ substantially from the original design values (e.g. accel_noise=0.062885, accel_att_noise=0.06). In particular, `accel_att_noise` was revised 0.06 → 0.8 → 1.2 while fixing chi-squared gate over-rejection.

#### Sensor Enable Flags

| Parameter | Default | Notes |
|-----------|---------|-------|
| `eskf.use_tof` | 1 (on) | |
| `eskf.use_flow` | 1 (on) | |
| `eskf.use_baro` | 0 (off) | Vertical estimation is ToF-only by design; barometer unused |
| `eskf.use_mag` | 0 (off) | |
| `eskf.use_uwb` | 0 (off) | Horizontal position from UWB; exists only in a build with `CONFIG_SF_ENABLE_UWB` (`docs/plans/uwb-positioning.md`). Observation noise `eskf.obs.uwb_noise` (0.15 m, provisional) |

#### Front ToF Histogram Merge

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `tof.front.hist_merge` | 0 (merge off) | 0/1 | 1 = merge on. Read once at boot, so it takes effect after `param set` -> `param save` -> reboot. Merge off reads up to about 1.8 m; merge on reads up to 3 m, but the reading is about 0.2 s old in slow motion. The downward ToF is fixed to merge off |

#### Gate Thresholds

Redesigned from the earlier scheme of one chi-squared threshold per observation (by degrees of freedom) to:

| Parameter | Value | Notes |
|-----------|-------|-------|
| `eskf.gate.mahalanobis` | 15.0 | General-purpose Mahalanobis-distance gate |
| `eskf.gate.tof_abs_innov` | 0.15 m | Absolute ToF innovation test (a larger reading is rejected). Renamed from `eskf.gate.tof_innov` (default 0.5 m) and default changed on 2026-12-23; a value saved under the old name is not loaded. Rejected readings that agree with each other for 0.3 s ask for a re-acquisition (`firmware/vehicle/docs/detailed_design.md` §3 note 12) |
| `eskf.gate.baro_innov` | 0.5 m | Barometer innovation clamp |
| `eskf.gate.flow_clamp` | 0.3 | Optical-flow innovation clamp |
| `eskf.gate.flow_squal` | 10 | Optical-flow quality (SQUAL) minimum threshold |
| `eskf.gate.uwb_innov` | 0.5 m | Distance gate of the UWB fixes (only in a build with `CONFIG_SF_ENABLE_UWB`; provisional) |
| `eskf.gate.uwb_step` | 0.02 m | Largest move of the position by one UWB fix (same) |
| `uwb.anchor.count` | 0 | Number of UWB anchors the craft ranges with (0 to 8; 0 = no ranging). Record only, read at boot. For each anchor N (1 to 8): `uwb.anchorN.addr` (radio address, default N+1), `.x`, `.y`, `.z` (room frame [m]) and `.delay` (length subtracted from the distance [m]) |
| `uwb.fixed_height` | 0 m | Height used when the anchors do not determine z (room frame; same) |
| `eskf.att.chi2_gate` | 7.81 | Chi-squared threshold specific to the accel-based attitude update (3 DoF; carried over from the old ACCEL_ATT threshold) |
| `eskf.att.k_adaptive` | 10.0 | Adaptive gain for accel-based attitude |
| `eskf.att.corr_clamp` | 0.05 rad | Accel-based attitude correction clamp |

#### Acceleration-Compensated Attitude (for POS_HOLD; new)

An alpha-beta flow-acceleration tracker compensates the attitude estimate (not present in the original design):

| Parameter | Default | Notes |
|-----------|---------|-------|
| `eskf.accel_comp.enable` | 1 (on) | |
| `eskf.accel_comp.alpha` | 0.2 | |
| `eskf.accel_comp.beta` | 0.02 | |
| `eskf.accel_comp.max` | 5.0 | Compensation clamp |

### LPF / Notch Filter

The current `firmware/vehicle` has no component or parameters equivalent to the original design's general-purpose IMU LPF (ACCEL_CUTOFF_HZ / GYRO_CUTOFF_HZ) or gyro notch filter (the old `sf_algo_filter`). Only the accel-based-attitude-specific lowpass inside the ESKF (`eskf.obs.accel_att_lpf`, above) remains.

### Safety Parameters

Parameter namespace: `safety.*`

| Parameter | Value | Unit | Notes |
|-----------|-------|------|-------|
| `safety.impact.accel_g` | 3.0 | G | Impact detection threshold |
| `safety.impact.gyro_dps` | 800 | deg/s | Impact detection threshold |
| `safety.comm.timeout_ms` | 500 | ms | Communication-loss timeout |
| `safety.battery.low_v` | 3.4 | V | Battery low-voltage warning (range 2.8–4.2; must be above `critical_v`) |
| `safety.battery.critical_v` | 3.0 | V | Battery critical voltage; below it the vehicle lands immediately when airborne (range 2.5–3.5; must be below `low_v`; if `critical_v` is at or above `low_v`, a warning is logged at boot and `low_v` − 0.1 V is used) |
| `safety.battery.usb_v` | 3.3 | V | USB-power detection voltage |
