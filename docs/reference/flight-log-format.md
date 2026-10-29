# StampFly Flight Log Format v1

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

<!-- GENERATED FILE - do not edit; run protocol/tools/gen_flight_log.py
生成ファイル - 手で編集しないこと。protocol/tools/gen_flight_log.py を実行して再生成する。 -->
<!-- Source of truth / 基準: protocol/spec/flight_log.yaml -->

## 1. 概要

StampFly フライトログ一式（`.sflog.zip`、拡張子固定）は、1回の飛行/シミュレーション実行につき1個の zip ファイルに、取得条件を記した `meta.json`、列定義を記した `schema.json`、パケット種別ごとの CSV を平坦に格納したもの。決定文書: `docs/plans/flight-log-format-plan.md`。

### 容器

種別: zip（deflate 圧縮）／拡張子: `.sflog.zip`／レイアウト: flat（サブフォルダ無し）。展開済みフォルダも同じレイアウトで読み込み可能。未知のファイルは無視する。

### ファイル命名

| 由来 | 命名パターン |
|---|---|
| 実機 (vehicle) | `flight_<YYYYMMDD>T<HHMMSS>.sflog.zip` |
| SILS | `sils_<scenario>_<YYYYMMDD>T<HHMMSS>.sflog.zip` |
| シミュレータ (sim) | `sim_<backend>_<YYYYMMDD>T<HHMMSS>.sflog.zip` |

### CSV の規則

文字コード utf-8、1行目が列名、コメント行なし。1列目は常に `timestamp_us`（int）。数値は `%.7g` 形式。セルが空になるのは、このファイルを書いたファーム版がその項目を そもそも送らない場合だけ（既知の例は各列の description_ja/description_en を参照）。空欄が「直前値の保持」を意味することは無い -- 多レート信号の 整列・補間は lib/sflog/align.py が読み込み時に行う操作であり、一次記録の CSV には書き込まない。

### 単位（SI 系）

| 物理量 | 単位 |
|---|---|
| timestamp | us (microseconds) |
| angle | rad |
| angular_rate | rad/s |
| acceleration | m/s^2 |
| position | m (NED frame) |
| velocity | m/s (NED frame) |
| distance | m |
| thrust | N |
| torque | N*m |
| duty | 0..1 (fraction, dimensionless) |
| voltage | V |
| current | mA |
| magnetic_field | uT |
| pressure | Pa |
| quaternion | unitless (w,x,y,z) |

## 2. ストリーム一覧

| ストリーム | ファイル | 由来 | 公称レート | 必須 |
|---|---|---|---|---|
| `imu` | `imu.csv` | IMU+ESKF (0x40) | 400 Hz | 必須 |
| `attitude` | `attitude.csv` | IMU+ESKF (0x40) | 400 Hz | - |
| `posvel` | `posvel.csv` | PosVel (0x41) | 400 Hz | - |
| `rate_ref` | `rate_ref.csv` | RateRef (unified packet 0x50 fixed part) | 400 Hz | - |
| `motor` | `motor.csv` | Duty400 (0x4A) | 400 Hz | - |
| `ctrl_output` | `ctrl_output.csv` | ControlOutput400 (0x4B) | 400 Hz | - |
| `flight_phase` | `flight_phase.csv` | FlightPhase400 (0x4C) | 400 Hz | - |
| `flight_flags` | `flight_flags.csv` | FlightFlags (0x4D) | 50 Hz | - |
| `attitude_loop` | `attitude_loop.csv` | AttitudeLoop200 (0x4E) | 200 Hz | - |
| `pilot` | `pilot.csv` | Control (0x42) | 50 Hz | - |
| `ctrl_ref` | `ctrl_ref.csv` | CtrlRef (0x48) | 50 Hz | - |
| `baro` | `baro.csv` | Baro (0x45) | 50 Hz | - |
| `tof_bottom` | `tof_bottom.csv` | ToF bottom (0x44) | 30 Hz | - |
| `tof_front` | `tof_front.csv` | ToF front (0x47) | 30 Hz | - |
| `flow` | `flow.csv` | Flow (0x43) | 100 Hz | - |
| `mag` | `mag.csv` | Mag (0x46) | 25 Hz | - |
| `status` | `status.csv` | Status (0x4F) | 1 Hz | - |
| `eskf_cov` | `eskf_cov.csv` | ESKF P-diag (0x49) | (可変/事象駆動) | - |
| `truth` | `truth.csv` | sils/sim | (可変/事象駆動) | - |
| `events` | `events.csv` | sils | (可変/事象駆動) | - |

### 取得元ごとの必須ストリーム

`meta.json` の `source` に応じて `sf log check` が存在を要求するストリーム（上の表の「必須」列は実機の既定）。

| 取得元 | 必須ストリーム |
|---|---|
| vehicle | `imu` |
| sils | `imu`, `truth` |
| sim | `truth` |

## 3. 各ストリームの列

#### imu（`imu.csv`）

由来: IMU+ESKF (0x40) ／ 公称レート: 400 Hz ／ 必須: 必須

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ（SILS は仮想時計）。 制御周期が新しい IMU 標本を得られなかった周期では、前の IMU 標本と同じ値が連続する（実機で観測済み。行の一意な識別には `seq` を使うこと）。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `gyro_x` | float | rad/s | 推定器入力の角速度 X（機体座標系、フィルタ後）。 |
| `gyro_y` | float | rad/s | 推定器入力の角速度 Y（機体座標系、フィルタ後）。 |
| `gyro_z` | float | rad/s | 推定器入力の角速度 Z（機体座標系、フィルタ後）。 |
| `accel_x` | float | m/s^2 | 推定器入力の加速度 X（機体座標系、フィルタ後）。 |
| `accel_y` | float | m/s^2 | 推定器入力の加速度 Y（機体座標系、フィルタ後）。 |
| `accel_z` | float | m/s^2 | 推定器入力の加速度 Z（機体座標系、フィルタ後）。 |
| `gyro_raw_x` | float | rad/s | フィルタ前の生角速度 X。vehicle ファームは IMU 側 LPF を持たない ため raw == filtered（電文互換のため両方送っている）。 |
| `gyro_raw_y` | float | rad/s | フィルタ前の生角速度 Y（vehicle では gyro_y と同値）。 |
| `gyro_raw_z` | float | rad/s | フィルタ前の生角速度 Z（vehicle では gyro_z と同値）。 |
| `accel_raw_x` | float | m/s^2 | フィルタ前の生加速度 X（vehicle では accel_x と同値）。 |
| `accel_raw_y` | float | m/s^2 | フィルタ前の生加速度 Y（vehicle では accel_y と同値）。 |
| `accel_raw_z` | float | m/s^2 | フィルタ前の生加速度 Z（vehicle では accel_z と同値）。 |

#### attitude（`attitude.csv`）

由来: IMU+ESKF (0x40) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。imu.csv と同一パケット 由来なので、同じ行番号の imu.csv と同じ値になる。制御周期が 新しい IMU 標本を得られなかった周期では、前の IMU 標本と同じ 値が連続する（実機で観測済み。行の一意な識別には `seq` を 使うこと）。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `quat_w` | float | unitless | 姿勢推定クォータニオンの実部 w（機体座標系）。 |
| `quat_x` | float | unitless | 姿勢推定クォータニオンの虚部 x。 |
| `quat_y` | float | unitless | 姿勢推定クォータニオンの虚部 y。 |
| `quat_z` | float | unitless | 姿勢推定クォータニオンの虚部 z。 |
| `gyro_bias_x` | float | rad/s | ESKF が推定したジャイロバイアス X。 |
| `gyro_bias_y` | float | rad/s | ESKF が推定したジャイロバイアス Y。 |
| `gyro_bias_z` | float | rad/s | ESKF が推定したジャイロバイアス Z。 |
| `accel_bias_x` | float | m/s^2 | ESKF が推定した加速度バイアス X。 |
| `accel_bias_y` | float | m/s^2 | ESKF が推定した加速度バイアス Y。 |
| `accel_bias_z` | float | m/s^2 | ESKF が推定した加速度バイアス Z。 |

#### posvel（`posvel.csv`）

由来: PosVel (0x41) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。制御周期が新しい IMU 標本を得られなかった周期では、前の IMU 標本と同じ値が連続する （実機で観測済み。行の一意な識別には `seq` を使うこと）。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `pos_x` | float | m | ESKF が推定した位置 X（NED 座標系）。 |
| `pos_y` | float | m | ESKF が推定した位置 Y（NED 座標系）。 |
| `pos_z` | float | m | ESKF が推定した位置 Z（NED 座標系、下向き正）。 |
| `vel_x` | float | m/s | ESKF が推定した速度 X（NED 座標系）。 |
| `vel_y` | float | m/s | ESKF が推定した速度 Y（NED 座標系）。 |
| `vel_z` | float | m/s | ESKF が推定した速度 Z（NED 座標系、下向き正）。 |

#### rate_ref（`rate_ref.csv`）

由来: RateRef (unified packet 0x50 fixed part) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU 標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を 得られなかった周期ではこの値が前の周期と同じになる -- しかし rate_ref 自体は制御則がその周期に計算した新しい値であり、 timestamp_us が同じでも値は異なり得る（実機で観測済み）。 行の対応付けには timestamp_us ではなく `seq` を使うこと。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `rate_ref_roll` | float | rad/s | 内側ループ（レート制御）のロール角速度目標。 |
| `rate_ref_pitch` | float | rad/s | 内側ループ（レート制御）のピッチ角速度目標。 |
| `rate_ref_yaw` | float | rad/s | 内側ループ（レート制御）のヨー角速度目標。 |

#### motor（`motor.csv`）

由来: Duty400 (0x4A) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU 標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を 得られなかった周期ではこの値が前の周期と同じになる -- しかし duty 自体はミキサーがその周期に計算した新しい値であり、 timestamp_us が同じでも値は異なり得る（実機で観測済み、 rate_ref と同じ理由）。行の対応付けには timestamp_us ではなく `seq` を使うこと。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `duty_FR` | float | 0..1 | 前右モータの実際の duty 比。`sf sysid fit` のプラント入力 （レートループ同定）。 |
| `duty_RR` | float | 0..1 | 後右モータの実際の duty 比。 |
| `duty_RL` | float | 0..1 | 後左モータの実際の duty 比。 |
| `duty_FL` | float | 0..1 | 前左モータの実際の duty 比。 |

#### ctrl_output（`ctrl_output.csv`）

由来: ControlOutput400 (0x4B) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU 標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を 得られなかった周期ではこの値が前の周期と同じになる -- しかし 指令推力・トルク自体は制御則がその周期に計算した新しい値であり、 timestamp_us が同じでも値は異なり得る（実機で観測済み、 rate_ref と同じ理由）。行の対応付けには timestamp_us ではなく `seq` を使うこと。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `thrust` | float | N | ミキサー手前のコントローラ指令推力（合計）。どのミキサーで 飛んだかに依存しないプラント入力。 |
| `torque_roll` | float | N*m | ミキサー手前のコントローラ指令ロールトルク。 |
| `torque_pitch` | float | N*m | ミキサー手前のコントローラ指令ピッチトルク。 |
| `torque_yaw` | float | N*m | ミキサー手前のコントローラ指令ヨートルク。 |

#### flight_phase（`flight_phase.csv`）

由来: FlightPhase400 (0x4C) ／ 公称レート: 400 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。imu.csv と同一パケット由来で、 同じ `seq` の imu.csv 行と同じ値になる（重複し得る。行の識別は `seq`）。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `flight_state` | int | enum | 飛行状態（FlightState）を 400Hz で記録。status.csv の同名列は 1Hz なので、状態遷移の時刻はこちらで読むこと。 |
| `flip_phase` | int | enum | フリップ列生成器のフェーズ。0=Idle（未係合）, 1=Boost, 2=Spin, 3=Brake, 4=Recover, 5=Done。 |
| `flip_result` | int | enum | フリップの結果（FlipResult）。0=None, 1=Ok, 2=AbortedSpinTimeout, 3=AbortedGyroLimit, 4=AbortedRecoverTimeout。次のフリップが始まる まで直前の結果を保持する（disarm 中は 0）。 |
| `flip_phi` | float | rad | フリップ開始からの積算回転角（符号付き ∫ω dt をフリップ方向に正に 取ったもの、0 未満はクランプ）。Idle では 0。電文は rad×1000 の int16 （分解能 0.001 rad）。 |

#### flight_flags（`flight_flags.csv`）

由来: FlightFlags (0x4D) ／ 公称レート: 50 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ（統合パケット最終サンプルの IMU 時刻）。 |
| `pilot_arm` | int | 0/1 | 送信機の ARM スイッチ（制御フラグ bit0）。 |
| `pilot_flip` | int | 0/1 | 送信機の FLIP ボタン（制御フラグ bit1）。 |
| `flip_ready` | int | 0/1 | 制御器のフリップ実行条件 C2-C8 が成立（ControllerStatus.flip_ready）。 制御器が最後に発行した値で、disarm 中は更新されない（flight_phase の flight_state と合わせて読む）。 |
| `flip_block_reason` | int | enum | フリップ不成立理由（FlipBlockReason）。0=None, 1=NotFlying, 2=TooLow, 3=NotSteady, 4=BatteryLow, 5=EstimatorUnhealthy, 6=Cooldown, 7=Busy, 8=SourceConflict, 9=Disabled（flip.enable=0）。flip_ready=0 のときのみ意味を持つ。 |
| `arm_block` | int | enum | ARM 前判定の阻害理由（ArmBlock、SystemMode.arm_block）。0=None（判定を通る）, 1=Pairing, 2=Battery, 3=Calibrating, 4=BenchRelevel, 5=TiltPending, 6=TiltMismatch。 |
| `attitude_mismatch` | int | 0/1 | 地上で推定姿勢が重力方向と不一致（SystemStatus.attitude_mismatch）。 |
| `attitude_verified` | int | 0/1 | 地上で姿勢チェックが判定済みかつ一致（SystemStatus.attitude_verified）。ARM に必須。 |

#### attitude_loop（`attitude_loop.csv`）

由来: AttitudeLoop200 (0x4E) ／ 公称レート: 200 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。imu.csv の同じ `seq` の行と 同じ値（IMU 標本の再利用で重複し得る。行の識別は `seq`）。 |
| `seq` | int | n/a | 制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。 |
| `att_sp_roll` | float | rad | ロール: 姿勢PIDが「実際に」使った目標（トリムとテスト信号を足した後）。 |
| `att_sp_pitch` | float | rad | ピッチ: 姿勢PIDが「実際に」使った目標（トリムとテスト信号を足した後）。 |
| `tilt_roll` | float | rad | ロール: 推定器の傾き（オイラー角）。 |
| `tilt_pitch` | float | rad | ピッチ: 推定器の傾き（オイラー角）。 |
| `att_p_roll` | float | rad/s | ロール: 姿勢PIDの比例項。 |
| `att_p_pitch` | float | rad/s | ピッチ: 姿勢PIDの比例項。 |
| `att_i_roll` | float | rad/s | ロール: 姿勢PIDの積分項。 |
| `att_i_pitch` | float | rad/s | ピッチ: 姿勢PIDの積分項。 |
| `att_d_roll` | float | rad/s | ロール: 姿勢PIDの微分項（測定値微分）。 |
| `att_d_pitch` | float | rad/s | ピッチ: 姿勢PIDの微分項（測定値微分）。 |
| `att_out_roll` | float | rad/s | ロール: 姿勢PIDの出力 = レート目標（レート側の試験信号を足す前）。 |
| `att_out_pitch` | float | rad/s | ピッチ: 姿勢PIDの出力 = レート目標（レート側の試験信号を足す前）。 |
| `rate_i_roll` | float | Nm | ロール: レートPIDの積分項。 |
| `rate_i_pitch` | float | Nm | ピッチ: レートPIDの積分項。 |
| `rate_pre_roll` | float | Nm | ロール: レートPIDの出力（クランプ前、P+I+D）。 |
| `rate_pre_pitch` | float | Nm | ピッチ: レートPIDの出力（クランプ前、P+I+D）。 |
| `rate_out_roll` | float | Nm | ロール: レートPIDの出力（クランプ後）。 |
| `rate_out_pitch` | float | Nm | ピッチ: レートPIDの出力（クランプ後）。 |
| `tilt_excite` | float | rad | 今周期に姿勢目標へ加えた傾きテスト信号の値（軸は excite_axis）。テスト信号が無いときは 0。 |
| `excite_active` | int | 0/1 | 傾きテスト信号が実行中（フェードアウト中を含む）。 |
| `excite_axis` | int | 0/1 | テスト信号の軸。0=ロール, 1=ピッチ（excite_active=1 のときのみ意味を持つ）。 |
| `att_out_sat_roll` | int | 0/1 | ロール: 姿勢PIDの出力クランプが作動。 |
| `att_i_lim_roll` | int | 0/1 | ロール: 姿勢PIDの積分器が抑制された（アンチワインドアップ・保険クランプ・積分停止）。 |
| `rate_out_sat_roll` | int | 0/1 | ロール: レートPIDの出力クランプが作動。 |
| `rate_i_lim_roll` | int | 0/1 | ロール: レートPIDの積分器が抑制された。 |
| `att_out_sat_pitch` | int | 0/1 | ピッチ: 姿勢PIDの出力クランプが作動。 |
| `att_i_lim_pitch` | int | 0/1 | ピッチ: 姿勢PIDの積分器が抑制された（アンチワインドアップ・保険クランプ・積分停止）。 |
| `rate_out_sat_pitch` | int | 0/1 | ピッチ: レートPIDの出力クランプが作動。 |
| `rate_i_lim_pitch` | int | 0/1 | ピッチ: レートPIDの積分器が抑制された。 |
| `integration_held` | int | 0/1 | 接地中の積分保持（INV-1 付記）が有効。レートPIDの積分器が更新されていない。 |
| `excite_stop_reason` | int | enum | 傾きテスト信号の直近の停止/拒否理由（TiltExciteStop）。0=なし, 1=完走, 2=スティック操作, 3=モード変更, 4=飛行フェーズ変更, 5=制御器リセット, 6=宙返り開始, 7=リンク途絶, 8=拒否:空中でない, 9=拒否:ALT_HOLD でない, 10=拒否:スティック非中立, 11=拒否:実行中/宙返り中, 12=拒否:引数が範囲外。最後の事象を保持する。 |

#### pilot（`pilot.csv`）

由来: Control (0x42) ／ 公称レート: 50 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `throttle` | float | 0..1 | 操縦スティックのスロットル入力。 |
| `roll` | float | -1..1 | 操縦スティックのロール入力。 |
| `pitch` | float | -1..1 | 操縦スティックのピッチ入力。 |
| `yaw` | float | -1..1 | 操縦スティックのヨー入力。 |

#### ctrl_ref（`ctrl_ref.csv`）

由来: CtrlRef (0x48) ／ 公称レート: 50 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `flight_mode` | int | enum | 飛行モード。0=ACRO, 1=STABILIZE, 2=ALT_HOLD, 3=POS_HOLD。 |
| `angle_ref_roll` | float | rad | 外側ループ（姿勢制御）のロール角目標。 |
| `angle_ref_pitch` | float | rad | 外側ループ（姿勢制御）のピッチ角目標。 |
| `total_thrust` | float | N | コントローラが計算した合計推力指令（50Hz）。 |
| `duty_FR` | float | 0..1 | 前右モータの duty 比（50Hz、CtrlRef パケット由来）。400Hz の 実測値は motor.csv を使うこと。 |
| `duty_RR` | float | 0..1 | 後右モータの duty 比（50Hz、CtrlRef パケット由来）。 |
| `duty_RL` | float | 0..1 | 後左モータの duty 比（50Hz、CtrlRef パケット由来）。 |
| `duty_FL` | float | 0..1 | 前左モータの duty 比（50Hz、CtrlRef パケット由来）。 |
| `alt_setpoint` | float | m | 高度保持の目標高度（ALT_HOLD/POS_HOLD）。 |
| `alt_vel_target` | float | m/s | 高度制御の目標上昇率。 |
| `climb_rate_cmd` | float | m/s | 操縦入力から生成した上昇率指令。 |
| `pos_setpoint_x` | float | m | 水平位置保持の目標位置 X（POS_HOLD、NED 座標系）。 |
| `pos_setpoint_y` | float | m | 水平位置保持の目標位置 Y（POS_HOLD、NED 座標系）。 |

#### baro（`baro.csv`）

由来: Baro (0x45) ／ 公称レート: 50 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `altitude` | float | m | 気圧高度（相対値、基準は起動時気圧）。 |
| `pressure` | float | Pa | 気圧。本書の SI 規約どおり Pa で統一する。電文上は hPa で 送られる（data_stream_wire.hpp の WireBaro 構造体コメント 「電文上は hPa、ファーム内部は Pa」参照）ため、変換時に ×100 して記録する。 |

#### tof_bottom（`tof_bottom.csv`）

由来: ToF bottom (0x44) ／ 公称レート: 30 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `distance` | float | m | 下向き ToF センサが測定した距離。 |
| `status` | int | enum | センサ状態。0 = 有効値。 |

#### tof_front（`tof_front.csv`）

由来: ToF front (0x47) ／ 公称レート: 30 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `distance` | float | m | 前向き ToF センサが測定した距離。 |
| `status` | int | enum | センサ状態。0 = 有効値。 |

#### flow（`flow.csv`）

由来: Flow (0x43) ／ 公称レート: 100 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `dx` | int | counts | オプティカルフローの X 方向積算カウント。 |
| `dy` | int | counts | オプティカルフローの Y 方向積算カウント。 |
| `quality` | int | 0..255 | フローセンサの信頼度指標。 |

#### mag（`mag.csv`）

由来: Mag (0x46) ／ 公称レート: 25 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `x` | float | uT | 地磁気 X（機体座標系）。 |
| `y` | float | uT | 地磁気 Y（機体座標系）。 |
| `z` | float | uT | 地磁気 Z（機体座標系）。 |

#### status（`status.csv`）

由来: Status (0x4F) ／ 公称レート: 1 Hz ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。Status パケットは uptime_ms しか持たないため timestamp_us = uptime_ms * 1000。 |
| `uptime_ms` | int | ms | 起動からの経過時間。 |
| `voltage` | float | V | バッテリ電圧。 |
| `current_ma` | float | mA | バッテリ電流。StatusPacket v3 (57B) 以降のみ送信。旧ファーム （v1/v2）を読んだ場合はこの列が空欄になる。 |
| `flight_state` | int | enum | 飛行状態（FlightState、起動シーケンス〜飛行〜着陸）。 |
| `sensor_health` | int | bitmask | センサ健全性のビットマスク。 |
| `eskf_status` | int | bitmask | ESKF 状態のビットマスク。bit0 = 推定器初期化済み。 |
| `reset_reason` | int | enum | 起動時リセット理由（esp_reset_reason()）。1=POWERON, 3=SW, 4=PANIC, 5=INT_WDT, 6=TASK_WDT, 9=BROWNOUT 等。 |
| `pid_roll_kp` | float | unitless (gain) | ロールレート PID の比例ゲイン（時刻付きで記録することで飛行中の 自動チューニングによる変更を追える）。 |
| `pid_roll_ti` | float | s | ロールレート PID の積分時間。 |
| `pid_roll_td` | float | s | ロールレート PID の微分時間。 |
| `pid_pitch_kp` | float | unitless (gain) | ピッチレート PID の比例ゲイン。 |
| `pid_pitch_ti` | float | s | ピッチレート PID の積分時間。 |
| `pid_pitch_td` | float | s | ピッチレート PID の微分時間。 |
| `pid_yaw_kp` | float | unitless (gain) | ヨーレート PID の比例ゲイン。 |
| `pid_yaw_ti` | float | s | ヨーレート PID の積分時間。 |
| `pid_yaw_td` | float | s | ヨーレート PID の微分時間。 |

#### eskf_cov（`eskf_cov.csv`）

由来: ESKF P-diag (0x49) ／ 公称レート: (可変/事象駆動) ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | 機体起動基準のマイクロ秒タイムスタンプ。 |
| `p_pos_x` | float | m^2 | ESKF 共分散行列 P の対角成分、位置 X の分散。 |
| `p_pos_y` | float | m^2 | ESKF 共分散行列 P の対角成分、位置 Y の分散。 |
| `p_pos_z` | float | m^2 | ESKF 共分散行列 P の対角成分、位置 Z の分散。 |
| `p_vel_x` | float | (m/s)^2 | ESKF 共分散行列 P の対角成分、速度 X の分散。 |
| `p_vel_y` | float | (m/s)^2 | ESKF 共分散行列 P の対角成分、速度 Y の分散。 |
| `p_vel_z` | float | (m/s)^2 | ESKF 共分散行列 P の対角成分、速度 Z の分散。 |
| `p_att_x` | float | rad^2 | ESKF 共分散行列 P の対角成分、姿勢誤差角 X の分散。 |
| `p_att_y` | float | rad^2 | ESKF 共分散行列 P の対角成分、姿勢誤差角 Y の分散。 |
| `p_att_z` | float | rad^2 | ESKF 共分散行列 P の対角成分、姿勢誤差角 Z の分散。 |
| `p_bg_x` | float | (rad/s)^2 | ESKF 共分散行列 P の対角成分、ジャイロバイアス X の分散。 |
| `p_bg_y` | float | (rad/s)^2 | ESKF 共分散行列 P の対角成分、ジャイロバイアス Y の分散。 |
| `p_bg_z` | float | (rad/s)^2 | ESKF 共分散行列 P の対角成分、ジャイロバイアス Z の分散。 |
| `p_ba_x` | float | (m/s^2)^2 | ESKF 共分散行列 P の対角成分、加速度バイアス X の分散。 |
| `p_ba_y` | float | (m/s^2)^2 | ESKF 共分散行列 P の対角成分、加速度バイアス Y の分散。 |
| `p_ba_z` | float | (m/s^2)^2 | ESKF 共分散行列 P の対角成分、加速度バイアス Z の分散。 |

#### truth（`truth.csv`）

由来: sils/sim ／ 公称レート: (可変/事象駆動) ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | シミュレータの仮想時計によるマイクロ秒タイムスタンプ。 |
| `pos_x` | float | m | 物理モデルの真の位置 X（NED 座標系）。 |
| `pos_y` | float | m | 物理モデルの真の位置 Y（NED 座標系）。 |
| `pos_z` | float | m | 物理モデルの真の位置 Z（NED 座標系、下向き正）。 |
| `quat_w` | float | unitless | 物理モデルの真の姿勢クォータニオン実部 w。 |
| `quat_x` | float | unitless | 物理モデルの真の姿勢クォータニオン虚部 x。 |
| `quat_y` | float | unitless | 物理モデルの真の姿勢クォータニオン虚部 y。 |
| `quat_z` | float | unitless | 物理モデルの真の姿勢クォータニオン虚部 z。 |
| `vel_x` | float | m/s | 物理モデルの真の速度 X（NED 座標系）。 |
| `vel_y` | float | m/s | 物理モデルの真の速度 Y（NED 座標系）。 |
| `vel_z` | float | m/s | 物理モデルの真の速度 Z（NED 座標系、下向き正）。 |
| `rate_x` | float | rad/s | 物理モデルの真の角速度 X（機体座標系）。 |
| `rate_y` | float | rad/s | 物理モデルの真の角速度 Y（機体座標系）。 |
| `rate_z` | float | rad/s | 物理モデルの真の角速度 Z（機体座標系）。 |

#### events（`events.csv`）

由来: sils ／ 公称レート: (可変/事象駆動) ／ 必須: 任意

| 列名 | 型 | 単位 | 説明 |
|---|---|---|---|
| `timestamp_us` | int | us | シミュレータの仮想時計によるマイクロ秒タイムスタンプ。 |
| `event` | str | n/a | 事象名（シナリオ入力: モード切替・ステップ入力等）。 |
| `value` | str | n/a | 事象の値（自由形式の文字列。数値の場合も文字列化して記録）。 |

## 4. meta.json

| キー | 型 | 説明 |
|---|---|---|
| `format` | str | 固定文字列 "stampfly-flight-log"。 |
| `version` | int | 形式のバージョン番号（本書は v1）。 |
| `source` | str | 取得元。"vehicle" / "sils" / "sim" のいずれか。 |
| `created_at` | str | バンドル生成日時。タイムゾーン付き ISO 8601 形式。 |
| `tool` | object | 生成ツールの情報。{name, version, git_hash} を持つ。git_hash は リポジトリルートで `git rev-parse --short HEAD` が取得できたときのみ 値が入り、それ以外は null。 |
| `firmware` | object\|null | 分かる場合のみのファーム情報 {version, git_hash}。不明なら null。 |
| `vehicle_id` | str\|null | 機体固有の短い ID。Wi-Fi STA MAC アドレスの下位 3 バイトを小文字 16 進 6 桁で 表記したもの（例: MAC 7c:df:a1:3b:4e:5f -> "3b4e5f"）。複数の機体のログを区別する。 実機取得では Status パケット v4（60B）以降から取得し、旧ファームでは null。 SILS はホストシムの固定 MAC に由来する固定値 "000001"。任意フィールド （旧一式には無い）。 |
| `capture` | object\|null | 実機取得時の接続情報 {ip, port, duration_s}。SILS・シミュレータでは null。 |
| `streams` | object | ストリーム名 -> 要約統計の辞書。各要約は {rows, first_timestamp_us, last_timestamp_us, nominal_rate_hz, measured_rate_hz} を持つ。 measured_rate_hz は先頭・末尾のタイムスタンプと行数から計算した 実測レート。 |
| `derived` | bool | 一次記録は false。整列表など解析時に作った派生物は true。 |
| `notes` | str\|null | 自由記述の注記（例: "repeated timestamps: 1561 (imu)" のような、 制御周期が IMU 標本を再利用した回数の記録。JSONL 変換で imu の seq に対応付けられなかった行数も記録する）。 |

`schema.json` はこの文書のもとになった `protocol/spec/flight_log.yaml` から、バンドルに実際に含まれるストリームだけを抜き出して埋め込む （`lib/sflog/schema.py` の `schema_for()` が生成）。

---

<a id="english"></a>

## 1. Overview

A StampFly flight-log bundle (`.sflog.zip`, fixed extension) packs one zip file per flight/simulation run, containing `meta.json` (capture conditions), `schema.json` (column definitions), and one CSV per packet type, all flat (no subfolders). Decision document: `docs/plans/flight-log-format-plan.md`.

### Container

Type: zip (deflate compression) / Extension: `.sflog.zip` / Layout: flat (no subfolders). Readers also accept an already-extracted directory with the same layout. Unknown files are ignored.

### File naming

| Source | Naming pattern |
|---|---|
| vehicle | `flight_<YYYYMMDD>T<HHMMSS>.sflog.zip` |
| SILS | `sils_<scenario>_<YYYYMMDD>T<HHMMSS>.sflog.zip` |
| sim | `sim_<backend>_<YYYYMMDD>T<HHMMSS>.sflog.zip` |

### CSV rules

Encoding utf-8, header row, no comment rows. Column 1 is always `timestamp_us` (int). Numbers use `%.7g`. A cell is empty ONLY when the firmware version that produced this file does not send that field at all (see each column's description_ja/ description_en below for known cases). An empty cell never means "value held from an earlier sample" -- multi-rate alignment/interpolation is a read-time operation performed by lib/sflog/align.py and is never written into a primary-record CSV.

### Units (SI)

| Quantity | Unit |
|---|---|
| timestamp | us (microseconds) |
| angle | rad |
| angular_rate | rad/s |
| acceleration | m/s^2 |
| position | m (NED frame) |
| velocity | m/s (NED frame) |
| distance | m |
| thrust | N |
| torque | N*m |
| duty | 0..1 (fraction, dimensionless) |
| voltage | V |
| current | mA |
| magnetic_field | uT |
| pressure | Pa |
| quaternion | unitless (w,x,y,z) |

## 2. Stream list

| Stream | File | Source | Nominal rate | Required |
|---|---|---|---|---|
| `imu` | `imu.csv` | IMU+ESKF (0x40) | 400 Hz | yes |
| `attitude` | `attitude.csv` | IMU+ESKF (0x40) | 400 Hz | - |
| `posvel` | `posvel.csv` | PosVel (0x41) | 400 Hz | - |
| `rate_ref` | `rate_ref.csv` | RateRef (unified packet 0x50 fixed part) | 400 Hz | - |
| `motor` | `motor.csv` | Duty400 (0x4A) | 400 Hz | - |
| `ctrl_output` | `ctrl_output.csv` | ControlOutput400 (0x4B) | 400 Hz | - |
| `flight_phase` | `flight_phase.csv` | FlightPhase400 (0x4C) | 400 Hz | - |
| `flight_flags` | `flight_flags.csv` | FlightFlags (0x4D) | 50 Hz | - |
| `attitude_loop` | `attitude_loop.csv` | AttitudeLoop200 (0x4E) | 200 Hz | - |
| `pilot` | `pilot.csv` | Control (0x42) | 50 Hz | - |
| `ctrl_ref` | `ctrl_ref.csv` | CtrlRef (0x48) | 50 Hz | - |
| `baro` | `baro.csv` | Baro (0x45) | 50 Hz | - |
| `tof_bottom` | `tof_bottom.csv` | ToF bottom (0x44) | 30 Hz | - |
| `tof_front` | `tof_front.csv` | ToF front (0x47) | 30 Hz | - |
| `flow` | `flow.csv` | Flow (0x43) | 100 Hz | - |
| `mag` | `mag.csv` | Mag (0x46) | 25 Hz | - |
| `status` | `status.csv` | Status (0x4F) | 1 Hz | - |
| `eskf_cov` | `eskf_cov.csv` | ESKF P-diag (0x49) | (variable / event-driven) | - |
| `truth` | `truth.csv` | sils/sim | (variable / event-driven) | - |
| `events` | `events.csv` | sils | (variable / event-driven) | - |

### Required streams per source

Streams `sf log check` requires depending on `meta.json`'s `source` (the "Required" column above is the vehicle default).

| Source | Required streams |
|---|---|
| vehicle | `imu` |
| sils | `imu`, `truth` |
| sim | `truth` |

## 3. Columns per stream

#### imu (`imu.csv`)

Source: IMU+ESKF (0x40) / Nominal rate: 400 Hz / Required: yes

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp (SILS: virtual clock). Repeats the previous cycle's value when a control cycle did not receive a new IMU sample (observed on real hardware -- use `seq` to uniquely identify a row). |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `gyro_x` | float | rad/s | Estimator-input angular rate X (body frame, post-filter). |
| `gyro_y` | float | rad/s | Estimator-input angular rate Y (body frame, post-filter). |
| `gyro_z` | float | rad/s | Estimator-input angular rate Z (body frame, post-filter). |
| `accel_x` | float | m/s^2 | Estimator-input acceleration X (body frame, post-filter). |
| `accel_y` | float | m/s^2 | Estimator-input acceleration Y (body frame, post-filter). |
| `accel_z` | float | m/s^2 | Estimator-input acceleration Z (body frame, post-filter). |
| `gyro_raw_x` | float | rad/s | Pre-filter raw angular rate X. firmware/vehicle has no IMU-side LPF, so raw == filtered here (sent for wire compatibility with firmware that does filter). |
| `gyro_raw_y` | float | rad/s | Pre-filter raw angular rate Y (equals gyro_y on vehicle). |
| `gyro_raw_z` | float | rad/s | Pre-filter raw angular rate Z (equals gyro_z on vehicle). |
| `accel_raw_x` | float | m/s^2 | Pre-filter raw acceleration X (equals accel_x on vehicle). |
| `accel_raw_y` | float | m/s^2 | Pre-filter raw acceleration Y (equals accel_y on vehicle). |
| `accel_raw_z` | float | m/s^2 | Pre-filter raw acceleration Z (equals accel_z on vehicle). |

#### attitude (`attitude.csv`)

Source: IMU+ESKF (0x40) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. Comes from the same packet as imu.csv, so the value matches imu.csv at the same row index. Repeats the previous cycle's value when a control cycle did not receive a new IMU sample (observed on real hardware -- use `seq` to uniquely identify a row). |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `quat_w` | float | unitless | Attitude estimate quaternion real part w (body frame). |
| `quat_x` | float | unitless | Attitude estimate quaternion imaginary part x. |
| `quat_y` | float | unitless | Attitude estimate quaternion imaginary part y. |
| `quat_z` | float | unitless | Attitude estimate quaternion imaginary part z. |
| `gyro_bias_x` | float | rad/s | ESKF-estimated gyro bias X. |
| `gyro_bias_y` | float | rad/s | ESKF-estimated gyro bias Y. |
| `gyro_bias_z` | float | rad/s | ESKF-estimated gyro bias Z. |
| `accel_bias_x` | float | m/s^2 | ESKF-estimated accelerometer bias X. |
| `accel_bias_y` | float | m/s^2 | ESKF-estimated accelerometer bias Y. |
| `accel_bias_z` | float | m/s^2 | ESKF-estimated accelerometer bias Z. |

#### posvel (`posvel.csv`)

Source: PosVel (0x41) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. Repeats the previous cycle's value when a control cycle did not receive a new IMU sample (observed on real hardware -- use `seq` to uniquely identify a row). |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `pos_x` | float | m | ESKF-estimated position X (NED frame). |
| `pos_y` | float | m | ESKF-estimated position Y (NED frame). |
| `pos_z` | float | m | ESKF-estimated position Z (NED frame, positive down). |
| `vel_x` | float | m/s | ESKF-estimated velocity X (NED frame). |
| `vel_y` | float | m/s | ESKF-estimated velocity Y (NED frame). |
| `vel_z` | float | m/s | ESKF-estimated velocity Z (NED frame, positive down). |

#### rate_ref (`rate_ref.csv`)

Source: RateRef (unified packet 0x50 fixed part) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. ControlTask reuses the IMU sample's own timestamp, so this repeats the previous cycle's value when no new IMU sample arrived that cycle -- however rate_ref itself is freshly computed by the control law every cycle, so its value can differ even when timestamp_us is identical (observed on real hardware). Use `seq`, not timestamp_us, to pair rows across streams. |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `rate_ref_roll` | float | rad/s | Inner-loop (rate control) roll angular-rate reference. |
| `rate_ref_pitch` | float | rad/s | Inner-loop (rate control) pitch angular-rate reference. |
| `rate_ref_yaw` | float | rad/s | Inner-loop (rate control) yaw angular-rate reference. |

#### motor (`motor.csv`)

Source: Duty400 (0x4A) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. Repeats the previous cycle's value when no new IMU sample arrived that cycle -- but the duty values themselves are freshly computed by the mixer every cycle, so they can differ even when timestamp_us is identical (observed on real hardware, same reason as rate_ref). Use `seq`, not timestamp_us, to pair rows across streams. |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `duty_FR` | float | 0..1 | Actual commanded duty ratio, front-right motor. The real plant input `sf sysid fit` uses for rate-loop identification. |
| `duty_RR` | float | 0..1 | Actual commanded duty ratio, rear-right motor. |
| `duty_RL` | float | 0..1 | Actual commanded duty ratio, rear-left motor. |
| `duty_FL` | float | 0..1 | Actual commanded duty ratio, front-left motor. |

#### ctrl_output (`ctrl_output.csv`)

Source: ControlOutput400 (0x4B) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. Repeats the previous cycle's value when no new IMU sample arrived that cycle -- but the commanded thrust/torque themselves are freshly computed by the control law every cycle, so they can differ even when timestamp_us is identical (observed on real hardware, same reason as rate_ref). Use `seq`, not timestamp_us, to pair rows across streams. |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `thrust` | float | N | PRE-MIXER commanded total thrust. A mixer-agnostic plant input (does not depend on which mixer flew). |
| `torque_roll` | float | N*m | PRE-MIXER commanded roll body torque. |
| `torque_pitch` | float | N*m | PRE-MIXER commanded pitch body torque. |
| `torque_yaw` | float | N*m | PRE-MIXER commanded yaw body torque. |

#### flight_phase (`flight_phase.csv`)

Source: FlightPhase400 (0x4C) / Nominal rate: 400 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. Same packet as imu.csv, so equal to the imu.csv row with the same `seq` (may repeat; identify rows by `seq`). |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `flight_state` | int | enum | Flight state (FlightState) at 400 Hz. status.csv has the same column at only 1 Hz -- read state-transition times from this stream. |
| `flip_phase` | int | enum | Flip-sequencer phase. 0=Idle (not engaged), 1=Boost, 2=Spin, 3=Brake, 4=Recover, 5=Done. |
| `flip_result` | int | enum | Flip outcome (FlipResult). 0=None, 1=Ok, 2=AbortedSpinTimeout, 3=AbortedGyroLimit, 4=AbortedRecoverTimeout. Holds the last result until the next flip starts (0 while disarmed). |
| `flip_phi` | float | rad | Rotation angle accumulated since the flip started (integral of omega dt, positive along the flip direction, clamped at 0). 0 when Idle. Sent as int16 rad x 1000 (0.001 rad resolution). |

#### flight_flags (`flight_flags.csv`)

Source: FlightFlags (0x4D) / Nominal rate: 50 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp (IMU time of the unified packet's last sample). |
| `pilot_arm` | int | 0/1 | Transmitter ARM switch (control flags bit0). |
| `pilot_flip` | int | 0/1 | Transmitter FLIP button (control flags bit1). |
| `flip_ready` | int | 0/1 | Controller flip execution conditions C2-C8 hold (ControllerStatus.flip_ready). The last value the controller published; not updated while disarmed (read together with flight_phase.flight_state). |
| `flip_block_reason` | int | enum | Why a flip is blocked (FlipBlockReason). 0=None, 1=NotFlying, 2=TooLow, 3=NotSteady, 4=BatteryLow, 5=EstimatorUnhealthy, 6=Cooldown, 7=Busy, 8=SourceConflict, 9=Disabled (flip.enable=0). Meaningful only when flip_ready=0. |
| `arm_block` | int | enum | Pre-arm gate block reason (ArmBlock, SystemMode.arm_block). 0=None (gates pass), 1=Pairing, 2=Battery, 3=Calibrating, 4=BenchRelevel, 5=TiltPending, 6=TiltMismatch. |
| `attitude_mismatch` | int | 0/1 | On the ground the estimated attitude disagrees with gravity (SystemStatus.attitude_mismatch). |
| `attitude_verified` | int | 0/1 | On the ground the attitude check has judged and agrees (SystemStatus.attitude_verified). Required for ARM. |

#### attitude_loop (`attitude_loop.csv`)

Source: AttitudeLoop200 (0x4E) / Nominal rate: 200 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp; equal to the imu.csv row with the same `seq` (may repeat; identify rows by `seq`). |
| `seq` | int | n/a | Control-cycle sequential number. For a real vehicle capture: the unified packet (0x50) header sequence (16-bit, unwrapped by the capture tool) x 8 + the in-packet sub-index. For SILS: the control-cycle counter. When converted from legacy JSONL: the imu stream's row number, matched by (timestamp_us, occurrence order within that timestamp). Empty when no match is found. |
| `att_sp_roll` | float | rad | Roll: attitude-PID setpoint ACTUALLY used (after trim and test signal). |
| `att_sp_pitch` | float | rad | Pitch: attitude-PID setpoint ACTUALLY used (after trim and test signal). |
| `tilt_roll` | float | rad | Roll: estimator tilt (Euler angle). |
| `tilt_pitch` | float | rad | Pitch: estimator tilt (Euler angle). |
| `att_p_roll` | float | rad/s | Roll: attitude-PID proportional term. |
| `att_p_pitch` | float | rad/s | Pitch: attitude-PID proportional term. |
| `att_i_roll` | float | rad/s | Roll: attitude-PID integral term. |
| `att_i_pitch` | float | rad/s | Pitch: attitude-PID integral term. |
| `att_d_roll` | float | rad/s | Roll: attitude-PID derivative term (derivative on measurement). |
| `att_d_pitch` | float | rad/s | Pitch: attitude-PID derivative term (derivative on measurement). |
| `att_out_roll` | float | rad/s | Roll: attitude-PID output = rate setpoint (before any rate test signal). |
| `att_out_pitch` | float | rad/s | Pitch: attitude-PID output = rate setpoint (before any rate test signal). |
| `rate_i_roll` | float | Nm | Roll: rate-PID integral term. |
| `rate_i_pitch` | float | Nm | Pitch: rate-PID integral term. |
| `rate_pre_roll` | float | Nm | Roll: rate-PID output before the clamp (P+I+D). |
| `rate_pre_pitch` | float | Nm | Pitch: rate-PID output before the clamp (P+I+D). |
| `rate_out_roll` | float | Nm | Roll: rate-PID output after the clamp. |
| `rate_out_pitch` | float | Nm | Pitch: rate-PID output after the clamp. |
| `tilt_excite` | float | rad | Tilt test-signal value added to the attitude setpoint this cycle (axis = excite_axis); 0 when no test signal runs. |
| `excite_active` | int | 0/1 | Tilt test signal running (including fade-out). |
| `excite_axis` | int | 0/1 | Test-signal axis. 0=roll, 1=pitch (meaningful only when excite_active=1). |
| `att_out_sat_roll` | int | 0/1 | Roll: attitude-PID output clamp active. |
| `att_i_lim_roll` | int | 0/1 | Roll: attitude-PID integrator held (anti-windup, backstop clamp, or integration disabled). |
| `rate_out_sat_roll` | int | 0/1 | Roll: rate-PID output clamp active. |
| `rate_i_lim_roll` | int | 0/1 | Roll: rate-PID integrator held. |
| `att_out_sat_pitch` | int | 0/1 | Pitch: attitude-PID output clamp active. |
| `att_i_lim_pitch` | int | 0/1 | Pitch: attitude-PID integrator held (anti-windup, backstop clamp, or integration disabled). |
| `rate_out_sat_pitch` | int | 0/1 | Pitch: rate-PID output clamp active. |
| `rate_i_lim_pitch` | int | 0/1 | Pitch: rate-PID integrator held. |
| `integration_held` | int | 0/1 | Grounded integrator hold (INV-1 note) active: the rate-PID integrator is not updating. |
| `excite_stop_reason` | int | enum | Latest tilt test-signal stop/refusal reason (TiltExciteStop). 0=none, 1=completed, 2=stick moved, 3=mode changed, 4=flight phase changed, 5=controller reset, 6=flip started, 7=link lost, 8=rejected: not airborne, 9=rejected: not ALT_HOLD, 10=rejected: sticks not neutral, 11=rejected: busy/flip, 12=rejected: bad arguments. Holds the latest event. |

#### pilot (`pilot.csv`)

Source: Control (0x42) / Nominal rate: 50 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `throttle` | float | 0..1 | Pilot stick throttle input. |
| `roll` | float | -1..1 | Pilot stick roll input. |
| `pitch` | float | -1..1 | Pilot stick pitch input. |
| `yaw` | float | -1..1 | Pilot stick yaw input. |

#### ctrl_ref (`ctrl_ref.csv`)

Source: CtrlRef (0x48) / Nominal rate: 50 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `flight_mode` | int | enum | Flight mode. 0=ACRO, 1=STABILIZE, 2=ALT_HOLD, 3=POS_HOLD. |
| `angle_ref_roll` | float | rad | Outer-loop (attitude control) roll angle reference. |
| `angle_ref_pitch` | float | rad | Outer-loop (attitude control) pitch angle reference. |
| `total_thrust` | float | N | Controller-computed total thrust command (50 Hz). |
| `duty_FR` | float | 0..1 | Front-right motor duty ratio (50 Hz, from the CtrlRef packet). Prefer motor.csv for the 400 Hz measured value. |
| `duty_RR` | float | 0..1 | Rear-right motor duty ratio (50 Hz, from the CtrlRef packet). |
| `duty_RL` | float | 0..1 | Rear-left motor duty ratio (50 Hz, from the CtrlRef packet). |
| `duty_FL` | float | 0..1 | Front-left motor duty ratio (50 Hz, from the CtrlRef packet). |
| `alt_setpoint` | float | m | Altitude-hold target altitude (ALT_HOLD/POS_HOLD). |
| `alt_vel_target` | float | m/s | Altitude-loop target climb rate. |
| `climb_rate_cmd` | float | m/s | Climb-rate command derived from pilot input. |
| `pos_setpoint_x` | float | m | Position-hold target X (POS_HOLD, NED frame). |
| `pos_setpoint_y` | float | m | Position-hold target Y (POS_HOLD, NED frame). |

#### baro (`baro.csv`)

Source: Baro (0x45) / Nominal rate: 50 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `altitude` | float | m | Barometric altitude (relative to the power-on reference pressure). |
| `pressure` | float | Pa | Pressure, unified to Pa per this document's SI convention. The wire sends hPa (see the WireBaro struct comment in data_stream_wire.hpp: "hPa on the wire, Pa inside the firmware"), so the conversion multiplies by 100 before recording. |

#### tof_bottom (`tof_bottom.csv`)

Source: ToF bottom (0x44) / Nominal rate: 30 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `distance` | float | m | Distance measured by the downward-facing ToF sensor. |
| `status` | int | enum | Sensor status. 0 = valid reading. |

#### tof_front (`tof_front.csv`)

Source: ToF front (0x47) / Nominal rate: 30 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `distance` | float | m | Distance measured by the forward-facing ToF sensor. |
| `status` | int | enum | Sensor status. 0 = valid reading. |

#### flow (`flow.csv`)

Source: Flow (0x43) / Nominal rate: 100 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `dx` | int | counts | Optical flow accumulated count, X axis. |
| `dy` | int | counts | Optical flow accumulated count, Y axis. |
| `quality` | int | 0..255 | Flow sensor quality/confidence metric. |

#### mag (`mag.csv`)

Source: Mag (0x46) / Nominal rate: 25 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `x` | float | uT | Magnetic field X (body frame). |
| `y` | float | uT | Magnetic field Y (body frame). |
| `z` | float | uT | Magnetic field Z (body frame). |

#### status (`status.csv`)

Source: Status (0x4F) / Nominal rate: 1 Hz / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. The Status packet only carries uptime_ms, so timestamp_us = uptime_ms * 1000. |
| `uptime_ms` | int | ms | Elapsed time since boot. |
| `voltage` | float | V | Battery voltage. |
| `current_ma` | float | mA | Battery current. Sent only by StatusPacket v3 (57B) and later; empty when the source firmware only sent v1/v2. |
| `flight_state` | int | enum | Flight state (FlightState enum: boot sequence, flight, landing, ...). |
| `sensor_health` | int | bitmask | Sensor health bitmask. |
| `eskf_status` | int | bitmask | ESKF status bitmask. bit0 = estimator initialized. |
| `reset_reason` | int | enum | Boot-time reset reason from esp_reset_reason(). E.g. 1=POWERON, 3=SW, 4=PANIC, 5=INT_WDT, 6=TASK_WDT, 9=BROWNOUT. |
| `pid_roll_kp` | float | unitless (gain) | Roll-rate PID proportional gain (timestamped so an in-flight autotune/gain change over the flight can be traced). |
| `pid_roll_ti` | float | s | Roll-rate PID integral time. |
| `pid_roll_td` | float | s | Roll-rate PID derivative time. |
| `pid_pitch_kp` | float | unitless (gain) | Pitch-rate PID proportional gain. |
| `pid_pitch_ti` | float | s | Pitch-rate PID integral time. |
| `pid_pitch_td` | float | s | Pitch-rate PID derivative time. |
| `pid_yaw_kp` | float | unitless (gain) | Yaw-rate PID proportional gain. |
| `pid_yaw_ti` | float | s | Yaw-rate PID integral time. |
| `pid_yaw_td` | float | s | Yaw-rate PID derivative time. |

#### eskf_cov (`eskf_cov.csv`)

Source: ESKF P-diag (0x49) / Nominal rate: (variable / event-driven) / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Vehicle boot-relative microsecond timestamp. |
| `p_pos_x` | float | m^2 | ESKF covariance matrix P diagonal entry, position-X variance. |
| `p_pos_y` | float | m^2 | ESKF covariance matrix P diagonal entry, position-Y variance. |
| `p_pos_z` | float | m^2 | ESKF covariance matrix P diagonal entry, position-Z variance. |
| `p_vel_x` | float | (m/s)^2 | ESKF covariance matrix P diagonal entry, velocity-X variance. |
| `p_vel_y` | float | (m/s)^2 | ESKF covariance matrix P diagonal entry, velocity-Y variance. |
| `p_vel_z` | float | (m/s)^2 | ESKF covariance matrix P diagonal entry, velocity-Z variance. |
| `p_att_x` | float | rad^2 | ESKF covariance matrix P diagonal entry, attitude-error-angle-X variance. |
| `p_att_y` | float | rad^2 | ESKF covariance matrix P diagonal entry, attitude-error-angle-Y variance. |
| `p_att_z` | float | rad^2 | ESKF covariance matrix P diagonal entry, attitude-error-angle-Z variance. |
| `p_bg_x` | float | (rad/s)^2 | ESKF covariance matrix P diagonal entry, gyro-bias-X variance. |
| `p_bg_y` | float | (rad/s)^2 | ESKF covariance matrix P diagonal entry, gyro-bias-Y variance. |
| `p_bg_z` | float | (rad/s)^2 | ESKF covariance matrix P diagonal entry, gyro-bias-Z variance. |
| `p_ba_x` | float | (m/s^2)^2 | ESKF covariance matrix P diagonal entry, accel-bias-X variance. |
| `p_ba_y` | float | (m/s^2)^2 | ESKF covariance matrix P diagonal entry, accel-bias-Y variance. |
| `p_ba_z` | float | (m/s^2)^2 | ESKF covariance matrix P diagonal entry, accel-bias-Z variance. |

#### truth (`truth.csv`)

Source: sils/sim / Nominal rate: (variable / event-driven) / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Microsecond timestamp from the simulator's virtual clock. |
| `pos_x` | float | m | Physics-model ground-truth position X (NED frame). |
| `pos_y` | float | m | Physics-model ground-truth position Y (NED frame). |
| `pos_z` | float | m | Physics-model ground-truth position Z (NED frame, positive down). |
| `quat_w` | float | unitless | Physics-model ground-truth attitude quaternion real part w. |
| `quat_x` | float | unitless | Physics-model ground-truth attitude quaternion imaginary part x. |
| `quat_y` | float | unitless | Physics-model ground-truth attitude quaternion imaginary part y. |
| `quat_z` | float | unitless | Physics-model ground-truth attitude quaternion imaginary part z. |
| `vel_x` | float | m/s | Physics-model ground-truth velocity X (NED frame). |
| `vel_y` | float | m/s | Physics-model ground-truth velocity Y (NED frame). |
| `vel_z` | float | m/s | Physics-model ground-truth velocity Z (NED frame, positive down). |
| `rate_x` | float | rad/s | Physics-model ground-truth angular rate X (body frame). |
| `rate_y` | float | rad/s | Physics-model ground-truth angular rate Y (body frame). |
| `rate_z` | float | rad/s | Physics-model ground-truth angular rate Z (body frame). |

#### events (`events.csv`)

Source: sils / Nominal rate: (variable / event-driven) / Required: no

| Column | Type | Unit | Description |
|---|---|---|---|
| `timestamp_us` | int | us | Microsecond timestamp from the simulator's virtual clock. |
| `event` | str | n/a | Event name (scenario input: mode switch, step input, etc.). |
| `value` | str | n/a | Event value (free-form string; numeric values are stringified). |

## 4. meta.json

| Key | Type | Description |
|---|---|---|
| `format` | str | Fixed literal string "stampfly-flight-log". |
| `version` | int | Format version number (this document defines v1). |
| `source` | str | Capture origin, one of "vehicle", "sils", "sim". |
| `created_at` | str | Bundle creation timestamp, ISO 8601 with timezone. |
| `tool` | object | Generating tool info: {name, version, git_hash}. git_hash is set only when `git rev-parse --short HEAD` succeeds at the repository root, otherwise null. |
| `firmware` | object\|null | Firmware info {version, git_hash} when known, otherwise null. |
| `vehicle_id` | str\|null | Short vehicle-unique ID: the lower 3 bytes of the Wi-Fi STA MAC address as 6 lower-case hex digits (e.g. MAC 7c:df:a1:3b:4e:5f -> "3b4e5f"), to tell the logs of different vehicles apart. For a real capture it comes from the Status packet v4 (60B) or later and is null for older firmware. SILS reports the fixed value "000001" (from the host shim's fixed MAC). Optional field (absent from older bundles). |
| `capture` | object\|null | Vehicle capture connection info {ip, port, duration_s}. Null for SILS/sim sources. |
| `streams` | object | Dict of stream name -> summary stats {rows, first_timestamp_us, last_timestamp_us, nominal_rate_hz, measured_rate_hz}. measured_rate_hz is computed from row count and the first/last timestamps. |
| `derived` | bool | false for a primary record; true for a derived product such as an aligned table. |
| `notes` | str\|null | Free-form notes (e.g. "repeated timestamps: 1561 (imu)" recording how many control cycles reused a stale IMU sample; JSONL conversion also records how many rows could not be matched to an imu seq). |

`schema.json` is embedded per-bundle from the same `protocol/spec/flight_log.yaml` this document is generated from, restricted to the streams actually present (built by `schema_for()` in `lib/sflog/schema.py`).
