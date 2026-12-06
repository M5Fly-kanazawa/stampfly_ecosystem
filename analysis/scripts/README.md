# scripts

再現性重視の解析スクリプト。

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. まず使うもの（位置の制御）

| スクリプト | 入力 | 出力 | 使い方 |
|-----------|------|------|--------|
| `poshold_analysis.py` | 飛行ログ 1 本。`sf log wifi` が保存する一式（`.sflog.zip`）をそのまま渡せる（内部で `sf log convert --jsonl` と同じ変換をする）。旧形式の `.jsonl` も読める。必要なストリーム: `imu`・`ctrl_ref`・`posvel`（`ctrl`・`flow`・`tof_bottom`・`status` があれば追加の診断も出る） | 標準出力に指標の一覧（位置のずれの最大・終了時、速度のばらつき、傾き指令の飽和率、光学フローの品質 など）、`<出力先>/<ログ名>.png`（図）、`<出力先>/metrics.json` | `python3 analysis/scripts/poshold_analysis.py logs/flight_XXXX.sflog.zip logs/report_poshold` |
| `poshold_loop_design.py` | **なし**（ログを読まない）。位置の制御（外側のループ: 位置 PI、内側のループ: 速度 PID の二重のループ。カスケード制御）を、ファームウェアと同じ式の離散シミュレーションで調べる。「現在のゲイン」`CURRENT` と「観測された揺れ」`OBS_OMEGA`・`OBS_SIGMA` はファイル冒頭・本文に書き込まれた定数 | 標準出力に、候補ゲインごとの支配極（揺れの角周波数 ω・育つ速さ σ・減衰比 ζ）と、外乱への保持性能の表 | `python3 analysis/scripts/poshold_loop_design.py`。自分の機体・ログに合わせるには、定数を自分の値（ω は位置のずれの時系列から読んだ揺れの周期、σ は振幅の増える比、現在のゲインは `param get position.pos.kp` などで読む）に書き換えてから実行する |

`poshold_analysis.py` を旧形式の `.jsonl` に使う場合と一式に使う場合で、同じログなら同じ指標が出ることを確かめてある
（`analysis/datasets/flightlog/vehicle_hover_20260908T121243.sflog.zip`、POS_HOLD のホバリング 26 秒）。

位置の制御の主なパラメータ名: `position.pos.kp`・`position.pos.ti`（位置 PI、外側のループ）、`position.vel.kp`・`position.vel.ti`（速度 PID、内側のループ）。
機体のファームウェアの既定値は `firmware/vehicle/components/sf_core/params.cpp` を参照（位置 PI は kp 0.4・ti 5、速度 PID は kp 3.0・ti 2）。`poshold_loop_design.py` 内の `CURRENT`（位置 kp 1.0・ti 5、速度 kp 0.8・ti 2）はこれと異なる過去の値なので、そのまま現在の機体の結論に使わない。

## 2. そのほかの実在するスクリプト

次は実験ごとの解析で、入力の形式は各ファイル冒頭の説明（docstring）を見る。多くは旧形式の `.jsonl`（`sf log convert <一式> --jsonl` で作る）を前提にしており、
一式を直接読めることは `poshold_analysis.py` 以外では確かめていない。

| スクリプト | 内容 |
|-----------|------|
| `acro_rate_analysis.py`・`acro_rate_spectral.py` | ACRO（角速度制御）のループ診断・スペクトル |
| `acro_gain_*.py` | ACRO のゲイン換算・安定余裕の検討 |
| `alt_hold_analysis.py`・`altlog_sysid_eskf.py`・`poshold_alt_loop_sim.py`・`alt_ti_venue_sim.py` | 高度の制御（ALT_HOLD）の解析・同定・シミュレーション |
| `poshold_attID.py`・`poshold_battery_wobble.py` | 位置の制御の傾き効率の切り分け、電池電圧と揺れの関係 |
| `baro_offset_study.py` | 気圧高度と ToF の突き合わせ |
| `eskf_replay_preprocess.py`・`eskf_sweep.py` | 状態推定（ESKF）のオフライン再生とパラメータ掃引 |
| `motor_fault_diagnosis.py`・`yaw_event_diagnosis.py`・`wobble_bench.py` | モータ劣化の診断、意図しない回頭の診断、SILS の揺れの測定 |

## 3. 計画中のスクリプト（未作成）

`evaluate_trajectory.py`（軌跡精度評価）、`evaluate_attitude.py`、`compute_rmse.py`、`allan_variance.py`、`noise_characterization.py`、`batch_analysis.py`、`generate_report.py`、`load_flight_log.py`、`plot_utils.py`。
いまのところ存在しない。

## 4. notebooks/ との違い

| 項目 | notebooks/ | scripts/ |
|------|------------|----------|
| 用途 | 探索的解析 | 再現性重視 |
| 形式 | Jupyter | Python |
| 出力 | インタラクティブ | 自動化 |

---

<a id="english"></a>

# scripts

Reproducible analysis scripts.

## 1. Start here (position control)

| Script | Input | Output | Usage |
|--------|-------|--------|-------|
| `poshold_analysis.py` | One flight log. The bundle (`.sflog.zip`) that `sf log wifi` saves can be passed as is (it is converted internally the same way as `sf log convert --jsonl`); a legacy `.jsonl` is also read. Required streams: `imu`, `ctrl_ref`, `posvel` (`ctrl`, `flow`, `tof_bottom`, `status` add more diagnostics) | Metrics on standard output (max and final position error, velocity spread, tilt-command saturation rate, optical-flow quality, ...), `<out_dir>/<log name>.png` (figure), `<out_dir>/metrics.json` | `python3 analysis/scripts/poshold_analysis.py logs/flight_XXXX.sflog.zip logs/report_poshold` |
| `poshold_loop_design.py` | **None** (it does not read a log). It studies position control (outer loop: position PI, inner loop: velocity PID; a double-loop cascade) with a discrete simulation using the same equations as the firmware. The "current gains" `CURRENT` and the "observed oscillation" `OBS_OMEGA`, `OBS_SIGMA` are constants written in the file | A table on standard output: for each candidate gain set, the dominant pole (oscillation angular frequency ω, growth rate σ, damping ratio ζ) and the hold performance against a disturbance | `python3 analysis/scripts/poshold_loop_design.py`. To match your vehicle, edit the constants first (ω from the oscillation period read off the position-error time series, σ from the amplitude growth ratio, current gains from `param get position.pos.kp` etc.) |

On the same log, `poshold_analysis.py` gives the same metrics for the legacy `.jsonl` and for the bundle
(`analysis/datasets/flightlog/vehicle_hover_20260908T121243.sflog.zip`, a 26 s POS_HOLD hover).

Main position-control parameters: `position.pos.kp`, `position.pos.ti` (position PI, outer loop), `position.vel.kp`, `position.vel.ti` (velocity PID, inner loop).
Firmware defaults are in `firmware/vehicle/components/sf_core/params.cpp` (position PI: kp 0.4, ti 5; velocity PID: kp 3.0, ti 2). `CURRENT` in `poshold_loop_design.py` (position kp 1.0, ti 5; velocity kp 0.8, ti 2) is an older set that differs from these, so do not use its conclusions for the current vehicle as they are.

## 2. Other existing scripts

Per-experiment analyses; see the docstring at the top of each file for its input format. Most assume a legacy `.jsonl`
(made by `sf log convert <bundle> --jsonl`); direct bundle input has been verified only for `poshold_analysis.py`.

| Script | Content |
|--------|---------|
| `acro_rate_analysis.py`, `acro_rate_spectral.py` | ACRO (angular-rate control) loop diagnosis and spectra |
| `acro_gain_*.py` | ACRO gain conversion and stability-margin studies |
| `alt_hold_analysis.py`, `altlog_sysid_eskf.py`, `poshold_alt_loop_sim.py`, `alt_ti_venue_sim.py` | Altitude control (ALT_HOLD) analysis, identification, simulation |
| `poshold_attID.py`, `poshold_battery_wobble.py` | Tilt-efficiency isolation for position control; battery voltage vs wobble |
| `baro_offset_study.py` | Barometric height vs ToF |
| `eskf_replay_preprocess.py`, `eskf_sweep.py` | Offline replay and parameter sweep of the state estimator (ESKF) |
| `motor_fault_diagnosis.py`, `yaw_event_diagnosis.py`, `wobble_bench.py` | Motor degradation, unintended yaw rotation, SILS wobble measurement |

## 3. Planned scripts (not yet written)

`evaluate_trajectory.py`, `evaluate_attitude.py`, `compute_rmse.py`, `allan_variance.py`, `noise_characterization.py`, `batch_analysis.py`, `generate_report.py`, `load_flight_log.py`, `plot_utils.py`. None exists yet.

## 4. Difference from notebooks/

| Item | notebooks/ | scripts/ |
|------|------------|----------|
| Purpose | Exploratory analysis | Reproducibility |
| Format | Jupyter | Python |
| Output | Interactive | Automated |
