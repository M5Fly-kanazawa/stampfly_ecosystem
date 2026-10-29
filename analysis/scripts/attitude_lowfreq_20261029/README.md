# 低周波の傾き指令追従スタディ (2026-10-29)

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 概要

### 目的

ゆっくりした傾き指令（0.1〜1 Hz 程度）に対して、機体の傾きが指令の約半分しか追従しないように見える。
その原因を切り分けるための解析スクリプト群。手動スティックスイープの既存ログ（ALT_HOLD、パイロットが
ロール・ピッチを様々な周波数でゆっくり振った飛行）から周波数応答を求め、今後の正弦波加振試験
（新ファームの機能。まだ飛行していない）の解析道具も用意する。

### 仮説

| ID | 仮説 | 見るもの |
|----|------|---------|
| H1 | 推定器の傾きが実際より小さい（推定器の偏り） | 推定傾きと、ジャイロ積分の傾き（推定器に依存しない）の比較 |
| H2 | 指令の経路に差がある（トリム、クランプ、座標変換、50 Hz への間引き） | 新ストリームの「実際に使われた目標」と `angle_ref` の比較 |
| H3 | 積分項が効いていない、または飽和している | 姿勢 PID の I 項、レート PID の I 項、クランプ旗 |
| H4 | トルク余裕の不足、モータの非線形 | クランプ前後のレート PID 出力、クランプ旗の立っている時間割合 |
| H5 | 水平運動との連成 | 位置・速度とのコヒーレンス（本スクリプト群の範囲外、今後） |
| H6 | ロールとピッチ、機体による違い | 軸別・日付別（ゲインが違う）の周波数応答 |

## 2. スクリプト一覧

| ファイル | 役割 |
|---------|------|
| `field_map.py` | **新ストリームの項目名の対応表（唯一の編集箇所）**。クランプ旗のビット意味も（仮置き） |
| `attlib.py` | 共通ローダ（JSONL と `sf sils` の `.sflog.zip`）、オイラー角、ジャイロ積分、飛行区間選択、新ストリームの読み込み |
| `sweep_frf.py` | 手動スイープの周波数応答（H1/H2 推定量・コヒーレンス）。推定傾きとジャイロ積分傾きの両方 |
| `sine_fit.py` | 既知周波数の最小二乗あてはめで比と位相を求める。`--selftest` で合成データ検証 |
| `loop_signals_plot.py` | 新ストリームの時系列図とクランプ旗の割合。ストリームが無ければ明示して終了 |
| `solo_report.py` | 一人実験（`tools/sysid/solo_tilt_run.py`）の実験フォルダを渡すと、トーンごとに T・S・L、旗「∠L > −90 度」、積分項の範囲、クランプ旗の割合、当てはめの寄与率を表示する。`--selftest` は T = 0.5（0 度）と T = 1（−10 度）の合成バンドルで検算する |
| `test_bundle_loader.py` | バンドル読み出しが JSONL 読み出しと一致することの確認 |
| `sils_tilt_sweep.py` | SILS で `sysid tilt` の正弦波試験を条件（トルクの効き、モータ遅れ、フロー倍率、雑音など）ごとに実行（`run`）し、比と位相・I 項の振幅・クランプの旗の割合を `out/sils/summary.csv` と `out/sils/bode_*.png` にまとめる（`analyze`）。生の記録は `/tmp/tilt_sweep/` に置き、リポジトリには入れない |
| `duty_saturation_check.py` | モータのデューティ比の平均・標準偏差・上限（0.99 以上）に当たる割合を、実機の記録と SILS の記録で比べる |

## 3. 実行方法

Python は pandas が無くても動く（numpy・scipy・matplotlib のみ）。

```bash
cd analysis/scripts/attitude_lowfreq_20261029
PY=/Users/kouhei/.pyenv/versions/3.12.12/bin/python3

# 周波数応答（既定の 8 飛行。窓長 800 点と 400 点の両方。結果は out/ に保存）
$PY sweep_frf.py | tee out/sweep_frf_log.txt
$PY sweep_frf.py --nperseg 400 --coh-min 0.5 --modes 2 /path/to/log.jsonl   # 任意のログ

# 正弦波あてはめ: 自己検証、実ログ（新ストリームがあればそれを、無ければ angle_ref と推定傾きで代用）
$PY sine_fit.py --selftest
$PY sine_fit.py LOG --t0 20 --t1 80 --freqs 0.125,0.25,0.5,0.875,1.5,3 --axes roll,pitch
$PY sine_fit.py LOG --input excitation --output tilt     # 加振値に対する比

# ループ信号の図
$PY loop_signals_plot.py LOG [--t0 S --t1 S]
$PY loop_signals_plot.py --demo        # 合成ストリームで作図を試すだけ（飛行データではない）

$PY test_bundle_loader.py              # バンドル読み出しの照合
```

## 4. 出力ファイル（`out/`）

| ファイル | 内容 |
|---------|------|
| `frf_n800.csv`, `frf_n400.csv` | 全ビンの H1/H2 の大きさ・位相、コヒーレンス、窓数（飛行別と日付別プール） |
| `bode_n{800,400}_<飛行>.png`, `bode_*_pooled_<日付>.png` | ボード線図（比、dB、位相、コヒーレンス。コヒーレンス 0.5 未満の点は描かない） |
| `sweep_frf_log.txt` | 実行ログ（全表） |
| `sine_fit_selftest.txt` | 自己検証の出力 |
| `loop_signals_*.png` | 時系列図（デモのみ） |

出力 PNG・CSV はこのリポジトリの慣例（`analysis/scripts/alt_dob_design/figs/` 等）に合わせてコミット対象。
合成 CSV だけは `out/.gitignore` で除外している。

## 5. 規約（ファームのソースで確認した事項）

| 項目 | 内容 | 根拠 |
|------|------|------|
| クォータニオンの順序 | `[w, x, y, z]` | `firmware/vehicle/components/sf_telemetry/include/data_stream_wire.hpp:167` |
| オイラー角 | ZYX。roll = atan2(2(wx+yz), 1−2(x²+y²))、pitch = asin(2(wy−zx)) | `firmware/vehicle/components/sf_math/include/sf_math.hpp:137-142`。姿勢 PID も同じ `to_euler()` を使う（`pid_controller.cpp:306,616`） |
| `angle_ref` の単位 | **rad**（JSONL では換算済み。電文は ×10000 の整数）。[ロール, ピッチ] | `data_stream_wire.hpp:302`、`tools/log_analyzer/udp_capture.py:123,678`。実ログの最大値 0.13〜0.54 は rad として妥当 |
| `angle_ref` の中身 | スティック×最大角 **+ トリム**（姿勢 PID に入る値そのもの） | `pid_controller.cpp:444,613-617,1055`（HEAD の行番号） |
| 符号 | 姿勢 PID は `compute(roll_sp, euler.x)`。指令と傾きは同符号（正の比が期待値）。位相は出力−入力で、負が遅れ | `pid_controller.cpp:616-617` |
| `ctrl_ref` の標本化 | IMU 8 サンプルに 1 回（50 Hz）、バッチ最後のサンプルの値。使った全ログで `ts` が IMU の `ts` と完全一致 | `data_stream.cpp:368-376`、`data_stream_wire.hpp:95`。照合は `attlib` 作成時に実施 |
| `flight_state` | FLYING = 5。JSONL では `status`（1 Hz）にしか無い | `sf_state/include/flight_state.hpp:44` |

### 飛行区間の選び方

`flight_state == FLYING` かつ `total_thrust > 0.25 N` かつ `flight_mode == 2`（ALT_HOLD、`--modes` で変更）。
状態が 1 Hz なので FLYING の両端を 1 秒ずつ縮める。0.3 秒以下の切れ目は連結し、2 秒未満の区間は捨てる。

### 窓長の根拠

標本化 50 Hz、窓 800 点（16 秒）で周波数間隔 0.0625 Hz（0.1 Hz を分解でき、0.125/0.25/0.5/0.875/1.5/3 Hz が
ちょうどビンに乗る。0.125 Hz の 2 周期が入る）。ただし 2026-06-22 の飛行は空中が 11〜23 秒しかなく、
16 秒窓が取れるのは 2 本だけで窓数が少ない（コヒーレンスが高めに偏る）。そこで 400 点（8 秒、間隔 0.125 Hz）も併走させる。
ハン窓、75 % 重ね、窓ごとに線形デトレンド。日付別のプールは H を平均せず、窓ごとのスペクトルを足し合わせる。

## 6. 結果（今回の実行。数値は `out/sweep_frf_log.txt` と CSV）

詳細な全表は実行ログを参照。要点は次のとおり（推定傾き、窓 400 点、コヒーレンス 0.5 以上のビンのみ）。

| 日付・軸 | 0.125 Hz の \|H1\|/\|H2\| | 0.5 Hz の \|H1\|/\|H2\| | 0.875 Hz の \|H1\|/\|H2\| | 帯域 0.15〜3 Hz の平均 \|H1\|/\|H2\| |
|----------|------|------|------|------|
| 06-22 ロール | 0.44 / 0.52 | 0.59 / 0.63 | 0.83 / 0.90 | 0.73 / 0.90 |
| 06-22 ピッチ | 0.54 / 0.59 | 0.62 / 0.65 | 0.86 / 0.88 | 0.66 / 0.73 |
| 07-17 ロール | 0.95 / 1.19 | 2.14 / 3.06 | コヒーレンス不足 | 1.71 / 2.61（4 ビンのみ） |
| 07-17 ピッチ | 0.70 / 0.75 | 1.03 / 1.26 | 0.95 / 1.18 | 0.75 / 1.02 |

ジャイロ積分傾きと推定傾きの比（推定/ジャイロ、帯域平均 \|H1\|）は全ての群で 0.90〜0.97、位相は 1〜7 度（推定が進み側）で、
推定器が傾きを半分に見せている形跡は無い（H1 は支持されない）。ただし 10 % 程度の差は残る。

## 7. 前提と限界

- **手動スイープは「パイロットとの閉ループ」である。** パイロットは機体の動きを見てスティックを操作するので、
  入力（目標）は純粋な試験信号ではなく、出力に反応して作られた信号を含む。このとき推定量は次のように偏る。
  - H1（出力÷入力の相互スペクトル比）は、入力側に「出力に影響しない成分」（パイロットが機体の癖を補うために入れる補正、計測ノイズ）があると、
    その分だけ**小さめ**に出る。
  - H2 は、出力側に「入力では説明できない成分」（外乱、他軸からの連成、風）があると**大きめ**に出る。
  - 真の値は H1 と H2 の間にあるが、パイロットの補正が混ざる分、その幅が真の不確かさより小さいこともある。
    ロール 07-17 のように入力が小さい軸では \|H\| が 1 を超える（出力の変動が別の原因）。この数値は応答として読まない。
  - 開ループで試験信号を注入する正弦波試験（`sine_fit.py`）が決定的な確認になる。
- コヒーレンスは窓数が少ないと高めに偏る。06-22 の窓 800 点は窓数 4。表では窓数を必ず確認する。
- ジャイロ積分は区間の平均角速度を引いてから積分している（バイアスと直流を除去）。0.1 Hz 未満は信頼しない。
  初期姿勢だけ推定器から借りる。
- `ctrl_ref` は 50 Hz の標本値で平均ではない（25 Hz 超の折り返しは見ない）。推定傾きは IMU 時刻の内挿。
  制御器内部の遅れ（1 サンプル程度）は補正していない。
- 20260622T180739 は FLYING が約 4 秒で、縁を縮めると区間が残らず解析対象外になる。
- 新ストリームの項目名は未確定。`field_map.py` の仮名で動作確認しており、実機のストリームでの確認は未実施。
  `sf sils` のバンドルはファーム側に新ストリームが入るまで `ctrl_ref` と `attitude` による代用になる。実物の SILS 出力での実行は未確認
  （合成バンドルの照合のみ）。

---

<a id="english"></a>

# Low-frequency tilt-command tracking study (2026-10-29)

## 1. Overview

### Purpose

Slow tilt commands (0.1-1 Hz) appear to be followed only about half. These scripts separate the causes.
They estimate the frequency response from existing manual stick-sweep logs (ALT_HOLD, pilot slowly swept roll/pitch
at various frequencies) and provide tools for the planned sine/multisine tilt tests (new firmware feature, not yet flown).

### Hypotheses

| ID | Hypothesis | What to look at |
|----|-----------|-----------------|
| H1 | Estimator tilt is smaller than the true tilt | Estimator tilt vs gyro-integrated tilt (estimator-independent) |
| H2 | Command path differences (trim, clamp, frame conversion, 50 Hz decimation) | "Setpoint actually used" in the new stream vs `angle_ref` |
| H3 | Integrator ineffective or saturated | Attitude PID I, rate PID I, clamp flags |
| H4 | Torque authority / motor nonlinearity | Rate PID output before/after clamp, fraction of time clamp flags are set |
| H5 | Coupling with horizontal motion | Coherence with position/velocity (out of scope here) |
| H6 | Roll vs pitch, vehicle differences | Per-axis, per-date (gains differ) responses |

## 2. Scripts

| File | Role |
|------|------|
| `field_map.py` | **Field-name mapping for the new stream (the one place to edit)**, plus clamp-bit meanings (placeholder) |
| `attlib.py` | Common loader (JSONL and `sf sils` `.sflog.zip`), Euler angles, gyro integration, airborne selection, new-stream loader |
| `sweep_frf.py` | Frequency response of manual sweeps (H1/H2 estimators, coherence), estimator tilt and gyro-integrated tilt |
| `sine_fit.py` | Ratio and phase at known frequencies by least squares; `--selftest` on synthetic data |
| `loop_signals_plot.py` | Time series of the new stream and clamp-flag fractions; clear message if the stream is absent |
| `test_bundle_loader.py` | Checks the bundle reader against the JSONL reader |
| `sils_tilt_sweep.py` | Runs SILS tilt sine tests per plant perturbation (`run`) and summarises ratio/phase, I-term amplitudes and clamp-flag fractions into `out/sils/` (`analyze`). Raw bundles stay in `/tmp/tilt_sweep/` |
| `duty_saturation_check.py` | Compares motor-duty mean/std/fraction at the upper limit between real logs and SILS bundles |

## 3. How to run

Works without pandas (numpy, scipy, matplotlib only).

```bash
cd analysis/scripts/attitude_lowfreq_20261029
PY=/Users/kouhei/.pyenv/versions/3.12.12/bin/python3

$PY sweep_frf.py | tee out/sweep_frf_log.txt            # the 8 default flights, nperseg 800 and 400
$PY sweep_frf.py --nperseg 400 --coh-min 0.5 --modes 2 /path/to/log.jsonl

$PY sine_fit.py --selftest
$PY sine_fit.py LOG --t0 20 --t1 80 --freqs 0.125,0.25,0.5,0.875,1.5,3 --axes roll,pitch
$PY sine_fit.py LOG --input excitation --output tilt

$PY loop_signals_plot.py LOG [--t0 S --t1 S]
$PY loop_signals_plot.py --demo                          # synthetic stream, plotting test only
$PY test_bundle_loader.py
```

## 4. Output files (`out/`)

| File | Content |
|------|---------|
| `frf_n800.csv`, `frf_n400.csv` | H1/H2 magnitude and phase for every bin, coherence, window count (per flight and pooled per date) |
| `bode_n{800,400}_<flight>.png`, `bode_*_pooled_<date>.png` | Bode plots (ratio, dB, phase, coherence; points with coherence < 0.5 are not drawn) |
| `sweep_frf_log.txt` | Run log (all tables) |
| `sine_fit_selftest.txt` | Self-test output |
| `loop_signals_*.png` | Time series (demo only) |

Output PNG/CSV are committed, following the repository convention (e.g. `analysis/scripts/alt_dob_design/figs/`).
Only the synthetic CSV is excluded through `out/.gitignore`.

## 5. Conventions (verified in firmware source)

| Item | Finding | Evidence |
|------|---------|----------|
| Quaternion order | `[w, x, y, z]` | `firmware/vehicle/components/sf_telemetry/include/data_stream_wire.hpp:167` |
| Euler angles | ZYX; roll = atan2(2(wx+yz), 1-2(x²+y²)), pitch = asin(2(wy-zx)) | `firmware/vehicle/components/sf_math/include/sf_math.hpp:137-142`; the attitude PID uses the same `to_euler()` |
| `angle_ref` unit | **rad** (already converted in JSONL; wire format is int x10000), [roll, pitch] | `data_stream_wire.hpp:302`, `tools/log_analyzer/udp_capture.py:123,678`; logged maxima 0.13-0.54 fit radians |
| `angle_ref` content | stick x max angle **+ trim** (exactly what enters the attitude PID) | `pid_controller.cpp:444,613-617,1055` (HEAD line numbers) |
| Sign | attitude PID is `compute(roll_sp, euler.x)`: same sign, expect positive ratio; phase = output - input, negative = lag | `pid_controller.cpp:616-617` |
| `ctrl_ref` sampling | once per 8 IMU samples (50 Hz), value at the last sample of the batch; its `ts` equals an IMU `ts` exactly in every log used | `data_stream.cpp:368-376`, `data_stream_wire.hpp:95` |
| `flight_state` | FLYING = 5; in JSONL only available in `status` (1 Hz) | `sf_state/include/flight_state.hpp:44` |

### Airborne selection

`flight_state == FLYING` and `total_thrust > 0.25 N` and `flight_mode == 2` (ALT_HOLD; `--modes`). Because the state
is 1 Hz, each FLYING run is shrunk by 1 s at both ends; gaps <= 0.3 s are bridged; segments < 2 s are dropped.

### Window length

fs = 50 Hz, 800 points (16 s) gives 0.0625 Hz bins: resolves 0.1 Hz, puts 0.125/0.25/0.5/0.875/1.5/3 Hz exactly on bins,
and holds two periods of 0.125 Hz. The 2026-06-22 flights are only 11-23 s airborne, so only two give a 16 s window and
the number of windows is small (coherence is biased high). 400 points (8 s, 0.125 Hz bins) is therefore run in parallel.
Hann window, 75 % overlap, linear detrend per window. Pooling per date sums window spectra (does not average H).

## 6. Results (this run; numbers in `out/sweep_frf_log.txt` and the CSV)

See the run log for full tables. Summary (estimator tilt, 400-point windows, bins with coherence >= 0.5 only):

| Date, axis | \|H1\|/\|H2\| at 0.125 Hz | at 0.5 Hz | at 0.875 Hz | 0.15-3 Hz band mean \|H1\|/\|H2\| |
|------------|------|------|------|------|
| 06-22 roll | 0.44 / 0.52 | 0.59 / 0.63 | 0.83 / 0.90 | 0.73 / 0.90 |
| 06-22 pitch | 0.54 / 0.59 | 0.62 / 0.65 | 0.86 / 0.88 | 0.66 / 0.73 |
| 07-17 roll | 0.95 / 1.19 | 2.14 / 3.06 | coherence too low | 1.71 / 2.61 (4 bins only) |
| 07-17 pitch | 0.70 / 0.75 | 1.03 / 1.26 | 0.95 / 1.18 | 0.75 / 1.02 |

The estimator/gyro-integrated tilt ratio (band-mean |H1|) is 0.90-0.97 in every group with phase 1-7 deg (estimator leading), so there is
no sign that the estimator halves the tilt (H1 not supported); a residual gap of about 10 % remains.

## 7. Assumptions and limitations

- **Manual sweeps are closed loop with a pilot.** The pilot watches the vehicle and moves the stick, so the input
  (setpoint) is not a pure test signal; it contains parts made in reaction to the output. The estimators are then biased:
  - H1 (cross-spectrum over input power) comes out **too low** when the input contains parts that do not drive the
    output (pilot corrections, measurement noise).
  - H2 comes out **too high** when the output contains parts the input does not explain (disturbance, other-axis
    coupling, wind).
  - The truth lies between H1 and H2, but pilot corrections can make this interval narrower than the real uncertainty.
    On axes with small input, such as roll on 07-17, |H| exceeds 1 (the output moved for another reason); do not read
    those numbers as a response.
  - An open-loop injected sine test (`sine_fit.py`) is the decisive check.
- Coherence is biased high with few windows. The 06-22 800-point run has only 4 windows; check the window count.
- Gyro integration removes the per-segment mean rate (bias and DC) before integrating; do not trust below 0.1 Hz.
  Only the initial attitude is borrowed from the estimator.
- `ctrl_ref` is a 50 Hz sample, not an average (no aliasing check above 25 Hz). Estimator tilt is interpolated to
  IMU time. Controller-internal delay (about one sample) is not compensated.
- 20260622T180739 has only about 4 s of FLYING; after shrinking the edges nothing remains, so it is excluded.
- The new stream's field names are not final; behaviour was checked only with the placeholder names in `field_map.py`.
  `sf sils` bundles fall back to `ctrl_ref` + `attitude` until the firmware writes the new stream. A real SILS output
  has not been run (only a synthetic bundle round trip).
