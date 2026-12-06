# 制御工学実験「小型クアッドコプタの角速度制御系の同定と設計」

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 目的

この科目は、PID ゲインを試行錯誤ではなくモデルから決める一連の流れを、StampFly（約 37 g の教育用クアッドコプタ）の実機で一巡する学生実験である。扱う制御系は、ロール軸の角速度制御ループ 1 本に限る。

流れは次の 5 つの工程である。

| 工程 | 内容 | 担当する週 |
|----|------|-----------|
| 1 | モデルの導出（剛体の回転、モータの 1 次遅れ、むだ時間） | 第 1 週 |
| 2 | 周波数応答による同定（$b$, $T$, $L$ の推定） | 第 2 週 |
| 3 | 解析（ボード線図、位相余裕、ゲイン余裕） | 第 1 週、第 3 週 |
| 4 | 設計（交差周波数と位相余裕を指定した PID ゲインの算出） | 第 3 週 |
| 5 | 飛行による検証（ダブレット、チャープ） | 第 3 週 |

設計の仕様は、ゲイン交差周波数 $\omega_c=25$ rad/s、位相余裕 PM $=60^\circ$ とする。PM 60° は、古典制御で標準的な目安（45° から 60°）の上限に近い値である。25 rad/s は、むだ時間とモータの時定数による位相の遅れに対して余裕が取れる値で、`sf sysid rate-tune` の既定値でもある。

注意: 同定の当てはめの周波数範囲の 25 は Hz（`--f-lo 1 --f-hi 25`）、設計の交差周波数の 25 は rad/s（`--wc 25`）で、単位が違う。25 rad/s は約 4 Hz である。

ファームウェアは書き換えない。標準の `firmware/vehicle` を書き込んだ機体と、PC 上の `sf` コマンド（本リポジトリの操作用コマンド群）だけを使う。プログラミングは不要である。

## 2. 対象と前提知識

| 項目 | 内容 |
|------|------|
| 対象 | 工学系の学部 3 年生 |
| 前提知識 | 古典制御の基礎（伝達関数、ボード線図、位相余裕、PID 制御） |
| 不要な知識 | プログラミング、組み込み、ロボット工学 |
| 班の構成 | 2〜3 名の班に、機体 1 台と PC 1 台 |
| 時間 | 3 週、各週 180 分 |

## 3. 機材

| 機材 | 数量（1 班あたり） | 備考 |
|------|------------------|------|
| StampFly 機体（標準の `firmware/vehicle` を書き込み済み） | 1 | プロペラガードの損傷がないこと |
| 送信機（コントローラ） | 1 | 機体とペアリング済み。緊急時の DISARM（モータ停止）に使う |
| 電池（満充電） | 第 2 週は 4 本が目安 | 動作確認 1 回と本測定 3 回の飛行に、それぞれ満充電のものを使う。本数は教員が決める |
| PC（`sf` コマンドが動く環境） | 1 | 機体の WiFi に接続する |
| 飛行場所 | 2 m × 2 m 以上 | 床はマットなどの柔らかいもの。安全は `docs/guides/safety.md` に従う |
| 片対数方眼紙または表計算ソフト、電卓（関数電卓） | 各 1 | 第 1 週の手計算とボード線図に使う |

準備の詳細は教員用の手引きに書く。教員用の手引きは別に用意する（公開するかは未定）。

## 4. 3 週の構成

| 週 | 題目 | 主な内容 | 学生用テキスト |
|----|------|----------|---------------|
| 第 1 週 | 安全・飛行・モデル | 安全確認、環境確認（`sf doctor`）、送信機での手動ホバー、`sf log wifi` によるログ取得と `sf log viz` での確認、ブロック線図とモデルの導出、諸元からの $b, T, L$ の計算、既定ゲインの一巡伝達関数の手計算とボード線図、SILS（Software In the Loop Simulation: 機体のファームウェアを PC 上で動かすシミュレーション）での予習 | [`lab1_safety_flight_model.md`](lab1_safety_flight_model.md) |
| 第 2 週 | 周波数応答による同定 | 現在ゲインの記録、加振の最小動作確認、チャープ加振の本測定 3 回、`sf sysid rate-fit`、記録表、3 回のばらつき、諸元値との比較 | [`lab2_identification.md`](lab2_identification.md) |
| 第 3 週 | 設計と検証 | `sf sysid rate-tune` による設計（諸元モデルと同定モデルの 2 通り）、位相余裕の評価、応答の予測、設計ゲインの設定、ダブレットとチャープでの検証飛行、ゲインの復元、報告書 | [`lab3_design_validation.md`](lab3_design_validation.md) |

## 5. 到達目標

この実験を終えた学生は、次のことができる。

1. 角速度制御ループのブロック線図を描き、$G(s)=b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ を物理から導出できる。
2. 任意の PID ゲインについて、一巡伝達関数 $C(j\omega)G(j\omega)$ のゲインと位相を手計算し、ボード線図から交差周波数・位相余裕・ゲイン余裕を読み取れる。
3. チャープ加振の飛行ログから、`sf sysid rate-fit` で $b, T, L$ を推定し、コヒーレンスと 3 回のばらつきから推定の信頼性を判断できる。
4. 同定値と諸元値の差を、動作点（ホバーの回転数、電池電圧）など物理的な理由から説明できる。
5. 目標の交差周波数と位相余裕から PID ゲインを算出し、モデル誤差があるときに位相余裕がどう変わるかを求められる。
6. 設計したゲインを実機で検証し、予測と測定の差を考察できる。

## 6. 記号とモデル

この科目の全文書で次の記号を統一して使う。

$$G(s)=\frac{b\,e^{-Ls}}{s\,(T s+1)},\qquad C(s)=K_p\left(1+\frac{1}{T_i s}+\frac{T_d s}{0.125\,T_d s+1}\right)$$

| 記号 | 意味 | 単位 |
|------|------|------|
| $u$ | ロール軸のトルク指令（ファームウェアの角速度制御器が出す量） | N·m |
| $\omega$（時間信号としてのロール角速度） | ロール角速度（ジャイロの測定値） | rad/s |
| $\omega$（周波数としての角周波数） | 周波数応答の角周波数 | rad/s |
| $b$ | トルク指令から角加速度までのゲイン。理想的には慣性モーメントの逆数 $1/I_{xx}$。実際には動作点で変わる | 1/(kg·m²) |
| $T$ | モータ（プロペラを含む）の時定数 | s |
| $L$ | むだ時間 | s |
| $K_p$ | 比例ゲイン | N·m·s/rad |
| $T_i$, $T_d$ | 積分時間、微分時間 | s |
| $\omega_c$ | ゲイン交差周波数（$\|C G\|=1$ となる角周波数） | rad/s |
| PM | 位相余裕（$\omega_c$ での $180^\circ + \angle CG$） | deg |
| GM | ゲイン余裕（位相が $-180^\circ$ となる角周波数での $1/\|CG\|$ を dB で表したもの） | dB |

諸元から計算する値（第 1 週で計算する）と、ファームウェアの既定ゲインは次のとおりである。

| 項目 | 値 | 出典 |
|------|-----|------|
| $I_{xx}$ | $1.15\times10^{-5}$ kg·m² | `docs/architecture/stampfly-parameters.md` |
| $b = 1/I_{xx}$ | $8.70\times10^{4}$ 1/(kg·m²) | 上の逆数 |
| $T$ | 0.020 s | `sf sysid rate-tune --from-specs` が使う設計の初期値 |
| $L$ | 0.005 s | 同上 |
| 既定ゲイン | $K_p=1.0\times10^{-3}$、$T_i=0.7$ s、$T_d=0.002$ s | `firmware/vehicle/components/sf_core/params.cpp` |

$b$ と $T$ は、機体の動作点（ホバーのときのモータ回転数と電池電圧）で変わる。諸元から計算した値は初期値にすぎず、実機の値は第 2 週に同定して確かめる。

## 7. 既存教材との関係

本科目は、`PROJECT_PLAN.md` §16 の整備状況の地図で「L1 Topic API」の行の「講習資料（制御）」に当たる。L1 の資料である `sf sysid` とパラメータ表を使い、ファームウェアは書き換えない。旧大学講義教材（外側: Python の階層。`docs/plans/university-course-plan.md` に計画のみ残る）とは別物である。

題材が近い既存教材は Workshop のレッスン 6・7（`firmware/workshop/lessons/lesson_06_modeling/README.md`、`lesson_07_sysid/README.md`）である。内容を重複させず、違いを次の表にまとめる。

| 項目 | Workshop レッスン 6・7 | 本科目 |
|------|----------------------|--------|
| プラントの式 | $K/\bigl(s(\tau_m s+1)\bigr)$ | $b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ |
| 入力 | duty（モータへの駆動デューティ比） | ロール軸のトルク指令 $u$ [N·m] |
| むだ時間 | なし | あり（$L$） |
| 同定の方法 | `sf sysid fit`（閉ループ応答のフィット） | `sf sysid rate-fit`（モータ duty から $u$ を復元し、周波数応答を求めて $b, T, L$ をフィット） |
| 設計 | P ゲインを減衰比から計算 | `sf sysid rate-tune`（交差周波数と位相余裕から PID を計算） |
| ファームウェアの扱い | `ws::` ラッパー（L0 の Workshop API）でコードを書く | 書き換えない |
| 必要な技能 | C++ の基礎 | なし |
| ゲインの単位系 | duty 基準（値は直接比べられない） | トルク基準（N·m·s/rad） |

$K$ は duty 入力のゲイン、$b$ はトルク入力のゲインで、入力の単位が違うため値を直接比較できない。

## 8. 成績評価の考え方

評価は報告書を中心にする。観点の詳細と配点の目安は教員用の手引き（別に用意する。公開するかは未定）に書く。

| 観点 | 見るもの |
|------|----------|
| 実験の遂行 | 安全手順の遵守、記録表の完成度 |
| 手計算と作図 | 一巡伝達関数の計算、ボード線図、余裕の読み取り |
| 同定の評価 | 3 回のばらつきの扱い、諸元値との比較、物理的な考察 |
| 設計と検証 | 予測と測定の比較、差の原因の考察 |
| 報告書の質 | 数式・単位・図表の整合、測定されていないことを測定したと書かないこと |

## 9. 7 週・15 週への拡張

本科目の 3 回を核に、7 週（大学院講義）や 15 週（学部講義）へ広げる場合の週割りの案を示す。各行の「使える既存資産」は、本リポジトリに存在することを確認したパスだけを書く。実験手順書や演習問題が無いものは「未作成」とする。

### 大学院講義（7 週）の案

| 週 | 題目 | 使える既存資産 |
|----|------|---------------|
| 1 | 安全・飛行・モデル | `docs/courses/control_lab/lab1_safety_flight_model.md` |
| 2 | 周波数応答による同定 | `docs/courses/control_lab/lab2_identification.md` |
| 3 | 設計と検証 | `docs/courses/control_lab/lab3_design_validation.md` |
| 4 | ピッチ・ヨー軸への展開（ヨーの反トルク零点） | 解説: `firmware/vehicle/docs/yaw_axis_model.md`。実験手順: 未作成 |
| 5 | 姿勢ループ（カスケード制御）の設計 | 解説: `firmware/vehicle/docs/control_theory_overview.md` §4、`docs/architecture/control-system.md`。実験手順: 未作成 |
| 6 | 状態推定（誤差状態カルマンフィルタ） | 解説: `firmware/vehicle/docs/control_theory_overview.md` §2、`firmware/workshop/lessons/lesson_09_estimation/README.md`。実験手順: 未作成 |
| 7 | 機体のオンボード自動チューンとの比較、発表 | 解説: `firmware/vehicle/docs/operation_manual.md` の「オンボード自動チューン」の段落。実験手順: 未作成 |

### 学部講義（15 週）の案

| 週 | 題目 | 使える既存資産 |
|----|------|---------------|
| 1 | 導入、安全、初飛行 | `docs/courses/control_lab/lab1_safety_flight_model.md` の前半、`docs/guides/safety.md` |
| 2 | 古典制御の復習と P・PID 制御 | `firmware/workshop/lessons/lesson_05_p_control/README.md`、`lesson_08_pid/README.md`（コードを書く演習） |
| 3 | 剛体の回転とモデル | `docs/courses/control_lab/lab1_safety_flight_model.md` の理論、`firmware/vehicle/docs/control_theory_overview.md` §3 |
| 4 | モータの電気特性 | `docs/experiments/motor_electrical_characterization/procedure.tex`（LaTeX の手順書） |
| 5 | 慣性モーメント・空気抵抗の同定 | コマンドの説明: `docs/commands/sf-sysid.md`。実験手順書: 未作成 |
| 6 | 周波数応答による同定 | `docs/courses/control_lab/lab2_identification.md` |
| 7 | 設計と検証 | `docs/courses/control_lab/lab3_design_validation.md` |
| 8 | 中間のまとめ | 未作成 |
| 9 | ヨー軸のモデル | `firmware/vehicle/docs/yaw_axis_model.md`。演習: 未作成 |
| 10 | カスケード制御 | `docs/architecture/control-system.md`。演習: 未作成 |
| 11 | 状態推定 | `firmware/vehicle/docs/control_theory_overview.md` §2、`firmware/workshop/lessons/lesson_09_estimation/README.md` |
| 12 | 高度制御・位置制御 | 解説: `firmware/vehicle/docs/poshold_journey.md`。演習: 未作成 |
| 13 | 自作コントローラ（L1 Topic API） | `docs/guides/custom_program.md`（ACRO の PID を 0 から 1 本作る） |
| 14 | SILS での検証 | `simulator/sils/README.md`、`simulator/sils/docs/scenario_tutorial.md` |
| 15 | 発表 | 未作成 |

## 10. ファイル一覧

| ファイル | 内容 | 読む人 |
|----------|------|--------|
| [`README.md`](README.md) | 本書。科目の概要 | 全員 |
| [`lab1_safety_flight_model.md`](lab1_safety_flight_model.md) | 第 1 週の学生用テキスト | 学生 |
| [`lab2_identification.md`](lab2_identification.md) | 第 2 週の学生用テキスト | 学生 |
| [`lab3_design_validation.md`](lab3_design_validation.md) | 第 3 週の学生用テキスト | 学生 |

---

<a id="english"></a>

## 1. Objectives

This course is a student laboratory in which students go once through the whole flow of deciding PID gains from a model instead of by trial and error, using a real StampFly (an educational quadcopter of about 37 g). The control system is limited to one loop: the roll-axis angular rate control loop.

The flow has the following five steps.

| Step | Content | Week |
|----|------|-----------|
| 1 | Deriving the model (rigid-body rotation, first-order lag of the motor, dead time) | Week 1 |
| 2 | Identification by frequency response (estimating $b$, $T$ and $L$) | Week 2 |
| 3 | Analysis (Bode plot, phase margin, gain margin) | Week 1, Week 3 |
| 4 | Design (computing PID gains from a specified crossover frequency and phase margin) | Week 3 |
| 5 | Verification by flight (doublet, chirp) | Week 3 |

The design specification is a gain crossover frequency $\omega_c=25$ rad/s and a phase margin PM $=60^\circ$. PM 60° is close to the upper end of the standard guideline in classical control (45° to 60°). 25 rad/s is a value that leaves a margin against the phase lag from the dead time and the motor time constant, and it is also the default of `sf sysid rate-tune`.

Note: the 25 in the fit frequency range of the identification is in Hz (`--f-lo 1 --f-hi 25`), and the 25 in the design crossover frequency is in rad/s (`--wc 25`); the units differ. 25 rad/s is about 4 Hz.

The firmware is not rewritten. Only a vehicle flashed with the standard `firmware/vehicle` and the `sf` command on a PC (the set of operation commands of this repository) are used. No programming is needed.

## 2. Target Students and Prerequisites

| Item | Content |
|------|------|
| Target | Third-year undergraduate students in engineering |
| Prerequisites | Basics of classical control (transfer function, Bode plot, phase margin, PID control) |
| Not required | Programming, embedded systems, robotics |
| Group | Groups of 2 to 3 students with 1 vehicle and 1 PC |
| Time | 3 weeks, 180 minutes each |

## 3. Equipment

| Equipment | Quantity (per group) | Remarks |
|------|------------------|------|
| StampFly vehicle (standard `firmware/vehicle` flashed) | 1 | The propeller guards must be undamaged |
| Controller (transmitter) | 1 | Paired with the vehicle. Used for DISARM (stopping the motors) in an emergency |
| Battery (fully charged) | About 4 in Week 2 | A fully charged battery is used for each of the 1 operation check and 3 measurement flights. The instructor decides the number |
| PC (an environment where the `sf` command runs) | 1 | Connects to the WiFi of the vehicle |
| Flight area | At least 2 m × 2 m | A soft floor such as a mat. Follow `docs/guides/safety.md` for safety |
| Semi-log graph paper or spreadsheet software, and a calculator (scientific) | 1 each | Used for the hand calculation and the Bode plot in Week 1 |

The details of the preparation are in an instructor guide, which exists separately (whether it is published is not decided).

## 4. Structure of the 3 Weeks

| Week | Title | Main content | Student text |
|----|------|----------|---------------|
| Week 1 | Safety, flight and model | Safety check, environment check (`sf doctor`), manual hover with the controller, log capture with `sf log wifi` and checking it with `sf log viz`, block diagram and derivation of the model, computing $b, T, L$ from the specifications, hand calculation of the loop transfer function of the default gains and the Bode plot, preparation with SILS (Software In the Loop Simulation: a simulation that runs the firmware of the vehicle on a PC) | [`lab1_safety_flight_model.md`](lab1_safety_flight_model.md) |
| Week 2 | Identification by frequency response | Recording the current gains, minimal operation check of the excitation, 3 main measurements with chirp excitation, `sf sysid rate-fit`, record sheets, the spread over the 3 runs, comparison with the specification values | [`lab2_identification.md`](lab2_identification.md) |
| Week 3 | Design and verification | Design with `sf sysid rate-tune` (two ways: specification model and identified model), evaluating the phase margin, predicting the response, setting the designed gains, verification flights with a doublet and a chirp, restoring the gains, report | [`lab3_design_validation.md`](lab3_design_validation.md) |

## 5. Learning Outcomes

After this laboratory, a student can do the following.

1. Draw the block diagram of the angular rate control loop and derive $G(s)=b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ from the physics.
2. For any PID gains, calculate by hand the gain and phase of the loop transfer function $C(j\omega)G(j\omega)$, and read the crossover frequency, phase margin and gain margin from the Bode plot.
3. Estimate $b, T, L$ from the flight log of a chirp excitation with `sf sysid rate-fit`, and judge the reliability of the estimate from the coherence and the spread over 3 runs.
4. Explain the difference between the identified values and the specification values by physical reasons such as the operating point (hover rotation speed, battery voltage).
5. Calculate PID gains from a target crossover frequency and phase margin, and find how the phase margin changes when there is a model error.
6. Verify the designed gains on the real vehicle and discuss the difference between prediction and measurement.

## 6. Symbols and Model

The following symbols are used consistently in all documents of this course.

$$G(s)=\frac{b\,e^{-Ls}}{s\,(T s+1)},\qquad C(s)=K_p\left(1+\frac{1}{T_i s}+\frac{T_d s}{0.125\,T_d s+1}\right)$$

| Symbol | Meaning | Unit |
|------|------|------|
| $u$ | Roll-axis torque command (the quantity output by the angular rate controller of the firmware) | N·m |
| $\omega$ (as a time signal: roll angular rate) | Roll angular rate (gyro measurement) | rad/s |
| $\omega$ (as a frequency: angular frequency) | Angular frequency of the frequency response | rad/s |
| $b$ | Gain from the torque command to the angular acceleration. Ideally the inverse of the moment of inertia $1/I_{xx}$. In practice it changes with the operating point | 1/(kg·m²) |
| $T$ | Time constant of the motor (including the propeller) | s |
| $L$ | Dead time | s |
| $K_p$ | Proportional gain | N·m·s/rad |
| $T_i$, $T_d$ | Integral time, derivative time | s |
| $\omega_c$ | Gain crossover frequency (the angular frequency where $\|C G\|=1$) | rad/s |
| PM | Phase margin ($180^\circ + \angle CG$ at $\omega_c$) | deg |
| GM | Gain margin ($1/\|CG\|$ at the angular frequency where the phase is $-180^\circ$, in dB) | dB |

The values calculated from the specifications (calculated in Week 1) and the default gains of the firmware are as follows.

| Item | Value | Source |
|------|-----|------|
| $I_{xx}$ | $1.15\times10^{-5}$ kg·m² | `docs/architecture/stampfly-parameters.md` |
| $b = 1/I_{xx}$ | $8.70\times10^{4}$ 1/(kg·m²) | Inverse of the above |
| $T$ | 0.020 s | Initial design value used by `sf sysid rate-tune --from-specs` |
| $L$ | 0.005 s | Same as above |
| Default gains | $K_p=1.0\times10^{-3}$, $T_i=0.7$ s, $T_d=0.002$ s | `firmware/vehicle/components/sf_core/params.cpp` |

$b$ and $T$ change with the operating point of the vehicle (the motor rotation speed and the battery voltage in hover). The values calculated from the specifications are only initial values; the values of the real vehicle are identified and checked in Week 2.

## 7. Relation to Existing Materials

This course corresponds to "Course material (control)" in the row "L1 Topic API" of the map of the state of development in `PROJECT_PLAN.md` §16. It uses `sf sysid` and the parameter table, which are L1 resources, and does not rewrite the firmware. It is a different thing from the former university lecture material (the outer layer: Python; only the plan remains in `docs/plans/university-course-plan.md`).

The existing material with a close subject is Workshop lessons 6 and 7 (`firmware/workshop/lessons/lesson_06_modeling/README.md`, `lesson_07_sysid/README.md`). To avoid duplicating the content, the differences are summarized in the following table.

| Item | Workshop lessons 6 and 7 | This course |
|------|----------------------|--------|
| Plant equation | $K/\bigl(s(\tau_m s+1)\bigr)$ | $b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ |
| Input | duty (the drive duty ratio to the motors) | Roll-axis torque command $u$ [N·m] |
| Dead time | None | Yes ($L$) |
| Identification method | `sf sysid fit` (fit of the closed-loop response) | `sf sysid rate-fit` (recovers $u$ from the motor duty, obtains the frequency response and fits $b, T, L$) |
| Design | P gain calculated from the damping ratio | `sf sysid rate-tune` (computes the PID from the crossover frequency and the phase margin) |
| Handling of the firmware | Write code with the `ws::` wrapper (the Workshop API of L0) | Not rewritten |
| Required skill | Basics of C++ | None |
| Unit system of the gain | Based on duty (values cannot be compared directly) | Based on torque (N·m·s/rad) |

$K$ is a gain for a duty input and $b$ is a gain for a torque input; the units of the input differ, so the values cannot be compared directly.

## 8. Approach to Grading

Grading centers on the report. The details of the criteria and the guideline of the points are given in an instructor guide, which exists separately (whether it is published is not decided).

| Criterion | What is examined |
|------|----------|
| Conduct of the experiment | Compliance with the safety procedure, completeness of the record sheets |
| Hand calculation and plotting | Calculation of the loop transfer function, Bode plot, reading of the margins |
| Evaluation of the identification | Treatment of the spread over 3 runs, comparison with the specification values, physical discussion |
| Design and verification | Comparison of prediction and measurement, discussion of the causes of the difference |
| Quality of the report | Consistency of equations, units, figures and tables; not writing what was not measured as if it were measured |

## 9. Extension to 7 Weeks and 15 Weeks

Using the 3 sessions of this course as the core, the following are proposed weekly schedules for extending to 7 weeks (graduate lecture) or 15 weeks (undergraduate lecture). The "Existing resources" column of each row lists only paths whose existence in this repository was confirmed. Items without a laboratory procedure or exercise are marked "Not written".

### Graduate Lecture (7 Weeks): Proposal

| Week | Title | Existing resources |
|----|------|---------------|
| 1 | Safety, flight and model | `docs/courses/control_lab/lab1_safety_flight_model.md` |
| 2 | Identification by frequency response | `docs/courses/control_lab/lab2_identification.md` |
| 3 | Design and verification | `docs/courses/control_lab/lab3_design_validation.md` |
| 4 | Extension to the pitch and yaw axes (anti-torque zero of yaw) | Explanation: `firmware/vehicle/docs/yaw_axis_model.md`. Laboratory procedure: Not written |
| 5 | Design of the attitude loop (cascade control) | Explanation: `firmware/vehicle/docs/control_theory_overview.md` §4, `docs/architecture/control-system.md`. Laboratory procedure: Not written |
| 6 | State estimation (error-state Kalman filter) | Explanation: `firmware/vehicle/docs/control_theory_overview.md` §2, `firmware/workshop/lessons/lesson_09_estimation/README.md`. Laboratory procedure: Not written |
| 7 | Comparison with the onboard auto-tune of the vehicle, presentations | Explanation: the paragraph "オンボード自動チューン" (onboard auto-tune) of `firmware/vehicle/docs/operation_manual.md`. Laboratory procedure: Not written |

### Undergraduate Lecture (15 Weeks): Proposal

| Week | Title | Existing resources |
|----|------|---------------|
| 1 | Introduction, safety, first flight | The first half of `docs/courses/control_lab/lab1_safety_flight_model.md`, `docs/guides/safety.md` |
| 2 | Review of classical control, P and PID control | `firmware/workshop/lessons/lesson_05_p_control/README.md`, `lesson_08_pid/README.md` (exercises that write code) |
| 3 | Rigid-body rotation and the model | The theory of `docs/courses/control_lab/lab1_safety_flight_model.md`, `firmware/vehicle/docs/control_theory_overview.md` §3 |
| 4 | Electrical characteristics of the motor | `docs/experiments/motor_electrical_characterization/procedure.tex` (procedure in LaTeX) |
| 5 | Identification of the moment of inertia and the air drag | Description of the command: `docs/commands/sf-sysid.md`. Laboratory procedure: Not written |
| 6 | Identification by frequency response | `docs/courses/control_lab/lab2_identification.md` |
| 7 | Design and verification | `docs/courses/control_lab/lab3_design_validation.md` |
| 8 | Midterm summary | Not written |
| 9 | Model of the yaw axis | `firmware/vehicle/docs/yaw_axis_model.md`. Exercise: Not written |
| 10 | Cascade control | `docs/architecture/control-system.md`. Exercise: Not written |
| 11 | State estimation | `firmware/vehicle/docs/control_theory_overview.md` §2, `firmware/workshop/lessons/lesson_09_estimation/README.md` |
| 12 | Altitude control and position control | Explanation: `firmware/vehicle/docs/poshold_journey.md`. Exercise: Not written |
| 13 | Own controller (L1 Topic API) | `docs/guides/custom_program.md` (building one ACRO PID from scratch) |
| 14 | Verification in SILS | `simulator/sils/README.md`, `simulator/sils/docs/scenario_tutorial.md` |
| 15 | Presentations | Not written |

## 10. List of Files

| File | Content | Readers |
|----------|------|--------|
| [`README.md`](README.md) | This document. Overview of the course | Everyone |
| [`lab1_safety_flight_model.md`](lab1_safety_flight_model.md) | Student text of Week 1 | Students |
| [`lab2_identification.md`](lab2_identification.md) | Student text of Week 2 | Students |
| [`lab3_design_validation.md`](lab3_design_validation.md) | Student text of Week 3 | Students |
