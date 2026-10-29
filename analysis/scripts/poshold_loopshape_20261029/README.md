# POS_HOLD ループ整形スタディ（2026-10-29）

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

状態: 解析完了（ファームウェア未変更・未コミット）／作成日 2026-10-29

## 1. 概要

### このスタディについて

POS_HOLD（位置保持）のカスケード制御（位置 PI → 速度 PI → 傾き指令）について、ホバー中の約 1 Hz の「位置の揺れ」（速度推定ノイズが速度ループで増幅され、傾き指令が揺れる現象。`firmware/vehicle/docs/poshold_wobble_velocity_noise.md` 参照）を、位置の保持性能を落とさずに減らす制御器を、実機ログから同定したモデルに基づいて設計・比較した。

### 何を計算したか

| 段階 | 内容 | 主なファイル |
|------|------|--------------|
| Step 0 | ファームウェアのソースから、POS_HOLD 制御器の正確な構造・単位・クランプ・周期を確認 | 本書 §2 |
| Step 1 | 手動 ALT_HOLD スティックスイープ 5 本から「傾き指令 → 水平加速度」を周波数応答として同定し、パラメトリックに当てはめ | `ident.py`, `ident_core.py` |
| Step 2 | 候補制御器 51156 通りを格子探索し、3 つの合格基準で評価。ホバーログから速度推定ノイズのスペクトルを求めて傾き指令ノイズを予測。400 Hz 離散時間シミュレーションで時間応答も比較 | `run_analysis.py`, `search.py`, `loopshape.py`, `timesim.py`, `noise_psd.py` |

### 結論（要点）

| # | 結論 |
|---|------|
| 1 | 現行 PI（位置 0.4/5 s、速度 3.0/2 s）は、設計モデルの K=0.3 で位置ループの位相余裕（PM: 閉ループがどれだけ安定側に余裕を持つかの角度、45 度以上を要求）が 43.6 度で基準に僅かに届かず、1 Hz の速度ノイズ→傾き指令ゲインも 22.18 deg/(m/s) と大きい。 |
| 2 | 旧ゲイン（位置 1.0/5 s、速度 0.8/2 s）は、K ≤ 1.0 で閉ループ不安定（位置 PM が K=0.3 で −33.7 度）。実機で壁へ発散した事実と整合する。 |
| 3 | 位置の積分時間だけを 10 s にすると、保持性能をほぼ変えず（外乱での最大変位 +2 %）K=0.3 の位置 PM が 54.8 度に改善する。ただし 1 Hz ノイズ基準は満たさない。 |
| 4 | 速度帰還に 2〜3 Hz の 1 次ローパスを足しても 1 Hz の増幅は減らない（現行比 0.98〜1.02）。ゲイン余裕はむしろ 12.8 → 11.9 dB に低下する。0.8 Hz 以下なら基準を満たすが、設計モデル K=1.0 の速度ループ PM が 28 度（0.8 Hz）〜20 度（0.5 Hz）まで落ちる。 |
| 5 | 3 基準（位置 PM ≥ 45 度、速度ループ GM ≥ 8 dB、1 Hz ノイズ→傾き ≤ 現行の 2/3）を満たす候補は多数ある（§5 表）。ただし 3 基準だけでは「保持が締まる」ことは保証されない。ゲインを下げるだけの候補（A\*）は保持（外乱での最大変位）が現行の約 1.5 倍に緩む。 |
| 6 | 速度 PI の出力に「ラグ補償器」（低域のゲインを持ち上げ、高域のゲインを下げる 1 次の進み遅れ要素）を 1 段足すと、1 Hz 付近（0.7〜2 Hz）の予測傾き指令 RMS を現行比 −40 % 前後に減らしつつ、保持を現行と同程度に保てる（B\*）。ファームウェアのコード変更が要る。 |
| 7 | 次回飛行は、まずパラメータ変更だけで済む A\*（`position.pos.kp 0.35`、`position.pos.ti 20`、`position.vel.kp 2.0`、`position.vel.ti 1.5`）で「位置の揺れ（傾き指令の 0.7〜2 Hz 成分）の減少」と「保持の緩み」を実機で確認し、緩みが許せなければ B\*（ラグ補償器付き）を実装して飛ばす（§6）。 |

## 2. 現行の制御器構造（Step 0）

ファームウェアは `firmware/vehicle`（作業ツリーの HEAD は 20e9ed8e。以下の行番号はこの時点のもの）。

### 構造

```
位置目標 p_sp ──(+)→ [位置 PI] ──→ 目標速度 v_sp(クランプ ±1.0 m/s)
                (−)                      │
                 ↑ p(ESKF)             (+)→ [速度 PI] ──→ 目標加速度 a_cmd(クランプ ±1.711 m/s²)
                                       (−)                      │
                                        ↑ v(ESKF 速度)           ↓ ヨー回転（NED→機体）
                                                                 ↓ 傾き指令 = ∓ a/g（クランプ ±0.1745 rad）
                                                                 ↓ + 姿勢トリム → 姿勢ループ
```

### ソース上の確認事項

| 項目 | 内容 | 場所 |
|------|------|------|
| カスケード本体 | NED の N・E 軸ごとに位置 PI → 速度 PI → 加速度。位置 PI は誤差 \(p_{sp}-p\)、速度 PI は誤差 \(v_{sp}-v\) | `components/sf_controller_pid/pid_controller.cpp:1603-1610`（`computePositionHold` は :1526 から） |
| PID の形 | \(C(s)=K_p\,(1+1/(T_i s))\)。微分項は無し（`td` は既定 0 のまま、位置・速度とも設定していない）。台形則の積分、条件付き積分（出力が飽和し誤差が同方向なら積分を止める）、出力クランプ | `components/sf_controller_pid/include/pid.hpp:96-172` |
| 速度のフィルタ | 無し。ESKF の速度 `state.velocity[0..1]` をそのまま使う | `pid_controller.cpp:1609-1610` |
| 位置 PI の出力上限 | ±1.0 m/s | `include/pid_controller.hpp:367`、`pid_controller.cpp:180-181` |
| 速度 PI の出力上限 | ±g × 0.1745 = ±1.711 m/s² | `include/pid_controller.hpp:258`、`pid_controller.cpp:182-183` |
| 傾きへの変換 | `pitch_sp = clamp(−a_x,body / g)`、`roll_sp = clamp(+a_y,body / g)`、クランプ ±0.1745 rad（10 度）。g = 9.80665 m/s² | `pid_controller.cpp:1614-1637`、`components/sf_math/include/sf_math.hpp:39` |
| フィードフォワード | 無し（純フィードバック）。角度設定点に姿勢トリム（学習値）を足してから姿勢ループへ | `pid_controller.cpp:620-621` |
| 制御周期 | 400 Hz（dt = `IMU_DT` = 2.5 ms） | `tasks/control_task.cpp:405`、`main/config.hpp:131` |
| 現行ゲイン（既定値） | 位置 Kp 0.4・Ti 5.0 s、速度 Kp 3.0・Ti 2.0 s | `components/sf_core/params.cpp:583-586`（既定値）、:923-926（登録）、読み込みは `pid_controller.cpp:157-160` |
| 旧ゲイン | 位置 Kp 1.0・Ti 5.0 s、速度 Kp 0.8・Ti 2.0 s | `git show 38dc38d8^:firmware/vehicle_new/components/sf_core/params.cpp` の :306-309。履歴: 9a2c9dad（2026-06-06、速度 Kp 0.3→0.8）→ 38dc38d8（2026-06-22 16:51、位置 0.3・速度 2.0 へ）→ 880634b0（同 17:37、位置 0.4・速度 3.0 へ） |

### ログから復元した実際のゲイン

ソースやメモの値を信用せず、ホバーログの `angle_ref`（傾き指令 [rad]）と速度から、速度ループの Kp を逆算した（0.7〜4 Hz の帯域で \(\text{pitch\_ref}=+(K_p/g)\,v_{fwd}\)、\(\text{roll\_ref}=-(K_p/g)\,v_{right}\) を最小二乗。符号は §2 のソースから導出）。

| ログ | 復元した Kp（pitch / roll） | 相関 | 判定 |
|------|-----------------------------|------|------|
| 20260622T161055 | 0.71 / 0.87（POS_HOLD 区間は 8 s のみ） | 0.82 / 0.95 | 旧ゲイン 0.8 |
| 20260622T165808 | 2.03 / 2.02 | 0.99 | 2.0 |
| 20260622T173150 | 3.04 / 3.03 | 0.99 | 3.0（コミット 17:37 より前だが、実機側で設定済みだった） |
| 20260717T224906, 20260717T231940, 20260718T022929 | 2.99 / 2.99、3.01 / 2.95、2.99 / 2.99 | 0.96〜0.98 | 3.0 |

この結果は、`angle_ref` の単位が rad であること、符号の導出、g での除算が正しいことの確認にもなっている。ノイズモデルには Kp = 3.0 で飛んだ 4 本（20260622T173150、20260717T224906、20260717T231940、20260718T022929）だけを使った。

## 3. 実測モデルの同定（Step 1）

### 方法

手動 ALT_HOLD のスティックスイープ（2026-06-22 の 5 本。20260622T174939、180635、180708、180739、180847）の離陸 1.5 s 後〜着陸 1 s 前（ToF 高度 > 0.25 m）を使う。ALT_HOLD ではスティックが傾き指令そのもの（位置ループは介在しない）。信号は 50 Hz（`ctrl_ref` の時刻）に揃え、Welch 法（信号を重ね合わせ窓で切り出してスペクトルを平均する方法。窓長 10.24 s、重なり 75 %、Hann 窓、線形トレンド除去）で H1 推定（入力に雑音が無いとみなす周波数応答の推定。\(H=P_{xy}/P_{xx}\)）とコヒーレンス（入出力の線形な関係の強さ、0〜1）を求めた。ロール軸・ピッチ軸の全区間（34 区間）をプールして使う。周波数の刻みは 0.098 Hz（0.25 Hz の列は最寄りの 0.293 Hz）。

| 記号 | 定義 | 符号・座標 |
|------|------|-----------|
| \(\alpha(j\omega)\) | `angle_ref` → 実際の傾き（ESKF のクォータニオンからオイラー角、順序 [w,x,y,z]） | ロール: 傾き = roll。ピッチ: 傾き = −pitch（前進加速度は \(-g\cdot\text{pitch}\)） |
| \(\gamma_{vel}(j\omega)\) | 傾き → \(\mathrm{d}v_{ESKF}/\mathrm{d}t/g\)（ESKF 速度を機体進行方向座標へ回し、\(H_{tilt\to v}\cdot j\omega/g\)） | ロール → 右向き、ピッチ → 前向き |
| \(\gamma_{acc}(j\omega)\) | 傾き → 加速度計から求めた水平加速度 / g（加速度計を姿勢で NED へ回し、重力を引く） | 姿勢にジャイロ積分（`gyro`）と ESKF の 2 通り |
| \(P_a/g\) | `angle_ref` → 加速度 / g（\(=\alpha\gamma\)）。\(j\omega H_{ref\to v}/g\)（速度ベース）と \(H_{ref\to a}/g\)（加速度計ベース）の 2 通り | 設計モデル \(K e^{-Ls}\) の \(K\) に相当 |

### 水平加速度をどう得るか（比較と判断）

| 方法 | 長所 | 欠点 | 採否 |
|------|------|------|------|
| 加速度計（姿勢で回して重力を引く） | 物理に近い。抗力（機体系の比力）も見える | 推力は機体 z 方向なので、水平加速度は **使った傾き推定そのものにほぼ等しい**（\(a\approx g\tan\theta-\text{抗力}\)）。γ が 1 付近に出るのは同語反復で、フロー速度の過小評価や推定器の遅れは見えない。ジャイロ積分の姿勢は低域でドリフトする（30 s で約 10 度）ため 0.5 Hz 以下のコヒーレンスが 0.01〜0.2 | 物理上限（参考）として併記 |
| ESKF 速度の時間微分 | 制御器が実際に見る速度（フロー・推定器の遅れや尺度誤差込み）で、ループ解析に直結。コヒーレンスも低域で高い | 微分でノイズが増える（H1 は速度に対して直接推定し \(j\omega\) を後から掛けて回避） | **ループ解析の主モデル** |

\(\alpha\) と \(\gamma\) を別々に推定して掛けた積は、低域でコヒーレンスが低く（0.3 Hz で \(\alpha\) 0.32、\(\gamma_{vel}\) 0.35）、入力側に雑音がある H1 推定の性質で過小になる（0.3 Hz: 積 0.14 に対し直接推定 0.40）。入力がノイズ無しの指令である `angle_ref` → 速度の直接推定（コヒーレンス 0.93）を使った。1 Hz では積 0.708∠−43 度と直接推定 0.747∠−43 度が一致する。

### 周波数応答（ロール・ピッチをプール、大きさ∠位相、c = コヒーレンス）

| 量 | 0.098 Hz | 0.293 Hz | 0.488 Hz | 0.977 Hz | 1.953 Hz |
|----|----------|----------|----------|----------|----------|
| \(\alpha\)（ESKF 傾き） | 0.55∠9° c0.06 | 0.49∠0° c0.32 | 0.55∠6° c0.39 | 0.86∠−34° c0.92 | 0.77∠−99° c0.17 |
| \(\gamma_{acc}\)（ジャイロ姿勢） | 0.01∠−120° c0.01 | 0.12∠43° c0.16 | 0.21∠55° c0.20 | 0.83∠7° c0.83 | 0.42∠−30° c0.36 |
| \(\gamma_{acc}\)（ESKF 姿勢） | 0.19∠158° c0.23 | 0.28∠−66° c0.08 | 0.47∠1° c0.17 | 0.97∠9° c0.87 | 0.59∠14° c0.56 |
| \(\gamma_{vel}\)（速度の微分） | 0.02∠25° c0.05 | 0.29∠13° c0.35 | 0.36∠1° c0.35 | 0.82∠−10° c0.86 | 0.21∠34° c0.06 |
| **\(P_a/g\)（速度ベース、主モデル）** | **0.18∠12° c0.79** | **0.40∠12° c0.93** | **0.44∠6° c0.65** | **0.75∠−43° c0.87** | 0.33∠−81° c0.04 |
| \(P_a/g\)（加速度計ベース、参考） | 0.29∠3° c0.39 | 0.49∠13° c0.76 | 0.58∠18° c0.73 | 0.95∠−27° c0.97 | 0.74∠−107° c0.36 |

コヒーレンスが 0.5 以上の帯域（プール）: \(\alpha\) は 0.59〜1.56 Hz、\(\gamma_{vel}\) は 0.59〜1.37 Hz、\(\gamma_{acc}\)（ジャイロ姿勢）は 0.78〜1.66 Hz、\(\gamma_{acc}\)（ESKF 姿勢）は 0.59〜2.64 Hz、\(P_a/g\)（速度ベース）は 0.10〜1.37 Hz（14 点すべて）、\(P_a/g\)（加速度計ベース）は 0.20〜1.66 Hz。それ以外（表で c が 0.5 未満の値、特に \(\alpha\)・\(\gamma\) の低域と全量の 1.5 Hz 超）は信頼しない。スティックの入力パワーは約 0.1〜1.5 Hz に集中し（1.5 Hz 超は 1 桁小さい）、2 Hz 付近の値は信頼できない。値の全表は `out/ident_freqresp.csv`（ロール・ピッチ別を含む）。

### 読み取れること

- 傾き追従 \(\alpha\) は 1 Hz で 0.86（位相 −34 度、等価な遅れ約 0.1 s）だが、低域では約 0.5 しかない。これは `params.cpp` のコメント（傾き達成度 約 0.58）と整合する。なお今回のスイープは姿勢の積分時間 `att.ti` = 4 の時期（`att.ti` を 2 にしたのは 18:48 のコミット abce8e68 で、スイープより後）なので、現行（`att.ti` = 2）では低域の傾き追従はこれより良い可能性がある（未確認）。
- ESKF 速度が示す「指令傾き → 加速度」の実効ゲインは、低域（0.1〜0.3 Hz）で 0.18〜0.40、1 Hz で 0.75 と、周波数とともに増える。位相はほぼ 0（+12 度〜−43 度）で、極零点による進み位相は小さいので、**抗力の極ではなく、低域で速度推定（オプティカルフロー由来）が実際より小さく出る**ことに合う。速度ループの交差周波数（約 0.15 Hz）付近の実効 K は約 0.2〜0.3 で、設計範囲 K = 0.3〜1.0 の下端か、それより少し下になる。
- 加速度計ベースは同じ周波数で速度ベースの 1.2〜1.6 倍大きく、1 Hz で 0.95。この差は、推定速度の尺度が縮んでいること（\(c\) の自由当てはめ値 0.63）と推定器の遅れによる、と解釈できる（原因の切り分けは未実施）。

### 抗力モデル \(a=g\theta-k_d v\)（\(\gamma=s/(s+k_d)\)）の \(k_d\)

| 推定方法 | \(k_d\) [1/s] | 備考 |
|----------|---------------|------|
| 傾き → ESKF 速度の応答に \(V/\theta=g/(s+k_d)\) を当てはめ（ゲイン固定 1） | プール 0.0、ロール 0.0、ピッチ 0.41 | 0.09〜1.6 Hz、コヒーレンス ≥ 0.3 の 14 区間（プール） |
| 同、ゲイン \(c\) も自由 | プール \(k_d\)=0.0・\(c\)=0.63、ロール 0.0・0.58、ピッチ 0.27・0.73 | 尺度の縮み \(c\approx0.6\)〜0.7 を吸収 |
| 加速度計の機体系比力を機体系 ESKF 速度に回帰（時間領域、5 Hz ローパス） | 機体 x 0.99、機体 y 0.76、プール 0.87 | 推力は機体 z 方向なので比力の水平成分は抗力のみ。ただし加速度計の傾き感度（取付誤差・振動）があれば \(k_d\) を過大にする |

2 つの方法の \(k_d\)（0〜0.4 と 0.87）は一致せず、抗力は 0〜0.9 1/s の範囲としか言えない。速度の位相（低域で −78 度 = ほぼ積分器）は大きな \(k_d\)（0.9 なら 0.1 Hz で位相 −35 度）と合わないため、ループ解析の主モデルには抗力を入れず、実測応答の当てはめ（下）を使った。抗力の感度は `out/drag_sensitivity.csv`（\(k_d\) = 0, 0.5, 0.9 での PM・GM。抗力があると K=0.3 の現行の位置 PM は 43.6 → 38.9（0.5）→ 32.0 度（0.9）に下がる）。

### ループ解析用の滑らかなパラメトリックモデル

0.05〜3 Hz 全域を一様に当てはめるのではなく、コヒーレンス ≥ 0.5 の区間（0.098〜1.37 Hz の 14 点、プール）に、次の 4 パラメータモデルを複素対数誤差（大きさと位相）をコヒーレンス由来の標準偏差で重み付けして最小二乗で当てはめた（2 Hz 以上は外挿）。

$$\frac{P_a(s)}{g}=K_0\,e^{-Ls}\,\frac{1+s/\omega_z}{1+s/\omega_p}$$

| モデル | \(K_0\)（低域ゲイン） | \(L\) [s] | \(f_z\) [Hz] | \(f_p\) [Hz] | 高域ゲイン \(K_0 f_p/f_z\) | 当てはめ残差（対数大きさ RMS / 位相 RMS） |
|--------|------|------|------|------|------|------|
| **速度ベース・プール（主）** | 0.228 | 0.182 | 0.190 | 0.683 | 0.82 | 0.21 / 7.0 度 |
| 速度ベース・ロール | 0.203 | 0.186 | 0.154 | 0.506 | 0.67 | 0.15 / 10.1 度 |
| 速度ベース・ピッチ | 0.249 | 0.202 | 0.229 | 1.093 | 1.19 | 0.19 / 3.5 度 |
| 加速度計ベース・プール（参考） | 0.321 | 0.159 | 0.255 | 0.993 | 1.25 | 0.07 / 4.7 度 |

\(\alpha\gamma\) の積に対する同様の当てはめは、使える点が 9 点（0.6〜1.4 Hz）に限られ不安定だったため使っていない（`out/measured_model.json` に参考値）。設計モデルの遅れ \(L=0.15\) s に対し、実測の当てはめは 0.16〜0.20 s。

## 4. ループ解析の設定（Step 2）

### プラントと制御器

速度ループの制御器は加速度 \([m/s^2]\) を出し、ファームウェアが \(/g\) で傾きにするため、加速度指令から速度までのプラントは \(P_v(s)=M(s)/s\)（\(g\) は相殺）。\(M\) は「傾き指令あたりの加速度 / g」で、設計モデルでは \(M=K e^{-Ls}\)（\(L=0.15\) s、\(K\in\{0.3,0.4,0.7,1.0\}\)、走査は 0.2〜1.2）、実測モデルでは §3 の当てはめ。

$$L_v=C_v\,F\,\frac{M}{s},\qquad S_v=\frac{1}{1+L_v},\qquad L_p=C_p\,\frac{T_v}{s},\quad T_v=\frac{C_v M/s}{1+L_v}$$

位置ループ \(L_p\) は位置コントローラの出力で切り、速度ループを閉じた状態（\(T_v\)）で評価する。\(F\) は速度帰還のローパス（無ければ 1）。速度ノイズ \(n\) から傾き指令までは \(-C_v F S_v/g\)。

### 合格基準

| 記号 | 基準（依頼） | 判定に使うモデル |
|------|-------------|------------------|
| (a) | 位置ループ PM ≥ 45 度、K = 0.3, 0.4, 0.7, 1.0 の全て | 設計モデル（\(L=0.15\) s） |
| (b) | 速度ループの上側ゲイン余裕（位相が −180 度を下向きに横切る点での余裕）≥ 8 dB | 実測モデル（速度ベース・プール） |
| (c) | 1 Hz の速度ノイズ→傾き指令ゲイン ≤ 現行の 2/3（現行 22.18 deg/(m/s)） | 実測モデル |

### 追加の条件（本スタディで加えたもの）

3 基準だけだと、PM が 6〜15 度しかない脆い解や、1 Hz だけ下げて 0.2〜0.5 Hz のノイズを増幅する解が選ばれてしまった（探索の途中で確認）。そこで第 2 水準を追加した。

| 記号 | 条件 | 理由 |
|------|------|------|
| (d) | 速度ループ PM ≥ 30 度（設計モデル K=0.3〜1.0）かつ ≥ 45 度（実測モデル） | 位相の余裕が無い解の排除 |
| (e) | K = 0.2〜1.2 で閉ループ極が全て安定（遅れをパデ近似 4 次） | 周波数応答の読み間違い防止 |
| (f) | 実測モデル 4 種（プール・ロール・ピッチ・加速度計ベース）で GM ≥ 8 dB | モデル誤差への耐性 |
| (g) | 予測傾き指令 RMS（0.1〜20 Hz）≤ 現行 | 全体としてノイズを増やさない |
| (h) | 保持性能: 加速度外乱 0.17 m/s²（傾きトリム誤差 約 1 度相当）に対する最大位置変位が現行の 1.25 倍以下（K=0.3 と 1.0） | 保持を大きく緩めない |

探索の段階: 全 51156 通り → (a)(b)(c) を満たすもの 16673 → (d)(f)(g) まで 9017 → (e)(h) まで 352（(h) の上限を 1.25 倍とした場合）。(h) を 1.0 倍以下に絞っても 12 件が残り、最も締まるもので現行の 0.94 倍。ただしそれらは設計 K=1.0 の速度 PM が 31〜34 度と余裕が小さい（系統 B）。系統 A（パラメータ変更のみ）と C（ローパスのみ）は、(a)(b)(c) を満たす候補は多数あるが、(d)(g) まで含めて保持 1.25 倍以内に収まるものは A が 0 件、C が 5 件（ローパス 0.8 Hz 前後）だった。

### 速度推定ノイズのスペクトル（ホバーログ）

ホバーログ（POS_HOLD かつ飛行中、離陸 3 s 後〜着陸 3 s 前、Kp = 3.0 の 4 本）の速度推定の PSD（単位周波数あたりのパワー）を Welch 法（窓 10.24 s）で求め、機体の前方・右方向の平均をとった。

**ノイズと実際の運動の分離**: 閉ループでは \(v_{meas}=S_v\,(n+d_{eq})\)（\(d_{eq}\) は実際の外乱が速度に等価に入る分）。ホバーログだけでは \(n\) と \(d_{eq}\) を分けられないので、次の **上限** を使った。

$$\Phi_n(f)=\Phi_{v_{meas}}(f)\,/\,|S_{v,\text{現行}}(f)|^2\quad(f\ge0.5\ \mathrm{Hz}),$$

0.5 Hz 未満（実際の位置保持の運動がある帯域）は 0.5〜0.8 Hz の平均値で平坦に延長した。実際の運動もノイズとして数えるので、傾き指令ノイズの予測値は過大側（上限）。検算として、現行ゲインでの予測傾き RMS（0.1〜20 Hz）はログの `angle_ref` の標準偏差（ロール/ピッチ）と矛盾しない（20260622T173150: 予測 0.52 度 vs 実測 0.82/0.71 度、20260717T224906: 2.02 vs 2.70/1.36、20260717T231940: 1.67 vs 2.27/1.19、20260718T022929: 1.62 vs 1.80/1.49）。

| ログ | 速度推定の RMS [mm/s]: 0.05–0.3 / 0.3–0.7 / 0.7–2 / 2–5 / 5–20 Hz |
|------|------|
| 20260622T161055（旧ゲイン、8 s） | 20 / 16 / 21 / 15 / 12 |
| 20260622T165808（Kp 2.0） | 10 / 10 / 15 / 6 / 5 |
| 20260622T173150 | 16 / 12 / 24 / 13 / 8 |
| 20260717T224906 | 24 / 39 / 35 / 7 / 8 |
| 20260717T231940 | 26 / 35 / 30 / 8 / 9 |
| 20260718T022929 | 24 / 43 / 46 / 7 / 9 |

プールしたノイズの上限（0.5〜2 Hz の RMS 65 mm/s など）は 20260622T173150（0.7〜2 Hz で 24 mm/s）より大きな 2026-07 のログに引っ張られ、シミュレーション用の合成ノイズは RMS 87.6 mm/s と大きい。**時間領域のノイズ駆動の絶対値（位置 RMS 数十 mm 等）は実機の保持誤差（RMS 16〜20 mm）より大きく出る**ので、候補間の比較にだけ使うこと。

### 候補の設計方法（探索したパラメータ）

制御器は \(C_v(s)=K_{v}\,(1+1/(T_{iv}s))\cdot\)（ラグ補償器）\(\cdot F\)、\(C_p=K_{p}(1+1/(T_{ip}s))\)。ラグ補償器は \(\beta\,(1+s/\omega_z)/(1+s\beta/\omega_z)\)（低域ゲイン \(\beta\)、高域ゲイン 1、零点 \(f_z=\beta f_p\)、極 \(f_p\)）で、\(K_v\) が高域ゲイン、\(\beta K_v\) が低域ゲイン。

| 系統 | 内容 | 探索格子 |
|------|------|----------|
| A | PI のみ（パラメータ変更だけで実現） | \(K_v\)∈{1, 1.25, 1.5, 1.75, 2, 2.5, 3}、\(T_{iv}\)∈{1.5, 2, 3, 4}、\(K_p\)∈{0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5}、\(T_{ip}\)∈{5, 10, 20} |
| B | PI + ラグ補償器 | A に加え \(\beta\)∈{1.25, 1.5, 2, 3}、\(f_p\)∈{0.2, 0.3, 0.45, 0.6, 0.9} Hz |
| C | PI + 速度帰還ローパス | A に加え \(f_c\)∈{0.5, 0.8, 1, 1.5, 2, 3} Hz |
| D | PI + ラグ + ローパス | B に加え \(f_c\)∈{0.8, 1.5, 2.5} Hz |

候補名の意味（表の「名」）:

| 名 | 内容 |
|----|------|
| N0 | 現行 PI |
| N1 | 旧ゲイン |
| N2 | 位置 Ti 10 s（他は現行） |
| N3 | 速度 Kp 2.0（他は現行） |
| N4, N5 | 現行ゲイン + 速度帰還ローパス 2.5 Hz, 2.0 Hz |
| N6 | 速度 Kp 2.0 + ローパス 2.0 Hz |
| N7, N8, N9 | 現行ゲイン + ローパス 1.0, 0.8, 0.5 Hz |
| A\* | 系統 A で (a)(b)(c) を満たす中で保持が最も締まるもの |
| Cq, Cf | 系統 C の第 2 水準通過のうち、1 Hz 増幅が最小（q）／保持が最も締まる（f） |
| Bq, Bb, Bf | 系統 B で 1 Hz 増幅が最小（q）／予測傾き RMS（0.1〜20 Hz）が最小（b）／保持が最も締まる（f） |
| Dq, Db, Df | 系統 D で同様 |
| B\*, D\* | 系統 B, D の「最悪余裕が最大」（1 Hz 比 / (2/3)、保持比 / 1.25、45 度 / 位置 PM 最小、傾き RMS 比、0.7〜2 Hz 傾き RMS 比 / 0.75 の最大値を最小化） |

## 5. 結果

### 表 1: 3 つの合格基準（○ = 満たす）

| 名 | パラメータ（pos = 位置 Kp / Ti[s]、vel = 速度 Kp / Ti[s]） | (a) 位置 PM, K=0.3 / 0.4 / 0.7 / 1.0 [deg] | (b) 実測モデルの速度ループ GM [dB]@[Hz] | (c) 1 Hz ノイズ→傾き [deg/(m/s)]（現行比） | 判定 a/b/c |
|---|---|---|---|---|---|
| N0 current PI | pos 0.4/5, vel 3/2 | 43.6 / 53.2 / 60.9 / 62.8 | 12.8 @ 1.58 | 22.18（1.00） | × / ○ / × |
| N1 old gains | pos 1/5, vel 0.8/2 | -33.7 / -24.3 / -4.5 / 9.1 | 24.2 @ 1.58 | 5.00（0.23） | × / ○ / ○ |
| N2 pos Ti 10 s | pos 0.4/10, vel 3/2 | 54.8 / 64.3 / 71.8 / 73.6 | 12.8 @ 1.58 | 22.18（1.00） | ○ / ○ / × |
| N3 vel Kp 2.0 | pos 0.4/5, vel 2/2 | 22.1 / 38.0 / 56.4 / 60.6 | 16.3 @ 1.58 | 13.74（0.62） | × / ○ / ○ |
| N4 LPF 2.5 Hz (current gains) | pos 0.4/5, vel 3/2, LPF 2.5Hz | 45.2 / 55.4 / 63.0 / 64.7 | 11.9 @ 1.23 | 22.58（1.02） | ○ / ○ / × |
| N5 LPF 2.0 Hz (current gains) | pos 0.4/5, vel 3/2, LPF 2Hz | 45.6 / 56.0 / 63.5 / 65.2 | 11.9 @ 1.17 | 21.79（0.98） | ○ / ○ / × |
| N6 vel Kp 2.0 + LPF 2.0 Hz | pos 0.4/5, vel 2/2, LPF 2Hz | 22.2 / 39.5 / 59.1 / 63.2 | 15.4 @ 1.17 | 12.90（0.58） | × / ○ / ○ |
| N7 LPF 1.0 Hz (current gains) | pos 0.4/5, vel 3/2, LPF 1Hz | 47.3 / 58.7 / 66.1 / 67.6 | 12.4 @ 0.98 | 16.23（0.73） | ○ / ○ / × |
| N8 LPF 0.8 Hz (current gains) | pos 0.4/5, vel 3/2, LPF 0.8Hz | 47.9 / 60.1 / 67.4 / 68.8 | 12.8 @ 0.93 | 13.81（0.62） | ○ / ○ / ○ |
| N9 LPF 0.5 Hz (current gains) | pos 0.4/5, vel 3/2, LPF 0.5Hz | 47.8 / 64.3 / 71.5 / 72.6 | 13.9 @ 0.81 | 9.12（0.41） | ○ / ○ / ○ |
| A* gain-only, stiffest level-1 passer | pos 0.35/20, vel 2/1.5 | 48.9 / 68.7 / 78.3 / 79.9 | 16.2 @ 1.56 | 13.85（0.62） | ○ / ○ / ○ |
| Cq C PI+LPF, quietest at 1 Hz | pos 0.5/10, vel 3/4, LPF 0.8Hz | 48.2 / 59.3 / 73.0 / 77.4 | 13.1 @ 0.95 | 13.79（0.62） | ○ / ○ / ○ |
| Cf C PI+LPF, firmest hold | pos 0.5/10, vel 3/3, LPF 0.8Hz | 47.3 / 60.1 / 74.6 / 78.6 | 13.0 @ 0.94 | 13.79（0.62） | ○ / ○ / ○ |
| Bq B PI+lag, quietest at 1 Hz | pos 0.5/10, vel 1.25/4, lag b=3 fz=0.9Hz | 46.9 / 57.9 / 69.6 / 73.0 | 17.6 @ 1.31 | 11.27（0.51） | ○ / ○ / ○ |
| Bb B PI+lag, lowest broadband tilt noise | pos 0.4/20, vel 2/1.5, lag b=1.25 fz=0.375Hz | 48.6 / 69.2 / 79.1 / 80.7 | 15.9 @ 1.53 | 14.42（0.65） | ○ / ○ / ○ |
| Bf B PI+lag, firmest hold | pos 0.5/5, vel 1.75/4, lag b=3 fz=0.6Hz | 47.8 / 56.5 / 63.9 / 65.9 | 15.9 @ 1.40 | 14.49（0.65） | ○ / ○ / ○ |
| Dq D PI+lag+LPF, quietest at 1 Hz | pos 0.5/10, vel 1.75/4, lag b=2 fz=0.6Hz, LPF 2.5Hz | 46.9 / 58.3 / 70.8 / 74.5 | 14.9 @ 1.11 | 13.21（0.60） | ○ / ○ / ○ |
| Db D PI+lag+LPF, lowest broadband tilt noise | pos 0.35/5, vel 2/1.5, lag b=1.5 fz=0.3Hz, LPF 2.5Hz | 53.9 / 62.1 / 64.0 / 64.2 | 14.8 @ 1.16 | 13.99（0.63） | ○ / ○ / ○ |
| Df D PI+lag+LPF, firmest hold | pos 0.5/10, vel 2/3, lag b=2 fz=0.4Hz, LPF 2.5Hz | 47.1 / 62.0 / 73.8 / 76.6 | 14.4 @ 1.14 | 14.51（0.65） | ○ / ○ / ○ |
| B* B-family balanced (largest worst-case margin) | pos 0.5/20, vel 1.5/3, lag b=3 fz=0.6Hz | 52.5 / 67.6 / 77.9 / 80.4 | 17.2 @ 1.39 | 12.05（0.54） | ○ / ○ / ○ |
| D* D-family balanced (largest worst-case margin) | pos 0.5/20, vel 1.75/3, lag b=2 fz=0.6Hz, LPF 2.5Hz | 50.0 / 63.7 / 77.2 / 80.7 | 14.9 @ 1.10 | 13.22（0.60） | ○ / ○ / ○ |

現行 PI は (a) と (c) を満たさない。(a) は K=0.3 の 43.6 度だけ（K=0.4 以上は 53 度以上）。旧ゲインは (b)(c) を満たすが、位置ループが不安定（PM が負）。N3（速度 Kp 2.0）は (a) が K=0.3 で 22.1 度、K=0.4 で 38.0 度。N2（位置 Ti 10 s）は (a) だけ満たす。

### 表 2: 速度ループ（実測モデル）の余裕と予測ノイズ

S は感度関数 \(S_v=1/(1+L_v)\)（外乱・ノイズが閉ループで何倍になるか。1 を超える帯域では増幅される）。「S>1 の帯域」はピークを含む連続区間（10 Hz まで）。

| 名 | 速度ループ（実測）交差 [Hz] / PM [deg] | S ピーク@[Hz] / S>1 の帯域 [Hz] | 設計モデル 速度ループ PM, K=0.3 / 1.0 [deg] | 実測モデル 位置 PM [deg] | 予測 傾き指令 RMS, 0.7–2 Hz / 0.1–20 Hz [deg] | 最悪 GM（実測モデル 4 種）[dB] |
|---|---|---|---|---|---|---|
| N0 current PI | 0.15 / 79.0 | 1.33@1.32 / 0.57–2.81 | 54.9 / 54.5 | 39.0 | 0.93 / 1.67 | 10.4 |
| N1 old gains | 0.05 / 41.9 | 1.40@0.05 / 0.04–0.18 | 34.6 / 53.4 | -20.7 | 0.22 / 0.45 | 21.9 |
| N2 pos Ti 10 s | 0.15 / 79.0 | 1.33@1.32 / 0.57–2.81 | 54.9 / 54.5 | 50.7 | 0.93 / 1.67 | 10.4 |
| N3 vel Kp 2.0 | 0.10 / 65.6 | 1.20@1.29 / 0.51–2.82 | 49.3 / 58.7 | 22.8 | 0.59 / 1.14 | 14.0 |
| N4 LPF 2.5 Hz (current gains) | 0.15 / 75.4 | 1.38@1.03 / 0.44–2.21 | 51.2 / 44.0 | 40.6 | 0.98 / 1.76 | 10.1 |
| N5 LPF 2.0 Hz (current gains) | 0.15 / 74.5 | 1.39@0.97 / 0.41–2.13 | 50.3 / 41.7 | 41.0 | 0.96 / 1.77 | 10.3 |
| N6 vel Kp 2.0 + LPF 2.0 Hz | 0.10 / 62.6 | 1.23@0.95 / 0.35–2.15 | 45.9 / 49.5 | 24.0 | 0.58 / 1.16 | 13.8 |
| N7 LPF 1.0 Hz (current gains) | 0.15 / 69.9 | 1.38@0.77 / 0.31–1.92 | 45.8 / 32.0 | 42.9 | 0.80 / 1.70 | 11.3 |
| N8 LPF 0.8 Hz (current gains) | 0.15 / 67.7 | 1.37@0.70 / 0.26–1.87 | 43.5 / 28.2 | 43.8 | 0.70 / 1.64 | 11.8 |
| N9 LPF 0.5 Hz (current gains) | 0.15 / 61.2 | 1.35@0.55 / 0.16–1.77 | 37.2 / 19.9 | 46.2 | 0.48 / 1.45 | 13.4 |
| A* gain-only, stiffest level-1 passer | 0.11 / 61.2 | 1.20@1.27 / 0.47–2.82 | 43.0 / 54.3 | 49.5 | 0.60 / 1.17 | 13.9 |
| Cq C PI+LPF, quietest at 1 Hz | 0.13 / 79.4 | 1.35@0.73 / 0.33–1.88 | 56.5 / 33.8 | 47.6 | 0.70 / 1.55 | 12.1 |
| Cf C PI+LPF, firmest hold | 0.14 / 74.9 | 1.36@0.72 / 0.31–1.88 | 51.8 / 32.0 | 47.7 | 0.70 / 1.58 | 12.0 |
| Bq B PI+lag, quietest at 1 Hz | 0.16 / 74.5 | 1.22@0.73 / 0.28–2.67 | 49.1 / 33.8 | 46.7 | 0.54 / 1.38 | 15.7 |
| Bb B PI+lag, lowest broadband tilt noise | 0.13 / 62.8 | 1.21@1.21 / 0.38–2.79 | 41.1 / 47.7 | 51.8 | 0.63 / 1.30 | 13.7 |
| Bf B PI+lag, firmest hold | 0.20 / 69.2 | 1.24@0.88 / 0.27–2.72 | 41.8 / 32.0 | 44.6 | 0.67 / 1.63 | 13.9 |
| Dq D PI+lag+LPF, quietest at 1 Hz | 0.15 / 75.3 | 1.27@0.79 / 0.28–2.14 | 50.7 / 34.3 | 46.8 | 0.62 / 1.44 | 13.5 |
| Db D PI+lag+LPF, lowest broadband tilt noise | 0.15 / 56.9 | 1.26@0.90 / 0.13–2.18 | 33.2 / 34.9 | 46.8 | 0.63 / 1.41 | 13.2 |
| Df D PI+lag+LPF, firmest hold | 0.16 / 67.8 | 1.28@0.85 / 0.24–2.17 | 42.4 / 33.3 | 49.2 | 0.67 / 1.51 | 12.9 |
| B* B-family balanced (largest worst-case margin) | 0.18 / 65.1 | 1.21@0.82 / 0.21–2.72 | 38.7 / 31.3 | 55.1 | 0.56 / 1.44 | 15.2 |
| D* D-family balanced (largest worst-case margin) | 0.15 / 71.0 | 1.27@0.78 / 0.26–2.14 | 46.2 / 32.3 | 52.0 | 0.62 / 1.47 | 13.4 |

現行の \(|S_v|\) は 1.32 Hz で 1.33 に達し、0.57〜2.81 Hz で 1 を超える。これが約 1 Hz の位置の揺れの帯域に一致する。速度ループの交差周波数は約 0.15 Hz、位相余裕は 79 度で、増幅を決めているのは余裕ではなく 1 Hz 付近のゲイン（\(K_p/g\) ≈ 17.5 deg/(m/s) × \(|S|\)）である。

### 表 3: 時間領域（設計モデル、400 Hz、クランプ込み）

加速度外乱は 1 s から 0.17 m/s² 一定、位置ステップは 1 s に 0.3 m、突風は 1 s に速度へ +0.5 m/s のインパルス。ノイズ駆動は §4 の合成ノイズ 65 s のうち 5 s 以降。

| 名 | 加速度外乱 0.17 m/s² の最大変位, K=0.3 / 1.0 [m] | 0.3 m ステップ: 行き過ぎ量・整定(±0.03 m), K=0.3 | 同, K=1.0 | 突風 0.5 m/s の最大変位, K=0.3 / 1.0 [m] | ノイズ駆動 位置 RMS, K=0.3 / 1.0 [mm] | ノイズ駆動 傾き指令 RMS, K=0.3 / 1.0 [deg] |
|---|---|---|---|---|---|---|
| N0 current PI | 0.210 / 0.051 | 37 %, 13 s | 20 %, 13 s | 0.33 / 0.16 | 82 / 67 | 2.03 / 1.83 |
| N1 old gains | 1.864 / 0.162 | 906 %, inf s | 73 %, 31 s | 2.88 / 0.44 | 1378 / 90 | 6.39 / 0.73 |
| N2 pos Ti 10 s | 0.215 / 0.052 | 20 %, 14 s | 13 %, 14 s | 0.33 / 0.16 | 76 / 66 | 1.99 / 1.83 |
| N3 vel Kp 2.0 | 0.328 / 0.083 | 58 %, 21 s | 20 %, 12 s | 0.56 / 0.20 | 110 / 69 | 1.50 / 1.28 |
| N4 LPF 2.5 Hz (current gains) | 0.213 / 0.050 | 35 %, 13 s | 20 %, 13 s | 0.36 / 0.18 | 83 / 69 | 2.09 / 2.21 |
| N5 LPF 2.0 Hz (current gains) | 0.214 / 0.050 | 34 %, 13 s | 20 %, 13 s | 0.36 / 0.19 | 83 / 69 | 2.10 / 2.28 |
| N6 vel Kp 2.0 + LPF 2.0 Hz | 0.334 / 0.084 | 57 %, 20 s | 19 %, 13 s | 0.58 / 0.22 | 114 / 71 | 1.55 / 1.45 |
| N7 LPF 1.0 Hz (current gains) | 0.220 / 0.055 | 33 %, 13 s | 19 %, 13 s | 0.38 / 0.21 | 85 / 74 | 2.10 / 2.46 |
| N8 LPF 0.8 Hz (current gains) | 0.224 / 0.058 | 32 %, 13 s | 19 %, 13 s | 0.40 / 0.22 | 86 / 77 | 2.10 / 2.54 |
| N9 LPF 0.5 Hz (current gains) | 0.237 / 0.068 | 32 %, 12 s | 21 %, 13 s | 0.42 / 0.24 | 93 / 93 | 2.11 / 3.03 |
| A* gain-only, stiffest level-1 passer | 0.314 / 0.079 | 20 %, 16 s | 9 %, 5 s | 0.43 / 0.20 | 92 / 71 | 1.48 / 1.33 |
| Cq C PI+LPF, quietest at 1 Hz | 0.254 / 0.061 | 25 %, 7 s | 11 %, 10 s | 0.40 / 0.22 | 67 / 68 | 1.85 / 2.31 |
| Cf C PI+LPF, firmest hold | 0.237 / 0.059 | 25 %, 6 s | 10 %, 10 s | 0.40 / 0.22 | 71 / 70 | 1.93 / 2.42 |
| Bq B PI+lag, quietest at 1 Hz | 0.237 / 0.061 | 31 %, 12 s | 11 %, 11 s | 0.39 / 0.20 | 78 / 74 | 1.93 / 1.98 |
| Bb B PI+lag, lowest broadband tilt noise | 0.252 / 0.063 | 20 %, 13 s | 8 %, 4 s | 0.39 / 0.19 | 89 / 70 | 1.75 / 1.53 |
| Bf B PI+lag, firmest hold | 0.181 / 0.048 | 39 %, 10 s | 18 %, 11 s | 0.36 / 0.18 | 85 / 74 | 2.51 / 2.24 |
| Dq D PI+lag+LPF, quietest at 1 Hz | 0.245 / 0.062 | 29 %, 11 s | 11 %, 11 s | 0.39 / 0.21 | 75 / 72 | 1.88 / 2.06 |
| Db D PI+lag+LPF, lowest broadband tilt noise | 0.237 / 0.063 | 37 %, 13 s | 21 %, 14 s | 0.49 / 0.21 | 113 / 80 | 2.20 / 1.89 |
| Df D PI+lag+LPF, firmest hold | 0.215 / 0.057 | 30 %, 11 s | 11 %, 11 s | 0.38 / 0.20 | 83 / 74 | 2.13 / 2.16 |
| B* B-family balanced (largest worst-case margin) | 0.207 / 0.056 | 24 %, 10 s | 7 %, 4 s | 0.38 / 0.20 | 85 / 77 | 2.24 / 2.10 |
| D* D-family balanced (largest worst-case margin) | 0.233 / 0.060 | 22 %, 5 s | 6 %, 4 s | 0.39 / 0.21 | 77 / 73 | 1.98 / 2.16 |

### 表 4: 時間領域（実測モデルのプラント、同条件）

プラントを §3 の当てはめ（K0=0.228、L=0.182 s、fz=0.190 Hz、fp=0.683 Hz）に置き換えた同じシミュレーション。ノイズが効く 1 Hz 付近で実際の実効 K（約 0.75）を使うので、ノイズ駆動の比較は表 3 より現実に近い。

| 名 | 加速度外乱 0.17 m/s² の最大変位 [m] | 0.3 m ステップ: 行き過ぎ量・整定 | 突風 0.5 m/s の最大変位 [m] | ノイズ駆動 位置 RMS [mm] | ノイズ駆動 傾き指令 RMS [deg] |
|---|---|---|---|---|---|
| N0 current PI | 0.215 | 38 %, 9 s | 0.29 | 69 | 1.68 |
| N1 old gains | 1.397 | 462 %, inf s | 1.85 | 737 | 4.43 |
| N2 pos Ti 10 s | 0.224 | 22 %, 9 s | 0.29 | 65 | 1.66 |
| N3 vel Kp 2.0 | 0.338 | 55 %, 20 s | 0.49 | 77 | 1.20 |
| N4 LPF 2.5 Hz (current gains) | 0.215 | 36 %, 9 s | 0.29 | 69 | 1.76 |
| N5 LPF 2.0 Hz (current gains) | 0.215 | 36 %, 9 s | 0.29 | 69 | 1.77 |
| N6 vel Kp 2.0 + LPF 2.0 Hz | 0.339 | 53 %, 20 s | 0.49 | 77 | 1.23 |
| N7 LPF 1.0 Hz (current gains) | 0.216 | 34 %, 9 s | 0.30 | 69 | 1.75 |
| N8 LPF 0.8 Hz (current gains) | 0.217 | 33 %, 9 s | 0.31 | 69 | 1.71 |
| N9 LPF 0.5 Hz (current gains) | 0.220 | 30 %, 9 s | 0.34 | 70 | 1.59 |
| A* gain-only, stiffest level-1 passer | 0.326 | 19 %, 18 s | 0.37 | 72 | 1.22 |
| Cq C PI+LPF, quietest at 1 Hz | 0.266 | 25 %, 9 s | 0.32 | 56 | 1.58 |
| Cf C PI+LPF, firmest hold | 0.239 | 24 %, 8 s | 0.31 | 58 | 1.62 |
| Bq B PI+lag, quietest at 1 Hz | 0.235 | 26 %, 8 s | 0.32 | 61 | 1.49 |
| Bb B PI+lag, lowest broadband tilt noise | 0.250 | 16 %, 15 s | 0.33 | 70 | 1.38 |
| Bf B PI+lag, firmest hold | 0.167 | 32 %, 8 s | 0.28 | 65 | 1.80 |
| Dq D PI+lag+LPF, quietest at 1 Hz | 0.246 | 26 %, 8 s | 0.33 | 60 | 1.52 |
| Db D PI+lag+LPF, lowest broadband tilt noise | 0.223 | 34 %, 15 s | 0.33 | 81 | 1.55 |
| Df D PI+lag+LPF, firmest hold | 0.204 | 23 %, 7 s | 0.31 | 62 | 1.62 |
| B* B-family balanced (largest worst-case margin) | 0.193 | 14 %, 6 s | 0.30 | 62 | 1.59 |
| D* D-family balanced (largest worst-case margin) | 0.228 | 16 %, 7 s | 0.32 | 60 | 1.56 |

### 位置 PM と K（設計モデル）

`out/fig_pm_vs_K.png` に K = 0.2〜1.2 の PM を示す。現行 PI の最小値は K=0.2 で 22.1 度。N2（位置 Ti 10 s）は 33.0 度、B\* は 25.1 度。K=0.3 未満は基準範囲外だが、実測モデルでの現行の位置 PM は 39.0 度（表 2）で、**実機の速度ループ交差付近の実効 K は 0.3 より低い可能性が高い**。この意味で、実測モデルの位置 PM を持つ候補（N2: 50.7 度、A\*: 49.5 度、B\*: 55.1 度）は余裕が大きい。

### ローパスだけを足した場合（現行ゲイン）

`out/lpf_low_cutoff_scan.txt` より（カットオフ → 1 Hz 比 / 予測傾き RMS 0.1〜20 Hz / 実測 GM / 設計 K=1.0 の速度 PM）: なし → 1.00 / 1.67 度 / 12.8 dB / 54.5 度、2.0 Hz → 0.98 / 1.77 度 / 11.9 dB / 41.7 度、1.0 Hz → 0.73 / 1.70 度 / 12.4 dB / 32.0 度、0.8 Hz → 0.62 / 1.64 度 / 12.8 dB / 28.2 度、0.5 Hz → 0.41 / 1.45 度 / 13.9 dB / 19.9 度。1 Hz の増幅は下がっても、広帯域の傾き RMS はほとんど減らず、K が大きい（モーターの効きが改善した）場合の速度ループ余裕が急に減る。

### 3 基準を満たす候補と、それだけでは分からないこと

| 区分 | 候補 | 備考 |
|------|------|------|
| 3 基準を全て満たす | N8, N9（現行ゲイン + ローパス 0.8, 0.5 Hz）、A\*、Cq, Cf、Bq, Bb, Bf、Dq, Db, Df、B\*、D\* | 第 2 水準 (d)〜(h) も満たすのは系統 B/C/D の探索候補（Cq, Cf, Bq, Bb, Bf, Dq, Db, Df, B\*, D\*）。A\* は (h) を満たさず（保持 約 1.5 倍の緩み）、N8, N9 は設計 K=1.0 の速度 PM が 28, 20 度で (d) を満たさない |
| (a)(b) は満たすが (c) を満たさない | N2, N4, N5, N7 | 1 Hz の増幅を減らせない |
| (b)(c) は満たすが (a) を満たさない | N3, N6 | 位置ゲイン・積分時間も同時に下げれば A\* のように満たせる |
| 満たさない | N0（現行）, N1（旧ゲイン） | N1 は不安定 |

3 基準は 1 Hz の 1 点のノイズ増幅しか見ない。表 2・3 を見ると、保持（外乱での最大変位）と広帯域のノイズ（0.7〜2 Hz の傾き RMS）の間にはトレードオフがある。

| 候補 | 0.7〜2 Hz の予測傾き RMS（現行 0.93 度） | 外乱での最大変位, K=0.3（現行 0.210 m）/ K=1.0（現行 0.051 m） |
|------|-----|-----|
| A\*（位置 0.35/20、速度 2.0/1.5） | 0.60 度（−35 %） | 0.314 / 0.079 m（約 1.5 倍に緩む） |
| B\*（位置 0.5/20、速度 1.5/3.0、β=3、f_z=0.6 Hz） | 0.56 度（−40 %） | 0.207 / 0.056 m（0.99〜1.09 倍） |
| Bb（位置 0.4/20、速度 2.0/1.5、β=1.25、f_z=0.375 Hz） | 0.63 度（−32 %） | 0.252 / 0.063 m（1.2 倍） |
| N8（ローパス 0.8 Hz） | 0.70 度（−25 %） | 0.224 / 0.058 m（1.06〜1.14 倍） |

## 6. 推奨

### 次回飛行で試す候補

| 順 | 候補 | 設定 | 予測される効果 | 狙い |
|----|------|------|----------------|------|
| 0（常に推奨） | N2 | `param set position.pos.ti 10`（または 20） | K=0.3 の位置 PM 43.6 → 54.8 度、位置ステップの行き過ぎ量 37 → 20 %（K=0.3）、保持はほぼ不変（外乱での最大変位 +2 %）。速度ループ内の積分が定常外乱を打ち消すので、位置の積分はほぼ不要 | PM 基準 (a) の充足。他の候補にも併用 |
| 1 | A\* | `param set position.pos.kp 0.35`、`position.pos.ti 20`、`position.vel.kp 2.0`、`position.vel.ti 1.5` | 3 基準を全て満たす（位置 PM 48.9/68.7/78.3/79.9 度、GM 16.2 dB、1 Hz 比 0.62）。0.7〜2 Hz の傾き RMS 約 −35 %、広帯域も約 −30 %。代償として保持は約 1.5 倍緩む（K=0.3 で外乱最大変位 0.314 m） | ファームウェア変更なしで、位置の揺れ（傾き指令の 0.7〜2 Hz 成分）の減少と保持の緩みを実機で確認する |
| 2 | B\* | 速度 PI（Kp 1.5、Ti 3 s）の出力に \(3\,(1+s/(2\pi\cdot0.6))/(1+s/(2\pi\cdot0.2))\)（低域ゲイン 3 倍、零点 0.6 Hz、極 0.2 Hz。Tustin 離散化）を掛け、位置は Kp 0.5・Ti 20 s | 3 基準を全て満たす（位置 PM 52.5/67.6/77.9/80.4 度、GM 17.2 dB、1 Hz 比 0.54）。0.7〜2 Hz の傾き RMS 約 −40 %、保持は現行並み（0.99〜1.09 倍）。実測モデルの位置 PM 55.1 度。弱点: 設計 K=1.0 の速度ループ PM が 31.3 度と小さい（実機の実効 K が 1 近くまで改善した場合） | A\* の緩みが許容できない場合。新規コード（速度 PI 出力に 1 次の進み遅れ 1 段）が必要で、積分のアンチワインドアップとの相互作用は未検証（SILS で要確認） |
| 2'（穏健版） | Bb | 位置 0.4/20、速度 2.0/1.5、\(\beta=1.25\)、零点 0.375 Hz（極 0.3 Hz） | 1 Hz 比 0.65（基準ぎりぎり）、0.7〜2 Hz 約 −32 %、保持 1.2 倍。設計 K=1.0 の速度 PM 47.7 度と B\* より余裕 | B\* の K=1.0 時の PM が気になる場合 |

### 推奨しないもの

| 候補 | 理由 |
|------|------|
| 速度帰還に 2〜3 Hz のローパス（N4, N5） | 1 Hz の増幅が減らない（比 0.98〜1.02）。GM が 11.9 dB に低下し、K=1.0 の速度 PM が 54.5 → 41.7〜44.0 度に低下する |
| 速度 Kp だけを 2.0 に下げる（N3） | 位置ループ PM が K=0.3 で 22.1 度になり、位置ステップの行き過ぎ量が 58 %、突風後の復帰が約 36 s に延びる。位置ゲイン・Ti を同時に変える（A\*）必要がある |
| 旧ゲイン（N1） | K ≤ 1.0 で不安定 |
| ローパス 0.5〜0.8 Hz のみ（N8, N9） | 1 Hz 基準は満たすが、広帯域の傾き RMS はほぼ減らず（N8: −2 %）、K が大きい場合の速度 PM が 20〜28 度に落ちる |

## 7. 限界と未確認事項

| 項目 | 内容 |
|------|------|
| 同定の周波数範囲 | スティックスイープのパワーは約 0.1〜1.5 Hz。それより高い帯域（2 Hz 以上）の実測モデルは外挿（遅れ \(L\) の継続）。速度ループの GM の周波数（1.3〜1.6 Hz）は同定範囲の端で、GM の絶対値は ±数 dB の不確かさがある（未確認） |
| 人間が閉ループにいる | スイープは手動操縦で、パイロットが視覚で位置・速度をフィードバックしている。低域の H1 推定（特に 0.1 Hz）に偏りが入りうる。指令 `angle_ref` →速度の直接推定（コヒーレンス 0.79〜0.93）を使ったが、偏りの大きさは未確認 |
| 姿勢ループの時期 | スイープは `att.ti` = 4 の時期（2026-06-22 18:48 より前）。現行は `att.ti` = 2 で、低域の傾き追従が改善している可能性がある（未確認）。この場合、実機の低域ゲインは本モデルより大きい |
| モデルの機体差・日差 | 5 本の ALT_HOLD スイープ（同日・同機）のみ。ロール・ピッチの高域ゲインは 0.67 / 1.19 と食い違う（当てはめ区間が短い）。最悪 GM は 4 種のモデルで評価（表 2 の最後の列） |
| ノイズモデル | 上限（実際の運動もノイズに数える）。2026-07 のログのほうが 06-22 より速度推定が荒い（0.3〜2 Hz で 2 倍程度）。ノイズは時間不変・ガウスと仮定 |
| 抗力 | \(k_d\) は 0〜0.9 1/s の範囲としか言えない（2 方法が不一致）。ループ解析の主モデルには含めていない（`out/drag_sensitivity.csv` で感度確認） |
| 時間領域シミュレーション | 傾きから加速度への写像は線形（sin 非線形・推力の 1/cosθ・抗力・姿勢トリム・ESKF とフローの結合・フロー品質依存・スティック再配置）は無視。設計モデルは K 一定（実測では周波数依存）。実測モデルは 4 パラメータの当てはめで ESKF の応答そのものではない |
| 追加条件 (d)〜(h) | 依頼の基準ではなく本スタディで加えたもの。閾値（速度 PM 30 度、保持 1.25 倍など）は設計判断で、変えれば推奨も変わる |
| 実装 | ラグ補償器の離散実装と条件付き積分（アンチワインドアップ）の相互作用は、時間シミュレーションでは直前の最終出力で積分停止を判定する簡易版。SILS・実機での検証は未実施 |
| ソースの行番号 | 作業ツリーの HEAD（20e9ed8e）時点。スタディ中に HEAD が進んだ（解析に使った制御器の構造・既定値は変化なし） |

## 8. 再現手順とファイル

作業ディレクトリは `analysis/scripts/poshold_loopshape_20261029`。Python は `/Users/kouhei/.pyenv/versions/3.12.12/bin/python3`（numpy, scipy, matplotlib）。

```bash
cd analysis/scripts/poshold_loopshape_20261029
PY=/Users/kouhei/.pyenv/versions/3.12.12/bin/python3
$PY ident.py          # Step 1: 同定 → out/ident_*.csv, out/measured_model.json, fig_ident_*.png（約 1 分）
$PY run_analysis.py   # Step 2: ノイズ・探索・候補評価・時間領域・図（約 1.5 分、並列 31 プロセス）
```

| ファイル | 内容 |
|----------|------|
| `ls_common.py`, `ident_core.py`, `ident.py` | ログ読み込み、50 Hz 揃え、Welch H1、モデル当てはめ |
| `loopshape.py` | ループ伝達関数、PM・GM・S の計算、閉ループ安定判定 |
| `hover_core.py`, `noise_psd.py` | ホバーログの速度スペクトル、Kp の逆算、ノイズ上限の推定 |
| `search.py`, `analysis_lib.py`, `run_analysis.py`, `timesim.py` | 探索、評価指標、候補表、400 Hz シミュレーション |
| `out/candidates_table.csv` | 全候補の全指標（表 1〜4 の元） |
| `out/search_passers.csv` | 探索で第 2 水準まで通った 352 件と、系統 A・C の (a)(b)(c) 通過候補 |
| `out/ident_freqresp.csv`, `out/ident_summary.csv`, `out/measured_model.json` | 同定結果（ロール・ピッチ・プール） |
| `out/noise_psd.csv`, `out/drag_sensitivity.csv`, `out/lpf_low_cutoff_scan.txt`, `out/summary.json` | ノイズ、抗力感度、ローパス走査、探索の件数 |
| `out/fig_*.png` | 同定、実測の速度ループ（ボード線図・\|S\|・ノイズ→傾き）、位置ループ、PM vs K、時間応答（K=0.3, 1.0, 実測）、ノイズ PSD |

---

<a id="english"></a>

# POS_HOLD loop-shaping study (2026-10-29)

Status: analysis complete (firmware not modified, nothing committed) / created 2026-10-29

## 1. Overview

### About this study

The ~1 Hz "wobble" in POS_HOLD (velocity-estimate noise amplified by the velocity loop into the tilt command; see `firmware/vehicle/docs/poshold_wobble_velocity_noise.md`) was attacked by designing and comparing controllers on a model identified from flight logs, with the requirement that position holding is not loosened.

### What was done

| Step | Content |
|------|---------|
| 0 | Exact controller structure from the firmware source (section 2 in the Japanese part has file:line). |
| 1 | Frequency responses angle_ref -> tilt -> horizontal acceleration from five manual ALT_HOLD stick sweeps (Welch H1, coherence >= 0.5), plus a 4-parameter fit used for loop analysis. |
| 2 | Grid search of 51156 controllers against three acceptance criteria, velocity-noise spectrum from six hover logs, 400 Hz discrete simulation including firmware clamps. |

### Findings

| # | Finding |
|---|---------|
| 1 | The current PI (position 0.4/5 s, velocity 3.0/2 s) has a position-loop PM of 43.6 deg at K=0.3 (< 45 deg), and a 1 Hz velocity-noise -> tilt gain of 22.18 deg/(m/s). |
| 2 | The old gains (position 1.0/5, velocity 0.8/2) are closed-loop unstable for K <= 1.0, as observed on the aircraft. |
| 3 | Position Ti = 10 s alone raises the K=0.3 position PM to 54.8 deg at no cost in hold (peak excursion +2 %), but does not reduce the 1 Hz amplification. |
| 4 | A first-order low-pass on the velocity feedback at 2-3 Hz does not reduce the 1 Hz amplification (ratio 0.98-1.02) and lowers the gain margin (12.8 -> 11.9 dB). Cut-offs <= 0.8 Hz meet the criteria but drop the design-model K=1.0 velocity-loop PM to 28 deg (0.8 Hz) / 20 deg (0.5 Hz). |
| 5 | Many candidates meet the three criteria, but the criteria alone do not guarantee a firm hold: the gain-only candidate A* loosens the hold (peak excursion) by about 1.5x. |
| 6 | One lag section (low-frequency gain boost, lower high-frequency gain) on the velocity-PI output (B*) cuts the predicted 0.7-2 Hz tilt-command RMS by about 40 % while keeping the hold at the current level (0.99-1.09x). It needs a firmware change. |
| 7 | Next flight: A* by parameters only (`position.pos.kp 0.35`, `position.pos.ti 20`, `position.vel.kp 2.0`, `position.vel.ti 1.5`); if the looser hold is unacceptable, implement and fly B*. |

## 2. Current controller structure (Step 0)

Per NED axis (N, E): position PI -> velocity setpoint (clamp +-1.0 m/s) -> velocity PI on the ESKF velocity (no filter) -> acceleration command (clamp +-g*0.1745 = +-1.711 m/s^2) -> yaw rotation -> tilt = -a_x/g (pitch), +a_y/g (roll), clamp +-0.1745 rad -> attitude trim added -> attitude loop. PID: $C(s)=K_p(1+1/(T_i s))$, no derivative term (td = 0), trapezoidal integral, conditional-integration anti-windup, output clamp (`components/sf_controller_pid/include/pid.hpp:96-172`). No feed-forward. Control rate 400 Hz (`tasks/control_task.cpp:405`, `main/config.hpp:131`). Current gains position 0.4/5.0, velocity 3.0/2.0 (`components/sf_core/params.cpp:583-586`, registry :923-926, load `pid_controller.cpp:157-160`). Cascade `pid_controller.cpp:1603-1637`, limits `pid_controller.cpp:180-183`, `include/pid_controller.hpp:258,367`. Old gains (position 1.0/5.0, velocity 0.8/2.0): `git show 38dc38d8^:firmware/vehicle_new/components/sf_core/params.cpp` lines 306-309 (2026-06-22 16:51 changed to 0.3 / 2.0; 17:37 to 0.4 / 3.0).

Gains recovered from the data (principle: do not trust source/notes): the velocity-loop Kp implied by `angle_ref` vs velocity in the 0.7-4 Hz band is 0.71/0.87 (20260622T161055, i.e. 0.8), 2.03/2.02 (165808, 2.0), 3.04/3.03 (173150, 3.0), 2.99/2.99, 3.01/2.95, 2.99/2.99 (the three 2026-07 logs, 3.0). `angle_ref` is in rad and the signs/g-division derived from the source are confirmed.

## 3. Measured model (Step 1)

Welch H1 (10.24 s Hann windows, 75 % overlap, 34 segments pooled over roll and pitch of five sweeps), bins 0.098 / 0.293 / 0.488 / 0.977 / 1.953 Hz (magnitude, phase, coherence c):

| quantity | 0.098 Hz | 0.293 Hz | 0.488 Hz | 0.977 Hz | 1.953 Hz |
|----------|----------|----------|----------|----------|----------|
| alpha (angle_ref -> ESKF tilt) | 0.55, 9 deg, c0.06 | 0.49, 0, c0.32 | 0.55, 6, c0.39 | 0.86, -34, c0.92 | 0.77, -99, c0.17 |
| gamma, accelerometer (gyro attitude) | 0.01, c0.01 | 0.12, c0.16 | 0.21, c0.20 | 0.83, 7 deg, c0.83 | 0.42, c0.36 |
| gamma, accelerometer (ESKF attitude) | 0.19, c0.23 | 0.28, c0.08 | 0.47, c0.17 | 0.97, 9 deg, c0.87 | 0.59, c0.56 |
| gamma, d/dt(ESKF velocity)/g | 0.02, c0.05 | 0.29, c0.35 | 0.36, c0.35 | 0.82, -10 deg, c0.86 | 0.21, c0.06 |
| **P_a/g from angle_ref -> velocity (main)** | **0.18, 12 deg, c0.79** | **0.40, 12, c0.93** | **0.44, 6, c0.65** | **0.75, -43, c0.87** | 0.33, -81, c0.04 |
| P_a/g from angle_ref -> accelerometer | 0.29, 3 deg, c0.39 | 0.49, 13, c0.76 | 0.58, 18, c0.73 | 0.95, -27, c0.97 | 0.74, -107, c0.36 |

Horizontal acceleration: the accelerometer route is nearly tautological (thrust acts along body z, so the horizontal acceleration is essentially the tilt estimate itself, gamma ~ 1) and with a gyro-integrated attitude it drifts at low frequency (coherence 0.01-0.2 below 0.5 Hz). Differentiating the ESKF velocity is what the controller actually sees (flow scale error and estimator lag included), so it is the main model. The product alpha*gamma is biased low where the coherences are low (0.3 Hz: product 0.14 vs direct 0.40); the direct `angle_ref` -> velocity estimate (noise-free input) is used. Stick power lies in 0.1-1.5 Hz; above 1.5 Hz the responses are not reliable.

Drag model $a=g\theta-k_d v$: fitting $V/\theta=g/(s+k_d)$ to the ESKF velocity gives k_d ~ 0 (pooled; pitch 0.41; with free gain c: 0.0-0.27 and c = 0.58-0.73), while regressing the accelerometer body-frame specific force on body-frame velocity gives 0.87 1/s (x 0.99, y 0.76). The two disagree: k_d is only bounded to 0-0.9 1/s. The low-frequency velocity phase (-78 deg, almost an integrator) argues against a large k_d, so drag is not in the main loop model (sensitivity: `out/drag_sensitivity.csv`).

Smooth parametric fit used for the loop analysis (coherence >= 0.5, 14 bins, 0.098-1.37 Hz; weighted complex-log least squares; extrapolated above):

$$\frac{P_a(s)}{g}=K_0\,e^{-Ls}\,\frac{1+s/\omega_z}{1+s/\omega_p}$$

pooled velocity-based: K0 = 0.228, L = 0.182 s, f_z = 0.190 Hz, f_p = 0.683 Hz (high-frequency gain 0.82; residual 0.21 in ln|H|, 7.0 deg). Roll: 0.203 / 0.186 / 0.154 / 0.506; pitch: 0.249 / 0.202 / 0.229 / 1.093; accelerometer-based pooled (reference): 0.321 / 0.159 / 0.255 / 0.993. The effective K near the velocity-loop crossover (~0.15 Hz) is only about 0.2-0.3, at or below the lower end of the design range K = 0.3-1.0.

## 4. Loop analysis setup (Step 2)

Plant from acceleration command to velocity: $M(s)/s$ with $M=Ke^{-Ls}$ (design, L = 0.15 s) or the fit above. $L_v=C_vFM/s$, $S_v=1/(1+L_v)$, position loop broken at the position-controller output with the velocity loop closed. Criteria: (a) position PM >= 45 deg for K = 0.3, 0.4, 0.7, 1.0 (design model); (b) velocity-loop upper GM >= 8 dB (measured model); (c) 1 Hz noise -> tilt <= 2/3 of the current. Added by this study: (d) velocity-loop PM >= 30 deg on the design model, >= 45 deg on the measured model; (e) exact closed-loop stability for K = 0.2-1.2; (f) GM >= 8 dB for all four measured models; (g) predicted broadband tilt RMS <= current; (h) peak excursion for a 0.17 m/s^2 step disturbance <= 1.25x the current at K = 0.3 and 1.0 (restricting to <= 1.0x still leaves 12 candidates, the firmest at 0.94x, all with a design K=1.0 velocity-loop PM of only 31-34 deg). Search stages: 51156 -> 16673 (a,b,c) -> 9017 (d,f,g) -> 352 (e,h).

Noise: velocity PSD of the four hover logs flown with Kp = 3.0; $\Phi_n=\Phi_{v}/|S_{current}|^2$ for f >= 0.5 Hz, flat below (real hover motion cannot be separated from noise, so this is an upper bound). Families: A = PI only; B = PI + lag $\beta(1+s/\omega_z)/(1+s\beta/\omega_z)$ (DC gain beta, HF gain 1, zero f_z = beta f_p); C = PI + feedback low-pass; D = lag + low-pass.

## 5. Results

| name | (a) pos PM K=0.3/0.4/0.7/1.0 [deg] | (b) meas. vel-loop GM [dB] | (c) 1 Hz noise->tilt [deg/(m/s)] (ratio) | a/b/c | predicted tilt RMS 0.7-2 Hz / 0.1-20 Hz [deg] | hold: peak excursion, 0.17 m/s^2 step, K=0.3/1.0 [m] |
|---|---|---|---|---|---|---|
| N0 current PI | 43.6 / 53.2 / 60.9 / 62.8 | 12.8 | 22.18 (1.00) | ×/○/× | 0.93 / 1.67 | 0.210 / 0.051 |
| N1 old gains | -33.7 / -24.3 / -4.5 / 9.1 | 24.2 | 5.00 (0.23) | ×/○/○ | 0.22 / 0.45 | 1.864 / 0.162 |
| N2 pos Ti 10 s | 54.8 / 64.3 / 71.8 / 73.6 | 12.8 | 22.18 (1.00) | ○/○/× | 0.93 / 1.67 | 0.215 / 0.052 |
| N3 vel Kp 2.0 | 22.1 / 38.0 / 56.4 / 60.6 | 16.3 | 13.74 (0.62) | ×/○/○ | 0.59 / 1.14 | 0.328 / 0.083 |
| N4 LPF 2.5 Hz (current gains) | 45.2 / 55.4 / 63.0 / 64.7 | 11.9 | 22.58 (1.02) | ○/○/× | 0.98 / 1.76 | 0.213 / 0.050 |
| N5 LPF 2.0 Hz (current gains) | 45.6 / 56.0 / 63.5 / 65.2 | 11.9 | 21.79 (0.98) | ○/○/× | 0.96 / 1.77 | 0.214 / 0.050 |
| N6 vel Kp 2.0 + LPF 2.0 Hz | 22.2 / 39.5 / 59.1 / 63.2 | 15.4 | 12.90 (0.58) | ×/○/○ | 0.58 / 1.16 | 0.334 / 0.084 |
| N7 LPF 1.0 Hz (current gains) | 47.3 / 58.7 / 66.1 / 67.6 | 12.4 | 16.23 (0.73) | ○/○/× | 0.80 / 1.70 | 0.220 / 0.055 |
| N8 LPF 0.8 Hz (current gains) | 47.9 / 60.1 / 67.4 / 68.8 | 12.8 | 13.81 (0.62) | ○/○/○ | 0.70 / 1.64 | 0.224 / 0.058 |
| N9 LPF 0.5 Hz (current gains) | 47.8 / 64.3 / 71.5 / 72.6 | 13.9 | 9.12 (0.41) | ○/○/○ | 0.48 / 1.45 | 0.237 / 0.068 |
| A* gain-only, stiffest level-1 passer | 48.9 / 68.7 / 78.3 / 79.9 | 16.2 | 13.85 (0.62) | ○/○/○ | 0.60 / 1.17 | 0.314 / 0.079 |
| Cq C PI+LPF, quietest at 1 Hz | 48.2 / 59.3 / 73.0 / 77.4 | 13.1 | 13.79 (0.62) | ○/○/○ | 0.70 / 1.55 | 0.254 / 0.061 |
| Cf C PI+LPF, firmest hold | 47.3 / 60.1 / 74.6 / 78.6 | 13.0 | 13.79 (0.62) | ○/○/○ | 0.70 / 1.58 | 0.237 / 0.059 |
| Bq B PI+lag, quietest at 1 Hz | 46.9 / 57.9 / 69.6 / 73.0 | 17.6 | 11.27 (0.51) | ○/○/○ | 0.54 / 1.38 | 0.237 / 0.061 |
| Bb B PI+lag, lowest broadband tilt noise | 48.6 / 69.2 / 79.1 / 80.7 | 15.9 | 14.42 (0.65) | ○/○/○ | 0.63 / 1.30 | 0.252 / 0.063 |
| Bf B PI+lag, firmest hold | 47.8 / 56.5 / 63.9 / 65.9 | 15.9 | 14.49 (0.65) | ○/○/○ | 0.67 / 1.63 | 0.181 / 0.048 |
| Dq D PI+lag+LPF, quietest at 1 Hz | 46.9 / 58.3 / 70.8 / 74.5 | 14.9 | 13.21 (0.60) | ○/○/○ | 0.62 / 1.44 | 0.245 / 0.062 |
| Db D PI+lag+LPF, lowest broadband tilt noise | 53.9 / 62.1 / 64.0 / 64.2 | 14.8 | 13.99 (0.63) | ○/○/○ | 0.63 / 1.41 | 0.237 / 0.063 |
| Df D PI+lag+LPF, firmest hold | 47.1 / 62.0 / 73.8 / 76.6 | 14.4 | 14.51 (0.65) | ○/○/○ | 0.67 / 1.51 | 0.215 / 0.057 |
| B* B-family balanced (largest worst-case margin) | 52.5 / 67.6 / 77.9 / 80.4 | 17.2 | 12.05 (0.54) | ○/○/○ | 0.56 / 1.44 | 0.207 / 0.056 |
| D* D-family balanced (largest worst-case margin) | 50.0 / 63.7 / 77.2 / 80.7 | 14.9 | 13.22 (0.60) | ○/○/○ | 0.62 / 1.47 | 0.233 / 0.060 |

Names: N0 current; N1 old gains; N2 position Ti 10 s; N3 velocity Kp 2.0; N4/N5 LPF 2.5/2.0 Hz; N6 Kp 2.0 + LPF 2 Hz; N7-N9 LPF 1.0/0.8/0.5 Hz; A* best gain-only passer; Cq/Cf, Bq/Bb/Bf, Dq/Db/Df quietest at 1 Hz (q) / lowest broadband (b) / firmest hold (f) in families C, B, D; B*, D* balanced picks. All other metrics (velocity-loop PM/GM, |S| peak, band |S| > 1, time responses with the design and measured plants) are in `out/candidates_table.csv` and the Japanese tables above.

## 6. Recommendation

| order | candidate | setting | expectation |
|-------|-----------|---------|-------------|
| 0 | N2 | `position.pos.ti 10` (or 20) | K=0.3 position PM 43.6 -> 54.8 deg, step overshoot 37 -> 20 %, hold unchanged (+2 %). |
| 1 | A* | `position.pos.kp 0.35`, `position.pos.ti 20`, `position.vel.kp 2.0`, `position.vel.ti 1.5` | Meets all three criteria; 0.7-2 Hz tilt RMS about -35 %; hold about 1.5x looser. No firmware change. |
| 2 | B* | velocity PI Kp 1.5 / Ti 3 s followed by $3(1+s/(2\pi 0.6))/(1+s/(2\pi 0.2))$, position 0.5 / 20 s | Meets all three criteria (PM 52.5/67.6/77.9/80.4 deg, GM 17.2 dB, 1 Hz ratio 0.54); 0.7-2 Hz tilt RMS about -40 %; hold 0.99-1.09x. Weak point: design K=1.0 velocity-loop PM 31.3 deg. Needs new code and an anti-windup check in SILS. |
| 2' | Bb | position 0.4 / 20, velocity 2.0 / 1.5, beta 1.25, zero 0.375 Hz | Milder: ratio 0.65, 0.7-2 Hz about -32 %, hold 1.2x, design K=1.0 velocity PM 47.7 deg. |

Not recommended: LPF at 2-3 Hz (no 1 Hz benefit, less GM); velocity Kp 2.0 alone (position PM 22.1 deg at K=0.3); old gains (unstable); LPF <= 0.8 Hz alone (little broadband benefit, K=1.0 velocity PM 20-28 deg).

## 7. Limitations

Identification only covers about 0.1-1.5 Hz and is extrapolated above (the GM frequency, 1.3-1.6 Hz, sits at the edge); the sweeps were flown by hand (the pilot closes a loop at low frequency, bias unquantified) and at `att.ti` = 4 whereas the current value is 2 (low-frequency tilt tracking may now be better; unverified); a single flight day and aircraft; the noise model is an upper bound and the 2026-07 logs are rougher than the 2026-06-22 logs; k_d is only bounded to 0-0.9 1/s; the time simulation is linear (no sin non-linearity, drag, trim, ESKF-flow coupling); criteria (d)-(h) and their thresholds are design decisions of this study, not part of the request; the lag-section implementation and its anti-windup interaction are not verified in SILS or on the aircraft; firmware line numbers refer to HEAD 20e9ed8e.

## 8. Reproduction

```bash
cd analysis/scripts/poshold_loopshape_20261029
PY=/Users/kouhei/.pyenv/versions/3.12.12/bin/python3
$PY ident.py          # Step 1 (about 1 min)
$PY run_analysis.py   # Step 2 (about 1.5 min, 31 worker processes)
```

Outputs are in `out/` (CSV tables, PNG figures, `measured_model.json`, `summary.json`).
