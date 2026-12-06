# 第 2 週 周波数応答による同定

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

制御工学実験「小型クアッドコプタの角速度制御系の同定と設計」の第 2 週の学生用テキストである。記号は [`README.md`](README.md) の「記号とモデル」に従う。第 1 週のテキスト [`lab1_safety_flight_model.md`](lab1_safety_flight_model.md) の理論を前提とする。

## 1. 目的

1. ホバリング中の機体のロール軸にチャープ加振を加え、飛行ログから周波数応答を求める。
2. `sf sysid rate-fit` で $b, T, L$ を同定し、3 回の測定のばらつきから結果の信頼性を評価する。
3. 同定値を第 1 週の諸元値と比較し、差の物理的な原因（動作点、電池電圧）を考察する。
4. 実測のボード線図と当てはめた曲線を読み取る。

## 2. 予習課題

| 問 | 内容 |
|----|------|
| 予習 1 | 諸元のプラント（$b=8.70\times10^{4}$、$T=0.020$ s、$L=0.005$ s）について、周波数 1 Hz, 5 Hz, 25 Hz（角周波数は $2\pi f$）での $\|G(j\omega)\|$ [dB] と $\angle G(j\omega)$ [deg] を計算せよ。 |
| 予習 2 | $G(s)$ のゲイン線図の傾きは、$\omega\ll 1/T$ と $\omega\gg 1/T$ の領域でそれぞれ何 dB/dec か。折れ点の角周波数は。 |
| 予習 3 | 加振振幅 25 deg/s は何 rad/s か。1 Hz で振幅 25 deg/s の角速度に対応するロール角の振幅は何度か。 |
| 予習 4 | 本テキストの「理論」を読み、コヒーレンスが 1 に近いときと 0 に近いときの意味を自分の言葉で書け。 |
| 予習 5 | 第 1 週の SILS の記録表 4 と、考察課題 6 の答えを持参せよ。 |

## 3. 理論

### 周波数応答による同定

プラントの入力 $u$（トルク指令）に、周波数を掃引した信号を加え、出力 $\omega$（ロール角速度）との関係から周波数応答 $G(j\omega)$ を測る。

本実験では、ホバリング中の機体の、ロール軸の角速度目標値 $r$ に励振信号を加算する。励振は、機体のファームウェアが出す。励振信号は次の 2 種類である（`sf sysid rate-excite` の `--waveform`）。

| 波形 | 内容 | 用途 |
|------|------|------|
| チャープ | 周波数を 1 Hz から 25 Hz まで対数的に掃引する正弦波（帯域はファームウェアで固定） | 周波数応答の同定（第 2 週） |
| ダブレット | 半周期 0.3 s で正負を交互に切り替える矩形波（半周期はファームウェアで固定） | 時間応答の検証（第 3 週） |

加振の上限は、振幅 85.9 deg/s、継続時間 10 s である。本実験の本測定は、振幅 25 deg/s、継続時間 10 s とする。

### 入力 u の復元と経験的伝達関数

制御器は閉ループの中にあるため、$u$ は目標値 $r$ から直接は分からない。`sf sysid rate-fit` は、400 Hz で記録された 4 つのモータの duty から、ファームウェアのミキサ（総推力と 3 軸のトルクを 4 つのモータへ配分する計算）を逆算して $u$ を復元する。この方法では、飛行中のゲインが未知でも変更されていても、$u$ を求められる。

ログの入力 $u$ と出力 $\omega$ から、経験的伝達関数（ETFE: データから直接求めた周波数応答）を次のように計算する。ログを窓（部分区間）に分けて各窓でフーリエ変換し、窓にわたって平均した相互スペクトルとパワースペクトルから、

$$\hat G(j\omega)=\frac{S_{u\omega}(j\omega)}{S_{uu}(\omega)}$$

を求める。ここで $S_{u\omega}$ は $u$ と $\omega$ の相互スペクトル、$S_{uu}$ は $u$ のパワースペクトルである。同時に、コヒーレンス（出力のうち入力で説明できる割合を周波数ごとに表す 0 から 1 の値）を計算する。

$$\gamma^2(\omega)=\frac{|S_{u\omega}|^2}{S_{uu}\,S_{\omega\omega}}$$

$\gamma^2$ が 1 に近い周波数では、出力が入力でほぼ説明できる。0 に近い周波数では、雑音や外乱の寄与が大きく、$\hat G$ の信頼性は低い。

### パラメトリックな当てはめ

$\hat G(j\omega)$ を、$f_{lo}$ から $f_{hi}$ の周波数範囲（本実験では 1〜25 Hz）で、

$$G(j\omega)=\frac{b\,e^{-j\omega L}}{j\omega\,(j\omega T+1)}$$

に当てはめて $b, T, L$ を求める。当てはめは、ゲインの対数と位相の誤差を、コヒーレンスの大きい周波数に重みを置いて最小化する（Nelder-Mead 法）。出力は $b$、慣性の逆数相当の $J_{eff}=1/b$、$T$ [ms]、$L$ [ms]、コヒーレンスの平均である。

### 信頼性の評価

コヒーレンスの平均が 0.6 を下回ると、`rate-fit` は警告を出す。しかし、コヒーレンスが大きくても値が信頼できるとは限らない。雑音や外乱がある条件では、コヒーレンスが 0.7 程度でも $T$ と $L$ の推定が大きく動くことがある。そこで、3 回の独立な測定のばらつき（標準偏差と変動係数）を、信頼性の根拠にする。変動係数は、標準偏差を平均で割ったものである。

### 動作点の影響

第 1 週の理論のとおり、$b$ と $T$ はホバリングの動作点（モータの回転数と電池電圧）で変わる。同定した $b$ は、ファームウェアが出すトルク指令 $u$ から角加速度までの実際のゲインであり、$b=c/I_{xx}$ である。このため、毎回満充電の電池で同じ条件にそろえ、離陸前後の電池電圧を記録する。

## 4. 使用機材

| 機材 | 備考 |
|------|------|
| 機体、送信機、PC | 第 1 週と同じ。送信機は機体とペアリング済みで、電源を入れて持つ |
| 電池（満充電） | 本測定 3 回それぞれに、満充電のものを使う（3 本以上、または充電して使う） |
| `telnet` が使える端末 | 機体の CLI に接続する。USB ケーブルで `sf monitor` を使ってもよいが、飛行中は USB ケーブルを付けない |
| 端末 3 つ | 端末 1: ログ取得、端末 2: 加振の実行、端末 3: 緊急停止の待機。各端末で開発環境を有効にする（手順 0） |

## 5. 安全上の注意

第 1 週の安全上の注意をすべて守る。さらに次に注意する。

| 項目 | 内容 |
|------|------|
| 自動離陸 | 本実験の離陸と着陸は `sf sysid rate-excite` が行う。離陸高度は約 0.5 m である |
| 送信機 | 電源を入れ、高度モードを `-Pos HOLD-` にし（手順 0）、スティックは中立のまま持つ。加振中にスティックを動かさない。DISARM の使い方は下の対応表による |
| 緊急停止 | 下の対応表に従う。端末 3 に `sf emergency` を入力して待機する |
| 機体の動き | 加振中、機体はロール軸に最大で数度揺れる。機体から 1 m 以上離れる |
| 電池 | 毎回満充電を使う。電池残量が 30% 以下では飛行しない |
| 設定の変更 | この実験では `param set` で値を変えない（読み出しの `param get` のみ）。`param reset` は WiFi 設定を含む全パラメータを既定に戻すので使わない |
| ログの取得 | ログは必ず全区間を `rate-fit` に渡す。チャープは 10 s。短く切り出すと同定値が大きく変わる |

### 異常時の対応表

機体の動きに応じて、操作を使い分ける。`sf emergency` は空中でも全モータを即座に止めるので、機体は落下する。軽い異常では、着陸させる操作を先に選ぶ。

| 状況 | 操作 | 機体の動作 |
|------|------|-----------|
| 軽い異常（機体が揺れる、高い音がする。ただし高さがほぼ保たれ、傾きが増え続けない）で、ホバリング中にコマンドの待機がないとき | 端末 2 で `sf land`、または送信機の DISARM を 1 回 | 約 0.3 m/s で自動着陸し、接地で止まる |
| 軽い異常が、加振の実行中（`rate-excite` が待機している間）に起きたとき | 送信機の DISARM を 1 回 | 自動着陸に入る。このとき `sf land` は、加振の待機が終わるまで後回しになるので使わない。着陸に入ると制御器が加振を止める実装であること（`firmware/vehicle/components/sf_controller_pid/pid_controller.cpp`）は読み取ったが、実機では未確認 |
| 傾きが増え続ける、高さが保てない、操縦できない | 端末 3 で `sf emergency`、または送信機の DISARM を続けて 2 回 | 全モータが即座に止まり、機体は落下する。待機していたコマンドは `error interrupted by emergency` を返す。床は柔らかいマットにしておく |
| 離陸の上昇中に異常 | 上の行に従う（`sf stop` は離陸の上昇中は機体が拒否する） | |

加振の待機中に `sf stop` を送ると、待機は打ち切られ（`error interrupted by stop`）、機体はその位置を保つ。ただし、加振の信号そのものが止まるかは未確認である。そのため、本実験では `sf stop` を使わない。

## 6. 実験手順

### 手順 0 端末の準備

端末（コマンドを入力する画面）を 3 つ開く。端末 1 はログの取得、端末 2 は加振や飛行の実行、端末 3 は緊急停止用である。取得と実行の間は端末 1 と 2 が占有されるので、緊急停止は端末 3 で行う。

各端末で、リポジトリのフォルダへ移動し、開発環境を有効にする。端末を新しく開くたびに実行する（`README.md` の「開発環境を有効化」）。

```bash
source setup_env.sh
```

Windows のコマンドプロンプトでは `setup_env.bat` を実行する。

端末 3 には、緊急停止のコマンドを入力しておく。Enter は押さない。

```bash
sf emergency
```

送信機は、第 1 週の手順 4 に従って電源を入れる。ただし、高度モードは `-Pos HOLD-` にする。左上の黄色いボタンを、`-Mnual ALT-` から 2 回押すと `-Pos HOLD-`（上から 5 番目の行）になる。API による自動離陸は POS HOLD で動く（`docs/guides/block_programming.md`）。加振中はスティックを動かさず、中立のまま持つ。

### 手順 1 CLI への接続と、現在のゲイン・電池電圧の記録

機体の CLI（コマンドを入力して機体の状態や設定を読み書きする画面）への接続と切断の手順を、ここで示す。以降の手順で「CLI 手順」と書いてあるときは、この手順 1 の 2、3、5（接続、電圧の読み取り、切断）を行う。ゲインも読むときは 4 を加える。

1. 第 1 週と同様に機体を起動し、PC を機体の WiFi に接続する。`mkdir -p logs` でログの保存先を作る。
2. 空いている端末（ログ取得の最中でない端末）で、機体の CLI に接続する。

```bash
telnet 192.168.10.1 23
```

3. 電池電圧を読む。

```text
status
```

正しい表示: `battery : … V, … mA` の行が、電池電圧 [V] と電流 [mA] を出す。電圧を記録表に書く。

4. 現在のゲインを読む（手順 1 の最初の 1 回だけでよい）。

```text
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

正しい表示: 3 つの `param get` が現在の値を出す。標準のファームウェアなら、順に $1.0\times10^{-3}$、0.7、0.002 である。表示形式は〔未確認: `param get` の出力の書式〕。値を記録表 1 に書く。

5. CLI を切断する。ログ取得と飛行の前に、必ず切断する。`Ctrl+]` を押して `telnet>` のプロンプトを出し、`quit` と入力する。

### 手順 2 加振の最小動作確認

本測定の前に、小さい振幅で一連の操作が動くことを確かめる。振幅 10 deg/s、継続時間 5 s で行う。

1. 端末 1 で、ログ取得を始める。

```bash
sf log wifi -d 35 -o logs/lab2_check
```

2. 端末 2 で、加振を実行する。

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 10 --dur 5 --takeoff --land
```

正しい表示: 次の流れで進む。`takeoff` の行（表示される高さの数値は実際の離陸高度 0.5 m と異なる場合がある）、`excitation: roll chirp ±10 deg/s for 5s ...`、`excitation done`、`landing ...`。機体は離陸して約 0.5 m でホバリングし、加振の間ロール軸にわずかに揺れ、着陸する。

3. 端末 1 の取得が終わったら、次で確認する。

```bash
sf log viz logs/lab2_check --mode attitude
```

正しい表示: 「Roll Rate」のパネルで、加振の 5 秒間、ロール角速度の実測が目標値に追従して振動している。動作確認なので、値は記録しない。

### 手順 3 本測定（3 回）

1 回の測定は次のとおりである。run 1 から run 3 まで、**毎回満充電の電池に交換して**繰り返す。以下は run 1 の例で、ファイル名の `run1` を run 番号に置き換える。

1. 電池を交換し、機体を起動する。CLI 手順（手順 1 の 2、3、5）で離陸前の電池電圧を読み、記録表 2 に書く。CLI は切断しておく。
2. 端末 1 でログ取得を始める。

```bash
sf log wifi -d 45 -o logs/lab2_roll_run1
```

3. 続けて端末 2 で、加振を実行する。

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 25 --dur 10 --takeoff --land
```

正しい表示: 手順 2 と同じ流れで、`excitation: roll chirp ±25 deg/s for 10s ...` と出る。加振が終わり、着陸するまで、端末 1 の取得時間（45 秒）に収まる。収まらないときは、取得を長く（`-d 60`）して測り直す。

4. 端末 1 の取得が終わるのを待ち、同定を実行する。

```bash
sf sysid rate-fit logs/lab2_roll_run1 --axis roll --f-lo 1 --f-hi 25 --plot-output logs/lab2_roll_run1_bode.png -o logs/lab2_roll_run1_fit.json
```

正しい表示:

```text
axis roll: input=400Hz motor duty (firmware/vehicle mixer inverted)
b=… 1/(kg m^2)  (J_eff=…)
T=… ms (motor lag)   L=… ms (dead time)   coherence=…
Bode + coherence figure: logs/lab2_roll_run1_bode.png
fit JSON: logs/lab2_roll_run1_fit.json
```

入力のモードは、最初の行のとおり、モータ duty を使う経路であること。`b`、`T`、`L`、`coherence` の値を記録表 2 の run 1 の行に書く。`coherence < 0.6` の警告が出たときは、記録表に警告の有無を書き、教員に相談する。

5. 着陸後の電池電圧を、記録表 2 に書く。`sf log viz logs/lab2_roll_run1` の「Battery Status」のパネルで、離陸前と着陸後の電圧を読み取る。着陸後は、CLI 手順（手順 1 の 2、3、5）で `status` の電圧を読み、グラフの値と比べてもよい。

6. 電池を交換し、run 2、run 3 を同様に行う。

### 手順 4 ボード線図の確認

`logs/lab2_roll_run1_bode.png` を開く。図には、ゲインと位相の実測（経験的伝達関数）と当てはめの曲線、およびコヒーレンスが描かれる。

正しい表示: 1〜25 Hz の範囲で、実測点が当てはめの曲線の近くにあり、コヒーレンスが大きい（1 に近い）。位相は低周波で約 $-90^\circ$ から始まり、周波数とともに下がる。

## 7. 記録表

### 記録表 1 現在のゲインと機体の記録

| 項目 | 記入 |
|------|------|
| 班の番号・氏名、日付、機体の識別子 | |
| `rate.roll.kp` | |
| `rate.roll.ti` | |
| `rate.roll.td` | |

### 記録表 2 本測定 3 回

| 項目 | run 1 | run 2 | run 3 |
|------|-------|-------|-------|
| ログのファイル名 | | | |
| 離陸前の電池電圧（CLI の `status`）[V] | | | |
| 離陸前の電池電圧（ログの Battery Status）[V] | | | |
| 着陸後の電池電圧（ログの Battery Status）[V] | | | |
| $b$ [1/(kg·m²)] | | | |
| $T$ [ms] | | | |
| $L$ [ms] | | | |
| コヒーレンス（平均） | | | |
| 警告（`coherence < 0.6`）の有無 | | | |

### 記録表 3 統計と諸元値との比較

| 項目 | $b$ | $T$ [ms] | $L$ [ms] |
|------|------|------|------|
| 平均 | | | |
| 標準偏差 | | | |
| 変動係数（標準偏差 ÷ 平均） | | | |
| 諸元値 | $8.70\times10^{4}$ | 20 | 5 |
| 平均 ÷ 諸元値 | | | |

## 8. 解析と考察の課題

1. 記録表 3 を完成させよ。平均と標準偏差、変動係数を求め、3 回のばらつきが大きい量はどれか述べよ。
2. 同定値と諸元値の比（$b$, $T$, $L$）をもとに、差の原因を考察せよ。理論の $b=c/I_{xx}$ と、動作点（ホバーの回転数）による $T$ の変化に基づくこと。
3. 実測と当てはめのボード線図から、ゲイン線図の傾き（-20 dB/dec と -40 dB/dec の領域）、折れ点の角周波数 $1/T$、位相の落ち込みの大きさを読み取れ。むだ時間 $L$ は、高周波の位相にどう現れるか。
4. コヒーレンスが小さい周波数があれば、その理由（励振の大きさ、雑音）を述べよ。コヒーレンスが大きいことは、同定値が正しいことの十分な根拠か。3 回のばらつきを見る意義とともに答えよ。
5. $b$ と電池電圧の関係を、run ごとの離陸前後の電圧と $b$ の値から考察せよ。電圧が低いほど $b$ は大きくなるか、小さくなるか。3 点だけで結論してよいか。
6. 当てはめの周波数範囲を 1〜25 Hz とした理由を述べよ。25 Hz より高い周波数の応答は、この測定から同定できるか。
7. 第 1 週の SILS の同定値（記録表 4）と、SILS の機体モデルの設定値（慣性モーメント、モータ時定数）を比べ、差の原因を、第 1 週の考察課題 6 の答えを踏まえて述べよ。実機の同定値との違いは何か。

## 9. 報告書に書くこと

第 3 週のあとにまとめて提出する報告書の、第 2 週の部分に次を書く。

| 項目 | 内容 |
|------|------|
| 実験条件 | 加振の波形・振幅・継続時間、電池、機体の識別子、ゲインの値 |
| 同定結果 | 記録表 2・3、ボード線図（`.png`）の貼り付け |
| 信頼性の評価 | 3 回のばらつき、コヒーレンスの扱い（課題 1, 4） |
| 諸元値との比較 | 課題 2 の考察 |
| 電池電圧との関係 | 課題 5 の考察 |
| SILS との比較 | 課題 7 の考察 |

---

<a id="english"></a>

## 1. Objectives

1. Apply a chirp excitation about the roll axis of the hovering vehicle, and obtain the frequency response from the flight log.
2. Identify $b, T, L$ with `sf sysid rate-fit`, and evaluate the reliability of the result from the scatter of three measurements.
3. Compare the identified values with the specification values of Week 1, and discuss the physical causes of the difference (operating point, battery voltage).
4. Read the measured Bode plot and the fitted curve.

## 2. Pre-lab Questions

| Question | Content |
|----------|---------|
| Pre-lab 1 | For the plant from the specifications ($b=8.70\times10^{4}$, $T=0.020$ s, $L=0.005$ s), calculate $\|G(j\omega)\|$ [dB] and $\angle G(j\omega)$ [deg] at the frequencies 1 Hz, 5 Hz and 25 Hz (the angular frequency is $2\pi f$). |
| Pre-lab 2 | What is the slope of the gain plot of $G(s)$, in dB/dec, in the regions $\omega\ll 1/T$ and $\omega\gg 1/T$? What is the angular frequency of the corner? |
| Pre-lab 3 | How many rad/s is the excitation amplitude of 25 deg/s? What is the amplitude, in degrees, of the roll angle that corresponds to an angular rate with an amplitude of 25 deg/s at 1 Hz? |
| Pre-lab 4 | Read "Theory" in this text, and write in your own words what it means when the coherence is close to 1 and when it is close to 0. |
| Pre-lab 5 | Bring record sheet 4 of the Week 1 SILS preparation and your answer to discussion question 6. |

## 3. Theory

### Identification by Frequency Response

We add a frequency-swept signal to the plant input $u$ (the torque command), and measure the frequency response $G(j\omega)$ from its relation to the output $\omega$ (the roll angular rate).

In this experiment, we add the excitation signal to the angular rate reference $r$ about the roll axis of the hovering vehicle. The vehicle firmware generates the excitation. There are two kinds of excitation signals (`--waveform` of `sf sysid rate-excite`).

| Waveform | Content | Use |
|----------|---------|-----|
| Chirp | A sine wave whose frequency is swept logarithmically from 1 Hz to 25 Hz (the band is fixed in the firmware) | Identification of the frequency response (Week 2) |
| Doublet | A square wave that switches between positive and negative with a half period of 0.3 s (the half period is fixed in the firmware) | Verification of the time response (Week 3) |

The upper limits of the excitation are an amplitude of 85.9 deg/s and a duration of 10 s. The main measurement in this experiment uses an amplitude of 25 deg/s and a duration of 10 s.

### Recovering the Input u and the Empirical Transfer Function

The controller is inside the closed loop, so $u$ cannot be known directly from the reference $r$. `sf sysid rate-fit` recovers $u$ by inverting the firmware mixer (the calculation that distributes the total thrust and the three-axis torque to the four motors) from the duties of the four motors recorded at 400 Hz. With this method, $u$ can be obtained even when the in-flight gains are unknown or have been changed.

From the logged input $u$ and output $\omega$, we calculate the ETFE (empirical transfer function estimate: a frequency response obtained directly from data) as follows. Divide the log into windows (partial intervals), apply the Fourier transform in each window, and use the cross spectrum and the power spectrum averaged over the windows to obtain

$$\hat G(j\omega)=\frac{S_{u\omega}(j\omega)}{S_{uu}(\omega)}$$

Here $S_{u\omega}$ is the cross spectrum of $u$ and $\omega$, and $S_{uu}$ is the power spectrum of $u$. At the same time, we calculate the coherence (a value from 0 to 1 that shows, for each frequency, the fraction of the output explained by the input).

$$\gamma^2(\omega)=\frac{|S_{u\omega}|^2}{S_{uu}\,S_{\omega\omega}}$$

At frequencies where $\gamma^2$ is close to 1, the output is almost explained by the input. At frequencies where it is close to 0, the contribution of noise and disturbance is large, and $\hat G$ is not reliable.

### Parametric Fitting

We fit $\hat G(j\omega)$ in the frequency range from $f_{lo}$ to $f_{hi}$ (1 to 25 Hz in this experiment) to

$$G(j\omega)=\frac{b\,e^{-j\omega L}}{j\omega\,(j\omega T+1)}$$

and obtain $b, T, L$. The fit minimizes the errors of the logarithm of the gain and of the phase, with more weight on the frequencies where the coherence is large (the Nelder-Mead method). The outputs are $b$, $J_{eff}=1/b$ (equivalent to the inverse of the inertia), $T$ [ms], $L$ [ms], and the mean coherence.

### Evaluating Reliability

When the mean coherence is below 0.6, `rate-fit` prints a warning. However, a large coherence does not always mean the values are reliable. Under noise and disturbance, the estimates of $T$ and $L$ can move a lot even when the coherence is about 0.7. So we use the scatter of three independent measurements (the standard deviation and the coefficient of variation) as the basis of reliability. The coefficient of variation is the standard deviation divided by the mean.

### Effect of the Operating Point

As in the theory of Week 1, $b$ and $T$ change with the hovering operating point (the motor rotation speed and the battery voltage). The identified $b$ is the actual gain from the torque command $u$ output by the firmware to the angular acceleration, and $b=c/I_{xx}$. For this reason, use a fully charged battery every time to keep the conditions the same, and record the battery voltage before takeoff and after landing.

## 4. Equipment

| Equipment | Notes |
|-----------|-------|
| Vehicle, controller, PC | Same as Week 1. The controller is paired with the vehicle, and you hold it turned on |
| Battery (fully charged) | Use a fully charged one for each of the three main measurements (3 or more, or charge them and reuse) |
| Terminal that can use `telnet` | Connects to the CLI of the vehicle. You may use `sf monitor` over a USB cable, but do not attach the USB cable during flight |
| 3 terminals | Terminal 1: log recording, terminal 2: running the excitation, terminal 3: waiting for the emergency stop. Activate the development environment in each terminal (Step 0) |

## 5. Safety Precautions

Follow all the safety precautions of Week 1. In addition, pay attention to the following.

| Item | Content |
|------|---------|
| Automatic takeoff | In this experiment, `sf sysid rate-excite` performs takeoff and landing. The takeoff altitude is about 0.5 m |
| Controller | Turn it on, set the altitude mode to `-Pos HOLD-` (Step 0), and hold it with the sticks at neutral. Do not move the sticks during excitation. For how to use DISARM, follow the table below |
| Emergency stop | Follow the table below. Type `sf emergency` in terminal 3 and wait |
| Vehicle motion | During excitation, the vehicle swings about the roll axis by up to a few degrees. Stay at least 1 m away from the vehicle |
| Battery | Use a fully charged one every time. Do not fly with 30% or less remaining |
| Changing settings | In this experiment, do not change values with `param set` (only `param get`, which reads). Do not use `param reset`, because it returns all parameters, including the WiFi settings, to the defaults |
| Log recording | Always pass the whole log to `rate-fit`. The chirp is 10 s. If you cut it shorter, the identified values change a lot |

### Response Table for Abnormal Situations

Use different operations according to the motion of the vehicle. `sf emergency` stops all motors immediately even in the air, so the vehicle falls. For a minor abnormality, choose the operation that lands the vehicle first.

| Situation | Operation | Vehicle behavior |
|-----------|-----------|------------------|
| Minor abnormality (the vehicle shakes or makes a high-pitched sound, but the altitude is almost kept and the tilt does not keep growing), while hovering with no command waiting | Type `sf land` in terminal 2, or press DISARM on the controller once | It lands automatically at about 0.3 m/s and stops on touchdown |
| A minor abnormality occurs while the excitation is running (while `rate-excite` is waiting) | Press DISARM on the controller once | It enters automatic landing. In this case, do not use `sf land`, because it is postponed until the excitation wait ends. We have read in the source that the controller stops the excitation when landing starts (`firmware/vehicle/components/sf_controller_pid/pid_controller.cpp`), but it has not been checked on the real vehicle |
| The tilt keeps growing, the altitude cannot be kept, or the vehicle cannot be controlled | Type `sf emergency` in terminal 3, or press DISARM on the controller twice in a row | All motors stop immediately and the vehicle falls. The command that was waiting returns `error interrupted by emergency`. Keep a soft mat on the floor |
| Abnormality while climbing at takeoff | Follow the row above (the vehicle rejects `sf stop` while climbing at takeoff) | |

If you send `sf stop` while the excitation is waiting, the wait is cut off (`error interrupted by stop`) and the vehicle holds that position. However, it has not been checked whether the excitation signal itself stops. So do not use `sf stop` in this experiment.

## 6. Procedure

### Step 0 Prepare the Terminals

Open three terminals (screens to type commands). Terminal 1 is for log recording, terminal 2 is for running the excitation and flight, and terminal 3 is for the emergency stop. Terminals 1 and 2 stay occupied during recording and running, so perform the emergency stop in terminal 3.

In each terminal, move to the repository folder and activate the development environment. Do this every time you open a new terminal ("Activate the development environment" in `README.md`).

```bash
source setup_env.sh
```

In the Windows Command Prompt, run `setup_env.bat`.

In terminal 3, type the emergency stop command in advance. Do not press Enter.

```bash
sf emergency
```

Turn on the controller following Step 4 of Week 1. However, set the altitude mode to `-Pos HOLD-`. Pressing the yellow button at the upper left twice from `-Mnual ALT-` gives `-Pos HOLD-` (the fifth line from the top). Automatic takeoff through the API works in POS HOLD (`docs/guides/block_programming.md`). Do not move the sticks during excitation, and hold them at neutral.

### Step 1 Connect to the CLI, and Record the Current Gains and Battery Voltage

This step shows how to connect to and disconnect from the vehicle CLI (the screen where you type commands to read and write the state and settings of the vehicle). In the later steps, "CLI procedure" means items 2, 3 and 5 of this Step 1 (connect, read the voltage, disconnect). When you also read the gains, add item 4.

1. Start the vehicle as in Week 1, and connect the PC to the WiFi of the vehicle. Create the log folder with `mkdir -p logs`.
2. In a free terminal (one that is not recording a log), connect to the vehicle CLI.

```bash
telnet 192.168.10.1 23
```

3. Read the battery voltage.

```text
status
```

Expected output: the line `battery : … V, … mA` shows the battery voltage [V] and current [mA]. Write the voltage in the record sheet.

4. Read the current gains (once, at the first time in Step 1 only).

```text
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

Expected output: the three `param get` commands print the current values. For the standard firmware, they are $1.0\times10^{-3}$, 0.7 and 0.002 in order. The display format is [Unverified: the format of the `param get` output]. Write the values in record sheet 1.

5. Disconnect from the CLI. Always disconnect before recording a log and flying. Press `Ctrl+]` to show the `telnet>` prompt, and type `quit`.

### Step 2 Minimal Check of the Excitation

Before the main measurement, check with a small amplitude that the whole sequence of operations works. Use an amplitude of 10 deg/s and a duration of 5 s.

1. In terminal 1, start recording the log.

```bash
sf log wifi -d 35 -o logs/lab2_check
```

2. In terminal 2, run the excitation.

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 10 --dur 5 --takeoff --land
```

Expected output: it proceeds in the following order. A `takeoff` line (the height value shown may differ from the actual takeoff altitude of 0.5 m), `excitation: roll chirp ±10 deg/s for 5s ...`, `excitation done`, `landing ...`. The vehicle takes off and hovers at about 0.5 m, swings slightly about the roll axis during the excitation, and lands.

3. When the recording in terminal 1 finishes, check it with the following.

```bash
sf log viz logs/lab2_check --mode attitude
```

Expected output: in the "Roll Rate" panel, the measured roll angular rate follows the reference and oscillates during the 5 seconds of excitation. This is a function check, so do not record the values.

### Step 3 Main Measurement (3 Runs)

One measurement goes as follows. Repeat it from run 1 to run 3, **replacing the battery with a fully charged one every time**. The following is the example of run 1. Replace `run1` in the file names with the run number.

1. Replace the battery and start the vehicle. With the CLI procedure (items 2, 3 and 5 of Step 1), read the battery voltage before takeoff, and write it in record sheet 2. Leave the CLI disconnected.
2. In terminal 1, start recording the log.

```bash
sf log wifi -d 45 -o logs/lab2_roll_run1
```

3. Then, in terminal 2, run the excitation.

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 25 --dur 10 --takeoff --land
```

Expected output: it proceeds in the same order as in Step 2, and `excitation: roll chirp ±25 deg/s for 10s ...` appears. The excitation, and the time until the vehicle lands, must fit within the recording time of terminal 1 (45 seconds). If it does not fit, make the recording longer (`-d 60`) and measure again.

4. Wait until the recording in terminal 1 finishes, and run the identification.

```bash
sf sysid rate-fit logs/lab2_roll_run1 --axis roll --f-lo 1 --f-hi 25 --plot-output logs/lab2_roll_run1_bode.png -o logs/lab2_roll_run1_fit.json
```

Expected output:

```text
axis roll: input=400Hz motor duty (firmware/vehicle mixer inverted)
b=… 1/(kg m^2)  (J_eff=…)
T=… ms (motor lag)   L=… ms (dead time)   coherence=…
Bode + coherence figure: logs/lab2_roll_run1_bode.png
fit JSON: logs/lab2_roll_run1_fit.json
```

As the first line shows, the input mode must be the path that uses the motor duty. Write the values of `b`, `T`, `L` and `coherence` in the run 1 column of record sheet 2. If the `coherence < 0.6` warning appears, write in the record sheet whether the warning appeared, and ask the instructor.

5. Write the battery voltage after landing in record sheet 2. Read the voltages before takeoff and after landing from the "Battery Status" panel of `sf log viz logs/lab2_roll_run1`. After landing, you may also read the voltage of `status` with the CLI procedure (items 2, 3 and 5 of Step 1), and compare it with the value in the graph.

6. Replace the battery, and do run 2 and run 3 in the same way.

### Step 4 Check the Bode Plot

Open `logs/lab2_roll_run1_bode.png`. The figure shows the measured gain and phase (the empirical transfer function), the fitted curve, and the coherence.

Expected output: in the range of 1 to 25 Hz, the measured points are near the fitted curve, and the coherence is large (close to 1). The phase starts at about $-90^\circ$ at low frequency and decreases as the frequency rises.

## 7. Record Sheets

### Record Sheet 1 Current Gains and Vehicle Record

| Item | Entry |
|------|-------|
| Group number and names, date, vehicle identifier | |
| `rate.roll.kp` | |
| `rate.roll.ti` | |
| `rate.roll.td` | |

### Record Sheet 2 Three Main Measurements

| Item | run 1 | run 2 | run 3 |
|------|-------|-------|-------|
| Log file name | | | |
| Battery voltage before takeoff (`status` in the CLI) [V] | | | |
| Battery voltage before takeoff (Battery Status in the log) [V] | | | |
| Battery voltage after landing (Battery Status in the log) [V] | | | |
| $b$ [1/(kg·m²)] | | | |
| $T$ [ms] | | | |
| $L$ [ms] | | | |
| Coherence (mean) | | | |
| Warning (`coherence < 0.6`) present or not | | | |

### Record Sheet 3 Statistics and Comparison with the Specification Values

| Item | $b$ | $T$ [ms] | $L$ [ms] |
|------|------|------|------|
| Mean | | | |
| Standard deviation | | | |
| Coefficient of variation (standard deviation ÷ mean) | | | |
| Specification value | $8.70\times10^{4}$ | 20 | 5 |
| Mean ÷ specification value | | | |

## 8. Analysis and Discussion Questions

1. Complete record sheet 3. Find the mean, the standard deviation and the coefficient of variation, and state which quantity has a large scatter over the three runs.
2. Discuss the cause of the difference, on the basis of the ratios of the identified values to the specification values ($b$, $T$, $L$). Base the discussion on $b=c/I_{xx}$ in the theory, and on the change of $T$ with the operating point (the hovering rotation speed).
3. From the measured and fitted Bode plots, read the slopes of the gain plot (the regions of -20 dB/dec and -40 dB/dec), the corner angular frequency $1/T$, and the size of the phase drop. How does the dead time $L$ appear in the phase at high frequency?
4. If there are frequencies with small coherence, explain the reason (size of the excitation, noise). Is a large coherence sufficient evidence that the identified values are correct? Answer together with the meaning of looking at the scatter of the three runs.
5. Discuss the relation between $b$ and the battery voltage, using the voltages before takeoff and after landing and the value of $b$ for each run. Does $b$ become larger or smaller as the voltage gets lower? Can you draw a conclusion from only three points?
6. Explain why the fitting frequency range was set to 1 to 25 Hz. Can the response at frequencies higher than 25 Hz be identified from this measurement?
7. Compare the SILS identification values of Week 1 (record sheet 4) with the set values of the SILS vehicle model (moment of inertia, motor time constant), and explain the cause of the difference, using your answer to discussion question 6 of Week 1. What is the difference from the identification values of the real vehicle?

## 9. What to Write in the Report

Write the following in the Week 2 part of the report, which you submit together after Week 3.

| Item | Content |
|------|---------|
| Experimental conditions | Waveform, amplitude and duration of the excitation, battery, vehicle identifier, values of the gains |
| Identification results | Record sheets 2 and 3, and the Bode plot (`.png`) pasted in |
| Evaluation of reliability | Scatter of the three runs, and how the coherence is treated (questions 1 and 4) |
| Comparison with the specification values | Your discussion of question 2 |
| Relation to the battery voltage | Your discussion of question 5 |
| Comparison with SILS | Your discussion of question 7 |

