# 第 3 週 設計と検証

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

制御工学実験「小型クアッドコプタの角速度制御系の同定と設計」の第 3 週の学生用テキストである。記号は [`README.md`](README.md) の「記号とモデル」に従う。第 1 週（[`lab1_safety_flight_model.md`](lab1_safety_flight_model.md)）と第 2 週（[`lab2_identification.md`](lab2_identification.md)）の内容を前提とする。

## 1. 目的

1. 交差周波数 25 rad/s、位相余裕 60° を指定して PID ゲインを設計する。諸元のプラントと、第 2 週に同定したプラントの 2 通りで行う。
2. 諸元のプラントで設計したゲインを、同定したプラントに適用したときの位相余裕を求め、モデル誤差が余裕に与える影響を理解する。
3. 設計したゲインで飛ばす前に、同定したプラントで応答を予測する。
4. 設計ゲインを機体に設定し、ダブレットとチャープで検証飛行を行い、予測と測定を比較する。
5. 一連の結果を報告書にまとめる。

## 2. 予習課題

| 問 | 内容 |
|----|------|
| 予習 1 | 諸元のプラント（$b=8.70\times10^{4}$、$T=0.020$ s、$L=0.005$ s）に対し、`rate-tune` の出力の $K_p=3.197\times10^{-4}$、$T_i=0.400$ s、$T_d=0.00662$ s を使って、$\omega=25$ rad/s での $\|CG\|$ と $\angle CG$ を手計算せよ。$\|CG\|=1$、PM $=60^\circ$ になることを確かめよ。 |
| 予習 2 | 第 1 週の手計算の式を見直し、$b$, $T$, $L$ が小さく（または大きく）なると、ゲイン交差周波数と位相余裕がどちらへ動くかを、$\|G\|$ と $\angle G$ の式から予想せよ。 |
| 予習 3 | 位相余裕 60° の系のステップ応答のオーバーシュート（目標値を超える量）は、おおよそ何 % か。2 次系の減衰比の目安 $\zeta\approx \mathrm{PM}/100$ を使って見積もれ。 |
| 予習 4 | 第 2 週で同定に使ったチャープと、本週の検証に使うダブレットとの違いは何か。同じチャープで検証しない理由を考えよ。 |
| 予習 5 | 第 2 週の記録表 3（$b$, $T$, $L$ の平均）と、記録表 1（元のゲイン）を持参せよ。 |

## 3. 理論

### ループ整形による PID の設計

目標のゲイン交差周波数 $\omega_c$ と位相余裕 PM を与えると、`sf sysid rate-tune` は、ファームウェアの PID の形そのものについて、次の 3 つを決める。

1. 積分時間: $T_i=10/\omega_c$（積分の効果を交差周波数より十分低くする。既定の係数 10）。
2. 微分時間 $T_d$: 位相条件 $\angle C(j\omega_c)G(j\omega_c)=-180^\circ+\mathrm{PM}$ を満たす値。$C$ の位相は $T_d$ に対して単調ではないので、位相が最大になる $T_d$ を先に探し、その手前の単調増加の区間で解く。
3. 比例ゲイン $K_p$: ゲイン条件 $|C(j\omega_c)G(j\omega_c)|=1$ を満たす値。

設計したあと、数値計算でゲイン交差周波数・PM・GM を再計算して表示する（`verified:` の行）。要求の PM が PID で出せる最大の位相進みを超えるときは、エラーになる。

### モデル誤差と余裕

設計は、使ったプラントのモデルが正しいという前提で成り立つ。実際のプラントの $b, T, L$ がモデルと違うと、同じゲインでもゲイン交差周波数と位相余裕が変わる。第 1 週の理論のとおり、$b$ と $T$ は動作点で変わる。したがって、諸元のプラントで設計したゲインを同定したプラントに適用すると、設計時と同じ余裕にならない。余裕が小さくなる向きの誤差があると、閉ループが振動的になり、さらに不安定になる。

### 同定モデルでの余裕の評価（手計算）

任意のゲイン $K_p, T_i, T_d$ と、任意のプラント $b, T, L$ について、位相余裕は第 1 週の理論の内挿の方法（横軸 $\log_{10}\omega$、縦軸はゲイン [dB] と位相 [deg] の線形内挿）で求める。

1. 第 1 週の式で、$\|CG\|$ と $\angle CG$ を、$\|CG\|=1$（0 dB）の近くの数点の角周波数について計算し、ゲインを dB に直す。
2. dB が 0 をまたぐ隣り合う 2 点 $(\omega_1, g_1, \phi_1)$, $(\omega_2, g_2, \phi_2)$ を選び、$f=g_1/(g_1-g_2)$、$\log_{10}\omega_c'=\log_{10}\omega_1+f(\log_{10}\omega_2-\log_{10}\omega_1)$ でゲイン交差周波数 $\omega_c'$ を求める。
3. 位相を $\phi_c=\phi_1+f(\phi_2-\phi_1)$ と内挿し、$\mathrm{PM}'=180^\circ+\phi_c$ とする。
4. 位相が $-180^\circ$ をまたぐ 2 点から、$\omega_{180}$ を同様に内挿し、そのときのゲイン $g$ から $\mathrm{GM}=-g$ [dB] を求める。

注意: $\omega_c'$ は、設計時の 25 rad/s から動く。25 rad/s の値だけで PM を計算してはならない。

#### 計算例（仮の値）

次は手順を示す例題で、実測値ではない。プラントを $b=7.0\times10^{4}$、$T=0.030$ s、$L=0.010$ s（仮の値）、ゲインを諸元のプラントで設計した $K_p=3.197\times10^{-4}$、$T_i=0.400$ s、$T_d=0.00662$ s とする。

| $\omega$ [rad/s] | $\|CG\|$ [dB] | $\angle CG$ [deg] |
|------|------|------|
| 15 | 2.70 | -126.7 |
| 20 | -0.34 | -132.0 |
| 80 | -18.17 | -177.6 |
| 90 | -19.79 | -182.8 |

15 rad/s と 20 rad/s の間で dB が 0 をまたぐ。$f=2.70/(2.70+0.34)=0.89$ なので、$\log_{10}\omega_c'=\log_{10}15+0.89(\log_{10}20-\log_{10}15)$ から $\omega_c'\approx19$ rad/s、位相は $-126.7+0.89\times(-5.3)\approx-131^\circ$ で、$\mathrm{PM}'\approx49^\circ$ となる。設計時の 60° より約 11° 小さい。位相は 80 と 90 rad/s の間で $-180^\circ$ をまたぐ。$f=(-180+177.6)/(-182.8+177.6)=0.46$ で、$\omega_{180}\approx84$ rad/s、ゲインは $-18.17+0.46\times(-1.62)\approx-18.9$ dB なので、$\mathrm{GM}\approx19$ dB である。

#### 確認用のコマンド

次のコマンドは、同じ値（ゲイン交差周波数、位相余裕、ゲイン余裕、位相交差周波数）を数値計算で出す。手計算の検算に使う。数値は自分の値に置き換える（引数は上の計算例の値）。

```bash
sf sysid rate-margin --plant 70000,0.030,0.010 --kp 3.196618e-4 --ti 0.4 --td 0.00662
```

正しい表示:

```text
[INFO] plant: b=70000 T=30.0ms L=10.00ms
[INFO] PID: kp=3.1966e-04  ti=0.4000  td=0.00662
[INFO] margins: wc=19.4 rad/s  PM=48.7 deg  GM=18.9 dB (w180=85 rad/s)
```

手計算の結果が、この表示と数 % 以内で一致すればよい。ゲインとプラントの組によっては、閉ループが不安定になる。そのとき、コマンドは余裕の値のほかに `[WARN] closed loop is UNSTABLE (PM <= 0, GM <= 0 dB)` を出す（PM が 0° 以下、または GM が 0 dB 以下のとき。`--step` を付けていても、ステップ応答は計算されず `step: skipped (closed loop is unstable)` と表示される）。この表示が出た組のゲインは、機体に設定してはならない。プラントは、`--plant` の代わりに `--from-specs roll`（諸元のプラント）や `--fit logs/lab2_roll_run1_fit.json`（同定結果の JSON）で指定してもよい。`--step` を付けると、閉ループの単位ステップ応答を数値計算した値も出る（次の「応答の予測」）。

### 応答の予測

飛ばす前に、設計 B のゲインを同定したプラントに適用した閉ループの単位ステップ応答を数値計算し、オーバーシュート、立ち上がり時間（10% から 90%）、整定時間（目標の ±2% に入るまで）を予測する。同定値が変われば予測も変わる。

```bash
sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td> --step
```

正しい表示: 上の `margins:` の行に加えて、次の行が出る。値の欄が予測値である。次は、上の計算例のプラントと設計 A のゲインに `--step` を付けたときの表示である（自分の値では数値が変わる）。

```text
[INFO] step: overshoot=24.3 %  rise(10-90%)=0.0572 s  settle(2%)=0.702 s
```

桁の確認として、2 次系の目安も使える。ただしこれは同定値に依存しない粗い見積もりで、設計の PM と $\omega_c$ だけで決まる。

| 量 | 目安 | PM 60°、$\omega_c=25$ rad/s のとき |
|----|------|-----------------------------------|
| 減衰比 | $\zeta\approx\mathrm{PM}/100$ | 約 0.6 |
| オーバーシュート | $\zeta=0.6$ のとき約 10% | 約 10% |
| 立ち上がり時間（10% から 90%） | $\approx 1.8/\omega_n$（2 次系の固有角周波数 $\omega_n$ に基づく目安。ここでは $\omega_n\approx\omega_c$ とみなす） | 約 0.07 s |
| 整定時間（±2%） | $\approx 4/(\zeta\omega_n)$ | 約 0.27 s |

この目安は 2 次系のもので、PID の積分と微分、むだ時間があるので、数値計算の結果とは一致しない。たとえば、諸元のプラントに設計 A のゲインを適用すると（PM は 60°、$\omega_c=25$ rad/s）、`--step` の表示は次のとおりで、目安（約 10%、0.07 s、0.27 s）より、オーバーシュートは大きく、整定時間は 2 倍以上長い。上の計算例のプラントでは、オーバーシュートは 24.3%、整定時間は 0.702 s である。

```text
[INFO] step: overshoot=13.1 %  rise(10-90%)=0.0493 s  settle(2%)=0.634 s
```

応答の予測には `rate-margin --step` の値を使い、2 次系の目安は桁の確認にだけ使う。数値計算の結果と目安が桁で食い違うときは、入力した同定値の単位（$T, L$ は秒）を確かめる。

ダブレットの半周期は 0.3 s である。上の例のように整定時間が半周期 0.3 s を超えるときは、次の反転の前に整定しきらない。整定時間が 0.3 s に近いときも同様である。その場合、測定では、整定時間を直接読めないので、半周期の終わり（反転の直前）での目標との差を読む。予測も同じ時刻での差で比べる。

測定との比較の注意: ホバリング中の機体では、角速度の目標値 $r$（ログの `rate_ref`）に、位置・姿勢を保つ外側のループの出力が重なる。ここで測る応答は、$r$（`rate_ref`）から $\omega$（ジャイロ）までの内側ループの応答である。外側のループの動きがダブレットに重なるので、きれいなステップ応答にならない。この点は考察の材料にする。

### 検証にダブレットを使う理由

第 2 週の同定は、チャープ（1〜25 Hz）で行った。同じ波形で検証すると、同定に使ったデータの範囲での一致しか確かめられない。ダブレットは周波数成分が低周波側に集まり、時間領域で立ち上がり・オーバーシュート・整定を直接見られる。同定とは別の波形で応答を比べることで、モデルが同定に使った信号に依存しないことを確かめる。

同じゲインでチャープも 1 回飛ばす。ゲインを変えても、プラントそのもの（$b, T, L$）は変わらないはずである。新しいログに `rate-fit` をかけて得た値が、第 2 週の値とばらつきの範囲で一致するか調べる。

## 4. 使用機材

| 機材 | 備考 |
|------|------|
| 機体、送信機、PC | 第 2 週と同じ。送信機は電源を入れ、高度モードを `-Pos HOLD-` にし（第 2 週の手順 0）、スティックは中立のまま持つ |
| 電池（満充電） | 飛行の回ごとに満充電のものを使う |
| 第 2 週のデータ | `logs/lab2_roll_run1_fit.json` など、記録表 1・3 |
| 端末 3 つ | 端末 1: ログ取得、端末 2: 飛行の実行、端末 3: 緊急停止の待機。機体の CLI への接続は、飛行の前後に、ログ取得中でない端末で行う（第 2 週の手順 1 の CLI 手順） |

## 5. 安全上の注意

第 1 週・第 2 週の注意をすべて守る。この週はゲインを変えるので、特に次に注意する。

| 項目 | 内容 |
|------|------|
| ゲインの変更 | 必ず地上で行う。変更前の値（第 2 週の記録表 1）を手元に置く |
| 保存しない | `param save` は実行しない。`rate-tune` が出力する `param save` の行は入力しない |
| 初期化の禁止 | `param reset` は WiFi 設定を含む全パラメータを既定に戻すので、この実験では使わない |
| 設定前の確認 | 設定する 3 つの値を教員に見せ、確認を受けてから設定する（手順 6） |
| 低高度での確認 | 新しいゲインでは、まずホバリングだけを行い、振動がないか確認する。異常があれば、下の対応表に従う |
| 振動の兆候 | 機体が高い周波数で揺れ続ける、ブザーのような高い音が出る、ロール角が大きくなり続ける。いずれかがあれば、ダブレットやチャープの飛行に進まず、教員に連絡する |
| 緊急停止 | 下の対応表に従う。端末 3 に `sf emergency` を入力して待機する |
| ゲインの復元 | 最後に、変更前の値に戻し、`param get` で確認する |
| 電池 | 毎回満充電。残量 30% 以下では飛行しない |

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

第 2 週の手順 0 と同じ操作を行う。端末を 3 つ開き、各端末でリポジトリのフォルダへ移動して開発環境を有効にし（`source setup_env.sh`、Windows では `setup_env.bat`）、端末 3 に `sf emergency` を入力して Enter を押さずに待機させる。送信機は電源を入れ、高度モードを `-Pos HOLD-` にする。

### 手順 1 準備

第 2 週の記録表 1（元のゲイン）と記録表 3（$b$, $T$, $L$ の平均と、各 run の値）を、本テキストの記録表 1 に写す。

### 手順 2 諸元のプラントからの設計（設計 A）

```bash
sf sysid rate-tune --from-specs roll --wc 25 --pm 60
```

正しい表示:

```text
[INFO] mechanical-spec plant (roll): b=86957 T=20ms L=5.0ms
[INFO] PID: kp=3.1966e-04  ti=0.4000  td=0.00662
[INFO] verified: wc=25.0 rad/s  PM=60.0 deg  GM=25.2 dB (w180=212 rad/s)
```

その下に `param set rate.roll.kp …` から `param save` までの行が出る。`param save` の行は入力しない。`kp`, `ti`, `td` と、検証値の `wc`, `PM`, `GM` を記録表 2 に書く。

### 手順 3 同定したプラントからの設計（設計 B）

第 2 週の run のうち 1 つを選んで設計する方法と、3 回の平均値を使う方法がある。ここでは平均値を使う。第 2 週の記録表 3 の平均の $b, T, L$（$T, L$ は秒に直す）を、カンマで区切って指定する。次は書式の例で、数値は自分の値に置き換える。

```bash
sf sysid rate-tune --plant 80000,0.025,0.006 --wc 25 --pm 60
```

特定の run の同定結果から設計する場合は、`--plant` の代わりに `--fit logs/lab2_roll_run1_fit.json` を使う。

正しい表示: `PID: kp=…  ti=…  td=…` と `verified: wc=25.0 rad/s  PM=60.0 deg  GM=… dB` が出る。`--plant` を使うと `param set` の行は出ない。出力の `kp`, `ti`, `td` を記録表 2 に書く。`rate-tune` が `required lead … exceeds the PID maximum` というエラーを出したら、同定値の入力を見直し、教員に相談する。

### 手順 4 設計 A のゲインを同定したプラントに適用したときの余裕

設計 A の $K_p, T_i, T_d$ を、同定したプラント（第 2 週の平均値）に適用する。理論の手順（$\log\omega$ に対する dB と deg の線形内挿）で、ゲイン交差周波数 $\omega_c'$、位相余裕 PM′、ゲイン余裕 GM を手計算し、記録表 3 に書く。そのあと、確認用のコマンド `sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td>` で検算し、手計算と数 % 以内で一致することを確かめる。コマンドが `closed loop is UNSTABLE` と警告したときは、不安定な組なので、PM′ と GM の符号（負になる）を記録表 3 に書き、その組のゲインでは飛ばさない。

### 手順 5 飛ばす前の応答の予測

設計 B のゲインを同定したプラント（第 2 週の平均値）に適用した閉ループの応答を、理論の「応答の予測」のコマンドで計算する。

```bash
sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td> --step
```

正しい表示: `margins:` の行の PM が、設計の 60° に近い（同じプラントに設計 B を適用しているので、60° になるはずである）。`step:` の行のオーバーシュート、立ち上がり時間、整定時間を、記録表 4 の「予測」の欄に書く。2 次系の目安（理論の表）と桁が合っているかも確かめる。数値計算の値は 2 次系の目安と数割違ってよい（理論の「応答の予測」）。予測は飛行の前に書き、飛行後に書き直さない。

### 手順 6 設計ゲインの設定

設定する前に、次の 2 つを行う。

1. 設計 B の $K_p$, $T_i$, $T_d$ が、機体が受け付ける範囲に入っていることを確かめる。範囲は、$K_p$ が 0 から 0.01、$T_i$ が 0.01 から 100、$T_d$ が 0 から 1 である（`firmware/vehicle/components/sf_core/params.cpp`）。標準のゲイン（$K_p=1.0\times10^{-3}$）との比も見て、$K_p$ が 4 倍や 1/4 倍を大きく超えていないか確かめる。
2. 設定する 3 つの値（記録表 2 の設計 B）を教員に見せ、確認を受ける。教員の確認を受ける前に `param set` を実行してはならない。

確認を受けたら、第 2 週の手順 1 の CLI 手順で機体の CLI に接続し、次の設定を行う（`<値>` は記録表 2 の値に置き換える）。値には、`rate-tune` が出力するような指数表記（例 `3.1966e-04`）をそのまま使える（機体の CLI は、入力された文字列を C 言語の `strtof` 関数で数値に変換する）。範囲外の値を入力したときの表示は〔未確認: 範囲外の値を `param set` したときの CLI の応答〕。

```bash
telnet 192.168.10.1 23
```

```text
param set rate.roll.kp <値>
param set rate.roll.ti <値>
param set rate.roll.td <値>
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

正しい表示: 3 つの `param get` が、設定した値を出す。設定はただちに有効になり、機体の電源を切るまで続く。保存（`param save`）はしないので、保存済みの値は変わらない。

CLI の接続は、飛行の前に終了する（`Ctrl+]` のあと `quit`）。

### 手順 7 低高度での振動の確認

端末 2 で次を実行する。機体は約 0.5 m まで離陸してホバリングする。

```bash
sf takeoff
```

約 10 秒、機体を観察する。振動がなければ着陸させる。

```bash
sf land
```

正しい表示: 機体が安定してホバリングし、振動の兆候がない。兆候があれば、安全上の注意の対応表に従う。`sf takeoff` が終わったあとは端末 2 が空いているので、軽い異常なら端末 2 で `sf land` を実行する。傾きが増え続けるなど操縦できないときは、端末 3 で `sf emergency` を実行する。どちらの場合も、以降の手順に進まず、手順 10 でゲインを戻して教員に連絡する。

### 手順 8 ダブレットでの検証飛行

端末 1 でログ取得を始め、端末 2 で飛行を実行する。ダブレットは、振幅 25 deg/s、継続時間 3 s（半周期 0.3 s で正負が反転する）とする。

```bash
sf log wifi -d 45 -o logs/lab3_doublet_B
```

```bash
sf sysid rate-excite --axis roll --waveform doublet --amp 25 --dur 3 --takeoff --land
```

正しい表示: `excitation: roll doublet ±25 deg/s for 3s ...`、`excitation done` と出て着陸する。端末 1 の取得が終わるのを待つ。加振の最中に異常があれば、対応表の「加振の実行中」の行（送信機の DISARM を 1 回。傾きが増え続けるときは `sf emergency`）に従う。

結果を見る。

```bash
sf log viz logs/lab3_doublet_B --mode attitude
```

「Roll Rate」のパネルで、目標値と実測のダブレットへの応答を見る。細部を読むには、`--time-range 開始秒 終了秒` で加振の区間に絞るか、`-i`（ブラウザで操作できる対話表示）を使う。オーバーシュートの大きさ [%]、立ち上がり時間、整定時間を読み取り、記録表 4 の「測定」の欄に書く。

### 手順 9 同じゲインでのチャープ検証

離陸前の電池電圧を、CLI 手順（第 2 週の手順 1 の 2、3、5）で読み、記録表 5 に書く。ゲインを設定した直後の電圧でよい（設定の接続で読んでおいてもよい）。

```bash
sf log wifi -d 45 -o logs/lab3_chirp_B
```

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 25 --dur 10 --takeoff --land
```

加振の最中の異常への対応は、手順 8 と同じである。取得が終わったら、全区間のログを同定にかける。

```bash
sf sysid rate-fit logs/lab3_chirp_B --axis roll --f-lo 1 --f-hi 25 --plot-output logs/lab3_chirp_B_bode.png -o logs/lab3_chirp_B_fit.json
```

$b, T, L$、コヒーレンスを記録表 5 に書き、第 2 週の平均とばらつきの範囲で一致するか比べる。

### 手順 10 ゲインの復元

機体の CLI に接続し、第 2 週の記録表 1 の元の値に戻す。

```text
param set rate.roll.kp <元の値>
param set rate.roll.ti <元の値>
param set rate.roll.td <元の値>
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

正しい表示: 3 つの `param get` が、元の値（標準のファームウェアなら $1.0\times10^{-3}$、0.7、0.002）を出す。`param save` は実行していないので、機体の電源を入れ直せば保存済みの値に戻るが〔未確認: 実機で電源を入れ直したときの値の確認〕、必ず自分で戻して確認する。記録表 6 に記入する。

### 発展（時間があるとき、教員の許可を得てから）

設計 A のゲインでも手順 6〜9 を行い、設計 B と比べる。飛ばす前に、設計 A のゲインを同定したプラントに適用した応答を、手順 5 と同じコマンド（`--kp`, `--ti`, `--td` に設計 A の値を入れる）で予測し、記録表 4 の発展の欄に書く。飛行後に、予測と測定を比べる。設計 A の PM′（手順 4）が小さいときは、振動の兆候に特に注意し、低高度の確認（手順 7）で問題があれば先へ進まない。予測のコマンドが `closed loop is UNSTABLE`、`step: skipped (closed loop is unstable)` と表示したときは、設計 A のゲインでは飛ばさず、記録表 4 の発展の欄に「不安定のため飛行せず」と書く。

## 7. 記録表

### 記録表 1 第 2 週の引き継ぎ

| 項目 | 記入 |
|------|------|
| 元のゲイン $K_p$, $T_i$, $T_d$ | |
| 同定値の平均 $b$, $T$ [s], $L$ [s] | |
| 3 回のばらつき（変動係数） | |

### 記録表 2 設計結果

| 項目 | 設計 A（諸元のプラント） | 設計 B（同定したプラント） |
|------|------------------------|--------------------------|
| $K_p$ | | |
| $T_i$ [s] | | |
| $T_d$ [s] | | |
| 検証値 $\omega_c$ [rad/s] | | |
| 検証値 PM [deg] | | |
| 検証値 GM [dB] | | |
| 教員の確認（設定前） | — | |

### 記録表 3 設計 A のゲインを同定したプラントに適用したとき

| 項目 | 記入 |
|------|------|
| ゲイン交差周波数 $\omega_c'$ [rad/s] | |
| 位相余裕 PM′ [deg] | |
| ゲイン余裕 GM [dB] | |
| 手計算の点（$\omega$, $\|CG\|$, $\angle CG$）| |

### 記録表 4 ダブレットの予測と測定（設計 B）

| 項目 | 予測 | 測定 |
|------|------|------|
| オーバーシュート [%] | | |
| 立ち上がり時間 [s] | | |
| 整定時間 [s] | | |
| 振動の有無（低高度の確認） | — | |
| 発展: 設計 A のゲイン（オーバーシュート [%]、立ち上がり時間 [s]、整定時間 [s]） | | |

### 記録表 5 チャープ検証の同定結果

| 項目 | 第 2 週の平均 | 本週（設計 B のゲインで飛行） |
|------|---------------|------------------------------|
| $b$ [1/(kg·m²)] | | |
| $T$ [ms] | | |
| $L$ [ms] | | |
| コヒーレンス | | |
| 離陸前・着陸後の電池電圧 [V] | | |

### 記録表 6 ゲインの復元

| 項目 | 復元後の `param get` の値 |
|------|--------------------------|
| `rate.roll.kp` | |
| `rate.roll.ti` | |
| `rate.roll.td` | |

## 8. 解析と考察の課題

1. 設計 A と設計 B のゲインを比べよ。$K_p$, $T_i$, $T_d$ の違いを、プラントの $b, T, L$ の違いから説明せよ。
2. 設計 A のゲインを同定したプラントに適用したときの PM′ と GM は、設計時の値（PM 60°、GM 25.2 dB）からどれだけ変わったか。ゲイン交差周波数 $\omega_c'$ が 25 rad/s から動いた理由を、$b$ と $T$ の変化から説明せよ。
3. ダブレットの応答の測定値は、予測（オーバーシュート、立ち上がり時間、整定時間）とどれだけ違ったか。差の原因を、外側のループの重なり、プラントの非線形性、動作点の違い、予測が簡易的な目安であることから考察せよ。
4. 同じゲインでのチャープ検証で、同定した $b, T, L$ は第 2 週の値と一致したか。一致したか否かは、プラントがゲインに依存しないという前提について何を示すか。
5. 検証にチャープではなくダブレットを使った理由を述べよ。同定に使った波形で検証すると、何が確かめられないか。
6. 設計 B は、「モデルから PID ゲインを決める」流れの 5 つの工程（モデルの導出、同定、解析、設計、検証）のうち、どこに誤差の原因を持つ可能性があるか。各工程の誤差を 1 つずつ挙げよ。
7. 既定のゲイン（第 1 週で手計算した PM と GM）と、設計 B のゲインとの違いを、この実験の流れ全体を踏まえて評価せよ。

## 9. 報告書に書くこと

3 週分をまとめた報告書を、実験の最終週のあとに指定の期限で提出する。

| 章 | 内容 |
|----|------|
| 1. 目的と概要 | 実験のねらいと、5 つの工程の流れ |
| 2. モデル | ブロック線図、$G(s)$ の導出、諸元からの $b, T, L$、動作点で値が変わること |
| 3. 既定ゲインの解析 | 手計算の表、ボード線図、$\omega_c$, PM, GM |
| 4. 同定 | 加振の条件、記録表、3 回のばらつき、ボード線図、諸元値との比較、電池電圧との関係、SILS との比較 |
| 5. 設計 | 設計 A・B の結果、設計 A を同定したプラントに適用したときの余裕（手計算の過程を含む） |
| 6. 検証 | 予測と測定の比較、チャープでの再同定 |
| 7. 考察 | 第 1 週から第 3 週の考察課題への回答 |
| 8. 結論 | 実験から言えること、言えないこと |
| 付録 | 記録表（すべて）、ログのファイル名、使ったコマンド |

報告書では、測定していないことを測定したように書かない。計算した値、測定した値、仮定した値を区別して書く。数式には記号の意味と単位を添える。

---

<a id="english"></a>

This is the student text for Week 3 of the control engineering laboratory "Identification and Design of the Angular Rate Control System of a Small Quadcopter". The symbols follow "Symbols and Model" in [`README.md`](README.md). It assumes the content of Week 1 ([`lab1_safety_flight_model.md`](lab1_safety_flight_model.md)) and Week 2 ([`lab2_identification.md`](lab2_identification.md)).

## 1. Objectives

1. Design PID gains for a gain crossover frequency of 25 rad/s and a phase margin of 60°. This is done for two plants: the specification plant and the plant identified in Week 2.
2. Apply the gains designed on the specification plant to the identified plant, find the phase margin, and understand the effect of the model error on the margins.
3. Before flying with the designed gains, predict the response on the identified plant.
4. Set the designed gains on the vehicle, perform verification flights with a doublet and a chirp, and compare prediction and measurement.
5. Summarize the results in a report.

## 2. Pre-lab Questions

| Question | Content |
|----|------|
| Pre-lab 1 | For the specification plant ($b=8.70\times10^{4}$, $T=0.020$ s, $L=0.005$ s), use the `rate-tune` output $K_p=3.197\times10^{-4}$, $T_i=0.400$ s, $T_d=0.00662$ s to calculate by hand $\|CG\|$ and $\angle CG$ at $\omega=25$ rad/s. Confirm that $\|CG\|=1$ and PM $=60^\circ$. |
| Pre-lab 2 | Review the hand-calculation equations of Week 1, and predict in which direction the gain crossover frequency and the phase margin move when $b$, $T$ and $L$ become smaller (or larger), using the equations of $\|G\|$ and $\angle G$. |
| Pre-lab 3 | Roughly how many % is the overshoot (the amount by which the response exceeds the target value) in the step response of a system with a phase margin of 60°? Estimate it with the rule of thumb for the damping ratio of a second-order system, $\zeta\approx \mathrm{PM}/100$. |
| Pre-lab 4 | What is the difference between the chirp used for the identification in Week 2 and the doublet used for the verification this week? Think about why the verification is not done with the same chirp. |
| Pre-lab 5 | Bring record sheet 3 of Week 2 (the mean of $b$, $T$, $L$) and record sheet 1 (the original gains). |

## 3. Theory

### Design of the PID by Loop Shaping

Given a target gain crossover frequency $\omega_c$ and phase margin PM, `sf sysid rate-tune` decides the following three for the very form of the PID of the firmware.

1. Integral time: $T_i=10/\omega_c$ (the effect of the integral is made sufficiently lower than the crossover frequency; the default factor is 10).
2. Derivative time $T_d$: the value that satisfies the phase condition $\angle C(j\omega_c)G(j\omega_c)=-180^\circ+\mathrm{PM}$. The phase of $C$ is not monotonic in $T_d$, so the $T_d$ that maximizes the phase is searched first, and the equation is solved in the monotonically increasing interval before it.
3. Proportional gain $K_p$: the value that satisfies the gain condition $|C(j\omega_c)G(j\omega_c)|=1$.

After the design, the gain crossover frequency, PM and GM are recalculated numerically and displayed (the `verified:` line). If the required PM exceeds the maximum phase lead that the PID can give, an error occurs.

### Model Error and Margins

The design holds on the premise that the model of the plant that was used is correct. If the actual $b, T, L$ of the plant differ from the model, the gain crossover frequency and the phase margin change even for the same gains. As in the theory of Week 1, $b$ and $T$ change with the operating point. Therefore, when the gains designed on the specification plant are applied to the identified plant, the margins are not the same as at the design. If the error is in a direction that makes the margins smaller, the closed loop becomes oscillatory and may even become unstable.

### Evaluating the Margins on the Identified Model (Hand Calculation)

For any gains $K_p, T_i, T_d$ and any plant $b, T, L$, the phase margin is found by the interpolation method of the theory of Week 1 (horizontal axis $\log_{10}\omega$, vertical axis the gain [dB] and the phase [deg], linear interpolation).

1. With the equations of Week 1, calculate $\|CG\|$ and $\angle CG$ at several angular frequencies near $\|CG\|=1$ (0 dB), and convert the gain to dB.
2. Choose two adjacent points $(\omega_1, g_1, \phi_1)$, $(\omega_2, g_2, \phi_2)$ between which dB crosses 0, and find the gain crossover frequency $\omega_c'$ from $f=g_1/(g_1-g_2)$ and $\log_{10}\omega_c'=\log_{10}\omega_1+f(\log_{10}\omega_2-\log_{10}\omega_1)$.
3. Interpolate the phase as $\phi_c=\phi_1+f(\phi_2-\phi_1)$ and set $\mathrm{PM}'=180^\circ+\phi_c$.
4. From the two points between which the phase crosses $-180^\circ$, interpolate $\omega_{180}$ in the same way, and find $\mathrm{GM}=-g$ [dB] from the gain $g$ at that point.

Note: $\omega_c'$ moves from the design value of 25 rad/s. Do not calculate PM only from the value at 25 rad/s.

#### Worked Example (Tentative Values)

The following is an example that shows the procedure; the values are not measured values. The plant is $b=7.0\times10^{4}$, $T=0.030$ s, $L=0.010$ s (tentative values), and the gains are $K_p=3.197\times10^{-4}$, $T_i=0.400$ s, $T_d=0.00662$ s, designed on the specification plant.

| $\omega$ [rad/s] | $\|CG\|$ [dB] | $\angle CG$ [deg] |
|------|------|------|
| 15 | 2.70 | -126.7 |
| 20 | -0.34 | -132.0 |
| 80 | -18.17 | -177.6 |
| 90 | -19.79 | -182.8 |

Between 15 rad/s and 20 rad/s, dB crosses 0. With $f=2.70/(2.70+0.34)=0.89$, $\log_{10}\omega_c'=\log_{10}15+0.89(\log_{10}20-\log_{10}15)$ gives $\omega_c'\approx19$ rad/s, and the phase is $-126.7+0.89\times(-5.3)\approx-131^\circ$, so $\mathrm{PM}'\approx49^\circ$. This is about 11° smaller than the 60° at the design. The phase crosses $-180^\circ$ between 80 and 90 rad/s. With $f=(-180+177.6)/(-182.8+177.6)=0.46$, $\omega_{180}\approx84$ rad/s, and the gain is $-18.17+0.46\times(-1.62)\approx-18.9$ dB, so $\mathrm{GM}\approx19$ dB.

#### Command for Checking

The following command outputs the same values (gain crossover frequency, phase margin, gain margin, phase crossover frequency) by numerical computation. Use it to check the hand calculation. Replace the numbers with your own (the arguments are the values of the worked example above).

```bash
sf sysid rate-margin --plant 70000,0.030,0.010 --kp 3.196618e-4 --ti 0.4 --td 0.00662
```

Correct display:

```text
[INFO] plant: b=70000 T=30.0ms L=10.00ms
[INFO] PID: kp=3.1966e-04  ti=0.4000  td=0.00662
[INFO] margins: wc=19.4 rad/s  PM=48.7 deg  GM=18.9 dB (w180=85 rad/s)
```

It is enough if the result of the hand calculation agrees with this display within a few %. For the plant, you may instead specify `--from-specs roll` (the specification plant) or `--fit logs/lab2_roll_run1_fit.json` (the JSON of the identification result) instead of `--plant`. With `--step`, the values of the numerically computed unit step response of the closed loop are also output (the next section, "Prediction of the Response"). For some pairs of gains and plant, the closed loop becomes unstable. Then, in addition to the values of the margins, the command outputs `[WARN] closed loop is UNSTABLE (PM <= 0, GM <= 0 dB)` (when PM is 0° or less, or GM is 0 dB or less. Even if `--step` is given, the step response is not computed and `step: skipped (closed loop is unstable)` is displayed). The gains of a pair that shows this display must not be set on the vehicle.

### Prediction of the Response

Before flying, apply the gains of design B to the identified plant, compute the closed-loop unit step response numerically, and predict the overshoot, the rise time (10% to 90%) and the settling time (until the response enters ±2% of the target). If the identified values change, the prediction changes.

```bash
sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td> --step
```

Correct display: in addition to the `margins:` line above, the following line is output. The value fields are the predicted values. The following is the display when `--step` is added to the plant of the worked example above and the gains of design A (with your own values, the numbers change).

```text
[INFO] step: overshoot=24.3 %  rise(10-90%)=0.0572 s  settle(2%)=0.702 s
```

As a check of the order of magnitude, the rule of thumb for a second-order system can also be used. However, this is a rough estimate that does not depend on the identified values, and is decided only by the PM and $\omega_c$ of the design.

| Quantity | Rule of thumb | For PM 60° and $\omega_c=25$ rad/s |
|----|------|-----------------------------------|
| Damping ratio | $\zeta\approx\mathrm{PM}/100$ | About 0.6 |
| Overshoot | About 10% for $\zeta=0.6$ | About 10% |
| Rise time (10% to 90%) | $\approx 1.8/\omega_n$ (a guideline based on the natural angular frequency $\omega_n$ of a second-order system; here $\omega_n\approx\omega_c$ is assumed) | About 0.07 s |
| Settling time (±2%) | $\approx 4/(\zeta\omega_n)$ | About 0.27 s |

This rule of thumb is for a second-order system, and the system here has the integral and the derivative of the PID and the dead time, so it does not agree with the numerical result. For example, when the gains of design A are applied to the specification plant (PM is 60° and $\omega_c=25$ rad/s), the display of `--step` is as follows; the overshoot is larger and the settling time is more than twice as long as the rule of thumb (about 10%, 0.07 s, 0.27 s). For the plant of the worked example above, the overshoot is 24.3% and the settling time is 0.702 s.

```text
[INFO] step: overshoot=13.1 %  rise(10-90%)=0.0493 s  settle(2%)=0.634 s
```

Use the values of `rate-margin --step` for the prediction of the response, and use the rule of thumb of the second-order system only for checking the order of magnitude. If the numerical result and the rule of thumb differ in the order of magnitude, check the units of the identified values you entered ($T$ and $L$ are in seconds).

The half period of the doublet is 0.3 s. When the settling time exceeds the half period of 0.3 s as in the example above, the response does not settle before the next reversal. The same applies when the settling time is close to 0.3 s. In that case, the settling time cannot be read directly from the measurement, so read the difference from the target at the end of the half period (just before the reversal). The prediction is compared at the same time.

Note on the comparison with the measurement: in a hovering vehicle, the output of the outer loop that holds the position and attitude is added to the target value $r$ of the angular rate (`rate_ref` in the log). The response measured here is the response of the inner loop from $r$ (`rate_ref`) to $\omega$ (gyro). The motion of the outer loop is superimposed on the doublet, so the response is not a clean step response. Use this point as material for the discussion.

### Why a Doublet Is Used for Verification

The identification in Week 2 was done with a chirp (1 to 25 Hz). If the verification is done with the same waveform, only the agreement within the range of the data used for the identification is confirmed. The frequency content of a doublet is concentrated on the low-frequency side, and the rise, overshoot and settling can be seen directly in the time domain. By comparing the responses with a waveform different from the one used for the identification, we confirm that the model does not depend on the signal used for the identification.

Fly a chirp once with the same gains as well. Even if the gains are changed, the plant itself ($b, T, L$) should not change. Apply `rate-fit` to the new log and check whether the values obtained agree with those of Week 2 within their spread.

## 4. Equipment

| Equipment | Remarks |
|------|------|
| Vehicle, controller (transmitter), PC | Same as Week 2. Turn the controller on, set the altitude mode to `-Pos HOLD-` (step 0 of Week 2), and hold the sticks at neutral |
| Battery (fully charged) | Use a fully charged one for each flight |
| Data of Week 2 | `logs/lab2_roll_run1_fit.json` etc., record sheets 1 and 3 |
| 3 terminals | Terminal 1: log capture, terminal 2: running the flight, terminal 3: standing by for the emergency stop. Connect to the CLI of the vehicle before or after a flight, from a terminal that is not capturing a log (the CLI procedure of step 1 of Week 2) |

## 5. Safety Precautions

Observe all the precautions of Week 1 and Week 2. Since the gains are changed this week, pay particular attention to the following.

| Item | Content |
|------|------|
| Changing the gains | Always do it on the ground. Keep the values before the change (record sheet 1 of Week 2) at hand |
| Do not save | Do not execute `param save`. Do not enter the `param save` line that `rate-tune` outputs |
| Do not initialize | `param reset` returns all parameters, including the WiFi settings, to the defaults, so it is not used in this laboratory |
| Check before setting | Show the 3 values to be set to the instructor and set them after receiving confirmation (step 6) |
| Check at low altitude | With the new gains, first only hover and check that there is no oscillation. If anything is abnormal, follow the response table below |
| Signs of oscillation | The vehicle keeps shaking at a high frequency, a high buzzer-like sound is heard, or the roll angle keeps growing. If any of these occurs, do not go on to the doublet or chirp flights, and contact the instructor |
| Emergency stop | Follow the response table below. Type `sf emergency` in terminal 3 and stand by |
| Restoring the gains | At the end, return to the values before the change and confirm with `param get` |
| Battery | Fully charged every time. Do not fly with 30% or less remaining |

### Response Table for Abnormalities

Use different operations depending on the motion of the vehicle. `sf emergency` stops all motors immediately even in the air, so the vehicle falls. For a minor abnormality, choose the operation that lands the vehicle first.

| Situation | Operation | Behavior of the vehicle |
|------|------|-----------|
| Minor abnormality (the vehicle shakes, a high sound is heard, but the height is nearly held and the tilt does not keep growing) while hovering with no command waiting | `sf land` in terminal 2, or DISARM once on the controller | Lands automatically at about 0.3 m/s and stops at touchdown |
| A minor abnormality occurs during the execution of an excitation (while `rate-excite` is waiting) | DISARM once on the controller | Automatic landing starts. In this case `sf land` is deferred until the wait of the excitation ends, so do not use it. It was read from the code that the controller stops the excitation when landing starts (`firmware/vehicle/components/sf_controller_pid/pid_controller.cpp`), but this is not confirmed on the real vehicle |
| The tilt keeps growing, the height cannot be held, the vehicle cannot be controlled | `sf emergency` in terminal 3, or DISARM twice in a row on the controller | All motors stop immediately and the vehicle falls. The command that was waiting returns `error interrupted by emergency`. Use a soft mat on the floor |
| Abnormality during the climb of the takeoff | Follow the row above (`sf stop` is rejected by the vehicle during the climb of the takeoff) | |

If `sf stop` is sent while an excitation is waiting, the wait is interrupted (`error interrupted by stop`) and the vehicle holds that position. However, it is not confirmed whether the excitation signal itself stops. Therefore, `sf stop` is not used in this laboratory.

## 6. Procedure

### Step 0 Preparing the Terminals

Do the same operations as step 0 of Week 2. Open 3 terminals, move to the repository folder in each terminal and activate the development environment (`source setup_env.sh`, or `setup_env.bat` on Windows), and type `sf emergency` in terminal 3 and leave it waiting without pressing Enter. Turn on the controller and set the altitude mode to `-Pos HOLD-`.

### Step 1 Preparation

Copy record sheet 1 of Week 2 (the original gains) and record sheet 3 (the mean of $b$, $T$, $L$ and the values of each run) to record sheet 1 of this text.

### Step 2 Design from the Specification Plant (Design A)

```bash
sf sysid rate-tune --from-specs roll --wc 25 --pm 60
```

Correct display:

```text
[INFO] mechanical-spec plant (roll): b=86957 T=20ms L=5.0ms
[INFO] PID: kp=3.1966e-04  ti=0.4000  td=0.00662
[INFO] verified: wc=25.0 rad/s  PM=60.0 deg  GM=25.2 dB (w180=212 rad/s)
```

Below that, the lines from `param set rate.roll.kp …` to `param save` are output. Do not enter the `param save` line. Write `kp`, `ti`, `td`, and the verified values `wc`, `PM`, `GM` in record sheet 2.

### Step 3 Design from the Identified Plant (Design B)

There are a method that chooses one run of Week 2 and designs from it, and a method that uses the mean of the 3 runs. Here the mean is used. Specify the mean $b, T, L$ of record sheet 3 of Week 2 ($T$ and $L$ converted to seconds), separated by commas. The following is an example of the format; replace the numbers with your own.

```bash
sf sysid rate-tune --plant 80000,0.025,0.006 --wc 25 --pm 60
```

To design from the identification result of a specific run, use `--fit logs/lab2_roll_run1_fit.json` instead of `--plant`.

Correct display: `PID: kp=…  ti=…  td=…` and `verified: wc=25.0 rad/s  PM=60.0 deg  GM=… dB` are output. When `--plant` is used, the `param set` lines are not output. Write `kp`, `ti`, `td` of the output in record sheet 2. If `rate-tune` gives the error `required lead … exceeds the PID maximum`, review the identified values you entered and consult the instructor.

### Step 4 Margins When the Gains of Design A Are Applied to the Identified Plant

Apply $K_p, T_i, T_d$ of design A to the identified plant (the mean of Week 2). By the procedure of the theory (linear interpolation of dB and deg against $\log\omega$), calculate by hand the gain crossover frequency $\omega_c'$, the phase margin PM′ and the gain margin GM, and write them in record sheet 3. Then check with the command for checking, `sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td>`, and confirm that it agrees with the hand calculation within a few %. If the command warns `closed loop is UNSTABLE`, the pair is unstable, so write the signs of PM′ and GM (negative) in record sheet 3 and do not fly with the gains of that pair.

### Step 5 Predicting the Response before Flying

Compute the closed-loop response when the gains of design B are applied to the identified plant (the mean of Week 2), with the command of "Prediction of the Response" in the theory.

```bash
sf sysid rate-margin --plant <b>,<T>,<L> --kp <Kp> --ti <Ti> --td <Td> --step
```

Correct display: PM in the `margins:` line is close to the design value of 60° (the same plant with design B applied, so it should be 60°). Write the overshoot, rise time and settling time of the `step:` line in the "Prediction" column of record sheet 4. Also check whether they agree in order of magnitude with the rule of thumb of the second-order system (the table in the theory). The numerical values may differ from the rule of thumb by tens of % ("Prediction of the Response" in the theory). Write the prediction before the flight and do not rewrite it after the flight.

### Step 6 Setting the Designed Gains

Before setting, do the following two things.

1. Confirm that $K_p$, $T_i$, $T_d$ of design B are within the range the vehicle accepts. The ranges are 0 to 0.01 for $K_p$, 0.01 to 100 for $T_i$, and 0 to 1 for $T_d$ (`firmware/vehicle/components/sf_core/params.cpp`). Also look at the ratio to the standard gain ($K_p=1.0\times10^{-3}$), and confirm that $K_p$ does not greatly exceed 4 times or 1/4 times.
2. Show the 3 values to be set (design B of record sheet 2) to the instructor and receive confirmation. Do not execute `param set` before receiving the instructor's confirmation.

After receiving confirmation, connect to the CLI of the vehicle by the CLI procedure of step 1 of Week 2 and do the following settings (replace `<value>` with the values of record sheet 2). For the values, the exponent notation that `rate-tune` outputs (e.g. `3.1966e-04`) can be used as it is (the CLI of the vehicle converts the entered string into a number with the C function `strtof`). The display when a value out of range is entered is [Unverified: the response of the CLI when a value out of range is set with `param set`].

```bash
telnet 192.168.10.1 23
```

```text
param set rate.roll.kp <value>
param set rate.roll.ti <value>
param set rate.roll.td <value>
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

Correct display: the 3 `param get` commands output the values that were set. The setting takes effect immediately and lasts until the vehicle is powered off. Saving (`param save`) is not done, so the saved values do not change.

End the CLI connection before the flight (`Ctrl+]` and then `quit`).

### Step 7 Checking for Oscillation at Low Altitude

Run the following in terminal 2. The vehicle takes off to about 0.5 m and hovers.

```bash
sf takeoff
```

Observe the vehicle for about 10 seconds. If there is no oscillation, land it.

```bash
sf land
```

Correct display: the vehicle hovers stably with no sign of oscillation. If there is a sign, follow the response table in the safety precautions. After `sf takeoff` finishes, terminal 2 is free, so for a minor abnormality run `sf land` in terminal 2. If the tilt keeps growing or the vehicle cannot be controlled, run `sf emergency` in terminal 3. In either case, do not go on to the following steps, restore the gains in step 10 and contact the instructor.

### Step 8 Verification Flight with a Doublet

Start the log capture in terminal 1 and run the flight in terminal 2. The doublet has an amplitude of 25 deg/s and a duration of 3 s (the sign reverses with a half period of 0.3 s).

```bash
sf log wifi -d 45 -o logs/lab3_doublet_B
```

```bash
sf sysid rate-excite --axis roll --waveform doublet --amp 25 --dur 3 --takeoff --land
```

Correct display: `excitation: roll doublet ±25 deg/s for 3s ...` and `excitation done` are displayed and the vehicle lands. Wait for the capture in terminal 1 to finish. If there is an abnormality during the excitation, follow the row "during the execution of an excitation" of the response table (DISARM once on the controller; `sf emergency` if the tilt keeps growing).

Look at the result.

```bash
sf log viz logs/lab3_doublet_B --mode attitude
```

In the "Roll Rate" panel, look at the response of the target value and the measurement to the doublet. To read the details, narrow down to the interval of the excitation with `--time-range start_s end_s`, or use `-i` (an interactive display that can be operated in the browser). Read the size of the overshoot [%], the rise time and the settling time, and write them in the "Measurement" column of record sheet 4.

### Step 9 Verification with a Chirp at the Same Gains

Read the battery voltage before takeoff by the CLI procedure (2, 3 and 5 of step 1 of Week 2) and write it in record sheet 5. The voltage right after setting the gains is fine (it may also be read at the connection for the setting).

```bash
sf log wifi -d 45 -o logs/lab3_chirp_B
```

```bash
sf sysid rate-excite --axis roll --waveform chirp --amp 25 --dur 10 --takeoff --land
```

For the response to an abnormality during the excitation, it is the same as in step 8. When the capture is finished, apply the identification to the log of the whole interval.

```bash
sf sysid rate-fit logs/lab3_chirp_B --axis roll --f-lo 1 --f-hi 25 --plot-output logs/lab3_chirp_B_bode.png -o logs/lab3_chirp_B_fit.json
```

Write $b, T, L$ and the coherence in record sheet 5, and compare whether they agree with the mean of Week 2 within the spread.

### Step 10 Restoring the Gains

Connect to the CLI of the vehicle and return to the original values of record sheet 1 of Week 2.

```text
param set rate.roll.kp <original value>
param set rate.roll.ti <original value>
param set rate.roll.td <original value>
param get rate.roll.kp
param get rate.roll.ti
param get rate.roll.td
```

Correct display: the 3 `param get` commands output the original values (for the standard firmware, $1.0\times10^{-3}$, 0.7, 0.002). Since `param save` was not executed, the saved values come back if the vehicle is powered on again [Unverified: checking the values on the real vehicle after powering on again], but always restore and check them yourself. Fill in record sheet 6.

### Extension (When There Is Time, after Receiving the Instructor's Permission)

Do steps 6 to 9 with the gains of design A as well, and compare with design B. Before flying, predict the response when the gains of design A are applied to the identified plant with the same command as step 5 (put the values of design A in `--kp`, `--ti`, `--td`), and write it in the extension field of record sheet 4. After the flight, compare the prediction and the measurement. If the PM′ of design A (step 4) is small, pay particular attention to signs of oscillation, and do not go further if there is a problem in the check at low altitude (step 7). If the prediction command displays `closed loop is UNSTABLE` and `step: skipped (closed loop is unstable)`, do not fly with the gains of design A, and write "not flown because unstable" in the extension field of record sheet 4.

## 7. Record Sheets

### Record Sheet 1 Handover from Week 2

| Item | Entry |
|------|------|
| Original gains $K_p$, $T_i$, $T_d$ | |
| Mean of the identified values $b$, $T$ [s], $L$ [s] | |
| Spread over the 3 runs (coefficient of variation) | |

### Record Sheet 2 Design Results

| Item | Design A (specification plant) | Design B (identified plant) |
|------|------------------------|--------------------------|
| $K_p$ | | |
| $T_i$ [s] | | |
| $T_d$ [s] | | |
| Verified value $\omega_c$ [rad/s] | | |
| Verified value PM [deg] | | |
| Verified value GM [dB] | | |
| Instructor's confirmation (before setting) | — | |

### Record Sheet 3 When the Gains of Design A Are Applied to the Identified Plant

| Item | Entry |
|------|------|
| Gain crossover frequency $\omega_c'$ [rad/s] | |
| Phase margin PM′ [deg] | |
| Gain margin GM [dB] | |
| Points of the hand calculation ($\omega$, $\|CG\|$, $\angle CG$) | |

### Record Sheet 4 Prediction and Measurement of the Doublet (Design B)

| Item | Prediction | Measurement |
|------|------|------|
| Overshoot [%] | | |
| Rise time [s] | | |
| Settling time [s] | | |
| Presence of oscillation (check at low altitude) | — | |
| Extension: gains of design A (overshoot [%], rise time [s], settling time [s]) | | |

### Record Sheet 5 Identification Result of the Chirp Verification

| Item | Mean of Week 2 | This week (flown with the gains of design B) |
|------|---------------|------------------------------|
| $b$ [1/(kg·m²)] | | |
| $T$ [ms] | | |
| $L$ [ms] | | |
| Coherence | | |
| Battery voltage before takeoff and after landing [V] | | |

### Record Sheet 6 Restoring the Gains

| Item | `param get` value after restoring |
|------|--------------------------|
| `rate.roll.kp` | |
| `rate.roll.ti` | |
| `rate.roll.td` | |

## 8. Analysis and Discussion Questions

1. Compare the gains of design A and design B. Explain the differences in $K_p$, $T_i$, $T_d$ from the differences in $b, T, L$ of the plants.
2. How much did PM′ and GM, when the gains of design A are applied to the identified plant, change from the values at the design (PM 60°, GM 25.2 dB)? Explain why the gain crossover frequency $\omega_c'$ moved from 25 rad/s, from the changes in $b$ and $T$.
3. How much did the measured values of the doublet response differ from the prediction (overshoot, rise time, settling time)? Discuss the causes of the difference from the superposition of the outer loop, the nonlinearity of the plant, the difference in the operating point, and the fact that the prediction is a simplified guideline.
4. In the chirp verification with the same gains, did the identified $b, T, L$ agree with the values of Week 2? What does agreement or disagreement show about the premise that the plant does not depend on the gains?
5. State why a doublet, not a chirp, was used for the verification. What cannot be confirmed if the verification is done with the waveform used for the identification?
6. In the 5 steps of the flow of "deciding PID gains from a model" (deriving the model, identification, analysis, design, verification), where may design B have the cause of its error? Give one error of each step.
7. Evaluate the difference between the default gains (the PM and GM calculated by hand in Week 1) and the gains of design B, taking the whole flow of this laboratory into account.

## 9. What to Write in the Report

A report that summarizes the 3 weeks is submitted by the specified deadline after the last week of the laboratory.

| Chapter | Content |
|----|------|
| 1. Objectives and overview | The aim of the laboratory and the flow of the 5 steps |
| 2. Model | Block diagram, derivation of $G(s)$, $b, T, L$ from the specifications, that the values change with the operating point |
| 3. Analysis of the default gains | Table of the hand calculation, Bode plot, $\omega_c$, PM, GM |
| 4. Identification | Conditions of the excitation, record sheets, spread over the 3 runs, Bode plot, comparison with the specification values, relation to the battery voltage, comparison with SILS |
| 5. Design | Results of designs A and B, the margins when design A is applied to the identified plant (including the process of the hand calculation) |
| 6. Verification | Comparison of prediction and measurement, re-identification with the chirp |
| 7. Discussion | Answers to the discussion questions of Week 1 to Week 3 |
| 8. Conclusion | What the laboratory shows and what it does not |
| Appendix | Record sheets (all), file names of the logs, commands used |

In the report, do not write what was not measured as if it were measured. Distinguish calculated values, measured values and assumed values. Add the meaning and unit of the symbols to the equations.
