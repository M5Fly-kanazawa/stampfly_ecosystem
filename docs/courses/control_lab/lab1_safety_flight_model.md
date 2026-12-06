# 第 1 週 安全・飛行・モデル

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

制御工学実験「小型クアッドコプタの角速度制御系の同定と設計」の第 1 週の学生用テキストである。科目の全体像と記号の一覧は [`README.md`](README.md) にある。先に読んでおくこと。

## 1. 目的

1. 実験の安全手順を身につけ、環境（`sf` コマンド）と機体が使える状態であることを確認する。
2. 送信機で機体を手動でホバリング（空中で位置を保つこと）させ、`sf log wifi` で飛行ログを取得して `sf log viz` で確認する。
3. 角速度制御ループのブロック線図を描き、プラントのモデル $G(s)=b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ を物理から導く。
4. 諸元から $b, T, L$ を計算し、ファームウェアの既定ゲインについて一巡伝達関数 $C(j\omega)G(j\omega)$ のゲインと位相を手計算してボード線図に描く。
5. SILS（Software In the Loop Simulation: 機体のファームウェアを PC 上で動かすシミュレーション）で、第 2 週の同定の手順に慣れる。

## 2. 予習課題

実験の前に、次の問に答えを用意しておくこと。

| 問 | 内容 |
|----|------|
| 予習 1 | ロール軸まわりの剛体の回転運動 $I_{xx}\dot\omega = \tau$ を、トルク $\tau$ [N·m] からロール角速度 $\omega$ [rad/s] への伝達関数として書け。極はどこにあるか。 |
| 予習 2 | 時定数 $T$ の 1 次遅れ $1/(Ts+1)$ と、むだ時間 $L$ の $e^{-Ls}$ について、ゲインと位相を $\omega$ の式で書け。 |
| 予習 3 | 位相余裕とゲイン余裕を定義せよ。PM が小さいとステップ応答にどのような特徴が出るか。 |
| 予習 4 | `docs/guides/safety.md` を読み、緊急停止の方法と飛行前チェックリストの項目を挙げよ。 |
| 予習 5 | 本テキストの「理論」を読み、手計算に使う式を自分のノートに書き写せ。 |

## 3. 理論

### 角速度制御ループのブロック線図

StampFly の最も内側の制御ループは、ジャイロ（角速度センサ）で測ったロール角速度を目標値に追従させる。ブロック線図を次に示す。

```text
   r            +      e             u                        ω
  ───────────────▶(○)────────▶┌────────┐───────▶┌───────────────┐────●──────▶
                   ▲          │  C(s)  │        │   b e^(-Ls)   │    │
                   │ −        └────────┘        │ ───────────── │    │
                   │                            │  s (T s + 1)  │    │
                   │                            └───────────────┘    │
                   └─────────────────────────────────────────────────┘
```

| 信号 | 意味 | 単位 |
|------|------|------|
| $r$ | ロール角速度の目標値 | rad/s |
| $e$ | 偏差 $r-\omega$ | rad/s |
| $u$ | ロール軸のトルク指令 | N·m |
| $\omega$ | ロール角速度（ジャイロの測定値） | rad/s |

$C(s)$ は PID 制御器、$G(s)$ はプラント（制御対象）である。本実験では、機体の上位の制御（姿勢・位置を保つ外側のループ）が出す目標値 $r$ に、同定用の信号を加えて $G(s)$ を測る。

### プラントの導出

プラントは 3 つの要素の直列である。

1. **剛体の回転**: ロール軸まわりの慣性モーメントを $I_{xx}$ [kg·m²] とすると、トルク $\tau$ [N·m] との間に $I_{xx}\dot\omega=\tau$ が成り立つ。伝達関数は $1/(I_{xx}s)$ で、原点に極（積分器）がある。
2. **モータの 1 次遅れ**: 指令に対するモータ（プロペラを含む）の推力の応答を、時定数 $T$ [s] の 1 次遅れ $1/(Ts+1)$ で近似する。
3. **むだ時間**: センサの測定から駆動出力までの遅れを、むだ時間 $L$ [s] の $e^{-Ls}$ で表す。

直列にまとめると、トルク指令 $u$ からロール角速度 $\omega$ までの伝達関数は次になる。

$$G(s)=\frac{b\,e^{-Ls}}{s\,(T s+1)}$$

$b$ は、トルク指令から角加速度までのゲインで、単位は 1/(kg·m²) である。モータの出力がファームウェアの想定どおりなら $b=1/I_{xx}$ となる。

### 動作点で変わる b と T

実機やシミュレータのモータは、ファームウェアが想定するモータ曲線（duty と推力の関係）と完全には一致しない。そこで $b$ は、$I_{xx}$ のほかに係数 $c$ を含む次の形になる。

$$b=\frac{c}{I_{xx}},\qquad c=\frac{\text{実際のモータ・プロペラの duty から推力への勾配}}{\text{ファームウェアのモータ曲線が想定する勾配}}$$

$c$ はホバリングの動作点（モータの duty と電池電圧）で変わる。電池電圧が低いと同じ duty でも回転数が下がり、$c$ も変わる。また、プロペラの空気抵抗によるトルクは回転数の 2 乗に比例し、回転を減衰させる効果は回転数に比例して強くなる。このため、モータの時定数 $T$ は回転数が低いほど長くなる。

したがって、諸元から計算した $b=1/I_{xx}$ と $T=0.020$ s は設計の初期値にすぎない。実機の値は、ホバリング中の飛行ログから同定して確かめる（第 2 週）。むだ時間 $L$ には、制御周期（2.5 ms）ごとに指令を保持することによる遅れ（周期の半分、約 1.25 ms）が含まれる。

### 諸元からの b, T, L

| 項目 | 計算 | 値 |
|------|------|-----|
| $I_{xx}$ | 諸元 | $1.15\times10^{-5}$ kg·m² |
| $b$ | $1/I_{xx}$ | $8.70\times10^{4}$ 1/(kg·m²) |
| $T$ | 設計の初期値（`sf sysid rate-tune --from-specs` が使う値） | 0.020 s |
| $L$ | 同上 | 0.005 s |

### PID 制御器

ファームウェアの角速度制御器は、不完全微分（微分のあとに 1 次のローパスフィルタを付けたもの）を含む次の形である。

$$C(s)=K_p\left(1+\frac{1}{T_i s}+\frac{T_d s}{0.125\,T_d s+1}\right)$$

$K_p$ は N·m·s/rad、$T_i$, $T_d$ は秒である。ロール軸の既定値は $K_p=1.0\times10^{-3}$、$T_i=0.7$ s、$T_d=0.002$ s である（`firmware/vehicle/components/sf_core/params.cpp` の `rate.roll.kp`, `rate.roll.ti`, `rate.roll.td`）。

### 一巡伝達関数の手計算と余裕の読み取り

角周波数 $\omega$ [rad/s] ごとに、次の式で計算する。

プラント:

$$|G(j\omega)|=\frac{b}{\omega\sqrt{1+(\omega T)^2}},\qquad \angle G(j\omega)=-90^\circ-\arctan(\omega T)-\frac{180^\circ}{\pi}\,\omega L$$

制御器（$\eta=0.125$）。$C(j\omega)=K_p(A+jB)$ と書くと、

$$A=1+\frac{\eta\,\omega^2T_d^2}{1+(\eta\omega T_d)^2},\qquad B=\frac{\omega T_d}{1+(\eta\omega T_d)^2}-\frac{1}{\omega T_i}$$

$$|C(j\omega)|=K_p\sqrt{A^2+B^2},\qquad \angle C(j\omega)=\arctan\frac{B}{A}$$

一巡伝達関数は、ゲインが積、位相が和になる。

$$|CG|=|C|\,|G|,\qquad 20\log_{10}|CG|\ [\mathrm{dB}],\qquad \angle CG=\angle C+\angle G$$

計算例として、既定ゲインと諸元のプラントについて $\omega=25$ rad/s の値を示す。

| 量 | 値 |
|----|-----|
| $\|C\|$ | $1.000\times10^{-3}$ |
| $\angle C$ | $-0.4^\circ$ |
| $\|G\|$ | $3.906\times10^{3}$ |
| $\angle G$ | $-123.7^\circ$ |
| $\|CG\|$ | 3.907（11.8 dB） |
| $\angle CG$ | $-124.1^\circ$ |

### 内挿による交差周波数と余裕の求め方

ゲイン交差周波数 $\omega_c$ と位相交差周波数 $\omega_{180}$ は、計算した点の間を内挿して求める。本科目の全文書で、次の方法に統一する。横軸は $\log_{10}\omega$、縦軸はゲイン [dB] と位相 [deg] とし、隣り合う 2 点の間を直線で結ぶ（片対数方眼紙にそのまま描いた折れ線を読むことと同じである）。

1. $\|CG\|$ が 0 dB をまたぐ隣り合う 2 点 $(\omega_1, g_1, \phi_1)$, $(\omega_2, g_2, \phi_2)$ を選ぶ（$g_1>0>g_2$、$g$ は dB、$\phi$ は $\angle CG$ [deg]）。
2. $f=g_1/(g_1-g_2)$ とおくと、$\log_{10}\omega_c=\log_{10}\omega_1+f(\log_{10}\omega_2-\log_{10}\omega_1)$ で $\omega_c$ が求まる。
3. 位相も同じ $f$ で $\phi_c=\phi_1+f(\phi_2-\phi_1)$ と内挿し、$\mathrm{PM}=180^\circ+\phi_c$ とする。
4. $\omega_{180}$ は、位相が $-180^\circ$ をまたぐ 2 点で、$f=(-180-\phi_1)/(\phi_2-\phi_1)$ を使って同様に内挿する。ゲインは $g=g_1+f(g_2-g_1)$ と内挿し、$\mathrm{GM}=-g$ [dB] とする。

交差周波数の近くに計算点を置くほど、内挿の誤差は小さくなる。

## 4. 使用機材

| 機材 | 備考 |
|------|------|
| StampFly 機体 1 台 | 標準の `firmware/vehicle` を書き込み済み |
| 送信機 1 台 | 機体とペアリング済み（ペアリングの手順は `docs/guides/controller.md` の 7 章） |
| 電池（満充電） | 本日は 1 本で足りる |
| PC 1 台 | `sf` コマンドが動く環境。リポジトリのフォルダで端末（コマンドを入力する画面）を開く |
| 片対数方眼紙または表計算ソフト、関数電卓 | 手計算とボード線図用 |

## 5. 安全上の注意

| 項目 | 内容 |
|------|------|
| 飛行エリア | 2 m × 2 m 以上、障害物なし。床は柔らかいマットなど。機体の真上に顔を出さない |
| プロペラ | プロペラとプロペラガードに損傷がないことを飛行のたびに確認する。長い髪はまとめる |
| 電池 | 残量が 30% 以下では飛行しない。本実験では 80% 以上のものを使う。充電中は目を離さない |
| 緊急停止 | 下の対応表に従う。送信機の DISARM（モータを止める操作）と、PC の端末での `sf emergency` の 2 つがある。方法を班全員で確認してから飛ばす |
| 役割 | 操縦者、緊急停止の担当者（端末 2 に `sf emergency` を入力し、Enter を押さずに待機）、記録係を決める |
| 事故 | 即座に緊急停止し、電池を外し、教員に報告する |

### 異常時の対応表

機体の動きに応じて、操作を使い分ける。`sf emergency` は空中でも全モータを即座に止めるので、機体は落下する。軽い異常では、着陸させる操作を先に選ぶ。

| 状況 | 操作 | 機体の動作 |
|------|------|-----------|
| 軽い異常: 機体が揺れる、高い音がする。ただし高さがほぼ保たれ、傾きが増え続けない | 送信機の DISARM を 1 回（ALT HOLD 中の DISARM は自動着陸になる） | 約 0.3 m/s で緩降下し、接地で止まる |
| 傾きが増え続ける、高さが保てない、操縦できない | 端末 2 で `sf emergency`、または送信機の DISARM を続けて 2 回（着陸中にもう 1 回 DISARM すると即停止になる） | 全モータが即座に止まり、機体は落下する。床は柔らかいマットにしておく |

## 6. 実験手順

各手順の「正しい表示」を確認しながら進める。表示が異なるときは、先へ進まず教員に相談する。

### 手順 0 端末の準備

端末（コマンドを入力する画面）を 2 つ開く。端末 1 はログの取得に使い、取得の間は占有される。端末 2 は緊急停止用に空けておく。

各端末で、リポジトリのフォルダへ移動し、開発環境を有効にする。端末を新しく開くたびに実行する（`README.md` の「開発環境を有効化」）。

```bash
source setup_env.sh
```

Windows のコマンドプロンプトでは `setup_env.bat` を実行する。

正しい表示: 続けて `sf version` を実行すると、バージョンが表示される。

端末 2 には、緊急停止のコマンドを入力しておく。Enter は押さない。

```bash
sf emergency
```

### 手順 1 飛行前の安全確認

`docs/guides/safety.md` の飛行前チェックリスト（プロペラガード、プロペラ、電池、飛行エリア、周囲の人、WiFi、緊急停止方法）を班で確認し、記録表 1 に記入する。

### 手順 2 環境の確認

端末で次を実行する。`sf doctor` は、開発環境（Python、ESP-IDF、リポジトリの構成）に問題がないかを診断するコマンドである。

```bash
sf doctor
```

この実験は、ファームウェアのビルド環境（ESP-IDF）を使わない。そのため、次の表示になっていればよい。

| 最後の表示 | 判断 |
|-----------|------|
| `All checks passed!` | そのまま進む |
| `Environment has warnings but should work.` | 警告（`[WARN]`）の内容が下の「進んでよい警告」だけなら進む |
| `Environment has critical issues. Please fix before proceeding.` | 進まない。内容を記録表 1 に書き、教員に見せる |

進んでよい警告: ESP-IDF が見つからない、ファームウェアの `sdkconfig` が既定と一致しない、Chrome や ffmpeg が見つからない（`sf log video` 用）、`hid` や hidapi が使えない（ジョイスティック用）、表示ウィンドウ（matplotlib の GUI）が使えず図が画像ファイルになる、レッスンの一覧（マニフェスト）の警告、WSL2 の `usbipd-win` の警告。Windows の SILS 用ツールチェーン（MinGW-w64）の警告は、手順 6 の SILS で必要になるので、教員に相談する。

進んではいけない場合: `Missing package: …`（`numpy`、`matplotlib` など必要なパッケージの不足）、または `error(s)` の表示（Python のバージョン不足、必要なフォルダの欠落）。いずれも教員に見せる。警告の内容は記録表 1 に書く。

### 手順 3 機体の起動と接続

1. 機体の電源を入れ、水平な床に置く。校正（センサの基準合わせ）の間は動かさない。校正は静止した状態の 2.5 秒分のデータを平均する処理で、動かすとやり直しになる。本体の LED がマゼンタの低速点滅の間が校正中で、緑の常灯になり、ブザーが「ピッ」を 3 回鳴らしたら完了である（`firmware/vehicle/docs/operation_manual.md`）。起動から完了までの所要時間は〔未確認: 実機での計測値〕。LED が赤の低速点滅のときは、機体が傾いている。持ち上げて水平な床に置き直す。
2. 送信機の電源を入れる。
3. PC の WiFi を、機体のアクセスポイント（SSID は `StampFly-XXYY`、XXYY は機体ごとの識別子。教員が班ごとに指定する）に接続する。パスワードは教員から伝える。
4. 次を実行する。

```bash
sf battery
```

正しい表示: 電池残量が百分率の数値（例 `87`）で出る。80 以上であることを記録表 1 に書く。`sf battery` は電圧ではなく百分率を返す（3.3 V が 0%、4.2 V が 100% の線形換算）。

### 手順 4 送信機での手動ホバー（ログ取得つき）

1. 端末 1 で、ログの保存先を作ってから取得を始める。端末 1 は取得が終わるまで占有されるので、緊急停止は端末 2 の `sf emergency`（手順 0）で行う。`sf log wifi` は、機体からテレメトリ（飛行中の測定値）を UDP（WiFi 上の通信方式）で受け取り、ログ一式（信号ごとのデータをまとめた `.sflog.zip` ファイル）として保存するコマンドである。

```bash
mkdir -p logs
sf log wifi -d 60 -o logs/lab1_hover
```

正しい表示: 60 秒間の取得が始まる。60 秒のうちに離陸・ホバー・着陸まで終える。

2. 送信機で飛行モードを選ぶ（`docs/guides/controller.md` の 4 章・9 章）。
   - 画面の上から 3 番目の行でスティックモードを確認する。既定は `Mode 2` で、左スティックが上下でスロットル（推力）、左右でヨー（機首方位）、右スティックがロールとピッチである。`Mode 3` のときは左右が入れ替わる。以下は `Mode 2` で書く。
   - 左上の黄色いボタンを押すたびに、高度モードが `-Mnual ALT-`（手動高度）、`-Auto ALT-`（ALT HOLD: 高度を自動で保持する）、`-Pos HOLD-`（POS HOLD: 位置を自動で保持する）の順に切り替わる。今回は ALT HOLD にする。画面の上から 5 番目の行が `-Auto ALT-` になれば正しい。起動直後の表示は〔未確認: 送信機を入れ直したときの初期表示〕。
   - 右上の黄色いボタンで、制御モードを `-STABILIZE-` にする（上から 6 番目の行）。`-ACRO-` は使わない。
3. 操縦者が ARM する。ARM とは、モータを回せる状態にする操作である。`Mode 2` では、左スティック（スロットル側）を押し込むと ARM と DISARM が切り替わる。押し込む前に、すべてのスティックが中立（左スティックのスロットルは中央）であることを確かめる。

正しい表示: ブザーが鳴り、ALT HOLD で ARM すると機体は自動で離陸して高さ約 0.5 m で止まる（`firmware/vehicle/docs/operation_manual.md`）。

4. スティックを中立にして約 30 秒ホバリングさせる。余裕があれば、右スティックを左右に少し倒して戻し、ロール軸に機体が傾いて戻るのを観察する。異常があれば、安全上の注意の対応表に従う。
5. 着陸させる。左スティックをもう一度押し込む（DISARM）と、ALT HOLD の飛行中は自動着陸（緩降下）になる。

正しい表示: 機体が接地して、モータが止まる。

6. 端末 1 の取得が終わるまで待つ。

正しい表示: `Saved: logs/lab1_hover.sflog.zip` のような保存の表示が出る。保存の直後にログの構造の検査が自動で行われ、異常があればエラーとして出る。

### 手順 5 ログの確認

```bash
sf log info logs/lab1_hover
sf log viz logs/lab1_hover
```

`sf log info` は、ログ一式の概要と、信号ごとの行数・実測レートを表示する。`sf log viz` は、信号をグラフにする。

正しい表示: `sf log info` で、400 Hz の信号（`imu` など）の実測レートが公称に近い。`sf log viz` のグラフに「Roll Rate」（ロール角速度の実測と目標値、単位 deg/s）と「Battery Status」（電池電圧、単位 V）のパネルがある。

グラフの見方を次に確認し、記録表 2 に記入する。

- Roll Rate: ホバリング中のロール角速度の振れ幅（ピークの大きさ）を deg/s で読む。
- Battery Status: 離陸前と着陸後の電池電圧を V で読む。

表示ウィンドウが開かない環境では、ログ一式の隣に画像ファイル（`.png`）が保存される。範囲を絞るには `--time-range 開始秒 終了秒` を付ける。

### 手順 6 SILS での予習

SILS では実機を使わない。ファームウェアをビルド（実行ファイルにすること）し、シナリオ（シミュレータへの入力を時刻順に書いたテキストファイル、`.scn`）を実行する。`simulator/sils/scenarios/sysid_rate.scn` は、機体が自動離陸してホバリングし、ロール軸にチャープ加振（1→25 Hz、振幅 25 deg/s、4 s）を加えて着陸するシナリオである。SILS では `sf log wifi` と `sf sysid rate-excite` は使えず、加振はシナリオに書かれている。

```bash
sf sils build -y
sf sils scenario simulator/sils/scenarios/sysid_rate.scn --target vehicle --duration 32000000
```

`--duration` はシミュレーション時間をマイクロ秒で指定する（32000000 は 32 秒）。

正しい表示: エラーなく終了し、`simulator/sils/viz/out_scn_sysid_rate/` に `sils_sysid_rate_<日時>.sflog.zip` というログ一式ができる。次で確認する。

```bash
ls simulator/sils/viz/out_scn_sysid_rate/
```

次に、できたログ一式を同定にかける（`<日時>` は実際のファイル名に置き換える）。

```bash
sf sysid rate-fit simulator/sils/viz/out_scn_sysid_rate/sils_sysid_rate_<日時>.sflog.zip --axis roll --f-lo 1 --f-hi 25 --plot-output bode.png -o fit.json
sf sysid rate-tune --fit fit.json --wc 25 --pm 60
```

正しい表示: `rate-fit` が `b=… 1/(kg m^2)`、`T=… ms (motor lag)   L=… ms (dead time)   coherence=…` の各行を出し、`bode.png`（ボード線図）と `fit.json` ができる。`rate-tune` が `PID: kp=…  ti=…  td=…` と `verified: wc=…` の行を出す。値を記録表 4 に書く。`rate-tune` が出す `param save` の行は、SILS でも実機でも入力しない。

この予習の目的は、第 2 週の手順に慣れることである。SILS の同定値の解釈は、手順の後の考察課題で扱う。

このシナリオのチャープは 4 s である。第 2 週の実機の本測定は 10 s で行う。SILS にはセンサの雑音がないので、4 s でも当てはめが安定する。ただし、どちらの場合も、取得したログは切り出さずに全区間を `rate-fit` に渡す（チャープの区間だけを短く切り出すと、同定値が大きく変わる）。

### 手順 7 既定ゲインの手計算とボード線図

理論の式を使い、記録表 3 の各角周波数について計算する。計算には、既定ゲイン（$K_p=1.0\times10^{-3}$、$T_i=0.7$ s、$T_d=0.002$ s）と、諸元のプラント（$b=8.70\times10^{4}$、$T=0.020$ s、$L=0.005$ s）を使う。計算した値を、片対数方眼紙または表計算ソフトにゲイン線図（dB）と位相線図（deg）として描く。

## 7. 記録表

### 記録表 1 安全確認と環境

| 項目 | 記入 |
|------|------|
| 班の番号・氏名 | |
| 日付、機体の識別子（XXYY） | |
| プロペラガード・プロペラの損傷なし | |
| 飛行エリアの確保、周囲に人なし | |
| 緊急停止の方法を確認（担当者名） | |
| `sf doctor` の結果（`All checks passed!` か。警告の内容） | |
| `sf battery` の値（%） | |

### 記録表 2 手動ホバーのログ

| 項目 | 記入 |
|------|------|
| ログのファイル名 | |
| ホバリング中のロール角速度の振れ幅 [deg/s] | |
| 離陸前の電池電圧 [V] | |
| 着陸後の電池電圧 [V] | |

### 記録表 3 一巡伝達関数の手計算（既定ゲイン、諸元のプラント）

| $\omega$ [rad/s] | $\|C\|$ | $\angle C$ [deg] | $\|G\|$ | $\angle G$ [deg] | $\|CG\|$ [dB] | $\angle CG$ [deg] |
|------|------|------|------|------|------|------|
| 5 | | | | | | |
| 10 | | | | | | |
| 25 | | | | | | |
| 50 | | | | | | |
| 60 | | | | | | |
| 70 | | | | | | |
| 100 | | | | | | |
| 120 | | | | | | |
| 130 | | | | | | |
| 200 | | | | | | |

### 記録表 4 SILS の予習

| 項目 | 記入 |
|------|------|
| ログ一式のファイル名 | |
| $b$ [1/(kg·m²)] | |
| $T$ [ms] | |
| $L$ [ms] | |
| コヒーレンス | |
| `rate-tune` の $K_p$, $T_i$, $T_d$ | |

## 8. 解析と考察の課題

1. 記録表 3 をもとに、ゲイン線図と位相線図を描け。
2. 記録表 3 から、ゲイン交差周波数 $\omega_c$、そこでの位相余裕 PM、位相が $-180^\circ$ となる角周波数 $\omega_{180}$ でのゲイン余裕 GM を、理論の内挿の方法（$\log\omega$ に対する dB と deg の線形内挿）で求めよ。$\omega_c$ は 60 と 70 rad/s の間、$\omega_{180}$ は 120 と 130 rad/s の間にある。図からも読み取り、内挿の結果と比べよ。
3. 既定ゲインでの PM と GM を、一般的な設計の目安（PM が 45° から 60°、GM が 6 dB 以上）と比べ、どちらの余裕が小さいか述べよ。PM が小さいときにステップ応答にどのような特徴が出るか。
4. 手動ホバーのログから、ホバリング中のロール角速度の振れ幅を読み取り、記録表 2 に記入した値の意味（制御が行っていること）を述べよ。
5. 電池電圧は、離陸前と着陸後でどれだけ変わったか。電圧の低下は、前掲の理論に従い $b$ と $T$ にどう影響すると考えられるか。
6. SILS で同定した $b$ は、$1/I_{xx}=8.70\times10^{4}$ の何倍か。なぜ 1 倍にならないのか、理論の $b=c/I_{xx}$ をもとに考察せよ。同様に、同定した $T$ が 0.020 s と違う理由を、動作点（モータの回転数）の観点から述べよ。
7. 手動ホバーの飛行ログに、第 2 週の同定に使える情報（目標値に加えた励振）は入っているか。理由とともに答えよ。

## 9. 報告書に書くこと

第 3 週のあとにまとめて提出する報告書の、第 1 週の部分に次を書く。報告書全体の要求は [`lab3_design_validation.md`](lab3_design_validation.md) の 9 章を参照すること。

| 項目 | 内容 |
|------|------|
| ブロック線図とモデルの導出 | 剛体・モータ・むだ時間の 3 要素の説明、$b, T, L$ の単位 |
| 諸元から計算した値 | $b, T, L$ の値と、$T, L$ が設計の初期値であること |
| 手計算の結果 | 記録表 3、ボード線図、読み取った $\omega_c$, PM, GM |
| 既定ゲインの評価 | 課題 3 の考察 |
| 手動ホバーの記録 | 記録表 2、ログの図（Roll Rate、Battery Status）の貼り付け |
| SILS の予習 | 記録表 4、課題 6 の考察 |

---

<a id="english"></a>

## 1. Objectives

1. Learn the safety procedures for the experiment, and check that the environment (the `sf` command) and the vehicle are ready to use.
2. Hover the vehicle by hand with the controller (hovering means holding its position in the air), record a flight log with `sf log wifi`, and check it with `sf log viz`.
3. Draw the block diagram of the angular-rate control loop, and derive the plant model $G(s)=b\,e^{-Ls}/\bigl(s(Ts+1)\bigr)$ from the physics.
4. Calculate $b, T, L$ from the specifications. For the default firmware gains, calculate by hand the gain and phase of the loop transfer function $C(j\omega)G(j\omega)$, and draw them as a Bode plot.
5. Use SILS (Software In the Loop Simulation: a simulation that runs the vehicle firmware on a PC) to become familiar with the identification procedure of Week 2.

## 2. Pre-lab Questions

Prepare answers to the following questions before the experiment.

| Question | Content |
|----------|---------|
| Pre-lab 1 | Write the rotational motion of a rigid body about the roll axis, $I_{xx}\dot\omega = \tau$, as a transfer function from the torque $\tau$ [N·m] to the roll angular rate $\omega$ [rad/s]. Where is the pole? |
| Pre-lab 2 | For the first-order lag $1/(Ts+1)$ with time constant $T$ and the dead time $e^{-Ls}$ with dead time $L$, write the gain and the phase as expressions of $\omega$. |
| Pre-lab 3 | Define the phase margin and the gain margin. What feature appears in the step response when PM is small? |
| Pre-lab 4 | Read `docs/guides/safety.md`, and list the emergency stop methods and the items of the pre-flight checklist. |
| Pre-lab 5 | Read "Theory" in this text, and copy the equations used in the hand calculation into your own notebook. |

## 3. Theory

### Block Diagram of the Angular-Rate Control Loop

The innermost control loop of StampFly makes the roll angular rate, measured by the gyro (angular rate sensor), follow its reference. The block diagram is shown below.

```text
   r            +      e             u                        ω
  ───────────────▶(○)────────▶┌────────┐───────▶┌───────────────┐────●──────▶
                   ▲          │  C(s)  │        │   b e^(-Ls)   │    │
                   │ −        └────────┘        │ ───────────── │    │
                   │                            │  s (T s + 1)  │    │
                   │                            └───────────────┘    │
                   └─────────────────────────────────────────────────┘
```

| Signal | Meaning | Unit |
|--------|---------|------|
| $r$ | Reference of the roll angular rate | rad/s |
| $e$ | Error $r-\omega$ | rad/s |
| $u$ | Torque command about the roll axis | N·m |
| $\omega$ | Roll angular rate (gyro measurement) | rad/s |

$C(s)$ is the PID controller, and $G(s)$ is the plant (the controlled system). In this experiment, we add an identification signal to the reference $r$, which is given by the higher-level control of the vehicle (the outer loops that hold attitude and position), and measure $G(s)$.

### Derivation of the Plant

The plant is a series connection of three elements.

1. **Rotation of a rigid body**: Let $I_{xx}$ [kg·m²] be the moment of inertia about the roll axis. Then $I_{xx}\dot\omega=\tau$ holds between it and the torque $\tau$ [N·m]. The transfer function is $1/(I_{xx}s)$, which has a pole at the origin (an integrator).
2. **First-order lag of the motor**: The thrust response of the motor (including the propeller) to the command is approximated by a first-order lag $1/(Ts+1)$ with time constant $T$ [s].
3. **Dead time**: The delay from the sensor measurement to the drive output is represented by the dead time $e^{-Ls}$ with dead time $L$ [s].

Connecting them in series, the transfer function from the torque command $u$ to the roll angular rate $\omega$ is

$$G(s)=\frac{b\,e^{-Ls}}{s\,(T s+1)}$$

$b$ is the gain from the torque command to the angular acceleration. Its unit is 1/(kg·m²). If the motor output is as the firmware assumes, $b=1/I_{xx}$.

### b and T Change with the Operating Point

The motors of the real vehicle and of the simulator do not exactly match the motor curve (the relation between duty and thrust) that the firmware assumes. So, besides $I_{xx}$, $b$ contains a coefficient $c$, as follows.

$$b=\frac{c}{I_{xx}},\qquad c=\frac{\text{actual slope of thrust versus duty of the motor and propeller}}{\text{slope assumed by the firmware motor curve}}$$

$c$ changes with the hovering operating point (the motor duty and the battery voltage). When the battery voltage is low, the rotation speed drops even at the same duty, and $c$ changes as well. The aerodynamic drag torque of the propeller is proportional to the square of the rotation speed, so its damping effect grows in proportion to the speed. For this reason, the motor time constant $T$ is longer when the rotation speed is lower.

Therefore, $b=1/I_{xx}$ and $T=0.020$ s calculated from the specifications are only initial values for the design. Check the values of the real vehicle by identifying them from the flight log taken in hover (Week 2). The dead time $L$ includes the delay caused by holding the command for each control period (2.5 ms), which is half of the period, about 1.25 ms.

### b, T, L from the Specifications

| Item | Calculation | Value |
|------|-------------|-------|
| $I_{xx}$ | Specification | $1.15\times10^{-5}$ kg·m² |
| $b$ | $1/I_{xx}$ | $8.70\times10^{4}$ 1/(kg·m²) |
| $T$ | Initial design value (the value used by `sf sysid rate-tune --from-specs`) | 0.020 s |
| $L$ | Same as above | 0.005 s |

### PID Controller

The angular-rate controller in the firmware has the following form, which includes an imperfect derivative (a derivative followed by a first-order low-pass filter).

$$C(s)=K_p\left(1+\frac{1}{T_i s}+\frac{T_d s}{0.125\,T_d s+1}\right)$$

$K_p$ is in N·m·s/rad, and $T_i$, $T_d$ are in seconds. The default values for the roll axis are $K_p=1.0\times10^{-3}$, $T_i=0.7$ s, and $T_d=0.002$ s (`rate.roll.kp`, `rate.roll.ti`, `rate.roll.td` in `firmware/vehicle/components/sf_core/params.cpp`).

### Hand Calculation of the Loop Transfer Function and Reading the Margins

For each angular frequency $\omega$ [rad/s], calculate with the following equations.

Plant:

$$|G(j\omega)|=\frac{b}{\omega\sqrt{1+(\omega T)^2}},\qquad \angle G(j\omega)=-90^\circ-\arctan(\omega T)-\frac{180^\circ}{\pi}\,\omega L$$

Controller ($\eta=0.125$). Write $C(j\omega)=K_p(A+jB)$. Then

$$A=1+\frac{\eta\,\omega^2T_d^2}{1+(\eta\omega T_d)^2},\qquad B=\frac{\omega T_d}{1+(\eta\omega T_d)^2}-\frac{1}{\omega T_i}$$

$$|C(j\omega)|=K_p\sqrt{A^2+B^2},\qquad \angle C(j\omega)=\arctan\frac{B}{A}$$

For the loop transfer function, the gains multiply and the phases add.

$$|CG|=|C|\,|G|,\qquad 20\log_{10}|CG|\ [\mathrm{dB}],\qquad \angle CG=\angle C+\angle G$$

As a worked example, the values at $\omega=25$ rad/s for the default gains and the plant from the specifications are shown below.

| Quantity | Value |
|----------|-------|
| $\|C\|$ | $1.000\times10^{-3}$ |
| $\angle C$ | $-0.4^\circ$ |
| $\|G\|$ | $3.906\times10^{3}$ |
| $\angle G$ | $-123.7^\circ$ |
| $\|CG\|$ | 3.907 (11.8 dB) |
| $\angle CG$ | $-124.1^\circ$ |

### Finding the Crossover Frequencies and Margins by Interpolation

Find the gain crossover frequency $\omega_c$ and the phase crossover frequency $\omega_{180}$ by interpolating between the calculated points. All documents of this course use the following method. Take $\log_{10}\omega$ on the horizontal axis, and the gain [dB] and the phase [deg] on the vertical axis. Connect each pair of adjacent points with a straight line. This is the same as reading the broken line drawn directly on semi-log graph paper.

1. Choose two adjacent points $(\omega_1, g_1, \phi_1)$, $(\omega_2, g_2, \phi_2)$ between which $\|CG\|$ crosses 0 dB ($g_1>0>g_2$, where $g$ is in dB and $\phi$ is $\angle CG$ in deg).
2. Let $f=g_1/(g_1-g_2)$. Then $\omega_c$ is given by $\log_{10}\omega_c=\log_{10}\omega_1+f(\log_{10}\omega_2-\log_{10}\omega_1)$.
3. Interpolate the phase with the same $f$ as $\phi_c=\phi_1+f(\phi_2-\phi_1)$, and let $\mathrm{PM}=180^\circ+\phi_c$.
4. For $\omega_{180}$, take the two points between which the phase crosses $-180^\circ$, and interpolate in the same way using $f=(-180-\phi_1)/(\phi_2-\phi_1)$. Interpolate the gain as $g=g_1+f(g_2-g_1)$, and let $\mathrm{GM}=-g$ [dB].

The closer the calculation points are to the crossover frequency, the smaller the interpolation error is.

## 4. Equipment

| Equipment | Notes |
|-----------|-------|
| 1 StampFly vehicle | Standard `firmware/vehicle` already flashed |
| 1 controller | Paired with the vehicle (for the pairing procedure, see chapter 7 of `docs/guides/controller.md`) |
| Battery (fully charged) | One is enough for today |
| 1 PC | An environment where the `sf` command runs. Open a terminal (a screen to type commands) in the repository folder |
| Semi-log graph paper or spreadsheet software, scientific calculator | For the hand calculation and the Bode plot |

## 5. Safety Precautions

| Item | Content |
|------|---------|
| Flight area | At least 2 m × 2 m, with no obstacles. The floor should be soft, such as a mat. Do not put your face above the vehicle |
| Propellers | Check that the propellers and the propeller guards are not damaged before every flight. Tie back long hair |
| Battery | Do not fly with 30% or less remaining. In this experiment, use a battery at 80% or more. Do not leave a battery unattended while charging |
| Emergency stop | Follow the table below. There are two ways: DISARM on the controller (the operation that stops the motors) and `sf emergency` in the terminal on the PC. The whole group confirms the methods before flying |
| Roles | Decide the pilot, the emergency-stop operator (types `sf emergency` in terminal 2 and waits without pressing Enter), and the recorder |
| Accident | Stop the vehicle at once with an emergency stop, remove the battery, and report to the instructor |

### Response Table for Abnormal Situations

Use different operations according to the motion of the vehicle. `sf emergency` stops all motors immediately even in the air, so the vehicle falls. For a minor abnormality, choose the operation that lands the vehicle first.

| Situation | Operation | Vehicle behavior |
|-----------|-----------|------------------|
| Minor abnormality: the vehicle shakes or makes a high-pitched sound, but the altitude is almost kept and the tilt does not keep growing | Press DISARM on the controller once (DISARM during ALT HOLD starts an automatic landing) | It descends gently at about 0.3 m/s and stops on touchdown |
| The tilt keeps growing, the altitude cannot be kept, or the vehicle cannot be controlled | Type `sf emergency` in terminal 2, or press DISARM on the controller twice in a row (pressing DISARM once more during landing stops the motors immediately) | All motors stop immediately and the vehicle falls. Keep a soft mat on the floor |

## 6. Procedure

Proceed while checking the "Expected output" of each step. If the display differs, do not go on, and ask the instructor.

### Step 0 Prepare the Terminals

Open two terminals (screens to type commands). Terminal 1 is used to record the log and stays occupied during recording. Keep terminal 2 free for the emergency stop.

In each terminal, move to the repository folder and activate the development environment. Do this every time you open a new terminal ("Activate the development environment" in `README.md`).

```bash
source setup_env.sh
```

In the Windows Command Prompt, run `setup_env.bat`.

Expected output: when you then run `sf version`, the version is displayed.

In terminal 2, type the emergency stop command in advance. Do not press Enter.

```bash
sf emergency
```

### Step 1 Pre-flight Safety Check

As a group, go through the pre-flight checklist in `docs/guides/safety.md` (propeller guards, propellers, battery, flight area, people nearby, WiFi, emergency stop method), and fill in record sheet 1.

### Step 2 Check the Environment

Run the following in the terminal. `sf doctor` is a command that diagnoses whether the development environment (Python, ESP-IDF, the repository layout) has any problem.

```bash
sf doctor
```

This experiment does not use the firmware build environment (ESP-IDF). So the following displays are acceptable.

| Last message | Decision |
|--------------|----------|
| `All checks passed!` | Go on as it is |
| `Environment has warnings but should work.` | Go on if the warnings (`[WARN]`) are only those in "Warnings you may ignore" below |
| `Environment has critical issues. Please fix before proceeding.` | Do not go on. Write the content in record sheet 1 and show it to the instructor |

Warnings you may ignore: ESP-IDF is not found; the firmware `sdkconfig` does not match the default; Chrome or ffmpeg is not found (for `sf log video`); `hid` or hidapi is not available (for the joystick); the display window (the matplotlib GUI) is not available and figures become image files; warnings about the lesson list (manifest); the `usbipd-win` warning on WSL2. For a warning about the Windows SILS toolchain (MinGW-w64), ask the instructor, because it is needed for SILS in Step 6.

Cases where you must not go on: `Missing package: …` (a missing required package such as `numpy` or `matplotlib`), or an `error(s)` message (an old Python version, or a missing required folder). Show either one to the instructor. Write the content of the warnings in record sheet 1.

### Step 3 Start the Vehicle and Connect

1. Turn on the vehicle and put it on a level floor. Do not move it during calibration (aligning the sensor reference). Calibration averages 2.5 s of data taken while the vehicle is still, and moving it makes the vehicle start over. While the LED on the body blinks slowly in magenta, calibration is running. When the LED turns steady green and the buzzer beeps three times, calibration is complete (`firmware/vehicle/docs/operation_manual.md`). The time from power-on to completion is [Unverified: a measured value on the real vehicle]. When the LED blinks slowly in red, the vehicle is tilted. Lift it and put it on a level floor again.
2. Turn on the controller.
3. Connect the WiFi of the PC to the access point of the vehicle (the SSID is `StampFly-XXYY`, where XXYY is an identifier of each vehicle. The instructor specifies it for each group). The instructor will tell you the password.
4. Run the following.

```bash
sf battery
```

Expected output: the remaining battery is shown as a percentage (for example `87`). Write in record sheet 1 that it is 80 or more. `sf battery` returns a percentage, not a voltage (a linear conversion where 3.3 V is 0% and 4.2 V is 100%).

### Step 4 Manual Hover with the Controller (with Log Recording)

1. In terminal 1, create the folder for the log and then start recording. Terminal 1 stays occupied until recording finishes, so perform the emergency stop with `sf emergency` in terminal 2 (Step 0). `sf log wifi` is a command that receives telemetry (measured values during flight) from the vehicle over UDP (a communication method on WiFi) and saves it as a log bundle (a `.sflog.zip` file that collects the data of each signal).

```bash
mkdir -p logs
sf log wifi -d 60 -o logs/lab1_hover
```

Expected output: a 60-second recording starts. Finish takeoff, hover and landing within the 60 seconds.

2. Select the flight mode on the controller (chapters 4 and 9 of `docs/guides/controller.md`).
   - Check the stick mode on the third line from the top of the screen. The default is `Mode 2`. In it, the left stick controls the throttle (thrust) up and down and the yaw (heading) left and right, and the right stick controls roll and pitch. In `Mode 3`, the left and right are swapped. The text below is written for `Mode 2`.
   - Each time you press the yellow button at the upper left, the altitude mode switches in the order `-Mnual ALT-` (manual altitude), `-Auto ALT-` (ALT HOLD: holds the altitude automatically), `-Pos HOLD-` (POS HOLD: holds the position automatically). This time, choose ALT HOLD. It is correct when the fifth line from the top of the screen shows `-Auto ALT-`. The display right after power-on is [Unverified: the initial display when the controller is turned on again].
   - With the yellow button at the upper right, set the control mode to `-STABILIZE-` (the sixth line from the top). Do not use `-ACRO-`.
3. The pilot performs ARM. ARM is the operation that makes the motors ready to spin. In `Mode 2`, pressing the left stick (the throttle side) toggles between ARM and DISARM. Before pressing it, check that all sticks are at neutral (the throttle of the left stick is at the center).

Expected output: the buzzer sounds. When you ARM in ALT HOLD, the vehicle takes off automatically and stops at a height of about 0.5 m (`firmware/vehicle/docs/operation_manual.md`).

4. Keep the sticks at neutral and hover for about 30 seconds. If you have time, tilt the right stick slightly to the left and right and release it, and observe the vehicle tilt about the roll axis and come back. If anything abnormal happens, follow the response table in the safety precautions.
5. Land the vehicle. Press the left stick once more (DISARM). During ALT HOLD flight, this starts an automatic landing (a gentle descent).

Expected output: the vehicle touches down and the motors stop.

6. Wait until the recording in terminal 1 finishes.

Expected output: a save message such as `Saved: logs/lab1_hover.sflog.zip` appears. Right after saving, a check of the log structure runs automatically, and any problem is shown as an error.

### Step 5 Check the Log

```bash
sf log info logs/lab1_hover
sf log viz logs/lab1_hover
```

`sf log info` shows the overview of the log bundle, and the number of rows and the measured rate of each signal. `sf log viz` plots the signals as graphs.

Expected output: in `sf log info`, the measured rate of the 400 Hz signals (such as `imu`) is close to the nominal rate. The graph of `sf log viz` has the panels "Roll Rate" (the measured roll angular rate and its reference, in deg/s) and "Battery Status" (the battery voltage, in V).

Next, check how to read the graphs, and fill in record sheet 2.

- Roll Rate: read the amplitude (the size of the peaks) of the roll angular rate during hover, in deg/s.
- Battery Status: read the battery voltage before takeoff and after landing, in V.

In an environment where the display window does not open, an image file (`.png`) is saved next to the log bundle. To narrow the range, add `--time-range start_seconds end_seconds`.

### Step 6 SILS Preparation

SILS does not use the real vehicle. Build the firmware (turn it into an executable file) and run a scenario (a text file, `.scn`, that lists the inputs to the simulator in time order). `simulator/sils/scenarios/sysid_rate.scn` is a scenario in which the vehicle takes off automatically, hovers, receives a chirp excitation about the roll axis (1 to 25 Hz, amplitude 25 deg/s, 4 s), and lands. In SILS, `sf log wifi` and `sf sysid rate-excite` cannot be used, and the excitation is written in the scenario.

```bash
sf sils build -y
sf sils scenario simulator/sils/scenarios/sysid_rate.scn --target vehicle --duration 32000000
```

`--duration` specifies the simulation time in microseconds (32000000 is 32 seconds).

Expected output: the run ends without errors, and a log bundle named `sils_sysid_rate_<date-time>.sflog.zip` is created in `simulator/sils/viz/out_scn_sysid_rate/`. Check it with the following.

```bash
ls simulator/sils/viz/out_scn_sysid_rate/
```

Next, run identification on the created log bundle (replace `<date-time>` with the actual file name).

```bash
sf sysid rate-fit simulator/sils/viz/out_scn_sysid_rate/sils_sysid_rate_<date-time>.sflog.zip --axis roll --f-lo 1 --f-hi 25 --plot-output bode.png -o fit.json
sf sysid rate-tune --fit fit.json --wc 25 --pm 60
```

Expected output: `rate-fit` prints the lines `b=… 1/(kg m^2)` and `T=… ms (motor lag)   L=… ms (dead time)   coherence=…`, and creates `bode.png` (the Bode plot) and `fit.json`. `rate-tune` prints the lines `PID: kp=…  ti=…  td=…` and `verified: wc=…`. Write the values in record sheet 4. Do not type the `param save` line that `rate-tune` prints, in SILS or on the real vehicle.

The purpose of this preparation is to become familiar with the procedure of Week 2. The interpretation of the SILS identification values is handled in the discussion questions after the procedure.

The chirp in this scenario is 4 s. The main measurement on the real vehicle in Week 2 is 10 s. SILS has no sensor noise, so the fit is stable even with 4 s. In both cases, however, pass the whole recorded log to `rate-fit` without trimming it (if you cut out only the chirp section to make it shorter, the identified values change a lot).

### Step 7 Hand Calculation for the Default Gains and the Bode Plot

Using the equations in Theory, calculate for each angular frequency in record sheet 3. Use the default gains ($K_p=1.0\times10^{-3}$, $T_i=0.7$ s, $T_d=0.002$ s) and the plant from the specifications ($b=8.70\times10^{4}$, $T=0.020$ s, $L=0.005$ s). Draw the calculated values on semi-log graph paper or in spreadsheet software as a gain plot (dB) and a phase plot (deg).

## 7. Record Sheets

### Record Sheet 1 Safety Check and Environment

| Item | Entry |
|------|-------|
| Group number and names | |
| Date, vehicle identifier (XXYY) | |
| No damage to propeller guards and propellers | |
| Flight area secured, no people nearby | |
| Emergency stop method confirmed (name of the operator) | |
| Result of `sf doctor` (is it `All checks passed!`? Content of the warnings) | |
| Value of `sf battery` (%) | |

### Record Sheet 2 Log of the Manual Hover

| Item | Entry |
|------|-------|
| Log file name | |
| Amplitude of the roll angular rate during hover [deg/s] | |
| Battery voltage before takeoff [V] | |
| Battery voltage after landing [V] | |

### Record Sheet 3 Hand Calculation of the Loop Transfer Function (Default Gains, Plant from the Specifications)

| $\omega$ [rad/s] | $\|C\|$ | $\angle C$ [deg] | $\|G\|$ | $\angle G$ [deg] | $\|CG\|$ [dB] | $\angle CG$ [deg] |
|------|------|------|------|------|------|------|
| 5 | | | | | | |
| 10 | | | | | | |
| 25 | | | | | | |
| 50 | | | | | | |
| 60 | | | | | | |
| 70 | | | | | | |
| 100 | | | | | | |
| 120 | | | | | | |
| 130 | | | | | | |
| 200 | | | | | | |

### Record Sheet 4 SILS Preparation

| Item | Entry |
|------|-------|
| Log bundle file name | |
| $b$ [1/(kg·m²)] | |
| $T$ [ms] | |
| $L$ [ms] | |
| Coherence | |
| $K_p$, $T_i$, $T_d$ from `rate-tune` | |

## 8. Analysis and Discussion Questions

1. Using record sheet 3, draw the gain plot and the phase plot.
2. From record sheet 3, find the gain crossover frequency $\omega_c$, the phase margin PM at that frequency, and the gain margin GM at the angular frequency $\omega_{180}$ where the phase is $-180^\circ$. Use the interpolation method in Theory (linear interpolation of dB and deg against $\log\omega$). $\omega_c$ lies between 60 and 70 rad/s, and $\omega_{180}$ lies between 120 and 130 rad/s. Also read the values from your plot, and compare them with the interpolation results.
3. Compare the PM and GM at the default gains with the usual design guidelines (PM of 45° to 60°, GM of 6 dB or more), and state which margin is smaller. What feature appears in the step response when PM is small?
4. From the manual hover log, read the amplitude of the roll angular rate during hover, and explain the meaning of the value you wrote in record sheet 2 (what the controller is doing).
5. How much did the battery voltage change between before takeoff and after landing? According to the theory above, how is the voltage drop expected to affect $b$ and $T$?
6. How many times $1/I_{xx}=8.70\times10^{4}$ is the $b$ identified in SILS? Why is it not 1 times? Discuss this on the basis of $b=c/I_{xx}$ in the theory. In the same way, explain, from the viewpoint of the operating point (the motor rotation speed), why the identified $T$ differs from 0.020 s.
7. Does the manual hover flight log contain information that can be used for the identification in Week 2 (an excitation added to the reference)? Answer with the reason.

## 9. What to Write in the Report

Write the following in the Week 1 part of the report, which you submit together after Week 3. For the requirements of the whole report, see chapter 9 of [`lab3_design_validation.md`](lab3_design_validation.md).

| Item | Content |
|------|---------|
| Block diagram and derivation of the model | Explanation of the three elements (rigid body, motor, dead time), and the units of $b, T, L$ |
| Values calculated from the specifications | The values of $b, T, L$, and the fact that $T, L$ are initial design values |
| Results of the hand calculation | Record sheet 3, the Bode plot, and the $\omega_c$, PM, GM you read |
| Evaluation of the default gains | Your discussion of question 3 |
| Record of the manual hover | Record sheet 2, and the log figures (Roll Rate, Battery Status) pasted in |
| SILS preparation | Record sheet 4, and your discussion of question 6 |

