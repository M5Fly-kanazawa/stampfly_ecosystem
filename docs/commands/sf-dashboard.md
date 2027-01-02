# sf dashboard

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

機体のコードを変えてから合否を見るまでを、ブラウザの 1 つの画面で行います。確かめるのに機体は要りません。実機と同じファームウェアを PC の中で飛ばす SILS（[説明](../../simulator/sils/README.md)）を使います。合格したコードは、同じ画面から機体に書き込み、実機の飛行も記録できます。

![ダッシュボード。一番上に合否と次にすること、その下に飛行のグラフと条件ごとの値、右にAIに頼む欄](../assets/dashboard.png)

画面は上から、次の順に並んでいます。

- **結論と、次にすること:** 合格か不合格か、何がどれだけ外れたか、次に押すボタン
- **その根拠:** 飛行のグラフと、条件ごとの値。合格の範囲も一緒に出る
- **細部:** 機体への書き込みとつながりの確認、コードの変更、これまでの実行、実行の記録。見出しを押すと開く
- **AI に頼む（右）:** この PC にある AI エージェントに、質問や変更を頼む欄

赤は異常だけに使います。この画面から機体を飛ばすことはできません。

## 2. 構文

```bash
sf dashboard [--port 8770] [--no-browser] [--agent "<コマンド>"]
sf dashboard check <実験> [--target vehicle] [--noise n1]
```

| コマンド | 動作 |
|---|---|
| `sf dashboard` | 画面を開く。止めるときは端末で Ctrl-C |
| `sf dashboard check <実験>` | 同じ確認を端末で 1 回行う。合格なら終了コード 0、不合格は 1、指定の誤りや、ビルドの間にコードが変わったときは 2 |

| オプション | 説明 |
|---|---|
| `--port` | 画面のポート番号（既定 8770） |
| `--no-browser` | ブラウザを開かない。表示されたアドレスを自分で開く |
| `--agent` | 一覧にない AI エージェントを起動するコマンド（3 章の「AI に頼む」を参照） |
| `--target` | `vehicle`（既定）か `apps/<名前>`（[`sf app new`](sf-app.md) で作ったもの） |
| `--noise` | センサのノイズ: `off`、`n0`、`n1`（既定）、`n2` |

## 3. 使い方

1. `sf dashboard` を実行すると、ブラウザに画面が出ます。
2. 一番上で実験を選び、**ビルドして確かめる** を押します。初回は物理シミュレータもビルドするので、数分かかることがあります。
3. 合否と、次にすることが大きく出ます。下のグラフの帯と、表の棒の濃い部分が、合格の範囲です。条件を押すと、その信号のグラフに替わります。
4. コードは、いつものエディタで編集します。保存すると、画面は「まだ確かめていません」に変わります。もう一度 **ビルドして確かめる** を押すと、同じ実験の前の実行と重ねて比べられます。

上の実験の印は、今のコードでの状態です（✓ 合格、✕ 不合格、○ まだ）。

### 実験の書き方

**実験の設定** を押すと、手順と合格の条件を変えられます。対象（機体のファームウェアか自作の app）と、センサのノイズもここで選びます。保存すると、`analysis/experiments/<名前>.json` ができます。

| 項目 | 内容 |
|---|---|
| 手順 | 離陸、待つ、上下・前後・左右への移動、回転、着陸。機体のテキスト API の命令を順に送る |
| 合格の条件 | ある手順の始まりから何秒〜何秒の、高さ・傾き・離陸点からのずれ・速さの、平均・最大・最小が入るべき範囲 |

数値の異常がないこと、離陸したこと、最後に着陸していることは、どの実験でも調べます。合否は、推定値ではなく物理モデルの真値で決めます。

次の範囲を超える実験は、飛ばす前に断ります: 1 回の移動 100 cm、離陸点からの水平距離 1.5 m、高さ 0.2〜1.2 m、1 回の待ち 30 秒、全体 120 秒。

最初から入っている `hover_step` と `square` の合格の条件は、書き方の例です。自分の目的に合わせて変えてください。

### 機体に書き込む

**機体** の見出しを開くと、USB につながっている機器が出ます。

1. USB で見えるだけでは、機体か送信機か分かりません。**中身を調べる** を押すと、中のファームウェアを読んで見分けます。このとき機器は 1 回再起動します。端末だけで調べるときは [`sf devices`](sf-devices.md) です。
2. **今のコードを機体に書き込む** を押すと、機体用にビルドし、相手の中身をもう一度読んで機体だと確かめてから、[`sf flash`](sf-flash.md) で書き込みます。送信機のファームウェアが入った機器には書き込みません。どれかが確かめられなければ、書き込まずに止まります。

- 書き込んだ後は「今のコードを（時刻）に書き込みました」と出ます。これはこの画面の記録です。ほかの方法で書き込んだかもしれないときは、**中身を調べる** で確かめてください。
- 保存してある実験がすべて合格していないコードも書き込めますが、ボタンに「合格を確かめていない」と出ます。
- USB のシリアル番号を読めない機器には、この画面からは書き込めません。取り違えを防げないためです。
- 中身から見分けられない機器（ほかのファームウェアを入れたもの、消去したもの）は、どちらなのかを画面で指定します。自信がなければ、片方の USB ケーブルを抜いて確かめてください。
- 書き込みの途中では止められません。機体の中身が途中までになるためです。
- 送信機への書き込みは、端末で `sf flash controller` を使います。

### Wi-Fi のつながりを確かめる

**つながりを確かめる** を押すと、機体のテレメトリを 3 秒間受け取り、電池の電圧、毎秒の記録の数、欠けたパケットの数を出します。届かないときは、PC が別のネットワークにいる、macOS の許可がない、機体が応えない、のどれかを示します。機体の Wi-Fi は既定では切れているので、先に[一度だけ入れて](../next_step.md#wifi)ください。機体をルータにつないでいるときは、機体の IP アドレスを入れます。

機体がデータを送る相手は 1 つだけです。ほかの PC で `sf log wifi` が飛行を記録している間に押すと、その記録が止まります。同じ PC で記録中のときは、確かめずに知らせます。

### 実機の飛行を記録する

PC を機体の Wi-Fi につなぎ、右上の **飛行を記録** を押します。操縦は、いつもどおり送信機で行います。画面は受け取るだけで、機体を動かしません。

- **飛行を待って記録する:** 一度押せば、飛ぶたびに、離陸の 5 秒以上前から着陸の 3 秒後までを 1 つのファイルに保存し、次の離陸を待ちます。離陸と判定されなくても、モータが 3 秒より長く回れば保存します。終わりは **記録を終える** です。記録の間は、グラフに今の高さが出ます。着陸の後は、画面が「離陸を待っています」に戻ってから飛ばしてください。保存の間に離陸すると、その飛行の初めが欠けます。
- **今から記録する:** 置いたままの機体などを、決めた秒数だけ記録します。

保存すると、グラフ、飛行時間、最大の高さや傾き、電池の最低電圧、届かなかったパケットの割合が出ます。**比べる** で、前の記録や SILS の結果と、離陸の瞬間をそろえて重ねられます。メモは後から直せます。値はどれも機体の推定値で、外から測ったものではありません。飛行時間は機体の判定です。ACRO と STABILIZE では、床に下りてもモータを止める（DISARM）までを飛行とみなすので、止めるまでが 1 つの記録になります。

途中でデータが途切れたときは、そこまでを保存して、機体を呼び直します。PC やダッシュボードが落ちたときの記録は、次に `sf dashboard` を開いたときに復元します。

機体がデータを送る相手は 1 つだけなので、ほかの PC の `sf log wifi` とは同時に使えません。

### AI に頼む

AI エージェントがこの PC に入っていてサインインしてあれば、右の欄から質問や変更を頼めます。不合格のときは、一番上のボタンで原因の調査と直しを頼めます。返事も同じ欄に出て、続けてやり取りできます。各サービスの利用枠を使います。

1. エージェントは、今のコードと、選んだ実験の結果（波形、ファームウェアのログ、前に合格したときからの変更）を読みます。質問なら、答えだけが返ります。
2. コードを変えたときは、ダッシュボードがその版をビルドし、選んだ実験を SILS で飛ばします。不合格なら結果を伝えて、3 回まで直させます。
3. 合否と差分が出ます。読んでから **この変更を採用する** を押すと、手元のコードに入ります。コミットはしません。採用せずに、続けて頼むこともできます。3 回で合格しなかった変更も採用できますが、ボタンに「不合格のまま」と出ます。確かめた後で手元のコードを変えたときは、採用の前にもう一度確かめます。

どのエージェントでも、作業の場所は別の作業ツリー（クローンの隣の `<クローン名>.wt/dashboard-fix`）です。採用するまで、手元のファイルは変わりません。採用できるのは、機体のファームウェア（自作の app が対象なら、その app）の C と C++ のファイルの変更だけです。この作業ツリーは頼むたびに作り直します。手で変えた跡があれば、消さずに止まります。

#### 使えるエージェント

| エージェント | つなぎ方 | コマンドの実行 |
|---|---|---|
| [Claude Code](https://code.claude.com/docs/en/overview) 2.1.248 以降 | 入れてサインインするだけ | できない。ファイルを読む・探す・編集する道具だけで起動する |
| Codex（`codex-acp` が要る）、Gemini CLI、GitHub Copilot CLI、Cursor、OpenCode、goose、Qwen Code、Kimi Code、Mistral Vibe、Cline | 入れてサインインするだけ。[Agent Client Protocol](https://agentclientprotocol.com)（ACP）で話す | 許可を求められたら断る。ただし、許可を求めずに動かすエージェントは止められない |
| そのほか、ACP で話せるもの | `sf dashboard --agent "<起動するコマンド>"` | 同上 |

ACP は、エディタと AI エージェントをつなぐための公開の決まりです。機体をつないだままで使うときや、エージェントに「確認なしで実行」の設定をしているときは、コマンドを動かせない Claude Code を選ぶほうが安全です。どのエージェントでも、変えた C / C++ のコードは、SILS で PC のプログラムとして、あなたが読む前に動きます。

画面を開いた後にエージェントを入れたら、画面を読み込み直してください。

SILS での合格は、その実験の条件を満たしたという意味だけです。採用の前に差分を読み、実機で飛ばす前には `sf sils regression` も行ってください。

## 4. 記録

実行ごとに `logs/dashboard/<日時>_<実験>/` ができ、フライトログ一式（`.sflog.zip`）と結果（`result.json`）が入ります。実機の記録は `<日時>_real/` です。フライトログは `sf log info` などでも読めます。画面に出るのは新しい 200 回分です。古い記録は自動では消えないので、要らなくなったらフォルダごと消してください。

## 5. 注意

- 画面を開けるのは、ダッシュボードを動かしている PC だけです。
- 同時に動かせる処理は 1 つです。止めるときは **止める** を押します。
- 調べた機器の記録（USB のシリアル番号と中身）は、この PC の `logs/dashboard/devices.json` にだけ残ります。
- 試験したコードは、SILS で PC のプログラムとして動きます。信用できないコードは試験しないでください。

---

<a id="english"></a>

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

## 1. Overview

Go from a change in the vehicle code to a verdict on one page in the browser. Checking needs no vehicle: it is done on the SILS ([description](../../simulator/sils/README.md)), which flies the real firmware inside the PC. Code that passed can be flashed to the vehicle from the same page, which also records real flights.

From top to bottom, the page shows:

- **How things stand and what to do next:** passed or failed, what is off and by how much, and the button to press
- **The grounds:** the charts of the flight and the value of each criterion, with its passing range
- **Details:** flashing and checking the connection of the vehicle, code changes, earlier runs, output. Press a heading to open it
- **Ask the AI (right):** ask an AI agent on this PC a question or for a change

Red is used only for what is wrong. This page cannot fly a vehicle.

## 2. Syntax

```bash
sf dashboard [--port 8770] [--no-browser] [--agent "<command>"]
sf dashboard check <experiment> [--target vehicle] [--noise n1]
```

| Command | What it does |
|---|---|
| `sf dashboard` | Opens the page. Press Ctrl-C in the terminal to stop |
| `sf dashboard check <experiment>` | Does the same check once in the terminal. Exit code 0 = passed, 1 = failed, 2 = wrong arguments, or the code changed during the build |

| Option | Description |
|---|---|
| `--port` | Port of the page (default 8770) |
| `--no-browser` | Does not open the browser; open the printed address yourself |
| `--agent` | Command that starts an AI agent missing from the list ([below](#asking-the-ai)) |
| `--target` | `vehicle` (default) or `apps/<name>` (made with [`sf app new`](sf-app.md#english)) |
| `--noise` | Sensor noise: `off`, `n0`, `n1` (default), `n2` |

## 3. Usage

1. Run `sf dashboard`. The page opens in the browser.
2. Choose an experiment at the top and press **Build and check**. The first time also builds the physics simulator and can take minutes.
3. The verdict and the next step appear in large type. The bands in the chart and the dark part of the bars in the table are the passing ranges. Press a criterion to see the chart of its signal.
4. Edit the code in your usual editor. When you save, the page changes to “Not checked yet”. Press **Build and check** again to see the new run drawn over the previous run of the same experiment.

The mark on each experiment at the top tells how it stands with the current code (✓ passed, ✕ failed, ○ not yet).

### Writing an experiment

Press **Experiment setup** to change the steps and criteria. The target (the vehicle firmware or your own app) and the sensor noise are chosen there too. When saved, it becomes `analysis/experiments/<name>.json`.

| Part | Content |
|---|---|
| Steps | Take off, wait, move up/down/forward/back/left/right, turn, land. They are sent in order as commands of the vehicle's text API |
| Criteria | The range for the mean, maximum or minimum of height, tilt, distance from takeoff or speed, between given seconds after a step starts |

Every experiment also checks that there are no invalid numbers, that the vehicle took off, and that it is on the ground at the end. The verdict uses the truth of the physics model, not the estimate.

Experiments outside these limits are refused before anything flies: 100 cm per move, 1.5 m horizontal distance from the takeoff point, 0.2 to 1.2 m height, 30 s per wait, 120 s in total.

The criteria of the included `hover_step` and `square` are examples. Change them to suit your purpose.

### Flashing the vehicle

Open **Vehicle** to see the devices on USB.

1. Over USB the vehicle and the controller look the same. Press **Look inside** to read their firmware and tell them apart. Each device restarts once. In the terminal, [`sf devices`](sf-devices.md#english) does the same.
2. Press **Flash the current code to the vehicle**. The dashboard builds for the vehicle, reads the device once more to make sure it is the vehicle, and writes with [`sf flash`](sf-flash.md#english). It does not write to a device that holds the firmware of the controller. If anything is in doubt, it stops without writing.

- After flashing, the page says “The current code was flashed at (time)”. This is the record of this page. If the vehicle may have been flashed some other way since, press **Look inside** to make sure.
- Code for which not all saved experiments have passed can be flashed too; the button says so.
- A device that gives no USB serial number cannot be flashed from this page, because a mix-up could not be ruled out.
- When the firmware does not tell what a device is (another firmware, or an erased one), you say which one it is on the page. If you are not sure, unplug one of the USB cables and see which one goes.
- Flashing cannot be stopped halfway, because the vehicle would hold only part of the firmware.
- To flash the controller, run `sf flash controller` in the terminal.

### Checking the Wi-Fi connection

**Check the connection** receives the telemetry of the vehicle for 3 seconds and shows the battery voltage, the number of samples per second and the packets lost. When nothing arrives, it tells whether the PC is on another network, macOS has not given permission, or the vehicle does not answer. The Wi-Fi of the vehicle is off by default, so [switch it on once](../next_step.md#wifi-en) first. If the vehicle is on a router, enter its IP address.

The vehicle sends its data to one receiver only. Pressing the button while `sf log wifi` on another PC records a flight ends that recording. While this PC is recording, the page says so instead of checking.

### Recording flights of the real vehicle

Connect the PC to the Wi-Fi of the vehicle and press **Record a flight** at the top right. Fly with the controller as usual. The page only receives; it does not move the vehicle.

- **Wait for flights and record them:** press it once. Each flight becomes one file, from at least 5 seconds before the takeoff to 3 seconds after the landing, and the next takeoff is awaited. It is also saved when the motors run for more than 3 seconds without a takeoff being detected. **End recording** ends it. While it records, the chart shows the height right now. After a landing, take off again only when the page says “Waiting for the takeoff”; if you take off while it is saving, the beginning of that flight is missing.
- **Record from now:** records a fixed number of seconds, for example of a vehicle that stays put.

After saving you see the charts, the time in the air, the greatest height and tilt, the lowest battery voltage and the share of packets that did not arrive. **Compare with** lays an earlier recording or a SILS result over it, aligned at the takeoff. The note can be changed later. All values are estimates of the vehicle, not measured from outside. The time in the air is what the vehicle judged: in ACRO and STABILIZE it counts as flying until you stop the motors (DISARM), even on the floor, so one recording lasts until then.

If the data stops, what arrived so far is saved and the vehicle is called again. A recording cut off because the PC or the dashboard went down is recovered the next time you open `sf dashboard`.

The vehicle sends its data to one receiver only, so this cannot be used together with `sf log wifi` on another PC.

### Asking the AI

With an AI agent installed and signed in on this PC, you can ask it questions or for changes on the right side. After a failure, the button at the top asks it to find the cause and fix it. The answers appear in the same place, and you can go on talking. This uses your plan of that service.

1. The agent reads the current code and the result of the chosen experiment (signals, firmware log, what changed since the last pass). A question gets just an answer.
2. When it changed the code, the dashboard builds that version and flies the chosen experiment on the SILS. If it fails, the agent gets the result and tries again, up to 3 rounds.
3. The verdict and the difference are shown. Read it, then press **Adopt this change** to put it into your files. Nothing is committed. You can also go on asking without adopting it. A change that did not pass in 3 rounds can be adopted too; its button says that it failed. If you edit your files after the check, the change has to be checked again before you can adopt it.

Every agent works in a separate worktree (`<clone name>.wt/dashboard-fix` beside the clone). Your files do not change until you adopt. Only changes to C and C++ files of the vehicle firmware (or of your app, when that is the target) can be adopted. This worktree is reset at each request; if it holds changes made by hand, the dashboard stops instead of erasing them.

#### Agents you can use

| Agent | How to connect | Running commands |
|---|---|---|
| [Claude Code](https://code.claude.com/docs/en/overview) 2.1.248 or later | Install it and sign in | Cannot. It is started with tools to read, search and edit files only |
| Codex (needs `codex-acp`), Gemini CLI, GitHub Copilot CLI, Cursor, OpenCode, goose, Qwen Code, Kimi Code, Mistral Vibe, Cline | Install it and sign in. Spoken to over the [Agent Client Protocol](https://agentclientprotocol.com) (ACP) | Refused when it asks. An agent that runs commands without asking cannot be stopped |
| Anything else that speaks ACP | `sf dashboard --agent "<command that starts it>"` | Same as above |

ACP is an open protocol between editors and AI agents. While a vehicle is connected, or if you have set an agent to run things without asking, Claude Code is the safer choice because it cannot run commands. With every agent, the C and C++ code it writes runs on your PC, in the SILS, before you have read it.

If you install an agent while the page is open, reload the page.

Passing on the SILS only means that the criteria of that experiment were met. Read the difference before you adopt it, and also run `sf sils regression` before you fly a real vehicle.

## 4. Records

Each run makes `logs/dashboard/<time>_<experiment>/` with the flight-log bundle (`.sflog.zip`) and the result (`result.json`). `sf log info` and the other log commands can read the bundle. Recordings of the real vehicle are in `<time>_real/`. The page lists the latest 200. Old records are not deleted automatically; delete their folders when you no longer need them.

## 5. Notes

- Only the PC that runs the dashboard can open the page.
- One job runs at a time. Press **Stop** to stop it.
- What was learned about a device (its USB serial number and firmware) stays on this PC, in `logs/dashboard/devices.json`.
- Code under test runs on the SILS as a program on your PC. Do not test code you do not trust.
