# sf dashboard

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

機体のコードを変えてから合否を見るまでを、ブラウザの 1 つの画面で行います。機体は使いません。実機と同じファームウェアを PC の中で飛ばす SILS（[説明](../../simulator/sils/README.md)）で確かめます。

![ダッシュボード。一番上に合否と次にすること、その下に飛行のグラフと条件ごとの値、右にAIに頼む欄](../assets/dashboard.png)

画面は上から、次の順に並んでいます。

- **結論と、次にすること:** 合格か不合格か、何がどれだけ外れたか、次に押すボタン
- **その根拠:** 飛行のグラフと、条件ごとの値。合格の範囲も一緒に出る
- **細部:** コードの変更、これまでの実行、実行の記録。見出しを押すと開く
- **AI に頼む（右）:** この PC にある AI エージェントに、質問や変更を頼む欄

赤は異常だけに使います。機体への書き込みと飛行は、この画面ではできません。書き込みは [`sf flash`](sf-flash.md) で行います。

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

実行ごとに `logs/dashboard/<日時>_<実験>/` ができ、フライトログ一式（`.sflog.zip`）と結果（`result.json`）が入ります。フライトログは `sf log info` などでも読めます。画面に出るのは新しい 50 回分です。古い記録は自動では消えないので、要らなくなったらフォルダごと消してください。

## 5. 注意

- 画面を開けるのは、ダッシュボードを動かしている PC だけです。
- 同時に動かせる処理は 1 つです。止めるときは **止める** を押します。
- 試験したコードは、SILS で PC のプログラムとして動きます。信用できないコードは試験しないでください。

---

<a id="english"></a>

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

## 1. Overview

Go from a change in the vehicle code to a verdict on one page in the browser. No vehicle is used: the code is checked on the SILS ([description](../../simulator/sils/README.md)), which flies the real firmware inside the PC.

From top to bottom, the page shows:

- **How things stand and what to do next:** passed or failed, what is off and by how much, and the button to press
- **The grounds:** the charts of the flight and the value of each criterion, with its passing range
- **Details:** code changes, earlier runs, output. Press a heading to open it
- **Ask the AI (right):** ask an AI agent on this PC a question or for a change

Red is used only for what is wrong. This page cannot flash or fly a vehicle. Use [`sf flash`](sf-flash.md#english) to flash.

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

Each run makes `logs/dashboard/<time>_<experiment>/` with the flight-log bundle (`.sflog.zip`) and the result (`result.json`). `sf log info` and the other log commands can read the bundle. The page lists the latest 50 runs. Old records are not deleted automatically; delete their folders when you no longer need them.

## 5. Notes

- Only the PC that runs the dashboard can open the page.
- One job runs at a time. Press **Stop** to stop it.
- Code under test runs on the SILS as a program on your PC. Do not test code you do not trust.
