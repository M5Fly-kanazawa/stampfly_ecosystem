# sf dashboard

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 概要

機体のコードを変えてから合否を見るまでを、ブラウザの 1 つの画面で行います。機体は使いません。実機と同じファームウェアを PC の中で飛ばす SILS（[説明](../../simulator/sils/README.md)）で確かめます。

![ダッシュボード。左に実験の手順と合格の条件、中央に高さのグラフと合否、右にコードの変更](../assets/dashboard.png)

できることは次の 4 つです。

- 実験（飛ばす手順と合格の条件）を作る
- 今のコードをビルドし、実験を飛ばし、合否とグラフを見る
- 前の実行と比べる
- 不合格の原因を Claude Code に調べてもらい、直した版を SILS で確かめてから採用する

機体への書き込みと飛行は、この画面ではできません。書き込みは [`sf flash`](sf-flash.md) で行います。

## 2. 構文

```bash
sf dashboard [--port 8770] [--no-browser]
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
| `--target` | `vehicle`（既定）か `apps/<名前>`（[`sf app new`](sf-app.md) で作ったもの） |
| `--noise` | センサのノイズ: `off`、`n0`、`n1`（既定）、`n2` |

## 3. 使い方

1. `sf dashboard` を実行すると、ブラウザに画面が出ます。
2. 左で実験を選び、右上の **ビルドして確かめる** を押します。初回は物理シミュレータもビルドするので、数分かかることがあります。
3. 中央に合否、条件ごとの値、グラフが出ます。グラフの帯は合格の範囲です。
4. コードは、いつものエディタで編集します。保存すると、右の **コードの変更** に差分が出ます。もう一度 **ビルドして確かめる** を押すと、同じ実験の前の実行と重ねて比べられます。

### 実験の書き方

画面で作って保存すると、`analysis/experiments/<名前>.json` ができます。

| 項目 | 内容 |
|---|---|
| 手順 | 離陸、待つ、上下・前後・左右への移動、回転、着陸。機体のテキスト API の命令を順に送る |
| 合格の条件 | ある手順の始まりから何秒〜何秒の、高さ・傾き・離陸点からのずれ・速さの、平均・最大・最小が入るべき範囲 |

数値の異常がないこと、離陸したこと、最後に着陸していることは、どの実験でも調べます。合否は、推定値ではなく物理モデルの真値で決めます。

次の範囲を超える実験は、飛ばす前に断ります: 1 回の移動 100 cm、離陸点からの水平距離 1.5 m、高さ 0.2〜1.2 m、1 回の待ち 30 秒、全体 120 秒。

最初から入っている `hover_step` と `square` の合格の条件は、書き方の例です。自分の目的に合わせて変えてください。

### AI に直してもらう

[Claude Code](https://code.claude.com/docs/en/overview) 2.1.248 以降を入れてサインインしておくと、不合格の実行に対して **原因を調べて直してもらう** が使えます。Claude の利用枠を使います。

1. Claude Code が、前に合格したときからの変更、波形、ファームウェアのログを読み、コードを直します。
2. ダッシュボードが、直した版をビルドし、同じ実験を SILS で飛ばして確かめます。不合格なら結果を伝えて、3 回まで直させます。
3. 合格したら差分が出ます。読んでから **この直しを採用する** を押すと、手元のコードに入ります。コミットはしません。

Claude Code ができることは、次のとおり絞ってあります。

- 作業の場所は別の作業ツリー（クローンの隣の `<クローン名>.wt/dashboard-fix`）です。採用するまで、手元のファイルは変わりません。この作業ツリーは、次に頼んだときに作り直します。手で変えた跡があれば、消さずに止まります。
- 使えるのはファイルを読む・探す・編集する道具だけです。コマンドは動かせないので、書き込みも飛行もできません。ただし、直した C / C++ のコードは、SILS で PC のプログラムとして、読む前に動きます。
- 変えてよいのは、機体のファームウェア（自作の app が対象なら、その app）の C と C++ のファイルだけです。それ以外を変えた直しは採用できません。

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

You can do four things:

- make an experiment (steps to fly and criteria to meet)
- build the current code, fly the experiment, and see the verdict and the charts
- compare with an earlier run
- have Claude Code look for the cause of a failure, check the fixed version on the SILS, then adopt it

This page cannot flash or fly a vehicle. Use [`sf flash`](sf-flash.md#english) to flash.

## 2. Syntax

```bash
sf dashboard [--port 8770] [--no-browser]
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
| `--target` | `vehicle` (default) or `apps/<name>` (made with [`sf app new`](sf-app.md#english)) |
| `--noise` | Sensor noise: `off`, `n0`, `n1` (default), `n2` |

## 3. Usage

1. Run `sf dashboard`. The page opens in the browser.
2. Choose an experiment on the left and press **Build and check** at the top right. The first time also builds the physics simulator and can take minutes.
3. The middle shows the verdict, the value of each criterion, and the charts. The bands are the passing ranges.
4. Edit the code in your usual editor. When you save, the difference appears under **Code changes** on the right. Press **Build and check** again to see the new run drawn over the previous run of the same experiment.

### Writing an experiment

Make one on the page and save it; it becomes `analysis/experiments/<name>.json`.

| Part | Content |
|---|---|
| Steps | Take off, wait, move up/down/forward/back/left/right, turn, land. They are sent in order as commands of the vehicle's text API |
| Criteria | The range for the mean, maximum or minimum of height, tilt, distance from takeoff or speed, between given seconds after a step starts |

Every experiment also checks that there are no invalid numbers, that the vehicle took off, and that it is on the ground at the end. The verdict uses the truth of the physics model, not the estimate.

Experiments outside these limits are refused before anything flies: 100 cm per move, 1.5 m horizontal distance from the takeoff point, 0.2 to 1.2 m height, 30 s per wait, 120 s in total.

The criteria of the included `hover_step` and `square` are examples. Change them to suit your purpose.

### Having the AI fix it

With [Claude Code](https://code.claude.com/docs/en/overview) 2.1.248 or later installed and signed in, **Find the cause and fix it** is available for a failed run. It uses your Claude usage.

1. Claude Code reads what changed since the last pass, the signals and the firmware log, and edits the code.
2. The dashboard builds the fixed version and flies the same experiment on the SILS. If it fails, Claude Code gets the result and tries again, up to 3 rounds.
3. When it passes, the difference is shown. Read it, then press **Adopt this fix** to put it into your files. Nothing is committed.

What Claude Code can do is limited:

- It works in a separate worktree (`<clone name>.wt/dashboard-fix` beside the clone). Your files do not change until you adopt the fix. This worktree is reset at the next request; if it holds changes made by hand, the dashboard stops instead of erasing them.
- It only has tools to read, search and edit files. It cannot run commands, so it cannot flash or fly. The C and C++ code it writes does run on your PC, in the SILS, before you have read it.
- It may change only C and C++ files of the vehicle firmware (or of your app, when that is the target). A fix that changes anything else cannot be adopted.

Passing on the SILS only means that the criteria of that experiment were met. Read the difference before you adopt it, and also run `sf sils regression` before you fly a real vehicle.

## 4. Records

Each run makes `logs/dashboard/<time>_<experiment>/` with the flight-log bundle (`.sflog.zip`) and the result (`result.json`). `sf log info` and the other log commands can read the bundle. The page lists the latest 50 runs. Old records are not deleted automatically; delete their folders when you no longer need them.

## 5. Notes

- Only the PC that runs the dashboard can open the page.
- One job runs at a time. Press **Stop** to stop it.
- Code under test runs on the SILS as a program on your PC. Do not test code you do not trust.
