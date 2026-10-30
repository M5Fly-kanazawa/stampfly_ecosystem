# ブロックプログラミングを SILS につなぎ、リング・障害物のコースで遊べるようにする計画

作成: 2026-09-21。最終更新: 2026-09-21。
状態: **計画中**（2026-09-21 実装着手）。

発端: ユーザー要望（2026-09-21）「小中学生でも遊んで学べるブロックプログラム環境と SILS（Software In the
Loop Simulation: ファームウェアそのものを PC 上で動かす試験）をつなぎ、障害物回避やリング（輪）くぐりを
試せる環境も作る」。

位置づけ: `sf blocks`（[`PROJECT_PLAN.md`](../../PROJECT_PLAN.md) §1、外側「ブロック」の門）の実機なし版。
2026-10-04 のプログラミングチャレンジ（C 言語ベースの講習）とは無関係で、行事を期限にしない。

---

## 1. 目的と完成イメージ

| 項目 | 内容 |
|------|------|
| 誰が | 小中学生・プログラミング入門者（機体も PC の知識もなくてよい） |
| 何を | ブラウザでブロックを並べて「▶ 実行」を押すと、画面の 3D コースの中で StampFly が飛ぶ |
| 遊び方 | コースごとのミッション（リングをくぐる・柱をよける・パッド（円形の着陸目印）に降りる）を、ブロックだけで達成する。ぶつかると墜落し、成功すると星（★）が付く |
| 学び | 順次・くり返し・座標と向き・距離と角度の見積り。同じブロックは実機にもそのまま使える |
| 機体を飛ばす本体 | 実機ファームウェアを無改変で PC 上で動かす SILS（**Code Identity**: 実機と同一コード） |

---

## 2. 現行コードで確認した事実（2026-09-21、3 系統の調査）

| # | 事実 | 根拠 |
|---|------|------|
| F1 | `sf blocks` は、機体とやり取りする部分（`RealLink` 実機用・`DemoLink` 擬似機体）が同じ 6 メソッド（`handshake/send/priority/abort/snapshot_state/close`）を持つ形で、切替点は `lib/sfcli/commands/blocks.py:473` の 1 行 | 調査報告 |
| F2 | SILS は実機ファームをホスト向けに無改変でコンパイルし、仮想時計で全速実行する（約 24 倍速）。壁時計に合わせる実時間モードは環境変数 `SILS_EMU_REALTIME` で有効化でき、標準入力で RC（送信機入力）を注入できる（`sf sils fly` が使用） | `emu/emu_main.cpp`、`devices/emu_realtime.cpp`、`devices/rc_stdin.cpp` |
| F3 | SILS のソケットは中身のないシムで、UDP:8889（Tello 互換 API）は受け取れない。代わりに `sf_api_inject_line()`（`api_task.cpp:1117`）から**同じ構文解析・実行系**へ文字列を直接注入できる。応答は `ApiTask: reply: …` としてログ（標準エラー）に出る。注入用の待ち行列は 8 スロット×64 バイト | `esp_idf_host/lwip/sockets.h`、`api_task.cpp` |
| F4 | 標準入力プロトコルは `rc`/`arm`/`land`/`disarm`/`quit` のみで、`api` 行は未対応。標準出力の `STATE …` 行（約 30 Hz）はファームの**推定値**で、位置 x,y と真値を含まない。真値（`truth`）はフライトログ zip の `truth.csv`（NED/FRD、約 400 Hz）にしかない | `rc_stdin.cpp`、`emu_main.cpp:76-107` |
| F5 | SILS の世界は無限の地面 1 枚と機体だけ。壁・障害物・リングはなく、ToF・オプティカルフローは平坦地面を仮定した式で、物体は見えない | `plant.cpp`、`models/stampfly.xml` |
| F6 | 起動時の真値の向きは東向き（NED で yaw=+90°）、ファーム推定は yaw=0。「前進」は真値では東へ進む。**コースは機体の起動姿勢を基準（前=起動時の向き）に定義し、真値をそれに合わせて回して使う**（実データで再確認すること） | `plant.cpp:183-184`、調査報告 |
| F7 | 実機ファームに使える前方センサはない（基板にはあるが未使用、XSHUT を LOW 固定）。したがって障害物回避は、まず「コースの配置を見て経路を組む」形で行い、距離センサ方式は将来課題とする | `tof_task.cpp:69-86` |
| F8 | 3D 表示部品は揃っている: three.js r160 のローカル同梱（`simulator/shared/assets/vendor/three/`）、機体の部品 STL（`simulator/shared/assets/meshes/parts/`）、`telemetry_web.py` の配信実装。SILS GUI は three.js を CDN から読むためオフライン不可 | 調査報告 |
| F9 | 制約: 実機の安全エリアは 2×2〜3×3 m、Tello API 1 回の移動は 10〜300 cm、高度 0.2〜2.0 m にクランプ、到達判定は半径 0.15 m、自動離陸の捕捉高度は約 0.5 m、電池は約 4 分 | `api_task.cpp`、`safety.md` |
| F10 | **`waitUntil`（`api_task.cpp:237`）は離陸・着陸・移動・回頭の待機中に注入待ち行列も UDP も読まない**。`emergency` の処理は `processLine` の中だけなので、API の緊急停止は、実行中のコマンドが終わるまで（離陸 12 秒・着陸 20 秒まで）効かない可能性がある（コード読解のみ。実機では未確認）。本計画の範囲外だが、`sf blocks` の緊急停止ボタンの信頼性に関わるため別途報告する | `api_task.cpp:268,306,362,384` |

---

## 3. 設計判断

| # | 判断 | 理由・代替案 |
|---|------|-------------|
| D1 | **接続方式は「ライブ接続」**: `sf blocks --sils` が SILS のエミュレータ（`emu_vehicle`）を実時間モードで子プロセスとして起動し、標準入出力のパイプ（プログラム同士を文字列の流れでつなぐ仕組み）で API 行を送り、状態を受ける | 「ブロックを 1 個ずつ機体へ送り、完了を待つ」という実機と同じ流れを保てる。将来の条件分岐・センサ値ブロックも閉ループで動く。代替の「ブロック列を .scn にして一括実行→再生」は閉ループにできないので採らない（ただし後で「実行記録から .scn を作る」形で再現・共有に使う） |
| D2 | 実 UDP を通す案（ソケットシムを実ソケット化）は採らない | ポート衝突（8890）・LAN へのブロードキャスト漏れ・決定論（再現性）への影響が大きい。`sf_api_inject_line()` は同じ実行系を通るので Code Identity は保たれる |
| D3 | **世界とコース判定は「審判（referee）」方式**: 物理エンジンは変えず、ホスト側（Python）がコースの JSON 定義と機体の真値の位置を突き合わせ、リング通過・障害物接触・範囲外・着陸・時間を判定する | 判定を PC 側の純関数にでき、ライブ（約 30 Hz）にも記録済み `truth.csv`（400 Hz）にも同じコードで使える。MuJoCo に物体を足す方式は接触の調整と、衝撃検出（IMU の異常検知による緊急 DISARM＝モータ停止）への波及の検証が必要で、後の拡張とする |
| D4 | 接触したら審判が「墜落」を宣言し、SILS へ非常停止（disarm）を送って機体を落とす | 実機で衝突すると衝撃検出で DISARM されるのと近い見え方。子どもに「ぶつかった」が伝わる |
| D5 | **座標系**: コース座標は原点＝機体の起動位置の真下（地面）、X＝起動時の前、Y＝左、Z＝上（右手系、単位 m）。真値 NED（北・東・下）から、起動時の向き ψ0 で回して変換する。x=cosψ0·ΔN+sinψ0·ΔE、y=sinψ0·ΔN−cosψ0·ΔE、z=−D | Tello 系の前後左右上下コマンドとそろう。F6 の東向き問題を隠せる |
| D6 | **用語**: 画面と文書では「リング」を使う（用語辞書 `docs/contributing/terminology.md` が「ゲート」を使用禁止にしているため）。障害物は「柱」「かべ」、着陸の目印は「パッド」 | 小中学生に通じ、既存の VPython の `ringworld` とも呼び名がそろう |
| D7 | コース定義は JSON（標準ライブラリだけで読める、ブラウザもそのまま読める）。置き場は `simulator/sils/courses/`。審判とコース読み込みは `lib/sfcli/utils/course.py` | `sf blocks` は標準ライブラリだけで動く方針を維持 |
| D8 | 3D 表示は three.js のローカル同梱を `sf blocks` が配信する（オフライン教室で動く）。SILS GUI の CDN 読み込みは今回は触らない | 既存の telemetry_web の方式に合わせる |
| D9 | 実機ファーム（`firmware/`）は**一切変更しない**。変更は SILS のホスト側コード（`simulator/sils/devices|emu`）、`lib/sfcli`、データ、文書に限る | Code Identity と実機検証コストの回避。F10 は別件として報告のみ |
| D10 | センサ値ブロック・条件分岐ブロック・距離センサ方式の障害物回避は、この計画の第一段では行わない | 実機側に前方センサがない（F7）。先にコースと判定と 3D の縦串を通す |

---

## 4. 全体構成

```
 ブラウザ  blocks.html（Blockly ブロック）+ blocks_view.js（three.js の 3D コース）
     │  HTTP POST（コマンド）／ SSE（状態を約 25 Hz で流し続ける一方向通信）
     ▼
 sf blocks --sils --course <名前>          lib/sfcli/commands/blocks.py
     ├─ SilsLink（機体役）                  lib/sfcli/utils/sils_live.py
     │     子プロセス emu_vehicle を実時間モードで起動
     │       stdin  ← api <行> / rc … / disarm / quit
     │       stdout → STATE … / TRUTH … / READY
     │       stderr → ESP ログ（"ApiTask: reply: …" が API の応答）
     └─ Referee（審判）                     lib/sfcli/utils/course.py
           コース JSON  simulator/sils/courses/*.json
           TRUTH（機体の真値）→ 座標変換 → 判定 → イベント・星
```

実機ファーム（無改変）は `emu_vehicle` の中でそのまま動く。ブロックが出す命令は実機と同じ Tello 互換
コマンド行（`takeoff`、`forward 100` …）。

---

## 5. インタフェース仕様

### 5.1 SILS エミュレータの標準入出力（作業 A）

| 方向 | 行 | 意味 |
|------|----|------|
| 入力 | `api <text>` | `<text>`（63 文字以内）を `sf_api_inject_line()` へ渡す。待ち行列が満杯なら標準エラーへ警告して捨てる |
| 入力 | `rc …` / `arm` / `land` / `disarm` / `quit` | 既存のまま |
| 出力 | `STATE …` | 既存のまま（推定値、約 30 Hz、実時間モードのみ） |
| 出力 | `TRUTH t=<s> n=<m> e=<m> d=<m> qw= qx= qy= qz= vn= ve= vd=` | **新規**。プラント（物理モデル）の真値。NED/FRD、SI 単位、`t` は仮想時刻[s]。約 30 Hz（仮想時間基準）、実時間モードのみ |
| 出力 | `READY t=<s>` | **新規**。起動処理と校正が終わり、離陸を受け付けられる状態になった時に 1 回 |
| 環境変数 | `SILS_EMU_REALTIME=<倍率>` | 数値（>0）なら仮想時計をその倍率で壁時計に同期（既定 1.0）。数値でない値は従来どおり 1.0 で有効 |
| 環境変数 | 起動処理の早送り | 起動＋校正（仮想約 8 秒）を壁時計待ちにしない仕組みを設ける。名前と方法は実装者が決めて文書化する |

非常停止（送信機の ARM スイッチを切る操作）は標準入力の `disarm` で行う。飛行中に `disarm` がモータを止めることを
実機ファーム＋SILS で確認する。止まらなければ、止まる入力（例: `kill`）を足す。

### 5.2 審判（`lib/sfcli/utils/course.py`、作業 C）

```python
load_course(name_or_path) -> Course          # 検証つき。不正なら CourseError
list_courses() -> list[dict]                  # id, title, summary, level
class TruthFrame:                             # 真値 NED → コース座標（D5）
    from_initial_truth(n, e, d, qw, qx, qy, qz) -> TruthFrame
    to_course(n, e, d) -> (x, y, z)
    quat_to_course(qw, qx, qy, qz) -> (qx, qy, qz, qw)
class Referee:
    __init__(course)
    update(t_s, pos_xyz, flight_state=None) -> list[dict]   # 新しく起きたイベント
    state() -> dict                            # UI 用 JSON 化可能な全体状態
    finished -> bool
    result() -> dict | None                    # 終了後: status, stars, elapsed_s, rings_passed …
judge_truth(course, samples) -> dict          # 記録済みの真値列（truth.csv）を一括判定
```

判定規則:

| 対象 | 規則 |
|------|------|
| リング通過 | 連続する 2 サンプルの線分がリング面を前向き（リングの法線方向）に横切り、交点が中心から `inner_radius − drone_radius` 以内なら通過。交点が枠（`inner_radius−drone_radius` 〜 `inner_radius+frame_width+drone_radius`）なら接触で墜落。それより外は見逃し。逆向きは通過に数えない。`ordered_rings` が真なら順番どおりのみ数える |
| 障害物 | 機体を半径 `drone_radius` の球とみなし、柱（円柱）・かべ（箱、向きつき）を膨らませた形との線分交差で接触を判定（サンプルの間の突き抜けを見逃さない） |
| 範囲外 | `field` の外、または天井 `z_max` 超え |
| 着陸 | 一度 z>0.15 m まで上がった後、z<0.05 m で速度が小さい状態が 0.5 秒続くか、`flight_state` が地上を示す。パッド内なら `on_pad` |
| 成功 | 必要なリングをすべて通過し、墜落せず着陸した。`goal` がパッドなら着陸位置がパッド内であること（外は「パッドに降りられず」で失敗ではなく星 1 の完了とする） |
| 星 | ★ 完走／★★ パッドに着陸（パッドなしのコースは全リング順番どおり）／★★★ `stars.time_s` 以内 |
| 失敗 | 墜落・範囲外・制限時間超過 |

イベントの形: `{"type": "ring_passed"|"ring_missed"|"ring_hit"|"obstacle_hit"|"out_of_bounds"|"landed"|"mission_complete"|"mission_failed", "t": <s>, "id": "<対象 id>", ...}`。

### 5.3 コース JSON（`simulator/sils/courses/<id>.json`）

```json
{
  "id": "ring_basic",
  "title": "リングをくぐろう",
  "summary": "3つのリングをくぐって、パッドに着陸しよう",
  "level": 1,
  "field": {"x_min": -0.5, "x_max": 3.5, "y_min": -1.5, "y_max": 1.5, "z_max": 2.0},
  "rings": [{"id": "r1", "x": 1.0, "y": 0.0, "z": 0.5, "yaw_deg": 0,
             "inner_radius": 0.25, "frame_width": 0.03}],
  "obstacles": [
    {"id": "p1", "type": "cylinder", "x": 1.0, "y": 0.4, "radius": 0.1, "height": 1.5},
    {"id": "w1", "type": "box", "x": 2.0, "y": 0.0, "size_x": 0.1, "size_y": 0.8,
     "height": 1.2, "yaw_deg": 0}
  ],
  "goal": {"type": "land_on_pad", "x": 3.0, "y": 0.0, "radius": 0.3},
  "rules": {"ordered_rings": true, "time_limit_s": 90, "drone_radius": 0.07},
  "stars": {"time_s": 45},
  "hint": "リングの高さは 50cm。まっすぐ進もう。",
  "reference_solution": ["takeoff", "forward 100", "land"]
}
```

`goal.type` は `land_on_pad` か `land_anywhere`。座標・寸法は m、角度は度。`reference_solution` は
「そのコースを解ける命令列の例」で、コースが解けることを SILS で確かめる再確認試験（変更で既存の動作が
壊れていないかを自動で確かめる試験）に使う。すべてのコースは実機の安全エリア（3×3 m）に収まる寸法を基本とし、
リングの内径は実機の位置精度（保持 ±6〜7 cm）を考えて 50 cm 以上にする。

### 5.4 `sf blocks` の HTTP／SSE（作業 B が実装、作業 D が利用）

| 経路 | 内容 |
|------|------|
| `GET /api/status` | 既存に `sils: bool`、`course: id\|null`、`speed: 倍率` を追加 |
| `GET /api/courses` | `list_courses()` の結果 |
| `GET /api/course` | 選択中のコース JSON 全体（3D 描画用） |
| `POST /api/connect` | 本文に `course`（任意）を追加。SILS モードでは「シミュレーション開始」（起動→READY 待ち、最大 30 秒）。応答に `booting` を含めない（完了後に返す） |
| `POST /api/reset` | SILS を作り直し、審判を初期化（「もういちど」） |
| `GET /events`（SSE） | SILS モードでは 約 25 Hz で `{connected, sils, state:{bat,h}, pose:{t,x,y,z,qx,qy,qz,qw}, referee:{status,rings:[{id,state}],events:[新規のみ],elapsed_s,stars,message}}` |
| `GET /static/<file>` | `blocks_view.js` 等（許可リスト方式） |
| `GET /vendor/three/…`、`GET /mesh/…` | three.js 本体と部品 STL（`telemetry_web.py` の方式に合わせる。パス走査対策あり） |

既存の安全機構（127.0.0.1 限定、Origin 検査、許可リスト、停止・緊急停止、離陸前確認）は変えない。SILS モードの
緊急停止は API の `emergency` に加えて標準入力の `disarm`（送信機を模した非常停止）も送る。

---

## 6. 第一段のコース

| id | 名前 | 内容 | 学ぶこと |
|----|------|------|----------|
| `first_flight` | はじめてのひこう | 離陸して前へ 1 m 進み、パッドに着陸 | 順次実行 |
| `ring_basic` | リングをくぐろう | 一直線に並ぶリング 3 個（高さ 0.5 m）をくぐって着陸 | 距離の見積り、くり返し |
| `ring_zigzag` | ジグザグリング | 左右に振れたリング 3〜4 個。高さも変わる | 回頭・横移動・高さ |
| `pillar_slalom` | はしらをよけよう | 柱 3 本をよけてパッドへ（障害物回避） | 経路の設計 |
| `mixed_course` | ミックスコース | リング 2 個と柱・かべ。かべのすき間をぬける | 全部のまとめ |

各コースに `reference_solution` を付け、SILS 上で実際に成功する（星 1 以上）ことを確認する。

---

## 7. 作業分割と検証

| 作業 | 内容 | 主な変更先 | 依存 |
|------|------|-----------|------|
| **A** | SILS エミュレータの `api` 入力・`TRUTH`/`READY` 出力・実時間倍率・起動早送り・非常停止の確認 | `simulator/sils/devices/rc_stdin.*`、`emu/emu_main.cpp`、`devices/emu_realtime.cpp`、`simulator/sils/README.md`、試験 | なし |
| **C** | コース定義・審判・座標変換・5 コース・`sf course`（list／check／judge）・SILS 一括実行での解答確認 | `lib/sfcli/utils/course.py`、`lib/sfcli/commands/course.py`、`simulator/sils/courses/`、試験 | なし（一括実行は既存の `api` チャネルで可能） |
| **B** | `SilsLink`・`sf blocks --sils/--course/--speed`・審判の組込み・HTTP/SSE 拡張・後始末（子プロセスを残さない） | `lib/sfcli/utils/sils_live.py`、`lib/sfcli/commands/blocks.py`、試験 | A、C |
| **D** | 3D コース表示・ミッション表示・結果表示・ツールボックスを常時展開（2026-07-16 の持ち越し）・モード表示 | `lib/sfcli/assets/blocks.html`、`blocks_view.js` | B |
| **E** | 文書（ガイド・コマンド参照・原典 §1/§8/§16・索引・README）、`repository-cleanup-candidates.md` の「10/4」記述の訂正、CI への試験追加 | `docs/`、`PROJECT_PLAN.md`、`.github/workflows/` | A〜D |

検証（反証形式。実装者の説明を信用せず、生データで確認する）:

1. 審判は、人工的な軌道（中心通過・枠への接触・外を回る・逆向き・サンプル間の突き抜け・範囲外・着陸）の
   単体試験で、真偽が分かれる観測を先に決めて確認する。
2. 座標変換は、実際の `emu_vehicle` の `truth.csv` で確認する。`forward 100` で x≈+1.0、y≈0 になること
   （F6 の東向きがコース座標に出ないこと）。
3. 5 コースの解答例は SILS 上で成功する。柱・リングの位置をずらすと失敗する（判定が効いている）ことも確認する。
4. ライブ接続は、実際に `sf blocks --sils` を起動し HTTP から `takeoff`→移動→`land` を送って、SSE の位置が
   動くこと・審判のイベントが出ること・終了後に子プロセスが残らないことを確認する。
5. 既存の SILS 再確認試験（`sf sils regression`）と `lib/sfcli` の試験が従来どおり通る（既存動作の維持）。
6. UI は、ヘッドレスブラウザで実描画を撮り、サブエージェントが目視確認する（メインの文脈で画像を読まない）。
7. 確認できなかった項目は「未確認」と明示する。特に Windows／MinGW、実機、ChromeOS・iPad は未確認。

---

## 8. 既知の制約・未確認・将来

| 項目 | 内容 |
|------|------|
| 実機との差 | SILS の位置制御は実機より理想的（実機は指示どおりに動かないことがある）。同じブロックが実機でも通るとは限らない。文書に明記する |
| 実機の緊急停止 | F10。API の `emergency` は実行中のコマンド完了まで効かない可能性がある。本物の非常停止は送信機。ブロック環境の文書に明記し、ファーム側の修正は別途判断 |
| 前方センサ | 実機ファームに前方 ToF がなく、距離センサ方式の障害物回避は未対応（第二段以降。実機の前方 ToF を使えるようにするか、シミュレーション専用ブロックにするかを判断） |
| 物理的な接触 | 障害物は判定のみで物理衝突はしない（機体はすり抜けてから墜落扱い）。MuJoCo に物体を足す拡張は後の課題 |
| 再現性 | ライブ実行は入力のタイミングが壁時計依存で、ビット単位の再現はしない。実行記録から .scn を生成して再現・共有する機能は第二段以降 |
| 動作環境 | 動作確認は macOS のみ。Windows（MinGW）、ChromeOS・iPad（ブラウザ完結）は未確認・未対応 |
| SILS の前提 | `emu_vehicle` のビルドが必要（`sf sils build`）。学習者の PC に配る方法は別途検討 |
| ブロックの拡張 | 条件分岐・変数・センサ値ブロック、ひらがな表示、コースエディタ、物理衝突は第二段以降 |
