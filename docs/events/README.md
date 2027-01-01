# イベント資料 / Event Materials

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 講習を選ぶ

これまでに実施した 3 つの講習の、スライドと手順書を公開しています。

### StampFly 勉強会（4 日間 + 競技会 1 日）

大学生・大学院生向けの標準カリキュラムです。受講者は `setup()` と `loop_400Hz()` の 2 つの関数だけを書き、モータ制御 → コントローラ入力 → IMU → P 制御で初フライト → モデリングとシステム同定 → PID → 姿勢推定 → Python SDK と段階的に進み、最終日に精密着陸競技会を行います。各レッスンの実習コードは `sf lesson switch <レッスン名>` で切り替えます。

| 資料 | 内容 |
|------|------|
| [講師ガイド](stampfly_workshop/workshop_guide.md) | Lesson 0〜13 の進め方、安全管理、トラブル対応 |
| [スケジュール](stampfly_workshop/workshop_schedule.md) | 4+1 日の時間割と準備物 |
| [競技ルール](stampfly_workshop/competition_rules.md) | 最終日の競技会の種目と採点 |
| [スライド（PDF）](stampfly_workshop/slides/stampfly_workshop.pdf) | 全レッスン統合スライド |

### DXH 高校教員向け体験講座（2 時間）

プログラミング初心者も含む高校教員向けの体験講座です。操縦体験、開発環境のインストール、プログラムの書き換え、モータの制御の 4 テーマを 120 分で回ります。書き込みの実習は、開発環境を入れておいた PC から `sf flash` で行います。自分で始めるときは、先に[開発環境を入れて](../setup/README.md)ください。

| 資料 | 内容 |
|------|------|
| [開催概要](dxh2026/README.md) | 対象・機材・文書一覧 |
| [参加者用配布資料](dxh2026/handout.md) | Web 書き込みとモータ制御の実習手順 |
| [スライド（PDF）](dxh2026/slides/dxh_workshop.pdf) | 進行スライド |

### SCI/SICE チュートリアル講座 2026（1 日）

制御工学の研究者・教育者向けに、エコシステムの全体像から環境構築、センサデータ取得、モータ制御とコントローラ入力、PID による姿勢安定化、シミュレータと解析ツールまでを 5 セッションで扱います。研究用の実験プラットフォームとして使いたい方の入口です。

| 資料 | 内容 |
|------|------|
| [事前準備と資料索引](sci_tutorial_2026/README.md) | タイムテーブル、参加者の事前準備 |
| [復習ハンズオンガイド](sci_tutorial_2026/handson_guide.md) | 各セッションの実習を自分で再現する手順 |
| [チートシート](sci_tutorial_2026/cheatsheet.md) | 当日使うコマンドの一覧 |
| [スライド（PDF）](sci_tutorial_2026/slides/sci_tutorial.pdf) | 全 5 セッションのスライド |

## 2. このディレクトリについて

StampFly エコシステムを使った勉強会・講座・体験講座それぞれの資料を、イベント単位のディレクトリにまとめている。スライドの共通素材（TikZ図・画像・Beamerスタイル）は `_shared/` に集約し、各イベントは固有の章立て・進行スライドだけを持つ。

### ディレクトリ構成

| ディレクトリ | 内容 |
|------------|------|
| `_shared/` | 全イベント共通の TikZ・画像・Beamer プリアンブル/スタイル。詳細は [`_shared/README.md`](_shared/README.md) |
| `stampfly_workshop/` | 標準の StampFly 勉強会（4+1日構成、Lesson 0–13） |
| `dxh2026/` | DXH（高等学校DX加速化推進事業）高校教員向け体験講座（2026-07-18/19） |
| `sci_tutorial_2026/` | SCI/SICE チュートリアル講座 2026（2026-09-10、制御工学研究者向け） |
| `flight_experience/` | 学内 1・2 年生向け StampFly 操縦体験会（2026-10-24 から不定期開催）。配布用の A4 パンフレットと操縦ガイド |

各イベントディレクトリは次の構成を基本とする:

```
<event>/
├── README.md 等          # ガイド・進行表・競技ルールなど、イベント固有の文書
├── survey/               # アンケート（存在する場合）
└── slides/
    ├── <deck>.tex         # 進行スライド本体
    ├── <deck>.pdf          # ビルド済みPDF（配布用に追跡）
    └── chapters/           # 章別 .tex ファイル
```

## 3. ビルド方法

ビルドは本ディレクトリ直下の `Makefile` が担当する。各デッキは対応する `slides/` ディレクトリをカレントディレクトリとしてコンパイルし、共有プリアンブル・スタイルは `TEXINPUTS` 経由で `_shared/beamer/` から解決する。

### 前提条件

```bash
# TeX Live (lualatex + luatexja)
lualatex --version
```

### ビルドコマンド

```bash
cd docs/events

make tikz             # _shared/tikz/*.tex → PDF → PNG（_shared/images/ に出力）
make slides           # StampFly Workshop デッキ（全レッスン統合PDF。make workshop でも同じ）
make dxh              # DXH講座デッキ（本番投影用・QR入り）
make dxh-docswell     # DXH講座デッキ（Docswell公開用・QRなし）
make sci              # SCI/SICEチュートリアル講座デッキ
make sci-docswell     # SCI/SICEチュートリアル講座デッキ（Docswell公開用・QRなし）
make chapter NAME=led_control   # 単一チャプターの高速反復用ビルド
                                 # （全イベントの chapters/ から NAME.tex を探す）
make all              # 上記すべて
make clean            # 中間ファイル削除
```

### 個別ビルド（Makefile を介さない場合）

```bash
# TikZ 単体
cd _shared/tikz && lualatex motor_layout.tex

# 各デッキ（例: SCI チュートリアル）
cd sci_tutorial_2026/slides
TEXINPUTS=../../_shared/beamer//: lualatex -interaction=nonstopmode sci_tutorial.tex
TEXINPUTS=../../_shared/beamer//: lualatex -interaction=nonstopmode sci_tutorial.tex
```

## 4. イベント一覧

| イベント | ディレクトリ | スライド | 開催日 |
|---------|------------|---------|--------|
| StampFly 勉強会 | [`stampfly_workshop/`](stampfly_workshop/workshop_guide.md) | `stampfly_workshop/slides/stampfly_workshop.pdf`（157ページ） | 通年・随時開催 |
| DXH 高校教員向け体験講座 | [`dxh2026/`](dxh2026/README.md) | `dxh2026/slides/dxh_workshop.pdf`（41ページ） | 2026-07-18/19 |
| SCI/SICE チュートリアル講座 2026 | [`sci_tutorial_2026/`](sci_tutorial_2026/README.md) | `sci_tutorial_2026/slides/sci_tutorial.pdf`（122ページ） | 2026-09-10 |
| StampFly 操縦体験会 | `flight_experience/` | なし（配布用パンフレット `flight_experience/flyer.pdf`、A4 片面 1 枚。元は `flyer.html`。SNS 用 PNG は `flyer_sns.png`。操縦ガイド `flight_experience/pilot_guide.pdf`（ピッチ・ロール・ヨーとコントローラの割り当て、Mode 3・ALT HOLD、A4 片面 1 枚。元は `pilot_guide.html`）。参加者アンケート（Google フォーム）の作成スクリプトと設問設計書は `flight_experience/survey/` | 2026-10-24〜・不定期 |

## 5. 新しいイベントを追加する場合

1. `docs/events/<new_event>/slides/chapters/` を作成し、章別 `.tex` を置く
2. 進行スライド本体 `<new_event>/slides/<deck>.tex` で `\usepackage{stampfly_slides}` と `\input{preamble}` を使う（`TEXINPUTS` で自動解決される）
3. TikZ 図・画像は `_shared/tikz/` `_shared/images/` を再利用し、新規図のみ追加する
4. `Makefile` に新しいターゲット（例: `make new_event`）を追加する

---

<a id="english"></a>

# Event Materials

## 1. Choose a course

Slides and hands-on guides of the three courses we have run.

### StampFly Workshop (4 days + 1 competition day)

The standard curriculum for undergraduate and graduate students. Learners write only two functions, `setup()` and `loop_400Hz()`, and progress step by step: motor control → controller input → IMU → P control and first flight → modeling and system identification → PID → attitude estimation → Python SDK, ending with a precision-landing competition. Each lesson's exercise code is selected with `sf lesson switch <lesson>`.

| Material | Contents |
|----------|----------|
| [Instructor Guide](stampfly_workshop/workshop_guide.md) | How to run Lessons 0–13, safety, troubleshooting |
| [Schedule](stampfly_workshop/workshop_schedule.md) | 4+1 day timetable and equipment |
| [Competition Rules](stampfly_workshop/competition_rules.md) | Events and scoring for the final day |
| [Slides (PDF)](stampfly_workshop/slides/stampfly_workshop.pdf) | All lessons in one deck |

### DXH Workshop for High-School Teachers (2 hours)

A hands-on session for high-school teachers, including programming beginners. Four themes in 120 minutes: flying, installing the development environment, editing a program, and controlling the motors. Participants flash with `sf flash` from PCs where the development environment is already installed. To start on your own, [install the development environment](../setup/README.md#english) first.

| Material | Contents |
|----------|----------|
| [Overview](dxh2026/README.md) | Audience, equipment, document list |
| [Participant Handout](dxh2026/handout.md) | Web-flashing and motor-control exercise steps |
| [Slides (PDF)](dxh2026/slides/dxh_workshop.pdf) | Session slides |

### SCI/SICE Tutorial 2026 (1 day)

For control-engineering researchers and educators. Five sessions cover the ecosystem overview, environment setup, sensor data acquisition, motor control and controller input, PID attitude stabilization, and the simulator and analysis tools. This is the entry point if you want to use StampFly as a research platform.

| Material | Contents |
|----------|----------|
| [Preparation and Index](sci_tutorial_2026/README.md) | Timetable and participant preparation |
| [Hands-on Review Guide](sci_tutorial_2026/handson_guide.md) | Reproduce each session's exercises on your own |
| [Cheat Sheet](sci_tutorial_2026/cheatsheet.md) | Commands used on the day |
| [Slides (PDF)](sci_tutorial_2026/slides/sci_tutorial.pdf) | All five sessions |

## 2. About this directory

Materials for every StampFly-ecosystem workshop, course, and hands-on session live under one directory per event. Shared slide assets (TikZ diagrams, images, Beamer style) are consolidated in `_shared/`; each event holds only its own chapter files and main deck.

### Directory Layout

| Directory | Contents |
|-----------|----------|
| `_shared/` | TikZ, images, and Beamer preamble/style shared by every event. See [`_shared/README.md`](_shared/README.md) |
| `stampfly_workshop/` | The standard StampFly workshop (4+1-day format, Lessons 0-13) |
| `dxh2026/` | DXH (Digital Transformation High-school acceleration program) hands-on session for high-school teachers (2026-07-18/19) |
| `sci_tutorial_2026/` | SCI/SICE Tutorial Course 2026 (2026-09-10, for control-engineering researchers) |
| `flight_experience/` | StampFly flight experience sessions for first- and second-year students on campus (from 2026-10-24, held irregularly). A4 handout flyer and pilot guide |

Each event directory follows this basic layout:

```
<event>/
├── README.md, etc.      # Guides, schedules, competition rules — event-specific docs
├── survey/               # Survey materials (if any)
└── slides/
    ├── <deck>.tex         # Main deck source
    ├── <deck>.pdf          # Built PDF (tracked for distribution)
    └── chapters/           # Per-chapter .tex files
```

## 3. Build Instructions

The `Makefile` in this directory owns the build. Each deck compiles with its own `slides/` directory as the working directory; the shared preamble/style are resolved from `_shared/beamer/` via `TEXINPUTS`.

### Prerequisites

```bash
# TeX Live (lualatex + luatexja)
lualatex --version
```

### Build Commands

```bash
cd docs/events

make tikz             # _shared/tikz/*.tex -> PDF -> PNG (into _shared/images/)
make slides           # StampFly Workshop deck (all lessons; same as make workshop)
make dxh              # DXH workshop deck (production, with QR codes)
make dxh-docswell     # DXH deck, Docswell upload variant (no QR codes)
make sci              # SCI/SICE tutorial course deck
make sci-docswell     # Same, Docswell upload variant (no QR codes)
make chapter NAME=led_control   # Fast single-chapter build
                                 # (searches every event's chapters/ for NAME.tex)
make all              # All of the above
make clean            # Remove build artifacts
```

### Building Without the Makefile

```bash
# Single TikZ figure
cd _shared/tikz && lualatex motor_layout.tex

# Any deck (example: SCI tutorial)
cd sci_tutorial_2026/slides
TEXINPUTS=../../_shared/beamer//: lualatex -interaction=nonstopmode sci_tutorial.tex
TEXINPUTS=../../_shared/beamer//: lualatex -interaction=nonstopmode sci_tutorial.tex
```

## 4. Event Index

| Event | Directory | Slides | Date |
|-------|-----------|--------|------|
| StampFly Workshop | [`stampfly_workshop/`](stampfly_workshop/workshop_guide.md) | `stampfly_workshop/slides/stampfly_workshop.pdf` (157 pages) | Ongoing |
| DXH high-school teacher workshop | [`dxh2026/`](dxh2026/README.md) | `dxh2026/slides/dxh_workshop.pdf` (41 pages) | 2026-07-18/19 |
| SCI/SICE Tutorial Course 2026 | [`sci_tutorial_2026/`](sci_tutorial_2026/README.md) | `sci_tutorial_2026/slides/sci_tutorial.pdf` (122 pages) | 2026-09-10 |
| StampFly flight experience | `flight_experience/` | None (handout flyer `flight_experience/flyer.pdf`, one-sided A4; source `flyer.html`; PNG for social media `flyer_sns.png`; pilot guide `flight_experience/pilot_guide.pdf` covering pitch/roll/yaw and the controller layout for Mode 3 and ALT HOLD, one-sided A4, source `pilot_guide.html`; script and design doc for the participant survey on Google Forms in `flight_experience/survey/`) | From 2026-10-24, irregular |

## 5. Adding a New Event

1. Create `docs/events/<new_event>/slides/chapters/` and add per-chapter `.tex` files
2. In the main deck `<new_event>/slides/<deck>.tex`, use `\usepackage{stampfly_slides}` and `\input{preamble}` (resolved automatically via `TEXINPUTS`)
3. Reuse `_shared/tikz/` and `_shared/images/` for existing diagrams; add only new ones
4. Add a new target (e.g. `make new_event`) to the `Makefile`
