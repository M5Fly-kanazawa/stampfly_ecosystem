"""
Have Claude Code look for the cause of a failed run and fix it
不合格になった実行の原因を、Claude Code に調べて直してもらう

Claude Code gets file tools only: read, search and edit. It has no shell, so it
cannot flash, fly or push. It works in a separate worktree, and the dashboard
itself builds and flies the fix there with the original experiment. Nothing
reaches the user's files until they adopt the fix.

Claude Code に渡すのは、ファイルを読む・探す・編集する道具だけである。シェルは渡さない
ので、書き込みも飛行も push もできない。作業は別の作業ツリーで行い、直しのビルドと
SILS での確認は、元の実験の定義を使ってダッシュボード自身が行う。利用者が採用するまで、
利用者のファイルは変わらない。
"""

import json
import os
import shutil
from pathlib import Path
from typing import Optional

from . import workspace

ROUNDS = 3                  # fix, check on the SILS, tell the result, at most this often / 直して確かめる回数の上限
NOTE_DIR = "logs/dashboard-fix"     # inside the worktree; git ignores logs/ / 作業ツリーの中。logs/ は git の対象外
EVENT_MAX = 400


def find_claude() -> Optional[str]:
    return shutil.which("claude")


def _result_lines(result: dict) -> str:
    """The verdict in words the prompt can carry / 合否を文にしたもの"""
    if result["failed_at"] in ("build", "fly"):
        what = "ビルド" if result["failed_at"] == "build" else "SILSの実行"
        return f"{what}に失敗しました。出力の最後:\n" + "\n".join(result["tail"][-60:])
    names = {"finite": "数値の異常がない", "took_off": "離陸した", "landed": "最後に着陸している"}
    lines = []
    for c in result["checks"]:
        value = "測れない" if c["value"] is None and c["key"] == "criterion" else "" if c["value"] is None else f"{c['value']:.4g} {c['unit']}"
        span = f"（条件 {c['min']:g}〜{c['max']:g} {c['unit']}、手順 {c['step']} の {c['from']:g}〜{c['to']:g} 秒の {c['stat']}）" if c["key"] == "criterion" else ""
        lines.append(f"- {'合格' if c['ok'] else '不合格'}: {c.get('label') or names[c['key']]} {value}{span}")
    return "\n".join(lines)


def _write_notes(tree: Path, result: dict, diff: str) -> None:
    notes = tree / NOTE_DIR
    shutil.rmtree(notes, ignore_errors=True)
    notes.mkdir(parents=True)
    (notes / "experiment.json").write_text(json.dumps(result["experiment"], ensure_ascii=False, indent=2), encoding="utf-8")
    (notes / "firmware_log.txt").write_text("\n".join(result["text"]), encoding="utf-8")
    (notes / "since_last_pass.diff").write_text(diff, encoding="utf-8")
    rows = ["signal,source,time_s,value"]
    for signal, sources in result["curves"].items():
        for source, c in sources.items():
            kind = result["source"] if source == "used" else "estimate"
            rows += [f"{signal},{kind},{t},{v}" for t, v in list(zip(c["t"], c["v"]))[::3]]
    (notes / "signals.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")


def _prompt(result: dict, diff: str, hint: str, target: str) -> str:
    where = "、".join(f"`{d}/`" for d in workspace.fixable_dirs(target))
    clue = (f"前に合格したときからの変更が `{NOTE_DIR}/since_last_pass.diff` にあります。まずこれを見てください。"
            if diff else "この実験が前に合格した記録はありません。")
    extra = f"\n利用者からの一言（手がかりとして扱う）:\n{hint}\n" if hint.strip() else ""
    return f"""StampFly の機体ファームウェアを SILS（実機と同じファームウェアを PC の物理シミュレーションで動かす仕組み）で飛ばしたところ、実験「{result['experiment']['title']}」が不合格でした。原因を調べて、コードを直してください。

結果（ノイズ: {result['noise']}）:
{_result_lines(result)}

{clue}
そのほかの材料: `{NOTE_DIR}/experiment.json`（手順と合格の条件）、`{NOTE_DIR}/signals.csv`（高さ・傾き・ずれ・速さの波形）、`{NOTE_DIR}/firmware_log.txt`（ファームウェアが出したログ）。時刻はどれも同じ時計です。最初の 6 秒は起動で、そこから手順が始まります。
{extra}
守ること:
- 変えてよいのは {where} の中の C と C++ のファイルだけです。CMake などのビルドの定義、シミュレータ、合格の条件、試験は変えません。
- 原因を直します。合格の条件に数値を合わせるだけの変更や、安全のための制限・見張りをゆるめる変更はしません。
- 変更は原因に必要な分だけにします。コメントは英語と日本語を併記します。
- ビルドと SILS は、あなたが終えた後にダッシュボードが行い、結果を伝えます。コマンドは使えず、コミットも要りません。このリポジトリの CLAUDE.md にある、セッション開始時に読む文書とコミットの決まりは、この作業では省きます。
- 原因が分からないとき、またはコード以外（実験の定義など）が原因のときは、何も変えずにそう書いてください。

最後に、日本語で短くまとめてください: 原因、直した所、確かめてほしいこと。"""


def _command(claude: str, target: str, session: Optional[str]) -> list:
    # --restricted (Claude Code 2.1.248 or later) keeps the file tools inside the
    # worktree and ignores the user's own settings, whose hooks could run commands
    # --restricted（Claude Code 2.1.248 以降）は、ファイルの道具を作業ツリーの中に閉じ、
    # 利用者の設定を読まない。設定にあるフックはコマンドを動かせるため
    edit = [f"Edit(/{d}/**)" for d in workspace.fixable_dirs(target)]
    return [claude, "-p", "--restricted", "--output-format", "stream-json", "--verbose",
            "--tools", "Read,Grep,Glob,Edit", "--allowedTools", ",".join(["Read", "Grep", "Glob"] + edit),
            "--permission-mode", "dontAsk", "--strict-mcp-config"] + (["--resume", session] if session else [])


class _Stream:
    """Turns the JSON lines of Claude Code into lines for the page
    Claude Code が出す JSON の行を、画面に出す行に直す"""

    def __init__(self, engine, tree: Path):
        self.engine, self.tree = engine, tree
        self.session: Optional[str] = None
        self.final = ""
        self.plain = ""
        self.error = False
        self.finished = False

    def _event(self, kind: str, text: str) -> None:
        f = self.engine.fix
        self.engine.fix = {**f, "events": f["events"] + [{"kind": kind, "text": text[:EVENT_MAX]}]}
        self.engine._changed()

    def line(self, text: str) -> None:
        try:
            m = json.loads(text)
        except ValueError:
            m = None
        if not isinstance(m, dict):
            if text.strip():
                self.plain = text
                self.engine.log(text)       # a plain error message, such as "not logged in" / 素のエラー文
            return
        self.session = m.get("session_id") or self.session
        if m.get("type") == "assistant":
            for part in (m.get("message") or {}).get("content") or []:
                if part.get("type") == "text" and part["text"].strip():
                    self._event("say", part["text"].strip())
                elif part.get("type") == "tool_use":
                    i = part.get("input") or {}
                    name = str(i.get("file_path") or i.get("path") or i.get("pattern") or "")
                    self._event(part.get("name", ""), name.replace(str(self.tree) + os.sep, ""))
        elif m.get("type") == "result":
            self.finished = True
            self.error = bool(m.get("is_error")) or m.get("subtype") != "success"
            self.final = str(m.get("result") or "")


def fix(engine, run_id: str, result: dict, hint: str, runner) -> None:
    """Runs as a job of the engine and leaves its outcome in engine.fix
    Engine の処理として動き、結果を engine.fix に残す"""
    from .engine import Cancelled, check
    from .experiment import ExperimentError
    root, target = engine.root, result["target"]

    def update(**kw) -> None:
        engine.fix = {**engine.fix, **kw}
        engine._changed()

    lock = tree = None
    try:
        lock = workspace.lock_fix_tree(root)
        tree = workspace.prepare_fix_tree(root)
        diff = engine.last_pass_diff(result)
        _write_notes(tree, result, diff)
        text, session = _prompt(result, diff, hint, target), None
        for n in range(1, ROUNDS + 1):
            update(rounds=n, state="work")
            engine._stage("fix", "run")
            stream = _Stream(engine, tree)
            code = runner.run(_command(find_claude(), target, session), tree, data=text, on_line=stream.line)
            if code != 0 or not stream.finished or stream.error:
                update(state="error", summary=stream.final or stream.plain)
                engine._stage("fix", "ng")
                return
            session = stream.session
            patch, outside = workspace.fix_patch(tree, target)
            shown = patch.decode("utf-8", "replace")
            update(summary=stream.final, diff=shown[:workspace.DIFF_MAX_CHARS], outside=outside)
            if outside or not patch:
                update(state="outside" if outside else "nothing")
                engine._stage("fix", "ng")
                return
            update(state="check")
            out = engine._new_run(result["experiment"], "_fix")
            engine.log(f"--- {out.name} ---")
            verdict = check(tree, result["experiment"], target, result["noise"], out, runner)
            verdict["fix"] = True
            (out / "result.json").write_text(json.dumps(verdict, ensure_ascii=False), encoding="utf-8")
            (out / "fix.patch").write_bytes(patch)
            engine._add_run(out, verdict)
            update(check=out.name)
            if verdict["ok"]:
                update(state="ready")
                engine._stage("fix", "ok")
                return
            _write_notes(tree, verdict, diff)
            text = ("直した後のビルドと SILS の結果です。まだ不合格です。\n\n" + _result_lines(verdict)
                    + f"\n\n`{NOTE_DIR}/` の材料も、この結果のものに替えました。原因を見直して直してください。"
                      "前の直しが見当違いなら元に戻してください。最後に、日本語で短くまとめてください: 原因、直した所、確かめてほしいこと。")
        update(state="failed")
        engine._stage("fix", "ng")
    except Cancelled:
        update(state="stopped")
        raise
    except (workspace.GitError, OSError) as e:
        update(state="error", summary=str(e))
        raise
    except ExperimentError:
        update(state="error", summary="")
        raise
    finally:
        if lock:
            try:
                if tree:
                    workspace.leave_fix_tree(tree)
            finally:
                lock.release()
