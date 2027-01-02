"""
Talk with an AI agent from the page: ask about the code, have it changed, have a
failure fixed
画面から AI エージェントと話す: コードについて聞く、変えてもらう、不合格を直してもらう

The agent works in a separate worktree that starts as a copy of the user's
current sources. When it changed something, the dashboard itself builds that
version and flies the experiment on the SILS; if it fails, the agent is told the
result, up to ROUNDS times. Nothing reaches the user's files until they adopt it.

エージェントは別の作業ツリーで作業する。そこは、利用者の手元の今のソースの写しから始まる。
何か変えたら、ダッシュボード自身がその版をビルドし、SILS で実験を飛ばす。不合格なら結果を
伝えて、ROUNDS 回まで直させる。利用者が採用するまで、利用者のファイルは変わらない。
"""

import json
import shutil
from pathlib import Path

from . import agents, workspace

ROUNDS = 3                  # change, check on the SILS, tell the result, at most this often / 変えて確かめる回数の上限
NOTE_DIR = "logs/dashboard-fix"     # inside the worktree; git ignores logs/ / 作業ツリーの中。logs/ は git の対象外
TEXT_MAX = 20_000           # of one message on the page / 画面に出す 1 つの発言
EVENTS_MAX = 400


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


def _materials(result: dict, diff: str) -> str:
    clue = (f"前に合格したときからの変更が `{NOTE_DIR}/since_last_pass.diff` にあります。原因を探すときは、まずこれを見てください。"
            if diff else "この実験が前に合格した記録はありません。") if not result["ok"] else ""
    return f"""{clue}
材料: `{NOTE_DIR}/experiment.json`（手順と合格の条件）、`{NOTE_DIR}/signals.csv`（高さ・傾き・ずれ・速さの波形）、`{NOTE_DIR}/firmware_log.txt`（ファームウェアが出したログ）。時刻はどれも同じ時計です。最初の 6 秒は起動で、そこから手順が始まります。""".strip()


def _situation(exp: dict, noise: str, result, diff: str) -> str:
    """Where things stand now / 今の状態"""
    what = f"実験「{exp['title'] or exp['name']}」（センサのノイズ: {noise}）"
    if result is None:
        return f"{what}は、今のコードではまだ飛ばしていません。"
    return f"{what}を今のコードで飛ばした結果は、{'合格' if result['ok'] else '不合格'}でした。\n{_result_lines(result)}\n\n{_materials(result, diff)}"


def _first_prompt(text: str, situation: str, target: str, language: str) -> str:
    where = "、".join(f"`{d}/`" for d in workspace.fixable_dirs(target))
    return f"""StampFly の開発ダッシュボードからの依頼です。StampFly は小型ドローンで、このフォルダはその開発用リポジトリの写しです。機体のファームウェアを SILS（実機と同じファームウェアを PC の物理シミュレーションで動かす仕組み）で飛ばして確かめています。

利用者の依頼:
{text}

今の状態:
{situation}

守ること:
- 質問や相談なら、コードを変えずに答えてください。コードを変えるよう頼まれたとき、または不合格の原因を直すよう頼まれたときだけ、変えてください。
- 変えてよいのは {where} の中の C と C++ のファイルだけです。CMake などのビルドの定義、シミュレータ、合格の条件、試験は変えません。
- 直すときは原因を直します。合格の条件に数値を合わせるだけの変更や、安全のための制限・見張りをゆるめる変更はしません。
- 変更は必要な分だけにします。コメントは英語と日本語を併記します。
- ビルドと SILS は、あなたが終えた後にダッシュボードが行い、不合格なら結果を伝えます。コマンドは動かさず、コミットもしません。このリポジトリの CLAUDE.md にある、セッション開始時に読む文書とコミットの決まりは、この作業では省きます。
- 分からないとき、またはコード以外（実験の定義など）が原因のときは、何も変えずにそう書いてください。

返事は{language}で、短く書いてください。見出しと表は使いません。コードを変えたときは、原因または狙い、変えた所、確かめてほしいことを書きます。"""


class _PageSink(agents.Sink):
    def __init__(self, engine):
        self.engine = engine

    def say(self, text: str, more: bool = False) -> None:
        events = self.engine.chat["events"]
        if more and events and events[-1]["kind"] == "ai":
            # A character may arrive in two halves / 1 文字が半分ずつ届くことがある
            joined = (events[-1]["text"] + text).encode("utf-16", "surrogatepass").decode("utf-16", "replace") if text else ""
            last = {**events[-1], "text": joined[:TEXT_MAX]}
            self.engine.set_chat(events=events[:-1] + [last])
        else:
            self.engine.note("ai", text=text[:TEXT_MAX])

    def act(self, name: str, what: str) -> None:
        self.engine.note("act", name=name, text=what[:400])

    def log(self, text: str) -> None:
        self.engine.log(text)


def _transcript(events: list) -> str:
    who = {"you": "利用者", "ai": "あなた"}
    return "\n\n".join(f"{who[e['kind']]}: {e['text']}" for e in events if e["kind"] in who)[-TEXT_MAX:]


def _copy(engine, tree: Path) -> str:
    """Make the tree equal to the user's sources, with the waiting change on top.
    Returns the name of the user's version.
    作業ツリーを利用者のソースと同じにし、採用を待っている変更を重ねる。利用者の版の名前を返す。"""
    from .experiment import ExperimentError
    base = workspace.fingerprint(tree, engine.target)
    if engine.talk["patch"]:
        try:
            workspace.apply_patch(tree, engine.talk["patch"])
        except workspace.GitError:
            raise ExperimentError("AI の変更と、その後に手元で編集した所が重なっています。「採用しない」を押してから、もう一度頼んでください",
                                  "The AI's change and your later edits touch the same lines. Discard the change, then ask again")
    return base


def _fly(engine, tree: Path, exp: dict, noise: str, patch: bytes, base: str, runner) -> dict:
    """Build and fly the changed version, and record what it is worth
    変えた版をビルドして飛ばし、その合否を残す"""
    from .engine import check
    engine.talk.update(patch=patch, checked="")
    engine.set_chat(state="check", diff=patch.decode("utf-8", "replace")[:workspace.DIFF_MAX_CHARS], verdict="", check=None, base=base,
                    experiment={"name": exp["name"], "title": exp["title"] or exp["name"], "noise": noise})
    out = engine._new_run(exp, "_ai")
    engine.log(f"--- {out.name} ---")
    result = check(tree, exp, engine.target, noise, out, runner, engine._stage)
    result["fix"] = True
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    (out / "fix.patch").write_bytes(patch)
    engine._add_run(out, result)
    engine.talk["checked"] = result["code"]
    verdict = "ready" if result["ok"] else "failed" if result["failed_at"] == "judge" else "broken"
    engine.set_chat(check=out.name, verdict=verdict)
    engine.note("verdict", ok=result["ok"], failed_at=result["failed_at"], run=out.name, text="")
    return result


def recheck(engine, exp: dict, noise: str, runner) -> None:
    lock = workspace.lock_fix_tree(engine.root)
    tree = None
    try:
        tree = workspace.prepare_fix_tree(engine.root)
        base = _copy(engine, tree)
        _fly(engine, tree, exp, noise, workspace.fix_patch(tree, engine.target)[0], base, runner)
        engine.set_chat(state=engine.chat["verdict"])
    finally:
        _let_go(lock, tree)


def _let_go(lock, tree) -> None:
    if lock:
        try:
            if tree:
                workspace.leave_fix_tree(tree)
        finally:
            lock.release()


def ask(engine, agent: agents.Agent, text: str, exp: dict, noise: str, language: str, runner) -> None:
    """Runs as a job of the engine and leaves its outcome in engine.chat
    Engine の処理として動き、結果を engine.chat に残す"""
    from .engine import Cancelled
    from .experiment import ExperimentError
    target, talk, sink = engine.target, engine.talk, _PageSink(engine)
    kept = {k: talk[k] for k in ("patch", "checked")}, {k: engine.chat[k] for k in ("diff", "verdict", "check", "base", "experiment")}

    def undone(state: str) -> None:
        """Drop the work in hand; a change that waited before goes on waiting
        途中の作業は捨てる。前から採用を待っていた変更は、そのまま待たせる"""
        talk.update(kept[0], news="前の依頼の作業は途中で終わり、そのときの変更は取り消しました。")
        engine.set_chat(state=state, **kept[1])

    def whole(more: str = "") -> str:
        """Everything from the start, for an agent that remembers nothing
        何も覚えていないエージェントのための、初めからの全部"""
        past = _transcript(engine.chat["events"][:-1] if not more else engine.chat["events"])
        return "\n\n".join(x for x in (rules, f"これまでのやり取り（古い順）:\n{past}" if past else "", news, more) if x)

    lock = tree = None
    try:
        engine._stage("ai", "run")
        lock = workspace.lock_fix_tree(engine.root)
        tree = workspace.prepare_fix_tree(engine.root)
        base = _copy(engine, tree)
        code = workspace.fingerprint(tree, target)
        result = engine.latest_result(exp, noise, code)
        diff = engine.last_pass_diff(result) if result and not result["ok"] else ""
        if result:
            _write_notes(tree, result, diff)
        situation, news = _situation(exp, noise, result, diff), talk["news"]
        rules = _first_prompt(text, situation, target, language)
        prompt, full = f"{news}\n利用者:\n{text}\n\n今の状態:\n{situation}".strip(), whole()
        before = workspace.fix_patch(tree, target)[0]
        for n in range(1, ROUNDS + 1):
            engine.set_chat(state="work", round=n)
            engine._stage("ai", "run")
            reply = agents.turn(agent, tree, target, prompt, full, talk["session"], runner, sink)
            talk.update(session=reply.session, news="")
            patch, outside = workspace.fix_patch(tree, target)
            if outside or not reply.ok:     # never built: a build script could run anything / ビルドしない。ビルドの定義は何でも動かせる
                undone("outside" if outside else "error")
                engine.note("outside" if outside else "signed_out" if reply.signed_out else "error",
                            text=", ".join(outside[:10]) or reply.error[:TEXT_MAX])
                engine._stage("ai", "ng")
                return
            engine._stage("ai", "ok")
            if patch == before and (not patch or talk["checked"] == code):
                # Only an answer; an earlier change keeps its verdict / 返事だけ。前の変更の合否はそのまま
                engine.set_chat(state=engine.chat["verdict"] or "answered")
                return
            if not patch:
                talk.update(patch=b"", checked="")
                engine.set_chat(state="answered", diff="", verdict="", check=None, experiment=None)
                return
            result = _fly(engine, tree, exp, noise, patch, base, runner)
            if result["ok"] or n == ROUNDS:
                engine.set_chat(state=engine.chat["verdict"])
                return
            diff, before, code = engine.last_pass_diff(result), patch, result["code"]
            _write_notes(tree, result, diff)
            prompt = ("変えた後のビルドと SILS の結果です。不合格です。\n\n" + _result_lines(result)
                      + f"\n\n`{NOTE_DIR}/` の材料も、この結果のものに替えました。原因を見直して直してください。"
                        f"前の変更が見当違いなら元に戻してください。この依頼の変更では不合格が避けられないなら、変えずにその理由を書いてください。返事は{language}で、短く書いてください。")
            full = whole(prompt)
    except Cancelled:
        undone("stopped")
        raise
    except (workspace.GitError, OSError, ExperimentError) as e:
        undone("error")
        engine.note("error", text=getattr(e, "text", {}).get("ja" if language == "日本語" else "en", str(e)))
        raise
    except Exception:
        undone("error")         # the engine tells what broke / 何が起きたかは engine が出す
        raise
    finally:
        _let_go(lock, tree)
