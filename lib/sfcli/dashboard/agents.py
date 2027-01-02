"""
The AI agents on this PC, and how the dashboard talks to them
この PC にある AI エージェントと、ダッシュボードからの話しかけ方

Two ways of talking:

- Claude Code is started with file tools only (read, search, edit). It has no
  shell, so it cannot flash, fly or push.
- Every other agent is reached over the Agent Client Protocol (ACP, version 1:
  JSON-RPC lines over stdin/stdout, https://agentclientprotocol.com). The
  dashboard refuses every request to run a command, and writes files itself when
  the agent lets it. But an agent that runs a command without asking cannot be
  stopped from here. The page says so.

話しかけ方は 2 つある。

- Claude Code は、ファイルを読む・探す・編集する道具だけで起動する。シェルがないので、
  書き込みも飛行も push もできない。
- ほかのエージェントとは Agent Client Protocol（ACP、第 1 版。標準入出力で JSON-RPC を
  1 行ずつやり取りする）で話す。コマンドを動かす許可を求められたら断り、任せてくれる
  エージェントならファイルの書き込みもダッシュボードが行う。ただし、許可を求めずに
  コマンドを動かすエージェントは、ここからは止められない。画面にもそう出す。
"""

import json
import os
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, List, Optional, Tuple
from urllib.parse import unquote, urlparse

from . import workspace

# Programs looked for on PATH, with the arguments that make them speak ACP. From the
# registry of the protocol: https://github.com/agentclientprotocol/registry
# PATH から探すプログラムと、ACP で話させる引数。プロトコルの登録簿による
ACP_AGENTS = (
    ("codex-acp", "Codex", ()), ("gemini", "Gemini CLI", ("--acp",)), ("copilot", "GitHub Copilot CLI", ("--acp",)),
    ("cursor-agent", "Cursor", ("acp",)), ("opencode", "OpenCode", ("acp",)), ("goose", "goose", ("acp",)),
    ("qwen", "Qwen Code", ("--acp",)), ("kimi", "Kimi Code", ("acp",)), ("vibe-acp", "Mistral Vibe", ()),
    ("cline", "Cline", ("--acp",)),
)
# OpenCode runs shell commands without asking unless told to ask, and then it is refused
# OpenCode は、尋ねるよう指定しない限り、許可を求めずにシェルのコマンドを動かす。尋ねさせて断る
ENV = {"opencode": {"OPENCODE_PERMISSION": '{"bash": "ask", "webfetch": "ask", "external_directory": "deny"}'}}
PROTOCOL = 1
READ_MAX = 2_000_000


@dataclass(frozen=True)
class Agent:
    id: str
    label: str
    command: Tuple[str, ...]
    files_only: bool        # it has no means to run commands / コマンドを動かす手段がない


@dataclass
class Reply:
    """What one turn with an agent left / エージェントとの 1 回のやり取りの結果"""
    ok: bool = False
    session: Optional[str] = None       # None: the agent forgets, so the next prompt must carry the talk / 覚えていないので、次に経緯も渡す
    error: str = ""
    signed_out: bool = False


def find(extra: str = "") -> List[Agent]:
    """`extra` is a command line given by the user (`sf dashboard --agent`)
    `extra` は利用者が指定したコマンド（`sf dashboard --agent`）"""
    found = []
    if extra:
        try:
            words = tuple(w.strip('"') for w in shlex.split(extra, posix=sys.platform != "win32"))
        except ValueError:      # a quote without its partner / 引用符が閉じていない
            words = ()
        path = shutil.which(words[0]) if words else None
        if path:
            found.append(Agent("custom", Path(words[0]).stem, (path,) + words[1:], False))
    claude = shutil.which("claude")
    if claude:
        found.append(Agent("claude", "Claude Code", (claude,), True))
    for name, label, args in ACP_AGENTS:
        path = shutil.which(name)
        if path:
            found.append(Agent(name, label, (path,) + args, False))
    return found


def claude_signed_in(agent: Agent) -> bool:
    try:
        return subprocess.run([*agent.command, "auth", "status"], stdin=subprocess.DEVNULL, capture_output=True, timeout=30).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return True         # unknown: let the user try / 分からないときは試してもらう


class Sink:
    """Receives what the agent says and does while it works
    作業中のエージェントの言葉と動きを受け取る"""

    def say(self, text: str, more: bool = False) -> None: ...
    def act(self, name: str, what: str) -> None: ...
    def log(self, text: str) -> None: ...


def turn(agent: Agent, tree: Path, target: str, prompt: str, full: str, session: Optional[str], runner, sink: Sink) -> Reply:
    """`prompt` goes on with `session`; `full` tells everything from the start and
    is used when there is no session to go on with.
    `prompt` は `session` の続き。`full` は初めからすべてを伝えるもので、続けられる
    セッションがないときに使う。"""
    if agent.files_only:
        return _claude_turn(agent, tree, target, prompt if session else full, session, runner, sink)
    return _acp_turn(agent, tree, target, prompt, full, session, runner, sink)


# --- Claude Code ------------------------------------------------------------------

def _claude_command(agent: Agent, target: str, session: Optional[str]) -> list:
    # --restricted (Claude Code 2.1.248 or later) keeps the file tools inside the
    # worktree and ignores the user's own settings, whose hooks could run commands
    # --restricted（Claude Code 2.1.248 以降）は、ファイルの道具を作業ツリーの中に閉じ、
    # 利用者の設定を読まない。設定にあるフックはコマンドを動かせるため
    edit = [f"Edit(/{d}/**)" for d in workspace.fixable_dirs(target)]
    return [*agent.command, "-p", "--restricted", "--output-format", "stream-json", "--verbose",
            "--tools", "Read,Grep,Glob,Edit", "--allowedTools", ",".join(["Read", "Grep", "Glob"] + edit),
            "--permission-mode", "dontAsk", "--strict-mcp-config"] + (["--resume", session] if session else [])


def _claude_turn(agent, tree, target, prompt, session, runner, sink) -> Reply:
    reply, plain = Reply(session=session), []

    def line(text: str) -> None:
        try:
            m = json.loads(text)
        except ValueError:
            m = None
        if not isinstance(m, dict):
            if text.strip():
                plain.append(text)
                sink.log(text)
            return
        reply.session = m.get("session_id") or reply.session
        if m.get("type") == "assistant":
            for part in (m.get("message") or {}).get("content") or []:
                if part.get("type") == "text" and part["text"].strip() and not m.get("error"):
                    sink.say(part["text"].strip())
                elif part.get("type") == "tool_use":
                    i = part.get("input") or {}
                    sink.act(str(part.get("name", "")), _short(tree, str(i.get("file_path") or i.get("path") or i.get("pattern") or "")))
        elif m.get("type") == "result":
            reply.ok = not m.get("is_error") and m.get("subtype") == "success"
            if not reply.ok:
                reply.error = str(m.get("result") or m.get("subtype") or "")

    code = runner.run(_claude_command(agent, target, session), tree, data=prompt, on_line=line)
    if code != 0:
        reply.ok = False
        reply.error = reply.error or "\n".join(plain[-5:]) or f"exit code {code}"
    if not reply.ok:
        reply.signed_out = not claude_signed_in(agent)
    return reply


def _short(tree: Path, name: str) -> str:
    return name.replace(str(tree) + os.sep, "").replace(str(tree), ".")


# --- Agent Client Protocol ----------------------------------------------------------

class _Refused(Exception):
    pass


@dataclass
class _Acp:
    """One turn with an ACP agent: start, open the session, ask, listen until it ends
    ACP のエージェントとの 1 回: 起動し、セッションを開き、頼み、終わるまで聞く"""
    tree: Path
    target: str
    prompt: str
    full: str
    wanted: Optional[str]               # the session to go on with / 続きをするセッション
    sink: Sink
    reply: Reply = field(default_factory=Reply)
    done: bool = False
    _send: Callable[[str], None] = lambda text: None
    _next: int = 0
    _waiting: dict = field(default_factory=dict)
    _tools: dict = field(default_factory=dict)
    _asked: bool = False
    _speaking: bool = False
    _keeps: bool = False
    _session: str = ""

    def start(self, send: Callable[[str], None]) -> None:
        self._send = send
        self._ask("initialize", {"protocolVersion": PROTOCOL, "clientInfo": {"name": "sf-dashboard", "title": "sf dashboard", "version": "1"},
                                 "clientCapabilities": {"fs": {"readTextFile": True, "writeTextFile": True}, "terminal": False}}, self._started)

    def _write(self, message: dict) -> None:
        self._send(json.dumps({"jsonrpc": "2.0", **message}, ensure_ascii=False) + "\n")

    def _ask(self, method: str, params: dict, then: Callable[[dict], None], otherwise: Optional[Callable[[dict], None]] = None) -> None:
        self._next += 1
        self._waiting[self._next] = (then, otherwise or self._failed)
        self._write({"id": self._next, "method": method, "params": params})

    def _failed(self, error: dict) -> None:
        data = error.get("data")
        detail = data.get("message") or data.get("details") if isinstance(data, dict) else data if isinstance(data, str) else ""
        self.reply.error = f"{error.get('message', '')} {detail or ''}".strip() or "error"
        self.reply.signed_out = error.get("code") == -32000     # "authentication required" in the protocol / プロトコルの「認証が必要」
        self.done = True

    def _started(self, result: dict) -> None:
        if result.get("protocolVersion") != PROTOCOL:
            return self._failed({"message": f"ACP version {result.get('protocolVersion')} is not supported"})
        self._keeps = bool((result.get("agentCapabilities") or {}).get("loadSession"))
        new = {"cwd": str(self.tree), "mcpServers": []}

        def fresh(_=None) -> None:
            self.prompt = self.full
            self._ask("session/new", new, lambda r: self._opened(str(r.get("sessionId", ""))))
        if self.wanted and self._keeps:
            self._ask("session/load", {"sessionId": self.wanted, **new}, lambda r: self._opened(self.wanted), fresh)
        else:
            fresh()

    def _opened(self, session: str) -> None:
        self._asked, self._session = True, session      # what came before is a replay / ここまでに届いた言葉は、前の話の再生
        self.reply.session = session if self._keeps else None
        self._ask("session/prompt", {"sessionId": session, "prompt": [{"type": "text", "text": self.prompt}]}, self._ended)

    def _ended(self, result: dict) -> None:
        reason = result.get("stopReason")
        self.reply.ok = reason == "end_turn"
        if not self.reply.ok:
            self.reply.error = f"stopped: {reason}"
        self.done = True

    def line(self, text: str) -> None:
        try:
            m = json.loads(text)
        except ValueError:
            m = None
        if not isinstance(m, dict) or m.get("jsonrpc") != "2.0":
            if text.strip():
                self.sink.log(text)
            return
        try:
            self._message(m)
        except (AttributeError, TypeError) as e:        # not in the form the protocol asks for / プロトコルの決めた形ではない
            self._failed({"message": f"unreadable message ({e}): {text[:200]}"})

    def _message(self, m: dict) -> None:
        if "method" not in m:
            key = m.get("id")
            key = int(key) if isinstance(key, str) and key.isdigit() else key
            then, otherwise = self._waiting.pop(key, (None, None))
            if then:
                otherwise(m["error"]) if m.get("error") else then(m.get("result") or {})
            elif m.get("error") and key is None:
                self._failed(m["error"])
            return
        params = m.get("params") or {}
        if "id" not in m:
            if m["method"] == "session/update" and self._asked and params.get("sessionId") == self._session:
                self._update(params.get("update") or {})
            return
        try:
            self._write({"id": m["id"], "result": self._serve(m["method"], params)})
        except _Refused as e:
            self._write({"id": m["id"], "error": {"code": -32603, "message": str(e)}})
        except LookupError:
            self._write({"id": m["id"], "error": {"code": -32601, "message": "Method not found"}})
        except (OSError, ValueError) as e:
            self._write({"id": m["id"], "error": {"code": -32603, "message": f"{type(e).__name__}: {e}"}})

    def _update(self, u: dict) -> None:
        kind = u.get("sessionUpdate")
        if kind == "agent_message_chunk":
            text = (u.get("content") or {}).get("text") or ""
            if text:
                self.sink.say(text, more=self._speaking)
                self._speaking = True
        elif kind in ("tool_call", "tool_call_update"):
            key, before = u.get("toolCallId"), self._tools.get(u.get("toolCallId"))
            self._tools[key] = {**(before or {}), **{k: v for k, v in u.items() if v is not None}}
            if before is None:
                self._speaking = False
                self.sink.act(str(u.get("kind") or "other"), _short(self.tree, str(u.get("title") or "")))

    def _serve(self, method: str, params: dict) -> dict:
        if method == "session/request_permission":
            return {"outcome": self._permission(params)}
        if method == "fs/read_text_file":
            path = self._inside(params.get("path"))
            if path.stat().st_size > READ_MAX:
                raise _Refused("the file is too large")
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)
            first = max(int(params.get("line") or 1), 1) - 1
            limit = params.get("limit")
            return {"content": "".join(lines[first:] if limit is None else lines[first:first + int(limit)])}
        if method == "fs/write_text_file":
            path = self._inside(params.get("path"))
            if not self._may_edit(path) or workspace.is_ignored(self.tree, path):       # an ignored file would not show in the change / git が無視するファイルは、変更に出ない
                raise _Refused("only the C and C++ files of the firmware under test may be changed")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(str(params.get("content", "")), encoding="utf-8", newline="")
            return {}
        raise LookupError(method)

    def _inside(self, name) -> Path:
        name = str(name or "")
        if name.startswith("file:"):
            name = unquote(urlparse(name).path)
        path = (self.tree / name).resolve()
        if not path.is_relative_to(self.tree.resolve()):
            raise _Refused("outside the working folder")
        return path

    def _may_edit(self, path: Path) -> bool:
        return workspace.may_change(path.relative_to(self.tree.resolve()).as_posix(), self.target)

    def _permission(self, params: dict) -> dict:
        call = params.get("toolCall") or {}
        call = {**self._tools.get(call.get("toolCallId"), {}), **{k: v for k, v in call.items() if v is not None}}
        kind, raw, allowed = call.get("kind"), call.get("rawInput"), False
        # `kind` is only the agent's own label: a shell command that reads may be called "read"
        # `kind` はエージェントが付けた名札にすぎない。読むだけのシェルのコマンドを "read" と呼ぶこともある
        command = isinstance(raw, dict) and any(k in raw for k in ("command", "cmd", "argv", "script"))
        if kind in ("read", "search", "edit") and not command:
            try:
                places = [self._inside(p.get("path")) for p in call.get("locations") or []]
                allowed = bool(places) and (kind != "edit" or all(map(self._may_edit, places)))
            except _Refused:
                pass
        # Never "always": that would cover more than the places checked here / 「常に許可」は、ここで見た場所より広く効くので選ばない
        wanted = ("allow_once",) if allowed else ("reject_once", "reject_always")
        for k in wanted:
            for o in params.get("options") or []:
                if o.get("kind") == k:
                    if not allowed:
                        self.sink.act("refused", _short(self.tree, str(call.get("title") or kind or "")))
                    return {"outcome": "selected", "optionId": o.get("optionId")}
        return {"outcome": "cancelled"}


def _acp_turn(agent, tree, target, prompt, full, session, runner, sink) -> Reply:
    talk = _Acp(tree, target, prompt, full, session, sink)
    tail: List[str] = []

    def noise(text: str) -> None:       # the agent's own log / エージェント自身のログ
        tail.append(text)
        del tail[:-5]
        sink.log(text)
    code = runner.talk(list(agent.command), tree, talk, noise, env={**os.environ, **ENV.get(agent.id, {})})
    if not talk.done:
        talk.reply.error = "\n".join(tail) or f"exit code {code}"
    return talk.reply
