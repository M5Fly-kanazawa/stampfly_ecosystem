"""
The page of `sf dashboard` and its API, for this PC only
`sf dashboard` の画面と API。この PC だけで受け付ける

The API starts programs, so it must not answer anyone else: the server listens
on 127.0.0.1, checks the Host header (a web page elsewhere could point its own
name at 127.0.0.1), and wants a token that only the page it served knows.

API はプログラムを動かすので、ほかの人に応えてはならない。127.0.0.1 だけで待ち受け、
Host ヘッダを確かめ（よその Web ページが自分の名前を 127.0.0.1 に向けうるため）、
自分が配った画面だけが知る合い言葉を求める。
"""

import json
import secrets
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from ..utils import console, editor, platform
from ..utils.paths import paths
from . import agents, experiment as xp, workspace
from .engine import NOISE, Engine

ASSETS = Path(__file__).resolve().parent.parent / "assets" / "dashboard"
BODY_MAX = 200_000
TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css"}


class Server(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows this option would let a second server share the port
    # Windows でこれを有効にすると、2 つ目のサーバが同じポートを使えてしまう
    allow_reuse_address = sys.platform != "win32"

    def __init__(self, port: int, engine: Engine):
        super().__init__(("127.0.0.1", port), Handler)
        self.engine = engine
        self.token = secrets.token_urlsafe(24)
        self.hosts = {f"127.0.0.1:{self.server_port}", f"localhost:{self.server_port}"}


class Handler(BaseHTTPRequestHandler):
    server: Server

    def log_message(self, *args) -> None:
        pass

    def _send(self, body: bytes, content_type: str, code: int = 200) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Security-Policy", "default-src 'self'; style-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data: blob:; frame-ancestors 'none'; form-action 'none'")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, value, code: int = 200) -> None:
        self._send(json.dumps(value).encode("ascii"), "application/json", code)

    def _error(self, code: int, ja: str, en: str) -> None:
        self._json({"error": {"ja": ja, "en": en}}, code)

    def _host_ok(self) -> bool:
        if self.headers.get("Host") in self.server.hosts:
            return True
        self._error(403, "この PC からだけ使えます", "This PC only")
        return False

    def do_GET(self) -> None:
        if not self._host_ok():
            return
        url = urlparse(self.path)
        query = {k: v[0] for k, v in parse_qs(url.query).items()}
        engine = self.server.engine
        if url.path == "/":
            threading.Thread(target=engine.find_agents, daemon=True).start()     # asks Claude Code, which takes a second / Claude Code に聞くので 1 秒ほどかかる
            page = (ASSETS / "index.html").read_text(encoding="utf-8").replace("{{TOKEN}}", self.server.token)
            return self._send(page.encode("utf-8"), "text/html")
        if url.path in ("/app.js", "/style.css"):
            p = ASSETS / url.path[1:]
            return self._send(p.read_bytes(), TYPES[p.suffix])
        if url.path == "/vendor/plotly.min.js":
            return self._send((paths.root() / "tools/log_analyzer/vendor/plotly.min.js").read_bytes(), "text/javascript")
        if url.path == "/api/state":
            return self._json(engine.snapshot())
        if url.path == "/api/experiments":
            saved = xp.load_all()
            return self._json({"experiments": saved, "keys": {e["name"]: {n: workspace.experiment_key(e, n) for n in NOISE} for e in saved}, "verbs": xp.VERBS, "signals": xp.SIGNALS, "stats": xp.STATS})
        if url.path == "/api/run":
            result = engine.run_result(query.get("id", ""))
            return self._json(result) if result else self._error(404, "記録がありません", "No such run")
        if url.path == "/api/events":
            return self._events()
        self._error(404, "ありません", "Not found")

    def _events(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        engine, version, log_from = self.server.engine, -1, 0
        try:
            while True:
                new = engine.wait(version, timeout=15)
                if new == version:
                    self.wfile.write(b": still here\n\n")
                else:
                    state = engine.snapshot(log_from)
                    version, log_from = state["version"], state["log"]["from"] + len(state["log"]["lines"])
                    self.wfile.write(f"data: {json.dumps(state)}\n\n".encode("ascii"))
                self.wfile.flush()
                time.sleep(0.15)        # a build prints many lines; send them together / ビルドの行はまとめて送る
        except OSError:
            return                      # the page was closed / 画面が閉じられた

    def do_POST(self) -> None:
        if not self._host_ok():
            return
        if not secrets.compare_digest(self.headers.get("X-SF-Token", "").encode(), self.server.token.encode()):
            return self._error(403, "画面を読み込み直してください", "Reload the page")
        try:
            length = int(self.headers.get("Content-Length", 0))
            if length > BODY_MAX:
                return self._error(413, "大きすぎます", "Too large")
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError
        except ValueError:
            return self._error(400, "読めない内容です", "Unreadable request")
        try:
            self._act(urlparse(self.path).path, body)
        except xp.ExperimentError as e:
            self._json({"error": e.text}, 400)

    def _act(self, path: str, body: dict) -> None:
        engine = self.server.engine
        started = None
        if path == "/api/check":
            started = engine.start_check(body.get("experiment"), str(body.get("noise", "n1")))
        elif path == "/api/ask":
            started = engine.start_ask(str(body.get("text", "")), body.get("experiment"), str(body.get("noise", "n1")),
                                       str(body.get("agent", "")), str(body.get("lang", "ja")))
        elif path == "/api/recheck":
            started = engine.start_recheck(body.get("experiment"), str(body.get("noise", "n1")))
        elif path == "/api/newchat":
            if engine.job or engine.talk["patch"]:
                raise xp.ExperimentError("AI の変更を採用するかどうかを先に決めてください", "Decide on the AI's change first")
            engine.new_chat()
        elif path == "/api/look":
            started = engine.start_look()
        elif path == "/api/role":
            engine.tell_role(str(body.get("port", "")), str(body.get("serial", "")), str(body.get("role", "")))
        elif path == "/api/flash":
            started = engine.start_flash(str(body.get("port", "")), str(body.get("serial", "")))
        elif path == "/api/link":
            started = engine.start_link(str(body.get("address", "")))
        elif path == "/api/record":
            seconds = body.get("seconds", 0)
            started = engine.start_record(str(body.get("address", "")), float(seconds) if isinstance(seconds, (int, float)) else -1, str(body.get("memo", "")))
        elif path == "/api/memo":
            engine.set_memo(str(body.get("id", "")), str(body.get("memo", "")))
        elif path == "/api/folder":
            threading.Thread(target=platform.open_file_manager, args=(engine.folder_of(str(body.get("id", ""))),), daemon=True).start()
        elif path == "/api/cancel":
            engine.cancel()
        elif path == "/api/adopt":
            engine.adopt()
        elif path == "/api/discard":
            engine.discard()
        elif path == "/api/target":
            if engine.job:
                raise xp.ExperimentError("実行中は変えられません", "Busy")
            engine.set_target(str(body.get("target", "")))
        elif path == "/api/save":
            xp.save(body.get("experiment"), str(body.get("opened_as", "")))
        elif path == "/api/edit":
            self._open_editor()
        else:
            return self._error(404, "ありません", "Not found")
        if started is False:
            return self._error(409, "ほかの処理が動いています", "Another job is running")
        self._json({"ok": True})

    def _open_editor(self) -> None:
        engine = self.server.engine
        found = editor.find_editor()
        if not found or editor.is_terminal_editor(found[1]):
            raise xp.ExperimentError("画面のあるエディタが見つかりません（VS Code など）", "No graphical editor found (such as VS Code)")
        folder = engine.root / ("firmware/vehicle" if engine.target == "vehicle" else f"firmware/{engine.target}")
        threading.Thread(target=editor.launch, args=(found[1] + [str(folder)],), daemon=True).start()


def serve(port: int, open_browser: bool, agent: str = "") -> int:
    engine = Engine(paths.root(), paths.root() / "logs" / "dashboard", agent)
    if agent and not any(a.id == "custom" for a in agents.find(agent)):
        console.error(f"--agent: no such program: {agent}")
        return 1
    try:
        httpd = Server(port, engine)
    except OSError as e:
        console.error(f"Port {port} is not available ({e}). Try `sf dashboard --port <other>`")
        return 1

    engine.recover_recordings()

    def watch():
        while True:
            time.sleep(1.5)
            try:
                engine.refresh_code()
                engine.refresh_devices()
            except Exception as e:      # the page would go on showing old code as the current one / 画面が古いコードを今のものとして出し続けてしまう
                engine.log(f"watch: {e!r}")
    threading.Thread(target=watch, daemon=True).start()

    url = f"http://127.0.0.1:{httpd.server_port}/"
    console.info(f"Dashboard: {url}  (this PC only)")
    console.info("Ctrl-C to stop")
    if open_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print()
        console.info("Stopped")
    finally:
        engine.cancel(at_once=True)
        end = time.time() + 30
        while engine.job == "record" and time.time() < end:     # let it save the flight / 飛行を保存させる
            time.sleep(0.1)
        httpd.server_close()
    return 0
