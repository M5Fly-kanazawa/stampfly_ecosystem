"""
Local web server for the SLAM dashboard (standard library only).
SLAM ダッシュボードのローカル Web サーバ（標準ライブラリのみ）。

Serves the page, three.js and the airframe meshes where they already live in the repository,
and either recorded flights (`flights.json` lists them) or a running one (`live`, server-sent events).
ページ、three.js、機体の形状データをリポジトリ内の置き場所からそのまま配り、
記録した飛行（一覧は `flights.json`）か、実行中の飛行（`live`、server-sent events）を渡す。

@design docs/plans/tof-slam.md  [--]
"""

from __future__ import annotations

import base64
import json
import shutil
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parent / "shared" / "assets"

# URL prefix -> folder on disk; anything else is refused
# URL の先頭とフォルダの対応。これ以外は拒否する
FOLDERS = {
    "vendor/three/": ASSETS / "vendor" / "three",
    "": HERE / "dashboard",
}
PARTS = ("frame", "pcb", "m5stamps3", "battery", "battery_adapter",
         *(f"motor_{c}" for c in ("fl", "fr", "rl", "rr")),
         *(f"propeller_{c}" for c in ("fl", "fr", "rl", "rr")))


def meshes_json() -> bytes:
    """The airframe parts (binary STL) as one JSON object of base64 texts: some hosts refuse .stl files.
    機体の部品（バイナリ STL）を base64 にして 1 つの JSON にまとめる。.stl を配らないサーバがあるため。"""
    folder = ASSETS / "meshes" / "parts"
    parts = {part: base64.b64encode((folder / f"{part}.stl").read_bytes()).decode() for part in PARTS}
    return ("{\n" + ",\n".join(f'"{name}": "{data}"' for name, data in parts.items()) + "\n}\n").encode()


def index_entry(recording: Path) -> dict:
    """What the room picker shows about one recording. / 部屋を選ぶ画面に出す、記録 1 つの要約。"""
    records = json.loads(recording.read_text(encoding="utf-8"))
    header = next(r for r in records if r["type"] == "header")
    summary = next((r for r in records if r["type"] == "summary"), None)
    if summary is None:
        raise ValueError(f"{recording}: the flight was not finished")
    path = [r["slam"][:2] for r in records if r["type"] == "frame"][::5]
    return {"file": f"flights/{recording.stem}.json", "room": header["room"], "title": header["title"], "seed": header["seed"],
            **{key: header[key] for key in ("about", "group", "room_bounds", "boxes", "outline")},
            "completed": summary["completed"], "coverage": summary["map_slam"]["coverage"],
            "final": summary["position_final_slam_m"], "loops": summary["loops"], "path": path}


class LiveFlight:
    """Records of a running flight, shared between its thread and the browsers.
    実行中の飛行の記録。飛行のスレッドとブラウザの間で共有する。"""

    def __init__(self) -> None:
        self.records: list[str] = []
        self.finished = False
        self._changed = threading.Condition()

    def add(self, record: dict) -> None:
        with self._changed:
            self.records.append(json.dumps(record, ensure_ascii=False))
            self._changed.notify_all()

    def finish(self) -> None:
        with self._changed:
            self.finished = True
            self._changed.notify_all()

    def wait_from(self, index: int, timeout: float = 5.0) -> tuple[list[str], bool]:
        """New records after `index`, waiting for one if needed. / `index` 以降の新しい記録。"""
        with self._changed:
            self._changed.wait_for(lambda: len(self.records) > index or self.finished, timeout)
            return self.records[index:], self.finished


class _Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, recordings: dict, index: list, live: LiveFlight | None, **kwargs) -> None:
        self.recordings, self.index, self.live = recordings, index, live
        super().__init__(*args, **kwargs)

    def do_GET(self) -> None:  # noqa: N802 (name fixed by the base class)
        path = self.path.split("?")[0].lstrip("/")
        if path == "mode.json":
            self._send_json(json.dumps({"live": self.live is not None}).encode())
        elif path == "meshes.json":
            self._send_json(meshes_json())
        elif path == "flights.json":
            self._send_json(json.dumps(self.index, ensure_ascii=False).encode())
        elif path in self.recordings:
            self._send_json(self.recordings[path].read_bytes())
        elif path == "live" and self.live:
            self._stream()
        else:
            super().do_GET()

    def translate_path(self, path: str) -> str:
        path = path.split("?")[0].lstrip("/") or "index.html"
        for prefix, folder in FOLDERS.items():
            if path.startswith(prefix):
                target = (folder / path[len(prefix):]).resolve()
                inside = target.is_relative_to(folder.resolve())
                return str(target if inside else HERE / "refused")
        return str(HERE / "refused")

    def _send_json(self, body: bytes) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        sent, finished = 0, False
        try:
            while not finished:
                records, finished = self.live.wait_from(sent)
                sent += len(records)
                self.wfile.write(f"data: [{','.join(records)}]\n\n".encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass  # the browser was closed / ブラウザが閉じられた

    def log_message(self, *args) -> None:
        pass


def make_server(port: int, recordings: list[Path] = (), live: LiveFlight | None = None) -> ThreadingHTTPServer:
    """Server on localhost only; port 0 picks a free one. / localhost だけで待ち受ける。0 は空き番号。"""
    index = [index_entry(path) for path in recordings]
    files = {entry["file"]: path for entry, path in zip(index, recordings)}
    server = ThreadingHTTPServer(("127.0.0.1", port), partial(_Handler, recordings=files, index=index, live=live))
    server.daemon_threads = True
    return server


def export_site(recordings: list[Path], target: Path) -> None:
    """Copy page, libraries, meshes and flights into a folder any web server can serve.
    ページ・ライブラリ・形状データ・飛行の記録を、どの Web サーバでも配れるフォルダへ写す。"""
    target.mkdir(parents=True, exist_ok=True)
    for file in (HERE / "dashboard").iterdir():
        shutil.copy(file, target / file.name)
    shutil.copytree(ASSETS / "vendor" / "three", target / "vendor" / "three", dirs_exist_ok=True)
    (target / "meshes.json").write_bytes(meshes_json())
    index = [index_entry(path) for path in recordings]
    (target / "flights").mkdir(exist_ok=True)
    for entry, path in zip(index, recordings):
        shutil.copy(path, target / entry["file"])
    (target / "flights.json").write_text(json.dumps(index, ensure_ascii=False), encoding="utf-8")
    (target / "mode.json").write_text('{"live": false}\n')
