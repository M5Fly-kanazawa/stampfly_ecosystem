"""
Jobs of the dashboard: check the code on the SILS, have it fixed, adopt the fix
ダッシュボードの処理: コードを SILS で確かめる、直してもらう、直しを採用する

One job runs at a time. Every step is an existing `sf` command in a child
process, so the page shows what the terminal would show.

同時に動くのは 1 つだけ。各工程は既存の `sf` コマンドを子プロセスで動かすので、画面には
端末と同じ内容が出る。
"""

import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional

from . import experiment as xp
from . import fixer, workspace
from .judge import judge

NOISE = ("off", "n0", "n1", "n2")
LOG_LINES = 1500
RUNS_KEPT = 50


class Cancelled(Exception):
    pass


def _say(ja: str, en: str) -> dict:
    return {"ja": ja, "en": en}


class Runner:
    """Runs child processes one after another and can stop the current one with
    everything it started (ninja and the emulator run below `sf`).
    子プロセスを順に動かす。止めるときは、その下で動くもの（ninja やエミュレータ）も
    まとめて止める。"""

    def __init__(self, on_line: Callable[[str], None]):
        self.on_line = on_line
        self._proc: Optional[subprocess.Popen] = None
        self._lock = threading.Lock()
        self.cancelled = False

    def run(self, cmd: List[str], cwd: Path, env: Optional[dict] = None, data: Optional[str] = None,
            on_line: Optional[Callable[[str], None]] = None) -> int:
        group = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if sys.platform == "win32"
                 else {"start_new_session": True})
        with self._lock:
            if self.cancelled:
                raise Cancelled()
            self._proc = proc = subprocess.Popen(
                cmd, cwd=cwd, env=env, stdin=subprocess.PIPE if data is not None else subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", **group)
        if data is not None:
            try:
                proc.stdin.write(data)
                proc.stdin.close()
            except OSError:
                pass        # the child ended early; its exit code tells / 子が先に終わった。終了コードで分かる
        for line in proc.stdout:
            (on_line or self.on_line)(line.rstrip("\r\n"))
        code = proc.wait()
        with self._lock:
            self._proc = None
            if self.cancelled:
                raise Cancelled()
        return code

    def cancel(self) -> None:
        with self._lock:
            self.cancelled = True
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return
            if sys.platform == "win32":
                subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], capture_output=True)
            else:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


def sf(root: Path, *args: str) -> tuple:
    """Command line and environment of the `sf` that belongs to `root`
    `root` にある `sf` を動かすコマンドと環境変数"""
    old = os.environ.get("PYTHONPATH")
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(root / "lib")] + ([old] if old else [])),
               PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8", PYTHONUTF8="1", SF_ROOT_OVERRIDE=str(root))
    return [sys.executable, "-m", "sfcli", *args], env


def check(root: Path, exp: dict, target: str, noise: str, out: Path, runner: Runner,
          stage: Callable[[str, str], None] = lambda name, state: None) -> dict:
    """Build the sources under `root`, fly the experiment on the SILS, judge it.
    Writes the scenario, the flight log and result.json into `out`.
    `root` のソースをビルドし、SILS で実験を飛ばし、合否を判定する。シナリオ、
    フライトログ、result.json を `out` に書く。"""
    out.mkdir(parents=True, exist_ok=True)
    result = {"ok": False, "experiment": exp, "target": target, "noise": noise, "time": time.time(),
              "code": workspace.fingerprint(root, target), "tree": workspace.snapshot(root, target), "key": workspace.experiment_key(exp, noise),
              "failed_at": None, "checks": [], "curves": {}, "text": []}
    tail: List[str] = []

    def line(text: str) -> None:
        tail.append(text)
        del tail[:-80]
        runner.on_line(text)

    def finish(failed_at: Optional[str]) -> dict:
        result["failed_at"] = failed_at
        result["tail"] = tail if failed_at else []
        (out / "result.json").write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
        return result

    stage("build", "run")
    cmd, env = sf(root, "sils", "build", "--target", target)
    if runner.run(cmd, root, env, on_line=line) != 0:
        stage("build", "ng")
        return finish("build")
    if workspace.fingerprint(root, target) != result["code"]:
        # The verdict would be recorded for code that was not the one flown
        # 飛ばしたものと違うコードの合否として記録してしまう
        raise xp.ExperimentError("ビルドの間にコードが変わりました。もう一度確かめてください",
                                 "The code changed during the build. Check again")
    stage("build", "ok")

    stage("fly", "run")
    text, seconds, starts = xp.to_scenario(exp)
    scenario = out / f"{exp['name']}.scn"
    scenario.write_text(text, encoding="utf-8")
    produced = root / "simulator" / "sils" / "viz" / f"out_scn_{exp['name']}"
    for old in produced.glob("*.sflog.zip"):
        old.unlink()        # so that a failed run cannot be judged by an old log / 失敗した回を古いログで判定しない
    cmd, env = sf(root, "sils", "scenario", str(scenario), "--target", target,
                  "--duration", str(int(seconds * 1e6)), "--noise", noise)
    env["SF_SILS_SKIP_FRESHNESS_CHECK"] = "1"      # built just now / たった今ビルドした
    code = runner.run(cmd, root, env, on_line=line)
    logs = sorted(produced.glob("*.sflog.zip"))
    if code != 0 or not logs:
        stage("fly", "ng")
        return finish("fly")
    stage("fly", "ok")

    stage("judge", "run")
    bundle = out / logs[-1].name
    shutil.copyfile(logs[-1], bundle)
    result.update(judge(bundle, exp, starts), log=bundle.name, starts=starts)
    stage("judge", "ok" if result["ok"] else "ng")
    return finish(None if result["ok"] else "judge")


class Engine:
    """State shown by the page, and the jobs that change it
    画面に出す状態と、それを変える処理"""

    def __init__(self, root: Path, runs: Path):
        self.root, self.runs_dir = root, runs
        self._cond = threading.Condition()
        self._reading = threading.Lock()
        self._runner: Optional[Runner] = None
        self._version = 0
        self._stamp = None
        self._log: List[str] = []
        self._log_start = 0
        self.job: Optional[str] = None
        self.stages = {}
        self.message: Optional[dict] = None
        self.fix: Optional[dict] = None
        self.target = "vehicle"
        self.code = {"fingerprint": "", "files": [], "diff": "", "head": ""}
        self.history = self._load_history()
        self.refresh_code()

    # --- state / 状態 ---

    def _changed(self) -> None:
        with self._cond:
            self._version += 1
            self._cond.notify_all()

    def wait(self, version: int, timeout: float) -> int:
        with self._cond:
            self._cond.wait_for(lambda: self._version != version, timeout)
            return self._version

    def log(self, text: str) -> None:
        with self._cond:
            self._log.append(text)
            extra = len(self._log) - LOG_LINES
            if extra > 0:
                del self._log[:extra]
                self._log_start += extra
        self._changed()

    def snapshot(self, log_from: int = 0) -> dict:
        with self._cond:
            start = max(log_from, self._log_start)
            return {"version": self._version, "job": self.job, "stages": dict(self.stages), "message": self.message,
                    "target": self.target, "targets": workspace.targets(self.root), "code": self.code, "fix": self.fix,
                    "history": self.history, "claude": fixer.find_claude() is not None,
                    "log": {"from": start, "lines": self._log[start - self._log_start:]}}

    def refresh_code(self) -> None:
        """Called every second or two; reads file contents only after a change
        1〜2 秒ごとに呼ばれる。ファイルの中身は、変更があったときだけ読む"""
        with self._reading:     # the watcher and a request may come together / 見張りと操作が重なることがある
            try:
                target = self.target
                stamp = (target, workspace.stamp(self.root, target))
                if stamp == self._stamp:
                    return
                code = {"fingerprint": workspace.fingerprint(self.root, target), **workspace.changes(self.root, target)}
            except OSError:
                return          # a file vanished while reading; try again next time / 読む間に消えた。次回また見る
            self._stamp, self.code = stamp, code
        self._changed()

    def set_target(self, target: str) -> None:
        if not workspace.is_valid_target(target, self.root):
            raise xp.ExperimentError("対象が見つかりません", "Unknown target")
        self.target = target
        self.refresh_code()

    # --- runs / 実行の記録 ---

    def _load_history(self) -> list:
        found = []
        for p in sorted(self.runs_dir.glob("*/result.json"))[-RUNS_KEPT:]:
            try:
                found.append(self._summary(p.parent.name, json.loads(p.read_text(encoding="utf-8"))))
            except (OSError, ValueError, KeyError):
                continue
        return found

    @staticmethod
    def _summary(run_id: str, r: dict) -> dict:
        return {"id": run_id, "ok": r["ok"], "time": r["time"], "name": r["experiment"]["name"], "code": r["code"],
                "key": r["key"], "noise": r["noise"], "target": r["target"], "failed_at": r["failed_at"], "fix": r.get("fix", False)}

    def run_result(self, run_id: str) -> Optional[dict]:
        if run_id not in {h["id"] for h in self.history}:
            return None
        try:
            return json.loads((self.runs_dir / run_id / "result.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None         # the user deleted the record / 利用者が記録を消した

    def _new_run(self, exp: dict, suffix: str = "") -> Path:
        base = f"{time.strftime('%Y%m%d_%H%M%S')}_{exp['name']}{suffix}"
        out, n = self.runs_dir / base, 2
        while out.exists():
            out, n = self.runs_dir / f"{base}_{n}", n + 1
        return out

    def _add_run(self, out: Path, result: dict) -> None:
        self.history = (self.history + [self._summary(out.name, result)])[-RUNS_KEPT:]

    # --- jobs / 処理 ---

    def _start(self, name: str, work: Callable[[Runner], None]) -> bool:
        with self._cond:
            if self.job:
                return False
            self.job, self.message = name, None
            self._runner = runner = Runner(self.log)

        def body():
            try:
                work(runner)
            except Cancelled:
                self.message = _say("止めました", "Stopped")
                self.stages = {k: ("stop" if v == "run" else v) for k, v in self.stages.items()}
            except (workspace.GitError, OSError, xp.ExperimentError) as e:
                self.message = getattr(e, "text", None) or _say(f"できませんでした: {e}", f"Failed: {e}")
                self.stages = {k: ("ng" if v == "run" else v) for k, v in self.stages.items()}
            except Exception as e:      # keep the page usable, and say what broke / 画面を使える状態に保ち、何が起きたかを出す
                self.message = _say(f"思わぬエラーです: {e!r}", f"Unexpected error: {e!r}")
                self.stages = {k: ("ng" if v == "run" else v) for k, v in self.stages.items()}
            finally:
                with self._cond:
                    self.job = None
                self._changed()
        threading.Thread(target=body, daemon=True).start()
        self._changed()
        return True

    def cancel(self) -> None:
        if self._runner and self.job:
            self._runner.cancel()

    def _stage(self, name: str, state: str) -> None:
        self.stages = {**self.stages, name: state}
        self._changed()

    def start_check(self, exp: dict, noise: str) -> bool:
        xp.validate(exp)
        if noise not in NOISE:
            raise xp.ExperimentError("ノイズの指定が正しくありません", "Unknown noise level")
        target = self.target

        def work(runner: Runner) -> None:
            self.stages = {}
            if self.fix and self.fix["state"] != "ready":
                self.fix = None     # a new check opens a new question / 確かめ直したら、前の直しの話は終わり
            out = self._new_run(exp)
            self.log(f"--- {out.name} ---")
            self._add_run(out, check(self.root, exp, target, noise, out, runner, self._stage))
        return self._start("check", work)

    def start_fix(self, run_id: str, hint: str) -> bool:
        result = self.run_result(run_id)
        if result is None or result["ok"]:
            raise xp.ExperimentError("直す対象は、不合格だった実行です", "Choose a run that failed")
        if result["code"] != self.code["fingerprint"] or result["target"] != self.target:
            raise xp.ExperimentError("コードがその後に変わっています。もう一度確かめてから頼んでください",
                                     "The code changed since. Check again first")
        if fixer.find_claude() is None:
            raise xp.ExperimentError("Claude Code が見つかりません", "Claude Code was not found")

        def work(runner: Runner) -> None:
            self.fix = {"run": run_id, "state": "work", "events": [], "rounds": 0, "summary": "", "diff": "",
                        "files": [], "check": None, "outside": []}
            fixer.fix(self, run_id, result, hint[:2000], runner)
        return self._start("fix", work)

    def last_pass_diff(self, result: dict) -> str:
        """What changed since this experiment last passed, if that is known
        この実験が最後に合格してから何が変わったか（分かる場合）"""
        for h in reversed(self.history):
            if h["ok"] and h["key"] == result["key"] and h["target"] == result["target"]:
                before = (self.run_result(h["id"]) or {}).get("tree")
                return workspace.diff_snapshots(self.root, before, result["tree"]) if before and result["tree"] else ""
        return ""

    def adopt_fix(self) -> None:
        f = self.fix
        if self.job or not f or f["state"] != "ready":
            raise xp.ExperimentError("採用できる直しがありません", "There is no fix to adopt")
        try:
            workspace.apply_patch(self.root, (self.runs_dir / f["check"] / "fix.patch").read_bytes())
        except workspace.GitError as e:
            raise xp.ExperimentError(f"今のコードに入れられません（その後に編集したところと重なっています）: {e}",
                                     f"It does not fit the current code (edited meanwhile): {e}")
        self.fix, self.stages = {**f, "state": "adopted"}, {}   # the adopted code is unchecked here / 手元ではまだ確かめていない
        self._changed()
        self.refresh_code()

    def discard_fix(self) -> None:
        if not self.job:
            self.fix = None
            self._changed()
