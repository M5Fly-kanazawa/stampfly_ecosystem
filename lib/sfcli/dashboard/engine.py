"""
Jobs of the dashboard: check the code on the SILS, ask the AI, adopt its change
ダッシュボードの処理: コードを SILS で確かめる、AI に頼む、その変更を採用する

One job runs at a time. Every step is an existing `sf` command in a child
process, so the page shows what the terminal would show.

同時に動くのは 1 つだけ。各工程は既存の `sf` コマンドを子プロセスで動かすので、画面には
端末と同じ内容が出る。
"""

import ipaddress
import json
import os
import queue
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional

from . import experiment as xp
from . import agents, assistant, record, vehicle, workspace
from .judge import judge

NOISE = ("off", "n0", "n1", "n2")
LOG_LINES = 1500
RUNS_KEPT = 200


# A group of its own, so that everything a child started can be stopped with it
# 子プロセスが始めたものも一緒に止められるよう、別のグループで動かす
_GROUP = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if sys.platform == "win32" else {"start_new_session": True}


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
        with self._lock:
            if self.cancelled:
                raise Cancelled()
            self._proc = proc = subprocess.Popen(
                cmd, cwd=cwd, env=env, stdin=subprocess.PIPE if data is not None else subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", **_GROUP)
        if data is not None:
            try:
                proc.stdin.write(data)
                proc.stdin.close()
            except OSError:
                pass        # the child ended early; its exit code tells / 子が先に終わった。終了コードで分かる
        try:
            for line in self._lines(proc):
                (on_line or self.on_line)(line)
        finally:
            code = self._end(proc)
        return code

    def _lines(self, proc: subprocess.Popen):
        """Lines of the output. Ends when asked to stop, and soon after the program
        itself has ended, even if something it started still holds the output open.
        出力の行。止めるよう言われたら終わる。プログラム自身が終わった後は、それが始めた
        ものが出力を開いたままでも、少しして終わる。"""
        arrived: queue.Queue = queue.Queue()

        def read() -> None:
            for text in proc.stdout:
                arrived.put(text.rstrip("\r\n"))
            arrived.put(None)
        threading.Thread(target=read, daemon=True).start()
        quiet = 0
        while not self.cancelled:
            try:
                line = arrived.get(timeout=0.5)
            except queue.Empty:
                quiet = quiet + 1 if proc.poll() is not None else 0
                if quiet >= 4:
                    return
                continue
            if line is None:
                return
            quiet = 0
            yield line

    def _end(self, proc: subprocess.Popen, patience: float = 3600) -> int:
        """Leave nothing running, whatever happened / 何が起きても、動いたままにしない"""
        try:
            code = proc.wait(timeout=0.1 if self.cancelled or sys.exc_info()[0] else patience)
        except subprocess.TimeoutExpired:
            code = None
        self._kill(proc)
        code = proc.wait() if code is None else code
        with self._lock:
            self._proc = None
            if self.cancelled:
                raise Cancelled()
        return code

    def talk(self, cmd: List[str], cwd: Path, other, noise: Callable[[str], None],
             env: Optional[dict] = None) -> int:
        """Run a program that answers as we write to it, until other.done.
        `other` has start(send) and line(text); `noise` gets the lines of stderr.
        こちらが書くと答えるプログラムを、other.done になるまで動かす。`other` は
        start(send) と line(text) を持つ。標準エラーの行は `noise` に渡す。"""
        with self._lock:
            if self.cancelled:
                raise Cancelled()
            self._proc = proc = subprocess.Popen(
                cmd, cwd=cwd, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, encoding="utf-8", errors="replace", **_GROUP)
        listener = threading.Thread(target=lambda: [noise(x.rstrip("\r\n")) for x in proc.stderr if x.strip()], daemon=True)
        listener.start()

        def send(text: str) -> None:
            try:
                proc.stdin.write(text)
                proc.stdin.flush()
            except OSError:
                pass            # it ended; reading below tells / 相手が終わった。下の読み取りで分かる
        try:
            other.start(send)
            for line in self._lines(proc):
                other.line(line)
                if other.done:
                    break
            try:
                proc.stdin.close()
            except OSError:
                pass
        finally:
            code = self._end(proc, patience=3)      # most agents wait for more / 多くのエージェントは次を待ち続ける
        listener.join(timeout=3)
        return code

    @staticmethod
    def _kill(proc: subprocess.Popen) -> None:
        if sys.platform == "win32":
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], capture_output=True)
        else:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass            # nothing is left / もう何も残っていない

    def cancel(self) -> None:
        with self._lock:
            self.cancelled = True
            proc = self._proc
            if proc is not None:
                self._kill(proc)        # also when it ended by itself: what it started may not have / 自分で終わっていても、それが始めたものが残りうる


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

    def __init__(self, root: Path, runs: Path, agent: str = ""):
        self.root, self.runs_dir = root, runs
        self._extra_agent = agent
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
        self.agents: List[agents.Agent] = []
        self.signed_out: List[str] = []
        self.vehicles = vehicle.Vehicles(runs / "devices.json")
        self.link: Optional[dict] = None
        self.recording: Optional[dict] = None
        self.new_chat()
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
                    "target": self.target, "targets": workspace.targets(self.root), "code": self.code, "chat": self.chat, "devices": self.vehicles.devices, "link": self.link, "recording": self.recording, "history": self.history,
                    "agents": [{"id": a.id, "label": a.label, "files_only": a.files_only, "signed_out": a.id in self.signed_out} for a in self.agents],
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
                code = {"fingerprint": workspace.fingerprint(self.root, target), "config": workspace.local_config(self.root), **workspace.changes(self.root, target)}
            except OSError:
                return          # a file vanished while reading; try again next time / 読む間に消えた。次回また見る
            self._stamp, self.code = stamp, code
        self._changed()

    def find_agents(self) -> None:
        """Called when a page opens, so that one installed meanwhile appears
        画面が開いたときに呼ばれる。その間に入れたエージェントも出る"""
        found = agents.find(self._extra_agent)
        out = [a.id for a in found if a.files_only and not agents.claude_signed_in(a)]
        if (found, out) != (self.agents, self.signed_out):
            self.agents, self.signed_out = found, out
            self._changed()

    def set_target(self, target: str) -> None:
        if not workspace.is_valid_target(target, self.root):
            raise xp.ExperimentError("対象が見つかりません", "Unknown target")
        if target != self.target:
            if self.talk["patch"]:
                raise xp.ExperimentError("AI の変更が残っています。採用するかどうかを先に決めてください",
                                         "A change by the AI is waiting. Decide on it first")
            self.new_chat()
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
        # The key is worked out anew: older records hold one made from 1.0 and 1 as different numbers
        # key は計算し直す。古い記録の key は、1.0 と 1 を別の数として作ってある
        return {"id": run_id, "ok": r["ok"], "time": r["time"], "name": r["experiment"]["name"], "code": r["code"],
                "key": workspace.experiment_key(r["experiment"], r["noise"]), "noise": r["noise"], "target": r["target"],
                "failed_at": r["failed_at"], "fix": r.get("fix", False), "adopted": r.get("adopted", False),
                "real": r.get("real", False), "memo": r.get("memo", "")}

    def run_result(self, run_id: str) -> Optional[dict]:
        if run_id not in {h["id"] for h in self.history}:
            return None
        try:
            r = json.loads((self.runs_dir / run_id / "result.json").read_text(encoding="utf-8"))
            return {**r, "key": workspace.experiment_key(r["experiment"], r["noise"])}
        except (OSError, ValueError, KeyError):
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

    def cancel(self, at_once: bool = False) -> None:
        with self._cond:        # writing must not begin between the question and the stop / 確かめてから止めるまでの間に、書き込みを始めさせない
            if self.stages.get("write") == "run" and not at_once:
                raise xp.ExperimentError("書き込みの途中では止められません。機体の中身が途中までになるためです",
                                         "Flashing cannot be stopped halfway: the vehicle would hold only part of the firmware")
            if self._runner and self.job:
                self._runner.cancel()

    def _stage(self, name: str, state: str) -> None:
        with self._cond:
            self.stages = {**self.stages, name: state}
        self._changed()

    def start_check(self, exp: dict, noise: str) -> bool:
        xp.validate(exp)
        if noise not in NOISE:
            raise xp.ExperimentError("ノイズの指定が正しくありません", "Unknown noise level")
        target = self.target

        def work(runner: Runner) -> None:
            self.stages = {}
            out = self._new_run(exp)
            self.log(f"--- {out.name} ---")
            self._add_run(out, check(self.root, exp, target, noise, out, runner, self._stage))
        return self._start("check", work)

    # --- the real vehicle / 実機 ---

    def refresh_devices(self) -> None:
        """Called every few seconds. A device that restarts vanishes for a moment, so
        not while we are the ones restarting it.
        数秒ごとに呼ばれる。再起動する機器は一瞬消えるので、自分が再起動させている間は見ない。"""
        if self.job not in ("look", "flash") and self.vehicles.refresh():
            self._changed()

    def start_look(self) -> bool:
        def work(runner: Runner) -> None:
            self.stages = {}
            if not vehicle.look(self, runner):
                raise xp.ExperimentError("USB に機体も送信機も見つかりません", "No vehicle or controller on USB")
        return self._start("look", work)

    def tell_role(self, port: str, serial: str, role: str) -> None:
        """The user says what a device is, when its firmware does not
        中身から分からない機器が何かを、利用者が教える"""
        device = self.vehicles.find(port, serial)
        if self.job or device is None or device["role"] or not device["looked"] or role not in ("vehicle", "controller"):
            raise xp.ExperimentError("先に機器を調べてください", "Look at the device first")
        self.vehicles.learn(port, serial, told=role)
        self._changed()

    def start_flash(self, port: str, serial: str) -> bool:
        device, target = self.vehicles.find(port, serial), self.target
        if device is None or vehicle.role(device) != "vehicle":
            raise xp.ExperimentError("書き込めるのは、機体だと分かっている機器だけです", "Only a device known to be the vehicle can be flashed")
        if not serial:
            raise xp.ExperimentError("USB のシリアル番号を読めない機器です。取り違えを防げないので、端末で sf flash を使ってください",
                                     "This device gives no USB serial number, so a mix-up could not be ruled out. Use sf flash in the terminal")

        def work(runner: Runner) -> None:
            self.stages = {}
            vehicle.flash(self, target, device["port"], serial, runner)
            self.message = _say("機体に書き込みました。機体は再起動しています", "The vehicle is flashed and is restarting")
        return self._start("flash", work)

    @staticmethod
    def _address(text: str) -> str:
        try:
            return str(ipaddress.IPv4Address(text.strip() or vehicle.AP_ADDRESS))
        except ValueError:
            raise xp.ExperimentError("IP アドレスの形が正しくありません（例 192.168.10.1）", "Not an IP address (for example 192.168.10.1)")

    def start_link(self, address: str) -> bool:
        address = self._address(address)

        def work(runner: Runner) -> None:
            self.stages = {}
            self.link = vehicle.listen(address, runner)
        return self._start("link", work)

    # --- recording / 記録 ---

    def set_recording(self, **now) -> None:
        # The page draws the last minute while it records / 記録の間、画面は直前の 1 分を描く
        clock, old = time.time(), self.recording or {}
        trace = [p for p in old.get("trace", []) if clock - p[0] < 60]
        if now.get("height") is not None:
            trace.append([round(clock, 2), now["height"]])
        self.recording = {**old, **now, "trace": trace, "now": round(clock, 2)}
        self._changed()

    def start_record(self, address: str, seconds: float, memo: str) -> bool:
        """seconds 0: one file for each flight, until stopped / 0 なら、止められるまで飛行ごとに 1 つ"""
        address = self._address(address)
        if not (seconds == 0 or 1 <= seconds <= 600):
            raise xp.ExperimentError("長さは 1〜600 秒にしてください", "The length must be 1 to 600 seconds")

        def work(runner: Runner) -> None:
            self.stages, self.recording = {}, {"state": "calling", "saved": 0, "height": None, "voltage": None, "seconds": seconds}
            try:
                n = record.record(self, address, seconds, memo.strip()[:200], runner)
            finally:
                self.recording = None
            self.message = _say(f"{n}つの記録を保存しました", f"{n} recording(s) saved") if n else _say("飛行がなかったので、保存した記録はありません", "There was no flight, so nothing was saved")
        return self._start("record", work)

    def recover_recordings(self) -> bool:
        """Once at the start / 起動のときに 1 回"""
        if not record.left_over(self.runs_dir) and not record.unlisted(self.runs_dir):
            return False

        def work(runner: Runner) -> None:
            n = record.recover(self, runner)
            self.message = _say(f"前に途中で終わった記録を{n}つ復元しました", f"Recovered {n} recording(s) that had been cut off")
        return self._start("recover", work)

    def set_memo(self, run_id: str, memo: str) -> None:
        r = self.run_result(run_id)
        if r is None or not r.get("real"):
            raise xp.ExperimentError("記録がありません", "No such recording")
        memo = memo.strip()[:200]
        (self.runs_dir / run_id / "result.json").write_text(json.dumps({**r, "memo": memo}, ensure_ascii=False), encoding="utf-8")
        with self._cond:
            self.history = [{**h, "memo": memo} if h["id"] == run_id else h for h in self.history]
        self._changed()

    def folder_of(self, run_id: str) -> Path:
        if run_id not in {h["id"] for h in self.history} or not (self.runs_dir / run_id).is_dir():
            raise xp.ExperimentError("記録がありません", "No such recording")
        return self.runs_dir / run_id

    # --- the AI / AI ---

    def new_chat(self) -> None:
        # chat goes to the page; talk is what the next turn needs
        # chat は画面に出すもの、talk は次のやり取りに要るもの
        self.chat = {"agent": "", "state": "", "events": [], "round": 0, "diff": "", "outside": [], "verdict": "", "check": None, "base": "", "experiment": None}
        self.talk = {"session": None, "patch": b"", "checked": "", "news": ""}
        self._changed()

    def set_chat(self, **kw) -> None:
        self.chat = {**self.chat, **kw}
        self._changed()

    def note(self, kind: str, **kw) -> None:
        self.set_chat(events=(self.chat["events"] + [{"kind": kind, **kw}])[-assistant.EVENTS_MAX:])

    def start_ask(self, text: str, exp: dict, noise: str, agent_id: str, language: str) -> bool:
        xp.validate(exp)
        if noise not in NOISE:
            raise xp.ExperimentError("ノイズの指定が正しくありません", "Unknown noise level")
        text = text.strip()[:4000]
        if not text:
            raise xp.ExperimentError("頼みたいことを書いてください", "Write what you want to ask")
        agent = next((a for a in self.agents if a.id == agent_id), None)
        if agent is None:
            raise xp.ExperimentError("そのエージェントが見つかりません", "That agent was not found")

        def work(runner: Runner) -> None:
            self.stages = {}
            if agent.id != self.chat["agent"]:
                self.talk["session"] = None         # another one goes on from the written talk / 別のエージェントは、書かれたやり取りから続ける
            self.set_chat(agent=agent.id, state="work", round=1)
            self.note("you", text=text)
            assistant.ask(self, agent, text, exp, noise, "日本語" if language == "ja" else "英語", runner)
        return self._start("ask", work)

    def start_recheck(self, exp: dict, noise: str) -> bool:
        """Fly the waiting change again, on top of the code now on the user's disk
        採用を待っている変更を、利用者の手元の今のコードに重ねて、もう一度飛ばす"""
        xp.validate(exp)
        if noise not in NOISE:
            raise xp.ExperimentError("ノイズの指定が正しくありません", "Unknown noise level")
        if not self.talk["patch"]:
            raise xp.ExperimentError("確かめる変更がありません", "There is no change to check")

        def work(runner: Runner) -> None:
            self.stages = {}
            assistant.recheck(self, exp, noise, runner)
        return self._start("recheck", work)

    def latest_result(self, exp: dict, noise: str, code: str) -> Optional[dict]:
        key = workspace.experiment_key(exp, noise)
        for h in reversed(self.history):
            if h["key"] == key and h["code"] == code and h["target"] == self.target:
                return self.run_result(h["id"])
        return None

    def last_pass_diff(self, result: dict) -> str:
        """What changed since this experiment last passed, if that is known
        この実験が最後に合格してから何が変わったか（分かる場合）"""
        for h in reversed(self.history):
            if h["ok"] and h["key"] == result["key"] and h["target"] == result["target"]:
                before = (self.run_result(h["id"]) or {}).get("tree")
                return workspace.diff_snapshots(self.root, before, result["tree"]) if before and result["tree"] else ""
        return ""

    def adopt(self) -> None:
        """Put the change into the user's files. One that failed on the SILS can be
        adopted too (the page says so); one that did not build cannot.
        変更を利用者のファイルに入れる。SILS で不合格だったものも採用できる（画面に
        そう出す）。ビルドできなかったものはできない。"""
        self.refresh_code()
        with self._cond:        # no job may start meanwhile / その間に処理を始めさせない
            if self.job or not self.talk["patch"] or self.chat["verdict"] not in ("ready", "failed"):
                raise xp.ExperimentError("採用できる変更がありません", "There is no change to adopt")
            if self.chat["base"] != self.code["fingerprint"]:
                raise xp.ExperimentError("確かめた後で、手元のコードが変わりました。もう一度確かめてください",
                                         "Your code changed after the check. Check the change again")
            try:
                workspace.apply_patch(self.root, self.talk["patch"])
            except workspace.GitError as e:
                raise xp.ExperimentError(f"今のコードに入れられません: {e}", f"It does not fit the current code: {e}")
            run = self.runs_dir / self.chat["check"] / "result.json"
            try:                # from now on it is a run of the user's own code / これからは、利用者自身のコードの実行として扱う
                run.write_text(json.dumps({**json.loads(run.read_text(encoding="utf-8")), "adopted": True}, ensure_ascii=False), encoding="utf-8")
            except (OSError, ValueError):
                pass
            self.history = [{**h, "adopted": True} if h["id"] == self.chat["check"] else h for h in self.history]
            self._settled("adopted", "前の変更は採用され、利用者の手元のコードに入りました。")
        self.refresh_code()

    def discard(self) -> None:
        with self._cond:
            if not self.job and self.talk["patch"]:
                self._settled("discarded", "前の変更は採用されず、取り消しました。")

    def _settled(self, how: str, news: str) -> None:
        self.talk.update(patch=b"", checked="", news=news)
        self.stages = {}
        self.set_chat(state=how, diff="", verdict="", check=None, experiment=None)
        self.note(how, text="")
