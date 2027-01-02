"""
Recording the real vehicle: one file for each flight, without touching the PC
実機の記録: PC に触らなくても、飛行ごとに 1 つのファイルになる

The PC only receives; a person flies with the controller. Telemetry is taken
continuously. While the vehicle stands on the ground only the last few seconds are
kept. A flight is saved from before its takeoff until after its landing, and the
next one is awaited.

PC は受け取るだけで、操縦は人が送信機で行う。テレメトリは取り続ける。機体が地上にいる間は、
最後の数秒だけを残す。離陸の前から着陸の後までを 1 回の飛行として保存し、次を待つ。
"""

import json
import time
from pathlib import Path
from typing import Optional

from . import vehicle, workspace
from .experiment import ExperimentError
from .judge import AIRBORNE, describe

NAME = "(real)"                 # no experiment can have this name / どの実験の名前にもならない
BEFORE_S = 5.0                  # kept before the takeoff, at least / 離陸の前に残す長さ（これ以上）
AFTER_S = 3.0                   # on the ground before a flight counts as over / 着陸したとみなすまでの地上の時間
SILENCE_S = 4.0                 # no data for so long: gone / これだけ届かなければ、途切れたとみなす
SESSION_S = 1200.0              # the working file grows while waiting, so start anew / 待つ間に作業ファイルが育つので、区切り直す
LONGEST_S = 3600.0
ARMED = 3                       # ARMED_GROUND of flight_state.hpp
ARMED_S = 3.0                   # armed for so long: worth keeping / これだけモータが回れば残す


class Watch:
    """Ends one capture at the right moment. udp_capture asks it after every packet.
    1 回の取得を、ちょうどよい所で終わらせる。udp_capture がパケットごとに聞いてくる。"""

    survives_socket_errors = True       # they show as silence / 途切れとして扱う
    socket_error = ""

    def __init__(self, runner, on_change, seconds: float = 0):
        self._runner, self._on_change, self._seconds = runner, on_change, seconds
        self.why = ""               # stopped, landed, silent, session, time
        # flew: there is something to keep / 残すものがある
        self.flew = self.flying = False
        self._left_ground = False
        self.started, self.heard = False, False
        self._asked = self._told = 0.0

    def attach(self, capture) -> None:
        self._u = vehicle._udp_capture()
        self._capture = capture
        self._began = self._heard = self._on_ground = time.monotonic()
        self._bytes, self._armed = 0, None
        self.started = True
        self._mark: Optional[tuple] = None

    @property
    def complete(self) -> bool:
        return self.why in ("landed", "time") or self.why == "stopped" and not self.flying

    @property
    def name(self) -> str:
        return self.why

    @property
    def signum(self) -> Optional[int]:
        now = time.monotonic()
        if self._runner.cancelled:
            self.why = "stopped"
        elif now - self._asked > 0.05:
            self._asked = now
            self._look(now)
        if self.why and self.flew:
            self._on_change(state="saving", height=None, voltage=None)
        return 1 if self.why else None

    def _last(self, packet) -> Optional[dict]:
        got = self._capture.samples.get(packet)
        return got[-1] if got else None

    def _look(self, now: float) -> None:
        c, u = self._capture, self._u
        if c.bytes_received != self._bytes:
            self._bytes, self._heard, self.heard = c.bytes_received, now, True
        status = self._last(u.PKT_STATUS)
        state = (self._last(u.PKT_FLIGHT_PHASE400) or status or {}).get("flight_state")
        # A manual flight can stay in ARMED_GROUND when the ToF is silent and the throttle
        # low. So everything since arming is kept, and a longer one is saved.
        # 手動の飛行は、ToF が黙っていてスロットルが低いと ARMED_GROUND のままのことがある。
        # だから ARM の後は捨てず、長ければ保存する。
        self._armed = (self._armed or now) if state == ARMED and not self._left_ground else None
        self._left_ground = self._left_ground or state in AIRBORNE
        self.flying = state in AIRBORNE or self._armed is not None and now - self._armed > ARMED_S
        if self.flying:
            self.flew, self._on_ground = True, now
        if now - self._heard > SILENCE_S:
            self.why = "silent"
        elif self._seconds:
            self.why = "time" if now - self._began >= self._seconds else ""
        elif self.flew:
            self.why = "landed" if now - self._on_ground > AFTER_S else ""
        elif self._armed is not None:
            pass
        elif now - self._began > SESSION_S:
            self.why = "session"
        else:
            self._forget(now)
        if now - self._told > 0.5:
            self._told = now
            position = self._last(u.PKT_POS_VEL)
            self._on_change(state="flying" if self.flying or self._seconds else "landing" if self.flew else "waiting" if self._bytes else "calling",
                            height=round(-position["pos_z"], 2) if position else None, voltage=round(status["voltage"], 2) if status else None)

    def _forget(self, now: float) -> None:
        """Drop what is older than BEFORE_S, with its losses / BEFORE_S より古い分を、欠落の数ごと捨てる"""
        c = self._capture
        if self._mark and now - self._mark[0] < BEFORE_S:
            return
        if self._mark:
            _, began, kept, gaps, packets = self._mark
            for k, n in kept.items():
                del c.samples[k][:n]
            for k, n in gaps.items():
                c.seq_gaps[k] -= n
            for k, n in packets.items():
                c.packet_count[k] -= n
            c.start_time = began
        kept = {k: len(v) for k, v in c.samples.items() if k != self._u.PKT_TEXT_LOG}
        self._mark = (now, time.time(), kept, dict(c.seq_gaps), dict(c.packet_count))


def record(engine, address: str, seconds: float, memo: str, runner) -> int:
    """Save flights until stopped, or `seconds` from now on. Returns how many.
    止められるまで飛行を保存する。`seconds` があれば、今からその長さを 1 つ。数を返す。"""
    ready = vehicle.listen(address, runner, seconds=1.0)
    if not ready["ok"]:
        engine.link = ready
        raise ExperimentError("機体からデータが届かないので、記録を始めていません。「機体」の Wi-Fi の所に理由があります",
                              "No data arrives from the vehicle, so nothing is recorded. The reason is shown under Vehicle, Wi-Fi")
    capture = vehicle._udp_capture()
    saved = 0
    while not runner.cancelled:
        out = engine._new_run({"name": "real"})
        bundle = out / f"{out.name}.sflog.zip"
        watch = Watch(runner, lambda **now: engine.set_recording(saved=saved, **now), seconds)
        code = capture.run_capture_session(address, capture.UDP_LOG_PORT, LONGEST_S, bundle, tool_name="sf dashboard", stop_request=watch,
                                           emit=lambda level, text: engine.log(text) if level != "error" or watch.why != "silent" else None)
        raw = capture.raw_partial_path(bundle)
        if not bundle.exists():
            if not watch.started or watch.heard:
                raise ExperimentError("記録を保存できませんでした。空き容量と、実行の記録を見てください。受け取った分があれば、次に sf dashboard を開いたときに復元します",
                                      "The recording could not be saved. Check the free space and the output. What was received, if any, is recovered the next time you open sf dashboard")
            raw.unlink(missing_ok=True)         # nothing arrived, so it is empty / 何も届いていないので空
            _remove(out)
            if not watch.why:           # the Wi-Fi itself is gone; ask again in a moment / Wi-Fi ごと切れている。少し後に聞き直す
                watch.why = "silent"
                end = time.monotonic() + 1
                while time.monotonic() < end and not runner.cancelled:
                    time.sleep(0.05)
        elif watch.flew or seconds:
            if raw.exists():        # the check found something wrong; the raw packets stay beside it / 検査で問題が見つかった。生のパケットも残す
                raw.replace(capture.raw_kept_path(bundle))
            keep(engine, out, bundle, memo, cut=watch.why == "silent" or watch.why == "stopped" and watch.flying, doubtful=code == 1)
            saved += 1
        else:                   # nothing happened in it / 何も起きていない
            bundle.unlink()
            _remove(out)
        if seconds:
            break
        if watch.why == "silent":       # out of range, or the battery was changed: call again / 電波が届かないか、電池の交換。呼び直す
            engine.set_recording(saved=saved, state="lost", height=None, voltage=None)
    return saved


def recover(engine, runner) -> int:
    """Turn working files left by a dashboard that was cut off into recordings
    途中で終わったダッシュボードが残した作業ファイルを、記録にする"""
    capture, done = vehicle._udp_capture(), 0
    for raw in left_over(engine.runs_dir):
        bundle = raw.with_name(raw.name[:-len(capture.PARTIAL_SUFFIX)])
        code = capture.recover_raw_file(raw, bundle, tool_name="sf dashboard", emit=lambda level, text: engine.log(text))
        if bundle.exists():
            if code == 0:
                capture.raw_kept_path(bundle).unlink(missing_ok=True)   # the bundle was just checked / 一式は、いま検査に通った
            else:
                raw.replace(capture.raw_kept_path(bundle))
            keep(engine, raw.parent, bundle, "", cut=True, doubtful=code != 0)
            done += 1
        elif raw.exists():      # do not try again every time / 毎回やり直さない
            raw.rename(raw.with_name(raw.name + ".unreadable"))
    for bundle in unlisted(engine.runs_dir):
        keep(engine, bundle.parent, bundle, "", cut=False)
        done += 1
    return done


def unlisted(runs: Path) -> list:
    """Saved, but the dashboard ended before it wrote the values / 保存したが、値を書く前に終わったもの"""
    return sorted(p for p in runs.glob("*_real*/*.sflog.zip") if not (p.parent / "result.json").exists()
                  and not p.with_name(p.name + ".partial").exists() and time.time() - p.stat().st_mtime > 60)


def left_over(runs: Path) -> list:
    return sorted(p for p in runs.glob("*_real*/*.partial") if time.time() - p.stat().st_mtime > 10)


def _remove(folder: Path) -> None:
    try:
        folder.rmdir()          # only when empty / 空のときだけ
    except OSError:
        pass


def keep(engine, out: Path, bundle: Path, memo: str, cut: bool, doubtful: bool = False) -> None:
    """Write what the page needs about one recording
    1 つの記録について、画面に要ることを書く"""
    result = {"real": True, "memo": memo, "cut": cut, "doubtful": doubtful, "experiment": {"name": NAME, "title": "", "steps": [], "criteria": []}, "target": engine.target,
              "noise": "", "time": time.time(), "code": engine.vehicles.only_flashed_code(), "tree": None, "failed_at": None, "tail": [], "log": bundle.name}
    result["key"] = workspace.experiment_key(result["experiment"], "")
    try:
        result.update(describe(bundle))
        text = json.dumps(result, ensure_ascii=False)
    except Exception as e:      # the file is there; keep it in the list, and go on recording / ファイルはある。一覧に残し、記録を続ける
        engine.log(f"{bundle.name}: {e!r}")
        result.update(ok=False, doubtful=True, flew=False, in_air_at_start=False, checks=[], curves={}, source="estimate", text=[], starts=[0.0])
        text = json.dumps(result, ensure_ascii=False)
    (out / "result.json").write_text(text, encoding="utf-8")
    engine._add_run(out, result)
