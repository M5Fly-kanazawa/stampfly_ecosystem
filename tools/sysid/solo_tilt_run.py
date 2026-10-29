#!/usr/bin/env python3
"""
solo_tilt_run.py - one-person attitude (tilt) tone sequence. Start it on the PC BEFORE takeoff;
after that nobody touches the PC: the script talks (macOS `say`), retries refused commands
silently, waits between tones and logs everything.
solo_tilt_run.py - 1 人で行う傾き（姿勢）テスト信号の連続実行。離陸「前」に PC で起動し、
その後は PC に触れない。音声（macOS の `say`）で知らせ、拒否された命令は黙って再試行し、
トーン間を待ち、全てを記録する。

Typical use / 使い方（リポジトリ直下で）
  python3 tools/sysid/solo_tilt_run.py --preset hover      # 1st battery: logging only / 1 本目: 記録のみ
  python3 tools/sysid/solo_tilt_run.py --preset b2         # 2nd battery
  python3 tools/sysid/solo_tilt_run.py --preset b3         # 3rd battery
  python3 tools/sysid/solo_tilt_run.py --preset low --allow-low   # 0.1 Hz, only with ~4 m of clear space
  python3 tools/sysid/solo_tilt_run.py --dry-run --preset b2   # print + speak the plan, no vehicle
  python3 tools/sysid/solo_tilt_run.py --bench             # on the ground: logging check, 30 s

Code pinning / 使うコードの固定
  This file puts THIS checkout's lib/, tools/stampfly_py and tools/log_analyzer at the front
  of sys.path and stops if sfcli / sflog / the SDK / the logger resolve anywhere else (an
  installed `sf` may belong to another checkout). The resolved paths are printed and saved
  in run.json.
  この checkout の lib/・tools/stampfly_py・tools/log_analyzer を sys.path の先頭に置き、
  sfcli・sflog・SDK・ロガーが別の場所から読まれたら止まる（PATH 上の `sf` は別の checkout の
  可能性がある）。解決されたパスは表示し、run.json にも残す。

Safety / 安全
  The `sysid tilt` API call blocks until the tone ends: the PC cannot land the vehicle during a
  tone and Ctrl-C does not stop a tone. Move any transmitter stick (abort, 0.25 s fade-out) or
  DISARM. / 試験信号の最中は API が塞がる。PC から着陸できず、Ctrl-C でも信号は止まらない。
  送信機のスティックを動かす（中止）か DISARM する。
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import re
import statistics
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, List, Optional

# ---------------------------------------------------------------------------
# Pin the code to THIS checkout / このチェックアウトのコードに固定
# ---------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parents[2]
# Drop this script's own folder from sys.path: it holds generic module names (params.py, motor.py ...).
# このスクリプト自身のフォルダを sys.path から外す（params.py・motor.py など一般的な名前が同居している）。
sys.path = [p for p in sys.path if p and Path(p).resolve() != Path(__file__).resolve().parent]
ANALYSIS_DIR = ROOT / "analysis" / "scripts" / "attitude_lowfreq_20261029"
for _p in (ANALYSIS_DIR, ROOT / "tools" / "log_analyzer", ROOT / "tools" / "stampfly_py", ROOT / "lib"):
    if str(_p) in sys.path:
        sys.path.remove(str(_p))
    sys.path.insert(0, str(_p))

# Limits mirror lib/sfcli/commands/sysid.py (TILT_*) and tilt_test_signal.hpp.
# 上限は sysid.py の TILT_* と tilt_test_signal.hpp に合わせる。
AMP_MAX_DEG = 6.0
FREQ_MIN_HZ, FREQ_MAX_HZ = 0.03, 3.0
DUR_MIN_S, DUR_MAX_S = 4.0, 60.0

BATTERY_MIN_V = 3.55        # announce and stop below this (loaded, in hover) / これ未満で終了
GROUND_MIN_V = 3.8          # required on the ground before takeoff / 離陸前（地上）の下限
GAP_S = 15.0                # re-centering gap between tones / トーン間の中央復帰の時間
RETRY_INTERVAL_S = 2.0      # silent retry period / 黙って再試行する間隔
FIRST_TONE_TIMEOUT_S = 300.0
LATER_TONE_TIMEOUT_S = 120.0
MAX_STICK_RETRIES = 2
SILENT_RAN_S = 10.0        # no reply for this long = the tone ran, outcome unknown / これ以上無応答なら信号は走った
ACCEPT_WAIT_S = 1.6         # firmware answers a refusal within 1 s; later = accepted / 拒否は 1 s 以内に返る
PREANNOUNCE_S = 3.5         # length of the spoken pre-announcement / 次トーン予告の音声の長さ
HOVER_SETTLE_S = 10.0       # hover preset: settle after FLYING is seen / FLYING 検知後の落ち着き待ち
HOVER_RECORD_S = 60.0
BENCH_S = 30.0
FLIGHT_STATE_FLYING = 5     # sf_state/flight_state.hpp


@dataclass(frozen=True)
class Tone:
    freq_hz: float
    amp_deg: float
    dur_s: float
    axis: str = "roll"
    waveform: str = "sine"
    pilot: bool = True      # `pilot` flag: small stick corrections pass through, only a big one aborts / 小さな操縦は通す

    def spoken(self) -> str:
        return f"{_num(self.freq_hz)} ヘルツ、{_num(self.amp_deg)} 度"

    def announce(self) -> str:
        """The sentence spoken before the tone. / トーンの前に言う文。"""
        if self.pilot:
            return f"{_num(self.freq_hz)} ヘルツ、始めます。操縦して位置を保ってください"
        return f"{self.spoken()}、始めます"

    def api_line(self) -> str:
        flag = " pilot" if self.pilot else ""
        return f"sysid tilt {self.axis} {self.waveform} {self.amp_deg:g} {self.freq_hz:g} {self.dur_s:g}{flag}"


def _num(x: float) -> str:
    return f"{x:g}"


# Presets (roll only). hover = logging only. / プリセット（ロールのみ）。hover は記録のみ。
PRESETS = {
    "hover": [],
    # Short tones for a ~2 m x 2 m room (2026-10-29). / 約 2 m 四方の部屋向けの短いトーン。
    "b2": [Tone(0.25, 2, 20), Tone(0.5, 2, 20), Tone(1.0, 2, 15)],
    "b3": [Tone(2.0, 2, 15), Tone(0.5, 4, 15)],
    # 0.1 Hz moves the vehicle ~0.6 m peak-to-peak: only with --allow-low. / 水平に約 0.6 m 動くので --allow-low のときだけ。
    "low": [Tone(0.1, 1, 50)],
}


def validate_tone(tone: Tone) -> Optional[str]:
    if tone.axis != "roll":
        return "roll only in this script / このスクリプトはロールのみ"
    if not 0.0 < tone.amp_deg <= AMP_MAX_DEG:
        return f"amp {tone.amp_deg:g} deg outside (0, {AMP_MAX_DEG:g}]"
    if not FREQ_MIN_HZ <= tone.freq_hz <= FREQ_MAX_HZ:
        return f"freq {tone.freq_hz:g} Hz outside {FREQ_MIN_HZ}-{FREQ_MAX_HZ}"
    if not DUR_MIN_S <= tone.dur_s <= DUR_MAX_S:
        return f"dur {tone.dur_s:g} s outside {DUR_MIN_S:g}-{DUR_MAX_S:g}"
    return None


def parse_tone_arg(text: str) -> Tone:
    """'freq_hz,amp_deg,dur_s' -> Tone. / 'freq_hz,amp_deg,dur_s' から Tone。"""
    parts = [p for p in text.split(",") if p.strip()]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("--tone wants FREQ_HZ,AMP_DEG,DUR_S (e.g. 0.5,2,30)")
    try:
        f, a, d = (float(p) for p in parts)
    except ValueError:
        raise argparse.ArgumentTypeError(f"--tone {text!r}: numbers expected") from None
    return Tone(f, a, d)


# ---------------------------------------------------------------------------
# Reply classification / 応答の分類
# ---------------------------------------------------------------------------
RETRY, STICK, LANDED, OTHER_STOP, BAD_ARGS, NO_RESPONSE, SILENT, OK = (
    "retry", "stick", "landed", "other_stop", "bad_args", "no_response", "silent", "ok")


def classify(text: str) -> str:
    """
    Map the vehicle's reply / the SDK error text to a category. The SDK error looks like
    "'sysid tilt ...' -> error tilt: <reason>", so only the part after "error tilt:" is used.
    機体の応答・SDK のエラー文を分類する。SDK のエラーは "'…' -> error tilt: <理由>" の形なので、
    "error tilt:" 以降だけを見る。
    """
    if text.strip() == "ok":
        return OK
    m = re.search(r"error tilt:\s*(.*)$", text, re.S)
    if not m:
        return SILENT if "no reply" in text else BAD_ARGS
    reason = m.group(1).strip().lower()
    if reason.startswith("stopped"):
        if "stick moved" in reason:
            return STICK
        if "not flying" in reason or "controller reset" in reason or "flight phase changed" in reason:
            return LANDED
        return OTHER_STOP            # mode changed / flip started / link lost
    if reason == "not flying":
        return RETRY                 # caller decides: before the first tone = not yet airborne
    if any(s in reason for s in ("alt_hold only", "hold only", "not airborne", "not alt_hold", "sticks not neutral",
                                 "busy")):
        return RETRY
    if "no response from controller" in reason:
        return NO_RESPONSE
    return BAD_ARGS                  # out of range / bad … / usage


# ---------------------------------------------------------------------------
# Voice / 音声
# ---------------------------------------------------------------------------
class Speaker:
    def __init__(self, enabled: bool = True, voice: Optional[str] = None):
        self.enabled = enabled and sys.platform == "darwin"
        self.voice = voice
        self._proc: Optional[subprocess.Popen] = None
        if self.enabled and self.voice is None:
            try:
                listing = subprocess.run(["say", "-v", "?"], capture_output=True, text=True, timeout=10).stdout
                self.voice = "Kyoko" if re.search(r"^Kyoko\b", listing, re.M) else ""
            except Exception:  # noqa: BLE001
                self.voice = ""

    def say(self, text: str, wait: bool = False) -> None:
        print(f"[voice/音声] {text}", flush=True)
        if not self.enabled:
            return
        self._finish()
        cmd = ["say"] + (["-v", self.voice] if self.voice else []) + [text]
        try:
            self._proc = subprocess.Popen(cmd)
        except OSError as exc:
            print(f"(say failed: {exc})")
            self.enabled = False
            return
        if wait:
            self._finish()

    def _finish(self, timeout: float = 30.0) -> None:
        if self._proc is not None:
            try:
                self._proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                self._proc.kill()
            self._proc = None


# ---------------------------------------------------------------------------
# Run folder: index.csv and events.log / 実験フォルダ
# ---------------------------------------------------------------------------
INDEX_COLUMNS = ["tone_no", "attempt", "accepted", "axis", "waveform", "freq_hz", "amp_deg", "dur_s",
                 "start_time", "end_time", "result", "reason", "vbat_start", "vbat_end", "note", "stick_off_frac", "stick_max"]


class RunFolder:
    def __init__(self, path: Path):
        self.path = path
        self.bundle: Optional[Path] = None
        path.mkdir(parents=True, exist_ok=True)
        self.index_path = path / "index.csv"
        self.events_path = path / "events.log"
        if not self.index_path.exists():
            with open(self.index_path, "w", newline="") as fh:
                csv.writer(fh).writerow(INDEX_COLUMNS)

    def event(self, message: str) -> None:
        line = f"{dt.datetime.now().isoformat(timespec='seconds')} {message}"
        print(f"[log] {line}", flush=True)
        with open(self.events_path, "a") as fh:
            fh.write(line + "\n")

    def add_index(self, **row) -> None:
        with open(self.index_path, "a", newline="") as fh:
            csv.writer(fh).writerow([row.get(c, "") for c in INDEX_COLUMNS])


def _fmt_v(v: Optional[float]) -> str:
    return "" if v is None else f"{v:.2f}"


def _now_iso() -> str:
    return dt.datetime.now().isoformat(timespec="seconds")


# ---------------------------------------------------------------------------
# The sequence logic (all I/O injected, so it is testable without a vehicle)
# 連続実行の本体（入出力は注入式なので、機体なしで試験できる）
# ---------------------------------------------------------------------------
class SoloRunner:
    def __init__(self, tones: List[Tone], folder: RunFolder, speaker, send_tilt: Callable[[str, float], str],
                 get_voltage: Callable[[], Optional[float]], sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic, gap_s: float = GAP_S,
                 retry_interval_s: float = RETRY_INTERVAL_S, first_timeout_s: float = FIRST_TONE_TIMEOUT_S,
                 later_timeout_s: float = LATER_TONE_TIMEOUT_S, battery_min_v: float = BATTERY_MIN_V,
                 accept_wait_s: float = ACCEPT_WAIT_S,
                 latest_voltage: Optional[Callable[[], Optional[float]]] = None):
        self.tones, self.folder, self.speaker = tones, folder, speaker
        self.send_tilt, self.get_voltage = send_tilt, get_voltage
        # No-wait reading for the index columns; get_voltage waits for a fresh packet (battery gate).
        # index 用の待たない読み取り。get_voltage は新しいパケットを待つ（電池判定用）。
        self.latest_voltage = latest_voltage or get_voltage
        self.sleep, self.clock = sleep, clock
        self.gap_s, self.retry_interval_s = gap_s, retry_interval_s
        self.first_timeout_s, self.later_timeout_s = first_timeout_s, later_timeout_s
        self.battery_min_v, self.accept_wait_s = battery_min_v, accept_wait_s
        self.sequence_started = False
        self.finish_reason = "completed"
        self._interrupts = 0

    # -- helpers -----------------------------------------------------------
    def _battery_ok(self) -> bool:
        """False (and announce) when the voltage is below the limit or unreadable. / 低電圧・不明なら False。"""
        v = self.get_voltage()
        if v is None:
            self.speaker.say("電圧が読めません。着陸してください。終了します", wait=True)
            self.folder.event("battery unreadable -> stop")
            self.finish_reason = "battery_unreadable"
            return False
        if v < self.battery_min_v:
            self.speaker.say("電池が低いので終了。着陸してください", wait=True)
            self.folder.event(f"battery {v:.2f} V < {self.battery_min_v:.2f} V -> stop")
            self.finish_reason = "battery_low"
            return False
        return True

    def _run_command(self, tone: Tone, announce_on_accept: bool):
        """
        Send the tilt command in a worker thread. A refusal comes back within ~1 s; no reply
        by accept_wait_s means the tone is running -> announce, then wait for the end.
        The timing is used ONLY for the spoken announcement; whether the tone was accepted is
        decided from the reply text (a late refusal or a lost datagram must not end the run).
        Returns (reply text, elapsed seconds).
        tilt 命令を別スレッドで送る。拒否は約 1 s 以内に返る。accept_wait_s までに返らなければ
        実行中とみなして音声で知らせ、終了を待つ。受理かどうかは応答文で決める（遅れた拒否や
        落ちたデータグラムで実験全体を終わらせないため）。戻り値は (応答文, 経過秒)。
        """
        box = {}

        def worker():
            try:
                box["reply"] = self.send_tilt(tone.api_line(), tone.dur_s + 15.0)
            except Exception as exc:  # noqa: BLE001 - StampFlyError and socket errors alike
                box["reply"] = str(exc)

        t_sent = time.monotonic()
        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        thread.join(self.accept_wait_s)
        if "reply" in box:
            return box["reply"], time.monotonic() - t_sent
        if announce_on_accept:
            self.speaker.say(tone.announce())
        deadline = time.monotonic() + tone.dur_s + 20.0
        while thread.is_alive():
            try:
                thread.join(0.25)
            except KeyboardInterrupt:
                self._interrupts += 1
                if self._interrupts >= 2:
                    raise
                print("\nCtrl-C: 試験信号は機体側で続行中。スティックを動かして中止できます。"
                      "終了まで待ちます（もう一度 Ctrl-C で待たずに終了）")
                self.speaker.say("スティックを動かして中止してください")
                self.finish_reason = "interrupted"
            if time.monotonic() > deadline:
                break
        return box.get("reply", "no reply (worker timeout)"), time.monotonic() - t_sent

    # -- one tone (with silent retries) ------------------------------------
    def _do_tone(self, number: int, tone: Tone, attempt: int, pre_announce: bool, timeout_s: float):
        """Returns (kind, reason). kind: OK / STICK / LANDED / OTHER_STOP / 'timeout' / 'fatal'."""
        deadline = self.clock() + timeout_s
        refusals, first_refusal, last_battery_check = 0, "", self.clock()
        if pre_announce:
            self.speaker.say(tone.announce(), wait=True)
        while True:
            v_start = self.latest_voltage()
            t_start = _now_iso()
            reply, elapsed = self._run_command(tone, announce_on_accept=not pre_announce)
            kind = classify(reply)
            reason = re.sub(r"^.*error tilt:\s*", "", reply).strip() if "error tilt:" in reply else reply
            # The reply text decides acceptance. A tone ran if it ended OK or was stopped; a
            # reply-less run longer than the handshake time also means it ran (outcome unknown).
            # 受理は応答文で決める。OK か中止なら信号は走った。握手より長く無応答なら走ったが結果は不明。
            accepted = kind in (OK, STICK, LANDED, OTHER_STOP) or (kind == SILENT and elapsed >= SILENT_RAN_S)
            if not accepted:
                transient = kind in (NO_RESPONSE, SILENT)
                if transient and refusals >= 5:
                    pass                                      # give up: falls through as a failure / 諦めて失敗扱い
                elif kind == RETRY and not (self.sequence_started and reason.lower() == "not flying") or transient:
                    refusals += 1
                    first_refusal = first_refusal or reason
                    self.folder.event(f"refused/lost ({reason}) -> retry in {self.retry_interval_s:g}s")
                    if self.clock() > deadline:
                        self.folder.add_index(
                            tone_no=number, attempt=attempt, accepted=0, axis=tone.axis, waveform=tone.waveform,
                            freq_hz=tone.freq_hz, amp_deg=tone.amp_deg, dur_s=tone.dur_s, start_time=t_start,
                            end_time=_now_iso(), result="refused", reason=reason, vbat_start=_fmt_v(v_start),
                            note=f"refused x{refusals}, gave up after {timeout_s:g}s")
                        return "timeout", reason
                    if self.clock() - last_battery_check > 10.0:
                        last_battery_check = self.clock()
                        if self.sequence_started and not self._battery_ok():
                            return "fatal", "battery"
                    self.sleep(self.retry_interval_s)
                    continue
                if kind == RETRY:    # "not flying" after the sequence started = landed
                    kind = LANDED
                    reason = "not flying"
            t_end = _now_iso()
            v_end = self.latest_voltage()
            note = f"refused x{refusals} first='{first_refusal}'" if refusals else ""
            if accepted:
                self.sequence_started = True
            result = "ok" if kind == OK else ("aborted" if accepted else "refused")
            self.folder.add_index(
                tone_no=number, attempt=attempt, accepted=int(accepted), axis=tone.axis, waveform=tone.waveform,
                freq_hz=tone.freq_hz, amp_deg=tone.amp_deg, dur_s=tone.dur_s, start_time=t_start, end_time=t_end,
                result=result, reason=reason if kind != OK else "", vbat_start=_fmt_v(v_start),
                vbat_end=_fmt_v(v_end), note=note)
            return kind, reason

    # -- whole sequence ----------------------------------------------------
    def run(self) -> str:
        total = len(self.tones)
        for n, tone in enumerate(self.tones, 1):
            retries = 0
            while True:
                first_ever = not self.sequence_started and retries == 0 and n == 1
                timeout = self.first_timeout_s if first_ever else self.later_timeout_s
                kind, reason = self._do_tone(n, tone, retries + 1, pre_announce=not first_ever, timeout_s=timeout)
                if kind == OK:
                    break
                if kind == "timeout":
                    self.speaker.say("試験を開始できません。終了します。着陸してください", wait=True)
                    self.finish_reason = "start_timeout"
                    return self.finish_reason
                if kind == STICK:
                    if retries >= MAX_STICK_RETRIES:
                        self.speaker.say("中止が続くので終了します。着陸してください", wait=True)
                        self.finish_reason = "aborted_repeatedly"
                        return self.finish_reason
                    retries += 1
                    self.speaker.say("中止を確認。中央に戻したら手を離してください", wait=True)
                    self.folder.event(f"stick moved -> wait {self.gap_s:g}s, retry {retries}/{MAX_STICK_RETRIES}")
                    self.sleep(self.gap_s)
                    if not self._battery_ok():
                        return self.finish_reason
                    continue
                if kind == LANDED:
                    self.speaker.say("着陸を確認。終了します", wait=True)
                    self.finish_reason = "landed"
                    return self.finish_reason
                self.speaker.say("異常のため終了します。着陸してください", wait=True)
                self.folder.event(f"stop: {kind} ({reason})")
                self.finish_reason = f"stopped_{kind}"
                return self.finish_reason
            if self._interrupts:
                return "interrupted"
            if n < total:
                nxt = self.tones[n]
                t_done = self.clock()
                if tone.pilot:
                    self.speaker.say("終了", wait=True)
                else:
                    self.speaker.say(f"終了。中央に戻して、手を離してください。{self.gap_s:g} 秒後に次、{nxt.spoken()}",
                                     wait=True)
                if not self._battery_ok():
                    return self.finish_reason
                # Sleep so that the command goes out gap_s after the tone ended, leaving room for
                # the spoken pre-announcement. / 予告の音声分を残し、信号終了から gap_s 後に送る。
                self.sleep(max(0.0, t_done + self.gap_s - PREANNOUNCE_S - self.clock()))
            else:
                self.speaker.say("全て終了。着陸してください", wait=True)
        return self.finish_reason


# ---------------------------------------------------------------------------
# Telemetry view on the repo's own logger / 既存ロガー上のテレメトリ参照
# ---------------------------------------------------------------------------
class TelemetryView:
    """Reads the 1 Hz Status packets that the capture thread already collects. / 取得スレッドが集める 1 Hz ステータスを読む。"""

    def __init__(self, capture, pkt_status):
        self.capture, self.pkt = capture, pkt_status

    def _samples(self):
        return list(self.capture.samples.get(self.pkt, []))

    def count(self) -> int:
        return len(self._samples())

    def voltage(self, wait_s: float = 3.0) -> Optional[float]:
        """Median of the last 3 status voltages, after waiting for a NEW status packet. / 新しいステータスを待ち、直近 3 件の中央値。"""
        c0 = self.count()
        end = time.monotonic() + wait_s
        while self.count() <= c0 and time.monotonic() < end:
            time.sleep(0.1)
        if self.count() <= c0:
            return None
        volts = [s["voltage"] for s in self._samples()[-3:] if "voltage" in s]
        return statistics.median(volts) if volts else None

    def loop_constant(self, window_s: float) -> bool:
        """True if att_out_roll did not change over the last window_s of the 200 Hz 0x4E stream. / 直近 window_s で att_out_roll が不変なら True。"""
        import udp_capture
        rows = list(self.capture.samples.get(udp_capture.PKT_ATTITUDE_LOOP200, []))[-int(200 * window_s):]
        vals = [r.get("att_out_roll", 0.0) for r in rows]
        return len(vals) < 10 or max(vals) == min(vals)

    def flight_state(self) -> Optional[int]:
        s = self._samples()
        return s[-1].get("flight_state") if s else None


# ---------------------------------------------------------------------------
# Provenance check, CLI step, verification / コード確認・CLI 手順・検証
# ---------------------------------------------------------------------------
def resolved_modules() -> dict:
    import sfcli, sflog, stampfly, udp_capture  # noqa: E401
    return {m.__name__: str(Path(m.__file__).resolve()) for m in (sfcli, sflog, stampfly, udp_capture)}


def assert_pinned(modules: dict) -> None:
    bad = {k: v for k, v in modules.items() if not v.startswith(str(ROOT) + os.sep)}
    if bad:
        raise SystemExit(f"ERROR: modules resolved outside {ROOT}: {bad}\n"
                         "別の checkout のコードを使っています。中止します。")


def git_head() -> str:
    try:
        return subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True,
                              timeout=10).stdout.strip()
    except Exception:  # noqa: BLE001
        return ""


def cli_ground_steps(ip: str, folder: RunFolder, speaker, trim_off: bool = True) -> dict:
    """
    On the ground, over the vehicle CLI (TCP 23): turn trim learning off (RAM only, NO save),
    save param list / status / mac, then disconnect. Returns facts for run.json.
    地上で機体の CLI（TCP 23）から: トリム学習を止める（RAM のみ・保存しない）、param list・status・mac を
    保存して切断する。
    """
    import asyncio
    from sfcli.utils.vehicle_connection import VehicleCLI

    async def go():
        cli = VehicleCLI()
        await cli.connect(ip, timeout=8.0)
        out = {}
        try:
            out["learn_before"] = await cli.send_command("param get attitude.trim.learn", timeout=5.0)
            if trim_off:
                out["learn_set"] = await cli.send_command("param set attitude.trim.learn 0", timeout=5.0)
            else:   # hover preset: leave the learner running / hover では学習を動かしたままにする
                out["learn_set"] = "(not changed: hover preset keeps trim learning on)"
            out["learn_after"] = await cli.send_command("param get attitude.trim.learn", timeout=5.0)
            out["param_list"] = await cli.send_command("param list", timeout=20.0)
            out["status"] = await cli.send_command("status", timeout=5.0)
            out["mac"] = await cli.send_command("mac", timeout=5.0)
        finally:
            await cli.disconnect()
        return out

    out = asyncio.run(go())
    (folder.path / "param_list.txt").write_text(out["param_list"] + "\n")
    (folder.path / "status_ground.txt").write_text(out["status"] + "\n")
    (folder.path / "mac.txt").write_text(out["mac"] + "\n")
    (folder.path / "trim_learn.txt").write_text(
        "before: " + out["learn_before"] + "\nset   : " + out["learn_set"] + "\nafter : " + out["learn_after"] + "\n")
    confirmed = (re.search(r"attitude\.trim\.learn\s*=\s*0\b", out["learn_after"]) is not None) if trim_off else True
    label = re.search(r"Label:\s*([0-9A-Fa-f]{4})", out["mac"])
    return {"trim_learn_confirmed_zero": confirmed, "trim_learn_reply": out["learn_after"].strip(),
            "mac_label": label.group(1) if label else None}


COVERAGE_MIN = 0.9


def read_bundle_meta(bundle: Path) -> dict:
    import zipfile
    try:
        if Path(bundle).is_dir():
            return json.loads((Path(bundle) / "meta.json").read_text())
        with zipfile.ZipFile(bundle) as zf:
            return json.loads(zf.read("meta.json"))
    except Exception:  # noqa: BLE001
        return {}


def coverage(bundle: Path):
    """
    (covered vehicle seconds, capture wall seconds) from meta.json: imu rows / nominal rate vs
    capture.actual_duration_s. Rows are counted (not last - first timestamp) so a gap in the
    stream is not hidden. None if meta is unavailable.
    meta.json から (機体時間で取れた秒数, 取得の実時間)。最後 - 最初の時刻でなく行数で数えるので、
    途中の欠けが隠れない。meta が無ければ None。
    """
    meta = read_bundle_meta(bundle)
    try:
        imu = meta["streams"]["imu"]
        wall = float(meta["capture"]["actual_duration_s"])
        return imu["rows"] / float(imu.get("nominal_rate_hz", 400.0)), wall
    except (KeyError, TypeError, ValueError):
        return None


def verify_bundle(bundle: Path, expect_tones: int, in_flight: bool) -> List[str]:
    """
    Check that the 0x4E attitude_loop stream is present and parses with the analysis code.
    Returns report lines; a line starting with 'NG' is a failure, 'INFO' is informational.
    0x4E の attitude_loop ストリームがあり、解析コードで読めることを確かめる。'NG' で始まる行が失敗。
    """
    import numpy as np
    import attlib as A
    import field_map
    import solo_report
    lines: List[str] = []
    try:
        import sflog
        findings = sflog.check_bundle(bundle)
        errors = [f for f in findings if f.level == "error"]
        lines.append(("NG" if errors else "OK") + f"  sf log check: {len(errors)} error(s), "
                     f"{len(findings) - len(errors)} warning(s)")
        for f in errors[:5]:
            lines.append(f"      {f}")
    except Exception as exc:  # noqa: BLE001
        lines.append(f"INFO sflog.check_bundle could not run: {exc}")
    try:
        ls = A.load_loop_stream(str(bundle), allow_fallback=False)
    except Exception as exc:  # noqa: BLE001
        lines.append(f"NG  attitude_loop stream not found / unreadable: {exc}")
        return lines
    cov = coverage(bundle)
    if cov is None:
        lines.append("INFO capture coverage unavailable (no meta.json capture.actual_duration_s)")
    else:
        covered, wall = cov
        ok_cov = wall > 0 and covered >= COVERAGE_MIN * wall
        lines.append(("OK  " if ok_cov else "NG  ") + f"capture coverage: vehicle time {covered:.1f} s of "
                     f"capture time {wall:.1f} s ({100*covered/max(wall,1e-9):.0f}%, need >= {COVERAGE_MIN*100:.0f}%)"
                     + ("" if ok_cov else "  -> the vehicle stopped streaming / 機体の配信が止まった"))
    d = ls.axes["roll"]
    lines.append(f"OK  attitude_loop present: {len(ls.t)} rows, ~{ls.fs:.0f} Hz (expect ~200), full={ls.full}, "
                 f"missing={ls.missing or 'none'}")
    if ls.missing:
        lines.append("NG  some logical columns are missing (see field_map.py)")
    if not 150 <= ls.fs <= 250:
        lines.append(f"NG  sample rate {ls.fs:.0f} Hz is not ~200 Hz")
    if in_flight:
        tilt = d.get("tilt")
        if tilt is None or not np.isfinite(tilt).all() or np.nanstd(tilt) <= 0:
            lines.append("NG  tilt_roll is missing, NaN or constant")
        else:
            lines.append(f"OK  tilt_roll parses; std {np.degrees(np.nanstd(tilt)):.3f} deg")
    else:
        # On the ground the firmware leaves every attitude_loop column at 0 (the row is filled only
        # while the attitude loop runs): require the stream (above) and a varying quaternion instead.
        # 地上では attitude_loop の全列が 0（姿勢ループが動く間だけ埋まる）。代わりに quaternion の変動を見る。
        try:
            att = A.read_bundle_streams(str(bundle)).get("attitude", {})
            varies = any(np.nanmax(att[c]) - np.nanmin(att[c]) > 0 for c in ("quat_w", "quat_x", "quat_y", "quat_z")
                         if c in att and len(att[c]))
        except Exception:  # noqa: BLE001
            varies = False
        lines.append(("OK  " if varies else "NG  ") + "attitude stream (quaternion) varies")
        lines.append("INFO attitude_loop contents (tilt, setpoint, PID terms): checked in flight / 中身は飛行中に確認")
    sp_nonzero = float(np.mean(np.abs(d["setpoint"]) > 1e-9)) if "setpoint" in d else float("nan")
    # With a centred stick and zero trim att_sp can be exactly 0 in flight, so judge "the attitude loop
    # ran" by att_out_roll (= Kp*(sp - tilt)), which varies whenever the tilt varies.
    # スティック中立・トリム 0 だと飛行中も att_sp が厳密に 0 になり得る。姿勢ループが動いたかは
    # att_out_roll（傾きが変われば変わる）で判定する。
    out = d.get("rate_sp")
    out_std = float(np.nanstd(out)) if out is not None else 0.0
    if in_flight:
        lines.append(("OK " if out_std > 0 else "NG ") +
                     f" att_out_roll varies (std {out_std:.3g} rad/s): the attitude loop ran and is logged"
                     f" (att_sp_roll non-zero in {sp_nonzero*100:.0f}% of rows, informational)")
        runs = solo_report.segment_runs(d.get("excite_active", np.zeros(len(ls.t))), ls.t)
        lines.append(("OK " if len(runs) == expect_tones else "NG ") +
                     f" excite_active runs: {len(runs)} (accepted tones expected: {expect_tones})")
    else:
        lines.append(f"INFO att_sp_roll non-zero in {sp_nonzero*100:.0f}% / att_out_roll std {out_std:.3g} on the ground "
                     "(the firmware fills it only while the attitude loop runs; check again in flight)")
    return lines


# ---------------------------------------------------------------------------
# Plan printing / dry run
# ---------------------------------------------------------------------------
def plan_lines(tones: List[Tone], gap_s: float) -> List[str]:
    lines, t = [], 0.0
    for n, tone in enumerate(tones, 1):
        lines.append(f"  {n}. {tone.axis} {tone.waveform} {tone.freq_hz:g} Hz, {tone.amp_deg:g} deg, {tone.dur_s:g} s"
                     f"   (T+{t:5.0f} s .. {t + tone.dur_s:5.0f} s)")
        t += tone.dur_s + gap_s
    if tones:
        lines.append(f"  total about {t - gap_s:.0f} s of tones + {gap_s:g} s gaps, plus waiting for the first acceptance")
    else:
        lines.append(f"  no tones: logging only (hover {HOVER_RECORD_S:g} s, trim learning left ON, after {HOVER_SETTLE_S:g} s settle)")
    return lines


def dry_run(tones: List[Tone], speaker, gap_s: float) -> int:
    print("DRY RUN: nothing is sent to a vehicle. / ドライラン: 機体には何も送らない。")
    print("\n".join(plan_lines(tones, gap_s)))
    speaker.say("ドライランです。機体には何も送りません", wait=True)
    if not tones:
        speaker.say("飛行を確認。ホバリングの記録を始めます", wait=True)
        speaker.say("記録終了。着陸してください", wait=True)
    else:
        first = tones[0]
        speaker.say(first.announce(), wait=True)
        if len(tones) > 1:
            speaker.say("終了" if first.pilot else f"終了。中央に戻して、手を離してください。{gap_s:g} 秒後に次、{tones[1].spoken()}", wait=True)
            speaker.say(tones[1].announce(), wait=True)
        speaker.say("全て終了。着陸してください", wait=True)
    for text in ("中止を確認。中央に戻したら手を離してください", "着陸を確認。終了します",
                 "電池が低いので終了。着陸してください"):
        speaker.say(text, wait=True)
    return 0


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--preset", choices=sorted(PRESETS), help="hover | b2 | b3 | low")
    ap.add_argument("--no-pilot", action="store_true",
                    help="old behaviour: ANY stick movement aborts a tone (default: the `pilot` flag, small corrections allowed)")
    ap.add_argument("--tone", action="append", type=parse_tone_arg, metavar="FREQ_HZ,AMP_DEG,DUR_S",
                    help="add a roll sine tone (repeatable; appended after the preset)")
    ap.add_argument("--dry-run", action="store_true", help="print and speak the plan; no vehicle needed")
    ap.add_argument("--bench", action="store_true", help=f"on the ground: log {BENCH_S:g} s and verify the 0x4E stream")
    ap.add_argument("--ip", default="192.168.10.1")
    ap.add_argument("--out-dir", help="run folder (default: logs/solo_<time>_<preset>)")
    ap.add_argument("--gap", type=float, default=GAP_S, help=f"seconds between tones (default {GAP_S:g})")
    ap.add_argument("--bat-min", type=float, default=BATTERY_MIN_V, help="stop below this voltage (default 3.55)")
    ap.add_argument("--first-timeout", type=float, default=FIRST_TONE_TIMEOUT_S)
    ap.add_argument("--allow-low", action="store_true",
                    help="allow --preset low (0.1 Hz, ~0.6 m horizontal travel; needs ~4 m of clear space)")
    ap.add_argument("--no-voice", action="store_true")
    ap.add_argument("--skip-cli", action="store_true",
                    help="do NOT turn trim learning off over the CLI (only if telnet is unavailable)")
    ap.add_argument("--yes", action="store_true", help="do not ask for confirmation on the ground")
    return ap


def start_capture(ip: str):
    import threading as _t
    import udp_capture
    capture = udp_capture.UDPTelemetryCapture(ip, udp_capture.UDP_LOG_PORT)
    thread = _t.Thread(target=lambda: capture.capture(24 * 3600.0), daemon=True)
    thread.start()
    return capture, thread, udp_capture


def stop_and_save(capture, thread, folder: RunFolder, name: str = "solo.sflog.zip") -> Optional[Path]:
    if getattr(folder, "bundle", None) is not None:      # already saved / 保存済み
        return folder.bundle
    # stop() sends the stop command and sets end_time; the capture loop then exits.
    # stop() は停止命令を送り end_time を設定する。取得ループはその後に終了する。
    capture.stop()
    thread.join(timeout=10)
    out = folder.path / name
    try:
        capture.save_bundle(str(out), tool_name="solo_tilt_run", capture_info={"requested_duration_s": 0})
    except Exception as exc:  # noqa: BLE001
        folder.event(f"save_bundle failed: {exc}")
        return None
    folder.event(f"bundle saved: {out}")
    folder.bundle = out
    return out


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    tones: List[Tone] = list(PRESETS.get(args.preset, [])) + list(args.tone or [])
    if not args.preset and not args.tone and not args.bench:
        print("ERROR: give --preset (hover|b2|b3|low), --tone, or --bench")
        return 2
    if args.no_pilot:
        tones = [Tone(t.freq_hz, t.amp_deg, t.dur_s, t.axis, t.waveform, pilot=False) for t in tones]
    for tone in tones:
        err = validate_tone(tone)
        if err:
            print(f"ERROR: tone {tone}: {err}")
            return 2
    if args.preset == "low" and not args.allow_low:
        print("ERROR: --preset low moves the vehicle ~0.6 m peak-to-peak horizontally (needs ~4 m of clear "
              "space); in a small room add --allow-low if you really want it.\n"
              "--preset low は水平に約 0.6 m 動く。狭い部屋では使わない。使うなら --allow-low を付ける。")
        return 2
    speaker = Speaker(enabled=not args.no_voice)
    if args.dry_run:
        return dry_run(tones, speaker, args.gap)

    modules = resolved_modules()
    assert_pinned(modules)
    print("Using code from this checkout / このチェックアウトのコードを使用:")
    for k, v in modules.items():
        print(f"  {k:12s} {v}")

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    label = "bench" if args.bench else (args.preset or "custom")
    folder = RunFolder(Path(args.out_dir) if args.out_dir else ROOT / "logs" / f"solo_{stamp}_{label}")
    print(f"Run folder / 実験フォルダ: {folder.path}")
    meta = {"started": _now_iso(), "argv": sys.argv, "git_head": git_head(), "modules": modules,
            "preset": args.preset, "tones": [t.__dict__ for t in tones], "bench": args.bench,
            "battery_min_v": args.bat_min, "gap_s": args.gap, "voice": speaker.voice}

    capture, thread, udp_capture = start_capture(args.ip)
    view = TelemetryView(capture, udp_capture.PKT_STATUS)
    try:
        # --- wait for telemetry and read the ground facts / テレメトリを待ち、地上の状況を読む -----
        for _ in range(100):
            if view.count() > 0:
                break
            time.sleep(0.1)
        if view.count() == 0:
            speaker.say("機体からデータが来ません。Wi-Fi と電源を確認してください", wait=True)
            meta["finish"] = "no_telemetry"
            return 1
        v0 = view.voltage()
        state0 = view.flight_state()
        meta.update(ground_voltage=v0, flight_state_at_start=state0, vehicle_id=capture.vehicle_id())
        folder.event(f"telemetry up: vehicle_id={capture.vehicle_id()} voltage={_fmt_v(v0)} V state={state0}")

        if args.bench:
            folder.event(f"bench: logging {BENCH_S:g} s")
            end = time.monotonic() + BENCH_S
            while time.monotonic() < end:
                time.sleep(0.5)
            bundle = stop_and_save(capture, thread, folder)
            report = verify_bundle(bundle, 0, in_flight=False) if bundle else ["NG  bundle not saved"]
            print("\n".join(report))
            (folder.path / "bench_report.txt").write_text("\n".join(report) + "\n")
            meta["bench_report"] = report
            ok = bundle is not None and not any(l.startswith("NG") for l in report)
            speaker.say("ベンチ確認、問題なし" if ok else "ベンチ確認、問題あり。画面を見てください", wait=True)
            return 0 if ok else 1

        if state0 != FLIGHT_STATE_FLYING and v0 is not None and v0 < GROUND_MIN_V:
            speaker.say(f"電池電圧が{GROUND_MIN_V:g}ボルト未満です。電池を替えてください", wait=True)
            print(f"ERROR: ground voltage {v0:.2f} V < {GROUND_MIN_V} V")
            meta["finish"] = "ground_voltage_low"
            return 1

        # --- CLI on the ground: trim learning off, record parameters / 地上の CLI 手順 ---------
        if not tones:
            print("hover preset: trim learning is LEFT ON (the learner trims the vehicle; saved at touchdown) / "
                  "hover ではトリム学習を止めない（着陸時に保存される）")
        if args.skip_cli:
            print("WARNING: --skip-cli: trim learning NOT turned off / トリム学習を止めていません")
        else:
            try:
                facts = cli_ground_steps(args.ip, folder, speaker, trim_off=bool(tones))
            except Exception as exc:  # noqa: BLE001
                speaker.say("機体の CLI に接続できません。中止します", wait=True)
                print(f"ERROR: vehicle CLI step failed: {exc!r}\n"
                      "  telnet が使えないとトリム学習を止められません。--skip-cli で飛ばせますが非推奨です。")
                meta["finish"] = "cli_failed"
                return 1
            meta.update(facts)
            folder.event(f"trim learn reply: {facts['trim_learn_reply']!r}, mac label {facts['mac_label']}")
            if not facts["trim_learn_confirmed_zero"]:
                print("ERROR: attitude.trim.learn が 0 になったことを確認できません:", facts["trim_learn_reply"])
                speaker.say("トリム学習の停止を確認できません。画面を見てください", wait=True)
                if not (args.yes or (sys.stdin.isatty() and input("続行しますか? [y/N] ").strip().lower() == "y")):
                    meta["finish"] = "trim_learn_unconfirmed"
                    return 1

        (folder.path / "run.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False, default=str))
        speaker.say("準備完了。離陸して、ALT_HOLD でホバリングし、スティックを中立にしてください", wait=True)

        # --- hover preset: logging only / ホバー記録のみ ------------------------------------
        if not tones:
            meta["finish"] = run_hover(view, speaker, folder, args.bat_min, args.first_timeout)
        else:
            def send_tilt(line: str, timeout: float) -> str:
                from stampfly import StampFly
                fly = StampFly(args.ip)          # fresh socket each time: no stale replies / 毎回新規ソケット
                try:
                    fly.connect()
                    return fly.send(line, timeout=timeout)
                finally:
                    fly.close()

            runner = SoloRunner(tones, folder, speaker, send_tilt, view.voltage, gap_s=args.gap,
                                first_timeout_s=args.first_timeout, battery_min_v=args.bat_min)
            try:
                meta["finish"] = runner.run()
            except KeyboardInterrupt:
                meta["finish"] = "interrupted"
                folder.event("Ctrl-C -> saving the log")
    finally:
        bundle = stop_and_save(capture, thread, folder)
        meta["ended"] = _now_iso()
        meta["stream_restarts"] = capture.restarts
        meta["stream_restart_times_s"] = capture.restart_times
        meta["heartbeat_errors"] = capture.heartbeat_errors
        meta["last_heartbeat_error"] = capture.last_heartbeat_error
        meta["heartbeat_max_gap_s"] = capture.heartbeat_max_gap_s
        meta["rx_max_gap_s"] = capture.rx_max_gap_s
        if capture.restarts:
            folder.event(f"WARNING: the vehicle stopped streaming {capture.restarts} time(s); start re-sent "
                         f"at {capture.restart_times}")
        (folder.path / "run.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False, default=str))
    return finish_report(bundle, folder, tones, meta, speaker)


def run_hover(view: TelemetryView, speaker, folder: RunFolder, bat_min: float, timeout_s: float) -> str:
    """Wait for FLYING, settle, record HOVER_RECORD_S, watching battery and landing. / FLYING を待ち、ホバー記録。"""
    end = time.monotonic() + timeout_s
    while view.flight_state() != FLIGHT_STATE_FLYING:
        if time.monotonic() > end:
            speaker.say("離陸を検出できません。終了します", wait=True)
            return "start_timeout"
        time.sleep(1.0)
    folder.event("FLYING detected")
    time.sleep(HOVER_SETTLE_S)
    speaker.say(f"飛行を確認。{HOVER_RECORD_S:g} 秒間、ホバリングを記録します")
    folder.event(f"hover record start ({HOVER_RECORD_S:g} s)")
    t_end = time.monotonic() + HOVER_RECORD_S
    t_loop_check = time.monotonic() + 5.0
    loop_checked = False
    next_check = time.monotonic()
    while time.monotonic() < t_end:
        if view.flight_state() != FLIGHT_STATE_FLYING:
            speaker.say("着陸を確認。終了します", wait=True)
            return "landed"
        if not loop_checked and time.monotonic() >= t_loop_check:
            loop_checked = True
            if view.loop_constant(5.0):
                speaker.say("エヌジー。姿勢ループの記録が一定です")
                folder.event("NG: att_out_roll constant for 5 s in flight")
            else:
                folder.event("attitude_loop varies in flight: OK")
        if time.monotonic() >= next_check:
            next_check += 5.0
            v = view.voltage(wait_s=1.5)
            if v is not None and v < bat_min:
                speaker.say("電池が低いので終了。着陸してください", wait=True)
                folder.event(f"battery {v:.2f} V -> stop")
                return "battery_low"
        time.sleep(0.5)
    speaker.say("記録終了。着陸してください", wait=True)
    return "completed"


def add_stick_columns(bundle: Path, folder: RunFolder) -> None:
    """Fill stick_off_frac / stick_max of the accepted index rows from the pilot stream (excite_active runs, in order). / 受理行にスティック操作量を書き足す。"""
    import solo_report
    try:
        ls = A.load_loop_stream(str(bundle), allow_fallback=False)
        streams = A.read_bundle_streams(str(bundle))
        runs = solo_report.segment_runs(ls.axes["roll"]["excite_active"], ls.t)
        with open(folder.index_path, newline="") as fh:
            rows = list(csv.DictReader(fh))
        k = 0
        for r in rows:
            if r["accepted"] == "1" and k < len(runs):
                i0, i1 = runs[k]
                k += 1
                st = solo_report.stick_stats(streams, float(ls.t[i0]), float(ls.t[i1 - 1]))
                if st:
                    r["stick_off_frac"], r["stick_max"] = f"{st[0]:.3f}", f"{st[1]:.2f}"
        with open(folder.index_path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=INDEX_COLUMNS)
            w.writeheader()
            for r in rows:
                w.writerow({c: r.get(c, "") for c in INDEX_COLUMNS})
    except Exception as exc:  # noqa: BLE001
        folder.event(f"stick columns not added: {exc!r}")


def finish_report(bundle: Optional[Path], folder: RunFolder, tones: List[Tone], meta: dict, speaker) -> int:
    print(f"\nfinish: {meta.get('finish')}")
    ok = bundle is not None
    if bundle is not None:
        add_stick_columns(bundle, folder)
        with open(folder.index_path, newline="") as fh:
            accepted = sum(1 for r in csv.DictReader(fh) if r["accepted"] == "1")
        report = verify_bundle(bundle, accepted, in_flight=True)
        print("\n".join(report))
        (folder.path / "verify_report.txt").write_text("\n".join(report) + "\n")
        ok = not any(l.startswith("NG") for l in report)
    print(f"\n次の一手 / next:  python3 analysis/scripts/attitude_lowfreq_20261029/solo_report.py {folder.path}")
    speaker.say("記録を保存しました" if ok else "記録に問題があります。画面を見てください", wait=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
