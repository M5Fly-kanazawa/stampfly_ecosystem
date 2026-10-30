#!/usr/bin/env python3
"""
Live Tello-API + truth over the emulator's stdin/stdout (blocks-SILS plan, work A)
エミュレータの標準入出力越しのライブ Tello API と真値（ブロック×SILS 計画・作業 A）

Verifies, with NO manual interaction, the protocol that `sf blocks --sils` builds
on (docs/plans/blocks-sils-course-plan.md section 5.1; the protocol reference is
simulator/sils/README.md). The emulator (`emu_vehicle`, the real unmodified
firmware) is launched at a high speed factor and driven like a client would:

  * `READY t=<s>` appears once boot calibration is done, and with fast boot
    (SILS_EMU_REALTIME_AFTER_READY) the boot does NOT take real time.
  * `api <text>` reaches the firmware's Tello-API parser: `command`, `takeoff`,
    `forward 100`, `land` each answer `ok` (read from the `ApiTask: reply:` log
    line on stderr), and the `TRUTH` line (plant ground truth, NED) shows the
    vehicle actually rising, moving ~1 m along its start heading and landing.
  * SILS_EMU_REALTIME=<factor> parses as documented, and paces at that factor.
  * Emergency stop: a single `disarm` in POS_HOLD flight is only an AUTO-LANDING
    (gentle descent, motors running); `kill` cuts the motors (free fall, ~g).
  * Limits: 63 characters per `api` line, 8-slot firmware queue.
  * With none of the env vars set, none of the new output lines appear.

手動操作なしで、`sf blocks --sils` が土台にするプロトコル（計画書 §5.1、仕様は
simulator/sils/README.md）を検証する。エミュレータ（`emu_vehicle`、無改変の実ファーム）
を高倍率で起動し、クライアントと同じ形で駆動する:
  * 起動校正が終わると `READY t=<s>` が出る。早送り起動
    （SILS_EMU_REALTIME_AFTER_READY）なら起動が実時間を消費しない。
  * `api <text>` がファームの Tello API パーサに届く: `command`・`takeoff`・
    `forward 100`・`land` がそれぞれ `ok` を返し（stderr の `ApiTask: reply:` 行から読む）、
    `TRUTH` 行（プラントの真値、NED）で機体が実際に上昇・起動時の向きに約 1 m 移動・着陸する。
  * SILS_EMU_REALTIME=<倍率> が文書どおりに解釈され、その倍率でペーシングされる。
  * 非常停止: POS_HOLD 飛行中の `disarm` 1 回は自動着陸（緩降下・モータ稼働）に
    しかならず、`kill` がモータを止める（自由落下、加速度 ~g）。
  * 制約: `api` 1 行 63 文字、ファームの待ち行列 8 スロット。
  * 環境変数を一切設定しなければ、新しい出力行は出ない。

Prerequisite / 事前条件:
    source setup_env.sh && sf sils build
    python3 -m pytest simulator/tests/test_realtime_api.py -v
Whole file takes roughly 20 s of wall-clock time (measured 20 s, also under full CPU
load; budget: 60 s).
ファイル全体で壁時計およそ 20 秒（実測 20 秒。全 CPU に負荷をかけても同じ。上限 60 秒）。
"""

import math
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Tuple

import pytest

from sfcli.utils.paths import paths


def _exe(name: str) -> Path:
    suffix = ".exe" if sys.platform.startswith("win") else ""
    return paths.sils_build() / f"{name}{suffix}"


EMU_VEHICLE = _exe("emu_vehicle")
MODEL = paths.root() / "simulator" / "sils" / "models" / "stampfly.xml"
ACRO_SCN = paths.root() / "simulator" / "sils" / "scenarios" / "acro_flight.scn"

# Env vars this test controls; every child starts from an environment with these
# removed so a stray variable in the developer's shell cannot change a result.
# この試験が制御する環境変数。開発者のシェルに残った変数が結果を変えないよう、子プロセスは
# まずこれらを除いた環境から始める。
_CONTROLLED_ENV = (
    "SILS_EMU_REALTIME", "SILS_EMU_REALTIME_AFTER_READY", "SILS_EMU_RC_STDIN",
    "SILS_EMU_FLIGHTLOG", "SILS_EMU_EVENTS",
)

SPEED_FAST = "8"                 # the high factor used for flights / 飛行試験に使う高倍率
LONG_DURATION_US = 600_000_000   # 600 virtual s: the client ends the run with `quit` / 終了は quit で行う
WAIT_TIMEOUT_S = 40.0            # generous per-step wall timeout (never asserted as a duration)
                                 # 1 ステップあたりの壁時計タイムアウト（所要時間としては検査しない）

# Physical expectations (SI). Chosen from measurements of the real emulator, with
# margin, and each one separates the claim from its opposite.
# 物理量の期待値（SI）。実エミュレータでの実測から余裕を付けて決めており、いずれも主張と
# その反対を区別できる。
HOVER_ALT_MIN_M = 0.30           # takeoff captures ~0.5 m / 離陸は約 0.5 m で捕捉
HOVER_ALT_MAX_M = 0.70
FORWARD_MIN_M = 0.80             # `forward 100` = 1 m; reached within 0.15 m
FORWARD_MAX_M = 1.40
CROSS_TRACK_MAX_M = 0.30
LANDED_ALT_MAX_M = 0.05
START_YAW_DEG = 90.0             # plan F6: the vehicle starts facing EAST (NED yaw +90 deg)
START_YAW_TOL_DEG = 2.0
GRAVITY = 9.81                   # [m/s^2]
FREEFALL_ACCEL_MIN = 7.0         # motors off => vertical acceleration near g
GENTLE_DESCENT_VD_MAX = 1.0      # auto-land descends at ~0.3 m/s; free fall reaches >2 m/s
FREEFALL_VD_MIN = 1.5


def _require_built() -> None:
    if not EMU_VEHICLE.exists():
        pytest.fail(
            f"{EMU_VEHICLE} not built — run 'source setup_env.sh && sf sils build' first"
        )


def _parse_kv(line: str) -> Dict[str, float]:
    """Parse "PREFIX k=v k=v ..." into {key: float}, skipping non-numeric values.

    "PREFIX k=v k=v ..." を {key: float} に変換する（数値でない値は無視）。
    """
    fields: Dict[str, float] = {}
    for token in line.split()[1:]:
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        try:
            fields[key] = float(value)
        except ValueError:
            pass
    return fields


def _yaw_deg(sample: Dict[str, float]) -> float:
    """Heading [deg] (NED yaw, 0 = north, +90 = east) from a TRUTH quaternion.

    TRUTH クォータニオンからの機首方位 [deg]（NED の yaw、0=北、+90=東）。
    """
    w, x, y, z = sample["qw"], sample["qx"], sample["qy"], sample["qz"]
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


_REPLY_RE = re.compile(r"ApiTask: reply: (.*)$")


class EmuSession:
    """One `emu_vehicle` child process driven the way a client (sf blocks --sils) would.

    A reader thread per pipe timestamps every line with the wall clock, so a test can
    both look at content and measure wall-clock behaviour. stdout and stderr are kept
    separate on purpose: the protocol puts STATE/TRUTH/READY on stdout and the
    firmware log (incl. API replies) on stderr.

    `sf blocks --sils` と同じやり方で駆動する `emu_vehicle` 子プロセス 1 つ。パイプごとの
    読み取りスレッドが各行に壁時計の時刻を付けるので、内容と壁時計上の挙動の両方を試験できる。
    stdout と stderr は意図的に分ける: プロトコルは STATE/TRUTH/READY を stdout、
    ファームのログ（API の応答を含む）を stderr に出す。
    """

    def __init__(self, speed: str, after_ready: bool = True,
                 duration_us: int = LONG_DURATION_US, scenario: "Path | None" = None):
        _require_built()
        env = {k: v for k, v in os.environ.items() if k not in _CONTROLLED_ENV}
        env["SILS_EMU_REALTIME"] = speed
        env["SILS_EMU_RC_STDIN"] = "1"           # stdin carries the protocol / 標準入力がプロトコルを運ぶ
        if after_ready:
            env["SILS_EMU_REALTIME_AFTER_READY"] = "1"

        argv = [str(EMU_VEHICLE), str(MODEL), str(duration_us)]
        if scenario is not None:
            argv.append(str(scenario))

        self.t0 = time.monotonic()
        self.proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace", bufsize=1, env=env,
        )
        self.out: List[Tuple[float, str]] = []   # (wall seconds since launch, stdout line)
        self.err: List[Tuple[float, str]] = []   # (wall seconds since launch, stderr line)
        for stream, sink in ((self.proc.stdout, self.out), (self.proc.stderr, self.err)):
            threading.Thread(target=self._read, args=(stream, sink), daemon=True).start()

    def _read(self, stream, sink) -> None:
        for raw in stream:   # ends at EOF when the child exits / 子の終了で EOF になり終わる
            sink.append((time.monotonic() - self.t0, raw.rstrip("\n")))

    def __enter__(self) -> "EmuSession":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def wall(self) -> float:
        return time.monotonic() - self.t0

    # -- sending / 送信 ------------------------------------------------------------
    def send(self, line: str) -> None:
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    # -- waiting / 待機 ------------------------------------------------------------
    def wait_until(self, predicate, what: str, timeout: float = WAIT_TIMEOUT_S):
        """Poll until predicate() returns a truthy value, and return it.

        predicate() が真値を返すまで待ち、その値を返す。
        """
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            if self.proc.poll() is not None and not predicate():
                tail = "\n".join(line for _, line in self.err[-15:])
                pytest.fail(f"emu_vehicle exited (code {self.proc.returncode}) while "
                            f"waiting for {what}\n{tail}")
            time.sleep(0.005)
        pytest.fail(f"timed out after {timeout:.0f} s waiting for {what}")

    def wait_ready(self) -> Tuple[float, float]:
        """Wait for the READY line; return (wall seconds it arrived, its virtual t)."""
        def find():
            for wall, line in list(self.out):
                if line.startswith("READY "):
                    return wall, _parse_kv(line)["t"]
            return None
        return self.wait_until(find, "READY")

    def truth(self) -> List[Dict[str, float]]:
        """All TRUTH samples so far, each with an extra 'wall' key (arrival time)."""
        samples = []
        for wall, line in list(self.out):
            if line.startswith("TRUTH "):
                fields = _parse_kv(line)
                fields["wall"] = wall
                samples.append(fields)
        return samples

    def wait_virtual(self, t_s: float) -> None:
        """Wait until a TRUTH sample with virtual time >= t_s has arrived."""
        self.wait_until(lambda: (self.truth() or [{"t": -1.0}])[-1]["t"] >= t_s,
                        f"virtual time {t_s:.2f} s")

    def replies(self) -> List[str]:
        """Every `ApiTask: reply:` text so far (the API's answers), in order."""
        found = []
        for _, line in list(self.err):
            match = _REPLY_RE.search(line)
            if match:
                found.append(match.group(1))
        return found

    def api(self, command: str) -> str:
        """Send `api <command>` and return the firmware's reply text ("ok", ...)."""
        count = len(self.replies())
        self.send(f"api {command}")
        self.wait_until(lambda: len(self.replies()) > count, f"reply to 'api {command}'")
        return self.replies()[count]

    def stdout_text(self) -> str:
        return "\n".join(line for _, line in list(self.out))

    def stderr_text(self) -> str:
        return "\n".join(line for _, line in list(self.err))

    def last_mode(self) -> str:
        """The `mode=` field of the newest STATE line (e.g. "IDLE_GROUND:STABILIZE")."""
        for _, line in reversed(list(self.out)):
            if line.startswith("STATE "):
                for token in line.split():
                    if token.startswith("mode="):
                        return token[5:]
        return ""

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                self.send("quit")
            except (BrokenPipeError, OSError, ValueError):
                pass
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)
        if self.proc.stdin and not self.proc.stdin.closed:
            try:
                self.proc.stdin.close()
            except (BrokenPipeError, OSError):
                pass


def _hover(emu: EmuSession, hover_s: float = 2.0) -> float:
    """Boot, take off through the API and hover; return the virtual time now.

    起動 → API で離陸 → ホバリング。現在の仮想時刻を返す。
    """
    emu.wait_ready()
    assert emu.api("command") == "ok"
    assert emu.api("takeoff") == "ok"
    t_now = emu.truth()[-1]["t"]
    emu.wait_virtual(t_now + hover_s)
    return emu.truth()[-1]["t"]


# =============================================================================
# The flight: READY -> command / takeoff / forward 100 / land, all "ok", truth moves.
# 飛行: READY → command / takeoff / forward 100 / land がすべて ok、真値が動く。
# =============================================================================

def test_api_flight_sequence_at_high_speed():
    started = time.monotonic()
    with EmuSession(SPEED_FAST) as emu:
        ready_wall, ready_t = emu.wait_ready()

        # Boot really ran (virtual), and fast boot made it cheap (wall).
        # 起動は実際に走っており（仮想）、早送り起動で安く済んでいる（壁時計）。
        assert ready_t > 1.0, f"READY at virtual t={ready_t}s — boot calibration cannot be that fast"
        assert ready_wall < ready_t / 2.0, (
            f"fast boot did not skip real-time pacing: READY at virtual {ready_t:.2f}s "
            f"took {ready_wall:.2f}s of wall clock")

        # The first sample is the vehicle at rest on the ground, facing east (plan F6).
        # 最初のサンプルは地上で静止し東を向く機体（計画書 F6）。
        first = emu.truth()[0]
        assert abs(_yaw_deg(first) - START_YAW_DEG) < START_YAW_TOL_DEG, (
            f"start heading {_yaw_deg(first):.1f} deg, plan F6 says +90 (east)")
        assert -first["d"] < LANDED_ALT_MAX_M, "vehicle should start on the ground"
        yaw0 = math.radians(_yaw_deg(first))

        assert emu.api("command") == "ok"
        assert emu.api("takeoff") == "ok"
        hover = emu.truth()[-1]
        altitude = -hover["d"]
        assert HOVER_ALT_MIN_M < altitude < HOVER_ALT_MAX_M, (
            f"after takeoff the truth altitude is {altitude:.3f} m")

        assert emu.api("forward 100") == "ok"
        moved = emu.truth()[-1]
        d_north, d_east = moved["n"] - hover["n"], moved["e"] - hover["e"]
        along = math.cos(yaw0) * d_north + math.sin(yaw0) * d_east    # start-heading axis
        cross = math.sin(yaw0) * d_north - math.cos(yaw0) * d_east
        assert FORWARD_MIN_M < along < FORWARD_MAX_M, (
            f"forward 100 moved {along:.3f} m along the start heading "
            f"(dN={d_north:.3f}, dE={d_east:.3f})")
        assert abs(cross) < CROSS_TRACK_MAX_M, f"cross-track drift {cross:.3f} m"

        assert emu.api("land") == "ok"
        # The reply arrives at touchdown; let the last samples settle.
        # 応答は接地時に来る。最後のサンプルが落ち着くのを待つ。
        emu.wait_virtual(emu.truth()[-1]["t"] + 0.5)
        samples = emu.truth()
        assert -samples[-1]["d"] < LANDED_ALT_MAX_M, "vehicle did not end on the ground"

        # The TRUTH stream itself: monotonic virtual time at ~30 Hz, unit quaternion.
        # TRUTH 自体: 単調な仮想時刻・約 30 Hz・単位クォータニオン。
        times = [s["t"] for s in samples]
        assert times == sorted(times)
        gaps = sorted(b - a for a, b in zip(times, times[1:]))
        median_gap = gaps[len(gaps) // 2]
        assert 0.030 <= median_gap <= 0.040, f"TRUTH period {median_gap:.4f} s, expected ~0.033"
        for s in (samples[0], samples[len(samples) // 2], samples[-1]):
            norm = math.sqrt(s["qw"] ** 2 + s["qx"] ** 2 + s["qy"] ** 2 + s["qz"] ** 2)
            assert abs(norm - 1.0) < 1e-3, f"TRUTH quaternion norm {norm}"

    assert time.monotonic() - started < 60.0, "the flight test must fit the 60 s budget"


# =============================================================================
# Emergency stop: `disarm` = auto-landing, `kill` = motor cut.
# 非常停止: `disarm` は自動着陸、`kill` がモータ停止。
# =============================================================================

def _vertical_speed_window(samples, t_from: float, t_to: float):
    return [s for s in samples if t_from <= s["t"] <= t_to]


def _first_fall(window):
    """(t, vd) points of the FIRST uninterrupted speed-up of the downward speed above
    0.8 m/s — the free-fall itself, before any impact/bounce with the ground.

    下向き速度が 0.8 m/s を超えてから最初に途切れず増え続ける区間の (t, vd)。接地・跳ね返りの
    前の、自由落下そのもの。
    """
    points = []
    for sample in window:
        if not points:
            if sample["vd"] > 0.8:
                points.append((sample["t"], sample["vd"]))
        elif sample["vd"] > points[-1][1]:
            points.append((sample["t"], sample["vd"]))
        else:
            break
    return points


def _fit_slope(points) -> float:
    """Least-squares slope of (t, value) pairs."""
    n = len(points)
    mean_t = sum(t for t, _ in points) / n
    mean_v = sum(v for _, v in points) / n
    num = sum((t - mean_t) * (v - mean_v) for t, v in points)
    den = sum((t - mean_t) ** 2 for t, _ in points)
    return num / den


def test_disarm_in_flight_only_starts_an_auto_landing():
    with EmuSession(SPEED_FAST) as emu:
        t_cmd = _hover(emu)
        emu.send("disarm")
        emu.wait_virtual(t_cmd + 1.0)
        window = _vertical_speed_window(emu.truth(), t_cmd, t_cmd + 1.0)

        # Falsifiable: if `disarm` cut the motors, the vehicle would free-fall and the
        # downward speed would pass 1.5 m/s within 0.3 s. Observed: a gentle ~0.3 m/s.
        # 反証可能: `disarm` がモータを止めるなら機体は自由落下し、0.3 秒で下向き速度が
        # 1.5 m/s を超える。実測は緩やかな約 0.3 m/s。
        assert max(s["vd"] for s in window) < GENTLE_DESCENT_VD_MAX, (
            "disarm made the vehicle fall — it should only start an auto-landing")
        assert -window[-1]["d"] > 0.15, "vehicle already on the ground 1 s after a mere disarm"
        stderr = emu.stderr_text()
        assert "DISARM in POS_HOLD → auto-land (LANDING)" in stderr
        assert "DISARM accepted (LANDING → IDLE_GROUND)" not in stderr, \
            "a single disarm must not be the second (cutting) press"


def test_kill_in_flight_cuts_the_motors():
    with EmuSession(SPEED_FAST) as emu:
        t_cmd = _hover(emu)
        emu.send("kill")
        emu.wait_virtual(t_cmd + 1.5)
        samples = emu.truth()
        window = _vertical_speed_window(samples, t_cmd, t_cmd + 1.5)

        # Motors off => the vehicle accelerates downward at ~g. Fit the slope of the
        # downward speed over the first falling stretch; a running-motor descent would
        # be < 1.
        # モータ停止 → 機体は約 g で下向きに加速する。最初の落下区間の下向き速度の傾きを当てはめる。
        # モータ稼働の降下なら傾きは 1 未満。
        falling = _first_fall(window)
        assert len(falling) >= 4, "no free-fall segment in the truth — the motors were not cut"
        slope = _fit_slope(falling)
        assert FREEFALL_ACCEL_MIN < slope < GRAVITY + 1.5, (
            f"vertical acceleration {slope:.2f} m/s^2, free fall would be ~{GRAVITY}")
        assert max(s["vd"] for s in window) > FREEFALL_VD_MIN
        assert -window[-1]["d"] < LANDED_ALT_MAX_M, "vehicle should be on the ground after the fall"

        stderr = emu.stderr_text()
        for expected in ("DISARM in POS_HOLD → auto-land (LANDING)",       # press 1
                         "DISARM accepted (LANDING → IDLE_GROUND)",         # press 2 = the cut
                         "Actuator disarmed (all duties = 0)"):             # duties really 0
            assert expected in stderr, f"missing firmware log line: {expected}"
        assert stderr.index("auto-land (LANDING)") < stderr.index("DISARM accepted (LANDING")
        assert "kill: disarmed after 2 ARM press(es)" in emu.stdout_text()


def test_kill_on_the_ground_never_rearms():
    with EmuSession(SPEED_FAST) as emu:
        emu.wait_ready()

        # Disarmed: nothing to do, and nothing pressed.
        # disarmed: することは無く、何も押さない。
        emu.send("kill")
        emu.wait_until(lambda: "kill: already disarmed" in emu.stdout_text(),
                       "'kill: already disarmed'")
        assert emu.last_mode().startswith("IDLE_GROUND")

        # Armed on the ground: ONE press disarms; a blind second press would re-ARM.
        # 地上で ARM 済み: 1 回押して DISARM。盲目的な 2 回目は再 ARM してしまう。
        emu.send("arm")
        emu.wait_until(lambda: emu.last_mode().startswith("ARMED_GROUND"), "ARMED_GROUND")
        emu.send("kill")
        emu.wait_until(lambda: "kill: disarmed after 1 ARM press(es)" in emu.stdout_text(),
                       "'kill: disarmed after 1 ARM press'")
        t_now = emu.truth()[-1]["t"]
        emu.wait_virtual(t_now + 2.0)
        assert emu.last_mode().startswith("IDLE_GROUND"), \
            f"vehicle is {emu.last_mode()} 2 s after kill — it must stay disarmed"


# =============================================================================
# Limits: 63 characters per `api` line; the firmware queue holds 8 lines.
# 制約: `api` 1 行 63 文字、ファームの待ち行列は 8 行。
# =============================================================================

def test_api_line_length_limit_is_63_characters():
    with EmuSession(SPEED_FAST) as emu:
        emu.wait_ready()
        assert emu.api("command") == "ok"

        # 63 characters (unknown command) is accepted and answered by the firmware.
        # 63 文字（未知のコマンド）は受理され、ファームが応答する。
        assert emu.api("z" * 63) == "error unknown command"

        # 64 characters is dropped whole, with a warning, and never truncated (a
        # truncated line would have been answered like the 63-character one above).
        # 64 文字は丸ごと捨てられ警告が出る。切り詰めない（切り詰めていれば上の 63 文字と
        # 同じ応答が返るはず）。
        before = len(emu.replies())
        emu.send("api " + "z" * 64)
        emu.wait_until(lambda: "too long (64 > 63 chars)" in emu.stderr_text(),
                       "the 'too long' warning")
        time.sleep(0.3)
        assert len(emu.replies()) == before, "a 64-character line reached the firmware"

        # The plan's own commands all fit comfortably.
        # 計画書の実コマンドは余裕で収まる。
        assert len("go 300 300 200 100") < 63


def test_burst_beyond_the_queue_is_dropped_with_a_warning():
    with EmuSession(SPEED_FAST) as emu:
        emu.wait_ready()
        assert emu.api("command") == "ok"
        time.sleep(0.2)                               # let the queue be empty
        before = len(emu.replies())

        # 12 lines in ONE write arrive in one emulator tick: the consumer cannot run in
        # between, so only 8 fit. The emulator drops the other 4 and says so.
        # 12 行を 1 回の write で送ると 1 tick に届く。その間は消費側が走れず 8 行しか入らない。
        # 残り 4 行はエミュレータが捨てて警告する。
        emu.proc.stdin.write("api battery?\n" * 12)
        emu.proc.stdin.flush()
        emu.wait_until(lambda: len(emu.replies()) >= before + 8, "8 replies")
        time.sleep(0.5)
        assert len(emu.replies()) == before + 8
        warnings = [l for _, l in list(emu.err) if "burst exceeds the firmware queue" in l]
        assert len(warnings) == 4


def test_firmware_queue_drops_silently_while_a_command_blocks():
    """Documents a limit the emulator cannot detect (the queue is inside the firmware):
    while ApiTask sits in a blocking command (takeoff/land/move), further lines wait
    in an 8-slot queue and any beyond that vanish WITHOUT a message. A client must
    therefore wait for each reply before sending the next line.

    エミュレータからは検出できない制約の記録（待ち行列はファーム内にある）: ApiTask が
    ブロックするコマンド（takeoff/land/移動）の中にいる間、後続の行は 8 スロットの待ち行列に
    溜まり、それを超えた分は「何の通知もなく」消える。だからクライアントは応答を待ってから
    次の行を送る。
    """
    with EmuSession("2") as emu:            # slower, so the takeoff blocks for > 1 s of wall clock
        emu.wait_ready()
        assert emu.api("command") == "ok"
        before = len(emu.replies())
        emu.send("api takeoff")
        time.sleep(0.15)                    # ApiTask is now inside cmdTakeoff's wait
        for _ in range(12):
            emu.send("api battery?")
            time.sleep(0.03)                # one line per tick, 12 in total
        emu.wait_until(lambda: len(emu.replies()) >= before + 1 + 8, "takeoff + 8 replies")
        time.sleep(1.0)
        replies = emu.replies()[before:]
        assert replies[0] == "ok"           # the takeoff itself
        assert len(replies) - 1 == 8, (
            f"expected exactly 8 of the 12 queued lines answered, got {len(replies) - 1}")


# =============================================================================
# Speed factor and pacing.
# 倍率とペーシング。
# =============================================================================

@pytest.mark.parametrize("value, expected", [
    ("1", 1.0), ("8", 8.0), ("0.5", 0.5), ("2.5", 2.5), ("1e1", 10.0), (" 8 ", 8.0),
    # Not a positive finite number: still real-time pacing at 1.0x (the pre-factor
    # behaviour, "set = enabled"), never "disabled".
    # 正の有限数でない値: 従来どおり等倍でペーシング有効（「設定されていれば有効」）。無効にはならない。
    ("0", 1.0), ("-3", 1.0), ("abc", 1.0), ("8x", 1.0), ("inf", 1.0), ("nan", 1.0),
    ("", 1.0), ("on", 1.0),
])
def test_speed_factor_parsing(value, expected):
    _require_built()
    env = {k: v for k, v in os.environ.items() if k not in _CONTROLLED_ENV}
    env["SILS_EMU_REALTIME"] = value
    result = subprocess.run(
        [str(EMU_VEHICLE), str(MODEL), "2000"],      # 2 ms of virtual time: just the banner
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, encoding="utf-8", errors="replace", env=env, timeout=30,
    )
    assert result.returncode == 0, result.stderr[-500:]
    match = re.search(r"realtime pacing ON \(speed=([0-9.e+-]+)x\)", result.stdout)
    assert match, f"no realtime banner for SILS_EMU_REALTIME={value!r}:\n{result.stdout[-300:]}"
    assert float(match.group(1)) == pytest.approx(expected)


def test_fast_boot_does_not_spend_real_time_on_the_boot():
    # Speed 1 makes the contrast large: a real-time boot takes ~3.5 s of wall clock.
    # 倍率 1 だと差が大きい: 実時間の起動は壁時計で約 3.5 秒かかる。
    with EmuSession("1", after_ready=True) as emu:
        ready_wall, ready_t = emu.wait_ready()
    assert ready_t > 2.0, f"boot calibration finished at virtual t={ready_t}s?"
    assert ready_wall < ready_t / 3.0, (
        f"with SILS_EMU_REALTIME_AFTER_READY the boot took {ready_wall:.2f}s of wall clock "
        f"for {ready_t:.2f}s of virtual time")


def test_without_fast_boot_the_boot_is_paced_from_time_zero():
    # The default (variable unset) is unchanged: pacing starts at virtual t=0.
    # 既定（変数未設定）は不変: ペーシングは仮想 t=0 から始まる。
    with EmuSession("1", after_ready=False) as emu:
        ready_wall, ready_t = emu.wait_ready()
    assert ready_wall > 0.85 * ready_t, (
        f"without fast boot the boot should run in real time: virtual {ready_t:.2f}s "
        f"arrived after {ready_wall:.2f}s of wall clock")


# A scenario that carries the vehicle in the hand for 60 s: the boot calibration's
# stillness check keeps failing, so the emulator NEVER reaches READY in the window
# the fast-boot fallback covers.
# 機体を手に持って 60 秒運び続けるシナリオ: 起動校正の静止判定が失敗し続けるので、
# 早送り起動の代替動作が扱う時間内にエミュレータは READY に達しない。
HELD_FOREVER_SCN = """\
#  <t>  ch     <thr> <roll> <pitch> <yaw> <arm> <hold_ms> <rate_hz>
   0    rc     2048  2048   2048    2048  0     500       50
   +    handle 0.60  1.0    0.0     1500  60000 1500
   +    rc     2048  2048   2048    2048  0     60000     50
"""
FAST_BOOT_CAP_S = 30.0    # kFastBootMaxVirtualUs in emu_realtime.cpp


def test_fast_boot_falls_back_to_pacing_when_ready_never_comes(tmp_path):
    scenario = tmp_path / "held_forever.scn"
    scenario.write_text(HELD_FOREVER_SCN, encoding="utf-8")
    with EmuSession(SPEED_FAST, duration_us=int(37e6), scenario=scenario) as emu:
        emu.wait_virtual(FAST_BOOT_CAP_S + 6.0)
        samples = emu.truth()
        assert "READY" not in emu.stdout_text(), "the held vehicle must not report READY"

    def wall_at(t_virtual):
        return next(s["wall"] for s in samples if s["t"] >= t_virtual)

    # Before the cap: unpaced (the whole first 29 virtual s cost far less than 29/8 s).
    # 上限より前: 無ペース（最初の仮想 29 秒が 29/8 秒よりずっと短い）。
    unpaced_wall = wall_at(29.0) - wall_at(1.0)
    assert unpaced_wall < 28.0 / float(SPEED_FAST) / 2.0, (
        f"virtual 1..29 s took {unpaced_wall:.2f}s of wall clock — not unpaced")
    # After the cap: paced at the requested factor.
    # 上限より後: 指定した倍率でペーシング。
    paced_virtual = 5.0
    paced_wall = wall_at(FAST_BOOT_CAP_S + paced_virtual) - wall_at(FAST_BOOT_CAP_S + 1.0)
    expected = (paced_virtual - 1.0) / float(SPEED_FAST)
    assert 0.6 * expected < paced_wall < 1.5 * expected, (
        f"after the {FAST_BOOT_CAP_S:.0f} s cap virtual {paced_virtual - 1.0:.0f} s took "
        f"{paced_wall:.2f}s of wall clock, expected ~{expected:.2f}s")


def test_pacing_starts_at_ready_and_holds_the_speed_factor():
    with EmuSession(SPEED_FAST) as emu:
        _, ready_t = emu.wait_ready()
        emu.wait_virtual(ready_t + 12.0)
        samples = [s for s in emu.truth() if s["t"] >= ready_t + 1.0]   # skip the switch-over
    span_virtual = samples[-1]["t"] - samples[0]["t"]
    span_wall = samples[-1]["wall"] - samples[0]["wall"]
    factor = span_virtual / span_wall
    assert span_virtual > 8.0
    assert 0.75 * float(SPEED_FAST) < factor < 1.25 * float(SPEED_FAST), (
        f"measured speed {factor:.2f}x (virtual {span_virtual:.2f}s in {span_wall:.2f}s "
        f"of wall clock), asked for {SPEED_FAST}x")


# =============================================================================
# The default path: none of the new output appears.
# 既定経路: 新しい出力は一切出ない。
# =============================================================================

def test_default_path_prints_none_of_the_new_lines():
    _require_built()
    env = {k: v for k, v in os.environ.items() if k not in _CONTROLLED_ENV}
    result = subprocess.run(
        [str(EMU_VEHICLE), str(MODEL), "25000000", str(ACRO_SCN)],   # boots, calibrates, flies
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, encoding="utf-8", errors="replace", env=env, timeout=60,
    )
    assert result.returncode == 0, result.stderr[-500:]
    for prefix in ("STATE ", "TRUTH ", "READY ", "[emu] realtime pacing", "[rc_stdin]"):
        assert prefix not in result.stdout, f"{prefix!r} appeared without any env var set"
