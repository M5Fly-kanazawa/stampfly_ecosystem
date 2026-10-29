"""
test_solo_tilt_run.py - the one-person tone sequence: reply classification, retry / abort /
landing / battery behaviour (with a scripted fake vehicle), presets within the firmware limits,
and the proof that this checkout's code is the one that runs.
1 人用トーン連続実行の試験: 応答の分類、再試行・中止・着陸・電池の挙動（台本どおりに答える
偽の機体）、プリセットがファームの範囲内であること、この checkout のコードが使われる証明。
"""

import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import solo_tilt_run as S  # noqa: E402  (also pins sys.path to this checkout / sys.path をこの checkout に固定)

from sfcli.commands.sysid import build_tilt_command  # noqa: E402


class FakeSpeaker:
    def __init__(self):
        self.said = []

    def say(self, text, wait=False):
        self.said.append(text)


class FakeVehicle:
    """
    Scripted replies. Each entry: a refusal text (returned at once as an error) or
    ("run", final) = the tone runs for run_s and then ends with final ("ok" or an error text).
    台本の応答。文字列は即座に返る拒否、("run", 終了) は run_s 走って終了する。
    """

    def __init__(self, script, run_s=0.12):
        self.script = list(script)
        self.run_s = run_s
        self.lines = []

    def __call__(self, line, timeout):
        self.lines.append(line)
        item = self.script.pop(0)
        if isinstance(item, tuple):
            time.sleep(self.run_s)
            item = item[1]
        if item == "ok":
            return "ok"
        raise RuntimeError(f"'{line}' -> error tilt: {item}")


def make_runner(tmp_path, tones, script, voltages=None, **kw):
    folder = S.RunFolder(tmp_path / "run")
    speaker = FakeSpeaker()
    vehicle = FakeVehicle(script)
    volts = iter(voltages) if voltages is not None else None
    last = [3.9]

    def voltage():
        if volts is not None:
            try:
                last[0] = next(volts)
            except StopIteration:
                pass
        return last[0]

    runner = S.SoloRunner(tones, folder, speaker, vehicle, voltage, sleep=lambda s: time.sleep(0.001),
                          gap_s=0.05, retry_interval_s=0.001, first_timeout_s=kw.pop("first_timeout_s", 5.0),
                          later_timeout_s=kw.pop("later_timeout_s", 5.0), accept_wait_s=0.03,
                          latest_voltage=lambda: last[0], **kw)
    return runner, folder, speaker, vehicle


def rows(folder):
    with open(folder.index_path, newline="") as fh:
        return list(csv.DictReader(fh))


T1, T2 = S.Tone(0.5, 2, 30), S.Tone(1.0, 2, 30)


def test_classify():
    c = S.classify
    assert c("ok") == S.OK
    assert c("'x' -> error tilt: not flying") == S.RETRY
    for reason in ("ALT_HOLD only", "rejected: not ALT_HOLD", "rejected: not airborne",
                   "rejected: sticks not neutral", "rejected: busy"):
        assert c(f"'x' -> error tilt: {reason}") == S.RETRY, reason
    assert c("'x' -> error tilt: stopped (stick moved)") == S.STICK
    assert c("'x' -> error tilt: stopped (not flying)") == S.LANDED
    assert c("'x' -> error tilt: stopped (flight phase changed)") == S.LANDED
    assert c("'x' -> error tilt: stopped (mode changed)") == S.OTHER_STOP
    assert c("'x' -> error tilt: stopped (link lost)") == S.OTHER_STOP
    assert c("'x' -> error tilt: out of range (amp<=6 deg, 0.03-3 Hz, 4-60 s)") == S.BAD_ARGS
    assert c("'x' -> error tilt: no response from controller") == S.NO_RESPONSE
    assert c("no reply to 'x' within 45s") == S.SILENT


def test_api_line_matches_the_cli_builder():
    for tone in (T1, S.Tone(0.25, 2, 40), S.Tone(0.1, 1, 50), S.Tone(2.0, 2, 30)):
        for pilot in (True, False):
            line, error = build_tilt_command(argparse.Namespace(
                axis="roll", waveform="sine", freq=f"{tone.freq_hz:g}", amp=tone.amp_deg, dur=tone.dur_s,
                allow_stick=pilot))
            assert error is None
            assert S.Tone(tone.freq_hz, tone.amp_deg, tone.dur_s, pilot=pilot).api_line() == line
            assert line.endswith(" pilot") == pilot


def test_presets_are_within_firmware_limits():
    assert S.PRESETS["hover"] == []
    assert [(t.freq_hz, t.amp_deg, t.dur_s) for t in S.PRESETS["b2"]] == [(0.25, 2, 20), (0.5, 2, 20), (1.0, 2, 15)]
    assert [(t.freq_hz, t.amp_deg, t.dur_s) for t in S.PRESETS["b3"]] == [(2.0, 2, 15), (0.5, 4, 15)]
    assert [(t.freq_hz, t.amp_deg, t.dur_s) for t in S.PRESETS["low"]] == [(0.1, 1, 50)]
    for tones in S.PRESETS.values():
        for tone in tones:
            assert S.validate_tone(tone) is None and tone.axis == "roll"
    assert S.validate_tone(S.Tone(0.5, 7, 30)) and S.validate_tone(S.Tone(0.02, 2, 30))
    assert S.validate_tone(S.Tone(0.5, 2, 3)) and S.validate_tone(S.Tone(0.5, 2, 61))


def test_code_comes_from_this_checkout():
    modules = S.resolved_modules()
    S.assert_pinned(modules)                 # raises SystemExit otherwise
    for name, path in modules.items():
        assert path.startswith(str(S.ROOT)), (name, path)
    assert str(S.ROOT) == str(Path(__file__).resolve().parents[2])


def test_silent_retries_then_run_and_announce_once(tmp_path):
    runner, folder, speaker, vehicle = make_runner(
        tmp_path, [T1], ["not flying", "ALT_HOLD only", "rejected: sticks not neutral", "rejected: busy",
                         ("run", "ok")])
    assert runner.run() == "completed"
    assert len(vehicle.lines) == 5
    assert vehicle.lines[-1] == "sysid tilt roll sine 2 0.5 30 pilot"
    r = rows(folder)
    assert len(r) == 1 and r[0]["result"] == "ok" and r[0]["accepted"] == "1"
    assert "refused x4" in r[0]["note"]
    assert speaker.said[0] == "0.5 ヘルツ、始めます。操縦して位置を保ってください"   # announced on first acceptance only
    assert speaker.said.count("0.5 ヘルツ、始めます。操縦して位置を保ってください") == 1
    assert speaker.said[-1] == "全て終了。着陸してください"


def test_two_tones_have_gap_prompt_and_pre_announcement(tmp_path):
    runner, folder, speaker, vehicle = make_runner(tmp_path, [T1, T2], [("run", "ok"), ("run", "ok")])
    assert runner.run() == "completed"
    assert [r["result"] for r in rows(folder)] == ["ok", "ok"]
    assert "終了" in speaker.said
    assert "1 ヘルツ、始めます。操縦して位置を保ってください" in speaker.said


def test_stick_moved_retries_same_tone_at_most_twice(tmp_path):
    runner, folder, speaker, _ = make_runner(
        tmp_path, [T1], [("run", "stopped (stick moved)"), ("run", "ok")])
    assert runner.run() == "completed"
    assert [(r["attempt"], r["result"], r["reason"]) for r in rows(folder)] == [
        ("1", "aborted", "stopped (stick moved)"), ("2", "ok", "")]
    assert "中止を確認。中央に戻したら手を離してください" in speaker.said

    runner, folder, speaker, vehicle = make_runner(
        tmp_path / "b", [T1], [("run", "stopped (stick moved)")] * 3)
    assert runner.run() == "aborted_repeatedly"
    assert len(vehicle.lines) == 3                    # 1 try + 2 retries
    assert [r["result"] for r in rows(folder)] == ["aborted"] * 3


def test_not_flying_after_start_ends_cleanly(tmp_path):
    runner, folder, speaker, _ = make_runner(tmp_path, [T1, T2], [("run", "ok"), "not flying"])
    assert runner.run() == "landed"
    assert "着陸を確認。終了します" in speaker.said
    last = rows(folder)[-1]
    assert last["result"] == "aborted" or last["result"] == "refused"
    assert last["reason"] == "not flying"


def test_landing_during_a_tone_ends_cleanly(tmp_path):
    runner, folder, speaker, _ = make_runner(tmp_path, [T1, T2], [("run", "stopped (not flying)")])
    assert runner.run() == "landed"
    assert rows(folder)[0]["result"] == "aborted"


def test_low_battery_in_the_gap_stops_before_the_next_tone(tmp_path):
    # get_voltage() is called only by the battery gate (the index uses latest_voltage)
    # get_voltage() は電池判定だけが呼ぶ（index は latest_voltage を使う）
    runner, folder, speaker, vehicle = make_runner(tmp_path, [T1, T2], [("run", "ok"), ("run", "ok")],
                                                   voltages=[3.54])
    assert runner.run() == "battery_low"
    assert "電池が低いので終了。着陸してください" in speaker.said
    assert len(vehicle.lines) == 1


def test_unreadable_battery_stops(tmp_path):
    runner, folder, speaker, vehicle = make_runner(tmp_path, [T1, T2], [("run", "ok")], voltages=[None])
    assert runner.run() == "battery_unreadable"
    assert len(vehicle.lines) == 1


def test_first_tone_times_out_when_never_airborne(tmp_path):
    runner, folder, speaker, _ = make_runner(tmp_path, [T1], ["not flying"] * 100000, first_timeout_s=0.05)
    assert runner.run() == "start_timeout"
    r = rows(folder)
    assert len(r) == 1 and r[0]["result"] == "refused" and r[0]["accepted"] == "0"


def test_bad_arguments_end_the_run(tmp_path):
    runner, folder, speaker, _ = make_runner(tmp_path, [T1], ["out of range (amp<=6 deg, 0.03-3 Hz, 4-60 s)"])
    assert runner.run().startswith("stopped_")
    assert "異常のため終了します。着陸してください" in speaker.said


def _attitude_lines(lines):
    return [l for l in lines if "sf log check" not in l and not l.startswith("      ")]


def test_verify_bundle_accepts_a_synthetic_flight_and_flags_a_mismatch(tmp_path):
    import math
    import solo_report
    solo_report.make_synthetic_bundle(str(tmp_path / "b"), 0.5 + 0j)
    lines = _attitude_lines(S.verify_bundle(tmp_path / "b", expect_tones=1, in_flight=True))
    assert not any(l.startswith("NG") for l in lines), lines
    lines = _attitude_lines(S.verify_bundle(tmp_path / "b", expect_tones=2, in_flight=True))
    assert any(l.startswith("NG") and "excite_active runs" in l for l in lines), lines
    # on the ground the setpoint columns may be zero: informational only / 地上では設定値が 0 でも情報扱い
    lines = _attitude_lines(S.verify_bundle(tmp_path / "b", expect_tones=0, in_flight=False))
    assert not any(l.startswith("NG") for l in lines), lines


def test_verify_bundle_reports_a_missing_stream(tmp_path):
    import solo_report
    folder = tmp_path / "b"
    solo_report.make_synthetic_bundle(str(folder), 0.5 + 0j)
    (folder / "attitude_loop.csv").unlink()
    lines = S.verify_bundle(folder, expect_tones=0, in_flight=False)
    assert any(l.startswith("NG") and "attitude_loop" in l for l in lines), lines


def _status_packet(seq, voltage, flight_state, vehicle_id=b"\xa1\xb2\xc3"):
    import struct
    body = struct.pack("<BHB", 0x4F, seq, 1) + struct.pack("<IfBBBB", seq * 100, voltage, flight_state, 0, 0, 0)
    body += struct.pack("<9f", *([0.0] * 9)) + struct.pack("<f", 100.0) + vehicle_id
    body += bytes([0])
    x = 0
    for b in body[:-1]:
        x ^= b
    return body[:-1] + bytes([x])


def test_bench_end_to_end_against_a_fake_udp_vehicle(tmp_path, monkeypatch):
    """
    --bench against a local fake vehicle that streams unified packets (with a 0x4E entry) and
    1 Hz-style status packets: logging starts, the bundle is saved, the 0x4E stream is verified.
    ローカルの偽の機体（0x4E 付き統合パケットとステータスを送る）に対する --bench の通し試験。
    """
    import socket
    import threading
    import udp_capture
    sys.path.insert(0, str(Path(S.ROOT) / "tools" / "log_analyzer"))
    from test_udp_capture_attitude_loop import _fields, _trace_entry
    import test_udp_capture_duty400 as duty
    from test_udp_capture_duty400 import build_unified
    import math as _m
    import struct as _st

    def varying_imu(ts):                                   # quaternion changes with time / 姿勢が時間で変わる
        a = ts * 1e-6 * 0.3
        return _st.pack(udp_capture.FMT_IMU_ESKF, ts, *([0.0] * 12), _m.cos(a), _m.sin(a), 0.0, 0.0,
                        *([0] * 6))

    monkeypatch.setattr(duty, "_imu_bytes", varying_imu)

    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 0))
    server.settimeout(0.01)
    port = server.getsockname()[1]
    stop = threading.Event()

    def vehicle():
        client = None
        n = 0
        nxt = time.time()
        while not stop.is_set():
            try:
                data, client = server.recvfrom(64)
            except socket.timeout:
                pass
            if client is None or time.time() < nxt:
                continue
            nxt += 0.02                                   # 50 packets/s like the real vehicle / 実機と同じ 50 パケット/秒
            fields = _fields()
            fields[2] = 100 + (n * 37) % 400              # tilt_roll varies / 傾きは変化する
            pkt, _ = build_unified(n, base_ts_us=1_000_000 + n * 20000,
                                   entries=_trace_entry(fields, 0), entry_count=1)
            server.sendto(pkt, client)
            n += 1
            if n % 50 == 0:
                server.sendto(_status_packet(n, 3.95, 0), client)

    thread = threading.Thread(target=vehicle, daemon=True)
    thread.start()
    monkeypatch.setattr(udp_capture, "UDP_LOG_PORT", port)
    monkeypatch.setattr(S, "BENCH_S", 3.0)
    out = tmp_path / "bench"
    try:
        code = S.main(["--bench", "--ip", "127.0.0.1", "--no-voice", "--out-dir", str(out)])
    finally:
        stop.set()
        thread.join(2)
    report = (out / "bench_report.txt").read_text()
    assert (out / "solo.sflog.zip").exists()
    assert "attitude_loop present" in report and "capture coverage" in report
    assert code == 0, report
    assert not any(l.startswith("NG") for l in report.splitlines()), report
    import json
    meta = json.loads((out / "run.json").read_text())
    assert meta["vehicle_id"] == "a1b2c3" and meta["bench"] is True
    assert all(v.startswith(str(S.ROOT)) for v in meta["modules"].values())


def test_low_preset_needs_an_explicit_flag(capsys):
    assert S.main(["--dry-run", "--preset", "low", "--no-voice"]) == 2
    assert S.main(["--dry-run", "--preset", "low", "--allow-low", "--no-voice"]) == 0


def test_late_refusal_is_still_a_refusal(tmp_path):
    # refusal arrives after accept_wait_s (0.03): must be retried, not treated as an accepted tone
    # accept_wait_s より遅れて届いた拒否も拒否として再試行する
    runner, folder, speaker, vehicle = make_runner(tmp_path, [T1], [("run", "rejected: busy"), ("run", "ok")])
    assert runner.run() == "completed"
    r = rows(folder)
    assert len(r) == 1 and r[0]["result"] == "ok"


def test_lost_command_datagram_is_retried(tmp_path):
    runner, folder, speaker, vehicle = make_runner(tmp_path, [T1], [])
    calls = []

    def flaky(line, timeout):
        calls.append(line)
        if len(calls) == 1:
            raise RuntimeError("no reply to 'command' within 3s (same WiFi? vehicle powered?)")
        time.sleep(0.12)
        return "ok"

    runner.send_tilt = flaky
    assert runner.run() == "completed"
    assert len(calls) == 2


def test_stall_recovery_with_a_fake_vehicle_that_goes_silent(tmp_path):
    """
    The vehicle stops streaming silently (heartbeat watchdog) and resumes on a new start command:
    the capture must re-send start and keep covering the time.
    機体が黙って配信を止め（ハートビート監視）、開始命令の再送で再開する場合の復帰を確かめる。
    """
    import socket
    import threading
    import udp_capture
    sys.path.insert(0, str(Path(S.ROOT) / "tools" / "log_analyzer"))
    from test_udp_capture_duty400 import build_unified

    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0))
    srv.settimeout(0.01)
    stop = threading.Event()
    state = {"starts": 0}

    def vehicle():
        client, n, nxt, t_on = None, 0, time.time(), 0.0
        while not stop.is_set():
            try:
                data, addr = srv.recvfrom(8)
                if data[0] == 0xF0:
                    client, t_on, nxt = addr, time.time(), time.time()
                    state["starts"] += 1
            except socket.timeout:
                pass
            if client and state["starts"] == 1 and time.time() - t_on > 0.6:
                client = None                        # goes silent after 0.6 s / 0.6 s で無言になる
            if client and time.time() >= nxt:
                pkt, _ = build_unified(n, base_ts_us=1_000_000 + n * 20000)
                srv.sendto(pkt, client)
                n += 1
                nxt += 0.02

    th = threading.Thread(target=vehicle, daemon=True)
    th.start()
    cap = udp_capture.UDPTelemetryCapture("127.0.0.1", srv.getsockname()[1])
    cap.restart_after_s = 0.4
    t = threading.Thread(target=lambda: cap.capture(2.5), daemon=True)
    t.start()
    t.join()
    stop.set()
    assert cap.restarts >= 1 and state["starts"] >= 2
    assert sum(cap.packet_count.values()) > 0.6 / 0.02 + 30      # kept receiving after the restart


def test_coverage_check(tmp_path):
    import json as _json
    import solo_report
    folder = tmp_path / "b"
    solo_report.make_synthetic_bundle(str(folder), 0.5 + 0j, dur=120.0)
    meta = {"streams": {"imu": {"rows": 3536, "nominal_rate_hz": 400}}, "capture": {"actual_duration_s": 32.3}}
    (folder / "meta.json").write_text(_json.dumps(meta))
    covered, wall = S.coverage(folder)
    assert abs(covered - 8.84) < 0.01 and wall == 32.3
    lines = S.verify_bundle(folder, expect_tones=0, in_flight=False)
    assert any(l.startswith("NG") and "capture coverage" in l and "8.8" in l and "32.3" in l for l in lines), lines
    meta["streams"]["imu"]["rows"] = 12000
    (folder / "meta.json").write_text(_json.dumps(meta))
    lines = S.verify_bundle(folder, expect_tones=0, in_flight=False)
    assert any(l.startswith("OK") and "capture coverage" in l for l in lines), lines


def test_ground_check_does_not_require_attitude_loop_contents(tmp_path):
    import solo_report
    folder = tmp_path / "b"
    solo_report.make_synthetic_bundle(str(folder), 0.5 + 0j)
    # zero the attitude_loop tilt column as on the real ground bench / 地上の実機のように 0 にする
    import csv as _csv
    p = folder / "attitude_loop.csv"
    rows_ = list(_csv.reader(open(p)))
    i = rows_[0].index("tilt_roll")
    for r in rows_[1:]:
        r[i] = "0"
    _csv.writer(open(p, "w", newline="")).writerows(rows_)
    lines = S.verify_bundle(folder, expect_tones=0, in_flight=False)
    assert not any(l.startswith("NG") and "tilt_roll" in l for l in lines), lines
    assert any("attitude stream (quaternion) varies" in l and l.startswith("OK") for l in lines), lines
    lines = S.verify_bundle(folder, expect_tones=0, in_flight=True)
    assert any(l.startswith("NG") and "tilt_roll" in l for l in lines), lines
