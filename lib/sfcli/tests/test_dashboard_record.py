"""
Recording of real flights in sf dashboard
sf dashboard の、実機の飛行の記録の試験

A thread plays the vehicle on port 8890 of this PC, in the real wire format. The
waiting times are shortened.
この PC の 8890 番で、スレッドが本物の電文の形で機体の役をする。待ち時間は短くしてある。
"""

import json
import math
import socket
import struct
import sys
import threading
import time

import pytest

pytest.importorskip("numpy")
pytest.importorskip("pandas")

from sfcli.dashboard import engine as engine_module
from sfcli.dashboard import experiment as xp
from sfcli.dashboard import record, vehicle
from sfcli.utils.paths import paths

udp = vehicle._udp_capture()
sys.path[:0] = [str(paths.root() / "tools/log_analyzer"), str(paths.root() / "tools/log_analyzer/tests")]
try:
    import test_udp_capture_duty400 as wire     # builds packets in the real format / 本物の形の電文を作る
finally:
    del sys.path[:2]

GROUND, FLYING = 1, 5
SEEN = []          # the engine of each test, to say what it was doing / 各試験のエンジン。何をしていたかを出すため


class Vehicle(threading.Thread):
    """Flies while `up` is set, says nothing while `silent` is set
    `up` の間は飛び、`silent` の間は黙る"""

    def __init__(self):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("127.0.0.1", 8890))
        except OSError:
            pytest.skip("port 8890 is in use")
        self.sock.settimeout(0.002)
        self.up, self.silent, self.end, self.skip = False, False, False, 0
        self.ground, self.clock, self.hold = GROUND, 0, None
        self.starts = 0
        self.wire, self.u = wire, udp

    def run(self):
        who, seq, self.n, due = None, 0, 0, time.monotonic()
        while not self.end:
            try:
                data, sender = self.sock.recvfrom(64)
                if data[0] == self.u.CMD_START_LOG:
                    who, seq = sender, 0
                    self.starts += 1
                elif data[0] == self.u.CMD_STOP_LOG:
                    who = None
            except OSError:
                pass
            if time.monotonic() < due:
                continue
            due, self.n = time.monotonic() + 0.02, self.n + 1
            if who is None or self.silent:
                continue
            seq += 1
            if self.skip:
                self.skip -= 1
                continue
            state = FLYING if self.up else self.ground
            height = 0.5 if self.up else 0.0
            old, self.wire._posvel_bytes = self.wire._posvel_bytes, lambda ts: struct.pack("<I6f", ts, 0, 0, -height, 0, 0, 0)
            phase = bytes([self.u.PKT_FLIGHT_PHASE400, 40]) + struct.pack(self.u.FMT_FLIGHT_PHASE400, state, 0, 0, 0) * 8
            packet, _ = self.wire.build_unified(seq, base_ts_us=(self.clock + self.n * 20000) % 2 ** 32, entries=phase, entry_count=1)
            self.wire._posvel_bytes = old
            if self.hold == "next":         # this one comes after the following one / 次のものより後に届く
                self.hold = packet
                continue
            self.sock.sendto(packet, who)
            if self.hold:
                self.sock.sendto(self.hold, who)
                self.hold = None
            if seq % 5 == 1:
                body = struct.pack("<BHB", 0x4F, 0, 1) + struct.pack("<IfBBBB", self.n * 20, 3.9, state, 255, 0, 1) + struct.pack("<9f", *[1.0] * 9) + struct.pack("<f", 200.0)
                x = 0
                for b in body:
                    x ^= b
                self.sock.sendto(body + bytes([x]), who)


@pytest.fixture
def air(tmp_path, monkeypatch):
    monkeypatch.setattr(record, "BEFORE_S", 0.3)
    monkeypatch.setattr(record, "AFTER_S", 0.3)
    monkeypatch.setattr(record, "SILENCE_S", 0.6)
    v = Vehicle()
    v.engine = engine_module.Engine(paths.root(), tmp_path)
    SEEN.append(v.engine)
    v.start()
    yield v
    v.engine.cancel(at_once=True)
    _until(lambda: not v.engine.job)
    v.end = True
    v.join(2)
    v.sock.close()


def _until(what, seconds=15):
    end = time.monotonic() + seconds
    while not what() and time.monotonic() < end:
        time.sleep(0.01)
    assert what(), SEEN and (SEEN[-1].message, SEEN[-1].recording, SEEN[-1].job)


def _state(air):
    return (air.engine.recording or {}).get("state")


def _fly(air, seconds=0.8):
    before = len(air.engine.history)
    _until(lambda: _state(air) == "waiting")
    time.sleep(0.7)
    air.up = True
    time.sleep(seconds)
    air.up = False
    _until(lambda: len(air.engine.history) == before + 1)
    return air.engine.run_result(air.engine.history[-1]["id"])


def _value(r, key):
    return next(c["value"] for c in r["checks"] if c["key"] == key)


def test_every_flight_becomes_one_recording(air):
    assert air.engine.start_record("127.0.0.1", 0, " battery A ")
    for n in (1, 2):
        r = _fly(air)
        assert r["real"] and r["flew"] and not r["cut"] and not r["doubtful"] and not r["in_air_at_start"] and r["memo"] == "battery A"
        assert 0.6 < _value(r, "f_time") < 1.1 and math.isclose(_value(r, "f_height"), 0.5, abs_tol=1e-3) and math.isclose(_value(r, "f_battery"), 3.9, abs_tol=0.01)
        t = r["curves"]["height"]["used"]["t"]
        assert 0.25 < r["starts"][0] - t[0] < 1.2, "a little before the takeoff, not the whole wait / 離陸の少し前から。待ち時間の全部ではない"
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    assert len(air.engine.history) == 2 and "2" in air.engine.message["en"]
    left = sorted(p.name for p in air.engine.runs_dir.rglob("*") if p.is_file())
    assert len(left) == 4, left         # a bundle and a result each / 一式と結果が 1 つずつ


def test_waiting_without_a_flight_leaves_nothing(air):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    assert not air.engine.history and not list(air.engine.runs_dir.iterdir())


def test_stopping_in_the_air_keeps_what_was_flown(air):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    air.up = True
    time.sleep(0.6)
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    r = air.engine.run_result(air.engine.history[-1]["id"])
    assert r["flew"] and r["cut"]


def test_lost_data_ends_one_recording_and_the_next_follows(air):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    time.sleep(0.5)
    air.up = True
    time.sleep(0.5)
    air.silent = True
    _until(lambda: len(air.engine.history) == 1)
    assert air.engine.run_result(air.engine.history[0]["id"])["cut"]
    _until(lambda: _state(air) == "lost")
    air.silent = air.up = False
    assert not _fly(air)["cut"]


def test_a_lost_network_is_silence_and_the_next_flight_is_recorded(air, monkeypatch):
    """The vehicle is the access point: changing its battery takes the Wi-Fi away
    機体がアクセスポイントなので、電池を替えると Wi-Fi ごと消える"""
    real = udp.UDPTelemetryCapture.start

    class Socket:
        def __init__(self, sock):
            self.sock = sock

        def __getattr__(self, name):
            return getattr(self.sock, name)

        def recvfrom(self, n):
            if air.silent:
                raise ConnectionResetError("nobody there")
            return self.sock.recvfrom(n)

    def start(capture):
        if air.silent:
            raise OSError(101, "Network is unreachable")
        real(capture)
        capture.sock = Socket(capture.sock)
    monkeypatch.setattr(udp.UDPTelemetryCapture, "start", start)
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    time.sleep(0.5)
    air.up = True
    time.sleep(0.5)
    air.silent = True
    _until(lambda: len(air.engine.history) == 1)
    r = air.engine.run_result(air.engine.history[0]["id"])
    assert r["cut"] and r["flew"]
    time.sleep(1.5)
    assert air.engine.job == "record"
    air.silent = air.up = False
    assert not _fly(air)["cut"]
    air.silent = True               # switched off; End is pressed while calling / 電源を切り、呼び直しの間に終える
    _until(lambda: _state(air) == "lost")
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    assert "2" in air.engine.message["en"] and "saved" in air.engine.message["en"]


def test_motors_that_ran_are_kept_though_no_takeoff_was_seen(air, monkeypatch):
    monkeypatch.setattr(record, "ARMED_S", 0.4)
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    time.sleep(0.6)
    air.ground = 3
    time.sleep(0.2)             # only a moment: nothing to keep / 一瞬だけ。残すものはない
    air.ground = GROUND
    time.sleep(0.6)
    assert not air.engine.history and _state(air) == "waiting"
    air.ground = 3
    time.sleep(1)
    air.ground = GROUND
    _until(lambda: air.engine.history)
    r = air.engine.run_result(air.engine.history[0]["id"])
    assert not r["flew"] and not r["cut"] and _value(r, "f_length") > 1


def test_the_clock_of_the_vehicle_starts_again_in_a_flight(air):
    """After 71.6 minutes / 71.6 分で 0 に戻る"""
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    air.clock = 2 ** 32 - 4_000_000 - air.n * 20000
    air.engine.start_record("127.0.0.1", 0, "")
    r = _fly(air, seconds=4)
    t = r["curves"]["height"]["used"]["t"]
    assert t[0] < 2 ** 32 * 1e-6 < t[-1] and t == sorted(t), (t[0], t[-1])
    assert 3.5 < _value(r, "f_time") < 4.5 and math.isclose(_value(r, "f_height"), 0.5, abs_tol=1e-3)


def test_a_packet_that_comes_late_is_not_lost(air):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    time.sleep(0.7)
    air.up = True
    time.sleep(0.3)
    air.hold = "next"
    time.sleep(0.3)
    air.up = False
    _until(lambda: air.engine.history)
    assert _value(air.engine.run_result(air.engine.history[0]["id"]), "f_lost") == 0


def test_losses_while_waiting_are_not_those_of_the_flight(air):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    _until(lambda: air.engine.recording.get("trace"))        # drawn on the page while it waits / 待つ間、画面に描く
    air.skip = 10
    time.sleep(1.2)
    assert _value(_fly(air), "f_lost") == 0


def test_a_fixed_length(air):
    air.engine.start_record("127.0.0.1", 1, "")
    _until(lambda: not air.engine.job)
    r = air.engine.run_result(air.engine.history[-1]["id"])
    assert not r["flew"] and 0.7 < _value(r, "f_length") < 1.3 and len(air.engine.history) == 1
    for bad in (-1, 0.5, 601, float("nan")):
        with pytest.raises(xp.ExperimentError):
            air.engine.start_record("127.0.0.1", bad, "")


def test_a_flight_that_cannot_be_read_back_stays_in_the_list(air, monkeypatch):
    def broken(bundle):
        raise ValueError("surprise")
    monkeypatch.setattr(record, "describe", broken)
    air.engine.start_record("127.0.0.1", 0, "")
    r = _fly(air)
    assert r["doubtful"] and (air.engine.runs_dir / air.engine.history[0]["id"] / r["log"]).exists()
    assert _fly(air) and air.engine.job == "record"


def test_no_vehicle_is_said_at_once(air):
    air.silent = True
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: not air.engine.job, 5)
    assert air.engine.link["why"] == "silent" and not air.engine.history and "No data" in air.engine.message["en"]


def test_a_recording_cut_off_by_a_crash_is_recovered(air, tmp_path):
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    air.up = True
    time.sleep(0.6)
    raw = next(tmp_path.glob("*_real/*.partial"))
    data = raw.read_bytes()
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    other = tmp_path / "other"
    folder = other / raw.parent.name
    folder.mkdir(parents=True)
    copy = folder / raw.name
    copy.write_bytes(data[:-5])
    again = engine_module.Engine(paths.root(), other)
    assert not again.recover_recordings()                   # may still be growing / まだ育っているかもしれない
    import os
    os.utime(copy, (time.time() - 60,) * 2)
    assert again.recover_recordings()
    _until(lambda: not again.job)
    r = again.run_result(again.history[0]["id"])
    assert r["cut"] and r["flew"] and not r["doubtful"] and sorted(p.suffix for p in folder.iterdir()) == [".json", ".zip"]

    # Cut off after the bundle was written: the values are made / 一式を書いた後に終わった: 値を作る
    (folder / "result.json").unlink()
    zipped = next(folder.glob("*.zip"))
    third = engine_module.Engine(paths.root(), other)
    assert not third.recover_recordings()
    os.utime(zipped, (time.time() - 90,) * 2)
    assert third.recover_recordings()
    _until(lambda: not third.job)
    assert third.run_result(third.history[0]["id"])["flew"]


def test_a_recovered_flight_that_fails_the_check_is_listed(air, tmp_path, monkeypatch):
    real = udp._finish_bundle
    monkeypatch.setattr(udp, "_finish_bundle", lambda *a, **k: real(*a, **k) and False)
    air.engine.start_record("127.0.0.1", 0, "")
    _until(lambda: _state(air) == "waiting")
    air.up = True
    time.sleep(0.5)
    data = next(tmp_path.glob("*_real/*.partial")).read_bytes()
    air.engine.cancel()
    _until(lambda: not air.engine.job)
    assert air.engine.run_result(air.engine.history[0]["id"])["doubtful"]
    import os
    folder = tmp_path / "other" / "20270101_000000_real"
    folder.mkdir(parents=True)
    raw = folder / "20270101_000000_real.sflog.zip.partial"
    raw.write_bytes(data)
    os.utime(raw, (time.time() - 60,) * 2)
    again = engine_module.Engine(paths.root(), tmp_path / "other")
    assert again.recover_recordings()
    _until(lambda: not again.job)
    assert again.run_result(again.history[0]["id"])["doubtful"] and not raw.exists() and len(list(folder.iterdir())) == 3


def test_an_unreadable_working_file_is_tried_once(tmp_path):
    import os
    folder = tmp_path / "20270101_000000_real"
    folder.mkdir()
    raw = folder / "x.sflog.zip.partial"
    raw.write_bytes(b"nothing")
    os.utime(raw, (time.time() - 60,) * 2)
    e = engine_module.Engine(paths.root(), tmp_path)
    assert e.recover_recordings()
    _until(lambda: not e.job)
    assert not e.recover_recordings() and len(list(folder.iterdir())) == 1


def test_the_note_can_be_changed(air):
    air.engine.start_record("127.0.0.1", 1, "a")
    _until(lambda: not air.engine.job)
    run = air.engine.history[-1]["id"]
    air.engine.set_memo(run, "b" * 300)
    assert air.engine.history[-1]["memo"] == "b" * 200 == air.engine.run_result(run)["memo"]
    for bad in ("../x", ""):
        with pytest.raises(xp.ExperimentError):
            air.engine.set_memo(bad, "x")
        with pytest.raises(xp.ExperimentError):
            air.engine.folder_of(bad)


def test_a_real_flight_is_no_result_of_an_experiment(air):
    air.engine.start_record("127.0.0.1", 1, "")
    _until(lambda: not air.engine.job)
    for e in xp.load_all():
        assert air.engine.latest_result(e, "n1", air.engine.code["fingerprint"]) is None
    with pytest.raises(xp.ExperimentError):
        xp.validate({**xp.load_all()[0], "name": record.NAME})


def test_the_numbers_of_the_firmware():
    import re

    from sfcli.dashboard import judge
    text = (paths.firmware() / "vehicle/components/sf_hal_power/include/power_monitor.hpp").read_text(encoding="utf-8")
    assert float(re.search(r"LOW_BATTERY_THRESHOLD_V = ([\d.]+)f", text)[1]) == judge.LOW_BATTERY_V
    assert [vehicle.STATES[n] for n in judge.AIRBORNE] == ["TAKEOFF", "FLYING", "LANDING", "FLIP"]
