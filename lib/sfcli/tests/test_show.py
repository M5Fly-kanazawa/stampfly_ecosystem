#!/usr/bin/env python3
"""
test_show.py - tests for `sf show` (commands/show.py) and the show file reader (utils/show_file.py)
`sf show`（commands/show.py）と演技ファイルの読み込み（utils/show_file.py）の試験

The expected positions are the test vectors of the show file format, the same as in
firmware/vehicle/tests/test_show_flight.cpp.
位置の期待値は演技ファイル形式の試験データで、test_show_flight.cpp と同じ。
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from sfcli.cli import main
from sfcli.utils import show_file, vehicle_api
from test_flight_api import HOST, FakeVehicle

CIRCLE = Path(__file__).resolve().parents[3] / "firmware" / "vehicle" / "tests" / "shows" / "circle.sfshow"


def upload_lines(data: bytes) -> list[str]:
    return [f"show data {offset} {data[offset:offset + 20].hex()}" for offset in range(0, len(data), 20)]


@pytest.fixture
def vehicle(monkeypatch):
    data = CIRCLE.read_bytes()
    crc = show_file.load(CIRCLE).crc32
    stored = f"ok show:12345678;role:1/3;crc:{crc:08x};start:5000;end:13000;"
    fake = FakeVehicle({
        f"show begin {len(data)}": "ok", **{line: "ok" for line in upload_lines(data)}, "show commit": stored,
        "show?": stored, "show start": "ok",
        "show result?": "ok state:idle;result:completed;time:13000;rms:0.070;max:0.155;"})
    monkeypatch.setattr(vehicle_api, "API_PORT", fake.port)
    yield fake
    fake._running = False


def test_reader_matches_the_vectors_of_the_format():
    show = show_file.load(CIRCLE)
    positions = show.position_at([0, 6123, 9000, 11250, 20000])
    expected = [[0.3, 0, 0.5], [0.299652, 0.018149, 0.5], [-0.3, 0, 0.5], [0.288066, -0.084336, 0.5], [0.3, 0, 0.5]]
    assert np.allclose(positions, expected, atol=2e-6)


def test_reader_refuses_damage():
    data = bytearray(CIRCLE.read_bytes())
    with pytest.raises(show_file.ShowFileError, match="length"):
        show_file.Show.parse(bytes(data[:-1]))
    data[50] ^= 1
    with pytest.raises(show_file.ShowFileError, match="crc"):
        show_file.Show.parse(bytes(data))


def test_circle_keeps_its_radius_and_speed(tmp_path):
    assert main(["show", "circle", str(tmp_path / "c.sfshow"), "--radius", "0.8", "--speed", "0.4"]) == 0
    show = show_file.load(tmp_path / "c.sfshow")
    position = show.position_at(np.arange(show.track_start_ms, show.track_end_ms, 10.0))[:, :2]
    assert np.allclose(np.hypot(*position.T), 0.8, atol=0.002)
    speed = np.hypot(*np.diff(position, axis=0).T) / 0.01
    assert 0.4 <= speed.max() < 0.42
    assert not show.velocity[[0, -1]].any() and not show.acceleration[[0, -1]].any()


def test_circle_too_short_for_the_speed(tmp_path):
    assert main(["show", "circle", str(tmp_path / "c.sfshow"), "--radius", "0.1", "--laps", "1"]) == 1


def test_upload_sends_every_line_in_order(vehicle):
    data = CIRCLE.read_bytes()
    assert main(["show", "upload", str(CIRCLE), "--ip", HOST]) == 0
    sent = [line for line in vehicle.received if line != "command"]
    assert sent == [f"show begin {len(data)}", *upload_lines(data), "show commit"]
    assert max(len(line) for line in sent) <= 63   # kInjectLen - 1 in api_task.cpp


def test_upload_stops_at_a_refusal(vehicle):
    vehicle.replies[f"show begin {CIRCLE.stat().st_size}"] = "error disarm first"
    assert main(["show", "upload", str(CIRCLE), "--ip", HOST]) == 1
    assert not any(line.startswith("show data") for line in vehicle.received)


def test_upload_refuses_what_the_vehicle_stored_wrongly(vehicle):
    vehicle.replies["show commit"] = "ok show:12345678;role:1/3;crc:00000000;start:5000;end:13000;"
    assert main(["show", "upload", str(CIRCLE), "--ip", HOST]) == 1


def test_start_and_status(vehicle, capsys):
    assert main(["show", "start", "--ip", HOST]) == 0
    assert main(["show", "status", "--ip", HOST]) == 0
    assert "rms 0.070 m, max 0.155 m" in capsys.readouterr().out
    assert vehicle.received.count("show start") == 1


def test_start_without_a_file_does_not_take_off(vehicle):
    vehicle.replies["show?"] = "error show file: no show file"
    assert main(["show", "start", "--ip", HOST]) == 1
    assert "show start" not in vehicle.received
