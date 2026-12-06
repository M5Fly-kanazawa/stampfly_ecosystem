"""
test_udp_capture_resilience.py - a stopped capture must not lose what it received.
途中で止められた取得が、受け取った分を失わないことの試験。

2026-11-22: a `sf log wifi -d 120` process was killed at 100.8 s and the bundle, converted only at the end,
was never written (about 295,000 samples lost). Now every datagram is appended to `<output>.partial` as it
arrives. Here a fake vehicle on 127.0.0.1 streams recorded-style packets to a REAL capture process
(`python udp_capture.py`) that is then (a) left to finish, (b) sent SIGINT, (c) SIGTERM, (d) SIGKILLed
and recovered with recover_raw_file(). Each bundle is compared, stream by stream, with the bundle made by
feeding the datagrams the capture actually received (the ones in the raw file) through the same parser in
this process.
2026-11-22: `sf log wifi -d 120` のプロセスが 100.8 秒で止められ、最後にだけ変換していた一式は書かれなかった
（約 29.5 万標本を失った）。今は全データグラムが届いた順に `<出力名>.partial` へ追記される。ここでは
127.0.0.1 の疑似機体が実際の取得プロセス（`python udp_capture.py`）へパケットを流し、(a) 完走、(b) SIGINT、
(c) SIGTERM、(d) SIGKILL → recover_raw_file() による復元、を行う。各一式を、実際に受け取ったデータグラム
（生ファイルにあるもの）を同じパーサへ通して作った一式とストリームごとに比べる。

Run: python -m pytest -q tools/log_analyzer/test_udp_capture_resilience.py
"""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path

import pandas as pd
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import udp_capture  # noqa: E402
from test_udp_capture_duty400 import build_unified, _duty400_entry, _ctrl_output400_entry, N  # noqa: E402
from test_udp_capture_text_log import build_status_v4, build_text_packet, golden_status_v4_values  # noqa: E402
from test_udp_capture_bundle import _baro_packet  # noqa: E402

import sflog  # noqa: E402
from sflog import rawcapture  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
SCRIPT = Path(__file__).resolve().parent / "udp_capture.py"
PACKETS = 400
PACKETS_PER_SECOND = 100
POSIX_ONLY = pytest.mark.skipif(sys.platform == "win32", reason="POSIX signal semantics")


def make_packets(count=PACKETS):
    """Unified packets (400 Hz-style streams) mixed with baro, status v4 and text-log packets."""
    packets = []
    text_sequence = 0
    for i in range(count):
        duties = [(0.2 + 0.001 * i, 0.3, 0.4, 0.5)] * N
        pkt, _ = build_unified(
            i + 1, base_ts_us=1_000_000 + i * N * 2500,
            entries=_duty400_entry(duties) + _ctrl_output400_entry([(0.3, 0.0, 0.0, 0.0)] * N), entry_count=2)
        packets.append(pkt)
        if i % 10 == 0:
            packets.append(_baro_packet(i // 10 + 1, 1_000_500 + i * 20000, 10.0 + i * 0.01, 1013.25))
        if i % 25 == 0:
            values = dict(golden_status_v4_values(), sequence=i // 25 + 1, uptime_ms=1000 * (i // 25 + 1))
            packets.append(build_status_v4(values))
            packets.append(build_text_packet(text_sequence, [(1000 * i, 0, 0, f"I ({i}) T: line {i}\n")]))
            text_sequence += 1
    return packets


class FakeVehicle:
    """Waits for the START command, then streams `packets` at PACKETS_PER_SECOND; `sent` counts them."""

    def __init__(self, packets):
        self.packets = packets
        self.sent = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(30.0)
        self.port = self.sock.getsockname()[1]
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            while True:
                data, client = self.sock.recvfrom(16)
                if data[0] == udp_capture.CMD_START_LOG:
                    break
            for packet in self.packets:
                self.sock.sendto(packet, client)
                self.sent += 1
                time.sleep(1.0 / PACKETS_PER_SECOND)
        except (socket.timeout, OSError):
            pass

    def wait_until_sent(self, count, timeout_s=30.0):
        deadline = time.time() + timeout_s
        while self.sent < count:
            assert time.time() < deadline, "the capture never started"
            time.sleep(0.01)

    def close(self):
        self.thread.join(timeout=10)
        self.sock.close()


def start_capture(vehicle, output, duration, *extra):
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(REPO / "lib"), os.environ.get("PYTHONPATH", "")]))
    return subprocess.Popen(
        [sys.executable, str(SCRIPT), "-i", "127.0.0.1", "-p", str(vehicle.port), "-d", str(duration),
         "-o", str(output), *extra],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env, cwd=str(output.parent))


def datagrams_in(raw_path):
    reader = rawcapture.RawReader(raw_path)
    return [d for _t, d in reader], reader


def baseline_bundle(datagrams, path):
    capture = udp_capture.UDPTelemetryCapture("127.0.0.1")
    for datagram in datagrams:
        capture.feed_datagram(datagram)
    capture.start_time, capture.end_time = 0.0, 1.0
    capture.save_bundle(str(path), tool_name="baseline")
    return sflog.load(path)


def assert_same_streams(bundle_path, datagrams, tmp_path):
    """Every stream of `bundle_path` equals the one made from `datagrams` by the same parser."""
    got = sflog.load(bundle_path)
    want = baseline_bundle(datagrams, tmp_path / "baseline.sflog.zip")
    assert set(got.streams) == set(want.streams)
    for name in want.streams:
        pd.testing.assert_frame_equal(got.streams[name], want.streams[name], obj=name)
    assert sflog.is_ok(sflog.check_bundle(bundle_path))
    return got


def test_a_normal_finish_saves_the_bundle_and_deletes_the_raw_file(tmp_path):
    packets = make_packets(150)
    vehicle = FakeVehicle(packets)
    output = tmp_path / "a.sflog.zip"
    process = start_capture(vehicle, output, 3.0, "--keep-raw")
    stdout, stderr = process.communicate(timeout=60)
    vehicle.close()
    assert process.returncode == 0, stdout + stderr
    raw_kept = tmp_path / "a.sfraw"
    assert raw_kept.exists() and not (tmp_path / "a.sflog.zip.partial").exists()
    datagrams, reader = datagrams_in(raw_kept)
    assert datagrams == packets                       # 0 lost / 失った分 0
    bundle = assert_same_streams(output, datagrams, tmp_path)
    assert bundle.meta["capture"]["completion"] == "complete"
    assert bundle.meta["capture"]["end_reason"] == "duration_elapsed"


def test_the_raw_file_is_deleted_without_keep_raw(tmp_path):
    vehicle = FakeVehicle(make_packets(60))
    output = tmp_path / "b.sflog.zip"
    process = start_capture(vehicle, output, 1.5)
    process.communicate(timeout=60)
    vehicle.close()
    assert process.returncode == 0
    assert output.exists() and list(tmp_path.glob("*.partial")) == [] and list(tmp_path.glob("*.sfraw")) == []


@POSIX_ONLY
@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_a_stop_signal_saves_everything_received_so_far(tmp_path, signum):
    vehicle = FakeVehicle(make_packets())
    output = tmp_path / "s.sflog.zip"
    process = start_capture(vehicle, output, 60.0, "--keep-raw")
    vehicle.wait_until_sent(200)
    sent_at_signal = vehicle.sent
    process.send_signal(signum)
    stdout, stderr = process.communicate(timeout=60)
    vehicle.close()
    assert process.returncode == 128 + signum, stdout + stderr
    datagrams, _reader = datagrams_in(tmp_path / "s.sfraw")
    lost = sent_at_signal - len(datagrams)
    print(f"{signum.name}: sent before the signal {sent_at_signal}, in the raw file {len(datagrams)}, lost {lost}")
    assert lost <= 0                                  # everything sent before the signal was kept
    assert datagrams == vehicle.packets[:len(datagrams)]
    bundle = assert_same_streams(output, datagrams, tmp_path)
    capture = bundle.meta["capture"]
    assert capture["completion"] == "interrupted" and capture["end_reason"] == signum.name
    assert 0 < capture["actual_duration_s"] < capture["requested_duration_s"]
    assert not list(tmp_path.glob("*.partial"))


@POSIX_ONLY
def test_sigkill_leaves_the_raw_file_and_recover_rebuilds_the_bundle(tmp_path):
    vehicle = FakeVehicle(make_packets())
    output = tmp_path / "k.sflog.zip"
    process = start_capture(vehicle, output, 60.0)
    vehicle.wait_until_sent(200)
    sent_at_kill = vehicle.sent
    process.kill()
    process.communicate(timeout=60)
    vehicle.close()
    partial = tmp_path / "k.sflog.zip.partial"
    assert process.returncode == -signal.SIGKILL
    assert partial.exists() and not output.exists()

    # A new capture to the same output refuses to start over the leftover and says how to recover.
    messages = []
    status = udp_capture.run_capture_session("127.0.0.1", 9, 0.1, output, emit=lambda level, text: messages.append(text))
    assert status == 1 and any("sf log recover" in m for m in messages)
    assert partial.exists()

    datagrams, reader = datagrams_in(partial)
    lost = sent_at_kill - len(datagrams)
    print(f"SIGKILL: sent before the kill {sent_at_kill}, in the raw file {len(datagrams)}, lost {lost}")
    assert lost <= 3                                  # at most the datagrams in flight / 飛行中の数個まで
    assert udp_capture.recover_raw_file(partial, output, emit=lambda *_: None) == 0
    bundle = assert_same_streams(output, datagrams, tmp_path)
    capture = bundle.meta["capture"]
    assert capture["completion"] == "recovered" and capture["last_packet_truncated"] is False
    assert capture["recovered_from"] == partial.name and capture["requested_duration_s"] == 60.0
    assert not partial.exists() and (tmp_path / "k.sfraw").exists()


def test_recover_drops_a_half_written_last_packet_and_says_so(tmp_path):
    packets = make_packets(80)
    partial = tmp_path / "t.sflog.zip.partial"
    writer = rawcapture.RawWriter(partial, {"vehicle_ip": "127.0.0.1", "port": 8890,
                                            "start_unix_s": 1000.0, "requested_duration_s": 30.0})
    for i, packet in enumerate(packets):
        writer.write(1000.0 + i * 0.01, packet)
    writer.close()
    partial.write_bytes(partial.read_bytes()[:-7])   # power loss inside the last record
    output = tmp_path / "t.sflog.zip"
    assert udp_capture.recover_raw_file(partial, output, emit=lambda *_: None) == 0
    bundle = assert_same_streams(output, packets[:-1], tmp_path)
    assert bundle.meta["capture"]["last_packet_truncated"] is True
    assert bundle.meta["capture"]["truncated_bytes"] > 0
    assert bundle.meta["capture"]["actual_duration_s"] == pytest.approx((len(packets) - 2) * 0.01)


def test_recover_never_overwrites_and_picks_a_new_name(tmp_path):
    partial = tmp_path / "o.sflog.zip.partial"
    writer = rawcapture.RawWriter(partial, {"vehicle_ip": "127.0.0.1", "port": 8890, "start_unix_s": 1.0})
    for i, packet in enumerate(make_packets(20)):
        writer.write(1.0 + i * 0.01, packet)
    writer.close()
    (tmp_path / "o.sflog.zip").write_bytes(b"precious")
    assert udp_capture.default_recover_output(partial) == tmp_path / "o_recovered.sflog.zip"
    assert udp_capture.recover_raw_file(partial, tmp_path / "o.sflog.zip", emit=lambda *_: None) == 1
    assert (tmp_path / "o.sflog.zip").read_bytes() == b"precious"


def test_a_parser_exception_does_not_end_the_capture():
    capture = udp_capture.UDPTelemetryCapture()
    good = make_packets(3)
    bad = [p for p in good if p[0] == udp_capture.PKT_UNIFIED][1]

    def fail_on_bad(data, real=capture._process_datagram):
        if data is bad:
            raise RuntimeError("boom")
        real(data)

    capture._process_datagram = fail_on_bad
    for datagram in good:
        capture.feed_datagram(datagram)
    assert capture.processing_errors == 1 and "boom" in capture._first_processing_error
    assert capture.sample_count[udp_capture.PKT_IMU_ESKF] == 2 * N


def test_an_unwritable_output_folder_fails_before_the_capture_starts(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    messages = []
    status = udp_capture.run_capture_session("127.0.0.1", 9, 0.1, blocker / "x.sflog.zip",
                                             emit=lambda level, text: messages.append((level, text)))
    assert status == 1 and messages[0][0] == "error"


def test_no_save_writes_no_file(tmp_path):
    vehicle = FakeVehicle(make_packets(30))
    cwd = os.getcwd()
    os.chdir(tmp_path)
    try:
        status = udp_capture.run_capture_session("127.0.0.1", vehicle.port, 1.0, None, emit=lambda *_: None)
    finally:
        os.chdir(cwd)
    vehicle.close()
    assert status == 0 and list(tmp_path.iterdir()) == []


def test_firmware_version_is_read_from_the_cli_and_failure_is_none():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]

    def serve():
        connection, _ = server.accept()
        connection.sendall(b"StampFly vehicle TCP CLI - type 'help' for commands\r\nstampfly> ")
        assert connection.recv(64).startswith(b"version")
        connection.sendall(b"StampFly vehicle firmware\nbuild : Nov 22 2026 12:34:56\nstampfly> ")
        connection.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    firmware = udp_capture.query_firmware_version("127.0.0.1", port, timeout_s=3.0)
    thread.join(timeout=3)
    server.close()
    assert firmware["build_date"] == "Nov 22 2026 12:34:56" and firmware["version"] is None
    assert udp_capture.query_firmware_version("127.0.0.1", port, timeout_s=0.5) is None   # nothing listens
