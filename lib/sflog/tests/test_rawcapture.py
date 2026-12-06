"""Tests for lib/sflog/rawcapture.py: the append-only raw packet file of a live capture.
lib/sflog/rawcapture.py のテスト: ライブ取得の生パケット追記ファイル。

Run: python -m pytest -q lib/sflog/tests/test_rawcapture.py
"""
import struct

import pytest

from sflog import rawcapture

HEADER = {"vehicle_ip": "192.168.10.1", "port": 8890, "requested_duration_s": 120.0, "note": "日本語"}


def _write(path, datagrams, header=HEADER):
    writer = rawcapture.RawWriter(path, header)
    for i, data in enumerate(datagrams):
        writer.write(1000.0 + i * 0.01, data)
    writer.close()
    return writer


def _read(path):
    reader = rawcapture.RawReader(path)
    return reader, list(reader)


def test_roundtrip_keeps_header_times_and_bytes(tmp_path):
    datagrams = [bytes([i]) * (1 + i * 7) for i in range(50)] + [b"", bytes(range(256)) * 4]
    path = tmp_path / "a.partial"
    writer = _write(path, datagrams)
    reader, records = _read(path)
    assert writer.records == len(datagrams) and not writer.failed
    assert reader.header["vehicle_ip"] == "192.168.10.1" and reader.header["note"] == "日本語"
    assert reader.header["format"] == "sfraw" and reader.header["version"] == rawcapture.FORMAT_VERSION
    assert [d for _t, d in records] == datagrams
    assert records[3][0] == pytest.approx(1000.03)
    assert not reader.truncated and reader.records == len(datagrams)
    assert reader.first_time_s == pytest.approx(1000.0)


def test_file_cut_at_any_byte_keeps_every_complete_record(tmp_path):
    """Cut the file at EVERY offset inside the last two records: the reader never raises, keeps all
    complete records, and says `truncated` exactly when a record was cut."""
    datagrams = [b"abc" * (i + 1) for i in range(5)]
    full = tmp_path / "full.partial"
    _write(full, datagrams)
    blob = full.read_bytes()
    record_ends = []
    offset = len(blob) - sum(rawcapture._RECORD_HEAD.size + len(d) for d in datagrams)
    for d in datagrams:
        offset += rawcapture._RECORD_HEAD.size + len(d)
        record_ends.append(offset)
    for cut in range(record_ends[2], len(blob) + 1):
        path = tmp_path / f"cut{cut}.partial"
        path.write_bytes(blob[:cut])
        reader, records = _read(path)
        complete = sum(1 for end in record_ends if end <= cut)
        assert [d for _t, d in records] == datagrams[:complete]
        assert reader.truncated == (cut not in record_ends)
        last_end = ([0] + [end for end in record_ends if end <= cut])[-1] or record_ends[1]
        assert reader.truncated_bytes == cut - last_end if reader.truncated else reader.truncated_bytes == 0


def test_damaged_record_length_stops_the_replay(tmp_path):
    path = tmp_path / "d.partial"
    _write(path, [b"one", b"two"])
    blob = bytearray(path.read_bytes())
    blob += struct.pack("<dH", 1.0, 60000) + b"x" * 10   # length beyond MAX_PAYLOAD_BYTES
    path.write_bytes(bytes(blob))
    reader, records = _read(path)
    assert [d for _t, d in records] == [b"one", b"two"] and reader.truncated


@pytest.mark.parametrize("content", [b"", b"NOTRAW00" + b"\0" * 20, rawcapture.MAGIC, rawcapture.MAGIC + b"\x10\0\0\0{"])
def test_unreadable_header_is_a_format_error(tmp_path, content):
    path = tmp_path / "bad.partial"
    path.write_bytes(content)
    with pytest.raises(rawcapture.RawFormatError):
        rawcapture.RawReader(path)


def test_existing_file_is_never_overwritten(tmp_path):
    path = tmp_path / "x.partial"
    _write(path, [b"keep"])
    with pytest.raises(FileExistsError):
        rawcapture.RawWriter(path, HEADER)
    assert [d for _t, d in _read(path)[1]] == [b"keep"]


def test_write_error_marks_failed_and_never_raises(tmp_path):
    path = tmp_path / "f.partial"
    writer = rawcapture.RawWriter(path, HEADER)
    writer.write(1.0, b"before")
    writer._file.close()                 # simulate a vanished disk / ディスクの消失を模す
    writer.write(2.0, b"after")
    assert writer.failed and writer.error
    writer.write(3.0, b"ignored")
    writer.close()
    assert [d for _t, d in _read(path)[1]] == [b"before"]


def test_data_is_on_disk_before_close(tmp_path):
    """The process-kill guarantee: a record is readable right after write(), with the file still open."""
    path = tmp_path / "live.partial"
    writer = rawcapture.RawWriter(path, HEADER)
    writer.write(1.0, b"hello")
    assert [d for _t, d in _read(path)[1]] == [b"hello"]
    writer.close()
