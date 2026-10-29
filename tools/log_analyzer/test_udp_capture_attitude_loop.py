#!/usr/bin/env python3
"""
test_udp_capture_attitude_loop.py - Host-side decode test for the 0x4E
attitude-loop trace entry (kPktAttitudeLoop200, 200Hz, 4 samples per entry).
姿勢ループ・トレースの 0x4E エントリ（kPktAttitudeLoop200、200Hz、1エントリ4サンプル）
のホスト側デコードテスト。

Hand-assembles datagrams with the byte layout of WireAttitudeLoop200 in
data_stream_wire.hpp (19 x int16 + uint16 flags = 40 B, scales 1e4 / 5000 / 4e6) and
checks parse_packet() and save_bundle() (attitude_loop.csv): values, the pairing
with IMU indices 1,3,5,7 (so `seq` is the seq of that imu row), the unpacked flag
columns, and that a packet WITHOUT the entry (older firmware) yields no such stream.
data_stream_wire.hpp の WireAttitudeLoop200 と同じバイト配置でデータグラムを手組みし、
parse_packet() と save_bundle()（attitude_loop.csv）を検査する: 値、IMU index 1,3,5,7
との対応（`seq` はその imu 行の seq）、展開した flags 列、エントリが「無い」パケット
（旧ファーム）では該当ストリームが作られないこと。

Usage / 使い方:
    pytest test_udp_capture_attitude_loop.py
"""

import struct
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import udp_capture  # noqa: E402
from test_udp_capture_duty400 import build_unified  # noqa: E402

import sflog  # noqa: E402

SAMPLES = 4        # kAttitudeLoopSamplesPerPacket
FIELD_COUNT = 19   # int16 fields before the flags


def _trace_entry(sample_fields, flags):
    """[id][size][payload] for kPktAttitudeLoop200. `sample_fields` is the 19 raw int16
    values of ONE sample (repeated for all 4 samples with the index added to field 0)."""
    payload = b''
    for k in range(SAMPLES):
        fields = list(sample_fields)
        fields[0] += k   # att_sp_roll differs per sample so pairing errors show up
        payload += struct.pack('<19hH', *fields, flags)
    assert len(payload) == 160
    return bytes([udp_capture.PKT_ATTITUDE_LOOP200, 160]) + payload


def _fields():
    # struct order: sp[2] tilt[2] p[2] i[2] d[2] out[2] rate_i[2] pre[2] rate_out[2] excite
    return [349, -175, 10, 20, 1000, 1001, -250, -251, 5, 6, 15000, -15000,
            4000, -4000, 24000, -24000, 20800, -20800, 349]


def test_entry_decodes_4_samples_paired_with_imu_1_3_5_7():
    flags = (udp_capture.TRACE_FLAG_EXCITE_ACTIVE | udp_capture.TRACE_FLAG_RATE_OUT_SAT
             | (udp_capture.TRACE_FLAG_ATT_I_LIM << udp_capture.TRACE_FLAG_PITCH_SHIFT)
             | (3 << udp_capture.TRACE_FLAG_STOP_REASON_SHIFT))
    pkt, imu_ts = build_unified(2, entries=_trace_entry(_fields(), flags), entry_count=1)

    got = [s for pid, s in udp_capture.parse_packet(pkt) if pid == udp_capture.PKT_ATTITUDE_LOOP200]
    assert len(got) == SAMPLES
    assert [s['_idx'] for s in got] == [1, 3, 5, 7]
    assert [s['timestamp_us'] for s in got] == [imu_ts[1], imu_ts[3], imu_ts[5], imu_ts[7]]
    s0 = got[0]
    assert abs(s0['att_sp_roll'] - 0.0349) < 1e-9 and abs(s0['att_sp_pitch'] + 0.0175) < 1e-9
    assert abs(got[2]['att_sp_roll'] - 0.0351) < 1e-9          # per-sample offset survived
    assert abs(s0['att_p_roll'] - 0.2) < 1e-9 and abs(s0['att_i_pitch'] + 0.0502) < 1e-9
    assert abs(s0['att_out_roll'] - 3.0) < 1e-9
    assert abs(s0['rate_i_roll'] - 1.0e-3) < 1e-12
    assert abs(s0['rate_pre_pitch'] + 6.0e-3) < 1e-12
    assert abs(s0['rate_out_roll'] - 5.2e-3) < 1e-12
    assert abs(s0['tilt_excite'] - 0.0349) < 1e-9
    assert s0['flags'] == flags


def test_save_bundle_writes_attitude_loop_stream_with_unpacked_flags():
    flags = (udp_capture.TRACE_FLAG_EXCITE_ACTIVE | udp_capture.TRACE_FLAG_EXCITE_AXIS_PITCH
             | udp_capture.TRACE_FLAG_RATE_OUT_SAT
             | (udp_capture.TRACE_FLAG_ATT_I_LIM << udp_capture.TRACE_FLAG_PITCH_SHIFT)
             | udp_capture.TRACE_FLAG_INTEGRATION_HELD
             | (1 << udp_capture.TRACE_FLAG_STOP_REASON_SHIFT))
    pkt, imu_ts = build_unified(3, entries=_trace_entry(_fields(), flags), entry_count=1)

    cap = udp_capture.UDPTelemetryCapture()
    cap._process_datagram(pkt)
    with tempfile.TemporaryDirectory() as td:
        bundle_path = Path(td) / "test.sflog.zip"
        cap.start_time, cap.end_time = 0, 1.0
        cap.save_bundle(str(bundle_path))
        log = sflog.load(bundle_path)

        loop = log.streams['attitude_loop']
        assert list(loop['seq']) == [3 * 8 + 1, 3 * 8 + 3, 3 * 8 + 5, 3 * 8 + 7]
        assert list(loop['timestamp_us']) == [imu_ts[1], imu_ts[3], imu_ts[5], imu_ts[7]]
        row = loop.iloc[0]
        assert (row['excite_active'], row['excite_axis']) == (1, 1)
        assert (row['rate_out_sat_roll'], row['rate_out_sat_pitch']) == (1, 0)
        assert (row['att_i_lim_roll'], row['att_i_lim_pitch']) == (0, 1)
        assert row['integration_held'] == 1
        assert row['excite_stop_reason'] == 1
        # the 200 Hz seq set is a subset of the 400 Hz imu seq set (lockstep rule)
        assert set(loop['seq']) <= set(log.streams['imu']['seq'])
        # the bundle passes the schema/lockstep checks
        findings = sflog.check.check_bundle(log)
        assert sflog.check.is_ok(findings), [str(f) for f in findings]


def test_old_firmware_packet_has_no_attitude_loop_stream():
    pkt, _ = build_unified(1, entries=b'', entry_count=0)
    cap = udp_capture.UDPTelemetryCapture()
    cap._process_datagram(pkt)
    with tempfile.TemporaryDirectory() as td:
        bundle_path = Path(td) / "test.sflog.zip"
        cap.start_time, cap.end_time = 0, 1.0
        cap.save_bundle(str(bundle_path))
        assert 'attitude_loop' not in sflog.load(bundle_path).streams


def test_following_entry_is_not_corrupted():
    control_entry = bytes([udp_capture.PKT_CONTROL, 20]) + struct.pack('<I4f', 42, 0.5, 0.0, 0.0, 0.0)
    pkt, _ = build_unified(1, entries=_trace_entry(_fields(), 0) + control_entry, entry_count=2)
    ctrl = next(s for pid, s in udp_capture.parse_packet(pkt) if pid == udp_capture.PKT_CONTROL)
    assert ctrl['timestamp_us'] == 42
