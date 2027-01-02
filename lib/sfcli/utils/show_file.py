"""
Show file (.sfshow, format version 0.1) on the PC: read, evaluate, and make a test circle.
演技ファイル（.sfshow、形式の版 0.1）の PC 側: 読む・目標を計算する・試験用の円を作る。

Only what `sf show` and the SILS gate need. The layout is in
firmware/vehicle/components/sf_show/include/show_protocol.hpp, the meaning in firmware/vehicle/docs/show_flight.md.
The craft does the full check of a file (`show commit`); here only what reading needs is checked.
`sf show` と SILS の合否に要るものだけを持つ。並びは show_protocol.hpp、意味は show_flight.md にある。ファイルの完全な
検査は機体が行い（`show commit`）、ここでは読むのに要ることだけを調べる。
"""

import math
import struct
import zlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np

MAGIC = b"SFSH"
VERSION = (0, 1)
HEADER = struct.Struct("<4sBBHIIIIHHHBBBBh4x")
KEYFRAME = struct.Struct("<9hH")
LIGHT_EVENT_SIZE = 8
CRC_OFFSET = 12
TAKEOFF_HEIGHT_M = 0.5   # sf::limits::kAutoTakeoffTargetAltitudeM


class ShowFileError(ValueError):
    """Not a readable show file. / 読める演技ファイルではない。"""


@dataclass
class Show:
    """One role of a show. Positions in metres, room frame, one row per keyframe. / 1 つの役の演技。"""

    show_id: int
    role_id: int
    role_count: int
    crc32: int
    track_start_ms: int
    interval_ms: int
    position: np.ndarray       # (n, 3) [m]
    velocity: np.ndarray       # (n, 3) [m/s]
    acceleration: np.ndarray   # (n, 3) [m/s^2]

    @property
    def track_end_ms(self) -> int:
        return self.track_start_ms + self.interval_ms * (len(self.position) - 1)

    @classmethod
    def parse(cls, data: bytes) -> "Show":
        if len(data) < HEADER.size or data[:4] != MAGIC:
            raise ShowFileError("not a show file")
        (_, major, minor, _, size, crc, show_id, start_ms, interval_ms, count, lights, _, _, role, roles,
         _) = HEADER.unpack_from(data)
        if (major, minor) != VERSION:
            raise ShowFileError(f"unsupported version {major}.{minor}")
        expected = HEADER.size + count * KEYFRAME.size + lights * LIGHT_EVENT_SIZE
        if not size == expected == len(data) or count < 2:
            raise ShowFileError("wrong length")
        if checksum(data) != crc:
            raise ShowFileError("crc mismatch")
        rows = np.array([KEYFRAME.unpack_from(data, HEADER.size + index * KEYFRAME.size)[:9]
                         for index in range(count)], dtype=float) / 1000.0
        return cls(show_id, role, roles, crc, start_ms, interval_ms, rows[:, 0:3], rows[:, 3:6], rows[:, 6:9])

    def position_at(self, show_time_ms) -> np.ndarray:
        """Target positions (n, 3) [m] at the given show times. / 演技時刻の列に対する目標位置。"""
        elapsed = np.clip(np.asarray(show_time_ms, dtype=float), self.track_start_ms, self.track_end_ms)
        elapsed = (elapsed - self.track_start_ms) / self.interval_ms
        index = np.minimum(elapsed.astype(int), len(self.position) - 2)
        u = (elapsed - index)[:, None]
        duration = self.interval_ms / 1000.0
        p0, p1 = self.position[index], self.position[index + 1]
        v0, v1 = self.velocity[index] * duration, self.velocity[index + 1] * duration
        a0, a1 = self.acceleration[index] * duration**2, self.acceleration[index + 1] * duration**2
        distance = p1 - p0
        c3 = 10 * distance - 6 * v0 - 4 * v1 - 1.5 * a0 + 0.5 * a1
        c4 = -15 * distance + 8 * v0 + 7 * v1 + 1.5 * a0 - a1
        c5 = 6 * distance - 3 * v0 - 3 * v1 - 0.5 * a0 + 0.5 * a1
        return p0 + u * (v0 + u * (a0 / 2 + u * (c3 + u * (c4 + u * c5))))


def load(path: Path) -> Show:
    return Show.parse(Path(path).read_bytes())


def checksum(data: bytes) -> int:
    """CRC-32 of the file with its own field read as 0. / 自身の欄を 0 としたファイルの CRC-32。"""
    return zlib.crc32(data[:CRC_OFFSET] + bytes(4) + data[CRC_OFFSET + 4:])


def encode(show_id: int, track_start_ms: int, interval_ms: int, rows) -> bytes:
    """Build a one-role file from rows of (position, velocity, acceleration) in SI units.
    SI 単位の（位置・速度・加速度）の列から、役が 1 つのファイルを作る。"""
    body = b"".join(KEYFRAME.pack(*(round(value * 1000) for triple in row for value in triple), 0) for row in rows)
    def header(crc):
        return HEADER.pack(MAGIC, *VERSION, HEADER.size, HEADER.size + len(body), crc, show_id, track_start_ms,
                           interval_ms, len(rows), 0, KEYFRAME.size, LIGHT_EVENT_SIZE, 0, 1, 0)
    return header(zlib.crc32(header(0) + body)) + body


def circle(radius_m: float, speed_mps: float, laps: int, track_start_ms: int = 8000, interval_ms: int = 500,
           ramp_s: float = 2.0) -> bytes:
    """A level circle at the takeoff height: speed up for `ramp_s`, `laps` laps in all, slow down for `ramp_s`.

    The craft starts at room (radius, 0), its nose away from the centre, and goes round to its left. The lap time is
    rounded so that the track ends on a keyframe; the speed is never below `speed_mps`.
    離陸の高さの水平な円。`ramp_s` で速くなり、全部で `laps` 周し、`ramp_s` で止まる。機体は部屋の (radius, 0) から、機首を
    中心と反対に向けて、左回りに飛ぶ。軌道がキーフレームで終わるように時間を丸める。速さが `speed_mps` を下回ることはない。
    """
    angle_total = 2 * math.pi * laps
    cruise_exact = angle_total * radius_m / speed_mps - ramp_s
    intervals = math.floor((2 * ramp_s + cruise_exact) * 1000 / interval_ms)
    cruise_s = intervals * interval_ms / 1000 - 2 * ramp_s
    if cruise_s < 0:
        raise ValueError("circle too short for this speed: use a larger radius or more laps")
    rate = angle_total / (ramp_s + cruise_s)

    def ramp(t):   # angle, rate and change of rate while speeding up / 速くなる間の角度・角速度・角加速度
        u = t / ramp_s
        return (rate * ramp_s * u**4 * (2.5 - 3 * u + u * u), rate * u**3 * (10 - 15 * u + 6 * u * u),
                rate / ramp_s * 30 * (u * (1 - u))**2)

    def motion(t):
        if t < ramp_s:
            return ramp(t)
        if t <= ramp_s + cruise_s:
            return rate * (ramp_s / 2 + t - ramp_s), rate, 0.0
        angle, angle_rate, change = ramp(2 * ramp_s + cruise_s - t)
        return angle_total - angle, angle_rate, -change

    rows = []
    for index in range(intervals + 1):
        angle, angle_rate, change = motion(index * interval_ms / 1000)
        c, s = math.cos(angle), math.sin(angle)
        rows.append(((radius_m * c, radius_m * s, TAKEOFF_HEIGHT_M),
                     (-radius_m * s * angle_rate, radius_m * c * angle_rate, 0.0),
                     (-radius_m * (c * angle_rate**2 + s * change), radius_m * (c * change - s * angle_rate**2), 0.0)))
    return encode(1, track_start_ms, interval_ms, rows)
