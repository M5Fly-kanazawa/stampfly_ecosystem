"""Drives the SILS emulator (the unmodified firmware on MuJoCo) in step with its virtual clock.
SILS のエミュレータ（MuJoCo の上の無改変ファーム）を、その仮想時計に同期して動かす。
Protocol / 書式: simulator/sils/devices/lockstep_bridge.hpp
"""

from __future__ import annotations

import math
import os
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .world import World

SILS_DIR = Path(__file__).resolve().parents[1] / "sils"
FLIGHT_STATES = ("INIT", "IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "TAKEOFF", "FLYING", "LANDING", "ERROR")


def quaternion_to_matrix(q) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def yaw_of(q) -> float:
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


@dataclass
class State:
    """One exchange. `true_*` is used only to synthesize sensors and to score; the SLAM side
    receives the estimates and the ToF readings, as it would over telemetry.
    1 回のやり取り。`true_*` はセンサの模擬と採点だけに使う。SLAM 側が受け取るのは、テレメトリで
    届くのと同じ推定値と ToF の読みだけ。"""

    t: float
    true_position: np.ndarray      # x, y, height
    true_quaternion: tuple
    position: np.ndarray           # estimated x, y, height
    quaternion: tuple
    velocity: np.ndarray
    bottom_range: float | None
    flight_state: int
    battery: float
    duty: tuple                    # motors FR, RR, RL, FL [0..1]

    @property
    def true_yaw(self) -> float:
        return yaw_of(self.true_quaternion)

    @property
    def yaw(self) -> float:
        return yaw_of(self.quaternion)


def _start_frame(position_ned, quaternion) -> tuple[np.ndarray, tuple]:
    """True pose in the frame the firmware estimates in. The emulated craft starts facing EAST
    in its NED world, while the firmware takes its heading at boot as zero, so the frame of this
    package (x = forward at boot) is the NED world turned by 90 degrees.
    真の姿勢と位置を、ファームが推定に使う座標系で表す。エミュレータの機体は NED の東を向いて始まり、
    ファームは起動時の向きを 0 とするので、本パッケージの座標系（x = 起動時の前方）は NED を 90 度
    回したものになる。"""
    north, east, down = position_ned
    w, x, y, z = quaternion
    c = s = math.sqrt(0.5)
    return np.array([east, -north, -down]), (c * w + s * z, c * x + s * y, c * y - s * x, c * z - s * w)


def parse_state(line: str) -> State:
    v = line.split()
    if len(v) != 27 or v[0] != "S":
        raise ValueError(f"unexpected line from the emulator: {line!r}")
    f = [float(item) for item in v[1:]]
    flip = np.array([1.0, 1.0, -1.0])
    true_position, true_quaternion = _start_frame(f[1:4], tuple(f[4:8]))
    return State(f[0] * 1e-6, true_position, true_quaternion, np.array(f[8:11]) * flip,
                 tuple(f[11:15]), np.array(f[15:18]) * flip, f[18] if f[19] else None, int(f[20]),
                 f[21], tuple(f[22:26]))


class SilsLink:
    """Context manager around one emulator process. / エミュレータ 1 プロセスを包む。"""

    def __init__(self, world: World, emulator: Path, noise: str = "n1", seed: int = 1,
                 duration_s: float = 600.0, parameters: dict | None = None):
        self.world = world
        self._emulator = Path(emulator)
        self._noise, self._seed, self._duration = noise, seed, duration_s
        self._parameters = parameters or {}
        self._surface = None

    def __enter__(self) -> "SilsLink":
        self._dir = tempfile.TemporaryDirectory(prefix="stampfly_slam_")
        base = Path(self._dir.name)
        to_program, to_emulator = base / "state", base / "command"
        os.mkfifo(to_program)
        os.mkfifo(to_emulator)
        model = self.world.write_mujoco_model(SILS_DIR / "models" / "stampfly.xml", base / "room.xml")
        env = dict(os.environ, SILS_EMU_BRIDGE_OUT=str(to_program), SILS_EMU_BRIDGE_IN=str(to_emulator),
                   SILS_EMU_NOISE=self._noise, SILS_EMU_SEED=str(self._seed))
        if self._parameters:
            path = base / "params.txt"
            path.write_text("".join(f"{k} {v}\n" for k, v in self._parameters.items()))
            env["SILS_EMU_PARAMS_FILE"] = str(path)
        self.log_path = base / "emulator.log"
        self._log = open(self.log_path, "w")
        self._process = subprocess.Popen([str(self._emulator), str(model), str(int(self._duration * 1e6))],
                                         env=env, stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT)
        self._from = open(to_program)
        self._to = open(to_emulator, "w")
        return self

    def __exit__(self, *_exc) -> None:
        try:
            self._to.write("quit\n")
            self._to.close()
        except OSError:
            pass
        self._from.close()
        try:
            self._process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._log.close()
        self.log_text = self.log_path.read_text(errors="replace")
        self._dir.cleanup()

    def receive(self) -> State | None:
        """Next state, or None when the emulator ended. / 次の状態。エミュレータが終了したら None。"""
        line = self._from.readline()
        return parse_state(line) if line else None

    def send(self, state: State, commands: list[str] = ()) -> None:
        """Answer one state with Tello-style commands; the box under the craft is kept current.
        状態 1 つに Tello 風コマンドで返事をする。機体の下の箱も最新にする。"""
        x, y, z = state.true_position
        box = self.world.surface_under(x, y, z)
        if box is not self._surface:
            self._surface = box
            if box is None:
                self._to.write("surface off\n")
            else:
                # The emulator holds one axis-aligned box and tests the centre of the craft, which
                # surface_under() has already done, so a large box is enough while over it.
                # エミュレータは軸に平行な箱 1 つを持ち、機体の中心で判定する。判定は surface_under()
                # が済ませているので、上にいる間は大きな箱でよい。
                self._to.write(f"surface -100 100 -100 100 {box.z_max}\n")
        for command in commands:
            self._to.write(f"api {command}\n")
        self._to.write("go\n")
        self._to.flush()
