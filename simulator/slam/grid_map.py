"""Occupancy grid map written from single readings of the wide forward ToF.
広い円すいの前方 ToF の読み 1 つずつから描く占有格子地図。

Each cell holds the log-odds of being an obstacle: 0 = unknown, positive = obstacle, negative = free.
格子の値は障害物である確率の対数オッズ: 0 = 未知、正 = 障害物、負 = 空き。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

OCCUPIED = 0.6     # log-odds above this = obstacle / これより大きい対数オッズは障害物
FREE = -0.4        # log-odds below this = free / これより小さい対数オッズは空き


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class MapConfig:
    cell: float = 0.05
    fov_deg: float = 25.0
    max_range: float = 1.8
    mount_forward: float = 0.03


class GridMap:
    LIMIT = 4.0             # log-odds are kept within +-LIMIT / 対数オッズの上下限
    MARGIN = 0.06           # the free part ends this far before the reading [m] / 空きとする範囲は読みのこの手前まで
    FREE_STEP = 0.5         # log-odds removed from a cell seen free / 空きと分かった格子から引く対数オッズ
    NO_READING_FREE = 1.2   # without a reading, free up to here [m] / 読みが無いとき、ここまでを空きとする

    def __init__(self, bounds: tuple, config: MapConfig = MapConfig()):
        self.config = config
        self.origin = np.array([bounds[0], bounds[2]])
        self.shape = (int(math.ceil((bounds[1] - bounds[0]) / config.cell)),
                      int(math.ceil((bounds[3] - bounds[2]) / config.cell)))
        self.cells = np.zeros(self.shape, dtype=np.float32)
        half = math.radians(config.fov_deg / 2)
        self._angles = np.linspace(-0.9, 0.9, 9) * half
        self._steps = np.arange(config.cell / 2, config.max_range + 0.3, config.cell)

    def write(self, pose, reading: float | None) -> None:
        """Add one reading: a distance, None when nothing was in range, NaN to skip.
        The sensor reports the NEAREST surface in the cone, so the whole cone before the reading is
        free, and the surface is somewhere on the arc at the reading. The arc is weighted towards
        cells that already look occupied, which keeps a wall seen at an angle from being drawn too
        close.
        読みを 1 つ加える: 距離、範囲内に面が無ければ None、飛ばすなら NaN。センサは円すい内の最も近い面を
        返すので、読みより手前の円すい全体は空き、面は読みの距離の弧の上のどこかにある。弧は、既に障害物
        らしい格子へ重みを寄せる。こうすると、斜めに見た壁が手前に描かれにくい。"""
        if reading is not None and math.isnan(reading):
            return
        free = self._steps[self._steps < (self.NO_READING_FREE if reading is None else reading - self.MARGIN)]
        if len(free):
            cells = self._cells(pose, free)
            step = 0.10 if reading is None else self.FREE_STEP
            self.cells[cells] = np.maximum(self.cells[cells] - step, -self.LIMIT)
        if reading is None:
            return
        cells = self._cells(pose, np.array([reading, reading + self.config.cell]))
        values = self.cells[cells]
        centre = -0.5 * (self._angles / (0.6 * self._angles[-1])) ** 2
        score = 0.9 * np.clip(values.max(axis=1), -2.0, 3.0) + centre
        share = np.exp(score - score.max())
        self.cells[cells] = np.minimum(values + np.stack([0.75 * share, 0.45 * share], axis=1), self.LIMIT)

    def _cells(self, pose, distances: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Cells along the rays of the cone, (angle, distance). / 円すいの光線に沿う格子の番号。"""
        x, y, yaw = pose
        heading = yaw + self._angles[:, None]
        px = x + self.config.mount_forward * math.cos(yaw) + np.cos(heading) * distances - self.origin[0]
        py = y + self.config.mount_forward * math.sin(yaw) + np.sin(heading) * distances - self.origin[1]
        return (np.clip((px / self.config.cell).astype(np.int32), 0, self.shape[0] - 1),
                np.clip((py / self.config.cell).astype(np.int32), 0, self.shape[1] - 1))
