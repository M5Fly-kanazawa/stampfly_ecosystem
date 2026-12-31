"""Height of whatever is under the craft, from the downward ToF.
機体の下にある物の高さを、下向き ToF から求める。

The firmware holds the height above the surface below, so over a table the craft rises and the
reading alone does not show the table. The reading does jump at the edge, though: between two
readings (33 ms) the craft itself moves at most about 2 cm vertically, so a larger jump is a step
in the surface. Adding up the steps gives the height of the surface above the take-off floor.
ファームは直下の面からの高さを保つので、机の上では機体が上がり、読みだけでは机が分からない。ただし縁では
読みが跳ぶ: 読みの間隔（33 ms）に機体が上下に動くのは約 2 cm までなので、それより大きい跳びは面の段差
である。段差を足し合わせると、離陸した床からの面の高さになる。
"""

from __future__ import annotations

import math

import numpy as np


class TerrainMap:
    MIN_STEP = 0.07      # smallest jump taken as a step [m] / 段差とみなす最小の跳び [m]
    FLOOR_SNAP = 0.07    # a surface this close to the floor is the floor [m] / 床とみなす高さの差 [m]

    def __init__(self, bounds: tuple, cell: float):
        self.origin = np.array([bounds[0], bounds[2]])
        self.cell = cell
        self.shape = (int(math.ceil((bounds[1] - bounds[0]) / cell)), int(math.ceil((bounds[3] - bounds[2]) / cell)))
        self.height = np.full(self.shape, np.nan, dtype=np.float32)
        self.surface = 0.0          # height of the surface now under the craft / 今の直下の面の高さ
        self.craft_height = 0.0     # craft above the take-off floor / 離陸した床からの機体の高さ
        self._previous = None

    def step(self, x: float, y: float, bottom_range: float | None, tilt_cosine: float) -> None:
        if bottom_range is None:
            return
        above = bottom_range * tilt_cosine
        if self._previous is not None and abs(above - self._previous) > self.MIN_STEP:
            self.surface -= above - self._previous
            if self.surface < self.FLOOR_SNAP:      # also: nothing is below the floor / 床より下は無い
                self.surface = 0.0
        self._previous = above
        self.craft_height = above + self.surface
        i, j = int((x - self.origin[0]) / self.cell), int((y - self.origin[1]) / self.cell)
        if 0 <= i < self.shape[0] and 0 <= j < self.shape[1]:
            self.height[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2] = self.surface
