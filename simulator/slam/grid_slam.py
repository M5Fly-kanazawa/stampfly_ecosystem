"""SLAM with one forward distance: a particle filter in which every particle has its own map.
前方の距離 1 つによる SLAM: 粒子ごとに自分の地図を持つ粒子フィルタ（Rao-Blackwellized particle filter）。

Why this method / この方法を選ぶ理由: a scan matcher (as used with a rotating lidar) needs many
distances from one place. StampFly gives one distance, from a 25 degree cone, 30 times a second.
A particle filter can use each reading by itself: it moves every particle with the firmware's own
position estimate plus noise, and keeps the ones whose map explains the readings.
回転式の LiDAR で使うスキャン照合は、1 か所から多数の距離が要る。StampFly は 25 度の円すいから
毎秒 30 回、距離を 1 つずつ返すだけである。粒子フィルタは読みを 1 つずつ使える: ファームの位置推定に
雑音を加えて各粒子を動かし、自分の地図で読みを説明できる粒子を残す。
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
class SlamConfig:
    particles: int = 120
    cell: float = 0.05
    fov_deg: float = 25.0
    max_range: float = 1.8
    mount_forward: float = 0.03
    # Motion noise added to the firmware's estimate, per metre moved, per radian turned, and per
    # square root of a second. / ファームの推定に足す移動の雑音。移動 1 m・回転 1 rad・√秒あたり。
    noise_move: float = 0.06
    noise_drift: float = 0.011
    noise_turn: float = 0.008
    noise_yaw_drift: float = 0.0015
    # Successive readings overlap, so each counts for less than one independent reading.
    # 続けて得た読みは同じ場所を見ているので、1 回の重みを独立な読みより小さくする。
    reading_weight: float = 0.15
    seed: int = 7


class GridSlam:
    """x, y, yaw of the craft and an occupancy grid, for each particle.
    粒子ごとに、機体の x, y, ヨーと占有格子地図を持つ。"""

    LIMIT = 4.0             # log-odds are kept within +-LIMIT / 対数オッズの上下限
    MARGIN = 0.06           # the free part ends this far before the reading [m] / 空きとする範囲は読みのこの手前まで
    GROUP_DEPTH = 0.12      # surfaces within this depth give one reading [m] / 1 つの読みになる奥行きの幅
    SIGMA = 0.05            # spread of a reading around the mapped wall [m] / 地図の壁に対する読みのばらつき
    MATCH_OFFSET = 0.015    # the mapped wall stands this much before the reading [m] / 地図の壁は読みよりこれだけ手前に出る
    FREE_STEP = 0.5         # log-odds removed from a cell seen free / 空きと分かった格子から引く対数オッズ
    NO_READING_FREE = 1.2   # without a reading, free up to here [m] / 読みが無いとき、ここまでを空きとする

    def __init__(self, bounds: tuple, config: SlamConfig = SlamConfig()):
        self.config = config
        self.origin = np.array([bounds[0], bounds[2]])
        self.shape = (int(math.ceil((bounds[1] - bounds[0]) / config.cell)),
                      int(math.ceil((bounds[3] - bounds[2]) / config.cell)))
        n = config.particles
        self.pose = np.zeros((n, 3))
        self.map = np.zeros((n, *self.shape), dtype=np.float32)
        self.log_weight = np.zeros(n)
        self.effective = float(n)
        self.resample_count = 0
        self._previous = None
        self._rng = np.random.default_rng(config.seed)
        half = math.radians(config.fov_deg / 2)
        self._match_angles = np.linspace(-0.7, 0.7, 5) * half
        self._update_angles = np.linspace(-0.9, 0.9, 9) * half
        self._steps = np.arange(config.cell / 2, config.max_range + 0.3, config.cell)
        self._row = np.arange(n)
        self._ancestors: list = []     # (poses at a reading, parent index of each particle or None)
        self.best = 0

    # -- public interface / 公開インターフェース ------------------------------
    def step(self, t: float, odometry: tuple, reading: float | None, mapping: bool = True) -> None:
        """One sensor period. `odometry` = the firmware's (x, y, yaw); `reading` = forward ToF [m]
        or None. / センサ 1 周期。odometry はファームの推定 (x, y, ヨー)、reading は前方 ToF [m] か None。"""
        parent = None
        self._predict(t, odometry)
        if mapping:
            self._weigh(reading)
            parent = self._resample_if_needed()
            self._update_maps(reading)
        self._ancestors.append((self.pose.copy(), parent))
        # Change the reported particle only when another is clearly better, so the reported pose
        # and map do not jump between equals. / 報告する粒子は、他が明らかに良いときだけ替える。
        leader = int(np.argmax(self.log_weight))
        if self.log_weight[leader] > self.log_weight[self.best] + 1.0:
            self.best = leader

    @property
    def weights(self) -> np.ndarray:
        w = np.exp(self.log_weight - self.log_weight.max())
        return w / w.sum()

    @property
    def best_pose(self) -> np.ndarray:
        return self.pose[self.best]

    @property
    def estimate(self) -> np.ndarray:
        """Weighted mean of the particles: the position to report. It moves more evenly than the
        best particle alone. / 粒子の重み付き平均。報告する位置。最良の粒子 1 つより滑らかに動く。"""
        w = self.weights
        turn = wrap(self.pose[:, 2] - self.best_pose[2])
        return np.array([*(w @ self.pose[:, :2]), wrap(self.best_pose[2] + w @ turn)])

    @property
    def best_map(self) -> np.ndarray:
        return self.map[self.best]

    def spread(self) -> tuple[float, float]:
        """Standard deviation of the particles: position [m], yaw [rad]. / 粒子の標準偏差: 位置、ヨー。"""
        w = self.weights
        mean = w @ self.pose[:, :2]
        position = math.sqrt(float(w @ ((self.pose[:, :2] - mean) ** 2).sum(axis=1)))
        yaw = wrap(self.pose[:, 2] - self.best_pose[2])
        return position, math.sqrt(float(w @ yaw ** 2))

    def trajectory(self) -> np.ndarray:
        """Path of the best particle, traced back through its ancestors: the past poses as
        corrected by everything seen since. / 最良の粒子の軌跡を祖先へたどったもの。その後の読みに
        よる補正を含む過去の位置。"""
        index = self.best
        path = np.empty((len(self._ancestors), 3))
        for k in range(len(self._ancestors) - 1, -1, -1):
            poses, parent = self._ancestors[k]
            path[k] = poses[index]
            if parent is not None:
                index = parent[index]
        return path

    # -- filter steps / フィルタの各段 ------------------------------------------
    def _predict(self, t: float, odometry: tuple) -> None:
        x, y, yaw = odometry
        if self._previous is None:
            self.pose[:] = (x, y, yaw)
            self._previous = (t, x, y, yaw)
            return
        t0, x0, y0, yaw0 = self._previous
        self._previous = (t, x, y, yaw)
        dt = max(t - t0, 1e-3)
        dx, dy, turn = x - x0, y - y0, wrap(yaw - yaw0)
        # Displacement in the craft's own axes / 機体軸で見た移動量
        ahead = math.cos(yaw0) * dx + math.sin(yaw0) * dy
        right = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
        cfg, n = self.config, self.config.particles
        if n > 1:
            sigma = cfg.noise_move * math.hypot(ahead, right) ** 0.5 * 0.1 + cfg.noise_drift * math.sqrt(dt)
            ahead = ahead + self._rng.normal(0, sigma, n)
            right = right + self._rng.normal(0, sigma, n)
            turn = turn + self._rng.normal(
                0, cfg.noise_turn * abs(turn) ** 0.5 * 0.3 + cfg.noise_yaw_drift * math.sqrt(dt), n)
        c, s = np.cos(self.pose[:, 2]), np.sin(self.pose[:, 2])
        self.pose[:, 0] += c * ahead - s * right
        self.pose[:, 1] += s * ahead + c * right
        self.pose[:, 2] = wrap(self.pose[:, 2] + turn)

    def _rays(self, angles: np.ndarray, distances: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Grid cells (particle, angle, distance) along rays from the sensor of each particle.
        各粒子のセンサから出る光線に沿う格子の番号 (粒子, 角度, 距離)。"""
        cfg = self.config
        yaw = self.pose[:, 2]
        sensor_x = self.pose[:, 0] + cfg.mount_forward * np.cos(yaw) - self.origin[0]
        sensor_y = self.pose[:, 1] + cfg.mount_forward * np.sin(yaw) - self.origin[1]
        heading = yaw[:, None] + angles[None, :]
        px = sensor_x[:, None, None] + np.cos(heading)[..., None] * distances
        py = sensor_y[:, None, None] + np.sin(heading)[..., None] * distances
        ix = np.clip((px / cfg.cell).astype(np.int32), 0, self.shape[0] - 1)
        iy = np.clip((py / cfg.cell).astype(np.int32), 0, self.shape[1] - 1)
        return ix, iy

    def _weigh(self, reading: float | None) -> None:
        """Score how well each particle's map explains the reading.
        各粒子の地図が読みをどれだけ説明するかを採点する。"""
        if self.config.particles == 1:
            return
        ix, iy = self._rays(self._match_angles, self._steps)
        cells = self.map[self._row[:, None, None], ix, iy]
        far = self._steps[-1] + 1.0
        first = lambda mask: np.where(mask.any(axis=2), self._steps[mask.argmax(axis=2)], far)
        # Same rule as the sensor: the mean distance of the nearest group of surfaces.
        # センサと同じ規則: 最も近い面のまとまりの平均の距離。
        surface = first(cells > OCCUPIED)
        nearest = surface.min(axis=1)
        group = surface <= nearest[:, None] + self.GROUP_DEPTH
        wall = (surface * group).sum(axis=1) / group.sum(axis=1) + self.MATCH_OFFSET
        # Median over the cone: how far this particle's map is known. / 円すい内の中央値: 地図が既知の範囲。
        unknown = np.median(first(np.abs(cells) < 0.2), axis=1)
        known = wall <= unknown
        if reading is None:
            likelihood = np.where(known & (wall < self.config.max_range - 0.35), 0.35, 1.0)
        else:
            sigma = self.SIGMA + 0.02 * reading
            hit = np.exp(-0.5 * ((reading - wall) / sigma) ** 2)
            likelihood = np.where(known, 0.12 + 0.88 * hit,
                                  np.where(reading < unknown - 0.12, 0.2, 0.55))
        self.log_weight += self.config.reading_weight * np.log(likelihood)
        self.log_weight -= self.log_weight.max()

    def _resample_if_needed(self) -> np.ndarray | None:
        n = self.config.particles
        w = self.weights
        self.effective = 1.0 / float((w ** 2).sum())
        if self.effective > n * 0.5:
            return None
        positions = (self._rng.random() + np.arange(n)) / n
        parent = np.minimum(np.searchsorted(np.cumsum(w), positions), n - 1)
        # Slot of the reported particle stays with it / 報告中の粒子は同じ場所に残す
        if self.best in parent:
            k = int(np.flatnonzero(parent == self.best)[0])
            parent[k], parent[self.best] = parent[self.best], parent[k]
        self.pose = self.pose[parent]
        # Copy only the maps that change slot / 場所が変わる地図だけを写す
        moved = np.flatnonzero(parent != self._row)
        self.map[moved] = self.map[parent[moved]]
        self.log_weight[:] = 0.0
        self.resample_count += 1
        return parent

    def _update_maps(self, reading: float | None) -> None:
        """Write the reading into every map. The sensor reports the NEAREST surface in the cone, so
        the whole cone before the reading is free, and the surface is somewhere on the arc at the
        reading. The arc is weighted towards cells that already look occupied, which keeps a wall
        seen at an angle from being drawn too close.
        読みを全ての地図へ書く。センサは円すい内の最も近い面を返すので、読みより手前の円すい全体は空き、
        面は読みの距離の弧の上のどこかにある。弧は、既に障害物らしい格子へ重みを寄せる。こうすると、
        斜めに見た壁が手前に描かれにくい。"""
        reach = self.NO_READING_FREE if reading is None else reading - self.MARGIN
        distances = self._steps[self._steps < reach]
        if len(distances):
            ix, iy = self._rays(self._update_angles, distances)
            rows = np.broadcast_to(self._row[:, None, None], ix.shape)
            step = 0.10 if reading is None else self.FREE_STEP
            self.map[rows, ix, iy] = np.maximum(self.map[rows, ix, iy] - step, -self.LIMIT)
        if reading is None:
            return
        ix, iy = self._rays(self._update_angles, np.array([reading, reading + self.config.cell]))
        rows = np.broadcast_to(self._row[:, None, None], ix.shape)
        values = self.map[rows, ix, iy]
        centre = -0.5 * (self._update_angles / (0.6 * self._update_angles[-1])) ** 2
        score = 0.9 * np.clip(values.max(axis=2), -2.0, 3.0) + centre
        share = np.exp(score - score.max(axis=1, keepdims=True))
        gain = np.stack([0.75 * share, 0.45 * share], axis=2)
        self.map[rows, ix, iy] = np.minimum(values + gain, self.LIMIT)
