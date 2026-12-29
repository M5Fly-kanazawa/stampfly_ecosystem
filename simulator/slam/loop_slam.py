"""SLAM by loop closure: a pose graph over the firmware's own estimate.
ループを閉じる SLAM: ファームの推定の上に作る姿勢グラフ。

The firmware's estimate is smooth but drifts, so the map it draws bends slowly. When the craft
turns once on a spot where it has turned before, the two full turns are compared. Their
difference is the drift collected in between. It is spread back over the whole path flown since,
and the map is drawn again from the corrected path: every wall moves at once.
ファームの推定は滑らかだがずれていくので、それで描いた地図は少しずつ曲がる。前に 1 回転した場所で
もう 1 回転したとき、2 回の見え方を比べる。その差が、間にたまったずれである。ずれを、その間に飛んだ
経路全体へ割り振り、直した経路で地図を描き直す。全ての壁が一度に動く。

@design docs/plans/tof-slam.md  [--]
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .grid_map import FREE, OCCUPIED, GridMap, MapConfig, wrap


def compose(a, b) -> np.ndarray:
    """Pose b, given in the frame of a, in the frame a is given in. / a から見た姿勢 b を、a の基準の座標系へ。"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1],
                     a[..., 1] + s * b[..., 0] + c * b[..., 1], wrap(a[..., 2] + b[..., 2])], axis=-1)


def inverse(a) -> np.ndarray:
    a = np.asarray(a, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([-c * a[..., 0] - s * a[..., 1], s * a[..., 0] - c * a[..., 1], -a[..., 2]], axis=-1)


@dataclass(frozen=True)
class LoopConfig:
    node_every: int = 30           # sensor periods between graph nodes (1 s) / グラフの節点の間隔（周期数）
    # Growth of the firmware's drift, per square root of a second. / ファームのずれの増え方、√秒あたり。
    drift_position: float = 0.02   # [m]
    drift_yaw: float = 0.004       # [rad]
    # A turn is compared with earlier turns this near and at least this long ago.
    # 比べる相手: この距離より近く、この時間より前の 1 回転。
    search_radius: float = 1.2     # [m]
    minimum_age: float = 25.0      # [s]
    window: float = 0.8            # offsets tried in x and y, each way [m] / 試す位置のずれの幅
    window_yaw: float = 0.18       # [rad]
    # A loop is closed only when the match is good AND points to one place.
    # 一致が良く、かつ場所が 1 つに決まるときだけループを閉じる。
    minimum_score: float = 0.55
    maximum_spread: float = 0.10   # [m]


@dataclass
class Loop:
    """One closed loop, with the path before and after for display. / 閉じたループ 1 つ。表示用に前後の経路を持つ。"""
    t: float
    t_then: float                  # when the place was seen first / 前に見た時刻
    now: int                       # graph nodes / グラフの節点
    then: int
    measured: np.ndarray           # pose of `now` seen from `then` / then から見た now の姿勢
    information: np.ndarray
    score: float
    spread: float
    shift: float = 0.0             # correction of the present position [m] / 今の位置の修正量
    turn: float = 0.0              # correction of the present heading [rad] / 今の向きの修正量


class LoopSlam:
    LEAD = 130      # sensor periods before a turn that are compared too / 1 回転の前の、比較に使う周期数

    def __init__(self, bounds: tuple, map_config: MapConfig = MapConfig(), config: LoopConfig = LoopConfig()):
        self.config, self.map_config, self.bounds = config, map_config, bounds
        self.map = GridMap(bounds, map_config)
        self.loops: list[Loop] = []
        self.last_correction = None          # (node times, poses before, poses after)
        self._times: list[float] = []
        self._odometry: list[tuple] = []
        self._readings: list = []            # distance, None (nothing in range) or NaN (not mapped)
        self._nodes: list[np.ndarray] = []   # corrected poses / 補正済みの姿勢
        self._turns: list[tuple] = []        # (start index, end index, middle index)
        self.pose = np.zeros(3)

    # -- used by the explorer and the recorder / 探索と記録が使う ---------------------
    @property
    def best_map(self) -> np.ndarray:
        return self.map.cells

    origin = property(lambda self: self.map.origin)
    shape = property(lambda self: self.map.shape)
    cell = property(lambda self: self.map.config.cell)

    def step(self, t: float, odometry: tuple, reading: float | None, mapping: bool = True) -> None:
        """One sensor period. `odometry` = the firmware's (x, y, yaw); `reading` = forward ToF [m]
        or None. / センサ 1 周期。odometry はファームの推定、reading は前方 ToF [m] か None。"""
        k = len(self._times)
        self._times.append(t)
        self._odometry.append(odometry)
        self._readings.append(reading if mapping else math.nan)
        if k % self.config.node_every == 0:
            self._nodes.append(np.array(odometry, float) if k == 0 else compose(self.pose, self._moved(k - 1, k)))
        self.pose = self._corrected(k)
        if mapping:
            self.map.write(self.pose, reading)

    def pose_at(self, t: float) -> np.ndarray:
        """Where the craft was at time t, as corrected so far. / 時刻 t の位置。これまでの補正を含む。"""
        return self._corrected(max(0, int(np.searchsorted(self._times, t, side="right")) - 1))

    def trajectory(self) -> np.ndarray:
        return self._corrected(np.arange(len(self._times)))

    def finish_turn(self, start: float, end: float) -> Loop | None:
        """Tell SLAM that a full turn was made. Closes a loop when the place is recognised.
        1 回転を終えたことを伝える。前に来た場所と分かればループを閉じる。"""
        first, last = np.searchsorted(self._times, [start, end])
        middle = (first + last) // 2
        found = [m for turn in self._turns if (m := self._compare(turn, (first, last, middle))) is not None]
        self._turns.append((first, last, middle))
        if not found:
            return None
        loop = max(found, key=lambda m: m.score)
        self.loops.extend(found)
        self._correct(loop)
        return loop

    # -- the path / 経路 ---------------------------------------------------------
    def _corrected(self, k):
        """Corrected pose at sample k: its node, plus the firmware's motion since that node.
        標本 k の補正済みの姿勢: 節点の姿勢に、節点からのファームの移動を足す。"""
        every = self.config.node_every
        if np.ndim(k) == 0:
            return compose(self._nodes[k // every], self._moved(k // every * every, k))
        node, odometry = k // every, np.array(self._odometry)
        return compose(np.array(self._nodes)[node], compose(inverse(odometry[node * every]), odometry[k]))

    def _moved(self, i: int, j: int) -> np.ndarray:
        return compose(inverse(self._odometry[i]), self._odometry[j])

    # -- recognising a place / 場所を見分ける ----------------------------------------
    def _compare(self, earlier: tuple, now: tuple) -> Loop | None:
        cfg, every = self.config, self.config.node_every
        node_then, node_now = earlier[2] // every, now[2] // every
        then, here = self._nodes[node_then], self._nodes[node_now]
        age = self._times[now[2]] - self._times[earlier[2]]
        if age < cfg.minimum_age or math.hypot(*(then - here)[:2]) > cfg.search_radius:
            return None
        # The place as seen then: the turn and a few seconds around it / 前に見た様子: 1 回転とその前後の数秒
        lead = self.LEAD
        samples = np.arange(max(0, earlier[0] - 180), min(earlier[1] + 240, now[0] - lead))
        reference = GridMap(self.bounds, self.map_config)
        for pose, k in zip(self._corrected(samples), samples):
            reference.write(pose, self._readings[k])
        # As seen now, with the approach: other viewpoints make the match less ambiguous
        # 今の様子。着く直前の数秒も使う: 違う位置からの読みがあると、一致する場所が 1 つに決まりやすい
        samples = np.arange(now[0] - lead, now[1], 2)
        samples = np.array([k for k in samples if self._readings[k] is None or not math.isnan(self._readings[k])])
        readings = np.array([math.nan if self._readings[k] is None else self._readings[k] for k in samples])
        poses = self._corrected(samples)
        offset, covariance, score = match(reference, poses, readings, cfg.window, cfg.window_yaw)
        spread = math.sqrt(np.linalg.eigvalsh(covariance[:2, :2])[-1])
        if score < cfg.minimum_score or spread > cfg.maximum_spread:
            return None
        centre = np.array([*poses[:, :2].mean(axis=0), 0.0])
        moved = compose(centre + offset, compose(inverse(centre), here))
        c, s = math.cos(then[2]), math.sin(then[2])
        rotate = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        return Loop(self._times[-1], self._times[earlier[2]], node_now, node_then, compose(inverse(then), moved),
                    np.linalg.inv(rotate @ covariance @ rotate.T), score, spread)

    # -- spreading the correction / 補正を割り振る -----------------------------------
    def _correct(self, loop: Loop) -> None:
        before = np.array(self._nodes)
        old_pose = self.pose
        after = self._optimize(before)
        self._nodes = list(after)
        self.pose = self._corrected(len(self._times) - 1)
        loop.shift = float(np.hypot(*(self.pose - old_pose)[:2]))
        loop.turn = float(wrap(self.pose[2] - old_pose[2]))
        self.last_correction = (np.array(self._times)[::self.config.node_every], before, after)
        self.map = GridMap(self.bounds, self.map_config)
        for pose, reading in zip(self.trajectory(), self._readings):
            self.map.write(pose, reading)

    def _optimize(self, nodes: np.ndarray, iterations: int = 6) -> np.ndarray:
        """Gauss-Newton: the path that best agrees with the firmware's motion between nodes and
        with every loop. / ガウス・ニュートン法: 節点間のファームの移動と、全てのループに最もよく合う経路。"""
        cfg, every, n = self.config, self.config.node_every, len(nodes)
        seconds = every * 0.033
        motion = np.diag([1 / cfg.drift_position ** 2, 1 / cfg.drift_position ** 2, 1 / cfg.drift_yaw ** 2]) / seconds
        edges = [(i, i + 1, self._moved(i * every, (i + 1) * every), motion) for i in range(n - 1)]
        edges += [(loop.then, loop.now, loop.measured, loop.information) for loop in self.loops]
        x = nodes.copy()
        for _ in range(iterations):
            h, g = np.eye(3 * n) * 1e-9, np.zeros(3 * n)
            h[:3, :3] += np.eye(3) * 1e8                      # the start stays / 出発点は動かさない
            for i, j, measured, information in edges:
                c, s = math.cos(x[i, 2]), math.sin(x[i, 2])
                dx, dy = x[j, :2] - x[i, :2]
                error = np.array([c * dx + s * dy - measured[0], -s * dx + c * dy - measured[1],
                                  wrap(x[j, 2] - x[i, 2] - measured[2])])
                a = np.array([[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy], [0, 0, -1.0]])
                b = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])
                p, q = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
                h[p, p] += a.T @ information @ a
                h[p, q] += a.T @ information @ b
                h[q, p] += b.T @ information @ a
                h[q, q] += b.T @ information @ b
                g[p] += a.T @ information @ error
                g[q] += b.T @ information @ error
            x += np.linalg.solve(h, -g).reshape(-1, 3)
            x[:, 2] = wrap(x[:, 2])
        return x


def match(reference: GridMap, poses: np.ndarray, readings: np.ndarray, window: float, window_yaw: float,
          weight: float = 0.12) -> tuple[np.ndarray, np.ndarray, float]:
    """Try every offset of `poses` (turned about their centre) and see how well the reference map
    explains the readings; NaN = nothing in range. Returns mean offset, covariance, score 0..1.
    poses のずらし方を全て試し（中心まわりに回す）、参照の地図が読みをどれだけ説明するかを調べる。
    NaN は範囲内に面なし。平均のずれ、共分散、0〜1 の点数を返す。"""
    cell, cells, cfg = reference.config.cell, reference.cells, reference.config
    centre = poses[:, :2].mean(axis=0)
    reach = int((np.hypot(*(poses[:, :2] - centre).T).max() + window + 0.15) / cell)
    grid = np.arange(-reach, reach + 1) * cell
    headings = 180
    angle = np.arange(headings) * 2 * math.pi / headings
    along = np.arange(0.1, cfg.max_range + 0.4, cell)
    # Expected reading for every position and heading near here / 近くの全ての位置と向きで予想される読み
    ix = ((centre[0] + grid[:, None, None] + np.cos(angle)[:, None] * along - reference.origin[0]) / cell).astype(int)
    iy = ((centre[1] + grid[:, None, None] + np.sin(angle)[:, None] * along - reference.origin[1]) / cell).astype(int)
    seen = cells[np.clip(ix, 0, reference.shape[0] - 1)[:, None], np.clip(iy, 0, reference.shape[1] - 1)[None]]
    first = lambda mask: np.where(mask.any(axis=-1), along[mask.argmax(axis=-1)], 9.0)
    cone = [-5, -3, -1, 1, 3, 5]                 # steps of 2 degrees / 2 度刻み
    spread = lambda a: np.stack([np.roll(a, -k, axis=2) for k in cone], axis=-1)
    wall, unknown = spread(first(seen > OCCUPIED)), np.median(spread(first(np.abs(seen) < 0.2)), axis=-1)
    group = wall <= wall.min(axis=-1, keepdims=True) + 0.12
    expected = (wall * group).sum(axis=-1) / group.sum(axis=-1) + 0.015
    known = expected <= unknown

    offsets = np.arange(-round(window / cell), round(window / cell) + 1)
    yaws = np.linspace(-window_yaw, window_yaw, 2 * round(window_yaw / 0.02) + 1)
    total = np.zeros((len(offsets), len(offsets), len(yaws)))
    local, missing = poses[:, :2] - centre, np.isnan(readings)
    distance = np.where(missing, 9.0, readings)
    sigma = 0.05 + 0.02 * np.minimum(distance, 2.0)
    for n, yaw in enumerate(yaws):
        c, s, heading = math.cos(yaw), math.sin(yaw), poses[:, 2] + yaw
        x = c * local[:, 0] - s * local[:, 1] + cfg.mount_forward * np.cos(heading)
        y = s * local[:, 0] + c * local[:, 1] + cfg.mount_forward * np.sin(heading)
        h = np.round(heading * headings / (2 * math.pi)).astype(int) % headings
        i = (np.round(x / cell).astype(int) + reach + offsets[:, None])[:, None]
        j = (np.round(y / cell).astype(int) + reach + offsets[:, None])[None]
        e, k = expected[i, j, h], known[i, j, h]
        hit = 0.1 + 0.9 * np.exp(-0.5 * ((distance - e) / sigma) ** 2)
        likelihood = np.where(missing, np.where(k & (e < cfg.max_range - 0.35), 0.3, 0.8),
                              np.where(k, hit, np.where(distance < unknown[i, j, h] - 0.12, 0.2, 0.45)))
        total[..., n] = np.log(likelihood).sum(axis=-1)
    p = np.exp(weight * (total - total.max())).ravel()
    p /= p.sum()
    tried = np.stack(np.meshgrid(offsets * cell, offsets * cell, yaws, indexing="ij"), axis=-1).reshape(-1, 3)
    mean = p @ tried
    covariance = (tried - mean).T @ ((tried - mean) * p[:, None]) + np.diag([0.02 ** 2, 0.02 ** 2, 0.01 ** 2])
    return mean, covariance, math.exp(total.max() / len(readings))
