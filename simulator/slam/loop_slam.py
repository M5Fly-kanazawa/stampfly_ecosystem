"""SLAM by loop closure: a pose graph over the firmware's own estimate.
ループを閉じる SLAM: ファームの推定の上に作る姿勢グラフ。

The firmware's estimate is smooth but drifts, so the map it draws bends slowly. When the craft
turns once on a spot where it has turned before, the two full turns are compared. Their
difference is the drift collected in between. It is spread back over the whole path flown since,
and the map is drawn again from the corrected path: every wall moves at once.
ファームの推定は滑らかだがずれていくので、それで描いた地図は少しずつ曲がる。前に 1 回転した場所で
もう 1 回転したとき、2 回の見え方を比べる。その差が、間にたまったずれである。ずれを、その間に飛んだ
経路全体へ割り振り、直した経路で地図を描き直す。全ての壁が一度に動く。

Between loops, the last few seconds are compared with the walls seen just before them, which slows
the drift down (tracking).
ループの間は、直近の数秒を、その直前に見た壁と比べて、ずれの増え方を抑える（追跡）。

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
    # A turn is compared when an earlier one was made this near and at least this long ago.
    # この距離より近く、この時間より前に 1 回転していれば、比べる。
    search_radius: float = 1.6     # [m]
    minimum_age: float = 25.0      # [s]
    window: float = 1.0            # offsets tried in x and y, each way [m] / 試す位置のずれの幅
    window_yaw: float = 0.36       # [rad]; a gyro bias of 0.1 deg/s turns the map this far in 3 minutes / ジャイロの偏り 0.1 deg/s の 3 分ぶん
    # Between loops the last few seconds are compared with a small map of the last half minute or so, and
    # the present pose is moved as far as they agree on. Older places are left to loop closure, where a
    # full turn shows more: comparing with a map that has drifted would pull the pose the wrong way.
    # ループの間も、直近の数秒を、直前の数十秒で描いた小さな地図と比べ、分かる分だけ今の位置を直す。もっと
    # 古い場所は、1 回転で多くを見るループクローズに任せる: ずれた地図と比べると誤った側へ引かれるため。
    track_every: int = 3           # nodes between comparisons (3 s) / 比べる間隔（節点の数）
    track_samples: int = 180       # sensor periods compared (6 s) / 比べる周期数
    submap_every: int = 600        # sensor periods; a small map covers one to two of these / 小さな地図を始める間隔
    track_window: float = 0.3      # [m]
    track_yaw: float = 0.08        # [rad]
    minimum_track_score: float = 0.55
    track_shrink: float = 0.3      # a direction is corrected when its variance falls below this share / 分散がこの割合未満に減る向きだけ直す
    track_drift: tuple = (0.03, 0.03, 0.006)   # expected growth of the error per sqrt(s) / √秒あたりの誤差の増え方
    # A loop is closed only when the match is good AND points to one place.
    # 一致が良く、かつ場所が 1 つに決まるときだけループを閉じる。
    minimum_score: float = 0.6
    minimum_certainty: float = 0.93
    loop_drift: tuple = (0.04, 0.04, 0.014)    # expected drift per sqrt(s) / √秒あたりに見込むずれ
    reference_gap: int = 900       # sensor periods left out of the earlier map (30 s) / 前の地図に入れない直近の周期数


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
    certainty: float
    shift: float = 0.0             # correction of the present position [m] / 今の位置の修正量
    turn: float = 0.0              # correction of the present heading [rad] / 今の向きの修正量


class LoopSlam:
    LEAD = 130      # sensor periods before a turn that are compared too / 1 回転の前の、比較に使う周期数

    def __init__(self, bounds: tuple, map_config: MapConfig = MapConfig(), config: LoopConfig = LoopConfig()):
        self.config, self.map_config, self.bounds = config, map_config, bounds
        self.map = GridMap(bounds, map_config)
        self._submaps: list = []             # [first sample, GridMap], the older first / 小さな地図。古い方が先
        self._uncertain = np.zeros((3, 3))           # of the pose since the last comparison / 前に比べてからの位置の不確かさ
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
            if mapping and len(self._nodes) % self.config.track_every == 0:
                self._track(k)
        self.pose = self._corrected(k)
        old = k - self.config.track_samples              # the last few seconds stay out / 直近の数秒は入れない
        if old >= 0:
            if old % self.config.submap_every == 0:
                self._submaps = self._submaps[-1:] + [(old, GridMap(self.bounds, self.map_config))]
            for _, submap in self._submaps:
                submap.write(self._corrected(old), self._readings[old])
        if mapping:
            self.map.write(self.pose, reading)

    def _track(self, k: int) -> None:
        """Compare the last seconds with the small map before them. In a plain corridor the walls fix the sideways
        position and the heading but not the distance along it: the covariance keeps them apart.
        直近の数秒を、その前の小さな地図と比べる。まっすぐな廊下では、壁から横位置と向きは決まるが、進んだ距離は
        決まらない。どの向きが決まるかは共分散が表す。"""
        cfg = self.config
        seconds = cfg.track_every * cfg.node_every * 0.033
        self._uncertain = self._uncertain + np.diag(np.square(cfg.track_drift)) * seconds
        first = max(0, k - cfg.track_samples)
        samples = self._usable(np.arange(first, k, 2))
        if len(samples) < 40 or not self._submaps:
            return
        poses = self._corrected(samples)
        offset, covariance, score, _ = match(self._submaps[0][1], poses, self._distances(samples), cfg.track_window, cfg.track_yaw,
                                          prior=self._uncertain)
        if score < cfg.minimum_track_score:
            return
        offset, covariance = self._determined(offset, covariance)
        centre = np.array([*poses[:, :2].mean(axis=0), 0.0])
        for n in range(first // cfg.node_every + 1, len(self._nodes)):
            self._nodes[n] = compose(centre + offset, compose(inverse(centre), self._nodes[n]))
        self._uncertain = covariance

    def _determined(self, offset: np.ndarray, covariance: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Keep only the directions in which the comparison made the position much more certain. Along a
        corridor the readings fit almost anywhere, and following their slight preference would add error.
        比較で確かさが大きく増した向きだけを残す。廊下に沿った向きではどこでもほぼ同じように合うので、
        わずかな差に従うと、かえってずれが増える。"""
        root = np.linalg.cholesky(self._uncertain)
        shrink, axes = np.linalg.eigh(np.linalg.inv(root) @ covariance @ np.linalg.inv(root).T)
        kept = shrink < self.config.track_shrink
        offset = root @ axes @ (kept * (axes.T @ np.linalg.inv(root) @ offset))
        return offset, root @ axes @ np.diag(np.where(kept, shrink, 1.0)) @ axes.T @ root.T

    def _usable(self, samples: np.ndarray) -> np.ndarray:
        """Without the samples that were not mapped (NaN). / 地図に使わなかった標本（NaN）を除く。"""
        return np.array([k for k in samples if self._readings[k] is None or not math.isnan(self._readings[k])], dtype=int)

    def _distances(self, samples: np.ndarray) -> np.ndarray:
        return np.array([math.nan if self._readings[k] is None else self._readings[k] for k in samples])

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
        loop = self._compare((first, last, middle))
        self._turns.append((first, last, middle))
        if loop is not None:
            self.loops.append(loop)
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
    def _compare(self, now: tuple) -> Loop | None:
        """Compare a turn with the map of everything seen up to half a minute before it.
        1 回転を、その 30 秒前までに見た全てで描いた地図と比べる。"""
        cfg, every = self.config, self.config.node_every
        node_now = now[2] // every
        here = self._nodes[node_now]
        away = lambda turn: math.hypot(*(self._nodes[turn[2] // every] - here)[:2])
        old = [turn for turn in self._turns if self._times[now[2]] - self._times[turn[2]] >= cfg.minimum_age]
        if not old or away(min(old, key=away)) > cfg.search_radius:
            return None
        earlier = min(old, key=away)
        node_then = earlier[2] // every
        then, age = self._nodes[node_then], self._times[now[2]] - self._times[earlier[2]]
        reference = GridMap(self.bounds, self.map_config)
        samples = np.arange(0, max(earlier[1], now[0] - cfg.reference_gap))
        for pose, k in zip(self._corrected(samples), samples):
            reference.write(pose, self._readings[k])
        # As seen now, with the approach: other viewpoints make the match less ambiguous
        # 今の様子。着く直前の数秒も使う: 違う位置からの読みがあると、一致する場所が 1 つに決まりやすい
        samples = self._usable(np.arange(max(0, now[0] - self.LEAD), now[1], 2))
        poses = self._corrected(samples)
        prior = np.diag(np.square(cfg.loop_drift) * age + np.square([0.05, 0.05, 0.02]))
        offset, covariance, score, certainty = match(reference, poses, self._distances(samples), cfg.window, cfg.window_yaw, prior)
        if score < cfg.minimum_score or certainty < cfg.minimum_certainty:
            return None
        centre = np.array([*poses[:, :2].mean(axis=0), 0.0])
        moved = compose(centre + offset, compose(inverse(centre), here))
        c, s = math.cos(then[2]), math.sin(then[2])
        rotate = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        return Loop(self._times[-1], self._times[earlier[2]], node_now, node_then, compose(inverse(then), moved),
                    np.linalg.inv(rotate @ covariance @ rotate.T), score, certainty)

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
        self._uncertain = np.diag([0.05 ** 2, 0.05 ** 2, 0.02 ** 2])
        self.map = GridMap(self.bounds, self.map_config)
        self._submaps = [(start, GridMap(self.bounds, self.map_config)) for start, _ in self._submaps]
        recent = len(self._times) - self.config.track_samples
        for k, (pose, reading) in enumerate(zip(self.trajectory(), self._readings)):
            self.map.write(pose, reading)
            for start, submap in self._submaps:
                if start <= k < recent:
                    submap.write(pose, reading)

    def _optimize(self, nodes: np.ndarray, iterations: int = 6) -> np.ndarray:
        """Gauss-Newton: the path that best agrees with the motion between nodes as tracked
        so far and with every loop. / ガウス・ニュートン法: これまでに求めた節点間の移動と、全てのループに最もよく合う経路。"""
        cfg, every, n = self.config, self.config.node_every, len(nodes)
        seconds = every * 0.033
        motion = np.diag([1 / cfg.drift_position ** 2, 1 / cfg.drift_position ** 2, 1 / cfg.drift_yaw ** 2]) / seconds
        edges = [(i, i + 1, compose(inverse(nodes[i]), nodes[i + 1]), motion) for i in range(n - 1)]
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


def likelihoods(reference: GridMap, poses: np.ndarray, readings: np.ndarray, window: float, window_yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """Try every offset of `poses` (turned about their centre) and see how well the reference map
    explains the readings; NaN = nothing in range. Returns the offsets tried and their log-likelihoods.
    poses のずらし方を全て試し（中心まわりに回す）、参照の地図が読みをどれだけ説明するかを調べる。
    NaN は範囲内に面なし。試したずれと、その対数尤度を返す。"""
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
    tried = np.stack(np.meshgrid(offsets * cell, offsets * cell, yaws, indexing="ij"), axis=-1).reshape(-1, 3)
    return tried, total.ravel()


def match(reference: GridMap, poses: np.ndarray, readings: np.ndarray, window: float, window_yaw: float,
          prior: np.ndarray, weight: float = 0.12) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Best offset of `poses`: mean, covariance, score 0..1 and certainty 0..1. `prior` is the covariance
    of the offset expected beforehand; `weight` allows for readings that are not independent. The
    certainty is the share of the probability near the best offset: low when another place fits as well.
    poses の最もよいずれ: 平均、共分散、点数 0〜1、確かさ 0〜1。prior は前もって見込むずれの共分散、
    weight は読みどうしが独立でない分の割引。確かさは、最良のずれの近くにある確率の割合で、ほかの場所も
    同じくらい合うときに低くなる。"""
    tried, total = likelihoods(reference, poses, readings, window, window_yaw)
    log_p = weight * total - 0.5 * np.einsum("ij,jk,ik->i", tried, np.linalg.inv(prior), tried)
    p = np.exp(log_p - log_p.max())
    p /= p.sum()
    best = tried[log_p.argmax()]
    near = np.hypot(*(tried - best)[:, :2].T) < 0.25
    certainty = float(p[near].sum())
    mean = p @ tried
    covariance = (tried - mean).T @ ((tried - mean) * p[:, None]) + np.diag([0.02 ** 2, 0.02 ** 2, 0.01 ** 2])
    return mean, covariance, math.exp(total[log_p.argmax()] / len(readings)), certainty
