"""Autonomous exploration: go where the known free space meets the unknown, look around, repeat.
自動探索: 分かっている空きと未知の境目へ行き、見回し、繰り返す。

Everything here uses only what the craft would have: the SLAM pose and map, and the ToF reading.
It answers with Tello-style `rc` commands (velocity in body axes), which the real craft accepts.
ここで使うのは機体が実際に持つ情報だけ: SLAM の位置と地図、ToF の読み。出力は実機も受け付ける Tello 風の
`rc` コマンド（機体軸の速度）である。
"""

from __future__ import annotations

import heapq
import math

import numpy as np

from .grid_map import FREE, OCCUPIED, wrap

SPEED_FULL = 0.4                      # `rc` 100 = 0.4 m/s (position.stick_vel) / 水平の満舵
YAW_RATE_FULL = 1.0                   # `rc` 100 = 1 rad/s (rotate_guidance) / ヨーの満舵


def dilate(mask: np.ndarray, radius: float) -> np.ndarray:
    """Grow a mask by a disc of `radius` cells. / 半径 radius 格子の円で広げる。"""
    r = int(math.ceil(radius))
    padded = np.pad(mask, r)
    out = np.zeros_like(mask)
    nx, ny = mask.shape
    for i in range(-r, r + 1):
        for j in range(-r, r + 1):
            if i * i + j * j <= radius * radius:
                out |= padded[r + i:r + i + nx, r + j:r + j + ny]
    return out


class Explorer:
    CRUISE = 0.36            # [m/s]
    SPIN_RATE = 0.98         # [rad/s]
    SCAN_HALF = math.radians(85)  # look this far to each side of the edge / 境目の左右を見る角度
    CLEARANCE = 0.24         # keep the centre this far from obstacles [m] / 障害物との距離
    BRAKE = 0.38             # stop when the forward reading along the path is shorter [m] / 停止する読み
    SWEEP = math.radians(48) # look left and right by this angle while moving / 移動中に左右を見る角度
    PLACE_SPACING = 1.3      # a full turn is made in places this far apart [m] / 1 回転して見回す場所の間隔 [m]
    # Return to a known place to close a loop when the last one is this long ago and a place is
    # this near. / 前のループからこの時間がたち、既知の場所がこの近さにあれば、戻ってループを閉じる。
    REVISIT_AFTER = 50.0     # [s]
    REVISIT_DETOUR = 1.5     # [m]
    HOME_RADIUS = 0.12       # land when this near to the take-off point [m] / 着陸してよい離陸地点からの距離 [m]
    MIN_FRONTIER = 5         # cells / 境目とみなす最小の格子数
    FRONTIER_SIZE = 0.6      # a long edge is split into pieces of this radius [m] / 長い境目を分ける大きさ [m]
    # Voltage falls by about SAG_RATE while flying, so the way home decides when to turn back.
    # 飛行中の電圧の下がり方。帰り道の長さから、引き返す電圧を決める。
    SAG_RATE = 0.0027        # [V/s]
    HOME_SPEED = 0.22        # average speed on the way home [m/s] / 帰りの平均の速さ
    HOME_TIME = 15.0         # turning and landing at home [s] / 帰着後の 1 回転と着陸の時間

    def __init__(self, slam, time_limit: float = 200.0, low_battery: float = 3.36):
        self.slam = slam
        self.time_limit = time_limit
        self.low_battery = low_battery
        self.mode = "takeoff"
        self.path: np.ndarray = np.zeros((0, 2))
        self.goal = None
        self.frontiers: list = []
        self.events: list = []
        self._start_time = None
        self._scan: list = []          # turns still to make: (heading to reach, sign) / 残りの回転
        self._scan_yaw = None
        self._look_at = None
        self._visited: list = []
        self._plan_time = -1.0
        self._landing_next = False
        self._blocked = 0
        self._tried = -1e9             # last visit made to close a loop / 前回、ループを閉じに寄った時刻
        self._battery = None
        self._home_distance = 0.0      # along the path, from the last plan [m] / 帰り道の長さ。最後の計画の時点
        # Places where a full turn was made, by time: SLAM may move them when it closes a loop.
        # 1 回転した場所。ループを閉じると SLAM が位置を直すので、座標ではなく時刻で覚える。
        self.places: list = []         # [time of the first turn, time of the last] / 最初と最後の 1 回転の時刻
        self.finished_turn = None      # (start, end) of a full turn just completed / 終えたばかりの 1 回転
        self._turn = None

    # -- one control period / 1 制御周期 ---------------------------------------
    def step(self, t: float, reading: float | None, battery: float) -> str:
        """The next command. / 次のコマンド。"""
        pose = self.slam.pose.copy()
        self._battery = battery if self._battery is None else self._battery + 0.02 * (battery - self._battery)
        if self._start_time is None:
            self._start_time = t
            self._begin_scan(t)
        if self.mode not in ("return", "land") and not self._landing_next:
            if t - self._start_time > self.time_limit or self._battery < self._turn_back_voltage():
                self._log(t, "時間切れ。離陸地点へ戻る" if self._battery >= self._turn_back_voltage() else "電池電圧が低下。離陸地点へ戻る")
                self._go_home(t, pose)
        if self.mode == "scan":
            rate = self._scan_rate(pose[2])
            if rate:
                return f"rc 0 0 0 {100 * rate / YAW_RATE_FULL:.0f}"
            if self._turn is not None:
                # SLAM corrects the map before the next decision / 次の判断の前に SLAM が地図を直す
                self._finish_turn(t)
                return "rc 0 0 0 0"
            if self._landing_next and np.hypot(*(self.slam.pose_at(self._start_time) - pose)[:2]) > self.HOME_RADIUS:
                self._log(t, "修正後の離陸地点へ寄る")
                self._go_home(t, pose)
                return "rc 0 0 0 0"
            if self._landing_next:
                self.mode = "land"
                self._log(t, "離陸地点に戻った。着陸する")
                return "land"
            self._choose_goal(t, pose)
        if self.mode in ("move", "return"):
            return self._follow(t, pose, reading)
        return "land" if self.mode == "land" else "rc 0 0 0 0"

    def _turn_back_voltage(self) -> float:
        return self.low_battery + self.SAG_RATE * (self._home_distance / self.HOME_SPEED + self.HOME_TIME)

    def _log(self, t: float, text: str) -> None:
        self.events.append((round(t, 2), text))

    def _begin_scan(self, t: float, look_at=None) -> None:
        """Turn on the spot: a full turn, or only the side where the unknown is.
        その場で見回す: 1 回転、または未知のある側だけ。"""
        pose = self.slam.pose
        self.mode = "scan"
        self.path = np.zeros((0, 2))
        self._scan_yaw = pose[2]
        self._visited.append(t)
        place = self._place_near(pose)
        if look_at is None or place is None:
            self._begin_turn(t, place)
            return
        centre = wrap(math.atan2(look_at[1] - pose[1], look_at[0] - pose[0]) - pose[2])
        side = 1.0 if centre < 0 else -1.0       # start from the nearer end / 近い端から始める
        first = wrap(centre + side * self.SCAN_HALF)
        self._scan = [first, -side * 2 * self.SCAN_HALF]
        self._log(t, "未知の側を左右に見回す")

    def _place_near(self, pose):
        """Number of the known place around here, or None. / この辺りの既知の場所の番号。無ければ None。"""
        distance = [np.hypot(*(self.slam.pose_at(first) - pose)[:2]) for first, _ in self.places]
        if not distance or min(distance) > self.PLACE_SPACING:
            return None
        return int(np.argmin(distance))

    def _begin_turn(self, t: float, place) -> None:
        """A full turn. Where one was made before, SLAM can compare then and now (loop closure).
        1 回転。前にも 1 回転した場所なら、前と今を SLAM が比べられる（ループを閉じる）。"""
        self._scan = [2 * math.pi]
        self._turn = t
        if place is None:
            self.places.append([t, t])
            self._log(t, "その場で 1 回転して見回す")
        else:
            self.places[place][1] = t
            self._log(t, "前に来た場所で 1 回転して見比べる")

    def _finish_turn(self, t: float) -> None:
        if self._turn is not None:
            self.finished_turn, self._turn = (self._turn, t), None

    def _scan_rate(self, yaw: float) -> float:
        """Yaw rate for the scan in progress; 0 when it is complete. / 見回し中のヨーの速さ。終われば 0。"""
        turned = wrap(yaw - self._scan_yaw)
        self._scan_yaw = yaw
        while self._scan:
            before = self._scan[0]
            self._scan[0] -= turned
            turned = 0.0
            if abs(self._scan[0]) > 0.05 and self._scan[0] * before > 0:
                return math.copysign(self.SPIN_RATE, self._scan[0])
            self._scan.pop(0)
        return 0.0

    # -- choosing where to go / 行き先を決める ------------------------------------
    def _cell(self, point) -> tuple[int, int]:
        c = ((np.asarray(point[:2]) - self.slam.origin) / self.slam.cell).astype(int)
        return int(np.clip(c[0], 0, self.slam.shape[0] - 1)), int(np.clip(c[1], 0, self.slam.shape[1] - 1))

    def _point(self, cell) -> np.ndarray:
        return self.slam.origin + (np.asarray(cell) + 0.5) * self.slam.cell

    def _costs(self, pose, clearance: float):
        """Dijkstra from the craft over free cells; cells near obstacles cost more.
        機体から空き格子を通るダイクストラ法。障害物に近い格子は費用が大きい。"""
        grid = self.slam.best_map
        cell = self.slam.cell
        wall = grid > OCCUPIED
        blocked = dilate(wall, clearance / cell)
        near = dilate(wall, (clearance + 0.12) / cell)
        passable = (grid < FREE) & ~blocked
        start = self._cell(pose)
        # The craft may stand inside the margin; let it leave. / 余白の中にいるときは出られるようにする。
        i, j = start
        passable[max(i - 4, 0):i + 5, max(j - 4, 0):j + 5] |= ~wall[max(i - 4, 0):i + 5, max(j - 4, 0):j + 5]
        cost = np.full(grid.shape, np.inf)
        parent = {}
        cost[start] = 0.0
        queue = [(0.0, start)]
        steps = [(a, b, math.hypot(a, b)) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
        while queue:
            c, (i, j) = heapq.heappop(queue)
            if c > cost[i, j]:
                continue
            for a, b, length in steps:
                k, m = i + a, j + b
                if 0 <= k < grid.shape[0] and 0 <= m < grid.shape[1] and passable[k, m]:
                    new = c + length * (2.5 if near[k, m] else 1.0)
                    if new < cost[k, m]:
                        cost[k, m] = new
                        parent[(k, m)] = (i, j)
                        heapq.heappush(queue, (new, (k, m)))
        return cost, parent

    def _find_frontiers(self) -> list[np.ndarray]:
        """Groups of free cells that touch unknown cells. / 未知の格子に接する空き格子の集まり。"""
        grid = self.slam.best_map
        unknown = (grid >= FREE) & (grid <= OCCUPIED)
        wall = grid > OCCUPIED
        edge = (grid < FREE) & dilate(unknown, 1.0) & ~dilate(wall, 2.0)
        left = set(map(tuple, np.argwhere(edge)))
        groups = []
        while left:
            stack = [left.pop()]
            group = []
            while stack:
                i, j = stack.pop()
                group.append((i, j))
                for a in (-1, 0, 1):
                    for b in (-1, 0, 1):
                        if (i + a, j + b) in left:
                            left.remove((i + a, j + b))
                            stack.append((i + a, j + b))
            if len(group) >= self.MIN_FRONTIER:
                groups += self._split(np.array(group))
        return groups

    def _split(self, group: np.ndarray) -> list[np.ndarray]:
        """In an open space the edge is one long ring around the craft, and its centre says nothing.
        Cut it into pieces. / 広い所では境目が機体を囲む 1 つの輪になり、その中心は行き先にならない。小さく分ける。"""
        pieces = []
        while len(group) >= self.MIN_FRONTIER:
            near = np.hypot(*(group - group[0]).T) < self.FRONTIER_SIZE / self.slam.cell
            if near.sum() >= self.MIN_FRONTIER:
                pieces.append(group[near])
            group = group[~near]
        return pieces

    def _choose_goal(self, t: float, pose) -> None:
        cost, parent = self._costs(pose, self.CLEARANCE)
        cell = self.slam.cell
        reachable = np.argwhere(np.isfinite(cost))
        points = self.slam.origin + (reachable + 0.5) * cell
        reach_cost = cost[reachable[:, 0], reachable[:, 1]] * cell
        home = np.hypot(*(points - self.slam.pose_at(self._start_time)[:2]).T)
        self._home_distance = float(reach_cost[int(np.argmin(home))])
        if self._revisit(t, reachable, points, reach_cost, parent):
            return
        visited = [self.slam.pose_at(v)[:2] for v in self._visited]
        groups = self._find_frontiers()
        self.frontiers = [self._point(piece.mean(axis=0)) for piece in groups]
        best, best_score = None, 0.0
        for piece, centre in zip(groups, self.frontiers):
            # Look at the edge from about 0.55 m away / 境目を約 0.55 m 手前から見る
            distance = np.hypot(*(points - centre).T)
            candidate = np.flatnonzero(distance < 0.9)
            if not len(candidate):
                continue
            total = reach_cost[candidate] + 1.5 * np.abs(distance[candidate] - 0.55)
            k = candidate[int(np.argmin(total))]
            seen_here = sum(np.hypot(*(v - points[k])) < 0.35 for v in visited)
            score = len(piece) / (0.8 + reach_cost[k]) / (1 + 4 * seen_here)
            if seen_here < 2 and score > best_score:
                best, best_score = tuple(reachable[k]), score
                self._look_at = centre
        if best is None:
            self._log(t, "行ける境目が無くなった。離陸地点へ戻る")
            self._go_home(t, pose)
            return
        self._set_path(best, parent)
        self.mode = "move"
        self._plan_time = t
        self._log(t, f"未知との境目 {len(groups)} か所から次の行き先を選ぶ")

    def _revisit(self, t: float, reachable, points, reach_cost, parent) -> bool:
        """Go to a known place nearby to close a loop, when the drift has had time to grow.
        ずれがたまる時間がたっていれば、近くの既知の場所へ寄ってループを閉じる。"""
        since = max([self._start_time] + [loop.t for loop in self.slam.loops] + [self._tried])
        if t - since < self.REVISIT_AFTER:
            return False
        for first, last in self.places:
            if t - last < self.REVISIT_AFTER:
                continue
            distance = np.hypot(*(points - self.slam.pose_at(first)[:2]).T)
            k = int(np.argmin(distance))
            if distance[k] < 0.15 and reach_cost[k] < self.REVISIT_DETOUR:
                self._tried = t
                self._look_at = None              # None = a full turn there / None は 1 回転の指示
                self._set_path(tuple(reachable[k]), parent)
                self.mode, self._plan_time = "move", t
                self._log(t, "前に来た場所へ寄って位置を確かめる")
                return True
        return False

    def _set_path(self, goal, parent) -> None:
        cells = [goal]
        while cells[-1] in parent:
            cells.append(parent[cells[-1]])
        self.path = np.array([self._point(c) for c in reversed(cells)])
        self.goal = self._point(goal)

    def _go_home(self, t: float, pose) -> None:
        for clearance in (self.CLEARANCE, 0.16):
            cost, parent = self._costs(pose, clearance)
            reachable = np.argwhere(np.isfinite(cost))
            points = self.slam.origin + (reachable + 0.5) * self.slam.cell
            distance = np.hypot(*(points - self.slam.pose_at(self._start_time)[:2]).T)
            k = int(np.argmin(distance))
            if distance[k] < 0.2:
                break
        self._set_path(tuple(reachable[k]), parent)
        self.mode = "return"
        self._plan_time = t

    # -- following the path / 経路に沿って飛ぶ -------------------------------------
    def _follow(self, t: float, pose, reading: float | None) -> str:
        if np.hypot(*(self.goal - pose[:2])) < (0.08 if self.mode == "return" else 0.15):
            if self.mode == "return":
                if self._landing_next:          # already compared here / 見比べは済んでいる
                    self.mode = "scan"
                    self._scan = []
                    return "rc 0 0 0 0"
                self._landing_next = True
                self._begin_scan(t)
                return "rc 0 0 0 0"
            self._begin_scan(t, self._look_at)
            return "rc 0 0 0 0"
        # New walls may have appeared: plan again every second / 新しい壁が見えることがあるので毎秒計画し直す
        if t - self._plan_time > 1.0:
            self._plan_time = t
            if not self._replan(t, pose):
                return "rc 0 0 0 0"
        ahead = self._target_point(pose)
        direction = math.atan2(ahead[1] - pose[1], ahead[0] - pose[0])
        look = direction + self.SWEEP * math.sin(2 * math.pi * t / 5.0)
        yaw_command = np.clip(1.8 * wrap(look - pose[2]) / YAW_RATE_FULL, -1, 1)
        off_path = wrap(pose[2] - direction)
        remaining = np.hypot(*(self.goal - pose[:2]))
        speed = min(self.CRUISE, 0.8 * remaining + 0.06)
        if reading is not None and abs(off_path) < math.radians(25) and reading < self.BRAKE:
            speed = 0.0
            self._blocked += 1
            if self._blocked > 45:          # about 1.5 s / 約 1.5 秒
                self._blocked = 0
                self._log(t, "前方が近い。見回して経路を選び直す")
                if self.mode == "return":
                    self._go_home(t, pose)
                else:
                    self._begin_scan(t)
                return "rc 0 0 0 0"
        elif abs(off_path) > math.radians(80):
            speed = 0.0                     # turn towards the path first / 先に経路の方を向く
        else:
            self._blocked = 0
        forward = speed * math.cos(off_path) / SPEED_FULL
        right = -speed * math.sin(off_path) / SPEED_FULL
        return f"rc {100 * right:.0f} {100 * forward:.0f} 0 {100 * yaw_command:.0f}"

    def _replan(self, t: float, pose) -> bool:
        if self.mode == "return":
            self._go_home(t, pose)
            return True
        cost, parent = self._costs(pose, self.CLEARANCE)
        goal = self._cell(self.goal)
        if not np.isfinite(cost[goal]):
            self._log(t, "経路が塞がった。見回して選び直す")
            self._begin_scan(t)
            return False
        self._set_path(goal, parent)
        return True

    def _target_point(self, pose) -> np.ndarray:
        """Point 0.3 m further along the path. / 経路上の 0.3 m 先の点。"""
        distance = np.hypot(*(self.path - pose[:2]).T)
        k = int(np.argmin(distance))
        return self.path[min(k + int(0.3 / self.slam.cell), len(self.path) - 1)]
