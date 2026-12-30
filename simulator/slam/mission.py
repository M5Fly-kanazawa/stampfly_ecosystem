"""One simulated SLAM flight: SILS firmware + ToF model + SLAM + exploration, recorded for the dashboard.
模擬の SLAM 飛行 1 回: SILS のファーム、ToF のモデル、SLAM、自動探索。ダッシュボード用に記録する。
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from .explorer import Explorer
from .front_tof import DEFAULT, FrontTof, FrontTofConfig
from .grid_map import FREE, OCCUPIED, GridMap, MapConfig, wrap
from .loop_slam import Loop, LoopConfig, LoopSlam
from .sils_link import FLIGHT_STATES, SilsLink, State, quaternion_to_matrix
from .terrain import TerrainMap
from .world import World

FLYING, LANDING = FLIGHT_STATES.index("FLYING"), FLIGHT_STATES.index("LANDING")
FORMAT_VERSION = 3


@dataclass(frozen=True)
class MissionConfig:
    room: str = "apartment"
    seed: int = 1
    noise: str = "n1"             # SILS sensor noise level / SILS のセンサ雑音の段階
    tof: FrontTofConfig = DEFAULT
    slam: LoopConfig = LoopConfig()
    time_limit: float = 240.0     # exploration time before returning [s] / 探索の制限時間


class MapDelta:
    """Sends only the cells of a map that changed level. / 地図のうち段階が変わった格子だけを送る。
    Levels / 段階: 0 unknown, 1 probably free, 2 free, 3 probably occupied, 4 occupied."""

    def __init__(self, shape):
        self._sent = np.zeros(shape, dtype=np.int8)

    def update(self, log_odds: np.ndarray) -> list[int]:
        level = np.zeros(log_odds.shape, dtype=np.int8)
        level[log_odds < -0.15] = 1
        level[log_odds < FREE] = 2
        level[log_odds > 0.2] = 3
        level[log_odds > OCCUPIED] = 4
        changed = np.flatnonzero(level != self._sent)
        self._sent = level
        # One integer per cell: index * 5 + level / 格子 1 つを整数 1 つで表す: 番号 × 5 + 段階
        return (changed * 5 + level.ravel()[changed]).tolist()


def encode(record: dict) -> str:
    return json.dumps(record, ensure_ascii=False, separators=(",", ":"))


def _round(values, digits=3) -> list[float]:
    return [round(float(v), digits) for v in values]


class Mission:
    """Runs the flight. `on_message` receives every record as it happens, for the live dashboard.
    飛行を実行する。on_message は、ライブ表示用に記録を発生の都度受け取る。"""

    FRAME_EVERY = 3        # sensor periods per dashboard frame (10 Hz) / ダッシュボード 1 コマの周期数
    MAP_EVERY = 12         # sensor periods per map update / 地図の更新の周期数

    def __init__(self, config: MissionConfig, emulator: Path, on_message=None):
        self.config = config
        self.emulator = emulator
        self.world = World.load(config.room)
        self.records: list[dict] = []
        self._on_message = on_message or (lambda record: None)

    def _emit(self, record: dict) -> None:
        self.records.append(record)
        self._on_message(record)

    def run(self) -> dict:
        cfg, world = self.config, self.world
        x0, x1, y0, y1 = world.bounds
        # The map is larger than the room: the SLAM side does not know the room size.
        # 地図は部屋より大きくとる: SLAM 側は部屋の大きさを知らない。
        margin = 0.6
        bounds = (x0 - margin, x1 + margin, y0 - margin, y1 + margin)
        map_config = MapConfig(fov_deg=cfg.tof.fov_deg, max_range=cfg.tof.max_range, mount_forward=cfg.tof.mount_forward)
        self.slam = LoopSlam(bounds, map_config, cfg.slam)
        # The same mapping without correction, to show what SLAM adds.
        # 補正なしで同じ地図作成をしたもの。SLAM の効果を示すため。
        self.dead_reckoning = GridMap(bounds, map_config)
        self.terrain = TerrainMap(bounds, map_config.cell)
        self.explorer = Explorer(self.slam, cfg.time_limit)
        sensor = FrontTof(world, cfg.tof, cfg.seed + 100)
        self._emit(self._header(bounds, map_config))
        self._history: list[tuple] = []
        slam_ms = deque(maxlen=30)
        self._maps = MapDelta(self.slam.shape), MapDelta(self.slam.shape)
        delayed: deque = deque()
        delay_steps = round(cfg.tof.delay_s / 0.033)
        phase, step, sent_events, sent_path, last_command = "boot", 0, 0, None, 0.0
        wall_start = time.time()

        with SilsLink(world, self.emulator, cfg.noise, cfg.seed, duration_s=cfg.time_limit + 120) as link:
            while (state := link.receive()) is not None:
                commands: list[str] = []
                flying = state.flight_state == FLYING
                reading = sensor.measure(state.true_position, quaternion_to_matrix(state.true_quaternion))
                delayed.append(reading)
                reading = delayed.popleft() if len(delayed) > delay_steps else None
                if phase == "boot" and state.t > 6.0:       # still calibration done / 静止校正の完了後
                    commands, phase = ["command", "takeoff"], "takeoff"
                    self._emit({"type": "event", "t": round(state.t, 2), "text": "離陸"})
                elif phase == "takeoff" and flying:
                    phase = "explore"
                if state.t > 5.0:
                    started = time.perf_counter()
                    pose = (state.position[0], state.position[1], state.yaw)
                    mapping = phase in ("explore", "landing") and flying
                    self.slam.step(state.t, pose, reading, mapping)
                    if mapping:
                        self.dead_reckoning.write(pose, reading)
                    best = self.slam.pose
                    w, x, y, z = state.quaternion
                    tilt = 1 - 2 * (x * x + y * y)
                    if state.flight_state in (FLYING, LANDING):
                        self.terrain.step(best[0], best[1], state.bottom_range, tilt)
                    slam_ms.append(1000 * (time.perf_counter() - started))
                    if self.explorer.finished_turn:
                        self._emit_maps(state.t)
                        started = time.perf_counter()
                        loop = self.slam.finish_turn(*self.explorer.finished_turn)
                        self.explorer.finished_turn = None
                        if loop:
                            self._emit_loop(loop, time.perf_counter() - started)
                            self._emit_maps(state.t)
                            best = self.slam.pose
                    self._history.append((state.t, *state.true_position, state.true_yaw, *pose, *best, mapping,
                                          np.nan if reading is None else reading))
                if phase == "explore" and flying:
                    command = self.explorer.step(state.t, reading, state.battery)
                    if command == "land":
                        phase = "landing"
                        commands = ["rc 0 0 0 0", "land"]
                    elif state.t - last_command > 0.09:
                        commands, last_command = [command], state.t
                fallen = phase == "explore" and self._has_fallen(state, tilt)
                link.send(state, commands)

                # -- records for the dashboard / ダッシュボード用の記録
                for t, text in self.explorer.events[sent_events:]:
                    self._emit({"type": "event", "t": t, "text": text})
                sent_events = len(self.explorer.events)
                if self.explorer.path is not sent_path:
                    sent_path = self.explorer.path
                    self._emit({"type": "path", "t": round(state.t, 2),
                                "path": [_round(p, 2) for p in sent_path[::3]] + [_round(p, 2) for p in sent_path[-1:]],
                                "frontiers": [_round(p, 2) for p in self.explorer.frontiers]})
                if step % self.FRAME_EVERY == 0 and state.t > 5.0:
                    self._emit(self._frame(state, reading, phase, float(np.mean(slam_ms or [0]))))
                elif reading is not None and phase == "explore":
                    # Readings between frames, so that none is missing on screen / コマの間の読みも画面に残す
                    b = self.slam.pose
                    self._emit({"type": "hit", "t": round(state.t, 2), "front": round(reading, 3), "slam": _round(b),
                                "est": _round((*state.position[:2], state.yaw)), "h": round(self.terrain.craft_height, 3)})
                if step % self.MAP_EVERY == 0 and phase != "boot":
                    self._emit_maps(state.t)
                step += 1
                if phase == "landing" and FLIGHT_STATES[state.flight_state] in ("IDLE_GROUND", "ARMED_GROUND"):
                    self._emit({"type": "event", "t": round(state.t, 2), "text": "着陸した"})
                    break
                if fallen:
                    self._emit({"type": "event", "t": round(state.t, 2), "text": "壁などに触れて落ちた。飛行を終える"})
                    break
        self.emulator_log = link.log_text
        summary = self.summarize()
        summary["wall_seconds"] = round(time.time() - wall_start, 1)
        summary["completed"] = phase == "landing"
        self._emit({"type": "summary", **summary})
        return summary

    @staticmethod
    def _has_fallen(state: State, tilt: float) -> bool:
        """Upside down, or on the ground without having been told to land. / 裏返った、または指示なしに地上にいる。"""
        return tilt < 0.3 or FLIGHT_STATES[state.flight_state] in ("IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "ERROR")

    def _emit_maps(self, t: float) -> None:
        self._emit({"type": "map", "t": round(t, 2), "slam": self._maps[0].update(self.slam.best_map),
                    "raw": self._maps[1].update(self.dead_reckoning.cells)})

    def _emit_loop(self, loop: Loop, seconds: float) -> None:
        """The correction as poses of the path nodes before and after. / 補正を、経路の節点の前後の姿勢で表す。"""
        times, before, after = self.slam.last_correction
        self._emit({"type": "loop", "t": round(loop.t, 2), "then": round(loop.t_then, 2),
                    "now": round(float(times[loop.now]), 2), "shift": round(loop.shift, 3), "turn": round(loop.turn, 4),
                    "score": round(loop.score, 2), "seconds": round(seconds, 2), "times": _round(times, 2),
                    "before": [_round(p, 4) for p in before], "after": [_round(p, 4) for p in after]})
        self._emit({"type": "event", "t": round(loop.t, 2),
                    "text": f"ループを閉じた。位置を {loop.shift:.2f} m、向きを {math.degrees(abs(loop.turn)):.1f}° 直した"})

    def _header(self, bounds, map_config) -> dict:
        return {
            "type": "header", "version": FORMAT_VERSION, "room": self.world.name, "title": self.world.title_ja,
            "about": self.world.about, "group": self.world.group, "outline": [_round(e) for e in self.world.outline],
            "seed": self.config.seed, "noise": self.config.noise, "ceiling": self.world.ceiling,
            "room_bounds": _round(self.world.bounds), "boxes": [
                {k: (round(v, 4) if isinstance(v, float) else v) for k, v in b.as_dict().items()} for b in self.world.boxes],
            "grid": {"origin": _round((bounds[0], bounds[2])), "cell": map_config.cell, "shape": list(self.slam.shape)},
            "floor_area": round(float(self._open_floor(0.5).sum()) * map_config.cell ** 2, 1),
            "tof": {"fov_deg": self.config.tof.fov_deg, "max_range": self.config.tof.max_range,
                    "mount_forward": self.config.tof.mount_forward},
        }

    def _frame(self, state: State, reading, phase: str, slam_ms: float) -> dict:
        w, x, y, z = state.quaternion
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        return {
            "type": "frame", "t": round(state.t, 2), "phase": phase if phase != "explore" else self.explorer.mode,
            "state": FLIGHT_STATES[state.flight_state],
            "true": _round((*state.true_position, state.true_yaw)), "est": _round((*state.position, state.yaw)),
            "slam": _round(self.slam.pose), "roll": round(roll, 4), "pitch": round(pitch, 4),
            "speed": round(float(np.hypot(*state.velocity[:2])), 3),
            "front": None if reading is None else round(reading, 3),
            "bottom": None if state.bottom_range is None else round(state.bottom_range, 3),
            "h": round(self.terrain.craft_height, 3), "surface": round(self.terrain.surface, 3),
            "battery": round(state.battery, 3), "duty": _round(state.duty, 2),
            "slam_ms": round(slam_ms, 2),
        }

    # -- scoring / 採点 ---------------------------------------------------------
    def summarize(self) -> dict:
        """Errors against the truth, which the SLAM side never sees. / 真値に対する誤差（SLAM 側は真値を見ない）。"""
        h = np.array(self._history, dtype=float)
        smoothed = self.slam.trajectory()
        used = h[:, 11] > 0.5
        true, est, slam = h[used, 1:3], h[used, 5:7], h[used, 8:10]
        rms = lambda a: round(float(np.sqrt((np.hypot(*(a - true).T) ** 2).mean())), 3)
        yaw = lambda a: round(math.degrees(float(np.sqrt((wrap(a - h[used, 4]) ** 2).mean()))), 2)
        travelled = float(np.hypot(*np.diff(true, axis=0).T).sum())
        return {
            "flight_seconds": round(float(h[used, 0][-1] - h[used, 0][0]), 1), "distance_m": round(travelled, 1),
            "position_rms_estimate_m": rms(est), "position_rms_slam_m": rms(slam),
            "position_rms_slam_smoothed_m": rms(smoothed[used, :2]),
            "position_final_estimate_m": round(float(np.hypot(*(est - true)[-1])), 3),
            "position_final_slam_m": round(float(np.hypot(*(slam - true)[-1])), 3),
            "yaw_rms_estimate_deg": yaw(h[used, 7]), "yaw_rms_slam_deg": yaw(h[used, 10]),
            "map_slam": self.score_map(self.slam.best_map), "map_estimate": self.score_map(self.dead_reckoning.cells),
            "loops": len(self.slam.loops), "readings": int(np.isfinite(h[used, 12]).sum()),
        }

    def _open_floor(self, height: float) -> np.ndarray:
        """Cells inside the room with nothing in them at this height. / この高さで何も無い、部屋の中の格子。"""
        (nx, ny), cell = self.slam.shape, self.slam.cell
        xs = self.slam.origin[0] + (np.arange(nx) + 0.5) * cell
        ys = self.slam.origin[1] + (np.arange(ny) + 0.5) * cell
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        return self.world.inside(gx, gy) & ~self.world.occupancy(xs, ys, height)

    def score_map(self, grid: np.ndarray, height: float = 0.5) -> dict:
        """Wall error: distance from each occupied cell to the nearest real surface at flight height.
        Coverage: share of the open floor that the map marks free.
        壁の誤差: 障害物の格子から、飛行高度の実際の面までの距離。網羅率: 空いた床のうち地図が空きとした割合。"""
        cell = self.slam.cell
        walls = np.argwhere(grid > OCCUPIED)
        if not len(walls):
            return {"wall_error_median_m": None, "wall_within_10cm": 0.0, "coverage": 0.0}
        points = self.slam.origin + (walls + 0.5) * cell
        distance = np.array([self._surface_distance(px, py, height) for px, py in points])
        open_floor = self._open_floor(height)
        return {"wall_error_median_m": round(float(np.median(distance)), 3),
                "wall_within_10cm": round(float((distance <= 0.10).mean()), 3),
                "coverage": round(float((grid < FREE)[open_floor].mean()), 3)}

    def _surface_distance(self, x: float, y: float, height: float) -> float:
        best = math.inf
        for b in self.world.boxes:
            if not b.z_min <= height <= b.z_max:
                continue
            dx, dy = x - b.x, y - b.y
            qx = abs(dx * math.cos(b.yaw) + dy * math.sin(b.yaw)) - b.size_x / 2
            qy = abs(-dx * math.sin(b.yaw) + dy * math.cos(b.yaw)) - b.size_y / 2
            outside = math.hypot(max(qx, 0), max(qy, 0))
            best = min(best, outside if outside > 0 else -max(qx, qy))
        return best

    def save(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            # One JSON array with a record per line / 1 行 1 記録の JSON 配列
            f.write("[\n" + ",\n".join(encode(record) for record in self.records) + "\n]\n")
        return path
