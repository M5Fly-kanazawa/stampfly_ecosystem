"""Checks of the SLAM package that need no emulator binary.
エミュレータの実行ファイルが要らない範囲の、SLAM パッケージの試験。

Run / 実行: python -m pytest simulator/slam/tests -q
"""

import json
import math
import sys
import threading
import urllib.request
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from simulator.slam.front_tof import LONG_RANGE, FrontTof, FrontTofConfig  # noqa: E402
from simulator.slam.grid_slam import FREE, OCCUPIED, GridSlam, SlamConfig  # noqa: E402
from simulator.slam.mission import MapDelta  # noqa: E402
from simulator.slam.server import PARTS, LiveFlight, export_site, make_server  # noqa: E402
from simulator.slam.sils_link import parse_state  # noqa: E402
from simulator.slam.terrain import TerrainMap  # noqa: E402
from simulator.slam.world import Box, World  # noqa: E402

QUIET = FrontTofConfig(noise_base=0.0, noise_slope=0.0, dropout=0.0)


def rotation(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def square_room(half: float = 1.5) -> World:
    wall, height = 0.1, 2.4
    offset = half + wall / 2
    boxes = [Box("north", offset, 0, wall, 2 * half + 0.2, 0, height), Box("south", -offset, 0, wall, 2 * half + 0.2, 0, height),
             Box("east", 0, offset, 2 * half + 0.2, wall, 0, height), Box("west", 0, -offset, 2 * half + 0.2, wall, 0, height),
             Box("crate", 0.9, 0.9, 0.4, 0.4, 0, height)]
    return World("square", "Square", boxes, height, (-half, half, -half, half))


def test_raycast_hits_the_nearest_surface():
    distance, _ = square_room().raycast(np.array([0.0, 0.0, 0.5]), np.array([[1.0, 0, 0], [0, 0, -1.0]]))
    assert distance == pytest.approx([1.5, 0.5])


def test_front_tof_reads_the_wall_and_stops_at_its_range():
    world, position = square_room(), np.array([0.0, 0.0, 0.8])
    facing = FrontTof(world, QUIET).measure(position, rotation(0.0))
    assert facing == pytest.approx(1.5 - QUIET.mount_forward, abs=0.05)
    assert FrontTof(square_room(2.2), QUIET).measure(position, rotation(0.0)) is None
    assert FrontTof(square_room(2.2), LONG_RANGE).measure(position, rotation(0.0)) is not None


def test_front_tof_reads_short_on_a_slanted_wall():
    # The cone meets the near side of the wall first / 円すいは壁の近い側に先に当たる
    world, position, yaw = square_room(1.0), np.array([0.0, 0.0, 0.8]), math.radians(-30)
    along_axis = 1.0 / math.cos(yaw)
    assert FrontTof(world, QUIET).measure(position, rotation(yaw)) < along_axis - 0.05


def test_slam_beats_drifting_odometry():
    """A craft circles in a room while its odometry drifts; SLAM must pull the error down.
    部屋を回る機体の推定位置がずれていくとき、SLAM がずれを減らすこと。"""
    world, errors = square_room(), []
    for seed in (1, 2, 3):
        sensor = FrontTof(world, FrontTofConfig(), seed)
        slam = GridSlam((-2, 2, -2, 2), SlamConfig(particles=60, seed=seed))
        for step in range(1500):
            t = step * 0.033
            x, y = 0.45 * math.sin(0.25 * t), 0.45 * math.cos(0.25 * t) - 0.45
            yaw = 0.8 * t
            drifted = (x + 0.012 * t, y - 0.008 * t, (yaw + math.pi) % (2 * math.pi) - math.pi)
            slam.step(t, drifted, sensor.measure(np.array([x, y, 0.5]), rotation(yaw)))
        errors.append(np.hypot(slam.estimate[0] - x, slam.estimate[1] - y))
    drift = math.hypot(0.012 * t, 0.008 * t)
    assert np.median(errors) < 0.5 * drift, (errors, drift)


def test_map_marks_wall_and_free_space():
    world = square_room()
    sensor, slam = FrontTof(world, QUIET), GridSlam((-2, 2, -2, 2), SlamConfig(particles=1))
    for step in range(400):
        yaw = 2 * math.pi * step / 200
        slam.step(step * 0.033, (0.0, 0.0, (yaw + math.pi) % (2 * math.pi) - math.pi),
                  sensor.measure(np.array([0, 0, 0.5]), rotation(yaw)))
    cell = lambda x, y: tuple(((np.array([x, y]) - slam.origin) / slam.config.cell).astype(int))
    assert slam.best_map[cell(0.7, 0.0)] < FREE
    i, j = cell(1.5, 0.0)
    assert slam.best_map[i - 1:i + 3, j].max() > OCCUPIED
    assert slam.best_map[cell(1.9, 1.9)] == pytest.approx(0.0)


def test_terrain_steps_up_and_back_down():
    terrain = TerrainMap((-2, 2, -2, 2), 0.05)
    heights = [0.5] * 30 + [0.28] * 30 + [0.5] * 30
    seen = []
    for k, bottom in enumerate(heights):
        terrain.step(-1 + k * 0.02, 0.0, bottom, 1.0)
        seen.append((terrain.surface, terrain.craft_height))
    assert seen[45] == pytest.approx((0.22, 0.5), abs=0.03)
    assert seen[-1] == pytest.approx((0.0, 0.5), abs=0.03)


def test_map_delta_rebuilds_the_map():
    rng, shape = np.random.default_rng(1), (7, 9)
    delta, rebuilt = MapDelta(shape), np.zeros(63, int)
    for _ in range(4):
        grid = rng.choice([0.0, 2 * FREE, 2 * OCCUPIED], shape)
        for code in delta.update(grid):
            rebuilt[code // 5] = code % 5
    assert np.array_equal(rebuilt.reshape(shape) == 4, grid > OCCUPIED)
    assert np.array_equal(rebuilt.reshape(shape) == 2, grid < FREE)


def test_state_line_with_wrong_length_is_refused():
    with pytest.raises(ValueError):
        parse_state("S 1 2 3")


def fetch(server, path: str) -> bytes:
    with urllib.request.urlopen(f"http://127.0.0.1:{server.server_port}/{path}", timeout=5) as response:
        return response.read()


def test_server_serves_page_live_records_and_nothing_else(tmp_path):
    live = LiveFlight()
    server = make_server(0, live=live)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        assert b"<html" in fetch(server, "")
        assert json.loads(fetch(server, "mode.json")) == {"live": True}
        assert fetch(server, "vendor/three/three.module.min.js")
        assert set(json.loads(fetch(server, "meshes.json"))) == set(PARTS)
        for outside in ("../server.py", "vendor/three/../../../../../../CLAUDE.md", "%2e%2e/server.py"):
            with pytest.raises(urllib.error.HTTPError):
                fetch(server, outside)
        live.add({"type": "event", "t": 1.0, "text": "離陸"})
        live.finish()
        line = fetch(server, "live").decode().strip()
        assert json.loads(line.removeprefix("data: "))[0]["text"] == "離陸"
    finally:
        server.shutdown()
        server.server_close()


def test_export_is_complete(tmp_path):
    recording = tmp_path / "flight.json"
    recording.write_text("[]")
    export_site(recording, tmp_path / "site")
    page = (tmp_path / "site" / "index.html").read_text(encoding="utf-8")
    assert "app.js" in page and (tmp_path / "site" / "app.js").exists()
    assert (tmp_path / "site" / "vendor" / "three" / "addons").is_dir()
    assert set(json.loads((tmp_path / "site" / "meshes.json").read_text())) == set(PARTS)
