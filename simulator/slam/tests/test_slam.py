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

from simulator.slam.explorer import dilate  # noqa: E402
from simulator.slam.front_tof import LONG_RANGE, FrontTof, FrontTofConfig  # noqa: E402
from simulator.slam.grid_map import FREE, OCCUPIED, GridMap, wrap  # noqa: E402
from simulator.slam.loop_slam import LoopSlam  # noqa: E402
from simulator.slam.mission import MapDelta  # noqa: E402
from simulator.slam.server import PARTS, LiveFlight, export_site, make_server  # noqa: E402
from simulator.slam.sils_link import parse_state  # noqa: E402
from simulator.slam.terrain import TerrainMap  # noqa: E402
from simulator.slam.world import Box, World, read_plan, room_names  # noqa: E402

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


def fly_out_and_back(world_at_return: World, seed: int = 1) -> tuple:
    """A full turn, a 40 s trip along the room, and a full turn at the start again, while the odometry
    drifts. Returns the SLAM, its loop (or None) and the true poses.
    1 回転し、部屋の中を 40 秒動き、出発点でもう 1 回転する。その間オドメトリはずれていく。"""
    slam, sensor = LoopSlam((-2, 2, -2, 2)), FrontTof(square_room(), FrontTofConfig(), seed)
    returned, turn, trip = FrontTof(world_at_return, FrontTofConfig(), seed), 200, 1200
    true, loop = [], None
    for k in range(2 * turn + trip):
        t, travelled = k * 0.033, min(max((k - turn) / trip, 0.0), 1.0)
        out = math.sin(math.pi * travelled)
        x, y, yaw = -0.4 + 0.5 * out, -0.3 + 0.4 * out, wrap(2 * math.pi * k / turn)
        true.append((x, y, yaw))
        c, s, angle = math.cos(0.0015 * t), math.sin(0.0015 * t), 0.0015 * t
        odometry = (c * x - s * y + 0.005 * t, s * x + c * y - 0.004 * t, wrap(yaw + angle))
        slam.step(t, odometry, (sensor if k < turn + trip else returned).measure(np.array([x, y, 0.5]), rotation(yaw)))
        if k + 1 in (turn, 2 * turn + trip):
            loop = slam.finish_turn(t - (turn - 1) * 0.033, t)
    return slam, loop, np.array(true), odometry


def test_closing_a_loop_corrects_the_whole_path():
    slam, loop, true, odometry = fly_out_and_back(square_room())
    assert loop is not None and loop.certainty > slam.config.minimum_certainty
    start = slam.trajectory()[0]
    # The first pose is the origin of the map, so errors are counted from there / 誤差は最初の姿勢を基準に数える
    error = lambda path: np.hypot(*(np.asarray(path)[:, :2] - true[:, :2] - (start - true[0])[:2]).T)
    drifted, corrected = error(np.array(slam._odometry)), error(slam.trajectory())
    assert drifted[-1] > 0.25 and corrected[-1] < 0.4 * drifted[-1]
    assert corrected[len(true) // 2] < 0.7 * drifted[len(true) // 2]      # the middle of the trip too / 途中の経路も直る
    times, before, after = slam.last_correction
    assert len(times) == len(before) == len(after)
    assert np.allclose(after[0], before[0], atol=1e-3)                     # the start stays / 出発点は動かない


def test_a_place_that_looks_different_is_not_taken_for_the_start():
    boxes = [Box("a", 0.3, -0.3, 0.1, 3.0, 0, 2.4), Box("b", -0.4, 0.2, 3.0, 0.1, 0, 2.4), Box("c", -0.4, -0.7, 3.0, 0.1, 0, 2.4)]
    slam, loop, _, _ = fly_out_and_back(World("other", "Other", boxes, 2.4, (-1.5, 1.5, -1.5, 1.5)))
    assert loop is None and not slam.loops


def test_map_marks_wall_and_free_space():
    world = square_room()
    sensor, grid = FrontTof(world, QUIET), GridMap((-2, 2, -2, 2))
    for step in range(400):
        yaw = wrap(2 * math.pi * step / 200)
        grid.write((0.0, 0.0, yaw), sensor.measure(np.array([0, 0, 0.5]), rotation(yaw)))
    cell = lambda x, y: tuple(((np.array([x, y]) - grid.origin) / grid.config.cell).astype(int))
    assert grid.cells[cell(0.7, 0.0)] < FREE
    i, j = cell(1.5, 0.0)
    assert grid.cells[i - 1:i + 3, j].max() > OCCUPIED
    assert grid.cells[cell(1.9, 1.9)] == pytest.approx(0.0)
    before = grid.cells.copy()
    grid.write((0.0, 0.0, 0.0), math.nan)                                  # NaN = not to be mapped / 地図に使わない
    assert np.array_equal(before, grid.cells)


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


def recording_in(folder: Path, name: str) -> Path:
    path = folder / f"{name}.json"
    path.write_text(json.dumps([
        {"type": "header", "room": name, "title": name, "seed": 1, "about": "", "group": "standard",
         "room_bounds": [0, 1, 0, 1], "boxes": [], "outline": []},
        {"type": "frame", "slam": [0.1, 0.2, 0.3]},
        {"type": "summary", "completed": True, "map_slam": {"coverage": 0.9}, "position_final_slam_m": 0.1, "loops": 1}]))
    return path


def test_recordings_are_listed_and_served(tmp_path):
    first, second = recording_in(tmp_path, "one"), recording_in(tmp_path, "two")
    server = make_server(0, recordings=[first, second])
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        index = json.loads(fetch(server, "flights.json"))
        assert [entry["room"] for entry in index] == ["one", "two"]
        assert fetch(server, index[1]["file"]) == second.read_bytes()
    finally:
        server.shutdown()
        server.server_close()


def test_export_is_complete(tmp_path):
    export_site([recording_in(tmp_path, "one"), recording_in(tmp_path, "two")], tmp_path / "site")
    page = (tmp_path / "site" / "index.html").read_text(encoding="utf-8")
    assert "app.js" in page and (tmp_path / "site" / "app.js").exists()
    assert (tmp_path / "site" / "vendor" / "three" / "addons").is_dir()
    assert set(json.loads((tmp_path / "site" / "meshes.json").read_text())) == set(PARTS)
    for entry in json.loads((tmp_path / "site" / "flights.json").read_text(encoding="utf-8")):
        assert (tmp_path / "site" / entry["file"]).exists()


def test_plan_is_read_as_seen_from_above():
    size, start, solids, edges = read_plan("""
        ####
        #..#
        #S.#
        ####""", 0.5)
    assert size == (2.0, 2.0) and start == (0.75, 0.75)
    assert sum(sx * sy for _, _, sx, sy in solids) == pytest.approx(12 * 0.25)
    assert sum(abs(x2 - x1) + abs(y2 - y1) for x1, y1, x2, y2 in edges) == pytest.approx(4.0)


@pytest.mark.parametrize("name", room_names())
def test_every_room_can_be_flown(name):
    """The take-off point is clear, and the craft can reach nearly all of the floor.
    離陸地点が空いていて、床のほぼ全てに機体が行けること。"""
    world, cell = World.load(name), 0.05
    x0, x1, y0, y1 = world.bounds
    xs, ys = np.arange(x0 + cell / 2, x1, cell), np.arange(y0 + cell / 2, y1, cell)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    blocked = np.pad(~world.inside(gx, gy) | world.occupancy(xs, ys, 0.5), 1, constant_values=True)
    room = ~dilate(blocked, 0.24 / cell)
    todo, seen = [(int(-x0 / cell) + 1, int(-y0 / cell) + 1)], np.zeros_like(room)
    assert room[todo[0]]
    seen[todo[0]] = True
    while todo:
        i, j = todo.pop()
        for k, m in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if room[k, m] and not seen[k, m]:
                seen[k, m] = True
                todo.append((k, m))
    assert seen.sum() > 0.95 * room.sum()
    assert world.about and world.title_ja and world.group in ("standard", "complex", "hard")


def test_tracking_fixes_what_the_walls_show_and_no_more():
    """In a plain corridor the sideways error is reduced; the distance along it cannot be known and is left alone.
    まっすぐな廊下では横のずれは減る。進んだ距離のずれは分からないので、手を付けない。"""
    corridor = World("corridor", "Corridor", [Box("a", 0, 0.75, 40, 0.1, 0, 2.4), Box("b", 0, -0.75, 40, 0.1, 0, 2.4)],
                     2.4, (-20, 20, -0.7, 0.7))
    slam, sensor = LoopSlam((-2, 8, -2, 2)), FrontTof(corridor, FrontTofConfig(), 1)
    for k in range(1200):
        t = k * 0.033
        x, yaw = 0.12 * t, wrap(math.radians(80) * math.sin(1.2 * t))
        reading = sensor.measure(np.array([x, 0.0, 0.5]), rotation(yaw))
        slam.step(t, (x, 0.008 * t, yaw), reading)
    assert abs(slam.pose[1]) < 0.75 * 0.008 * t
    assert slam.pose[0] == pytest.approx(0.12 * t, abs=0.1)
    assert not slam.loops
