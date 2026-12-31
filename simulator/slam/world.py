"""Room model: boxes, ray casting, and export to the SILS MuJoCo model.
部屋のモデル: 箱の集まり、光線と箱の交差計算、SILS の MuJoCo モデルへの書き出し。

Frame / 座標系: origin at the take-off point, x = the heading at boot, y = to its right,
z = height above the floor (up). Yaw is clockwise seen from above. This is the horizontal
frame the firmware estimates in.
原点は離陸地点、x = 起動時の機首の向き、y = その右、z = 床からの高さ（上向き）。ヨーは上から見て
時計回りが正。ファームが推定に使う水平面の座標系と同じ。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

ROOMS_DIR = Path(__file__).resolve().parent / "rooms"


@dataclass(frozen=True)
class Box:
    """Upright box, turned by `yaw` about the vertical. / 鉛直軸まわりに yaw 回した直方体。"""

    name: str
    x: float
    y: float
    size_x: float
    size_y: float
    z_min: float
    z_max: float
    yaw: float = 0.0
    kind: str = "wall"

    def as_dict(self) -> dict:
        return {key: getattr(self, key) for key in self.__dataclass_fields__}


def room_names() -> list[str]:
    return sorted(p.stem for p in ROOMS_DIR.glob("*.yaml"))


def read_plan(text: str, cell: float) -> tuple:
    """A floor plan drawn with characters: '#' solid, 'S' take-off point, anything else open. The top
    line is the far end (largest x), so it looks as the room does from above with the craft heading up.
    Returns the size, the start, the solid part as few rectangles (x, y, size_x, size_y), and its edges.
    文字で描いた平面図: '#' は岩や壁、'S' は離陸地点、ほかは空き。一番上の行が奥（x が最大）なので、
    機首を上にして真上から見た形になる。大きさ、離陸地点、岩を少数の長方形にしたもの、その縁を返す。"""
    rows = text.split()[::-1]
    solid = np.array([[c == "#" for c in row] for row in rows])
    start = next(((i + 0.5) * cell, (row.index("S") + 0.5) * cell) for i, row in enumerate(rows) if "S" in row)
    nx, ny = solid.shape
    left, solids = solid.copy(), []
    for i in range(nx):
        for j in range(ny):
            if not left[i, j]:
                continue
            b = j
            while b < ny and left[i, b]:
                b += 1
            a = i
            while a < nx and left[a, j:b].all():
                a += 1
            left[i:a, j:b] = False
            solids.append(((i + a) / 2 * cell, (j + b) / 2 * cell, (a - i) * cell, (b - j) * cell))
    edges = []
    for flip in (False, True):                 # edges along y, then along x / y に沿う縁、x に沿う縁
        s = solid.T if flip else solid
        for i in range(1, s.shape[0]):
            change = np.concatenate([[False], s[i] != s[i - 1], [False]])
            for b, e in np.flatnonzero(change[1:] != change[:-1]).reshape(-1, 2):
                edges.append([b * cell, i * cell, e * cell, i * cell] if flip else [i * cell, b * cell, i * cell, e * cell])
    return (nx * cell, ny * cell), start, solids, edges


class World:
    """A room: walls and furniture as boxes, plus the floor and the ceiling.
    部屋: 壁と家具（箱）、床、天井。"""

    def __init__(self, name: str, title: str, boxes: list[Box], ceiling: float, bounds: tuple,
                 title_ja: str = "", about: str = "", group: str = "standard", radius: float | None = None, outline: list | None = None):
        self.name = name
        self.title = title
        self.boxes = boxes
        self.ceiling = ceiling
        self.bounds = bounds  # (x_min, x_max, y_min, y_max)
        self.title_ja, self.about, self.group = title_ja or title, about, group
        self.radius = radius            # of a round room, centred in the bounds / 丸い部屋の半径。中心は範囲の中央
        self.outline = outline or []    # edges of the solid part of a plan [x1, y1, x2, y2] / 平面図の岩の縁
        self._center = np.array([[b.x, b.y, (b.z_min + b.z_max) / 2] for b in boxes])
        self._half = np.array([[b.size_x / 2, b.size_y / 2, (b.z_max - b.z_min) / 2] for b in boxes])
        self._cos = np.array([math.cos(b.yaw) for b in boxes])
        self._sin = np.array([math.sin(b.yaw) for b in boxes])

    # -- loading / 読み込み ---------------------------------------------------
    @classmethod
    def load(cls, name_or_path: str) -> "World":
        """Load rooms/<name>.yaml (or a path). Positions in the file are relative to the room
        corner; they are shifted so that the take-off point becomes the origin.
        rooms/<名前>.yaml（またはパス）を読む。ファイルの位置は部屋の角が基準なので、離陸地点が
        原点になるようにずらす。"""
        path = Path(name_or_path)
        if not path.exists():
            path = ROOMS_DIR / f"{name_or_path}.yaml"
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        ceiling, t = float(data["ceiling"]), float(data.get("wall_thickness", 0.1))
        radius, outline = data.get("radius"), []
        if "plan" in data:
            (size_x, size_y), (start_x, start_y), solids, edges = read_plan(data["plan"], float(data["plan_cell"]))
            boxes = [Box(f"rock {k}", x - start_x, y - start_y, sx, sy, 0.0, ceiling, kind="rock")
                     for k, (x, y, sx, sy) in enumerate(solids)]
            outline = [[x1 - start_x, y1 - start_y, x2 - start_x, y2 - start_y] for x1, y1, x2, y2 in edges]
        elif radius:
            size_x = size_y = 2 * radius
            start_x, start_y = data["start"]
            boxes = [Box(f"arc {k}", radius + (radius + t / 2) * math.cos(a) - start_x,
                         radius + (radius + t / 2) * math.sin(a) - start_y,
                         t, 2 * (radius + t) * math.tan(math.pi / 36), 0.0, ceiling, a)
                     for k, a in enumerate(np.arange(36) * math.pi / 18)]
        else:
            size_x, size_y = data["size"]
            start_x, start_y = data["start"]
            raw = [
                ("south wall", -t / 2, size_y / 2, t, size_y + 2 * t),
                ("north wall", size_x + t / 2, size_y / 2, t, size_y + 2 * t),
                ("west wall", size_x / 2, -t / 2, size_x, t),
                ("east wall", size_x / 2, size_y + t / 2, size_x, t),
            ]
            boxes = [Box(n, x - start_x, y - start_y, sx, sy, 0.0, ceiling) for n, x, y, sx, sy in raw]
        for k, (x1, y1, x2, y2) in enumerate(data.get("walls", [])):   # straight inner walls / まっすぐな内壁
            boxes.append(Box(f"wall {k}", (x1 + x2) / 2 - start_x, (y1 + y2) / 2 - start_y,
                             abs(x2 - x1) + t, abs(y2 - y1) + t, 0.0, ceiling))
        for item in data.get("boxes", []):
            z_min, z_max = item.get("z", [0.0, ceiling])
            boxes.append(Box(
                item["name"], item["at"][0] - start_x, item["at"][1] - start_y,
                item["size"][0], item["size"][1], z_min, z_max,
                math.radians(item.get("yaw_deg", 0.0)), item.get("kind", "wall")))
        bounds = (-start_x, size_x - start_x, -start_y, size_y - start_y)
        return cls(path.stem, data.get("title", path.stem), boxes, ceiling, bounds,
                   data.get("title_ja", ""), data.get("about", ""), data.get("group", "standard"), radius, outline)

    def inside(self, gx: np.ndarray, gy: np.ndarray) -> np.ndarray:
        """True for points within the outer walls. / 外壁の内側の点が True。"""
        x0, x1, y0, y1 = self.bounds
        if self.radius:
            return np.hypot(gx - (x0 + x1) / 2, gy - (y0 + y1) / 2) < self.radius
        return (gx > x0) & (gx < x1) & (gy > y0) & (gy < y1)

    # -- geometry / 幾何 ------------------------------------------------------
    def raycast(self, origin: np.ndarray, directions: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Distance to the first surface, and |cos| of the angle of incidence, for unit
        directions (N, 3) from one origin (x, y, z).
        1 点から単位方向ベクトル (N, 3) を飛ばし、最初の面までの距離と入射角の |cos| を返す。"""
        d = directions[:, None, :]                       # (N, 1, 3)
        rel = origin[None, :] - self._center             # (M, 3)
        local_o = np.stack([rel[:, 0] * self._cos + rel[:, 1] * self._sin,
                            -rel[:, 0] * self._sin + rel[:, 1] * self._cos, rel[:, 2]], axis=1)
        local_d = np.stack([d[..., 0] * self._cos + d[..., 1] * self._sin,
                            -d[..., 0] * self._sin + d[..., 1] * self._cos,
                            np.broadcast_to(d[..., 2], (len(directions), len(self.boxes)))], axis=2)
        safe = np.where(np.abs(local_d) < 1e-9, 1e-9, local_d)
        t1 = (-self._half - local_o) / safe
        t2 = (self._half - local_o) / safe
        near = np.minimum(t1, t2)
        enter = near.max(axis=2)
        leave = np.maximum(t1, t2).min(axis=2)
        hit = (enter <= leave) & (enter > 0)
        dist = np.where(hit, enter, np.inf)
        first = dist.argmin(axis=1)
        rows = np.arange(len(directions))
        best = dist[rows, first]
        axis = near[rows, first].argmax(axis=1)
        cosine = np.abs(local_d[rows, first, axis])
        # Floor and ceiling / 床と天井
        dz = directions[:, 2]
        plane = np.where(dz < -1e-9, -origin[2] / np.minimum(dz, -1e-9),
                         np.where(dz > 1e-9, (self.ceiling - origin[2]) / np.maximum(dz, 1e-9), np.inf))
        use_plane = plane < best
        return np.where(use_plane, plane, best), np.where(use_plane, np.abs(dz), cosine)

    def surface_under(self, x: float, y: float, z: float):
        """The highest box under the craft, or None (floor). / 機体の下の最も高い箱。無ければ None（床）。"""
        best = None
        for box in self.boxes:
            dx, dy = x - box.x, y - box.y
            lx = dx * math.cos(box.yaw) + dy * math.sin(box.yaw)
            ly = -dx * math.sin(box.yaw) + dy * math.cos(box.yaw)
            inside = abs(lx) <= box.size_x / 2 and abs(ly) <= box.size_y / 2
            if inside and box.z_max < z and (best is None or box.z_max > best.z_max):
                best = box
        return best

    def occupancy(self, xs: np.ndarray, ys: np.ndarray, height: float) -> np.ndarray:
        """True where a box cuts the horizontal plane at `height`; shape (len(xs), len(ys)).
        高さ height の水平面を箱が横切る場所が True。形は (len(xs), len(ys))。"""
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        solid = np.zeros(gx.shape, dtype=bool)
        for box in self.boxes:
            if not box.z_min <= height <= box.z_max:
                continue
            dx, dy = gx - box.x, gy - box.y
            lx = dx * math.cos(box.yaw) + dy * math.sin(box.yaw)
            ly = -dx * math.sin(box.yaw) + dy * math.cos(box.yaw)
            solid |= (np.abs(lx) <= box.size_x / 2) & (np.abs(ly) <= box.size_y / 2)
        return solid

    # -- export / 書き出し ----------------------------------------------------
    def write_mujoco_model(self, base_model: Path, output: Path) -> Path:
        """Copy the SILS craft model and add the room as collision boxes, so hitting a wall has
        its physical consequence. In MuJoCo x is the same and y points left.
        SILS の機体モデルを写し、部屋を衝突する箱として加える（壁に当たればその結果が物理に出る）。
        MuJoCo 側は x が同じで、y は左向き。"""
        text = base_model.read_text(encoding="utf-8")
        meshes = (base_model.parent / "../../shared/assets/meshes/parts").resolve()
        text = text.replace("../../shared/assets/meshes/parts", meshes.as_posix())
        geoms = []
        for index, b in enumerate(self.boxes):
            half_z = (b.z_max - b.z_min) / 2
            geoms.append(
                f'<geom name="room_{index}" type="box" pos="{b.x:.4f} {-b.y:.4f} {b.z_min + half_z:.4f}" '
                f'size="{b.size_x / 2:.4f} {b.size_y / 2:.4f} {half_z:.4f}" '
                f'euler="0 0 {-b.yaw:.5f}" rgba="0.6 0.65 0.7 1"/>')
        marker = "<!-- Drone body"
        if marker not in text:
            raise ValueError(f"{base_model}: marker '{marker}' not found")
        output.write_text(text.replace(marker, "\n    ".join(geoms) + "\n    " + marker, 1), encoding="utf-8")
        return output
