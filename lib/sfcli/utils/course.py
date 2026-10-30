"""
course.py - Course definitions, referee and coordinate conversion for the SILS course game
course.py - SILS コースゲームのコース定義・審判・座標変換

Standard library only (no NumPy): `sf blocks` must run offline on a classroom
PC with nothing but Python installed.
標準ライブラリのみ（NumPy 不使用）: `sf blocks` は Python だけの教室 PC で
オフライン動作させる必要がある。

What this module provides / このモジュールの内容:
  - load_course / list_courses / CourseError : JSON course files with validation
    検証つきの JSON コース定義の読み込み
  - TruthFrame : simulator truth (NED) -> course frame (start pose based)
    シミュレータ真値（NED）→ コース座標（起動姿勢基準）
  - Referee / judge_truth : ring passing, obstacle contact, landing, stars
    リング通過・障害物接触・着陸・星の判定（ライブにも記録済み truth.csv にも同じ関数）
  - read_truth / parse_solution / solution_scenario : recorded truth reader and
    the reference-solution -> `.scn` generator used by `sf course verify`
    記録済み truth の読み込みと、解答例 -> `.scn` の自動生成（`sf course verify` 用）

Course frame (docs/plans/blocks-sils-course-plan.md D5) / コース座標（計画書 D5）:
  origin = ground below the start position, X = forward at the start heading,
  Y = left, Z = up (right-handed, metres).
  原点 = 起動位置の真下の地面、X = 起動時の前、Y = 左、Z = 上（右手系、m）。

Judging rules and JSON schema / 判定規則と JSON 形式:
  docs/plans/blocks-sils-course-plan.md section 5.2 / 5.3,
  simulator/sils/courses/README.md

@design docs/plans/blocks-sils-course-plan.md D3, D5, D7, section 5.2, 5.3  [OK]
"""

from __future__ import annotations

import csv
import io
import json
import math
import re
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from .paths import paths

# =============================================================================
# Constants / 定数
# =============================================================================

# Course files live here (relative to the repository root).
# コース定義の置き場（リポジトリルートからの相対パス）。
COURSES_SUBDIR = ("simulator", "sils", "courses")

# Ring pass/hit thresholds use the drone as a sphere of this radius unless the
# course overrides it (rules.drone_radius). 0.07 m ~ half the StampFly diagonal.
# 機体を半径 drone_radius の球とみなす（コースの rules で上書き可）。既定 7 cm。
DEFAULT_DRONE_RADIUS_M = 0.07
MAX_DRONE_RADIUS_M = 0.2

# Real-hardware position hold is +-6-7 cm, so the ring opening must stay wide.
# 実機の位置保持精度が ±6〜7 cm なので、リングの内径は 25 cm 以上とする。
MIN_RING_INNER_RADIUS_M = 0.25
MAX_RING_INNER_RADIUS_M = 1.0
DEFAULT_RING_FRAME_WIDTH_M = 0.03
MAX_RING_FRAME_WIDTH_M = 0.2

# Referee thresholds (plan section 5.2) / 審判のしきい値（計画書 5.2 節）。
LIFTOFF_HEIGHT_M = 0.15  # above this = airborne / これを超えたら離陸済み
LANDED_HEIGHT_M = 0.05  # below this and still = touched down / これ未満で静止 = 接地
LANDED_SPEED_MPS = 0.10  # "still" means slower than this / 静止の判定速度
LANDED_HOLD_S = 0.5  # ... for at least this long / 静止の継続時間
# Touchdown faster than this is a crash, not a landing (free fall from 0.5 m is
# ~3 m/s, the firmware's auto-landing descends at ~0.3 m/s).
# これより速い接地は着陸ではなく墜落（0.5 m からの自由落下は約 3 m/s、自動着陸は約 0.3 m/s）。
HARD_LANDING_SPEED_MPS = 1.0
HARD_LANDING_CHECK_HEIGHT_M = 0.30  # descent speed is watched below this height
GROUND_FLIGHT_STATES = ("IDLE_GROUND", "IDLE_HELD")  # firmware flight_state names

# Course-file limits (validation) / コース定義の上限（検証用）。
MAX_LEVEL = 5
MAX_FIELD_SIDE_M = 10.0
MAX_FIELD_HEIGHT_M = 3.0
SAFE_AREA_SIDE_M = 3.5  # warn above this: real safety area is ~3x3 m / これ超は警告
MIN_PAD_RADIUS_M = 0.15
MAX_PAD_RADIUS_M = 1.0
MAX_OBSTACLE_RADIUS_M = 0.5
MAX_BOX_SIDE_M = 3.0
MAX_TIME_LIMIT_S = 600.0
MAX_SOLUTION_STEPS = 24  # the firmware's inject queue holds 8 lines / 注入待ち行列は 8 本

# Tello API limits (firmware/vehicle/tasks/api_task.cpp) used by parse_solution.
# Tello API の制限（api_task.cpp と同じ値。解答例の検証と待ち時間の見積りに使う）。
API_MOVE_MIN_CM = 10
API_MOVE_MAX_CM = 300
API_TURN_MAX_DEG = 360
API_SPEED_MIN_CMPS = 10
API_SPEED_MAX_CMPS = 100
API_DEFAULT_SPEED_MPS = 0.3
API_REACH_RADIUS_M = 0.15
API_YAW_RATE_RADPS = 1.0
API_TAKEOFF_TIMEOUT_S = 12.0
API_LAND_TIMEOUT_S = 20.0

# .scn generation for `sf course verify` / `sf course verify` 用 .scn 生成。
RC_NEUTRAL_ADC = 2048  # 12-bit stick centre / 12bit スティック中立
RC_RATE_HZ = 50
BOOT_HOLD_S = 6.0  # still calibration finishes in ~6 s / 起動校正の完了待ち
RC_MIN_HOLD_MS = 20  # one 50 Hz frame / 50 Hz の 1 フレーム
# Typical (not worst-case) durations measured in the SILS; the firmware queues any
# excess, so only the idle gap and the `wait` accuracy depend on them.
# SILS で実測した典型的な所要時間（最悪値ではない）。超過分はファームの待ち行列が受けるので、
# 待ち時間の無駄と `wait` の精度にだけ影響する。
TAKEOFF_ESTIMATE_S = 2.6  # arm + climb to ~0.5 m / ARM + 約 0.5 m まで上昇
TURN_SETTLE_S = 0.5  # settling after a turn / 回頭後の整定
STOP_ESTIMATE_S = 0.3
WAIT_EXTRA_S = 3.0  # `wait` holds this much longer: the command before it may still be running
WAIT_MIN_S = 0.1  # same range as the blocks' "wait" block / ブロックの「待つ」と同じ範囲
WAIT_MAX_S = 30.0
SCENARIO_TAIL_MARGIN_S = 5.0
SCENARIO_END_MARGIN_S = 2.0
SIM_US_PER_S = 1_000_000

# Event / status names (plan section 5.2) / イベント・状態の名前（計画書 5.2 節）。
STATUS_READY = "ready"
STATUS_FLYING = "flying"
STATUS_SUCCESS = "success"
STATUS_FAILED = "failed"
STATUS_UNFINISHED = "unfinished"  # judge_truth only: the record ended in mid-air
RING_TODO = "todo"
RING_PASSED = "passed"
RING_MISSED = "missed"
GOAL_LAND_ON_PAD = "land_on_pad"
GOAL_LAND_ANYWHERE = "land_anywhere"
GOAL_TYPES = (GOAL_LAND_ON_PAD, GOAL_LAND_ANYWHERE)

REASON_RING_HIT = "ring_hit"
REASON_OBSTACLE_HIT = "obstacle_hit"
REASON_OUT_OF_BOUNDS = "out_of_bounds"
REASON_TIME_LIMIT = "time_limit"
REASON_HARD_LANDING = "hard_landing"
REASON_RINGS_MISSING = "rings_missing"
REASON_NOT_LANDED = "not_landed"

_ID_PATTERN = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")
_COURSE_ID_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")

Vec3 = Tuple[float, float, float]


# =============================================================================
# Errors / エラー
# =============================================================================


class CourseError(Exception):
    """Course file or course argument is invalid (message is Japanese).
    コース定義・引数が不正（メッセージは日本語）。

    `problems` holds one human-readable line per problem so a UI or `sf course
    check` can list them all at once.
    `problems` に問題ごとの 1 行説明を持つ（一度に全部表示できる）。
    """

    def __init__(self, source: str, problems: Sequence[str]):
        self.source = source
        self.problems = list(problems)
        lines = "\n".join(f"  - {p}" for p in self.problems)
        super().__init__(f"{source}: コース定義に問題があります\n{lines}")


class TruthError(Exception):
    """A truth record (truth.csv / .sflog.zip) could not be read (Japanese message).
    真値の記録（truth.csv / .sflog.zip）を読めない（メッセージは日本語）。
    """


# =============================================================================
# Course model / コースのデータモデル
# =============================================================================


@dataclass(frozen=True)
class Field:
    """Flyable box; leaving it or exceeding z_max is out-of-bounds.
    飛んでよい範囲。出る・z_max を超えると範囲外。
    """

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_max: float

    def contains(self, x: float, y: float, z: float = 0.0) -> bool:
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and z <= self.z_max
        )


@dataclass(frozen=True)
class Ring:
    """A ring standing in a vertical plane; yaw_deg is its facing (X axis = 0).
    鉛直面に立つリング。yaw_deg は向き（X 軸方向 = 0）。
    """

    id: str
    x: float
    y: float
    z: float
    yaw_deg: float
    inner_radius: float
    frame_width: float

    @property
    def normal(self) -> Tuple[float, float]:
        """Unit normal of the ring plane in XY: the "forward" passing direction.
        リング面の XY 単位法線: 「前向き」に通る方向。
        """
        yaw = math.radians(self.yaw_deg)
        return (math.cos(yaw), math.sin(yaw))

    @property
    def tangent(self) -> Tuple[float, float]:
        """Unit horizontal direction lying in the ring plane / リング面内の水平単位ベクトル。"""
        nx, ny = self.normal
        return (-ny, nx)

    @property
    def outer_radius(self) -> float:
        return self.inner_radius + self.frame_width


@dataclass(frozen=True)
class Cylinder:
    """Vertical pillar standing on the ground / 地面に立つ円柱の柱。"""

    id: str
    x: float
    y: float
    radius: float
    height: float
    type: str = "cylinder"


@dataclass(frozen=True)
class Box:
    """Wall (oriented box) standing on the ground; size_x is along its own X axis.
    地面に立つ壁（向きつきの箱）。size_x は壁自身の X 軸方向の長さ。
    """

    id: str
    x: float
    y: float
    size_x: float
    size_y: float
    height: float
    yaw_deg: float
    type: str = "box"


Obstacle = object  # Cylinder | Box (kept loose for Python 3.8 compatibility)


@dataclass(frozen=True)
class Goal:
    type: str
    x: float = 0.0
    y: float = 0.0
    radius: float = 0.0


@dataclass(frozen=True)
class Rules:
    ordered_rings: bool
    time_limit_s: float
    drone_radius: float


@dataclass(frozen=True)
class Course:
    """A validated course. `data` is the normalised JSON (defaults filled in),
    ready to send to the 3D viewer as-is.
    検証済みのコース。`data` は既定値を補った JSON で、3D 描画側へそのまま渡せる。
    """

    id: str
    title: str
    summary: str
    level: int
    field: Field
    rings: Tuple[Ring, ...]
    obstacles: Tuple[object, ...]
    goal: Goal
    rules: Rules
    star_time_s: float
    hint: str
    reference_solution: Tuple[str, ...]
    data: dict
    source: str = ""
    warnings: Tuple[str, ...] = ()

    def to_dict(self) -> dict:
        """JSON-able copy of the whole course / コース全体の JSON 化可能なコピー。"""
        return json.loads(json.dumps(self.data))

    def summary_dict(self) -> dict:
        return {
            "id": self.id,
            "title": self.title,
            "summary": self.summary,
            "level": self.level,
        }


# =============================================================================
# Validation helpers / 検証の補助
# =============================================================================


class _Problems:
    """Collects validation problems (one line each) / 検証の問題を 1 行ずつ集める。"""

    def __init__(self):
        self.items: List[str] = []

    def add(self, where: str, message: str) -> None:
        self.items.append(f"{where}: {message}" if where else message)


def _is_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _read_number(
    obj: dict,
    key: str,
    where: str,
    problems: _Problems,
    *,
    default: Optional[float] = None,
    minimum: Optional[float] = None,
    maximum: Optional[float] = None,
    exclusive_minimum: bool = False,
) -> Optional[float]:
    """Read a numeric key; report a problem and return None when invalid.
    数値のキーを読む。不正なら問題を記録して None を返す。
    """
    path = f"{where}.{key}" if where else key
    if key not in obj:
        if default is None:
            problems.add(path, "必要な項目がありません")
        return default
    value = obj[key]
    if not _is_number(value) or not math.isfinite(value):
        problems.add(path, f"数値にしてください（いまは {value!r}）")
        return None
    value = float(value)
    if minimum is not None:
        too_small = value <= minimum if exclusive_minimum else value < minimum
        if too_small:
            bound = f"{minimum:g} より大きく" if exclusive_minimum else f"{minimum:g} 以上に"
            problems.add(path, f"{bound}してください（いまは {value:g}）")
            return None
    if maximum is not None and value > maximum:
        problems.add(path, f"{maximum:g} 以下にしてください（いまは {value:g}）")
        return None
    return value


def _read_string(
    obj: dict, key: str, where: str, problems: _Problems, *, default: Optional[str] = None
) -> Optional[str]:
    path = f"{where}.{key}" if where else key
    if key not in obj:
        if default is None:
            problems.add(path, "必要な項目がありません")
        return default
    value = obj[key]
    if not isinstance(value, str) or not value.strip():
        problems.add(path, f"空でない文字列にしてください（いまは {value!r}）")
        return None
    return value


def _read_object(obj: dict, key: str, where: str, problems: _Problems) -> Optional[dict]:
    path = f"{where}.{key}" if where else key
    if key not in obj:
        problems.add(path, "必要な項目がありません")
        return None
    if not isinstance(obj[key], dict):
        problems.add(path, "{ ... } の形にしてください")
        return None
    return obj[key]


def _read_list(obj: dict, key: str, problems: _Problems, *, required: bool) -> list:
    if key not in obj:
        if required:
            problems.add(key, "必要な項目がありません")
        return []
    if not isinstance(obj[key], list):
        problems.add(key, "[ ... ] の形にしてください")
        return []
    return obj[key]


def _check_unknown_keys(obj: dict, allowed: Iterable[str], where: str, problems: _Problems) -> None:
    """Typos in optional keys must not pass silently. Keys starting with "_"
    are comments and are ignored.
    省略可能なキーの綴り間違いを見逃さない。"_" で始まるキーはコメントとして無視。
    """
    allowed_set = set(allowed)
    for key in obj:
        if key not in allowed_set and not str(key).startswith("_"):
            path = f"{where}.{key}" if where else str(key)
            problems.add(path, "知らない項目です（綴りを確認してください）")


def _read_id(obj: dict, where: str, problems: _Problems, seen: Dict[str, str]) -> str:
    """Read `id`, require uniqueness across rings and obstacles.
    `id` を読み、リング・障害物をまたいで重複がないことを確認する。
    """
    value = _read_string(obj, "id", where, problems)
    if value is None:
        return ""
    if not _ID_PATTERN.match(value):
        problems.add(f"{where}.id", f"英数字と _ だけで、英字から始めてください（いまは {value!r}）")
    elif value in seen:
        problems.add(f"{where}.id", f"id {value!r} が {seen[value]} と重複しています")
    else:
        seen[value] = where
    return value


# =============================================================================
# Geometry helpers / 幾何の補助
# =============================================================================


def _rotate_to_local(px: float, py: float, cx: float, cy: float, yaw_deg: float) -> Tuple[float, float]:
    """World XY point -> a frame centred at (cx, cy) and rotated by yaw_deg.
    世界の XY 点を、(cx, cy) 中心で yaw_deg 回した座標へ変換する。
    """
    yaw = math.radians(yaw_deg)
    dx, dy = px - cx, py - cy
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    return (cos_y * dx + sin_y * dy, -sin_y * dx + cos_y * dy)


def _interval_intersection(
    a: Optional[Tuple[float, float]], b: Optional[Tuple[float, float]]
) -> Optional[Tuple[float, float]]:
    if a is None or b is None:
        return None
    low, high = max(a[0], b[0]), min(a[1], b[1])
    return (low, high) if low <= high else None


def _slab_interval(
    start: float, delta: float, low: float, high: float, window: Tuple[float, float]
) -> Optional[Tuple[float, float]]:
    """Parameter range t where start + t*delta stays within [low, high], clipped
    to `window`. None if it never does.
    start + t*delta が [low, high] に入る t の範囲（window で切り取り）。無ければ None。
    """
    if abs(delta) < 1e-12:
        return window if low <= start <= high else None
    t1, t2 = (low - start) / delta, (high - start) / delta
    return _interval_intersection((min(t1, t2), max(t1, t2)), window)


def _segment_circle_interval(
    p0: Vec3, p1: Vec3, cx: float, cy: float, radius: float
) -> Optional[Tuple[float, float]]:
    """t range where the XY projection of the segment is inside a circle.
    線分の XY 射影が円の内側にある t の範囲。
    """
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    fx, fy = p0[0] - cx, p0[1] - cy
    a = dx * dx + dy * dy
    c = fx * fx + fy * fy - radius * radius
    if a < 1e-18:
        return (0.0, 1.0) if c <= 0.0 else None
    b = 2.0 * (fx * dx + fy * dy)
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    root = math.sqrt(disc)
    return _interval_intersection(((-b - root) / (2.0 * a), (-b + root) / (2.0 * a)), (0.0, 1.0))


def _segment_box_interval(
    p0: Vec3, p1: Vec3, box: Box, margin: float
) -> Optional[Tuple[float, float]]:
    """t range where the XY projection of the segment is inside the box grown by
    `margin` on every side (slab method in the box's own frame).
    線分の XY 射影が「全周を margin だけ広げた箱」の内側にある t の範囲
    （箱自身の座標系でのスラブ法）。
    """
    u0, v0 = _rotate_to_local(p0[0], p0[1], box.x, box.y, box.yaw_deg)
    u1, v1 = _rotate_to_local(p1[0], p1[1], box.x, box.y, box.yaw_deg)
    half_u = box.size_x / 2.0 + margin
    half_v = box.size_y / 2.0 + margin
    span = _slab_interval(u0, u1 - u0, -half_u, half_u, (0.0, 1.0))
    return _interval_intersection(span, _slab_interval(v0, v1 - v0, -half_v, half_v, (0.0, 1.0)))


def obstacle_contact(obstacle, p0: Vec3, p1: Vec3, drone_radius: float) -> Optional[float]:
    """Fraction t in [0, 1] along p0->p1 where the drone (a sphere of
    `drone_radius`) first touches the obstacle, or None. The obstacle is grown
    by drone_radius sideways and on top (a rounded rim is approximated by a
    sharp one: slightly conservative).
    機体（半径 drone_radius の球）が線分 p0->p1 上で初めて障害物に触れる位置 t（0〜1）。
    触れなければ None。障害物を側面と上面で drone_radius だけ膨らませる（縁の丸みは
    角で近似するので、わずかに安全側＝接触と判定しやすい）。
    """
    top = obstacle.height + drone_radius
    z_span = _slab_interval(p0[2], p1[2] - p0[2], -math.inf, top, (0.0, 1.0))
    if isinstance(obstacle, Cylinder):
        xy_span = _segment_circle_interval(p0, p1, obstacle.x, obstacle.y, obstacle.radius + drone_radius)
    else:
        xy_span = _segment_box_interval(p0, p1, obstacle, drone_radius)
    hit = _interval_intersection(xy_span, z_span)
    return hit[0] if hit else None


def point_in_obstacle(obstacle, x: float, y: float, margin: float = 0.0) -> bool:
    """Is the XY point inside the obstacle grown by `margin` (ground-level test)?
    XY 点が、margin だけ膨らませた障害物の内側か（地面付近の判定）。
    """
    if isinstance(obstacle, Cylinder):
        return math.hypot(x - obstacle.x, y - obstacle.y) <= obstacle.radius + margin
    u, v = _rotate_to_local(x, y, obstacle.x, obstacle.y, obstacle.yaw_deg)
    return abs(u) <= obstacle.size_x / 2.0 + margin and abs(v) <= obstacle.size_y / 2.0 + margin


class RingCrossing(NamedTuple):
    """One crossing of a ring plane by a path segment / 線分がリング面を横切った 1 回分。"""

    forward: bool  # crossed from behind to the front / 後ろから前へ横切った
    fraction: float  # position along the segment, 0..1 / 線分上の位置
    offset: float  # distance of the crossing point from the ring centre / 交点のリング中心からの距離


def ring_crossing(ring: Ring, p0: Vec3, p1: Vec3) -> Optional[RingCrossing]:
    """Where the segment p0->p1 crosses the ring plane, if it does.
    線分 p0->p1 がリング面を横切る位置（横切らなければ None）。

    A sample exactly on the plane counts as the front side, so a path resting on
    the plane is counted once.
    面上ちょうどのサンプルは前側とみなす（面上に止まっても 1 回しか数えない）。
    """
    nx, ny = ring.normal
    s0 = (p0[0] - ring.x) * nx + (p0[1] - ring.y) * ny
    s1 = (p1[0] - ring.x) * nx + (p1[1] - ring.y) * ny
    forward = s0 < 0.0 <= s1
    backward = s0 >= 0.0 > s1
    if not (forward or backward):
        return None
    fraction = s0 / (s0 - s1)
    qx = p0[0] + fraction * (p1[0] - p0[0])
    qy = p0[1] + fraction * (p1[1] - p0[1])
    qz = p0[2] + fraction * (p1[2] - p0[2])
    tx, ty = ring.tangent
    across = (qx - ring.x) * tx + (qy - ring.y) * ty
    offset = math.hypot(across, qz - ring.z)
    return RingCrossing(forward, fraction, offset)


def classify_ring_offset(ring: Ring, offset: float, drone_radius: float) -> str:
    """"pass" (through the opening), "frame" (touches the frame) or "outside".
    "pass"（穴を通る）・"frame"（枠に触れる）・"outside"（リングの外）。
    """
    if offset <= ring.inner_radius - drone_radius:
        return "pass"
    if offset <= ring.outer_radius + drone_radius:
        return "frame"
    return "outside"


# =============================================================================
# Course parsing / コースの解析
# =============================================================================


def courses_dir() -> Path:
    return paths.root().joinpath(*COURSES_SUBDIR)


def _parse_field(data: dict, problems: _Problems) -> Optional[Field]:
    raw = _read_object(data, "field", "", problems)
    if raw is None:
        return None
    _check_unknown_keys(raw, ("x_min", "x_max", "y_min", "y_max", "z_max"), "field", problems)
    x_min = _read_number(raw, "x_min", "field", problems)
    x_max = _read_number(raw, "x_max", "field", problems)
    y_min = _read_number(raw, "y_min", "field", problems)
    y_max = _read_number(raw, "y_max", "field", problems)
    z_max = _read_number(raw, "z_max", "field", problems, minimum=0.0,
                         exclusive_minimum=True, maximum=MAX_FIELD_HEIGHT_M)
    if None in (x_min, x_max, y_min, y_max, z_max):
        return None
    if not (x_min < x_max and y_min < y_max):
        problems.add("field", "x_min < x_max、y_min < y_max にしてください")
        return None
    if not (x_min <= 0.0 <= x_max and y_min <= 0.0 <= y_max):
        problems.add("field", "スタート位置（原点）が範囲の中にありません")
        return None
    if max(x_max - x_min, y_max - y_min) > MAX_FIELD_SIDE_M:
        problems.add("field", f"1 辺は {MAX_FIELD_SIDE_M:g} m 以下にしてください")
        return None
    return Field(x_min, x_max, y_min, y_max, z_max)


def _parse_rings(data: dict, field: Optional[Field], seen: Dict[str, str],
                 problems: _Problems) -> Tuple[Ring, ...]:
    rings: List[Ring] = []
    for index, raw in enumerate(_read_list(data, "rings", problems, required=True)):
        where = f"rings[{index}]"
        if not isinstance(raw, dict):
            problems.add(where, "{ ... } の形にしてください")
            continue
        _check_unknown_keys(raw, ("id", "x", "y", "z", "yaw_deg", "inner_radius", "frame_width"),
                            where, problems)
        ring_id = _read_id(raw, where, problems, seen)
        x = _read_number(raw, "x", where, problems)
        y = _read_number(raw, "y", where, problems)
        z = _read_number(raw, "z", where, problems, minimum=0.0, exclusive_minimum=True)
        yaw_deg = _read_number(raw, "yaw_deg", where, problems, default=0.0)
        inner = _read_number(raw, "inner_radius", where, problems, minimum=MIN_RING_INNER_RADIUS_M,
                             maximum=MAX_RING_INNER_RADIUS_M)
        frame = _read_number(raw, "frame_width", where, problems, default=DEFAULT_RING_FRAME_WIDTH_M,
                             minimum=0.0, exclusive_minimum=True, maximum=MAX_RING_FRAME_WIDTH_M)
        if None in (x, y, z, yaw_deg, inner, frame):
            continue
        ring = Ring(ring_id, x, y, z, yaw_deg, inner, frame)
        _check_ring_inside(ring, field, where, problems)
        rings.append(ring)
    return tuple(rings)


def _check_ring_inside(ring: Ring, field: Optional[Field], where: str, problems: _Problems) -> None:
    if field is None:
        return
    tx, ty = ring.tangent
    for sign in (-1.0, 1.0):
        end_x = ring.x + sign * ring.outer_radius * tx
        end_y = ring.y + sign * ring.outer_radius * ty
        if not field.contains(end_x, end_y):
            problems.add(where, "リングが field の外にはみ出しています")
            return
    if ring.z - ring.outer_radius < 0.0:
        problems.add(where, f"リングの下端が地面より下です（z={ring.z:g} が低すぎます）")
    if ring.z + ring.outer_radius > field.z_max:
        problems.add(where, f"リングの上端が z_max={field.z_max:g} を超えています")


def _parse_obstacles(data: dict, field: Optional[Field], seen: Dict[str, str],
                     problems: _Problems) -> Tuple[object, ...]:
    obstacles: List[object] = []
    for index, raw in enumerate(_read_list(data, "obstacles", problems, required=True)):
        where = f"obstacles[{index}]"
        if not isinstance(raw, dict):
            problems.add(where, "{ ... } の形にしてください")
            continue
        kind = raw.get("type")
        if kind == "cylinder":
            obstacle = _parse_cylinder(raw, where, seen, problems)
        elif kind == "box":
            obstacle = _parse_box(raw, where, seen, problems)
        else:
            problems.add(f"{where}.type", f'"cylinder" か "box" にしてください（いまは {kind!r}）')
            continue
        if obstacle is None:
            continue
        _check_obstacle_inside(obstacle, field, where, problems)
        obstacles.append(obstacle)
    return tuple(obstacles)


def _parse_cylinder(raw: dict, where: str, seen: Dict[str, str], problems: _Problems) -> Optional[Cylinder]:
    _check_unknown_keys(raw, ("type", "id", "x", "y", "radius", "height"), where, problems)
    obstacle_id = _read_id(raw, where, problems, seen)
    x = _read_number(raw, "x", where, problems)
    y = _read_number(raw, "y", where, problems)
    radius = _read_number(raw, "radius", where, problems, minimum=0.0, exclusive_minimum=True,
                          maximum=MAX_OBSTACLE_RADIUS_M)
    height = _read_number(raw, "height", where, problems, minimum=0.0, exclusive_minimum=True)
    if None in (x, y, radius, height):
        return None
    return Cylinder(obstacle_id, x, y, radius, height)


def _parse_box(raw: dict, where: str, seen: Dict[str, str], problems: _Problems) -> Optional[Box]:
    _check_unknown_keys(raw, ("type", "id", "x", "y", "size_x", "size_y", "height", "yaw_deg"),
                        where, problems)
    obstacle_id = _read_id(raw, where, problems, seen)
    x = _read_number(raw, "x", where, problems)
    y = _read_number(raw, "y", where, problems)
    size_x = _read_number(raw, "size_x", where, problems, minimum=0.0, exclusive_minimum=True,
                          maximum=MAX_BOX_SIDE_M)
    size_y = _read_number(raw, "size_y", where, problems, minimum=0.0, exclusive_minimum=True,
                          maximum=MAX_BOX_SIDE_M)
    height = _read_number(raw, "height", where, problems, minimum=0.0, exclusive_minimum=True)
    yaw_deg = _read_number(raw, "yaw_deg", where, problems, default=0.0)
    if None in (x, y, size_x, size_y, height, yaw_deg):
        return None
    return Box(obstacle_id, x, y, size_x, size_y, height, yaw_deg)


def _obstacle_corners(obstacle) -> List[Tuple[float, float]]:
    """XY extreme points of an obstacle (for the "inside the field" check).
    障害物の XY の端点（field 内に収まるかの確認用）。
    """
    if isinstance(obstacle, Cylinder):
        r = obstacle.radius
        return [(obstacle.x + dx, obstacle.y + dy) for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r))]
    yaw = math.radians(obstacle.yaw_deg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    corners = []
    for su in (-0.5, 0.5):
        for sv in (-0.5, 0.5):
            u, v = su * obstacle.size_x, sv * obstacle.size_y
            corners.append((obstacle.x + cos_y * u - sin_y * v, obstacle.y + sin_y * u + cos_y * v))
    return corners


def _check_obstacle_inside(obstacle, field: Optional[Field], where: str, problems: _Problems) -> None:
    if field is None:
        return
    # A small tolerance keeps a wall that ends exactly on the field edge valid.
    # 壁がちょうど field の縁で終わる場合を許すための微小な許容。
    tolerance = 1e-9
    for x, y in _obstacle_corners(obstacle):
        if not (field.x_min - tolerance <= x <= field.x_max + tolerance
                and field.y_min - tolerance <= y <= field.y_max + tolerance):
            problems.add(where, "障害物が field の外にはみ出しています")
            break
    if obstacle.height > field.z_max:
        problems.add(where, f"高さが z_max={field.z_max:g} を超えています")


def _parse_goal(data: dict, field: Optional[Field], problems: _Problems) -> Optional[Goal]:
    raw = _read_object(data, "goal", "", problems)
    if raw is None:
        return None
    kind = raw.get("type")
    if kind == GOAL_LAND_ANYWHERE:
        _check_unknown_keys(raw, ("type",), "goal", problems)
        return Goal(GOAL_LAND_ANYWHERE)
    if kind != GOAL_LAND_ON_PAD:
        problems.add("goal.type", f'"land_on_pad" か "land_anywhere" にしてください（いまは {kind!r}）')
        return None
    _check_unknown_keys(raw, ("type", "x", "y", "radius"), "goal", problems)
    x = _read_number(raw, "x", "goal", problems)
    y = _read_number(raw, "y", "goal", problems)
    radius = _read_number(raw, "radius", "goal", problems, minimum=MIN_PAD_RADIUS_M,
                          maximum=MAX_PAD_RADIUS_M)
    if None in (x, y, radius):
        return None
    if field is not None and not (
        field.x_min <= x - radius and x + radius <= field.x_max
        and field.y_min <= y - radius and y + radius <= field.y_max
    ):
        problems.add("goal", "パッドが field の外にはみ出しています")
    return Goal(GOAL_LAND_ON_PAD, x, y, radius)


def _parse_rules(data: dict, problems: _Problems) -> Optional[Rules]:
    raw = _read_object(data, "rules", "", problems)
    if raw is None:
        return None
    _check_unknown_keys(raw, ("ordered_rings", "time_limit_s", "drone_radius"), "rules", problems)
    ordered = raw.get("ordered_rings", True)
    if not isinstance(ordered, bool):
        problems.add("rules.ordered_rings", f"true か false にしてください（いまは {ordered!r}）")
        ordered = True
    limit = _read_number(raw, "time_limit_s", "rules", problems, minimum=0.0,
                         exclusive_minimum=True, maximum=MAX_TIME_LIMIT_S)
    radius = _read_number(raw, "drone_radius", "rules", problems, default=DEFAULT_DRONE_RADIUS_M,
                          minimum=0.0, exclusive_minimum=True, maximum=MAX_DRONE_RADIUS_M)
    if limit is None or radius is None:
        return None
    return Rules(ordered, limit, radius)


def _parse_stars(data: dict, time_limit_s: Optional[float], problems: _Problems) -> Optional[float]:
    raw = _read_object(data, "stars", "", problems)
    if raw is None:
        return None
    _check_unknown_keys(raw, ("time_s",), "stars", problems)
    star_time = _read_number(raw, "time_s", "stars", problems, minimum=0.0, exclusive_minimum=True)
    if star_time is not None and time_limit_s is not None and star_time > time_limit_s:
        problems.add("stars.time_s", f"制限時間 {time_limit_s:g} 秒以下にしてください（いまは {star_time:g}）")
        return None
    return star_time


def _check_layout(field: Optional[Field], rings: Sequence[Ring], obstacles: Sequence[object],
                  goal: Optional[Goal], rules: Optional[Rules], problems: _Problems) -> None:
    """Cross-object checks: nothing may overlap the start, the pad or a ring centre.
    物同士の検査: スタート・パッド・リング中心が障害物と重なってはならない。
    """
    if goal is not None and goal.type == GOAL_LAND_ANYWHERE and not rings:
        problems.add("goal", "リングも着陸パッドもないコースは作れません")
    if rules is None:
        return
    margin = rules.drone_radius
    for obstacle in obstacles:
        if point_in_obstacle(obstacle, 0.0, 0.0, margin):
            problems.add(obstacle.id, "スタート位置（原点）と重なっています")
        if goal is not None and goal.type == GOAL_LAND_ON_PAD and point_in_obstacle(
                obstacle, goal.x, goal.y, margin):
            problems.add(obstacle.id, "着陸パッドの中心と重なっています")
        for ring in rings:
            if ring.z <= obstacle.height + margin and point_in_obstacle(obstacle, ring.x, ring.y, margin):
                problems.add(obstacle.id, f"リング {ring.id} の中心と重なっています")


def _parse_solution_lines(data: dict, problems: _Problems) -> Tuple[str, ...]:
    if "reference_solution" not in data:
        return ()
    raw = data["reference_solution"]
    if not isinstance(raw, list) or not all(isinstance(item, str) for item in raw):
        problems.add("reference_solution", '["takeoff", "forward 100", ...] のような文字列の並びにしてください')
        return ()
    try:
        parse_solution(raw)
    except CourseError as error:
        problems.items.extend(f"reference_solution: {p}" for p in error.problems)
    return tuple(raw)


def _collect_warnings(field: Optional[Field], solution: Sequence[str]) -> Tuple[str, ...]:
    warnings = []
    if field is not None and max(field.x_max - field.x_min, field.y_max - field.y_min) > SAFE_AREA_SIDE_M:
        warnings.append(
            f"field の 1 辺が {SAFE_AREA_SIDE_M:g} m を超えています（実機の安全エリアは 3×3 m 程度）")
    if not solution:
        warnings.append("reference_solution（解答例）がありません（sf course verify できません）")
    return tuple(warnings)


_TOP_LEVEL_KEYS = ("id", "title", "summary", "level", "field", "rings", "obstacles", "goal", "rules",
                   "stars", "hint", "reference_solution")


def parse_course(data, source: str = "<dict>") -> Course:
    """Validate a course dict and build a Course. Raises CourseError listing
    every problem found (not just the first).
    コースの dict を検証して Course を作る。最初の 1 件でなく、見つけた問題を全部
    並べた CourseError を送出する。
    """
    problems = _Problems()
    if not isinstance(data, dict):
        raise CourseError(source, ["コース定義は { ... } の形にしてください"])
    _check_unknown_keys(data, _TOP_LEVEL_KEYS, "", problems)

    course_id = _read_string(data, "id", "", problems)
    if course_id is not None and not _COURSE_ID_PATTERN.match(course_id):
        problems.add("id", f"小文字の英数字と _ だけで、英字から始めてください（いまは {course_id!r}）")
    title = _read_string(data, "title", "", problems)
    summary = _read_string(data, "summary", "", problems)
    hint = _read_string(data, "hint", "", problems, default="")
    level = _read_number(data, "level", "", problems, minimum=1, maximum=MAX_LEVEL)
    if level is not None and level != int(level):
        problems.add("level", f"整数にしてください（いまは {level:g}）")

    field = _parse_field(data, problems)
    seen_ids: Dict[str, str] = {}
    rings = _parse_rings(data, field, seen_ids, problems)
    obstacles = _parse_obstacles(data, field, seen_ids, problems)
    goal = _parse_goal(data, field, problems)
    rules = _parse_rules(data, problems)
    star_time = _parse_stars(data, rules.time_limit_s if rules else None, problems)
    solution = _parse_solution_lines(data, problems)
    _check_layout(field, rings, obstacles, goal, rules, problems)

    if problems.items or None in (course_id, title, summary, level, field, goal, rules, star_time):
        raise CourseError(source, problems.items or ["コース定義を読み取れません"])

    normalised = _normalised_dict(course_id, title, summary, int(level), hint or "", field, rings,
                                  obstacles, goal, rules, star_time, solution)
    return Course(
        id=course_id, title=title, summary=summary, level=int(level), field=field, rings=rings,
        obstacles=obstacles, goal=goal, rules=rules, star_time_s=star_time, hint=hint or "",
        reference_solution=solution, data=normalised, source=source,
        warnings=_collect_warnings(field, solution),
    )


def _normalised_dict(course_id, title, summary, level, hint, field, rings, obstacles, goal, rules,
                     star_time, solution) -> dict:
    """The course as plain JSON with every default written out (for the 3D viewer).
    既定値をすべて明記した素の JSON（3D 描画側が読む）。
    """
    goal_dict = {"type": goal.type}
    if goal.type == GOAL_LAND_ON_PAD:
        goal_dict.update({"x": goal.x, "y": goal.y, "radius": goal.radius})
    return {
        "id": course_id, "title": title, "summary": summary, "level": level,
        "field": {"x_min": field.x_min, "x_max": field.x_max, "y_min": field.y_min,
                  "y_max": field.y_max, "z_max": field.z_max},
        "rings": [{"id": r.id, "x": r.x, "y": r.y, "z": r.z, "yaw_deg": r.yaw_deg,
                   "inner_radius": r.inner_radius, "frame_width": r.frame_width} for r in rings],
        "obstacles": [_obstacle_dict(o) for o in obstacles],
        "goal": goal_dict,
        "rules": {"ordered_rings": rules.ordered_rings, "time_limit_s": rules.time_limit_s,
                  "drone_radius": rules.drone_radius},
        "stars": {"time_s": star_time},
        "hint": hint,
        "reference_solution": list(solution),
    }


def _obstacle_dict(obstacle) -> dict:
    if isinstance(obstacle, Cylinder):
        return {"id": obstacle.id, "type": "cylinder", "x": obstacle.x, "y": obstacle.y,
                "radius": obstacle.radius, "height": obstacle.height}
    return {"id": obstacle.id, "type": "box", "x": obstacle.x, "y": obstacle.y,
            "size_x": obstacle.size_x, "size_y": obstacle.size_y, "height": obstacle.height,
            "yaw_deg": obstacle.yaw_deg}


# =============================================================================
# Loading / 読み込み
# =============================================================================


def _looks_like_path(text: str) -> bool:
    return "/" in text or "\\" in text or text.lower().endswith(".json")


def load_course(name_or_path, *, allow_path: bool = True) -> Course:
    """Load and validate a course by id (simulator/sils/courses/<id>.json) or,
    when `allow_path` is true, by file path. Raises CourseError.
    Pass allow_path=False for names that come from a browser so that nothing
    outside the course directory can be read.
    コースを id（simulator/sils/courses/<id>.json）で、`allow_path` が真ならファイル
    パスでも読み込んで検証する。不正なら CourseError。ブラウザから来た名前には
    allow_path=False を渡し、コース置き場の外を読ませない。
    """
    text = str(name_or_path)
    if _looks_like_path(text):
        if not allow_path:
            raise CourseError(text, ["コースはファイルの場所ではなく id で指定してください"])
        path = Path(text).expanduser()
    else:
        if not _COURSE_ID_PATTERN.match(text):
            raise CourseError(text, ["コースの id は小文字の英数字と _ だけです"])
        path = courses_dir() / f"{text}.json"
    if not path.is_file():
        known = ", ".join(c["id"] for c in list_courses()) or "（なし）"
        raise CourseError(str(path), [f"コースが見つかりません。あるコース: {known}"])
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as error:
        raise CourseError(str(path), [f"JSON として読めません: {error}"]) from error
    return parse_course(data, source=str(path))


def course_files() -> List[Path]:
    """Every *.json in the course directory, sorted by name / コース置き場の *.json 一覧。"""
    directory = courses_dir()
    return sorted(directory.glob("*.json")) if directory.is_dir() else []


def list_courses() -> List[dict]:
    """id, title, summary and level of every valid course, easiest first.
    正しいコースの id・title・summary・level。やさしい順。
    Invalid files are skipped here; `sf course check` reports them.
    不正なファイルはここでは飛ばす（`sf course check` が報告する）。
    """
    courses = []
    for path in course_files():
        try:
            courses.append(load_course(str(path)).summary_dict())
        except CourseError:
            continue
    return sorted(courses, key=lambda c: (c["level"], c["id"]))


# =============================================================================
# Coordinate conversion (D5) / 座標変換（D5）
# =============================================================================


def _yaw_from_quat(qw: float, qx: float, qy: float, qz: float) -> float:
    """NED yaw [rad] of a body->NED quaternion (0 = north, + = clockwise from above).
    body->NED クォータニオンの NED ヨー角 [rad]（北 = 0、上から見て時計回りが正）。
    """
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _matrix_to_quat(m: Sequence[Sequence[float]]) -> Tuple[float, float, float, float]:
    """Rotation matrix -> unit quaternion (w, x, y, z) with w >= 0.
    回転行列 -> 単位クォータニオン (w, x, y, z)（w >= 0）。
    """
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    return (w, x, y, z)


@dataclass(frozen=True)
class TruthFrame:
    """Converts simulator truth (NED position, body->NED quaternion) to the course
    frame defined by the initial truth pose (plan D5).
    シミュレータ真値（NED 位置・body->NED クォータニオン）を、起動時の真値姿勢で
    決まるコース座標へ変換する（計画書 D5）。

    The simulator starts facing east (yaw = +90 deg in NED) while the firmware
    estimate starts at yaw 0, so "forward" is east in truth; this frame hides it.
    シミュレータは東向き（NED で yaw=+90°）で起動し、ファーム推定は yaw=0 から始まる。
    真値では「前」が東になるが、この座標系がそれを隠す。
    """

    heading_rad: float  # start heading psi0 (NED yaw) / 起動時の向き
    origin_n: float = 0.0
    origin_e: float = 0.0

    @classmethod
    def from_initial_truth(cls, n: float, e: float, d: float,
                           qw: float, qx: float, qy: float, qz: float) -> "TruthFrame":
        """Frame whose origin is below the initial position and whose X axis is
        the initial heading. (`d` is accepted for symmetry; z is always -D.)
        原点が初期位置の真下、X 軸が初期の向きの座標系。（`d` は対称性のために受け取る。
        z は常に -D。）
        """
        return cls(_yaw_from_quat(qw, qx, qy, qz), n, e)

    def to_course(self, n: float, e: float, d: float) -> Vec3:
        """NED position -> (x forward, y left, z up).
        NED 位置 -> (x 前, y 左, z 上)。
        """
        dn, de = n - self.origin_n, e - self.origin_e
        cos_p, sin_p = math.cos(self.heading_rad), math.sin(self.heading_rad)
        return (cos_p * dn + sin_p * de, sin_p * dn - cos_p * de, -d)

    def quat_to_course(self, qw: float, qx: float, qy: float, qz: float) -> Tuple[float, float, float, float]:
        """Attitude of the vehicle as a quaternion (x, y, z, w) rotating the
        vehicle's own FLU axes (x forward, y left, z up) into the course frame.
        At the start pose this is the identity (0, 0, 0, 1) whatever the heading.
        機体姿勢を、機体自身の FLU 軸（x 前・y 左・z 上）をコース座標へ回すクォータニオン
        (x, y, z, w) で返す。起動姿勢では向きによらず恒等 (0, 0, 0, 1) になる。
        """
        norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz) or 1.0
        w, x, y, z = qw / norm, qx / norm, qy / norm, qz / norm
        body_to_ned = (
            (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
        )
        cos_p, sin_p = math.cos(self.heading_rad), math.sin(self.heading_rad)
        # Rows are the course axes written in NED; the flip makes FRD -> FLU.
        # 行がコース軸（NED 表記）。flip は FRD -> FLU の反転。
        ned_to_course = ((cos_p, sin_p, 0.0), (sin_p, -cos_p, 0.0), (0.0, 0.0, -1.0))
        flip = (1.0, -1.0, -1.0)
        matrix = [[sum(ned_to_course[i][k] * body_to_ned[k][j] for k in range(3)) * flip[j]
                   for j in range(3)] for i in range(3)]
        qw_c, qx_c, qy_c, qz_c = _matrix_to_quat(matrix)
        return (qx_c, qy_c, qz_c, qw_c)


# =============================================================================
# Referee / 審判
# =============================================================================


def _ordinal(index: int) -> str:
    return f"{index}つめ"


def _round3(value: float) -> float:
    return round(value, 3)


class Referee:
    """Judges one run of a course from a stream of course-frame positions.
    Feed it with update(); it works on segments between consecutive samples, so
    fast passes between two samples are still caught.
    コース座標の位置の流れから 1 回の飛行を判定する。update() に順に渡す。
    連続する 2 サンプルの線分で判定するので、サンプルの間の突き抜けも見逃さない。

    Same code for the live 30 Hz truth and the recorded 400 Hz truth.csv.
    ライブの 30 Hz 真値にも、記録済み 400 Hz の truth.csv にも同じコードを使う。
    """

    def __init__(self, course: Course):
        self.course = course
        self._ring_state: Dict[str, str] = {r.id: RING_TODO for r in course.rings}
        self._pass_order: List[str] = []
        self._prev_t: Optional[float] = None
        self._prev_pos: Optional[Vec3] = None
        self._liftoff_t: Optional[float] = None
        self._low_since: Optional[float] = None
        self._touch_speed: float = 0.0  # fastest descent near the ground / 地面付近の最大降下速度
        self._elapsed_s: float = 0.0
        self._status = STATUS_READY
        self._message = "テイクオフ！ まずは離陸しよう"
        self._result: Optional[dict] = None

    # ---- public state / 公開状態 -------------------------------------------

    @property
    def finished(self) -> bool:
        return self._result is not None

    def result(self) -> Optional[dict]:
        """Final verdict once finished, else None / 終了後の最終結果。終了前は None。"""
        return dict(self._result) if self._result else None

    def state(self) -> dict:
        """Whole state as plain JSON for the UI (events are returned by update()).
        UI 用の全体状態（素の JSON。イベントは update() の戻り値で渡す）。
        """
        rings = [{"id": r.id, "state": self._ring_state[r.id]} for r in self.course.rings]
        stars = self._result["stars"] if self._result else 0
        return {
            "course_id": self.course.id,
            "status": self._status,
            "rings": rings,
            "rings_passed": self._passed_count(),
            "rings_total": len(self.course.rings),
            "next_ring": self._next_ring_id(),
            "elapsed_s": _round3(self._elapsed_s),
            "time_limit_s": self.course.rules.time_limit_s,
            "stars": stars,
            "message": self._message,
        }

    # ---- update / 更新 -----------------------------------------------------

    def update(self, t_s: float, pos_xyz: Sequence[float],
               flight_state: Optional[str] = None) -> List[dict]:
        """Feed the next sample. Returns the events that happened since the
        previous call (empty once the run has finished).
        次のサンプルを渡す。前回の呼び出し以降に起きたイベントを返す（終了後は空）。

        flight_state: firmware flight-state name ("IDLE_GROUND", "FLYING", ...) or None.
        flight_state: ファームの飛行状態名（"IDLE_GROUND"、"FLYING" など）か None。
        """
        if self.finished:
            return []
        pos = (float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2]))
        events: List[dict] = []
        prev_pos, prev_t = self._prev_pos, self._prev_t
        self._prev_pos, self._prev_t = pos, t_s
        if prev_pos is None or prev_t is None:
            self._check_bounds(t_s, pos, events)
            return events

        self._track_liftoff(t_s, pos)
        self._scan_segment(prev_t, t_s, prev_pos, pos, events)
        if not self.finished:
            self._check_bounds(t_s, pos, events)
        if not self.finished:
            self._check_landing(prev_t, t_s, prev_pos, pos, flight_state, events)
        if not self.finished:
            self._check_time_limit(t_s, events)
        if not self.finished and self._liftoff_t is not None:
            self._elapsed_s = max(0.0, t_s - self._liftoff_t)
        return events

    # ---- pieces of update / update の各部 ----------------------------------

    def _track_liftoff(self, t_s: float, pos: Vec3) -> None:
        if self._liftoff_t is None and pos[2] >= LIFTOFF_HEIGHT_M:
            self._liftoff_t = t_s
            self._status = STATUS_FLYING
            self._message = "飛んだ！ リングをくぐろう" if self.course.rings else "飛んだ！"

    def _scan_segment(self, t0: float, t1: float, p0: Vec3, p1: Vec3, events: List[dict]) -> None:
        """Ring crossings and obstacle contacts along p0->p1, earliest first.
        線分 p0->p1 上のリング通過と障害物接触を、早いものから順に処理する。
        """
        candidates: List[Tuple[float, str, object]] = []
        for ring in self.course.rings:
            crossing = ring_crossing(ring, p0, p1)
            if crossing is not None:
                candidates.append((crossing.fraction, "ring", (ring, crossing)))
        radius = self.course.rules.drone_radius
        for obstacle in self.course.obstacles:
            fraction = obstacle_contact(obstacle, p0, p1, radius)
            if fraction is not None:
                candidates.append((fraction, "obstacle", obstacle))
        for fraction, kind, payload in sorted(candidates, key=lambda c: c[0]):
            when = t0 + fraction * (t1 - t0)
            spot = tuple(p0[i] + fraction * (p1[i] - p0[i]) for i in range(3))
            if kind == "obstacle":
                self._on_obstacle_hit(when, payload, spot, events)
            else:
                self._on_ring_crossing(when, payload[0], payload[1], spot, events)
            if self.finished:
                return

    def _on_obstacle_hit(self, when: float, obstacle, spot: Vec3, events: List[dict]) -> None:
        what = "はしら" if isinstance(obstacle, Cylinder) else "かべ"
        events.append(self._event("obstacle_hit", when, obstacle.id, spot,
                                  f"{what}にぶつかった…"))
        self._fail(when, REASON_OBSTACLE_HIT, f"{what}にぶつかっちゃった。もういちど！", events)

    def _on_ring_crossing(self, when: float, ring: Ring, crossing: RingCrossing, spot: Vec3,
                          events: List[dict]) -> None:
        kind = classify_ring_offset(ring, crossing.offset, self.course.rules.drone_radius)
        if kind == "frame":
            events.append(self._event("ring_hit", when, ring.id, spot, "リングのふちにぶつかった…"))
            self._fail(when, REASON_RING_HIT, "リングにぶつかっちゃった。もういちど！", events)
        elif not crossing.forward:
            return  # going back through the ring is neither a pass nor a mistake
        elif kind == "pass":
            self._on_ring_pass(when, ring, spot, events)
        else:
            self._mark_missed(when, ring, spot, "outside", "リングをはずしちゃった", events)

    def _on_ring_pass(self, when: float, ring: Ring, spot: Vec3, events: List[dict]) -> None:
        if self._ring_state[ring.id] == RING_PASSED:
            return
        expected = self._next_ring_id()
        if self.course.rules.ordered_rings and expected != ring.id:
            self._mark_missed(when, ring, spot, "order", "じゅんばんがちがうよ", events)
            return
        self._ring_state[ring.id] = RING_PASSED
        self._pass_order.append(ring.id)
        count, total = self._passed_count(), len(self.course.rings)
        events.append(self._event("ring_passed", when, ring.id, spot,
                                  f"リングをくぐったよ！ ({count}/{total})", passed=count, total=total))
        self._message = f"リング {count}/{total}"

    def _mark_missed(self, when: float, ring: Ring, spot: Vec3, why: str, message: str,
                     events: List[dict]) -> None:
        if self._ring_state[ring.id] != RING_TODO:
            return
        self._ring_state[ring.id] = RING_MISSED
        events.append(self._event("ring_missed", when, ring.id, spot, message, reason=why))
        self._message = message

    def _check_bounds(self, t_s: float, pos: Vec3, events: List[dict]) -> None:
        if not self.course.field.contains(pos[0], pos[1], pos[2]):
            events.append(self._event("out_of_bounds", t_s, None, pos, "コースの外に出ちゃった…"))
            self._fail(t_s, REASON_OUT_OF_BOUNDS, "コースの外に出ちゃった。もういちど！", events)

    def _check_time_limit(self, t_s: float, events: List[dict]) -> None:
        if self._liftoff_t is None:
            return
        if t_s - self._liftoff_t > self.course.rules.time_limit_s:
            self._fail(t_s, REASON_TIME_LIMIT, "時間がすぎちゃった。もういちど！", events)

    def _check_landing(self, t0: float, t1: float, p0: Vec3, p1: Vec3,
                       flight_state: Optional[str], events: List[dict]) -> None:
        if self._liftoff_t is None:
            return
        dt = t1 - t0
        self._track_touchdown_speed(dt, p0, p1)
        speed = math.dist(p0, p1) / dt if dt > 0.0 else math.inf
        if p1[2] < LANDED_HEIGHT_M and speed < LANDED_SPEED_MPS:
            if self._low_since is None:
                self._low_since = t1
        else:
            self._low_since = None
        by_state = flight_state in GROUND_FLIGHT_STATES and p1[2] < LIFTOFF_HEIGHT_M
        by_still = self._low_since is not None and t1 - self._low_since >= LANDED_HOLD_S
        if by_state or by_still:
            self._on_landed(self._low_since if by_still and self._low_since is not None else t1, p1, events)

    def _track_touchdown_speed(self, dt: float, p0: Vec3, p1: Vec3) -> None:
        """Remember the fastest descent through LANDED_HEIGHT_M; forget it whenever the
        drone climbs back above HARD_LANDING_CHECK_HEIGHT_M (it recovered).
        LANDED_HEIGHT_M を下向きに通り抜けた最大の降下速度を覚える。機体が
        HARD_LANDING_CHECK_HEIGHT_M より上へ戻ったら（立て直したので）忘れる。
        """
        if p1[2] >= HARD_LANDING_CHECK_HEIGHT_M:
            self._touch_speed = 0.0
        elif dt > 0.0 and p0[2] >= LANDED_HEIGHT_M > p1[2]:
            self._touch_speed = max(self._touch_speed, (p0[2] - p1[2]) / dt)

    def _on_landed(self, when: float, pos: Vec3, events: List[dict]) -> None:
        self._elapsed_s = max(0.0, when - (self._liftoff_t or when))
        if self._touch_speed > HARD_LANDING_SPEED_MPS:
            events.append(self._event("landed", when, None, pos, "ドスンと落ちちゃった…",
                                      hard=True, speed=_round3(self._touch_speed)))
            self._fail(when, REASON_HARD_LANDING, "ドスンと落ちちゃった。もういちど！", events)
            return
        goal = self.course.goal
        on_pad: Optional[bool] = None
        if goal.type == GOAL_LAND_ON_PAD:
            on_pad = math.hypot(pos[0] - goal.x, pos[1] - goal.y) <= goal.radius
        message = ("パッドにおりたよ！" if on_pad
                   else "パッドの外におりたよ" if on_pad is False else "おりたよ！")
        events.append(self._event("landed", when, "pad" if on_pad else None, pos, message,
                                  on_pad=on_pad))
        if self._passed_count() < len(self.course.rings):
            self._fail(when, REASON_RINGS_MISSING, "リングがのこってるよ。もういちど！", events,
                       on_pad=on_pad)
        else:
            self._succeed(when, on_pad, events)

    # ---- finishing / 終了処理 ----------------------------------------------

    def _stars(self, on_pad: Optional[bool]) -> int:
        """1 = finished, 2 = also on the pad (or all rings in listed order when
        there is no pad), 3 = also within the star time.
        1 = 完走、2 = さらにパッドに着陸（パッドなしのコースは全リングを並び順どおり）、
        3 = さらに星の制限時間内。
        """
        if self.course.goal.type == GOAL_LAND_ON_PAD:
            second = bool(on_pad)
        else:
            second = self._pass_order == [r.id for r in self.course.rings]
        if not second:
            return 1
        return 3 if self._elapsed_s <= self.course.star_time_s else 2

    def _succeed(self, when: float, on_pad: Optional[bool], events: List[dict]) -> None:
        stars = self._stars(on_pad)
        message = "クリア！ " + "★" * stars + "☆" * (3 - stars)
        events.append(self._event("mission_complete", when, None, self._prev_pos, message, stars=stars))
        self._status = STATUS_SUCCESS
        self._message = message
        self._result = self._make_result(STATUS_SUCCESS, stars, None, message, on_pad)

    def _fail(self, when: float, reason: str, message: str, events: List[dict],
              on_pad: Optional[bool] = None) -> None:
        if self._liftoff_t is not None:
            self._elapsed_s = max(0.0, when - self._liftoff_t)
        events.append(self._event("mission_failed", when, None, self._prev_pos, message, reason=reason))
        self._status = STATUS_FAILED
        self._message = message
        self._result = self._make_result(STATUS_FAILED, 0, reason, message, on_pad)

    def _make_result(self, status: str, stars: int, reason: Optional[str], message: str,
                     on_pad: Optional[bool]) -> dict:
        return {
            "course_id": self.course.id,
            "status": status,
            "stars": stars,
            "reason": reason,
            "elapsed_s": _round3(self._elapsed_s),
            "rings_passed": self._passed_count(),
            "rings_total": len(self.course.rings),
            "on_pad": on_pad,
            "message": message,
        }

    def _passed_count(self) -> int:
        return sum(1 for s in self._ring_state.values() if s == RING_PASSED)

    def _next_ring_id(self) -> Optional[str]:
        if not self.course.rules.ordered_rings:
            return None
        for ring in self.course.rings:
            if self._ring_state[ring.id] != RING_PASSED:
                return ring.id
        return None

    @staticmethod
    def _event(kind: str, when: float, target: Optional[str], pos: Optional[Sequence[float]],
               message: str, **extra) -> dict:
        event = {"type": kind, "t": _round3(when), "id": target, "message": message}
        if pos is not None:
            event["pos"] = [_round3(v) for v in pos]
        event.update(extra)
        return event


# =============================================================================
# Truth records / 真値の記録
# =============================================================================


class TruthSample(NamedTuple):
    """One raw truth row: NED position and body->NED quaternion.
    真値 1 行分: NED 位置と body->NED クォータニオン。
    """

    t_s: float
    n: float
    e: float
    d: float
    qw: float
    qx: float
    qy: float
    qz: float


_TRUTH_COLUMNS = ("timestamp_us", "pos_x", "pos_y", "pos_z", "quat_w", "quat_x", "quat_y", "quat_z")
_TRUTH_FILE = "truth.csv"
_US_PER_S = 1e6


def _truth_text(path: Path) -> str:
    """Text of truth.csv from a .sflog.zip, an unzipped bundle directory or a CSV.
    .sflog.zip・展開済みフォルダ・CSV 単体のいずれからでも truth.csv の中身を取り出す。
    """
    if not path.exists():
        raise TruthError(f"{path} が見つかりません")
    if path.is_dir():
        inner = path / _TRUTH_FILE
        if not inner.is_file():
            raise TruthError(f"{path} に {_TRUTH_FILE} がありません")
        return inner.read_text(encoding="utf-8")
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            names = [n for n in archive.namelist() if n.split("/")[-1] == _TRUTH_FILE]
            if not names:
                raise TruthError(f"{path} の中に {_TRUTH_FILE} がありません"
                                 "（SILS で記録したログだけが真値を持ちます）")
            return archive.read(names[0]).decode("utf-8")
    return path.read_text(encoding="utf-8")


def read_truth(path) -> List[TruthSample]:
    """Read the truth stream of a recorded run.
    記録済みの飛行の真値を読む。
    """
    text = _truth_text(Path(path))
    reader = csv.reader(io.StringIO(text))
    header = next(reader, None)
    if not header or any(c not in header for c in _TRUTH_COLUMNS):
        raise TruthError(f"{_TRUTH_FILE} の列が足りません（必要: {', '.join(_TRUTH_COLUMNS)}）")
    columns = [header.index(c) for c in _TRUTH_COLUMNS]
    samples: List[TruthSample] = []
    for row in reader:
        try:
            values = [float(row[i]) for i in columns]
        except (ValueError, IndexError):
            continue  # a broken row must not stop the whole judgement / 壊れた行は飛ばす
        samples.append(TruthSample(values[0] / _US_PER_S, *values[1:]))
    if not samples:
        raise TruthError(f"{_TRUTH_FILE} に行がありません")
    return samples


def judge_truth(course: Course, samples: Sequence[TruthSample],
                frame: Optional[TruthFrame] = None) -> dict:
    """Judge a recorded truth sequence in one go. The course frame comes from
    the first sample (the start pose) unless `frame` is given.
    記録済みの真値列を一括で判定する。座標系は先頭サンプル（起動姿勢）から作る
    （`frame` を渡せばそれを使う）。

    Returns the referee's result plus "events" (all of them, in order) and
    "finished". If the record ends before landing, status is "unfinished".
    審判の結果に "events"（全イベント）と "finished" を加えて返す。着陸前に記録が
    終わっていれば status は "unfinished"。
    """
    if not samples:
        raise TruthError("真値の行がありません")
    first = samples[0]
    if frame is None:
        frame = TruthFrame.from_initial_truth(first.n, first.e, first.d,
                                              first.qw, first.qx, first.qy, first.qz)
    referee = Referee(course)
    all_events: List[dict] = []
    for sample in samples:
        all_events.extend(referee.update(sample.t_s, frame.to_course(sample.n, sample.e, sample.d)))
        if referee.finished:
            break
    result = referee.result()
    if result is None:
        state = referee.state()
        result = {
            "course_id": course.id, "status": STATUS_UNFINISHED, "stars": 0, "reason": REASON_NOT_LANDED,
            "elapsed_s": state["elapsed_s"], "rings_passed": state["rings_passed"],
            "rings_total": state["rings_total"], "on_pad": None,
            "message": "着陸するまえに記録が終わりました",
        }
    result["events"] = all_events
    result["finished"] = referee.finished
    return result


# =============================================================================
# Reference solutions -> .scn / 解答例 -> .scn
# =============================================================================


class SolutionStep(NamedTuple):
    """One parsed API command of a reference solution / 解答例の API コマンド 1 つ。"""

    line: str  # normalised command text sent to the firmware / ファームへ送る文字列
    verb: str
    args: Tuple[float, ...]


_MOVE_VERBS = ("forward", "back", "left", "right", "up", "down")
_TURN_VERBS = ("cw", "ccw")
_MOVE_VECTORS = {  # (forward, left, up) unit vector of each verb / 各 verb の (前, 左, 上)
    "forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0),
    "up": (0, 0, 1), "down": (0, 0, -1),
}


def _parse_int_arg(text: str) -> Optional[int]:
    try:
        return int(text)
    except ValueError:
        return None


def _parse_step(line: str) -> Tuple[Optional[SolutionStep], Optional[str]]:
    """Parse one command; returns (step, None) or (None, problem).
    1 コマンドを解析する。(step, None) か (None, 問題) を返す。
    """
    parts = line.split()
    if not parts:
        return None, "空のコマンドがあります"
    verb, args = parts[0], parts[1:]
    if verb in ("takeoff", "land", "stop"):
        return (SolutionStep(verb, verb, ()), None) if not args else (None, f"{verb} に数字は付けません")
    if verb == "wait":
        return _parse_wait(args, line)
    numbers = [_parse_int_arg(a) for a in args]
    if verb in _MOVE_VERBS + _TURN_VERBS + ("speed",):
        if len(numbers) != 1 or numbers[0] is None:
            return None, f"{verb} には整数を 1 つ付けてください（いまは {line!r}）"
        return _check_step_range(verb, numbers[0], line)
    if verb == "go":
        if len(numbers) != 4 or None in numbers:
            return None, f"go には整数を 4 つ（x y z 速さ）付けてください（いまは {line!r}）"
        speed = numbers[3]
        if not API_SPEED_MIN_CMPS <= speed <= API_SPEED_MAX_CMPS:
            return None, f"go の速さは {API_SPEED_MIN_CMPS}〜{API_SPEED_MAX_CMPS} cm/s です（いまは {speed}）"
        return SolutionStep(f"go {numbers[0]} {numbers[1]} {numbers[2]} {speed}", "go",
                            tuple(float(n) for n in numbers)), None
    return None, f"使えないコマンドです: {line!r}"


def _parse_wait(args: List[str], line: str) -> Tuple[Optional[SolutionStep], Optional[str]]:
    """`wait <seconds>`: hover for a while (the blocks' "N 秒待つ"; never sent to the firmware).
    `wait <秒>`: しばらくホバリングする（ブロックの「N 秒待つ」。ファームには送らない）。
    """
    try:
        seconds = float(args[0]) if len(args) == 1 else None
    except ValueError:
        seconds = None
    if seconds is None or not math.isfinite(seconds):
        return None, f"wait には秒数を 1 つ付けてください（いまは {line!r}）"
    if not WAIT_MIN_S <= seconds <= WAIT_MAX_S:
        return None, f"wait は {WAIT_MIN_S:g}〜{WAIT_MAX_S:g} 秒です（いまは {seconds:g}）"
    return SolutionStep(f"wait {seconds:g}", "wait", (seconds,)), None


def _check_step_range(verb: str, value: int, line: str) -> Tuple[Optional[SolutionStep], Optional[str]]:
    if verb in _MOVE_VERBS and not API_MOVE_MIN_CM <= value <= API_MOVE_MAX_CM:
        return None, f"{verb} は {API_MOVE_MIN_CM}〜{API_MOVE_MAX_CM} cm です（いまは {value}）"
    if verb in _TURN_VERBS and not 1 <= value <= API_TURN_MAX_DEG:
        return None, f"{verb} は 1〜{API_TURN_MAX_DEG} 度です（いまは {value}）"
    if verb == "speed" and not API_SPEED_MIN_CMPS <= value <= API_SPEED_MAX_CMPS:
        return None, f"speed は {API_SPEED_MIN_CMPS}〜{API_SPEED_MAX_CMPS} cm/s です（いまは {value}）"
    return SolutionStep(f"{verb} {value}", verb, (float(value),)), None


def parse_solution(lines: Iterable[str]) -> List[SolutionStep]:
    """Validate and parse a reference solution (Tello-style command lines).
    解答例（Tello 風のコマンド行）を検証して解析する。

    Rules: takeoff before any move, land last, at most MAX_SOLUTION_STEPS lines.
    規則: 移動の前に takeoff、最後は land、行数は MAX_SOLUTION_STEPS 以下。
    """
    problems: List[str] = []
    steps: List[SolutionStep] = []
    for index, line in enumerate(lines):
        step, problem = _parse_step(str(line))
        if problem:
            problems.append(f"{index + 1} 行目: {problem}")
        elif step is not None:
            steps.append(step)
    if len(steps) > MAX_SOLUTION_STEPS:
        problems.append(f"解答例は {MAX_SOLUTION_STEPS} 行以下にしてください")
    verbs = [s.verb for s in steps if s.verb not in ("speed", "wait")]
    if not problems and (not verbs or verbs[0] != "takeoff"):
        problems.append("解答例は takeoff から始めてください（speed と wait だけは先に置けます）")
    if not problems and (verbs[-1] != "land" or verbs.count("takeoff") != 1 or verbs.count("land") != 1):
        problems.append("解答例には takeoff と land を 1 つずつ入れ、最後を land にしてください")
    if problems:
        raise CourseError("reference_solution", problems)
    return steps


def estimate_step_seconds(step: SolutionStep, speed_mps: float) -> float:
    """Typical time the firmware takes to answer a command (it answers when the
    vehicle is within 0.15 m of the target). The scenario injects the next
    command at this pace; the firmware queues any excess (8 lines), and an
    overestimate would only leave the drone hovering idle.
    ファームがコマンドに応答するまでの典型的な時間（機体が目標の 0.15 m 以内に入ると応答する）。
    シナリオはこの間隔で次を注入する。超過分はファームの待ち行列（8 本）が受け、多めに見積もると
    機体が無駄にホバリングして待つだけになる。
    """
    if step.verb == "takeoff":
        return TAKEOFF_ESTIMATE_S
    if step.verb == "stop":
        return STOP_ESTIMATE_S
    if step.verb in _TURN_VERBS:
        return math.radians(step.args[0]) / API_YAW_RATE_RADPS + TURN_SETTLE_S
    if step.verb in _MOVE_VERBS or step.verb == "go":
        return _move_distance_m(step) / _move_speed_mps(step, speed_mps)
    return 0.0  # speed / wait / land: nothing to wait for / 待つものがない


def _move_distance_m(step: SolutionStep) -> float:
    if step.verb == "go":
        return math.sqrt(step.args[0] ** 2 + step.args[1] ** 2 + step.args[2] ** 2) / 100.0
    return step.args[0] / 100.0


def _move_speed_mps(step: SolutionStep, session_speed_mps: float) -> float:
    return step.args[3] / 100.0 if step.verb == "go" else session_speed_mps


class ScenarioPlan(NamedTuple):
    """A generated `.scn` and how long to run it / 生成した .scn と実行時間。"""

    text: str
    duration_us: int
    api_lines: int  # every `api` line, "command" included / "command" を含む api 行の数


def solution_scenario(course: Course, steps: Optional[Sequence[SolutionStep]] = None) -> ScenarioPlan:
    """Build a `.scn` that flies the course's reference solution through the
    firmware's real API parser, holding the RC at neutral throughout (the same
    configuration as scenarios/api_flight.scn).
    コースの解答例をファーム本物の API パーサ経由で飛ばす `.scn` を作る。RC は全行程で
    中立のまま（scenarios/api_flight.scn と同じ構成）。

    Commands are injected at the estimated pace of the previous ones; the
    firmware runs them strictly one after another, so the flight is as tight as
    a live run from `sf blocks` (no idle waiting between commands).
    コマンドは、先行コマンドの見積りペースで注入する。ファームは 1 つずつ順に実行するので、
    飛行は `sf blocks` のライブ実行と同じく、コマンド間に無駄な待ちがない。
    """
    if steps is None:
        steps = parse_solution(course.reference_solution)
    lines = [
        f"# generated from the reference_solution of course '{course.id}'",
        f"# コース '{course.id}' の reference_solution から自動生成",
        _rc_line(BOOT_HOLD_S, first=True),
        '+  api "command"',
    ]
    elapsed_s, speed_mps, hold_s = BOOT_HOLD_S, API_DEFAULT_SPEED_MPS, 0.0
    api_lines = 1
    for step in steps:
        if step.verb == "wait":
            hold_s += step.args[0] + WAIT_EXTRA_S
            continue
        if hold_s > 0.0:
            lines.append(_rc_line(hold_s))
            elapsed_s += max(hold_s, RC_MIN_HOLD_MS / 1000.0)
        lines.append(f'+  api "{step.line}"')
        api_lines += 1
        if step.verb == "speed":
            speed_mps = step.args[0] / 100.0
        hold_s = estimate_step_seconds(step, speed_mps)
    # After the last command the earlier ones may still be running (the pace is
    # only typical), then the landing itself takes up to API_LAND_TIMEOUT_S.
    # 最後のコマンドの後も、先行コマンドがまだ実行中のことがある（ペースは典型値）。
    # そのあと着陸自体が最大 API_LAND_TIMEOUT_S かかる。
    backlog_s = 0.5 * sum(estimate_step_seconds(s, API_DEFAULT_SPEED_MPS) for s in steps)
    tail_s = API_LAND_TIMEOUT_S + SCENARIO_TAIL_MARGIN_S + backlog_s
    lines.append(_rc_line(tail_s))
    duration_us = int((elapsed_s + tail_s + SCENARIO_END_MARGIN_S) * SIM_US_PER_S)
    return ScenarioPlan("\n".join(lines) + "\n", duration_us, api_lines)


def _rc_line(hold_s: float, first: bool = False) -> str:
    """Neutral-stick `rc` event holding for hold_s (time column: "0" for the first
    event of the file, "+" = right after the previous one for the rest).
    中立スティックの `rc` イベント（時刻列はファイル先頭のみ "0"、以降は直前の終了直後を
    表す "+"）。
    """
    hold_ms = max(RC_MIN_HOLD_MS, int(round(hold_s * 1000)))
    adc = RC_NEUTRAL_ADC
    return f"{'0' if first else '+'}  rc  {adc} {adc} {adc} {adc}  0  {hold_ms}  {RC_RATE_HZ}"


def sils_param_overrides() -> List[Tuple[str, str]]:
    """Firmware parameter overrides that every SILS course run should apply.
    SILS のコース飛行で常に適用すべきファームパラメータの上書き。

    See the report of the course work: with the firmware default yaw-rate
    derivative time (rate.yaw.td = 0.01 s) the SILS yaw loop is unstable at the
    400 Hz Nyquist frequency, and any move that uses roll and pitch together
    (forward then left, a diagonal `go`, `cw`) makes it run away and drop the
    drone from 0.5 m. td = 0 removes that. Both `sf course verify` and the live
    `sf blocks --sils` must use the same override.
    コース作業の報告を参照: ファーム既定のヨーレート微分時間（rate.yaw.td = 0.01 s）では
    SILS のヨーループが 400 Hz のナイキスト周波数で不安定になり、ロールとピッチを同時に使う
    動き（前進のあと左、斜めの `go`、`cw`）で暴走して 0.5 m から墜落する。td = 0 で解消する。
    `sf course verify` とライブの `sf blocks --sils` は同じ上書きを使うこと。
    """
    return [("rate.yaw.td", "0.0")]
