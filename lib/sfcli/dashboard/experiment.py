"""
Experiment definition: the steps to fly and the criteria to meet
実験の定義: 飛ばす手順と、満たすべき条件

One JSON file holds both. Nothing in it is specific to the SILS, so the same
file can later fly the real vehicle over its text API (UDP 8889).

1 つの JSON ファイルに両方を書く。SILS に固有のことは書かないので、同じファイルを
後で実機（UDP 8889 のテキスト API）でも使える。
"""

import json
import math
import re
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from ..utils import vehicle_api as va
from ..utils.paths import paths

# Limits checked before anything flies. Tighter than the vehicle's own (moves up to
# 300 cm), because an automatic experiment is not watched step by step.
# 飛ばす前に調べる上限。自動の実験は 1 手ずつ見守れないので、機体自身の上限
# （移動 300 cm）より厳しくする。
MOVE_MAX_CM = 100
RADIUS_MAX_M = 1.5          # horizontal distance from the takeoff point / 離陸点からの水平距離
HEIGHT_MIN_M = va.ALTITUDE_FLOOR_CM / 100
HEIGHT_MAX_M = va.ALTITUDE_CEILING_CM / 100
HOLD_MAX_S = 30
TOTAL_MAX_S = 120
STEPS_MAX = 20
TAKEOFF_HEIGHT_M = 0.5      # fixed in the vehicle / 機体側で固定

_MOVES = {"up": (0, 0, 1), "down": (0, 0, -1), "forward": (1, 0, 0), "back": (-1, 0, 0),
          "right": (0, 1, 0), "left": (0, -1, 0)}
_TURNS = {"cw": 1, "ccw": -1}

# verb -> (unit, min, max, default), None for a verb without a value
# 手順 → （単位, 最小, 最大, 既定値）。値を取らない手順は None
VERBS: Dict[str, Optional[Tuple[str, float, float, float]]] = {
    "takeoff": None,
    "hold": ("s", 0.5, HOLD_MAX_S, 5),
    **{v: ("cm", va.MOVE_MIN_CM, MOVE_MAX_CM, 30) for v in _MOVES},
    **{v: ("deg", va.ROTATE_MIN_DEG, va.ROTATE_MAX_DEG, 90) for v in _TURNS},
    "land": None,
}
SIGNALS = {"height": "m", "tilt": "deg", "drift": "m", "speed": "m/s"}
STATS = ("mean", "max", "min")

_BOOT_S = 6.0               # boot and sensor calibration in the SILS / SILS での起動と校正
_TAIL_S = 2.0
_RC_NEUTRAL = "rc 2048 2048 2048 2048 0 {ms} 50"


class ExperimentError(ValueError):
    """Carries the message in both languages / 両言語の文を持つ"""

    def __init__(self, ja: str, en: str):
        super().__init__(en)
        self.text = {"ja": ja, "en": en}


def _number(x) -> Optional[float]:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) else None


def step_time_s(step: list) -> float:
    """Time given to a step before the next one starts
    次の手順を始めるまでに、この手順に与える時間"""
    verb = step[0]
    if verb == "hold":
        return float(step[1])
    if verb == "takeoff":
        return 7.0
    if verb == "land":
        return 10.0
    if verb in _TURNS:
        return step[1] / va.YAW_RATE_LIMIT_DEG_PER_S + 4.0
    return step[1] / 30.0 + 4.0


def validate(exp: dict) -> dict:
    """Return the experiment if it is well formed and inside the limits, else raise.
    書式が正しく上限に収まる実験ならそのまま返し、そうでなければ例外を出す。"""
    if not isinstance(exp, dict) or not re.fullmatch(r"[a-z][a-z0-9_]{0,39}", str(exp.get("name", ""))):
        raise ExperimentError("実験の名前は、英小文字で始まる英小文字・数字・_ の 40 字までにしてください",
                              "The name must be up to 40 lower-case letters, digits or _, starting with a letter")
    if not isinstance(exp.get("title"), str) or len(exp["title"]) > 120:
        raise ExperimentError("説明は 120 字までの文字にしてください", "The title must be text of up to 120 characters")
    steps = exp.get("steps")
    if not isinstance(steps, list) or not 2 <= len(steps) <= STEPS_MAX:
        raise ExperimentError(f"手順は 2〜{STEPS_MAX} 個にしてください", f"Give 2 to {STEPS_MAX} steps")

    x = y = heading = 0.0
    z = 0.0
    flying = False
    for i, step in enumerate(steps, 1):
        if not isinstance(step, list) or not step or not isinstance(step[0], str) or step[0] not in VERBS:
            raise ExperimentError(f"手順 {i} が分かりません", f"Step {i} is unknown")
        verb, spec = step[0], VERBS[step[0]]
        if len(step) != (1 if spec is None else 2):
            raise ExperimentError(f"手順 {i} の値の数が違います", f"Step {i} has the wrong number of values")
        if spec is not None:
            value = _number(step[1])
            if value is None or not spec[1] <= value <= spec[2]:
                raise ExperimentError(f"手順 {i} の値は {spec[1]:g}〜{spec[2]:g} {spec[0]} にしてください",
                                      f"Step {i} must be {spec[1]:g} to {spec[2]:g} {spec[0]}")
        if verb == "takeoff":
            if flying:
                raise ExperimentError(f"手順 {i}: すでに離陸しています", f"Step {i}: already flying")
            flying, z = True, TAKEOFF_HEIGHT_M
        elif verb == "land":
            if not flying:
                raise ExperimentError(f"手順 {i}: 離陸していません", f"Step {i}: not flying")
            flying, z = False, 0.0
        elif verb != "hold" and not flying:
            raise ExperimentError(f"手順 {i}: 離陸の前には使えません", f"Step {i}: take off first")
        elif verb in _TURNS:
            heading += math.radians(_TURNS[verb] * step[1])
        elif verb in _MOVES:
            f, r, u = (c * step[1] / 100.0 for c in _MOVES[verb])
            x += f * math.cos(heading) - r * math.sin(heading)
            y += f * math.sin(heading) + r * math.cos(heading)
            z += u
            if math.hypot(x, y) > RADIUS_MAX_M + 1e-9:
                raise ExperimentError(f"手順 {i} で離陸点から {math.hypot(x, y):.1f} m 離れます（上限 {RADIUS_MAX_M} m）",
                                      f"Step {i} goes {math.hypot(x, y):.1f} m from the takeoff point (limit {RADIUS_MAX_M} m)")
            if not HEIGHT_MIN_M - 1e-9 <= z <= HEIGHT_MAX_M + 1e-9:
                raise ExperimentError(f"手順 {i} で高さが {z:.1f} m になります（{HEIGHT_MIN_M}〜{HEIGHT_MAX_M} m）",
                                      f"Step {i} goes to {z:.1f} m height ({HEIGHT_MIN_M} to {HEIGHT_MAX_M} m)")
    if flying or not any(s[0] == "takeoff" for s in steps):
        raise ExperimentError("離陸から着陸までを含めてください", "Include a takeoff and end with a landing")
    total = sum(step_time_s(s) for s in steps)
    if total > TOTAL_MAX_S:
        raise ExperimentError(f"全体で {total:.0f} 秒かかります（上限 {TOTAL_MAX_S} 秒）",
                              f"It takes {total:.0f} s in total (limit {TOTAL_MAX_S} s)")
    _validate_criteria(exp.get("criteria"), steps)
    return exp


def _validate_criteria(criteria, steps: list) -> None:
    if not isinstance(criteria, list) or not 1 <= len(criteria) <= 20:
        raise ExperimentError("合格の条件を 1〜20 個書いてください", "Give 1 to 20 criteria")
    for i, c in enumerate(criteria, 1):
        ok = (isinstance(c, dict) and c.get("signal") in SIGNALS and c.get("stat") in STATS
              and isinstance(c.get("label"), str) and len(c["label"]) <= 60
              and isinstance(c.get("step"), int) and 1 <= c["step"] <= len(steps))
        nums = [_number(c.get(k)) for k in ("from", "to", "min", "max")] if ok else [None]
        if not ok or None in nums or not (0 <= nums[0] < nums[1] <= TOTAL_MAX_S and nums[2] <= nums[3]):
            raise ExperimentError(f"合格の条件 {i} の書き方が正しくありません", f"Criterion {i} is not valid")


def to_scenario(exp: dict) -> Tuple[str, float, List[float]]:
    """SILS scenario text, its length [s] and the start time of each step [s]
    SILS のシナリオの本文、長さ [s]、各手順の開始時刻 [s]"""
    lines = [f"# {exp['name']}.scn -- written by sf dashboard",
             "0 " + _RC_NEUTRAL.format(ms=int(_BOOT_S * 1000)), '+ api "command"']
    t, starts = _BOOT_S, []
    for step in exp["steps"]:
        starts.append(round(t, 3))
        if step[0] != "hold":
            lines.append(f'+ api "{" ".join(f"{v:g}" if not isinstance(v, str) else v for v in step)}"')
        seconds = step_time_s(step)
        lines.append("+ " + _RC_NEUTRAL.format(ms=int(seconds * 1000)))
        t += seconds
    return "\n".join(lines) + "\n", t + _TAIL_S, starts


# --- Files / ファイル -------------------------------------------------------------

def folder(root: Optional[Path] = None) -> Path:
    return (root or paths.root()) / "analysis" / "experiments"


def load(name_or_path: str) -> dict:
    p = Path(name_or_path)
    if p.suffix != ".json":
        p = folder() / f"{name_or_path}.json"
    try:
        return validate(json.loads(p.read_text(encoding="utf-8")))
    except ExperimentError:
        raise
    except (OSError, ValueError) as e:      # also a file that is not UTF-8 / UTF-8 でないファイルも
        raise ExperimentError(f"実験の定義を読めません: {e}", f"Cannot read the experiment: {e}")


def load_all() -> List[dict]:
    """Every readable experiment, by name / 読める実験のすべて（名前順）"""
    found = []
    for p in sorted(folder().glob("*.json")):
        try:
            found.append(load(str(p)))
        except ExperimentError:
            continue
    return found


def save(exp: dict, opened_as: str = "") -> Path:
    """opened_as: the experiment the user opened; only that one may be replaced
    opened_as: 利用者が開いた実験。上書きしてよいのはそれだけ"""
    validate(exp)
    if exp["name"] != opened_as and (folder() / f"{exp['name']}.json").exists():
        raise ExperimentError("同じ名前の実験がすでにあります。別の名前にしてください",
                              "An experiment with this name exists. Choose another name")
    folder().mkdir(parents=True, exist_ok=True)
    p = folder() / f"{exp['name']}.json"
    keep = {k: exp[k] for k in ("name", "title", "steps", "criteria")}
    p.write_text(json.dumps(keep, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return p
