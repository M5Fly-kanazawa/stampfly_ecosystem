"""
sf course - Courses for the SILS course game (rings, pillars, walls, landing pad)
sf course - SILS コースゲーム（リング・柱・かべ・着陸パッド）のコース操作

Subcommands / サブコマンド:
    list     - List the courses in simulator/sils/courses/
               コース一覧
    check    - Validate course JSON files (schema and geometry)
               コース JSON の検証（形式と幾何）
    judge    - Judge a recorded run (.sflog.zip or truth.csv) against a course
               記録済みの飛行（.sflog.zip / truth.csv）をコースに照らして判定
    verify   - Fly each course's reference solution in the SILS and judge it
               コースの解答例を SILS で実際に飛ばして判定

The judging code is lib/sfcli/utils/course.py (also used live by `sf blocks --sils`).
判定のコードは lib/sfcli/utils/course.py（`sf blocks --sils` のライブ判定と共通）。
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from ..utils import console, paths
from ..utils import course as course_lib
from ..utils.course import Course, CourseError, TruthError

COMMAND_NAME = "course"
COMMAND_HELP = "SILS course game: list, check, judge and verify courses"

# Where `sf sils scenario` writes its results for a scenario named <stem>.
# `sf sils scenario` が <stem> という名前のシナリオの結果を書く場所。
SILS_BUNDLE_PREFIX = "out_scn_"
VERIFY_SCENARIO_PREFIX = "course_verify_"
SILS_RESULTS_FILE = "results.json"
SILS_CONSOLE_ERR_FILE = "console.err"
SILS_TARGET = "vehicle"
SILS_FAIL_EXIT_CODE = 2  # `sf sils scenario`: 0 PASS / 2 FAIL

# Firmware log lines of the API task ("ApiTask: cmd: takeoff" / "ApiTask: reply: ok").
# ファーム API タスクのログ行。
API_CMD_MARK = "ApiTask: cmd: "
API_REPLY_MARK = "ApiTask: reply: "

STAR_ON, STAR_OFF, STARS_MAX = "★", "☆", 3

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_FAIL = 2


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register command with CLI / CLI にコマンドを登録する。"""
    parser = subparsers.add_parser(
        COMMAND_NAME,
        help=COMMAND_HELP,
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = parser.add_subparsers(dest="course_command", title="subcommands", metavar="<subcommand>")

    p = sub.add_parser("list", help="List the available courses / コース一覧")
    p.set_defaults(func=run_list)

    p = sub.add_parser("check", help="Validate course files / コース定義の検証")
    p.add_argument("courses", nargs="*", metavar="<name|path>",
                   help="course id or JSON path (default: every course) / コース id か JSON のパス（省略で全部）")
    p.set_defaults(func=run_check)

    p = sub.add_parser("judge", help="Judge a recorded run against a course / 記録済み飛行の判定")
    p.add_argument("log", help="a .sflog.zip / unzipped bundle directory / truth.csv from a SILS run")
    p.add_argument("--course", required=True, metavar="<name|path>", help="course id or JSON path")
    p.add_argument("--json", action="store_true", help="print the result as JSON")
    p.set_defaults(func=run_judge)

    p = sub.add_parser("verify", help="Fly reference solutions in the SILS and judge them / 解答例を SILS で判定")
    p.add_argument("courses", nargs="*", metavar="<name|path>", help="course id or JSON path")
    p.add_argument("--all", action="store_true", help="every course (default when none is named)")
    p.add_argument("--param", action="append", default=[], metavar="NAME=VALUE",
                   help="extra firmware parameter override for the run (repeatable)")
    p.add_argument("--firmware-defaults", action="store_true",
                   help="do NOT apply the course-run parameter overrides "
                        "(shows the SILS yaw-loop instability; see sils_param_overrides())")
    p.add_argument("--keep", action="store_true", help="keep the generated .scn and print its path")
    p.add_argument("-v", "--verbose", action="store_true", help="print every event of each run")
    p.set_defaults(func=run_verify)

    parser.set_defaults(func=lambda args: (parser.print_help(), EXIT_OK)[1])


# =============================================================================
# Helpers / 補助
# =============================================================================


def _stars_text(stars: int) -> str:
    return STAR_ON * stars + STAR_OFF * (STARS_MAX - stars)


def _load(name_or_path: str) -> Optional[Course]:
    """Load a course, printing the problems and returning None when invalid.
    コースを読み込む。不正なら問題を表示して None を返す。
    """
    try:
        return course_lib.load_course(name_or_path)
    except CourseError as error:
        console.error(str(error))
        return None


def _select_courses(names: Sequence[str], every: bool = False) -> Optional[List[Course]]:
    """Courses named on the command line, or every valid course; None on a bad name.
    コマンドラインで指定されたコース（無指定か every なら全部）。不正な名前なら None。
    """
    if names and not every:
        loaded = [_load(n) for n in names]
        return None if any(c is None for c in loaded) else loaded
    return [c for c in (_load(str(p)) for p in course_lib.course_files()) if c is not None]


# =============================================================================
# sf course list
# =============================================================================


def run_list(args: argparse.Namespace) -> int:
    """List the courses / コース一覧を表示する。"""
    courses = course_lib.list_courses()
    if not courses:
        console.info(f"コースがありません（{course_lib.courses_dir()}）")
        return EXIT_OK
    console.header("Courses / コース")
    console.print()
    console.print(f"  {'id':<16} {'level':>5}  title / summary")
    console.print(f"  {'-' * 16} {'-' * 5}  {'-' * 40}")
    for entry in courses:
        console.print(f"  {entry['id']:<16} {entry['level']:>5}  {entry['title']}")
        console.print(f"  {'':<16} {'':>5}  {entry['summary']}")
    skipped = len(course_lib.course_files()) - len(courses)
    if skipped:
        console.warning(f"{skipped} 個のコース定義が不正です。`sf course check` で確認してください")
    return EXIT_OK


# =============================================================================
# sf course check
# =============================================================================


def run_check(args: argparse.Namespace) -> int:
    """Validate course files; exit 1 when any is invalid.
    コース定義を検証する。不正なものがあれば終了コード 1。
    """
    targets = list(args.courses) or [str(p) for p in course_lib.course_files()]
    if not targets:
        console.info(f"コースがありません（{course_lib.courses_dir()}）")
        return EXIT_OK
    bad = 0
    for target in targets:
        course = _load(target)
        if course is None:
            bad += 1
            continue
        console.success(f"{course.id}: OK（リング {len(course.rings)}、障害物 {len(course.obstacles)}、"
                        f"レベル {course.level}）")
        for warning in course.warnings:
            console.warning(f"{course.id}: {warning}")
    return EXIT_ERROR if bad else EXIT_OK


# =============================================================================
# sf course judge
# =============================================================================


def _print_events(events: Sequence[dict]) -> None:
    for event in events:
        target = event.get("id") or ""
        console.print(f"  t={event['t']:7.2f}  {event['type']:<17} {target:<6} {event.get('message', '')}")


def _print_result(course: Course, result: dict) -> None:
    status = result["status"]
    total = result["rings_total"]
    parts = [f"{result['elapsed_s']:.1f} 秒", f"リング {result['rings_passed']}/{total}"]
    if result.get("on_pad") is not None:
        parts.append("パッド内" if result["on_pad"] else "パッド外")
    if result.get("reason"):
        parts.append(f"理由: {result['reason']}")
    label = {"success": "成功", "failed": "失敗", "unfinished": "未完了"}.get(status, status)
    console.print()
    console.print(f"  結果: {label} {_stars_text(result['stars'])}  ({', '.join(parts)})")
    console.print(f"  {result['message']}")


def run_judge(args: argparse.Namespace) -> int:
    """Judge a recorded truth against a course / 記録済みの真値をコースに照らして判定する。"""
    course = _load(args.course)
    if course is None:
        return EXIT_ERROR
    try:
        samples = course_lib.read_truth(args.log)
    except TruthError as error:
        console.error(str(error))
        return EXIT_ERROR
    result = course_lib.judge_truth(course, samples)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        console.header(f"{course.id}: {course.title}")
        console.print(f"  ログ: {args.log}（{len(samples)} 行）")
        console.print()
        _print_events(result["events"])
        _print_result(course, result)
    return EXIT_OK if result["status"] == course_lib.STATUS_SUCCESS else EXIT_FAIL


# =============================================================================
# sf course verify
# =============================================================================


@dataclass
class VerifyResult:
    """Outcome of flying one course's reference solution in the SILS.
    1 つのコースの解答例を SILS で飛ばした結果。
    """

    course_id: str
    passed: bool = False
    status: str = "error"
    stars: int = 0
    elapsed_s: float = 0.0
    rings_passed: int = 0
    rings_total: int = 0
    on_pad: Optional[bool] = None
    notes: List[str] = field(default_factory=list)
    judged: Optional[dict] = None
    scenario_path: Optional[Path] = None
    bundle: Optional[Path] = None


def _param_args(params: Sequence[Tuple[str, str]]) -> List[str]:
    args: List[str] = []
    for name, value in params:
        args += ["--param", f"{name}={value}"]
    return args


def _split_param(text: str) -> Tuple[str, str]:
    name, _, value = text.partition("=")
    return name.strip(), value.strip()


def _api_exchange(console_err: str) -> Tuple[List[str], List[str]]:
    """Commands the firmware received and the replies it gave, in order.
    ファームが受け取ったコマンドと返した応答（順序どおり）。
    """
    commands, replies = [], []
    for line in console_err.splitlines():
        if API_CMD_MARK in line:
            commands.append(line.split(API_CMD_MARK, 1)[1].strip())
        elif API_REPLY_MARK in line:
            replies.append(line.split(API_REPLY_MARK, 1)[1].strip())
    return commands, replies


def _run_sils_scenario(scn: Path, duration_us: int, params: Sequence[Tuple[str, str]]) -> subprocess.CompletedProcess:
    """Run `sf sils scenario` in a child process (the same way `sf sils regression` does).
    子プロセスで `sf sils scenario` を実行する（`sf sils regression` と同じ方法）。
    """
    command = [sys.executable, "-m", "sfcli", "sils", "scenario", str(scn), "--target", SILS_TARGET,
               "--duration", str(duration_us)] + _param_args(params)
    env = dict(os.environ)
    lib_dir = str(paths.lib())
    env["PYTHONPATH"] = lib_dir + os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else lib_dir
    return subprocess.run(command, cwd=str(paths.root()), env=env, capture_output=True, text=True,
                          encoding="utf-8", errors="replace")


def _flightlog_of(bundle: Path) -> Optional[Path]:
    """The flight-log zip `sf sils scenario` recorded, via its results.json.
    `sf sils scenario` が記録したフライトログ zip（results.json 経由）。
    """
    try:
        results = json.loads((bundle / SILS_RESULTS_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    log = results.get("flightlog")
    return Path(log) if log else None


def _forget_old_logs(bundle: Path, stem: str) -> None:
    """Delete earlier zips of this scenario so the bundle folder does not fill up.
    このシナリオの過去の zip を消す（結果フォルダが増え続けないように）。
    """
    if bundle.is_dir():
        for old in bundle.glob(f"sils_{stem}_*.sflog.zip"):
            old.unlink()


def _check_api_exchange(bundle: Path, expected_lines: int, notes: List[str]) -> None:
    """Every line must reach the firmware and none may be answered with an error.
    全ての行がファームに届き、エラー応答がひとつもないこと。
    """
    try:
        text = (bundle / SILS_CONSOLE_ERR_FILE).read_text(encoding="utf-8", errors="replace")
    except OSError:
        notes.append("コンソールログを読めません")
        return
    commands, replies = _api_exchange(text)
    if len(commands) != expected_lines:
        notes.append(f"命令が {expected_lines} 行のはずが {len(commands)} 行しか届いていません"
                     "（注入待ち行列の取りこぼしの疑い）")
    for command, reply in zip(commands, replies):
        if reply.startswith("error"):
            notes.append(f"命令 '{command}' がエラー応答: {reply}")


def verify_course(course: Course, params: Sequence[Tuple[str, str]],
                  keep_scenario: bool = False) -> VerifyResult:
    """Fly the course's reference solution in the SILS and judge the recorded truth.
    コースの解答例を SILS で飛ばし、記録された真値を判定する。

    PASS needs: the SILS ran, every command reached the firmware without an error
    reply, and the referee rated the flight a success (1 star or more).
    合格の条件: SILS が動き、全命令がエラー応答なしでファームに届き、審判が成功
    （星 1 つ以上）と判定すること。
    """
    result = VerifyResult(course_id=course.id)
    try:
        plan = course_lib.solution_scenario(course)
    except CourseError as error:
        result.notes.extend(error.problems or [str(error)])
        return result

    stem = f"{VERIFY_SCENARIO_PREFIX}{course.id}"
    bundle = paths.simulator() / "sils" / "viz" / f"{SILS_BUNDLE_PREFIX}{stem}"
    result.bundle = bundle
    _forget_old_logs(bundle, stem)
    with tempfile.TemporaryDirectory(prefix="sf_course_") as tmp:
        scn = Path(tmp) / f"{stem}.scn"
        scn.write_text(plan.text, encoding="utf-8")
        if keep_scenario:
            kept = Path(tempfile.gettempdir()) / scn.name
            kept.write_text(plan.text, encoding="utf-8")
            result.scenario_path = kept
        process = _run_sils_scenario(scn, plan.duration_us, params)

    log = _flightlog_of(bundle)
    if process.returncode not in (EXIT_OK, SILS_FAIL_EXIT_CODE) or log is None or not log.is_file():
        result.notes.append("SILS が実行できませんでした（`sf sils build` は済んでいますか）")
        result.notes.extend(line for line in (process.stdout + process.stderr).splitlines()
                            if line.startswith(("[ERROR]", "[WARN]")))
        return result

    _check_api_exchange(bundle, plan.api_lines, result.notes)
    try:
        judged = course_lib.judge_truth(course, course_lib.read_truth(log))
    except TruthError as error:
        result.notes.append(str(error))
        return result
    result.judged = judged
    result.status = judged["status"]
    result.stars = judged["stars"]
    result.elapsed_s = judged["elapsed_s"]
    result.rings_passed = judged["rings_passed"]
    result.rings_total = judged["rings_total"]
    result.on_pad = judged["on_pad"]
    if judged["status"] != course_lib.STATUS_SUCCESS:
        result.notes.append(f"判定: {judged['status']}（{judged['reason']}）{judged['message']}")
    result.passed = judged["status"] == course_lib.STATUS_SUCCESS and not any(
        "エラー応答" in n or "届いていません" in n for n in result.notes)
    return result


def _print_verify_row(result: VerifyResult) -> None:
    verdict = "PASS" if result.passed else "FAIL"
    pad = "" if result.on_pad is None else ("  パッド内" if result.on_pad else "  パッド外")
    console.print(f"  [{verdict}] {result.course_id:<16} {_stars_text(result.stars)}  "
                  f"{result.status:<10} {result.elapsed_s:6.1f} 秒  "
                  f"リング {result.rings_passed}/{result.rings_total}{pad}")
    for note in result.notes:
        console.print(f"         - {note}")


def run_verify(args: argparse.Namespace) -> int:
    """Fly the reference solutions in the SILS / 解答例を SILS で飛ばして判定する。"""
    courses = _select_courses(args.courses, every=args.all)
    if courses is None:
        return EXIT_ERROR
    if not courses:
        console.info(f"コースがありません（{course_lib.courses_dir()}）")
        return EXIT_OK
    params: List[Tuple[str, str]] = [] if args.firmware_defaults else course_lib.sils_param_overrides()
    params += [_split_param(p) for p in args.param]
    if params:
        console.info("firmware params: " + ", ".join(f"{n}={v}" for n, v in params))

    console.header("sf course verify")
    results: List[VerifyResult] = []
    for course in courses:
        console.info(f"flying {course.id} ({len(course.reference_solution)} commands)...")
        result = verify_course(course, params, keep_scenario=args.keep)
        results.append(result)
        _print_verify_row(result)
        if result.scenario_path:
            console.print(f"         scenario: {result.scenario_path}")
        if args.verbose and result.judged:
            _print_events(result.judged["events"])

    failed = [r for r in results if not r.passed]
    console.print()
    if failed:
        console.error(f"{len(failed)}/{len(results)} コースが不合格: " + ", ".join(r.course_id for r in failed))
        return EXIT_FAIL
    console.success(f"{len(results)}/{len(results)} コースが合格")
    return EXIT_OK
