"""
sf show upload / status / start / circle
Show flight: store a show file (.sfshow) on the vehicle and fly it
演技の飛行: 演技ファイル（.sfshow）を機体に保存し、飛ばす

The file goes over WiFi as text commands on UDP port 8889 (firmware/vehicle/tasks/api_show.cpp). How to fly it safely is in
firmware/vehicle/docs/show_flight.md.
ファイルは UDP 8889 のテキストコマンドとして WiFi で送る（api_show.cpp）。安全な飛ばし方は show_flight.md にある。

Exit status / 終了コード: 0 done, 1 refused or failed, 3 no reply from the vehicle.
0 完了、1 拒否または失敗、3 機体の応答なし。
"""

import argparse
import math
import re
from pathlib import Path

from ..utils import console, show_file
from ..utils.vehicle_api import DEFAULT_HOST, KIND_TIMEOUT, ApiResult, VehicleApi

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_TIMEOUT = 3

CHUNK_BYTES = 20        # kChunkBytes in api_show.cpp
ATTEMPTS = 5            # a line of an upload may be sent again: it has the same effect twice / 転送の行は 2 回届いても同じ
ERASE_TIMEOUT_S = 5.0   # flash erase of up to 64 KB / 最大 64 KB のフラッシュの消去


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register the show command / show コマンドを登録する"""
    parser = subparsers.add_parser(
        "show", help="Store and fly a show file (.sfshow)",
        description="Store a show file on the vehicle and fly it. 演技ファイルを機体に保存し、飛ばす。")
    actions = parser.add_subparsers(dest="show_action", required=True)

    upload = actions.add_parser("upload", help="Send a show file to the vehicle / 演技ファイルを機体へ送る")
    upload.add_argument("file", type=Path, help="Show file (.sfshow)")
    upload.set_defaults(func=run_upload)

    status = actions.add_parser("status", help="Show the stored file and the last result / 保存したファイルと直前の結果")
    status.set_defaults(func=run_status)

    start = actions.add_parser("start", help="Take off and fly the stored file / 離陸して保存したファイルを飛ばす")
    start.set_defaults(func=run_start)

    circle = actions.add_parser("circle", help="Make a test file: a level circle / 試験用のファイル（水平の円）を作る")
    circle.add_argument("output", type=Path, help="File to write (.sfshow)")
    circle.add_argument("--radius", type=float, default=1.0, help="Radius [m] (default 1.0)")
    circle.add_argument("--speed", type=float, default=0.5, help="Speed [m/s] (default 0.5)")
    circle.add_argument("--laps", type=int, default=2, help="Number of laps (default 2)")
    circle.set_defaults(func=run_circle)

    for action in (upload, status, start):
        action.add_argument("--ip", default=DEFAULT_HOST, help=f"Vehicle IP address (default: {DEFAULT_HOST})")


def _fields(reply: str) -> dict:
    """Split "ok a:1;b:2;" into {"a": "1", "b": "2"} / 応答を辞書に分ける"""
    return dict(re.findall(r"(\w+):([^;]*)", reply))


def _send(api: VehicleApi, line: str, attempts: int = 1, timeout_s: float = None, handshake: bool = True) -> ApiResult:
    """Send a line, again when no reply comes. Without `handshake` the `command` line before it is left out: the vehicle
    stays in command mode once it has seen one.
    1 行を送り、応答が無ければ送り直す。`handshake` なしなら前に置く `command` を省く: 機体は一度受け取ればコマンドモードの
    ままである。"""
    send = api.send if handshake else api.send_urgent
    result = ApiResult(KIND_TIMEOUT, "")
    for _ in range(attempts):
        try:
            result = send(line, timeout_s)
        except OSError as error:
            return ApiResult("error", f"cannot send to {api.host}: {error}")
        if result.kind != KIND_TIMEOUT:
            break
    return result


def _fail(what: str, result: ApiResult) -> int:
    """Print why a command failed, return the exit status / 失敗の理由を表示し、終了コードを返す"""
    if result.kind == KIND_TIMEOUT:
        console.error(f"{what}: no reply from the vehicle (timeout)")
        return EXIT_TIMEOUT
    console.error(f"{what}: {result.text}")
    return EXIT_ERROR


def _describe(stored: dict) -> str:
    return (f"show {stored['show']}, role {stored['role']}, crc {stored['crc']}, "
            f"track {int(stored['start']) / 1000:.1f}-{int(stored['end']) / 1000:.1f} s")


def run_upload(args: argparse.Namespace) -> int:
    try:
        data = args.file.read_bytes()
        show = show_file.Show.parse(data)
    except (OSError, show_file.ShowFileError) as error:
        console.error(f"{args.file}: {error}")
        return EXIT_ERROR

    api = VehicleApi(args.ip)
    result = _send(api, f"show begin {len(data)}", ATTEMPTS, ERASE_TIMEOUT_S)
    if not result.succeeded:
        return _fail("show begin", result)
    console.info(f"Sending {len(data)} bytes...")
    for offset in range(0, len(data), CHUNK_BYTES):
        result = _send(api, f"show data {offset} {data[offset:offset + CHUNK_BYTES].hex()}", ATTEMPTS,
                       handshake=False)
        if not result.succeeded:
            return _fail(f"show data {offset}", result)
    result = _send(api, "show commit", ATTEMPTS)
    if not result.succeeded:
        return _fail("show commit", result)
    stored = _fields(result.text)
    if int(stored["crc"], 16) != show.crc32:
        console.error(f"the vehicle stored another file: {_describe(stored)}")
        return EXIT_ERROR
    console.success(f"Stored: {_describe(stored)}")
    return EXIT_OK


def run_status(args: argparse.Namespace) -> int:
    api = VehicleApi(args.ip)
    stored = _send(api, "show?", ATTEMPTS)
    result = _send(api, "show result?", ATTEMPTS)
    if not result.succeeded:
        return _fail("show result?", result)
    console.info(f"Stored: {_describe(_fields(stored.text))}" if stored.succeeded else f"Stored: {stored.text}")
    run = _fields(result.text)
    console.info(f"State: {run['state']}, last result: {run['result']}, show time {int(run['time']) / 1000:.1f} s")
    # Against the vehicle's own estimate: a drift of the estimate does not appear here.
    # 機体自身の推定値との比較: 推定そのもののずれはここに現れない。
    console.info(f"Horizontal track error (by the vehicle's estimate): rms {run['rms']} m, max {run['max']} m")
    return EXIT_OK


def run_start(args: argparse.Namespace) -> int:
    api = VehicleApi(args.ip)
    stored = _send(api, "show?", ATTEMPTS)
    if not stored.succeeded:
        return _fail("show?", stored)
    result = _send(api, "show start")   # never repeated by itself: it takes off / 自動で繰り返さない: 離陸するため
    if not result.succeeded:
        return _fail("show start", result)
    console.success(f"Started: {_describe(_fields(stored.text))}")
    console.info("`sf land` / `sf stop` / `sf emergency` end the show at any time.")
    return EXIT_OK


def run_circle(args: argparse.Namespace) -> int:
    try:
        data = show_file.circle(args.radius, args.speed, args.laps)
    except (ValueError, ZeroDivisionError) as error:
        console.error(f"circle: {error}")
        return EXIT_ERROR
    args.output.write_bytes(data)
    show = show_file.Show.parse(data)
    console.success(f"Wrote {args.output}: {args.laps} laps of radius {args.radius} m at {args.speed} m/s, "
                    f"{show.track_end_ms / 1000:.1f} s from takeoff to the landing request")
    console.info(f"The circle lies BEHIND the vehicle: put it down with its nose away from the centre, "
                 f"{args.radius} m in front of it. Acceleration {args.speed**2 / args.radius:.2f} m/s^2 "
                 f"(tilt about {math.degrees(args.speed**2 / args.radius / 9.81):.0f} deg).")
    return EXIT_OK
