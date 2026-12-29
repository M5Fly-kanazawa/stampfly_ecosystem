"""
sf slam - SLAM in simulation with the front and bottom ToF, and its dashboard
sf slam - 前方・下面 ToF による SLAM のシミュレーションと、そのダッシュボード

The unmodified vehicle firmware flies in the SILS (Software-in-the-Loop Simulation, the firmware
running on a PC) through a furnished room, builds a map and returns to where it took off.
無改変の機体ファームが SILS（Software-in-the-Loop Simulation、ファームを PC 上で動かす模擬）の中で
家具のある部屋を飛び、地図を作り、離陸した場所へ戻る。

Subcommands:
    run        - Fly one mission; the dashboard shows it as it happens
    view       - Replay a recorded flight in the dashboard
    evaluate   - Fly several random seeds and tabulate the errors
    export     - Write the dashboard and one flight as a folder for any web server
"""

import argparse
import json
import os
import sys
import threading
import webbrowser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import mean

from ..utils import console, paths

COMMAND_NAME = "slam"
COMMAND_HELP = "SLAM with the ToF sensors in simulation, and its 3D dashboard"
DEFAULT_PORT = 8770


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register command with CLI / CLI に登録する"""
    parser = subparsers.add_parser(
        COMMAND_NAME, help=COMMAND_HELP, description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="slam_command", title="subcommands", metavar="<subcommand>")

    run = sub.add_parser("run", help="Fly one mission and show it live")
    _add_flight_options(run)
    run.add_argument("--seed", type=int, default=1, help="random seed of the sensors (default 1)")
    run.add_argument("-o", "--output", type=Path, help="recording file (default logs/slam/<room>_<noise>_s<seed>.json)")
    run.add_argument("--no-view", action="store_true", help="only record, no dashboard")
    _add_view_options(run)
    run.set_defaults(func=run_mission)

    view = sub.add_parser("view", help="Replay a recorded flight")
    view.add_argument("recording", type=Path, nargs="?", help="recording file (default: the newest in logs/slam)")
    _add_view_options(view)
    view.set_defaults(func=run_view)

    evaluate = sub.add_parser("evaluate", help="Fly several seeds and tabulate the errors")
    _add_flight_options(evaluate)
    evaluate.add_argument("--seeds", type=int, default=4, help="number of seeds, starting at 1 (default 4)")
    evaluate.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1), help="flights at a time")
    evaluate.set_defaults(func=run_evaluate)

    export = sub.add_parser("export", help="Write dashboard + flight as a static folder")
    export.add_argument("recording", type=Path)
    export.add_argument("folder", type=Path)
    export.set_defaults(func=run_export)

    parser.set_defaults(func=lambda a: (parser.print_help(), 0)[1])


def _add_flight_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--room", default="apartment", help="room in simulator/slam/rooms (default apartment)")
    parser.add_argument("--noise", choices=("off", "n0", "n1", "n2"), default="n1", help="SILS sensor noise (default n1)")
    parser.add_argument("--range", choices=("default", "long"), default="default",
                        help="front ToF setting: default = 1.8 m, long = 3 m but 0.2 s old")
    parser.add_argument("--time-limit", type=float, default=240.0, help="exploration time before returning [s] (default 240)")


def _add_view_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"dashboard port (default {DEFAULT_PORT})")
    parser.add_argument("--no-browser", action="store_true", help="print the address only")


def _import_backend():
    """Import simulator.slam only when used, so a missing package disables just this command.
    使うときだけ simulator.slam を import する。パッケージの不足で他のコマンドを止めないため。"""
    root = str(paths.root())
    if root not in sys.path:
        sys.path.insert(0, root)
    from simulator.slam import front_tof, mission, server
    return front_tof, mission, server


def _emulator() -> "Path | None":
    if sys.platform == "win32":
        console.error("sf slam run needs named pipes and works on macOS and Linux only (view works everywhere).")
        return None
    path = paths.sils_build() / "emu_vehicle"
    if path.exists():
        return path
    console.error("The SILS emulator is not built yet. Run: sf sils build --target vehicle")
    return None


def _make_mission(args, seed: int, emulator: Path, on_message=None):
    front_tof, mission, _ = _import_backend()
    tof = front_tof.LONG_RANGE if args.range == "long" else front_tof.DEFAULT
    config = mission.MissionConfig(room=args.room, seed=seed, noise=args.noise, tof=tof, time_limit=args.time_limit)
    return mission.Mission(config, emulator, on_message)


def _recording_path(args, seed: int) -> Path:
    suffix = "_long" if args.range == "long" else ""
    return paths.logs() / "slam" / f"{args.room}_{args.noise}{suffix}_s{seed}.json"


def _open(server, args) -> None:
    address = f"http://127.0.0.1:{server.server_port}/"
    console.success(f"Dashboard: {address}  (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(address)


def run_mission(args: argparse.Namespace) -> int:
    emulator = _emulator()
    if emulator is None:
        return 1
    _, _, server_module = _import_backend()
    live, server = None, None
    if not args.no_view:
        live = server_module.LiveFlight()
        server = server_module.make_server(args.port, live=live)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        _open(server, args)
    mission = _make_mission(args, args.seed, emulator, live.add if live else None)
    try:
        summary = mission.run()
        path = mission.save(args.output or _recording_path(args, args.seed))
        if live:
            live.finish()
        _print_summary(summary)
        console.info(f"Recorded: {path}")
        if server:
            console.info("The flight can be replayed in the open dashboard. Ctrl+C to stop.")
            threading.Event().wait()
    except KeyboardInterrupt:
        return 0
    return 0 if summary["completed"] else 1


def _print_summary(s: dict) -> None:
    console.info(f"Flight {s['flight_seconds']} s, {s['distance_m']} m, returned and landed: {s['completed']}")
    console.info(f"Position error RMS    firmware only {s['position_rms_estimate_m']:.3f} m, SLAM {s['position_rms_slam_m']:.3f} m during the flight, "
                 f"{s['position_rms_slam_smoothed_m']:.3f} m for the corrected path; loops closed: {s['loops']}")
    console.info(f"Position error at end firmware only {s['position_final_estimate_m']:.3f} m, SLAM {s['position_final_slam_m']:.3f} m")
    m = s["map_slam"]
    console.info(f"Map: {100 * m['coverage']:.0f} % of the floor, {100 * m['wall_within_10cm']:.0f} % of wall cells within 10 cm")


def run_view(args: argparse.Namespace) -> int:
    recording = args.recording
    if recording is None:
        found = sorted((paths.logs() / "slam").glob("*.json"), key=lambda p: p.stat().st_mtime)
        recording = found[-1] if found else None
    if recording is None or not recording.exists():
        console.error("No recording found. Record one with: sf slam run")
        return 1
    _, _, server_module = _import_backend()
    server = server_module.make_server(args.port, recording=recording)
    console.info(f"Replaying {recording}")
    _open(server, args)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


def _fly(args, seed: int, emulator: Path) -> dict:
    """One flight of an evaluation, in its own process. / 評価の飛行 1 回。別プロセスで動く。"""
    mission = _make_mission(args, seed, emulator)
    summary = mission.run()
    mission.save(_recording_path(args, seed))
    return summary


def run_evaluate(args: argparse.Namespace) -> int:
    emulator = _emulator()
    if emulator is None:
        return 1
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(_fly, *zip(*((args, seed, emulator) for seed in range(1, args.seeds + 1)))))
    columns = ("position_rms_estimate_m", "position_rms_slam_smoothed_m", "position_final_estimate_m", "position_final_slam_m")
    print("seed  landed   path firmware  path SLAM  end firmware  end SLAM   floor mapped")
    for seed, s in enumerate(results, 1):
        a, b, c, d = (s[k] for k in columns)
        print(f"{seed:4d}  {str(s['completed']):6s}  {a:10.3f} m {b:8.3f} m {c:12.3f} m {d:8.3f} m {100 * s['map_slam']['coverage']:10.0f} %")
    a, b, c, d = (mean(s[k] for s in results) for k in columns)
    print(f"mean          {a:10.3f} m {b:8.3f} m {c:12.3f} m {d:8.3f} m {100 * mean(s['map_slam']['coverage'] for s in results):10.0f} %")
    report = paths.logs() / "slam" / f"evaluation_{args.room}_{args.noise}_{args.range}.txt"
    report.write_text("".join(json.dumps({"seed": i, **s}) + "\n" for i, s in enumerate(results, 1)))
    console.info(f"Details: {report}")
    return 0 if all(s["completed"] for s in results) else 1


def run_export(args: argparse.Namespace) -> int:
    if not args.recording.exists():
        console.error(f"Not found: {args.recording}")
        return 1
    _, _, server_module = _import_backend()
    server_module.export_site(args.recording, args.folder)
    console.success(f"Written: {args.folder}")
    return 0
