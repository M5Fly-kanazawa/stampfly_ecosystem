"""
sf dashboard - change, build, fly on the SILS, judge, fix and flash, on one page

Opens a page in the browser (this PC only) that runs the development loop
without a vehicle: it shows the code changes, builds the real vehicle firmware
for the PC, flies an experiment on the SILS, judges it against its criteria,
and passes questions and change requests to an AI agent on this PC.

  sf dashboard                     open the page
  sf dashboard --agent "x --acp"   also offer an agent that speaks ACP (Agent Client Protocol)
  sf dashboard check hover_step    the same check in the terminal (exit code 0 = passed)

機体なしでできる開発の流れ（コードを変える、ビルド、SILS で実験、合否、直す）を
ブラウザの 1 つの画面で行う。この PC にある AI エージェントに、質問や変更を頼める。
画面はこの PC だけで開ける。
"""

import argparse
import time

from ..utils import console, paths

COMMAND_NAME = "dashboard"
COMMAND_HELP = "Develop on one page: build, fly on the SILS, judge, fix"
DEFAULT_PORT = 8770


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register command with CLI / コマンドを登録"""
    parser = subparsers.add_parser(
        COMMAND_NAME, help=COMMAND_HELP, description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"HTTP port (default: {DEFAULT_PORT})")
    parser.add_argument("--no-browser", action="store_true", help="Do not open the browser")
    parser.add_argument("--agent", default="", metavar="COMMAND",
                        help="Command line of one more AI agent, one that speaks the Agent Client Protocol on stdin/stdout")
    parser.set_defaults(func=run)

    sub = parser.add_subparsers(dest="dashboard_command", metavar="[check]")
    p = sub.add_parser("check", help="Build, fly one experiment on the SILS and judge it, in the terminal")
    p.add_argument("experiment", help="Name in analysis/experiments/, or a path to a .json file")
    p.add_argument("--target", default="vehicle", help="vehicle (default) or apps/<name>")
    p.add_argument("--noise", choices=("off", "n0", "n1", "n2"), default="n1", help="Sensor noise (default: n1)")
    p.set_defaults(func=run_check)


def run(args: argparse.Namespace) -> int:
    """Open the page / 画面を開く"""
    from ..dashboard import server
    return server.serve(args.port, open_browser=not args.no_browser, agent=args.agent)


def run_check(args: argparse.Namespace) -> int:
    """One check in the terminal / 端末での 1 回の確認"""
    from ..dashboard import engine, experiment, workspace
    root = paths.root()
    try:
        exp = experiment.load(args.experiment)
    except experiment.ExperimentError as e:
        console.error(str(e))
        return 2
    if not workspace.is_valid_target(args.target, root):
        console.error(f"Unknown target: {args.target} (available: {', '.join(workspace.targets(root))})")
        return 2
    out = root / "logs" / "dashboard" / f"{time.strftime('%Y%m%d_%H%M%S')}_{exp['name']}_cli"
    runner = engine.Runner(print)
    try:
        result = engine.check(root, exp, args.target, args.noise, out, runner)
    except experiment.ExperimentError as e:
        console.error(str(e))
        return 2
    except KeyboardInterrupt:
        runner.cancel()
        console.warning("Stopped")
        return 130

    console.print()
    if result["failed_at"] in ("build", "fly"):
        console.error(f"Failed at: {result['failed_at']}")
    for c in result["checks"]:
        value = "-" if c["value"] is None else f"{c['value']:.3f} {c['unit']}"
        span = f"  ({c['min']:g} to {c['max']:g})" if c["key"] == "criterion" else ""
        (console.success if c["ok"] else console.error)(f"{c.get('label') or c['key']}: {value}{span}")
    console.print(f"  {out}")
    return 0 if result["ok"] else 1
