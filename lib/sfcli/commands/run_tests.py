"""
sf test - Run the host-PC unit tests (GoogleTest)

Builds and runs the unit tests of the firmware on this computer (no ESP32 needed).
ファームの単体テストを、このパソコン上でビルドして実行する（ESP32 は不要）。

Usage / 使い方:
  sf test                       Run every vehicle test / vehicle の全テストを実行
  sf test --list                List the tests without running them / 実行せず一覧だけ出す
  sf test --filter FailsafeBatteryOrder
                                Run the tests whose name matches (regular expression on
                                "Suite.test_name") / 名前（"スイート.テスト名" に対する正規表現）が合うものだけ
  sf test -j 4                  Use 4 parallel jobs / 並列数を 4 にする

Steps / 手順: cmake configure (first time only) -> cmake --build -> ctest.
Same steps as the CI job "unit-tests" (.github/workflows/firmware-ci.yml).
CI の「unit-tests」ジョブと同じ手順。

The module is named run_tests.py (not test.py) so that pytest does not collect it.
モジュール名を run_tests.py にしているのは、pytest に拾われないようにするため。
"""

import argparse
import os
import re
import shutil
import subprocess
import time
from pathlib import Path
from typing import List, Optional, Sequence

from ..utils import console, paths, platform

COMMAND_NAME = "test"
COMMAND_HELP = "Run the host-PC unit tests (GoogleTest + CTest)"

# Targets that have unit tests. Only vehicle has them for now.
# 単体テストを持つターゲット。今のところ vehicle だけ。
TESTABLE_TARGETS = ("vehicle",)
DEFAULT_TARGET = "vehicle"

# Compilers the test build can use, in the order tried (CXX in the environment wins).
# 試験のビルドが使えるコンパイラ（試す順。環境変数 CXX が最優先）。
HOST_CXX_COMPILERS = ("c++", "g++", "clang++", "cl")


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register command with CLI / コマンドを CLI に登録する"""
    parser = subparsers.add_parser(
        COMMAND_NAME,
        help=COMMAND_HELP,
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "target",
        nargs="?",
        default=DEFAULT_TARGET,
        help="Target to test (default: vehicle; only vehicle has unit tests for now)",
    )
    parser.add_argument(
        "--filter",
        dest="name_filter",
        metavar="PATTERN",
        default=None,
        help="Run only the tests whose 'Suite.test_name' matches this regular expression (ctest -R)",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="List the tests and exit without running them",
    )
    parser.add_argument(
        "-j", "--jobs",
        type=int,
        default=None,
        metavar="N",
        help="Number of parallel jobs for the build and the test run (default: number of CPUs)",
    )
    parser.set_defaults(func=run)


def tests_dir(target: str) -> Path:
    """Source directory of the tests of a target / ターゲットのテストのソースのディレクトリ"""
    return paths.firmware() / target / "tests"


def build_dir(target: str) -> Path:
    """Build directory (ignored by git) / ビルド先（git は無視する）"""
    return tests_dir(target) / "build"


def find_host_compiler() -> Optional[str]:
    """Return the host C++ compiler that will be used, or None if there is none.
    使われるホストの C++ コンパイラを返す。無ければ None。
    """
    from_env = os.environ.get("CXX")
    if from_env:
        # CXX may carry arguments ("ccache g++"); the first word is the program.
        # CXX は引数付き（"ccache g++"）のこともある。最初の語がプログラム。
        program = from_env.split()[0]
        return shutil.which(program)
    for name in HOST_CXX_COMPILERS:
        found = shutil.which(name)
        if found:
            return found
    return None


def missing_tool_hint() -> List[str]:
    """How to install cmake and a C++ compiler on this OS / この OS での cmake と C++ コンパイラの導入方法"""
    if platform.is_macos():
        return [
            "macOS: xcode-select --install   (C++ compiler)",
            "       brew install cmake",
        ]
    if platform.is_windows():
        return [
            "Windows: install MinGW-w64 with `sf sils install-toolchain`, and cmake with `winget install Kitware.CMake`",
        ]
    return [
        "Linux (Debian/Ubuntu): sudo apt install cmake g++ make",
    ]


def check_tools() -> Optional[str]:
    """Return an error message if cmake, ctest or a C++ compiler is missing, else None.
    cmake・ctest・C++ コンパイラのどれかが無ければエラーメッセージを返す。無ければ None。
    """
    missing = []
    if shutil.which("cmake") is None:
        missing.append("cmake")
    if shutil.which("ctest") is None:
        missing.append("ctest (comes with cmake)")
    if find_host_compiler() is None:
        missing.append("a host C++ compiler (c++ / g++ / clang++)")
    if not missing:
        return None
    lines = ["sf test needs " + ", ".join(missing) + ", which were not found in PATH."]
    lines.extend(missing_tool_hint())
    return "\n".join(lines)


def configure_command(target: str) -> List[str]:
    """cmake configure command line / cmake の構成コマンド"""
    command = ["cmake", "-S", str(tests_dir(target)), "-B", str(build_dir(target))]
    # On Windows without Visual Studio's cl, the MinGW g++ needs the MinGW generator.
    # Windows で cl が無く MinGW の g++ を使うときは、MinGW 用のジェネレータが要る。
    if platform.is_windows() and shutil.which("cl") is None and shutil.which("g++"):
        command += ["-G", "MinGW Makefiles"]
    return command


def run_step(title: str, command: Sequence[str], cwd: Optional[Path] = None) -> int:
    """Run a step with its output shown live; return the exit code.
    出力をそのまま見せながら 1 手順を実行し、終了コードを返す。
    """
    console.info(f"{title}: {' '.join(command)}")
    return subprocess.call(list(command), cwd=str(cwd) if cwd else None)


def configure_if_needed(target: str) -> int:
    """Configure when the build directory has no cache yet / ビルド先にまだキャッシュが無ければ構成する"""
    if (build_dir(target) / "CMakeCache.txt").exists():
        return 0
    console.info("First run: configuring (GoogleTest v1.15.2 is downloaded once, internet needed)")
    code = run_step("Configure", configure_command(target))
    if code != 0:
        console.error(
            "Configure failed. If the GoogleTest download is the problem, unpack googletest-1.15.2 "
            "and pass -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=<path> to cmake."
        )
    return code


def summarize(output: str) -> str:
    """Pick the summary lines out of the ctest output / ctest の出力から要約の行を拾う"""
    keep = []
    for line in output.splitlines():
        if re.search(r"tests passed|tests failed|Total Test time|^\s+\d+ - .*\(", line):
            keep.append(line.rstrip())
    return "\n".join(keep)


def run(args: argparse.Namespace) -> int:
    """Execute test command / test コマンドを実行する"""
    target = args.target
    if target not in TESTABLE_TARGETS:
        console.error(
            f"'{target}' has no unit tests yet. Only {', '.join(TESTABLE_TARGETS)} has unit tests for now "
            f"(usage: sf test [{TESTABLE_TARGETS[0]}])."
        )
        return 1

    problem = check_tools()
    if problem:
        console.error(problem)
        return 1

    if not (tests_dir(target) / "CMakeLists.txt").exists():
        console.error(f"{tests_dir(target)}/CMakeLists.txt not found")
        return 1

    jobs = args.jobs if args.jobs else (os.cpu_count() or 1)
    started = time.time()

    code = configure_if_needed(target)
    if code != 0:
        return code

    code = run_step("Build", ["cmake", "--build", str(build_dir(target)), "-j", str(jobs)])
    if code != 0:
        console.error("Build failed")
        return code

    ctest = ["ctest"]
    if args.name_filter:
        ctest += ["-R", args.name_filter]

    if args.list:
        # -N lists the tests without running them / -N は実行せず一覧だけ出す
        return subprocess.call(ctest + ["-N"], cwd=str(build_dir(target)))

    console.info(f"Run: {' '.join(ctest)} (in {build_dir(target)})")
    result = subprocess.run(
        ctest + ["--output-on-failure", "-j", str(jobs)],
        cwd=str(build_dir(target)),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
    )
    elapsed = time.time() - started
    if result.returncode != 0:
        # Show everything on failure: the failing test's own output is needed.
        # 失敗時は全部見せる: 失敗したテスト自身の出力が要るため。
        console.print(result.stdout)
        console.error(f"Unit tests FAILED ({elapsed:.1f} s)")
        return result.returncode

    console.print(summarize(result.stdout))
    console.success(f"Unit tests passed ({elapsed:.1f} s)")
    return 0
