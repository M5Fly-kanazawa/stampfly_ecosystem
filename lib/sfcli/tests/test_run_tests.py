"""
test_run_tests.py - tests for lib/sfcli/commands/run_tests.py (`sf test`): argument handling only.
cmake / ctest are never started; the build and the test run are covered by `sf test` itself.
run_tests.py（`sf test`）の試験: 引数の扱いだけ。cmake / ctest は起動しない。
ビルドとテストの実行は `sf test` 自身が確かめる。
"""

import argparse
import sys
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))  # lib/
from sfcli.commands import run_tests  # noqa: E402


def parse(*argv: str) -> argparse.Namespace:
    """Parse arguments with the real registration. / 本物の登録で引数を解析する。"""
    parser = argparse.ArgumentParser()
    run_tests.register(parser.add_subparsers())
    return parser.parse_args(["test", *argv])


def test_defaults_are_vehicle_without_filter():
    args = parse()
    assert args.target == "vehicle"
    assert args.name_filter is None and args.list is False and args.jobs is None


def test_options_are_parsed():
    args = parse("vehicle", "--filter", "Failsafe", "--list", "-j", "3")
    assert (args.name_filter, args.list, args.jobs) == ("Failsafe", True, 3)


def test_other_targets_are_rejected_before_any_tool_is_looked_for(capsys):
    with mock.patch.object(run_tests, "check_tools") as check_tools:
        assert run_tests.run(parse("controller")) == 1
    check_tools.assert_not_called()
    captured = capsys.readouterr()
    assert "Only vehicle has unit tests" in captured.err + captured.out


def test_missing_tools_are_explained_and_fail():
    with mock.patch("shutil.which", return_value=None):
        message = run_tests.check_tools()
    assert message is not None and "cmake" in message and "C++ compiler" in message


def test_tests_live_in_the_tests_directory():
    assert run_tests.tests_dir("vehicle").name == "tests"
    assert run_tests.build_dir("vehicle") == run_tests.tests_dir("vehicle") / "build"
