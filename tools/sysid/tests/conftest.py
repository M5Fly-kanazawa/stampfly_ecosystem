"""
conftest.py - import path for tools/sysid/tests
tools/sysid/tests の import パス

Puts the repository root (`tools.sysid`), tools/ (`sysid`), lib/ (sflog, sfcli)
and tools/calibration (plot_mag_xy) on sys.path once for every test here.
リポジトリルート（`tools.sysid`）、tools/（`sysid`）、lib/（sflog・sfcli）、
tools/calibration（plot_mag_xy）を、ここの全試験のために sys.path へ 1 回だけ追加する。
"""

import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[3]
for _path in (
    _REPO_ROOT / "tools" / "calibration",
    _REPO_ROOT / "lib",
    _REPO_ROOT / "tools",
    _REPO_ROOT,
):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
