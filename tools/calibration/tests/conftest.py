"""
conftest.py - import path for tools/calibration/tests
tools/calibration/tests の import パス

Puts the code under test (tools/calibration) and lib/ (sflog, sfcli) on sys.path.
試験対象（tools/calibration）と lib/（sflog・sfcli）を sys.path へ追加する。
"""

import sys
from pathlib import Path

_CALIBRATION_DIR = Path(__file__).resolve().parents[1]
_REPO_ROOT = _CALIBRATION_DIR.parents[1]
for _path in (_REPO_ROOT / "lib", _CALIBRATION_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
