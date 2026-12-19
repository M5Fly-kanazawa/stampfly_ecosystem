"""
conftest.py - pytest fixtures and import path for tools/log_analyzer/tests
tools/log_analyzer/tests の pytest フィクスチャと import パス

The synthetic-bundle builder and the reference-bundle path are plain
functions/constants in synthetic_log.py (importable from other test folders
too); this file only wraps them as fixtures and puts the code under test
(tools/log_analyzer) and lib/ (sflog, sfcli) on sys.path once for every test.
合成一式の組み立てと基準一式のパスは synthetic_log.py の素の関数・定数
（他の tests フォルダからも import できる）。このファイルはそれらを
フィクスチャにし、試験対象（tools/log_analyzer）と lib/（sflog・sfcli）を
全試験のために sys.path へ 1 回だけ追加する。
"""

import sys
from pathlib import Path

import pytest

_TESTS_DIR = Path(__file__).resolve().parent
_LOG_ANALYZER_DIR = _TESTS_DIR.parent
_REPO_ROOT = _LOG_ANALYZER_DIR.parent.parent
for _path in (_REPO_ROOT / "lib", _LOG_ANALYZER_DIR, _TESTS_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from synthetic_log import REFERENCE_BUNDLE, write_synthetic_bundle  # noqa: E402


@pytest.fixture
def synthetic_bundle(tmp_path) -> Path:
    """Path to a freshly written synthetic `flight_synthetic.sflog.zip`.
    書きたての合成一式 `flight_synthetic.sflog.zip` のパス。"""
    return write_synthetic_bundle(tmp_path / "flight_synthetic.sflog.zip")


@pytest.fixture
def reference_bundle() -> Path:
    """Path to the real-vehicle reference bundle (skips if missing).
    実機由来の基準一式のパス（無ければ skip）。"""
    if not REFERENCE_BUNDLE.exists():
        pytest.skip(f"reference bundle missing: {REFERENCE_BUNDLE}")
    return REFERENCE_BUNDLE
