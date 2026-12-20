"""
conftest.py - import path for lib/sfcli/tests
lib/sfcli/tests の import パス

Puts lib/ on sys.path once, so every test here can `from sfcli.commands import X`
without its own sys.path edit.
lib/ を sys.path に 1 回だけ追加する。各試験が自前の sys.path 編集なしに
`from sfcli.commands import X` できるようにする。
"""

import sys
from pathlib import Path

_LIB_DIR = Path(__file__).resolve().parents[2]
if str(_LIB_DIR) not in sys.path:
    sys.path.insert(0, str(_LIB_DIR))
