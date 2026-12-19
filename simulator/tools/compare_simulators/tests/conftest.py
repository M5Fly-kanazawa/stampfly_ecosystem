"""
conftest.py - import path for simulator/tools/compare_simulators/tests
simulator/tools/compare_simulators/tests の import パス

Puts the code under test (simulator/tools/compare_simulators, e.g. sim_io.py)
on sys.path once for every test here.
試験対象（simulator/tools/compare_simulators、sim_io.py など）を、ここの全試験の
ために sys.path へ 1 回だけ追加する。
"""

import sys
from pathlib import Path

_SCRIPT_DIR = Path(__file__).resolve().parents[1]
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))
