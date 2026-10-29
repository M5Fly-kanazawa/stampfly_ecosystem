"""
test_tilt_excite_command.py - `sf sysid tilt-excite` builds the right API line and rejects
out-of-range requests before touching the network.
`sf sysid tilt-excite` が正しい API 行を作り、範囲外の要求をネットワークに触れる前に
拒否することを確認する。
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from sfcli.commands.sysid import build_tilt_command  # noqa: E402


def _args(**overrides):
    base = dict(axis="roll", waveform="sine", freq="0.5", amp=2.0, dur=20.0)
    base.update(overrides)
    return argparse.Namespace(**base)


def test_sine_line():
    line, error = build_tilt_command(_args())
    assert error is None
    assert line == "sysid tilt roll sine 2 0.5 20"


def test_multisine_line_joins_frequencies_with_commas():
    line, error = build_tilt_command(_args(axis="pitch", waveform="multisine",
                                           freq="0.1, 0.2,0.4", amp=3.0, dur=30.0))
    assert error is None
    assert line == "sysid tilt pitch multisine 3 0.1,0.2,0.4 30"


def test_rejects_out_of_range():
    for overrides in (dict(amp=6.5), dict(amp=0.0), dict(dur=3.0), dict(dur=61.0),
                      dict(freq="0.02"), dict(freq="3.5"), dict(freq="0.1,0.2"),
                      dict(waveform="multisine", freq="0.5"),
                      dict(waveform="multisine", freq=",".join(["0.5"] * 9)),
                      dict(freq="abc")):
        line, error = build_tilt_command(_args(**overrides))
        assert error and line == "", overrides
