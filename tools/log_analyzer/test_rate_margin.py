"""
test_rate_margin.py - `sf sysid rate-margin` and its backend (rate_sysid.loop_margins,
simulate_step, closed_loop_step)
`sf sysid rate-margin` とそのバックエンド（loop_margins・simulate_step・closed_loop_step）の試験

 1. loop_margins against values checked separately / 別途確かめた既知の値との一致
 2. step response against closed-form solutions (L = 0, Td = 0, huge Ti: 2nd-order
    system) and convergence under halving the step / 解析解との一致と刻み半減での収束
 3. the command: three plant specifications, missing arguments, unstable pair
    コマンド: 3 通りのプラント指定、引数欠落、不安定な組

Usage:
    pytest test_rate_margin.py
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

_HERE = Path(__file__).resolve().parent
_REPO_ROOT = _HERE.parent.parent
sys.path.insert(0, str(_REPO_ROOT / "lib"))
sys.path.insert(0, str(_HERE))

import rate_sysid as rs  # noqa: E402
from sfcli.commands import sysid  # noqa: E402

GAINS = dict(kp=2.546176e-4, ti=0.4, td=0.00662)


# --- 1. loop_margins known values / 既知の値 ---------------------------------

@pytest.mark.parametrize("plant, gains, wc, pm, gm, w180", [
    ((109170, 0.020, 0.005), GAINS, 25.0, 60.0, 25.2, 212.0),
    ((70000, 0.030, 0.010), GAINS, 16.1, 52.2, 20.9, 84.5),
    ((109170, 0.020, 0.005), dict(kp=1.0e-3, ti=0.7, td=0.002), 66.3, 24.4, 9.2, 122.9),
])
def test_loop_margins_known_values(plant, gains, wc, pm, gm, w180):
    m = rs.loop_margins(*plant, **gains)
    assert m["wc"] == pytest.approx(wc, abs=0.1)
    assert m["pm_deg"] == pytest.approx(pm, abs=0.1)
    assert m["gm_db"] == pytest.approx(gm, abs=0.1)
    assert m["w180"] == pytest.approx(w180, abs=1.0)
    assert rs.margins_stable(m)


def test_margins_stable_flags_unstable_pair():
    m = rs.loop_margins(109170, 0.020, 0.005, kp=5e-3, ti=0.7, td=0.002)
    assert m["pm_deg"] < 0 and m["gm_db"] < 0
    assert not rs.margins_stable(m)
    assert not rs.margins_stable({"wc": None, "pm_deg": None, "gm_db": None, "w180": None})


# --- 2. step response / ステップ応答 -----------------------------------------

def _second_order(b, T, kp):
    """Closed loop b kp / (T s^2 + s + b kp): returns (wn, zeta). / 固有角周波数と減衰比"""
    wn = math.sqrt(b * kp / T)
    return wn, 1.0 / (2.0 * math.sqrt(b * kp * T))


def _analytic(t, wn, zeta):
    if zeta < 1.0:
        wd = wn * math.sqrt(1 - zeta ** 2)
        return 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta * wn / wd * np.sin(wd * t))
    s = wn * math.sqrt(zeta ** 2 - 1)
    p1, p2 = -zeta * wn + s, -zeta * wn - s
    return 1 - (p2 * np.exp(p1 * t) - p1 * np.exp(p2 * t)) / (p2 - p1)


@pytest.mark.parametrize("b, T, kp", [
    (1.0e5, 0.02, 2.0e-3),     # b kp = 200 -> zeta = 0.25 (under-damped / 不足減衰)
    (1.0e5, 0.02, 1.0e-4),     # b kp = 10  -> zeta = 1.12 (over-damped / 過減衰)
])
def test_step_matches_closed_form(b, T, kp):
    wn, zeta = _second_order(b, T, kp)
    t, y = rs.simulate_step(b, T, 0.0, kp, 1.0e12, 0.0, t_end=2.0)
    assert np.max(np.abs(y - _analytic(t, wn, zeta))) < 2e-4
    m = rs.step_metrics(t, y)
    if zeta < 1.0:
        os_true = 100.0 * math.exp(-math.pi * zeta / math.sqrt(1 - zeta ** 2))
        assert m["overshoot_pct"] == pytest.approx(os_true, abs=0.05)
    else:
        assert m["overshoot_pct"] < 0.05


def test_step_converges_under_step_halving():
    # full PID with dead time; compare dt and dt/2 / むだ時間つきの PID 全体で刻み半減を比較
    plant = (70000, 0.030, 0.010)
    a = rs.closed_loop_step(*plant, **GAINS, dt=1 / 4000)
    c = rs.closed_loop_step(*plant, **GAINS, dt=1 / 8000)
    for key in ("overshoot_pct", "rise_s", "settle_s"):
        assert a[key] is not None and c[key] is not None
        assert abs(a[key] - c[key]) <= 0.01 * abs(c[key]), key


def test_step_fractional_delay_and_small_td_are_stable():
    # L not a multiple of dt and a very small Td (stiff derivative filter)
    m = rs.closed_loop_step(109170, 0.020, 0.0033, kp=1e-3, ti=0.7, td=0.0003)
    assert m["overshoot_pct"] < 200 and m["settled"]


def test_unsettled_response_extends_then_stops_at_limit():
    # very slow integral action: not settled in 3 s -> longer run, capped at t_max
    m = rs.closed_loop_step(70000, 0.030, 0.010, kp=2e-4, ti=50.0, td=0.0, t_max=6.0)
    assert m["t_end"] <= 6.0 + 1e-9


# --- 3. the command / コマンド ------------------------------------------------

def _run(capsys, argv):
    top = argparse.ArgumentParser()
    sysid.register(top.add_subparsers())
    args = top.parse_args(["sysid", "rate-margin"] + argv)
    code = args.func(args)
    out = capsys.readouterr()
    return code, out.out + out.err


@pytest.fixture
def fit_json(tmp_path):
    p = tmp_path / "fit.json"
    p.write_text(json.dumps({"axis": "roll", "b": 70000.0, "T": 0.03, "L": 0.01}))
    return str(p)


GAIN_ARGS = ["--kp", "2.546176e-4", "--ti", "0.4", "--td", "0.00662"]


@pytest.mark.parametrize("plant_args", [
    ["--plant", "70000,0.03,0.01"],
    ["--from-specs", "roll"],
    "fit",
])
def test_command_three_plant_specs(capsys, fit_json, plant_args):
    if plant_args == "fit":
        plant_args = ["--fit", fit_json]
    code, out = _run(capsys, plant_args + GAIN_ARGS)
    assert code == 0
    assert "margins:" in out and "UNSTABLE" not in out


def test_command_output_format(capsys):
    code, out = _run(capsys, ["--plant", "70000,0.03,0.01"] + GAIN_ARGS + ["--step"])
    assert code == 0
    assert "plant: b=70000 T=30.0ms L=10.00ms" in out
    assert "PID: kp=2.5462e-04  ti=0.4000  td=0.00662" in out
    assert "margins: wc=16.1 rad/s  PM=52.2 deg  GM=20.9 dB (w180=85 rad/s)" in out
    assert "step: overshoot=" in out and "rise(10-90%)=" in out and "settle(2%)=" in out


@pytest.mark.parametrize("argv", [
    ["--plant", "70000,0.03,0.01", "--kp", "1e-3", "--ti", "0.7"],     # td missing
    ["--plant", "70000,0.03,0.01"],                                      # all gains missing
    GAIN_ARGS,                                                            # no plant
    ["--plant", "70000,0.03,0.01", "--from-specs", "roll"] + GAIN_ARGS,  # two plants
    ["--plant", "70000,0.03"] + GAIN_ARGS,                               # bad plant
    ["--plant", "70000,0.03,0.01", "--kp", "-1", "--ti", "0.7", "--td", "0.002"],
])
def test_command_bad_arguments_exit_1(capsys, argv):
    code, out = _run(capsys, argv)
    assert code == 1
    assert "ERROR" in out


def test_command_unstable_pair_warns_and_skips_step(capsys):
    m = rs.loop_margins(109170, 0.020, 0.005, kp=5e-3, ti=0.7, td=0.002)
    assert not rs.margins_stable(m)            # confirm instability first / 先に不安定を確認
    code, out = _run(capsys, ["--from-specs", "roll", "--kp", "5e-3", "--ti", "0.7",
                              "--td", "0.002", "--step"])
    assert code == 0
    assert "margins:" in out and "UNSTABLE" in out
    assert "step: skipped" in out and "overshoot" not in out
