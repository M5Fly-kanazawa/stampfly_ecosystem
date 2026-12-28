"""Checks of the vehicle body STL files built from the measured CAD.
採寸した CAD から作った機体の STL の検査。

Run / 実行: python3 -m pytest -q simulator/shared/assets/meshes/tools
"""
import json

import numpy as np
import pytest
from test_propeller_mesh import GEOMETRY, MESHES, PARTS, REPO, read_stl

RECORD = json.loads((MESHES / "vehicle_cad.json").read_text())["files"]
MAX_BYTES = 512 * 1024          # downloaded by the public web page / 公開ページが読み込む


@pytest.mark.parametrize("name", sorted(RECORD))
def test_file_matches_the_record_and_the_landing_copy(name):
    tri, _, _ = read_stl(PARTS / name)
    v = tri.reshape(-1, 3)
    assert len(tri) == RECORD[name]["triangles"]
    assert v.min(0) == pytest.approx(RECORD[name]["min_mm"], abs=2e-3)
    assert v.max(0) == pytest.approx(RECORD[name]["max_mm"], abs=2e-3)
    assert (PARTS / name).stat().st_size <= MAX_BYTES
    assert (REPO / "landing" / "assets" / "model" / name).read_bytes() == (PARTS / name).read_bytes()


def test_caliper_heights():
    """Ring top to holder bottom 24.0 mm, holder bottom to StampS3A top 32.0 mm (caliper, 2026-11-28).
    リング上端〜保持部の底 24.0 mm、保持部の底〜StampS3A 上面 32.0 mm（ノギス実測）。"""
    frame, stamp = RECORD["frame.stl"], RECORD["m5stamps3.stl"]
    assert frame["max_mm"][1] - frame["min_mm"][1] == pytest.approx(24.0, abs=0.05)
    assert stamp["max_mm"][1] - frame["min_mm"][1] == pytest.approx(32.0, abs=0.05)


@pytest.mark.parametrize("part", ["fr", "rr", "rl", "fl"])
def test_shaft_top_is_inside_the_hub(part):
    top = read_stl(PARTS / f"motor_{part}.stl")[0].reshape(-1, 3)[:, 1].max()
    centre, half = GEOMETRY["axis_height_mm"], 0.5 * GEOMETRY["hub_height_mm"]
    assert centre - half < top < centre + half
    assert np.sign(GEOMETRY["rotors"][part]["z_mm"]) == (1 if part[0] == "f" else -1)
