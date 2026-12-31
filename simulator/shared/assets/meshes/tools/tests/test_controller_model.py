"""Checks of the transmitter 3D files made from the Blender model.
Blender のモデルから作った送信機の 3 次元形状ファイルの検査。

Run / 実行: python3 -m pytest -q simulator/shared/assets/meshes/tools   (numpy only, no Blender)
"""
import hashlib
import json
import struct

import numpy as np
import pytest
from test_propeller_mesh import MESHES, read_stl

CONTROLLER = MESHES / "controller"
RECORD = json.loads((CONTROLLER / "controller_model.json").read_text(encoding="utf-8"))
MAX_BYTES = 2 * 1024 * 1024
FLOAT_COMPONENT = 5126          # glTF component type / glTF の数値の型


def read_glb_nodes():
    """Name -> (translation [m], vertices (n,3) [m] about the node origin). / 節点名 -> （位置、頂点）。"""
    data = (CONTROLLER / "atom_joystick.glb").read_bytes()
    magic, version, length = struct.unpack_from("<4sII", data)
    assert (magic, version, length) == (b"glTF", 2, len(data))
    json_length = struct.unpack_from("<I", data, 12)[0]
    gltf, binary = json.loads(data[20:20 + json_length]), data[20 + json_length + 8:]
    nodes = {}
    for node in gltf["nodes"]:
        points = [np.zeros((0, 3))]
        for primitive in gltf["meshes"][node["mesh"]]["primitives"] if "mesh" in node else []:
            accessor = gltf["accessors"][primitive["attributes"]["POSITION"]]
            assert accessor["componentType"] == FLOAT_COMPONENT
            start = gltf["bufferViews"][accessor["bufferView"]].get("byteOffset", 0) + accessor.get("byteOffset", 0)
            points.append(np.frombuffer(binary, "<f4", 3 * accessor["count"], start).reshape(-1, 3))
        nodes[node["name"]] = (np.array(node.get("translation", (0, 0, 0))), np.concatenate(points))
    return nodes


def test_files_were_made_from_the_current_model():
    """After changing joystick_model.py, run export_joystick.py. / joystick_model.py を変えたら export_joystick.py を実行する。"""
    source = (MESHES / "tools" / RECORD["source_file"]).read_text(encoding="utf-8")
    assert hashlib.sha256(source.encode("utf-8")).hexdigest() == RECORD["source_sha256"]


@pytest.mark.parametrize("name", sorted(RECORD["files"]))
def test_stl_matches_the_record_and_the_glb(name):
    tri, _, _ = read_stl(CONTROLLER / name)
    v = tri.reshape(-1, 3)
    assert len(tri) == RECORD["files"][name]["triangles"]
    assert v.min(0) == pytest.approx(RECORD["files"][name]["min_mm"], abs=2e-3)
    assert v.max(0) == pytest.approx(RECORD["files"][name]["max_mm"], abs=2e-3)
    assert (CONTROLLER / name).stat().st_size <= MAX_BYTES
    origin, points = read_glb_nodes()[name.removesuffix(".stl")]
    assert 1e3 * (origin + points.min(0)) == pytest.approx(v.min(0), abs=2e-3)
    assert 1e3 * (origin + points.max(0)) == pytest.approx(v.max(0), abs=2e-3)


def test_official_dimensions():
    """Official drawing: 84 mm over the round fronts, 31.5 mm high, sticks 58 mm apart. / 公式の寸法図の値。"""
    low = np.min([f["min_mm"] for f in RECORD["files"].values()], axis=0)
    high = np.max([f["max_mm"] for f in RECORD["files"].values()], axis=0)
    left, right = (RECORD["stick_pivot_mm"][s] for s in ("stick_left", "stick_right"))
    assert high[0] - low[0] == pytest.approx(84.0, abs=0.1)
    assert high[1] - low[1] == pytest.approx(31.5, abs=0.1)
    assert left[0] - right[0] == pytest.approx(58.0, abs=1e-3)


@pytest.mark.parametrize("stick", ["stick_left", "stick_right"])
def test_stick_turns_about_its_pivot(stick):
    """The node origin is the recorded pivot and lies on the stick axis. / 節点の原点が記録の回転中心で、棒の軸の上にある。"""
    origin, points = read_glb_nodes()[stick]
    assert 1e3 * origin == pytest.approx(RECORD["stick_pivot_mm"][stick], abs=2e-3)
    assert (points.min(0) + points.max(0))[[0, 2]] == pytest.approx([0.0, 0.0], abs=2e-6)
