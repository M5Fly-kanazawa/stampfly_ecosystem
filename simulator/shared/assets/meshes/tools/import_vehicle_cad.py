#!/usr/bin/env python3
"""Build the vehicle body STL files (all parts except the propellers) from the measured CAD assembly.
採寸した CAD の組立（STEP）から、プロペラ以外の機体の STL を作る。

Input / 入力:
  The STEP assembly exported from the developer's SolidCraft model (caliper measurements first).
  It is about 7 MB and is not kept in the repository; vehicle_cad.json records which file was used.
  開発者の SolidCraft のモデル（ノギス実測を優先）から書き出した STEP。約 7 MB あるので
  リポジトリには置かず、どのファイルを使ったかを vehicle_cad.json に記録する。
Output / 出力 (binary STL, mm):
  parts/{frame,pcb,m5stamps3,battery,battery_adapter,motor_fl,motor_fr,motor_rl,motor_rr}.stl
  landing/assets/model/ gets identical copies / 同じ内容の写し
  vehicle_cad.json   source hash, triangle counts and extents / 元ファイルのハッシュ・三角形数・外形

Frames / 座標:
  CAD: X = front, Y = left, Z = up, origin at the top face of the frame deck.
  STL: X = left, Y = up, Z = front, origin 4.25 mm below the deck top (the frame of every reader).
  CAD は X 前・Y 左・Z 上、原点はフレーム中央部の上面。STL は X 左・Y 上・Z 前、原点はその 4.25 mm 下
  （読む側がすべて前提にしている座標）。

Dependencies / 依存: numpy, scipy (through build_propeller.py), cadquery-ocp 7.9 (the 8.0 series lacks TDF_LabelSequence).
Usage / 使い方:  python3 import_vehicle_cad.py --step stampfly.step
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from build_propeller import MESHES_DIR, PARTS_DIR, write_binary_stl

LANDING_DIR = MESHES_DIR.parents[3] / "landing" / "assets" / "model"
RECORD_JSON = MESHES_DIR / "vehicle_cad.json"
STL_HEADER = b"StampFly body part (import_vehicle_cad.py)".ljust(80, b" ")

# Height of the CAD origin (deck top) in the STL frame / STL 座標での CAD 原点（中央部の上面）の高さ
DECK_TOP_Y_MM = 4.25
# Meshing tolerances: distance from the true surface, and the angle between neighbouring facets
# 三角形分割の許容差: 真の面からの距離と、隣り合う面の角度
LINEAR_TOLERANCE_MM = 0.05
ANGULAR_TOLERANCE_RAD = 0.5
# The StampS3A comes from a detailed board model; coarser facets keep the web download small
# StampS3A は細かい基板モデルなので、Web の読み込みを軽くするため粗く分割する
COARSE_COMPONENTS = {"StampS3A": (0.2, 1.2)}

# CAD component -> STL part. Motors are assigned by position, propellers come from build_propeller.py.
# CAD の部品 -> STL の部品。モータは位置で割り当て、プロペラは build_propeller.py が作る。
PART_OF_COMPONENT = {
    "Frame": "frame",
    "PCB": "pcb",
    "FlowBoard": "pcb",
    "Mount": "pcb",
    "StampS3A": "m5stamps3",
    "Battery": "battery",
    "FlyHat": "battery_adapter",
}


def cad_to_stl_frame(points):
    """(front, left, up) -> (left, up, front), with the origin moved to the STL one.
    （前・左・上）を（左・上・前）に並べ替え、原点を STL のものに移す。"""
    return points[:, [1, 2, 0]] + np.array([0.0, DECK_TOP_Y_MM, 0.0])


def part_name(component, points):
    """STL part of one CAD component; motors by position. / STL の部品名。モータは位置で決める。"""
    if component == "Motor":
        front, left = points[:, 0].mean() > 0, points[:, 1].mean() > 0
        return f"motor_{'f' if front else 'r'}{'l' if left else 'r'}"
    return PART_OF_COMPONENT[component]


def triangulate(shape, linear_mm=LINEAR_TOLERANCE_MM, angular_rad=ANGULAR_TOLERANCE_RAD):
    """Triangles of one shape -> (points (n,3), faces (m,3)). / 1 つの形を三角形にする。"""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, linear_mm, False, angular_rad, True)
    points, faces, base = [], [], 0
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face, location = TopoDS.Face_s(explorer.Current()), TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            placement = location.Transformation()
            for i in range(1, mesh.NbNodes() + 1):
                p = mesh.Node(i).Transformed(placement)
                points.append((p.X(), p.Y(), p.Z()))
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                if face.Orientation() == TopAbs_REVERSED:
                    b, c = c, b
                faces.append((a + base - 1, b + base - 1, c + base - 1))
            base += mesh.NbNodes()
        explorer.Next()
    return np.array(points, float).reshape(-1, 3), np.array(faces, int).reshape(-1, 3)


def read_components(step_path):
    """Yield (component name, shape at its assembly position) of the STEP assembly.
    STEP の組立の各部品を（名前、組立位置に置いた形）で返す。"""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    document = TDocStd_Document(TCollection_ExtendedString("stampfly"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(step_path)) != IFSelect_RetDone:
        raise SystemExit(f"cannot read {step_path}")
    reader.Transfer(document)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    roots, components = TDF_LabelSequence(), TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    tool.GetComponents_s(roots.Value(1), components)
    for i in range(1, components.Length() + 1):
        original, label = TDF_Label(), TDataStd_Name()
        tool.GetReferredShape_s(components.Value(i), original)
        original.FindAttribute(TDataStd_Name.GetID_s(), label)
        yield label.Get().ToExtString(), tool.GetShape_s(components.Value(i))


def collect_parts(step_path):
    """Merge the CAD components into the STL parts, in the STL frame. / STL の部品ごとにまとめる。"""
    parts = {}
    for component, shape in read_components(step_path):
        if component.startswith("Propeller"):
            continue
        points, faces = triangulate(shape, *COARSE_COMPONENTS.get(component, ()))
        merged = parts.setdefault(part_name(component, points), [np.zeros((0, 3)), np.zeros((0, 3), int)])
        merged[1] = np.concatenate([merged[1], faces + len(merged[0])])
        merged[0] = np.concatenate([merged[0], cad_to_stl_frame(points)])
    return parts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--step", required=True, type=Path, help="STEP assembly / 組立の STEP")
    ap.add_argument("--cad-revision", default="", help="revision of the CAD project, for the record / CAD の版")
    args = ap.parse_args()

    record = dict(note="generated by import_vehicle_cad.py; do not edit / import_vehicle_cad.py の出力。手で直さない",
                  source_file=args.step.name, cad_revision=args.cad_revision,
                  source_sha256=hashlib.sha256(args.step.read_bytes()).hexdigest(),
                  linear_tolerance_mm=LINEAR_TOLERANCE_MM, angular_tolerance_rad=ANGULAR_TOLERANCE_RAD,
                  coarse_components=COARSE_COMPONENTS, files={})
    for name, (points, faces) in sorted(collect_parts(args.step).items()):
        path = PARTS_DIR / f"{name}.stl"
        write_binary_stl(path, points, faces, STL_HEADER)
        (LANDING_DIR / path.name).write_bytes(path.read_bytes())
        used = points[faces].reshape(-1, 3)
        record["files"][path.name] = dict(triangles=len(faces), min_mm=used.min(0).round(3).tolist(),
                                          max_mm=used.max(0).round(3).tolist())
    RECORD_JSON.write_text(json.dumps(record, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(record, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
