#!/usr/bin/env python3
"""Build the transmitter (M5Stack Atom JoyStick) 3D files from the Blender model joystick_model.py.
送信機（M5Stack Atom JoyStick）の 3 次元形状ファイルを、Blender のモデル joystick_model.py から作る。

Output / 出力 (controller/):
  atom_joystick.glb   colours and movable sticks, metres (glTF rule) / 色つき、棒を動かせる。単位は m（glTF の決まり）
  {body,battery,stick_left,stick_right}.stl   shape only (no print), binary, mm / 形だけ（印刷の文字と線は除く）、バイナリ、mm
  controller_model.json   source hash, triangle counts, extents, stick pivots / 元のハッシュ・三角形数・外形・棒の回転中心

Frame / 座標: X = left, Y = up, Z = front (away from the operator), the axes of the vehicle STL files.
  Origin: middle of the width, 28 mm from the far edge of the boards toward the operator, top face of the main board.
  機体の STL と同じ向き（X 左・Y 上・Z 前＝操作者から見て奥）。原点は幅の中央、基板の奥の縁から 28 mm 手前、主基板の上面。

Dependencies / 依存: bpy (Blender as a Python module, or run inside Blender) and numpy.
Usage / 使い方:
  python3 export_joystick.py                       # write the files of controller/ / controller/ のファイルを書く
  python3 export_joystick.py --render joystick.png # draw the written GLB for a visual check / 書いた GLB を描いて目で確かめる
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

import joystick_model
from build_propeller import MESHES_DIR, write_binary_stl

OUT_DIR = MESHES_DIR / "controller"
RECORD_JSON = OUT_DIR / "controller_model.json"
STL_HEADER = b"StampFly transmitter part (export_joystick.py)".ljust(80, b" ")
MM_TO_M = 1e-3
TEXT_CURVE_STEPS = 2        # segments per letter curve; the print is only 1 to 3 mm high / 文字の曲線の分割数（文字は 1〜3 mm）
LATHE_DETAIL = 0.5          # half the segments: at most 0.03 mm from the true circle (radius 12) / 分割を半分に。真円との差は最大 0.03 mm（半径 12）
PRINT_NAMES = ("text", "silk")   # letters and lines 0.03 mm thick, left out of the STL / 厚さ 0.03 mm の文字と線。STL には入れない
RENDER_SIZE = (1200, 750)
RENDER_SAMPLES = 48

# Blender (x right, y front, z up) -> exported frame (x left, y up, z front)
# Blender の座標（x 右・y 奥・z 上）から、書き出す座標（x 左・y 上・z 前）へ
TO_VEHICLE_AXES = Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def part_of(obj, pivots):
    """Name of the exported part an object belongs to. / 物体がどの部品に入るか。"""
    if obj.parent in pivots:
        return pivots[obj.parent]
    if obj.name.split(".")[0] in PRINT_NAMES:
        return "print"
    return "battery" if obj.name.startswith("batt_") else "body"


def merge_parts():
    """Build the model and merge it into one mesh per part, in mm, each about its own origin.
    モデルを組み立て、部品ごとに 1 つのメッシュにまとめる（mm、原点は部品ごと）。"""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    joystick_model.FONT = ""        # built-in font, the same on every PC / どの PC でも同じになる内蔵の書体
    joystick_model.LATHE_DETAIL = LATHE_DETAIL
    root, left, right = joystick_model.build(1.0, lcd="none")
    for curve in bpy.data.curves:
        curve.resolution_u = TEXT_CURVE_STEPS
    pivots = {left: "stick_left", right: "stick_right"}
    origins = {"body": Vector(), "print": Vector(), "battery": Vector(),
               "stick_left": left.location.copy(), "stick_right": right.location.copy()}
    groups = {name: [] for name in origins}
    for obj in bpy.data.objects:
        if obj.type in ("MESH", "FONT"):
            groups[part_of(obj, pivots)].append(obj)
    parts = {name: join(objects, name, origins[name]) for name, objects in groups.items()}
    return parts, origins


def join(objects, name, origin):
    """One mesh object from many, modifiers applied. / 多くの物体を、変形を適用して 1 つにする。"""
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.convert(target="MESH")
    bpy.ops.object.parent_clear(type="CLEAR_KEEP_TRANSFORM")
    bpy.ops.object.join()
    merged = bpy.context.view_layer.objects.active
    merged.data.transform(Matrix.Translation(-origin) @ merged.matrix_world)
    merged.matrix_world = Matrix()
    merged.name = merged.data.name = name
    return merged


def triangles(obj, origin):
    """(points (n,3) in the exported frame [mm], faces (m,3)). / 書き出す座標での点と三角形。"""
    mesh = obj.data
    mesh.calc_loop_triangles()
    points = np.array([TO_VEHICLE_AXES @ (v.co + origin) for v in mesh.vertices], float)
    return points, np.array([t.vertices for t in mesh.loop_triangles], int)


def write_glb(parts, origins, path):
    """GLB in metres: root -> body, print, battery, stick_left, stick_right (origin of a stick = its tilt centre).
    単位 m の GLB。根の下に 5 部品を置き、棒の原点は傾きの中心にする。"""
    root = bpy.data.objects.new("atom_joystick", None)
    bpy.context.scene.collection.objects.link(root)
    # The exporter maps Blender z-up to y-up as (x, z, -y); a half turn about z then gives x left, z front
    # 書き出し処理は (x, z, -y) に並べ替える。先に z 軸まわりに半回転させて x 左・z 前にする
    half_turn = Matrix.Rotation(math.pi, 4, "Z")
    for name, obj in parts.items():
        obj.data.transform(half_turn @ Matrix.Scale(MM_TO_M, 4))
        obj.parent = root
        obj.location = half_turn @ (origins[name] * MM_TO_M)
    bpy.ops.export_scene.gltf(filepath=str(path), export_format="GLB", export_yup=True, export_apply=False,
                              export_animations=False, export_texcoords=False)


def record_of(parts, origins):
    """Write the STL files and collect what the test compares. / STL を書き、試験が比べる値を集める。"""
    source = Path(joystick_model.__file__).read_text(encoding="utf-8")
    record = dict(note="generated by export_joystick.py; do not edit / export_joystick.py の出力。手で直さない",
                  source_file="joystick_model.py", source_sha256=hashlib.sha256(source.encode("utf-8")).hexdigest(),
                  blender_version=bpy.app.version_string, stick_pivot_mm={}, files={})
    for name, obj in sorted(parts.items()):
        if name == "print":
            continue
        points, faces = triangles(obj, origins[name])
        write_binary_stl(OUT_DIR / f"{name}.stl", points, faces, STL_HEADER)
        used = points[faces].reshape(-1, 3)
        record["files"][f"{name}.stl"] = dict(triangles=len(faces), min_mm=used.min(0).round(3).tolist(),
                                              max_mm=used.max(0).round(3).tolist())
        if name.startswith("stick_"):
            record["stick_pivot_mm"][name] = [round(c, 3) for c in TO_VEHICLE_AXES @ origins[name]]
    return record


def render(glb, picture):
    """Read the GLB back and draw it from the operator's side. / GLB を読み直し、操作者の側から描く。"""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(glb))
    scene = bpy.context.scene
    scene.world = bpy.data.worlds.new("world")
    if scene.world.node_tree is None:        # before Blender 5 / Blender 5 より前
        scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs["Color"].default_value = (.20, .21, .23, 1)

    def look_at(obj, position, target):
        scene.collection.objects.link(obj)
        obj.location = position
        obj.rotation_euler = (Vector(target) - Vector(position)).to_track_quat("-Z", "Y").to_euler()

    for position, power, size in (((.18, .22, .30), 1.6, .20), ((-.25, .05, .20), .8, .25), ((0, -.25, .22), .8, .15)):
        light = bpy.data.lights.new("light", "AREA")
        light.energy, light.size = power, size
        look_at(bpy.data.objects.new("light", light), position, (0, 0, 0))
    camera = bpy.data.cameras.new("camera")
    camera.lens, camera.clip_start = 70, .001
    # The importer brings y-up back to z-up: the operator is on the +y side / 読み込みで z 上に戻る。操作者は +y の側
    look_at(bpy.data.objects.new("camera", camera), (-.09, .20, .17), (0, 0, .006))
    scene.camera = bpy.data.objects["camera"]
    scene.render.engine = "CYCLES"
    scene.cycles.samples, scene.cycles.use_denoising = RENDER_SAMPLES, True
    scene.render.resolution_x, scene.render.resolution_y = RENDER_SIZE
    scene.view_settings.view_transform = "AgX"
    scene.render.filepath = str(Path(picture).resolve())
    bpy.ops.render.render(write_still=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--render", metavar="PNG", help="only draw the existing GLB / 既にある GLB を描くだけ")
    args = ap.parse_args()
    glb = OUT_DIR / "atom_joystick.glb"
    if args.render:
        render(glb, args.render)
        return
    OUT_DIR.mkdir(exist_ok=True)
    parts, origins = merge_parts()
    record = record_of(parts, origins)
    write_glb(parts, origins, glb)
    RECORD_JSON.write_text(json.dumps(record, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(record, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
