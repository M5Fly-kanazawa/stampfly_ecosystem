# M5Stack Atom JoyStick v1.1 (the StampFly transmitter) for Blender
# M5Stack Atom JoyStick v1.1（StampFly の送信機）の Blender モデル
#
# usage / 使い方:  from joystick_model import build;  tx,L,R = build(S)     # S: Blender units per mm / 1 mm あたりの長さ
#   tx   : empty holding the whole transmitter. Its origin is at x=0, y=-28 mm, main board top / 全体を持つ空の物体
#   battery=False leaves the two battery slots empty / battery=False で電池の溝を空にする
#   L, R : pivots of the left and right sticks (rotate these to tilt) / 左右の棒の枢軸（回すと傾く）
#   lcd  : picture on the screen (see joystick_lcd.py). The environment variable LCD or joystick_lcd.png beside this file is
#          used when it is not given; without any picture the screen is dark
#          画面に映す絵（joystick_lcd.py で作る）。省略すると環境変数 LCD、またはこのファイルの隣の joystick_lcd.png を使い、
#          どれも無ければ消灯の画面にする
# Needs Blender's Python (bpy). export_joystick.py makes the GLB and STL files of controller/ from this model.
# Blender の Python（bpy）が要る。controller/ の GLB と STL は export_joystick.py がこのモデルから作る。
#
# Sources of the dimensions / 寸法の出どころ
#   [D] official dimension drawing (size.pdf, vector, scale 1:2), coordinates read from its paths
#       公式の寸法図の線の座標を読んだ値
#   [P] official product photos, measured by eye on the picture (about +-0.5 mm) / 公式の写真から読んだ値（±0.5 mm 程度）
#   https://docs.m5stack.com/en/app/Atom_JoyStick_v1.1
#   pNN below are the numbers given to those photos while measuring. The drawing and the photos are not in this repository.
#   以下の pNN は、読み取りに使った公式写真に付けた番号。寸法図と写真はこのリポジトリに置いていない。
#
# Coordinates [mm] / 座標: x right, y away from the operator (0 = rear edge of the boards), z up (0 = top of the main board)
#                         x 右、y 奥（0 は基板の奥の縁）、z 上（0 は主基板の上面）
import bpy, bmesh, math, os
from mathutils import Vector

ORIGIN = (0.0, -28.0, 0.0)      # origin of the returned object / 返す物体の原点

# ---- heights [mm] / 高さ ----------------------------------------------------------
Z_MAIN = (-1.6, 0.0)            # [D] main board, 1.6 thick / 主基板
Z_BOT = (-5.0, -3.4)            # [D] bottom plate, 1.8 below the main board / 底の板（すき間 1.8）
Z_TOP = (9.0, 10.6)             # [D] top plate on standoffs / 柱の上の板
Z_STICK_TOP = 24.7              # [D] top of the sticks / 棒の頂上
Z_ATOM = (2.7, 15.6)            # [D] AtomS3R
# ---- plan [mm] / 平面 -------------------------------------------------------------
HALF_W = 38.5                   # [D] body 77 wide / 胴の幅 77
CHAMF = 9.0                     # [D] rear corners cut 9 x 9 / 奥の角の面取り
FRONT = -50.5                   # [D] front edge between the lobes / 手前の中央の縁
LOBE = (29.0, -41.5, 13.0)      # [D] circles of the lower boards: centre x, y, radius / 下の板のふくらみ
STICK = (29.0, -42.4)           # [D] stick axes, 58 apart, 46.4 behind the button tips / 棒の軸
BAY = (-25.8, -9.7, -24.3)      # [D] battery slot in the top plate: left end, rear, front (14.6) / 電池の溝
SCREWS = ((-27, -5.5), (27, -5.5), (-35, -27.5), (35, -27.5))   # [D] screws / ねじの位置
BUTTON = (20.0, 3.9, 3.0, 4.0)  # [D] x (40 apart), z, radius (dia 6), sticks out / 黄色いボタン
# ---- batteries / 電池 (two 1S cells standing on their narrow edge / 1S の細長い電池 2 本を縦に立てて入れる) -------------
# Measured by fitting a camera to the photo with one cell in (p10, screws and buttons of this model as known points, rms 5 px);
# the ratios block : cell (length, width) agree with the picture of the bare cell (p01). About +-0.7 mm.
# 1 本差した写真 p10 にカメラを当てはめて読んだ値（このモデルのねじ・ボタンが基準点、残差 5 画素）。コネクタと本体の
# 長さ・幅の比は電池だけの絵 p01 と合う。±0.7 mm 程度
SOCKET_FACE = -25.5             # [P] p10 p04 mouth of the sockets = left end of the slot / 口の面。溝の左端の位置
BATT_Y = (-13.3, -21.0)         # [D] centres of lanes (1) and (2) / 口 (1) (2) の中心
BLOCK = (-25.4, -18.4, 5.9, .4, 11.8)   # [P] connector: x0, x1, thickness, z0, z1 / コネクタ（黒い樹脂）
CELL = (-18.4, 37.2, 5.8, 2.8, 11.75)    # [P] soft cell: x0, x1, thickness (lane 6.1), z0, z1 (9 wide) / 電池本体（幅 9、厚さは溝 6.1 に入る）
SCREEN_C = -38.5                # [D] centre of the screen (y) / 画面の中心
FONT = '/System/Library/Fonts/Supplemental/Arial Rounded Bold.ttf'   # the print is a rounded bold face / 丸い太字
LATHE_DETAIL = 1.0              # factor on the segments of round parts (export_joystick.py uses fewer) / 丸い部品の分割数の倍率


def build(S, battery=True, lcd=None):
    K = S
    mats = {}

    def mat(name, col, rough=.4, metal=0.0, coat=0.0, spec=.5):
        if name not in mats:
            m = bpy.data.materials.new('joy_' + name); m.use_nodes = True
            b = m.node_tree.nodes['Principled BSDF']
            for k, v in (('Base Color', (*col, 1)), ('Roughness', rough), ('Metallic', metal), ('Coat Weight', coat),
                         ('Specular IOR Level', spec)):
                b.inputs[k].default_value = v
            mats[name] = m
        return mats[name]

    mask = mat('mask', (.0065, .0068, .0075), .36, spec=.4)        # black solder mask / 黒い基板
    edge = mat('edge', (.19, .155, .055), .55)                     # main board cut edge, ochre / 主基板の切り口（黄土色）
    edge2 = mat('edge2', (.13, .20, .10), .55)                    # top and bottom plate edges, greenish / 上と底の板の切り口（緑）
    silk = mat('silk', (.72, .72, .70), .65, spec=.2)
    steel = mat('steel', (.55, .56, .57), .30, metal=1)
    tin = mat('tin', (.56, .56, .54), .33, metal=1)                # stick box / 棒の下の金属の箱
    gold = mat('gold', (.72, .47, .13), .32, metal=1)
    hole = mat('hole', (.0015, .0015, .0015), .7, spec=.1)
    plast = mat('plast', (.006, .006, .0065), .40, spec=.35)       # black plastic / 黒い樹脂
    dome_m = mat('dome', (.0065, .0065, .007), .50, spec=.35)
    neck_m = mat('neck', (.004, .004, .0045), .22, spec=.4)
    head_m = mat('head', (.0085, .0085, .009), .72, spec=.3)       # rubber cap / ゴムの頭
    nylon = mat('nylon', (.70, .70, .66), .42)                     # white standoffs / 白い柱
    atom_m = mat('atom', (.47, .48, .49), .48)                     # light grey case / 灰白色の枠
    atom_d = mat('atomd', (.20, .21, .22), .5)
    atom_r = mat('atomr', (.33, .34, .36), .5)
    glass = mat('glass', (.0025, .0028, .0034), .07, coat=.6, spec=.35)     # cover glass of the screen / 画面のガラス
    bezel = mat('bezel', (.010, .010, .012), .22)
    yellow = mat('yellow', (.86, .60, .012), .38)
    ylab = mat('ylab', (.88, .66, .01), .5)
    paper = mat('paper', (.72, .73, .73), .55)
    ink = mat('ink', (.02, .02, .02), .6)
    etch = mat('etch', (.05, .05, .05), .5, metal=.5)
    metal_sp = mat('spacer', (.34, .35, .35), .38, metal=.8)       # spacers between the lower boards [P] p07 / 下の板の間の間隔材
    pad = mat('pad', (.16, .16, .06), .45, metal=.3)               # ring around the screw holes / ねじ穴まわりの輪
    finger = mat('finger', (.38, .33, .16), .4, metal=1)           # gold fingers / 端子
    inside = mat('inside', (.20, .21, .22), .55)

    def grain(m, scale, strength):
        nt = m.node_tree; tc = nt.nodes.new('ShaderNodeTexCoord'); n = nt.nodes.new('ShaderNodeTexNoise')
        n.inputs['Scale'].default_value = scale / K; nt.links.new(tc.outputs['Object'], n.inputs['Vector'])
        bp = nt.nodes.new('ShaderNodeBump'); bp.inputs['Strength'].default_value = strength; bp.inputs['Distance'].default_value = .25 * K
        nt.links.new(n.outputs['Fac'], bp.inputs['Height']); nt.links.new(bp.outputs['Normal'], nt.nodes['Principled BSDF'].inputs['Normal'])
    grain(head_m, 2.6, .3); grain(tin, .7, .12)      # fine grain on the cap; the dome is satin [P] p06 / 頭は細かいざらつき、覆いは滑らか

    col = bpy.context.scene.collection

    def link(name, data, par, loc=(0, 0, 0)):
        o = bpy.data.objects.new(name, data); col.objects.link(o); o.parent = par; o.location = loc
        return o

    tx = link('tx', None, None)
    # a part is modelled in mm; `off` is the mm position of its parent's origin / 部品は mm で作り、off は親の原点の位置
    base = Vector(ORIGIN)

    def V(x, y, z, off):
        return Vector(((x - off[0]) * K, (y - off[1]) * K, (z - off[2]) * K))

    def mesh_obj(name, bm, materials, par, smooth=None):
        me = bpy.data.meshes.new(name); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(me); bm.free()
        for m in materials: me.materials.append(m)
        if smooth is not None:
            for p in me.polygons: p.use_smooth = True
            me.set_sharp_from_angle(angle=math.radians(smooth))
        return link(name, me, par)

    def bevel(o, w, seg=2):
        md = o.modifiers.new('b', 'BEVEL'); md.width = w * K; md.segments = seg; md.limit_method = 'ANGLE'
        md.angle_limit = math.radians(40)
        for p in o.data.polygons: p.use_smooth = True
        o.data.set_sharp_from_angle(angle=math.radians(50))
        md.harden_normals = False
        return o

    def prism(pts, lo, hi, m, side=None, axis='z', par=None, off=None, bev=0, name='p'):
        """extrude a polygon along an axis / 多角形を軸の向きに押し出す。pts: (x,y) for z, (x,z) for y, (y,z) for x"""
        par = par or tx; off = off or base
        bm = bmesh.new()

        def p3(a, b, c):
            return V(*{'z': (a, b, c), 'y': (a, c, b), 'x': (c, a, b)}[axis], off)
        n = len(pts)
        v0 = [bm.verts.new(p3(a, b, lo)) for a, b in pts]
        v1 = [bm.verts.new(p3(a, b, hi)) for a, b in pts]
        bm.faces.new(v0); bm.faces.new(v1)
        for i in range(n):
            f = bm.faces.new((v0[i], v0[(i + 1) % n], v1[(i + 1) % n], v1[i])); f.material_index = 1 if side else 0
        o = mesh_obj(name, bm, [m] + ([side] if side else []), par)
        if bev: bevel(o, bev)
        return o

    def arc(cx, cy, r, a0, a1, n=24):
        return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
                for i in range(n + 1)]

    def rrect(cx, cy, w, h, r, n=8):
        r = min(r, w / 2 - 1e-3, h / 2 - 1e-3)
        out = []
        for sx, sy, a in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
            out += arc(cx + sx * (w / 2 - r), cy + sy * (h / 2 - r), r, a, a + 90, n)
        return out

    def box(x0, x1, y0, y1, z0, z1, m, bev=.15, par=None, off=None, name='b'):
        return prism([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1, m, par=par, off=off, bev=bev, name=name)

    def lathe(prof, m, cx, cy, par, off, n=72, name='l', smooth=35):
        """revolve a profile (r, z) about a vertical axis / 断面を縦の軸まわりに回す"""
        n = round(n * LATHE_DETAIL)
        bm = bmesh.new()
        rings = []
        for r, z in prof:
            if r < 1e-4:
                rings.append([bm.verts.new(V(cx, cy, z, off))])
            else:
                rings.append([bm.verts.new(V(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n), z, off))
                              for k in range(n)])
        for a, b in zip(rings, rings[1:]):
            for k in range(n):
                q = [a[k % len(a)], a[(k + 1) % len(a)], b[(k + 1) % len(b)], b[k % len(b)]]
                q = list(dict.fromkeys(q))
                if len(q) > 2: bm.faces.new(q)
        return mesh_obj(name, bm, [m], par, smooth=smooth)

    def cyl(cx, cy, z0, z1, r, m, bev=.25, n=48, par=None, off=None, name='c'):
        return prism(arc(cx, cy, r, 0, 360, n)[:-1], z0, z1, m, par=par, off=off, bev=bev, name=name)

    # ---- printed letters / 印刷の文字 ------------------------------------------------
    font = bpy.data.fonts.load(FONT) if os.path.exists(FONT) else None

    def text(s, pos, cap, width=None, m=None, rot=(0, 0, 0), par=None, off=None):
        par = par or tx; off = off or base
        cu = bpy.data.curves.new('t', 'FONT'); cu.body = s; cu.align_x = 'CENTER'; cu.align_y = 'BOTTOM_BASELINE'
        if font: cu.font = font
        cu.size = cap / .71 * K; cu.materials.append(m or silk)
        o = link('text', cu, par, V(pos[0], pos[1], pos[2], off)); o.rotation_euler = rot
        if width:
            bpy.context.view_layer.update()
            if o.dimensions.x > 0: o.scale.x = width * K / o.dimensions.x
        return o

    def line(x0, y0, x1, y1, z, w=.22, m=None, name='silk'):
        d = Vector((x1 - x0, y1 - y0)); n = Vector((-d.y, d.x)).normalized() * (w / 2)
        return prism([(x0 + n.x, y0 + n.y), (x1 + n.x, y1 + n.y), (x1 - n.x, y1 - n.y), (x0 - n.x, y0 - n.y)],
                     z, z + .03, m or silk, name=name)

    def ring2d(cx, cy, r, w, z, m=None, name='silk'):
        lathe([(r - w / 2, z), (r - w / 2, z + .03), (r + w / 2, z + .03), (r + w / 2, z)], m or silk, cx, cy, tx, base,
              n=40, name=name)

    # ---- boards / 基板 ----------------------------------------------------------------
    def lower_outline():
        lx, ly, lr = LOBE
        a_side = math.degrees(math.atan2(-31.6 - ly, -37.4 + lx))           # where the side meets the circle / 円との接点
        a_front = math.degrees(math.asin((FRONT - ly) / lr))                # where it meets the front edge / 手前の縁との交点
        p = [(HALF_W - CHAMF, 0), (-(HALF_W - CHAMF), 0), (-HALF_W, -CHAMF), (-HALF_W, -26), (-37.4, -27.1)]
        p += arc(-lx, ly, lr, a_side, 360 + a_front, 48)
        for a, b in ((-18, -12), (-6, 6), (12, 18)):                        # [D] small tongues on the front edge / 手前の小さい舌
            p += [(a, FRONT), (a + 1, FRONT - 1), (b - 1, FRONT - 1), (b, FRONT)]
        p += arc(lx, ly, lr, 180 - a_front, 360 + (180 - a_side), 48)
        p += [(37.4, -27.1), (HALF_W, -26), (HALF_W, -CHAMF)]
        return p

    prism(lower_outline(), *Z_BOT, mask, side=edge2, bev=.12, name='bottom_plate')
    prism(lower_outline(), *Z_MAIN, mask, side=edge, bev=.12, name='main_board')

    # top plate: a C shape, the battery slot is open to the right / 上の板。電池の溝は右が開いた形
    bx, byr, byf = BAY
    half = [(-37.4, -27.3), (-37.4, -29.3), (-36.3, -30.3), (-34.6, -30.3), (-33.3, -29.0)]
    half += arc(-29, -41.5, 13.5, 108.5, 55, 20)
    half += [(-13, -30.4), (-12.3, -30.1), (-12, -29.3), (-12, -26.4)]
    top = [(HALF_W - CHAMF, 0), (-(HALF_W - CHAMF), 0), (-HALF_W, -CHAMF), (-HALF_W, -26)] + half
    top += [(-x, y) for x, y in reversed(half)]
    top += [(HALF_W, -26), (HALF_W, -24.8), (38.0, byf), (bx, byf), (bx, byr)]
    top += arc(34.69, byr + 1.87, 1.87, 270, 405, 16)
    prism(top, *Z_TOP, mask, side=edge2, bev=.12, name='top_plate')

    # ---- screws and standoffs / ねじと柱 --------------------------------------------
    def screw(x, y, z0, z1, r, down=False):
        cyl(x, y, z0, z1, r, steel, bev=.35, name='screw')
        zf = z0 - .02 if down else z1 + .02
        hexpts = [(x + r * .47 * math.cos(math.radians(60 * i)), y + r * .47 * math.sin(math.radians(60 * i))) for i in range(6)]
        prism(hexpts, zf - .03, zf + .03, hole, name='hex')

    for x, y in SCREWS:
        lathe([(1.9, Z_TOP[1]), (1.9, Z_TOP[1] + .04), (2.45, Z_TOP[1] + .04), (2.45, Z_TOP[1])], pad, x, y, tx, base, name='pad')
        screw(x, y, Z_TOP[1], Z_TOP[1] + 2.0, 1.9)                        # [D] cap head on the top plate / 上の板の六角穴付きねじ
        cyl(x, y, 0, Z_TOP[0], 2.5, nylon, name='standoff')
        cyl(x, y, Z_BOT[1], Z_MAIN[0], 2.5, metal_sp, bev=.1, name='spacer')
        screw(x, y, Z_BOT[0] - 1.8, Z_BOT[0], 3.0, down=True)             # [D] bottom heads: 31.5 in total / 裏のねじ頭（全高 31.5）

    # ---- rear edge: buttons, switch, inserts / 奥の縁: ボタン・電源スイッチ・ねじ座 --------
    bxp, bz, br, bout = BUTTON
    for x in (-bxp, bxp):
        box(x - 3.8, x + 3.8, -4.6, -.9, 0, 7.8, tin, bev=.35, name='button_case')
        box(x - 3.0, x + 3.0, -1.0, -.6, .8, 7.0, plast, name='button_face')
        prism(arc(x, bz, br, 0, 360, 48)[:-1], -.9, bout, yellow, axis='y', bev=.45, name='button')
    box(-4.3, 4.3, -4.0, -.1, 0, 4.9, tin, bev=.3, name='switch')
    box(-2.6, 2.6, -.2, .0, 1.3, 3.6, hole, bev=0)
    box(.1, 2.0, -.4, .2, 1.4, 3.4, plast, name='knob')
    for x in (-8, 8):                                                      # [D] M3 inserts / M3 のねじ座
        lathe([(1.55, 0), (2.7, 0), (2.7, 2.2), (2.35, 2.5), (1.55, 2.5), (1.55, 0)], gold, x, -5.5, tx, base, name='insert')
        cyl(x, -5.5, 0, .1, 1.55, hole, bev=0)
    for x in (-13, 13):
        box(x - 1.1, x + 1.1, -3.4, -1.4, 0, .8, nylon, name='led')
    for i in range(6):                                                     # gold fingers at the rear / 奥の端子
        box(-2.9 + i * 1.1, -2.3 + i * 1.1, -2.2, .02, -.05, .06, gold, bev=0)
    for x in (-15, -5, 5, 15):
        for i in range(4):
            box(x - 1.6 + i * .9, x - 1.1 + i * .9, FRONT - .98 if x in (-15, 15) else FRONT - 1.02, FRONT + .8, -.03, .05, finger, bev=0)

    # ---- battery sockets and bay print / 電池の口と溝の中の印刷 -------------------------
    for y0, y1 in ((-16.4, -10.2), (-24.1, -17.9)):
        yc = (y0 + y1) / 2
        box(-37.0, SOCKET_FACE, y0, y1, 0, 8.9, plast, bev=.4, name='socket')
        prism(rrect(yc, 5.3, 4.6, 6.4, 1.4), SOCKET_FACE - .05, SOCKET_FACE + .05, nylon, axis='x', name='socket_rim')
        prism(rrect(yc, 5.3, 3.4, 5.2, 1.0), SOCKET_FACE - .02, SOCKET_FACE + .06, hole, axis='x', name='socket_hole')
        for z in (4.0, 6.6):
            prism(arc(yc, z, .65, 0, 360, 16)[:-1], SOCKET_FACE - .1, SOCKET_FACE + .08, gold, axis='x', name='pin')
    for y0, y1 in ((-15.6, -11.0), (-23.3, -18.7)):                       # [P] p04, pale tongue at the closed end / 閉じた端の白っぽい舌
        if not battery: prism([(-25.75 + .9 * math.cos(math.radians(a)), (y0 + y1) / 2 + (y1 - y0) / 2 * math.sin(math.radians(a))) for a in range(-90, 91, 12)],
              8.9, 8.96, mat('tongue', (.30, .31, .31), .5), name='tongue')
        for dx in (0, 1):                                                  # metal feet of the sockets / 口の足
            box(SOCKET_FACE, SOCKET_FACE + .5, y0 + .6 + dx * 2.4, y0 + 1.2 + dx * 2.4, 0, .35, tin, bev=0)
    if battery:
        foil = mat('batt_foil', (.045, .047, .05), .34, metal=.55)         # dark laminated foil / 暗い灰色の外装
        wrap = mat('batt_wrap', (.075, .36, .035), .32, coat=.4)           # plain green sleeve, no brand / 無地の緑（銘柄は写さない）
        stripe = mat('batt_stripe', (.004, .005, .004), .32, coat=.4)
        for yc in BATT_Y:
            x0, x1, t, z0, z1 = BLOCK
            box(x0, x1, yc - t / 2, yc + t / 2, z0, z1, plast, bev=.45, name='batt_block')
            x0, x1, t, z0, z1 = CELL
            box(x0, x1, yc - t / 2, yc + t / 2, z0, z1, foil, bev=1.0, name='batt_cell')
            # sleeve: both faces and a band over the top edge, black ends / 両面と上の縁に緑の帯、両端は地のまま
            lx0, lx1, lz0, lz1 = x0 + .15, x1 - 2.6, z0 + .9, z1 - .9
            for face in (-1, 1):
                yf = yc + face * t / 2
                prism([(lx0, lz0), (lx1, lz0), (lx1, lz1), (lx0, lz1)], yf - .02, yf + .03, wrap, axis='y', name='batt_label')
                for k in range(5):                                          # slanted black bands / 斜めの黒い帯
                    a = lx0 + 17 + k * 6.6
                    prism([(a, lz0), (a + 2.6, lz0), (a + 7.0, lz1), (a + 4.4, lz1)],
                          yf + face * .025, yf + face * .045, stripe, axis='y', name='batt_band')
            box(lx0, lx1, yc - .9, yc + .9, z1 - .02, z1 + .04, wrap, bev=0, name='batt_top')
    box(-37.3, -36.6, -24.6, -9.6, 0, 8.9, plast, name='socket_back')
    for s, y in (('1', -11.4), ('-', -14.9), ('+', -19.4), ('2', -22.9)):      # [P] p09 print on the socket face / 口の側面の印字
        text(s, (-37.34, y, 2.2), 1.7, rot=(math.radians(90), 0, math.radians(-90)))
    for y0, y1 in ((-16.4, -10.3), (-24.1, -18.0)):                       # [D][P] white outlines on the board / 基板の白い線
        for a in ((-11.5, y0, 36.0, y0), (-11.5, y1, 36.0, y1), (-11.5, y0, -11.5, y1), (36.0, y0, 36.0, y1)):
            line(*a, .02)
    for i, y in enumerate((-11.9, -14.35, -16.8, -19.25, -21.7)):         # [P] pad column, 2.54 pitch / 端の穴の列
        if i == 0:
            prism(rrect(37.2, y, 1.8, 1.8, .1), .02, .06, silk)
        else:
            ring2d(37.2, y, .75, .32, .02)
        cyl(37.2, y, 0, .09, .5, hole, bev=0)
    # fine traces seen in the bay / 溝の中に見える細い配線
    trace = mat('trace', (.02, .022, .026), .3)
    for k in range(5):
        y = -12.2 - k * .7
        line(-8 + k * 2, y, 20 + k, y, .01, .16, trace); line(20 + k, y, 23 + k, y - 2.4, .01, .16, trace)
        line(23 + k, y - 2.4, 23 + k, -22.5 + k * .3, .01, .16, trace)

    # ---- between the boards, small parts / 板の間の部品 ---------------------------------
    for x in (-16.0, 16.0):
        box(x - 2.4, x + 2.4, -30.2, -27.2, 0, 5.0, plast, bev=.25, name='header')
    for sx in (-1, 1):
        box(sx * 36.6 - .9, sx * 36.6 + .9, -34.0, -32.0, 0, 2.0, tin, name='part')
        for i in range(5):                                                 # pin tips under the sticks / 棒の足
            x = sx * 29 - 6 + i * 3
            cyl(x, -35.0, Z_MAIN[0] - 1.1, Z_MAIN[0], .45, tin, bev=.1, n=12)
        for i in range(3):
            box(sx * 31 - 4 + i * 3.2, sx * 31 - 2.4 + i * 3.2, -31.5, -30.6, 0, .7, plast if i % 2 else tin, bev=.1)

    # front edge: USB-C of the board and the two slots / 基板の USB-C と長穴
    def usbc(z, y_face, depth, name):
        prism(rrect(0, z, 9.0, 3.3, 1.55), y_face, y_face + depth, steel, axis='y', bev=.2, name=name)
        prism(rrect(0, z, 7.9, 2.35, 1.15), y_face - .04, y_face + .1, hole, axis='y', name=name + '_hole')
        prism(rrect(0, z, 5.4, .65, .3), y_face - .06, y_face + .1, inside, axis='y', name=name + '_tongue')

    usbc(.95, -51.5, 7.0, 'usb_board')
    for x in (-15, 15):                                                    # [D] slots 4.5 x 1.5 / 長穴
        prism(rrect(x, -49.25, 4.5, 1.5, .75), .01, .05, hole, name='slot')

    # ---- print on the boards / 基板の印刷 [P] p04 --------------------------------------
    zt = Z_TOP[1] + .03
    text('L', (-20.1, -2.9, zt), 1.75)
    text('R', (20.1, -2.9, zt), 1.75)
    text('OFF', (-3.8, -1.65, zt), 1.1, width=2.7)
    text('ON', (3.6, -1.65, zt), 1.1, width=2.0)
    prism(rrect(0, -1.1, 2.9, 1.5, .75), zt, zt + .03, silk, name='silk')   # the switch drawing / スイッチの絵
    prism(rrect(0, -1.1, 2.4, 1.0, .5), zt + .02, zt + .05, hole, name='silk')
    cyl(.65, -1.1, zt + .04, zt + .07, .42, silk, bev=0, n=20)
    text('Atom JoyStick', (0, -6.9, zt), 2.05, width=18.6)
    text('1526.', (14.8, -6.9, zt), 1.8, width=4.6, m=mat('silkdim', (.30, .30, .29), .6))
    for s, y in (('1', -13.2), ('2', -21.3)):
        ring2d(-29.0, y, 1.22, .24, zt)
        text(s, (-29.0, y - .68, zt), 1.35)
    text('Press = RESET', (-18.7, -26.55, zt), 1.2, width=11.6)
    text('Hold 2S = BOOT', (-18.7, -28.5, zt), 1.2, width=11.8)
    for a in ((-14.4, -29.0, -14.3, -29.7), (-14.3, -29.7, -13.3, -29.9), (-13.3, -29.9, -13.8, -29.45), (-13.3, -29.9, -13.9, -30.25)):
        line(*a, zt, .18)
    # underside / 裏面 [P] p05 (seen from below / 下から見た向き)
    zb = Z_BOT[0] - .03
    flip = (math.radians(180), 0, math.radians(180))
    text('Atom JoyStick', (0, -30.0, zb), 2.6, width=23, rot=flip)
    text('Unit', (0, -11.6, zb), 2.3, rot=flip)
    text('R', (17, -2.8, zb), 1.7, rot=flip); text('L', (-17, -2.8, zb), 1.7, rot=flip)

    # ---- AtomS3R ----------------------------------------------------------------------
    a0, a1 = Z_ATOM
    yf, yr = -50.4, -26.4
    yc = (yf + yr) / 2
    prism(rrect(0, yc, 24, 24, 3.0), a0, 7.65, atom_m, bev=.45, name='atom_low')
    prism(rrect(0, yc, 24, 24, 3.0), 7.85, a1, atom_m, bev=.6, name='atom_case')
    prism(rrect(0, yc, 23.5, 23.5, 2.8), 7.6, 7.9, atom_d, name='atom_seam')
    prism(rrect(0, SCREEN_C, 17.8, 17.8, .7), a1 - .05, a1 + .02, atom_r, name='bezel')
    prism(rrect(0, SCREEN_C, 16.6, 16.6, .35), a1 - .05, a1 + .04, bezel, name='bezel_in')
    prism(rrect(0, SCREEN_C, 16.2, 16.2, .3), a1, a1 + .06, glass, name='screen')
    # the LCD in flight, 15.2 mm square, lit by itself (picture from joystick_lcd.py) / 飛行中の液晶。自分で光る 15.2 mm 角の面
    asked = lcd or os.environ.get('LCD')
    lcd = asked or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'joystick_lcd.png')
    if os.path.exists(lcd):
        m = bpy.data.materials.new('lcd'); m.use_nodes = True; nt = m.node_tree; nt.nodes.clear()
        ti = nt.nodes.new('ShaderNodeTexImage'); ti.image = bpy.data.images.load(lcd); em = nt.nodes.new('ShaderNodeEmission'); em.inputs['Strength'].default_value = 1.1
        gl = nt.nodes.new('ShaderNodeBsdfGlossy'); gl.inputs['Roughness'].default_value = .08; gl.inputs['Color'].default_value = (.03, .03, .03, 1)
        ad = nt.nodes.new('ShaderNodeAddShader'); mo = nt.nodes.new('ShaderNodeOutputMaterial')
        nt.links.new(ti.outputs['Color'], em.inputs['Color']); nt.links.new(em.outputs[0], ad.inputs[0]); nt.links.new(gl.outputs[0], ad.inputs[1]); nt.links.new(ad.outputs[0], mo.inputs['Surface'])
        o = prism(rrect(0, SCREEN_C, 15.2, 15.2, .01), a1 + .06, a1 + .08, m, name='lcd')
        me = o.data; uv = me.uv_layers.new(name='UVMap'); xs = [v.co.x for v in me.vertices]; ys = [v.co.y for v in me.vertices]
        for l in me.loops:
            c = me.vertices[l.vertex_index].co; uv.data[l.index].uv = ((c.x - min(xs)) / (max(xs) - min(xs)), (c.y - min(ys)) / (max(ys) - min(ys)))
    elif asked and asked != 'none':                                        # a wrong path must not end in a dark screen / 指定の誤りを消灯の画面で終わらせない
        raise SystemExit('LCD picture not found (make it with joystick_lcd.py, or LCD=none for a dark screen): ' + lcd)
    for x in (-7.7, 7.7):
        box(x - 1.3, x + 1.3, -47, -30, 0, a0, plast, name='atom_pins')
    # front face: hazard label, USB-C, Grove socket / 手前の面: 黄黒の札、USB-C、Grove の口
    prism(rrect(0, 13.4, 18.4, 2.6, .5), yf - .05, yf + .05, ink, axis='y', name='label_rim')
    prism(rrect(0, 13.4, 18.0, 2.2, .35), yf - .08, yf, ylab, axis='y', name='label')
    for i in range(6):                                                     # [P] p06, black slanted stripes / 黒の斜め縞
        x = -8.8 + i * 3.2
        q = [(x + 1.3, 12.33), (x + 2.75, 12.33), (x + .95, 14.47), (x - .5, 14.47)]
        prism([(max(-8.9, min(8.9, a)), b) for a, b in q], yf - .11, yf - .02, ink, axis='y', name='stripe')
    # notch around the upper USB-C with the edge of its board / USB-C まわりの切り欠きと基板の縁
    prism([(-5.4, 7.9), (5.4, 7.9), (5.4, 12.0), (-5.4, 12.0)], yf - .05, yf + .1, hole, axis='y', name='notch')
    prism([(-5.3, 7.95), (5.3, 7.95), (5.3, 8.75), (-5.3, 8.75)], yf - .09, yf, edge2, axis='y', name='atom_board')
    usbc(10.45, yf - .12, 2.0, 'usb_atom')
    prism([(-6.2, 2.75), (6.2, 2.75), (6.2, 7.6), (-6.2, 7.6)], yf - .05, yf + .1, hole, axis='y', name='grove_bg')
    prism([(-5.6, 2.9), (5.6, 2.9), (5.6, 7.4), (4.4, 7.4), (4.4, 7.9), (-4.4, 7.9), (-4.4, 7.4), (-5.6, 7.4)],
          yf - .35, yf + .1, nylon, axis='y', bev=.15, name='grove')
    prism(rrect(0, 5.0, 8.8, 3.1, .25), yf - .39, yf - .3, inside, axis='y', name='grove_in')
    for x in (-3.0, -1.0, 1.0, 3.0):
        box(x - .28, x + .28, yf - .55, yf - .3, 4.55, 5.1, steel, bev=.05)
    text('M5', (-12.04, yc + 4, 9.3), 3.3, m=atom_d, rot=(math.radians(90), 0, math.radians(-90)))
    # rear face: certification sticker / 奥の面: 認証の札 [P] p08
    prism([(-8, 5.0), (8, 5.0), (8, 13.6), (-8, 13.6)], yr - .05, yr + .05, paper, axis='y', name='sticker')
    back = (math.radians(90), 0, math.radians(180))
    text('CE  FC', (-.5, yr + .08, 10.6), 2.4, m=ink, rot=back)
    text('AtomS3R', (6.3, yr + .08, 9.3), 1.4, width=7.6, m=ink, rot=(math.radians(90), math.radians(-90), math.radians(180)))
    text('FCC ID:2AN3WM5ATOMS3R', (-.6, yr + .08, 5.6), .9, width=13, m=ink, rot=back)

    # ---- sticks / 操作の棒 --------------------------------------------------------------
    pivots = []
    PIVOT_Z = 5.0                                  # tilt axis inside the metal box / 傾きの中心（金属の箱の中）
    for sx in (-1, 1):
        cx, cy = sx * STICK[0], STICK[1]
        # metal box with the Hall sensors [D][P]: 16.4 x 15.3 x 7.4 / 下の金属の箱
        prism(rrect(cx, cy, 16.4, 15.3, .7), .35, 7.3, tin, bev=.3, name='stick_box')
        for dx in (-7.0, -2.5, 2.5, 7.0):
            box(cx + dx - .6, cx + dx + .6, cy - 7.4, cy + 7.4, 0, .4, tin, bev=.1)
        # front and rear faces: black top window and two small square holes / 前後の面の黒い窓と小さな四角穴
        for yy in (cy - 7.65, cy + 7.65):
            prism([(cx - 5.1, 4.3), (cx + 5.1, 4.3), (cx + 5.1, 7.4), (cx - 5.1, 7.4)], yy - .12, yy + .12, plast, axis='y')
            for dx in (-5.35, 5.35):                                       # [P] slits beside the window / 窓の脇の切れ目
                prism([(cx + dx - .12, 2.0), (cx + dx + .12, 2.0), (cx + dx + .12, 7.3), (cx + dx - .12, 7.3)], yy - .14, yy + .14, hole, axis='y')
            for dx in (-6.4, 6.4):
                prism(rrect(cx + dx, 3.0, 1.1, 1.3, .1), yy - .08, yy + .08, hole, axis='y')
            prism(rrect(cx, .9, 1.6, 2.2, .7), yy - .5, yy + .5, tin, axis='y', bev=.2)
        # side face print / 側面の刻印: HALL (right), K-SILVER (left) [P] p07 p09
        xs = cx + sx * 8.23
        text('HALL' if sx > 0 else 'K-SILVER', (xs, cy, 3.7), 1.9 if sx > 0 else 1.7, width=5.2 if sx > 0 else 8.6, m=etch,
             rot=(math.radians(90), 0, math.radians(90 if sx > 0 else -90)))
        prism(rrect(cy, 1.2, 2.0, 2.4, .9), xs - .1, xs + .12, nylon, axis='x', name='pin_cover')
        # black gimbal above the box / 箱の上の黒い受け
        lathe([(7.2, 7.25), (6.9, 7.9), (5.6, 8.7), (3.6, 9.35), (0, 9.5)], plast, cx, cy, tx, base, name='gimbal')
        pv = link('pivot', None, tx, V(cx, cy, PIVOT_Z, base))
        off = (cx, cy, PIVOT_Z)
        cyl(cx, cy, 7.0, 16.6, 2.0, neck_m, par=pv, off=off, name='stem')
        # dome: rim dia 24 at z 11.4, meets the neck (dia 9.2) at z 17.4. Profile = the curve of the front view [D]
        # 半球の覆い: 縁 φ24（z 11.4）、首 φ9.2 との境が z 17.4。断面は正面図の曲線そのまま
        P0, P1, P2, P3 = (12.0, 11.4), (10.65, 14.47), (7.89, 16.71), (4.6, 17.4)

        def bz(t):
            return tuple((1 - t) ** 3 * P0[i] + 3 * (1 - t) ** 2 * t * P1[i] + 3 * (1 - t) * t * t * P2[i] + t ** 3 * P3[i] for i in (0, 1))
        outer = [bz(i / 18) for i in range(19)]
        inner = [(r - .85, max(11.4, z - .35)) for r, z in outer[::-1]]
        lathe([(4.4, 17.4)] + outer[::-1] + [(11.5, 11.4)] + inner[::-1] + [(3.6, 16.4)], dome_m, cx, cy, pv, off, n=96, name='dome')
        lathe([(4.9, 17.1), (4.65, 17.8), (4.55, 18.6), (4.55, 21.0), (5.0, 21.5)], neck_m, cx, cy, pv, off, name='neck')
        # head: dia 18, 3.3 thick, rounded rim, raised ring and hollow centre [D][P]
        # 頭: φ18、厚 3.3、縁は丸い。上面は輪の内側がくぼむ
        zt_ = Z_STICK_TOP
        head = [(0, 21.4), (7.4, 21.4)]
        head += [(7.45 + 1.55 * math.sin(math.radians(a)), 23.05 - 1.65 * math.cos(math.radians(a))) for a in (15, 35, 55, 75, 90)]
        head += [(7.45 + 1.55 * math.cos(math.radians(a)), 23.05 + 1.65 * math.sin(math.radians(a))) for a in (15, 35, 55, 75, 90)]
        head += [(6.75, zt_), (6.5, zt_ - .45), (6.25, zt_ - .75), (6.0, zt_ - .55), (5.5, zt_ - .6), (3.5, zt_ - .85), (0, zt_ - .95)]
        lathe(head, head_m, cx, cy, pv, off, n=96, name='head', smooth=50)
        lathe([(8.9, 23.0), (9.03, 23.05), (8.9, 23.1)], plast, cx, cy, pv, off, n=96, name='head_seam')
        pivots.append(pv)
    bpy.context.view_layer.update()
    return tx, pivots[0], pivots[1]
