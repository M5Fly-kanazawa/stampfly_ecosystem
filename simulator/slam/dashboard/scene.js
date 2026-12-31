// 3D view / 3D 表示.
// Room frame: x = heading at boot, y = right, z = up. three.js: X = right, Y = up, Z = backward.
// 部屋の座標系: x = 起動時の機首、y = 右、z = 上。three.js: X = 右、Y = 上、Z = 後ろ。
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { GridPlayer, wrap } from './flight.js';

const at = (x, y, z) => new THREE.Vector3(y, z, -x);
const COLORS = { slam: 0x00a888, raw: 0xe76624, front: 0x338ced, bottom: 0xd28e05, truth: 0xcfd8dc, loop: 0xe05c9a };
export const WIDE = 1.5;      // a view this wide has room for a caption beside the map / この横長さなら地図の横に説明が入る
const ARC_STEPS = 8, MAX_READINGS = 12000;
const PARTS = [ // the measured CAD of the real craft / 実機を採寸した CAD
  ['frame', 0xdfe6e8], ['pcb', 0x20262a], ['m5stamps3', 0xff6a13], ['battery', 0x3a2418], ['battery_adapter', 0x565248],
  ['motor_fl', 0xb9c4c8], ['motor_fr', 0xb9c4c8], ['motor_rl', 0xb9c4c8], ['motor_rr', 0xb9c4c8],
  ['propeller_fl', 0xff8a80], ['propeller_fr', 0xff8a80], ['propeller_rl', 0xff8a80], ['propeller_rr', 0xff8a80]];

// Every forward reading as the arc it means: a surface somewhere at this distance inside the cone.
// 前方の読み 1 つを、それが意味する弧 1 本で描く: 円すいの中のこの距離のどこかに面がある。
class Arcs {
  constructor(scene) {
    this.data = new Float32Array(MAX_READINGS * ARC_STEPS * 6); this.count = 0;
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.data, 3));
    this.lines = new THREE.LineSegments(this.geometry, new THREE.LineBasicMaterial({ color: COLORS.front, transparent: true, opacity: 0.4, depthWrite: false }));
    this.lines.frustumCulled = false; scene.add(this.lines);
  }
  write(target, i, [x, y, yaw], distance, height, half, mount) {
    const sx = x + mount * Math.cos(yaw), sy = y + mount * Math.sin(yaw), base = i * ARC_STEPS * 6;
    for (let k = 0; k < ARC_STEPS; k++) for (const end of [0, 1]) {
      const a = yaw + half * (2 * (k + end) / ARC_STEPS - 1), at = base + (2 * k + end) * 3;
      target[at] = sy + distance * Math.sin(a); target[at + 1] = height; target[at + 2] = -(sx + distance * Math.cos(a));
    }
  }
  push(...reading) { if (this.count < MAX_READINGS) this.write(this.data, this.count++, ...reading); }
  upload() { this.geometry.attributes.position.needsUpdate = true; }
  show(n) { this.geometry.setDrawRange(0, Math.min(n, this.count) * ARC_STEPS * 2); }
}

class Trail {
  constructor(scene, color, opacity) {
    this.data = new Float32Array(MAX_READINGS * 3); this.count = 0;
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.data, 3));
    this.line = new THREE.Line(this.geometry, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    this.line.frustumCulled = false; scene.add(this.line);
  }
  write(target, i, x, y, z) { target[3 * i] = y; target[3 * i + 1] = z; target[3 * i + 2] = -x; }
  push(x, y, z) { if (this.count < MAX_READINGS) this.write(this.data, this.count++, x, y, z); }
  upload() { this.geometry.attributes.position.needsUpdate = true; }
}

let meshes = null;    // the airframe, loaded once / 機体の形。1 度だけ読む

export class Scene {
  constructor(canvas, flight, reduced) {
    this.canvas = canvas; this.flight = flight; this.reduced = reduced;
    this.camera_mode = 'over'; this.layers = { readings: true, walls: true, room: true, corrected: true };
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    const s = this.scene = new THREE.Scene();
    s.background = new THREE.Color(0x060a0e); const [x0, x1, y0, y1] = flight.header.room_bounds, size = this.size = Math.hypot(x1 - x0, y1 - y0);
    s.fog = new THREE.Fog(0x060a0e, 1.2 * size, 2.7 * size);
    s.add(new THREE.HemisphereLight(0xe8f6ff, 0x26323a, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(-2, 5, 3); s.add(sun);
    this.camera = new THREE.PerspectiveCamera(46, 1, 0.02, 200);
    this.controls = new OrbitControls(this.camera, canvas);
    Object.assign(this.controls, { enableDamping: true, maxPolarAngle: 1.52, minDistance: 0.3, maxDistance: 2.2 * size });
    this.controls.addEventListener('start', () => { this.touched = true; });
    this.arcs = [new Arcs(s), new Arcs(s)]; this.height_sum = 0;     // corrected, uncorrected / 補正あり、なし
    this.trails = { slam: new Trail(s, COLORS.slam, 1), est: new Trail(s, COLORS.raw, 0.85), true: new Trail(s, COLORS.truth, 0.45) };
    this.old_path = new Trail(s, COLORS.loop, 0.9);                   // before a closure / ループを閉じる前
    this.used = { hits: 0, frames: 0 };
    this._room(); this._walls(); this._craft(); this._loops();
    this.observer = new ResizeObserver(() => this.resize()); this.observer.observe(canvas.parentElement);
    this.resize(); this.setCamera('over');
  }

  dispose() { // before another flight is shown / 別の飛行を表示する前に片付ける
    this.observer.disconnect(); this.controls.dispose(); this.renderer.dispose(); this.renderer.forceContextLoss();
  }

  resize() {
    const box = this.canvas.parentElement.getBoundingClientRect();
    if (!box.width) return;
    this.renderer.setSize(box.width, box.height, false);
    this.camera.aspect = box.width / box.height; this.camera.updateProjectionMatrix();
    if (!this.touched && this.camera_mode !== 'chase') this.setCamera(this.camera_mode);
  }

  _room() { // what the sensors were simulated from; the SLAM side never sees it / センサの模擬に使った実際の部屋
    const h = this.flight.header, [x0, x1, y0, y1] = h.room_bounds;
    this.center = at((x0 + x1) / 2, (y0 + y1) / 2, 0);
    this.room = new THREE.Group();
    const material = new THREE.LineBasicMaterial({ color: COLORS.truth, transparent: true, opacity: 0.22 });
    // Rock of a plan: only its edges, not the rectangles it is made of / 平面図の岩: 縁だけを描く
    const edge = h.outline.flatMap(([xa, ya, xb, yb]) => [at(xa, ya, 0), at(xb, yb, 0), at(xa, ya, 1), at(xb, yb, 1), at(xa, ya, 0), at(xa, ya, 1), at(xb, yb, 0), at(xb, yb, 1)]);
    this.room.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(edge), material));
    for (const b of h.boxes.filter(b => b.kind !== 'rock')) {
      const z1 = Math.min(b.z_max, 1.0);
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(b.size_y, z1 - b.z_min, b.size_x)), material);
      edges.position.copy(at(b.x, b.y, (b.z_min + z1) / 2)); edges.rotation.y = -b.yaw; this.room.add(edges);
    }
    this.scene.add(this.room);
    const wide = 2 * Math.ceil(1.35 * this.size), grid = new THREE.GridHelper(wide, 2 * wide, 0x15222a, 0x0f1920);
    grid.position.set(this.center.x, -0.004, this.center.z); this.scene.add(grid);
  }

  _walls() {
    const { shape: [nx, ny], cell, origin } = this.flight.header.grid;
    this.grids = [new GridPlayer(this.flight, 'slam'), new GridPlayer(this.flight, 'raw')];
    const box = new THREE.BoxGeometry(cell * 0.92, 1, cell * 0.92); box.translate(0, 0.5, 0);
    const blocks = () => {
      const mesh = new THREE.InstancedMesh(box, new THREE.MeshLambertMaterial({ transparent: true, opacity: 0.5, depthWrite: false }), 6000);
      mesh.frustumCulled = false; mesh.count = 0; this.scene.add(mesh); return mesh;
    };
    this.walls = blocks(); this.old_walls = blocks();   // now, and just before a closure / 今と、ループを閉じる直前
    // Floor known to be free, painted on the ground / 空きと分かった床を地面に塗る
    this.floor_pixels = new Uint8Array(nx * ny * 4);
    this.floor_map = new THREE.DataTexture(this.floor_pixels, ny, nx); this.floor_map.magFilter = THREE.LinearFilter;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(ny * cell, nx * cell),
      new THREE.MeshBasicMaterial({ map: this.floor_map, transparent: true, depthWrite: false }));
    floor.rotation.x = -Math.PI / 2;
    floor.position.copy(at(origin[0] + nx * cell / 2, origin[1] + ny * cell / 2, 0.002)); this.scene.add(floor);
    this.drawn = ''; this.old_drawn = -1;
  }

  _fill_walls(mesh, grid, paint) { // the columns of a map / 地図の柱
    const { shape: [nx, ny], cell, origin } = this.flight.header.grid;
    // The map is the slice at the height the front ToF flew, so the columns end there
    // 地図は前方 ToF が飛んだ高さの断面なので、柱はその高さまで描く
    const top = this.used.hits ? this.height_sum / this.used.hits : 0.5, m = new THREE.Matrix4(), color = new THREE.Color(); let n = 0;
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny && n < 6000; j++) {
      const level = grid.cells[i * ny + j]; if (level < 3) continue;
      m.makeScale(1, level === 4 ? top : top / 3, 1).setPosition(origin[1] + (j + 0.5) * cell, 0, -(origin[0] + (i + 0.5) * cell));
      mesh.setMatrixAt(n, m); mesh.setColorAt(n++, color.set(paint[level - 3]));
    }
    mesh.count = n; mesh.instanceMatrix.needsUpdate = true; if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
  }

  _update_walls(t, stage) {
    const which = this.layers.corrected ? 0 : 1, grid = this.grids[which], loop = this.flight.loops[stage.closing];
    this.grids.forEach(g => g.seek(loop ? loop.t : t, loop && stage.step === 0 ? loop.maps_before : Infinity));
    // While a loop closes, the map from before it stays in view and fades / 閉じる間は直前の地図を残し、薄くしていく
    this.old_walls.visible = !!loop && !which && this.layers.walls && stage.ghost > 0; this.walls.material.opacity = (0.5 + 0.4 * stage.focus) * (loop && !which && stage.step ? stage.u : 1);
    if (this.old_walls.visible) {
      this.old_walls.material.opacity = 0.7 * stage.ghost;
      if (this.old_drawn !== stage.closing) { this.old_drawn = stage.closing; this.old_grid ??= new GridPlayer(this.flight, 'slam'); this.old_grid.seek(loop.t, loop.maps_before); this._fill_walls(this.old_walls, this.old_grid, [0x5a2a42, COLORS.loop]); }
      this.walls.visible = stage.step > 0;
    }
    const stamp = `${which}:${grid.version}`; if (stamp === this.drawn) return; this.drawn = stamp;
    this._fill_walls(this.walls, grid, which ? [0x5c3a26, 0xc9703f] : [0x2a5a5c, 0x4fc9b4]);
    grid.cells.forEach((level, k) => this.floor_pixels.set(level === 2 ? [16, 92, 92, 92] : level === 1 ? [16, 70, 76, 45] : [0, 0, 0, 0], 4 * k));
    this.floor_map.needsUpdate = true;
  }

  _craft() {
    this.craft = new THREE.Group(); this.model = new THREE.Group(); this.craft.add(this.model);
    this.propellers = []; this.craft.rotation.order = 'YXZ'; this.scene.add(this.craft);
    const loader = new STLLoader();
    meshes ??= fetch('meshes.json').then(r => r.json());
    meshes.then(files => { for (const [name, color] of PARTS) {
      const bytes = Uint8Array.from(atob(files[name]), c => c.charCodeAt(0));
      const geometry = loader.parse(bytes.buffer);                          // mm, X left, Y up, Z forward
      geometry.scale(0.001, 0.001, 0.001); geometry.rotateY(Math.PI); geometry.computeVertexNormals();
      const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.1 }));
      if (name.startsWith('propeller')) { // spin about its own centre / 自分の中心で回す
        geometry.computeBoundingBox(); geometry.boundingBox.getCenter(mesh.position);
        geometry.translate(-mesh.position.x, -mesh.position.y, -mesh.position.z);
        this.propellers.push([mesh, /fl|rr/.test(name) ? -1 : 1]);
      }
      this.model.add(mesh);
    } }).catch(error => console.warn('airframe not loaded', error));
    const cone = (color, opacity) => {
      const g = new THREE.ConeGeometry(Math.tan(this.flight.header.tof.fov_deg / 2 * Math.PI / 180), 1, 40, 1, true);
      g.translate(0, -0.5, 0);                       // apex at the origin, opening along -Y / 頂点が原点、-Y へ開く
      return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false }));
    };
    this.front = cone(COLORS.front, 0.38); this.front.rotation.x = Math.PI / 2; this.craft.add(this.front);
    // Where the reading says a surface is: anywhere on this disc / 読みが示す面の位置: この円のどこか
    const edge = new THREE.Mesh(new THREE.RingGeometry(0.205, 0.222, 48), new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide }));
    edge.rotation.x = Math.PI / 2; edge.position.y = -1; this.front.add(edge);
    this.down = cone(COLORS.bottom, 0.2); this.craft.add(this.down);
    this.ring = new THREE.Mesh(new THREE.RingGeometry(0.10, 0.112, 48), new THREE.MeshBasicMaterial({ color: COLORS.bottom, side: THREE.DoubleSide }));
    this.ring.rotation.x = -Math.PI / 2; this.scene.add(this.ring);
    this.ghost = new THREE.Mesh(new THREE.RingGeometry(0.10, 0.108, 48), new THREE.MeshBasicMaterial({ color: COLORS.raw, side: THREE.DoubleSide }));
    this.ghost.rotation.x = -Math.PI / 2; this.scene.add(this.ghost);
    this.route = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0xffffff, dashSize: 0.05, gapSize: 0.04, transparent: true, opacity: 0.8 }));
    this.route.frustumCulled = false; this.scene.add(this.route);
  }

  _loops() { // path nodes that SLAM adjusts, and the places it recognised / SLAM が動かす経路の節点と、見分けた場所
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(2000 * 3), 3));
    this.nodes = new THREE.Points(g, new THREE.PointsMaterial({ color: 0x7af0d8, size: 0.035 }));
    this.nodes.frustumCulled = false; this.scene.add(this.nodes);
    const flat = color => new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, opacity: 0.95 });
    const ring = color => { const m = new THREE.Mesh(new THREE.RingGeometry(0.13, 0.165, 48), flat(color)); m.rotation.x = -Math.PI / 2; this.scene.add(m); return m; };
    this.place_old = ring(COLORS.loop); this.place_new = ring(0x7af0d8);
    this.jump = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 1, 12), flat(COLORS.loop)); this.scene.add(this.jump);
    this.closed = 0; this.moving = null;
  }

  // Lay path and arcs out again as the first `closed` loops corrected them, u of the way to one more.
  // 経路と弧を、最初の closed 個のループで直した位置に置き直す。u は次の 1 個へ進んだ割合。
  _relay(closed, u) {
    const { hits, frames } = this.flight, trail = this.trails.slam, arcs = this.arcs[0];
    if (this.closed === closed && !u && !this.moving) return;
    if (this.closed !== closed || !this.moving) {
      const place = k => {
        const path = new Float32Array(this.used.frames * 3), lines = new Float32Array(Math.min(this.used.hits, MAX_READINGS) * ARC_STEPS * 6);
        for (let i = 0; i < this.used.frames; i++) { const f = frames[i], p = this.flight.relay(f.slam, f.t, k); trail.write(path, i, p[0], p[1], f.h); }
        for (let i = 0; i < lines.length / ARC_STEPS / 6; i++) { const h = hits[i]; arcs.write(lines, i, this.flight.relay(h.slice(2, 5), h[0], k), h[1], h[8], this.half, this.mount); }
        return [path, lines];
      };
      const from = place(closed); this.closed = closed;
      this.moving = u ? { from, to: place(closed + 1) } : null;
      this.old_path.data.set(from[0]); this.old_path.count = this.used.frames; this.old_path.upload();
      trail.data.set(from[0]); arcs.data.set(from[1]);
    }
    if (this.moving) [trail, arcs].forEach((x, k) => { const a = this.moving.from[k], b = this.moving.to[k]; for (let i = 0; i < a.length; i++) x.data[i] = a[i] + (b[i] - a[i]) * u; });
    if (!u) this.moving = null;
    trail.upload(); arcs.upload();
  }

  _update_loops(t, stage, height) {
    const loops = this.flight.loops, shown = stage.closing ?? -1, loop = loops[shown], spots = this.nodes.geometry.attributes.position;
    // One node a second: every tenth frame / 節点は 1 秒に 1 つ: 10 コマごと
    let n = 0; const trail = this.trails.slam.data, last = this.flight.frameIndex(t);
    for (let i = 0; i <= last && n < 2000; i += 10) spots.setXYZ(n++, trail[3 * i], trail[3 * i + 1], trail[3 * i + 2]);
    spots.needsUpdate = true; this.nodes.geometry.setDrawRange(0, n); this.nodes.visible = this.layers.corrected;
    const visible = !!loop && this.layers.corrected; this.place_old.visible = this.place_new.visible = visible; this.jump.visible = visible;
    if (!visible) return;
    // Where the craft believed it was, and where the recognised place says it is / 思っていた位置と、見分けた場所から分かる位置
    const f = this.flight.frames[last], p = this.flight.relay(f.slam, f.t, shown), q = this.flight.relay(f.slam, f.t, shown + 1);
    const from = at(p[0], p[1], height), to = at(q[0], q[1], height), gap = to.clone().sub(from);
    this.place_old.position.copy(from); this.place_new.position.copy(to);
    this.place_old.material.opacity = this.jump.material.opacity = 0.95 * Math.max(stage.ghost, 0.001);
    this.jump.position.copy(from).addScaledVector(gap, 0.5); this.jump.scale.set(1, Math.max(gap.length(), 1e-3), 1);
    this.jump.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), gap.normalize());
  }

  ingest() { // new records into the drawing buffers / 新しい記録を描画用の配列へ
    const { hits, frames, header } = this.flight, half = this.half = header.tof.fov_deg / 2 * Math.PI / 180, mount = this.mount = header.tof.mount_forward;
    for (; this.used.hits < hits.length; this.used.hits++) {
      const [, r, bx, by, byaw, ex, ey, eyaw, h] = hits[this.used.hits];
      this.arcs[0].push([bx, by, byaw], r, h, half, mount); this.arcs[1].push([ex, ey, eyaw], r, h, half, mount);
      this.height_sum += h;
    }
    for (; this.used.frames < frames.length; this.used.frames++) {
      const f = frames[this.used.frames];
      this.trails.slam.push(f.slam[0], f.slam[1], f.h); this.trails.est.push(f.est[0], f.est[1], f.h);
      this.trails.true.push(f.true[0], f.true[1], f.true[2]);
    }
    [...this.arcs, ...Object.values(this.trails)].forEach(x => x.upload());
  }

  setCamera(mode) {
    this.camera_mode = mode; this.touched = false; this.controls.enabled = mode !== 'chase';
    const c = this.center, tall = this.camera.aspect < 1, d = this.size * (this.clear ? 1.1 : 1) * Math.max(0.93, 1.05 / Math.min(1.4, this.camera.aspect));
    const low = this.clear ? 0 : tall ? 1.3 : 0.45; // leaves room for the figures below / 下の数値のために空ける
    if (mode === 'top') { this.camera.position.set(c.x, d * 1.12, c.z + 0.01); this.controls.target.set(c.x, 0, c.z); }
    if (mode === 'over') { this.camera.position.set(c.x - d * 0.42, d * 0.74, c.z + low + d * 0.62); this.controls.target.set(c.x, 0, c.z + low); }
    this.controls.update();
  }

  // stage: closed = loops already applied, closing = index of the one being shown, step 0 before / 1 moving,
  // u = share of the move, ghost = strength of the old map, focus = share of the way to the view from above
  // stage: closed = 反映済みのループの数、closing = いま見せているループ、step 0 = 直す前 / 1 = 直している、
  // u = 動いた割合、ghost = 直前の地図の濃さ、focus = 真上の視点へ寄せた割合
  render(t, playing, seconds, stage) {
    const f = this.flight.frames[this.flight.frameIndex(t)], corrected = this.layers.corrected;
    this._relay(stage.closed, stage.u);
    const n = this.flight.hitCount(t);
    this.arcs.forEach((a, i) => { a.show(n); a.lines.visible = this.layers.readings && (i === 0) === corrected; a.lines.material.opacity = 0.4 - 0.32 * stage.focus; });
    // During a closure only the paths before and after it, and the real one / 閉じる間は、前と後の経路と実際の経路だけ
    this.trails.est.line.visible = !stage.focus || !corrected; this.old_path.line.visible = stage.u > 0 && corrected; this.old_path.line.material.opacity = 0.9 * stage.ghost;
    this.trails.slam.line.material.color.set(corrected && stage.closing !== undefined && !stage.u ? COLORS.loop : COLORS.slam);
    this.old_path.geometry.setDrawRange(0, this.flight.frameIndex(t) + 1);
    const frames = this.flight.frameIndex(t) + 1;
    for (const trail of Object.values(this.trails)) trail.geometry.setDrawRange(0, Math.min(frames, trail.count));
    this.walls.visible = this.layers.walls; this._update_walls(t, stage); this.room.visible = this.trails.true.line.visible = this.layers.room;

    let p = this.flight.poseAt(t, corrected ? 'slam' : 'est', stage.closed);
    if (corrected && stage.u > 0) {
      const b = this.flight.poseAt(t, 'slam', stage.closed + 1), mix = (v, w) => v + (w - v) * stage.u;
      p = { ...p, x: mix(p.x, b.x), y: mix(p.y, b.y), yaw: p.yaw + wrap(b.yaw - p.yaw) * stage.u };
    }
    const q = this.flight.poseAt(t, 'est'); this._update_loops(t, stage, f.h);
    this.craft.position.copy(at(p.x, p.y, Math.max(p.h, 0.02)));
    this.craft.rotation.set(p.pitch, -p.yaw, -p.roll);
    this.model.scale.setScalar(this.camera_mode === 'chase' ? 1 : 3.2);   // 8 cm across: enlarged from afar / 全幅 8 cm なので遠景では拡大
    const flying = f.h > 0.1;
    if (flying && playing && !this.reduced) for (const [mesh, way] of this.propellers) mesh.rotation.y += way * 28 * seconds;
    this.front.visible = flying && f.front !== null; if (f.front) this.front.scale.set(f.front, f.front, f.front);
    this.down.visible = this.ring.visible = flying && f.bottom !== null; if (f.bottom) this.down.scale.setScalar(f.bottom);
    this.ring.position.copy(at(p.x, p.y, f.surface + 0.008));
    this.ghost.position.copy(at(q.x, q.y, 0.01)); this.ghost.visible = corrected && flying && !stage.focus;

    const path = this.flight.paths[this.flight.constructor.count(this.flight.paths, t) - 1];
    this.route.visible = !!path && path.path.length > 1 && ['move', 'return'].includes(f.phase);
    if (this.route.visible && path !== this.shown_path) {
      this.shown_path = path;
      this.route.geometry.setFromPoints(path.path.map(([x, y]) => at(x, y, 0.03))); this.route.computeLineDistances();
    }

    if (this.camera_mode === 'chase') {
      // Behind the craft, following its heading slowly because it keeps looking left and right
      // 機体の後ろから。左右を見続けるので、向きにはゆっくり追従する
      this.chase_yaw = this.chase_yaw ?? p.yaw;
      const diff = Math.atan2(Math.sin(p.yaw - this.chase_yaw), Math.cos(p.yaw - this.chase_yaw));
      this.chase_yaw += diff * Math.min(1, 0.7 * seconds);
      this.camera.position.copy(at(p.x - 0.42 * Math.cos(this.chase_yaw), p.y - 0.42 * Math.sin(this.chase_yaw), p.h + 0.17));
      this.camera.lookAt(at(p.x + 0.25 * Math.cos(this.chase_yaw), p.y + 0.25 * Math.sin(this.chase_yaw), p.h));
    } else {
      this.controls.autoRotate = this.camera_mode === 'over' && playing && !this.touched && !this.reduced;
      this.controls.autoRotateSpeed = 0.35; this.controls.update();
    }
    if (!stage.focus) { this.renderer.render(this.scene, this.camera); return; }
    // A closure is clearest from above: lean the camera there and back / ループは真上からが最も見やすいので、視点を寄せて戻す
    // with a narrow lens from far away, so that walls do not lean / 壁が傾いて見えないよう、遠くから狭い画角で見る
    const { camera } = this, position = camera.position.clone(), turn = camera.quaternion.clone(), fov = camera.fov, w = stage.focus;
    const [x0, x1, y0, y1] = this.flight.header.room_bounds, clear = this.clear, wide = camera.aspect > WIDE, lens = 14, k = Math.tan(lens * Math.PI / 360);
    // Room is left for the caption: at the left on a wide view, below on a narrow one / 説明の分を、横長なら左、縦長なら下に空ける
    // Nothing covers the view on a phone / スマートフォンでは何も重ならない
    const high = Math.max((x1 - x0) * (clear || wide ? 1.2 : 1.75), (y1 - y0) * (wide && !clear ? 1.72 : 1.12) / camera.aspect);
    const x = this.center.x - (wide && !clear ? 0.15 * high * camera.aspect : 0), z = this.center.z + (clear ? 0 : wide ? 0.04 : 0.17) * high, far = high / 2 / k;
    const above = new THREE.Object3D(); above.rotation.set(-Math.PI / 2, 0, 0);
    camera.fov = fov + (lens - fov) * w; const zoom = Math.tan(fov * Math.PI / 360) / Math.tan(camera.fov * Math.PI / 360);
    const start = this.controls.target.clone(), reach = position.clone().sub(start).multiplyScalar(zoom);
    camera.position.copy(start).add(reach).lerp(new THREE.Vector3(x, far, z), w); camera.quaternion.slerp(above.quaternion, w);
    const fog = this.scene.fog; this.scene.fog = null; camera.updateProjectionMatrix();
    this.renderer.render(this.scene, camera);
    this.scene.fog = fog; camera.fov = fov; camera.updateProjectionMatrix();
    this.camera.position.copy(position); this.camera.quaternion.copy(turn);
  }
}
