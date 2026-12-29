// 3D view / 3D 表示.
// Room frame: x = heading at boot, y = right, z = up. three.js: X = right, Y = up, Z = backward.
// 部屋の座標系: x = 起動時の機首、y = 右、z = 上。three.js: X = 右、Y = 上、Z = 後ろ。
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { GridPlayer } from './flight.js';

const at = (x, y, z) => new THREE.Vector3(y, z, -x);
const COLORS = { slam: 0x00a888, raw: 0xe76624, front: 0x338ced, bottom: 0xd28e05, truth: 0xcfd8dc };
const POINTS_PER_HIT = 36, MAX_POINTS = 260000;
const PARTS = [ // the measured CAD of the real craft / 実機を採寸した CAD
  ['frame', 0xdfe6e8], ['pcb', 0x20262a], ['m5stamps3', 0xff6a13], ['battery', 0x3a2418], ['battery_adapter', 0x565248],
  ['motor_fl', 0xb9c4c8], ['motor_fr', 0xb9c4c8], ['motor_rl', 0xb9c4c8], ['motor_rr', 0xb9c4c8],
  ['propeller_fl', 0xff8a80], ['propeller_fr', 0xff8a80], ['propeller_rl', 0xff8a80], ['propeller_rr', 0xff8a80]];

// Fixed pseudo-random numbers: a reading always scatters to the same points.
// 固定の擬似乱数: 同じ読みはいつも同じ点になる。
const random = k => { const s = Math.sin(k * 12.9898 + 78.233) * 43758.5453; return s - Math.floor(s); };

function heightColor(z, out, i) { // one hue, dark (floor) to light (high) / 1 つの色相、床は暗く高いほど明るい
  const u = Math.min(1, Math.max(0, z / 0.85));
  out[i] = 0.01 + 0.72 * u ** 2; out[i + 1] = 0.12 + 0.86 * u; out[i + 2] = 0.20 + 0.66 * u;
}

function dot() { // a soft round point / 縁のやわらかい丸い点
  const c = Object.assign(document.createElement('canvas'), { width: 32, height: 32 }), g = c.getContext('2d');
  const fade = g.createRadialGradient(16, 16, 2, 16, 16, 15); fade.addColorStop(0, '#fff'); fade.addColorStop(0.5, '#fffc'); fade.addColorStop(1, '#fff0');
  g.fillStyle = fade; g.fillRect(0, 0, 32, 32); return new THREE.CanvasTexture(c);
}

class Cloud {
  constructor(scene, size) {
    this.position = new Float32Array(MAX_POINTS * 3); this.color = new Float32Array(MAX_POINTS * 3);
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.position, 3));
    this.geometry.setAttribute('color', new THREE.BufferAttribute(this.color, 3));
    this.points = new THREE.Points(this.geometry, new THREE.PointsMaterial({
      size, map: dot(), vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false }));
    this.points.frustumCulled = false; this.count = 0; this.ends = []; scene.add(this.points);
  }
  push(x, y, z) {
    if (this.count >= MAX_POINTS) return;
    const i = this.count++ * 3;
    this.position[i] = y; this.position[i + 1] = z; this.position[i + 2] = -x;
    heightColor(z, this.color, i);
  }
  close() { this.ends.push(this.count); }
  upload() { this.geometry.attributes.position.needsUpdate = this.geometry.attributes.color.needsUpdate = true; }
  show(n) { this.geometry.setDrawRange(0, n > 0 ? this.ends[n - 1] : 0); }
}

class Trail {
  constructor(scene, color, opacity) {
    this.data = new Float32Array(12000 * 3); this.count = 0;
    this.geometry = new THREE.BufferGeometry();
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.data, 3));
    this.line = new THREE.Line(this.geometry, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    this.line.frustumCulled = false; scene.add(this.line);
  }
  push(x, y, z) { if (this.count < 12000) this.data.set([y, z, -x], 3 * this.count++); }
  upload() { this.geometry.attributes.position.needsUpdate = true; }
}

export class Scene {
  constructor(canvas, flight, reduced) {
    this.canvas = canvas; this.flight = flight; this.reduced = reduced;
    this.camera_mode = 'over'; this.layers = { points: true, walls: true, room: true, corrected: true };
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    const s = this.scene = new THREE.Scene();
    s.background = new THREE.Color(0x060a0e); s.fog = new THREE.Fog(0x060a0e, 9, 20);
    s.add(new THREE.HemisphereLight(0xe8f6ff, 0x26323a, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(-2, 5, 3); s.add(sun);
    this.camera = new THREE.PerspectiveCamera(46, 1, 0.02, 60);
    this.controls = new OrbitControls(this.camera, canvas);
    Object.assign(this.controls, { enableDamping: true, maxPolarAngle: 1.52, minDistance: 0.3, maxDistance: 16 });
    this.controls.addEventListener('start', () => { this.touched = true; });
    this.clouds = [new Cloud(s, 0.024), new Cloud(s, 0.024)];     // corrected, uncorrected / 補正あり、なし
    this.trails = { slam: new Trail(s, COLORS.slam, 1), est: new Trail(s, COLORS.raw, 0.85), true: new Trail(s, COLORS.truth, 0.45) };
    this.used = { hits: 0, frames: 0 };
    this._room(); this._walls(); this._craft(); this._particles();
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement);
    this.resize(); this.setCamera('over');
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
    this.center = at((x0 + x1) / 2, (y0 + y1) / 2, 0); this.size = Math.hypot(x1 - x0, y1 - y0);
    this.room = new THREE.Group();
    const material = new THREE.LineBasicMaterial({ color: COLORS.truth, transparent: true, opacity: 0.22 });
    for (const b of h.boxes) {
      const z1 = Math.min(b.z_max, 1.0);
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(b.size_y, z1 - b.z_min, b.size_x)), material);
      edges.position.copy(at(b.x, b.y, (b.z_min + z1) / 2)); edges.rotation.y = -b.yaw; this.room.add(edges);
    }
    this.scene.add(this.room);
    const grid = new THREE.GridHelper(20, 40, 0x15222a, 0x0f1920);
    grid.position.set(this.center.x, -0.004, this.center.z); this.scene.add(grid);
  }

  _walls() {
    const { shape: [nx, ny], cell, origin } = this.flight.header.grid;
    this.grids = [new GridPlayer(this.flight, 'slam'), new GridPlayer(this.flight, 'raw')];
    const box = new THREE.BoxGeometry(cell * 0.92, 1, cell * 0.92); box.translate(0, 0.5, 0);
    this.walls = new THREE.InstancedMesh(box, new THREE.MeshLambertMaterial({ transparent: true, opacity: 0.16, depthWrite: false }), 6000);
    this.walls.frustumCulled = false; this.scene.add(this.walls);
    // Floor known to be free, painted on the ground / 空きと分かった床を地面に塗る
    this.floor_pixels = new Uint8Array(nx * ny * 4);
    this.floor_map = new THREE.DataTexture(this.floor_pixels, ny, nx); this.floor_map.magFilter = THREE.LinearFilter;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(ny * cell, nx * cell),
      new THREE.MeshBasicMaterial({ map: this.floor_map, transparent: true, depthWrite: false }));
    floor.rotation.x = -Math.PI / 2;
    floor.position.copy(at(origin[0] + nx * cell / 2, origin[1] + ny * cell / 2, 0.002)); this.scene.add(floor);
    this.drawn = '';
  }

  _update_walls(t) {
    const which = this.layers.corrected ? 0 : 1, grid = this.grids[which]; grid.seek(t);
    const stamp = `${which}:${grid.version}`; if (stamp === this.drawn) return; this.drawn = stamp;
    const { shape: [nx, ny], cell, origin } = this.flight.header.grid;
    const m = new THREE.Matrix4(), color = new THREE.Color(); let n = 0;
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
      const level = grid.cells[i * ny + j], p = (i * ny + j) * 4;
      this.floor_pixels.set(level === 2 ? [16, 92, 92, 92] : level === 1 ? [16, 70, 76, 45] : [0, 0, 0, 0], p);
      if (level < 3 || n >= 6000) continue;
      const height = level === 4 ? 0.7 : 0.25;
      m.makeScale(1, height, 1).setPosition(origin[1] + (j + 0.5) * cell, 0, -(origin[0] + (i + 0.5) * cell));
      this.walls.setMatrixAt(n, m);
      this.walls.setColorAt(n++, color.set(level === 4 ? (which ? 0xc9703f : 0x4fc9b4) : 0x2a5a5c));
    }
    this.walls.count = n; this.walls.instanceMatrix.needsUpdate = true;
    if (this.walls.instanceColor) this.walls.instanceColor.needsUpdate = true;
    this.floor_map.needsUpdate = true;
  }

  _craft() {
    this.craft = new THREE.Group(); this.model = new THREE.Group(); this.craft.add(this.model);
    this.propellers = []; this.craft.rotation.order = 'YXZ'; this.scene.add(this.craft);
    const loader = new STLLoader();
    fetch('meshes.json').then(r => r.json()).then(files => { for (const [name, color] of PARTS) {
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

  _particles() {
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(600), 3));
    this.particles = new THREE.Points(g, new THREE.PointsMaterial({ color: 0xffffff, size: 0.016, map: dot(), transparent: true, opacity: 0.8, depthWrite: false }));
    this.particles.frustumCulled = false; this.scene.add(this.particles);
  }

  // Turn new readings into points. One reading only says "something is at this distance inside the
  // cone", so it is drawn as a patch as wide as the cone, not as one exact point.
  // 新しい読みを点にする。1 つの読みが示すのは「円すいの中のこの距離に何かがある」ことだけなので、
  // 正確な 1 点ではなく、円すいの幅の面として描く。
  ingest() {
    const { hits, frames, header } = this.flight, half = header.tof.fov_deg / 2 * Math.PI / 180;
    for (; this.used.hits < hits.length; this.used.hits++) {
      const [, r, bx, by, byaw, ex, ey, eyaw, h] = hits[this.used.hits];
      for (let k = 0; k < POINTS_PER_HIT; k++) {
        const id = this.used.hits * 31 + k, radius = r * Math.tan(half) * Math.sqrt(random(id)), turn = 6.2832 * random(id + 0.5);
        const side = radius * Math.cos(turn), up = h + radius * Math.sin(turn); if (up < 0) continue;
        [[bx, by, byaw], [ex, ey, eyaw]].forEach(([x, y, yaw], c) => {
          const d = r + 0.03 + 0.03 * (random(id + 0.9) - 0.5);
          this.clouds[c].push(x + d * Math.cos(yaw) - side * Math.sin(yaw), y + d * Math.sin(yaw) + side * Math.cos(yaw), up);
        });
      }
      this.clouds.forEach(c => c.close());
    }
    for (; this.used.frames < frames.length; this.used.frames++) {
      const f = frames[this.used.frames];
      this.trails.slam.push(f.slam[0], f.slam[1], f.h); this.trails.est.push(f.est[0], f.est[1], f.h);
      this.trails.true.push(f.true[0], f.true[1], f.true[2]);
    }
    [...this.clouds, ...Object.values(this.trails)].forEach(x => x.upload());
  }

  setCamera(mode) {
    this.camera_mode = mode; this.touched = false; this.controls.enabled = mode !== 'chase';
    const c = this.center, tall = this.camera.aspect < 1, d = this.size * Math.max(0.93, 1.05 / Math.min(1.4, this.camera.aspect));
    const low = tall ? 1.3 : 0.45; // leaves room for the figures below / 下の数値のために空ける
    if (mode === 'top') { this.camera.position.set(c.x, d * 1.12, c.z + 0.01); this.controls.target.set(c.x, 0, c.z); }
    if (mode === 'over') { this.camera.position.set(c.x - d * 0.42, d * 0.74, c.z + low + d * 0.62); this.controls.target.set(c.x, 0, c.z + low); }
    this.controls.update();
  }

  render(t, playing, seconds) {
    const f = this.flight.frames[this.flight.frameIndex(t)], corrected = this.layers.corrected;
    this._update_walls(t);
    const n = this.flight.hitCount(t);
    this.clouds.forEach((c, i) => { c.show(Math.min(n, c.ends.length)); c.points.visible = this.layers.points && (i === 0) === corrected; });
    const frames = this.flight.frameIndex(t) + 1;
    for (const trail of Object.values(this.trails)) trail.geometry.setDrawRange(0, Math.min(frames, trail.count));
    this.walls.visible = this.layers.walls; this.room.visible = this.trails.true.line.visible = this.layers.room;

    const p = this.flight.poseAt(t, corrected ? 'slam' : 'est'), q = this.flight.poseAt(t, 'est');
    this.craft.position.copy(at(p.x, p.y, Math.max(p.h, 0.02)));
    this.craft.rotation.set(p.pitch, -p.yaw, -p.roll);
    this.model.scale.setScalar(this.camera_mode === 'chase' ? 1 : 3.2);   // 8 cm across: enlarged from afar / 全幅 8 cm なので遠景では拡大
    const flying = f.h > 0.1;
    if (flying && playing && !this.reduced) for (const [mesh, way] of this.propellers) mesh.rotation.y += way * 28 * seconds;
    this.front.visible = flying && f.front !== null; if (f.front) this.front.scale.set(f.front, f.front, f.front);
    this.down.visible = this.ring.visible = flying && f.bottom !== null; if (f.bottom) this.down.scale.setScalar(f.bottom);
    this.ring.position.copy(at(p.x, p.y, f.surface + 0.008));
    this.ghost.position.copy(at(q.x, q.y, 0.01)); this.ghost.visible = corrected && flying;

    const path = this.flight.paths[this.flight.constructor.count(this.flight.paths, t) - 1];
    this.route.visible = !!path && path.path.length > 1 && ['move', 'return'].includes(f.phase);
    if (this.route.visible && path !== this.shown_path) {
      this.shown_path = path;
      this.route.geometry.setFromPoints(path.path.map(([x, y]) => at(x, y, 0.03))); this.route.computeLineDistances();
    }
    const spots = this.particles.geometry.attributes.position; this.particles.visible = corrected && flying;
    f.particles.forEach(([x, y], i) => spots.setXYZ(i, y, f.h, -x));
    spots.needsUpdate = true; this.particles.geometry.setDrawRange(0, f.particles.length);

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
    this.renderer.render(this.scene, this.camera);
  }
}
