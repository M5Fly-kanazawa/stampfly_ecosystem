// The recorded (or arriving) flight, and its state at any moment.
// 記録した（または届きつつある）飛行と、任意の時刻の状態。
// Record types are written by simulator/slam/mission.py. / 記録の種類は mission.py が書く。

export class Flight {
  constructor() {
    this.header = null; this.summary = null;
    this.frames = []; this.maps = []; this.events = []; this.paths = [];
    // Every forward reading: [t, distance, best x y yaw, firmware x y yaw, height]
    this.hits = [];
  }

  add(r) {
    if (r.type === 'header') this.header = r;
    else if (r.type === 'frame') {
      this.frames.push(r);
      if (r.front !== null && !['boot', 'takeoff'].includes(r.phase))
        this.hits.push([r.t, r.front, ...r.best, r.est[0], r.est[1], r.est[3], r.h]);
    }
    else if (r.type === 'hit') this.hits.push([r.t, r.front, ...r.best, ...r.est, r.h]);
    else if (r.type === 'map') this.maps.push(r);
    else if (r.type === 'event') this.events.push(r);
    else if (r.type === 'path') this.paths.push(r);
    else if (r.type === 'summary') this.summary = r;
  }

  get start() { return this.frames[0]?.t ?? 0; }
  get end() { return this.frames.at(-1)?.t ?? 0; }

  // Number of items with time <= t (items are in time order) / 時刻 t 以前の項目の数
  static count(items, t, time = item => item.t) {
    let low = 0, high = items.length;
    while (low < high) { const mid = (low + high) >> 1; if (time(items[mid]) <= t) low = mid + 1; else high = mid; }
    return low;
  }
  hitCount(t) { return Flight.count(this.hits, t, h => h[0]); }
  frameIndex(t) { return Math.max(0, Flight.count(this.frames, t) - 1); }

  // Pose between two frames, so 10 Hz data moves smoothly / 2 コマの間を補間して滑らかに動かす
  poseAt(t, key) {
    const i = this.frameIndex(t), a = this.frames[i], b = this.frames[i + 1] ?? a;
    const u = b === a ? 0 : Math.min(1, Math.max(0, (t - a.t) / (b.t - a.t)));
    const mix = (p, q) => p + (q - p) * u;
    const turn = (p, q) => p + wrap(q - p) * u;
    const A = a[key], B = b[key], yaw = A.length - 1;
    return { x: mix(A[0], B[0]), y: mix(A[1], B[1]), yaw: turn(A[yaw], B[yaw]),
             h: mix(a.h, b.h), roll: mix(a.roll, b.roll), pitch: mix(a.pitch, b.pitch) };
  }
}

export const wrap = a => ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;

// Occupancy map rebuilt from its changes; seeking backwards starts over.
// 変化分から組み立てる占有格子地図。過去へ戻るときは最初から作り直す。
// Levels: 0 unknown, 1 probably free, 2 free, 3 probably occupied, 4 occupied.
export class GridPlayer {
  constructor(flight, key) {
    this.flight = flight; this.key = key; this.applied = 0; this.version = 0;
    const [nx, ny] = flight.header.grid.shape;
    this.cells = new Uint8Array(nx * ny);
  }
  seek(t) {
    const target = Flight.count(this.flight.maps, t);
    if (target === this.applied) return;
    if (target < this.applied) { this.cells.fill(0); this.applied = 0; }
    for (; this.applied < target; this.applied++)
      for (const code of this.flight.maps[this.applied][this.key]) this.cells[Math.floor(code / 5)] = code % 5;
    this.version++;
  }
}
