// Flat panels: sensor view, maps and time plots, drawn on canvases.
// 平面の表示: センサの見え方、地図、時間のグラフ。
import { wrap } from './flight.js';

const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const color = Object.fromEntries(['slam', 'raw', 'front', 'bottom', 'truth', 'loop', 'ink', 'quiet', 'line', 'panel'].map(n => [n, css('--' + n)]));
const FONT = '13px "Hiragino Sans", "Noto Sans JP", system-ui, sans-serif';

function begin(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight, k = Math.min(devicePixelRatio, 2);
  if (canvas.width !== Math.round(w * k) || canvas.height !== Math.round(h * k)) { canvas.width = Math.round(w * k); canvas.height = Math.round(h * k); }
  const g = canvas.getContext('2d'); g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, w, h);
  g.font = FONT; g.lineJoin = g.lineCap = 'round';
  return [g, w, h];
}

// -- forward ToF, craft heading up / 前方 ToF、機首が上 ---------------------------------------
export function drawRadar(canvas, flight, t, closed) {
  const [g, w, h] = begin(canvas); if (!w || !h) return;
  const range = flight.header.tof.max_range, half = flight.header.tof.fov_deg / 2 * Math.PI / 180;
  const cx = w / 2, cy = h / 2, scale = (Math.min(w, h) / 2 - 10) / range, f = flight.frames[flight.frameIndex(t)];
  g.strokeStyle = color.line; g.fillStyle = color.quiet; g.textAlign = 'center'; g.lineWidth = 1;
  for (const r of [0.6, 1.2, 1.8].filter(r => r <= range + 0.01)) {
    g.beginPath(); g.arc(cx, cy, r * scale, 0, 7); g.stroke(); g.fillText(`${r} m`, cx, cy + r * scale - 4);
  }
  const up = -Math.PI / 2, pose = flight.relay(f.slam, f.t, closed);
  // The arc of each reading in the last 6 s, moved to where the craft is now
  // 直近 6 秒の読みの弧を、今の機体の位置から見た場所へ移して描く
  const last = flight.hitCount(t);
  for (let i = last - 1; i >= 0 && t - flight.hits[i][0] < 6; i--) {
    const [time, r, ...then] = flight.hits[i], [x, y, yaw] = flight.relay(then.slice(0, 3), time, closed), dx = x - pose[0], dy = y - pose[1];
    const ahead = Math.cos(pose[2]) * dx + Math.sin(pose[2]) * dy, right = -Math.sin(pose[2]) * dx + Math.cos(pose[2]) * dy;
    const angle = wrap(yaw - pose[2]) + up;
    g.globalAlpha = 0.55 * (1 - (t - time) / 6) ** 1.4; g.strokeStyle = color.front; g.lineWidth = 2;
    g.beginPath(); g.arc(cx + right * scale, cy - ahead * scale, r * scale, angle - half * 0.6, angle + half * 0.6); g.stroke();
  }
  g.globalAlpha = 1;
  const reach = f.front ?? range;
  g.fillStyle = f.front === null ? '#338ced1a' : '#338ced45';
  g.beginPath(); g.moveTo(cx, cy); g.arc(cx, cy, reach * scale, up - half, up + half); g.closePath(); g.fill();
  if (f.front !== null) { g.strokeStyle = color.ink; g.lineWidth = 3; g.beginPath(); g.arc(cx, cy, reach * scale, up - half, up + half); g.stroke(); }
  g.fillStyle = color.ink; g.beginPath(); g.moveTo(cx, cy - 7); g.lineTo(cx + 5, cy + 5); g.lineTo(cx - 5, cy + 5); g.closePath(); g.fill();
}

// -- the real room, k pixels per metre / 実際の部屋。1 m あたり k 画素 -----------------------------------
function drawRoom(g, { boxes, outline }, X, Y, k) {
  g.beginPath(); for (const [xa, ya, xb, yb] of outline) { g.moveTo(X(ya), Y(xa)); g.lineTo(X(yb), Y(xb)); } g.stroke();
  for (const b of boxes) {
    if (b.kind === 'rock') continue;
    if (b.kind === 'low') g.setLineDash([3, 3]);
    g.save(); g.translate(X(b.y), Y(b.x)); g.rotate(b.yaw);
    g.strokeRect(-b.size_y / 2 * k, -b.size_x / 2 * k, b.size_y * k, b.size_x * k); g.restore(); g.setLineDash([]);
  }
}

// A small picture of a recorded flight: the room, the floor flown over / 記録 1 つの小さな図: 部屋と経路
export function drawPlan(canvas, item) {
  const [g, w, h] = begin(canvas), [x0, x1, y0, y1] = item.room_bounds, k = Math.min((w - 12) / (y1 - y0), (h - 12) / (x1 - x0));
  const X = y => w / 2 + (y - (y0 + y1) / 2) * k, Y = x => h / 2 - (x - (x0 + x1) / 2) * k;
  g.strokeStyle = color.truth; g.globalAlpha = 0.7; g.lineWidth = 1; drawRoom(g, item, X, Y, k); g.globalAlpha = 1;
  g.strokeStyle = color.slam; g.lineWidth = 1.5; g.beginPath(); for (const [x, y] of item.path) g.lineTo(X(y), Y(x)); g.stroke();
}

// -- occupancy map, start heading up / 占有格子地図、起動時の機首が上 -----------------------------
export function drawMap(canvas, flight, grid, t, key, closed = 0) {
  const [g, w, h] = begin(canvas); if (!w || !h) return;
  const { shape: [nx, ny], cell, origin } = flight.header.grid;
  const image = grid.image ??= Object.assign(document.createElement('canvas'), { width: ny, height: nx });
  if (grid.painted !== grid.version) {
    grid.painted = grid.version;
    const c = image.getContext('2d'), d = c.createImageData(ny, nx);
    const wall = key === 'slam' ? [120, 235, 214] : [255, 160, 112];
    const shade = [[0, 0, 0, 0], [22, 44, 52, 255], [27, 60, 68, 255], [70, 110, 112, 255], [...wall, 255]];
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) d.data.set(shade[grid.cells[i * ny + j]], ((nx - 1 - i) * ny + j) * 4);
    c.putImageData(d, 0, 0);
  }
  // Show the room and a margin, not the whole (larger) grid / 広い格子全体ではなく、部屋と余白だけを映す
  const [x0, x1, y0, y1] = flight.header.room_bounds, edge = 0.3;
  const k = cell * Math.min(w / (y1 - y0 + 2 * edge), h / (x1 - x0 + 2 * edge));
  const ox = w / 2 - ((y0 + y1) / 2 - origin[1]) / cell * k, oy = h / 2 - (nx - ((x0 + x1) / 2 - origin[0]) / cell) * k;
  const X = y => ox + (y - origin[1]) / cell * k, Y = x => oy + (nx - (x - origin[0]) / cell) * k;
  g.imageSmoothingEnabled = false; g.drawImage(image, ox, oy, ny * k, nx * k);
  g.strokeStyle = color.truth; g.globalAlpha = 0.55; g.lineWidth = 1;
  drawRoom(g, flight.header, X, Y, k / cell);
  g.globalAlpha = 1;
  const n = flight.frameIndex(t);
  g.strokeStyle = key === 'slam' ? color.slam : color.raw; g.lineWidth = 1.5; g.beginPath();
  for (let i = 0; i <= n; i += 2) { const f = flight.frames[i], p = key === 'slam' ? flight.relay(f.slam, f.t, closed) : f.est; g.lineTo(X(p[1]), Y(p[0])); }
  g.stroke();
  const p = flight.poseAt(t, key === 'slam' ? 'slam' : 'est', closed);
  g.save(); g.translate(X(p.y), Y(p.x)); g.rotate(p.yaw); g.fillStyle = color.ink; g.strokeStyle = color.panel; g.lineWidth = 2;
  g.beginPath(); g.moveTo(0, -8); g.lineTo(5, 5); g.lineTo(-5, 5); g.closePath(); g.stroke(); g.fill(); g.restore();
}

// -- lines over time / 時間のグラフ ------------------------------------------------------------
// series: [{color, name, value(frame) -> number | null}] ; window: [t0, t1] ; range: [low, high]
export class Plot {
  constructor(canvas, options) {
    Object.assign(this, { canvas, ...options }); this.hover = null;
    const tip = document.getElementById('tip');
    canvas.addEventListener('pointermove', e => { this.hover = [e.offsetX, e.clientX, e.clientY]; });
    canvas.addEventListener('pointerleave', () => { this.hover = null; tip.hidden = true; });
    this.tip = tip;
  }
  draw(flight, t) {
    const [g, w, h] = begin(this.canvas); if (!w || h < 20) return;
    const [t0, t1] = this.window(flight, t), [low, high] = typeof this.range === 'function' ? this.range(flight, t) : this.range;
    const left = 40, bottom = h - (this.bare ? 4 : 16), top = 6, right = w - 8;
    const X = s => left + (s - t0) / (t1 - t0) * (right - left), Y = v => bottom - (v - low) / (high - low) * (bottom - top);
    g.lineWidth = 1; g.fillStyle = color.quiet; g.textBaseline = 'middle'; g.textAlign = 'right';
    for (const v of this.ticks(low, high)) {
      g.strokeStyle = color.line; g.beginPath(); g.moveTo(left, Y(v)); g.lineTo(right, Y(v)); g.stroke(); g.fillText(this.format(v), left - 5, Y(v));
    }
    if (!this.bare) {
      g.textBaseline = 'alphabetic';
      g.textAlign = 'left'; g.fillText(this.labels(t0, t1)[0], left, h - 2); g.textAlign = 'right'; g.fillText(this.labels(t0, t1)[1], right, h - 2);
    }
    const from = flight.frameIndex(t0), to = flight.frameIndex(t), step = Math.max(1, Math.floor((to - from) / (right - left)));
    g.lineWidth = 2;
    for (const s of this.series) {
      g.strokeStyle = s.color; g.beginPath(); let pen = false;
      for (let i = from; i <= to; i += step) {
        const f = flight.frames[i], v = s.value(f); if (v === null) { pen = false; continue; }
        const y = Y(Math.min(high, Math.max(low, v))); pen ? g.lineTo(X(f.t), y) : g.moveTo(X(f.t), y); pen = true;
      }
      g.stroke();
    }
    for (const loop of this.loops ? flight.loops : []) { // when a loop was closed / ループを閉じた時刻
      if (loop.t > t + 0.01) continue;
      g.strokeStyle = color.loop; g.lineWidth = 1.5; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(X(loop.t), top); g.lineTo(X(loop.t), bottom); g.stroke(); g.setLineDash([]);
    }
    if (!this.hover) return;
    const time = t0 + (this.hover[0] - left) / (right - left) * (t1 - t0), f = flight.frames[flight.frameIndex(Math.min(time, t))];
    g.strokeStyle = color.quiet; g.lineWidth = 1; g.beginPath(); g.moveTo(X(f.t), top); g.lineTo(X(f.t), bottom); g.stroke();
    for (const s of this.series) {
      const v = s.value(f); if (v === null) continue;
      g.fillStyle = s.color; g.strokeStyle = color.panel; g.lineWidth = 2; g.beginPath(); g.arc(X(f.t), Y(Math.min(high, Math.max(low, v))), 4, 0, 7); g.fill(); g.stroke();
    }
    this.tip.hidden = false;
    this.tip.textContent = [`${clock(f.t - flight.start)}`, ...this.series.map(s => { const v = s.value(f); return `${s.name}  ${v === null ? '読みなし' : this.format(v) + this.unit}`; })].join('\n');
    this.tip.style.left = `${Math.min(innerWidth - this.tip.offsetWidth - 8, this.hover[1] + 14)}px`;
    this.tip.style.top = `${this.hover[2] - this.tip.offsetHeight - 10}px`;
  }
}

export const clock = s => `${Math.floor(Math.max(0, s) / 60)}:${String(Math.floor(Math.max(0, s) % 60)).padStart(2, '0')}`;
export { color };
