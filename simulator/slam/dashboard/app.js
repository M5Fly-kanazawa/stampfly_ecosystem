// Dashboard: reads a flight (a recording, or a live run) and drives every view from one clock.
// ダッシュボード: 飛行（記録、または実行中のもの）を読み、1 つの時計で全ての表示を動かす。
import { Flight } from './flight.js';
import { Scene } from './scene.js';
import { Plot, clock, color, drawMap, drawRadar } from './panels.js';

const $ = id => document.getElementById(id);
const PHASES = { boot: '起動中', takeoff: '離陸中', scan: '見回している', move: '次の場所へ移動中', return: '離陸地点へ戻っている', land: '着陸中', landing: '着陸中' };
const reduced = matchMedia('(prefers-reduced-motion: reduce)').matches;
const flight = new Flight();
let scene, live = false, playing = false, now = 0, plots = [], drawn = -1;

const text = (id, value) => { const e = $(id); if (e.textContent !== value) e.textContent = value; };
const degrees = a => a * 180 / Math.PI;
const gap = (f, key) => Math.hypot(f[key][0] - f.true[0], f[key][1] - f.true[1]);

function startViews() {
  scene = new Scene($('scene'), flight, reduced);
  const half = [0, 0.5, 1, 1.5, 2, 2.5, 3];
  const topError = () => Math.max(0.4, Math.ceil(Math.max(...flight.frames.map(f => Math.max(gap(f, 'slam'), gap(f, 'est')))) * 5) / 5);
  let errorTop = 0.4, seen = 0;
  plots = [
    new Plot($('error-plot'), {
      series: [{ color: color.raw, name: 'ファームの推定のみ', value: f => gap(f, 'est') }, { color: color.slam, name: 'SLAM', value: f => gap(f, 'slam') }],
      window: f => [f.start, Math.max(f.end, f.start + 60)], unit: ' m', format: v => v.toFixed(2),
      range: () => { if (seen !== flight.frames.length) { seen = flight.frames.length; errorTop = topError(); } return [0, errorTop]; },
      ticks: (a, b) => [0, b / 2, b], labels: (a, b) => ['0:00', clock(b - a)] }),
    new Plot($('range-plot'), {
      series: [{ color: color.front, name: '前方', value: f => f.front }, { color: color.bottom, name: '下面', value: f => f.bottom }],
      window: (f, t) => [Math.max(f.start, t - 30), Math.max(f.start, t - 30) + 30], range: [0, flight.header.tof.max_range > 2 ? 3 : 2], unit: ' m', format: v => v.toFixed(1),
      ticks: (a, b) => half.filter(v => v <= b && v % 1 === 0), labels: () => ['30秒前', '今'] }),
    new Plot($('battery-plot'), {
      series: [{ color: color.quiet, name: '電圧', value: f => f.battery || null }], bare: true, unit: ' V', format: v => v.toFixed(1),
      window: f => [f.start, Math.max(f.end, f.start + 60)], range: [3.3, 4.3], ticks: () => [3.4, 3.8, 4.2] })];
  buildMotors();
  const h = flight.header, room = { apartment: '2部屋と通路の住居' }[h.room] ?? h.title;
  text('run', `${room} ・ 乱数 ${h.seed} ・ 粒子 ${h.particles} 個`);
}

function buildMotors() { // seen from above, nose up / 上から見た配置、機首が上
  const places = [[92, 26, 'FR'], [92, 78, 'RR'], [28, 78, 'RL'], [28, 26, 'FL']];
  $('motors').innerHTML = `<path d="M28 26 92 78M92 26 28 78" stroke="#22313a" stroke-width="5"/>` + places.map(([x, y], i) =>
    `<circle cx="${x}" cy="${y}" r="19" fill="#0b1116" stroke="#1b262e" stroke-width="5"/>` +
    `<circle id="motor${i}" cx="${x}" cy="${y}" r="19" fill="none" stroke="${color.front}" stroke-width="5" stroke-linecap="round" pathLength="100" stroke-dasharray="0 100" transform="rotate(-90 ${x} ${y})"/>` +
    `<text id="duty${i}" x="${x}" y="${y}">0</text>`).join('');
}

function draw(t, seconds) {
  const f = flight.frames[flight.frameIndex(t)];
  scene.render(t, playing || live, seconds);
  if (Math.abs(t - drawn) < 0.03 && !plots.some(p => p.hover)) return;
  drawn = t;
  const side = degrees(f.roll), nose = degrees(f.pitch);
  text('height', `${f.h.toFixed(2)} m`);
  text('surface', f.surface > 0 ? `高さ ${f.surface.toFixed(2)} m の台の上` : '');
  text('roll', `${Math.abs(side).toFixed(1)}° ${side >= 0 ? '右' : '左'}`); text('pitch', `${Math.abs(nose).toFixed(1)}° ${nose >= 0 ? '上' : '下'}`);
  text('yaw', `${((degrees(f.slam[2]) % 360 + 360) % 360).toFixed(0)}°`); text('speed', `${f.speed.toFixed(2)} m/s`);
  text('home', `${Math.hypot(f.slam[0], f.slam[1]).toFixed(2)} m`);
  text('phase', PHASES[f.phase] ?? f.phase);
  text('front', f.front === null ? '範囲内に面なし' : `${f.front.toFixed(2)} m`); $('front').className = f.front === null ? 'none' : '';
  const cells = scene.grids[0].cells; scene.grids.forEach(g => g.seek(t));
  drawRadar($('radar'), flight, t); drawMap($('map-slam'), flight, scene.grids[0], t, 'slam'); drawMap($('map-raw'), flight, scene.grids[1], t, 'raw');
  text('err-slam', `${gap(f, 'slam').toFixed(2)} m`); text('err-raw', `${gap(f, 'est').toFixed(2)} m`);
  f.duty.forEach((d, i) => { $('motor' + i).setAttribute('stroke-dasharray', `${Math.max(0.1, d * 100)} 100`); text('duty' + i, `${Math.round(d * 100)}`); });
  text('battery', `${f.battery.toFixed(2)} V`);
  text('effective', `${Math.round(f.effective)} / ${flight.header.particles}`); text('spread', `±${(f.spread[0] * 100).toFixed(0)} cm`);
  let free = 0; for (const c of cells) if (c === 2) free++;
  text('area', `${(free * flight.header.grid.cell ** 2).toFixed(1)} m²`); text('slam-ms', `${f.slam_ms.toFixed(1)} ms`);
  plots.forEach(p => p.draw(flight, t));
  const n = Flight.count(flight.events, t), key = String(n);
  if ($('events').dataset.n !== key) {
    $('events').dataset.n = key;
    $('events').replaceChildren(...flight.events.slice(Math.max(0, n - 5), n).reverse().map(e => {
      const li = document.createElement('li'), time = document.createElement('span'), what = document.createElement('span');
      time.textContent = clock(e.t - flight.start); what.textContent = e.text; li.append(time, what); return li; }));
  }
  text('clock', `${clock(t - flight.start)} / ${clock(flight.end - flight.start)}`);
  if (document.activeElement !== $('seek') || playing) $('seek').value = 1000 * (t - flight.start) / Math.max(1, flight.end - flight.start);
}

function setPlaying(value) { playing = value; text('play', value ? '一時停止' : '再生'); $('play').setAttribute('aria-label', value ? '一時停止' : '再生'); }
const seek = t => { now = Math.min(flight.end, Math.max(flight.start, t)); };

let previous = performance.now();
function loop(time) {
  const seconds = Math.min(0.1, (time - previous) / 1000); previous = time;
  if (scene && flight.frames.length) {
    if (live) now += (flight.end - now) * Math.min(1, 6 * seconds);
    else if (playing) { seek(now + seconds * +$('rate').value); if (now >= flight.end) setPlaying(false); }
    draw(now, seconds);
  }
  requestAnimationFrame(loop);
}

function press(group, button) { group.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', b === button)); }
$('cameras').addEventListener('click', e => { const b = e.target.closest('button'); if (b && scene) { press($('cameras'), b); scene.setCamera(b.dataset.camera); } });
$('layers').addEventListener('click', e => {
  const b = e.target.closest('button'); if (!b || !scene) return;
  const on = b.getAttribute('aria-pressed') !== 'true'; b.setAttribute('aria-pressed', on); scene.layers[b.dataset.layer] = on;
});
$('play').addEventListener('click', () => { if (now >= flight.end) seek(flight.start); setPlaying(!playing); });
$('restart').addEventListener('click', () => { seek(flight.start); setPlaying(true); });
$('seek').addEventListener('input', () => seek(flight.start + $('seek').value / 1000 * (flight.end - flight.start)));
addEventListener('keydown', e => {
  if (e.target.matches('input, select, button') || live) return;
  if (e.key === ' ') { e.preventDefault(); $('play').click(); }
  if (e.key === 'ArrowRight') seek(now + 5); if (e.key === 'ArrowLeft') seek(now - 5);
});

function startLive() { // `sf slam run`: records arrive while the simulation runs / 実行中の記録を受け取る
  live = true; text('source', 'シミュレーション実行中'); document.querySelector('footer').hidden = true;
  const source = new EventSource('live');
  source.onmessage = event => {
    for (const record of JSON.parse(event.data)) flight.add(record);
    if (!scene && flight.header && flight.frames.length) { startViews(); $('loading').hidden = true; now = flight.end; }
    scene?.ingest();
    if (flight.summary) { source.close(); live = false; document.querySelector('footer').hidden = false; text('source', 'シミュレーションの再生'); setPlaying(false); }
  };
}

async function startReplay() {
  const response = await fetch('flight.json');
  if (!response.ok) throw new Error(`flight.json: ${response.status}`);
  const reader = response.body.getReader(), parts = []; let size = 0;
  for (let r; !(r = await reader.read()).done;) { parts.push(r.value); size += r.value.length; text('loading', `飛行の記録を読み込んでいます（${(size / 1e6).toFixed(1)} MB）`); }
  for (const record of JSON.parse(await new Blob(parts).text())) flight.add(record);
  startViews(); scene.ingest(); $('loading').hidden = true; text('source', 'シミュレーションの再生');
  seek(flight.start + 0.42 * (flight.end - flight.start)); setPlaying(!reduced);
}

fetch('mode.json').then(r => r.ok ? r.json() : {}).catch(() => ({})).then(m => m.live ? startLive() : startReplay())
  .catch(error => text('loading', `読み込めませんでした: ${error.message}`));
requestAnimationFrame(loop);
