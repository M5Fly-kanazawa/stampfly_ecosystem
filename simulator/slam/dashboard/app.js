// Dashboard: reads a flight (a recording, or a live run) and drives every view from one clock.
// ダッシュボード: 飛行（記録、または実行中のもの）を読み、1 つの時計で全ての表示を動かす。
import { Flight } from './flight.js';
import { Scene, WIDE } from './scene.js';
import { Plot, clock, color, drawMap, drawPlan, drawRadar } from './panels.js';

const $ = id => document.getElementById(id);
const PHASES = { boot: '起動中', takeoff: '離陸中', scan: '見回している', move: '次の場所へ移動中', return: '離陸地点へ戻っている', land: '着陸中', landing: '着陸中' };
const reduced = matchMedia('(prefers-reduced-motion: reduce)').matches;
let flight = new Flight(), flights = [], shown = null;      // all recordings, and the one on screen / 全ての記録と、表示中のもの
let scene, live = false, playing = false, now = 0, plots = [], drawn = -1, drawn_stage = -1;

const text = (id, value) => { const e = $(id); if (e.textContent !== value) e.textContent = value; };
const degrees = a => a * 180 / Math.PI;
const gap = (f, key) => Math.hypot(f[key][0] - f.true[0], f[key][1] - f.true[1]);

function startViews() {
  if (scene) { // canvases are replaced, so nothing of the last flight stays attached / 前の飛行の処理を残さないよう描画面を取り替える
    scene.dispose();
    for (const id of ['scene', 'error-plot', 'range-plot', 'battery-plot']) $(id).replaceWith($(id).cloneNode());
    delete $('events').dataset.n; drawn = drawn_stage = -1;
  }
  scene = new Scene($('scene'), flight, reduced); scene.clear = PHONE.matches;
  const half = [0, 0.5, 1, 1.5, 2, 2.5, 3];
  const topError = () => Math.max(0.4, Math.ceil(Math.max(...flight.frames.map(f => Math.max(gap(f, 'slam'), gap(f, 'est')))) * 5) / 5);
  let errorTop = 0.4, seen = 0;
  plots = [
    new Plot($('error-plot'), {
      series: [{ color: color.raw, name: '補正なし', value: f => gap(f, 'est') }, { color: color.slam, name: 'SLAM', value: f => gap(f, 'slam') }],
      window: f => [f.start, Math.max(f.end, f.start + 60)], unit: ' m', format: v => v.toFixed(2),
      range: () => { if (seen !== flight.frames.length) { seen = flight.frames.length; errorTop = topError(); } return [0, errorTop]; },
      loops: true, ticks: (a, b) => [0, b / 2, b], labels: (a, b) => ['0:00', clock(b - a)] }),
    new Plot($('range-plot'), {
      series: [{ color: color.front, name: '前方', value: f => f.front }, { color: color.bottom, name: '下面', value: f => f.bottom }],
      window: (f, t) => [Math.max(f.start, t - 30), Math.max(f.start, t - 30) + 30], range: [0, flight.header.tof.max_range > 2 ? 3 : 2], unit: ' m', format: v => v.toFixed(1),
      ticks: (a, b) => half.filter(v => v <= b && v % 1 === 0), labels: () => ['30秒前', '今'] }),
    new Plot($('battery-plot'), {
      series: [{ color: color.quiet, name: '電圧', value: f => f.battery || null }], bare: true, unit: ' V', format: v => v.toFixed(1),
      window: f => [f.start, Math.max(f.end, f.start + 60)], range: [3.3, 4.3], ticks: () => [3.4, 3.8, 4.2] })];
  buildMotors();
  const h = flight.header; text('room-title', h.title); text('run', h.about); $('room-picker').hidden = false;
  scene.layers = Object.fromEntries([...$('layers').children].map(b => [b.dataset.layer, b.getAttribute('aria-pressed') === 'true']));
  scene.setCamera($('cameras').querySelector('[aria-pressed=true]').dataset.camera);
}

function buildMotors() { // seen from above, nose up / 上から見た配置、機首が上
  const places = [[92, 26, 'FR'], [92, 78, 'RR'], [28, 78, 'RL'], [28, 26, 'FL']];
  $('motors').innerHTML = `<path d="M28 26 92 78M92 26 28 78" stroke="#22313a" stroke-width="5"/>` + places.map(([x, y], i) =>
    `<circle cx="${x}" cy="${y}" r="19" fill="#0b1116" stroke="#1b262e" stroke-width="5"/>` +
    `<circle id="motor${i}" cx="${x}" cy="${y}" r="19" fill="none" stroke="${color.front}" stroke-width="5" stroke-linecap="round" pathLength="100" stroke-dasharray="0 100" transform="rotate(-90 ${x} ${y})"/>` +
    `<text id="duty${i}" x="${x}" y="${y}">0</text>`).join('');
}

// -- showing a loop closure / ループを閉じるところを見せる ------------------------------------------
// When playback reaches a closure the flight clock waits while three steps are shown:
// the place is recognised, path and map are laid out again, the result.
// 再生がループを閉じた時刻に来たら、飛行の時計を止めて 3 つの段階を見せる:
// 前に来た場所だと分かる、経路と地図を置き直す、結果。
const FOUND = 2.6, MOVE = 3.2, RESULT = 3.4, smooth = x => { const v = Math.min(1, Math.max(0, x)); return v * v * (3 - 2 * v); };
let show = null;      // { index, clock } while a closure is on show / 見せている間だけ入る
let passed = 0;       // loops the clock has gone past / 時計が通り過ぎたループの数

function stageNow() {
  if (!show) return { closed: passed, u: 0, ghost: 0, focus: 0, step: 1 };
  const c = show.clock, end = FOUND + MOVE + RESULT, u = reduced ? +(c > FOUND) : smooth((c - FOUND) / MOVE);
  return { closed: show.index, closing: show.index, step: +(u > 0), u, ghost: 1 - 0.65 * u - 0.35 * smooth((c - end + 1) / 1),
    focus: reduced ? 1 : smooth(c / 1.2) * (1 - smooth((c - end + 1) / 1)) };
}

function describe(stage) {
  $('closure').hidden = !show; document.querySelector('.view').classList.toggle('closing', !!show); $('closure').classList.toggle('below', !PHONE.matches && scene.camera.aspect <= WIDE); if (!show) return;
  const loop = flight.loops[show.index], f = flight.frames[flight.frameIndex(loop.t - 1e-3)];
  const error = k => { const p = flight.relay(f.slam, f.t, k); return Math.hypot(p[0] - f.true[0], p[1] - f.true[1]).toFixed(2); };
  text('closure-title', stage.u === 0 ? '前に来た場所だと分かった' : stage.u < 1 ? '経路と地図を引き直し中' : 'ループを閉じた');
  text('closure-shift', `${loop.shift.toFixed(2)} m`); text('closure-turn', `${Math.abs(degrees(loop.turn)).toFixed(1)}°`);
  text('closure-error', stage.u < 1 ? `${error(show.index)} m` : `${error(show.index)} → ${error(show.index + 1)} m`);
  text('closure-note', stage.u === 0 ? `${clock(loop.then - flight.start)} の1回転と読みが一致。桃色の輪が思っていた位置、緑の輪が分かった位置`
    : '桃色は閉じる前の地図と経路、緑は引き直したもの');
}

function buildMarks() {
  const span = Math.max(1, flight.end - flight.start);
  $('marks').replaceChildren(...flight.loops.map(l => { const i = document.createElement('i'); i.style.left = `${100 * (l.t - flight.start) / span}%`; return i; }));
  $('next-loop').hidden = !flight.loops.length;
}

function draw(clock_time, seconds) {
  // While a closure is shown, the flight stands at the last moment before it / 見せている間、飛行は閉じる直前で止まる
  const t = show ? flight.loops[show.index].t - 1e-3 : clock_time;
  const f = flight.frames[flight.frameIndex(t)], stage = stageNow(), closed = stage.u >= 1 ? stage.closed + 1 : stage.closed;
  describe(stage); scene.render(t, (playing || live) && !show, seconds, stage);
  if (!show && drawn_stage === closed && Math.abs(t - drawn) < 0.03 && !plots.some(p => p.hover)) return;
  drawn = t; drawn_stage = closed;
  const here = flight.relay(f.slam, f.t, closed), offset = Math.hypot(here[0] - f.true[0], here[1] - f.true[1]);
  const side = degrees(f.roll), nose = degrees(f.pitch);
  text('height', `${f.h.toFixed(2)} m`);
  text('surface', f.surface > 0 ? `高さ ${f.surface.toFixed(2)} m の台の上` : '');
  text('roll', `${Math.abs(side).toFixed(1)}° ${side >= 0 ? '右' : '左'}`); text('pitch', `${Math.abs(nose).toFixed(1)}° ${nose >= 0 ? '上' : '下'}`);
  text('yaw', `${((degrees(here[2]) % 360 + 360) % 360).toFixed(0)}°`); text('speed', `${f.speed.toFixed(2)} m/s`);
  text('home', `${Math.hypot(here[0], here[1]).toFixed(2)} m`);
  text('phase', PHASES[f.phase] ?? f.phase);
  text('front', f.front === null ? '範囲内に面なし' : `${f.front.toFixed(2)} m`); $('front').className = f.front === null ? 'none' : '';
  const cells = scene.grids[0].cells;
  drawRadar($('radar'), flight, t, closed); drawMap($('map-slam'), flight, scene.grids[0], t, 'slam', closed); drawMap($('map-raw'), flight, scene.grids[1], t, 'raw');
  text('err-slam', `${offset.toFixed(2)} m`); text('err-raw', `${gap(f, 'est').toFixed(2)} m`);
  f.duty.forEach((d, i) => { $('motor' + i).setAttribute('stroke-dasharray', `${Math.max(0.1, d * 100)} 100`); text('duty' + i, `${Math.round(d * 100)}`); });
  text('battery', `${f.battery.toFixed(2)} V`);
  const latest = flight.loops[closed - 1];
  text('loops', live ? `${closed} 回` : `${closed} / ${flight.loops.length} 回`); text('fix', latest ? `${latest.shift.toFixed(2)} m、${Math.abs(degrees(latest.turn)).toFixed(1)}°` : 'まだない');
  let free = 0; for (const c of cells) if (c === 2) free++;
  const area = free * flight.header.grid.cell ** 2;
  text('area', `${area.toFixed(0)} / ${flight.header.floor_area.toFixed(0)} m²`); text('slam-ms', `${f.slam_ms.toFixed(1)} ms`);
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
// Jump to a time: closures before it are already done / 時刻へ飛ぶ: それ以前のループは閉じた後の姿で見せる
const seek = t => { now = Math.min(flight.end, Math.max(flight.start, t)); show = null; passed = Flight.count(flight.loops, now); };
// Let the clock run, but stop at the next closure / 時計を進める。次にループを閉じる時刻で止める
function advance(to) {
  const next = flight.loops[passed];
  if (next && to >= next.t) { now = next.t; show = { index: passed, clock: 0 }; } else now = Math.min(flight.end, to);
}
function runShow(seconds) {
  show.clock += seconds;
  if (show.clock >= FOUND + MOVE + RESULT) { passed = show.index + 1; show = null; }
}

let previous = performance.now();
function loop(time) {
  const seconds = Math.min(0.1, (time - previous) / 1000); previous = time;
  if (scene && flight.frames.length) {
    if (show) { if (live || playing) runShow(seconds); }
    else if (live) advance(now + (flight.end - now) * Math.min(1, 6 * seconds));
    else if (playing) { advance(now + seconds * +$('rate').value); if (now >= flight.end) setPlaying(false); }
    draw(now, seconds);
  }
  requestAnimationFrame(loop);
}

function press(group, button) { group.querySelectorAll('[aria-pressed]').forEach(b => b.setAttribute('aria-pressed', b === button)); }
$('cameras').addEventListener('click', e => { const b = e.target.closest('[data-camera]'); if (b && scene) { press($('cameras'), b); scene.setCamera(b.dataset.camera); } });
$('layers').addEventListener('click', e => {
  const b = e.target.closest('button'); if (!b || !scene) return;
  const on = b.getAttribute('aria-pressed') !== 'true'; b.setAttribute('aria-pressed', on); scene.layers[b.dataset.layer] = on;
});
$('play').addEventListener('click', () => { if (now >= flight.end) seek(flight.start); setPlaying(!playing); });
$('restart').addEventListener('click', () => { seek(flight.start); setPlaying(true); });
$('next-loop').addEventListener('click', () => { // from a little before it, so the approach is seen / 近づくところから見せる
  const next = flight.loops.find(l => l.t > now + 5) ?? flight.loops[0]; seek(next.t - 4); setPlaying(true);
});
$('seek').addEventListener('input', () => seek(flight.start + $('seek').value / 1000 * (flight.end - flight.start)));
addEventListener('keydown', e => {
  if (e.target.matches('input, select, button') || live) return;
  if (e.key === ' ') { e.preventDefault(); $('play').click(); }
  if (e.key === 'ArrowRight') seek(now + 5); if (e.key === 'ArrowLeft') seek(now - 5);
});

// -- phones / スマートフォン -----------------------------------------------------------------------
// The whole console fits one screen: the 3D view stays, one set of instruments at a time is below it (beside
// it when the phone is held sideways). Nothing may cover the small view, so what lies over it on a large
// screen moves elsewhere. Same condition as in style.css.
// 全体を 1 画面に収める。3D 表示は出したまま、計器は 1 組ずつ下に（横向きなら右に）出す。小さな 3D 表示を
// 隠さないよう、大きな画面で上に重ねている物は別の場所へ移す。条件は style.css と同じ。
const PHONE = matchMedia('(max-width: 640px), (max-height: 500px) and (max-width: 1080px) and (pointer: coarse)');
const MOVED = [['.figures', 'main'], ['#closure', 'main'], ['#source', '.view'], ['#caption', '#picker']]
  .map(([what, to]) => { const e = document.querySelector(what), home = document.createComment(what); e.before(home); return { e, home, to: document.querySelector(to) }; });
function arrange() {
  for (const { e, home, to } of MOVED) if (PHONE.matches) to.append(e); else home.after(e);
  if (scene) { scene.clear = PHONE.matches; scene.setCamera(scene.camera_mode); }
}
PHONE.addEventListener('change', arrange); arrange();
$('tabs').addEventListener('click', e => { const b = e.target.closest('button'); if (b) { press($('tabs'), b); document.querySelector('main').dataset.tab = b.dataset.tab; drawn = -1; } });
$('more').addEventListener('click', () => $('more').setAttribute('aria-expanded', document.querySelector('.view').classList.toggle('more')));

function startLive() { // `sf slam run`: records arrive while the simulation runs / 実行中の記録を受け取る
  live = true; text('source', 'シミュレーション実行中'); document.querySelector('footer').hidden = true;
  const source = new EventSource('live');
  source.onmessage = event => {
    for (const record of JSON.parse(event.data)) flight.add(record);
    if (!scene && flight.header && flight.frames.length) { startViews(); $('loading').hidden = true; now = flight.end; }
    scene?.ingest();
    if (flight.summary) { source.close(); live = false; document.querySelector('footer').hidden = false; text('source', 'シミュレーションの再生'); setPlaying(!!show || now < flight.end - 0.1); buildMarks(); }
  };
}

// -- choosing a recording / 記録を選ぶ -----------------------------------------------------------
const GROUPS = { standard: '標準の建物', complex: '入り組んだ建物', hard: 'StampFlyが苦手な部屋' };

function buildPicker() {
  $('rooms').replaceChildren(...Object.entries(GROUPS).flatMap(([group, title]) => {
    const items = flights.filter(f => f.group === group); if (!items.length) return [];
    const heading = Object.assign(document.createElement('h2'), { textContent: title }), grid = Object.assign(document.createElement('div'), { className: 'cards' });
    grid.append(...items.map(item => {
      const card = document.createElement('button'), plan = document.createElement('canvas'), name = document.createElement('strong'), facts = document.createElement('span'), about = document.createElement('small');
      name.textContent = item.title; about.textContent = item.about;
      facts.textContent = item.completed ? `床の${Math.round(100 * item.coverage)}%を探索、帰着時のずれ ${item.final.toFixed(2)} m、ループ ${item.loops} 回` : '途中で壁などに触れて落ちた';
      card.append(plan, name, facts, about); card.dataset.file = item.file; card.setAttribute('aria-pressed', item === shown);
      card.addEventListener('click', () => { $('picker').close(); openFlight(item); }); return card;
    }));
    return [heading, grid];
  }));
}
$('room-picker').addEventListener('click', () => { if (!flights.length) return; buildPicker(); $('picker').showModal(); $('rooms').querySelectorAll('.cards button').forEach(b => drawPlan(b.querySelector('canvas'), flights.find(f => f.file === b.dataset.file))); });
$('picker').addEventListener('click', e => { if (e.target === $('picker')) $('picker').close(); });   // outside the box / 枠の外
$('picker-close').addEventListener('click', () => $('picker').close());

async function openFlight(item) {
  shown = item; setPlaying(false); $('loading').hidden = false; text('loading', `「${item.title}」の飛行を読み込んでいます`);
  const response = await fetch(item.file);
  if (!response.ok) throw new Error(`${item.file}: ${response.status}`);
  const reader = response.body.getReader(), parts = []; let size = 0;
  for (let r; !(r = await reader.read()).done;) { parts.push(r.value); size += r.value.length; text('loading', `「${item.title}」の飛行を読み込んでいます（${(size / 1e6).toFixed(1)} MB）`); }
  const records = JSON.parse(await new Blob(parts).text());
  if (shown !== item) return;                 // another one was chosen meanwhile / 読む間に別のものが選ばれた
  flight = new Flight(); records.forEach(r => flight.add(r));
  startViews(); scene.ingest(); buildMarks(); $('loading').hidden = true; text('source', 'シミュレーションの再生');
  seek(flight.start); setPlaying(!reduced);
}

async function startReplay() {
  flights = await (await fetch('flights.json')).json();
  $('room-picker').classList.toggle('many', flights.length > 1);
  await openFlight(flights[0]);
}

fetch('mode.json').then(r => r.ok ? r.json() : {}).catch(() => ({})).then(m => m.live ? startLive() : startReplay())
  .catch(error => text('loading', `読み込めませんでした: ${error.message}`));
requestAnimationFrame(loop);
