// Page of `sf dashboard`. Plain JavaScript; Plotly draws the charts.
// Text from files, logs and Claude Code is only ever set as textContent.
// `sf dashboard` の画面。素の JavaScript で、グラフは Plotly が描く。
// ファイル・ログ・Claude Code から来る文字は、必ず textContent で入れる。
'use strict';

const TEXT = {
  ja: {
    title: 'StampFly 開発ダッシュボード', target: '対象', noise: 'センサのノイズ', check: 'ビルドして確かめる', cancel: '止める',
    experiment: '実験', expTitle: '説明', steps: '手順', criteria: '合格の条件', addStep: '手順を足す', addCriterion: '条件を足す',
    expName: '名前（英小文字と数字）', save: '保存', saveHint: 'analysis/experiments/ に保存します。保存しなくても実行できます。',
    empty: '「ビルドして確かめる」を押すと、機体のファームウェアをPCの中で飛ばして、合否を出します。機体は使いません。',
    compare: '比べる', none: 'なし', history: 'これまでの実行', code: 'コードの変更', log: '実行の記録', fixTab: 'AIで直す',
    edit: 'エディタで開く', hint: '気づいたこと（書かなくてもよい）', fix: '原因を調べて直してもらう', adopt: 'この直しを採用する', discard: '採用しない', closeFix: '閉じる',
    fixWork: 'Claude Codeの作業の記録', noChange: 'コミットしていない変更はありません', changedFiles: n => `コミットしていない変更: ${n}ファイル`, newFile: '新規',
    st_code: 'コード', st_build: 'ビルド', st_fly: 'SILSで飛行', st_judge: '合否', st_fix: '直す',
    s_run: '実行中', s_ok: '済み', s_ng: '失敗', s_stop: '止めた', s_none: 'まだ', j_ok: '合格', j_ng: '不合格', checkedCode: 'このコードで合格した実験あり', uncheckedCode: 'このコードは未確認',
    pass: '合格', fail: '不合格', fail_build: 'ビルドに失敗', fail_fly: 'SILSの実行に失敗', byFix: '直しの確認', cond: '条件', range: '範囲', value: '結果',
    finite: '数値の異常がない', took_off: '離陸した', landed: '最後に着陸している', unmeasured: '測れない',
    height: '高さ', tilt: '傾き', drift: '離陸点からのずれ', speed: '速さ', mean: '平均', max: '最大', min: '最小',
    truth: '物理モデルの真値', estimate: '機体の推定値', other: '比べる実行', time: '起動からの時間 [s]', band: '帯は合格の範囲です。',
    takeoff: '離陸', hold: '待つ', up: '上がる', down: '下がる', forward: '前へ', back: '後ろへ', left: '左へ', right: '右へ', cw: '右に回る', ccw: '左に回る', land: '着陸',
    u_s: '秒', u_cm: 'cm', u_deg: '度', u_m: 'm', 'u_m/s': 'm/s', stepNo: '手順', sec: '秒の', to: '〜', remove: '消す', saved: '保存しました',
    n_off: 'なし', n_n0: '小', n_n1: '中', n_n2: '大',
    fixNeed: '不合格になった実行を選ぶと、ここで原因を調べてもらえます。', fixNoClaude: 'Claude Codeが見つかりません。入れてサインインすると使えます。',
    fixStale: 'この実行の後にコードが変わっています。もう一度確かめてから頼んでください。',
    fixIntro: 'Claude Codeが別の作業ツリーでコードを直し、ダッシュボードがビルドとSILSで確かめます。採用するまで、手元のコードは変わりません。機体への書き込みや飛行はしません。Claudeの利用枠を使います。',
    f_work: n => `原因を調べて直しています（${n}回目）`, f_check: 'この直しをビルドとSILSで確かめています', f_ready: '直した版はSILSで合格しました。内容を見て決めてください。',
    f_failed: '3回直しましたが、合格しませんでした。採用はできません。', f_nothing: 'コードは変えませんでした。', f_outside: '変えてはいけないファイルを変えたので、止めました。', f_error: 'できませんでした。「実行の記録」も見てください。',
    f_stopped: '止めました。', f_adopted: '採用しました。手元のコードに入っています（コミットはしていません）。もう一度確かめてください。',
    offline: 'ダッシュボードとの接続が切れました。端末で sf dashboard が動いているか見てください。',
  },
  en: {
    title: 'StampFly development dashboard', target: 'Target', noise: 'Sensor noise', check: 'Build and check', cancel: 'Stop',
    experiment: 'Experiment', expTitle: 'Description', steps: 'Steps', criteria: 'Criteria', addStep: 'Add a step', addCriterion: 'Add a criterion',
    expName: 'Name (lower-case letters and digits)', save: 'Save', saveHint: 'Saved in analysis/experiments/. You can run it without saving.',
    empty: 'Press “Build and check” to fly the vehicle firmware inside this PC and see if it passes. No vehicle is used.',
    compare: 'Compare with', none: 'nothing', history: 'Earlier runs', code: 'Code changes', log: 'Output', fixTab: 'Fix with AI',
    edit: 'Open in editor', hint: 'Anything you noticed (optional)', fix: 'Find the cause and fix it', adopt: 'Adopt this fix', discard: 'Do not adopt', closeFix: 'Close',
    fixWork: 'What Claude Code did', noChange: 'No uncommitted changes', changedFiles: n => `Uncommitted changes: ${n} file(s)`, newFile: 'new',
    st_code: 'Code', st_build: 'Build', st_fly: 'Fly on the SILS', st_judge: 'Verdict', st_fix: 'Fix',
    s_run: 'running', s_ok: 'done', s_ng: 'failed', s_stop: 'stopped', s_none: 'not yet', j_ok: 'passed', j_ng: 'failed', checkedCode: 'an experiment passed with this code', uncheckedCode: 'this code is unchecked',
    pass: 'Passed', fail: 'Failed', fail_build: 'Build failed', fail_fly: 'SILS run failed', byFix: 'check of a fix', cond: 'Criterion', range: 'Range', value: 'Result',
    finite: 'No invalid numbers', took_off: 'Took off', landed: 'On the ground at the end', unmeasured: 'not measured',
    height: 'Height', tilt: 'Tilt', drift: 'Distance from takeoff', speed: 'Speed', mean: 'mean', max: 'max', min: 'min',
    truth: 'Truth of the physics model', estimate: 'Estimate of the vehicle', other: 'Compared run', time: 'Time since boot [s]', band: 'The bands are the passing ranges.',
    takeoff: 'take off', hold: 'wait', up: 'up', down: 'down', forward: 'forward', back: 'back', left: 'left', right: 'right', cw: 'turn right', ccw: 'turn left', land: 'land',
    u_s: 's', u_cm: 'cm', u_deg: 'deg', u_m: 'm', 'u_m/s': 'm/s', stepNo: 'step', sec: 's,', to: 'to', remove: 'Remove', saved: 'Saved',
    n_off: 'none', n_n0: 'low', n_n1: 'medium', n_n2: 'high',
    fixNeed: 'Select a failed run to have its cause looked into.', fixNoClaude: 'Claude Code was not found. Install it and sign in to use this.',
    fixStale: 'The code changed after this run. Check again first.',
    fixIntro: 'Claude Code edits the code in a separate worktree, and the dashboard builds it and checks it on the SILS. Your files stay as they are until you adopt the fix. It does not flash or fly a vehicle. This uses your Claude usage.',
    f_work: n => `Looking for the cause and fixing it (round ${n})`, f_check: 'Building the fix and checking it on the SILS', f_ready: 'The fixed version passed on the SILS. Look at it and decide.',
    f_failed: 'It did not pass after 3 rounds. It cannot be adopted.', f_nothing: 'No code was changed.', f_outside: 'Stopped: it changed files that a fix may not touch.', f_error: 'It did not work. See also “Output”.',
    f_stopped: 'Stopped.', f_adopted: 'Adopted. It is in your files (not committed). Check again.',
    offline: 'Lost the connection. See whether sf dashboard is still running in the terminal.',
  },
};

const $ = id => document.getElementById(id);
const el = (tag, props = {}, ...children) => { const e = Object.assign(document.createElement(tag), props); e.append(...children); return e; };
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const copy = x => JSON.parse(JSON.stringify(x));
const TOKEN = document.querySelector('meta[name=sf-token]').content;

let lang = localStorage.getItem('sf-lang') || (navigator.language.startsWith('ja') ? 'ja' : 'en');
let state = null, defs = null, exp = null, openedAs = '', run = null, other = null, signal = 'height', tab = 'code', logLines = [], revision = 0;
const t = (key, ...args) => { const v = TEXT[lang][key]; return typeof v === 'function' ? v(...args) : v ?? key; };

async function get(path) { const r = await fetch(path); if (!r.ok) throw new Error(path); return r.json(); }
async function post(path, body = {}) {
  show('');         // before the request: its result may reach the page first / 結果のほうが先に届くことがあるので、送る前に消す
  const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-SF-Token': TOKEN }, body: JSON.stringify(body) });
  const answer = await r.json();
  if (answer.error) show(answer.error[lang]);
  return !answer.error;
}
function show(text) { $('message').textContent = text; $('message').hidden = !text; }

// --- Experiment / 実験 ---
function number(value, [min, max], onchange, step = 'any') {
  return el('input', { type: 'number', value, min, max, step, onchange: e => { onchange(Number(e.target.value)); } });
}
function select(options, value, onchange, label = t) {
  const s = el('select', { onchange: e => onchange(e.target.value) }, ...options.map(o => el('option', { value: o, textContent: label(o) })));
  s.value = value;
  return s;
}
const removeButton = onclick => el('button', { className: 'x', textContent: '×', title: t('remove'), ariaLabel: t('remove'), onclick });

function drawExperiment() {
  if (!exp) return;
  $('expTitle').value = exp.title; $('expName').value = exp.name;
  $('expSelect').replaceChildren(...defs.experiments.map(e => el('option', { value: e.name, textContent: e.title || e.name })));
  $('expSelect').value = exp.name;
  const verbs = Object.keys(defs.verbs);
  $('steps').replaceChildren(...exp.steps.map((s, i) => {
    const spec = defs.verbs[s[0]];
    const row = el('div', { className: 'row' }, select(verbs, s[0], v => { exp.steps[i] = defs.verbs[v] ? [v, defs.verbs[v][3]] : [v]; drawExperiment(); }));
    if (spec) row.append(number(s[1], [spec[1], spec[2]], v => { s[1] = v; }), t('u_' + spec[0]));
    row.append(removeButton(() => {          // keep the criteria pointing at the same steps / 条件が指す手順をずらさない
      exp.steps.splice(i, 1);
      for (const c of exp.criteria) if (c.step > i + 1 || c.step > exp.steps.length) c.step = Math.max(1, c.step - 1);
      drawExperiment();
    }));
    return el('li', {}, row);
  }));
  $('criteria').replaceChildren(...exp.criteria.map((c, i) => el('div', { className: 'criterion' },
    el('div', { className: 'row' }, el('input', { className: 'name', value: c.label, maxLength: 60, ariaLabel: t('cond'), onchange: e => { c.label = e.target.value; } }),
      removeButton(() => { exp.criteria.splice(i, 1); drawExperiment(); })),
    el('div', { className: 'row' }, t('stepNo'), select(exp.steps.map((_, k) => String(k + 1)), String(c.step), v => { c.step = Number(v); }, v => v),
      number(c.from, [0, 120], v => { c.from = v; }), t('to'), number(c.to, [0, 120], v => { c.to = v; }), t('sec'),
      select(Object.keys(defs.signals), c.signal, v => { c.signal = v; drawExperiment(); }), select(defs.stats, c.stat, v => { c.stat = v; })),
    el('div', { className: 'row' }, t('range'), number(c.min, [-1000, 1000], v => { c.min = v; }), t('to'), number(c.max, [-1000, 1000], v => { c.max = v; }), t('u_' + defs.signals[c.signal])))));
}
async function loadExperiments(name) {
  defs = await get('/api/experiments');
  const found = defs.experiments.find(e => e.name === name) || defs.experiments[0];
  openedAs = found?.name || '';
  exp = found ? copy(found) : { name: 'my_experiment', title: '', steps: [['takeoff'], ['hold', 5], ['land']], criteria: [] };
  drawExperiment();
}

function when(seconds) {
  const d = new Date(seconds * 1000), today = d.toDateString() === new Date().toDateString();
  return d.toLocaleString(lang, { ...(today ? {} : { month: 'numeric', day: 'numeric' }), hour: '2-digit', minute: '2-digit', second: '2-digit' });
}

// --- State from the server / サーバからの状態 ---
function draw() {
  if (!state) return;
  const busy = !!state.job, key = state.code.fingerprint;
  $('check').disabled = busy; $('cancel').hidden = !busy; $('target').disabled = busy;
  $('target').replaceChildren(...state.targets.map(x => el('option', { value: x, textContent: x }))); $('target').value = state.target;
  const passed = state.history.some(h => h.ok && h.code === key && h.target === state.target);
  $('stages').replaceChildren(...['code', 'build', 'fly', 'judge', 'fix'].map(k => {
    const s = k === 'code' ? (passed ? 'ok' : '') : state.stages[k] || '';
    const note = k === 'code' ? t(passed ? 'checkedCode' : 'uncheckedCode') : k === 'judge' && (s === 'ok' || s === 'ng') ? t('j_' + s) : t('s_' + (s || 'none'));
    return el('li', { className: s }, el('b', { textContent: t('st_' + k) }), el('small', { textContent: (s === 'ok' ? '✓ ' : s === 'ng' ? '✕ ' : '') + note }));
  }));
  const c = state.code;
  $('codeInfo').textContent = c.error || (c.files.length ? t('changedFiles', c.files.length) : t('noChange')) + (c.head ? ` / ${c.head}` : '');
  $('files').replaceChildren(...c.files.map(f => el('li', {}, el('span', { textContent: f.name }), el('span', { textContent: f.added === 'new' ? t('newFile') : `+${f.added} −${f.removed}` }))));
  drawDiff($('diff'), c.diff);
  $('history').replaceChildren(...state.history.slice().reverse().map(h => {
    const b = el('button', { onclick: () => openRun(h.id) }, el('span', { className: h.ok ? 'pass' : 'fail', textContent: h.ok ? '✓' : '✕' }),
      el('span', { textContent: when(h.time) }),
      el('span', { textContent: h.name + (h.fix ? ` (${t('byFix')})` : '') }), el('code', { textContent: h.code }));
    b.setAttribute('aria-current', String(run?.id === h.id));
    return el('li', {}, b);
  }));
  drawFix();
}
function drawDiff(pre, text) {
  if (pre.dataset.text === text) return;      // keep the scroll position / 読んでいる位置を保つ
  pre.dataset.text = text;
  pre.replaceChildren(...(text ? text.replace(/\n$/, '').split('\n') : []).map(line => el('span', {
    className: /^(\+\+\+|---|diff|index|@@)/.test(line) ? 'h' : line[0] === '+' ? 'a' : line[0] === '-' ? 'd' : '', textContent: line || ' ' })));
}
function drawFix() {
  const f = state.fix, working = state.job === 'fix', failed = run && !run.ok && !run.fix;
  const stale = failed && (run.code !== state.code.fingerprint || run.target !== state.target);
  $('fixAsk').hidden = !!f || !failed || stale || !state.claude;
  $('fix').disabled = !!state.job;
  $('fixIntro').textContent = f ? '' : !state.claude ? t('fixNoClaude') : !failed ? t('fixNeed') : stale ? t('fixStale') : t('fixIntro');
  $('fixState').textContent = f ? t('f_' + f.state, f.rounds) + (f.outside.length ? ` ${f.outside.join(', ')}` : '') : '';
  $('fixSummary').textContent = f && !working ? f.summary : '';
  $('fixButtons').hidden = !f || working; $('adopt').hidden = f?.state !== 'ready'; $('discard').textContent = t(f?.state === 'ready' ? 'discard' : 'closeFix');
  $('fixDiff').hidden = !f?.diff; drawDiff($('fixDiff'), f?.diff || '');
  $('fixWork').hidden = !f?.events.length;
  if (working) $('fixWork').open = true;
  $('events').replaceChildren(...(f?.events || []).map(e => el('li', { textContent: e.kind === 'say' ? e.text : `${e.kind} ${e.text}` })));
}

// --- One run / 1 回の実行 ---
async function openRun(id) {
  try { run = { id, ...(await get('/api/run?id=' + encodeURIComponent(id))) }; } catch { return; }
  const before = state.history.slice(0, state.history.findIndex(h => h.id === id)).reverse().find(h => h.key === run.key && h.failed_at !== 'build' && h.failed_at !== 'fly');
  await pickOther(before?.id || '');
}
async function pickOther(id) {
  try { other = id ? { id, ...(await get('/api/run?id=' + encodeURIComponent(id))) } : null; } catch { other = null; }     // its record was deleted / 記録が消された
  drawRun(); draw();
}
function drawRun() {
  $('empty').hidden = !!run; $('shown').hidden = !run || !run.curves.height;
  if (!run) { $('verdict').textContent = ''; $('runInfo').textContent = ''; return; }
  $('verdict').className = run.ok ? 'pass' : 'fail';
  $('verdict').textContent = run.ok ? '✓ ' + t('pass') : '✕ ' + t(run.failed_at === 'judge' ? 'fail' : 'fail_' + run.failed_at);
  $('runInfo').textContent = `${run.experiment.title}${run.fix ? ` (${t('byFix')})` : ''} / ${t('noise')}: ${t('n_' + run.noise)}`;
  if (!run.curves.height) return;
  $('signals').replaceChildren(...Object.keys(run.curves).map(k => { const b = el('button', { textContent: t(k), onclick: () => { signal = k; drawRun(); } }); b.setAttribute('aria-pressed', String(k === signal)); return b; }));
  const options = state.history.filter(h => h.id !== run.id && h.name === run.experiment.name && h.failed_at !== 'build' && h.failed_at !== 'fly').reverse();
  $('compare').replaceChildren(el('option', { value: '', textContent: t('none') }), ...options.map(h => el('option', { value: h.id, textContent: `${h.ok ? '✓' : '✕'} ${h.id.slice(9, 15).replace(/(..)(..)(..)/, '$1:$2:$3')} ${h.code}` })));
  $('compare').value = other?.id || '';
  drawChecks(); drawChart();
}
const fixed = (v, unit) => v == null ? t('unmeasured') : `${v.toFixed(unit === 'deg' ? 1 : 2)} ${t('u_' + unit)}`;
function drawChecks() {
  const same = other && other.key === run.key ? other.checks : null;
  $('checks').replaceChildren(el('tr', {}, el('th', { textContent: t('cond') }), el('th', { className: 'n', textContent: t('range') }), el('th', { className: 'n', textContent: t('value') }), ...(same ? [el('th', { className: 'n', textContent: t('other') })] : [])),
    ...run.checks.map((c, i) => {
      const cell = k => el('td', { className: `n ${k.ok ? 'pass' : 'fail'}`, textContent: `${k.ok ? '✓' : '✕'} ${k.value == null && k.key !== 'criterion' ? '' : fixed(k.value, k.unit)}` });
      return el('tr', {}, el('td', { textContent: c.label || t(c.key) }), el('td', { className: 'n', textContent: c.key === 'criterion' ? `${c.min} ${t('to')} ${c.max} ${t('u_' + c.unit)}` : '' }), cell(c), ...(same ? [cell(same[i])] : []));
    }));
}
function drawChart() {
  const unit = defs.signals[signal], curve = run.curves[signal], unitText = t('u_' + unit);
  const line = (c, name, color, extra = {}) => ({ x: c.t, y: c.v, name, mode: 'lines', line: { color, width: 2, ...extra }, hovertemplate: `%{y:.3f} ${unitText}` });
  const data = [];
  if (other?.curves[signal]?.used) data.push(line(other.curves[signal].used, t('other'), css('--other')));
  if (run.source === 'truth' && curve.estimate) data.push(line(curve.estimate, t('estimate'), css('--estimate'), { dash: 'dot' }));
  data.push(line(curve.used, t(run.source === 'truth' ? 'truth' : 'estimate'), css('--truth')));
  const shapes = [], marks = [], starts = run.starts;
  run.experiment.steps.forEach((s, i) => {
    shapes.push({ type: 'line', x0: starts[i], x1: starts[i], y0: 0, y1: 1, yref: 'paper', line: { color: css('--line'), width: 1 } });
    marks.push({ x: starts[i], y: 1, yref: 'paper', xanchor: 'left', yanchor: 'bottom', showarrow: false, font: { size: 11, color: css('--ink2') }, text: `${i + 1}` });
  });
  for (const c of run.experiment.criteria) if (c.signal === signal) shapes.push({ type: 'rect', layer: 'below', x0: starts[c.step - 1] + c.from, x1: starts[c.step - 1] + c.to, y0: c.min, y1: c.max, fillcolor: css('--band'), opacity: .13, line: { width: 0 } });
  Plotly.react('chart', data, {
    datarevision: ++revision,       // without it Plotly keeps no range when only the labels change / これがないと、文字だけ変えたときに範囲が失われる
    margin: { l: 54, r: 12, t: 34, b: 44 }, paper_bgcolor: 'rgba(0,0,0,0)', plot_bgcolor: 'rgba(0,0,0,0)', font: { color: css('--ink2'), size: 12, family: getComputedStyle(document.body).fontFamily },
    hovermode: 'x unified', hoverlabel: { bgcolor: css('--panel'), font: { color: css('--ink') } }, showlegend: data.length > 1, legend: { orientation: 'h', y: 1.1, x: 1, xanchor: 'right', yanchor: 'bottom' },
    xaxis: { title: { text: t('time') }, gridcolor: css('--line'), zeroline: false }, yaxis: { title: { text: `${t(signal)} [${unitText}]` }, gridcolor: css('--line'), zeroline: false }, shapes, annotations: marks,
  }, { displayModeBar: false, responsive: true });
  $('chartNote').textContent = run.experiment.steps.map((s, i) => `${i + 1} ${t(s[0])}${s[1] ? ' ' + s[1] + t('u_' + defs.verbs[s[0]][0]) : ''}`).join(lang === 'ja' ? '、' : ', ') + (lang === 'ja' ? '。' : '. ') + t('band');
}

// --- Frame / 枠 ---
function setTab(k) {
  tab = k;
  for (const n of ['code', 'log', 'fix']) $('pane-' + n).hidden = n !== k;
  $('sideTabs').replaceChildren(...[['code', 'code'], ['log', 'log'], ['fix', 'fixTab']].map(([n, label]) => { const b = el('button', { textContent: t(label), onclick: () => setTab(n) }); b.setAttribute('aria-pressed', String(n === k)); return b; }));
  if (k === 'log') $('log').scrollTop = $('log').scrollHeight;
}
function setLanguage(l) {
  lang = l; localStorage.setItem('sf-lang', l); document.documentElement.lang = l; $('lang').value = l; document.title = t('title');
  document.querySelectorAll('[data-t]').forEach(e => { e.textContent = t(e.dataset.t); });
  document.querySelectorAll('[data-tl]').forEach(e => { e.ariaLabel = t(e.dataset.tl); });
  const noise = $('noise').value || 'n1';
  $('noise').replaceChildren(...['off', 'n0', 'n1', 'n2'].map(n => el('option', { value: n, textContent: t('n_' + n) }))); $('noise').value = noise;
  if (state?.message) show(state.message[lang]);
  setTab(tab); drawExperiment(); draw(); if (run) drawRun();
}
function receive(next) {
  const before = state;
  state = next;
  if (next.log.from < logLines.total) { logLines = []; logLines.total = 0; }
  if (next.log.lines.length) {
    const atEnd = $('log').scrollHeight - $('log').scrollTop - $('log').clientHeight < 40;
    logLines.push(...next.log.lines); logLines.splice(0, logLines.length - 1500);
    $('log').textContent = logLines.join('\n');
    if (atEnd) $('log').scrollTop = $('log').scrollHeight;
  }
  logLines.total = next.log.from + next.log.lines.length;
  if (next.message && (!before || JSON.stringify(before.message) !== JSON.stringify(next.message))) show(next.message[lang]);
  const last = next.history.at(-1);
  if (last && last.id !== before?.history.at(-1)?.id) openRun(last.id);
  draw();
}

$('lang').onchange = e => setLanguage(e.target.value);
$('expSelect').onchange = e => { exp = copy(defs.experiments.find(x => x.name === e.target.value)); openedAs = exp.name; drawExperiment(); };
$('expTitle').onchange = e => { exp.title = e.target.value; };
$('expName').onchange = e => { exp.name = e.target.value.trim(); };
$('addStep').onclick = () => { exp.steps.splice(Math.max(0, exp.steps.length - 1), 0, ['hold', 5]); drawExperiment(); };
$('addCriterion').onclick = () => { exp.criteria.push({ label: t('height'), signal: 'height', stat: 'mean', step: Math.min(2, exp.steps.length), from: 0, to: 3, min: 0.4, max: 0.6 }); drawExperiment(); };
$('save').onclick = async () => { const name = exp.name; if (await post('/api/save', { experiment: exp, opened_as: openedAs })) { await loadExperiments(name); $('save').textContent = t('saved'); setTimeout(() => { $('save').textContent = t('save'); }, 2000); } };
$('check').onclick = async () => { if (await post('/api/check', { experiment: exp, noise: $('noise').value })) setTab('log'); };
$('cancel').onclick = () => post('/api/cancel');
$('target').onchange = e => post('/api/target', { target: e.target.value });
$('edit').onclick = () => post('/api/edit');
$('fix').onclick = () => post('/api/fix', { run: run.id, hint: $('hint').value });
$('adopt').onclick = () => post('/api/adopt');
$('discard').onclick = () => post('/api/discard');
$('compare').onchange = e => pickOther(e.target.value);
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => run && drawRun());

logLines.total = 0;
setLanguage(lang);
loadExperiments().then(() => {
  const events = new EventSource('/api/events');
  events.onmessage = e => receive(JSON.parse(e.data));
  events.onopen = () => { if ($('message').textContent === t('offline')) show(''); };
  events.onerror = () => show(t('offline'));
});
