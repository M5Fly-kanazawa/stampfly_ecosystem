// Page of `sf dashboard`. Plain JavaScript; Plotly draws the charts.
// Text from files, logs and AI agents is only ever set as textContent.
// `sf dashboard` の画面。素の JavaScript で、グラフは Plotly が描く。
// ファイル・ログ・AI エージェントから来る文字は、必ず textContent で入れる。
'use strict';

const TEXT = {
  ja: {
    title: 'StampFly 開発ダッシュボード', target: '対象', noise: 'センサのノイズ', check: 'ビルドして確かめる', checkAgain: 'もう一度確かめる', cancel: '止める', setup: '実験の設定', close: '閉じる',
    openSetup: (target, noise) => `実験の設定（${target}、ノイズ ${noise}）`, newExp: '新しい実験', checkThis: 'この設定で確かめる',
    experiment: '実験', expTitle: '説明', steps: '手順', criteria: '合格の条件', addStep: '手順を足す', addCriterion: '条件を足す',
    expName: '名前（英小文字と数字）', save: '保存', saveHint: '保存しなくても実行できます。', saved: '保存しました',
    empty: '機体のファームウェアをPCの中で飛ばし、ここに飛び方と合否を出します。機体は使いません。',
    compare: '比べる', none: 'なし', history: 'これまでの実行', code: 'コードの変更', log: '実行の記録', edit: 'エディタで開く', times: n => `${n}回`, lines: n => `${n}行`,
    noChange: 'コミットしていない変更はありません', changedFiles: (n, a, r) => `${n}ファイル +${a} −${r}`, newFile: '新規',
    st_ai: 'AIの作業', st_build: 'ビルド', st_fly: 'SILSで飛行', st_judge: '合否の判定',
    notYet: 'まだ確かめていません', whyNew: 'この実験は、まだ飛ばしていません。', whyCode: '前に確かめた後で、コードが変わりました。', whySetup: '前に確かめた後で、実験の設定が変わりました。', whyRecord: 'この実験の記録が、もうありません。',
    last: (verdict, time) => `下に出ているのは前回の結果です: ${verdict}（${time}）`, next: '次にすること',
    pass: '合格', fail: '不合格', fail_build: 'ビルドに失敗', fail_fly: 'SILSの実行に失敗', allMet: n => `条件${n}つを、すべて満たしました。`, was: (v, r) => `${v}（合格の範囲 ${r}）`, andMore: n => `ほか${n}つ`,
    older: v => `前の実行: ${v}`, toLatest: '最新に戻る', olderNote: time => `${time} の実行を見ています。今のコードの結果とは限りません。`,
    doing_build: 'ビルドしています', doing_fly: 'SILSで飛ばしています', doing_judge: '合否を調べています', doing: '準備しています', doingAi: (a, n) => `${a}が作業しています${n > 1 ? `（${n}回目）` : ''}`, checkingAi: 'AIの変更を確かめています',
    askFix: '不合格の原因を調べて、直してください。', askFixButton: a => `${a}に原因を調べて直してもらう`, seeLog: '実行の記録を見る', openOther: title => `「${title}」を見る`, checkOther: title => `「${title}」も確かめる`, otherFailed: 'ほかの実験が不合格です。', otherLeft: 'まだ確かめていない実験があります。', allPassed: '保存してある実験は、今のコードですべて合格しています。',
    finite: '数値の異常がない', took_off: '離陸した', landed: '最後に着陸している', basics: '数値の異常なし、離陸、着陸', unmeasured: '測れない',
    height: '高さ', tilt: '傾き', drift: '離陸点からのずれ', speed: '速さ', mean: '平均', max: '最大', min: '最小', before: '前',
    truth: '物理モデルの真値', estimate: '機体の推定値', other: '比べる実行', time: '起動からの時間 [s]', band: '帯は合格の範囲です。', byAi: 'AIの変更',
    takeoff: '離陸', hold: '待つ', up: '上がる', down: '下がる', forward: '前へ', back: '後ろへ', left: '左へ', right: '右へ', cw: '右に回る', ccw: '左に回る', land: '着陸',
    u_s: '秒', u_cm: 'cm', u_deg: '度', u_m: 'm', 'u_m/s': 'm/s', stepNo: '手順', sec: '秒の', to: '〜', remove: '消す', range: '範囲', cond: '条件',
    n_off: 'なし', n_n0: '小', n_n1: '中', n_n2: '大',
    ai: 'AIに頼む', agent: 'エージェント', send: '送る', newChat: '新しい話にする', placeholder: '例: 上昇をもう少しなめらかにして／このゲインは何に効く？',
    aiNone: 'このPCにAIエージェントが見つかりません。Claude Code、Codex、Gemini CLI、GitHub Copilot CLI、OpenCodeなどを入れてサインインし、この画面を読み込み直すと、ここから頼めます。',
    aiSignedOut: a => `${a}はサインインしていないようです。端末で一度起動してサインインしてください。`,
    aiFilesOnly: a => `コードの写しの中で作業し、変えたときはSILSで確かめます。採用するまで、手元のコードは変わりません。コマンドは動かせません。${a}の利用枠を使います。`,
    aiOther: a => `コードの写しの中で作業し、変えたときはSILSで確かめます。採用するまで、手元のコードは変わりません。コマンドの実行は断りますが、エージェントの設定によっては動くことがあります。${a}の利用枠を使います。`,
    acts: n => `作業の記録 ${n}件`, refused: '断った', ev_adopted: '採用しました。手元のコードに入っています（コミットはしていません）。', ev_discarded: '採用しませんでした。', ev_outside: '変えてはいけないファイルを変えたので、取り消しました: ', ev_error: 'できませんでした: ', ev_signed_out: 'サインインが要ります。端末でエージェントを一度起動してサインインしてください: ',
    ev_ok: 'この変更は、SILSで合格しました。', ev_ng: 'この変更は、SILSで不合格でした。', ev_ng_build: 'この変更は、ビルドできませんでした。', ev_ng_fly: 'この変更では、SILSの実行に失敗しました。',
    change_ready: 'AIの変更は、SILSで合格しました', change_failed: 'AIの変更は、SILSで不合格でした', change_broken: 'AIの変更は、飛ばせませんでした', change_: 'AIの変更は、まだ確かめていません',
    readChange: '変更を見て決める', recheck: 'この変更をもう一度確かめる', changeStale: '今の手元のコードに重ねた版は、まだ飛ばしていません。', checkedOn: (title, noise) => `確かめた実験: ${title}（ノイズ ${noise}）`, decide: '差分を読んでから、採用するかどうかを決めてください。', decideFailed: '続けて頼むか、採用しないを選べます。', adopt: 'この変更を採用する', adoptFailed: '不合格のまま採用する', discard: '採用しない',
    vehicle: '機体', usb: 'USB', look: '中身を調べる（機器が再起動します）', wifi: 'Wi-Fi', address: '機体のIPアドレス', listen: 'つながりを確かめる',
    wifiNote: '機体のWi-Fiは、既定では切れています。入れ方は docs/next_step.md の「WiFi を使う準備」にあります。ほかのPCで飛行を記録しているときは押さないでください。その記録が止まります。',
    noDevice: 'USBに機体も送信機も見つかりません。データ通信のできるUSBケーブルでつないでください。', notLooked: 'USBで見えるだけでは、機体か送信機か分かりません。中身を調べると分かります。',
    role_vehicle: '機体', role_controller: '送信機', role_: '機体か送信機か、まだ分かりません', unsure: '中身を見ても、機体か送信機か分かりません',
    isVehicle: 'これは機体です', isController: 'これは送信機です', tellHint: '自信がないときは、片方のUSBケーブルを抜いて確かめてください。',
    fw_same: time => `今のコードを ${time} に書き込みました`, fw_old: time => `${time} に書き込んだ後で、コードか設定が変わりました`, fw_factory: '出荷時のファームウェアが入っています', fw_other: '入っている版は、今のコードと同じか分かりません', fw_none: 'ファームウェアが入っていません', fw_half: '前の書き込みが終わっていません。もう一度書き込んでください',
    built: (project, time) => `${project}、ビルド ${time}`, readError: '中身を読めませんでした。sf monitor を閉じ、USBケーブルをつなぎ直してください: ',
    flash: '今のコードを機体に書き込む', flashUnchecked: '合格を確かめていないコードを書き込む', st_fw: '機体用のビルド', st_who: '機体かどうかの確認', st_ready: '書き込みの準備', doing_ready: '書き込みの準備をしています', st_write: '書き込み', doing_fw: '機体用にビルドしています', doing_who: '書き込む相手を確かめています', doing_write: '機体に書き込んでいます。USBケーブルを抜かないでください',
    doing_look: '機器の中身を調べています', doing_link: '機体からのデータを待っています', gistNone: 'USBにつながっていません', gistLive: 'Wi-Fi: データを受信中', liveNote: '今の高さ（機体の推定値）。記録を終えると、飛行ごとのグラフと値が出ます。', sinceNow: '今からの時間 [s]', gistUsb: n => `USBに${n}台`, flashNext: 'このコードを機体に書き込めます。',
    linkOk: '機体からデータが届いています', linkFacts: (v, rate, lost, all) => `電池 ${v} V、毎秒 ${rate} 回の記録、3秒で${all}個のうち${lost}個のパケットが欠落`, lowBattery: '電池が3.4 Vを下回っています。充電してください。',
    why_other_network: 'このPCは、機体のWi-Fiにつながっていません。Wi-Fiの一覧から StampFly- で始まる名前を選んでください。機体をルータにつないでいるときは、機体のIPアドレスを入れてください。', why_unreachable: 'このPCは、ネットワークにつながっていません。', why_refused: 'PCが通信を止めました。macOSでは「システム設定 > プライバシーとセキュリティ > ローカルネットワーク」で、端末アプリを許可してください。', why_silent: '機体から何も届きません。機体の電源と、IPアドレスを確かめてください。', why_recording: 'このPCで sf log wifi が記録中です。確かめるとその記録が止まるので、終わってから押してください。',
    linkBad: 'つながっていません', at: time => `${time} の確認`,
    record: '飛行を記録', recordHow: '機体のWi-FiにつないだPCで使います。操縦は、いつもどおり送信機で行ってください。この画面は受け取るだけで、機体を動かしません。', memo: 'メモ（機体、電池、試すことなど）', folder: 'ファイルの場所を開く',
    recordFlights: '飛行を待って記録する', recordNow: '今から記録する', still: '置いたままの機体など、時間を決めて1つ記録する', endRecord: '記録を終える',
    rec_calling: '機体を呼んでいます', rec_waiting: '離陸を待っています', rec_flying: '記録しています', rec_landing: '着陸を確かめています', rec_saving: '保存しています', rec_lost: '機体からのデータが途切れました。呼び直しています', doing_recover: '途中で終わった記録を復元しています',
    recNow: (h, v) => `高さ ${h ?? '–'} m、電池 ${v ?? '–'} V`, recSaved: n => `保存した飛行: ${n}回`, recHint: '離陸すると自動で記録し、着陸すると保存して、次の離陸を待ちます。着陸の後は、「離陸を待っています」に戻ってから飛ばしてください。',
    realRun: '実機', realTitle: time => `実機の記録 ${time}`, recordAgain: 'また記録する', toSils: 'SILSの結果に戻る', f_time: '飛行時間（機体の判定）', f_length: '記録の長さ', f_height: '最大の高さ', f_drift: '離陸点からの最大のずれ', f_tilt: '最大の傾き', f_speed: '最大の速さ', f_battery: '電池の最低電圧', f_lost: '届かなかったパケット', u_V: 'V', 'u_%': '%',
    cutNote: '飛行の途中で終わっています。', lateNote: '飛んでいる途中から始まっています。', doubtful: '記録の検査で問題が見つかりました。実行の記録を見てください。', flashedCode: code => `この画面から最後に書き込んだコード ${code}`, estimateOnly: '機体の推定値で、外から測った値ではありません。', sinceLiftoff: '離陸からの時間 [s]', sinceStart: '記録の初めからの時間 [s]',
    offline: 'ダッシュボードとの接続が切れました。端末で sf dashboard が動いているか見てください。',
  },
  en: {
    title: 'StampFly development dashboard', target: 'Target', noise: 'Sensor noise', check: 'Build and check', checkAgain: 'Check again', cancel: 'Stop', setup: 'Experiment setup', close: 'Close',
    openSetup: (target, noise) => `Experiment setup (${target}, noise ${noise})`, newExp: 'New experiment', checkThis: 'Check with this setup',
    experiment: 'Experiment', expTitle: 'Description', steps: 'Steps', criteria: 'Criteria', addStep: 'Add a step', addCriterion: 'Add a criterion',
    expName: 'Name (lower-case letters, digits)', save: 'Save', saveHint: 'You can run it without saving.', saved: 'Saved',
    empty: 'The vehicle firmware flies inside this PC, and its flight and verdict appear here. No vehicle is used.',
    compare: 'Compare with', none: 'nothing', history: 'Earlier runs', code: 'Code changes', log: 'Output', edit: 'Open in editor', times: n => `${n}`, lines: n => `${n} lines`,
    noChange: 'No uncommitted changes', changedFiles: (n, a, r) => `${n} file(s) +${a} −${r}`, newFile: 'new',
    st_ai: 'AI at work', st_build: 'Build', st_fly: 'Fly on the SILS', st_judge: 'Judge',
    notYet: 'Not checked yet', whyNew: 'This experiment has not been flown.', whyCode: 'The code changed after the last check.', whySetup: 'The experiment setup changed after the last check.', whyRecord: 'The record of this experiment is gone.',
    last: (verdict, time) => `Below is the previous result: ${verdict} (${time})`, next: 'Next',
    pass: 'Passed', fail: 'Failed', fail_build: 'Build failed', fail_fly: 'SILS run failed', allMet: n => `All ${n} conditions are met.`, was: (v, r) => `${v} (passing range ${r})`, andMore: n => `and ${n} more`,
    older: v => `Earlier run: ${v}`, toLatest: 'Back to the latest', olderNote: time => `You are looking at the run of ${time}. It may not be the result of the current code.`,
    doing_build: 'Building', doing_fly: 'Flying on the SILS', doing_judge: 'Judging', doing: 'Getting ready', doingAi: (a, n) => `${a} is at work${n > 1 ? ` (round ${n})` : ''}`, checkingAi: 'Checking the AI’s change',
    askFix: 'Find the cause of the failure and fix it.', askFixButton: a => `Have ${a} find the cause and fix it`, seeLog: 'See the output', openOther: title => `See “${title}”`, checkOther: title => `Also check “${title}”`, otherFailed: 'Another experiment fails.', otherLeft: 'Some experiments are not checked yet.', allPassed: 'All saved experiments pass with the current code.',
    finite: 'No invalid numbers', took_off: 'Took off', landed: 'On the ground at the end', basics: 'Valid numbers, took off, landed', unmeasured: 'not measured',
    height: 'Height', tilt: 'Tilt', drift: 'Distance from takeoff', speed: 'Speed', mean: 'mean', max: 'max', min: 'min', before: 'before',
    truth: 'Truth of the physics model', estimate: 'Estimate of the vehicle', other: 'Compared run', time: 'Time since boot [s]', band: 'The bands are the passing ranges.', byAi: 'the AI’s change',
    takeoff: 'take off', hold: 'wait', up: 'up', down: 'down', forward: 'forward', back: 'back', left: 'left', right: 'right', cw: 'turn right', ccw: 'turn left', land: 'land',
    u_s: 's', u_cm: 'cm', u_deg: 'deg', u_m: 'm', 'u_m/s': 'm/s', stepNo: 'step', sec: 's,', to: 'to', remove: 'Remove', range: 'Range', cond: 'Criterion',
    n_off: 'none', n_n0: 'low', n_n1: 'medium', n_n2: 'high',
    ai: 'Ask the AI', agent: 'Agent', send: 'Send', newChat: 'New conversation', placeholder: 'For example: make the climb smoother / what does this gain affect?',
    aiNone: 'No AI agent was found on this PC. Install one and sign in (Claude Code, Codex, Gemini CLI, GitHub Copilot CLI, OpenCode and others), then reload this page to ask from here.',
    aiSignedOut: a => `${a} does not seem to be signed in. Start it once in a terminal and sign in.`,
    aiFilesOnly: a => `It works in a copy of the code, and a change is checked on the SILS. Your files stay as they are until you adopt it. It cannot run commands. This uses your ${a} usage.`,
    aiOther: a => `It works in a copy of the code, and a change is checked on the SILS. Your files stay as they are until you adopt it. Requests to run commands are refused, but depending on its settings the agent may run some without asking. This uses your ${a} usage.`,
    acts: n => `What it did: ${n}`, refused: 'refused', ev_adopted: 'Adopted. It is in your files (not committed).', ev_discarded: 'Not adopted.', ev_outside: 'Dropped, because it changed files that may not be touched: ', ev_error: 'It did not work: ', ev_signed_out: 'It needs you to sign in. Start the agent once in a terminal: ',
    ev_ok: 'This change passed on the SILS.', ev_ng: 'This change failed on the SILS.', ev_ng_build: 'This change does not build.', ev_ng_fly: 'The SILS run failed with this change.',
    change_ready: 'The AI’s change passed on the SILS', change_failed: 'The AI’s change failed on the SILS', change_broken: 'The AI’s change could not be flown', change_: 'The AI’s change is not checked yet',
    readChange: 'Look at the change and decide', recheck: 'Check this change again', changeStale: 'It has not been flown on top of your code as it is now.', checkedOn: (title, noise) => `Checked with: ${title} (noise ${noise})`, decide: 'Read the difference, then decide whether to adopt it.', decideFailed: 'You can ask for more or discard it.', adopt: 'Adopt this change', adoptFailed: 'Adopt although it failed', discard: 'Do not adopt',
    vehicle: 'Vehicle', usb: 'USB', look: 'Look inside (the devices restart)', wifi: 'Wi-Fi', address: 'IP address of the vehicle', listen: 'Check the connection',
    wifiNote: 'The Wi-Fi of the vehicle is off by default. docs/next_step.md, "Getting ready to use WiFi", tells how to switch it on. Do not press this while another PC records a flight: that recording would end.',
    noDevice: 'No vehicle or controller on USB. Connect one with a USB cable that carries data.', notLooked: 'Over USB the vehicle and the controller look the same. Looking inside tells them apart.',
    role_vehicle: 'Vehicle', role_controller: 'Controller', role_: 'Vehicle or controller: not known yet', unsure: 'Even the firmware does not tell whether this is the vehicle or the controller',
    isVehicle: 'This is the vehicle', isController: 'This is the controller', tellHint: 'If you are not sure, unplug one of the USB cables and see which one goes.',
    fw_same: time => `The current code was flashed at ${time}`, fw_old: time => `The code or settings changed after flashing at ${time}`, fw_factory: 'It holds the factory firmware', fw_other: 'It is not known whether it holds the current code', fw_none: 'It holds no firmware', fw_half: 'The last flashing did not finish. Flash it again',
    built: (project, time) => `${project}, built ${time}`, readError: 'Could not read it. Close sf monitor and reconnect the USB cable: ',
    flash: 'Flash the current code to the vehicle', flashUnchecked: 'Flash code that has not passed', st_fw: 'Build for the vehicle', st_who: 'Make sure it is the vehicle', st_ready: 'Get ready to write', doing_ready: 'Getting ready to write', st_write: 'Flash', doing_fw: 'Building for the vehicle', doing_who: 'Making sure of the device', doing_write: 'Flashing the vehicle. Do not unplug the USB cable',
    gistLive: 'Wi-Fi: receiving data', liveNote: 'Height right now, as the vehicle estimates it. When you end recording, the chart and values of each flight appear.', sinceNow: 'Time from now [s]', doing_look: 'Looking inside the devices', doing_link: 'Waiting for data from the vehicle', gistNone: 'nothing on USB', gistUsb: n => `${n} on USB`, flashNext: 'This code can go to the vehicle.',
    linkOk: 'Data is arriving from the vehicle', linkFacts: (v, rate, lost, all) => `Battery ${v} V, ${rate} samples per second, ${lost} of ${all} packets lost in 3 seconds`, lowBattery: 'The battery is below 3.4 V. Charge it.',
    why_other_network: 'This PC is not on the Wi-Fi of the vehicle. Choose the network whose name starts with StampFly-. If the vehicle is on a router, enter its IP address.', why_unreachable: 'This PC is not on any network.', why_refused: 'The PC stopped the connection. On macOS, allow your terminal app in System Settings > Privacy & Security > Local Network.', why_silent: 'Nothing arrives from the vehicle. Check its power and the IP address.', why_recording: 'sf log wifi is recording on this PC. Checking would end that recording, so wait until it is done.',
    linkBad: 'Not connected', at: time => `Checked at ${time}`,
    record: 'Record a flight', recordHow: 'Use it on a PC connected to the Wi-Fi of the vehicle. Fly with the controller as usual. This page only receives; it does not move the vehicle.', memo: 'Note (vehicle, battery, what you try)', folder: 'Open the folder of the file',
    recordFlights: 'Wait for flights and record them', recordNow: 'Record from now', still: 'Record one file of a fixed length, for example of a vehicle that stays put', endRecord: 'End recording',
    rec_calling: 'Calling the vehicle', rec_waiting: 'Waiting for the takeoff', rec_flying: 'Recording', rec_landing: 'Making sure it has landed', rec_saving: 'Saving', rec_lost: 'The data from the vehicle stopped. Calling again', doing_recover: 'Recovering a recording that was cut off',
    recNow: (h, v) => `Height ${h ?? '–'} m, battery ${v ?? '–'} V`, recSaved: n => `Flights saved: ${n}`, recHint: 'Recording starts by itself at the takeoff. After the landing the flight is saved and the next takeoff is awaited. Take off again only when the page says so.',
    realRun: 'real', realTitle: time => `Recording of the vehicle, ${time}`, recordAgain: 'Record again', toSils: 'Back to the SILS result', f_time: 'Time in the air, as the vehicle sees it', f_length: 'Length', f_height: 'Greatest height', f_drift: 'Greatest distance from takeoff', f_tilt: 'Greatest tilt', f_speed: 'Greatest speed', f_battery: 'Lowest battery voltage', f_lost: 'Packets that did not arrive', u_V: 'V', 'u_%': '%',
    cutNote: 'It ends before the landing.', lateNote: 'It begins in the middle of the flight.', doubtful: 'The check of this recording found a problem. See the output.', flashedCode: code => `last code flashed from this page: ${code}`, estimateOnly: 'These are estimates of the vehicle, not measured from outside.', sinceLiftoff: 'Time since takeoff [s]', sinceStart: 'Time since the start [s]',
    offline: 'Lost the connection. See whether sf dashboard is still running in the terminal.',
  },
};

const $ = id => document.getElementById(id);
const el = (tag, props = {}, ...children) => { const e = Object.assign(document.createElement(tag), props); e.append(...children); return e; };
const svg = (tag, attributes, ...children) => { const e = document.createElementNS('http://www.w3.org/2000/svg', tag); for (const [k, v] of Object.entries(attributes)) e.setAttribute(k, v); e.append(...children); return e; };
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const copy = x => JSON.parse(JSON.stringify(x));
const TOKEN = document.querySelector('meta[name=sf-token]').content;

let lang = localStorage.getItem('sf-lang') || (navigator.language.startsWith('ja') ? 'ja' : 'en');
let state = null, defs = null, exp = null, openedAs = '', noise = 'n1', agentId = localStorage.getItem('sf-agent') || '';
let run = null, other = null, pinned = '', signal = 'height', logLines = [], revision = 0;
const t = (key, ...args) => { const v = TEXT[lang][key]; return typeof v === 'function' ? v(...args) : v ?? key; };

async function get(path) { const r = await fetch(path); if (!r.ok) throw new Error(path); return r.json(); }
async function post(path, body = {}) {
  show('');         // before the request: its result may reach the page first / 結果のほうが先に届くことがあるので、送る前に消す
  const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-SF-Token': TOKEN }, body: JSON.stringify(body) });
  const answer = await r.json();
  if (answer.error) show(answer.error[lang]);
  return !answer.error;
}
function show(text) {       // the dialog covers the page, so it has a line of its own / 設定の窓は画面を覆うので、窓の中にも出す
  for (const id of ['message', 'setupMessage', 'recorderMessage']) { $(id).textContent = text; $(id).hidden = !text; }
}

// --- Which run answers the question on the page / 画面の問いに答えている実行はどれか ---
const agentNow = () => state.agents.find(a => a.id === agentId) || state.agents[0];
const usable = a => a && !a.signed_out;
const keyOf = e => JSON.stringify([e.steps, e.criteria]);
// A version made by the AI counts once it is the user's own code, or while it waits for a decision
// AI が作った版は、利用者のコードになった後か、採用を決める間だけ数える
const counts = h => !h.fix || h.adopted || h.code === state.code.fingerprint || (h.id === state.chat.check && !!state.chat.diff);
const runsOf = name => state.history.filter(h => h.name === name && h.target === state.target && counts(h));
// Changes the AI is waiting with, and the run that checked it / 採用を待つ AI の変更と、それを確かめた実行
const pending = () => state.chat.diff ? state.chat : null;
function latestOf() {           // the newest run that answers for the code, steps and noise chosen now; else the newest of that name
  // 今のコード・手順・ノイズに当てはまる、いちばん新しい実行。なければ、その名前でいちばん新しい実行
  const all = runsOf(exp.name), saved = defs.experiments.find(e => e.name === exp.name), check = pending()?.check;
  if (check && all.some(h => h.id === check)) return all.find(h => h.id === check);
  const key = saved && keyOf(saved) === keyOf(exp) ? defs.keys[exp.name][noise] : '';
  return all.findLast(h => h.key === key && h.code === state.code.fingerprint) || all.at(-1);
}
function standing(name) {       // of a saved experiment with the current code / 保存してある実験の、今のコードでの状態
  const h = state.history.findLast(x => x.key === defs.keys[name]?.[noise] && x.code === state.code.fingerprint && x.target === state.target);
  return h ? (h.ok ? 'ok' : 'ng') : '';
}
const verdictOf = r => t(r.ok ? 'pass' : r.failed_at === 'judge' ? 'fail' : 'fail_' + r.failed_at);
const rangeOf = c => `${c.min} ${t('to')} ${c.max} ${t('u_' + c.unit)}`;
const fixed = (v, unit) => v == null ? t('unmeasured') : `${v.toFixed(['deg', 's', '%'].includes(unit) ? 1 : 2)} ${t('u_' + unit)}`;
const nameOf = c => c.label || t(c.key);
function when(seconds) {
  const d = new Date(seconds * 1000), today = d.toDateString() === new Date().toDateString();
  return d.toLocaleString(lang, { ...(today ? {} : { month: 'numeric', day: 'numeric' }), hour: '2-digit', minute: '2-digit', second: '2-digit' });
}

// --- How things stand, and what to do next / 今の状態と、次にすること ---
const stale = chat => !chat.verdict || chat.base !== state.code.fingerprint;     // the check does not speak for the code as it is now / 今のコードについての合否ではない
const recheck = () => post('/api/recheck', { experiment: exp, noise });
const check = () => post('/api/check', { experiment: exp, noise });
const ask = text => post('/api/ask', { text, experiment: exp, noise, agent: agentNow().id, lang });
const open = id => { $(id).open = true; $(id).scrollIntoView({ behavior: 'smooth', block: 'nearest' }); };
function choose(name) {
  const found = defs.experiments.find(e => e.name === name);
  exp = copy(found); openedAs = name; pinned = ''; localStorage.setItem('sf-exp', name);
  drawSetup(); follow();
}

const facts = r => ['f_time', 'f_length', 'f_height', 'f_battery', 'f_lost'].map(k => r.checks.find(c => c.key === k)).filter(c => c?.value != null).map(c => `${t(c.key)} ${fixed(c.value, c.unit)}`).join(lang === 'ja' ? '、' : ', ');
function openRecorder() { $('recordAddress').value = localStorage.getItem('sf-address') || ''; if (run?.real && !$('newMemo').value) $('newMemo').value = run.memo; show(''); $('recorder').showModal(); }
async function record(seconds) {
  localStorage.setItem('sf-address', $('address').value = $('recordAddress').value.trim());
  if (await post('/api/record', { address: $('recordAddress').value, seconds, memo: $('newMemo').value })) $('recorder').close();
}

function now() {
  const chat = state.chat, latest = latestOf(), running = Object.keys(state.stages).find(k => state.stages[k] === 'run');
  const checkButton = { label: t('check'), act: check };
  if (['flash', 'look', 'link'].includes(state.job)) return { title: t(running ? 'doing_' + running : 'doing_' + state.job), text: [el('small', { textContent: logLines.at(-1) || '' })], stages: state.job === 'flash',
    actions: running === 'write' ? [] : [{ label: t('cancel'), act: () => post('/api/cancel'), plain: true }] };
  const rec = state.recording;
  if (state.job === 'record' && rec) return { title: t('rec_' + (rec.state || 'calling')), text: [...(rec.height != null || rec.voltage != null ? [t('recNow', rec.height, rec.voltage)] : []), el('small', { textContent: rec.seconds ? '' : `${t('recSaved', rec.saved)}　${t('recHint')}` })],
    actions: [{ label: t('endRecord'), act: () => post('/api/cancel'), plain: true }] };
  if (state.job === 'recover') return { title: t('doing_recover'), text: [], actions: [] };
  if (state.job) {
    const title = state.job === 'ask' && chat.state !== 'check' ? t('doingAi', state.agents.find(a => a.id === chat.agent)?.label || 'AI', chat.round)
      : state.job !== 'check' ? t('checkingAi') : t(running ? 'doing_' + running : 'doing');
    return { title, text: [el('small', { textContent: state.job === 'ask' && chat.state !== 'check' ? '' : logLines.at(-1) || '' })], stages: true, actions: [{ label: t('cancel'), act: () => post('/api/cancel'), plain: true }] };
  }
  if (pinned && run?.real) return { title: t('realTitle', when(run.time)), text: [facts(run), ...(run.in_air_at_start ? [t('lateNote')] : []), ...(run.cut ? [t('cutNote')] : []), ...(run.doubtful ? [t('doubtful')] : []), ...(run.memo ? [el('small', { textContent: run.memo })] : [])],
    actions: [{ label: t('recordAgain'), act: openRecorder }, { label: t('toSils'), act: () => { pinned = ''; follow(); }, plain: true }] };
  if (pinned && run && pinned !== latest?.id) return { title: t('older', verdictOf(run)), text: [t('olderNote', when(run.time))], actions: [{ label: t('toLatest'), act: () => { pinned = ''; follow(); } }] };
  if (chat.diff) return stale(chat) ? { title: t('change_'), text: [t('changeStale')], actions: [{ label: t('recheck'), act: recheck }] } : {
    tone: chat.verdict === 'ready' ? '' : 'ng', title: t('change_' + chat.verdict), text: [t('checkedOn', chat.experiment.title, t('n_' + chat.experiment.noise)), t(chat.verdict === 'ready' ? 'decide' : 'decideFailed')],
    actions: [...(chat.experiment.name !== exp.name && defs.experiments.some(e => e.name === chat.experiment.name) ? [{ label: t('openOther', chat.experiment.title), act: () => choose(chat.experiment.name), plain: true }] : []), { label: t('readChange'), act: () => { $('changeMore').open = true; $('change').scrollIntoView({ behavior: 'smooth', block: 'center' }); $(chat.verdict === 'ready' ? 'adopt' : 'askText').focus({ preventScroll: true }); } }],
  };
  if (!latest) return { title: t('notYet'), text: [t('whyNew')], actions: [checkButton] };
  if (!run || run.id !== latest.id) return { title: t('notYet'), text: [t('whyRecord')], actions: [checkButton] };
  const why = latest.code !== state.code.fingerprint ? 'whyCode' : keyOf(run.experiment) !== keyOf(exp) || run.noise !== noise ? 'whySetup' : '';
  if (why) return { title: t('notYet'), text: [t(why), el('small', { textContent: t('last', verdictOf(run), when(run.time)) })], actions: [checkButton] };
  if (run.ok) {
    const others = defs.experiments.filter(e => e.name !== exp.name), bad = others.find(e => standing(e.name) === 'ng'), left = others.find(e => !standing(e.name));
    const next = bad || left, ready = vehicles().length === 1 && !holdsCurrent(vehicles()[0]) ? vehicles()[0] : null;
    return { title: '✓ ' + t('pass'), text: [t('allMet', run.checks.length), el('small', { textContent: t(bad ? 'otherFailed' : left ? 'otherLeft' : 'allPassed') + (!next && ready ? ' ' + t('flashNext') : '') })],
      actions: [!next && ready ? { label: t('flash'), act: () => flash(ready) } : next ? { label: t(bad ? 'openOther' : 'checkOther', next.title || next.name), act: () => { choose(next.name); if (!bad) check(); } } : { label: t('edit'), act: () => post('/api/edit'), plain: true }, { label: t('checkAgain'), act: check, plain: true }] };
  }
  const bad = run.checks.filter(c => !c.ok), agent = agentNow();
  const text = bad.slice(0, 3).map(c => `${nameOf(c)}${c.key === 'criterion' ? ': ' + t('was', fixed(c.value, c.unit), rangeOf(c)) : ''}`);
  if (bad.length > 3) text.push(t('andMore', bad.length - 3));
  if (!bad.length) text.push(...run.tail.filter(x => /error|エラー|✗/i.test(x)).slice(0, 3).map(x => x.replace(/^\S*\/(?=(firmware|simulator)\/)/, '')));
  const actions = [usable(agent) ? { label: t('askFixButton', agent.label), act: () => ask(t('askFix')) } : { label: t('edit'), act: () => post('/api/edit') }];
  if (!bad.length) actions.push({ label: t('seeLog'), act: () => open('d-log'), plain: true });
  if (usable(agent)) actions.push({ label: t('edit'), act: () => post('/api/edit'), plain: true });
  return { tone: 'ng', title: '✕ ' + verdictOf(run), text, actions };
}
function drawNow() {
  const n = now(), box = $('now');
  box.className = n.tone || '';
  $('nowTitle').textContent = n.title;
  $('nowText').replaceChildren(...n.text.map(x => el('p', {}, x)));
  const buttons = n.actions.map(a => el('button', { className: a.plain ? '' : 'primary', textContent: a.label, onclick: a.act }));
  // Keep the buttons while only the words change, so that a click is never lost
  // 文だけが変わる間はボタンを作り直さない。押した瞬間に消えるのを防ぐ
  const labels = buttons.map(b => b.textContent).join('\n') + state.job + exp.name + pinned;
  if ($('nowActions').dataset.labels !== labels) { $('nowActions').dataset.labels = labels; $('nowActions').replaceChildren(...buttons); }
  $('stages').hidden = !n.stages;
  const names = state.job === 'flash' ? ['fw', 'who', 'ready', 'write'] : state.job === 'ask' ? ['ai', 'build', 'fly', 'judge'] : ['build', 'fly', 'judge'];
  $('stages').replaceChildren(...names.map(k => { const s = state.stages[k] || ''; return el('li', { className: s, textContent: `${s === 'ok' ? '✓' : s === 'ng' ? '✕' : s === 'run' ? '●' : '○'} ${t('st_' + k)}` }); }));
}

// --- State from the server / サーバからの状態 ---
function draw() {
  if (!state || !defs) return;
  const c = state.code, busy = !!state.job;
  if ((pinned || latestOf()?.id) !== follow.last) follow();       // another run answers now / 答えになる実行が替わった
  drawNow(); drawLive();
  $('experiments').replaceChildren(...defs.experiments.map(e => {
    const s = standing(e.name), b = el('button', { className: s, textContent: `${s === 'ok' ? '✓' : s === 'ng' ? '✕' : '○'} ${e.title || e.name}`, onclick: () => choose(e.name) });
    b.setAttribute('aria-pressed', String(e.name === exp.name));
    return b;
  }), ...(defs.experiments.some(e => e.name === exp.name) ? [] : [(() => { const b = el('button', { textContent: `○ ${exp.title || exp.name}` }); b.setAttribute('aria-pressed', 'true'); return b; })()]),
    el('button', { className: 'quiet', textContent: '＋ ' + t('newExp'), onclick: () => { exp = blank(); openedAs = ''; pinned = ''; drawSetup(); follow(); $('setup').showModal(); } }));
  $('openSetup').textContent = t('openSetup', state.target, t('n_' + noise));
  $('target').replaceChildren(...state.targets.map(x => el('option', { value: x, textContent: x }))); $('target').value = state.target; $('target').disabled = busy;
  $('checkSetup').disabled = $('recordTop').disabled = busy;
  const sum = k => c.files.reduce((a, f) => a + (Number(f[k]) || 0), 0);
  summary('d-code', t('code'), c.error || (c.files.length ? t('changedFiles', c.files.length, sum('added'), sum('removed')) : t('noChange')) + (c.head ? ` / ${c.head}` : ''));
  $('files').replaceChildren(...c.files.map(f => el('li', {}, el('span', { textContent: f.name }), el('span', { textContent: f.added === 'new' ? t('newFile') : `+${f.added} −${f.removed}` }))));
  drawDiff($('diff'), c.diff);
  summary('d-history', t('history'), t('times', state.history.length));
  $('history').replaceChildren(...state.history.slice().reverse().map(h => {
    const b = el('button', { onclick: () => pin(h) }, el('span', { className: h.ok ? '' : 'ng', textContent: h.real ? '●' : h.ok ? '✓' : '✕' }), el('span', { textContent: when(h.time) }),
      el('span', { textContent: h.real ? `${t('realRun')}${h.memo ? ` ${h.memo}` : ''}` : h.name + (h.fix ? ` (${t('byAi')})` : '') }), el('code', { textContent: h.code }));
    b.setAttribute('aria-current', String(run?.id === h.id));
    return el('li', {}, b);
  }));
  summary('d-log', t('log'), logLines.length ? t('lines', logLines.length) : '');
  drawVehicle(); drawAi();
}
// While a flight is recorded, an earlier result must not look like this flight
// 飛行を記録している間は、前の結果を今の飛行と見間違えないように、今の値を出す
function drawLive() {
  const rec = state.job === 'record' ? state.recording : null, was = drawLive.on;
  drawLive.on = !!rec;
  $('live').hidden = !rec;
  if (!rec) { if (was) drawRun(); return; }
  for (const x of ['empty', 'shown']) $(x).hidden = true;
  $('result').hidden = false;
  const x = [], y = [];
  (rec.trace || []).forEach(([at, h], i, all) => { if (i && at - all[i - 1][0] > 2) { x.push(null); y.push(null); } x.push(at - rec.now); y.push(h); });      // no line over a gap / 途切れた間は線を引かない
  Plotly.react('liveChart', [{ x, y, mode: 'lines', line: { color: css('--truth'), width: 2.5 }, hovertemplate: `%{y:.2f} ${t('u_m')}<extra></extra>` }], {
    datarevision: ++revision, margin: { l: 54, r: 12, t: 12, b: 40 }, paper_bgcolor: 'rgba(0,0,0,0)', plot_bgcolor: 'rgba(0,0,0,0)', font: { color: css('--ink2'), size: 12, family: getComputedStyle(document.body).fontFamily }, showlegend: false,
    xaxis: { title: { text: t('sinceNow') }, gridcolor: css('--line'), zeroline: false, range: [-60, 0] }, yaxis: { title: { text: `${t('height')} [${t('u_m')}]` }, gridcolor: css('--line'), zeroline: false, range: [Math.min(-0.05, ...y.filter(v => v != null)), Math.max(1, ...y.filter(v => v != null)) * 1.05] },
  }, { displayModeBar: false, responsive: true });
}
function summary(id, title, gist) { $(id).firstElementChild.replaceChildren(title, el('small', { textContent: gist })); }
function drawDiff(pre, text) {
  if (pre.dataset.text === text) return;      // keep the scroll position / 読んでいる位置を保つ
  pre.dataset.text = text;
  const parts = [];
  let header = false;                         // only the name is worth reading there / 見出しの行で読む価値があるのは、ファイル名だけ
  for (const line of text ? text.replace(/\n$/, '').split('\n') : []) {
    if (line.startsWith('diff --git ')) { header = true; parts.push(el('b', { textContent: line.slice(line.lastIndexOf(' b/') + 3) })); }
    if (line.startsWith('@@') || line.startsWith('Binary ')) header = false;
    if (!header) parts.push(el('span', { className: line.startsWith('@@') ? 'h' : line[0] === '+' ? 'a' : line[0] === '-' ? 'd' : '', textContent: line || ' ' }));
  }
  pre.replaceChildren(...parts);
}

// --- The real vehicle / 実機 ---
const roleOf = d => d.role || d.told;
const vehicles = () => state.devices.filter(d => roleOf(d) === 'vehicle');
const holdsCurrent = d => !!d.flashed && d.flashed.code === state.code.fingerprint && d.flashed.target === state.target && d.flashed.config === state.code.config;
const passedAll = () => defs.experiments.length > 0 && defs.experiments.every(e => standing(e.name) === 'ok');
const flash = d => post('/api/flash', { port: d.port, serial: d.serial });
function drawVehicle() {
  const all = state.devices, mine = vehicles(), busy = !!state.job, link = state.link, sameRole = all.length === mine.length && mine.length === 1;
  const inside = d => d.error === 'half' ? t('fw_half') : d.error ? t('readError') + d.error : !d.looked ? t('notLooked') : !roleOf(d) ? t('unsure') : roleOf(d) !== 'vehicle' ? '' : !d.firmware ? t('fw_none') : holdsCurrent(d) ? t('fw_same', when(d.flashed.time)) : d.flashed ? t('fw_old', when(d.flashed.time)) : d.factory ? t('fw_factory') : t('fw_other');
  summary('d-vehicle', t('vehicle'), [all.length ? (sameRole ? `USB: ${inside(mine[0])}` : t('gistUsb', all.length)) : '', state.job === 'record' && ['waiting', 'flying', 'landing', 'saving'].includes(state.recording?.state) ? t('gistLive') : link ? `Wi-Fi: ${link.ok ? `${link.voltage ?? '–'} V` : t('linkBad')}` : ''].filter(Boolean).join(' / ') || t('gistNone'));
  const mark = JSON.stringify([lang, all, busy, state.code.fingerprint, state.code.config, state.target, passedAll()]);
  if (mark !== drawVehicle.mark) {            // keep the buttons while nothing changed / 変わらない間はボタンを作り直さない
    drawVehicle.mark = mark;
    $('devices').replaceChildren(...all.map(d => {
      const known = roleOf(d), b = (label, act, main) => el('button', { className: main ? 'primary' : '', textContent: label, disabled: busy, onclick: act }), tell = role => () => post('/api/role', { port: d.port, serial: d.serial, role });
      return el('li', {}, el('div', { className: 'what' }, el('b', { textContent: t('role_' + known) }), el('span', { className: d.error ? 'ng' : '', textContent: known && inside(d) ? `${lang === 'ja' ? '：' : ': '}${inside(d)}` : '' }),
        el('small', { textContent: [!known ? inside(d) : '', d.firmware ? t('built', d.firmware.project, d.firmware.built) : '', d.port, d.serial].filter(Boolean).join(' / ') })),
      ...(known === 'vehicle' ? [b(t(passedAll() ? 'flash' : 'flashUnchecked'), () => flash(d))] : !known && d.looked ? [b(t('isVehicle'), tell('vehicle')), b(t('isController'), tell('controller'))] : []));
    }));
  }
  $('usbNote').textContent = !all.length ? t('noDevice') : all.some(d => d.looked && !roleOf(d)) ? t('tellHint') : ''; $('usbNote').hidden = !$('usbNote').textContent;
  $('look').hidden = !all.length; $('look').disabled = $('listen').disabled = busy;
  $('linkResult').hidden = !link;
  if (link) $('linkResult').replaceChildren(el('b', { className: link.ok ? '' : 'ng', textContent: (link.ok ? '✓ ' : '✕ ') + t(link.ok ? 'linkOk' : 'linkBad') }), el('p', { textContent: link.ok ? t('linkFacts', link.voltage ?? '–', link.rate, link.lost, link.lost + link.sent) : t('why_' + link.why) }),
    ...(link.ok && link.voltage && link.voltage < 3.4 ? [el('p', { className: 'ng', textContent: t('lowBattery') })] : []), el('small', { className: 'hint', textContent: [t('at', when(link.time)), link.address, link.detail].filter(Boolean).join(' / ') }));
}

// --- The AI / AI ---
function words(text) {      // `code` and **bold** are common in answers; everything else stays as it is / 返事によくある 2 つの書き方だけを形にする
  return text.split(/(`[^`\n]+`|\*\*[^*\n]+\*\*)/).map(p => /^`.+`$/.test(p) ? el('code', { textContent: p.slice(1, -1) }) : /^\*\*.+\*\*$/.test(p) ? el('b', { textContent: p.slice(2, -2) }) : p);
}
let drawnTalk = '';
function drawAi() {
  const chat = state.chat, agent = agentNow(), busy = !!state.job;
  $('agent').replaceChildren(...state.agents.map(a => el('option', { value: a.id, textContent: a.label }))); $('agent').value = agent?.id || '';
  $('agent').hidden = !agent; $('agent').disabled = busy; $('ask').hidden = !agent;
  $('aiNote').textContent = !agent ? t('aiNone') : agent.signed_out ? t('aiSignedOut', agent.label) : t(agent.files_only ? 'aiFilesOnly' : 'aiOther', agent.label);
  $('aiNote').hidden = !!chat.events.length && !agent?.signed_out;
  $('agent').title = agent ? t(agent.files_only ? 'aiFilesOnly' : 'aiOther', agent.label) : '';
  $('aiNote').className = agent?.signed_out ? 'ng' : 'hint';
  $('ai').classList.toggle('idle', !chat.events.length);
  $('send').disabled = busy; $('newChat').hidden = busy || !!chat.diff || !chat.events.length;
  const mark = lang + JSON.stringify(chat.events);
  if (mark !== drawnTalk) {
    drawnTalk = mark;
    const box = $('talk'), atEnd = box.scrollHeight - box.scrollTop - box.clientHeight < 60, opened = new Set([...box.querySelectorAll('details[open]')].map(d => d.dataset.n)), parts = [];
    for (let i = 0; i < chat.events.length; i++) {
      const e = chat.events[i];
      if (e.kind === 'you') parts.push(el('div', { className: 'you', textContent: e.text }));
      else if (e.kind === 'ai') parts.push(el('div', { className: 'ai' }, ...words(e.text)));
      else if (e.kind === 'act') {
        const from = i, acts = [e];
        while (chat.events[i + 1]?.kind === 'act') acts.push(chat.events[++i]);
        const line = a => `${a.name === 'refused' ? t('refused') : a.name} ${a.text}`, d = el('details', { open: opened.has(String(from)) }, el('summary', { textContent: `${t('acts', acts.length)}: ${line(acts.at(-1))}` }), ...acts.map(a => el('div', { textContent: line(a) })));
        d.dataset.n = from;
        parts.push(d);
      } else {
        const bad = ['outside', 'error', 'signed_out'].includes(e.kind) || (e.kind === 'verdict' && !e.ok);
        const name = e.kind === 'verdict' ? (e.ok ? 'ev_ok' : e.failed_at === 'judge' ? 'ev_ng' : 'ev_ng_' + e.failed_at) : 'ev_' + e.kind;
        parts.push(el('div', { className: 'event' + (bad ? ' ng' : ''), textContent: t(name) + e.text }));
      }
    }
    box.replaceChildren(...parts);
    if (atEnd) box.scrollTop = box.scrollHeight;
  }
  $('change').hidden = busy || !chat.diff;
  if (chat.diff) {
    const old = stale(chat);
    $('changeTitle').textContent = t(old ? 'change_' : 'change_' + chat.verdict);
    $('changeTitle').className = old || chat.verdict === 'ready' ? '' : 'ng';
    const lines = chat.diff.split('\n'), count = re => lines.filter(l => re.test(l)).length;
    $('changeFiles').textContent = t('changedFiles', count(/^diff --git /), count(/^\+(?!\+\+ )/), count(/^-(?!-- )/));
    drawDiff($('changeDiff'), chat.diff);
    $('adopt').hidden = old || !['ready', 'failed'].includes(chat.verdict); $('recheck').hidden = !old;
    $('adopt').textContent = t(chat.verdict === 'ready' ? 'adopt' : 'adoptFailed');
  }
}

// --- One run / 1 回の実行 ---
async function load(id) { try { return { id, ...(await get('/api/run?id=' + encodeURIComponent(id))) }; } catch { return null; } }     // null: its record was deleted / 記録が消された
async function pin(h) {
  if (h.name !== exp.name && defs.experiments.some(e => e.name === h.name)) { exp = copy(defs.experiments.find(e => e.name === h.name)); openedAs = h.name; drawSetup(); }
  pinned = h.id === latestOf()?.id ? '' : h.id;
  await follow(h.id);
  scrollTo({ top: 0, behavior: 'smooth' });
}
let following = 0;
async function follow(id = pinned || latestOf()?.id) {     // show the run that belongs to the chosen experiment / 選んだ実験の実行を出す
  follow.last = id;
  const mine = ++following, got = id ? await load(id) : null;
  const before = got && state.history.slice(0, state.history.findIndex(h => h.id === id)).findLast(h => h.key === got.key && !['build', 'fly'].includes(h.failed_at) && (!h.fix || h.adopted));     // a change that was not adopted is no yardstick / 採用しなかった変更とは比べない
  const compared = before ? await load(before.id) : null;
  if (mine !== following) return;             // another run was chosen meanwhile / その間に別の実行が選ばれた
  run = got; other = compared;
  const c = run?.checks.find(x => !x.ok && x.signal);
  if (c) signal = c.signal;                   // open on what went wrong / 悪かったところを最初に見せる
  drawRun(); draw();
}
function drawRun() {
  if (drawLive.on) return;
  const shown = !!run?.curves.height;
  $('empty').hidden = !!run; $('shown').hidden = !shown; $('result').hidden = !!run && !shown;
  if (!shown) return;
  $('signals').replaceChildren(...Object.keys(run.curves).map(k => { const b = el('button', { textContent: t(k), onclick: () => { signal = k; drawRun(); } }); b.setAttribute('aria-pressed', String(k === signal)); return b; }));
  const options = state.history.filter(h => h.id !== run.id && (h.real || h.name === (run.real ? exp.name : run.experiment.name)) && !['build', 'fly'].includes(h.failed_at)).reverse();
  $('compare').replaceChildren(el('option', { value: '', textContent: t('none') }), ...options.map(h => el('option', { value: h.id, textContent: h.real ? `${t('realRun')} ${when(h.time)} ${h.memo}` : `${h.ok ? '✓' : '✕'} ${when(h.time)}${h.fix ? ` (${t('byAi')})` : ''}${run.real ? ' SILS' : ''}` })));
  $('compare').value = other?.id || '';
  $('realTools').hidden = !run.real;
  if (run.real && document.activeElement !== $('memo')) $('memo').value = run.memo;
  $('memo').placeholder = t('memo');
  $('runInfo').textContent = run.real ? [when(run.time), t('realRun'), t('estimateOnly'), run.log, run.code && t('flashedCode', run.code)].filter(Boolean).join(' / ') : `${when(run.time)}${run.fix ? ` (${t('byAi')})` : ''} / ${run.target} / ${t('noise')}: ${t('n_' + run.noise)} / ${run.code}`;
  drawChecks(); drawChart();
}
function bar(c) {       // where the value is, against the passing range / 値が合格の範囲のどこにあるか
  const span = (c.max - c.min) || 1, low = c.min === 0 ? 0 : c.min - span, high = c.max + span, x = v => Math.min(Math.max((v - low) / (high - low), 0.01), 0.99) * 150;
  const parts = [svg('rect', { class: 'bar', x: 0, y: 5, width: 150, height: 4, rx: 2 }), svg('rect', { class: 'good', x: x(c.min), y: 3, width: x(c.max) - x(c.min), height: 8, rx: 2 })];
  if (c.value != null) parts.push(svg('rect', { class: 'mark', x: x(c.value) - 1.5, y: 0, width: 3, height: 14 }));
  return svg('svg', { width: 150, height: 14, 'aria-hidden': 'true' }, ...parts);
}
function drawChecks() {
  const same = other && other.key === run.key ? other.checks : null, rows = run.checks.map((c, i) => ({ ...c, old: same?.[i] }));
  const basics = rows.filter(c => c.key !== 'criterion' && !c.key.startsWith('f_') && c.ok), listed = rows.filter(c => !basics.includes(c)).sort((a, b) => a.ok - b.ok);      // failures first / 不合格を先に
  $('checks').replaceChildren(...listed.map(c => {
    const own = c.key === 'criterion', label = `${c.ok ? (c.key.startsWith('f_') ? '' : '✓ ') : '✕ '}${nameOf(c)}`;
    const row = el('tr', { className: c.ok ? '' : 'ng' }, el('td', {}, own ? el('button', { textContent: label, title: t(c.signal) }) : label),
      el('td', { className: 'n', textContent: c.value == null && !own ? '' : fixed(c.value, c.unit) }), el('td', {}, own ? bar(c) : ''), el('td', { className: 'n range', textContent: own ? rangeOf(c) : '' }),
      el('td', { className: 'n old', textContent: c.old?.value != null ? `${t('before')} ${fixed(c.old.value, c.old.unit)}` : '' }));
    if (own) { row.dataset.signal = c.signal; row.onclick = () => { signal = c.signal; drawRun(); }; }
    return row;
  }), ...(basics.length ? [el('tr', {}, el('td', { colSpan: 5, textContent: `✓ ${basics.length === 3 ? t('basics') : basics.map(nameOf).join(lang === 'ja' ? '、' : ', ')}` }))] : []));
}
// Runs are laid over each other at the takeoff when one of them is of the real vehicle
// 実機の記録と重ねるときは、離陸の瞬間をそろえる
function liftoff(r) { if (r.in_air_at_start || (r.real && !r.flew)) return r.curves.height?.used.t[0] ?? 0; const c = r.curves.height?.used, i = c ? c.v.findIndex(v => v > 0.1) : -1; return i < 0 ? r.starts?.[0] ?? 0 : c.t[i]; }
function drawChart() {
  const unit = defs.signals[signal], curve = run.curves[signal], unitText = t('u_' + unit);
  const zero = run.real ? liftoff(run) : 0, move = other && (run.real || other.real) ? liftoff(run) - liftoff(other) : 0;
  const line = (c, name, color, extra = {}, by = 0) => ({ x: by ? c.t.map(x => x + by) : c.t, y: c.v, name, mode: 'lines', line: { color, width: 2, ...extra }, hovertemplate: `%{y:.3f} ${unitText}` });
  const data = [];
  if (other?.curves[signal]?.used) data.push(line(other.curves[signal].used, `${t('other')} (${other.real ? t('realRun') : t(other.ok ? 'pass' : 'fail')})`, css('--other'), {}, move - zero));
  if (run.source === 'truth' && curve.estimate) data.push(line(curve.estimate, t('estimate'), css('--estimate'), { dash: 'dot' }));
  data.push(line(curve.used, t(run.source === 'truth' ? 'truth' : 'estimate'), css('--truth'), { width: 2.5 }, -zero));
  const shapes = [], marks = [], starts = run.starts, last = curve.used.t.at(-1);
  run.experiment.steps.forEach((s, i) => {
    const text = `${t(s[0])}${s[1] ? ` ${s[1]}${lang === 'ja' ? '' : ' '}${t('u_' + defs.verbs[s[0]][0])}` : ''}`, room = ((starts[i + 1] ?? last) - starts[i]) / last * $('chart').clientWidth * .9;
    shapes.push({ type: 'line', x0: starts[i], x1: starts[i], y0: 0, y1: 1, yref: 'paper', line: { color: css('--line'), width: 1 } });
    if (room > 16) marks.push({ x: starts[i], y: 1, yref: 'paper', xanchor: 'left', yanchor: 'bottom', showarrow: false, font: { size: 12, color: css('--ink2') }, text: room > text.length * (lang === 'ja' ? 11 : 6.5) ? text : room > t(s[0]).length * (lang === 'ja' ? 12 : 6.5) ? t(s[0]) : `${i + 1}` });
  });
  run.experiment.criteria.forEach((c, i) => {
    const ok = run.checks.filter(x => x.key === 'criterion')[i]?.ok;
    if (c.signal === signal) shapes.push({ type: 'rect', layer: 'below', x0: starts[c.step - 1] + c.from, x1: starts[c.step - 1] + c.to, y0: c.min, y1: c.max, fillcolor: css(ok ? '--band' : '--ng'), opacity: ok ? .2 : .16, line: { width: 0 } });
  });
  Plotly.react('chart', data, {
    datarevision: ++revision,       // without it Plotly keeps no range when only the labels change / これがないと、文字だけ変えたときに範囲が失われる
    margin: { l: 54, r: 12, t: 46, b: 40 }, paper_bgcolor: 'rgba(0,0,0,0)', plot_bgcolor: 'rgba(0,0,0,0)', font: { color: css('--ink2'), size: 12, family: getComputedStyle(document.body).fontFamily },
    hovermode: 'x unified', hoverlabel: { bgcolor: css('--panel'), font: { color: css('--ink') } }, showlegend: data.length > 1, legend: { orientation: 'h', y: 1.08, x: 1, xanchor: 'right', yanchor: 'bottom' },
    xaxis: { title: { text: run.real ? t(run.flew && !run.in_air_at_start ? 'sinceLiftoff' : 'sinceStart') : `${t('time')}　${t('band')}` }, gridcolor: css('--line'), zeroline: false, range: run.real ? [Math.max(curve.used.t[0] - zero, run.flew && !run.in_air_at_start ? -3 : 0), last - zero] : [Math.max(0, starts[0] - 2), last] }, yaxis: { title: { text: `${t(signal)} [${unitText}]` }, gridcolor: css('--line'), zeroline: false }, shapes, annotations: marks,
  }, { displayModeBar: false, responsive: true });
}

// --- Setup of the experiment / 実験の設定 ---
const blank = () => ({ name: 'my_experiment', title: t('newExp'), steps: [['takeoff'], ['hold', 5], ['land']], criteria: [{ label: t('height'), signal: 'height', stat: 'mean', step: 2, from: 2, to: 5, min: 0.4, max: 0.6 }] });
function number(value, [min, max], onchange) { return el('input', { type: 'number', value, min, max, step: 'any', onchange: e => { onchange(Number(e.target.value)); draw(); } }); }
function select(options, value, onchange, label = t) {
  const s = el('select', { onchange: e => { onchange(e.target.value); draw(); } }, ...options.map(o => el('option', { value: o, textContent: label(o) })));
  s.value = value;
  return s;
}
const removeButton = onclick => el('button', { className: 'x', textContent: '×', title: t('remove'), ariaLabel: t('remove'), onclick });
function drawSetup() {
  if (!exp) return;
  $('expTitle').value = exp.title; $('expName').value = exp.name; $('noise').value = noise;
  $('steps').replaceChildren(...exp.steps.map((s, i) => {
    const spec = defs.verbs[s[0]];
    const row = el('div', { className: 'row' }, select(Object.keys(defs.verbs), s[0], v => { exp.steps[i] = defs.verbs[v] ? [v, defs.verbs[v][3]] : [v]; drawSetup(); }));
    if (spec) row.append(number(s[1], [spec[1], spec[2]], v => { s[1] = v; }), t('u_' + spec[0]));
    row.append(removeButton(() => {          // keep the criteria pointing at the same steps / 条件が指す手順をずらさない
      exp.steps.splice(i, 1);
      for (const c of exp.criteria) if (c.step > i + 1 || c.step > exp.steps.length) c.step = Math.max(1, c.step - 1);
      drawSetup(); draw();
    }));
    return el('li', {}, row);
  }));
  $('criteria').replaceChildren(...exp.criteria.map((c, i) => el('div', { className: 'criterion' },
    el('div', { className: 'row' }, el('input', { className: 'name', value: c.label, maxLength: 60, ariaLabel: t('cond'), onchange: e => { c.label = e.target.value; draw(); } }),
      removeButton(() => { exp.criteria.splice(i, 1); drawSetup(); draw(); })),
    el('div', { className: 'row' }, t('stepNo'), select(exp.steps.map((_, k) => String(k + 1)), String(c.step), v => { c.step = Number(v); }, v => `${v} ${t(exp.steps[v - 1][0])}`),
      number(c.from, [0, 120], v => { c.from = v; }), t('to'), number(c.to, [0, 120], v => { c.to = v; }), t('sec'),
      select(Object.keys(defs.signals), c.signal, v => { c.signal = v; drawSetup(); }), select(defs.stats, c.stat, v => { c.stat = v; })),
    el('div', { className: 'row' }, t('range'), number(c.min, [-1000, 1000], v => { c.min = v; }), t('to'), number(c.max, [-1000, 1000], v => { c.max = v; }), t('u_' + defs.signals[c.signal])))));
}
async function loadExperiments(name) {
  defs = await get('/api/experiments');
  const found = defs.experiments.find(e => e.name === name) || defs.experiments[0];
  openedAs = found?.name || '';
  exp = found ? copy(found) : blank();
  drawSetup();
}

// --- Frame / 枠 ---
function setLanguage(l) {
  lang = l; localStorage.setItem('sf-lang', l); document.documentElement.lang = l; $('lang').value = l; document.title = t('title');
  document.querySelectorAll('[data-t]').forEach(e => { e.textContent = t(e.dataset.t); });
  document.querySelectorAll('[data-tl]').forEach(e => { e.ariaLabel = t(e.dataset.tl); });
  $('askText').placeholder = t('placeholder');
  $('noise').replaceChildren(...['off', 'n0', 'n1', 'n2'].map(n => el('option', { value: n, textContent: t('n_' + n) })));
  if (state?.message) show(state.message[lang]);
  if (defs) { drawSetup(); draw(); drawRun(); }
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
  if (next.message && JSON.stringify(before?.message) !== JSON.stringify(next.message)) show(next.message[lang]);
  const last = next.history.at(-1);
  if (before && last && last.id !== before.history.at(-1)?.id) { pinned = last.real ? last.id : ''; if (last.real) follow(last.id); }      // a new result is what the user waits for / 新しい結果を待っていたはず
  draw();
}

$('lang').onchange = e => setLanguage(e.target.value);
$('openSetup').onclick = () => $('setup').showModal();
$('closeSetup').onclick = () => $('setup').close();
$('checkSetup').onclick = async () => { if (await check()) $('setup').close(); };
$('expTitle').onchange = e => { exp.title = e.target.value; draw(); };
$('expName').onchange = e => { exp.name = e.target.value.trim(); draw(); };
$('noise').onchange = e => { noise = e.target.value; draw(); };
$('target').onchange = async e => { await post('/api/target', { target: e.target.value }); };
$('addStep').onclick = () => { exp.steps.splice(Math.max(0, exp.steps.length - 1), 0, ['hold', 5]); drawSetup(); draw(); };
$('addCriterion').onclick = () => { exp.criteria.push({ label: t('height'), signal: 'height', stat: 'mean', step: Math.min(2, exp.steps.length), from: 0, to: 3, min: 0.4, max: 0.6 }); drawSetup(); draw(); };
$('save').onclick = async () => { const name = exp.name; if (await post('/api/save', { experiment: exp, opened_as: openedAs })) { await loadExperiments(name); localStorage.setItem('sf-exp', name); draw(); $('save').textContent = t('saved'); setTimeout(() => { $('save').textContent = t('save'); }, 2000); } };
$('edit').onclick = () => post('/api/edit');
$('agent').onchange = e => { agentId = e.target.value; localStorage.setItem('sf-agent', agentId); draw(); };
$('newChat').onclick = () => post('/api/newchat');
$('ask').onsubmit = async e => { e.preventDefault(); const text = $('askText').value; if (text.trim() && await ask(text)) { $('askText').value = ''; $('talk').scrollTop = $('talk').scrollHeight; } };
$('askText').onkeydown = e => { if (e.key === 'Enter' && (e.ctrlKey || e.metaKey) && !e.isComposing && !$('send').disabled) $('ask').requestSubmit(); };
$('recordTop').onclick = openRecorder;
$('closeRecorder').onclick = () => $('recorder').close();
$('recordFlights').onclick = () => record(0);
$('recordNow').onclick = () => record(Number($('seconds').value));
$('memo').onchange = async e => { const id = run.id, memo = e.target.value; if (await post('/api/memo', { id, memo }) && run?.id === id) { run.memo = memo; draw(); } };
$('folder').onclick = () => post('/api/folder', { id: run.id });
$('look').onclick = () => post('/api/look');
$('link').onsubmit = e => { e.preventDefault(); localStorage.setItem('sf-address', $('address').value.trim()); post('/api/link', { address: $('address').value }); };
$('address').value = localStorage.getItem('sf-address') || '';
$('adopt').onclick = () => post('/api/adopt');
$('recheck').onclick = recheck;
$('discard').onclick = () => post('/api/discard');
$('compare').onchange = async e => { other = e.target.value ? await load(e.target.value) : null; drawRun(); };
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => run && drawRun());

logLines.total = 0;
setLanguage(lang);
loadExperiments(localStorage.getItem('sf-exp')).then(() => {
  const events = new EventSource('/api/events');
  events.onmessage = e => receive(JSON.parse(e.data));
  events.onopen = () => { if ($('message').textContent === t('offline')) show(''); };
  events.onerror = () => show(t('offline'));
});
