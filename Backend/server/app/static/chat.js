'use strict';
const input = $('input'), logView = $('log'), form = document.querySelector('form');
const labels = {
  interpreting:'指示を解釈中', resolved:'指示を確認', sent:'指令を送信しました', accepted:'指令を受信',
  planning:'動作を計画中', moving:'移動中', grasping:'箱をつかんでいます', lifting:'持ち上げています',
  arranging:'整列中', needs_route:'通り道の確認', verifying:'配置を確認中', placing:'配置中', succeeded:'完了', failed:'実行失敗', rejected:'指令を送信できませんでした',
  no_executor:'実行ノードが接続されていません', needs_input:'追加の指示を入力してください',
  unknown:'状態不明', aborted:'実行中断', canceled:'キャンセル', ignored:'この操作には対応していません', error:'解釈エラー'
};
const terminal = new Set(['unknown','needs_route','succeeded','failed','aborted','canceled','rejected','no_executor','needs_input','ignored','error']);
let socket, ready = false, active = null, boxes = [], targets = [], keyword = false, previous = '';
function add(parent, tag, text, cls = '') {
  const el = document.createElement(tag);
  el.className = cls;
  el.textContent = text;
  parent.append(el);
  return el;
}
let executors = 0;
function updateControls() {
  const locked = !ready || !!active || !executors;
  $('pick').disabled = locked || !$('box').value;
  $('pick').textContent = $('place').value ? '取って置く' : '取る';
  $('release').disabled = locked;
  $('executor').textContent = !ready ? '未接続' : !executors ? '実行ノード未接続' :
    ros ? 'ボタンで直接送信' : 'モック操作';
  $('executor').className = !ready || !executors ? 'warn' : 'muted';
}
function update() {
  updateControls();
  $('send').disabled = !ready || !!active || !input.value.trim();
  input.style.height = 'auto';
  input.style.height = input.scrollHeight + 'px';
}
function scrollEnd() { logView.scrollTop = logView.scrollHeight; }
function choice(parent, label, value, replace = false) {
  const btn = add(parent, 'button', label);
  btn.onclick = () => {
    if (replace) input.value = value;
    else input.setRangeText(' ' + value + ' ', input.selectionStart, input.selectionEnd, 'end');
    input.focus();
    update();
  };
  return btn;
}
let ros = false, sceneReceived = false, lastScene = 0, cameraMissing = false;
function diagnostics() {
  const stale = sceneReceived && Date.now() - lastScene > 5000;
  const problem = ros && (!sceneReceived || stale || !boxes.length);
  $('diagnostics').hidden = !ready || !(keyword || problem);
  $('llmHelp').hidden = !keyword;
  $('sceneHelp').hidden = !problem;
  if (problem) {
    $('sceneReason').textContent = cameraMissing ? 'カメラ画像が届いていません。接続と画像配信を確認してください。'
      : !sceneReceived ? '箱の位置データがまだ届いていません。'
      : stale ? '箱の位置データの更新が止まりました。' : '認識中の箱は0個です。';
  }
}
const video = $('video');
function stopCamera(message) {
  video.removeAttribute('src');
  video.hidden = true;
  $('waiting').hidden = false;
  $('waiting').textContent = message;
  setPill($('feedState'), '未接続', '');
}
video.onload = () => {
  if (!video.hasAttribute('src')) return;
  video.hidden = false;
  $('waiting').hidden = true;
  setPill($('feedState'), '配信中', 'ok');
};
video.onerror = () => stopCamera('映像に再接続しています');
let checkingCamera = false;
async function checkCamera() {
  diagnostics();
  if (!ready || checkingCamera) return;
  if (!ros) return stopCamera('モック環境では映像を表示できません');
  checkingCamera = true;
  try {
    const response = await fetch('/api/real/state', {cache:'no-store', signal:AbortSignal.timeout(3000)});
    const data = await response.json();
    if (!ready || !ros) return;
    cameraMissing = data.camera?.status?.image?.alive === false;
    if (!data.camera?.views?.debug?.alive) {
      stopCamera('カメラからの映像を待っています');
    } else if (!video.hasAttribute('src')) {
      video.src = '/api/real/stream.mjpg?view=debug&t=' + Date.now();
    }
  } catch {
    stopCamera('カメラの接続を確認しています');
  } finally {
    checkingCamera = false;
    diagnostics();
  }
}
function recordScene(scene) {
  boxes = scene.objects;
  $('count').textContent = '認識した箱 ' + boxes.length + ' 個';
  sceneReceived = scene.stamp != null || boxes.length > 0;
  lastScene = Date.now();
  if (boxes.length) cameraMissing = false;
  diagnostics();
}
setInterval(checkCamera, 2500);
function suggestions() {
  const key = JSON.stringify([keyword, ...[boxes,targets].map(list => list.map(o => [o.id,o.label]))]);
  if (key === previous) return;
  previous = key;
  for (const [select, list] of [[$('box'), boxes], [$('place'), targets]]) {
    const selected = select.value;
    select.length = 1;
    for (const o of list) select.add(new Option(o.label ? o.label + ' (' + o.id + ')' : o.id, o.id));
    select.value = list.some(o => String(o.id) === selected) ? selected : '';
    // 置き場所が消えたら「取るだけ」に切り替えたまま送信させない。
    if (selected && !select.value) $('box').value = '';
  }
  updateControls();
  $('items').replaceChildren();
  $('examples').replaceChildren();
  for (const list of [boxes,targets]) {
    for (const obj of list) {
      const btn = choice($('items'), obj.label || obj.id, String(obj.id));
      btn.title = String(obj.id);
      if (list === boxes) {
        const dot = document.createElement('span');
        dot.className = 'swatch';
        dot.style.background = colorOf(obj.id);
        btn.prepend(dot);
      }
    }
  }
  const name = o => keyword ? o.id : o.label || o.id;
  if (boxes.length) {
    if (boxes.length >= 2) choice($('examples'), '箱を全部横一列に並べて', '箱を全部横一列に並べて', true);
    const pick = name(boxes[0]) + 'を取って';
    choice($('examples'), pick, pick, true);
    if (targets.length) {
      const move = name(boxes[1] || boxes[0]) + 'を' + name(targets[0]) + 'に置いて';
      choice($('examples'), move, move, true);
    }
  } else add($('examples'), 'span', '認識された箱はありません', 'muted');
}
function receive(m) {
  if (m.type === 'hello' || m.type === 'info') {
    executors = m.pick_executors;
    ready = true;
    keyword = m.interpreter.startsWith('keyword');
    const mock = m.bridge === 'mock';
    ros = !mock;
    if (m.type === 'hello') $('llmReason').textContent = m.interpreter_reason || '';
    setPill($('connection'), mock ? 'モック接続' : 'ROS 接続', mock ? 'ok' : 'warn');
    $('mode').textContent = keyword ? '簡易モード（LLM 未接続）' : m.interpreter;
    $('hint').textContent = (mock ? '' : '送信するとロボットが動く場合があります。') +
      'Enter で送信 ・ Shift + Enter で改行';
    $('hint').className = mock ? 'muted' : 'warn';
    if (m.type === 'hello') { recordScene(m.scene); targets = m.place_targets; checkCamera(); }
    suggestions();
    update();
  } else if (m.type === 'scene' || m.type === 'place_targets') {
    if (m.type === 'scene') recordScene(m);
    else targets = m.targets;
    suggestions();
  } else if (active?.direct && m.type === 'pick_status') {
    if (!active.id) active.pending.set(m.request_id, m);
    else if (active.id === m.request_id) showStatus(m);
  } else if (active && !active.direct && m.type === 'utterance_ack') {
    active.id = m.request_id;
  } else if (active && !active.direct && m.type === 'task_event' && active.id === m.request_id) {
    showStatus(m);
  }
}
function showStatus(m) {
  const {reply, status, chips} = active;
  if (m.reply) reply.textContent = m.reply;
  if (m.state === 'needs_input') {
    for (const id of [...m.candidate_object_ids, ...m.candidate_place_ids]) choice(chips, id, id);
  }
  const conversation = m.state === 'ignored' && m.reason === 'non_command' && m.reply?.trim();
  status.hidden = !!conversation;
  status.textContent = conversation ? '' : labels[m.state] || m.state;
  if (m.action && m.action !== 'none' && m.action !== 'clarify') {
    add(chips, 'small', [m.action, m.object_id, m.place_id || m.reference_id].filter(Boolean).join(' · '));
  }
  if ((active.direct || ['needs_route','failed','aborted','canceled','rejected'].includes(m.state)) && m.message) status.textContent += ' · ' + m.message;
  if (m.state === 'arranging') status.textContent += ' ' + m.step + '/' + m.total + ' · ' + m.object_id + (m.retry ? '（再配置）' : '');
  if (terminal.has(m.state)) {
    status.className = 'status ' + (m.state === 'succeeded' ? 'ok' :
      ['needs_input','ignored'].includes(m.state) ? 'warn' : 'err');
    if (!m.reply && !reply.textContent) reply.hidden = true;
    active = null;
    update();
  }
  scrollEnd();
}
function connect() {
  socket = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws?run=' + $('runtime').dataset.run);
  socket.onmessage = e => receive(JSON.parse(e.data));
  socket.onclose = () => {
    ready = false;
    stopCamera('サーバーに再接続しています');
    $('count').textContent = '';
    diagnostics();
    setPill($('connection'), '再接続中', 'warn');
    if (active) {
      active.status.textContent = '通信が切れました。実行状況を確認してください。自動再送はしません。';
      active.status.className = 'status err';
      active = null;
    }
    if ($('intro').hidden) {
      add(logView, 'p', '接続が切れたため、次の指示には会話の文脈が引き継がれません。', 'warn');
      scrollEnd();
    }
    update();
    setTimeout(connect, 2000);
  };
}
input.oninput = update;
input.onkeydown = e => {
  if (e.key === 'Enter' && !e.shiftKey && !e.isComposing && e.keyCode !== 229) {
    e.preventDefault();
    form.requestSubmit();
  }
};
function startTurn(text) {
  $('intro').hidden = true;
  const row = add(logView, 'article', '');
  add(row, 'div', text, 'bubble me');
  add(row, 'small', 'xArm7');
  active = {reply:add(row,'div','','bubble'), chips:add(row,'div','','chips'),
            status:add(row,'div','送信中','status muted')};
  update();
  scrollEnd();
  return active;
}
async function direct(action) {
  if ($(action).disabled || socket.readyState !== WebSocket.OPEN) return;
  const box = $('box'), place = $('place');
  const pick = action === 'pick';
  const text = pick ? box.selectedOptions[0].text + (place.value ?
    ' → ' + place.selectedOptions[0].text : ' を取る') : 'その場で離す';
  const turn = startTurn('直接操作 · ' + text);
  turn.direct = true;
  turn.pending = new Map();
  try {
    // HTTP の応答で自分の指令 ID を特定。先に届いた WebSocket の進捗も反映する。
    const response = await fetch('/api/' + action, {
      method:'POST', headers:{'Content-Type':'application/json', 'X-Mangar-Run':$('runtime').dataset.run},
      body:pick ? JSON.stringify({object_id:box.value, place_id:place.value || null}) : undefined,
      signal:AbortSignal.timeout(10000)
    });
    const result = await response.json();
    if (active !== turn) return;
    if (!response.ok) return showStatus({state:'rejected', message:result.detail});
    turn.id = result.request_id;
    showStatus(turn.pending.get(turn.id) || result);
  } catch {
    if (active === turn) showStatus({state:'unknown', message:'送信結果が不明です。実機の状態を確認してください。'});
  }
}
$('box').onchange = $('place').onchange = updateControls;
$('pick').onclick = () => direct('pick');
$('release').onclick = () => direct('release');
setInterval(() => {
  if (ready && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify({type:'get_info'}));
}, 3000);
form.onsubmit = e => {
  e.preventDefault();
  if ($('send').disabled || socket.readyState !== WebSocket.OPEN) return;
  const text = input.value.trim();
  startTurn(text);
  socket.send(JSON.stringify({type:'utterance', text, ack:true, view:ros ? 'camera' : 'top'}));
  input.value = '';
  update();
  input.focus();
  scrollEnd();
};
connect();
