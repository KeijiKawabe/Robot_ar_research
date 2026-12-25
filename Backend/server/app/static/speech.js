'use strict';
const el = id => document.getElementById(id);
const button = el('record'), player = el('playback');
const standalone = location.port === '8001';
if (standalone) document.querySelector('nav').remove();
const api = standalone ? location.origin : 'http://127.0.0.1:8001';
const rate = 16000;
let recorder, timer, context, stream;

function message(text, error = false) {
  el('message').textContent = text;
  el('message').className = error ? 'err' : 'muted';
}

async function check() {
  button.disabled = true;
  const supported = ['localhost', '127.0.0.1'].includes(location.hostname) &&
                    navigator.mediaDevices?.getUserMedia && window.MediaRecorder;
  if (!supported) {
    el('status').textContent = 'マイク利用不可';
    message('PC の Chrome または Edge で http://localhost:8000/static/speech.html を開いてください。', true);
    return;
  }
  try {
    const response = await fetch(api + '/health', {signal: AbortSignal.timeout(3000)});
    if (!response.ok || !(await response.json()).ready) throw Error();
    el('status').className = 'pill ok';
    el('status').textContent = '音声認識に接続済み';
    button.textContent = '録音開始';
    button.onclick = start;
    message('録音停止を押すと文字起こしします。15秒で自動停止します。');
  } catch {
    el('status').className = 'pill warn';
    el('status').textContent = '未接続';
    message('起動中なら少し待って再接続してください。未起動の場合は WSL で bash Backend/server/speech.sh を実行してください。', true);
    button.textContent = '再接続';
    button.onclick = check;
  }
  button.disabled = false;
}

function release() {
  clearInterval(timer);
  stream?.getTracks().forEach(track => track.stop());
  context?.close();
  stream = context = recorder = null;
  el('level').value = 0;
  button.classList.remove('active');
}

function reset() {
  button.disabled = false;
  button.textContent = '録音開始';
  button.onclick = start;
}

async function start() {
  button.disabled = true;
  message('ブラウザのマイク利用を許可してください。');
  try {
    context = new AudioContext();
    await context.resume();
    stream = await navigator.mediaDevices.getUserMedia({audio:true});
    const meter = context.createAnalyser();
    context.createMediaStreamSource(stream).connect(meter);
    const data = new Float32Array(meter.fftSize);
    const chunks = [];
    recorder = new MediaRecorder(stream);
    recorder.ondataavailable = e => chunks.push(e.data);
    recorder.onstop = () => finish(new Blob(chunks, {type:recorder.mimeType}));
    recorder.start();
    const begin = performance.now();
    button.classList.add('active');
    button.textContent = '録音停止';
    button.onclick = () => {
      button.disabled = true;
      clearInterval(timer);
      if (recorder.state === 'recording') recorder.stop();
    };
    button.disabled = false;
    message('録音中です。マイクに向かって話してください。');
    timer = setInterval(() => {
      const seconds = (performance.now() - begin) / 1000;
      el('time').textContent = Math.min(15, seconds).toFixed(1) + ' / 15 s';
      meter.getFloatTimeDomainData(data);
      el('level').value = Math.sqrt(data.reduce((s,x) => s+x*x, 0) / data.length) * 6;
      if (seconds >= 15) button.click();
    }, 50);
  } catch {
    release();
    message('録音できません。マイクの接続とブラウザの権限を確認してください。', true);
    reset();
  }
}

async function finish(blob) {
  release();
  button.disabled = true;
  button.textContent = '認識中…';
  message('音声を処理しています。');
  if (player.src) URL.revokeObjectURL(player.src);
  player.src = URL.createObjectURL(blob);
  player.hidden = false;
  el('metrics').textContent = '';
  el('text').textContent = '—';
  try {
    // ブラウザの録音形式から Quest と同じ 16 kHz / mono / PCM16 LE に変換する。
    const decoder = new OfflineAudioContext(1, 1, rate);
    const buffer = await decoder.decodeAudioData(await blob.arrayBuffer());
    const count = Math.min(buffer.length, 15 * rate);
    if (count < rate / 5) throw Error();
    const pcm = new DataView(new ArrayBuffer(count * 2));
    const channels = Array.from({length:buffer.numberOfChannels}, (_,i) => buffer.getChannelData(i));
    for (let i = 0; i < count; i++) {
      const x = channels.reduce((sum, ch) => sum + ch[i], 0) / channels.length;
      pcm.setInt16(i * 2, Math.max(-1, Math.min(1, x)) * 32767, true);
    }
    const before = performance.now();
    const response = await fetch(api + '/transcribe', {
      method:'POST', headers:{'Content-Type':'application/octet-stream'},
      body:pcm.buffer, signal:AbortSignal.timeout(30000)
    });
    if (!response.ok) {
      message(response.status === 503 ? '認識処理中です。少し待って再度お試しください。' : '認識エラー HTTP ' + response.status, true);
      return;
    }
    const result = await response.json();
    const total = Math.round(performance.now() - before);
    el('text').textContent = result.text || '発話を検出できませんでした。';
    el('metrics').textContent = '音声 ' + (count/rate).toFixed(1) + ' 秒　認識 ' + result.elapsed_ms + ' ms　通信込み ' + total + ' ms';
    message('下のプレーヤーで録音を確認できます。');
  } catch (error) {
    message(error instanceof TypeError || error.name === 'TimeoutError'
      ? '認識サーバーと通信できません。ページを再読み込みしてください。'
      : '音声を読み取れません。もう少し長く録音してください。', true);
  } finally {
    reset();
  }
}
window.addEventListener('pagehide', () => {
  if (recorder) recorder.onstop = null;
  release();
});
check();
