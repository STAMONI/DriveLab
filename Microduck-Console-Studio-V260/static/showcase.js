/* Show page: live pose, five scripted demos, one-tap actions, a hold-to-move
 * remote, and two vehicle cards. It talks to the same local console as the
 * technical page and sends only the intents the physical pad already sends, so
 * nothing here enables the policy by itself, homes the robot by itself, or
 * keeps walking after the operator lets go. */

import {DuckView} from './duck.js';
import {SKILL_LABEL} from './actions.js';
import {DEMO_MODES, runMode, DemoStopped} from './demo-modes.js';

const $ = id => document.getElementById(id);
const ZERO = {vx: 0, vy: 0, vyaw: 0};
const MOVES = {
  forward: {vx: .18, vy: 0, vyaw: 0},
  back: {vx: -.14, vy: 0, vyaw: 0},
  left: {vx: 0, vy: .12, vyaw: 0},
  right: {vx: 0, vy: -.12, vyaw: 0},
  turn_left: {vx: 0, vy: 0, vyaw: .8},
  turn_right: {vx: 0, vy: 0, vyaw: -.8},
};
const REASON_ZH = {
  'the policy is not driving — press Start on the pad': '鸭子还没进入保持：先点“回 HOME”，再点“进入保持”。',
  'the robot is still going to its home pose; try again in a moment': '鸭子正在回 HOME，请稍等一下再试。',
};

const state = {
  cfg: null, snap: null, catalog: null, apiOkay: true, seq: 0, client: null,
  run: null, duck: null, hold: null, loading: false,
};
const reasonText = text => REASON_ZH[text] || text;

function toast(message, bad = false) {
  const el = $('toast');
  el.textContent = message;
  el.className = 'toast' + (bad ? ' bad' : '');
  el.hidden = false;
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { el.hidden = true; }, 3600);
}

async function post(command) {
  const payload = {...command, client: state.client, seq: ++state.seq};
  const response = await fetch('/api/control', {
    method: 'POST',
    headers: {'Content-Type': 'application/json', 'X-Control-Token': state.cfg.control_token},
    body: JSON.stringify(payload),
    signal: AbortSignal.timeout(12000),
  });
  const result = await response.json();
  if (!response.ok) throw Error(result.error || '请求失败');
  if (result.accepted !== true) throw Error(result.error || result.reason || '动作未接受');
  return result;
}

const intent = (method, params) => post({action: 'action', intent: {method, params}});

function ready(s = state.snap) {
  const b = s?.bus || {}, n = b.native || {};
  return s?.service_sample_fresh === true && s?.control?.connected === true
    && b.mode === 'motion' && b.phase === 'control' && b.homed === true
    && b.policy_enabled === true && n.imu_ready === true
    && n.torque_state_confirmed === true && !b.torque_off_pending;
}

function connected() {
  return state.snap?.control?.connected === true;
}

function known(skill) {
  const c = state.snap?.capabilities || {};
  if (skill === 'ground_pick') return typeof c.ground_pick === 'string';
  if (skill === 'sit_toggle') return typeof c.sitstand === 'string';
  return Array.isArray(c.skills) ? c.skills.includes(skill) : true;
}

function skillForEmotion(name) {
  const row = (state.catalog?.expressions || []).find(item => item.name === name);
  return row?.skill || 'emotion_' + name;
}

function emotionLabel(name) {
  const row = (state.catalog?.expressions || []).find(item => item.name === name);
  return row?.label || name;
}

function stepLabel(step) {
  return step.skill ? (SKILL_LABEL[step.skill] || step.skill) : emotionLabel(step.emotion);
}

/* ---------- demo modes ---------- */

function buildDemos() {
  const grid = $('demo-grid');
  DEMO_MODES.forEach((mode, index) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'demo';
    button.dataset.mode = mode.id;
    button.innerHTML = `<span class="no">0${index + 1}</span><span class="name"></span><span class="hint"></span><i class="bar"></i>`;
    button.querySelector('.name').textContent = mode.name;
    button.querySelector('.hint').textContent = mode.hint;
    button.addEventListener('click', () => startDemo(mode));
    grid.append(button);
  });
}

async function startDemo(mode) {
  if (state.run) return;
  if (!ready()) { toast('鸭子还没准备好：先“回 HOME”，再“进入保持”。', true); return; }
  stopHold();
  const controller = new AbortController();
  state.run = {mode: mode.id, controller};
  $('demo-stop').hidden = false;
  $('demo-note').textContent = '演示进行中：每一动作之间有等待，避免和上一个动作打架。';
  try {
    await runMode(mode, {
      send: stepIntent => post({action: 'action', intent: stepIntent}),
      wait: (ms, signal) => new Promise((resolve, reject) => {
        const timer = setTimeout(resolve, ms);
        signal?.addEventListener('abort', () => {
          clearTimeout(timer);
          reject(new DemoStopped('已停止'));
        }, {once: true});
      }),
      signal: controller.signal,
      available: known,
      emotionSkill: skillForEmotion,
      onStep: ({index, total, step}) => {
        $('demo-progress').textContent = `${index + 1}/${total} · ${stepLabel(step)}`;
        for (const card of document.querySelectorAll('.demo')) {
          card.classList.toggle('running', card.dataset.mode === mode.id);
          const bar = card.querySelector('.bar');
          if (bar) bar.style.width = card.dataset.mode === mode.id ? `${Math.round((index + 1) / total * 100)}%` : '0';
        }
      },
    });
    $('demo-progress').textContent = '完成';
    $('demo-note').textContent = '这一段演完了。可以再点一个流程，或者用下面的遥控带它走两步。';
  } catch (error) {
    if (error instanceof DemoStopped) {
      $('demo-progress').textContent = '已停止';
      $('demo-note').textContent = '已停止：鸭子停在当前动作的安全状态。';
    } else {
      $('demo-progress').textContent = '中断';
      toast(reasonText(error.message), true);
    }
  } finally {
    state.run = null;
    $('demo-stop').hidden = true;
    for (const card of document.querySelectorAll('.demo')) {
      card.classList.remove('running');
      const bar = card.querySelector('.bar');
      if (bar) bar.style.width = '0';
    }
    paint();
  }
}

/* ---------- one-tap actions ---------- */

function buildActions() {
  const root = $('action-groups');
  const catalog = state.catalog || {};
  root.replaceChildren();
  const skills = [];
  for (const name of catalog.built_in || []) if (!skills.includes(name)) skills.push(name);
  for (const row of catalog.skills || []) if (row?.name && !skills.includes(row.name)) skills.push(row.name);
  const groups = [
    ['身体动作', skills.map(name => ({key: name, label: SKILL_LABEL[name] || name, kind: 'skill'}))],
    ['表情', (catalog.expressions || []).map(row => ({
      key: row.skill || 'emotion_' + row.name, label: row.label || row.name, kind: 'emotion',
    }))],
  ];
  for (const [label, rows] of groups) {
    if (!rows.length) continue;
    const wrap = document.createElement('div');
    wrap.className = 'chips';
    for (const row of rows) {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'chip-action';
      button.dataset.kind = row.kind;
      button.dataset.key = row.key;
      button.dataset.label = row.label;
      button.textContent = row.label;
      button.addEventListener('click', () => runAction(button));
      wrap.append(button);
    }
    const heading = document.createElement('span');
    heading.className = 'group-label';
    heading.textContent = label;
    root.append(heading, wrap);
  }
  if (!root.children.length) root.innerHTML = '<p class="note">还没有读到动作清单，点右上“刷新清单”。</p>';
  painted = '';  // new chips start enabled; the next paint must not skip them
}

async function runAction(button) {
  if (button.dataset.busy === '1') return;
  stopHold();
  button.dataset.busy = '1';
  try {
    await intent('robot.do', {skill: button.dataset.key});
    toast('已开始：' + button.dataset.label);
  } catch (error) {
    toast(reasonText(error.message), true);
  } finally {
    button.dataset.busy = '0';
    paint();
  }
}

async function loadCatalog() {
  if (state.loading) return;
  state.loading = true;
  try {
    const result = await post({action: 'catalog'});
    state.catalog = result.catalog || {};
    buildActions();
    $('demo-note').textContent = '鸭子回到 HOME 并进入保持后，点任意流程即可。';
  } catch (error) {
    $('action-groups').innerHTML = '<p class="note">动作清单读取失败：' + reasonText(error.message) + '（连接后再试）</p>';
  } finally {
    state.loading = false;
    paint();
  }
}

/* ---------- remote ---------- */

function startHold(event, button, params) {
  event.preventDefault();
  if (button.disabled || !ready()) return;
  stopHold();
  // Pointer capture is a nicety; a synthetic or already-released pointer must
  // not stop the press from starting.
  try { button.setPointerCapture?.(event.pointerId); } catch { /* keep going */ }
  state.hold = {button, params, timer: null, busy: false};
  button.classList.add('held');
  sendMove(params);
  state.hold.timer = setInterval(() => sendMove(params), 100);
}

async function sendMove(params) {
  const hold = state.hold;
  if (!hold || hold.busy) return;
  hold.busy = true;
  try {
    await intent('robot.move', params);
  } catch (error) {
    stopHold();
    toast('移动中断：' + reasonText(error.message), true);
  } finally {
    if (state.hold) state.hold.busy = false;
  }
}

function stopHold() {
  const hold = state.hold;
  if (!hold) return;
  clearInterval(hold.timer);
  hold.button.classList.remove('held');
  state.hold = null;
  intent('robot.move', ZERO).catch(() => {});
}

function bindPad() {
  for (const button of document.querySelectorAll('[data-move]')) {
    const name = button.dataset.move;
    if (name === 'stop') {
      button.addEventListener('click', () => { stopHold(); intent('robot.move', ZERO).catch(() => {}); });
      continue;
    }
    button.addEventListener('pointerdown', event => startHold(event, button, MOVES[name]));
    for (const leave of ['pointerup', 'pointercancel', 'pointerleave', 'lostpointercapture']) {
      button.addEventListener(leave, () => stopHold());
    }
  }
  $('home').addEventListener('click', async () => {
    stopHold();
    try { await intent('robot.init', {}); toast('已请求回 HOME：等它站起来再看状态。'); }
    catch (error) { toast(reasonText(error.message), true); }
  });
  $('hold').addEventListener('click', async () => {
    stopHold();
    try { await intent('robot.enable', {on: false, toggle: true}); toast('已切换保持状态。'); }
    catch (error) { toast(reasonText(error.message), true); }
  });
  for (const event of ['blur', 'pagehide']) window.addEventListener(event, stopHold);
  document.addEventListener('visibilitychange', () => { if (document.hidden) stopHold(); });
}

/* ---------- vehicles ---------- */

function sparkline(canvas, values) {
  if (!canvas || !Array.isArray(values) || values.length < 2) return;
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const width = canvas.clientWidth || 240, height = canvas.clientHeight || 44;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  // A browser that cannot give a 2D context must not cost the card its numbers.
  const ctx = canvas.getContext?.('2d');
  if (!ctx) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const min = Math.min(...values), max = Math.max(...values);
  const span = max - min || 1;
  ctx.beginPath();
  values.forEach((value, index) => {
    const x = 3 + index / (values.length - 1) * (width - 6);
    const y = height - 4 - (value - min) / span * (height - 10);
    if (index) ctx.lineTo(x, y); else ctx.moveTo(x, y);
  });
  ctx.strokeStyle = '#c1f577';
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.lineTo(width - 3, height - 2);
  ctx.lineTo(3, height - 2);
  ctx.closePath();
  ctx.fillStyle = 'rgba(193,245,119,.10)';
  ctx.fill();
}

function vehicleCard(vehicle) {
  const card = document.createElement('article');
  card.className = 'vehicle';
  const online = vehicle?.online !== false;
  card.innerHTML = `<header><h3></h3><span class="v-state"></span></header>
    <div class="v-speed"><b>--</b><small></small></div>
    <div class="v-meta"><span>电量 <b>--</b></span><span>里程 <b>--</b></span><span>朝向 <b>--</b></span></div>
    <canvas class="v-chart"></canvas>`;
  card.querySelector('h3').textContent = vehicle?.name || '待接入';
  const stateEl = card.querySelector('.v-state');
  stateEl.textContent = vehicle?.state || (vehicle ? '待机' : '未接入');
  if (!online) stateEl.classList.add('off');
  if (vehicle) {
    card.querySelector('.v-speed b').textContent = Number.isFinite(vehicle.speed) ? vehicle.speed.toFixed(1) : '--';
    card.querySelector('.v-speed small').textContent = vehicle.unit || 'km/h';
    const meta = card.querySelectorAll('.v-meta b');
    if (meta[0]) meta[0].textContent = Number.isFinite(vehicle.battery) ? vehicle.battery + '%' : '--';
    if (meta[1]) meta[1].textContent = Number.isFinite(vehicle.distance) ? vehicle.distance.toFixed(2) + ' km' : '--';
    if (meta[2]) meta[2].textContent = Number.isFinite(vehicle.heading) ? vehicle.heading + '°' : '--';
    try { sparkline(card.querySelector('.v-chart'), vehicle.history); } catch { /* numbers already shown */ }
  }
  return card;
}

function renderVehicles(data) {
  const grid = $('vehicle-grid');
  grid.replaceChildren();
  const list = Array.isArray(data?.vehicles) ? data.vehicles.slice(0, 2) : [];
  const badge = $('vehicles-source');
  if (!list.length) {
    badge.textContent = '未接入';
    badge.className = 'badge';
    for (let i = 0; i < 2; i += 1) {
      const empty = document.createElement('div');
      empty.className = 'v-empty';
      empty.textContent = `车辆 ${String.fromCharCode(65 + i)} 未接入数据`;
      grid.append(empty);
    }
  } else {
    const example = data.source !== 'live';
    badge.textContent = example ? '示例数据' : '实时';
    badge.className = 'badge' + (example ? ' example' : '');
    grid.append(vehicleCard(list[0]));
    grid.append(vehicleCard(list[1] || null));
    $('vehicles-note').textContent = example
      ? '示例数据：把 static/vehicles.json 换成真实数值，并把 source 改为 live。'
      : (data.note || '数据来自 vehicles.json。');
  }
}

async function loadVehicles() {
  try {
    const response = await fetch('/vehicles.json', {cache: 'no-store'});
    renderVehicles(response.ok ? await response.json() : null);
  } catch {
    renderVehicles(null);
  }
}

/* ---------- status + loop ---------- */

function chip() {
  if (!state.apiOkay) return ['中控未响应', 'bad'];
  const snapshot = state.snap;
  if (!snapshot) return ['等待数据', 'neutral'];
  if (snapshot.control?.connected !== true) return ['未连接鸭子', 'bad'];
  const b = snapshot.bus || {}, n = b.native || {};
  if (b.mode !== 'motion') return ['不是运动模式', 'warn'];
  if (b.homed !== true) return ['先回 HOME', 'warn'];
  if (b.policy_enabled !== true) return ['点“进入保持”', 'warn'];
  if (n.imu_ready !== true || n.torque_state_confirmed !== true) return ['等待 IMU / 力矩', 'neutral'];
  if (b.torque_off_pending) return ['正在卸力', 'warn'];
  if (state.run) return ['演示中', 'ok'];
  return ['就绪', 'ok'];
}

function statusLine() {
  if (!state.apiOkay) return '本地中控没有响应：检查启动窗口是否还在运行。';
  if (!connected()) return '尚未连接鸭子：用 start-demo.cmd radxa@<鸭子IP> 启动，或先在技术中控里连接。';
  const b = state.snap.bus || {};
  if (b.mode !== 'motion') return '鸭子不在运动模式：在技术中控切到运动模式后再演示。';
  if (b.homed !== true) return '下一步：点“回 HOME”，等鸭子站稳。';
  if (b.policy_enabled !== true) return '下一步：点“进入保持”，然后就能点演示流程。';
  if (!ready()) return '鸭子还在等待 IMU / 力矩就绪，稍等几秒。';
  return '鸭子就绪：点演示流程，或按住遥控方向键带它走。';
}

let painted = '';
function paint() {
  const [text, tone] = chip();
  const isReady = !!state.snap && ready();
  const isConnected = connected();
  const key = [text, isReady, isConnected, state.run?.mode, state.catalog ? 'c' : '-', state.apiOkay].join('|');
  if (key !== painted) {
    painted = key;
    $('ready').textContent = text;
    $('ready').className = 'chip ' + tone;
    const dot = $('dot');
    dot.classList.toggle('live', isReady);
    for (const card of document.querySelectorAll('.demo')) card.disabled = !isReady || !!state.run;
    $('demo-stop').hidden = !state.run;
    for (const chipEl of document.querySelectorAll('.chip-action')) {
      const isSkill = chipEl.dataset.kind === 'skill';
      chipEl.disabled = !isReady || (isSkill && !known(chipEl.dataset.key));
      chipEl.dataset.known = String(!isSkill || known(chipEl.dataset.key));
    }
    for (const button of document.querySelectorAll('[data-move]')) button.disabled = !isReady;
    $('home').disabled = !isConnected;
    $('hold').disabled = !isConnected;
    $('hold').classList.toggle('armed', state.snap?.bus?.policy_enabled === true);
    $('hold').textContent = state.snap?.bus?.policy_enabled === true ? '结束保持' : '进入保持';
    $('status-line').textContent = statusLine();
    $('pose').textContent = state.snap?.channels?.state?.status === 'live' ? '实时 · ' + (state.snap?.bus?.active_model ? '模型运行中' : '保持中') : '等待反馈';
  }
  if (state.duck && state.snap) {
    try { state.duck.update(state.snap); } catch { /* a partial snapshot must not break the page */ }
  }
}

async function loop() {
  try {
    const response = await fetch('/api/snapshot', {signal: AbortSignal.timeout(2500)});
    if (!response.ok) throw Error('HTTP ' + response.status);
    state.snap = await response.json();
    state.apiOkay = true;
  } catch {
    state.apiOkay = false;
  }
  if (state.apiOkay && connected() && !state.catalog && !state.loading) loadCatalog();
  paint();
  setTimeout(loop, 120);
}

function clock() {
  const now = new Date();
  $('clock').textContent = String(now.getHours()).padStart(2, '0') + ':' + String(now.getMinutes()).padStart(2, '0');
}
setInterval(clock, 1000);

async function init() {
  buildDemos();
  bindPad();
  clock();
  $('action-refresh').addEventListener('click', loadCatalog);
  $('demo-stop').addEventListener('click', () => state.run?.controller.abort());
  for (const button of document.querySelectorAll('[data-view]')) {
    button.addEventListener('click', () => state.duck?.view(button.dataset.view));
  }
  try {
    state.cfg = await (await fetch('/api/config')).json();
    state.client = crypto.randomUUID().replaceAll('-', '');
  } catch {
    toast('读不到中控配置：请用 start-demo.cmd 启动，不要直接双击 HTML。', true);
    return;
  }
  loadVehicles();
  if (!state.snap) loop();
  try {
    state.duck = await new DuckView().init($('duck'), state.cfg.home, () => {});
    $('duck-empty')?.remove();
  } catch (error) {
    const empty = $('duck-empty');
    if (empty) empty.textContent = '3D 视图不可用：' + error.message;
  }
}

init().catch(error => {
  toast('展示页启动失败：' + error.message, true);
  console.error('Showcase startup:', error);
});