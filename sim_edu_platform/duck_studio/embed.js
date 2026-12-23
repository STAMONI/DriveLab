/* DriveCore × Microduck 3D Showcase & Full Control Module
 * Lazy-loaded when the user opens the "机械鸭展示" tab in DriveCore (:8099).
 * Integrates:
 *  - Official Three.js 3D Duck Digital Twin (duck.js + duck-visual.bin)
 *  - 5 Choreographed Show Routines (DEMO_MODES: 打个招呼 / 才艺表演 / 捡球小助手 / 坐下休息 / 踢球挑战)
 *  - Dynamic Single Actions & Official Expressions (robot.do + 刷新清单)
 *  - Hold-to-Move Remote (前进/后退/左移/右移/左转/右转/停 + 回 HOME / 进入保持)
 *  - Full R17 Virtual Gamepad (dual sticks + LT/RT/Start/Select/Y/↓ + Volume + AI Voice)
 *  - Live linked ROS Car & RC Car telemetry cards from DriveCore /api/real_cars
 */

import { DuckView } from './duck.js';
import { DEMO_MODES, runMode, DemoStopped } from './demo-modes.js';
import { SKILL_LABEL } from './actions.js';

const HOME = [0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0, 0, 0, 0, 0.0873, 0.4579, 0.0049, -0.4530];
const MOVES = {
  forward: { vx: 0.18, vy: 0, vyaw: 0 },
  back: { vx: -0.14, vy: 0, vyaw: 0 },
  left: { vx: 0, vy: 0.12, vyaw: 0 },
  right: { vx: 0, vy: -0.12, vyaw: 0 },
  turn_left: { vx: 0, vy: 0, vyaw: 0.8 },
  turn_right: { vx: 0, vy: 0, vyaw: -0.8 },
};
const ZERO = { vx: 0, vy: 0, vyaw: 0 };

const DEFAULT_EXPRESSIONS = [
  { key: 'emotion_yes', name: 'yes', label: '点头' },
  { key: 'emotion_curious', name: 'curious', label: '好奇' },
  { key: 'emotion_excited', name: 'excited', label: '兴奋' },
  { key: 'emotion_laugh', name: 'laugh', label: '大笑' },
  { key: 'emotion_sad', name: 'sad', label: '难过' },
  { key: 'emotion_angry', name: 'angry', label: '生气' },
  { key: 'emotion_defiant', name: 'defiant', label: '不服气' },
];

const $ = (id) => document.getElementById(id);

class DuckStudioApp {
  constructor() {
    this.mounted = false;
    this.visible = false;
    this.duck = null;
    this.run = null;
    this.hold = null;
    this.pollTimer = null;
    this.animTimer = null;
    this.lastDuckLink = null;
    this.simPose = {
      mode: 'idle', label: '', started: 0, until: 0,
      vx: 0, vy: 0, vyaw: 0, yaw: 0, sitting: false,
      curJoints: HOME.slice(), curGravity: [0, 0, -1],
    };
    this.padAxes = { lx: 0, ly: 0, rx: 0, ry: 0, lt: 0, rt: 0, dx: 0, dy: 0 };
    this.padBtns = new Set();
    this.padTimer = null;
    this.padPointers = new Map();
  }

  toast(msg, kind = 'ok') {
    if (typeof window.__drivecoreToast === 'function') {
      window.__drivecoreToast(msg, kind);
    } else {
      const el = $('dsStatusNote');
      if (el) el.textContent = msg;
    }
  }

  async postJson(url, body) {
    const r = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body || {}),
    });
    const d = await r.json();
    if (!r.ok || d.ok === false) throw Error(d.error || '请求失败');
    return d;
  }

  async sendIntent(method, params, label = '') {
    if (!this.lastDuckLink?.connected) {
      this._triggerSimAnim(method, params);
    }
    return this.postJson('/api/real_cars/duck_intent', { method, params, label });
  }

  _triggerSimAnim(method, params) {
    const now = performance.now();
    if (method === 'robot.init') {
      this.simPose.mode = 'home';
      this.simPose.label = '回 HOME 站姿';
      this.simPose.started = now;
      this.simPose.until = now + 1400;
      this.simPose.sitting = false;
      this.simPose.vx = 0; this.simPose.vy = 0; this.simPose.vyaw = 0;
    } else if (method === 'robot.enable') {
      this.simPose.mode = 'enable';
      this.simPose.label = '进入保持';
      this.simPose.started = now;
      this.simPose.until = now + 1000;
    } else if (method === 'robot.move') {
      this.simPose.vx = Number(params?.vx || 0);
      this.simPose.vy = Number(params?.vy || 0);
      this.simPose.vyaw = Number(params?.vyaw || 0);
      const moving = Math.abs(this.simPose.vx) > 0.01 || Math.abs(this.simPose.vy) > 0.01 || Math.abs(this.simPose.vyaw) > 0.01;
      this.simPose.mode = moving ? 'walk' : (this.simPose.sitting ? 'sit' : 'idle');
      this.simPose.label = moving ? '遥控移动中' : '';
      this.simPose.started = now;
      this.simPose.until = moving ? now + 5000 : now;
    } else if (method === 'robot.do') {
      const sk = String(params?.skill || '');
      if (sk === 'sit_toggle') {
        this.simPose.sitting = !this.simPose.sitting;
        this.simPose.mode = this.simPose.sitting ? 'sit' : 'stand';
        this.simPose.label = this.simPose.sitting ? '坐下' : '站起';
        this.simPose.started = now;
        this.simPose.until = now + 2600;
      } else {
        this.simPose.mode = sk || 'emotion_excited';
        this.simPose.label = SKILL_LABEL[sk] || (DEFAULT_EXPRESSIONS.find((e) => e.key === sk)?.label) || sk;
        this.simPose.started = now;
        this.simPose.until = now + (sk === 'play_dead' ? 3200 : (sk === 'roulade' ? 2400 : 2200));
      }
    }
  }

  async mount() {
    if (this.mounted) return;
    this.mounted = true;
    this.buildDemos();
    this.buildActions([], DEFAULT_EXPRESSIONS);
    this.bindRemote();
    this.bindGamepad();
    this.bindTopControls();

    const stage = $('dsDuckCanvas');
    const empty = $('dsDuckEmpty');
    if (stage) {
      try {
        this.duck = new DuckView();
        await this.duck.init(stage, HOME, () => {});
        // Override dark background slightly to crisp technical slate
        if (this.duck.scene && this.duck.scene.background) {
          this.duck.scene.background.set('#182230');
        }
        this.duck.pose(this.duck.actual, HOME, [0, 0, -1], 0);
        if (empty) empty.hidden = true;
      } catch (err) {
        if (empty) empty.textContent = '3D 模型加载失败：' + (err?.message || err);
      }
    }
    this.startLoops();
  }

  setVisible(vis) {
    this.visible = !!vis;
    if (this.visible && !this.mounted) {
      this.mount();
    }
    if (!this.visible) {
      this.stopHold();
    }
  }

  buildDemos() {
    const grid = $('dsDemoGrid');
    if (!grid) return;
    grid.replaceChildren();
    DEMO_MODES.forEach((mode, index) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'ds-demo-card';
      btn.dataset.mode = mode.id;
      btn.innerHTML = `<div class="ds-demo-no">0${index + 1}</div><div class="ds-demo-name"></div><div class="ds-demo-hint"></div><div class="ds-demo-bar"><i></i></div>`;
      btn.querySelector('.ds-demo-name').textContent = mode.name;
      btn.querySelector('.ds-demo-hint').textContent = mode.hint;
      btn.addEventListener('click', () => this.startDemo(mode));
      grid.append(btn);
    });
    const stopBtn = $('dsDemoStop');
    if (stopBtn) stopBtn.addEventListener('click', () => this.run?.controller.abort());
  }

  async startDemo(mode) {
    if (this.run) return;
    this.stopHold();
    const controller = new AbortController();
    this.run = { mode: mode.id, controller };
    const stopBtn = $('dsDemoStop');
    const prog = $('dsDemoProgress');
    const note = $('dsDemoNote');
    if (stopBtn) stopBtn.hidden = false;
    if (note) note.textContent = '演示流程执行中，动作间自动安全间隔…';

    const labelFor = (step) => {
      if (step.skill) return SKILL_LABEL[step.skill] || step.skill;
      const hit = DEFAULT_EXPRESSIONS.find((e) => e.name === step.emotion);
      return hit ? hit.label : step.emotion;
    };

    try {
      await runMode(mode, {
        send: (stepIntent) => this.sendIntent(stepIntent.method, stepIntent.params, mode.name),
        wait: (ms, signal) => new Promise((resolve, reject) => {
          const t = setTimeout(resolve, this.lastDuckLink?.connected ? ms : Math.min(ms, 1800));
          signal?.addEventListener('abort', () => { clearTimeout(t); reject(new DemoStopped('已停止')); }, { once: true });
        }),
        signal: controller.signal,
        available: () => true,
        emotionSkill: (name) => 'emotion_' + name,
        onStep: ({ index, total, step }) => {
          if (prog) prog.textContent = `${index + 1}/${total} · ${labelFor(step)}`;
          for (const card of document.querySelectorAll('.ds-demo-card')) {
            const on = card.dataset.mode === mode.id;
            card.classList.toggle('running', on);
            const bar = card.querySelector('.ds-demo-bar i');
            if (bar) bar.style.width = on ? `${Math.round(((index + 1) / total) * 100)}%` : '0%';
          }
        },
      });
      if (prog) prog.textContent = '演示完成';
      if (note) note.textContent = `已完成「${mode.name}」，可选择下一套流程或切换遥控。`;
      this.toast(`已完成演示流程：${mode.name}`, 'ok');
    } catch (err) {
      if (err instanceof DemoStopped) {
        if (prog) prog.textContent = '已停止';
        if (note) note.textContent = '已安全停止当前演示流程。';
      } else {
        if (prog) prog.textContent = '中断';
        this.toast(err?.message || '演示中断', 'err');
      }
    } finally {
      this.run = null;
      if (stopBtn) stopBtn.hidden = true;
      for (const card of document.querySelectorAll('.ds-demo-card')) {
        card.classList.remove('running');
        const bar = card.querySelector('.ds-demo-bar i');
        if (bar) bar.style.width = '0%';
      }
    }
  }

  buildActions(skills, expressions) {
    const root = $('dsActionGroups');
    if (!root) return;
    const skList = (skills && skills.length) ? skills : ['sit_toggle', 'ground_pick', 'kick_left', 'kick_right', 'roulade', 'play_dead'];
    const exList = (expressions && expressions.length) ? expressions : DEFAULT_EXPRESSIONS;
    const key = skList.join(',') + '|' + exList.map((e) => e.key || e.name).join(',');
    if (root.dataset.key === key) return;
    root.dataset.key = key;
    root.replaceChildren();

    const makeGroup = (title, items) => {
      const h = document.createElement('div');
      h.className = 'ds-act-title';
      h.textContent = title;
      const wrap = document.createElement('div');
      wrap.className = 'ds-act-chips';
      for (const it of items) {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'ds-chip';
        b.textContent = it.label;
        b.addEventListener('click', async () => {
          this.stopHold();
          try {
            await this.sendIntent('robot.do', { skill: it.key }, it.label);
            this.toast('已下发：' + it.label, 'ok');
          } catch (err) {
            this.toast(err?.message || '动作失败', 'err');
          }
        });
        wrap.append(b);
      }
      root.append(h, wrap);
    };

    makeGroup('身体动作', skList.map((k) => ({ key: k, label: SKILL_LABEL[k] || k })));
    makeGroup('官方表情', exList.map((e) => ({ key: e.key || ('emotion_' + e.name), label: e.label || e.name })));
  }

  bindRemote() {
    for (const btn of document.querySelectorAll('#dsRemoteGrid [data-dsmove]')) {
      const name = btn.dataset.dsmove;
      if (name === 'stop') {
        btn.addEventListener('click', () => {
          this.stopHold();
          this.sendIntent('robot.move', ZERO, '停止').catch(() => {});
        });
        continue;
      }
      btn.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        this.stopHold();
        try { btn.setPointerCapture?.(e.pointerId); } catch {}
        btn.classList.add('held');
        const params = MOVES[name];
        this.hold = { btn, params, timer: null };
        this.sendIntent('robot.move', params, name).catch(() => {});
        this.hold.timer = setInterval(() => this.sendIntent('robot.move', params, name).catch(() => {}), 110);
      });
      for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) {
        btn.addEventListener(ev, () => this.stopHold());
      }
    }
    const homeBtn = $('dsBtnHome');
    const holdBtn = $('dsBtnHold');
    const relaxBtn = $('dsBtnRelax');
    if (homeBtn) homeBtn.addEventListener('click', () => this.sendIntent('robot.init', {}, '回 HOME').then(() => this.toast('已发送：回 HOME', 'ok')).catch((e) => this.toast(e.message, 'err')));
    if (holdBtn) holdBtn.addEventListener('click', () => this.sendIntent('robot.enable', { on: false, toggle: true }, '进入保持').then(() => this.toast('已切换保持状态', 'ok')).catch((e) => this.toast(e.message, 'err')));
    if (relaxBtn) relaxBtn.addEventListener('click', () => this.postJson('/api/real_cars/duck_gamepad', { axes: {}, buttons: ['select'], release: false }).then(() => setTimeout(() => this.postJson('/api/real_cars/duck_gamepad', { axes: {}, buttons: [], release: true }).catch(() => {}), 120)).then(() => this.toast('已发送卸力指令', 'ok')).catch((e) => this.toast(e.message, 'err')));
  }

  stopHold() {
    if (!this.hold) return;
    clearInterval(this.hold.timer);
    this.hold.btn.classList.remove('held');
    this.hold = null;
    this.sendIntent('robot.move', ZERO).catch(() => {});
  }

  bindGamepad() {
    const root = $('dsGamepadWrap');
    if (!root) return;
    const isActive = () => this.padBtns.size > 0 || Object.values(this.padAxes).some((v) => Math.abs(v) > 0.02);
    const push = (release = false) => {
      if (!this.lastDuckLink?.connected) {
        this.simPose.vx = release ? 0 : -this.padAxes.ly * 0.18;
        this.simPose.vyaw = release ? 0 : -this.padAxes.rx * 0.8;
        this.simPose.mode = (!release && (Math.abs(this.simPose.vx) > 0.01 || Math.abs(this.simPose.vyaw) > 0.05)) ? 'walk' : (this.simPose.sitting ? 'sit' : 'idle');
      }
      fetch('/api/real_cars/duck_gamepad', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ axes: this.padAxes, buttons: [...this.padBtns], release }),
      }).catch(() => {});
    };
    const ensureLoop = () => {
      push(false);
      if (isActive() && !this.padTimer) {
        this.padTimer = setInterval(() => {
          if (isActive()) push(false);
          else { clearInterval(this.padTimer); this.padTimer = null; }
        }, 90);
      } else if (!isActive() && this.padTimer) {
        clearInterval(this.padTimer);
        this.padTimer = null;
      }
    };

    for (const stick of root.querySelectorAll('[data-dsstick]')) {
      const pfx = stick.dataset.dsstick;
      const dot = stick.querySelector('i');
      const drag = (e) => {
        const r = stick.getBoundingClientRect();
        let x = Math.max(-1, Math.min(1, (e.clientX - r.left - r.width / 2) / (r.width / 2)));
        let y = Math.max(-1, Math.min(1, (e.clientY - r.top - r.height / 2) / (r.height / 2)));
        const m = Math.hypot(x, y);
        if (m > 1) { x /= m; y /= m; }
        this.padAxes[pfx + 'x'] = Math.round(x * 100) / 100;
        this.padAxes[pfx + 'y'] = Math.round(y * 100) / 100;
        if (dot) dot.style.transform = `translate(${(x * 26).toFixed(1)}px,${(y * 26).toFixed(1)}px)`;
        ensureLoop();
      };
      stick.addEventListener('pointerdown', (e) => {
        if (e.button) return;
        e.preventDefault();
        try { stick.setPointerCapture(e.pointerId); } catch {}
        this.padPointers.set(e.pointerId, { stick, pfx, dot });
        drag(e);
      });
      stick.addEventListener('pointermove', (e) => {
        if (this.padPointers.get(e.pointerId)?.stick === stick) drag(e);
      });
      stick.addEventListener('lostpointercapture', (e) => {
        if (!this.padPointers.has(e.pointerId)) return;
        this.padPointers.delete(e.pointerId);
        this.padAxes[pfx + 'x'] = 0; this.padAxes[pfx + 'y'] = 0;
        if (dot) dot.style.transform = 'translate(0px,0px)';
        if (!isActive()) push(true); else ensureLoop();
      });
    }

    for (const btn of root.querySelectorAll('[data-dsbtn],[data-dstrig],[data-dsdpad]')) {
      const setState = (down) => {
        btn.classList.toggle('held', down);
        if (btn.dataset.dstrig) this.padAxes[btn.dataset.dstrig] = down ? 1 : 0;
        else if (btn.dataset.dsbtn) { if (down) this.padBtns.add(btn.dataset.dsbtn); else this.padBtns.delete(btn.dataset.dsbtn); }
        else if (btn.dataset.dsdpad) { const [a, v] = btn.dataset.dsdpad.split(':'); this.padAxes[a] = down ? Number(v) : 0; }
        if (!down && !isActive()) push(true); else ensureLoop();
      };
      btn.addEventListener('pointerdown', (e) => {
        if (e.button) return;
        e.preventDefault();
        try { btn.setPointerCapture(e.pointerId); } catch {}
        this.padPointers.set(e.pointerId, { btn, setState });
        setState(true);
      });
      btn.addEventListener('lostpointercapture', (e) => {
        const p = this.padPointers.get(e.pointerId);
        if (!p || p.btn !== btn) return;
        this.padPointers.delete(e.pointerId);
        setState(false);
      });
    }

    const vol = $('dsVolRange'), volVal = $('dsVolVal');
    if (vol) {
      vol.addEventListener('input', () => { if (volVal) volVal.textContent = vol.value + '%'; });
      vol.addEventListener('change', () => {
        this.postJson('/api/real_cars/duck_volume', { volume: Number(vol.value) })
          .then((d) => this.toast('机械鸭音量：' + d.volume + '%', 'ok'))
          .catch((e) => this.toast(e.message, 'err'));
      });
    }
  }

  bindTopControls() {
    for (const b of document.querySelectorAll('#dsViewBtns [data-dsview]')) {
      b.addEventListener('click', () => this.duck?.view(b.dataset.dsview));
    }
    const refreshBtn = $('dsActionRefresh');
    if (refreshBtn) {
      refreshBtn.addEventListener('click', async () => {
        try {
          const d = await this.postJson('/api/real_cars/duck_catalog', {});
          this.buildActions(d.skills, d.expressions);
          this.toast('已刷新机械鸭动作与表情清单', 'ok');
        } catch (err) {
          this.toast(err?.message || '刷新失败', 'err');
        }
      });
    }
    const modeTabs = document.querySelectorAll('#dsCtrlModeTabs [data-dsctrl]');
    for (const t of modeTabs) {
      t.addEventListener('click', () => {
        const m = t.dataset.dsctrl;
        for (const x of modeTabs) x.classList.toggle('active', x.dataset.dsctrl === m);
        const rem = $('dsRemoteWrap'), pad = $('dsGamepadWrap');
        if (rem) rem.hidden = m !== 'remote';
        if (pad) pad.hidden = m !== 'gamepad';
      });
    }
    const aiBtn = $('dsAiToggle');
    if (aiBtn) {
      aiBtn.addEventListener('click', async () => {
        const next = !(this.lastDuckLink && this.lastDuckLink.ai_running);
        try {
          await this.postJson('/api/real_cars/duck_ai', { enable: next });
          this.toast(next ? '已启动机械鸭豆包 AI 语音' : '已停止 AI 语音', 'ok');
        } catch (err) {
          this.toast(err?.message || 'AI 切换失败', 'err');
        }
      });
    }
    const linkBtn = $('dsLinkToggle');
    if (linkBtn) {
      linkBtn.addEventListener('click', async () => {
        const url = ($('dsLinkUrl')?.value || '').trim() || 'http://127.0.0.1:8091';
        const next = !(this.lastDuckLink && this.lastDuckLink.enabled);
        try {
          const d = await this.postJson('/api/real_cars/duck_link', { enabled: next, url });
          this.toast(d.duck_link.enabled ? ('正在直连机械鸭：' + d.duck_link.url) : '已断开机械鸭直连', 'ok');
        } catch (err) {
          this.toast(err?.message || '直连设置失败', 'err');
        }
      });
    }
  }

  startLoops() {
    // 1. Poll DriveCore /api/real_cars + /api/real_cars/duck_snapshot when visible
    const poll = async () => {
      if (!this.visible) return;
      try {
        const [rcRes, dsRes] = await Promise.all([
          fetch('/api/real_cars', { cache: 'no-store' }).then((r) => r.json()),
          fetch('/api/real_cars/duck_snapshot', { cache: 'no-store' }).then((r) => r.json()),
        ]);
        const dl = dsRes.duck_link || rcRes.duck_link || {};
        this.lastDuckLink = dl;
        this.renderTelemetry(dl, rcRes.cars || []);
        if (dsRes.connected && dsRes.snapshot && this.duck) {
          this.duck.update(dsRes.snapshot, { ghost: false, heat: false, selected: 0 });
        }
      } catch {}
    };
    poll();
    this.pollTimer = setInterval(poll, 250);

    // 2. Smooth 60fps 3D demo-mode animation when physical duck is not connected
    let lastFrameTs = performance.now();
    const anim = () => {
      const now = performance.now();
      const dt = Math.min(0.05, Math.max(0.001, (now - lastFrameTs) / 1000));
      lastFrameTs = now;
      if (this.visible && this.duck && !(this.lastDuckLink && this.lastDuckLink.connected)) {
        const sp = this.simPose;
        const t = now * 0.001;
        const el = Math.max(0, (now - sp.started) * 0.001);
        const dur = Math.max(0.5, (sp.until - sp.started) * 0.001);
        const p = Math.min(1, el / dur);
        const targetJ = HOME.slice();
        let targetG = [0, 0, -1];
        let yawDelta = 0;

        // Subtle idle breathing
        targetJ[5] += Math.sin(t * 1.8) * 0.035;
        targetJ[6] += Math.cos(t * 1.4) * 0.025;

        // Virtual gamepad head/mouth/stick live response
        if (this.padAxes.lt > 0.1 || this.padAxes.rt > 0.1) {
          targetJ[9] += 0.65;
          targetJ[6] -= 0.25;
        }
        if (this.padBtns.has('y')) {
          targetJ[6] += this.padAxes.ly * 0.55;
          targetJ[7] -= this.padAxes.lx * 0.75;
          targetJ[5] += this.padAxes.ry * 0.45;
          targetJ[8] += this.padAxes.rx * 0.45;
        }

        const active = (sp.mode === 'walk' || sp.mode === 'sit' || now < sp.until);
        if (!active && sp.mode !== 'idle' && !sp.sitting) {
          sp.mode = 'idle';
          sp.label = '';
        }

        const m = active ? sp.mode : (sp.sitting ? 'sit' : 'idle');
        if (m === 'walk') {
          const ph = t * 8.5;
          const amp = Math.max(0.35, Math.min(1.0, Math.hypot(sp.vx / 0.18, sp.vy / 0.12, sp.vyaw / 0.8)));
          targetJ[2] += Math.sin(ph) * 0.38 * amp;
          targetJ[3] += Math.max(0, Math.sin(ph)) * 0.55 * amp;
          targetJ[4] -= Math.sin(ph) * 0.25 * amp;
          targetJ[12] -= Math.sin(ph) * 0.38 * amp;
          targetJ[13] -= Math.max(0, -Math.sin(ph)) * 0.55 * amp;
          targetJ[14] += Math.sin(ph) * 0.25 * amp;
          targetJ[7] += Math.sin(ph) * 0.18 * amp;
          targetG = [0, Math.sin(ph) * 0.10 * amp, -1];
          sp.yaw += sp.vyaw * dt * 1.2;
        } else if (m === 'sit') {
          targetJ[2] -= 0.55; targetJ[3] += 1.05; targetJ[4] -= 0.50;
          targetJ[12] += 0.55; targetJ[13] -= 1.05; targetJ[14] += 0.50;
          targetJ[5] += 0.18;
        } else if (m === 'kick_left') {
          const k = Math.sin(p * Math.PI);
          targetG = [0, -0.18 * k, -1];
          targetJ[1] += 0.18 * k; targetJ[11] += 0.18 * k;
          targetJ[2] -= 1.05 * k; targetJ[3] += 0.65 * k; targetJ[4] -= 0.35 * k;
          targetJ[7] += 0.25 * k;
        } else if (m === 'kick_right') {
          const k = Math.sin(p * Math.PI);
          targetG = [0, 0.18 * k, -1];
          targetJ[1] -= 0.18 * k; targetJ[11] -= 0.18 * k;
          targetJ[12] += 1.05 * k; targetJ[13] -= 0.65 * k; targetJ[14] += 0.35 * k;
          targetJ[7] -= 0.25 * k;
        } else if (m === 'ground_pick') {
          const k = Math.sin(p * Math.PI);
          targetG = [0.42 * k, 0, -Math.cos(0.42 * k)];
          targetJ[5] += 0.85 * k; targetJ[6] += 0.65 * k;
          targetJ[2] -= 0.35 * k; targetJ[3] += 0.65 * k; targetJ[4] -= 0.30 * k;
          targetJ[12] += 0.35 * k; targetJ[13] -= 0.65 * k; targetJ[14] += 0.30 * k;
          targetJ[9] += (p > 0.35 && p < 0.65) ? 0.55 : 0;
        } else if (m === 'roulade') {
          const angle = p * Math.PI * 2;
          targetG = [Math.sin(angle), 0, -Math.cos(angle)];
          const tuck = Math.sin(p * Math.PI);
          targetJ[2] -= 0.65 * tuck; targetJ[3] += 1.15 * tuck;
          targetJ[12] += 0.65 * tuck; targetJ[13] -= 1.15 * tuck;
          targetJ[5] += 0.65 * tuck; targetJ[6] += 0.55 * tuck;
        } else if (m === 'play_dead') {
          const k = Math.min(1, p < 0.25 ? p / 0.25 : (p > 0.8 ? (1 - p) / 0.2 : 1));
          targetG = [-0.88 * k, 0.32 * k, -(1 - 0.85 * k)];
          targetJ[1] -= 0.35 * k; targetJ[11] += 0.35 * k;
          targetJ[2] += 0.45 * k; targetJ[12] -= 0.45 * k;
          targetJ[6] -= 0.35 * k; targetJ[8] += 0.45 * k;
        } else if (m === 'emotion_yes') {
          const nod = Math.sin(el * 11.0);
          targetJ[5] += 0.38 * nod; targetJ[6] += 0.45 * nod;
        } else if (m === 'emotion_curious') {
          const s = Math.sin(el * 3.5);
          targetJ[8] += 0.55 * Math.sin(p * Math.PI);
          targetJ[7] += 0.65 * s;
          targetJ[6] -= 0.18 * Math.sin(p * Math.PI);
        } else if (m === 'emotion_excited') {
          const b = Math.abs(Math.sin(el * 10.0));
          targetJ[2] -= 0.32 * b; targetJ[3] += 0.64 * b; targetJ[4] -= 0.32 * b;
          targetJ[12] += 0.32 * b; targetJ[13] -= 0.64 * b; targetJ[14] += 0.32 * b;
          targetJ[7] += Math.sin(el * 8.0) * 0.55;
          targetJ[9] += 0.45 * b;
          yawDelta = Math.sin(el * 6.0) * 0.22;
        } else if (m === 'emotion_laugh') {
          const ch = Math.sin(el * 15.0);
          targetJ[5] -= 0.28; targetJ[6] -= 0.35 + 0.15 * ch;
          targetJ[9] += 0.35 + 0.35 * Math.abs(ch);
          targetG = [-0.14, 0, -1];
        } else if (m === 'emotion_sad') {
          const k = Math.sin(p * Math.PI);
          targetJ[5] += 0.65 * k; targetJ[6] += 0.55 * k;
          targetJ[8] -= 0.25 * k;
          targetJ[2] -= 0.25 * k; targetJ[3] += 0.50 * k; targetJ[4] -= 0.25 * k;
          targetJ[12] += 0.25 * k; targetJ[13] -= 0.50 * k; targetJ[14] += 0.25 * k;
        } else if (m === 'emotion_angry') {
          const sh = Math.sin(el * 16.0);
          targetG = [0.22, 0, -1];
          targetJ[5] += 0.45; targetJ[6] -= 0.25;
          targetJ[7] += 0.55 * sh; targetJ[9] += 0.35;
        } else if (m === 'emotion_defiant') {
          const sw = Math.sin(el * 5.0);
          targetJ[5] -= 0.32; targetJ[6] -= 0.28;
          targetJ[7] += 0.45 * sw; targetJ[8] -= 0.35 * sw;
          targetG = [-0.12, 0.12 * sw, -1];
        } else if (m === 'home' || m === 'enable') {
          const b = Math.sin(p * Math.PI);
          targetJ[2] -= 0.22 * b; targetJ[3] += 0.44 * b; targetJ[4] -= 0.22 * b;
          targetJ[12] += 0.22 * b; targetJ[13] -= 0.44 * b; targetJ[14] += 0.22 * b;
          targetJ[5] -= 0.18 * b;
        }

        // Smooth interpolation for lifelike joint motion
        const alpha = Math.min(1, dt * 14);
        for (let i = 0; i < 15; i++) {
          sp.curJoints[i] += (targetJ[i] - sp.curJoints[i]) * alpha;
        }
        for (let i = 0; i < 3; i++) {
          sp.curGravity[i] += (targetG[i] - sp.curGravity[i]) * alpha;
        }
        this.duck.pose(this.duck.actual, sp.curJoints, sp.curGravity, sp.yaw + yawDelta);
      }
      this.animTimer = requestAnimationFrame(anim);
    };
    this.animTimer = requestAnimationFrame(anim);
  }

  renderTelemetry(dl, cars) {
    const badge = $('dsReadyBadge');
    if (badge) {
      if (dl.connected) {
        badge.textContent = dl.policy_enabled ? '实机在线 · 策略运行中' : (dl.homed ? '实机在线 · HOME 待命' : '实机已连 · 待回 HOME');
        badge.className = 'badge ok';
      } else if (dl.enabled) {
        badge.textContent = '正在连接机械鸭…';
        badge.className = 'badge warn';
      } else {
        badge.textContent = '3D 演示模式';
        badge.className = 'badge';
      }
    }
    const poseTxt = $('dsPoseTxt');
    if (poseTxt) {
      if (dl.connected) {
        poseTxt.textContent = `${dl.servos_ok || 0}/${dl.servos_total || 15} 舵机 · ${dl.volts != null ? dl.volts.toFixed(2) + 'V' : '—'} · ${dl.max_temp_c != null ? dl.max_temp_c.toFixed(1) + '°C' : '—'}`;
      } else {
        poseTxt.textContent = this.simPose.label ? `3D 预览：${this.simPose.label}` : 'HOME 实时数字孪生 · 拖拽可旋转';
      }
    }
    const linkBtn = $('dsLinkToggle'), linkIn = $('dsLinkUrl');
    if (linkBtn) linkBtn.textContent = dl.enabled ? '断开' : '连接实机';
    if (linkIn && document.activeElement !== linkIn && dl.url) linkIn.value = dl.url;

    const setT = (id, v) => { const el = $(id); if (el) el.textContent = v; };
    setT('dsMetVolts', dl.volts != null ? dl.volts.toFixed(2) + ' V' : '—');
    setT('dsMetTemp', dl.max_temp_c != null ? dl.max_temp_c.toFixed(1) + ' °C' : '—');
    setT('dsMetImu', (dl.imu_roll != null && dl.imu_pitch != null) ? `${dl.imu_roll.toFixed(0)}° / ${dl.imu_pitch.toFixed(0)}°` : '—');
    setT('dsMetTof', dl.tof_near_mm != null ? dl.tof_near_mm + ' mm' : '—');

    const aiBtn = $('dsAiToggle'), aiSub = $('dsAiSub');
    if (aiBtn) aiBtn.textContent = dl.ai_running ? '停止 AI 语音' : '启动豆包 AI';
    if (aiSub) {
      const parts = [];
      if (dl.ai_last_user) parts.push('问：' + dl.ai_last_user);
      if (dl.ai_last_assistant) parts.push('鸭：' + dl.ai_last_assistant);
      aiSub.textContent = parts.length ? parts.join('  |  ') : (dl.ai_running ? '正在聆听语音对话…' : '点击按钮开启豆包实时语音互动');
    }

    if ((dl.skills && dl.skills.length) || (dl.expressions && dl.expressions.length)) {
      this.buildActions(dl.skills, dl.expressions);
    }

    // Live linked vehicles (ROS car + RC car from DriveCore)
    const byId = {};
    for (const c of cars) byId[c.id] = c;
    for (const [id, pfx] of [['ros_car', 'dsRos'], ['rc_car', 'dsRc']]) {
      const c = byId[id];
      const st = $(pfx + 'State');
      if (c && c.online) {
        if (st) { st.textContent = c.state || '在线'; st.className = 'badge ok'; }
        setT(pfx + 'Speed', Number(c.v || 0).toFixed(2));
        setT(pfx + 'Bat', c.battery != null ? Math.round(c.battery) + '%' : '—');
        setT(pfx + 'Pos', `(${Number(c.x || 0).toFixed(1)}, ${Number(c.y || 0).toFixed(1)})m`);
      } else {
        if (st) { st.textContent = '离线'; st.className = 'badge'; }
        setT(pfx + 'Speed', '0.00');
        setT(pfx + 'Bat', '—');
        setT(pfx + 'Pos', '—');
      }
    }
  }
}

const studio = new DuckStudioApp();
window.__duckStudio = studio;
const viewDuckEl = document.getElementById('viewDuck');
if (viewDuckEl && !viewDuckEl.hidden) {
  studio.setVisible(true);
}
export { studio };
