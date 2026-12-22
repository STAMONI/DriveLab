/* Action panel: one button per action the robot already has.
 *
 * There is no new capability here. Every button sends the same one-shot IPC
 * the pad's own A / X / LB / RB / D-pad-down presses send (`robot.do`), plus
 * `robot.head` / `robot.mouth` for the two continuous controls that carry no
 * velocity. `robotd` stays the authority: it refuses a press when the policy
 * is not driving or the robot is still homing, and its reason is what the
 * panel shows. Nothing here enables the policy, homes the robot, or replays a
 * refused press.
 *
 * The list itself comes from `robot.skills`, so the buttons are whatever this
 * firmware actually installed — not a hard-coded menu that drifts from it.
 */

export const SKILL_LABEL = {
  ground_pick: '低头捡物', roulade: '前滚翻', kick_left: '左脚踢球', kick_right: '右脚踢球',
  sit_toggle: '坐下 / 站起', play_dead: '装死', roller_stand: '滑轮起身',
  roller_standup: '滑轮起身', roller_crouch: '滑轮蹲下', roller_spin: '滑轮原地转',
  roller_swizzle: '滑轮滑行', stand_test: '起身测试', flamingo: '单脚独立',
};
export const SKILL_HINT = {
  ground_pick: '内置捡物：走固件自己的相位流程，结束后回到行走模型',
  roulade: '现成前滚翻模型，约 3 秒；按住本体手柄可连续翻滚',
  kick_left: '0.5 秒单次左踢，完成后回到行走模型',
  kick_right: '0.5 秒单次右踢，完成后回到行走模型',
  sit_toggle: '在坐姿与站姿之间切换；坐姿是保持状态，不是一次模型动作',
  play_dead: '装死约 5 秒后回行走；需要策略已启用且未坐着',
  roller_stand: '仅滑轮模式、IMU 确认倒地时有效；Start 可取消',
};
// robotd answers some refusals in English. Show the operator the instruction,
// not the wire text; anything unmapped is passed through unchanged.
const REASON_ZH = {
  'the policy is not driving — press Start on the pad': '策略未启用：先按 Start 回 HOME，再按 Start 进入保持',
  'the robot is still going to its home pose; try again in a moment': '鸭子正在回 HOME，请稍后再点',
};
const reasonText = reason => REASON_ZH[reason] || reason;

function motionReady(s) {
  const b = s?.bus || {}, n = b.native || {};
  return s?.service_sample_fresh === true && b.mode === 'motion' && b.phase === 'control'
    && b.homed === true && b.policy_enabled === true && n.imu_ready === true
    && n.torque_state_confirmed === true && !b.torque_off_pending;
}

export class ActionPanel {
  constructor(cfg, root) {
    this.cfg = cfg; this.root = root;
    this.client = crypto.randomUUID().replaceAll('-', '');
    this.seq = 0; this.s = null; this.catalog = null;
    this.loading = false; this.requested = false; this.busy = null;
    this.offline = false; this.replay = false; this.painted = null;
    this.buttons = [];
    this.skillsRoot = root.querySelector('#action-skills');
    this.expressionsRoot = root.querySelector('#action-expressions');
    this.feedbackEl = root.querySelector('#action-feedback');
    this.status = root.querySelector('#action-status');
    this.skillCount = root.querySelector('#action-skill-count');
    this.expressionCount = root.querySelector('#action-expression-count');
    root.querySelector('#action-refresh').onclick = () => this.refresh();
    this.skillsRoot.addEventListener('click', e => this.pick(e));
    this.expressionsRoot.addEventListener('click', e => this.pick(e));
  }

  async post(command) {
    const payload = { ...command, client: this.client, seq: ++this.seq };
    const response = await fetch('/api/control', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Control-Token': this.cfg.control_token },
      body: JSON.stringify(payload),
      signal: AbortSignal.timeout(12000),
    });
    const result = await response.json();
    if (!response.ok) throw Error(result.error || '动作请求失败');
    return result;
  }

  feedback(message, level = '') {
    this.feedbackEl.textContent = message;
    this.feedbackEl.className = 'panel-note service-job' + (level ? ' ' + level : '');
  }

  render(s, options = {}) {
    this.s = s; this.replay = !!options.replay; this.offline = !!options.offline;
    if (this.catalog === null && !this.requested && !this.replay && !this.offline && s?.control?.connected === true) {
      this.requested = true;
      this.refresh();
    }
    this.paint();
  }

  paint() {
    const ready = motionReady(this.s);
    const locked = this.loading || !!this.busy || this.offline || this.replay;
    const [text, tone] = this.badge();
    // Snapshots arrive many times a second; only touch the DOM when something
    // the panel shows actually changed.
    const states = this.buttons.map(button => button.dataset.kind === 'emotion' ? true : this.known(button.dataset.key));
    const key = [ready, locked, text, ...states].join('|');
    if (key === this.painted) return;
    this.painted = key;
    this.buttons.forEach((button, index) => {
      // Availability is read from the live robot on every render: a model can
      // be swapped while the page is open, and a stale button that lies about
      // it is worse than a disabled one.
      button.dataset.known = String(states[index]);
      button.disabled = locked || !ready || !states[index];
    });
    this.status.textContent = text;
    this.status.className = 'badge ' + tone;
  }

  badge() {
    if (this.replay) return ['回放', 'neutral'];
    if (this.offline) return ['本地后端断开', 'bad'];
    if (this.loading) return ['读取动作清单', 'neutral'];
    const s = this.s;
    if (!s) return ['等待数据', 'neutral'];
    if (s.control?.connected !== true) return ['SSH 未连接', 'neutral'];
    const b = s.bus || {}, n = b.native || {};
    if (b.mode !== 'motion') return ['不是运动模式', 'warn'];
    if (b.homed !== true) return ['先按 Start 回 HOME', 'warn'];
    if (b.policy_enabled !== true) return ['再按 Start 进入保持', 'warn'];
    if (n.imu_ready !== true || n.torque_state_confirmed !== true) return ['等待 IMU / 力矩就绪', 'neutral'];
    if (b.torque_off_pending) return ['正在卸力', 'warn'];
    if (this.busy) return ['执行中：' + this.busy, 'neutral'];
    return ['就绪', 'ok'];
  }

  known(name) {
    const c = this.s?.capabilities || {};
    if (name === 'ground_pick') return typeof c.ground_pick === 'string';
    if (name === 'sit_toggle') return typeof c.sitstand === 'string';
    return Array.isArray(c.skills) ? c.skills.includes(name) : true;
  }

  build() {
    const catalog = this.catalog || {};
    this.buttons = [];
    this.skillsRoot.replaceChildren();
    this.expressionsRoot.replaceChildren();
    const skills = [];
    for (const name of catalog.built_in || []) if (!skills.includes(name)) skills.push(name);
    for (const row of catalog.skills || []) if (row?.name && !skills.includes(row.name)) skills.push(row.name);
    const durations = new Map((catalog.skills || []).map(row => [row.name, row.duration]));
    if (!skills.length) this.skillsRoot.textContent = '固件未提供可执行动作清单';
    for (const name of skills) {
      const seconds = durations.get(name);
      const hint = [SKILL_HINT[name], Number.isFinite(seconds) && seconds > 0 ? '动作时长 ' + seconds + ' 秒' : '']
        .filter(Boolean).join(' · ') || '调用固件现有的 robot.do，不新增动作';
      this.skillsRoot.append(this.button(name, SKILL_LABEL[name] || name, hint, 'skill', this.known(name)));
    }
    const expressions = Array.isArray(catalog.expressions) ? catalog.expressions : [];
    if (!expressions.length) this.expressionsRoot.textContent = '固件未提供官方表情清单（需要支持表情的 robotd）';
    for (const row of expressions) {
      if (!row?.name) continue;
      const hint = [row.meaning, row.silent ? '静音动作' : '带官方音效'].filter(Boolean).join(' · ');
      this.expressionsRoot.append(this.button(row.skill || 'emotion_' + row.name, row.label || row.name, hint, 'emotion', true));
    }
    if (this.skillCount) this.skillCount.textContent = String(skills.length);
    if (this.expressionCount) this.expressionCount.textContent = String(expressions.length);
    this.painted = null;  // new buttons start enabled; paint() must not skip them
    this.paint();
  }

  button(key, label, hint, kind, known) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'button action-button';
    button.textContent = label;
    button.title = hint;
    button.dataset.key = key;
    button.dataset.kind = kind;
    button.dataset.known = String(known);
    this.buttons.push(button);
    return button;
  }

  pick(event) {
    const button = event.target.closest('button[data-key]');
    if (button && !button.disabled) this.run(button.dataset.key, button.textContent);
  }

  async refresh() {
    if (this.loading) return;
    this.loading = true; this.paint();
    try {
      const result = await this.post({ action: 'catalog' });
      this.catalog = result.catalog || {};
      this.feedback(result.catalog ? '已读取机器人当前安装的动作与官方表情' : '机器人未返回动作清单', '');
      this.build();
    } catch (e) {
      this.feedback(e.message, 'error');
      this.requested = false;
    } finally {
      this.loading = false; this.paint();
    }
  }

  async run(key, label) {
    if (this.busy) return;
    this.busy = label;
    this.feedback('正在下发：' + label);
    this.paint();
    try {
      const result = await this.post({ action: 'action', intent: { method: 'robot.do', params: { skill: key } } });
      const inner = result.result || {};
      if (inner.request_id) this.feedback('官方表情已开始播放：' + label, 'completed');
      else if (inner.status === 'accepted') this.feedback('机器人已接受：' + label + '（回执不等于动作完成，请看画面与 3D 视图）', 'completed');
      else this.feedback('机器人已接受：' + label, 'completed');
    } catch (e) {
      this.feedback(reasonText(e.message), 'error');
    } finally {
      this.busy = null; this.paint();
    }
  }
}