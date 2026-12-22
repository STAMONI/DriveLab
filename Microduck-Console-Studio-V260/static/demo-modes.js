/* Five scripted demo sequences for the show page.
 *
 * Every step is one of the intents the pad already sends (`robot.do`), so a
 * demo adds no capability. Waits are deliberately generous: `robotd` accepts a
 * skill and returns immediately, and a step that starts while the previous
 * model is still running is refused — so the script paces itself by the
 * longest time the previous action can take, not by its receipt.
 *
 * `runMode` is pure apart from the functions it is handed, so the ordering and
 * the stop path can be tested without a robot.
 */

export const DEMO_MODES = [
  {
    id: 'greet', name: '打个招呼', hint: '点头 · 好奇 · 兴奋',
    steps: [
      { emotion: 'yes', wait: 2800 },
      { emotion: 'curious', wait: 3200 },
      { emotion: 'excited', wait: 3600 },
    ],
  },
  {
    id: 'trick', name: '才艺表演', hint: '兴奋 · 前滚翻 · 大笑 · 装死',
    steps: [
      { emotion: 'excited', wait: 3200 },
      { skill: 'roulade', wait: 4200 },
      { emotion: 'laugh', wait: 3200 },
      { skill: 'play_dead', wait: 6500 },
    ],
  },
  {
    id: 'pick', name: '捡球小助手', hint: '好奇 · 低头捡物 · 点头',
    steps: [
      { emotion: 'curious', wait: 3200 },
      { skill: 'ground_pick', wait: 5600 },
      { emotion: 'yes', wait: 2800 },
    ],
  },
  {
    id: 'sit', name: '坐下休息', hint: '坐下 · 难过 · 思考 · 站起',
    steps: [
      { skill: 'sit_toggle', wait: 4200 },
      { emotion: 'sad', wait: 3400 },
      { emotion: 'curious', wait: 3200 },
      { skill: 'sit_toggle', wait: 4200 },
    ],
  },
  {
    id: 'kick', name: '踢球挑战', hint: '生气 · 左脚踢 · 右脚踢 · 不服气',
    steps: [
      { emotion: 'angry', wait: 3000 },
      { skill: 'kick_left', wait: 1600 },
      { skill: 'kick_right', wait: 1600 },
      { emotion: 'defiant', wait: 3200 },
    ],
  },
];

export class DemoStopped extends Error {}

export function stepIntent(step, emotionSkill = name => 'emotion_' + name) {
  if (step.skill) return { method: 'robot.do', params: { skill: step.skill } };
  return { method: 'robot.do', params: { skill: emotionSkill(step.emotion) } };
}

/** Run one mode. `send` is awaited, `wait` must reject when `signal` aborts. */
export async function runMode(mode, { send, wait, signal, available = () => true, emotionSkill, onStep = () => {} }) {
  const runnable = mode.steps.filter(step => !step.skill || available(step.skill));
  const skipped = mode.steps.filter(step => step.skill && !available(step.skill)).map(step => step.skill);
  try {
    for (let index = 0; index < runnable.length; index += 1) {
      if (signal?.aborted) throw new DemoStopped('已停止');
      const step = runnable[index];
      onStep({ index, total: runnable.length, step });
      await send(stepIntent(step, emotionSkill));
      if (step.wait) await wait(step.wait, signal);
    }
  } finally {
    // Never leave the duck walking or holding a stale intent after a stop.
    await send({ method: 'robot.move', params: { vx: 0, vy: 0, vyaw: 0 } }).catch(() => {});
  }
  return { ran: runnable.length, skipped };
}