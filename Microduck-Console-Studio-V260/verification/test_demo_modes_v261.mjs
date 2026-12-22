// Demo sequence ordering, skip rules and the stop path. No DOM, no robot.
import assert from 'node:assert';
import {DEMO_MODES, runMode, DemoStopped, stepIntent} from '../static/demo-modes.js';

const collect = () => {
  const sent = [];
  return {sent, send: async intent => { sent.push(intent); }};
};

{
  const {sent, send} = collect();
  const waits = [];
  const mode = DEMO_MODES.find(m => m.id === 'greet');
  const result = await runMode(mode, {send, wait: async ms => { waits.push(ms); }});
  assert.deepEqual(sent.slice(0, -1).map(i => i.params.skill), ['emotion_yes', 'emotion_curious', 'emotion_excited']);
  assert.deepEqual(sent.at(-1), {method: 'robot.move', params: {vx: 0, vy: 0, vyaw: 0}});
  assert.deepEqual(waits, [2800, 3200, 3600]);
  assert.equal(result.ran, 3);
  assert.deepEqual(result.skipped, []);
}

{
  // A firmware without play_dead still runs the rest of the show.
  const {sent, send} = collect();
  const mode = DEMO_MODES.find(m => m.id === 'trick');
  const result = await runMode(mode, {
    send, wait: async () => {},
    available: skill => skill !== 'play_dead',
  });
  assert.deepEqual(sent.slice(0, -1).map(i => i.params.skill),
    ['emotion_excited', 'roulade', 'emotion_laugh']);
  assert.deepEqual(result.skipped, ['play_dead']);
  assert.equal(result.ran, 3);
}

{
  // Stopping mid-way must reject, and must still zero the velocity.
  const {sent, send} = collect();
  const controller = new AbortController();
  const mode = DEMO_MODES.find(m => m.id === 'sit');
  const run = runMode(mode, {
    send, signal: controller.signal,
    wait: (ms, signal) => new Promise((resolve, reject) => {
      const timer = setTimeout(resolve, 0);
      signal?.addEventListener('abort', () => { clearTimeout(timer); reject(new DemoStopped('已停止')); }, {once: true});
    }),
  });
  controller.abort();
  await assert.rejects(run, DemoStopped);
  assert.deepEqual(sent.at(-1), {method: 'robot.move', params: {vx: 0, vy: 0, vyaw: 0}});
}

{
  // A custom catalog can rename the silent expression route.
  const {sent, send} = collect();
  await runMode({id: 'one', steps: [{emotion: 'no', wait: 0}]}, {
    send, wait: async () => {}, emotionSkill: name => 'emotion_silent_' + name,
  });
  assert.equal(sent[0].params.skill, 'emotion_silent_no');
  assert.deepEqual(stepIntent({emotion: 'yes'}), {method: 'robot.do', params: {skill: 'emotion_yes'}});
}

console.log('demo modes OK');