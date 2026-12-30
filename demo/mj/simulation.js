// One worker owns physics and inference. Commands are applied between control steps.
import { loadEngine, meshData } from './engine.js';
import { rotation, product, halfExtent } from './controller.js';
import { Pickup, example } from './task.js';
let engine,
  task,
  message,
  messageUntil = 0,
  axes = false,
  hidden = false;
const queue = [];
const random = (lo, hi) => lo + (hi - lo) * Math.random();
const inRange = (v, a, b) => v >= a - 1e-7 && v <= b + 1e-7;
function note(text) {
  message = text;
  messageUntil = performance.now() + 2000;
}
function adjust(p, q, { axis, direction }, onTable) {
  const xyz = 'xyz'.indexOf(axis);
  if (xyz !== -1) p[xyz] += direction * 0.03;
  else {
    const i = ['roll', 'pitch', 'yaw'].indexOf(axis);
    const dq = rotation(i, (direction * Math.PI) / (onTable && i !== 2 ? 2 : 12));
    q = i === 2 ? product(dq, q) : product(q, dq);
    q = q.map((v) => v / Math.hypot(...q));
  }
  return [p, q];
}
function command(cmd) {
  messageUntil = 0;
  const t = task,
    { placement, editing } = t;
  switch (cmd.command) {
    case 'axes':
      axes = !axes;
      return;
    case 'pause':
      if (!editing && !t.ended) t.paused = !t.paused;
      return;
    case 'reset':
      t.draw();
      return;
    case 'speed':
      if (['0', 'stage4', '70', '120'].includes(cmd.value))
        t.draw(cmd.value, placement.sample?.id ?? example);
      return;
    case 'sample':
      if (t.profile !== '0') t.draw(t.profile, cmd.value, editing);
      return;
    case 'auto':
      if (!t.travel || t.ended) {
        t.auto = Boolean(cmd.value);
        t.autoSince = t.steps;
      }
      return;
    case 'setup':
      t.reset(placement, true);
      return;
    case 'start':
      if (editing || t.ended) t.reset(placement);
      return;
    case 'randomize_object':
      if (editing) {
        if (t.profile === '0')
          t.reset(
            { x: random(0.42, 0.5), y: random(-0.1, 0.15), q: rotation(2, random(-Math.PI, Math.PI)) },
            true,
          );
        else t.draw(t.profile, null, true);
      }
      return;
  }
  if (editing && cmd.subject === 'object') {
    const [[x, y], q] = adjust([placement.x, placement.y, 0], placement.q, cmd, true);
    const c = engine.c.isaac;
    const [dx, dy] = halfExtent(q);
    const limit = c.beltSize[1] / 2 - c.edge - dx;
    if (
      inRange(x, ...c.xRange) &&
      Math.abs(x - c.beltCenter[0]) <= limit &&
      (t.speed ? inRange(y, c.yRange[0], c.yRange[1] - c.endMargin - dy) : inRange(y, -0.1, 0.15))
    )
      t.reset({ x, y, q, sample: placement.sample, edited: true }, true);
    else note('Parcel at the edge of the starting area.');
    return;
  }
  if (!t.canChange || (cmd.command !== 'next' && cmd.subject !== 'goal')) return;
  const [p, q] =
    cmd.command === 'next'
      ? [
          [random(0.31, 0.45), random(0.06, 0.29), random(1.11, 1.32)],
          product(rotation(2, random(-0.55, 0.55)), placement.q),
        ]
      : adjust(t.goal.slice(), t.rot, cmd, false);
  if (
    !inRange(p[0], 0.24, 0.52) ||
    !inRange(p[1], -0.14, 0.4) ||
    !inRange(p[2], 1.01, 1.42) ||
    Math.hypot(p[0], p[1]) > 0.57
  ) {
    note('Outside the target region. Move back toward the robot.');
    return;
  }
  t.auto = false;
  t.goal = p;
  t.rot = q;
  t.stable = 0;
  t.count++;
}
function frame(changed = false) {
  const { d } = engine;
  const state = task.state();
  const messages = {
    intercept: 'The hand is tracking the moving parcel.',
    grasping: 'The fingers are closing around the parcel.',
    tracking: 'The hand is moving toward the green target.',
    reached: state.auto
      ? 'Grasp stable. Moving to the side table.'
      : 'Use the controls to change the green target.',
    carry: 'Carrying the parcel to the tray on the side table.',
    release: 'Opening the hand over the tray.',
    placed: 'The parcel is resting in the tray. Run again or try a different speed.',
    failed: task.problem || 'The parcel was missed or dropped. Retry or change the start pose.',
    setup: 'Use W A S D to position the parcel, then press Enter.',
    paused: state.can_next ? 'Adjust the target, then resume.' : 'Resume to continue the simulation.',
  };
  state.axes_visible = axes;
  state.message = performance.now() < messageUntil ? message : messages[state.phase];
  const positions = new Float32Array(d.geom_xpos),
    matrices = new Float32Array(d.geom_xmat);
  postMessage({ state, changed, positions, matrices }, [positions.buffer, matrices.buffer]);
}

let due = 0;
function fail(e) {
  postMessage({ error: String(e.message || e) });
}
async function tick() {
  try {
    const changed = queue.length > 0;
    while (queue.length) command(queue.shift());
    const running = !hidden && task.running;
    if (running) await task.step();
    if (running || changed || performance.now() < messageUntil + 70) frame(changed);
    const now = performance.now();
    due = running ? Math.max(due + 1000 / 60, now) : now + 33;
    setTimeout(tick, Math.max(0, due - now));
  } catch (error) {
    fail(error);
  }
}
onmessage = ({ data }) => {
  if ('hidden' in data) hidden = data.hidden;
  else if (data.command) queue.push(data);
};
async function init() {
  engine = await loadEngine();
  task = new Pickup(engine);
  const meshes = meshData(engine.m, engine.c);
  postMessage(
    { meshes },
    meshes.flatMap((v) => [v.vertices.buffer, v.faces.buffer]),
  );
  frame();
  due = performance.now();
  tick();
}
init().catch(fail);
