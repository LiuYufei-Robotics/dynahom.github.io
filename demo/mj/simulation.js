// One worker owns physics and inference. Commands are applied between control steps.
import { loadEngine, meshData } from './engine.js?rev=2';
import { rotation, product, halfExtent } from './controller.js?rev=2';
import { Pickup, example } from './task.js?rev=2';
let engine,
  task,
  message,
  messageUntil = 0,
  axes = false,
  hidden = true;
const params = new URLSearchParams(self.demoBundle?.search ?? self.location.search);
const mode = params.get('scene') || 'single';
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
      t.draw(t.profile, null, false, cmd.projection);
      return;
    case 'speed':
      if (
        (mode === 'dual'
          ? ['stage4', '120', '240', '360']
          : mode === 'single'
            ? ['stage4', '0', '70', '120']
            : []
        ).includes(cmd.value)
      )
        t.draw(cmd.value, placement.sample?.id ?? example, false, cmd.projection);
      return;
    case 'replay':
      t.reset(placement);
      return;
    case 'sample':
      if (mode !== 'single' || t.profile !== '0') t.draw(t.profile, cmd.value, editing);
      return;
    case 'auto':
      if (mode === 'single') {
        t.auto = Boolean(cmd.value);
        t.goalSince = t.steps;
        t.stable = 0;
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
        if (mode === 'single' && t.profile === '0')
          t.reset(
            { x: random(0.42, 0.5), y: random(-0.1, 0.15), q: rotation(2, random(-Math.PI, Math.PI)) },
            true,
          );
        else t.draw(t.profile, null, true, cmd.projection);
      }
      return;
  }
  if (editing && cmd.subject === 'object') {
    const [[x, y], q] = adjust([placement.x, placement.y, 0], placement.q, cmd, true);
    const c = engine.c.isaac;
    const [dx, dy] = halfExtent(q, engine.c.size);
    if (mode !== 'single') {
      const inside =
        mode === 'dual'
          ? Math.abs(x - 0.45) + dx < 0.285 && inRange(y, 0.18, 2.55 - dy)
          : inRange(x, 0.165 + dx, 1.355 - dx) && inRange(y, -1.985 + dy, 1.985 - dy);
      if (inside) t.reset({ ...placement, x, y, q, edited: true }, true);
      else note('Object at the edge of the starting area.');
      return;
    }
    const limit = c.beltSize[1] / 2 - c.edge - dx;
    if (
      inRange(x, ...c.xRange) &&
      Math.abs(x - c.beltCenter[0]) <= limit &&
      (t.speed ? inRange(y, c.yRange[0], c.yRange[1] - c.endMargin - dy) : inRange(y, -0.1, 0.15))
    )
      t.reset({ x, y, q, sample: placement.sample, edited: true }, true);
    else note('Object at the edge of the starting area.');
    return;
  }
  if (!t.canChange || (cmd.command !== 'next' && cmd.subject !== 'goal')) return;
  if (cmd.command === 'next') {
    if (mode === 'dual') t.setGoal([random(0.33, 0.46), random(-0.17, 0.17), random(1.17, 1.36)], t.rot);
    else t.randomGoal();
    return;
  }
  if (mode !== 'single') {
    const dual = mode === 'dual';
    if (dual && !'xyz'.includes(cmd.axis)) return;
    const [p, q] = adjust(t.goal.slice(), t.rot.slice(), cmd, false);
    const limits = dual
      ? [
          [0.24, 0.57],
          [-0.38, 0.38],
          [1.09, 1.5],
        ]
      : [
          [0.23, 0.55],
          [-0.2, 0.43],
          [1.02, 1.42],
        ];
    // A sampled Panda goal can start outside the manual controls' workspace.
    // Allow rotations and moves back inside without extending it any farther.
    if (mode === 'franka') {
      for (const [i, [lo, hi]] of limits.entries())
        limits[i] = [Math.min(lo, t.goal[i]), Math.max(hi, t.goal[i])];
    }
    if (!p.every((v, i) => inRange(v, ...limits[i])))
      return note('Outside the target region. Move back toward the robot.');
    t.setGoal(p, q);
    return;
  }
  const [p, q] = adjust(t.goal.slice(), t.rot, cmd, false);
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
  t.setGoal(p, q);
}
function frame(changed = false) {
  const { d } = engine;
  const state = task.state();
  const messages = {
    intercept: 'The hand is tracking the moving parcel.',
    grasping: 'The fingers are closing around the parcel.',
    tracking: 'The hand is moving toward the green target.',
    reached: state.auto
      ? 'Holding steady. A new target will appear shortly.'
      : 'Use the controls to change the green target.',
    failed: 'The object was missed or dropped. Retry or change the start pose.',
    setup: 'Use W A S D to position the parcel, then press Enter.',
    paused: state.can_next ? 'Adjust the target, then resume.' : 'Resume to continue the simulation.',
  };
  if (mode !== 'single') {
    messages.intercept =
      mode === 'franka'
        ? engine.ctl.waiting
          ? 'Waiting for the object to enter the grasp area.'
          : 'The gripper is tracking the incoming object.'
        : mode === 'desktop'
          ? 'The hand is tracking the incoming object.'
          : 'Both hands are approaching the moving parcel.';
    messages.grasping =
      mode === 'dual'
        ? 'Both hands are closing around the parcel.'
        : mode === 'franka'
          ? 'The parallel jaws are closing.'
          : 'The three fingers are closing around the parcel.';
    messages.tracking =
      mode === 'dual'
        ? 'Both hands are moving the box to the target.'
        : 'The gripper is tracking the green target.';
    if (mode === 'franka' && engine.c.object.family === 'round') {
      messages.tracking = 'The gripper is tracking the center of the round object.';
    }
    if (mode === 'dual') messages.reached = 'Move the target to guide both hands together.';
  }
  if (state.asset) {
    messages.setup = 'Move the object with W A S D, then press Enter to launch.';
    messages.grasping = 'The fingers are closing around the object.';
  }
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
    // Show the sampled pose and target together before Panda's first 40 ms step,
    // including resets, replays and launches selected from the dropdown.
    const showLaunch = mode === 'franka' && changed && task.steps === 0;
    if (running && !showLaunch) await task.step();
    if (running || changed || performance.now() < messageUntil + 70) frame(changed);
    const now = performance.now();
    due = running ? Math.max(due + 1000 / engine.c.hz, now) : now + 33;
    setTimeout(tick, Math.max(0, due - now));
  } catch (error) {
    fail(error);
  }
}
onmessage = ({ data }) => {
  if (data.ready) {
    frame();
    due = performance.now();
    tick();
    return;
  }
  if ('hidden' in data) hidden = data.hidden;
  else if (data.command) queue.push(data);
};
async function init() {
  engine = await loadEngine(mode, self.demoBundle?.files);
  const launchNumber = Number(params.get('start'));
  task = new Pickup(engine, launchNumber - 1);
  const meshes = meshData(engine.m, engine.c);
  // Older cached renderers still read base from the initial message.
  postMessage(
    { meshes, mode, size: engine.c.size, base: engine.c.base },
    meshes.flatMap((v) => [v.vertices.buffer, v.faces.buffer]),
  );
}
init().catch(fail);
