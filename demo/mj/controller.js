// Isaac uses w,x,y,z. All vectors are in metres and radians in a Z-up world.
export const size = [0.12, 0.055, 0.06];
const add = (a, b) => a.map((v, i) => v + b[i]);
const sub = (a, b) => a.map((v, i) => v - b[i]);
const mul = (a, x) => a.map((v) => v * x);
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const inv = ([w, x, y, z]) => [w, -x, -y, -z];
const part = (a, i, n = 3) => Array.from(a.subarray(n * i, n * (i + 1)));
const corners = [
  [1, 1, 1],
  [1, 1, -1],
  [-1, -1, 1],
  [-1, -1, -1],
].map((p) => p.map((v, i) => (v * size[i]) / 2));
export function product([a, b, c, d], [w, x, y, z]) {
  return [
    a * w - b * x - c * y - d * z,
    a * x + b * w + c * z - d * y,
    a * y - b * z + c * w + d * x,
    a * z + b * y - c * x + d * w,
  ];
}
function turn(q, v) {
  const a = q.slice(1),
    t = mul(cross(a, v), 2);
  return add(v, add(mul(t, q[0]), cross(a, t)));
}
export function rotation(axis, angle) {
  const v = [0, 0, 0];
  v[axis] = Math.sin(angle / 2);
  return [Math.cos(angle / 2), ...v];
}
export function halfExtent(q) {
  return [0, 1, 2].map((i) =>
    size.reduce(
      (s, n, j) =>
        s +
        Math.abs(
          turn(
            q,
            [0, 1, 2].map((k) => (j === k ? n / 2 : 0)),
          )[i],
        ),
      0,
    ),
  );
}
export const distance = (a, b) => Math.hypot(...sub(a, b));
export const degrees = (a, b) =>
  (360 / Math.PI) * Math.acos(Math.min(1, Math.abs(a.reduce((s, v, i) => s + v * b[i], 0))));
export function keypointError(p, q, g, r) {
  return Math.max(...corners.map((v) => distance(add(p, turn(q, v)), add(g, turn(r, v)))));
}

// Discrete braking reserve from DynaMimic motion_control.acceleration_limited_targets.
function limit(pos, vel, target, speed, acc, low, high, dt) {
  const dv = acc * dt;
  function stop(length) {
    const n = 2 * acc * Math.max(0, length);
    return Math.min(speed, n / (Math.sqrt(dv * dv + n) + dv));
  }
  const err = target - pos;
  const next = clamp(
    clamp(Math.sign(err) * stop(Math.abs(err)), vel - dv, vel + dv),
    -stop(pos - low),
    stop(high - pos),
  );
  return [pos + next * dt, next];
}

export class Controller {
  constructor(mj, m, d, c) {
    Object.assign(this, { mj, m, d, c });
    this.velocityBuffer = new mj.DoubleBuffer(6);
    this.dt = 1 / c.hz;
  }
  reset(p, q, speed = 0, sample = null) {
    const { mj, m, d, c } = this;
    mj.mj_resetData(m, d);
    d.qpos.set(c.qpos);
    d.ctrl.set(c.ctrl);
    d.qpos.set([...p, ...q], c.boxPos);
    this.speed = speed;
    d.qvel[c.boxVel + 1] = -speed;
    d.qvel[c.beltVel] = speed;
    this.fraction = (d.ctrl[c.act[9]] - c.hand_motion_open[0]) / c.hand_motion_span[0];
    this.sensorEnabled = Boolean(sample);
    this.sensed = null;
    if (sample) {
      d.mocap_pos.set(sample.root.slice(0, 3));
      d.mocap_quat.set(sample.root.slice(3));
      d.qpos.set(sample.joints, 0);
      for (let i = 0; i < sample.joints.length; i++) d.ctrl[c.jointToAct[i]] = sample.joints[i];
      this.fraction = sample.opening;
    }
    this.rate = 0;
    this.velocity = Array(16).fill(0);
    this.history = Array(6).fill(0);
    mj.mj_forward(m, d);
  }
  // Match Stage 4's sample-and-hold pose sensor and velocity estimate.
  // Positions and sizes are noise-free in the browser.
  sense(p, q) {
    const { c, d } = this;
    const tick = Math.round(d.time * c.hz);
    const prev = this.sensed;
    if (prev && tick - prev.tick < c.isaac.sensorPeriod) return prev;
    let twist = Array(6).fill(0);
    if (prev) {
      const dt = (tick - prev.tick) / c.hz;
      let delta = product(q, inv(prev.q));
      if (delta[0] < 0) delta = mul(delta, -1);
      const v = delta.slice(1),
        n = Math.hypot(...v);
      const w = mul(v, (2 * Math.atan2(n, delta[0])) / Math.max(n, 1e-12));
      const measured = mul([...sub(p, prev.p), ...w], 1 / dt);
      twist = add(prev.twist, mul(sub(measured, prev.twist), c.isaac.filterAlpha));
      this.history = prev.twist;
    }
    return (this.sensed = { p, q, twist, tick });
  }
  observe(goal, rot, active) {
    const { mj, m, d, c } = this;
    const [a, b, e, f, obj] = c.bodies;
    const pos = (i) => part(d.xpos, i),
      quat = (i) => part(d.xquat, i, 4);
    const point = (id, n) => add(pos(id), turn(quat(id), c.hand_task_pos_offsets_local[n]));
    const palm = point(a, 0);
    const pq = quat(a);
    const worldToPalm = (v) => turn(inv(pq), v);
    let p = pos(obj),
      q = quat(obj);
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY.value, a, this.velocityBuffer, 0);
    const v = Array.from(this.velocityBuffer.GetView());
    const w = v.slice(0, 3),
      linear = add(v.slice(3), cross(w, turn(pq, c.hand_task_pos_offsets_local[0])));
    let twist;
    if (this.sensorEnabled) ({ p, q, twist } = this.sense(p, q));
    else
      twist = [
        ...d.qvel.subarray(c.boxVel, c.boxVel + 3),
        ...turn(q, Array.from(d.qvel.subarray(c.boxVel + 3, c.boxVel + 6))),
      ];
    const lin = twist.slice(0, 3),
      spin = twist.slice(3);
    const pts = corners.map((v) => add(p, turn(q, v)));
    const obs = new Float32Array([
      ...c.qids.map((i) => d.qpos[i]),
      ...c.qids.map((i) => d.qvel[i]),
      ...c.act.map((i) => d.ctrl[i]),
      ...palm,
      ...pq,
      ...product(inv(pq), q),
      ...worldToPalm(sub(lin, linear)),
      ...worldToPalm(sub(spin, w)),
      ...[b, e, f].flatMap((i, n) => worldToPalm(sub(point(i, n + 1), palm))),
      ...pts.flatMap((v) => worldToPalm(sub(v, palm))),
      ...pts.flatMap((v) => worldToPalm(sub(add(v, mul(lin, 0.25)), palm))),
      ...size.map((v) => v / 0.04),
      0.25,
      ...pts.flatMap((v, i) => worldToPalm(sub(v, add(goal, turn(rot, corners[i]))))),
      ...this.velocity,
      ...c.dom_shape_features[0],
      ...worldToPalm(lin),
      ...worldToPalm(spin),
      ...worldToPalm(this.history.slice(0, 3)),
      ...worldToPalm(this.history.slice(3)),
      Number(active),
    ]);
    if (!this.sensorEnabled) this.history = twist;
    if (obs.length !== 149 || !obs.every(Number.isFinite)) throw Error('Invalid policy observation');
    return obs;
  }
  advance(action) {
    const { mj, m, d, c, dt } = this;
    if (action.length !== 10 || !action.every(Number.isFinite)) throw Error('Invalid policy action');
    for (let i = 0; i < 9; i++) {
      const a = clamp(action[i], -1, 1),
        index = c.act[i];
      const target =
        c.body_action_reference[i] +
        a * (a >= 0 ? c.body_arm_action_scale_pos : c.body_arm_action_scale_neg)[i];
      [d.ctrl[index], this.velocity[i]] = limit(
        d.ctrl[index],
        this.velocity[i],
        target,
        c.motion_velocity_limits[i],
        c.motion_acceleration_limits[i],
        c.body_motion_lower[i],
        c.body_motion_upper[i],
        dt,
      );
    }
    [this.fraction, this.rate] = limit(
      this.fraction,
      this.rate,
      clamp((action[9] + 1) / 2, 0, 1),
      c.hand_fraction_max_velocity[0],
      c.hand_fraction_max_acceleration[0],
      0,
      1,
      dt,
    );
    for (let j = 0; j < 7; j++) {
      d.ctrl[c.act[9 + j]] = c.hand_motion_open[j] + this.fraction * c.hand_motion_span[j];
      this.velocity[9 + j] = this.rate * c.hand_motion_span[j];
    }
    const before = d.time;
    for (let i = 0; i < c.substeps; i++) {
      // Recenter only the slide. Friction carries the free parcel, never a pose constraint.
      d.qpos[c.beltPos] = 0;
      d.qvel[c.beltVel] = this.speed;
      mj.mj_step(m, d);
    }
    mj.mj_forward(m, d);
    if (Math.abs(d.time - before - dt) > 1e-7 || !d.qpos.every(Number.isFinite))
      throw Error('Simulation diverged. Reload to restart.');
  }
  contact() {
    let thumb = false,
      fingers = false;
    const { d, c } = this;
    this.handContact = this.trayContact = false;
    const list = d.contact;
    for (let i = 0; i < d.ncon; i++) {
      const contact = list.get(i);
      const a = contact.geom1,
        b = contact.geom2;
      const name = c.ids[a === c.box ? b : b === c.box ? a : -1] || '';
      this.handContact ||= name.includes('left_hand_');
      this.trayContact ||= (a === c.box && b === c.tray) || (b === c.box && a === c.tray);
      thumb ||= name.includes('left_hand_thumb');
      fingers ||= /left_hand_(index|middle)/.test(name);
      contact.delete?.();
    }
    list.delete?.();
    return thumb && fingers;
  }
}
