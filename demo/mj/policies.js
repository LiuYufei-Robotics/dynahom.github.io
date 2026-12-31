// Controllers use Isaac world axes and wxyz quaternions. Commands are absolute
// PD setpoints. Only MuJoCo contacts can move the object after reset.
import {
  Controller,
  add,
  sub,
  mul,
  inv,
  turn,
  part,
  cross,
  swing,
  limit,
  clamp,
  product,
  distance,
} from './controller.js?rev=2';

function supports(ctl, left, right) {
  const { d, c } = ctl;
  const list = d.contact;
  let a = false,
    b = false;
  for (let i = 0; i < d.ncon; i++) {
    const contact = list.get(i);
    const end = c.box + (c.object?.parts.length ?? 1);
    const { geom1, geom2 } = contact;
    const id = geom1 >= c.box && geom1 < end ? geom2 : geom2 >= c.box && geom2 < end ? geom1 : -1;
    const name = c.ids[id] || '';
    a ||= name.includes(left);
    b ||= name.includes(right);
    contact.delete?.();
  }
  list.delete?.();
  ctl.handContact = a || b;
  return a && b;
}

export class DualController extends Controller {
  reset(p, q, speed, sample) {
    super.reset(p, q, speed, sample);
    this.fractions = sample.opening.slice();
    this.rates = [0, 0];
    this.velocity = Array(30).fill(0);
  }
  hand(ids, offsets, p, q, lin, spin, points) {
    const { d, m, mj, c } = this;
    const [palmId, ...tips] = ids;
    const pq = part(d.xquat, palmId, 4);
    const inPalm = (v) => turn(inv(pq), v);
    const offset = turn(pq, offsets[0]);
    const palm = add(part(d.xpos, palmId), offset);
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY.value, palmId, this.velocityBuffer, 0);
    const vel = Array.from(this.velocityBuffer.GetView());
    const w = vel.slice(0, 3);
    const v = add(vel.slice(3), cross(w, offset));
    const future = mul(lin, c.tau);
    return [
      ...palm,
      ...pq,
      ...product(inv(pq), q),
      ...inPalm(sub(lin, v)),
      ...inPalm(sub(spin, w)),
      ...tips.flatMap((id, j) =>
        inPalm(sub(add(part(d.xpos, id), turn(part(d.xquat, id, 4), offsets[j + 1])), palm)),
      ),
      ...points.flatMap((t) => inPalm(sub(t, palm))),
      ...points.flatMap((t) => inPalm(sub(add(t, future), palm))),
    ];
  }
  observe(goal) {
    const { c, d } = this;
    const { p, q, twist } = this.sense(part(d.xpos, c.bodies[4]), part(d.xquat, c.bodies[4], 4));
    const lin = twist.slice(0, 3),
      spin = twist.slice(3);
    const [x, y, z] = mul(c.size, 0.5);
    const points = [
      [x, y, z],
      [x, y, -z],
      [-x, -y, z],
      [-x, -y, -z],
    ].map((v) => add(p, turn(q, v)));
    const left = this.hand(c.bodies.slice(0, 4), c.hand_task_pos_offsets_local, p, q, lin, spin, points);
    const right = this.hand(c.right, c.right_offsets, p, q, lin, spin, points);
    const err = turn(inv(left.slice(3, 7)), sub(p, goal));
    return new Float32Array([
      ...c.qids.map((i) => d.qpos[i]),
      ...c.qids.map((i) => d.qvel[i]),
      ...c.act.map((i) => d.ctrl[i]),
      ...left,
      ...mul(c.size, 1 / c.scale),
      c.tau,
      ...right,
      0,
      y,
      0,
      0,
      -y,
      0,
      ...err,
      ...err,
      ...err,
      ...err,
      ...this.velocity,
    ]);
  }
  advance(action) {
    if (action.length !== 18 || !action.every(Number.isFinite)) throw Error('Invalid bimanual action');
    const { d, c, dt } = this;
    for (let i = 0; i < 16; i++) {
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
    for (let h = 0; h < 2; h++) {
      [this.fractions[h], this.rates[h]] = limit(
        this.fractions[h],
        this.rates[h],
        clamp((action[16 + h] + 1) / 2, 0, 1),
        c.hand_fraction_max_velocity[h],
        c.hand_fraction_max_acceleration[h],
        0,
        1,
        dt,
      );
      for (let j = h * 7; j < h * 7 + 7; j++) {
        d.ctrl[c.act[16 + j]] = c.hand_motion_open[j] + this.fractions[h] * c.hand_motion_span[j];
        this.velocity[16 + j] = this.rates[h] * c.hand_motion_span[j];
      }
    }
    this.physics();
  }
  contact() {
    return supports(this, 'left_hand_', 'right_hand_');
  }
}

export class PandaController extends Controller {
  reset(p, q, speed, sample) {
    const { d, c, mj, m } = this;
    mj.mj_resetData(m, d);
    d.qpos.set([...c.initial, ...p, ...q]);
    d.ctrl.set(c.initial);
    this.startTabletop(q, speed, sample);
    // DOM v25 models roll about local X. The Panda actor expects long
    // objects along local Z and positions relative to its fixed base.
    const round = c.object.frame === 1;
    this.toPanda = round ? inv(this.fixed) : [0.5, 0.5, 0.5, 0.5];
    this.dimensions = round ? c.size : [c.size[1], c.size[2], c.size[0]];
    this.waiting = true;
    this.previous = Array(8).fill(0);
    this.last = { p, q: this.trackingFrame(q), time: 0 };
    this.startZ = p[2];
    this.gate = this.latched = false;
    this.speed = 0;
    mj.mj_forward(m, d);
  }
  // The Panda actor was trained on orientation errors modulo object symmetry.
  // DOM v25 uses local X for the long axis, while DOM90 used Z.
  rotationError(target, q) {
    const family = this.c.object.family;
    if (family === 'round') return [1, 0, 0, 0];
    if (family === 'bottle' || family === 'can')
      return swing(turn(q, [1, 0, 0]), turn(target, [1, 0, 0]), turn(q, [0, 1, 0]));
    const delta = product(target, inv(q));
    return delta[0] < 0 ? mul(delta, -1) : delta;
  }
  physics() {
    const { mj, m, d, c, dt } = this;
    // Only Panda needs fractional substep scheduling. Its 25 Hz policy runs
    // on the same 240 Hz clock as the 60 Hz Dex3 support drive.
    const tick = Math.round(d.time * c.hz);
    const begin = Math.round(tick * c.substeps),
      end = Math.round((tick + 1) * c.substeps);
    for (let step = begin; step < end; step++) {
      d.qpos[c.beltPos] = this.supportOffset(Math.floor(step / 4) / 60);
      d.qvel[c.beltVel] = this.speed;
      mj.mj_step(m, d);
    }
    mj.mj_forward(m, d);
    if (Math.abs(d.time - (end * dt) / c.substeps) > 1e-7 || !d.qpos.every(Number.isFinite))
      throw Error('Simulation diverged. Reload to restart.');
  }
  standby(p) {
    if (!this.waiting) return false;
    // DOM90 starts near the grasp region. For longer DOM v25 approaches,
    // hold the initial joint targets until the object enters that region.
    const x = p[0] - this.c.base[0] - 0.45,
      y = p[1] - this.c.base[1];
    const [vx, vy] = this.d.qvel.subarray(this.c.boxVel, this.c.boxVel + 2);
    const speed = Math.hypot(vx, vy);
    const lead = -(x * vx + y * vy) / Math.max(speed, 0.01);
    this.waiting = Math.hypot(x, y) > 0.56 || lead > 0.09 + speed * 0.5;
    if (!this.waiting) {
      const q = Array.from(this.d.qpos.subarray(this.c.boxPos + 3, this.c.boxPos + 7));
      this.last = { p, q: this.trackingFrame(q), time: this.d.time };
    }
    return this.waiting;
  }
  observe(goal, rot, active) {
    const { d, c } = this;
    const dt = d.time - this.last.time || this.dt;
    const hand = part(d.xpos, c.hand),
      hq = part(d.xquat, c.hand, 4),
      ee = add(hand, turn(hq, [0, 0, 0.107]));
    const p = Array.from(d.qpos.subarray(c.boxPos, c.boxPos + 3)),
      q = this.trackingFrame(Array.from(d.qpos.subarray(c.boxPos + 3, c.boxPos + 7)));
    this.local = turn(inv(hq), sub(p, hand));
    const relative = (delta) => (delta[0] < 0 ? mul(delta, -1) : delta);
    const vel = mul(sub(p, this.last.p), 1 / dt);
    const delta = relative(product(q, inv(this.last.q)));
    const axis = delta.slice(1),
      n = Math.hypot(...axis);
    const omega = mul(axis, (2 * Math.atan2(n, delta[0])) / (dt * Math.max(n, 1e-10)));
    this.last = { p, q, time: d.time };
    if (!active) {
      goal = p;
      rot = q;
    } else {
      // Panda was trained on local goal offsets of at most 10 cm per axis.
      // Approach a distant target in steps, measuring success at the actual target.
      const delta = sub(goal, p);
      const span = Math.max(...delta.map(Math.abs));
      if (span > 0.1) goal = add(p, mul(delta, 0.1 / span));
    }
    const turnError = this.rotationError(rot, q);
    const [x, y, z] = this.local;
    this.excess = Math.max(Math.abs(x) - 0.025, Math.abs(y) - 0.015, 0.09 - z, z - 0.12);
    this.latched =
      this.gate &&
      (this.latched || this.excess <= 0.015) &&
      distance(ee, p) <= 0.12 &&
      (d.qpos[7] + d.qpos[8]) * 0.5 < 0.032 &&
      p[2] - this.startZ >= 0.015;
    return new Float32Array([
      ...d.qpos.subarray(0, 9),
      ...d.qvel.subarray(0, 9),
      ...sub(ee, c.base),
      ...hq,
      ...sub(p, c.base),
      ...relative(product(q, this.toPanda)),
      ...this.dimensions,
      ...vel,
      ...omega,
      ...sub(goal, c.base),
      ...sub(p, ee),
      ...this.local,
      ...sub(goal, p),
      ...this.previous,
      ...turnError,
    ]);
  }
  advance(action) {
    if (action.length !== 8 || !action.every(Number.isFinite)) throw Error('Invalid Panda action');
    const { c, d } = this;
    this.previous = Array.from(action, (v) => clamp(v, -1, 1));
    const positive = [0.8, 1, 0.8, 1.2, 0.8, 0.5, 0.8],
      negative = [0.8, 1, 0.8, 0.2, 0.8, 1.2, 0.8];
    for (let i = 0; i < 7; i++) {
      const a = this.previous[i];
      d.ctrl[i] = clamp(c.initial[i] + a * (a >= 0 ? positive : negative)[i], ...c.limits[i]);
    }
    const excess = this.excess;
    const fraction = (this.previous[7] + 1) / 2;
    this.gate = fraction > 0.05 && (excess <= 0 || (this.gate && (this.latched || excess <= 0.015)));
    d.ctrl[7] = d.ctrl[8] = 0.04 * (1 - (this.gate ? fraction : 0));
    this.physics();
  }
  contact() {
    return supports(this, 'leftfinger', 'rightfinger');
  }
}
