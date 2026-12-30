// Z-up coordinates in metres. +Y is the right edge of the front camera.
import { rotation, product, distance, degrees, halfExtent, keypointError } from './controller.js';

// Showcase a reproducible launch. Reset always uses the full, unfiltered bank.
export const example = 37;
const stationary = () => ({ x: 0.42, y: 0.18, q: rotation(2, Math.PI / 6) });
export const tray = [0.005, 0.505, 0.962];
const route = [
  [0.29, 0.345, 1.21],
  [0.15, 0.44, 1.19],
  [tray[0], tray[1], 1.13],
];

export class Pickup {
  constructor(engine) {
    this.engine = engine;
    this.auto = true;
    this.profile = 'stage4';
    this.draw(this.profile, example);
  }
  draw(profile = this.profile, index = null, edit = false) {
    this.profile = profile;
    if (profile === '0') {
      this.speed = 0;
      return this.reset(stationary(), edit);
    }
    const bank = this.engine.c.isaac.samples[profile];
    if (index === null) index = Math.floor(Math.random() * bank.length);
    if (!Number.isInteger(index) || !bank[index]) return;
    const sample = bank[index];
    this.speed = sample.speed;
    this.reset({ x: sample.box[0], y: sample.box[1], q: sample.q, sample }, edit);
  }
  reset(p, edit = false) {
    const params = this.engine.c.isaac,
      s = p.sample;
    const z = params.surface + halfExtent(p.q)[2];
    const initial = s && !p.edited ? s.box : [p.x, p.y, z + params.clearance];
    this.engine.ctl.reset(initial, p.q, edit ? 0 : this.speed, s);
    this.placement = p;
    let intercept = this.speed ? params.left : p.y;
    if (s) {
      const [x, y, , w, , , qz] = s.root,
        heading = 2 * Math.atan2(qz, w);
      intercept = y + (params.left + Math.sin(heading) * (p.x - x)) / Math.cos(heading);
    }
    this.goal = s && !p.edited ? s.goal.slice() : [p.x, intercept, z + params.pickupHeight];
    this.distanceTravelled = 0;
    this.rot = p.q.slice();
    this.count = this.steps = this.lost = this.held = this.stable = this.releasing = this.travel = 0;
    this.editing = edit;
    this.active = this.paused = this.failed = this.heldNow = this.placed = false;
    this.touchedAt = this.liftedAt = null;
    this.release = null;
    this.transferBase = p.q;
    this.autoSince = 0;
    this.problem = '';
    this.readPose();
  }
  readPose() {
    const { d, c } = this.engine;
    this.p = Array.from(d.qpos.slice(c.boxPos, c.boxPos + 3));
    this.q = Array.from(d.qpos.slice(c.boxPos + 3, c.boxPos + 7));
    this.bottom = this.p[2] - halfExtent(this.q)[2];
  }
  get canChange() {
    return this.active && !this.failed && !this.travel && !this.placed;
  }
  get ended() {
    return this.failed || this.placed;
  }
  get running() {
    return !this.editing && !this.paused && !this.ended;
  }
  get phase() {
    if (this.placed) return 'placed';
    if (this.failed) return 'failed';
    if (this.editing) return 'setup';
    if (this.paused) return 'paused';
    if (this.release) return 'release';
    if (this.travel) return 'carry';
    if (!this.active) return this.speed && this.touchedAt === null ? 'intercept' : 'grasping';
    return this.stable >= 8 ? 'reached' : 'tracking';
  }
  // Only targets are changed during transfer. The actor continues to control all joints.
  waypoint(index) {
    this.goal = route[index].slice();
    this.rot = product(rotation(2, (1.65 * (index + 1)) / 3), this.transferBase);
    this.count++;
    this.stable = 0;
  }
  beginTransfer() {
    if (!this.canChange) return;
    this.travel = 1;
    this.waypoint(0);
  }
  overTray() {
    const [dx, dy] = halfExtent(this.q);
    return Math.abs(this.p[0] - tray[0]) + dx < 0.116 && Math.abs(this.p[1] - tray[1]) + dy < 0.136;
  }
  openHand() {
    // Hold the last arm commands, then open the fingers through the usual rate limiter.
    // The checkpoint tracks poses and has no explicit drop command.
    const { d, c } = this.engine;
    const action = c.body_action_reference.map((base, i) => {
      const delta = d.ctrl[c.act[i]] - base;
      return delta / (delta >= 0 ? c.body_arm_action_scale_pos : c.body_arm_action_scale_neg)[i];
    });
    this.release = [...action, -1];
    this.goal = [tray[0], tray[1], tray[2] + halfExtent(this.q)[2]];
  }
  async step() {
    if (!this.running) return;
    const { ctl, actor, d, c } = this.engine;
    const action = this.release || (await actor(ctl.observe(this.goal, this.rot, this.active)));
    ctl.advance(action);
    this.steps++;
    this.distanceTravelled += ctl.speed / c.hz;
    this.readPose();
    this.heldNow = ctl.contact();
    if (ctl.handContact && this.touchedAt === null) this.touchedAt = { step: this.steps, y: this.p[1] };
    const lift = this.bottom - c.isaac.surface;
    if (this.release) {
      this.releasing++;
      const v = d.qvel.subarray(c.boxVel, c.boxVel + 3);
      const landed =
        this.overTray() &&
        Math.abs(this.bottom - tray[2]) < 0.003 &&
        !ctl.handContact &&
        Math.hypot(...v) < 0.015 &&
        ctl.trayContact;
      this.stable = landed ? this.stable + 1 : 0;
      this.placed = this.stable >= 18;
      this.failed = !this.placed && (this.releasing > 225 || this.p[2] < 0.82);
      return;
    }
    this.held = this.heldNow && lift > c.isaac.liftThreshold + c.isaac.clearance ? this.held + 1 : 0;
    if (!this.active && this.held >= c.isaac.holdSteps) {
      this.active = true;
      this.liftedAt = this.steps;
      if (c.isaac.stopAfterLift) ctl.speed = 0;
      this.goal = [0.38, 0.18, 1.16];
      this.count = 1;
    }
    if (this.active) {
      this.lost = this.heldNow ? 0 : this.lost + 1;
      this.stable =
        this.heldNow &&
        keypointError(this.p, this.q, this.goal, this.rot) < 0.03 &&
        degrees(this.q, this.rot) < 10
          ? this.stable + 1
          : 0;
    }
    this.failed =
      this.p[2] < 0.8 ||
      (this.active && (this.lost > 30 || lift < 0.005)) ||
      (!this.active && (this.steps >= c.hz * c.isaac.timeout || this.p[1] < -1.2));
    if (this.failed) return;
    if (this.travel) {
      this.travel++;
      if (this.travel === 101) this.waypoint(1);
      if (this.travel === 201) this.waypoint(2);
      if (this.travel >= 401 && this.heldNow && this.overTray() && this.bottom > 1.01 && this.p[2] < 1.23) {
        this.openHand();
        this.stable = 0;
      } else if (this.travel === 401 || this.travel === 475) {
        // Correct residual tracking error by adjusting the pose request.
        for (const i of [0, 1]) {
          const error = tray[i] - this.p[i];
          this.goal[i] = tray[i] + Math.max(-0.065, Math.min(0.065, this.goal[i] - tray[i] + 0.8 * error));
        }
      } else if (this.travel > 575) {
        this.failed = true;
        this.problem = 'The hand could not center the parcel over the tray. Try another pose.';
      }
    } else if (this.auto && this.active) {
      const age = this.steps - Math.max(this.liftedAt, this.autoSince);
      if (this.stable >= 45) this.beginTransfer();
      else if (age >= 180 && this.held >= 15 && distance(this.p, this.goal) < 0.13) {
        // A grasp may be secure with a different wrist orientation. Rotate
        // the measured parcel pose from here rather than forcing a regrasp.
        this.transferBase = this.q.slice();
        this.beginTransfer();
      } else if (age > 350) {
        this.failed = true;
        this.problem = 'The grasp did not settle. Retry or reposition the parcel.';
      }
    }
  }
  state() {
    return {
      ready: true,
      phase: this.phase,
      steps: this.steps,
      editing: this.editing,
      failed: this.failed,
      placed: this.placed,
      paused: this.paused,
      holding: this.heldNow,
      can_next: this.canChange,
      auto: this.auto,
      travel: this.travel,
      speed: this.speed,
      profile: this.profile,
      reset_id: this.placement.sample?.id,
      reset_count: this.engine.c.isaac.samples.stage4.length,
      edited: Boolean(this.placement.edited),
      offset: this.distanceTravelled,
      goal_number: this.count,
      position_error_m: this.editing ? null : distance(this.p, this.goal),
      angle_error_deg: this.editing || this.release ? null : degrees(this.q, this.rot),
      lift_m: Math.max(0, this.bottom - 0.9),
      object: this.p,
      orientation: this.q,
      goal: this.goal,
      rot: this.rot,
    };
  }
}
