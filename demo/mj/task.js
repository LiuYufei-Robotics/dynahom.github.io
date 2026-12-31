// Z-up coordinates in metres. +Y is the right edge of the front camera.
import { rotation, product, distance, degrees, halfExtent, keypointError, clamp, inv } from './controller.js?rev=2';
import { drawObject, setObject, bottomExtent } from './objects.js?rev=2';
import { inView } from './launch.js?rev=2';
export const example = 37;
export const defaults = { single: example, dual: 0 };
const uniform = (a, b) => a + Math.random() * (b - a);
const stationary = () => ({ x: 0.42, y: 0.18, q: rotation(2, Math.PI / 6) });

export class Pickup {
  constructor(engine, start = null) {
    this.engine = engine;
    this.mode = engine.c.mode || 'single';
    this.auto = this.mode === 'single';
    this.profile = this.mode === 'single' || this.mode === 'dual' ? '120' : 'stage4';
    if (this.mode === 'single') {
      this.visibleStarts = Object.fromEntries(
        Object.entries(engine.c.isaac.samples).map(([key, bank]) => [key, inView(bank)]),
      );
    }
    const preset = this.mode === 'franka' && Number.isInteger(start) && engine.c.starts[start];
    this.draw(this.profile, preset ? start : (defaults[this.mode] ?? null));
  }
  draw(profile = this.profile, index = null, edit = false, projection = null) {
    const { c } = this.engine;
    this.profile = profile;
    if (this.mode === 'single' && profile === '0') {
      this.speed = 0;
      return this.reset(stationary(), edit);
    }
    const bank = this.mode === 'single' ? c.isaac.samples[profile] : c.isaac.samples.stage4;
    let s;
    if (c.objects) s = drawObject(c, index);
    else if (this.visibleStarts && (index === null || projection)) {
      // On a speed change, keep the current Isaac ID only if its new start still fits.
      const front = this.visibleStarts[profile];
      const current = projection ? inView(front, projection) : front;
      const choices = current.length ? current : front;
      s = choices.find((row) => row.id === index) ?? choices[Math.floor(Math.random() * choices.length)];
    } else s = bank[index ?? Math.floor(Math.random() * bank.length)];
    if (!s) return;
    this.speed = s.speed;
    let y = s.box[1];
    const override = profile !== 'stage4' && this.mode === 'dual';
    if (override) {
      this.speed = Number(profile) * 0.001;
      y = clamp(y + (this.speed - s.speed) * 3.4, 0.42, 2.35);
    }
    this.reset({ sample: s, x: s.box[0], y, q: s.q, speedAdjusted: override }, edit);
  }
  reset(p, edit = false) {
    const { c, ctl } = this.engine,
      s = p.sample,
      params = c.isaac;
    if (c.objects) setObject(this.engine, s);
    this.placement = p;
    const h = c.objects ? bottomExtent(c.object, p.q) : halfExtent(p.q, c.size)[2];
    const z = params.surface + h;
    const clearance = c.objects ? 0.0005 : params.clearance;
    const initial = s && !p.edited && !p.speedAdjusted ? s.box : [p.x, p.y, z + clearance];
    this.startZ = initial[2];
    this.clearance = clearance;
    ctl.reset(initial, p.q, edit ? 0 : this.speed, s);
    this.rot = (s?.rot ?? p.q).slice();
    if (this.mode === 'dual' || (s && !p.edited)) this.goal = s.goal.slice();
    else if (c.objects) {
      this.goal = [s.goal[0] + p.x - s.box[0], s.goal[1] + p.y - s.box[1], z + (params.pickupHeight ?? 0.16)];
    } else {
      let intercept = p.y;
      if (s) {
        const [x, y, , w, , , qz] = s.root,
          heading = 2 * Math.atan2(qz, w);
        intercept = y + (params.left + Math.sin(heading) * (p.x - x)) / Math.cos(heading);
      }
      this.goal = [p.x, intercept, z + params.pickupHeight];
    }
    this.editing = edit;
    this.paused = this.active = this.failed = this.heldNow = false;
    this.stable =
      this.steps =
      this.lost =
      this.held =
      this.count =
      this.distanceTravelled =
      this.goalSince =
        0;
    if (this.mode === 'franka' && !edit) this.count = 1;
    this.touchedAt = this.liftedAt = null;
    this.readPose();
  }
  readPose() {
    const { d, c } = this.engine;
    this.p = Array.from(d.qpos.slice(c.boxPos, c.boxPos + 3));
    this.q = Array.from(d.qpos.slice(c.boxPos + 3, c.boxPos + 7));
    this.bottom = this.p[2] - (c.object ? bottomExtent(c.object, this.q) : halfExtent(this.q, c.size)[2]);
  }
  get canChange() {
    return this.active && !this.failed;
  }
  get ended() {
    return this.failed;
  }
  get running() {
    return !this.editing && !this.paused && !this.ended;
  }
  get goalSteps() {
    return this.mode === 'franka' ? 30 : 8;
  }
  get phase() {
    if (this.failed) return 'failed';
    if (this.editing) return 'setup';
    if (this.paused) return 'paused';
    if (!this.active) return this.speed && this.touchedAt === null ? 'intercept' : 'grasping';
    return this.stable >= this.goalSteps ? 'reached' : 'tracking';
  }
  get trackingQ() {
    return this.engine.ctl.trackingFrame(this.q);
  }
  get angle() {
    if (this.mode === 'dual') return null;
    if (this.mode === 'franka')
      return degrees(this.engine.ctl.rotationError(this.rot, this.trackingQ), [1, 0, 0, 0]);
    return degrees(this.trackingQ, this.rot);
  }
  setGoal(p, q) {
    this.goal = p;
    this.rot = q;
    this.count++;
    this.goalSince = this.steps;
    this.stable = 0;
  }
  randomGoal() {
    if (this.engine.c.objects) {
      // Stage 4 follow goals rotate 15–30 degrees around a uniformly drawn world axis.
      const base = this.count ? this.rot : this.trackingQ;
      const z = uniform(-1, 1),
        phi = uniform(-Math.PI, Math.PI),
        radius = Math.sqrt(1 - z * z);
      const half = (uniform(15, 30) * Math.PI) / 360;
      const scale = Math.sin(half);
      const delta = [
        Math.cos(half),
        scale * radius * Math.cos(phi),
        scale * radius * Math.sin(phi),
        scale * z,
      ];
      const q = product(delta, base);
      const p = [uniform(0.31, 0.44), uniform(0.08, 0.27), uniform(1.12, 1.29)];
      this.setGoal(
        p,
        q.map((v) => v / Math.hypot(...q)),
      );
      return;
    }
    let p;
    for (let i = 0; i < 40; i++) {
      p = [uniform(0.31, 0.45), uniform(0.06, 0.29), uniform(1.11, 1.32)];
      if (Math.hypot(p[0], p[1]) < 0.55 && distance(p, this.goal) > 0.065) break;
    }
    this.setGoal(p, product(rotation(2, uniform(-0.4, 0.4)), this.placement.q));
  }
  onLift() {
    this.active = true;
    this.liftedAt = this.steps;
    this.engine.ctl.speed = 0;
    if (this.mode === 'single') this.randomGoal();
    else if (this.mode === 'dual') this.setGoal(this.goal, this.rot);
    else {
      // Bind the rolling frame at pickup. Panda keeps the launch target while
      // Dex3 draws its first follow pose as soon as it has lifted the object.
      this.engine.ctl.frameOffset = product(inv(this.q), this.trackingQ);
      if (this.mode === 'franka') this.goalSince = this.steps;
      else this.randomGoal();
    }
  }
  async step() {
    if (!this.running) return;
    const { ctl, c, actor } = this.engine;
    const panda = this.mode === 'franka',
      dual = this.mode === 'dual';
    if (panda && ctl.standby(this.p)) ctl.physics();
    else ctl.advance(await actor(ctl.observe(this.goal, this.rot, this.active)));
    this.steps++;
    this.distanceTravelled += ctl.speed / c.hz;
    this.readPose();
    this.heldNow = ctl.contact();
    if (ctl.handContact && this.touchedAt === null) this.touchedAt = { step: this.steps, y: this.p[1] };
    const lift = this.bottom - c.isaac.surface;
    const lifted = panda
      ? this.p[2] - this.startZ >= 0.05
      : dual
        ? lift > 0.1
        : lift > c.isaac.liftThreshold + this.clearance;
    this.held = this.heldNow && lifted ? this.held + 1 : 0;
    if (!this.active && this.held >= (panda ? 5 : dual ? 1 : c.isaac.holdSteps)) this.onLift();
    if (this.active) {
      this.lost = this.heldNow ? 0 : this.lost + 1;
      const error = distance(this.p, this.goal);
      const reached = dual
        ? error < 0.03
        : panda
          ? error < 0.04 && this.angle < 10
          : keypointError(this.p, this.trackingQ, this.goal, this.rot, ctl.corners) < 0.03 && this.angle < 10;
      this.stable = this.heldNow && lifted && reached ? this.stable + 1 : 0;
      // Let the target stay visible after success. A timeout only changes the
      // request, it never awards a success or changes the state of the object.
      if (this.auto && this.heldNow && (this.stable >= 90 || this.steps - this.goalSince > 360))
        this.randomGoal();
    }
    const timeout = dual ? 11 : c.isaac.timeout;
    const gone = c.objects ? Math.abs(this.p[1]) > 2.15 : this.p[1] < -1.2;
    this.failed =
      lift < -0.05 ||
      (this.active && (this.lost > c.hz * 0.5 || lift < 0.005)) ||
      (!this.active && (this.steps >= c.hz * timeout || gone));
  }
  state() {
    const { c } = this.engine,
      s = this.placement.sample;
    const hide = this.mode === 'single' && !this.active;
    return {
      ready: true,
      phase: this.phase,
      steps: this.steps,
      editing: this.editing,
      failed: this.failed,
      paused: this.paused,
      holding: this.heldNow,
      can_next: this.canChange,
      auto: this.auto,
      speed: this.speed,
      profile: this.profile,
      reset_id: s?.id,
      reset_count: c.isaac.samples.stage4.length,
      reset_ids: this.visibleStarts?.[this.profile]?.map((s) => s.id),
      edited: Boolean(this.placement.edited),
      asset: s?.asset,
      label: c.object?.label,
      mesh: c.object?.mesh,
      size: c.size,
      heading: s?.v ? (Math.atan2(s.v[1], s.v[0]) * 180) / Math.PI : null,
      offset: c.objects ? this.engine.d.qpos[c.beltPos] : this.distanceTravelled,
      goal_number: this.count,
      goal_hidden: hide,
      position_error_m: this.editing || hide ? null : distance(this.p, this.goal),
      angle_error_deg: this.editing || hide ? null : this.angle,
      lift_m: Math.max(0, this.bottom - c.isaac.surface),
      object: this.p,
      orientation: this.q,
      goal: this.goal,
      rot: this.rot,
    };
  }
}
export { Pickup as Tracking };
