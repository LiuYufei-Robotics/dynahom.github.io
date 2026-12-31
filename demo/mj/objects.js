// One Stage 4 sampler for both robots. Keep the complete launch together.
import { mul, turn, product } from './controller.js?rev=2';
const choose = (list) => list[Math.floor(Math.random() * list.length)];

export function drawObject(c, index = null) {
  if (Number.isInteger(index)) return c.starts[index];
  const asset = choose(choose(Object.values(c.groups)));
  return c.starts[choose(c.objects[asset].samples)];
}

export function bottomExtent(obj, q) {
  let height = 0;
  for (const part of obj.parts) {
    const z = turn(q, part.pos)[2];
    const axial = Math.abs(turn(product(q, part.q), [0, 0, 1])[2]);
    const radial = part.kind === 'cylinder' ? Math.sqrt(Math.max(0, 1 - axial * axial)) : 1;
    height = Math.max(height, part.r * radial + part.h * axial - z);
  }
  return height;
}

export function setObject({ mj, m, d, c }, sample) {
  const obj = c.objects[sample.asset];
  c.object = obj;
  c.size = obj.size;
  const b = c.objectBody,
    mass = sample.mass;
  m.body_sameframe[b] = 0;
  m.body_mass[b] = mass;
  m.body_ipos.set(obj.com, b * 3);
  m.body_iquat.set(obj.iq, b * 4);
  m.body_inertia.set(mul(obj.inertia, mass), b * 3);
  m.dof_damping.set(mul(obj.inertia, mass * 0.18), c.boxVel + 3);
  for (let i = 0; i < c.slots; i++) {
    const g = c.box + i,
      part = obj.parts[i];
    m.geom_contype[g] = m.geom_conaffinity[g] = part ? 1 : 0;
    m.geom_sameframe[g] = 0;
    m.geom_rbound[g] = part ? part.r + part.h : 1e-6;
    m.geom_type[g] = mj.mjtGeom[part ? 'mjGEOM_' + part.kind.toUpperCase() : 'mjGEOM_SPHERE'].value;
    m.geom_size.set(part ? [part.r, part.h, 0] : [1e-6, 0, 0], g * 3);
    m.geom_pos.set(part ? part.pos : [0, 0, 0], g * 3);
    m.geom_quat.set(part ? part.q : [1, 0, 0, 0], g * 4);
    m.geom_friction[g * 3] = sample.friction ?? 0.9;
  }
  mj.mj_setConst(m, d);
}
