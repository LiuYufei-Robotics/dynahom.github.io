import load from './vendor/mujoco.js';
import * as ort from './vendor/ort.wasm.min.mjs';
import { DualController, PandaController } from './policies.js?rev=2';
import { Controller, part } from './controller.js?rev=2';

async function requestFile(name) {
  const url = new URL(name, import.meta.url);
  // Pair the editable scene/config files with this engine revision.
  if (/\.(json|xml)$/.test(name)) url.search = new URL(import.meta.url).search;
  const r = await fetch(url);
  if (!r.ok) throw Error(name + ' failed to load (' + r.status + ')');
  return r;
}
export async function loadEngine(mode = 'single', files) {
  const get = files ? async (name) => new Response(files[name]) : requestFile;
  const panda = mode === 'franka',
    dual = mode === 'dual',
    single = mode === 'single';
  const dims = panda ? 65 : dual ? 242 : 149;
  const model = panda || dual ? mode : 'actor';
  const scene = single ? 'scene' : mode;
  ort.env.wasm.numThreads = 1;
  ort.env.wasm.proxy = false;
  // Blob modules have no directory. Give the runtimes their files explicitly.
  const fileURL = (name, type) => URL.createObjectURL(new Blob([files['vendor/' + name]], { type }));
  ort.env.wasm.wasmPaths = files
    ? {
        mjs: fileURL('ort-wasm-simd-threaded.mjs', 'text/javascript'),
        wasm: fileURL('ort-wasm-simd-threaded.wasm', 'application/wasm'),
      }
    : new URL('./vendor/', import.meta.url).href;
  const [mj, c, xml, archive, session] = await Promise.all([
    load(files ? { wasmBinary: files['vendor/mujoco.wasm'], locateFile: (name) => name } : undefined),
    Promise.all([
      get(panda ? 'desktop.json' : 'control.json').then((r) => r.json()),
      single ? {} : get(mode + '.json').then((r) => r.json()),
    ]).then(([base, config]) => {
      // Only share the tabletop catalog. Keep each robot's own MuJoCo indices.
      const { objects, groups, starts } = base;
      const c = { ...(panda ? { objects, groups, starts } : base), ...config, mode };
      c.size = panda ? [0.065, 0.045, 0.06] : dual ? [0.18, 0.24, 0.16] : [0.12, 0.055, 0.06];
      if (!single)
        c.isaac = {
          ...base.isaac,
          samples: { stage4: c.starts },
          surface: 0.9,
          timeout: base.isaac?.timeout ?? 20,
        };
      return c;
    }),
    get(scene + '.xml').then((r) => r.text()),
    get(panda ? 'franka.bin.gz' : 'robot.bin.gz').then(async (r) => {
      const bytes = new Uint8Array(await r.arrayBuffer());
      if (bytes[0] !== 31 || bytes[1] !== 139) return bytes;
      const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
      return new Uint8Array(await new Response(stream).arrayBuffer());
    }),
    ort.InferenceSession.create(files ? files[model + '.onnx'] : new URL(model + '.onnx', import.meta.url).href, {
      executionProviders: ['wasm'],
    }),
  ]);
  mj.FS.mkdir('/meshes');
  let offset = 0;
  for (const [path, count] of c.files) {
    mj.FS.writeFile('/' + path, archive.subarray(offset, offset + count));
    offset += count;
  }
  if (offset !== archive.length) throw Error('Unexpected mesh archive length');
  mj.FS.writeFile('/scene.xml', xml);
  const m = mj.MjModel.mj_loadXML('/scene.xml'),
    d = new mj.MjData(m);
  for (const [path] of c.files) mj.FS.unlink('/' + path);
  if (m.nq !== (c.nq ?? 38) || m.nu !== (c.nu ?? 30) || mj.mj_versionString() !== '4.2.0')
    throw Error('Unexpected robot model or physics version');
  if (panda) {
    // The policy uses the base of the loaded fixed-base model in world coordinates.
    const root = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY.value, 'panda_link0');
    if (root < 0 || m.body_parentid[root] !== 0) throw Error('Invalid Franka base in the scene.');
    c.base = part(m.body_pos, root);
  }
  async function actor(obs) {
    if (!obs.length || obs.length % dims !== 0 || !obs.every(Number.isFinite))
      throw Error('Invalid ' + mode + ' observation');
    const input = new ort.Tensor('float32', obs, [obs.length / dims, dims]);
    const { action } = await session.run({ obs: input });
    const result = action.data;
    input.dispose();
    action.dispose();
    return result;
  }
  const Type = panda ? PandaController : dual ? DualController : Controller;
  const ctl = new Type(mj, m, d, c);
  return { mj, m, d, c, ctl, actor };
}

export function meshData(m, c) {
  const meshes = [];
  for (let i = 0; i < m.ngeom; i++) {
    const id = m.geom_dataid[i];
    if (id < 0 || m.geom_group[i] !== 1) continue;
    const v = 3 * m.mesh_vertadr[id],
      f = 3 * m.mesh_faceadr[id];
    meshes.push({
      geom: i,
      name: c.ids[i],
      origin: Array.from(m.geom_pos.subarray(3 * i, 3 * i + 3)),
      orientation: Array.from(m.geom_quat.subarray(4 * i, 4 * i + 4)),
      vertices: new Float32Array(m.mesh_vert.subarray(v, v + 3 * m.mesh_vertnum[id])),
      faces: new Uint32Array(m.mesh_face.subarray(f, f + 3 * m.mesh_facenum[id])),
    });
  }
  return meshes;
}
