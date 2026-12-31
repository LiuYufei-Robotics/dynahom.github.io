import { front, projection } from './launch.js?rev=2';
import * as T from './vendor/three.module.min.js';
import { OrbitControls } from './vendor/OrbitControls.js';
import { size as smallBox } from './controller.js?rev=2';

const material = (color, metalness = 0.08, roughness = 0.56) =>
  new T.MeshStandardMaterial({ color, metalness, roughness });
function box(parent, dimensions, position, mat) {
  const mesh = new T.Mesh(new T.BoxGeometry(...dimensions), mat);
  mesh.position.set(...position);
  mesh.castShadow = mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}
function axes() {
  const group = new T.Group();
  for (const [v, col] of [
    [[1, 0, 0], 0xec444b],
    [[0, 1, 0], 0x22ac64],
    [[0, 0, 1], 0x277de3],
  ]) {
    const arrow = new T.ArrowHelper(new T.Vector3(...v), new T.Vector3(), 0.115, col, 0.018, 0.01);
    for (const piece of [arrow.line, arrow.cone]) {
      piece.material.depthTest = false;
      piece.material.transparent = true;
      piece.renderOrder = 4;
    }
    group.add(arrow);
  }
  return group;
}
function setPose(object, p, [w, x, y, z]) {
  object.position.set(...p);
  object.quaternion.set(x, y, z, w);
}

export function createView(canvas, meshes, mode = 'single', size = smallBox, archive) {
  const panda = mode === 'franka',
    desk = mode === 'desktop' || panda;

  const renderer = new T.WebGLRenderer({
    canvas,
    antialias: true,
    alpha: false,
    powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.65));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  const scene = new T.Scene();
  scene.background = new T.Color(0xe1e9f1);
  scene.fog = new T.Fog(0xe1e9f1, 5, 9);
  const camera = new T.PerspectiveCamera(front.fov, 1, 0.01, 30);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, canvas);
  orbit.minDistance = 0.32;
  orbit.maxDistance = 5.4;
  orbit.minPolarAngle = 0.14;
  orbit.maxPolarAngle = 1.9;
  orbit.enableDamping = true;
  orbit.dampingFactor = 0.16;
  // Only deliberate camera controls move the view, including during resets.
  function focus(close = false) {
    if (desk && !close) {
      camera.position.set(2.34, 0.42, 2.25);
      orbit.target.set(0.34, 0.055, 1.08);
      orbit.update();
      return;
    }
    if (mode === 'dual' && close) {
      camera.position.set(1.42, 0.18, 1.52);
      orbit.target.set(0.32, 0, 1.16);
      orbit.update();
      return;
    }
    camera.position.set(...(close ? [1.27, 0.47, 1.48] : mode === 'dual' ? [2.16, 0.36, 1.91] : front.eye));
    orbit.target.set(...(close ? [0.26, 0.3, 1.1] : mode === 'dual' ? [0.22, 0.12, 1.12] : front.target));
    orbit.update();
  }
  focus();
  document.getElementById('home-view').onclick = () => focus();
  document.getElementById('close-view').onclick = () => focus(true);
  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (w && h) {
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    }
  }).observe(canvas);
  scene.add(new T.HemisphereLight(0xf6fbff, 0xb3c8df, 1.85));
  const key = new T.DirectionalLight(0xfff8ed, 2.45);
  key.position.set(1.9, -1.8, 3.8);
  key.target.position.set(0.3, 0, 1);
  key.castShadow = true;
  key.shadow.mapSize.set(1024, 1024);
  Object.assign(key.shadow.camera, { left: -1.1, right: 1.1, top: 1.1, bottom: -1.1, near: 0.1, far: 7 });
  key.shadow.normalBias = 0.0013;
  key.shadow.bias = -0.00022;
  scene.add(key, key.target);
  const fill = new T.DirectionalLight(0xceebff, 1.18);
  fill.position.set(-1, 1.2, 2);
  scene.add(fill);
  const dark = material(0x26364b, 0.43),
    carbon = material(0x354456, 0.3),
    alloy = material(0x9babbc, 0.5);
  const ice = material(0xd5e1ed, 0.22),
    blue = material(0x45628a, 0.4);
  const pedestal = panda ? new T.Group() : null;
  const robot = meshes.map(({ vertices, faces, geom, name, origin, orientation }) => {
    const shape = new T.BufferGeometry();
    shape.setAttribute('position', new T.BufferAttribute(vertices, 3));
    shape.setIndex(new T.BufferAttribute(faces, 1));
    shape.computeVertexNormals();
    const mat = panda
      ? /finger|link7/.test(name)
        ? dark
        : ice
      : /head_link|hand_|wheel|wrist_yaw/i.test(name)
        ? dark
        : /shoulder_roll|elbow|Pitching/i.test(name)
          ? carbon
          : /torso_link|wrist_roll|shoulder_pitch/i.test(name)
            ? ice
            : /torso|yaw_link/i.test(name)
              ? blue
              : alloy;
    const part = new T.Mesh(shape, mat);
    part.castShadow = part.receiveShadow = true;
    if (panda && name === 'panda_link0') {
      // The mesh pose includes MuJoCo's local geom transform. Undo it to mount
      // the pedestal in link 0's frame, independent of the worker's metadata.
      setPose(pedestal, origin, orientation);
      pedestal.quaternion.invert();
      pedestal.position.negate().applyQuaternion(pedestal.quaternion);
      part.add(pedestal);
    }
    if (name === 'head_link') {
      // The URDF includes the helmet rim but omits the dark face insert.
      // Place this visual-only insert in the local frame of the head link.
      const shell = new T.Group();
      const [w, x, y, z] = orientation;
      shell.quaternion.set(x, y, z, w).invert();
      shell.position
        .set(...origin)
        .negate()
        .applyQuaternion(shell.quaternion);
      const visor = new T.Mesh(new T.SphereGeometry(1, 36, 24), material(0x111d2d, 0.32, 0.28));
      visor.scale.set(0.057, 0.047, 0.066);
      visor.position.set(0.005, 0, 0.435);
      visor.rotation.y = -0.16;
      visor.castShadow = visor.receiveShadow = true;
      shell.add(visor);
      part.add(shell);
    }
    scene.add(part);
    return { part, geom };
  });
  const ground = new T.GridHelper(12, 60, 0xb2c3d5, 0xc3d2df);
  ground.rotation.x = Math.PI / 2;
  scene.add(ground);
  // The top face uses the same travel distance as the driven contact surface.
  const pattern = document.createElement('canvas');
  pattern.width = 768;
  pattern.height = 332;
  const ink = pattern.getContext('2d');
  ink.fillStyle = '#187e68';
  ink.fillRect(0, 0, 768, 332);
  ink.fillStyle = '#ffffff0a';
  for (let i = 0; i < 768; i += 4) ink.fillRect(i, 0, 1, 332);
  ink.fillStyle = '#105f52';
  ink.fillRect(0, 0, 768, 2);
  ink.fillStyle = '#69af95';
  for (const x of [24, 740]) ink.fillRect(x, 0, 4, 332);
  ink.strokeStyle = '#a4d8c4';
  ink.lineWidth = 6;
  for (const x of [72, 696]) {
    for (const y of [135, 158]) {
      ink.beginPath();
      ink.moveTo(x - 18, y);
      ink.lineTo(x, y + 16);
      ink.lineTo(x + 18, y);
      ink.stroke();
    }
  }
  const beltMap = new T.CanvasTexture(pattern);
  beltMap.colorSpace = T.SRGBColorSpace;
  beltMap.wrapT = T.RepeatWrapping;
  const length = 13.752;
  beltMap.repeat.y = length / 0.25;
  beltMap.anisotropy = 4;
  const fabric = new T.MeshStandardMaterial({ map: beltMap, roughness: 0.85 });
  const rubber = material(0x164d44);
  if (!desk) {
    box(
      scene,
      [0.578994, length, 0.04],
      [0.45, 0.005, 0.88],
      [rubber, rubber, rubber, rubber, fabric, rubber],
    );
    box(scene, [0.58, length - 0.01, 0.055], [0.45, 0, 0.831], carbon);
    const amber = material(0xe0992b);
    for (const side of [-1, 1]) {
      const rail = 0.45 + side * 0.298;
      box(scene, [0.018, length + 0.045, 0.08], [rail, 0, 0.853], alloy);
      box(scene, [0.019, length + 0.042, 0.009], [rail, 0, 0.854], carbon);
      const roller = new T.Mesh(new T.CylinderGeometry(0.036, 0.036, 0.579, 28), alloy);
      roller.rotation.z = Math.PI / 2;
      roller.position.set(0.45, side * (length / 2 - 0.014), 0.858);
      roller.receiveShadow = true;
      scene.add(roller);
      for (const end of [-1, 1]) {
        box(scene, [0.046, 0.049, 0.816], [0.45 + side * 0.257, end * 0.83, 0.408], alloy);
        box(scene, [0.047, 0.018, 0.816], [0.45 + side * 0.257, end * 0.83, 0.408], carbon);
        box(scene, [0.023, 0.036, 0.084], [rail, end * (length / 2 - 0.002), 0.853], amber);
      }
    }
  } else {
    const top = 0.9,
      depth = 1.2,
      width = 4,
      center = 0.760503,
      thick = 0.04;
    const oak = material(0xc99462, 0.04, 0.7);
    const surface = new T.Group();
    scene.add(surface);
    scene.userData.surface = surface;
    box(surface, [depth, width, thick], [center, 0, top - thick / 2], oak);
    box(scene, [depth - 0.016, width - 0.01, 0.018], [center, 0, top - thick - 0.009], dark);
    if (pedestal) {
      const x = -0.041;
      box(pedestal, [0.228, 0.19, 0.012], [x, 0, -0.006], ice);
      box(pedestal, [0.13, 0.13, top - 0.012], [x, 0, -(top + 0.012) / 2], alloy);
      box(pedestal, [0.28, 0.32, 0.03], [x, 0, 0.015 - top], carbon);
    }
    for (let i = 0; i < 6; i++)
      box(
        surface,
        [0.001, width - 0.005, 0.0003],
        [center + ((i - 2.5) * depth) / 7, 0, top],
        material(0xa57448),
      );
    for (const x of [-1, 1])
      for (const y of [-1, 1]) {
        const h = top - thick;
        box(
          scene,
          [0.05, 0.05, h],
          [center + x * (depth / 2 - 0.055), y * (width / 2 - 0.06), top - thick - h / 2],
          carbon,
        );
      }
  }
  const parcel = new T.Group();
  if (!desk) {
    const tape = material(0xffce88),
      white = material(0xfff4e0);
    box(parcel, smallBox, [0, 0, 0], material(0xe67b24));
    box(parcel, [0.014, 0.0553, 0.0603], [0, 0, 0], tape);
    box(parcel, [0.028, 0.021, 0.0005], [0.034, 0, 0.0301], white);
    for (let i = 0; i < 7; i++)
      box(parcel, [0.001 + (i % 2) * 0.0005, 0.013, 0.0006], [0.025 + i * 0.003, 0, 0.03025], carbon);
    parcel.scale.set(...size.map((v, i) => v / smallBox[i]));
  }
  // The compressed archive is fetched once per scene. Only the active model
  // occupies GPU memory. Ignore a late texture if the user starts another run.
  let loadedAsset, body;
  function displayObject(s) {
    if (!s.asset || s.asset === loadedAsset) return;
    loadedAsset = s.asset;
    if (body) {
      parcel.remove(body);
      body.geometry.dispose();
      body.material.map?.dispose();
      body.material.dispose();
    }
    const [start, n, tri, texture, bytes] = s.mesh;
    const data = new Int16Array(archive.buffer, archive.byteOffset + start, 5 * n);
    const coordinates = new Float32Array(n * 3),
      uv = new Float32Array(n * 2);
    for (let i = 0; i < n; i++) {
      for (let k = 0; k < 3; k++) coordinates[3 * i + k] = data[5 * i + k] / 1e5;
      uv[i * 2] = data[5 * i + 3] / 4096;
      uv[i * 2 + 1] = data[5 * i + 4] / 4096;
    }
    const shape = new T.BufferGeometry();
    shape.setAttribute('position', new T.BufferAttribute(coordinates, 3));
    shape.setAttribute('uv', new T.BufferAttribute(uv, 2));
    shape.setIndex(
      new T.BufferAttribute(new Uint16Array(archive.buffer, archive.byteOffset + start + n * 10, tri), 1),
    );
    shape.computeVertexNormals();
    const mat = material(bytes ? 0xffffff : s.label.startsWith('egg') ? 0xffdfbb : 0x8fc7db, 0.015, 0.55);
    mat.side = T.DoubleSide;
    body = new T.Mesh(shape, mat);
    body.castShadow = body.receiveShadow = true;
    parcel.add(body);
    canvas.dataset.asset = s.asset;
    if (bytes) {
      const url = URL.createObjectURL(
        new Blob([archive.subarray(texture, texture + bytes)], { type: 'image/webp' }),
      );
      new T.TextureLoader().load(
        url,
        (map) => {
          URL.revokeObjectURL(url);
          if (mat !== body.material) {
            map.dispose();
            return;
          }
          map.colorSpace = T.SRGBColorSpace;
          map.wrapS = map.wrapT = T.RepeatWrapping;
          mat.map = map;
          mat.needsUpdate = true;
          dirty = true;
        },
        undefined,
        () => URL.revokeObjectURL(url),
      );
    }
  }
  if (desk) size = [0.1, 0.1, 0.1];
  const target = new T.Group();
  const wire = new T.MeshBasicMaterial({ color: 0x008b57 });
  if (mode === 'dual') {
    // A position has no orientation. Billboard the marker above the image of the box
    // so the carton cannot hide the desired center during a two-hand grasp.
    const marker = (color, margin, order) => {
      const mat = new T.MeshBasicMaterial({ color, transparent: true, depthTest: false, depthWrite: false });
      const ring = new T.Mesh(new T.RingGeometry(0.033 - margin, 0.04 + margin, 48), mat);
      ring.renderOrder = order;
      target.add(ring);
      for (const angle of [0, Math.PI / 2]) {
        const line = new T.Mesh(new T.PlaneGeometry(0.036 + 2 * margin, 0.006 + 2 * margin), mat);
        line.rotation.z = angle;
        line.renderOrder = order;
        target.add(line);
      }
    };
    marker(0xffffff, 0.0028, 2);
    marker(0x007750, 0, 3);
  } else {
    for (let i = 0; i < 3; i++)
      for (const a of [-1, 1])
        for (const b of [-1, 1]) {
          const p = [0, 0, 0],
            dim = [0.0025, 0.0025, 0.0025],
            j = (i + 1) % 3,
            k = (i + 2) % 3;
          p[j] = (a * size[j]) / 2;
          p[k] = (b * size[k]) / 2;
          dim[i] = size[i] + 0.0025;
          box(target, dim, p, wire).castShadow = false;
        }
    const ghost = box(
      target,
      size,
      [0, 0, 0],
      new T.MeshBasicMaterial({ color: 0x19ed96, transparent: true, opacity: 0.12, depthWrite: false }),
    );
    ghost.castShadow = false;
  }
  const objectAxes = axes(),
    goalAxes = axes();
  scene.add(parcel, target, objectAxes, goalAxes);
  const basis = new T.Matrix4();
  let next,
    dirty = true;
  orbit.addEventListener('change', () => {
    dirty = true;
  });
  renderer.setAnimationLoop(() => {
    orbit.update();
    if (next) {
      const { positions, matrices, state: s } = next;
      for (const { part, geom: g } of robot) {
        part.position.fromArray(positions, g * 3);
        const n = g * 9,
          r = matrices;
        basis.set(
          r[n],
          r[n + 1],
          r[n + 2],
          0,
          r[n + 3],
          r[n + 4],
          r[n + 5],
          0,
          r[n + 6],
          r[n + 7],
          r[n + 8],
          0,
          0,
          0,
          0,
          1,
        );
        part.quaternion.setFromRotationMatrix(basis);
      }
      displayObject(s);
      if (desk) target.scale.set(...s.size.map((v, i) => v / size[i]));
      if (desk) scene.userData.surface.position.y = 0.005 - s.offset;
      beltMap.offset.y = (s.offset * 4) % 1;
      setPose(parcel, s.object, s.orientation);
      setPose(target, s.goal, s.rot);
      setPose(objectAxes, s.object, s.orientation);
      setPose(goalAxes, s.goal, s.rot);
      target.visible = !s.goal_hidden && !s.editing && !s.failed;
      objectAxes.visible = s.axes_visible;
      goalAxes.visible = s.axes_visible && target.visible;
      dirty = true;
      next = null;
    }
    if (dirty) {
      if (mode === 'dual') target.quaternion.copy(camera.quaternion);
      renderer.render(scene, camera);
      canvas.dataset.eye = camera.position
        .toArray()
        .map((v) => v.toFixed(5))
        .join(',');
      const indicator = document.getElementById('incoming');
      const ndc = parcel.position.clone().project(camera);
      indicator.hidden = Math.abs(ndc.x) < 1 || !['intercept', 'setup'].includes(canvas.dataset.phase);
      if (!indicator.hidden) {
        const left = ndc.x < 0;
        indicator.classList.toggle('left', left);
        const label = canvas.dataset.phase === 'setup' ? 'Object' : 'Incoming';
        indicator.textContent = left ? '← ' + label : label + ' →';
      }
      dirty = false;
    }
  });
  new ResizeObserver(() => {
    dirty = true;
  }).observe(canvas);
  return {
    draw(data) {
      next = data;
    },
    projection: () => projection(camera),
  };
}
