import * as T from './vendor/three.module.min.js';
import { OrbitControls } from './vendor/OrbitControls.js';
import { size } from './controller.js';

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

export function createView(canvas, meshes) {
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
  const camera = new T.PerspectiveCamera(35, 1, 0.01, 30);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, canvas);
  orbit.minDistance = 0.32;
  orbit.maxDistance = 5.4;
  orbit.minPolarAngle = 0.14;
  orbit.maxPolarAngle = 1.9;
  orbit.enableDamping = true;
  orbit.dampingFactor = 0.16;
  let autoFrame = true;
  orbit.addEventListener('start', () => {
    autoFrame = false;
  });
  function focus(close = false) {
    autoFrame = !close;
    camera.position.set(...(close ? [1.27, 0.47, 1.48] : [1.98, 0.22, 1.79]));
    orbit.target.set(...(close ? [0.26, 0.3, 1.1] : [0.21, 0.08, 1.14]));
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
  const robot = meshes.map(({ vertices, faces, geom, name, origin, orientation }) => {
    const shape = new T.BufferGeometry();
    shape.setAttribute('position', new T.BufferAttribute(vertices, 3));
    shape.setIndex(new T.BufferAttribute(faces, 1));
    shape.computeVertexNormals();
    const mat = /head_link|hand_|wheel|wrist_yaw/i.test(name)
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
  box(scene, [0.578994, length, 0.04], [0.45, 0.005, 0.88], [rubber, rubber, rubber, rubber, fabric, rubber]);
  box(scene, [0.58, length - 0.01, 0.055], [0.45, 0, 0.831], carbon);
  const amber = material(0xe0992b);
  const wood = material(0xcf9d68, 0, 0.78);
  const wicker = material(0xaf6033, 0, 0.85);
  const trim = material(0xe2a65f, 0, 0.75);
  box(scene, [0.38, 0.57, 0.04], [-0.05, 0.595, 0.93], wood);
  box(scene, [0.36, 0.55, 0.03], [-0.05, 0.595, 0.895], carbon);
  box(scene, [0.25, 0.29, 0.012], [0.005, 0.505, 0.956], trim);
  for (const side of [-1, 1]) {
    const rail = 0.45 + side * 0.298;
    box(scene, [0.018, length + 0.045, 0.08], [rail, 0, 0.853], alloy);
    box(scene, [0.019, length + 0.042, 0.009], [rail, 0, 0.854], carbon);
    box(scene, [0.25, 0.01, 0.048], [0.005, 0.505 + side * 0.14, 0.983], wicker);
    box(scene, [0.01, 0.27, 0.048], [0.005 + side * 0.12, 0.505, 0.983], wicker);
    box(scene, [0.251, 0.011, 0.007], [0.005, 0.505 + side * 0.14, 1.004], trim);
    box(scene, [0.011, 0.27, 0.007], [0.005 + side * 0.12, 0.505, 1.004], trim);
    const roller = new T.Mesh(new T.CylinderGeometry(0.036, 0.036, 0.579, 28), alloy);
    roller.rotation.z = Math.PI / 2;
    roller.position.set(0.45, side * (length / 2 - 0.014), 0.858);
    roller.receiveShadow = true;
    scene.add(roller);
    for (const end of [-1, 1]) {
      box(scene, [0.046, 0.049, 0.816], [0.45 + side * 0.257, end * 0.83, 0.408], alloy);
      box(scene, [0.047, 0.018, 0.816], [0.45 + side * 0.257, end * 0.83, 0.408], carbon);
      box(scene, [0.023, 0.036, 0.084], [rail, end * (length / 2 - 0.002), 0.853], amber);
      box(scene, [0.034, 0.034, 0.89], [-0.05 + side * 0.156, 0.595 + end * 0.25, 0.445], alloy);
    }
  }
  // Shallow slats line the tray, inside its rigid rim.
  for (let j = 1; j < 12; j++) {
    box(scene, [0.228, 0.001, 0.0003], [0.005, 0.37 + j * 0.0225, 0.962], wicker).castShadow = false;
  }
  const parcel = new T.Group();
  const tape = material(0xffce88),
    white = material(0xfff4e0);
  box(parcel, size, [0, 0, 0], material(0xe67b24));
  box(parcel, [0.014, 0.0553, 0.0603], [0, 0, 0], tape);
  box(parcel, [0.028, 0.021, 0.0005], [0.034, 0, 0.0301], white);
  for (let i = 0; i < 7; i++)
    box(parcel, [0.001 + (i % 2) * 0.0005, 0.013, 0.0006], [0.025 + i * 0.003, 0, 0.03025], carbon);
  const target = new T.Group();
  const wire = new T.MeshBasicMaterial({ color: 0x008b57 });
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
      // Include the upstream spawn location, then frame the interception.
      // Any manual orbit, zoom or close-up suspends automatic framing.
      if (autoFrame) {
        const extra = Math.max(0, s.object[1] - 0.64);
        const scale = 1 + extra * 0.62;
        orbit.target.set(0.21, 0.08 + 0.5 * extra, 1.14);
        camera.position.set(0.21 + 1.77 * scale, 0.08 + 0.5 * extra + 0.14 * scale, 1.14 + 0.65 * scale);
        orbit.update();
      }
      beltMap.offset.y = (s.offset * 4) % 1;
      setPose(parcel, s.object, s.orientation);
      setPose(target, s.goal, s.rot);
      setPose(objectAxes, s.object, s.orientation);
      setPose(goalAxes, s.goal, s.rot);
      target.visible = !s.editing && !s.placed && !s.failed && s.phase !== 'release';
      objectAxes.visible = s.axes_visible;
      goalAxes.visible = s.axes_visible && target.visible;
      dirty = true;
      next = null;
    }
    if (dirty) {
      renderer.render(scene, camera);
      dirty = false;
    }
  });
  new ResizeObserver(() => {
    dirty = true;
  }).observe(canvas);
  return (data) => {
    next = data;
  };
}
