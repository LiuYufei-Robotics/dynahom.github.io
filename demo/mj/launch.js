// Keep the single-hand start picker and the renderer on the same front camera.
import { Matrix4, PerspectiveCamera, Quaternion, Vector3 } from './vendor/three.core.min.js';
import { size } from './controller.js?rev=2';

export const front = { eye: [2.19, 0.49, 1.95], target: [0.23, 0.26, 1.12], fov: 35 };

export function projection(camera) {
  camera.updateMatrixWorld();
  return new Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse).toArray();
}

function frontProjection() {
  const camera = new PerspectiveCamera(front.fov, 3 / 2, 0.01, 30);
  camera.up.set(0, 0, 1);
  camera.position.set(...front.eye);
  camera.lookAt(...front.target);
  return projection(camera);
}

// Test all eight corners, including the tape, with a 2.5% inset on each edge.
const corners = Array.from(
  { length: 8 },
  (_, i) => new Vector3(...size.map((v, j) => (i & (1 << j) ? 1 : -1) * (v / 2 + 0.001))),
);

export function inView(starts, matrix = frontProjection()) {
  const clip = new Matrix4().fromArray(matrix);
  const point = new Vector3(),
    rotation = new Quaternion(),
    center = new Vector3();
  return starts.filter(({ box, q: [w, x, y, z] }) => {
    center.fromArray(box);
    rotation.set(x, y, z, w);
    return corners.every((corner) => {
      point.copy(corner).applyQuaternion(rotation).add(center).applyMatrix4(clip);
      return Math.abs(point.x) <= 0.95 && Math.abs(point.y) <= 0.95 && Math.abs(point.z) <= 1;
    });
  });
}
