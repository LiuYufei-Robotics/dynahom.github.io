import { createView } from './view.js?rev=2';

function startWorker(mode) {
  const url = new URL('simulation.js?rev=2', import.meta.url);
  url.searchParams.set('scene', mode);
  const start = new URLSearchParams(location.search).get('start');
  if (mode === 'franka' && start) url.searchParams.set('start', start);
  return new Worker(url, { type: 'module' });
}

export function openSimulator(receive, fail, mode = 'single', bundle) {
  const worker = bundle ? bundle.startWorker() : startWorker(mode);
  const assets = ['desktop', 'franka'].includes(mode) ? loadObjects(bundle) : Promise.resolve(null);
  const canvas = document.querySelector('#scene');
  let view,
    latest = 0,
    visible = false,
    rendered = false,
    firstFrame = true;
  const updateVisibility = () => worker.postMessage({ hidden: document.hidden || !visible || !rendered });
  document.addEventListener('visibilitychange', updateVisibility);
  new IntersectionObserver(([e]) => {
    visible = e.isIntersecting;
    updateVisibility();
  }).observe(canvas.parentElement);
  function stop(error) {
    worker.terminate();
    fail(error);
  }
  worker.onerror = (e) => stop(e.message || 'Cannot start Web Worker');
  worker.onmessage = async ({ data }) => {
    try {
      if (data.error) return stop(data.error);
      if (data.meshes) {
        view = createView(canvas, data.meshes, data.mode, data.size, await assets);
        worker.postMessage({ ready: true });
        canvas.hidden = false;
        document.querySelector('#camera').hidden = false;
        document.querySelector('#placeholder').hidden = true;
        return;
      }
      view.draw(data);
      if (firstFrame) {
        // Wait for the first paint, including mesh upload and shader compilation.
        // A slow renderer should still show the launch before the robot moves.
        firstFrame = false;
        requestAnimationFrame(() =>
          requestAnimationFrame(() => {
            rendered = true;
            updateVisibility();
          }),
        );
      }
      const now = performance.now();
      if (
        data.changed ||
        now - latest >= 90 ||
        data.state.phase !== canvas.dataset.phase ||
        data.state.axes_visible !== canvas.axes
      ) {
        latest = now;
        canvas.dataset.phase = data.state.phase;
        canvas.dataset.steps = data.state.steps;
        canvas.dataset.speed = Math.round(1000 * data.state.speed);
        canvas.dataset.profile = data.state.profile;
        canvas.dataset.heading = data.state.heading ?? '';
        canvas.dataset.goal = data.state.goal.join(',');
        canvas.dataset.goalRotation = data.state.rot.join(',');
        canvas.dataset.start = data.state.reset_id ?? '';
        canvas.dataset.parcelY = data.state.object[1];
        canvas.axes = data.state.axes_visible;
        receive(data.state);
      } else if (data.state.paused || data.state.editing || data.state.phase === 'paused')
        receive(data.state);
    } catch (e) {
      stop(e.message);
    }
  };
  assets.catch((e) => stop(e.message));
  updateVisibility();
  return (cmd) => {
    if (mode === 'single' && ['reset', 'speed', 'randomize_object'].includes(cmd.command)) {
      worker.postMessage({ ...cmd, projection: view.projection() });
    } else worker.postMessage(cmd);
  };
}

async function loadObjects(bundle) {
  const name = 'dex3-objects.bin.gz';
  const response = bundle ? new Response(bundle.objects) : await fetch(new URL(name, import.meta.url));
  if (!response.ok) throw Error('Could not load the object library');
  const bytes = new Uint8Array(await response.arrayBuffer());
  if (bytes[0] !== 31 || bytes[1] !== 139) return bytes;
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}
