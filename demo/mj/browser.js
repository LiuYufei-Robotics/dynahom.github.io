import { createView } from './view.js';

export function openSimulator(receive, fail) {
  const worker = new Worker(new URL('simulation.js', import.meta.url), { type: 'module' });
  const canvas = document.querySelector('#scene');
  let draw,
    latest = 0,
    visible = true;
  const updateVisibility = () => worker.postMessage({ hidden: document.hidden || !visible });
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
  worker.onmessage = ({ data }) => {
    try {
      if (data.error) return stop(data.error);
      if (data.meshes) {
        draw = createView(canvas, data.meshes);
        canvas.hidden = false;
        document.querySelector('#camera').hidden = false;
        document.querySelector('#placeholder').hidden = true;
        return;
      }
      draw(data);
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
  updateVisibility();
  return (cmd) => worker.postMessage(cmd);
}
