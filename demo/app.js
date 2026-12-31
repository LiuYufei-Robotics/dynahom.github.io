const isaac = new URLSearchParams(location.search).get('engine') === 'isaac';
const demoBase = new URL('.', document.currentScript.src);
let dispatch;
const $ = (id) => document.getElementById(id);
const embeddedMode = document.documentElement.dataset.embeddedMode;
const requested = embeddedMode || new URLSearchParams(location.search).get('scene');
const mode = !isaac && ['dual', 'desktop', 'franka'].includes(requested) ? requested : 'single';
const dual = mode === 'dual',
  panda = mode === 'franka',
  desk = mode === 'desktop' || panda;
const robot = panda ? 'Franka Panda' : dual ? 'G1-D / Dual Dex3' : 'G1-D / Dex3';
const heading = {
  single: 'Conveyor tracking',
  dual: 'Bimanual lift',
  desktop: 'Three-finger grasp',
  franka: 'Parallel-jaw grasp',
}[mode];
document.title = heading + ' · DynaHOM';
document.body.dataset.mode = mode;
$('scenes').hidden = isaac;
document.querySelector('[data-scene="' + mode + '"]').setAttribute('aria-current', 'page');
document.querySelector('h1').textContent = heading;
document.querySelector('.robot').textContent = robot;
document.querySelector('.view-label').textContent = robot + ' · MuJoCo';
document.querySelector('#placeholder strong').textContent = 'Loading ' + robot;
$('replay').hidden = isaac;
if (mode !== 'single') {
  document.querySelector('#conveyor label').hidden = true;
  document.querySelector('.object-row').hidden = dual;
  if (!dual) {
    $('conveyor').setAttribute('aria-label', 'Object launch');
    $('start-id').setAttribute('aria-label', 'Isaac Lab object launch');
    $('start-id').title = 'Choose an Isaac Lab launch';
    $('speed-value').title = 'Launch speed';
    $('setup').textContent = 'Set up object';
    $('setup').title = 'Adjust the launch position and orientation';
  }
  document.querySelector('.metrics div:last-child dt').textContent = desk
    ? 'Lift above table'
    : 'Lift above belt';
  if (dual) {
    $('subject').textContent = 'Target position';
    document.querySelector('#angle').parentNode.hidden = true;
    $('legend').lastChild.textContent = ' Center target';
  }
}
// The paper page and the standalone demo share this controller and the same API.
if (window.parent !== window) {
  document.documentElement.classList.add('embedded');

  const destination = self.origin === 'null' ? '*' : self.origin;
  if (embeddedMode) {
    for (const link of document.querySelectorAll('#scenes [data-scene]')) {
      link.href = new URL('index.html?scene=' + link.dataset.scene, demoBase);
      link.addEventListener('click', (event) => {
        if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
        event.preventDefault();
        parent.postMessage({ type: 'dynahom-select', scene: link.dataset.scene }, destination);
      });
    }
  }
  const main = $('experience');
  new ResizeObserver(() => {
    parent.postMessage(
      { type: 'dynahom-demo-height', scene: mode, height: main.getBoundingClientRect().height },
      destination,
    );
  }).observe(main);
}
const phases = {
  intercept: panda ? 'Intercepting object' : 'Intercepting parcel',
  starting: 'Loading simulator',
  setup: 'Placing object',
  grasping: 'Grasping',
  failed: 'Try again',
  tracking: 'Tracking target',
  reached: 'Target reached',
  paused: 'Paused',
};
const actions = ['next', 'setup', 'randomize_object', 'start', 'pause', 'reset', 'axes'];
const rows = [
  { axis: 'y', name: 'Side', labels: ['←', '→'], directions: ['left', 'right'] },
  { axis: 'x', name: 'Depth', labels: ['Far', 'Near'], directions: ['away from viewer', 'toward viewer'] },
  { axis: 'z', name: 'Height', labels: ['↓', '↑'], directions: ['down', 'up'] },
  { axis: 'roll', name: 'Roll' },
  { axis: 'pitch', name: 'Pitch' },
  { axis: 'yaw', name: 'Yaw' },
];
let state = null;
let sending = false;
let frameURL = null;

for (const row of rows) {
  const rotation = !row.directions;
  const group = document.createElement('div');
  group.className = 'axis-row';
  const label = document.createElement('span');
  label.textContent = row.name;
  const unit = document.createElement('small');
  label.append(unit);
  const buttons = [-1, 1].map((direction, index) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = rotation ? ['−', '+'][index] : row.labels[index];
    button.disabled = true;
    button.addEventListener('click', () => adjust(row.axis, direction));
    return button;
  });
  group.append(buttons[0], label, buttons[1]);
  $(rotation ? 'rotate' : 'move').append(group);
  Object.assign(row, { group, unit, buttons });
}

function allowed(command) {
  if (!state?.ready || sending) return false;
  switch (command.command) {
    case 'next':
      return state.can_next;
    case 'adjust':
      return command.subject === 'object' ? state.editing : state.can_next;
    case 'start':
      return state.editing || state.failed;
    case 'randomize_object':
      return state.editing;
    case 'setup':
      return !state.editing;
    case 'pause':
      return !state.editing && !state.failed;
    default:
      return true;
  }
}

function displayControls() {
  const editing = Boolean(state?.editing);
  const subject = editing ? 'object' : 'goal';
  for (const action of actions) $(action).disabled = !allowed({ command: action });
  for (const id of ['next', 'setup']) $(id).hidden = editing;
  for (const id of ['start', 'randomize_object']) $(id).hidden = !editing;
  const finished = state?.failed;
  $('start').hidden = !editing && !finished;
  if (!isaac) {
    $('replay').disabled = !state?.ready;
    $('rotate-section').hidden = dual && !editing;
    document.querySelector('.pose-inputs').classList.toggle('position-only', dual && !editing);
    if (state?.ready) {
      $('speed-value').textContent = Math.round(1000 * state.speed) + ' mm/s';
      if (state.asset) {
        const names = { wbottle: 'Bottle', dbottle: 'Bottle', beer: 'Beer bottle', fcan: 'Can' };
        const label = state.label
          .replace(/(\d+)$/, ' $1')
          .replace(/^[a-z]+/, (key) => names[key] || key[0].toUpperCase() + key.slice(1));
        $('asset-name').textContent = label;
        $('asset-name').title = state.label + ' · ' + state.asset;
        $('heading-value').textContent = 'Heading ' + Math.round(state.heading) + '°';
      }
      $('reset-source').textContent =
        state.profile === '0'
          ? 'Stationary test'
          : state.edited
            ? 'Edited pose'
            : desk
              ? 'DOM reset'
              : 'Isaac Lab reset';
      const select = $('start-id');
      select.disabled = select.hidden = mode === 'single' && state.profile === '0';
      const listKey = state.reset_ids ? state.profile : 'all';
      if (!select.hidden && select.dataset.list !== listKey) {
        const items = document.createDocumentFragment();
        for (const id of state.reset_ids ?? Array.from({ length: state.reset_count }, (_, i) => i))
          items.append(new Option(String(id + 1).padStart(desk ? 4 : 3, '0'), String(id)));
        select.replaceChildren(items);
        select.dataset.list = listKey;
        delete select.dataset.active;
      }
      if (!select.hidden && select.dataset.active !== String(state.reset_id)) {
        select.value = select.dataset.active = String(state.reset_id);
      }
    }
    $('automatic').disabled = !state?.ready;
  }
  $('start-label').textContent = state?.failed ? 'Retry grasp' : 'Start grasp';
  $('next').hidden = editing || Boolean(finished);
  $('subject').textContent = editing
    ? desk
      ? 'Object start pose'
      : 'Parcel start pose'
    : dual
      ? 'Target position'
      : 'Target pose';
  $('pause-label').textContent = state?.phase === 'paused' ? 'Resume' : 'Pause';
  $('axes').setAttribute('aria-pressed', String(Boolean(state?.axes_visible)));
  $('legend').hidden = state?.goal_hidden || editing || Boolean(finished);
  for (const { axis, group, name, directions, unit, buttons } of rows) {
    group.hidden =
      (editing && (axis === 'z' || (mode !== 'single' && !directions && axis !== 'yaw'))) ||
      (dual && !editing && !directions);
    const degrees = editing && axis !== 'yaw' ? 90 : 15;
    unit.textContent = directions ? '' : degrees + '°';
    buttons.forEach((button, index) => {
      const verb = directions
        ? 'Move ' + subject + ' ' + directions[index] + ' 3 cm'
        : name + ' ' + subject + ' ' + (index ? '+' : '−') + degrees + '°';
      button.title = verb;
      button.setAttribute('aria-label', verb);
      button.disabled = group.hidden || !allowed({ command: 'adjust', subject });
    });
  }
}

function renderState() {
  $('phase').textContent = phases[state.phase] || state.phase;
  $('message').textContent = state.message;
  $('connection').textContent = state.message;
  $('count').textContent = state.goal_number ?? '—';
  $('error').textContent =
    state.position_error_m == null ? '—' : (state.position_error_m * 100).toFixed(1) + ' cm';
  $('angle').textContent = state.angle_error_deg == null ? '—' : state.angle_error_deg.toFixed(1) + '°';
  $('lift').textContent = state.lift_m == null ? '—' : (state.lift_m * 100).toFixed(1) + ' cm';
  $('grasp').textContent = !state.ready
    ? '—'
    : state.editing
      ? isaac || desk
        ? 'On table'
        : 'On belt'
      : state.holding
        ? 'Holding'
        : state.failed
          ? 'Missed'
          : 'Acquiring';
  document.querySelector('.status').dataset.phase = state.phase;
  displayControls();
}

async function poll() {
  try {
    const options = () => ({ cache: 'no-store', signal: AbortSignal.timeout(5000) });
    const response = await fetch('/api/state', options());
    if (!response.ok) throw new Error('Waiting for the local simulator.');
    state = await response.json();
    renderState();
    if (state.ready) {
      const frame = await fetch('/api/frame', options());
      if (!frame.ok) throw new Error('Simulation image unavailable.');
      const previous = frameURL;
      frameURL = URL.createObjectURL(await frame.blob());
      $('frame').src = frameURL;
      if (previous) URL.revokeObjectURL(previous);
    }
    $('frame').hidden = !state.ready;
    $('placeholder').hidden = Boolean(state.ready);
  } catch (error) {
    state = { phase: 'Disconnected', message: error.message };
    renderState();
    $('frame').hidden = true;
    $('placeholder').hidden = false;
  } finally {
    setTimeout(poll, state?.ready ? 100 : 2000);
  }
}

async function send(command) {
  if (!allowed(command)) return;
  if (dispatch) return dispatch(command);
  sending = true;
  try {
    const response = await fetch('/api/command', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(command),
      signal: AbortSignal.timeout(5000),
    });
    if (!response.ok) throw new Error('The simulator could not queue the command. Try again.');
  } catch (error) {
    $('message').textContent = error.message;
  } finally {
    sending = false;
    displayControls();
  }
}

function adjust(axis, direction, subject = state?.editing ? 'object' : 'goal') {
  return send({ command: 'adjust', subject, axis, direction });
}

$('conveyor').hidden = isaac;
if (!isaac) {
  $('replay').addEventListener('click', () => send({ command: 'replay' }));
  $('start-id').addEventListener('change', (e) => send({ command: 'sample', value: Number(e.target.value) }));
  $('automatic').addEventListener('change', (e) => send({ command: 'auto', value: e.target.checked }));
}
for (const action of actions) $(action).addEventListener('click', () => send({ command: action }));
const keys = {
  a: ['y', -1, 'object'],
  d: ['y', 1, 'object'],
  w: ['x', -1, 'object'],
  s: ['x', 1, 'object'],
  arrowleft: ['y', -1, 'goal'],
  arrowright: ['y', 1, 'goal'],
  arrowdown: ['z', -1, 'goal'],
  arrowup: ['z', 1, 'goal'],
  '[': ['x', -1, 'goal'],
  ']': ['x', 1, 'goal'],
  q: ['yaw', -1],
  e: ['yaw', 1],
};
$('viewport').addEventListener('keydown', (event) => {
  if (event.ctrlKey || event.metaKey || event.altKey || event.repeat) return;
  const key = event.key.toLowerCase();
  if (event.target.closest('button')) return;
  const action = {
    r: state?.editing ? 'randomize_object' : 'next',
    ' ': 'pause',
    backspace: 'reset',
    enter: 'start',
    x: 'axes',
  }[key];
  if (!action && !keys[key]) return;
  event.preventDefault();
  if (action) send({ command: action });
  else adjust(...keys[key]);
});
$('viewport').addEventListener('pointerdown', () => $('viewport').focus());
function unavailable(reason) {
  state = { ready: false, phase: 'Unavailable', message: reason };
  $('scene').hidden = true;
  $('camera').hidden = true;
  $('placeholder').hidden = false;
  document.querySelector('#placeholder strong').textContent = 'Cannot start the simulator';
  renderState();
}
displayControls();
function loadBundle() {
  return new Promise((resolve, reject) => {
    const script = document.createElement('script');
    script.src = new URL('portable.js?rev=4', demoBase);
    script.onload = () => resolve(script);
    script.onerror = () => reject(Error('Could not load the browser simulator. Please reload the page.'));
    document.head.append(script);
  }).then((script) =>
    script.loadScene(mode, (message) => {
      $('connection').textContent = $('message').textContent = message;
    }),
  );
}
async function startSimulator() {
  // The mirror can serve the page, worker and ONNX module with different policies.
  let bundled = Boolean(embeddedMode) || self.origin === 'null' ||
    demoBase.hostname === 'anonymous.4open.science';
  function failed(reason) {
    if (!bundled && /\.mjs\b|module script|dynamically imported module|no available backend/i.test(reason)) {
      bundled = true;
      $('connection').textContent = 'Loading the bundled simulator…';
      launch();
    } else unavailable(reason);
  }
  async function launch() {
    try {
      const { openSimulator, bundle } = bundled ? await loadBundle() : await import('./mj/browser.js?rev=2');
      dispatch = openSimulator(
        (next) => {
          if (state?.auto !== next.auto) $('automatic').checked = next.auto;
          state = next;
          renderState();
        },
        failed,
        mode,
        bundle,
      );
    } catch (error) {
      failed(error.message);
    }
  }
  await launch();
}
if (location.protocol === 'file:') {
  unavailable('Open this page over HTTP to load the Web Worker and WASM files.');
} else if (isaac) {
  document.querySelector('h1').textContent = 'Tabletop manipulation';
  document.querySelector('.metrics div:last-child dt').textContent = 'Object lift';
  document.querySelector('.view-label').textContent = 'G1-D / Dex3 · Isaac Lab';
  document.querySelector('#placeholder strong').textContent = 'Connect to Isaac Lab';
  poll();
} else {
  startSimulator();
}
