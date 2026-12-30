const isaac = new URLSearchParams(location.search).get('engine') === 'isaac';
let dispatch;
const $ = (id) => document.getElementById(id);
// The paper page and the standalone demo share this controller and the same API.
if (window.parent !== window) {
  document.documentElement.classList.add('embedded');

  const destination = location.protocol === 'file:' ? '*' : location.origin;
  const main = document.querySelector('main');
  new ResizeObserver(() => {
    parent.postMessage(
      { type: 'dynahom-demo-height', height: main.getBoundingClientRect().height },
      destination,
    );
  }).observe(main);
}
const phases = {
  intercept: 'Intercepting parcel',
  carry: 'Moving to tray',
  release: 'Releasing parcel',
  placed: 'Delivered',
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
      return state.editing || state.failed || state.placed;
    case 'randomize_object':
      return state.editing;
    case 'setup':
      return !state.editing;
    case 'pause':
      return !state.editing && !state.failed && !state.placed;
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
  const finished = state?.failed || state?.placed;
  $('start').hidden = !editing && !finished;
  if (!isaac) {
    for (const btn of document.querySelectorAll('button[data-speed]')) {
      btn.disabled = !state?.ready;
      if (state?.ready) btn.setAttribute('aria-pressed', String(btn.dataset.speed === state.profile));
    }
    if (state?.ready) {
      $('speed-value').textContent = Math.round(1000 * state.speed) + ' mm/s';
      $('reset-source').textContent =
        state.profile === '0' ? 'Stationary test' : state.edited ? 'Edited pose' : 'Isaac Lab reset';
      const select = $('start-id');
      select.disabled = select.hidden = state.profile === '0';
      if (!select.options.length) {
        for (let id = 0; id < state.reset_count; id++)
          select.add(new Option(String(id + 1).padStart(3, '0'), String(id)));
      }
      if (!select.hidden && select.dataset.active !== String(state.reset_id)) {
        select.value = select.dataset.active = String(state.reset_id);
      }
    }
    $('automatic').disabled = !state?.ready || Boolean(state?.travel && !finished);
  }
  $('start-label').textContent = state?.placed ? 'Run again' : state?.failed ? 'Retry grasp' : 'Start grasp';
  $('next').hidden = editing || Boolean(finished);
  $('subject').textContent = editing ? 'Parcel start pose' : 'Target pose';
  $('pause-label').textContent = state?.phase === 'paused' ? 'Resume' : 'Pause';
  $('axes').setAttribute('aria-pressed', String(Boolean(state?.axes_visible)));
  $('legend').hidden = editing || Boolean(finished) || state?.phase === 'release';
  for (const { axis, group, name, directions, unit, buttons } of rows) {
    group.hidden = editing && axis === 'z';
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
      ? isaac
        ? 'On table'
        : 'On belt'
      : state.placed
        ? 'In tray'
        : state.phase === 'release'
          ? 'Releasing'
          : state.failed
            ? state.holding
              ? 'Holding'
              : 'Missed'
            : state.holding
              ? 'Holding'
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
  for (const btn of document.querySelectorAll('button[data-speed]')) {
    btn.addEventListener('click', () => send({ command: 'speed', value: btn.dataset.speed }));
  }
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
if (location.protocol === 'file:') {
  unavailable('Open this page over HTTP to load the Web Worker and WASM files.');
} else if (isaac) {
  document.querySelector('h1').textContent = 'Tabletop manipulation';
  document.querySelector('.metrics div:last-child dt').textContent = 'Object lift';
  document.querySelector('.view-label').textContent = 'G1-D / Dex3 · Isaac Lab';
  document.querySelector('#placeholder strong').textContent = 'Connect to Isaac Lab';
  poll();
} else {
  import('./mj/browser.js')
    .then(({ openSimulator }) => {
      dispatch = openSimulator((next) => {
        if (state?.auto !== next.auto || next.travel) $('automatic').checked = next.auto;
        state = next;
        renderState();
      }, unavailable);
    })
    .catch((e) => unavailable(e.message));
}
