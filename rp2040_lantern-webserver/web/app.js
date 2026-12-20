const controls = ['brightness', 'intensity', 'enabled'];
const status = document.querySelector('#status');
const save = document.querySelector('#save');
const pending = new Map();
let running = false;
let ready = false;
let timer;

function render(state) {
  for (const name of controls) {
    const input = document.getElementById(name);
    if (name === 'enabled') input.checked = state.enabled;
    else {
      input.value = state[name];
      document.getElementById(`${name}-value`).value = `${state[name]}%`;
    }
    input.disabled = false;
  }
  ready = true;
  save.disabled = false;
  status.textContent = state.saved ? 'Settings saved on your lantern.' : 'Ready. Save to remember these settings after power off.';
}

async function request(path, method = 'GET') {
  const response = await fetch(path, { method, cache: 'no-store', signal: AbortSignal.timeout(5000) });
  if (!response.ok) throw new Error(`Device returned ${response.status}. Wait a moment and try again.`);
  return response.json();
}

// Keep the latest value for each control, preserving concurrent finger inputs.
async function flush() {
  if (running || !ready) return;
  running = true;
  try {
    while (pending.size) {
      const [name, value] = pending.entries().next().value;
      pending.delete(name);
      await request(`/api/lantern/${name}/${value}`, 'POST');
    }
    status.textContent = 'Light updated. Save to remember after power off.';
  } catch (error) {
    status.textContent = `${error.message} Change a control again to retry.`;
  } finally {
    running = false;
    save.disabled = pending.size > 0;
  }
}

for (const name of controls) {
  const input = document.getElementById(name);
  let owner = null;
  input.addEventListener('pointerdown', event => {
    if (owner !== null && owner !== event.pointerId) { event.preventDefault(); return; }
    owner = event.pointerId;
    input.setPointerCapture(event.pointerId);
  });
  for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    input.addEventListener(event, e => { if (owner === e.pointerId) owner = null; });
  }
  input.addEventListener('input', () => {
    const value = name === 'enabled' ? Number(input.checked) : Number(input.value);
    if (name !== 'enabled') document.getElementById(`${name}-value`).value = `${value}%`;
    pending.set(name, value);
    save.disabled = true;
    clearTimeout(timer);
    timer = setTimeout(flush, 60);
  });
}
save.addEventListener('click', async () => {
  save.disabled = true;
  for (const name of controls) document.getElementById(name).disabled = true;
  try {
    render(await request('/api/lantern/save', 'POST'));
  } catch (error) { status.textContent = error.message; }
  finally {
    save.disabled = false;
    for (const name of controls) document.getElementById(name).disabled = false;
  }
});
async function connect() {
  try { render(await request('/api/lantern.json')); }
  catch { status.textContent = 'Connect the lantern by USB. Retrying…'; setTimeout(connect, 3000); }
}
connect();
