const key = 'scout-saved-positions-v1';
const maxPositions = 32;

function validPosition(value) {
  return typeof value?.id === 'string' && typeof value.name === 'string' &&
    value.name.trim().length > 0 && value.name.length <= 40 &&
    Array.isArray(value.pulses) && value.pulses.length === 4 &&
    value.pulses.every(p => Number.isInteger(p) && p >= 500 && p <= 2500) &&
    Array.isArray(value.pins) && value.pins.length === 4 &&
    value.pins.every(p => Number.isInteger(p) && p >= 16 && p <= 21) && new Set(value.pins).size === 4;
}

export function capturePosition(state) {
  if (!state?.axes || state.axes.length !== 4 || !state.axes.every(a => a.enabled))
    throw Error('Enable all servos before saving a position.');
  if (state.axes.some(a => a.current_us !== a.target_us))
    throw Error('Wait until movement finishes before saving.');
  return {pulses:state.axes.map(a => a.current_us), pins:state.axes.map(a => a.gpio)};
}

export function recallPosition(position, state) {
  if (!validPosition(position)) throw Error('Invalid saved position.');
  if (!state?.axes || state.axes.length !== 4 || !state.axes.every(a => a.enabled))
    throw Error('Enable all servos to move to a saved position.');
  if (state.axes.some((a,i) => a.gpio !== position.pins[i]))
    throw Error('Servo pins changed. Update this position first.');
  if (state.axes.some((a,i) => position.pulses[i] < a.min_us || position.pulses[i] > a.max_us))
    throw Error('This position is outside the current servo limits.');
  return 'pose/' + position.pulses.join('/');
}

export function createPositionStore(storage) {
  let positions = [];
  const raw = storage.getItem(key);
  if (raw !== null) {
    const parsed = JSON.parse(raw);
    if (!Array.isArray(parsed) || parsed.length > maxPositions || !parsed.every(validPosition) ||
        new Set(parsed.map(p => p.id)).size !== parsed.length) throw Error('Saved positions could not be read.');
    positions = parsed;
  }
  function commit(next) {
    const result = storage.setItem(key, JSON.stringify(next));
    if(result?.then)return result.then(()=>{positions=next;});
    positions = next;
  }
  return {
    list:() => structuredClone(positions),
    save(name, state, id) {
      name = name.trim();
      if (!name || name.length > 40) throw Error('Enter a name (1–40 characters).');
      if (id && !positions.some(p => p.id === id)) throw Error('Position no longer exists.');
      if (!id && positions.length >= maxPositions) throw Error('Up to 32 positions can be saved.');
      if (positions.some(p => p.id !== id && p.name.toLowerCase() === name.toLowerCase()))
        throw Error('Choose a different name.');
      // getRandomValues also works on the board's plain HTTP origin.
      const next = {id:id || Array.from(crypto.getRandomValues(new Uint32Array(4)),
        n => n.toString(16).padStart(8,'0')).join(''), name, ...capturePosition(state)};
      return commit(id ? positions.map(p => p.id === id ? next : p) : [...positions,next]);
    },
    remove(id) { return commit(positions.filter(p => p.id !== id)); },
  };
}

export function createSavedPositions({capture, run, isPending, isCalibrating, storage}) {
  const $ = id => document.getElementById(id);
  let state, working = false, store;
  const rows = [];
  const message = text => { $('saved-position-status').textContent = text; };
  try { store = createPositionStore(storage); }
  catch { message('Device storage is unavailable or saved positions could not be read.'); }
  function updateButtons() {
    const blocked = working || isPending() || isCalibrating();
    const enabled = state?.axes?.length === 4 && state.axes.every(a => a.enabled);
    const settled = enabled && state.axes.every(a => a.current_us === a.target_us);
    $('save-position').disabled = !store || blocked || !settled;
    for (const row of rows) {
      row.move.disabled = blocked || !enabled;
      row.update.disabled = blocked || !settled;
      row.remove.disabled = working;
      try { recallPosition(row.position,state); row.move.title = ''; }
      catch(error) { row.move.disabled = true; row.move.title = error.message; }
    }
  }
  async function action(task) {
    if (working || isPending() || isCalibrating()) return;
    working = true; updateButtons();
    try { await task(); }
    catch(error) { message(error.message); }
    finally { working = false; updateButtons(); }
  }
  function renderList() {
    $('saved-position-list').replaceChildren(); rows.length = 0;
    const list = store?.list() || [];
    $('saved-position-empty').hidden = list.length > 0;
    for (const position of list) {
      const card = document.createElement('article'), heading = document.createElement('h2');
      heading.textContent = position.name;
      const actions = document.createElement('div'); actions.className = 'saved-position-actions';
      const row = {position};
      for (const [name,label] of [['move','Move'],['update','Update'],['remove','Delete']]) {
        const button = document.createElement('button'); button.textContent = label;
        button.setAttribute('aria-label', `${label} ${position.name}`);
        row[name] = button; actions.append(button);
      }
      row.move.onclick = () => action(async () => {
        await run(recallPosition(position,state)); message(`Moving to ${position.name}.`);
      });
      row.update.onclick = () => action(async () => {
        await store.save(position.name, await capture(), position.id); renderList(); message('Position updated.');
      });
      row.remove.onclick = () => action(async () => {
        await store.remove(position.id); renderList(); message('Position deleted.');
      });
      card.append(heading,actions); $('saved-position-list').append(card); rows.push(row);
    }
    updateButtons();
  }
  $('save-position').onclick = () => action(async () => {
    await store.save($('position-name').value, await capture());
    $('position-name').value = ''; renderList(); message('Position saved.');
  });
  renderList();
  return {
    update(data) { state = data; updateButtons(); },
    offline() { state = undefined; updateButtons(); },
  };
}
