import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import vm from 'node:vm';

const source = await readFile(new URL('../web/app.js', import.meta.url), 'utf8');
const settle = () => new Promise(resolve => setImmediate(resolve));

function boot() {
  const elements = new Map();
  const calls = [];
  const timers = new Map();
  let timerId = 0;
  let state = { brightness: 35, intensity: 65, enabled: true, saved: false };
  let failure = false;
  let gate;
  for (const name of ['brightness', 'intensity', 'enabled', 'save', 'status', 'brightness-value', 'intensity-value']) {
    const listeners = new Map();
    elements.set(name, {
      disabled: true, value: '', checked: false, textContent: '', captured: null,
      addEventListener(event, fn) { listeners.set(event, fn); },
      setPointerCapture(id) { this.captured = id; },
      fire(event, data = {}) { return listeners.get(event)?.(data); },
    });
  }
  vm.runInNewContext(source, {
    document: { querySelector: selector => elements.get(selector.slice(1)), getElementById: id => elements.get(id) },
    setTimeout: fn => { timers.set(++timerId, fn); return timerId; },
    clearTimeout: id => timers.delete(id),
    AbortSignal,
    fetch: async (path, options) => {
      calls.push({ path, method: options.method });
      if (gate) await gate;
      if (failure) return { ok: false, status: 500 };
      const match = path.match(/\/api\/lantern\/(brightness|intensity|enabled)\/(\d+)$/);
      if (match) state = { ...state, [match[1]]: match[1] === 'enabled' ? match[2] === '1' : Number(match[2]), saved: false };
      if (path.endsWith('/save')) state.saved = true;
      return { ok: true, json: async () => ({ ...state }) };
    },
  });
  return {
    elements, calls,
    get state() { return state; },
    fail(value) { failure = value; },
    block(value) { gate = value; },
    async tick() { const tasks = [...timers.values()]; timers.clear(); for (const fn of tasks) fn(); await settle(); },
  };
}

test('loads MCU settings and retains simultaneous slider updates during an in-flight command', async () => {
  const h = boot(); await settle();
  const brightness = h.elements.get('brightness');
  const intensity = h.elements.get('intensity');
  assert.equal(brightness.value, 35);
  brightness.fire('pointerdown', { pointerId: 1 });
  intensity.fire('pointerdown', { pointerId: 2 });
  let prevented = false;
  brightness.fire('pointerdown', { pointerId: 3, preventDefault() { prevented = true; } });
  assert.equal(prevented, true);
  assert.equal(brightness.captured, 1);
  assert.equal(intensity.captured, 2);
  let release;
  h.block(new Promise(resolve => { release = resolve; }));
  brightness.value = 45; brightness.fire('input'); await h.tick();
  intensity.value = 85; intensity.fire('input');
  brightness.value = 70; brightness.fire('input'); await h.tick();
  assert.equal(h.elements.get('save').disabled, true);
  h.block(null); release(); await settle(); await settle();
  assert.equal(h.state.brightness, 70);
  assert.equal(h.state.intensity, 85);
  assert.equal(h.elements.get('save').disabled, false);
  assert.equal(h.calls.filter(c => c.method === 'POST').length, 3);
  await h.elements.get('save').fire('click');
  assert.equal(h.state.saved, true);
  assert.match(h.elements.get('status').textContent, /saved on your lantern/);
});

test('reports failures without claiming settings were saved and permits retry', async () => {
  const h = boot(); await settle(); h.fail(true);
  await h.elements.get('save').fire('click');
  assert.match(h.elements.get('status').textContent, /500/);
  assert.equal(h.elements.get('save').disabled, false);
  assert.equal(h.elements.get('brightness').disabled, false);
  h.fail(false); await h.elements.get('save').fire('click');
  assert.equal(h.state.saved, true);
});

test('prevents changing controls during a save', async () => {
  const h = boot(); await settle();
  let release; h.block(new Promise(resolve => { release = resolve; }));
  const saving = h.elements.get('save').fire('click');
  assert.equal(h.elements.get('brightness').disabled, true);
  assert.equal(h.elements.get('intensity').disabled, true);
  h.block(null); release(); await saving;
  assert.equal(h.elements.get('brightness').disabled, false);
});
