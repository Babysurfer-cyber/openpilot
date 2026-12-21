import assert from 'node:assert/strict';
import test from 'node:test';
import { renderLibrary, refresh } from '../src/features/tools/model_library.js';
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.dataset = {}; this.events = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute() {}
  showModal() { this.open = true; }
  close() { this.open = false; }
  addEventListener(name, callback) { this.events[name] = callback; }
  querySelector(tag) { return this.children.find(e => e.tag === tag) || this.children.map(e => e.querySelector?.(tag)).find(Boolean); }
}
function setupDocument() {
  const elements = new Map();
  for (const id of ['externalModelLibrary', 'modelLibraryDialog', 'modelLibraryEditor', 'modelLibraryTitle', 'btnCloseModelLibrary']) {
    elements.set(id, new Element('div'));
  }
  globalThis.document = { getElementById: id => elements.get(id), createElement: tag => new Element(tag) };
  return { root: elements.get('externalModelLibrary'), editor: elements.get('modelLibraryEditor'), elements };
}
const library = { internal: 'Scarab', internal_models: { cd210: 'CD210', scarab: 'Scarab', 'k-model': 'K-model Nav' },
  internal_noo: ['k-model'], internal_effective: 'scarab', internal_selected: 'scarab', internal_failed: false };
function save(t) {
  const old = { document: globalThis.document, postJson: globalThis.postJson, getJson: globalThis.getJson };
  t.after(() => Object.assign(globalThis, old));
}

test('summary and dialog show only the built-in models with Scarab selected', t => {
  save(t);
  const { root, editor, elements } = setupDocument();
  globalThis.getJson = async () => ({ library });
  renderLibrary(library);
  const select = editor.querySelector('select');
  assert.deepEqual(select.children.map(x => x.value), ['cd210', 'scarab', 'k-model']);
  assert.deepEqual(select.children.map(x => x.textContent), ['CD210', 'Scarab', 'K-model Nav · NOO supported']);
  assert.equal(select.value, 'scarab');
  assert.equal(root.querySelector('strong').textContent, 'Scarab');
  assert.equal(root.querySelector('p').textContent, 'Driving model Scarab');
  assert.equal(root.querySelector('button').id, 'btnChangeModel');
  assert.equal(root.querySelector('button').textContent, 'Change model');
  assert.equal(root.children.length, 2);
  root.querySelector('button').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, true);
  elements.get('btnCloseModelLibrary').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, false);
});

test('selection saves the next boot model and keeps the in-flight choice across polls', async t => {
  save(t);
  const { root, editor } = setupDocument();
  let finish;
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push({ url, body });
    return new Promise(resolve => { finish = resolve; });
  };
  renderLibrary(library, true);
  const choice = editor.querySelector('select');
  choice.value = 'cd210';
  const saving = choice.events.change();
  renderLibrary({ ...library, internal_failed: false });
  assert.ok(choice.disabled);
  assert.equal(editor.querySelector('select'), choice);
  finish({ library: { ...library, internal_selected: 'cd210' } });
  await saving;
  assert.deepEqual(calls, [{ url: '/api/model/library', body: { action: 'select_internal', model: 'cd210' } }]);
  assert.equal(editor.querySelector('select').value, 'cd210');
  assert.match(root.querySelector('p').textContent, /Scarab → CD210/);
  assert.ok(editor.children.some(x => x.textContent === 'Saved. Restart comma to apply.'));
});

test('failed selection restores the saved choice', async t => {
  save(t);
  const { editor } = setupDocument();
  globalThis.postJson = async () => { throw new Error('offline'); };
  renderLibrary(library, true);
  const choice = editor.querySelector('select');
  choice.value = 'cd210';
  await choice.events.change();
  assert.equal(editor.querySelector('select').value, 'scarab');
  assert.ok(!editor.querySelector('select').disabled);
});

test('an internal model start failure is reported and refresh reads the library endpoint', async t => {
  save(t);
  const { root, editor } = setupDocument();
  const urls = [];
  globalThis.getJson = async url => {
    urls.push(url);
    return { ok: true, library: { ...library, internal: 'CD210', internal_effective: 'cd210', internal_failed: true } };
  };
  await refresh();
  assert.deepEqual(urls, ['/api/model/library']);
  assert.match(root.querySelector('p').textContent, /Internal model failed to start/);
  assert.ok(editor.children.some(x => x.textContent === 'Internal model failed to start. Using CD210.'));
});

test('K-model Nav is a NOO internal choice that saves for the next boot', async t => {
  save(t);
  const { root, editor } = setupDocument();
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push(body);
    return { library: { ...library, internal_selected: 'k-model' } };
  };
  renderLibrary(library, true);
  const choice = editor.querySelector('select');
  choice.value = 'k-model';
  await choice.events.change();
  assert.deepEqual(calls, [{ action: 'select_internal', model: 'k-model' }]);
  assert.equal(editor.querySelector('select').value, 'k-model');
  assert.equal(root.querySelector('strong').textContent, 'K-model Nav');
  assert.match(root.querySelector('p').textContent, /Scarab → K-model Nav/);
});

// ms-xy1.0: downloadable sunnypilot models share the list (openpilot/sunnypilot/models/selection.py).
const ACK = 'This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.';
const models = {
  effective: 'scarab', effective_name: 'Scarab', pending: 'scarab', pending_name: 'Scarab', selected: 'scarab',
  choices: [
    { id: 'cd210', name: 'CD210', noo: false, downloaded: true },
    { id: 'scarab', name: 'Scarab', noo: false, downloaded: true },
    { id: 'k-model', name: 'K-model Nav', noo: true, downloaded: true },
    { id: 'sunnypilot:a1', name: 'sunnypilot · Model A', noo: false, downloaded: true },
    { id: 'sunnypilot:b2', name: 'sunnypilot · Model B', noo: false, downloaded: false },
  ],
  downloading: '', downloading_name: '', failed: false, sunnypilot_missing: false, acknowledgment: ACK,
};

test('sunnypilot models are listed with the license notice and save for the next boot', async t => {
  save(t);
  const { root, editor } = setupDocument();
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push(body);
    return { library: { ...library, internal_selected: 'sunnypilot',
      models: { ...models, pending: 'sunnypilot', pending_name: 'sunnypilot · Model B', selected: 'sunnypilot:b2',
                downloading: 'sunnypilot:b2', downloading_name: 'Model B' } } };
  };
  renderLibrary({ ...library, models }, true);
  const choice = editor.querySelector('select');
  assert.deepEqual(choice.children.map(x => x.value), ['cd210', 'scarab', 'k-model', 'sunnypilot:a1', 'sunnypilot:b2']);
  assert.deepEqual(choice.children.slice(3).map(x => x.textContent), ['sunnypilot · Model A', 'sunnypilot · Model B · download']);
  assert.ok(editor.children.some(x => x.textContent === ACK));
  choice.value = 'sunnypilot:b2';
  await choice.events.change();
  assert.deepEqual(calls, [{ action: 'select_internal', model: 'sunnypilot:b2' }]);
  const saved = editor.querySelector('select');
  assert.equal(saved.value, 'sunnypilot:b2');
  assert.equal(saved.children[4].textContent, 'sunnypilot · Model B');
  assert.match(root.querySelector('p').textContent, /Scarab → sunnypilot · Model B/);
  assert.ok(editor.children.some(x => x.textContent === 'Downloading Model B'));
});

test('a boot without the sunnypilot download reports Scarab', t => {
  save(t);
  const { editor } = setupDocument();
  renderLibrary({ ...library, models: { ...models, pending: 'sunnypilot', pending_name: 'sunnypilot', selected: 'sunnypilot',
                                        sunnypilot_missing: true } }, true);
  const choice = editor.querySelector('select');
  assert.equal(choice.value, 'sunnypilot');
  assert.equal(choice.children.at(-1).value, 'sunnypilot');
  assert.ok(editor.children.some(x => x.textContent === 'The sunnypilot model is not downloaded. Using Scarab.'));
});
