// The host runs the checkout's own selection module. This stand-in keeps its contract without any model file.
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';

const selection = `import json, pathlib
FILE = pathlib.Path(__file__).parents[4] / 'model-choice.json'  # like Params, outside the checkout
NAMES = {'scarab': 'Scarab', 'k-model': 'K-model Nav', 'sunnypilot:fixture': 'Fixture Model'}
def status(params):
  chosen = json.loads(FILE.read_text()) if FILE.exists() else 'scarab'
  waiting = chosen if chosen.startswith('sunnypilot:') else ''
  return {'effective': 'scarab', 'effective_name': 'Scarab', 'pending': chosen.split(':')[0], 'pending_name': NAMES[chosen],
          'selected': chosen, 'active_sunnypilot': '', 'failed': False, 'sunnypilot_missing': False,
          'choices': [{'id': key, 'name': name, 'noo': key == 'k-model', 'downloaded': ':' not in key} for key, name in NAMES.items()],
          'downloading': waiting, 'downloading_name': NAMES.get(waiting, ''), 'acknowledgment': 'Fixture notice.'}
def select(params, choice):
  if choice not in NAMES: raise ValueError('unknown driving model')
  FILE.write_text(json.dumps(choice))
`;

/** Untracked files of a checkout. The update tests look at tracked ones only. */
export function prepareModels(root) {
  // A read must leave the fixture as it was. Python would add its compiled files.
  process.env.PYTHONDONTWRITEBYTECODE = '1';
  for (const [path, text] of [['common/params.py', 'class Params: pass\n'], ['sunnypilot/models/selection.py', selection]]) {
    const file = join(root, 'checkout/openpilot', path);
    mkdirSync(dirname(file), { recursive: true });
    writeFileSync(file, text);
  }
  writeFileSync(join(root, 'checkout/.git/info/exclude'), 'openpilot/common/params.py\nopenpilot/sunnypilot/\n__pycache__/\n');
}

export async function verifyModels(root, api) {
  const path = 'system/models';
  const first = await api(path);
  assert.equal(first.effective_name, 'Scarab');
  assert.deepEqual(first.choices.map(({ id, downloaded }) => [id, downloaded]),
    [['scarab', true], ['k-model', true], ['sunnypilot:fixture', false]]);
  const change = (id, expected, status) => api(path, 'PATCH', { id, expected }, status);
  const other = first.selected === 'k-model' ? 'scarab' : 'k-model';
  assert.equal((await change(other, 'sunnypilot:fixture', 409)).code, 'CONFLICT');
  assert.equal((await change('unknown', first.selected, 400)).code, 'INVALID_REQUEST');
  const saved = await change('sunnypilot:fixture', first.selected);
  assert.equal(saved.effective_name, 'Scarab');
  assert.equal(saved.selected, 'sunnypilot:fixture');
  assert.equal(saved.downloading_name, 'Fixture Model');
  const file = join(root, 'model-choice.json');
  assert.equal(JSON.parse(readFileSync(file)), 'sunnypilot:fixture');
  assert.deepEqual(await api(path), saved);
  console.log('Model host passed: stale and unknown choices refused, next boot changed by the checkout itself');
}
