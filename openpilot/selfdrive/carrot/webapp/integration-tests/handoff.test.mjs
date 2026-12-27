import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { stageHandoff } from '../deploy/handoff.mjs';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline } from '../deploy/offline.mjs';

const arch = { x64: 'x86_64', arm64: 'aarch64' }[process.arch];
const archive = join(process.env.RUNNER_TEMP ?? 'out', 'carrot-web-' + arch + '.tar.gz');

test('the package of another build is refused', t => {
  const temp = mkdtempSync(join(tmpdir(), 'carrot-handoff-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  const root = join(temp, 'carrot');
  const commit = execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  const expected = { arch, commit, sha256: digest(archive) };
  for (const wrong of [{ arch: arch === 'aarch64' ? 'x86_64' : 'aarch64' },
    { commit: '0'.repeat(40) }, { sha256: '0'.repeat(64) }]) {
    assert.throws(() => stageHandoff(root, archive, { ...expected, ...wrong }), assert.AssertionError);
    assert.ok(!existsSync(root));
  }
  stageHandoff(root, archive, expected);
  assert.equal(digest(join(root, 'web/index.html')), digest('web/apps/web/dist-handoff/index.html'));
  assert.throws(() => stageHandoff(root, archive, expected), { code: 'EEXIST' });
});

// The device moves over with one Git Pull of the Python web and a reboot, and
// by then the branch has commits that came after the delivery.
test('one Git Pull of the Python web starts the native web on a branch that has moved on', t => {
  const temp = mkdtempSync(join(tmpdir(), 'carrot-first-move-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  const { openpilot_commit: commit } = JSON.parse(execFileSync('tar', ['-xOzf', archive, './manifest.json']));
  const root = join(temp, 'carrot');
  stageOffline(root, archive, { format: 2, arch, commit, sha256: digest(archive), tree: '0'.repeat(64) });
  const checkout = join(temp, 'openpilot');
  execFileSync('/usr/bin/python3', ['-B', 'integration-tests/legacy-pull.py', root, checkout], { stdio: 'inherit' });
  execFileSync('bash', ['integration-tests/boot.sh', '--first-move', checkout], { stdio: 'inherit' });
});
