import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/models/labels.ts';

export async function checkModels(page, base, checkAccessibility) {
  const url = base + '/system/models';
  const api = base + '/api/v1/system/models';
  const capabilities = base + '/api/v1/capabilities';
  const choice = (id, name, noo = false, downloaded = true) => ({ id, name, noo, downloaded });
  const snapshot = {
    effective: 'scarab', effective_name: 'Scarab', pending: 'scarab', pending_name: 'Scarab', selected: 'scarab',
    active_sunnypilot: '', failed: false, sunnypilot_missing: false, downloading: '', downloading_name: '',
    choices: [
      choice('scarab', 'Scarab'), choice('k-model', 'K-model Nav', true),
      choice('sunnypilot:sc', 'SC Model'), choice('sunnypilot:chronos', 'Chronos 1.1', false, false),
    ],
    acknowledgment: 'sunnypilot models are provided by sunnypilot.',
  };
  const writes = [];
  let status = 200;
  const features = async route => {
    const request = route.request();
    assert.equal(request.method(), 'GET');
    assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
    const data = await (await route.fetch()).json();
    data.supported_features.push('get_models', 'select_model');
    return route.fulfill({ json: data });
  };
  const respond = route => {
    const request = route.request();
    if (request.method() !== 'GET') {
      assert.equal(request.method(), 'PATCH');
      const body = request.postDataJSON();
      writes.push(body);
      if (status !== 200) return route.fulfill({ status, json: {} });
      const item = snapshot.choices.find(item => item.id === body.id);
      Object.assign(snapshot, { selected: item.id, pending_name: item.name });
      if (!item.downloaded) Object.assign(snapshot, { downloading: item.id, downloading_name: item.name });
    }
    return route.fulfill({ json: snapshot });
  };
  const panel = page.locator('.device-models');
  const shot = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'),
    });
  };
  await page.route(capabilities, features, { times: 2 });
  await page.route(api, respond);
  try {
    await page.goto(url);
    await panel.waitFor();
    const t = labels[await page.locator('html').getAttribute('lang')];
    const confirm = page.locator('dialog[open]').getByRole('button', { name: t.confirm, exact: true });
    const row = id => panel.locator('[data-model="' + id + '"]');
    const note = name => panel.locator('[data-note="' + name + '"]');
    await panel.locator('[data-boot=current]').getByText('Scarab', { exact: true }).waitFor();
    assert.equal(await panel.locator('[data-boot=pending]').count(), 0, 'nothing changes at the next boot yet');
    assert.deepEqual(await panel.locator('[data-model]').evaluateAll(rows => rows.map(row => row.dataset.model)),
      snapshot.choices.map(item => item.id));
    assert.ok(await row('scarab').locator('button').isDisabled());
    await panel.locator('[data-notice]').getByText(snapshot.acknowledgment).waitFor();
    await shot('models');
    // Only what is already on the device.
    const local = panel.getByRole('checkbox', { name: t.local });
    await local.press('Space');
    await row('sunnypilot:chronos').waitFor({ state: 'detached' });
    assert.equal(await panel.locator('[data-model]').count(), 3);
    await local.press('Space');
    // Nothing is saved before the confirmation.
    await row('sunnypilot:sc').locator('button').click();
    await confirm.waitFor();
    await shot('models-confirm');
    await page.keyboard.press('Escape');
    await confirm.waitFor({ state: 'hidden' });
    assert.equal(writes.length, 0);
    await row('sunnypilot:sc').locator('button').click();
    await confirm.click();
    await panel.locator('[data-boot=pending]').getByText('SC Model', { exact: true }).waitFor();
    await page.locator('[data-result=saved]').waitFor();
    // The compare-and-set value is the previous choice, even when it differs from this boot.
    await row('sunnypilot:chronos').locator('button').click();
    await page.locator('dialog[open]').getByText(t.hintDownload).waitFor();
    await confirm.click();
    await note('downloading').getByText('Chronos 1.1').waitFor();
    await panel.locator('[data-boot=pending]').getByText('Chronos 1.1', { exact: true }).waitFor();
    await shot('models-download');
    status = 409;
    await row('k-model').locator('button').click();
    await confirm.click();
    await page.getByText(t.conflict).waitFor();
    status = 200;
    Object.assign(snapshot, { failed: true, downloading: '', downloading_name: '' });
    await page.reload();
    await note('failed').getByText(t.startFailed).waitFor();
    await shot('models-failed');
    assert.deepEqual(writes, [
      { id: 'sunnypilot:sc', expected: 'scarab' },
      { id: 'sunnypilot:chronos', expected: 'sunnypilot:sc' },
      { id: 'k-model', expected: 'sunnypilot:chronos' },
    ]);
    // Reload with the packaged host's real capabilities and stop polling before teardown.
    await page.reload();
    await panel.getByText(t.unsupported).waitFor();
  } finally {
    await page.unroute(capabilities, features);
    await page.unroute(api, respond);
  }
}
