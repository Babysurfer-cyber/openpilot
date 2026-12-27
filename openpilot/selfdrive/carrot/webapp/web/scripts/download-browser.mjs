import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';

const revision = 'b01dcafe01234567';
const stamp = '7c'.repeat(32);

export function servePreview(route, segments, params) {
  const ids = params.get('ids')?.split(',') ?? [];
  const all = params.get('all') === 'true';
  const selected = segments.filter(item => ids.includes(String(item.index)) !== all);
  const options = ['video', 'front', 'wide', 'rlog', 'driver', 'qlog'].map(kind => {
    const missing = selected.filter(item => kind === 'driver' || (kind === 'wide' && item.index === 2))
      .map(item => item.index);
    const files = selected.length - missing.length;
    return { kind, files, missing, bytes: files * 1024 };
  });
  return route.fulfill({ json: { selected: selected.length, stamp, options } });
}

async function verifyLink(link, route, ids, kinds, all = false, current = revision) {
  const url = new URL(await link.getAttribute('href'), 'http://localhost');
  assert.equal(url.pathname, '/api/v1/logs/routes/' + route + '/download');
  assert.deepEqual(Object.fromEntries(url.searchParams), { revision: current, all: String(all), ids, kinds, stamp });
  assert.equal(await link.getAttribute('download'), '');
}

async function close(page, dialog) {
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'detached' });
}

export async function checkDownloads(page, card, check, route) {
  const button = card.locator('button.logs-selection__download');
  const dialog = page.locator('dialog.log-download');
  const action = dialog.locator('.cw-dialog__foot a[download]');
  const boxes = dialog.getByRole('checkbox');
  const width = page.viewportSize().width;
  await check(2).press('Space');
  await button.click();
  await action.waitFor();
  // Every file of a segment is offered. The small video and the full log are chosen at first.
  assert.equal(await boxes.count(), 6);
  const state = await boxes.evaluateAll(list => list.map(box => box.checked));
  assert.deepEqual(state, [false, false, true, true, false, false]);
  assert.ok(await boxes.nth(5).isDisabled(), 'there is no driver video');
  await verifyLink(action, route, '0,2', 'video,rlog');
  assert.match(await dialog.locator('.log-download__summary').innerText(), /2.*4.*4\.0 KB/);
  assert.equal(await dialog.locator('.log-download__single').count(), 0);
  assert.equal(await dialog.locator('.cw-checkbox__desc').count(), 6, 'every kind shows its size or that it is missing');
  await checkAccessibility(page);
  assert.ok(await dialog.evaluate(el => [el, el.querySelector('.cw-dialog__body'), el.querySelector('.cw-dialog__foot')]
    .every(node => node.scrollWidth <= node.clientWidth + 1)), 'download dialog horizontal overflow');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'download-' + width + '.png'), animations: 'disabled',
  });
  await boxes.nth(0).press('Space');
  await verifyLink(action, route, '0,2', 'front,video,rlog');
  for (const index of [0, 2, 3]) await boxes.nth(index).press('Space');
  await dialog.locator('.cw-dialog__foot button:disabled').waitFor();
  await close(page, dialog);
  await check(2).press('Space');
  await card.locator('.logs-segment-tile .cw-action-menu__trigger').first().click();
  await page.getByRole('menuitem', { name: /^(다운로드|Download|下载)$/ }).click();
  await dialog.locator('.log-download__single summary').click();
  await verifyLink(dialog.locator('[data-download-kind="video"]'), route, '0', 'video');
  assert.equal(await dialog.locator('.log-download__single button:disabled').count(), 1);
  await close(page, dialog);
  await button.press('Enter');
  // The link closes the dialog only after the browser has taken the download, and the job of the checks is done.
  await page.evaluate(() => window.addEventListener('click', event => {
    if (event.target.closest('a[download]')) event.preventDefault();
  }, { once: true }));
  await action.click();
  await dialog.waitFor({ state: 'detached' });
  assert.ok(!await check(0).isChecked());
  assert.ok(await button.isDisabled());
  await check(0).press('Space');
}

/** The device refuses a list it no longer has. Asking again reads the present one. */
export async function checkChangedList(page, card, check, route, segments) {
  const dialog = page.locator('dialog.log-download');
  const action = dialog.locator('.cw-dialog__foot a[download]');
  const retry = dialog.locator('.device-logs__status button');
  const present = 'c0ffee0123456789';
  let stored = segments.filter(item => item.index !== 2);
  const listed = '**/api/v1/logs/routes/' + route + '/segments?**';
  const previewed = '**/api/v1/logs/routes/' + route + '/download/preview?**';
  const list = answer => {
    const params = new URL(answer.request().url()).searchParams;
    const [offset, limit] = ['offset', 'limit'].map(name => Number(params.get(name)));
    if (!stored.length) return answer.fulfill({ status: 404 });
    return answer.fulfill({ json: { revision: present, total: stored.length, items: stored.slice(offset, offset + limit) } });
  };
  const preview = answer => {
    const params = new URL(answer.request().url()).searchParams;
    return params.get('revision') === present ? servePreview(answer, stored, params) : answer.fulfill({ status: 404 });
  };
  await page.route(listed, list);
  await page.route(previewed, preview);
  try {
    await check(2).press('Space');
    await card.locator('button.logs-selection__download').click();
    await dialog.getByRole('alert').waitFor();
    assert.equal(await action.count(), 0);
    await retry.click();
    await action.waitFor();
    await verifyLink(action, route, '0', 'video,rlog', false, present);
    await dialog.getByText(/구간 1개는 뺐습니다|Left out 1 segment|已排除期间被删除的 1 个/).waitFor();
    await close(page, dialog);
    stored = [];
    await card.locator('button.logs-selection__download').click();
    await dialog.getByRole('alert').waitFor();
    await retry.click();
    await dialog.getByText(/더 이상 없습니다|no longer on the device|已不在设备上/).waitFor();
    assert.equal(await action.count(), 0);
    await close(page, dialog);
    await check(2).press('Space');
  } finally {
    await page.unroute(listed, list);
    await page.unroute(previewed, preview);
  }
}

const rangeKinds = ['front', 'wide', 'video', 'rlog'];

/** What the device answers before a time range is downloaded. */
export function serveRange(route, params) {
  const [start, end] = ['start', 'end'].map(name => Number(params.get(name)));
  const kinds = params.get('kinds').split(',');
  assert.ok(start < end && kinds.every(kind => rangeKinds.includes(kind)));
  if (end - start > 7 * 86400) return route.fulfill({ status: 503 });
  return route.fulfill({ json: {
    segments: 3, files: 3 * kinds.length - 1, bytes: 5 * 1024 * 1024 * 1024, untimed: 1,
    included: [{ start, end: start + 180 }], gaps: [{ start: start + 180, end }], missing: [{ kind: kinds[0], segments: 1 }],
  } });
}

export async function checkRange(page, card, { start, end }) {
  const dialog = page.locator('dialog.log-download--range');
  const action = dialog.locator('.cw-dialog__foot a[download]');
  const width = page.viewportSize().width;
  const link = async kinds => {
    const url = new URL(await action.getAttribute('href'), 'http://localhost');
    assert.equal(url.pathname, '/api/v1/logs/range/download');
    assert.equal(url.searchParams.get('kinds'), kinds);
    return [Number(url.searchParams.get('start')), Number(url.searchParams.get('end'))];
  };
  // A trip brings its own times and reads at once. All four originals are chosen.
  const name = /^(기간별 전체 다운로드|Download a time range|按时段下载全部)$/;
  await card.locator('.logs-card__menu .cw-action-menu__trigger, .cw-action-menu__trigger').first().click();
  await page.getByRole('menuitem', { name }).click();
  await action.waitFor();
  assert.deepEqual(await dialog.getByRole('checkbox').evaluateAll(list => list.map(box => box.checked)), [true, true, true, true]);
  assert.deepEqual(await link(rangeKinds.join(',')), [start, end]);
  for (const part of ['status', 'included', 'gaps', 'missing', 'untimed']) await dialog.locator('[data-range=' + part + ']').waitFor();
  await checkAccessibility(page);
  assert.ok(await dialog.evaluate(el => [el, el.querySelector('.cw-dialog__body'), el.querySelector('.cw-dialog__foot')]
    .every(node => node.scrollWidth <= node.clientWidth + 1)), 'range dialog horizontal overflow');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'range-' + width + '.png'), animations: 'disabled',
  });
  // Any change takes the old link away until the files have been read again.
  await dialog.getByRole('checkbox').nth(1).press('Space');
  await action.waitFor({ state: 'detached' });
  await dialog.locator('.cw-dialog__foot button').first().click();
  await action.waitFor();
  assert.deepEqual(await link('front,video,rlog'), [start, end]);
  await dialog.locator('input[type=date]').first().fill('2020-01-01');
  await dialog.locator('.cw-dialog__foot button').first().click();
  await dialog.locator('[data-range=status]').waitFor();
  assert.equal(await action.count(), 0, 'a failed reading offers nothing');
  await dialog.locator('input[type=date]').nth(1).fill('2019-12-31');
  await dialog.locator('.cw-dialog__foot button').first().click();
  await dialog.getByText(/종료 시각은|end must be after|结束时间必须/).waitFor();
  await close(page, dialog);
}

export async function checkExcluded(page, card, check, route) {
  await check(42).press('Space');
  await card.locator('button.logs-selection__download').click();
  const dialog = page.locator('dialog.log-download');
  await verifyLink(dialog.locator('.cw-dialog__foot a[download]'), route, '42', 'video,rlog', true);
  await close(page, dialog);
  await check(42).press('Space');
}
