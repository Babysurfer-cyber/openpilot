import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';
import { videos } from './recording-browser.mjs';
import { labels } from '../apps/web/src/device/logs/labels.ts';

/** The player switches between the recorded small video and the front camera without losing its place. */
export async function checkFrontCamera(page, api, tile, id, index) {
  const { road, roadUnsupported, roadError } = labels[await page.locator('html').getAttribute('lang')];
  const player = page.locator('dialog.device-logs__player');
  const button = player.locator('.log-player__road');
  const width = page.viewportSize().width;
  const small = api + 'segments/' + id(index) + '/sources/video';
  const front = api + 'segments/' + id(index) + '/road-video';
  const sample = videos().mp4;
  let broken = false;
  let recorded = true;
  const asked = [];
  const stream = route => {
    const [segment, kind, file] = new URL(route.request().url()).pathname.split('/').slice(5);
    if (kind === 'sources' && !file) return route.fulfill({ json: { segment, index: Number(segment.split('--').at(-1)), files: [
      { kind: 'video', name: 'qcamera.mp4', format: 'mp4', size: sample.length },
      ...(recorded ? [{ kind: 'front', name: 'fcamera.hevc', format: 'hevc', size: 9 }] : []),
    ] } });
    if (kind === 'road-video') asked.push(segment);
    if (kind === 'road-video' && broken) return route.fulfill({ status: 503 });
    const range = route.request().headers().range;
    const start = Number(range?.match(/^bytes=(\d+)-/)?.[1] || 0);
    return route.fulfill({ status: range ? 206 : 200, contentType: 'video/mp4', body: sample.subarray(start),
      headers: { 'accept-ranges': 'bytes', 'content-length': String(sample.length - start),
        ...(range && { 'content-range': 'bytes ' + start + '-' + (sample.length - 1) + '/' + sample.length }) } });
  };
  // The test browser may lack the front camera's codec. The device's answer above is an ordinary file.
  const codec = answer => page.evaluate(answer => {
    HTMLMediaElement.prototype.canPlayType = () => answer;
  }, answer);
  const plays = src => page.waitForFunction(src => {
    const el = document.querySelector('dialog.device-logs__player video');
    return el?.currentSrc === src && el.readyState >= 2 && !el.seeking;
  }, src);
  const open = async () => {
    await tile(index).locator('button.logs-segment-tile__main').click();
    await player.locator('video').evaluate(el => { el.muted = true; });
  };
  const close = async () => {
    await page.keyboard.press('Escape');
    await player.waitFor({ state: 'detached' });
  };
  await page.route(api + 'segments/**', stream);
  try {
    await codec('');
    await open();
    await plays(small);
    assert.equal(await button.innerText(), 'fcamera');
    assert.equal(await button.getAttribute('title'), road);
    await button.click();
    await page.getByText(roadUnsupported, { exact: true }).waitFor();
    assert.equal(await button.getAttribute('aria-pressed'), 'false');
    assert.deepEqual(asked, [], 'a browser without the codec never asks for the conversion');

    await codec('probably');
    await player.locator('video').evaluate(el => { el.pause(); el.currentTime = 1.4; });
    await plays(small);
    await button.click();
    await plays(front);
    assert.equal(await button.getAttribute('aria-pressed'), 'true');
    const state = () => player.locator('video').evaluate(el => ({ time: el.currentTime, paused: el.paused }));
    const kept = await state();
    assert.ok(kept.paused && Math.abs(kept.time - 1.4) < 0.1, 'the other camera starts paused at the same position');
    await checkAccessibility(page);
    assert.ok(await player.evaluate(el => [el, ...el.querySelectorAll('.cw-dialog__head, .log-player__tools')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'player header overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'front-camera-' + width + '.png'), animations: 'disabled',
    });
    await button.click();
    await plays(small);
    assert.ok(Math.abs((await state()).time - 1.4) < 0.1);
    // A device that cannot make the file returns to the small video by itself.
    broken = true;
    await button.click();
    await page.getByText(roadError, { exact: true }).waitFor();
    await plays(small);
    assert.equal(await button.getAttribute('aria-pressed'), 'false');
    await close();
    // A clip without that camera still plays.
    recorded = false;
    await open();
    await plays(small);
    assert.ok(await button.isDisabled());
    await close();
  } finally {
    await page.unroute(api + 'segments/**', stream);
  }
}
