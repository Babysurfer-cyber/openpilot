import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import {
  dashcamDownloadBounds,
  dashcamDownloadFields,
  dashcamSegmentNumbers,
  dashcamSelectedDownloadUrl,
  openDashcamDownload,
  openSelectedSegmentsDownload,
} from "../src/features/logs/dashcam_download.js";

test("download inputs seed fixed KST dates across midnight with seconds", () => {
  const startEpoch = Date.parse("2026-12-11T14:59:13Z") / 1000;
  const endEpoch = startEpoch + 60;
  assert.deepEqual(dashcamDownloadFields(startEpoch), { date: "2026-12-11", time: "23:59:13" });
  assert.deepEqual(dashcamDownloadFields(endEpoch), { date: "2026-12-12", time: "00:00:13" });
});

test("selected logs seed the first start and last end regardless of order", () => {
  assert.deepEqual(dashcamDownloadBounds([
    { startEpoch: 120, endEpoch: 180 },
    null,
    { startEpoch: 40, endEpoch: 100 },
    { startEpoch: 200, endEpoch: 0 },
  ]), { startEpoch: 40, endEpoch: 180 });
  assert.equal(dashcamDownloadBounds([null]), null);
});

test("disjoint selections show that recordings between the selected segments are included", async (context) => {
  const element = { addEventListener() {}, removeAttribute() {} };
  const dialog = {
    addEventListener(event, handler) { this[event] = handler; },
    querySelector() { return element; },
    setAttribute() {},
    showModal() {},
    remove() {},
  };
  const originalFormData = globalThis.FormData;
  globalThis.FormData = class { get() { return ""; } };
  context.after(() => {
    globalThis.FormData = originalFormData;
    delete globalThis.document;
    delete globalThis.getUIText;
    delete globalThis.escapeHtml;
  });
  globalThis.document = { createElement: () => dialog, body: { append() {} } };
  globalThis.getUIText = (key, fallback) => fallback;
  globalThis.escapeHtml = (value) => value;
  const first = { startEpoch: 40, endEpoch: 100 };
  const bounds = dashcamDownloadBounds([first, { startEpoch: 120, endEpoch: 180 }]);

  const multiple = openDashcamDownload({ bounds, selectedCount: 2 });
  assert.match(dialog.innerHTML, /includes any recordings between the selected segments/);
  assert.deepEqual(
    [...dialog.innerHTML.matchAll(/name="kind" value="(\w+)" checked/g)].map((match) => match[1]),
    ["road", "wide", "qcamera", "rlog"],
  );
  dialog.close();
  await multiple;

  const single = openDashcamDownload({ bounds: first, selectedCount: 1 });
  assert.doesNotMatch(dialog.innerHTML, /includes any recordings between the selected segments/);
  dialog.close();
  await single;
});

test("picked segments become short number ranges in recording order", () => {
  const names = (numbers) => numbers.map((number) => `00000e3a--3b77d7a29c--${number}`);
  assert.equal(dashcamSegmentNumbers(names([10, 2, 9, 11, 0, 1, 2])), "0-2,9-11");
  assert.equal(dashcamSegmentNumbers(names([7])), "7");
  assert.equal(dashcamSegmentNumbers(names(Array.from({ length: 400 }, (_, index) => index))), "0-399");
});

test("picked segments download as one ZIP and a single file downloads as it is", () => {
  const route = "00000e3a--3b77d7a29c";
  assert.equal(
    dashcamSelectedDownloadUrl(route, [`${route}--4`, `${route}--5`], ["road", "rlog"]),
    `/api/dashcam/download-selected?route=${route}&segments=4-5&kind=road&kind=rlog`,
  );
  assert.equal(
    dashcamSelectedDownloadUrl(route, [`${route}--4`], ["road", "rlog"]),
    `/api/dashcam/download-selected?route=${route}&segments=4&kind=road&kind=rlog`,
  );
  assert.equal(
    dashcamSelectedDownloadUrl(route, [`${route}--4`], ["qcamera"]),
    `/api/dashcam/download/${route}--4/qcamera`,
  );
});

test("the selection row downloads instead of uploading", async () => {
  const [list, runtime] = await Promise.all(["dashcam.js", "runtime.js"].map((name) => (
    readFile(new URL(`../src/features/logs/${name}`, import.meta.url), "utf8")
  )));
  assert.match(list, /data-action="download-selected"/);
  assert.match(runtime, /action === "download-selected"[\s\S]{0,300}openSelectedSegmentsDownload\(\{ route, segments \}\)/);
  assert.doesNotMatch(list + runtime, /upload-selected/);
});

test("the picked-segment download starts with qcamera and the full log checked", async (context) => {
  const element = () => ({ addEventListener() {}, removeAttribute(name) { delete this[name]; } });
  const kinds = ["road", "wide", "qcamera", "rlog", "qlog", "driver"];
  let stored;
  let link;
  let inputs;
  const originalFetch = globalThis.fetch;
  context.after(() => {
    globalThis.fetch = originalFetch;
    for (const name of ["document", "getUIText", "escapeHtml"]) delete globalThis[name];
  });
  globalThis.getUIText = (key, fallback) => fallback;
  globalThis.escapeHtml = (value) => value;
  globalThis.fetch = async () => ({
    ok: true,
    json: async () => ({ kinds: Object.fromEntries(kinds.map((kind) => [kind, { files: stored.includes(kind) ? 2 : 0, bytes: 10 }])) }),
  });
  globalThis.document = {
    body: { append() {} },
    createElement: () => {
      const parts = {};
      return {
        addEventListener(event, handler) { this[event] = handler; },
        querySelector: (selector) => (parts[selector] ??= element()),
        querySelectorAll() {
          inputs = [...this.innerHTML.matchAll(/type="checkbox" name="kind" value="(\w+)"/g)].map((match) => ({ value: match[1], checked: false }));
          link = this.querySelector("[data-download-link]");
          return inputs;
        },
        setAttribute() {},
        showModal() {},
        remove() {},
      };
    },
  };
  const checked = async (files) => {
    stored = files;
    void openSelectedSegmentsDownload({ route: "r", segments: ["r--0", "r--1"] });
    await new Promise((resolve) => setImmediate(resolve));
    assert.deepEqual(inputs.map((input) => input.value), kinds);
    return inputs.filter((input) => input.checked).map((input) => input.value);
  };

  assert.deepEqual(await checked(kinds), ["qcamera", "rlog"]);
  assert.equal(link.href, "/api/dashcam/download-selected?route=r&segments=0-1&kind=qcamera&kind=rlog");
  assert.deepEqual(await checked(["road", "rlog"]), ["rlog"]);
});
