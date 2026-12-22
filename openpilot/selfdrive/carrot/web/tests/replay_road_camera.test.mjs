import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import vm from "node:vm";

const root = path.resolve(import.meta.dirname, "..");
const read = (relativePath) => fs.readFileSync(path.join(root, relativePath), "utf8");

function replayClient() {
  class Worker { addEventListener() {} postMessage() {} terminate() {} }
  const window = { Worker, addEventListener() {}, setTimeout, clearTimeout };
  const context = vm.createContext({
    window, Worker, navigator: {}, URL, AbortController, WebAssembly, ReadableStream, performance, console, setTimeout, clearTimeout,
  });
  vm.runInContext(read("js/realtime/replay_client.js"), context);
  return window.CarrotReplayClient;
}

test("fcamera is offered only where the browser decodes HEVC", () => {
  const { supportsRoadCamera } = replayClient();
  const video = (answer) => ({ canPlayType: (type) => (/hvc1/.test(type) ? answer : "probably") });
  assert.equal(supportsRoadCamera(video("probably")), true);
  assert.equal(supportsRoadCamera(video("")), false);
  assert.equal(supportsRoadCamera(null), false);
});

test("a switch waits for the new video and then restores position, speed and pause", () => {
  const replay = read("js/realtime/vision_replay.js");
  const resume = replay.match(/function resumeAfterSwitch\(\) \{[\s\S]*?\n {2}\}/)[0];
  assert.match(replay, /if \(!state\.resume\) \{\s*state\.resume = \{/);
  assert.match(replay, /if \(event\?\.type !== "loadedmetadata"\) return;\s*resumeAfterSwitch\(\);/);
  for (const paused of [true, false]) {
    const calls = [];
    const videoEl = {
      currentTime: 0,
      play: () => { calls.push("play"); return Promise.resolve(); },
      pause: () => calls.push("pause"),
    };
    const state = { resume: { seconds: 40, play: !paused, rate: 2 } };
    vm.runInNewContext(`${resume}\nresumeAfterSwitch();`, {
      state, videoEl, Math, replayDuration: () => 60, syncTransport() {}, transport: { setRate: (rate) => calls.push(rate) },
    });
    assert.equal(videoEl.currentTime, 40);
    assert.deepEqual(calls, [2, paused ? "pause" : "play"]);
    assert.equal(state.resume, null);
  }
});

test("both log players share the choice and return to qcamera when fcamera fails", () => {
  const replay = read("js/realtime/vision_replay.js");
  const player = read("src/features/logs/runtime.js");
  const dashcam = read("src/features/logs/dashcam.js");
  assert.match(read("index.html"), /id="carrotReplayRoadCameraToggle" type="checkbox"/);
  assert.match(dashcam, /roadSrc: `\$\{dashcamApiPath\("video", segment\)\}\?camera=road`/);
  for (const source of [replay, player]) {
    assert.match(source, /REPLAY_ROAD_CAMERA_SETTING_KEY = "replay_road_camera"/);
    assert.match(source, /supportsRoadCamera/);
    assert.match(source, /replay_road_camera_failed/);
  }
  assert.match(replay, /state\.sourceKey === video\.roadUrl[\s\S]*?useRoadCamera\(false\)/);
  assert.match(player, /frame\.addEventListener\("error"[\s\S]*?switchCamera\(false\);\s*\}, true\)/);
});
