import assert from "node:assert/strict";
import test from "node:test";
import { mappingButtons, gestureToken, splitGesture, learnEvents, BUTTON_ACTIONS, REMOTE_ACTIONS, gestureOptions, editorNotice, keyName, unsupportedSignal } from "../src/features/tools/bluetooth_mapping.js";

test("physical indicators and optional gestures preserve independent mappings", () => {
  assert.ok(REMOTE_ACTIONS.includes("blinkerLeft"));
  assert.ok(REMOTE_ACTIONS.includes("blinkerRight"));
  assert.ok(REMOTE_ACTIONS.includes("laneLeft"));
  assert.ok(REMOTE_ACTIONS.includes("emergencyStop"));
  const mapping = { left: "blinkerLeft", "left@long": "blinkerRight" };
  assert.deepEqual(gestureOptions({ mapping }), { double: false, long: true });
  assert.deepEqual(gestureOptions({ mapping, gestures: { double: false, long: false } }), { double: false, long: false });
  assert.equal(mapping["left@long"], "blinkerRight");
  assert.deepEqual(gestureOptions({ mapping: {} }), { double: false, long: false });
});

test("every native button has a separately selectable one-shot long action", () => {
  for (const button of BUTTON_ACTIONS) {
    assert.ok(REMOTE_ACTIONS.includes(button));
    assert.ok(REMOTE_ACTIONS.includes(`${button}Long`));
  }
  assert.equal(new Set(REMOTE_ACTIONS).size, REMOTE_ACTIONS.length);
  const mapping = { up: 'accelCruiseLong' };
  assert.deepEqual(mappingButtons(mapping), ['up']);
  assert.equal(gestureToken('up', 'single'), 'up');
});

test("existing single mappings and new gestures share one button row", () => {
  assert.deepEqual(mappingButtons({ up: "accelCruise", "up@double": "carrotCruise", "key:115@long": "paddleDecel" }), ["up", "key:115"]);
  assert.equal(gestureToken("key:115", "single"), "key:115");
  assert.equal(gestureToken("key:115", "double"), "key:115@double");
  assert.deepEqual(splitGesture("tap:300:500@long"), ["tap:300:500", "long"]);
});

test("all test events between polls are learned without changing assigned actions", () => {
  const mapping = { "key:115": "accelCruise", "key:115@double": "carrotCruise" };
  assert.ok(learnEvents(mapping, [
    { button: "key:115@double", reason: "test" },
    { button: "key:114@long", reason: "test" },
    { button: "key:30", reason: "test" },
    { button: "key:31", reason: "sent" },
  ]));
  assert.deepEqual(mapping, { "key:115": "accelCruise", "key:115@double": "carrotCruise", "key:114": "none", "key:114@long": "none", "key:30": "none" });
  assert.equal(learnEvents(mapping, [{ button: "key:114@long", reason: "test" }]), false);
});

test("the editor says what happened to the last button and what still has to be done", () => {
  const idle = { stationary: true, testing: false, dirty: false, flash: "" };
  assert.deepEqual(editorNotice(idle), []);
  assert.deepEqual(editorNotice({ ...idle, flash: "saved" }), ["saved"]);
  assert.deepEqual(editorNotice({ ...idle, flash: "waiting" }), ["waiting"]);
  assert.deepEqual(editorNotice({ ...idle, dirty: true, flash: "saved" }), ["unsaved"]);
  assert.deepEqual(editorNotice({ ...idle, testing: true }), ["testing"]);
  assert.deepEqual(editorNotice({ ...idle, testing: true, dirty: true }), ["testing", "unsaved"]);
  assert.deepEqual(editorNotice({ ...idle, stationary: false, flash: "saved" }), ["blocked"]);
});

test("mouse, wheel, D-pad and gamepad buttons have names and other keys keep their number", () => {
  assert.deepEqual(keyName("272"), { word: "mouseLeft", suffix: "" });
  assert.deepEqual(keyName("177"), { word: "wheelUp", suffix: "" });
  assert.deepEqual(keyName("546"), { word: "dpadLeft", suffix: "" });
  assert.deepEqual(keyName("304"), { word: "gamepad", suffix: "A" });
  assert.deepEqual(keyName("115"), { word: "keyPrefix", suffix: "115" });
  assert.deepEqual(keyName("289"), { word: "keyPrefix", suffix: "289" });
});

test("a test reports a signal that cannot be mapped until a usable button arrives", () => {
  const signal = { time: 10, address: "A", type: 2, code: 0 };
  assert.deepEqual(unsupportedSignal(signal, "A", []), { word: "pointerMove", raw: "2/0" });
  assert.deepEqual(unsupportedSignal({ ...signal, type: 3, code: 1 }, "A", [{ address: "A", time: 9 }, { address: "B", time: 11 }]), { word: "stick", raw: "3/1" });
  assert.deepEqual(unsupportedSignal({ ...signal, type: 3, code: 40 }, "A", []), { word: "", raw: "3/40" });
  assert.equal(unsupportedSignal(signal, "A", [{ address: "A", time: 11 }]), null);
  assert.equal(unsupportedSignal(signal, "B", []), null);
  assert.equal(unsupportedSignal(null, "A", []), null);
  assert.equal(unsupportedSignal(undefined, "A", []), null);
});
