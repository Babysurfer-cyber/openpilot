export function splitGesture(token) {
  const [base, gesture = "single"] = token.split("@");
  return [base, gesture];
}

export function gestureToken(base, gesture) {
  return gesture === "single" ? base : `${base}@${gesture}`;
}

export function mappingButtons(mapping) {
  return [...new Set(Object.keys(mapping).map(token => splitGesture(token)[0]))];
}

export function learnEvents(mapping, events) {
  let changed = false;
  for (const event of events) {
    if (event.reason !== "test") continue;
    const base = splitGesture(event.button)[0];
    if (!(base in mapping)) { mapping[base] = "none"; changed = true; }
    if (!(event.button in mapping)) { mapping[event.button] = "none"; changed = true; }
  }
  return changed;
}
export const BUTTON_ACTIONS = ["accelCruise", "decelCruise", "gapAdjustCruise", "lfaButton", "cancel"];
export const REMOTE_ACTIONS = ["none", ...BUTTON_ACTIONS, ...BUTTON_ACTIONS.map(button => `${button}Long`),
  "laneLeft", "laneRight", "blinkerLeft", "blinkerRight", "paddleDecel", "carrotCruise", "emergencyStop"];

export function gestureOptions(device) {
  return device.gestures || Object.fromEntries(["double", "long"].map(kind =>
    [kind, Object.entries(device.mapping || {}).some(([key, action]) => key.endsWith(`@${kind}`) && action !== "none")]));
}

// Word keys of the buttons that a bare number would not explain. The rest keep their Linux key number.
const KEY_NAMES = {
  177: "wheelUp", 178: "wheelDown", 272: "mouseLeft", 273: "mouseRight", 274: "mouseMiddle", 275: "mouseSide", 276: "mouseExtra",
  544: "dpadUp", 545: "dpadDown", 546: "dpadLeft", 547: "dpadRight",
};
const PAD_NAMES = { 304: "A", 305: "B", 307: "X", 308: "Y", 310: "L1", 311: "R1", 312: "L2", 313: "R2", 314: "Select", 315: "Start", 316: "Home", 317: "L3", 318: "R3" };

export function keyName(code) {
  return PAD_NAMES[code] ? { word: "gamepad", suffix: PAD_NAMES[code] } : KEY_NAMES[code] ? { word: KEY_NAMES[code], suffix: "" } : { word: "keyPrefix", suffix: String(code) };
}

// The signal to report during a test: one that cannot be mapped, unless a usable button came after it.
export function unsupportedSignal(unsupported, address, events) {
  if (unsupported?.address !== address || events.some(event => event.address === address && event.time >= unsupported.time)) return null;
  const { type, code } = unsupported;
  return { word: type === 2 && code < 2 ? "pointerMove" : type === 3 && code < 6 ? "stick" : "", raw: `${type}/${code}` };
}

// The messages under the remote editor's buttons, as word keys. Edits are lost without a save, so the
// reminder also shows during a test; a result (flash) shows only when nothing needs attention.
export function editorNotice({ stationary, testing, dirty, flash }) {
  const keys = [];
  if (testing) keys.push("testing");
  else if (!stationary) keys.push("blocked");
  if (dirty) keys.push("unsaved");
  if (!keys.length && flash) keys.push(flash);
  return keys;
}
