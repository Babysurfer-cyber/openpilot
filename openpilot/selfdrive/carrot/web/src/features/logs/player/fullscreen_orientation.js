// The videos are wide, so a fullscreen player turns the phone screen to landscape, also when auto-rotate is off.
// Browsers without an orientation lock (desktop, iPadOS) refuse it and keep their normal fullscreen.
export function createFullscreenOrientation(orientation = globalThis.screen?.orientation) {
  return Object.freeze({
    enter() {
      try { orientation?.lock?.("landscape")?.catch?.(() => {}); } catch {}
    },
    exit() {
      try { orientation?.unlock?.(); } catch {}
    },
  });
}
