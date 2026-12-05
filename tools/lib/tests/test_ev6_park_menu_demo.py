"""Display-only GUI regression; requires a desktop display or Xvfb."""
import pytest

from tools.lib.ev6_park_menu_demo import PreviewPanel


@pytest.fixture
def panel():
  tk = pytest.importorskip("tkinter")
  try:
    root = tk.Tk()
  except tk.TclError:
    pytest.skip("No display; run this test under Xvfb")
  root.withdraw()
  now = [0.0]
  view = PreviewPanel(root, clock=lambda: now[0])
  buttons = {int(w.cget("value")): w for w in root.winfo_children() if isinstance(w, tk.Radiobutton)}
  park = next(w for w in root.winfo_children() if isinstance(w, tk.Checkbutton))
  try:
    yield view, now, buttons, park
  finally:
    root.destroy()


@pytest.mark.parametrize("events,expected", [
  ([], ("—", "idle")),
  ([(1, 1)], ("←", "preview_started")),
  ([(1, 1), (2, "tick")], ("←", "preview_running")),
  ([(1, 1), (4, "tick")], ("—", "timeout")),
  ([(1, 1), (4, "tick"), (5, "tick")], ("—", "await_zero")),
  ([(1, 1), (4, "tick"), (6, 0)], ("—", "idle")),
  ([(1, 2)], ("→", "preview_started")),
  ([(1, 2), (2, "park")], ("—", "not_ready")),
  ([(1, 2), (2, "park"), (3, "park")], ("—", "await_zero")),
  ([(1, 2), (2, 1)], ("—", "direction_changed")),
  ([(1, 1), (2, 0)], ("—", "canceled")),
  ([(1, 1), (1, "tick")], ("—", "invalid_time")),
])
def test_visual_preview(panel, events, expected):
  view, now, buttons, park = panel
  for timestamp, action in events:
    now[0] = timestamp
    if action == "tick":
      view.render()
    elif action == "park":
      park.invoke()
    else:
      buttons[action].invoke()
  assert (view.display.get(), view.status.get()) == expected
