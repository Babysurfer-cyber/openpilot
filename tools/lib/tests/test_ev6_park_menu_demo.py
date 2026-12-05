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


@pytest.mark.parametrize("side,label", [(0, "off"), (1, "left"), (2, "right")])
def test_synthetic_report_opt_in(panel, side, label):
  view, now, buttons, _ = panel
  assert view.report_text.get() == "Report: disabled\nEvidence: unknown\nSynthetic lamp: unknown"
  now[0] = 1
  buttons[side].invoke()
  old_status = view.status.get()
  view.report_enabled.set(True)
  view.render_report()
  assert view.report_text.get() == f"Report: incomplete\nEvidence: invalid_evidence\nSynthetic lamp: {label}"
  assert view.status.get() == old_status
  view.report_enabled.set(False)
  view.render_report()
  assert view.report_text.get().startswith("Report: disabled")
  assert view.status.get() == old_status


def test_report_follows_preview_timeout(panel):
  view, now, buttons, _ = panel
  view.report_enabled.set(True)
  now[0] = 1
  buttons[1].invoke()
  assert view.report_text.get().endswith("Synthetic lamp: left")
  now[0] = 4
  view.render()
  assert view.status.get() == "timeout"
  assert view.report_text.get().endswith("Synthetic lamp: off")
