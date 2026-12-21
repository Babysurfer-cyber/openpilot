"""ms-xy driver-camera preview: steering-icon tap, 15 s, closes on tap, offroad and takeover alerts."""
import ast
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import log

UI = Path(__file__).resolve().parents[1]
PREVIEW = UI / "onroad" / "driver_camera_preview.py"
MAIN_LAYOUT = UI / "layouts" / "main.py"
HUD = UI / "onroad" / "hud_renderer.py"
ROAD_VIEW = UI / "onroad" / "augmented_road_view.py"
AlertStatus = log.SelfdriveState.AlertStatus


def _module_ns(path: Path, names: set[str], namespace: dict) -> dict:
  tree = ast.parse(path.read_text())
  nodes = [n for n in tree.body
           if (isinstance(n, ast.FunctionDef) and n.name in names)
           or (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in n.targets))]
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), namespace)
  return namespace


def _harness(path: Path, class_name: str, methods: tuple[str, ...], namespace: dict):
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
  found = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
  bases = [ast.Name(id="Base", ctx=ast.Load())] if "Base" in namespace else []
  harness = ast.ClassDef(name="Harness", bases=bases, keywords=[], decorator_list=[],
                         body=[found[m] for m in methods], type_params=[])
  exec(compile(ast.fix_missing_locations(ast.Module(body=[harness], type_ignores=[])), str(path), "exec"), namespace)
  return namespace["Harness"]


def preview_rules():
  ns = _module_ns(PREVIEW, {"AlertStatus", "PREVIEW_SECONDS", "BLOCKING_ALERT_STATUSES", "preview_allowed"}, {"log": log})
  return ns


def alert(status):
  return SimpleNamespace(status=status)


@pytest.mark.parametrize("started, current, allowed", [
  (False, None, False),
  (True, None, True),
  (True, alert(AlertStatus.normal), True),
  (True, alert(AlertStatus.userPrompt), False),
  (True, alert(AlertStatus.critical), False),
  (False, alert(AlertStatus.normal), False),
])
def test_preview_is_allowed_onroad_without_takeover_alerts(started, current, allowed):
  assert preview_rules()["preview_allowed"](started, current) is allowed


def test_preview_lasts_fifteen_seconds():
  assert preview_rules()["PREVIEW_SECONDS"] == 15.0


class FakeApp:
  def __init__(self):
    self.stack = []

  def get_active_widget(self):
    return self.stack[-1] if self.stack else None

  def pop_widget(self):
    self.stack.pop().hide_event()


def preview(started=True, current=None, now=100.0):
  rules = preview_rules()
  app = FakeApp()
  ui = SimpleNamespace(started=started)
  clock = SimpleNamespace(t=now)

  class Base:
    def _render(self, rect):
      self.frames += 1

  ns = {"preview_allowed": rules["preview_allowed"], "ui_state": ui, "gui_app": app, "Base": Base,
        "rl": SimpleNamespace(Rectangle=object), "time": SimpleNamespace(monotonic=lambda: clock.t)}
  cls = _harness(PREVIEW, "DriverCameraPreview", ("should_close", "_render", "dismiss"), ns)
  p = cls()
  p.alert = current
  p._alert_source = lambda: p.alert
  p._close_time = now + rules["PREVIEW_SECONDS"]
  p._dismissed = False
  p.hidden = 0
  p.frames = 0
  p.hide_event = lambda: setattr(p, "hidden", p.hidden + 1)
  app.stack = ["main", p]
  return p, app, ui, clock


def test_preview_closes_after_fifteen_seconds():
  p, app, _, clock = preview()
  clock.t = 114.9
  p._render(None)
  assert app.stack[-1] is p and p.frames == 1
  clock.t = 115.0
  p._render(None)
  assert app.stack == ["main"] and p.hidden == 1


@pytest.mark.parametrize("status", [AlertStatus.userPrompt, AlertStatus.critical])
def test_preview_gives_way_to_takeover_alerts(status):
  p, app, _, _ = preview()
  p._render(None)
  p.alert = alert(status)
  p._render(None)
  assert app.stack == ["main"]
  assert p.frames == 1


def test_preview_closes_when_going_offroad():
  p, app, ui, _ = preview()
  ui.started = False
  p._render(None)
  assert app.stack == ["main"] and p.frames == 0


def test_dismissed_preview_under_another_widget_pops_when_it_is_on_top_again():
  p, app, _, _ = preview()
  app.stack.append("dialog")
  p.dismiss()
  assert app.stack == ["main", p, "dialog"]
  app.stack.pop()
  p._render(None)
  assert app.stack == ["main"] and p.frames == 0


def test_preview_never_enables_the_driver_view_or_dm():
  tree = ast.parse(PREVIEW.read_text())
  strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
  assert "IsDriverViewEnabled" not in strings
  imported = {a.name for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) for a in n.names}
  assert "DriverStateRenderer" not in imported
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "DriverCameraPreview")
  assert [b.id for b in cls.bases if isinstance(b, ast.Name)] == ["CameraView"]


# --- MainLayout opens it from the steering icon --------------------------------------------------

class MainState(IntEnum):
  HOME = 0
  SETTINGS = 1
  ONROAD = 2


def main_layout(mode, started, current=None):
  pushed = []
  rules = preview_rules()
  ns = {"ui_state": SimpleNamespace(started=started), "MainState": MainState, "preview_allowed": rules["preview_allowed"],
        "gui_app": SimpleNamespace(push_widget=pushed.append),
        "DriverCameraPreview": lambda source: ("preview", source)}
  cls = _harness(MAIN_LAYOUT, "MainLayout", ("_on_driver_camera_requested",), ns)
  layout = cls()
  layout._current_mode = mode
  road = SimpleNamespace(current_alert=lambda: current)
  layout._layouts = {MainState.ONROAD: road}
  return layout, pushed, road


def test_steering_icon_opens_the_preview_onroad():
  layout, pushed, road = main_layout(MainState.ONROAD, True)
  layout._on_driver_camera_requested()
  assert pushed == [("preview", road.current_alert)]


@pytest.mark.parametrize("mode, started, current", [
  (MainState.HOME, True, None),
  (MainState.SETTINGS, True, None),
  (MainState.ONROAD, False, None),
  (MainState.ONROAD, True, alert(AlertStatus.userPrompt)),
  (MainState.ONROAD, True, alert(AlertStatus.critical)),
])
def test_preview_is_refused_offroad_outside_onroad_or_over_takeover_alerts(mode, started, current):
  layout, pushed, _ = main_layout(mode, started, current)
  layout._on_driver_camera_requested()
  assert pushed == []


def _calls(path: Path, class_name: str, method: str) -> list[ast.Call]:
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
  fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == method)
  return [n for n in ast.walk(fn) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]


def test_tap_wiring_reaches_the_steering_icon():
  assert any(c.func.attr == "set_driver_camera_callback" for c in _calls(MAIN_LAYOUT, "MainLayout", "_setup_callbacks"))
  assert any(c.func.attr == "set_driver_camera_callback"
             for c in _calls(ROAD_VIEW, "AugmentedRoadView", "set_driver_camera_callback"))
  hud = _calls(HUD, "HudRenderer", "set_driver_camera_callback")
  assert any(c.func.attr == "set_click_callback" and isinstance(c.func.value, ast.Attribute)
             and c.func.value.attr == "_exp_button" for c in hud)
