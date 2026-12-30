"""ms-xy onroad taps: device-info toggle, inert experimental indicator, rapid-tap restart, sidebar timing."""
import ast
import time
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.onroad.onroad_touch import (RapidTapCounter, TouchRegion, next_device_state,
                                                        touch_region)

UI = Path(__file__).resolve().parents[1]
ROAD_VIEW = UI / "onroad" / "augmented_road_view.py"
EXP_BUTTON = UI / "onroad" / "exp_button.py"
MAIN_LAYOUT = UI / "layouts" / "main.py"

# onroad view next to the 300 px sidebar of a 2160x1080 screen
RECT = SimpleNamespace(x=300.0, y=0.0, width=1860.0, height=1080.0)
RIGHT = RECT.x + RECT.width


@pytest.mark.parametrize("x, y, region", [
  # QRect(width() - 280, 255, 250, 550)
  (RIGHT - 280, 255, TouchRegion.DEVICE_INFO),
  (RIGHT - 31, 804, TouchRegion.DEVICE_INFO),
  (RIGHT - 150, 500, TouchRegion.DEVICE_INFO),
  (RIGHT - 30, 500, TouchRegion.OTHER),
  (RIGHT - 281, 500, TouchRegion.OTHER),
  (RIGHT - 150, 805, TouchRegion.OTHER),
  # QRect(width() - 250, 0, 250, 255)
  (RIGHT - 250, 0, TouchRegion.INDICATOR),
  (RIGHT - 1, 254, TouchRegion.INDICATOR),
  (RIGHT - 251, 100, TouchRegion.OTHER),
  # the device column takes y >= 255 even inside the indicator width
  (RIGHT - 100, 255, TouchRegion.DEVICE_INFO),
  (RIGHT - 10, 300, TouchRegion.OTHER),
  # centre of the road view
  (RECT.x + 900, 540, TouchRegion.OTHER),
])
def test_touch_regions_follow_ms_xy_rectangles(x, y, region):
  assert touch_region(x, y, RECT) == region


@pytest.mark.parametrize("x, y, inside", [
  (RIGHT - 250, 830, True), (RIGHT - 1, 1079, True), (RIGHT - 125, 960, True),
  (RIGHT - 251, 960, False), (RIGHT - 125, 829, False),
])
def test_the_car_icon_is_a_button_only_while_it_is_shown(x, y, inside):
  assert touch_region(x, y, RECT, car_shown=True) == (TouchRegion.CAR if inside else TouchRegion.OTHER)
  assert touch_region(x, y, RECT) == TouchRegion.OTHER


def test_touch_regions_are_relative_to_the_view():
  full = SimpleNamespace(x=0.0, y=0.0, width=2160.0, height=1080.0)
  assert touch_region(2160 - 100, 100, full) == TouchRegion.INDICATOR
  assert touch_region(2160 - 100, 100, RECT) == TouchRegion.INDICATOR
  assert touch_region(RECT.x - 1, 100, RECT) == TouchRegion.OTHER


def test_device_state_toggles_between_zero_and_one():
  assert next_device_state(0) == 1
  assert next_device_state(1) == 0
  assert next_device_state(2) == 1


def test_fourth_rapid_tap_asks_for_restart():
  taps = RapidTapCounter()
  assert [taps.tap(t) for t in (10.0, 10.3, 10.6, 10.9)] == [False, False, False, True]
  # ms-xy zeroes the count but keeps the last tap time: three more rapid taps ask again
  assert [taps.tap(t) for t in (11.2, 11.5, 11.8)] == [False, False, True]
  # after a pause the full four taps are needed
  assert [taps.tap(t) for t in (13.0, 13.2, 13.4, 13.6)] == [False, False, False, True]


def test_slow_taps_never_restart():
  taps = RapidTapCounter()
  assert not any(taps.tap(10.0 + 0.5 * i) for i in range(10))
  assert not any(taps.tap(20.0 + 0.7 * i) for i in range(10))


def test_a_slow_tap_resets_the_count():
  taps = RapidTapCounter()
  assert [taps.tap(t) for t in (10.0, 10.2, 10.4, 11.0, 11.2, 11.4)] == [False] * 6
  assert taps.tap(11.6) is True


# --- AugmentedRoadView._handle_mouse_press ---------------------------------------------------------

def _class_methods(path: Path, class_name: str, names: tuple[str, ...]) -> list[ast.FunctionDef]:
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
  found = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
  return [found[name] for name in names]


def _build_class(path: Path, class_name: str, names: tuple[str, ...], namespace: dict):
  cls = ast.ClassDef(name="Harness", bases=[], keywords=[], decorator_list=[],
                     body=_class_methods(path, class_name, names), type_params=[])
  module = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
  exec(compile(module, str(path), "exec"), namespace)
  return namespace["Harness"]


class FakeParams:
  def __init__(self, show_device_state=1):
    self.values = {"ShowDeviceState": show_device_state}
    self.writes = []

  def get_int(self, key):
    return self.values[key]

  def put_int_nonblocking(self, key, value):
    self.writes.append((key, value))
    self.values[key] = value

  def put_bool_nonblocking(self, key, value):
    self.writes.append((key, value))


def road_view(params, now, interacting=False, car_shown=False):
  clock = SimpleNamespace(t=now)
  ns = {
    "touch_region": touch_region, "TouchRegion": TouchRegion, "next_device_state": next_device_state,
    "ui_state": SimpleNamespace(params=params), "time": SimpleNamespace(monotonic=lambda: clock.t),
  }
  cls = _build_class(ROAD_VIEW, "AugmentedRoadView", ("_handle_mouse_press",), ns)
  view = cls()
  view.clicks = []
  view._rect = RECT
  view._rapid_taps = RapidTapCounter()
  view._hud_renderer = SimpleNamespace(user_interacting=lambda: interacting, car_icon_shown=lambda: car_shown)
  view._click_callback = lambda: view.clicks.append(clock.t)
  view.records = []
  view._record_callback = lambda: view.records.append(clock.t)
  return view, clock


def pos(x, y):
  return SimpleNamespace(x=x, y=y)


def test_car_icon_tap_only_asks_for_the_recording():
  params = FakeParams()
  view, _ = road_view(params, 5.0, car_shown=True)
  for _ in range(4):  # quick taps there never restart the driving processes
    view._handle_mouse_press(pos(RIGHT - 125, 960))
  assert view.records == [5.0] * 4 and view.clicks == [] and params.writes == []

  view, _ = road_view(params, 5.0, car_shown=False)
  view._handle_mouse_press(pos(RIGHT - 125, 960))
  assert view.records == [] and view.clicks == [5.0]


def test_device_column_tap_toggles_device_state_only():
  params = FakeParams(show_device_state=1)
  view, _ = road_view(params, 5.0)
  view._handle_mouse_press(pos(RIGHT - 150, 500))
  assert params.writes == [("ShowDeviceState", 0)]
  view._handle_mouse_press(pos(RIGHT - 150, 500))
  assert params.writes[-1] == ("ShowDeviceState", 1)
  assert view.clicks == []


def test_indicator_tap_does_nothing():
  params = FakeParams()
  view, clock = road_view(params, 5.0)
  for i in range(6):
    clock.t = 5.0 + 0.1 * i
    view._handle_mouse_press(pos(RIGHT - 100, 100))
  assert params.writes == []
  assert view.clicks == []


def test_other_taps_open_the_sidebar_and_rapid_taps_request_an_onroad_cycle():
  params = FakeParams()
  view, clock = road_view(params, 5.0)
  for i in range(4):
    clock.t = 5.0 + 0.2 * i
    view._handle_mouse_press(pos(RECT.x + 900, 540))
  assert len(view.clicks) == 4
  assert params.writes == [("OnroadCycleRequested", True)]


def test_taps_while_the_hud_button_is_held_are_ignored():
  params = FakeParams()
  view, _ = road_view(params, 5.0, interacting=True)
  view._handle_mouse_press(pos(RECT.x + 900, 540))
  view._handle_mouse_press(pos(RIGHT - 150, 500))
  assert params.writes == []
  assert view.clicks == []


# --- ExpButton: indicator only ------------------------------------------------------------------------

def _exp_module_nodes():
  tree = ast.parse(EXP_BUTTON.read_text())
  wanted = {"CARROT_EXPERIMENTAL_X_STATE", "DIM_ALPHA", "experimental_icon_shown"}
  nodes = []
  for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in wanted for t in node.targets):
      nodes.append(node)
    elif isinstance(node, ast.FunctionDef) and node.name in wanted:
      nodes.append(node)
  ns: dict = {}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(EXP_BUTTON), "exec"), ns)
  return tree, ns


def test_experimental_icon_follows_selfdrive_state_or_carrot_x_state_4():
  _, ns = _exp_module_nodes()
  shown = ns["experimental_icon_shown"]
  assert shown(True, 0)
  assert shown(False, 4)
  assert not shown(False, 0)
  assert not shown(False, 3)
  assert ns["DIM_ALPHA"] == round(255 * 0.6)


def test_exp_button_never_writes_experimental_mode():
  tree, _ = _exp_module_nodes()
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ExpButton")
  methods = {n.name for n in cls.body if isinstance(n, ast.FunctionDef)}
  assert "_handle_mouse_release" not in methods
  assert "_handle_mouse_press" not in methods
  strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
  assert "ExperimentalMode" not in strings
  calls = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
  assert not calls & {"put_bool", "put_bool_nonblocking", "put", "put_nonblocking"}


def test_exp_button_disc_is_effectively_transparent():
  tree, _ = _exp_module_nodes()
  colors = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
            and n.func.attr == "Color" and len(n.args) == 4]
  alphas = sorted(arg.args[3].value for arg in colors)
  assert alphas == [1, 255]


# --- MainLayout: ms-xy display mode 1 holds the sidebar for five seconds ---------------------------

class FakeSidebar:
  def __init__(self, visible=False):
    self.is_visible = visible

  def set_visible(self, visible):
    self.is_visible = visible


class MainState(IntEnum):
  HOME = 0
  SETTINGS = 1
  ONROAD = 2


def main_layout(started, mode, visible, now=100.0):
  clock = SimpleNamespace(t=now)
  ui = SimpleNamespace(started=started)
  tree = ast.parse(MAIN_LAYOUT.read_text())
  hold = next(n.value.value for n in tree.body if isinstance(n, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == "SIDEBAR_ONROAD_SHOW_TIME" for t in n.targets))
  ns = {"ui_state": ui, "MainState": MainState, "time": SimpleNamespace(monotonic=lambda: clock.t),
        "SIDEBAR_ONROAD_SHOW_TIME": hold}
  cls = _build_class(MAIN_LAYOUT, "MainLayout", ("_set_mode_for_state", "_show_onroad_sidebar", "_hide_sidebar",
                                                 "_expire_onroad_sidebar", "_on_onroad_clicked"), ns)

  def set_layout(self, layout):
    self._current_mode = layout
  cls._set_current_layout = set_layout
  layout = cls()
  layout._sidebar = FakeSidebar(visible)
  layout._current_mode = mode
  layout._sidebar_hide_time = None
  return layout, clock, ui, hold


def test_sidebar_hold_matches_ms_xy_display_time_count():
  _, _, _, hold = main_layout(True, MainState.HOME, True)
  assert hold == 100 * 0.05


def test_going_onroad_shows_the_sidebar_then_hides_it():
  layout, clock, _, hold = main_layout(True, MainState.HOME, True)
  layout._set_mode_for_state()
  assert layout._current_mode == MainState.ONROAD
  assert layout._sidebar.is_visible
  layout._expire_onroad_sidebar(clock.t + hold - 0.01)
  assert layout._sidebar.is_visible
  layout._expire_onroad_sidebar(clock.t + hold)
  assert not layout._sidebar.is_visible
  assert layout._sidebar_hide_time is None


def test_onroad_tap_toggles_and_a_shown_sidebar_times_out():
  layout, clock, _, hold = main_layout(True, MainState.ONROAD, False)
  layout._on_onroad_clicked()
  assert layout._sidebar.is_visible
  clock.t += 3.0
  layout._on_onroad_clicked()
  assert not layout._sidebar.is_visible
  layout._on_onroad_clicked()
  assert layout._sidebar.is_visible
  layout._expire_onroad_sidebar(clock.t + hold - 0.5)
  assert layout._sidebar.is_visible
  layout._expire_onroad_sidebar(clock.t + hold + 0.01)
  assert not layout._sidebar.is_visible


def test_returning_from_settings_onroad_keeps_the_sidebar_hidden():
  layout, clock, _, _ = main_layout(True, MainState.SETTINGS, False)
  layout._set_mode_for_state()
  assert layout._current_mode == MainState.ONROAD
  assert not layout._sidebar.is_visible
  assert layout._sidebar_hide_time is None


def test_interactive_timeout_onroad_keeps_a_held_sidebar():
  layout, clock, _, hold = main_layout(True, MainState.ONROAD, False)
  layout._on_onroad_clicked()
  deadline = layout._sidebar_hide_time
  layout._set_mode_for_state()
  assert layout._sidebar.is_visible
  assert layout._sidebar_hide_time == deadline


def test_offroad_keeps_the_sidebar_without_a_timer():
  layout, clock, ui, hold = main_layout(True, MainState.ONROAD, False)
  layout._on_onroad_clicked()
  ui.started = False
  layout._set_mode_for_state()
  assert layout._current_mode == MainState.HOME
  assert layout._sidebar.is_visible
  layout._expire_onroad_sidebar(clock.t + 2 * hold)
  assert layout._sidebar.is_visible


def test_main_layout_render_expires_the_sidebar_before_drawing():
  render = _class_methods(MAIN_LAYOUT, "MainLayout", ("_render",))[0]
  order = [n.func.attr for n in ast.walk(render) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
           and n.func.attr in ("_expire_onroad_sidebar", "_render_main_content")]
  assert order == ["_expire_onroad_sidebar", "_render_main_content"]


def test_monotonic_clock_is_used_for_taps():
  press = _class_methods(ROAD_VIEW, "AugmentedRoadView", ("_handle_mouse_press",))[0]
  assert any(isinstance(n, ast.Attribute) and n.attr == "monotonic" for n in ast.walk(press))
  assert time.monotonic() > 0
