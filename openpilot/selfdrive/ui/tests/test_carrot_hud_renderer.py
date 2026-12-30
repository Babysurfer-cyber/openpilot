import ast
import importlib.util
import sys
import types
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.onroad.device_info import DeviceNotice, LowVoltage

HUD_RENDERER_PATH = Path(__file__).parents[1] / "onroad" / "hud_renderer.py"


@pytest.fixture
def hud_module(monkeypatch):
  @dataclass(frozen=True)
  class Color:
    r: int
    g: int
    b: int
    a: int

  @dataclass
  class Rectangle:
    x: float
    y: float
    width: float
    height: float

  @dataclass
  class Vector2:
    x: float
    y: float

  raylib = types.ModuleType("pyray")
  raylib.Color = Color
  raylib.Rectangle = Rectangle
  raylib.Vector2 = Vector2
  raylib.WHITE = Color(255, 255, 255, 255)
  raylib.BLACK = Color(0, 0, 0, 255)
  raylib.BLANK = Color(0, 0, 0, 0)
  raylib.GREEN = Color(0, 255, 0, 255)
  raylib.YELLOW = Color(255, 255, 0, 255)
  for name in (
    "draw_circle",
    "draw_circle_v",
    "draw_line_ex",
    "draw_rectangle",
    "draw_rectangle_gradient_v",
    "draw_rectangle_rounded",
    "draw_rectangle_rounded_lines_ex",
    "draw_ring",
    "draw_text_ex",
    "draw_texture_pro",
  ):
    setattr(raylib, name, lambda *args, **kwargs: None)

  class FakeExpButton:
    def __init__(self, *args):
      self.is_pressed = False

    def render(self, rect):
      pass

  class Widget:
    def __init__(self):
      pass

  fake_ui_state = SimpleNamespace(
    params=None,
    sm=None,
    started_frame=0,
    status=0,
    is_metric=True,
  )
  gui_app = SimpleNamespace(
    font=lambda weight: ("font", weight),
    texture=lambda path: ("texture", path),
    is_recording=lambda: False,
  )

  stubs = {
    "pyray": raylib,
    "openpilot.common.constants": SimpleNamespace(
      CV=SimpleNamespace(MS_TO_KPH=3.6, MS_TO_MPH=2.2369362920544),
    ),
    "openpilot.selfdrive.ui.onroad.exp_button": SimpleNamespace(ExpButton=FakeExpButton),
    "openpilot.selfdrive.ui.ui_state": SimpleNamespace(
      ui_state=fake_ui_state,
      UIStatus=SimpleNamespace(ENGAGED=1, DISENGAGED=2, OVERRIDE=3),
    ),
    "openpilot.system.ui.lib.application": SimpleNamespace(
      gui_app=gui_app,
      FontWeight=SimpleNamespace(SEMI_BOLD=1, BOLD=2, MEDIUM=3, DISPLAY=4),
    ),
    "openpilot.system.ui.lib.multilang": SimpleNamespace(tr=lambda text: text),
    "openpilot.system.ui.lib.text_measure": SimpleNamespace(
      measure_text_cached=lambda font, text, size: Vector2(len(text) * size, size),
    ),
    "openpilot.system.ui.lib.text_draw": SimpleNamespace(draw_text_ui_style=lambda *args, **kwargs: None),
    "openpilot.system.ui.widgets": SimpleNamespace(Widget=Widget),
  }
  for name, stub in stubs.items():
    monkeypatch.setitem(sys.modules, name, stub)

  module_name = f"_test_carrot_hud_renderer_{id(fake_ui_state)}"
  spec = importlib.util.spec_from_file_location(module_name, HUD_RENDERER_PATH)
  assert spec is not None and spec.loader is not None
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, module_name, module)
  spec.loader.exec_module(module)
  return module, fake_ui_state


class FakeParams:
  def __init__(self, values, failures=None):
    self.values = values
    self.failures = dict(failures or {})
    self.calls = []

  def get_int(self, key):
    self.calls.append(key)
    if self.failures.get(key, 0) > 0:
      self.failures[key] -= 1
      raise RuntimeError(f"failed to read {key}")
    return self.values[key]


def make_param_renderer(module, *, next_refresh=0.0):
  renderer = object.__new__(module.HudRenderer)
  renderer._hud_params_next_refresh_time = next_refresh
  renderer._show_device_state = 91
  renderer._show_tpms = 93
  renderer._show_plot_mode = 94
  renderer._longitudinal_personality = 95
  return renderer


def test_direct_hud_param_reads_are_isolated_to_refresh():
  tree = ast.parse(HUD_RENDERER_PATH.read_text(encoding="utf-8"))
  reads = []

  for function in (node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)):
    for call in (node for node in ast.walk(function) if isinstance(node, ast.Call)):
      func = call.func
      if (
        isinstance(func, ast.Attribute)
        and func.attr == "get_int"
        and isinstance(func.value, ast.Attribute)
        and func.value.attr == "params"
        and isinstance(func.value.value, ast.Name)
        and func.value.value.id == "ui_state"
      ):
        assert len(call.args) == 1 and isinstance(call.args[0], ast.Constant)
        reads.append((function.name, call.args[0].value))

  assert reads == [
    ("_refresh_hud_params", "ShowDeviceState"),
    ("_refresh_hud_params", "ShowTpms"),
    ("_refresh_hud_params", "ShowPlotMode"),
    ("_refresh_hud_params", "LongitudinalPersonality"),
    # ast.walk is breadth first: the nested ATC reads come after the signal mode
    ("_refresh_hud_params", "SignalAssistMode"),
    ("_refresh_hud_params", "ShowDebugUI"),
    ("_refresh_hud_params", "AutoTurnControl"),
    ("_refresh_hud_params", "VehicleNaviAtcMode"),
  ]


def test_hud_renderer_has_no_subsection_profiling():
  tree = ast.parse(HUD_RENDERER_PATH.read_text(encoding="utf-8"))

  assert not any(
    isinstance(node, ast.ClassDef) and node.name == "HudRenderTimings"
    for node in ast.walk(tree)
  )
  assert not any(
    isinstance(node, ast.Call)
    and isinstance(node.func, ast.Attribute)
    and node.func.attr == "monotonic_ns"
    for node in ast.walk(tree)
  )


def test_initial_cruise_gap_preserves_legacy_fallback(hud_module):
  module, _ = hud_module

  renderer = module.HudRenderer()

  assert renderer._longitudinal_personality == 7
  assert renderer._get_cruise_gap() == 8


def test_hud_params_are_refreshed_once_per_interval(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  })
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)
  assert (
    renderer._show_device_state,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (1, 3, 4, 4)
  assert renderer._hud_params_next_refresh_time == 1.0
  assert params.calls == [
    "ShowDeviceState",
    "ShowTpms",
    "ShowPlotMode",
    "LongitudinalPersonality",
  ]

  renderer._refresh_hud_params(0.999)
  assert len(params.calls) == 4

  renderer._refresh_hud_params(1.0)
  assert len(params.calls) == 8
  assert renderer._hud_params_next_refresh_time == 2.0


def test_show_param_failure_keeps_complete_snapshot_and_retries(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  }, failures={"ShowTpms": 1})
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)

  assert (
    renderer._show_device_state,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (91, 93, 94, 95)
  assert renderer._hud_params_next_refresh_time == 0.0
  assert params.calls == ["ShowDeviceState", "ShowTpms"]

  renderer._refresh_hud_params(0.1)
  assert (
    renderer._show_device_state,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (1, 3, 4, 4)
  assert renderer._hud_params_next_refresh_time == pytest.approx(1.1)


def test_personality_failure_uses_gap_eight_and_retries_next_frame(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  }, failures={"LongitudinalPersonality": 1})
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)

  assert (renderer._show_device_state, renderer._show_tpms, renderer._show_plot_mode) == (1, 3, 4)
  assert renderer._get_cruise_gap() == 8
  assert renderer._hud_params_next_refresh_time == 0.0

  renderer._refresh_hud_params(0.1)
  assert renderer._get_cruise_gap() == 5
  assert renderer._hud_params_next_refresh_time == pytest.approx(1.1)
  assert params.calls.count("LongitudinalPersonality") == 2


def test_panel_snapshot_uses_xspdtype_and_msxy_carrot_man_defaults(hud_module):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer.set_speed = 100.0
  renderer._vehicle_route_until = 0.0
  carrot_man = SimpleNamespace(xSpdLimit=80, xSpdType=1, activeCarrot=2, desiredSpeed=72, desiredSource="cam",
                               nRoadLimitSpeed=90, nGoPosDist=0, trafficState=2, xTurnInfo=0)
  class SM(dict):
    alive = {"carrotMan": True, "deviceState": True}

  sm = SM(carrotMan=carrot_man, deviceState=SimpleNamespace(networkType="wifi"))
  fake_ui_state.sm = sm
  snap = renderer._read_panel_snapshot()
  # The camera kind is carrotMan.xSpdType (there is no xSignType field).
  assert (snap.x_spd_limit, snap.x_spd_type, snap.active_carrot) == (80, 1, 2)
  assert (snap.apply_speed, snap.apply_source, snap.n_road_limit, snap.traffic_state_carrot) == (72, "cam", 90, 2)
  assert snap.wifi

  # apply source is only shown below the cruise speed
  carrot_man.desiredSpeed = 100
  assert renderer._read_panel_snapshot().apply_source == ""

  # ms-xy defaults while carrotMan is not alive: no source, LIMIT 30, no destination
  SM.alive = {"carrotMan": False, "deviceState": False}
  snap = renderer._read_panel_snapshot()
  assert (snap.active_carrot, snap.apply_speed, snap.apply_source, snap.n_road_limit, snap.n_go_pos_dist) == \
    (0, 250.0, "", 30, 0)
  assert not snap.wifi


def test_speed_panel_reads_one_snapshot_in_msxy_order(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._blink_timer = 15
  renderer._disp_timer = 63
  snap = module.PanelSnapshot()
  snapshots = []
  calls = []

  def record(name, *, snap_index=None, result=None):
    def fn(*args):
      calls.append(name)
      if snap_index is not None:
        snapshots.append(args[snap_index])
      return result
    return fn

  monkeypatch.setattr(renderer, "_read_panel_snapshot", lambda: calls.append("snapshot") or snap)
  monkeypatch.setattr(renderer, "_draw_carrot_main_background", record("background"))
  monkeypatch.setattr(renderer, "_draw_naver_signal_hud", record("naver", result=False))
  monkeypatch.setattr(renderer, "_draw_auto_overtake_hud", record("overtake"))
  monkeypatch.setattr(renderer, "_draw_current_speed_center", record("speed_center", snap_index=1))
  monkeypatch.setattr(renderer, "_draw_carrot_speed_panel", record("speed", snap_index=2))
  monkeypatch.setattr(renderer, "_draw_carrot_lower_status", record("status", snap_index=2))
  monkeypatch.setattr(renderer, "_draw_carrot_speed_limit_box", record("limit", snap_index=2))
  monkeypatch.setattr(renderer, "_draw_carrot_device_state", record("device"))
  monkeypatch.setattr(renderer, "_draw_lfa_icon", record("lfa", snap_index=1))

  renderer._draw_set_speed_carrot(module.rl.Rectangle(10, 20, 1000, 600))

  assert calls == ["snapshot", "background", "naver", "overtake", "speed_center", "speed", "status", "limit",
                   "device", "lfa"]
  assert all(s is snap for s in snapshots) and len(snapshots) == 5
  # The signal bar has priority over the overtake label in the same slot.
  calls.clear()
  monkeypatch.setattr(renderer, "_draw_naver_signal_hud", record("naver", result=True))
  renderer._draw_set_speed_carrot(module.rl.Rectangle(10, 20, 1000, 600))
  assert "overtake" not in calls
  # Painting must not advance animation time; a reused layer skips this method.
  assert renderer._blink_timer == 15
  assert renderer._disp_timer == 63


def test_device_info_updates_only_on_first_frame_or_new_service_frame(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._display_clock = SimpleNamespace(tick=lambda: 1.0)
  navigation_updates = []
  renderer._turn_info = SimpleNamespace(update=lambda sm, now, width: navigation_updates.append(width))
  renderer._traffic_event = SimpleNamespace(update=lambda sm, now: navigation_updates.append("event"))
  renderer._remote_battery = SimpleNamespace(update=lambda now: None)
  renderer._rect = module.rl.Rectangle(0, 0, 2160, 1080)
  renderer._blink_phase = 0.0
  renderer._device_info_loaded = False
  renderer._device_info_recv_frames = (-1, -1)
  renderer.is_cruise_set = True
  renderer.set_speed = 10
  renderer.speed = 20
  fake_ui_state.started_frame = 2
  fake_ui_state.sm = SimpleNamespace(
    recv_frame={"carState": 1, "deviceState": 10, "peripheralState": 20},
  )
  refreshes = []

  def update_device_info():
    refreshes.append(True)
    renderer._device_info_loaded = True

  monkeypatch.setattr(renderer, "_update_device_info", update_device_info)

  renderer._update_state()
  assert len(refreshes) == 1

  renderer._update_state()
  assert len(refreshes) == 1

  fake_ui_state.sm.recv_frame["deviceState"] = 11
  renderer._update_state()
  assert len(refreshes) == 2

  fake_ui_state.sm.recv_frame["peripheralState"] = 21
  renderer._update_state()
  assert len(refreshes) == 3
  # carState is older than the start frame here: the navigation HUD (and the cluster lane blink) still updates.
  assert navigation_updates == [2160, "event"] * 4


def test_device_display_cache_follows_service_receive_frames(hud_module):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._display_clock = SimpleNamespace(tick=lambda: 1.0)
  navigation_updates = []
  renderer._turn_info = SimpleNamespace(update=lambda sm, now, width: navigation_updates.append(width))
  renderer._traffic_event = SimpleNamespace(update=lambda sm, now: navigation_updates.append("event"))
  renderer._remote_battery = SimpleNamespace(update=lambda now: None)
  renderer._rect = module.rl.Rectangle(0, 0, 2160, 1080)
  renderer._blink_phase = 0.0
  renderer._device_info_loaded = False
  renderer._device_info_recv_frames = (-1, -1)
  renderer.is_cruise_set = True
  renderer.set_speed = 10
  renderer.speed = 20
  device_state = SimpleNamespace(
    freeSpacePercent=55.0,
    memoryUsagePercent=20,
    cpuTempC=[40.0, 42.0],
  )
  peripheral_state = SimpleNamespace(voltage=12_500)

  class FakeSubMaster(dict):
    pass

  sm = FakeSubMaster(deviceState=device_state, peripheralState=peripheral_state)
  sm.recv_frame = {"carState": 1, "deviceState": 10, "peripheralState": 20}
  fake_ui_state.started_frame = 2
  fake_ui_state.sm = sm

  renderer._update_state()
  assert renderer._device_info_recv_frames == (10, 20)
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("41°C", "20%", "45%", "12.5V")

  device_state.cpuTempC = [50.0]
  device_state.memoryUsagePercent = 30
  device_state.freeSpacePercent = 40.0
  peripheral_state.voltage = 13_250
  renderer._update_state()
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("41°C", "20%", "45%", "12.5V")

  sm.recv_frame["deviceState"] = 11
  renderer._update_state()
  assert renderer._device_info_recv_frames == (11, 20)
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("50°C", "30%", "60%", "13.2V")


def test_incomplete_device_info_is_retried(hud_module):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  device_state = SimpleNamespace(
    freeSpacePercent=55.0,
    memoryUsagePercent=20,
  )
  peripheral_state = SimpleNamespace(voltage=12_500)
  fake_ui_state.sm = {
    "deviceState": device_state,
    "peripheralState": peripheral_state,
  }

  renderer._update_device_info()
  assert renderer._device_info_loaded is False

  device_state.cpuTempC = [40.0, 42.0]
  renderer._update_device_info()
  assert renderer._device_info_loaded is True
  assert renderer._cpu_temp == pytest.approx(41.0)
  assert renderer._voltage == pytest.approx(12.5)
  assert renderer._cpu_temp_text == "41°C"
  assert renderer._memory_usage_text == "20%"
  assert renderer._disk_usage_text == "45%"
  assert renderer._voltage_text == "12.5V"


def test_round_box_reuses_scratch_rectangle_without_changing_draw_geometry(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._round_box_rect = module.rl.Rectangle(0, 0, 0, 0)
  fill_color = module.rl.Color(1, 2, 3, 4)
  line_color = module.rl.Color(5, 6, 7, 8)
  calls = []

  def snapshot(kind, rect, *args):
    calls.append((kind, id(rect), (rect.x, rect.y, rect.width, rect.height), args))

  monkeypatch.setattr(module.rl, "draw_rectangle_rounded", lambda rect, *args: snapshot("fill", rect, *args))
  monkeypatch.setattr(module.rl, "draw_rectangle_rounded_lines_ex", lambda rect, *args: snapshot("line", rect, *args))

  renderer._draw_round_box(1, 2, 3, 4, fill_color, line_color, 0.25, 8, 2)
  renderer._draw_round_box(5, 6, 7, 8, fill_color, line_color, 0.5, 4, 3)

  assert [call[0] for call in calls] == ["fill", "line", "fill", "line"]
  assert len({call[1] for call in calls}) == 1
  assert [call[2] for call in calls] == [
    (1.0, 2.0, 3.0, 4.0),
    (1.0, 2.0, 3.0, 4.0),
    (5.0, 6.0, 7.0, 8.0),
    (5.0, 6.0, 7.0, 8.0),
  ]
  assert calls[0][3] == (0.25, 8, fill_color)
  assert calls[1][3] == (0.25, 8, 2.0, line_color)
  assert calls[2][3] == (0.5, 4, fill_color)
  assert calls[3][3] == (0.5, 4, 3.0, line_color)


@pytest.mark.parametrize(("value", "expected_text", "expected_color_name"), (
  (4.9, "  -", "WHITE_220"),
  (5.0, "5", "TPMS_LOW"),
  (5.1, "5", "TPMS_LOW"),
  (30.9, "31", "TPMS_LOW"),
  (31.0, "31", "WHITE_220"),
  (31.1, "31", "WHITE_220"),
  (59.9, "60", "WHITE_220"),
  (60.0, "60", "WHITE_220"),
  (60.1, "  -", "WHITE_220"),
))
def test_tpms_legacy_display_boundaries(hud_module, value, expected_text, expected_color_name):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)

  assert renderer._get_tpms_text(value) == expected_text
  assert renderer._get_tpms_color(value) == getattr(module.COLORS, expected_color_name)


@pytest.mark.parametrize(("show_tpms", "expected_y"), (
  (0, []),
  (1, [180]),
  (2, [687]),
  (3, [180, 687]),
))
def test_tpms_position_follows_show_tpms(hud_module, monkeypatch, show_tpms, expected_y):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_tpms = show_tpms
  renderer._door_open_start = 0.0
  renderer._ic_car, renderer._ic_car_door_open = "car", "door"
  fake_ui_state.sm = {
    "carState": SimpleNamespace(tpms=SimpleNamespace(fl=31, fr=32, rl=33, rr=34), doorOpenAny=False),
  }
  calls = []
  icons = []
  monkeypatch.setattr(renderer, "_draw_tpms_values", lambda bx, by, dw, *values: calls.append((bx, by, dw, values)))
  monkeypatch.setattr(renderer, "_draw_texture_rect", lambda tex, *rect: icons.append((tex, rect)))

  renderer._draw_tpms(module.rl.Rectangle(10, 50, 1000, 750))

  assert [call[1] for call in calls] == expected_y
  assert all(call[0] == 885 and call[2] == 80 for call in calls)
  assert all(call[3] == (31.0, 32.0, 33.0, 34.0) for call in calls)
  # ms-xy: the car icon (180 px) sits only in the lower TPMS group
  assert icons == ([("car", (795, 592, 180, 180))] if show_tpms in (2, 3) else [])


@pytest.mark.parametrize("reuse", (False, True))
def test_render_keeps_sampling_and_interactions_live(hud_module, monkeypatch, reuse):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer.is_cruise_available = False
  renderer._show_plot_mode = 6
  renderer._font_display = object()
  renderer._overlay_state = None
  renderer._blink_timer = renderer._disp_timer = 0
  renderer._cruise_size = 110.0
  renderer._auto_text_hidden = False
  renderer._korean = True
  renderer._show_debug_ui = 0
  renderer._remote_battery = SimpleNamespace(key=lambda: None)
  renderer._overlay = SimpleNamespace(draw=lambda rect, callback, key, **kwargs: None if reuse else callback(rect))
  calls = []

  renderer._exp_button = SimpleNamespace(render=lambda rect: calls.append("button"))
  renderer._plot_renderer = SimpleNamespace(
    update=lambda mode: calls.append(("sample", mode)),
    paint=lambda rect, font: calls.append("plot"),
  )
  monkeypatch.setattr(renderer, "_refresh_hud_params", lambda now: calls.append(("params", now)))
  monkeypatch.setattr(renderer, "_draw_tpms", lambda rect: calls.append("tpms"))
  renderer._turn_info = SimpleNamespace(frame=SimpleNamespace(key=lambda: None, traffic_event_anchor="anchor"),
                                        draw=lambda painter, rect, metric, korean: calls.append("navigation"))
  renderer._traffic_event = SimpleNamespace(key=lambda: None, draw=lambda painter, rect, anchor, korean, metric:
                                            calls.append(f"event:{anchor}"))
  monkeypatch.setattr(renderer, "_draw_lane_info_hud", lambda rect: calls.append("lanes"))
  monkeypatch.setattr(renderer, "_draw_reverse_dim", lambda rect: calls.append("reverse"))
  monkeypatch.setattr(module.rl, "draw_rectangle_gradient_v", lambda *args: calls.append("header"))
  monkeypatch.setattr(module.time, "monotonic", lambda: 12.5)

  renderer._render(module.rl.Rectangle(0, 0, 1000, 600))

  assert calls == [("params", 12.5), ("sample", 6)] + ([] if reuse else [
    "header",
    "plot",
    "tpms",
    "navigation",
    "event:anchor",
    "lanes",
    "reverse",
  ]) + ["button"]


def test_lane_info_hud_draws_colors_arrows_above_the_lower_band(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()

  boxes = []
  arrows = []
  texts = []
  monkeypatch.setattr(renderer, "_draw_round_box", lambda x, y, w, h, color, **kwargs: boxes.append((x, y, w, h, color, kwargs)))
  monkeypatch.setattr(renderer, "_draw_lane_arrow", lambda code, cx, cy, size, color: arrows.append((code, cx, cy, size, color)))
  monkeypatch.setattr(module, "draw_text_ui_style", lambda text, x, y, size, color, **kwargs: texts.append((text, x, y)))
  monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)

  class FakeSm(dict):
    def __init__(self, data, recv_time):
      super().__init__(data)
      self.recv_time = recv_time

  fake_ui_state.sm = FakeSm(
    {
      "carrotNavi": SimpleNamespace(
        connected=True,
        laneCurrent=SimpleNamespace(
          meta=SimpleNamespace(present=True),
          visible=True,
          count=4,
          currentLane=2,
          turnInfo=[2, 8, 8, 32],
          available=[0, 8, 8, 32],
          etcInfo=[0, 128, 0, 0],
        ),
      ),
    },
    recv_time={"carrotNavi": 99.0},
  )
  # Case 1: the lane panel sits above the lower HUD/TPMS band (the navigation HUD is at the top left)
  rect = module.rl.Rectangle(0, 0, 2160, 1080)
  renderer._draw_lane_info_hud(rect)

  outer_panel = boxes[0]
  assert outer_panel[1] + outer_panel[3] == rect.height - 230 - 12
  assert len(boxes) == 5  # 1 outer + 4 lane cells
  assert [a[0] for a in arrows] == [2, 8, 8, 32]
  assert boxes[1][4] == module.rl.Color(105, 112, 125, 165)  # 0 -> grey
  assert boxes[2][4] == module.rl.Color(125, 225, 145, 195)  # etcInfo 0x80 -> recommended
  assert boxes[3][4] == module.rl.Color(95, 185, 255, 185)   # nonzero direction mask -> available
  assert boxes[2][5]["line_thickness"] == 2  # currentLane index base is not guessed
  assert boxes[1][5]["line_thickness"] == 2
  assert texts == [("-/4", outer_panel[0] + outer_panel[2] - 74, outer_panel[1] + outer_panel[3] * 0.5 + 22)]

  # Case 2: unknown currentLane (-1) -> "-/4" at bottom-right without overflow
  boxes.clear()
  texts.clear()
  fake_ui_state.sm["carrotNavi"] = SimpleNamespace(
    connected=True,
    laneCurrent=SimpleNamespace(
      meta=SimpleNamespace(present=True),
      visible=True,
      count=4,
      currentLane=-1,
      turnInfo=[],
      available=[1, 1, 1, 0],
      etcInfo=[],
    ),
  )
  renderer._draw_lane_info_hud(rect)
  assert texts[0][0] == "-/4"
  assert boxes[0][1] + boxes[0][3] <= rect.height

  # Case 3: stale data (>5s) does not draw
  boxes.clear()
  fake_ui_state.sm.recv_time["carrotNavi"] = 90.0
  renderer._draw_lane_info_hud(rect)
  assert boxes == []


@pytest.fixture
def lane_hud(hud_module, monkeypatch):
  module, state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()
  lane = SimpleNamespace(meta=SimpleNamespace(present=True, receivedMonoTimeNanos=1), visible=True,
                         count=4, currentLane=2, turnInfo=[2, 8, 8, 32], available=[0, 8, 8, 32], etcInfo=[0, 128, 0, 0])
  class Sm(dict):
    recv_time = {"carrotNavi": 99.0}
  state.sm = Sm(carrotNavi=SimpleNamespace(connected=True, laneCurrent=lane))
  monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
  return module, renderer, state.sm, lane


@pytest.mark.parametrize("received", [None, 0, -1, 101, float("nan"), float("inf"), 94.99])
def test_lane_hud_rejects_missing_invalid_or_stale_receipt(lane_hud, received):
  _, renderer, sm, _ = lane_hud
  sm.recv_time = {} if received is None else {"carrotNavi": received}
  assert renderer._get_lane_info_hud_data() is None


@pytest.mark.parametrize("count", [-1, 0, 17, 32767])
def test_lane_hud_does_not_invent_or_truncate_lane_count(lane_hud, count):
  _, renderer, _, lane = lane_hud
  lane.count = count
  assert renderer._get_lane_info_hud_data() is None


def test_lane_hud_preserves_on_change_records_and_honors_clear(lane_hud):
  _, renderer, sm, lane = lane_hud
  # The item can be unchanged for a long time while fresh publisher heartbeats
  # retain it; only an explicit clear/disconnect removes an on-change item.
  assert renderer._get_lane_info_hud_data() is not None
  lane.meta.present = False
  assert renderer._get_lane_info_hud_data() is None
  lane.meta.present = True
  lane.visible = False
  assert renderer._get_lane_info_hud_data() is None
  lane.visible = True
  sm['carrotNavi'].connected = False
  assert renderer._get_lane_info_hud_data() is None


@pytest.mark.parametrize("code", [None, 0, -1, 64, 32767])
def test_unknown_lane_direction_is_not_drawn_as_straight(lane_hud, monkeypatch, code):
  module, renderer, _, _ = lane_hud
  triangles = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda *args: triangles.append(args), raising=False)
  renderer._draw_lane_arrow(code, 100, 100, 40, module.rl.WHITE)
  assert triangles == []


def test_lane_arrowheads_have_raylib_front_face_winding(lane_hud, monkeypatch):
  module, renderer, _, _ = lane_hud
  triangles = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda a, b, c, color: triangles.append((a, b, c)), raising=False)
  for code in (1, 2, 4, 8, 16, 32):
    renderer._draw_lane_arrow(code, 100, 100, 40, module.rl.WHITE)
  assert len(triangles) == 6
  for a, b, c in triangles:
    assert (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x) < 0


@pytest.mark.parametrize("width,height", [(2160, 1080), (1200, 1080), (2160, 480)])
def test_lane_card_avoids_bottom_tpms_left_hud_and_header(lane_hud, monkeypatch, width, height):
  module, renderer, _, _ = lane_hud
  boxes = []
  monkeypatch.setattr(renderer, '_draw_round_box', lambda x, y, w, h, *a, **kw: boxes.append((x,y,w,h)))
  monkeypatch.setattr(renderer, '_draw_lane_arrow', lambda *a: None)
  monkeypatch.setattr(module, 'draw_text_ui_style', lambda *a, **kw: None)
  renderer._draw_lane_info_hud(module.rl.Rectangle(30, 40, width, height))
  if height < 700:
    assert boxes == []
  else:
    x, y, w, h = boxes[0]
    assert x >= 30 + 505
    assert y >= 40 + 300
    assert y+h < 40+height-230
    assert x+w <= 30+width-10


@pytest.mark.parametrize("mask,tips", [
  (1, [(-.45, .55)]), (2, [(-1, -.15)]), (4, [(-1, -1)]),
  (8, [(0, -1)]), (16, [(1, -1)]), (32, [(1, -.15)]),
  (12, [(-1, -1), (0, -1)]), (10, [(-1, -.15), (0, -1)]),
  (40, [(0, -1), (1, -.15)]),
])
def test_tmap_lane_flags_and_combined_directions(lane_hud, monkeypatch, mask, tips):
  module, renderer, _, _ = lane_hud
  actual = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda tip, *args: actual.append((tip.x, tip.y)), raising=False)
  renderer._draw_lane_arrow(mask, 100, 200, 40, module.rl.WHITE)
  assert len(actual) == len(tips)
  for actual_tip, (x, y) in zip(actual, tips):
    assert actual_tip == pytest.approx((100 + x * 13.6, 200 + y * 13.6))


@pytest.mark.parametrize("available,etc,expected", [(2, 0, 'available'), (2, 128, 'recommended'),
  (0, 128, 'unknown'), (-1, 128, 'unknown'), (255, 128, 'unknown'), (8, 0, 'unknown'), (2, -1, 'available')])
def test_lane_guidance_colors_use_direction_and_recommendation_flags(lane_hud, monkeypatch, available, etc, expected):
  module, renderer, _, lane = lane_hud
  lane.count, lane.turnInfo, lane.available, lane.etcInfo = 1, [2], [available], [etc]
  fills = []
  monkeypatch.setattr(renderer, '_draw_round_box', lambda x, y, w, h, color, **kw: fills.append(color))
  monkeypatch.setattr(renderer, '_draw_lane_arrow', lambda *args: None)
  monkeypatch.setattr(module, 'draw_text_ui_style', lambda *a, **kw: None)
  renderer._draw_lane_info_hud(module.rl.Rectangle(0, 0, 2160, 1080))
  colors = {'available': (95, 185, 255, 185), 'recommended': (125, 225, 145, 195), 'unknown': (105, 112, 125, 165)}
  assert fills[1] == module.rl.Color(*colors[expected])


def test_lane_hud_validity_and_inconsistent_array_lengths(lane_hud):
  _, renderer, sm, lane = lane_hud
  sm.valid = {'carrotNavi': False}
  assert renderer._get_lane_info_hud_data() is None
  sm.valid['carrotNavi'] = True
  lane.etcInfo = [0] * 5
  assert renderer._get_lane_info_hud_data() is None
  lane.etcInfo = []
  assert renderer._get_lane_info_hud_data() is not None


def test_lane_hud_reads_real_cereal_bridge_and_clears(lane_hud):
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload

  _, renderer, sm, _ = lane_hud
  snapshot = {'connected': True, 'items': {'lane_current': {'present': True, 'sequence': 7,
    'received_mono_ns': 1, 'value': {'count': 3, 'visible': True, 'current_lane': 0,
      'turn_info': [10, 8, 32], 'available': [8, 8, 0], 'etc_info': [0, 128, 0]}}}}
  message = log.Event.new_message()
  message.init('carrotNavi')
  message.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=99_000_000_000)
  sm['carrotNavi'] = message.carrotNavi
  info = renderer._get_lane_info_hud_data()
  assert info == {'count': 3, 'turn_info': [10, 8, 32], 'available': [8, 8, 0], 'etc_info': [0, 128, 0]}
  snapshot['items']['lane_current']['present'] = False
  message.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=100_000_000_000)
  sm['carrotNavi'] = message.carrotNavi
  assert renderer._get_lane_info_hud_data() is None
# ---- ms-xy drawHud speed panel (DrawCarrot::drawHud) ----

class PanelSM(dict):
  def __init__(self, alive=None, valid=None, recv_time=None, **services):
    super().__init__(**services)
    self.alive = dict(alive or {})
    self.valid = dict(valid or {})
    self.recv_time = dict(recv_time or {})


@pytest.fixture
def panel(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer.speed = 0.0
  renderer.set_speed = 100.0
  renderer._engaged = True
  renderer._font_display = "font"
  renderer._blink_timer = 0
  renderer._cruise_text = "--"
  renderer._cruise_size = 110.0
  renderer._cruise_pump = 0.0
  renderer._atc_enabled = False
  renderer._auto_text_hidden = False
  renderer._auto_blink = 0.0
  renderer._driving_mode_last = 1
  renderer._road_name_last = ""
  renderer._auto_mode_log_last = ""
  renderer._door_open_last = False
  renderer._door_open_start = 0.0
  renderer._vehicle_route_until = 0.0
  renderer._longitudinal_personality = 1
  renderer._signal_assist_mode = 0
  renderer._panel_max_x = 2160
  renderer._show_device_state = 1
  renderer._show_tpms = 0
  renderer._remote_battery = SimpleNamespace(connected=False, battery=None)
  for name in ("_txt_speed_bg", "_traffic_red_icon", "_traffic_green_icon", "_ic_lfa_engaged", "_ic_car",
               "_ic_car_door_open", "_ic_bluetooth"):
    setattr(renderer, name, SimpleNamespace(width=10, height=10, name=name))
  fake_ui_state.sm = PanelSM()
  fake_ui_state.is_metric = True
  clock = [100.0]
  monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=lambda: clock[0]))

  rec = SimpleNamespace(texts=[], boxes=[], textures=[], circles=[], rings=[], lines=[], rects=[], clock=clock,
                        renderer=renderer, module=module, ui=fake_ui_state)
  monkeypatch.setattr(module, "draw_text_ui_style", lambda text, x, y, size, color, **kw: rec.texts.append(
    SimpleNamespace(text=text, x=x, y=y, size=size, color=color, **kw)))
  monkeypatch.setattr(renderer, "_draw_round_box", lambda x, y, w, h, fill, **kw: rec.boxes.append(
    SimpleNamespace(x=x, y=y, w=w, h=h, fill=fill, **kw)))
  monkeypatch.setattr(module.rl, "draw_texture_pro", lambda tex, src, dst, origin, rot, tint: rec.textures.append(
    SimpleNamespace(name=tex.name, x=dst.x, y=dst.y, w=dst.width, h=dst.height, tint=tint)))
  monkeypatch.setattr(module.rl, "draw_circle", lambda x, y, r, color: rec.circles.append((x, y, r, color)))
  monkeypatch.setattr(module.rl, "draw_circle_v", lambda center, r, color: None)
  monkeypatch.setattr(module.rl, "draw_ring", lambda c, r0, r1, a0, a1, seg, color: rec.rings.append((c.x, c.y, r0, r1, color)))
  monkeypatch.setattr(module.rl, "draw_line_ex", lambda a, b, w, color: rec.lines.append((a.x, a.y, b.x, b.y, w, color)))
  monkeypatch.setattr(module.rl, "draw_rectangle", lambda x, y, w, h, color: rec.rects.append((x, y, w, h, color)))
  rec.text = lambda value: next(t for t in rec.texts if t.text == value)
  rec.has_text = lambda value: any(t.text == value for t in rec.texts)
  rec.clear = lambda: [lst.clear() for lst in (rec.texts, rec.boxes, rec.textures, rec.circles, rec.rings,
                                                 rec.lines, rec.rects)]
  return rec


@pytest.mark.parametrize("speed, x_limit, x_type, display_limit, display_cam, expected", [
  (80, 80, 1, 0, False, "WHITE"),
  (81, 80, 1, 0, False, "ORANGE"),
  (87.4, 80, 1, 0, False, "ORANGE"),
  (88, 80, 1, 0, False, "RED"),
  (95, 80, 22, 0, False, "WHITE"),   # 22 and 4 are not cameras
  (95, 80, 4, 0, False, "WHITE"),
  (66, 0, -1, 60, True, "RED"),      # vehicle navigation camera limit
  (66, 0, -1, 60, False, "WHITE"),   # a display limit with no camera is not a camera
])
def test_center_speed_turns_orange_over_and_red_at_110_percent_of_camera(panel, speed, x_limit, x_type,
                                                                          display_limit, display_cam, expected):
  module = panel.module
  panel.renderer.speed = speed
  snap = module.PanelSnapshot(x_spd_limit=x_limit, x_spd_type=x_type, display_limit=display_limit,
                              display_limit_camera=display_cam)
  panel.renderer._draw_current_speed_center(module.rl.Rectangle(0, 0, 2160, 1080), snap)
  number, unit = panel.texts
  color = module.rl.WHITE if expected == "WHITE" else getattr(module.MSXY, expected)
  assert (number.text, number.x, number.y, number.size, number.color, number.border_width) == \
    (str(int(speed + .5)), 1080, 200, 160, color, 0.0)
  assert (unit.text, unit.y, unit.size, unit.color) == ("km/h", 245, 40, color)
  assert number.shadow_offset == 0.0


@pytest.mark.parametrize("snap_kwargs, label, value, box", [
  ({"x_spd_limit": 80, "x_spd_type": 1, "display_limit": 50, "n_road_limit": 60}, "CAM", "80", "RED"),
  ({"display_limit": 70, "display_limit_camera": True, "n_road_limit": 60}, "CAM", "70", "RED"),
  ({"display_limit": 70, "n_road_limit": 60}, "LIMIT", "70", "WHITE"),
  ({"n_road_limit": 60}, "LIMIT", "60", "WHITE"),
  ({"n_road_limit": 0}, "LIMIT", "-", "WHITE"),
])
def test_speed_limit_box_cam_or_limit(panel, snap_kwargs, label, value, box):
  module = panel.module
  panel.renderer._draw_carrot_speed_limit_box(140, 850, module.PanelSnapshot(**snap_kwargs))
  title, number = panel.texts
  assert (title.text, title.x, title.y, title.size) == (label, 215, 980, 30)
  assert title.color == (module.MSXY.RED if label == "CAM" else module.rl.WHITE)
  assert (number.text, number.x, number.y, number.size, number.color) == (value, 215, 1025, 40, module.rl.WHITE)
  (b,) = panel.boxes
  assert (b.x, b.y, b.w, b.h, b.line_thickness) == (160, 987, 110, 48, 2)
  assert b.fill == (module.rl.Color(255, 59, 59, 190) if box == "RED" else module.rl.Color(255, 255, 255, 190))


@pytest.mark.parametrize("snap_kwargs, text, fill", [
  ({"n_road_limit": 0, "vehicle_route": True}, "APN", (0, 122, 255, 210)),
  ({"n_road_limit": 0, "active_carrot": 1, "vehicle_route": True}, "APN", (0, 122, 255, 210)),
  # without a stock navigation destination a limit, camera or turn only shows the white box
  ({}, "APN", (255, 255, 255, 190)),   # ms-xy default road limit 30 counts as a navigation decel source
  ({"n_road_limit": 0, "x_turn_info": 1}, "APN", (255, 255, 255, 190)),
  ({"n_road_limit": 0, "x_spd_limit": 80}, "APN", (255, 255, 255, 190)),
  ({"n_road_limit": 0, "cs_limit": 50, "active_carrot": 1}, "APN", (255, 255, 255, 190)),
  ({"n_road_limit": 0, "active_carrot": 2}, "APN", (255, 255, 255, 190)),
  ({"n_road_limit": 0, "active_carrot": 1}, "APM", (255, 255, 255, 190)),
  ({"n_road_limit": 0, "active_carrot": 0}, None, None),
])
def test_lower_status_apn_box(panel, snap_kwargs, text, fill):
  module = panel.module
  panel.renderer._draw_carrot_lower_status(140, 850, module.PanelSnapshot(**snap_kwargs))
  apn = [t for t in panel.texts if t.text in ("APN", "APM")]
  boxes = [b for b in panel.boxes if (b.x, b.y) == (285, 987)]
  if text is None:
    assert not apn and not boxes
    return
  (t,) = apn
  (b,) = boxes
  assert (t.text, t.x, t.y, t.size) == (text, 340, 1025, 35)
  assert (b.fill.r, b.fill.g, b.fill.b, b.fill.a) == fill
  assert not panel.has_text("Wi-Fi") and not panel.has_text("GPS")


def test_lower_status_shows_wifi_and_no_gps_label(panel):
  module = panel.module
  panel.ui.sm = PanelSM(gpsLocationExternal=SimpleNamespace(hasFix=True))
  panel.renderer._draw_carrot_lower_status(140, 850, module.PanelSnapshot(wifi=True))
  wifi = panel.text("Wi-Fi")
  assert (wifi.x, wifi.y, wifi.size) == (340, 980, 30)
  assert not panel.has_text("GPS")


@pytest.mark.parametrize("connected, battery, text, color", [
  (False, None, None, None),
  (True, None, None, None),
  (True, 100, "100%", "WHITE"),
  (True, 21, "21%", "WHITE"),
  (True, 20, "20%", "ORANGE"),
  (True, 11, "11%", "ORANGE"),
  (True, 10, "10%", "RED"),
  (True, 0, "0%", "RED"),
])
def test_remote_battery_takes_the_gps_place(panel, connected, battery, text, color):
  module = panel.module
  panel.renderer._remote_battery = SimpleNamespace(connected=connected, battery=battery)
  panel.renderer._draw_carrot_lower_status(140, 850, module.PanelSnapshot())
  icons = [t for t in panel.textures if t.name == "_ic_bluetooth"]
  labels = [t for t in panel.texts if t.text.endswith("%")]
  assert len(icons) == connected
  if text is None:
    assert not labels
    if connected:  # the symbol alone sits centred over the driving mode
      assert icons[0].x + icons[0].w / 2 == 90
    return
  (label,) = labels
  width = len(text) * 30  # the stub's text width
  assert (label.text, label.y, label.size) == (text, 980, 30)
  assert label.color == (module.rl.WHITE if color == "WHITE" else getattr(module.MSXY, color))
  assert icons[0].x + icons[0].w < label.x - width / 2  # no overlap
  assert icons[0].x + label.x + width / 2 == 2 * 90  # symbol and number are centred together


@pytest.mark.parametrize("personality, bars", [(0, 1), (1, 2), (2, 3), (3, 4)])
def test_gap_bars_are_white_with_no_gap_number(panel, personality, bars):
  module = panel.module
  panel.renderer._longitudinal_personality = personality
  panel.renderer._draw_carrot_lower_status(140, 850, module.PanelSnapshot())
  gap_boxes = [b for b in panel.boxes if b.w == 70]
  assert len(gap_boxes) == bars
  assert all(b.fill == module.rl.Color(255, 255, 255, 190) and b.x == 410 for b in gap_boxes)
  assert [b.y for b in gap_boxes] == [int(1035 - 20 * (i + 1) + 2) for i in range(bars)]
  assert not any(t.text == str(personality + 1) for t in panel.texts)


@pytest.mark.parametrize("model, app, red, green", [
  (0, 0, (270, 26), (270, 26)),
  (1, 0, (270, 255), (270, 26)),
  (2, 0, (270, 26), (270, 255)),
  (0, 1, (378, 255), (270, 26)),   # the phone app's light is drawn 1.4x
  (1, 2, (270, 255), (378, 255)),
])
def test_traffic_lights_always_drawn_dim_when_off_and_large_for_app(panel, model, app, red, green):
  module = panel.module
  panel.renderer._draw_carrot_traffic_light(140, 850, module.PanelSnapshot(traffic_state=model,
                                                                           traffic_state_carrot=app))
  r, g = panel.textures
  assert (r.name, r.w, r.tint.a) == ("_traffic_red_icon", red[0], red[1])
  assert (g.name, g.w, g.tint.a) == ("_traffic_green_icon", green[0], green[1])
  assert (r.x + r.w // 2, r.y + r.w // 2) == (475, 917)
  assert (g.x + g.w // 2, g.y + g.w // 2) == (401, 996)


@pytest.mark.parametrize("mode, atc, text, fill, text_color", [
  (1, False, "ECO", (0, 255, 148, 210), "WHITE"),
  (2, False, "SAFE", (255, 149, 0, 210), "WHITE"),
  (3, False, "NORM", (255, 255, 255, 210), "BLACK"),
  (3, True, "NORM", (255, 228, 158, 210), "BLACK"),
  (4, False, "FAST", (255, 59, 59, 210), "WHITE"),
  (5, False, "AUTO", (0, 255, 148, 210), "WHITE"),
  (5, True, "AUTO", (169, 118, 0, 210), "WHITE"),
  (0, False, "ERRM", (0, 122, 255, 210), "WHITE"),
])
def test_driving_mode_badge_colors(panel, mode, atc, text, fill, text_color):
  module = panel.module
  panel.renderer._atc_enabled = atc
  label, box, color = panel.renderer._driving_mode_badge(mode)
  assert label == text
  assert (box.r, box.g, box.b, box.a) == fill
  assert color == getattr(module.rl, text_color)
  panel.renderer._auto_text_hidden = True
  assert (panel.renderer._driving_mode_badge(mode)[2].a == 0) == (mode == 5)


def panel_state_sm(mode=5, road="", log="", carrot_cruise=0, door=False, vehicle_route=False):
  return PanelSM(alive={"carrotMan": True},
                 longitudinalPlan=SimpleNamespace(myDrivingMode=mode),
                 carrotMan=SimpleNamespace(szPosRoadName=road, nGoPosDist=0),
                 carState=SimpleNamespace(carrotCruise=carrot_cruise, logCarrot=log, doorOpenAny=door,
                                          vehicleNaviRouteActive=vehicle_route))


def step_panel(panel, sm, ticks=1.0):
  panel.renderer._update_msxy_panel_state(sm, sm["carState"], ticks)
  return panel.renderer._auto_text_hidden


@pytest.mark.parametrize("ticks", [1.0, 2.0])
def test_auto_badge_blinks_three_seconds_on_entering_auto_independent_of_frame_rate(panel, ticks):
  panel.renderer._driving_mode_last = 3
  frames = int(60 / ticks)
  hidden = [step_panel(panel, panel_state_sm(), ticks) for _ in range(frames)]
  assert any(hidden) and not all(hidden)
  # 0.5 s visible / hidden phases at the nominal 20 Hz clock
  assert hidden[:int(5 / ticks)] == [False] * int(5 / ticks)
  assert step_panel(panel, panel_state_sm(), ticks) is False
  assert panel.renderer._auto_blink == 0
  assert [step_panel(panel, panel_state_sm(), ticks) for _ in range(10)] == [False] * 10


def test_auto_badge_blink_triggers(panel):
  r = panel.renderer
  r._driving_mode_last = 5
  step_panel(panel, panel_state_sm(road="도로"))
  assert r._auto_blink == 0
  # a bell in a new road-name text is the auto speed-change announcement
  step_panel(panel, panel_state_sm(road="🔔 80"))
  assert r._auto_blink == 59
  r._auto_blink = 0
  step_panel(panel, panel_state_sm(road="🔔 80"))
  assert r._auto_blink == 0
  # new auto-mode log lines with a known prefix
  step_panel(panel, panel_state_sm(road="🔔 80", log="Auto speed: 70"))
  assert r._auto_blink == 59
  r._auto_blink = 0
  step_panel(panel, panel_state_sm(road="🔔 80", log="Auto speed: 70"))
  step_panel(panel, panel_state_sm(road="🔔 80", log="Other: 70"))
  assert r._auto_blink == 0
  step_panel(panel, panel_state_sm(road="🔔 80", log="Tollgate IN: 1"))
  assert r._auto_blink == 59
  # outside AUTO nothing blinks, and the text stays visible
  r._auto_blink = 0
  assert step_panel(panel, panel_state_sm(mode=3, road="🔔 90", log="Auto speed: 60")) is False
  assert r._auto_blink == 0


@pytest.mark.parametrize("ticks, sizes", [
  (1.0, [145, 138, 131, 124, 117, 110, 110]),
  (2.0, [145, 131, 117, 110]),
])
def test_cruise_number_pumps_five_frames_on_change_independent_of_frame_rate(panel, ticks, sizes):
  r = panel.renderer
  observed = []
  for _ in sizes:
    step_panel(panel, panel_state_sm(mode=3), ticks)
    observed.append(r._cruise_size)
  assert r._cruise_text == "100"
  assert observed == sizes


def test_cruise_number_cc_and_disengaged_text(panel):
  r = panel.renderer
  step_panel(panel, panel_state_sm(mode=3, carrot_cruise=1))
  assert (r._cruise_text, r._cruise_size) == ("CC", 145)
  r._engaged = False
  step_panel(panel, panel_state_sm(mode=3))
  # "--" never pumps; the earlier pump keeps counting down
  assert (r._cruise_text, r._cruise_size) == ("--", 138)
  panel.ui.is_metric = False
  r._engaged = True
  step_panel(panel, panel_state_sm(mode=3))
  assert r._cruise_text == "62"


def test_stock_navigation_route_survives_a_short_recalculation(panel):
  r = panel.renderer

  def route():
    return r._read_panel_snapshot().vehicle_route

  step_panel(panel, panel_state_sm())
  assert not route()
  step_panel(panel, panel_state_sm(vehicle_route=True))
  assert route()
  # the 2 s recalculation gap never changes the colour; a cancelled route ends after the hold
  panel.clock[0] += 2.0
  step_panel(panel, panel_state_sm())
  assert route()
  panel.clock[0] += 7.9
  step_panel(panel, panel_state_sm())
  assert route()
  panel.clock[0] += 0.2
  step_panel(panel, panel_state_sm())
  assert not route()


def test_door_open_start_is_tracked(panel):
  r = panel.renderer
  panel.clock[0] = 50.0
  step_panel(panel, panel_state_sm(mode=3, door=True))
  assert r._door_open_start == 50.0
  panel.clock[0] = 51.0
  step_panel(panel, panel_state_sm(mode=3, door=True))
  assert r._door_open_start == 50.0
  step_panel(panel, panel_state_sm(mode=3, door=False))
  panel.clock[0] = 52.0
  step_panel(panel, panel_state_sm(mode=3, door=True))
  assert r._door_open_start == 52.0


def test_speed_panel_cruise_and_apply_speed(panel):
  module = panel.module
  r = panel.renderer
  r._cruise_text = "100"
  r._cruise_size = 124.0
  r._draw_carrot_speed_panel(140, 850, module.PanelSnapshot(apply_speed=72, apply_source="cam"))
  (bg,) = panel.textures
  assert (bg.name, bg.x, bg.y, bg.w, bg.h) == ("_txt_speed_bg", 40, 790, 350, 150)
  cruise = panel.text("100")
  assert (cruise.x, cruise.y, cruise.size, cruise.color, cruise.border_width) == (140, 900, 124, module.rl.WHITE, 0.0)
  value, source = panel.text("72"), panel.text("cam")
  assert (value.x, value.y, value.size, value.color) == (330, 880, 60, module.MSXY.GREY)
  assert (source.x, source.y, source.size, source.color) == (330, 820, 35, module.MSXY.GREY)

  panel.clear()
  r._blink_timer = 8
  r._draw_carrot_speed_panel(140, 850, module.PanelSnapshot(long_active=True, gas_pressed=True))
  assert panel.text("100").color.a == 0
  assert [t.text for t in panel.texts] == ["100"]


@pytest.mark.parametrize("lat_active, lat_enabled, long_active, drawn", [
  (False, False, False, False), (True, False, False, True), (False, True, False, True), (False, False, True, True)])
def test_lfa_icon(panel, lat_active, lat_enabled, long_active, drawn):
  module = panel.module
  panel.renderer._draw_lfa_icon(module.rl.Rectangle(0, 0, 2160, 1080),
                                module.PanelSnapshot(lat_active=lat_active, lat_enabled=lat_enabled,
                                                     long_active=long_active))
  assert [(t.name, t.x, t.y, t.w) for t in panel.textures] == ([("_ic_lfa_engaged", 1976, 45, 128)] if drawn else [])


def test_device_state_column_and_thresholds(panel):
  module = panel.module
  r = panel.renderer
  r._device_notice, r._low_voltage = DeviceNotice(), LowVoltage()
  r._device_info_recv_frames = (10, 20)
  r._free_space, r._voltage = 60.0, 12.6
  r._cpu_temp, r._cpu_temp_text = 80.0, "80°C"
  r._memory_usage, r._memory_usage_text = 86, "86%"
  r._disk_usage_text, r._voltage_text = "40%", "12.6V"
  r._draw_carrot_device_state(module.rl.Rectangle(0, 0, 2160, 1080))
  values = [t for t in panel.texts if t.size == 60]
  labels = [t for t in panel.texts if t.size == 40]
  assert [t.text for t in labels] == ["CPU", "DISK", "MEM", "VOLT"]
  assert [(t.x, t.y) for t in values] == [(2040, 340), (2040, 470), (2040, 600), (2040, 730)]
  assert [t.color for t in values] == [module.rl.WHITE, module.rl.WHITE, module.MSXY.RED, module.rl.WHITE]
  panel.clear()
  r._cpu_temp = 80.5
  r._draw_carrot_device_state(module.rl.Rectangle(0, 0, 2160, 1080))
  assert panel.text("80°C").color == module.MSXY.RED
  panel.clear()
  panel.clock[0] += 11.0  # hidden, a value at fault still shows for its first ten seconds (device_info.py)
  r._show_device_state = 0
  r._draw_carrot_device_state(module.rl.Rectangle(0, 0, 2160, 1080))
  assert not panel.texts


@pytest.mark.parametrize("elapsed, icon", [(0.2, "_ic_car_door_open"), (0.7, "_ic_car"), (1.1, "_ic_car_door_open")])
def test_tpms_door_icon_blinks_from_door_open(panel, elapsed, icon):
  module = panel.module
  r = panel.renderer
  r._show_tpms = 2
  r._door_open_start = 40.0
  panel.clock[0] = 40.0 + elapsed
  tpms = SimpleNamespace(fl=35, fr=35, rl=35, rr=35)
  panel.ui.sm = PanelSM(carState=SimpleNamespace(tpms=tpms, doorOpenAny=True))
  monkey_values = []
  r._draw_tpms_values = lambda *args: monkey_values.append(args)
  r._draw_tpms(module.rl.Rectangle(0, 0, 2160, 1080))
  (car,) = panel.textures
  assert (car.name, car.x, car.y, car.w) == (icon, 1945, 872, 180)
  assert len(monkey_values) == 1


@pytest.mark.parametrize("show_tpms, recording, words", [(3, True, 1), (2, True, 1), (3, False, 0), (1, True, 0), (0, True, 0)])
def test_rec_above_the_car_icon_while_recording(panel, monkeypatch, show_tpms, recording, words):
  module, r = panel.module, panel.renderer
  r._show_tpms = show_tpms
  monkeypatch.setattr(module.gui_app, "is_recording", lambda: recording)
  monkeypatch.setattr(module.rl, "draw_circle", lambda *_: None, raising=False)
  tpms = SimpleNamespace(fl=35, fr=35, rl=35, rr=35)
  panel.ui.sm = PanelSM(carState=SimpleNamespace(tpms=tpms, doorOpenAny=False))
  r._draw_tpms_values = lambda *_: None
  said = []
  r._text = lambda text, *_: said.append(text)
  r._draw_tpms(module.rl.Rectangle(0, 0, 2160, 1080))
  assert said == ["REC"] * words


@pytest.mark.parametrize("alive, gear, dimmed", [(True, "reverse", True), (True, "drive", False), (False, "reverse", False)])
def test_reverse_gear_dims_the_onroad_view(panel, alive, gear, dimmed):
  module = panel.module
  panel.ui.sm = PanelSM(alive={"carState": alive}, carState=SimpleNamespace(gearShifter=gear))
  panel.renderer._draw_reverse_dim(module.rl.Rectangle(0, 0, 2160, 1080))
  assert panel.rects == ([(0, 0, 2160, 1080, module.rl.Color(0, 0, 0, 180))] if dimmed else [])


class FakeDisplay:
  def __init__(self, color=0, held=False):
    self._color, self._held = color, held
    self.enabled = []

  def color(self, now):
    return self._color

  def held(self, now):
    return self._held


def signal_plan(**kwargs):
  values = {"signalDetectionSuspended": False, "signalAssistAction": 0, "signalObservationColor": 0, "signalFusionApplied": False,
                "signalFusionPreferredColor": 0, "signalFusionDistanceM": -1, "trafficState": 0}
  values.update(kwargs)
  return SimpleNamespace(**values)


def draw_assist(panel, mode, plan=None, age=0.05, display=None, max_x=2160):
  r = panel.renderer
  r._signal_assist_mode = mode
  display = display or FakeDisplay()
  calls = []
  r._signal_display_reader = SimpleNamespace(read=lambda enabled, now: calls.append(enabled) or display)
  panel.ui.sm = PanelSM(alive={"longitudinalPlan": plan is not None}, valid={"longitudinalPlan": plan is not None},
                        recv_time={"longitudinalPlan": panel.clock[0] - age}, longitudinalPlan=plan or signal_plan())
  r._draw_signal_assist(530, 996, max_x)
  return calls


def test_signal_assist_hidden_when_off(panel):
  assert draw_assist(panel, 0, signal_plan(signalAssistAction=1)) == []
  assert not panel.circles and not panel.rings and not panel.texts


def test_signal_assist_pause_is_gray_with_two_bars_and_no_dot(panel):
  draw_assist(panel, 2, signal_plan(signalDetectionSuspended=True, signalAssistAction=1), display=FakeDisplay(1))
  gray = panel.module.rl.Color(160, 165, 170, 255)
  assert [ring[-1] for ring in panel.rings] == [gray]
  assert len(panel.lines) == 2 and all(line[-1] == gray for line in panel.lines)
  assert panel.circles == [(530, 996, 26, panel.module.rl.Color(20, 25, 30, 200))]
  assert panel.text("신호보조").y == 1023


@pytest.mark.parametrize("action, dot", [(0, None), (1, (255, 75, 75)), (2, (255, 185, 40)), (3, (60, 255, 120))])
def test_signal_assist_mode_two_ring_is_display_evidence_and_dot_is_action(panel, action, dot):
  calls = draw_assist(panel, 2, signal_plan(signalAssistAction=action, signalObservationColor=1), display=FakeDisplay(2))
  assert calls == [True]
  (ring,) = panel.rings
  assert (ring[-1].r, ring[-1].g, ring[-1].b) == (60, 255, 120)   # display file, not the plan color
  dots = [c for c in panel.circles if c[2] == 7]
  assert [(c[3].r, c[3].g, c[3].b) for c in dots] == ([] if dot is None else [dot])
  assert not panel.has_text("내비판단 대기")


def test_signal_assist_held_display_color_is_dimmed(panel):
  draw_assist(panel, 1, signal_plan(), display=FakeDisplay(1, held=True))
  (ring,) = panel.rings
  assert (ring[-1].r, ring[-1].g, ring[-1].b) == (int(255 * .55), int(75 * .55), int(75 * .55))


def test_signal_assist_mode_three_fusion_text_inner_ring_and_dot(panel):
  module = panel.module
  draw_assist(panel, 3, signal_plan(signalObservationColor=1, signalFusionApplied=True, signalFusionPreferredColor=2,
                                    signalFusionDistanceM=45, signalAssistAction=2), display=FakeDisplay(0))
  outer, inner = panel.rings
  assert (outer[2], outer[3], outer[-1].r) == (24.5, 27.5, 255)       # the plan's observation colour (red)
  assert (inner[2], inner[3], inner[-1].g) == (11, 15, 255)           # NAV-preferred green
  assert [(c[2], c[3].r, c[3].g) for c in panel.circles if c[2] == 6] == [(6, 255, 185)]
  text = panel.text("7:3 / 45m")
  assert (text.y, text.size, text.color) == (1044, 13, module.rl.Color(255, 255, 255, 230))

  panel.clear()
  draw_assist(panel, 3, signal_plan(signalFusionApplied=True, signalFusionDistanceM=-1, trafficState=1))
  assert panel.has_text("7:3 / 거리미상")
  assert panel.rings[1][-1].g == 165                                  # fusion with no preferred colour is gray

  panel.clear()
  draw_assist(panel, 3, signal_plan(trafficState=1))
  assert panel.has_text("내비판단 대기")
  assert panel.rings[1][-1].r == 255                                  # model light without NAV priority


def test_signal_assist_stale_plan_waits_and_mode_four_has_no_dot(panel):
  draw_assist(panel, 3, signal_plan(signalFusionApplied=True, signalAssistAction=1), age=0.5, display=FakeDisplay(2))
  assert panel.has_text("내비판단 대기")
  assert panel.rings[0][-1].g == 255          # a stale plan falls back to the display colour
  assert not [c for c in panel.circles if c[2] in (6, 7)]

  panel.clear()
  calls = draw_assist(panel, 4, signal_plan(signalAssistAction=1, signalFusionApplied=True, signalFusionDistanceM=10))
  assert calls == [False]
  assert panel.has_text("내비/콤마") and panel.has_text("7:3 / 10m")
  assert not [c for c in panel.circles if c[2] in (6, 7)]


def test_signal_assist_stays_inside_the_screen(panel):
  draw_assist(panel, 1, signal_plan(), max_x=540)
  assert panel.circles[0][:2] == (504, 996)


def naver_sm(panel, candidates, *, connected=True, present=True, age_ns=100_000_000):
  now_ns = int(panel.clock[0] * 1e9)
  meta = SimpleNamespace(present=present, receivedMonoTimeNanos=now_ns - age_ns)
  nav = SimpleNamespace(connected=connected, signalHud=SimpleNamespace(meta=meta, candidates=candidates))
  return PanelSM(alive={"carrotNavi": True}, valid={"carrotNavi": True}, carrotNavi=nav)


def lamp(direction, state, remaining=0, valid=False):
  return SimpleNamespace(direction=direction, state=state, remainingValid=valid, remainingSec=remaining,
                         groupIndex=0, signalIndex=0)


def test_naver_signal_pill_draws_lamps_and_countdown(panel):
  module = panel.module
  panel.clock[0] = 100.6     # blink phase "on"
  panel.ui.sm = naver_sm(panel, [lamp("LEFT", "GREEN_BLINK"), lamp("STRAIGHT", "RED", 23, True)])
  assert panel.renderer._draw_naver_signal_hud(module.rl.Rectangle(0, 0, 2160, 1080), 20, 765) is True
  (pill,) = panel.boxes
  assert (pill.x, pill.y, pill.w, pill.h) == (20, 687, 475, 68)
  lamps = [c for c in panel.circles if c[2] == 20]
  assert [c[0] for c in lamps] == [63, 131, 199, 267]
  assert lamps[0][3] == module.MSXY.RED and lamps[1][3] == module.rl.Color(49, 57, 67, 245)
  assert len(panel.lines) == 3 and all(line[-1] == module.MSXY.GREEN for line in panel.lines)
  countdown = panel.text("23")
  assert (countdown.x, countdown.size, countdown.color, countdown.align) == (325, 44, module.MSXY.RED, "left_center")

  panel.clear()
  panel.clock[0] = 101.0     # blink phase "off": the blinking left arrow is dark
  panel.ui.sm = naver_sm(panel, [lamp("LEFT", "GREEN_BLINK"), lamp("STRAIGHT", "RED", 3, True)])
  assert panel.renderer._draw_naver_signal_hud(module.rl.Rectangle(0, 0, 2160, 1080), 20, 765)
  assert all(line[-1] == module.rl.Color(86, 97, 112, 235) for line in panel.lines)
  assert panel.text("--").color == module.rl.Color(255, 255, 255, 155)   # under the minimum countdown


@pytest.mark.parametrize("kwargs, rect_width, hud_top", [
  ({"present": False}, 2160, 765), ({"connected": False, "present": False}, 2160, 765),
  ({"age_ns": 3_000_000_000}, 2160, 765), ({}, 480, 765), ({}, 2160, 80)])
def test_naver_signal_pill_needs_fresh_data_and_room(panel, kwargs, rect_width, hud_top):
  module = panel.module
  panel.ui.sm = naver_sm(panel, [lamp("STRAIGHT", "GREEN")], **kwargs)
  assert panel.renderer._draw_naver_signal_hud(module.rl.Rectangle(0, 0, rect_width, 1080), 20, hud_top) is False
  assert not panel.boxes and not panel.texts


@pytest.mark.parametrize("state, text, color", [
  (0, None, None),
  (1, "추월 대기", (255, 200, 60)),
  (2, "추월 중", (0, 255, 148)),
  (3, "복귀 대기", (120, 200, 255)),
  (4, "추월: 좌측 조향", (255, 200, 60)),
  (5, "복귀: 우측 조향", (255, 200, 60)),
  (6, "추월 가능: 왼쪽 차로", (255, 200, 60)),
  (7, "복귀 가능: 오른쪽 차로", (255, 200, 60)),
])
def test_auto_overtake_pill(panel, state, text, color):
  module = panel.module
  panel.ui.sm = PanelSM(alive={"modelV2": True}, valid={"modelV2": True},
                        modelV2=SimpleNamespace(meta=SimpleNamespace(autoOvertakeState=state)))
  panel.renderer._draw_auto_overtake_hud(module.rl.Rectangle(0, 0, 2160, 1080), 20, 765)
  if text is None:
    assert not panel.texts and not panel.boxes
    return
  (label,) = panel.texts
  assert (label.text, label.x, label.y, label.size, label.align) == (text, 257.5, 721.0, 42, "center")
  assert (label.color.r, label.color.g, label.color.b) == color
  assert [(b.x, b.y, b.w, b.h) for b in panel.boxes] == [(20, 687, 475, 68)]


def test_hud_render_key_tracks_pump_size_and_auto_blink(hud_module):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_plot_mode = 0
  renderer._show_debug_ui = 0
  renderer._overlay_state = SimpleNamespace(key=1, enabled=True, urgent=False)
  renderer._blink_timer = renderer._disp_timer = 0
  renderer._cruise_size, renderer._auto_text_hidden = 110.0, False
  nav_key = [None]
  renderer._turn_info = SimpleNamespace(frame=SimpleNamespace(key=lambda: nav_key[0]))
  event_key = [None]
  renderer._traffic_event = SimpleNamespace(key=lambda: event_key[0])
  remote_key = [(False, None)]
  renderer._remote_battery = SimpleNamespace(key=lambda: remote_key[0])
  keys = []
  renderer._overlay = SimpleNamespace(draw=lambda rect, callback, key, **kwargs: keys.append(key))
  renderer._refresh_hud_params = lambda now: None
  renderer._plot_renderer = SimpleNamespace(update=lambda mode: None)
  renderer.is_cruise_available = False
  renderer._exp_button = SimpleNamespace(render=lambda rect: None)
  renderer._font_display = object()
  rect = module.rl.Rectangle(0, 0, 1000, 600)
  renderer._render(rect)
  renderer._cruise_size = 117.0
  renderer._render(rect)
  renderer._auto_text_hidden = True
  renderer._render(rect)
  nav_key[0] = ("icon", False)
  renderer._render(rect)
  event_key[0] = (1, "850 m", "2790 ft")
  renderer._render(rect)
  remote_key[0] = (True, 85)
  renderer._render(rect)
  assert len(set(keys)) == 6


IMAGES = Path(__file__).parents[2] / "assets" / "images"


def _png_size(path):
  data = path.read_bytes()[:24]
  assert data[:8] == b"\x89PNG\r\n\x1a\n"
  return int.from_bytes(data[16:20], "big"), int.from_bytes(data[20:24], "big")


def test_hud_textures_exist_and_cluster_speed_background_is_untouched():
  for path in ast.literal_eval(repr([n.args[0].value for n in ast.walk(ast.parse(HUD_RENDERER_PATH.read_text(encoding="utf8")))
                                     if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "texture"
                                     and n.args and isinstance(n.args[0], ast.Constant)])):
    assert (IMAGES.parent / path).is_file(), path
  sizes = {name: _png_size(IMAGES / f"{name}.png") for name in (
    "hud_speed_bg", "hud_traffic_red", "hud_traffic_green", "LFA_Engaged", "car", "car_door_open",
    "turn_l", "turn_r", "turn_u", "lane_change_l", "lane_change_r", "speed_bg")}
  assert sizes["hud_speed_bg"] == (306, 108)
  assert sizes["hud_traffic_red"] == sizes["hud_traffic_green"] == (256, 256)
  assert sizes["LFA_Engaged"] == sizes["car"] == sizes["car_door_open"] == (128, 128)
  assert {sizes[n] for n in ("turn_l", "turn_r", "turn_u", "lane_change_l", "lane_change_r")} == {(268, 268)}
  # The USB cluster renderer keeps using its own speed background geometry.
  assert sizes["speed_bg"] == (307, 115)


class _ParamsWithBool(FakeParams):
  def get_bool(self, key):
    self.calls.append(key)
    return bool(self.values[key])


def test_show_debug_ui_is_read_with_the_once_a_second_msxy_params(hud_module):
  module, fake_ui_state = hud_module
  fake_ui_state.params = _ParamsWithBool({
    "ShowDeviceState": 0, "ShowTpms": 1, "ShowPlotMode": 0, "LongitudinalPersonality": 1,
    "VehicleNaviAtcSeparateSettings": 0, "AutoTurnControlEnabled": 0, "SignalAssistMode": 0, "ShowDebugUI": 2,
  })
  renderer = make_param_renderer(module)
  renderer._show_debug_ui = 0
  renderer._refresh_hud_params(0.0)
  assert renderer._show_debug_ui == 2


def _debug_renderer(module, level):
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()
  renderer._show_debug_ui = level
  renderer._carrot_debug_text = "debug line"
  return renderer


@pytest.mark.parametrize("level, expected", (
  (0, []),
  (1, []),  # the ms-xy device line is removed
  (2, [("debug line", 1000, 590, 25, "white", "right_bottom", 1.0)]),
))
def test_show_debug_ui_draws_only_the_msxy_debug_line(hud_module, monkeypatch, level, expected):
  module, _ = hud_module
  renderer = _debug_renderer(module, level)
  calls = []
  monkeypatch.setattr(module, "draw_text_ui_style", lambda text, x, y, size, color, **kwargs: calls.append(
    (text, x, y, size, "white" if color == module.rl.WHITE else color, kwargs["align"], kwargs["border_width"])))
  renderer._draw_debug_info(module.rl.Rectangle(0, 0, 1000, 600))
  assert calls == expected


class _SM:
  def __init__(self, alive=True, velocity=None):
    carrot_man = SimpleNamespace(desiredSpeed=80, xTurnInfo=2, xDistToTurn=350, xSpdType=1, xSpdLimit=60,
                                 xSpdDist=420, atcType="turn left", trafficState=1)
    velocity_x = [0.0] * 32 + [22.49] if velocity is None else velocity
    model = SimpleNamespace(velocity=SimpleNamespace(x=velocity_x), meta=SimpleNamespace(desireLog="LOG"))
    self.alive = {"carrotMan": alive}
    self._data = {"carrotMan": carrot_man, "modelV2": model}

  def __getitem__(self, key):
    return self._data[key]


def test_carrot_debug_line_follows_msxy_format(hud_module):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_debug_ui = 2
  renderer._update_carrot_debug_text(_SM())
  assert renderer._carrot_debug_text == "LOG, m_kph= 80, 80km/h TBT(2): 350m, CAM(1): 60km/h, 420m, ATC(turn left), T(1)"


@pytest.mark.parametrize("level, alive, velocity, expected_empty", (
  (1, True, None, True),
  (2, False, None, True),
  (2, True, [], False),
))
def test_carrot_debug_line_is_built_only_when_shown_and_carrot_man_alive(hud_module, level, alive, velocity,
                                                                         expected_empty):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_debug_ui = level
  renderer._carrot_debug_text = "stale"
  renderer._update_carrot_debug_text(_SM(alive, velocity))
  if expected_empty:
    assert renderer._carrot_debug_text == ""
  else:
    assert renderer._carrot_debug_text.startswith("LOG, m_kph= 0, ")


def device_renderer(module, monkeypatch, *, shown, cpu=70.0, memory=60):
  renderer = object.__new__(module.HudRenderer)
  renderer._device_notice, renderer._low_voltage = DeviceNotice(), LowVoltage()
  renderer._show_device_state = int(shown)
  renderer._device_info_recv_frames = (10, 20)

  def values(cpu, memory, free=30.0, voltage=13.8):
    renderer._cpu_temp, renderer._cpu_temp_text = cpu, f"{cpu:.0f}°C"
    renderer._memory_usage, renderer._memory_usage_text = memory, f"{memory}%"
    renderer._free_space, renderer._disk_usage_text = free, f"{100 - free:.0f}%"
    renderer._voltage, renderer._voltage_text = voltage, f"{voltage:.1f}V"

  renderer.values = values
  values(cpu, memory)
  drawn = []
  clock = SimpleNamespace(now=100.0)
  monkeypatch.setattr(module.time, "monotonic", lambda: clock.now)
  monkeypatch.setattr(renderer, "_text", lambda text, x, y, size, color, **kw: drawn.append((text, y, color)))

  def draw(at):
    drawn.clear()
    clock.now = 100.0 + at
    renderer._draw_carrot_device_state(module.rl.Rectangle(0, 0, 2160, 1080))
    return list(drawn)

  return renderer, draw


def test_shown_device_column_is_unchanged(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=True, cpu=81.0)
  white, red = module.rl.WHITE, module.MSXY.RED
  expected = [("CPU", 275, white), ("81°C", 340, red), ("DISK", 405, white), ("70%", 470, white),
              ("MEM", 535, white), ("60%", 600, white), ("VOLT", 665, white), ("13.8V", 730, white)]
  assert draw(0.0) == expected
  assert draw(60.0) == expected  # shown by the driver: no time limit


def test_hidden_device_column_shows_only_the_value_at_fault_for_ten_seconds(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False)
  assert draw(0.0) == []
  renderer.values(81.0, 60)
  cpu = [("CPU", 275, module.rl.WHITE), ("81°C", 340, module.MSXY.RED)]
  assert draw(5.0) == draw(14.9) == cpu
  assert draw(15.1) == []
  renderer.values(81.0, 86)  # the memory is a problem of its own: ten seconds of its own, in the first row
  memory = [("MEM", 275, module.rl.WHITE), ("86%", 340, module.MSXY.RED)]
  assert draw(20.0) == draw(29.9) == memory
  assert draw(30.1) == []


def test_two_values_at_fault_are_listed_together(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False, cpu=81.0, memory=86)
  assert [text for text, _, _ in draw(0.0)] == ["CPU", "81°C", "MEM", "86%"]


def test_a_value_around_its_limit_is_one_problem(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False, cpu=80.5)
  assert draw(0.0)
  renderer.values(79.5, 60)
  assert draw(3.0) == [("CPU", 275, module.rl.WHITE), ("80°C", 340, module.rl.WHITE)]  # stays for its ten seconds
  shown = []
  for tick in range(4, 200):
    renderer.values(80.5 if tick % 20 < 10 else 79.5, 60)
    if draw(float(tick)):
      shown.append(tick)
  assert max(shown) < 10
  renderer.values(70.0, 60)
  assert draw(200.0) == []
  renderer.values(80.5, 60)
  assert draw(270.0)  # normal for more than a minute: a new problem


def test_hiding_the_column_after_the_first_ten_seconds_hides_everything(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=True, cpu=81.0)
  assert len(draw(0.0)) == 8
  assert len(draw(20.0)) == 8
  renderer._show_device_state = 0
  assert draw(21.0) == []


def test_full_disk_is_red_and_shows_while_hidden(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False)
  renderer.values(70.0, 60, free=15.0)
  assert draw(0.0) == []
  renderer.values(70.0, 60, free=14.9)
  assert draw(1.0) == draw(10.9) == [("DISK", 275, module.rl.WHITE), ("85%", 340, module.MSXY.RED)]
  assert draw(11.1) == []
  renderer._show_device_state = 1
  assert [color for text, _, color in draw(12.0) if text == "85%"] == [module.MSXY.RED]


def test_no_full_disk_before_the_first_device_state(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False)
  renderer.values(0.0, 0, free=0.0, voltage=0.0)
  renderer._device_info_recv_frames = (0, 0)
  assert draw(0.0) == draw(30.0) == []


def test_low_voltage_is_red_only_when_it_lasts(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False)
  renderer.values(70.0, 60, voltage=11.7)
  assert draw(0.0) == draw(4.9) == []
  renderer.values(70.0, 60, voltage=11.8)  # a break starts the five seconds again
  assert draw(5.5) == []
  renderer.values(70.0, 60, voltage=11.7)
  assert draw(6.0) == draw(10.9) == []
  volt = [("VOLT", 275, module.rl.WHITE), ("11.7V", 340, module.MSXY.RED)]
  assert draw(11.0) == draw(20.9) == volt
  assert draw(21.1) == []
  renderer._show_device_state = 1
  assert draw(22.0)[-1] == ("11.7V", 730, module.MSXY.RED)
  renderer.values(70.0, 60, voltage=11.8)
  assert draw(23.0)[-1] == ("11.8V", 730, module.rl.WHITE)


def test_all_four_values_at_fault_keep_their_order(hud_module, monkeypatch):
  module, _ = hud_module
  renderer, draw = device_renderer(module, monkeypatch, shown=False)
  renderer.values(81.0, 86, free=10.0, voltage=11.5)
  draw(0.0)
  assert [text for text, _, _ in draw(5.0)] == ["CPU", "81°C", "DISK", "90%", "MEM", "86%", "VOLT", "11.5V"]
