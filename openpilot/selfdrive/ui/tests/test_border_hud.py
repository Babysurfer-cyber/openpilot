"""ms-xy BorderDrawer rules: lamp boxes from lamp feedback, deceleration bar, steering marker."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.onroad.border_hud import BorderBarFilter, border_lamps, corner_texts

W = 2160.0


def car(monitor=False, valid=False, left_raw=False, right_raw=False, left=False, right=False):
  return SimpleNamespace(blinkerLampMonitorAvailable=monitor, blinkerLampFeedbackValid=valid,
                         leftBlinkerLampRaw=left_raw, rightBlinkerLampRaw=right_raw, leftBlinker=left, rightBlinker=right)


@pytest.mark.parametrize("state, pulse, expected", [
  # raw feedback mirrors the real lamp phase, whatever the held state or the UI pulse says
  (car(monitor=True, valid=True, left_raw=True, right=True), False, (True, False)),
  (car(monitor=True, valid=True, right_raw=True), True, (False, True)),
  (car(monitor=True, valid=True, left=True, right=True), True, (False, False)),
  # invalid feedback: never synthesized from the held state
  (car(monitor=True, valid=False, left_raw=True, left=True), True, (False, False)),
  # legacy: the held state blinks on the shared pulse
  (car(left=True), True, (True, False)),
  (car(left=True, right=True), True, (True, True)),
  (car(left=True), False, (False, False)),
])
def test_border_lamps(state, pulse, expected):
  assert border_lamps(state, True, pulse) == expected


def test_border_lamps_need_a_valid_car_state():
  assert border_lamps(car(monitor=True, valid=True, left_raw=True), False, True) == (False, False)
  assert border_lamps(car(left=True), False, True) == (False, False)


def test_border_lamps_tolerate_messages_without_lamp_monitor_fields():
  assert border_lamps(SimpleNamespace(leftBlinker=True, rightBlinker=False), True, True) == (True, False)


class Services(dict):
  def __init__(self, **messages):
    super().__init__(messages)
    self.alive = {name: name in messages for name in ("carParams", "liveDelay", "liveTorqueParameters", "liveParameters")}


def test_corner_texts_are_the_branch_and_the_learned_values():
  params = SimpleNamespace(branch_model="ms-xy1.0 (SC)", custom_sr=14.0)
  car_params = SimpleNamespace(openpilotLongitudinalControl=True)
  assert corner_texts(Services(carParams=car_params), params) == ("ms-xy1.0 (SC)", "")
  delay = SimpleNamespace(calPerc=100.0, lateralDelay=0.36)
  assert corner_texts(Services(liveDelay=delay, liveParameters=SimpleNamespace(steerRatio=15.24)), params) == \
    ("ms-xy1.0 (SC)", "LD[100%,0.36], SR(15.2,14.0)")


def test_decel_bar_grows_only_while_decelerating():
  f = BorderBarFilter()
  bars = f.update(1.5, 0.0, W)
  assert bars.decel_x is None
  bars = f.update(-2.0, 0.0, W)   # target w*2/4 = 1080, half of it after one frame
  assert bars.decel_width == 540
  assert bars.decel_x == 1080 - 270
  bars = f.update(-2.0, 0.0, W)
  assert bars.decel_width == 810
  assert bars.decel_x == 1080 - 405


def test_decel_bar_fades_out_after_braking_and_hides_below_one_pixel():
  f = BorderBarFilter()
  f.update(-4.0, 0.0, W)
  widths = []
  for _ in range(12):
    bars = f.update(0.5, 0.0, W)
    widths.append(None if bars.decel_x is None else bars.decel_width)
  assert widths[0] == 540 and widths[1] == 270
  assert widths[-1] is None


@pytest.mark.parametrize("angle, expected_center", [(0.0, 1080), (90.0, 0), (-90.0, 2160), (45.0, 540)])
def test_steering_marker_settles_on_the_angle(angle, expected_center):
  f = BorderBarFilter()
  for _ in range(40):
    bars = f.update(0.0, angle, W)
  center = bars.steer_x + bars.steer_width / 2
  assert abs(center - expected_center) <= 50
  assert 50 <= bars.steer_width <= 100
  assert 0 <= bars.steer_x <= W - 50
  assert bars.steer_x + bars.steer_width <= W


def test_steering_marker_starts_from_the_left_edge_like_ms_xy():
  bars = BorderBarFilter().update(0.0, 0.0, W)
  assert (bars.steer_x, bars.steer_width) == (490, 100)


def test_non_finite_samples_keep_the_previous_state():
  f = BorderBarFilter()
  f.update(-2.0, 30.0, W)
  before = (f.a_ego_width, f.steering_angle_pos)
  bars = f.update(float("nan"), float("inf"), W)
  assert (f.a_ego_width, f.steering_angle_pos) == before
  assert bars.decel_width == int(before[0])


def _border_source():
  path = Path(__file__).resolve().parents[1] / "onroad/augmented_road_view.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "AugmentedRoadView")
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "_draw_border_carrot")
  return ast.get_source_segment(path.read_text(encoding="utf-8"), method)


def test_border_draws_lamp_feedback_bars_and_no_lateral_debug_text():
  source = _border_source()
  assert "border_lamps(" in source and "blinker_pulse(" in source
  assert "self._border_bars.update(" in source
  assert "BORDER_DECEL_RED" in source and "BORDER_LAMP_ORANGE" in source
  assert "latDebugText" not in source
  assert "rl.ORANGE" not in source


def test_border_keeps_the_ms_xy_navy_for_every_status():
  source = _border_source()
  assert "top_color = bottom_color = self._get_border_color(UIStatus.DISENGAGED)" in source
  for status in ("UIStatus.ENGAGED", "UIStatus.OVERRIDE", "ui_state.status"):
    assert status not in source
