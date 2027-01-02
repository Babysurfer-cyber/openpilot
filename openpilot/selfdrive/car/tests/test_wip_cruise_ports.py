# ms-xy1.0: carrot-wip post-fork cruise improvements ported onto the ms-xy cruise logic.
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car import cruise as cruise_mod
from openpilot.selfdrive.car.cruise import (AUTO_CRUISE_MAX_STEERING_ANGLE, VCruiseCarrot,
                                            is_hold_interlock_active)
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels, next_gap_personality, supported_gap_levels


def control_helper(**state):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = False
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 0
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper.logs = []
  helper._add_log = helper.logs.append
  for key, value in state.items():
    setattr(helper, key, value)
  return helper


@pytest.mark.parametrize("brake_hold_active,parking_brake,active", [
  (False, False, False), (True, False, True), (False, True, True), (True, True, True),
])
def test_hold_interlock_sources(brake_hold_active, parking_brake, active):
  assert is_hold_interlock_active(car.CarState(brakeHoldActive=brake_hold_active, parkingBrake=parking_brake)) is active


@pytest.mark.parametrize("interlock", ["_hold_interlock_active", "_steering_interlock_active"])
def test_interlocks_block_automatic_activation_but_not_cancel(interlock):
  helper = control_helper(**{interlock: True})
  helper._cruise_control(1, -1, "Cruise on (speed)")
  assert helper._activate_cruise == 0
  assert "interlock active" in helper.logs[-1]
  helper._cruise_control(-1, 0, "Cruise off (test)")
  assert helper._activate_cruise == -1


def test_activation_still_works_without_interlocks():
  helper = control_helper()
  helper._cruise_control(1, -1, "Cruise on (speed)")
  assert helper._activate_cruise == 1


def test_steering_interlock_threshold_leaves_margin_below_eps_fault_avoidance():
  assert AUTO_CRUISE_MAX_STEERING_ANGLE == 70.0


def state_helper(blinker_side=None, brake_released=True):
  helper = control_helper()
  helper.params = SimpleNamespace(get_bool=lambda _key: False)
  helper.v_cruise_kph = 80
  helper.v_ego_kph_set = 60
  helper.autoGasTokSpeed = 30
  helper._gas_tok = False
  helper._gas_pressed_count = 0
  helper._gas_tok_timer = 40
  helper._brake_pressed_count = -1 if brake_released else 0
  helper.xState = 0
  helper.d_rel = 0
  helper.aTarget = 0.0
  helper.autoGasSyncSpeed = False
  helper._auto_speed_up = lambda v: v
  CS = car.CarState(leftBlinker=blinker_side == "left", rightBlinker=blinker_side == "right", aEgo=0.0)
  return helper, CS, car.CarControl(enabled=False)


@pytest.mark.parametrize("side", ["left", "right"])
def test_brake_release_does_not_auto_engage_with_blinker_on(side):
  helper, CS, CC = state_helper(side)
  helper._update_cruise_state(CS, CC, 80)
  assert helper._activate_cruise == 0


def test_brake_release_auto_engages_without_blinker():
  helper, CS, CC = state_helper(None)
  helper._update_cruise_state(CS, CC, 80)
  assert helper._activate_cruise == 1


@pytest.mark.parametrize("maximum,requested,expected", [
  (4, 4, 4), (3, 4, 3), (4, 2, 2), (3, 2, 2), (4, 3, 3),
  (3, 0, 3), (4, 0, 4), (0, 4, 3), (4, 99, 4), (3, 1, 2),
])
def test_gap_cycle_limits(maximum, requested, expected):
  assert cruise_gap_levels(requested, maximum) == expected


def gap_branch():
  path = Path(cruise_mod.__file__)
  tree = ast.parse(path.read_text(encoding="utf-8"))
  node = next(n for n in ast.walk(tree)
              if isinstance(n, ast.If) and ast.unparse(n.test) == "button_type == ButtonType.gapAdjustCruise")
  return compile(ast.Module(body=node.body, type_ignores=[]), str(path), "exec")


def press_gap(openpilot_long, maximum, requested, current, pcm_gap):
  values = {"LongitudinalPersonalityMax": maximum, "CruiseGapLevels": requested, "LongitudinalPersonality": current}
  helper = SimpleNamespace(CP=SimpleNamespace(openpilotLongitudinalControl=openpilot_long),
                           params=SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__))
  ns = {"self": helper, "CS": SimpleNamespace(pcmCruiseGap=pcm_gap), "np": np,
        "supported_gap_levels": supported_gap_levels, "cruise_gap_levels": cruise_gap_levels,
        "next_gap_personality": next_gap_personality}
  exec(gap_branch(), ns)
  return values["LongitudinalPersonality"]


@pytest.mark.parametrize("maximum,requested,expected", [
  (4, 2, [1, 0, 1, 0]), (4, 3, [3, 2, 1, 3]), (4, 4, [3, 2, 1, 0]), (3, 4, [2, 1, 0, 2]),
])
def test_openpilot_long_gap_button_cycles_selected_levels(maximum, requested, expected):
  current = 0
  for personality in expected:
    current = press_gap(True, maximum, requested, current, pcm_gap=0)
    assert current == personality


@pytest.mark.parametrize("openpilot_long,requested,pcm_gap,current,expected", [
  (True, 2, 4, 3, 1),   # reducing from TF4 enters TF2 on the next press
  (True, 3, 4, 0, 3),   # TF1 is not in the three-gap cycle: the next press enters its top gap
  (True, 4, 3, 0, 3),   # openpilot long cycles its own gap even when a stock gap is reported
  (True, 4, 4, 3, 2),
  (False, 2, 4, 0, 3),  # stock ACC follows the car's gap
  (False, 2, 0, 0, 3),
])
def test_gap_button_reduction_and_stock_gap(openpilot_long, requested, pcm_gap, current, expected):
  assert press_gap(openpilot_long, 4, requested, current, pcm_gap) == expected


# carrot-wip 5d3f83bd2/8ab916ca7: the model speed-up raises the cruise only up to a live road limit.
def make_auto_speed_helper(limit):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up = False
  helper.current_driving_mode = 3
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = 0., 0.
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = -1, 1.
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.nRoadLimitSpeed_last = helper.nRoadLimitSpeed = limit
  return helper


@pytest.mark.parametrize("active, external, live", [
  (0, False, False), (1, False, True), (2, False, True),  # navigation app (1, 2 with SDI) / KISA (2)
  (3, False, False), (4, False, False), (5, False, False), (6, False, False),  # stock-navi events keep an old value
  (5, True, True),  # an external route owns the limit even while a bump event is shown
])
def test_only_navigation_or_kisa_make_carrot_road_limit_live(active, external, live):
  carrot_man = SimpleNamespace(activeCarrot=active, externalRouteActive=external)
  assert VCruiseCarrot._carrot_road_limit_live(carrot_man) is live


@pytest.mark.parametrize("road, live, car_limit, model_speed, wanted", [
  (30, False, 0, 1.1, 0),    # a stale boot 30 no longer raises the cruise (was 33)
  (60, False, 0, 1.1, 0),    # a stale 60 on a 30 road no longer raises to 66
  (60, False, 30, 1.1, 33),  # stock limit fell before carrotMan refreshed
  (30, False, 60, 1.1, 33),  # no premature increase while waiting for confirmation
  (40, True, 0, 1.1, 44),    # live navigation / KISA limit: unchanged
  (40, False, 40, 1.1, 44),  # the car reports a limit this cycle: unchanged
  (60, False, 0, -1.1, 0),   # a negative value raises by the same rule
])
def test_model_speed_up_wants_only_a_live_limit(road, live, car_limit, model_speed, wanted):
  helper = make_auto_speed_helper(road)
  helper.applyModelSpeed, helper.model_v_kph = model_speed, 100.
  helper._road_limit_live = live
  helper._speed_up_limit = helper._live_road_limit(car.CarState(speedLimit=car_limit))
  # Owner request 2027-01-02: the raise waits for RES + (test_model_speed_request.py).
  assert helper._auto_speed_up(20) == 20
  assert helper._model_speed_wanted == pytest.approx(wanted)


def test_a_negative_model_speed_still_lowers_the_cruise():
  helper = make_auto_speed_helper(60)
  helper.applyModelSpeed, helper._speed_up_limit = -1.1, 0
  for model_kph, expected in ((100., 66.), (40., 44.)):
    helper.model_v_kph = model_kph
    assert helper._auto_speed_up(90) == pytest.approx(expected)


def test_auto_mode_keeps_its_own_target():
  helper = make_auto_speed_helper(60)
  helper.current_driving_mode = 5
  helper.applyModelSpeed, helper.model_v_kph = 1.1, 100.
  helper._road_limit_live = True
  helper._speed_up_limit = helper._live_road_limit(car.CarState())
  assert helper._auto_speed_up(20) == 20


def test_update_v_cruise_refreshes_liveness_and_limit_each_cycle():
  tree = ast.parse(Path(cruise_mod.__file__).read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "VCruiseCarrot")
  update = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "update_v_cruise")
  source = ast.unparse(update)
  assert "self._road_limit_live = self._carrot_road_limit_live(carrot_man)" in source
  assert "self._road_limit_live = False" in source
  assert source.index("self._road_limit_live = False") < source.index("self._speed_up_limit = self._live_road_limit(CS)")
