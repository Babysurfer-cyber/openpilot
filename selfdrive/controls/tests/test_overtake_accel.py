"""Automatic overtake: up to 1.5 times the configured speed-band acceleration while overtaking."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.conversions import Conversions as CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import (OVERTAKE_ACCEL_IDLE as IDLE, OVERTAKE_ACCEL_ACTIVE as ACTIVE,
                                                                    OVERTAKE_ACCEL_INHIBIT as INHIBIT)
from openpilot.selfdrive.controls.lib.overtake_accel import (
  GAIN_DOWN_PER_S, GAIN_UP_PER_S, OVERTAKE_ACCEL_GAIN, OvertakeAccelBoost, overtake_accel_limit,
)
from openpilot.selfdrive.controls.tests import test_motion_longitudinal_integration as harness

planner_module = harness.planner_module
mpc_module = harness.mpc_module

# CruiseMaxVals0..6 defaults (common/params_keys.h), x0.01 m/s^2 at 0/10/40/60/80/110/140 km/h
DEFAULT_VALS = [1.6, 2.0, 1.6, 1.3, 1.1, 0.95, 0.8]
BP = [0., 10 * CV.KPH_TO_MS, 40 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 80 * CV.KPH_TO_MS, 110 * CV.KPH_TO_MS, 140 * CV.KPH_TO_MS]


def run(boost, state, seconds, model_ok=True):
  for _ in range(round(seconds / DT_MDL)):
    boost.update(model_ok, state)
  return boost.gain


def test_constants():
  assert OVERTAKE_ACCEL_GAIN == 1.5
  assert (IDLE, ACTIVE, INHIBIT) == (0, 1, 2)
  assert ACCEL_MAX == 2.5  # car controller and panda safety use the same 2.5 m/s^2 limit


@pytest.mark.parametrize("state,overtaking", [(IDLE, False), (ACTIVE, True), (INHIBIT, False), (3, False), (4, False), (5, False)])
def test_only_overtaking_states_raise_the_gain(state, overtaking):
  boost = OvertakeAccelBoost()
  assert run(boost, state, 2.0) == (OVERTAKE_ACCEL_GAIN if overtaking else 1.0)
  assert boost.overtaking == overtaking


def test_missing_or_invalid_model_is_not_overtaking():
  boost = OvertakeAccelBoost()
  assert run(boost, ACTIVE, 2.0, model_ok=False) == 1.0
  run(boost, ACTIVE, 2.0)
  assert boost.gain == OVERTAKE_ACCEL_GAIN
  # model lost mid-overtake: ramps back down like the end of the overtake
  boost.update(False, ACTIVE)
  assert boost.gain == pytest.approx(OVERTAKE_ACCEL_GAIN - GAIN_DOWN_PER_S * DT_MDL)


@pytest.mark.parametrize("bad", [None, "x", object()])
def test_unreadable_state_is_not_overtaking(bad):
  boost = OvertakeAccelBoost()
  assert run(boost, bad, 1.0) == 1.0


def test_gain_ramps_in_over_1_s_and_out_over_2_s():
  boost = OvertakeAccelBoost()
  boost.update(True, ACTIVE)
  assert boost.gain == pytest.approx(1.0 + GAIN_UP_PER_S * DT_MDL)
  assert run(boost, ACTIVE, 0.45) == pytest.approx(1.25)
  assert run(boost, ACTIVE, 0.5) == pytest.approx(OVERTAKE_ACCEL_GAIN)
  assert run(boost, ACTIVE, 5.0) == OVERTAKE_ACCEL_GAIN   # held while passing
  assert run(boost, IDLE, 1.0) == pytest.approx(1.25)   # return wait: ramps out
  assert run(boost, IDLE, 1.0) == pytest.approx(1.0)
  assert run(boost, IDLE, 1.0) == 1.0


def test_cancel_mid_ramp_never_steps():
  boost = OvertakeAccelBoost()
  previous = boost.gain
  for state in [ACTIVE] * 6 + [IDLE] * 10 + [ACTIVE] * 30 + [IDLE] * 50:
    gain = boost.update(True, state)
    assert abs(gain - previous) <= max(GAIN_UP_PER_S, GAIN_DOWN_PER_S) * DT_MDL + 1e-9
    assert 1.0 <= gain <= OVERTAKE_ACCEL_GAIN
    previous = gain


@pytest.mark.parametrize("kph,normal,overtake", [
  (0, 1.6, 2.4),
  (10, 2.0, 2.5),    # 3.0 capped at ACCEL_MAX
  (40, 1.6, 2.4),
  (60, 1.3, 1.95),
  (80, 1.1, 1.65),
  (110, 0.95, 1.425),
  (140, 0.8, 1.2),
])
def test_default_speed_bands_times_1_5(kph, normal, overtake):
  configured = float(np.interp(kph * CV.KPH_TO_MS, BP, DEFAULT_VALS))
  assert overtake_accel_limit(configured, 1.0, 1.0) == pytest.approx(normal)
  assert overtake_accel_limit(configured, 1.0, OVERTAKE_ACCEL_GAIN) == pytest.approx(overtake)


def test_user_configured_values_times_1_5():
  assert overtake_accel_limit(0.7, 1.0, 1.5) == pytest.approx(1.05)
  assert overtake_accel_limit(0.6, 1.0, 1.5) == pytest.approx(0.9)
  assert overtake_accel_limit(0.01, 1.0, 1.5) == pytest.approx(0.015)
  assert overtake_accel_limit(0.7, 1.0, 1.25) == pytest.approx(0.875)  # mid ramp


@pytest.mark.parametrize("factor,expected", [
  (1.2, 1.2),   # High: 0.96 normally, 1.5x configured while overtaking (the 1.2 does not stack)
  (1.0, 1.2),
  (0.9, 1.08),  # Eco
  (0.8, 0.96),  # Safe
])
def test_drive_mode_factor(factor, expected):
  assert overtake_accel_limit(0.8, factor, 1.5) == pytest.approx(expected)


def test_never_below_normal_and_never_above_accel_max():
  # High mode, mid ramp: 0.8 x 1.1 = 0.88 < normal 0.96 -> normal
  assert overtake_accel_limit(0.8, 1.2, 1.1) == pytest.approx(0.96)
  # a configured value already above ACCEL_MAX keeps the existing behavior; the overtake adds nothing
  assert overtake_accel_limit(2.5, 1.2, 1.5) == pytest.approx(3.0)
  assert overtake_accel_limit(2.0, 1.0, 1.5) == pytest.approx(ACCEL_MAX)
  assert overtake_accel_limit(2.0, 1.0, 1.5, accel_max=2.0) == pytest.approx(2.0)


def test_carrot_planner_get_carrot_accel_uses_the_gain():
  from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner, DrivingMode
  carrot = NS(**{f"cruiseMaxVals{i}": v for i, v in enumerate(DEFAULT_VALS)},
              myDrivingMode=DrivingMode.Normal, myHighModeFactor=1.2, mySafeFactor=1.0)
  v = 110 * CV.KPH_TO_MS
  assert CarrotPlanner.get_carrot_accel(carrot, v) == pytest.approx(0.95)
  assert CarrotPlanner.get_carrot_accel(carrot, v, 1.5) == pytest.approx(1.425)
  carrot.myDrivingMode = DrivingMode.High
  assert CarrotPlanner.get_carrot_accel(carrot, v) == pytest.approx(1.14)
  assert CarrotPlanner.get_carrot_accel(carrot, v, 1.5) == pytest.approx(1.425)
  carrot.myDrivingMode, carrot.mySafeFactor = DrivingMode.Safe, 0.8
  assert CarrotPlanner.get_carrot_accel(carrot, v, 1.5) == pytest.approx(1.14)


# ───────────────────────── production planner ─────────────────────────
def planner_and_carrot(module):
  planner = module["LongitudinalPlanner"](NS(openpilotLongitudinalControl=True), init_v=15.0)
  calls = []

  def get_carrot_accel(v_ego, *gain):
    calls.append(gain)
    return overtake_accel_limit(0.5, 1.0, gain[0] if gain else 1.0)

  carrot = NS(mode="acc", soft_hold_active=False, jerk_factor_apply=1.0, aChangeCostStarting=10.0,
              lane_change_active=False, update=lambda *_: 72.0, get_carrot_accel=get_carrot_accel)
  return planner, carrot, calls


def inputs(state, *, hud_state=0, model_ok=True, experimental=False):
  sm = harness.PlannerInputs(risk=False)
  sm["modelV2"].meta.autoOvertakeAccelState = state
  sm["modelV2"].meta.autoOvertakeState = hud_state
  sm["selfdriveState"].experimentalMode = experimental
  sm["carControl"].longActive = True
  sm.alive["modelV2"] = sm.valid["modelV2"] = model_ok
  return sm


def test_planner_raises_only_the_upper_limit_while_overtaking(planner_module):
  planner, carrot, calls = planner_and_carrot(planner_module)
  planner.update(inputs(0), carrot)
  assert planner.mpc.accel_limits[1] == pytest.approx(0.5)
  assert calls[-1] == ()  # existing one-argument call when not overtaking
  lower = planner.mpc.accel_limits[0]
  for _ in range(round(1.0 / DT_MDL)):
    planner.update(inputs(ACTIVE, hud_state=2), carrot)
  assert planner.overtake_accel.gain == pytest.approx(1.5)
  assert planner.mpc.accel_limits[1] == pytest.approx(0.75)
  assert calls[-1] == (pytest.approx(1.5),)
  assert planner.mpc.accel_limits[0] == pytest.approx(lower)


def test_planner_ramps_out_after_the_overtake(planner_module):
  planner, carrot, _ = planner_and_carrot(planner_module)
  for _ in range(round(1.0 / DT_MDL)):
    planner.update(inputs(ACTIVE, hud_state=2), carrot)
  assert planner.mpc.accel_limits[1] == pytest.approx(0.75)
  planner.update(inputs(IDLE, hud_state=3), carrot)
  assert planner.mpc.accel_limits[1] == pytest.approx(0.5 * (1.5 - GAIN_DOWN_PER_S * DT_MDL))
  for _ in range(round(2.0 / DT_MDL)):
    planner.update(inputs(IDLE, hud_state=3), carrot)
  assert planner.mpc.accel_limits[1] == pytest.approx(0.5)


def test_planner_ignores_overtake_state_of_invalid_model(planner_module):
  planner, carrot, _ = planner_and_carrot(planner_module)
  for _ in range(round(1.0 / DT_MDL)):
    planner.update(inputs(ACTIVE, hud_state=2, model_ok=False), carrot)
  assert planner.overtake_accel.gain == 1.0
  assert planner.mpc.accel_limits[1] == pytest.approx(0.5)


def test_planner_blended_mode_keeps_its_own_limits(planner_module):
  planner, carrot, calls = planner_and_carrot(planner_module)
  carrot.mode = "blended"
  for _ in range(round(1.0 / DT_MDL)):
    planner.update(inputs(ACTIVE, hud_state=2, experimental=True), carrot)
  assert not calls


@pytest.mark.parametrize("hud_state", [2, 4, 5])
def test_planner_mode2_inhibit_clears_previous_boost(planner_module, hud_state):
  planner, carrot, calls = planner_and_carrot(planner_module)
  for _ in range(round(1.0 / DT_MDL)):
    planner.update(inputs(ACTIVE, hud_state=2), carrot)
  assert planner.overtake_accel.gain == pytest.approx(1.5)
  for _ in range(round(3.0 / DT_MDL)):
    planner.update(inputs(INHIBIT, hud_state=hud_state), carrot)
    assert planner.overtake_accel.gain == 1.0
    assert not planner.overtake_accel.overtaking
    assert calls[-1] == ()
    assert planner.mpc.accel_limits[1] == pytest.approx(0.5)
  planner.update(inputs(ACTIVE, hud_state=2), carrot)
  assert planner.overtake_accel.gain == pytest.approx(1.0 + GAIN_UP_PER_S * DT_MDL)


@pytest.mark.parametrize("hud_state", [2, 4])
def test_planner_legacy_hud_does_not_enable_boost(planner_module, hud_state):
  planner, carrot, calls = planner_and_carrot(planner_module)
  sm = harness.PlannerInputs(risk=False)
  sm["carControl"].longActive = True
  sm["modelV2"].meta.autoOvertakeState = hud_state
  assert sm["modelV2"].meta.autoOvertakeAccelState == IDLE
  for _ in range(round(2.0 / DT_MDL)):
    planner.update(sm, carrot)
    assert planner.overtake_accel.gain == 1.0
    assert calls[-1] == ()
