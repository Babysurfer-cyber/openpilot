# ms-xy1.0: carrot-wip post-fork lateral improvements ported onto the ms-xy controls.
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.drive_helpers import (MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED,
                                                            clip_curvature, laneless_curvature_smooth_tau)
from openpilot.selfdrive.controls.lib.latcontrol import MIN_LATERAL_CONTROL_SPEED
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters
from openpilot.selfdrive.controls.tests.test_lateral_readiness import Messages


def test_laneless_low_speed_smooth_tau_damps_straight_wobble_only():
  assert laneless_curvature_smooth_tau(30.0 / 3.6, 0.001, 0.001) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(25.0, 0.001, 0.001) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(3.0, 0.002, 0.001) == pytest.approx(0.26)
  mid_tau = laneless_curvature_smooth_tau(20.0 / 3.6, 0.002, 0.002)
  assert 0.15 < mid_tau < 0.22
  assert laneless_curvature_smooth_tau(3.0, 0.020, 0.005) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(3.0, 0.002, -0.020) == pytest.approx(0.10)


def lateral_accel_limit(v_ego):
  # Ask clip_curvature for a huge curvature from the same previous value so only the accel clamp applies.
  big = 1.0
  curvature, _ = clip_curvature(v_ego, big, big, 0.0)
  return curvature * v_ego ** 2


@pytest.mark.parametrize("kph,expected", [
  (60, MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED), (80, MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED),
  (100, (MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED + MAX_LATERAL_ACCEL_NO_ROLL) / 2),
  (120, MAX_LATERAL_ACCEL_NO_ROLL), (140, MAX_LATERAL_ACCEL_NO_ROLL),
])
def test_lateral_accel_limit_transitions_between_80_and_120_kph(kph, expected):
  v = kph / 3.6
  limit = min(lateral_accel_limit(v), 0.2 * v ** 2)  # MAX_CURVATURE bounds the low-speed end
  assert limit == pytest.approx(min(expected, 0.2 * v ** 2), rel=1e-6)


def test_ms_xy_keeps_its_low_speed_lateral_allowance():
  assert MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED == 6.0
  assert MAX_LATERAL_ACCEL_NO_ROLL == 3.0


class Reached(Exception):
  pass


def run_state_control(gate):
  path = Path(__file__).parents[1] / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Controls")
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "state_control")
  seen = []

  def capture(CC, _events):
    seen.append(CC.latActive)
    raise Reached

  ns = {"math": math, "np": np, "car": car, "CV": CV, "MIN_LATERAL_CONTROL_SPEED": MIN_LATERAL_CONTROL_SPEED,
        "lateral_vehicle_parameters": lateral_vehicle_parameters, "inhibit_faulted_controls": capture,
        "resolve_vehicle_model_steer_ratio": resolve_vehicle_model_steer_ratio}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), ns)

  sm = Messages()
  sm["carState"] = car.CarState.new_message(canValid=True, vEgo=16.0, gearShifter="drive", latEnabled=True)
  sm["selfdriveState"] = NS(enabled=True, active=True)
  sm["longitudinalPlan"] = NS()
  sm["carrotMan"] = NS(linkClass=0)
  controls = NS(CP=NS(minSteerSpeed=0.0, openpilotLongitudinalControl=True, lateralTuning=NS(which=lambda: "angle"),
                      steerRatio=14.0),
                params=NS(get_float=lambda key: 100.0 if key == "SteerRatioRate" else 0.0, get_bool=lambda _k: False),
                VM=NS(update_geometry=lambda *_a: None, update_params=lambda *_a: None, calc_curvature=lambda *_a: 0.0),
                carrot_controls=NS(lat_suspend_control=lambda _cs, lat_active: lat_active),
                lateral_startup=gate, sm=sm)
  with pytest.raises(Reached):
    ns["state_control"](controls)
  return seen[0]


def test_controlsd_waits_for_first_lateral_readiness():
  gate = NS(update=lambda *_a: False)
  assert run_state_control(gate) is False


def test_controlsd_steers_once_startup_is_confirmed():
  gate = LateralStartupGate(ready=True)
  assert run_state_control(gate) is True


def test_card_and_controlsd_both_latch_startup():
  root = Path(__file__).parents[2]
  card = (root / "car/card.py").read_text(encoding="utf-8")
  controlsd = (root / "controls/controlsd.py").read_text(encoding="utf-8")
  assert "self.lateral_startup.update(self.sm, CS, 'carControl')" in card
  assert "self.lateral_startup.update(self.sm, CS, 'carState')" in controlsd
  assert "CC.latActive = CC.latActive and lateral_ready" in controlsd
