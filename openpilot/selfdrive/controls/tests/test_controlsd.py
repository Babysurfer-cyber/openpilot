import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car


def run_lateral_gate(*, speed=15.0, stopped=False, min_speed=0.0, active=True, lat_enabled=True,
                     temporary_fault=False, permanent_fault=False, gear="drive"):
  # Execute the production state_control path through its lateral gating call,
  # without starting hardware, IPC, model inference, or actuator controllers.
  path = Path(__file__).parents[1] / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
  tree.body = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef))]
  namespace = {
    "math": math, "car": car, "MIN_LATERAL_CONTROL_SPEED": 0.3,
    "resolve_vehicle_model_steer_ratio": lambda *_args: 15.0,
    "lateral_vehicle_parameters": lambda sm, _cp: sm["liveParameters"],
  }
  exec(compile(tree, str(path), "exec"), namespace)
  controls = namespace["Controls"].__new__(namespace["Controls"])
  controls.CP = SimpleNamespace(brand="hyundai", minSteerSpeed=min_speed, lateralTuning=SimpleNamespace(which=lambda: "torque"))
  controls.params = SimpleNamespace(get_float=lambda _key: 0.0)
  controls.lateral_startup = SimpleNamespace(ready=True, update=lambda *_args: True)
  controls.VM = SimpleNamespace(update_geometry=lambda *_args: None, update_params=lambda *_args: None, calc_curvature=lambda *_args: 0.0)
  state = car.CarState.new_message(vEgo=speed, standstill=stopped, gearShifter=gear, latEnabled=lat_enabled,
                                   steerFaultTemporary=temporary_fault, steerFaultPermanent=permanent_fault)

  class SubMaster(dict):
    def all_checks(self, _services):
      return True

  controls.sm = SubMaster({
    "carState": state,
    "liveParameters": SimpleNamespace(stiffnessFactor=1.0, steerRatio=15.0, angleOffsetDeg=0.0, roll=0.0),
    "longitudinalPlan": SimpleNamespace(), "modelV2": SimpleNamespace(),
    "selfdriveState": SimpleNamespace(enabled=active, active=active),
    "liveTorqueParameters": SimpleNamespace(useParams=False),
  })

  class ReachedLateralGate(Exception):
    pass

  result = []

  def capture(_state, lat_active):
    result.append(lat_active)
    raise ReachedLateralGate

  controls.carrot_controls = SimpleNamespace(lat_suspend_control=capture)
  with pytest.raises(ReachedLateralGate):
    controls.state_control()
  return result[0]


@pytest.mark.parametrize("active", [True, False])
def test_lateral_control_stays_on_in_a_driving_gear_without_engagement(active):
  # ms-xy keeps steering while the car is in a driving gear and lateral is switched on.
  assert run_lateral_gate(active=active)


@pytest.mark.parametrize("active", [True, False])
def test_lateral_control_is_off_at_standstill(active):
  assert not run_lateral_gate(active=active, speed=0.0, stopped=True)


@pytest.mark.parametrize("speed,min_speed,expected", [
  (0.1, 0.0, False), (0.25, 0.0, False), (0.31, 0.0, True), (4.9, 5.0, False), (5.0, 5.0, False), (5.1, 5.0, True),
])
def test_moving_car_obeys_the_minimum_lateral_speed(speed, min_speed, expected):
  assert run_lateral_gate(speed=speed, min_speed=min_speed) == expected


@pytest.mark.parametrize("active", [True, False])
@pytest.mark.parametrize("override", [{"lat_enabled": False}, {"temporary_fault": True}, {"permanent_fault": True}])
def test_lateral_switch_and_steering_faults_stop_lateral_control(active, override):
  assert not run_lateral_gate(active=active, **override)


@pytest.mark.parametrize("gear", ["park", "reverse", "neutral", "unknown"])
def test_disengaged_car_does_not_steer_outside_a_driving_gear(gear):
  assert not run_lateral_gate(active=False, gear=gear)
