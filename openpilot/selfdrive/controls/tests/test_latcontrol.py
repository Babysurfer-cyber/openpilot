import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai import carstate
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib import latcontrol_torque
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque


class MemoryParams:
  """LateralTorqueCustom off, no recorded fingerprints."""
  def get(self, key, *_args, **_kwargs):
    return str({bus: {} for bus in range(8)}) if key == "FingerPrints" else None

  def get_int(self, _key):
    return 0

  def get_float(self, _key):
    return 0.0

  def get_bool(self, _key):
    return False


@pytest.fixture
def ev6(monkeypatch):
  for module in (carstate, latcontrol_torque):
    monkeypatch.setattr(module, "Params", MemoryParams)
  CarInterface = interfaces[HYUNDAI.KIA_EV6]
  CP = CarInterface.get_non_essential_params(HYUNDAI.KIA_EV6)
  assert CP.steerControlType == car.CarParams.SteerControlType.torque
  assert CP.lateralTuning.which() == "torque"
  controller = LatControlTorque(CP.as_reader(), CarInterface(CP))
  VM = VehicleModel(CP)
  params = log.LiveParametersData.new_message()

  def run(*, curvature=0.0, curvature_limited=False, steer_limited=False, active=True, speed=30.0, pressed=False, steps=1000):
    CS = car.CarState.new_message(vEgo=speed, steeringPressed=pressed)
    for _ in range(steps):
      torque, _, lac_log = controller.update(active, CS, VM, params, steer_limited, curvature,
                                             car.CarControl.new_message(), curvature_limited)
    return torque, lac_log
  return run


def test_saturation(ev6):
  # Saturate for curvature limited and controller limited
  assert ev6(curvature_limited=True)[1].saturated
  assert not ev6()[1].saturated
  assert ev6(curvature=1.0)[1].saturated


@pytest.mark.parametrize("exempt", [{"steer_limited": True}, {"pressed": True}, {"speed": 9.0}])
def test_saturation_is_not_reported_while_the_limit_has_another_cause(ev6, exempt):
  assert not ev6(curvature_limited=True, **exempt)[1].saturated


def test_torque_follows_the_requested_direction_and_stops_when_inactive(ev6):
  left, right = ev6(curvature=0.002, steps=1)[0], ev6(curvature=-0.002, steps=1)[0]
  assert left * right < 0
  assert -1.0 <= min(left, right) and max(left, right) <= 1.0
  torque, lac_log = ev6(curvature=0.002, active=False, steps=1)
  assert torque == 0.0 and not lac_log.active
