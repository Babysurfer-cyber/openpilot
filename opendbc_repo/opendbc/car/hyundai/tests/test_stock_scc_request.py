"""The stock SCC's own acceleration request is kept for the logs (carState.stockSccAccel)."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.tests.test_auto_hold import MemoryParams
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def car_state(monkeypatch, *, acc_mode, request, age_s=0.0):
  for module in (carstate, hyundaicanfd):
    monkeypatch.setattr(module, "Params", MemoryParams)
  params = structs.CarParams.new_message(
    brand="hyundai", carFingerprint=CAR.KIA_EV6, wheelSpeedFactor=1.0, openpilotLongitudinalControl=True,
    flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CANFD_CAMERA_SCC),
  )
  params.init("safetyConfigs", 1)
  state = CarState(params)
  state.controls_ready_count = 500
  parsers = state.get_can_parsers(params)
  parsers[Bus.cam]._add_message("SCC_CONTROL")
  packer, buses = CANPacker("hyundai_canfd_generated"), CanBus(params)
  frame = packer.make_can_msg("SCC_CONTROL", buses.CAM, {"ACCMode": acc_mode, "aReqValue": request})
  for parser in parsers.values():
    parser.controls_ready = True
    parser.update([(1_000_000_000, [frame])])
    if age_s:
      parser.update([(1_000_000_000 + int(age_s * 1e9), [])])
  return state.update_canfd(parsers)


@pytest.mark.parametrize("request_mps2", (0.6, -0.4, -2.29))
@pytest.mark.parametrize("acc_mode, valid", ((0, False), (1, True), (2, True), (4, False)))
def test_request_and_when_it_counts(monkeypatch, acc_mode, valid, request_mps2):
  state = car_state(monkeypatch, acc_mode=acc_mode, request=request_mps2)
  assert state.stockSccAccel == pytest.approx(request_mps2, abs=0.006)
  assert state.stockSccAccelValid == valid


def test_an_old_request_does_not_count(monkeypatch):
  assert not car_state(monkeypatch, acc_mode=1, request=-1.0, age_s=3.0).stockSccAccelValid
