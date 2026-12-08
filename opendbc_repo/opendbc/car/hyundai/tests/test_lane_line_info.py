"""carState.laneLineInfoValid: the OEM lane type/color is reported fresh, never from a stopped message.

CANParser keeps the last values of a message that stopped, so left/rightLaneLine alone would keep reporting
an old "dashed" line. The age uses the same clock and bound as the BSD inputs.
"""
import math

import pytest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai import blindspot_inputs, carstate, hyundaicanfd
from opendbc.car.hyundai.carstate import LANE_LINE_INFO_MAX_AGE_NS, CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR, HyundaiFlags

START = 1_000_000_000
WHITE_DASHED = {"LEFT_LANE_TYPE": 0, "LEFT_LANE_COLOR": 1, "RIGHT_LANE_TYPE": 0, "RIGHT_LANE_COLOR": 1}
YELLOW_SOLID = {"LEFT_LANE_TYPE": 1, "LEFT_LANE_COLOR": 2, "RIGHT_LANE_TYPE": 1, "RIGHT_LANE_COLOR": 2}


class Ev6:
  def __init__(self, monkeypatch, message="CAM_0x2a4", bus="cam"):
    class Params:
      def get(self, key, *args, **kwargs):
        return str({0: {}, 1: {}, 2: {}, 4: {}, 5: {}, 6: {}}) if key == "FingerPrints" else None

      def get_int(self, _key):
        return 0

      def get_bool(self, _key):
        return False

    for module in (carstate, hyundaicanfd):
      monkeypatch.setattr(module, "Params", Params)
    self.clock = START
    monkeypatch.setattr(blindspot_inputs, "monotonic_ns", lambda: self.clock)
    flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC
    cp = structs.CarParams.new_message(brand="hyundai", carFingerprint=CAR.KIA_EV6, flags=int(flags),
                                       enableBsm=True, wheelSpeedFactor=1.0, openpilotLongitudinalControl=True)
    cp.init("safetyConfigs", 1)
    self.state = CarState(cp)
    self.state.controls_ready_count = 500
    self.parsers = self.state.get_can_parsers(cp)
    for parser in self.parsers.values():
      parser.controls_ready = True
    self.buses = CanBus(cp)
    self.message = message
    self.bus = self.buses.CAM if bus == "cam" else self.buses.ACAN
    # What startup discovery does once the message was seen.
    parser = next(p for p in self.parsers.values() if p.bus == self.bus)
    parser._add_message(message, math.nan)
    setattr(self.state, "cam_0x2a4" if message == "CAM_0x2a4" else "cam_0x362", parser.vl[message])
    self.packer = CANPacker("hyundai_canfd_generated")
    self.now = START

  def step(self, lane=None, elapsed_ns=50_000_000):
    self.now += elapsed_ns
    self.clock += elapsed_ns
    frames = [self.packer.make_can_msg("ADRV_0x1ea", self.buses.CAM, {})]
    if lane is not None:
      frames.append(self.packer.make_can_msg(self.message, self.bus, lane))
    for parser in self.parsers.values():
      parser.update([(self.now, frames)])
    return self.state.update(self.parsers)

  def quiet(self, elapsed_ns):
    """No CAN packet at all: the parsers' clocks stop."""
    self.clock += elapsed_ns
    return self.state.update(self.parsers)


@pytest.mark.parametrize("message,bus", (("CAM_0x2a4", "cam"), ("CAM_0x2a4", "alt"), ("CAM_0x362", "cam")))
def test_fresh_lane_info_is_valid(monkeypatch, message, bus):
  car = Ev6(monkeypatch, message, bus)
  ret = car.step(WHITE_DASHED)
  assert ret.laneLineInfoValid
  assert ret.leftLaneLine == 10 and ret.rightLaneLine == 10


def test_stopped_lane_message_keeps_its_values_but_is_not_valid(monkeypatch):
  car = Ev6(monkeypatch)
  car.step(WHITE_DASHED)
  elapsed = 0
  while elapsed + 50_000_000 <= LANE_LINE_INFO_MAX_AGE_NS:
    elapsed += 50_000_000
    assert car.step().laneLineInfoValid
  ret = car.step()
  assert ret.rightLaneLine == 10  # the parser still holds the old type
  assert not ret.laneLineInfoValid
  ret = car.step(YELLOW_SOLID)
  assert ret.laneLineInfoValid and ret.rightLaneLine == 21


def test_no_can_packets_ages_lane_info(monkeypatch):
  car = Ev6(monkeypatch)
  assert car.step(WHITE_DASHED).laneLineInfoValid
  assert car.quiet(LANE_LINE_INFO_MAX_AGE_NS).laneLineInfoValid
  assert not car.quiet(1).laneLineInfoValid


def test_missing_lane_message_is_not_valid(monkeypatch):
  car = Ev6(monkeypatch)
  car.state.cam_0x2a4 = None
  ret = car.step()
  assert not ret.laneLineInfoValid
  assert ret.leftLaneLine == 0  # unchanged default when the car has no lane message
