"""0x4BE type-16 previews: kind and speed come from the low 9 bits; a high-bit flag never becomes speed."""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.carstate import VEHICLE_NAVI_MAX_EVENT_DISTANCE, CarState

REAR = 0x321 << 9  # rear-facing camera flag (value >> 9 == 0x321)


def classify(value, offset=80, profile_type=16):
  return CarState._classify_vehicle_navi_profile({"value": value, "offset": offset, "profile_type": profile_type})


def code(kind, limit):
  return ((limit // 5 + 1) << 4) | kind


@pytest.mark.parametrize("value,expected", (
  (code(0, 100), ("camera", 100, 0)),            # fixed
  (code(1, 50), ("camera", 50, 1)),              # signal and speed
  (0x152, ("camera", 100, 2)),                   # mobile-camera box
  (code(0, 150), ("camera", 150, 0)),            # the top speed code
  (code(7, 60), ("speed_limit_zone", 60, 7)),
  (6, ("bump", 0, 6)),
  (code(3, 60), None),                           # mobile enforcement zone: not decelerated
  (9, None), (8, None), (12, None),              # seen on EV6, meaning unknown
  ((1 << 4) | 0, None),                          # speed code 1 is 0 km/h
  (0xFFFFFFFF, None),                            # unset signal
))
def test_unflagged_values_keep_their_meaning(value, expected):
  assert classify(value) == expected


@pytest.mark.parametrize("value,expected", (
  (0x642D2, ("camera", 60, 2)),                  # labelled rear box @60 (reference branch)
  (REAR | code(1, 50), ("camera", 50, 1)),       # rear signal-and-speed camera
  (REAR | code(0, 30), ("camera", 30, 0)),       # rear speed camera in a school zone
))
def test_rear_flag_keeps_the_low_bits_limit(value, expected):
  assert classify(value) == expected


@pytest.mark.parametrize("value", (REAR | code(7, 80), REAR | 6, REAR | code(3, 60)))
def test_flagged_zone_bump_or_mobile_zone_is_ignored(value):
  assert classify(value) is None


def test_no_value_decodes_above_150_kph():
  for high in (0, 1, 0x321, 0x7FFFFF):
    for low in range(0x200):
      event = classify((high << 9) | low)
      if event is not None and event[0] in ("camera", "speed_limit_zone"):
        assert 5 <= event[1] <= 150 and event[1] % 5 == 0
        assert event == classify(low)


@pytest.mark.parametrize("offset,in_range", ((0, False), (1, True), (VEHICLE_NAVI_MAX_EVENT_DISTANCE, True),
                                             (VEHICLE_NAVI_MAX_EVENT_DISTANCE + 1, False)))
def test_camera_offset_range_is_unchanged(offset, in_range):
  for value in (code(0, 60), REAR | code(0, 60)):
    assert (classify(value, offset) is not None) == in_range


def test_only_type_16_is_classified():
  assert classify(0x642D2, profile_type=0) is None


# speed-control camera queue, through a real parser
DBC = "hyundai_canfd_generated"
PROFILE = "NEW_MSG_4BE"
START = 2_000_000_000


class Queue:
  def __init__(self):
    self.cp = CANParser(DBC, [(PROFILE, math.nan)], 0)
    self.cs = CarState.__new__(CarState)
    self.cs.vehicleNaviCanControl = True
    self.cs.navi_segment_4b9 = None
    self.cs.navi_profile_4be = self.cp.vl[PROFILE]
    self.cs.vehicleNaviProfileTimestamp = 0
    self.cs.vehicleNaviRouteResetTimestamp = 0
    self.cs.vehicleNaviEvents = []
    self.cs.totalDistance = 0.0

  def step(self, timestamp, value=None, offset=0, odometer=0.0):
    frames = [] if value is None else [CANPacker(DBC).make_can_msg(PROFILE, 0, {
      "PROLONG_VALUE": value, "PROLONG_OFFSET": offset, "PROLONG_PROFILE_TYPE": 16})]
    self.cp.update([(timestamp, frames)])
    self.cs.totalDistance = odometer
    return self.cs._update_vehicle_navi_events(self.cp)


def test_rear_camera_reaches_speed_control_at_its_limit():
  queue = Queue()
  assert queue.step(START, 0x642D2, 300) == (0.0, 0.0)           # 60 km/h: counted from 50 m
  assert queue.step(START + 100_000_000, odometer=260) == (60, 40)
  assert queue.cs.vehicleNaviEvents[0]["speed"] == 60


def test_flagged_zone_does_not_reach_speed_control():
  queue = Queue()
  assert queue.step(START, REAR | code(7, 80)) == (0.0, 0.0)
  assert queue.cs.vehicleNaviEvents == []
