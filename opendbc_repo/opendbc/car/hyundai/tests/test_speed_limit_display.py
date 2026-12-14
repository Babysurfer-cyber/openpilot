"""On-screen road limit (CarState.speedLimitDisplay): camera, else 0x4A3, else the last 0x4BE zone. Display only."""
import ast
import inspect
import math
import textwrap

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai import speed_limit_display as D
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.speed_limit_display import SpeedLimitDisplay


def zone(display, limit, odometer, timestamp=1):
  display.add(timestamp, "speed_limit_zone", limit, 0, odometer)


def camera(display, limit, offset, odometer, timestamp=1):
  display.add(timestamp, "camera", limit, offset, odometer)


def test_4a3_road_limit_and_its_camera_section():
  display = SpeedLimitDisplay()
  assert display.update(0, True, 80, 0) == (80, False)
  assert display.update(0, True, 80, 2) == (80, True)


def test_last_zone_holds_where_4a3_has_no_limit():
  # A zone arrives once, with offset 0, when the limit changes: it holds well past the 30 m of the camera queue.
  display = SpeedLimitDisplay()
  zone(display, 50, 1000)
  for odometer in (1000, 1031, 3000, 1000 + D.ZONE_HOLD_M):
    assert display.update(odometer, True, 0, 0) == (50, False)
  assert display.update(1001 + D.ZONE_HOLD_M, True, 0, 0) == (0, False)
  assert display.zone is None


def test_a_new_zone_replaces_and_reanchors_the_hold():
  display = SpeedLimitDisplay()
  zone(display, 50, 0)
  zone(display, 50, 4000)
  assert display.update(8000, True, 0, 0) == (50, False)
  zone(display, 30, 8000)
  assert display.update(8000, True, 0, 0) == (30, False)


def test_4a3_comes_before_a_held_zone():
  # On IC/JC links the last zone is often still the mainline's; 0x4A3 has the ramp's limit.
  display = SpeedLimitDisplay()
  zone(display, 100, 0)
  assert display.update(100, True, 50, 0) == (50, False)
  assert display.update(200, True, 0, 0) == (100, False)


def test_nothing_without_current_4a3_and_the_zone_returns_with_it():
  display = SpeedLimitDisplay()
  zone(display, 60, 0)
  camera(display, 50, 40, 0)
  assert display.update(10, False, 80, 2) == (0, False)
  assert display.update(20, True, 0, 0) == (50, True)
  assert display.update(100, True, 0, 0) == (60, False)


@pytest.mark.parametrize("limit,offset,shown", ((50, 50, True), (50, 51, False), (80, 100, True), (80, 101, False),
                                                (79, 51, False), (110, 100, True)))
def test_camera_range_matches_the_speed_control_queue(limit, offset, shown):
  display = SpeedLimitDisplay()
  camera(display, limit, offset, 0)
  assert display.update(0, True, 0, 0) == ((limit, True) if shown else (0, False))


def test_camera_comes_first_and_drops_once_passed():
  display = SpeedLimitDisplay()
  camera(display, 40, 300, 0)
  assert display.update(0, True, 60, 2) == (60, True)  # far camera: the 4A3 section limit
  assert display.update(260, True, 60, 0) == (40, True)
  assert display.update(299, True, 60, 0) == (40, True)
  assert display.update(300, True, 60, 0) == (60, False)
  assert display.cameras == []


def test_nearest_camera_in_range_wins_and_repeats_merge():
  display = SpeedLimitDisplay()
  camera(display, 60, 90, 0)
  camera(display, 30, 400, 0)
  camera(display, 30, 410, 0)  # the same camera, re-sent 10 m on
  assert len(display.cameras) == 2
  assert display.update(0, True, 0, 0) == (0, False)  # 60 needs 50 m
  assert display.update(45, True, 0, 0) == (60, True)
  assert display.update(370, True, 0, 0) == (30, True)


def test_route_reset_drops_cameras_and_keeps_the_zone():
  display = SpeedLimitDisplay()
  zone(display, 60, 0, timestamp=1)
  camera(display, 50, 30, 0, timestamp=1)
  display.route_reset(5)
  camera(display, 50, 30, 0, timestamp=5)  # at the reset receipt: the old route
  assert display.update(0, True, 0, 0) == (60, False)
  camera(display, 40, 30, 0, timestamp=6)
  assert display.update(0, True, 0, 0) == (40, True)


# carstate wiring, through a real parser
DBC = "hyundai_canfd_generated"
ROAD, SEGMENT, PROFILE = "HDA_INFO_4A3", "NEW_MSG_4B9", "NEW_MSG_4BE"
START = 2_000_000_000
ZONE_80 = (17 << 4) | 7
CAMERA_50 = (11 << 4) | 1


def profile(value, offset=0):
  return CANPacker(DBC).make_can_msg(PROFILE, 0, {"PROLONG_VALUE": value, "PROLONG_OFFSET": offset,
                                                   "PROLONG_PROFILE_TYPE": 16})


def road(limit, map_source=0):
  return CANPacker(DBC).make_can_msg(ROAD, 0, {"SPEED_LIMIT": limit, "LinkClass": 0, "MapSource": map_source})


def reset():
  raw = 2 << 22
  return CANPacker(DBC).make_can_msg(SEGMENT, 0, {f"BYTE_{i + 1}": (raw >> (8 * i)) & 0xff for i in range(8)})


class Car:
  def __init__(self):
    self.cp = CANParser(DBC, [(ROAD, math.nan), (SEGMENT, math.nan), (PROFILE, math.nan)], 0)
    self.cs = CarState.__new__(CarState)
    self.cs.hda_info_4a3 = self.cp.vl[ROAD]
    self.cs.speed_limit_display = SpeedLimitDisplay()
    self.cs.totalDistance = 0.0
    self.cs.vehicleNaviCanControl = False

  def step(self, timestamp, frames=(), odometer=None):
    self.cp.update([(timestamp, list(frames))])
    if odometer is not None:
      self.cs.totalDistance = odometer
    ret = structs.CarState.new_message(speedLimit=33)
    h = self.cs.hda_info_4a3
    ret.navSpeedLimit = h["SPEED_LIMIT"] if h["SPEED_LIMIT"] < 255 else 0
    ret.mapSource = int(h["MapSource"])
    self.cs._update_vehicle_navi_freshness(self.cp, ret)
    self.cs._update_speed_limit_display(self.cp, ret)
    assert ret.speedLimit == 33  # never the speed-control limit
    return ret.speedLimitDisplay, ret.speedLimitDisplayCamera


def test_carstate_holds_a_zone_with_the_bump_control_off():
  car = Car()
  assert car.step(START, [road(255), profile(ZONE_80)], odometer=0) == (80, False)
  for i, odometer in enumerate((31, 500, 2000), 1):
    assert car.step(START + i * 500_000_000, [road(255)], odometer=odometer) == (80, False)
  assert car.step(START + 2_000_000_000, [road(60)], odometer=2100) == (60, False)
  assert car.step(START + 2_500_000_000, [road(60, 2)], odometer=2200) == (60, True)
  assert car.step(START + 4_000_000_000, [], odometer=2300) == (0, False)  # 0x4A3 stale


def test_carstate_reads_every_frame_of_a_burst():
  # vl keeps only the last frame; a zone followed by a camera in one update keeps both.
  car = Car()
  assert car.step(START, [road(255), profile(ZONE_80), profile(CAMERA_50, 40)], odometer=0) == (50, True)
  assert car.step(START + 100_000_000, [road(255)], odometer=40) == (80, False)


def test_carstate_route_reset_in_the_same_update_drops_the_old_camera():
  car = Car()
  car.step(START, [road(255), profile(ZONE_80), profile(CAMERA_50, 40)], odometer=0)
  assert car.step(START + 100_000_000, [road(255), reset()], odometer=1) == (80, False)
  assert car.step(START + 200_000_000, [road(255), profile(CAMERA_50, 40)], odometer=2) == (50, True)


def test_carstate_shows_a_rear_camera_at_its_low_bits_limit():
  # A rear-facing flag (value >> 9 == 0x321) sits above the 9 speed/kind bits and is never part of the limit.
  car = Car()
  assert car.step(START, [road(255), profile((0x321 << 9) | CAMERA_50, 40)], odometer=0) == (50, True)
  assert car.step(START + 100_000_000, [road(255), profile((0x321 << 9) | ZONE_80)], odometer=1) == (50, True)
  assert car.step(START + 200_000_000, [road(255)], odometer=40) == (0, False)  # passed; the flagged zone was ignored


def test_carstate_processes_a_frame_once():
  car = Car()
  car.step(START, [road(255), profile(CAMERA_50, 40)], odometer=0)
  car.cs.speed_limit_display.cameras.clear()
  assert car.step(START + 100_000_000, [road(255)], odometer=1) == (0, False)


def code_words(source):
  """Names, attributes and string constants of the code (comments and docstrings aside)."""
  tree = ast.parse(textwrap.dedent(source))
  words = set()
  for node in ast.walk(tree):
    if isinstance(node, ast.Name):
      words.add(node.id)
    elif isinstance(node, ast.Attribute):
      words.add(node.attr)
    elif isinstance(node, ast.Constant) and isinstance(node.value, str):
      words.add(node.value)
  return words


def test_display_never_writes_the_speed_control_limit_or_reads_the_settings():
  source = inspect.getsource(CarState._update_speed_limit_display)
  written = {target.attr for node in ast.walk(ast.parse(textwrap.dedent(source))) if isinstance(node, (ast.Assign, ast.AugAssign))
             for target in (node.targets if isinstance(node, ast.Assign) else [node.target])
             for target in (target.elts if isinstance(target, ast.Tuple) else [target]) if isinstance(target, ast.Attribute)}
  assert written == {"speedLimitDisplay", "speedLimitDisplayCamera"}
  words = code_words(source) | code_words(inspect.getsource(D))
  for name in ("Params", "VehicleNaviCanControl", "vehicleNaviCanControl", "AutoModeOption", "speedLimit", "vehicleNaviEvents"):
    assert name not in words
