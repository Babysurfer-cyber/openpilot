"""EV6 stock-navigation traffic ahead (0x4BA type 16 kind 3): decoding, dead reckoning, resets and isolation."""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.navi_traffic import (FRAME_TIMEOUT_NS, HORIZON_M, LEVEL_FREE, LEVEL_JAM, LEVEL_SLOW,
                                              LEVEL_UNKNOWN, UNKNOWN_END_M, NaviTraffic, decode_traffic)
from opendbc.car.hyundai.navi_turn import ROUTE_MPP, ROUTE_RESET, ROUTE_SELECTED

DBC = "hyundai_canfd_generated"
NAVI = ("NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BA", "NEW_MSG_4BF")
SEC = 1_000_000_000
PACKER = CANPacker(DBC)


def segment(route=ROUTE_SELECTED, path=8, offset=2000):
  return (0x4B9, (offset | path << 13 | route << 22).to_bytes(8, "little"), 0)


def traffic(offset=1000, end=1500, now=LEVEL_FREE, ahead=LEVEL_JAM, *, same=False, path=8, kind=3, profile=16, code=0):
  return PACKER.make_can_msg("NEW_MSG_4BA", 0, {
    "PROSHORT_OFFSET": offset, "PROSHORT_PATH_INDEX": path, "PROSHORT_DISTANCE": end // 5, "PROSHORT_VALUE_0": kind,
    "PROSHORT_VALUE_1": int(same) | now << 1 | ahead << 3 | code << 5, "PROSHORT_PROFILE_TYPE": profile,
  })


def same_level(level):
  return traffic(4000, 0, level, level, same=True)


def position(offset=8):
  return PACKER.make_can_msg("NEW_MSG_4B4", 0, {"POS_OFFSET": offset, "POS_RANGE_AVG_SPEED": 0, "MAP_LANE_COUNT": 2})


class Rig:
  def __init__(self):
    self.parser = CANParser(DBC, [(name, math.nan) for name in NAVI], 0)
    for name in NAVI:
      self.parser.message_states[self.parser.dbc.name_to_msg[name].address].enforce_size = True
    self.traffic = NaviTraffic()
    self.t = 10 * SEC
    self.distance = 100.0

  def step(self, *frames, dt=0.1, move=0.0, hda=True, live=True, batches=None):
    self.t += int(dt * SEC)
    self.distance += move
    self.parser.update(batches or [(self.t, [*frames, *([position()] if live else [])])])
    self.parser._last_update_nanos = self.t
    return self.traffic.update(self.parser, self.distance, hda_fresh=hda)

  @property
  def shown(self):
    out = self.traffic.output
    return (out.level, round(out.level_end), out.next_level, round(out.next_end))


def armed(*frame):
  rig = Rig()
  rig.step(segment())
  rig.step(*(frame or (traffic(),)))
  return rig


# Frames of recorded EV6 drives: DISTANCE is the end of the next section, so it is never smaller than OFFSET.
@pytest.mark.parametrize("offset,distance,value,sections", [
  (540, 131, 18, [(0, 540, LEVEL_FREE), (540, 655, LEVEL_SLOW)]),
  (305, 76, 26, [(0, 305, LEVEL_FREE), (305, 380, LEVEL_JAM)]),
  (75, 800, 14, [(0, 75, LEVEL_JAM), (75, 4000, LEVEL_FREE)]),
  (4000, 0, 11, [(0, 4000, LEVEL_FREE)]),
  (436, 0, 22, [(0, 436, LEVEL_JAM), (436, 436 + UNKNOWN_END_M, LEVEL_SLOW)]),  # no end given
  (3988, 0, 18, [(0, 3988, LEVEL_FREE), (3988, 4000, LEVEL_SLOW)]),
])
def test_decode_recorded_frames(offset, distance, value, sections):
  assert decode_traffic(offset, distance, value) == sections


@pytest.mark.parametrize("offset,distance", [(4001, 0), (8191, 1023), (1000, 100), (1000, 801)])
def test_decode_rejects_impossible_distances(offset, distance):
  assert decode_traffic(offset, distance, 26) is None


def test_sections_follow_the_odometer_and_unknown_road_stays_unknown():
  rig = armed(traffic(1000, 1500, LEVEL_FREE, LEVEL_JAM))
  assert rig.traffic.output.valid and rig.shown == (LEVEL_FREE, 1000, LEVEL_JAM, 1500)
  rig.step(move=400.0)
  assert rig.shown == (LEVEL_FREE, 600, LEVEL_JAM, 1100)
  rig.step(move=700.0)  # in the jam now
  assert rig.shown == (LEVEL_JAM, 400, LEVEL_UNKNOWN, 0)
  rig.step(move=401.0)  # past everything the last frame described
  assert rig.traffic.output.valid and rig.shown == (LEVEL_UNKNOWN, 0, LEVEL_UNKNOWN, 0)


def test_same_level_covers_only_the_received_horizon():
  rig = armed(same_level(LEVEL_FREE))
  assert rig.shown == (LEVEL_FREE, HORIZON_M, LEVEL_UNKNOWN, 0)
  rig.step(move=3000.0)
  assert rig.shown == (LEVEL_FREE, 1000, LEVEL_UNKNOWN, 0)


def test_a_new_frame_replaces_the_old_one_and_cyclic_copies_do_not_move_it():
  rig = armed(traffic(1000, 1500))
  rig.step(traffic(800, 900, LEVEL_SLOW, LEVEL_JAM))
  assert rig.shown == (LEVEL_SLOW, 800, LEVEL_JAM, 900)
  rig.step(traffic(800, 900, LEVEL_SLOW, LEVEL_JAM), move=1.0)
  assert rig.shown == (LEVEL_SLOW, 800, LEVEL_JAM, 900)


def test_traffic_works_without_a_destination_and_before_the_first_segment():
  rig = Rig()
  rig.step(traffic())
  assert rig.shown == (LEVEL_FREE, 1000, LEVEL_JAM, 1500)
  rig = Rig()
  rig.step(segment(route=ROUTE_MPP))
  rig.step(traffic())
  assert rig.shown == (LEVEL_FREE, 1000, LEVEL_JAM, 1500)


@pytest.mark.parametrize("frame", [segment(ROUTE_RESET, 0), segment(ROUTE_MPP), segment(path=9), segment(offset=8191)])
def test_horizon_change_voids_the_old_traffic_and_keeps_the_bar(frame):
  rig = armed()
  rig.step(frame)
  assert rig.traffic.output.valid and rig.shown == (LEVEL_UNKNOWN, 0, LEVEL_UNKNOWN, 0)


def test_traffic_after_a_reset_needs_a_new_horizon():
  rig = armed()
  rig.step(segment(ROUTE_RESET, 0))
  rig.step(traffic())
  assert rig.shown[0] == LEVEL_UNKNOWN
  rig.step(segment())
  rig.step(traffic(700, 900))
  assert rig.shown == (LEVEL_FREE, 700, LEVEL_JAM, 900)


def test_repeated_segment_and_padding_keep_the_traffic():
  rig = armed()
  for frame in (segment(offset=1500), (0x4B9, b"\xff" * 8, 0), (0x4BA, b"\xff" * 8, 0)):
    rig.step(frame)
  assert rig.shown == (LEVEL_FREE, 1000, LEVEL_JAM, 1500)


def test_reset_inside_one_update_drops_only_older_traffic():
  rig = armed(same_level(LEVEL_FREE))
  t = rig.t
  rig.step(batches=[(t + 10_000_000, [traffic(900, 950)]), (t + 20_000_000, [segment(ROUTE_RESET, 0)]),
                    (t + 30_000_000, [segment(), position()])], dt=0.1)
  assert rig.shown[0] == LEVEL_UNKNOWN
  t = rig.t
  rig.step(batches=[(t + 10_000_000, [segment(ROUTE_RESET, 0)]), (t + 20_000_000, [segment()]),
                    (t + 30_000_000, [traffic(900, 950), position()])], dt=0.1)
  assert rig.shown == (LEVEL_FREE, 900, LEVEL_JAM, 950)


@pytest.mark.parametrize("frame", [traffic(kind=10), traffic(profile=1), traffic(path=9), traffic(path=0)])
def test_other_announcements_and_paths_are_not_traffic(frame):
  rig = armed(frame)
  assert not rig.traffic.output.valid and rig.shown == (LEVEL_UNKNOWN, 0, LEVEL_UNKNOWN, 0)


def test_upper_value_bits_are_not_part_of_the_levels():
  assert armed(traffic(code=21)).shown == (LEVEL_FREE, 1000, LEVEL_JAM, 1500)


@pytest.mark.parametrize("gate", [{"hda": False}, {"live": False, "dt": 1.5}])
def test_lost_stock_navigation_hides_and_forgets_the_traffic(gate):
  rig = armed()
  rig.step(**gate)
  assert not rig.traffic.output.valid and rig.shown[0] == LEVEL_UNKNOWN
  rig.step()
  assert rig.traffic.output.valid and rig.shown[0] == LEVEL_UNKNOWN  # back, but without the old levels


def test_a_frame_expires_and_an_odometer_restart_forgets_it():
  rig = armed()
  rig.step(dt=FRAME_TIMEOUT_NS / SEC + 1)
  assert rig.shown[0] == LEVEL_UNKNOWN
  rig = armed()
  rig.step(move=-50.0)
  assert rig.shown[0] == LEVEL_UNKNOWN
  rig.step(move=float("nan"))
  assert not rig.traffic.output.valid


def test_car_state_publishes_only_the_traffic_fields():
  rig = armed()
  cs = CarState.__new__(CarState)
  cs.navi_traffic, cs.totalDistance = rig.traffic, rig.distance
  ret = structs.CarState.new_message(navDataValid=True, speedLimit=50, vehicleNaviTurnDistance=80)
  before = ret.to_dict()
  cs._update_vehicle_navi_traffic(rig.parser, ret)
  assert ret.vehicleNaviTrafficValid
  assert (ret.vehicleNaviTrafficLevel, ret.vehicleNaviTrafficLevelEnd) == (LEVEL_FREE, pytest.approx(1000.0))
  assert (ret.vehicleNaviTrafficNextLevel, ret.vehicleNaviTrafficNextEnd) == (LEVEL_JAM, pytest.approx(1500.0))
  after = ret.to_dict()
  assert {k: v for k, v in after.items() if not k.startswith("vehicleNaviTraffic")} == \
         {k: v for k, v in before.items() if not k.startswith("vehicleNaviTraffic")}
