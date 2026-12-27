"""NaviTurn.output.exits: the exits and deceleration lanes ahead on a motorway (carState.vehicleNaviExitPoints)."""
import pytest

from opendbc.car import structs
from opendbc.car.hyundai.navi_turn import (
  DECELERATION_LANE, EXIT_AHEAD_M, EXIT_BRANCH, EXIT_LANE, EXIT_LANE_UNIT_M, EXIT_LEFT, EXIT_RIGHT, FORK_RIGHT,
  PASSED_HOLD_M, ROUTE_MPP, ROUTE_RESET, exit_sides,
)
from opendbc.car.hyundai.tests.test_navi_turn import (
  MAIN2, MAIN3, MOTORWAY, PACKER, RAMP1, Rig, car_state_with, fork, junction, other, segment, stub,
)

RESET = segment(route=ROUTE_RESET, path=0)
CITY = 5
EXIT = 12.65625  # the angle of a recorded exit


def lane(offset, length_m, path=8, kind=DECELERATION_LANE):
  return PACKER.make_can_msg("NEW_MSG_4BA", 0, {
    "PROSHORT_OFFSET": offset, "PROSHORT_PATH_INDEX": path, "PROSHORT_PROFILE_TYPE": 16, "PROSHORT_VALUE_0": kind,
    "PROSHORT_DISTANCE": length_m / EXIT_LANE_UNIT_M, "PROSHORT_VALUE_1": 2,
  })


def exits(rig):
  return [(source, side, round(distance), round(length)) for source, side, distance, length in rig.turn.output.exits]


def two_exits(first=300, second=540, lanes=((170, 150), (400, 160))):
  """The route passes a right exit and takes the next one."""
  rig = Rig().route()
  rig.step([stub(first, 0.0, lane_fow=MAIN3), stub(second, EXIT, lane_fow=RAMP1)], link=MOTORWAY)
  for x in lanes:  # one frame per receipt, as recorded
    rig.step([lane(*x)], link=MOTORWAY)
  rig.wait(0.3, link=MOTORWAY)
  rig.step([other(first, EXIT, RAMP1), other(second, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(1.0, link=MOTORWAY)
  return rig


TWO_EXITS = [(EXIT_LANE, 0, 170, 150), (EXIT_BRANCH, EXIT_RIGHT, 300, 0), (EXIT_LANE, 0, 400, 160),
             (EXIT_BRANCH, EXIT_LEFT, 540, 0), (EXIT_BRANCH, EXIT_RIGHT, 540, 0)]


def test_a_passed_exit_and_the_own_exit_are_listed_with_their_lanes():
  rig = two_exits()
  assert exits(rig) == TWO_EXITS
  assert fork(rig) == (FORK_RIGHT, 1, 540, 1)  # the published exit itself is unchanged


@pytest.mark.parametrize("route,others,sides", [
  ((0.0, 3, 2), [(EXIT, 1, 5)], (EXIT_RIGHT,)),  # passes a right exit
  ((0.0, 3, 2), [(-EXIT, 1, 5)], (EXIT_LEFT,)),
  ((0.0, 3, 2), [(-EXIT, 1, 5), (EXIT, 1, 5)], (EXIT_LEFT, EXIT_RIGHT)),
  ((EXIT, 1, 5), [(0.0, 3, 2)], (EXIT_LEFT, EXIT_RIGHT)),  # takes a right exit, the main road stays on the left
  ((0.0, 3, 2), [(2.8125, 1, 5)], ()),  # too close to tell
  ((0.0, 3, 2), [], ()),
  (None, [(EXIT, 1, 5)], ()),
])
def test_sides(route, others, sides):
  assert exit_sides(route, others) == sides


def test_distances_follow_the_odometer_and_passed_points_leave_the_list():
  rig = two_exits()
  rig.step(move=310.0, link=MOTORWAY)
  assert exits(rig)[:2] == [(EXIT_LANE, 0, -140, 150), (EXIT_BRANCH, EXIT_RIGHT, -10, 0)]
  rig.step(move=PASSED_HOLD_M - 11, link=MOTORWAY)
  assert (EXIT_BRANCH, EXIT_RIGHT, -34, 0) in exits(rig)
  rig.step(move=2.0, link=MOTORWAY)
  assert exits(rig)[-3:] == [(EXIT_LANE, 0, 64, 160), (EXIT_BRANCH, EXIT_LEFT, 204, 0), (EXIT_BRANCH, EXIT_RIGHT, 204, 0)]
  rig.step(move=30.0, link=MOTORWAY)
  assert [e[0] for e in exits(rig)] == [EXIT_LANE, EXIT_BRANCH, EXIT_BRANCH]


def test_only_what_an_atc_lane_change_can_need_is_listed():
  rig = junction(Rig().route(), int(EXIT_AHEAD_M) + 10, (0.0, MAIN3), [(EXIT, RAMP1)])
  assert exits(rig) == []
  rig.step(move=10.0, link=MOTORWAY)
  assert exits(rig) == [(EXIT_BRANCH, EXIT_RIGHT, EXIT_AHEAD_M, 0)]


@pytest.mark.parametrize("frame", [lane(170, 150, path=9), lane(170, 150, kind=2), lane(0x1FFF, 150)])
def test_other_paths_acceleration_lanes_and_invalid_offsets_are_not_listed(frame):
  rig = junction(Rig().route(), 300, (0.0, MAIN3), [(EXIT, RAMP1)])
  rig.step([frame], link=MOTORWAY)
  assert exits(rig) == [(EXIT_BRANCH, EXIT_RIGHT, 300, 0)]


def test_a_lane_without_a_junction_is_not_listed_and_a_repeated_one_counts_once():
  rig = Rig().route()
  rig.step([lane(170, 150)], link=MOTORWAY)
  rig.wait(1.5, link=MOTORWAY)
  assert exits(rig) == []
  junction(rig, 300, (0.0, MAIN3), [(EXIT, RAMP1)])
  rig.step([lane(172, 160)], link=MOTORWAY)
  assert exits(rig) == [(EXIT_LANE, 0, 170, 160), (EXIT_BRANCH, EXIT_RIGHT, 300, 0)]


def test_the_length_field_counts_2_m_steps():
  rig = junction(Rig().route(), 300, (0.0, MAIN3), [(EXIT, RAMP1)])
  rig.step([PACKER.make_can_msg("NEW_MSG_4BA", 0, {
    "PROSHORT_OFFSET": 170, "PROSHORT_PATH_INDEX": 8, "PROSHORT_PROFILE_TYPE": 16, "PROSHORT_VALUE_0": 1, "PROSHORT_DISTANCE": 76,
  })], link=MOTORWAY)
  assert exits(rig)[0] == (EXIT_LANE, 0, 170, 152)  # 22 m past the branch at 300 m


def test_a_junction_appears_after_the_publish_delay():
  rig = Rig().route()
  rig.step([stub(300, 0.0, lane_fow=MAIN3)], link=MOTORWAY)
  rig.step([other(300, EXIT, RAMP1)], link=MOTORWAY)
  rig.wait(0.8, link=MOTORWAY)
  assert exits(rig) == []
  rig.wait(0.2, link=MOTORWAY)
  assert exits(rig) == [(EXIT_BRANCH, EXIT_RIGHT, 300, 0)]


def test_two_route_directions_at_one_junction_say_nothing():
  rig = Rig().route()
  rig.step([stub(300, EXIT, lane_fow=RAMP1)], link=MOTORWAY)
  rig.step([stub(300, -EXIT, lane_fow=RAMP1), other(300, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(1.5, link=MOTORWAY)
  assert exits(rig) == []


# --- through a recalculation, like the exit itself ---

def test_the_list_is_kept_through_a_recalculation_until_the_new_route_has_its_own():
  rig = two_exits()
  rig.step([RESET], link=MOTORWAY)
  assert exits(rig) == TWO_EXITS
  rig.wait(1.0, move=2.0, link=MOTORWAY)
  assert [e[2] for e in exits(rig)] == [150, 280, 380, 520, 520]
  rig.step([segment()], link=MOTORWAY)
  assert len(exits(rig)) == 5
  rig.step([stub(280, 0.0, lane_fow=MAIN2)], link=MOTORWAY)
  rig.step([other(280, EXIT, RAMP1)], link=MOTORWAY)
  rig.wait(1.0, link=MOTORWAY)
  assert exits(rig) == [(EXIT_BRANCH, EXIT_RIGHT, 280, 0)]
  assert rig.turn.exit_hold is None


def test_passed_points_leave_the_kept_list():
  rig = two_exits()
  rig.step([RESET], link=MOTORWAY)
  rig.step(move=300 + PASSED_HOLD_M + 1, link=MOTORWAY)
  assert [e[:2] for e in exits(rig)] == [(EXIT_LANE, 0), (EXIT_LANE, 0), (EXIT_BRANCH, EXIT_LEFT), (EXIT_BRANCH, EXIT_RIGHT)]
  rig.step(move=30.0, link=MOTORWAY)
  assert len(exits(rig)) == 3


@pytest.mark.parametrize("frames", [(), [RESET]])
def test_the_kept_list_ends_after_six_seconds(frames):
  rig = two_exits()
  rig.step([RESET], link=MOTORWAY)
  for _ in range(58):
    rig.step(frames, link=MOTORWAY)
  assert exits(rig) == TWO_EXITS
  for _ in range(4):
    rig.step(frames, link=MOTORWAY)
  assert exits(rig) == []


@pytest.mark.parametrize("held", [False, True])
@pytest.mark.parametrize("end", ["mpp", "reverse", "tbt", "hda", "position", "odometer", "city"])
def test_the_list_ends_at_once(end, held):
  rig = two_exits()
  if held:
    rig.step([RESET], link=MOTORWAY)
  assert exits(rig)
  if end == "mpp":
    rig.step([segment(route=ROUTE_MPP)], link=MOTORWAY)
  elif end == "position":
    rig.position = False
    rig.wait(3.0, link=MOTORWAY)
  elif end == "odometer":
    rig.step(move=-500.0, link=MOTORWAY)
  elif end == "city":
    rig.step(link=CITY)
  else:
    rig.step(link=MOTORWAY, **{"reverse": {"reverse": True}, "tbt": {"tbt": True}, "hda": {"hda": False}}[end])
  assert exits(rig) == []


# --- carState ---

def test_car_state_publishes_the_list_only_with_valid_hda():
  rig = two_exits()
  cs = car_state_with(rig)
  ret = structs.CarState.new_message(navDataValid=True, navLinkClass=MOTORWAY, gearShifter=structs.CarState.GearShifter.drive)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert [(p.source, p.side, round(p.distance), round(p.length)) for p in ret.vehicleNaviExitPoints] == TWO_EXITS
  ret = structs.CarState.new_message(navDataValid=False, navLinkClass=MOTORWAY)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert len(ret.vehicleNaviExitPoints) == 0
