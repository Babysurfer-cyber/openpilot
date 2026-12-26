"""NaviTurn: an exit/fork through a route recalculation, and roundabouts (owner decisions 2026-12-26)."""
import pytest

from opendbc.car.hyundai.navi_turn import (
  FORK_HOLD_M, FORK_HOLD_NS, FORK_KIND_EXIT, FORK_LEFT, FORK_RIGHT, MAX_OFFSET_M, PASSED_HOLD_M, ROUNDABOUT,
  ROUNDABOUT_LINK_CLASS, ROUTE_INVALID, ROUTE_MPP, ROUTE_RESET,
)
from opendbc.car.hyundai.tests.test_navi_turn import MAIN3, MOTORWAY, RAMP1, SEC, Rig, fork, junction, other, segment, stub

RESET = segment(route=ROUTE_RESET, path=0)
EXIT = 12.65625  # the angle of a recorded exit
CITY = 5


def exit_ahead(distance=165, angle=EXIT, others=((0.0, MAIN3),)):
  """A published exit `distance` m ahead, then the recalculation begins."""
  rig = junction(Rig().route(), distance, (angle, RAMP1), list(others))
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, distance, 1)
  rig.step([RESET], link=MOTORWAY)
  return rig


# --- exit/fork through a recalculation ---

def test_exit_is_kept_through_a_recalculation_without_a_gap():
  """The recorded case: 2.1 s of recalculation, the same exit 0.15 s after the route is back, published 1 s later."""
  rig = exit_ahead(165)
  seen = [fork(rig)]
  for _ in range(20):
    rig.step(move=2.7, link=MOTORWAY)
    seen.append(fork(rig))
  rig.step([segment()], move=2.7, link=MOTORWAY)
  seen.append(fork(rig))
  rig.step([stub(105, EXIT, lane_fow=RAMP1)], move=2.7, link=MOTORWAY)
  seen.append(fork(rig))
  for i in range(12):
    rig.step([other(100, 0.0, MAIN3)] if i == 3 else (), link=MOTORWAY)
    seen.append(fork(rig))
  assert all(s[:2] == (FORK_RIGHT, FORK_KIND_EXIT) and s[3] == 1 for s in seen)
  distances = [s[2] for s in seen]
  assert max(abs(a - b) for a, b in zip(distances, distances[1:], strict=False)) <= 5  # no jump when it is taken over
  assert rig.turn.fork_hold is None and rig.turn.fork is not None


@pytest.mark.parametrize("distance,held", [(int(FORK_HOLD_M), True), (int(FORK_HOLD_M) + 1, False), (1980, False)])
def test_only_an_exit_within_500_m_is_kept(distance, held):
  assert (fork(exit_ahead(distance))[0] == FORK_RIGHT) == held


def test_kept_exit_ends_after_six_seconds():
  rig = exit_ahead()
  rig.wait(FORK_HOLD_NS / SEC - .1, link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT
  rig.wait(.3, link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_repeated_recalculation_frames_do_not_extend_it():
  rig = exit_ahead()
  for _ in range(62):
    rig.step([RESET], link=MOTORWAY)
  assert fork(rig)[0] == 0


@pytest.mark.parametrize("end", ["mpp", "invalid", "off_route", "reverse", "tbt", "hda", "position", "odometer", "city"])
def test_kept_exit_ends_at_once(end):
  rig = exit_ahead()
  rig.wait(.5, link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT
  if end == "mpp":
    rig.step([segment(route=ROUTE_MPP)], link=MOTORWAY)
  elif end == "invalid":
    rig.step([segment(route=ROUTE_INVALID)], link=MOTORWAY)
  elif end == "off_route":
    rig.step([segment()], link=MOTORWAY)
    rig.step([stub(300, 0.0, on_route=False)], link=MOTORWAY)
  elif end == "reverse":
    rig.step(link=MOTORWAY, reverse=True)
  elif end == "tbt":
    rig.step(link=MOTORWAY, tbt=True)
  elif end == "hda":
    rig.step(link=MOTORWAY, hda=False)
  elif end == "odometer":
    rig.step(link=MOTORWAY, move=-50.0)
  elif end == "city":
    rig.step(link=CITY)
  else:
    rig.position = False
    rig.wait(1.2, link=MOTORWAY)
  assert fork(rig)[0] == 0
  rig.position = True
  rig.wait(1.5, link=MOTORWAY)
  assert fork(rig)[0] == 0  # never restored


@pytest.mark.parametrize("frames", [
  [stub(700, 0.0, lane_fow=MAIN3)],  # the next junction of the new route is behind the exit
  [stub(160, 0.0, lane_fow=MAIN3)],  # the new route passes the exit on the main road
  [stub(160, EXIT, lane_fow=0x32)],  # the same angle on another form of way
])
def test_a_new_route_without_the_exit_ends_it_at_once(frames):
  rig = exit_ahead(165)
  rig.wait(1.0, link=MOTORWAY)
  rig.step([segment()], link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT  # the new route has said nothing yet
  rig.step(frames, link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_a_junction_before_the_exit_does_not_end_it():
  rig = exit_ahead(400)
  rig.step([segment()], link=MOTORWAY)
  rig.step([stub(120, 0.0, lane_fow=MAIN3)], link=MOTORWAY)
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, 400, 1)


def test_the_same_frame_that_is_no_exit_any_more_ends_it_when_judged():
  rig = exit_ahead(165)
  rig.step([segment()], link=MOTORWAY)
  rig.step([stub(165, EXIT, lane_fow=RAMP1)], link=MOTORWAY)  # and no other branch: no side to take
  rig.wait(.8, link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT
  rig.wait(.4, link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_a_fork_of_the_new_route_replaces_the_kept_one():
  rig = exit_ahead(400)
  rig.step([segment()], link=MOTORWAY)
  junction(rig, 200, (-EXIT, RAMP1), [(0.0, MAIN3)])
  assert fork(rig)[0] == FORK_LEFT and rig.turn.fork_hold is None
  rig.step([RESET], link=MOTORWAY)
  assert fork(rig)[:3] == (FORK_LEFT, FORK_KIND_EXIT, 200)  # now this one is kept


def test_a_kept_exit_is_passed_like_a_published_one():
  rig = exit_ahead(40)
  rig.step(move=60.0, link=MOTORWAY)
  assert fork(rig)[2] == -20
  rig.step(move=PASSED_HOLD_M - 20.0, link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_a_passed_exit_is_not_kept():
  rig = junction(Rig().route(), 40, (EXIT, RAMP1), [(0.0, MAIN3)])
  rig.step(move=45.0, link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT
  rig.step([RESET], link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_an_ordinary_path_change_does_not_keep_it():
  rig = junction(Rig().route(), 165, (EXIT, RAMP1), [(0.0, MAIN3)])
  rig.step([segment(path=9)], link=MOTORWAY)
  assert fork(rig)[0] == 0


def test_city_turns_are_not_kept():
  rig = Rig().route()
  rig.step([stub(300, 90.0)])
  assert rig.wait(1.0)[0] == 2
  assert rig.step([RESET]) is None
  assert rig.wait(1.0) is None and rig.turn.output.fork_info == 0


# --- roundabouts: every node of the ring has form of way 9 ---

RING, ROAD = 0x19, 0x24


def ring(rig, *nodes, base=300, link=CITY):
  """nodes: (m from the entry, angle); the last one is the exit."""
  for i, (offset, angle) in enumerate(nodes):
    rig.step([stub(base + offset, angle, lane_fow=ROAD if i == len(nodes) - 1 else RING)], link=link)
  rig.wait(1.0, link=link)
  return rig


def drive(rig, meters, link):
  """Drive on in 2 m steps and collect the published (info, distance)."""
  return [rig.step(move=2.0, link=link) for _ in range(round(meters / 2))]


def test_roundabout_is_announced_as_a_roundabout_then_the_exit_as_a_right_turn():
  rig = ring(Rig().route(), (0, 73.125), (10, -9.84375), (19, 0.0), (36, 45.0))
  assert rig.result == (ROUNDABOUT, pytest.approx(300.0))
  approach = drive(rig, 296, CITY)
  assert {r[0] for r in approach} == {ROUNDABOUT}  # never a right turn before the entry
  assert approach[-1][1] == pytest.approx(4.0)
  inside = drive(rig, 26, ROUNDABOUT_LINK_CLASS)
  assert inside == [None] * len(inside)
  leaving = drive(rig, 40, CITY)
  assert leaving[0] == (2, pytest.approx(12.0)) and {r[0] for r in leaving} == {2}
  assert drive(rig, 14, CITY)[-1] is None  # PASSED_HOLD_M after the exit


def test_only_the_exit_is_sharp():
  """The slowdown target stays the exit, as before; only the guidance is a roundabout until the ring is entered."""
  rig = ring(Rig().route(), (0, 15.46875), (23, -9.84375), (24, 75.9375))
  assert rig.result == (ROUNDABOUT, pytest.approx(324.0))
  assert {r[0] for r in drive(rig, 290, CITY)} == {ROUNDABOUT}
  drive(rig, 14, ROUNDABOUT_LINK_CLASS)
  assert rig.step(move=2.0, link=CITY) == (2, pytest.approx(18.0))


def test_exit_right_after_a_sharp_entry_counts_at_any_right_angle():
  rig = ring(Rig().route(), (0, 73.125), (10, -9.84375), (36, 25.3125))
  drive(rig, 298, CITY)
  drive(rig, 24, ROUNDABOUT_LINK_CLASS)
  assert rig.step(move=2.0, link=CITY) == (2, pytest.approx(12.0))


def test_flat_roundabout_gives_nothing_as_before():
  rig = ring(Rig().route(), (0, 36.5625), (18, -9.84375), (27, 26.71875))
  assert rig.result is None and rig.turn.points == []


def test_entry_and_exit_are_no_compound_junction():
  rig = ring(Rig().route(), (0, 73.125), (30, 75.9375))
  assert rig.result == (ROUNDABOUT, pytest.approx(300.0))
  assert [p["side"] for p in rig.turn.points] == [2, 2]


@pytest.mark.parametrize("ring_node_first", [True, False])
def test_the_last_ring_node_on_the_exit_node(ring_node_first):
  """Recorded: both lie on the same point, and re-sent frames move them by 1-2 m either way."""
  rig = Rig().route()
  frames = [stub(323, -9.84375, lane_fow=RING), stub(323, 75.9375, lane_fow=ROAD)]
  for wobble in (0, 2, 1, 0):
    rig.step([stub(300, 15.46875, lane_fow=RING)])
    rig.step([stub(323 + wobble, -9.84375, lane_fow=RING)])
    rig.step([frames[1 if ring_node_first else 0]])
    rig.step([frames[0 if ring_node_first else 1]])
  assert rig.wait(1.0) == (ROUNDABOUT, pytest.approx(323.0))
  assert len(rig.turn.points) == 1 and len(rig.turn.rings) == 1


def test_without_the_roundabout_link_the_exit_follows_20_m_after_the_entry():
  rig = ring(Rig().route(), (0, 73.125), (15, -9.84375), (50, 49.21875))
  drive(rig, 300, CITY)
  after = drive(rig, 24, CITY)
  assert [r[0] for r in after if 50 - r[1] < 20] and {r[0] for r in after if 50 - r[1] < 20} == {ROUNDABOUT}
  assert {r[0] for r in after if 50 - r[1] >= 20} == {2}


def test_two_roundabouts_in_a_row_are_two():
  rig = ring(Rig().route(), (0, 73.125), (25, 50.625))
  ring(rig, (0, 75.9375), (30, 47.8125), base=420)
  assert [(p["target"] - rig.distance, p["ring_exit"]) for p in rig.turn.points] == [
    (300.0, False), (325.0, True), (420.0, False), (450.0, True)]
  drive(rig, 300, CITY)
  drive(rig, 18, ROUNDABOUT_LINK_CLASS)
  assert rig.step(move=2.0, link=CITY)[0] == 2  # out of the first one
  out = drive(rig, 60, CITY)
  assert out[-1] == (ROUNDABOUT, pytest.approx(40.0))  # the second one is not entered yet


def test_a_turn_before_or_after_a_roundabout_stays_a_turn():
  rig = Rig().route()
  rig.step([stub(150, -90.0, lane_fow=ROAD)])
  ring(rig, (0, 73.125), (25, 50.625))
  rig.step([stub(450, 90.0, lane_fow=ROAD)])
  assert rig.wait(1.0) == (1, pytest.approx(150.0))
  assert [(p["side"], p["ring"] is not None) for p in rig.turn.points] == [(1, False), (2, True), (2, True), (2, False)]


def test_route_change_forgets_the_roundabout():
  rig = ring(Rig().route(), (0, 73.125), (25, 50.625))
  rig.step([RESET])
  assert rig.result is None and rig.turn.rings == [] and rig.turn.points == []
  rig.step([segment()])
  rig.step([stub(300, 90.0, lane_fow=ROAD)])
  assert rig.wait(1.0) == (2, pytest.approx(300.0))


def test_no_guidance_inside_the_ring_or_on_a_motorway():
  rig = ring(Rig().route(), (0, 73.125), (25, 50.625), base=int(MAX_OFFSET_M) - 30)
  assert rig.result[0] == ROUNDABOUT
  assert rig.step(link=ROUNDABOUT_LINK_CLASS) is None
  assert rig.step(link=MOTORWAY) is None
