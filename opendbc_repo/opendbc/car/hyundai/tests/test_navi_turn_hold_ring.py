"""NaviTurn: an exit/fork through a route recalculation, and roundabouts (owner decisions 2026-12-26 and 2026-12-27)."""
import pytest

from opendbc.car.hyundai.navi_turn import (
  FORK_HOLD_M, FORK_HOLD_NS, FORK_KIND_EXIT, FORK_LEFT, FORK_RIGHT, MAX_OFFSET_M, PASSED_HOLD_M,
  RING_ENTERED_M, RING_EXIT_SIGNAL_END_M, RING_EXIT_SIGNAL_M, ROUNDABOUT, ROUNDABOUT_LINK_CLASS, ROUTE_INVALID, ROUTE_MPP, ROUTE_RESET,
)
from opendbc.car import structs
from opendbc.car.hyundai.tests.test_navi_turn import (
  MAIN3, MOTORWAY, RAMP1, SEC, Rig, car_state_with, fork, junction, other, segment, stub,
)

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


@pytest.mark.parametrize("nodes", [
  ((0, 37.96875), (12, -22.5), (25, -12.65625), (38, 43.59375)),  # recorded: no icon and no slowdown before 2026-12-27
  ((0, 36.5625), (18, -9.84375), (27, 26.71875)),
  ((0, 15.46875), (24, 19.6875)),
  ((0, 0.0), (15, -11.25), (30, 2.8125)),
  ((0, -26.71875), (12, -21.09375), (30, -14.0625)),
])
def test_flat_roundabout_is_announced_before_its_entry_only(nodes):
  rig = ring(Rig().route(), *nodes)
  assert rig.result == (ROUNDABOUT, pytest.approx(300.0))
  approach = drive(rig, 298, CITY)
  assert {r[0] for r in approach} == {ROUNDABOUT} and approach[-1][1] == pytest.approx(2.0)
  assert set(drive(rig, 30, ROUNDABOUT_LINK_CLASS)) == {None}
  assert set(drive(rig, 80, CITY)) == {None}  # its exit is no right turn


def test_flat_roundabout_without_its_link_ends_at_the_entry():
  rig = ring(Rig().route(), (0, 36.5625), (18, -9.84375), (27, 26.71875))
  drive(rig, 304, CITY)
  assert rig.result is None
  rig.step([stub(23, 26.71875, lane_fow=ROAD)])  # its exit, sent again
  assert rig.wait(1.0) is None
  assert set(drive(rig, 80, CITY)) == {None}


def test_the_turn_after_a_flat_roundabout_follows_it():
  """Recorded: this turn was shown all the way to the roundabout."""
  rig = Rig().route()
  ring(rig, (0, 37.96875), (12, -22.5), (38, 43.59375))
  rig.step([stub(740, -90.0, lane_fow=ROAD)])
  assert rig.wait(1.0) == (ROUNDABOUT, pytest.approx(300.0))
  drive(rig, 298, CITY)
  drive(rig, 34, ROUNDABOUT_LINK_CLASS)
  assert rig.step(move=2.0, link=CITY) == (1, pytest.approx(406.0))


@pytest.mark.parametrize("before", [True, False])
@pytest.mark.parametrize("angle", [-120.9375, 120.9375])
def test_a_flat_roundabout_never_spoils_a_turn_beside_it(before, angle):
  """Not a compound junction: the turn stays a turn, in whatever order the frames come."""
  nodes = ((0, 36.5625 if angle > 0 else -36.5625), (18, -9.84375), (27, 26.71875))
  rig = Rig().route()
  if before:
    rig.step([stub(260, angle, lane_fow=ROAD)])
  ring(rig, *nodes)
  if not before:
    rig.step([stub(350, angle, lane_fow=ROAD)])
  side = 1 if angle < 0 else 2
  assert rig.wait(1.0) == ((side, pytest.approx(260.0)) if before else (ROUNDABOUT, pytest.approx(300.0)))
  assert [p["side"] for p in rig.turn.points] == ([side, ROUNDABOUT] if before else [ROUNDABOUT, side])


def test_a_sharp_node_takes_over_from_the_flat_entry_without_a_gap():
  rig = Rig().route()
  rig.step([stub(300, 15.46875, lane_fow=RING)])
  assert rig.wait(1.0) == (ROUNDABOUT, pytest.approx(300.0))
  assert rig.step([stub(323, -9.84375, lane_fow=RING)]) == (ROUNDABOUT, pytest.approx(300.0))
  assert rig.step([stub(324, 75.9375, lane_fow=ROAD)]) == (ROUNDABOUT, pytest.approx(324.0))
  assert rig.step([stub(300, 15.46875, lane_fow=RING)]) == (ROUNDABOUT, pytest.approx(324.0))  # sent again
  assert [(p["flat"], p["ring_exit"]) for p in rig.turn.points] == [(False, True)]


def test_a_recalculation_inside_a_roundabout_does_not_announce_the_rest_of_it():
  rig = ring(Rig().route(), (0, 36.5625), (18, -9.84375), (40, 26.71875))
  drive(rig, 310, CITY)
  rig.step([RESET], link=ROUNDABOUT_LINK_CLASS)
  rig.step([segment()], link=ROUNDABOUT_LINK_CLASS)
  rig.step([stub(20, -9.84375, lane_fow=RING)], link=ROUNDABOUT_LINK_CLASS)
  rig.step([stub(22, 26.71875, lane_fow=ROAD)], link=ROUNDABOUT_LINK_CLASS)
  assert rig.wait(1.2, link=ROUNDABOUT_LINK_CLASS) is None
  assert set(drive(rig, 60, CITY)) == {None}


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


# --- right turn signal before every roundabout exit (lamp only) ---

FLAT = ((0, 36.5625), (18, -9.84375), (27, 0.0), (40, 26.71875))
SHARP = ((0, 73.125), (18, -9.84375), (27, 0.0), (40, 45.0))


def signals(rig, meters, link):
  """[(m from the entry node of a ring 300 m ahead of the start, signal, turn info)] while driving on."""
  out = []
  for _ in range(meters):
    turn = rig.step(move=1.0, link=link)
    out.append((round(rig.distance - rig.start) - 300, rig.turn.output.ring_exit, turn and turn[0]))
  return out


def through(nodes, link_inside=ROUNDABOUT_LINK_CLASS):
  rig = Rig().route()
  rig.start = rig.distance
  ring(rig, *nodes)
  return rig, signals(rig, 298, CITY) + signals(rig, nodes[-1][0], link_inside) + signals(rig, 60, CITY)


@pytest.mark.parametrize("nodes", [FLAT, SHARP])
def test_right_signal_from_25_m_before_the_exit_to_10_m_after_it(nodes):
  _, trace = through(nodes)
  on = [m for m, signal, _ in trace if signal]
  assert on == list(range(40 - int(RING_EXIT_SIGNAL_M), 40 + int(RING_EXIT_SIGNAL_END_M) + 1))


def test_the_signal_gives_a_flat_roundabout_no_turn():
  _, trace = through(FLAT)
  assert {turn for m, _, turn in trace if m < -1} == {ROUNDABOUT}
  assert {turn for m, _, turn in trace if m >= 0} == {None}


def test_the_guidance_of_a_sharp_roundabout_is_unchanged_by_the_signal():
  _, trace = through(SHARP)
  assert {turn for m, _, turn in trace if m < -1} == {ROUNDABOUT}
  assert {turn for m, _, turn in trace if 0 <= m < 38} == {None}  # inside the ring: signal, but no turn yet
  assert next(m for m, _, turn in trace if turn == 2) == 39


def test_a_small_roundabout_never_signals_before_its_entry():
  _, trace = through(((0, 36.5625), (10, -9.84375), (18, 26.71875)))
  on = [m for m, signal, _ in trace if signal]
  assert on == list(range(18 + int(RING_EXIT_SIGNAL_END_M) + 1))


def test_without_the_roundabout_link_the_signal_waits_until_the_ring_is_surely_entered():
  _, trace = through(((0, 36.5625), (10, -9.84375), (30, 26.71875)), link_inside=CITY)
  assert next(m for m, signal, _ in trace if signal) == int(RING_ENTERED_M)


def test_no_signal_without_a_known_exit_or_away_from_a_roundabout():
  rig = Rig().route()
  rig.start = rig.distance
  rig.step([stub(300, 36.5625, lane_fow=RING)])
  rig.step([stub(320, -9.84375, lane_fow=RING)])
  rig.wait(1.0)
  assert not any(s for _, s, _ in signals(rig, 298, CITY) + signals(rig, 60, ROUNDABOUT_LINK_CLASS))
  rig = Rig().route()
  rig.start = rig.distance
  rig.step([stub(300, 73.125, lane_fow=ROAD)])
  rig.wait(1.0)
  assert not any(s for _, s, _ in signals(rig, 360, CITY))


def test_two_roundabouts_in_a_row_signal_once_each():
  rig = Rig().route()
  rig.start = rig.distance
  ring(rig, *FLAT)
  ring(rig, *FLAT, base=400)
  trace = signals(rig, 298, CITY) + signals(rig, 40, ROUNDABOUT_LINK_CLASS) + signals(rig, 60, CITY)
  trace += signals(rig, 40, ROUNDABOUT_LINK_CLASS) + signals(rig, 40, CITY)
  assert [m for m, signal, _ in trace if signal] == [*range(15, 51), *range(115, 151)]


@pytest.mark.parametrize("end", ["reset", "mpp", "invalid", "off_route", "reverse", "tbt", "position", "motorway"])
def test_the_signal_ends_with_the_route(end):
  rig = Rig().route()
  rig.start = rig.distance
  ring(rig, *FLAT)
  signals(rig, 298, CITY)
  assert signals(rig, 22, ROUNDABOUT_LINK_CLASS)[-1][1]
  link = ROUNDABOUT_LINK_CLASS
  if end == "reset":
    rig.step([RESET], link=link)
  elif end == "mpp":
    rig.step([segment(route=ROUTE_MPP)], link=link)
  elif end == "invalid":
    rig.step([segment(route=ROUTE_INVALID)], link=link)
  elif end == "off_route":
    rig.step([stub(300, 0.0, on_route=False)], link=link)
  elif end == "reverse":
    rig.step(link=link, reverse=True)
  elif end == "tbt":
    rig.step(link=link, tbt=True)
  elif end == "position":
    rig.position = False
    rig.wait(3.0, link=link)
  else:
    rig.step(link=MOTORWAY)
  assert not rig.turn.output.ring_exit


def test_a_ring_seen_only_inside_waits_the_publish_delay():
  rig = Rig().route()
  rig.step([stub(2, 36.5625, lane_fow=RING)], link=ROUNDABOUT_LINK_CLASS)
  rig.step([stub(20, 26.71875, lane_fow=ROAD)], link=ROUNDABOUT_LINK_CLASS)
  rig.step(move=3.0, link=ROUNDABOUT_LINK_CLASS)
  assert not rig.turn.output.ring_exit
  rig.wait(1.0, link=ROUNDABOUT_LINK_CLASS)
  assert rig.turn.output.ring_exit


def test_car_state_copies_the_signal_only():
  rig = Rig().route()
  rig.start = rig.distance
  ring(rig, *FLAT)
  signals(rig, 298, CITY)
  signals(rig, 25, ROUNDABOUT_LINK_CLASS)
  cs = car_state_with(rig)
  for link, on in ((ROUNDABOUT_LINK_CLASS, True), (MOTORWAY, False)):
    ret = structs.CarState.new_message(navDataValid=True, navLinkClass=link, gearShifter=structs.CarState.GearShifter.drive)
    cs._update_vehicle_navi_turn(rig.parser, ret)
    assert ret.vehicleNaviRoundaboutExit is on
    assert (ret.vehicleNaviTurnInfo, ret.vehicleNaviForkInfo) == (0, 0)
