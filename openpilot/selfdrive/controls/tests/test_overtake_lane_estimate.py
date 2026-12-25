"""Auto overtake with the lane estimate shared with ATC (lane_sides.LaneSides), and lane 1's yellow-read right line."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AutoOvertake, OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import BusLane, LaneConfidence
from openpilot.selfdrive.controls.lib.desire_lib.lane_sides import LEFT, RIGHT
from openpilot.selfdrive.controls.tests.test_auto_overtake import (BLUE_DASHED, WHITE_DASHED, WHITE_SOLID, YELLOW_DASHED, YELLOW_SOLID,
                                                                   LCS, Rig, frames)
from openpilot.selfdrive.controls.tests.test_overtake_general_lane import LINES, P1, P2, P3, Feed, map_count, never_arms, place

# Lane 2 of 3 with a 3.4 m wide left shoulder: as wide as a lane, so nothing tells lane 2 from lane 3.
WIDE_SHOULDER = (LINES, (-8.65, 6.0))


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


# ───────────────────────── where an overtake may start ─────────────────────────

def dips(model, seconds):
  """The model's far-left line probability dips for one frame every 2 s (drive logs: 0.10-0.43 for 0.05-0.45 s)."""
  for i in range(frames(seconds)):
    model.laneLineProbs = [.2 if i % 40 == 39 else .95, .95, .95, .95]
    yield


def test_short_line_dips_do_not_keep_an_overtake_from_starting(rig):
  for _ in dips(rig.model, 12.0):
    if rig.step() == S.SIGNAL_LEFT:
      break
  assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.session.start_physical == 2
  assert rig.ovt.lanes.confidence == LaneConfidence.HIGH


def test_without_the_estimate_every_dip_restarts_the_confirmation():
  feed = Feed()
  for _ in dips(feed.md, 12.0):
    assert feed.tick().confidence != LaneConfidence.HIGH


def test_a_shoulder_as_wide_as_a_lane_stays_unknown(rig):
  place(rig, WIDE_SHOULDER)
  map_count(rig, 3)
  never_arms(rig)
  assert rig.ovt.lanes.physical_lane == 0


@pytest.mark.parametrize("count", [0, 4])
def test_lane_3_never_starts_mode_1(rig, count):
  place(rig, P3)
  map_count(rig, count)
  never_arms(rig)


def test_a_solid_left_line_still_stops_the_start(rig):
  place(rig, P2, left=WHITE_SOLID)
  for _ in range(frames(12.0)):
    assert rig.step() in (S.IDLE, S.ARMED)
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off


@pytest.mark.parametrize("direction,side", [(BLINKER_LEFT, LEFT), (BLINKER_RIGHT, RIGHT)])
@pytest.mark.parametrize("camera,estimate,exists", [
  (True, True, True), (True, None, True), (True, False, False),
  (False, True, False), (False, None, False), (False, False, False)])
def test_the_estimate_never_stands_in_for_the_camera(direction, side, camera, estimate, exists):
  # It lags about 2 s where a lane ends: a lane the camera does not show at all stays out.
  policy = AutoOvertake()
  policy.lane.left_lane_exists = policy.lane.right_lane_exists = camera
  policy.sides = SimpleNamespace(exists=lambda s: estimate if s == side else not estimate)
  assert policy._lane_exists(direction) is exists
  policy.sides = None
  assert policy._lane_exists(direction) is camera


# ───────────────────────── the dashed outer line fades between two dashes ─────────────────────────

NARROW = ((-4.85, -1.75, 1.75, 4.85), (-6.2, 6.2))   # 3.1 m lanes beside ego, as the model measures them on the drives


def faded(rig, dim, period=20, lines=NARROW, seconds=1.0):
  """The outer line of both sides fades on dim of every period frames (drive logs: probability 0.23-0.50)."""
  place(rig, lines)
  for i in range(frames(seconds)):
    outer = .4 if i % period < dim else .8
    rig.model.laneLineProbs = [outer, .95, .95, outer]
    yield rig.step()


@pytest.mark.parametrize("dim,seen", [(0, True), (1, True), (5, True), (10, True), (11, False), (20, False)])
@pytest.mark.parametrize("direction", [BLINKER_LEFT, BLINKER_RIGHT])
def test_a_fading_outer_line_keeps_the_lane_while_the_estimate_is_sure(rig, direction, dim, seen):
  for _ in faded(rig, 0, seconds=4.0):
    pass
  for _ in faded(rig, dim, seconds=3.0):
    pass
  assert rig.ovt.sides.exists(LEFT if direction == BLINKER_LEFT else RIGHT) is True
  assert rig.ovt._lane_exists(direction) is seen
  if dim:   # the average with width 0 loses the 3.1 m lane on a single frame
    assert not rig.ovt.lane.left_lane_exists and not rig.ovt.lane.right_lane_exists


@pytest.mark.parametrize("estimate", [None, False])
def test_a_fading_outer_line_is_no_lane_without_a_sure_estimate(rig, estimate):
  for _ in faded(rig, 5, seconds=4.0):
    pass
  assert rig.ovt._lane_exists(BLINKER_LEFT) and rig.ovt._lane_exists(BLINKER_RIGHT)
  rig.ovt.sides = SimpleNamespace(exists=lambda side: estimate)
  assert not rig.ovt._lane_exists(BLINKER_LEFT) and not rig.ovt._lane_exists(BLINKER_RIGHT)
  rig.ovt.sides = None
  assert not rig.ovt._lane_exists(BLINKER_LEFT) and not rig.ovt._lane_exists(BLINKER_RIGHT)


def test_a_space_narrower_than_a_lane_is_never_seen(rig):
  # 2.9 m on the frames that show the line: below LANE_MIN_WIDTH_M, however often it is seen
  for _ in faded(rig, 5, lines=((-4.65, -1.75, 1.75, 4.65), (-6.2, 6.2)), seconds=4.0):
    pass
  rig.ovt.sides = SimpleNamespace(exists=lambda side: True)
  assert not rig.ovt._lane_exists(BLINKER_LEFT) and not rig.ovt._lane_exists(BLINKER_RIGHT)


def test_an_overtake_starts_beside_a_fading_line(rig):
  assert S.SIGNAL_LEFT in faded(rig, 5, seconds=12.0)
  assert rig.ovt.session.start_physical == 2


# ───────────────────────── the radar measurement of the lead drops out ─────────────────────────

def radar_gap(rig, on=True):
  """The camera alone shows the lead: shorter distance, other speed (drive logs: 0.05-0.2 s, then the same car)."""
  lead = rig.radar.leadOne
  lead.status, lead.radar = True, not on
  lead.dRel, lead.vLead = (52., 100 / 3.6) if on else (60., 85 / 3.6)


def test_a_short_radar_gap_of_the_lead_does_not_restart_the_wait(rig):
  for i in range(frames(8.0)):
    radar_gap(rig, on=i % 40 >= 36)   # 0.2 s of every 2 s
    if rig.step() == S.SIGNAL_LEFT:
      break
  assert rig.ovt.state == S.SIGNAL_LEFT


def test_a_longer_radar_gap_is_no_radar_lead(rig):
  assert rig.run_until(S.ARMED, 8.0)
  radar_gap(rig)
  gap = frames(ovt_module.LEAD_RADAR_GAP_S)
  for i in range(gap + 1):
    rig.step()
    assert rig.ovt._trigger(rig.state, rig.radar, rig.carrot, LCS.off)[0] is (i < gap)
  assert rig.ovt._trigger(rig.state, rig.radar, rig.carrot, LCS.off)[1] == "no radar lead"


@pytest.mark.parametrize("lead", [{"status": False}, {"speed": float("nan")}, {"dist": 0.}])
def test_no_lead_or_an_unusable_radar_value_is_not_bridged(rig, lead):
  assert rig.run_until(S.ARMED, 8.0)
  rig.lead(status=lead.get("status", True), dist=lead.get("dist", 60.))
  if "speed" in lead:
    rig.radar.leadOne.vLead = lead["speed"]
  rig.step()
  assert rig.ovt._trigger(rig.state, rig.radar, rig.carrot, LCS.off) == (False, "no radar lead")
  radar_gap(rig)   # the camera shows a car again: there is no radar measurement to keep
  rig.step()
  assert rig.ovt._trigger(rig.state, rig.radar, rig.carrot, LCS.off) == (False, "no radar lead")


# ───────────────────────── lane 1: the right line read as yellow ─────────────────────────

def lane1_feed():
  feed = Feed()
  assert feed.tick(ln.CONFIRM_S + 0.2).general_lane == 2
  feed.road(P1, left=YELLOW_SOLID)
  assert feed.tick(ln.CONFIRM_S + 1.5).general_lane == 1
  return feed


def test_yellow_right_line_in_lane_1_keeps_no_bus_lane():
  # Drive logs: the dashed white line right of lane 1 reads yellow for up to 35 s.
  feed = lane1_feed()
  feed.road(P1, left=YELLOW_SOLID, right=YELLOW_DASHED)
  for _ in range(frames(35.0)):
    lanes = feed.tick()
    assert (lanes.bus_lane, lanes.general_lane, lanes.confidence) == (BusLane.ABSENT, 1, LaneConfidence.HIGH)
  assert feed.tick(ln.LANE1_NO_BUS_HOLD_S - 35.0 + 1.5).bus_lane == BusLane.UNKNOWN


def test_a_blue_line_ends_it_at_once():
  feed = lane1_feed()
  feed.road(P1, left=YELLOW_SOLID, right=YELLOW_DASHED)
  assert feed.tick(5.0).bus_lane == BusLane.ABSENT
  feed.road(P1, left=YELLOW_SOLID, right=BLUE_DASHED)
  lanes = feed.tick()
  assert lanes.bus_lane == BusLane.PRESENT and lanes.in_bus_lane
  # the yellow reading after the blue one does not bring the old answer back
  feed.road(P1, left=YELLOW_SOLID, right=YELLOW_DASHED)
  assert feed.tick(ln.BLUE_HOLD_S + 1.0).bus_lane == BusLane.UNKNOWN


def test_yellow_from_the_start_is_not_a_known_layout():
  feed = Feed()
  feed.road(P1, left=YELLOW_SOLID, right=YELLOW_DASHED)
  assert feed.tick(6.0).bus_lane == BusLane.UNKNOWN


def test_a_data_gap_ends_it():
  feed = lane1_feed()
  feed.road(P1, left=YELLOW_SOLID, right=YELLOW_DASHED)
  assert feed.tick(3.0).bus_lane == BusLane.ABSENT
  feed.cs.laneLineInfoValid = False
  assert feed.tick().bus_lane == BusLane.UNKNOWN
  feed.tick(ln.YELLOW_FLICKER_S + 0.1)
  feed.cs.laneLineInfoValid = True
  assert feed.tick().bus_lane == BusLane.UNKNOWN


def test_it_does_not_hold_in_lane_2():
  feed = lane1_feed()
  feed.road(P2, left=YELLOW_DASHED)
  assert feed.tick(3.0).physical_lane == 2 and feed.lanes.bus_lane == BusLane.UNKNOWN


def test_the_session_and_its_return_outlast_the_yellow_reading(rig):
  rig.to_passing()
  rig.state.rightLaneLine = YELLOW_DASHED
  rig.right_car(50., 60.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  for _ in range(frames(ovt_module.ESTIMATE_LOST_S + 5.0)):
    assert rig.step() == S.RETURN_WAIT and rig.ovt.session is not None
  rig.radar.init('leadsRight', 0)
  rig.state.rightLaneLine = WHITE_DASHED
  assert rig.run_until(S.SIGNAL_RIGHT, 10.0)
