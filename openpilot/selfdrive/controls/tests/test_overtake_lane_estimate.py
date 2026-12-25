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
def test_the_estimate_only_denies_a_lane(direction, side, camera, estimate, exists):
  # It lags about 2 s where a lane ends: it never stands in for a lane the camera does not show.
  policy = AutoOvertake()
  policy.lane.left_lane_exists = policy.lane.right_lane_exists = camera
  policy.sides = SimpleNamespace(exists=lambda s: estimate if s == side else not estimate)
  assert policy._lane_exists(direction) is exists
  policy.sides = None
  assert policy._lane_exists(direction) is camera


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
