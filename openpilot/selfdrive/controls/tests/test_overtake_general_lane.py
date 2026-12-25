"""Auto overtake starts only in general lane 2, and returns only inside the session it started.

A general lane is a lane that is not a bus-only lane (Korean expressway: the bus-only lane is lane 1 with a blue
boundary). Roads are built from the model's four lane lines and two road edges, lanes 3.5 m wide, ego centered:

  physical 1   left road edge 1.0 m beyond ego's left line, OEM left line yellow
  physical 2   one lane on the left, then a 1.0 m shoulder
  physical 3   two lanes on the left (left road edge 4.5 m beyond lane 1's left line)
  physical 4   three lanes on the left (8.0 m)

Every scenario runs on a road without and, where it applies, with a bus-only lane at physical 1.
"""
import pytest

from openpilot.cereal import car, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AutoOvertake, OvertakeSession
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import BusLane, LaneConfidence, LaneLayout, LaneNumber
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import BUS_LANE_HOLD_S, LANE_AVERAGE_S, LanePosition
from openpilot.selfdrive.controls.tests.test_auto_overtake import (BLUE_DASHED, BLUE_SOLID, LCS, WHITE_DASHED, WHITE_SOLID,
                                                                   YELLOW_SOLID, Rig, frames)

LINES = (-5.25, -1.75, 1.75, 5.25)
P1 = ((-3.0, -1.75, 1.75, 5.25), (-2.75, 12.0))
P2 = (LINES, (-6.25, 12.0))
P3 = (LINES, (-9.75, 12.0))
P4 = (LINES, (-13.25, 12.0))
NO_RIGHT_LANE = ((-5.25, -1.75, 1.75, 2.75), (-6.25, 2.75))   # physical 2 of a two-lane road


def place(rig, road, left=WHITE_DASHED, right=WHITE_DASHED):
  rig.geometry(*road)
  rig.state.leftLaneLine, rig.state.rightLaneLine = left, right


def lane1(rig, bus=False):
  """General lane 1: physical 1 without a bus-only lane, physical 2 beside one."""
  if bus:
    place(rig, P2, left=BLUE_DASHED)
  else:
    place(rig, P1, left=YELLOW_SOLID)


def map_count(rig, count):
  rig.state.vehicleNaviMapLaneCount, rig.state.vehicleNaviMapLaneCountValid = count, count > 0


def never_arms(rig, seconds=12.0):
  for _ in range(frames(seconds)):
    assert rig.step() == S.IDLE
    assert rig.helper.atc_blinker == 0
    assert rig.helper.lane_change_state == LCS.off


def manual_change(rig, side, road, left=WHITE_DASHED, right=WHITE_DASHED):
  """A driver one-touch lane change through DesireHelper's FSM; the model relabels the lines mid-change."""
  rig.lamp_follows_request = False
  setattr(rig.state, side + 'BlinkerStalkCount', getattr(rig.state, side + 'BlinkerStalkCount') + 1)
  setattr(rig.state, side + 'Blinker', True)
  setattr(rig.state, side + 'BlinkerLampRaw', True)
  rig.state.blinkerLever = 1
  rig.step(2)
  rig.state.blinkerLever = 0
  started = False
  for i in range(frames(10.0)):
    state = rig.helper.lane_change_state
    started = started or state == LCS.laneChangeStarting
    rig.probability = 0.5 if state == LCS.laneChangeStarting and i < frames(3.0) else 0.0
    if started and i > frames(1.5):
      place(rig, road, left, right)
    rig.step()
    if started and rig.helper.lane_change_state == LCS.off:
      break
  assert started and rig.helper.lane_change_state == LCS.off
  setattr(rig.state, side + 'Blinker', False)
  setattr(rig.state, side + 'BlinkerLampRaw', False)
  rig.lamp_follows_request = True
  rig.probability = 0.0


def behind_bus_lane(rig):
  """General lane 2 behind a bus-only lane: physical 2 with the blue line, then one lane change to the right."""
  lane1(rig, bus=True)
  rig.step(frames(4.0))
  assert (rig.ovt.lanes.physical_lane, rig.ovt.lanes.general_lane) == (2, 1)
  manual_change(rig, 'right', P3)
  rig.step(frames(1.5))
  lanes = rig.ovt.lanes
  assert (lanes.physical_lane, lanes.physical_lane_source, lanes.general_lane) == (3, "tracked", 2)
  assert (lanes.bus_lane, lanes.bus_lane_position) == (BusLane.PRESENT, 1)


def overtake_behind_bus_lane(rig):
  """From physical 3 (general 2) into physical 2 (general 1) beside the bus-only lane."""
  assert rig.run_until(S.ARMED, BUS_LANE_HOLD_S + 10.0)
  assert rig.run_until(S.SIGNAL_LEFT, 1.5)
  assert rig.ovt.session == OvertakeSession(2, 3, LaneLayout(BusLane.PRESENT, 1, 0))
  rig.probability = 1.0
  assert rig.run_until(S.CHANGING_LEFT, 4.0)
  rig.step(frames(0.5))
  assert rig.helper.bsd_abort_allowed
  # The car reaches the line: DesireHelper's abort window closes. Then the lines relabel: the blue line of the
  # bus-only lane is now ego's left line.
  rig.geometry(tuple(y + 1.3 for y in LINES), (-9.75 + 1.3, 12.0))
  rig.step(2)
  assert not rig.helper.bsd_abort_allowed
  place(rig, P2, left=BLUE_DASHED)
  rig.lead(status=False)
  rig.step(frames(0.5))
  assert rig.ovt.state == S.CHANGING_LEFT
  rig.probability = 0.0
  assert rig.run_until(S.PASSING, 3.0)
  rig.passed_target()


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


# ───────────────────────── where an overtake may start ─────────────────────────

def test_general_lane_2_is_the_only_candidate_without_a_bus_lane(rig):
  assert rig.run_until(S.ARMED, 8.0)
  lanes = rig.ovt.lanes
  assert (lanes.physical_lane, lanes.general_lane, lanes.bus_lane) == (2, 2, BusLane.ABSENT)
  assert lanes.confidence == LaneConfidence.HIGH and lanes.start_block_reason() == ""


def test_general_lane_1_is_refused_without_a_bus_lane(rig):
  lane1(rig)
  never_arms(rig)
  assert (rig.ovt.lanes.physical_lane, rig.ovt.lanes.general_lane) == (1, 1)
  assert rig.ovt.reason == "" and rig.ovt.lanes.start_block_reason() == "general lane 1"


@pytest.mark.parametrize("line", [BLUE_DASHED, BLUE_SOLID])
def test_beside_the_bus_lane_is_general_lane_1_and_refused(rig, line):
  place(rig, P2, left=line)
  never_arms(rig)
  lanes = rig.ovt.lanes
  assert (lanes.physical_lane, lanes.general_lane, lanes.bus_lane, lanes.bus_lane_position) == (2, 1, BusLane.PRESENT, 1)
  assert lanes.start_block_reason() == "general lane 1"


def test_in_the_bus_lane_is_refused(rig):
  place(rig, P1, left=YELLOW_SOLID, right=BLUE_DASHED)
  never_arms(rig)
  assert rig.ovt.lanes.in_bus_lane and rig.ovt.lanes.general_lane == 0
  assert rig.ovt.lanes.start_block_reason() == "in bus lane"


def test_general_lane_3_or_more_is_refused(rig):
  # physical 4+: general 3+ with or without a bus-only lane. The estimate tells "3 or more" only.
  place(rig, P4)
  never_arms(rig)
  assert rig.ovt.lanes.physical_lane_min >= 3 and rig.ovt.lanes.start_block_reason() == "bus lane layout unknown"


def test_general_lane_3_or_more_is_told_by_the_camera_rules_alone():
  feed = Feed()
  feed.road(P4)
  assert feed.tick(4.0).general_lane_min >= 3 and feed.lanes.start_block_reason() == "general lane 3+"


def test_physical_3_without_a_tracked_bus_lane_is_refused(rig):
  # general 2 behind a bus-only lane or general 3 without one: the camera cannot tell, so nothing is guessed
  place(rig, P3)
  never_arms(rig)
  lanes = rig.ovt.lanes
  assert lanes.physical_lane == 0 and lanes.general_lane == 0 and lanes.bus_lane == BusLane.UNKNOWN
  assert lanes.start_block_reason() == "bus lane layout unknown"


def test_general_lane_2_behind_a_bus_lane_is_a_candidate(rig):
  behind_bus_lane(rig)
  # BUS_LANE_HOLD_S after the blue line was last seen, plus the confirmation times
  assert rig.run_until(S.ARMED, BUS_LANE_HOLD_S + 10.0)
  assert rig.ovt.lanes.start_block_reason() == ""


@pytest.mark.parametrize("cause", ["color not detected", "no OEM line", "stale OEM data", "model lines lost"])
def test_unknown_lane_number_is_refused(rig, cause):
  if cause == "color not detected":
    rig.state.leftLaneLine = 0      # dashed, color "not detected"
  elif cause == "no OEM line":
    rig.state.leftLaneLine = -1
  elif cause == "stale OEM data":
    rig.state.laneLineInfoValid = False
  else:
    rig.model.laneLineProbs = [.95, .2, .95, .95]
  never_arms(rig)
  assert rig.ovt.lanes.start_block_reason() in ("bus lane layout unknown", "lane number unknown",
                                                "lane number not confirmed")


def test_lane_number_must_hold_before_the_start_conditions_count(rig):
  for _ in range(frames(ln.CONFIRM_S + ovt_module.TRIGGER_CONFIRM_S - 0.2)):
    assert rig.step() == S.IDLE
  assert rig.run_until(S.ARMED, 2.0)


@pytest.mark.parametrize("count,arms", [
  (0, True),     # not reported: only the camera
  (3, True),
  (1, False),    # one lane on the map, ego is in physical 2
  (2, False),    # ego in the map's last lane, but the camera sees a lane on the right
])
def test_map_lane_count_only_restricts(rig, count, arms):
  map_count(rig, count)
  assert rig.run_until(S.ARMED, 8.0) is arms
  if not arms:
    assert rig.ovt.lanes.start_block_reason() == "lane count mismatch"


def test_road_with_one_general_lane_is_refused(rig):
  # A bus-only lane and one general lane: ego beside the bus-only lane, nothing on the right.
  place(rig, NO_RIGHT_LANE, left=BLUE_DASHED, right=WHITE_SOLID)
  never_arms(rig)
  assert rig.ovt.lanes.general_lane == 1
  map_count(rig, 1)
  never_arms(rig, 4.0)


def test_shadow_mode_excludes_the_bus_lane_at_any_hour(rig):
  # BusLaneSchedule 0 (default): the schedule is only logged, a blue boundary is a bus-only lane at any hour.
  place(rig, P2, left=BLUE_DASHED)
  rig.step(frames(4.0))
  assert rig.ovt.lanes.general_lane == 1 and not rig.ovt.lanes.schedule_applied


# ───────────────────────── the session ─────────────────────────

def test_the_start_records_general_lane_2_and_its_physical_lane(rig):
  map_count(rig, 3)
  rig.to_signal_left()
  assert rig.ovt.session == OvertakeSession(2, 2, LaneLayout(BusLane.ABSENT, 0, 3))
  assert (rig.ovt.session.target_general, rig.ovt.session.target_physical) == (1, 1)


def test_full_overtake_and_verified_return_without_a_bus_lane(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert rig.run_until(S.CHANGING_RIGHT, 5.0)
  place(rig, P2)
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"
  assert rig.ovt.return_result == "checking"
  logs = []
  for _ in range(frames(ovt_module.RETURN_VERIFY_S)):
    rig.step()
    logs.append(rig.helper.desireLog)
  assert rig.ovt.return_result == "verified"
  assert any(entry.startswith("OVT return verified") for entry in logs)
  assert rig.ovt.cooldown < ovt_module.COOLDOWN_S


def test_full_overtake_and_return_behind_a_bus_lane_never_enters_it(rig):
  behind_bus_lane(rig)
  overtake_behind_bus_lane(rig)
  # general lane 1 is physical 2, beside the bus-only lane: the overtake goes no further left
  for _ in range(frames(ovt_module.LANE1_MIN_S + 2.0)):
    if rig.step() == S.RETURN_WAIT:
      break
    assert rig.ovt.request != 1 or rig.ovt.state == S.CHANGING_LEFT
  assert (rig.ovt.lanes.physical_lane, rig.ovt.lanes.general_lane) == (2, 1)
  assert rig.run_until(S.CHANGING_RIGHT, 5.0)
  place(rig, P3)
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"
  rig.step(frames(ovt_module.RETURN_VERIFY_S))
  assert rig.ovt.return_result == "verified"
  assert (rig.ovt.lanes.physical_lane, rig.ovt.lanes.general_lane) == (3, 2)


def test_blue_crossed_line_still_aborts_a_bus_lane_session_before_the_line(rig):
  behind_bus_lane(rig)
  assert rig.run_until(S.ARMED, BUS_LANE_HOLD_S + 10.0)
  rig.probability = 1.0
  assert rig.run_until(S.CHANGING_LEFT, 6.0)
  rig.step(frames(0.5))
  assert rig.helper.bsd_abort_allowed
  rig.state.leftLaneLine = BLUE_DASHED   # the line being crossed is blue after all
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "bus lane"
  assert rig.helper.lane_change_state == LCS.off


def test_left_change_must_arrive_in_general_lane_1(rig):
  rig.to_changing_left()
  rig.lead(status=False)
  assert rig.run_until(S.PASSING, 3.0)
  rig.passed_target()
  # the camera still shows general lane 2: no pass, no return, and the session ends
  for _ in range(frames(ovt_module.ESTIMATE_LOST_S + 0.5)):
    if rig.step() == S.IDLE:
      break
    assert rig.ovt.state == S.PASSING
  assert rig.ovt.reason == "lane estimate lost: not general lane 1"
  assert rig.ovt.session is None
  for _ in range(frames(5.0)):
    rig.step()
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off


@pytest.mark.parametrize("state", [S.PASSING, S.RETURN_WAIT])
@pytest.mark.parametrize("change", ["map lane count", "bus lane appears"])
def test_layout_change_ends_the_session_without_a_return(rig, state, change):
  map_count(rig, 3)
  rig.to_passing()
  if state == S.RETURN_WAIT:
    rig.right_car(50., 60.)   # a slow car in lane 2 holds the return
    assert rig.run_until(S.RETURN_WAIT, 15.0)
  if change == "map lane count":
    map_count(rig, 4)
  else:
    rig.state.rightLaneLine = BLUE_DASHED   # ego is in a bus-only lane after all
  assert rig.step() == S.IDLE and rig.ovt.reason == "lane layout changed"
  rig.radar.init('leadsRight', 0)
  for _ in range(frames(12.0)):
    rig.step()
    assert rig.helper.atc_blinker != 2 and rig.helper.lane_change_direction != log.LaneChangeDirection.right


def test_lost_estimate_ends_the_return_after_three_seconds_and_nothing_is_retargeted(rig):
  rig.to_passing()
  rig.right_car(50., 60.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  rig.state.laneLineInfoValid = False
  for _ in range(frames(ovt_module.ESTIMATE_LOST_S - 0.2)):
    assert rig.step() == S.RETURN_WAIT
  assert rig.run_until(S.IDLE, 0.5)
  assert rig.ovt.reason.startswith("lane estimate lost")
  # the estimate returns, the right lane is clear: the ended session is not picked up again
  rig.state.laneLineInfoValid = True
  rig.radar.init('leadsRight', 0)
  for _ in range(frames(15.0)):
    rig.step()
    assert rig.helper.atc_blinker != 2 and rig.helper.lane_change_direction != log.LaneChangeDirection.right


def test_passing_time_counts_only_in_the_sessions_general_lane_1(rig):
  rig.to_passing()
  rig.state.laneLineInfoValid = False    # the estimate drops out right after the arrival
  for _ in range(frames(2.5)):
    assert rig.step() == S.PASSING
  rig.state.laneLineInfoValid = True
  for _ in range(frames(ovt_module.LANE1_MIN_S - 0.3)):
    assert rig.step() == S.PASSING
  assert rig.run_until(S.RETURN_WAIT, 1.0)


def test_a_short_estimate_dropout_keeps_the_same_target(rig):
  rig.to_passing()
  rig.right_car(50., 60.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  rig.state.laneLineInfoValid = False
  rig.step(frames(1.5))
  rig.state.laneLineInfoValid = True
  rig.radar.init('leadsRight', 0)
  assert rig.run_until(S.SIGNAL_RIGHT, 3.0)
  assert rig.ovt.session == OvertakeSession(2, 2, LaneLayout(BusLane.ABSENT, 0, 0))


def test_driver_intervention_ends_the_session(rig):
  rig.to_passing()
  rig.state.brakePressed = True
  assert rig.step() == S.IDLE and rig.ovt.session is None
  rig.state.brakePressed = False
  for _ in range(frames(15.0)):
    rig.step()
    assert rig.helper.atc_blinker != 2


@pytest.mark.parametrize("bus", [False, True])
def test_general_lane_1_without_a_session_never_creates_a_return(rig, bus):
  lane1(rig, bus)
  rig.passed_target()          # a lane-2 car 22 m behind, right lane clear: everything a return would need
  rig.lead(status=False)
  for _ in range(frames(70.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
  assert rig.ovt.session is None


@pytest.mark.parametrize("state", [S.PASSING, S.RETURN_WAIT, S.SIGNAL_RIGHT, S.CHANGING_RIGHT])
def test_a_lane1_state_without_a_session_is_ended(rig, state):
  lane1(rig)
  rig.step(frames(4.0))
  rig.ovt._set_state(state)
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "no overtake session"
  assert rig.helper.atc_blinker == 0


@pytest.mark.parametrize("after", ["still general lane 1", "physical 3 without a bus lane"])
def test_return_mismatch_is_recorded_and_nothing_else_is_done(rig, after):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 20.0)
  if after == "physical 3 without a bus lane":
    place(rig, P3)
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"
  for _ in range(frames(ovt_module.RETURN_VERIFY_S + 0.5)):
    rig.step()
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
  assert rig.ovt.return_result.startswith("not verified")
  assert rig.ovt.cooldown > ovt_module.RETURN_MISMATCH_COOLDOWN_S - 1.0


# ───────────────────────── ATC and the driver are not restricted ─────────────────────────

def _atc_rig(monkeypatch, road, side, left=WHITE_DASHED, right=WHITE_DASHED):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=0)
  place(rig, road, left, right)
  rig.step(frames(5.5))
  rig.carrot.atcType = f"atc {side}"
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  attr = side + 'LaneLine'
  dashed = getattr(rig.state, attr)
  setattr(rig.state, attr, WHITE_SOLID)   # a dashed line appearing is the ATC start edge for an existing lane
  rig.step()
  setattr(rig.state, attr, dashed)
  return rig


@pytest.mark.parametrize("road,side,left", [
  (P1, "right", YELLOW_SOLID),   # general lane 1
  (P4, "left", WHITE_DASHED),    # general lane 3+
  (P3, "left", WHITE_DASHED),    # lane number unknown
  (P3, "right", WHITE_DASHED),
])
def test_atc_lane_change_is_not_limited_by_general_lanes(monkeypatch, road, side, left):
  rig = _atc_rig(monkeypatch, road, side, left=left)
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1. if side == "left" else -1.
  for _ in range(frames(2.0)):
    if rig.step() is not None and rig.helper.lane_change_state == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.lane_change_overtake_request
  assert rig.ovt.state == S.IDLE


@pytest.mark.parametrize("road,side,left,right", [
  (P1, "right", YELLOW_SOLID, WHITE_DASHED),    # general lane 1
  (P2, "right", BLUE_DASHED, WHITE_DASHED),     # beside the bus-only lane
  (P4, "left", WHITE_DASHED, WHITE_DASHED),     # general lane 3+
  (P3, "left", WHITE_DASHED, WHITE_DASHED),     # unknown
])
def test_manual_lane_change_is_not_limited_by_general_lanes(monkeypatch, road, side, left, right):
  rig = Rig(monkeypatch)
  place(rig, road, left, right)
  rig.step(frames(5.5))
  rig.lamp_follows_request = False
  setattr(rig.state, side + 'BlinkerStalkCount', 1)
  setattr(rig.state, side + 'Blinker', True)
  setattr(rig.state, side + 'BlinkerLampRaw', True)
  rig.state.blinkerLever = 1
  for _ in range(frames(1.0)):
    rig.step()
    rig.state.blinkerLever = 0
    if rig.helper.lane_change_state == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.lane_change_overtake_request


def test_atc_still_has_priority_over_a_general_lane_2_overtake(rig):
  rig.to_signal_left()
  rig.carrot.atcType = "turn right"
  assert rig.step() == S.IDLE and rig.ovt.reason == "ATC has priority"


# ───────────────────────── the estimator alone ─────────────────────────

class Feed:
  """LaneNumber with a LanePosition, fed like AutoOvertake feeds it."""

  def __init__(self):
    self.lanes, self.position = LaneNumber(), LanePosition()
    self.cs = car.CarState.new_message(leftLaneLine=WHITE_DASHED, rightLaneLine=WHITE_DASHED, laneLineInfoValid=True)
    self.md = log.ModelDataV2.new_message()
    self.md.init('laneLines', 4)
    self.md.init('roadEdges', 2)
    self.md.laneLineProbs = [.95] * 4
    self.clock = 1_000_000_000
    self.road(P2)

  def road(self, road, left=None, right=None):
    lines, edges = road
    for line, y in zip(self.md.laneLines, lines, strict=True):
      line.y = [y] * 33
    for edge, y in zip(self.md.roadEdges, edges, strict=True):
      edge.y = [y] * 33
    if left is not None:
      self.cs.leftLaneLine = left
    if right is not None:
      self.cs.rightLaneLine = right

  bus_operation = ln.BusOperation.UNKNOWN
  apply_schedule = False

  def tick(self, seconds=DT_MDL, fsm=LCS.off, direction=log.LaneChangeDirection.none):
    for _ in range(max(1, int(round(seconds / DT_MDL)))):
      self.clock += 50_000_000
      self.md.timestampEof = self.clock
      self.position.update(self.md, self.cs.leftLaneLine)
      self.lanes.update(self.position, self.md, self.cs, fsm, direction, bus_operation=self.bus_operation,
                        apply_schedule=self.apply_schedule)
    return self.lanes

  def change(self, direction, road, left=WHITE_DASHED, ego_left_ys=()):
    """An FSM lane change: optional ego-left line positions mid-change, then the new road."""
    lcd = log.LaneChangeDirection.right if direction == "right" else log.LaneChangeDirection.left
    self.tick(0.5, LCS.laneChangeStarting, lcd)
    for y in ego_left_ys:
      self.md.laneLines[1].y = [y] * 33
      self.tick(fsm=LCS.laneChangeStarting, direction=lcd)
    self.road(road, left=left)
    self.tick(0.5, LCS.laneChangeStarting, lcd)
    self.tick(1.0, LCS.laneChangeFinishing, lcd)
    self.tick()


def beside_bus_lane():
  feed = Feed()
  feed.road(P2, left=BLUE_DASHED)
  assert feed.tick(4.0).general_lane == 1 and feed.lanes.bus_lane == BusLane.PRESENT
  return feed


def test_tracking_needs_the_camera_to_show_physical_3():
  feed = beside_bus_lane()
  feed.change("right", P3)
  lanes = feed.tick(ln.TRACK_CONFIRM_S + 0.1)
  assert (lanes.physical_lane, lanes.general_lane) == (3, 2)
  assert feed.tick(ln.CONFIRM_S).confidence == LaneConfidence.HIGH


def test_tracking_is_dropped_when_the_camera_never_confirms():
  feed = beside_bus_lane()
  feed.change("right", P4)
  assert feed.tick(ln.TRACK_WINDOW_S + 0.5).physical_lane == 0
  feed.road(P3)     # too late: the tracked change is no longer evidence
  assert feed.tick(3.0).physical_lane == 0


def test_two_crossings_in_one_change_are_not_physical_3():
  feed = beside_bus_lane()
  # ego-left line far (armed), near (crossed), far again, near again: two lanes in one FSM change
  feed.change("right", P3, ego_left_ys=(-2.2, -2.2, -0.8, -0.8, -0.8, -2.2, -2.2, -0.8, -0.8, -0.8))
  assert feed.lanes.crossings == 2
  assert feed.tick(3.0).physical_lane == 0 and feed.lanes.general_lane == 0


def test_one_crossing_is_tracked():
  feed = beside_bus_lane()
  feed.change("right", P3, ego_left_ys=(-2.2, -2.2, -0.8, -0.8, -0.8))
  assert feed.lanes.crossings == 1
  assert feed.tick(2.0).physical_lane == 3


def test_a_change_from_a_road_without_bus_lane_is_not_tracked():
  feed = Feed()
  assert feed.tick(4.0).general_lane == 2
  feed.change("right", P3)
  assert feed.tick(3.0).physical_lane == 0 and feed.lanes.bus_lane == BusLane.UNKNOWN


def test_an_aborted_change_keeps_the_lane():
  feed = beside_bus_lane()
  lcd = log.LaneChangeDirection.right
  feed.tick(1.0, LCS.laneChangeStarting, lcd)
  feed.tick()
  assert feed.tick(1.0).physical_lane == 2


@pytest.mark.parametrize("cause", ["blue left line", "geometry", "map lane count", "left change", "age"])
def test_tracking_ends(cause, monkeypatch):
  feed = beside_bus_lane()
  feed.cs.vehicleNaviMapLaneCount, feed.cs.vehicleNaviMapLaneCountValid = 4, True
  feed.tick(1.0)
  feed.change("right", P3)
  assert feed.tick(2.0).physical_lane == 3
  if cause == "blue left line":
    feed.cs.leftLaneLine = BLUE_DASHED
    feed.tick()
    feed.cs.leftLaneLine = WHITE_DASHED
    assert feed.tick(2.0).physical_lane == 0
  elif cause == "geometry":
    feed.road(P4)   # the camera's 1 s average moves past physical 3, then the grace runs out
    assert feed.tick(LANE_AVERAGE_S + ln.TRACK_GRACE_S + 0.2).physical_lane == 0
    feed.road(P3)
    assert feed.tick(3.0).physical_lane == 0
  elif cause == "map lane count":
    feed.cs.vehicleNaviMapLaneCount = 5
    assert feed.tick().physical_lane == 0
  elif cause == "left change":
    feed.change("left", P4)
    feed.road(P3)
    assert feed.tick(3.0).physical_lane == 0
  else:
    monkeypatch.setattr(ln, "BUS_EVIDENCE_MAX_AGE_S", 10.0)
    assert feed.tick(5.0).physical_lane == 3
    assert feed.tick(5.5).physical_lane == 0


def test_blue_on_the_wrong_side_is_an_unknown_layout():
  feed = Feed()
  feed.road(P2, left=WHITE_DASHED, right=BLUE_DASHED)
  lanes = feed.tick(4.0)
  assert lanes.bus_lane == BusLane.UNKNOWN and lanes.general_lane == 0


def test_map_lane_count_never_numbers_a_lane():
  feed = Feed()
  feed.road(P3)
  for count in range(1, 15):
    feed.cs.vehicleNaviMapLaneCount, feed.cs.vehicleNaviMapLaneCountValid = count, True
    lanes = feed.tick(0.5)
    assert lanes.physical_lane == 0 and lanes.general_lane == 0
  feed.cs.vehicleNaviMapLaneCount = 15     # out of range: not a count
  assert feed.tick().map_lane_count == 0


def test_layout_changes():
  base = LaneLayout(BusLane.ABSENT, 0, 3)
  assert base.changed_to(LaneLayout(BusLane.PRESENT, 1, 3))
  assert base.changed_to(LaneLayout(BusLane.ABSENT, 0, 4))
  assert not base.changed_to(LaneLayout(BusLane.UNKNOWN, 0, 3))   # lost data is not a change
  assert not base.changed_to(LaneLayout(BusLane.ABSENT, 0, 0))
  assert not LaneLayout(BusLane.ABSENT, 0, 0).changed_to(base)


def test_policy_session_target():
  session = OvertakeSession(2, 3, LaneLayout(BusLane.PRESENT, 1, 0))
  assert (session.target_general, session.target_physical, session.bus_lane_beyond_target) == (1, 2, True)
  session = OvertakeSession(2, 2, LaneLayout(BusLane.ABSENT, 0, 0))
  assert (session.target_general, session.target_physical, session.bus_lane_beyond_target) == (1, 1, False)
  assert AutoOvertake().session is None


# ───────────────────────── yellow color flicker ─────────────────────────

YELLOW_DASHED = 20


@pytest.mark.parametrize("yellow", [YELLOW_DASHED, YELLOW_SOLID])
def test_a_short_yellow_reading_of_the_lane2_left_line_keeps_the_estimate(yellow):
  # Drive logs: the lane 1/2 line read yellow for 0.3-0.45 s at a time; the estimate fell to G? and confidence restarted.
  feed = Feed()
  feed.tick(ln.CONFIRM_S + 0.2)
  assert (feed.lanes.general_lane, feed.lanes.confidence) == (2, LaneConfidence.HIGH)
  feed.road(P2, left=yellow)
  for _ in range(frames(ln.YELLOW_FLICKER_S) - 1):   # a solid yellow held the full second is lane 1 (LanePosition)
    lanes = feed.tick()
    assert (lanes.physical_lane, lanes.general_lane, lanes.bus_lane) == (2, 2, BusLane.ABSENT)
    assert lanes.confidence == LaneConfidence.HIGH
  feed.road(P2, left=WHITE_DASHED)
  assert feed.tick().confidence == LaneConfidence.HIGH


def test_a_yellow_line_that_stays_is_not_the_white_one():
  feed = Feed()
  feed.tick(ln.CONFIRM_S + 0.2)
  feed.road(P2, left=YELLOW_DASHED)
  feed.tick(ln.YELLOW_FLICKER_S + 0.1)
  assert feed.lanes.bus_lane == BusLane.UNKNOWN and feed.lanes.general_lane == 0


def test_a_yellow_reading_never_hides_a_blue_line():
  feed = Feed()
  feed.tick(ln.CONFIRM_S + 0.2)
  feed.road(P2, left=BLUE_DASHED)
  feed.tick()
  feed.road(P2, left=YELLOW_DASHED)
  lanes = feed.tick(0.5)
  assert lanes.bus_lane == BusLane.PRESENT and lanes.general_lane == 1


def test_white_before_a_data_gap_does_not_cover_yellow_after_it():
  feed = Feed()
  feed.tick(ln.CONFIRM_S + 0.2)
  feed.cs.laneLineInfoValid = False
  feed.tick(ln.YELLOW_FLICKER_S + 0.1)
  feed.cs.laneLineInfoValid = True
  feed.road(P2, left=YELLOW_DASHED)
  assert feed.tick().bus_lane == BusLane.UNKNOWN
