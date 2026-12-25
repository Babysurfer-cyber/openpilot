"""Auto overtake (LFA ATC master toggle on, highway): lane 2 -> lane 1 -> lane 2 through the real DesireHelper FSM."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, custom, log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib.constants import LANE_CHANGE_TIME_MAX
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib import lane_position
from openpilot.selfdrive.controls.lib.desire_lib import lane_number
from openpilot.selfdrive.controls.lib.desire_lib import rear_side
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import (LanePosition, line_is_blue, line_is_dashed,
                                                                       line_is_lane1_boundary)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import car_state_receipt_fresh
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMISSION_CONFIRM_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.atc_line_hold import ATC_SOLID_HOLD_FRAMES

LCS = log.LaneChangeState
DT = 0.05

WHITE_DASHED = 10
WHITE_SOLID = 11
YELLOW_SOLID = 21
YELLOW_DASHED = 20
BLUE_DASHED = 30
BLUE_SOLID = 31

LANE2_LINES = (-5.25, -1.75, 1.75, 5.25)
LANE2_EDGES = (-6.25, 12.0)      # 1.0 m left shoulder beyond lane 1
LANE1_LINES = (-3.0, -1.75, 1.75, 5.25)
LANE1_EDGES = (-2.75, 15.5)


def frames(seconds):
  return int(round(seconds / DT))


class MemoryParams:
  values: dict = {}

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0.0))

  def get_bool(self, key):
    return bool(self.values.get(key, False))


class Rig:
  def __init__(self, monkeypatch, **params):
    MemoryParams.values = {"AutoOvertake": 1, "AutoTurnControl": 2, "AutoTurnControlEnabled": True,
                           "LaneChangeNeedTorque": 0, "LaneChangeBsd": 0, "LaneLineCheck": 1,
                           "LaneChangeDelay": 0, **params}
    monkeypatch.setattr(desire_helper, 'Params', MemoryParams)
    self.helper = desire_helper.DesireHelper()
    self.ovt = self.helper.auto_overtake
    self.state = car.CarState.new_message(canValid=True, vEgo=110 * CV.KPH_TO_MS, vEgoCluster=110 * CV.KPH_TO_MS,
                                          gearShifter='drive', vCruise=110., navLinkClass=1, navDataValid=True,
                                          leftLaneLine=WHITE_DASHED, rightLaneLine=WHITE_DASHED,
                                          blinkerLampMonitorAvailable=True, blinkerLampFeedbackValid=True,
                                          rightRearRadarValid=True, laneLineInfoValid=True)
    self.model = log.ModelDataV2.new_message()
    self.model.init('laneLines', 4)
    self.model.init('roadEdges', 2)
    self.model.laneLineProbs = [.95] * 4
    self.model.orientationRate.z = [0.] * 33
    self.model.meta.desireState = [0.] * 8
    self.geometry(LANE2_LINES, LANE2_EDGES)
    self.carrot = custom.CarrotMan.new_message()
    self.radar = log.RadarState.new_message()
    self.lead(dist=60., kph=85.)
    self.probability = 0.
    self.active = True
    self.lamp_follows_request = True
    self.clock_ns = 1_000_000_000
    self.overtake_inputs_valid = True
    self.bsd_car_state_fresh = True
    self.rear_ramp = []

  def geometry(self, lines, edges):
    for line, y in zip(self.model.laneLines, lines, strict=True):
      line.y = [y] * 33
    for edge, y in zip(self.model.roadEdges, edges, strict=True):
      edge.y = [y] * 33

  def lead(self, dist=60., kph=85., track_id=7, status=True):
    lead = self.radar.leadOne
    lead.status, lead.radar, lead.dRel, lead.vLead, lead.radarTrackId = status, status, dist, kph * CV.KPH_TO_MS, track_id

  def left_car(self, dist, kph):
    leads = self.radar.init('leadsLeft', 1)
    leads[0].status, leads[0].dRel, leads[0].dPath, leads[0].vLead = True, dist, 3.5, kph * CV.KPH_TO_MS

  def right_car(self, dist, kph):
    leads = self.radar.init('leadsRight', 1)
    leads[0].status, leads[0].dRel, leads[0].dPath, leads[0].vLead = True, dist, -3.5, kph * CV.KPH_TO_MS

  def passed_target(self, dist=22., lat=3.5):
    # Display corner radar, rear right: a lane-2 car measured behind ego (the radar gives no track id).
    # The EV6 display saturates at 19.9/20.0 m: a car we pass recedes smoothly into it, while one that appears there
    # without being measured first approaches from far behind (rear_side.RearSideMonitor). Model the pass.
    self.state.rightRearLatDist = lat
    if dist >= rear_side.REAR_SAT_M and self.state.rightRearLongDist < rear_side.RECEDE_MIN_M:
      self.rear_ramp = [17.6, 18.2, 18.8, 19.4, 19.8, dist]
      self.state.rightRearLongDist = self.rear_ramp.pop(0)
    else:
      self.rear_ramp = []
      self.state.rightRearLongDist = dist

  def clear_passed_target(self):
    self.passed_target(0., 0.)

  def step(self, n=1):
    for _ in range(n):
      if self.rear_ramp:
        self.state.rightRearLongDist = self.rear_ramp.pop(0)
      if self.lamp_follows_request:
        self.state.leftBlinker = self.helper.atc_blinker == 1
        self.state.rightBlinker = self.helper.atc_blinker == 2
        self.state.leftBlinkerLampRaw = self.state.leftBlinker
        self.state.rightBlinkerLampRaw = self.state.rightBlinker
      self.clock_ns += 50_000_000
      self.model.timestampEof = self.clock_ns
      self.helper.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                         overtake_inputs_valid=self.overtake_inputs_valid,
                         bsd_car_state_fresh=self.bsd_car_state_fresh)
    return self.ovt.state

  def run_until(self, state, seconds):
    for _ in range(frames(seconds)):
      if self.step() == state:
        return True
    return False

  def to_signal_left(self):
    assert self.run_until(S.ARMED, 8.0)
    assert self.run_until(S.SIGNAL_LEFT, 1.5)

  def to_changing_left(self):
    self.to_signal_left()
    assert self.run_until(S.CHANGING_LEFT, 4.0)

  def to_passing(self):
    self.to_changing_left()
    # the car is now in lane 1; the overtaken car is beside/behind us (not seen by the front radar)
    self.geometry(LANE1_LINES, LANE1_EDGES)
    self.state.leftLaneLine = YELLOW_SOLID
    self.lead(status=False)
    assert self.run_until(S.PASSING, 3.0)
    assert self.helper.lane_change_state == LCS.off
    self.passed_target()


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


# ───────────────────────── lane position ─────────────────────────

def _lane_model(lines, edges, probs=(.95, .95, .95, .95)):
  model = log.ModelDataV2.new_message()
  model.init('laneLines', 4)
  model.init('roadEdges', 2)
  model.laneLineProbs = list(probs)
  for line, y in zip(model.laneLines, lines, strict=True):
    line.y = [y] * 33
  for edge, y in zip(model.roadEdges, edges, strict=True):
    edge.y = [y] * 33
  return model


def _settle(position, model, left_line=WHITE_DASHED, seconds=3.5):
  for _ in range(frames(seconds)):
    position.update(model, left_line)
  return position


def test_lane2_needs_one_real_lane_on_the_left_and_three_seconds():
  position = LanePosition()
  model = _lane_model(LANE2_LINES, LANE2_EDGES)
  for _ in range(frames(2.5)):
    position.update(model, WHITE_DASHED)
  assert position.in_lane2 and not position.lane2_confirmed
  _settle(position, model, seconds=0.6)
  assert position.lane2_confirmed and not position.in_lane1


def test_lane3_is_not_lane2():
  # another real lane fits between lane 1's left line and the left road edge
  position = _settle(LanePosition(), _lane_model(LANE2_LINES, (-9.5, 12.0)))
  assert position.left_lane_exists and not position.in_lane2


@pytest.mark.parametrize("width,exists", [(2.9, False), (3.0, True), (3.2, True)])
def test_highway_left_lane_width_boundary(width, exists):
  model = _lane_model((-1.75 - width, -1.75, 1.75, 5.25), (-2.75 - width, 12.0))
  position = _settle(LanePosition(), model)
  assert position.left_lane_exists == exists
  assert position.in_lane2 == exists


@pytest.mark.parametrize("width,exists", [(2.4, False), (2.5, True), (2.75, True)])
def test_general_road_left_lane_width_boundary(width, exists):
  model = _lane_model((-1.75 - width, -1.75, 1.75, 5.25), (-2.75 - width, 12.0))
  position = LanePosition()
  for _ in range(frames(3.5)):
    position.update(model, WHITE_DASHED, min_width=2.5)
  assert position.left_lane_exists == exists
  assert position.in_lane2 == exists


def test_yellow_line_road_edge_or_barrier_on_the_left_means_lane1():
  # yellow solid, yellow undecided, yellow DLM inner solid, road edge, barrier
  for raw in (YELLOW_SOLID, 22, 24, 13, 18):
    position = _settle(LanePosition(), _lane_model(LANE2_LINES, LANE2_EDGES), left_line=raw)
    assert position.in_lane1 and position.oem_lane1 and not position.in_lane2, raw


@pytest.mark.parametrize("raw", [YELLOW_DASHED, 25, WHITE_DASHED, 15])
def test_a_dashed_left_line_never_means_lane1(raw):
  # Lane 1's left line cannot be dashed (only a bus-only lane's blue line is): a yellow dashed reading is a white
  # dashed line the camera colored wrong, as in the drive logs (runs of a few frames).
  position = _settle(LanePosition(), _lane_model(LANE2_LINES, LANE2_EDGES), left_line=raw)
  assert not position.oem_lane1 and not position.in_lane1
  assert position.in_lane2 and position.lane2_confirmed


def test_lane1_boundary_must_be_seen_one_second_without_a_break():
  model = _lane_model(LANE2_LINES, LANE2_EDGES)
  position = _settle(LanePosition(), model)
  assert position.lane2_confirmed
  confirm = frames(lane_position.LANE1_LINE_CONFIRM_S)
  for _ in range(confirm - 1):
    position.update(model, YELLOW_SOLID)
    assert not position.in_lane1 and position.lane2_confirmed   # a yellow flicker does not touch lane 2
  position.update(model, WHITE_DASHED)                           # one break restarts the count
  for _ in range(confirm - 1):
    position.update(model, YELLOW_SOLID)
    assert not position.in_lane1
  position.update(model, YELLOW_SOLID)
  assert position.in_lane1 and not position.in_lane2 and not position.lane2_confirmed
  position.update(model, WHITE_DASHED)                           # released at once
  assert not position.oem_lane1 and not position.in_lane1
  position.reset()
  assert position._lane1_line_timer == 0.0 and not position.oem_lane1


def test_vision_lane1_is_not_debounced():
  # The left road edge within one lane still means lane 1 on the first frame it is seen (averaged as before).
  position = _settle(LanePosition(), _lane_model(LANE1_LINES, LANE1_EDGES))
  assert position.in_lane1 and not position.oem_lane1


def test_line_helpers_are_color_agnostic_for_dashed():
  assert line_is_dashed(WHITE_DASHED) and line_is_dashed(YELLOW_DASHED) and line_is_dashed(BLUE_DASHED)
  assert line_is_dashed(15)  # DLM inner dashed
  assert not line_is_dashed(WHITE_SOLID) and not line_is_dashed(12) and not line_is_dashed(-1)
  assert line_is_lane1_boundary(YELLOW_SOLID) and line_is_lane1_boundary(13) and line_is_lane1_boundary(18)
  assert line_is_lane1_boundary(22) and line_is_lane1_boundary(24) and line_is_lane1_boundary(27)
  assert not line_is_lane1_boundary(WHITE_DASHED) and not line_is_lane1_boundary(BLUE_DASHED)
  # dashed is never lane 1's left line, whatever its color (yellow dashed, yellow DLM inner dashed)
  assert not line_is_lane1_boundary(YELLOW_DASHED) and not line_is_lane1_boundary(25)
  assert not line_is_lane1_boundary(-1)


def test_blue_line_helper():
  assert line_is_blue(BLUE_DASHED) and line_is_blue(BLUE_SOLID) and line_is_blue(35)
  assert not line_is_blue(WHITE_DASHED) and not line_is_blue(YELLOW_SOLID) and not line_is_blue(-1)


# ───────────────────────── full sequence ─────────────────────────

@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_full_overtake_and_return(monkeypatch, capsys, mode):
  rig = Rig(monkeypatch, AutoTurnControl=mode)
  rig.to_signal_left()
  assert rig.helper.auto_overtake_state == 2
  assert rig.helper.atc_blinker == 1
  assert rig.helper.lane_change_state == LCS.preLaneChange

  # no fixed minimum signal time: the lane change starts as soon as the lamp is seen lit
  signal_frames = 0
  while rig.step() == S.SIGNAL_LEFT:
    signal_frames += 1
    assert signal_frames < frames(0.5)
  assert rig.ovt.state == S.CHANGING_LEFT

  rig.geometry(LANE1_LINES, LANE1_EDGES)
  rig.state.leftLaneLine = YELLOW_SOLID
  rig.lead(status=False)
  assert rig.run_until(S.PASSING, 3.0)
  # one lane only: the FSM did not go back to a new pre lane change
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0

  # The display corner radar measures a lane-2 car beyond the pass and clearance thresholds; minimum five seconds in lane 1 still applies.
  rig.passed_target()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert rig.helper.auto_overtake_state == 3
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)
  assert rig.run_until(S.CHANGING_RIGHT, 4.0)
  assert rig.helper.lane_change_direction == log.LaneChangeDirection.right
  rig.geometry(LANE2_LINES, LANE2_EDGES)
  rig.state.leftLaneLine = WHITE_DASHED
  assert rig.run_until(S.IDLE, 3.0)
  assert rig.ovt.reason == "returned"
  assert rig.ovt.cooldown > 9.0
  assert rig.helper.auto_overtake_state == 0
  # the guarded update never had to swallow an exception
  assert "Traceback" not in capsys.readouterr().err


def test_overtake_error_resets_only_the_overtake(rig, monkeypatch, capsys):
  assert rig.run_until(S.ARMED, 8.0)

  def broken(*args, **kwargs):
    raise RuntimeError("boom")
  monkeypatch.setattr(rig.ovt, "update", broken)
  rig.step()
  assert rig.helper.auto_overtake.state == S.IDLE
  assert rig.helper.auto_overtake.cooldown > 9.0
  assert rig.helper.atc_blinker == 0
  assert "RuntimeError: boom" in capsys.readouterr().err


# ───────────────────────── activation gates ─────────────────────────

@pytest.mark.parametrize("params", [
  {"AutoOvertake": 0},
  {"AutoTurnControlEnabled": False},
  {"LaneChangeNeedTorque": -1},
])
@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_gates_keep_overtake_idle(monkeypatch, params, mode):
  rig = Rig(monkeypatch, AutoTurnControl=mode, **params)
  assert not rig.run_until(S.ARMED, 10.0)


@pytest.mark.parametrize("link_class,valid", [(2, True), (3, True), (0, True), (1, False)])
def test_only_highway_link(monkeypatch, link_class, valid):
  rig = Rig(monkeypatch)
  rig.state.navLinkClass, rig.state.navDataValid = link_class, valid
  assert not rig.run_until(S.ARMED, 10.0)


def test_leaving_highway_link_stops_return_logic(rig):
  rig.to_passing()
  rig.state.navLinkClass = 2
  assert rig.step() == S.IDLE
  assert not rig.run_until(S.RETURN_WAIT, 15.0)
  assert rig.helper.atc_blinker == 0


# ───────────────────────── start conditions ─────────────────────────

@pytest.mark.parametrize("dist,kph,arms", [
  (60., 85., True),     # 25 below cruise
  (60., 90., True),     # exactly 20 below
  (60., 95., True),     # exactly 15 below
  (60., 95.1, False),   # less than 15 below
  (60., 55., False),    # below 60 km/h
  (120., 85., False),   # farther than 100 m
])
def test_lead_speed_and_distance(monkeypatch, dist, kph, arms):
  rig = Rig(monkeypatch)
  rig.lead(dist=dist, kph=kph)
  assert rig.run_until(S.ARMED, 8.0) == arms


def test_reference_is_the_cruise_set_speed_even_with_a_road_limit(rig):
  # road speed limit matching is neither a decel control nor the reference speed
  rig.carrot.desiredSpeed, rig.carrot.desiredSource = 100, "road"
  rig.lead(kph=88.)  # 22 below the 110 km/h set speed, only 12 below the road limit
  assert rig.run_until(S.ARMED, 8.0)


@pytest.mark.parametrize("source", ["MODEL", "model", " Model "])
def test_model_decel_does_not_block_overtake(rig, source):
  rig.carrot.desiredSpeed, rig.carrot.desiredSource = 90, source
  assert rig.run_until(S.ARMED, 8.0)


def test_model_decel_does_not_cancel_pending_overtake(rig):
  rig.to_signal_left()
  rig.carrot.desiredSource, rig.carrot.desiredSpeed = "MODEL", 90
  assert rig.run_until(S.CHANGING_LEFT, 8.0)


@pytest.mark.parametrize("source", ["CAM", "section", "atc", "bump", "RAMP", "route", "VTRUN", "turn"])
def test_other_decel_control_blocks(monkeypatch, source):
  rig = Rig(monkeypatch)
  rig.carrot.desiredSpeed, rig.carrot.desiredSource = 90, source
  assert not rig.run_until(S.ARMED, 8.0)


@pytest.mark.parametrize("left_kph,arms", [(99.9, False), (100., True), (106., True)])
def test_lane1_car_must_be_15_faster_than_the_lead(monkeypatch, left_kph, arms):
  rig = Rig(monkeypatch)
  rig.left_car(dist=80., kph=left_kph)  # the default lead travels at 85 km/h
  assert rig.run_until(S.ARMED, 8.0) == arms


@pytest.mark.parametrize("turn_info,dist,blocked", [(2, 1500, True), (4, 1999, True), (1, 2500, False), (-1, 500, False)])
def test_route_maneuver_has_priority(monkeypatch, turn_info, dist, blocked):
  rig = Rig(monkeypatch)
  rig.carrot.xTurnInfo, rig.carrot.xDistToTurn = turn_info, dist
  assert rig.run_until(S.ARMED, 8.0) != blocked


def test_atc_request_blocks_start(rig):
  rig.carrot.atcType = "atc right"
  assert not rig.run_until(S.ARMED, 8.0)


def test_not_in_lane2_does_not_arm(monkeypatch):
  rig = Rig(monkeypatch)
  rig.geometry(LANE2_LINES, (-9.5, 12.0))  # lane 3
  assert not rig.run_until(S.ARMED, 8.0)


# ───────────────────────── lane 1 safety ─────────────────────────

@pytest.mark.parametrize("lane_change_bsd", [0, 1, -1])
def test_left_bsd_always_blocks_signal(monkeypatch, lane_change_bsd):
  rig = Rig(monkeypatch, LaneChangeBsd=lane_change_bsd)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftBlindspot = True
  assert not rig.run_until(S.SIGNAL_LEFT, 3.0)
  assert rig.ovt.state == S.ARMED


def test_bsd_during_signal_cancels_with_cooldown(rig):
  rig.to_signal_left()
  rig.state.leftBlindspot = True
  assert rig.step() == S.IDLE
  assert rig.ovt.cooldown > 9.0
  rig.state.leftBlindspot = False
  assert not rig.run_until(S.ARMED, 9.0)


def test_bsd_before_crossing_aborts_lane_change_even_with_bsd_ignored(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeBsd=-1)
  rig.to_changing_left()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "lane change aborted"
  # an automatic abort does not consume later ATC requests
  assert not rig.helper.bsd_cancelled


@pytest.mark.parametrize("line", [WHITE_SOLID, YELLOW_SOLID, 12, -1])
def test_left_line_must_be_dashed(monkeypatch, line):
  rig = Rig(monkeypatch)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftLaneLine = line
  assert not rig.run_until(S.SIGNAL_LEFT, 3.0)


@pytest.mark.parametrize("line", [WHITE_DASHED, 15])
def test_white_dashed_lines_are_allowed(monkeypatch, line):
  rig = Rig(monkeypatch)
  rig.state.leftLaneLine = line
  assert rig.run_until(S.ARMED, 8.0)
  assert rig.run_until(S.SIGNAL_LEFT, 1.5)


# ───────────────────────── bus-only lane ─────────────────────────

@pytest.mark.parametrize("line", [BLUE_DASHED, BLUE_SOLID])
def test_blue_left_line_is_a_bus_lane_and_never_arms(monkeypatch, line):
  rig = Rig(monkeypatch)
  rig.state.leftLaneLine = line
  assert not rig.run_until(S.ARMED, 10.0)
  assert rig.ovt.bus_lane.active
  assert rig.ovt.lane.lane2_confirmed  # still lane 2: only the bus-only lane 1 is refused
  assert rig.helper.atc_blinker == 0


def test_bus_lane_hold_outlasts_a_flickering_blue_color(rig):
  rig.state.leftLaneLine = BLUE_DASHED
  rig.step()
  rig.state.leftLaneLine = WHITE_DASHED  # the camera color flickers back to white
  assert not rig.run_until(S.ARMED, lane_position.BUS_LANE_HOLD_S - 1.0)
  # The hold ending turns general lane 1 (beside a bus-only lane) into general lane 2: a new lane number is
  # confirmed for lane_number.CONFIRM_S before the start conditions are counted.
  assert rig.run_until(S.ARMED, 1.0 + lane_number.CONFIRM_S + ovt_module.TRIGGER_CONFIRM_S + 1.0)


def test_bus_lane_is_followed_while_the_feature_is_off(monkeypatch):
  rig = Rig(monkeypatch)
  rig.state.navLinkClass = 0  # not on a highway link yet
  rig.state.leftLaneLine = BLUE_DASHED
  rig.step(frames(5.0))
  rig.state.navLinkClass = 1
  rig.state.leftLaneLine = WHITE_DASHED
  assert not rig.run_until(S.ARMED, 10.0)
  assert rig.ovt.bus_lane.active


def test_bus_lane_seen_while_signaling_cancels_before_the_lane_change(rig):
  rig.to_signal_left()
  rig.state.leftLaneLine = BLUE_DASHED
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "bus lane"
  assert rig.ovt.cooldown > 9.0
  assert rig.helper.atc_blinker == 0
  for _ in range(frames(3.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting


def test_blue_boundary_appearing_while_still_before_crossing_cancels_overtake(rig):
  rig.to_changing_left()
  assert rig.helper.bsd_abort_allowed
  rig.probability = 1.0
  rig.state.leftLaneLine = BLUE_DASHED
  rig.step()
  assert rig.ovt.reason == "bus lane"
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0


@pytest.mark.parametrize("conflict", ["exit", "deceleration"])
def test_new_route_or_deceleration_blocks_start_during_signal_grace(rig, conflict):
  rig.to_signal_left()
  if conflict == "exit":
    rig.carrot.xTurnInfo, rig.carrot.xDistToTurn = 4, 1999
  else:
    rig.carrot.desiredSource, rig.carrot.desiredSpeed = "cam", 80
  for _ in range(frames(0.6)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.state == S.IDLE


def test_left_front_gap(monkeypatch):
  near = Rig(monkeypatch)
  near.left_car(dist=30., kph=130.)   # faster, but closer than 1.2 s at 110 km/h (36.7 m)
  assert near.run_until(S.ARMED, 8.0)
  assert not near.run_until(S.SIGNAL_LEFT, 3.0)
  far = Rig(monkeypatch)
  far.left_car(dist=40., kph=130.)
  assert far.run_until(S.ARMED, 8.0)
  assert far.run_until(S.SIGNAL_LEFT, 1.5)


def test_lane1_must_stay_clear_for_one_second(rig):
  assert rig.run_until(S.ARMED, 8.0)
  for _ in range(frames(0.8)):
    assert rig.step() == S.ARMED
  rig.state.leftBlindspot = True
  rig.step()
  rig.state.leftBlindspot = False
  # BSD hold (1 s) + 1 s clear again
  for _ in range(frames(1.8)):
    assert rig.step() == S.ARMED
  assert rig.run_until(S.SIGNAL_LEFT, 0.5)


# ───────────────────────── turn signal ─────────────────────────

def test_lamp_not_lit_within_one_second_cancels(rig):
  rig.lamp_follows_request = False
  rig.to_signal_left()
  assert rig.run_until(S.IDLE, 1.5)
  assert rig.ovt.reason == "lamp not lit"
  assert rig.ovt.cooldown > 8.5


@pytest.mark.parametrize("returning", [False, True])
@pytest.mark.parametrize("feedback_valid,requested_raw,opposite_raw", [
  (False, False, False),  # retained filtered lamp with expired raw feedback
  (True, False, False),   # fresh raw lamp is dark
  (True, False, True),    # opposite side is lit
  (True, True, True),     # hazards are lit
])
def test_only_fresh_unambiguous_lamp_feedback_can_start(rig, returning, feedback_valid, requested_raw, opposite_raw):
  if returning:
    rig.to_passing()
    assert rig.run_until(S.SIGNAL_RIGHT, 8.0)
  else:
    rig.to_signal_left()
  rig.lamp_follows_request = False
  rig.state.leftBlinker = not returning
  rig.state.rightBlinker = returning
  rig.state.blinkerLampFeedbackValid = feedback_valid
  rig.state.leftBlinkerLampRaw, rig.state.rightBlinkerLampRaw = (
    (opposite_raw, requested_raw) if returning else (requested_raw, opposite_raw)
  )
  rig.step()
  assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert not rig.ovt.lamp_confirmed


def test_raw_lamp_feedback_counts(rig):
  rig.lamp_follows_request = False
  rig.state.blinkerLampFeedbackValid = True
  rig.to_signal_left()
  rig.state.leftBlinkerLampRaw = True
  assert rig.run_until(S.CHANGING_LEFT, 4.0)


def test_return_starts_right_after_the_lamp_lights(rig):
  rig.to_passing()
  assert rig.run_until(S.SIGNAL_RIGHT, 15.0)
  signal_frames = 0
  while rig.step() == S.SIGNAL_RIGHT:
    signal_frames += 1
    assert signal_frames < frames(0.5)
  assert rig.ovt.state == S.CHANGING_RIGHT


def test_lane_change_delay_still_sets_the_signal_time(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeDelay=50)  # 5.0 s
  rig.to_signal_left()
  signal_frames = 0
  while rig.step() == S.SIGNAL_LEFT:
    signal_frames += 1
    assert signal_frames < frames(6.0)
  assert signal_frames >= frames(5.0)


def test_need_torque_waits_for_driver_torque(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.to_signal_left()
  assert not rig.run_until(S.CHANGING_LEFT, 5.0)
  assert rig.ovt.state == S.SIGNAL_LEFT
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  assert rig.run_until(S.CHANGING_LEFT, 0.5)


def test_need_torque_gives_up_after_ten_seconds(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.to_signal_left()
  assert rig.run_until(S.IDLE, 14.0)
  assert rig.ovt.reason == "lane change not started"


# ───────────────────────── driver intervention ─────────────────────────

def test_driver_lever_cancels_with_ten_second_cooldown(rig):
  rig.to_signal_left()
  rig.state.leftBlinkerStalkCount = 1
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "driver"
  assert 9.0 < rig.ovt.cooldown <= 10.0
  assert not rig.run_until(S.ARMED, 9.0)


def test_brake_cancels_return_sequence(rig):
  rig.to_passing()
  rig.state.brakePressed = True
  assert rig.step() == S.IDLE
  rig.state.brakePressed = False
  assert not rig.run_until(S.RETURN_WAIT, 15.0)


def test_opposite_steering_cancels_signal(rig):
  rig.to_signal_left()
  rig.state.steeringPressed, rig.state.steeringTorque = True, -1.
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "driver steering"


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_atc_off_cancels(monkeypatch, mode):
  rig = Rig(monkeypatch, AutoTurnControl=mode)
  rig.to_passing()
  MemoryParams.values["AutoTurnControlEnabled"] = False
  assert rig.run_until(S.IDLE, 1.5)
  assert rig.helper.atc_blinker == 0
  assert not rig.run_until(S.RETURN_WAIT, 15.0)


def test_changing_atc_mode_does_not_cancel_overtake(rig):
  rig.to_passing()
  for mode in (0, 1, 3, 2):
    MemoryParams.values["AutoTurnControl"] = mode
    rig.step(frames(1.0))
    assert rig.ovt.state == S.PASSING
  assert rig.run_until(S.RETURN_WAIT, 15.0)


# ───────────────────────── return ─────────────────────────

def test_no_car_measured_behind_waits_60s_then_returns(rig):
  rig.to_passing()
  rig.clear_passed_target()  # e.g. the overtaken car left the highway: nothing is ever measured behind
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_CONFIRM_TIMEOUT_S - 1.0)
  assert rig.ovt.state == S.PASSING and rig.helper.auto_overtake_state == 2
  assert rig.helper.atc_blinker == 0
  assert rig.run_until(S.RETURN_WAIT, 2.0)
  assert rig.ovt.reason == "no car 19 m behind in 60 s"
  # only the 19 m confirmation is waived: the ordinary return checks still run
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)
  assert rig.run_until(S.CHANGING_RIGHT, 1.0)


@pytest.mark.parametrize("block", ["bsd", "front_gap", "slow_car"])
def test_waived_rear_confirmation_keeps_the_other_return_checks(rig, block):
  rig.to_passing()
  rig.clear_passed_target()
  if block == "bsd":
    rig.state.rightBlindspot = True
  elif block == "front_gap":
    rig.right_car(dist=20., kph=110.)
  else:
    rig.right_car(dist=70., kph=80.)
  assert rig.run_until(S.RETURN_WAIT, ovt_module.REAR_CONFIRM_TIMEOUT_S + 1.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 5.0)


@pytest.mark.parametrize("distance", [19.0, 19.5, 19.8])
def test_pass_evidence_at_19m_keeps_the_near_car_block(rig, distance):
  rig.to_passing()
  rig.passed_target(dist=distance)
  assert not rig.run_until(S.RETURN_WAIT, 8.0)
  assert rig.ovt.rear_confirmed
  assert not rig.ovt.passed
  assert rig.helper.atc_blinker == 0
  rig.clear_passed_target()
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_NEAR_HOLD_S - 0.2)
  assert rig.run_until(S.RETURN_WAIT, 0.5)
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


@pytest.mark.parametrize("distance", [19.899999618530273, 20.0])
def test_the_end_of_the_rear_display_is_20m_or_farther(rig, distance):
  # Owner decision: the EV6 display ends at 19.9/20.0 m, and it showed 19.9 at each of the driver's seven logged
  # returns. The hold after the last closer value stays.
  rig.to_passing()
  rig.passed_target(dist=19.8)
  assert not rig.run_until(S.RETURN_WAIT, 8.0)
  rig.passed_target(dist=distance)
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_NEAR_HOLD_S - 0.2)
  assert rig.helper.atc_blinker == 0
  assert rig.run_until(S.RETURN_WAIT, 0.5)
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


def test_a_car_from_far_behind_at_the_display_end_still_blocks_the_return(rig):
  rig.to_passing()
  rig.passed_target()
  assert rig.run_until(S.RETURN_WAIT, 8.0)
  rig.clear_passed_target()
  rig.step(frames(0.6))
  rig.state.rightRearLongDist, rig.state.rightRearLatDist = 19.9, 2.9   # appears there without receding into it
  for _ in range(frames(5.0)):
    assert rig.step() == S.RETURN_WAIT
    assert rig.helper.atc_blinker == 0
  assert rig.ovt.passed and rig.ovt.reason == "right rear car approaching from far"


def test_rear_distance_below_19m_does_not_confirm_pass(rig):
  rig.to_passing()
  rig.passed_target(dist=18.9)
  assert not rig.run_until(S.RETURN_WAIT, 8.0)
  assert not rig.ovt.rear_confirmed
  rig.clear_passed_target()
  assert not rig.run_until(S.RETURN_WAIT, 5.0)


def test_unavailable_rear_data_does_not_spend_the_near_car_hold(rig):
  rig.to_passing()
  rig.passed_target(dist=19.8)
  assert not rig.run_until(S.RETURN_WAIT, 8.0)
  assert rig.ovt.rear_confirmed

  rig.clear_passed_target()
  rig.state.rightRearRadarValid = False
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_NEAR_HOLD_S + 1.0)
  assert rig.ovt.rear_near_hold == ovt_module.REAR_NEAR_HOLD_S
  assert rig.helper.atc_blinker == 0

  rig.state.rightRearRadarValid = True
  rig.state.rightBlindspot = True
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_NEAR_HOLD_S - 0.2)
  assert rig.run_until(S.RETURN_WAIT, 0.5)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)
  assert rig.helper.atc_blinker == 0

  rig.state.rightBlindspot = False
  assert rig.run_until(S.SIGNAL_RIGHT, 2.0)


def test_a_lane2_car_closer_than_20m_still_blocks_after_60s(rig):
  rig.to_passing()
  rig.passed_target(dist=12.)  # a lane-2 car keeps following 12 m behind
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_CONFIRM_TIMEOUT_S + 5.0)
  rig.clear_passed_target()
  assert not rig.run_until(S.RETURN_WAIT, ovt_module.REAR_NEAR_HOLD_S - 0.2)
  assert rig.run_until(S.RETURN_WAIT, 0.5)


def test_rear_wait_restarts_with_each_overtake(rig):
  rig.to_passing()
  rig.clear_passed_target()
  assert rig.run_until(S.RETURN_WAIT, ovt_module.REAR_CONFIRM_TIMEOUT_S + 1.0)
  rig.state.brakePressed = True
  assert rig.step() == S.IDLE
  assert not rig.ovt.rear_waived and not rig.ovt.passed


def test_a_car_following_in_lane1_is_not_the_overtaken_car(rig):
  rig.to_passing()
  rig.passed_target(dist=22., lat=0.4)  # straight behind ego in its own lane
  assert not rig.run_until(S.RETURN_WAIT, 10.0)
  rig.passed_target(dist=22., lat=3.5)
  assert rig.run_until(S.RETURN_WAIT, 1.0)


def test_pass_confirmation_survives_the_display_radar_range_end(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  rig.clear_passed_target()  # the overtaken car fell back beyond the ~25 m display range
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


def test_lane2_car_closer_than_20m_blocks_the_return(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  rig.passed_target(dist=12.)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)
  rig.clear_passed_target()  # it has to stay away for the hold time, then the one second clear check
  assert not rig.run_until(S.SIGNAL_RIGHT, ovt_module.REAR_NEAR_HOLD_S - 0.2)
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


def test_slow_car_in_lane2_keeps_lane1(rig):
  rig.to_passing()
  rig.right_car(dist=70., kph=80.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)
  rig.radar.init('leadsRight', 0)
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


def test_return_slow_car_threshold_is_5_kph_below_the_set_speed(rig):
  # Mode 1 holds the return for a lane-2 car 5 km/h or more below the cruise set speed (was 10, before that 20).
  assert rig.state.vCruise == 110.
  rig.right_car(dist=70., kph=106.)
  assert rig.ovt._return_speed(rig.state, rig.radar) == (True, "lane 2 speed ok")
  rig.right_car(dist=70., kph=105.)
  assert rig.ovt._return_speed(rig.state, rig.radar) == (False, "slow car in lane 2")


def test_new_slow_car_stops_return_before_lamp_confirms(rig):
  rig.to_passing()
  assert rig.run_until(S.SIGNAL_RIGHT, 8.0)
  rig.right_car(dist=70., kph=80.)
  assert rig.step() == S.RETURN_WAIT
  assert rig.ovt.reason == "slow car in lane 2"
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0


@pytest.mark.parametrize("rear_unavailable", [False, True])
def test_rear_clearance_lost_before_crossing_cancels_return(rig, rear_unavailable):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 8.0)
  assert rig.helper.bsd_abort_allowed
  rig.probability = 1.0
  if rear_unavailable:
    rig.state.rightRearRadarValid = False
  else:
    rig.passed_target(dist=12.)
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0
  assert "rear clearance lost" in rig.helper.desireLog
  assert rig.step() == S.RETURN_WAIT


def test_rear_clearance_loss_after_abort_window_keeps_existing_settling(rig):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 8.0)
  rig.probability = 1.0
  rig.model.laneLines[2].y = [0.8] * 33
  rig.step()
  assert not rig.helper.bsd_abort_allowed
  rig.state.rightRearRadarValid = False
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_no_return_timeout_without_reaching_lane1(rig):
  rig.to_changing_left()
  # The model says the maneuver settled, but lane geometry and the OEM line still describe lane 2.
  assert rig.run_until(S.PASSING, 3.0)
  rig.clear_passed_target()
  assert not rig.run_until(S.SIGNAL_RIGHT, ovt_module.REAR_CONFIRM_TIMEOUT_S + 4.0)
  assert rig.ovt.lane1_timer == 0.
  assert not rig.ovt.rear_waived


def test_stale_rear_radar_cannot_authorize_a_timeout_return(rig):
  rig.to_passing()
  rig.clear_passed_target()
  rig.state.rightRearRadarValid = False
  assert not rig.run_until(S.SIGNAL_RIGHT, ovt_module.REAR_CONFIRM_TIMEOUT_S + 4.0)
  assert not rig.ovt.passed
  assert rig.helper.atc_blinker == 0
  rig.state.rightRearRadarValid = True
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)


def test_right_bsd_blocks_return(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  rig.state.rightBlindspot = True
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)


def test_blocked_return_signal_goes_back_to_return_wait(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert rig.run_until(S.SIGNAL_RIGHT, 1.5)
  rig.state.rightBlindspot = True
  assert rig.step() == S.RETURN_WAIT
  assert rig.helper.auto_overtake_state == 3
  rig.state.rightBlindspot = False
  # retry after the ten second holdoff, still from lane 1
  assert not rig.run_until(S.SIGNAL_RIGHT, 9.0)
  assert rig.run_until(S.SIGNAL_RIGHT, 2.5)


def test_atc_exit_takes_over_in_lane1(rig):
  rig.to_passing()
  rig.carrot.atcType = "atc right"
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "ATC exit has priority"


def test_atc_left_request_holds_return(rig):
  rig.to_passing()
  rig.carrot.atcType = "fork left"
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)


def test_minimum_five_seconds_in_lane1(monkeypatch):
  rig = Rig(monkeypatch)
  rig.lead(dist=30., kph=62.)   # minimum dwell still applies after measured rear clearance
  rig.to_passing()
  rig.passed_target()
  passing_frames = 0
  while rig.step() == S.PASSING:
    passing_frames += 1
  assert passing_frames >= frames(5.0) - 2
  assert rig.ovt.state == S.RETURN_WAIT


# ───────────────────────── ATC left lane change still needs torque ─────────────────────────

def _atc_left_pre(monkeypatch, need_torque):
  rig = Rig(monkeypatch, AutoOvertake=0, LaneChangeNeedTorque=need_torque)
  rig.step(frames(5.5))  # lane-change params are first read after five seconds
  rig.carrot.atcType = "atc left"
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  # a dashed left line appearing is the ATC start edge for an existing lane
  rig.state.leftLaneLine = WHITE_SOLID
  rig.step()
  rig.state.leftLaneLine = WHITE_DASHED
  return rig


@pytest.mark.parametrize("need_torque", [0, 1])
def test_atc_left_lane_change_always_needs_torque(monkeypatch, need_torque):
  rig = _atc_left_pre(monkeypatch, need_torque)
  rig.step(frames(2.0))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_overtake_starts_without_torque_when_need_torque_is_zero(rig):
  # LaneChangeNeedTorque 0 (default in Rig): the automatic overtake does not wait for torque
  rig.to_changing_left()
  assert not rig.state.steeringPressed
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_return_waits_for_torque_when_need_torque_is_one(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.to_signal_left()
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  assert rig.run_until(S.CHANGING_LEFT, 4.0)
  rig.state.steeringPressed, rig.state.steeringTorque = False, 0.
  rig.geometry(LANE1_LINES, LANE1_EDGES)
  rig.state.leftLaneLine = YELLOW_SOLID
  rig.lead(status=False)
  assert rig.run_until(S.PASSING, 3.0)
  rig.passed_target()
  assert rig.run_until(S.SIGNAL_RIGHT, 17.0)
  assert not rig.run_until(S.CHANGING_RIGHT, 5.0)
  rig.state.steeringPressed, rig.state.steeringTorque = True, -1.
  assert rig.run_until(S.CHANGING_RIGHT, 0.5)


def test_display_mapping():
  assert [ovt_module.DISPLAY[state] for state in S] == [0, 1, 2, 2, 2, 3, 3, 3]


# ───────────────────────── FSM ownership / cancellation regression ─────────────────────────

@pytest.mark.parametrize("cause", ["setting", "invalid_inputs", "navigation", "driver", "brake"])
def test_auto_start_cancels_before_crossing_and_clears_lamp(rig, cause):
  rig.to_changing_left()
  rig.probability = 1.0
  assert rig.helper.lane_change_overtake_request and rig.helper.bsd_abort_allowed
  if cause == "setting":
    MemoryParams.values["AutoOvertake"] = 0
  elif cause == "invalid_inputs":
    rig.overtake_inputs_valid = False
  elif cause == "navigation":
    rig.state.navDataValid = False
  elif cause == "driver":
    rig.state.leftBlinkerStalkCount += 1
  else:
    rig.state.brakePressed = True
  for _ in range(frames(1.0) + 1):
    rig.step()
    if rig.helper.lane_change_state == LCS.off:
      break
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.desire == log.Desire.none
  assert rig.helper.atc_blinker == 0
  assert not rig.helper.lane_change_overtake_request
  assert not rig.helper.bsd_cancelled and not rig.helper.bsd_stalk_cancelled


def test_auto_reset_keeps_live_bsd_priority_with_bsd_ignore(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeBsd=-1)
  rig.to_changing_left()
  rig.overtake_inputs_valid = False  # resetting the policy also resets its BSD hold history
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert "BSD" in rig.helper.desireLog
  assert rig.helper.atc_blinker == 0
  assert not rig.helper.bsd_cancelled


def test_auto_exception_during_start_aborts_before_crossing(rig, monkeypatch, capsys):
  rig.to_changing_left()

  def broken(*args, **kwargs):
    raise RuntimeError("during automatic lane change")
  monkeypatch.setattr(rig.ovt, "update", broken)
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.desire == log.Desire.none
  assert rig.helper.atc_blinker == 0
  assert rig.helper.auto_overtake.state == S.IDLE
  assert not rig.helper.bsd_cancelled
  assert "RuntimeError: during automatic lane change" in capsys.readouterr().err


def test_auto_cancel_after_early_window_keeps_existing_settling_path(rig):
  rig.to_changing_left()
  rig.probability = 1.0
  # The reliable abort window closes at <=1m and must never reopen for this maneuver.
  rig.model.laneLines[1].y = [-0.8] * 33
  rig.step()
  assert not rig.helper.bsd_abort_allowed
  rig.overtake_inputs_valid = False
  rig.step()
  assert rig.helper.auto_overtake.state == S.IDLE
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.lane_change_overtake_request
  assert rig.helper.lane_change_direction == log.LaneChangeDirection.left
  assert rig.helper.atc_blinker == 0
  # A newly recognized farther line is not permission to force an abrupt handback.
  rig.model.laneLines[1].y = [-1.75] * 33
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.bsd_abort_allowed
  rig.probability = 0.0
  for _ in range(frames(3.0)):
    rig.step()
    if rig.helper.lane_change_state == LCS.off:
      break
  assert rig.helper.lane_change_state == LCS.off
  assert not rig.helper.lane_change_overtake_request
  assert rig.helper.atc_blinker == 0


def test_auto_bsd_abort_clears_same_frame_lamp(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeBsd=-1)
  rig.to_changing_left()
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0
  assert rig.helper.auto_overtake.request == rig.helper.auto_overtake.lamp == 0
  assert not rig.helper.bsd_cancelled


def test_return_bsd_abort_does_not_consume_later_atc(rig):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 17.0)
  rig.state.rightBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0
  assert rig.step() == S.RETURN_WAIT
  assert not rig.helper.bsd_cancelled and not rig.helper.bsd_stalk_cancelled


def test_overtake_requires_explicit_subscription_validity(rig):
  # Existing callers that do not provide the new keyword remain compatible and cannot arm autonomous passing.
  for _ in range(frames(10.0)):
    rig.clock_ns += 50_000_000
    rig.model.timestampEof = rig.clock_ns
    rig.helper.update(rig.state, rig.model, rig.active, rig.probability, rig.carrot, rig.radar)
  assert rig.helper.auto_overtake.state == S.IDLE
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0


def test_manual_one_touch_is_unchanged_without_overtake_input_validity(monkeypatch):
  rig = Rig(monkeypatch, AutoOvertake=0, LaneChangeBsd=-1)
  rig.overtake_inputs_valid = False
  rig.step(frames(5.5))
  rig.lamp_follows_request = False
  rig.state.leftBlinker = rig.state.leftBlinkerLampRaw = True
  rig.state.leftBlindspot = True  # the driver's existing BSD-ignore setting remains its own policy
  rig.state.leftBlinkerStalkCount += 1
  rig.state.blinkerLever = 1
  for _ in range(frames(0.5)):
    rig.step()
    if rig.helper.lane_change_state == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.lane_change_overtake_request


def test_existing_atc_torque_policy_ignores_overtake_validity(monkeypatch):
  rig = _atc_left_pre(monkeypatch, 0)
  rig.overtake_inputs_valid = False
  rig.step(frames(1.0))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.lane_change_overtake_request


# ───────────────────────── EV6 BSD receipt validity ─────────────────────────

def _monitor_bsd(rig):
  rig.state.bsdDataMonitorAvailable = True
  rig.state.leftBsdStockValid = rig.state.leftBsdCornerValid = True
  rig.state.rightBsdStockValid = rig.state.rightBsdCornerValid = True


@pytest.mark.parametrize("missing_field", ("leftBsdStockValid", "leftBsdCornerValid"))
def test_left_overtake_waits_for_both_left_bsd_sources(rig, missing_field):
  _monitor_bsd(rig)
  setattr(rig.state, missing_field, False)
  # A separate outage on the right does not prevent a left maneuver.
  rig.state.rightBsdStockValid = rig.state.rightBsdCornerValid = False
  assert rig.run_until(S.ARMED, 8.0)
  assert not rig.run_until(S.SIGNAL_LEFT, 2.0)
  assert rig.ovt.reason == "left BSD data unavailable"
  assert rig.helper.atc_blinker == 0
  setattr(rig.state, missing_field, True)
  assert rig.run_until(S.SIGNAL_LEFT, 1.5)


@pytest.mark.parametrize("missing_field", ("rightBsdStockValid", "rightBsdCornerValid"))
def test_return_waits_for_both_right_bsd_sources(rig, missing_field):
  _monitor_bsd(rig)
  rig.to_passing()
  setattr(rig.state, missing_field, False)
  # Valid right-rear clearance is necessary but cannot substitute for side BSD sources.
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 2.0)
  assert rig.ovt.passed and rig.ovt.reason == "right BSD data unavailable"
  assert rig.helper.atc_blinker == 0
  rig.state.leftBsdStockValid = rig.state.leftBsdCornerValid = False
  setattr(rig.state, missing_field, True)
  # After the data gap a saturated rear value has no receding history: it may be a car approaching from far behind.
  assert not rig.run_until(S.SIGNAL_RIGHT, 2.0)
  assert rig.ovt.reason == "right rear car approaching from far"
  rig.clear_passed_target()  # the passed car has left the display
  assert rig.run_until(S.SIGNAL_RIGHT, 2.5)


@pytest.mark.parametrize("direction", ("left", "right"))
@pytest.mark.parametrize("early", (True, False))
def test_lost_target_bsd_data_uses_overtake_abort_window(rig, direction, early):
  _monitor_bsd(rig)
  if direction == "left":
    rig.to_changing_left()
  else:
    rig.to_passing()
    assert rig.run_until(S.CHANGING_RIGHT, 8.0)
  assert rig.helper.bsd_abort_allowed
  rig.probability = 1.0
  if not early:
    line = 1 if direction == "left" else 2
    rig.model.laneLines[line].y = [-0.8 if direction == "left" else 0.8] * 33
    rig.step()
    assert not rig.helper.bsd_abort_allowed
  setattr(rig.state, f"{direction}BsdStockValid", False)
  rig.step()
  if early:
    assert rig.helper.lane_change_state == LCS.off
    assert rig.helper.atc_blinker == 0
    assert "BSD data lost before crossing" in rig.helper.desireLog
    assert rig.step() == (S.IDLE if direction == "left" else S.RETURN_WAIT)
  else:
    assert rig.helper.lane_change_state == LCS.laneChangeStarting
    rig.probability = 0.0
    assert rig.run_until(S.PASSING if direction == "left" else S.IDLE, 3.0)


def _atc_right_pre(monkeypatch):
  rig = Rig(monkeypatch, AutoOvertake=0)
  _monitor_bsd(rig)
  rig.step(frames(5.5))
  rig.carrot.atcType = "atc right"
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.state.rightLaneLine = WHITE_SOLID
  rig.step()
  rig.state.rightLaneLine = WHITE_DASHED
  return rig


def _atc_right_starts_after_the_admission(rig, dashed_frames_before=0):
  # Right ATC across a white dashed line without torque starts only after the dashed-line admission has been
  # clear for ADMISSION_CONFIRM_FRAMES (atc_admission.py), not on the trigger frame, and only once no solid reading
  # has been seen on that side for ATC_SOLID_HOLD_FRAMES (atc_line_hold.py). _atc_right_pre's solid reading is the
  # frame before the dashed edge; dashed_frames_before: dashed frames the test already stepped since then.
  start = max(ADMISSION_CONFIRM_FRAMES, ATC_SOLID_HOLD_FRAMES - dashed_frames_before)
  for _ in range(start - 1):
    rig.step()
    assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("missing_field", ("rightBsdStockValid", "rightBsdCornerValid"))
def test_atc_waits_for_target_side_data_and_retries_the_same_request(monkeypatch, missing_field):
  rig = _atc_right_pre(monkeypatch)
  rig.state.leftBsdStockValid = rig.state.leftBsdCornerValid = False
  setattr(rig.state, missing_field, False)
  rig.step(10)  # The dashed-line edge occurred while data were unavailable.
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.desireLog == "ATC: right BSD data unavailable"
  setattr(rig.state, missing_field, True)
  _atc_right_starts_after_the_admission(rig, dashed_frames_before=10)
  assert rig.helper.lane_change_atc_request


@pytest.mark.parametrize(("received", "valid", "expected"), (
  (0.0, True, False),
  (99.89, True, False),
  (99.9, True, False),
  (99.91, False, False),
  (100.01, True, False),
  (99.91, True, True),
  (100.0, True, True),
))
def test_bsd_car_state_transport_validity(received, valid, expected):
  sm = SimpleNamespace(recv_time={"carState": received}, all_valid=lambda services: valid)
  assert car_state_receipt_fresh(sm, 100.0) == expected


def test_atc_does_not_start_from_cached_car_state(monkeypatch):
  rig = _atc_right_pre(monkeypatch)
  rig.bsd_car_state_fresh = False
  rig.step(10)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.desireLog == "ATC: right BSD data unavailable"
  rig.bsd_car_state_fresh = True
  _atc_right_starts_after_the_admission(rig, dashed_frames_before=10)


def test_atc_bsd_data_recovery_does_not_override_a_solid_line(monkeypatch):
  rig = _atc_right_pre(monkeypatch)
  rig.state.rightBsdStockValid = False
  rig.step(10)
  rig.state.rightLaneLine = WHITE_SOLID
  rig.state.rightBsdStockValid = True
  rig.step(10)
  assert rig.helper.lane_change_state == LCS.preLaneChange


@pytest.mark.parametrize("early", (True, False))
@pytest.mark.parametrize("cause", ("corner_data", "car_state_transport"))
def test_atc_target_bsd_data_loss_uses_existing_crossing_window(monkeypatch, early, cause):
  rig = _atc_right_pre(monkeypatch)
  rig.probability = 1.0
  _atc_right_starts_after_the_admission(rig)
  assert rig.helper.lane_change_atc_request
  if not early:
    rig.model.laneLines[2].y = [0.8] * 33
    rig.step()
    assert not rig.helper.bsd_abort_allowed
  if cause == "corner_data":
    rig.state.rightBsdCornerValid = False
  else:
    rig.bsd_car_state_fresh = False
  rig.step()
  if early:
    assert rig.helper.lane_change_state == LCS.off
    assert rig.helper.atc_blinker == 0
    assert rig.helper.desireLog == "ATC BSD data lost before crossing"
    rig.state.rightBsdCornerValid = rig.bsd_car_state_fresh = True
    rig.step()
    assert rig.helper.lane_change_state == LCS.off
  else:
    assert rig.helper.lane_change_state == LCS.laneChangeStarting
    rig.probability = 0.0
    rig.step(frames(2.5))
    assert rig.helper.lane_change_state == LCS.preLaneChange


def test_driver_one_touch_still_starts_when_bsd_data_are_unavailable(monkeypatch):
  rig = Rig(monkeypatch, AutoOvertake=0)
  _monitor_bsd(rig)
  rig.state.leftBsdStockValid = rig.state.leftBsdCornerValid = False
  rig.bsd_car_state_fresh = False
  rig.step(frames(5.5))
  rig.lamp_follows_request = False
  rig.state.leftBlinker = rig.state.leftBlinkerLampRaw = True
  rig.state.leftBlinkerStalkCount += 1
  rig.state.blinkerLever = 1
  rig.probability = 1.0
  rig.step()
  rig.state.blinkerLever = 0
  rig.step(3)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.lane_change_driver_request and not rig.helper.lane_change_atc_request


# ───────────────────────── execution limit vs. EV6 flash window ─────────────────────────
# The FSM's execution limit is the shared LANE_CHANGE_TIME_MAX (10 s). The removed 3.5 s
# value (0.7 s lamp period x 5 flashes) must not end an overtake or return that is still
# progressing, and a timeout must not restart the same request.
OLD_FLASH_WINDOW_S = 0.7 * 5


def _hold_change(rig, seconds):
  """The model keeps changing lanes until the FSM execution timer reaches `seconds`."""
  rig.probability = 0.5
  while rig.helper.lane_change_timer < seconds - 1e-9:
    rig.step()
    assert rig.helper.lane_change_state == LCS.laneChangeStarting, f"ended after {rig.helper.lane_change_timer:.2f} s"


def _run_into_timeout(rig):
  """Hold the model until the FSM times out; return the execution time it had reached."""
  rig.probability = 0.5
  while True:
    before = rig.helper.lane_change_timer
    rig.step()
    if rig.helper.lane_change_state != LCS.laneChangeStarting:
      return before


@pytest.mark.parametrize("hold_s", (3.45, 3.55, 5.0, 8.8))
def test_overtake_change_longer_than_old_flash_window_reaches_lane1(rig, hold_s):
  rig.to_changing_left()
  _hold_change(rig, hold_s)
  assert rig.ovt.state == S.CHANGING_LEFT
  assert rig.helper.atc_blinker == 1
  rig.probability = 0.
  rig.geometry(LANE1_LINES, LANE1_EDGES)
  rig.state.leftLaneLine = YELLOW_SOLID
  rig.lead(status=False)
  assert rig.run_until(S.PASSING, 3.0)
  assert rig.ovt.reason == "passing"
  assert rig.helper.lane_change_state == LCS.off


@pytest.mark.parametrize("hold_s", (3.45, 3.55, 5.0, 8.8))
def test_return_change_longer_than_old_flash_window_reaches_lane2(rig, hold_s):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 15.0)
  _hold_change(rig, hold_s)
  assert rig.ovt.state == S.CHANGING_RIGHT
  assert rig.helper.atc_blinker == 2
  rig.probability = 0.
  rig.geometry(LANE2_LINES, LANE2_EDGES)
  rig.state.leftLaneLine = WHITE_DASHED
  assert rig.run_until(S.IDLE, 3.0)
  assert rig.ovt.reason == "returned"


def test_overtake_change_past_ten_seconds_aborts_once_without_restart(rig):
  rig.to_changing_left()
  limit = LANE_CHANGE_TIME_MAX
  reached = _run_into_timeout(rig)
  assert limit < reached <= limit + DT + 1e-6
  assert rig.helper.lane_change_state == LCS.off
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "lane change aborted"
  assert rig.ovt.cooldown > 9.0
  for _ in range(frames(9.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.lane_change_state == LCS.off
    assert rig.helper.atc_blinker == 0


def test_return_change_past_ten_seconds_waits_for_a_new_return(rig):
  rig.to_passing()
  assert rig.run_until(S.CHANGING_RIGHT, 15.0)
  limit = LANE_CHANGE_TIME_MAX
  reached = _run_into_timeout(rig)
  assert limit < reached <= limit + DT + 1e-6
  assert rig.helper.lane_change_state == LCS.off
  assert rig.step() == S.RETURN_WAIT
  assert rig.ovt.reason == "return aborted"
  assert rig.ovt.retry_holdoff > 9.0
  # The existing retry holdoff applies: no new return request (lamp/FSM) meanwhile.
  for _ in range(frames(9.0)):
    assert rig.step() == S.RETURN_WAIT
    assert rig.helper.lane_change_state == LCS.off
    assert rig.helper.atc_blinker == 0


def test_overtake_bsd_before_crossing_still_aborts_after_old_flash_window(rig):
  rig.to_changing_left()
  _hold_change(rig, 4.0)
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.desireLog == "OVT BSD: lane change canceled before crossing"
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "lane change aborted"


@pytest.mark.parametrize("returning", (False, True))
def test_driver_steering_against_a_long_change_still_cancels(rig, returning):
  if returning:
    rig.to_passing()
    assert rig.run_until(S.CHANGING_RIGHT, 15.0)
  else:
    rig.to_changing_left()
  _hold_change(rig, 4.0)
  rig.state.steeringPressed, rig.state.steeringTorque = True, (1. if returning else -1.)
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "driver steering"
  assert rig.helper.lane_change_state == LCS.off
  rig.state.steeringPressed, rig.state.steeringTorque = False, 0.
  for _ in range(frames(3.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.lane_change_state == LCS.off


def test_overtake_torque_wait_is_not_execution_time(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.to_signal_left()
  assert not rig.run_until(S.CHANGING_LEFT, 9.0)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_timer == 0.
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  assert rig.run_until(S.CHANGING_LEFT, 0.5)
  rig.state.steeringPressed, rig.state.steeringTorque = False, 0.
  _hold_change(rig, 5.0)
  rig.probability = 0.
  rig.geometry(LANE1_LINES, LANE1_EDGES)
  rig.state.leftLaneLine = YELLOW_SOLID
  rig.lead(status=False)
  assert rig.run_until(S.PASSING, 3.0)


def test_fast_overtake_and_return_are_independent_of_the_execution_limit(monkeypatch):
  traces = []
  for limit in (OLD_FLASH_WINDOW_S, 10.0):
    monkeypatch.setattr(desire_helper, 'LANE_CHANGE_TIME_MAX', limit)
    rig = Rig(monkeypatch)
    trace, longest = [], [0.]
    update = rig.helper.update

    def traced(*args, rig=rig, trace=trace, longest=longest, update=update, **kwargs):
      update(*args, **kwargs)
      longest[0] = max(longest[0], rig.helper.lane_change_timer)
      trace.append((int(rig.ovt.state), int(rig.helper.lane_change_state), rig.helper.atc_blinker,
                    int(rig.helper.desire), rig.ovt.reason, rig.helper.desireLog))
    rig.helper.update = traced
    rig.to_passing()
    assert rig.run_until(S.CHANGING_RIGHT, 15.0)
    rig.geometry(LANE2_LINES, LANE2_EDGES)
    rig.state.leftLaneLine = WHITE_DASHED
    assert rig.run_until(S.IDLE, 3.0)
    assert longest[0] < OLD_FLASH_WINDOW_S
    traces.append(trace)
  assert traces[0] == traces[1]
