"""Data validity and measured rear clearance (display corner radar) for automatic overtaking."""
import math
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import (REAR_CONFIRM_TIMEOUT_S, REAR_NEAR_HOLD_S, AutoOvertake,
                                                                       OvertakeSession, OvertakeState)
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import BusLane, LaneLayout
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import LANE1_LINE_CONFIRM_S


@pytest.fixture
def inputs():
  cs = car.CarState.new_message(canValid=True, vEgo=110. / 3.6, vCruise=110., gearShifter='drive',
                                navLinkClass=1, navDataValid=True, leftLaneLine=10, rightLaneLine=10,
                                rightRearRadarValid=True, laneLineInfoValid=True)
  md = log.ModelDataV2.new_message()
  md.init('laneLines', 4)
  md.init('roadEdges', 2)
  md.laneLineProbs = [.95] * 4
  for line, y in zip(md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
    line.y = [y] * 33
  for edge, y in zip(md.roadEdges, (-6.25, 12.), strict=True):
    edge.y = [y] * 33
  radar = log.RadarState.new_message()
  radar.leadOne.status = radar.leadOne.radar = True
  radar.leadOne.dRel = 60.
  radar.leadOne.vLead = 85. / 3.6
  radar.leadOne.radarTrackId = 7
  return SimpleNamespace(cs=cs, md=md, radar=radar, carrot=custom.CarrotMan.new_message())


def tick(policy, data, count=1):
  for _ in range(count):
    policy.update(carstate=data.cs, modeldata=data.md, radarState=data.radar, carrotMan=data.carrot,
                  lateral_active=True, enabled=True, need_torque=0, lane_change_delay=0., driver_lever=False,
                  fsm_state=log.LaneChangeState.off, fsm_direction=log.LaneChangeDirection.none)


def lane1_session(policy, state):
  """The policy in a lane-1 state of an overtake that started in general lane 2 = physical 2, no bus-only lane."""
  policy.session = OvertakeSession(2, 2, LaneLayout(BusLane.ABSENT, 0, 0))
  policy._set_state(state)
  return policy


def observed_rear(data, *, distance=22., lateral=3.5):
  """Display corner radar, rear right (carState): the only source of a car behind ego."""
  data.radar.leadOne.status = False
  data.cs.rightRearLongDist, data.cs.rightRearLatDist = distance, lateral


def receded_rear(policy, data, *, distance=22., lateral=3.5):
  """A passed lane-2 car recedes smoothly into the EV6 display's 19.9/20.0 m saturation (rear_side.RearSideMonitor);
  a saturated value without that history is a car approaching from far behind. Ticks past the 2 s near hold."""
  for d in (17.6, 18.2, 18.8, 19.4, 19.8):
    observed_rear(data, distance=d, lateral=lateral)
    tick(policy, data)
  observed_rear(data, distance=distance, lateral=lateral)
  tick(policy, data, int(REAR_NEAR_HOLD_S / DT_MDL) + 2)


@pytest.mark.parametrize('speed', [math.nan, math.inf, -math.inf])
def test_invalid_measured_lead_speed_cannot_start_overtake(inputs, speed):
  policy = AutoOvertake()
  inputs.radar.leadOne.vLead = speed
  for _ in range(200):
    tick(policy, inputs)
    assert policy.state == OvertakeState.IDLE
    assert policy.request == policy.lamp == BLINKER_NONE


@pytest.mark.parametrize('error', ['canError', 'radarFault', 'wrongConfig', 'radarUnavailableTemporary'])
def test_radar_error_blocks_admission_and_cancels_active_policy(inputs, error):
  policy = AutoOvertake()
  setattr(inputs.radar.radarErrors, error, True)
  tick(policy, inputs, 200)
  assert policy.state == OvertakeState.IDLE and not policy.trigger_timer
  setattr(inputs.radar.radarErrors, error, False)
  policy._set_state(OvertakeState.SIGNAL_LEFT)
  setattr(inputs.radar.radarErrors, error, True)
  tick(policy, inputs)
  assert policy.state == OvertakeState.IDLE and policy.cooldown > 0.
  assert policy.request == policy.lamp == BLINKER_NONE and not policy.start_allowed


def test_invalid_vehicle_can_blocks_admission_and_cancels_active_policy(inputs):
  policy = AutoOvertake()
  inputs.cs.canValid = False
  tick(policy, inputs, 200)
  assert policy.state == OvertakeState.IDLE and not policy.trigger_timer
  policy._set_state(OvertakeState.SIGNAL_RIGHT)
  tick(policy, inputs)
  assert policy.state == OvertakeState.IDLE and policy.cooldown > 0.
  assert policy.request == policy.lamp == BLINKER_NONE


def test_no_rear_observation_never_marks_passed(inputs):
  policy = AutoOvertake()
  inputs.radar.leadOne.status = False
  for _ in range(1000):
    policy._track_rear(inputs.cs)
    assert not policy.passed


@pytest.mark.parametrize('distance,lateral', [
  (math.nan, 3.5), (math.inf, 3.5), (22., math.nan), (0., 3.5), (0.1, 3.5),
  (22., 0.), (22., 1.79), (22., 5.41),   # own lane / two lanes over
])
def test_invalid_or_wrong_lane_rear_observation_cannot_mark_passed(inputs, distance, lateral):
  policy = AutoOvertake()
  observed_rear(inputs, distance=distance, lateral=lateral)
  for _ in range(100):
    policy._track_rear(inputs.cs)
  assert not policy.passed and not policy.rear_confirmed


@pytest.mark.parametrize('distance,expected', [(19.8, False), (19.899999618530273, True), (20., True), (25.5, True)])
def test_measured_right_rear_clearance_is_the_display_end(inputs, distance, expected):
  policy = AutoOvertake()
  observed_rear(inputs, distance=distance)
  policy._track_rear(inputs.cs)
  assert policy.passed is expected


def test_no_track_id_is_needed(inputs):
  policy = AutoOvertake()
  inputs.radar.leadOne.radarTrackId = 7
  observed_rear(inputs)   # a different (or unknown) vehicle id must not matter
  policy._track_rear(inputs.cs)
  assert policy.passed


def test_confirmation_is_kept_when_the_car_leaves_the_display_range(inputs):
  policy = AutoOvertake()
  observed_rear(inputs, distance=24.)
  policy._track_rear(inputs.cs)
  observed_rear(inputs, distance=0.)
  for _ in range(100):
    policy._track_rear(inputs.cs)
    assert policy.passed


def test_a_closer_lane2_car_blocks_until_the_hold_ends(inputs):
  policy = AutoOvertake()
  observed_rear(inputs, distance=22.)
  policy._track_rear(inputs.cs)
  assert policy.passed
  observed_rear(inputs, distance=12.)
  policy._track_rear(inputs.cs)
  assert not policy.passed
  observed_rear(inputs, distance=0.)
  hold_frames = round(REAR_NEAR_HOLD_S / DT_MDL)
  for _ in range(hold_frames - 1):
    policy._track_rear(inputs.cs)
    assert not policy.passed
  policy._track_rear(inputs.cs)
  policy._track_rear(inputs.cs)
  assert policy.passed


def test_a_closer_car_alone_never_confirms(inputs):
  policy = AutoOvertake()
  observed_rear(inputs, distance=12.)
  policy._track_rear(inputs.cs)
  observed_rear(inputs, distance=0.)
  for _ in range(200):
    policy._track_rear(inputs.cs)
    assert not policy.passed


@pytest.mark.parametrize('state', [OvertakeState.RETURN_WAIT, OvertakeState.SIGNAL_RIGHT])
def test_unconfirmed_rear_never_requests_a_right_return(inputs, state):
  inputs.cs.leftLaneLine = 21  # OEM left boundary for lane 1
  policy = AutoOvertake()
  inputs.radar.leadOne.status = False
  lane1_session(policy, state)
  tick(policy, inputs)
  assert policy.state == OvertakeState.RETURN_WAIT
  assert policy.request == policy.lamp == BLINKER_NONE and not policy.start_allowed


def test_return_signal_requires_rear_clearance_each_frame(inputs):
  inputs.cs.leftLaneLine = 21  # OEM left boundary for lane 1
  policy = AutoOvertake()
  receded_rear(policy, inputs)
  lane1_session(policy, OvertakeState.RETURN_WAIT)
  tick(policy, inputs, 20)
  assert policy.state == OvertakeState.SIGNAL_RIGHT
  assert policy.request == policy.lamp == BLINKER_RIGHT
  observed_rear(inputs, distance=10.)  # a lane-2 car is now closer than the original length + margin
  tick(policy, inputs)
  assert policy.state == OvertakeState.RETURN_WAIT
  assert policy.request == policy.lamp == BLINKER_NONE


def test_reaching_lane1_clears_earlier_rear_evidence(inputs):
  policy = AutoOvertake()
  observed_rear(inputs)
  policy._track_rear(inputs.cs)
  assert policy.rear_confirmed
  lane1_session(policy, OvertakeState.CHANGING_LEFT)
  policy.seen_finishing = True
  observed_rear(inputs, distance=0.)
  tick(policy, inputs)   # the FSM reports off after finishing: the lane change is done
  assert policy.state == OvertakeState.PASSING
  assert not policy.rear_confirmed and not policy.passed


def _passing_policy(inputs):
  inputs.cs.leftLaneLine = 21  # OEM left boundary for lane 1
  policy = AutoOvertake()
  inputs.radar.leadOne.status = False
  tick(policy, inputs, round(LANE1_LINE_CONFIRM_S / DT_MDL))  # an OEM lane 1 boundary counts once seen this long
  return lane1_session(policy, OvertakeState.PASSING)


def test_no_rear_observation_waives_the_confirmation_only_after_60s(inputs):
  policy = _passing_policy(inputs)
  frames_60s = round(REAR_CONFIRM_TIMEOUT_S / DT_MDL)
  tick(policy, inputs, frames_60s - 2)
  assert policy.state == OvertakeState.PASSING and not policy.passed and not policy.rear_waived
  tick(policy, inputs, 3)
  assert policy.rear_waived and policy.passed
  assert policy.state == OvertakeState.RETURN_WAIT
  assert policy.request == policy.lamp == BLINKER_NONE


def test_a_measured_confirmation_is_not_replaced_by_the_waiver(inputs):
  policy = _passing_policy(inputs)
  observed_rear(inputs, distance=22.)
  tick(policy, inputs)
  observed_rear(inputs, distance=0.)
  tick(policy, inputs, round(REAR_CONFIRM_TIMEOUT_S / DT_MDL) + 5)
  assert policy.rear_confirmed and not policy.rear_waived


def test_the_waiver_does_not_clear_a_closer_lane2_car(inputs):
  policy = _passing_policy(inputs)
  tick(policy, inputs, round(REAR_CONFIRM_TIMEOUT_S / DT_MDL) + 5)
  assert policy.rear_waived
  policy._set_state(OvertakeState.RETURN_WAIT)
  observed_rear(inputs, distance=12.)
  tick(policy, inputs, 40)
  assert policy.state == OvertakeState.RETURN_WAIT and not policy.passed
  assert policy.request == policy.lamp == BLINKER_NONE



def test_prior_confirmation_requires_current_radar_receipt(inputs):
  policy = AutoOvertake()
  observed_rear(inputs)
  policy._track_rear(inputs.cs)
  assert policy.rear_confirmed and policy.passed
  inputs.cs.rightRearRadarValid = False
  policy._track_rear(inputs.cs)
  assert not policy.passed
  assert policy.rear_confirmed
  observed_rear(inputs, distance=0., lateral=0.)
  inputs.cs.rightRearRadarValid = True
  policy._track_rear(inputs.cs)
  assert policy.passed
