"""Data validity and observed rear-target clearance for automatic overtaking."""
import math
from types import SimpleNamespace

import pytest

from cereal import car, custom, log
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AutoOvertake, OvertakeState
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE, BLINKER_RIGHT


@pytest.fixture
def inputs():
  cs = car.CarState.new_message(canValid=True, vEgo=110. / 3.6, vCruise=110., gearShifter='drive',
                                navLinkClass=1, navDataValid=True, leftLaneLine=10, rightLaneLine=10)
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


def observed_target(data, *, distance=-25., path=-3.5, status=True, radar=True, identity=7, speed=85. / 3.6):
  data.radar.leadOne.status = False
  lead = data.radar.init('leadsRight', 1)[0]
  lead.status, lead.radar, lead.dRel, lead.dPath, lead.radarTrackId, lead.vLead = status, radar, distance, path, identity, speed
  return lead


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


def test_lost_target_does_not_become_passed_by_constant_speed_integration(inputs):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  inputs.radar.leadOne.status = False
  for _ in range(1000):
    policy._track_target(inputs.radar)
    assert not policy.passed


@pytest.mark.parametrize('changes', [
  {'status': False}, {'radar': False}, {'identity': 8}, {'speed': math.nan}, {'distance': math.nan},
  {'path': math.nan}, {'path': 3.5}, {'path': 0.}, {'distance': -19.9},
])
def test_invalid_unidentified_or_insufficient_rear_observation_cannot_mark_passed(inputs, changes):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  observed_target(inputs, **changes)
  policy._track_target(inputs.radar)
  assert not policy.passed


@pytest.mark.parametrize('distance,expected', [(-19.99, False), (-20., True), (-25., True)])
def test_measured_right_rear_clearance_keeps_original_length_and_margin(inputs, distance, expected):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  observed_target(inputs, distance=distance)
  policy._track_target(inputs.radar)
  assert policy.passed is expected


def test_previous_passed_confirmation_is_not_sticky_after_target_loss(inputs):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  rear = observed_target(inputs)
  policy._track_target(inputs.radar)
  assert policy.passed
  rear.status = False
  policy._track_target(inputs.radar)
  assert not policy.passed


@pytest.mark.parametrize('state', [OvertakeState.RETURN_WAIT, OvertakeState.SIGNAL_RIGHT])
def test_unconfirmed_rear_target_never_requests_a_right_return(inputs, state):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  inputs.radar.leadOne.status = False
  policy._set_state(state)
  tick(policy, inputs)
  assert policy.state == OvertakeState.RETURN_WAIT
  assert policy.request == policy.lamp == BLINKER_NONE and not policy.start_allowed


def test_return_signal_requires_current_rear_confirmation_each_frame(inputs):
  policy = AutoOvertake()
  policy._snapshot_target(inputs.radar)
  rear = observed_target(inputs)
  policy._set_state(OvertakeState.RETURN_WAIT)
  tick(policy, inputs, 20)
  assert policy.state == OvertakeState.SIGNAL_RIGHT
  assert policy.request == policy.lamp == BLINKER_RIGHT
  rear.dRel = -10.  # a current observation no longer satisfies the same target's rear margin
  tick(policy, inputs)
  assert policy.state == OvertakeState.RETURN_WAIT
  assert policy.request == policy.lamp == BLINKER_NONE
