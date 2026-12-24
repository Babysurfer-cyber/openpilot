"""Mode 3 adds a reference and a bounded veto, never acceleration permission."""
import ast
from types import SimpleNamespace as NS

import pytest
from openpilot.cereal import log

from openpilot.selfdrive.carrot import signal_mode as policy
from openpilot.selfdrive.carrot.navi_signal_assist import NaviSignalAssist
from openpilot.selfdrive.carrot.signal_start_guard import SignalStartGuard
from openpilot.selfdrive.carrot.signal_stop_prepare import SignalStopPrepare, PrepareAccel
from openpilot.selfdrive.carrot.tests.test_navi_signal_assist import (packet, candidate, with_status,
  ROUTE_GUIDANCE, SAFE_DRIVING)
from openpilot.selfdrive.carrot.tests.test_signal_start_guard import observation as start_observation
from openpilot.selfdrive.carrot.tests.test_signal_stop_prepare import observation as prepare_observation
from tools.signal_analysis.replay_signal_assist import planner_class, REPO
from tools.signal_analysis.test_signal_assist_planner import inputs


def setup(monkeypatch, *, mode=3, speed=15., distance=160.):
  selected = [mode]
  monkeypatch.setattr(policy, 'signal_mode', lambda: selected[0])
  cls, namespace = planner_class((REPO / 'selfdrive/carrot/carrot_functions.py').read_text())
  planner = cls(start_guard=SignalStartGuard(), stop_prepare=SignalStopPrepare())
  return planner, inputs(speed=speed, distance=distance), selected, namespace


def update(planner, sm, now, *, nav='RED', camera=None, mode='acc', motion_valid=True,
           nav_valid=True, nav_packet=None, source_age=0., context_changes=None,
           distance_m=None, direction_verified=False):
  ctx = dict(now=now, enabled=True, valid=True, drive=True)
  nctx = dict(ctx, valid=nav_valid, received_s=now, turning=False)
  if context_changes:
    nctx.update(context_changes)
  navi = packet(now - source_age, nav) if nav is not None and nav_packet is None else nav_packet
  if navi is not None and distance_m is not None:
    navi.trafficSignal.distanceM = distance_m
    navi.trafficSignal.distanceValid = True
    navi.signalHud.directionMatchVerified = direction_verified
  planner.update(sm, 80., mode,
    start_observation=start_observation(now, camera) if camera else None,
    start_context=ctx,
    prepare_observation=prepare_observation(now, camera) if camera else None,
    prepare_context=dict(ctx, valid=motion_valid, turning=False, geometry=lambda _box: (30., 70.), actuate=True),
    navi_observation=navi, navi_context=nctx)


def acquire(planner, sm, *, nav='RED', camera=None, start=10., count=25, **kwargs):
  for frame in range(count):
    update(planner, sm, start + frame * .05, nav=nav, camera=camera, **kwargs)


def test_navigation_red_adds_only_bounded_preparation_when_the_camera_is_green(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch)
  acquire(planner, sm, nav='RED', camera='green')
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == 'red'
  assert planner.prepare_decision.active and planner.prepare_decision.evidence_kind == 'navigation'
  assert planner.prepare_control_active and planner.xState.name == 'e2eStopPrepare'
  assert planner.stop_dist == 1000. and not planner.start_decision.hold
  assert not planner.start_decision.green_confirmed and not planner.signal_green_active

  # Exercise the real final limiter, including preservation of stronger braking.
  path = REPO / 'selfdrive/controls/lib/longitudinal_planner.py'
  klass = next(node for node in ast.parse(path.read_text()).body if isinstance(node, ast.ClassDef) and node.name == 'LongitudinalPlanner')
  method = next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name == 'apply_signal_stop_prepare')
  scope = {}
  exec(compile(ast.Module([method], type_ignores=[]), str(path), 'exec'), scope)
  target = NS(dt=.05, _signal_prepare_time=None, _signal_prepare_previous=None,
              _signal_prepare_accel=PrepareAccel(), output_a_target=.8, output_v_target_now=20.,
              output_j_target_now=1., output_should_stop=False, mpc=NS(mode='acc'), a_desired=.8)
  for frame in range(50):
    target.output_a_target = .8
    scope['apply_signal_stop_prepare'](target, sm, planner, False, now=20. + frame * .05)
    assert -.5 <= target.output_a_target <= .8
    assert not target.output_should_stop
  assert target.output_a_target == pytest.approx(-.5)
  target.output_a_target = -1.5
  scope['apply_signal_stop_prepare'](target, sm, planner, False, now=22.5)
  assert target.output_a_target == -1.5


def test_navigation_green_suppresses_new_visual_preparation_without_granting_go(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch)
  acquire(planner, sm, nav='GREEN', camera='red')
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == 'green'
  assert not planner.prepare_control_active and not planner.prepare_decision.active
  assert planner.xState.name == 'e2eCruise'
  assert not planner.signal_green_active and not planner.start_decision.green_confirmed


def test_navigation_green_cannot_release_an_existing_camera_red_stop(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm, nav=None, camera='red')
  assert planner.start_guard.hold and planner.xState.name == 'e2eStopped'
  acquire(planner, sm, nav='GREEN', camera='red', start=11.3)
  assert planner.navi_signal_decision.confirmed
  assert planner.start_decision.hold and planner.xState.name == 'e2eStopped'
  assert planner.v_cruise == 0. and not planner.signal_green_active
  assert not planner.start_decision.released and not planner.start_decision.green_confirmed


def test_navigation_green_cannot_cancel_the_models_existing_stopping_target(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=10., distance=40.)
  sm['modelV2'].velocity.x = [10.] + [0.] * 32
  acquire(planner, sm, nav='GREEN', count=40)
  assert planner.navi_signal_decision.confirmed
  assert planner.xState.name == 'e2eStop' and planner.stop_dist < 100.
  assert not planner.signal_green_active and not planner.start_decision.green_confirmed


@pytest.mark.parametrize('lever,straight,left,color', [
  (2, 'RED', 'GREEN', 'green'), (2, 'GREEN', 'RED', 'red'),
  (1, 'RED', 'GREEN', 'red'), (1, 'GREEN', 'RED', 'green'),
])
def test_only_fully_latched_left_stalk_selects_the_protected_left_reference(monkeypatch, lever, straight, left, color):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  sm['carState'].leftBlinker, sm['carState'].blinkerLever = True, lever
  for frame in range(25):
    now = 10. + frame * .05
    navi = packet(now, candidates=[candidate('STRAIGHT', straight), candidate('LEFT', left, index=1)])
    update(planner, sm, now, nav_packet=navi)
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == color
  assert planner.navi_signal_decision.hold is (color == 'red')
  assert not planner.signal_green_active and not planner.start_decision.green_confirmed


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('lever,straight,left,expected', [
  (0, 'RED', 'GREEN', 'red'),    # No blinker: use straight.
  (1, 'RED', 'GREEN', 'red'),    # One-touch left is lane-change intent.
  (2, 'RED', 'GREEN', 'green'),  # Fully latched left: use LEFT green.
  (2, 'GREEN', 'RED', 'red'),    # Fully latched left: use LEFT red, not straight green.
  (1, 'GREEN', 'RED', 'green'),  # One-touch still uses straight green.
  (2, 'RED', 'RED', 'red'),
  (2, 'GREEN', 'GREEN', 'green'),
])
def test_driver_stalk_intent_selects_correct_nav_final_recognition_in_both_modes(
    monkeypatch, mode, lever, straight, left, expected):
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=4., distance=30.)
  enum = ns['TrafficState']
  # Oppose the selected navigation color to test genuine navigation priority.
  baseline = enum.red if expected == 'green' else enum.green
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', baseline)
  sm['carState'].leftBlinker = lever != 0
  sm['carState'].blinkerLever = lever
  for frame in range(25):
    now = 10. + frame * .05
    navi = packet(now, candidates=[
      candidate('STRAIGHT', straight),
      candidate('LEFT', left, index=1),
    ])
    update(planner, sm, now, nav_packet=navi)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.navi_signal_decision.color == expected
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == expected
  # The recognized color can differ from safety-gated physical trafficState;
  # this test does not authorize any vehicle motion.


def test_fully_latched_left_cannot_treat_straight_only_green_as_permission(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  sm['carState'].leftBlinker, sm['carState'].blinkerLever = True, 2
  acquire(planner, sm, nav='GREEN')
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == 'red'
  assert planner.navi_signal_decision.reason == 'left_turn_not_allowed'
  assert planner.start_decision.hold and planner.xState.name == 'e2eStopped'
  assert not planner.start_decision.green_confirmed


def test_fully_latched_left_with_only_right_signal_falls_back_to_unknown(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  sm['carState'].leftBlinker, sm['carState'].blinkerLever = True, 2
  for frame in range(25):
    now = 10. + frame * .05
    update(planner, sm, now, nav_packet=packet(now, candidates=[candidate('RIGHT', 'GREEN')]))
  assert not planner.navi_signal_decision.available and not planner.navi_signal_decision.hold
  assert not planner.signal_green_active


def test_direction_change_cannot_retire_an_independently_acquired_camera_stop(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm, nav=None, camera='red')
  assert planner.start_guard.hold
  sm['carState'].leftBlinker, sm['carState'].blinkerLever = True, 2
  for frame in range(25):
    now = 11.3 + frame * .05
    navi = packet(now, candidates=[candidate('STRAIGHT', 'RED'), candidate('LEFT', 'GREEN', index=1)])
    update(planner, sm, now, nav_packet=navi, camera='red')
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == 'green'
  assert planner.start_guard.hold and planner.start_decision.hold
  assert planner.xState.name == 'e2eStopped' and planner.v_cruise == 0.
  assert not planner.start_decision.green_confirmed and not planner.start_decision.released


def test_navigation_red_stopped_veto_is_visible_to_the_final_start_guard(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm, camera='green')
  assert planner.navi_signal_decision.hold and planner.start_decision.hold
  assert planner.xState.name == 'e2eStopped' and planner._navi_stop_owned
  assert planner.v_cruise == 0. and not planner.start_decision.green_confirmed


@pytest.mark.parametrize('next_mode', [0, 1, 2, 4])
def test_switching_away_from_mode_three_retires_only_the_navigation_owned_stop(monkeypatch, next_mode):
  planner, sm, selected, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm)
  assert planner._navi_stop_owned and planner.xState.name == 'e2eStopped'
  selected[0] = next_mode
  update(planner, sm, 11.3, nav=None)
  assert not planner.start_decision.hold and not planner._navi_stop_owned
  assert planner.xState.name != 'e2eStopped'


@pytest.mark.parametrize('which', ['leadOne', 'leadTwo'])
@pytest.mark.parametrize('distance,blocked', [(50., True), (50.001, False)])
def test_both_existing_front_lead_boundaries_remain_in_force(monkeypatch, which, distance, blocked):
  planner, sm, _, _ = setup(monkeypatch)
  sm['radarState'].__dict__[which] = NS(status=True, dRel=distance)
  acquire(planner, sm)
  assert planner.navi_signal_decision.confirmed
  assert planner.prepare_control_active is (not blocked)


@pytest.mark.parametrize('gate', ['gas', 'brake', 'left_blinker', 'steering', 'high_mode', 'traffic_off', 'nav_motion_invalid'])
def test_mode_two_driver_turn_and_motion_gates_still_block_navigation_preparation(monkeypatch, gate):
  planner, sm, _, namespace = setup(monkeypatch)
  context_changes = {}
  if gate == 'gas':
    sm['carState'].gasPressed = True
  elif gate == 'brake':
    sm['carState'].brakePressed = True
  elif gate == 'left_blinker':
    sm['carState'].leftBlinker = True
  elif gate == 'steering':
    sm['carState'].steeringAngleDeg = 20.01
  elif gate == 'high_mode':
    planner.myDrivingMode = namespace['DrivingMode'].High
  elif gate == 'traffic_off':
    planner.trafficLightDetectMode = 0
  elif gate == 'nav_motion_invalid':
    context_changes['turning'] = True
  acquire(planner, sm, context_changes=context_changes)
  assert not planner.prepare_control_active


def test_camera_context_loss_does_not_disable_independently_valid_navigation_preparation(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch)
  acquire(planner, sm, camera='green', motion_valid=False)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.prepare_control_active and planner.prepare_decision.evidence_kind == 'navigation'


@pytest.mark.parametrize('case,turning', [('healthy', False), ('rotation', True), ('combined_rotation', True),
  ('uncertain', True), ('stale', True), ('not_seen', True), ('invalid', True), ('degraded', True), ('nonfinite', True)])
def test_independent_navigation_motion_gate_rejects_turns_or_unhealthy_native_pose(monkeypatch, case, turning):
  planner, _, _, _ = setup(monkeypatch)
  event = log.Event.new_message()
  pose = event.init('livePose')
  pose.inputsOK = pose.posenetOK = pose.sensorsOK = True
  pose.angularVelocityDevice = dict(x=0., y=0., z=0., xStd=.001, yStd=.001, zStd=.001, valid=True)

  class PoseInputs(dict):
    seen = valid = alive = {'livePose': True}
    recv_time = {'livePose': 10.}

  sm = PoseInputs(livePose=pose.as_reader())
  if case == 'rotation':
    pose.angularVelocityDevice.z = .027  # Greater than 1.5 degrees/second.
  elif case == 'combined_rotation':
    pose.angularVelocityDevice.x = pose.angularVelocityDevice.y = .021
  elif case == 'uncertain':
    pose.angularVelocityDevice.zStd = .036  # Greater than 2 degrees/second.
  elif case == 'stale':
    sm.recv_time = {'livePose': 9.799}
  elif case == 'not_seen':
    sm.seen = {'livePose': False}
  elif case == 'invalid':
    sm.valid = {'livePose': False}
  elif case == 'degraded':
    pose.sensorsOK = False
  elif case == 'nonfinite':
    pose.angularVelocityDevice.z = float('nan')
  assert planner._navi_motion_turning(sm, 10.) is turning


@pytest.mark.parametrize('case,available', [('fresh_boundary', True), ('carState', False), ('modelV2', False),
  ('radarState', False), ('selfdriveState', False), ('carControl', False), ('can_invalid', False),
  ('disabled', True), ('long_inactive', True), ('not_drive', False)])
def test_optional_navigation_runtime_does_not_bypass_fresh_vehicle_context(monkeypatch, case, available):
  planner, values, _, _ = setup(monkeypatch)

  class VehicleInputs(dict):
    pass

  sm = VehicleInputs(values)
  sm['carControl'] = NS(longActive=True)
  sm['selfdriveState'].enabled = True
  sm['carState'].canValid = True
  services = ('carState', 'modelV2', 'radarState', 'selfdriveState', 'carControl')
  sm.seen, sm.valid, sm.alive = (dict.fromkeys(services, True) for _ in range(3))
  sm.recv_time = dict.fromkeys(services, 9.75)
  if case in services:
    sm.recv_time[case] = 9.749
  elif case == 'can_invalid':
    sm['carState'].canValid = False
  elif case == 'disabled':
    sm['selfdriveState'].enabled = False
  elif case == 'long_inactive':
    sm['carControl'].longActive = False
  elif case == 'not_drive':
    sm['carState'].gearShifter = 'park'
  planner._navi_signal_assist = NaviSignalAssist()
  planner._navi_signal_runtime = NS(read=lambda _mode: (packet(10.), True, 10., 10.))
  result = planner._update_navi_signal(sm, 3, True, False, False, None, None)
  assert result.available is available
  if case in ('disabled', 'long_inactive'):
    # Recognition remains available while disengaged; auxiliary control does not.
    assert result.reason == 'navigation_reference_only'
    assert not result.confirmed and not result.hold and not result.warn and not result.released


@pytest.mark.parametrize('loss', ['missing', 'invalid', 'stale', 'no_straight'])
def test_missing_or_unusable_navigation_returns_to_normal_mode_two_camera_preparation(monkeypatch, loss):
  planner, sm, _, _ = setup(monkeypatch)
  for frame in range(30):
    now = 10. + frame * .05
    nav, valid, source_age, replacement = 'GREEN', True, 0., None
    if loss == 'missing':
      nav = None
    elif loss == 'invalid':
      valid = False
    elif loss == 'stale':
      source_age = 2.
    elif loss == 'no_straight':
      replacement = packet(now)
      replacement.signalHud.candidates[0].direction = 'LEFT'
    update(planner, sm, now, nav=nav, camera='red', nav_valid=valid,
           source_age=source_age, nav_packet=replacement)
  assert not planner.navi_signal_decision.available
  assert planner.prepare_control_active and planner.prepare_decision.evidence_kind == 'housing'


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_navigation_payload_cannot_change_modes_zero_through_two(monkeypatch, mode):
  planner, sm, _, _ = setup(monkeypatch, mode=mode)
  baseline, baseline_sm, _, _ = setup(monkeypatch, mode=mode)
  for frame in range(25):
    now = 10. + frame * .05
    update(planner, sm, now, nav='RED', camera='green')
    update(baseline, baseline_sm, now, nav=None, camera='green')
    assert planner.xState.name == baseline.xState.name
    assert planner.trafficState.value == baseline.trafficState.value
    assert planner.v_cruise == baseline.v_cruise
    assert planner.stop_dist == baseline.stop_dist
    assert planner.prepare_control_active == baseline.prepare_control_active
    assert planner.start_decision == baseline.start_decision


def test_navigation_reference_survives_real_service_and_source_cadences(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch)
  for frame in range(61):
    now = 10. + frame * .05
    source = 10. + frame // 20
    service = 10. + (frame // 10) * .5
    update(planner, sm, now, nav_packet=packet(source), context_changes={'received_s': service})
    assert planner.navi_signal_decision.available
    assert planner.prepare_control_active is (frame >= 20)
    assert not planner.start_decision.hold


@pytest.mark.parametrize('driver_hold', ['soft', 'user', 'stay'])
def test_retiring_navigation_ownership_cannot_cancel_driver_stops(monkeypatch, driver_hold):
  planner, sm, selected, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm)
  assert planner._navi_stop_owned
  if driver_hold == 'soft':
    sm['carState'].softHoldActive = 1
  elif driver_hold == 'user':
    planner.user_stop_distance = 0.
  else:
    planner.carrot_stay_stop = True
  selected[0] = 2
  update(planner, sm, 11.3, nav=None)
  assert planner.xState.name == 'e2eStopped'
  if driver_hold == 'soft':
    assert planner.soft_hold_active == 1  # The existing soft-hold actuator path owns braking.
  else:
    assert planner.v_cruise == 0.


def test_green_can_release_navigation_memory_without_cancelling_a_new_model_stop(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, speed=0.)
  acquire(planner, sm)
  assert planner.navi_signal_decision.hold
  sm['modelV2'].velocity.x = [0.] * 33
  sm['modelV2'].position.x = [3. * index / 32 for index in range(33)]
  acquire(planner, sm, nav='GREEN', start=11.3, count=35)
  assert not planner.navi_signal_decision.hold
  assert planner.trafficState.name == 'red' and planner.xState.name == 'e2eStopped'
  assert planner.v_cruise == 0. and not planner.start_decision.green_confirmed



@pytest.mark.parametrize('state,color_code', [('RED',1), ('YELLOW',3), ('GREEN',2)])
def test_mode_four_prioritizes_navigation_color_but_never_controls_vehicle(monkeypatch, state, color_code):
  planner, sm, _, _ = setup(monkeypatch, mode=4, speed=15.)
  acquire(planner, sm, nav=state, camera='green', count=25)
  result = planner.navi_signal_decision
  assert result.available and result.color == state.lower()
  assert planner.signal_observation_color == color_code
  assert not result.hold and not result.warn and not result.released
  assert not planner.start_decision.hold and not planner.start_decision.warn
  assert not planner.start_decision.green_confirmed and not planner.signal_green_active
  assert not planner.prepare_control_active and not planner.prepare_decision.active
  assert planner.xState.name != 'e2eStopPrepare'
  assert not planner._navi_prepare_active


def test_mode_four_without_navigation_uses_no_camera_fallback(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, mode=4, speed=15.)
  acquire(planner, sm, nav=None, camera='red', count=25)
  assert not planner.navi_signal_decision.available
  assert planner.signal_observation_color == 0
  assert not planner.start_decision.hold
  assert not planner.prepare_control_active
  assert planner.xState.name != 'e2eStopPrepare'


def test_mode_four_ignores_stale_navigation_without_reactivating_camera_control(monkeypatch):
  planner, sm, _, _ = setup(monkeypatch, mode=4, speed=15.)
  acquire(planner, sm, nav='RED', camera='red', count=25)
  assert planner.signal_observation_color == 1
  update(planner, sm, 12., nav_packet=packet(10.), camera='red')
  assert not planner.navi_signal_decision.available
  assert planner.signal_observation_color == 0
  assert not planner.start_decision.hold
  assert not planner.prepare_control_active



@pytest.mark.parametrize('model,nav,expected', [
  ('green', 'RED', 'off'),
  ('green', 'YELLOW', 'off'),
  ('green', 'GREEN', 'green'),
  ('red', 'GREEN', 'red'),
  ('red', 'RED', 'red'),
  ('off', 'RED', 'off'),
  ('off', 'GREEN', 'off'),
])
def test_mode_four_corrobates_model_recognition_without_nav_only_stops(monkeypatch, model, nav, expected):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  # Keep the actual state-machine update, substituting only a known model
  # classification so conflicting camera/navigation evidence is deterministic.
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', getattr(enum, model))
  acquire(planner, sm, nav=nav, count=25, distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.trafficState == getattr(enum, expected)
  assert planner.signal_observation_color == {'RED': 1, 'GREEN': 2, 'YELLOW': 3}[nav]
  assert not planner.start_decision.hold and not planner.start_decision.warn
  assert not planner.prepare_control_active and not planner.prepare_decision.active
  assert not planner.navi_signal_decision.hold and not planner.navi_signal_decision.released
  assert planner.xState.name != 'e2eStopPrepare'


def test_mode_four_unconfirmed_red_does_not_override_existing_camera_green(monkeypatch):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  update(planner, sm, 10., nav='RED', distance_m=50, direction_verified=True)
  assert planner.navi_signal_decision.available and not planner.navi_signal_decision.confirmed
  assert planner.trafficState == enum.green
  update(planner, sm, 10.3, nav='RED', distance_m=50, direction_verified=True)
  assert planner.navi_signal_decision.confirmed and planner.trafficState == enum.off


def test_mode_four_stale_nav_does_not_change_model_recognition(monkeypatch):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  acquire(planner, sm, nav='RED', distance_m=50, direction_verified=True)
  assert planner.trafficState == enum.off
  update(planner, sm, 12.0, nav_packet=packet(10.), nav_valid=True)
  assert not planner.navi_signal_decision.available
  assert planner.trafficState == enum.green


def test_mode_four_is_inert_when_original_traffic_detection_is_off(monkeypatch):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  planner.trafficLightDetectMode = 0
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  acquire(planner, sm, nav='RED')
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.trafficState == enum.off
  assert not planner.prepare_control_active and not planner.start_decision.hold



@pytest.mark.parametrize('distance,verified,expected', [
  (None, True, 'off'),   # Missing distance no longer blocks reference vote.
  (0, True, 'off'),
  (1, True, 'off'),
  (49, True, 'off'),
  (50, True, 'off'),
  (51, True, 'off'),
  (500, True, 'off'),
  (30, False, 'off'),     # The branch selects the matching STRAIGHT candidate.
])
def test_mode_four_navigation_priority_has_no_distance_gate(monkeypatch, distance, verified, expected):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  acquire(planner, sm, nav='RED', distance_m=distance, direction_verified=verified)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.trafficState == getattr(enum, expected)
  assert planner.mode4_signal_vote.eligible == (expected == 'off')
  assert not planner.prepare_control_active and not planner.start_decision.hold


def planner_trace(monkeypatch, status, nav, *, mode=3, detect=None, speed=15., distance=160.):
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=speed, distance=distance)
  enum = ns['TrafficState']
  if detect is not None:
    planner.trafficLightDetectMode = detect
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  trace = []
  for frame in range(25):
    now = 10. + frame * .05
    update(planner, sm, now, nav_packet=with_status(packet(now, nav), status))
    trace.append((planner.navi_signal_decision, planner._navi_signal_assist.reference_only,
                  planner.mode4_signal_vote, planner.trafficState.name, planner.xState.name,
                  planner.prepare_decision, planner.prepare_control_active, planner._navi_prepare_active,
                  planner._navi_stop_owned, planner.start_decision, planner.stop_dist))
  return planner, trace


@pytest.mark.parametrize('status', SAFE_DRIVING)
@pytest.mark.parametrize('nav', ['RED', 'YELLOW', 'GREEN'])
@pytest.mark.parametrize('mode', [3, 4])
def test_safe_driving_planner_behaves_exactly_like_route_guidance(monkeypatch, status, nav, mode):
  _, guided = planner_trace(monkeypatch, ROUTE_GUIDANCE, nav, mode=mode)
  planner, safe = planner_trace(monkeypatch, status, nav, mode=mode)
  assert safe == guided
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  if mode == 3:
    # Navigation-owned preparation exactly as during route guidance.
    assert not planner._navi_signal_assist.reference_only
    assert planner._navi_prepare_active == (nav != 'GREEN')
  else:
    assert planner._navi_signal_assist.reference_only and not planner._navi_prepare_active


@pytest.mark.parametrize('status', SAFE_DRIVING)
def test_mode_three_safe_driving_recognition_survives_disabled_traffic_control(monkeypatch, status):
  _, guided = planner_trace(monkeypatch, ROUTE_GUIDANCE, 'RED', detect=0, distance=30.)
  planner, safe = planner_trace(monkeypatch, status, 'RED', detect=0, distance=30.)
  assert safe == guided
  assert planner.navi_signal_decision.confirmed
  assert planner._navi_signal_assist.reference_only  # Traffic control is off, as in route guidance.
  assert planner.mode4_signal_vote.eligible and planner.mode4_signal_vote.preferred == 'red'
  assert planner.trafficState.name == 'off'  # Control remains disabled.


def test_mode_four_without_valid_distance_vetoes_unverified_comma_green(monkeypatch):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=15.)
  enum = namespace['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  acquire(planner, sm, nav='RED')
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.signal_observation_color == 1  # Independent read-only HUD.
  assert not planner.navi_signal_decision.distance_valid
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'red'
  assert planner.trafficState == enum.off



@pytest.mark.parametrize('model,ended', [('green', 'green'), ('red', 'red'), ('off', 'off')])
def test_mode_four_lets_the_model_decide_once_the_red_countdown_ended(monkeypatch, model, ended):
  planner, sm, _, namespace = setup(monkeypatch, mode=4, speed=0., distance=30.)
  enum = namespace['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', getattr(enum, model))
  states = []
  for i, left in enumerate([3, 3, 2, 2, 1, 1, None, None, None, None]):
    lamp = candidate('STRAIGHT', 'RED')
    lamp.update(remainingValid=left is not None, remainingSec=left or 0)
    now = 10. + i * .5
    update(planner, sm, now, nav_packet=packet(now, candidates=[lamp]))
    states.append(planner.trafficState)
  counting = enum.off if model == 'green' else getattr(enum, model)
  assert states[1:6] == [counting] * 5
  assert states[6:] == [getattr(enum, ended)] * 4
  assert not planner.mode4_signal_vote.eligible
  assert planner.signal_observation_color == 1  # The ring keeps showing what the app reports.
  assert not planner.signal_green_active and not planner.start_decision.released


@pytest.mark.parametrize('mode', [3, 4])
def test_navigation_green_resumes_only_verified_rolling_unknown_model_stop(monkeypatch, mode):
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.off)
  planner.xState = ns['XState'].e2eStop
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'green'
  assert planner.trafficState == enum.green
  assert planner.xState.name == 'e2eCruise'


@pytest.mark.parametrize('mode', [3, 4])
def test_navigation_green_without_stopline_match_cannot_release_rolling_unknown(monkeypatch, mode):
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.off)
  planner.xState = ns['XState'].e2eStop
  acquire(planner, sm, nav='GREEN')
  assert planner.navi_signal_decision.confirmed and planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'off'
  assert planner.trafficState == enum.off


def test_mode_four_verified_green_releases_only_rolling_model_red_stop(monkeypatch):
  planner, sm, _, ns = setup(monkeypatch, mode=4, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  update(planner, sm, 10., nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.xState.name == 'e2eStop' and planner.trafficState == enum.red
  acquire(planner, sm, nav='GREEN', start=10.05, count=25, distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.nav_weight == .7
  assert planner.mode4_signal_vote.comma_weight == .3
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'green'
  assert planner.trafficState == enum.green
  assert planner.xState.name == 'e2eCruise'
  assert not planner.start_decision.hold
  assert not planner.prepare_control_active


@pytest.mark.parametrize('blocked', [
  'brake', 'gas', 'front_lead', 'second_lead', 'soft_hold', 'manual_hold',
  'left_signal', 'model_distance_mismatch',
])
def test_mode_four_green_never_releases_rolling_red_when_blocked(monkeypatch, blocked):
  planner, sm, _, ns = setup(monkeypatch, mode=4, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  if blocked == 'brake':
    sm['carState'].brakePressed = True
  elif blocked == 'gas':
    sm['carState'].gasPressed = True
  elif blocked == 'front_lead':
    sm['radarState'].leadOne.status = True
  elif blocked == 'second_lead':
    sm['radarState'].leadTwo.status = True
  elif blocked == 'soft_hold':
    sm['carState'].softHoldActive = 1
  elif blocked == 'manual_hold':
    planner.user_stop_distance = 60.
  elif blocked == 'left_signal':
    sm['carState'].leftBlinker = True
  elif blocked == 'model_distance_mismatch':
    sm['modelV2'].position.x = [5. * i / 32 for i in range(33)]
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.available
  assert planner.navi_signal_decision.confirmed or blocked == 'left_signal'
  assert planner.trafficState != enum.green
  assert not (planner.mode4_signal_vote is not None and planner.mode4_signal_vote.safe_state == 'green')


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('speed_ms', [0.5, 4., 6., 12., 25.])
def test_navigation_green_rolling_release_has_no_speed_threshold(monkeypatch, mode, speed_ms):
  # A speed filter must not override a verified rolling green release.
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=speed_ms, distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'green'
  assert planner.trafficState == enum.green


def test_mode_four_nav_green_never_starts_a_stopped_car(monkeypatch):
  planner, sm, _, ns = setup(monkeypatch, mode=4, speed=0., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  planner.xState = ns['XState'].e2eStopped
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'red'
  assert planner.trafficState == enum.red
  assert planner.xState.name == 'e2eStopped'



@pytest.mark.parametrize('distance,verified,expected,eligible', [
  (None, False, 'off', True),
  (49, True, 'off', True),
  (50, True, 'off', True),
  (51, True, 'off', True),
  (500, True, 'off', True),
  (20, False, 'off', True),
])
def test_mode_three_shares_mode_four_distance_free_70_30_conflict_vote(
    monkeypatch, distance, verified, expected, eligible):
  planner, sm, _, ns = setup(monkeypatch, mode=3, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.green)
  acquire(planner, sm, nav='RED', distance_m=distance, direction_verified=verified)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.trafficState == getattr(enum, expected)
  assert planner.mode4_signal_vote.eligible is eligible
  if eligible:
    assert planner.mode4_signal_vote.nav_weight == .7
    assert planner.mode4_signal_vote.comma_weight == .3
  # Mode 3 keeps its independent auxiliary assistance logic, unlike mode 4.
  assert planner.start_guard is not None and planner.stop_prepare is not None


def test_mode_three_verified_green_may_release_only_rolling_model_red(monkeypatch):
  planner, sm, _, ns = setup(monkeypatch, mode=3, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  update(planner, sm, 10., nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.trafficState == enum.red
  acquire(planner, sm, nav='GREEN', start=10.05, count=25,
          distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'green'
  assert planner.trafficState == enum.green
  assert planner.xState.name == 'e2eCruise'
  assert not planner.start_decision.hold


@pytest.mark.parametrize('blocked', ['front_lead', 'brake', 'soft_hold', 'standstill', 'distance_mismatch'])
def test_mode_three_nav_green_cannot_release_guarded_red(monkeypatch, blocked):
  speed = 0. if blocked == 'standstill' else 4.
  planner, sm, _, ns = setup(monkeypatch, mode=3, speed=speed, distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  if blocked == 'front_lead':
    sm['radarState'].leadOne.status = True
  elif blocked == 'brake':
    sm['carState'].brakePressed = True
  elif blocked == 'soft_hold':
    sm['carState'].softHoldActive = 1
  elif blocked == 'distance_mismatch':
    sm['modelV2'].position.x = [5. * i / 32. for i in range(33)]
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'red'
  assert planner.trafficState == enum.red


def test_mode_three_missing_distance_prefers_navigation_without_releasing_model_red(monkeypatch):
  planner, sm, _, ns = setup(monkeypatch, mode=3, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  acquire(planner, sm, nav='GREEN')
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert not planner.navi_signal_decision.distance_valid
  assert planner.mode4_signal_vote.eligible
  assert planner.mode4_signal_vote.preferred == 'green'
  assert planner.trafficState == enum.red  # No distance agreement -> no green release.


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('motion', ['healthy', 'turning', 'stale', 'missing', 'invalid'])
@pytest.mark.parametrize('nav', ['GREEN', 'RED'])
def test_weighted_green_release_requires_healthy_motion_but_preserves_navigation_reference(
    monkeypatch, mode, motion, nav):
  planner, values, _, _ = setup(monkeypatch, mode=mode, speed=4., distance=30.)

  class VehicleInputs(dict):
    pass

  sm = VehicleInputs(values)
  # Exercise the actual model stop detector, not a fixed trafficState override.
  if nav == 'GREEN':
    sm['modelV2'].velocity.x = [4.] + [0.] * 32
  sm['carState'].canValid = True
  sm['carControl'] = NS(longActive=True)
  sm['selfdriveState'].enabled = True
  services = ('carState', 'modelV2', 'radarState', 'selfdriveState', 'carControl', 'livePose')
  sm.seen, sm.valid, sm.alive = (dict.fromkeys(services, True) for _ in range(3))

  event = log.Event.new_message()
  pose = event.init('livePose')
  pose.inputsOK = pose.posenetOK = pose.sensorsOK = True
  pose.angularVelocityDevice = dict(x=0., y=0., z=.04 if motion == 'turning' else 0.,
                                   xStd=.001, yStd=.001, zStd=.001, valid=motion != 'invalid')
  sm['livePose'] = pose.as_reader()
  if motion == 'missing':
    sm.seen['livePose'] = False

  clock = [10.]
  def read_navigation(_mode):
    now = clock[0]
    navi = packet(now, nav)
    navi.trafficSignal.distanceM = 30
    navi.trafficSignal.distanceValid = True
    # Keep the APK's unverified wire flag; matching is decided by this branch.
    navi.signalHud.directionMatchVerified = False
    return navi, True, now, now

  planner._navi_signal_assist = NaviSignalAssist()
  planner._navi_signal_runtime = NS(read=read_navigation)
  for frame in range(26):
    now = clock[0] = 10. + .05 * frame
    sm.recv_time = dict.fromkeys(services, now)
    if motion == 'stale':
      sm.recv_time['livePose'] = now - .201
    ctx = dict(now=now, enabled=True, valid=True, drive=True)
    # Omit navi_context to exercise production freshness/pose validation.
    planner.update(sm, 80., 'acc', start_context=ctx,
      prepare_context=dict(ctx, turning=False, geometry=lambda _box: (30., 70.), actuate=True))
    assert planner._navi_prepare_context['turning'] is (motion != 'healthy')
    if frame == 0 and nav == 'GREEN':
      assert planner.trafficState.name == 'red' and planner.xState.name == 'e2eStop'

  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.signal_observation_color == (2 if nav == 'GREEN' else 1)
  if nav == 'RED':
    # Motion gating applies to green permission, not to the red priority reference.
    assert planner.mode4_signal_vote.preferred == 'red'
    assert planner.trafficState.name == 'off'
  elif motion == 'healthy':
    assert planner.trafficState.name == 'green' and planner.xState.name == 'e2eCruise'
    assert planner.stop_dist == 1000.
  else:
    assert planner.mode4_signal_vote.preferred == 'green'
    assert planner.trafficState.name == 'red' and planner.xState.name == 'e2eStop'
    assert planner.stop_dist < 100.


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('model', ['red', 'off'])
def test_latched_left_green_releases_verified_rolling_signal_stop(monkeypatch, mode, model):
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=4., distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', getattr(enum, model))
  sm['carState'].leftBlinker = True
  sm['carState'].blinkerLever = 2
  for frame in range(25):
    now = 10. + frame * .05
    navi = packet(now, candidates=[candidate('STRAIGHT', 'RED'),
                                   candidate('LEFT', 'GREEN', index=1)])
    update(planner, sm, now, nav_packet=navi, distance_m=30, direction_verified=True)
  assert planner.navi_signal_decision.confirmed and planner.navi_signal_decision.color == 'green'
  assert planner.mode4_signal_vote.eligible and planner.mode4_signal_vote.preferred == 'green'
  assert planner.mode4_signal_vote.safe_state == 'green'
  assert planner.trafficState == enum.green and planner.xState.name == 'e2eCruise'
  assert not planner.start_decision.hold


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('blocked', ['tap', 'left_red', 'straight_only', 'distance_unknown',
                                     'distance_mismatch', 'turning', 'brake', 'front_lead',
                                     'soft_hold', 'standstill'])
def test_latched_left_green_requires_matching_movement_and_rolling_safety(monkeypatch, mode, blocked):
  speed = 0. if blocked == 'standstill' else 4.
  planner, sm, _, ns = setup(monkeypatch, mode=mode, speed=speed, distance=30.)
  enum = ns['TrafficState']
  planner.check_model_stopping = lambda *args: setattr(planner, 'trafficState', enum.red)
  sm['carState'].leftBlinker = True
  sm['carState'].blinkerLever = 1 if blocked == 'tap' else 2
  if blocked == 'brake':
    sm['carState'].brakePressed = True
  elif blocked == 'front_lead':
    sm['radarState'].leadOne.status = True
  elif blocked == 'soft_hold':
    sm['carState'].softHoldActive = 1
  elif blocked == 'distance_mismatch':
    sm['modelV2'].position.x = [5. * i / 32. for i in range(33)]
  if blocked == 'standstill':
    planner.xState = ns['XState'].e2eStopped
  for frame in range(25):
    now = 10. + frame * .05
    candidates = ([candidate('STRAIGHT', 'GREEN')] if blocked == 'straight_only'
                  else [candidate('STRAIGHT', 'RED'),
                        candidate('LEFT', 'RED' if blocked == 'left_red' else 'GREEN', index=1)])
    navi = packet(now, candidates=candidates)
    update(planner, sm, now, nav_packet=navi,
           distance_m=None if blocked == 'distance_unknown' else 30,
           direction_verified=True,
           context_changes={'turning': True} if blocked == 'turning' else None)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.mode4_signal_vote.eligible
  assert planner.trafficState != enum.green
  assert planner.mode4_signal_vote.safe_state != 'green'
  assert planner.xState.name != 'e2eCruise' or blocked in ('brake', 'front_lead', 'soft_hold')


@pytest.mark.parametrize('mode', [3, 4])
def test_branch_left_reference_rejects_straight_only_green_without_apk_verification(monkeypatch, mode):
  planner, sm, _, _ = setup(monkeypatch, mode=mode, speed=4., distance=30.)
  sm['carState'].leftBlinker = True
  sm['carState'].blinkerLever = 2
  acquire(planner, sm, nav='GREEN', distance_m=30, direction_verified=False)
  assert planner.navi_signal_decision.available and planner.navi_signal_decision.confirmed
  assert planner.navi_signal_decision.color == 'red'
  assert planner.mode4_signal_vote.eligible and planner.mode4_signal_vote.preferred == 'red'
  assert planner.trafficState.name == 'off'
  assert planner.signal_observation_color == 1
  assert not planner.signal_green_active
