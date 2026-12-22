"""Work order scenarios, closed loop on the plant. plant.step() also checks on every frame that nothing passes the gate."""
import math
import random

import pytest

from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.esa.const import (ACTIVE, CANCEL_SHOW_S, ENTRY_SPEED, ENTRY_TIMEOUT_S, FAULT_SHOW_S, REJECT_SHOW_S, RESTORE_DELAY_S,
                                                  Cancel, State, Zone)
from openpilot.selfdrive.carrot.esa.core import EmergencyStop, Observation
from openpilot.selfdrive.carrot.esa.shoulder import GRID_M, HALF_WIDTH_M, RoadGeometry
from openpilot.selfdrive.carrot.esa.tests.plant import DT, KPH, LANE_W, Car, World


def stopped(d):
  return d.state == State.stopped


def zone(start, end, **values):
  return lambda x: values if start <= x < end else {}


def zones(*items):
  def signals(x):
    out = {}
    for start, end, values in items:
      if start <= x < end:
        out.update(values)
    return out
  return signals


# ── stopping ──

def test_mainline_rightmost_lane_stops_inside_the_shoulder():
  w = World()
  w.request()
  assert w.run(60, stopped).state == State.stopped
  assert w.states() == ['off', 'requested', 'searching', 'entering', 'stopped']
  assert w.v == 0 and w.offset - HALF_WIDTH_M > 0 and w.width - w.offset - HALF_WIDTH_M > 0.2
  entry = next(d for d in w.history if d.state == State.entering)
  assert entry.command.target_speed <= ENTRY_SPEED + 1 * KPH


def test_stop_is_smooth_and_never_accelerates():
  w = World()
  w.request()
  caps = []
  while w.esa.state != State.stopped and w.t < 200:
    d = w.step()
    caps.append(d.command.target_speed)
    assert w.accel >= -2.6
  assert all(b <= a + 1e-6 for a, b in zip(caps, caps[1:], strict=False)), "the cap only falls"


def test_stopped_holds_until_the_driver_takes_over():
  w = World()
  w.request()
  w.run(60, stopped)
  d = w.run(120)
  assert d.state == State.stopped and d.command.stop_hold and d.command.right_blinker and w.v == 0
  d = w.step(brake=True)
  assert d.state == State.canceled and d.cancel == Cancel.brake
  assert not d.command.stop_hold and not d.command.right_blinker


def test_remote_after_the_stop_ends_esa_but_keeps_the_brake_hold():
  w = World()
  w.request()
  w.run(60, stopped)
  d = w.step(button=True)
  assert d.state == State.canceled and d.command.stop_hold, "state release and brake release are separate"
  assert w.run(20).command.stop_hold
  assert not w.step(gas=True).command.stop_hold


def test_inner_lane_moves_one_lane_at_a_time():
  w = World(lanes_right=2)
  w.request()
  w.run(90, stopped)
  assert w.states() == ['off', 'requested', 'laneWait', 'laneChange', 'laneWait', 'laneChange', 'searching', 'hold', 'searching', 'entering', 'stopped']
  asked = [i * DT for i, d in enumerate(w.history) if d.command.lane_change_right]
  gaps = [b - a for a, b in zip(asked, asked[1:], strict=False) if b - a > 1]
  assert len(gaps) == 1 and gaps[0] > LANE_W + 3, "the next one waits until the lane is settled and clear again"
  assert w.esa.changes == 2


def test_car_in_the_right_lane_delays_the_lane_change():
  w = World(lanes_right=1, rear=lambda t: {'side_blocked': t < 70})
  w.request()
  d = w.run(20)
  assert d.state == State.laneWait and d.reason == 'sideBlocked' and w.lanes_right == 1
  assert w.run(120, stopped).state == State.stopped


@pytest.mark.parametrize("sensors,reason", [
  ({'rear_blocked': True}, 'rearApproach'), ({'bsd_ok': False}, 'bsdFault'), ({'corner_ok': False}, 'cornerFault'),
  ({'line_type': 11}, 'lineSolid'), ({'line_type': -1}, 'lineUnknown'), ({'left_blinker': True}, 'driverBlinker'),
  ({'steer_temp_fault': True}, 'steerTempFault'), ({'frwinfo': 3}, 'zoneFork'), ({'toll': 1}, 'zoneToll'), ({'map_lanes': 1}, 'laneCount'),
])
def test_lane_change_needs_every_check(sensors, reason):
  w = World(lanes_right=1)
  w.request()
  w.run(1.5)
  for _ in range(400):
    d = w.step(**sensors)
    assert not d.command.lane_change_right
  assert reason in d.lane_holds and d.state in ACTIVE, "a hold keeps the request"


# ── zones ──

@pytest.mark.parametrize("signals,state", [
  ({'frwinfo': 3}, State.zoneFork), ({'frwinfo': 2}, State.zoneFork), ({'frwinfo': 1}, State.zoneFork), ({'frwinfo': 4}, State.zoneRest),
  ({'toll': 1}, State.zoneToll), ({'tunnel': 1}, State.zoneTunnel)])
def test_zone_is_passed_with_the_request_kept(signals, state):
  w = World(signals=zone(30, 530, **signals))
  w.request()
  while w.x < 530:
    d = w.step()
    assert d.state in (State.requested, state) and not d.command.stop_request and d.command.right_blinker
  d = w.run(3)
  assert d.state == State.hold and d.reason == 'zoneClearance', "passing only re-opens the search"
  assert w.run(120, stopped).state == State.stopped
  assert w.x > 530 + 300


def test_overlapping_and_consecutive_zones():
  w = World(signals=zones((30, 500, {'frwinfo': 4}), (300, 760, {'toll': 1}), (800, 1300, {'frwinfo': 3})))
  w.request()
  while w.x < 1300:
    assert w.step().state in (State.requested, State.zoneRest, State.zoneToll, State.zoneFork, State.hold)
  assert w.run(200, stopped).state == State.stopped
  assert w.x > 1300 + 1000
  names = w.states()
  assert [n for n in names if n.startswith('zone')] == ['zoneRest', 'zoneToll', 'zoneFork']


def test_signal_loss_inside_a_zone_and_recovery():
  w = World(signals=zone(30, 500, frwinfo=3))
  w.request()
  while w.x < 200:
    w.step()
  for _ in range(1200):                                  # one minute without 0x4A3
    d = w.step(nav_valid=False, link_class=0, frwinfo=0)
    assert d.state == State.zoneFork and d.zones.lost
  d = w.run(3)
  assert d.state == State.hold and d.reason == 'zoneClearance'
  assert w.run(150, stopped).state == State.stopped


def test_navigation_loss_keeps_searching_but_never_enters():
  w = World()
  w.request()
  d = w.run(60, nav_valid=False, link_class=0)
  assert d.state == State.hold and d.reason == 'navLost' and d.shoulder.shape_ok
  assert w.run(200, stopped).state == State.stopped


def test_traffic_event_ahead_holds():
  w = World()
  w.request()
  assert w.run(20, traffic_event=800.0).reason == 'trafficEvent'
  assert w.run(60, stopped).state == State.stopped


# ── shoulder ──

@pytest.mark.parametrize("width,reason", [
  (2.3, 'narrow'), (3.6, 'tooWide'), (lambda x: 2.4 if x % 400 < 280 else 2.8, None), (lambda x: 5.0 if x % 400 < 280 else 3.0, None)])
def test_no_suitable_shoulder_keeps_searching_for_ten_minutes(width, reason):
  w = World(width=width)
  w.request()
  for _ in range(int(600 / DT)):
    d = w.step()
    assert d.state in (State.requested, State.searching, State.hold)
  assert reason is None or d.reason == reason
  assert w.v > 55 * KPH, "searching does not crawl"


def test_shoulder_that_narrows_inside_the_stop_length_is_never_entered():
  w = World(width=lambda x: 2.8 if x < 160 else 2.0)
  w.request()
  w.run(30)
  assert 'entering' not in w.states()


def test_narrowing_before_the_line_is_crossed_aborts_the_entry():
  w = World()
  w.request()
  w.run(60, lambda d: d.state == State.entering)
  w.step()
  w.width = 2.2
  d = w.step()
  assert d.state == State.hold and d.reason == 'narrow' and not d.committed
  assert d.command.target_speed > 50 * KPH, "back to the driving speed, no stop in the lane"


def test_after_the_line_is_crossed_the_stop_is_finished():
  w = World()
  w.request()
  w.run(60, lambda d: d.committed)
  d = w.run(60, stopped, rear_blocked=True)
  assert d.state == State.stopped


def test_parked_car_is_passed_first():
  w = World(objects=[Car(200)])
  w.request()
  w.run(90, stopped)
  assert w.esa.state == State.stopped and w.x > 200 + 25
  assert any(d.reason == 'obstacle' for d in w.history)


def test_slow_car_stops_before_a_parked_car():
  w = World(v=20 * KPH, objects=[Car(95)])
  w.request()
  w.run(90, stopped)
  assert w.esa.state == State.stopped and w.x < 90


def test_unverified_space_is_reported_but_never_entered():
  w = World(verified=False)
  w.request()
  d = w.run(300)
  assert d.state == State.hold and d.reason == 'obstacleUnverified' and d.candidate
  assert not any(h.command.stop_request or math.isfinite(h.command.lateral_offset) for h in w.history)


def test_exit_lane_is_not_a_shoulder():
  w = World(width=3.7)
  w.request()
  w.run(60, line_type=10)
  assert not set(w.states()) & {'entering', 'stopped'}


def test_entry_that_does_not_move_gives_up_and_waits():
  w = World()
  w.request()
  w.run(60, lambda d: d.state == State.entering)
  offset = w.offset
  start = w.t
  while w.esa.state == State.entering:
    w.offset = offset
    d = w.step()
  assert ENTRY_TIMEOUT_S - 0.2 <= w.t - start <= ENTRY_TIMEOUT_S + 0.2 and d.reason == 'entryTimeout'
  assert w.run(10).state != State.entering


# ── request, cancel, faults ──

@pytest.mark.parametrize("sensors,reason", [
  ({'setting_on': False}, 'settingOff'), ({'op_active': False}, 'notActive'), ({'lat_active': False}, 'lateralOff'),
  ({'long_active': False}, 'longitudinalOff'), ({'link_class': 0}, 'notHighway'), ({'link_class': 2}, 'notHighway'),
  ({'nav_valid': False}, 'navLost'), ({'bsd_ok': False}, 'bsdFault'), ({'corner_ok': False}, 'cornerFault'), ({'radar_ok': False}, 'radarFault'),
  ({'camera_ok': False}, 'camera'), ({'can_ok': False}, 'can'), ({'steer_fault': True}, 'steerFault'), ({'brake_fault': True}, 'brakeFault'),
  ({'brake': True}, 'driverInput'), ({'gas': True}, 'driverInput'), ({'drive': False}, 'gear')])
def test_request_is_refused_with_its_reason(sensors, reason):
  w = World()
  w.warm_up()
  w.run(3, **sensors)
  d = w.step(button=True, **sensors)
  assert d.state == State.rejected and d.reason == reason and not d.command.requested
  assert w.run(REJECT_SHOW_S + 0.1).state == State.off, "a refused request is not kept"


def test_request_survives_the_release_and_a_double_read():
  w = World(verified=False)
  w.request()
  assert w.step(button=True).state == State.requested, "the same press twice is one request"
  assert w.run(30).state in ACTIVE


@pytest.mark.parametrize("sensors,cause,delay", [
  ({'button': True}, Cancel.remote, 0), ({'brake': True}, Cancel.brake, 0), ({'gas': True}, Cancel.gas, 0),
  ({'cancel_button': True}, Cancel.cancelButton, 0), ({'steering': True}, Cancel.steering, 0.5), ({'op_active': False}, Cancel.disengaged, 0),
  ({'drive': False}, Cancel.disengaged, 0), ({'setting_on': False}, Cancel.settingOff, 0)])
def test_cancel_and_no_automatic_resume(sensors, cause, delay):
  w = World(verified=False)
  w.request()
  w.run(10)
  if delay:
    assert w.run(delay - 0.1, **sensors).state in ACTIVE
  d = w.run(0.3, lambda d: d.state == State.canceled, **sensors)
  assert d.state == State.canceled and d.cancel == cause and not d.command.right_blinker
  assert w.run(CANCEL_SHOW_S + 0.1).state == State.off
  for _ in range(int(120 / DT)):
    assert w.step().state == State.off


def test_other_automatic_features_return_only_after_a_pause():
  w = World(verified=False)
  w.request()
  d = w.run(5)
  assert d.command.suspend_atc and d.command.suspend_overtake and d.command.suspend_auto_speed
  w.step(brake=True)
  d = w.run(RESTORE_DELAY_S - 0.5)
  assert d.state == State.off and d.command.suspend_atc and d.command.suspend_overtake and d.command.suspend_auto_speed
  assert not d.command.right_blinker and math.isnan(d.command.target_speed)
  assert not w.run(1).command.requested


@pytest.mark.parametrize("sensors,reason", [
  ({'camera_ok': False}, 'camera'), ({'can_ok': False, 'op_active': False}, 'can'), ({'steer_fault': True}, 'steerFault'),
  ({'brake_fault': True}, 'brakeFault')])
def test_faults_stop_esa_and_do_not_resume(sensors, reason):
  w = World(verified=False)
  w.request()
  w.run(10)
  first = w.history[-1].voice_seq
  d = w.run(6, **sensors)
  assert d.state == State.fault and d.reason == reason and not d.command.right_blinker
  assert d.voice == State.fault and d.voice_seq - first >= 2, "the warning repeats"
  for _ in range(int((FAULT_SHOW_S + 60) / DT)):
    d = w.step()
    assert d.state in (State.fault, State.off)
  assert d.state == State.off


def test_temporary_steering_fault_and_lost_lanes_only_hold():
  w = World()
  w.request()
  assert w.run(20, steer_temp_fault=True).reason == 'steerTempFault'
  d = w.run(5, road=RoadGeometry())
  assert d.state in ACTIVE and d.reason in ('edgeUnknown', 'laneInfoLost')
  assert w.run(60, stopped).state == State.stopped


def test_restart_during_a_request_warns_and_stays_off():
  esa = EmergencyStop()
  d = esa.update(Observation(setting_on=True, can_ok=True, camera_ok=True, restarted=True), 0.0)
  assert d.state == State.fault and d.reason == 'restarted'
  w = World()
  w.esa = esa
  w.run(60)
  assert w.esa.state == State.off


def test_driver_lever_wins_over_the_esa_blinker():
  w = World(verified=False)
  w.request()
  assert w.step().command.right_blinker
  assert not w.step(left_blinker=True).command.right_blinker
  assert w.step().command.right_blinker


def test_states_are_spoken_once():
  w = World(signals=zone(200, 700, frwinfo=3), verified=False)
  w.request()
  spoken, last = [], 0
  for _ in range(int(60 / DT)):
    d = w.step()
    if d.voice_seq != last:
      last = d.voice_seq
      spoken.append(d.voice.name)
  assert spoken == ['requested', 'hold', 'zoneFork', 'hold']


def test_flickering_label_does_not_speak():
  w = World(verified=False)
  w.request()
  w.run(5)
  seq = w.history[-1].voice_seq
  for i in range(200):
    d = w.step(rear_blocked=i % 4 == 0, road=RoadGeometry() if i % 6 == 0 else w.observation().road)
  assert d.voice_seq - seq <= 2


def test_random_inputs_never_enter_or_change_lanes_without_every_check():
  rng = random.Random(7)
  w = World(lanes_right=1)
  w.warm_up()
  values = {'op_active': True, 'lat_active': True, 'long_active': True, 'drive': True, 'can_ok': True, 'camera_ok': True, 'nav_valid': True, 'bsd_ok': True,
            'corner_ok': True, 'radar_ok': True, 'side_blocked': False, 'rear_blocked': False, 'left_blinker': False, 'steer_temp_fault': False,
            'verified_clear': True, 'frwinfo': 0, 'toll': 0, 'tunnel': 0, 'link_class': 1}
  odd = {'frwinfo': (1, 2, 3, 4, 5), 'toll': (1, 2), 'tunnel': (1,), 'link_class': (0, 2, 7)}
  current, before, entered = dict(values), None, 0
  for _ in range(60000):
    if rng.random() < 0.006:
      current = {k: rng.choice(odd[k]) if k in odd else not v for k, v in values.items() if rng.random() < 0.02}
      current = {**values, **current, **({'line_type': rng.choice((-1, 10, 11, 21))} if rng.random() < 0.1 else {})}
    if w.v < 5:
      w.v, w.offset, w.lanes_right = 90 * KPH, -LANE_W / 2, 1
    d = w.step(button=rng.random() < 0.0015, brake=rng.random() < 0.0002, **current)
    if d.command.lane_change_right:
      assert not d.lane_holds
    if d.state == State.entering and before != State.entering:
      entered += 1
      assert not d.entry_holds and not d.shoulder.unverified and d.zones.active == Zone.none and d.zones.nav_valid and d.zones.highway
    if d.command.requested and d.state in ACTIVE:
      assert d.request_time > 0
    before = d.state
  assert entered > 5, "the walk must reach the entry often enough to mean something"


def test_empty_model_grid_is_unknown():
  assert len(RoadGeometry().edge) != len(GRID_M)
  assert ENTRY_SPEED == pytest.approx(60 * CV.KPH_TO_MS)
