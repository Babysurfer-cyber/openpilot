"""Direct navigation observations must remain distinct from display projections."""

import pytest
from openpilot.cereal import log

from openpilot.selfdrive.carrot.navi_signal_assist import (NaviSignalAssist, NaviSignalRuntime,
  NaviSignalDecision, mode4_weighted_signal)


SOURCE = 'naver_traffic_signal_live_data'
BASE_WALL_MS = 1_800_000_000_000


def packet(receipt, state='RED', *, sequence=None, source_stamp=None, session='navigation', candidates=None):
  event = log.Event.new_message()
  event.init('carrotNavi')
  navi = event.carrotNavi
  navi.schemaVersion, navi.connected, navi.sessionId = 1, True, session
  sequence = round(receipt * 1000) if sequence is None else sequence
  source_stamp = BASE_WALL_MS + round(receipt * 1000) if source_stamp is None else source_stamp
  meta = dict(present=True, sequence=sequence, sourceTimestampMillis=source_stamp,
              receivedMonoTimeNanos=round(receipt * 1e9))
  navi.trafficSignal = dict(meta=meta, source=SOURCE)
  navi.signalHud = dict(meta=meta, directionMatchVerified=False,
    candidates=candidates if candidates is not None else [candidate('STRAIGHT', state)])
  navi.navigationStatus = dict(meta=meta, mode='guidance', guidanceActive=True, offRoute=False)
  navi.vehicle = dict(meta=meta, virtualGps=False)
  navi.laneCurrent = dict(meta=meta, roadCategory=8, roadCategoryValid=True)
  return navi


def candidate(direction, state, *, index=0, group=0):
  return dict(direction=direction, state=state, signalIndex=index, groupIndex=group,
              remainingValid=True, remainingSec=25)


def step(helper, now, navi, **changes):
  context = dict(mode=3, valid=True, received_s=now, enabled=True, drive=True,
                 speed=0., gas=False, brake=False, turning=False, departure=True)
  context.update(changes)
  return helper.update(now, navi, **context)


def red_hold(helper=None):
  helper = NaviSignalAssist() if helper is None else helper
  first = step(helper, 10., packet(10.))
  assert first.available and not first.confirmed and not first.hold
  confirmed = step(helper, 10.3, packet(10.3))
  assert confirmed.available and confirmed.confirmed and confirmed.hold
  return helper, confirmed


@pytest.mark.parametrize('state,color', [('RED', 'red'), ('YELLOW', 'yellow'), ('GREEN', 'green')])
def test_native_direct_source_and_current_straight_signal(state, color):
  helper = NaviSignalAssist()
  navi = packet(10., state)
  assert not navi.trafficSignal.visible  # Custom APK deliberately omits stock light fields.
  result = step(helper, 10., navi.as_reader())
  assert result.available and result.color == color and not result.confirmed
  assert result.session == 'navigation'
  assert not navi.signalHud.directionMatchVerified


def test_display_green_priority_cannot_replace_the_straight_red_reference():
  navi = packet(10., candidates=[candidate('LEFT', 'GREEN', index=1), candidate('STRAIGHT', 'RED')])
  result = step(NaviSignalAssist(), 10., navi)
  assert result.available and result.color == 'red'


@pytest.mark.parametrize('straight,left,color', [('RED', 'GREEN', 'green'), ('GREEN', 'RED', 'red'),
  ('GREEN', 'YELLOW', 'yellow')])
def test_explicit_left_reference_selects_the_protected_left_signal(straight, left, color):
  navi = packet(10., candidates=[candidate('STRAIGHT', straight), candidate('LEFT', left, index=1)])
  result = step(NaviSignalAssist(), 10., navi, direction='LEFT')
  assert result.available and result.color == color


@pytest.mark.parametrize('state', ['RED', 'YELLOW', 'GREEN'])
def test_left_without_a_protected_left_lamp_is_a_stop_reference_when_straight_is_present(state):
  result = step(NaviSignalAssist(), 10., packet(10., state), direction='LEFT')
  assert result.available and result.color == 'red' and result.reason == 'left_turn_not_allowed'
  assert not result.confirmed and not result.released


@pytest.mark.parametrize('state', ['RED_BLINK', 'YELLOW_BLINK', 'GREEN_BLINK'])
def test_blinking_left_signal_never_grants_a_green_reference(state):
  navi = packet(10., candidates=[candidate('STRAIGHT', 'GREEN'), candidate('LEFT', state, index=1)])
  result = step(NaviSignalAssist(), 10., navi, direction='LEFT')
  assert result.available and result.color == 'red' and result.reason == 'left_turn_not_allowed'


def test_left_reference_without_either_relevant_direction_falls_back_to_unknown():
  navi = packet(10., candidates=[candidate('RIGHT', 'GREEN')])
  result = step(NaviSignalAssist(), 10., navi, direction='LEFT')
  assert not result.available and result.color == 'unknown' and not result.hold


def test_changing_reference_direction_retires_only_the_navigation_owned_stop_without_green_permission():
  helper, _ = red_hold()
  for now in (10.4, 11.2):
    navi = packet(now, candidates=[candidate('STRAIGHT', 'RED'), candidate('LEFT', 'GREEN', index=1)])
    result = step(helper, now, navi, direction='LEFT')
    assert not result.hold and not result.released
  assert result.confirmed and result.color == 'green'
  # Returning to STRAIGHT cannot inherit either the previous stop or a green permission.
  for now in (11.3, 12.1):
    result = step(helper, now, packet(now, 'GREEN'))
    assert not result.hold and not result.released
  assert result.confirmed and not hasattr(result, 'green_confirmed')


def test_confirmed_protected_left_green_releases_only_its_own_missing_left_stop():
  helper = NaviSignalAssist()
  for now in (10., 10.3):
    result = step(helper, now, packet(now, 'GREEN'), direction='LEFT')
  assert result.confirmed and result.hold and result.color == 'red'
  for now in (10.4, 11.2):
    navi = packet(now, candidates=[candidate('STRAIGHT', 'RED'), candidate('LEFT', 'GREEN', index=1)])
    result = step(helper, now, navi, direction='LEFT')
    if now == 10.4:
      assert result.hold and not result.confirmed and not result.released
  assert result.confirmed and result.color == 'green' and not result.hold and result.released


@pytest.mark.parametrize('direction', ['STRAIGHT', 'LEFT'])
def test_array_reordering_does_not_change_the_same_movements_red_to_green_transition(direction):
  helper = NaviSignalAssist()
  for now in (10., 10.3):
    result = step(helper, now, packet(now, candidates=[candidate(direction, 'RED')]), direction=direction)
  assert result.hold
  other = 'LEFT' if direction == 'STRAIGHT' else 'STRAIGHT'
  for now in (10.4, 11.2):
    navi = packet(now, candidates=[candidate(other, 'RED'), candidate(direction, 'GREEN', index=1)])
    result = step(helper, now, navi, direction=direction)
  assert result.confirmed and result.color == 'green' and result.released and not result.hold


@pytest.mark.parametrize('case', [
  'schema', 'disconnected', 'session', 'source', 'direct_absent', 'hud_absent',
  'receipt_mismatch', 'sequence_mismatch', 'stamp_mismatch', 'legacy_global_red', 'stock_fallback_hybrid',
  'status_absent', 'status_stale', 'status_future', 'off_route', 'inactive_guidance',
  'simulation', 'virtual_gps', 'no_straight', 'blink', 'duplicate', 'mixed_groups',
])
def test_unusable_or_ambiguous_source_never_becomes_a_reference(case):
  navi = packet(10.)
  if case == 'schema':
    navi.schemaVersion = 0
  elif case == 'disconnected':
    navi.connected = False
  elif case == 'session':
    navi.sessionId = ''
  elif case == 'source':
    navi.trafficSignal.source = 'legacy'
  elif case == 'direct_absent':
    navi.trafficSignal.meta.present = False
  elif case == 'hud_absent':
    navi.signalHud.meta.present = False
  elif case == 'receipt_mismatch':
    navi.signalHud.meta.receivedMonoTimeNanos += 1
  elif case == 'sequence_mismatch':
    navi.signalHud.meta.sequence += 1
  elif case == 'stamp_mismatch':
    navi.signalHud.meta.sourceTimestampMillis += 1
  elif case == 'legacy_global_red':
    navi.trafficSignal.meta.present = False
    navi.signalHud.directionMatchVerified = False
  elif case == 'stock_fallback_hybrid':
    # Retained custom metadata must not make a subsequent stock projection a direct signal.
    navi.trafficSignal.visible = True
  elif case == 'status_absent':
    navi.navigationStatus.meta.present = False
  elif case == 'status_stale':
    navi.navigationStatus.meta.receivedMonoTimeNanos = 8_000_000_000
  elif case == 'status_future':
    navi.navigationStatus.meta.receivedMonoTimeNanos = 10_100_000_000
  elif case == 'off_route':
    navi.navigationStatus.offRoute = True
  elif case == 'inactive_guidance':
    navi.navigationStatus.guidanceActive = False
  elif case == 'simulation':
    navi.navigationStatus.mode = 'simulation'
  elif case == 'virtual_gps':
    navi.vehicle.virtualGps = True
  elif case == 'no_straight':
    navi.signalHud.candidates = [candidate('LEFT', 'GREEN')]
  elif case == 'blink':
    navi.signalHud.candidates[0].state = 'RED_BLINK'
  elif case == 'duplicate':
    navi.signalHud.candidates = [candidate('STRAIGHT', 'RED'), candidate('STRAIGHT', 'GREEN', index=1)]
  elif case == 'mixed_groups':
    navi.signalHud.candidates = [candidate('STRAIGHT', 'RED'), candidate('LEFT', 'GREEN', index=1, group=1)]
  result = step(NaviSignalAssist(), 10., navi)
  assert not result.available and not result.confirmed and not result.hold


@pytest.mark.parametrize('changes', [dict(mode=0), dict(mode=1), dict(mode=2), dict(valid=False),
  dict(drive=False), dict(turning=True), dict(gas=True),
  dict(received_s=8.9), dict(received_s=10.01), dict(speed=float('nan'))])
def test_vehicle_mode_and_service_context_gates(changes):
  result = step(NaviSignalAssist(), 10., packet(10.), **changes)
  assert not result.available and not result.hold


@pytest.mark.parametrize('age,available', [(0., True), (1., True), (1.000001, False)])
def test_service_receipt_age_boundary(age, available):
  result = step(NaviSignalAssist(), 10., packet(10.), received_s=10. - age)
  assert result.available is available


def test_source_age_boundary_is_independent_of_fresh_service_publication():
  helper = NaviSignalAssist()
  first = packet(10.)
  assert step(helper, 10., first).available
  assert step(helper, 11.5, first, received_s=11.5).available
  assert not step(helper, 11.500001, first, received_s=11.500001).available


def test_republishing_the_same_observation_does_not_manufacture_votes_or_freshness():
  helper = NaviSignalAssist()
  stamp = BASE_WALL_MS + 10_000
  for now, sequence in [(10., 1), (10.3, 2), (11., 3)]:
    result = step(helper, now, packet(now, sequence=sequence, source_stamp=stamp))
    assert result.available and not result.confirmed and not result.hold
  result = step(helper, 11.6, packet(11.6, sequence=4, source_stamp=stamp))
  assert not result.available and not result.confirmed and not result.hold


def test_repeated_service_frame_does_not_count_as_multiple_red_observations():
  helper = NaviSignalAssist()
  navi = packet(10.)
  for now in (10., 10.1, 10.3, 10.7):
    result = step(helper, now, navi)
    assert result.available and not result.confirmed and not result.hold


def test_real_publication_cadence_does_not_clear_confirmation_between_service_updates():
  helper = NaviSignalAssist()
  releases = 0
  for frame in range(101):
    now = 10. + frame * .05
    source = 10. + frame // 20  # SDK reports one new observation per second.
    service = 10. + (frame // 10) * .5  # Cereal publication is 2 Hz.
    state = 'RED' if source < 13. else 'GREEN'
    result = step(helper, now, packet(source, state), received_s=service)
    assert result.available, (frame, result)
    if 20 <= frame < 60:
      assert result.confirmed and result.hold
    if 60 <= frame < 80:
      assert result.hold and not result.released
    if frame >= 80:
      assert result.confirmed and not result.hold
    releases += result.released
  assert releases == 1


def test_red_latch_release_uses_distinct_green_observations_and_only_its_own_key():
  helper, first = red_hold()
  assert first.warn
  assert not step(helper, 10.35, packet(10.3)).warn
  green = step(helper, 10.4, packet(10.4, 'GREEN'))
  assert green.available and green.hold and not green.released and not green.confirmed
  green = step(helper, 11.2, packet(11.2, 'GREEN'))
  assert green.confirmed and green.released and not green.hold
  assert not hasattr(green, 'green_confirmed')  # No acceleration permission field.


@pytest.mark.parametrize('loss', ['missing', 'invalid', 'stale', 'future', 'other_session', 'reordered'])
def test_source_loss_or_new_source_cannot_release_a_latched_red(loss):
  helper, _ = red_hold()
  now, navi, changes = 10.5, packet(10.5, 'GREEN'), {}
  if loss == 'missing':
    navi = None
  elif loss == 'invalid':
    changes['valid'] = False
  elif loss == 'stale':
    navi = packet(8., 'GREEN')
  elif loss == 'future':
    navi = packet(10.6, 'GREEN')
  elif loss == 'other_session':
    for t in (10.5, 11.3):
      result = step(helper, t, packet(t, 'GREEN', session='new'))
    assert result.available and result.confirmed and result.hold and not result.released
    return
  elif loss == 'reordered':
    navi = packet(10.2, 'GREEN')
  result = step(helper, now, navi, **changes)
  assert result.hold and not result.released


def test_mode_reentry_requires_a_post_enable_observation():
  helper, _ = red_hold()
  assert not step(helper, 10.4, packet(10.4), mode=2).hold
  result = step(helper, 10.5, packet(10.4))
  assert not result.available and not result.hold
  result = step(helper, 10.6, packet(10.6))
  assert result.available and not result.confirmed


@pytest.mark.parametrize('condition', ['gas', 'departure', 'mode_off'])
def test_only_explicit_override_or_departure_retires_stop_memory(condition):
  helper, _ = red_hold()
  changes = {'gas': True} if condition == 'gas' else {'speed': 5 / 3.6 + .001} if condition == 'departure' else {'mode': 0}
  result = step(helper, 10.4, None, **changes)
  assert not result.hold
  if condition == 'gas':
    assert step(helper, 11., packet(11.)).reason == 'driver_cooldown'


def test_brake_does_not_turn_an_existing_red_latch_into_release_permission():
  helper, _ = red_hold()
  result = step(helper, 10.4, packet(10.4), brake=True)
  assert result.hold and not result.warn and not result.released


def test_native_schema_roundtrip_preserves_provenance_and_observation_order():
  navi = packet(10., candidates=[candidate('LEFT', 'GREEN', index=1), candidate('STRAIGHT', 'RED')])
  event = log.Event.new_message()
  event.carrotNavi = navi
  with log.Event.from_bytes(event.to_bytes()) as decoded:
    result = step(NaviSignalAssist(), 10., decoded.carrotNavi)
    assert result.available and result.color == 'red'


@pytest.mark.parametrize('direction,left,color', [
  ('STRAIGHT', 'GREEN', 'red'), ('LEFT', 'GREEN', 'green'),
  ('LEFT', 'RED', 'red'), ('LEFT', None, 'red'),
])
def test_apk_json_through_production_payload_and_native_cereal_selects_the_movement(direction, left, color):
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload

  helper = NaviSignalAssist()
  for now in (10., 11.):
    signals = [dict(direction='STRAIGHT', state='RED' if left else 'GREEN', group_index=0, signal_index=0)]
    if left:
      signals.append(dict(direction='LEFT', state=left, group_index=0, signal_index=1))

    def record(value, now=now):
      return dict(present=True, value=value, sequence=round(now * 1000),
                  source_timestamp_ms=BASE_WALL_MS + round(now * 1000), received_mono_ns=round(now * 1e9))

    snapshot = dict(connected=True, session_id='actual-custom-payload', generation=1, items={
      'traffic_signal': record(dict(schema_version=1, source=SOURCE, vehicle_control_allowed=False,
                                   direction_match_verified=False, signals=signals)),
      'navigation_status': record(dict(mode='guidance', guidance_active=True, off_route=False)),
    })
    event = log.Event.new_message()
    event.init('carrotNavi')
    event.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=round(now * 1e9))
    with log.Event.from_bytes(event.to_bytes()) as decoded:
      result = step(helper, now, decoded.carrotNavi, direction=direction)
  assert result.available and result.confirmed and result.color == color
  assert result.hold is (color == 'red')


@pytest.mark.parametrize('category,valid_category,suspended', [(0, True, True), (1, True, True),
  (0, False, False), (8, True, False)])
def test_explicit_motorway_guard_does_not_confuse_unknown_zero_with_a_motorway(category, valid_category, suspended):
  navi = packet(10.)
  navi.laneCurrent.roadCategory = category
  navi.laneCurrent.roadCategoryValid = valid_category
  result = step(NaviSignalAssist(), 10., navi)
  assert result.available is (not suspended)


def test_same_wire_sequence_cannot_carry_a_new_source_observation():
  helper = NaviSignalAssist()
  assert step(helper, 10., packet(10., sequence=1)).available
  result = step(helper, 10.3, packet(10.3, sequence=1))
  assert not result.available and not result.confirmed and not result.hold


def test_nonfinite_clock_on_mode_entry_still_requires_post_enable_data_after_recovery():
  helper = NaviSignalAssist()
  assert not step(helper, float('nan'), None).available
  result = step(helper, 10., packet(9.9))
  assert not result.available and not result.hold
  assert step(helper, 10.1, packet(10.1)).available


class RuntimeInputs(dict):
  def __init__(self, receipt=10., *, valid=True):
    super().__init__(carrotNavi=packet(receipt))
    self.seen = self.alive = self.freq_ok = {'carrotNavi': True}
    self.valid = {'carrotNavi': valid}
    self.recv_time = {'carrotNavi': receipt}
    self.updates = []

  def update(self, timeout):
    self.updates.append(timeout)


def test_optional_runtime_is_lazy_and_never_subscribes_outside_mode_three():
  calls = []
  sm = RuntimeInputs()
  runtime = NaviSignalRuntime(sm_factory=lambda: calls.append('created') or sm)
  assert runtime.read(2, 10.)[:3] == (None, False, 0.)
  assert not calls
  navi, valid, receipt, now = runtime.read(3, 10.)
  assert navi is sm['carrotNavi'] and valid and receipt == now == 10.
  assert calls == ['created'] and sm.updates == [0]
  assert runtime.read(0, 10.1)[:3] == (None, False, 0.)
  assert runtime.sm is None


def test_optional_runtime_missing_service_returns_unavailable():
  runtime = NaviSignalRuntime(sm_factory=dict)
  navi, valid, receipt, now = runtime.read(3, 10.)
  assert navi is None and not valid and receipt == 0. and now == 10.


def test_fresh_optional_service_is_usable_before_frequency_tracker_warms_up():
  sm = RuntimeInputs()
  sm.freq_ok = {'carrotNavi': False}
  navi, valid, receipt, now = NaviSignalRuntime(sm_factory=lambda: sm).read(3, 10.)
  assert navi is sm['carrotNavi'] and valid and receipt == now == 10.



@pytest.mark.parametrize('state,color', [('RED','red'), ('YELLOW','yellow'), ('GREEN','green')])
def test_mode_four_is_fresh_navigation_reference_only_even_without_guidance(state, color):
  helper = NaviSignalAssist()
  navi = packet(10., state)
  navi.navigationStatus.mode = 'safe_driving'
  navi.navigationStatus.guidanceActive = False
  for now in (10., 10.1):
    result = step(helper, now, navi, mode=4, enabled=False, speed=15.)
    assert result.available and result.color == color
    assert not result.confirmed and not result.hold and not result.warn and not result.released
    assert result.reason == 'navigation_reference_only'
    assert not helper.hold


ROUTE_GUIDANCE = dict(mode='guidance', guidanceActive=True, offRoute=False, routePresent=True)
SAFE_DRIVING = [
  # What the custom CarrotNM APK reports during SafeGuiding (안심주행): only routePresent differs.
  pytest.param(dict(mode='guidance', guidanceActive=True, offRoute=False, routePresent=False), id='apk_safe_guiding'),
  # An APK that reports safe driving explicitly.
  pytest.param(dict(mode='safe_driving', guidanceActive=False, offRoute=False, routePresent=False),
               id='explicit_safe_driving'),
]
# Standstill red (hold + departure warning), green release, then a moving red.
SIGNAL_SEQUENCE = [
  (10.0, 'RED', 0.), (10.3, 'RED', 0.), (10.4, 'RED', 0.),
  (10.5, 'GREEN', 0.), (11.3, 'GREEN', 0.),
  (12.0, 'RED', 10.), (12.3, 'RED', 10.),
]


def with_status(navi, status):
  for name, value in status.items():
    setattr(navi.navigationStatus, name, value)
  return navi


def run_sequence(status, **changes):
  helper = NaviSignalAssist()
  return [step(helper, now, with_status(packet(now, state), status), **dict(dict(speed=speed), **changes))
          for now, state, speed in SIGNAL_SEQUENCE]


@pytest.mark.parametrize('status', SAFE_DRIVING)
@pytest.mark.parametrize('mode,enabled', [(3, True), (3, False), (4, True), (4, False)])
def test_safe_driving_signal_decisions_are_identical_to_route_guidance(status, mode, enabled):
  guided = run_sequence(ROUTE_GUIDANCE, mode=mode, enabled=enabled)
  safe = run_sequence(status, mode=mode, enabled=enabled)
  assert safe == guided
  assert safe[1].confirmed and safe[1].color == 'red'
  assert safe[4].confirmed and safe[4].color == 'green'
  assert safe[-1].confirmed and safe[-1].color == 'red'
  if mode == 3 and enabled:
    # The route-guidance stop actions now apply in safe driving too.
    assert safe[1].hold and safe[1].warn and safe[4].released
  else:
    assert not any(d.hold or d.warn or d.released for d in safe)
    assert all(d.reason in ('navigation_reference_only', 'repeated_or_stale_source') or not d.available for d in safe)


@pytest.mark.parametrize('status', SAFE_DRIVING)
def test_mode_three_red_hold_continues_when_route_guidance_becomes_safe_driving(status):
  helper = NaviSignalAssist()
  for now in (10., 10.3):
    guided = step(helper, now, with_status(packet(now, 'RED'), ROUTE_GUIDANCE))
  assert guided.confirmed and guided.hold and helper.hold
  for now in (10.4, 10.6):
    safe = step(helper, now, with_status(packet(now, 'RED'), status))
    assert safe.available and safe.confirmed and safe.hold and helper.hold
  for now in (10.7, 11.5):
    safe = step(helper, now, with_status(packet(now, 'GREEN'), status))
  assert safe.confirmed and safe.color == 'green' and safe.released and not helper.hold


@pytest.mark.parametrize('status', [
  dict(mode='guidance', guidanceActive=True, offRoute=True),
  dict(mode='safe_driving', guidanceActive=False, offRoute=True),
  dict(mode='simulation', guidanceActive=True, offRoute=False),
  dict(mode='safe_driving', guidanceActive=True, offRoute=False),
  dict(mode='guidance', guidanceActive=False, offRoute=False),
])
def test_mode_three_rejects_off_route_simulated_or_inconsistent_navigation_status(status):
  result = step(NaviSignalAssist(), 10., with_status(packet(10., 'RED'), status), mode=3)
  assert not result.available and result.reason == 'not_live_guidance'


def test_mode_three_inactive_cruise_reads_navigation_but_never_holds_or_releases():
  helper = NaviSignalAssist()
  for now in (10., 10.8):
    result = step(helper, now, packet(now, 'RED'), mode=3, enabled=False, speed=0.)
  assert result.available and result.confirmed and result.color == 'red'
  assert not result.hold and not result.warn and not result.released
  assert not helper.hold
  assert mode4_weighted_signal('green', result).eligible


@pytest.mark.parametrize('status', SAFE_DRIVING)
def test_mode_three_safe_driving_requires_fresh_explicit_navigation_status(status):
  navi = with_status(packet(10., 'GREEN'), status)
  navi.navigationStatus.meta.receivedMonoTimeNanos = int(8. * 1e9)
  result = step(NaviSignalAssist(), 10., navi, mode=3)
  assert not result.available and result.reason == 'not_live_guidance'


@pytest.mark.parametrize('changes', [
  dict(received_s=8.),
  dict(valid=False),
  dict(drive=False),
  dict(turning=True),
])
def test_mode_four_never_shows_invalid_context(changes):
  result = step(NaviSignalAssist(), 10., packet(10.), mode=4, **changes)
  assert not result.available and not result.hold and not result.released


def test_mode_four_rejects_stale_direct_signal_even_if_service_is_fresh():
  result = step(NaviSignalAssist(), 12., packet(10.), mode=4, received_s=12.)
  assert not result.available and result.reason == 'source_stale'


def test_mode_four_keeps_left_permission_veto_separate_from_wire_lamps():
  navi = packet(10., 'GREEN')
  result = step(NaviSignalAssist(), 10., navi,
                mode=4, direction='LEFT')
  assert result.available and result.color == 'red' and result.direction_verified
  assert result.reason == 'left_turn_not_allowed'
  assert len(navi.signalHud.candidates) == 1 and navi.signalHud.candidates[0].state == 'GREEN'
  assert not navi.signalHud.directionMatchVerified
  assert not result.hold and not result.warn


def test_mode_three_stopped_red_does_not_carry_a_veto_into_mode_four():
  helper, decision = red_hold()
  assert decision.hold
  result = step(helper, 10.4, packet(10.4, 'RED'), mode=4, enabled=False)
  assert result.available and result.color == 'red'
  assert not result.hold and not result.warn and not result.released
  assert not helper.hold and helper.release_key is None


def test_mode_four_subscribes_without_mode_three_controls():
  sm = RuntimeInputs()
  runtime = NaviSignalRuntime(sm_factory=lambda: sm)
  navi, valid, received_s, now = runtime.read(4, 10.)
  assert navi is sm['carrotNavi'] and valid and received_s == now == 10.
  assert runtime.read(0, 10.1)[:3] == (None, False, 0.)
  assert runtime.sm is None



@pytest.mark.parametrize('color,delta', [('RED', .3), ('YELLOW', .3), ('GREEN', .8)])
def test_mode_four_requires_distinct_confirmed_navigation_updates(color, delta):
  helper = NaviSignalAssist()
  first = step(helper, 10., packet(10., color), mode=4)
  duplicate = step(helper, 10.1, packet(10., color), mode=4, received_s=10.1)
  second = step(helper, 10.+delta, packet(10.+delta, color), mode=4)
  assert first.available and duplicate.available and not first.confirmed and not duplicate.confirmed
  assert second.available and second.confirmed and second.color == color.lower()
  assert all(not d.hold and not d.warn and not d.released for d in (first, duplicate, second))


def test_mode_four_rejects_out_of_order_nav_and_revokes_confirmation():
  helper = NaviSignalAssist()
  step(helper, 10., packet(10., 'RED'), mode=4)
  confirmed = step(helper, 10.3, packet(10.3, 'RED'), mode=4)
  assert confirmed.confirmed
  stale = step(helper, 10.4, packet(10.1, 'RED'), mode=4)
  assert not stale.available and not stale.confirmed and not stale.hold
  recovery = step(helper, 10.5, packet(10.5, 'RED'), mode=4)
  assert recovery.available and not recovery.confirmed


def test_mode_four_changed_nav_color_requires_fresh_confirmation_again():
  helper = NaviSignalAssist()
  step(helper, 10., packet(10., 'RED'), mode=4)
  assert step(helper, 10.3, packet(10.3, 'RED'), mode=4).confirmed
  changed = step(helper, 10.5, packet(10.5, 'GREEN'), mode=4)
  assert changed.available and changed.color == 'green' and not changed.confirmed
  assert not changed.hold and not changed.released
  confirmed = step(helper, 11.3, packet(11.3, 'GREEN'), mode=4)
  assert confirmed.confirmed and not confirmed.released



def test_mode_four_clock_rollback_retires_confirmation_without_a_hold():
  helper = NaviSignalAssist()
  step(helper, 10., packet(10., 'RED'), mode=4)
  assert step(helper, 10.3, packet(10.3, 'RED'), mode=4).confirmed
  rollback = step(helper, 10.2, packet(10.2, 'RED'), mode=4)
  assert not rollback.available and rollback.reason == 'clock_discontinuity'
  assert not rollback.hold and not rollback.released
  fresh = step(helper, 10.4, packet(10.4, 'RED'), mode=4)
  assert fresh.available and not fresh.confirmed



@pytest.mark.parametrize('distance,verified,confirmed,eligible', [
  (-1, True, True, True),
  (0, True, True, True),
  (1, True, True, True),
  (50, True, True, True),
  (51, True, True, True),
  (500, True, True, True),
  (10, False, True, False),
  (10, True, False, False),
])
def test_70_30_vote_requires_confirmed_locally_matched_signal_not_distance(distance, verified, confirmed, eligible):
  navi = NaviSignalDecision(available=True, confirmed=confirmed, color='red',
    distance_m=distance, distance_valid=distance >= 0, direction_verified=verified)
  vote = mode4_weighted_signal('green', navi)
  assert vote.eligible is eligible
  assert vote.safe_state == ('off' if eligible else 'green')
  assert vote.nav_weight == (.7 if eligible else 0.)
  assert vote.comma_weight == (.3 if eligible else 1.)
  assert vote.preferred == ('red' if eligible else 'green')


@pytest.mark.parametrize('comma,safe', [('off', 'off'), ('red', 'red'), ('green', 'green')])
def test_confirmed_nav_green_is_unconditionally_preferred_for_recognition_not_control(comma, safe):
  # Priority is GREEN even when the model says RED or has no classification.
  nav = NaviSignalDecision(available=True, confirmed=True, color='green',
                           distance_m=-1, distance_valid=False, direction_verified=True)
  vote = mode4_weighted_signal(comma, nav)
  assert vote.eligible and vote.preferred == 'green'
  assert vote.nav_weight == .7 and vote.comma_weight == .3
  assert vote.safe_state == safe  # Never turn missing distance into a red-stop release.


def test_70_30_categorical_vote_cannot_override_an_existing_red_stop():
  nav_green = NaviSignalDecision(available=True, confirmed=True, color='green',
    distance_m=20, distance_valid=True, direction_verified=True)
  vote = mode4_weighted_signal('red', nav_green)
  assert vote.eligible
  assert vote.nav_weight == .7 and vote.comma_weight == .3
  assert vote.preferred == 'green' and vote.safe_state == 'red'
  assert mode4_weighted_signal('off', nav_green).safe_state == 'off'


def test_70_30_missing_distance_still_uses_confirmed_locally_matched_red():
  helper = NaviSignalAssist()
  navi = packet(10., 'RED')
  first = step(helper, 10., navi, mode=4)
  confirmed = step(helper, 10.3, packet(10.3, 'RED'), mode=4)
  assert not first.confirmed and confirmed.confirmed
  assert not confirmed.distance_valid and confirmed.direction_verified
  assert not navi.signalHud.directionMatchVerified
  vote = mode4_weighted_signal('green', confirmed)
  assert vote.eligible and vote.preferred == 'red' and vote.safe_state == 'off'


def test_typed_receiver_keeps_explicit_signal_distance_validity():
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload
  from openpilot.cereal import log
  def record(value, *, t=10.):
    return dict(present=True, value=value, sequence=10000,
      source_timestamp_ms=BASE_WALL_MS+10000, received_mono_ns=round(t*1e9))
  def build(value):
    snapshot = dict(connected=True, session_id='distance-gate', generation=1, items={
      'traffic_signal':record(dict(schema_version=1, source=SOURCE,
        vehicle_control_allowed=False, direction_match_verified=True,
        signals=[dict(direction='STRAIGHT', state='RED', group_index=0, signal_index=0)], **value)),
      'navigation_status':record(dict(mode='safe_driving', guidance_active=False, off_route=False)),
    })
    msg = log.Event.new_message()
    msg.init('carrotNavi')
    msg.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=int(10e9))
    return msg
  missing = build({})
  zero = build({'distance_m':0})
  at50 = build({'distance_m':50})
  beyond = build({'distance_m':51})
  with log.Event.from_bytes(missing.to_bytes()) as parsed:
    assert not parsed.carrotNavi.trafficSignal.distanceValid
  for msg, expected in ((zero,0),(at50,50),(beyond,51)):
    with log.Event.from_bytes(msg.to_bytes()) as parsed:
      sig = parsed.carrotNavi.trafficSignal
      assert sig.distanceValid and sig.distanceM == expected


def distance_only_message(receipt, fields):
  """The distance APK supplies no verified lane/approach association."""
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload

  def record(value):
    return dict(present=True, value=value, sequence=round(receipt * 1000),
      source_timestamp_ms=BASE_WALL_MS + round(receipt * 1000),
      received_mono_ns=round(receipt * 1e9))

  snapshot = dict(connected=True, session_id='distance-only-apk', generation=1, items={
    'traffic_signal': record(dict(schema_version=1, source=SOURCE,
      vehicle_control_allowed=False, direction_match_verified=False,
      signals=[dict(direction='STRAIGHT', state='GREEN', group_index=0, signal_index=0)], **fields)),
    'navigation_status': record(dict(mode='guidance', guidance_active=True, off_route=False)),
  })
  message = log.Event.new_message()
  message.init('carrotNavi')
  message.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=round(receipt * 1e9))
  return message


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('distance', [0, 30, 50])
def test_distance_only_apk_preserves_distance_and_locally_matches_movement(mode, distance):
  helper = NaviSignalAssist()
  for receipt in (10., 10.8):
    message = distance_only_message(receipt, {'distance_m': distance})
    with log.Event.from_bytes(message.to_bytes()) as decoded:
      navi = decoded.carrotNavi
      assert navi.trafficSignal.distanceValid
      assert navi.trafficSignal.distanceM == distance
      assert not navi.signalHud.directionMatchVerified
      decision = step(helper, receipt, navi, mode=mode, speed=2.)

  # The branch matches the selected movement itself; the original APK flag
  # remains false. A rolling release still requires the caller's own gates.
  assert decision.available and decision.confirmed and decision.color == 'green'
  assert decision.distance_valid and decision.distance_m == distance
  assert decision.direction_verified
  vote = mode4_weighted_signal('red', decision, allow_green_release=True)
  assert vote.eligible and vote.safe_state == 'green'
  assert mode4_weighted_signal('red', decision).safe_state == 'red'


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('fields', [
  {}, {'distance_m': None}, {'distance_m': False}, {'distance_m': '30'},
  {'distance_m': 30.0}, {'distance_m': float('nan')}, {'distance_m': float('inf')},
  {'distance_m': -1}, {'distance_m': 100_001},
])
def test_distance_only_apk_invalid_distance_never_becomes_zero_meter_evidence(mode, fields):
  helper = NaviSignalAssist()
  for receipt in (10., 10.8):
    message = distance_only_message(receipt, fields)
    with log.Event.from_bytes(message.to_bytes()) as decoded:
      navi = decoded.carrotNavi
      assert not navi.trafficSignal.distanceValid
      assert not navi.signalHud.directionMatchVerified
      decision = step(helper, receipt, navi, mode=mode, speed=2.)

  assert decision.available and decision.confirmed and decision.color == 'green'
  assert not decision.distance_valid and decision.distance_m == -1
  assert decision.direction_verified
  vote = mode4_weighted_signal('red', decision, allow_green_release=True)
  assert vote.eligible and vote.preferred == 'green' and vote.safe_state == 'red'
  # Distance-free navigation preference never becomes distance-free green release.


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('direction,candidates,expected', [
  ('STRAIGHT', [candidate('STRAIGHT', 'GREEN'), candidate('LEFT', 'RED', index=1)], 'green'),
  ('LEFT', [candidate('STRAIGHT', 'RED'), candidate('LEFT', 'GREEN', index=1)], 'green'),
  ('LEFT', [candidate('STRAIGHT', 'GREEN')], 'red'),
  ('LEFT', [candidate('STRAIGHT', 'GREEN'), candidate('LEFT', 'GREEN_BLINK', index=1)], 'red'),
  ('STRAIGHT', [candidate('LEFT', 'GREEN')], None),
  ('RIGHT', [candidate('RIGHT', 'GREEN')], None),
  ('UNKNOWN', [candidate('STRAIGHT', 'GREEN')], None),
  ('STRAIGHT', [candidate('STRAIGHT', 'GREEN_BLINK')], None),
  ('STRAIGHT', [candidate('STRAIGHT', 'GREEN'), candidate('STRAIGHT', 'RED', index=1)], None),
  ('STRAIGHT', [candidate('STRAIGHT', 'GREEN'), candidate('LEFT', 'RED', index=1, group=1)], None),
])
def test_local_movement_match_selects_driver_direction_and_rejects_ambiguity(mode, direction, candidates, expected):
  helper = NaviSignalAssist()
  for receipt in (10., 10.8):
    navi = packet(receipt, candidates=candidates)
    navi.trafficSignal.distanceM = 30
    navi.trafficSignal.distanceValid = True
    decision = step(helper, receipt, navi, mode=mode, direction=direction, speed=2.)
    assert not navi.signalHud.directionMatchVerified

  if expected is None:
    assert not decision.available and not decision.direction_verified
    assert not mode4_weighted_signal('red', decision, allow_green_release=True).eligible
  else:
    assert decision.available and decision.confirmed and decision.color == expected
    assert decision.distance_valid and decision.direction_verified
    vote = mode4_weighted_signal('green', decision)
    assert vote.eligible and vote.safe_state == ('off' if expected == 'red' else 'green')



@pytest.mark.parametrize('comma', ['off', 'red'])
def test_confirmed_nav_green_can_replace_rolling_model_unknown_or_red_only_with_verification(comma):
  valid = NaviSignalDecision(available=True, confirmed=True, color='green',
                             distance_m=30, distance_valid=True, direction_verified=True)
  without_distance = NaviSignalDecision(available=True, confirmed=True, color='green',
                                        distance_m=-1, distance_valid=False, direction_verified=True)
  assert mode4_weighted_signal(comma, valid).safe_state == comma
  granted = mode4_weighted_signal(comma, valid, allow_green_release=True)
  assert granted.eligible and granted.preferred == 'green' and granted.safe_state == 'green'
  denied = mode4_weighted_signal(comma, without_distance, allow_green_release=True)
  assert denied.eligible and denied.preferred == 'green' and denied.safe_state == comma


def test_70_30_green_vote_can_release_only_when_caller_explicitly_allows():
  nav_green = NaviSignalDecision(available=True, confirmed=True, color='green',
    distance_m=30, distance_valid=True, direction_verified=True)
  guarded = mode4_weighted_signal('red', nav_green)
  assert guarded.eligible and guarded.preferred == 'green' and guarded.safe_state == 'red'
  allowed = mode4_weighted_signal('red', nav_green, allow_green_release=True)
  assert allowed.eligible and allowed.nav_weight == .7 and allowed.comma_weight == .3
  assert allowed.preferred == 'green' and allowed.safe_state == 'green'
  assert mode4_weighted_signal('off', nav_green, allow_green_release=True).safe_state == 'green'
  assert mode4_weighted_signal('off', nav_green).safe_state == 'off'


@pytest.mark.parametrize('distance,direction_verified,confirmed,expected', [
  (50, True, True, 'green'),
  (51, True, True, 'green'),
  (30, False, True, 'red'),
  (30, True, False, 'red'),
  (-1, True, True, 'red'),
])
def test_mode_four_green_release_requires_valid_distance_direction_and_confirmation(
    distance, direction_verified, confirmed, expected):
  nav_green = NaviSignalDecision(available=True, confirmed=confirmed, color='green',
    distance_m=distance, distance_valid=distance >= 0,
    direction_verified=direction_verified)
  result = mode4_weighted_signal('red', nav_green, allow_green_release=True)
  assert result.safe_state == expected
  assert result.eligible == (direction_verified and confirmed)


def countdown(helper, start, seconds, *, state='RED', mode=4, step_s=.5, **changes):
  """Feed one RED candidate per entry of seconds (None: the app sends no countdown)."""
  result = None
  for i, left in enumerate(seconds):
    now = start + i * step_s
    lamp = candidate('STRAIGHT', state)
    lamp.update(remainingValid=left is not None, remainingSec=left or 0)
    result = step(helper, now, packet(now, candidates=[lamp]), mode=mode, **changes)
  return result, start + len(seconds) * step_s


@pytest.mark.parametrize('mode', [3, 4])
@pytest.mark.parametrize('last', [1, 2, 3])
def test_red_whose_countdown_ended_no_longer_overrides_a_model_green(mode, last):
  helper = NaviSignalAssist()
  before, now = countdown(helper, 10., [last + 1, last], mode=mode)
  assert before.confirmed and not before.countdown_ended
  assert mode4_weighted_signal('green', before).safe_state == 'off'
  after, _ = countdown(helper, now, [None], mode=mode)
  assert after.color == 'red' and after.confirmed and after.countdown_ended
  for model in ('green', 'off', 'red'):  # The model decides alone; navigation adds no green.
    vote = mode4_weighted_signal(model, after, allow_green_release=True)
    assert not vote.eligible and vote.safe_state == vote.preferred == model


@pytest.mark.parametrize('seconds', [
  [None] * 8,          # This red never had a countdown.
  [25, 24, None],      # Lost with time left: missing data, not the end.
  [5, 4, None],
  [2, 1, None, 90],    # A new countdown is another red.
  [2, 1] + [None] * 14,  # Still red long after the end, e.g. the next signal.
])
def test_other_reds_without_a_countdown_keep_their_veto(seconds):
  result, _ = countdown(NaviSignalAssist(), 10., seconds)
  assert result.confirmed and not result.countdown_ended
  assert mode4_weighted_signal('green', result).safe_state == 'off'


def test_zero_seconds_left_is_an_ended_countdown():
  result, _ = countdown(NaviSignalAssist(), 10., [2, 1, 0])
  assert result.countdown_ended


@pytest.mark.parametrize('gap,ended', [(1.6, True), (4., True), (7., False)])
def test_short_source_gap_on_the_change_does_not_forget_the_countdown(gap, ended):
  helper = NaviSignalAssist()
  _, now = countdown(helper, 10., [2, 1])
  stale = step(helper, now - .5 + gap - .05, packet(now - .5), mode=4, received_s=now - .5 + gap - .05)
  assert not stale.available  # The old packet has expired before the next one arrives.
  result, _ = countdown(helper, now - .5 + gap, [None, None])
  assert result.confirmed and result.countdown_ended is ended


def test_mode_change_starts_without_an_old_countdown():
  helper = NaviSignalAssist()
  _, now = countdown(helper, 10., [2, 1], mode=3)
  result, _ = countdown(helper, now, [None, None, None], mode=4)
  assert result.confirmed and not result.countdown_ended


@pytest.mark.parametrize('between', ['GREEN', 'YELLOW'])
def test_another_color_retires_the_ended_countdown(between):
  helper = NaviSignalAssist()
  _, now = countdown(helper, 10., [2, 1, None])
  result, now = countdown(helper, now, [None, None], state=between)
  assert result.color == between.lower() and not result.countdown_ended
  result, _ = countdown(helper, now, [None, None])
  assert result.confirmed and not result.countdown_ended


def test_ended_countdown_belongs_to_its_own_navigation_session():
  helper = NaviSignalAssist()
  _, now = countdown(helper, 10., [2, 1, None])
  lamp = candidate('STRAIGHT', 'RED')
  lamp.update(remainingValid=False, remainingSec=0)
  for i in range(2):
    result = step(helper, now + i * .5, packet(now + i * .5, session='another', candidates=[lamp]), mode=4)
  assert result.confirmed and not result.countdown_ended


def test_left_turn_veto_without_a_left_lamp_ignores_the_straight_countdown():
  helper = NaviSignalAssist()
  result, _ = countdown(helper, 10., [2, 1, None, None], direction='LEFT')
  assert result.color == 'red' and result.reason == 'left_turn_not_allowed' and not result.countdown_ended


def test_mode_three_departure_hold_outlives_the_countdown_until_green():
  helper = NaviSignalAssist()
  result, now = countdown(helper, 10., [2, 1, None, None], mode=3)
  assert result.countdown_ended and result.hold and not result.released
  result, _ = countdown(helper, now, [None] * 3, state='GREEN', mode=3)
  assert result.released and not result.hold
