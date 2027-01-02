"""Auto-mode policies through real button handling and the full cruise update."""

from pathlib import Path

import pytest

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.car.tests.test_can_cruise_recovery import integrated_drive as integrated_drive


@pytest.fixture
def auto_drive(request, monkeypatch):
  drive = request.getfixturevalue("integrated_drive")
  helper = drive.helper
  drive.settings = {'MyDrivingMode': 5}
  original_get_int = helper.params.get_int
  monkeypatch.setattr(helper.params, 'get_int',
                      lambda key: drive.settings.get(key, original_get_int(key)))
  helper.update_params(True)
  helper.current_driving_mode = 5
  helper.frame = 1001
  helper.enabled_last = True
  drive.state.navDataValid = drive.state.speedLimitDataValid = True
  # Establish an ongoing mode-5 session using the public update path. Individual
  # cases can then seed a prior driver set speed without testing mode entry too.
  configure(drive, speed=110., pure=100., mixed=100.)
  step(drive, .5)
  return drive


def configure(drive, *, speed=100., pure=100., mixed=50., prior=100., offset=10.):
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = speed
  helper.auto_prev_limit = prior
  helper.auto_speed_offset = offset
  helper.nRoadLimitSpeed = pure
  drive.state.navSpeedLimit = pure
  drive.state.speedLimit = mixed
  drive.state.navLinkClass = 1
  drive.state.navTollExist = 0
  drive.state.mapSource = 0
  return helper


def step(drive, now):
  drive.step(now, full_update=True)
  assert 'Auto Mode Error:' not in drive.helper.log
  return float(drive.helper.v_cruise_kph)


def tap(drive, now, button='accelCruise'):
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=True)]
  step(drive, now)
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=False)]
  speed = step(drive, now + .01)
  drive.state.buttonEvents = []
  return speed


@pytest.mark.parametrize('link_class', (0, 1))
def test_automatic_drop_below_90_keeps_same_road_source(auto_drive, link_class):
  drive = auto_drive
  configure(drive, speed=100., pure=70., mixed=50., prior=100.)
  drive.state.navLinkClass = link_class
  assert step(drive, 1.) == 85.
  for index in range(1, 30):
    assert step(drive, 1. + index * .01) == 85.
  assert drive.helper.auto_prev_limit == 70.


def test_cancel_press_and_hold_block_auto_changes_before_enabled_feedback(auto_drive):
  drive = auto_drive
  configure(drive, speed=50., pure=100., prior=60.)
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='cancel', pressed=True)]
  assert step(drive, 1.) == 50.
  drive.state.buttonEvents = []
  for index in range(1, 5):
    assert step(drive, 1. + index * .01) == 50.
  assert drive.control.enabled


def test_stale_navigation_cannot_revive_an_old_limit_after_reconnecting_with_zero(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=100., pure=100., prior=100.)
  assert step(drive, 1.) == 100.
  drive.state.navDataValid = False
  assert step(drive, 1.01) == 100.
  drive.state.navDataValid = True
  drive.state.navSpeedLimit = 0.
  helper.auto_prev_limit = 80.
  assert step(drive, 1.02) == 100.
  assert helper.auto_prev_limit == 80.


def test_ordinary_right_lane_change_does_not_authorize_mixed_mainline_limit(auto_drive):
  drive = auto_drive
  configure(drive)
  assert step(drive, 1.) == 100.
  drive.state.rightBlinker = True
  for index in range(1, 20):
    assert step(drive, 1. + index * .01) == 100.
  drive.state.rightBlinker = False
  assert step(drive, 1.21) == 100.
  assert drive.helper.auto_prev_limit == 100.


def test_confirmed_ic_or_jc_still_allows_mixed_limit(auto_drive):
  drive = auto_drive
  configure(drive)
  drive.state.navLinkClass = 2
  assert step(drive, 1.) == 75.
  assert drive.helper.auto_prev_limit == 50.
  assert step(drive, 1.01) == 75.


def test_missing_pure_limit_never_falls_back_to_adjacent_road_on_mainline(auto_drive):
  drive = auto_drive
  configure(drive, pure=0., mixed=30.)
  assert step(drive, 1.) == 100.
  assert step(drive, 1.01) == 100.


def test_toll_signal_does_not_reduce_or_restore_an_unchanged_setpoint(auto_drive):
  drive = auto_drive
  helper = configure(drive)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  for index in range(1, 20):
    assert step(drive, 1. + index * .01) == 100.
  assert helper.auto_prev_limit == 100.
  drive.state.navTollExist = 0
  assert step(drive, 1.21) == 100.


def test_real_speed_button_during_toll_remains_authoritative_after_exit(auto_drive):
  drive = auto_drive
  helper = configure(drive)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  manual_speed = tap(drive, 1.1)
  assert manual_speed == 101.
  assert helper.auto_prev_limit == 100.
  drive.state.navTollExist = 0
  assert step(drive, 1.2) == manual_speed


def test_toll_entry_never_increases_an_already_low_set_speed(auto_drive):
  drive = auto_drive
  # The driver may select 20, but a road limit below 30 is invalid input.
  # Use a valid unchanged road limit to isolate the toll observation.
  configure(drive, speed=20., pure=30., mixed=30., prior=30.)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 20.
  drive.state.navTollExist = 0
  assert step(drive, 1.01) == 20.


def test_toll_signal_does_not_apply_an_auto_ceiling_to_manual_speed(auto_drive):
  drive = auto_drive
  configure(drive, speed=120., mixed=100.)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 120.
  assert step(drive, 1.01) == 120.
  drive.state.navTollExist = 0
  assert step(drive, 1.02) == 120.


def test_other_automatic_acceleration_cannot_override_mode5_target(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=120., pure=100., mixed=100., prior=80.)
  helper.autoSpeedUptoRoadSpeedLimit = 1.2
  drive.sm.data['radarState'].leadOne = dict(status=True, dRel=20., vLeadK=36.)
  assert step(drive, 1.) == 110.
  for index in range(1, 20):
    assert step(drive, 1. + index * .01) == 110.


def test_model_speed_acceleration_cannot_override_mode5_target(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=120., pure=120., mixed=120., prior=80.)
  helper.applyModelSpeed = 1.
  helper.model_v_kph = 150.
  assert step(drive, 1.) == 110.
  assert step(drive, 1.01) == 110.


def test_manual_camera_release_lasts_until_the_warning_session_ends(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=80., mixed=80., prior=80.)
  drive.state.mapSource = 2
  assert step(drive, 1.) == 100.
  assert helper.camera_pending
  manual_speed = tap(drive, 1.1)
  assert manual_speed == 101.
  for index in range(1, 20):
    assert step(drive, 1.12 + index * .01) == manual_speed
    assert not helper.camera_pending
  drive.state.mapSource = 0
  step(drive, 1.4)
  drive.state.mapSource = 2
  step(drive, 1.41)
  assert helper.camera_pending


def test_manual_offset_uses_actual_result_after_button_mode_mapping(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=100., pure=100., mixed=100., prior=100.)
  drive.settings['CruiseButtonMode'] = 2
  helper._cruise_button_mode = 2
  assert tap(drive, 1.) == 110.
  assert helper.auto_speed_offset == 10.


def test_manual_set_speed_above_110_is_not_overwritten_without_an_auto_event(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.settings['CruiseButtonMode'] = 2
  helper._cruise_button_mode = 2
  assert tap(drive, 1.) == 120.
  assert step(drive, 1.1) == 120.
  drive.state.navSpeedLimit = 90.
  assert step(drive, 1.11) <= 110.


def test_invalid_can_does_not_consume_a_new_road_limit(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=70., mixed=50., prior=100.)
  drive.state.canValid = False
  assert step(drive, 1.) == 100.
  assert helper.auto_prev_limit == 100.
  drive.state.canValid = True
  assert step(drive, 1.01) == 85.


def test_synthetic_carrot_restore_resynchronizes_without_learning_an_offset(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=50., pure=60., mixed=60., prior=100., offset=0.)
  helper.carrot_cruise_active = helper.prev_carrot_active = True
  helper._v_cruise_kph_at_brake = 100.
  # The pre-coast OP setpoint is independent of the older brake backup.
  helper._carrot_cruise_saved_op_speed = 60.
  helper.carrot_cruise_min_timer = 0
  # Full updates consume the live publisher and invalidate cached VTRUN data.
  drive.sm.data['carrotMan'] = custom.CarrotMan(
    nRoadLimitSpeed=60, desiredSource='VTRUN', desiredSpeed=55, vTurnSpeed=55,
  )
  drive.sm.alive['carrotMan'] = drive.sm.valid['carrotMan'] = True
  drive.state.vEgo = drive.state.vEgoCluster = 15.
  assert step(drive, 1.) == 60.
  assert not helper.carrot_cruise_active
  assert helper.auto_speed_offset == 0.
  assert helper.auto_prev_limit == 60.


@pytest.mark.parametrize('valid_field', ('navDataValid', 'speedLimitDataValid'))
def test_unknown_navigation_data_is_not_consumed_as_a_new_mixed_limit(auto_drive, valid_field):
  drive = auto_drive
  helper = configure(drive, pure=70., mixed=50., prior=100.)
  drive.state.navLinkClass = 2
  setattr(drive.state, valid_field, False)
  assert step(drive, 1.) == 100.
  assert helper.auto_prev_limit == 100.
  setattr(drive.state, valid_field, True)
  assert step(drive, 1.01) == 75.


def test_mainline_pure_limit_does_not_require_unrelated_mixed_data(auto_drive):
  drive = auto_drive
  configure(drive, pure=70., mixed=50., prior=100.)
  drive.state.speedLimitDataValid = False
  assert step(drive, 1.) == 85.


def test_disabled_cruise_defers_new_limit_until_engagement(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=70., mixed=50., prior=100.)
  drive.control.enabled = False
  assert step(drive, 1.) == 100.
  assert helper.auto_prev_limit != 70.
  drive.control.enabled = True
  assert step(drive, 1.01) == 85.
  assert helper.auto_prev_limit == 70.


def test_mode_reentry_resynchronizes_even_when_the_road_limit_did_not_change(auto_drive):
  drive = auto_drive
  helper = configure(drive)
  assert step(drive, 1.) == 100.
  drive.settings['MyDrivingMode'] = helper.current_driving_mode = 3
  step(drive, 1.01)
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 70.
  drive.settings['MyDrivingMode'] = helper.current_driving_mode = 5
  assert step(drive, 1.02) == 110.


def test_manual_toll_entry_frame_takes_priority_and_disables_later_restore(auto_drive):
  drive = auto_drive
  helper = configure(drive)
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=True)]
  assert step(drive, 1.) == 100.
  drive.state.navTollExist = 1
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=False)]
  manual_speed = step(drive, 1.01)
  assert manual_speed == 101.
  drive.state.buttonEvents = []
  assert step(drive, 1.02) == manual_speed
  drive.state.navTollExist = 0
  assert step(drive, 1.03) == manual_speed
  assert helper.auto_speed_offset <= 10.


def test_explicit_remote_speed_during_toll_survives_exit_without_offset_learning(auto_drive):
  drive = auto_drive
  helper = configure(drive, offset=0.)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  drive.sm.data['carrotMan'] = custom.CarrotMan(
    nRoadLimitSpeed=100, desiredSpeed=250, carrotCmdIndex=1,
    carrotCmd='SPEED', carrotArg='75',
  )
  drive.sm.alive['carrotMan'] = True
  assert step(drive, 1.1) == 75.
  assert helper.auto_prev_limit == 100.
  assert helper.auto_speed_offset == 0.
  drive.state.navTollExist = 0
  assert step(drive, 1.2) == 75.


def test_lfa_coasting_restore_resynchronizes_without_learning_an_offset(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=50., pure=60., mixed=60., prior=100., offset=0.)
  drive.settings['LfaButtonMode'] = helper._lfa_button_mode = 2
  helper.carrot_cruise_active = helper.prev_carrot_active = True
  helper._v_cruise_kph_at_brake = 100.
  helper._carrot_cruise_saved_op_speed = 60.
  helper.carrot_cruise_min_timer = 500
  helper.desiredSource = ''
  drive.state.vEgo = drive.state.vEgoCluster = 15.
  assert tap(drive, 1., 'lfaButton') == 60.
  assert not helper.carrot_cruise_active
  assert helper.auto_speed_offset == 0.


def test_button_at_engagement_does_not_overwrite_the_learned_offset(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=50., pure=60., mixed=60., prior=60., offset=7.)
  drive.control.enabled = False
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=True)]
  step(drive, 1.)
  drive.control.enabled = True
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=False)]
  step(drive, 1.01)
  assert helper.auto_speed_offset == 7.


def test_can_recovery_preserves_trusted_manual_speed_through_reengagement(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.settings['CruiseButtonMode'] = helper._cruise_button_mode = 2
  assert tap(drive, 1.) == 120.
  # A button shortly before the fault correctly inhibits automatic recovery;
  # this gap makes the fault a later, independently recoverable interruption.
  assert step(drive, 1.6) == 120.
  can_error = log.OnroadEvent(name='canError', noEntry=True, immediateDisable=True)
  assert drive.step(1.7, enabled=False, can_valid=False, events=[can_error],
                    engageable=False, full_update=True) == 0
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 60.
  assert drive.step(1.9, can_valid=True, engageable=True, full_update=True) == 0
  assert drive.step(2.101, full_update=True) == 1
  assert helper.v_cruise_kph == 120.
  assert drive.step(2.11, enabled=True, full_update=True) == 0
  assert helper.v_cruise_kph == 120.


def test_toll_signal_does_not_reduce_coasting_or_its_saved_target(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=50., pure=100., mixed=100.)
  helper.carrot_cruise_active = helper.prev_carrot_active = True
  helper._v_cruise_kph_at_brake = 100.
  helper._carrot_cruise_saved_op_speed = 100.
  helper.carrot_cruise_min_timer = 500
  helper.desiredSource = ''
  drive.state.vEgo = drive.state.vEgoCluster = 55. / 3.6
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 50.
  assert helper._carrot_auto_shadow_target == 100.

  drive.state.navTollExist = 0
  assert step(drive, 1.01) == 50.
  assert helper._carrot_auto_shadow_target == 100.

  drive.sm.data['carrotMan'] = custom.CarrotMan(
    nRoadLimitSpeed=100, desiredSource='VTRUN', desiredSpeed=55, vTurnSpeed=55,
  )
  drive.sm.alive['carrotMan'] = drive.sm.valid['carrotMan'] = True
  helper.carrot_cruise_min_timer = 0
  assert step(drive, 1.02) == 100.
  assert not helper.carrot_cruise_active
  assert helper.auto_sync_speed is None
  assert helper.auto_speed_offset == 10.

  assert step(drive, 1.03) == 100.
  assert helper.auto_sync_speed is None
  assert not helper.auto_mode_needs_sync


def test_explicit_remote_go_during_toll_survives_exit_without_learning(auto_drive):
  drive = auto_drive
  helper = configure(drive, mixed=100., offset=3.)
  drive.settings['CruiseButtonMode'] = helper._cruise_button_mode = 2
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  drive.sm.data['carrotMan'] = custom.CarrotMan(
    nRoadLimitSpeed=100, desiredSpeed=250, carrotCmdIndex=1,
    carrotCmd='CRUISE', carrotArg='GO',
  )
  drive.sm.alive['carrotMan'] = True
  assert step(drive, 1.1) == 110.
  assert helper.auto_prev_limit == 100.
  assert helper.auto_speed_offset == 3.
  drive.state.navTollExist = 0
  assert step(drive, 1.2) == 110.


def test_manual_camera_override_survives_navigation_loss_and_recovery(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=80., mixed=80., prior=80.)
  drive.state.mapSource = 2
  assert step(drive, 1.) == 100.
  drive.state.navDataValid = False
  assert tap(drive, 1.1) == 101.
  assert helper.camera_pending
  drive.state.navDataValid = True
  assert step(drive, 1.2) == 101.
  assert not helper.camera_pending


def test_navigation_limit_memory_expires_while_navigation_is_unknown(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=80., mixed=50., prior=100.)
  drive.state.mapSource = 2
  assert step(drive, 1.) == 100.
  assert helper.memorized_nav_limit == 80.
  drive.state.navSpeedLimit = 0.
  drive.state.navDataValid = False
  for index in range(1, 102):
    assert step(drive, 1. + index * .01) == 100.
  assert helper.nav_limit_timer == 0
  drive.state.navDataValid = True
  drive.state.mapSource = 0
  assert step(drive, 2.1) == 100.
  assert helper.auto_prev_limit == 100.


def test_cancel_release_cannot_apply_a_new_automatic_limit(auto_drive):
  drive = auto_drive
  helper = configure(drive)
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='cancel', pressed=True)]
  assert step(drive, 1.) == 100.
  drive.state.navSpeedLimit = 70.
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='cancel', pressed=False)]
  assert step(drive, 1.01) == 100.
  assert helper._cruise_cancel_state
  assert helper.auto_prev_limit == 0.


def test_mode_reentry_while_cruise_enabled_does_not_restart_offset_learning_delay(auto_drive):
  drive = auto_drive
  helper = configure(drive, offset=3.)
  drive.settings['MyDrivingMode'] = helper.current_driving_mode = 3
  step(drive, 1.)
  drive.settings['MyDrivingMode'] = helper.current_driving_mode = 5
  step(drive, 1.01)
  manual_speed = tap(drive, 1.1)
  assert helper.auto_speed_offset == min(10., max(0., manual_speed - 100.))
  assert helper.auto_speed_offset != 3.


def test_can_recovery_during_toll_restores_the_actual_trusted_setpoint(auto_drive):
  drive = auto_drive
  helper = configure(drive, mixed=100.)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  can_error = log.OnroadEvent(name='canError', noEntry=True, immediateDisable=True)
  assert drive.step(1.1, enabled=False, can_valid=False, events=[can_error],
                    engageable=False, full_update=True) == 0
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 60.
  assert drive.step(1.3, can_valid=True, engageable=True, full_update=True) == 0
  assert drive.step(1.501, full_update=True) == 1
  assert helper.v_cruise_kph == 100.
  assert drive.step(1.51, enabled=True, full_update=True) == 0
  assert helper.v_cruise_kph == 100.
  assert step(drive, 1.52) == 100.


def test_new_pure_limit_at_toll_exit_uses_the_unchanged_road_limit_formula(auto_drive):
  drive = auto_drive
  helper = configure(drive, pure=100., mixed=50.)
  drive.state.navTollExist = 1
  assert step(drive, 1.) == 100.
  drive.state.navSpeedLimit = 60.
  drive.state.navTollExist = 0
  # Half of the 100 -> 60 difference is retained as the 20 km/h buffer.
  assert step(drive, 1.01) == 80.
  assert helper.auto_prev_limit == 60.
  assert step(drive, 1.02) == 80.


@pytest.mark.parametrize('braking_field', ('brakePressed', 'regenBraking'))
def test_braking_blocks_auto_speed_change_before_enabled_state_catches_up(auto_drive, braking_field):
  drive = auto_drive
  configure(drive, speed=50., pure=100., mixed=100., prior=60.)
  setattr(drive.state, braking_field, True)
  assert drive.control.enabled
  assert step(drive, 1.) == 50.


def test_low_speed_mainline_classification_survives_later_unknown_road_class(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=40., pure=100., mixed=50., prior=60.)
  assert step(drive, 1.) == 110.
  drive.state.navLinkClass = 0
  assert step(drive, 1.01) == 110.
  assert helper.auto_prev_limit == 100.


def test_ic_mixed_source_survives_unknown_class_even_after_a_high_auto_target(auto_drive):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=70., mixed=100., prior=80.)
  drive.state.navLinkClass = 2
  assert step(drive, 1.) == 110.
  drive.state.navLinkClass = 0
  assert step(drive, 1.01) == 110.
  assert helper.auto_prev_limit == 100.


def test_200m_route_congestion_uses_auto_mode_notice_once(auto_drive, monkeypatch):
  """Confirmed jam uses the existing AUTO chime event without announcement text."""
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.state.vEgo = drive.state.vEgoCluster = 25.  # 90 km/h
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))

  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='test-congestion-session', connected=True,
    navigationStatus={
      'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
      'guidanceActive': True, 'offRoute': False, 'routePresent': True,
    },
    route={
      'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
      'totalDistanceM': 20_000, 'remainingDistanceM': 11_200, 'trafficPresent': True,
      'trafficSections': [
        {'startDistanceM': 0, 'lengthM': 9_000, 'congestionCode': 1},
        {'startDistanceM': 9_000, 'lengthM': 5_000, 'congestionCode': 3},
        {'startDistanceM': 14_000, 'lengthM': 6_000, 'congestionCode': 1},
      ],
    },
  )
  drive.sm.data['carrotNavi'] = nav
  drive.sm.seen = {'carrotNavi': True}
  drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True

  assert step(drive, 1.0) > 70.
  assert not chimes

  nav.route.meta.sequence = 2
  nav.route.meta.receivedMonoTimeNanos = 1_100_000_000
  assert step(drive, 1.1) == 70.
  assert len(chimes) == 1  # No new text or announcement
  assert helper.log == 'Auto traffic jam: 110 -> 70 km/h'

  nav.route.meta.sequence = 3
  nav.route.meta.receivedMonoTimeNanos = 1_200_000_000
  assert step(drive, 1.2) == 70.
  assert len(chimes) == 1  # No repeated chime or AUTO blink.



def test_100m_route_slow_cap_independent_of_ego_speed(auto_drive, monkeypatch):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.state.vEgo = drive.state.vEgoCluster = 14.  # ~50.4 km/h: no speed threshold.
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))

  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='test-slow-session', connected=True,
    navigationStatus={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
                      'guidanceActive': True, 'offRoute': False, 'routePresent': True},
    route={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
           'totalDistanceM': 20_000, 'remainingDistanceM': 11_100, 'trafficPresent': True,
           'trafficSections': [
             {'startDistanceM': 0, 'lengthM': 9_000, 'congestionCode': 1},
             {'startDistanceM': 9_000, 'lengthM': 5_000, 'congestionCode': 2},
             {'startDistanceM': 14_000, 'lengthM': 6_000, 'congestionCode': 1},
           ]},
  )
  drive.sm.data['carrotNavi'] = nav
  drive.sm.seen = {'carrotNavi': True}
  drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True

  assert step(drive, 1.0) > 90.
  assert not chimes
  nav.route.meta.sequence = 2
  nav.route.meta.receivedMonoTimeNanos = 1_100_000_000
  assert step(drive, 1.1) == 90.
  assert len(chimes) == 1
  assert helper.log == 'Auto traffic slow: 110 -> 90 km/h'

  nav.route.trafficSections[1].congestionCode = 1  # slow -> good: no restoration
  nav.route.meta.sequence = 3
  nav.route.meta.receivedMonoTimeNanos = 1_200_000_000
  assert step(drive, 1.2) == 90.
  assert len(chimes) == 1


def test_congestion_reduction_waits_for_a_recognized_lead(auto_drive, monkeypatch):
  """Owner request 2026-12-25: behind a recognized car the set speed stays; it is lowered once that car is lost."""
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.state.vEgo = drive.state.vEgoCluster = 25.
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))
  meta = {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000}
  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='lead', connected=True,
    navigationStatus={'meta': meta, 'guidanceActive': True, 'offRoute': False, 'routePresent': True},
    route={'meta': meta, 'totalDistanceM': 20_000, 'remainingDistanceM': 11_100, 'trafficPresent': True,
           'trafficSections': [{'startDistanceM': 0, 'lengthM': 9_000, 'congestionCode': 1},
                               {'startDistanceM': 9_000, 'lengthM': 11_000, 'congestionCode': 3}]},
  )
  drive.sm.seen = {'carrotNavi': True}

  def run(seconds, start, traffic=True, **lead):
    speeds = []
    for index in range(round(seconds * 10)):
      now = start + index * .1
      for item in (nav.route.meta, nav.navigationStatus.meta):
        item.sequence = round(now * 10)
        item.receivedMonoTimeNanos = round((now - .01) * 1e9)
      drive.sm.data['carrotNavi'] = nav
      drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = traffic
      drive.sm.recv_time['carrotNavi'] = now
      drive.sm.data['radarState'].leadOne = {'status': bool(lead), 'vLeadK': 25., **lead}
      drive.sm.alive['radarState'] = drive.sm.valid['radarState'] = True
      speeds.append(step(drive, now))
    return speeds

  run(1.5, 1., traffic=False, dRel=45., radar=True)
  assert set(run(3., 2.5, dRel=45., radar=True)) == {110.}
  assert not chimes and 'Auto traffic' not in helper.log
  assert set(run(3.8, 5.5)) == {110.}  # lost, but not for four seconds yet
  assert run(1., 9.3)[-1] == 70.
  assert len(chimes) == 1
  assert helper.log == 'Auto traffic jam: 110 -> 70 km/h'
  assert set(run(2., 10.3, dRel=45., radar=True)) == {70.}


@pytest.mark.parametrize(('limit', 'expected'), [(100., 90.), (70., 80.)])
def test_jam_to_slow_restores_capped_offset_through_full_update(auto_drive, monkeypatch, limit, expected):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=limit, mixed=limit, prior=limit)
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))
  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='test-jam-slow-restore', connected=True,
    navigationStatus={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
                      'guidanceActive': True, 'offRoute': False, 'routePresent': True},
    route={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 1_000_000_000},
           'totalDistanceM': 20_000, 'remainingDistanceM': 11_200, 'trafficPresent': True,
           'trafficSections': [
             {'startDistanceM': 0, 'lengthM': 9_000, 'congestionCode': 1},
             {'startDistanceM': 9_000, 'lengthM': 5_000, 'congestionCode': 3},
             {'startDistanceM': 14_000, 'lengthM': 3_000, 'congestionCode': 2},
             {'startDistanceM': 17_000, 'lengthM': 3_000, 'congestionCode': 1},
           ]},
  )
  drive.sm.data['carrotNavi'] = nav
  drive.sm.seen = {'carrotNavi': True}
  drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True

  def frame(seq, progress, now):
    nav.route.remainingDistanceM = 20_000 - progress
    for meta in (nav.route.meta, nav.navigationStatus.meta):
      meta.sequence = seq
      # Reception precedes the consumer's update. Equal float/nanosecond
      # timestamps can round into the future and correctly fail freshness.
      meta.receivedMonoTimeNanos = round((now - .01) * 1e9)
    return step(drive, now)

  assert frame(1, 8800, 1.0) == 110.
  assert frame(2, 8810, 1.1) == 70.
  assert len(chimes) == 1
  assert frame(3, 13_950, 1.2) == 70.
  assert frame(4, 14_000, 1.3) == 70.
  assert frame(5, 14_010, 1.4) == expected
  assert helper.log.startswith('Auto traffic slow_restore:')
  assert len(chimes) == 2
  assert frame(6, 14_020, 1.5) == expected
  assert len(chimes) == 2


@pytest.mark.parametrize(('limit', 'slow_target', 'clear_target'), [(100., 90., 110.), (70., 80., 80.)])
def test_safe_guidance_restores_trusted_targets_through_full_update(auto_drive, monkeypatch, limit, slow_target, clear_target):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=limit, mixed=limit, prior=limit)
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))
  meta = {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 990_000_000}
  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='safe-guidance-restoration', connected=True,
    navigationStatus={'meta': meta, 'mode': 'guidance', 'guidanceActive': True,
                      'offRoute': False, 'routePresent': False},
    vehicle={'meta': meta, 'virtualGps': False},
    route={'meta': meta, 'totalDistanceM': 200, 'remainingDistanceM': 120,
           'movedDistanceM': 80, 'safeGuidanceAhead': True, 'trafficPresent': True,
           'trafficSections': [
             {'startDistanceM': 0, 'lengthM': 100, 'congestionCode': 1},
             {'startDistanceM': 100, 'lengthM': 40, 'congestionCode': 3},
             {'startDistanceM': 140, 'lengthM': 40, 'congestionCode': 2},
             {'startDistanceM': 180, 'lengthM': 20, 'congestionCode': 1},
           ]},
  )
  drive.sm.data['carrotNavi'] = nav
  drive.sm.seen = {'carrotNavi': True}
  drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True
  for seq, progress in enumerate(range(80, 200, 10), 1):
    now = 1. + (seq - 1) * .1
    nav.route.remainingDistanceM = 200 - progress
    nav.route.movedDistanceM = progress
    for item in (nav.route.meta, nav.navigationStatus.meta, nav.vehicle.meta):
      item.sequence = seq
      item.receivedMonoTimeNanos = round((now - .01) * 1e9)
    expected = 110. if progress == 80 else 70. if progress < 150 else slow_target if progress < 190 else clear_target
    assert step(drive, now) == expected
  assert len(chimes) == (3 if clear_target > slow_target else 2)
  assert helper.log.startswith('Auto traffic clear:')


class _SafeHorizon:
  """SafeGuiding output for a vehicle on a synthetic straight road (no recorded positions).

  About 1 Hz route updates over a 2 km horizon whose origin can jump forward
  (a rebase), as the navigation app publishes them.
  """
  def __init__(self, drive, traffic, *, position=300., session='safe-guidance-congestion'):
    self.drive, self.traffic, self.position, self.origin, self.sequence = drive, traffic, position, 0., 0
    meta = {'present': True, 'sequence': 0, 'receivedMonoTimeNanos': 900_000_000}
    self.nav = custom.CarrotNaviState.new_message(
      schemaVersion=1, sessionId=session, connected=True,
      navigationStatus={'meta': meta, 'mode': 'guidance', 'guidanceActive': True,
                        'offRoute': False, 'routePresent': False},
      vehicle={'meta': meta, 'virtualGps': False, 'latitude': 10., 'longitude': 20.},
      route={'meta': meta, 'totalDistanceM': 2000, 'remainingDistanceM': 2000, 'movedDistanceM': 0,
             'safeGuidanceAhead': True, 'trafficPresent': True},
    )
    drive.sm.data['carrotNavi'] = self.nav
    drive.sm.seen = {'carrotNavi': True}
    drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True
    self.now = 1.
    self.publish()

  def publish(self):
    self.sequence += 10
    progress = round(self.position - self.origin)
    route = self.nav.route
    route.remainingDistanceM = 2000 - progress
    route.movedDistanceM = progress
    sections = []
    for start, length, code in self.traffic:
      a, b = max(0, round(start - self.origin)), min(2000, round(start + length - self.origin))
      if b > a:
        sections.append((a, b - a, code))
    items = route.init('trafficSections', len(sections))
    for item, (start, length, code) in zip(items, sections, strict=True):
      item.startDistanceM, item.lengthM, item.congestionCode = start, length, code
    for meta in (route.meta, self.nav.navigationStatus.meta, self.nav.vehicle.meta):
      meta.sequence = self.sequence
      meta.receivedMonoTimeNanos = round((self.now - .01) * 1e9)
    self.nav.vehicle.latitude = 10. + self.position / 111_195.

  def rebase(self):
    self.origin = self.position - 20.

  def run(self, seconds):
    """Cruise updates every 0.5 s, a route update every second."""
    for tick in range(int(seconds * 2)):
      self.now = round(self.now + .5, 2)
      self.position += float(self.drive.state.vEgo) * .5
      if tick % 2:
        self.publish()
      step(self.drive, self.now)
    return float(self.drive.helper.v_cruise_kph)


def _traffic_logs(helper, monkeypatch):
  logs = []
  original = helper._add_log

  def add_log(text):
    if text.startswith('Auto traffic'):
      logs.append(text)
    original(text)

  monkeypatch.setattr(helper, '_add_log', add_log)
  return logs


def _route_congestion_drive(auto_drive, monkeypatch, traffic, position=300.):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  drive.state.vEgo = drive.state.vEgoCluster = 20.
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))
  return drive, helper, chimes, _traffic_logs(helper, monkeypatch), _SafeHorizon(drive, traffic, position=position)


def test_safe_guidance_route_congestion_current_change_across_rebases(auto_drive, monkeypatch):
  """The road around the vehicle turns to jam right after a horizon rebase."""
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 1)])
  assert road.run(3) == 110.
  road.rebase()
  road.traffic = [(0, 9000, 3)]
  assert road.run(2) == 70.
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']
  assert len(chimes) == 1
  for _ in range(3):  # verified rebases inside the same jam: no repeat
    road.rebase()
    assert road.run(6) == 70.
  assert not helper.route_congestion_cap.safe_coordinate_uncertain
  road.traffic = [(0, 9000, 1)]
  assert road.run(3) == 110.
  assert logs == ['Auto traffic jam: 110 -> 70 km/h', 'Auto traffic clear: 70 -> 110 km/h']
  assert len(chimes) == 2
  assert road.run(5) == 110.
  assert len(chimes) == 2


def test_safe_guidance_route_congestion_late_jam_and_manual_raise(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 1)], position=700.)
  assert road.run(5) == 110.  # 800 m: the jam at 920 m is not reported yet
  road.traffic = [(0, 920, 1), (920, 600, 3), (1520, 8000, 1)]
  assert road.run(2) == 70.  # first seen 100 m before it
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']
  assert tap(drive, road.now + .1) > 70.  # the driver raises it inside the same jam
  raised = float(helper.v_cruise_kph)
  assert road.run(10) == raised
  assert len(logs) == 1


def test_safe_guidance_route_congestion_unverified_rebase_never_restores(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch,
                                                            [(0, 500, 1), (500, 600, 3), (1100, 8000, 1)])
  assert road.run(5) == 70.
  drive.sm.valid['carrotNavi'] = False  # navigation data lost while the horizon is rebased
  road.rebase()
  assert road.run(5) == 70.
  drive.sm.valid['carrotNavi'] = True
  assert road.run(5) == 70.
  assert helper.route_congestion_cap.safe_coordinate_uncertain
  assert road.run(40) == 70.  # past the jam on a good road: its position was never re-verified
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']
  assert not helper.route_congestion_cap.safe_coordinate_uncertain


@pytest.mark.parametrize('hold', ('camera', 'section'))
def test_safe_guidance_route_congestion_restore_waits_for_camera_and_section(auto_drive, monkeypatch, hold):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(2) == 70.
  if hold == 'camera':
    drive.state.mapSource = 2
  else:
    drive.state.navSectionValid = drive.state.navSectionActive = True
  road.traffic = [(0, 9000, 1)]
  road.run(5)
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']  # no good-road restore over the enforcement
  drive.state.mapSource = 0
  drive.state.navSectionValid = drive.state.navSectionActive = False
  road.run(3)
  assert logs[-1].startswith('Auto traffic clear:')
  assert len(logs) == 2


def test_safe_guidance_route_congestion_restore_waits_for_carrot_cruise(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(2) == 70.
  helper.carrot_cruise_active = True
  assert helper._route_clear_target(drive.state) is None
  helper.carrot_cruise_active = False
  assert helper._route_clear_target(drive.state) == 110.


def test_route_congestion_works_with_atc_off(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 1)])
  helper._atc_toggle_enabled = False
  assert road.run(2) == 110.
  road.traffic = [(0, 9000, 2)]
  assert road.run(2) == 90.
  assert logs == ['Auto traffic slow: 110 -> 90 km/h']


def test_destination_route_congestion_current_section_change_through_full_update(auto_drive, monkeypatch):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=100., mixed=100., prior=100.)
  chimes = []
  monkeypatch.setattr(helper, '_auto_mode_chime', lambda: chimes.append(True))
  logs = _traffic_logs(helper, monkeypatch)
  nav = custom.CarrotNaviState.new_message(
    schemaVersion=1, sessionId='destination-current-change', connected=True,
    navigationStatus={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 990_000_000},
                      'guidanceActive': True, 'offRoute': False, 'routePresent': True},
    route={'meta': {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': 990_000_000},
           'totalDistanceM': 20_000, 'remainingDistanceM': 12_000, 'trafficPresent': True,
           'trafficSections': [{'startDistanceM': 0, 'lengthM': 20_000, 'congestionCode': 1}]},
  )
  drive.sm.data['carrotNavi'] = nav
  drive.sm.seen = {'carrotNavi': True}
  drive.sm.alive['carrotNavi'] = drive.sm.valid['carrotNavi'] = True

  def frame(seq, progress, now, code=None):
    if code is not None:
      nav.route.trafficSections[0].congestionCode = code
    nav.route.remainingDistanceM = 20_000 - progress
    for meta in (nav.route.meta, nav.navigationStatus.meta):
      meta.sequence = seq
      meta.receivedMonoTimeNanos = round((now - .01) * 1e9)
    return step(drive, now)

  assert frame(1, 8000, 1.0) == 110.
  assert frame(2, 8020, 1.5, code=2) == 110.  # good -> slow around the vehicle, unconfirmed
  assert frame(3, 8040, 2.0) == 90.
  assert frame(4, 8060, 2.5, code=3) == 90.
  assert frame(5, 8080, 3.0) == 70.
  assert frame(6, 8100, 3.5, code=1) == 70.
  assert frame(7, 8120, 4.0) == 110.
  assert logs == ['Auto traffic slow: 110 -> 90 km/h', 'Auto traffic jam: 90 -> 70 km/h',
                  'Auto traffic clear: 70 -> 110 km/h']
  assert len(chimes) == 3


def _capture_mode5_alerts(helper, monkeypatch):
  """Spy on the existing prompt/chime pathways without filesystem side effects."""
  alerts = []

  def prompt(message):
    helper._auto_mode_notification_sent = True
    alerts.append(('prompt', message))

  def chime():
    helper._auto_mode_notification_sent = True
    alerts.append(('chime', None))

  monkeypatch.setattr(helper, '_auto_mode_prompt', prompt)
  monkeypatch.setattr(helper, '_auto_mode_chime', chime)
  return alerts


class _StockTraffic:
  """The stock navigation's congestion as carState carries it, on the road of a _SafeHorizon."""
  def __init__(self, road, sections):
    self.road, self.sections = road, sections  # [(start, end, level)] in road metres

  def run(self, seconds):
    road, state = self.road, self.road.drive.state
    for tick in range(int(seconds * 2)):
      road.now = round(road.now + .5, 2)
      road.position += float(state.vEgo) * .5
      if tick % 2:
        road.publish()
      ahead = [(level, end - road.position) for _, end, level in self.sections if end > road.position][:2] + [(0, 0.)] * 2
      state.vehicleNaviTrafficValid = True
      (state.vehicleNaviTrafficLevel, state.vehicleNaviTrafficLevelEnd), (
        state.vehicleNaviTrafficNextLevel, state.vehicleNaviTrafficNextEnd) = ahead[:2]
      step(road.drive, road.now)
    return float(road.drive.helper.v_cruise_kph)


def test_stock_congestion_drives_mode5_without_carrotnavi(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [], position=0.)
  drive.sm.valid['carrotNavi'] = False
  stock = _StockTraffic(road, [(0, 400, 1), (400, 800, 2), (800, 1400, 3), (1400, 9000, 1)])
  assert stock.run(14) == 110.  # 280 m: slow from 100 m before it
  assert stock.run(3.5) == 90.
  assert stock.run(14) == 70.   # 630 m: jam from 200 m before it
  drive.state.navSpeedLimit = 120.
  assert stock.run(34) == 70.   # an automatic increase waits for the end of the jam
  assert stock.run(9) == 110.
  assert logs == ['Auto traffic slow: 110 -> 90 km/h', 'Auto traffic jam: 90 -> 70 km/h',
                  'Auto traffic clear: 70 -> 110 km/h']
  assert len(chimes) == 3
  assert helper.auto_speed_offset == 10.


def test_stock_congestion_only_acts_in_mode5(auto_drive, monkeypatch):
  drive, helper, _, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [], position=0.)
  drive.sm.valid['carrotNavi'] = False
  drive.settings['MyDrivingMode'] = 3
  helper.current_driving_mode = 3
  assert _StockTraffic(road, [(0, 9000, 3)]).run(10) == 110.
  assert not logs


def test_carrotnavi_congestion_replaces_the_stock_congestion_as_soon_as_it_comes(auto_drive, monkeypatch):
  drive, _, _, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 1)], position=100.)
  stock = _StockTraffic(road, [(0, 9000, 3)])
  assert stock.run(10) == 110.  # both: only CarrotNavi counts
  drive.sm.valid['carrotNavi'] = False
  assert stock.run(2.5) == 110.
  assert stock.run(5) == 70.
  drive.sm.valid['carrotNavi'] = True
  assert stock.run(4) == 110.  # CarrotNavi knows the road to be free
  assert stock.run(10) == 110.
  assert logs == ['Auto traffic jam: 110 -> 70 km/h', 'Auto traffic clear: 70 -> 110 km/h']


def test_the_driver_choice_in_a_stock_jam_stays_through_a_change_of_source(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)], position=100.)
  drive.sm.valid['carrotNavi'] = False
  stock = _StockTraffic(road, [(0, 9000, 3)])
  assert stock.run(5) == 70.
  manual_speed = tap(drive, road.now + .1)
  assert manual_speed > 70.
  for valid in (True, False, True):
    drive.sm.valid['carrotNavi'] = valid
    drive.state.navSpeedLimit = 120. if valid else 110.
    assert stock.run(8) == manual_speed
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']
  assert chimes == [True]


@pytest.mark.parametrize('safe_guidance', (True, False))
def test_route_congestion_blocks_the_60_to_100_limit_change(auto_drive, monkeypatch, safe_guidance):
  drive = auto_drive
  helper = configure(drive, speed=90., pure=60., prior=60.)
  drive.state.vEgo = drive.state.vEgoCluster = 20.
  alerts = _capture_mode5_alerts(helper, monkeypatch)
  events = []
  helper.route_congestion_cap.debug_log = events.append
  road = _SafeHorizon(drive, [(0, 460, 1), (460, 500, 3), (960, 1500, 1)])
  if not safe_guidance:
    road.nav.route.safeGuidanceAhead = False
    road.nav.navigationStatus.routePresent = True

  assert road.run(1) == 70.  # Confirm the jam about 140 m ahead.
  assert alerts == [('chime', None)]
  drive.state.navSpeedLimit = 100.
  assert road.run(1.5) == 70.
  assert helper.auto_prev_limit == 100.
  assert helper.auto_speed_offset == 10.
  assert alerts == [('chime', None)]
  blocked = [e for e in events if e['reason'] == 'auto_increase_blocked']
  assert len(blocked) == 1
  assert blocked[0]['mode'] == ('safe' if safe_guidance else 'route')
  assert blocked[0]['limit_4a3'] == 100.
  assert blocked[0]['requested_kph'] == 110.
  assert blocked[0]['cap_kph'] == blocked[0]['final_kph'] == 70.

  drive.state.navSpeedLimit = 40.
  assert road.run(1) == 55.  # The existing half-difference rule still applies.
  assert [kind for kind, _ in alerts] == ['chime', 'prompt']


def test_route_slow_cap_preserves_4be_policy_and_allows_increase_up_to_90(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 2)])
  assert road.run(1) == 90.
  drive.state.navLinkClass = 2
  drive.state.speedLimit = 60.
  assert road.run(1) == 75.
  drive.state.speedLimit = 75.
  assert road.run(1) == 85.
  drive.state.speedLimit = 100.
  assert road.run(1) == 90.
  assert helper.auto_prev_limit == 100.
  assert helper.auto_speed_offset == 10.
  assert chimes == [True]
  assert logs == ['Auto traffic slow: 110 -> 90 km/h']


def test_route_congestion_cap_survives_rebase_split_merge_and_missing_traffic(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(1) == 70.
  road.traffic = [(0, 375, 3), (375, 8625, 3)]
  road.rebase()
  assert road.run(1) == 70.
  drive.sm.valid['carrotNavi'] = False
  drive.state.navSpeedLimit = 110.
  assert road.run(4) == 70.
  assert helper.route_congestion_cap.automatic_cap_kph == 70.
  drive.sm.valid['carrotNavi'] = True
  road.traffic = [(0, 9000, 3)]
  assert road.run(2) == 70.
  assert chimes == [True]
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']

  road.nav.navigationStatus.guidanceActive = False
  assert road.run(1) == 70.  # Ending guidance releases the ceiling without restoring.
  assert helper.route_congestion_cap.automatic_cap_kph is None
  drive.state.navSpeedLimit = 100.
  assert road.run(1) == 110.


def test_route_congestion_keeps_the_cap_on_reconnect_while_jam_is_ahead(auto_drive, monkeypatch):
  drive, helper, _, logs, road = _route_congestion_drive(
    auto_drive, monkeypatch, [(0, 460, 1), (460, 500, 3), (960, 1500, 1)])
  assert road.run(1) == 70.
  drive.sm.valid['carrotNavi'] = False
  assert road.run(1) == 70.

  road.nav.sessionId = 'safe-guidance-reconnected'
  road.rebase()
  drive.sm.valid['carrotNavi'] = True
  drive.state.navSpeedLimit = 120.
  assert road.run(1) == 70.
  assert helper.route_congestion_cap.safe_coordinate_uncertain
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']
  assert road.run(40) == 70.  # Passing the unverified zone clears it without a restore event.
  assert helper.route_congestion_cap.automatic_cap_kph is None


def test_route_congestion_guided_length_refresh_does_not_erase_cap_or_rearm_zone(auto_drive, monkeypatch):
  drive, helper, _, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  road.nav.route.safeGuidanceAhead = False
  road.nav.navigationStatus.routePresent = True
  assert road.run(1) == 70.

  road.now += .1
  road.publish()
  road.nav.route.totalDistanceM += 100
  road.nav.route.remainingDistanceM += 100
  drive.state.navSpeedLimit = 120.
  assert step(drive, road.now) == 70.
  assert helper.route_congestion_cap.automatic_cap_kph == 70.
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']


def test_route_congestion_respects_the_driver_setpoint_without_raising_it_further(auto_drive, monkeypatch):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(1) == 70.
  manual_speed = tap(drive, road.now + .1)
  assert manual_speed > 70.
  learned_offset = helper.auto_speed_offset
  drive.state.navSpeedLimit = 110.
  assert road.run(2) == manual_speed
  assert helper.auto_speed_offset == learned_offset
  assert chimes == [True]
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']


@pytest.mark.parametrize('map_source', (0, 2))
def test_route_congestion_caps_carrot_return_and_deferred_camera_restore(auto_drive, monkeypatch, map_source):
  drive, helper, chimes, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(1) == 70.
  drive.state.mapSource = map_source
  drive.state.navSectionValid = True
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 45.
  helper.carrot_cruise_active = helper.prev_carrot_active = True
  helper._carrot_cruise_saved_op_speed = helper._carrot_auto_shadow_target = 110.
  drive.state.gasPressed = True
  assert step(drive, road.now + .1) == 70.
  assert not helper.carrot_cruise_active
  drive.state.gasPressed = False
  drive.state.mapSource = 0
  assert road.run(2) == 70.
  assert helper._carrot_restore_deferred_target is None
  assert chimes == [True]
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']


def test_route_congestion_caps_remote_go_restore_but_respects_explicit_speed(auto_drive, monkeypatch):
  drive, helper, _, logs, road = _route_congestion_drive(auto_drive, monkeypatch, [(0, 9000, 3)])
  assert road.run(1) == 70.
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 45.
  helper.carrot_cruise_active = helper.prev_carrot_active = True
  helper._carrot_cruise_saved_op_speed = helper._carrot_auto_shadow_target = 110.

  cmd = custom.CarrotMan(carrotCmdIndex=1, carrotCmd='CRUISE', carrotArg='GO', desiredSpeed=250.)
  drive.sm.data['carrotMan'] = cmd
  drive.sm.alive['carrotMan'] = True
  assert step(drive, road.now + .1) == 70.
  assert not helper.carrot_cruise_active
  assert not helper._auto_mode_manual_speed_change

  cmd.carrotCmdIndex, cmd.carrotCmd, cmd.carrotArg = 2, 'SPEED', '85'
  assert step(drive, road.now + .2) == 85.
  assert helper._auto_mode_manual_speed_change
  drive.state.navSpeedLimit = 110.
  assert road.run(2) == 85.
  assert helper.auto_speed_offset == 10.
  assert logs == ['Auto traffic jam: 110 -> 70 km/h']


def test_toll_signal_is_silent_but_a_real_limit_change_still_chimes_once(auto_drive, monkeypatch):
  drive = auto_drive
  helper = configure(drive, speed=120., pure=100., mixed=100., prior=100.)
  alerts = _capture_mode5_alerts(helper, monkeypatch)

  drive.state.navTollExist = 1
  assert step(drive, 1.0) == 120.
  assert not alerts

  assert step(drive, 1.01) == 120.
  assert not alerts

  drive.state.navTollExist = 0
  assert step(drive, 1.02) == 120.
  assert not alerts

  drive.state.navSpeedLimit = 80.
  assert step(drive, 1.03) == 100.
  assert [kind for kind, _ in alerts] == ['prompt']

  assert step(drive, 1.04) == 100.
  assert len(alerts) == 1  # No repeat at steady speed.


def test_mode5_camera_release_uses_existing_beep_once(auto_drive, monkeypatch):
  drive = auto_drive
  helper = configure(drive, speed=110., pure=80., mixed=50., prior=100.)
  alerts = _capture_mode5_alerts(helper, monkeypatch)
  drive.state.mapSource = 2
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False

  assert step(drive, 1.0) == 110.
  assert not alerts  # Camera approach holds the current target.

  drive.state.navSectionActive = True
  assert step(drive, 1.01) == 95.
  assert [kind for kind, _ in alerts] == ['prompt']
  assert step(drive, 1.02) == 95.
  assert len(alerts) == 1  # The fallback must not play a second chime.


def test_manual_speed_change_does_not_fire_auto_mode_beep(auto_drive, monkeypatch):
  drive = auto_drive
  helper = configure(drive, speed=100., pure=100., mixed=100., prior=100.)
  alerts = _capture_mode5_alerts(helper, monkeypatch)
  manual_speed = tap(drive, 1.0)
  assert manual_speed > 100.
  assert not alerts



@pytest.mark.parametrize(('initial_mode', 'next_mode', 'disengage_chimes'), (
  (5, 3, 1),  # AUTO -> NORM plays the requested tici_disengaged.wav
  (3, 5, 0),  # NORM -> AUTO must retain its separate entry chime
  (2, 3, 0),  # Other modes switching to NORM must not play AUTO-off
))
def test_gap_long_press_auto_to_norm_uses_disengage_chime_once(
  auto_drive, monkeypatch, initial_mode, next_mode, disengage_chimes,
):
  drive = auto_drive
  helper = drive.helper
  drive.settings['MyDrivingMode'] = initial_mode
  helper.current_driving_mode = initial_mode

  def persist_mode(name, value):
    if name == 'MyDrivingMode':
      drive.settings[name] = value

  monkeypatch.setattr(helper.params, 'put_int_nonblocking', persist_mode)
  played = []
  monkeypatch.setattr(helper, '_auto_mode_off_chime', lambda: played.append(True))

  # At the gap-button long-press threshold, _prepare_buttons generates only
  # one gapAdjustCruise event, even if the driver continues holding the button.
  helper.button_prev = car.CarState.ButtonEvent.Type.gapAdjustCruise
  helper.button_long_time = helper._cruise_button_long_delay + 30
  helper.button_cnt = helper.button_long_time
  helper.long_pressed = False
  step(drive, 1.0)

  assert drive.settings['MyDrivingMode'] == next_mode
  assert helper.current_driving_mode == next_mode
  assert len(played) == disengage_chimes

  for i in range(1, 8):
    step(drive, 1.0 + i * .01)
  assert len(played) == disengage_chimes

  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='gapAdjustCruise', pressed=False)]
  step(drive, 1.1)
  drive.state.buttonEvents = []
  assert len(played) == disengage_chimes  # No duplicate on button release.


def test_gap_short_press_does_not_play_auto_off_chime(auto_drive, monkeypatch):
  drive = auto_drive
  helper = drive.helper
  played = []
  monkeypatch.setattr(helper, '_auto_mode_off_chime', lambda: played.append(True))
  helper.button_prev = car.CarState.ButtonEvent.Type.gapAdjustCruise
  helper.button_cnt = 1
  helper.long_pressed = False
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type='gapAdjustCruise', pressed=False)]
  step(drive, 1.0)

  assert helper.current_driving_mode == 5
  assert not played


# --- AutoModeOption: 1 as before, 2 every road limit from 4A3, 3 as before with 4A3 on IC/JC too ---

def set_option(drive, option):
  helper = drive.helper
  drive.settings['AutoModeOption'] = option
  frame, helper.frame = helper.frame, 0
  helper.update_params(True)
  helper.frame = frame
  assert helper.auto_mode_option == option


@pytest.mark.parametrize(('option', 'expected'), ((1, 75.), (2, 90.), (3, 90.)))
def test_ic_jc_takes_the_4a3_limit_with_options_2_and_3(auto_drive, option, expected):
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=100., pure=80., mixed=50., prior=100.)
  drive.state.navLinkClass = 2
  assert step(drive, 1.) == expected
  assert drive.helper.auto_prev_limit == (50. if option == 1 else 80.)


@pytest.mark.parametrize(('option', 'expected'), ((1, 60.), (2, 70.), (3, 60.)))
def test_unclassified_road_below_90_takes_the_4a3_limit_with_option_2_only(auto_drive, option, expected):
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=80., pure=60., mixed=40., prior=70.)
  drive.state.navLinkClass = 0
  drive.helper.auto_source_high = False  # an unclassified road entered below 90 km/h: mixed source as before
  assert step(drive, 1.) == expected


@pytest.mark.parametrize(('option', 'expected'), ((1, 75.), (2, 100.), (3, 100.)))
def test_without_a_4a3_limit_on_ic_jc_options_2_and_3_leave_the_set_speed(auto_drive, option, expected):
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=100., pure=0., mixed=50., prior=100.)
  drive.state.navLinkClass = 2
  speed = step(drive, 1.)
  for index in range(1, 150):  # past the remembered 4A3 limit
    speed = step(drive, 1. + index * .01)
  assert speed == expected


@pytest.mark.parametrize(('option', 'link_class', 'expected'), (
  (1, 3, 60.), (2, 3, 90.), (3, 3, 90.),
  (1, 0, 60.), (2, 0, 90.), (3, 0, 60.),
))
def test_route_clear_target_follows_the_option(auto_drive, option, link_class, expected):
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=100., pure=80., mixed=50., prior=100.)
  drive.state.navLinkClass = link_class
  drive.helper.auto_source_high = False
  assert drive.helper._route_clear_target(drive.state) == expected


@pytest.mark.parametrize('option', (2, 3))
def test_options_2_and_3_keep_the_mainline_behavior(auto_drive, option):
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=100., pure=70., mixed=50., prior=100.)
  assert step(drive, 1.) == 85.


@pytest.mark.parametrize(('option', 'released'), ((1, False), (2, True), (3, True)))
def test_deferred_carrot_restore_on_ic_jc_checks_the_4a3_limit_with_options_2_and_3(auto_drive, option, released):
  # Without a valid 4BE limit on an IC/JC, option 1 keeps the restore deferred; options 2 and 3 only need 4A3.
  drive = auto_drive
  set_option(drive, option)
  configure(drive, speed=60., pure=80., mixed=0., prior=80.)
  drive.state.navLinkClass = 2
  drive.state.speedLimitDataValid = False
  drive.helper._carrot_restore_deferred_target = 90.
  step(drive, 1.)
  assert (drive.helper._carrot_restore_deferred_target is None) == released


def test_limit_display_does_not_depend_on_the_auto_mode_option():
  # The on-screen LIMIT shows carState.speedLimitDisplay, which carstate builds from 4A3 and 4BE for the road;
  # AutoModeOption only chooses the limit mode 5 sets the cruise speed from.
  root = Path(__file__).resolve().parents[3]
  # ms-xy1.0: the raylib HUD replaces the Qt carrot.cc drawing.
  ui = (root / 'selfdrive/ui/onroad/hud_renderer.py').read_text(encoding='utf-8')
  hyundai = root.parent / 'opendbc_repo/opendbc/car/hyundai'
  carstate = (hyundai / 'carstate.py').read_text(encoding='utf-8')
  display = (hyundai / 'speed_limit_display.py').read_text(encoding='utf-8')
  assert 'snap.display_limit = float(cs.speedLimitDisplay)' in ui
  assert all('AutoModeOption' not in text for text in (ui, carstate, display))


# --- AutoModeOption 4: every road limit from 4A3, and nothing changes on an IC/JC ramp ---

class Road:
  """Auto Mode with option 4 on a 100 km/h motorway at set speed 110; the 4BE limit is a wrong one all the time."""

  def __init__(self, drive, option=4, speed=110.):
    self.drive, self.helper, self.state, self.now = drive, drive.helper, drive.state, 1.
    set_option(drive, option)
    configure(drive, speed=speed, pure=100., mixed=30., prior=100.)
    assert self.on(1, 100., 1.) == speed

  def on(self, link_class, limit, seconds):
    """Drive on a road of this class and 4A3 limit; returns the set speed."""
    self.state.navLinkClass, self.state.navSpeedLimit = link_class, limit
    for _ in range(round(seconds * 100)):
      self.now += .01
      speed = step(self.drive, self.now)
    return speed

  def press(self, button='accelCruise'):
    self.now += .02
    return tap(self.drive, self.now, button)


@pytest.mark.parametrize('link_class', (2, 3))
def test_option_4_leaves_the_set_speed_on_a_ramp_to_the_next_motorway(auto_drive, link_class):
  road = Road(auto_drive)
  assert road.on(link_class, 40., 5.) == 110.
  assert road.on(1, 100., 5.) == 110.
  assert road.on(1, 80., 1.) == 95.  # a limit change on the motorway: the rule of the other options


@pytest.mark.parametrize(('link_class', 'before', 'limit', 'after'), ((1, 110., 80., 95.), (0, 60., 100., 110.)))
def test_option_4_follows_the_limit_of_the_road_after_the_ramp(auto_drive, link_class, before, limit, after):
  road = Road(auto_drive, speed=before)
  road.on(link_class, 0. if link_class == 0 else 100., 2.)  # also where the last known limit was the same 100
  assert road.on(2, 40., 5.) == before
  assert road.on(1, limit, .02) == after
  assert road.on(1, limit, 3.) == after


@pytest.mark.parametrize(('option', 'expected'), ((2, 75.), (4, 110.)))
def test_a_road_without_a_limit_after_the_ramp_keeps_the_set_speed(auto_drive, option, expected):
  # Also right at the end of the ramp, where a known limit is otherwise remembered for a second.
  road = Road(auto_drive, option)
  assert road.on(2, 40., 5.) == expected
  assert road.on(0, 0., .02) == expected
  assert road.on(0, 0., 5.) == expected


def test_option_4_keeps_a_speed_chosen_on_the_ramp_until_the_next_limit(auto_drive):
  road = Road(auto_drive, speed=90.)
  offset = road.helper.auto_speed_offset
  road.on(2, 40., 3.)
  assert road.press('decelCruise') == 89. and road.helper.auto_speed_offset == offset
  assert road.on(2, 40., 3.) == 89. and road.on(0, 0., 3.) == 89.
  assert road.on(1, 100., .1) == 110.  # the same limit as before the ramp, but the press was no answer to it


def test_option_4_engaged_on_the_ramp_waits_for_the_next_road(auto_drive):
  road = Road(auto_drive, speed=60.)
  road.helper._reset_auto_mode_session()
  assert road.on(2, 40., 3.) == 60.
  assert road.on(1, 100., .1) == 110.


def test_option_4_camera_on_the_ramp_changes_nothing(auto_drive):
  # Set speed 90 on a 100 road: the speed the driver keeps there; a camera passed on the ramp must not resync it.
  road = Road(auto_drive, speed=90.)
  road.on(2, 40., 1.)
  road.state.mapSource = 2
  assert road.on(2, 40., 3.) == 90.
  road.state.mapSource = 0
  assert road.on(2, 40., 3.) == 90.
  assert road.on(1, 100., 3.) == 90.


def test_option_4_ignores_the_mixed_limit_on_an_unclassified_road(auto_drive):
  # The stock navigation announces 30-60 for a few seconds (4BE); options 1 and 3 lower the set speed for good.
  for option, expected in ((1, 60.), (2, 70.), (4, 70.)):
    road = Road(auto_drive, option, speed=70.)
    road.helper.auto_source_high = False
    road.on(0, 0., 2.)
    road.state.speedLimit = 50.
    road.on(0, 0., 3.)
    road.state.speedLimit = 0.
    assert road.on(0, 0., 3.) == expected


def test_option_4_does_not_return_from_congestion_on_a_ramp(auto_drive):
  road = Road(auto_drive)
  assert road.helper._route_clear_target(road.state) == 110.
  road.state.navLinkClass = 2
  assert road.helper._route_clear_target(road.state) is None
