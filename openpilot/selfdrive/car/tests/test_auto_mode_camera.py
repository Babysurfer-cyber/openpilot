"""Section-start signals release auto-mode camera hold through the full cruise update."""

from types import SimpleNamespace

import pytest

from openpilot.cereal import custom
from opendbc.car.hyundai.carstate import CarState
from openpilot.selfdrive.car.cruise import AUTO_CAMERA_RELEASE_FRAMES
from openpilot.selfdrive.car.tests import test_can_cruise_recovery


# Register the shared fixture with pytest in this test module.
integrated_drive = test_can_cruise_recovery.integrated_drive


@pytest.fixture
def auto_drive(integrated_drive, monkeypatch):
  drive = integrated_drive
  helper = drive.helper
  original_get_int = helper.params.get_int
  monkeypatch.setattr(helper.params, 'get_int',
                      lambda key: {'MyDrivingMode': 5, 'AutoNaviSpeedCtrlEnd': 6}.get(key, original_get_int(key)))
  original_get_float = helper.params.get_float
  monkeypatch.setattr(helper.params, 'get_float',
                      lambda key: 95. if key == 'AutoNaviSpeedSafetyFactor' else original_get_float(key))
  helper.update_params(True)
  helper.current_driving_mode = 5
  helper.enabled_last = True
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 110.
  helper.auto_prev_limit = 100.
  helper.auto_speed_offset = 10.
  drive.state.navDataValid = drive.state.speedLimitDataValid = True
  drive.state.navSpeedLimit = drive.state.speedLimit = 100.
  drive.state.navLinkClass = 1
  drive.state.navTollExist = 0
  drive.state.mapSource = 0
  # Start the real mode-5 session before introducing the new camera warning.
  # This isolates camera gating from the separate mode-entry synchronization.
  update(drive, .5)
  drive.state.navSpeedLimit = 80.
  drive.state.speedLimit = 50.
  drive.state.mapSource = 2
  return drive


def update(drive, now):
  drive.step(now, full_update=True)
  assert 'Auto Mode Error:' not in drive.helper.log
  return float(drive.helper.v_cruise_kph)


def set_hda(drive, limit, distance, *, ego_kph=None, desired=None, source="HDA"):
  safe = limit * .95
  drive.control.longActive = True
  drive.state.navCameraDistance = drive.state.speedLimitDistance = distance
  drive.state.vEgo = drive.state.vEgoCluster = (safe - .1 if ego_kph is None else ego_kph) / 3.6
  drive.sm.data['carrotMan'] = custom.CarrotMan(
    nRoadLimitSpeed=int(limit), xSpdType=1, xSpdLimit=int(limit),
    xSpdDist=int(distance), desiredSpeed=int(safe) if desired is None else desired,
    desiredSource=source,
  )
  drive.sm.alive['carrotMan'] = drive.sm.valid['carrotMan'] = True


def test_approach_announcement_holds_speed_before_section_start(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  for index in range(5):
    assert update(drive, 1. + index * .01) == 110.
    assert drive.helper.camera_pending
    assert drive.helper.auto_prev_limit == 100.


def test_section_start_applies_new_limit_while_camera_flag_stays_set(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  assert update(drive, 1.) == 110.
  drive.state.navSectionActive = True
  assert update(drive, 1.01) == 95.
  assert drive.state.mapSource == 2
  assert not drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 80.


def test_section_active_does_not_repeat_the_same_speed_reduction(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 95.
  for index in range(1, 30):
    assert update(drive, 1. + index * .01) == 95.
    assert not drive.helper.camera_pending


def test_section_exit_waits_for_remaining_camera_announcement_to_clear(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 95.
  drive.state.navSectionActive = False
  drive.state.navSpeedLimit = 100.
  assert update(drive, 1.01) == 95.
  assert drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 80.
  drive.state.mapSource = 0
  assert update(drive, 1.02) == 110.
  assert not drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 100.


@pytest.mark.parametrize(('can_valid', 'section_valid', 'section_active'), (
  (False, True, True),
  (True, False, True),
  (True, False, False),
  (True, True, False),
))
def test_invalid_or_outside_section_cannot_release_camera_hold(
  auto_drive, can_valid, section_valid, section_active,
):
  drive = auto_drive
  drive.state.canValid = can_valid
  drive.state.navSectionValid = section_valid
  drive.state.navSectionActive = section_active
  assert update(drive, 1.) == 110.
  assert drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 100.


def test_default_section_fields_preserve_existing_camera_hold(auto_drive):
  drive = auto_drive
  assert not drive.state.navSectionValid
  assert not drive.state.navSectionActive
  assert update(drive, 1.) == 110.
  assert drive.helper.camera_pending


def test_unavailable_section_signal_reinstates_camera_hold(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 95.
  drive.state.navSectionValid = False
  drive.state.navSpeedLimit = 60.
  assert update(drive, 1.01) == 95.
  assert drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 80.


def test_section_start_retains_pure_navigation_source_above_90(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 95.
  assert drive.helper.auto_prev_limit == 80.
  assert drive.state.speedLimit == 50.


def test_missing_pure_navigation_limit_never_falls_back_to_mixed_on_mainline(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  drive.state.navSpeedLimit = 0.
  assert update(drive, 1.) == 110.
  assert not drive.helper.camera_pending
  assert drive.helper.auto_prev_limit == 100.


def test_non_auto_mode_does_not_apply_section_camera_speed_change(auto_drive):
  drive = auto_drive
  drive.helper.frame = 1
  drive.helper.current_driving_mode = 3
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 110.
  assert drive.helper.auto_prev_limit == 0.


@pytest.mark.parametrize(('average_speed', 'age_ns', 'valid', 'active'), (
  (0, 0, True, False),
  (80, 500_000_000, True, True),
  (80, 1_000_000_001, False, False),
))
def test_navigation_section_decode_and_freshness_control_real_cruise_hold(
  auto_drive, average_speed, age_ns, valid, active,
):
  drive = auto_drive
  now_ns = 5_000_000_000
  cp = SimpleNamespace(
    _last_update_nanos=now_ns,
    ts_nanos={'NEW_MSG_4B4': {'POS_RANGE_AVG_SPEED': now_ns - age_ns}},
    vl={'NEW_MSG_4B4': {'POS_RANGE_AVG_SPEED': average_speed}},
  )
  # Exercise the real decoder and ensure loss/invalidity clears previous flags.
  drive.state.navSectionValid = drive.state.navSectionActive = True
  decoder = CarState.__new__(CarState)
  decoder._update_vehicle_navi_section(cp, drive.state)
  assert drive.state.navSectionValid == valid
  assert drive.state.navSectionActive == active
  assert update(drive, 1.) == (95. if active else 110.)
  assert drive.helper.camera_pending != active

def test_fixed_camera_clear_resyncs_same_pure_limit_after_high_manual_setpoint(auto_drive):
  drive = auto_drive
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 100.
  helper.auto_prev_limit = 80.
  helper.auto_speed_offset = 10.
  # Unknown LinkClass retains the existing high-speed 4A3 source.
  drive.state.navLinkClass = 0
  drive.state.speedLimit = 50.  # Mixed 4BE must not replace 4A3's 80.
  drive.state.navSpeedLimit = 80.
  drive.state.mapSource = 2

  assert update(drive, 1.) == 100.
  assert helper.camera_pending
  assert helper.auto_camera_seen

  drive.state.mapSource = 0
  assert update(drive, 1.01) == 90.
  assert not helper.camera_pending
  assert helper.auto_source_high is True
  assert helper.auto_prev_limit == 80.
  assert not helper.auto_camera_seen
  assert update(drive, 1.02) == 90.


def test_fixed_camera_never_releases_from_elapsed_frames_alone(auto_drive):
  drive = auto_drive
  drive.helper.v_cruise_kph = drive.helper.v_cruise_cluster_kph = 100.
  drive.helper.auto_prev_limit = 80.
  drive.state.navSpeedLimit = 80.
  drive.state.mapSource = 2
  for index in range(25):
    assert update(drive, 1. + index * .01) == 100.
    assert drive.helper.camera_pending
  assert drive.helper.auto_camera_seen


def test_fixed_camera_clear_waits_for_fresh_valid_pure_limit(auto_drive):
  drive = auto_drive
  drive.helper.v_cruise_kph = drive.helper.v_cruise_cluster_kph = 100.
  drive.helper.auto_prev_limit = 80.
  drive.helper.auto_speed_offset = 10.
  drive.state.mapSource = 2
  drive.state.navSpeedLimit = 80.
  assert update(drive, 1.) == 100.

  drive.state.navDataValid = False
  drive.state.mapSource = 0
  assert update(drive, 1.01) == 100.
  assert drive.helper.auto_camera_seen

  drive.state.navDataValid = True
  drive.state.navSpeedLimit = 0
  assert update(drive, 1.02) == 100.
  assert drive.helper.auto_camera_seen

  drive.state.navSpeedLimit = 80.
  assert update(drive, 1.03) == 90.
  assert not drive.helper.auto_camera_seen


def test_section_camera_clear_does_not_apply_second_same_limit_change(auto_drive):
  drive = auto_drive
  drive.helper.v_cruise_kph = drive.helper.v_cruise_cluster_kph = 95.
  drive.helper.auto_prev_limit = 80.
  drive.helper.auto_speed_offset = 10.
  drive.state.navSpeedLimit = 80.
  drive.state.navSectionValid = drive.state.navSectionActive = True
  assert update(drive, 1.) == 95.
  assert drive.helper.auto_camera_section_seen

  drive.state.navSectionActive = False
  drive.state.mapSource = 0
  assert update(drive, 1.01) == 95.
  assert not drive.helper.auto_camera_seen


def test_manual_speed_override_during_camera_stays_authoritative_on_clear(auto_drive):
  drive = auto_drive
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 100.
  helper.auto_prev_limit = 80.
  helper.auto_speed_offset = 10.
  drive.state.navSpeedLimit = 80.
  drive.state.mapSource = 2
  assert update(drive, 1.) == 100.

  assert helper._update_auto_mode_target(
    drive.state, drive.control, 100., physical_speed_button=True,
    manual_speed_change=True, restore_speed=None,
  ) == 100.
  assert helper.auto_camera_override

  drive.state.mapSource = 0
  assert update(drive, 1.01) == 100.
  assert not helper.auto_camera_seen



def hold_hda(drive, now, frames=AUTO_CAMERA_RELEASE_FRAMES):
  """Keep the current HDA state for `frames` 100 Hz updates; return the last set speed and time."""
  speed = None
  for index in range(frames):
    speed = update(drive, now + index * .01)
  return speed, now + frames * .01


@pytest.mark.parametrize("link_class,start,limit,expected", (
  (1, 100., 70., 85.),
  (0, 80., 50., 65.),
  (2, 80., 50., 65.),
))
def test_hda_completion_updates_once_before_clear(auto_drive, monkeypatch, link_class, start, limit, expected):
  drive = auto_drive
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = start
  helper.auto_prev_limit = limit
  helper.auto_speed_offset = 10.
  prompts = []
  monkeypatch.setattr(helper, "_auto_mode_prompt", prompts.append)
  drive.state.navLinkClass = link_class
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  drive.state.navSpeedLimit = drive.state.speedLimit = limit
  set_hda(drive, limit, 150., desired=int(limit))
  assert update(drive, 1.) == start
  set_hda(drive, limit, 50., ego_kph=limit)
  assert update(drive, 1.01) == start
  set_hda(drive, limit, 50.)
  # The final target must hold for the whole dwell, then exactly one update.
  speed, now = hold_hda(drive, 1.02, AUTO_CAMERA_RELEASE_FRAMES - 1)
  assert speed == start
  assert not helper.auto_camera_prepass_done
  assert update(drive, now) == expected
  assert helper.camera_pending
  assert helper.auto_camera_prepass_done
  assert len(prompts) == 1
  for index in range(1, 12):
    set_hda(drive, limit, 5.)
    assert update(drive, now + index * .01) == expected
  # A matching limit on clearance must not force a second calculation.
  drive.state.mapSource = 1
  drive.state.navCameraDistance = 0.
  assert update(drive, now + .2) == expected
  assert len(prompts) == 1


@pytest.mark.parametrize("field,value", (
  ("vEgo", 25.),
  ("navDataValid", False),
  ("canValid", False),
  ("navSectionValid", False),
  ("navSpeedLimit", 0.),
  ("gasPressed", True),
))
def test_hda_completion_rejects_unknown_or_overridden_data(auto_drive, field, value):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  set_hda(drive, 70., 50.)
  setattr(drive.state, field, value)
  assert hold_hda(drive, 1., 3 * AUTO_CAMERA_RELEASE_FRAMES)[0] == 110.
  assert not drive.helper.auto_camera_prepass_done


@pytest.mark.parametrize("field,value", (
  ("navCameraDistance", 0.),
  ("navCameraDistance", 150.),
  ("speedLimitDistance", 0.),
  ("speedLimitDataValid", False),
  ("speedLimit", 50.),
))
def test_hda_completion_does_not_need_4be_or_camera_distance(auto_drive, field, value):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  set_hda(drive, 70., 50.)
  setattr(drive.state, field, value)
  assert hold_hda(drive, 1.)[0] == 90.
  assert drive.helper.auto_camera_prepass_done


def test_hda_completion_cannot_accelerate(auto_drive):
  drive = auto_drive
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 60.
  drive.state.navSectionValid = True
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  set_hda(drive, 70., 50., ego_kph=55.)
  speed, now = hold_hda(drive, 1.)
  assert speed == 60.
  assert helper.auto_camera_prepass_done
  drive.state.mapSource = 1
  drive.state.navCameraDistance = 0.
  assert update(drive, now) == 60.


def test_hda_completion_zero_limit_on_clear_never_replays_cache(auto_drive):
  drive = auto_drive
  helper = drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 100.
  drive.state.navSectionValid = True
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  set_hda(drive, 70., 50.)
  speed, now = hold_hda(drive, 1.)
  assert speed == 85.
  drive.state.mapSource = 1
  drive.state.navCameraDistance = 0.
  drive.state.navSpeedLimit = drive.state.speedLimit = 0.
  assert update(drive, now) == 85.
  assert helper.memorized_nav_limit == 0
  assert not helper.auto_camera_seen


def test_hda_completion_does_not_replace_active_section_logic(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = drive.state.navSectionActive = True
  drive.state.speedLimit = 80.
  set_hda(drive, 80., 50.)
  speed, now = hold_hda(drive, 1.)
  assert speed == 95.
  assert not drive.helper.auto_camera_prepass_done
  drive.state.navSectionActive = False
  drive.state.navSpeedLimit = 60.
  assert hold_hda(drive, now)[0] == 95.
  assert not drive.helper.auto_camera_prepass_done



@pytest.mark.parametrize("reason", ("no_hda", "wrong_source", "not_final_cap", "no_long_control",
                                  "stale", "invalid_message", "wrong_camera"))
def test_hda_completion_requires_live_matching_final_cap(auto_drive, reason):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  set_hda(drive, 70., 5.)
  if reason == "no_hda":
    drive.sm.alive['carrotMan'] = False
  elif reason == "wrong_source":
    drive.sm.data['carrotMan'].desiredSource = "MODEL"
  elif reason == "not_final_cap":
    drive.sm.data['carrotMan'].desiredSpeed = 80
  elif reason == "no_long_control":
    drive.control.longActive = False
  elif reason == "stale":
    drive.sm.recv_time['carrotMan'] = .5
  elif reason == "invalid_message":
    drive.sm.valid['carrotMan'] = False
  elif reason == "wrong_camera":
    drive.sm.data['carrotMan'].xSpdLimit = 80
  for index in range(3 * AUTO_CAMERA_RELEASE_FRAMES):
    drive.step(1. + index * .01, full_update=True, frozen_services=("carrotMan",) if reason == "stale" else ())
    assert 'Auto Mode Error:' not in drive.helper.log
    assert drive.helper.v_cruise_kph == 110.
  assert not drive.helper.auto_camera_prepass_done
  # A later matching, fresh final cap is eligible for exactly one reduction.
  set_hda(drive, 70., 50.)
  assert hold_hda(drive, 2.)[0] == 90.
  assert drive.helper.auto_camera_prepass_done


def test_hda_completion_without_camera_distance_releases_before_clear(auto_drive):
  drive = auto_drive
  drive.state.navSectionValid = True
  drive.state.navSpeedLimit = drive.state.speedLimit = 70.
  # 4A3 only: no 4BE camera distance, HDA runs on the synthesized distance.
  set_hda(drive, 70., 1.)
  drive.state.navCameraDistance = 0.
  speed, now = hold_hda(drive, 1.)
  assert speed == 90.
  assert drive.helper.auto_camera_prepass_done
  # Clearance does not run the old clear resync a second time.
  drive.state.mapSource = 0
  assert update(drive, now) == 90.
  assert not drive.helper.auto_camera_seen
