"""Carrot Cruise return under an active 4A3 camera, through the full update_v_cruise path.

Drive 00000da7: LfaButtonMode 2, MyDrivingMode 5, set speed 70 on a 60 road with a 4A3 60
camera ahead (mapSource 2). A short LFA press started Carrot Cruise, the car slowed to
14 km/h in traffic and the gas pedal ended it 13 s after the press. The camera hold then
kept the coast speed, 14 km/h, as the new set speed for 25 s until the driver canceled. The hold must keep the camera's own
limit instead, never more than the auto-mode target, and return to that target once the
camera is verifiably behind.
"""
import pytest

from openpilot.selfdrive.car.tests.test_can_cruise_recovery import integrated_drive as integrated_drive
from openpilot.selfdrive.car.tests import test_auto_mode_policy
from openpilot.selfdrive.car.tests.test_auto_mode_policy import configure, step, tap


auto_drive = test_auto_mode_policy.auto_drive


def set_speed(drive, kph):
  drive.state.vEgo = drive.state.vEgoCluster = kph / 3.6


def lfa_coast_under_camera(drive, *, speed=70., limit=60., coast_to=14):
  helper = configure(drive, speed=speed, pure=limit, mixed=limit, prior=limit, offset=speed - limit)
  drive.settings['LfaButtonMode'] = helper._lfa_button_mode = 2
  drive.state.navLinkClass = 0
  drive.state.mapSource = 2
  drive.state.navSectionValid = True
  drive.state.navSectionActive = False
  set_speed(drive, speed)
  now = 1.
  assert step(drive, now) == pytest.approx(speed)
  now += .01
  tap(drive, now, 'lfaButton')
  assert helper.carrot_cruise_active
  now += .02
  for kph in range(int(speed), coast_to - 1, -1):
    set_speed(drive, kph)
    now += .2
    step(drive, now)
  assert helper.carrot_cruise_active
  assert helper.v_cruise_kph == pytest.approx(coast_to)
  return helper, now


def run(drive, now, seconds):
  for _ in range(int(seconds * 100)):
    now += .01
    v = step(drive, now)
  return v, now


def test_gas_exit_under_camera_holds_the_camera_limit_not_the_coast_speed(auto_drive):
  drive = auto_drive
  helper, now = lfa_coast_under_camera(drive)

  drive.state.gasPressed = True
  now += .01
  assert step(drive, now) == pytest.approx(60.)  # was 14
  assert not helper.carrot_cruise_active
  assert helper.camera_pending
  assert helper._carrot_restore_deferred_target == pytest.approx(70.)

  drive.state.gasPressed = False
  v, now = run(drive, now, 1.)
  assert v == pytest.approx(60.)
  assert helper._carrot_restore_deferred_target == pytest.approx(70.)

  # Camera behind: the camera hold ends and mode 5 returns to its own target. The deferred
  # restore target waits for a fresh positive 4A3 limit before it is consumed.
  drive.state.mapSource = 1
  drive.state.navSpeedLimit = 0.
  v, now = run(drive, now, 1.)
  assert v == pytest.approx(70.)
  assert not helper.camera_pending
  assert helper._carrot_restore_deferred_target == pytest.approx(70.)

  drive.state.navSpeedLimit = 60.
  v, now = run(drive, now, .1)
  assert v == pytest.approx(70.)
  assert helper._carrot_restore_deferred_target is None


def test_lfa_return_under_camera_holds_the_camera_limit(auto_drive):
  drive = auto_drive
  helper, now = lfa_coast_under_camera(drive, coast_to=30)
  now += .01
  assert tap(drive, now, 'lfaButton') == pytest.approx(60.)  # was 30
  assert not helper.carrot_cruise_active
  assert helper._carrot_restore_deferred_target == pytest.approx(70.)


def test_coast_above_the_camera_limit_keeps_the_coast_speed(auto_drive):
  drive = auto_drive
  helper, now = lfa_coast_under_camera(drive, speed=90., limit=60., coast_to=75)
  drive.state.gasPressed = True
  now += .01
  assert step(drive, now) == pytest.approx(75.)
  assert helper._carrot_restore_deferred_target == pytest.approx(90.)


def test_unknown_camera_limit_keeps_the_coast_speed(auto_drive):
  drive = auto_drive
  helper, now = lfa_coast_under_camera(drive, coast_to=30)
  drive.state.navSpeedLimit = 0.
  drive.state.gasPressed = True
  now += .01
  assert step(drive, now) == pytest.approx(30.)
