"""Mode 5 4A3 camera hold release at the HDA final target, through the full cruise update.

Numbered tests follow the required test table of the camera hold release change:
the hold is released once per camera when the live HDA camera deceleration is
at its final target and the car stays at or below it for 0.3 s. Neither the 4BE
camera distance nor passing the camera is required.
"""
import pytest

from openpilot.cereal import custom
from openpilot.selfdrive.car import cruise
from openpilot.selfdrive.car.cruise import (
  AUTO_CAMERA_HOLD_4A3, AUTO_CAMERA_HOLD_CARROT, AUTO_CAMERA_HOLD_DONE, AUTO_CAMERA_HOLD_DRIVER,
  AUTO_CAMERA_HOLD_HDA, AUTO_CAMERA_HOLD_LONG, AUTO_CAMERA_HOLD_SECTION, AUTO_CAMERA_HOLD_TARGET,
  AUTO_CAMERA_RELEASE_FRAMES as FRAMES,
)
from openpilot.selfdrive.car.tests.test_auto_mode_camera import auto_drive  # noqa: F401
from openpilot.selfdrive.car.tests.test_can_cruise_recovery import integrated_drive  # noqa: F401

LIMIT = 70.       # 4A3 camera limit
FINAL = 66.5      # HDA final target with AutoNaviSpeedSafetyFactor 95
START = 110.      # 100 km/h road + saved offset 10
RELEASED = 90.    # 70 + round((110 - 70) / 2)


class Recorder:
  def __init__(self):
    self.events = []

  def event(self, name, **fields):
    self.events.append((name, fields))

  @property
  def releases(self):
    return [f for _, f in self.events if f.get("released")]

  @property
  def reasons(self):
    return [f["reason"] for _, f in self.events if "reason" in f]


class Camera:
  """A 4A3 fixed camera (MapSource 2, confirmed no section) with HDA control."""

  def __init__(self, drive, recorder, prompts):
    self.drive, self.helper, self.state, self.log, self.prompts = drive, drive.helper, drive.state, recorder, prompts
    self.now = 1.

  def announce(self, limit=LIMIT):
    self.state.mapSource = 2
    self.state.navSpeedLimit = self.state.speedLimit = limit
    self.state.navSectionValid = True
    self.state.navSectionActive = False

  def hda(self, limit=LIMIT, *, ego, desired=None, source="HDA", distance=1., spd_type=1):
    """carrotMan as CarrotServ publishes it; desired defaults to the HDA final target."""
    self.drive.control.longActive = True
    self.state.vEgo = self.state.vEgoCluster = ego / 3.6
    self.drive.sm.data['carrotMan'] = custom.CarrotMan(
      nRoadLimitSpeed=int(limit), xSpdType=spd_type, xSpdLimit=int(limit), xSpdDist=int(distance),
      desiredSpeed=int(limit * .95) if desired is None else desired, desiredSource=source)
    self.drive.sm.alive['carrotMan'] = self.drive.sm.valid['carrotMan'] = True

  def run(self, frames=1, **step):
    speed = None
    for _ in range(frames):
      self.drive.step(self.now, full_update=True, **step)
      assert 'Auto Mode Error:' not in self.helper.log
      speed = float(self.helper.v_cruise_kph)
      self.now += .01
    return speed

  def clear(self, limit=100.):
    self.state.mapSource = 0
    self.state.navSpeedLimit = self.state.speedLimit = limit
    self.state.navCameraDistance = 0.
    self.drive.sm.data['carrotMan'] = custom.CarrotMan(desiredSpeed=250, desiredSource="road", xSpdType=-1)

  def button(self, kind):
    self.state.buttonEvents = [{'type': kind, 'pressed': True}]
    self.run()
    self.state.buttonEvents = [{'type': kind, 'pressed': False}]
    speed = self.run()
    self.state.buttonEvents = []
    return speed


@pytest.fixture
def camera(auto_drive, monkeypatch):  # noqa: F811
  recorder, prompts = Recorder(), []
  monkeypatch.setattr(cruise, "cloudlog", recorder)
  monkeypatch.setattr(auto_drive.helper, "_auto_mode_prompt", prompts.append)
  helper = auto_drive.helper
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = START
  helper.auto_prev_limit = 100.
  helper.auto_speed_offset = 10.
  cam = Camera(auto_drive, recorder, prompts)
  cam.state.navCameraDistance = 0.
  cam.state.speedLimitDistance = 1.
  cam.announce()
  return cam


def test_01_camera_hold_stays_until_hda_target_is_reached(camera):
  camera.hda(ego=75.)
  assert camera.run(5 * FRAMES) == START
  # HDA still decelerating toward the camera: not the final target yet.
  camera.hda(ego=65., desired=80)
  assert camera.run(5 * FRAMES) == START
  assert camera.helper.camera_pending
  assert not camera.helper.auto_camera_prepass_done
  assert camera.log.releases == []
  # Logged on change only, not each of the 1000 frames.
  assert camera.log.reasons == [AUTO_CAMERA_HOLD_TARGET]


def test_02_hda_target_reached_evaluates_auto_mode_once(camera):
  camera.hda(ego=65.)
  assert camera.run(FRAMES - 1) == START
  assert camera.run() == RELEASED
  helper = camera.helper
  assert helper.auto_camera_prepass_done
  assert helper.camera_pending  # the camera hold itself stays until the announcement ends
  assert len(camera.prompts) == 1
  (release,) = camera.log.releases
  assert release["map_source"] == 2
  assert release["limit_4a3"] == LIMIT
  assert release["hda_target_kph"] == pytest.approx(FINAL)
  assert release["ego_kph"] == pytest.approx(65.)
  assert (release["v_cruise_before_kph"], release["v_cruise_after_kph"]) == (START, RELEASED)
  assert release["done"]
  assert "Auto camera hold released" in helper.log or "Auto target change" in helper.log
  assert camera.run(10 * FRAMES) == RELEASED
  assert len(camera.prompts) == 1
  assert len(camera.log.releases) == 1


@pytest.mark.parametrize("cam_distance,mixed_distance", ((0., 0.), (0., 1.), (0., 420.)))
def test_03_no_4be_camera_distance_still_releases(camera, cam_distance, mixed_distance):
  camera.state.navCameraDistance = cam_distance
  camera.state.speedLimitDistance = mixed_distance
  camera.hda(ego=65., distance=mixed_distance)
  assert camera.run(FRAMES) == RELEASED
  assert len(camera.log.releases) == 1


@pytest.mark.parametrize("hda_limit,ego,expected", ((LIMIT, 65., RELEASED), (60., 56., RELEASED)))
def test_04_expired_4be_with_valid_hda_and_4a3_releases(camera, hda_limit, ego, expected):
  # A stale 4BE queue camera: mixed limit and its validity flag from 4BE.
  camera.state.speedLimitDataValid = False
  camera.state.speedLimit = 60.
  camera.hda(hda_limit, ego=ego)
  assert camera.run(FRAMES) == expected
  assert camera.helper.auto_camera_prepass_done


def test_05_camera_distance_jumps_never_trigger_or_retrigger(camera):
  # Distance changes alone, with HDA not at its final target: no release.
  for distance in (50., 5., 0., 400., 1.):
    camera.state.navCameraDistance = camera.state.speedLimitDistance = distance
    camera.hda(ego=75., desired=80, distance=distance)
    assert camera.run(FRAMES) == START
  # A jump during the dwell takes HDA out of its final target and restarts it.
  camera.hda(ego=65.)
  assert camera.run(FRAMES - 5) == START
  camera.state.navCameraDistance = camera.state.speedLimitDistance = 400.
  camera.hda(ego=65., desired=90, distance=400.)
  assert camera.run(5) == START
  camera.state.navCameraDistance = camera.state.speedLimitDistance = 30.
  camera.hda(ego=65., distance=30.)
  assert camera.run(FRAMES - 1) == START
  assert camera.run() == RELEASED
  # After the release, resets and jumps of the distance never repeat it.
  for distance, desired in ((0., None), (400., 90), (1., None), (2500., 100), (10., None)):
    camera.state.navCameraDistance = camera.state.speedLimitDistance = distance
    camera.hda(ego=65., desired=desired, distance=distance)
    assert camera.run(2 * FRAMES) == RELEASED
  assert len(camera.log.releases) == 1
  assert len(camera.prompts) == 1


def test_06_speed_oscillating_around_target_releases_once(camera):
  for cycle in range(12):
    camera.hda(ego=65. if cycle % 2 else 68.)
    assert camera.run(FRAMES - 10) == START
  camera.hda(ego=66.)
  assert camera.run(FRAMES) == RELEASED
  for cycle in range(12):
    camera.hda(ego=65. if cycle % 2 else 68.)
    assert camera.run(FRAMES + 3) == RELEASED
  assert len(camera.log.releases) == 1
  assert len(camera.prompts) == 1


def test_07_manual_speed_change_during_camera_keeps_driver_priority(camera):
  camera.hda(ego=75.)
  camera.run(10)
  assert camera.button('decelCruise') == START - 1
  assert camera.helper.auto_camera_override
  camera.hda(ego=65.)
  assert camera.run(5 * FRAMES) == START - 1
  assert not camera.helper.auto_camera_prepass_done
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_DRIVER
  # The driver's speed also stays on clearance: no camera resync.
  camera.clear(LIMIT)
  assert camera.run(FRAMES) == START - 1
  assert camera.log.releases == []


def test_07_gas_pedal_during_dwell_keeps_driver_priority(camera):
  camera.hda(ego=65.)
  assert camera.run(FRAMES - 1) == START
  # Held longer than the 0.4 s gas tap, which is its own driver speed change.
  camera.state.gasPressed = True
  assert camera.run(3 * FRAMES) == START
  assert not camera.helper.auto_camera_prepass_done
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_DRIVER
  camera.state.gasPressed = False
  assert camera.run(FRAMES - 1) == START
  assert camera.run() == RELEASED


def test_07_gas_tap_during_camera_keeps_existing_resync_result(camera):
  camera.hda(ego=65.)
  assert camera.run(FRAMES - 1) == START
  camera.state.gasPressed = True
  camera.run(10)
  camera.state.gasPressed = False
  tapped = camera.run()
  # The existing gas tap (< 0.4 s) speed-up is not a mode-5 manual speed
  # choice, before or after this change. 8549f22 applied the camera offset
  # to it on clearance (120 -> 95); the release applies the same offset once
  # the dwell restarts after the pedal, and clearance adds nothing.
  assert tapped == START + 10
  assert not camera.helper.auto_camera_override
  # The frame that applied the tap is the first dwell frame after the pedal.
  assert camera.run(FRAMES - 2) == tapped
  assert camera.run() == 95.
  assert camera.helper.auto_camera_prepass_done
  assert camera.run(5 * FRAMES) == 95.
  camera.clear(LIMIT)
  assert camera.run(3 * FRAMES) == 95.
  assert len(camera.log.releases) == 1


def test_08_section_camera_keeps_existing_section_logic(camera):
  camera.state.navSectionActive = True
  camera.hda(ego=65.)
  assert camera.run() == RELEASED  # existing section path applies 70 + offset at once
  assert camera.run(3 * FRAMES) == RELEASED
  camera.state.navSectionActive = False
  assert camera.run(3 * FRAMES) == RELEASED
  assert not camera.helper.auto_camera_prepass_done
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_SECTION
  camera.clear(LIMIT)
  assert camera.run(FRAMES) == RELEASED
  assert camera.log.releases == []


def test_08_unknown_section_state_is_never_a_fixed_camera(camera):
  camera.state.navSectionValid = False
  camera.hda(ego=65.)
  assert camera.run(5 * FRAMES) == START
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_SECTION
  assert camera.log.releases == []
  # The existing clearance resync is unchanged.
  camera.clear(LIMIT)
  assert camera.run() == RELEASED
  assert camera.log.releases == []


def test_09_route_deviation_is_not_a_camera_pass(camera):
  camera.hda(ego=75.)
  assert camera.run(FRAMES) == START
  # Rerouting: the 4BE queue and HDA camera control drop, the car slows down.
  camera.state.navCameraDistance = camera.state.speedLimitDistance = 0.
  camera.hda(ego=60., source="road", spd_type=-1, desired=100)
  assert camera.run(5 * FRAMES) == START
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_HDA
  camera.clear(100.)
  assert camera.run(FRAMES) == START
  assert not camera.helper.auto_camera_prepass_done
  assert camera.log.releases == []


@pytest.mark.parametrize("field,value", (("navDataValid", False), ("canValid", False), ("navSpeedLimit", 0.)))
def test_10_temporary_4a3_loss_never_releases_or_resets(camera, field, value):
  camera.hda(ego=65.)
  assert camera.run(FRAMES - 5) == START
  setattr(camera.state, field, value)
  assert camera.run(2 * FRAMES) == START
  assert camera.helper.auto_camera_seen
  assert not camera.helper.auto_camera_prepass_done
  setattr(camera.state, field, LIMIT if field == "navSpeedLimit" else True)
  # The dwell starts again with fresh data.
  assert camera.run(FRAMES - 1) == START
  assert camera.run() == RELEASED
  # A loss after the release keeps this camera done.
  setattr(camera.state, field, value)
  assert camera.run(2 * FRAMES) == RELEASED
  setattr(camera.state, field, LIMIT if field == "navSpeedLimit" else True)
  assert camera.run(3 * FRAMES) == RELEASED
  assert camera.helper.auto_camera_prepass_done
  assert len(camera.log.releases) == 1
  if field != "navSpeedLimit":
    # Lost 4A3 is reported, then why the returning camera does not release again.
    assert camera.log.reasons[-2:] == [AUTO_CAMERA_HOLD_4A3, AUTO_CAMERA_HOLD_DONE]


@pytest.mark.parametrize("clear_limit,between", ((100., 110.), (0., RELEASED)))
def test_11_consecutive_cameras_release_independently(camera, clear_limit, between):
  camera.hda(ego=65.)
  assert camera.run(FRAMES) == RELEASED
  camera.clear(clear_limit)
  assert camera.run(FRAMES) == between
  camera.announce(60.)
  camera.hda(60., ego=56.)
  # 60 + round((between - 60) / 2): one release for the second camera too.
  expected = 60. + round((between - 60.) / 2. / 5.) * 5.
  assert camera.run(FRAMES - 1) == between
  assert camera.run() == expected
  assert camera.run(3 * FRAMES) == expected
  releases = camera.log.releases
  assert [r["limit_4a3"] for r in releases] == [LIMIT, 60.]


@pytest.mark.parametrize("source,desired,spd_type", (
  ("VTRUN", 50, 1),   # curve target below HDA's
  ("MODEL", 50, 1),
  ("HDA", 80, 1),     # lead car slows us, HDA still decelerating
  ("road", 100, -1),  # no HDA camera control
))
def test_12_lead_or_curve_slowdown_without_hda_final_target_holds(camera, source, desired, spd_type):
  camera.hda(ego=50., source=source, desired=desired, spd_type=spd_type)
  assert camera.run(5 * FRAMES) == START
  assert not camera.helper.auto_camera_prepass_done
  assert camera.log.releases == []


@pytest.mark.parametrize("clear_limit", (LIMIT, 0.))
def test_13_clearance_after_release_does_not_repeat(camera, clear_limit):
  camera.hda(ego=65.)
  assert camera.run(FRAMES) == RELEASED
  camera.clear(clear_limit)
  assert camera.run(3 * FRAMES) == RELEASED
  assert len(camera.log.releases) == 1
  assert len(camera.prompts) == 1
  assert not camera.helper.auto_camera_seen


def test_14_inactive_longitudinal_control_never_changes_speed(camera):
  camera.hda(ego=65.)
  camera.drive.control.longActive = False
  assert camera.run(5 * FRAMES) == START
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_LONG
  camera.drive.control.longActive = True
  camera.helper.CP.openpilotLongitudinalControl = False
  assert camera.run(5 * FRAMES) == START
  assert camera.log.releases == []


def test_15_lower_existing_set_speed_is_never_raised(camera):
  camera.helper.v_cruise_kph = camera.helper.v_cruise_cluster_kph = 60.
  camera.hda(ego=55.)
  assert camera.run(FRAMES) == 60.
  assert camera.helper.auto_camera_prepass_done
  assert camera.prompts == []
  (release,) = camera.log.releases
  assert release["v_cruise_before_kph"] == release["v_cruise_after_kph"] == 60.


def test_16_hda_limit_keeps_capping_after_release(camera):
  camera.hda(ego=65.)
  assert camera.run(FRAMES) == RELEASED
  # The planner keeps min(set speed, carrotMan.desiredSpeed): HDA still caps it.
  desired = camera.drive.sm['carrotMan'].desiredSpeed
  assert min(camera.helper.v_cruise_kph, desired) == int(FINAL)
  # A new 4A3 limit during the same announcement never raises the set speed.
  camera.state.navSpeedLimit = 100.
  assert camera.run(3 * FRAMES) == RELEASED
  assert camera.helper.camera_pending


def test_carrot_cruise_coast_holds_release(camera):
  camera.helper.carrot_cruise_active = True
  camera.hda(ego=65.)
  camera.run(3 * FRAMES)
  assert not camera.helper.auto_camera_prepass_done
  assert camera.helper.auto_camera_hold_reason == AUTO_CAMERA_HOLD_CARROT
  assert camera.log.releases == []
