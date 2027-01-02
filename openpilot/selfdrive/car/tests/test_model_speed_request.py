"""ApplyModelSpeed asks before it raises the set speed: the offer itself, then real buttons through update_v_cruise."""

from types import SimpleNamespace

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car.model_speed_request import ModelSpeedRequest
from openpilot.selfdrive.car.tests.test_can_cruise_recovery import integrated_drive as integrated_drive

DT = 0.01


def run(request, seconds, wanted, set_kph=50., held=False):
  """Cycles in which an offer began."""
  return [i for i in range(round(seconds / DT)) if request.update(wanted, set_kph, held)]


def offered(wanted=67., set_kph=50.):
  request = ModelSpeedRequest(DT)
  assert len(run(request, 1.1, wanted, set_kph)) == 1
  return request


@pytest.mark.parametrize("wanted, offer", [(67., 65.), (55., 55.), (54.9, 0.), (50., 0.), (30., 0.), (0., 0.)])
def test_the_offer_is_a_round_speed_well_above_the_set_speed(wanted, offer):
  request = ModelSpeedRequest(DT)
  run(request, 1.1, wanted)
  assert request.offer_kph == offer


def test_the_model_has_to_want_it_for_a_second():
  request = ModelSpeedRequest(DT)
  for _ in range(5):
    assert not run(request, 0.9, 67.) and not run(request, 0.01, 50.)
  assert run(request, 1.1, 67.)


def test_an_unanswered_offer_goes_away_and_stays_away():
  request = offered()
  run(request, 4.8, 67.)
  assert request.offer_kph == 65.
  assert not run(request, 0.3, 67.) and request.offer_kph == 0. and request.take() == 0.
  assert not run(request, 30.8, 67.)
  assert len(run(request, 0.5, 67.)) == 1


def test_a_taken_offer_may_be_followed_by_the_next_one():
  request = offered()
  run(request, 0.5, 67.)
  assert request.take() == 65. and request.offer_kph == 0. and request.take() == 0.
  assert not run(request, 5.9, 80., 65.)
  assert run(request, 0.2, 80., 65.) and request.offer_kph == 80.


@pytest.mark.parametrize("wanted, set_kph", [(61.9, 50.), (0., 50.), (67., 49.), (67., 51.)])
def test_the_offer_ends_when_its_reason_does(wanted, set_kph):
  request = offered()
  run(request, 0.5, 62.1)
  assert request.offer_kph == 65.  # a small dip changes nothing, and the number stands still
  request.update(wanted, set_kph, False)
  assert request.offer_kph == 0. and request.take() == 0.


def test_only_a_press_that_began_after_the_offer_answers_it():
  request = offered()
  run(request, 0.1, 67., held=True)
  assert request.take() == 0.  # pressed in the very moment the offer appeared
  request = offered()
  run(request, 4.9, 67.)
  run(request, 0.4, 67., held=True)  # the press began in time, the release comes late
  assert request.take() == 65.


def test_no_offer_begins_while_a_button_is_held():
  request = ModelSpeedRequest(DT)
  assert not run(request, 3., 67., held=True)


# ---- the full cruise update ---------------------------------------------------------------------------------------

Button = car.CarState.ButtonEvent


class Car:
  """60 km/h on a 100 km/h road, set speed 60, cruise on, driving mode 3, and a model that wants 80."""

  def __init__(self, drive, mode=3, ratio=100.):
    self.drive, self.helper, self.state = drive, drive.helper, drive.state
    self.now = 1.
    self.settings = {'MyDrivingMode': mode, 'ApplyModelSpeed': ratio}
    params = self.helper.params
    get_int, get_float = params.get_int, params.get_float
    params.get_int = lambda key: int(self.settings.get(key, get_int(key)))
    params.get_float = lambda key: float(self.settings.get(key, get_float(key)))
    self.state.vEgo = self.state.vEgoCluster = 60. / 3.6
    self.state.speedLimit = 100.
    self.man = SimpleNamespace(nRoadLimitSpeed=100, desiredSpeed=250, desiredSource='', xSpdType=0, xSpdLimit=0,
                               xSpdDist=0, vTurnSpeed=250, carrotCmdIndex=0, carrotCmd='', carrotArg='', activeCarrot=0,
                               externalRouteActive=False)
    self.give('carrotMan', self.man)
    self.model(80.)
    self.helper.current_driving_mode = mode
    self.helper.update_params(True)
    self.helper.enabled_last = True
    self.chimes = []
    self.helper._auto_mode_chime = lambda: self.chimes.append(self.now)
    self.set(60.)

  def model(self, kph):
    self.give('drivingModelData', SimpleNamespace(action=SimpleNamespace(desiredVelocity=kph / 3.6)))

  def give(self, name, message):
    sm = self.drive.sm
    sm.data[name], sm.alive[name], sm.valid[name] = message, True, True

  def set(self, kph):
    self.helper.v_cruise_kph = self.helper.v_cruise_cluster_kph = kph

  def run(self, seconds):
    for _ in range(round(seconds / DT)):
      self.now += DT
      self.drive.step(self.now, full_update=True)
    return float(self.helper.v_cruise_kph)

  def press(self, button='accelCruise', seconds=.1):
    self.state.buttonEvents = [Button(type=button, pressed=True)]
    self.run(DT)
    self.state.buttonEvents = []
    self.run(seconds)
    self.state.buttonEvents = [Button(type=button, pressed=False)]
    speed = self.run(DT)
    self.state.buttonEvents = []
    return speed

  @property
  def offer(self):
    return self.helper.model_speed_request.offer_kph


@pytest.mark.parametrize("button_mode", [0, 1, 2, 3])
def test_the_set_speed_rises_only_with_res_plus(integrated_drive, button_mode):
  ev6 = Car(integrated_drive)
  ev6.settings['CruiseButtonMode'] = button_mode
  assert ev6.run(1.5) == 60. and ev6.offer == 80. and len(ev6.chimes) == 1
  assert ev6.press() == 80. and ev6.offer == 0.
  assert ev6.run(10.) == 80. and len(ev6.chimes) == 1


def test_the_plus_of_a_bluetooth_remote_is_an_answer_too(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.run(2.)
  presses = ['accelCruise']
  ev6.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: presses.pop() if presses else None, is_repeat=False)
  assert ev6.run(.02) == 80. and ev6.offer == 0.


def test_the_app_does_not_answer(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.run(2.)
  (ev6.man.carrotCmdIndex, ev6.man.carrotCmd, ev6.man.carrotArg) = (1, 'SPEED', 'UP')
  assert ev6.run(.02) == 60. and ev6.offer == 80.


def test_an_ignored_offer_leaves_the_set_speed(integrated_drive):
  ev6 = Car(integrated_drive)
  assert ev6.run(7.) == 60. and ev6.offer == 0.
  assert ev6.press() == 61.  # RES + is the plain step again
  assert ev6.run(20.) == 61. and len(ev6.chimes) == 1


def test_the_minus_button_refuses(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.run(1.5)
  assert ev6.press('decelCruise') == 59. and ev6.offer == 0.
  assert ev6.run(40.) == 59. and len(ev6.chimes) == 1  # paused until the driver speeds up again, as before


def test_a_long_press_keeps_its_meaning(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.run(1.5)
  assert ev6.press(seconds=.7) == 90. and ev6.offer == 0.


@pytest.mark.parametrize("mode", [3, 5])
@pytest.mark.parametrize("ratio", [0., -100.])
def test_zero_is_off_and_nothing_lowers_the_set_speed(integrated_drive, mode, ratio):
  ev6 = Car(integrated_drive, mode, ratio)
  ev6.run(3.)
  ev6.model(30.)
  assert ev6.run(3.) == 60. and ev6.offer == 0. and not ev6.chimes


def test_the_offer_stays_below_the_live_limit_and_the_target_speed(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.model(150.)
  ev6.run(1.5)
  assert ev6.offer == 110.  # 110 % of the limit
  ev6.man.desiredSpeed = 72  # a camera or a curve needs less than offered: the offer goes
  ev6.run(.05)
  assert ev6.offer == 0.
  ev6.run(33.)
  assert ev6.offer == 70.


def test_no_offer_without_a_live_limit(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.state.speedLimit = 0.
  ev6.run(5.)
  assert ev6.offer == 0. and not ev6.chimes


def brake(ev6):
  ev6.state.brakePressed = True


def gas(ev6):
  ev6.state.gasPressed = True


def off(ev6):
  ev6.drive.control.enabled = False


def carrot_cruise(ev6):
  ev6.helper.carrot_cruise_active = True


def slowdown(ev6):
  ev6.man.desiredSpeed = 40


def no_model(ev6):
  ev6.drive.sm.alive['drivingModelData'] = False


@pytest.mark.parametrize("change", [brake, gas, off, carrot_cruise, slowdown, no_model])
def test_the_offer_ends_when_res_plus_means_something_else(integrated_drive, change):
  ev6 = Car(integrated_drive)
  ev6.run(1.5)
  assert ev6.offer == 80.
  change(ev6)
  ev6.run(.05)
  assert ev6.offer == 0. and len(ev6.chimes) == 1


def test_a_speed_remembered_from_braking_is_restored_first(integrated_drive):
  ev6 = Car(integrated_drive)
  ev6.helper._v_cruise_kph_at_brake = 70.
  ev6.run(3.)
  assert ev6.offer == 0.
  assert ev6.press() == 70.
  ev6.run(2.)
  assert ev6.offer == 80.


# ---- Auto Mode -----------------------------------------------------------------------------------------------------

def auto_car(drive, limit=80.):
  """Auto Mode on a motorway with a posted limit; the set speed is the limit, and the other road limit is an old one."""
  ev6 = Car(drive, mode=5)
  ev6.helper.route_congestion_cap.release_restriction("test")
  ev6.state.navDataValid, ev6.state.navLinkClass, ev6.state.navSpeedLimit = True, 1, limit
  ev6.state.speedLimit = 30.
  ev6.man.nRoadLimitSpeed = 30
  ev6.model(0.)
  ev6.helper.auto_speed_offset = 0.
  ev6.set(limit)
  ev6.run(3.)
  assert ev6.helper.v_cruise_kph == limit and ev6.offer == 0.
  ev6.chimes.clear()
  ev6.model(150.)
  return ev6


def test_auto_mode_asks_within_its_own_limit_and_keeps_the_approved_speed(integrated_drive):
  ev6 = auto_car(integrated_drive)
  assert ev6.run(1.5) == 80. and ev6.offer == 85. and len(ev6.chimes) == 1  # 110 % of 80, in steps of 5
  assert ev6.press() == 85.
  assert ev6.run(10.) == 85. and ev6.offer == 0.
  assert ev6.helper.auto_speed_offset == 0.  # approved for this road only: not the driver's usual +5
  ev6.model(0.)
  ev6.state.navSpeedLimit = 60.
  ev6.run(.5)
  followed = float(ev6.helper.v_cruise_kph)
  ev6.state.navSpeedLimit = 80.
  ev6.run(.5)
  assert 60. <= followed < 85. and ev6.helper.v_cruise_kph == 80.  # a new limit: Auto Mode as before


def test_auto_mode_keeps_its_speed_without_an_answer(integrated_drive):
  ev6 = auto_car(integrated_drive)
  assert ev6.run(20.) == 80. and ev6.offer == 0. and len(ev6.chimes) == 1


def test_a_plain_press_in_auto_mode_still_teaches_the_offset(integrated_drive):
  ev6 = auto_car(integrated_drive)
  ev6.model(0.)
  ev6.run(3.)
  assert ev6.press() == 81. and ev6.helper.auto_speed_offset == 1.


def test_an_approved_speed_stays_when_the_limit_appears_later(integrated_drive):
  ev6 = auto_car(integrated_drive)
  ev6.state.navSpeedLimit = 0.  # the posted limit is unknown for a while: the live road limit counts
  ev6.state.speedLimit = ev6.man.nRoadLimitSpeed = 100
  assert ev6.run(1.5) == 80. and ev6.offer == 110.
  assert ev6.press() == 110.
  ev6.state.navSpeedLimit = 90.
  assert ev6.run(1.) == 110.  # as after the driver's own RES +


def camera(ev6):
  ev6.state.mapSource = 2


def section(ev6):
  ev6.state.navSectionValid = ev6.state.navSectionActive = True


def slow_road(ev6):
  ev6.helper.route_congestion_cap = SimpleNamespace(
    automatic_cap_kph=90., release_restriction=lambda reason: None, update=lambda target, *args, **kwargs: (target, ""),
    limit_automatic_increase=lambda requested, previous, **kwargs: requested)


@pytest.mark.parametrize("change", [camera, section, slow_road])
def test_no_offer_against_what_auto_mode_holds_down(integrated_drive, change):
  ev6 = auto_car(integrated_drive)
  change(ev6)
  ev6.run(5.)
  assert ev6.offer == 0. and not ev6.chimes


@pytest.mark.parametrize("change", [camera, section])
def test_no_offer_before_a_camera_in_the_other_modes(integrated_drive, change):
  ev6 = Car(integrated_drive)
  change(ev6)
  ev6.run(5.)
  assert ev6.offer == 0. and not ev6.chimes
