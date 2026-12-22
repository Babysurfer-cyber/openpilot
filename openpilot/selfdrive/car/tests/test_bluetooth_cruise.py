"""Bluetooth remote cruise buttons through the full VCruiseCarrot update: they act like the wheel buttons."""
import time
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car import cruise
from openpilot.selfdrive.car.car_specific import CarSpecificEvents
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL, CommandReader, CommandWriter

ButtonType = car.CarState.ButtonEvent.Type
EventName = log.OnroadEvent.EventName


class MemoryParams:
  values: dict = {}

  def __init__(self, *_args, **_kwargs):
    pass

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0.))

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, **_kwargs):
    return self.values.get(key)

  def put_int_nonblocking(self, key, value):
    self.values[key] = value

  put_bool_nonblocking = put_bool = put_nonblocking = put_int_nonblocking


class Commands:
  def __init__(self):
    self.action, self.is_repeat, self.repeat = None, False, False

  def send(self, action, repeat=False):
    self.action, self.repeat = action, repeat

  def read(self, allowed=True):
    action, self.action, self.is_repeat = self.action, None, self.repeat
    return action if allowed else None


class SubMaster:
  def __init__(self, control):
    panda = log.PandaState.new_message()
    self.data = {'carControl': control, 'carrotMan': SimpleNamespace(
                   nRoadLimitSpeed=0, desiredSpeed=250, desiredSource='', xSpdType=0, xSpdLimit=0, xSpdDist=0,
                   vTurnSpeed=250, carrotCmdIndex=0, carrotCmd='', carrotArg=''),
                 'onroadEvents': [], 'pandaStates': [panda]}
    names = ('longitudinalPlan', 'radarState', 'drivingModelData', 'selfdriveState', 'modelV2')
    self.alive = dict.fromkeys((*self.data, *names), False)
    self.valid = dict(self.alive)
    self.recv_time = dict.fromkeys(self.alive, -1e9)
    self.updated = dict(self.alive)

  def __getitem__(self, name):
    return self.data[name]

  def all_checks(self, _services=None):
    return False


class Drive:
  def __init__(self, monkeypatch, engaged=True, speed=60, set_speed=80, **params):
    MemoryParams.values = {'AutoEngage': 1, 'CruiseSpeedUnit': 10, 'CruiseSpeedUnitBasic': 1, 'CruiseButtonMode': 2,
                           'CruiseButtonLongDelay': 50, 'LongitudinalPersonalityMax': 4, 'CruiseGapLevels': 4,
                           'MyDrivingMode': 3, **params}
    monkeypatch.setattr(cruise, 'Params', MemoryParams)
    self.helper = cruise.VCruiseCarrot(car.CarParams(brand='hyundai', openpilotLongitudinalControl=True))
    self.remote = self.helper.bluetooth_commands = Commands()
    self.control = car.CarControl(enabled=engaged, latActive=True)
    self.state = car.CarState(canValid=True, vEgo=speed / 3.6, vEgoCluster=speed / 3.6, gearShifter='drive',
                              cruiseState={'available': True})
    self.sm = SubMaster(self.control)
    self.step(2)
    self.helper.v_cruise_kph = self.helper.v_cruise_cluster_kph = float(set_speed)
    self.helper._lat_enabled = True
    self.helper.is_first_activation = False
    self.step()

  def step(self, n=1):
    for _ in range(n):
      self.helper.update_v_cruise(self.state, self.sm, True)
    return self.helper._activate_cruise

  def press(self, action, repeat=False):
    self.remote.send(action, repeat)
    return self.step()

  def wheel(self, button):
    self.state.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=True)]
    self.step()
    self.state.buttonEvents = []
    self.step(5)
    self.state.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=False)]
    self.step()
    self.state.buttonEvents = []


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
@pytest.mark.parametrize("button", ["accelCruise", "decelCruise"])
@pytest.mark.parametrize("speed,set_speed", [(80, 80), (60, 80), (95, 80)])
def test_speed_buttons_match_the_wheel_buttons(button, mode, speed, set_speed, monkeypatch):
  results = []
  for source in ("wheel", "remote"):
    drive = Drive(monkeypatch, speed=speed, set_speed=set_speed, CruiseButtonMode=mode)
    drive.wheel(getattr(ButtonType, button)) if source == "wheel" else drive.press(button)
    results.append((float(drive.helper.v_cruise_kph), drive.helper.carrot_cruise_active, drive.helper._lat_enabled,
                    drive.helper._pause_auto_speed_up))
  assert results[0] == results[1]


@pytest.mark.parametrize("button,expected", [("accelCruiseLong", 110.), ("decelCruiseLong", 50.)])
def test_long_speed_steps_once_a_second_while_held(button, expected, monkeypatch):
  drive = Drive(monkeypatch, speed=80, set_speed=80)
  drive.press(button)
  assert drive.helper.v_cruise_kph == expected
  drive.step(49)
  drive.press(button, repeat=True)  # the remote repeats twice a second
  assert drive.helper.v_cruise_kph == expected
  drive.step(49)
  drive.press(button, repeat=True)
  assert drive.helper.v_cruise_kph == expected + (30. if button == "accelCruiseLong" else -30.)
  assert drive.helper.button_cnt == 0 and not drive.helper.long_pressed


@pytest.mark.parametrize("button", ["accelCruise", "decelCruise", "accelCruiseLong", "decelCruiseLong"])
@pytest.mark.parametrize("auto_cruise", [0, 1])
def test_speed_buttons_engage_like_the_wheel_buttons(button, auto_cruise, monkeypatch):
  drive = Drive(monkeypatch, engaged=False, AutoCruiseControl=auto_cruise)
  drive.helper._cruise_cancel_state = True
  drive.helper._lat_enabled = False
  assert drive.press(button) == 1
  assert drive.helper._lat_enabled and not drive.helper._cruise_cancel_state


@pytest.mark.parametrize("blocked", ["brake", "gas", "repeat", "avh", "parking_brake", "steering", "park", "can",
                                     "cruise_off"])
def test_a_remote_never_engages_past_the_interlocks(blocked, monkeypatch):
  drive = Drive(monkeypatch, engaged=False)
  state = drive.state
  if blocked == "brake":
    state.brakePressed = True
  elif blocked == "gas":
    state.gasPressed = True
  elif blocked == "avh":
    state.brakeHoldActive = True
  elif blocked == "parking_brake":
    state.parkingBrake = True
  elif blocked == "steering":
    state.steeringAngleDeg = 90.
  elif blocked == "park":
    state.gearShifter = 'park'
  elif blocked == "can":
    state.canValid = False
  elif blocked == "cruise_off":
    state.cruiseState.available = False
  assert drive.press("accelCruise", repeat=blocked == "repeat") != 1


@pytest.mark.parametrize("button", ["accelCruise", "decelCruise"])
@pytest.mark.parametrize("at_brake", [0, 90])
@pytest.mark.parametrize("speed", [30, 60, 100])
def test_engaging_sets_the_same_speed_as_the_wheel_button(speed, at_brake, button, monkeypatch):
  """RES returns to the speed set before the brake, SET takes the current speed: whatever the wheel button does."""
  results = []
  for source in ("wheel", "remote"):
    drive = Drive(monkeypatch, engaged=False, speed=speed, set_speed=70)
    drive.helper._v_cruise_kph_at_brake = at_brake
    drive.wheel(getattr(ButtonType, button)) if source == "wheel" else drive.press(button)
    drive.control.enabled = True  # selfdrived engages: buttonEnable of the wheel button, activateCruise of the remote
    drive.step(3)
    results.append((float(drive.helper.v_cruise_kph), float(drive.helper.v_cruise_cluster_kph)))
  assert results[0] == results[1]


@pytest.mark.parametrize("button", ["cancel", "cancelLong"])
def test_cancel_disengages_and_stays_off(button, monkeypatch):
  drive = Drive(monkeypatch, AutoCruiseControl=1)
  assert drive.press(button) == BLUETOOTH_CANCEL
  assert drive.helper._cruise_cancel_state and not drive.helper.carrot_cruise_active
  assert drive.helper._lat_enabled == (button == "cancel")
  drive.control.enabled = False
  drive.state.gasPressed = True
  drive.step(20)
  drive.state.gasPressed = False
  assert all(drive.step() <= 0 for _ in range(50)), "automatic engagement after a remote cancel"


@pytest.mark.parametrize("pcm_cruise", [False, True])
def test_cancel_reaches_selfdrived_as_the_cancel_button(pcm_cruise, monkeypatch):
  events = CarSpecificEvents.__new__(CarSpecificEvents)
  events.CP = car.CarParams(brand='hyundai', pcmCruise=pcm_cruise, openpilotLongitudinalControl=not pcm_cruise)
  events.mute_door = events.mute_seatbelt = events.no_steer_warning = False
  events.park_cancel_frames, events.do_shutdown = -1, False
  events.steering_unpressed = events.silent_steer_warning = 0
  events.params = MemoryParams()

  def names(now, before):
    states = [car.CarState(canValid=True, gearShifter='drive', activateCruise=value,
                           cruiseState={'available': True, 'enabled': pcm_cruise}) for value in (now, before)]
    return events.create_common_events(*states, pcm_enable=pcm_cruise).names
  assert EventName.buttonCancel in names(BLUETOOTH_CANCEL, 0)
  assert EventName.buttonCancel not in names(BLUETOOTH_CANCEL, BLUETOOTH_CANCEL)
  assert EventName.buttonCancel not in names(0, 0)


def test_gap_and_lfa_buttons_match_the_wheel_buttons(monkeypatch):
  for button, key in (("gapAdjustCruise", "LongitudinalPersonality"), ("lfaButton", None)):
    results = []
    for source in ("wheel", "remote"):
      drive = Drive(monkeypatch, LfaButtonMode=2, LongitudinalPersonality=1)
      drive.wheel(getattr(ButtonType, button)) if source == "wheel" else drive.press(button)
      results.append((drive.helper.carrot_cruise_active, MemoryParams.values.get(key), float(drive.helper.v_cruise_kph)))
    assert results[0] == results[1]
  drive = Drive(monkeypatch, MyDrivingMode=3)
  drive.press("gapAdjustCruiseLong")
  assert MemoryParams.values["MyDrivingMode"] == 5
  toggled = drive.helper._atc_toggle_enabled
  drive.press("lfaButtonLong")
  assert drive.helper._atc_toggle_enabled is not toggled


def test_carrot_cruise_button_toggles_and_restores_the_set_speed(monkeypatch):
  drive = Drive(monkeypatch, speed=60, set_speed=90)
  drive.press("carrotCruise")
  assert drive.helper.carrot_cruise_active and drive.helper.v_cruise_kph <= 60
  drive.press("carrotCruise")
  assert not drive.helper.carrot_cruise_active
  assert drive.helper.v_cruise_kph == 90


def test_paddle_button_decelerates_like_paddle_mode_2(monkeypatch):
  results = []
  for source in ("wheel", "remote"):
    drive = Drive(monkeypatch, AutoCruiseControl=1, PaddleMode=2)
    if source == "wheel":
      drive.state.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.paddleLeft, pressed=True)]
      drive.step()
      drive.state.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.paddleLeft, pressed=False)]
      activate = drive.step()
      drive.state.buttonEvents = []
    else:
      activate = drive.press("paddleDecel")
    results.append((activate, drive.helper._paddle_decel_active, drive.helper._cruise_ready))
  assert results[0] == results[1] == (-2, True, True)


def test_the_wheel_buttons_have_priority(monkeypatch):
  drive = Drive(monkeypatch, speed=80, set_speed=80)
  drive.state.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)]
  drive.press("cancel")
  drive.state.buttonEvents = []
  drive.press("cancel")  # still held
  assert not drive.helper._cruise_cancel_state and drive.helper._activate_cruise == 0


def test_a_remote_speed_choice_is_the_drivers_in_auto_mode(monkeypatch):
  drive = Drive(monkeypatch, speed=80, set_speed=80, MyDrivingMode=5)
  drive.helper.current_driving_mode = 5
  drive.press("accelCruise")
  assert drive.helper._auto_mode_manual_speed_change
  drive.step()
  assert not drive.helper._auto_mode_manual_speed_change


def test_command_journal_reaches_the_cruise_speed(tmp_path, monkeypatch):
  drive = Drive(monkeypatch, speed=80, set_speed=80, CruiseButtonMode=0)
  drive.helper.bluetooth_commands = CommandReader('cruise', tmp_path)
  writer = CommandWriter(tmp_path)
  time.sleep(.03)
  writer.send('AA:BB:CC:DD:EE:FF', 'accelCruise', time.monotonic())
  drive.step()
  assert drive.helper.v_cruise_kph == 81
  time.sleep(.03)
  drive.step()
  assert drive.helper.v_cruise_kph == 81
