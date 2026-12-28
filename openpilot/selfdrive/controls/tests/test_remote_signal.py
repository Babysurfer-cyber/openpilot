"""Bluetooth remote turn-signal and lane buttons through the real DesireHelper (desire_lib/remote_signal.py)."""
import time

import pytest

from openpilot.cereal import car, custom, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader, CommandWriter
from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.lib.desire_lib import remote_signal

LCS = log.LaneChangeState
LEFT, RIGHT = 1, 2
SIDE = {'left': LEFT, 'right': RIGHT}
OTHER = {'left': 'right', 'right': 'left'}
LANES = (-5.4, -1.8, 1.8, 5.4)
EDGES = (-12., 12.)
LAMP_LATENCY_S = 0.5   # parking ECU handshake before the first flash
FLASH_ON_S = 0.35


def frames(seconds):
  return int(round(seconds / DT_MDL))


class MemoryParams:
  values: dict = {}

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0.))

  def get_bool(self, key):
    return bool(self.values.get(key, False))


class Commands:
  """A command journal read at most once, like CommandReader."""
  def __init__(self):
    self.action = None

  def read(self, allowed=True):
    action, self.action = self.action, None
    return action if allowed else None


class Car:
  """The lamps follow remoteBlinker, else atcBlinker, like _update_blinker_kick: one side at a time, a new side only
  after both lamps are dark. carState's blinkers stay on 0.5 s after the last flash."""
  def __init__(self, works=True):
    self.works = works
    self.side = 0
    self.t = 0.
    self.dark = 1.

  def step(self, state, helper):
    request = (helper.remote_blinker or helper.atc_blinker) if self.works else 0
    if request != self.side:
      if self.side == 0 and self.dark < 0.5:
        request = 0
      self.side, self.t = request if self.side == 0 else 0, 0.
    self.t += DT_MDL
    phase = self.t - LAMP_LATENCY_S
    lit = self.side if self.side and phase >= -1e-9 and (phase + 1e-9) % (2 * FLASH_ON_S) < FLASH_ON_S else 0
    self.dark = 0. if lit else self.dark + DT_MDL
    state.leftBlinkerLampRaw, state.rightBlinkerLampRaw = lit == LEFT, lit == RIGHT
    if lit:
      state.leftBlinker, state.rightBlinker = lit == LEFT, lit == RIGHT
    elif self.dark >= 0.5:
      state.leftBlinker = state.rightBlinker = False


class Rig:
  def __init__(self, monkeypatch, lamps=True, **params):
    MemoryParams.values = {"LaneLineCheck": 1, **params}
    monkeypatch.setattr(desire_helper, 'Params', MemoryParams)
    self.helper = desire_helper.DesireHelper()
    self.lane = self.helper.remote_signal.lane_commands = Commands()
    self.blinker = self.helper.remote_signal.blinker_commands = Commands()
    self.car = Car(lamps)
    self.state = car.CarState.new_message(canValid=True, vEgo=25., vEgoCluster=25., gearShifter='drive',
                                          blinkerLampMonitorAvailable=True, blinkerLampFeedbackValid=True,
                                          rightRearRadarValid=True)
    self.model = log.ModelDataV2.new_message()
    self.model.init('laneLines', 4)
    self.model.init('roadEdges', 2)
    self.model.laneLineProbs = [.95] * 4
    self.model.orientationRate.z = [0.] * 33
    self.model.meta.desireState = [0.] * 8
    self.shift(0.)
    self.carrot = custom.CarrotMan.new_message()
    self.radar = log.RadarState.new_message()
    self.probability = .5
    self.active = self.engaged = True
    self.clock_ns = 1_000_000_000
    self.log = []
    self.step(100)
    self.log.clear()

  def shift(self, value):
    for line, y in zip(self.model.laneLines, LANES, strict=True):
      line.y = [y + value] * 33
    for edge, y in zip(self.model.roadEdges, EDGES, strict=True):
      edge.y = [y + value] * 33

  def step(self, n=1):
    for _ in range(n):
      self.clock_ns += 50_000_000
      self.model.timestampEof = self.clock_ns
      self.helper.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                         engaged=self.engaged)
      self.log.append(self.helper.desireLog)
      self.car.step(self.state, self.helper)
    return self.helper.lane_change_state

  def run_until(self, condition, seconds):
    for n in range(frames(seconds)):
      if condition():
        return n
      self.step()
    assert condition(), f"not reached in {seconds} s"

  def tap_lane(self, side):
    self.lane.action = 'lane' + side.capitalize()
    return self.step()

  def tap_blinker(self, side):
    self.blinker.action = 'blinker' + side.capitalize()
    return self.step()

  def torque(self, side):
    self.state.steeringPressed = side is not None
    self.state.steeringTorque = {None: 0., 'left': 1., 'right': -1.}[side]

  def finish_change(self):
    self.probability = 0.
    self.run_until(lambda: self.helper.lane_change_state == LCS.off, 3.)


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def test_lane_button_lights_the_signal_before_the_lane_change(side, monkeypatch):
  rig = Rig(monkeypatch)
  assert rig.tap_lane(side) == LCS.off
  assert rig.helper.remote_blinker == SIDE[side]
  assert rig.helper.atc_blinker == 0  # never announced or handled as ATC
  while not getattr(rig.state, side + 'Blinker'):
    assert rig.helper.lane_change_state == LCS.off, "started without a visible turn signal"
    rig.step()
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, .5)
  assert rig.helper.lane_change_direction == getattr(log.LaneChangeDirection, side)
  assert rig.helper.lane_change_driver_request and not rig.helper.lane_change_atc_request
  # The signal stays on for the whole change and ends with it.
  rig.step(frames(3.))
  assert rig.helper.remote_blinker == SIDE[side]
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.finish_change()
  rig.step(frames(.1))
  assert rig.helper.remote_blinker == 0
  # One tap, one lane.
  rig.probability = .5
  assert all(rig.step() == LCS.off for _ in range(frames(5.)))


def test_no_lane_change_without_a_lit_signal(side, monkeypatch):
  rig = Rig(monkeypatch, lamps=False)
  rig.tap_lane(side)
  assert all(rig.step() == LCS.off for _ in range(frames(6.)))
  assert rig.helper.remote_blinker == 0
  assert any("did not light" in line for line in rig.log)


@pytest.mark.parametrize("change", ["cruise_off", "steering_off", "slow", "can", "gear"])
def test_lane_button_needs_the_same_state_as_a_lane_change(change, side, monkeypatch):
  rig = Rig(monkeypatch)
  if change == "cruise_off":
    rig.engaged = False
  elif change == "steering_off":
    rig.active = False
  elif change == "slow":
    rig.state.vEgo = 5 * CV.KPH_TO_MS
  elif change == "can":
    rig.state.canValid = False
  else:
    rig.state.gearShifter = 'reverse'
  rig.tap_lane(side)
  assert rig.helper.remote_blinker == 0
  rig.active, rig.engaged, rig.state.vEgo, rig.state.canValid, rig.state.gearShifter = True, True, 25., True, 'drive'
  assert all(rig.step() == LCS.off for _ in range(frames(2.)))  # a refused press is not kept


def test_torque_setting_applies(side, monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 1.)
  assert all(rig.step() == LCS.preLaneChange for _ in range(frames(1.)))
  rig.torque(side)
  assert rig.step() == LCS.laneChangeStarting


def test_a_waiting_request_ends_with_the_one_touch_flash_limit(side, monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 1.)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.off, 5.)
  rig.step(frames(.1))
  assert rig.helper.remote_blinker == 0
  rig.torque(side)
  assert all(rig.step() == LCS.off for _ in range(frames(2.)))


def test_blind_spot_blocks_the_start_and_cancels_before_crossing(side, monkeypatch):
  rig = Rig(monkeypatch)
  setattr(rig.state, side + 'Blindspot', True)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 1.)
  rig.step(frames(1.))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_blocked == 1

  rig = Rig(monkeypatch)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 1.)
  setattr(rig.state, side + 'Blindspot', True)
  assert rig.step() == LCS.off
  rig.step(frames(.1))
  assert rig.helper.remote_blinker == 0


def test_opposite_torque_cancels_and_releases_the_signal(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 1.)
  rig.torque(OTHER[side])
  assert rig.step() == LCS.off
  assert rig.helper.remote_blinker == 0
  rig.torque(None)
  assert all(rig.step() == LCS.off for _ in range(frames(3.)))
  # The spent request is not picked up by a lamp that lights later for something else.
  rig.helper.remote_signal.blinker_commands.action = 'blinker' + side.capitalize()
  assert all(rig.step() == LCS.off for _ in range(frames(4.)))


def test_a_second_tap_continues_to_the_next_lane(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 1.)
  rig.tap_lane(side)
  sign = 1. if side == 'left' else -1.
  y = 0.
  states = []
  for _ in range(frames(5.)):  # cross the line, then the model reports the first change as done
    y += 0.05
    rig.shift(sign * (y if y < 1.8 else y - 3.6))
    states.append(rig.step())
    if y > 1.8 and states[-1] == LCS.laneChangeStarting and LCS.preLaneChange in states:
      break
  assert LCS.preLaneChange in states and states[-1] == LCS.laneChangeStarting
  assert LCS.laneChangeFinishing not in states
  assert rig.helper.remote_blinker == SIDE[side]
  rig.shift(0.)
  rig.finish_change()
  rig.step(frames(.1))
  assert rig.helper.remote_blinker == 0


def test_signal_button_flashes_three_times_and_never_changes_lanes(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.tap_blinker(side)
  assert rig.helper.remote_blinker == SIDE[side]
  flashes, was_on = 0, False
  for _ in range(frames(5.)):
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none
    on = getattr(rig.state, side + 'BlinkerLampRaw')
    flashes += on and not was_on
    was_on = on
  assert flashes == remote_signal.FLASHES
  assert rig.helper.remote_blinker == 0


def test_signal_button_works_without_openpilot_steering(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.active = False
  rig.tap_blinker(side)
  rig.run_until(lambda: getattr(rig.state, side + 'Blinker'), 1.)
  assert rig.helper.remote_blinker == SIDE[side]


def test_signal_button_needs_the_cruise_but_finishes_its_flashes(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.engaged = False
  rig.tap_blinker(side)
  rig.step(frames(1.))
  assert rig.helper.remote_blinker == 0
  rig.engaged = True
  rig.step(frames(1.))
  assert rig.helper.remote_blinker == 0  # a refused press is not kept
  rig.tap_blinker(side)
  rig.run_until(lambda: getattr(rig.state, side + 'Blinker'), 1.)
  rig.engaged = False
  rig.step(5)
  assert rig.helper.remote_blinker == SIDE[side]
  rig.run_until(lambda: rig.helper.remote_blinker == 0, 4.)


@pytest.mark.parametrize("phase", ["before_the_lamp", "waiting"])
def test_a_lane_change_that_has_not_started_ends_with_the_cruise(phase, side, monkeypatch):
  """Steering may stay on without the cruise; a brake press still ends the waiting request and its signal."""
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.tap_lane(side)
  if phase == "waiting":
    rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 1.)
  rig.engaged = False
  rig.step(2)
  assert rig.helper.remote_blinker == 0
  rig.engaged = True
  rig.torque(side)
  assert all(rig.step() != LCS.laneChangeStarting for _ in range(frames(3.)))


def test_a_running_lane_change_keeps_its_signal_without_the_cruise(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.tap_lane(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 1.)
  rig.engaged = False
  rig.step(frames(2.))
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.remote_blinker == SIDE[side]
  rig.finish_change()
  rig.step(frames(.1))
  assert rig.helper.remote_blinker == 0


@pytest.mark.parametrize("button", ["lane", "blinker"])
def test_the_lever_and_hazard_end_a_remote_request(button, side, monkeypatch):
  for stop in ("lever", "stalk", "hazard"):
    rig = Rig(monkeypatch)
    rig.tap_lane(side) if button == "lane" else rig.tap_blinker(side)
    rig.step(3)
    assert rig.helper.remote_blinker == SIDE[side]
    if stop == "lever":
      rig.state.blinkerLever = 1
    elif stop == "stalk":
      rig.state.leftBlinkerStalkCount += 1
    else:
      rig.state.leftBlinker = rig.state.rightBlinker = True
    rig.step()
    assert rig.helper.remote_blinker == 0, stop


def test_the_other_side_replaces_the_request(side, monkeypatch):
  rig = Rig(monkeypatch)
  rig.tap_blinker(side)
  rig.run_until(lambda: getattr(rig.state, side + 'Blinker'), 1.)
  rig.tap_lane(OTHER[side])
  assert rig.helper.remote_blinker == SIDE[OTHER[side]]
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 2.5)
  assert rig.helper.lane_change_direction == getattr(log.LaneChangeDirection, OTHER[side])


@pytest.mark.parametrize("button", ["lane", "blinker"])
def test_the_remote_overrules_atc_at_once(button, side, monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.carrot.atcType = 'fork ' + OTHER[side]
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 2.)
  rig.step(frames(1.5))
  assert rig.helper.atc_blinker == SIDE[OTHER[side]]
  rig.tap_lane(side) if button == "lane" else rig.tap_blinker(side)
  assert rig.helper.atc_blinker == 0
  assert rig.helper.remote_blinker == SIDE[side]
  # ATC may not start its change in the meantime, not even with torque toward it.
  rig.torque(OTHER[side])
  for _ in range(frames(4.)):
    rig.step()
    assert not (rig.helper.lane_change_state == LCS.laneChangeStarting
                and rig.helper.lane_change_direction == getattr(log.LaneChangeDirection, OTHER[side]))
  assert rig.helper.atc_blinker == 0


def test_same_side_as_atc_becomes_the_driver_request(side, monkeypatch):
  rig = Rig(monkeypatch, LaneChangeNeedTorque=1)
  rig.carrot.atcType = 'fork ' + side
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.preLaneChange, 2.)
  rig.step(frames(1.))
  rig.tap_lane(side)
  rig.step(2)
  rig.torque(side)
  rig.run_until(lambda: rig.helper.lane_change_state == LCS.laneChangeStarting, 1.)
  assert rig.helper.lane_change_driver_request


def test_command_journal_reaches_the_lane_change(tmp_path, monkeypatch):
  monkeypatch.setattr(remote_signal, 'CommandReader', lambda channel: CommandReader(channel, tmp_path))
  monkeypatch.setattr(desire_helper, 'Params', MemoryParams)
  MemoryParams.values = {}
  signal = remote_signal.RemoteSignal()
  writer = CommandWriter(tmp_path)
  state = car.CarState.new_message(canValid=True, gearShifter='drive')
  for action, lane, side in (('laneRight', True, RIGHT), ('blinkerLeft', False, LEFT)):
    time.sleep(.03)
    writer.send('AA:BB:CC:DD:EE:FF', action, time.monotonic())
    signal.update(state, engaged=True, lateral_active=True, lane_change_allowed=True, lever_used=False)
    assert (signal.side, signal.lane, signal.tapped) == (side, lane, True)
    time.sleep(.03)
    signal.update(state, engaged=True, lateral_active=True, lane_change_allowed=True, lever_used=False)
    assert not signal.tapped  # read once
