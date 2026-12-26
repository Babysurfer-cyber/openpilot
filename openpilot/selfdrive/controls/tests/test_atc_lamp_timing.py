"""ATC lane changes start only after the turn signal: LaneChangeDelay on every path, and the physical lamp.

See desire_lib/atc_lamp.py. The simulated lamp follows modelV2.meta.atcBlinker like CanfdBlinkerKick does:
it lights LAMP_DELAY frames after the request and flashes ON/OFF.
"""
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.atc_lamp import AtcLampConfirm
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import LAMP_LOST_S
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  BLINKER_LEFT, BLINKER_RIGHT, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NONE)
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames
from openpilot.selfdrive.selfdrived.lane_change_alert import pre_lane_change_event

EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
LAMP_DELAY = 3          # frames from the request to the first lit lamp
FLASH_ON, FLASH_OFF = 7, 7  # ~0.35 s on, ~0.35 s off


def delay(seconds):
  """The LaneChangeDelay parameter is in 0.1 s."""
  return int(round(seconds * 10))


class Rig(base.Rig):
  def __init__(self, side, monkeypatch, monitor=True, **params):
    params.setdefault('LaneChangeBsd', 1)
    params.setdefault('LaneChangeNeedTorque', 0)
    self.lamp_mode = 'follow'
    self.request_frames = 0
    super().__init__(side, monkeypatch, lamp_monitor=monitor, **params)

  @property
  def own(self):
    return BLINKER_LEFT if self.side == 'left' else BLINKER_RIGHT

  def _lamp(self):
    if self.lamp_mode == 'manual':
      return
    requested = self.helper.atc_blinker == self.own
    self.request_frames = self.request_frames + 1 if requested else 0
    lit = False
    if requested and self.lamp_mode in ('follow', 'feedback_lost') and self.request_frames > LAMP_DELAY:
      lit = (self.request_frames - LAMP_DELAY - 1) % (FLASH_ON + FLASH_OFF) < FLASH_ON
    other = 'right' if self.side == 'left' else 'left'
    setattr(self.state, self.side + 'BlinkerLampRaw', lit or self.lamp_mode == 'hazard')
    setattr(self.state, other + 'BlinkerLampRaw', self.lamp_mode in ('opposite', 'hazard'))
    setattr(self.state, self.side + 'Blinker', lit or self.lamp_mode == 'hazard')
    setattr(self.state, other + 'Blinker', self.lamp_mode in ('opposite', 'hazard'))
    if self.state.blinkerLampMonitorAvailable:
      self.state.blinkerLampFeedbackValid = self.lamp_mode != 'feedback_lost'

  def step(self, n=1):
    for _ in range(n):
      if self.state.blinkerLever == 0:
        self._lamp()
      super().step()
    return self.helper.lane_change_state

  def frames_to_start(self, limit_s=4., torque=0):
    for n in range(1, frames(limit_s) + 1):
      self.torque(torque)
      if self.step() == LCS.laneChangeStarting:
        self.torque(0)
        return n
    self.torque(0)
    return None

  # request paths (ATC type with the lane appearing / a dashed edge / BSD release)
  def last_lane(self):
    self.outer_lane_open = False
    self.shift(0.)
    self.step(30)

  def open_lane(self):
    self.outer_lane_open = True
    self.shift(0.)

  def atc(self):
    self.carrot.atcType = 'atc ' + self.side


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def torque_for(rig):
  return 1 if rig.side == 'left' else 0  # ATC left keeps needing the driver's torque


# ───────────────────── lamp success / failure ─────────────────────

def test_start_waits_for_the_lamp_to_be_seen_lit(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.last_lane()
  rig.atc()
  rig.open_lane()  # the trigger comes together with the request
  n = rig.frames_to_start(torque=torque_for(rig))
  assert n is not None and n > LAMP_DELAY
  assert rig.state.leftBlinkerLampRaw if side == 'left' else rig.state.rightBlinkerLampRaw


def test_lamp_already_signaling_starts_on_the_trigger_frame(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.last_lane()
  rig.atc()
  rig.step(frames(2.))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.open_lane()
  assert rig.frames_to_start(1., torque=torque_for(rig)) is not None


@pytest.mark.parametrize('mode', ('dead', 'opposite', 'hazard'))
@pytest.mark.parametrize('path', ('new_lane', 'dashed', 'bsd_release'))
def test_no_start_without_a_confirmed_lamp(monkeypatch, side, mode, path):
  rig = Rig(side, monkeypatch)
  rig.lamp_mode = mode
  if path == 'new_lane':
    rig.last_lane()
    rig.atc()
    rig.step(5)
    rig.open_lane()
  elif path == 'dashed':
    rig.solid(21)
    rig.step(30)
    rig.atc()
    rig.step(5)
    rig.state.laneLineInfoValid = True
    rig.solid(10)  # fresh white dashed; raw 0 has no confirmed color
  else:
    rig.blindspot()
    rig.atc()
    rig.step(frames(1.))
    rig.blindspot(False)
  for _ in range(frames(4.)):
    rig.torque(torque_for(rig))
    assert rig.step() not in EXECUTING


def test_feedback_loss_blocks_and_needs_a_new_confirmation(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=delay(1.0))
  rig.last_lane()
  rig.atc()
  rig.step(frames(.8))
  rig.lamp_mode = 'feedback_lost'
  rig.open_lane()
  for _ in range(frames(2.)):
    rig.torque(torque_for(rig))
    assert rig.step() not in EXECUTING
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_LAMP
  rig.lamp_mode = 'follow'
  n = rig.frames_to_start(torque=torque_for(rig))
  # The lamp is seen again and signals for the full LaneChangeDelay before the start.
  assert n is not None and n >= frames(1.0)


def test_normal_off_phase_is_not_a_failure(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=delay(1.5))  # spans more than two OFF phases
  rig.last_lane()
  rig.atc()
  rig.open_lane()
  n = rig.frames_to_start(torque=torque_for(rig))
  assert n is not None
  assert frames(1.5) <= n <= LAMP_DELAY + frames(1.5) + 2


def test_lamp_stopping_restarts_the_confirmation(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=delay(1.0))
  rig.last_lane()
  rig.atc()
  rig.step(frames(.5))
  rig.lamp_mode = 'dead'
  rig.step(frames(LAMP_LOST_S) + 2)
  assert not rig.helper.atc_lamp_confirm.confirmed
  assert rig.helper.atc_lamp_confirm.reason == "lamp stopped"


# ───────────────────── LaneChangeDelay on every path ─────────────────────

@pytest.mark.parametrize('monitor', (True, False))
@pytest.mark.parametrize('path', ('new_lane', 'dashed', 'bsd_release'))
def test_trigger_before_the_delay_waits_for_it(monkeypatch, side, monitor, path):
  wait = 1.0
  rig = Rig(side, monkeypatch, monitor=monitor, LaneChangeDelay=delay(wait))
  if path == 'new_lane':
    rig.last_lane()
  elif path == 'dashed':
    rig.solid(21)
    rig.step(30)
  else:
    rig.blindspot()
  rig.atc()
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  if path == 'new_lane':
    rig.open_lane()
  elif path == 'dashed':
    rig.state.laneLineInfoValid = True
    rig.solid(10)  # fresh white dashed; raw 0 has no confirmed color
  else:
    rig.blindspot(False)
  n = rig.frames_to_start(torque=torque_for(rig))
  assert n is not None and n + 2 >= frames(wait)


@pytest.mark.parametrize('line', (0, 20, 21))
def test_lamp_cannot_release_an_unconfirmed_line_after_solid(monkeypatch, line):
  rig = Rig('right', monkeypatch)
  rig.state.laneLineInfoValid = True
  rig.solid(21)
  rig.atc()
  rig.step(10)
  rig.lamp_mode = 'dead'
  rig.step(frames(LAMP_LOST_S) + 2)
  rig.solid(10)
  rig.step(frames(.5))
  assert rig.helper.atc_lamp_armed
  rig.solid(line)
  rig.lamp_mode = 'follow'
  assert rig.frames_to_start(2.) is None
  assert rig.helper.atc_lamp_confirm.confirmed
  rig.solid(10)
  assert rig.frames_to_start() == frames(.3)


def test_bsd_after_the_lamp_still_blocks(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.last_lane()
  rig.atc()
  rig.step(frames(1.))
  rig.blindspot()
  rig.open_lane()
  for _ in range(frames(2.)):
    rig.torque(torque_for(rig))
    assert rig.step() not in EXECUTING
  rig.blindspot(False)
  n = rig.frames_to_start(torque=torque_for(rig))
  assert n is not None and n >= frames(1.) - 1  # BSD hold


# ───────────────────── unchanged paths ─────────────────────

def test_driver_one_touch_is_not_lamp_gated(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.lamp_mode = 'manual'  # the lever lights the lamp itself
  assert rig.tap() == LCS.preLaneChange
  assert rig.frames_to_start(1.) is not None
  assert not rig.helper.lane_change_atc_request


def test_lanechange_command_keeps_its_immediate_start(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.lamp_mode = 'dead'
  rig.carrot.carrotCmd = 'LANECHANGE'
  rig.carrot.carrotArg = side.upper()
  rig.carrot.carrotCmdIndex += 1
  assert rig.frames_to_start(.3) is not None


def test_lamp_ending_mid_change_keeps_the_existing_policy(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.last_lane()
  rig.atc()
  rig.step(frames(1.))
  rig.open_lane()
  assert rig.frames_to_start(torque=torque_for(rig)) is not None
  rig.lamp_mode = 'dead'
  rig.hold_until(2.)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_non_monitored_car_needs_no_lamp_feedback(monkeypatch, side):
  rig = Rig(side, monkeypatch, monitor=False)
  rig.lamp_mode = 'dead'
  rig.last_lane()
  rig.atc()
  rig.open_lane()
  assert rig.frames_to_start(1., torque=torque_for(rig)) is not None


# ───────────────────── HUD ─────────────────────

def test_hud_shows_no_prompt_while_the_lamp_is_unconfirmed(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.lamp_mode = 'dead'
  rig.atc()
  rig.step(10)
  h = rig.helper
  assert h.lane_change_state == LCS.preLaneChange
  assert h.lane_change_wait_reason == LANE_CHANGE_WAIT_LAMP
  assert pre_lane_change_event(h.lane_change_direction, False, False, h.lane_change_wait_reason) is None
  rig.lamp_mode = 'follow'
  rig.step(LAMP_DELAY + 2)
  if h.lane_change_state == LCS.preLaneChange:
    assert h.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE


# ───────────────────── unit ─────────────────────

class Car:
  def __init__(self, left=False, right=False, valid=True, monitor=True):
    self.blinkerLampMonitorAvailable = monitor
    self.blinkerLampFeedbackValid = valid
    self.leftBlinkerLampRaw, self.rightBlinkerLampRaw = left, right


def test_confirm_unit():
  lamp = AtcLampConfirm()
  lamp.update(Car(), BLINKER_RIGHT)
  assert not lamp.ready(Car(), 0.) and lamp.reason == "lamp not lit yet"
  lamp.update(Car(right=True), BLINKER_RIGHT)
  assert lamp.ready(Car(), 0.)
  assert not lamp.ready(Car(), .5)
  for _ in range(int(.5 / DT_MDL)):
    lamp.update(Car(), BLINKER_RIGHT)  # OFF phase
  assert lamp.ready(Car(), .5)
  assert not lamp.ready(Car(valid=False), 0.)
  lamp.update(Car(left=True, right=True), BLINKER_RIGHT)  # hazard
  assert not lamp.confirmed and lamp.reason == "opposite lamp"
  lamp.update(Car(right=True), BLINKER_LEFT)  # another direction restarts
  assert not lamp.confirmed
  assert AtcLampConfirm().ready(Car(monitor=False), 3.)
  assert log.ModelDataV2.new_message().meta.laneChangeWaitReason == 0
