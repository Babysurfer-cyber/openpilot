"""ATC turn signal across a change of direction: the lamp ATC lit for one maneuver is not the driver's.

Log 00000db9 (stock navigation, relative times): the right ATC lamp was on when the left guidance arrived (62.31 s);
the right request ended (62.39 s), carState's right blinker went off (62.66 s), the left turn was approached (63.69 s)
and no left request came until the driver latched the lever (65.52 s). DesireHelper had taken the still flashing
right lamp for a driver input opposite to the new left request (atc_active = 2), which then held for the whole left
guidance.

The car below follows blinker_kick's rules: a request that changes ends the running one, a new one starts only once
both lamps (carState, 0.5 s debounce) are off and no lever is in use, the lamp flashes 0.35 s on / 0.35 s off, and
SignalHold (the real class) keeps a lit lamp while stopped or with the wheel turned. The guidance is synthetic.
"""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.blinker_owner import BlinkerOwnership, LampOwner
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames

from opendbc.car.hyundai import blinker_kick

FLASH = 7          # frames on / off (0.35 s at 20 Hz)
DEBOUNCE = 10      # carState keeps a blinker 0.5 s after the lamp was last seen on
NAME = {BLINKER_LEFT: 'left', BLINKER_RIGHT: 'right'}
KICK = {BLINKER_LEFT: blinker_kick.LEFT, BLINKER_RIGHT: blinker_kick.RIGHT}
SIDE = {blinker_kick.LEFT: BLINKER_LEFT, blinker_kick.RIGHT: BLINKER_RIGHT}


def other(side):
  return BLINKER_RIGHT if side == BLINKER_LEFT else BLINKER_LEFT


class Car:
  """The lamps as blinker_kick, the flasher and carState make them."""

  def __init__(self):
    self.hold = blinker_kick.SignalHold()
    self.now = 0.0
    self.side = BLINKER_NONE       # the running kick request
    self.consumed = BLINKER_NONE
    self.flash_frames = 0
    self.driver_side = BLINKER_NONE  # the stock lever's own lamp
    self.driver_frames = 0
    self.hazard = False
    self.seen = {BLINKER_LEFT: -100, BLINKER_RIGHT: -100}
    self.frame = 0
    self.raw = {BLINKER_LEFT: False, BLINKER_RIGHT: False}
    self.starts = []

  def debounced(self, side):
    return self.frame - self.seen[side] < DEBOUNCE

  def step(self, request, lever, v_ego, steer):
    self.now += DT_MDL
    self.frame += 1
    lit = KICK[self.side] if self.side and self.raw[self.side] else blinker_kick.OFF
    want = self.hold.update(self.now, KICK.get(request, blinker_kick.OFF), lit, v_ego < blinker_kick.HOLD_STOP_SPEED,
                            steer, bool(lever) or self.hazard)
    want = SIDE.get(want, BLINKER_NONE)
    if self.side and (want != self.side or lever or self.hazard or self.debounced(other(self.side))):
      self.consumed, self.side = self.side, BLINKER_NONE
    if want == BLINKER_NONE:
      self.consumed = BLINKER_NONE
    if (not self.side and want != BLINKER_NONE and want != self.consumed and not lever and not self.hazard
        and not (self.debounced(BLINKER_LEFT) or self.debounced(BLINKER_RIGHT))):
      self.side, self.flash_frames = want, 0
      self.starts.append((self.frame, want))
    self.flash_frames = self.flash_frames + 1 if self.side else 0
    self.driver_frames = self.driver_frames + 1 if self.driver_side else 0
    for side in (BLINKER_LEFT, BLINKER_RIGHT):
      kick = self.side == side and (self.flash_frames - 1) % (2 * FLASH) < FLASH
      driver = self.driver_side == side and (self.driver_frames - 1) % (2 * FLASH) < FLASH
      self.raw[side] = kick or driver or (self.hazard and (self.frame - 1) % (2 * FLASH) < FLASH)
      if self.raw[side]:
        self.seen[side] = self.frame


class Rig(base.Rig):
  def __init__(self, monkeypatch, v=10.0, feedback=True, vehicle_navi=True, **params):
    params.setdefault('LaneChangeBsd', 1)
    params.setdefault('LaneChangeNeedTorque', 0)
    self.car = None
    super().__init__('left', monkeypatch, lamp_monitor=True, **params)
    self.car = Car()
    self.feedback = feedback
    self.vehicle_navi = vehicle_navi
    self.state.vEgo = self.state.vEgoCluster = v
    self.odo = 0.0
    self.point = None         # odometer of the current guidance point
    self.turn_info = -1
    self.atc_type = 'none'
    self.log = []

  def guide(self, side, dist, atc_type=None):
    """A new guidance item `dist` ahead: atc_type defaults to carrot_serv's for that distance."""
    self.turn_info = 1 if side == BLINKER_LEFT else 2
    self.point = self.odo + dist
    self.atc_type = atc_type

  def clear(self):
    self.turn_info, self.point, self.atc_type = -1, None, 'none'

  def _guidance(self):
    if self.point is None:
      self.carrot.atcType, self.carrot.xTurnInfo, self.carrot.xDistToTurn = 'none', -1, 0
      return
    dist = self.point - self.odo
    name = NAME[1 if self.turn_info == 1 else 2]
    atc_type = self.atc_type or ('turn ' + name if dist <= 60 else 'atc ' + name)
    self.carrot.atcType, self.carrot.xTurnInfo, self.carrot.xDistToTurn = atc_type, self.turn_info, int(dist)
    self.carrot.vehicleNaviAtcActive = self.vehicle_navi

  def step(self, n=1):
    for _ in range(n):
      if self.car is None:
        super().step()
        continue
      self.odo += self.state.vEgo * DT_MDL
      self._guidance()
      car = self.car
      self.state.leftBlinkerLampRaw, self.state.rightBlinkerLampRaw = car.raw[BLINKER_LEFT], car.raw[BLINKER_RIGHT]
      self.state.leftBlinker, self.state.rightBlinker = car.debounced(BLINKER_LEFT), car.debounced(BLINKER_RIGHT)
      self.state.blinkerLampFeedbackValid = self.feedback
      super().step()
      car.step(self.helper.atc_blinker, self.state.blinkerLever, self.state.vEgo, self.state.steeringAngleDeg)
      self.log.append((self.helper.atc_blinker, self.helper.atc_active, car.side, self.helper.desireLog))
    return self.helper.lane_change_state

  # driver
  def lever(self, side, level):
    """The stock lever: a new press (stalk count) and its position; its own lamp flashes while it is held/latched."""
    count = NAME[side] + 'BlinkerStalkCount'
    setattr(self.state, count, (getattr(self.state, count) + 1) % 256)
    self.state.blinkerLever = level
    self.car.driver_side = side

  def lever_off(self):
    self.state.blinkerLever = 0
    self.car.driver_side = BLINKER_NONE



def atc_first(rig, side, seconds=4.0):
  """ATC lights `side` for a turn and keeps it on for `seconds`."""
  rig.guide(side, 55.0)
  rig.step(frames(seconds))
  assert rig.helper.atc_blinker == side and rig.car.side == side, "ATC lit the first lamp"


@pytest.fixture(params=(BLINKER_RIGHT, BLINKER_LEFT), ids=('right_then_left', 'left_then_right'))
def first(request):
  return request.param


# ───────────────────────── the reported case and its mirror ─────────────────────────

@pytest.mark.parametrize('vehicle_navi', (True, False), ids=('stock_navi', 'carrot_navi'))
def test_direction_change_after_atc_lamp_lights_the_new_side(monkeypatch, first, vehicle_navi):
  rig = Rig(monkeypatch, vehicle_navi=vehicle_navi)
  atc_first(rig, first)
  second = other(first)
  mark = len(rig.log)
  rig.guide(second, 150.0)  # the next guidance item, opposite side ("atc <side>" then "turn <side>")
  rig.step(frames(4.0))
  assert all(active != 2 for _, active, _, _ in rig.log[mark:]), "the old ATC lamp is not a driver conflict"
  assert rig.helper.atc_blinker == second
  assert rig.car.side == second, "the car lit the new side"
  # the car started it only after the old lamp was fully off (carState debounce, not a flash's dark phase)
  start = next(f for f, s in rig.car.starts if s == second)
  assert start >= rig.car.seen[first] + DEBOUNCE
  assert any("ATC's own" in entry[3] for entry in rig.log[mark:])


def test_log_00000db9_sequence(monkeypatch):
  """The logged order of events (stock navigation, about 29 km/h, relative times): the right ATC lamp lit, "atc left"
  53 m ahead while carState's right blinker was still on (62.37 s), "turn left" (63.64 s), the driver latching the
  lever on the left (65.54 s), then a new "atc left" item 74 m ahead with no lamp on (74.84 s). Before the fix no left
  request came at 62.37 s and the driver cancel latch (atc_active 2) carried into the 74.84 s item as well."""
  rig = Rig(monkeypatch, v=8.0)
  rig.guide(BLINKER_RIGHT, 150.0)
  rig.step(frames(4.0))
  assert rig.car.side == BLINKER_RIGHT
  mark = len(rig.log)
  rig.guide(BLINKER_LEFT, 53.0, atc_type='atc left')
  assert rig.state.rightBlinker, "carState still shows the right blinker when the left item arrives"
  rig.step(frames(1.3))
  rig.atc_type = None  # "turn left" from here (under 60 m)
  rig.step(frames(1.9))
  assert all(active != 2 for _, active, _, _ in rig.log[mark:])
  assert rig.helper.atc_blinker == BLINKER_LEFT and rig.car.side == BLINKER_LEFT, "left lit before the driver's lever"
  rig.lever(BLINKER_LEFT, 2)  # the driver's own lever on the same side keeps priority
  rig.step(frames(2.0))
  rig.lever_off()
  rig.step(frames(2.0))
  mark = len(rig.log)
  rig.guide(BLINKER_LEFT, 74.0, atc_type='atc left')  # the next independent item
  rig.step(frames(2.0))
  assert all(active != 2 for _, active, _, _ in rig.log[mark:])
  assert rig.helper.atc_blinker == BLINKER_LEFT and rig.car.side == BLINKER_LEFT


def test_direction_change_while_stopped_does_not_hold_the_old_side(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.state.vEgo = rig.state.vEgoCluster = 0.0  # waiting at a light: SignalHold would keep a dropped request
  rig.step(frames(1.0))
  rig.guide(other(first), 40.0)
  rig.step(frames(3.0))
  assert rig.car.side == other(first) and rig.helper.atc_active != 2


def test_same_direction_consecutive_items_unchanged(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.guide(first, 150.0)
  rig.step(frames(4.0))
  assert rig.helper.atc_blinker == first and rig.car.side == first and rig.helper.atc_active == 1


# ───────────────────────── the driver keeps priority ─────────────────────────

@pytest.mark.parametrize('level', (1, 2), ids=('one_touch', 'full_lever'))
def test_driver_opposite_lever_still_cancels(monkeypatch, first, level):
  rig = Rig(monkeypatch)
  rig.guide(first, 55.0)
  rig.step(frames(0.5))
  rig.lever(other(first), level)
  rig.step(3)
  if level == 1:
    rig.state.blinkerLever = 0  # a tap springs back; the stock flasher keeps its lamp
  rig.step(frames(2.0))
  assert rig.helper.atc_active == 2 and rig.helper.atc_blinker == 0
  assert rig.car.side == BLINKER_NONE


def test_driver_lever_during_the_change_keeps_priority(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.guide(other(first), 150.0)
  rig.step(2)
  rig.lever(first, 2)  # the driver latches the old side while ATC wants the new one
  rig.step(frames(3.0))
  assert rig.helper.atc_active == 2 and rig.helper.atc_blinker == 0
  assert rig.car.side == BLINKER_NONE


def test_driver_lit_lamp_is_not_switched(monkeypatch, first):
  """A lamp the driver lit (no ATC request before it) stays a conflict for an opposite ATC request."""
  rig = Rig(monkeypatch)
  rig.lever(first, 1)
  rig.step(2)
  rig.state.blinkerLever = 0
  rig.step(frames(1.0))
  rig.guide(other(first), 55.0)
  rig.step(frames(2.0))
  assert rig.helper.atc_active == 2 and rig.helper.atc_blinker == 0


def test_hazard_never_switches(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.car.hazard = True
  rig.guide(other(first), 150.0)
  rig.step(frames(3.0))
  assert rig.car.side == BLINKER_NONE  # the car never lights a side with the hazard on


def test_missing_lamp_feedback_never_switches(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.feedback = False
  rig.step(2)
  rig.guide(other(first), 150.0)
  rig.step(frames(0.3))
  assert rig.helper.atc_active == 2  # the old lamp's owner can no longer be shown: existing conflict handling


def test_unknown_owner_never_switches(monkeypatch, first):
  """A lamp with no ATC request before it and no lever seen (e.g. lit before openpilot started)."""
  rig = Rig(monkeypatch)
  rig.car.driver_side = first  # lamp on without a stalk count change
  rig.step(frames(1.0))
  rig.guide(other(first), 55.0)
  rig.step(frames(1.0))
  assert rig.helper.atc_active == 2 and rig.helper.atc_blinker == 0


# ───────────────────────── a driver cancel and the next independent item ─────────────────────────

def test_driver_cancel_holds_for_its_item_and_ends_with_it(monkeypatch, first):
  """atc_active 2 belongs to the guidance item it canceled. (A one-touch tap that ends before a lane change also sets
  the existing bsd_cancelled consume, which a same-type new item does not release: unchanged here, see the PR.)"""
  rig = Rig(monkeypatch)
  rig.guide(first, 150.0)
  rig.step(frames(0.5))
  rig.lever(other(first), 2)
  rig.step(frames(1.0))
  rig.lever_off()
  rig.step(frames(3.0))
  assert rig.helper.atc_active == 2 and rig.helper.atc_blinker == 0, "the canceled item stays canceled"
  rig.guide(first, 300.0)  # a new, independent guidance point
  rig.step(frames(2.0))
  assert rig.helper.atc_active == 1 and rig.helper.atc_blinker == first


def test_guidance_end_ends_the_request(monkeypatch, first):
  rig = Rig(monkeypatch)
  atc_first(rig, first)
  rig.clear()
  rig.step(frames(2.0))
  assert rig.helper.atc_blinker == 0 and rig.helper.atc_active == 0


def test_canceled_guidance_type_makes_no_request(monkeypatch, first):
  """LFA long press / left paddle cancel reach DesireHelper as "... canceled" or "none" (carrot_serv)."""
  rig = Rig(monkeypatch)
  rig.guide(first, 150.0, atc_type=f"atc {NAME[first]} canceled")
  rig.step(frames(2.0))
  assert rig.helper.atc_blinker == 0 and rig.car.side == BLINKER_NONE


# ───────────────────────── BlinkerOwnership ─────────────────────────

def own(o, left=False, right=False, valid=True, lever=0, press=False, n=1):
  for _ in range(n):
    o.update(left_on=left, right_on=right, feedback_valid=valid, lever=lever, stalk_pressed=press, dt=DT_MDL)


def test_owner_classification():
  o = BlinkerOwnership()
  o.note_request(BLINKER_RIGHT, "atc")
  own(o, right=True)
  assert o.owner[BLINKER_RIGHT] == LampOwner.ATC and o.atc_owned(BLINKER_RIGHT)
  own(o, right=True, n=20)  # a whole episode, nothing else
  assert o.atc_owned(BLINKER_RIGHT)
  own(o, right=True, lever=1, press=True)
  assert o.owner[BLINKER_RIGHT] == LampOwner.ONE_TOUCH and not o.atc_owned(BLINKER_RIGHT)
  own(o, n=2)
  assert o.owner[BLINKER_RIGHT] == LampOwner.NONE

  o = BlinkerOwnership()
  o.note_request(BLINKER_LEFT, "overtake")
  own(o, left=True)
  assert o.owner[BLINKER_LEFT] == LampOwner.OVERTAKE and not o.atc_owned(BLINKER_LEFT)

  o = BlinkerOwnership()
  own(o, left=True, lever=2, press=True)
  assert o.owner[BLINKER_LEFT] == LampOwner.LEVER

  o = BlinkerOwnership()
  o.note_request(BLINKER_LEFT, "atc")
  own(o, left=True, right=True)
  assert o.owner[BLINKER_LEFT] == LampOwner.HAZARD and not o.atc_owned(3)

  o = BlinkerOwnership()
  o.note_request(BLINKER_LEFT, "atc")
  own(o, left=True, valid=False)
  assert o.owner[BLINKER_LEFT] == LampOwner.UNKNOWN

  o = BlinkerOwnership()
  o.note_request(BLINKER_LEFT, "atc")
  own(o, left=True)
  own(o, left=True, valid=False)
  assert o.owner[BLINKER_LEFT] == LampOwner.UNKNOWN, "feedback lost during the episode"

  o = BlinkerOwnership()
  o.note_request(BLINKER_LEFT, "atc")
  own(o, n=frames(2.5))  # the request was too long before the lamp
  own(o, left=True)
  assert o.owner[BLINKER_LEFT] == LampOwner.UNKNOWN

  o = BlinkerOwnership()
  own(o, press=True)  # a tap just before the lamp, even with an ATC request for that side
  o.note_request(BLINKER_LEFT, "atc")
  own(o, left=True)
  assert o.owner[BLINKER_LEFT] == LampOwner.ONE_TOUCH
