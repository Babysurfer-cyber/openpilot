"""A same-direction one-touch tap after the line crossing starts the next lane change right away.

The car-side blink hold now ends near the crossing (desire < 0.9), while laneChangeStarting lasts until the model
reports the change done (4.2-5.0 s in log 00000da7) and laneChangeFinishing about 1 s more. A tap made when the
lamp went off was remembered only until "Lane change completed": the tap's three factory flashes ended before
that and the request was dropped ("One-touch lamp ended before lane change" / "Lane change request ended").

Now, once the crossing is confirmed (lane_crossing.py) or in laneChangeFinishing, such a tap ends the current
change and goes to preLaneChange, where every start condition of a fresh one-touch is checked again.

The simulation: the model moves the car 0.85 m/s toward the target lane with the lane lines at probability 0.1
mid-change (as logged), relabels them 0.4 m past the line, and reports the change done 1.9 s later. The car-side
hold keeps the lamp flashing from laneChangeStarting until the relabel; a tap gives three factory flashes.
"""
import pytest

from openpilot.cereal import log
from opendbc.car.hyundai.blocked_lane_change_blinker import BlockedLaneChangeBlinker
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LANE_CHANGE_DESIRES, Rig, frames

LCS = log.LaneChangeState
EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
NEXT_LOG = "One-touch: next lane after crossing"
LAMP_HALF_S = 0.35
SPEED = 0.85          # m/s toward the target lane
RELABEL_AT = 2.2      # m past the original lane center: the line plus 0.4 m
LANE_WIDTH = 3.6
MODEL_DONE_S = 1.9    # after the relabel
CONVERGE = 0.7        # m/s back to the new lane center


class Sim(Rig):
  def __init__(self, side, monkeypatch, **params):
    super().__init__(side, monkeypatch, lamp_monitor=True, **params)
    self.t = 0.
    self.flash_start = 0.
    self.flash_until = -1.
    self.hold = False
    # Car displacement toward the target relative to the current lane center (Rig.offset is the model shift).
    self.lateral = 0.
    self.relabeled_at = None
    self.starts = []            # times of every laneChangeStarting entry
    self.relabels = []          # times of every relabel (the crossing)
    self.pre_at = []            # times of every Starting/Finishing -> preLaneChange
    self.logs = []
    self.prev_state = LCS.off

  # ── car ──
  def _lamp(self):
    active = self.t <= self.flash_until or self.hold
    phase_on = active and int((self.t - self.flash_start) / LAMP_HALF_S) % 2 == 0
    setattr(self.state, self.side + 'Blinker', active)
    setattr(self.state, self.side + 'BlinkerLampRaw', phase_on)

  def _flash(self, side):
    if side == self.side:
      if not (self.t <= self.flash_until or self.hold):
        self.flash_start = self.t
      self.flash_until = self.t + 3 * 2 * LAMP_HALF_S

  # ── model ──
  def _model(self):
    state = self.helper.lane_change_state
    if state == LCS.laneChangeStarting and self.relabeled_at is None:
      self.lateral += SPEED * DT_MDL
      if self.lateral >= RELABEL_AT:
        self.lateral -= LANE_WIDTH
        self.relabeled_at = self.t
        self.relabels.append(self.t)
    elif self.lateral < 0.:
      self.lateral = min(self.lateral + CONVERGE * DT_MDL, 0.)
    mid_change = state == LCS.laneChangeStarting and self.relabeled_at is None and self.lateral > .5
    self.model.laneLineProbs = [.1] * 4 if mid_change else [.95] * 4
    self.shift(self.toward * self.lateral)
    model_busy = state == LCS.laneChangeStarting and (self.relabeled_at is None or
                                                      self.t - self.relabeled_at < MODEL_DONE_S)
    self.probability = .5 if model_busy else 0.
    self.hold = state in EXECUTING and self.relabeled_at is None

  def tick(self):
    self._model()
    self._lamp()
    state = self.step()
    if state == LCS.laneChangeStarting and self.prev_state != LCS.laneChangeStarting:
      self.starts.append(self.t)
      self.relabeled_at = None
    if state == LCS.preLaneChange and self.prev_state in EXECUTING:
      self.pre_at.append(self.t)
    self.prev_state = state
    self.logs.append(self.helper.desireLog)
    self.t += DT_MDL
    return state

  def tap(self, side=None, level=1, hold_s=0.1):
    side = side or self.side
    count = side + 'BlinkerStalkCount'
    setattr(self.state, count, (getattr(self.state, count) + 1) % 256)
    self._flash(side)
    self.state.blinkerLever = level
    for _ in range(frames(hold_s)):
      self.tick()
    self.state.blinkerLever = 0

  def run_until(self, t):
    while self.t < t - 1e-9:
      self.tick()

  def first_change(self):
    self.tap()
    for _ in range(frames(1.)):
      if self.tick() == LCS.laneChangeStarting:
        return self.starts[0]
    raise AssertionError("the first lane change did not start")


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def test_tap_when_the_lamp_goes_off_starts_the_next_lane_at_once(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  while not sim.relabels:
    sim.tick()
    assert sim.t < t0 + 4.
  lamp_off = sim.relabels[0]  # the car-side hold ends here
  sim.run_until(lamp_off + 0.3)  # the driver's reaction
  assert sim.helper.lane_change_state == LCS.laneChangeStarting  # the model has not completed the change yet
  assert sim.probability > 0.
  # Model lines were below 0.5 mid-change: the old continuous tracker never confirmed the crossing.
  assert not sim.helper.held_crossed

  tap_at = sim.t
  sim.tap()
  sim.run_until(tap_at + 1.)
  assert len(sim.pre_at) == 1 and sim.pre_at[0] - tap_at <= 0.15 + 1e-9
  assert len(sim.starts) == 2 and sim.starts[1] - tap_at <= 0.25 + 1e-9
  assert NEXT_LOG in sim.logs
  assert sim.starts[1] - lamp_off <= 0.55 + 1e-9
  # The model gets a new rising edge: none in preLaneChange, then the lane-change desire again.
  assert sim.helper.desire in LANE_CHANGE_DESIRES
  assert sim.helper.lane_change_timer < 1.


def test_tap_before_the_crossing_waits_for_it(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  sim.run_until(t0 + 1.5)
  sim.tap()
  sim.run_until(t0 + 4.)
  assert len(sim.relabels) == 1
  assert len(sim.pre_at) == 1
  # Not before the crossing is confirmed (two confident frames after the relabel), and right after it.
  assert sim.relabels[0] < sim.pre_at[0] <= sim.relabels[0] + 0.15 + 1e-9
  assert len(sim.starts) == 2


def test_without_a_new_tap_the_change_completes_as_before(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  sim.run_until(t0 + 8.)
  assert len(sim.starts) == 1 and not sim.pre_at
  assert NEXT_LOG not in sim.logs
  assert sim.helper.lane_change_state == LCS.off
  assert sim.helper.desireLog == "Lane change completed"


def test_tap_in_finishing_starts_without_waiting_for_the_line_blend(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  while sim.tick() != LCS.laneChangeFinishing:
    assert sim.t < t0 + 8.
  sim.tick()
  tap_at = sim.t
  sim.tap()
  sim.run_until(tap_at + 1.)
  assert len(sim.pre_at) == 1 and sim.pre_at[0] - tap_at <= 0.15 + 1e-9
  assert len(sim.starts) == 2 and sim.starts[1] - tap_at <= 0.25 + 1e-9


def test_next_lane_still_checks_bsd(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  t0 = sim.first_change()
  sim.run_until(t0 + 3.5)
  sim.blindspot(True)
  tap_at = sim.t
  sim.tap()
  sim.run_until(tap_at + 4.)
  assert len(sim.pre_at) == 1
  assert len(sim.starts) == 1  # blocked: the next lane never started
  # The pending one-touch ends with its lamp, as for any blocked one-touch.
  assert sim.helper.lane_change_state == LCS.off


class ExtensionSim(Sim):
  """Sim whose lamp also follows the car-side extension, fed with the published lane change state."""
  def __init__(self, side, monkeypatch, **params):
    super().__init__(side, monkeypatch, **params)
    self.extension = BlockedLaneChangeBlinker()
    self.extended = 0
    self.falls = []
    self.lamp_was_on = False

  def _model(self):
    super()._model()
    self.hold = self.hold or bool(self.extended)

  def tick(self):
    now = self.t
    state = super().tick()
    lamp_on = getattr(self.state, self.side + 'BlinkerLampRaw')
    if self.lamp_was_on and not lamp_on:
      self.falls.append(now)
    self.lamp_was_on = lamp_on
    meta = self.model.meta
    meta.laneChangeState = self.helper.lane_change_state
    meta.laneChangeDirection = self.helper.lane_change_direction
    meta.laneChangeBlocked = self.helper.lane_change_blocked
    self.extended = self.extension.update(
      1. + now, self.state, model_meta=meta, model_valid=True, lamp_valid=True, lateral_active=True,
      left_lamp=self.state.leftBlinkerLampRaw, right_lamp=self.state.rightBlinkerLampRaw)
    return state


@pytest.mark.parametrize('clears', (False, True))
def test_blocked_next_lane_tap_flashes_five_times(monkeypatch, side, clears):
  sim = ExtensionSim(side, monkeypatch, LaneChangeBsd=1)
  t0 = sim.first_change()
  sim.run_until(t0 + 3.5)
  assert sim.helper.lane_change_state == LCS.laneChangeStarting and not sim.hold
  sim.blindspot(True)
  tap_at = sim.t
  sim.tap()
  if clears:
    sim.run_until(tap_at + 1.2)
    sim.blindspot(False)  # the BSD hold ends about 1 s later, after the third stock flash
  sim.run_until(tap_at + 4.5)
  flashes = [t for t in sim.falls if t > tap_at]
  assert len(sim.pre_at) == 1
  if clears:
    assert len(sim.starts) == 2 and flashes[2] < sim.starts[1] < flashes[4]
  else:
    assert len(flashes) == 5 and len(sim.starts) == 1
    assert sim.helper.lane_change_state == LCS.off


def test_next_lane_still_needs_torque_when_configured(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeNeedTorque=1)
  sim.tap()
  sim.torque(1)
  for _ in range(frames(1.)):
    if sim.tick() == LCS.laneChangeStarting:
      break
  sim.torque(0)
  t0 = sim.starts[0]
  sim.run_until(t0 + 3.5)
  sim.tap()
  sim.run_until(sim.t + 0.5)
  assert len(sim.pre_at) == 1 and len(sim.starts) == 1
  sim.torque(1)
  sim.run_until(sim.t + 0.2)
  assert len(sim.starts) == 2


def test_next_lane_applies_lane_change_delay(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeDelay=5)  # 0.5 s
  sim.tap()
  sim.run_until(1.)
  assert len(sim.starts) == 1
  sim.run_until(sim.starts[0] + 3.5)
  tap_at = sim.t
  sim.tap()
  sim.run_until(tap_at + 1.5)
  assert len(sim.starts) == 2
  assert sim.starts[1] - sim.pre_at[0] >= 0.5 - 1e-9


def test_opposite_direction_tap_does_not_start_a_next_lane(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  sim.run_until(t0 + 3.5)
  sim.tap(side='right' if side == 'left' else 'left')
  sim.run_until(t0 + 5.)
  assert NEXT_LOG not in sim.logs
  assert len(sim.starts) == 1


def test_full_lever_or_held_lever_is_not_a_one_touch_tap(monkeypatch, side):
  for level, hold_s in ((2, 0.1), (1, 1.0)):
    sim = Sim(side, monkeypatch)
    t0 = sim.first_change()
    sim.run_until(t0 + 3.5)
    tap_at = sim.t
    sim.tap(level=level, hold_s=hold_s)
    # While the lever is still pressed nothing new starts.
    assert NEXT_LOG not in sim.logs
    if level == 2:
      sim.run_until(tap_at + 1.)
      assert NEXT_LOG not in sim.logs


def test_automatic_lane_changes_are_not_affected(monkeypatch, side):
  """ATC's LANECHANGE command: a driver tap during it is not a one-touch next-lane request."""
  sim = Sim(side, monkeypatch)
  sim.carrot.carrotCmd = 'LANECHANGE'
  sim.carrot.carrotArg = side.upper()
  sim.carrot.carrotCmdIndex += 1
  sim.run_until(1.)
  assert len(sim.starts) == 1 and not sim.helper.lane_change_driver_request
  sim.run_until(sim.starts[0] + 3.5)
  sim.tap()
  sim.run_until(sim.t + 1.)
  assert NEXT_LOG not in sim.logs
