"""One tap is one lane, also when the driver makes that lane change by hand while the tap is still waiting."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.manual_lane_move import ManualLaneMove
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames
from openpilot.selfdrive.controls.tests.test_one_touch_next_lane import EXECUTING, LANE_WIDTH, RELABEL_AT, Sim

LCS = log.LaneChangeState
CROSSED_LOG = "Manual lane change completed"
SOLID, DASHED = 21, 10

# Logged one-touch taps the driver finished by hand, 20 Hz: target line m, opposite line m, their probabilities,
# steering toward the target. Before, a lane change started on its own right after both of them.
LOGGED_FAST = [
  (1.34, 2.02, .11, .08, 1), (1.23, 2.05, .16, .06, 1), (1.10, 2.23, .10, .06, 1), (.97, 2.32, .08, .04, 1),
  (.95, 2.35, .11, .06, 1), (.90, 2.32, .11, .05, 1), (.94, 2.05, .11, .04, 1), (.74, 2.08, .10, .04, 1),
  (.62, 1.95, .10, .05, 0), (.68, 1.92, .07, .04, 0), (.76, 1.86, .09, .04, 0), (1.27, 1.37, .14, .10, 0),
  (1.64, 1.21, .22, .17, 0), (2.04, 1.11, .31, .28, 0), (2.22, .82, .34, .37, 0), (2.24, .82, .46, .54, 0),
  (2.27, .86, .36, .44, 0), (2.33, .89, .43, .58, 0), (2.30, .90, .30, .49, 0), (2.24, 1.02, .45, .53, 0),
  (2.16, 1.04, .42, .56, 0), (2.11, 1.02, .42, .54, 0), (2.06, 1.02, .46, .62, 0)]
LOGGED_SLOW = [
  (1.11, 1.91, .21, .08, 1), (.77, 2.33, .14, .03, 1), (.72, 2.40, .18, .10, 1), (.98, 2.15, .20, .15, 1),
  (1.02, 2.00, .20, .18, 1), (1.25, 1.92, .17, .24, 1), (1.40, 1.69, .16, .22, 1), (1.55, 1.30, .14, .20, 1),
  (2.26, .90, .18, .28, 1), (2.81, .54, .23, .37, 0), (3.06, .33, .29, .41, 0), (2.94, .43, .34, .59, 0),
  (2.86, .36, .38, .54, 0), (2.68, .44, .41, .56, 0)]


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def feed(move, side, target, opposite, p_target=.9, p_opposite=.9, push=0):
  left, right = (target, opposite) if side == 'left' else (opposite, target)
  p_left, p_right = (p_target, p_opposite) if side == 'left' else (p_opposite, p_target)
  lines = [SimpleNamespace(y=[y]) for y in (-left - 3.5, -left, right, right + 3.5)]
  model = SimpleNamespace(laneLines=lines, laneLineProbs=[.1, p_left, p_right, .1])
  move.observe(model, SimpleNamespace(steeringPressed=bool(push), steeringTorque=push * (1. if side == 'left' else -1.)))
  return move.update(side)


@pytest.mark.parametrize("logged", (LOGGED_FAST, LOGGED_SLOW))
def test_logged_manual_crossings_are_held_and_then_confirmed(side, logged):
  move = ManualLaneMove()
  held = False
  for row in logged:
    crossed = feed(move, side, *row)
    held = held or move.crossing
    if crossed:
      break
    # From the first hold to the confirmation there is no frame on which a start would be allowed.
    assert move.crossing == held
  assert held and crossed


def test_a_car_back_in_its_lane_is_released(side):
  move = ManualLaneMove()
  for target in (1.7, 1.4, 1.1, .8, .7, .7, .8):
    assert not feed(move, side, target, 3.4 - target, .1, .1, push=1)
  assert move.crossing
  for target in (1.0, 1.1, 1.2, 1.4, 1.6):
    assert not feed(move, side, target, 3.4 - target)
  assert not move.crossing


@pytest.mark.parametrize("target", (.85, .7, .5))
def test_running_close_to_the_line_without_the_driver_is_not_held(side, target):
  move = ManualLaneMove()
  for distance in (1.4, 1.2, 1.0, target, target, target):
    assert not feed(move, side, distance, 3.2 - distance)
    assert not move.crossing


def test_missing_lines_keep_a_latched_hold(side):
  move = ManualLaneMove()
  for target in (1.4, 1.0, .8, .7, .6):
    feed(move, side, target, 3.4 - target, push=1)
  move.observe(SimpleNamespace(laneLines=[], laneLineProbs=[]), SimpleNamespace(steeringPressed=False, steeringTorque=0.))
  assert not move.update(side) and move.crossing


class HandSim(Sim):
  """The model lines are weak while the car straddles the line, in a change made by hand as well."""
  hand_speed = 0.

  def _model(self):
    super()._model()
    if self.hand_speed and self.helper.lane_change_state not in EXECUTING:
      self.lateral += self.hand_speed * DT_MDL
      if self.lateral >= RELABEL_AT:
        self.lateral -= LANE_WIDTH
        self.relabels.append(self.t)
        self.hand_speed = 0.
        self.torque(0)
      self.shift(self.toward * self.lateral)
    if self.lateral > .8:
      self.model.laneLineProbs = [.05, .1, .1, .05]

  def _flash(self, side):
    super()._flash(side)
    self.flash_until = self.t + 5 * 0.7  # the car-side hold gives a waiting tap up to five flashes

  def steer(self, speed=1.):
    self.torque(1)
    self.hand_speed = speed


@pytest.mark.parametrize("params", ({}, {'LaneLineCheck': 2}, {'LaneChangeBsd': 1}, {'LaneChangeNeedTorque': 1}))
def test_a_lane_change_made_by_hand_uses_up_the_tap(monkeypatch, side, params):
  """What delays the start (solid line or blind spot) clears while the car is on the line, as in the logs."""
  sim = HandSim(side, monkeypatch, **params)
  sim.solid(SOLID)
  sim.blindspot(True)
  sim.lateral = .3  # the driver steers first and taps next
  sim.shift(sim.toward * sim.lateral)
  sim.torque(1)
  sim.hand_speed = 1.
  sim.helper.laneChangeBsd = 1
  sim.tap()
  while sim.lateral < 1.3:
    sim.tick()
  sim.solid(DASHED)
  sim.blindspot(False)
  sim.run_until(8.)
  assert len(sim.relabels) == 1
  assert not sim.starts, f"started at {sim.starts}, the line was crossed at {sim.relabels}"
  assert CROSSED_LOG in sim.logs
  assert sim.helper.lane_change_state == LCS.off and sim.helper.one_touch_completed


def test_a_new_tap_after_the_manual_change_starts_the_next_lane(monkeypatch, side):
  sim = HandSim(side, monkeypatch)
  sim.solid(SOLID)
  sim.lateral = .5
  sim.steer()
  sim.helper.laneChangeBsd = 1
  sim.blindspot(True)
  sim.tap()
  while CROSSED_LOG not in sim.logs:
    sim.tick()
    assert sim.t < 4.
  sim.solid(DASHED)
  sim.blindspot(False)
  sim.run_until(sim.t + 1.5)
  assert not sim.starts
  sim.tap()
  sim.run_until(sim.t + .5)
  assert len(sim.starts) == 1


def test_driver_torque_in_the_lane_still_starts_the_change(monkeypatch, side):
  sim = HandSim(side, monkeypatch, LaneChangeNeedTorque=1)
  sim.tap()
  sim.run_until(.6)
  assert not sim.starts
  sim.torque(1)
  sim.run_until(.8)
  assert len(sim.starts) == 1


def test_one_tap_is_one_lane_after_an_automatic_change(monkeypatch, side):
  sim = HandSim(side, monkeypatch)
  sim.tap()
  sim.run_until(1.)
  assert len(sim.starts) == 1
  # The lamp may stay on: only a new lever press may ask for another lane.
  sim.flash_until = 30.
  for _ in range(frames(20.)):
    sim.tick()
  assert len(sim.starts) == 1 and len(sim.relabels) == 1
  assert sim.helper.lane_change_state == LCS.off
