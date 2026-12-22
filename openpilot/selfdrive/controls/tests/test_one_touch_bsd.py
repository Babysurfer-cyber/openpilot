"""modelV2.meta.oneTouchObstacleDirection: every blind spot detection during a driver's one-touch, whatever refuses it.

The cluster's amber lane used to appear only when BSD alone refused the start: never with a solid line, a pending
LaneChangeDelay or torque requirement, during the BSD hold, or once BSD or the third flash had ended the request.
"""
import pytest

from openpilot.cereal import custom, log
from openpilot.selfdrive.controls.lib.desire_lib.one_touch_bsd import OneTouchBsd
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames
from openpilot.selfdrive.controls.tests.test_one_touch_next_lane import Sim

LCS = log.LaneChangeState
SIDES = {'left': 1, 'right': 2}
REQUEST = (3, 0)


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def shown(sim):
  return sim.helper.one_touch_obstacle_direction


def test_bsd_before_the_tap_until_the_lamp_ends(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  sim.blindspot()
  sim.tick()
  assert shown(sim) == 0  # no request yet
  sim.tap()
  seen = []
  while sim.t < 4.:
    sim.tick()
    lamp = getattr(sim.state, side + 'Blinker')
    seen.append((shown(sim), SIDES[side] if lamp else 0))
  assert not sim.starts
  assert all(value == expected for value, expected in seen) and any(value for value, _ in seen)


@pytest.mark.parametrize('params, prepare', (
  ({}, lambda sim: sim.solid()),
  ({'LaneLineCheck': 2}, lambda sim: sim.solid()),
  ({'LaneChangeDelay': 20}, lambda sim: None),
  ({'LaneChangeNeedTorque': 1}, lambda sim: None),
  ({'LaneChangeBsd': 0}, lambda sim: None),
))
def test_other_conditions_that_refuse_the_start_do_not_hide_it(monkeypatch, side, params, prepare):
  sim = Sim(side, monkeypatch, **params)
  prepare(sim)
  sim.blindspot()
  sim.tap()
  for _ in range(frames(1.5)):
    sim.tick()
    assert shown(sim) == SIDES[side]
  assert not sim.starts


def test_bsd_hold_counts_and_then_releases(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  sim.blindspot()
  sim.tap()
  sim.run_until(0.5)
  sim.blindspot(False)
  while sim.helper._get_selected_side(SIDES[side]).bsd_hold_counter > 1:
    sim.tick()
    assert shown(sim) == SIDES[side] and not sim.starts
  sim.tick()
  assert shown(sim) == 0


def test_bsd_cancels_the_started_change(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  t0 = sim.first_change()
  sim.run_until(t0 + 0.4)
  assert shown(sim) == 0
  sim.blindspot()
  sim.tick()
  assert sim.helper.lane_change_state == LCS.off and "BSD" in sim.logs[-1]
  while getattr(sim.state, side + 'Blinker'):
    assert shown(sim) == SIDES[side]
    sim.tick()
  assert shown(sim) == 0 and sim.t > t0 + 1.


def test_driver_countersteer_leaves_it_until_the_lamp_ends(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  sim.blindspot()
  sim.tap()
  sim.torque(-1)
  sim.run_until(1.)
  assert sim.helper.lane_change_state == LCS.off and shown(sim) == SIDES[side]


def test_after_the_crossing_it_is_the_next_lane(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  t0 = sim.first_change()
  while not sim.helper.lane_crossing.crossed:
    sim.tick()
    assert sim.t < t0 + 4.
  # The lamp still flashes on the car; the sensors now watch the lane after the target.
  sim._flash(side)
  sim.blindspot()
  for _ in range(frames(1.)):
    sim.tick()
    assert shown(sim) == 0
  # A tap asks for that lane.
  sim.tap()
  sim.tick()
  assert shown(sim) == SIDES[side]


def test_not_a_one_touch(monkeypatch, side):
  other = 'right' if side == 'left' else 'left'
  latched = Sim(side, monkeypatch)
  latched.blindspot()
  latched.tap(level=1, hold_s=0.1)
  latched.state.blinkerLever = 2
  latched.tick()
  assert shown(latched) == 0
  latched.state.blinkerLever = 0
  latched.tick()
  assert shown(latched) == 0  # the same lever use does not come back

  hazards = Sim(side, monkeypatch)
  hazards.blindspot()
  hazards.tap()
  hazards.tick()
  assert shown(hazards) == SIDES[side]
  setattr(hazards.state, other + 'Blinker', True)
  hazards.step()
  assert shown(hazards) == 0

  atc = Sim(side, monkeypatch)
  atc.blindspot()
  atc.carrot = custom.CarrotMan.new_message(carrotCmd='LANECHANGE', carrotArg=side.upper(), carrotCmdIndex=1)
  atc.run_until(1.)
  assert shown(atc) == 0


def test_the_other_side_and_missing_conditions(monkeypatch, side):
  sim = Sim(side, monkeypatch, LaneChangeBsd=1)
  sim.blindspot()
  sim.tap()
  sim.tick()
  assert shown(sim) == SIDES[side]
  for owner, name, value in ((sim, 'active', False), (sim, 'bsd_fresh', False), (sim.state, 'vEgo', 24. / 3.6)):
    before = getattr(owner, name)
    setattr(owner, name, value)
    sim.step()
    assert shown(sim) == 0
    setattr(owner, name, before)

  other = Sim('right' if side == 'left' else 'left', monkeypatch)
  setattr(other.state, side + 'Blindspot', True)
  other.tap()
  other.tick()
  assert shown(other) == 0


def test_side_radar_object_without_bsd(monkeypatch, side):
  sim = Sim(side, monkeypatch)
  monkeypatch.setattr(sim.helper._get_selected_side(SIDES[side]), 'side_object_detected', True)
  sim.tap()
  sim.tick()
  assert shown(sim) == 0


class TestTracker:
  def update(self, tracker, request=REQUEST, *, one_touch=True, side=1, latched=False, left=True, right=False):
    return tracker.update(request, one_touch=one_touch, side=side, latched=latched, left_lamp=left, right_lamp=right)

  def test_lamp_that_follows_the_lever(self):
    tracker = OneTouchBsd()
    assert self.update(tracker, left=False) == 0
    assert self.update(tracker) == 1
    assert self.update(tracker, one_touch=False) == 1  # DesireHelper consumed the request
    assert self.update(tracker, left=False) == 0
    assert self.update(tracker) == 0  # over with its lamp

  def test_end_spares_a_newer_request(self):
    tracker = OneTouchBsd()
    self.update(tracker)
    newer = (4, 0)
    assert self.update(tracker, newer) == 1
    tracker.end(REQUEST)
    assert self.update(tracker, newer) == 1
    tracker.end(newer)
    assert self.update(tracker, newer) == 0

  def test_new_lever_use_replaces_the_old_one(self):
    tracker = OneTouchBsd()
    assert self.update(tracker) == 1
    assert self.update(tracker, (3, 1), one_touch=False) == 0
    assert self.update(tracker, (3, 1), side=2, left=False, right=True) == 2
