"""desire_helper: a new ATC request needs current guidance with a verified distance, before its point.

carrotMan is on-demand: SubMaster keeps the last message after carrot_serv stops, so a frozen "fork right" used to
keep requesting the lane change. carrot_serv keeps the guidance for the HUD until 50 m past the point; a lane change
toward the fork is only valid before it. A lane change already running finishes as before (no forced return), and a
new guidance item ends the request still waiting for the previous one.
"""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import atc_guidance_block
from openpilot.selfdrive.controls.tests import test_atc_bsd_safety as bsd
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)


class Rig(bsd.Rig):
  """carrotMan as modeld receives it: while it is not fresh, its distance stays where it was."""

  def __init__(self, side, monkeypatch, **params):
    self.fresh = True
    super().__init__(side, monkeypatch, **params)
    update = self.helper.update
    self.helper.update = lambda *args, **kwargs: update(*args, carrot_man_fresh=self.fresh, **kwargs)

  def step(self, n=1):
    for _ in range(n):
      if hasattr(self, 'route_dist') and self.carrot.xTurnInfo > 0:
        self.route_dist -= self.state.vEgo * DT_MDL
        if self.fresh:
          self.carrot.xDistToTurn = int(round(self.route_dist))
      base.Rig.step(self)
    return self.helper.lane_change_state

  @property
  def lamp(self):
    return 1 if self.side == 'left' else 2

  def fork(self, side=None):
    self.carrot.atcType = f"fork {side or self.side}"

  def toward_torque(self):
    return 1 if self.side == 'left' else 0  # fork left keeps needing the driver's torque (existing policy)


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def waiting(rig):
  """A fork request waiting in preLaneChange at the last lane (no start until the next lane appears)."""
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  rig.fork()
  rig.step(10)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.atc_blinker == rig.lamp


def start(rig):
  waiting(rig)
  rig.outer_lane_open = True
  rig.shift(0.)
  for _ in range(frames(1.)):
    rig.torque(rig.toward_torque())
    if rig.step() == LCS.laneChangeStarting:
      break
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.lane_change_atc_request


def no_new_request(rig, seconds):
  for _ in range(frames(seconds)):
    rig.torque(1)
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0
  rig.torque(0)


# ───────────────────── 7-1: guidance that stopped arriving ─────────────────────

@pytest.mark.parametrize('cause', ('stale', 'unverified'))
def test_invalid_guidance_starts_no_new_request(monkeypatch, side, cause):
  rig = Rig(side, monkeypatch)
  if cause == 'stale':
    rig.fresh = False
  else:
    rig.carrot.atcHoldReason = 1
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  rig.fork()
  rig.step(5)
  rig.outer_lane_open = True  # the next lane appears: the usual one-frame trigger
  rig.shift(0.)
  no_new_request(rig, 3.)
  assert rig.helper.desireLog == ("ATC: navigation data not current" if cause == 'stale'
                                  else "ATC: guidance distance not verified")
  # The same guidance, current and verified again: the request is back on its normal path.
  rig.fresh, rig.carrot.atcHoldReason = True, 0
  seen = set()
  for _ in range(frames(1.)):
    rig.torque(1)
    seen.add(rig.step())
  assert LCS.laneChangeStarting in seen


def test_waiting_request_ends_when_navigation_stops(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  waiting(rig)
  rig.fresh = False
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0
  rig.outer_lane_open = True
  rig.shift(0.)
  no_new_request(rig, 2.)


@pytest.mark.parametrize('cause', ('stale', 'cleared', 'off_route', 'unverified'))
def test_guidance_ending_mid_change_does_not_force_a_return(monkeypatch, side, cause):
  rig = Rig(side, monkeypatch)
  start(rig)
  rig.hold_until(0.5)
  if cause == 'stale':
    rig.fresh = False
  elif cause == 'unverified':
    rig.carrot.atcHoldReason = 1
  else:  # carrot_serv clears the guidance (cleared item, off-route)
    rig.carrot.atcType, rig.carrot.xTurnInfo = 'none', -1
  # The change keeps going under the guidance it started with: same desire, same lamp.
  for _ in range(frames(1.)):
    assert rig.step() == LCS.laneChangeStarting
    assert rig.helper.desire in base.LANE_CHANGE_DESIRES
    assert rig.helper.atc_blinker == rig.lamp
  rig.complete()
  no_new_request(rig, 2.)


# ───────────────────── 7-2: the guidance point ─────────────────────

def test_no_new_lane_change_after_the_fork_point(monkeypatch, side):
  rig = Rig(side, monkeypatch, dist=80.)  # waiting() drives 50 m
  rig.blindspot()  # BSD keeps the request waiting
  waiting(rig)
  while True:
    state = rig.step()
    if rig.carrot.xDistToTurn <= 0:  # carrotMan.xDistToTurn is the rounded distance
      break
    assert state == LCS.preLaneChange
    assert rig.helper.atc_blinker == rig.lamp
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_blinker == 0
  assert rig.helper.desireLog == "ATC: guidance point passed"
  # carrot_serv still announces the fork for the HUD; BSD clears and the lane is open: no new lane change.
  assert rig.carrot.atcType == f"fork {side}" and rig.carrot.xDistToTurn <= 0
  rig.blindspot(False)
  rig.outer_lane_open = True
  rig.shift(0.)
  no_new_request(rig, 2.)


def test_change_started_before_the_point_finishes_after_it(monkeypatch, side):
  rig = Rig(side, monkeypatch, dist=85.)  # waiting() drives 50 m
  start(rig)
  assert rig.route_dist > 0.
  rig.hold_until(3.)  # 75 m at 25 m/s: well past the point
  assert rig.route_dist < 0.
  assert rig.helper.atc_blinker == rig.lamp
  rig.complete()
  no_new_request(rig, 2.)  # not back to preLaneChange for a second lane


def test_guidance_block_rules():
  class Carrot:
    def __init__(self, atc_type, turn_info=4, dist=150, hold=0):
      self.atcType, self.xTurnInfo, self.xDistToTurn, self.atcHoldReason = atc_type, turn_info, dist, hold

  assert atc_guidance_block(Carrot('fork right'), True) == ""
  assert atc_guidance_block(Carrot('fork right', dist=0), True) == "guidance point passed"
  assert atc_guidance_block(Carrot('fork left', turn_info=3, dist=-20), True) == "guidance point passed"
  assert atc_guidance_block(Carrot('turn right', turn_info=2, dist=-20), True) == ""  # the turn itself goes on
  assert atc_guidance_block(Carrot('fork right', turn_info=0, dist=0), True) == ""  # no item: nothing to judge
  assert atc_guidance_block(Carrot('fork right'), False) == "navigation data not current"
  assert atc_guidance_block(Carrot('turn left', turn_info=1), False) == "navigation data not current"
  assert atc_guidance_block(Carrot('fork right', hold=1), True) == "guidance distance not verified"
  assert atc_guidance_block(Carrot('fork right prepare'), False) == ""  # no request to block
  assert atc_guidance_block(Carrot('none'), False) == ""


# ───────────────────── 7-4: a new guidance item ─────────────────────

@pytest.mark.parametrize('new_item', (False, True))
def test_new_item_restarts_a_waiting_request(monkeypatch, side, new_item):
  rig = Rig(side, monkeypatch, LaneChangeDelay=10)  # 1.0 s
  rig.fork()  # the next lane is open: the fork needs the driver's torque
  rig.step(frames(2.))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  if new_item:
    # The next junction in the same direction (~200 m further than the waiting one).
    rig.route(rig.carrot.xTurnInfo, rig.route_dist + 200.)
  n = 0
  while rig.helper.lane_change_state != LCS.laneChangeStarting:
    n += 1
    assert n <= frames(2.), "did not start"
    rig.torque(1)
    rig.step()
  if new_item:
    assert n * DT_MDL >= 1.0  # its own LaneChangeDelay from the new request
  else:
    assert n <= 2


def test_opposite_item_replaces_the_waiting_request(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  waiting(rig)
  other = 'right' if side == 'left' else 'left'
  rig.route(3 if other == 'left' else 4, 300.)
  rig.fork(other)
  rig.step(3)
  assert rig.helper.atc_blinker == (1 if other == 'left' else 2)
  assert rig.helper.lane_change_direction != rig.direction
  rig.outer_lane_open = True
  rig.shift(0.)
  for _ in range(frames(2.)):
    rig.step()
    assert not (rig.helper.lane_change_state in EXECUTING and rig.helper.lane_change_direction == rig.direction)


def test_consecutive_same_direction_item_after_a_completed_change(monkeypatch, side):
  rig = Rig(side, monkeypatch, dist=300., LaneChangeDelay=10)
  start(rig)
  rig.hold_until(1.)
  rig.complete()
  # The next fork in the same direction replaces the first one.
  rig.route(rig.carrot.xTurnInfo, rig.route_dist + 250.)
  seen = []
  for _ in range(frames(0.9)):
    rig.torque(1)
    seen.append(rig.step())
  assert LCS.laneChangeStarting not in seen  # a new request: its own LaneChangeDelay
  for _ in range(frames(1.)):
    rig.torque(1)
    if rig.step() == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


# ───────────────────── a canceled item and stale guidance ─────────────────────

def test_canceled_item_stays_canceled_across_a_navigation_gap(monkeypatch, side):
  rig = bsd.cancel(Rig(side, monkeypatch, dist=340.), 'bsd')
  rig.blindspot(False)
  rig.run(2.)
  # 5 s without carrotMan: its frozen distance would look like a point 125 m away from the canceled one.
  rig.fresh = False
  rig.run(5.)
  rig.fresh = True
  for _ in range(frames(3.)):
    rig.torque(rig.toward_torque())
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0
  assert rig.helper.atc_canceled.active
