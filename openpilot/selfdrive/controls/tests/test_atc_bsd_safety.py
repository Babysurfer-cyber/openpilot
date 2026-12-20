"""ATC lane changes and BSD: start gates and canceled-request reactivation.

LaneChangeBsd=1 (the configured value) means BSD and its 1 s hold can never be overridden by steering torque,
on every path that can start an ATC lane change. A request canceled before crossing (BSD, BSD data loss or the
driver's opposite torque) must not start again for the same guidance item because the cancel condition cleared
or carrot_serv changed its atcType string.

Stock (BLINDSPOTS_REAR_CORNERS) and supplemental (ADRV corner radar) detection both arrive as
carState.left/rightBlindspot; each source on its own is covered in opendbc's hyundai test_blindspot.py
(test_stock_warning_cannot_be_cleared_by_supplement, test_real_ev6_carstate_update_runs_bsd_after_startup_discovery,
test_camera_only_oem_bsm_is_detected).
"""
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import (
  ATC_ITEM_MAX_TRAVEL_M, ATC_ITEM_PASSED_M, NO_ITEM, AtcItem, CanceledAtcRequest, atc_item, same_item)
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

LaneChangeDirection = log.LaneChangeDirection
EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
BSD_HOLD_S = 1.0
CANCEL_REASONS = {
  'bsd': "BSD: lane change cancelled before crossing",  # codespell:ignore cancelled
  'data_lost': "ATC BSD data lost before crossing",
}


class Rig(base.Rig):
  """The guidance point gets closer as the car drives, like carrot_serv's xDistToTurn."""

  def __init__(self, side, monkeypatch, dist=340., **params):
    params.setdefault('LaneChangeBsd', 1)
    params.setdefault('LaneChangeNeedTorque', 0)
    super().__init__(side, monkeypatch, **params)
    self.route(3 if side == 'left' else 4, dist)

  def route(self, turn_info, dist):
    self.carrot.xTurnInfo = turn_info
    self.route_dist = float(dist)
    self.carrot.xDistToTurn = int(round(dist))

  def monitor(self, valid=True):
    self.state.bsdDataMonitorAvailable = True
    for side in ('left', 'right'):
      setattr(self.state, side + 'BsdStockValid', valid)
      setattr(self.state, side + 'BsdCornerValid', valid)

  def step(self, n=1):
    for _ in range(n):
      if hasattr(self, 'route_dist') and self.carrot.xTurnInfo > 0:
        self.route_dist -= self.state.vEgo * DT_MDL
        self.carrot.xDistToTurn = int(round(self.route_dist))
      super().step()
    return self.helper.lane_change_state

  @property
  def direction(self):
    return LaneChangeDirection.left if self.side == 'left' else LaneChangeDirection.right

  def run(self, seconds, torque=0):
    """Step with the given torque; return the set of states seen."""
    seen = set()
    for _ in range(frames(seconds)):
      self.torque(torque)
      seen.add(self.step())
    self.torque(0)
    return seen


def atc_type(rig, suffix=''):
  rig.carrot.atcType = f"atc {rig.side}{suffix}"


def pending(rig, path):
  """Bring an ATC request to preLaneChange on the given start path without starting it (BSD already on)."""
  if path == 'new_lane':
    rig.outer_lane_open = False
    rig.shift(0.)
    rig.step(30)
    atc_type(rig)
    rig.step(10)
    rig.outer_lane_open = True
    rig.shift(0.)
  elif path == 'open_lane':
    atc_type(rig)  # the next lane is already there
    rig.step(10)
  elif path == 'atc_command':
    # A LANECHANGE command is a 0.2 s pulse: a refused one is over, it does not wait.
    rig.carrot.carrotCmd = 'LANECHANGE'
    rig.carrot.carrotArg = rig.side.upper()
    rig.carrot.carrotCmdIndex += 1
    rig.step()
  elif path == 'dashed':
    rig.solid(21)
    rig.step(30)
    atc_type(rig)
    rig.step(10)
    rig.solid(0)  # solid -> dashed: lane_line_info_edge_detect
  elif path == 'solid_torque':
    rig.solid(21)  # LaneLineCheck=2: solid_line_blocked path, normally released by torque
    rig.step(30)
    atc_type(rig)
    rig.step(10)
  elif path == 'driver_atc':
    atc_type(rig)
    rig.step(10)
    rig.tap()
  else:
    raise ValueError(path)


PATHS = ('new_lane', 'open_lane', 'atc_command', 'dashed', 'solid_torque', 'driver_atc')


def make(side, monkeypatch, path, **params):
  if path == 'solid_torque':
    params.setdefault('LaneLineCheck', 2)
  return Rig(side, monkeypatch, **params)


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def start_atc(rig):
  """Start an ATC-type lane change (left needs the driver's torque, as before)."""
  pending(rig, 'new_lane')
  for _ in range(frames(1.)):
    rig.torque(1 if rig.side == 'left' else 0)
    if rig.step() == LCS.laneChangeStarting:
      break
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.lane_change_atc_request
  return rig


def cancel(rig, how):
  start_atc(rig)
  rig.hold_until(1.0)
  if how == 'bsd':
    rig.blindspot()
  elif how == 'data_lost':
    rig.monitor(True)  # the monitor was valid at the start; it is lost now
    rig.bsd_fresh = False
  elif how == 'torque':
    rig.torque(-1)
  assert rig.step() == LCS.off
  if how in CANCEL_REASONS:
    assert rig.helper.desireLog == CANCEL_REASONS[how]
  rig.torque(0)
  assert rig.helper.atc_canceled.active
  return rig


def clear(rig, how):
  if how == 'bsd':
    rig.blindspot(False)
  elif how == 'data_lost':
    rig.bsd_fresh = True


# ───────────────────── 4-1: one BSD rule on every ATC start path ─────────────────────

@pytest.mark.parametrize('path', PATHS)
@pytest.mark.parametrize('torque', (0, 1))
def test_bsd_with_setting_one_blocks_every_atc_start_path(monkeypatch, side, path, torque):
  rig = make(side, monkeypatch, path)
  rig.blindspot()
  pending(rig, path)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert not rig.run(3., torque) & set(EXECUTING)
  # BSD clears: the existing 1 s hold keeps blocking, torque included.
  rig.blindspot(False)
  assert not rig.run(BSD_HOLD_S - 0.1, torque) & set(EXECUTING)


@pytest.mark.parametrize('path', ('new_lane', 'open_lane', 'atc_command', 'dashed'))
def test_setting_zero_keeps_its_torque_override(monkeypatch, side, path):
  """Regression: LaneChangeBsd=0 still allows the driver's torque to override BSD (setting semantics unchanged)."""
  rig = make(side, monkeypatch, path, LaneChangeBsd=0)
  rig.blindspot()
  pending(rig, path)
  assert LCS.laneChangeStarting in rig.run(1., torque=1)


@pytest.mark.parametrize('torque', (0, 1))
def test_dashed_transition_and_torque_together_during_bsd(monkeypatch, side, torque):
  rig = Rig(side, monkeypatch)
  rig.solid(21)
  rig.step(30)
  atc_type(rig)
  rig.step(10)
  rig.blindspot()
  rig.torque(torque)
  rig.solid(0)  # edge_detect and torque on the same frame
  assert rig.step() == LCS.preLaneChange
  assert not rig.run(2., torque) & set(EXECUTING)


def test_bsd_on_the_frame_the_next_lane_appears(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  atc_type(rig)
  rig.step(10)
  rig.outer_lane_open = True
  rig.shift(0.)
  rig.blindspot()
  assert not rig.run(1., torque=1) & set(EXECUTING)


@pytest.mark.parametrize('path', ('new_lane', 'open_lane'))
def test_bsd_release_waits_for_the_hold_then_starts_with_full_checks(monkeypatch, side, path):
  rig = make(side, monkeypatch, path)
  rig.blindspot()
  pending(rig, path)
  rig.run(1.)
  rig.blindspot(False)
  left_torque = 1 if side == 'left' else 0  # ATC left keeps needing torque
  first_start = None
  for n in range(frames(2.)):
    rig.torque(left_torque)
    if rig.step() == LCS.laneChangeStarting:
      first_start = n * DT_MDL
      break
  assert first_start is not None and first_start >= BSD_HOLD_S - DT_MDL


def test_side_object_still_blocks_after_bsd_release(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.blindspot()
  pending(rig, 'open_lane')
  rig.blindspot(False)
  lead = rig.radar.leadLeft if side == 'left' else rig.radar.leadRight
  lead.status, lead.dRel, lead.vLead = True, 5., 0.
  assert not rig.run(3., torque=1) & set(EXECUTING)


# ───────────────────── BSD before / after crossing ─────────────────────

def test_bsd_before_crossing_cancels_even_with_torque_toward_the_change(monkeypatch, side):
  rig = start_atc(Rig(side, monkeypatch))
  rig.hold_until(1.0)
  rig.blindspot()
  rig.torque(1)
  assert rig.step() == LCS.off
  assert rig.helper.desireLog == CANCEL_REASONS['bsd']


def test_bsd_after_crossing_finishes_without_forced_return(monkeypatch, side):
  rig = start_atc(Rig(side, monkeypatch))
  for n in range(1, 30):
    rig.shift(rig.toward * .1 * n)
    assert rig.step() == LCS.laneChangeStarting
  rig.blindspot()
  rig.step(frames(1.))
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.desire in base.LANE_CHANGE_DESIRES


# ───────────────────── 4-2: BSD data missing is not "no BSD" ─────────────────────

@pytest.mark.parametrize('loss', ('invalid', 'stale'))
def test_missing_bsd_data_keeps_atc_waiting_and_recovers_with_full_checks(monkeypatch, side, loss):
  rig = Rig(side, monkeypatch)
  rig.monitor(loss != 'invalid')
  if loss == 'stale':
    rig.bsd_fresh = False
  pending(rig, 'open_lane')
  assert not rig.run(2., torque=1) & set(EXECUTING)
  assert rig.helper.desireLog == f"ATC: {side} BSD data unavailable"
  # Recovery with a car next to us still waits for BSD and its hold.
  rig.monitor(True)
  rig.bsd_fresh = True
  rig.blindspot()
  assert not rig.run(1., torque=1) & set(EXECUTING)
  rig.blindspot(False)
  assert not rig.run(BSD_HOLD_S - 0.1, torque=1) & set(EXECUTING)
  assert LCS.laneChangeStarting in rig.run(1., torque=1 if side == 'left' else 0)


def test_non_monitored_car_is_unchanged(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.bsd_fresh = False  # no EV6 monitor: freshness is not evaluated, as before
  pending(rig, 'new_lane')
  assert LCS.laneChangeStarting in rig.run(1., torque=1 if side == 'left' else 0)


# ───────────────────── 4-3: no reactivation of a canceled request ─────────────────────

FLICKERS = ('none', 'prepare', 'turn', 'dropout', 'canceled')


def flicker(rig, kind):
  if kind == 'prepare':
    atc_type(rig, ' prepare')
    rig.step(3)
    atc_type(rig)
  elif kind == 'turn':
    rig.carrot.atcType = f"turn {rig.side}"
  elif kind == 'dropout':
    turn_info = rig.carrot.xTurnInfo
    rig.carrot.atcType, rig.carrot.xTurnInfo = '', -1
    rig.step(5)
    rig.carrot.xTurnInfo = turn_info
    atc_type(rig)
  elif kind == 'canceled':
    atc_type(rig, ' canceled')
    rig.step(3)
    atc_type(rig)


@pytest.mark.parametrize('how', ('bsd', 'data_lost', 'torque'))
@pytest.mark.parametrize('kind', FLICKERS)
def test_canceled_atc_does_not_restart_for_the_same_guidance_item(monkeypatch, side, how, kind):
  rig = cancel(Rig(side, monkeypatch), how)
  rig.run(1.)
  clear(rig, how)
  rig.run(2.)  # past the BSD hold: everything is clear again
  flicker(rig, kind)
  for _ in range(frames(4.)):
    rig.torque(1 if side == 'left' else 0)
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0
  assert rig.helper.atc_canceled.active


def test_a_different_guidance_item_is_a_new_request(monkeypatch, side):
  rig = cancel(Rig(side, monkeypatch), 'bsd')
  rig.blindspot(False)
  rig.run(2.)
  rig.carrot.atcType = ''
  rig.step(5)
  rig.route(rig.carrot.xTurnInfo, 330.)  # the next junction, ~300 m further on
  rig.step()
  assert not rig.helper.atc_canceled.active
  atc_type(rig)
  assert LCS.preLaneChange in rig.run(1., torque=1 if side == 'left' else 0)


def test_a_new_lanechange_command_is_a_new_request(monkeypatch, side):
  rig = cancel(Rig(side, monkeypatch), 'bsd')
  rig.blindspot(False)
  rig.run(2.)
  rig.carrot.carrotCmd = 'LANECHANGE'
  rig.carrot.carrotArg = side.upper()
  rig.carrot.carrotCmdIndex += 1
  # "atc left" is still announced, so the left command keeps needing torque (existing policy).
  assert LCS.laneChangeStarting in rig.run(1., torque=1 if side == 'left' else 0)


def test_new_driver_request_after_cancel_follows_the_driver_path(monkeypatch, side):
  rig = cancel(Rig(side, monkeypatch), 'bsd')
  rig.run(1.)
  # Still in BSD: the driver's own request waits too (LaneChangeBsd=1).
  rig.tap()
  assert not rig.run(1., torque=1) & set(EXECUTING)
  rig.blindspot(False)
  assert LCS.laneChangeStarting in rig.run(2.)
  assert not rig.helper.lane_change_atc_request


def test_opposite_lever_does_not_release_the_canceled_side(monkeypatch, side):
  rig = cancel(Rig(side, monkeypatch), 'bsd')
  rig.blindspot(False)
  rig.run(2.)
  other = 'right' if side == 'left' else 'left'
  count = other + 'BlinkerStalkCount'
  setattr(rig.state, count, getattr(rig.state, count) + 1)
  setattr(rig.state, other + 'Blinker', True)
  setattr(rig.state, other + 'BlinkerLampRaw', True)
  rig.state.blinkerLever = 1
  rig.step()
  rig.state.blinkerLever = 0
  rig.step(frames(2.))
  setattr(rig.state, other + 'Blinker', False)
  setattr(rig.state, other + 'BlinkerLampRaw', False)
  rig.run(2.)
  assert rig.helper.atc_canceled.active
  assert rig.helper.atc_canceled.direction == rig.direction
  for _ in range(frames(2.)):
    rig.torque(1 if side == 'left' else 0)
    assert rig.step() not in EXECUTING or not rig.helper.lane_change_atc_request


def test_passed_guidance_item_expires_the_record(monkeypatch, side):
  rig = cancel(Rig(side, monkeypatch, dist=200.), 'bsd')
  rig.blindspot(False)
  # Drive past the point + 50 m.
  while rig.route_dist > -ATC_ITEM_PASSED_M - 5.:
    rig.step()
  assert not rig.helper.atc_canceled.active


# ───────────────────── guidance item identity (unit) ─────────────────────

class Carrot:
  def __init__(self, turn_info, dist):
    self.xTurnInfo, self.xDistToTurn = turn_info, dist


@pytest.mark.parametrize('turn_info,dist,expected', [
  (-1, 300, AtcItem(-1, None)), (0, 300, AtcItem(0, None)),
  (4, 300, AtcItem(4, 1300.)), (4, -50, AtcItem(4, 950.)),
  (4, -51, AtcItem(4, None)), (4, float('nan'), AtcItem(4, None)), (4, 2e6, AtcItem(4, None)),
])
def test_atc_item_anchor(turn_info, dist, expected):
  assert atc_item(Carrot(turn_info, dist), 1000.) == expected


def test_atc_item_with_unreadable_fields_is_no_item():
  assert atc_item(Carrot('x', 300), 0.) == NO_ITEM


def test_same_item_tolerates_distance_corrections_only():
  a = AtcItem(4, 1000.)
  assert same_item(a, AtcItem(4, 1090.))
  assert not same_item(a, AtcItem(4, 1150.))
  assert not same_item(a, AtcItem(3, 1000.))
  assert not same_item(a, AtcItem(4, None))


def test_record_expiry():
  rec = CanceledAtcRequest()
  rec.record(AtcItem(4, 1000.), LaneChangeDirection.right, 700., 'bsd')
  assert rec.update(AtcItem(4, 1010.), 800.)        # the same item, corrected
  assert not rec.update(AtcItem(-1, None), 900.)    # guidance gone: nothing to suppress, record kept
  assert rec.active
  assert not rec.update(AtcItem(4, 1000.), 1000. + ATC_ITEM_PASSED_M + 1)  # passed
  assert not rec.active
  rec.record(AtcItem(4, None), LaneChangeDirection.right, 0., 'bsd')
  assert rec.update(AtcItem(4, None), ATC_ITEM_MAX_TRAVEL_M - 1)
  assert not rec.update(AtcItem(4, None), ATC_ITEM_MAX_TRAVEL_M + 1)  # travel limit without an anchor
  rec.record(AtcItem(4, 1000.), LaneChangeDirection.right, 0., 'bsd')
  rec.driver_asked(LaneChangeDirection.left)
  assert rec.active
  rec.driver_asked(LaneChangeDirection.right)
  assert not rec.active


# ───────────────────── carrot_serv's fork cancel (" canceled" atcType) ─────────────────────

@pytest.mark.parametrize('path', ('new_lane', 'open_lane'))
def test_fork_canceled_in_carrot_serv_drops_the_lamp_and_the_request(monkeypatch, side, path):
  """The driver's torque against the fork inside the ATC window pauses the item in carrot_serv ("fork <side>
  canceled", its ATC deceleration is released too): no ATC lamp and no lane change request while it lasts."""
  rig = make(side, monkeypatch, path)
  rig.blindspot()  # keep the request waiting in preLaneChange
  pending(rig, path)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.carrot.atcType = f"fork {side} canceled"
  rig.blindspot(False)
  rig.run(BSD_HOLD_S + 0.5)
  for _ in range(frames(3.)):
    rig.torque(1 if side == 'left' else 0)
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0


# ───────────── the turn after a BSD-canceled lane change: its turn signal only (log 00000dbd) ─────────────
# 06:31 "atc right" -> ATC lane change -> BSD cancel before crossing -> 06:41.7 "turn right" of the same guidance
# item: the item's cancel suppressed the turn signal too. The lane change stays canceled; the turn signal is judged
# on its own and never brings back a lane change or a turn desire.

class LampRig(Rig):
  """The car lights what DesireHelper asks for (steady, debounced like carState) unless the driver or hazard leads."""

  def __init__(self, side, monkeypatch, **params):
    self.hazard = False
    self.driver_lamp = None  # 'left' / 'right': the stock lever's own lamp
    super().__init__(side, monkeypatch, lamp_monitor=True, **params)
    self.route(1 if side == 'left' else 2, 340.)  # a turn item: "atc <side>" first, then "turn <side>"

  def step(self, n=1):
    for _ in range(n):
      atc = self.helper.atc_blinker
      left = self.hazard or (atc == 1 and not self.driver_lamp) or self.driver_lamp == 'left'
      right = self.hazard or (atc == 2 and not self.driver_lamp) or self.driver_lamp == 'right'
      self.state.leftBlinker = self.state.leftBlinkerLampRaw = left
      self.state.rightBlinker = self.state.rightBlinkerLampRaw = right
      super().step()
    return self.helper.lane_change_state


def own_side(rig):
  return 1 if rig.side == 'left' else 2


def canceled_then_turn(monkeypatch, side, how='bsd', **params):
  rig = cancel(LampRig(side, monkeypatch, **params), how)
  rig.run(1.)
  clear(rig, how)
  rig.run(2.)
  assert rig.helper.atc_blinker == 0, "the canceled lane change shows no lamp"
  rig.carrot.atcType = f"turn {side}"
  return rig


@pytest.mark.parametrize('how', ('bsd', 'data_lost'))
def test_turn_after_bsd_cancel_gets_its_turn_signal_only(monkeypatch, side, how):
  rig = canceled_then_turn(monkeypatch, side, how)
  lit = []
  for _ in range(frames(4.)):
    rig.torque(1 if side == 'left' else 0)  # even with torque toward the side: no lane change comes back
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none and rig.helper.turn_direction == 0
    lit.append(rig.helper.atc_blinker)
  assert lit[-1] == own_side(rig) and lit.count(own_side(rig)) >= frames(3.5)
  assert rig.helper.atc_canceled.active, "the lane change stays canceled"
  assert any("signal only" in entry[2] for entry in rig.trace)


def test_turn_signal_ends_with_the_guidance(monkeypatch, side):
  rig = canceled_then_turn(monkeypatch, side)
  rig.run(1.)
  assert rig.helper.atc_blinker == own_side(rig)
  rig.carrot.atcType, rig.carrot.xTurnInfo = 'none', -1
  rig.run(1.)
  assert rig.helper.atc_blinker == 0


def test_driver_cancel_keeps_the_whole_item_canceled(monkeypatch, side):
  """The driver's opposite torque canceled it: the driver keeps priority, no automatic turn signal for that item."""
  rig = canceled_then_turn(monkeypatch, side, 'torque')
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0


def test_turn_signal_held_without_lamp_feedback(monkeypatch, side):
  rig = canceled_then_turn(monkeypatch, side)
  rig.state.blinkerLampFeedbackValid = False
  rig.run(2.)
  assert rig.helper.atc_blinker == 0
  assert any("lamp feedback invalid" in entry[2] for entry in rig.trace)


def test_turn_signal_held_with_hazard(monkeypatch, side):
  rig = canceled_then_turn(monkeypatch, side)
  rig.hazard = True
  rig.run(2.)
  assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off


@pytest.mark.parametrize('level', (1, 2), ids=('one_touch', 'full_lever'))
def test_driver_opposite_lever_takes_over_the_turn_signal(monkeypatch, side, level):
  rig = canceled_then_turn(monkeypatch, side)
  rig.run(1.)
  assert rig.helper.atc_blinker == own_side(rig)
  other = 'right' if side == 'left' else 'left'
  rig.driver_lamp = other
  rig.state.blinkerLever = level
  count = other + 'BlinkerStalkCount'
  setattr(rig.state, count, (getattr(rig.state, count) + 1) % 256)
  rig.run(1.)
  assert rig.helper.atc_blinker == 0, "the driver's lever leads"
  assert rig.helper.lane_change_state != LCS.laneChangeStarting or rig.helper.lane_change_direction != rig.direction


def test_bsd_cancel_without_a_turn_stays_dark(monkeypatch, side):
  """"atc <side>" again (prepare flicker, dropout) is the canceled lane change itself: no lamp, no request."""
  rig = canceled_then_turn(monkeypatch, side)
  atc_type(rig)
  for _ in range(frames(3.)):
    rig.torque(1 if side == 'left' else 0)
    assert rig.step() == LCS.off
    assert rig.helper.atc_blinker == 0


def test_canceled_record_knows_a_bsd_cancel():
  rec = CanceledAtcRequest()
  assert not rec.bsd
  rec.record(AtcItem(2, 100.), LaneChangeDirection.right, 0., CANCEL_REASONS['bsd'])
  assert rec.bsd
  rec.record(AtcItem(2, 100.), LaneChangeDirection.right, 0., CANCEL_REASONS['data_lost'])
  assert rec.bsd
  rec.record(AtcItem(2, 100.), LaneChangeDirection.right, 0., "Driver steering canceled the ATC lane change")
  assert not rec.bsd
