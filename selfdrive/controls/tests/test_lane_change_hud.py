"""The lane-change HUD follows the start decision (modelV2.meta.laneChangeWaitReason).

During BSD the blindspot alert is shown. While LaneChangeBsd=1 keeps blocking for the 1 s BSD hold, the
"Steer ... to Start" prompt is not shown, because torque cannot start the change then. While the blind-spot
sensors of the selected side cannot report a clear lane, no prompt is shown. Normal waits are unchanged.
"""
import pytest

from cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_NONE)
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames
from openpilot.selfdrive.selfdrived.lane_change_alert import pre_lane_change_event

EventName = log.OnroadEvent.EventName
LaneChangeDirection = log.LaneChangeDirection
EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
PROMPTS = (EventName.preLaneChangeLeft, EventName.preLaneChangeRight)
BSD_HOLD_S = 1.0


class Rig(base.Rig):
  def __init__(self, side, monkeypatch, **params):
    params.setdefault('LaneChangeBsd', 1)
    params.setdefault('LaneChangeNeedTorque', 0)
    super().__init__(side, monkeypatch, **params)

  def monitor(self, valid=True):
    self.state.bsdDataMonitorAvailable = True
    for side in ('left', 'right'):
      setattr(self.state, side + 'BsdStockValid', valid)
      setattr(self.state, side + 'BsdCornerValid', valid)

  def atc(self):
    """An ATC request with the next lane already there: it waits in preLaneChange while blocked."""
    self.carrot.atcType = 'atc ' + self.side
    self.step(10)

  def event(self):
    """The alert selfdrived shows for this frame (None: no alert)."""
    h = self.helper
    if h.lane_change_state == LCS.preLaneChange:
      return pre_lane_change_event(h.lane_change_direction, self.state.leftBlindspot, self.state.rightBlindspot,
                                   h.lane_change_wait_reason)
    return EventName.laneChange if h.lane_change_state in EXECUTING else None


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


def test_bsd_and_its_hold_show_the_blindspot_alert(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.blindspot()
  rig.atc()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.event() == EventName.laneChangeBlocked
  rig.blindspot(False)
  rig.step()
  # The hold still refuses a start, torque included: no torque invitation.
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_BSD
  assert rig.event() == EventName.laneChangeBlocked
  rig.step(frames(BSD_HOLD_S))
  if side == 'left':  # ATC left waits for torque: the normal prompt is back
    assert rig.helper.lane_change_state == LCS.preLaneChange
    assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
    assert rig.event() == EventName.preLaneChangeLeft


def test_setting_zero_keeps_the_prompt_during_the_hold(monkeypatch, side):
  """LaneChangeBsd=0 allows torque to override BSD, so the prompt during the hold is still correct."""
  rig = Rig(side, monkeypatch, LaneChangeBsd=0)
  rig.blindspot()
  rig.atc()
  rig.blindspot(False)
  rig.step()
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
  assert rig.event() in PROMPTS


def test_prompt_is_never_shown_while_the_gate_refuses_torque(monkeypatch, side):
  """Every frame that shows "Steer ... to Start" must accept a start with torque (LaneChangeBsd=1)."""
  rig = Rig(side, monkeypatch)
  rig.blindspot()
  rig.atc()
  for n in range(frames(4.)):
    if n == frames(1.):
      rig.blindspot(False)
    state = rig.step()
    if state == LCS.laneChangeStarting:  # started by itself once BSD and the hold cleared
      assert n >= frames(1. + BSD_HOLD_S) - 1
      return
    if state == LCS.preLaneChange and rig.event() in PROMPTS:
      assert n >= frames(1. + BSD_HOLD_S) - 1
      rig.torque(1)
      assert rig.step() == LCS.laneChangeStarting
      return
  raise AssertionError("no start after BSD and the hold cleared")


@pytest.mark.parametrize('loss', ('invalid', 'stale'))
def test_missing_bsd_data_shows_no_prompt(monkeypatch, side, loss):
  rig = Rig(side, monkeypatch)
  rig.monitor(loss != 'invalid')
  rig.bsd_fresh = loss != 'stale'
  rig.atc()
  rig.torque(1)
  for _ in range(frames(2.)):
    assert rig.step() == LCS.preLaneChange
    assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_BSD_DATA
    assert rig.event() is None
  rig.torque(0)
  # Recovery: the normal decision and HUD are back.
  rig.monitor(True)
  rig.bsd_fresh = True
  rig.step()
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE


def test_missing_data_with_a_car_in_the_blindspot_shows_the_blindspot_alert(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.monitor(False)
  rig.blindspot()
  rig.atc()
  assert rig.event() == EventName.laneChangeBlocked


def test_driver_request_without_bsd_data_shows_no_prompt(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=1)
  rig.monitor(False)
  rig.tap()
  rig.step()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_BSD_DATA
  assert rig.event() is None


def test_normal_wait_is_unchanged(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=1)
  rig.monitor(True)
  rig.tap()
  rig.step()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
  assert rig.event() == (EventName.preLaneChangeLeft if side == 'left' else EventName.preLaneChangeRight)


def test_wait_reason_is_only_for_pending_requests(monkeypatch, side):
  rig = base.start(Rig(side, monkeypatch), 'atc_type')
  rig.monitor(False)
  rig.blindspot()
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
  assert rig.event() == EventName.laneChange


@pytest.mark.parametrize('direction', (LaneChangeDirection.left, LaneChangeDirection.right))
@pytest.mark.parametrize('left_bsd,right_bsd', ((False, False), (True, False), (False, True)))
@pytest.mark.parametrize('reason', (LANE_CHANGE_WAIT_NONE, LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA))
def test_pre_lane_change_event_table(direction, left_bsd, right_bsd, reason):
  raw = left_bsd if direction == LaneChangeDirection.left else right_bsd
  event = pre_lane_change_event(direction, left_bsd, right_bsd, reason)
  if raw or reason == LANE_CHANGE_WAIT_BSD:
    assert event == EventName.laneChangeBlocked
  elif reason == LANE_CHANGE_WAIT_BSD_DATA:
    assert event is None
  else:
    assert event == (EventName.preLaneChangeLeft if direction == LaneChangeDirection.left
                     else EventName.preLaneChangeRight)


def test_old_messages_without_a_wait_reason_keep_the_previous_alerts():
  meta = log.ModelDataV2.new_message().meta
  assert meta.laneChangeWaitReason == LANE_CHANGE_WAIT_NONE
  assert pre_lane_change_event(LaneChangeDirection.left, False, False, 0) == EventName.preLaneChangeLeft
  assert pre_lane_change_event(LaneChangeDirection.none, False, False, 0) == EventName.preLaneChangeRight


def test_wait_reason_survives_wire_serialization():
  msg = log.Event.new_message()
  msg.init('modelV2').meta.laneChangeWaitReason = LANE_CHANGE_WAIT_BSD_DATA
  with log.Event.from_bytes(msg.to_bytes()) as decoded:
    assert decoded.modelV2.meta.laneChangeWaitReason == LANE_CHANGE_WAIT_BSD_DATA
