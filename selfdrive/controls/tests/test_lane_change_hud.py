"""The lane-change HUD follows the start decision (modelV2.meta.laneChangeWaitReason).

During BSD the blindspot alert is shown. While LaneChangeBsd=1 keeps blocking for the 1 s BSD hold, the
"Steer ... to Start" prompt is not shown, because torque cannot start the change then. While the blind-spot
sensors of the selected side cannot report a clear lane, no prompt is shown. Normal waits are unchanged.

The prompt is shown only on frames where torque toward the change would start it (LANE_CHANGE_WAIT_NOT_READY
otherwise): during LaneChangeDelay, without a target lane, with a side object on a request that ignores torque,
and on the frame that enters preLaneChange before the start gate has run.
"""
import copy

import pytest

from cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NONE,
  LANE_CHANGE_WAIT_NOT_READY)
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
    self.prompts = []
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

  def checked_step(self, n=1):
    """Step, and check every pending frame against the same frame re-run with torque toward the change:
    a "Steer ... to Start" prompt must be a start with torque, and a refusal (BSD, NOT_READY) must not be."""
    for _ in range(n):
      before = copy.deepcopy(self.helper)
      self.step()
      h = self.helper
      if h.lane_change_state != LCS.preLaneChange:
        continue
      event = self.event()
      prompt = event in PROMPTS
      refused = h.lane_change_wait_reason in (LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_NOT_READY)
      if prompt or refused:
        assert prompt != refused, (h.lane_change_wait_reason, event)
        assert self.with_torque(before) == prompt, (h.lane_change_wait_reason, event, h.desireLog)
      self.prompts.append(prompt)
    return self.helper.lane_change_state

  def with_torque(self, before):
    """Re-run the frame just stepped from the state before it, with torque toward the change."""
    pressed, torque = self.state.steeringPressed, self.state.steeringTorque
    self.torque(1)
    try:
      before.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                    bsd_car_state_fresh=self.bsd_fresh)
    finally:
      self.state.steeringPressed, self.state.steeringTorque = pressed, torque
    return before.lane_change_state == LCS.laneChangeStarting

  def side_object(self, present=True):
    lead = self.radar.leadLeft if self.side == 'left' else self.radar.leadRight
    lead.status = present
    lead.dRel = 3.
    lead.vLead = 0.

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
@pytest.mark.parametrize('reason', (LANE_CHANGE_WAIT_NONE, LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA,
                                    LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY))
def test_pre_lane_change_event_table(direction, left_bsd, right_bsd, reason):
  raw = left_bsd if direction == LaneChangeDirection.left else right_bsd
  event = pre_lane_change_event(direction, left_bsd, right_bsd, reason)
  if raw or reason == LANE_CHANGE_WAIT_BSD:
    assert event == EventName.laneChangeBlocked
  elif reason in (LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY):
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


# ───────────── the prompt only where torque starts the change (LANE_CHANGE_WAIT_NOT_READY) ─────────────

DELAY_S = 1.0


def test_first_pending_frame_invites_nothing(monkeypatch, side):
  """The frame that enters preLaneChange has no direction yet; selfdrived used to show "Steer Right" there."""
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=1)
  rig.monitor(True)
  rig.press()
  rig.state.blinkerLever = 0
  rig.checked_step()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_direction == LaneChangeDirection.none
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NOT_READY
  assert rig.event() is None
  rig.checked_step()
  assert rig.event() == (EventName.preLaneChangeLeft if side == 'left' else EventName.preLaneChangeRight)


def test_lane_change_delay_shows_no_prompt_until_torque_can_start(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=1, LaneChangeDelay=int(DELAY_S * 10))
  rig.monitor(True)
  rig.press()
  rig.state.blinkerLever = 0
  rig.checked_step(frames(DELAY_S) - 2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NOT_READY
  assert not any(rig.prompts)
  rig.checked_step(5)
  # The delay is over: the normal prompt, and torque starts the change.
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
  assert rig.event() in PROMPTS
  rig.torque(1)
  assert rig.step() == LCS.laneChangeStarting


def test_lane_change_delay_without_torque_needed_starts_without_a_prompt(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=int(DELAY_S * 10))
  rig.monitor(True)
  rig.press()
  rig.state.blinkerLever = 0
  n = 0
  while rig.checked_step() == LCS.preLaneChange:
    n += 1
    assert n < frames(DELAY_S) + 5
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert n >= frames(DELAY_S) - 2
  assert not any(rig.prompts)


def test_no_target_lane_shows_no_prompt(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=1)
  rig.monitor(True)
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  rig.press()
  rig.state.blinkerLever = 0
  rig.checked_step(frames(1.))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NOT_READY
  assert not any(rig.prompts)
  # The lane appears: the prompt comes back and torque starts the change.
  rig.outer_lane_open = True
  rig.shift(0.)
  for _ in range(frames(1.)):
    rig.checked_step()
    if rig.event() in PROMPTS:
      break
  assert rig.event() in PROMPTS
  rig.torque(1)
  assert rig.step() == LCS.laneChangeStarting


def test_side_object_on_a_request_that_ignores_torque_shows_no_prompt(monkeypatch, side):
  """Without LaneChangeNeedTorque the driver's request waits for a clear side; torque does not start it."""
  rig = Rig(side, monkeypatch)
  rig.monitor(True)
  rig.side_object()
  rig.step(5)
  rig.press()
  rig.state.blinkerLever = 0
  rig.checked_step(frames(1.))
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NOT_READY
  assert not any(rig.prompts)
  rig.side_object(False)
  n = 0
  while rig.checked_step() == LCS.preLaneChange:
    n += 1
    assert n < frames(3.)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize('need_torque', (0, 1))
@pytest.mark.parametrize('bsd', (0, 1))
def test_prompt_matches_a_torque_start_on_every_pending_frame(monkeypatch, side, need_torque, bsd):
  """Lever and ATC requests through delay, BSD and its hold, a side object and a missing lane: checked_step
  re-runs each pending frame with torque and compares it with the prompt."""
  rig = Rig(side, monkeypatch, LaneChangeNeedTorque=need_torque, LaneChangeBsd=bsd, LaneChangeDelay=5)
  rig.monitor(True)
  rig.blindspot()
  rig.carrot.atcType = 'atc ' + side
  rig.checked_step(10)
  rig.blindspot(False)
  rig.side_object()
  rig.checked_step(frames(1.5))
  rig.side_object(False)
  rig.checked_step(frames(2.))


def test_overtake_prompt_only_once_torque_starts_it(monkeypatch):
  """The auto overtake waits for its lamp, LaneChangeDelay and a clear side before torque can start it."""
  from openpilot.selfdrive.controls.tests.test_auto_overtake import Rig as OvertakeRig, S

  rig = OvertakeRig(monkeypatch, LaneChangeNeedTorque=1, LaneChangeDelay=20)
  rig.to_signal_left()
  checked = {True: 0, False: 0}
  for _ in range(frames(4.)):
    before = copy.deepcopy(rig.helper)
    rig.step()
    h = rig.helper
    if h.lane_change_state != LCS.preLaneChange:
      continue
    prompt = pre_lane_change_event(h.lane_change_direction, rig.state.leftBlindspot, rig.state.rightBlindspot,
                                   h.lane_change_wait_reason) in PROMPTS
    pressed, torque = rig.state.steeringPressed, rig.state.steeringTorque
    rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
    before.update(rig.state, rig.model, rig.active, rig.probability, rig.carrot, rig.radar,
                  overtake_inputs_valid=rig.overtake_inputs_valid, bsd_car_state_fresh=rig.bsd_car_state_fresh)
    rig.state.steeringPressed, rig.state.steeringTorque = pressed, torque
    assert (before.lane_change_state == LCS.laneChangeStarting) == prompt
    checked[prompt] += 1
  # Both the wait for the delay (no prompt) and the wait for torque (prompt) were seen.
  assert checked[False] > 0 and checked[True] > 0
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1.
  assert rig.run_until(S.CHANGING_LEFT, 0.5)
