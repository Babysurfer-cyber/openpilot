"""AutoOvertake mode 3 (message only) through the real DesireHelper FSM.

The message comes at the same moments as the torque request of mode 2, but nothing is requested, lit, blinked or
accelerated and torque starts nothing. The driver changes lanes.
"""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE, OVERTAKE_ACCEL_IDLE
from openpilot.selfdrive.controls.tests.test_auto_overtake import LCS, WHITE_SOLID, YELLOW_SOLID, MemoryParams, Rig, frames
from openpilot.selfdrive.controls.tests.test_auto_overtake_modes import (far_left_dip, press_once, selfdrived_event,
                                                                         set_lamp, torque)
from openpilot.selfdrive.controls.tests.test_overtake_general_lane import P1, place
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.overtake_announce import OvertakeTorqueAnnouncer
from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud

EventName = log.OnroadEvent.EventName
SHOWN = {'left': 6, 'right': 7}
SIGNAL = {'left': S.SIGNAL_LEFT, 'right': S.SIGNAL_RIGHT}
MESSAGE = {'left': EventName.overtakeAdviceLeft, 'right': EventName.overtakeAdviceRight}
RETURN_WAIT_S = ln.CONFIRM_S + ovt_module.LANE1_MIN_S + 3.0


def road(monkeypatch, side, mode=3, **params):
  """A road where mode 2/3 speaks up: general lane 2 behind a slow car (left) or an empty general lane 1 (right)."""
  rig = Rig(monkeypatch, AutoOvertake=mode, **params)
  if side == 'right':
    place(rig, P1, left=YELLOW_SOLID)
    rig.lead(status=False)
    rig.state.vCruise = 100.
  return rig


def nothing_requested(rig):
  """What mode 3 must never do, on any frame."""
  assert rig.ovt.request == BLINKER_NONE and rig.ovt.lamp == BLINKER_NONE
  assert not rig.ovt.start_allowed and not rig.ovt.approval.approved and not rig.ovt.torque_approved
  assert rig.helper.atc_blinker == 0 and rig.helper.remote_blinker == 0
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_IDLE
  assert rig.helper.auto_overtake_state in (0, 6, 7)


def quiet(rig):
  nothing_requested(rig)
  assert rig.helper.cluster_lane_intent_direction == 0
  assert rig.helper.lane_change_state == LCS.off and rig.helper.desire == log.Desire.none


def shown(monkeypatch, side, **params):
  rig = road(monkeypatch, side, **params)
  for _ in range(frames(20.0)):
    rig.step()
    quiet(rig)
    if rig.helper.auto_overtake_state:
      break
  assert rig.ovt.state == SIGNAL[side] and rig.helper.auto_overtake_state == SHOWN[side]
  return rig


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_message_comes_on_the_frame_mode_2_asks_for_torque(monkeypatch, side):
  first = {}
  for mode in (2, 3):
    rig = road(monkeypatch, side, mode)
    for i in range(frames(20.0)):
      rig.step()
      if rig.ovt.awaiting_approval:
        first[mode] = i
        break
  assert first[2] == first[3]


@pytest.mark.parametrize("side", ["left", "right"])
def test_message_stays_5s_and_waits_30s(monkeypatch, side):
  rig = shown(monkeypatch, side)
  n = 1
  while rig.helper.auto_overtake_state and n < 400:
    assert selfdrived_event(rig) == MESSAGE[side]
    rig.step()
    quiet(rig)
    n += 1
  assert frames(ovt_module.APPROVAL_WAIT_MAX_S) - 1 <= n <= frames(ovt_module.APPROVAL_WAIT_MAX_S) + 2
  assert selfdrived_event(rig) is None
  gap = 0
  while not rig.helper.auto_overtake_state and gap < 1000:
    rig.step()
    quiet(rig)
    gap += 1
  assert frames(ovt_module.NO_APPROVAL_COOLDOWN_S) <= gap <= frames(ovt_module.NO_APPROVAL_COOLDOWN_S + 6.0)
  assert rig.helper.auto_overtake_state == SHOWN[side]


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("steer", ["left", "right"])
def test_torque_starts_nothing(monkeypatch, side, steer):
  rig = shown(monkeypatch, side)
  for _ in range(4):
    press_once(rig, steer)
    quiet(rig)
    rig.step(3)
    quiet(rig)
  torque(rig, steer)
  for _ in range(frames(2.0)):
    rig.step()
    quiet(rig)
  assert rig.helper.auto_overtake_state == SHOWN[side]   # small steering corrections do not hide the message


@pytest.mark.parametrize("side", ["left", "right"])
def test_bsd_and_rear_cars_end_the_message(monkeypatch, side):
  for cause in ("bsd", "rear"):
    rig = shown(monkeypatch, side)
    if cause == "bsd":
      setattr(rig.state, f"{side}Blindspot", True)
      assert selfdrived_event(rig) is None              # selfdrived's own newer blindspot reading is enough
    else:
      setattr(rig.state, f"{side}RearLongDist", 15.0)
      setattr(rig.state, f"{side}RearLatDist", 3.2)
    rig.step()
    quiet(rig)
    assert rig.helper.auto_overtake_state == 0 and selfdrived_event(rig) is None


@pytest.mark.parametrize("side", ["left", "right"])
def test_message_never_comes_with_a_car_beside_or_behind(monkeypatch, side):
  rig = road(monkeypatch, side)
  setattr(rig.state, f"{side}Blindspot", True)
  for _ in range(frames(20.0)):
    rig.step()
    quiet(rig)
    assert rig.helper.auto_overtake_state == 0


def test_solid_line_hides_the_overtake_message(monkeypatch):
  rig = shown(monkeypatch, 'left')
  rig.state.leftLaneLine = WHITE_SOLID
  rig.step(2)
  assert rig.helper.auto_overtake_state == 0
  quiet(rig)


@pytest.mark.parametrize("cause", ["brake", "lever", "lateral off", "atc off", "not highway"])
def test_driver_and_switches_end_the_message(monkeypatch, cause):
  rig = shown(monkeypatch, 'left')
  if cause == "brake":
    rig.state.brakePressed = True
  elif cause == "lever":
    rig.state.blinkerLever = 1
  elif cause == "lateral off":
    rig.active = False
  elif cause == "atc off":
    MemoryParams.values["AutoTurnControlEnabled"] = False
    rig.step(25)
  else:
    rig.state.navLinkClass = 2
  rig.step()
  nothing_requested(rig)
  assert rig.ovt.state == S.IDLE and rig.helper.auto_overtake_state == 0 and selfdrived_event(rig) is None


def own_lane_change(monkeypatch, mode):
  rig = shown(monkeypatch, 'left') if mode == 3 else Rig(monkeypatch, AutoOvertake=0)
  if mode == 0:
    rig.step(frames(10.0))
  rig.lamp_follows_request = False
  rig.state.blinkerLever = 1
  set_lamp(rig, 'left', True)
  rig.step()
  rig.state.blinkerLever = 0
  states = []
  for _ in range(frames(4.0)):
    rig.step()
    nothing_requested(rig)
    assert rig.helper.auto_overtake_state == 0
    states.append((rig.helper.lane_change_state, rig.helper.lane_change_direction, rig.helper.desire,
                   rig.helper.cluster_lane_intent_direction, rig.helper.lane_change_wait_reason))
  return states


def test_the_drivers_own_lane_change_is_unchanged(monkeypatch):
  """One-touch left while the message shows: the same FSM steps as with the feature off."""
  off, advised = own_lane_change(monkeypatch, 0), own_lane_change(monkeypatch, 3)
  assert LCS.laneChangeStarting in [s[0] for s in off]
  assert advised == off


def test_message_does_not_blink_on_a_short_lane_dropout(monkeypatch):
  rig = shown(monkeypatch, 'left')
  far_left_dip(rig)
  for _ in range(frames(1.0)):
    rig.step()
    quiet(rig)
    assert rig.helper.auto_overtake_state == 6
  rig.state.leftBlindspot = True       # a car still ends it at once during the dropout
  rig.step()
  assert rig.helper.auto_overtake_state == 0


def test_a_lane_that_stays_lost_ends_the_message(monkeypatch):
  rig = shown(monkeypatch, 'left')
  far_left_dip(rig)
  seconds = 0.
  while rig.helper.auto_overtake_state and seconds < 10.:
    rig.step()
    seconds += DT_MDL
  assert seconds <= ovt_module.APPROVAL_TRIGGER_LOST_S + 1.5 and rig.ovt.state == S.IDLE


def test_message_without_the_auto_lane_change(monkeypatch):
  """LaneChangeNeedTorque -1 (auto lane change off): modes 1 and 2 stay off, the message does not need it."""
  assert shown(monkeypatch, 'left', LaneChangeNeedTorque=-1).helper.auto_overtake_state == 6
  rig = road(monkeypatch, 'left', mode=2, LaneChangeNeedTorque=-1)
  rig.step(frames(10.0))
  assert rig.ovt.state == S.IDLE


@pytest.mark.parametrize("old,new", [(3, 1), (3, 2), (1, 3), (2, 3)])
def test_mode_change_clears_the_sequence(monkeypatch, old, new):
  rig = Rig(monkeypatch, AutoOvertake=old)
  rig.to_signal_left()
  MemoryParams.values["AutoOvertake"] = new
  rig.step(25)
  assert rig.ovt.mode == new and rig.ovt.state == S.IDLE and rig.ovt.reason == f"mode changed {old}->{new}"
  assert rig.helper.atc_blinker == 0


def test_the_message_is_silent_and_shows_no_steer_prompt():
  announcer = OvertakeTorqueAnnouncer()
  for state in (0, 6, 0, 7, 6, 7):
    assert not announcer.update(True, True, SimpleNamespace(autoOvertakeState=state))
  for state in (6, 7):
    assert auto_overtake_hud.waiting_steer_direction(state, 0) == 0 and not auto_overtake_hud.requests_torque(state)
    assert auto_overtake_hud.is_advice(state) and auto_overtake_hud.label(state)
  for event in MESSAGE.values():
    assert list(EVENTS[event]) == [ET.WARNING]          # never disengages or blocks engaging
    alert = EVENTS[event][ET.WARNING]
    assert alert.audible_alert == 0 and alert.visual_alert == 0 and alert.alert_text_1
    assert alert.alert_size != log.SelfdriveState.AlertSize.none


def test_message_event_yields_to_the_fsm_and_the_blindspot():
  from openpilot.selfdrive.selfdrived.lane_change_alert import lane_change_event
  none = log.LaneChangeDirection.none
  assert lane_change_event(LCS.off, none, 0, 6, False, True) == EventName.overtakeAdviceLeft
  assert lane_change_event(LCS.off, none, 0, 7, True, False) == EventName.overtakeAdviceRight
  assert lane_change_event(LCS.off, none, 0, 6, True, False) is None
  assert lane_change_event(LCS.off, none, 0, 7, False, True) is None
  assert lane_change_event(LCS.laneChangeStarting, log.LaneChangeDirection.left, 0, 6, False, False) == EventName.laneChange
