"""Which alert a pending lane change shows.

The alert follows the start decision desire_helper published in modelV2.meta.laneChangeWaitReason: while BSD (or its
hold) blocks the start, the blindspot alert is shown instead of the "Steer ... to Start" prompt. While the
blind-spot sensors of that side cannot report a clear lane, ATC still waits for its turn signal, or another start
condition would refuse torque (LaneChangeDelay, no target lane, side object, overtake not ready), no prompt is shown.
A raw blindspot on the selected side keeps the existing blindspot alert. Older messages without the field (0) keep the previous behavior.

AutoOvertake mode 2 waits for the driver's torque with the lane-change FSM and the turn signal off (the lamp lights
only after the approval). While it waits (modelV2.meta.autoOvertakeState 4 left / 5 right, FSM off) the alert is the
one of a pending lane change in that direction, so the "Steer ... to Start" prompt is shown as before.

AutoOvertake mode 3 only tells the driver that an overtake (6) or a return (7) is possible: its own message, never a
"Steer ..." prompt, because torque starts nothing in that mode.
"""
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NONE, LANE_CHANGE_WAIT_NOT_READY)

EventName = log.OnroadEvent.EventName
LaneChangeDirection = log.LaneChangeDirection
LaneChangeState = log.LaneChangeState

# modelV2.meta.autoOvertakeState of a mode 2 request waiting for the driver's torque
OVERTAKE_TORQUE_REQUEST = {4: LaneChangeDirection.left, 5: LaneChangeDirection.right}
OVERTAKE_ADVICE_LEFT, OVERTAKE_ADVICE_RIGHT = 6, 7   # mode 3: message only


def pre_lane_change_event(direction, left_blindspot: bool, right_blindspot: bool, wait_reason: int):
  """Event for meta.laneChangeState == preLaneChange, or None when nothing may be shown."""
  raw_bsd = ((left_blindspot and direction == LaneChangeDirection.left) or
             (right_blindspot and direction == LaneChangeDirection.right))
  if raw_bsd or wait_reason == LANE_CHANGE_WAIT_BSD:
    return EventName.laneChangeBlocked
  if wait_reason in (LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY):
    return None
  return EventName.preLaneChangeLeft if direction == LaneChangeDirection.left else EventName.preLaneChangeRight


def overtake_request_event(overtake_state, left_blindspot: bool, right_blindspot: bool):
  """Event for an AutoOvertake mode 2 request waiting for torque (autoOvertakeState 4/5) while the FSM is off: the
  pending lane change's event for that direction (preLaneChangeLeft/Right, or the blindspot alert). The message of
  mode 3 (6/7) unless that side's blindspot is on. None otherwise."""
  try:
    state = int(getattr(overtake_state, "raw", overtake_state))
  except (TypeError, ValueError):
    return None
  if state == OVERTAKE_ADVICE_LEFT:
    return None if left_blindspot else EventName.overtakeAdviceLeft
  if state == OVERTAKE_ADVICE_RIGHT:
    return None if right_blindspot else EventName.overtakeAdviceRight
  direction = OVERTAKE_TORQUE_REQUEST.get(state)
  if direction is None:
    return None
  return pre_lane_change_event(direction, left_blindspot, right_blindspot, LANE_CHANGE_WAIT_NONE)


def lane_change_event(lane_change_state, direction, wait_reason: int, overtake_state, left_blindspot: bool,
                      right_blindspot: bool):
  """The lane-change alert selfdrived adds for one modelV2.meta (None: none)."""
  if lane_change_state == LaneChangeState.preLaneChange:
    return pre_lane_change_event(direction, left_blindspot, right_blindspot, wait_reason)
  if lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
    return EventName.laneChange
  if lane_change_state == LaneChangeState.off:
    return overtake_request_event(overtake_state, left_blindspot, right_blindspot)
  return None
