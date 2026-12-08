"""Which alert a pending lane change shows.

The alert follows the start decision desire_helper published in modelV2.meta.laneChangeWaitReason: while BSD (or its
hold) blocks the start, the blindspot alert is shown instead of the "Steer ... to Start" prompt. While the
blind-spot sensors of that side cannot report a clear lane, ATC still waits for its turn signal, or another start
condition would refuse torque (LaneChangeDelay, no target lane, side object, overtake not ready), no prompt is shown.
A raw blindspot on the selected side keeps the existing blindspot alert. Older messages without the field (0) keep the previous behavior.
"""
from cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY)

EventName = log.OnroadEvent.EventName
LaneChangeDirection = log.LaneChangeDirection


def pre_lane_change_event(direction, left_blindspot: bool, right_blindspot: bool, wait_reason: int):
  """Event for meta.laneChangeState == preLaneChange, or None when nothing may be shown."""
  raw_bsd = ((left_blindspot and direction == LaneChangeDirection.left) or
             (right_blindspot and direction == LaneChangeDirection.right))
  if raw_bsd or wait_reason == LANE_CHANGE_WAIT_BSD:
    return EventName.laneChangeBlocked
  if wait_reason in (LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY):
    return None
  return EventName.preLaneChangeLeft if direction == LaneChangeDirection.left else EventName.preLaneChangeRight
