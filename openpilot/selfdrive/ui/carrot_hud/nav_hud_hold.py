"""Presentation-only tolerance for brief navigation IPC dropouts (ms-xy nav_hud_hold.h).

Never use this state for cruise, ATC, braking or route-control decisions.
"""
import math
from enum import Enum

MAX_HOLD_S = 2.0


class Decision(Enum):
  hidden = 0
  fresh = 1
  held = 2


class NavHudHold:
  def __init__(self):
    self._last_good_s = -1.0

  def update(self, now_s: float, fresh_route_sample: bool, explicit_end: bool, route_changed: bool) -> Decision:
    if not math.isfinite(now_s) or explicit_end or route_changed:
      self.reset()
      return Decision.hidden
    if fresh_route_sample:
      self._last_good_s = now_s
      return Decision.fresh
    if self._last_good_s >= 0.0 and now_s >= self._last_good_s and now_s - self._last_good_s <= MAX_HOLD_S:
      return Decision.held
    self.reset()
    return Decision.hidden

  def reset(self) -> None:
    self._last_good_s = -1.0
