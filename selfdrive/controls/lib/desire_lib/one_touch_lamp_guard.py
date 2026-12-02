"""Fail-closed physical-lamp evidence for a pending one-touch lane change.

A Hyundai hold bit can *extend* an active factory flash sequence, not start
another sequence after the three factory flashes have expired. Do not start a
lane change after the third raw falling edge until a fourth flash is observed.
This only gates pending, released physical one-touch requests on vehicles that
publish fresh raw lamp feedback. It never generates turn-signal CAN messages.
"""

from __future__ import annotations

from dataclasses import dataclass
import math


RAW_FEEDBACK_TIMEOUT_S = 0.25
NEXT_FLASH_TIMEOUT_S = 0.55
MAX_PHASE_S = 1.2
MAX_SESSION_S = 6.0
STOCK_FLASHES = 3
TOTAL_FLASHES = 5


@dataclass
class OneTouchLampGuard:
  direction: int = 0
  monitoring: bool = False
  expired: bool = False
  seen_on: bool = False
  last_on: bool = False
  rises: int = 0
  falls: int = 0
  elapsed_s: float = 0.0
  invalid_s: float = 0.0
  phase_s: float = 0.0

  def reset(self) -> None:
    self.__dict__.update(type(self)().__dict__)

  def begin(self, direction: int, *, monitor_available: bool) -> None:
    self.reset()
    if direction in (1, 2):
      self.direction = direction
      self.monitoring = bool(monitor_available)

  @property
  def waiting_for_fourth_flash(self) -> bool:
    return bool(self.monitoring and not self.expired
                and self.falls >= STOCK_FLASHES and self.rises == STOCK_FLASHES)

  @property
  def start_allowed(self) -> bool:
    return bool(not self.monitoring or
                (self.seen_on and not self.expired and not self.waiting_for_fourth_flash))

  def update(self, dt: float, *, feedback_valid: bool, left_on: bool, right_on: bool) -> None:
    if not self.monitoring or self.expired:
      return
    if not 0.0 < dt <= RAW_FEEDBACK_TIMEOUT_S:
      self.expired = True
      return
    self.elapsed_s += dt
    if self.elapsed_s >= MAX_SESSION_S:
      self.expired = True
      return
    # Simultaneous lamp feedback is an ambiguous direction, not a transient dropout.
    if left_on and right_on:
      self.expired = True
      return
    if not feedback_valid:
      self.invalid_s += dt
      if self.invalid_s >= RAW_FEEDBACK_TIMEOUT_S:
        self.expired = True
      return
    self.invalid_s = 0.0
    lamp_on = bool(left_on if self.direction == 1 else right_on)
    opposite = bool(right_on if self.direction == 1 else left_on)
    if opposite:
      self.expired = True
      return
    if not self.seen_on:
      if lamp_on:
        self.seen_on = self.last_on = True
        self.rises = 1
        self.phase_s = 0.0
      elif self.elapsed_s >= NEXT_FLASH_TIMEOUT_S:
        self.expired = True
      return
    if lamp_on != self.last_on:
      self.last_on = lamp_on
      self.phase_s = 0.0
      if lamp_on:
        self.rises += 1
      else:
        self.falls += 1
        if self.falls >= TOTAL_FLASHES:
          self.expired = True
          return
    else:
      self.phase_s += dt
    if self.phase_s >= MAX_PHASE_S:
      self.expired = True
    # An unsupported hold can end at the third factory flash. Wait for real
    # fourth-ON feedback, but do not keep a stale request indefinitely.
    # Accumulating DT_MDL can leave an exact deadline a few ulps below its value.
    if self.waiting_for_fourth_flash and (self.phase_s >= NEXT_FLASH_TIMEOUT_S
                                        or math.isclose(self.phase_s, NEXT_FLASH_TIMEOUT_S, rel_tol=0.0, abs_tol=1e-9)):
      self.expired = True
