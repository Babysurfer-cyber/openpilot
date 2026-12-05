"""Offline parked-test menu preview. No vehicle I/O or transmission commands."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ParkSample:
  now: float
  parked: bool = True
  stationary: bool = True
  engaged: bool = False
  driver_override: bool = False
  hazards: bool = False
  valid: bool = True


@dataclass(frozen=True)
class MenuPreview:
  display_value: int
  status: str


class ParkMenuPreview:
  """Preview a one-shot 0/1/2 selector on synthetic or recorded inputs."""

  def __init__(self):
    self._last_time = None
    self._armed = False
    self._active = 0
    self._started = 0.0

  def _stop(self, status):
    self._active = 0
    self._armed = False
    return MenuPreview(0, status)

  def update(self, selection: int, sample: ParkSample) -> MenuPreview:
    if type(sample.now) not in (int, float) or not math.isfinite(sample.now):
      return self._stop("invalid_time")
    if self._last_time is not None and sample.now <= self._last_time:
      return self._stop("invalid_time")
    self._last_time = sample.now
    if type(selection) is not int or selection not in (0, 1, 2):
      return self._stop("invalid_selection")
    if not (sample.valid and sample.parked and sample.stationary and not sample.engaged
            and not sample.driver_override and not sample.hazards):
      return self._stop("not_ready")
    if selection == 0:
      was_active = self._active != 0
      self._active = 0
      self._armed = True
      return MenuPreview(0, "cancelled" if was_active else "idle")
    if self._active:
      if selection != self._active:
        return self._stop("direction_changed")
      if sample.now - self._started >= 3.0:
        return self._stop("timeout")
      return MenuPreview(self._active, "preview_running")
    if not self._armed:
      return MenuPreview(0, "await_zero")
    self._armed = False
    self._active = selection
    self._started = sample.now
    return MenuPreview(selection, "preview_started")
