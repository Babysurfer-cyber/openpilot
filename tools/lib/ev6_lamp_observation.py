"""Read-only Hyundai CAN-FD lamp observation report, for offline use only.

This module does not read a live bus, emit frames, or interact with vehicle settings.
Its opt-in flag enables report formatting only.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class ReviewSettings:
  report_enabled: bool = False


@dataclass(frozen=True)
class LampObservation:
  left: bool
  right: bool
  hazards: bool
  stock_active: bool
  hold_active: bool
  valid: bool


@dataclass(frozen=True)
class LampReport:
  status: str
  lamp: str = "unknown"
  overlap_observed: bool = False


def review_lamps(settings: ReviewSettings, observation: LampObservation) -> LampReport:
  """Summarize already recorded or synthetic observations; no control decisions."""
  if settings.report_enabled is not True:
    return LampReport("disabled")
  values = (observation.left, observation.right, observation.hazards,
            observation.stock_active, observation.hold_active, observation.valid)
  if any(type(value) is not bool for value in values) or not observation.valid:
    return LampReport("invalid_observation")
  if observation.hazards:
    lamp = "hazards"
  elif observation.left and observation.right:
    lamp = "both_observed"
  elif observation.left:
    lamp = "left"
  elif observation.right:
    lamp = "right"
  else:
    lamp = "off"
  return LampReport("observed", lamp, observation.stock_active and observation.hold_active)
