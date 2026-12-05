"""Read-only classification of recorded ATC observations; no vehicle output."""
from dataclasses import dataclass


@dataclass(frozen=True)
class AtcSample:
  atc_type: str
  valid: bool = True
  cancelled: bool = False
  manual_input: bool = False
  hazards: bool = False


def classify(sample: AtcSample) -> str:
  if not sample.valid:
    return "invalid"
  if sample.manual_input or sample.hazards:
    return "driver_priority"
  if sample.cancelled:
    return "cancelled"
  if sample.atc_type in ("turn left", "fork left", "atc left"):
    return "left_direction_observed"
  if sample.atc_type in ("turn right", "fork right", "atc right"):
    return "right_direction_observed"
  return "no_direction_observed"
