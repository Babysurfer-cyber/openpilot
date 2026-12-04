"""Observe a bounded EV6 lamp trial in recorded carState feedback."""

from dataclasses import dataclass
from typing import Literal


TRIAL_TIMEOUT_NS = 550_000_000
MAX_FEEDBACK_GAP_NS = 100_000_000
MAX_LAMP_ON_NS = 1_000_000_000
POST_PULSE_DARK_NS = 1_000_000_000

TrialReason = Literal[
  "matching_lamp_onset", "timeout", "vehicle_state_invalid", "not_in_park", "not_stationary", "driver_input",
  "feedback_invalid", "feedback_gap", "both_lamps", "opposite_lamp", "lamp_already_on", "recording_ended",
  "single_lamp_pulse", "repeated_lamp_onset", "lamp_off_not_confirmed",
]


@dataclass(frozen=True)
class ParkedBlinkTrialResult:
  reason: TrialReason
  ended_at_ns: int
  on_at_ns: int | None = None
  off_at_ns: int | None = None


def observe_parked_blink_trial(events, started_at_ns: int, direction: Literal["left", "right"], *,
                               verify_full_pulse: bool = False) -> ParkedBlinkTrialResult:
  """Scan chronological carState events from a preflight-selected Park window end.

  The first sample must establish the dark baseline and stalk counters. A matching
  onset is evidence in the recording, regardless of its source. Full pulse
  verification also requires the lamp to turn off and stay dark in valid Park data.
  """
  if direction not in ("left", "right"):
    raise ValueError("direction must be left or right")

  deadline = started_at_ns + TRIAL_TIMEOUT_NS
  previous_time = started_at_ns
  baseline_counters = None
  on_at = off_at = None

  def finish(reason: TrialReason, at: int) -> ParkedBlinkTrialResult:
    return ParkedBlinkTrialResult(reason, at, on_at, off_at)

  for event in events:
    now = event.logMonoTime
    if now < previous_time or (now == previous_time and baseline_counters is not None):
      raise ValueError("carState samples must be strictly chronological from the trial start")

    expiry = previous_time + MAX_FEEDBACK_GAP_NS
    if now > expiry and (on_at is not None or expiry < deadline):
      return finish("feedback_gap", expiry)
    if on_at is None and now >= deadline:
      return finish("timeout", deadline)

    state = event.carState
    if not event.valid or not state.canValid or state.canTimeout:
      return finish("vehicle_state_invalid", now)
    if state.gearShifter != "park":
      return finish("not_in_park", now)
    if not (state.standstill and abs(state.vEgo) < .01 and abs(state.vEgoRaw) < .01):
      return finish("not_stationary", now)

    counters = (state.leftBlinkerStalkCount, state.rightBlinkerStalkCount)
    if state.gasPressed or state.blinkerLever != 0 or (baseline_counters is not None and counters != baseline_counters):
      return finish("driver_input", now)
    if not (state.blinkerLampMonitorAvailable and state.blinkerLampFeedbackValid):
      return finish("feedback_invalid", now)

    left, right = state.leftBlinkerLampRaw, state.rightBlinkerLampRaw
    if left and right:
      return finish("both_lamps", now)
    matching, opposite = (left, right) if direction == "left" else (right, left)
    if opposite:
      return finish("opposite_lamp", now)
    if matching:
      if baseline_counters is None:
        return finish("lamp_already_on", now)
      if not verify_full_pulse:
        return finish("matching_lamp_onset", now)
      if off_at is not None:
        return finish("repeated_lamp_onset", now)
      if on_at is None:
        on_at = now
        deadline = now + MAX_LAMP_ON_NS
      elif now >= deadline:
        return finish("lamp_off_not_confirmed", deadline)
    elif on_at is not None:
      if off_at is None:
        if now > deadline:
          return finish("lamp_off_not_confirmed", deadline)
        off_at = now
        deadline = now + POST_PULSE_DARK_NS
      elif now >= deadline:
        return finish("single_lamp_pulse", now)

    baseline_counters = counters
    previous_time = now

  return finish("recording_ended", previous_time)
