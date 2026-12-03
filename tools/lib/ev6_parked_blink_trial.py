"""Observe one bounded EV6 lamp-onset trial in recorded carState feedback."""

from dataclasses import dataclass
from typing import Literal


TRIAL_TIMEOUT_NS = 550_000_000
MAX_FEEDBACK_GAP_NS = 100_000_000

TrialReason = Literal[
  "matching_lamp_onset", "timeout", "vehicle_state_invalid", "not_in_park", "not_stationary", "driver_input",
  "feedback_invalid", "feedback_gap", "both_lamps", "opposite_lamp", "lamp_already_on", "recording_ended",
]


@dataclass(frozen=True)
class ParkedBlinkTrialResult:
  reason: TrialReason
  ended_at_ns: int


def observe_parked_blink_trial(events, started_at_ns: int, direction: Literal["left", "right"]) -> ParkedBlinkTrialResult:
  """Scan chronological carState events from a preflight-selected Park window end.

  The first sample must establish the dark baseline and stalk counters. A matching
  onset is evidence in the recording, regardless of its source. This function
  stops at the first terminal outcome and does not issue or repeat a request.
  """
  if direction not in ("left", "right"):
    raise ValueError("direction must be left or right")

  deadline = started_at_ns + TRIAL_TIMEOUT_NS
  previous_time = started_at_ns
  baseline_counters = None
  for event in events:
    now = event.logMonoTime
    if now < previous_time or (now == previous_time and baseline_counters is not None):
      raise ValueError("carState samples must be strictly chronological from the trial start")

    expiry = previous_time + MAX_FEEDBACK_GAP_NS
    if now > expiry and expiry < deadline:
      return ParkedBlinkTrialResult("feedback_gap", expiry)
    if now >= deadline:
      return ParkedBlinkTrialResult("timeout", deadline)

    state = event.carState
    if not event.valid or not state.canValid or state.canTimeout:
      return ParkedBlinkTrialResult("vehicle_state_invalid", now)
    if state.gearShifter != "park":
      return ParkedBlinkTrialResult("not_in_park", now)
    if not (state.standstill and abs(state.vEgo) < .01 and abs(state.vEgoRaw) < .01):
      return ParkedBlinkTrialResult("not_stationary", now)

    counters = (state.leftBlinkerStalkCount, state.rightBlinkerStalkCount)
    if state.gasPressed or state.blinkerLever != 0 or (baseline_counters is not None and counters != baseline_counters):
      return ParkedBlinkTrialResult("driver_input", now)
    if not (state.blinkerLampMonitorAvailable and state.blinkerLampFeedbackValid):
      return ParkedBlinkTrialResult("feedback_invalid", now)

    left, right = state.leftBlinkerLampRaw, state.rightBlinkerLampRaw
    if left and right:
      return ParkedBlinkTrialResult("both_lamps", now)
    matching, opposite = (left, right) if direction == "left" else (right, left)
    if opposite:
      return ParkedBlinkTrialResult("opposite_lamp", now)
    if matching:
      return ParkedBlinkTrialResult("lamp_already_on" if baseline_counters is None else "matching_lamp_onset", now)

    baseline_counters = counters
    previous_time = now

  return ParkedBlinkTrialResult("recording_ended", previous_time)
