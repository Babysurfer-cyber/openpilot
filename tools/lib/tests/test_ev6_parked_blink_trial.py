import pytest

from cereal import log
from openpilot.tools.lib.ev6_parked_blink_trial import (
  MAX_FEEDBACK_GAP_NS,
  TRIAL_TIMEOUT_NS,
  ParkedBlinkTrialResult,
  observe_parked_blink_trial,
)


START_NS = 2_000_000_000
MS = 1_000_000


def _sample(offset_ns=0, *, valid=True, **overrides):
  state = {
    "gearShifter": "park",
    "standstill": True,
    "canValid": True,
    "blinkerLampMonitorAvailable": True,
    "blinkerLampFeedbackValid": True,
  } | overrides
  return log.Event.new_message(logMonoTime=START_NS + offset_ns, valid=valid, carState=state).as_reader()


@pytest.mark.parametrize(("direction", "lamp"), [
  ("left", "leftBlinkerLampRaw"),
  ("right", "rightBlinkerLampRaw"),
])
def test_observes_one_new_matching_onset_and_stops(direction, lamp):
  def events():
    yield _sample()
    yield _sample(40 * MS)
    yield _sample(60 * MS, **{lamp: True})
    pytest.fail("the observer consumed events after a terminal outcome")

  result = observe_parked_blink_trial(events(), START_NS, direction)
  assert result == ParkedBlinkTrialResult("matching_lamp_onset", START_NS + 60 * MS)


@pytest.mark.parametrize(("overrides", "reason"), [
  ({"valid": False}, "vehicle_state_invalid"),
  ({"canValid": False}, "vehicle_state_invalid"),
  ({"canTimeout": True}, "vehicle_state_invalid"),
  ({"gearShifter": "unknown"}, "not_in_park"),
  ({"gearShifter": "drive"}, "not_in_park"),
  ({"standstill": False}, "not_stationary"),
  ({"vEgo": .1}, "not_stationary"),
  ({"vEgoRaw": float("nan")}, "not_stationary"),
  ({"blinkerLever": 1}, "driver_input"),
  ({"blinkerLever": 2}, "driver_input"),
  ({"leftBlinkerStalkCount": 1}, "driver_input"),
  ({"rightBlinkerStalkCount": 1, "rightBlinkerLampRaw": True}, "driver_input"),
  ({"gasPressed": True}, "driver_input"),
  ({"blinkerLampMonitorAvailable": False}, "feedback_invalid"),
  ({"blinkerLampFeedbackValid": False}, "feedback_invalid"),
  ({"rightBlinkerLampRaw": True}, "both_lamps"),
])
def test_cancellation_takes_precedence_over_matching_feedback(overrides, reason):
  now = 10 * MS
  samples = [_sample(), _sample(now, leftBlinkerLampRaw=True, **overrides), _sample(2 * now, leftBlinkerLampRaw=True)]
  assert observe_parked_blink_trial(samples, START_NS, "left") == ParkedBlinkTrialResult(reason, START_NS + now)


@pytest.mark.parametrize(("overrides", "reason"), [
  ({"leftBlinkerLampRaw": True}, "lamp_already_on"),
  ({"rightBlinkerLampRaw": True}, "opposite_lamp"),
  ({"leftBlinkerLampRaw": True, "rightBlinkerLampRaw": True}, "both_lamps"),
])
def test_does_not_count_a_lamp_already_on_without_a_dark_baseline(overrides, reason):
  assert observe_parked_blink_trial([_sample(**overrides)], START_NS, "left") == ParkedBlinkTrialResult(reason, START_NS)


def test_opposite_phase_cancels_even_if_requested_lamp_later_comes_on():
  samples = [_sample(), _sample(10 * MS, rightBlinkerLampRaw=True), _sample(20 * MS, leftBlinkerLampRaw=True)]
  assert observe_parked_blink_trial(samples, START_NS, "left") == ParkedBlinkTrialResult("opposite_lamp", START_NS + 10 * MS)


@pytest.mark.parametrize(("offset", "reason"), [
  (TRIAL_TIMEOUT_NS - 1, "matching_lamp_onset"),
  (TRIAL_TIMEOUT_NS, "timeout"),
  (TRIAL_TIMEOUT_NS + 1, "timeout"),
])
def test_deadline_is_inclusive(offset, reason):
  samples = [_sample(stamp * MS) for stamp in range(0, 550, 50)]
  samples.append(_sample(offset, leftBlinkerLampRaw=True))
  result = observe_parked_blink_trial(samples, START_NS, "left")
  assert result == ParkedBlinkTrialResult(reason, START_NS + min(offset, TRIAL_TIMEOUT_NS))


@pytest.mark.parametrize(("offset", "reason"), [
  (MAX_FEEDBACK_GAP_NS, "matching_lamp_onset"),
  (MAX_FEEDBACK_GAP_NS + 1, "feedback_gap"),
])
def test_checks_feedback_gap_before_accepting_an_onset(offset, reason):
  samples = [_sample(), _sample(offset, leftBlinkerLampRaw=True)]
  result = observe_parked_blink_trial(samples, START_NS, "left")
  assert result == ParkedBlinkTrialResult(reason, START_NS + MAX_FEEDBACK_GAP_NS)


def test_short_recording_does_not_establish_a_timeout():
  samples = [_sample(), _sample(40 * MS)]
  result = observe_parked_blink_trial(samples, START_NS, "right")
  assert result == ParkedBlinkTrialResult("recording_ended", START_NS + 40 * MS)


def test_rejects_duplicate_car_state_timestamps():
  with pytest.raises(ValueError, match="strictly chronological"):
    observe_parked_blink_trial([_sample(), _sample()], START_NS, "right")
