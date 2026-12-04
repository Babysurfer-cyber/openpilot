from dataclasses import replace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_blinker_request import (
  FIRST_LAMP_TIMEOUT_NS, IDLE, MAX_FEEDBACK_GAP_NS, AtcBlinkerRequest, AtcBlinkerSequencer, BlinkerFeedback, BlinkerIntent,
)


T0 = 1_000_000_000
MS = 1_000_000
READY = BlinkerFeedback(output_ready=True, valid=True, driver_input=False, stalk_counts=(8, 13), left_lamp=False, right_lamp=False)


@pytest.mark.parametrize("direction", ("left", "right"))
def test_kicks_once_then_holds_only_after_matching_feedback_and_completion(direction):
  seq = AtcBlinkerSequencer()
  request = AtcBlinkerRequest(1, direction)
  complete = replace(READY, completed_sequence=1)
  lit = replace(complete, **{f"{direction}_lamp": True})
  assert seq.update(T0, request, READY) == BlinkerIntent(kick=direction)
  assert seq.update(T0 + 20 * MS, request, complete) == IDLE
  assert seq.update(T0 + 40 * MS, request, lit) == BlinkerIntent(hold=direction)
  assert seq.update(T0 + 60 * MS, request, READY) == BlinkerIntent(hold=direction)
  assert seq.update(T0 + 80 * MS, None, READY) == IDLE
  assert seq.update(T0 + 90 * MS, request, READY) == IDLE


@pytest.mark.parametrize("completed", (None, 2))
def test_lamp_edge_without_matching_send_completion_never_holds(completed):
  seq = AtcBlinkerSequencer()
  request = AtcBlinkerRequest(1, "right")
  assert seq.update(T0, request, READY) == BlinkerIntent(kick="right")
  lit = replace(READY, right_lamp=True, completed_sequence=completed)
  assert seq.update(T0 + 20 * MS, request, lit) == IDLE
  assert seq.update(T0 + 40 * MS, request, replace(lit, completed_sequence=1)) == IDLE


@pytest.mark.parametrize("blocked", (
  {"output_ready": False}, {"valid": False}, {"driver_input": True}, {"right_lamp": True}, {"left_lamp": True},
))
def test_blocked_initial_request_stays_consumed(blocked):
  seq = AtcBlinkerSequencer()
  assert seq.update(T0, AtcBlinkerRequest(1, "right"), replace(READY, **blocked)) == IDLE
  assert seq.update(T0 + 20 * MS, AtcBlinkerRequest(1, "right"), READY) == IDLE
  assert seq.update(T0 + 40 * MS, AtcBlinkerRequest(2, "left"), READY) == BlinkerIntent(kick="left")


@pytest.mark.parametrize("interrupted", (
  {"output_ready": False}, {"valid": False}, {"driver_input": True}, {"stalk_counts": (8, 14)},
  {"left_lamp": True}, {"left_lamp": True, "right_lamp": True},
))
def test_interruption_drops_hold_and_never_retries(interrupted):
  seq = AtcBlinkerSequencer()
  request = AtcBlinkerRequest(1, "right")
  assert seq.update(T0, request, READY) == BlinkerIntent(kick="right")
  assert seq.update(T0 + 20 * MS, request, replace(READY, right_lamp=True, completed_sequence=1)) == BlinkerIntent(hold="right")
  assert seq.update(T0 + 40 * MS, request, replace(READY, **interrupted)) == IDLE
  assert seq.update(T0 + 60 * MS, request, READY) == IDLE


@pytest.mark.parametrize("delay_ns", (FIRST_LAMP_TIMEOUT_NS - 1, FIRST_LAMP_TIMEOUT_NS))
def test_deadline_is_inclusive(delay_ns):
  seq = AtcBlinkerSequencer()
  request = AtcBlinkerRequest(1, "left")
  assert seq.update(T0, request, READY) == BlinkerIntent(kick="left")
  for elapsed_ns in range(50 * MS, FIRST_LAMP_TIMEOUT_NS, 50 * MS):
    assert seq.update(T0 + elapsed_ns, request, READY) == IDLE
  lit = replace(READY, left_lamp=True, completed_sequence=1)
  expected = BlinkerIntent(hold="left") if delay_ns < FIRST_LAMP_TIMEOUT_NS else IDLE
  assert seq.update(T0 + delay_ns, request, lit) == expected


@pytest.mark.parametrize("delta_ns", (0, -1, MAX_FEEDBACK_GAP_NS + 1))
def test_incomplete_or_out_of_order_feedback_drops_request(delta_ns):
  seq = AtcBlinkerSequencer()
  request = AtcBlinkerRequest(1, "left")
  assert seq.update(T0, request, READY) == BlinkerIntent(kick="left")
  lit = replace(READY, left_lamp=True, completed_sequence=1)
  assert seq.update(T0 + delta_ns, request, lit) == IDLE
  assert seq.update(T0 + MAX_FEEDBACK_GAP_NS + 2, request, READY) == IDLE


def test_request_change_does_not_start_a_second_direction_during_an_active_request():
  seq = AtcBlinkerSequencer()
  assert seq.update(T0, AtcBlinkerRequest(1, "left"), READY) == BlinkerIntent(kick="left")
  assert seq.update(T0 + 20 * MS, AtcBlinkerRequest(2, "right"), READY) == IDLE
  assert seq.update(T0 + 40 * MS, AtcBlinkerRequest(2, "right"), READY) == IDLE
  assert seq.update(T0 + 60 * MS, AtcBlinkerRequest(3, "right"), READY) == BlinkerIntent(kick="right")
