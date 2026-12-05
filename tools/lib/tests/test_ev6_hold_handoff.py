"""Offline handoff regressions; does not exercise the vehicle controller."""
from dataclasses import replace

import pytest

from openpilot.tools.lib.ev6_kick_hold_policy import KickHoldPolicy, Observation, Request


BASE = Observation(0.0, True, False, False, False, False, True, True, True, True)


def observe(t, side=1, lit=False, **kw):
  lamps = {"left_lamp": lit and side == 1, "right_lamp": lit and side == 2}
  return replace(BASE, now=t, **lamps, **kw)


@pytest.mark.parametrize("side", [1, 2])
def test_late_edge_cannot_revive_hold(side):
  policy = KickHoldPolicy()
  req = Request(1, side)
  assert policy.step(req, observe(0)).kick == side
  assert policy.step(req, observe(0.2, side, True)).hold == side
  assert policy.step(req, observe(0.5, side)).hold == side
  # A new apparent edge after a long unobserved interval is not evidence of continuity.
  end = policy.step(req, observe(2.1, side, True))
  assert end.status == "hold_lost" and end.ended and end.hold == 0
  assert policy.step(req, observe(2.2)).status == "consumed"


@pytest.mark.parametrize("side", [1, 2])
def test_handoff_waits_for_release(side):
  policy = KickHoldPolicy()
  req = Request(1, side)
  assert policy.step(req, observe(0)).kick == side
  pending = policy.step(req, observe(0.2, side, True, kick_released=False))
  assert (pending.kick, pending.hold) == (0, 0)
  assert policy.step(req, observe(0.3, side, True)).hold == side
  end = policy.step(req, observe(0.4, side, True, kick_released=False))
  assert end.status == "hold_lost" and end.ended and end.hold == 0


@pytest.mark.parametrize("fault", [{"valid": False}, {"driver_override": True}, {"hold_ready": False}])
def test_feedback_or_override_loss_consumes_request(fault):
  policy = KickHoldPolicy()
  req = Request(1, 1)
  policy.step(req, observe(0))
  assert policy.step(req, observe(0.2, 1, True)).hold == 1
  end = policy.step(req, observe(0.3, **fault))
  assert end.ended and (end.kick, end.hold) == (0, 0)
  assert policy.step(req, observe(0.4)).status == "consumed"
