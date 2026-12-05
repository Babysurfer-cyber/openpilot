"""Offline only: no CAN frames are generated or sent."""
from dataclasses import replace
import pytest

from openpilot.tools.lib.ev6_kick_hold_policy import KickHoldPolicy, Observation, Request


BASE = Observation(0.0, True, False, False, False, False, True, True, True, True)


def obs(t, **kw):
  return replace(BASE, now=t, **kw)


@pytest.mark.parametrize("side", [1, 2])
def test_single_kick_then_hold(side):
  p = KickHoldPolicy()
  r = Request(1, side)
  lamp = {"left_lamp" if side == 1 else "right_lamp": True}
  assert p.step(r, obs(0)).kick == side
  a = p.step(r, obs(0.1, kick_released=False, **lamp))
  assert (a.kick, a.hold) == (0, 0)
  a = p.step(r, obs(0.2, **lamp))
  assert (a.kick, a.hold) == (0, side)
  assert p.step(r, obs(0.5)).hold == side
  assert p.step(r, obs(0.8, **lamp)).hold == side
  assert p.step(None, obs(1.0)).hold == 0
  assert p.step(r, obs(1.1)).kick == 0
  assert p.step(Request(2, side), obs(1.2)).kick == side


def test_no_ack_no_retry():
  p = KickHoldPolicy()
  r = Request(1, 1)
  assert p.step(r, obs(0)).kick == 1
  assert p.step(r, obs(1.0)).status == "no_ack"
  assert p.step(r, obs(1.1)).kick == 0


@pytest.mark.parametrize("failure", [
  {"driver_override": True}, {"valid": False}, {"right_lamp": True},
  {"left_lamp": True, "right_lamp": True}, {"hold_ready": False},
  {"driving_engaged": False}, {"parked": True},
])
def test_fail_closed(failure):
  p = KickHoldPolicy()
  r = Request(1, 1)
  assert p.step(r, obs(0)).kick == 1
  assert p.step(r, obs(0.2, left_lamp=True)).hold == 1
  a = p.step(r, obs(0.3, **failure))
  assert (a.kick, a.hold) == (0, 0)
  assert p.step(r, obs(0.4)).kick == 0


def test_stale_lamp_and_direction_change():
  p = KickHoldPolicy()
  r = Request(1, 1)
  p.step(r, obs(0))
  p.step(r, obs(0.1, left_lamp=True))
  assert p.step(r, obs(1.7, left_lamp=True)).status == "hold_lost"
  r2 = Request(2, 2)
  assert p.step(r2, obs(1.8)).kick == 2
  assert p.step(Request(3, 1), obs(1.9)).status == "request_changed"
  assert p.step(Request(3, 1), obs(2.0)).kick == 0


def test_park_test_only_and_auto_timeout():
  p = KickHoldPolicy()
  r = Request(1, 2, park_test=True)
  assert p.step(r, obs(0)).kick == 0
  r = Request(2, 2, park_test=True)
  parked = {"parked": True, "driving_engaged": False}
  assert p.step(r, obs(0.1, **parked)).kick == 2
  assert p.step(r, obs(0.2, right_lamp=True, **parked)).hold == 2
  assert p.step(r, obs(1.0, **parked)).hold == 2
  assert p.step(r, obs(1.6, right_lamp=True, **parked)).hold == 2
  assert p.step(r, obs(2.5, **parked)).hold == 2
  assert p.step(r, obs(3.2, **parked)).status == "session_timeout"
  assert p.step(r, obs(3.3, **parked)).kick == 0


def test_park_exit_and_missing_transport():
  p = KickHoldPolicy()
  r = Request(1, 1, park_test=True)
  assert p.step(r, obs(0, parked=True, driving_engaged=False, kick_ready=False)).kick == 0
  r = Request(2, 1, park_test=True)
  assert p.step(r, obs(0.1, parked=True, driving_engaged=False)).kick == 1
  assert p.step(r, obs(0.2)).hold == 0
  assert p.step(r, obs(0.3, parked=True, driving_engaged=False)).kick == 0


@pytest.mark.parametrize("bad", [0, -1, float("nan"), float("inf"), True])
def test_invalid_simulation_timeout(bad):
  with pytest.raises(ValueError):
    KickHoldPolicy(ack_timeout=bad)


@pytest.mark.parametrize("req", [Request(1, True), Request(1, 1.0), Request(1, 1, park_test=1)])
def test_malformed_request(req):
  assert KickHoldPolicy().step(req, obs(0)).status == "invalid_request"


def test_repeated_timestamp_ends_session():
  p = KickHoldPolicy()
  r = Request(1, 1)
  p.step(r, obs(0))
  p.step(r, obs(0.2, left_lamp=True))
  end = p.step(r, obs(0.2, left_lamp=True))
  assert end.status == "invalid_time" and end.ended
  assert not p.step(r, obs(0.3)).ended
  assert p.step(r, obs(0.4)).status == "consumed"


@pytest.mark.parametrize("failure", [
  {"driver_override": True}, {"valid": False}, {"right_lamp": True},
  {"hold_ready": False}, {"driving_engaged": False},
])
def test_abort_records_single_end(failure):
  p = KickHoldPolicy()
  r = Request(1, 1)
  p.step(r, obs(0))
  result = p.step(r, obs(0.1, **failure))
  assert result.ended and (result.kick, result.hold) == (0, 0)
  assert not p.step(r, obs(0.2)).ended
  assert p.step(r, obs(0.3)).status == "consumed"


def test_release_records_end_once():
  p = KickHoldPolicy()
  r = Request(1, 2)
  p.step(r, obs(0))
  assert p.step(None, obs(0.1)).ended
  assert not p.step(None, obs(0.2)).ended
