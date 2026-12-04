import pytest

from opendbc.car.can_definitions import CanData
from openpilot.selfdrive.car.aprk_session_probe import AprkSessionProbe, RESPONSE_TIMEOUT_NS


START_NS = 1_000_000_000


def _reply(now_ns, payload, *, bus=0, address=0x7B9):
  return now_ns, CanData(address, bytes.fromhex(payload).ljust(8, b"\0"), bus)


@pytest.mark.parametrize("bus", [0, 4])
def test_single_session_probe_with_confirmed_default_recovery(bus):
  probe = AprkSessionProbe(bus)
  assert probe.update(START_NS - 1, permitted=True) is None
  sent = [probe.update(START_NS, permitted=True, trigger=True)]
  assert probe.update(START_NS + 1, permitted=True, trigger=True) is None
  sent.append(probe.update(START_NS + 2, permitted=True, responses=[_reply(START_NS + 2, "06500300100050", bus=bus)]))
  assert probe.extended_result == "ack"
  assert probe.recovery_required
  assert probe.update(START_NS + 3, permitted=True, responses=[_reply(START_NS + 3, "025003", bus=bus)]) is None
  assert probe.default_result is None
  assert probe.update(START_NS + 4, permitted=True, responses=[_reply(START_NS + 4, "025001", bus=bus)]) is None
  assert sent == [CanData(0x7B1, bytes.fromhex("0210030000000000"), bus),
                  CanData(0x7B1, bytes.fromhex("0210010000000000"), bus)]
  assert probe.phase == "finished"
  assert probe.default_result == "ack"
  assert not probe.recovery_required
  assert probe.update(START_NS + 5, permitted=True, trigger=True) is None


@pytest.mark.parametrize(("responses", "expected_result"), [
  ([], "timeout"),
  ([_reply(START_NS + 10, "037f1022")], "negative"),
])
def test_timeout_or_negative_extended_reply_still_requests_default_once(responses, expected_result):
  probe = AprkSessionProbe(0)
  assert probe.update(START_NS, permitted=True, trigger=True) == CanData(0x7B1, bytes.fromhex("0210030000000000"), 0)
  deadline = START_NS + RESPONSE_TIMEOUT_NS
  assert probe.update(deadline, permitted=True, responses=responses) == CanData(0x7B1, bytes.fromhex("0210010000000000"), 0)
  assert probe.extended_result == expected_result
  assert probe.update(deadline + 1, permitted=True, trigger=True, responses=responses) is None
  assert probe.update(deadline + RESPONSE_TIMEOUT_NS, permitted=True, trigger=True) is None
  assert probe.phase == "finished"
  assert probe.default_result == "timeout"
  assert probe.recovery_required


def test_ignores_stale_wrong_bus_wrong_address_and_response_pending():
  probe = AprkSessionProbe(0)
  probe.update(START_NS, permitted=True, trigger=True)
  noise = [
    _reply(START_NS, "025003"),
    _reply(START_NS + 1, "025003", bus=2),
    _reply(START_NS + 2, "025003", bus=128),
    _reply(START_NS + 3, "025003", address=0x7B8),
    _reply(START_NS + 4, "025001"),
    _reply(START_NS + 5, "037f1078"),
    _reply(START_NS + 6, "105003"),
    _reply(START_NS + 7, "025003"),
  ]
  assert probe.update(START_NS + 6, permitted=True, responses=noise) is None
  deadline = START_NS + RESPONSE_TIMEOUT_NS
  assert probe.update(deadline, permitted=True, responses=[_reply(deadline, "025003")]) == (
    CanData(0x7B1, bytes.fromhex("0210010000000000"), 0)
  )
  assert probe.extended_result == "timeout"


@pytest.mark.parametrize("permit", [False, 1])
def test_denied_trigger_is_consumed_without_a_deferred_request(permit):
  probe = AprkSessionProbe(0)
  assert probe.update(START_NS, permitted=permit, trigger=True) is None
  assert probe.phase == "finished"
  assert probe.extended_result == "blocked"
  assert probe.default_result == "not_sent"
  assert not probe.recovery_required
  assert probe.update(START_NS + 1, permitted=True, trigger=True) is None


@pytest.mark.parametrize("default_sent", [False, True])
def test_permit_loss_leaves_recovery_unconfirmed(default_sent):
  probe = AprkSessionProbe(0)
  probe.update(START_NS, permitted=True, trigger=True)
  if default_sent:
    assert probe.update(START_NS + 1, permitted=True, responses=[_reply(START_NS + 1, "025003")]) is not None
  assert probe.update(START_NS + 2, permitted=False, responses=[_reply(START_NS + 2, "025001")]) is None
  assert probe.phase == "finished"
  assert probe.extended_result == ("ack" if default_sent else "guard_lost")
  assert probe.default_result == ("guard_lost" if default_sent else "not_sent")
  assert probe.recovery_required
  assert probe.update(START_NS + 3, permitted=True, trigger=True) is None


def test_negative_default_reply_stays_unconfirmed_without_a_retry():
  probe = AprkSessionProbe(0)
  probe.update(START_NS, permitted=True, trigger=True)
  probe.update(START_NS + 1, permitted=True, responses=[_reply(START_NS + 1, "025003")])
  assert probe.update(START_NS + 2, permitted=True, responses=[_reply(START_NS + 2, "037f1022")]) is None
  assert probe.default_result == "negative"
  assert probe.recovery_required
  assert probe.update(START_NS + 3, permitted=True, trigger=True) is None


def test_clock_regression_stops_without_emitting_recovery():
  probe = AprkSessionProbe(0)
  probe.update(START_NS, permitted=True, trigger=True)
  assert probe.update(START_NS - 1, permitted=True) is None
  assert probe.phase == "finished"
  assert probe.extended_result == "clock_invalid"
  assert probe.default_result == "not_sent"
  assert probe.recovery_required


@pytest.mark.parametrize("bus", [1, 2, 128])
def test_rejects_unqualified_or_flagged_buses(bus):
  with pytest.raises(ValueError):
    AprkSessionProbe(bus)
