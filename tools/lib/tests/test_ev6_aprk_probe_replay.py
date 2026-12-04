import pytest

from openpilot.tools.ev6_aprk_probe_replay import replay_probe


@pytest.mark.parametrize(("case", "extended", "default", "recovery_unconfirmed"), [
  ("acknowledged", "ack", "ack", False),
  ("silent", "timeout", "timeout", True),
  ("park-exit", "guard_lost", "not_sent", True),
])
def test_simulated_exchange_is_separate_from_existing_native_tx_permission(case, extended, default, recovery_unconfirmed):
  result = replay_probe(case)
  assert result["safety_param"] == "0x1d"
  assert result["simulated_extended_result"] == extended
  assert result["simulated_default_result"] == default
  assert result["simulated_recovery_unconfirmed"] is recovery_unconfirmed
  intents = [{"request": "extended", "native_tx_allowed": False}]
  if default != "not_sent":
    intents.append({"request": "default", "native_tx_allowed": False})
  assert result["simulated_intents"] == intents
