from dataclasses import replace

import pytest

from tools.lib.ev6_ecu_path_review import Evidence, Reply, Stream
from tools.lib.ev6_lamp_observation import LampObservation, LampReport, ReviewSettings
from tools.lib.ev6_offline_report import OfflineReport, build_report


EVIDENCE = Evidence(Reply.UNKNOWN, Stream.UNKNOWN, True, True, True)
LAMPS = LampObservation(True, False, False, False, False, True)
ON = ReviewSettings(True)


@pytest.mark.parametrize("flag", [False, None, 1, "true"])
def test_disabled(flag):
  assert build_report(ReviewSettings(flag), None, None) == OfflineReport("disabled")


@pytest.mark.parametrize("reply", list(Reply))
@pytest.mark.parametrize("stream", list(Stream))
def test_record_labels_do_not_change_lamp_report(reply, stream):
  evidence = replace(EVIDENCE, reply=reply, stream=stream)
  assert build_report(ON, evidence, LAMPS) == OfflineReport("observed", "record_valid", LampReport("observed", "left"))


@pytest.mark.parametrize("field", ["fresh", "physical_source_verified", "bus_healthy"])
@pytest.mark.parametrize("value", [False, None, 1, "true"])
def test_bad_evidence(field, value):
  result = build_report(ON, replace(EVIDENCE, **{field: value}), LAMPS)
  assert result == OfflineReport("incomplete", "invalid_evidence", LampReport("observed", "left"))


@pytest.mark.parametrize("observation", [None, replace(LAMPS, valid=False), replace(LAMPS, left=1)])
def test_bad_lamps(observation):
  assert build_report(ON, EVIDENCE, observation) == OfflineReport("incomplete", "record_valid", LampReport("invalid_observation"))


@pytest.mark.parametrize("evidence", [None, replace(EVIDENCE, reply="unknown"), replace(EVIDENCE, stream="unknown")])
def test_invalid_types(evidence):
  assert build_report(ON, evidence, LAMPS).evidence_quality == "invalid_evidence"
