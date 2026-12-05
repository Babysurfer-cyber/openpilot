from dataclasses import replace

import pytest

from openpilot.tools.lib.ev6_ecu_path_review import Evidence, Reply, Stream, classify_record


@pytest.mark.parametrize("reply,stream,expected", [
  (Reply.ACCEPTED, Stream.QUIET, "handover_observed"),
  (Reply.REFUSED, Stream.ACTIVE, "refusal_stock_active"),
  (Reply.NO_RESPONSE, Stream.ACTIVE, "no_response_stock_active"),
  (Reply.ACCEPTED, Stream.ACTIVE, "accepted_stock_still_active"),
  (Reply.REFUSED, Stream.QUIET, "inconclusive"),
  (Reply.NO_RESPONSE, Stream.QUIET, "inconclusive"),
  (Reply.UNKNOWN, Stream.ACTIVE, "inconclusive"),
  (Reply.ACCEPTED, Stream.UNKNOWN, "inconclusive"),
])
def test_classification(reply, stream, expected):
  assert classify_record(Evidence(reply, stream, True, True, True)) == expected


@pytest.mark.parametrize("field", ["fresh", "physical_source_verified", "bus_healthy"])
@pytest.mark.parametrize("reply,stream", [(Reply.ACCEPTED, Stream.QUIET), (Reply.REFUSED, Stream.ACTIVE)])
def test_invalid_evidence(field, reply, stream):
  record = Evidence(reply, stream, True, True, True)
  assert classify_record(replace(record, **{field: False})) == "invalid_evidence"
