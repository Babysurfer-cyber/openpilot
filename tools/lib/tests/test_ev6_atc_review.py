"""Synthetic ATC record classification tests; no controller imports."""
from dataclasses import replace

import pytest

from openpilot.tools.lib.ev6_atc_review import AtcSample, classify


@pytest.mark.parametrize("kind,expected", [
  ("turn left", "left_direction_observed"),
  ("fork left", "left_direction_observed"),
  ("atc left", "left_direction_observed"),
  ("turn right", "right_direction_observed"),
  ("fork right", "right_direction_observed"),
  ("atc right", "right_direction_observed"),
  ("", "no_direction_observed"),
  ("speed camera", "no_direction_observed"),
  ("congestion", "no_direction_observed"),
  ("slow traffic", "no_direction_observed"),
  ("unknown", "no_direction_observed"),
])
def test_classification(kind, expected):
  assert classify(AtcSample(kind)) == expected


@pytest.mark.parametrize("kind", ["turn left", "turn right"])
@pytest.mark.parametrize("flags,expected", [
  ({"valid": False}, "invalid"),
  ({"cancelled": True}, "cancelled"),
  ({"manual_input": True}, "driver_priority"),
  ({"hazards": True}, "driver_priority"),
  ({"manual_input": True, "cancelled": True}, "driver_priority"),
  ({"valid": False, "hazards": True}, "invalid"),
])
def test_priority(kind, flags, expected):
  assert classify(replace(AtcSample(kind), **flags)) == expected
