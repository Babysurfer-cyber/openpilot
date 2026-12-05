"""Pure offline report tests; no hardware dependencies."""
from dataclasses import replace

import pytest

from tools.lib.ev6_lamp_observation import LampObservation, LampReport, ReviewSettings, review_lamps


SAMPLE = LampObservation(False, False, False, False, False, True)
ENABLED = ReviewSettings(True)


@pytest.mark.parametrize("flag", [False, None, 1, "true"])
def test_disabled_by_default_and_requires_boolean_opt_in(flag):
  assert review_lamps(ReviewSettings(flag), SAMPLE) == LampReport("disabled")


def test_default():
  assert review_lamps(ReviewSettings(), SAMPLE) == LampReport("disabled")


@pytest.mark.parametrize("left,right,hazards,label", [
  (False, False, False, "off"), (True, False, False, "left"),
  (False, True, False, "right"), (True, True, False, "both_observed"),
  (False, False, True, "hazards"), (True, True, True, "hazards"),
])
def test_lamp_labels(left, right, hazards, label):
  observation = replace(SAMPLE, left=left, right=right, hazards=hazards)
  assert review_lamps(ENABLED, observation) == LampReport("observed", label)


@pytest.mark.parametrize("stock,hold", [(False, False), (True, False), (False, True), (True, True)])
def test_overlap_is_report_only(stock, hold):
  observation = replace(SAMPLE, stock_active=stock, hold_active=hold)
  assert review_lamps(ENABLED, observation) == LampReport("observed", "off", stock and hold)


@pytest.mark.parametrize("field", ["left", "right", "hazards", "stock_active", "hold_active", "valid"])
@pytest.mark.parametrize("value", [1, None, "true"])
def test_non_boolean_observations(field, value):
  assert review_lamps(ENABLED, replace(SAMPLE, **{field: value})) == LampReport("invalid_observation")


def test_invalid_observation():
  assert review_lamps(ENABLED, replace(SAMPLE, valid=False)) == LampReport("invalid_observation")
