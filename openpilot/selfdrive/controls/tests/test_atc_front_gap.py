"""Target-lane front gap for automatic lane changes, the same rule on both sides (desire_lib/atc_admission.py).

carrot-wip's atc_gap.target_front_clear checks the whole radar list of the target side (leadsLeft/leadsRight and the
selected lead), which includes cars at 5 m or closer that the single-lead selection leaves out. This fork keeps its
4 s prediction horizon (FRONT_PREDICT_S, the side-object check's) instead of carrot-wip's 3 s.
"""
import math

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import (
  FRONT_GAP_MIN_M, FRONT_PREDICT_S, left_front_clear, right_front_clear, target_front_clear)


def radar_state(left=(), right=(), *, lead_left=None, lead_right=None, **errors):
  msg = log.RadarState.new_message()
  msg.leadsLeft = [{'status': True, 'dRel': d, 'vRel': v} for d, v in left]
  msg.leadsRight = [{'status': True, 'dRel': d, 'vRel': v} for d, v in right]
  if lead_left is not None:
    msg.leadLeft = {'status': True, 'dRel': lead_left[0], 'vRel': lead_left[1]}
  if lead_right is not None:
    msg.leadRight = {'status': True, 'dRel': lead_right[0], 'vRel': lead_right[1]}
  for name, value in errors.items():
    setattr(msg.radarErrors, name, value)
  return msg


def test_prediction_horizon_stays_four_seconds():
  assert FRONT_PREDICT_S == 4.0
  assert FRONT_GAP_MIN_M == 5.0


@pytest.mark.parametrize('left', (True, False))
@pytest.mark.parametrize(('cars', 'clear'), (
  ((), True),
  (((3.0, 0.),), False),       # a car right beside the front corner: only in the list, not the selected lead
  (((4.9, 2.),), False),
  (((5.0, 0.),), True),
  (((-4.0, 3.),), True),       # behind: the OEM BSD and the corner radar
  (((25., -5.),), True),       # 25 - 5 * 4 = 5 m
  (((24., -5.),), False),      # 24 - 5 * 4 = 4 m: blocked with 4 s (3 s would let it through at 9 m)
  (((40., -9.),), False),
  (((60., 3.),), True),
))
def test_same_rule_on_both_sides(left, cars, clear):
  msg = radar_state(left=cars) if left else radar_state(right=cars)
  assert target_front_clear(msg, left=left) == clear
  assert (left_front_clear(msg) if left else right_front_clear(msg)) == clear


def test_each_side_reads_only_its_own_list():
  msg = radar_state(left=((3.0, 0.),))
  assert not left_front_clear(msg)
  assert right_front_clear(msg)
  msg = radar_state(right=((3.0, 0.),))
  assert left_front_clear(msg)
  assert not right_front_clear(msg)


@pytest.mark.parametrize('left', (True, False))
def test_selected_lead_is_checked_too(left):
  msg = radar_state(lead_left=(20., -6.)) if left else radar_state(lead_right=(20., -6.))
  assert not target_front_clear(msg, left=left)


@pytest.mark.parametrize('left', (True, False))
@pytest.mark.parametrize('error', ('canError', 'radarFault', 'wrongConfig', 'radarUnavailableTemporary'))
def test_radar_errors_are_not_clear(left, error):
  assert not target_front_clear(radar_state(**{error: True}), left=left)


@pytest.mark.parametrize('left', (True, False))
@pytest.mark.parametrize('bad', ((math.nan, 0.), (20., math.inf), (math.inf, 0.)))
def test_broken_values_are_not_clear(left, bad):
  msg = radar_state(left=(bad,)) if left else radar_state(right=(bad,))
  assert not target_front_clear(msg, left=left)


@pytest.mark.parametrize('left', (True, False))
def test_missing_message_is_not_clear(left):
  assert not target_front_clear(object(), left=left)
  assert not target_front_clear(None, left=left)
