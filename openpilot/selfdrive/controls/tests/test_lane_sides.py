"""Lanes left and right of ego from leaky camera evidence, the OEM lines and the map lane count (lane_sides.py)."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import lane_sides
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.constants import LaneChangeDirection, LaneChangeState
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import LaneContext
from openpilot.selfdrive.controls.lib.desire_lib.lane_sides import LEFT, MAX_SIDE_LANES, RIGHT, LaneSides, line_class

LANE = 3.5
WHITE_DASHED, WHITE_SOLID, YELLOW_SOLID, YELLOW_DASHED, BLUE_DASHED, ROAD_EDGE, BARRIER = 10, 11, 21, 20, 30, 13, 18
SETTLE_S = 4.0


def frames(seconds):
  return int(round(seconds / DT_MDL))


def road(left, right, *, shoulder=0.8, lane=LANE, offset=0.0):
  """Model output on a straight road with this many lanes on each side of ego."""
  ego_left, ego_right = -lane / 2 + offset, lane / 2 + offset
  ys = (ego_left - (lane if left else shoulder), ego_left, ego_right, ego_right + (lane if right else shoulder))
  edges = (ego_left - left * lane - shoulder, ego_right + right * lane + shoulder)
  line = lambda y: SimpleNamespace(y=[y] * 33)  # noqa: E731
  return SimpleNamespace(laneLines=[line(y) for y in ys], roadEdges=[line(y) for y in edges],
                         laneLineProbs=[.95 if left else .02, .98, .98, .95 if right else .02])


def car(left, right, count=0, v=20.0, **changes):
  values = {"vEgo": v, "leftLaneLine": WHITE_DASHED if left else YELLOW_SOLID, "laneLineInfoValid": True,
            "rightLaneLine": WHITE_DASHED if right else WHITE_SOLID, "vehicleNaviMapLaneCount": count,
            "vehicleNaviMapLaneCountValid": count > 0, "navLinkClass": 1, "navDataValid": True}
  return SimpleNamespace(**(values | changes))


def run(sides, model, state, seconds=SETTLE_S, count=None, highway=True):
  for _ in range(frames(seconds)):
    sides.update(model, state, state.vehicleNaviMapLaneCount if count is None else count, highway)
  return sides


def estimate(left, right, count=0, *, highway=True, **changes):
  return run(LaneSides(), road(left, right), car(left, right, count, **changes), highway=highway)


# ───────────────────────── a settled road ─────────────────────────

@pytest.mark.parametrize('count_known', (True, False), ids=('map', 'no_map'))
@pytest.mark.parametrize('highway', (True, False), ids=('highway', 'general'))
@pytest.mark.parametrize('left', range(3))
@pytest.mark.parametrize('right', range(3))
def test_a_clear_road_tells_both_sides(left, right, highway, count_known):
  count = left + 1 + right
  if count == 1 and count_known:
    pytest.skip("a one-lane road")
  sides = estimate(left, right, count if count_known else 0, highway=highway)
  assert sides.exists(LEFT) is (left > 0)
  assert sides.exists(RIGHT) is (right > 0)
  assert sides.lane_min == left + 1
  if left == 0:
    assert sides.lane == 1
  assert sides.lane in (0, left + 1)


def test_the_map_count_numbers_lane_three_and_only_with_it():
  assert estimate(2, 0, 3).lane == 3
  assert estimate(2, 0, 0).lane == 0 and estimate(2, 0, 0).lane_min == 3
  assert estimate(3, 0, 4).lane == 0 and estimate(3, 0, 4).lane_min == 3   # the map is one lane too high too often


def test_a_wrong_map_count_does_not_overrule_a_clear_picture():
  for count in (2, 5, 9, 14):
    sides = estimate(1, 1, count)
    assert sides.exists(LEFT) and sides.exists(RIGHT), count
  for count in (3, 4, 6):
    sides = estimate(1, 0, count)
    assert sides.exists(LEFT) is True and sides.exists(RIGHT) is not True, count


def test_nothing_is_judged_without_evidence():
  sides = LaneSides()
  assert sides.exists(LEFT) is None and sides.exists(RIGHT) is None and sides.lane == 0 and sides.lane_min == 1
  sides = run(LaneSides(), road(1, 1), car(1, 1, v=0.0))   # standing since the start: nothing is added
  assert sides.exists(LEFT) is None and sides.exists(RIGHT) is None


def test_probabilities_are_normalized():
  sides = estimate(1, 2, 4)
  for side in (LEFT, RIGHT):
    assert len(sides.probability[side]) == MAX_SIDE_LANES + 1
    assert float(sides.probability[side].sum()) == pytest.approx(1.0)


def test_oncoming_lanes_behind_a_yellow_line_are_not_lanes():
  model = road(0, 1)
  model.roadEdges[0].y = [-LANE / 2 - 2 * LANE] * 33   # the road edge lies beyond two oncoming lanes
  sides = run(LaneSides(), model, car(0, 1, 2), highway=False)
  assert sides.exists(LEFT) is False and sides.lane == 1


def test_a_shoulder_is_not_a_lane():
  model = road(1, 0)
  model.roadEdges[1].y = [LANE / 2 + 2.2] * 33
  sides = run(LaneSides(), model, car(1, 0, 2))
  assert sides.exists(RIGHT) is False and sides.lane == 2


# ───────────────────────── dropouts ─────────────────────────

@pytest.mark.parametrize('damage', ('outer lines', 'ego lines', 'no lines', 'nan', 'oem', 'map'))
def test_a_short_dropout_changes_nothing(damage):
  model, state = road(1, 1), car(1, 1, 3)
  sides = run(LaneSides(), model, state)
  bad, bad_state, count = road(1, 1), car(1, 1, 3), 3
  if damage == 'outer lines':
    bad.laneLineProbs = [.1, .98, .98, .1]
  elif damage == 'ego lines':
    bad.laneLineProbs = [.1] * 4
  elif damage == 'no lines':
    bad = SimpleNamespace(laneLines=[], roadEdges=[], laneLineProbs=[])
  elif damage == 'nan':
    bad.laneLineProbs = [float('nan')] * 4
    bad.roadEdges[0].y = [float('nan')] * 33
  elif damage == 'oem':
    bad_state = car(1, 1, 3, laneLineInfoValid=False, leftLaneLine=-1, rightLaneLine=-1)
  else:
    count = 0
  for _ in range(frames(0.4)):
    sides.update(bad, bad_state, count, True)
    assert sides.exists(LEFT) and sides.exists(RIGHT) and sides.lane == 2


@pytest.mark.parametrize('value', (float('nan'), float('inf'), -float('inf')))
def test_non_finite_model_output_is_never_evidence(value):
  model = road(1, 1)
  for line in (*model.laneLines, *model.roadEdges):
    line.y = [value] * 33
  model.laneLineProbs = [value] * 4
  state = car(1, 1, laneLineInfoValid=False)
  sides = run(LaneSides(), model, state)
  assert np.isfinite(sides.probability[LEFT]).all() and sides.exists(LEFT) is None and sides.exists(RIGHT) is None


def test_the_evidence_does_not_fade_while_standing():
  sides = estimate(1, 0, 2)
  before = [p.copy() for p in sides.probability]
  blind = SimpleNamespace(laneLines=[], roadEdges=[], laneLineProbs=[])
  run(sides, blind, car(1, 0, 2, v=0.0, laneLineInfoValid=False), seconds=60.0)
  for old, new in zip(before, sides.probability, strict=True):
    np.testing.assert_allclose(old, new)


def test_the_evidence_fades_while_driving_blind():
  sides = estimate(1, 1)
  blind = SimpleNamespace(laneLines=[], roadEdges=[], laneLineProbs=[])
  run(sides, blind, car(1, 1, laneLineInfoValid=False), seconds=15.0)
  assert sides.exists(LEFT) is None and sides.exists(RIGHT) is None and sides.lane == 0


def test_a_lane_that_opens_and_ends_is_followed():
  sides = estimate(1, 0, 2)
  run(sides, road(1, 1), car(1, 1, 3), seconds=3.0)
  assert sides.exists(RIGHT) is True
  run(sides, road(1, 0), car(1, 0, 2), seconds=3.0)
  assert sides.exists(RIGHT) is False


# ───────────────────────── lane changes ─────────────────────────

def test_a_crossed_line_moves_one_lane_over():
  sides = estimate(1, 1, 3)
  sides.crossed("left")
  sides.update(road(0, 2), car(0, 2, 3), 3, True)
  assert sides.exists(LEFT) is False and sides.exists(RIGHT) is True and sides.lane == 1
  sides.crossed("right")
  sides.update(road(1, 1), car(1, 1, 3), 3, True)
  assert sides.exists(LEFT) is True and sides.exists(RIGHT) is True and sides.lane == 2


def test_a_crossing_into_a_side_without_a_lane_leaves_the_far_side_known():
  """The estimate was wrong or ego drives onto a shoulder: the lane just left must exist."""
  sides = estimate(1, 0)
  sides.crossed("right")
  sides.update(road(1, 0), car(1, 0), 0, True)
  assert sides.exists(LEFT) is True


def test_reset_forgets_everything():
  sides = estimate(1, 1, 3)
  sides.reset()
  assert sides.exists(LEFT) is None and sides.lane == 0


# ───────────────────────── readings ─────────────────────────

@pytest.mark.parametrize('raw, expected', [
  (-1, lane_sides.LINE_OTHER), (0, lane_sides.LINE_OTHER), (1, lane_sides.LINE_OTHER), (12, lane_sides.LINE_OTHER),
  (WHITE_DASHED, lane_sides.LINE_DASHED), (15, lane_sides.LINE_DASHED), (YELLOW_DASHED, lane_sides.LINE_DASHED),
  (BLUE_DASHED, lane_sides.LINE_DASHED), (31, lane_sides.LINE_DASHED), (WHITE_SOLID, lane_sides.LINE_SOLID),
  (YELLOW_SOLID, lane_sides.LINE_BOUNDARY), (ROAD_EDGE, lane_sides.LINE_BOUNDARY), (3, lane_sides.LINE_BOUNDARY),
  (BARRIER, lane_sides.LINE_BOUNDARY), (28, lane_sides.LINE_BOUNDARY)])
def test_line_class(raw, expected):
  assert line_class(raw) == expected


def test_the_tables_are_log_likelihoods():
  for tables, bins in ((lane_sides.SPACE, lane_sides.SPACE_BINS_M), (lane_sides.OUTER, lane_sides.OUTER_BINS)):
    assert list(bins) == sorted(bins)
    for rows in tables.values():
      assert [len(row) for row in rows] == [len(bins) + 1] * 3
      assert max(max(row) for row in rows) == 0.0
  for rows in lane_sides.LINE.values():
    assert [len(row) for row in rows] == [lane_sides.LINE_OTHER + 1] * 3


# ───────────────────────── LaneContext ─────────────────────────

def drive(context, model, state, seconds=SETTLE_S, fsm=LaneChangeState.off, direction=LaneChangeDirection.none):
  for _ in range(frames(seconds)):
    context.update(model, state, fsm, direction, bus_operation=BusOperation.UNKNOWN, apply_schedule=False)


def test_the_estimate_numbers_lanes_the_camera_rules_cannot():
  context = LaneContext()
  model = road(2, 0)
  drive(context, model, car(1, 0, 3))
  assert (context.lanes.physical_lane, context.lanes.physical_lane_source) == (3, "estimated")
  drive(context, model, car(1, 0, 0))
  assert (context.lanes.physical_lane, context.lanes.physical_lane_min) == (0, 3)
  assert context.summary.startswith("P3+ ")


def test_a_camera_number_the_estimate_supports_keeps_its_source():
  context = LaneContext()
  drive(context, road(1, 1), car(1, 1, 3))
  assert (context.lanes.physical_lane, context.lanes.physical_lane_source) == (2, "camera")


def test_a_one_lane_road_of_the_map_is_not_numbered_by_the_estimate():
  context = LaneContext()
  model = road(0, 0)
  model.laneLineProbs[1] = .4    # below the camera rules' limit
  drive(context, model, car(0, 0, 1, leftLaneLine=WHITE_SOLID))
  assert context.sides.lane == 1 and context.lanes.physical_lane == 0
  assert context.atc_lane_gate(1)[0] == context.atc_lane_gate(2)[0] == "hold"


def test_a_lane_change_moves_the_estimate_at_the_crossing():
  """Ego changes from lane 2 of 3 to lane 1: the model lines slide to the right and wrap by one lane."""
  context, state = LaneContext(), car(1, 1, 3)
  drive(context, road(1, 1), state)
  crossed_at = None
  for i in range(frames(4.0)):
    shift = LANE * i / frames(4.0)
    over = shift > LANE / 2
    model = road(0, 2, offset=shift - LANE) if over else road(1, 1, offset=shift)
    model.timestampEof = (i + 1) * 50_000_000
    context.update(model, car(0, 2, 3) if over else state, LaneChangeState.laneChangeStarting, LaneChangeDirection.left,
                   bus_operation=BusOperation.UNKNOWN, apply_schedule=False)
    if over and crossed_at is None and context.lanes.crossings:
      crossed_at = i * DT_MDL - 2.0
      assert context.sides.exists(LEFT) is not True, "the lane on the left is the one ego is in now"
  assert context.lanes.crossings == 1 and crossed_at < 0.5
  drive(context, road(0, 2), car(0, 2, 3), 0.5)
  assert context.atc_lane_gate(1) == ("block", "no lane on the left")
  assert context.atc_lane_gate(2) == ("", "")
