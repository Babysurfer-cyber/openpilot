"""Offline lane numbering must distinguish observed topology and safe target space."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AutoOvertake
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, LaneChangeDirection, LaneChangeState
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import CONFIRM_S, LaneConfidence, lane_min_width
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import LANE1_LINE_CONFIRM_S, LanePosition
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.tools.replay.lane_fusion import LaneFusion, numbering_gate, observe


LANE_PROB_BELOW_LIMIT = 0.49
SETTLE_FRAMES = round(CONFIRM_S / DT_MDL) + 3
# Lanes this much below lane_min_width: LanePosition does not count them, so only the topology can number ego.
NARROW_BY_M = 0.2


def _line(y):
  return SimpleNamespace(y=np.broadcast_to(y, (len(ModelConstants.X_IDXS),)))


def _model(width, *, ego_width=None):
  ego_width = width if ego_width is None else ego_width
  left, right = -ego_width / 2, ego_width / 2
  return SimpleNamespace(laneLines=[_line(left - width), _line(left), _line(right), _line(right + width)],
                         roadEdges=[_line(left - width - 0.5), _line(right + 0.4)],
                         laneLineProbs=[0.9, 0.98, 0.98, 0.02],
                         laneLineStds=[0.05, 0.05, 0.05, 0.2], roadEdgeStds=[0.1, 0.1])


def _car(**kwargs):
  values = {"vEgo": 22.0, "leftLaneLine": 10, "rightLaneLine": 11, "navLinkClass": 1, "navDataValid": True,
            "vehicleNaviMapLaneCount": 2, "vehicleNaviMapLaneCountValid": True, "laneLineInfoValid": True,
            "canValid": True}
  return SimpleNamespace(**(values | kwargs))


def _narrow(car):
  return lane_min_width(car) - NARROW_BY_M


def _run(model, car, *, frames=SETTLE_FRAMES):
  fusion, position = LaneFusion(), LanePosition()
  for i in range(frames):
    position.update(model, car.leftLaneLine, lane_min_width(car))
    topology, reason = fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                                     model_ns=(i + 1) * 50_000_000, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  return fusion, position, topology, reason


@pytest.mark.parametrize("road,width", [(0, None), (0, 2.67), (1, None), (1, 3.15), (1, 3.26), (1, 3.33), (1, 3.55)])
def test_numbering_is_separate_from_target_space(road, width):
  car = _car(navLinkClass=road)
  width = width or _narrow(car)
  fusion, position, topology, reason = _run(_model(width), car)
  assert reason == "two-lane topology corroborated"
  assert topology.left.shape == "lane"
  assert topology.right.shape == "edge"
  assert fusion.lanes.physical_lane == fusion.lanes.general_lane == 2
  assert fusion.lanes.confidence == LaneConfidence.HIGH
  assert numbering_gate(fusion.lanes, BLINKER_LEFT) == ("", "")
  assert numbering_gate(fusion.lanes, BLINKER_RIGHT)[0] == "block"
  assert position.left_lane_exists == (width >= position.min_width)
  assert position.in_lane2 == position.left_lane_exists


@pytest.mark.parametrize(("changes", "reason"), [
  ({"vehicleNaviMapLaneCount": 1}, "two-lane topology not verified by map"),
  ({"vehicleNaviMapLaneCount": 3}, "two-lane topology not verified by map"),
  ({"vehicleNaviMapLaneCountValid": False}, "map count unavailable"),
  ({"navDataValid": False}, "road class stale or IC/JC"),
  ({"navLinkClass": 2}, "road class stale or IC/JC"),
  ({"navLinkClass": 3}, "road class stale or IC/JC"),
  ({"canValid": False}, "OEM lane data unavailable"),
  ({"laneLineInfoValid": False}, "OEM lane data unavailable"),
  ({"leftLaneLine": 11}, "left divider not white dashed"),
  ({"leftLaneLine": 30}, "bus lane evidence"),
  ({"rightLaneLine": 30}, "bus lane evidence"),
])
def test_ambiguous_or_disallowed_layout_cannot_infer_narrow_lane(changes, reason):
  car = _car(**changes)
  fusion, position, _, result = _run(_model(_narrow(car)), car)
  assert not position.left_lane_exists
  assert result == reason
  assert fusion.lanes.confidence == LaneConfidence.NONE
  assert numbering_gate(fusion.lanes, BLINKER_LEFT)[0] == "hold"


@pytest.mark.parametrize("case", ["wide shoulder", "merge taper", "pocket", "missing stripe", "right lane", "crossed edge", "bad std"])
def test_no_new_number_from_partial_or_conflicting_vision(case):
  car = _car()
  width = _narrow(car)
  outer = 1.5 * width  # the far line of the next lane, on either side
  model = _model(width)
  if case == "wide shoulder":
    model.roadEdges[0] = _line(-outer - 3.7)
  elif case == "merge taper":
    model.laneLines[0] = _line(-outer + np.minimum(np.asarray(ModelConstants.X_IDXS) / 14.0, 2.8))
  elif case == "pocket":
    model.roadEdges[0] = _line(-outer - 0.5 - np.minimum(np.asarray(ModelConstants.X_IDXS) / 10.0, 4.0))
  elif case == "missing stripe":
    model.laneLineProbs[0] = LANE_PROB_BELOW_LIMIT
  elif case == "right lane":
    model.laneLineProbs[3] = 0.9
    model.roadEdges[1] = _line(outer + 0.3)
  elif case == "crossed edge":
    model.roadEdges[0] = _line(-outer + 0.8)
  elif case == "bad std":
    model.roadEdgeStds[0] = float("nan")
  fusion, _, _, reason = _run(model, car)
  assert reason != "two-lane topology corroborated"
  assert fusion.lanes.physical_lane != 2
  assert numbering_gate(fusion.lanes, BLINKER_LEFT)[0]


def test_prior_confirmation_does_not_clear_missing_geometry():
  car = _car()
  model = _model(_narrow(car))
  fusion, position, _, _ = _run(model, car)
  model.laneLineProbs[0] = LANE_PROB_BELOW_LIMIT
  next_ns = fusion.last_model_ns + 50_000_000
  fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                model_ns=next_ns, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  assert numbering_gate(fusion.lanes, BLINKER_LEFT) == ("hold", "ego lane unknown")

  model.laneLineProbs[0] = 0.9
  fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                model_ns=next_ns + 50_000_000, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  assert fusion.lanes.physical_lane == 2
  assert fusion.lanes.confidence == LaneConfidence.LOW


def test_count_change_resets_confirmation_and_lane_one_stays_blocked():
  car = _car()
  model = _model(_narrow(car))
  fusion, position, _, _ = _run(model, car)
  car.vehicleNaviMapLaneCount = 1
  next_ns = fusion.last_model_ns + 50_000_000
  fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                model_ns=next_ns, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  assert numbering_gate(fusion.lanes, BLINKER_LEFT) == ("hold", "one-lane road (map)")

  car.leftLaneLine, car.vehicleNaviMapLaneCount = 21, 2
  for _ in range(round(LANE1_LINE_CONFIRM_S / DT_MDL)):   # an OEM lane 1 boundary counts once seen this long
    next_ns += 50_000_000
    position.update(model, car.leftLaneLine, lane_min_width(car))
    fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                  model_ns=next_ns, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  assert numbering_gate(fusion.lanes, BLINKER_LEFT) == ("block", "lane 1: no lane on the left")


def test_same_timestamp_cannot_confirm():
  car = _car()
  model = _model(_narrow(car))
  fusion, position, _, _ = _run(model, car)
  fusion.update(position, model, car, LaneChangeState.off, LaneChangeDirection.none,
                model_ns=fusion.last_model_ns, bus_operation=BusOperation.UNKNOWN, apply_schedule=True)
  assert fusion.lanes.confidence == LaneConfidence.LOW


def test_nonfinite_profile_is_unknown():
  model = _model(_narrow(_car()))
  model.laneLines[1] = _line(float("nan"))
  assert observe(model, 22.0).reason == "ego stripes or edges unavailable"


def test_overtake_still_requires_target_width_and_bsd():
  car = _car()
  fusion, position, _, _ = _run(_model(_narrow(car)), car)
  ovt = AutoOvertake()
  ovt.lanes, ovt.lane = fusion.lanes, position
  radar = SimpleNamespace(leadsLeft=[], leadsRight=[])
  assert ovt.lanes.start_block_reason() == ""
  assert ovt._side_safe(car, radar, BLINKER_LEFT) == (False, "no lane 1")
  ovt.bsd_hold["left"] = 1.0
  assert ovt._side_safe(car, radar, BLINKER_LEFT) == (False, "left BSD")
  assert ovt._side_safe(car, radar, BLINKER_RIGHT) == (False, "no lane 2")


def test_valid_near_edge_with_dashed_far_side_is_ambiguous():
  width = _narrow(_car())
  model = _model(width)
  model.roadEdges[1] = _line(width / 2 + 0.6 * width)  # past half a lane, short of a whole one
  supported, _, topology, _ = _run(model, _car(rightLaneLine=11))
  assert topology.right.shape == "margin"
  assert supported.lanes.confidence == LaneConfidence.HIGH
  uncertain, _, _, reason = _run(model, _car(rightLaneLine=10))
  assert reason == "right road boundary not corroborated"
  assert numbering_gate(uncertain.lanes, BLINKER_LEFT)[0] == "hold"
