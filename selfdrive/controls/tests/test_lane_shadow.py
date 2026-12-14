"""Read-only lane evidence. Widths here are synthetic model distances in metres."""
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.lane_shadow import LaneShadow, LaneShadowObserver, projected_gate


def scene(lane=3, total=3, road=1, width=3.4):
  def line(y):
    return NS(y=[y] * 33)

  cs = NS(vEgo=15., standstill=False, steeringAngleDeg=0., yawRate=0., canValid=True, navDataValid=True, navLinkClass=road,
          vehicleNaviMapLaneCountValid=True, vehicleNaviMapLaneCount=total,
          laneLineInfoValid=True, leftLaneLine=21 if lane == 1 else 10, rightLaneLine=11 if lane == total else 10,
          vehicleNaviSegmentLaneCount=7, vehicleNaviSegmentLaneValid=True, vehicleNaviForkInfo=0)
  md = NS(position=NS(x=[], y=[]), laneLineStds=[.1] * 4, timestampEof=0, laneLines=[line(k * width) for k in (-1.5, -.5, .5, 1.5)],
          laneLineProbs=[.01 if lane == 1 else .9, .95, .95, .01 if lane == total else .9],
          roadEdges=[line(-.8 - (lane - .5) * width), line(.8 + (total - lane + .5) * width)], roadEdgeStds=[.25, .25])
  return md, cs


def step(tracker, md, cs, frames=1, *, fresh=True):
  for _ in range(frames):
    md.timestampEof += 50_000_000
    result = tracker.update(md, cs, fresh=fresh)
  return result


def gate(side=1, old=0, kind=("hold", "ego lane unknown")):
  return NS(atc_gate_dropout=NS(side=side, holding=False), atc_lane_gate=kind, atc_lane_gate_drops=0, atcLaneCountGate=1,
            lane_context=NS(physical_lane=old, lanes=NS(mismatch=""), lane=NS(left_lane_exists=True, right_lane_exists=True)))


@pytest.mark.parametrize("total,lane", [(1, 1), (2, 1), (2, 2), (3, 2), (3, 3), (4, 1), (4, 2), (4, 3), (4, 4), (5, 4), (6, 6)])
def test_symmetric_anchors(total, lane):
  tracker = LaneShadow()
  md, cs = scene(lane, total)
  assert not step(tracker, md, cs, 20).physical
  e = step(tracker, md, cs)
  assert e.physical == lane and e.possible == (lane,)
  assert e.left.outermost == (lane == 1) and e.right.outermost == (lane == total)
  assert e.confidence == "confirmed"


def test_uncounted_lanes_and_busy_shoulder():
  md, cs = scene(3, 6)
  md.roadEdges[0].y = [-14.] * 33
  e = step(LaneShadow(), md, cs, 50)
  assert e.possible == (3, 4) and e.physical == 0
  md, cs = scene()
  md.roadEdges[1].y = [6.] * 33
  e = step(LaneShadow(), md, cs, 50)
  assert not e.physical and e.right.outermost is None and not e.right.neighbor


@pytest.mark.parametrize("road,width,expected", [(0, 2.5, 2), (0, 2.49, 0), (1, 2.99, 0), (1, 3., 2), (2, 3.5, 0), (3, 3.5, 0)])
def test_road_widths_and_branch(road, width, expected):
  assert step(LaneShadow(), *scene(2, 2, road, width), 40).physical == expected


@pytest.mark.parametrize("field,value", [("navDataValid", False), ("laneLineInfoValid", False), ("canValid", False),
                                          ("vehicleNaviMapLaneCountValid", False), ("vehicleNaviMapLaneCount", 15), ("leftLaneLine", 30)])
def test_loss_and_bus_reset(field, value):
  tracker = LaneShadow()
  md, cs = scene()
  assert step(tracker, md, cs, 22).physical == 3
  changed = deepcopy(cs)
  setattr(changed, field, value)
  assert not step(tracker, md, changed).physical
  assert not step(tracker, md, cs).physical
  if value == 30:
    assert not step(tracker, md, cs, 580).physical
    step(tracker, md, cs, 19)
  assert step(tracker, md, cs, 22).physical == 3
  assert not step(tracker, md, cs, fresh=False).physical


def test_no_count_keeps_side_evidence_only():
  md, cs = scene()
  cs.vehicleNaviMapLaneCountValid = False
  e = step(LaneShadow(), md, cs, 50)
  assert e.total == 0 and e.physical == 0 and not e.possible and e.right.outermost


def test_discontinuous_timestamps_and_short_or_invalid_model():
  tracker = LaneShadow()
  md, cs = scene()
  assert step(tracker, md, cs, 25).physical
  assert not tracker.update(md, cs, fresh=True).physical
  md.timestampEof -= 100_000_000
  assert not tracker.update(md, cs, fresh=True).physical
  assert step(tracker, md, cs, 23).physical
  md.timestampEof += 160_000_000
  assert not step(tracker, md, cs).physical
  md.laneLineProbs[0] = float("nan")
  assert step(tracker, md, cs).reason == "invalid-confidence"
  md.laneLineProbs[0] = .8
  md.roadEdgeStds[0] = float("inf")
  assert step(tracker, md, cs).reason == "invalid-confidence"
  md.roadEdgeStds[0] = .2
  md.laneLines[1].y[8] = float("nan")
  assert step(tracker, md, cs).reason == "invalid-geometry"
  md.roadEdges[1].y = []
  assert step(tracker, md, cs).reason == "short-geometry"


def test_no_shadow_permission_during_confidence_dip_or_disagreement():
  tracker = LaneShadow()
  md, cs = scene()
  assert step(tracker, md, cs, 23).physical == 3
  md.laneLineProbs[0] = .49
  e = step(tracker, md, cs)
  assert not e.physical and e.age_s == pytest.approx(.05)
  assert projected_gate(e, gate(), True) == "hold"
  md.laneLineProbs[0] = .8
  assert not step(tracker, md, cs, 3).physical
  assert step(tracker, md, cs).physical == 3
  other, state = scene(1)
  other.timestampEof = md.timestampEof
  e = step(tracker, other, state)
  assert not e.physical and e.reason == "history-conflict"


def test_merge_and_pocket_are_not_numbered_even_with_normal_width_at_ego():
  md, cs = scene(1, 1)
  md.roadEdges[1].y[13] += 3.4
  e = step(LaneShadow(), md, cs, 35)
  assert e.layout_changing and e.right.widening and not e.physical
  md, cs = scene(2, 3)
  md.laneLines[3].y[13] -= 2.
  e = step(LaneShadow(), md, cs, 35)
  assert e.layout_changing and e.right.narrowing and not e.physical


def test_map_count_change_and_incompatible_layout():
  tracker = LaneShadow()
  md, cs = scene(2, 3)
  assert step(tracker, md, cs, 24).physical == 2
  cs.vehicleNaviMapLaneCount = 4
  assert step(tracker, md, cs).layout_changing
  e = step(tracker, md, cs, 30)
  assert e.reason == "map-conflict" and not e.physical and tracker.crossings == 0
  assert e.outermost == (None, None)
  cs.vehicleNaviMapLaneCount = 1
  assert not step(tracker, md, cs, 25).physical


def shift(md, offset):
  copy = deepcopy(md)
  for line in [*copy.laneLines, *copy.roadEdges]:
    line.y = [v + offset for v in line.y]
  return copy


@pytest.mark.parametrize("direction", [-1, 1])
def test_manual_crossing_requires_lateral_motion_and_relabel(direction):
  tracker = LaneShadow()
  md, cs = scene(2, 3)
  cs.leftBlinker = True
  md.laneChangeState = "laneChangeStarting"
  assert step(tracker, md, cs, 30).physical == 2
  near = shift(md, -direction)
  assert not step(tracker, near, cs, 2).crossing
  md.timestampEof = near.timestampEof
  assert not step(tracker, md, cs, 25).crossing  # cancelled, back to centre
  assert tracker.crossings == 0
  near = shift(md, -direction)
  step(tracker, near, cs)
  target, other = scene(2 + direction, 3)
  after = shift(target, direction)
  after.timestampEof = near.timestampEof
  assert not step(tracker, after, other).crossing
  assert step(tracker, after, other).crossing == direction
  assert not step(tracker, after, other, 3).crossing
  target.timestampEof = after.timestampEof
  assert step(tracker, target, other, 24).physical == 2 + direction
  assert tracker.crossings == 1


def test_restrictions_never_open_and_solid_only_counts_physical_lanes():
  md, cs = scene()
  e = step(LaneShadow(), md, cs, 40)
  assert projected_gate(e, gate(), True) == "review"
  assert projected_gate(e, gate(2), True) == "block"
  assert projected_gate(e, gate(0), True) == "inactive"  # fork or no active lane gate
  assert projected_gate(e, gate(1, 2), True) == "hold"
  assert projected_gate(e, gate(), False) == "hold"
  assert projected_gate(e, gate(kind=("hold", "retry limit for this guidance item")), True) == "hold"
  assert projected_gate(e, gate(kind=("block", "last lane")), True) == "block"
  helper = gate()
  helper.atc_gate_dropout.holding = True
  assert projected_gate(e, helper, True) == "hold"
  cs.leftLaneLine = 11
  e = step(LaneShadow(), md, cs, 24)
  assert e.physical == 3 and projected_gate(e, gate(), True) == "hold"


@pytest.mark.parametrize("stock", [False, True])
def test_read_only_throttled_and_no_command(stock):
  observer = LaneShadowObserver()
  md, cs = scene()
  nav = NS(xDistToTurn=100, atcType="atc left", vehicleNaviAtcActive=stock)
  helper = gate()
  events = []

  def emit(name, **kw):
    events.append((name, kw))

  for _ in range(80):
    md.timestampEof += 50_000_000
    before = deepcopy((md, cs, nav, helper))
    observer.observe(md, cs, nav, helper, fresh=True, nav_fresh=True, emit=emit)
    assert (md, cs, nav, helper) == before
  assert len(events) == 2
  assert events[1][1]["projected"] == "review" and events[1][1]["physical"] == 3
  assert events[1][1]["nav"] == ("stock" if stock else "carrot")


def test_projection_also_requires_production_target_width():
  e = step(LaneShadow(), *scene(), 40)
  helper = gate()
  helper.lane_context.lane.left_lane_exists = False
  assert projected_gate(e, helper, True) == "hold"


def test_stationary_relabel_cannot_increment_history():
  t = LaneShadow()
  md, cs = scene(2, 3)
  step(t, md, cs, 24)
  cs.standstill = True
  near = shift(md, 1.)
  step(t, near, cs)
  after = shift(md, -1.)
  after.timestampEof = near.timestampEof
  step(t, after, cs, 4)
  assert t.crossings == 0


def test_multiple_crossings_with_continuous_slow_approach():
  tracker = LaneShadow()
  md, cs = scene(1, 3)
  for lane in (1, 2):
    assert step(tracker, md, cs, 26).physical == lane
    near = shift(md, -1.)
    step(tracker, near, cs, 32)
    md, cs = scene(lane + 1, 3)
    after = shift(md, 1.)
    after.timestampEof = near.timestampEof
    assert step(tracker, after, cs, 2).crossing == 1
    md.timestampEof = after.timestampEof
  assert tracker.crossings == 2
  assert step(tracker, md, cs, 25).physical == 3
