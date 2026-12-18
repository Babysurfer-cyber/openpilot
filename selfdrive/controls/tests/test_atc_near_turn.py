"""ATC turn entry at a tight corner, with the real DesireHelper and the lane width history."""
from types import SimpleNamespace

import pytest

from cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, Rig


@pytest.fixture(params=("left", "right"))
def corner(request, monkeypatch):
  rig = Rig(request.param, monkeypatch, AtcLaneCountGate=1)
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.state.vEgo = rig.state.vEgoCluster = 23.81 / 3.6
  rig.step(40)
  rig.carrot.atcType = f"turn {rig.side}"
  rig.carrot.xTurnInfo = 1 if rig.side == "left" else 2
  rig.carrot.xDistToTurn = 20
  return rig


def predict(rig, toward, opposite=0.):
  prediction = rig.model.meta.desireState
  prediction[rig.carrot.xTurnInfo] = toward
  prediction[3 - rig.carrot.xTurnInfo] = opposite


@pytest.mark.parametrize("dist", [20, 1, 0])
def test_tight_corner_entry(corner, dist):
  corner.carrot.xDistToTurn = 21
  corner.step(5)
  assert corner.helper.desire == log.Desire.none
  corner.carrot.xDistToTurn = dist
  corner.step()
  assert corner.helper.desire == (log.Desire.turnLeft if corner.side == "left" else log.Desire.turnRight)
  assert corner.helper.lane_change_state == LCS.off
  corner.carrot.atcType = "none"
  corner.step()
  assert corner.helper.desire == log.Desire.none


def test_stock_distance_can_reach_zero_beside_a_divider(corner):
  corner.carrot.vehicleNaviAtcActive = True
  predict(corner, .00146, .00089)
  for dist in (20, 16, 12, 0, -1):
    corner.carrot.xDistToTurn = dist
    corner.step(3)
    assert corner.helper.desire == log.Desire.none
  predict(corner, .2, .7)
  corner.carrot.xDistToTurn = 10
  corner.step(3)
  assert corner.helper.desire == log.Desire.none
  predict(corner, .7)
  corner.step()
  assert corner.helper.desire == (log.Desire.turnLeft if corner.side == "left" else log.Desire.turnRight)


@pytest.mark.parametrize("reason", ["hold", "stale", "can", "driver", "opposite", "passed", "speed", "adjacent",
                                   "init", "mismatch", "missing", "command", "disabled", "prepare", "fork", "atc"])
def test_exception_not_shared_with_other_requests(corner, reason):
  r = corner
  if reason == "hold":
    r.carrot.atcHoldReason = 1
  elif reason == "stale":
    update = r.helper.update
    r.helper.update = lambda *a, **kw: update(*a, carrot_man_fresh=False, **kw)
  elif reason == "can":
    r.state.canValid = False
  elif reason == "driver":
    r.press(2)
  elif reason == "opposite":
    setattr(r.state, "rightBlinker" if r.side == "left" else "leftBlinker", True)
  elif reason == "passed":
    r.carrot.xDistToTurn = -1
  elif reason == "speed":
    r.state.vEgo = 36 / 3.6
  elif reason == "adjacent":
    r.carrot.atcType = "none"
    r.outer_lane_open = True
    r.shift(0.)
    r.model.roadEdges[0 if r.side == "left" else 1].y = [-r.toward * 5.5] * 33
    r.step(40)
    assert getattr(r.helper, r.side).lane_available
    r.carrot.atcType = f"turn {r.side}"
  elif reason == "init":
    r.helper = type(r.helper)()
  elif reason == "mismatch":
    r.carrot.xTurnInfo = 3 - r.carrot.xTurnInfo
  elif reason == "missing":
    r.carrot.xTurnInfo = 0
  elif reason == "command":
    r.carrot.carrotCmd = "LANECHANGE"
    r.carrot.carrotCmdIndex = 1
    r.carrot.carrotArg = r.side.upper()
  elif reason == "disabled":
    r.active = False
  elif reason == "prepare":
    r.carrot.atcType += " prepare"
  else:
    r.carrot.atcType = f"{reason} {r.side}"
  r.step(2)
  assert r.helper.desire not in (log.Desire.turnLeft, log.Desire.turnRight)


@pytest.mark.parametrize("link", [1, 2, 3])
def test_highway_ic_jc_suppression(corner, link):
  corner.state.navLinkClass = link
  predict(corner, .9)
  corner.step(4)
  assert corner.helper.desire == log.Desire.none


def test_edge_and_speed_boundaries(corner):
  side = getattr(corner.helper, corner.side)
  side.dist_to_edge_far = 4.
  carstate = SimpleNamespace(vEgo=35. / 3.6, aEgo=0., blinkerLever=0, navLinkClass=0)
  args = (corner.carrot.xTurnInfo, carstate, side, False, corner.carrot.atcType, "none")
  assert classify_maneuver_type(*args, atc_dist=20.) == "none"
  carstate.vEgo = 34.99 / 3.6
  assert classify_maneuver_type(*args, atc_dist=20.) == "turn"
  for dist in (None, -1., 20.01, float("nan"), float("inf")):
    assert classify_maneuver_type(*args, atc_dist=dist) == "none"
  side.dist_to_edge_far = float("nan")
  assert classify_maneuver_type(*args, atc_dist=10.) == "none"
  side.dist_to_edge_far = 4.01
  assert classify_maneuver_type(*args) == "turn"


def test_new_lane_blocks_before_average_catches_up(corner):
  corner.outer_lane_open = True
  corner.shift(0.)
  corner.model.roadEdges[0 if corner.side == "left" else 1].y = [-corner.toward * 5.5] * 33
  corner.step(3)
  side = getattr(corner.helper, corner.side)
  assert not side.lane_available and not side.no_adjacent_lane_for_turn
  assert corner.helper.desire == log.Desire.none


def test_stock_open_edge_keeps_original_behavior(corner):
  corner.carrot.vehicleNaviAtcActive = True
  corner.carrot.xDistToTurn = 30
  corner.model.roadEdges[0 if corner.side == "left" else 1].y = [-corner.toward * 8.] * 33
  corner.step(4)
  assert corner.helper.desire == (log.Desire.turnLeft if corner.side == "left" else log.Desire.turnRight)
