"""Auto overtake and ATC: a distant "prepare" is left to the 2 km route guard, an acting ATC always has priority.

carrotMan.atcType (carrot_serv.update_auto_turn) is "<maneuver> prepare" while the maneuver is beyond the ATC start
distance (160-350 m), "<maneuver>" while ATC acts and "<maneuver> canceled" once the driver paused it. Before this
split any prepare blocked overtaking, even 4.2 km before a fork (drive 00000da2/00000da3).
"""
import math

import pytest

from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import (ROUTE_MANEUVER_BLOCK_M, AtcPhase, AutoOvertake,
                                                                       atc_acting, atc_phase)
from openpilot.selfdrive.controls.tests.test_auto_overtake import LCS, S, Rig, frames

FORK_RIGHT, FORK_LEFT, TURN_RIGHT, TG = 4, 3, 2, 6


def route(rig, atc_type, turn_info=FORK_RIGHT, dist=4200):
  rig.carrot.atcType, rig.carrot.xTurnInfo, rig.carrot.xDistToTurn = atc_type, turn_info, dist


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


# ───────────────────────── prepare / active / canceled ─────────────────────────

@pytest.mark.parametrize("atc_type,phase", [
  ("", AtcPhase.NONE), ("none", AtcPhase.NONE), ("none prepare", AtcPhase.NONE), (" None ", AtcPhase.NONE),
  ("fork right prepare", AtcPhase.PREPARE), ("turn left prepare", AtcPhase.PREPARE), ("straight prepare", AtcPhase.PREPARE),
  ("fork right", AtcPhase.ACTIVE), ("atc left", AtcPhase.ACTIVE), ("turn right", AtcPhase.ACTIVE), ("straight", AtcPhase.ACTIVE),
  ("fork right canceled", AtcPhase.CANCELED), ("Fork Left Canceled", AtcPhase.CANCELED),
])
def test_atc_phase_separates_prepare_active_and_canceled(atc_type, phase):
  assert atc_phase(atc_type) == phase
  assert atc_acting(atc_type) == (phase in (AtcPhase.ACTIVE, AtcPhase.CANCELED))


def test_distant_prepare_no_longer_blocks_an_overtake(rig):
  """The logged case: "fork right prepare" with the fork 4.2 km ahead kept the overtake idle for the whole drive."""
  route(rig, "fork right prepare", dist=4200)
  rig.to_changing_left()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("atc_type", ["fork right", "fork left", "atc right", "atc left", "turn right", "straight",
                                      "fork right canceled"])
def test_acting_or_paused_atc_blocks_an_overtake_at_any_distance(rig, atc_type):
  route(rig, atc_type, dist=300)
  assert not rig.run_until(S.ARMED, 8.0)
  assert rig.ovt.state == S.IDLE


@pytest.mark.parametrize("atc_type", ["", "none", "none prepare"])
def test_no_route_maneuver_does_not_block(rig, atc_type):
  route(rig, atc_type, turn_info=0, dist=4200)
  assert rig.run_until(S.ARMED, 8.0)


# ───────────────────────── 2 km route guard boundary ─────────────────────────

@pytest.mark.parametrize("atc_type,turn_info", [("fork right prepare", FORK_RIGHT), ("fork left prepare", FORK_LEFT),
                                                 ("turn right prepare", TURN_RIGHT), ("straight prepare", TG),
                                                 ("", FORK_RIGHT)])
@pytest.mark.parametrize("dist,blocked", [(1500, True), (1999, True), (2000, False), (2001, False), (4200, False)])
def test_two_km_route_guard_boundary(rig, atc_type, turn_info, dist, blocked):
  route(rig, atc_type, turn_info, dist)
  assert rig.run_until(S.ARMED, 8.0) != blocked
  assert ROUTE_MANEUVER_BLOCK_M == 2000.0


@pytest.mark.parametrize("dist,blocked", [(-199, True), (-200, False), (-1000, False)])
def test_passed_maneuver_window_is_unchanged_without_atc(rig, dist, blocked):
  route(rig, "none", FORK_RIGHT, dist)
  assert rig.run_until(S.ARMED, 8.0) != blocked


def test_route_guard_does_not_wait_for_the_overtake_to_reach_the_maneuver(rig):
  """Driving toward the fork: the guard takes over exactly when it comes within 2 km."""
  route(rig, "fork right prepare", dist=2600)
  assert rig.run_until(S.ARMED, 8.0)
  rig.carrot.xDistToTurn = 1999
  rig.step(frames(0.6))
  assert rig.ovt.state == S.IDLE
  assert rig.ovt.reason == "route maneuver"


# ───────────────────────── lost or abnormal distance ─────────────────────────

@pytest.mark.parametrize("atc_type,turn_info,dist", [
  ("fork right prepare", FORK_RIGHT, 2_000_000),      # corrupt distance
  ("fork right prepare", FORK_RIGHT, -2_000_000),
  ("fork right prepare", -1, 4200),                   # prepare without a route maneuver: inconsistent
  ("fork right prepare", 0, 4200),
  ("fork right prepare", FORK_RIGHT, -300),           # prepare behind the car: inconsistent
  ("", FORK_RIGHT, 2_000_000),                        # announced maneuver with a corrupt distance
])
def test_lost_or_abnormal_distance_blocks(rig, atc_type, turn_info, dist):
  route(rig, atc_type, turn_info, dist)
  assert not rig.run_until(S.ARMED, 8.0)


@pytest.mark.parametrize("value", [math.nan, math.inf, "x", None])
def test_unreadable_route_fields_block(value):
  class Carrot:
    atcType = "fork right prepare"
    xTurnInfo = FORK_RIGHT
    xDistToTurn = value
  assert AutoOvertake._route_blocks(Carrot())
  Carrot.xTurnInfo, Carrot.xDistToTurn = value, 4200
  assert AutoOvertake._route_blocks(Carrot())


def test_stale_navigation_still_stops_the_overtake(rig):
  """carrotMan freshness (modeld _auto_overtake_inputs_valid) is unchanged: a far prepare cannot keep a stale route."""
  route(rig, "fork right prepare", dist=4200)
  rig.to_signal_left()
  rig.overtake_inputs_valid = False
  rig.step()
  assert rig.ovt.state == S.IDLE
  assert rig.helper.lane_change_state != LCS.laneChangeStarting


# ───────────────────────── ATC while waiting / overtaking / returning ─────────────────────────

def test_atc_acting_while_armed_returns_to_idle_without_signaling(rig):
  route(rig, "fork right prepare", dist=4200)
  assert rig.run_until(S.ARMED, 8.0)
  route(rig, "fork right", dist=300)  # reroute: a near exit
  for _ in range(frames(1.)):
    rig.step()
    assert rig.ovt.state in (S.ARMED, S.IDLE)
    assert rig.helper.atc_blinker != 1
  assert rig.ovt.state == S.IDLE


@pytest.mark.parametrize("atc_type,dist", [("fork right", 300), ("fork left", 300), ("fork right canceled", 200),
                                           ("fork right prepare", 1500)])
def test_atc_during_signal_cancels_before_the_lane_change(rig, atc_type, dist):
  route(rig, "fork right prepare", dist=4200)
  rig.to_signal_left()
  route(rig, atc_type, dist=dist)
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "ATC has priority"
  for _ in range(frames(1.)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting


def test_far_prepare_during_signal_keeps_the_overtake(rig):
  rig.to_signal_left()
  route(rig, "fork right prepare", dist=3000)
  assert rig.run_until(S.CHANGING_LEFT, 4.0)


@pytest.mark.parametrize("atc_type", ["atc right", "fork left", "fork right"])
def test_atc_during_the_overtake_lane_change_keeps_the_existing_finishing_policy(rig, atc_type):
  """A lane change in progress is not interrupted: the lit overtake lamp makes an opposite ATC conflict (ignored)
  and a same-side ATC request continues the same change."""
  route(rig, "fork right prepare", dist=4200)
  rig.to_changing_left()
  rig.probability = .9
  route(rig, atc_type, dist=300)
  for _ in range(frames(1.5)):
    rig.step()
    assert rig.ovt.state == S.CHANGING_LEFT
    assert rig.helper.lane_change_state == LCS.laneChangeStarting
    assert rig.helper.atc_blinker == 1  # never flips to the ATC side mid-change


def test_atc_exit_still_takes_over_in_lane1(rig):
  route(rig, "fork right prepare", dist=4200)
  rig.to_passing()
  route(rig, "fork right", dist=300)
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "ATC exit has priority"


@pytest.mark.parametrize("dist,cancels", [(1999, True), (2000, False), (4200, False)])
def test_right_prepare_in_lane1_follows_the_route_guard(rig, dist, cancels):
  route(rig, "fork right prepare", dist=4200)
  rig.to_passing()
  rig.carrot.xDistToTurn = dist
  rig.step()
  assert (rig.ovt.state == S.IDLE) == cancels
  if cancels:
    assert rig.ovt.reason == "ATC exit has priority"
  else:
    assert rig.run_until(S.SIGNAL_RIGHT, 12.0)


@pytest.mark.parametrize("atc_type,dist,holds", [("fork left", 300, True), ("fork left prepare", 1500, True),
                                                 ("fork left prepare", 4200, False), ("fork left canceled", 200, False)])
def test_left_atc_in_return_wait(rig, atc_type, dist, holds):
  rig.to_passing()
  route(rig, atc_type, FORK_LEFT, dist)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  returned = rig.run_until(S.SIGNAL_RIGHT, 3.0)
  assert returned != holds
  if holds:
    assert rig.ovt.reason == "ATC left"


def test_right_atc_in_return_wait_cancels(rig):
  rig.to_passing()
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  route(rig, "fork right", dist=300)
  assert rig.step() == S.IDLE
  assert rig.ovt.reason == "ATC exit has priority"


def test_left_atc_while_signaling_the_return_goes_back_to_return_wait(rig):
  rig.to_passing()
  assert rig.run_until(S.SIGNAL_RIGHT, 15.0)
  route(rig, "fork left", FORK_LEFT, 300)
  assert rig.step() == S.RETURN_WAIT
  assert rig.ovt.reason == "ATC left"


# ───────────────────────── reroute / off route ─────────────────────────

def test_off_route_clears_the_prepare_and_the_overtake_continues(rig):
  route(rig, "fork right prepare", dist=4200)
  rig.to_signal_left()
  route(rig, "none", -1, 0)  # carrot_serv after an off-route / cleared guidance
  assert rig.run_until(S.CHANGING_LEFT, 4.0)


def test_reroute_to_a_near_maneuver_blocks_and_a_far_one_does_not(rig):
  route(rig, "fork right prepare", dist=4200)
  assert rig.run_until(S.ARMED, 8.0)
  route(rig, "turn left prepare", 1, 1200)  # new route: left turn 1.2 km ahead
  rig.step(frames(0.6))
  assert rig.ovt.state == S.IDLE
  route(rig, "fork left prepare", FORK_LEFT, 8000)  # rerouted again: far
  assert rig.run_until(S.ARMED, 8.0)


def test_atc_side_matching_uses_the_maneuver_side(monkeypatch):
  policy = AutoOvertake()

  class Carrot:
    xTurnInfo, xDistToTurn = FORK_RIGHT, 300
    atcType = "fork right"
  assert policy._atc_holds_side(Carrot(), "right")
  assert not policy._atc_holds_side(Carrot(), "left")
  Carrot.atcType = "fork right canceled"
  assert not policy._atc_holds_side(Carrot(), "right")
  Carrot.atcType, Carrot.xDistToTurn = "fork right prepare", 4200
  assert not policy._atc_holds_side(Carrot(), "right")
  Carrot.xDistToTurn = 1999
  assert policy._atc_holds_side(Carrot(), "right")
  assert ovt_module.ROUTE_DIST_PLAUSIBLE_M > 100_000
