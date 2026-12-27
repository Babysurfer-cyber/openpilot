"""An exit on the guided side before the route's own exit holds the torque-free ATC start (desire_lib/atc_earlier_exit.py)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_earlier_exit import (
  END_MARGIN_M, EXIT_BRANCH, EXIT_LANE, LANE_SEARCH_M, MIN_GAP_M, ROUTE_WINDOW_M, START_MARGIN_M,
  earlier_exit_hold, earlier_exit_zones, into_exit_lane)
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMISSION_CONFIRM_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, LANE_CHANGE_WAIT_NONE
from openpilot.selfdrive.controls.tests.test_atc_right_admission import EXECUTING, SOLID, WHITE_DASHED, Rig
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

UNKNOWN_LANE = SimpleNamespace(physical_lane=0, map_lane_count=0)
WHITE_UNDECIDED = 12


def branch(distance, side=BLINKER_RIGHT):
  return SimpleNamespace(source=EXIT_BRANCH, side=side, distance=distance, length=0.)


def lane(distance, length=150.):
  return SimpleNamespace(source=EXIT_LANE, side=0, distance=distance, length=length)


def hold(points, distance, atc_type='fork right', lanes=UNKNOWN_LANE):
  return earlier_exit_hold(atc_type, SimpleNamespace(xDistToTurn=distance), SimpleNamespace(vehicleNaviExitPoints=points), lanes)


# ───────────────────── the zone ─────────────────────

def test_the_zone_covers_the_earlier_exit_lane_and_its_branch():
  points = [lane(70), branch(200), lane(310), branch(440)]
  assert earlier_exit_zones(points, 440, BLINKER_RIGHT) == [(70 - START_MARGIN_M, 200 + END_MARGIN_M)]


def test_without_a_lane_the_whole_search_distance_counts():
  assert earlier_exit_zones([branch(500), branch(900)], 900, BLINKER_RIGHT) == [
    (500 - LANE_SEARCH_M - START_MARGIN_M, 500 + END_MARGIN_M)]


def test_each_exit_uses_the_last_lane_before_its_own_branch():
  points = [lane(100), branch(250), lane(300), branch(450), lane(700), branch(850)]
  assert earlier_exit_zones(points, 850, BLINKER_RIGHT) == [
    (100 - START_MARGIN_M, 250 + END_MARGIN_M), (300 - START_MARGIN_M, 450 + END_MARGIN_M)]


@pytest.mark.parametrize('points,guide,side', [
  ([lane(70), branch(200)], 200, BLINKER_RIGHT),  # only the own exit
  ([branch(200), branch(200 + MIN_GAP_M)], 200 + MIN_GAP_M, BLINKER_RIGHT),  # one exit in two frames
  ([branch(200, BLINKER_LEFT), branch(440)], 440, BLINKER_RIGHT),  # the other side
  ([branch(200), branch(440, BLINKER_LEFT)], 440, BLINKER_LEFT),
  ([branch(200), branch(440)], 200, BLINKER_RIGHT),  # the route takes the first one
  ([branch(80), branch(300)], 300 + ROUTE_WINDOW_M + 1, BLINKER_RIGHT),  # the guided exit is not in the list
  ([branch(200, 0), branch(440)], 440, BLINKER_RIGHT),  # unknown side
  ([lane(70)], 200, BLINKER_RIGHT),
  ([], 200, BLINKER_RIGHT),
])
def test_no_zone(points, guide, side):
  assert earlier_exit_zones(points, guide, side) == []


@pytest.mark.parametrize('own,held', [(START_MARGIN_M + 1, False), (START_MARGIN_M, True), (0, True)])
def test_the_hold_starts_before_the_lane(own, held):
  assert hold([lane(own), branch(own + 130), branch(own + 370)], own + 370) == held


@pytest.mark.parametrize('passed,held', [(0, True), (END_MARGIN_M, True), (END_MARGIN_M + 1, False)])
def test_the_hold_ends_behind_the_branch(passed, held):
  assert hold([lane(-passed - 130), branch(-passed), branch(240 - passed)], 240 - passed) == held


@pytest.mark.parametrize('atc_type,held', [('fork right', True), ('fork left', False), ('atc right', False),
                                           ('turn right', False), ('none', False), ('', False)])
def test_only_exit_guidance_on_that_side(atc_type, held):
  assert hold([branch(100), branch(340)], 340, atc_type) == held
  mirrored = {'fork right': 'fork left', 'fork left': 'fork right'}.get(atc_type, atc_type)
  assert hold([branch(100, BLINKER_LEFT), branch(340, BLINKER_LEFT)], 340, mirrored) == held


@pytest.mark.parametrize('physical,count,right,left', [
  (0, 0, True, True), (0, 3, True, True), (2, 0, True, True), (4, 3, True, True),  # unknown: the outermost lane
  (1, 1, True, True), (1, 3, False, True), (2, 3, True, True), (3, 3, True, False),
])
def test_into_the_outermost_lane(physical, count, right, left):
  assert into_exit_lane(physical, count, BLINKER_RIGHT) == right
  assert into_exit_lane(physical, count, BLINKER_LEFT) == left


def test_a_change_between_through_lanes_is_not_held():
  points = [branch(100), branch(340)]
  assert not hold(points, 340, lanes=SimpleNamespace(physical_lane=1, map_lane_count=4))
  assert hold(points, 340, lanes=SimpleNamespace(physical_lane=3, map_lane_count=4))


# ───────────────────── DesireHelper ─────────────────────

def approach(monkeypatch, branches=(100, 340), atc_type='fork right', side='right', **params):
  rig = Rig(monkeypatch, side=side, **params)
  exits(rig, branches)
  rig.carrot.atcType = atc_type
  assert rig.step(10) == LCS.preLaneChange
  return rig


def exits(rig, branches, guide=None):
  """Exits on the rig's side; the guidance is for the last one."""
  side = BLINKER_LEFT if rig.side == 'left' else BLINKER_RIGHT
  rig.state.vehicleNaviExitPoints = [{'source': EXIT_BRANCH, 'side': side, 'distance': d} for d in branches]
  rig.carrot.xDistToTurn = int(guide if guide is not None else branches[-1])


def test_the_start_waits_for_the_own_exit(monkeypatch):
  rig = approach(monkeypatch)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() is None
  assert rig.helper.atc_blinker == BLINKER_RIGHT  # the signal stays on
  assert rig.helper.lane_change_atc_request is False
  exits(rig, (-END_MARGIN_M - 1, 209))
  assert rig.frames_to_start() == 1  # the same dashed line has been confirmed all along
  assert rig.helper.lane_change_atc_request


def test_the_own_exit_alone_starts_as_before(monkeypatch):
  def start(branches):
    rig = approach(monkeypatch, branches)
    rig.solid(WHITE_DASHED)
    return rig.frames_to_start()
  assert start((340,)) == start((340 - MIN_GAP_M, 340)) == ADMISSION_CONFIRM_FRAMES
  rig = Rig(monkeypatch)
  rig.carrot.atcType = 'fork right'
  rig.step(10)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES  # no list


def test_torque_by_the_driver_starts_as_before(monkeypatch):
  rig = approach(monkeypatch)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start(1.) is None
  assert rig.frames_to_start(.1, torque=1) == 1


def test_the_driver_is_not_asked_for_torque(monkeypatch):
  rig = approach(monkeypatch)
  rig.solid(WHITE_UNDECIDED)
  rig.step(40)
  assert rig.helper.lane_change_wait_reason != LANE_CHANGE_WAIT_NONE  # no "Steer Right to Start"
  assert not rig.helper.lane_change_torque_required
  exits(rig, (-END_MARGIN_M - 1, 209))
  rig.step(40)
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE
  assert rig.helper.lane_change_torque_required


@pytest.mark.parametrize('line', (SOLID, WHITE_UNDECIDED, 0))
def test_a_line_that_is_no_longer_dashed_does_not_start_behind_the_earlier_exit(monkeypatch, line):
  rig = approach(monkeypatch)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start(1.) is None
  rig.solid(line)
  rig.step(5)
  exits(rig, (-END_MARGIN_M - 1, 209))
  assert rig.frames_to_start(3.) is None
  rig.solid(SOLID)
  rig.step(5)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES  # the own exit lane


def test_bsd_during_the_hold_still_blocks_behind_the_earlier_exit(monkeypatch):
  rig = approach(monkeypatch)
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start(1.) is None
  rig.blindspot()
  exits(rig, (-END_MARGIN_M - 1, 209))
  for _ in range(frames(2.)):
    assert rig.step() not in EXECUTING


def test_the_lamp_and_delay_wait_do_not_bypass_the_hold(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeDelay=10)
  rig.state.blinkerLampMonitorAvailable = rig.state.blinkerLampFeedbackValid = True
  exits(rig, (100, 340))
  rig.carrot.atcType = 'fork right'
  rig.step(10)
  rig.solid(WHITE_DASHED)
  rig.step(20)
  rig.lamps(True)
  assert rig.frames_to_start(4.) is None
  exits(rig, (-END_MARGIN_M - 1, 209))
  assert rig.frames_to_start() == 1


def test_a_lane_that_opened_at_the_earlier_exit_does_not_start_behind_it(monkeypatch):
  """No OEM line type: the new lane armed the start while the lamp was not lit yet. It was the lane of the other exit."""
  rig = Rig(monkeypatch, initial_line=0)
  rig.state.blinkerLampMonitorAvailable = rig.state.blinkerLampFeedbackValid = True
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(40)
  exits(rig, (100, 340))
  rig.carrot.atcType = 'fork right'
  rig.step(10)
  rig.outer_lane_open = True
  rig.shift(0.)
  rig.step(20)
  rig.lamps(True)
  assert rig.frames_to_start(2.) is None
  exits(rig, (-END_MARGIN_M - 1, 209))
  assert rig.frames_to_start(2.) is None
  assert rig.frames_to_start(.1, torque=1) == 1


def test_left_exit_guidance_is_held_the_same_way(monkeypatch):
  rig = approach(monkeypatch, atc_type='fork left', side='left')
  rig.solid(WHITE_DASHED)
  rig.step(40)
  assert not rig.helper.lane_change_torque_required
  assert rig.helper.lane_change_wait_reason != LANE_CHANGE_WAIT_NONE
  assert rig.frames_to_start(.1, torque=1) == 1


def test_a_started_change_is_not_canceled(monkeypatch):
  rig = approach(monkeypatch, (340,))
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() is not None
  exits(rig, (100, 340))
  assert rig.step(5) == LCS.laneChangeStarting


def test_the_drivers_own_request_is_not_held(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)
  exits(rig, (100, 340))
  rig.carrot.atcType = 'fork right'
  rig.step(20)
  assert rig.helper.atc_earlier_exit
  rig.tap()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting or rig.frames_to_start(.2) is not None
  assert not rig.helper.atc_earlier_exit


def test_the_hold_is_logged_once_each_way(monkeypatch):
  rig = Rig(monkeypatch)
  rig.carrot.atcType = 'fork right'
  rig.step(10)
  logs = []
  for branches in ((100, 340), (-END_MARGIN_M - 1, 209)):
    exits(rig, branches)
    for _ in range(20):
      rig.step()
      logs.append(rig.helper.desireLog)
  for text in ('start held', 'passed'):
    assert sum(f'earlier exit on this side, {text}' in x for x in logs) == 1
