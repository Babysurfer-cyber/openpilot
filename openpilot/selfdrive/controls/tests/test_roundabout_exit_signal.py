"""Right turn signal at a roundabout exit of the stock route (carrotMan.atcRoundaboutExit): the lamp and nothing else.

Owner decision 2026-12-26: no lane change, no turn desire and no slowdown come from it.
"""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.blinker_owner import LampOwner
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests.test_atc_right_admission import Rig
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS
from openpilot.cereal import log

WHITE_DASHED = 10


@pytest.fixture
def rig(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)
  rig.state.blinkerLampMonitorAvailable = rig.state.blinkerLampFeedbackValid = True
  rig.step(5)
  assert rig.helper.atc_blinker == BLINKER_NONE
  return rig


def exit_ahead(rig, on=True, n=1):
  rig.carrot.atcRoundaboutExit = on
  rig.step(n)
  return rig.helper.atc_blinker


def light(rig, left=False, right=False):
  rig.state.leftBlinker = rig.state.leftBlinkerLampRaw = left
  rig.state.rightBlinker = rig.state.rightBlinkerLampRaw = right


def test_only_the_lamp_is_requested(rig):
  assert exit_ahead(rig) == BLINKER_RIGHT
  assert rig.helper.atc_owner_event == "ATC: roundabout exit, right signal only"
  light(rig, right=True)
  for torque in (0, 1, 0):  # an open dashed line beside the car, and the driver's hand on the wheel
    rig.torque(torque)
    for _ in range(40):
      assert exit_ahead(rig) == BLINKER_RIGHT
      assert rig.helper.lane_change_state == LCS.off and rig.helper.desire == log.Desire.none
  assert not rig.helper.lane_change_atc_request
  assert rig.helper.blinker_owner.owner[BLINKER_RIGHT] == LampOwner.ATC
  assert exit_ahead(rig, on=False) == BLINKER_NONE


def test_it_goes_on_without_a_gap_when_the_right_turn_takes_over(rig):
  exit_ahead(rig, n=20)
  light(rig, right=True)
  rig.step(20)
  rig.carrot.atcType, rig.carrot.xTurnInfo, rig.carrot.xDistToTurn = 'turn right', 2, 12
  lamps = []
  for _ in range(20):
    rig.step()
    lamps.append(rig.helper.atc_blinker)
  assert set(lamps) == {BLINKER_RIGHT}
  assert rig.helper.desire == log.Desire.turnRight  # the turn itself works as before
  rig.carrot.atcRoundaboutExit = False
  rig.step()
  assert rig.helper.atc_blinker == BLINKER_RIGHT


def test_a_stale_navigation_message_requests_nothing(rig):
  update = rig.helper.update
  exit_ahead(rig)
  rig.helper.update = lambda *args, **kwargs: update(*args, carrot_man_fresh=False, **kwargs)
  assert exit_ahead(rig) == BLINKER_NONE


@pytest.mark.parametrize('hazard', (False, True))
def test_the_driver_changing_to_left_or_hazard_ends_it_for_this_exit(rig, hazard):
  exit_ahead(rig, n=10)
  light(rig, left=True, right=hazard)
  rig.state.blinkerLever = 0 if hazard else 1
  assert exit_ahead(rig) == BLINKER_NONE
  light(rig)
  rig.state.blinkerLever = 0
  assert exit_ahead(rig, n=20) == BLINKER_NONE
  exit_ahead(rig, on=False)
  assert exit_ahead(rig) == BLINKER_RIGHT  # the next roundabout


def test_the_left_signal_of_the_entry_only_delays_it(rig):
  light(rig, left=True)
  assert exit_ahead(rig, n=20) == BLINKER_NONE
  light(rig)
  assert exit_ahead(rig) == BLINKER_RIGHT


def test_the_lever_comes_first(rig):
  rig.state.blinkerLever = 1
  assert exit_ahead(rig) == BLINKER_NONE
  rig.state.blinkerLever = 0
  assert exit_ahead(rig) == BLINKER_RIGHT


def test_a_left_guidance_item_comes_first(rig):
  rig.carrot.atcType, rig.carrot.xTurnInfo, rig.carrot.xDistToTurn = 'turn left', 1, 20
  assert exit_ahead(rig, n=5) == BLINKER_LEFT


def test_a_lane_change_comes_first(rig):
  rig.tap()
  rig.torque(1)
  for _ in range(100):
    if rig.step() == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert exit_ahead(rig) == BLINKER_NONE
