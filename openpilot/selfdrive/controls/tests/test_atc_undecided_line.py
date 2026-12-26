"""Right exit (ATC "fork right") across a line the OEM camera has not decided yet: torque starts it, nothing else does.

See desire_lib/atc_admission.py (owner decision 2026-12-26). A solid line, the target lane, BSD, the lamp confirmation
and LaneChangeDelay keep blocking as before.
"""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMISSION_CONFIRM_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.constants import LANE_CHANGE_WAIT_NONE
from openpilot.selfdrive.controls.tests.test_atc_right_admission import EXECUTING, SOLID, WHITE_DASHED, Rig
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

WHITE_UNDECIDED, NO_COLOR_UNDECIDED, BLUE_UNDECIDED, DLM_UNDECIDED = 12, 2, 32, 16
UNDECIDED = (WHITE_UNDECIDED, NO_COLOR_UNDECIDED, BLUE_UNDECIDED, DLM_UNDECIDED)
YELLOW_UNDECIDED, ROAD_EDGE, BARRIER = 22, 13, 18


def waiting(monkeypatch, atc_type='fork right', side='right', line=WHITE_UNDECIDED, **params):
  """An ATC request that has waited behind a solid line, which the camera then reports as `line`."""
  rig = Rig(monkeypatch, side=side, **params)
  rig.carrot.atcType = atc_type
  assert rig.step(10) == LCS.preLaneChange
  rig.solid(line)
  return rig


@pytest.mark.parametrize('line', UNDECIDED)
def test_torque_starts_the_right_exit_on_a_lasting_undecided_line(monkeypatch, line):
  rig = waiting(monkeypatch, line=line)
  assert rig.frames_to_start(2., torque=0) is None
  assert rig.helper.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE  # "Steer Right to Start"
  assert rig.frames_to_start(.1, torque=1) == 1
  assert rig.helper.lane_change_atc_request


def test_torque_waits_until_the_line_has_stayed_undecided(monkeypatch):
  rig = waiting(monkeypatch)
  assert rig.frames_to_start(torque=1) == ADMISSION_CONFIRM_FRAMES


def test_an_undecided_flicker_in_a_solid_line_never_starts(monkeypatch):
  rig = waiting(monkeypatch, line=SOLID)
  for _ in range(20):
    for line, n in ((WHITE_UNDECIDED, ADMISSION_CONFIRM_FRAMES - 1), (SOLID, 1)):
      rig.solid(line)
      assert rig.frames_to_start(n * .05, torque=1) is None


@pytest.mark.parametrize('line', (SOLID, YELLOW_UNDECIDED, ROAD_EDGE, BARRIER))
def test_solid_yellow_and_edge_lines_still_block_torque(monkeypatch, line):
  rig = waiting(monkeypatch)
  rig.step(20)
  rig.solid(line)
  assert rig.frames_to_start(2., torque=1) is None


def test_opposite_torque_does_not_start(monkeypatch):
  rig = waiting(monkeypatch)
  rig.step(20)
  assert rig.frames_to_start(.5, torque=-1) is None


@pytest.mark.parametrize('atc_type,side', (('atc right', 'right'), ('fork left', 'left'), ('atc left', 'left')))
def test_only_the_right_exit_is_released(monkeypatch, atc_type, side):
  rig = waiting(monkeypatch, atc_type=atc_type, side=side)
  rig.step(20)
  assert rig.frames_to_start(2., torque=1) is None


def test_one_touch_is_not_released(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_UNDECIDED)
  rig.tap()
  assert rig.frames_to_start(2., torque=1) is None


def test_the_target_lane_and_bsd_still_block_torque(monkeypatch):
  rig = waiting(monkeypatch)
  rig.step(20)
  rig.blindspot()
  assert rig.frames_to_start(1., torque=1) is None
  rig.blindspot(False)
  n = rig.frames_to_start(torque=1)
  assert n is not None and n >= frames(1.) - 1  # after the BSD hold


def test_no_lane_beside_the_car_blocks_torque(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_UNDECIDED)
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(40)
  rig.carrot.atcType = 'fork right'
  assert rig.step(10) == LCS.preLaneChange
  assert rig.frames_to_start(2., torque=1) is None


@pytest.mark.parametrize('loss', ('lane_info', 'car_state', 'can'))
def test_a_stale_line_reading_is_not_undecided(monkeypatch, loss):
  rig = waiting(monkeypatch)
  rig.step(20)
  if loss == 'lane_info':
    rig.state.laneLineInfoValid = False
  elif loss == 'car_state':
    rig.bsd_fresh = False
  else:
    rig.state.canValid = False
  assert rig.frames_to_start(1., torque=1) is None


def test_the_lamp_confirmation_still_comes_first(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_UNDECIDED)
  rig.state.blinkerLampMonitorAvailable = rig.state.blinkerLampFeedbackValid = True
  rig.carrot.atcType = 'fork right'
  assert rig.step(20) == LCS.preLaneChange
  assert rig.frames_to_start(1., torque=1) is None  # the requested lamp is not lit
  rig.lamps(True)
  assert rig.frames_to_start(1., torque=1) is not None


def test_the_dashed_line_start_is_unchanged(monkeypatch):
  rig = waiting(monkeypatch)
  assert rig.frames_to_start(1.) is None
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES  # without torque, as before


def test_undecided_does_not_reopen_the_line_for_a_torque_free_start(monkeypatch):
  """A blocked target lane that clears while the line is undecided is not a start (block_released_auto)."""
  rig = waiting(monkeypatch)
  rig.step(20)
  rig.blindspot()
  rig.step(20)
  rig.blindspot(False)
  for _ in range(frames(3.)):
    assert rig.step() not in EXECUTING
