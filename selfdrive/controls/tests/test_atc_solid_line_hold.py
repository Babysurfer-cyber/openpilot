"""A torque-free ATC lane change waits ATC_SOLID_HOLD_S after the last solid reading on that side.

See desire_lib/atc_line_hold.py. Reproduced before the hold: one yellow or unknown-color dashed frame between solid
right readings started a torque-free right ATC change, which went on after the line read solid again; at the last
lane, the next lane appearing started it across a line that read solid.
"""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_line_hold import (ATC_SOLID_HOLD_FRAMES, AtcSolidLineHold,
                                                                         is_solid)
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests.test_atc_right_admission import (BLUE_DASHED, EXECUTING, SOLID, WHITE_DASHED,
                                                                          YELLOW_DASHED, Rig)
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

WHITE_SOLID, DLM_INNER_SOLID, DLM_INNER_DASHED = 11, 14, 15
# Every dashed reading: inside and outside the right-side dashed-line admission (atc_admission.py).
DASHED_READINGS = (YELLOW_DASHED, 0, WHITE_DASHED, BLUE_DASHED, DLM_INNER_DASHED)
SOLID_READINGS = (SOLID, WHITE_SOLID, DLM_INNER_SOLID)


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


def never_starts(rig, seconds):
  for _ in range(frames(seconds)):
    assert rig.step() not in EXECUTING


def last_lane_then_next_lane_appears(rig):
  """The right lane is the last one (no outer line, ALC armed); then the next lane appears."""
  rig.outer_lane_open = False
  rig.model.laneLineProbs = [.95, .95, .95, 0.]
  rig.shift(0.)
  rig.step(30)
  rig.atc()
  assert rig.helper.auto_lane_change_enable
  rig.outer_lane_open = True
  rig.model.laneLineProbs = [.95] * 4
  rig.shift(0.)


# ───────────────────── the reproduced flicker ─────────────────────

@pytest.mark.parametrize('line', DASHED_READINGS)
@pytest.mark.parametrize('solid', SOLID_READINGS)
@pytest.mark.parametrize('dashed_frames', (1, 5, ATC_SOLID_HOLD_FRAMES - 1))
def test_dashed_readings_shorter_than_the_hold_between_solid_readings_never_start(rig, solid, line, dashed_frames):
  rig.solid(solid)
  rig.atc()
  rig.solid(line)
  for _ in range(dashed_frames):
    assert rig.step() not in EXECUTING
  rig.solid(solid)
  never_starts(rig, 3.)
  assert rig.helper.atc_line_hold.armed == BLINKER_NONE


# ───────────────────── a real solid -> dashed transition ─────────────────────

@pytest.mark.parametrize('line', DASHED_READINGS)
def test_solid_to_dashed_starts_when_the_hold_ends(rig, line):
  rig.atc()
  rig.solid(line)  # the first frame without a solid reading
  assert rig.frames_to_start() == ATC_SOLID_HOLD_FRAMES
  assert rig.helper.lane_change_atc_request


def test_a_solid_reading_during_the_hold_restarts_it(rig):
  rig.atc()
  rig.solid(WHITE_DASHED)
  never_starts(rig, .5)
  rig.solid(SOLID)
  assert rig.step() not in EXECUTING
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() == ATC_SOLID_HOLD_FRAMES


def test_the_restart_after_the_hold_keeps_every_start_condition(rig):
  rig.atc()
  rig.solid(WHITE_DASHED)
  rig.step(5)
  rig.blindspot()  # BSD (LaneChangeBsd=1) while the hold runs out
  never_starts(rig, 2.)
  rig.blindspot(False)
  # The BSD release is the next trigger: its 1 s hold and the dashed-line confirmation, as before.
  n = rig.frames_to_start()
  assert n is not None and n >= frames(1.)


# ───────────────────── the last lane ─────────────────────

@pytest.mark.parametrize('check', (0, 1, 2))
@pytest.mark.parametrize('solid', (WHITE_SOLID, SOLID))
def test_next_lane_appearing_does_not_cross_a_solid_reading_without_torque(monkeypatch, check, solid):
  rig = Rig(monkeypatch, LaneLineCheck=check)
  rig.solid(solid)
  last_lane_then_next_lane_appears(rig)
  assert rig.frames_to_start(3.) is None
  rig.solid(WHITE_DASHED)  # the line reads dashed: the change starts once the hold ends
  assert rig.frames_to_start() == ATC_SOLID_HOLD_FRAMES


@pytest.mark.parametrize('check', (0, 1, 2))
def test_next_lane_appearing_across_a_solid_reading_still_starts_with_torque(monkeypatch, check):
  rig = Rig(monkeypatch, LaneLineCheck=check)
  rig.solid(WHITE_SOLID)
  last_lane_then_next_lane_appears(rig)
  assert rig.frames_to_start(1., torque=1) is not None


@pytest.mark.parametrize('line', (0, 12))
def test_next_lane_appearing_without_a_solid_reading_is_not_delayed(monkeypatch, line):
  # 0: cars without OEM lane-type data; 12: an undecided white line.
  rig = Rig(monkeypatch)
  rig.solid(line)
  rig.step(ATC_SOLID_HOLD_FRAMES)
  last_lane_then_next_lane_appears(rig)
  n = rig.frames_to_start()
  assert n is not None and n < ATC_SOLID_HOLD_FRAMES


# ───────────────────── what the hold does not cover ─────────────────────

def test_torque_toward_the_change_starts_at_once_during_the_hold(rig):
  rig.atc()
  rig.solid(YELLOW_DASHED)
  assert rig.frames_to_start(.1, torque=1) == 1


def test_left_atc_with_torque_is_unchanged(monkeypatch):
  rig = Rig(monkeypatch, side='left')
  rig.atc()
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start(.1, torque=1) == 1


def test_one_touch_right_after_a_solid_reading_is_not_held(rig):
  rig.solid(WHITE_DASHED)
  rig.step()
  rig.tap()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting or rig.frames_to_start(.2) is not None
  assert not rig.helper.lane_change_atc_request


def test_lanechange_command_is_not_held(rig):
  rig.solid(WHITE_DASHED)
  rig.carrot.carrotCmd = 'LANECHANGE'
  rig.carrot.carrotArg = 'RIGHT'
  rig.carrot.carrotCmdIndex += 1
  assert rig.frames_to_start(1.) == 2  # preLaneChange, then the start (as before)


# ───────────────────── units ─────────────────────

@pytest.mark.parametrize('raw,solid', [
  (1, True), (11, True), (21, True), (31, True), (14, True), (24, True),
  (0, False), (10, False), (20, False), (30, False), (15, False), (35, False),
  (12, False), (13, False), (16, False), (17, False), (18, False), (-1, False),
])
def test_is_solid(raw, solid):
  assert is_solid(raw) == solid


def test_the_hold_counts_model_frames_since_the_last_solid_reading():
  hold = AtcSolidLineHold()
  assert not hold.held(BLINKER_LEFT) and not hold.held(BLINKER_RIGHT)  # nothing seen yet
  hold.update_lines(0, SOLID)
  assert hold.held(BLINKER_RIGHT) and not hold.held(BLINKER_LEFT)
  for _ in range(ATC_SOLID_HOLD_FRAMES - 1):
    hold.update_lines(0, YELLOW_DASHED)
    assert hold.held(BLINKER_RIGHT)
  hold.update_lines(0, YELLOW_DASHED)
  assert not hold.held(BLINKER_RIGHT)
  hold.update_lines(DLM_INNER_SOLID, YELLOW_DASHED)
  assert hold.held(BLINKER_LEFT) and not hold.held(BLINKER_RIGHT)


def test_release_is_once_on_the_frame_the_hold_ends():
  hold = AtcSolidLineHold()
  hold.update_lines(0, SOLID)
  hold.update_lines(0, YELLOW_DASHED)
  hold.arm(BLINKER_RIGHT)
  for _ in range(ATC_SOLID_HOLD_FRAMES - 2):
    hold.update_lines(0, YELLOW_DASHED)
    assert not hold.release(BLINKER_RIGHT, True)
  hold.update_lines(0, YELLOW_DASHED)
  assert hold.release(BLINKER_RIGHT, True)
  hold.update_lines(0, YELLOW_DASHED)
  assert not hold.release(BLINKER_RIGHT, True)


@pytest.mark.parametrize('change', ('solid_again', 'direction', 'scope'))
def test_release_disarms(change):
  hold = AtcSolidLineHold()
  hold.update_lines(0, SOLID)
  hold.arm(BLINKER_RIGHT)
  hold.update_lines(0, SOLID if change == 'solid_again' else YELLOW_DASHED)
  direction = BLINKER_LEFT if change == 'direction' else BLINKER_RIGHT
  assert not hold.release(direction, change != 'scope')
  assert hold.armed == BLINKER_NONE
  for _ in range(2 * ATC_SOLID_HOLD_FRAMES):
    hold.update_lines(0, YELLOW_DASHED)
    assert not hold.release(BLINKER_RIGHT, True)
