"""Torque-free ATC checks the current line and sustained admission without a separate delay after a solid."""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMISSION_CONFIRM_FRAMES, is_solid
from openpilot.selfdrive.controls.tests.test_atc_right_admission import (BLUE_DASHED, EXECUTING, SOLID, WHITE_DASHED,
                                                                          YELLOW_DASHED, Rig)
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

WHITE_SOLID, DLM_INNER_SOLID, DLM_INNER_DASHED = 11, 14, 15
# Every dashed reading: inside and outside the right-side dashed-line admission (atc_admission.py).
DASHED_READINGS = (WHITE_DASHED, BLUE_DASHED, DLM_INNER_DASHED)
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

@pytest.mark.parametrize('line', (*DASHED_READINGS, YELLOW_DASHED, 0))
@pytest.mark.parametrize('solid', SOLID_READINGS)
@pytest.mark.parametrize('dashed_frames', (1, 3, ADMISSION_CONFIRM_FRAMES - 1))
def test_dashed_readings_shorter_than_the_confirmation_between_solid_readings_never_start(rig, solid, line, dashed_frames):
  rig.solid(solid)
  rig.atc()
  rig.solid(line)
  for _ in range(dashed_frames):
    assert rig.step() not in EXECUTING
  rig.solid(solid)
  never_starts(rig, 3.)
  assert not rig.helper.atc_right_admission.armed


# ───────────────────── a real solid -> dashed transition ─────────────────────

@pytest.mark.parametrize('line', DASHED_READINGS)
def test_solid_to_dashed_starts_after_admission_alone(rig, line):
  rig.atc()
  rig.solid(line)  # the first frame without a solid reading
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES
  assert rig.helper.lane_change_atc_request


@pytest.mark.parametrize('atc_type', ['fork right', 'atc right'])
def test_start_on_the_sixth_clear_frame_even_after_a_solid(rig, atc_type):
  rig.carrot.atcType = atc_type
  assert rig.step(10) == LCS.preLaneChange
  rig.solid(DLM_INNER_DASHED)
  for _ in range(frames(.3) - 1):
    assert rig.step() == LCS.preLaneChange
  assert rig.step() == LCS.laneChangeStarting
  assert rig.helper.lane_change_atc_request


def test_a_solid_reading_during_confirmation_restarts_it(rig):
  rig.atc()
  rig.solid(WHITE_DASHED)
  for _ in range(ADMISSION_CONFIRM_FRAMES - 1):
    assert rig.step() not in EXECUTING
  rig.solid(SOLID)
  assert rig.step() not in EXECUTING
  rig.solid(WHITE_DASHED)
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES


def test_the_restart_after_the_confirmation_keeps_every_start_condition(rig):
  rig.atc()
  rig.solid(WHITE_DASHED)
  rig.step(5)
  rig.blindspot()  # BSD (LaneChangeBsd=1) before admission completes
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
  rig.solid(WHITE_DASHED)  # the line reads dashed: the change starts after the full admission
  assert rig.frames_to_start() == ADMISSION_CONFIRM_FRAMES


@pytest.mark.parametrize('check', (0, 1, 2))
def test_next_lane_appearing_across_a_solid_reading_still_starts_with_torque(monkeypatch, check):
  rig = Rig(monkeypatch, LaneLineCheck=check)
  rig.solid(WHITE_SOLID)
  last_lane_then_next_lane_appears(rig)
  assert rig.frames_to_start(1., torque=1) is not None


@pytest.mark.parametrize('line', (0, 12))
def test_next_lane_appearing_without_a_solid_reading_is_not_delayed(monkeypatch, line):
  # 0: cars without OEM lane-type data; 12: an undecided white line.
  rig = Rig(monkeypatch, initial_line=line)
  rig.step(20)
  last_lane_then_next_lane_appears(rig)
  n = rig.frames_to_start()
  assert n is not None and n < frames(1.)


# ───────────────────── what the hold does not cover ─────────────────────

def test_torque_toward_the_change_starts_at_once_after_a_solid(rig):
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


@pytest.mark.parametrize('line', [0, 12, 20, 25])
def test_unconfirmed_line_does_not_bypass_admission_on_lane_opening(rig, line):
  last_lane_then_next_lane_appears(rig)
  rig.solid(line)
  never_starts(rig, 3.)


def test_cancel_before_confirmation_discards_the_pending_change(rig):
  rig.atc()
  rig.solid(WHITE_DASHED)
  rig.step(ADMISSION_CONFIRM_FRAMES - 1)
  rig.carrot.atcType = ''
  never_starts(rig, 2.)
  assert not rig.helper.atc_right_admission.armed
