"""modelV2.meta.laneChangeTorqueRequired and its double tap: whenever only the driver's torque starts the change.

Sound only. The start gates are covered by test_atc_right_admission, test_atc_undecided_line and others.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.desire_helper import TORQUE_ONLY_CUE_FRAMES
from openpilot.selfdrive.controls.tests.test_atc_right_admission import BLUE_DASHED, SOLID, WHITE_DASHED, YELLOW_DASHED, Rig, dashed
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.lane_change_alert import lane_change_event
from openpilot.selfdrive.selfdrived.overtake_announce import OvertakeTorqueAnnouncer
from openpilot.selfdrive.ui.soundd import LANE_TORQUE_SOUND, Soundd

AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
UNDECIDED = 12


class SubMasterStub(dict):
  updated = {'selfdriveState': True, 'carrotMan': True}


def cue_frames(rig, seconds):
  """Frames (from 1) on which the torque request was reported."""
  return [n for n in range(1, frames(seconds) + 1) if rig.step() is not None and rig.helper.lane_change_torque_required]


@pytest.mark.parametrize('kind', ('atc right', 'fork right'))
@pytest.mark.parametrize('line', (WHITE_DASHED, BLUE_DASHED, YELLOW_DASHED))
def test_right_atc_toward_an_existing_lane_asks_for_torque(monkeypatch, kind, line):
  rig = Rig(monkeypatch, initial_line=line)
  rig.carrot.atcType = kind
  cues = cue_frames(rig, 6.)
  assert rig.helper.lane_change_state == LCS.preLaneChange  # nothing starts it but torque
  assert TORQUE_ONLY_CUE_FRAMES <= cues[0] <= TORQUE_ONLY_CUE_FRAMES + 3
  assert cues == list(range(cues[0], frames(6.) + 1))
  assert rig.frames_to_start(1., torque=1) is not None
  assert not rig.helper.lane_change_torque_required


@pytest.mark.parametrize('undecided', (0, 0.2, 2.))
def test_no_cue_when_the_dashed_line_starts_the_change_by_itself(monkeypatch, undecided):
  rig = Rig(monkeypatch, initial_line=SOLID)
  rig.atc()
  if undecided:
    rig.solid(UNDECIDED)
    assert cue_frames(rig, undecided) == []  # torque cannot start this one yet
  dashed(rig)
  for _ in range(frames(4.)):
    if rig.step() == LCS.laneChangeStarting:
      return
    assert not rig.helper.lane_change_torque_required
  pytest.fail("the known dashed line did not start the change")


@pytest.mark.parametrize('kind', ('atc right', 'fork right'))
@pytest.mark.parametrize('line', (YELLOW_DASHED, 25))
def test_an_armed_start_held_by_the_line_asks_for_torque(monkeypatch, kind, line):
  rig = Rig(monkeypatch, initial_line=SOLID)
  rig.carrot.atcType = kind
  assert cue_frames(rig, 1.) == []   # a solid line stays silent
  rig.solid(line)   # solid -> dashed arms the start, which a yellow line never confirms
  cues = cue_frames(rig, 6.)
  assert rig.helper.atc_right_admission.armed and rig.helper.lane_change_state == LCS.preLaneChange
  assert TORQUE_ONLY_CUE_FRAMES <= cues[0] <= TORQUE_ONLY_CUE_FRAMES + 3
  assert cues == list(range(cues[0], frames(6.) + 1))
  assert rig.frames_to_start(1., torque=1) is not None


def test_a_wait_without_an_armed_start_asks_with_a_car_ahead_too(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)   # nothing but torque starts this one, whatever the car does
  rig.state.vEgo = 30.
  rig.front(12.)
  rig.carrot.atcType = 'atc right'
  assert cue_frames(rig, 2.)


@pytest.mark.parametrize('distance,v_rel', ((12., 0.), (40., -12.)), ids=('too close', 'closing in'))
def test_no_cue_while_an_armed_start_waits_for_the_car_ahead(monkeypatch, distance, v_rel):
  rig = Rig(monkeypatch, initial_line=SOLID)
  rig.state.vEgo = 30.
  rig.front(distance, v_rel)
  rig.atc()
  dashed(rig)
  assert cue_frames(rig, 3.) == [] and rig.helper.lane_change_state == LCS.preLaneChange
  rig.clear_front()
  assert rig.frames_to_start(1.) is not None   # by itself
  rig = Rig(monkeypatch, initial_line=SOLID)
  rig.atc()
  rig.radar_fresh = False   # an unknown road ahead is no reason to ask either
  dashed(rig)
  assert cue_frames(rig, 3.) == []


def test_no_cue_while_the_right_change_cannot_start(monkeypatch):
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)
  rig.blindspot()
  rig.carrot.atcType = 'atc right'
  assert cue_frames(rig, 3.) == []
  rig.blindspot(False)
  for _ in range(frames(4.)):   # the release arms the torque-free start, so it stays silent
    if rig.step() == LCS.laneChangeStarting:
      return
    assert not rig.helper.lane_change_torque_required
  pytest.fail("the blind-spot release did not start the change")


def test_no_cue_across_a_solid_line_or_without_steering(monkeypatch):
  rig = Rig(monkeypatch, initial_line=SOLID, LaneLineCheck=2)
  rig.carrot.atcType = 'atc right'
  assert cue_frames(rig, 3.) == []
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)
  rig.active = False
  rig.carrot.atcType = 'atc right'
  assert cue_frames(rig, 3.) == []


@pytest.mark.parametrize('side', ('left', 'right'))
@pytest.mark.parametrize('line', (UNDECIDED, 2, 6, 16, 32))
def test_one_touch_at_an_undecided_line_asks_for_torque(monkeypatch, side, line):
  rig = Rig(monkeypatch, side=side, initial_line=line, LaneLineCheck=2)
  rig.tap()
  cues = cue_frames(rig, 2.)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert TORQUE_ONLY_CUE_FRAMES - 2 <= cues[0] <= TORQUE_ONLY_CUE_FRAMES + 3
  assert cues == list(range(cues[0], frames(2.) + 1))
  assert rig.frames_to_start(1., torque=1) is not None
  assert not rig.helper.lane_change_torque_required


def test_one_touch_stays_silent_when_the_line_turns_dashed_or_a_car_is_beside(monkeypatch):
  rig = Rig(monkeypatch, initial_line=UNDECIDED, LaneLineCheck=2)
  rig.tap()
  assert cue_frames(rig, 0.3) == []
  dashed(rig)
  assert rig.step() == LCS.laneChangeStarting   # by itself, as before
  rig = Rig(monkeypatch, initial_line=UNDECIDED, LaneLineCheck=2)
  rig.blindspot()
  rig.tap()
  assert cue_frames(rig, 2.) == []
  rig = Rig(monkeypatch, initial_line=UNDECIDED, LaneLineCheck=2)
  rig.tap()
  assert cue_frames(rig, 1.)
  rig.helper.right.side_object_detected = True
  monkeypatch.setattr(type(rig.helper.right), 'update_obstacles', lambda *args, **kwargs: None)
  assert cue_frames(rig, 1.) == []


@pytest.mark.parametrize('check', (0, 1, 2))
def test_one_touch_at_a_solid_line_stays_silent(monkeypatch, check):
  rig = Rig(monkeypatch, initial_line=11, LaneLineCheck=check)
  rig.tap()
  assert cue_frames(rig, 2.) == []


def test_left_atc_and_the_torque_setting_ask_at_once(monkeypatch):
  for side, need in (('left', 0), ('right', 1)):
    rig = Rig(monkeypatch, side=side, initial_line=WHITE_DASHED, LaneChangeNeedTorque=need)
    rig.carrot.atcType = 'atc ' + side
    assert cue_frames(rig, 1.)[0] < TORQUE_ONLY_CUE_FRAMES


@pytest.mark.parametrize('alert_types', ([ET.PERMANENT], [ET.PERMANENT, ET.WARNING]), ids=('cruise off', 'cruise on'))
def test_one_tap_reaches_the_speaker_with_cruise_on_or_off(monkeypatch, alert_types):
  # selfdrived creates warning alerts only while cruise is engaged; steering assist alone also changes lanes
  rig = Rig(monkeypatch, initial_line=WHITE_DASHED)
  rig.carrot.atcType = 'fork right'
  announcer, manager, events = OvertakeTorqueAnnouncer(), AlertManager(), Events()
  soundd = Soundd.__new__(Soundd)
  soundd.current_alert, soundd.current_alert_type, soundd.current_sound_frame = AudibleAlert.none, '', 0
  soundd.carrot_count_down, soundd.loaded_sounds = 100, {LANE_TORQUE_SOUND: np.ones(10)}
  taps, frame, last = 0, 0, AudibleAlert.none
  for _ in range(frames(5.)):
    rig.step()
    helper = rig.helper
    meta = log.ModelDataV2.new_message().meta
    meta.laneChangeState, meta.laneChangeDirection = helper.lane_change_state, helper.lane_change_direction
    meta.laneChangeWaitReason = helper.lane_change_wait_reason
    meta.laneChangeTorqueRequired = helper.lane_change_torque_required
    for cycle in range(5):   # selfdrived runs five times per model frame
      events.clear()
      event = lane_change_event(meta.laneChangeState, meta.laneChangeDirection, meta.laneChangeWaitReason, 0, False, False)
      if event is not None:
        events.add(event)
      if announcer.update(True, cycle == 0, meta, event in (EventName.preLaneChangeLeft, EventName.preLaneChangeRight)):
        events.add(EventName.audioLaneTorque)
      manager.add_many(frame, events.create_alerts(alert_types))
      manager.process_alerts(frame, set())
      frame += 1
      state = log.SelfdriveState.new_message(alertSound=manager.current_alert.audible_alert, alertType=manager.current_alert.alert_type)
      soundd.get_audible_alert(SubMasterStub(selfdriveState=state, carrotMan=SimpleNamespace(leftSec=100)))
      taps += soundd.current_alert == LANE_TORQUE_SOUND != last
      last = soundd.current_alert
  assert taps == 1
