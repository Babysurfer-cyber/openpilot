"""Right ATC across a known dashed line: armed by the existing trigger, started only after a clear admission run.

See desire_lib/atc_admission.py. Left ATC, one-touch, torque-confirmed starts and lines without a known type keep
their existing behavior.
"""
import math

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import (
  ADMISSION_CONFIRM_FRAMES, ADMITTED_DASHED_LINES, FRONT_GAP_MIN_M, FRONT_PREDICT_S, AtcRightAdmission,
  admission_applies, right_front_clear)
from openpilot.selfdrive.controls.lib.desire_lib.atc_line_hold import ATC_SOLID_HOLD_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.tests import test_lane_change_timeout as base
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames
from openpilot.cereal import log

EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
WHITE_DASHED, BLUE_DASHED, YELLOW_DASHED, SOLID = 10, 30, 20, 21


class Rig(base.Rig):
  def __init__(self, monkeypatch, side='right', **params):
    params.setdefault('LaneChangeBsd', 1)
    params.setdefault('LaneChangeNeedTorque', 0)
    self.radar_fresh = True
    super().__init__(side, monkeypatch, **params)
    self.state.laneLineInfoValid = True
    self.solid(SOLID)
    self.step(30)

  def step(self, n=1):
    for _ in range(n):
      self.clock_ns += 50_000_000
      self.model.timestampEof = self.clock_ns
      self.helper.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                         bsd_car_state_fresh=self.bsd_fresh, radar_state_fresh=self.radar_fresh)
    return self.helper.lane_change_state

  def atc(self):
    self.carrot.atcType = 'atc ' + self.side
    assert self.step(10) == LCS.preLaneChange

  def front(self, d, v_rel=0., index=None):
    """A radar target in the right-side list (index None: in leadsRight only)."""
    self.radar.init('leadsRight', 1)
    lead = self.radar.leadsRight[0]
    lead.status, lead.dRel, lead.vRel, lead.vLead = True, d, v_rel, self.state.vEgo + v_rel

  def clear_front(self):
    self.radar.init('leadsRight', 0)

  def frames_to_start(self, limit_s=4., torque=0):
    for n in range(1, frames(limit_s) + 1):
      self.torque(torque)
      if self.step() == LCS.laneChangeStarting:
        self.torque(0)
        return n
    self.torque(0)
    return None


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


def dashed(rig, line=WHITE_DASHED):
  rig.solid(line)  # solid -> dashed: lane_line_info_edge_detect


# ───────────────────── solid -> dashed and the confirmation ─────────────────────

@pytest.mark.parametrize('line', ADMITTED_DASHED_LINES)
def test_dashed_edge_arms_and_starts_after_the_confirmation(rig, line):
  rig.atc()
  dashed(rig, line)
  n = rig.frames_to_start()
  assert n is not None and n >= ADMISSION_CONFIRM_FRAMES
  assert rig.helper.lane_change_atc_request


@pytest.mark.parametrize('line', (25, 5))
def test_dashed_with_yellow_or_unknown_color_dlm_never_starts_without_torque(rig, line):
  rig.atc()
  dashed(rig, line)
  assert rig.frames_to_start(3.) is None
  assert rig.frames_to_start(1., torque=1) is not None  # the driver can still confirm


@pytest.mark.parametrize('line', (YELLOW_DASHED, 0))
def test_lines_outside_the_admission_start_when_the_solid_line_hold_ends(rig, line):
  # Not armed by the admission: the edge starts the change as soon as the solid-line hold that every torque-free
  # ATC start waits for has ended (atc_line_hold.py; before it, on the edge frame itself).
  rig.atc()
  dashed(rig, line)
  assert rig.frames_to_start() == ATC_SOLID_HOLD_FRAMES


def test_torque_toward_the_change_keeps_the_immediate_driver_confirmed_start(rig):
  rig.atc()
  dashed(rig)
  assert rig.frames_to_start(.1, torque=1) == 1


def test_left_atc_is_unchanged(monkeypatch):
  rig = Rig(monkeypatch, side='left')
  rig.atc()
  dashed(rig)
  assert rig.frames_to_start(1.) is None  # left keeps needing torque
  assert rig.frames_to_start(.1, torque=1) == 1


def test_one_touch_is_unchanged(rig):
  dashed(rig)
  rig.step(5)
  rig.tap()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting or rig.frames_to_start(.2) is not None
  assert not rig.helper.lane_change_atc_request


# ───────────────────── what the confirmation rejects ─────────────────────

def blocked_for(rig, seconds, block, unblock):
  rig.atc()
  dashed(rig)
  rig.step(2)
  block()
  for _ in range(frames(seconds)):
    assert rig.step() not in EXECUTING
  unblock()


def test_rear_approaching_car_in_bsd_resets_the_confirmation(rig):
  blocked_for(rig, 1., lambda: rig.blindspot(), lambda: rig.blindspot(False))
  n = rig.frames_to_start()
  # The 1 s BSD hold and then a full confirmation.
  assert n is not None and n >= frames(1.) + ADMISSION_CONFIRM_FRAMES - 1


def test_front_car_blocking_the_exit_lane(rig):
  blocked_for(rig, 3., lambda: rig.front(3.), rig.clear_front)  # inside 5 m: not in leadRight
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES


def test_front_car_closing_on_the_exit_lane(rig):
  # 20 m ahead but closing so fast that it is inside 5 m within the prediction horizon.
  blocked_for(rig, 3., lambda: rig.front(20., v_rel=-(20. - FRONT_GAP_MIN_M) / FRONT_PREDICT_S - 1.), rig.clear_front)
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES


def test_front_car_with_a_safe_gap_does_not_block(rig):
  rig.front(20., v_rel=0.)
  rig.atc()
  dashed(rig)
  assert rig.frames_to_start() is not None


def test_bsd_cleared_but_side_car_remains(rig):
  def side_car():
    rig.blindspot()
    rig.front(3.)  # it moved just ahead of the BSD zone: radard leaves it out of leadRight

  blocked_for(rig, 1., side_car, lambda: rig.blindspot(False))
  for _ in range(frames(3.)):  # BSD is gone, the car next to us is not
    assert rig.step() not in EXECUTING
  rig.clear_front()
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES - 1


def test_slow_side_car_ahead_still_blocks_through_the_side_object_check(rig):
  lead = rig.radar.leadRight
  lead.status, lead.dRel, lead.vLead, lead.vRel = True, 8., 5., 5. - rig.state.vEgo
  rig.atc()
  dashed(rig)
  for _ in range(frames(3.)):
    assert rig.step() not in EXECUTING


def test_lane_info_updates_stopping_blocks_and_recovery_needs_a_new_confirmation(rig):
  blocked_for(rig, 2., lambda: setattr(rig.state, 'laneLineInfoValid', False),
              lambda: setattr(rig.state, 'laneLineInfoValid', True))
  assert rig.helper.right.lane_line_info_raw == WHITE_DASHED  # the stale value still says dashed
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES


@pytest.mark.parametrize('sensor', ('radar_error', 'radar_stale', 'bsd_data', 'car_state_stale', 'can_invalid',
                                    'steer_fault'))
def test_sensor_validity_loss_blocks(rig, sensor):
  def lose(valid):
    if sensor == 'radar_error':
      rig.radar.radarErrors.radarFault = not valid
    elif sensor == 'radar_stale':
      rig.radar_fresh = valid
    elif sensor == 'bsd_data':
      rig.state.bsdDataMonitorAvailable = True
      rig.state.rightBsdStockValid = rig.state.rightBsdCornerValid = valid
    elif sensor == 'car_state_stale':
      rig.bsd_fresh = valid
    elif sensor == 'can_invalid':
      rig.state.canValid = valid
    elif sensor == 'steer_fault':
      rig.state.steerFaultTemporary = not valid

  blocked_for(rig, 2., lambda: lose(False), lambda: lose(True))
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES - 1


def test_driver_holding_against_the_change_cancels_as_before(rig):
  rig.atc()
  dashed(rig)
  rig.step(2)
  rig.torque(-1)
  assert rig.step() == LCS.off  # existing opposite-torque policy
  rig.torque(0)
  assert rig.frames_to_start(2.) is None


@pytest.mark.parametrize('flicker', ('bsd', 'front', 'lane_info'))
def test_flickering_conditions_never_start(rig, flicker):
  rig.atc()
  dashed(rig)
  for n in range(frames(4.)):
    bad = n % 3 == 0
    if flicker == 'bsd':
      rig.blindspot(bad)
    elif flicker == 'front':
      rig.front(3.) if bad else rig.clear_front()
    else:
      rig.state.laneLineInfoValid = not bad
    assert rig.step() not in EXECUTING


def test_model_frame_gap_restarts_the_confirmation(rig):
  rig.atc()
  dashed(rig)
  rig.step(ADMISSION_CONFIRM_FRAMES - 2)
  rig.clock_ns += 1_000_000_000  # modeld stalled for 1 s
  assert rig.step() == LCS.preLaneChange
  assert rig.frames_to_start() >= ADMISSION_CONFIRM_FRAMES - 1


def test_dashed_back_to_solid_disarms(rig):
  rig.atc()
  dashed(rig)
  rig.step(2)
  rig.solid(SOLID)
  for _ in range(frames(3.)):
    assert rig.step() not in EXECUTING
  assert not rig.helper.atc_right_admission.armed


# ───────────────────── other existing triggers are armed the same way ─────────────────────

def test_bsd_release_trigger_waits_for_the_confirmation(rig):
  rig.solid(WHITE_DASHED)
  rig.step(10)
  rig.blindspot()
  rig.atc()
  rig.step(frames(1.))
  rig.blindspot(False)
  n = rig.frames_to_start()
  assert n is not None and n >= frames(1.) + ADMISSION_CONFIRM_FRAMES - 1


def test_next_lane_appearing_waits_for_the_confirmation(rig):
  rig.solid(WHITE_DASHED)
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.step(30)
  rig.atc()
  rig.outer_lane_open = True
  rig.shift(0.)
  n = rig.frames_to_start()
  assert n is not None and n >= ADMISSION_CONFIRM_FRAMES - 1


# ───────────────────── units ─────────────────────

class Lead:
  def __init__(self, d, v_rel=0., status=True):
    self.status, self.dRel, self.vRel = status, d, v_rel


class Errors:
  canError = radarFault = wrongConfig = radarUnavailableTemporary = False


class Radar:
  def __init__(self, leads=(), lead=None):
    self.radarErrors = Errors()
    self.leadsRight = list(leads)
    self.leadRight = lead or Lead(0., status=False)


@pytest.mark.parametrize('leads,clear', [
  ((), True),
  ((Lead(4.9),), False),
  ((Lead(5.0),), True),
  ((Lead(-3.0),), True),  # behind: BSD's job
  ((Lead(25., -5.),), True),
  ((Lead(24., -5.),), False),
  ((Lead(math.nan),), False),
  ((Lead(20., math.inf),), False),
  ((Lead(3., status=False),), True),
])
def test_right_front_clear(leads, clear):
  assert right_front_clear(Radar(leads)) == clear


def test_radar_errors_and_broken_messages_are_not_clear():
  radar = Radar()
  radar.radarErrors.radarUnavailableTemporary = True
  assert not right_front_clear(radar)
  assert not right_front_clear(object())


@pytest.mark.parametrize('raw,applies', [(10, True), (30, True), (15, True), (35, True), (25, True), (5, True),
                                         (0, False), (20, False), (11, False), (-1, False)])
def test_admission_applies(raw, applies):
  side = SideState('right')
  side.update_lane_line_info(raw)
  assert admission_applies(side) == applies


def test_confirmation_counter():
  admission = AtcRightAdmission()
  t = 1_000_000_000
  for _ in range(ADMISSION_CONFIRM_FRAMES - 1):
    t += 50_000_000
    assert not admission.update(True, t)
  t += 50_000_000
  assert admission.update(True, t)
  t += 50_000_000
  assert not admission.update(False, t)
  assert not admission.update(True, 0)  # no model timestamp: no continuity


def test_old_car_state_without_the_lane_info_flag_is_not_admitted():
  assert not log.Event.new_message().init('carState').laneLineInfoValid
