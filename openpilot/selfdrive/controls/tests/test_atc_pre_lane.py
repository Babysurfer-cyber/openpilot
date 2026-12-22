"""Freeway pre-lane move toward an ATC fork (AtcPreLaneChange, default off): see desire_lib/atc_pre_lane.py.

The pre-lane signal is shown only on a confirmed freeway, within 1 km of a fork or exit and before the ATC window,
toward a known dashed line that is not the last lane. Every start keeps the existing ATC gates; a right start without
torque also needs a fresh sustained admission in each lane, and a left start always needs the driver's torque.
"""
import re
import time
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMISSION_CONFIRM_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.atc_line_hold import ATC_SOLID_HOLD_FRAMES
from openpilot.selfdrive.controls.lib.desire_lib.atc_pre_lane import (
  ATC_PRE_LANE_CANCEL_TRAVEL_M, ATC_PRE_LANE_MAX_DIST_M, ATC_PRE_LANE_ON_S, AtcPreLaneSignal, effective_atc_type)
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import AtcItem, CanceledAtcRequest
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests import test_atc_right_admission as admission
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import LCS, frames

EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
WHITE_DASHED, BLUE_DASHED, YELLOW_DASHED, SOLID = 10, 30, 20, 21
ATC_WINDOW_M = 350.  # carrot_serv's ATC window start at 100 km/h
# Solid -> dashed: the solid-line hold, then the pre-lane on-delay.
SIGNAL_FRAMES = ATC_SOLID_HOLD_FRAMES + frames(ATC_PRE_LANE_ON_S)


class Rig(admission.Rig):
  """A freeway fork ahead; the guidance point gets closer as the car drives, like carrot_serv's xDistToTurn."""

  def __init__(self, monkeypatch, side='right', enabled=True, dist=950., category=0, **params):
    self.dist = None
    self.road_fresh = True
    self.carrot_fresh = True
    if enabled is not None:
      params['AtcPreLaneChange'] = enabled
    super().__init__(monkeypatch, side=side, **params)  # right/left line SOLID, laneLineInfoValid
    self.fork_side = side
    self.carrot.roadCategory = category
    self.carrot.roadCategoryValid = True
    self.guidance(dist)

  def guidance(self, dist, side=None):
    self.fork_side = side or self.fork_side
    self.carrot.xTurnInfo = 3 if self.fork_side == 'left' else 4
    self.dist = float(dist)
    self._publish()

  def _publish(self):
    self.carrot.xDistToTurn = int(round(self.dist))
    suffix = " prepare" if self.dist > ATC_WINDOW_M else ""
    self.carrot.atcType = f"fork {self.fork_side}{suffix}"

  def step(self, n=1):
    for _ in range(n):
      if self.dist is not None:
        self.dist -= self.state.vEgo * DT_MDL
        self._publish()
      if self.road_fresh:
        self.carrot.roadCategoryMonoTimeNanos = time.monotonic_ns()
      self.clock_ns += 50_000_000
      self.model.timestampEof = self.clock_ns
      self.helper.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                         bsd_car_state_fresh=self.bsd_fresh, radar_state_fresh=self.radar_fresh,
                         carrot_man_fresh=self.carrot_fresh)
    return self.helper.lane_change_state

  @property
  def lamp(self):
    return self.helper.atc_blinker

  def frames_until(self, cond, limit_s, torque=0):
    for n in range(1, frames(limit_s) + 1):
      self.torque(torque)
      self.step()
      if cond():
        self.torque(0)
        return n
    self.torque(0)
    return None

  def frames_to_lamp(self, limit_s=4.):
    direction = BLINKER_LEFT if self.side == 'left' else BLINKER_RIGHT
    return self.frames_until(lambda: self.lamp == direction, limit_s)

  def frames_to_start(self, limit_s=4., torque=0):
    return self.frames_until(lambda: self.helper.lane_change_state == LCS.laneChangeStarting, limit_s, torque)

  def never(self, seconds, torque=0):
    """Neither a lamp nor a lane change for the given time."""
    for _ in range(frames(seconds)):
      self.torque(torque)
      self.step()
      assert self.lamp == 0, self.helper.desireLog
      assert self.helper.lane_change_state == LCS.off
    self.torque(0)


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch)


def signaled(rig):
  rig.solid(WHITE_DASHED)
  n = rig.frames_to_lamp()
  assert n is not None, rig.helper.desireLog
  return n


# ───────────────────── off by default ─────────────────────

@pytest.mark.parametrize('enabled', (None, False))
def test_default_off_never_signals(monkeypatch, enabled):
  rig = Rig(monkeypatch, enabled=enabled)
  rig.solid(WHITE_DASHED)
  rig.never(6.)
  assert not rig.helper.atcPreLaneChange


def test_setting_ships_disabled():
  keys = Path(BASEDIR, 'openpilot/common/params_keys.h').read_text()
  assert re.search(r'\{"AtcPreLaneChange", \{PERSISTENT, BOOL, "0"\}\}', keys)
  settings = Path(BASEDIR, 'openpilot/selfdrive/carrot_settings.json').read_text()
  entry = settings[settings.index('"name": "AtcPreLaneChange"'):]
  assert re.search(r'"default": 0,', entry[:entry.index('}')])


# ───────────────────── signal and start ─────────────────────

@pytest.mark.parametrize('line', (WHITE_DASHED, BLUE_DASHED))
def test_freeway_right_signals_and_starts_after_a_fresh_admission(rig, line):
  rig.solid(line)
  n_lamp = rig.frames_to_lamp()
  assert n_lamp is not None and n_lamp >= SIGNAL_FRAMES
  rig.step()  # the request follows one frame after the type change (desire_helper ignores its first frame)
  assert rig.helper.atc_pre_lane_move
  n_start = rig.frames_to_start()
  assert n_start is not None and n_start >= ADMISSION_CONFIRM_FRAMES
  assert rig.helper.lane_change_atc_request and rig.helper.lane_change_pre_lane
  assert rig.dist > ATC_WINDOW_M  # before the ATC window


def test_left_signals_but_always_needs_the_driver(monkeypatch):
  rig = Rig(monkeypatch, side='left')
  signaled(rig)
  assert rig.frames_to_start(4.) is None
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.frames_to_start(.2, torque=1) == 1
  assert rig.helper.lane_change_pre_lane


@pytest.mark.parametrize('line', (SOLID, YELLOW_DASHED, 25, 5, 0))
def test_no_signal_toward_a_solid_or_unknown_line(rig, line):
  rig.solid(line)
  rig.never(5.)


def test_no_signal_without_valid_lane_line_data(rig):
  rig.state.laneLineInfoValid = False
  rig.solid(WHITE_DASHED)
  rig.never(4.)
  rig.state.laneLineInfoValid = True
  rig.state.canValid = False
  rig.never(3.)


def test_no_signal_from_the_last_lane(rig):
  rig.outer_lane_open = False
  rig.shift(0.)
  rig.solid(WHITE_DASHED)
  rig.never(5.)


def test_a_solid_line_ends_the_signal_and_waits_for_the_hold(rig):
  signaled(rig)
  rig.solid(SOLID)
  rig.step()
  assert rig.lamp == 0
  rig.solid(WHITE_DASHED)
  n = rig.frames_to_lamp()
  assert n is not None and n >= SIGNAL_FRAMES


# ───────────────────── road, guidance and data validity ─────────────────────

@pytest.mark.parametrize('category', (2, 3, 6))
def test_no_signal_off_the_freeway(monkeypatch, category):
  rig = Rig(monkeypatch, category=category)
  rig.solid(WHITE_DASHED)
  rig.never(4.)


def test_no_signal_with_a_stale_or_unconfirmed_road_class(rig):
  rig.road_fresh = False
  rig.carrot.roadCategoryMonoTimeNanos = time.monotonic_ns() - 20_000_000_000
  rig.solid(WHITE_DASHED)
  rig.never(4.)
  rig.road_fresh = True
  rig.carrot.roadCategoryValid = False
  rig.never(3.)


def test_the_car_link_class_fills_in_only_when_valid(rig):
  rig.carrot.roadCategoryValid = False
  rig.state.navLinkClass = 1
  rig.state.navDataValid = False
  rig.solid(WHITE_DASHED)
  rig.never(4.)
  rig.state.navDataValid = True
  assert rig.frames_to_lamp() is not None


def test_signal_starts_only_within_1km(monkeypatch):
  assert ATC_PRE_LANE_MAX_DIST_M == 1000.
  rig = Rig(monkeypatch, dist=ATC_PRE_LANE_MAX_DIST_M + 75.)  # 3 s at 25 m/s
  rig.solid(WHITE_DASHED)
  n = rig.frames_to_lamp(6.)
  assert n is not None
  assert n >= frames(3.) + frames(ATC_PRE_LANE_ON_S) - 1
  assert rig.dist <= ATC_PRE_LANE_MAX_DIST_M


@pytest.mark.parametrize('hold_reason', (1, 2))
def test_no_signal_while_the_guidance_distance_is_not_verified(rig, hold_reason):
  rig.carrot.atcHoldReason = hold_reason
  rig.solid(WHITE_DASHED)
  rig.never(4.)


def test_no_signal_from_stale_navigation(rig):
  rig.carrot_fresh = False
  rig.solid(WHITE_DASHED)
  rig.never(4.)


def test_no_signal_while_not_lateral_active(rig):
  rig.active = False
  rig.solid(WHITE_DASHED)
  rig.never(4.)


# ───────────────────── safety gates ─────────────────────

def test_bsd_blocks_the_start_and_a_fresh_admission_follows(rig):
  rig.blindspot(True)
  signaled(rig)
  assert rig.frames_to_start(3.) is None
  rig.blindspot(False)
  n = rig.frames_to_start(4.)
  # The BSD hold (1 s) and then the full admission run.
  assert n is not None and n >= frames(1.) + ADMISSION_CONFIRM_FRAMES - 1


def test_a_close_right_front_target_blocks_the_torque_free_start(rig):
  rig.front(4.)
  signaled(rig)
  assert rig.frames_to_start(3.) is None
  rig.clear_front()
  n = rig.frames_to_start(3.)
  assert n is not None and n >= ADMISSION_CONFIRM_FRAMES


def test_stale_radar_blocks_the_torque_free_start(rig):
  rig.radar_fresh = False
  signaled(rig)
  assert rig.frames_to_start(3.) is None


def test_bsd_data_loss_blocks_the_start(rig):
  rig.state.bsdDataMonitorAvailable = True
  rig.state.rightBsdStockValid = False
  rig.state.rightBsdCornerValid = True
  signaled(rig)
  assert rig.frames_to_start(3.) is None


# ───────────────────── cancel ─────────────────────

def start_pre_lane(rig):
  signaled(rig)
  assert rig.frames_to_start() is not None
  assert rig.helper.lane_change_pre_lane


def test_a_canceled_pre_lane_move_stays_canceled_for_the_item(rig):
  start_pre_lane(rig)
  rig.torque(-1)
  rig.step()
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_pre_lane_canceled.active
  assert not rig.helper.atc_canceled.active
  rig.never(8.)


def test_a_canceled_pre_lane_move_does_not_block_the_atc_window(monkeypatch):
  rig = Rig(monkeypatch, dist=ATC_WINDOW_M + 300.)
  start_pre_lane(rig)
  rig.torque(-1)
  rig.step()
  rig.torque(0)
  assert rig.helper.atc_pre_lane_canceled.active
  while True:
    rig.step()
    if rig.dist <= ATC_WINDOW_M:
      break
    assert rig.lamp == 0
  # The ATC window request for the same fork is its own request with its existing policy.
  assert rig.lamp == BLINKER_RIGHT
  rig.step()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  assert not rig.helper.atc_pre_lane_move


def test_a_waiting_pre_lane_signal_canceled_by_the_driver_stays_off(rig):
  rig.blindspot(True)
  signaled(rig)
  rig.step()
  assert rig.helper.lane_change_state == LCS.preLaneChange
  rig.torque(-1)
  rig.step()
  rig.torque(0)
  rig.blindspot(False)
  assert rig.helper.atc_pre_lane_canceled.active
  rig.never(5.)


def test_a_bsd_cancel_before_crossing_ends_the_pre_lane_moves(rig):
  start_pre_lane(rig)
  rig.blindspot(True)
  rig.step(3)
  assert rig.helper.lane_change_state == LCS.off
  rig.blindspot(False)
  assert rig.helper.atc_pre_lane_canceled.active
  rig.never(5.)


def test_a_new_fork_is_a_new_pre_lane_item(rig):
  start_pre_lane(rig)
  rig.torque(-1)
  rig.step()
  rig.torque(0)
  rig.never(2.)
  rig.guidance(600.)  # a different guidance point
  assert rig.frames_to_lamp(4.) is not None


# ───────────────────── one lane at a time ─────────────────────

def test_each_lane_needs_a_new_signal_and_admission(rig):
  start_pre_lane(rig)
  # The model completes the change: the signal ends with it and comes back only after the on-delay.
  rig.probability = 0.
  lamps, dark = [], 0
  for _ in range(frames(3.)):
    rig.step()
    lamps.append(rig.lamp)
    if rig.helper.lane_change_state not in EXECUTING:
      break
  assert rig.helper.lane_change_state not in EXECUTING
  for lamp in lamps:
    dark = dark + 1 if lamp == 0 else 0
    if dark >= frames(ATC_PRE_LANE_ON_S) - 1:
      break
  assert dark >= frames(ATC_PRE_LANE_ON_S) - 1
  rig.probability = .5
  if rig.helper.lane_change_state == LCS.off:
    assert rig.frames_to_lamp() is not None
  # A fresh admission run in the new lane before a torque-free start.
  n_start = rig.frames_to_start()
  assert n_start is not None and n_start >= ADMISSION_CONFIRM_FRAMES
  assert rig.helper.lane_change_pre_lane


def window_start(monkeypatch, enabled):
  rig = Rig(monkeypatch, enabled=enabled, dist=ATC_WINDOW_M - 10.)
  assert rig.step(10) == LCS.preLaneChange
  rig.solid(WHITE_DASHED)  # solid -> dashed edge inside the ATC window
  n = rig.frames_to_start(4.)
  assert not rig.helper.lane_change_pre_lane and not rig.helper.atc_pre_lane_move
  return n, rig.helper.lane_change_atc_request


def test_the_atc_window_request_is_unchanged_when_enabled(monkeypatch):
  enabled = window_start(monkeypatch, True)
  assert enabled[0] is not None and enabled[1]
  assert enabled == window_start(monkeypatch, False)


def test_a_driver_request_takes_over(rig):
  signaled(rig)
  rig.blindspot(True)  # keep it waiting
  rig.tap()
  assert not rig.helper.atc_pre_lane_move


# ───────────────────── units ─────────────────────

def test_signal_on_delay_and_immediate_end():
  signal = AtcPreLaneSignal()
  n = frames(ATC_PRE_LANE_ON_S)
  for _ in range(n):
    assert signal.update(BLINKER_RIGHT, DT_MDL) == BLINKER_NONE
  assert signal.update(BLINKER_RIGHT, DT_MDL) == BLINKER_RIGHT
  assert signal.update(BLINKER_NONE, DT_MDL) == BLINKER_NONE
  assert signal.update(BLINKER_RIGHT, DT_MDL) == BLINKER_NONE
  assert signal.update(BLINKER_LEFT, DT_MDL) == BLINKER_NONE  # a side change starts over


def test_effective_atc_type():
  assert effective_atc_type("fork right prepare") == "fork right"
  assert effective_atc_type(" atc left prepare ") == "atc left"
  assert effective_atc_type("fork right") == "fork right"


def test_the_pre_lane_cancel_record_keeps_its_existing_range():
  item = AtcItem(4, 2000.)
  record = CanceledAtcRequest(ATC_PRE_LANE_CANCEL_TRAVEL_M)
  record.record(item, 2, 0., "test")
  assert record.update(AtcItem(4, 2000.), 1500.)  # past the regular 1 km limit
  assert record.update(AtcItem(4, 2000.), 2040.)
  assert not record.update(AtcItem(4, 2000.), 2060.)  # past the point
  regular = CanceledAtcRequest()
  regular.record(item, 2, 0., "test")
  assert not regular.update(AtcItem(4, 2000.), 1500.)
