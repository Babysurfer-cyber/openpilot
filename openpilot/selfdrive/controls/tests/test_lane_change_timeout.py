"""The lane-change execution limit is separate from the EV6 one-touch flash window.

LANE_CHANGE_TIME_MAX (the shared 10 s constant) only bounds an abnormally long
laneChangeStarting/laneChangeFinishing execution. A normal change ends as soon
as the model completes it. The physical one-touch flash window (three factory
flashes plus at most two extended flashes) is enforced by OneTouchLampGuard while
the request is still pending, so it must not grow with the execution limit.
"""
import pytest

from openpilot.cereal import car, custom, log
from opendbc.car.hyundai import blocked_lane_change_blinker
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.lib.desire_lib import constants, one_touch_lamp_guard

LCS = log.LaneChangeState
EXECUTING = (LCS.laneChangeStarting, LCS.laneChangeFinishing)
LANE_CHANGE_DESIRES = (log.Desire.laneChangeLeft, log.Desire.laneChangeRight)
# The removed desire_helper redefinition (0.7 s lamp period x 5 flashes).
OLD_FLASH_WINDOW_S = 0.7 * 5
# Starting needs ll_prob < 0.01 (<= 0.5 s) and Finishing raises it back over 0.99 (1.0 s).
COMPLETION_S = 1.6
LANES = (-5.4, -1.8, 1.8, 5.4)
EDGES = (-12., 12.)


def frames(seconds):
  return int(round(seconds / DT_MDL))


class MemoryParams:
  values: dict = {}

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0.))

  def get_bool(self, key):
    return bool(self.values.get(key, False))


class Rig:
  def __init__(self, side, monkeypatch, lamp_monitor=False, **params):
    MemoryParams.values = {"LaneLineCheck": 1, **params}
    monkeypatch.setattr(desire_helper, 'Params', MemoryParams)
    self.side = side
    self.helper = desire_helper.DesireHelper()
    self.state = car.CarState.new_message(canValid=True, vEgo=25., vEgoCluster=25., gearShifter='drive',
                                          blinkerLampMonitorAvailable=lamp_monitor,
                                          blinkerLampFeedbackValid=lamp_monitor)
    self.model = log.ModelDataV2.new_message()
    self.model.init('laneLines', 4)
    self.model.init('roadEdges', 2)
    self.model.laneLineProbs = [.95] * 4
    self.model.orientationRate.z = [0.] * 33
    self.model.meta.desireState = [0.] * 8
    self.outer_lane_open = True
    self.offset = 0.
    self.shift(0.)
    self.carrot = custom.CarrotMan.new_message()
    self.radar = log.RadarState.new_message()
    self.probability = .5
    self.active = True
    self.bsd_fresh = True
    self.clock_ns = 1_000_000_000
    self.timer_before = 0.
    self.max_timer = 0.
    self.trace = []
    self.step(100)  # DesireHelper reads its parameters every 100 frames

  # ── inputs ──
  @property
  def toward(self):
    """Model y shift (m) per meter the car moves toward the selected side."""
    return 1. if self.side == 'left' else -1.

  def shift(self, value):
    self.offset = value
    lanes, edges = list(LANES), list(EDGES)
    if not self.outer_lane_open:
      # The selected side is the last lane: its outer line sits on the road edge.
      outer, edge = (0, 0) if self.side == 'left' else (3, 1)
      lanes[outer], edges[edge] = -self.toward * 2.1, -self.toward * 2.3
    for line, original in zip(self.model.laneLines, lanes, strict=True):
      line.y = [original + value] * 33
    for road_edge, original in zip(self.model.roadEdges, edges, strict=True):
      road_edge.y = [original + value] * 33

  def lamps(self, on):
    setattr(self.state, self.side + 'Blinker', on)
    setattr(self.state, self.side + 'BlinkerLampRaw', on)

  def press(self, level=1):
    count = self.side + 'BlinkerStalkCount'
    setattr(self.state, count, (getattr(self.state, count) + 1) % 256)
    self.lamps(True)
    self.state.blinkerLever = level
    return self.step()

  def release(self):
    self.state.blinkerLever = 0
    return self.step()

  def tap(self):
    self.press()
    return self.release()

  def blindspot(self, value=True):
    setattr(self.state, self.side + 'Blindspot', value)

  def solid(self, value=21):
    setattr(self.state, self.side + 'LaneLine', value)

  def torque(self, sign):
    """sign=+1: toward the selected side, -1: opposite (driver override)."""
    self.state.steeringPressed = sign != 0
    self.state.steeringTorque = sign * self.toward

  # ── simulation ──
  def step(self, n=1):
    for _ in range(n):
      self.timer_before = self.helper.lane_change_timer
      self.clock_ns += 50_000_000
      self.model.timestampEof = self.clock_ns
      self.helper.update(self.state, self.model, self.active, self.probability, self.carrot, self.radar,
                         bsd_car_state_fresh=self.bsd_fresh)
      self.max_timer = max(self.max_timer, self.helper.lane_change_timer)
      self.trace.append((int(self.helper.lane_change_state), int(self.helper.desire),
                         self.helper.desireLog, self.helper.one_touch_completed))
    return self.helper.lane_change_state

  def hold_until(self, execution_s):
    """The model keeps changing lanes: stay in laneChangeStarting until the execution timer reaches execution_s."""
    self.probability = .5
    while self.helper.lane_change_timer < execution_s - 1e-9:
      assert self.step() == LCS.laneChangeStarting, f"ended after {self.timer_before:.2f} s"
      assert self.helper.desire in LANE_CHANGE_DESIRES

  def complete(self):
    """The model reports the lane change as done; return the frames the FSM needed to end it.

    The change must end through laneChangeFinishing with the lane-line blend restored
    (ll_prob > 0.99), which the timeout path never does.
    """
    self.probability = 0.
    saw_finishing = False
    for n in range(1, frames(3.) + 1):
      ll_prob = self.helper.lane_change_ll_prob
      state = self.step()
      saw_finishing = saw_finishing or state == LCS.laneChangeFinishing
      if state not in EXECUTING:
        assert saw_finishing, "ended without laneChangeFinishing"
        assert min(ll_prob + DT_MDL, 1.) > .99, f"ended at ll_prob {ll_prob:.2f} (timeout, not completion)"
        assert self.timer_before <= constants.LANE_CHANGE_TIME_MAX
        return n
    raise AssertionError("lane change did not end after the model completed it")


def start(rig, kind):
  """Start one lane change toward rig.side and return when laneChangeStarting is entered."""
  if kind == 'one_touch':
    assert rig.tap() == LCS.preLaneChange
  elif kind == 'atc_command':
    rig.carrot.carrotCmd = 'LANECHANGE'
    rig.carrot.carrotArg = rig.side.upper()
    rig.carrot.carrotCmdIndex += 1
  elif kind == 'atc_type':
    # Last lane on that side: ATC waits in preLaneChange until the next lane appears.
    rig.outer_lane_open = False
    rig.shift(0.)
    rig.step(30)
    rig.carrot.atcType = 'atc ' + rig.side
    assert rig.step(10) == LCS.preLaneChange
    rig.outer_lane_open = True
    rig.shift(0.)
    if rig.side == 'left':
      rig.torque(1)  # existing policy: ATC left always needs the driver's torque
  else:
    raise ValueError(kind)
  for _ in range(frames(1.)):
    if rig.step() == LCS.laneChangeStarting:
      break
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.helper.desire in LANE_CHANGE_DESIRES
  rig.max_timer = 0.
  return rig


KINDS = ('one_touch', 'atc_command', 'atc_type')


@pytest.fixture(params=('left', 'right'))
def side(request):
  return request.param


# ───────────────────────── constants ─────────────────────────

def test_execution_limit_is_the_shared_ten_second_constant():
  assert constants.LANE_CHANGE_TIME_MAX == 10.0
  # desire_helper must not keep a private (shorter) copy of the limit.
  assert desire_helper.LANE_CHANGE_TIME_MAX is constants.LANE_CHANGE_TIME_MAX


def test_one_touch_flash_window_constants_are_unchanged():
  g = one_touch_lamp_guard
  assert (g.RAW_FEEDBACK_TIMEOUT_S, g.NEXT_FLASH_TIMEOUT_S, g.MAX_PHASE_S, g.MAX_SESSION_S) == (0.25, 0.55, 1.2, 6.0)
  assert (g.STOCK_FLASHES, g.TOTAL_FLASHES) == (3, 5)
  b = blocked_lane_change_blinker
  assert (b.STOCK_BLINKS, b.TOTAL_BLINKS, b.MAX_SESSION_TIME_S) == (3, 5, 6.0)
  # The flash window never waits for the execution limit.
  assert g.MAX_SESSION_S < constants.LANE_CHANGE_TIME_MAX


# ───────────────────── normal completion (1, 5, 8) ─────────────────────

@pytest.mark.parametrize('kind', KINDS)
@pytest.mark.parametrize('model_done_s', (0.5, 2.4, 3.45, 3.5, 3.55, 4.0, 8.8))
def test_change_ends_when_the_model_completes_not_at_the_old_flash_window(monkeypatch, side, kind, model_done_s):
  rig = start(Rig(side, monkeypatch), kind)
  rig.hold_until(model_done_s)
  n = rig.complete()
  assert n <= frames(COMPLETION_S)  # finishes promptly once the model is done
  assert rig.max_timer < constants.LANE_CHANGE_TIME_MAX
  if model_done_s >= 2.5:
    assert rig.max_timer > OLD_FLASH_WINDOW_S
  assert rig.helper.lane_change_timer == 0.
  if kind == 'one_touch':
    assert rig.helper.desireLog == "Lane change completed"
    assert rig.helper.one_touch_completed and rig.helper.lane_change_state == LCS.off
  elif kind == 'atc_command':
    assert rig.helper.lane_change_state == LCS.off
  else:
    # Existing continuous ATC policy: a held ATC request returns to preLaneChange.
    assert rig.helper.lane_change_state == LCS.preLaneChange
  assert "timeout" not in rig.helper.desireLog


@pytest.mark.parametrize('kind', KINDS)
@pytest.mark.parametrize('execution_s', (3.45, 3.5, 3.55, 3.6, 5.0))
def test_old_flash_window_boundary_does_not_end_the_change(monkeypatch, side, kind, execution_s):
  rig = start(Rig(side, monkeypatch), kind)
  rig.hold_until(execution_s)
  for _ in range(2):
    assert rig.step() == LCS.laneChangeStarting
    assert rig.helper.desire in LANE_CHANGE_DESIRES


# ───────────────────── abnormal duration (9, 14) ─────────────────────

@pytest.mark.parametrize('kind', KINDS)
def test_ten_second_boundary_times_out_once_without_restart(monkeypatch, side, kind):
  rig = start(Rig(side, monkeypatch), kind)
  rig.probability = .5
  limit = constants.LANE_CHANGE_TIME_MAX
  while True:
    state = rig.step()
    if rig.timer_before > limit:
      assert state == LCS.off
      break
    assert state == LCS.laneChangeStarting, f"ended early after {rig.timer_before:.2f} s"
  assert limit < rig.timer_before <= limit + DT_MDL + 1e-6
  assert rig.max_timer <= limit + 1e-6
  assert rig.helper.desire == log.Desire.none
  assert rig.helper.lane_change_direction == log.LaneChangeDirection.none
  if kind == 'one_touch':
    assert rig.helper.desireLog == "Lane change timeout"
    assert rig.helper.one_touch_completed and not rig.helper.one_touch_triggered

  # (14) The same request remains (lamp on / ATC type held / same command index): no restart.
  for _ in range(frames(5.)):
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none
  assert rig.helper.lane_change_timer == 0.

  # A genuinely new request is still accepted afterwards.
  if kind == 'one_touch':
    rig.lamps(False)
    rig.step(frames(1.))
  elif kind == 'atc_type':
    rig.carrot.atcType = ''
    rig.step(frames(1.))
    rig.outer_lane_open = True
  rig.probability = .5
  start(rig, kind)


# ───────────────────── one-touch flash window (2, 3, 4) ─────────────────────

def _raw_phase(rig, on, n=7):
  # 0.35 s ON/OFF phases, the observed 0.7 s EV6 lamp period.
  setattr(rig.state, rig.side + 'BlinkerLampRaw', on)
  rig.step(n)


def _pending_one_touch(monkeypatch, side, limit, case):
  monkeypatch.setattr(desire_helper, 'LANE_CHANGE_TIME_MAX', limit)
  rig = Rig(side, monkeypatch, lamp_monitor=True)
  rig.solid()  # keeps the one-touch request pending in preLaneChange
  rig.trace.clear()
  assert rig.tap() == LCS.preLaneChange
  assert rig.helper.lane_change_blocked == 2
  if case == 'feedback_lost':
    rig.state.blinkerLampFeedbackValid = False
    rig.step(frames(2.))
    return rig
  falls = 3 if case in ('three_no_fourth', 'fourth_flash') else 5
  for n in range(falls):
    _raw_phase(rig, False)
    if n < falls - 1:
      _raw_phase(rig, True)
  if case == 'three_no_fourth':
    assert rig.helper.one_touch_lamp_guard.waiting_for_fourth_flash
    rig.solid(0)  # the lane becomes available after the factory flashes ended
    rig.step(frames(2.))
  elif case == 'fourth_flash':
    rig.solid(0)
    rig.step()
    assert rig.helper.lane_change_state == LCS.preLaneChange
    _raw_phase(rig, True)
  else:  # five flashes while still blocked, debounced indicator still on
    rig.step(frames(2.))
  return rig


@pytest.mark.parametrize('case', ('three_no_fourth', 'five_flashes', 'feedback_lost', 'fourth_flash'))
def test_one_touch_flash_window_is_independent_of_the_execution_limit(monkeypatch, side, case):
  traces = []
  for limit in (OLD_FLASH_WINDOW_S, 10.0, 60.0):
    rig = _pending_one_touch(monkeypatch, side, limit, case)
    traces.append(rig.trace)
    if case == 'fourth_flash':
      assert rig.helper.lane_change_state == LCS.laneChangeStarting
    else:
      # (2) no delayed start after the factory flashes, (3) at most five flashes, (4) feedback loss.
      assert all(state not in EXECUTING for state, *_ in rig.trace)
      assert rig.helper.lane_change_state == LCS.off
      assert rig.helper.one_touch_completed and not rig.helper.one_touch_triggered
      if case != 'feedback_lost':
        assert rig.helper.desireLog == "One-touch lamp ended before lane change"
      ended = next(n for n, (state, *_rest, done) in enumerate(rig.trace) if done)
      assert ended * DT_MDL < one_touch_lamp_guard.MAX_SESSION_S
  # Identical frame-by-frame behavior whatever the execution limit is.
  assert traces[0] == traces[1] == traces[2]


@pytest.mark.parametrize('ending', ('flash_limit', 'feedback_lost', 'lamp_off'))
def test_lamp_ending_during_a_change_keeps_the_existing_finish_policy(monkeypatch, side, ending):
  rig = Rig(side, monkeypatch, lamp_monitor=True)
  start(rig, 'one_touch')
  # The change takes longer than the whole flash window (and the old 3.5 s limit).
  for phase in range(14):
    if ending == 'flash_limit':
      _raw_phase(rig, phase % 2 == 1)
    else:
      if phase == 2:
        if ending == 'feedback_lost':
          rig.state.blinkerLampFeedbackValid = False
        else:
          rig.lamps(False)
      rig.step(7)
    assert rig.helper.lane_change_state == LCS.laneChangeStarting
    assert rig.helper.desire in LANE_CHANGE_DESIRES  # no abrupt desire drop / forced return
  if ending == 'flash_limit':
    assert rig.helper.one_touch_lamp_guard.expired
  assert rig.max_timer > OLD_FLASH_WINDOW_S
  assert rig.complete() <= frames(COMPLETION_S)
  assert rig.helper.desireLog == "Lane change completed"
  assert not any("One-touch lamp ended" in log_ for _, _, log_, _ in rig.trace)


# ───────────────────── BSD and driver override (10, 11, 12) ─────────────────────

@pytest.mark.parametrize('kind', ('one_touch', 'atc_command'))
def test_bsd_before_crossing_still_cancels_after_the_old_window(monkeypatch, side, kind):
  rig = start(Rig(side, monkeypatch), kind)
  rig.hold_until(4.0)
  rig.blindspot()
  assert rig.step() == LCS.off
  assert rig.helper.desireLog == "BSD: lane change cancelled before crossing"  # codespell:ignore cancelled
  assert rig.helper.desire == log.Desire.none
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off


def test_atc_bsd_data_loss_before_crossing_still_cancels_after_the_old_window(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.state.bsdDataMonitorAvailable = True
  rig.state.leftBsdStockValid = rig.state.leftBsdCornerValid = True
  rig.state.rightBsdStockValid = rig.state.rightBsdCornerValid = True
  start(rig, 'atc_command')
  rig.hold_until(4.0)
  rig.bsd_fresh = False
  assert rig.step() == LCS.off
  assert rig.helper.desireLog == "ATC BSD data lost before crossing"
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off


def test_bsd_after_crossing_keeps_finishing_the_change(monkeypatch, side):
  rig = start(Rig(side, monkeypatch), 'one_touch')
  # Move toward the target lane until the selected line is inside the crossing margin.
  rig.probability = .5
  for n in range(1, 30):
    rig.shift(rig.toward * .1 * n)
    assert rig.step() == LCS.laneChangeStarting
  rig.hold_until(4.0)
  rig.blindspot()
  rig.step(frames(1.))
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.complete()
  assert rig.helper.desireLog == "Lane change completed"


@pytest.mark.parametrize('kind', ('one_touch', 'atc_type'))
def test_driver_opposite_torque_still_cancels_after_the_old_window(monkeypatch, side, kind):
  rig = start(Rig(side, monkeypatch), kind)
  rig.hold_until(4.0)
  rig.torque(-1)
  assert rig.step() == LCS.off
  assert rig.helper.desire == log.Desire.none
  rig.torque(0)
  # The lamp / ATC request is still present: no restart without a new request.
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off


@pytest.mark.parametrize('phase', ('starting', 'finishing'))
@pytest.mark.parametrize('kind', ('atc_command', 'one_touch_lamp_off'))
def test_driver_opposite_torque_cancels_after_the_request_input_ended(monkeypatch, side, kind, phase):
  """The ATC command (0.2 s pulse) or the one-touch lamp can end while the change is still executing.

  The cancel then follows the executing lane change direction instead of the (now NONE) blinker input.
  """
  rig = start(Rig(side, monkeypatch), 'atc_command' if kind == 'atc_command' else 'one_touch')
  if kind == 'one_touch_lamp_off':
    rig.hold_until(1.0)
    rig.lamps(False)
  rig.hold_until(4.0)
  if phase == 'finishing':
    rig.probability = 0.
    assert rig.step() == LCS.laneChangeFinishing
  # No blinker input is left: the ATC pulse is over / the driver lamp is off.
  assert rig.helper.carrot_lane_change_count == 0
  assert rig.helper.driver_blinker_state == 0
  assert rig.helper.desire in LANE_CHANGE_DESIRES
  rig.torque(-1)
  assert rig.step() == LCS.off
  assert rig.helper.desire == log.Desire.none
  assert rig.helper.lane_change_direction == log.LaneChangeDirection.none
  rig.torque(0)
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none


@pytest.mark.parametrize('kind', ('atc_command', 'one_touch_lamp_off'))
def test_torque_toward_the_change_after_the_request_input_ended_does_not_cancel(monkeypatch, side, kind):
  rig = start(Rig(side, monkeypatch), 'atc_command' if kind == 'atc_command' else 'one_touch')
  if kind == 'one_touch_lamp_off':
    rig.hold_until(1.0)
    rig.lamps(False)
  rig.hold_until(4.0)
  rig.torque(1)
  for _ in range(frames(1.)):
    assert rig.step() == LCS.laneChangeStarting
    assert rig.helper.desire in LANE_CHANGE_DESIRES
  rig.torque(0)
  rig.complete()
  assert rig.helper.lane_change_state == LCS.off


@pytest.mark.parametrize('kind', ('one_touch', 'atc_type'))
def test_bsd_wait_longer_than_ten_seconds_is_not_execution_time(monkeypatch, side, kind):
  rig = Rig(side, monkeypatch)
  rig.blindspot()
  if kind == 'one_touch':
    assert rig.tap() == LCS.preLaneChange
  else:
    rig.outer_lane_open = False
    rig.shift(0.)
    rig.step(30)
    rig.carrot.atcType = 'atc ' + side
    rig.step(10)
    rig.outer_lane_open = True
    rig.shift(0.)
  for _ in range(frames(12.)):
    assert rig.step() == LCS.preLaneChange
    assert rig.helper.lane_change_timer == 0.
  rig.blindspot(False)
  if kind == 'atc_type' and side == 'left':
    # Existing policy: ATC left always needs the driver's torque; wait for the 1 s BSD hold
    # so the torque is not an override of an active BSD warning.
    for _ in range(frames(1.2)):
      assert rig.step() == LCS.preLaneChange
    rig.torque(1)
  for _ in range(frames(2.)):
    if rig.step() == LCS.laneChangeStarting:
      break
  rig.torque(0)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.max_timer = 0.
  rig.hold_until(4.0)
  rig.complete()
  assert rig.max_timer < constants.LANE_CHANGE_TIME_MAX


def test_lane_change_delay_longer_than_ten_seconds_is_not_execution_time(monkeypatch, side):
  rig = Rig(side, monkeypatch, LaneChangeDelay=120)  # 12.0 s
  assert rig.tap() == LCS.preLaneChange
  waited = 0
  while rig.step() == LCS.preLaneChange:
    waited += 1
    assert rig.helper.lane_change_timer == 0.
  assert waited >= frames(11.9)
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.max_timer = 0.
  rig.hold_until(4.0)
  rig.complete()
  assert rig.helper.desireLog == "Lane change completed"


# ───────────────────── ATC end mid-change (13) ─────────────────────

def test_atc_request_ending_mid_change_finishes_without_restart(monkeypatch, side):
  rig = start(Rig(side, monkeypatch), 'atc_type')
  rig.hold_until(4.0)
  rig.carrot.atcType = ''
  rig.step(frames(1.))
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.complete()
  assert rig.helper.lane_change_state == LCS.off
  for _ in range(frames(3.)):
    assert rig.step() == LCS.off


@pytest.mark.parametrize('event', ('none', 'atc_ended', 'atc_route_changed', 'bsd', 'opposite_torque'))
@pytest.mark.parametrize('kind', KINDS)
def test_policies_within_the_old_window_are_unchanged(monkeypatch, side, kind, event):
  """Every change that ends within 3.5 s behaves frame-for-frame as with the removed limit."""
  traces = []
  for limit in (OLD_FLASH_WINDOW_S, constants.LANE_CHANGE_TIME_MAX):
    monkeypatch.setattr(desire_helper, 'LANE_CHANGE_TIME_MAX', limit)
    rig = start(Rig(side, monkeypatch), kind)
    rig.trace.clear()
    rig.hold_until(0.8)
    if event == 'atc_ended':
      rig.carrot.atcType = ''
    elif event == 'atc_route_changed':
      rig.carrot.atcType = 'atc ' + ('right' if side == 'left' else 'left')
    elif event == 'bsd':
      rig.blindspot()
    elif event == 'opposite_torque':
      rig.torque(-1)
    rig.step(frames(0.5))
    rig.torque(0)
    rig.probability = 0.
    rig.step(frames(4.))
    assert rig.max_timer < OLD_FLASH_WINDOW_S
    traces.append(rig.trace)
  assert traces[0] == traces[1]


# ───────────────────── held lever (15) ─────────────────────

def test_held_lever_consecutive_changes_are_not_cut_at_the_old_window(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  rig.press()
  for _ in range(frames(1.)):
    if rig.step() == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  offset, crossings = 0., 0
  for lane in range(2):
    rig.probability = .9
    for _ in range(40):  # the car moves 2.4 m toward the next lane in 2 s
      offset = min(offset + .1, 2.4)
      rig.shift(rig.toward * offset)
      assert rig.step() == LCS.laneChangeStarting
    crossings += rig.helper.held_crossed
    if lane == 1:
      rig.release()  # stop after the second lane
    offset -= 3.6  # the crossed line is now the line behind the car
    rig.probability = 0.
    repeat_pending = False
    for _ in range(frames(3.)):
      offset = min(offset + .1, 0.)
      rig.shift(rig.toward * offset)
      if rig.step() not in EXECUTING:
        break
      repeat_pending = repeat_pending or rig.helper.held_repeat_pending
      if lane == 0 and repeat_pending and not rig.helper.held_repeat_pending:
        break  # the next lane was requested without another stalk input
    if lane == 0:
      assert rig.helper.lane_change_state == LCS.laneChangeStarting
      assert repeat_pending and not rig.helper.held_repeat_pending
  assert crossings == 2
  # The held sequence executed for longer than the old window without being cut.
  assert sum(state in EXECUTING for state, *_ in rig.trace) * DT_MDL > OLD_FLASH_WINDOW_S
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.desireLog == "Lane change completed"


def _held_start(rig):
  rig.press()
  for _ in range(frames(1.)):
    if rig.step() == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  rig.max_timer = 0.


def _held_lane(rig, offset, execution_s, next_lane_open=True):
  """The model changes one lane for execution_s with the lever held; return (offset, execution timer).

  next_lane_open=False: no further lane is visible beyond the target lane yet.
  """
  rig.probability = .9
  rig.outer_lane_open = next_lane_open
  for _ in range(frames(execution_s)):
    offset = min(offset + .1, 2.4)
    rig.shift(rig.toward * offset)
    assert rig.step() == LCS.laneChangeStarting
    assert not rig.helper.held_repeat_pending
    assert rig.helper.desire in LANE_CHANGE_DESIRES
  assert rig.helper.held_crossed
  return offset - 3.6, rig.helper.lane_change_timer  # the crossed line is now the line behind the car


def _held_next_lane(rig, offset, wait_s):
  """The model reports the lane done and the next lane appears after wait_s; return (offset, max wait timer)."""
  rig.probability = 0.
  waited, wait_timer = 0, 0.
  while rig.helper.held_repeat_pending or waited == 0:
    if waited == frames(wait_s) + 1:
      rig.outer_lane_open = True
    assert waited <= frames(wait_s) + frames(1.), "the next held lane did not start"
    offset = min(offset + .1, 0.)
    rig.shift(rig.toward * offset)
    assert rig.step() == LCS.laneChangeStarting
    if rig.helper.held_repeat_pending:
      assert rig.helper.desire == log.Desire.none
      wait_timer = max(wait_timer, rig.helper.lane_change_timer)
    waited += 1
  # The next lane starts with its own execution timer.
  assert rig.helper.lane_change_timer == pytest.approx(DT_MDL)
  return offset, wait_timer


@pytest.mark.parametrize('wait_s', (0., 4.0, 9.5))
def test_held_lever_each_lane_gets_its_own_execution_limit(monkeypatch, side, wait_s):
  """One cumulative timer cut the fourth 2.35 s held lane at 9.45 s; every lane is a new change."""
  rig = Rig(side, monkeypatch)
  _held_start(rig)
  lanes, offset, executions, waits = 5, 0., [], []
  for lane in range(lanes):
    offset, execution = _held_lane(rig, offset, 4.0, next_lane_open=wait_s == 0 or lane == lanes - 1)
    executions.append(execution)
    if lane < lanes - 1:
      offset, wait = _held_next_lane(rig, offset, wait_s)
      waits.append(wait)
  rig.release()  # stop after the last lane
  rig.complete()
  assert all(OLD_FLASH_WINDOW_S < t < constants.LANE_CHANGE_TIME_MAX for t in executions)
  assert sum(executions) > 2 * constants.LANE_CHANGE_TIME_MAX
  # The wait for the next lane is counted on its own, not added to an execution.
  assert all(wait_s <= w < wait_s + 1. for w in waits)
  assert rig.max_timer < constants.LANE_CHANGE_TIME_MAX
  assert not any("timeout" in log_ for _, _, log_, _ in rig.trace)
  assert rig.helper.desireLog == "Lane change completed"
  assert rig.helper.lane_change_state == LCS.off


def test_held_lever_lane_that_never_completes_still_times_out_at_ten_seconds(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  _held_start(rig)
  offset, _ = _held_lane(rig, 0., 4.0)
  _held_next_lane(rig, offset, 0.)
  # The second lane never completes (model keeps changing, lever still held).
  rig.probability = .5
  limit = constants.LANE_CHANGE_TIME_MAX
  while True:
    state = rig.step()
    if rig.timer_before > limit:
      assert state == LCS.off
      break
    assert state == LCS.laneChangeStarting, f"ended early after {rig.timer_before:.2f} s"
    assert not rig.helper.held_repeat_pending
  assert limit < rig.timer_before <= limit + DT_MDL + 1e-6
  assert rig.helper.desireLog == "Lane change timeout"
  assert rig.helper.desire == log.Desire.none
  assert rig.helper.one_touch_completed
  # The lever is still held and the lamp is on: no restart without a new stalk input.
  for _ in range(frames(5.)):
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none


def test_held_lever_wait_for_the_next_lane_is_bounded(monkeypatch, side):
  rig = Rig(side, monkeypatch)
  _held_start(rig)
  offset, _ = _held_lane(rig, 0., 4.0, next_lane_open=False)
  # Lane done, but no next lane appears while the lever stays held.
  rig.probability = 0.
  limit = constants.LANE_CHANGE_TIME_MAX
  waited = 0
  while True:
    offset = min(offset + .1, 0.)
    rig.shift(rig.toward * offset)
    state = rig.step()
    if state != LCS.laneChangeStarting:
      break
    assert rig.helper.held_repeat_pending
    assert rig.helper.desire == log.Desire.none  # no lane-change desire while waiting
    waited += 1
  assert state == LCS.off
  assert limit < rig.timer_before <= limit + DT_MDL + 1e-6
  assert waited * DT_MDL == pytest.approx(limit, abs=2 * DT_MDL)
  assert rig.helper.desireLog == "Held lane change wait timeout"
  assert rig.helper.one_touch_completed and not rig.helper.held_repeat_pending
  # The next lane appears later with the lever still held: no restart without a new stalk input.
  rig.outer_lane_open = True
  rig.shift(0.)
  for _ in range(frames(5.)):
    assert rig.step() == LCS.off
    assert rig.helper.desire == log.Desire.none
