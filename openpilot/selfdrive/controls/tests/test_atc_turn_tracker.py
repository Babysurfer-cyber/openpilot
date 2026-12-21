"""ATC intersection turns: when the turn is actually over, apart from the navigation guidance (atc_turn_tracker.py).

The drives below are synthetic: speed, yaw rate and steering wheel angle profiles of typical urban turns, with the
guidance carrot_serv would publish for them (stock navigation: "turn ..." from 60 m down to -35 m past the point).
No ATC turn was found in the available logs, so none of these profiles comes from a recorded turn.
"""
import math

import pytest

from openpilot.cereal import custom
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import atc_turn_tracker as tt
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import AtcItem, NO_ITEM, atc_item
from openpilot.selfdrive.controls.lib.desire_lib.atc_turn_tracker import AtcTurnTracker, TurnState
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests import test_atc_lamp_timing as lamp_timing
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames

from opendbc.car.hyundai import blinker_kick

TURN_START_M = 60.0     # carrot_serv start_turn_dist (43..60 m)
STOCK_HOLD_M = 35.0     # carrot_serv VEHICLE_NAVI_PASSED_HOLD_M
TURN_INFO = {BLINKER_LEFT: 1, BLINKER_RIGHT: 2}


class Drive:
  """A vehicle and the navigation guidance for one or more turn points (odometer positions)."""

  def __init__(self, side=BLINKER_RIGHT, point=150.0, vehicle_navi=True, guidance_end=STOCK_HOLD_M):
    self.tracker = AtcTurnTracker()
    self.points = [(point, side)]
    self.vehicle_navi = vehicle_navi
    self.guidance_end = guidance_end
    self.odo = 0.0
    self.v = 8.0
    self.heading = 0.0       # deg, left positive
    self.steer = 0.0
    self.yaw_dps = 0.0
    self.dist_error = 0.0
    self.navi_online = True
    self.yaw_valid = True
    self.log = []
    self.states = []

  def guidance(self):
    """(atcType, AtcItem) carrot_serv + DesireHelper would hand the tracker this frame."""
    if not self.navi_online:
      return "none", NO_ITEM
    for point, side in self.points:
      dist = point - self.odo + self.dist_error
      if -self.guidance_end < dist <= TURN_START_M:
        name = "turn left" if side == BLINKER_LEFT else "turn right"
        cm = custom.CarrotMan.new_message(xTurnInfo=TURN_INFO[side], xDistToTurn=int(dist), atcType=name)
        return name, atc_item(cm, self.odo)
      if dist > TURN_START_M:
        return "none", NO_ITEM
    return "none", NO_ITEM

  def step(self, n=1):
    for _ in range(n):
      self.odo += max(self.v, 0.0) * DT_MDL
      self.heading += self.yaw_dps * DT_MDL
      atc_type, item = self.guidance()
      self.tracker.update(atc_type=atc_type, item=item, vehicle_navi=self.vehicle_navi, odometer=self.odo,
                          v_ego=self.v, steering_deg=self.steer,
                          yaw_rate=math.radians(self.yaw_dps) if self.yaw_valid else math.nan, dt=DT_MDL)
      if self.tracker.log_event:
        self.log.append(self.tracker.log_event)
      self.states.append(self.tracker.state)
    return self.tracker.state

  def drive_to(self, odo, v=None):
    if v is not None:
      self.v = v
    while self.odo < odo:
      self.step()

  def ramp(self, seconds, v=None, yaw_dps=None, steer=None):
    """Move speed, yaw rate and wheel angle linearly to the given values over `seconds`."""
    n = max(1, frames(seconds))
    v0, y0, s0 = self.v, self.yaw_dps, self.steer
    for i in range(1, n + 1):
      a = i / n
      self.v = v0 + ((v if v is not None else v0) - v0) * a
      self.yaw_dps = y0 + ((yaw_dps if yaw_dps is not None else y0) - y0) * a
      self.steer = s0 + ((steer if steer is not None else s0) - s0) * a
      self.step()

  def hold(self, seconds):
    self.step(frames(seconds))

  def turn(self, side=BLINKER_RIGHT, angle=90.0, v=4.0, wheel=200.0, rate_dps=15.0, unwind_s=1.5):
    """Rotate `angle` degrees: wheel in, constant yaw rate, wheel out (the rotation continues while unwinding)."""
    sign = 1.0 if side == BLINKER_LEFT else -1.0
    self.ramp(1.0, v=v, yaw_dps=sign * rate_dps, steer=sign * wheel)
    turned = lambda: abs(self.heading)  # noqa: E731
    while turned() < angle - rate_dps * unwind_s / 2:
      self.step()
    self.ramp(unwind_s, yaw_dps=0.0, steer=0.0)

  def completed_at(self):
    return next((i for i, s in enumerate(self.states) if s == TurnState.COMPLETED), None)

  def has(self, text):
    return any(text in entry for entry in self.log)


def approach(d, to=None):
  d.drive_to(d.points[0][0] - 25.0 if to is None else to, v=8.0)
  d.ramp(2.0, v=4.0)


@pytest.fixture(params=(BLINKER_LEFT, BLINKER_RIGHT), ids=("left", "right"))
def side(request):
  return request.param


# ───────────────────────── completion ─────────────────────────

def test_normal_turn_completes_after_rotation_and_straightening(side):
  d = Drive(side)
  approach(d)
  assert d.tracker.state == TurnState.APPROACH and d.has("approach")
  d.turn(side)
  assert d.tracker.state == TurnState.TURNING, "never complete while the wheel is still turned or rotating"
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED
  assert d.has(f"completed {'left' if side == BLINKER_LEFT else 'right'}")
  # completion comes before carrot_serv's guidance end (stock: 35 m past the point): that is the gain
  atc_type, _ = d.guidance()
  assert atc_type.startswith("turn") and d.tracker.suppress


def test_no_completion_from_distance_or_small_wheel_alone(side):
  d = Drive(side)
  approach(d)
  d.drive_to(d.points[0][0] + 30.0, v=6.0)  # through the point without turning: remaining < 0, wheel centered
  assert d.tracker.state == TurnState.APPROACH and not d.tracker.suppress


def test_large_intersection_turn_does_not_complete_early(side):
  """A long slow arc with a pause in the rotation half way (wheel still turned) and a straight-ish middle."""
  d = Drive(side, point=200.0)
  approach(d)
  sign = 1.0 if side == BLINKER_LEFT else -1.0
  d.ramp(1.5, v=3.0, yaw_dps=sign * 8.0, steer=sign * 150.0)
  while abs(d.heading) < 40.0:
    d.step()
  d.ramp(1.0, yaw_dps=sign * 2.0, steer=sign * 60.0)  # crossing the middle: nearly straight, wheel still in
  d.hold(3.0)
  assert d.tracker.state == TurnState.TURNING
  d.ramp(1.0, yaw_dps=sign * 1.0, steer=sign * 20.0)  # wheel nearly centered but only ~50 deg turned
  d.hold(2.0)
  assert d.tracker.state == TurnState.TURNING, "heading below COMPLETE_HEADING_DEG"
  d.ramp(1.0, yaw_dps=sign * 10.0, steer=sign * 160.0)
  while abs(d.heading) < 85.0:
    d.step()
  assert d.tracker.state == TurnState.TURNING
  d.ramp(1.5, yaw_dps=0.0, steer=0.0, v=5.0)
  d.hold(1.2)
  assert d.tracker.state == TurnState.COMPLETED


def test_wait_before_the_turn(side):
  d = Drive(side)
  approach(d, to=d.points[0][0] - 20.0)
  d.ramp(2.0, v=0.0)
  d.hold(60.0)  # red light in the turn lane
  assert d.tracker.state == TurnState.APPROACH
  d.turn(side)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED


def test_stop_mid_turn(side):
  d = Drive(side)
  approach(d)
  sign = 1.0 if side == BLINKER_LEFT else -1.0
  d.ramp(1.0, yaw_dps=sign * 15.0, steer=sign * 200.0)
  while abs(d.heading) < 45.0:
    d.step()
  d.ramp(1.0, v=0.0, yaw_dps=0.0)  # pedestrian crossing: stopped, wheel still turned, no rotation
  d.hold(30.0)
  assert d.tracker.state == TurnState.TURNING
  d.ramp(1.0, v=4.0, yaw_dps=sign * 15.0)
  while abs(d.heading) < 80.0:
    d.step()
  d.ramp(1.5, yaw_dps=0.0, steer=0.0)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED


def test_stop_right_after_the_turn_completes_only_once_moving(side):
  d = Drive(side)
  approach(d)
  d.turn(side)
  d.ramp(0.5, v=0.0)  # a queue right behind the junction
  d.hold(20.0)
  assert d.tracker.state == TurnState.TURNING, "a stop is not a confirmed straight run"
  d.ramp(2.0, v=3.0)
  d.hold(1.5)
  assert d.tracker.state == TurnState.COMPLETED
  assert d.v >= tt.COMPLETE_MIN_SPEED


def test_slow_driving_right_after_the_turn(side):
  d = Drive(side)
  approach(d)
  d.turn(side)
  d.ramp(0.5, v=1.2)  # creeping below SignalHold's stop speed
  d.hold(5.0)
  assert d.tracker.state == TurnState.TURNING
  d.ramp(1.0, v=2.5)
  d.hold(2.5)
  assert d.tracker.state == TurnState.COMPLETED


@pytest.mark.parametrize("angle", (30.0, 45.0, 55.0))
def test_gentle_turn_never_completes(side, angle):
  d = Drive(side)
  approach(d)
  d.turn(side, angle=angle, wheel=90.0, rate_dps=8.0)
  d.ramp(1.0, v=8.0)
  d.drive_to(d.odo + 200.0)
  assert d.completed_at() is None and not d.tracker.suppress
  assert d.has("not confirmed")


def test_straight_through_during_guidance(side):
  d = Drive(side)
  approach(d)
  d.ramp(1.0, v=8.0)
  d.drive_to(d.points[0][0] + 80.0)
  assert d.completed_at() is None and d.tracker.state == TurnState.IDLE
  assert d.has("passed the point without turning") or d.has("dropped (no guidance)")


def test_lane_change_wiggle_on_approach_does_not_start_a_turn(side):
  d = Drive(side, point=300.0)
  d.drive_to(250.0, v=10.0)
  sign = 1.0 if side == BLINKER_LEFT else -1.0
  d.ramp(1.0, yaw_dps=sign * 5.0, steer=sign * 10.0)
  d.ramp(1.0, yaw_dps=-sign * 5.0, steer=-sign * 10.0)
  d.ramp(1.0, yaw_dps=0.0, steer=0.0)
  assert d.tracker.state == TurnState.APPROACH


def test_missing_yaw_input_cannot_complete(side):
  d = Drive(side)
  approach(d)
  d.ramp(1.0, yaw_dps=(1 if side == BLINKER_LEFT else -1) * 15.0, steer=(1 if side == BLINKER_LEFT else -1) * 200.0)
  d.yaw_valid = False
  d.hold(1.0)
  d.yaw_valid = True
  d.turn(side)
  d.ramp(1.0, v=6.0)
  d.hold(2.0)
  assert d.completed_at() is None and d.has("yaw input missing")


# ───────────────────────── the same item must not light again ─────────────────────────

def completed_drive(side=BLINKER_RIGHT, **kw):
  d = Drive(side, **kw)
  approach(d)
  d.turn(side)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED
  return d


@pytest.mark.parametrize("error", (-30.0, -10.0, 10.0, 25.0))
def test_gps_distance_correction_keeps_the_item_blocked(error):
  d = completed_drive()
  d.dist_error = error
  for _ in range(frames(3.0)):
    d.step()
    if d.guidance()[0].startswith("turn"):
      assert d.tracker.suppress
  assert not d.has("released")


def test_repeated_reception_after_a_dropout_stays_blocked():
  d = completed_drive()
  d.navi_online = False
  d.hold(1.0)
  assert not d.tracker.suppress  # nothing to suppress while there is no guidance
  d.navi_online = True
  d.step()
  assert d.tracker.suppress and d.has("repeated reception")


def test_navi_source_change_keeps_the_completed_turn_blocked():
  d = completed_drive(guidance_end=50.0)
  d.vehicle_navi = False  # carrot navigation takes over and still announces the same turn (until -50 m)
  d.step()
  assert d.tracker.suppress and d.has("source stock -> carrot")


def test_reroute_announcing_the_turn_just_made_stays_blocked():
  d = completed_drive()
  point, side = d.points[0]
  d.points = [(d.odo + 8.0, side)]  # the new route's first item: a right turn 8 m ahead (the old one, re-anchored)
  d.step()
  assert d.tracker.suppress


def test_consecutive_same_side_turn_is_a_new_item():
  d = completed_drive()
  d.points.append((d.odo + 90.0, BLINKER_RIGHT))
  d.points.pop(0)
  d.drive_to(d.points[0][0] - 50.0, v=6.0)
  assert d.has("released: new turn (same side)") and not d.tracker.suppress
  assert d.tracker.state == TurnState.APPROACH
  d.drive_to(d.points[0][0] - 20.0)
  d.ramp(1.0, v=4.0)
  d.heading = 0.0
  d.turn(BLINKER_RIGHT)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED


def test_consecutive_opposite_turn_close_behind_is_a_new_item():
  d = completed_drive()
  d.points = [(d.odo + 30.0, BLINKER_LEFT)]
  d.step()
  assert d.has("new turn (other side)") and d.tracker.state == TurnState.APPROACH and not d.tracker.suppress


def test_navi_disconnect_mid_turn_still_completes_and_blocks_the_reconnect():
  d = Drive(BLINKER_RIGHT)
  approach(d)
  d.navi_online = False
  d.turn(BLINKER_RIGHT)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert d.tracker.state == TurnState.COMPLETED and not d.tracker.suppress
  d.navi_online = True
  d.step()
  assert d.tracker.suppress


def test_completed_record_ends_after_travel():
  d = completed_drive()
  d.drive_to(d.odo + tt.RELEASE_TRAVEL_M + 5.0, v=10.0)
  assert d.tracker.state == TurnState.IDLE and d.has("released: after")


def test_atc_lane_change_types_are_not_tracked():
  t = AtcTurnTracker()
  item = AtcItem(2, 100.0)
  for atc_type in ("atc right", "fork right", "atc right prepare"):
    t.update(atc_type=atc_type, item=item, vehicle_navi=False, odometer=0.0, v_ego=20.0, steering_deg=0.0,
             yaw_rate=0.0, dt=DT_MDL)
    assert t.state == TurnState.IDLE and not t.suppress


# ───────────────────────── DesireHelper + CanfdBlinkerKick SignalHold ─────────────────────────

class Rig(lamp_timing.Rig):
  """DesireHelper with the turn guidance and a car whose lamp follows SignalHold(atcBlinker) like blinker_kick."""

  def __init__(self, monkeypatch, side='right', mode=1, point=120.0, **params):
    self.drive = Drive(BLINKER_LEFT if side == 'left' else BLINKER_RIGHT, point=point)
    self.hold_sim = blinker_kick.SignalHold()
    self.now = 0.0
    self.lit_frames = 0
    self.car_lamp = BLINKER_NONE
    super().__init__(side, monkeypatch, AtcTurnBlinkerOff=mode, **params)
    self.lamp_mode = 'manual'
    self.lamp_log = []

  def _signal_hold(self):
    self.now += DT_MDL
    atc = self.helper.atc_blinker
    request = blinker_kick.LEFT if atc == 1 else blinker_kick.RIGHT if atc == 2 else blinker_kick.OFF
    lit = blinker_kick.LEFT if self.car_lamp == BLINKER_LEFT else blinker_kick.RIGHT if self.car_lamp == BLINKER_RIGHT \
      else blinker_kick.OFF
    want = self.hold_sim.update(self.now, request, lit, self.state.vEgo < blinker_kick.HOLD_STOP_SPEED,
                                self.state.steeringAngleDeg, self.state.blinkerLever != 0)
    side = BLINKER_LEFT if want == blinker_kick.LEFT else BLINKER_RIGHT if want == blinker_kick.RIGHT else BLINKER_NONE
    self.lit_frames = self.lit_frames + 1 if side != BLINKER_NONE else 0
    self.car_lamp = side
    flash = self.lit_frames > 0 and (self.lit_frames - 1) % 14 < 7
    if self.state.blinkerLever == 0:
      self.state.leftBlinkerLampRaw = self.state.leftBlinker = flash and side == BLINKER_LEFT
      self.state.rightBlinkerLampRaw = self.state.rightBlinker = flash and side == BLINKER_RIGHT
    self.lamp_log.append(side)

  def step(self, n=1):
    for _ in range(n):
      d = self.drive
      if hasattr(self, 'lamp_log'):
        d.odo += max(d.v, 0.0) * DT_MDL
        d.heading += d.yaw_dps * DT_MDL
        atc_type, _ = d.guidance()
        point, s = d.points[0]
        self.carrot.atcType = atc_type
        self.carrot.xTurnInfo = TURN_INFO[s] if atc_type != "none" else -1
        self.carrot.xDistToTurn = int(point - d.odo + d.dist_error) if atc_type != "none" else 0
        self.carrot.vehicleNaviAtcActive = True
        self.state.vEgo = self.state.vEgoCluster = d.v
        self.state.steeringAngleDeg = d.steer
        self.model.orientationRate.z = [-math.radians(d.yaw_dps)] * 33  # the model's z: right turn positive
      base_step = super(lamp_timing.Rig, self).step
      base_step()
      if hasattr(self, 'lamp_log'):
        self._signal_hold()
    return self.helper.lane_change_state

  def sync(self):
    """Drive the tracker's helper Drive through this rig (Drive.step would advance a second, unused tracker)."""
    self.drive.step = self.step
    return self.drive


def turn_rig(monkeypatch, mode=1, side='right', **kw):
  rig = Rig(monkeypatch, side=side, mode=mode, **kw)
  rig.helper.odometer = 0.0
  return rig, rig.sync()


def own(rig):
  return BLINKER_LEFT if rig.side == 'left' else BLINKER_RIGHT


def test_apply_ends_the_request_and_the_lamp_at_completion(monkeypatch, side):
  rig, d = turn_rig(monkeypatch, side='left' if side == BLINKER_LEFT else 'right')
  approach(d)
  assert rig.helper.atc_blinker == own(rig) and rig.car_lamp == own(rig)
  d.turn(d.points[0][1])
  assert rig.helper.atc_blinker == own(rig), "no early off mid-turn"
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED
  assert rig.carrot.atcType.startswith("turn"), "the guidance is still on"
  assert rig.helper.atc_blinker == 0
  d.hold(0.2)
  assert rig.car_lamp == BLINKER_NONE, "SignalHold must not keep it: moving, wheel centered"
  # the same guidance keeps coming (GPS correction included): no relight until it ends
  d.dist_error = 15.0
  for _ in range(frames(4.0)):
    rig.step()
    assert rig.helper.atc_blinker == 0 and rig.car_lamp == BLINKER_NONE
  logs = [entry[2] for entry in rig.trace]
  assert any("completed" in e and "[apply]" in e for e in logs)
  assert any("request end" in e and "turn completed" in e for e in logs)
  assert any("relight blocked" in e for e in logs)
  # transitions only: one event per kind of block, not one per frame of the 4 s
  changes = [e for prev, e in zip([""] + logs, logs, strict=False) if e != prev]  # desireLog persists between events
  assert sum("relight blocked" in e for e in changes) <= 2


def test_shadow_keeps_the_existing_behavior(monkeypatch):
  rig, d = turn_rig(monkeypatch, mode=0)
  approach(d)
  d.turn(BLINKER_RIGHT)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED
  assert rig.helper.atc_blinker == BLINKER_RIGHT  # the guidance still says "turn right"
  logs = [entry[2] for entry in rig.trace]
  assert any("completed right" in e and "[shadow]" in e for e in logs)
  while rig.carrot.atcType.startswith("turn"):
    rig.step()
  rig.step(frames(2.0))
  assert rig.helper.atc_blinker == 0 and rig.car_lamp == BLINKER_NONE
  logs = [entry[2] for entry in rig.trace]
  assert any("request end right (guidance end)" in e for e in logs)
  assert any("lamp right off" in e for e in logs)


def test_stop_mid_turn_keeps_the_request(monkeypatch):
  rig, d = turn_rig(monkeypatch)
  approach(d)
  d.ramp(1.0, yaw_dps=-15.0, steer=-200.0)
  while abs(d.heading) < 45.0:
    d.step()
  d.ramp(1.0, v=0.0, yaw_dps=0.0)
  for _ in range(frames(20.0)):
    rig.step()
    assert rig.helper.atc_blinker == BLINKER_RIGHT and rig.car_lamp == BLINKER_RIGHT


def test_stop_right_after_the_turn_keeps_the_lamp_then_ends_once_moving(monkeypatch):
  rig, d = turn_rig(monkeypatch)
  approach(d)
  d.turn(BLINKER_RIGHT)
  d.ramp(0.5, v=0.0)
  for _ in range(frames(10.0)):
    rig.step()
    assert rig.car_lamp == BLINKER_RIGHT  # the turn is not confirmed over while stopped
  d.ramp(2.0, v=3.0)
  d.hold(2.0)
  assert rig.helper.atc_blinker == 0 and rig.car_lamp == BLINKER_NONE


def test_old_behavior_guidance_end_while_stopped_is_held_by_signal_hold(monkeypatch):
  """Shadow (= the existing behavior): the stock guidance ends at -35 m while the car is queued; SignalHold keeps the
  lamp until the car moves. With the tracker applied the same drive ends the lamp once it is moving again."""
  for mode in (0, 1):
    rig, d = turn_rig(monkeypatch, mode=mode)
    approach(d)
    d.turn(BLINKER_RIGHT)
    d.ramp(1.0, v=6.0)
    d.drive_to(d.points[0][0] + STOCK_HOLD_M - 8.0)
    d.ramp(1.0, v=1.0)                               # creeping in a queue as the guidance ends at -35 m
    d.drive_to(d.points[0][0] + STOCK_HOLD_M + 0.5)
    d.ramp(0.2, v=0.0)
    d.hold(10.0)
    if mode == 0:
      assert rig.helper.atc_blinker == 0 and rig.car_lamp == BLINKER_RIGHT  # SignalHold: stopped
      assert any("still on" in entry[2] and "stopped" in entry[2] for entry in rig.trace)
    else:
      assert rig.car_lamp == BLINKER_NONE


def test_driver_lever_keeps_priority(monkeypatch):
  rig, d = turn_rig(monkeypatch)
  approach(d)
  rig.state.blinkerLever = 2           # full lever toward the turn: the driver owns the lamp
  rig.state.rightBlinker = rig.state.rightBlinkerLampRaw = True
  d.turn(BLINKER_RIGHT)
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED
  assert rig.helper.atc_blinker == 0
  assert rig.state.rightBlinkerLampRaw, "the tracker never turns a driver's lamp off"
  assert rig.helper.driver_blinker_state == BLINKER_RIGHT

