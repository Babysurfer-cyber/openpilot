"""AtcRightTurnAssist: when the driving model is told about an ATC right turn, and the earlier steering command.

The model reads rising edges of the desire only and remembers one for about 5 s, so what matters is `pulses`: the frames
on which model_desire changes to turnRight. The drives are synthetic (test_atc_turn_tracker.Drive).
"""
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import atc_right_turn as rt
from openpilot.selfdrive.controls.lib.desire_lib.atc_turn_tracker import TurnState
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests import test_atc_turn_tracker as turn_tests
from openpilot.selfdrive.controls.tests.test_lane_change_timeout import frames

NONE, RIGHT, KEEP_RIGHT = log.Desire.none, log.Desire.turnRight, log.Desire.keepRight


class Approach:
  """The assist alone, driving toward a guidance point. The model reports the turn while it remembers the last pulse."""

  def __init__(self, mode=1, remaining=43.0, v=5.0):
    self.assist = rt.AtcRightTurnAssist()
    self.mode, self.remaining, self.v = mode, remaining, v
    self.active, self.turning, self.against, self.base = True, False, False, NONE
    self.extra_memory = 0.0  # s the model keeps reporting the turn after the pulse left its history
    self.t = 0.0
    self.out, self.pulses = [], []

  @property
  def age(self):
    return self.t - self.pulses[-1][0] if self.pulses else 1e6

  def step(self, seconds=DT_MDL):
    for _ in range(frames(seconds)):
      previous = self.assist.model_desire
      self.assist.update(mode=self.mode, active=self.active, turning=self.turning, driver_against=self.against,
                         remaining=self.remaining, v_ego=self.v, turn_prob=float(self.age <= rt.MEMORY_S + self.extra_memory),
                         base=self.base)
      self.out.append(self.assist.model_desire)
      if self.assist.model_desire == RIGHT and previous != RIGHT:
        self.pulses.append((self.t, self.remaining))
      self.t += DT_MDL
      self.remaining -= self.v * DT_MDL
    return self

  def drive_to(self, remaining):
    while self.remaining > remaining:
      self.step()
    return self


# ───────────────────────── when the signal is sent ─────────────────────────

@pytest.mark.parametrize('base', [int(d) for d in log.Desire.schema.enumerants.values()])
def test_off_is_the_existing_signal(base):
  a = Approach(mode=0)
  a.base = base
  a.step(12.0)
  assert set(a.out) == {base} and not a.assist.steer_lead and a.assist.event == ""


@pytest.mark.parametrize('v', (3.0, 5.0, 7.0))
def test_first_signal_comes_by_time_to_the_turn(v):
  a = Approach(v=v).drive_to(rt.TURN_BEFORE_POINT_M)
  t, remaining = a.pulses[0]
  assert (remaining - rt.TURN_BEFORE_POINT_M) / v == pytest.approx(min(rt.LEAD_S, 26.0 / v), abs=0.1)
  assert a.age < rt.MEMORY_S + 0.2  # still remembered where the logged turns begin


def test_a_slow_approach_is_repeated_only_after_the_model_forgot():
  a = Approach(v=2.0).drive_to(0.0)
  gaps = [b[0] - x[0] for x, b in zip(a.pulses, a.pulses[1:], strict=False)]
  assert len(a.pulses) >= 3 and all(rt.MEMORY_S <= g <= rt.MEMORY_S + 0.2 for g in gaps)
  n = len(a.pulses)
  a.turning = True
  a.step(12.0)
  assert len(a.pulses) == n and a.out[-1] == RIGHT  # held for the turn, not sent again


def test_no_repeat_while_the_model_still_reports_the_turn():
  a = Approach(v=2.0)
  a.extra_memory = 3.0
  a.drive_to(0.0)
  assert a.pulses[1][0] - a.pulses[0][0] == pytest.approx(rt.MEMORY_S + 3.0, abs=0.2)


def test_no_signal_while_stopped_and_a_new_one_when_the_car_moves_again():
  a = Approach().drive_to(20.0)
  n = len(a.pulses)
  assert n == 1
  a.v = 0.0
  a.step(30.0)
  assert len(a.pulses) == n
  a.v = 1.5
  a.step(0.2)
  assert len(a.pulses) == n + 1


def test_no_signal_after_the_point_was_passed_without_turning():
  a = Approach().drive_to(rt.PASSED_M)
  n = len(a.pulses)
  a.step(10.0)
  assert len(a.pulses) == n


def test_no_new_signal_while_the_driver_steers_the_other_way():
  a = Approach(mode=2).drive_to(35.0)
  a.against = True
  a.drive_to(5.0)
  assert not a.pulses and not a.assist.steer_lead
  a.against = False
  a.step(0.1)
  assert len(a.pulses) == 1 and a.assist.steer_lead


# ───────────────────────── together with the existing signal ─────────────────────────

def test_the_existing_pulse_is_left_out_while_the_model_remembers_the_first():
  # a second one makes the model start the turn over (weaker steering for a moment)
  a = Approach().drive_to(20.0)
  assert len(a.pulses) == 1
  a.base = RIGHT
  a.step(1.0)
  assert len(a.pulses) == 1 and set(a.out[-20:]) == {RIGHT}


def test_the_existing_pulse_is_delivered_once_the_first_is_forgotten():
  a = Approach(v=5.0).drive_to(25.0)
  a.turning = True  # nothing is sent by the assist from here on
  a.step(rt.MEMORY_S + 1.0)
  assert len(a.pulses) == 1
  a.base = RIGHT
  a.step(0.1)
  assert len(a.pulses) == 2 and a.out[-2:] == [NONE, RIGHT]


def test_the_existing_pulse_alone_is_delivered_at_once():
  a = Approach(v=2.0)
  a.base = RIGHT
  a.step(0.5)
  assert [p[0] for p in a.pulses] == [0.0]
  a.drive_to(rt.TURN_BEFORE_POINT_M)
  assert a.age < rt.MEMORY_S + 0.2 and len(a.pulses) >= 2  # and sent again once forgotten


@pytest.mark.parametrize('other', (log.Desire.laneChangeRight, log.Desire.laneChangeLeft, log.Desire.turnLeft, log.Desire.keepLeft))
def test_another_request_goes_through_unchanged(other):
  a = Approach().drive_to(20.0)
  a.base = other
  a.step(1.0)
  assert set(a.out[-frames(1.0):]) == {other} and not a.assist.steer_lead


def test_keep_right_pulses_do_not_interrupt_the_turn_signal():
  a = Approach().drive_to(20.0)
  a.base = KEEP_RIGHT
  a.step(0.5)
  assert set(a.out[-10:]) == {RIGHT} and len(a.pulses) == 1


def test_flickering_guidance_does_not_multiply_signals():
  a = Approach(v=3.0)
  for i in range(frames(8.0)):
    a.active = i % 3 != 0
    a.step()
  assert len(a.pulses) <= 2


def test_inactive_returns_to_the_existing_signal():
  a = Approach(mode=2).drive_to(20.0)
  a.active = False
  a.step(0.1)
  assert a.out[-1] == NONE and not a.assist.steer_lead


# ───────────────────────── steering lead ─────────────────────────

def test_steer_lead_only_in_mode_2():
  for mode in (0, 1, 2):
    assert Approach(mode=mode).drive_to(20.0).assist.steer_lead is (mode == 2)


def test_steer_lead_speed_range_and_rate():
  lead = rt.SteerLead()
  values = [lead.update(True, 5.0) for _ in range(20)]
  assert values[0] == pytest.approx(rt.STEER_LEAD_RATE * DT_MDL) and values[-1] == pytest.approx(rt.STEER_LEAD_S)
  assert max(b - a for a, b in zip(values, values[1:], strict=False)) <= rt.STEER_LEAD_RATE * DT_MDL + 1e-9
  for _ in range(20):
    lead.update(False, 5.0)
  assert lead.lead_s == 0.0
  for _ in range(20):
    lead.update(True, 30.0 / 3.6)
  assert lead.lead_s == pytest.approx(0.0, abs=1e-9)
  for _ in range(20):
    lead.update(True, 27.5 / 3.6)
  assert lead.lead_s == pytest.approx(rt.STEER_LEAD_S / 2, abs=1e-6)


# ───────────────────────── in DesireHelper ─────────────────────────

def rig_for(monkeypatch, assist, side='right', point=120.0):
  rig, d = turn_tests.turn_rig(monkeypatch, mode=0, side=side, point=point, AtcRightTurnAssist=assist)
  rig.outer_lane_open = False  # the last lane, 0.5 m from the kerb: the existing signal is not sent
  rig.shift(0.0)
  rig.model_desires = []
  step = d.step

  def recorded(n=1):
    for _ in range(n):
      step()
      rig.model_desires.append(int(rig.helper.model_desire))
  d.step = recorded
  return rig, d


def pulse_count(values):
  return sum(b == RIGHT and a != RIGHT for a, b in zip(values, values[1:], strict=False))


def test_kerb_side_turn_is_signaled_only_with_the_assist(monkeypatch):
  for assist in (0, 1, 2):
    rig, d = rig_for(monkeypatch, assist)
    d.drive_to(100.0, v=5.0)
    assert rig.helper.desire != RIGHT, "the road edge ahead is close"
    assert rig.helper.atc_blinker == BLINKER_RIGHT
    assert pulse_count(rig.model_desires) == (0 if assist == 0 else 1)
    assert rig.helper.atc_right_turn.steer_lead is (assist == 2)
    if assist == 0:
      assert rig.model_desires[-1] == rig.helper.desire
    else:
      assert any("ATC right turn: model signal 1" in e[2] for e in rig.trace)


def test_the_rest_of_desire_helper_does_not_change(monkeypatch):
  traces = []
  for assist in (0, 2):
    rig, d = rig_for(monkeypatch, assist)
    turn_tests.approach(d)
    d.turn(BLINKER_RIGHT)
    d.ramp(1.0, v=6.0)
    d.hold(3.0)
    traces.append(([(e[0], e[1], e[3]) for e in rig.trace], rig.lamp_log))
  assert traces[0] == traces[1]


def test_signal_ends_with_the_turn(monkeypatch):
  rig, d = rig_for(monkeypatch, 2)
  turn_tests.approach(d)
  d.turn(BLINKER_RIGHT)
  n = pulse_count(rig.model_desires)
  assert rig.helper.atc_turn_tracker.state == TurnState.TURNING and rig.model_desires[-1] == RIGHT
  d.ramp(1.0, v=6.0)
  d.hold(1.0)
  assert rig.helper.atc_turn_tracker.state == TurnState.COMPLETED and rig.carrot.atcType == "turn right"
  assert rig.model_desires[-1] == rig.helper.desire and pulse_count(rig.model_desires) == n
  assert not rig.helper.atc_right_turn.steer_lead


def test_wheel_already_turned_right_is_not_disturbed(monkeypatch):
  rig, d = rig_for(monkeypatch, 1)
  d.drive_to(100.0, v=5.0)
  n = pulse_count(rig.model_desires)
  d.steer, d.v = -60.0, 1.0
  d.hold(8.0)
  assert n == 1 and pulse_count(rig.model_desires) == n
  d.steer = 0.0
  d.hold(0.2)
  assert pulse_count(rig.model_desires) == n + 1


def test_left_turn_is_unchanged(monkeypatch):
  rig, d = rig_for(monkeypatch, 2, side='left')
  d.drive_to(110.0, v=5.0)
  assert rig.helper.atc_blinker == BLINKER_LEFT and log.Desire.turnRight not in rig.model_desires
  assert not rig.helper.atc_right_turn.steer_lead


@pytest.mark.parametrize('case', ('lever', 'inactive', 'motorway', 'opposite lever'))
def test_not_used_when_atc_does_not_lead_the_turn(monkeypatch, case):
  rig, d = rig_for(monkeypatch, 2)
  d.drive_to(70.0, v=5.0)
  if case == 'inactive':
    rig.active = False
  elif case == 'motorway':
    rig.state.navLinkClass = 1
  else:
    if case == 'opposite lever':
      rig.side = 'left'
    rig.press(2)
  while d.odo < 110.0:
    d.step()
    assert rig.helper.model_desire == rig.helper.desire and not rig.helper.atc_right_turn.steer_lead


def test_missing_distance_gives_no_signal(monkeypatch):
  rig, d = rig_for(monkeypatch, 2)
  rig.helper.atc_turn_tracker.state, rig.helper.atc_turn_tracker.side = TurnState.APPROACH, BLINKER_RIGHT
  rig.helper.atcRightTurnAssist = 2
  rig.helper._update_atc_right_turn(rig.state, rig.model, base_active=True)
  assert rig.helper.atc_item_now.anchor is None and rig.helper.model_desire == rig.helper.desire
