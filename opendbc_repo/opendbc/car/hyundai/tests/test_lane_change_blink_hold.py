"""ADRV blink hold during an openpilot lane change (lane_change_blink_hold.py).

The hold follows the model's lane change desire above 0.9; the FSM only bridges the start. It is released once the
desire, after staying above 0.9, falls below it (the car crossing into the new lane), and no later than 3.5 s after
the start when the model never got there. It must not run until the model has centered the car in the new lane.
"""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.hyundai.lane_change_blink_hold import (BRIDGE_MAX_S, HOLD_LEFT, HOLD_RIGHT, PEAK_MIN_S,
                                                         LaneChangeBlinkHold)

OFF, PRE, STARTING, FINISHING = 0, 1, 2, 3
NONE, LEFT, RIGHT = 0, 1, 2
DT = 0.05


def model(t, state, direction, left=0., right=0.):
  desire_state = [0.] * 8
  desire_state[HOLD_LEFT], desire_state[HOLD_RIGHT] = left, right
  return NS(meta=NS(desireState=desire_state, laneChangeState=state, laneChangeDirection=direction),
            timestampEof=int(round(t * 1e9)))


class Run:
  def __init__(self, direction=RIGHT):
    self.hold = LaneChangeBlinkHold()
    self.t = 0.
    self.direction = direction
    self.side = HOLD_LEFT if direction == LEFT else HOLD_RIGHT

  def step(self, state, desire, seconds=DT):
    """Feed frames of DT for the given time; return the hold of each frame."""
    out = []
    for _ in range(max(1, int(round(seconds / DT)))):
      self.t += DT
      kw = {'left' if self.direction == LEFT else 'right': desire}
      out.append(self.hold.update(model(self.t, state, self.direction if state else NONE, **kw)))
    return out


@pytest.fixture(params=(LEFT, RIGHT))
def run(request):
  return Run(request.param)


def test_fsm_bridges_the_start_before_the_model_reaches_point_nine(run):
  assert run.step(PRE, 0.) == [0]
  assert set(run.step(STARTING, 0., 1.0)) == {run.side}


def test_released_when_the_desire_falls_below_point_nine_after_its_peak(run):
  assert set(run.step(STARTING, 1.0, 2.0)) == {run.side}
  assert run.step(STARTING, 0.89) == [0]
  # Released for the rest of this lane change: Starting, Finishing, and a desire coming back above 0.9.
  assert set(run.step(STARTING, 0.5, 1.0)) == {0}
  assert set(run.step(STARTING, 0.95, 0.5)) == {0}
  assert set(run.step(FINISHING, 0., 1.0)) == {0}


def test_a_brief_spike_does_not_release_the_bridge(run):
  assert set(run.step(STARTING, 0.95, PEAK_MIN_S - 2 * DT)) == {run.side}
  assert set(run.step(STARTING, 0.5, 1.0)) == {run.side}


def test_without_a_peak_the_bridge_ends_after_three_and_a_half_seconds(run):
  held = run.step(STARTING, 0.6, 3.0) + run.step(FINISHING, 0.6, 2.0)
  assert held.count(run.side) == int(round(BRIDGE_MAX_S / DT))  # frames from the start frame up to 3.5 s
  assert set(held[held.index(0):]) == {0}


def test_a_desire_still_above_point_nine_at_the_cap_keeps_the_hold_until_it_falls(run):
  assert run.step(STARTING, 0.6, 2.0).count(0) == 0
  # The model gets above 0.9 only shortly before the cap: no peak yet, but the lamp is still wanted.
  assert set(run.step(STARTING, 0.95, 2.0)) == {run.side}
  assert run.step(STARTING, 0.8) == [0]


def test_each_lane_change_gets_its_own_hold(run):
  run.step(STARTING, 1.0, 2.0)
  assert run.step(STARTING, 0.5) == [0]
  run.step(FINISHING, 0., 1.0)
  assert run.step(PRE, 0.) == [0]
  assert set(run.step(STARTING, 0., 1.0)) == {run.side}


def test_a_next_one_touch_lane_from_starting_gets_a_fresh_hold(run):
  # desire_helper ends a change at a same-direction tap after the crossing and starts the next lane from
  # preLaneChange, without laneChangeFinishing: the frame in preLaneChange ends the released hold.
  run.step(STARTING, 1.0, 2.0)
  assert set(run.step(STARTING, 0.8, 0.3)) == {0}
  assert run.step(PRE, 0.8) == [0]
  assert set(run.step(STARTING, 0.8, 1.0)) == {run.side}


def test_a_repeated_model_message_does_not_advance_time():
  hold = LaneChangeBlinkHold()
  md = model(1.0, STARTING, RIGHT, right=0.)
  assert {hold.update(md) for _ in range(500)} == {HOLD_RIGHT}


def test_outside_the_lane_change_the_original_desire_rule_holds():
  hold = LaneChangeBlinkHold()
  assert hold.update(model(1.0, OFF, NONE, left=0.95)) == HOLD_LEFT
  assert hold.update(model(1.05, OFF, NONE, right=0.95)) == HOLD_RIGHT
  assert hold.update(model(1.1, OFF, NONE)) == 0
  assert hold.update(None) == 0


# Drive 00000da7 (1d7c0ecd), one-touch right lane change at 736.8 s, 65 km/h: modelV2 times from laneChangeStarting,
# laneChangeState and desireState[laneChangeRight]. The car crossed the line at 2.75 s (laneLines relabel) and the
# right BSD warned from 3.21 s to 5.29 s while the FSM hold kept the lamp on until 5.20 s.
TIMES_MS = (-200, -149, -96, -50, 0, 51, 102, 153, 200, 250, 300, 350, 401, 450, 503, 553, 605, 653, 694, 749, 794,
  851, 901, 950, 1003, 1051, 1101, 1153, 1200, 1249, 1294, 1349, 1399, 1451, 1502, 1549, 1600, 1650, 1697, 1749,
  1798, 1849, 1902, 1944, 1999, 2053, 2100, 2153, 2200, 2249, 2299, 2349, 2398, 2448, 2501, 2549, 2603, 2650, 2698,
  2748, 2798, 2848, 2900, 2949, 3001, 3052, 3100, 3149, 3192, 3248, 3297, 3348, 3392, 3447, 3501, 3549, 3598, 3649,
  3695, 3747, 3797, 3848, 3899, 3948, 3999, 4050, 4101, 4150, 4197, 4247, 4297, 4347, 4397, 4450, 4501, 4551, 4603,
  4652, 4692, 4747, 4797, 4847, 4900, 4949, 4999, 5048, 5097, 5148, 5197, 5247, 5297, 5348, 5399, 5447)
STATES = (OFF,) * 3 + (PRE,) + (STARTING,) * 85 + (FINISHING,) * 20 + (OFF,) * 5
DESIRE_RIGHT = (0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
  1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
  1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.99, 0.99, 0.99, 0.99, 0.98, 0.97, 0.97, 0.96, 0.94, 0.91, 0.9, 0.86, 0.74,
  0.73, 0.64, 0.54, 0.45, 0.45, 0.42, 0.39, 0.35, 0.3, 0.28, 0.29, 0.25, 0.25, 0.24, 0.23, 0.18, 0.16, 0.15, 0.15,
  0.14, 0.12, 0.08, 0.06, 0.03, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.03, 0.03, 0.01, 0.01, 0.01,
  0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
CROSSING_S = 2.75
BSD_FROM_S = 3.21


def test_logged_right_lane_change_releases_the_hold_at_the_crossing():
  assert len(TIMES_MS) == len(STATES) == len(DESIRE_RIGHT)
  hold = LaneChangeBlinkHold()
  held = []
  for ms, state, desire in zip(TIMES_MS, STATES, DESIRE_RIGHT, strict=True):
    direction = RIGHT if state in (STARTING, FINISHING) else NONE
    if hold.update(model(10. + ms / 1000., state, direction, right=desire)) == HOLD_RIGHT:
      held.append(ms / 1000.)
  # Held from the start of the lane change, without a gap, until the car crossed into the new lane ...
  assert held[0] == 0. and len(held) == sum(1 for ms in TIMES_MS if 0 <= ms <= held[-1] * 1000)
  assert CROSSING_S - 0.1 <= held[-1] <= CROSSING_S + 0.1
  # ... and released before the right BSD came on (the old FSM hold lasted until 5.20 s).
  assert held[-1] < BSD_FROM_S - 0.3
