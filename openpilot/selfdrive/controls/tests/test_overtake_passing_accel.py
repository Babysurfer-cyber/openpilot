"""The raised acceleration limit of an automatic overtake while it passes in lane 1 (auto_overtake._update_passing)."""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.constants import (OVERTAKE_ACCEL_ACTIVE as ACTIVE, OVERTAKE_ACCEL_IDLE as IDLE,
                                                                    OVERTAKE_ACCEL_INHIBIT as INHIBIT)
from openpilot.selfdrive.controls.tests.test_auto_overtake import LCS, Rig, frames
from openpilot.selfdrive.controls.tests.test_auto_overtake_modes import (awaiting_left, awaiting_right, finish_left, lane1, press_once,
                                                                         torque)

OFF = {1: IDLE, 2: INHIBIT}   # the limit's state in lane 1 once passing is over


def accel(rig):
  return rig.helper.auto_overtake_accel_state


def arrive(monkeypatch, mode, ahead=40.):
  """An overtake that has just reached lane 1; the slow car is ahead metres in front in lane 2."""
  rig = Rig(monkeypatch, AutoOvertake=mode)
  if mode == 2:
    awaiting_left(rig)
    press_once(rig, 'left')
  assert rig.run_until(S.CHANGING_LEFT, 8.0 if mode == 1 else 0.5)
  finish_left(rig)
  rig.right_car(dist=ahead, kph=85.)
  assert rig.run_until(S.PASSING if mode == 1 else S.RETURN_WAIT, 3.0)
  assert accel(rig) == ACTIVE and rig.helper.lane_change_state == LCS.off
  return rig


@pytest.mark.parametrize("mode", [1, 2])
def test_the_limit_stays_raised_until_the_car_is_20m_behind(monkeypatch, mode):
  # The order of the logged overtakes: front radar and corner, BSD, rear corner 2.5 .. 19.9 m, nothing.
  rig = arrive(monkeypatch, mode)
  for dist in (30., 20., 10., 3.):
    rig.right_car(dist=dist, kph=85.)
    rig.step(frames(1.0))
    assert accel(rig) == ACTIVE
  rig.radar.init('leadsRight', 0)
  rig.state.rightBlindspot = True
  rig.step(frames(1.5))
  assert accel(rig) == ACTIVE
  rig.state.rightBlindspot = False
  for dist in (8., 14., 18., 19.5):
    rig.state.rightRearLongDist, rig.state.rightRearLatDist = dist, 2.9
    rig.step(frames(0.5))
    assert accel(rig) == ACTIVE
  rig.state.rightRearLongDist = 19.9
  rig.step(frames(ovt_module.PASS_OVER_S) - 2)
  assert accel(rig) == ACTIVE
  rig.step(3)
  assert accel(rig) == OFF[mode]


@pytest.mark.parametrize("mode", [1, 2])
def test_it_does_not_come_back_in_the_same_overtake(monkeypatch, mode):
  rig = arrive(monkeypatch, mode)
  rig.radar.init('leadsRight', 0)
  rig.step(frames(ovt_module.PASS_OVER_S) + 2)
  assert accel(rig) == OFF[mode]
  rig.right_car(dist=40., kph=85.)   # the next slow car in lane 2
  for _ in range(frames(5.0)):
    rig.step()
    assert accel(rig) == OFF[mode]


@pytest.mark.parametrize("mode", [1, 2])
def test_a_short_gap_between_the_sensors_does_not_end_it(monkeypatch, mode):
  rig = arrive(monkeypatch, mode)
  for _ in range(3):
    rig.radar.init('leadsRight', 0)
    rig.step(frames(0.8))
    assert accel(rig) == ACTIVE
    rig.right_car(dist=20., kph=85.)
    rig.step(frames(0.3))
    assert accel(rig) == ACTIVE


@pytest.mark.parametrize("mode", [1, 2])
def test_20_s_is_the_limit(monkeypatch, mode):
  rig = arrive(monkeypatch, mode)
  rig.step(frames(ovt_module.PASS_ACCEL_MAX_S) - 3)
  assert accel(rig) == ACTIVE
  rig.step(5)
  assert accel(rig) == OFF[mode]
  rig.step(frames(2.0))
  assert accel(rig) == OFF[mode] and rig.ovt.state in (S.PASSING, S.RETURN_WAIT)


@pytest.mark.parametrize("mode", [1, 2])
def test_a_lane2_car_at_the_set_speed_is_not_passed(monkeypatch, mode):
  rig = arrive(monkeypatch, mode)
  rig.right_car(dist=60., kph=110.)
  rig.step(frames(ovt_module.PASS_OVER_S) + 1)
  assert accel(rig) == OFF[mode]


@pytest.mark.parametrize("mode", [1, 2])
@pytest.mark.parametrize("cause", ["lever", "exit", "canceled"])
def test_the_end_of_the_session_ends_it(monkeypatch, mode, cause):
  rig = arrive(monkeypatch, mode)
  if cause == "lever":
    rig.state.blinkerLever = 1
  elif cause == "exit":
    rig.carrot.atcType = "fork right"
  else:
    rig.ovt.cancel("canceled")
  rig.step()
  assert rig.ovt.state == S.IDLE and accel(rig) == OFF[mode]
  rig.state.blinkerLever, rig.carrot.atcType = 0, ""
  rig.step(frames(2.0))
  assert accel(rig) == OFF[mode] and rig.ovt.pass_accel_timer == 0.0


@pytest.mark.parametrize("mode", [1, 2])
def test_hands_on_the_wheel_in_lane1_do_not_end_it(monkeypatch, mode):
  rig = arrive(monkeypatch, mode)
  torque(rig, 'right')
  rig.step(3)
  torque(rig, None)
  rig.step()
  assert rig.ovt.state in (S.PASSING, S.RETURN_WAIT) and accel(rig) == ACTIVE


def test_mode2_the_return_request_ends_it(monkeypatch):
  rig = arrive(monkeypatch, 2)
  rig.radar.init('leadsRight', 0)
  awaiting_right(rig)
  assert rig.ovt.pass_accel_timer == 0.0 and accel(rig) == INHIBIT


def test_mode2_driving_in_lane1_without_an_overtake_never_raises_it(monkeypatch):
  rig = lane1(monkeypatch)
  rig.right_car(dist=60., kph=80.)
  assert rig.run_until(S.RETURN_WAIT, 8.0)
  for _ in range(frames(5.0)):
    rig.step()
    assert accel(rig) == INHIBIT


def test_mode3_never_raises_it(monkeypatch):
  rig = Rig(monkeypatch, AutoOvertake=3)
  for _ in range(frames(12.0)):
    rig.step()
    assert accel(rig) == IDLE and rig.ovt.pass_accel_timer == 0.0
